// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_prime.h>
#include <drm/drm_print.h>

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_debugfs.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_pm.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_gem.h"
#include "pvrsgx_job.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_prime.h"
#include "pvrsgx_render.h"
#include "pvrsgx_transfer.h"
#include "pvrsgx_tskip.h"
#include "pvrsgx_validate.h"
#include "pvrsgx_vm.h"

/* Elements are copied at min(stride, obj_size); a longer input tail must be zero. */
void *pvrsgx_obj_array_get(const struct drm_powervr_sgx_obj_array *in, u32 obj_size,
			   u32 max_count)
{
	u8 __user *src = u64_to_user_ptr(in->array);
	u8 *out;

	if (!in->count)
		return NULL;
	if (!in->stride || in->count > max_count)
		return ERR_PTR(-EINVAL);

	out = kvcalloc(in->count, obj_size, GFP_KERNEL);
	if (!out)
		return ERR_PTR(-ENOMEM);
	for (u32 i = 0; i < in->count; i++) {
		int err = copy_struct_from_user(out + (size_t)i * obj_size, obj_size,
						src + (size_t)i * in->stride, in->stride);

		if (err) {
			kvfree(out);
			/* -E2BIG: a larger struct this kernel doesn't know. */
			return ERR_PTR(err);
		}
	}
	return out;
}

int pvrsgx_obj_array_put(const struct drm_powervr_sgx_obj_array *out, const void *src,
			 u32 obj_size, u32 count)
{
	u8 __user *dst = u64_to_user_ptr(out->array);
	u32 n = min(out->count, count), len = min(out->stride, obj_size);

	if (!out->stride)
		return -EINVAL;
	for (u32 i = 0; i < n; i++) {
		if (copy_to_user(dst + (size_t)i * out->stride,
				 (const u8 *)src + (size_t)i * obj_size, len))
			return -EFAULT;
		if (out->stride > len &&
		    clear_user(dst + (size_t)i * out->stride + len, out->stride - len))
			return -EFAULT;
	}
	return 0;
}

/* Copy a fixed-size query result: min of both sizes out, the kernel's size back. */
static int query_put(void __user *ptr, u32 *size, const void *val, u32 len)
{
	if (ptr && copy_to_user(ptr, val, min(*size, len)))
		return -EFAULT;
	*size = ptr ? min(*size, len) : len;
	return 0;
}

static int pvrsgx_ioctl_dev_query(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_powervr_sgx_ioctl_dev_query_args *args = data;
	struct pvrsgx_device *sdev = to_pvrsgx_device(drm);
	void __user *ptr = u64_to_user_ptr(args->pointer);

	switch (args->type) {
	case DRM_POWERVR_SGX_DEV_QUERY_GPU_INFO_GET: {
		struct drm_powervr_sgx_dev_query_gpu_info info = {
			.core_id = sdev->core_id,
			.core_revision = sdev->core_rev,
			.fw_interface_version = sdev->fw.interface,
			.num_cores = sdev->num_cores,
		};

		return query_put(ptr, &args->size, &info, sizeof(info));
	}
	case DRM_POWERVR_SGX_DEV_QUERY_LIMITS_GET: {
		/*
		 * Render-target limits are not documented: these are the sizes
		 * known to work, to be raised when larger targets are tested.
		 */
		struct drm_powervr_sgx_dev_query_limits lim = {
			.rt_max_width = PVRSGX_RT_MAX_DIM,
			.rt_max_height = PVRSGX_RT_MAX_DIM,
			.rt_max_samples = pvrsgx_rt_max_samples(sdev),
			.pb_min_pages = PVRSGX_PB_MIN_PAGES,
			.pb_default_pages = pvrsgx_pb_default_pages(sdev),
			.pb_max_pages = pvrsgx_heaps(sdev)->pb_max_pages,
			.max_ta_kicks = sdev->family->core == PVRSGX_CORE_SGX544 ?
					PVRSGX_SGX544_MAX_TA_KICKS : PVRSGX_MAX_TA_KICKS,
			.va_bits = sdev->family->va_bits,
			.caps = DRM_POWERVR_SGX_CAP_BACKWARD_BLITS |
				(sdev->family->features & PVRSGX_FEATURE_DOUTU_OFFSET_BYTES ?
				 DRM_POWERVR_SGX_CAP_DOUTU_OFFSET_BYTES : 0),
			.max_layers = 1,
		};

		return query_put(ptr, &args->size, &lim, sizeof(lim));
	}
	case DRM_POWERVR_SGX_DEV_QUERY_QUIRKS_GET: {
		struct drm_powervr_sgx_dev_query_quirks q = {};
		int err;

		if (ptr) {
			err = copy_struct_from_user(&q, sizeof(q), ptr, args->size);
			if (err)
				return err;
			if (q._padding_c)
				return -EINVAL;
		}
		/* No erratum that reaches userspace is known for these cores. */
		q.count = 0;
		q.musthave_count = 0;
		return query_put(ptr, &args->size, &q, sizeof(q));
	}
	case DRM_POWERVR_SGX_DEV_QUERY_HEAP_INFO_GET:
		return pvrsgx_query_heap_info(sdev, ptr, &args->size);
	case DRM_POWERVR_SGX_DEV_QUERY_COMMANDS_GET: {
		const struct pvrsgx_cmd_def *render = pvrsgx_cmd_def(sdev, PVRSGX_CMD_RENDER);
		const struct pvrsgx_cmd_def *kick = pvrsgx_cmd_def(sdev, PVRSGX_CMD_TA_KICK);
		const struct pvrsgx_cmd_def *xfer = pvrsgx_cmd_def(sdev, PVRSGX_CMD_TRANSFER);
		struct drm_powervr_sgx_dev_query_commands c = {
			.job_types = BIT(DRM_POWERVR_SGX_JOB_TYPE_NULL),
		};

		/* A render needs its kicks too; an unsupported command is refused. */
		if (render && render->supported && kick && kick->supported)
			c.job_types |= BIT(DRM_POWERVR_SGX_JOB_TYPE_RENDER);
		if (xfer && xfer->supported)
			c.job_types |= BIT(DRM_POWERVR_SGX_JOB_TYPE_TRANSFER);
		/* No USSE2 code is taken on a core that runs unisolated, so no job could run. */
		if (sdev->family->isa == PVRSGX_ISA_USSE2 && !sdev->family->unisolated)
			c.job_types &= ~(BIT(DRM_POWERVR_SGX_JOB_TYPE_RENDER) |
					 BIT(DRM_POWERVR_SGX_JOB_TYPE_TRANSFER));
		c.render_exts = render ? pvrsgx_cmd_ext_mask(render) : 0;
		/*
		 * Occlusion-query results need a microkernel that collects them,
		 * or the SGX544's ISP.
		 */
		if (sdev->family->core == PVRSGX_CORE_SGX544 ? !pvrsgx_transfer_sgx544_vis() :
		    !(sdev->fw.features & PVRSGX_UKFW_VIS_RESULTS))
			c.render_exts &= ~BIT_ULL(DRM_POWERVR_SGX_EXT_VIS_RESULTS);
		if (!pvrsgx_transfer_sgx544_zls())
			c.render_exts &= ~BIT_ULL(DRM_POWERVR_SGX_EXT_SGX544_ZLS);
		c.ta_kick_exts = kick ? pvrsgx_cmd_ext_mask(kick) : 0;
		c.transfer_exts = xfer ? pvrsgx_cmd_ext_mask(xfer) : 0;
		/* Host tiling as the submit takes it: single-context only while unisolated. */
		if (pvrsgx_core_single_context(sdev->family) && !pvrsgx_allow_unisolated)
			c.transfer_exts &= ~(BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_TRANSFER) |
					     BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_ZLS));
		/* ZLS needs a microkernel that programs it. */
		if (!(sdev->fw.features & PVRSGX_UKFW_SGX530_ZLS))
			c.transfer_exts &= ~BIT_ULL(DRM_POWERVR_SGX_EXT_SGX530_ZLS);
		return query_put(ptr, &args->size, &c, sizeof(c));
	}
	case DRM_POWERVR_SGX_DEV_QUERY_STATE_GET: {
		struct drm_powervr_sgx_dev_query_state st = {};
		unsigned long flags;

		spin_lock_irqsave(&sdev->fence_lock, flags);
		if (sdev->renders_done != sdev->renders_at_power_up)
			st.flags |= DRM_POWERVR_SGX_STATE_RENDERED;
		spin_unlock_irqrestore(&sdev->fence_lock, flags);
		return query_put(ptr, &args->size, &st, sizeof(st));
	}
	default:
		return -EINVAL;
	}
}

static int pvrsgx_open(struct drm_device *drm, struct drm_file *file)
{
	struct pvrsgx_file *sfile = kzalloc_obj(*sfile);

	if (!sfile)
		return -ENOMEM;
	sfile->usage = pvrsgx_usage_new();
	if (!sfile->usage) {
		kfree(sfile);
		return -ENOMEM;
	}
	sfile->sdev = to_pvrsgx_device(drm);
	xa_init_flags(&sfile->vms, XA_FLAGS_ALLOC1);
	xa_init_flags(&sfile->contexts, XA_FLAGS_ALLOC1);
	xa_init_flags(&sfile->rtds, XA_FLAGS_ALLOC1);
	init_rwsem(&sfile->submit_lock);
	file->driver_priv = sfile;
	atomic_inc(&sfile->sdev->live.files);
	return 0;
}

static void pvrsgx_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);

	pvrsgx_rtds_destroy_all(sfile);
	pvrsgx_context_destroy_all(sfile);
	pvrsgx_vm_destroy_all(sfile);
	xa_destroy(&sfile->rtds);
	xa_destroy(&sfile->contexts);
	xa_destroy(&sfile->vms);
	pvrsgx_usage_put(sfile->usage);
	atomic_dec(&sfile->sdev->live.files);
	kfree(sfile);
	file->driver_priv = NULL;
}

#define IOCTL(n, f) DRM_IOCTL_DEF_DRV(POWERVR_SGX_##n, f, DRM_RENDER_ALLOW)

static const struct drm_ioctl_desc pvrsgx_ioctls[] = {
	IOCTL(DEV_QUERY, pvrsgx_ioctl_dev_query),
	IOCTL(CREATE_BO, pvrsgx_ioctl_create_bo),
	IOCTL(GET_BO_MMAP_OFFSET, pvrsgx_ioctl_get_bo_mmap_offset),
	IOCTL(CREATE_VM_CONTEXT, pvrsgx_ioctl_create_vm_context),
	IOCTL(DESTROY_VM_CONTEXT, pvrsgx_ioctl_destroy_vm_context),
	IOCTL(VM_BIND, pvrsgx_ioctl_vm_bind),
	IOCTL(CREATE_CONTEXT, pvrsgx_ioctl_create_context),
	IOCTL(DESTROY_CONTEXT, pvrsgx_ioctl_destroy_context),
	IOCTL(GET_CONTEXT_STATE, pvrsgx_ioctl_get_context_state),
	IOCTL(CREATE_RT_DATASET, pvrsgx_ioctl_create_rt_dataset),
	IOCTL(DESTROY_RT_DATASET, pvrsgx_ioctl_destroy_rt_dataset),
	IOCTL(SUBMIT_JOBS, pvrsgx_ioctl_submit_jobs),
	IOCTL(UPLOAD_CODE, pvrsgx_ioctl_upload_code),
};

/*
 * drm-usage-stats.rst: the file's GPU time on its one engine and its objects'
 * memory; the core adds drm-driver and drm-client-id. No drm-cycles or
 * drm-maxfreq: the driver doesn't set the clock.
 */
static void pvrsgx_show_fdinfo(struct drm_printer *p, struct drm_file *file)
{
	struct pvrsgx_file *sfile = to_pvrsgx_file(file);

	drm_printf(p, "drm-engine-render:\t%llu ns\n",
		   (u64)atomic64_read(&sfile->usage->busy_ns));
	drm_show_memory_stats(p, file);
}

static const struct file_operations pvrsgx_fops = {
	.owner = THIS_MODULE,
	DRM_GEM_FOPS,
	.show_fdinfo = drm_show_fdinfo,
};

static const struct drm_driver pvrsgx_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER | DRIVER_SYNCOBJ | DRIVER_SYNCOBJ_TIMELINE,
	.open = pvrsgx_open,
	.postclose = pvrsgx_postclose,
	.ioctls = pvrsgx_ioctls,
	.num_ioctls = ARRAY_SIZE(pvrsgx_ioctls),
	.fops = &pvrsgx_fops,
	.show_fdinfo = pvrsgx_show_fdinfo,
#if defined(CONFIG_DEBUG_FS)
	.debugfs_init = pvrsgx_debugfs_init,
#endif
	.gem_create_object = pvrsgx_gem_create_object,
	.gem_prime_import_sg_table = pvrsgx_prime_import_sg_table,

	.name = PVRSGX_DRIVER_NAME,
	.desc = PVRSGX_DRIVER_DESC,
	.major = PVRSGX_DRIVER_MAJOR,
	.minor = PVRSGX_DRIVER_MINOR,
};

struct pvrsgx_device *pvrsgx_alloc(struct device *dev)
{
	return devm_drm_dev_alloc(dev, &pvrsgx_drm_driver, struct pvrsgx_device, base);
}

/*
 * A core in bring-up with no microkernel (struct pvrsgx_device.hw_only): no
 * render node and no file operations, so nothing reaches it but debugfs.
 */
static const struct drm_driver pvrsgx_drm_driver_hw_only = {
#if defined(CONFIG_DEBUG_FS)
	.debugfs_init = pvrsgx_debugfs_init,
#endif
	.name = PVRSGX_DRIVER_NAME,
	.desc = PVRSGX_DRIVER_DESC,
	.major = PVRSGX_DRIVER_MAJOR,
	.minor = PVRSGX_DRIVER_MINOR,
};

struct pvrsgx_device *pvrsgx_alloc_hw_only(struct device *dev)
{
	struct pvrsgx_device *sdev = devm_drm_dev_alloc(dev, &pvrsgx_drm_driver_hw_only,
							struct pvrsgx_device, base);

	if (!IS_ERR(sdev))
		sdev->hw_only = true;
	return sdev;
}

/*
 * Stop the GPU as it is powered, then undo runtime PM: a suspended GPU is
 * stopped already, and undoing runtime PM first could let a parent (ti-sysc)
 * gate its clocks while the stop still writes registers.
 */
static void hw_stop(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	int active = pm_runtime_get_if_active(dev);

	pvrsgx_device_unplug(sdev);
	if (active > 0)
		pm_runtime_put_noidle(dev);
	pvrsgx_power_fini(sdev);
}

/* What both buses do once the registers are mapped and the interrupt source known. */
int pvrsgx_probe_common(struct pvrsgx_device *sdev)
{
	int err;

	err = pvrsgx_device_init(sdev);
	if (err)
		return err;

	/* Runtime PM is set up before userspace can reach the device. */
	pvrsgx_power_init(sdev);
	err = drm_dev_register(&sdev->base, 0);
	if (err) {
		hw_stop(sdev);
		return err;
	}
	pvrsgx_device_prewarm(sdev);
	return 0;
}

/* How long unbind waits for the deferred VM frees, and how often it looks. */
#define PVRSGX_UNBIND_DRAIN_MS		2000
#define PVRSGX_UNBIND_DRAIN_POLL_MS	10

/*
 * Unbind frees the device's DMA ranges (dev->dma_range_map; on the A31 it is
 * the bus offset that turns a DMA address back into a physical one). Memory
 * unmapped after that gets the wrong address, and its cache maintenance
 * faults: a time-out's recovery that left a VM free waiting oopsed in
 * v7_dma_inv_range from vm_free_work at rmmod. So everything the stopped GPU
 * left waiting (invalidates, kernel objects, VM frees after the jobs that
 * the unplug ended) is freed here, while still bound.
 */
static void unbind_drain(struct pvrsgx_device *sdev)
{
	unsigned long end = jiffies + msecs_to_jiffies(PVRSGX_UNBIND_DRAIN_MS);

	if (sdev->hw_only)
		return;
	for (;;) {
		pvrsgx_ccb_inval_reap(sdev, true);
		pvrsgx_kobj_reap(sdev, U64_MAX, U64_MAX);
		flush_workqueue(pvrsgx_put_wq);
		if (!atomic_read(&sdev->live.vm_frees))
			return;
		if (time_after(jiffies, end))
			break;
		msleep(PVRSGX_UNBIND_DRAIN_POLL_MS);
	}
	drm_warn(&sdev->base, "unbind: %d VM free(s) still waiting after %u ms; freed after unbind, their unmaps may fault\n",
		 atomic_read(&sdev->live.vm_frees), PVRSGX_UNBIND_DRAIN_MS);
}

void pvrsgx_remove_common(struct pvrsgx_device *sdev)
{
	cancel_work_sync(&sdev->prewarm_work);
	/* No new ioctl, and the running ones done, before the hardware goes. */
	drm_dev_unplug(&sdev->base);
	hw_stop(sdev);
	unbind_drain(sdev);
	pvrsgx_render_dbg_fini(sdev);
}

/*
 * Reboot or kexec: leave the GPU stopped, with no reset to start it again, for
 * whatever runs next. A suspended GPU is stopped already.
 */
void pvrsgx_shutdown_common(struct pvrsgx_device *sdev)
{
	int active;

	if (!sdev)
		return;
	cancel_work_sync(&sdev->prewarm_work);
	active = pm_runtime_get_if_active(sdev->base.dev);
	pvrsgx_tskip_flush();
	if (sdev->hw_only)
		pvrsgx_hw_unplug(sdev);
	else
		pvrsgx_job_unplug(sdev);
	if (active > 0)
		pm_runtime_put_noidle(sdev->base.dev);
}

/*
 * What the PCI id alone doesn't say: where the SGX's window is and who manages
 * its power. driver_data in the id table is an index into this.
 */
enum pvrsgx_part_id {
	PVRSGX_PART_CE5300,
	PVRSGX_PART_CLOVER_TRAIL,
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EMU)
	PVRSGX_PART_EMU,
	PVRSGX_PART_EMU_SGX530,
#endif
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SGX535)
	PVRSGX_PART_CE4100,
#endif
};

/* The emulated SGX544's clock: the A31's, the emulator's default profile. */
#define PVRSGX_EMU_CLOCK_HZ		300000000
/* The emulated SGX530's: the OMAP3630's, its omap3630 profile's. */
#define PVRSGX_EMU_SGX530_CLOCK_HZ	200000000

static const struct pvrsgx_part pvrsgx_parts[] = {
	[PVRSGX_PART_CE5300] = {
		.name = "Intel CE5300",
		.core = PVRSGX_CORE_SGX545,
		.regs_off = 0,		/* the SGX is the whole PCI function */
	},
	[PVRSGX_PART_CLOVER_TRAIL] = {
		.name = "Intel Clover Trail",
		.core = PVRSGX_CORE_SGX545,
		/*
		 * The Z2760's published GPU clock (notebookcheck, "Intel Atom
		 * Z2760"); the CE5300's 400 MHz would run the microkernel's
		 * timer a quarter slow.
		 */
		.clock_hz = 533000000,
		/* Display engine's window first, the SGX's behind it. */
		.regs_off = PVRSGX_CLV_SGX_OFFSET,
		/*
		 * ACPI can't power the island: GFX0's _PS0 only writes GDDS,
		 * and the APM block that owns the island has no driver here yet.
		 */
		.flags = PVRSGX_PART_ISLAND_ALWAYS_ON | PVRSGX_PART_VDC_IRQ,
	},
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EMU)
	/*
	 * An emulated SGX544 (tools/sgxemu, QEMU's sgxemu-pci): the window is
	 * all of BAR 0, the interrupt INTx. The clock is the A31's, which the
	 * emulator's default profile runs at.
	 */
	[PVRSGX_PART_EMU] = {
		.name = "emulated SGX544",
		.core = PVRSGX_CORE_SGX544,
		.clock_hz = PVRSGX_EMU_CLOCK_HZ,
		.regs_off = 0,
	},
	/* An emulated SGX530 on the same PCI function (the omap3630 profile). */
	[PVRSGX_PART_EMU_SGX530] = {
		.name = "emulated SGX530",
		.core = PVRSGX_CORE_SGX530,
		.clock_hz = PVRSGX_EMU_SGX530_CLOCK_HZ,
		.regs_off = 0,
	},
#endif
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SGX535)
	[PVRSGX_PART_CE4100] = {
		.name = "Intel CE4100",
		.core = PVRSGX_CORE_SGX535,
		.regs_off = 0,		/* the SGX is the whole PCI function */
	},
#endif
};

static int pvrsgx_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	const struct pvrsgx_part *part = &pvrsgx_parts[id->driver_data];
	struct pvrsgx_device *sdev;
	const char *param;
	void __iomem *bar;
	int err;

	/* A gated core is left alone: its function isn't even enabled. */
	if (!pvrsgx_core_enabled(part->core, &param)) {
		dev_info(&pdev->dev, "SGX%u is experimental and off; powervr_sgx.%s=1 runs it\n",
			 part->core, param);
		return -ENODEV;
	}
	err = pcim_enable_device(pdev);
	if (err)
		return err;
	pci_set_master(pdev);
	err = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (err)
		return err;
	/* The GPU's MMU maps page by page: any segment length will do. */
	dma_set_max_seg_size(&pdev->dev, UINT_MAX);

	sdev = pvrsgx_alloc(&pdev->dev);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sdev->pdev = pdev;
	sdev->part = part;
	sdev->family = pvrsgx_core_family_get(part->core);
	sdev->irq = pdev->irq;
	if (part->flags & PVRSGX_PART_VDC_IRQ) {
		err = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI);
		if (err < 0)
			return err;
		sdev->irq = pci_irq_vector(pdev, 0);
	}
	if (!sdev->irq) {
		dev_err(&pdev->dev, "no interrupt\n");
		return -ENODEV;
	}
	pci_set_drvdata(pdev, sdev);

	/*
	 * On Clover Trail the SGX window shares BAR 0 with the display engine.
	 * Only the window is ever touched. The firmware's framebuffer and the
	 * KMS driver built on it (simpledrm) stay: this driver is render-only
	 * and claims no framebuffer, so it must not call
	 * drm_aperture_remove_conflicting_pci_framebuffers() either.
	 */
	if (pci_resource_len(pdev, 0) < part->regs_off + PVRSGX_REGS_MIN) {
		dev_err(&pdev->dev, "BAR 0 is %pR: no %s window at 0x%x\n",
			&pdev->resource[0], part->name, part->regs_off);
		return -ENODEV;
	}
	bar = pcim_iomap_region(pdev, 0, PVRSGX_DRIVER_NAME);
	if (IS_ERR(bar))
		return PTR_ERR(bar);
	sdev->regs = (u8 __iomem *)bar + part->regs_off;
	/*
	 * Only the SGX's bit there is ever touched (pvrsgx_device.c, irq_setup());
	 * the display's own interrupts stay as they are.
	 */
	if (part->flags & PVRSGX_PART_VDC_IRQ)
		sdev->vdc = bar;

	return pvrsgx_probe_common(sdev);
}

static void pvrsgx_remove(struct pci_dev *pdev)
{
	pvrsgx_remove_common(pci_get_drvdata(pdev));
}

static void pvrsgx_shutdown(struct pci_dev *pdev)
{
	pvrsgx_shutdown_common(pci_get_drvdata(pdev));
}

/* The SGX's own PCI functions: the CE5300's, and Clover Trail's. */
#define PVRSGX_PCI_ID_CE5300		0x089b
#define PVRSGX_PCI_ID_CLOVER_TRAIL	0x08cf
/* The CE4100's SGX535, also its own function. */
#define PVRSGX_PCI_ID_CE4100		0x2e5b
/* QEMU's sgxemu-pci (tools/sgxemu/qemu/sgxemu.c), under QEMU's vendor ID. */
#define PVRSGX_PCI_ID_EMU		0x5440
#define PVRSGX_PCI_ID_EMU_SGX530	0x5300

static const struct pci_device_id pvrsgx_pci_ids[] = {
	/* SGX545 on its own function */
	{ PCI_VDEVICE(INTEL, PVRSGX_PCI_ID_CE5300), PVRSGX_PART_CE5300 },
	/* Atom Z2760 */
	{ PCI_VDEVICE(INTEL, PVRSGX_PCI_ID_CLOVER_TRAIL), PVRSGX_PART_CLOVER_TRAIL },
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EMU)
	/* emulated, never hardware */
	{ PCI_VDEVICE(REDHAT, PVRSGX_PCI_ID_EMU), PVRSGX_PART_EMU },
	{ PCI_VDEVICE(REDHAT, PVRSGX_PCI_ID_EMU_SGX530), PVRSGX_PART_EMU_SGX530 },
#endif
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SGX535)
	/* SGX535, experimental */
	{ PCI_VDEVICE(INTEL, PVRSGX_PCI_ID_CE4100), PVRSGX_PART_CE4100 },
#endif
	{ }
};
MODULE_DEVICE_TABLE(pci, pvrsgx_pci_ids);

static struct pci_driver pvrsgx_pci_driver = {
	.name = PVRSGX_DRIVER_NAME,
	.id_table = pvrsgx_pci_ids,
	.probe = pvrsgx_probe,
	.remove = pvrsgx_remove,
	.shutdown = pvrsgx_shutdown,
	.driver.pm = pm_ptr(&pvrsgx_pm_ops),
};

struct workqueue_struct *pvrsgx_put_wq;

/*
 * Devices whose release hasn't run: an unbound one lives on until its last
 * job, VM and file go. Listed, so an unload that waits too long can say what
 * still holds each one.
 */
static atomic_t pvrsgx_live = ATOMIC_INIT(0);
static DECLARE_WAIT_QUEUE_HEAD(pvrsgx_live_wait);
static DEFINE_SPINLOCK(pvrsgx_live_lock);
static LIST_HEAD(pvrsgx_live_list);

void pvrsgx_live_get(struct pvrsgx_device *sdev)
{
	spin_lock(&pvrsgx_live_lock);
	list_add_tail(&sdev->live_node, &pvrsgx_live_list);
	spin_unlock(&pvrsgx_live_lock);
	atomic_inc(&pvrsgx_live);
}

void pvrsgx_live_put(struct pvrsgx_device *sdev)
{
	spin_lock(&pvrsgx_live_lock);
	list_del(&sdev->live_node);
	spin_unlock(&pvrsgx_live_lock);
	if (atomic_dec_and_test(&pvrsgx_live))
		wake_up_all(&pvrsgx_live_wait);
}

/* How long the unload waits for the devices' release before each report. */
#define PVRSGX_EXIT_REPORT_MS		5000
/* Reports in full this many times, then one line a round, the full one every ... */
#define PVRSGX_EXIT_FULL_REPORTS	3
/* ... this many rounds (a minute at PVRSGX_EXIT_REPORT_MS). */
#define PVRSGX_EXIT_FULL_REPORT_EVERY	12
/* Devices reported (and rescued) per round. */
#define PVRSGX_EXIT_REPORT_MAX_DEVICES	4

/*
 * What holds an unbound device back: the counts, then each VM and each kernel
 * object that keeps a VM, by the function that made it.
 */
static void live_report(struct pvrsgx_device *sdev)
{
	struct pvrsgx_live_counts *l = &sdev->live;

	/* Less the reference the report itself holds. */
	drm_warn(&sdev->base, "unload: DRM device refs %u: files %d, VMs %d, VM frees %d, contexts %d, jobs %d, invalidate waiters %u, lost %d\n",
		 kref_read(&sdev->base.ref) - 1, atomic_read(&l->files), atomic_read(&l->vms),
		 atomic_read(&l->vm_frees), atomic_read(&l->contexts), atomic_read(&l->jobs),
		 sdev->hw_only ? 0 : pvrsgx_ccb_inval_pending(sdev), READ_ONCE(sdev->lost));
	if (sdev->hw_only)
		return;
	pvrsgx_vm_report(sdev);
	pvrsgx_kobj_report(sdev);
}

/*
 * Unbound, the GPU is stopped for good: nothing that waits for a command, an
 * invalidate or a later job will see one. Free all of it again, in case a
 * reap or a put raced with the unbind's, then run the deferred puts.
 */
static void live_rescue(struct pvrsgx_device *sdev)
{
	if (sdev->hw_only || !READ_ONCE(sdev->lost))
		return;
	pvrsgx_ccb_inval_reap(sdev, true);
	pvrsgx_kobj_reap(sdev, U64_MAX, U64_MAX);
	flush_workqueue(pvrsgx_put_wq);
}

static void live_report_all(u32 round)
{
	struct pvrsgx_device *held[PVRSGX_EXIT_REPORT_MAX_DEVICES];
	bool full = round <= PVRSGX_EXIT_FULL_REPORTS ||
		    !(round % PVRSGX_EXIT_FULL_REPORT_EVERY);
	struct pvrsgx_device *sdev;
	u32 n = 0;

	pr_warn("powervr_sgx: unload: %d device(s) not released after %u ms\n",
		atomic_read(&pvrsgx_live), round * PVRSGX_EXIT_REPORT_MS);
	if (!full)
		return;
	/* A reference each, so none is released under the report. */
	spin_lock(&pvrsgx_live_lock);
	list_for_each_entry(sdev, &pvrsgx_live_list, live_node) {
		if (n == ARRAY_SIZE(held))
			break;
		if (kref_get_unless_zero(&sdev->base.ref))
			held[n++] = sdev;
	}
	spin_unlock(&pvrsgx_live_lock);
	for (u32 i = 0; i < n; i++) {
		live_report(held[i]);
		live_rescue(held[i]);
		/* May be the last: the release then runs here. */
		drm_dev_put(&held[i]->base);
	}
}

static int __init pvrsgx_init(void)
{
	int err;

	pvrsgx_bo_pool_default();
	pvrsgx_put_wq = alloc_workqueue("powervr_sgx_put", WQ_UNBOUND, 0);
	if (!pvrsgx_put_wq)
		return -ENOMEM;
	err = pci_register_driver(&pvrsgx_pci_driver);
	if (err)
		goto err_wq;
	err = pvrsgx_aux_register();
	if (err)
		goto err_pci;
	err = pvrsgx_of_register();
	if (err)
		goto err_aux;
	return 0;

err_aux:
	pvrsgx_aux_unregister();
err_pci:
	pci_unregister_driver(&pvrsgx_pci_driver);
err_wq:
	destroy_workqueue(pvrsgx_put_wq);
	return err;
}
module_init(pvrsgx_init);

static void __exit pvrsgx_exit(void)
{
	pvrsgx_of_unregister();
	pvrsgx_aux_unregister();
	pci_unregister_driver(&pvrsgx_pci_driver);
	/*
	 * The devices' code is the module's: it can't go before their release.
	 * Never an unexplained wait: every PVRSGX_EXIT_REPORT_MS, say what holds
	 * them and free what a stopped GPU left waiting. TASK_IDLE, not D state.
	 */
	for (u32 round = 1;; round++) {
		if (wait_event_idle_timeout(pvrsgx_live_wait, !atomic_read(&pvrsgx_live),
					    msecs_to_jiffies(PVRSGX_EXIT_REPORT_MS)))
			break;
		live_report_all(round);
	}
	/* Then: drains the puts that released them, still returning. */
	destroy_workqueue(pvrsgx_put_wq);
	pvrsgx_tskip_fini();
}
module_exit(pvrsgx_exit);

MODULE_AUTHOR("Joseph Telaak <joseph@telaak.dev>");
MODULE_DESCRIPTION("PowerVR SGX5xx DRM driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
