// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_print.h>

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/ktime.h>
#include <linux/pm_runtime.h>
#include <linux/seq_buf.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "pvrsgx_debugfs.h"
#include "pvrsgx_device.h"
#include "pvrsgx_dump.h"
#include "pvrsgx_edm_task.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_gputime.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_render.h"
#include "pvrsgx_regs.h"
#include "pvrsgx_tskip.h"

/*
 * The registers only while the device is still bound and already awake:
 * reading never resumes the GPU, and a suspend can't start under the read.
 */
static int status_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	struct seq_buf sb;
	char *buf = kmalloc(SZ_4K, GFP_KERNEL);
	int idx, awake;

	if (!buf)
		return -ENOMEM;
	if (!drm_dev_enter(entry->dev, &idx)) {
		kfree(buf);
		return -ENODEV;
	}
	/* -EINVAL: runtime PM is off and the device always on. */
	awake = pm_runtime_get_if_active(sdev->base.dev);
	seq_buf_init(&sb, buf, SZ_4K);
	mutex_lock(&sdev->reset_lock);
	pvrsgx_dump_status(&sb, sdev, awake > 0 || awake == -EINVAL);
	mutex_unlock(&sdev->reset_lock);
	if (awake > 0)
		pm_runtime_put(sdev->base.dev);
	drm_dev_exit(idx);
	seq_puts(m, seq_buf_str(&sb));
	kfree(buf);
	return 0;
}

/* The microkernel's control blocks, raw, with a timestamp: memory only, so safe to poll. */
static int ctlblk_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	struct seq_buf sb;
	char *buf = kmalloc(SZ_2K, GFP_KERNEL);

	if (!buf)
		return -ENOMEM;
	seq_buf_init(&sb, buf, SZ_2K);
	seq_buf_printf(&sb, "t %lld gen %u\n", ktime_get_ns(), READ_ONCE(sdev->fw_gen));
	pvrsgx_fw_dump(&sb, sdev, PVRSGX_FW_TA3DCTL, "ta3dctl");
	pvrsgx_fw_dump(&sb, sdev, PVRSGX_FW_HOSTCTL, "hostctl");
	seq_puts(m, seq_buf_str(&sb));
	kfree(buf);
	return 0;
}

/*
 * The firmware directory (list 7 on the SGX544): what the driver put where,
 * then what is mapped, so a fault address there can be named.
 */
static int fwmap_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);

	seq_printf(m, "firmware directory 0x%08x, gen %u\nfirmware buffers:\n",
		   pvrsgx_mmu_pd_addr(sdev->kernel_mmu), READ_ONCE(sdev->fw_gen));
	pvrsgx_fw_show_map(m, sdev);
	seq_puts(m, "kernel objects (and who made them):\n");
	pvrsgx_kobj_show(sdev, m);
	seq_puts(m, "mapped:\n");
	pvrsgx_mmu_show_runs(sdev->kernel_mmu, m);
	return 0;
}

/* The last render's dataset: region headers, tail pointers, RT data, syncs. */
static int render_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	struct seq_buf sb;
	char *buf = kvmalloc(SZ_64K, GFP_KERNEL);

	if (!buf)
		return -ENOMEM;
	seq_buf_init(&sb, buf, SZ_64K);
	pvrsgx_render_dump_last(&sb, sdev);
	seq_puts(m, seq_buf_str(&sb));
	if (seq_buf_has_overflowed(&sb))
		seq_puts(m, "(truncated)\n");
	kvfree(buf);
	return 0;
}

/*
 * Bring-up probe (off unless inval_probe=1): which event bits a cache
 * invalidate raises. With the GPU awake and idle, each named PDS invalidate
 * register in turn is written 1, then EVENT_STATUS and EVENT_STATUS2 are read
 * before, after up to 1 ms, and after clearing whatever rose. Named registers
 * only. Reading the file runs the probe.
 */
static bool pvrsgx_inval_probe;
module_param_named(inval_probe, pvrsgx_inval_probe, bool, 0444);
MODULE_PARM_DESC(inval_probe, "Bring-up: debugfs inval_probe writes the PDS invalidates (default off)");

static int inval_probe_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	const struct pvrsgx_core_regs *cr = sdev->cr;
	const struct {
		const char *name;
		u32 reg;
	} inv[] = {
		{ "PDS_INV0", SGX_CR_PDS_INV0 },
		{ "PDS_INV1", SGX_CR_PDS_INV1 },
		{ "PDS_INV2", cr->pds_inv2 },
		{ "PDS_INV3", cr->pds_inv3 },
		{ "PDS_INV_CSC", SGX_CR_PDS_INV_CSC },
	};
	int idx, ret;

	if (!pvrsgx_inval_probe)
		return -EPERM;
	if (!drm_dev_enter(entry->dev, &idx))
		return -ENODEV;
	ret = pm_runtime_resume_and_get(sdev->base.dev);
	if (ret < 0) {
		drm_dev_exit(idx);
		return ret;
	}
	seq_printf(m, "start: CLKGATESTATUS 0x%08x EVENT_STATUS 0x%08x EVENT_STATUS2 0x%08x\n",
		   sgx_rd(sdev, cr->clkgatestatus), sgx_rd(sdev, SGX_CR_EVENT_STATUS),
		   sgx_rd(sdev, SGX_CR_EVENT_STATUS2));
	for (int i = 0; i < ARRAY_SIZE(inv); i++) {
		u32 s0, s20, s1 = 0, s21 = 0, us;

		if (!inv[i].reg)
			continue;
		s0 = sgx_rd(sdev, SGX_CR_EVENT_STATUS);
		s20 = sgx_rd(sdev, SGX_CR_EVENT_STATUS2);
		sgx_wr(sdev, inv[i].reg, 1);
		for (us = 0; us < 1000; us += 10) {
			s1 = sgx_rd(sdev, SGX_CR_EVENT_STATUS);
			s21 = sgx_rd(sdev, SGX_CR_EVENT_STATUS2);
			if ((s1 & ~s0) || (s21 & ~s20))
				break;
			usleep_range(10, 20);
		}
		seq_printf(m, "%-11s 0x%04x: STATUS 0x%08x -> 0x%08x  STATUS2 0x%08x -> 0x%08x  after %u us",
			   inv[i].name, inv[i].reg, s0, s1, s20, s21, us);
		if (s1 & ~s0)
			sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, s1 & ~s0);
		if (s21 & ~s20)
			sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR2, s21 & ~s20);
		seq_printf(m, "  cleared: 0x%08x 0x%08x", sgx_rd(sdev, SGX_CR_EVENT_STATUS),
			   sgx_rd(sdev, SGX_CR_EVENT_STATUS2));
		/* SGX530: its invalidate-done register (unnamed; read only, cumulative) */
		if (sdev->family->core == PVRSGX_CORE_SGX530)
			seq_printf(m, "  0x138 0x%08x", sgx_rd(sdev, 0x138));
		seq_puts(m, "\n");
	}
	pm_runtime_put(sdev->base.dev);
	drm_dev_exit(idx);
	return 0;
}

/*
 * Bring-up (a hw_only core): wake the GPU and hold it awake, serialized with
 * resets and the other bring-up files, or say why not.
 */
int pvrsgx_debugfs_hw_get(struct pvrsgx_device *sdev, int *idx)
{
	int err;

	if (!drm_dev_enter(&sdev->base, idx))
		return -ENODEV;
	err = pm_runtime_resume_and_get(sdev->base.dev);
	if (err < 0) {
		drm_dev_exit(*idx);
		return err;
	}
	mutex_lock(&sdev->reset_lock);
	if (!READ_ONCE(sdev->powered)) {
		mutex_unlock(&sdev->reset_lock);
		pm_runtime_put_autosuspend(sdev->base.dev);
		drm_dev_exit(*idx);
		return -EIO;
	}
	return 0;
}

void pvrsgx_debugfs_hw_put(struct pvrsgx_device *sdev, int idx)
{
	mutex_unlock(&sdev->reset_lock);
	pm_runtime_mark_last_busy(sdev->base.dev);
	pm_runtime_put_autosuspend(sdev->base.dev);
	drm_dev_exit(idx);
}

/*
 * Bring-up, "banks": reading it wakes the GPU, which runs the whole power-up
 * order when it was suspended, and shows the master's registers, then the
 * same registers of bank 0 and of each core's bank side by side, and whether
 * each core's directory lists and BIF_BANK0 hold what the reset wrote.
 */
static int banks_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pvrsgx_device *sdev = to_pvrsgx_device(entry->dev);
	const struct pvrsgx_core_regs *cr;
	u32 lists = sdev->family->num_dir_lists;
	const struct {
		const char *name;
		u32 reg;
	} regs[] = {
		{ "CORE_ID", sdev->family->regs->core_id },
		{ "CORE_REVISION", sdev->family->regs->core_revision },
		{ "SOFT_RESET", SGX_CR_SOFT_RESET },
		{ "CLKGATECTL", SGX_CR_CLKGATECTL },
		{ "CLKGATECTL2", sdev->family->regs->clkgatectl2 },
		{ "CLKGATESTATUS", sdev->family->regs->clkgatestatus },
		{ "EVENT_STATUS", SGX_CR_EVENT_STATUS },
		{ "EVENT_HOST_ENABLE", SGX_CR_EVENT_HOST_ENABLE },
		{ "EVENT_TIMER", SGX_CR_EVENT_TIMER },
		{ "BIF_CTRL", SGX_CR_BIF_CTRL },
	};
	static const struct {
		const char *name;
		u32 reg;
	} master[] = {
		{ "MASTER_CORE", SGX544_CR_MASTER_CORE },
		{ "0x4004", SGX544_CR_MASTER_CLKGATECTL_4004 },
		{ "0x4008", SGX544_CR_MASTER_CLKGATESTATUS_4008 },
		{ "MASTER_CORE_ID", SGX544_CR_MASTER_CORE_ID },
		{ "MASTER_CORE_REVISION", SGX544_CR_MASTER_CORE_REVISION },
		{ "0x4020", SGX544_CR_MASTER_CLKGATECTL_4020 },
		{ "0x4024", SGX544_CR_MASTER_CLKGATESTATUS_4024 },
		{ "MASTER_SOFT_RESET", SGX544_CR_MASTER_SOFT_RESET },
	};
	u32 bad[SGX544MP_MAX_CORES] = {};
	unsigned int cores;
	int idx, err;

	if (!sdev->family->mp)
		return -ENODEV;
	err = pvrsgx_debugfs_hw_get(sdev, &idx);
	if (err)
		return err;
	cr = sdev->cr;
	cores = min(sdev->num_cores, SGX544MP_MAX_CORES);
	seq_printf(m, "cores %u power-ups %u\n", sdev->num_cores, sdev->power_ups);
	for (int i = 0; i < ARRAY_SIZE(master); i++)
		seq_printf(m, "%-20s 0x%04x 0x%08x\n", master[i].name, master[i].reg,
			   sgx_rd(sdev, master[i].reg));

	seq_printf(m, "%-20s %6s %10s", "", "", "bank 0");
	for (unsigned int c = 0; c < cores; c++)
		seq_printf(m, "     core %u", c);
	seq_puts(m, "   reset wrote\n");
	for (int i = 0; i < ARRAY_SIZE(regs); i++) {
		seq_printf(m, "%-20s 0x%04x 0x%08x", regs[i].name, regs[i].reg,
			   sgx_rd(sdev, regs[i].reg));
		for (unsigned int c = 0; c < cores; c++)
			seq_printf(m, " 0x%08x", sgx_rd_core(sdev, c, regs[i].reg));
		seq_puts(m, "\n");
	}
	/* The directory lists, then BIF_BANK0, against what the reset wrote. */
	for (u32 i = 0; i <= lists; i++) {
		u32 reg = i < lists ? sgx_cr_bif_dir_list_base(i) : cr->bif_bank0;
		u32 want = pvrsgx_reset_bif_value(sdev, i);
		char name[32];

		if (i < lists)
			snprintf(name, sizeof(name), "BIF_DIR_LIST_BASE%u", i);
		else
			strscpy(name, "BIF_BANK0");
		seq_printf(m, "%-20s 0x%04x 0x%08x", name, reg, sgx_rd(sdev, reg));
		for (unsigned int c = 0; c < cores; c++) {
			u32 v = sgx_rd_core(sdev, c, reg);

			seq_printf(m, " 0x%08x", v);
			if (v != want)
				bad[c]++;
		}
		seq_printf(m, " 0x%08x\n", want);
	}
	for (unsigned int c = 0; c < cores; c++)
		seq_printf(m, "core %u BIF: %s\n", c, bad[c] ? "differs from the reset" : "ok");
	pvrsgx_debugfs_hw_put(sdev, idx);
	return 0;
}

/*
 * Bring-up, "event_timer": write "<period> [<count>]" to run the host's event
 * timer with its event enabled in bank 0 until the interrupt handler has
 * taken count interrupts (default 10, at most 1000) or a second has passed.
 * The period is in core clocks, at most 0xffffff. Reading shows the last run.
 */
#define EVENT_TIMER_DEFAULT_COUNT	10
#define EVENT_TIMER_MAX_COUNT		1000

static int event_timer_show(struct seq_file *m, void *unused)
{
	struct pvrsgx_device *sdev = m->private;
	const struct pvrsgx_event_timer *t = &sdev->timer;

	seq_printf(m, "last run: period 0x%06x, %u of %u interrupts in %u us\n",
		   t->period, t->got, t->wanted, t->us);
	seq_printf(m, "EVENT_STATUS at the first 0x%08x, after the run 0x%08x\n",
		   t->status, t->status_after);
	seq_printf(m, "timer interrupts since load %d, irqs %d\n", atomic_read(&t->count),
		   atomic_read(&sdev->irq_count));
	return 0;
}

static int event_timer_open(struct inode *inode, struct file *file)
{
	return single_open(file, event_timer_show, inode->i_private);
}

static ssize_t event_timer_write(struct file *file, const char __user *ubuf, size_t len,
				 loff_t *pos)
{
	struct pvrsgx_device *sdev = file_inode(file)->i_private;
	int period, n = EVENT_TIMER_DEFAULT_COUNT;
	char *buf;
	int idx, err, got;

	buf = memdup_user_nul(ubuf, min_t(size_t, len, 64));
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	got = sscanf(buf, "%i %i", &period, &n);
	kfree(buf);
	if (got < 1 || period <= 0 || period > (int)SGX_CR_EVENT_TIMER_PERIOD_MASK || n <= 0 ||
	    n > EVENT_TIMER_MAX_COUNT)
		return -EINVAL;
	err = pvrsgx_debugfs_hw_get(sdev, &idx);
	if (err)
		return err;
	pvrsgx_event_timer_run(sdev, period, n);
	pvrsgx_debugfs_hw_put(sdev, idx);
	return len;
}

static const struct file_operations event_timer_fops = {
	.owner = THIS_MODULE,
	.open = event_timer_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = event_timer_write,
};

static const struct drm_debugfs_info pvrsgx_debugfs_list[] = {
	{ "status", status_show, 0 },
	{ "ctlblk", ctlblk_show, 0 },
	{ "render", render_show, 0 },
	{ "inval_probe", inval_probe_show, 0 },
	{ "fwmap", fwmap_show, 0 },
};

/* The SGX544's job timing (pvrsgx_gputime.c), on no other core yet. */
static const struct drm_debugfs_info pvrsgx_debugfs_sgx544[] = {
	{ "pvrsgx_timer_cal", pvrsgx_gputime_timer_cal_show, 0 },
	{ "pvrsgx_perf_counters", pvrsgx_gputime_perf_show, 0 },
};

static const struct drm_debugfs_info pvrsgx_debugfs_sgx544_jobs[] = {
	{ "pvrsgx_job_times", pvrsgx_gputime_job_times_show, 0 },
};

/* A core in bring-up has no microkernel, so no control blocks or renders. */
static const struct drm_debugfs_info pvrsgx_debugfs_hw_only[] = {
	{ "status", status_show, 0 },
	{ "banks", banks_show, 0 },
};

void pvrsgx_debugfs_init(struct drm_minor *minor)
{
	struct pvrsgx_device *sdev = to_pvrsgx_device(minor->dev);

	if (sdev->family->core == PVRSGX_CORE_SGX544)
		drm_debugfs_add_files(minor->dev, pvrsgx_debugfs_sgx544,
				      ARRAY_SIZE(pvrsgx_debugfs_sgx544));
	if (!sdev->hw_only) {
		drm_debugfs_add_files(minor->dev, pvrsgx_debugfs_list,
				      ARRAY_SIZE(pvrsgx_debugfs_list));
		if (sdev->family->core == PVRSGX_CORE_SGX544) {
			drm_debugfs_add_files(minor->dev, pvrsgx_debugfs_sgx544_jobs,
					      ARRAY_SIZE(pvrsgx_debugfs_sgx544_jobs));
			pvrsgx_tskip_debugfs_init(sdev, minor->debugfs_root);
		}
		return;
	}
	drm_debugfs_add_files(minor->dev, pvrsgx_debugfs_hw_only,
			      ARRAY_SIZE(pvrsgx_debugfs_hw_only));
	debugfs_create_file("event_timer", 0600, minor->debugfs_root, sdev, &event_timer_fops);
	if (sdev->family->edm_task)
		pvrsgx_edm_task_debugfs_init(sdev, minor->debugfs_root);
}
