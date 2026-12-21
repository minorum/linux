// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_print.h>

#include <linux/clk/mt8377.h>
#include <linux/pm_runtime.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_job.h"
#include "pvrsgx_pm.h"
#include "pvrsgx_transfer.h"

/*
 * Runtime PM. The SGX function has no PCI PM capability, so the PCI core keeps
 * it in D0: suspend is the microkernel's power-off (pvrsgx_fw_stop), resume
 * the same full start a reset does. A job on the GPU holds a reference from
 * run_job until it leaves the active list.
 */
#define AUTOSUSPEND_MS	500

/*
 * Parts whose graphics island nothing can power back once it is gated
 * (Clover Trail: ACPI's GFX0 _PS0 only writes GDDS, the island is the P-Unit's
 * APM block and there is no APM hand-over yet). The device then never idles.
 */
static bool island_always_on(const struct pvrsgx_device *sdev)
{
	return sdev->part && (sdev->part->flags & PVRSGX_PART_ISLAND_ALWAYS_ON);
}

int pvrsgx_power_get(struct pvrsgx_device *sdev)
{
	return pm_runtime_resume_and_get(sdev->base.dev);
}

void pvrsgx_power_put(struct pvrsgx_device *sdev, u32 n)
{
	if (!n)
		return;
	pm_runtime_mark_last_busy(sdev->base.dev);
	while (n--)
		pm_runtime_put_autosuspend(sdev->base.dev);
}

/*
 * After probe. The PCI core holds a reference over probe and forbids runtime
 * PM by default; an auxiliary device starts with runtime PM disabled, and its
 * parent (gma500, which powers the graphics island) stays up while it runs.
 */
int pvrsgx_power_init(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	int err;

	if (!sdev->pdev) {
		err = pm_runtime_set_active(dev);
		if (err)
			return err;
	}

	pm_runtime_set_autosuspend_delay(dev, AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_mark_last_busy(dev);
	if (sdev->pdev) {
		pm_runtime_put_autosuspend(dev);
		/*
		 * Without an APM hand-over nothing would bring the island back,
		 * so on these parts runtime PM stays forbidden, as the PCI core
		 * left it: no idle stop, no microkernel stop, and power/control
		 * reads "on" for userspace to see. pvrsgx_runtime_suspend()
		 * still refuses if it is allowed by hand.
		 */
		if (!island_always_on(sdev))
			pm_runtime_allow(dev);
	} else {
		pm_runtime_enable(dev);
		/*
		 * A single-context core is still in bring-up: its power-off and
		 * the state loss of a suspend are untested, so it stays awake.
		 */
		if (pvrsgx_core_single_context(sdev->family)) {
			pm_runtime_get_noresume(dev);
			sdev->pm_pinned = true;
		}
	}
	return 0;
}

/* Undo pvrsgx_power_init after the firmware has stopped. */
void pvrsgx_power_fini(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;

	if (sdev->pdev) {
		pm_runtime_forbid(dev);
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_get_noresume(dev);
	} else {
		if (sdev->of_self_managed)
			pm_runtime_get_noresume(dev);
		else
			pm_runtime_get_sync(dev);
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
		pvrsgx_clocks_disable(sdev);
		pm_runtime_set_suspended(dev);
		pm_runtime_put_noidle(dev);
		if (sdev->pm_pinned) {
			pm_runtime_put_noidle(dev);
			sdev->pm_pinned = false;
		}
	}
}

/* Both under the reset lock: never in the middle of a reset's restart. */
static int pvrsgx_runtime_suspend(struct device *dev)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);

	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE) &&
	    READ_ONCE(sdev->sgx531_pm_trial) == SGX531_PM_TRIAL_SUSPENDING) {
		int err = pvrsgx_sgx531_platform_preflight(sdev);

		if (err)
			return err;
		err = mt8377_mmsys2_gpu_clock_off_receipt(dev, true);
		if (err)
			return err;
		pvrsgx_clocks_disable(sdev);
		err = mt8377_mmsys2_gpu_clock_off_receipt(dev, false);
		if (err && pvrsgx_clocks_enable(sdev))
			dev_err(dev, "SGX531 PLUS failed to recover platform clock ownership\n");
		return err;
	}

	/* Forbidden in pvrsgx_power_init(); allowed by hand, a stop would gate the island. */
	if (pvrsgx_sgx531_retained(sdev) || island_always_on(sdev))
		return -EBUSY;
	mutex_lock(&sdev->reset_lock);
	pvrsgx_fw_stop(sdev);
	pvrsgx_clocks_disable(sdev);
	mutex_unlock(&sdev->reset_lock);
	/*
	 * Power-off resets the BIF: no cached walk can reach retired mappings.
	 * Drain waiters here rather than waiting for unrelated future GPU work.
	 * Outside the reset lock: the callbacks free buffers, which takes their
	 * reservation locks. Nothing queues a waiter now that powered is clear.
	 */
	pvrsgx_ccb_inval_reap(sdev, true);
	return 0;
}

static int pvrsgx_runtime_resume(struct device *dev)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);
	int err = 0;

	if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE) &&
	    (READ_ONCE(sdev->sgx531_pm_trial) == SGX531_PM_TRIAL_RESUMING ||
	     READ_ONCE(sdev->sgx531_pm_trial) == SGX531_PM_TRIAL_SUSPENDING))
		return pvrsgx_clocks_enable(sdev);

	if (pvrsgx_sgx531_retained(sdev))
		return -EBUSY;

	/* A failed start loses the device: run_job then fails every job with -EIO. */
	mutex_lock(&sdev->reset_lock);
	if (sdev->lost)
		goto unlock;
	err = pvrsgx_clocks_enable(sdev);
	if (err)
		goto unlock;
	if (pvrsgx_fw_start(sdev)) {
		drm_err(&sdev->base, "microkernel did not start on resume: device lost\n");
		pvrsgx_fw_stop(sdev);
		pvrsgx_clocks_disable(sdev);
		sdev->lost = true;
	}
unlock:
	mutex_unlock(&sdev->reset_lock);
	return err;
}

/*
 * System sleep. The core loses power, so the microkernel has to stop first and
 * start again after: drain the GPU, then the runtime suspend and resume above.
 * Behind gma500 this runs before its suspend and after its resume, with the
 * graphics island up.
 */
static int pvrsgx_suspend(struct device *dev)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);
	int err;

	if (pvrsgx_sgx531_retained(sdev))
		return -EBUSY;

	/*
	 * Coming back from system sleep means powering the graphics island
	 * again, which nothing can do before the APM hand-over exists
	 * (docs/porting/cores/clovertrail.md). Refusing the sleep is honest:
	 * the alternative is waking up with a dead GPU. Remove the module to
	 * let the machine sleep.
	 */
	if (island_always_on(sdev)) {
		dev_warn_once(dev,
			      "Clover Trail: no APM island hand-over; refusing to sleep (rmmod powervr_sgx first)\n");
		return -EBUSY;
	}

	err = pvrsgx_job_quiesce(sdev);

	if (err)
		return err;
	err = pm_runtime_force_suspend(dev);
	if (err)
		pvrsgx_job_unquiesce(sdev);
	return err;
}

static int pvrsgx_resume(struct device *dev)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);
	int err;

	if (pvrsgx_sgx531_retained(sdev))
		return -EBUSY;
	err = pm_runtime_force_resume(dev);
	pvrsgx_job_unquiesce(sdev);
	return err;
}

const struct dev_pm_ops pvrsgx_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pvrsgx_suspend, pvrsgx_resume)
	RUNTIME_PM_OPS(pvrsgx_runtime_suspend, pvrsgx_runtime_resume, NULL)
};

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_KUNIT_TEST)
#include "tests/pvrsgx_pm_test.c"
#endif
