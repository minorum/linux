// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

#include <drm/drm_print.h>

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_device.h"
#include "pvrsgx_drv.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_job.h"
#include "pvrsgx_pm.h"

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
void pvrsgx_power_init(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;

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
		 * still refuses if it is allowed by hand. The SGX535 stays
		 * awake too: its power-off and resume are untried.
		 */
		if (!island_always_on(sdev) && sdev->family->core != PVRSGX_CORE_SGX535)
			pm_runtime_allow(dev);
	} else {
		pm_runtime_set_active(dev);
		pm_runtime_enable(dev);
		/*
		 * A single-context core is still in bring-up: its power-off and
		 * the state loss of a suspend are untested, so it stays awake. So
		 * does an MP core running a microkernel (the SGX544, stage 5).
		 */
		if (pvrsgx_core_single_context(sdev->family) ||
		    (sdev->family->core == PVRSGX_CORE_SGX544 && !sdev->hw_only)) {
			pm_runtime_get_noresume(dev);
			sdev->pm_pinned = true;
		}
	}
}

/* Before remove: undo pvrsgx_power_init, with the device awake. */
void pvrsgx_power_fini(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;

	if (sdev->pdev) {
		pm_runtime_forbid(dev);
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_get_noresume(dev);
	} else {
		pm_runtime_get_sync(dev);
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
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

	/* None while a device is only being identified (pvrsgx_of.c). */
	if (!sdev)
		return 0;
	/* Forbidden in pvrsgx_power_init(); allowed by hand, a stop would gate the island. */
	if (island_always_on(sdev))
		return -EBUSY;
	/* Lost too: after a failed start the clocks are still on (fw_stop's second branch). */
	mutex_lock(&sdev->reset_lock);
	if (sdev->hw_only)
		pvrsgx_hw_stop(sdev);
	else
		pvrsgx_fw_stop(sdev);
	mutex_unlock(&sdev->reset_lock);
	/* A device tree SoC's own GPU clocks and reset, if it has them; the domain follows. */
	pvrsgx_of_power_off(sdev);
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
	int err;

	if (!sdev)
		return 0;
	err = pvrsgx_of_power_on(sdev);
	if (err)
		return err;
	/* A failed start loses the device: run_job then fails every job with -EIO. */
	mutex_lock(&sdev->reset_lock);
	if (sdev->hw_only) {
		/* The whole power-up order again: nothing survives a power-off. */
		if (!sdev->lost)
			pvrsgx_hw_start(sdev);
	} else if (!sdev->lost && pvrsgx_fw_restart(sdev)) {
		drm_err(&sdev->base, "microkernel did not start on resume: device lost\n");
		pvrsgx_fw_stop(sdev);
		sdev->lost = true;
	}
	mutex_unlock(&sdev->reset_lock);
	return 0;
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

	/* A bring-up core runs no jobs. */
	if (!sdev->hw_only) {
		err = pvrsgx_job_quiesce(sdev);
		if (err)
			return err;
	}
	err = pm_runtime_force_suspend(dev);
	if (err && !sdev->hw_only)
		pvrsgx_job_unquiesce(sdev);
	return err;
}

static int pvrsgx_resume(struct device *dev)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);
	int err = pm_runtime_force_resume(dev);
	unsigned long flags;

	/* Powered up again: no render yet (DRM_POWERVR_SGX_STATE_RENDERED). */
	spin_lock_irqsave(&sdev->fence_lock, flags);
	sdev->renders_at_power_up = sdev->renders_done;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	if (!sdev->hw_only)
		pvrsgx_job_unquiesce(sdev);
	return err;
}

const struct dev_pm_ops pvrsgx_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pvrsgx_suspend, pvrsgx_resume)
	RUNTIME_PM_OPS(pvrsgx_runtime_suspend, pvrsgx_runtime_resume, NULL)
};

#if IS_ENABLED(CONFIG_PM_DEVFREQ)
/*
 * The core clock's rate, on a device tree SoC whose GPU node has an operating
 * point table. The clock may only change while it is off (the MT8377's mux
 * refuses otherwise), and the microkernel's timer follows it, so a change is a
 * runtime suspend and resume with the new rate between them, once the jobs on
 * the GPU are done. That costs a microkernel start: enough for a limit set by
 * the thermal framework or the user, too much for a governor that follows the
 * load, so no load is reported.
 */
static int pvrsgx_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	int err, resume_err;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	err = 0;
	if (clk_get_rate(sdev->soc.core_clk) == *freq)
		goto put_opp;

	/* Awake throughout, so that neither runtime PM callback runs meanwhile. */
	err = pvrsgx_power_get(sdev);
	if (err)
		goto put_opp;
	err = pvrsgx_job_quiesce(sdev);
	if (err)
		goto put_power;
	err = pvrsgx_runtime_suspend(dev);
	if (!err) {
		err = dev_pm_opp_set_opp(dev, opp);
		/* At the old rate when the new one was refused. */
		resume_err = pvrsgx_runtime_resume(dev);
		if (resume_err) {
			drm_err(&sdev->base, "no clocks after a rate change: device lost\n");
			sdev->lost = true;
			err = resume_err;
		}
	}
	pvrsgx_job_unquiesce(sdev);
put_power:
	pvrsgx_power_put(sdev, 1);
put_opp:
	dev_pm_opp_put(opp);
	return err;
}

static int pvrsgx_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct pvrsgx_device *sdev = dev_get_drvdata(dev);

	*freq = clk_get_rate(sdev->soc.core_clk);
	return 0;
}

/* After probe: the first change may come at once, and stops and starts the GPU. */
int pvrsgx_devfreq_init(struct pvrsgx_device *sdev)
{
	struct device *dev = sdev->base.dev;
	struct devfreq_dev_profile *profile;
	struct devfreq *df;
	int err;

	if (sdev->hw_only || !sdev->soc.core_clk ||
	    !device_property_present(dev, "operating-points-v2"))
		return 0;
	err = devm_pm_opp_set_clkname(dev, "core");
	if (err)
		return err;
	err = devm_pm_opp_of_add_table(dev);
	if (err)
		return err;
	profile = devm_kzalloc(dev, sizeof(*profile), GFP_KERNEL);
	if (!profile)
		return -ENOMEM;
	profile->initial_freq = clk_get_rate(sdev->soc.core_clk);
	profile->target = pvrsgx_devfreq_target;
	profile->get_cur_freq = pvrsgx_devfreq_get_cur_freq;
	profile->is_cooling_device = device_property_present(dev, "#cooling-cells");
	df = devfreq_add_device(dev, profile, DEVFREQ_GOV_PERFORMANCE, NULL);
	if (IS_ERR(df))
		return PTR_ERR(df);
	sdev->devfreq = df;
	return 0;
}

/* Before remove and shutdown, while the GPU can still be stopped and started. */
void pvrsgx_devfreq_fini(struct pvrsgx_device *sdev)
{
	if (sdev->devfreq)
		devfreq_remove_device(sdev->devfreq);
	sdev->devfreq = NULL;
}
#endif

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_pm_test.c"
#endif
