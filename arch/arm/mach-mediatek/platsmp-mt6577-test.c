// SPDX-License-Identifier: GPL-2.0-only
/* Manual, storage-free RAM test of a powered reset into a saved CPU1 context. */
#include <kunit/test.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/irqchip/arm-gic.h>
#include <linux/moduleparam.h>
#include <linux/stop_machine.h>
#include <linux/tick.h>
#include <asm/suspend.h>

extern void mt6577_cpu1_resume(void);

static bool resume_arm;
module_param(resume_arm, bool, 0600);
MODULE_PARM_DESC(resume_arm, "Permit one CPU1 power-down and ARM resume test");
static bool vector_arm;
module_param(vector_arm, bool, 0600);
MODULE_PARM_DESC(vector_arm, "Select the direct reset vector until system reset");

struct mt6577_resume {
	int ready, resumed;
	bool vector;
	u32 rom, jump, addr;
	u32 before, off, entry, key, after, parked;
	u32 aux, resumed_aux, ctrl, resumed_ctrl;
};

static bool mt6577_resume_ready(bool vector)
{
	return mcusys && !initial_reset && scu_get_cpu_power_mode(scu, 1) == SCU_PM_NORMAL &&
	       (readl(mcusys + MCU_PWR_CTL1) & MCU_CPU1_MASK) ==
			(MCU_CPU1_PWR_ON | MCU_NEON1_PWR_ON) &&
	       !(readl(mcusys + MCU_RST_CTL0) & MCU_RST_CPU1) &&
	       readl(bootrom + BOOTROM_PWR_CTRL) == (vector ? 0x203 : 0x202) &&
	       readl(bootrom + BOOTROM_BOOT_ADDR) ==
			(vector ? __pa_symbol(mt6577_reset_park) : 0xffff0000) &&
	       !readl(exchange + EXCHANGE_KEY) && !readl(exchange + EXCHANGE_JUMP);
}

/* Only CPU0 can remove power. It also checks the SCU request and actual WFI. */
static int notrace mt6577_resume_finish(unsigned long arg)
{
	struct mt6577_resume *state = (void *)arg;
	int ret;

	ret = gic_cpu_if_down(0);
	if (ret)
		return ret;
	smp_store_release(&state->ready, 1);
	mt6577_cpu_die(1);
	return -EIO;
}

static int mt6577_resume_secondary(struct mt6577_resume *state)
{
	unsigned long flags;
	int ret, pm;

	raw_local_save_flags(flags);
	local_fiq_disable();
	tick_suspend_local();
	ret = cpu_pm_enter();
	if (!ret) {
		state->aux = get_auxcr();
		state->ctrl = get_cr();
		ret = cpu_suspend((unsigned long)state, mt6577_resume_finish);
		if (!ret) {
			state->rom = readl(bootrom + BOOTROM_PWR_CTRL);
			state->addr = readl(bootrom + BOOTROM_BOOT_ADDR);
			state->jump = readl(exchange + EXCHANGE_JUMP);
			state->key = readl(exchange + EXCHANGE_KEY);
			state->entry = use_exchange ? state->jump : state->addr;
			/* CPU0 owns vector cleanup even if CPU1 fails to return. */
			if (use_exchange)
				mt6577_secondary_init(1);
			state->resumed_aux = get_auxcr();
			state->resumed_ctrl = get_cr();
			smp_store_release(&state->resumed, 1);
		}
		pm = cpu_pm_exit();
		if (!ret)
			ret = pm;
	}
	if (ret && !READ_ONCE(state->ready))
		smp_store_release(&state->ready, ret);
	tick_resume_local();
	if (!(flags & PSR_F_BIT))
		local_fiq_enable();
	return ret;
}

/*
 * ROM_PD stayed set after the CPU returned, even after a bounded poll.
 * Leave a stackless parking entry until the next whole-system reset.
 * Revert to the exchange only if the ROM never accepted the selection.
 */
static int mt6577_resume_vector(struct mt6577_resume *state, u32 entry)
{
	u32 ctrl = readl(bootrom + BOOTROM_PWR_CTRL);
	u32 addr = readl(bootrom + BOOTROM_BOOT_ADDR);
	int resumed, ret;

	if (ctrl != 0x202 || addr != 0xffff0000 || !mt6577_cpu1_off() ||
	    readl(exchange + EXCHANGE_JUMP) || readl(exchange + EXCHANGE_KEY))
		return -EBUSY;
	writel(entry, bootrom + BOOTROM_BOOT_ADDR);
	if (readl(bootrom + BOOTROM_BOOT_ADDR) != entry)
		goto exchange;
	writel(ctrl | BOOTROM_PD, bootrom + BOOTROM_PWR_CTRL);
	if (readl(bootrom + BOOTROM_PWR_CTRL) != (ctrl | BOOTROM_PD))
		goto exchange;
	if (readl(bootrom + BOOTROM_BOOT_ADDR) != entry)
		return -EIO;
	ret = mt6577_release_secondary(1, entry);
	if (ret)
		return ret;
	ret = read_poll_timeout_atomic(smp_load_acquire, resumed, resumed,
				       1, 100000, false, &state->resumed);
	if (ret)
		return ret;
	writel(__pa_symbol(mt6577_reset_park), bootrom + BOOTROM_BOOT_ADDR);
	state->parked = readl(bootrom + BOOTROM_BOOT_ADDR);
	return state->parked == __pa_symbol(mt6577_reset_park) ? 0 : -EIO;

exchange:
	if (readl(bootrom + BOOTROM_PWR_CTRL) != ctrl)
		return -EIO;
	writel(addr, bootrom + BOOTROM_BOOT_ADDR);
	if (readl(bootrom + BOOTROM_BOOT_ADDR) == addr && mt6577_cpu1_off())
		mt6577_release_secondary(1, entry);
	return -EIO;
}

static int mt6577_resume_stop(void *data)
{
	struct mt6577_resume *state = data;
	int ready, ret;

	if (smp_processor_id())
		return mt6577_resume_secondary(state);

	ret = read_poll_timeout_atomic(smp_load_acquire, ready, ready != 0,
				       1, 100000, false, &state->ready);
	if (ret || ready != 1)
		return ret ?: -ECANCELED;
	if (!mt6577_cpu_kill(1))
		return -EIO;
	state->off = readl(mcusys + MCU_PWR_CTL1);
	if (state->vector)
		return mt6577_resume_vector(state, __pa_symbol(mt6577_cpu1_resume));
	return mt6577_release_secondary(1, __pa_symbol(mt6577_cpu1_resume));
}

static int mt6577_resume_pair(struct mt6577_resume *state)
{
	int ret;

	guard(cpus_read_lock)();
	if (num_online_cpus() != 2 || !cpu_online(0) || !cpu_online(1) ||
	    !mt6577_resume_ready(false))
		return -EBUSY;
	state->before = readl(mcusys + MCU_PWR_CTL1);
	ret = stop_machine_cpuslocked(mt6577_resume_stop, state, cpu_online_mask);
	state->after = readl(mcusys + MCU_PWR_CTL1);
	if (!ret && !mt6577_resume_ready(state->vector))
		return -EIO;
	return ret;
}

static void mt6577_resume_test(struct kunit *test)
{
	struct mt6577_resume r = {};
	int ret;

	r.vector = xchg(&vector_arm, false);
	if (!xchg(&resume_arm, false) || !of_machine_is_compatible("modecom,freetab8001")) {
		kunit_skip(test, "requires the guarded RAM test");
		return;
	}

	ret = mt6577_resume_pair(&r);
	if (r.vector)
		kunit_info(test, "ack=%d park=%x\n", r.resumed, r.parked);
	kunit_info(test, "vector=%d rom=%x addr=%x jump=%x\n", r.vector, r.rom, r.addr, r.jump);
	kunit_info(test, "power=%x,%x,%x key=%x entry=%x expected=%x actlr=%x,%x sctlr=%x,%x\n",
		   r.before, r.off, r.after, r.key, r.entry, (u32)__pa_symbol(mt6577_cpu1_resume),
		   r.aux, r.resumed_aux, r.ctrl, r.resumed_ctrl);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, r.before, r.after);
	KUNIT_ASSERT_EQ(test, r.off & MCU_CPU1_MASK, MCU_CPU1_OFF);
	KUNIT_ASSERT_EQ(test, r.resumed, 1);
	KUNIT_ASSERT_EQ(test, r.rom, r.vector ? 0x203 : 0x202);
	KUNIT_ASSERT_EQ(test, r.key, r.vector ? 0 : EXCHANGE_CPU1);
	KUNIT_ASSERT_EQ(test, r.jump, r.vector ? 0 : r.entry);
	KUNIT_ASSERT_EQ(test, r.addr, r.vector ? r.entry : 0xffff0000);
	KUNIT_ASSERT_EQ(test, r.entry, (u32)__pa_symbol(mt6577_cpu1_resume));
	KUNIT_ASSERT_EQ(test, r.aux, r.resumed_aux);
	KUNIT_ASSERT_EQ(test, r.ctrl, r.resumed_ctrl);
	if (r.vector)
		WRITE_ONCE(vector_ready, true);
}

static struct kunit_case mt6577_resume_cases[] = {
	KUNIT_CASE(mt6577_resume_test),
	{}
};

static struct kunit_suite mt6577_resume_suite = {
	.name = "mt6577-cpu1-resume",
	.test_cases = mt6577_resume_cases,
};
kunit_test_suite(mt6577_resume_suite);
