// SPDX-License-Identifier: GPL-2.0-only
/* CPU1 and its NEON power island on the MT6577/MT8377 Cortex-A9 MPCore. */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of_address.h>
#include <linux/smp.h>
#include <linux/suspend.h>

#include <soc/mediatek/mt6577-resume.h>

#include <asm/cacheflush.h>
#include <asm/cp15.h>
#include <asm/smp_plat.h>
#include <asm/smp_scu.h>

#define MT6577_MCUSYS			0xc0009000
#define MCU_RST_CTL0			0x10
#define MCU_RST_CPU1			BIT(1)
#define MCU_PWR_CTL1			0x24
#define MCU_CPU1_STATE			GENMASK(25, 24)
#define MCU_CPU1_PWR_ON			BIT(15)
#define MCU_CPU1_CTRL			GENMASK(14, 12)
#define MCU_NEON1_PWR_ON		BIT(11)
#define MCU_NEON1_CTRL			GENMASK(10, 8)
#define MCU_CPU1_SRAM_PD		GENMASK(3, 0)
#define MCU_PWR_MON			0xa8
#define MCU_CPU1_WFI			BIT(13)
#define MCU_CPU1_OFF			(MCU_CPU1_STATE | MCU_CPU1_CTRL | \
					 MCU_NEON1_CTRL | MCU_CPU1_SRAM_PD)
#define MCU_CPU1_MASK			(MCU_CPU1_OFF | MCU_CPU1_PWR_ON | MCU_NEON1_PWR_ON)

#define MT6577_BOOTROM			0xc0002000
#define BOOTROM_PWR_CTRL		0x20
#define BOOTROM_PD			BIT(0)
#define BOOTROM_RST_B			BIT(1)
#define BOOTROM_BOOT_ADDR		0x30
#define MT6577_EXCHANGE			0xc011a000
#define EXCHANGE_JUMP			0x00
#define EXCHANGE_KEY			0x08
#define EXCHANGE_CPU1			0x534c4156

static void __iomem *mcusys;
static void __iomem *scu;
static void __iomem *exchange;
static void __iomem *bootrom;
static bool initial_reset = true;
static bool use_exchange;
static u32 saved_boot_addr;

static void __init mt6577_prepare_cpus(unsigned int max_cpus)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "arm,cortex-a9-scu");
	if (!np)
		goto fail;
	scu = of_iomap(np, 0);
	of_node_put(np);
	if (!scu || scu_get_core_count(scu) != 2 || cpu_logical_map(0) != 0 ||
	    cpu_logical_map(1) != 1)
		goto fail;

	mcusys = ioremap(MT6577_MCUSYS, MCU_PWR_MON + 4);
	bootrom = ioremap(MT6577_BOOTROM, BOOTROM_BOOT_ADDR + 4);
	exchange = ioremap(MT6577_EXCHANGE, EXCHANGE_KEY + 4);
	if (!mcusys || !bootrom || !exchange)
		goto fail;

	scu_enable(scu);
	return;

fail:
	pr_err("MT6577: CPU1 power controller unavailable\n");
	if (exchange)
		iounmap(exchange);
	if (bootrom)
		iounmap(bootrom);
	if (scu)
		iounmap(scu);
	if (mcusys)
		iounmap(mcusys);
	mcusys = NULL;
}

/* Each edge is a separate step, including the three per-island controls. */
static void mt6577_mcu_update(unsigned int reg, u32 mask, bool set)
{
	u32 val = readl(mcusys + reg);

	writel(set ? val | mask : val & ~mask, mcusys + reg);
	readl(mcusys + reg);
}

static bool mt6577_cpu1_off(void)
{
	return (readl(mcusys + MCU_PWR_CTL1) & MCU_CPU1_MASK) == MCU_CPU1_OFF &&
	       scu_get_cpu_power_mode(scu, 1) == SCU_PM_POWEROFF;
}

static int mt6577_release_secondary(unsigned int cpu, u32 entry)
{
	u32 ctrl;

	if (cpu != 1 || !mcusys)
		return -ENODEV;
	if (!mt6577_cpu1_off() || (readl(mcusys + MCU_RST_CTL0) & MCU_RST_CPU1))
		return -EBUSY;

	/*
	 * The ROM waits on the exchange words whenever it is powered.
	 * The programmable reset vector only takes over after ROM_PD.
	 * Leave the shared ROM power and reset controls untouched.
	 */
	ctrl = readl(bootrom + BOOTROM_PWR_CTRL);
	use_exchange = !(ctrl & BOOTROM_PD);
	if (use_exchange && (!(ctrl & BOOTROM_RST_B) || readl(exchange + EXCHANGE_KEY) ||
			     readl(exchange + EXCHANGE_JUMP)))
		return -EBUSY;

	if (initial_reset) {
		/* Clear residual CPU1 reset state before the first power up. */
		mt6577_mcu_update(MCU_RST_CTL0, MCU_RST_CPU1, true);
		udelay(10);
		mt6577_mcu_update(MCU_RST_CTL0, MCU_RST_CPU1, false);
		udelay(10);
	}

	if (use_exchange) {
		writel(entry, exchange + EXCHANGE_JUMP);
		writel(EXCHANGE_CPU1, exchange + EXCHANGE_KEY);
		if (readl(exchange + EXCHANGE_KEY) != EXCHANGE_CPU1 ||
		    readl(exchange + EXCHANGE_JUMP) != entry) {
			writel(0, exchange + EXCHANGE_KEY);
			writel(0, exchange + EXCHANGE_JUMP);
			return -EIO;
		}
	} else {
		saved_boot_addr = readl(bootrom + BOOTROM_BOOT_ADDR);
		writel(entry, bootrom + BOOTROM_BOOT_ADDR);
		if (readl(bootrom + BOOTROM_BOOT_ADDR) != entry) {
			writel(saved_boot_addr, bootrom + BOOTROM_BOOT_ADDR);
			return -EIO;
		}
	}

	mt6577_mcu_update(MCU_RST_CTL0, MCU_RST_CPU1, true);
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_CPU1_PWR_ON, true);
	udelay(32);	/* At least one 32 kHz period. */
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_CPU1_SRAM_PD, false);
	mdelay(2);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(13), false);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(12), false);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(14), false);
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_NEON1_PWR_ON, true);
	udelay(32);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(9), false);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(8), false);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(10), false);
	mt6577_mcu_update(MCU_RST_CTL0, MCU_RST_CPU1, false);
	udelay(10);
	scu_cpu_power_enable(scu, cpu);
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_CPU1_STATE, false);

	arch_send_wakeup_ipi_mask(cpumask_of(cpu));
	return 0;
}

static int mt6577_boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	return mt6577_release_secondary(cpu, __pa_symbol(secondary_startup_arm));
}

static void mt6577_secondary_init(unsigned int cpu)
{
	/* The target has fetched the entry and joined the coherent domain. */
	initial_reset = false;
	if (use_exchange) {
		writel(0, exchange + EXCHANGE_KEY);
		writel(0, exchange + EXCHANGE_JUMP);
	} else {
		writel(saved_boot_addr, bootrom + BOOTROM_BOOT_ADDR);
	}
}

#ifdef CONFIG_HOTPLUG_CPU
static void mt6577_cpu_die(unsigned int cpu)
{
	v7_exit_coherency_flush(louis);
	scu_power_mode(scu, SCU_PM_POWEROFF);
	dsb();
	for (;;)
		wfi();
}

static int mt6577_cpu_kill(unsigned int cpu)
{
	u32 val;

	if (cpu != 1 || !mcusys)
		return 0;

	mt6577_mcu_update(MCU_PWR_CTL1, MCU_CPU1_STATE, true);
	/* A request to die alone does not permit removing the supplies. */
	if (read_poll_timeout_atomic(scu_get_cpu_power_mode, val, val == SCU_PM_POWEROFF,
				     1, 100000, false, scu, cpu) ||
	    readl_poll_timeout_atomic(mcusys + MCU_PWR_MON, val, val & MCU_CPU1_WFI,
				      1, 100000))
		return 0;

	mt6577_mcu_update(MCU_PWR_CTL1, BIT(10), true);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(8), true);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(9), true);
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_NEON1_PWR_ON, false);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(14), true);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(12), true);
	mt6577_mcu_update(MCU_PWR_CTL1, BIT(13), true);
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_CPU1_SRAM_PD, true);
	mdelay(2);
	mt6577_mcu_update(MCU_PWR_CTL1, MCU_CPU1_PWR_ON, false);
	return mt6577_cpu1_off();
}
#endif

static const struct smp_operations mt6577_smp_ops __initconst = {
	.smp_prepare_cpus = mt6577_prepare_cpus,
	.smp_boot_secondary = mt6577_boot_secondary,
	.smp_secondary_init = mt6577_secondary_init,
#ifdef CONFIG_HOTPLUG_CPU
	.cpu_die = mt6577_cpu_die,
	.cpu_kill = mt6577_cpu_kill,
#endif
};
CPU_METHOD_OF_DECLARE(mt6577_smp, "mediatek,mt6577-smp", &mt6577_smp_ops);

#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
extern void mt6577_reset_park(void);
extern void mt6577_cpu0_resume(void);

/* Written with translation and caches disabled in resume-mt6577.S. */
struct mt6577_wfi_sample {
	u32 scu, status, cpu_if, dist, l2, aux, cpu1, mode, actlr, sctlr;
	u32 filter_start, filter_end, access, ns_access;
};

struct mt6577_wfi_record {
	struct mt6577_wfi_sample enter, leave;
	u32 continued;
};

static_assert(sizeof(struct mt6577_wfi_sample) == 56);
static_assert(offsetof(struct mt6577_wfi_sample, mode) == 28);
static_assert(offsetof(struct mt6577_wfi_sample, filter_start) == 40);
static_assert(offsetof(struct mt6577_wfi_record, continued) == 112);
struct mt6577_wfi_record mt6577_wfi_trace __aligned(64);

bool mt6577_check_cpu0_wfi(bool shutdown)
{
	const struct mt6577_wfi_sample *a = &mt6577_wfi_trace.enter;
	const struct mt6577_wfi_sample *b = &mt6577_wfi_trace.leave;

	pm_pr_dbg("mt6577: WFI continued=%u scu=%x/%x status=%x/%x cpu=%x/%x dist=%x/%x\n",
		  mt6577_wfi_trace.continued, a->scu, b->scu, a->status, b->status,
		  a->cpu_if, b->cpu_if, a->dist, b->dist);
	pm_pr_dbg("mt6577: WFI l2=%x/%x aux=%x/%x cpu1=%x/%x mode=%x/%x actlr=%x/%x sctlr=%x/%x\n",
		  a->l2, b->l2, a->aux, b->aux, a->cpu1, b->cpu1, a->mode, b->mode,
		  a->actlr, b->actlr, a->sctlr, b->sctlr);

	if (!(a->scu & BIT(0)) || a->l2 || b->l2 || !a->dist || !a->cpu_if ||
	    ((a->sctlr | b->sctlr) & (CR_M | CR_C)) ||
	    (a->cpu1 & MCU_CPU1_MASK) != MCU_CPU1_OFF || a->cpu1 != b->cpu1)
		return false;
	if (!shutdown)
		return mt6577_wfi_trace.continued == 1 && !a->mode && !memcmp(a, b, sizeof(*a));

	/*
	 * Neither the absence of a branch past WFI nor the reset vector
	 * alone proves loss of the shared state. Check multiple independently
	 * reset blocks before accepting the powered-down case.
	 */
	return !mt6577_wfi_trace.continued && (a->mode & 3) == 3 &&
	       !(b->scu & BIT(0)) && !b->cpu_if && !b->dist && a->aux != b->aux &&
	       (a->actlr & BIT(6)) && !(b->actlr & BIT(6)) &&
	       readl(scu) == a->scu && readl(scu + 8) == a->status &&
	       readl(scu + 0x40) == a->filter_start && readl(scu + 0x44) == a->filter_end &&
	       readl(scu + 0x50) == a->access && readl(scu + 0x54) == a->ns_access;
}

static bool vector_ready;

bool mt6577_cpu0_vector_ready(void)
{
	return READ_ONCE(vector_ready) && irqs_disabled() && !raw_smp_processor_id() &&
	       mt6577_cpu1_off() && !readl(exchange + EXCHANGE_KEY) &&
	       !readl(exchange + EXCHANGE_JUMP) && readl(bootrom + BOOTROM_PWR_CTRL) == 0x203 &&
	       readl(bootrom + BOOTROM_BOOT_ADDR) == __pa_symbol(mt6577_reset_park);
}

/*
 * ROM_PD latches until reset. Install a stackless parking entry before
 * setting it. CPU1 subsequently uses the normal direct-vector hotplug
 * path, which restores this entry after secondary_startup_arm.
 */
int mt6577_prepare_cpu0_vector(void)
{
	u32 park = __pa_symbol(mt6577_reset_park);
	u32 ctrl, addr;

	if (READ_ONCE(vector_ready))
		return mt6577_cpu0_vector_ready() ? 0 : -EBUSY;
	if (!mcusys || initial_reset || !irqs_disabled() || raw_smp_processor_id() ||
	    !mt6577_cpu1_off() || (readl(mcusys + MCU_RST_CTL0) & MCU_RST_CPU1) ||
	    readl(exchange + EXCHANGE_KEY) || readl(exchange + EXCHANGE_JUMP))
		return -EBUSY;
	ctrl = readl(bootrom + BOOTROM_PWR_CTRL);
	addr = readl(bootrom + BOOTROM_BOOT_ADDR);
	if (ctrl != 0x202 || addr != 0xffff0000)
		return -EBUSY;
	writel(park, bootrom + BOOTROM_BOOT_ADDR);
	if (readl(bootrom + BOOTROM_BOOT_ADDR) != park)
		goto restore;
	writel(ctrl | BOOTROM_PD, bootrom + BOOTROM_PWR_CTRL);
	if (readl(bootrom + BOOTROM_PWR_CTRL) != (ctrl | BOOTROM_PD))
		goto restore;
	WRITE_ONCE(vector_ready, true);
	return mt6577_cpu0_vector_ready() ? 0 : -EIO;

restore:
	/* The original ROM address is valid only if the ROM stayed on. */
	if (readl(bootrom + BOOTROM_PWR_CTRL) == ctrl)
		writel(addr, bootrom + BOOTROM_BOOT_ADDR);
	return -EIO;
}

/* Only replace our own target. The CPU0 stack is live inside cpu_suspend(). */
int mt6577_set_cpu0_resume(bool arm)
{
	u32 park = __pa_symbol(mt6577_reset_park);
	u32 resume = __pa_symbol(mt6577_cpu0_resume);
	u32 target = arm ? resume : park;

	if (!READ_ONCE(vector_ready) || !irqs_disabled() || raw_smp_processor_id() ||
	    !mt6577_cpu1_off() || readl(exchange + EXCHANGE_KEY) ||
	    readl(exchange + EXCHANGE_JUMP) || readl(bootrom + BOOTROM_PWR_CTRL) != 0x203 ||
	    readl(bootrom + BOOTROM_BOOT_ADDR) != (arm ? park : resume))
		return -EBUSY;
	if (arm)
		memset(&mt6577_wfi_trace, 0, sizeof(mt6577_wfi_trace));
	writel(target, bootrom + BOOTROM_BOOT_ADDR);
	if (readl(bootrom + BOOTROM_BOOT_ADDR) != target)
		return -EIO;
	pm_pr_dbg("mt6577: CPU0 vector=%x arm=%d\n", target, arm);
	return 0;
}

#if defined(CONFIG_KUNIT) && defined(CONFIG_MTK_MT8377_RESUME_TEST)
#include "platsmp-mt6577-test.c"
#endif
#endif
