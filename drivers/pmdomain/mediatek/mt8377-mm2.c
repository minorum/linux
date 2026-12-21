// SPDX-License-Identifier: GPL-2.0-only
/* MT8377 sleep controller. This predates the dual-power-bit SCPSYS. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/syscon.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <soc/mediatek/mt8377-infracfg.h>

#include <dt-bindings/interrupt-controller/arm-gic.h>
#include <dt-bindings/power/mediatek,mt8377-power.h>

#if defined(CONFIG_ARM) && defined(CONFIG_SUSPEND)
#include <asm/proc-fns.h>
#endif

#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
#include <asm/cp15.h>
#include <asm/hardware/cache-l2x0.h>
#include <asm/outercache.h>
#include <asm/suspend.h>
#include <asm/system_misc.h>
#include <soc/mediatek/mt6577-resume.h>
#endif

#define SC_PWR_CON(id)		(0x200 + 4 * (id))
#define SC_PWR_STA		0x520
#define PWR_RST_B		BIT(0)
#define PWR_ISO			BIT(1)
#define PWR_ON			BIT(2)
#define PWR_MEM_OFF		BIT(3)
#define PWR_CLK_DIS		BIT(4)
#define PWR_MEM_SLP_B		BIT(5)
#define PWR_SW_CTRL		BIT(7)
#define PWR_MEM_CTRL_SEL	BIT(14)
#define PWR_STATE_MASK		(PWR_RST_B | PWR_ISO | PWR_ON | PWR_MEM_OFF | PWR_CLK_DIS)
#define PWR_STATE_ON		(PWR_ON | PWR_RST_B)
#define PWR_STATE_OFF		(PWR_ISO | PWR_MEM_OFF | PWR_CLK_DIS)

#define INFRA_MIPI_CON		0x890
#define MIPI_TX_EN		BIT(8)
#define MIPI_RX_EN		BIT(12)
#define MM1_CG_STA(n)		(0x00 + (n) * 4)
#define MM1_CG_SET(n)		(0x10 + (n) * 4)

static const u32 mt8377_mm1_gates[] = { GENMASK(8, 0), U32_MAX, GENMASK(8, 0) };

static const char * const mt8377_domain_names[] = {
	[MT8377_POWER_DOMAIN_CPU] = "cpu",
	[MT8377_POWER_DOMAIN_DBG] = "dbg",
	[MT8377_POWER_DOMAIN_CPUSYS] = "cpusys",
	[MT8377_POWER_DOMAIN_NEON] = "neon",
	[MT8377_POWER_DOMAIN_MM1] = "mm1",
	[MT8377_POWER_DOMAIN_MM2] = "mm2",
};

struct mt8377_domain {
	struct generic_pm_domain genpd;
	struct device *dev;
	void __iomem *control;
	void __iomem *status;
	struct regmap *mmsys;
	struct regmap *infracfg;
	struct reset_control *top_reset;
	struct clk *mm_clk;
	struct clk *gdc_clk;
	u32 mask;
	bool clk_held;
	bool fault;
};

struct mt8377_sc {
	void __iomem *base;
	struct regmap *pericfg;
	struct irq_domain *sysirq;
	bool sleep_fault;
	struct genpd_onecell_data data;
	struct generic_pm_domain *domains[ARRAY_SIZE(mt8377_domain_names)];
	struct mt8377_domain pd[ARRAY_SIZE(mt8377_domain_names)];
};

static void mt8377_update(struct mt8377_domain *pd, u32 mask, u32 value)
{
	writel((readl(pd->control) & ~mask) | value, pd->control);
}

/*
 * Each MM1 client owns its state across context loss. Never power down
 * with a live firmware gate or MIPI interface, even if genpd has no users.
 * The LCD EMI status bit follows LARB0 on MT8377. Do not write it directly.
 */
static int mt8377_mm1_check(struct mt8377_domain *pd, bool init)
{
	unsigned int i;
	u32 val, mask;
	int ret;

	if (!init) {
		ret = regmap_read(pd->infracfg, INFRA_MIPI_CON, &val);
		if (ret)
			return ret;
		if (val & (MIPI_TX_EN | MIPI_RX_EN))
			return -EBUSY;
	}

	for (i = 0; i < ARRAY_SIZE(mt8377_mm1_gates); i++) {
		mask = mt8377_mm1_gates[i];
		if (init) {
			ret = regmap_write(pd->mmsys, MM1_CG_SET(i), mask);
			if (ret)
				return ret;
		}
		ret = regmap_read(pd->mmsys, MM1_CG_STA(i), &val);
		if (ret)
			return ret;
		if (i == 2)
			mask |= BIT(9);
		if ((val & mask) != mask)
			return init ? -EIO : -EBUSY;
	}
	return 0;
}

static int mt8377_set_power(struct mt8377_domain *pd, bool on)
{
	u32 status, state = on ? PWR_STATE_ON : PWR_STATE_OFF;
	int ret;

	mt8377_update(pd, PWR_SW_CTRL, PWR_SW_CTRL);
	if (on) {
		mt8377_update(pd, PWR_ON | PWR_MEM_OFF, PWR_ON);
		mt8377_update(pd, PWR_CLK_DIS, 0);
		mt8377_update(pd, PWR_ISO, 0);
		mt8377_update(pd, PWR_RST_B, PWR_RST_B);
	} else {
		mt8377_update(pd, PWR_ISO, PWR_ISO);
		mt8377_update(pd, PWR_MEM_OFF, PWR_MEM_OFF);
		mt8377_update(pd, PWR_RST_B | PWR_CLK_DIS, PWR_CLK_DIS);
		mt8377_update(pd, PWR_ON, 0);
	}

	ret = readl_poll_timeout(pd->status, status, !!(status & pd->mask) == on,
				 10, 10000);
	if (ret)
		return ret;

	if ((readl(pd->control) & PWR_STATE_MASK) != state)
		return -EIO;

	/* Establish the gated reset state before genpd resumes the first client. */
	if (on && pd->mmsys)
		return mt8377_mm1_check(pd, true);

	return 0;
}

/* TOPRGU reset is separate from the local isolation/power sequence. */
static int mt8377_check_reset(struct mt8377_domain *pd)
{
	int ret = reset_control_status(pd->top_reset);

	return ret > 0 ? -EBUSY : ret;
}

/*
 * Both islands need TOP_MM while changing power and while powered.
 * Keep the parent prepared throughout. Taking one enable per island
 * lets CCF arbitrate the gate against the other island and leaf users.
 */
static int mt8377_mm_clk_get(struct mt8377_domain *pd)
{
	int ret;

	if (!pd->mm_clk || pd->clk_held)
		return 0;

	ret = clk_enable(pd->mm_clk);
	if (ret)
		return ret;

	ret = clk_enable(pd->gdc_clk);
	if (ret) {
		clk_disable(pd->mm_clk);
		return ret;
	}

	pd->clk_held = true;
	return 0;
}

static void mt8377_mm_clk_put(void *data)
{
	struct mt8377_domain *pd = data;

	if (pd->clk_held) {
		clk_disable(pd->gdc_clk);
		clk_disable(pd->mm_clk);
		pd->clk_held = false;
	}
}

static int mt8377_transition(struct generic_pm_domain *genpd, bool on)
{
	struct mt8377_domain *pd = container_of(genpd, struct mt8377_domain, genpd);
	int ret;

	if (pd->fault)
		return -EIO;
	ret = mt8377_check_reset(pd);
	if (ret)
		return ret;
	if (!on && pd->mmsys) {
		ret = mt8377_mm1_check(pd, false);
		if (ret)
			return ret;
	}

	if (on) {
		ret = mt8377_mm_clk_get(pd);
		if (ret)
			return ret;
	}
	ret = mt8377_set_power(pd, on);
	if (!ret) {
		if (!on)
			mt8377_mm_clk_put(pd);
		if (IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE) &&
		    pd->mask == BIT(MT8377_POWER_DOMAIN_MM2))
			dev_info(pd->dev, "MM2 power %s readback: control %#x status %#x\n",
				 on ? "on" : "off", readl(pd->control), readl(pd->status));
		else
			dev_dbg(pd->dev, "%s %s readback: control %#x status %#x\n",
				genpd->name, on ? "on" : "off", readl(pd->control),
				readl(pd->status));
		return 0;
	}

	dev_err(pd->dev, "%s power %s failed: %d, control %#x status %#x\n",
		genpd->name, on ? "on" : "off", ret, readl(pd->control), readl(pd->status));
	if (mt8377_set_power(pd, !on)) {
		pd->fault = true;
		dev_err(pd->dev, "cannot restore %s, blocking transitions\n", genpd->name);
	} else if (on) {
		/* Returning to a known off state releases our enable. */
		mt8377_mm_clk_put(pd);
	}
	return ret;
}

static int mt8377_power_on(struct generic_pm_domain *genpd)
{
	return mt8377_transition(genpd, true);
}

static int mt8377_power_off(struct generic_pm_domain *genpd)
{
	return mt8377_transition(genpd, false);
}

static int mt8377_domain_init(struct device *dev, struct mt8377_domain *pd,
			      unsigned int id, void __iomem *ctrl, void __iomem *status)
{
	bool on = readl(status) & BIT(id);
	int ret;

	pd->dev = dev;
	pd->control = ctrl;
	pd->status = status;
	pd->mask = BIT(id);
	pd->genpd.name = mt8377_domain_names[id];

	/*
	 * CPU complexes can only be switched by the low-power entry code.
	 * Keep MM1 on with older DTs that lack gate and PHY state.
	 * Never describe an unpowered domain as on.
	 */
	if (id < MT8377_POWER_DOMAIN_MM1) {
		if (!on)
			return dev_err_probe(dev, -EIO, "%s is unexpectedly off\n",
					     pd->genpd.name);
		pd->genpd.flags = GENPD_FLAG_ALWAYS_ON;
	} else {
		if (of_property_present(dev->of_node, "resets")) {
			pd->top_reset = devm_reset_control_get_exclusive(dev, pd->genpd.name);
			if (IS_ERR(pd->top_reset))
				return dev_err_probe(dev, PTR_ERR(pd->top_reset),
						     "Cannot own %s reset\n", pd->genpd.name);
			ret = mt8377_check_reset(pd);
			if (ret)
				return dev_err_probe(dev, ret, "%s reset unavailable\n",
						     pd->genpd.name);
		}
		if (pd->mm_clk) {
			ret = devm_add_action_or_reset(dev, mt8377_mm_clk_put, pd);
			if (ret)
				return ret;
			if (on) {
				ret = mt8377_mm_clk_get(pd);
				if (ret)
					return ret;
			}
		}
		pd->genpd.power_on = mt8377_power_on;
		pd->genpd.power_off = mt8377_power_off;
		if (id == MT8377_POWER_DOMAIN_MM1 && !pd->mmsys) {
			pd->genpd.flags = GENPD_FLAG_ALWAYS_ON;
			if (!on) {
				ret = mt8377_power_on(&pd->genpd);
				if (ret)
					return ret;
				on = true;
			}
		}
	}

	return pm_genpd_init(&pd->genpd, NULL, !on);
}

#if defined(CONFIG_ARM) && defined(CONFIG_SUSPEND)
#define SC_CLK_SETTLE			0x100
#define SC_CLK_CON			0x300
#define SC_CLK_DVS_AP			BIT(17)
#define SC_CLK_IDLE_CHECK		BIT(7)
#define SC_CLK_SRCLKEN_FORCE		BIT(1)
#define SC_MD_INTF_CON			0x308
#define SC_MD_INTF_OVERRIDE		GENMASK(5, 0)
#define SC_MD_INTF_STS			0x30c
#define SC_PERI_CON			0x500
#define SC_PERI_HANDSHAKE		BIT(7)
#define SC_PERI_PAUSE_DEFAULT		1
#define SC_APMCU_PWRCTL			0x600
#define SC_AP_DVFS_CON			0x610
#define SC_TIMER_CON			0x700
#define SC_TIMER_EN			BIT(0)
#define SC_TIMER_DOWN			BIT(1)
#define SC_TIMER_DBG			BIT(2)
#define SC_TIMER_CMD			0x710
#define SC_CMD_KEY			(0x6575U << 16)
#define SC_CMD_CONWR			BIT(15)
#define SC_CMD_CNTWR			BIT(13)
#define SC_CMD_WR			BIT(2)
#define SC_CMD_PAUSE			BIT(0)
#define SC_TIMER_STA			0x720
#define SC_CMD_CPL			BIT(1)
#define SC_FINAL_PAUSE			0x730
#define SC_PAUSE			0x740
#define SC_DBG_WAKEUP			0x750
#define SC_WAKEUP_SRC			0x800
#define SC_WAKEUP_MASK			0x810
#define SC_ISR_MASK			0x900
#define SC_ISR_STATUS			0x904
#define SC_ISR_PAUSE			BIT(2)
#define SC_ISR_ABORT			BIT(1)
#define SC_ISR_TIMER			BIT(0)
#define SC_ISR_ALL			GENMASK(2, 0)
#define PERI_PDN0			0x10
/* Union of E1/E2 sleep blockers, restricted to AP-controlled gates. */
#define PERI_SLEEP_GATES		(GENMASK(30, 28) | GENMASK(26, 23) | \
					 BIT(19) | BIT(12) | GENMASK(10, 9) | BIT(0))

static struct mt8377_sc *sleep_sc;

/*
 * Optional backstop for diagnosing a lost external wake. Even the shortest
 * nonzero delay exceeds the clock settle intervals plus four 32 kHz ticks.
 */
static unsigned short pause_limit_s;
#ifdef CONFIG_PM_SLEEP_DEBUG
module_param(pause_limit_s, ushort, 0600);
MODULE_PARM_DESC(pause_limit_s, "AP sleep test timeout in seconds (0 for external wake only)");
#endif

#define MT8377_EINT_SPI			96

/*
 * IRQ PM arms the individual EINT lines, skipping their chained parent.
 * Only accept the AP cascade connected to this controller's SYSIRQ.
 */
static bool mt8377_eint_wake(struct irq_domain *sysirq, struct irq_data *d)
{
	struct device_node *np;
	struct of_phandle_args parent;
	bool valid;

	if (!d->domain || d->hwirq >= 32)
		return false;

	np = irq_domain_get_of_node(d->domain);
	if (!np || (!of_device_is_compatible(np, "mediatek,mt8377-pinctrl") &&
		    !of_device_is_compatible(np, "mediatek,mt6577-pinctrl")))
		return false;

	if (of_irq_parse_one(np, 0, &parent))
		return false;

	valid = parent.np == irq_domain_get_of_node(sysirq) &&
		parent.args_count == 3 && parent.args[0] == GIC_SPI &&
		parent.args[1] == MT8377_EINT_SPI && parent.args[2] == IRQ_TYPE_LEVEL_HIGH;
	of_node_put(parent.np);

	return valid;
}

static int mt8377_wake_mask(struct irq_domain *domain, u32 *mask)
{
	/* Hardware IRQ numbers in the MT_SYSIRQ domain, before the GIC bias. */
	static const struct {
		u8 hwirq;
		u8 event;
	} sources[] = {
		{ 71, 2 },	/* keypad */
		{ 44, 3 },	/* MSDC1 */
		{ 57, 4 },	/* GPT */
		{ MT8377_EINT_SPI, 5 },
		{ 38, 6 },	/* RTC */
		{ 43, 7 },	/* AP CCIF */
		{ 37, 8 },	/* accessory detect */
		{ 23, 21 },	/* AFE */
	};
	unsigned int irq, i;

	*mask = 0;
	for_each_active_irq(irq) {
		struct irq_data *d = irq_get_irq_data(irq);
		irq_hw_number_t spi;

		if (!d || !irqd_is_wakeup_armed(d))
			continue;
		if (d->domain == domain)
			spi = d->hwirq;
		else if (mt8377_eint_wake(domain, d))
			spi = MT8377_EINT_SPI;
		else {
			pm_pr_dbg("mt8377: wake IRQ %u outside SYSIRQ\n", irq);
			return -EOPNOTSUPP;
		}
		for (i = 0; i < ARRAY_SIZE(sources); i++)
			if (spi == sources[i].hwirq)
				break;
		if (i == ARRAY_SIZE(sources)) {
			pm_pr_dbg("mt8377: unsupported wake SPI %lu\n", d->hwirq);
			return -EOPNOTSUPP;
		}
		*mask |= BIT(sources[i].event);
	}

	return *mask ? 0 : -ENXIO;
}

static bool mt8377_timer_idle(void __iomem *base)
{
	return readl(base + SC_TIMER_CON) == (SC_TIMER_DBG | SC_TIMER_EN) &&
	       (readl(base + SC_TIMER_STA) & SC_CMD_CPL) &&
	       readl(base + SC_WAKEUP_MASK) == U32_MAX &&
	       readl(base + SC_ISR_MASK) == SC_ISR_ALL &&
	       !readl(base + SC_ISR_STATUS) && !readl(base + SC_DBG_WAKEUP);
}

/*
 * PWR_STA alone cannot distinguish a software hold from an armed
 * hardware power-down. The AP sleep path resumes after WFI.
 * CPU and CPUSYS SRAM must follow the corresponding software control.
 */
static bool mt8377_cpu_standby_ready(void __iomem *base)
{
	unsigned int i;

	if (readl(base + SC_APMCU_PWRCTL))
		return false;

	for (i = 0; i < MT8377_POWER_DOMAIN_MM1; i++) {
		u32 mask = PWR_SW_CTRL | PWR_STATE_MASK;
		u32 on = PWR_SW_CTRL | PWR_STATE_ON;

		if (i == MT8377_POWER_DOMAIN_CPU || i == MT8377_POWER_DOMAIN_CPUSYS) {
			mask |= PWR_MEM_CTRL_SEL | PWR_MEM_SLP_B;
			on |= PWR_MEM_SLP_B;
		}
		if ((readl(base + SC_PWR_CON(i)) & mask) != on)
			return false;
	}

	return true;
}

static int mt8377_sleep_ready(struct mt8377_sc *sc, u32 *wake)
{
	struct regmap *infra = sc->pd[MT8377_POWER_DOMAIN_MM1].infracfg;
	void __iomem *base = sc->base;
	u32 gates, mux, div, misc, clk, power, required;
	int ret;

	if (sc->sleep_fault)
		return -EIO;
	if (!sc->sysirq || smp_processor_id() || num_online_cpus() != 1)
		return -EOPNOTSUPP;
	if (regmap_read(sc->pericfg, PERI_PDN0, &gates) ||
	    regmap_read(infra, MT8377_TOP_CKMUXSEL, &mux) ||
	    regmap_read(infra, MT8377_TOP_CKDIV1, &div) ||
	    regmap_read(infra, MT8377_TOP_MISC, &misc))
		return -EIO;

	clk = readl(base + SC_CLK_CON);
	power = readl(base + SC_PWR_STA);
	ret = mt8377_wake_mask(sc->sysirq, wake);
	pm_pr_dbg("mt8377: gates=%08x busy=%08x power=%x clk=%x md=%x cpu=%x/%x/%x wake=%x\n",
		  gates, (u32)(~gates & PERI_SLEEP_GATES), power, clk,
		  readl(base + SC_MD_INTF_STS), mux, div, misc, *wake);
	if (ret)
		return ret;
	if ((~gates & PERI_SLEEP_GATES) || (power & GENMASK(5, 0)) != GENMASK(3, 0))
		return -EBUSY;

	/* A charger boot can replace the modem's clock and sleep requests. */
	if (readl(base + SC_MD_INTF_CON) & SC_MD_INTF_OVERRIDE)
		return -EBUSY;

	/* Only the fully powered CPU complex with hardware idle checks. */
	required = SC_CLK_DVS_AP | SC_CLK_IDLE_CHECK;
	if ((clk & (required | GENMASK(3, 0))) != required ||
	    (readl(base + SC_PERI_CON) & GENMASK(8, 7)) != SC_PERI_HANDSHAKE ||
	    !mt8377_cpu_standby_ready(base) ||
	    (readl(base + SC_AP_DVFS_CON) & 3) != 3 ||
	    (mux & MT8377_CPU_MUX_MASK) != MT8377_CPU_ASYNC_ARMPLL ||
	    !mt8377_cpu_divider_valid(div) || (misc & BIT(0)))
		return -EOPNOTSUPP;

	/* Do not take over a timer already running a pause or wake request. */
	return mt8377_timer_idle(base) ? 0 : -EBUSY;
}

static int mt8377_timer_cmd(void __iomem *base, u32 cmd)
{
	u32 status;

	writel(SC_CMD_KEY | cmd, base + SC_TIMER_CMD);
	return readl_poll_timeout_atomic(base + SC_TIMER_STA, status,
					 status & SC_CMD_CPL, 1, 1000);
}

/*
 * A warm handoff can already have an idle, masked timer. Otherwise
 * claim only the disabled reset state. Keep interrupts masked on a
 * command timeout and leave the CPU, modem and voltage controls alone.
 */
static int mt8377_timer_init(void __iomem *base)
{
	int ret;

	if (mt8377_timer_idle(base))
		return 0;

	if (readl(base + SC_TIMER_CON) != SC_TIMER_DOWN ||
	    readl(base + SC_TIMER_STA) || readl(base + SC_PAUSE) ||
	    readl(base + SC_DBG_WAKEUP) || readl(base + SC_WAKEUP_MASK) ||
	    readl(base + SC_ISR_MASK) || readl(base + SC_ISR_STATUS) ||
	    readl(base + SC_PERI_CON) != SC_PERI_PAUSE_DEFAULT)
		return -EBUSY;

	writel(SC_ISR_ALL, base + SC_ISR_MASK);
	writel(U32_MAX, base + SC_WAKEUP_MASK);
	writel(SC_PERI_HANDSHAKE | SC_PERI_PAUSE_DEFAULT, base + SC_PERI_CON);
	if (readl(base + SC_ISR_MASK) != SC_ISR_ALL ||
	    readl(base + SC_WAKEUP_MASK) != U32_MAX ||
	    readl(base + SC_PERI_CON) != (SC_PERI_HANDSHAKE | SC_PERI_PAUSE_DEFAULT) ||
	    readl(base + SC_ISR_STATUS))
		return -EIO;

	writel(SC_TIMER_DBG | SC_TIMER_EN, base + SC_TIMER_CON);
	ret = mt8377_timer_cmd(base, SC_CMD_CONWR | SC_CMD_CNTWR | SC_CMD_WR);
	if (ret)
		return ret;

	return mt8377_timer_idle(base) ? 0 : -EIO;
}

enum mt8377_sleep_path {
	MT8377_CPU_STANDBY,
	MT8377_CPU_RESTART,
	MT8377_CPU_VECTOR,
	MT8377_CPU_PHYS,
	MT8377_CPU_SHUTDOWN,
};

#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
static bool shutdown_available;
static bool cluster_shutdown;
static bool cluster_sequenced;
static bool pause_attempted;
module_param(cluster_shutdown, bool, 0600);
MODULE_PARM_DESC(cluster_shutdown, "Power down the CPU cluster during AP sleep (MT8377)");

/*
 * Use only the complete MT8377 shutdown profile. The standby profile
 * uses software holds. In hardware mode all regions start together,
 * with CPUSYS reset held for two 32 kHz ticks and the others for one.
 */
#define SC_POWER_ORDER		0x220
#define SC_POWER_STAGGER	0x224
#define SC_CLUSTER_ORDER	0x130200
#define SC_CLUSTER_ALL		GENMASK(3, 0)
#define SC_CLUSTER_DOWN		GENMASK(1, 0)

static const u32 mt8377_sw_power[] = { 0x1a5, 0x185, 0x1a5, 0x185 };
static const u32 mt8377_hw_power[] = { 0x125, 0x105, 0x225, 0x105 };

static bool mt8377_cluster_matches(void __iomem *base, bool shutdown)
{
	const u32 *profile = shutdown ? mt8377_hw_power : mt8377_sw_power;
	unsigned int i;

	if (readl(base + SC_POWER_ORDER) != SC_CLUSTER_ORDER ||
	    readl(base + SC_POWER_STAGGER) != (shutdown ? 0 : SC_CLUSTER_ALL) ||
	    (readl(base + SC_APMCU_PWRCTL) & SC_CLUSTER_DOWN) != (shutdown ? 3 : 0) ||
	    readl(base + SC_PWR_STA) != SC_CLUSTER_ALL)
		return false;

	for (i = 0; i < ARRAY_SIZE(mt8377_sw_power); i++)
		if (readl(base + SC_PWR_CON(i)) != profile[i])
			return false;
	return true;
}

static int mt8377_cluster_set(void __iomem *base, bool shutdown)
{
	const u32 *profile = shutdown ? mt8377_hw_power : mt8377_sw_power;
	unsigned int i;

	if (shutdown) {
		writel(0, base + SC_POWER_STAGGER);
		if (readl(base + SC_POWER_STAGGER))
			return -EIO;
	}

	for (i = 0; i < ARRAY_SIZE(mt8377_sw_power); i++)
		writel(profile[i], base + SC_PWR_CON(i));

	writel(shutdown ? SC_CLUSTER_DOWN : 0, base + SC_APMCU_PWRCTL);
	if (!shutdown)
		writel(SC_CLUSTER_ALL, base + SC_POWER_STAGGER);
	mb();

	return mt8377_cluster_matches(base, shutdown) ? 0 : -EIO;
}

static bool mt8377_cluster_ready(void __iomem *base, u32 wake, u32 limit, u32 div)
{
	/*
	 * Select this power-up order before the first AP sleep after reset.
	 * WFI and the reset entry both use ARMPLL / 4. The AP sleep path
	 * saves and restores the active CPUFreq divider on either return.
	 */
	return shutdown_available && (!limit || limit == 22) &&
	       mt8377_cpu_divider_valid(div) &&
	       (!pause_attempted || cluster_sequenced) &&
	       (cluster_sequenced || !readl(base + SC_FINAL_PAUSE)) &&
	       (wake == BIT(6) || wake == (BIT(6) | BIT(5))) &&
	       readl(base + SC_AP_DVFS_CON) == 0x1f &&
	       readl(base + SC_CLK_CON) == 0x20090 && readl(base + SC_CLK_SETTLE) == 0x30300a0 &&
	       mt8377_cluster_matches(base, false);
}

static int mt8377_context_sleep(u32 wake, enum mt8377_sleep_path path);
#endif

static int mt8377_sleep_pause(struct mt8377_sc *sc, u32 wake, enum mt8377_sleep_path path)
{
	struct regmap *infra = sc->pd[MT8377_POWER_DOMAIN_MM1].infracfg;
	void __iomem *base = sc->base;
	u32 clk = readl(base + SC_CLK_CON);
	u32 settle = readl(base + SC_CLK_SETTLE);
	u32 pause = readl(base + SC_PAUSE);
	u32 limit = READ_ONCE(pause_limit_s);
	u32 count = limit ? limit * 32768 : U32_MAX;
	u32 timer = limit ? SC_TIMER_EN | SC_TIMER_DOWN : SC_TIMER_EN;
	u32 mask = limit ? 0 : SC_ISR_TIMER;
	u32 saved_div, div, isr, src, ticks;
#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	bool shutdown = path == MT8377_CPU_SHUTDOWN;
	bool armed = false;
#endif
	int ret;

	/* No other CPUs or clock clients can run in this suspend phase. */
	if (regmap_read(infra, MT8377_TOP_CKDIV1, &saved_div) ||
	    !mt8377_cpu_divider_valid(saved_div))
		return -EIO;

#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	if (shutdown) {
		if (!mt8377_cluster_ready(base, wake, limit, saved_div))
			return -EOPNOTSUPP;
		ret = mt6577_prepare_cpu0_vector();
		if (ret)
			return ret;
	}
#else
	if (path != MT8377_CPU_STANDBY)
		return -EOPNOTSUPP;
#endif

	/*
	 * Hold SRCLKENA high throughout AP sleep, keeping
	 * the 26 MHz oscillator and the existing DVFS pin levels. Only the
	 * oscillator settle time changes to one 32 kHz cycle.
	 */
	writel(clk | SC_CLK_SRCLKEN_FORCE, base + SC_CLK_CON);
	if (readl(base + SC_CLK_CON) != (clk | SC_CLK_SRCLKEN_FORCE)) {
		writel(clk, base + SC_CLK_CON);
		return -EIO;
	}
	writel((settle & ~GENMASK(7, 0)) | 1, base + SC_CLK_SETTLE);
	writel(count, base + SC_PAUSE);
	writel(~wake, base + SC_WAKEUP_MASK);
	writel(mask, base + SC_ISR_MASK);
	writel(timer, base + SC_TIMER_CON);
	ret = mt8377_timer_cmd(base, SC_CMD_CONWR | SC_CMD_CNTWR | SC_CMD_WR);
	if (ret)
		goto restore;
	if (readl(base + SC_PAUSE) != count || readl(base + SC_WAKEUP_MASK) != ~wake ||
	    readl(base + SC_ISR_MASK) != mask || readl(base + SC_TIMER_CON) != timer) {
		ret = -EIO;
		goto restore;
	}

#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	pause_attempted = true;
	if (shutdown) {
		armed = true;
		ret = mt8377_cluster_set(base, true);
		pm_pr_dbg("mt8377: cluster setup=%d order=%x stagger=%x mode=%x power=%x\n",
			  ret, readl(base + SC_POWER_ORDER), readl(base + SC_POWER_STAGGER),
			  readl(base + SC_APMCU_PWRCTL), readl(base + SC_PWR_STA));
		if (ret)
			goto restore;
	}
#endif
	ret = mt8377_timer_cmd(base, SC_CMD_PAUSE);
	if (ret)
		goto restore;

	/* Use the documented sleep divider, then restore the cpufreq selection. */
	if (regmap_write(infra, MT8377_TOP_CKDIV1, MT8377_CPU_DIV4) ||
	    regmap_read(infra, MT8377_TOP_CKDIV1, &div) || div != MT8377_CPU_DIV4) {
		ret = -EIO;
	} else {
		/* Complete the divider and sleep-controller writes before WFI. */
		mb();
#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
		if (path == MT8377_CPU_PHYS || shutdown)
			ret = mt8377_context_sleep(wake, path);
		else
#endif
			cpu_do_idle();
	}
	if (regmap_write(infra, MT8377_TOP_CKDIV1, saved_div) ||
	    regmap_read(infra, MT8377_TOP_CKDIV1, &div) || div != saved_div)
		sc->sleep_fault = true;

restore:
#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	if (armed) {
		u32 mode = readl(base + SC_APMCU_PWRCTL);
		bool matched = mt8377_cluster_matches(base, true);

		if (mt8377_cluster_set(base, false))
			sc->sleep_fault = true;
		pm_pr_dbg("mt8377: cluster wake=%x matched=%u mode=%x stagger=%x power=%x\n",
			  mode, matched, readl(base + SC_APMCU_PWRCTL),
			  readl(base + SC_POWER_STAGGER), readl(base + SC_PWR_STA));
		if (!matched)
			ret = -EIO;
	}
#endif
	src = readl(base + SC_WAKEUP_SRC);
	isr = readl(base + SC_ISR_STATUS);
	ticks = readl(base + SC_FINAL_PAUSE);
	/* Allow the 32 kHz domain to latch the event before clearing it. */
	udelay(100);
	writel(0, base + SC_DBG_WAKEUP);
	writel(SC_TIMER_DBG | SC_TIMER_EN, base + SC_TIMER_CON);
	if (mt8377_timer_cmd(base, SC_CMD_CONWR | SC_CMD_WR))
		sc->sleep_fault = true;
	writel(SC_ISR_ALL, base + SC_ISR_MASK);
	writel(SC_ISR_ALL, base + SC_ISR_STATUS);
	writel(U32_MAX, base + SC_WAKEUP_MASK);
	writel(pause, base + SC_PAUSE);
	writel(settle, base + SC_CLK_SETTLE);
	if (!sc->sleep_fault)
		writel(clk, base + SC_CLK_CON);
	if (!mt8377_cpu_standby_ready(base) || readl(base + SC_CLK_CON) != clk ||
	    readl(base + SC_CLK_SETTLE) != settle ||
	    readl(base + SC_ISR_STATUS) || readl(base + SC_ISR_MASK) != SC_ISR_ALL ||
	    readl(base + SC_WAKEUP_MASK) != U32_MAX || readl(base + SC_PAUSE) != pause ||
	    readl(base + SC_TIMER_CON) != (SC_TIMER_DBG | SC_TIMER_EN))
		sc->sleep_fault = true;

	pm_pr_dbg("mt8377: wake=%x isr=%x pause=%u restored=%u\n",
		  src, isr, ticks, !sc->sleep_fault);
	if (sc->sleep_fault)
		return -EIO;
	if (!ret && limit && (isr & SC_ISR_TIMER))
		return -ETIMEDOUT;
	if (!ret && (isr != SC_ISR_PAUSE || !(src & wake)))
		ret = isr & SC_ISR_ABORT ? -EAGAIN : -EIO;
#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	if (shutdown && !ret)
		cluster_sequenced = true;
#endif

	return ret;
}

#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
static void __iomem *context_l2;

struct mt8377_resume_context {
	enum mt8377_sleep_path path;
	u32 wake;
};

static int notrace mt8377_context_finish(unsigned long arg)
{
	const struct mt8377_resume_context *ctx = (const void *)arg;
	bool vector = ctx->path != MT8377_CPU_RESTART;
	int ret;

	/* The saved physical stack is valid only inside cpu_suspend(). */
	if (vector) {
		ret = mt6577_set_cpu0_resume(true);
		if (ret)
			return ret;
	}

	/* Only CPU0 is online. soft_restart() therefore disables PL310. */
	if (ctx->path == MT8377_CPU_SHUTDOWN || ctx->path == MT8377_CPU_PHYS)
		soft_restart(virt_to_idmap(mt6577_cpu0_wfi));

	/* The two powered controls restart only after the wake interrupt. */
	ret = mt8377_sleep_pause(sleep_sc, ctx->wake, MT8377_CPU_STANDBY);
	if (ret) {
		if (vector && mt6577_set_cpu0_resume(false))
			sleep_sc->sleep_fault = true;
		return ret;
	}
	soft_restart(vector ? 0xffff0000 : virt_to_idmap(cpu_resume_arm));
	return -EIO;
}

static int mt8377_context_sleep(u32 wake, enum mt8377_sleep_path path)
{
	struct mt8377_resume_context ctx = { .path = path, .wake = wake };
	bool shutdown = path == MT8377_CPU_SHUTDOWN;
	bool physical = path == MT8377_CPU_PHYS || shutdown;
	unsigned long flags, sctlr = get_cr();
	u32 cpu_aux = get_auxcr(), aux, disabled, enabled, restored;
	void __iomem *l2 = context_l2;
	bool wfi_ok;
	int ret;

	if (!l2 || !outer_cache.disable || !outer_cache.resume ||
	    !irqs_disabled() || (!shutdown && !READ_ONCE(pause_limit_s)) ||
	    (readl(l2 + L2X0_CACHE_ID) & L2X0_CACHE_ID_PART_MASK) != L2X0_CACHE_ID_PART_L310 ||
	    readl(l2 + L2X0_CTRL) != L2X0_CTRL_EN)
		return -EOPNOTSUPP;
	aux = readl(l2 + L2X0_AUX_CTRL);
	if (aux != l2x0_saved_regs.aux_ctrl)
		return -EBUSY;

	/* The CPU PM syscore callbacks already bracket platform suspend. */
	raw_local_save_flags(flags);
	local_fiq_disable();
	ret = cpu_suspend((unsigned long)&ctx, mt8377_context_finish);
	if (!ret) {
		disabled = readl(l2 + L2X0_CTRL);
		outer_resume();
		enabled = readl(l2 + L2X0_CTRL);
		restored = readl(l2 + L2X0_AUX_CTRL);
		pm_pr_dbg("mt8377: context l2=1/%x/%x aux=%x/%x actlr=%x/%x sctlr=%lx/%lx\n",
			  disabled, enabled, aux, restored, cpu_aux, get_auxcr(), sctlr, get_cr());
		wfi_ok = !physical || mt6577_check_cpu0_wfi(shutdown);
		if ((path != MT8377_CPU_RESTART && mt6577_set_cpu0_resume(false)) ||
		    !wfi_ok || disabled || enabled != L2X0_CTRL_EN || restored != aux ||
		    cpu_aux != get_auxcr() || sctlr != get_cr() ||
		    (!shutdown && !mt8377_cpu_standby_ready(sleep_sc->base))) {
			sleep_sc->sleep_fault = true;
			ret = -EIO;
		}
	}
	if (!(flags & PSR_F_BIT))
		local_fiq_enable();
	return ret;
}
#endif

#ifdef CONFIG_MTK_MT8377_RESUME_TEST
static bool context_phys;
static bool context_shutdown;
module_param(context_shutdown, bool, 0600);
MODULE_PARM_DESC(context_shutdown, "One diagnostic cluster power cycle with a parked vector");
module_param(context_phys, bool, 0600);
MODULE_PARM_DESC(context_phys, "Enter WFI from the physical resume path");
static bool context_cycle;
static bool context_vector;
module_param(context_vector, bool, 0600);
MODULE_PARM_DESC(context_vector, "Use the parked high reset vector for one resume test");
static unsigned int context_count;
module_param(context_cycle, bool, 0600);
MODULE_PARM_DESC(context_cycle, "Test the physical ARM resume entry once after AP sleep");
module_param(context_count, uint, 0400);
MODULE_PARM_DESC(context_count, "Successful ARM resume checks");

static int mt8377_context_test(u32 wake)
{
	bool shutdown = xchg(&context_shutdown, false);
	bool phys = xchg(&context_phys, false);
	bool vector = xchg(&context_vector, false);
	int ret;

	if (!xchg(&context_cycle, false) || (phys && !vector) ||
	    (shutdown && (!phys || !mt6577_cpu0_vector_ready())) ||
	    READ_ONCE(cluster_shutdown) || !READ_ONCE(pause_limit_s))
		return -EINVAL;

	if (phys)
		ret = mt8377_sleep_pause(sleep_sc, wake, shutdown ?
					 MT8377_CPU_SHUTDOWN : MT8377_CPU_PHYS);
	else
		ret = mt8377_context_sleep(wake, vector ? MT8377_CPU_VECTOR : MT8377_CPU_RESTART);
	if (!ret)
		context_count++;
	return ret;
}
#endif

static int mt8377_suspend_enter(suspend_state_t state)
{
	u32 wake;
	int ret;

	if (state == PM_SUSPEND_STANDBY) {
		if (sleep_sc->sysirq && pm_debug_messages_on) {
			ret = mt8377_sleep_ready(sleep_sc, &wake);
			pm_pr_dbg("mt8377: sleep readiness %d\n", ret);
		}
		cpu_do_idle();
		return 0;
	}
	if (state != PM_SUSPEND_MEM)
		return -EINVAL;

	ret = mt8377_sleep_ready(sleep_sc, &wake);
	if (ret)
		return ret;
#ifdef CONFIG_MTK_MT8377_RESUME_TEST
	if (READ_ONCE(context_cycle) || READ_ONCE(context_phys) ||
	    READ_ONCE(context_vector) || READ_ONCE(context_shutdown))
		return mt8377_context_test(wake);
#endif
#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	if (READ_ONCE(cluster_shutdown))
		return mt8377_sleep_pause(sleep_sc, wake, MT8377_CPU_SHUTDOWN);
#endif
	return mt8377_sleep_pause(sleep_sc, wake, MT8377_CPU_STANDBY);
}

static int mt8377_suspend_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_STANDBY ||
	       (state == PM_SUSPEND_MEM && sleep_sc->sysirq);
}

/*
 * Called after suspend_device_irqs() but before the platform PM test or
 * WFI. Standby and suspend-to-idle keep SYSIRQ running. Only AP sleep
 * also needs to check that each IRQ maps to a controller event.
 */
static int mt8377_check_wake_irqs(void)
{
	unsigned int irq;

	for_each_active_irq(irq) {
		struct irq_data *d = irq_get_irq_data(irq);

		if (d && irqd_is_wakeup_armed(d))
			return 0;
	}

	pm_pr_dbg("mt8377: no armed wake interrupts\n");
	return -ENXIO;
}

static const struct platform_suspend_ops mt8377_suspend_ops = {
	.prepare_late = mt8377_check_wake_irqs,
	.valid = mt8377_suspend_valid,
	.enter = mt8377_suspend_enter,
};

static const struct platform_s2idle_ops mt8377_s2idle_ops = {
	.prepare_late = mt8377_check_wake_irqs,
};

static irqreturn_t mt8377_sleep_irq(int irq, void *data)
{
	struct mt8377_sc *sc = data;
	u32 status = readl(sc->base + SC_ISR_STATUS);

	/* Normal wake is acknowledged in .enter with local IRQs disabled. */
	if (status & SC_ISR_ALL) {
		writel(SC_ISR_ALL, sc->base + SC_ISR_MASK);
		writel(status & SC_ISR_ALL, sc->base + SC_ISR_STATUS);
	}
	return IRQ_HANDLED;
}

static int mt8377_sleep_init(struct platform_device *pdev, struct mt8377_sc *sc)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	int irq, ret;

	if (!of_property_present(dev->of_node, "mediatek,pericfg"))
		return 0;

	np = of_parse_phandle(dev->of_node, "mediatek,pericfg", 0);
	if (!np || !sc->pd[MT8377_POWER_DOMAIN_MM1].infracfg) {
		of_node_put(np);
		return -EINVAL;
	}
	sc->pericfg = device_node_to_regmap(np);
	of_node_put(np);
	if (IS_ERR(sc->pericfg))
		return PTR_ERR(sc->pericfg);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	if (!of_device_is_compatible(irq_domain_get_of_node(irq_get_irq_data(irq)->domain),
				     "mediatek,mt6577-sysirq"))
		return -EINVAL;
	ret = mt8377_timer_init(sc->base);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, irq, mt8377_sleep_irq, IRQF_NO_SUSPEND | IRQF_NO_THREAD,
			       dev_name(dev), sc);
	if (ret)
		return ret;
	sc->sysirq = irq_get_irq_data(irq)->domain;
#ifdef CONFIG_MTK_MT8377_CLUSTER_PM
	if (l2x0_saved_regs.phy_base)
		context_l2 = devm_ioremap(dev, l2x0_saved_regs.phy_base, SZ_4K);
	shutdown_available = context_l2 &&
			     (of_machine_is_compatible("mediatek,mt8377") ||
			      of_machine_is_compatible("mediatek,mt6577"));
#endif

	return 0;
}

static void mt8377_register_suspend(struct mt8377_sc *sc)
{
	sleep_sc = sc;
	suspend_set_ops(&mt8377_suspend_ops);
	s2idle_set_ops(&mt8377_s2idle_ops);
}
#else
static int mt8377_sleep_init(struct platform_device *pdev, struct mt8377_sc *sc)
{
	return 0;
}

static void mt8377_register_suspend(struct mt8377_sc *sc)
{
}
#endif

static int mt8377_sc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_sc *sc;
	struct mt8377_domain *mm1;
	struct clk *clk;
	void __iomem *base, *status;
	int i, ret;

	sc = devm_kzalloc(dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	/* Older bindings cannot establish that both islands are idle. */
	if (of_device_is_compatible(dev->of_node, "mediatek,mt8377-sc") &&
	    of_property_present(dev->of_node, "mediatek,mmsys")) {
		clk = devm_clk_get_prepared(dev, NULL);
		sc->pd[MT8377_POWER_DOMAIN_MM1].mm_clk = clk;
		sc->pd[MT8377_POWER_DOMAIN_MM2].mm_clk = clk;
	} else {
		clk = devm_clk_get_enabled(dev, NULL);
	}
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to prepare multimedia clock\n");

	/* Keep the separate cache clock enabled throughout MM2 power. */
	if (sc->pd[MT8377_POWER_DOMAIN_MM2].mm_clk &&
	    of_property_present(dev->of_node, "clock-names")) {
		clk = devm_clk_get_prepared(dev, "gdc");
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk), "failed to prepare GDC clock\n");
		sc->pd[MT8377_POWER_DOMAIN_MM2].gdc_clk = clk;
	}

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	if (of_device_is_compatible(dev->of_node, "mediatek,mt8377-mm2-power-controller")) {
		status = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(status))
			return PTR_ERR(status);
		ret = mt8377_domain_init(dev, &sc->pd[0], MT8377_POWER_DOMAIN_MM2,
					 base, status);
		if (ret)
			return ret;
		ret = of_genpd_add_provider_simple(dev->of_node, &sc->pd[0].genpd);
		if (ret)
			pm_genpd_remove(&sc->pd[0].genpd);
		return ret;
	}

	mm1 = &sc->pd[MT8377_POWER_DOMAIN_MM1];
	if (of_property_present(dev->of_node, "mediatek,mmsys")) {
		mm1->mmsys = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,mmsys");
		if (IS_ERR(mm1->mmsys))
			return dev_err_probe(dev, PTR_ERR(mm1->mmsys), "Missing MMSYS\n");
		mm1->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							       "mediatek,infracfg");
		if (IS_ERR(mm1->infracfg))
			return dev_err_probe(dev, PTR_ERR(mm1->infracfg), "Missing INFRACFG\n");
	}

	sc->base = base;
	ret = mt8377_sleep_init(pdev, sc);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(dev, "AP sleep unavailable (%d), retaining standby\n", ret);

	sc->data.domains = sc->domains;
	sc->data.num_domains = ARRAY_SIZE(sc->domains);
	for (i = 0; i < sc->data.num_domains; i++) {
		ret = mt8377_domain_init(dev, &sc->pd[i], i, base + SC_PWR_CON(i),
					 base + SC_PWR_STA);
		if (ret)
			goto remove_domains;
		sc->domains[i] = &sc->pd[i].genpd;
	}

	ret = of_genpd_add_provider_onecell(dev->of_node, &sc->data);
	if (!ret) {
		mt8377_register_suspend(sc);
		return 0;
	}

remove_domains:
	while (--i >= 0)
		pm_genpd_remove(sc->domains[i]);

	return ret;
}

static const struct of_device_id mt8377_sc_of_match[] = {
	{ .compatible = "mediatek,mt8377-sc" },
	{ .compatible = "mediatek,mt8377-mm2-power-controller" },
	{ }
};

static struct platform_driver mt8377_sc_driver = {
	.probe = mt8377_sc_probe,
	.driver = {
		.name = "mt8377-sc",
		.of_match_table = mt8377_sc_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8377_sc_driver);

#ifdef CONFIG_MTK_MT8377_SC_KUNIT_TEST
#include "mt8377-mm2-test.c"
#endif
