// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/clock/mediatek,mt8377-clk.h>
#include <dt-bindings/reset/mediatek,mt8377-resets.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_clk.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/suspend.h>
#include <soc/mediatek/mt8377-ddr.h>
#include <soc/mediatek/mt8377-infracfg.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "clk-mt8377-dcm.h"
#include "clk-mt8377-ddr.h"

struct mt8377_root_clk {
	struct clk_hw hw;
	struct regmap *map;
	struct clk *msdc_aux;
	u8 shift;
	u8 gate;
	u8 gate_reg;
	u8 reg;
	u8 mask;
};

#define to_mt8377_root(h) container_of(h, struct mt8377_root_clk, hw)

/*
 * The shared PLLs have 16-bit registers on a four-byte stride. The CPU
 * and memory controller run from these clocks before CCF is available.
 * Only the DRAMC owner can perform a coordinated MAINPLL transition.
 */
#define MT8377_ARMPLL_CON0	0x100
#define MT8377_IPLL_CON0	0x140
#define MT8377_UPLL_CON0	0x160
#define MT8377_MDPLL_CON0	0x180
#define MT8377_TVDDS_CON0	0x1a0
#define MT8377_TVDDS_CON1	0x1a4
#define MT8377_TVDDS_CON2	0x1a8
#define MT8377_TVDDS_OFF	0x0057
#define MT8377_TVDDS_ON		0x7c57
#define MT8377_WPLL_CON0	0x1c0
#define MT8377_AUDPLL_CON0	0x1e0

struct mt8377_pll {
	struct clk_hw hw;
	struct regmap *peri;
	struct clk *abb;
	void __iomem *base;
	u16 reg;
	bool owned;
};

#define to_mt8377_pll(h) container_of(h, struct mt8377_pll, hw)

/* Documented NCPO words for the 624 MHz UPLL input, predivider off. */
static const struct {
	unsigned long rate;
	u32 pcw;
} mt8377_tv_rates[] = {
	{ 27000000, 0x0a8e38e4 },
	{ 54000000, 0x04c71c72 },
	{ 148500000, 0x0119dbcd },
};

static unsigned long mt8377_tv_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_pll *pll = to_mt8377_pll(hw);
	u32 pcw;
	int i;

	if (parent != 624000000 || readw(pll->base + MT8377_TVDDS_CON2) & BIT(8))
		return 0;

	pcw = (u32)readw(pll->base + MT8377_TVDDS_CON0) << 16;
	pcw |= readw(pll->base + MT8377_TVDDS_CON1);
	for (i = 0; i < ARRAY_SIZE(mt8377_tv_rates); i++)
		if (mt8377_tv_rates[i].pcw == pcw)
			return mt8377_tv_rates[i].rate;
	return 0;
}

static int mt8377_tv_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long best = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(mt8377_tv_rates); i++) {
		unsigned long rate = mt8377_tv_rates[i].rate;

		if (rate < req->min_rate || rate > req->max_rate)
			continue;

		if (!best || abs_diff(rate, req->rate) < abs_diff(best, req->rate))
			best = rate;
	}
	if (!best)
		return -EINVAL;
	req->rate = best;
	return 0;
}

static int mt8377_tv_set_rate(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	struct mt8377_pll *pll = to_mt8377_pll(hw);
	void __iomem *hi = pll->base + MT8377_TVDDS_CON0;
	void __iomem *lo = pll->base + MT8377_TVDDS_CON1;
	u16 old_hi, old_lo;
	int i;

	if (parent != 624000000)
		return -EINVAL;
	if ((readw(pll->base + MT8377_TVDDS_CON2) & ~BIT(14)) != MT8377_TVDDS_OFF)
		return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(mt8377_tv_rates); i++) {
		u32 pcw = mt8377_tv_rates[i].pcw;

		if (mt8377_tv_rates[i].rate != rate)
			continue;
		old_hi = readw(hi);
		old_lo = readw(lo);
		writew(pcw >> 16, hi);
		writew(pcw, lo);
		if (mt8377_tv_rate(hw, parent) == rate)
			return 0;
		writew(old_hi, hi);
		writew(old_lo, lo);
		return -EIO;
	}

	return -EINVAL;
}

static int mt8377_pll_is_prepared(struct clk_hw *hw)
{
	struct mt8377_pll *pll = to_mt8377_pll(hw);
	u16 val = readw(pll->base + pll->reg);

	switch (pll->reg) {
	case MT8377_AUDPLL_CON0:
		return !!(val & BIT(0));
	case MT8377_TVDDS_CON2:
		return (val & GENMASK(14, 10)) == GENMASK(14, 10);
	default:
		return !(val & BIT(0));
	}
}

static int mt8377_pll_prepare(struct clk_hw *hw)
{
	/* INFRACFG registers AXI after APMIXEDSYS has exported MEMPLL. */
	if (to_mt8377_pll(hw)->reg == MT8377_MEMPLL_CON0 && !clk_hw_get_parent(hw))
		return -EPROBE_DEFER;

	return mt8377_pll_is_prepared(hw) ? 0 : -EIO;
}

/*
 * The matched DDR3 path uses MAINPLL / 6 for AXI and AXI / 10 * 20
 * for CK. Only adopt pairs measured through a rank reset and on both
 * sides of a live transition. MIPI has a separate reference gate check.
 * Divide at CK, since doubling the truncated AXI rate can lose 1 Hz.
 */
static unsigned long mt8377_ddr3_rate(void __iomem *base)
{
	unsigned int i;
	u16 main;

	if (readw(base + MT8377_MAINPLL_CON1) != 0x16 ||
	    readw(base + MT8377_MEMPLL_CON0) != 0x1310 ||
	    readw(base + MT8377_MEMPLL_CON1) != 0x16)
		return 0;

	main = readw(base + MT8377_MAINPLL_CON0);
	for (i = 0; i < ARRAY_SIZE(mt8377_ddr_rates); i++)
		if (mt8377_ddr_rates[i].con0 == main)
			return mt8377_ddr_rates[i].mainpll / 3;

	return 0;
}

#ifdef CONFIG_MTK_MT8377_DDR_DFS
/* There is one shared MAINPLL. Only the task inside clk_set_rate() may
 * consume this request. Other tasks, including clk debugfs, see a
 * read-only PLL even when the memory controller is changing the rate.
 */
static struct {
	struct task_struct *owner;
	const struct mt8377_ddr_rate *target;
	int (*apply)(void *data);
	void *data;
	int status;
} mt8377_change;

static unsigned long mt8377_ddr_proposed(void)
{
	if (READ_ONCE(mt8377_change.owner) == current && mt8377_change.target)
		return mt8377_change.target->mainpll / 3;
	return 0;
}
#endif

static unsigned long mt8377_pll_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_pll *pll = to_mt8377_pll(hw);
	u32 con0, con1, fbsel, prediv, postdiv;
	u64 rate;

	con0 = readw(pll->base + pll->reg);
	switch (pll->reg) {
	case MT8377_ARMPLL_CON0:
	case MT8377_MAINPLL_CON0:
		break;
	case MT8377_MDPLL_CON0:
		/* The fixed modem source has separately gated divided taps. */
		return (con0 & ~GENMASK(1, 0)) == 0x1310 && parent == 26000000 ?
			1040000000 : 0;
	case MT8377_MEMPLL_CON0:
		rate = mt8377_ddr3_rate(pll->base);
#ifdef CONFIG_MTK_MT8377_DDR_DFS
		/* PRE_RATE_CHANGE walks the tree with the proposed AXI rate. */
		if (rate && parent != rate / 2 && parent == mt8377_ddr_proposed() / 2)
			return mt8377_ddr_proposed();
#endif
		return parent == rate / 2 ? rate : 0;
	case MT8377_IPLL_CON0:
		/* Only the 104 to 208 MHz feedback range is documented. */
		if (parent != 26000000 || (con0 & 0x80fe) != 0x40 ||
		    readw(pll->base + pll->reg + 4) != 0x26)
			return 0;
		con0 = FIELD_GET(GENMASK(14, 8), con0);
		return con0 >= 0x1f && con0 <= 0x3f ? (con0 + 1) * 3250000 : 0;
	case MT8377_AUDPLL_CON0:
		return parent == 32768 && (con0 & ~BIT(0)) == 0x5b00 ? 208000000 : 0;
	default:
		return 0;
	}

	con1 = readw(pll->base + pll->reg + 4);
	fbsel = 1U << min_t(u32, FIELD_GET(GENMASK(5, 4), con0), 2);
	prediv = 1U << min_t(u32, FIELD_GET(GENMASK(7, 6), con0), 2);
	postdiv = 1U << min_t(u32, FIELD_GET(GENMASK(5, 4), con1), 2);
	rate = (u64)parent * (FIELD_GET(GENMASK(14, 8), con0) + 1) * fbsel;
	rate = div_u64(rate, prediv * postdiv);
	return rate <= ULONG_MAX ? rate : 0;
}

#define MT8377_PERI_PDN_AP	0x10
#define MT8377_PERI_PDN_MD	0x18

/* A cleared bit in either bank can keep the peripheral clock in use. */
static int mt8377_peri_check_off(struct regmap *map, u32 ap_mask, u32 md_mask)
{
	u32 pdn;
	int ret;

	if (!map)
		return -ENODEV;

	ret = regmap_read(map, MT8377_PERI_PDN_AP, &pdn);
	if (ret)
		return ret;
	if ((pdn & ap_mask) != ap_mask)
		return -EBUSY;

	ret = regmap_read(map, MT8377_PERI_PDN_MD, &pdn);
	if (ret)
		return ret;

	return (pdn & md_mask) == md_mask ? 0 : -EBUSY;
}

/* An inherited or modem MSDC gate can outlive the last Linux vote. */
static int mt8377_audpll_check_off(struct mt8377_pll *pll)
{
	static const u8 high_bit[] = { 1, 4, 6, 8 };
	u32 sel, mask = 0;
	unsigned int i;
	int ret;

	if (!pll->peri)
		return -ENODEV;

	ret = regmap_read(pll->peri, 0x0c, &sel);
	if (ret)
		return ret;

	/* Leave both the audio input and reserved encodings alone if live. */
	for (i = 0; i < ARRAY_SIZE(high_bit); i++)
		if (sel & BIT(high_bit[i]))
			mask |= BIT(15 + i);

	return mask ? mt8377_peri_check_off(pll->peri, mask, mask) : 0;
}

/*
 * CCF unprepares the parent even if the PLL cannot stop. Keep one ABB
 * reference until the stop is observed, including across a later retry.
 */
static int mt8377_audpll_hold(struct mt8377_pll *pll, struct clk_hw *src)
{
	struct clk *abb;
	int ret;

	if (pll->abb)
		return 0;

	abb = clk_hw_get_clk(src, "audpll");
	if (IS_ERR(abb))
		return PTR_ERR(abb);

	ret = clk_prepare(abb);
	if (ret) {
		clk_put(abb);
		return ret;
	}

	pll->abb = abb;
	return 0;
}

static void mt8377_audpll_drop(struct mt8377_pll *pll)
{
	clk_unprepare(pll->abb);
	clk_put(pll->abb);
	pll->abb = NULL;
}

/* Shared running PLLs remain untouched. Only switch dedicated outputs. */
static int mt8377_aux_prepare(struct clk_hw *hw)
{
	struct mt8377_pll *pll = to_mt8377_pll(hw);
	struct clk_hw *src = clk_hw_get_parent(hw);
	unsigned long parent;
	void __iomem *reg = pll->base + pll->reg;
	u16 val = readw(reg);
	int ret;

	if (mt8377_pll_is_prepared(hw))
		return 0;
	if (!src)
		return -ENODEV;
	parent = clk_hw_get_rate(src);

	switch (pll->reg) {
	case MT8377_IPLL_CON0:
		if (!mt8377_pll_rate(hw, parent))
			return -EOPNOTSUPP;
		writew(val & ~BIT(0), reg);
		break;
	case MT8377_AUDPLL_CON0:
		if (parent != 32768 || !mt8377_pll_rate(hw, parent) || readw(reg + 4))
			return -EOPNOTSUPP;
		ret = mt8377_audpll_check_off(pll);
		if (ret)
			return ret;
		ret = mt8377_audpll_hold(pll, src);
		if (ret)
			return ret;
		writew(val | BIT(0), reg);
		break;
	case MT8377_TVDDS_CON2:
		if ((val & ~BIT(14)) != MT8377_TVDDS_OFF || !mt8377_tv_rate(hw, parent))
			return -EOPNOTSUPP;
		writew(MT8377_TVDDS_ON, reg);
		break;
	default:
		return -EINVAL;
	}

	if (pll->reg == MT8377_AUDPLL_CON0)
		usleep_range(10000, 11000);
	else
		udelay(20);
	if (!mt8377_pll_is_prepared(hw)) {
		if (pll->reg == MT8377_AUDPLL_CON0) {
			pll->owned = false;
			mt8377_audpll_drop(pll);
		} else {
			writew(val, reg);
		}
		return -EIO;
	}
	pll->owned = true;
	return 0;
}

static void mt8377_aux_unprepare(struct clk_hw *hw)
{
	struct mt8377_pll *pll = to_mt8377_pll(hw);
	void __iomem *reg = pll->base + pll->reg;

	if (!pll->owned)
		return;

	switch (pll->reg) {
	case MT8377_IPLL_CON0:
		writew(readw(reg) | BIT(0), reg);
		break;
	case MT8377_AUDPLL_CON0:
		if (readw(reg + 4) || mt8377_audpll_check_off(pll))
			return;
		writew(readw(reg) & ~BIT(0), reg);
		if (mt8377_pll_is_prepared(hw)) {
			pr_err_ratelimited("mt8377: AUDPLL did not stop, retaining ABB\n");
			return;
		}
		mt8377_audpll_drop(pll);
		break;
	case MT8377_TVDDS_CON2:
		writew(BIT(14) | MT8377_TVDDS_OFF, reg);
		break;
	}
	readw(reg);
	pll->owned = false;
}

static const struct clk_ops mt8377_aux_ops = {
	.prepare = mt8377_aux_prepare,
	.unprepare = mt8377_aux_unprepare,
	.is_prepared = mt8377_pll_is_prepared,
	.is_enabled = mt8377_pll_is_prepared,
	.recalc_rate = mt8377_pll_rate,
};

static const struct clk_ops mt8377_tv_ops = {
	.prepare = mt8377_aux_prepare,
	.unprepare = mt8377_aux_unprepare,
	.is_prepared = mt8377_pll_is_prepared,
	.is_enabled = mt8377_pll_is_prepared,
	.recalc_rate = mt8377_tv_rate,
	.determine_rate = mt8377_tv_determine_rate,
	.set_rate = mt8377_tv_set_rate,
};

#ifdef CONFIG_MTK_MT8377_DDR_DFS
static int mt8377_mainpll_determine(struct clk_hw *hw, struct clk_rate_request *req)
{
	if (!mt8377_ddr_proposed())
		req->rate = clk_hw_get_rate(hw);
	else if (req->rate != mt8377_change.target->mainpll)
		return -EINVAL;
	return 0;
}

static int mt8377_mainpll_set(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	if (!mt8377_ddr_proposed() || rate != mt8377_change.target->mainpll ||
	    parent != 26000000)
		return -EPERM;

	/* CCF recalculates descendants but does not propagate .set_rate errors. */
	mt8377_change.target = NULL;
	mt8377_change.status = mt8377_change.apply(mt8377_change.data);
	return mt8377_change.status;
}

int mt8377_mainpll_change(struct clk *clk, unsigned long rate,
			  int (*apply)(void *data), void *data)
{
	const struct mt8377_ddr_rate *target = mt8377_ddr_find_rate(rate);
	int ret;

	if (strcmp(__clk_get_name(clk), "mt8377_mainpll") || !target || !apply)
		return -EINVAL;
	if (cmpxchg(&mt8377_change.owner, NULL, current))
		return -EBUSY;
	mt8377_change.data = data;
	mt8377_change.apply = apply;
	mt8377_change.status = -EBUSY;
	mt8377_change.target = target;
	ret = clk_set_rate(clk, target->mainpll);
	ret = ret ?: mt8377_change.status;
	mt8377_change.target = NULL;
	mt8377_change.apply = NULL;
	mt8377_change.data = NULL;
	/* Clear all references to the caller's stack before admitting a new owner. */
	smp_store_release(&mt8377_change.owner, NULL);
	if (!ret && clk_get_rate(clk) != target->mainpll)
		return -EIO;
	return ret;
}

static const struct clk_ops mt8377_mainpll_ops = {
	.prepare = mt8377_pll_prepare,
	.is_prepared = mt8377_pll_is_prepared,
	.is_enabled = mt8377_pll_is_prepared,
	.recalc_rate = mt8377_pll_rate,
	.determine_rate = mt8377_mainpll_determine,
	.set_rate = mt8377_mainpll_set,
};
#endif

static const struct clk_ops mt8377_pll_ops = {
	.prepare = mt8377_pll_prepare,
	.is_prepared = mt8377_pll_is_prepared,
	.is_enabled = mt8377_pll_is_prepared,
	.recalc_rate = mt8377_pll_rate,
};

/* Expose the inherited crystal leg only. The output may feed the PMIC. */
#define MT8377_PLL_CON1		0x044
#define MT8377_FGCLK_EN		BIT(8)
#define MT8377_FGCLK_32K	BIT(9)
#define MT8377_AUDPLL_CON1	0x1e4
#define MT8377_AUD_CKSEL	BIT(14)

static bool mt8377_fg_26m_selected(struct mt8377_pll *clk, u16 con1)
{
	return !(con1 & MT8377_FGCLK_32K) &&
	       !(readw(clk->base + MT8377_AUDPLL_CON1) & MT8377_AUD_CKSEL);
}

static int mt8377_fg_26m_enabled(struct clk_hw *hw)
{
	struct mt8377_pll *clk = to_mt8377_pll(hw);
	u16 val = readw(clk->base + clk->reg);

	return (val & MT8377_FGCLK_EN) && mt8377_fg_26m_selected(clk, val);
}

static int mt8377_fg_26m_prepare(struct clk_hw *hw)
{
	return mt8377_fg_26m_enabled(hw) ? 0 : -EIO;
}

static unsigned long mt8377_fg_26m_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_pll *clk = to_mt8377_pll(hw);

	return mt8377_fg_26m_selected(clk, readw(clk->base + clk->reg)) ? parent : 0;
}

static const struct clk_ops mt8377_fg_26m_ops = {
	.prepare = mt8377_fg_26m_prepare,
	.is_prepared = mt8377_fg_26m_enabled,
	.is_enabled = mt8377_fg_26m_enabled,
	.recalc_rate = mt8377_fg_26m_rate,
};

/* This 16-bit gate stops the meter window. The oscillator can keep running. */
#define MT8377_CA9_ROSC_CTRL		0x900
#define MT8377_CA9_ROSC_START		GENMASK(1, 0)
#define MT8377_CA9_ROSC_STATUS		0x91c
#define MT8377_CA9_ROSC_BUSY		BIT(0)
#define MT8377_CA9_ROSC_GATE		0x9b0
#define MT8377_CA9_ROSC_26M_STOP	BIT(0)
#define MT8377_CA9_ROSC_MON		0x9b4
#define MT8377_CA9_ROSC_MON_EN		BIT(0)

static int mt8377_rosc_is_enabled(struct clk_hw *hw)
{
	struct mt8377_pll *clk = to_mt8377_pll(hw);

	return !(readw(clk->base + clk->reg) & MT8377_CA9_ROSC_26M_STOP);
}

static int mt8377_rosc_enable(struct clk_hw *hw)
{
	struct mt8377_pll *clk = to_mt8377_pll(hw);
	void __iomem *gate = clk->base + clk->reg;
	u16 val = readw(gate);

	if (val & MT8377_CA9_ROSC_26M_STOP)
		writew(val & ~MT8377_CA9_ROSC_26M_STOP, gate);

	return mt8377_rosc_is_enabled(hw) ? 0 : -EIO;
}

static void mt8377_rosc_disable(struct clk_hw *hw)
{
	struct mt8377_pll *clk = to_mt8377_pll(hw);
	void __iomem *base = clk->base;
	u16 val;

	/* Leave an inherited measurement or autonomous monitor running. */
	if ((readw(base + MT8377_CA9_ROSC_CTRL) & MT8377_CA9_ROSC_START) ||
	    (readw(base + MT8377_CA9_ROSC_STATUS) & MT8377_CA9_ROSC_BUSY) ||
	    (readw(base + MT8377_CA9_ROSC_MON) & MT8377_CA9_ROSC_MON_EN))
		return;

	val = readw(base + clk->reg);
	writew(val | MT8377_CA9_ROSC_26M_STOP, base + clk->reg);
	readw(base + clk->reg);
}

static const struct clk_ops mt8377_rosc_ops = {
	.enable = mt8377_rosc_enable,
	.disable = mt8377_rosc_disable,
	.is_enabled = mt8377_rosc_is_enabled,
};

#define MT8377_MDPLL_ON		0x1310
#define MT8377_CKMUXSEL2		0xb0c
#define MT8377_CKMUXSEL2_MM		GENMASK(15, 14)

struct mt8377_pll_output {
	struct clk_hw hw;
	void __iomem *base;
};

static int mt8377_mm_parent_prepare(struct clk_hw *hw)
{
	struct mt8377_pll_output *clk = container_of(hw, struct mt8377_pll_output, hw);

	/*
	 * DRAM and MM1 may already depend on this source. Adopt the
	 * firmware configuration without retuning or stopping MDPLL.
	 */
	if ((readw(clk->base + MT8377_MDPLL_CON0) & ~BIT(1)) != MT8377_MDPLL_ON ||
	    (readw(clk->base + MT8377_CKMUXSEL2) & MT8377_CKMUXSEL2_MM) !=
	    MT8377_CKMUXSEL2_MM)
		return -EIO;

	return 0;
}

static unsigned long mt8377_mm_parent_rate(struct clk_hw *hw, unsigned long parent)
{
	/* The 260 MHz LARB2 input is qualified only for this MDPLL profile. */
	if (parent != 1040000000 || mt8377_mm_parent_prepare(hw))
		return 0;

	return parent / 4;
}

static const struct clk_ops mt8377_mm_parent_ops = {
	.recalc_rate = mt8377_mm_parent_rate,
	.prepare = mt8377_mm_parent_prepare,
};

#define MT8377_PLL_CON11		0x06c
#define MT8377_PLL_CON11_G3D	GENMASK(11, 10)

/* Reset and the board's normal selection are the only known handoffs. */
static bool mt8377_g3d_available(u16 con11)
{
	u16 source = con11 & MT8377_PLL_CON11_G3D;

	return !source || source == MT8377_PLL_CON11_G3D;
}

static unsigned long mt8377_g3d_parent_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_pll_output *clk = container_of(hw, struct mt8377_pll_output, hw);

	/* Report the rate that prepare can supply, including at cold start. */
	return mt8377_g3d_available(readw(clk->base + MT8377_PLL_CON11)) ? parent : 0;
}

static int mt8377_g3d_parent_prepare(struct clk_hw *hw)
{
	struct mt8377_pll_output *clk = container_of(hw, struct mt8377_pll_output, hw);
	void __iomem *reg = clk->base + MT8377_PLL_CON11;
	u16 old = readw(reg);
	u16 val;

	if (!mt8377_g3d_available(old))
		return -EBUSY;
	if ((old & MT8377_PLL_CON11_G3D) == MT8377_PLL_CON11_G3D)
		return 0;

	writew(old | MT8377_PLL_CON11_G3D, reg);
	val = readw(reg);
	if ((val & MT8377_PLL_CON11_G3D) == MT8377_PLL_CON11_G3D)
		return 0;

	writew((val & ~MT8377_PLL_CON11_G3D) | (old & MT8377_PLL_CON11_G3D), reg);
	readw(reg);
	return -EIO;
}

static const struct clk_ops mt8377_g3d_parent_ops = {
	.prepare = mt8377_g3d_parent_prepare,
	.recalc_rate = mt8377_g3d_parent_rate,
};

static int mt8377_ddr_prepare(struct clk_hw *hw)
{
	struct mt8377_pll_output *clk = container_of(hw, struct mt8377_pll_output, hw);

	/* Adopt only the trained DDR3 clock. Never reprogram a live PLL. */
	if (!mt8377_ddr3_rate(clk->base))
		return -EOPNOTSUPP;

	return 0;
}

static unsigned long mt8377_ddr_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_pll_output *clk = container_of(hw, struct mt8377_pll_output, hw);

	/* The PHY uses MEMPLL directly, the controller sees half that rate. */
#ifdef CONFIG_MTK_MT8377_DDR_DFS
	if (parent && parent == mt8377_ddr_proposed())
		return parent;
#endif
	return parent == mt8377_ddr3_rate(clk->base) ? parent : 0;
}

static const struct clk_ops mt8377_ddr_ops = {
	.prepare = mt8377_ddr_prepare,
	.recalc_rate = mt8377_ddr_rate,
};

static struct clk_hw *mt8377_register_pll_output(struct device *dev, void __iomem *base,
						const struct clk_hw *parent, const char *name,
						const struct clk_ops *ops)
{
	const struct clk_init_data init = {
		.name = name,
		.ops = ops,
		.flags = CLK_GET_RATE_NOCACHE,
		.parent_hws = &parent,
		.num_parents = 1,
	};
	struct mt8377_pll_output *clk;
	int ret;

	clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return ERR_PTR(-ENOMEM);

	clk->base = base;
	clk->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clk->hw);

	return ret ? ERR_PTR(ret) : &clk->hw;
}

struct mt8377_wpll {
	struct clk_hw hw;
	struct regmap *peri;
	void __iomem *base;
	u16 offset;
	u16 mask;
	u16 enabled;
	u8 id;
	unsigned int delay;
	u16 restore;
};

static bool mt8377_wpll_can_gate(struct mt8377_wpll *clk)
{
	u32 cards = GENMASK(18, 15);

	/* All four MSDC gates share this output, including inherited users. */
	if (clk->id == CLK_MT8377_WPLL197)
		return !mt8377_peri_check_off(clk->peri, cards, cards);

	/* Never switch the backup output under a possible graphics user. */
	if (clk->id != CLK_MT8377_WPLL281)
		return true;

	return (readw(clk->base + MT8377_PLL_CON11) & MT8377_PLL_CON11_G3D) ==
	       MT8377_PLL_CON11_G3D;
}

static int mt8377_wpll_enable(struct clk_hw *hw)
{
	struct mt8377_wpll *clk = container_of(hw, struct mt8377_wpll, hw);
	u16 value = readw(clk->base + clk->offset);
	u16 actual;

	clk->restore = value & clk->mask;
	if (clk->restore == clk->enabled)
		return 0;
	if (!mt8377_wpll_can_gate(clk))
		return -EBUSY;
	writew((value & ~clk->mask) | clk->enabled, clk->base + clk->offset);
	if (clk->mask & BIT(0))
		udelay(clk->delay);
	actual = readw(clk->base + clk->offset);
	if (clk->id == CLK_MT8377_UPLL48 || clk->id == CLK_MT8377_WPLL61)
		pm_pr_dbg("mt8377: USB %s MHz on %#x -> %#x\n",
			  clk->id == CLK_MT8377_UPLL48 ? "48" : "61.44", value, actual);
	if ((actual & clk->mask) != clk->enabled) {
		if (((actual ^ clk->restore) & clk->mask) && mt8377_wpll_can_gate(clk))
			writew((actual & ~clk->mask) | clk->restore, clk->base + clk->offset);
		return -EIO;
	}
	return 0;
}

static bool mt8377_usb_idle(struct mt8377_wpll *clk)
{
	u32 mask = BIT(10);

	/*
	 * Linux drops USB0's PHY reference before its bus clock. Only the
	 * AP's USB0 gate can be ignored in that ordering. Either controller
	 * and the infrared timer can still require the bus clock.
	 */
	if (clk->id == CLK_MT8377_WPLL61)
		mask |= BIT(9) | BIT(23);

	return !mt8377_peri_check_off(clk->peri, mask, mask | BIT(9));
}

/* Only the peripheral outputs may drop an inherited enable. */
static void mt8377_wpll_disable(struct clk_hw *hw)
{
	struct mt8377_wpll *clk = container_of(hw, struct mt8377_wpll, hw);
	bool usb = clk->id == CLK_MT8377_UPLL48 || clk->id == CLK_MT8377_WPLL61;
	bool managed = usb || clk->id == CLK_MT8377_WPLL197;
	u16 restore = managed ? 0 : clk->restore;
	u16 mask = clk->mask & ~BIT(0);
	u16 val = readw(clk->base + clk->offset);

	if (!((val ^ restore) & mask) || !mt8377_wpll_can_gate(clk))
		return;

	if (usb && !mt8377_usb_idle(clk))
		return;

	writew((val & ~mask) | (restore & mask), clk->base + clk->offset);
	if (managed) {
		u16 actual = readw(clk->base + clk->offset);

		if (actual & mask)
			pr_err_ratelimited("mt8377: output %#x mask %#x did not stop\n",
					   clk->offset, mask);
		if (usb)
			pm_pr_dbg("mt8377: USB %s MHz off %#x -> %#x\n",
				  clk->id == CLK_MT8377_UPLL48 ? "48" : "61.44", val, actual);
	}
}

static int mt8377_wpll_is_enabled(struct clk_hw *hw)
{
	struct mt8377_wpll *clk = container_of(hw, struct mt8377_wpll, hw);

	return (readw(clk->base + clk->offset) & clk->mask) == clk->enabled;
}

static unsigned long mt8377_wpll_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_wpll *clk = container_of(hw, struct mt8377_wpll, hw);
	void __iomem *reg = clk->base + clk->offset;

	switch (clk->id) {
	case CLK_MT8377_WPLL:
		/* CLKSQ, sigma-delta enabled, documented 983.04 MHz profile. */
		if (parent != 26000000 || readw(reg) & (BIT(12) | BIT(10)) ||
		    readw(reg + 4) != 0x4ac9)
			return 0;
		return 983040000;
	case CLK_MT8377_WPLL197:
		return parent == 983040000 ? 196608000 : 0;
	case CLK_MT8377_WPLL61:
		return parent == 983040000 ? 61440000 : 0;
	case CLK_MT8377_WPLL281:
		/* Nominal backup output. Its exact divider is unspecified. */
		return parent == 983040000 ? 280860000 : 0;
	case CLK_MT8377_WPLL492:
		return parent == 983040000 ? 491520000 : 0;
	case CLK_MT8377_UPLL:
		if (parent != 26000000 || (readw(reg) & ~3) != 0x1710 ||
		    readw(reg + 4) != 0x16)
			return 0;
		return 624000000;
	case CLK_MT8377_UPLL48:
		return parent == 624000000 ? 48000000 : 0;
	case CLK_MT8377_MDPLL297:
		return parent == 1040000000 ? 297142857 : 0;
	default:
		return 0;
	}
}

static const struct clk_ops mt8377_wpll_ops = {
	.enable = mt8377_wpll_enable,
	.disable = mt8377_wpll_disable,
	.is_enabled = mt8377_wpll_is_enabled,
	.recalc_rate = mt8377_wpll_rate,
};

static struct clk_hw *mt8377_register_wpll(struct platform_device *pdev, struct regmap *peri,
					   void __iomem *base, unsigned int index,
					   struct clk_hw **hws)
{
	static const struct {
		const char *name;
		u16 offset, mask, enabled;
		unsigned int delay;
	} outputs[] = {
		[CLK_MT8377_WPLL] = { "mt8377_wpll", MT8377_WPLL_CON0, BIT(0), BIT(0), 30 },
		[CLK_MT8377_WPLL197] = { "mt8377_wpll197", MT8377_WPLL_CON0, BIT(1), BIT(1) },
		[CLK_MT8377_WPLL61] = { "mt8377_wpll61", MT8377_WPLL_CON0, BIT(14), BIT(14) },
		[CLK_MT8377_WPLL281] = { "mt8377_wpll281", MT8377_WPLL_CON0, BIT(2), BIT(2) },
		[CLK_MT8377_WPLL492] = { "mt8377_wpll492", MT8377_WPLL_CON0, BIT(3), BIT(3) },
		[CLK_MT8377_UPLL] = { "mt8377_upll", MT8377_UPLL_CON0, BIT(0), 0, 20 },
		[CLK_MT8377_UPLL48] = { "mt8377_upll48", MT8377_UPLL_CON0, BIT(1), BIT(1) },
		[CLK_MT8377_MDPLL297] = { "mt8377_mdpll297", MT8377_MDPLL_CON0, BIT(1), BIT(1) },
	};
	struct clk_parent_data parent = { .index = 0 };
	const struct clk_init_data init = {
		.name = outputs[index].name,
		.ops = &mt8377_wpll_ops,
		.parent_data = &parent,
		.num_parents = 1,
		/* Peripheral output votes must never stop either source PLL. */
		.flags = CLK_GET_RATE_NOCACHE |
			 (index == CLK_MT8377_WPLL || index == CLK_MT8377_UPLL ?
			  CLK_IS_CRITICAL : CLK_IGNORE_UNUSED),
	};
	struct mt8377_wpll *clk;
	int ret;

	if (outputs[index].offset == MT8377_WPLL_CON0 && index != CLK_MT8377_WPLL)
		parent.hw = hws[CLK_MT8377_WPLL];
	else if (index == CLK_MT8377_UPLL48)
		parent.hw = hws[CLK_MT8377_UPLL];
	else if (index == CLK_MT8377_MDPLL297)
		parent.hw = hws[CLK_MT8377_MDPLL];

	clk = devm_kzalloc(&pdev->dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return ERR_PTR(-ENOMEM);
	clk->base = base;
	clk->peri = peri;
	clk->offset = outputs[index].offset;
	clk->mask = outputs[index].mask;
	clk->enabled = outputs[index].enabled;
	clk->id = index;
	clk->delay = outputs[index].delay;
	clk->hw.init = &init;
	ret = devm_clk_hw_register(&pdev->dev, &clk->hw);
	return ret ? ERR_PTR(ret) : &clk->hw;
}

/* The sensor controls occupy the 16-bit window within APMIXEDSYS. */
static const struct regmap_config mt8377_sensor_map = {
	.name = "thermal",
	.reg_bits = 32,
	.val_bits = 16,
	.reg_stride = 4,
	.max_register = 0xc,
};

static int mt8377_apmixed_probe(struct platform_device *pdev)
{
	static const struct {
		unsigned int id;
		const char *name;
		u16 reg;
	} plls[] = {
		{ CLK_MT8377_MAINPLL, "mt8377_mainpll", MT8377_MAINPLL_CON0 },
		{ CLK_MT8377_ARMPLL, "mt8377_armpll", MT8377_ARMPLL_CON0 },
		{ CLK_MT8377_MDPLL, "mt8377_mdpll", MT8377_MDPLL_CON0 },
		{ CLK_MT8377_MEMPLL, "mt8377_mempll", MT8377_MEMPLL_CON0 },
		{ CLK_MT8377_IPLL, "mt8377_ipll", MT8377_IPLL_CON0 },
		{ CLK_MT8377_AUDPLL, "mt8377_audpll", MT8377_AUDPLL_CON0 },
		{ CLK_MT8377_TVDDS, "mt8377_tvdds", MT8377_TVDDS_CON2 },
		{ CLK_MT8377_CA9_ROSC_26M, "mt8377_ca9_rosc_26m", MT8377_CA9_ROSC_GATE },
		{ CLK_MT8377_FG_26M, "mt8377_fg_26m", MT8377_PLL_CON1 },
	};
	static const u8 outputs[] = {
		CLK_MT8377_WPLL, CLK_MT8377_WPLL197, CLK_MT8377_WPLL61, CLK_MT8377_UPLL,
		CLK_MT8377_WPLL281, CLK_MT8377_WPLL492,
		CLK_MT8377_UPLL48, CLK_MT8377_MDPLL297,
	};
	const struct clk_parent_data ref = { .index = 0 };
	const struct clk_parent_data abb = { .fw_name = "abb32k" };
	const struct clk_parent_data tv = { .name = "mt8377_upll", .index = -1 };
	const struct clk_parent_data bus = { .name = "mt8377_axi", .index = -1 };
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct clk_hw **hws;
	struct device_node *peri __free(device_node) = NULL;
	struct regmap *map, *peri_map = NULL;
	void __iomem *base;
	int i, ret;

	/* MIPI TX shares the 32-bit analog control bank on older DTs too. */
	map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(map))
		return PTR_ERR(map);

	peri = of_find_compatible_node(NULL, NULL, "mediatek,mt8377-pericfg");
	if (peri && of_device_is_available(peri)) {
		peri_map = device_node_to_regmap(peri);
		if (IS_ERR(peri_map))
			return PTR_ERR(peri_map);
	}

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	data = devm_kzalloc(dev, struct_size(data, hws, CLK_MT8377_APMIXED_NR_CLK), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = CLK_MT8377_APMIXED_NR_CLK;
	hws = data->hws;
	for (i = 0; i < ARRAY_SIZE(plls); i++) {
		struct clk_init_data init = {
			.name = plls[i].name,
			.ops = &mt8377_pll_ops,
			.parent_data = &ref,
			.num_parents = 1,
			.flags = CLK_GET_RATE_NOCACHE | CLK_IGNORE_UNUSED,
		};
		struct mt8377_pll *pll;

		switch (plls[i].reg) {
#ifdef CONFIG_MTK_MT8377_DDR_DFS
		case MT8377_MAINPLL_CON0:
			init.ops = &mt8377_mainpll_ops;
			break;
#endif
		case MT8377_MEMPLL_CON0:
			init.parent_data = &bus;
			break;
		case MT8377_PLL_CON1:
			init.ops = &mt8377_fg_26m_ops;
			break;
		case MT8377_CA9_ROSC_GATE:
			init.ops = &mt8377_rosc_ops;
			init.flags = 0;
			break;
		case MT8377_TVDDS_CON2:
			init.ops = &mt8377_tv_ops;
			init.flags |= CLK_SET_RATE_GATE;
			init.parent_data = &tv;
			break;
		case MT8377_AUDPLL_CON0:
			if (of_property_match_string(dev->of_node, "clock-names", "abb32k") < 0)
				break;
			init.parent_data = &abb;
			fallthrough;
		case MT8377_IPLL_CON0:
			init.ops = &mt8377_aux_ops;
			break;
		}

		pll = devm_kzalloc(dev, sizeof(*pll), GFP_KERNEL);
		if (!pll)
			return -ENOMEM;
		pll->base = base;
		pll->peri = peri_map;
		pll->reg = plls[i].reg;
		pll->hw.init = &init;
		ret = devm_clk_hw_register(dev, &pll->hw);
		if (ret)
			return ret;
		hws[plls[i].id] = &pll->hw;
	}

	for (i = 0; i < ARRAY_SIZE(outputs); i++) {
		int id = outputs[i];

		hws[id] = mt8377_register_wpll(pdev, peri_map, base, id, hws);
		if (IS_ERR(hws[id]))
			return PTR_ERR(hws[id]);
	}

	/* Frequency meter source 0x0d has no separate WPLL_CON0 gate. */
	hws[CLK_MT8377_WPLL123] =
		devm_clk_hw_register_fixed_factor_parent_hw(dev, "mt8377_wpll123",
							     hws[CLK_MT8377_WPLL],
							     CLK_GET_RATE_NOCACHE, 1, 8);
	if (IS_ERR(hws[CLK_MT8377_WPLL123]))
		return PTR_ERR(hws[CLK_MT8377_WPLL123]);

	hws[CLK_MT8377_DDR] =
		mt8377_register_pll_output(dev, base, hws[CLK_MT8377_MEMPLL],
					   "mt8377_ddr", &mt8377_ddr_ops);
	if (IS_ERR(hws[CLK_MT8377_DDR]))
		return PTR_ERR(hws[CLK_MT8377_DDR]);

	hws[CLK_MT8377_MM_PARENT] =
		mt8377_register_pll_output(dev, base, hws[CLK_MT8377_MDPLL],
					   "mt8377_mm_parent", &mt8377_mm_parent_ops);
	if (IS_ERR(hws[CLK_MT8377_MM_PARENT]))
		return PTR_ERR(hws[CLK_MT8377_MM_PARENT]);
	hws[CLK_MT8377_G3D_PARENT] =
		mt8377_register_pll_output(dev, base, hws[CLK_MT8377_MM_PARENT],
					   "mt8377_g3d_parent", &mt8377_g3d_parent_ops);
	if (IS_ERR(hws[CLK_MT8377_G3D_PARENT]))
		return PTR_ERR(hws[CLK_MT8377_G3D_PARENT]);

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
	if (ret || !of_get_available_child_count(dev->of_node))
		return ret;

	map = devm_regmap_init_mmio(dev, base + 0x800, &mt8377_sensor_map);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return devm_of_platform_populate(dev);
}

static u8 mt8377_mux_parent(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mux;

	if (regmap_read(clk->map, clk->reg, &mux))
		return clk_hw_get_num_parents(hw);
	return (mux >> clk->shift) & clk->mask;
}

/*
 * The MT6577 clock manager holds the 197 MHz output for every active
 * host. Keep this vote separate from the selected serial clock rate.
 * CLK_SET_PARENT_GATE keeps the parent fixed until unprepare.
 */
static bool mt8377_msdc_needs_aux(struct mt8377_root_clk *clk)
{
	return clk->msdc_aux && clk_hw_get_parent(&clk->hw) != __clk_get_hw(clk->msdc_aux);
}

static int mt8377_mux_prepare(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mux;
	int ret;

	ret = regmap_read(clk->map, clk->reg, &mux);
	if (ret)
		return ret;
	mux = (mux >> clk->shift) & clk->mask;
	if (mux >= clk_hw_get_num_parents(hw))
		return -EINVAL;

	if (!clk_hw_get_parent(hw))
		return -ENODEV;
	if (clk_hw_get_parent_by_index(hw, mux) != clk_hw_get_parent(hw))
		return -EIO;
	return mt8377_msdc_needs_aux(clk) ? clk_prepare_enable(clk->msdc_aux) : 0;
}

static void mt8377_mux_unprepare(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);

	if (mt8377_msdc_needs_aux(clk))
		clk_disable_unprepare(clk->msdc_aux);
}

static int mt8377_mux_check_off(struct mt8377_root_clk *clk)
{
	u32 mask = BIT(clk->gate);
	u32 val;
	int ret;

	if (clk->gate_reg == MT8377_PERI_PDN_AP)
		return mt8377_peri_check_off(clk->map, mask, mask);

	/* The display mux has a single gate in TOPCKGEN. */
	ret = regmap_read(clk->map, clk->gate_reg, &val);
	if (ret)
		return ret;

	return val & mask ? 0 : -EBUSY;
}

static int mt8377_mux_set_parent(struct clk_hw *hw, u8 index)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mask = (u32)clk->mask << clk->shift;
	u32 select = (u32)index << clk->shift;
	u32 old, val;
	int ret;

	/* Reject reserved encodings and inputs absent from the board. */
	if (index >= clk_hw_get_num_parents(hw) || index > clk->mask)
		return -EINVAL;
	ret = regmap_read(clk->map, clk->reg, &old);
	if (ret || (old & mask) == select)
		return ret;

	/* A bootloader may still have the leaf running despite a zero CCF count. */
	ret = mt8377_mux_check_off(clk);
	if (ret)
		return ret;

	ret = regmap_update_bits(clk->map, clk->reg, mask, select);
	if (ret)
		return ret;
	ret = regmap_read(clk->map, clk->reg, &val);
	if (!ret && (val & mask) == select)
		return 0;

	if (mt8377_mux_check_off(clk) ||
	    regmap_update_bits(clk->map, clk->reg, mask, old) ||
	    regmap_read(clk->map, clk->reg, &val) || (val & mask) != (old & mask))
		return -EUCLEAN;
	return ret ?: -EIO;
}

static const struct clk_ops mt8377_mux_ops = {
	.prepare = mt8377_mux_prepare,
	.unprepare = mt8377_mux_unprepare,
	.get_parent = mt8377_mux_parent,
	.set_parent = mt8377_mux_set_parent,
	.determine_rate = clk_hw_determine_rate_no_reparent,
};

static unsigned long mt8377_usb_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mux;

	if (regmap_read(clk->map, 0x0c, &mux) || (mux & BIT(2)))
		return 0;
	return parent;
}

static const struct clk_ops mt8377_usb_ops = {
	.recalc_rate = mt8377_usb_rate,
};

static u8 mt8377_f26m_parent(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 val;

	if (regmap_read(clk->map, 0x00, &val))
		return 2;
	return !!(val & BIT(7));
}

static unsigned long mt8377_f26m_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 val;

	if (regmap_read(clk->map, 0x0c, &val))
		return 0;
	return val & BIT(1) ? parent / 8 : parent;
}

static const struct clk_ops mt8377_f26m_ops = {
	.get_parent = mt8377_f26m_parent,
	.recalc_rate = mt8377_f26m_rate,
};

/* CKMUX6 and CKDIV4 feed the private Cortex-A9 timer and GIC. */
static u8 mt8377_fix_parent(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 val;

	if (regmap_read(clk->map, 0x00, &val))
		return 2;
	return !!(val & BIT(9));
}

static unsigned long mt8377_fix_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 val;

	if (regmap_read(clk->map, 0x14, &val))
		return 0;
	return val & BIT(1) ? parent / 2 : parent;
}

static const struct clk_ops mt8377_fix_ops = {
	.get_parent = mt8377_fix_parent,
	.recalc_rate = mt8377_fix_rate,
};

static u8 mt8377_axi_parent(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mux;

	if (regmap_read(clk->map, 0, &mux))
		return 0;
	mux &= 3;
	return mux;
}

static unsigned long mt8377_axi_rate(struct clk_hw *hw, unsigned long parent)
{
	static const unsigned int divisors[] = { 1, 4, 5, 6 };
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 divider;

	if (regmap_read(clk->map, 4, &divider))
		return 0;
	return parent / divisors[FIELD_GET(GENMASK(4, 3), divider)];
}

static const struct clk_ops mt8377_axi_ops = {
	.get_parent = mt8377_axi_parent,
	.recalc_rate = mt8377_axi_rate,
};

/* CKDIV0 feeds AXI and, in synchronous mode, the CPU. */
static u8 mt8377_cpu_parent(struct clk_hw *hw)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mux;

	if (regmap_read(clk->map, MT8377_TOP_CKMUXSEL, &mux))
		return 5;
	if (mux & BIT(6))
		return FIELD_GET(GENMASK(3, 2), mux);
	/* In synchronous mode source 2 is WPLL, not ARMPLL. */
	return (mux & 3) == 2 ? 4 : mux & 3;
}

static unsigned long mt8377_cpu_div_rate(unsigned long parent, u32 divider)
{
	u32 div = FIELD_GET(GENMASK(4, 3), divider);
	u32 step;

	if (!div)
		return parent;
	div += 3;
	step = min(div - 1, divider & 7);
	return div_u64((u64)parent * (div - step), div);
}

static unsigned long mt8377_cpu_rate(struct clk_hw *hw, unsigned long parent)
{
	struct mt8377_root_clk *clk = to_mt8377_root(hw);
	u32 mux, divider;

	if (regmap_read(clk->map, MT8377_TOP_CKMUXSEL, &mux) ||
	    regmap_read(clk->map, mux & BIT(6) ? MT8377_TOP_CKDIV1 : 4, &divider))
		return 0;
	return mt8377_cpu_div_rate(parent, divider);
}

static int mt8377_cpu_divider(struct regmap *map, u32 *divider)
{
	u32 mux, misc;

	if (regmap_read(map, MT8377_TOP_CKMUXSEL, &mux) ||
	    regmap_read(map, MT8377_TOP_MISC, &misc) ||
	    regmap_read(map, MT8377_TOP_CKDIV1, divider))
		return -EIO;
	if ((mux & MT8377_CPU_MUX_MASK) != MT8377_CPU_ASYNC_ARMPLL ||
	    (misc & BIT(0)) || !mt8377_cpu_divider_valid(*divider))
		return -EOPNOTSUPP;
	return 0;
}

static int mt8377_cpu_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long best = 0, delta = ULONG_MAX;
	unsigned int i;
	u32 divider;
	int ret;

	ret = mt8377_cpu_divider(to_mt8377_root(hw)->map, &divider);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(mt8377_cpu_dividers); i++) {
		unsigned long rate, diff;

		rate = mt8377_cpu_div_rate(req->best_parent_rate, mt8377_cpu_dividers[i]);
		if (rate < req->min_rate || rate > req->max_rate)
			continue;
		diff = rate > req->rate ? rate - req->rate : req->rate - rate;
		if (diff < delta) {
			best = rate;
			delta = diff;
		}
	}
	if (!best)
		return -EINVAL;
	req->rate = best;
	return 0;
}

static int mt8377_cpu_set_rate(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	struct regmap *map = to_mt8377_root(hw)->map;
	u32 old, readback;
	unsigned int i;
	int ret;

	/* No PLL, voltage, source or AXI divider changes. */
	if (!parent)
		return -EINVAL;
	ret = mt8377_cpu_divider(map, &old);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(mt8377_cpu_dividers); i++) {
		u32 code = mt8377_cpu_dividers[i];

		if (mt8377_cpu_div_rate(parent, code) != rate)
			continue;
		if (code == old)
			return 0;
		ret = regmap_write(map, MT8377_TOP_CKDIV1, code);
		if (ret)
			return ret;
		if (!regmap_read(map, MT8377_TOP_CKDIV1, &readback) && readback == code)
			return 0;
		if (regmap_write(map, MT8377_TOP_CKDIV1, old) ||
		    regmap_read(map, MT8377_TOP_CKDIV1, &readback) || readback != old)
			pr_err_ratelimited("mt8377: failed to restore CPU divider %#x\n", old);
		return -EIO;
	}
	return -EINVAL;
}

static const struct clk_ops mt8377_cpu_ops = {
	.get_parent = mt8377_cpu_parent,
	.recalc_rate = mt8377_cpu_rate,
};

static const struct clk_ops mt8377_cpu_div_ops = {
	.get_parent = mt8377_cpu_parent,
	.recalc_rate = mt8377_cpu_rate,
	.determine_rate = mt8377_cpu_determine_rate,
	.set_rate = mt8377_cpu_set_rate,
};

static const struct mtk_gate_regs mt8377_peri_regs = {
	.sta_ofs = MT8377_PERI_PDN_AP,
	.set_ofs = MT8377_PERI_PDN_AP,
	.clr_ofs = MT8377_PERI_PDN_AP,
};

static const struct mtk_gate_regs mt8377_peri1_regs = {
	.sta_ofs = 0x14,
	.set_ofs = 0x14,
	.clr_ofs = 0x14,
};

/*
 * The timer is already in use before this controller probes. The dual
 * I2C bus driver decides whether both masters are idle before gating.
 * SIMIF0/1, the keypad and MD HIF are outside the AP clock mask. Do
 * not register writable gates for them, even with CLK_IGNORE_UNUSED.
 */
#define GATE_PERI(_id, _name, _parent, _bit, _flags) \
	GATE_MTK_FLAGS(CLK_MT8377_ ## _id, "mt8377_" _name, _parent, \
		       &mt8377_peri_regs, _bit, &mtk_clk_gate_ops_no_setclr, _flags)

/*
 * A non-Linux user can outlive every reference counted here. Avoid
 * switching an inherited gate when its last Linux user goes away.
 */
#define GATE_SHARED(_id, _name, _bank, _bit, _parent) \
	GATE_MTK_FLAGS(CLK_MT8377_ ## _id, "mt8377_" _name, _parent, \
		       &mt8377_ ## _bank ## _regs, _bit, \
		       &mtk_clk_gate_ops_readonly, CLK_IGNORE_UNUSED)

/* The prepare lock serializes these votes against the entire SRAM switch.
 * A prepared UART or APDMA channel may still be receiving data.
 */
#define MT8377_AXI_GATE (IS_ENABLED(CONFIG_MTK_MT8377_DDR_DFS) ? CLK_SET_RATE_GATE : 0)

static const struct mtk_gate mt8377_peri_gates[] = {
	GATE_PERI(NFI, "nfi", "mt8377_nfi_sel", 0, MT8377_AXI_GATE),
	/* Sensing interval and period scale with the quarter-rate bus clock. */
	GATE_PERI(THERM, "therm", "mt8377_axi_quarter", 1, MT8377_AXI_GATE),
	GATE_PERI(PWM1, "pwm1", "mt8377_pwm_ref", 2, 0),
	GATE_PERI(PWM2, "pwm2", "mt8377_pwm_ref", 3, 0),
	GATE_PERI(PWM3, "pwm3", "mt8377_pwm_ref", 4, 0),
	GATE_PERI(PWM456, "pwm456", "mt8377_pwm_ref", 5, 0),
	GATE_PERI(PWM7, "pwm7", "mt8377_pwm_ref", 6, 0),
	GATE_PERI(USB, "usb", "mt8377_usb_sel", 9, 0),
	GATE_PERI(USB2, "usb2", "mt8377_usb_sel", 10, 0),
	/* AP-side register port. The modem has its own clock domain. */
	GATE_SHARED(CCIF, "ccif", peri, 11, "mt8377_axi_quarter"),
	/* GDMA read limiter counts one AXI/4 cycle per delay step. */
	GATE_PERI(APDMA, "apdma", "mt8377_axi_quarter", 12, MT8377_AXI_GATE),
	/* Firmware owns keypad power. Require an open path for matrix scans. */
	GATE_SHARED(KP, "kp", peri, 14, NULL),
	GATE_PERI(MSDC0, "msdc0", "mt8377_msdc0_sel", 15, 0),
	/* MSDC1 can arrive with SDC_STS.SDCBUSY asserted. */
	GATE_SHARED(MSDC1, "msdc1", peri, 16, "mt8377_msdc1_sel"),
	GATE_PERI(MSDC2, "msdc2", "mt8377_msdc2_sel", 17, 0),
	GATE_PERI(MSDC3, "msdc3", "mt8377_msdc3_sel", 18, 0),
	GATE_PERI(APHIF, "aphif", NULL, 19, 0),
	/* The arbiter counts AXI/2 cycles independently of pad traffic. */
	GATE_PERI(NLI_ARB, "nli_arb", "mt8377_axi_half", 21, MT8377_AXI_GATE),
	GATE_PERI(ACCDET, "accdet", NULL, 22, 0),
	GATE_PERI(IRDA, "irda", "mt8377_wpll61", 23, 0),
	GATE_PERI(UART0, "uart0", "mt8377_pwm_ref", 24, MT8377_AXI_GATE),
	GATE_PERI(UART1, "uart1", "mt8377_pwm_ref", 25, MT8377_AXI_GATE),
	GATE_PERI(UART2, "uart2", "mt8377_pwm_ref", 26, MT8377_AXI_GATE),
	GATE_PERI(UART3, "uart3", "mt8377_pwm_ref", 27, MT8377_AXI_GATE),
	GATE_PERI(I2C0, "i2c0", "mt8377_axi", 28, 0),
	GATE_PERI(I2C1, "i2c1", "mt8377_axi", 29, MT8377_AXI_GATE),
	GATE_PERI(I2C_DUAL, "i2c_dual", "mt8377_axi", 30, CLK_IGNORE_UNUSED | MT8377_AXI_GATE),
	GATE_PERI(AUXADC, "auxadc", "mt8377_axi_quarter", 31, MT8377_AXI_GATE),
	GATE_MTK_FLAGS(CLK_MT8377_SEJ, "mt8377_sej", NULL, &mt8377_peri1_regs,
		       0, &mtk_clk_gate_ops_no_setclr, 0),
	GATE_MTK_FLAGS(CLK_MT8377_TRNG, "mt8377_trng", NULL, &mt8377_peri1_regs,
		       1, &mtk_clk_gate_ops_no_setclr, 0),
};

static const struct mtk_gate_regs mt8377_infra_regs = {
	.sta_ofs = 0x40,
	.set_ofs = 0x40,
	.clr_ofs = 0x40,
};

static const struct mtk_gate_regs mt8377_top_regs = {
	.sta_ofs = 0x20,
	.set_ofs = 0x20,
	.clr_ofs = 0x20,
};

#define GATE_INFRA(_id, _name, _bank, _bit, _parent, _flags) \
	GATE_MTK_FLAGS(CLK_MT8377_ ## _id, "mt8377_" _name, _parent, \
		       &mt8377_ ## _bank ## _regs, _bit, \
		       &mtk_clk_gate_ops_no_setclr, _flags)

static const struct mtk_gate mt8377_infra_gates[] = {
	GATE_SHARED(INFRA_DBG, "infra_dbg", infra, 0, NULL),
	/* MM1 can have boot-enabled masters before their first Linux vote. */
	GATE_INFRA(INFRA_SMI, "infra_smi", infra, 1, "mt8377_axi", CLK_IS_CRITICAL),
	GATE_SHARED(INFRA_RINGOSC, "infra_ringosc", infra, 2, NULL),
	GATE_INFRA(TOP_MM, "top_mm", top, 5, "mt8377_mm_parent", CLK_IGNORE_UNUSED),
	GATE_INFRA(TOP_SLCD, "top_slcd", top, 6, "mt8377_mm_half", 0),
	/* Older DTs lack the DPI reference to this shared gate. */
	GATE_INFRA(TOP_SPI, "top_spi", top, 7, "mt8377_mm_half", CLK_IGNORE_UNUSED),
	GATE_INFRA(TOP_GDC, "top_gdc", top, 8, NULL, CLK_IGNORE_UNUSED),
	GATE_INFRA(TOP_DPI, "top_dpi", top, 9, "mt8377_dpi_sel", CLK_IGNORE_UNUSED),
	GATE_INFRA(TOP_DSI, "top_dsi", top, 10, "mt8377_dsi_phy", 0),
	GATE_INFRA(TOP_CAM, "top_cam", top, 11, NULL, 0),
	GATE_INFRA(TOP_CAM2, "top_cam2", top, 12, NULL, 0),
	/* The NAND/LCD bus can also be used by the modem host interface. */
	GATE_SHARED(TOP_NLI, "top_nli", top, 13, "mt8377_axi_half"),
	GATE_SHARED(TOP_EFUSE, "top_efuse", top, 15, NULL),
	GATE_SHARED(TOP_MCUDBG, "top_mcudbg", top, 17, NULL),
};

/*
 * Both timer drivers run before platform probe. Keep only the timer paths
 * here. The full providers reuse the same critical gates after the PLLs
 * and the other suppliers are available.
 */
static struct mt8377_root_clk mt8377_f26m, mt8377_fix;
static struct clk_hw *mt8377_fix_hw, *mt8377_gpt_hw;

static struct clk_hw *__init mt8377_timer_gate(struct device_node *np,
					      const struct mtk_gate *gate,
					      unsigned int count)
{
	struct clk_hw_onecell_data *data;
	struct clk_hw *hw;
	int i, ret;

	data = mtk_alloc_clk_data(count);
	if (!data)
		return ERR_PTR(-ENOMEM);
	for (i = 0; i < count; i++)
		data->hws[i] = ERR_PTR(-EPROBE_DEFER);

	ret = mtk_clk_register_gates(NULL, np, gate, 1, data);
	if (ret) {
		mtk_free_clk_data(data);
		return ERR_PTR(ret);
	}

	hw = data->hws[gate->id];
	ret = of_clk_add_hw_provider(np, of_clk_hw_onecell_get, data);
	if (ret) {
		/* The platform driver still needs the critical gate. */
		pr_err("%pOF: failed to expose %s early: %d\n", np, gate->name, ret);
		mtk_free_clk_data(data);
	}
	return hw;
}

static void __init mt8377_peri_early(struct device_node *np)
{
	static struct mtk_gate gpt = GATE_PERI(APXGPT, "apxgpt", NULL, 13, CLK_IS_CRITICAL);

	/* Old descriptions supplied 13 MHz directly to the GPT. */
	gpt.parent_name = of_clk_get_parent_name(np, 4);
	mt8377_gpt_hw = mt8377_timer_gate(np, &gpt, CLK_MT8377_PERI_NR_CLK);
}
CLK_OF_DECLARE_DRIVER(mt8377_peri, "mediatek,mt8377-pericfg", mt8377_peri_early);
CLK_OF_DECLARE_DRIVER(mt6577_peri, "mediatek,mt6577-pericfg", mt8377_peri_early);

static void __init mt8377_infra_early(struct device_node *np)
{
	/* Gating bit 14 stalls private timer and GIC register accesses. */
	static const struct mtk_gate fix_gate =
		GATE_INFRA(TOP_FIX, "top_fix", top, 14, "mt8377_fix_sel", CLK_IS_CRITICAL);
	const struct clk_parent_data f26m_parents[] = { { .index = 0 }, { .index = 3 } };
	const struct clk_parent_data fix_parents[] = {
		{ .index = 5 }, { .hw = &mt8377_f26m.hw },
	};
	const struct clk_init_data f26m_init = {
		.name = "mt8377_f26m",
		.ops = &mt8377_f26m_ops,
		.parent_data = f26m_parents,
		.num_parents = ARRAY_SIZE(f26m_parents),
		.flags = CLK_GET_RATE_NOCACHE,
	};
	const struct clk_init_data fix_init = {
		.name = "mt8377_fix_sel",
		.ops = &mt8377_fix_ops,
		.parent_data = fix_parents,
		.num_parents = ARRAY_SIZE(fix_parents),
		.flags = CLK_GET_RATE_NOCACHE,
	};
	struct regmap *map = device_node_to_regmap(np);
	int ret;

	if (IS_ERR(map)) {
		mt8377_fix_hw = ERR_CAST(map);
		return;
	}
	mt8377_f26m.map = map;
	mt8377_f26m.hw.init = &f26m_init;
	ret = of_clk_hw_register(np, &mt8377_f26m.hw);
	if (ret)
		goto err;
	mt8377_fix.map = map;
	mt8377_fix.hw.init = &fix_init;
	ret = of_clk_hw_register(np, &mt8377_fix.hw);
	if (ret) {
		clk_hw_unregister(&mt8377_f26m.hw);
		goto err;
	}
	mt8377_fix_hw = mt8377_timer_gate(np, &fix_gate, CLK_MT8377_INFRA_NR_CLK);
	return;

err:
	mt8377_fix_hw = ERR_PTR(ret);
}
CLK_OF_DECLARE_DRIVER(mt8377_infra, "mediatek,mt8377-infracfg", mt8377_infra_early);
CLK_OF_DECLARE_DRIVER(mt6577_infra, "mediatek,mt6577-infracfg", mt8377_infra_early);

/* Do not expose the shared AXI, CPU, DRAM or SRAM reset controls. */
static u16 mt8377_infra_rst_banks[] = { 0x30 };
static u16 mt8377_infra_rst_map[] = {
	[MT8377_INFRA_RST_RINGOSC] = 9,
	[MT8377_INFRA_RST_SMI] = 8,
	[MT8377_INFRA_RST_EINT] = 7,
	[MT8377_INFRA_RST_GPIO] = 6,
};

static const struct mtk_clk_rst_desc mt8377_infra_rst = {
	.version = MTK_RST_SIMPLE,
	.rst_bank_ofs = mt8377_infra_rst_banks,
	.rst_status_ofs = mt8377_infra_rst_banks,
	.rst_bank_nr = ARRAY_SIZE(mt8377_infra_rst_banks),
	.rst_idx_map = mt8377_infra_rst_map,
	.rst_idx_map_nr = ARRAY_SIZE(mt8377_infra_rst_map),
};

static u16 mt8377_peri_rst_banks[] = { 0x00 };
static u16 mt8377_peri_rst_map[] = {
	[MT8377_PERI_RST_UART0] = 0,
	[MT8377_PERI_RST_UART1] = 1,
	[MT8377_PERI_RST_UART2] = 2,
	[MT8377_PERI_RST_UART3] = 3,
	[MT8377_PERI_RST_IRDA] = 4,
	[MT8377_PERI_RST_ACCDET] = 5,
	[MT8377_PERI_RST_APHIF] = 6,
	[MT8377_PERI_RST_CCIF] = 7,
	[MT8377_PERI_RST_MDHIF] = 8,
	[MT8377_PERI_RST_NLI] = 9,
	[MT8377_PERI_RST_AUXADC] = 10,
	[MT8377_PERI_RST_DMA] = 11,
	[MT8377_PERI_RST_GPT] = 12,
	[MT8377_PERI_RST_TRNG] = 13,
	[MT8377_PERI_RST_NFI] = 14,
	[MT8377_PERI_RST_PWM] = 15,
	[MT8377_PERI_RST_THERM] = 16,
	[MT8377_PERI_RST_SIM0] = 17,
	[MT8377_PERI_RST_SIM1] = 18,
	[MT8377_PERI_RST_MSDC0] = 19,
	[MT8377_PERI_RST_MSDC1] = 20,
	[MT8377_PERI_RST_MSDC2] = 21,
	[MT8377_PERI_RST_MSDC3] = 22,
	[MT8377_PERI_RST_I2C0] = 23,
	[MT8377_PERI_RST_I2C1] = 24,
	[MT8377_PERI_RST_I2C_DUAL] = 25,
	[MT8377_PERI_RST_KP] = 26,
	[MT8377_PERI_RST_USB] = 28,
	[MT8377_PERI_RST_RTC] = 29,
};

static const struct mtk_clk_rst_desc mt8377_peri_rst = {
	.version = MTK_RST_SIMPLE,
	.rst_bank_ofs = mt8377_peri_rst_banks,
	.rst_status_ofs = mt8377_peri_rst_banks,
	.rst_bank_nr = ARRAY_SIZE(mt8377_peri_rst_banks),
	.rst_idx_map = mt8377_peri_rst_map,
	.rst_idx_map_nr = ARRAY_SIZE(mt8377_peri_rst_map),
};

static void mt8377_unregister_peri(void *data)
{
	mtk_clk_unregister_gates(mt8377_peri_gates, ARRAY_SIZE(mt8377_peri_gates), data);
}

static void mt8377_unregister_infra(void *data)
{
	mtk_clk_unregister_gates(mt8377_infra_gates, ARRAY_SIZE(mt8377_infra_gates), data);
}

static int mt8377_peri_probe(struct platform_device *pdev)
{
	static const struct {
		const char *name;
		u8 id, gate, reg, shift, mask;
	} muxes[] = {
		{ "mt8377_msdc0_sel", CLK_MT8377_MSDC0_SEL, 15, 0x0c, 0, 3 },
		{ "mt8377_msdc1_sel", CLK_MT8377_MSDC1_SEL, 16, 0x0c, 3, 3 },
		{ "mt8377_msdc2_sel", CLK_MT8377_MSDC2_SEL, 17, 0x0c, 5, 3 },
		{ "mt8377_msdc3_sel", CLK_MT8377_MSDC3_SEL, 18, 0x0c, 7, 3 },
		{ "mt8377_nfi_sel", CLK_MT8377_NFI_SEL, 0, 0x2c, 0, 1 },
	};
	const struct clk_parent_data nfi_parents[] = {
		{ .name = "mt8377_axi_quarter", .index = -1 },
		{ .name = "mt8377_axi_half", .index = -1 },
	};
	const struct clk_parent_data msdc_parents[] = {
		{ .index = 1 }, { .index = 2 }, { .index = 5 },
	};
	struct clk_init_data init = {
		.ops = &mt8377_mux_ops,
		.flags = CLK_GET_RATE_NOCACHE | CLK_SET_PARENT_GATE,
	};
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct mt8377_root_clk *mux, *usb;
	struct clk_bulk_data *inputs;
	struct clk_hw *reference;
	struct regmap *map;
	int i, num_inputs, ret;

	num_inputs = devm_clk_bulk_get_all(dev, &inputs);
	if (num_inputs < 0)
		return dev_err_probe(dev, num_inputs, "Missing peripheral clock inputs\n");
	if (num_inputs < 4 || num_inputs > 6)
		return -EINVAL;
	if (IS_ERR_OR_NULL(mt8377_gpt_hw))
		return dev_err_probe(dev, PTR_ERR(mt8377_gpt_hw) ?: -ENODEV,
				     "APXGPT clock unavailable\n");

	map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(map))
		return PTR_ERR(map);

	data = devm_kzalloc(dev, struct_size(data, hws, CLK_MT8377_PERI_NR_CLK), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = CLK_MT8377_PERI_NR_CLK;
	for (i = 0; i < data->num; i++)
		data->hws[i] = ERR_PTR(-ENOENT);
	data->hws[CLK_MT8377_APXGPT] = mt8377_gpt_hw;

	reference = devm_clk_hw_register_fixed_factor_index(dev, "mt8377_pwm_ref", 0, 0, 1, 4);
	if (IS_ERR(reference))
		return PTR_ERR(reference);
	data->hws[CLK_MT8377_PWM_REF] = reference;

	/* The turnaround timer continues while the peripheral gate is closed. */
	reference = devm_clk_hw_register_fixed_factor_index(dev, "mt8377_irda_min", 3,
							     CLK_GET_RATE_NOCACHE, 1, 8);
	if (IS_ERR(reference))
		return PTR_ERR(reference);
	data->hws[CLK_MT8377_IRDA_MIN] = reference;

	for (i = 0; i < ARRAY_SIZE(muxes); i++) {
		mux = devm_kzalloc(dev, sizeof(*mux), GFP_KERNEL);
		if (!mux)
			return -ENOMEM;
		mux->map = map;
		mux->shift = muxes[i].shift;
		mux->gate = muxes[i].gate;
		mux->gate_reg = MT8377_PERI_PDN_AP;
		mux->reg = muxes[i].reg;
		mux->mask = muxes[i].mask;
		init.name = muxes[i].name;
		if (muxes[i].id == CLK_MT8377_NFI_SEL) {
			init.parent_data = nfi_parents;
			init.num_parents = ARRAY_SIZE(nfi_parents);
		} else {
			mux->msdc_aux = inputs[2].clk;
			init.parent_data = msdc_parents;
			/* Limit the optional audio PLL path to MSDC2. */
			init.num_parents = muxes[i].id == CLK_MT8377_MSDC2_SEL &&
					   num_inputs == 6 ? 3 : 2;
		}
		mux->hw.init = &init;
		ret = devm_clk_hw_register(dev, &mux->hw);
		if (ret)
			return ret;
		data->hws[muxes[i].id] = &mux->hw;
	}

	usb = devm_kzalloc(dev, sizeof(*usb), GFP_KERNEL);
	if (!usb)
		return -ENOMEM;
	usb->map = map;
	usb->hw.init = &(const struct clk_init_data) {
		.name = "mt8377_usb_sel",
		.ops = &mt8377_usb_ops,
		.parent_data = &(const struct clk_parent_data) { .index = 3 },
		.num_parents = 1,
		.flags = CLK_GET_RATE_NOCACHE,
	};
	ret = devm_clk_hw_register(dev, &usb->hw);
	if (ret)
		return ret;

	ret = mtk_clk_register_gates(dev, dev->of_node, mt8377_peri_gates,
				     ARRAY_SIZE(mt8377_peri_gates), data);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt8377_unregister_peri, data);
	if (ret)
		return ret;

	if (of_property_present(dev->of_node, "#reset-cells")) {
		ret = mtk_register_reset_controller_with_dev(dev, &mt8377_peri_rst);
		if (ret)
			return ret;
	}

	dev_set_drvdata(dev, map);
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static int mt8377_infra_probe(struct platform_device *pdev)
{
	/* MIPI TX is in MM1 and registers after INFRACFG. */
	const struct clk_parent_data dpi_parents[] = {
		{ .name = "mt8377_mipi_tx", .index = -1 },
		{ .name = "mt8377_tvdds", .index = -1 },
	};
	const struct clk_init_data dpi_init = {
		.name = "mt8377_dpi_sel",
		.ops = &mt8377_mux_ops,
		.parent_data = dpi_parents,
		.num_parents = ARRAY_SIZE(dpi_parents),
		.flags = CLK_GET_RATE_NOCACHE | CLK_SET_PARENT_GATE,
	};
	const struct clk_parent_data axi_parents[] = {
		{ .index = 0 }, { .index = 1 }, { .index = 2 }, { .index = 3 },
	};
	const struct clk_parent_data cpu_parents[] = {
		{ .index = 0 }, { .index = 1 }, { .index = 4 }, { .index = 3 },
		{ .index = 2 },
	};
	const struct clk_init_data axi_init = {
		.name = "mt8377_axi",
		.ops = &mt8377_axi_ops,
		.parent_data = axi_parents,
		.num_parents = ARRAY_SIZE(axi_parents),
		.flags = CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE,
	};
	struct clk_init_data cpu_init = {
		.name = "mt8377_cpu",
		.ops = &mt8377_cpu_ops,
		.parent_data = cpu_parents,
		.num_parents = ARRAY_SIZE(cpu_parents),
		.flags = CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE,
	};
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct mt8377_root_clk *axi, *cpu, *dpi;
	struct clk_hw **hws;
	int ret;

	if (IS_ERR_OR_NULL(mt8377_fix_hw))
		return dev_err_probe(dev, PTR_ERR(mt8377_fix_hw) ?: -ENODEV,
				     "Cortex-A9 peripheral clock unavailable\n");

	data = devm_kzalloc(dev, struct_size(data, hws, CLK_MT8377_INFRA_NR_CLK), GFP_KERNEL);
	axi = devm_kzalloc(dev, sizeof(*axi), GFP_KERNEL);
	cpu = devm_kzalloc(dev, sizeof(*cpu), GFP_KERNEL);
	dpi = devm_kzalloc(dev, sizeof(*dpi), GFP_KERNEL);
	if (!data || !axi || !cpu || !dpi)
		return -ENOMEM;
	data->num = CLK_MT8377_INFRA_NR_CLK;
	hws = data->hws;

	axi->map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(axi->map))
		return PTR_ERR(axi->map);
	axi->hw.init = &axi_init;
	ret = devm_clk_hw_register(dev, &axi->hw);
	if (ret)
		return ret;
	hws[CLK_MT8377_AXI] = &axi->hw;
	hws[CLK_MT8377_AXI_HALF] =
		devm_clk_hw_register_fixed_factor_parent_hw(dev, "mt8377_axi_half",
							     &axi->hw, 0, 1, 2);
	if (IS_ERR(hws[CLK_MT8377_AXI_HALF]))
		return PTR_ERR(hws[CLK_MT8377_AXI_HALF]);
	hws[CLK_MT8377_AXI_QUARTER] =
		devm_clk_hw_register_fixed_factor_parent_hw(dev, "mt8377_axi_quarter",
							     &axi->hw, 0, 1, 4);
	if (IS_ERR(hws[CLK_MT8377_AXI_QUARTER]))
		return PTR_ERR(hws[CLK_MT8377_AXI_QUARTER]);

	hws[CLK_MT8377_F26M] = &mt8377_f26m.hw;
	hws[CLK_MT8377_TOP_FIX] = mt8377_fix_hw;
	/* The original ID for bit 14 must never control a second gate. */
	hws[CLK_MT8377_TOP_LCD] = mt8377_fix_hw;

	if (of_property_match_string(dev->of_node, "clock-names", "armpll") >= 0) {
		u32 divider;

		/* Only allow scaling down from an undivided ARMPLL handoff. */
		cpu->map = axi->map;
		if (!mt8377_cpu_divider(cpu->map, &divider) && !divider)
			cpu_init.ops = &mt8377_cpu_div_ops;
		cpu->hw.init = &cpu_init;
		ret = devm_clk_hw_register(dev, &cpu->hw);
		if (ret)
			return ret;
		hws[CLK_MT8377_CPU] = &cpu->hw;
	} else {
		hws[CLK_MT8377_CPU] = ERR_PTR(-ENOENT);
	}

	dpi->map = axi->map;
	dpi->gate_reg = 0x20;
	dpi->gate = 9;
	dpi->reg = 0x00;
	dpi->shift = 8;
	dpi->mask = 1;
	dpi->hw.init = &dpi_init;
	ret = devm_clk_hw_register(dev, &dpi->hw);
	if (ret)
		return ret;
	hws[CLK_MT8377_DPI_SEL] = &dpi->hw;

	ret = mtk_clk_register_gates(dev, dev->of_node, mt8377_infra_gates,
				     ARRAY_SIZE(mt8377_infra_gates), data);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt8377_unregister_infra, data);
	if (ret)
		return ret;
	if (of_property_present(dev->of_node, "#reset-cells")) {
		ret = mtk_register_reset_controller_with_dev(dev, &mt8377_infra_rst);
		if (ret)
			return ret;
	}

	dev_set_drvdata(dev, axi->map);
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static int mt8377_clk_dcm_resume(struct device *dev)
{
	struct regmap *map = dev_get_drvdata(dev);
	int ret;

	/* APMIXEDSYS has no idle controller. */
	if (!map)
		return 0;
	if (device_get_match_data(dev) == mt8377_peri_probe)
		return mt8377_enable_dcm(map, MT8377_PERI_DCMCTL);

	ret = mt8377_enable_dcm(map, MT8377_CA9_DCMCTL);
	if (ret)
		return ret;

	return mt8377_enable_dcm(map, MT8377_INFRA_DCMCTL);
}

#if IS_ENABLED(CONFIG_COMMON_CLK_MT8377_KUNIT_TEST)
static int mt8377_irda_suspend_late(struct device *dev);
#endif

static const struct dev_pm_ops mt8377_clk_pm_ops = {
#if IS_ENABLED(CONFIG_COMMON_CLK_MT8377_KUNIT_TEST)
	.suspend_late = mt8377_irda_suspend_late,
#endif
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, mt8377_clk_dcm_resume)
};

static int mt8377_clk_probe(struct platform_device *pdev)
{
	int (*probe)(struct platform_device *pdev) = device_get_match_data(&pdev->dev);
	int ret;

	ret = probe(pdev);
	if (ret)
		return ret;

	return mt8377_clk_dcm_resume(&pdev->dev);
}

static const struct of_device_id mt8377_clk_match[] = {
	{ .compatible = "mediatek,mt8377-apmixedsys", .data = mt8377_apmixed_probe },
	{ .compatible = "mediatek,mt6577-apmixedsys", .data = mt8377_apmixed_probe },
	{ .compatible = "mediatek,mt8377-infracfg", .data = mt8377_infra_probe },
	{ .compatible = "mediatek,mt6577-infracfg", .data = mt8377_infra_probe },
	{ .compatible = "mediatek,mt8377-pericfg", .data = mt8377_peri_probe },
	{ .compatible = "mediatek,mt6577-pericfg", .data = mt8377_peri_probe },
	{ }
};

static struct platform_driver mt8377_clk_driver = {
	.probe = mt8377_clk_probe,
	.driver = {
		.name = "mt8377-clock",
		.pm = pm_sleep_ptr(&mt8377_clk_pm_ops),
		.of_match_table = mt8377_clk_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8377_clk_driver);

#if IS_ENABLED(CONFIG_COMMON_CLK_MT8377_KUNIT_TEST)
#include "clk-mt8377-test.c"
#endif
