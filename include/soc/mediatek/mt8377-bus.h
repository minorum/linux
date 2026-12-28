/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT8377_BUS_H
#define __SOC_MEDIATEK_MT8377_BUS_H

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/types.h>

#define EMI_ARB(n)			(0x100 + 8 * (n))
#define EMI_ARB_BW_DISABLE		BIT(15)
#define EMI_MST_CPU			BIT(0)
#define EMI_MST_PERI			BIT(2)
#define EMI_MST_MODEM			GENMASK(5, 3)
#define EMI_MST_MM			BIT(6)
#define EMI_MST_ALL			(EMI_MST_CPU | EMI_MST_PERI | EMI_MST_MODEM | EMI_MST_MM)
#define EMI_BYTES_PER_CYCLE		(2 * sizeof(u32))
#define EMI_NR_MASTERS			7

struct clk;
struct device;
struct mt8377_pmu;

/* Both grant banks have software-owned words shared with the firmware. */
static inline int mt8377_write_filter(void __iomem *reg, u32 old, u32 value)
{
	if (readl(reg) != old)
		return -EBUSY;
	if (value == old)
		return 0;

	writel(value, reg);
	if (readl(reg) == value)
		return 0;

	writel(old, reg);
	return readl(reg) == old ? -EIO : -EUCLEAN;
}

/*
 * The caller has checked the whole bank and selected only missing votes.
 * Recheck each word before writing it. On failure unwind just this replay,
 * preserving retained grants and other owners' settings.
 */
static inline int mt8377_restore_filters(void __iomem *base, unsigned int stride,
					 unsigned long missing, const u32 *old,
					 const u32 *votes)
{
	unsigned long done = 0;
	unsigned int i;
	int ret;

	while (missing) {
		i = __ffs(missing);
		ret = mt8377_write_filter(base + stride * i, old[i], votes[i]);
		if (ret)
			goto undo;
		missing &= ~BIT(i);
		done |= BIT(i);
	}
	return 0;

undo:
	while (done) {
		i = __fls(done);
		if (mt8377_write_filter(base + stride * i, votes[i], old[i]))
			ret = -EUCLEAN;
		done &= ~BIT(i);
	}
	return ret;
}

void __iomem *mt8377_dramc_pmu_base(struct device *dev, struct clk **clk);

#ifdef CONFIG_MTK_MT8377_BUS_PMU
struct mt8377_pmu *mt8377_emi_pmu_register(struct device *dev, void __iomem *base,
					   void __iomem *dram, struct clk *clk);
struct mt8377_pmu *mt8377_larb_pmu_register(struct device *dev, void __iomem *base, u32 id);
struct mt8377_pmu *mt8377_m4u_pmu_register(struct device *dev, void __iomem *base, u32 id);
struct mt8377_pmu *mt8377_common_pmu_register(struct device *dev, void __iomem *base);
void mt8377_pmu_unregister(struct mt8377_pmu *mon);
void mt8377_pmu_suspend(struct mt8377_pmu *mon);
int mt8377_pmu_resume(struct mt8377_pmu *mon);
void mt8377_emi_pmu_sleep(struct mt8377_pmu *mon, bool entering);
#else
static inline struct mt8377_pmu *mt8377_emi_pmu_register(struct device *dev, void __iomem *base,
					   void __iomem *dram, struct clk *clk)
{
	return NULL;
}
static inline struct mt8377_pmu *mt8377_m4u_pmu_register(struct device *dev,
							 void __iomem *base, u32 id)
{
	return NULL;
}
static inline struct mt8377_pmu *mt8377_larb_pmu_register(struct device *dev,
							  void __iomem *base, u32 id)
{
	return NULL;
}
static inline struct mt8377_pmu *mt8377_common_pmu_register(struct device *dev, void __iomem *base)
{
	return NULL;
}
static inline void mt8377_pmu_unregister(struct mt8377_pmu *mon) {}
static inline void mt8377_pmu_suspend(struct mt8377_pmu *mon) {}
static inline int mt8377_pmu_resume(struct mt8377_pmu *mon) { return 0; }
static inline void mt8377_emi_pmu_sleep(struct mt8377_pmu *mon, bool entering) {}
#endif
#endif
