/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CLK_MT8377_DCM_H
#define __CLK_MT8377_DCM_H

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/regmap.h>

#define MT8377_CA9_DCMCTL	0x10
#define MT8377_INFRA_DCMCTL	0x50
#define MT8377_PERI_DCMCTL	0x20
#define MT8377_MM2_DCMCTL	0x320

#define MT8377_DCM_EN		BIT(0)
#define MT8377_DCM_AXI_GATE	BIT(8)
#define MT8377_DCM_AHB_SLEEP	GENMASK(10, 9)
#define MT8377_DCM_WFI_WFE	GENMASK(2, 1)
#define MT8377_DCM_CA9_DIV	GENMASK(26, 24)
#define MT8377_DCM_BUS_DIV	(GENMASK(20, 16) | GENMASK(11, 8) | GENMASK(2, 0))

/*
 * The idle controls do not select a new operating point. Keep the existing
 * dividers, debounce and any active policy. Enable an idle controller only
 * with the qualified CA9 divider or full/half/quarter bus selections. In
 * particular, the infrastructure AXI clock stop is independent of DCM.
 */
static inline int mt8377_enable_dcm(struct regmap *map, unsigned int ctl)
{
	unsigned int div = MT8377_DCM_BUS_DIV;
	unsigned int enable, mask, val;
	int ret;

	switch (ctl) {
	case MT8377_CA9_DCMCTL:
		div = MT8377_DCM_CA9_DIV;
		enable = MT8377_DCM_WFI_WFE;
		break;
	case MT8377_INFRA_DCMCTL:
		enable = MT8377_DCM_EN;
		break;
	case MT8377_PERI_DCMCTL:
		enable = MT8377_DCM_EN | MT8377_DCM_AXI_GATE | MT8377_DCM_AHB_SLEEP;
		break;
	case MT8377_MM2_DCMCTL:
		enable = MT8377_DCM_EN | MT8377_DCM_AXI_GATE;
		break;
	default:
		return -EINVAL;
	}

	mask = enable;
	if (ctl == MT8377_INFRA_DCMCTL)
		mask |= MT8377_DCM_AXI_GATE;

	ret = regmap_read(map, ctl, &val);
	if (ret || (val & mask))
		return ret;
	if (ctl != MT8377_CA9_DCMCTL) {
		unsigned int dbc = ctl == MT8377_INFRA_DCMCTL ? BIT(8) : BIT(7);

		ret = regmap_read(map, ctl + 4, &val);
		if (ret || (val & dbc))
			return ret;
	}

	ret = regmap_read(map, ctl + 8, &val);
	if (ret || (val & div) != div)
		return ret;

	ret = regmap_set_bits(map, ctl, enable);
	if (!ret)
		ret = regmap_read(map, ctl, &val);
	if (!ret && (val & mask) == enable)
		return 0;

	if (regmap_clear_bits(map, ctl, enable) ||
	    regmap_read(map, ctl, &val) || (val & enable))
		return -EUCLEAN;
	return ret ?: -EIO;
}
#endif
