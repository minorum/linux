/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015-2016 MediaTek Inc.
 * Author: Yong Wu <yong.wu@mediatek.com>
 */
#ifndef MTK_IOMMU_SMI_H
#define MTK_IOMMU_SMI_H

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/of.h>

#if IS_REACHABLE(CONFIG_MTK_SMI)
#define MT8377_SMI_AXI_BYTES		8

struct device *mtk_smi_larb_get(struct device *dev);
int mt8377_smi_invalidate(struct device *dev, u32 start, u32 end);
int mt8377_smi_set_mmu(struct device *dev, u32 old, u32 ports);
int mt8377_smi_set_bw(struct device *dev, unsigned int id, u32 bw, unsigned long rate);

static inline int mtk_smi_larb_link(struct device *dev)
{
	return PTR_ERR_OR_ZERO(mtk_smi_larb_get(dev));
}
#else
static inline int mtk_smi_larb_link(struct device *dev)
{
	return of_property_present(dev->of_node, "mediatek,larb") ? -ENODEV : 0;
}
#endif

#if IS_ENABLED(CONFIG_MTK_SMI)

enum iommu_atf_cmd {
	IOMMU_ATF_CMD_CONFIG_SMI_LARB,		/* For mm master to en/disable iommu */
	IOMMU_ATF_CMD_CONFIG_INFRA_IOMMU,	/* For infra master to enable iommu */
	IOMMU_ATF_CMD_MAX,
};

#define MTK_SMI_MMU_EN(port)	BIT(port)

struct mtk_smi_larb_iommu {
	struct device *dev;
	unsigned int   mmu;
	unsigned char  bank[32];
};

#endif

#endif
