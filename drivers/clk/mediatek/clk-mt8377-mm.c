// SPDX-License-Identifier: GPL-2.0-only
#include <dt-bindings/clock/mediatek,mt8377-mmsys.h>
#include <dt-bindings/reset/mediatek,mt8377-resets.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"
#include "reset.h"

static const struct mtk_gate_regs mt8377_mm0_regs = {
	.sta_ofs = 0x00,
	.set_ofs = 0x10,
	.clr_ofs = 0x20,
};

static const struct mtk_gate_regs mt8377_mm1_regs = {
	.sta_ofs = 0x04,
	.set_ofs = 0x14,
	.clr_ofs = 0x24,
};

static const struct mtk_gate_regs mt8377_mm2_regs = {
	.sta_ofs = 0x08,
	.set_ofs = 0x18,
	.clr_ofs = 0x28,
};

static const struct mtk_fixed_factor mt8377_mm_factors[] = {
	FACTOR_FLAGS(CLK_MT8377_MM_HALF, "mt8377_mm_half", "mt8377_top_mm", 1, 2, 0),
};

/*
 * The memory side of each async bridge is in the AXI clock domain.
 * Its gates share bank 0 with the full-rate multimedia logic. Banks
 * 1 and 2 use the half-rate multimedia bus.
 */
#define GATE_MM_EMI(_id, _name, _shift) \
	GATE_MTK(CLK_MT8377_MM_ ## _id, "mt8377_mm_" _name, "mt8377_axi", \
		 &mt8377_mm0_regs, _shift, &mtk_clk_gate_ops_setclr)
#define GATE_MM(_bank, _id, _name, _shift) \
	GATE_MTK(CLK_MT8377_MM_ ## _id, "mt8377_mm_" _name, \
		 (_bank) ? "mt8377_mm_half" : "mt8377_top_mm", \
		 &mt8377_mm ## _bank ## _regs, _shift, &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt8377_mm_gates[] = {
	GATE_MM(0, VBUF, "vbuf", 0),
	GATE_MM(0, VDEC, "vdec", 1),
	GATE_MM(0, VENC, "venc", 2),
	GATE_MM(0, LARB2_ACP, "larb2_acp", 3),
	GATE_MM(0, LARB2_BUS, "larb2_bus", 4),
	GATE_MM_EMI(LARB2_EMI, "larb2_emi", 5),
	GATE_MM_EMI(LARB2_ACP_EMI, "larb2_acp_emi", 6),
	GATE_MM_EMI(LARB1_EMI, "larb1_emi", 7),
	GATE_MM_EMI(LARB0_EMI, "larb0_emi", 8),
	GATE_MM(1, VRZ1, "vrz1", 0),
	GATE_MM(1, CSI2, "csi2", 1),
	GATE_MM(1, FD, "fd", 2),
	GATE_MM(1, RESZ_LB, "resz_lb", 3),
	GATE_MM(1, TV_ROT, "tv_rot", 4),
	GATE_MM(1, LCD, "lcd", 5),
	GATE_MM(1, RGB_ROT2, "rgb_rot2", 6),
	GATE_MM(1, PRZ1, "prz1", 7),
	GATE_MM(1, RDMA1, "rdma1", 8),
	GATE_MM(1, VDO_ROT1, "vdo_rot1", 9),
	GATE_MM(1, RGB_ROT1, "rgb_rot1", 10),
	GATE_MM(1, VRZ, "vrz", 11),
	GATE_MM(1, RGB_ROT0, "rgb_rot0", 12),
	GATE_MM(1, PRZ0_MOUT, "prz0_mout", 13),
	GATE_MM(1, PRZ0, "prz0", 14),
	GATE_MM(1, VDO_ROT0, "vdo_rot0", 15),
	GATE_MM(1, MOUT, "mout", 16),
	GATE_MM(1, OVL_DMA_MIMO, "ovl_dma_mimo", 17),
	GATE_MM(1, OVL_DMA_BPS, "ovl_dma_bps", 18),
	GATE_MM(1, OVL_DMA, "ovl_dma", 19),
	GATE_MM(1, IPP_MOUT, "ipp_mout", 20),
	GATE_MM(1, IPP, "ipp", 21),
	GATE_MM(1, EIS, "eis", 22),
	GATE_MM(1, CRZ, "crz", 23),
	GATE_MM(1, JPEG_DMA, "jpeg_dma", 24),
	GATE_MM(1, BRZ_MOUT, "brz_mout", 25),
	GATE_MM(1, BRZ, "brz", 26),
	GATE_MM(1, JPEG_DEC, "jpeg_dec", 27),
	GATE_MM(1, JPEG_ENC, "jpeg_enc", 28),
	GATE_MM(1, RDMA0_MOUT, "rdma0_mout", 29),
	GATE_MM(1, RDMA0, "rdma0", 30),
	GATE_MM(1, CAM, "cam", 31),
	GATE_MM(2, SCAM, "scam", 0),
	GATE_MM(2, SPI, "spi", 1),
	GATE_MM(2, TVC, "tvc", 2),
	GATE_MM(2, TVE, "tve", 3),
	GATE_MM(2, DPI, "dpi", 4),
	GATE_MM(2, DSI, "dsi", 5),
	GATE_MM(2, LARB2, "larb2", 6),
	GATE_MM(2, LARB1, "larb1", 7),
	GATE_MM(2, LARB0, "larb0", 8),
};

/* Each routing block uses bit 0 of its own CLR register, active high. */
static u16 mt8377_mm_rst_banks[] = {
	0x134, 0x144, 0x154, 0x164, 0x174, 0x224,
};

static u16 mt8377_mm_rst_map[] = {
	[MT8377_MM_RST_RDMA0_MOUT] = 0 * RST_NR_PER_BANK,
	[MT8377_MM_RST_IPP_MOUT] = 1 * RST_NR_PER_BANK,
	[MT8377_MM_RST_MOUT] = 2 * RST_NR_PER_BANK,
	[MT8377_MM_RST_PRZ0_MOUT] = 3 * RST_NR_PER_BANK,
	[MT8377_MM_RST_OVL_DMA_MIMO] = 4 * RST_NR_PER_BANK,
	[MT8377_MM_RST_BRZ_MOUT] = 5 * RST_NR_PER_BANK,
};

static const struct mtk_clk_rst_desc mt8377_mm_rst = {
	.version = MTK_RST_SIMPLE,
	.rst_bank_ofs = mt8377_mm_rst_banks,
	.rst_status_ofs = mt8377_mm_rst_banks,
	.rst_bank_nr = ARRAY_SIZE(mt8377_mm_rst_banks),
	.rst_idx_map = mt8377_mm_rst_map,
	.rst_idx_map_nr = ARRAY_SIZE(mt8377_mm_rst_map),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc mt8377_mm_desc = {
	.rst_desc = &mt8377_mm_rst,
	.factor_clks = mt8377_mm_factors,
	.num_factor_clks = ARRAY_SIZE(mt8377_mm_factors),
	.clks = mt8377_mm_gates,
	.num_clks = ARRAY_SIZE(mt8377_mm_gates),
	.need_runtime_pm = true,
};

static const struct of_device_id mt8377_mm_match[] = {
	{ .compatible = "mediatek,mt8377-mmsys", .data = &mt8377_mm_desc },
	{ .compatible = "mediatek,mt6577-mmsys", .data = &mt8377_mm_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_mm_match);

static struct platform_driver mt8377_mm_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "mt8377-mmsys-clock",
		.of_match_table = mt8377_mm_match,
	},
};
module_platform_driver(mt8377_mm_driver);

MODULE_DESCRIPTION("MediaTek MT8377 multimedia clock gates");
MODULE_LICENSE("GPL");
