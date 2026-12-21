/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
#ifndef _DT_BINDINGS_MEMORY_MT8377_LARB_PORT_H_
#define _DT_BINDINGS_MEMORY_MT8377_LARB_PORT_H_

/*
 * Each LARB has its own M4U phandle. The argument selects a local
 * MMUEN0 bit. SMI performance monitor selectors are a separate space.
 */
#define M4U_PORT_L0_DEFECT		0
#define M4U_PORT_L0_JPEG_ENC		1
#define M4U_PORT_L0_VDO_ROT0_OUT0	2
#define M4U_PORT_L0_RGB_ROT0_OUT0	3
#define M4U_PORT_L0_TV_ROT_OUT0		4
#define M4U_PORT_L0_CAM			5
#define M4U_PORT_L0_FD0			6
#define M4U_PORT_L0_FD2			7
#define M4U_PORT_L0_JPEG_DEC		8
#define M4U_PORT_L0_R_DMA0_OUT0		9
#define M4U_PORT_L0_R_DMA0_OUT1		10
#define M4U_PORT_L0_R_DMA0_OUT2		11
#define M4U_PORT_L0_FD1			12
#define M4U_PORT_L0_PCA			13

#define M4U_PORT_L1_OVL_MASK		0
#define M4U_PORT_L1_OVL_DCP		1
#define M4U_PORT_L1_DPI			2
#define M4U_PORT_L1_RGB_ROT1_OUT0	3
#define M4U_PORT_L1_VDO_ROT1_OUT0	4
#define M4U_PORT_L1_RGB_ROT2_OUT0	5
#define M4U_PORT_L1_TVC			6
#define M4U_PORT_L1_LCD_R		7
#define M4U_PORT_L1_LCD_W		8
#define M4U_PORT_L1_R_DMA1_OUT0		9
#define M4U_PORT_L1_R_DMA1_OUT1		10
#define M4U_PORT_L1_R_DMA1_OUT2		11
#define M4U_PORT_L1_SPI			12

#define M4U_PORT_L2_VENC_MC		0
#define M4U_PORT_L2_VENC_BSDMA		1
#define M4U_PORT_L2_VENC_MVQP		2
#define M4U_PORT_L2_VDEC_DMA		3
#define M4U_PORT_L2_VDEC_REC		4
#define M4U_PORT_L2_VDEC_POST0		5

#define M4U_PORT_L3_G2D_W		0
#define M4U_PORT_L3_G2D_R		1
#define M4U_PORT_L3_AUDIO		2

#endif /* _DT_BINDINGS_MEMORY_MT8377_LARB_PORT_H_ */
