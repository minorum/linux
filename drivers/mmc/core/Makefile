# SPDX-License-Identifier: GPL-2.0
#
# Makefile for the kernel mmc core.
#

obj-$(CONFIG_MMC)		+= mmc_core.o
mmc_core-y			:= core.o bus.o host.o \
				   mmc.o mmc_ops.o sd.o sd_ops.o \
				   sdio.o sdio_ops.o sdio_bus.o \
				   sdio_cis.o sdio_io.o sdio_irq.o sd_uhs2.o\
				   slot-gpio.o regulator.o
mmc_core-$(CONFIG_OF)		+= pwrseq.o
obj-$(CONFIG_PWRSEQ_SIMPLE)	+= pwrseq_simple.o
obj-$(CONFIG_PWRSEQ_SD8787)	+= pwrseq_sd8787.o
obj-$(CONFIG_PWRSEQ_EMMC)	+= pwrseq_emmc.o
obj-$(CONFIG_PWRSEQ_MT6628)	+= pwrseq_mt6628.o
mmc_core-$(CONFIG_DEBUG_FS)	+= debugfs.o
obj-$(CONFIG_MMC_BLOCK)		+= mmc_block.o
mmc_block-objs			:= block.o queue.o
obj-$(CONFIG_MMC_TEST)		+= mmc_test.o
# Only the private queue and test driver can bind in this configuration.
obj-$(CONFIG_MMC_PM_KUNIT_TEST)	+= mmc_pm.o
obj-$(CONFIG_MMC_MT8377_SD_KUNIT_TEST) += mt8377-sd-test.o
mmc_pm-objs			:= block.o queue.o mmc_pm_volume.o
mmc_core-$(CONFIG_MMC_CRYPTO)	+= crypto.o
