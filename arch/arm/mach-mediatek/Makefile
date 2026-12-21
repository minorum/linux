# SPDX-License-Identifier: GPL-2.0-only
ifeq ($(CONFIG_SMP),y)
obj-y			+= platsmp.o
obj-$(CONFIG_MACH_MT6577) += platsmp-mt6577.o
ifeq ($(CONFIG_MACH_MT6577),y)
obj-$(CONFIG_MTK_MT8377_CLUSTER_PM) += resume-mt6577.o
endif
endif
obj-y			+= mediatek.o
