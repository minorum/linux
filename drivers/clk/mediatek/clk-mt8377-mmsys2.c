// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/clk/mt8377.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/wordpart.h>

#define MMSYS2_CG_STA		0x300
#define MMSYS2_CG_SET		0x304
#define MMSYS2_CG_CLR		0x308
#define MMSYS2_AXI		0x400
#define MMSYS2_AXI_MFG		BIT(2)
#define MMSYS2_MFG_CORE_CLK	0x504
#define MMSYS2_MFG_CORE_CLK_MASK	GENMASK(2, 1)
#define MMSYS2_MFG_CORE_CLK_G3D	0x6
#define MMSYS2_MFG_STATUS	0x518
#define MMSYS2_MFG_IDLE		BIT(0)
#define MMSYS2_CG_MFG		BIT(4)
#define MMSYS2_CG_G3D		BIT(14)
#define MMSYS2_CG_MFG_HALF	BIT(19)
#define MMSYS2_CG_GPU		(MMSYS2_CG_G3D | MMSYS2_CG_MFG | MMSYS2_CG_MFG_HALF)
#define MMSYS2_CG_GDC		BIT(2)
#define MMSYS2_CG_GDC_HALF	BIT(16)
#define MMSYS2_CG_GDC_SHARE	(MMSYS2_CG_GDC | MMSYS2_CG_GDC_HALF)
#define MMSYS2_CG_LARB3		(BIT(0) | BIT(17))

/* Stock Modecom version page and GDC APB registers for the RAM diagnostic. */
#define MT8377_CHIP_VERSION_BASE	0xf8000000
#define MT8377_LARB3_BASE	0xc20c1000
#define MT8377_LARB3_CREDIT	0x70
#define MT8377_LARB3_CREDIT2	0x74
#define MT8377_LARB3_CREDIT_RESET	0x20202020
#define MT8377_LARB3_3D_CREDITS	GENMASK(23, 8)
#define MT8377_LARB3_3D_CREDIT_TEST	0x00010100
#define MT8377_GDC_APB_BASE	0xc20c4000
#define MT8377_GDC_ID		0x1008
#define MT8377_GDC_OP		0x04
#define MT8377_GDC_OP_CLEAR	BIT(0)
#define MT8377_GDC_WAY_EN	0x08
#define MT8377_GDC_SOFT_RESET	0x0c
#define MT8377_GDC_WRAPPER_MODE	0x50
#define MT8377_GDC_SELF_FREE	0x5c
#define MT8377_GDC_WRAPPER_FW_ACCESS	BIT(0)
#define MT8377_CHIP_SUBCODE	0x8b00

static bool gdc_clock_test;
static bool gdc_wrapper_test;
static bool larb3_3d_credit_test;
static bool gdc_clear_test;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_EXEC_TEST) || \
	IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_FIRST_PIXELS_RUN)
module_param(gdc_clock_test, bool, 0600);
MODULE_PARM_DESC(gdc_clock_test, "Enable GDC share clocks during the GPU clock test");
module_param(gdc_wrapper_test, bool, 0400);
MODULE_PARM_DESC(gdc_wrapper_test, "Test the stock GDC wrapper mode on Modecom");
module_param(larb3_3d_credit_test, bool, 0400);
MODULE_PARM_DESC(larb3_3d_credit_test, "Test stock 3D port bandwidth credits on Modecom");
module_param(gdc_clear_test, bool, 0400);
MODULE_PARM_DESC(gdc_clear_test, "Pulse the stock GDC clear control before GPU work");
#endif

struct mt8377_mmsys2 {
	struct clk_hw hw;
	struct regmap *map;
	struct device *dev;
	unsigned int saved_core_clk;
	unsigned int gdc_restore;
	bool gpu_clock_off_verified;
	void __iomem *gdc_wrapper_test_regs;
	void __iomem *larb3_test_regs;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
	struct mutex idle_lock;
	bool idle_readable;
#endif
};

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
static int mt8377_mmsys2_read_mfg_idle(struct mt8377_mmsys2 *mm,
				    unsigned int *status)
{
	unsigned int axi, gates;
	int ret;

	ret = regmap_read(mm->map, MMSYS2_CG_STA, &gates);
	if (ret)
		return ret;
	ret = regmap_read(mm->map, MMSYS2_AXI, &axi);
	if (ret)
		return ret;
	if ((gates & MMSYS2_CG_GPU) || !(axi & MMSYS2_AXI_MFG))
		return -EAGAIN;
	return regmap_read(mm->map, MMSYS2_MFG_STATUS, status);
}

static int mt8377_mmsys2_sample_mfg_idle(struct mt8377_mmsys2 *mm,
				      unsigned int *status)
{
	int ret = -EAGAIN;

	mutex_lock(&mm->idle_lock);
	if (mm->idle_readable)
		ret = mt8377_mmsys2_read_mfg_idle(mm, status);
	mutex_unlock(&mm->idle_lock);
	return ret;
}

static int mt8377_mmsys2_mfg_idle_show(struct seq_file *s, void *unused)
{
	unsigned int status;
	int ret;

	ret = mt8377_mmsys2_sample_mfg_idle(s->private, &status);
	if (!ret)
		seq_printf(s, "status 0x%08x idle %u\n", status,
			   !!(status & MMSYS2_MFG_IDLE));
	return ret;
}
DEFINE_SHOW_ATTRIBUTE(mt8377_mmsys2_mfg_idle);

static void mt8377_mmsys2_debug_init(struct clk_hw *hw, struct dentry *dentry)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);

	debugfs_create_file("mt8377_mfg_idle", 0400, dentry, mm,
			    &mt8377_mmsys2_mfg_idle_fops);
}

static void mt8377_mmsys2_mfg_idle_prepared(struct mt8377_mmsys2 *mm)
{
	unsigned int status;
	int ret;

	mutex_lock(&mm->idle_lock);
	ret = mt8377_mmsys2_read_mfg_idle(mm, &status);
	mm->idle_readable = true;
	mutex_unlock(&mm->idle_lock);
	if (ret)
		dev_info(mm->dev, "SGX531 MFG idle before GPU probe unavailable: %d\n", ret);
	else
		dev_info(mm->dev, "SGX531 MFG idle before GPU probe: status 0x%08x idle %u\n",
			 status, !!(status & MMSYS2_MFG_IDLE));
}
#endif

static void mt8377_mmsys2_larb_restore(struct mt8377_mmsys2 *mm)
{
	void __iomem *regs = mm->larb3_test_regs;
	u32 credit;

	if (!regs)
		return;
	credit = readl(regs + MT8377_LARB3_CREDIT);
	credit = (credit & ~MT8377_LARB3_3D_CREDITS) |
		 (MT8377_LARB3_CREDIT_RESET & MT8377_LARB3_3D_CREDITS);
	writel(credit, regs + MT8377_LARB3_CREDIT);
	if (readl(regs + MT8377_LARB3_CREDIT) != credit)
		dev_err(mm->dev, "failed to restore LARB3 3D credits\n");
	iounmap(regs);
	mm->larb3_test_regs = NULL;
}

static void mt8377_mmsys2_gdc_wrapper_restore(struct mt8377_mmsys2 *mm)
{
	void __iomem *regs = mm->gdc_wrapper_test_regs;
	u32 mode;

	if (!regs)
		return;
	/* The test only changes a wrapper initially in mode zero. */
	writel(0, regs + MT8377_GDC_WRAPPER_MODE);
	mode = readl(regs + MT8377_GDC_WRAPPER_MODE);
	if (mode)
		dev_err(mm->dev, "GPU diagnostic GDC wrapper restore read %#010x\n", mode);
	else
		dev_info(mm->dev, "GPU diagnostic GDC wrapper restored to zero\n");
	iounmap(regs);
	mm->gdc_wrapper_test_regs = NULL;
}

static int mt8377_mmsys2_larb_snapshot(struct mt8377_mmsys2 *mm, u32 gates)
{
	struct device *dev = mm->dev;
	void __iomem *regs;
	u32 gated = gates & MMSYS2_CG_LARB3;
	u32 credit, credit2, expected, actual;
	int ret = 0;

	if (gated) {
		dev_info(dev, "GPU diagnostic LARB3 clocks gated %#010x\n", gated);
		return larb3_3d_credit_test ? -EBUSY : 0;
	}
	regs = ioremap(MT8377_LARB3_BASE, MT8377_LARB3_CREDIT2 + sizeof(u32));
	if (!regs) {
		dev_warn(dev, "GPU diagnostic could not map LARB3\n");
		return larb3_3d_credit_test ? -ENOMEM : 0;
	}
	credit = readl(regs + MT8377_LARB3_CREDIT);
	credit2 = readl(regs + MT8377_LARB3_CREDIT2);
	dev_info(dev, "GPU diagnostic LARB3 credit %#010x credit2 %#010x\n",
		 credit, credit2);
	if (!larb3_3d_credit_test)
		goto unmap;
	if (credit != MT8377_LARB3_CREDIT_RESET || credit2 != 0x20) {
		ret = -EINVAL;
		goto unmap;
	}

	mm->larb3_test_regs = regs;
	expected = (credit & ~MT8377_LARB3_3D_CREDITS) | MT8377_LARB3_3D_CREDIT_TEST;
	writel(expected, regs + MT8377_LARB3_CREDIT);
	actual = readl(regs + MT8377_LARB3_CREDIT);
	dev_info(dev, "GPU diagnostic LARB3 3D credit test %#010x -> %#010x\n", credit, actual);
	if (actual == expected)
		return 0;
	mt8377_mmsys2_larb_restore(mm);
	return -EIO;

unmap:
	iounmap(regs);
	return ret;
}

static int mt8377_mmsys2_gdc_snapshot(struct mt8377_mmsys2 *mm, u32 gates)
{
	struct device *dev = mm->dev;
	void __iomem *regs;
	u32 code, subcode = 0, hw_version, sw_version;
	u32 id, ways, mode;
	int ret = 0;

	regs = ioremap(MT8377_CHIP_VERSION_BASE, 4 * sizeof(u32));
	if (regs) {
		code = readl(regs);
		subcode = readl(regs + 4);
		hw_version = readl(regs + 8);
		sw_version = readl(regs + 12);
		iounmap(regs);
		dev_info(dev, "GPU diagnostic chip code %#010x subcode %#010x hardware %#010x software %#010x\n",
			 code, subcode, hw_version, sw_version);
	} else {
		dev_warn(dev, "GPU diagnostic could not map the chip version page\n");
	}

	regs = ioremap(MT8377_GDC_APB_BASE, MT8377_GDC_SELF_FREE + sizeof(u32));
	if (!regs) {
		dev_warn(dev, "GPU diagnostic could not map GDC APB\n");
		return gdc_wrapper_test ? -ENOMEM : 0;
	}
	id = readl(regs);
	if (id != MT8377_GDC_ID) {
		dev_warn(dev, "GPU diagnostic unexpected GDC ID %#010x\n", id);
		if (gdc_wrapper_test)
			ret = -ENODEV;
		goto unmap;
	}
	ways = readl(regs + MT8377_GDC_WAY_EN);
	mode = readl(regs + MT8377_GDC_WRAPPER_MODE);
	dev_info(dev, "GPU diagnostic GDC ID %#010x ways %#010x wrapper mode %#010x\n",
		 id, ways, mode);
	dev_info(dev, "GPU diagnostic GDC operation %#010x reset %#010x self-free %#010x\n",
		 readl(regs + MT8377_GDC_OP), readl(regs + MT8377_GDC_SOFT_RESET),
		 readl(regs + MT8377_GDC_SELF_FREE));
	if (gdc_wrapper_test && (lower_16_bits(subcode) != MT8377_CHIP_SUBCODE || mode)) {
		ret = -EINVAL;
		goto unmap;
	}
	if (lower_16_bits(subcode) == MT8377_CHIP_SUBCODE) {
		ret = mt8377_mmsys2_larb_snapshot(mm, gates);
		if (ret)
			goto unmap;
	}
	if (!gdc_wrapper_test)
		goto unmap;

	mm->gdc_wrapper_test_regs = regs;
	writel(MT8377_GDC_WRAPPER_FW_ACCESS, regs + MT8377_GDC_WRAPPER_MODE);
	mode = readl(regs + MT8377_GDC_WRAPPER_MODE);
	dev_info(dev, "GPU diagnostic GDC wrapper test 0 -> %#010x\n", mode);
	if (mode != MT8377_GDC_WRAPPER_FW_ACCESS) {
		ret = -EIO;
		goto restore_wrapper;
	}
	if (gdc_clear_test) {
		u32 op, state;

		if (readl(regs) != MT8377_GDC_ID || ways != 0xff ||
		    readl(regs + MT8377_GDC_OP) ||
		    readl(regs + MT8377_GDC_SOFT_RESET) != 1) {
			ret = -EBUSY;
			goto restore_wrapper;
		}
		writel(MT8377_GDC_OP_CLEAR, regs + MT8377_GDC_OP);
		writel(0, regs + MT8377_GDC_OP);
		op = readl(regs + MT8377_GDC_OP);
		state = readl(regs);
		dev_info(dev, "GPU diagnostic GDC clear pulse issued, operation %#010x state %#010x\n",
			 op, state);
		if (op) {
			ret = -EIO;
			goto restore_wrapper;
		}
	}
	return 0;

restore_wrapper:
	mt8377_mmsys2_gdc_wrapper_restore(mm);
	return ret;

unmap:
	iounmap(regs);
	return ret;
}

static bool mt8377_mmsys2_gpu_clock_receipt(struct mt8377_mmsys2 *mm, bool on)
{
	unsigned int gates, axi;

	if (!IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE))
		return false;

	if (regmap_read(mm->map, MMSYS2_CG_STA, &gates) ||
	    regmap_read(mm->map, MMSYS2_AXI, &axi) ||
	    (gates & MMSYS2_CG_GPU) != (on ? 0 : MMSYS2_CG_GPU) ||
	    !!(axi & MMSYS2_AXI_MFG) != on) {
		dev_err(mm->dev, "SGX531 platform clock %s readback failed\n", on ? "on" : "off");
		return false;
	}
	dev_info(mm->dev, "SGX531 platform clock %s readback: gates %#x AXI %#x\n",
		 on ? "on" : "off", gates, axi);
	return true;
}

static int mt8377_mmsys2_gpu_prepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);
	bool enable_gdc = READ_ONCE(gdc_clock_test);
	unsigned int status, old;
	int ret;

	if ((gdc_wrapper_test && !enable_gdc) ||
	    ((larb3_3d_credit_test || gdc_clear_test) && !gdc_wrapper_test))
		return -EINVAL;

	ret = regmap_read(mm->map, MMSYS2_CG_STA, &old);
	if (ret)
		return ret;

	ret = regmap_read(mm->map, MMSYS2_MFG_CORE_CLK, &mm->saved_core_clk);
	if (ret)
		return ret;

	/* Select the G3D source with DCM before opening the GPU gates. */
	ret = regmap_update_bits(mm->map, MMSYS2_MFG_CORE_CLK,
				 MMSYS2_MFG_CORE_CLK_MASK, MMSYS2_MFG_CORE_CLK_G3D);
	if (ret)
		return ret;

	ret = regmap_read(mm->map, MMSYS2_MFG_CORE_CLK, &status);
	if (!ret && (status & MMSYS2_MFG_CORE_CLK_MASK) != MMSYS2_MFG_CORE_CLK_G3D)
		ret = -EIO;
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_G3D);
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_MFG);
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_MFG_HALF);
	if (!ret)
		ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
					       !(status & MMSYS2_CG_GPU), 5, 1000);
	if (!ret)
		ret = regmap_set_bits(mm->map, MMSYS2_AXI, MMSYS2_AXI_MFG);
	if (!ret && enable_gdc) {
		mm->gdc_restore = old & MMSYS2_CG_GDC_SHARE;
		ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_GDC);
		if (!ret)
			ret = regmap_write(mm->map, MMSYS2_CG_CLR, MMSYS2_CG_GDC_HALF);
		if (!ret)
			ret = regmap_read_poll_timeout(mm->map, MMSYS2_CG_STA, status,
						       !(status & MMSYS2_CG_GDC_SHARE), 5, 1000);
		if (!ret) {
			dev_info(mm->dev, "GDC share clocks enabled, gate status %#010x -> %#010x\n",
				 old, status);
			ret = mt8377_mmsys2_gdc_snapshot(mm, status);
		}
		if (ret) {
			mt8377_mmsys2_larb_restore(mm);
			regmap_write(mm->map, MMSYS2_CG_SET, mm->gdc_restore);
			regmap_clear_bits(mm->map, MMSYS2_AXI, MMSYS2_AXI_MFG);
			mm->gdc_restore = 0;
		}
	}
	if (ret) {
		regmap_write(mm->map, MMSYS2_CG_SET, old & MMSYS2_CG_GPU);
		regmap_update_bits(mm->map, MMSYS2_MFG_CORE_CLK,
				   MMSYS2_MFG_CORE_CLK_MASK, mm->saved_core_clk);
	}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
	if (!ret)
		mt8377_mmsys2_mfg_idle_prepared(mm);
#endif
	if (!ret)
		mt8377_mmsys2_gpu_clock_receipt(mm, true);
	return ret;
}

static int mt8377_mmsys2_mfg_axi_enabled(struct mt8377_mmsys2 *mm)
{
	unsigned int axi;
	int ret;

	ret = regmap_read(mm->map, MMSYS2_AXI, &axi);
	return ret ?: !!(axi & MMSYS2_AXI_MFG);
}

static void mt8377_mmsys2_gpu_unprepare(struct clk_hw *hw)
{
	struct mt8377_mmsys2 *mm = container_of(hw, struct mt8377_mmsys2, hw);
	int ret;

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
	mutex_lock(&mm->idle_lock);
	mm->idle_readable = false;
	mutex_unlock(&mm->idle_lock);
#endif
	mt8377_mmsys2_gdc_wrapper_restore(mm);
	mt8377_mmsys2_larb_restore(mm);

	if (mm->gdc_restore) {
		ret = regmap_write(mm->map, MMSYS2_CG_SET, mm->gdc_restore);
		if (ret)
			dev_err(mm->dev, "failed to restore GDC clocks: %d\n", ret);
		mm->gdc_restore = 0;
	}

	ret = regmap_clear_bits(mm->map, MMSYS2_AXI, MMSYS2_AXI_MFG);
	if (!ret)
		dev_dbg(mm->dev, "MFG AXI enable after gate clear: %d\n",
			mt8377_mmsys2_mfg_axi_enabled(mm));
	if (!ret)
		ret = regmap_write(mm->map, MMSYS2_CG_SET, MMSYS2_CG_GPU);
	if (!ret)
		ret = regmap_update_bits(mm->map, MMSYS2_MFG_CORE_CLK,
					 MMSYS2_MFG_CORE_CLK_MASK, mm->saved_core_clk);
	if (ret)
		dev_err(mm->dev, "failed to disable GPU clocks: %d\n", ret);
	else if (mt8377_mmsys2_gpu_clock_receipt(mm, false))
		WRITE_ONCE(mm->gpu_clock_off_verified, true);
}

static const struct clk_ops mt8377_mmsys2_gpu_ops = {
	.prepare = mt8377_mmsys2_gpu_prepare,
	.unprepare = mt8377_mmsys2_gpu_unprepare,
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
	.debug_init = mt8377_mmsys2_debug_init,
#endif
};

static int mt8377_mmsys2_probe(struct platform_device *pdev)
{
	const struct clk_parent_data parent = { .index = 0 };
	const struct clk_init_data init = {
		.name = "mt8377_mmsys2_gpu",
		.ops = &mt8377_mmsys2_gpu_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct device *dev = &pdev->dev;
	struct mt8377_mmsys2 *mm;
	int ret;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;

	mm->dev = dev;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_OFF_ACK) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST)
	mutex_init(&mm->idle_lock);
#endif
	mm->map = device_node_to_regmap(dev->of_node);
	if (IS_ERR(mm->map))
		return PTR_ERR(mm->map);

	/* The clock core holds a runtime PM reference while prepared. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	mm->hw.init = &init;
	ret = devm_clk_hw_register(dev, &mm->hw);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, mm);
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &mm->hw);
}

static const struct of_device_id mt8377_mmsys2_of_match[] = {
	{ .compatible = "mediatek,mt8377-mmsys2" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_mmsys2_of_match);

static struct platform_driver mt8377_mmsys2_driver = {
	.probe = mt8377_mmsys2_probe,
	.driver = {
		.name = "mt8377-mmsys2",
		.of_match_table = mt8377_mmsys2_of_match,
	},
};

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_PHASES) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_MFG_CLOCK_TEST) || \
    IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_MFG_RESTORE)
static struct platform_device *mt8377_mmsys2_lock_gpu_provider(struct device *gpu)
{
	struct platform_device *provider;
	struct device_node *node;

	node = of_parse_phandle(gpu->of_node, "clocks", 0);
	if (!node)
		return NULL;
	provider = of_find_device_by_node(node);
	of_node_put(node);
	if (!provider)
		return NULL;

	device_lock(&provider->dev);
	if (provider->dev.driver == &mt8377_mmsys2_driver.driver)
		return provider;
	device_unlock(&provider->dev);
	put_device(&provider->dev);
	return NULL;
}

static void mt8377_mmsys2_unlock_gpu_provider(struct platform_device *provider)
{
	device_unlock(&provider->dev);
	put_device(&provider->dev);
}

int mt8377_mmsys2_read_gpu_idle(struct device *gpu, unsigned int *status)
{
	struct platform_device *provider = mt8377_mmsys2_lock_gpu_provider(gpu);
	int ret;

	if (!provider)
		return -ENODEV;
	ret = mt8377_mmsys2_sample_mfg_idle(platform_get_drvdata(provider), status);
	mt8377_mmsys2_unlock_gpu_provider(provider);
	return ret;
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_SHARED_SGX531_PLUS_PM_CYCLE)
int mt8377_mmsys2_gpu_clock_off_receipt(struct device *gpu, bool clear)
{
	struct platform_device *provider = mt8377_mmsys2_lock_gpu_provider(gpu);
	struct mt8377_mmsys2 *mm;
	int ret = 0;

	if (!provider)
		return -ENODEV;
	mm = platform_get_drvdata(provider);
	if (clear)
		WRITE_ONCE(mm->gpu_clock_off_verified, false);
	else if (!READ_ONCE(mm->gpu_clock_off_verified))
		ret = -EIO;
	mt8377_mmsys2_unlock_gpu_provider(provider);
	return ret;
}
#endif
#endif

module_platform_driver(mt8377_mmsys2_driver);

MODULE_DESCRIPTION("MediaTek MT8377 MMSYS2 GPU clock");
MODULE_LICENSE("GPL");
