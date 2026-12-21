// SPDX-License-Identifier: GPL-2.0-only
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "musb_core.h"

#define MT8377_SWRST 0x74
#define MT8377_L1INTM 0xa4

struct mt8377_glue {
	struct musb *musb;
	u32 irq_mask;
	bool suspended;
	bool bus_off;
	bool rearm;
	struct clk *bus;
	struct reset_control *rst;
	struct phy *phy;
	struct device *dev;
	struct power_supply *charger;
	struct delayed_work budget_work;
	spinlock_t budget_lock; /* USB grants */
	unsigned int budget_ma;
};

static void mt8377_budget_work(struct work_struct *work)
{
	struct mt8377_glue *glue = container_of(to_delayed_work(work),
					     struct mt8377_glue, budget_work);
	union power_supply_propval val;
	unsigned long flags;
	int ret;

	if (!IS_ENABLED(CONFIG_POWER_SUPPLY))
		return;
	spin_lock_irqsave(&glue->budget_lock, flags);
	val.intval = glue->budget_ma * 1000;
	ret = power_supply_set_property_direct(glue->charger, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	spin_unlock_irqrestore(&glue->budget_lock, flags);
	if (!ret)
		ret = power_supply_set_property(glue->charger,
						POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val);
	dev_dbg(glue->dev, "USB budget delivery: requested=%d uA result=%d\n", val.intval, ret);
	if (ret) {
		if (ret != -EAGAIN)
			dev_err_ratelimited(glue->dev,
					    "Cannot update USB current budget: %d\n", ret);
		queue_delayed_work(system_percpu_wq, &glue->budget_work, msecs_to_jiffies(1000));
	}
}

static int mt8377_vbus_draw(struct musb *musb, unsigned int mA)
{
	struct mt8377_glue *glue = dev_get_drvdata(musb->controller->parent);
	union power_supply_propval val;
	unsigned long flags;
	int ret;

	if (!glue->charger)
		return 0;
	if (mA > INT_MAX / 1000)
		return -EINVAL;
	val.intval = mA * 1000;
	spin_lock_irqsave(&glue->budget_lock, flags);
	glue->budget_ma = mA;
	ret = power_supply_set_property_direct(glue->charger, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	spin_unlock_irqrestore(&glue->budget_lock, flags);
	dev_dbg(glue->dev, "USB budget queued: %u mA\n", mA);
	mod_delayed_work(system_percpu_wq, &glue->budget_work, 0);
	return ret;
}

static void mt8377_budget_stop(void *data)
{
	struct mt8377_glue *glue = data;
	union power_supply_propval val = { .intval = 0 };
	int ret;

	if (!IS_ENABLED(CONFIG_POWER_SUPPLY))
		return;
	cancel_delayed_work_sync(&glue->budget_work);
	ret = power_supply_set_property_direct(glue->charger, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (ret)
		dev_err(glue->dev, "Cannot revoke USB source permission: %d\n", ret);
	ret = power_supply_set_property(glue->charger, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val);
	if (ret)
		dev_err(glue->dev, "Cannot revoke USB current budget: %d\n", ret);
}

static int mt8377_budget_init(struct mt8377_glue *glue)
{
	union power_supply_propval val = { .intval = 0 };
	int ret;

	spin_lock_init(&glue->budget_lock);
	if (!device_property_present(glue->dev, "power-supplies"))
		return 0;
	if (!IS_ENABLED(CONFIG_POWER_SUPPLY))
		return -ENODEV;
	glue->charger = devm_power_supply_get_by_reference(glue->dev, "power-supplies");
	if (IS_ERR(glue->charger))
		return PTR_ERR(glue->charger);
	if (!glue->charger)
		return -EPROBE_DEFER;
	INIT_DELAYED_WORK(&glue->budget_work, mt8377_budget_work);
	ret = power_supply_set_property_direct(glue->charger, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (ret)
		return ret;
	ret = power_supply_set_property(glue->charger, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val);
	if (ret)
		return ret;
	return devm_add_action_or_reset(glue->dev, mt8377_budget_stop, glue);
}

static u8 mt8377_clearb(void __iomem *base, u32 offset)
{
	u8 value = musb_readb(base, offset);

	musb_writeb(base, offset, value);
	return value;
}

static u16 mt8377_clearw(void __iomem *base, u32 offset)
{
	u16 value = musb_readw(base, offset);

	musb_writew(base, offset, value);
	return value;
}

static irqreturn_t mt8377_interrupt(int irq, void *data)
{
	struct musb *musb = data;
	struct mt8377_glue *glue = dev_get_drvdata(musb->controller->parent);
	unsigned long flags;
	irqreturn_t result = IRQ_NONE;

	/* The shared IRQ can be raised while our interface clock is off. */
	if (READ_ONCE(glue->suspended))
		return IRQ_NONE;
	spin_lock_irqsave(&musb->lock, flags);
	musb->int_usb = musb_readb(musb->mregs, MUSB_INTRUSB) &
			musb_readb(musb->mregs, MUSB_INTRUSBE);
	musb->int_tx = musb_readw(musb->mregs, MUSB_INTRTX) &
		       musb_readw(musb->mregs, MUSB_INTRTXE);
	musb->int_rx = musb_readw(musb->mregs, MUSB_INTRRX) &
		       musb_readw(musb->mregs, MUSB_INTRRXE);
	musb_writeb(musb->mregs, MUSB_INTRUSB, musb->int_usb);
	musb_writew(musb->mregs, MUSB_INTRTX, musb->int_tx);
	musb_writew(musb->mregs, MUSB_INTRRX, musb->int_rx);
	if (musb->int_usb & MUSB_INTR_RESET)
		musb_writeb(musb->mregs, MUSB_FADDR, 0);
	if (musb->int_usb || musb->int_tx || musb->int_rx)
		result = musb_interrupt(musb);
	spin_unlock_irqrestore(&musb->lock, flags);
	return result;
}

static int mt8377_init(struct musb *musb)
{
	struct mt8377_glue *glue = dev_get_drvdata(musb->controller->parent);
	int ret;

	ret = clk_prepare_enable(glue->bus);
	if (ret)
		return ret;
	/* Keep the bus interface out of reset for the entire PHY session. */
	ret = reset_control_deassert(glue->rst);
	if (ret)
		goto disable_clock;
	ret = reset_control_status(glue->rst);
	if (ret) {
		ret = ret > 0 ? -EIO : ret;
		goto disable_clock;
	}
	ret = phy_set_mode(glue->phy, PHY_MODE_USB_DEVICE);
	if (ret)
		goto disable_clock;
	ret = phy_init(glue->phy);
	if (ret)
		goto disable_clock;
	ret = phy_power_on(glue->phy);
	if (ret)
		goto exit_phy;
	musb_writeb(musb->mregs, MUSB_POWER, 0);
	msleep(20);
	musb_writew(musb->mregs, MT8377_SWRST,
		    musb_readw(musb->mregs, MT8377_SWRST) | 3);
	musb_writel(musb->mregs, MT8377_L1INTM, 7);
	musb->dyn_fifo = true;
	musb->isr = mt8377_interrupt;
	glue->musb = musb;
	WRITE_ONCE(glue->suspended, false);
	return 0;
exit_phy:
	phy_exit(glue->phy);
disable_clock:
	clk_disable_unprepare(glue->bus);
	return ret;
}

static int mt8377_exit(struct musb *musb)
{
	struct mt8377_glue *glue = dev_get_drvdata(musb->controller->parent);
	int ret;

	glue->musb = NULL;
	if (!glue->suspended) {
		musb_writel(musb->mregs, MT8377_L1INTM, 0);
		musb_writeb(musb->mregs, MUSB_POWER, 0);
		ret = phy_power_off(glue->phy);
		if (ret)
			return ret;
	}
	phy_exit(glue->phy);
	if (!glue->bus_off)
		clk_disable(glue->bus);
	clk_unprepare(glue->bus);
	glue->bus_off = false;
	glue->rearm = false;
	return 0;
}

static const struct musb_platform_ops mt8377_ops = {
	.quirks = MUSB_INDEXED_EP | MUSB_G_DISCONNECT_ON_SUSPEND,
	.init = mt8377_init,
	.exit = mt8377_exit,
	.clearb = mt8377_clearb,
	.clearw = mt8377_clearw,
	.vbus_draw = mt8377_vbus_draw,
};

static const struct musb_fifo_cfg mt8377_fifo[] = {
	MUSB_EP_FIFO_SINGLE(1, FIFO_TX, 512),
	MUSB_EP_FIFO_SINGLE(1, FIFO_RX, 512),
	MUSB_EP_FIFO_SINGLE(2, FIFO_TX, 512),
	MUSB_EP_FIFO_SINGLE(2, FIFO_RX, 512),
};

static const struct musb_hdrc_config mt8377_config = {
	.fifo_cfg = mt8377_fifo,
	.fifo_cfg_size = ARRAY_SIZE(mt8377_fifo),
	.num_eps = 3,
	.ram_bits = 11,
};

static const struct musb_hdrc_platform_data mt8377_pdata = {
	.mode = MUSB_PERIPHERAL,
	.config = &mt8377_config,
	.platform_ops = &mt8377_ops,
};

static void mt8377_unregister(void *data)
{
	platform_device_unregister(data);
}

static int mt8377_probe(struct platform_device *pdev)
{
	struct platform_device_info info = {
		.parent = &pdev->dev,
		.name = "musb-hdrc",
		.id = PLATFORM_DEVID_AUTO,
		.res = pdev->resource,
		.num_res = pdev->num_resources,
		.data = &mt8377_pdata,
		.size_data = sizeof(mt8377_pdata),
		.dma_mask = DMA_BIT_MASK(32),
		.fwnode = dev_fwnode(&pdev->dev),
		.of_node_reused = true,
	};
	struct platform_device *musb;
	struct mt8377_glue *glue;
	int ret;

	glue = devm_kzalloc(&pdev->dev, sizeof(*glue), GFP_KERNEL);
	if (!glue)
		return -ENOMEM;
	glue->rst = devm_reset_control_get_optional_exclusive(&pdev->dev, NULL);
	if (IS_ERR(glue->rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(glue->rst), "Missing USB reset\n");
	glue->bus = devm_clk_get(&pdev->dev, "bus");
	if (IS_ERR(glue->bus))
		return dev_err_probe(&pdev->dev, PTR_ERR(glue->bus), "Missing bus clock\n");
	glue->phy = devm_phy_get(&pdev->dev, "usb2-phy");
	if (IS_ERR(glue->phy))
		return dev_err_probe(&pdev->dev, PTR_ERR(glue->phy), "Missing USB PHY\n");
	glue->dev = &pdev->dev;
	ret = mt8377_budget_init(glue);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Cannot initialize USB current budget\n");
	platform_set_drvdata(pdev, glue);
	musb = platform_device_register_full(&info);
	if (IS_ERR(musb))
		return PTR_ERR(musb);
	return devm_add_action_or_reset(&pdev->dev, mt8377_unregister, musb);
}

static int mt8377_restore_link(struct mt8377_glue *glue)
{
	struct musb *musb = glue->musb;
	int ret = 0;

	if (glue->rearm) {
		ret = enable_irq_wake(musb->nIrq);
		musb->irq_wake = !ret;
		glue->rearm = false;
	}
	WRITE_ONCE(glue->suspended, false);
	musb_writel(musb->mregs, MT8377_L1INTM, glue->irq_mask);

	return ret;
}

static int mt8377_suspend(struct device *dev)
{
	struct mt8377_glue *glue = dev_get_drvdata(dev);
	struct musb *musb = glue->musb;
	int ret;

	/*
	 * The MUSB child has saved its context. A suspended host link can
	 * still wake shallow sleep, but a disconnected gadget cannot.
	 */
	if (!musb)
		return 0;
	if (glue->suspended)
		return -EIO;
	if (musb->g.connected)
		return 0;
	if (musb->irq_wake) {
		ret = disable_irq_wake(musb->nIrq);
		if (ret)
			return ret;
		musb->irq_wake = 0;
		glue->rearm = true;
	}

	glue->irq_mask = musb_readl(musb->mregs, MT8377_L1INTM);
	musb_writel(musb->mregs, MT8377_L1INTM, 0);
	WRITE_ONCE(glue->suspended, true);
	synchronize_irq(musb->nIrq);

	ret = phy_power_off(glue->phy);
	if (ret) {
		mt8377_restore_link(glue);
		return ret;
	}
	/* Keep the parent prepared while the AP sleep controller runs. */
	clk_disable(glue->bus);
	glue->bus_off = true;

	return 0;
}

static int mt8377_resume(struct device *dev)
{
	struct mt8377_glue *glue = dev_get_drvdata(dev);
	int ret;

	if (!glue->suspended)
		return 0;

	if (glue->bus_off) {
		ret = clk_enable(glue->bus);
		if (ret)
			return ret;
		glue->bus_off = false;
	}
	ret = phy_power_on(glue->phy);
	if (ret)
		return ret;

	return mt8377_restore_link(glue);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt8377_pm, mt8377_suspend, mt8377_resume);

static const struct of_device_id mt8377_match[] = {
	{ .compatible = "mediatek,mt8377-musb" },
	{ .compatible = "mediatek,mt6577-musb" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_match);

static struct platform_driver mt8377_driver = {
	.probe = mt8377_probe,
	.driver = {
		.name = "mt8377-musb",
		.of_match_table = mt8377_match,
		.pm = pm_sleep_ptr(&mt8377_pm),
	},
};
module_platform_driver(mt8377_driver);

MODULE_DESCRIPTION("MediaTek MT8377 MUSB glue");
MODULE_LICENSE("GPL");
