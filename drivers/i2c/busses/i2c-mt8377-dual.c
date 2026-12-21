// SPDX-License-Identifier: GPL-2.0-only
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>

#define DUAL_DATA	0x00
#define DUAL_ADDR	0x04
#define DUAL_MASK	0x08
#define DUAL_STATUS	0x0c
#define DUAL_CONTROL	0x10
#define DUAL_LENGTH	0x14
#define DUAL_COUNT	0x18
#define DUAL_TIMING	0x20
#define DUAL_START	0x24
#define DUAL_FIFO_STATUS 0x30
#define DUAL_FIFO_CLEAR	0x38
#define DUAL_IO		0x40
#define DUAL_HS		0x48
#define DUAL_IRQ_SEL	0x60
#define DUAL_CH1_TO_MODEM BIT(0)
#define DUAL_CH2_START	0xa4
#define DUAL_CH2_FIFO_STATUS	0xb0
#define DUAL_COMPLETE	BIT(0)
#define DUAL_ERRORS	GENMASK(2, 1)
#define DUAL_CH1_IRQS	(DUAL_COMPLETE | DUAL_ERRORS)
#define DUAL_IRQS	GENMASK(5, 0)

struct mt8377_dual {
	struct i2c_adapter adapter;
	void __iomem *base;
	struct clk *clock;
	struct completion done;
	int irq;
	bool push_pull;
	bool powered;
};

static int mt8377_dual_runtime_resume(struct device *dev)
{
	struct mt8377_dual *dual = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(dual->clock);
	if (!ret)
		dual->powered = true;
	return ret;
}

static int mt8377_dual_runtime_suspend(struct device *dev)
{
	struct mt8377_dual *dual = dev_get_drvdata(dev);
	void __iomem *base = dual->base;

	/*
	 * Both masters use the same gate. Leave it on for an armed IRQ, a
	 * pending completion or a stalled transaction on either channel.
	 * Never clear channel 2 state or reset the common controller here.
	 */
	if ((readw(base + DUAL_MASK) & DUAL_IRQS) ||
	    (readl(base + DUAL_START) & 1) ||
	    (readw(base + DUAL_CH2_START) & 1) ||
	    !(readw(base + DUAL_FIFO_STATUS) & 1) ||
	    !(readw(base + DUAL_CH2_FIFO_STATUS) & 1) ||
	    (readw(base + DUAL_STATUS) & DUAL_IRQS))
		return -EBUSY;

	clk_disable_unprepare(dual->clock);
	dual->powered = false;
	return 0;
}

static int mt8377_dual_timing(unsigned long rate)
{
	u64 step;
	unsigned int sample;

	if (!rate)
		return -EINVAL;
	for (sample = 1; sample <= 8; sample++) {
		step = DIV_ROUND_UP_ULL(rate, 3200000ULL * sample);
		if (step <= 64)
			return ((sample - 1) << 8) | (step - 1);
	}
	return -ERANGE;
}

static u16 mt8377_dual_control(u16 value, bool reading)
{
	return (value & ~0x7e) | (reading ? 0x3a : 0x28);
}

static irqreturn_t mt8377_dual_irq(int irq, void *data)
{
	struct mt8377_dual *dual = data;
	void __iomem *base = dual->base;

	if (!(readw(base + DUAL_STATUS) & DUAL_CH1_IRQS))
		return IRQ_NONE;

	/* Leave W1C status latched until the transfer has sampled it. */
	writew(readw(base + DUAL_MASK) & ~DUAL_CH1_IRQS, base + DUAL_MASK);
	complete(&dual->done);
	return IRQ_HANDLED;
}

static int mt8377_dual_start(struct mt8377_dual *dual, u16 *status)
{
	void __iomem *base = dual->base;
	unsigned long done;

	/* The other channel can belong to the modem. Never change IRQ_SEL. */
	if (!dual->irq || (readw(base + DUAL_IRQ_SEL) & DUAL_CH1_TO_MODEM)) {
		writel(1, base + DUAL_START);
		return readw_poll_timeout(base + DUAL_STATUS, *status,
					  *status & DUAL_CH1_IRQS, 20, 100000);
	}

	reinit_completion(&dual->done);
	enable_irq(dual->irq);
	writew(readw(base + DUAL_MASK) | DUAL_CH1_IRQS, base + DUAL_MASK);
	writel(1, base + DUAL_START);
	done = wait_for_completion_timeout(&dual->done, msecs_to_jiffies(100));

	/* Drain a racing handler before the caller can drop the bus clock. */
	disable_irq(dual->irq);
	if (!done)
		writew(readw(base + DUAL_MASK) & ~DUAL_CH1_IRQS, base + DUAL_MASK);
	*status = readw(base + DUAL_STATUS);
	if (!(*status & DUAL_CH1_IRQS))
		return -ETIMEDOUT;
	if (!done) {
		dev_warn(dual->adapter.dev.parent, "Missing I2C interrupt, using polling\n");
		dual->irq = 0;
	}
	return 0;
}

static s32 mt8377_dual_smbus(struct i2c_adapter *adapter, u16 address,
			     unsigned short flags, char direction, u8 command,
			     int protocol, union i2c_smbus_data *data)
{
	struct mt8377_dual *dual = i2c_get_adapdata(adapter);
	void __iomem *base = dual->base;
	bool reading = direction == I2C_SMBUS_READ;
	u16 status, value;
	u32 start;
	int timing, ret;

	if (flags || protocol != I2C_SMBUS_BYTE_DATA || !data)
		return -EOPNOTSUPP;
	if (address < 0x08 || address > 0x77 ||
	    (direction != I2C_SMBUS_READ && direction != I2C_SMBUS_WRITE))
		return -EINVAL;
	ret = pm_runtime_resume_and_get(adapter->dev.parent);
	if (ret)
		return ret;
	if ((readw(base + DUAL_MASK) & DUAL_CH1_IRQS) ||
	    (readw(base + DUAL_STATUS) & DUAL_CH1_IRQS) ||
	    (readl(base + DUAL_START) & 1) || !(readw(base + DUAL_FIFO_STATUS) & 1)) {
		ret = -EBUSY;
		goto put;
	}
	timing = mt8377_dual_timing(clk_get_rate(dual->clock));
	if (timing < 0) {
		ret = timing;
		goto put;
	}
	value = readw(base + DUAL_TIMING);
	writew((value & ~0x73f) | timing, base + DUAL_TIMING);
	writew(dual->push_pull ? 0 : 3, base + DUAL_IO);
	writew(readw(base + DUAL_HS) & ~1, base + DUAL_HS);
	writew(mt8377_dual_control(readw(base + DUAL_CONTROL), reading),
	       base + DUAL_CONTROL);
	writew(address << 1, base + DUAL_ADDR);
	value = readw(base + DUAL_LENGTH) & ~0x1fff;
	writew(value | (reading ? 0x101 : 2), base + DUAL_LENGTH);
	writew(reading ? 2 : 1, base + DUAL_COUNT);
	writew(1, base + DUAL_FIFO_CLEAR);
	writeb(command, base + DUAL_DATA);
	if (!reading)
		writeb(data->byte, base + DUAL_DATA);
	ret = mt8377_dual_start(dual, &status);
	/* A NACK can precede STOP and a second completion indication. */
	if (!ret && (status & DUAL_ERRORS)) {
		ret = readl_poll_timeout(base + DUAL_START, start, !(start & 1), 20, 100000);
		status |= readw(base + DUAL_STATUS);
		if (!ret)
			ret = -ENXIO;
	}
	if (!ret && reading) {
		if (readw(base + DUAL_FIFO_STATUS) & 1)
			ret = -EIO;
		else
			data->byte = readb(base + DUAL_DATA);
	}
	writew(status & DUAL_CH1_IRQS, base + DUAL_STATUS);
put:
	pm_runtime_put_autosuspend(adapter->dev.parent);
	return ret;
}

static u32 mt8377_dual_functionality(struct i2c_adapter *adapter)
{
	return I2C_FUNC_SMBUS_BYTE_DATA;
}

static const struct i2c_algorithm mt8377_dual_algorithm = {
	.smbus_xfer = mt8377_dual_smbus,
	.functionality = mt8377_dual_functionality,
};

static void mt8377_dual_power_off(void *data)
{
	struct device *dev = data;
	struct mt8377_dual *dual = dev_get_drvdata(dev);

	if (dual->powered && mt8377_dual_runtime_suspend(dev))
		dev_warn(dev, "Dual controller busy, keeping its clock on\n");
}

/*
 * The PMIC IRQ can run after resume_noirq, before the PM core has
 * re-enabled runtime PM. Keep a reference across this window so
 * force_resume restores the gate even if the adapter was idle.
 */
static int mt8377_dual_suspend(struct device *dev)
{
	return pm_runtime_resume_and_get(dev);
}

static int mt8377_dual_resume(struct device *dev)
{
	pm_runtime_put_autosuspend(dev);
	return 0;
}

static int mt8377_dual_suspend_noirq(struct device *dev)
{
	struct mt8377_dual *dual = dev_get_drvdata(dev);
	int ret;

	i2c_mark_adapter_suspended(&dual->adapter);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		i2c_mark_adapter_resumed(&dual->adapter);
	return ret;
}

static int mt8377_dual_resume_noirq(struct device *dev)
{
	struct mt8377_dual *dual = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (!ret)
		i2c_mark_adapter_resumed(&dual->adapter);
	return ret;
}

static const struct dev_pm_ops mt8377_dual_pm = {
	RUNTIME_PM_OPS(mt8377_dual_runtime_suspend, mt8377_dual_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(mt8377_dual_suspend, mt8377_dual_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(mt8377_dual_suspend_noirq, mt8377_dual_resume_noirq)
};

static int mt8377_dual_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8377_dual *dual;
	struct resource *res;
	int ret;

	dual = devm_kzalloc(dev, sizeof(*dual), GFP_KERNEL);
	if (!dual)
		return -ENOMEM;
	dual->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(dual->base))
		return PTR_ERR(dual->base);
	if (resource_size(res) < DUAL_CH2_FIFO_STATUS + sizeof(u16))
		return -EINVAL;
	dual->clock = devm_clk_get(dev, "main");
	if (IS_ERR(dual->clock))
		return dev_err_probe(dev, PTR_ERR(dual->clock), "Missing controller clock\n");
	dual->irq = platform_get_irq_optional(pdev, 0);
	if (dual->irq == -ENXIO)
		dual->irq = 0;
	else if (dual->irq < 0)
		return dual->irq;
	if (dual->irq) {
		init_completion(&dual->done);
		ret = devm_request_irq(dev, dual->irq, mt8377_dual_irq, IRQF_NO_AUTOEN,
				       dev_name(dev), dual);
		if (ret)
			return dev_err_probe(dev, ret, "Cannot request channel 1 IRQ\n");
	}

	platform_set_drvdata(pdev, dual);
	ret = devm_add_action_or_reset(dev, mt8377_dual_power_off, dev);
	if (ret)
		return ret;
	if (IS_ENABLED(CONFIG_PM)) {
		/* Keep the gate across byte transfers and 1 ms PMIC polls. */
		pm_runtime_set_autosuspend_delay(dev, 10);
		pm_runtime_use_autosuspend(dev);
		ret = devm_pm_runtime_enable(dev);
	} else {
		ret = mt8377_dual_runtime_resume(dev);
	}
	if (ret)
		return ret;

	dual->push_pull = device_property_read_bool(dev, "mediatek,use-push-pull");
	dual->adapter.owner = THIS_MODULE;
	dual->adapter.algo = &mt8377_dual_algorithm;
	dual->adapter.dev.parent = dev;
	dual->adapter.dev.of_node = dev->of_node;
	strscpy(dual->adapter.name, "MT8377 dual I2C channel1", sizeof(dual->adapter.name));
	i2c_set_adapdata(&dual->adapter, dual);
	return devm_i2c_add_adapter(dev, &dual->adapter);
}

static const struct of_device_id mt8377_dual_match[] = {
	{ .compatible = "mediatek,mt8377-i2c-dual" },
	{ .compatible = "mediatek,mt6577-i2c-dual" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8377_dual_match);

static struct platform_driver mt8377_dual_driver = {
	.probe = mt8377_dual_probe,
	.driver = {
		.name = "mt8377-i2c-dual",
		.of_match_table = mt8377_dual_match,
		.pm = pm_ptr(&mt8377_dual_pm),
	},
};
module_platform_driver(mt8377_dual_driver);

MODULE_DESCRIPTION("MediaTek MT8377 dual-controller SMBus adapter");
MODULE_LICENSE("GPL");
