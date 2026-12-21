// SPDX-License-Identifier: GPL-2.0-only
/* Manual, isolated MT8377 test of the MT6329 interrupt output. */
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqdomain.h>
#include <linux/kernel_stat.h>
#include <linux/mfd/mt6329.h>
#include <linux/of_address.h>
#include <linux/regmap.h>

#include <dt-bindings/interrupt-controller/mediatek,mt6329.h>

static irqreturn_t mt6329_test_irq(int irq, void *data)
{
	struct completion *done = data;

	/* Both test inputs can reassert immediately after acknowledgment. */
	disable_irq_nosync(irq);
	complete(done);
	return IRQ_HANDLED;
}

static int mt6329_idle(struct regmap *map)
{
	unsigned int reg, val;
	int ret;

	for (reg = MT6329_INT_CON0; reg <= MT6329_INT_STATUS7; reg++) {
		ret = regmap_read(map, reg, &val);
		if (ret)
			return ret;
		if (val != (reg == MT6329_INT_CON0 ? BIT(MT6329_IRQ_PWRKEY) : 0))
			return -EBUSY;
	}

	return 0;
}

/* Exercise the normal PMIC IRQ domain without generating synthetic key presses. */
static int mt6329_irq_route(struct kunit *test, struct i2c_client *pmic, struct regmap *map)
{
	static const unsigned int sources[] = { MT6329_IRQ_BVALID_DET, MT6329_IRQ_FG_BAT_H };
	struct irq_domain *domain = irq_find_host(pmic->dev.of_node);
	unsigned int parent = pmic->irq;
	struct irq_data *pin = irq_get_irq_data(parent);
	unsigned int i;
	int ret;

	if (!domain || !pin || irqd_to_hwirq(pin) != 9 ||
	    irq_get_trigger_type(parent) != IRQ_TYPE_EDGE_RISING)
		return -ENODEV;

	ret = mt6329_idle(map);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(sources); i++) {
		unsigned int hwirq = sources[i], irq, before, after, delivered;
		DECLARE_COMPLETION_ONSTACK(done);

		if (irq_find_mapping(domain, hwirq))
			return -EBUSY;
		irq = irq_create_mapping(domain, hwirq);
		if (!irq)
			return -ENXIO;
		ret = request_threaded_irq(irq, NULL, mt6329_test_irq,
					   IRQF_ONESHOT | IRQF_NO_AUTOEN,
					   "mt6329-test", &done);
		if (ret) {
			irq_dispose_mapping(irq);
			return ret;
		}

		before = kstat_irqs_usr(parent);
		enable_irq(irq);
		if (!wait_for_completion_timeout(&done, msecs_to_jiffies(500)))
			ret = -ETIMEDOUT;
		free_irq(irq, &done);
		delivered = kstat_irqs_usr(irq);
		irq_dispose_mapping(irq);
		usleep_range(50000, 51000);
		after = kstat_irqs_usr(parent);

		if (!ret)
			ret = mt6329_idle(map);
		kunit_info(test, "IRQ hwirq=%u eint=%lu parent=%u->%u nested=%u ret=%d\n",
			   hwirq, irqd_to_hwirq(pin), before, after, delivered, ret);
		if (ret)
			return ret;
		if (before == after || delivered != 1)
			return -EIO;
	}

	return 0;
}

#define INT_CON0	0x16
#define INT_CON1	0x17
#define INT_STATUS5	0x19
#define BVALID_IRQ	BIT(5)
#define FG_IRQS		GENMASK(7, 6)

#define GPIO_DIN(n)	(0xa00 + 0x10 * (n))
#define EINT_MASK	0x18

struct mt6329_line {
	struct regmap *map;
	void __iomem *gpio;
	void __iomem *eint;
	unsigned int enable[3];
	unsigned int pending[3];
};

static int mt6329_sample(struct kunit *test, struct mt6329_line *line, const char *name)
{
	unsigned int enable[3], pending[3];
	u32 din[3];
	int i, ret;

	usleep_range(50000, 51000);
	for (i = 0; i < ARRAY_SIZE(enable); i++) {
		ret = regmap_read(line->map, INT_CON0 + i, &enable[i]);
		if (ret)
			return ret;
		ret = regmap_read(line->map, INT_STATUS5 + i, &pending[i]);
		if (ret)
			return ret;
		din[i] = readl(line->gpio + GPIO_DIN(3 + i)) & 0xffff;
	}
	kunit_info(test, "LINE %s en=%02x,%02x,%02x status=%02x,%02x,%02x din=%04x,%04x,%04x\n",
		   name, enable[0], enable[1], enable[2], pending[0], pending[1], pending[2],
		   din[0], din[1], din[2]);
	if (memcmp(enable, line->enable, sizeof(enable)))
		return -EIO;
	/* Masking a source on E2 also removes its pending indication. */
	if ((pending[0] & ~BVALID_IRQ) || (pending[1] & ~FG_IRQS) || pending[2])
		return -EBUSY;
	if ((pending[0] & ~enable[0]) || (pending[1] & ~enable[1]))
		return -EIO;
	return 0;
}

/* Exercise two persistent inputs. Leave the key and all W1C registers alone. */
static int mt6329_mask_test(struct kunit *test, struct mt6329_line *line)
{
	static const struct {
		const char *name;
		unsigned int index;
		bool on;
	} steps[] = {
		{ "masked", 0, false }, { "bvalid", 0, true }, { "masked", 0, false },
		{ "gauge", 1, true }, { "masked", 1, false },
	};
	unsigned int enable[2], mask[2];
	int i, ret, restore0, restore1;

	/* The only live line on the test image is the touch controller. */
	if ((readl(line->eint + EINT_MASK) | BIT(6)) != U32_MAX)
		return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(line->enable); i++) {
		ret = regmap_read(line->map, INT_CON0 + i, &line->enable[i]);
		if (ret)
			return ret;
		ret = regmap_read(line->map, INT_STATUS5 + i, &line->pending[i]);
		if (ret)
			return ret;
	}
	enable[0] = line->enable[0];
	enable[1] = line->enable[1];
	mask[0] = enable[0] & BVALID_IRQ;
	mask[1] = enable[1] & FG_IRQS;
	if (!(mask[0] & line->pending[0]) || !(mask[1] & line->pending[1]))
		return -ENODATA;
	ret = mt6329_sample(test, line, "initial");
	if (ret)
		return ret;

	line->enable[1] &= ~mask[1];
	ret = regmap_update_bits(line->map, INT_CON1, mask[1], 0);
	for (i = 0; !ret && i < ARRAY_SIZE(steps); i++) {
		unsigned int n = steps[i].index;

		line->enable[n] = steps[i].on ? enable[n] : enable[n] & ~mask[n];
		ret = regmap_update_bits(line->map, INT_CON0 + n, mask[n], line->enable[n]);
		if (!ret)
			ret = mt6329_sample(test, line, steps[i].name);
	}

	/* A failed bus transfer can still have reached the PMIC. */
	line->enable[0] = enable[0];
	line->enable[1] = enable[1];
	restore0 = regmap_update_bits(line->map, INT_CON0, mask[0], enable[0]);
	restore1 = regmap_update_bits(line->map, INT_CON1, mask[1], enable[1]);
	/* Retry a lost transfer once, but report the first failure. */
	if (restore0)
		regmap_update_bits(line->map, INT_CON0, mask[0], enable[0]);
	if (restore1)
		regmap_update_bits(line->map, INT_CON1, mask[1], enable[1]);
	if (mt6329_sample(test, line, "restored") || restore0 || restore1)
		return -EIO;
	return ret;
}

static void mt6329_irq_line(struct kunit *test)
{
	struct device_node *np;
	struct i2c_client *pmic;
	struct mt6329_line line = {};
	int ret = -ENODEV;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6329");
	KUNIT_ASSERT_NOT_NULL(test, np);
	pmic = of_find_i2c_device_by_node(np);
	of_node_put(np);
	KUNIT_ASSERT_NOT_NULL(test, pmic);
	device_lock(&pmic->dev);
	line.map = dev_get_regmap(&pmic->dev, "power");
	if (!pmic->dev.driver || !line.map)
		goto put;
	if (pmic->irq) {
		ret = mt6329_irq_route(test, pmic, line.map);
		goto put;
	}

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt8377-pinctrl");
	if (!np)
		goto put;
	line.gpio = of_iomap(np, 0);
	line.eint = of_iomap(np, 1);
	of_node_put(np);
	if (line.gpio && line.eint)
		ret = mt6329_mask_test(test, &line);
	if (line.eint)
		iounmap(line.eint);
	if (line.gpio)
		iounmap(line.gpio);
put:
	device_unlock(&pmic->dev);
	put_device(&pmic->dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case mt6329_irq_cases[] = {
	KUNIT_CASE(mt6329_irq_line),
	{}
};

static struct kunit_suite mt6329_irq_suite = {
	.name = "mt6329-irq",
	.test_cases = mt6329_irq_cases,
};
kunit_test_suite(mt6329_irq_suite);
