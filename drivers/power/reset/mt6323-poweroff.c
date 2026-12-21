// SPDX-License-Identifier: GPL-2.0
/*
 * Power off through MediaTek PMIC
 *
 * Copyright (C) 2018 MediaTek Inc.
 *
 * Author: Sean Wang <sean.wang@mediatek.com>
 *
 */

#include <dt-bindings/clock/mediatek,mt8377-clk.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/reboot.h>
#include <linux/spinlock.h>

#define MT8377_RTC_RELOAD	BIT(5)
#define MT8377_RTC_CLRPKY	BIT(4)
#define MT8377_RTC_POWER_ON	BIT(2)
#define MT8377_RTC_OSC32CON	0x4c
#define MT8377_RTC_ABB_EN	BIT(11)
#define MT8377_RTC_CON		0x78
#define MT8377_RTC_F32KOB	BIT(5)
#define MT8377_RTC_IRQ_STA	0x04
#define MT8377_RTC_IRQ_EN	0x08
#define MT8377_RTC_AL_MASK	0x10
#define MT8377_RTC_TC_SEC	0x14
#define MT8377_RTC_TC_MIN	0x18
#define MT8377_RTC_TC_HOUR	0x1c
#define MT8377_RTC_TC_DOM	0x20
#define MT8377_RTC_TC_MONTH	0x28
#define MT8377_RTC_TC_YEAR	0x2c
#define MT8377_RTC_AL_SEC	0x30
#define MT8377_RTC_AL_MIN	0x34
#define MT8377_RTC_AL_HOUR	0x38
#define MT8377_RTC_AL_DOM	0x3c
#define MT8377_RTC_AL_MONTH	0x44
#define MT8377_RTC_AL_YEAR	0x48
#define MT8377_RTC_BASE_YEAR	1968
#define MT8377_RTC_MAX_YEAR	(MT8377_RTC_BASE_YEAR + 127)

struct mt6323_pwrc_data {
	u32 wrtgr;
	u32 bbpu;
	bool mmio;
};

static const struct mt6323_pwrc_data mt6323_pwrc_data = {
	.wrtgr = RTC_WRTGR_MT6323,
	.bbpu = RTC_BBPU_KEY,
};

static const struct mt6323_pwrc_data mt8377_pwrc_data = {
	.wrtgr = 0x74,
	.bbpu = RTC_BBPU_KEY | BIT(3) | BIT(0),
	.mmio = true,
};

struct mt6323_pwrc {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	const struct mt6323_pwrc_data *data;
	raw_spinlock_t lock;
	struct clk_hw clock;
	struct clk_hw abb;
	bool abb_inherited;
	int rtc_irq;
	bool wake_armed;
};

static int mt8377_pwrc_wait(struct mt6323_pwrc *pwrc)
{
	unsigned int val;

	return regmap_read_poll_timeout_atomic(pwrc->regmap, RTC_BBPU, val,
					      !(val & RTC_BBPU_CBUSY),
					      MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);
}

static int mt6323_pwrc_trigger(struct mt6323_pwrc *pwrc)
{
	unsigned int val;
	int ret;

	ret = regmap_write(pwrc->regmap, pwrc->base + pwrc->data->wrtgr, 1);
	if (ret)
		return ret;
	if (pwrc->data->mmio)
		return regmap_read_poll_timeout_atomic(pwrc->regmap,
				pwrc->base + RTC_BBPU, val,
				!(val & RTC_BBPU_CBUSY),
				MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);

	return regmap_read_poll_timeout(pwrc->regmap,
					pwrc->base + RTC_BBPU, val,
					!(val & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US,
					MTK_RTC_POLL_TIMEOUT);
}

static int mt6323_pwrc_write(struct mt6323_pwrc *pwrc, u32 reg, u32 value)
{
	int ret;

	ret = regmap_write(pwrc->regmap, pwrc->base + reg, value);
	return ret ?: mt6323_pwrc_trigger(pwrc);
}

static int mt8377_pwrc_unlock(struct mt6323_pwrc *pwrc)
{
	int ret;

	ret = mt8377_pwrc_wait(pwrc);
	if (ret)
		return ret;
	ret = mt6323_pwrc_write(pwrc, 0x68, 0x586a);
	if (ret)
		return ret;
	return mt6323_pwrc_write(pwrc, 0x68, 0x9136);
}

static int mt8377_rtc_set_clock(struct mt6323_pwrc *pwrc, bool enable)
{
	unsigned int con, users;
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = mt8377_pwrc_unlock(pwrc);
	if (ret)
		goto out;
	if (!enable) {
		ret = regmap_read(pwrc->regmap, 0x58, &users);
		if (ret || (users & GENMASK(12, 8)))
			goto out;
	}
	ret = regmap_read(pwrc->regmap, MT8377_RTC_CON, &con);
	if (ret)
		goto out;
	con = enable ? con & ~MT8377_RTC_F32KOB : con | MT8377_RTC_F32KOB;
	ret = mt6323_pwrc_write(pwrc, MT8377_RTC_CON, con);
	if (!ret)
		ret = regmap_read(pwrc->regmap, MT8377_RTC_CON, &con);
	if (!ret && !!(con & MT8377_RTC_F32KOB) == enable)
		ret = -EIO;
out:
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	return ret;
}

static int mt6323_do_pwroff(struct sys_off_data *data)
{
	struct mt6323_pwrc *pwrc = data->cb_data;
	unsigned long flags = 0;
	int ret;

	if (pwrc->data->mmio) {
		raw_spin_lock_irqsave(&pwrc->lock, flags);
		ret = mt8377_pwrc_unlock(pwrc);
		if (ret)
			goto unlock;
	}
	ret = mt6323_pwrc_write(pwrc, RTC_BBPU, pwrc->data->bbpu);
unlock:
	if (pwrc->data->mmio)
		raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	if (ret)
		goto err;

	/* Wait some time until system down, otherwise, notice with a warn */
	mdelay(1000);

	WARN_ONCE(1, "Unable to power off system\n");

	return NOTIFY_DONE;

err:
	dev_err(pwrc->dev, "failed to power off: %d\n", ret);
	return NOTIFY_DONE;
}

static bool mt8377_pwrc_readable(struct device *dev, unsigned int reg)
{
	return reg == RTC_BBPU || reg == MT8377_RTC_OSC32CON ||
	       reg == 0x58 || reg == MT8377_RTC_CON ||
	       reg == MT8377_RTC_IRQ_STA || reg == MT8377_RTC_IRQ_EN ||
	       (reg >= MT8377_RTC_TC_SEC && reg <= MT8377_RTC_AL_YEAR);
}

static bool mt8377_pwrc_writeable(struct device *dev, unsigned int reg)
{
	return reg == RTC_BBPU || reg == MT8377_RTC_OSC32CON ||
	       reg == 0x68 || reg == 0x74 || reg == MT8377_RTC_CON ||
	       reg == MT8377_RTC_IRQ_EN || reg == MT8377_RTC_AL_MASK ||
	       (reg >= MT8377_RTC_TC_SEC && reg <= MT8377_RTC_AL_YEAR);
}

static bool mt8377_pwrc_precious(struct device *dev, unsigned int reg)
{
	return reg == MT8377_RTC_IRQ_STA;
}

static const struct regmap_config mt8377_pwrc_regmap = {
	.reg_bits = 32,
	.val_bits = 16,
	.reg_stride = 4,
	.max_register = MT8377_RTC_CON,
	.fast_io = true,
	.use_raw_spinlock = true,
	.cache_type = REGCACHE_NONE,
	.readable_reg = mt8377_pwrc_readable,
	.writeable_reg = mt8377_pwrc_writeable,
	.precious_reg = mt8377_pwrc_precious,
};

static int mt8377_rtc_clock_prepare(struct clk_hw *hw)
{
	return mt8377_rtc_set_clock(container_of(hw, struct mt6323_pwrc, clock), true);
}

static void mt8377_rtc_clock_unprepare(struct clk_hw *hw)
{
	struct mt6323_pwrc *pwrc = container_of(hw, struct mt6323_pwrc, clock);
	int ret;

	ret = mt8377_rtc_set_clock(pwrc, false);
	if (ret)
		dev_err(pwrc->dev, "failed to disable RTC clock: %d\n", ret);
}

/* Serialize with OSC32CON unlock and reload, including atomic CCF queries. */
static bool mt8377_rtc_output(struct mt6323_pwrc *pwrc, unsigned int reg,
			      unsigned int mask, unsigned int enabled)
{
	unsigned long flags;
	unsigned int val;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = regmap_read(pwrc->regmap, reg, &val);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);

	return !ret && (val & mask) == enabled;
}

static int mt8377_rtc_clock_enabled(struct clk_hw *hw)
{
	struct mt6323_pwrc *pwrc = container_of(hw, struct mt6323_pwrc, clock);

	return mt8377_rtc_output(pwrc, MT8377_RTC_CON, MT8377_RTC_F32KOB, 0);
}

static unsigned long mt8377_rtc_clock_rate(struct clk_hw *hw, unsigned long parent)
{
	return 32768;
}

static const struct clk_ops mt8377_rtc_clock_ops = {
	.prepare = mt8377_rtc_clock_prepare,
	.unprepare = mt8377_rtc_clock_unprepare,
	.is_prepared = mt8377_rtc_clock_enabled,
	.is_enabled = mt8377_rtc_clock_enabled,
	.recalc_rate = mt8377_rtc_clock_rate,
};

/* OSC32CON has its own write protocol. Keep all oscillator trim bits. */
static int mt8377_rtc_osc_write(struct mt6323_pwrc *pwrc, unsigned int value)
{
	int ret;

	ret = regmap_write(pwrc->regmap, MT8377_RTC_OSC32CON, value);
	return ret ?: mt8377_pwrc_wait(pwrc);
}

static int mt8377_rtc_set_abb(struct mt6323_pwrc *pwrc, bool enable)
{
	unsigned int con, bbpu, value;
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = mt8377_pwrc_wait(pwrc);
	if (ret)
		goto out;
	ret = regmap_read(pwrc->regmap, MT8377_RTC_OSC32CON, &con);
	if (ret)
		goto out;
	if (enable)
		pwrc->abb_inherited = con & MT8377_RTC_ABB_EN;
	if (pwrc->abb_inherited || !!(con & MT8377_RTC_ABB_EN) == enable)
		goto out;

	/* Reload is a BBPU write. Never issue it with the power bit clear. */
	ret = regmap_read(pwrc->regmap, RTC_BBPU, &bbpu);
	if (ret)
		goto out;
	if (!(bbpu & MT8377_RTC_POWER_ON) || (bbpu & MT8377_RTC_CLRPKY)) {
		ret = -EBUSY;
		goto out;
	}

	ret = mt8377_pwrc_unlock(pwrc);
	if (ret)
		goto out;
	ret = mt8377_rtc_osc_write(pwrc, 0x1a57);
	if (ret)
		goto out;
	ret = mt8377_rtc_osc_write(pwrc, 0x2b68);
	if (ret)
		goto out;
	value = enable ? con | MT8377_RTC_ABB_EN : con & ~MT8377_RTC_ABB_EN;
	ret = mt8377_rtc_osc_write(pwrc, value);
	if (ret)
		goto out;

	ret = mt6323_pwrc_write(pwrc, RTC_BBPU, RTC_BBPU_KEY | MT8377_RTC_RELOAD | bbpu);
	if (ret)
		goto out;
	ret = regmap_read(pwrc->regmap, MT8377_RTC_OSC32CON, &con);
	if (!ret && con != value)
		ret = -EIO;
out:
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	return ret;
}

static int mt8377_rtc_abb_prepare(struct clk_hw *hw)
{
	return mt8377_rtc_set_abb(container_of(hw, struct mt6323_pwrc, abb), true);
}

static void mt8377_rtc_abb_unprepare(struct clk_hw *hw)
{
	struct mt6323_pwrc *pwrc = container_of(hw, struct mt6323_pwrc, abb);
	int ret;

	ret = mt8377_rtc_set_abb(pwrc, false);
	if (ret)
		dev_err(pwrc->dev, "failed to disable ABB clock: %d\n", ret);
}

static int mt8377_rtc_abb_enabled(struct clk_hw *hw)
{
	struct mt6323_pwrc *pwrc = container_of(hw, struct mt6323_pwrc, abb);

	return mt8377_rtc_output(pwrc, MT8377_RTC_OSC32CON, MT8377_RTC_ABB_EN,
				  MT8377_RTC_ABB_EN);
}

static const struct clk_ops mt8377_rtc_abb_ops = {
	.prepare = mt8377_rtc_abb_prepare,
	.unprepare = mt8377_rtc_abb_unprepare,
	.is_prepared = mt8377_rtc_abb_enabled,
	.is_enabled = mt8377_rtc_abb_enabled,
	.recalc_rate = mt8377_rtc_clock_rate,
};

static int mt8377_rtc_register_clock(struct mt6323_pwrc *pwrc)
{
	struct clk_init_data init = {
		.name = "mt8377_rtc_32k",
		.ops = &mt8377_rtc_clock_ops,
		.flags = CLK_IGNORE_UNUSED,
	};
	struct clk_hw_onecell_data *data;
	struct device *dev = pwrc->dev;
	u32 cells;
	int ret;

	if (!IS_ENABLED(CONFIG_COMMON_CLK))
		return -EOPNOTSUPP;
	pwrc->clock.init = &init;
	ret = devm_clk_hw_register(pwrc->dev, &pwrc->clock);
	if (ret)
		return ret;
	ret = of_property_read_u32(dev->of_node, "#clock-cells", &cells);
	if (ret)
		return ret;
	if (!cells)
		return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pwrc->clock);
	if (cells != 1)
		return -EINVAL;

	data = devm_kzalloc(dev, struct_size(data, hws, CLK_MT8377_RTC_NR_CLK), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = CLK_MT8377_RTC_NR_CLK;
	data->hws[CLK_MT8377_RTC_GPIO] = &pwrc->clock;

	init.name = "mt8377_abb_32k";
	init.ops = &mt8377_rtc_abb_ops;
	pwrc->abb.init = &init;
	ret = devm_clk_hw_register(dev, &pwrc->abb);
	if (ret)
		return ret;
	data->hws[CLK_MT8377_RTC_ABB] = &pwrc->abb;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const unsigned int mt8377_rtc_time_regs[] = {
	MT8377_RTC_TC_SEC, MT8377_RTC_TC_MIN, MT8377_RTC_TC_HOUR,
	MT8377_RTC_TC_DOM, MT8377_RTC_TC_MONTH, MT8377_RTC_TC_YEAR,
};

static const unsigned int mt8377_rtc_alarm_regs[] = {
	MT8377_RTC_AL_SEC, MT8377_RTC_AL_MIN, MT8377_RTC_AL_HOUR,
	MT8377_RTC_AL_DOM, MT8377_RTC_AL_MONTH, MT8377_RTC_AL_YEAR,
};

static int mt8377_rtc_decode(const u16 *data, struct rtc_time *tm)
{
	int ret;

	tm->tm_sec = data[0];
	tm->tm_min = data[1];
	tm->tm_hour = data[2];
	tm->tm_mday = data[3];
	tm->tm_mon = data[4] - 1;
	tm->tm_year = data[5] + MT8377_RTC_BASE_YEAR - 1900;
	ret = rtc_valid_tm(tm);
	if (!ret)
		rtc_time64_to_tm(rtc_tm_to_time64(tm), tm);
	return ret;
}

static int mt8377_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	u16 data[ARRAY_SIZE(mt8377_rtc_time_regs)];
	unsigned int second;
	unsigned long flags;
	int ret, attempt;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	for (attempt = 0; attempt < 2; attempt++) {
		ret = regmap_multi_reg_read(pwrc->regmap, mt8377_rtc_time_regs,
					    data, ARRAY_SIZE(data));
		if (ret)
			break;
		ret = regmap_read(pwrc->regmap, MT8377_RTC_TC_SEC, &second);
		if (ret || second >= data[0])
			break;
		ret = -EAGAIN;
	}
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	if (ret)
		return ret;

	return mt8377_rtc_decode(data, tm);
}

static int mt8377_rtc_write_calendar(struct mt6323_pwrc *pwrc,
				     const unsigned int *regs, const struct rtc_time *tm)
{
	const unsigned int data[] = {
		tm->tm_sec, tm->tm_min, tm->tm_hour, tm->tm_mday,
		tm->tm_mon + 1, tm->tm_year + 1900 - MT8377_RTC_BASE_YEAR,
	};
	unsigned int i;
	int ret = 0;

	for (i = ARRAY_SIZE(data); !ret && i > 0; i--)
		ret = regmap_write(pwrc->regmap, regs[i - 1], data[i - 1]);
	return ret;
}

static int mt8377_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = mt8377_pwrc_unlock(pwrc);
	if (!ret)
		ret = mt8377_rtc_write_calendar(pwrc, mt8377_rtc_time_regs, tm);
	if (!ret)
		ret = mt8377_pwrc_wait(pwrc) ?: mt6323_pwrc_trigger(pwrc);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	return ret;
}

static int mt8377_rtc_alarm_enable(struct mt6323_pwrc *pwrc, bool enable)
{
	unsigned int irqen;
	int ret;

	ret = regmap_read(pwrc->regmap, MT8377_RTC_IRQ_EN, &irqen);
	if (ret)
		return ret;
	irqen &= ~RTC_IRQ_EN_ONESHOT_AL;
	if (enable)
		irqen |= RTC_IRQ_EN_ONESHOT_AL;
	return mt6323_pwrc_write(pwrc, MT8377_RTC_IRQ_EN, irqen);
}

static int mt8377_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	u16 data[ARRAY_SIZE(mt8377_rtc_alarm_regs)];
	unsigned int irqen;
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = regmap_multi_reg_read(pwrc->regmap, mt8377_rtc_alarm_regs,
				    data, ARRAY_SIZE(data));
	if (!ret)
		ret = regmap_read(pwrc->regmap, MT8377_RTC_IRQ_EN, &irqen);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	if (ret)
		return ret;

	alarm->enabled = !!(irqen & RTC_IRQ_EN_AL);
	return mt8377_rtc_decode(data, &alarm->time);
}

static int mt8377_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	unsigned int status;
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = mt8377_pwrc_unlock(pwrc);
	if (!ret)
		ret = mt8377_rtc_alarm_enable(pwrc, false);
	if (!ret)
		ret = regmap_read(pwrc->regmap, MT8377_RTC_IRQ_STA, &status);
	if (!ret)
		ret = mt8377_rtc_write_calendar(pwrc, mt8377_rtc_alarm_regs,
					       &alarm->time);
	if (!ret)
		ret = mt6323_pwrc_write(pwrc, MT8377_RTC_AL_MASK, RTC_AL_MASK_DOW);
	if (!ret && alarm->enabled)
		ret = mt8377_rtc_alarm_enable(pwrc, true);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	return ret;
}

static int mt8377_rtc_alarm_irq_enable(struct device *dev, unsigned int enable)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = mt8377_pwrc_unlock(pwrc);
	if (!ret)
		ret = mt8377_rtc_alarm_enable(pwrc, enable);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	return ret;
}

static irqreturn_t mt8377_rtc_irq(int irq, void *data)
{
	struct rtc_device *rtc = data;
	struct mt6323_pwrc *pwrc = dev_get_drvdata(rtc->dev.parent);
	unsigned long flags;
	unsigned int status;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = regmap_read(pwrc->regmap, MT8377_RTC_IRQ_STA, &status);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);
	if (ret || !status)
		return IRQ_NONE;
	if (status & RTC_IRQ_STA_AL)
		rtc_update_irq(rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops mt8377_rtc_ops = {
	.read_time = mt8377_rtc_read_time,
	.set_time = mt8377_rtc_set_time,
	.read_alarm = mt8377_rtc_read_alarm,
	.set_alarm = mt8377_rtc_set_alarm,
	.alarm_irq_enable = mt8377_rtc_alarm_irq_enable,
};

static int mt8377_rtc_register(struct mt6323_pwrc *pwrc)
{
	struct rtc_device *rtc;
	int irq, ret;

	irq = platform_get_irq_optional(to_platform_device(pwrc->dev), 0);
	if (irq < 0 && irq != -ENXIO)
		return irq;
	rtc = devm_rtc_allocate_device(pwrc->dev);
	if (IS_ERR(rtc))
		return PTR_ERR(rtc);
	rtc->ops = &mt8377_rtc_ops;
	rtc->range_min = 0;
	rtc->range_max = mktime64(MT8377_RTC_MAX_YEAR, 12, 31, 23, 59, 59);
	if (irq < 0) {
		clear_bit(RTC_FEATURE_ALARM, rtc->features);
	} else {
		ret = devm_request_irq(pwrc->dev, irq, mt8377_rtc_irq, 0,
				       dev_name(pwrc->dev), rtc);
		if (ret)
			return ret;
		ret = devm_device_init_wakeup(pwrc->dev);
		if (ret)
			return ret;
		pwrc->rtc_irq = irq;
	}
	return devm_rtc_register_device(rtc);
}

static int mt8377_rtc_alarm_active(struct mt6323_pwrc *pwrc)
{
	unsigned long flags;
	unsigned int irqen;
	int ret;

	raw_spin_lock_irqsave(&pwrc->lock, flags);
	ret = regmap_read(pwrc->regmap, MT8377_RTC_IRQ_EN, &irqen);
	raw_spin_unlock_irqrestore(&pwrc->lock, flags);

	return ret ?: !!(irqen & RTC_IRQ_EN_AL);
}

/*
 * The AP sleep controller derives its event mask from armed interrupts.
 * An idle RTC cannot wake it. Wait until alarmtimer has programmed any
 * pending wake alarms in the regular suspend phase, then arm the IRQ.
 */
static int mt8377_rtc_suspend_late(struct device *dev)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	int ret;

	if (!pwrc->rtc_irq || !device_may_wakeup(dev))
		return 0;
	if (pwrc->wake_armed)
		return -EBUSY;

	ret = mt8377_rtc_alarm_active(pwrc);
	if (ret <= 0)
		return ret;

	ret = enable_irq_wake(pwrc->rtc_irq);
	if (!ret)
		pwrc->wake_armed = true;

	return ret;
}

/*
 * The one-shot can expire between enable_irq_wake() and suspension of
 * the IRQ handler. In that case the wake IRQ may be armed with no alarm
 * behind it. Never read IRQ_STA here, as that acknowledges pending events.
 */
static int mt8377_rtc_suspend_noirq(struct device *dev)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	int ret;

	if (!pwrc->wake_armed)
		return 0;

	ret = mt8377_rtc_alarm_active(pwrc);
	if (ret < 0)
		return ret;

	return ret ? 0 : -ETIME;
}

static int mt8377_rtc_resume_early(struct device *dev)
{
	struct mt6323_pwrc *pwrc = dev_get_drvdata(dev);
	int ret;

	if (!pwrc->wake_armed)
		return 0;

	ret = disable_irq_wake(pwrc->rtc_irq);
	if (!ret)
		pwrc->wake_armed = false;

	return ret;
}

static const struct dev_pm_ops mt6323_pwrc_pm_ops = {
	.suspend_late = mt8377_rtc_suspend_late,
	.suspend_noirq = mt8377_rtc_suspend_noirq,
	.resume_early = mt8377_rtc_resume_early,
};

static int mt6323_pwrc_probe(struct platform_device *pdev)
{
	struct mt6323_pwrc *pwrc;
	int ret;

	pwrc = devm_kzalloc_obj(&pdev->dev, *pwrc);
	if (!pwrc)
		return -ENOMEM;

	pwrc->data = of_device_get_match_data(&pdev->dev);
	if (!pwrc->data)
		pwrc->data = &mt6323_pwrc_data;
	if (pwrc->data->mmio) {
		void __iomem *base;

		base = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(base))
			return PTR_ERR(base);
		pwrc->regmap = devm_regmap_init_mmio(&pdev->dev, base,
						     &mt8377_pwrc_regmap);
		if (IS_ERR(pwrc->regmap))
			return PTR_ERR(pwrc->regmap);
	} else {
		struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
		struct resource *res;

		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res)
			return -EINVAL;
		pwrc->base = res->start;
		pwrc->regmap = chip->regmap;
	}
	pwrc->dev = &pdev->dev;
	platform_set_drvdata(pdev, pwrc);
	raw_spin_lock_init(&pwrc->lock);
	if (pwrc->data->mmio && of_property_present(pdev->dev.of_node, "#clock-cells")) {
		ret = mt8377_rtc_register_clock(pwrc);
		if (ret)
			return dev_err_probe(pwrc->dev, ret, "failed to register RTC clock\n");
	}

	ret = devm_register_sys_off_handler(pwrc->dev,
					    SYS_OFF_MODE_POWER_OFF,
					    SYS_OFF_PRIO_DEFAULT,
					    mt6323_do_pwroff,
					    pwrc);
	if (ret)
		return dev_err_probe(pwrc->dev, ret, "failed to register power-off handler\n");

	if (IS_REACHABLE(CONFIG_RTC_CLASS) && pwrc->data->mmio) {
		ret = mt8377_rtc_register(pwrc);
		if (ret)
			dev_warn(pwrc->dev, "failed to register RTC: %d\n", ret);
	}

	return 0;
}

static const struct of_device_id mt6323_pwrc_dt_match[] = {
	{ .compatible = "mediatek,mt6323-pwrc", .data = &mt6323_pwrc_data },
	{ .compatible = "mediatek,mt8377-pwrc", .data = &mt8377_pwrc_data },
	{ .compatible = "mediatek,mt6577-pwrc", .data = &mt8377_pwrc_data },
	{},
};
MODULE_DEVICE_TABLE(of, mt6323_pwrc_dt_match);

static struct platform_driver mt6323_pwrc_driver = {
	.probe          = mt6323_pwrc_probe,
	.driver         = {
		.name   = "mt6323-pwrc",
		.of_match_table = mt6323_pwrc_dt_match,
		.pm = pm_sleep_ptr(&mt6323_pwrc_pm_ops),
	},
};

module_platform_driver(mt6323_pwrc_driver);

MODULE_DESCRIPTION("MediaTek RTC power-off driver");
MODULE_AUTHOR("Sean Wang <sean.wang@mediatek.com>");
