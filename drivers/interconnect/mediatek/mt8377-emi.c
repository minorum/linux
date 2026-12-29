// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT8377 AXI masters, SMI and external memory interface */
#include <dt-bindings/interconnect/mediatek,mt8377.h>
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/interconnect-provider.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>

#include <soc/mediatek/mt8377-bus.h>
#include <soc/mediatek/smi.h>

#define EMI_CONA		0
#define EMI_CONA_DW32		BIT(1)
#define EMI_ARB_SOFT		BIT(14)
#define EMI_ARB_FILTER		BIT(12)
#define EMI_ARB_BW		GENMASK(5, 0)
#define EMI_ARB_RD_LATENCY	GENMASK(23, 16)
#define EMI_ARB_WR_LATENCY	GENMASK(31, 24)
#define EMI_ARB_LATENCY(wr, rd)	((wr) << 24 | (rd) << 16)
#define EMI_ARBI		0x140
/*
 * Arbitration weights, higher wins: urgent (ULTRA), expired (AGE) and nearly
 * expired (URGENT) requests, then masters within their share (LIMIT), page
 * hits and hidden or distant page misses. Zero ignores all of these.
 */
#define EMI_ARBI_PRIORITY	(8 << 0 | 8 << 4 | 4 << 8 | 2 << 12 | 1 << 16 | 8 << 20 | 1 << 24)

static const struct {
	const char *name;
	int link;
} mt8377_nodes[] = {
	[MT8377_MASTER_CPU] = { "cpu-axi", MT8377_EMI },
	[MT8377_MASTER_PERI] = { "peri-axi", MT8377_EMI },
	[MT8377_MASTER_MD_MCU] = { "md-mcu-axi", MT8377_EMI },
	[MT8377_MASTER_MD_DSP] = { "md-dsp-axi", MT8377_EMI },
	[MT8377_MASTER_MD_DMA] = { "md-dma-axi", MT8377_EMI },
	[MT8377_MASTER_LARB0] = { "larb0", MT8377_SMI },
	[MT8377_MASTER_LARB1] = { "larb1", MT8377_SMI },
	[MT8377_MASTER_LARB2] = { "larb2", MT8377_SMI },
	[MT8377_MASTER_LARB3] = { "larb3", MT8377_SMI },
	[MT8377_SMI] = { "smi", MT8377_MASTER_MM },
	[MT8377_MASTER_MM] = { "mm-axi", MT8377_EMI },
	[MT8377_EMI] = { "emi", MT8377_DRAM },
	[MT8377_DRAM] = { "dram", -1 },
};

struct mt8377_emi {
	struct icc_provider provider;
	struct dev_pm_qos_request min_freq;
	struct mt8377_pmu *pmu;
	struct device *smi;
	struct clk *axi;
	void __iomem *base;
	unsigned long max_khz;
	bool axi_held;
	u32 cona;
	struct mutex arb_lock; /* Serialize ICC changes with system sleep. */
	u32 initial_arb[EMI_NR_MASTERS];
	u32 arb[EMI_NR_MASTERS];
};

static int mt8377_aggregate(struct icc_node *node, u32 tag, u32 avg, u32 peak,
			    u32 *agg_avg, u32 *agg_peak)
{
	if (check_add_overflow(*agg_avg, avg, agg_avg))
		*agg_avg = U32_MAX;
	*agg_peak = max(*agg_peak, peak);
	return 0;
}

static int mt8377_get_bw(struct icc_node *node, u32 *avg, u32 *peak)
{
	/* Hardware priority thresholds are not outstanding ICC reservations. */
	*avg = 0;
	*peak = 0;
	return 0;
}

/* EMI_ARBB contains additional CPU latency fields, not another master. */
static const u8 mt8377_master_node[EMI_NR_MASTERS] = {
	[0] = MT8377_MASTER_CPU,
	[2] = MT8377_MASTER_PERI,
	[3] = MT8377_MASTER_MD_MCU,
	[4] = MT8377_MASTER_MD_DSP,
	[5] = MT8377_MASTER_MD_DMA,
	[6] = MT8377_MASTER_MM,
};

/*
 * A request turns urgent after 4 * n + 3 cycles. The reset value of zero
 * makes every CPU and multimedia request urgent on arrival, which defeats
 * the arbiter and starves scanout while the GPU reads small bursts.
 */
static const u32 mt8377_latency[EMI_NR_MASTERS] = {
	[0] = EMI_ARB_LATENCY(0x80U, 0x08U),	/* CPU: 515 write, 35 read */
	[6] = EMI_ARB_LATENCY(0x40U, 0x40U),	/* MM: 259 both ways */
};

/* The bandwidth and latency fields share one word. Zero @bw drops the filter. */
static int mt8377_emi_filter(struct mt8377_emi *emi, unsigned int id, u32 bw)
{
	u32 value = emi->initial_arb[id];
	u64 capacity = (u64)emi->max_khz * EMI_BYTES_PER_CYCLE;
	void __iomem *reg = emi->base + EMI_ARB(id);
	u32 grants;
	int ret;

	if (emi->axi)
		capacity = min(capacity, (u64)(clk_get_rate(emi->axi) / 500) * EMI_BYTES_PER_CYCLE);
	if (bw > capacity)
		return -ERANGE;

	if (mt8377_latency[id])
		value = (value & ~(EMI_ARB_RD_LATENCY | EMI_ARB_WR_LATENCY)) | mt8377_latency[id];

	/* Leave hard limits, disabled accounting and other filter owners alone. */
	if (bw) {
		if (!(value & EMI_ARB_SOFT) || (value & (EMI_ARB_BW_DISABLE | EMI_ARB_FILTER)))
			return -EBUSY;

		/* Round up in 1/64 shares. Full bandwidth needs no filter. */
		grants = DIV64_U64_ROUND_UP((u64)bw * 64, capacity);
		if (grants <= EMI_ARB_BW)
			value = (value & ~EMI_ARB_BW) | EMI_ARB_FILTER | grants;
	}

	guard(mutex)(&emi->arb_lock);
	ret = mt8377_write_filter(reg, emi->arb[id], value);
	if (!ret)
		emi->arb[id] = value;
	return ret;
}

static int mt8377_set_bw(struct icc_node *src, struct icc_node *dst)
{
	struct mt8377_emi *emi = container_of(dst->provider, struct mt8377_emi, provider);
	struct icc_onecell_data *data = dst->provider->data;
	struct icc_node *dram = data->nodes[MT8377_DRAM];
	struct icc_node *smi = data->nodes[MT8377_SMI];
	unsigned int i;
	u32 khz;
	int ret;

	/*
	 * The core aggregates the whole path before programming the first
	 * link. Reject a DDR overcommit before changing a master filter.
	 * kB/s to kHz, two transfers per cycle on the 32-bit DDR interface.
	 */
	if (!dram)
		return -ENODEV;
	khz = DIV_ROUND_UP_ULL(max(dram->avg_bw, dram->peak_bw), EMI_BYTES_PER_CYCLE);
	if (khz > emi->max_khz)
		return -ERANGE;

	/*
	 * Hold the shared clock before the first link is programmed, until
	 * the last link has been cleared. The ICC core serializes paths and
	 * reapplies the previous aggregate on failure. CK runs at 2 * AXI.
	 * Never promise bandwidth that needs an in-flight DDR change.
	 */
	if (emi->axi && khz) {
		if (!emi->axi_held) {
			ret = clk_rate_exclusive_get(emi->axi);
			if (ret)
				return ret;
			emi->axi_held = true;
		}
		if (khz > clk_get_rate(emi->axi) / 500)
			return -ERANGE;
	}

	if (emi->smi && (dst == smi || src == smi)) {
		unsigned long rate = clk_get_rate(emi->axi);
		u64 total = (u64)max(smi->avg_bw, smi->peak_bw) * 1000;

		/*
		 * All four LARBs share one AXI output. Check its capacity but
		 * leave the per-LARB limiters off: they lower the priority of
		 * a LARB above its share, so a vote would throttle its owner
		 * in favour of every LARB without one.
		 */
		return total > (u64)rate * MT8377_SMI_AXI_BYTES ? -ERANGE : 0;
	}
	if (dst == data->nodes[MT8377_EMI]) {
		for (i = 0; i < EMI_NR_MASTERS; i++)
			if ((EMI_MST_ALL & BIT(i)) && src == data->nodes[mt8377_master_node[i]])
				return mt8377_emi_filter(emi, i, max(src->avg_bw, src->peak_bw));
	}
	if (dst != dram)
		return 0;

	ret = dev_pm_qos_update_request(&emi->min_freq, khz);
	if (ret >= 0 && !khz && emi->axi_held) {
		clk_rate_exclusive_put(emi->axi);
		emi->axi_held = false;
	}
	return ret < 0 ? ret : 0;
}

static int mt8377_emi_check(struct device *dev, bool resume)
{
	struct mt8377_emi *emi = dev_get_drvdata(dev);
	unsigned long missing = 0;
	int i;

	if (emi->cona != readl(emi->base + EMI_CONA))
		return dev_err_probe(dev, -EIO, "DRAM geometry changed\n");

	guard(mutex)(&emi->arb_lock);
	for (i = 0; i < EMI_NR_MASTERS; i++) {
		u32 hw;

		if (!(EMI_MST_ALL & BIT(i)))
			continue;
		hw = readl(emi->base + EMI_ARB(i));
		if (hw == emi->arb[i])
			continue;
		/* Only reinstate a Linux grant over its original, unfiltered word. */
		if (!resume || hw != emi->initial_arb[i])
			return dev_err_probe(dev, -EIO, "EMI master %u policy changed\n", i);
		missing |= BIT(i);
	}

	return mt8377_restore_filters(emi->base + EMI_ARB(0), EMI_ARB(1) - EMI_ARB(0),
				       missing, emi->initial_arb, emi->arb);
}

static int mt8377_emi_set_priority(struct mt8377_emi *emi)
{
	writel(EMI_ARBI_PRIORITY, emi->base + EMI_ARBI);
	return readl(emi->base + EMI_ARBI) == EMI_ARBI_PRIORITY ? 0 : -EIO;
}

static int mt8377_emi_suspend(struct device *dev)
{
	struct mt8377_emi *emi = dev_get_drvdata(dev);
	int ret;

	ret = mt8377_emi_check(dev, false);
	if (ret)
		return ret;
	mt8377_pmu_suspend(emi->pmu);
	return 0;
}

static int mt8377_emi_resume(struct device *dev)
{
	struct mt8377_emi *emi = dev_get_drvdata(dev);
	int ret;

	ret = mt8377_emi_check(dev, true);
	if (ret)
		return ret;
	ret = mt8377_emi_set_priority(emi);
	if (ret)
		return ret;
	return mt8377_pmu_resume(emi->pmu);
}

#ifdef CONFIG_PM_SLEEP_DEBUG
static int mt8377_emi_suspend_noirq(struct device *dev)
{
	struct mt8377_emi *emi = dev_get_drvdata(dev);

	mt8377_emi_pmu_sleep(emi->pmu, true);
	return 0;
}

static int mt8377_emi_resume_noirq(struct device *dev)
{
	struct mt8377_emi *emi = dev_get_drvdata(dev);

	mt8377_emi_pmu_sleep(emi->pmu, false);
	return 0;
}
#endif

static const struct dev_pm_ops mt8377_emi_pm = {
	SYSTEM_SLEEP_PM_OPS(mt8377_emi_suspend, mt8377_emi_resume)
#ifdef CONFIG_PM_SLEEP_DEBUG
	.suspend_noirq = mt8377_emi_suspend_noirq,
	.resume_noirq = mt8377_emi_resume_noirq,
#endif
};

static void mt8377_emi_release_axi(void *data)
{
	struct mt8377_emi *emi = data;

	if (emi->axi_held)
		clk_rate_exclusive_put(emi->axi);
}

static int mt8377_emi_link_smi(struct device *dev, struct mt8377_emi *emi)
{
	struct device_node *np;
	struct platform_device *pdev;
	int ret = 0;

	if (!of_property_present(dev->of_node, "mediatek,smi"))
		return 0;

	emi->axi = devm_clk_get_enabled(dev, "axi");
	if (IS_ERR(emi->axi))
		return PTR_ERR(emi->axi);
	ret = devm_add_action_or_reset(dev, mt8377_emi_release_axi, emi);
	if (ret)
		return ret;
	if (!clk_get_rate(emi->axi))
		return -EINVAL;

	np = of_parse_phandle(dev->of_node, "mediatek,smi", 0);
	if (!of_device_is_compatible(np, "mediatek,mt8377-smi-common")) {
		of_node_put(np);
		return -EINVAL;
	}
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	if (!device_is_bound(&pdev->dev))
		ret = -EPROBE_DEFER;
	else if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = -EINVAL;
	else
		emi->smi = &pdev->dev;
	put_device(&pdev->dev);
	return ret;
}

static int mt8377_emi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct icc_onecell_data *data;
	struct mt8377_emi *emi;
	struct devfreq *dram;
	void __iomem *dram_base;
	struct clk *dram_clk = NULL;
	int i, ret;

	dram = devfreq_get_devfreq_by_phandle(dev, "mediatek,dramc", 0);
	if (IS_ERR(dram))
		return dev_err_probe(dev, PTR_ERR(dram) == -ENODEV ? -EPROBE_DEFER :
				     PTR_ERR(dram), "missing DRAM controller\n");
	if (!device_link_add(dev, dram->dev.parent, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;

	emi = devm_kzalloc(dev, sizeof(*emi), GFP_KERNEL);
	data = devm_kzalloc(dev, struct_size(data, nodes, ARRAY_SIZE(mt8377_nodes)), GFP_KERNEL);
	if (!emi || !data)
		return -ENOMEM;
	platform_set_drvdata(pdev, emi);
	emi->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(emi->base))
		return PTR_ERR(emi->base);

	mutex_init(&emi->arb_lock);
	emi->cona = readl(emi->base + EMI_CONA);
	if (!(emi->cona & EMI_CONA_DW32))
		return dev_err_probe(dev, -EINVAL, "unsupported EMI width\n");
	for (i = 0; i < EMI_NR_MASTERS; i++)
		if (EMI_MST_ALL & BIT(i))
			emi->arb[i] = readl(emi->base + EMI_ARB(i));
	memcpy(emi->initial_arb, emi->arb, sizeof(emi->arb));

	ret = mt8377_emi_link_smi(dev, emi);
	if (ret)
		return dev_err_probe(dev, ret, "SMI bandwidth control unavailable\n");

	emi->max_khz = dram->scaling_max_freq / 1000;
	for (i = 0; i < EMI_NR_MASTERS; i++) {
		if (!mt8377_latency[i])
			continue;
		ret = mt8377_emi_filter(emi, i, 0);
		if (ret)
			return dev_err_probe(dev, ret, "cannot set EMI master %d latency\n", i);
	}
	ret = mt8377_emi_set_priority(emi);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set EMI priorities\n");
	ret = dev_pm_qos_add_request(dram->dev.parent, &emi->min_freq,
				     DEV_PM_QOS_MIN_FREQUENCY, 0);
	if (ret < 0)
		return ret;

	data->num_nodes = ARRAY_SIZE(mt8377_nodes);
	emi->provider.dev = dev;
	emi->provider.aggregate = mt8377_aggregate;
	emi->provider.get_bw = mt8377_get_bw;
	emi->provider.set = mt8377_set_bw;
	emi->provider.xlate = of_icc_xlate_onecell;
	emi->provider.data = data;
	icc_provider_init(&emi->provider);

	for (i = 0; i < data->num_nodes; i++) {
		struct icc_node *node = icc_node_create_dyn();

		if (IS_ERR(node)) {
			ret = PTR_ERR(node);
			goto remove_nodes;
		}
		ret = icc_node_set_name(node, &emi->provider, mt8377_nodes[i].name);
		if (ret) {
			icc_node_destroy(node->id);
			goto remove_nodes;
		}
		data->nodes[i] = node;
		icc_node_add(node, &emi->provider);
	}

	for (i = 0; i < data->num_nodes; i++) {
		int link = mt8377_nodes[i].link;

		if (link < 0)
			continue;
		ret = icc_link_nodes(data->nodes[i], &data->nodes[link]);
		if (ret)
			goto remove_nodes;
	}
	ret = icc_provider_register(&emi->provider);
	if (ret)
		goto remove_nodes;

	/* Monitoring is optional, a busy counter bank must not block scanout. */
	dram_base = mt8377_dramc_pmu_base(dram->dev.parent, &dram_clk);
	emi->pmu = mt8377_emi_pmu_register(dev, emi->base, dram_base, dram_clk);
	if (IS_ERR(emi->pmu)) {
		dev_warn(dev, "EMI monitor unavailable: %pe\n", emi->pmu);
		emi->pmu = NULL;
	}

	return 0;

remove_nodes:
	icc_nodes_remove(&emi->provider);
	dev_pm_qos_remove_request(&emi->min_freq);
	return ret;
}

static const struct of_device_id mt8377_emi_of_match[] = {
	{ .compatible = "mediatek,mt8377-emi" },
	{}
};

static struct platform_driver mt8377_emi_driver = {
	.probe = mt8377_emi_probe,
	.driver = {
		.name = "mt8377-emi",
		.of_match_table = mt8377_emi_of_match,
		.sync_state = icc_sync_state,
		.pm = pm_sleep_ptr(&mt8377_emi_pm),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt8377_emi_driver);
