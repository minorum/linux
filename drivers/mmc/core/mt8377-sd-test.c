// SPDX-License-Identifier: GPL-2.0-only
/* Manual, one-shot removable SD read comparison without mmcblk. */
#include <kunit/test.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>

#include "card.h"
#include "core.h"

#define SLOT_SECTORS	8
#define SECTOR_BYTES	512

static bool armed;
module_param(armed, bool, 0600);
static atomic_t attempted = ATOMIC_INIT(0);

static int mt8377_sd_transfer(struct mmc_card *card, u8 *buf,
			      unsigned int sector, unsigned int blocks)
{
	struct scatterlist sg;
	struct mmc_command cmd = {
		.opcode = blocks > 1 ? MMC_READ_MULTIPLE_BLOCK : MMC_READ_SINGLE_BLOCK,
		.arg = mmc_card_blockaddr(card) ? sector : sector * SECTOR_BYTES,
		.flags = MMC_RSP_R1 | MMC_CMD_ADTC,
	};
	struct mmc_command stop = {
		.opcode = MMC_STOP_TRANSMISSION,
		.flags = MMC_RSP_R1B | MMC_CMD_AC,
	};
	struct mmc_data data = {
		.blksz = SECTOR_BYTES,
		.blocks = blocks,
		.blk_addr = sector,
		.flags = MMC_DATA_READ,
		.sg = &sg,
		.sg_len = 1,
	};
	struct mmc_request mrq = {
		.cmd = &cmd,
		.data = &data,
		.stop = blocks > 1 ? &stop : NULL,
	};

	sg_init_one(&sg, buf, data.blksz * data.blocks);
	mmc_set_data_timeout(&data, card);
	mmc_wait_for_req(card->host, &mrq);
	if (cmd.error || data.error || stop.error)
		return cmd.error ?: data.error ?: stop.error;
	if (R1_STATUS(cmd.resp[0]) || R1_STATUS(stop.resp[0]) ||
	    data.bytes_xfered != data.blksz * data.blocks)
		return -EIO;

	return 0;
}

static int mt8377_sd_compare(struct kunit *test, struct mmc_host *host)
{
	const unsigned int len = SLOT_SECTORS * SECTOR_BYTES;
	struct mmc_card *card = host->card;
	u8 *single, *multi;
	unsigned int i;
	u32 status;
	int ret;

	if (!card || !mmc_card_sd(card) || mmc_card_removed(card) ||
	    !mmc_card_is_removable(host) || !host->ops->get_ro ||
	    host->ops->get_ro(host) != 1 || !pm_runtime_active(mmc_dev(host)) ||
	    card->csd.capacity < SLOT_SECTORS || host->ios.timing != MMC_TIMING_LEGACY ||
	    host->ios.signal_voltage != MMC_SIGNAL_VOLTAGE_330)
		return -ENODEV;

	single = kunit_kmalloc(test, len, GFP_KERNEL);
	multi = kunit_kmalloc(test, len, GFP_KERNEL);
	if (!single || !multi)
		return -ENOMEM;
	memset(single, 0x5a, len);
	memset(multi, 0xa5, len);

	ret = mmc_set_blocklen(card, SECTOR_BYTES);
	if (ret)
		return ret;

	kunit_info(test, "controller=%s type=SD width=%u hz=%u ro=1\n",
		   dev_name(mmc_dev(host)), 1U << host->ios.bus_width, host->actual_clock);
	for (i = 0; i < SLOT_SECTORS; i++) {
		ret = mt8377_sd_transfer(card, single + i * SECTOR_BYTES, i, 1);
		if (ret)
			return ret;
	}

	ret = mt8377_sd_transfer(card, multi, 0, SLOT_SECTORS);
	if (ret)
		return ret;
	if (memcmp(single, multi, len) || !memchr_inv(single, single[0], len))
		return -EILSEQ;

	ret = mmc_send_status(card, &status);
	if (ret)
		return ret;
	if (!mmc_ready_for_data(status) || R1_STATUS(status))
		return -EIO;

	kunit_info(test, "singles=%u multi=1 bytes=%u match=1 varied=1 ready=1\n",
		   SLOT_SECTORS, len);
	memzero_explicit(single, len);
	memzero_explicit(multi, len);
	return 0;
}

static int mt8377_sd_check(struct kunit *test, struct device_node *slot)
{
	struct platform_device *pdev __free(platform_device_put) =
		of_find_device_by_node(slot);
	struct mmc_host *host;
	int ret;

	if (!pdev)
		return -ENODEV;
	device_lock(&pdev->dev);
	host = platform_get_drvdata(pdev);
	if (!device_is_bound(&pdev->dev) || !host) {
		device_unlock(&pdev->dev);
		return -ENXIO;
	}

	flush_delayed_work(&host->detect);
	mmc_claim_host(host);
	ret = mt8377_sd_compare(test, host);
	mmc_release_host(host);
	device_unlock(&pdev->dev);
	return ret;
}

static void mt8377_sd_read(struct kunit *test)
{
	struct device_node *emmc __free(device_node) = of_find_node_by_path("/soc/mmc@c1220000");
	struct device_node *slot __free(device_node) = of_find_node_by_path("/soc/mmc@c1230000");
	struct of_changeset changes;
	int ret, restore;

	if (!READ_ONCE(armed))
		kunit_skip(test, "manual slot test");
	WRITE_ONCE(armed, false);
	KUNIT_ASSERT_EQ(test, atomic_xchg(&attempted, 1), 0);
	KUNIT_ASSERT_TRUE(test, of_machine_is_compatible("modecom,freetab8001"));
	KUNIT_ASSERT_NOT_NULL(test, emmc);
	KUNIT_ASSERT_NOT_NULL(test, slot);
	KUNIT_ASSERT_FALSE(test, of_device_is_available(emmc));
	KUNIT_ASSERT_FALSE(test, of_node_check_flag(emmc, OF_POPULATED));
	KUNIT_ASSERT_FALSE(test, of_device_is_available(slot));
	KUNIT_ASSERT_FALSE(test, of_node_check_flag(slot, OF_POPULATED));
	KUNIT_ASSERT_TRUE(test, of_device_is_compatible(slot, "mediatek,mt8377-mmc"));
	KUNIT_ASSERT_TRUE(test, of_property_read_bool(slot, "no-sdio"));
	KUNIT_ASSERT_TRUE(test, of_property_read_bool(slot, "no-mmc"));
	KUNIT_ASSERT_FALSE(test, of_property_read_bool(slot, "non-removable"));

	of_changeset_init(&changes);
	ret = of_changeset_update_prop_string(&changes, slot, "status", "okay");
	if (!ret)
		ret = of_changeset_apply(&changes);
	if (!ret)
		ret = mt8377_sd_check(test, slot);
	if (of_device_is_available(slot)) {
		restore = of_changeset_revert(&changes);
		KUNIT_EXPECT_EQ(test, restore, 0);
	}
	of_changeset_destroy(&changes);
	KUNIT_EXPECT_FALSE(test, of_device_is_available(slot));
	KUNIT_EXPECT_FALSE(test, of_node_check_flag(slot, OF_POPULATED));
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case mt8377_sd_cases[] = {
	KUNIT_CASE(mt8377_sd_read),
	{}
};

static struct kunit_suite mt8377_sd_suite = {
	.name = "mt8377-sd",
	.test_cases = mt8377_sd_cases,
};
kunit_test_suite(mt8377_sd_suite);
