// SPDX-License-Identifier: GPL-2.0-only
/* Exercise eMMC card and host PM without registering the card disk. */
#include <kunit/test.h>
#include <kunit/static_stub.h>
#include <linux/bio.h>
#include <linux/crc32.h>
#include <linux/sizes.h>

static int mmc_pm_probe(struct mmc_card *card)
{
	struct device *dev = &card->dev;
	struct mmc_blk_data *md;
	int ret;

	if (!mmc_card_mmc(card) || mmc_card_is_removable(card->host) ||
	    mmc_host_is_spi(card->host) || card->ext_csd.rev < 2 ||
	    !mmc_card_blockaddr(card) || card->ext_csd.data_sector_size != 512 ||
	    card->ext_csd.sectors < 34 || card->host->cqe_enabled ||
	    (card->ext_csd.part_config & EXT_CSD_PART_CONFIG_ACC_MASK))
		return -ENODEV;

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	INIT_LIST_HEAD(&md->part);
	INIT_LIST_HEAD(&md->rpmbs);
	md->area_type = MMC_BLK_DATA_AREA_MAIN;
	md->parent = dev;
	md->read_only = 1;

	card->complete_wq = alloc_workqueue("mmc_complete",
					    WQ_MEM_RECLAIM | WQ_HIGHPRI | WQ_PERCPU, 0);
	if (!card->complete_wq)
		return -ENOMEM;

	md->disk = mmc_init_queue(&md->queue, card, 0);
	if (IS_ERR(md->disk)) {
		ret = PTR_ERR(md->disk);
		goto destroy;
	}
	md->queue.blkdata = md;
	md->disk->private_data = md;
	md->disk->flags |= GENHD_FL_NO_PART | GENHD_FL_HIDDEN;
	set_bit(GD_READ_ONLY, &md->disk->state);
	strscpy(md->disk->disk_name, "mmc-pm-test");
	set_capacity(md->disk, 34);
	dev_set_drvdata(dev, md);

	ret = pm_runtime_set_active(dev);
	if (ret)
		goto put;
	pm_runtime_set_autosuspend_delay(dev, 3000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	mmc_pm_volume_init(&md->volume, card, md->disk);
	return 0;

put:
	put_disk(md->disk);
	blk_mq_free_tag_set(&md->queue.tag_set);
destroy:
	destroy_workqueue(card->complete_wq);
	card->complete_wq = NULL;
	return ret;
}

static void mmc_pm_remove(struct mmc_card *card)
{
	struct mmc_blk_data *md = dev_get_drvdata(&card->dev);

	debugfs_remove(md->volume.cow_file);
	debugfs_remove(md->volume.file);
	/* The KUnit tests hold the device lock until synchronous I/O returns. */
	cancel_work_sync(&md->queue.recovery_work);
	destroy_workqueue(card->complete_wq);
	card->complete_wq = NULL;
	pm_runtime_disable(&card->dev);
	pm_runtime_dont_use_autosuspend(&card->dev);
	/* A disk that was never published exits its queue at put_disk(). */
	put_disk(md->disk);
	blk_mq_free_tag_set(&md->queue.tag_set);
}

static struct mmc_driver mmc_pm_driver = {
	.drv = {
		.name = "mmc_pm_test",
		.pm = pm_sleep_ptr(&mmc_blk_pm_ops),
	},
	.probe = mmc_pm_probe,
	.remove = mmc_pm_remove,
	.shutdown = mmc_blk_shutdown,
};
builtin_driver(mmc_pm_driver, mmc_register_driver);

struct mmc_pm_fault {
	struct mmc_data *target;
	bool injected;
};

int mmc_pm_test_dma_complete(struct mmc_data *data)
{
	KUNIT_STATIC_STUB_REDIRECT(mmc_pm_test_dma_complete, data);
	return 0;
}

#ifdef CONFIG_MMC_MT8377
static int mmc_pm_report_crc(struct mmc_data *data)
{
	struct mmc_pm_fault *fault = kunit_get_current_test()->priv;

	/* The static stub is scoped to this task. Match the exact read too. */
	if (data != fault->target || fault->injected || data->flags != MMC_DATA_READ ||
	    data->blk_addr != 1 || data->blocks != 1 || data->blksz != 512)
		return 0;

	fault->injected = true;
	return -EILSEQ;
}
#endif

/*
 * Use only user-area sectors 1..33. A single block and a four-entry
 * scatterlist exercise both command paths. Report CRCs, never contents.
 */
static int mmc_pm_read_blocks(struct mmc_card *card, bool multi, u8 *buf,
			      struct mmc_pm_fault *fault)
{
	struct scatterlist sg[4];
	struct mmc_command cmd = {
		.opcode = multi ? MMC_READ_MULTIPLE_BLOCK : MMC_READ_SINGLE_BLOCK,
		.arg = multi ? 2 : 1,
		.flags = MMC_RSP_R1 | MMC_CMD_ADTC,
	};
	struct mmc_command stop = {
		.opcode = MMC_STOP_TRANSMISSION,
		.flags = MMC_RSP_R1B | MMC_CMD_AC,
	};
	struct mmc_data data = {
		.blksz = 512,
		.blocks = multi ? 32 : 1,
		.blk_addr = cmd.arg,
		.flags = MMC_DATA_READ,
		.sg = sg,
		.sg_len = multi ? ARRAY_SIZE(sg) : 1,
	};
	struct mmc_request mrq = {
		.cmd = &cmd,
		.data = &data,
		.stop = multi ? &stop : NULL,
	};
	unsigned int len = data.blocks * data.blksz / data.sg_len;
	unsigned int i;

	sg_init_table(sg, data.sg_len);
	for (i = 0; i < data.sg_len; i++)
		sg_set_buf(&sg[i], buf + i * len, len);

	mmc_set_data_timeout(&data, card);
	if (fault)
		fault->target = &data;
	mmc_wait_for_req(card->host, &mrq);
	if (fault) {
		fault->target = NULL;
		if (!fault->injected || cmd.error || R1_STATUS(cmd.resp[0]) ||
		    data.error != -EILSEQ || data.bytes_xfered || memchr_inv(buf, 0xa5, 512))
			return -EIO;
		return 0;
	}
	if (cmd.error || data.error || stop.error)
		return cmd.error ?: data.error ?: stop.error;
	if (R1_STATUS(cmd.resp[0]) || R1_STATUS(stop.resp[0]) ||
	    data.bytes_xfered != data.blocks * data.blksz)
		return -EIO;
	return 0;
}

static int mmc_pm_check_reads(struct kunit *test, struct mmc_card *card, const u8 *ext_csd,
			      struct mmc_pm_fault *fault)
{
	struct mmc_host *host = card->host;
	u32 single, multi;
	u8 *buf;
	int ret;

	if (!mmc_card_blockaddr(card) || card->ext_csd.data_sector_size != 512 ||
	    card->ext_csd.sectors < 34 ||
	    (ext_csd[EXT_CSD_PART_CONFIG] & EXT_CSD_PART_CONFIG_ACC_MASK) ||
	    get_unaligned_le32(ext_csd + EXT_CSD_SEC_CNT) != card->ext_csd.sectors ||
	    host->max_segs < 4 || host->max_seg_size < SZ_4K || host->max_blk_count < 32 ||
	    host->max_blk_size < 512 || host->max_req_size < SZ_16K)
		return -EOPNOTSUPP;

	buf = kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (fault) {
		memset(buf, 0xa5, 512);
		ret = mmc_pm_read_blocks(card, false, buf, fault);
		if (ret)
			return ret;
		kunit_info(test, "injected=%d untouched=%u\n", -EILSEQ, 512);
	}
	ret = mmc_pm_read_blocks(card, false, buf, NULL);
	if (ret)
		return ret;
	single = crc32_le(~0, buf, 512) ^ ~0;
	ret = mmc_pm_read_blocks(card, true, buf, NULL);
	if (ret)
		return ret;
	multi = crc32_le(~0, buf, SZ_16K) ^ ~0;
	kunit_info(test, "single=%08x multi=%08x\n", single, multi);
	return 0;
}

static void mmc_pm_registers(struct kunit *test, bool read_blocks, struct mmc_pm_fault *fault)
{
	struct device *dev = driver_find_next_device(&mmc_pm_driver.drv, NULL);
	struct mmc_card *card;
	struct mmc_host *host;
	u8 *ext_csd = NULL;
	u32 status = 0;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, dev);
	device_lock(dev);
	ret = -ENODEV;
	if (dev->driver != &mmc_pm_driver.drv)
		goto out;

	card = mmc_dev_to_card(dev);
	host = card->host;
	/* Ordinary autosuspend does not always put the card to sleep. */
	kunit_info(test, "suspended=%d\n", !!mmc_card_suspended(card));
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto out;

	mmc_claim_host(host);
	ret = -EIO;
	if (!pm_runtime_active(mmc_dev(host)) || mmc_card_suspended(card))
		goto release;

	ret = mmc_get_ext_csd(card, &ext_csd);
	if (ret)
		goto release;
	if (read_blocks) {
		ret = mmc_pm_check_reads(test, card, ext_csd, fault);
		if (ret)
			goto release;
	}
	ret = mmc_send_status(card, &status);
	if (ret)
		goto release;

	KUNIT_EXPECT_TRUE(test, mmc_ready_for_data(status));
	KUNIT_EXPECT_EQ(test, R1_STATUS(status), 0);
	KUNIT_EXPECT_EQ(test, ext_csd[EXT_CSD_REV], card->ext_csd.rev);
	KUNIT_EXPECT_EQ(test, ext_csd[EXT_CSD_CARD_TYPE], card->ext_csd.raw_card_type);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ext_csd + EXT_CSD_SEC_CNT),
			card->ext_csd.sectors);
	kunit_info(test, "host=%s controller=%s rate=%u width=%u timing=%u\n",
		   mmc_hostname(host), dev_name(mmc_dev(host)), host->actual_clock,
		   host->ios.bus_width, host->ios.timing);
	kunit_info(test, "rev=%u type=%#x status=%#x\n", ext_csd[EXT_CSD_REV],
		   ext_csd[EXT_CSD_CARD_TYPE], status);
release:
	kfree(ext_csd);
	mmc_release_host(host);
	pm_runtime_put_autosuspend(dev);
out:
	device_unlock(dev);
	put_device(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void mmc_pm_ext_csd(struct kunit *test)
{
	mmc_pm_registers(test, false, NULL);
}

static void mmc_pm_read(struct kunit *test)
{
	mmc_pm_registers(test, true, NULL);
}

#ifdef CONFIG_MMC_MT8377
static void mmc_pm_fallback(struct kunit *test)
{
	struct mmc_pm_fault fault = {};

	test->priv = &fault;
	kunit_activate_static_stub(test, mmc_pm_test_dma_complete, mmc_pm_report_crc);
	mmc_pm_registers(test, true, &fault);
	kunit_deactivate_static_stub(test, mmc_pm_test_dma_complete);
	test->priv = NULL;
	KUNIT_EXPECT_TRUE(test, fault.injected);
}

static struct kunit_case mmc_pm_fallback_cases[] = {
	KUNIT_CASE(mmc_pm_fallback),
	{}
};

static struct kunit_suite mmc_pm_fallback_suite = {
	.name = "mmc-pm-fallback",
	.test_cases = mmc_pm_fallback_cases,
};

kunit_test_suite(mmc_pm_fallback_suite);
#endif

/* Let the first request acquire the card and trigger lazy initialization. */
static void mmc_pm_queue_read(struct kunit *test)
{
	struct mmc_blk_data *md;
	struct block_device *bdev;
	struct mmc_host *host;
	struct mmc_card *card;
	struct device *dev;
	u32 single, multi;
	u8 *buf;
	int ret;

	buf = kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	dev = driver_find_next_device(&mmc_pm_driver.drv, NULL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	device_lock(dev);
	ret = -ENODEV;
	if (dev->driver != &mmc_pm_driver.drv)
		goto out;

	card = mmc_dev_to_card(dev);
	host = card->host;
	md = dev_get_drvdata(dev);
	bdev = md->disk->part0;
	ret = -EIO;
	if (!bdev_read_only(bdev) || bdev->bd_dev || test_bit(GD_ADDED, &md->disk->state) ||
	    get_capacity(md->disk) != 34 || blk_queue_quiesced(md->queue.queue) ||
	    host->max_blk_count < 32 || host->max_req_size < SZ_16K)
		goto out;

	kunit_info(test, "suspended=%d\n", !!mmc_card_suspended(card));
	ret = bdev_rw_virt(bdev, 1, buf, 512, REQ_OP_READ);
	if (ret)
		goto out;
	single = crc32_le(~0, buf, 512) ^ ~0;
	ret = bdev_rw_virt(bdev, 2, buf, SZ_16K, REQ_OP_READ);
	if (ret)
		goto out;
	multi = crc32_le(~0, buf, SZ_16K) ^ ~0;
	kunit_info(test, "single=%08x multi=%08x\n", single, multi);
	kunit_info(test, "host=%s controller=%s rate=%u width=%u timing=%u\n",
		   mmc_hostname(host), dev_name(mmc_dev(host)), host->actual_clock,
		   host->ios.bus_width, host->ios.timing);
	KUNIT_EXPECT_FALSE(test, mmc_card_suspended(card));
	KUNIT_EXPECT_TRUE(test, pm_runtime_active(mmc_dev(host)));
out:
	device_unlock(dev);
	put_device(dev);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static struct kunit_case mmc_pm_queue_cases[] = {
	KUNIT_CASE(mmc_pm_queue_read),
	{}
};

static struct kunit_suite mmc_pm_queue_suite = {
	.name = "mmc-pm-queue",
	.test_cases = mmc_pm_queue_cases,
};

static struct kunit_case mmc_pm_cases[] = {
	KUNIT_CASE(mmc_pm_ext_csd),
	{}
};

static struct kunit_suite mmc_pm_suite = {
	.name = "mmc-pm",
	.test_cases = mmc_pm_cases,
};

static struct kunit_case mmc_pm_read_cases[] = {
	KUNIT_CASE(mmc_pm_read),
	{}
};

static struct kunit_suite mmc_pm_read_suite = {
	.name = "mmc-pm-read",
	.test_cases = mmc_pm_read_cases,
};

kunit_test_suites(&mmc_pm_suite, &mmc_pm_read_suite, &mmc_pm_queue_suite);
