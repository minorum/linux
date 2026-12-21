// SPDX-License-Identifier: GPL-2.0-only
/* Temporary filesystem fixtures above the private read-only MMC PM queue. */
#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/debugfs.h>
#include <linux/hashtable.h>
#include <linux/highmem.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/property.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <trace/events/mmc.h>

#include "card.h"
#include "mmc_pm_volume.h"

/*
 * Only the temporary upper disk accepts writes. Keep the entire RAM store
 * private to one open control file, including across unmount and remount.
 * Allocate once so neither writeback nor read completion needs memory.
 */
#define MMC_PM_MAX_SECTORS	(SZ_16M >> SECTOR_SHIFT)

struct mmc_pm_sector {
	struct hlist_node node;
	u32 sector;
	char data[SECTOR_SIZE];
};

struct mmc_pm_cow {
	spinlock_t lock;
	DECLARE_HASHTABLE(map, 10);
	u32 used, writes, hits;
	struct mmc_pm_sector sectors[];
};

static bool mmc_pm_copy_sector(struct mmc_pm_cow *cow, u32 index, bool write,
			       struct page *page, unsigned int offset)
{
	struct mmc_pm_sector *slot;

	guard(spinlock_irqsave)(&cow->lock);
	hash_for_each_possible(cow->map, slot, node, index)
		if (slot->sector == index)
			goto found;
	if (!write)
		return true;
	if (cow->used == MMC_PM_MAX_SECTORS)
		return false;
	slot = &cow->sectors[cow->used++];
	slot->sector = index;
	hash_add(cow->map, &slot->node, index);
found:
	if (write) {
		memcpy_from_page(slot->data, page, offset, SECTOR_SIZE);
		cow->writes++;
	} else {
		memcpy_to_page(page, offset, slot->data, SECTOR_SIZE);
		cow->hits++;
	}
	return true;
}

static bool mmc_pm_copy_bio(struct mmc_pm_cow *cow, struct bio *bio, bool write)
{
	struct bvec_iter iter;
	struct bio_vec bv;
	u32 index = bio->bi_iter.bi_sector;

	bio_for_each_segment(bv, bio, iter) {
		if (!IS_ALIGNED(bv.bv_len, SECTOR_SIZE))
			return false;
		for (unsigned int i = 0; i < bv.bv_len; i += SECTOR_SIZE)
			if (!mmc_pm_copy_sector(cow, index++, write, bv.bv_page, bv.bv_offset + i))
				return false;
	}
	return index - bio->bi_iter.bi_sector == bio_sectors(bio);
}

struct mmc_pm_session {
	struct mmc_pm_cow *cow;
	struct mmc_pm_volume *volume;
	struct gendisk *disk;
	struct pid *owner;
	struct bio_set bios;
	struct completion drained;
	refcount_t pending;
	atomic_t sectors, wire, failures, wire_writes, prefetch;
};

/* The expected values come from the installed kernel, outside this boot. */
static bool mmc_pm_check_gpt(struct mmc_pm_volume *v, const u8 *buf, bool header)
{
	if (header)
		return (crc32_le(~0, buf, 512) ^ ~0) == v->header_crc &&
		       !memcmp(buf, "EFI PART", 8) &&
		       get_unaligned_le32(buf + 12) == 92 &&
		       get_unaligned_le64(buf + 24) == 1 &&
		       get_unaligned_le64(buf + 40) <= v->first &&
		       get_unaligned_le64(buf + 48) >= v->end - 1 &&
		       get_unaligned_le64(buf + 72) == 2 &&
		       get_unaligned_le32(buf + 80) == 128 &&
		       get_unaligned_le32(buf + 84) == 128 &&
		       get_unaligned_le32(buf + 88) == v->entries_crc;

	/* Two nonempty partitions only, in disk order, without overlap. */
	return (crc32_le(~0, buf, SZ_16K) ^ ~0) == v->entries_crc &&
	       memchr_inv(buf, 0, 16) && memchr_inv(buf + 128, 0, 16) &&
	       get_unaligned_le64(buf + 32) >= 34 &&
	       get_unaligned_le64(buf + 32) <= get_unaligned_le64(buf + 40) &&
	       get_unaligned_le64(buf + 40) < v->first &&
	       get_unaligned_le64(buf + 128 + 32) == v->first &&
	       get_unaligned_le64(buf + 128 + 40) == v->end - 1 &&
	       !memchr_inv(buf + 256, 0, SZ_16K - 256);
}

static int mmc_pm_validate_volume(struct mmc_pm_volume *v)
{
	struct block_device *bdev = v->backing->part0;
	struct mmc_host *host = v->card->host;
	int ret;

	if (!bdev_read_only(bdev) || bdev->bd_dev || test_bit(GD_ADDED, &v->backing->state) ||
	    get_capacity(v->backing) != 34 || blk_queue_quiesced(v->backing->queue) ||
	    host->cqe_enabled || host->max_blk_count < 32 || host->max_req_size < SZ_16K ||
	    (v->card->ext_csd.part_config & EXT_CSD_PART_CONFIG_ACC_MASK))
		return -EPERM;

	u8 *buf __free(kfree) = kmalloc(SZ_16K, GFP_KERNEL);

	if (!buf)
		return -ENOMEM;
	ret = bdev_rw_virt(bdev, 1, buf, 512, REQ_OP_READ);
	if (ret || !mmc_pm_check_gpt(v, buf, true))
		return ret ?: -ESTALE;
	ret = bdev_rw_virt(bdev, 2, buf, SZ_16K, REQ_OP_READ);
	if (ret)
		return ret;
	return mmc_pm_check_gpt(v, buf, false) ? 0 : -ESTALE;
}

static int mmc_pm_disk_open(struct gendisk *disk, blk_mode_t mode)
{
	struct mmc_pm_session *session = disk->private_data;

	/* Restrict even the RAM disk to this owner's filesystem mount. */
	if (session->owner != task_pid(current) ||
	    (mode & ~BLK_OPEN_EXCL) != sb_open_mode(session->cow ? 0 : SB_RDONLY))
		return -EPERM;
	return 0;
}

/* Independently account completed data commands, including retries. */
static void mmc_pm_complete(void *priv, struct mmc_host *host, struct mmc_request *mrq)
{
	struct mmc_pm_session *session = priv;
	struct mmc_pm_volume *v = session->volume;
	struct mmc_data *data = mrq->data;
	struct mmc_command *cmd = mrq->cmd;

	if (host != v->card->host || !data)
		return;
	if (data->flags & MMC_DATA_WRITE) {
		atomic_inc(&session->wire_writes);
		goto fail;
	}
	if (!cmd || (cmd->opcode != MMC_READ_SINGLE_BLOCK &&
		     cmd->opcode != MMC_READ_MULTIPLE_BLOCK))
		return;
	if (cmd->error || data->error || !(data->flags & MMC_DATA_READ) ||
	    !data->blocks || data->blksz != 512 || data->bytes_xfered != data->blocks * 512 ||
	    cmd->arg < v->first || cmd->arg >= v->end || data->blocks > v->end - cmd->arg)
		goto fail;
	atomic_add(data->blocks, &session->wire);
	return;
fail:
	atomic_inc(&session->failures);
}

static void mmc_pm_put_io(struct mmc_pm_session *session)
{
	if (refcount_dec_and_test(&session->pending))
		complete(&session->drained);
}

static void mmc_pm_end_io(struct bio *bio)
{
	struct bio *orig = bio->bi_private;
	struct mmc_pm_session *session = orig->bi_bdev->bd_disk->private_data;
	blk_status_t status = bio->bi_status;

	/* Lower DMA has completed. Overlay the sectors written in this session. */
	if (!status && session->cow && !mmc_pm_copy_bio(session->cow, orig, false))
		status = BLK_STS_IOERR;
	if (status)
		atomic_inc(&session->failures);
	else
		atomic_add(bio_sectors(orig), &session->sectors);
	bio_put(bio);
	bio_endio_status(orig, status);
	mmc_pm_put_io(session);
}

/* Identify asynchronous block bitmap reads separately from file data. */
static void mmc_pm_count_prefetch(struct mmc_pm_session *session, struct bio *bio)
{
	const blk_opf_t flags = REQ_META | REQ_PRIO | REQ_RAHEAD;

	if (session->cow && (current->flags & PF_KTHREAD) &&
	    (bio->bi_opf & flags) == flags) {
		if (!atomic_read(&session->prefetch))
			pr_info("mmc-pm-ram: metadata read-ahead from %s\n", current->comm);
		atomic_add(bio_sectors(bio), &session->prefetch);
	}
}

static void mmc_pm_submit_bio(struct bio *bio)
{
	struct mmc_pm_session *session = bio->bi_bdev->bd_disk->private_data;
	struct mmc_pm_volume *v = session->volume;
	sector_t start = bio->bi_iter.bi_sector;
	u32 size = v->end - v->first;
	struct bio *clone;

	if (!bio_sectors(bio) || (bio->bi_iter.bi_size & 511) ||
	    start >= size || bio_sectors(bio) > size - start)
		goto fail;

	/* No volatile write cache. A write completes entirely in RAM. */
	if (session->cow && bio_op(bio) == REQ_OP_WRITE) {
		if (!mmc_pm_copy_bio(session->cow, bio, true))
			goto fail;
		bio_endio(bio);
		return;
	}
	if (bio_op(bio) != REQ_OP_READ)
		goto fail;
	clone = bio_alloc_clone(v->backing->part0, bio, GFP_NOIO, &session->bios);
	if (!clone)
		goto fail;
	mmc_pm_count_prefetch(session, bio);
	refcount_inc(&session->pending);
	clone->bi_private = bio;
	clone->bi_end_io = mmc_pm_end_io;
	clone->bi_iter.bi_sector = start + v->first;
	submit_bio_noacct(clone);
	return;
fail:
	atomic_inc(&session->failures);
	bio_io_error(bio);
}

static const struct block_device_operations mmc_pm_disk_ops = {
	.open = mmc_pm_disk_open,
	.submit_bio = mmc_pm_submit_bio,
};

static int mmc_pm_volume_open(struct inode *inode, struct file *file)
{
	struct mmc_pm_volume *v = inode->i_private;
	struct mmc_pm_session *session;
	struct gendisk *disk;
	int ret;

	if (!capable(CAP_SYS_ADMIN) || (file->f_mode & FMODE_WRITE))
		return -EPERM;
	/* Keep the non-removable card's private queue until the last clone. */
	ret = debugfs_file_get(file->f_path.dentry);
	if (ret)
		return ret;
	ret = -EBUSY;
	if (atomic_cmpxchg(&v->opened, 0, 1))
		goto unpin;
	ret = mmc_pm_validate_volume(v);
	if (ret)
		goto reset;

	session = kzalloc_obj(*session);
	if (!session) {
		ret = -ENOMEM;
		goto reset;
	}
	if (file->f_path.dentry == v->cow_file) {
		struct mmc_pm_cow *cow;

		cow = kvzalloc(struct_size(cow, sectors, MMC_PM_MAX_SECTORS), GFP_KERNEL);
		if (!cow) {
			ret = -ENOMEM;
			goto free;
		}
		spin_lock_init(&cow->lock);
		hash_init(cow->map);
		session->cow = cow;
	}
	ret = bioset_init(&session->bios, 16, 0, 0);
	if (ret)
		goto free;
	disk = blk_alloc_disk(NULL, NUMA_NO_NODE);
	if (IS_ERR(disk)) {
		ret = PTR_ERR(disk);
		goto exit_bios;
	}
	session->volume = v;
	session->disk = disk;
	session->owner = get_task_pid(current, PIDTYPE_PID);
	init_completion(&session->drained);
	refcount_set(&session->pending, 1);
	disk->private_data = session;
	disk->fops = &mmc_pm_disk_ops;
	disk->flags |= GENHD_FL_NO_PART;
	if (session->cow) {
		strscpy(disk->disk_name, "mmc-pm-ram");
	} else {
		set_bit(GD_READ_ONLY, &disk->state);
		strscpy(disk->disk_name, "mmc-pm-ro");
	}
	set_capacity(disk, v->end - v->first);

	ret = register_trace_mmc_request_done(mmc_pm_complete, session);
	if (ret)
		goto put;
	set_capacity(v->backing, v->end);
	WRITE_ONCE(v->live, true);
	ret = add_disk(disk);
	if (!ret) {
		file->private_data = session;
		return 0;
	}
	WRITE_ONCE(v->live, false);
	set_capacity(v->backing, 34);
	unregister_trace_mmc_request_done(mmc_pm_complete, session);
	tracepoint_synchronize_unregister();
put:
	put_pid(session->owner);
	put_disk(disk);
exit_bios:
	bioset_exit(&session->bios);
free:
	kvfree(session->cow);
	kfree(session);
reset:
	atomic_set(&v->opened, 0);
unpin:
	debugfs_file_put(file->f_path.dentry);
	return ret;
}

static ssize_t mmc_pm_volume_read(struct file *file, char __user *dst,
				  size_t count, loff_t *pos)
{
	struct mmc_pm_session *session = file->private_data;
	struct mmc_pm_volume *v = session->volume;
	struct mmc_pm_cow *cow = session->cow;
	char buf[256];
	int len;

	len = scnprintf(buf, sizeof(buf),
			"gpt=%08x,%08x start=%u size=%u reads=%d wire=%d errors=%d suspended=%d\n",
			v->header_crc, v->entries_crc, v->first, v->end - v->first,
			atomic_read(&session->sectors), atomic_read(&session->wire),
			atomic_read(&session->failures),
			!!mmc_card_suspended(v->card));
	if (cow) {
		guard(spinlock_irqsave)(&cow->lock);
		len += scnprintf(buf + len, sizeof(buf) - len,
				 "FS_RAM sectors=%u writes=%u hits=%u card_writes=%d prefetch=%d\n",
				 cow->used, cow->writes, cow->hits,
				 atomic_read(&session->wire_writes), atomic_read(&session->prefetch));
	}
	return simple_read_from_buffer(dst, count, pos, buf, len);
}

static int mmc_pm_volume_release(struct inode *inode, struct file *file)
{
	struct mmc_pm_session *session = file->private_data;
	struct mmc_pm_volume *v = session->volume;

	del_gendisk(session->disk);
	mmc_pm_put_io(session);
	wait_for_completion(&session->drained);
	unregister_trace_mmc_request_done(mmc_pm_complete, session);
	tracepoint_synchronize_unregister();
	WRITE_ONCE(v->live, false);
	set_capacity(v->backing, 34);
	put_disk(session->disk);
	put_pid(session->owner);
	bioset_exit(&session->bios);
	kvfree(session->cow);
	kfree(session);
	atomic_set(&v->opened, 0);
	debugfs_file_put(file->f_path.dentry);
	return 0;
}

static const struct file_operations mmc_pm_volume_ops = {
	.open = mmc_pm_volume_open,
	.read = mmc_pm_volume_read,
	.llseek = default_llseek,
	.release = mmc_pm_volume_release,
};

void mmc_pm_volume_init(struct mmc_pm_volume *v, struct mmc_card *card,
			struct gendisk *backing)
{
	struct device *dev = mmc_dev(card->host);
	u32 expected[4];

	if (device_property_read_u32_array(dev, "linux,pm-test-volume", expected, 4))
		return;
	if (expected[2] < 34 || !expected[3] ||
	    check_add_overflow(expected[2], expected[3], &v->end) ||
	    v->end > card->ext_csd.sectors - 33)
		return;
	v->card = card;
	v->backing = backing;
	v->header_crc = expected[0];
	v->entries_crc = expected[1];
	v->first = expected[2];
	v->file = debugfs_create_file("mmc-pm-volume", 0400, NULL, v, &mmc_pm_volume_ops);
	v->cow_file = debugfs_create_file("mmc-pm-cow", 0400, NULL, v, &mmc_pm_volume_ops);
}
