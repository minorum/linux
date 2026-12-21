/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MMC_PM_VOLUME_H
#define MMC_PM_VOLUME_H

struct mmc_pm_volume {
	struct dentry *file, *cow_file;
	struct gendisk *backing;
	struct mmc_card *card;
	u32 header_crc, entries_crc;
	u32 first, end;
	atomic_t opened;
	bool live;
};

void mmc_pm_volume_init(struct mmc_pm_volume *volume, struct mmc_card *card,
			struct gendisk *backing);

#endif
