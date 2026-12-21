/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6628_H
#define __LINUX_SOC_MEDIATEK_MT6628_H

#include <linux/types.h>

struct mt6628;

struct mt6628_bt_client {
	/* Called under the receive lock. Do not call back into the transport. */
	void (*receive)(struct mt6628_bt_client *client, const u8 *data, size_t count);
};

int mt6628_bt_open(struct mt6628 *ctx, struct mt6628_bt_client *client);
int mt6628_bt_send(struct mt6628 *ctx, struct mt6628_bt_client *client,
		   const u8 *data, size_t count);
int mt6628_bt_close(struct mt6628 *ctx, struct mt6628_bt_client *client);

#endif
