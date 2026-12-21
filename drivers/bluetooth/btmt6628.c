// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6628 Bluetooth over the shared UART serial transport. */

#include <crypto/sha2.h>
#include <linux/auxiliary_bus.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/skbuff.h>
#include <linux/soc/mediatek/mt6628.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci.h>
#include <net/bluetooth/hci_core.h>
#include <net/bluetooth/hci_h4.h>

#define MT6628_BT_NVRAM_NAME		"mediatek/mt6628-bt-nvram.bin"
#define MT6628_BT_NVRAM_SIZE		30
#define MT6628_BT_NVRAM_PROTECTED_SIZE	32
#define MT6628_BT_NVRAM_MARKER		0xaa

#define MT6628_OP_SET_BDADDR		0xfc1a
#define MT6628_OP_SET_PCM		0xfc72
#define MT6628_OP_SET_74		0xfc74
#define MT6628_OP_SET_RADIO		0xfc79
#define MT6628_OP_SET_SLEEP		0xfc7a
#define MT6628_OP_SET_7B		0xfc7b
#define MT6628_OP_SET_7C		0xfc7c
#define MT6628_OP_SET_FEATURE		0xfc7d
#define MT6628_OP_SET_TX_OFFSET		0xfc93
#define MT6628_OP_SET_RF		0xfcb0
#define MT6628_OP_SET_PTA		0xfcfb
#define MT6628_OP_SET_FC		0xfcfc

static const u8 mt6628_bt_fallback_sha256[SHA256_DIGEST_SIZE] = {
	0x22, 0x6f, 0x85, 0x0b, 0x38, 0xd4, 0x8d, 0xeb,
	0x68, 0x8b, 0x41, 0x52, 0xdf, 0xcb, 0xdc, 0xa6,
	0xe0, 0xd3, 0x17, 0x14, 0x6a, 0xd6, 0x7c, 0x5b,
	0x5a, 0xee, 0x54, 0xb4, 0x4c, 0xf0, 0x2f, 0x0d,
};

struct btmt6628 {
	struct mt6628 *transport;
	struct mt6628_bt_client client;
	struct hci_dev *hdev;
	struct sk_buff *rx;
	struct sk_buff_head txq;
	struct work_struct tx;
	bool has_nvram;
	u8 nvram[MT6628_BT_NVRAM_SIZE];
};

static const struct h4_recv_pkt btmt6628_pkts[] = {
	{ H4_RECV_ACL, .recv = hci_recv_frame },
	{ H4_RECV_SCO, .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = hci_recv_frame },
};

static void btmt6628_receive(struct mt6628_bt_client *client,
			     const u8 *data, size_t count)
{
	struct btmt6628 *bt = container_of(client, struct btmt6628, client);
	struct hci_dev *hdev = bt->hdev;

	hdev->stat.byte_rx += count;
	bt->rx = h4_recv_skb(hdev, NULL, NULL, bt->rx, data, count,
			     btmt6628_pkts, ARRAY_SIZE(btmt6628_pkts));
	if (IS_ERR(bt->rx)) {
		bt_dev_err_ratelimited(hdev, "Invalid H4 data (%ld)", PTR_ERR(bt->rx));
		hdev->stat.err_rx++;
		bt->rx = NULL;
	}
}

static void btmt6628_tx_work(struct work_struct *work)
{
	struct btmt6628 *bt = container_of(work, struct btmt6628, tx);
	struct hci_dev *hdev = bt->hdev;
	struct sk_buff *skb;
	int ret;

	while ((skb = skb_dequeue(&bt->txq))) {
		ret = mt6628_bt_send(bt->transport, &bt->client, skb->data, skb->len);
		if (ret) {
			bt_dev_err_ratelimited(hdev, "STP transmit failed (%d)", ret);
			hdev->stat.err_tx++;
		} else {
			hdev->stat.byte_tx += skb->len;
		}
		kfree_skb(skb);
	}
}

static int btmt6628_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmt6628 *bt = hci_get_drvdata(hdev);
	u8 type = hci_skb_pkt_type(skb);

	if (skb_cow_head(skb, 1) || skb_linearize(skb))
		return -ENOMEM;

	switch (type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	default:
		return -EOPNOTSUPP;
	}

	*(u8 *)skb_push(skb, 1) = type;
	skb_queue_tail(&bt->txq, skb);
	schedule_work(&bt->tx);

	return 0;
}

static int btmt6628_open(struct hci_dev *hdev)
{
	struct btmt6628 *bt = hci_get_drvdata(hdev);

	return mt6628_bt_open(bt->transport, &bt->client);
}

static int btmt6628_flush(struct hci_dev *hdev)
{
	struct btmt6628 *bt = hci_get_drvdata(hdev);

	cancel_work_sync(&bt->tx);
	skb_queue_purge(&bt->txq);
	return 0;
}

static int btmt6628_close(struct hci_dev *hdev)
{
	struct btmt6628 *bt = hci_get_drvdata(hdev);
	int ret;

	btmt6628_flush(hdev);
	ret = mt6628_bt_close(bt->transport, &bt->client);
	kfree_skb(bt->rx);
	bt->rx = NULL;

	return ret;
}

static u8 btmt6628_nvram_checksum(const u8 *data, size_t len)
{
	u8 acc = 0;
	size_t i;

	for (i = 0; i < len; i++)
		acc = (i & 1) ? (acc ^ data[i]) : ((acc + data[i]) & 0xff);

	return acc;
}

static bool btmt6628_valid_bdaddr(const u8 addr[6])
{
	static const u8 zero[6] = { 0 };
	static const u8 bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	u8 digest[SHA256_DIGEST_SIZE];

	if (!memcmp(addr, zero, sizeof(zero)) ||
	    !memcmp(addr, bcast, sizeof(bcast)))
		return false;
	if (addr[0] & BIT(0))
		return false;
	if (addr[0] == 0x00 && addr[1] == 0x00 && addr[2] == 0x46)
		return false;

	sha256(addr, 6, digest);
	if (!memcmp(digest, mt6628_bt_fallback_sha256, sizeof(digest)))
		return false;

	return true;
}

static int btmt6628_parse_nvram(const u8 *data, size_t size,
				u8 out[MT6628_BT_NVRAM_SIZE])
{
	if (size == MT6628_BT_NVRAM_PROTECTED_SIZE) {
		if (data[MT6628_BT_NVRAM_SIZE] != MT6628_BT_NVRAM_MARKER ||
		    data[MT6628_BT_NVRAM_SIZE + 1] !=
		    btmt6628_nvram_checksum(data, MT6628_BT_NVRAM_SIZE))
			return -EINVAL;
	} else if (size != MT6628_BT_NVRAM_SIZE) {
		return -EINVAL;
	}

	if (!btmt6628_valid_bdaddr(data))
		return -EINVAL;

	memcpy(out, data, MT6628_BT_NVRAM_SIZE);
	return 0;
}

static int btmt6628_load_nvram(struct btmt6628 *bt, struct device *dev)
{
	const struct firmware *fw;
	int ret;

	ret = firmware_request_nowarn(&fw, MT6628_BT_NVRAM_NAME, dev);
	if (ret)
		return ret;

	ret = btmt6628_parse_nvram(fw->data, fw->size, bt->nvram);
	release_firmware(fw);
	if (!ret)
		bt->has_nvram = true;

	return ret;
}

static int btmt6628_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	return __hci_cmd_sync_status(hdev, MT6628_OP_SET_BDADDR,
				     sizeof(*bdaddr), bdaddr,
				     HCI_INIT_TIMEOUT);
}

static int btmt6628_setup(struct hci_dev *hdev)
{
	static const u8 cmd_7b[] = { 0x01, 0x01, 0x14, 0x0a, 0x08 };
	static const u8 cmd_7c[] = {
		0x01, 0xfa, 0x0a, 0x02, 0x00, 0xa6, 0x0e, 0x00, 0x40, 0x00,
	};
	static const u8 cmd_74[] = {
		0xc9, 0x8b, 0xbf, 0x00, 0x00, 0x52, 0x0e, 0x0e, 0x1f, 0x1b,
	};
	static const u8 cmd_fc[] = { 0x16, 0x0e, 0x0e, 0x00, 0x07 };
	struct btmt6628 *bt = hci_get_drvdata(hdev);
	bdaddr_t bdaddr;
	unsigned int i;
	int ret;

	if (!bt->has_nvram) {
		ret = btmt6628_load_nvram(bt, &hdev->dev);
		if (ret == -ENOENT) {
			hci_set_quirk(hdev, HCI_QUIRK_EXTERNAL_CONFIG);
			return 0;
		}
		if (ret) {
			bt_dev_err(hdev, "Invalid Bluetooth calibration data (%d)", ret);
			hci_set_quirk(hdev, HCI_QUIRK_EXTERNAL_CONFIG);
			return ret;
		}
	}

	hci_clear_quirk(hdev, HCI_QUIRK_EXTERNAL_CONFIG);

	for (i = 0; i < sizeof(bdaddr.b); i++)
		bdaddr.b[i] = bt->nvram[5 - i];

	ret = btmt6628_set_bdaddr(hdev, &bdaddr);
	if (ret)
		return ret;

	ret = __hci_cmd_sync_status(hdev, HCI_OP_WRITE_VOICE_SETTING,
				    2, bt->nvram + 6, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_PCM,
				    4, bt->nvram + 8, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_RADIO,
				    6, bt->nvram + 12, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_TX_OFFSET,
				    3, bt->nvram + 27, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_SLEEP,
				    7, bt->nvram + 18, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_FEATURE,
				    2, bt->nvram + 25, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_7B,
				    sizeof(cmd_7b), cmd_7b, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_7C,
				    sizeof(cmd_7c), cmd_7c, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_74,
				    sizeof(cmd_74), cmd_74, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;

	return __hci_cmd_sync_status(hdev, MT6628_OP_SET_FC,
				     sizeof(cmd_fc), cmd_fc, HCI_INIT_TIMEOUT);
}

static int btmt6628_post_init(struct hci_dev *hdev)
{
	static const u8 pta0[] = {
		0x00, 0x01, 0x0f, 0x0f, 0x01, 0x0f, 0x0f, 0x01,
		0x0f, 0x0f, 0x01, 0x0f, 0x0f, 0x02, 0x01,
	};
	static const u8 pta1[] = { 0x01, 0x19, 0x19, 0x07, 0xd0, 0x00, 0x01 };
	static const u8 rf[] = { 0x64, 0x01, 0x02, 0x00, 0x00, 0x00 };
	struct btmt6628 *bt = hci_get_drvdata(hdev);
	int ret;

	if (!bt->has_nvram)
		return 0;

	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_PTA,
				    sizeof(pta0), pta0, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;
	ret = __hci_cmd_sync_status(hdev, MT6628_OP_SET_PTA,
				    sizeof(pta1), pta1, HCI_INIT_TIMEOUT);
	if (ret)
		return ret;

	return __hci_cmd_sync_status(hdev, MT6628_OP_SET_RF,
				     sizeof(rf), rf, HCI_INIT_TIMEOUT);
}

static int btmt6628_probe(struct auxiliary_device *adev,
			  const struct auxiliary_device_id *id)
{
	struct hci_dev *hdev;
	struct btmt6628 *bt;
	int ret;

	bt = devm_kzalloc(&adev->dev, sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;

	bt->transport = dev_get_platdata(&adev->dev);
	bt->client.receive = btmt6628_receive;
	INIT_WORK(&bt->tx, btmt6628_tx_work);
	skb_queue_head_init(&bt->txq);

	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;

	bt->hdev = hdev;
	hdev->bus = HCI_UART;
	hdev->open = btmt6628_open;
	hdev->close = btmt6628_close;
	hdev->flush = btmt6628_flush;
	hdev->send = btmt6628_send;
	hdev->setup = btmt6628_setup;
	hdev->post_init = btmt6628_post_init;
	hdev->set_bdaddr = btmt6628_set_bdaddr;
	hci_set_drvdata(hdev, bt);
	SET_HCIDEV_DEV(hdev, &adev->dev);

	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2);
	ret = btmt6628_load_nvram(bt, &adev->dev);
	if (ret == -ENOENT) {
		/* Board-specific Bluetooth calibration is separate from the Wi-Fi data. */
		hci_set_quirk(hdev, HCI_QUIRK_EXTERNAL_CONFIG);
	} else if (ret) {
		dev_err(&adev->dev, "Invalid Bluetooth calibration data (%d)\n", ret);
		hci_free_dev(hdev);
		return ret;
	}

	ret = hci_register_dev(hdev);
	if (ret) {
		hci_free_dev(hdev);
		return ret;
	}
	auxiliary_set_drvdata(adev, bt);

	return 0;
}

static void btmt6628_remove(struct auxiliary_device *adev)
{
	struct btmt6628 *bt = auxiliary_get_drvdata(adev);

	hci_unregister_dev(bt->hdev);
	hci_free_dev(bt->hdev);
}

static const struct auxiliary_device_id btmt6628_ids[] = {
	{ .name = "pwrseq_mt6628.bt" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, btmt6628_ids);

static struct auxiliary_driver btmt6628_driver = {
	.name = "btmt6628",
	.probe = btmt6628_probe,
	.remove = btmt6628_remove,
	.id_table = btmt6628_ids,
};
module_auxiliary_driver(btmt6628_driver);

MODULE_DESCRIPTION("MediaTek MT6628 Bluetooth over STP");
MODULE_LICENSE("GPL");
