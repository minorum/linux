// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/slot-gpio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#define MSDC_CFG		0x00
#define CFG_MODE	BIT(0)
#define CFG_CKPDN	BIT(1)
#define CFG_RST		BIT(2)
#define CFG_PIO		BIT(3)
#define CFG_CKSTB	BIT(7)
#define CFG_CKDIV	GENMASK(15, 8)
#define CFG_CKMOD	GENMASK(17, 16)
#define MSDC_IOCON	0x04
#define IOCON_DDLSEL	BIT(3)
#define MSDC_PS		0x08
#define PS_CDEN		BIT(0)
#define PS_DAT0		BIT(16)
#define PS_DAT1		BIT(17)
#define PS_CMD		BIT(24)
#define MSDC_INT	0x0c
#define INT_SDIOIRQ	BIT(7)
#define INT_CMDRDY	BIT(8)
#define INT_CMDTMO	BIT(9)
#define INT_RSPCRCERR	BIT(10)
#define INT_XFER_COMPL	BIT(12)
#define INT_DATTMO	BIT(14)
#define INT_DATCRCERR	BIT(15)
#define CMD_EVENTS	(INT_CMDRDY | INT_CMDTMO | INT_RSPCRCERR)
#define DATA_EVENTS	(INT_XFER_COMPL | INT_DATTMO | INT_DATCRCERR)
#define MSDC_INTEN	0x10
#define MSDC_FIFOCS	0x14
#define FIFO_RXCNT	GENMASK(7, 0)
#define FIFO_TXCNT	GENMASK(23, 16)
#define FIFO_CLR		BIT(31)
#define MSDC_TXDATA	0x18
#define MSDC_RXDATA	0x1c
#define SDC_CFG		0x30
#define SDC_BUSWIDTH	GENMASK(17, 16)
#define SDC_DTOC		GENMASK(31, 24)
#define SDC_SDIO		BIT(19)
#define SDC_SDIOIDE	BIT(20)
#define SDC_CMD		0x34
#define CMD_RESPONSE	GENMASK(9, 7)
#define CMD_DATA_TYPE	GENMASK(12, 11)
#define CMD_WRITE	BIT(13)
#define CMD_STOP		BIT(14)
#define CMD_BLOCK_LEN	GENMASK(27, 16)
#define SDC_ARG		0x38
#define SDC_STS		0x3c
#define STS_SDCBUSY	BIT(0)
#define STS_CMDBUSY	BIT(1)
#define SDC_RESP0	0x40
#define SDC_BLK_NUM	0x50
#define MSDC_DMA_SA	0x90
#define MSDC_DMA_CTRL	0x98
#define DMA_START	BIT(0)
#define DMA_STOP		BIT(1)
#define DMA_LASTBUF	BIT(10)
#define DMA_BURST	GENMASK(14, 12)
#define DMA_SIZE		GENMASK(31, 16)
#define MSDC_DMA_CFG	0x9c
#define DMA_ACTIVE	BIT(0)
#define MSDC_PATCH0	0xb0
#define MSDC_PAD_CTRL0	0xe0
#define MSDC_PAD_CTRL1	0xe4
#define MSDC_PAD_CTRL2	0xe8
#define PAD_DRVN		GENMASK(2, 0)
#define PAD_DRVP		GENMASK(6, 4)
#define PAD_PD		BIT(16)
#define PAD_PU		BIT(17)
#define PAD_SMT		BIT(18)
#define PAD_IES		BIT(19)
#define MSDC_PAD_TUNE	0xec
#define MSDC_RDDLY0	0xf0
#define MSDC_RDDLY1	0xf4
#define MSDC_ECO_VER	0x104
#define FIFO_SIZE	128
#define MAX_REQUEST	32768

struct mt8377_host {
	void __iomem *base;
	struct device *dev;
	struct regulator *slot_io;
	int slot_uv;
	u32 slot_cfg;
	u32 slot_sdc;
	u32 slot_pad[3];
	bool slot_on;
	bool removable;
	unsigned long rate;
	u8 *pio_buffer;
	u8 *dma_buffer;
	dma_addr_t dma_addr;
	struct clk *clk;
	struct reset_control *rst;
	struct icc_path *dma_path;
	u32 saved_cfg;
	u32 saved_sdc;
	bool clock_enabled;
	bool dma_enabled;
	bool dma_incomplete;
	int clock_error;

	/* Serialize phase completion and timeout with the shared SDIO IRQ. */
	spinlock_t irq_lock;
	struct completion done;
	u32 wait_events;
	int irq;
	bool sdio_claimed;
	bool sdio_armed;
};

static void mt8377_disable_clock(void *arg)
{
	struct mt8377_host *host = arg;

	if (host->clock_enabled) {
		clk_disable_unprepare(host->clk);
		host->clock_enabled = false;
	}
}

static void mt8377_sdio_mask(struct mt8377_host *host)
{
	host->sdio_armed = false;
	/* Only the DAT1 latch belongs to the card notification. */
	writel(0, host->base + MSDC_INTEN);
	writel(INT_SDIOIRQ, host->base + MSDC_INT);
}

static void mt8377_disarm(struct mt8377_host *host)
{
	host->wait_events = 0;
	writel(0, host->base + MSDC_INTEN);
}

static irqreturn_t mt8377_irq(int irq, void *data)
{
	struct mmc_host *mmc = data;
	struct mt8377_host *host = mmc_priv(mmc);

	guard(spinlock_irqsave)(&host->irq_lock);
	if (host->wait_events) {
		if (!(readl(host->base + MSDC_INT) & host->wait_events))
			return IRQ_NONE;

		/* Keep status latched until the request takes its final sample. */
		mt8377_disarm(host);
		complete(&host->done);
		return IRQ_HANDLED;
	}

	if (!host->sdio_armed || !(readl(host->base + MSDC_INT) & INT_SDIOIRQ))
		return IRQ_NONE;

	mt8377_sdio_mask(host);
	sdio_signal_irq(mmc);
	return IRQ_HANDLED;
}

/*
 * The host claim serializes commands and data. DAT1 is masked for the
 * entire request. Acknowledge only this phase so an early data error
 * survives command completion.
 */
static int mt8377_issue(struct mt8377_host *host, u32 reg, u32 value,
			u32 mask, u32 *events)
{
	if (!host->irq) {
		writel(value, host->base + reg);
		return readl_poll_timeout(host->base + MSDC_INT, *events,
					  *events & mask, 1, 1000000);
	}

	scoped_guard(spinlock_irqsave, &host->irq_lock) {
		reinit_completion(&host->done);
		host->wait_events = mask;
		writel(mask, host->base + MSDC_INTEN);
		writel(value, host->base + reg);
	}

	wait_for_completion_timeout(&host->done, msecs_to_jiffies(1000));

	/* Serialize a timeout with the handler before reusing the completion. */
	guard(spinlock_irqsave)(&host->irq_lock);
	if (host->wait_events)
		mt8377_disarm(host);
	*events = readl(host->base + MSDC_INT);
	return *events & mask ? 0 : -ETIMEDOUT;
}

/*
 * The command engine reset clears INTEN and latched status. Mask the
 * interrupt before resetting, and restore it only if the previous
 * notification is not already waiting for the MMC core's acknowledgment.
 */
static bool mt8377_sdio_pause(struct mt8377_host *host)
{
	if (!host->sdio_claimed)
		return false;

	guard(spinlock_irqsave)(&host->irq_lock);
	if (!host->sdio_armed)
		return false;

	mt8377_sdio_mask(host);
	return true;
}

static void mt8377_ack_sdio_irq(struct mmc_host *mmc)
{
	struct mt8377_host *host = mmc_priv(mmc);

	/* The core serializes this with requests and set_ios via the host claim. */
	if (!host->sdio_claimed || !host->clock_enabled || host->clock_error)
		return;

	guard(spinlock_irqsave)(&host->irq_lock);
	writel(INT_SDIOIRQ, host->base + MSDC_INT);
	writel(readl(host->base + SDC_CFG) | SDC_SDIOIDE, host->base + SDC_CFG);
	host->sdio_armed = true;
	writel(INT_SDIOIRQ, host->base + MSDC_INTEN);

	/* A card can hold DAT1 low across the reset without a new edge. */
	if (!(readl(host->base + MSDC_INT) & INT_SDIOIRQ) &&
	    !(readl(host->base + SDC_STS) & (STS_SDCBUSY | STS_CMDBUSY)) &&
	    !(readl(host->base + MSDC_PS) & PS_DAT1)) {
		mt8377_sdio_mask(host);
		sdio_signal_irq(mmc);
	}
}

static void mt8377_enable_sdio_irq(struct mmc_host *mmc, int enable)
{
	struct mt8377_host *host = mmc_priv(mmc);

	if (host->sdio_claimed == !!enable)
		return;

	/* No separate, always-on wake input. Keep the receiver clocked. */
	if (enable) {
		pm_runtime_get_noresume(mmc_dev(mmc));
		host->sdio_claimed = true;
		mt8377_ack_sdio_irq(mmc);
		enable_irq(host->irq);
	} else {
		disable_irq(host->irq);
		host->sdio_claimed = false;
		if (host->clock_enabled) {
			mt8377_sdio_mask(host);
			writel(readl(host->base + SDC_CFG) & ~SDC_SDIOIDE,
			       host->base + SDC_CFG);
		}
		pm_runtime_put_noidle(mmc_dev(mmc));
	}
}

static int mt8377_reset(struct mt8377_host *host)
{
	u32 val;
	int ret;

	writel(readl(host->base + MSDC_CFG) | CFG_RST, host->base + MSDC_CFG);
	ret = readl_poll_timeout(host->base + MSDC_CFG, val,
				 !(val & CFG_RST), 1, 20000);
	if (ret)
		return ret;
	writel(FIFO_CLR, host->base + MSDC_FIFOCS);
	ret = readl_poll_timeout(host->base + MSDC_FIFOCS, val,
				 !(val & FIFO_CLR), 1, 20000);
	if (ret)
		return ret;
	writel(0, host->base + MSDC_INTEN);
	writel(readl(host->base + MSDC_INT), host->base + MSDC_INT);
	return 0;
}

static int mt8377_init_hw(struct mt8377_host *host)
{
	u32 val;
	int ret;

	if (readl(host->base + MSDC_ECO_VER) != 4)
		return -ENODEV;
	/* Do not reset or take over a controller with DMA in progress. */
	if (readl(host->base + MSDC_DMA_CFG) & DMA_ACTIVE)
		return -EBUSY;
	val = readl(host->base + MSDC_CFG) & ~CFG_CKPDN;
	writel(val | CFG_MODE | CFG_PIO, host->base + MSDC_CFG);
	ret = mt8377_reset(host);
	if (ret)
		return ret;
	val = PAD_SMT | PAD_IES;
	if (!host->removable)
		val |= FIELD_PREP(PAD_DRVN, 4) | FIELD_PREP(PAD_DRVP, 4);
	writel(val | PAD_PD, host->base + MSDC_PAD_CTRL0);
	writel(val | PAD_PU, host->base + MSDC_PAD_CTRL1);
	writel(val | PAD_PU, host->base + MSDC_PAD_CTRL2);
	writel(readl(host->base + MSDC_PS) & ~PS_CDEN, host->base + MSDC_PS);
	writel(0, host->base + MSDC_PAD_TUNE);
	writel(0, host->base + MSDC_IOCON);
	writel(IOCON_DDLSEL, host->base + MSDC_IOCON);
	writel(0, host->base + MSDC_RDDLY0);
	writel(0, host->base + MSDC_RDDLY1);
	writel(0x403c004f, host->base + MSDC_PATCH0);
	val = readl(host->base + SDC_CFG) & ~(SDC_BUSWIDTH | SDC_SDIOIDE);
	writel(val | SDC_SDIO, host->base + SDC_CFG);
	return 0;
}

static int mt8377_command(struct mt8377_host *host, struct mmc_command *cmd,
			  struct mmc_data *data)
{
	u32 raw = cmd->opcode, response = 0, val;
	int ret, i;

	ret = readl_poll_timeout(host->base + SDC_STS, val,
				 !(val & STS_CMDBUSY), 1, 20000);
	if (ret)
		return ret;
	if (cmd->flags & MMC_RSP_136)
		response = 2;
	else if (cmd->flags & MMC_RSP_BUSY)
		response = 7;
	else if (cmd->flags & MMC_RSP_CRC)
		response = 1;
	else if (cmd->flags & MMC_RSP_PRESENT)
		response = 3;
	raw |= FIELD_PREP(CMD_RESPONSE, response);
	if (data) {
		raw |= FIELD_PREP(CMD_BLOCK_LEN, data->blksz) |
		       FIELD_PREP(CMD_DATA_TYPE, data->blocks > 1 ? 2 : 1);
		if (data->flags & MMC_DATA_WRITE)
			raw |= CMD_WRITE;
	}
	if (cmd->opcode == MMC_STOP_TRANSMISSION)
		raw |= CMD_STOP;
	writel(data ? data->blocks : 0, host->base + SDC_BLK_NUM);
	writel(cmd->arg, host->base + SDC_ARG);
	ret = mt8377_issue(host, SDC_CMD, raw, CMD_EVENTS, &val);
	writel(val & CMD_EVENTS, host->base + MSDC_INT);
	if (ret || val & INT_CMDTMO)
		return -ETIMEDOUT;
	if (val & INT_RSPCRCERR)
		return -EILSEQ;
	if (cmd->flags & MMC_RSP_136) {
		for (i = 0; i < 4; i++)
			cmd->resp[i] = readl(host->base + SDC_RESP0 + (3 - i) * 4);
	} else if (cmd->flags & MMC_RSP_PRESENT) {
		cmd->resp[0] = readl(host->base + SDC_RESP0);
	}
	if (cmd->flags & MMC_RSP_BUSY)
		return readl_poll_timeout(host->base + MSDC_PS, val,
					  val & PS_DAT0, 10, 1000000);
	return 0;
}

static int mt8377_transfer(struct mt8377_host *host, struct mmc_data *data)
{
	unsigned int remaining = data->blocks * data->blksz;
	bool write = data->flags & MMC_DATA_WRITE;
	ktime_t deadline = ktime_add_ms(ktime_get(), 1000);
	u8 *ptr = host->pio_buffer;
	u32 status, count;

	for (;;) {
		status = readl(host->base + MSDC_INT);
		if (status & INT_DATTMO)
			return -ETIMEDOUT;
		if (status & INT_DATCRCERR)
			return -EILSEQ;
		if (write && remaining && status & INT_XFER_COMPL)
			return -EIO;
		count = readl(host->base + MSDC_FIFOCS);
		count = write ? FIELD_GET(FIFO_TXCNT, count) : FIELD_GET(FIFO_RXCNT, count);
		if (count > FIFO_SIZE)
			return -EIO;
		if (write)
			count = FIFO_SIZE - count;
		count = min(count, remaining);
		while (count >= 4) {
			if (write)
				writel(*(u32 *)ptr, host->base + MSDC_TXDATA);
			else
				*(u32 *)ptr = readl(host->base + MSDC_RXDATA);
			ptr += 4;
			remaining -= 4;
			count -= 4;
		}
		while (remaining < 4 && count) {
			if (write)
				writeb(*ptr, host->base + MSDC_TXDATA);
			else
				*ptr = readb(host->base + MSDC_RXDATA);
			ptr++;
			remaining--;
			count--;
		}
		if (status & INT_XFER_COMPL) {
			writel(INT_XFER_COMPL, host->base + MSDC_INT);
			return remaining ? -EIO : 0;
		}
		if (ktime_after(ktime_get(), deadline))
			return -ETIMEDOUT;
		cpu_relax();
		cond_resched();
	}
}

static int mt8377_get_ro(struct mmc_host *mmc)
{
	struct mt8377_host *host = mmc_priv(mmc);

	return host->removable;
}

static void mt8377_set_ios(struct mmc_host *mmc, struct mmc_ios *ios);

static void mt8377_free_dma(void *arg)
{
	struct mmc_host *mmc = arg;
	struct mt8377_host *host = mmc_priv(mmc);

	/* STOP or a clock gate alone cannot retire a failed transfer. */
	if (host->dma_incomplete) {
		dev_err(mmc_dev(mmc), "Retaining buffer after incomplete DMA\n");
		return;
	}
	dma_free_coherent(mmc_dev(mmc), MAX_REQUEST, host->dma_buffer, host->dma_addr);
}

static int mt8377_dma_transfer(struct mt8377_host *host, struct mmc_data *data)
{
	u32 val, ctrl;
	int ret, stop;

	writel(readl(host->base + MSDC_CFG) & ~CFG_PIO, host->base + MSDC_CFG);
	host->dma_incomplete = true;
	writel(lower_32_bits(host->dma_addr), host->base + MSDC_DMA_SA);
	ctrl = FIELD_PREP(DMA_SIZE, data->blocks * data->blksz) |
	       FIELD_PREP(DMA_BURST, 6) | DMA_LASTBUF;
	dma_wmb();
	ret = mt8377_issue(host, MSDC_DMA_CTRL, ctrl | DMA_START, DATA_EVENTS, &val);
	if (host->irq)
		writel(val & DATA_EVENTS, host->base + MSDC_INT);
	if (val & INT_DATTMO)
		ret = -ETIMEDOUT;
	else if (val & INT_DATCRCERR)
		ret = -EILSEQ;
	writel(ctrl | DMA_STOP, host->base + MSDC_DMA_CTRL);
	stop = readl_poll_timeout(host->base + MSDC_DMA_CFG, val,
				  !(val & DMA_ACTIVE), 1, 20000);
	if (stop) {
		clk_disable_unprepare(host->clk);
		host->clock_enabled = false;
		host->clock_error = -EIO;
		host->dma_enabled = false;
		return stop;
	}
	dma_rmb();
	writel(readl(host->base + MSDC_CFG) | CFG_PIO, host->base + MSDC_CFG);
#ifdef CONFIG_MMC_PM_KUNIT_TEST
	/* Only simulate a data error after a real completion and STOP. */
	if (!ret)
		ret = mmc_pm_test_dma_complete(data);
#endif
	if (ret)
		host->dma_enabled = false;
	else
		host->dma_incomplete = false;
	return ret;
}

static bool mt8377_sd_writes(const struct mmc_request *mrq)
{
	if (mrq->data &&
	    (mrq->data->flags & (MMC_DATA_WRITE | MMC_DATA_READ)) != MMC_DATA_READ)
		return true;

	/* Erase and write-protection changes have no data phase. */
	switch (mrq->cmd->opcode) {
	case MMC_WRITE_BLOCK:
	case MMC_WRITE_MULTIPLE_BLOCK:
	case MMC_PROGRAM_CSD:
	case MMC_SET_WRITE_PROT:
	case MMC_CLR_WRITE_PROT:
	case MMC_ERASE:
		return true;
	default:
		return false;
	}
}

static void mt8377_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct mt8377_host *host = mmc_priv(mmc);
	struct mmc_data *data = mrq->data;
	unsigned int length = 0;
	bool dma = host->dma_enabled, rearm = false, enable = false;
	u8 *buffer;
	u32 cfg;
	int ret;

	/* Removable media is qualified for read-only PIO. */
	if (host->removable && mt8377_sd_writes(mrq)) {
		mrq->cmd->error = -EROFS;
		goto done;
	}

	/* A failed runtime resume must never reach the powered-down MMIO. */
	if (!host->clock_enabled || host->clock_error) {
		mrq->cmd->error = host->clock_error ?: -EIO;
		goto done;
	}
	if (data) {
		if (!data->blksz || !data->blocks ||
		    data->blksz > 512 || data->blocks > MAX_REQUEST / data->blksz) {
			mrq->cmd->error = -EINVAL;
			goto done;
		}
		length = data->blocks * data->blksz;
		dma &= !(data->blksz % 4);
		buffer = dma ? host->dma_buffer : host->pio_buffer;
		if (data->flags & MMC_DATA_WRITE &&
		    sg_copy_to_buffer(data->sg, data->sg_len, buffer, length) != length) {
			mrq->cmd->error = -EINVAL;
			goto done;
		}
	}
	rearm = mt8377_sdio_pause(host);
	ret = mt8377_reset(host);
	if (ret) {
		mrq->cmd->error = ret;
		goto done;
	}
	/* A card IRQ claim already holds the line enabled between commands. */
	enable = host->irq && !host->sdio_claimed;
	if (enable)
		enable_irq(host->irq);
	if (mrq->sbc) {
		mrq->sbc->error = mt8377_command(host, mrq->sbc, NULL);
		if (mrq->sbc->error)
			goto done;
	}
	if (data) {
		cfg = readl(host->base + MSDC_CFG) & ~CFG_PIO;
		writel(cfg | (dma ? 0 : CFG_PIO), host->base + MSDC_CFG);
	}
	mrq->cmd->error = mt8377_command(host, mrq->cmd, data);
	if (mrq->cmd->error)
		goto done;
	if (data) {
		data->error = dma ? mt8377_dma_transfer(host, data) :
			      mt8377_transfer(host, data);
		if (!data->error && data->flags & MMC_DATA_READ &&
		    sg_copy_from_buffer(data->sg, data->sg_len, buffer, length) != length)
			data->error = -EINVAL;
		if (!data->error)
			data->bytes_xfered = length;
		if (mrq->stop && !host->clock_error)
			mrq->stop->error = mt8377_command(host, mrq->stop, NULL);
		if (!data->error && data->flags & MMC_DATA_WRITE)
			data->error = readl_poll_timeout(host->base + MSDC_PS, ret,
							 ret & PS_DAT0, 10, 1000000);
		if (data->error && dma && host->clock_enabled) {
			host->dma_enabled = false;
			mt8377_set_ios(mmc, &mmc->ios);
			dev_warn(mmc_dev(mmc), "DMA error %d, using PIO at %u Hz\n",
				 data->error, mmc->actual_clock);
		}
	}
done:
	if (enable)
		disable_irq(host->irq);
	if (rearm)
		mt8377_ack_sdio_irq(mmc);
	mmc_request_done(mmc, mrq);
}

static void mt8377_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct mt8377_host *host = mmc_priv(mmc);
	u32 cfg, val, div, clock, peak = 0;

	if (!host->clock_enabled)
		return;
	if ((ios->timing != MMC_TIMING_LEGACY && ios->timing != MMC_TIMING_MMC_HS &&
	     ios->timing != MMC_TIMING_SD_HS) ||
	    (ios->timing == MMC_TIMING_SD_HS && ios->clock > 50000000) ||
	    ios->signal_voltage != MMC_SIGNAL_VOLTAGE_330) {
		host->clock_error = -EINVAL;
		return;
	}
	val = readl(host->base + SDC_CFG) & ~SDC_BUSWIDTH;
	if (ios->bus_width == MMC_BUS_WIDTH_4)
		val |= FIELD_PREP(SDC_BUSWIDTH, 1);
	writel(val | SDC_DTOC, host->base + SDC_CFG);
	cfg = readl(host->base + MSDC_CFG) & ~CFG_CKPDN;
	writel(cfg, host->base + MSDC_CFG);
	mmc->actual_clock = 0;
	if (!ios->clock) {
		host->clock_error = icc_set_bw(host->dma_path, 0, 0);
		return;
	}
	clock = host->dma_enabled ? ios->clock : min(ios->clock, 12000000U);
	div = DIV_ROUND_UP(host->rate, 4 * clock);
	if (!div || div > FIELD_MAX(CFG_CKDIV)) {
		host->clock_error = -EINVAL;
		return;
	}
	cfg &= ~(CFG_CKMOD | CFG_CKDIV);
	cfg |= CFG_MODE | CFG_PIO | FIELD_PREP(CFG_CKDIV, div);
	writel(cfg, host->base + MSDC_CFG);
	host->clock_error = readl_poll_timeout(host->base + MSDC_CFG, val,
					       val & CFG_CKSTB, 1, 1000000);
	if (host->clock_error)
		return;
	/* SDR transfers one bit per active data line on each card clock. */
	clock = host->rate / (4 * div);
	if (host->dma_enabled)
		peak = DIV_ROUND_UP(clock * (ios->bus_width == MMC_BUS_WIDTH_4 ? 4 : 1),
				    8 * 1000);
	host->clock_error = icc_set_bw(host->dma_path, 0, peak);
	if (host->clock_error)
		return;
	writel(cfg | CFG_CKPDN, host->base + MSDC_CFG);
	mmc->actual_clock = clock;
}

static const struct mmc_host_ops mt8377_ops = {
	.request = mt8377_request,
	.set_ios = mt8377_set_ios,
	.get_cd = mmc_gpio_get_cd,
	.get_ro = mt8377_get_ro,
	.enable_sdio_irq = mt8377_enable_sdio_irq,
	.ack_sdio_irq = mt8377_ack_sdio_irq,
};

static int mt8377_runtime_suspend(struct device *dev)
{
	struct mmc_host *mmc = dev_get_drvdata(dev);
	struct mt8377_host *host = mmc_priv(mmc);
	int ret;

	/* A failed DMA stop has its own terminal clock-off path. */
	if (!host->clock_enabled)
		return -EIO;
	if (host->sdio_claimed ||
	    (readl(host->base + SDC_STS) & (STS_SDCBUSY | STS_CMDBUSY)) ||
	    (readl(host->base + MSDC_DMA_CFG) & DMA_ACTIVE))
		return -EBUSY;

	host->saved_cfg = readl(host->base + MSDC_CFG);
	host->saved_sdc = readl(host->base + SDC_CFG);
	ret = icc_disable(host->dma_path);
	if (ret)
		return ret;

	mt8377_disable_clock(host);
	return 0;
}

static int mt8377_runtime_resume(struct device *dev)
{
	struct mmc_host *mmc = dev_get_drvdata(dev);
	struct mt8377_host *host = mmc_priv(mmc);
	u32 cfg, mask = CFG_CKDIV | CFG_CKMOD | CFG_CKPDN | CFG_MODE;
	int ret;

	ret = icc_enable(host->dma_path);
	if (ret)
		return ret;
	ret = clk_prepare_enable(host->clk);
	if (ret)
		goto disable_path;
	host->clock_enabled = true;

	/* The peripheral gate retains the divider, pad and bus width state. */
	usleep_range(10, 20);
	ret = reset_control_status(host->rst);
	if (ret || clk_get_rate(host->clk) != host->rate ||
	    ((readl(host->base + MSDC_CFG) ^ host->saved_cfg) & mask) ||
	    readl(host->base + SDC_CFG) != host->saved_sdc) {
		ret = ret < 0 ? ret : -EIO;
		goto disable_clock;
	}

	if (mmc->actual_clock) {
		ret = readl_poll_timeout(host->base + MSDC_CFG, cfg, cfg & CFG_CKSTB,
					 1, 20000);
		if (ret)
			goto disable_clock;
	}
	return 0;

disable_clock:
	mt8377_disable_clock(host);
disable_path:
	icc_disable(host->dma_path);
	return dev_err_probe(dev, ret, "cannot resume MMC controller\n");
}

static const struct dev_pm_ops mt8377_mmc_pm = {
	RUNTIME_PM_OPS(mt8377_runtime_suspend, mt8377_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

/* This slot retains card power. Only its separate I/O bank may switch. */
static void mt8377_slot_release(void *arg)
{
	struct mt8377_host *host = arg;
	struct regulator *io = host->slot_io;
	u32 cfg;
	int ret;

	if (host->slot_on) {
		cfg = readl(host->base + MSDC_CFG);
		writel(cfg & ~CFG_CKPDN, host->base + MSDC_CFG);
		writel(host->slot_cfg, host->base + MSDC_CFG);
		writel(host->slot_sdc, host->base + SDC_CFG);
		writel(host->slot_pad[0], host->base + MSDC_PAD_CTRL0);
		writel(host->slot_pad[1], host->base + MSDC_PAD_CTRL1);
		writel(host->slot_pad[2], host->base + MSDC_PAD_CTRL2);
		readl(host->base + MSDC_PAD_CTRL2);

		ret = regulator_disable(io);
		if (ret)
			goto error;
	}

	ret = regulator_is_enabled(io);
	if (ret)
		goto error;
	ret = regulator_set_voltage(io, host->slot_uv, host->slot_uv);
	if (!ret && regulator_get_voltage(io) == host->slot_uv)
		return;
error:
	dev_err(host->dev, "Cannot restore SD I/O supply (%d)\n", ret ?: -EIO);
}

static int mt8377_slot_prepare(struct device *dev, struct mt8377_host *host)
{
	struct regulator *card, *io;
	u32 cfg;
	int ret;

	/*
	 * In the reset (non-SD) mode, DAT0 can read low until the I/O
	 * bank powers up. Do not disturb a live host or a pending command.
	 */
	if (readl(host->base + MSDC_ECO_VER) != 4)
		return -ENODEV;
	cfg = readl(host->base + MSDC_CFG);
	if (cfg & (CFG_MODE | CFG_CKPDN | CFG_RST) ||
	    readl(host->base + MSDC_DMA_CFG) & DMA_ACTIVE ||
	    readl(host->base + MSDC_DMA_CTRL) & DMA_START ||
	    readl(host->base + SDC_STS) & STS_CMDBUSY ||
	    readl(host->base + SDC_CMD) || readl(host->base + MSDC_INTEN) ||
	    readl(host->base + MSDC_INT) ||
	    readl(host->base + MSDC_FIFOCS) & (FIFO_RXCNT | FIFO_TXCNT))
		return -EBUSY;

	card = devm_regulator_get_optional(dev, "vmmc");
	if (IS_ERR(card))
		return PTR_ERR(card);
	io = devm_regulator_get_exclusive(dev, "vqmmc");
	if (IS_ERR(io))
		return PTR_ERR(io);

	if (regulator_is_enabled(card) != 1 || regulator_get_voltage(card) != 3300000 ||
	    regulator_is_enabled(io) != 0)
		return -EBUSY;

	host->slot_io = io;
	host->slot_uv = regulator_get_voltage(io);
	if (host->slot_uv < 0)
		return host->slot_uv;
	if (host->slot_uv != 1800000)
		return -EINVAL;
	host->slot_cfg = cfg;
	host->slot_sdc = readl(host->base + SDC_CFG);
	host->slot_pad[0] = readl(host->base + MSDC_PAD_CTRL0);
	host->slot_pad[1] = readl(host->base + MSDC_PAD_CTRL1);
	host->slot_pad[2] = readl(host->base + MSDC_PAD_CTRL2);

	ret = devm_add_action_or_reset(dev, mt8377_slot_release, host);
	if (ret)
		return ret;
	ret = regulator_set_voltage(io, 3300000, 3300000);
	if (ret)
		return ret;
	ret = regulator_enable(io);
	if (ret)
		return ret;
	host->slot_on = true;

	usleep_range(1000, 2000);
	if (regulator_is_enabled(io) != 1 || regulator_get_voltage(io) != 3300000 ||
	    regulator_is_enabled(card) != 1 || regulator_get_voltage(card) != 3300000)
		return -EIO;

	return 0;
}

static int mt8377_probe(struct platform_device *pdev)
{
	struct mmc_host *mmc;
	struct mt8377_host *host;
	int ret;

	mmc = devm_mmc_alloc_host(&pdev->dev, sizeof(*host));
	if (!mmc)
		return -ENOMEM;
	host = mmc_priv(mmc);
	host->dev = &pdev->dev;
	host->removable = !device_property_read_bool(&pdev->dev, "non-removable");
	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return PTR_ERR(host->base);
	host->rst = devm_reset_control_get_optional_exclusive(&pdev->dev, NULL);
	if (IS_ERR(host->rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(host->rst), "Missing interface reset\n");
	host->dma_path = devm_of_icc_get(&pdev->dev, "dma");
	if (IS_ERR(host->dma_path))
		return dev_err_probe(&pdev->dev, PTR_ERR(host->dma_path), "Missing DMA path\n");

	host->clk = devm_clk_get(&pdev->dev, "source");
	if (IS_ERR(host->clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(host->clk), "Missing source clock\n");
	ret = clk_prepare_enable(host->clk);
	if (ret)
		return ret;
	host->clock_enabled = true;
	ret = devm_add_action_or_reset(&pdev->dev, mt8377_disable_clock, host);
	if (ret)
		return ret;
	if (!host->removable) {
		ret = reset_control_deassert(host->rst);
		if (ret)
			return ret;
	}
	ret = reset_control_status(host->rst);
	if (ret)
		return dev_err_probe(&pdev->dev, ret < 0 ? ret : -EIO, "Interface reset held\n");

	host->rate = clk_get_rate(host->clk);
	if (!host->rate)
		return -EINVAL;
	/* PIO must remain usable without touching a failed DMA target. */
	host->pio_buffer = devm_kmalloc(&pdev->dev, MAX_REQUEST, GFP_KERNEL);
	if (!host->pio_buffer)
		return -ENOMEM;
	if (!host->removable && !dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32)))
		host->dma_buffer = dma_alloc_coherent(&pdev->dev, MAX_REQUEST,
						      &host->dma_addr, GFP_KERNEL);
	if (host->dma_buffer) {
		ret = devm_add_action_or_reset(&pdev->dev, mt8377_free_dma, mmc);
		if (ret)
			return ret;
		host->dma_enabled = true;
	}

	mmc->ops = &mt8377_ops;
	mmc->f_min = DIV_ROUND_UP(host->rate, 4 * 255);
	mmc->f_max = 52000000;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34;
	if (!host->removable)
		mmc->caps2 = MMC_CAP2_NO_SD;
	mmc->max_segs = 16;
	mmc->max_seg_size = MAX_REQUEST;
	mmc->max_req_size = MAX_REQUEST;
	mmc->max_blk_count = MAX_REQUEST / 512;
	mmc->max_blk_size = 512;
	mmc->max_busy_timeout = 1000;
	ret = mmc_of_parse(mmc);
	if (ret)
		return ret;
	if (mmc->caps & MMC_CAP_8_BIT_DATA)
		return -EINVAL;
	if (host->removable) {
		if (!(mmc->caps2 & MMC_CAP2_NO_SDIO) || !(mmc->caps2 & MMC_CAP2_NO_MMC) ||
		    mmc->caps2 & MMC_CAP2_NO_SD ||
		    (!(mmc->caps & MMC_CAP_NEEDS_POLL) && mmc_gpio_get_cd(mmc) == -ENOSYS) ||
		    mmc->caps & (MMC_CAP_SDIO_IRQ | MMC_CAP_SD_HIGHSPEED | MMC_CAP_UHS) ||
		    !device_property_read_bool(&pdev->dev, "no-1-8-v"))
			return -EINVAL;
		mmc->f_max = min(mmc->f_max, 25000000U);
		ret = mt8377_slot_prepare(&pdev->dev, host);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "Cannot power SD I/O\n");
	}
	host->irq = platform_get_irq_optional(pdev, 0);
	if (host->irq == -ENXIO && !(mmc->caps & MMC_CAP_SDIO_IRQ))
		host->irq = 0;
	else if (host->irq < 0)
		return host->irq;
	if (host->irq) {
		spin_lock_init(&host->irq_lock);
		init_completion(&host->done);
		ret = devm_request_irq(&pdev->dev, host->irq, mt8377_irq,
				       IRQF_NO_AUTOEN, dev_name(&pdev->dev), mmc);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "Cannot request MSDC interrupt\n");
	}
	if (mmc->caps & MMC_CAP_SDIO_IRQ)
		mmc->caps2 |= MMC_CAP2_SDIO_IRQ_NOTHREAD;
	mmc->f_max = min(mmc->f_max, 52000000U);
	ret = mt8377_init_hw(host);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Cannot initialize controller\n");
	if (host->removable) {
		u32 ps;

		ret = readl_poll_timeout(host->base + MSDC_PS, ps,
					 (ps & PS_DAT0) && (ps & PS_CMD), 100, 20000);
		dev_info(&pdev->dev, "SD I/O at 3.3 V, pins %#x, status %#x\n",
			 ps, readl(host->base + SDC_STS));
		if (ret || readl(host->base + SDC_STS) & (STS_SDCBUSY | STS_CMDBUSY))
			return -EBUSY;
	}
	platform_set_drvdata(pdev, mmc);
	dev_info(&pdev->dev, "%s transfers\n", host->dma_enabled ? "DMA" : "PIO");

	/* MMC core holds a runtime reference over every host claim. */
	ret = pm_runtime_set_active(&pdev->dev);
	if (ret)
		return ret;
	pm_runtime_get_noresume(&pdev->dev);
	pm_runtime_set_autosuspend_delay(&pdev->dev, 100);
	pm_runtime_use_autosuspend(&pdev->dev);
	pm_runtime_enable(&pdev->dev);

	ret = mmc_add_host(mmc);
	if (ret) {
		pm_runtime_disable(&pdev->dev);
		pm_runtime_dont_use_autosuspend(&pdev->dev);
		pm_runtime_put_noidle(&pdev->dev);
		pm_runtime_set_suspended(&pdev->dev);
		return ret;
	}

	pm_runtime_put_autosuspend(&pdev->dev);
	return 0;
}

static void mt8377_remove(struct platform_device *pdev)
{
	struct mmc_host *mmc = platform_get_drvdata(pdev);
	struct mt8377_host *host = mmc_priv(mmc);

	pm_runtime_get_sync(&pdev->dev);
	mmc_remove_host(mmc);
	pm_runtime_disable(&pdev->dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_put_noidle(&pdev->dev);
	if (host->clock_enabled)
		writel(0, host->base + MSDC_INTEN);
	/* The slot release action needs register access before clock cleanup. */
	if (!host->removable)
		mt8377_disable_clock(host);
	pm_runtime_set_suspended(&pdev->dev);
}

/* The MMC class has stopped card detection before parent shutdown. */
static void mt8377_shutdown(struct platform_device *pdev)
{
	struct mmc_host *mmc = platform_get_drvdata(pdev);
	struct mt8377_host *host = mmc_priv(mmc);
	int ret;

	if (!host->removable || !host->slot_on)
		return;

	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret < 0) {
		dev_err(&pdev->dev, "SD I/O restore blocked by resume error %d\n", ret);
		return;
	}

	if (readl(host->base + SDC_STS) & STS_CMDBUSY ||
	    readl(host->base + MSDC_DMA_CFG) & DMA_ACTIVE) {
		dev_err(&pdev->dev, "SD controller busy on shutdown\n");
	} else {
		writel(0, host->base + MSDC_INTEN);
		devm_release_action(&pdev->dev, mt8377_slot_release, host);
	}
	pm_runtime_put_noidle(&pdev->dev);
}

static const struct of_device_id mt8377_match[] = {
	{ .compatible = "mediatek,mt8377-mmc" },
	{ .compatible = "mediatek,mt6577-mmc" },
	{}
};
MODULE_DEVICE_TABLE(of, mt8377_match);

static struct platform_driver mt8377_driver = {
	.probe = mt8377_probe,
	.remove = mt8377_remove,
	.shutdown = mt8377_shutdown,
	.driver = {
		.name = "mt8377-mmc",
		.pm = pm_ptr(&mt8377_mmc_pm),
		.of_match_table = mt8377_match,
	},
};
module_platform_driver(mt8377_driver);

MODULE_DESCRIPTION("MediaTek MT8377 MMC and SDIO host");
MODULE_LICENSE("GPL");
