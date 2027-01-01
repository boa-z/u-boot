// SPDX-License-Identifier: GPL-2.0-only
/*
 * ArtInChip D21x and D33x SD host, read-only PIO.
 * Register layout and clock sequencing follow Linux artinchip-d21x-sdmc.c
 * and ArtInChip Luban's U-Boot artinchip_mmc driver.
 */
#include <clk.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <mmc.h>
#include <reset.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/iopoll.h>

#define SDMC_BLOCKS		0x000
#define SDMC_BLKSIZE		0x004
#define SDMC_ARG		0x008
#define SDMC_CMD		0x00c
#define CMD_START		BIT(31)
#define CMD_HOLD		BIT(29)
#define CMD_CLOCK		BIT(21)
#define CMD_INIT		BIT(15)
#define CMD_STOP		BIT(14)
#define CMD_WAIT_DATA		BIT(13)
#define CMD_DATA		BIT(9)
#define CMD_CRC			BIT(8)
#define CMD_LONG		BIT(7)
#define CMD_RESP		BIT(6)
#define SDMC_RESP		0x010
#define SDMC_TIMEOUT		0x020
#define SDMC_CARD_BYTES		0x024
#define SDMC_HOST_BYTES		0x028
#define SDMC_STATUS		0x02c
#define FIFO_COUNT		GENMASK(29, 17)
#define DATA_BUSY		BIT(9)
#define FIFO_EMPTY		BIT(2)
#define SDMC_CTRL		0x030
#define RESET_FIFO		BIT(1)
#define RESET_ALL		GENMASK(2, 0)
#define SDMC_CLOCK		0x034
#define CLK_ENABLE		BIT(0)
#define SDMC_BUS		0x038
#define BUS_4BIT		BIT(28)
#define SDMC_MASK		0x03c
#define SDMC_RAW		0x044
#define RESP_ERROR		BIT(1)
#define CMD_DONE		BIT(2)
#define DATA_DONE		BIT(3)
#define RESP_CRC		BIT(6)
#define DATA_CRC		BIT(7)
#define RESP_TIMEOUT		BIT(8)
#define DATA_TIMEOUT		GENMASK(10, 9)
#define FIFO_ERROR		BIT(11)
#define HOST_LOCK		BIT(12)
#define DATA_FRAMING		(BIT(13) | BIT(15))
#define CMD_ERRORS		(RESP_ERROR | RESP_CRC | RESP_TIMEOUT | HOST_LOCK)
#define SDMC_DELAY		0x104
#define EXT_DIV2		BIT(30)
#define DRIVE_270		GENMASK(29, 28)
#define SDMC_FIFO		0x200

#define SDMC_MAX_BLOCKS		8
#define SDMC_MAX_HZ		50000000

struct d21x_sdmc_plat {
	struct mmc_config cfg;
	struct mmc mmc;
};

struct d21x_sdmc {
	void __iomem *base;
	struct clk *clk;
	struct reset_ctl *rst;
	ulong rate;
	int ios_error;
};

static int d21x_reset(struct d21x_sdmc *sd)
{
	u32 val;
	int ret;

	writel(0, sd->base + SDMC_MASK);
	writel(RESET_ALL, sd->base + SDMC_CTRL);
	ret = readl_poll_timeout(sd->base + SDMC_CTRL, val, !(val & RESET_ALL), 100000);
	if (ret)
		return ret;
	writel(~0U, sd->base + SDMC_RAW);
	writel(~0U, sd->base + SDMC_TIMEOUT);
	return 0;
}

static int d21x_clock(struct d21x_sdmc *sd, u32 value)
{
	u32 val;

	writel(value, sd->base + SDMC_CLOCK);
	writel(CMD_START | CMD_WAIT_DATA | CMD_CLOCK, sd->base + SDMC_CMD);
	return readl_poll_timeout(sd->base + SDMC_CMD, val, !(val & CMD_START), 100000);
}

static int d21x_set_ios(struct udevice *dev)
{
	struct d21x_sdmc *sd = dev_get_priv(dev);
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	ulong div;

	sd->ios_error = d21x_clock(sd, 0);
	if (sd->ios_error || mmc->clk_disable || !mmc->clock)
		return sd->ios_error;

	/* The external divide-by-two stage precedes the 2 * div prescaler. */
	div = DIV_ROUND_UP(sd->rate, 4 * mmc->clock);
	if (!div || div > 255) {
		sd->ios_error = -ERANGE;
		return sd->ios_error;
	}
	writel(mmc->bus_width == 4 ? BUS_4BIT : 0, sd->base + SDMC_BUS);
	writel(EXT_DIV2 | DRIVE_270, sd->base + SDMC_DELAY);
	sd->ios_error = d21x_clock(sd, (div << 8) | CLK_ENABLE);
	return sd->ios_error;
}

static int d21x_command(struct d21x_sdmc *sd, struct mmc_cmd *cmd, bool data)
{
	u32 val = CMD_START | CMD_HOLD | cmd->cmdidx;
	u32 status;
	int ret;

	if (cmd->cmdidx == MMC_CMD_GO_IDLE_STATE)
		val |= CMD_INIT | CMD_STOP;
	else if (cmd->cmdidx == MMC_CMD_STOP_TRANSMISSION)
		val |= CMD_STOP;
	else if (data)
		val |= CMD_DATA | CMD_WAIT_DATA;
	if (cmd->resp_type & MMC_RSP_PRESENT)
		val |= CMD_RESP;
	if (cmd->resp_type & MMC_RSP_136)
		val |= CMD_LONG;
	if (cmd->resp_type & MMC_RSP_CRC)
		val |= CMD_CRC;

	writel(~0U, sd->base + SDMC_RAW);
	writel(cmd->cmdarg, sd->base + SDMC_ARG);
	writel(val, sd->base + SDMC_CMD);
	ret = readl_poll_timeout(sd->base + SDMC_RAW, status,
				 status & (CMD_DONE | CMD_ERRORS), 250000);
	if (ret || (status & RESP_TIMEOUT))
		return -ETIMEDOUT;
	if (status & RESP_CRC)
		return -EILSEQ;
	if (status & CMD_ERRORS)
		return -EIO;
	writel(CMD_DONE, sd->base + SDMC_RAW);
	if (val & CMD_LONG) {
		for (int i = 0; i < 4; i++)
			cmd->response[i] = readl(sd->base + SDMC_RESP + 4 * (3 - i));
	} else if (val & CMD_RESP) {
		cmd->response[0] = readl(sd->base + SDMC_RESP);
	}
	if (cmd->resp_type & MMC_RSP_BUSY)
		return readl_poll_timeout(sd->base + SDMC_STATUS, status,
					  !(status & DATA_BUSY), 1000000);
	return 0;
}

static int d21x_read(struct d21x_sdmc *sd, struct mmc_data *data)
{
	uint left = data->blocks * data->blocksize;
	ulong start = timer_get_us();
	char *dest = data->dest;

	/* DATA_DONE may precede the final FIFO read. Bound the whole transfer. */
	while (timer_get_us() - start < 1000000) {
		u32 status = readl(sd->base + SDMC_RAW);
		u32 fifo, words;

		if (status & DATA_TIMEOUT)
			return -ETIMEDOUT;
		if (status & (FIFO_ERROR | HOST_LOCK))
			return -EIO;
		if (status & (DATA_CRC | DATA_FRAMING))
			return -EILSEQ;
		if (!left && (status & DATA_DONE))
			return 0;
		if (!left)
			continue;
		fifo = readl(sd->base + SDMC_STATUS);
		if (fifo & FIFO_EMPTY)
			continue;

		/* Drain this snapshot before polling the timer and IRQs again. */
		words = FIELD_GET(FIFO_COUNT, fifo);
		while (words-- && left) {
			__le32 word = cpu_to_le32(readl(sd->base + SDMC_FIFO));

			if (left < sizeof(word)) {
				memcpy(dest, &word, left);
				left = 0;
				break;
			}
			memcpy(dest, &word, sizeof(word));
			dest += sizeof(word);
			left -= sizeof(word);
		}
	}
	return -ETIMEDOUT;
}

static int d21x_send_cmd(struct udevice *dev, struct mmc_cmd *cmd, struct mmc_data *data)
{
	struct d21x_sdmc *sd = dev_get_priv(dev);
	bool issued = false;
	int ret;

	if (sd->ios_error)
		return sd->ios_error;
	if (cmd->cmdidx == MMC_CMD_SEND_OP_COND)
		return -EOPNOTSUPP;
	if (cmd->cmdidx == MMC_CMD_ERASE || cmd->cmdidx == MMC_CMD_WRITE_SINGLE_BLOCK ||
	    cmd->cmdidx == MMC_CMD_WRITE_MULTIPLE_BLOCK || (data && data->flags != MMC_DATA_READ))
		return -EROFS;
	if (data) {
		u32 val;

		if (!data->dest || !data->blocks || data->blocks > SDMC_MAX_BLOCKS ||
		    !data->blocksize || data->blocksize > 512)
			return -EINVAL;
		ret = readl_poll_timeout(sd->base + SDMC_STATUS, val,
					 !(val & DATA_BUSY), 500000);
		if (ret)
			goto recover;
		writel(data->blocksize, sd->base + SDMC_BLKSIZE);
		writel(data->blocks, sd->base + SDMC_BLOCKS);
		writel(RESET_FIFO, sd->base + SDMC_CTRL);
		ret = readl_poll_timeout(sd->base + SDMC_CTRL, val,
					 !(val & RESET_FIFO), 100000);
		if (ret)
			goto recover;
	}
	issued = true;
	ret = d21x_command(sd, cmd, data);
	if (!ret && data)
		ret = d21x_read(sd, data);
	if (!ret)
		return 0;

recover:
	/* Capture sticky state before CMD12 or reset clears it. */
	if (data || cmd->cmdidx == MMC_CMD_SET_BLOCKLEN ||
	    cmd->cmdidx == MMC_CMD_STOP_TRANSMISSION)
		dev_err(dev, "CMD%u arg=%08x err=%d raw=%08x status=%08x card=%u host=%u\n",
			cmd->cmdidx, cmd->cmdarg, ret, readl(sd->base + SDMC_RAW),
			readl(sd->base + SDMC_STATUS), readl(sd->base + SDMC_CARD_BYTES),
			readl(sd->base + SDMC_HOST_BYTES));
	/* The core only stops successful multi-block requests. */
	if (issued && cmd->cmdidx == MMC_CMD_READ_MULTIPLE_BLOCK) {
		struct mmc_cmd stop = {
			.cmdidx = MMC_CMD_STOP_TRANSMISSION,
			.resp_type = MMC_RSP_R1b,
		};

		d21x_command(sd, &stop, false);
	}
	sd->ios_error = d21x_reset(sd);
	if (!sd->ios_error)
		d21x_set_ios(dev);
	return ret;
}

static int d21x_get_wp(struct udevice *dev)
{
	return 1;
}

static int d21x_bind(struct udevice *dev)
{
	struct d21x_sdmc_plat *plat = dev_get_plat(dev);

	return mmc_bind(dev, &plat->mmc, &plat->cfg);
}

static int d21x_remove(struct udevice *dev)
{
	struct d21x_sdmc *sd = dev_get_priv(dev);
	int ret;

	ret = reset_assert(sd->rst);
	return ret ? ret : clk_disable(sd->clk);
}

static int d21x_probe(struct udevice *dev)
{
	struct d21x_sdmc_plat *plat = dev_get_plat(dev);
	struct mmc_uclass_priv *uc = dev_get_uclass_priv(dev);
	struct mmc_config *cfg = &plat->cfg;
	struct d21x_sdmc *sd = dev_get_priv(dev);
	fdt_size_t size;
	int ret;

	sd->base = dev_read_addr_size_index_ptr(dev, 0, &size);
	if (!sd->base || size < SDMC_FIFO + sizeof(u32))
		return -EINVAL;
	sd->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sd->clk))
		return PTR_ERR(sd->clk);
	sd->rst = devm_reset_control_get_by_index(dev, 0);
	if (IS_ERR(sd->rst))
		return PTR_ERR(sd->rst);
	if (dev_get_driver_data(dev))
		sd->rate = clk_set_rate(sd->clk, dev_get_driver_data(dev));
	else
		sd->rate = clk_get_rate(sd->clk);
	if (IS_ERR_VALUE(sd->rate))
		return (long)sd->rate;
	if (!sd->rate)
		return -EINVAL;
	cfg->name = dev->name;
	cfg->voltages = MMC_VDD_32_33 | MMC_VDD_33_34;
	cfg->f_min = DIV_ROUND_UP(sd->rate, 4 * 255);
	cfg->f_max = SDMC_MAX_HZ;
	cfg->b_max = SDMC_MAX_BLOCKS;
	ret = mmc_of_parse(dev, cfg);
	if (ret)
		return ret;
	cfg->host_caps &= MMC_MODE_1BIT | MMC_MODE_4BIT | MMC_CAP(SD_HS) |
			  MMC_CAP_NEEDS_POLL;
	cfg->f_max = min_t(uint, cfg->f_max, min_t(ulong, SDMC_MAX_HZ, sd->rate / 4));
	if (cfg->f_max < cfg->f_min || cfg->f_min > 400000)
		return -ERANGE;
	ret = clk_enable(sd->clk);
	if (ret)
		return ret;
	ret = reset_deassert(sd->rst);
	if (ret) {
		clk_disable(sd->clk);
		return ret;
	}
	ret = d21x_reset(sd);
	if (ret) {
		d21x_remove(dev);
		return ret;
	}
	uc->mmc = &plat->mmc;
	return 0;
}

static const struct dm_mmc_ops d21x_sdmc_ops = {
	.send_cmd = d21x_send_cmd,
	.set_ios = d21x_set_ios,
	.get_wp = d21x_get_wp,
};

static const struct udevice_id d21x_sdmc_ids[] = {
	{ .compatible = "artinchip,d213-sdmc" },
	{ .compatible = "artinchip,d33x-sdmc", .data = 50000000 },
	{ }
};

U_BOOT_DRIVER(d21x_sdmc) = {
	.name = "d21x_sdmc",
	.id = UCLASS_MMC,
	.of_match = d21x_sdmc_ids,
	.ops = &d21x_sdmc_ops,
	.bind = d21x_bind,
	.probe = d21x_probe,
	.remove = d21x_remove,
	.priv_auto = sizeof(struct d21x_sdmc),
	.plat_auto = sizeof(struct d21x_sdmc_plat),
};
