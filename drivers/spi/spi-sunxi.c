/*
 * (C) Copyright 2017 Whitebox Systems / Northend Systems B.V.
 * S.J.R. van Schaik <stephan@whiteboxsystems.nl>
 * M.B.W. Wajer <merlijn@whiteboxsystems.nl>
 *
 * (C) Copyright 2017 Olimex Ltd..
 * Stefan Mavrodiev <stefan@olimex.com>
 *
 * Based on linux spi driver. Original copyright follows:
 * linux/drivers/spi/spi-sun4i.c
 *
 * Copyright (C) 2012 - 2014 Allwinner Tech
 * Pan Nan <pannan@allwinnertech.com>
 *
 * Copyright (C) 2014 Maxime Ripard
 * Maxime Ripard <maxime.ripard@free-electrons.com>
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */

#include <clk.h>
#include <dm.h>
#include <dma.h>
#include <log.h>
#include <spi.h>
#include <spi-mem.h>
#include <errno.h>
#include <fdt_support.h>
#include <reset.h>
#include <wait_bit.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>

#include <asm/bitops.h>
#include <asm/io.h>

#include <linux/iopoll.h>

/* sun4i spi registers */
#define SUN4I_RXDATA_REG 0x00
#define SUN4I_TXDATA_REG 0x04
#define SUN4I_CTL_REG 0x08
#define SUN4I_CLK_CTL_REG 0x1c
#define SUN4I_BURST_CNT_REG 0x20
#define SUN4I_XMIT_CNT_REG 0x24
#define SUN4I_FIFO_STA_REG 0x28

/* sun6i spi registers */
#define SUN6I_GBL_CTL_REG 0x04
#define SUN6I_TFR_CTL_REG 0x08
#define SUN6I_INT_CTL_REG 0x10
#define SUN6I_INT_STA_REG 0x14
#define SUN6I_FIFO_CTL_REG 0x18
#define SUN6I_FIFO_STA_REG 0x1c
#define SUN6I_CLK_CTL_REG 0x24
#define SUN6I_BURST_CNT_REG 0x30
#define SUN6I_XMIT_CNT_REG 0x34
#define SUN6I_BURST_CTL_REG 0x38
#define SUN6I_TXDATA_REG 0x200
#define SUN6I_RXDATA_REG 0x300

#define D21X_SPI_FIFO_ERRORS GENMASK(10, 8)
#define D21X_SPI_RX_DRQ BIT(8)
#define D21X_SPI_QUAD BIT(29)
#define D21X_SPI_DMA \
	(IS_ENABLED(CONFIG_SPL_BUILD) && IS_ENABLED(CONFIG_D21X_DMA))

/* sun spi bits */
#define SUN4I_CTL_ENABLE BIT(0)
#define SUN4I_CTL_MASTER BIT(1)
#define SUN4I_CLK_CTL_CDR2_MASK 0xff
#define SUN4I_CLK_CTL_CDR2(div) ((div) & SUN4I_CLK_CTL_CDR2_MASK)
#define SUN4I_CLK_CTL_CDR1_MASK 0xf
#define SUN4I_CLK_CTL_CDR1(div) (((div) & SUN4I_CLK_CTL_CDR1_MASK) << 8)
#define SUN4I_CLK_CTL_DRS BIT(12)
#define SUN4I_MAX_XFER_SIZE 0xffffff
#define SUN4I_BURST_CNT(cnt) ((cnt) & SUN4I_MAX_XFER_SIZE)
#define SUN4I_XMIT_CNT(cnt) ((cnt) & SUN4I_MAX_XFER_SIZE)
#define SUN4I_FIFO_STA_RF_CNT_BITS 0

#ifdef CONFIG_MACH_SUNIV
/* the AHB clock, which we programmed to be 1/3 of PLL_PERIPH@600MHz */
#define SUNXI_INPUT_CLOCK 200000000 /* 200 MHz */
#define SUN4I_SPI_MAX_RATE (SUNXI_INPUT_CLOCK / 2)
#else
/* the SPI mod clock, defaulting to be 1/1 of the HOSC@24MHz */
#define SUNXI_INPUT_CLOCK 24000000 /* 24 MHz */
#define SUN4I_SPI_MAX_RATE SUNXI_INPUT_CLOCK
#endif
#define SUN4I_SPI_MIN_RATE 3000
#define SUN4I_SPI_DEFAULT_RATE 1000000
#define SUN4I_SPI_TIMEOUT_MS 1000

#define SPI_REG(priv, reg) ((priv)->base + (priv)->variant->regs[reg])
#define SPI_BIT(priv, bit) ((priv)->variant->bits[bit])
#define SPI_CS(priv, cs)                           \
	(((cs) << SPI_BIT(priv, SPI_TCR_CS_SEL)) & \
	 SPI_BIT(priv, SPI_TCR_CS_MASK))

/* sun spi register set */
enum sun4i_spi_regs {
	SPI_GCR,
	SPI_TCR,
	SPI_FCR,
	SPI_FSR,
	SPI_CCR,
	SPI_BC,
	SPI_TC,
	SPI_BCTL,
	SPI_TXD,
	SPI_RXD,
};

/* sun spi register bits */
enum sun4i_spi_bits {
	SPI_GCR_TP,
	SPI_GCR_SRST,
	SPI_TCR_CPHA,
	SPI_TCR_CPOL,
	SPI_TCR_CS_ACTIVE_LOW,
	SPI_TCR_CS_SEL,
	SPI_TCR_CS_MASK,
	SPI_TCR_XCH,
	SPI_TCR_CS_MANUAL,
	SPI_TCR_CS_LEVEL,
	SPI_TCR_SDC,
	SPI_TCR_SDM,
	SPI_FCR_TF_RST,
	SPI_FCR_RF_RST,
	SPI_FSR_RF_CNT_MASK,
};

struct sun4i_spi_variant {
	const unsigned long *regs;
	const u32 *bits;
	u32 fifo_depth;
	bool has_soft_reset;
	bool has_burst_ctl;
	bool has_clk_ctl;
	bool combined_clock;
};

struct sun4i_spi_plat {
	struct sun4i_spi_variant *variant;
	void __iomem *base;
};

struct sun4i_spi_priv {
	struct sun4i_spi_variant *variant;
	struct clk clk_ahb, clk_mod;
	struct reset_ctl reset;
#if D21X_SPI_DMA
	struct dma rx_dma;
#endif
	bool dma_ready;
	u32 reported_hz;
	u32 programmed_hz;
	void __iomem *base;
	ulong input_clock;
	u32 freq;
	u32 mode;

	const u8 *tx_buf;
	u8 *rx_buf;
};

static inline void sun4i_spi_drain_fifo(struct sun4i_spi_priv *priv, int len)
{
	u8 byte;

	while (len--) {
		byte = readb(SPI_REG(priv, SPI_RXD));
		if (priv->rx_buf)
			*priv->rx_buf++ = byte;
	}
}

static inline void sun4i_spi_fill_fifo(struct sun4i_spi_priv *priv, int len)
{
	u8 byte;

	while (len--) {
		byte = priv->tx_buf ? *priv->tx_buf++ : 0;
		writeb(byte, SPI_REG(priv, SPI_TXD));
	}
}

static void sun4i_spi_set_cs(struct udevice *bus, u8 cs, bool enable)
{
	struct sun4i_spi_priv *priv = dev_get_priv(bus);
	u32 reg;

	reg = readl(SPI_REG(priv, SPI_TCR));

	reg &= ~SPI_BIT(priv, SPI_TCR_CS_MASK);
	reg |= SPI_CS(priv, cs);

	if (enable)
		reg &= ~SPI_BIT(priv, SPI_TCR_CS_LEVEL);
	else
		reg |= SPI_BIT(priv, SPI_TCR_CS_LEVEL);

	writel(reg, SPI_REG(priv, SPI_TCR));
}

static inline int sun4i_spi_set_clock(struct udevice *dev, bool enable)
{
	struct sun4i_spi_priv *priv = dev_get_priv(dev);
	int ret;

	if (priv->variant->combined_clock) {
		if (enable) {
			ret = clk_enable(&priv->clk_mod);
			if (ret)
				return ret;
			ret = reset_deassert(&priv->reset);
			if (ret) {
				clk_disable(&priv->clk_mod);
				return ret;
			}
		}
		/* Polling transfers must not leave a completion for the next OS. */
		writel(0, priv->base + SUN6I_INT_CTL_REG);
		writel(~0U, priv->base + SUN6I_INT_STA_REG);
		if (!enable) {
			reset_assert(&priv->reset);
			clk_disable(&priv->clk_mod);
		}
		return 0;
	}

	if (!enable) {
		clk_disable(&priv->clk_ahb);
		clk_disable(&priv->clk_mod);
		if (reset_valid(&priv->reset))
			reset_assert(&priv->reset);
		return 0;
	}

	ret = clk_enable(&priv->clk_ahb);
	if (ret) {
		dev_err(dev, "failed to enable ahb clock (ret=%d)\n", ret);
		return ret;
	}

	ret = clk_enable(&priv->clk_mod);
	if (ret) {
		dev_err(dev, "failed to enable mod clock (ret=%d)\n", ret);
		goto err_ahb;
	}

	if (reset_valid(&priv->reset)) {
		ret = reset_deassert(&priv->reset);
		if (ret) {
			dev_err(dev, "failed to deassert reset\n");
			goto err_mod;
		}
	}

	return 0;

err_mod:
	clk_disable(&priv->clk_mod);
err_ahb:
	clk_disable(&priv->clk_ahb);
	return ret;
}

static void sun4i_spi_set_speed_mode(struct udevice *dev)
{
	struct sun4i_spi_priv *priv = dev_get_priv(dev);
	unsigned int div, div_cdr2;
	u32 reg;

	/*
	 * The uclass should take care that this won't happen. But anyway,
	 * avoid a div-by-zero exception.
	 */
	if (!priv->freq)
		return;

	/*
	 * Setup clock divider.
	 *
	 * We have two choices there. Either we can use the clock
	 * divide rate 1, which is calculated thanks to this formula:
	 * SPI_CLK = MOD_CLK / (2 ^ (cdr + 1))
	 * Or for sun6i/sun8i variants:
	 * SPI_CLK = MOD_CLK / (2 ^ cdr)
	 * Or we can use CDR2, which is calculated with the formula:
	 * SPI_CLK = MOD_CLK / (2 * (cdr + 1))
	 * Whether we use the former or the latter is set through the
	 * DRS bit.
	 *
	 * First try CDR2, and if we can't reach the expected
	 * frequency, fall back to CDR1.
	 * There is one exception if the requested clock is the input
	 * clock. In that case we always use CDR1 because we'll get a
	 * 1:1 ration for sun6i/sun8i variants.
	 */

	/* D21x keeps CCR across bus releases. TCR is rebuilt on each claim. */
	if (priv->variant->combined_clock && priv->programmed_hz == priv->freq)
		goto mode;

	div = DIV_ROUND_UP(priv->input_clock, priv->freq);
	div_cdr2 = DIV_ROUND_UP(div, 2);
	reg = readl(SPI_REG(priv, SPI_CCR));

	if (div != 1 && (div_cdr2 <= (SUN4I_CLK_CTL_CDR2_MASK + 1))) {
		reg &= ~(SUN4I_CLK_CTL_CDR2_MASK | SUN4I_CLK_CTL_DRS);
		reg |= SUN4I_CLK_CTL_CDR2(div_cdr2 - 1) | SUN4I_CLK_CTL_DRS;
	} else {
		div = fls(div - 1);
		/* The F1C100s encodes the divider as 2^(n+1) */
		if (IS_ENABLED(CONFIG_MACH_SUNIV))
			div--;
		reg &= ~((SUN4I_CLK_CTL_CDR1_MASK << 8) | SUN4I_CLK_CTL_DRS);
		reg |= SUN4I_CLK_CTL_CDR1(div);
	}

	writel(reg, SPI_REG(priv, SPI_CCR));
	priv->programmed_hz = priv->freq;
mode:

	reg = readl(SPI_REG(priv, SPI_TCR));
	reg &= ~(SPI_BIT(priv, SPI_TCR_CPOL) | SPI_BIT(priv, SPI_TCR_CPHA));

	if (priv->mode & SPI_CPOL)
		reg |= SPI_BIT(priv, SPI_TCR_CPOL);

	if (priv->mode & SPI_CPHA)
		reg |= SPI_BIT(priv, SPI_TCR_CPHA);

	writel(reg, SPI_REG(priv, SPI_TCR));
}

static int sun4i_spi_claim_bus(struct udevice *dev)
{
	struct sun4i_spi_priv *priv = dev_get_priv(dev->parent);
	int ret;

	if (!priv->variant->combined_clock) {
		ret = sun4i_spi_set_clock(dev->parent, true);
		if (ret)
			return ret;
	} else {
		/* Full-duplex FIFO polling needs RX enabled even for dummy TX. */
		writel(SPI_BIT(priv, SPI_TCR_CS_MANUAL) |
			       SPI_BIT(priv, SPI_TCR_CS_LEVEL) |
			       SPI_BIT(priv, SPI_TCR_CS_ACTIVE_LOW),
		       SPI_REG(priv, SPI_TCR));
		writel(0, SPI_REG(priv, SPI_FCR));
	}

	setbits_le32(SPI_REG(priv, SPI_GCR), SUN4I_CTL_ENABLE |
						     SUN4I_CTL_MASTER |
						     SPI_BIT(priv, SPI_GCR_TP));

	if (priv->variant->has_soft_reset)
		setbits_le32(SPI_REG(priv, SPI_GCR),
			     SPI_BIT(priv, SPI_GCR_SRST));

	setbits_le32(SPI_REG(priv, SPI_TCR),
		     SPI_BIT(priv, SPI_TCR_CS_MANUAL) |
			     SPI_BIT(priv, SPI_TCR_CS_ACTIVE_LOW));

	if (priv->variant->has_clk_ctl) {
		sun4i_spi_set_speed_mode(dev->parent);
	} else {
		/*
		 * At this moment there is no ability to change input clock.
		 * Therefore, we can only use default HOSC@24MHz clock and
		 * set SPI sampling mode to normal
		 */
		clrsetbits_le32(SPI_REG(priv, SPI_TCR),
				SPI_BIT(priv, SPI_TCR_SDC) |
					SPI_BIT(priv, SPI_TCR_SDM),
				SPI_BIT(priv, SPI_TCR_SDM));
	}

	return 0;
}

static int sun4i_spi_release_bus(struct udevice *dev)
{
	struct sun4i_spi_priv *priv = dev_get_priv(dev->parent);

	clrbits_le32(SPI_REG(priv, SPI_GCR), SUN4I_CTL_ENABLE);

	if (priv->variant->combined_clock)
		writel(~0U, priv->base + SUN6I_INT_STA_REG);
	else
		sun4i_spi_set_clock(dev->parent, false);

	return 0;
}

static int sun4i_spi_xfer(struct udevice *dev, unsigned int bitlen,
			  const void *dout, void *din, unsigned long flags)
{
	struct udevice *bus = dev->parent;
	struct sun4i_spi_priv *priv = dev_get_priv(bus);
	struct dm_spi_slave_plat *slave_plat = dev_get_parent_plat(dev);

	u32 rst, val, len = bitlen / 8;
	u8 nbytes;
	int ret;

	priv->tx_buf = dout;
	priv->rx_buf = din;

	if (bitlen % 8) {
		debug("%s: non byte-aligned SPI transfer.\n", __func__);
		return -ENAVAIL;
	}

	if (flags & SPI_XFER_BEGIN)
		sun4i_spi_set_cs(bus, slave_plat->cs[0], true);

	/* The combined-clock variant latches FIFO errors across exchanges. */
	if (priv->variant->combined_clock)
		writel(~0U, priv->base + SUN6I_INT_STA_REG);
	/* Reset FIFOs */
	rst = SPI_BIT(priv, SPI_FCR_RF_RST) | SPI_BIT(priv, SPI_FCR_TF_RST);
	setbits_le32(SPI_REG(priv, SPI_FCR), rst);
	ret = readl_poll_timeout(SPI_REG(priv, SPI_FCR), val, !(rst & val), 20);
	if (ret) {
		sun4i_spi_set_cs(bus, slave_plat->cs[0], false);
		return -EBUSY;
	}

	while (len) {
		/* Setup the transfer now... */
		nbytes = min(len, (priv->variant->fifo_depth - 1));

		/* Setup the counters */
		writel(SUN4I_BURST_CNT(nbytes), SPI_REG(priv, SPI_BC));
		writel(SUN4I_XMIT_CNT(nbytes), SPI_REG(priv, SPI_TC));

		if (priv->variant->has_burst_ctl)
			writel(SUN4I_BURST_CNT(nbytes),
			       SPI_REG(priv, SPI_BCTL));

		/* Fill the TX FIFO */
		sun4i_spi_fill_fifo(priv, nbytes);

		/* Start the transfer */
		setbits_le32(SPI_REG(priv, SPI_TCR),
			     SPI_BIT(priv, SPI_TCR_XCH));

		/* Wait for the transfer to be done */
		ret = wait_for_bit_le32((const void *)SPI_REG(priv, SPI_TCR),
					SPI_BIT(priv, SPI_TCR_XCH), false,
					SUN4I_SPI_TIMEOUT_MS, false);
		if (ret < 0) {
			printf("ERROR: sun4i_spi: Timeout transferring data\n");
			sun4i_spi_set_cs(bus, slave_plat->cs[0], false);
			return ret;
		}

		/* Drain the RX FIFO */
		sun4i_spi_drain_fifo(priv, nbytes);

		len -= nbytes;
	}

	if (flags & SPI_XFER_END)
		sun4i_spi_set_cs(bus, slave_plat->cs[0], false);

	return 0;
}

static int sun4i_spi_set_speed(struct udevice *dev, uint speed)
{
	struct sun4i_spi_priv *priv = dev_get_priv(dev);

	if (priv->variant->combined_clock)
		speed = min_t(ulong, speed, priv->input_clock);
	else if (speed > SUN4I_SPI_MAX_RATE)
		speed = SUN4I_SPI_MAX_RATE;

	if (speed < SUN4I_SPI_MIN_RATE)
		speed = SUN4I_SPI_MIN_RATE;

	priv->freq = speed;

	return 0;
}

static int sun4i_spi_set_mode(struct udevice *dev, uint mode)
{
	struct sun4i_spi_priv *priv = dev_get_priv(dev);

	priv->mode = mode;

	return 0;
}

static const struct dm_spi_ops sun4i_spi_ops = {
	.claim_bus = sun4i_spi_claim_bus,
	.release_bus = sun4i_spi_release_bus,
	.xfer = sun4i_spi_xfer,
	.set_speed = sun4i_spi_set_speed,
	.set_mode = sun4i_spi_set_mode,
};

static int d21x_spi_remove(struct udevice *bus)
{
#if D21X_SPI_DMA
	struct sun4i_spi_priv *priv = dev_get_priv(bus);

	if (priv->dma_ready)
		dma_free(&priv->rx_dma);
#endif
	return sun4i_spi_set_clock(bus, false);
}

static bool d21x_spi_supports_op(struct spi_slave *slave,
				 const struct spi_mem_op *op)
{
	/* D21x changes width only after the single-lane header. */
	if (op->cmd.buswidth != 1 || op->addr.nbytes > sizeof(op->addr.val) ||
	    (op->addr.nbytes && op->addr.buswidth != 1) ||
	    (op->dummy.nbytes && op->dummy.buswidth != 1) ||
	    op->dummy.nbytes > 16)
		return false;
	if (op->data.dir != SPI_MEM_NO_DATA && op->data.buswidth != 1 &&
	    !(op->data.dir == SPI_MEM_DATA_IN && op->data.buswidth == 4))
		return false;

	return spi_mem_default_supports_op(slave, op);
}

static int d21x_spi_adjust_op_size(struct spi_slave *slave,
				   struct spi_mem_op *op)
{
	op->data.nbytes = min_t(u32, op->data.nbytes, SUN4I_MAX_XFER_SIZE);
	return 0;
}

static int d21x_spi_read_fifo(struct sun4i_spi_priv *priv, u8 *buf, u32 len)
{
	u32 count;
	int ret;

	/* GCR.PAUSE stalls SCLK when the RX FIFO is full. */
	while (len) {
		ret = readl_poll_timeout(SPI_REG(priv, SPI_FSR), count,
					 count & SPI_BIT(priv,
							 SPI_FSR_RF_CNT_MASK),
					 SUN4I_SPI_TIMEOUT_MS * 1000);
		if (ret)
			return ret;
		count &= SPI_BIT(priv, SPI_FSR_RF_CNT_MASK);
		if (count > len || count > priv->variant->fifo_depth)
			return -EIO;
		len -= count;
		while (count >= 4) {
			u32 word = readl(SPI_REG(priv, SPI_RXD));

			memcpy(buf, &word, sizeof(word));
			buf += 4;
			count -= 4;
		}
		while (count--)
			*buf++ = readb(SPI_REG(priv, SPI_RXD));
	}
	return 0;
}

static int d21x_spi_read(struct sun4i_spi_priv *priv,
			 const struct spi_mem_op *op)
{
	void *dst = op->data.buf.in;
	u32 len = op->data.nbytes;
	u32 rst, fcr;
	bool dma = false;
	int ret;

	/* spi_mem_exec_op sends the command/address through a separate FIFO
	 * transfer.  Reset both FIFOs before starting the data phase so a short
	 * OOB read (UBI uses 64 bytes) cannot consume stale RX words left by the
	 * header transaction. */
	writel(~0U, priv->base + SUN6I_INT_STA_REG);
	rst = SPI_BIT(priv, SPI_FCR_RF_RST) | SPI_BIT(priv, SPI_FCR_TF_RST);
	setbits_le32(SPI_REG(priv, SPI_FCR), rst);
	ret = readl_poll_timeout(SPI_REG(priv, SPI_FCR), fcr, !(fcr & rst), 20);
	if (ret)
		return -EBUSY;

#if D21X_SPI_DMA
	dma = priv->dma_ready && len > priv->variant->fifo_depth &&
	      !dma_prepare_rcv_buf(&priv->rx_dma, dst, len);
	if (dma)
		writel(D21X_SPI_RX_DRQ | priv->variant->fifo_depth / 2,
		       SPI_REG(priv, SPI_FCR));
#endif
	writel(len, SPI_REG(priv, SPI_BC));
	writel(0, SPI_REG(priv, SPI_TC));
	writel(op->data.buswidth == 4 ? D21X_SPI_QUAD : 0,
	       SPI_REG(priv, SPI_BCTL));
	setbits_le32(SPI_REG(priv, SPI_TCR), SPI_BIT(priv, SPI_TCR_XCH));
#if D21X_SPI_DMA
	if (dma) {
		ret = dma_receive(&priv->rx_dma, &dst, SPI_REG(priv, SPI_RXD));
		writel(0, SPI_REG(priv, SPI_FCR));
		if (ret != len) {
			if (dma_free(&priv->rx_dma))
				return -EIO;
			priv->dma_ready = false;
			return ret < 0 ? ret : -EIO;
		}
	}
#endif
	if (!dma) {
		ret = d21x_spi_read_fifo(priv, dst, len);
		if (ret)
			return ret;
	}
	ret = wait_for_bit_le32(SPI_REG(priv, SPI_TCR),
				SPI_BIT(priv, SPI_TCR_XCH), false,
				SUN4I_SPI_TIMEOUT_MS, false);
	if (ret)
		return ret;
	if (readl(priv->base + SUN6I_INT_STA_REG) & D21X_SPI_FIFO_ERRORS)
		return -EIO;
	if (IS_ENABLED(CONFIG_SPL_BUILD) && priv->reported_hz != priv->freq &&
	    len > priv->variant->fifo_depth) {
		u32 ccr = readl(SPI_REG(priv, SPI_CCR));
		u32 div;

		if (ccr & SUN4I_CLK_CTL_DRS)
			div = 2 * ((ccr & SUN4I_CLK_CTL_CDR2_MASK) + 1);
		else
			div = BIT((ccr >> 8) & SUN4I_CLK_CTL_CDR1_MASK);
		printf("SPL: SPI input=%lu request=%u CCR=%08x calculated_hz=%lu\n",
		       priv->input_clock, priv->freq, ccr,
		       priv->input_clock / div);
		printf("SPL: SPI read opcode=%02x width=%u %s bytes=%u\n",
		       op->cmd.opcode, op->data.buswidth, dma ? "DMA" : "PIO",
		       len);
		priv->reported_hz = priv->freq;
	}
	return 0;
}

static int d21x_spi_exec_op(struct spi_slave *slave,
			    const struct spi_mem_op *op)
{
	struct udevice *bus = slave->dev->parent;
	struct sun4i_spi_priv *priv = dev_get_priv(bus);
	u8 header[1 + sizeof(op->addr.val) + 16];
	unsigned int i, pos = 0;
	bool retry = D21X_SPI_DMA && priv->dma_ready;
	unsigned int attempts = 0;
	int ret;

	/* The generic SPI MEM path handles commands and single-lane writes. */
	if (op->data.dir != SPI_MEM_DATA_IN || !op->data.nbytes)
		return -EOPNOTSUPP;
	if (op->data.nbytes > SUN4I_MAX_XFER_SIZE)
		return -EMSGSIZE;

	header[pos++] = op->cmd.opcode;
	for (i = op->addr.nbytes; i; i--)
		header[pos++] = op->addr.val >> (8 * (i - 1));
	memset(header + pos, 0xff, op->dummy.nbytes);
	pos += op->dummy.nbytes;

again:
	attempts++;
	ret = sun4i_spi_xfer(slave->dev, pos * 8, header, NULL, SPI_XFER_BEGIN);
	if (!ret)
		ret = d21x_spi_read(priv, op);
	sun4i_spi_set_cs(bus, spi_chip_select(slave->dev), false);
	if (ret) {
		priv->programmed_hz = 0;
		/* A stalled XCH, FIFO error, or aborted short read must not leak
		 * into the next NAND command.  Reset the whole controller before
		 * retrying the operation, including the ordinary PIO path. */
		if (reset_assert(&priv->reset) || reset_deassert(&priv->reset))
			return ret;
		writel(0, priv->base + SUN6I_INT_CTL_REG);
		writel(0, SPI_REG(priv, SPI_FCR));
		clrsetbits_le32(SPI_REG(priv, SPI_TCR),
				SPI_BIT(priv, SPI_TCR_XCH),
				SPI_BIT(priv, SPI_TCR_CS_MANUAL) |
					SPI_BIT(priv, SPI_TCR_CS_ACTIVE_LOW));
		if (attempts < 3) {
			if (retry && priv->dma_ready) {
				printf("SPL: SPI RX DMA failed (%d), retry %u\n",
				       ret, attempts);
#if D21X_SPI_DMA
				dma_free(&priv->rx_dma);
#endif
				priv->dma_ready = false;
				retry = false;
			} else {
				printf("SPL: SPI MEM read failed (%d), retry %u\n",
				       ret, attempts);
			}
			priv->reported_hz = 0;
			ret = sun4i_spi_claim_bus(slave->dev);
			if (!ret)
				goto again;
		}
	}
	return ret;
}

static const struct spi_controller_mem_ops d21x_mem_ops = {
	.supports_op = d21x_spi_supports_op,
	.adjust_op_size = d21x_spi_adjust_op_size,
	.exec_op = d21x_spi_exec_op,
};

static const struct dm_spi_ops d21x_spi_ops = {
	.claim_bus = sun4i_spi_claim_bus,
	.release_bus = sun4i_spi_release_bus,
	.xfer = sun4i_spi_xfer,
	.set_speed = sun4i_spi_set_speed,
	.set_mode = sun4i_spi_set_mode,
	.mem_ops = IS_ENABLED(CONFIG_SPI_MEM) ? &d21x_mem_ops : NULL,
};

static int sun4i_spi_probe(struct udevice *bus)
{
	struct sun4i_spi_plat *plat = dev_get_plat(bus);
	struct sun4i_spi_priv *priv = dev_get_priv(bus);
	int ret;

	priv->variant = plat->variant;
	priv->base = plat->base;
	priv->input_clock = SUNXI_INPUT_CLOCK;
	if (priv->variant->combined_clock) {
		/* The module clock includes the peripheral bus gate. */
		ret = clk_get_by_name(bus, "mod", &priv->clk_mod);
		if (ret)
			return ret;
		priv->input_clock = clk_get_rate(&priv->clk_mod);
		if (IS_ERR_VALUE(priv->input_clock))
			return (long)priv->input_clock;
		if (!priv->input_clock)
			return -EINVAL;
		ret = reset_get_by_index(bus, 0, &priv->reset);
		if (ret)
			return ret;
		/* SPI MEM claims the bus for every NAND status read. */
		ret = sun4i_spi_set_clock(bus, true);
		if (ret)
			return ret;
#if D21X_SPI_DMA
		if (!dma_get_by_name(bus, "rx", &priv->rx_dma)) {
			if (!dma_enable(&priv->rx_dma))
				priv->dma_ready = true;
			else
				dma_free(&priv->rx_dma);
		}
#endif
		return 0;
	}

	ret = clk_get_by_name(bus, "ahb", &priv->clk_ahb);
	if (ret) {
		dev_err(bus, "failed to get ahb clock\n");
		return ret;
	}

	ret = clk_get_by_name(bus, "mod", &priv->clk_mod);
	if (ret) {
		dev_err(bus, "failed to get mod clock\n");
		return ret;
	}

	ret = reset_get_by_index(bus, 0, &priv->reset);
	if (ret && ret != -ENOENT) {
		dev_err(bus, "failed to get reset\n");
		return ret;
	}

	return 0;
}

static int sun4i_spi_of_to_plat(struct udevice *bus)
{
	struct sun4i_spi_plat *plat = dev_get_plat(bus);

	plat->base = dev_read_addr_ptr(bus);
	if (!plat->base)
		return -EINVAL;
	plat->variant = (struct sun4i_spi_variant *)dev_get_driver_data(bus);

	return 0;
}

static const unsigned long sun4i_spi_regs[] = {
	[SPI_GCR] = SUN4I_CTL_REG,     [SPI_TCR] = SUN4I_CTL_REG,
	[SPI_FCR] = SUN4I_CTL_REG,     [SPI_FSR] = SUN4I_FIFO_STA_REG,
	[SPI_CCR] = SUN4I_CLK_CTL_REG, [SPI_BC] = SUN4I_BURST_CNT_REG,
	[SPI_TC] = SUN4I_XMIT_CNT_REG, [SPI_TXD] = SUN4I_TXDATA_REG,
	[SPI_RXD] = SUN4I_RXDATA_REG,
};

static const u32 sun4i_spi_bits[] = {
	[SPI_GCR_TP] = BIT(18),	      [SPI_TCR_CPHA] = BIT(2),
	[SPI_TCR_CPOL] = BIT(3),      [SPI_TCR_CS_ACTIVE_LOW] = BIT(4),
	[SPI_TCR_XCH] = BIT(10),      [SPI_TCR_CS_SEL] = 12,
	[SPI_TCR_CS_MASK] = 0x3000,   [SPI_TCR_CS_MANUAL] = BIT(16),
	[SPI_TCR_CS_LEVEL] = BIT(17), [SPI_FCR_TF_RST] = BIT(8),
	[SPI_FCR_RF_RST] = BIT(9),    [SPI_FSR_RF_CNT_MASK] = GENMASK(6, 0),
};

static const unsigned long sun6i_spi_regs[] = {
	[SPI_GCR] = SUN6I_GBL_CTL_REG,	[SPI_TCR] = SUN6I_TFR_CTL_REG,
	[SPI_FCR] = SUN6I_FIFO_CTL_REG, [SPI_FSR] = SUN6I_FIFO_STA_REG,
	[SPI_CCR] = SUN6I_CLK_CTL_REG,	[SPI_BC] = SUN6I_BURST_CNT_REG,
	[SPI_TC] = SUN6I_XMIT_CNT_REG,	[SPI_BCTL] = SUN6I_BURST_CTL_REG,
	[SPI_TXD] = SUN6I_TXDATA_REG,	[SPI_RXD] = SUN6I_RXDATA_REG,
};

static const u32 sun6i_spi_bits[] = {
	[SPI_GCR_TP] = BIT(7),
	[SPI_GCR_SRST] = BIT(31),
	[SPI_TCR_CPHA] = BIT(0),
	[SPI_TCR_CPOL] = BIT(1),
	[SPI_TCR_CS_ACTIVE_LOW] = BIT(2),
	[SPI_TCR_CS_SEL] = 4,
	[SPI_TCR_CS_MASK] = 0x30,
	[SPI_TCR_CS_MANUAL] = BIT(6),
	[SPI_TCR_CS_LEVEL] = BIT(7),
	[SPI_TCR_SDC] = BIT(11),
	[SPI_TCR_SDM] = BIT(13),
	[SPI_TCR_XCH] = BIT(31),
	[SPI_FCR_RF_RST] = BIT(15),
	[SPI_FCR_TF_RST] = BIT(31),
	[SPI_FSR_RF_CNT_MASK] = GENMASK(7, 0),
};

static const struct sun4i_spi_variant sun4i_a10_spi_variant = {
	.regs = sun4i_spi_regs,
	.bits = sun4i_spi_bits,
	.fifo_depth = 64,
	.has_clk_ctl = true,
};

static const struct sun4i_spi_variant sun6i_a31_spi_variant = {
	.regs = sun6i_spi_regs,
	.bits = sun6i_spi_bits,
	.fifo_depth = 128,
	.has_soft_reset = true,
	.has_burst_ctl = true,
	.has_clk_ctl = true,
};

static const struct sun4i_spi_variant sun8i_h3_spi_variant = {
	.regs = sun6i_spi_regs,
	.bits = sun6i_spi_bits,
	.fifo_depth = 64,
	.has_soft_reset = true,
	.has_burst_ctl = true,
	.has_clk_ctl = true,
};

static const struct sun4i_spi_variant sun50i_r329_spi_variant = {
	.regs = sun6i_spi_regs,
	.bits = sun6i_spi_bits,
	.fifo_depth = 64,
	.has_soft_reset = true,
	.has_burst_ctl = true,
};

static const struct sun4i_spi_variant d21x_spi_variant = {
	.regs = sun6i_spi_regs,
	.bits = sun6i_spi_bits,
	.fifo_depth = 64,
	.has_burst_ctl = true,
	.has_clk_ctl = true,
	.combined_clock = true,
};

static const struct udevice_id d21x_spi_ids[] = {
	{
		.compatible = "artinchip,d33x-spi",
		.data = (ulong)&d21x_spi_variant,
	},
	{
		.compatible = "artinchip,d213-spi",
		.data = (ulong)&d21x_spi_variant,
	},
	{
		.compatible = "artinchip,d21x-spi",
		.data = (ulong)&d21x_spi_variant,
	},
	{ /* sentinel */ }
};

U_BOOT_DRIVER(d21x_spi) = {
	.name = "d21x_spi",
	.id = UCLASS_SPI,
	.of_match = d21x_spi_ids,
	.ops = &d21x_spi_ops,
	.of_to_plat = sun4i_spi_of_to_plat,
	.plat_auto = sizeof(struct sun4i_spi_plat),
	.priv_auto = sizeof(struct sun4i_spi_priv),
	.probe = sun4i_spi_probe,
	.remove = d21x_spi_remove,
};

static const struct udevice_id sun4i_spi_ids[] = {
	{
		.compatible = "allwinner,sun4i-a10-spi",
		.data = (ulong)&sun4i_a10_spi_variant,
	},
	{
		.compatible = "allwinner,sun6i-a31-spi",
		.data = (ulong)&sun6i_a31_spi_variant,
	},
	{
		.compatible = "allwinner,sun8i-h3-spi",
		.data = (ulong)&sun8i_h3_spi_variant,
	},
	{
		.compatible = "allwinner,sun50i-r329-spi",
		.data = (ulong)&sun50i_r329_spi_variant,
	},
	{
		.compatible = "allwinner,sun55i-a523-spi",
		.data = (ulong)&sun50i_r329_spi_variant,
	},
	{ /* sentinel */ }
};

U_BOOT_DRIVER(sun4i_spi) = {
	.name = "sun4i_spi",
	.id = UCLASS_SPI,
	.of_match = sun4i_spi_ids,
	.ops = &sun4i_spi_ops,
	.of_to_plat = sun4i_spi_of_to_plat,
	.plat_auto = sizeof(struct sun4i_spi_plat),
	.priv_auto = sizeof(struct sun4i_spi_priv),
	.probe = sun4i_spi_probe,
};
