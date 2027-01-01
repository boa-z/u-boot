// SPDX-License-Identifier: GPL-2.0+
/* ArtInChip D21x SPL DMA. Descriptor layout follows Luban and sun6i-dma. */
#include <clk.h>
#include <dm.h>
#include <dma-uclass.h>
#include <reset.h>
#include <asm/csr.h>
#include <asm/io.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/sizes.h>

#define IRQ_EN		0x000
#define IRQ_STATUS	0x010
#define IRQ_QUEUE	BIT(2)
#define IRQ_CH0		GENMASK(3, 0)
#define BUSY		0x030
#define CH_EN		0x100
#define CH_PAUSE	0x104
#define CH_DESC		0x108
#define CH_LEFT		0x118
#define CH_MODE		0x128
#define SRC_HANDSHAKE	BIT(2)
#define DESC_END	0xfffff800
#define CFG_BURST_8	(2 << 6)
#define CFG_FIXED	BIT(8)
#define CFG_WIDTH_32	(2 << 9)
#define DRQ_DRAM	1
#define DRQ_SPI0	10
#define DRQ_SPI1	11
#define C906_MHCR	0x7c1
#define MHCR_DCACHE	BIT(1)

struct d21x_desc {
	u32 cfg;
	u32 src;
	u32 dst;
	u32 len;
	u32 wait_cycles;
	u32 next;
};

/* SPL has a single synchronous user. Only channel zero is used. */
struct d21x_dma {
	void __iomem *base;
	struct clk clk;
	struct reset_ctl rst;
	struct dma *owner;
	void *buf;
	size_t len;
	struct d21x_desc desc __aligned(ARCH_DMA_MINALIGN);
};

static int d21x_request(struct dma *dma)
{
	struct d21x_dma *priv = dev_get_priv(dma->dev);

	if (dma->id != DRQ_SPI0 && dma->id != DRQ_SPI1)
		return -EINVAL;
	if (priv->owner || readl(priv->base + BUSY) & BIT(0))
		return -EBUSY;
	priv->owner = dma;
	return 0;
}

static int d21x_enable(struct dma *dma)
{
	struct d21x_dma *priv = dev_get_priv(dma->dev);

	return priv->owner == dma ? 0 : -EINVAL;
}

static int d21x_disable(struct dma *dma)
{
	struct d21x_dma *priv = dev_get_priv(dma->dev);
	void __iomem *base = priv->base;
	u32 val;

	if (priv->owner != dma)
		return -EINVAL;
	priv->buf = NULL;
	writel(1, base + CH_PAUSE);
	writel(0, base + CH_EN);
	writel(0, base + CH_PAUSE);
	clrbits_le32(base + IRQ_EN, IRQ_CH0);
	writel(IRQ_CH0, base + IRQ_STATUS);
	return readl_poll_timeout(base + BUSY, val, !(val & BIT(0)), 1000);
}

static int d21x_free(struct dma *dma)
{
	struct d21x_dma *priv = dev_get_priv(dma->dev);
	int ret = d21x_disable(dma);

	if (!ret)
		priv->owner = NULL;
	return ret;
}

static int d21x_prepare(struct dma *dma, void *buf, size_t len)
{
	struct d21x_dma *priv = dev_get_priv(dma->dev);

	/* A partial cache line could discard unrelated dirty data. */
	if (priv->owner != dma || !buf || !len || len > SZ_64K ||
	    !IS_ALIGNED((ulong)buf | len, ARCH_DMA_MINALIGN) ||
	    (ulong)buf > U32_MAX - (len - 1))
		return -EINVAL;
	if (!IS_ENABLED(CONFIG_SYS_CACHE_THEAD_CMO) &&
	    (csr_read(C906_MHCR) & MHCR_DCACHE))
		return -EOPNOTSUPP;
	priv->buf = buf;
	priv->len = len;
	return 0;
}

static int d21x_receive(struct dma *dma, void **dst, void *fifo)
{
	struct d21x_dma *priv = dev_get_priv(dma->dev);
	struct d21x_desc *desc = &priv->desc;
	void __iomem *base = priv->base;
	dma_addr_t addr, data;
	u32 val;
	int ret;

	if (priv->owner != dma || !dst || !priv->buf || !fifo ||
	    !IS_ALIGNED((ulong)fifo, 4) || (ulong)fifo > U32_MAX)
		return -EINVAL;

	data = dma_map_single(priv->buf, priv->len, DMA_FROM_DEVICE);
	desc->cfg = dma->id | CFG_FIXED | CFG_BURST_8 | CFG_WIDTH_32 |
		    ((DRQ_DRAM | CFG_BURST_8 | CFG_WIDTH_32) << 16);
	desc->src = (ulong)fifo;
	desc->dst = data;
	desc->len = priv->len;
	desc->wait_cycles = 0x40;
	desc->next = DESC_END;
	addr = dma_map_single(desc, sizeof(*desc), DMA_TO_DEVICE);

	writel(0, base + CH_EN);
	writel(IRQ_CH0, base + IRQ_STATUS);
	clrsetbits_le32(base + IRQ_EN, IRQ_CH0, IRQ_QUEUE);
	writel(SRC_HANDSHAKE, base + CH_MODE);
	writel(addr, base + CH_DESC);
	if (readl(base + CH_DESC) != addr) {
		ret = -EIO;
		goto out;
	}
	writel(1, base + CH_EN);
	writel(0, base + CH_PAUSE);
	/* BUSY alone may still read zero before the first request. */
	ret = readl_poll_timeout(base + IRQ_STATUS, val, val & IRQ_QUEUE, 100000);
	if (!ret && readl(base + CH_LEFT))
		ret = -EIO;
out:
	if (!ret)
		*dst = priv->buf;
	if (d21x_disable(dma)) {
		/* The SPL owns the engine. Stop bus mastering before unmapping. */
		reset_assert(&priv->rst);
		ret = -ETIMEDOUT;
	}
	dma_unmap_single(addr, sizeof(*desc), DMA_TO_DEVICE);
	dma_unmap_single(data, priv->len, DMA_FROM_DEVICE);
	return ret ? ret : (int)priv->len;
}

static int d21x_probe(struct udevice *dev)
{
	struct dma_dev_priv *uc = dev_get_uclass_priv(dev);
	struct d21x_dma *priv = dev_get_priv(dev);
	int ret;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base || (ulong)&priv->desc > U32_MAX - sizeof(priv->desc))
		return -EINVAL;
	ret = clk_get_by_index(dev, 0, &priv->clk);
	if (ret)
		return ret;
	ret = reset_get_by_index(dev, 0, &priv->rst);
	if (ret)
		return ret;
	ret = clk_enable(&priv->clk);
	if (ret)
		return ret;
	ret = reset_deassert(&priv->rst);
	if (ret) {
		clk_disable(&priv->clk);
		return ret;
	}
	uc->supported = DMA_SUPPORTS_DEV_TO_MEM;
	return 0;
}

static int d21x_remove(struct udevice *dev)
{
	struct d21x_dma *priv = dev_get_priv(dev);

	if (priv->owner)
		d21x_free(priv->owner);
	reset_assert(&priv->rst);
	return clk_disable(&priv->clk);
}

static const struct dma_ops d21x_ops = {
	.request = d21x_request,
	.rfree = d21x_free,
	.enable = d21x_enable,
	.disable = d21x_disable,
	.prepare_rcv_buf = d21x_prepare,
	.receive = d21x_receive,
};

static const struct udevice_id d21x_ids[] = {
	{ .compatible = "artinchip,d213-dma" },
	{ .compatible = "artinchip,d21x-dma" },
	{ }
};

U_BOOT_DRIVER(d21x_dma) = {
	.name = "d21x_dma",
	.id = UCLASS_DMA,
	.of_match = d21x_ids,
	.ops = &d21x_ops,
	.probe = d21x_probe,
	.remove = d21x_remove,
	.priv_auto = sizeof(struct d21x_dma),
	.flags = DM_FLAG_ALLOC_PRIV_DMA,
};
