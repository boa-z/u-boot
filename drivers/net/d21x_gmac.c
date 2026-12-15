// SPDX-License-Identifier: GPL-2.0-only
/*
 * ArtInChip D21x RMII Ethernet MAC. Register definitions and setup
 * sequence adapted from Linux artinchip-d21x-gmac.c.
 */

#include <clk.h>
#include <dm.h>
#include <miiphy.h>
#include <net.h>
#include <regmap.h>
#include <reset.h>
#include <syscon.h>
#include <asm/io.h>
#include <asm/unaligned.h>
#include <dm/lists.h>
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/if_ether.h>
#include <linux/iopoll.h>

#define SYSCFG_RGMII		BIT(0)
#define SYSCFG_RMII_EXTCLK	BIT(1)

#define MAC_CONFIG		0x00
#define MAC_RESET		BIT(0)
#define MAC_SPEED_10		BIT(2)
#define MAC_SPEED_100		GENMASK(2, 1)
#define MAC_FULL_DUPLEX		BIT(4)
#define DMA_CONFIG		0x04
#define DMA_EXT_DESC		BIT(9)
#define DMA_PBL			GENMASK(15, 10)
#define DMA_STATUS		0x0c
#define DMA_IRQ_EN		0x10
#define IRQ_BUS_ERROR		BIT(13)
#define MAC_TX			0x1c
#define MAC_RX			0x20
#define MAC_ENABLE		BIT(0)
#define MAC_STRIP_FCS		BIT(1)
#define DMA_TX			0x24
#define DMA_RX			0x28
#define DMA_START		BIT(0)
#define DMA_RX_STORE_FORWARD	BIT(3)
#define DMA_TX_STORE_FORWARD	BIT(5)
#define DMA_TX_POLL		BIT(7)
#define MAC_ADDR_HIGH		0x50
#define MAC_ADDR_LOW		0x54
#define MII_COMMAND		0x90
#define MII_BUSY		BIT(0)
#define MII_WRITE		BIT(1)
#define MII_DIV_26		(3 << 2)
#define MII_REG			GENMASK(10, 6)
#define MII_PHY			GENMASK(15, 11)
#define MII_DATA		0x94
#define TX_BASE			0xb0
#define RX_BASE			0xb4

#define DESC_OWN		BIT(31)
#define DESC_ERROR		BIT(15)
#define TX_END_RING		BIT(21)
#define TX_FIRST		BIT(28)
#define TX_LAST			BIT(29)
#define RX_FIRST		BIT(9)
#define RX_LAST			BIT(8)
#define RX_LENGTH		GENMASK(29, 16)
#define RX_CHAINED		BIT(14)
#define RX_COUNT		8
#define BUF_SIZE		2048

/* Chaining lets each eight-word descriptor own its cache line. */
struct d21x_desc {
	__le32 status;
	__le32 control;
	__le32 addr;
	__le32 next;
	__le32 extended[4];
} __aligned(ARCH_DMA_MINALIGN);

struct d21x_mac {
	void __iomem *base;
	struct clk_bulk clocks;
	struct reset_ctl rst;
	struct phy_device *phy;
	unsigned int head;
	struct d21x_desc tx;
	struct d21x_desc rx[RX_COUNT];
	u8 tx_buf[BUF_SIZE] __aligned(ARCH_DMA_MINALIGN);
	u8 rx_buf[RX_COUNT][BUF_SIZE] __aligned(ARCH_DMA_MINALIGN);
};

static int d21x_mdio_xfer(struct udevice *dev, int addr, int devad, int reg,
			  int data)
{
	struct d21x_mac *mac = dev_get_priv(dev->parent);
	void __iomem *cmd = mac->base + MII_COMMAND;
	u32 val;
	int ret;

	if (devad != MDIO_DEVAD_NONE)
		return -EOPNOTSUPP;

	ret = readl_poll_timeout(cmd, val, !(val & MII_BUSY), 10000);
	if (ret)
		return ret;

	val = FIELD_PREP(MII_PHY, addr) | FIELD_PREP(MII_REG, reg) |
	      MII_DIV_26 | MII_BUSY;
	if (data >= 0) {
		writel(data, mac->base + MII_DATA);
		val |= MII_WRITE;
	}
	writel(val, cmd);
	ret = readl_poll_timeout(cmd, val, !(val & MII_BUSY), 10000);
	if (ret || data >= 0)
		return ret;

	return readl(mac->base + MII_DATA) & 0xffff;
}

static int d21x_mdio_read(struct udevice *dev, int addr, int devad, int reg)
{
	return d21x_mdio_xfer(dev, addr, devad, reg, -1);
}

static int d21x_mdio_write(struct udevice *dev, int addr, int devad, int reg,
			   u16 val)
{
	return d21x_mdio_xfer(dev, addr, devad, reg, val);
}

static const struct mdio_ops d21x_mdio_ops = {
	.read = d21x_mdio_read,
	.write = d21x_mdio_write,
};

U_BOOT_DRIVER(d21x_mdio) = {
	.name = "d21x_mdio",
	.id = UCLASS_MDIO,
	.ops = &d21x_mdio_ops,
};

static int d21x_bind(struct udevice *dev)
{
	ofnode node = dev_read_subnode(dev, "mdio");

	if (!ofnode_valid(node) || !ofnode_is_enabled(node))
		return -ENODEV;

	return device_bind_driver_to_node(dev, "d21x_mdio", dev->name, node, NULL);
}

static void d21x_submit(struct d21x_desc *desc, u32 flags)
{
	/* Publish buffer and next pointer before ownership, even uncached. */
	wmb();
	desc->status = cpu_to_le32(DESC_OWN | flags);
	flush_dcache_range((ulong)desc, (ulong)(desc + 1));
	/* Complete descriptor stores before starting DMA. */
	wmb();
}

static u32 d21x_status(struct d21x_desc *desc)
{
	u32 status;

	invalidate_dcache_range((ulong)desc, (ulong)(desc + 1));
	status = le32_to_cpu(desc->status);
	/* Consume DMA data only after observing released ownership. */
	rmb();

	return status;
}

static int d21x_send(struct udevice *dev, void *packet, int length)
{
	struct d21x_mac *mac = dev_get_priv(dev);
	struct d21x_desc *desc = &mac->tx;
	dma_addr_t addr;
	u32 status;
	int ret;

	if (length < ETH_HLEN || length > BUF_SIZE)
		return -EINVAL;
	if (d21x_status(desc) & DESC_OWN)
		return -EBUSY;

	memcpy(mac->tx_buf, packet, length);
	addr = dma_map_single(mac->tx_buf, length, DMA_TO_DEVICE);
	desc->addr = cpu_to_le32(addr);
	desc->control = cpu_to_le32(length);
	d21x_submit(desc, TX_FIRST | TX_LAST | TX_END_RING);
	setbits_le32(mac->base + DMA_TX, DMA_TX_POLL);
	ret = readx_poll_timeout(d21x_status, desc, status, !(status & DESC_OWN), 100000);
	if (ret)
		return ret;

	dma_unmap_single(addr, length, DMA_TO_DEVICE);
	return status & DESC_ERROR ? -EIO : 0;
}

static void d21x_rearm(struct d21x_mac *mac, unsigned int index)
{
	struct d21x_desc *desc = &mac->rx[index];
	unsigned int next = (index + 1) % RX_COUNT;
	dma_addr_t addr;

	addr = dma_map_single(mac->rx_buf[index], BUF_SIZE, DMA_FROM_DEVICE);
	desc->addr = cpu_to_le32(addr);
	desc->next = cpu_to_le32((ulong)&mac->rx[next]);
	desc->control = cpu_to_le32(BUF_SIZE | RX_CHAINED);
	d21x_submit(desc, 0);
}

static int d21x_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct d21x_mac *mac = dev_get_priv(dev);

	d21x_rearm(mac, mac->head);
	mac->head = (mac->head + 1) % RX_COUNT;
	return 0;
}

static int d21x_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct d21x_mac *mac = dev_get_priv(dev);
	struct d21x_desc *desc = &mac->rx[mac->head];
	u32 status, len;

	if (readl(mac->base + DMA_STATUS) & IRQ_BUS_ERROR)
		return -EIO;
	status = d21x_status(desc);
	if (status & DESC_OWN)
		return -EAGAIN;

	dma_unmap_single(le32_to_cpu(desc->addr), BUF_SIZE, DMA_FROM_DEVICE);
	len = FIELD_GET(RX_LENGTH, status);
	if ((status & (RX_FIRST | RX_LAST | DESC_ERROR)) != (RX_FIRST | RX_LAST) ||
	    len < ETH_HLEN || len > BUF_SIZE) {
		d21x_free_pkt(dev, NULL, 0);
		return -EAGAIN;
	}

	*packetp = mac->rx_buf[mac->head];
	return len;
}

static int d21x_reset(struct d21x_mac *mac)
{
	u32 val;

	writel(MAC_RESET, mac->base + MAC_CONFIG);
	return readl_poll_timeout(mac->base + MAC_CONFIG, val, !(val & MAC_RESET), 100000);
}

static int d21x_start(struct udevice *dev)
{
	struct d21x_mac *mac = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct phy_device *phy = mac->phy;
	int i, ret;
	u32 val;

	if (!is_valid_ethaddr(pdata->enetaddr))
		return -EINVAL;
	ret = d21x_reset(mac);
	if (ret)
		return ret;
	ret = phy_startup(phy);
	if (ret)
		return ret;
	if (!phy->link || (phy->speed != SPEED_10 && phy->speed != SPEED_100)) {
		phy_shutdown(phy);
		return -ENETDOWN;
	}

	val = phy->speed == SPEED_100 ? MAC_SPEED_100 : MAC_SPEED_10;
	if (phy->duplex == DUPLEX_FULL)
		val |= MAC_FULL_DUPLEX;
	writel(val, mac->base + MAC_CONFIG);
	writel(get_unaligned_le16(pdata->enetaddr + 4), mac->base + MAC_ADDR_HIGH);
	writel(get_unaligned_le32(pdata->enetaddr), mac->base + MAC_ADDR_LOW);

	mac->head = 0;
	memset(&mac->tx, 0, sizeof(mac->tx));
	flush_dcache_range((ulong)&mac->tx, (ulong)(&mac->tx + 1));
	for (i = 0; i < RX_COUNT; i++)
		d21x_rearm(mac, i);
	writel(0, mac->base + DMA_IRQ_EN);
	writel(DMA_EXT_DESC | FIELD_PREP(DMA_PBL, 8), mac->base + DMA_CONFIG);
	writel((ulong)&mac->tx, mac->base + TX_BASE);
	writel((ulong)mac->rx, mac->base + RX_BASE);
	writel(MAC_ENABLE, mac->base + MAC_TX);
	writel(MAC_ENABLE | MAC_STRIP_FCS, mac->base + MAC_RX);
	writel(DMA_START | DMA_TX_STORE_FORWARD, mac->base + DMA_TX);
	writel(DMA_START | DMA_RX_STORE_FORWARD, mac->base + DMA_RX);
	return 0;
}

static void d21x_stop(struct udevice *dev)
{
	struct d21x_mac *mac = dev_get_priv(dev);

	writel(0, mac->base + DMA_TX);
	writel(0, mac->base + DMA_RX);
	writel(0, mac->base + MAC_RX);
	writel(0, mac->base + MAC_TX);
	phy_shutdown(mac->phy);
	d21x_reset(mac);
}

static int d21x_rmii_setup(struct udevice *dev)
{
	struct ofnode_phandle_args args;
	struct regmap *syscfg;
	int ret;

	if (dev_read_phy_mode(dev) != PHY_INTERFACE_MODE_RMII)
		return -EINVAL;
	ret = dev_read_phandle_with_args(dev, "artinchip,syscfg", NULL, 1, 0, &args);
	if (ret)
		return ret;
	if (args.args[0] != 0x410 && args.args[0] != 0x414)
		return -EINVAL;
	syscfg = syscon_node_to_regmap(args.node);
	if (IS_ERR(syscfg))
		return PTR_ERR(syscfg);

	return regmap_update_bits(syscfg, args.args[0], SYSCFG_RGMII | SYSCFG_RMII_EXTCLK,
				  SYSCFG_RMII_EXTCLK);
}

static int d21x_remove(struct udevice *dev)
{
	struct d21x_mac *mac = dev_get_priv(dev);

	reset_assert(&mac->rst);
	return clk_disable_bulk(&mac->clocks);
}

static int d21x_probe(struct udevice *dev)
{
	struct d21x_mac *mac = dev_get_priv(dev);
	u32 speed = dev_read_u32_default(dev, "max-speed", SPEED_100);
	int ret;

	/* The integrated DMA accepts only 32-bit physical addresses. */
	if ((ulong)mac > U32_MAX - sizeof(*mac) + 1)
		return -ERANGE;
	if (speed != SPEED_10 && speed != SPEED_100)
		return -EINVAL;
	mac->base = dev_read_addr_ptr(dev);
	if (!mac->base)
		return -EINVAL;
	ret = clk_get_bulk(dev, &mac->clocks);
	if (ret)
		return ret;
	ret = reset_get_by_index(dev, 0, &mac->rst);
	if (ret)
		return ret;
	ret = d21x_rmii_setup(dev);
	if (ret)
		return ret;
	ret = clk_enable_bulk(&mac->clocks);
	if (ret)
		return ret;
	ret = reset_deassert(&mac->rst);
	if (ret)
		goto disable;
	ret = phy_gpio_reset(dev);
	if (ret)
		goto reset;
	mac->phy = dm_eth_phy_connect(dev);
	if (!mac->phy) {
		ret = -ENODEV;
		goto reset;
	}
	ret = phy_set_supported(mac->phy, speed);
	if (ret)
		goto reset;
	mac->phy->advertising &= mac->phy->supported;
	ret = phy_config(mac->phy);
	if (!ret)
		return 0;
reset:
	reset_assert(&mac->rst);
disable:
	clk_disable_bulk(&mac->clocks);
	return ret;
}

static const struct eth_ops d21x_ops = {
	.start = d21x_start,
	.stop = d21x_stop,
	.send = d21x_send,
	.recv = d21x_recv,
	.free_pkt = d21x_free_pkt,
};

static const struct udevice_id d21x_ids[] = {
	{ .compatible = "artinchip,d213-gmac" },
	{ }
};

U_BOOT_DRIVER(d21x_gmac) = {
	.name = "d21x_gmac",
	.id = UCLASS_ETH,
	.of_match = d21x_ids,
	.bind = d21x_bind,
	.probe = d21x_probe,
	.remove = d21x_remove,
	.ops = &d21x_ops,
	.priv_auto = sizeof(struct d21x_mac),
	.plat_auto = sizeof(struct eth_pdata),
	.flags = DM_FLAG_ALLOC_PRIV_DMA,
};
