// SPDX-License-Identifier: GPL-2.0+
/*
 * D21x watchdog. Register sequence from Linux artinchip-d21x-wdt.c
 * and Luban artinchip_wdt.c (Dehuang Wu and Matteo, Artinchip Technology).
 */
#include <clk.h>
#include <dm.h>
#include <reset.h>
#include <wdt.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/err.h>

#define WDT_CTRL		0x000
#define WDT_ENABLE		BIT(0)
#define WDT_PROFILE		GENMASK(27, 24)
#define WDT_PROTECTED		GENMASK(29, 28)
#define WDT_IRQ_EN		0x008
#define WDT_IRQ_STATUS		0x00c
#define WDT_TIMEOUT		BIT(0)
#define WDT_FEED_MIN(n)		(0x040 + 0x10 * (n))
#define WDT_IRQ_LIMIT(n)	(0x044 + 0x10 * (n))
#define WDT_RESET_LIMIT(n)	(0x048 + 0x10 * (n))
#define WDT_CMD			0x0e8
#define WDT_CLEAR_FIRST		0xa1c55555
#define WDT_CLEAR_SECOND	0xa1caaaaa
#define WDT_TICKS_PER_MS	32

struct d21x_wdt {
	void __iomem *base;
	struct clk *clk;
	struct reset_ctl *rst;
	u32 profile;
};

static int d21x_wdt_reset(struct udevice *dev)
{
	struct d21x_wdt *wdt = dev_get_priv(dev);

	writel(WDT_CLEAR_FIRST, wdt->base + WDT_CMD);
	writel(WDT_CLEAR_SECOND, wdt->base + WDT_CMD);
	return 0;
}

static int d21x_wdt_start(struct udevice *dev, u64 timeout_ms, ulong flags)
{
	struct d21x_wdt *wdt = dev_get_priv(dev);
	void __iomem *base = wdt->base;
	u32 ticks;

	/* The independent 32 kHz counter does not use the bus clock. */
	if (!timeout_ms || timeout_ms > U32_MAX / WDT_TICKS_PER_MS)
		return -ERANGE;
	ticks = timeout_ms * WDT_TICKS_PER_MS;
	writel(0, base + WDT_IRQ_EN);
	writel(0, base + WDT_FEED_MIN(wdt->profile));
	d21x_wdt_reset(dev);
	writel(ticks, base + WDT_RESET_LIMIT(wdt->profile));
	writel(ticks, base + WDT_IRQ_LIMIT(wdt->profile));
	writel(WDT_TIMEOUT, base + WDT_IRQ_STATUS);
	writel(WDT_ENABLE, base + WDT_CTRL);
	return readl(base + WDT_CTRL) & WDT_ENABLE ? 0 : -EIO;
}

static int d21x_wdt_stop(struct udevice *dev)
{
	struct d21x_wdt *wdt = dev_get_priv(dev);

	writel(0, wdt->base + WDT_IRQ_EN);
	writel(0, wdt->base + WDT_CTRL);
	return readl(wdt->base + WDT_CTRL) & WDT_ENABLE ? -EBUSY : 0;
}

static int d21x_wdt_expire_now(struct udevice *dev, ulong flags)
{
	struct d21x_wdt *wdt = dev_get_priv(dev);

	writel(0, wdt->base + WDT_IRQ_EN);
	writel(0, wdt->base + WDT_RESET_LIMIT(wdt->profile));
	writel(WDT_ENABLE, wdt->base + WDT_CTRL);
	mdelay(100);
	return -EIO;
}

static int d21x_wdt_remove(struct udevice *dev)
{
	struct d21x_wdt *wdt = dev_get_priv(dev);
	int ret;

	/* Do not gate or reset a live watchdog inherited from firmware. */
	if (readl(wdt->base + WDT_CTRL) & WDT_ENABLE)
		return -EBUSY;
	ret = reset_assert(wdt->rst);
	return ret ? ret : clk_disable(wdt->clk);
}

static int d21x_wdt_probe(struct udevice *dev)
{
	struct d21x_wdt *wdt = dev_get_priv(dev);
	fdt_size_t size;
	u32 ctrl;
	int ret;

	wdt->base = dev_read_addr_size_index_ptr(dev, 0, &size);
	if (!wdt->base || size < WDT_CMD + sizeof(u32))
		return -EINVAL;
	wdt->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(wdt->clk))
		return PTR_ERR(wdt->clk);
	wdt->rst = devm_reset_control_get_by_index(dev, 0);
	if (IS_ERR(wdt->rst))
		return PTR_ERR(wdt->rst);
	ret = clk_enable(wdt->clk);
	if (ret)
		return ret;
	ret = reset_deassert(wdt->rst);
	if (ret) {
		clk_disable(wdt->clk);
		return ret;
	}
	ctrl = readl(wdt->base + WDT_CTRL);
	wdt->profile = FIELD_GET(WDT_PROFILE, ctrl);
	if ((ctrl & WDT_PROTECTED) || wdt->profile >= 4) {
		if (!(ctrl & WDT_ENABLE))
			clk_disable(wdt->clk);
		return ctrl & WDT_PROTECTED ? -EBUSY : -EINVAL;
	}
	if (ctrl & WDT_ENABLE)
		return wdt_set_force_autostart(dev);
	return 0;
}

static const struct wdt_ops d21x_wdt_ops = {
	.start = d21x_wdt_start,
	.stop = d21x_wdt_stop,
	.reset = d21x_wdt_reset,
	.expire_now = d21x_wdt_expire_now,
};

static const struct udevice_id d21x_wdt_ids[] = {
	{ .compatible = "artinchip,d213-wdt" },
	{ }
};

U_BOOT_DRIVER(d21x_wdt) = {
	.name = "d21x_wdt",
	.id = UCLASS_WDT,
	.of_match = d21x_wdt_ids,
	.probe = d21x_wdt_probe,
	.remove = d21x_wdt_remove,
	.ops = &d21x_wdt_ops,
	.priv_auto = sizeof(struct d21x_wdt),
};
