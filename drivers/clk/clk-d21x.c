// SPDX-License-Identifier: GPL-2.0+
/* ArtInChip D21x peripheral gates and resets. Shared PLLs stay at the firmware rate. */
#include <clk-uclass.h>
#include <dm.h>
#include <dt-bindings/clock/artinchip,d213-cmu.h>
#include <dm/device-internal.h>
#include <reset-uclass.h>
#include <asm/io.h>
#include <linux/bitfield.h>

#define PLL_INT1 0x004
#define PLL_FRA0 0x020
#define FRA0_CFG 0x060
#define RESET_N BIT(13)

static const struct d213_gate {
	u16 offset;
	u32 mask;
} gates[] = {
	[D213_CLK_OUT2] = { 0xe8, BIT(16) },
	[D213_GPIO] = { 0x83c, BIT(12) },
	[D213_SPI0] = { 0x460, BIT(12) | BIT(8) },
	[D213_GMAC0] = { 0x440, BIT(12) | BIT(8) },
	[D213_SDMC1] = { 0x474, BIT(12) | BIT(8) },
	[D213_DMA] = { 0x410, BIT(12) },
	[D213_USBH1] = { 0x424, BIT(12) },
	[D213_USBPHY1] = { 0x434, BIT(8) },
	[D213_SYSCFG] = { 0x800, BIT(12) },
	[D213_SID] = { 0x904, BIT(12) | BIT(8) },
	[D213_WDT] = { 0x20c, BIT(12) | BIT(8) },
	/* USB0 device and its UTMI PHY.  These gates are distinct from USB1 host. */
	[D213_USBD] = { 0x41c, BIT(12) | BIT(8) },
	[D213_USBPHY0] = { 0x430, BIT(12) | BIT(8) },
};

struct d21x_cmu {
	void __iomem *base;
	ulong osc;
};

static int d21x_reset_request(struct reset_ctl *rst)
{
	if (rst->id == D213_CLK_OUT2)
		return -EINVAL;
	return rst->id < ARRAY_SIZE(gates) && gates[rst->id].mask ? 0 : -EINVAL;
}

static int d21x_reset_assert(struct reset_ctl *rst)
{
	struct d21x_cmu *cmu = dev_get_plat(rst->dev);

	clrbits_le32(cmu->base + gates[rst->id].offset, RESET_N);
	return 0;
}

static int d21x_reset_deassert(struct reset_ctl *rst)
{
	struct d21x_cmu *cmu = dev_get_plat(rst->dev);

	setbits_le32(cmu->base + gates[rst->id].offset, RESET_N);
	return 0;
}

static const struct reset_ops d21x_reset_ops = {
	.request = d21x_reset_request,
	.rst_assert = d21x_reset_assert,
	.rst_deassert = d21x_reset_deassert,
};

U_BOOT_DRIVER(d21x_reset) = {
	.name = "d21x_reset",
	.id = UCLASS_RESET,
	.ops = &d21x_reset_ops,
};

static int d21x_clk_enable(struct clk *clk)
{
	struct d21x_cmu *cmu = dev_get_plat(clk->dev);

	if (clk->id >= ARRAY_SIZE(gates) || !gates[clk->id].mask)
		return -EINVAL;
	if (clk->id == D213_GMAC0 || clk->id == D213_CLK_OUT2) {
		bool out = clk->id == D213_CLK_OUT2;
		void __iomem *reg = cmu->base + gates[clk->id].offset;
		ulong target = out ? 25000000 : 50000000;
		u32 fields = out ? GENMASK(7, 0) : GENMASK(4, 0);
		u32 pll = readl(cmu->base + PLL_INT1);
		u32 mask = BIT(20) | BIT(18) | BIT(16);
		ulong rate, div;

		/* Keep the PHY reference and RMII clocks on PLL_INT1. */
		if ((pll & mask) != mask)
			return -EINVAL;
		rate = cmu->osc * (FIELD_GET(GENMASK(15, 8), pll) + 1);
		rate /= (FIELD_GET(GENMASK(5, 4), pll) + 1) * ((pll & 1) + 1);
		div = rate / target;
		if (!div || div > fields + 1 || rate % target)
			return -ERANGE;
		if (out) {
			u32 val = readl(reg);

			if (val & GENMASK(14, 12) ||
			    ((val & BIT(16)) && (val & fields) != div - 1))
				return -EBUSY;
		}
		clrsetbits_le32(reg, fields, div - 1);
	}
	setbits_le32(cmu->base + gates[clk->id].offset, gates[clk->id].mask);
	return 0;
}

static int d21x_clk_disable(struct clk *clk)
{
	struct d21x_cmu *cmu = dev_get_plat(clk->dev);

	if (clk->id >= ARRAY_SIZE(gates) || !gates[clk->id].mask)
		return -EINVAL;
	clrbits_le32(cmu->base + gates[clk->id].offset, gates[clk->id].mask);
	return 0;
}

static ulong d21x_clk_rate(struct clk *clk)
{
	struct d21x_cmu *cmu = dev_get_plat(clk->dev);
	u32 gen = readl(cmu->base + PLL_FRA0);
	u32 frac = readl(cmu->base + FRA0_CFG);
	ulong mult = 1, div = 1;

	if (clk->id != D213_SPI0 && clk->id != D213_SDMC1)
		return -EINVAL;
	if (gen & BIT(20)) {
		mult = FIELD_GET(GENMASK(15, 8), gen) + 1;
		div = (FIELD_GET(GENMASK(5, 4), gen) + 1) * ((gen & 1) + 1);
		if (frac & BIT(20)) {
			mult = mult * GENMASK(16, 0) +
			       FIELD_GET(GENMASK(16, 0), frac);
			div *= GENMASK(16, 0);
		}
	}
	div *= (readl(cmu->base + gates[clk->id].offset) & 31) + 1;
	return cmu->osc * mult / div;
}

static int d21x_clk_bind(struct udevice *dev)
{
	return device_bind(dev, DM_DRIVER_REF(d21x_reset), "reset",
			   dev_get_plat(dev), dev_ofnode(dev), NULL);
}

static int d21x_clk_probe(struct udevice *dev)
{
	struct d21x_cmu *cmu = dev_get_plat(dev);
	struct clk osc;
	int ret;

	cmu->base = dev_read_addr_ptr(dev);
	if (!cmu->base)
		return -EINVAL;
	ret = clk_get_by_index(dev, 0, &osc);
	if (ret)
		return ret;
	cmu->osc = clk_get_rate(&osc);
	if (IS_ERR_VALUE(cmu->osc))
		return (long)cmu->osc;
	return cmu->osc ? 0 : -EINVAL;
}

static const struct clk_ops d21x_clk_ops = {
	.enable = d21x_clk_enable,
	.disable = d21x_clk_disable,
	.get_rate = d21x_clk_rate,
};

static const struct udevice_id d21x_clk_ids[] = {
	{ .compatible = "artinchip,d213-cmu" },
	{ .compatible = "artinchip,d21x-cmu" },
	{}
};

U_BOOT_DRIVER(d21x_clk) = {
	.name = "d21x_clk",
	.id = UCLASS_CLK,
	.of_match = d21x_clk_ids,
	.bind = d21x_clk_bind,
	.probe = d21x_clk_probe,
	.plat_auto = sizeof(struct d21x_cmu),
	.ops = &d21x_clk_ops,
};
