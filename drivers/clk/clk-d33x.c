// SPDX-License-Identifier: GPL-2.0+
/* ArtInChip D33x application CMU. Firmware owns the PLLs and DDR. */
#include <clk-uclass.h>
#include <dm.h>
#include <dm/device-internal.h>
#include <reset-uclass.h>
#include <asm/io.h>
#include <dt-bindings/clock/artinchip,d33x-cmu.h>
#include <linux/bitfield.h>

#define PLL_INT1	0xf10
#define PLL_FRA0	0xf80
#define PLL_EN		BIT(16)
#define PLL_OUT		BIT(18)
#define FRAC_EN		BIT(20)
#define FRAC_MASK	GENMASK(16, 0)
#define AHB_CLK		0x110
#define MOD_DIV		GENMASK(4, 0)
#define MOD_EN		(BIT(17) | BIT(16))
#define APB_EN		BIT(20)
#define AHB_EN		BIT(21)
#define RESET_N		BIT(24)

struct d33x_cmu {
	void __iomem *base;
	ulong osc;
};

static const struct d33x_gate {
	u16 offset;
	u32 mask;
} gates[] = {
	[D33X_UART0] = { 0x840, MOD_EN | APB_EN },
	[D33X_UART1] = { 0x844, MOD_EN | APB_EN },
	[D33X_UART2] = { 0x848, MOD_EN | APB_EN },
	[D33X_UART3] = { 0x84c, MOD_EN | APB_EN },
	[D33X_UART4] = { 0x850, MOD_EN | APB_EN },
	[D33X_UART5] = { 0x854, MOD_EN | APB_EN },
	[D33X_UART6] = { 0x858, MOD_EN | APB_EN },
	[D33X_UART7] = { 0x85c, MOD_EN | APB_EN },
	[D33X_SPI0] = { 0x460, MOD_EN | AHB_EN },
	[D33X_SPI1] = { 0x464, MOD_EN | AHB_EN },
	[D33X_SPI2] = { 0x468, MOD_EN | AHB_EN },
	[D33X_SPI3] = { 0x46c, MOD_EN | AHB_EN },
	[D33X_SDMC0] = { 0x470, MOD_EN | AHB_EN },
	[D33X_SDMC1] = { 0x474, MOD_EN | AHB_EN },
	[D33X_SDMC2] = { 0x478, MOD_EN | AHB_EN },
	[D33X_GPIO] = { 0x83c, AHB_EN },
	[D33X_I2C0] = { 0x960, APB_EN },
	[D33X_I2C1] = { 0x964, APB_EN },
	[D33X_I2C2] = { 0x968, APB_EN },
	[D33X_I2C3] = { 0x96c, APB_EN },
};

static int d33x_reset_request(struct reset_ctl *rst)
{
	return rst->id < ARRAY_SIZE(gates) ? 0 : -EINVAL;
}

static int d33x_reset_assert(struct reset_ctl *rst)
{
	struct d33x_cmu *cmu = dev_get_plat(rst->dev);

	clrbits_le32(cmu->base + gates[rst->id].offset, RESET_N);
	return 0;
}

static int d33x_reset_deassert(struct reset_ctl *rst)
{
	struct d33x_cmu *cmu = dev_get_plat(rst->dev);

	setbits_le32(cmu->base + gates[rst->id].offset, RESET_N);
	return 0;
}

static const struct reset_ops d33x_reset_ops = {
	.request = d33x_reset_request,
	.rst_assert = d33x_reset_assert,
	.rst_deassert = d33x_reset_deassert,
};

U_BOOT_DRIVER(d33x_reset) = {
	.name = "d33x_reset",
	.id = UCLASS_RESET,
	.ops = &d33x_reset_ops,
};

static int d33x_gate(struct clk *clk, bool enable)
{
	struct d33x_cmu *cmu = dev_get_plat(clk->dev);
	const struct d33x_gate *gate;

	if (clk->id >= ARRAY_SIZE(gates))
		return -EINVAL;
	gate = &gates[clk->id];
	clrsetbits_le32(cmu->base + gate->offset, gate->mask, enable ? gate->mask : 0);
	return 0;
}

static int d33x_enable(struct clk *clk)
{
	return d33x_gate(clk, true);
}

static int d33x_disable(struct clk *clk)
{
	return d33x_gate(clk, false);
}

static ulong d33x_pll_rate(struct d33x_cmu *cmu, u32 offset)
{
	u32 pll = readl(cmu->base + offset);
	u32 mult = FIELD_GET(GENMASK(15, 8), pll) + 1;
	u32 div = (FIELD_GET(GENMASK(5, 4), pll) + 1) * ((pll & 1) + 1);
	u32 frac;

	if ((pll & (PLL_EN | PLL_OUT)) != (PLL_EN | PLL_OUT))
		return -ENODATA;
	if (offset == PLL_FRA0) {
		frac = readl(cmu->base + offset + 4);
		if (frac & FRAC_EN) {
			mult = mult * FRAC_MASK + FIELD_GET(FRAC_MASK, frac);
			div *= FRAC_MASK;
		}
	}
	return (u64)cmu->osc * mult / div;
}

static ulong d33x_rate(struct clk *clk)
{
	struct d33x_cmu *cmu = dev_get_plat(clk->dev);
	const struct d33x_gate *gate;
	ulong parent;
	u32 ahb;

	if (clk->id >= ARRAY_SIZE(gates))
		return -EINVAL;
	gate = &gates[clk->id];
	if (gate->mask & MOD_EN) {
		parent = d33x_pll_rate(cmu, gate->mask & APB_EN ? PLL_INT1 : PLL_FRA0);
		if (IS_ERR_VALUE(parent))
			return parent;
		return parent / ((readl(cmu->base + gate->offset) & MOD_DIV) + 1);
	}

	ahb = readl(cmu->base + AHB_CLK);
	parent = cmu->osc;
	if (ahb & BIT(12)) {
		parent = d33x_pll_rate(cmu, PLL_INT1);
		if (IS_ERR_VALUE(parent))
			return parent;
		parent /= (ahb & 7) + 1;
	}
	return gate->mask & APB_EN ? parent / 2 : parent;
}

static ulong d33x_set_rate(struct clk *clk, ulong rate)
{
	struct d33x_cmu *cmu = dev_get_plat(clk->dev);
	ulong parent, div;

	if (clk->id < D33X_SDMC0 || clk->id > D33X_SDMC2 || !rate)
		return -EINVAL;
	parent = d33x_pll_rate(cmu, PLL_FRA0);
	if (IS_ERR_VALUE(parent))
		return parent;
	div = DIV_ROUND_UP(parent, rate);
	if (!div || div > MOD_DIV + 1)
		return -ERANGE;
	clrsetbits_le32(cmu->base + gates[clk->id].offset, MOD_DIV, div - 1);
	return parent / div;
}

static int d33x_bind(struct udevice *dev)
{
	return device_bind(dev, DM_DRIVER_REF(d33x_reset), "reset",
			   dev_get_plat(dev), dev_ofnode(dev), NULL);
}

static int d33x_probe(struct udevice *dev)
{
	struct d33x_cmu *cmu = dev_get_plat(dev);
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

static const struct clk_ops d33x_ops = {
	.enable = d33x_enable,
	.disable = d33x_disable,
	.get_rate = d33x_rate,
	.set_rate = d33x_set_rate,
};

static const struct udevice_id d33x_ids[] = {
	{ .compatible = "artinchip,d33x-cmu" },
	{ }
};

U_BOOT_DRIVER(d33x_clk) = {
	.name = "d33x_clk",
	.id = UCLASS_CLK,
	.of_match = d33x_ids,
	.bind = d33x_bind,
	.probe = d33x_probe,
	.plat_auto = sizeof(struct d33x_cmu),
	.ops = &d33x_ops,
	.flags = DM_FLAG_PRE_RELOC,
};
