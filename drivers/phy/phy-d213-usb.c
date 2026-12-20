// SPDX-License-Identifier: GPL-2.0-only
/*
 * D213 USB1 host PHY. Power sequencing follows the D213 Linux driver
 * drivers/phy/phy-artinchip-d213-usb.c.
 */

#include <clk.h>
#include <dm.h>
#include <generic-phy.h>
#include <regmap.h>
#include <reset.h>
#include <syscon.h>
#include <asm/io.h>
#include <linux/err.h>

#define USB1_REXT	0x4c
#define REXT_ENABLE	BIT(8)
#define REXT_VALUE	GENMASK(7, 0)
#define REXT_DEFAULT	0x40
#define ULPI_BYPASS	BIT(0)

struct d213_usb_phy {
	void __iomem *mode;
	struct regmap *syscfg;
	struct clk *clk;
	struct reset_ctl *rst;
};

static int d213_usb_power_on(struct phy *phy)
{
	struct d213_usb_phy *priv = dev_get_priv(phy->dev);
	int ret;

	/* USB0 role selection and factory trims belong to a separate port. */
	ret = regmap_update_bits(priv->syscfg, USB1_REXT, REXT_ENABLE | REXT_VALUE,
				 REXT_ENABLE | REXT_DEFAULT);
	if (ret)
		return ret;

	ret = clk_enable(priv->clk);
	if (ret)
		return ret;
	ret = reset_deassert(priv->rst);
	if (ret) {
		clk_disable(priv->clk);
		return ret;
	}

	/* Connect the integrated UTMI PHY while preserving the tuning bits. */
	setbits_le32(priv->mode, ULPI_BYPASS);
	return 0;
}

static int d213_usb_power_off(struct phy *phy)
{
	struct d213_usb_phy *priv = dev_get_priv(phy->dev);
	int ret;

	ret = reset_assert(priv->rst);
	if (ret)
		return ret;

	return clk_disable(priv->clk);
}

static int d213_usb_probe(struct udevice *dev)
{
	struct d213_usb_phy *priv = dev_get_priv(dev);

	priv->mode = dev_read_addr_ptr(dev);
	if (!priv->mode)
		return -EINVAL;
	priv->syscfg = syscon_regmap_lookup_by_phandle(dev, "artinchip,syscfg");
	if (IS_ERR(priv->syscfg))
		return PTR_ERR(priv->syscfg);
	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return PTR_ERR(priv->clk);
	priv->rst = devm_reset_control_get_by_index(dev, 0);
	return PTR_ERR_OR_ZERO(priv->rst);
}

static const struct phy_ops d213_usb_ops = {
	.power_on = d213_usb_power_on,
	.power_off = d213_usb_power_off,
};

static const struct udevice_id d213_usb_ids[] = {
	{ .compatible = "artinchip,d213-usb1-phy" },
	{ }
};

U_BOOT_DRIVER(d213_usb_phy) = {
	.name = "d213_usb_phy",
	.id = UCLASS_PHY,
	.of_match = d213_usb_ids,
	.ops = &d213_usb_ops,
	.probe = d213_usb_probe,
	.priv_auto = sizeof(struct d213_usb_phy),
};
