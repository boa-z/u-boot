// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x pin controller. Pin layout follows Linux pinctrl-artinchip-d21x. */

#include <clk.h>
#include <dm.h>
#include <reset.h>
#include <asm/io.h>
#include <asm-generic/gpio.h>
#include <dm/device-internal.h>
#include <dm/pinctrl.h>
#include <linux/bitfield.h>

#define BANK_STRIDE	0x100
#define GPIO_IN		0x00
#define GPIO_OUT	0x04
#define GPIO_CLR	0x10
#define GPIO_SET	0x14
#define PIN_CFG(n)	(0x80 + 4 * (n))
#define PIN_MUX		GENMASK(3, 0)
#define PIN_GPIO	1
#define PIN_DRIVE	GENMASK(6, 4)
#define D21X_IMPEDANCE	(PIN_CONFIG_END + 1)
#define PIN_PULL	GENMASK(9, 8)
#define PIN_DOWN	2
#define PIN_UP		3
#define PIN_IN		BIT(16)
#define PIN_OUT		BIT(17)
#define D21X_NPINS	112

struct d21x_pinctrl {
	void __iomem *base;
	struct clk clk;
};

/* GPIO numbers are contiguous even though the last two banks are not. */
static const struct d21x_bank {
	char name;
	u8 index;
	u8 first;
} banks[] = {
	{ 'A', 0, 0 }, { 'B', 1, 12 }, { 'C', 2, 24 }, { 'D', 3, 32 },
	{ 'E', 4, 60 }, { 'F', 5, 80 }, { 'U', 14, 96 }, { 'P', 15, 100 },
};

static const struct d21x_group {
	const char *name;
	u8 first;
	u16 pins;
	u8 mux;
} groups[] = {
	{ "uart0", 0, GENMASK(1, 0), 5 },
	{ "spi0", 12, GENMASK(5, 0), 3 },
	{ "sdmc1", 24, GENMASK(6, 0), 2 },
	{ "lvds1", 40, GENMASK(9, 0), 3 },
	{ "can0", 76, GENMASK(1, 0), 4 },
	{ "can1", 78, GENMASK(1, 0), 4 },
	{ "rmii0", 60, GENMASK(9, 7) | GENMASK(5, 0), 6 },
	{ "clkout2", 70, BIT(0), 6 },
	{ "i2c3", 10, GENMASK(1, 0), 4 },
};

static const struct d21x_bank *d21x_bank(unsigned int pin)
{
	int i;

	for (i = ARRAY_SIZE(banks) - 1; i > 0; i--)
		if (pin >= banks[i].first)
			break;
	return &banks[i];
}

static void __iomem *d21x_cfg(struct udevice *dev, unsigned int pin)
{
	const struct d21x_bank *bank = d21x_bank(pin);
	struct d21x_pinctrl *priv = dev_get_priv(dev);

	return priv->base + bank->index * BANK_STRIDE + PIN_CFG(pin - bank->first);
}

static int d21x_pin_count(struct udevice *dev)
{
	return D21X_NPINS;
}

static const char *d21x_pin_name(struct udevice *dev, unsigned int pin)
{
	const struct d21x_bank *bank = d21x_bank(pin);
	static char name[PINNAME_SIZE];

	snprintf(name, sizeof(name), "P%c%u", bank->name, pin - bank->first);
	return name;
}

static int d21x_muxing(struct udevice *dev, unsigned int pin, char *buf, int size)
{
	u32 cfg = readl(d21x_cfg(dev, pin));
	u32 mux = FIELD_GET(PIN_MUX, cfg);
	const char *name = mux == PIN_GPIO ? "gpio" : "";
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(groups); i++) {
		const struct d21x_group *g = &groups[i];

		if (pin - g->first < 16 && (g->pins & BIT(pin - g->first)) && mux == g->mux)
			name = g->name;
	}
	snprintf(buf, size, "mux=%u pull=%u %s", mux, (u32)FIELD_GET(PIN_PULL, cfg), name);
	return 0;
}

static int d21x_group_count(struct udevice *dev)
{
	return ARRAY_SIZE(groups);
}

static const char *d21x_group_name(struct udevice *dev, unsigned int group)
{
	return groups[group].name;
}

static int d21x_mux_group(struct udevice *dev, unsigned int group, unsigned int function)
{
	const struct d21x_group *g;
	unsigned int i;

	if (group >= ARRAY_SIZE(groups) || group != function)
		return -EINVAL;
	g = &groups[group];
	for (i = 0; i < 16; i++)
		if (g->pins & BIT(i))
			clrsetbits_le32(d21x_cfg(dev, g->first + i), PIN_MUX, g->mux);
	return 0;
}

static const struct pinconf_param d21x_params[] = {
	{ "output-impedance-ohms", D21X_IMPEDANCE, 0 },
	{ "bias-disable", PIN_CONFIG_BIAS_DISABLE, 0 },
	{ "bias-pull-down", PIN_CONFIG_BIAS_PULL_DOWN, 1 },
	{ "bias-pull-up", PIN_CONFIG_BIAS_PULL_UP, 1 },
};

static int d21x_pinconf(struct udevice *dev, unsigned int pin, unsigned int param,
			unsigned int arg)
{
	static const u8 ohms[] = { 180, 90, 60, 45, 36, 30, 26, 23 };
	unsigned int i;
	u32 pull;

	switch (param) {
	case D21X_IMPEDANCE:
		for (i = 0; i < ARRAY_SIZE(ohms); i++)
			if (ohms[i] == arg)
				break;
		if (i == ARRAY_SIZE(ohms))
			return -EINVAL;
		clrsetbits_le32(d21x_cfg(dev, pin), PIN_DRIVE, FIELD_PREP(PIN_DRIVE, i));
		return 0;
	case PIN_CONFIG_BIAS_DISABLE:
		pull = 0;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
	case PIN_CONFIG_BIAS_PULL_UP:
		if (arg != 1)
			return -EINVAL;
		pull = param == PIN_CONFIG_BIAS_PULL_UP ? PIN_UP : PIN_DOWN;
		break;
	default:
		return -EOPNOTSUPP;
	}
	clrsetbits_le32(d21x_cfg(dev, pin), PIN_PULL, FIELD_PREP(PIN_PULL, pull));
	return 0;
}

static const struct pinctrl_ops d21x_ops = {
	.set_state = pinctrl_generic_set_state,
	.get_pins_count = d21x_pin_count,
	.get_pin_name = d21x_pin_name,
	.get_pin_muxing = d21x_muxing,
	.get_groups_count = d21x_group_count,
	.get_group_name = d21x_group_name,
	.get_functions_count = d21x_group_count,
	.get_function_name = d21x_group_name,
	.pinmux_group_set = d21x_mux_group,
	.pinconf_num_params = ARRAY_SIZE(d21x_params),
	.pinconf_params = d21x_params,
	.pinconf_set = d21x_pinconf,
};

static int d21x_gpio_request(struct udevice *dev, unsigned int pin, const char *label)
{
	void __iomem *cfg;

	if (pin >= D21X_NPINS)
		return -EINVAL;
	cfg = d21x_cfg(dev->parent, pin);
	/* Keep the console and boot medium connected. */
	if (FIELD_GET(PIN_MUX, readl(cfg)) > PIN_GPIO)
		return -EBUSY;
	clrsetbits_le32(cfg, PIN_MUX, PIN_GPIO);
	return 0;
}

static int d21x_gpio_function(struct udevice *dev, unsigned int pin)
{
	u32 cfg = readl(d21x_cfg(dev->parent, pin));

	if (FIELD_GET(PIN_MUX, cfg) != PIN_GPIO)
		return GPIOF_FUNC;
	return cfg & PIN_OUT ? GPIOF_OUTPUT : GPIOF_INPUT;
}

static int d21x_gpio_get(struct udevice *dev, unsigned int pin)
{
	const struct d21x_bank *bank = d21x_bank(pin);
	struct d21x_pinctrl *priv = dev_get_priv(dev->parent);
	u32 reg = d21x_gpio_function(dev, pin) == GPIOF_OUTPUT ? GPIO_OUT : GPIO_IN;

	return !!(readl(priv->base + bank->index * BANK_STRIDE + reg) & BIT(pin - bank->first));
}

static int d21x_gpio_flags(struct udevice *dev, unsigned int pin, ulong flags)
{
	const struct d21x_bank *bank = d21x_bank(pin);
	struct d21x_pinctrl *priv = dev_get_priv(dev->parent);
	void __iomem *cfg = d21x_cfg(dev->parent, pin);
	u32 mask = 0, value = 0;

	if (flags & GPIOD_MASK_DSTYPE)
		return -EOPNOTSUPP;
	if (FIELD_GET(PIN_MUX, readl(cfg)) != PIN_GPIO)
		return -EBUSY;
	if (flags & GPIOD_MASK_PULL) {
		mask = PIN_PULL;
		value = FIELD_PREP(PIN_PULL, flags & GPIOD_PULL_UP ? PIN_UP : PIN_DOWN);
	}
	if (flags & GPIOD_IS_OUT) {
		u32 reg = flags & GPIOD_IS_OUT_ACTIVE ? GPIO_SET : GPIO_CLR;

		/* Set the latch before enabling the output. */
		writel(BIT(pin - bank->first), priv->base + bank->index * BANK_STRIDE + reg);
		mask |= PIN_IN | PIN_OUT;
		value |= PIN_OUT;
	} else if (flags & GPIOD_IS_IN) {
		mask |= PIN_IN | PIN_OUT;
		value |= PIN_IN;
	}
	clrsetbits_le32(cfg, mask, value);
	return 0;
}

static const struct dm_gpio_ops d21x_gpio_ops = {
	.request = d21x_gpio_request,
	.get_function = d21x_gpio_function,
	.get_value = d21x_gpio_get,
	.set_flags = d21x_gpio_flags,
};

static int d21x_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc = dev_get_uclass_priv(dev);

	uc->bank_name = "gpio";
	uc->gpio_count = D21X_NPINS;
	return 0;
}

static const struct driver d21x_gpio = {
	.name = "d21x_gpio",
	.id = UCLASS_GPIO,
	.ops = &d21x_gpio_ops,
	.probe = d21x_gpio_probe,
};

static int d21x_bind(struct udevice *dev)
{
	if (!CONFIG_IS_ENABLED(DM_GPIO) || !dev_read_bool(dev, "gpio-controller"))
		return 0;
	return device_bind(dev, &d21x_gpio, "d21x_gpio", NULL, dev_ofnode(dev), NULL);
}

static int d21x_probe(struct udevice *dev)
{
	struct d21x_pinctrl *priv = dev_get_priv(dev);
	struct reset_ctl rst;
	int ret;

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	ret = clk_get_by_index(dev, 0, &priv->clk);
	if (ret)
		return ret;
	ret = reset_get_by_index(dev, 0, &rst);
	if (ret)
		return ret;
	ret = clk_enable(&priv->clk);
	if (ret)
		return ret;
	/* Do not pulse reset on a live UART or SPI NAND interface. */
	ret = reset_deassert(&rst);
	if (ret)
		clk_disable(&priv->clk);
	return ret;
}

static int d21x_remove(struct udevice *dev)
{
	struct d21x_pinctrl *priv = dev_get_priv(dev);

	return clk_disable(&priv->clk);
}

static const struct udevice_id d21x_ids[] = {
	{ .compatible = "artinchip,d213-pinctrl" },
	{ }
};

U_BOOT_DRIVER(d21x_pinctrl) = {
	.name = "d21x_pinctrl",
	.id = UCLASS_PINCTRL,
	.of_match = d21x_ids,
	.ops = &d21x_ops,
	.priv_auto = sizeof(struct d21x_pinctrl),
	.bind = d21x_bind,
	.probe = d21x_probe,
	.remove = d21x_remove,
};
