// SPDX-License-Identifier: GPL-2.0-only
/*
 * ArtInChip D213 factory trim. Offsets and masks follow the Linux
 * artinchip-d213-sid driver and the board's DDR type check in TPL.
 */
#include <clk.h>
#include <dm.h>
#include <misc.h>
#include <reset.h>
#include <asm/io.h>
#include <linux/err.h>
#include <linux/iopoll.h>

#define SID_STATE	GENMASK(11, 8)
#define SID_IDLE	(2 << 8)
#define SID_SHADOW	0x200

/* Only read shadow words containing public board calibration data. */
static const u32 d213_sid_fields[] = {
	/* CP version occupies bits 25:20 in the last CHIPID word. */
	[0x10 / 4 ... 0x1c / 4] = GENMASK(31, 0),
	[0x24 / 4] = GENMASK(23, 16), /* DDR type and reference temperature */
	[0x28 / 4] = GENMASK(7, 0),   /* LDO trim */
	[0x2c / 4] = GENMASK(23, 0),  /* Two ADC codes */
};

static int d213_sid_read(struct udevice *dev, int offset, void *buf, int size)
{
	u8 *data = dev_get_priv(dev);

	if (offset < 0 || size < 0 || offset > sizeof(d213_sid_fields) ||
	    size > sizeof(d213_sid_fields) - offset)
		return -EINVAL;
	memcpy(buf, data + offset, size);
	return size;
}

static int d213_sid_probe(struct udevice *dev)
{
	__le32 *data = dev_get_priv(dev);
	struct reset_ctl *rst;
	void __iomem *base;
	struct clk *clk;
	fdt_size_t size;
	u32 val;
	int ret, err;

	base = dev_read_addr_size_index_ptr(dev, 0, &size);
	if (!base || size < SID_SHADOW + sizeof(d213_sid_fields))
		return -EINVAL;
	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	rst = devm_reset_control_get_by_index(dev, 0);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	ret = clk_enable(clk);
	if (ret)
		return ret;
	ret = reset_deassert(rst);
	if (ret)
		goto disable;
	ret = readl_poll_timeout(base, val, (val & SID_STATE) == SID_IDLE, 10000);
	if (ret)
		goto disable;

	/* Keep the original byte offsets for NVMEM consumers. */
	for (int i = 0; i < ARRAY_SIZE(d213_sid_fields); i++) {
		if (!d213_sid_fields[i])
			continue;
		val = readl(base + SID_SHADOW + i * sizeof(*data));
		data[i] = cpu_to_le32(val & d213_sid_fields[i]);
	}

disable:
	err = clk_disable(clk);
	return ret ? ret : err;
}

static const struct misc_ops d213_sid_ops = {
	.read = d213_sid_read,
};

static const struct udevice_id d213_sid_ids[] = {
	{ .compatible = "artinchip,d213-sid" },
	{ }
};

U_BOOT_DRIVER(d213_sid) = {
	.name = "d213_sid",
	.id = UCLASS_MISC,
	.of_match = d213_sid_ids,
	.probe = d213_sid_probe,
	.ops = &d213_sid_ops,
	.priv_auto = sizeof(d213_sid_fields),
};
