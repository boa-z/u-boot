// SPDX-License-Identifier: GPL-2.0+
/* Read the kernel slot without disturbing the SPL preload. */
#include "nandfit.h"
#include <dm.h>
#include <image.h>
#include <mtd.h>
#include <spi.h>
#include <linux/err.h>
#include <linux/mtd/mtd.h>
#include <linux/sizes.h>

#define SLOT_START	SZ_4M

static int read_slot(struct mtd_info *mtd, void *buf, unsigned int known_size)
{
	unsigned int len = 0, total = mtd->writesize;
	loff_t off = SLOT_START;
	size_t actual, chunk;
	int ret;

	if (!mtd_type_is_nand(mtd) || mtd->writesize != SZ_2K ||
	    mtd->erasesize != SZ_128K || mtd->size != SZ_128M)
		return -ENODEV;

	if (IS_ENABLED(CONFIG_XPL_BUILD))
		puts("SPL: NAND ready, reading kernel slot\n");
	while (len < total) {
		if (off >= SLOT_START + D213ECV_SLOT_SIZE)
			return -ENOSPC;
		if (!(off % mtd->erasesize)) {
			ret = mtd_block_isbad(mtd, off);
			if (ret < 0)
				return ret;
			if (ret) {
				off += mtd->erasesize;
				continue;
			}
		}
		/* Read the header first, then stop at every bad-block boundary. */
		chunk = min_t(size_t, ALIGN(total, mtd->writesize) - len,
			      mtd->erasesize - off % mtd->erasesize);
		ret = mtd_read(mtd, off, chunk, &actual, buf + len);
		if (ret && !mtd_is_bitflip(ret))
			return ret;
		if (actual != chunk)
			return -EIO;
		if (!len && known_size) {
			/* Never interpret the trial header or use it for bounds. */
			total = known_size;
		} else if (!len) {
			if (IS_ENABLED(CONFIG_XPL_BUILD))
				printf("SPL: FIT magic %08x, size %u\n",
				       fdt_magic(buf), fdt_totalsize(buf));
			if (fdt_check_header(buf))
				return -EINVAL;
			total = fdt_totalsize(buf);
			if (total > D213ECV_SLOT_SIZE)
				return -EFBIG;
		}
		len += actual;
		off += actual;
	}
	return known_size ? 0 : fit_check_format(buf, total);
}

int d213ecv_load_slot(void)
{
	struct mtd_info *mtd;
	int ret;

	ret = mtd_probe_devices();
	if (ret)
		return ret;
	mtd = get_mtd_device_nm("spi-nand0");
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);
	if (IS_ENABLED(CONFIG_SPL_BUILD))
		d213_probe_done();
	ret = read_slot(mtd, FIT_BUFFER, 0);
	put_mtd_device(mtd);
	return ret;
}

int d213_trial_read(void *buf, unsigned int size)
{
	struct mtd_info *mtd;
	struct spi_slave *slave;
	uint saved;
	int ret, restore;

	if (!IS_ENABLED(CONFIG_SPL_BUILD) || !IS_ENABLED(CONFIG_D213_SPL_NAND_TRIAL))
		return -EOPNOTSUPP;
	mtd = get_mtd_device_nm("spi-nand0");
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);
	ret = -EINVAL;
	if (!size || size > D213ECV_SLOT_SIZE || !mtd->dev ||
	    device_get_uclass_id(mtd->dev->parent) != UCLASS_SPI)
		goto out;
	slave = dev_get_parent_priv(mtd->dev);
	if (!slave || slave->max_hz != 20000000)
		goto out;

	/* SPI MEM claims the bus for each operation, including status reads. */
	saved = slave->max_hz;
	slave->max_hz = 50000000;
	ret = read_slot(mtd, buf, size);
	slave->max_hz = saved;
	restore = spi_claim_bus(slave);
	if (!restore)
		spi_release_bus(slave);
	else
		ret = restore;
out:
	put_mtd_device(mtd);
	return ret;
}
