// SPDX-License-Identifier: GPL-2.0+
/* Read the kernel slot without disturbing the SPL preload. */
#include "nandfit.h"
#include <dm.h>
#include <image.h>
#include <mtd.h>
#include <spi.h>
#include <time.h>
#include <linux/err.h>
#include <linux/mtd/mtd.h>
#include <linux/sizes.h>

#define SLOT_START	SZ_4M

static int read_slot(struct mtd_info *mtd)
{
	unsigned int len = 0, total = mtd->writesize;
	loff_t off = SLOT_START;
	size_t actual, chunk;
	ulong begin, check_us = 0, data_us = 0;
	uint skipped = 0, reads = 0;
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
			begin = timer_get_us();
			ret = mtd_block_isbad(mtd, off);
			check_us += timer_get_us() - begin;
			if (ret < 0)
				return ret;
			if (ret) {
				skipped++;
				off += mtd->erasesize;
				continue;
			}
		}
		/* Read the header first, then stop at every bad-block boundary. */
		chunk = min_t(size_t, ALIGN(total, mtd->writesize) - len,
			      mtd->erasesize - off % mtd->erasesize);
		begin = timer_get_us();
		ret = mtd_read(mtd, off, chunk, &actual, FIT_BUFFER + len);
		data_us += timer_get_us() - begin;
		reads++;
		if (ret && !mtd_is_bitflip(ret))
			return ret;
		if (actual != chunk)
			return -EIO;
		if (!len) {
			if (IS_ENABLED(CONFIG_XPL_BUILD))
				printf("SPL: FIT magic %08x, size %u\n",
				       fdt_magic(FIT_BUFFER), fdt_totalsize(FIT_BUFFER));
			if (fdt_check_header(FIT_BUFFER))
				return -EINVAL;
			total = fdt_totalsize(FIT_BUFFER);
			if (total > D213ECV_SLOT_SIZE)
				return -EFBIG;
		}
		len += actual;
		off += actual;
	}
	if (IS_ENABLED(CONFIG_SPL_BUILD))
		printf("SPL: NAND reads=%u skipped=%u badcheck_us=%lu data_us=%lu\n",
		       reads, skipped, check_us, data_us);
	return fit_check_format(FIT_BUFFER, total);
}

static int read_fast(struct mtd_info *mtd)
{
	struct spi_slave *slave;
	uint saved;
	int ret, restore;

	if (!mtd->dev || device_get_uclass_id(mtd->dev->parent) != UCLASS_SPI)
		return -ENODEV;
	slave = dev_get_parent_priv(mtd->dev);
	if (!slave || slave->max_hz != 20000000)
		return -EINVAL;

	/* SPI MEM claims the bus for each operation, including status reads. */
	saved = slave->max_hz;
	slave->max_hz = 50000000;
	ret = read_slot(mtd);
	slave->max_hz = saved;
	restore = spi_claim_bus(slave);
	if (restore)
		return restore;
	spi_release_bus(slave);
	return ret;
}

int d213ecv_load_slot(bool fast)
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
	if (IS_ENABLED(CONFIG_SPL_BUILD) && IS_ENABLED(CONFIG_D213_SPL_NAND_FAST) && fast)
		ret = read_fast(mtd);
	else
		ret = read_slot(mtd);
	put_mtd_device(mtd);
	return ret;
}
