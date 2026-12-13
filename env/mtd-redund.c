// SPDX-License-Identifier: GPL-2.0+
/* Redundant environments in two bounded NAND erase regions. */

#include <env.h>
#include <env_internal.h>
#include <malloc.h>
#include <mtd.h>
#include <asm/cache.h>
#include <asm/global_data.h>
#include <linux/err.h>
#include <linux/mtd/mtd.h>

DECLARE_GLOBAL_DATA_PTR;

struct env_copy {
	env_t *image;
	loff_t offset;
	int error;
};

static int env_mtd_find(struct mtd_info *mtd, loff_t start, loff_t *offset)
{
	loff_t pos;
	int ret;

	for (pos = start; pos < start + CONFIG_ENV_RANGE; pos += mtd->erasesize) {
		ret = mtd_block_isbad(mtd, pos);
		if (ret < 0)
			return ret;
		if (!ret) {
			*offset = pos;
			return 0;
		}
	}
	return -ENOSPC;
}

static int env_mtd_read(struct mtd_info *mtd, loff_t offset, env_t *image)
{
	size_t actual;
	int ret;

	ret = mtd_read(mtd, offset, CONFIG_ENV_SIZE, &actual, (u8 *)image);
	if (ret && !mtd_is_bitflip(ret))
		return ret;
	return actual == CONFIG_ENV_SIZE ? 0 : -EIO;
}

static int env_mtd_write(struct mtd_info *mtd, struct env_copy *copies)
{
	struct erase_info erase = { .mtd = mtd, .len = CONFIG_ENV_SIZE };
	env_t *image = copies[0].image, *verify = copies[1].image;
	int ret, target;
	size_t actual;
	u8 serial = 1;

	/* Re-evaluate the on-flash serial after a previous failed save. */
	ret = env_check_redund((char *)image, copies[0].error,
			       (char *)verify, copies[1].error);
	if (!ret) {
		target = gd->env_valid == ENV_VALID;
		serial = copies[!target].image->flags + 1;
	} else if (ret == -ENOMSG) {
		/* No valid CRC yet. Prefer the first readable area. */
		target = !!copies[0].error;
	} else {
		return ret;
	}
	if (copies[target].error)
		return copies[target].error;

	ret = env_export(image);
	if (ret)
		return ret;
	image->flags = serial;
	erase.addr = copies[target].offset;
	ret = mtd_erase(mtd, &erase);
	if (ret)
		return ret;
	ret = mtd_write(mtd, erase.addr, CONFIG_ENV_SIZE, &actual, (u8 *)image);
	if (ret)
		return ret;
	if (actual != CONFIG_ENV_SIZE)
		return -EIO;
	ret = env_mtd_read(mtd, erase.addr, verify);
	if (ret)
		return ret;
	if (memcmp(image, verify, CONFIG_ENV_SIZE))
		return -EIO;
	gd->env_valid = target ? ENV_REDUND : ENV_VALID;
	return 0;
}

static int env_mtd_access(bool save)
{
	static const u64 starts[] = { CONFIG_ENV_OFFSET, CONFIG_ENV_OFFSET_REDUND };
	struct env_copy copies[2] = { };
	struct mtd_info *mtd;
	u64 range = CONFIG_ENV_RANGE;
	int ret, i;

	ret = mtd_probe_devices();
	if (ret)
		return ret;
	mtd = get_mtd_device_nm(CONFIG_ENV_MTD_DEV);
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);

	ret = -EINVAL;
	if (!mtd_type_is_nand(mtd) || !mtd->erasesize ||
	    mtd->erasesize != CONFIG_ENV_SIZE || range < mtd->erasesize ||
	    range % mtd->erasesize || range > mtd->size ||
	    max(starts[0], starts[1]) - min(starts[0], starts[1]) < range)
		goto out;

	for (i = 0; i < ARRAY_SIZE(copies); i++) {
		struct env_copy *copy = &copies[i];

		if (starts[i] % mtd->erasesize || starts[i] > mtd->size - range)
			goto out;
		copy->image = memalign(ARCH_DMA_MINALIGN, CONFIG_ENV_SIZE);
		if (!copy->image) {
			ret = -ENOMEM;
			goto out;
		}
		copy->error = env_mtd_find(mtd, starts[i], &copy->offset);
		if (!copy->error)
			copy->error = env_mtd_read(mtd, copy->offset, copy->image);
	}

	if (save)
		ret = env_mtd_write(mtd, copies);
	else
		ret = env_import_redund((char *)copies[0].image, copies[0].error,
					(char *)copies[1].image, copies[1].error,
					H_EXTERNAL);
out:
	free(copies[0].image);
	free(copies[1].image);
	put_mtd_device(mtd);
	return ret;
}

static int env_mtd_load(void)
{
	int ret = env_mtd_access(false);

	if (ret && ret != -ENOMSG && !(gd->flags & GD_FLG_ENV_READY))
		env_set_default("MTD load failed", 0);
	return ret;
}

static int env_mtd_save(void)
{
	return env_mtd_access(true);
}

U_BOOT_ENV_LOCATION(mtd) = {
	.location = ENVL_MTD,
	ENV_NAME("MTD")
	.load = env_mtd_load,
	.save = ENV_SAVE_PTR(env_mtd_save),
};
