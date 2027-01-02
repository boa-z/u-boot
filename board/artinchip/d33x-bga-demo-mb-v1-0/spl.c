// SPDX-License-Identifier: GPL-2.0+
/* D33x-BGA-DEMO-MB-V1-0, entered in DRAM after the ROM's PBP2 stage. */
#include <fdtdec.h>
#include <image.h>
#include <mtd.h>
#include <spl.h>
#include <asm/csr.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <linux/err.h>
#include <linux/mtd/mtd.h>
#include <linux/sizes.h>

DECLARE_GLOBAL_DATA_PTR;

#define WRI_DRAM_SIZE ((void __iomem *)0x0900f10c)
#define SLOT_START SZ_512K
#define SLOT_SIZE (SZ_2M - SLOT_START)
#define FIT_BUFFER ((void *)CONFIG_SPL_LOAD_FIT_ADDRESS)

void harts_early_init(void)
{
	void __iomem *cmu = (void *)0x18020000;
	void __iomem *prcm = (void *)0x08020000;

	if (csr_read(CSR_MHARTID))
		return;
	/* AP storage parents and RT UART0 at 60 MHz. */
	writel(0x00053100, cmu + 0xf10);
	writel(0x00053100, cmu + 0xf80);
	writel(0x00053100, prcm + 0xf00);
	writel(0x01130013, prcm + 0x840);
	/* Hart 1 joins the SPL SMP rendezvous at the same reset entry. */
	writel(CONFIG_SPL_TEXT_BASE, cmu + 0x194);
	writel(0xa1c00190, cmu + 0xfe8);
	writel(0x01010000, cmu + 0x190);
}

int board_fdt_blob_setup(void **fdtp)
{
	return -EEXIST; /* SPL includes the pre-RAM DTB. */
}

int spl_board_init_f(void)
{
	u32 mib = readl(WRI_DRAM_SIZE);
	int ret = fdtdec_setup_mem_size_base();

	if (ret)
		return ret;
	if (gd->ram_base != CFG_SYS_SDRAM_BASE || gd->ram_size != SZ_256M)
		return -EINVAL;
	/* A zero WRI size means the previous stage supplied no capacity. */
	if (mib && (u64)mib * SZ_1M != gd->ram_size) {
		printf("SPL: WRI reports %u MiB, expected 256 MiB\n", mib);
		return -EINVAL;
	}
	printf("SPL: D33x DRAM 256 MiB (%s)\n", mib ? "WRI and DT" : "DT");
	return 0;
}

u32 spl_boot_device(void)
{
	return BOOT_DEVICE_SPI;
}

static int read_slot(struct mtd_info *mtd)
{
	unsigned int len = 0, total = mtd->writesize;
	loff_t off = SLOT_START;
	size_t actual, chunk;
	int ret;

	if (!mtd_type_is_nand(mtd) || mtd->writesize != SZ_2K ||
	    mtd->erasesize != SZ_128K || mtd->size != SZ_128M)
		return -ENODEV;

	while (len < total) {
		if (off >= SLOT_START + SLOT_SIZE)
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
		ret = mtd_read(mtd, off, chunk, &actual, FIT_BUFFER + len);
		if (ret && !mtd_is_bitflip(ret))
			return ret;
		if (actual != chunk)
			return -EIO;
		if (!len) {
			if (fdt_check_header(FIT_BUFFER))
				return -EINVAL;
			total = fdt_totalsize(FIT_BUFFER);
			if (total > SLOT_SIZE)
				return -EFBIG;
		}
		len += actual;
		off += actual;
	}
	return fit_check_format(FIT_BUFFER, total);
}

static ulong read_fit(struct spl_load_info *load, ulong offset, ulong size,
		      void *buf)
{
	ulong total = fdt_totalsize(FIT_BUFFER);

	if (offset > total || size > total - offset)
		return 0;
	memmove(buf, FIT_BUFFER + offset, size);
	return size;
}

static int load_uboot(struct spl_image_info *image, struct spl_boot_device *dev)
{
	struct spl_load_info load;
	struct mtd_info *mtd;
	int ret;

	puts("SPL: reading D33x-BGA-DEMO-MB-V1-0 U-Boot FIT\n");
	ret = mtd_probe_devices();
	if (ret)
		return ret;
	mtd = get_mtd_device_nm("spi-nand0");
	if (IS_ERR(mtd))
		return PTR_ERR(mtd);
	ret = read_slot(mtd);
	put_mtd_device(mtd);
	if (ret)
		return ret;
	spl_load_init(&load, read_fit, NULL, 1);
	return spl_load_simple_fit(image, &load, 0, FIT_BUFFER);
}

SPL_LOAD_IMAGE_METHOD("SPI NAND", 0, BOOT_DEVICE_SPI, load_uboot);
