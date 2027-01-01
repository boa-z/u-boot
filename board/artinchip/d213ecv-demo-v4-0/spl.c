// SPDX-License-Identifier: GPL-2.0+
/* D213ECV NAND boot after TPL. */
#include <fdtdec.h>
#include <spl.h>
#include <stdio.h>
#include <u-boot/sha256.h>
#include <asm/csr.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include "nandfit.h"

#define CMU_BASE 0x18020000UL
#define GPIO_BASE 0x18700000UL
#define PLL_INT1 0x004
#define APB0 0x120
#define SPI0 0x460
#define SDMC1 0x474
#define GPIO_CLK 0x83c
#define UART0 0x840
#define PLL_GATE BIT(31)
#define PLL_ICP GENMASK(28, 24)
#define PLL_OUT BIT(20)
#define PLL_SYS_OUT BIT(18)
#define PLL_EN BIT(16)
#define PLL_N GENMASK(15, 8)
#define CLK_ENABLE (BIT(13) | BIT(12) | BIT(8))
#define DIV_MASK GENMASK(4, 0)
#define PIN_PULL GENMASK(9, 8)
#define PIN_DRIVE GENMASK(6, 4)
#define PIN_MUX GENMASK(3, 0)

#define UART_BASE ((void *)0x18710000UL)
#define C906_MHCR 0x7c1

static void pll_int1_start(void __iomem *reg)
{
	u32 val = PLL_GATE | FIELD_PREP(PLL_ICP, 8) | PLL_SYS_OUT | PLL_EN |
		  FIELD_PREP(PLL_N, 50 - 1);
	unsigned int i;

	/* Allow at least 200 us at the board's maximum CPU frequency. */
	writel(val, reg);
	for (i = 0; i < 300000; i++)
		asm volatile("nop");
	writel(val | PLL_OUT, reg);
}

void harts_early_init(void)
{
	void __iomem *cmu = (void *)CMU_BASE;
	void __iomem *pb = (void *)(GPIO_BASE + 0x180);
	unsigned int pin;

	/* Drain the TPL console before switching the UART parent. */
	for (unsigned int i = 0; i < 100000; i++) {
		if (readl(UART_BASE + 0x14) & BIT(6))
			break;
	}
	/* Keep the APB on the oscillator during the 1.2 GHz PLL transition. */
	clrbits_le32(cmu + APB0, BIT(8));
	writel(0, cmu + UART0);
	pll_int1_start(cmu + PLL_INT1);
	clrsetbits_le32(cmu + APB0, DIV_MASK, BIT(8) | 11);
	setbits_le32(cmu + GPIO_CLK, CLK_ENABLE);
	clrsetbits_le32((void *)(GPIO_BASE + 0x80), PIN_MUX, 5);
	clrsetbits_le32((void *)(GPIO_BASE + 0x84), PIN_MUX, 5);
	writel(CLK_ENABLE | 24, cmu + UART0);
	/* 48 MHz UART0, 115200 8N1 until the DM serial driver takes over. */
	writel(0x83, UART_BASE + 0xc);
	writel(26, UART_BASE);
	writel(0, UART_BASE + 4);
	writel(3, UART_BASE + 0xc);

	/*
	 * TPL already trained DDR on PLL_FRA0. We execute from that DDR,
	 * so leave the parent and its spread spectrum settings untouched.
	 */
	/* The ROM may gate SPI0 again after loading SPL. */
	clrsetbits_le32(cmu + SPI0, DIV_MASK, CLK_ENABLE | 5);
	/* 200 MHz module clock, divided by at least four at the card. */
	clrsetbits_le32(cmu + SDMC1, DIV_MASK, 2);
	for (pin = 0; pin < 6; pin++)
		clrsetbits_le32(pb + 4 * pin, PIN_PULL | PIN_DRIVE | PIN_MUX,
				FIELD_PREP(PIN_DRIVE, 3) | 3);
}

int board_fdt_blob_setup(void **fdtp)
{
	/* Use the appended SPL DTB. */
	return -EEXIST;
}

u32 spl_boot_device(void)
{
	if (IS_ENABLED(CONFIG_D213_SPL_USB_BOOT))
		return BOOT_DEVICE_RAM;
	/* BootROM passes the source in a0. USB downloads place the FIT in RAM. */
	register ulong boot_param asm("a0");
	if ((boot_param & 0xf) == 7)
		return BOOT_DEVICE_RAM;
	return BOOT_DEVICE_SPI;
}

void spl_board_prepare_for_boot(void)
{
	asm volatile("fence rw, rw\n\tfence.i" ::: "memory");
}

void *board_spl_fit_buffer_addr(ulong size, int sectors, int bl_len)
{
	return size <= D213ECV_SLOT_SIZE ? FIT_BUFFER : NULL;
}

static ulong read_fit(struct spl_load_info *load, ulong offset, ulong size,
		      void *buf)
{
	if (offset > D213ECV_SLOT_SIZE || size > D213ECV_SLOT_SIZE - offset)
		return 0;
	if (buf != FIT_BUFFER + offset)
		memmove(buf, FIT_BUFFER + offset, size);
	return size;
}

static int load_nandfit(struct spl_image_info *image, bool fast)
{
	struct spl_load_info load;
	int ret;

	ret = d213ecv_load_slot(fast);
	if (ret) {
		printf("SPL: NAND error %d\n", ret);
		return ret;
	}
	puts("SPL: verifying FIT\n");
	spl_load_init(&load, read_fit, NULL, 1);
	return spl_load_simple_fit(image, &load, 0, FIT_BUFFER);
}

static int spl_nandfit(struct spl_image_info *image,
		       struct spl_boot_device *bootdev)
{
	struct spl_image_info initial = *image;
	bool fast = IS_ENABLED(CONFIG_D213_SPL_NAND_FAST);
	int ret;

	puts("SPL: enabling C906 I-cache\n");
	csr_set(C906_MHCR, BIT(0));
	asm volatile("fence.i" ::: "memory");
	puts("SPL: probing SPI NAND\n");
	if (fast)
		puts("SPL: S during NAND read for slow retry, default 50 MHz\n");
	ret = load_nandfit(image, fast);
	if (!fast || !ret)
		return ret;

	printf("SPL: retry NAND at board rate rc=%d\n", ret);
	*image = initial;
	return load_nandfit(image, false);
}

SPL_LOAD_IMAGE_METHOD("SPI NAND", 0, BOOT_DEVICE_SPI, spl_nandfit);
