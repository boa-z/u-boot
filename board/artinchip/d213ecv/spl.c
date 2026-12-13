// SPDX-License-Identifier: GPL-2.0+
/* D213ECV NAND boot after the DDR pre-boot program. */
#include <fdtdec.h>
#include <spl.h>
#include <asm/csr.h>
#include <asm/io.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include "nandfit.h"

#define CMU_BASE	0x18020000UL
#define GPIO_BASE	0x18700000UL
#define PLL_INT1	0x004
#define APB0		0x120
#define SPI0		0x460
#define SDMC1		0x474
#define GPIO_CLK	0x83c
#define UART0		0x840
#define PLL_GATE	BIT(31)
#define PLL_ICP		GENMASK(28, 24)
#define PLL_OUT		BIT(20)
#define PLL_SYS_OUT	BIT(18)
#define PLL_EN		BIT(16)
#define PLL_N		GENMASK(15, 8)
#define CLK_ENABLE	(BIT(13) | BIT(12) | BIT(8))
#define DIV_MASK	GENMASK(4, 0)
#define PIN_PULL	GENMASK(9, 8)
#define PIN_DRIVE	GENMASK(6, 4)
#define PIN_MUX		GENMASK(3, 0)

#define UART_BASE	((void *)0x18710000UL)

static void trace_uart(char c)
{
	unsigned int i;

	for (i = 0; i < 100000; i++) {
		if (readl(UART_BASE + 0x14) & BIT(6)) {
			if (c)
				writel(c, UART_BASE);
			return;
		}
	}
}

static void pll_int1_start(void __iomem *reg)
{
	u32 val = PLL_GATE | FIELD_PREP(PLL_ICP, 8) | PLL_SYS_OUT |
		  PLL_EN | FIELD_PREP(PLL_N, 50 - 1);
	unsigned int i;

	/* Allow at least 200 us at the board's maximum CPU frequency. */
	writel(val, reg);
	for (i = 0; i < 300000; i++)
		asm volatile ("nop");
	writel(val | PLL_OUT, reg);
}

void harts_early_init(void)
{
	void __iomem *cmu = (void *)CMU_BASE;
	void __iomem *pb = (void *)(GPIO_BASE + 0x180);
	unsigned int pin;

	trace_uart('H');
	trace_uart(0);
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
	trace_uart('U');

	/*
	 * PBP already trained DDR on PLL_FRA0. We execute from that DDR,
	 * so leave the parent and its spread spectrum settings untouched.
	 */
	clrsetbits_le32(cmu + SPI0, DIV_MASK, 5);
	clrsetbits_le32(cmu + SDMC1, DIV_MASK, 11);
	trace_uart('D');
	for (pin = 0; pin < 6; pin++)
		clrsetbits_le32(pb + 4 * pin, PIN_PULL | PIN_DRIVE | PIN_MUX,
				FIELD_PREP(PIN_DRIVE, 3) | 3);
	trace_uart('P');
	trace_uart(0);
}

int board_fdt_blob_setup(void **fdtp)
{
	/* PBP supplies its private data in a1. Use the appended SPL DTB. */
	trace_uart('F');
	trace_uart(0);
	return -EEXIST;
}

u32 spl_boot_device(void)
{
	return BOOT_DEVICE_SPI;
}

/* GTC is already running at 4 MHz when TPL enters SPL. */
static u32 stamp(void)
{
	return readl((void *)0x19050008UL);
}

static u32 start, probed, loaded, verified;
static u32 sha_ticks, sha_bytes, copy_ticks, copy_bytes;
static bool measuring;

void d213_probe_done(void)
{
	probed = stamp();
}

void __wrap_sha256_csum_wd(const u8 *input, uint len, u8 *out, uint chunk)
{
	u32 before = measuring ? stamp() : 0;

	__real_sha256_csum_wd(input, len, out, chunk);
	if (measuring) {
		sha_ticks += stamp() - before;
		sha_bytes += len;
	}
}

void *__wrap_memmove(void *dst, const void *src, size_t len)
{
	bool payload = measuring && (ulong)src >= (ulong)FIT_BUFFER &&
		       (ulong)src < (ulong)FIT_BUFFER + D213ECV_SLOT_SIZE;
	u32 before = payload ? stamp() : 0;
	void *ret = __real_memmove(dst, src, len);

	if (payload) {
		copy_ticks += stamp() - before;
		copy_bytes += len;
	}
	return ret;
}

void spl_board_prepare_for_boot(void)
{
	u32 end = stamp();

	printf("SPL: probe_us=%u read_us=%u fit_bytes=%u\n",
	       (probed - start) / 4, (loaded - probed) / 4, fdt_totalsize(FIT_BUFFER));
	printf("SPL: sha_us=%u sha_bytes=%u copy_us=%u copy_bytes=%u\n",
	       sha_ticks / 4, sha_bytes, copy_ticks / 4, copy_bytes);
	printf("SPL: fit_us=%u handoff_us=%u total_us=%u\n",
	       (verified - loaded) / 4, (end - verified) / 4, (end - start) / 4);
}

/* The slot reader has already staged the entire embedded FIT. */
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

static int spl_nandfit(struct spl_image_info *image, struct spl_boot_device *bootdev)
{
	struct spl_load_info load;
	int ret;

	/* Enable the C906 instruction cache for PIO and software SHA256. */
	puts("SPL: enabling C906 I-cache\n");
	csr_set(0x7c1, BIT(0));
	asm volatile ("fence.i" ::: "memory");
	puts("SPL: probing SPI NAND\n");
	start = stamp();
	ret = d213ecv_load_slot();
	loaded = stamp();

	if (ret) {
		printf("SPL: NAND error %d\n", ret);
		return ret;
	}
	puts("SPL: verifying FIT\n");
	spl_load_init(&load, read_fit, NULL, 1);
	measuring = true;
	ret = spl_load_simple_fit(image, &load, 0, FIT_BUFFER);
	measuring = false;
	verified = stamp();
	return ret;
}

SPL_LOAD_IMAGE_METHOD("SPI NAND", 0, BOOT_DEVICE_SPI, spl_nandfit);
