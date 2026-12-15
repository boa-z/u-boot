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
	clrsetbits_le32(cmu + SPI0, DIV_MASK, 5);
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
	return BOOT_DEVICE_SPI;
}

/* GTC is already running at 4 MHz when TPL enters SPL. */
static u32 stamp(void)
{
	return readl((void *)0x19050008UL);
}

static u32 start, probed, loaded, verify_start, verified;
static u32 sha_ticks, sha_bytes, copy_ticks, copy_bytes;
static bool measuring;
static u32 attempt;

/* C906 M-mode cache controls, as used by Luban arch/riscv/cpu/c906. */
#define C906_MXSTATUS	0x7c0
#define C906_ISA_EN	BIT(22)
#define C906_MHCR	0x7c1
#define C906_DCACHE	BIT(1)
#define C906_ALLOCATE	BIT(2)
#define C906_WRITEBACK	BIT(3)
#define C906_WBR	BIT(8)

static bool hash_cache;
static u32 cached_bytes;
static bool copy_cache;
static u32 cached_copy_bytes, compare_ticks;

/* No device owns these buffers between NAND completion and FIT handoff.
 * Keep all memory references outside the cache transition instructions.
 */
static inline ulong cache_begin(void)
{
	ulong saved = csr_read(C906_MHCR);

	/* th.dcache.iall, th.sync.is: discard stale lines after RX DMA. */
	asm volatile("fence iorw, iorw\n\t.long 0x0020000b\n\t.long 0x01b0000b"
		     ::: "memory");
	csr_set(C906_MHCR, C906_DCACHE | C906_ALLOCATE | C906_WRITEBACK | C906_WBR);
	asm volatile(".long 0x01b0000b" ::: "memory");
	return saved;
}

static inline void cache_end(ulong saved)
{
	/* Commit the stack and all results to DDR before restoring MHCR. */
	asm volatile(".long 0x0030000b\n\t.long 0x01b0000b\n\t"
		     "csrw 0x7c1, %0\n\t.long 0x01b0000b\n\tfence iorw, iorw"
		     : : "r"(saved) : "memory");
	if (csr_read(C906_MHCR) != saved)
		panic("SPL: MHCR restore failed");
}

static ulong cached_sha256(const u8 *input, uint len, u8 *out, uint chunk)
{
	ulong saved = cache_begin();
	ulong active = csr_read(C906_MHCR);

	__real_sha256_csum_wd(input, len, out, chunk);
	cache_end(saved);
	return active;
}

static bool check_hash_cache(int key)
{
	u8 ref[SHA256_SUM_LEN], test[SHA256_SUM_LEN];
	ulong saved = csr_read(C906_MHCR), active;
	u32 before, plain, trial;

	if (key == 'U') {
		puts("SPL: SHA256 uncached by request\n");
		return false;
	}
	if (!(csr_read(C906_MXSTATUS) & C906_ISA_EN) || (saved & C906_DCACHE) ||
	    fdt_totalsize(FIT_BUFFER) < SZ_4K)
		return false;

	/* Compare identical input across the transition before trusting it. */
	before = stamp();
	__real_sha256_csum_wd(FIT_BUFFER, SZ_4K, ref, SZ_4K);
	plain = stamp() - before;
	before = stamp();
	active = cached_sha256(FIT_BUFFER, SZ_4K, test, SZ_4K);
	trial = stamp() - before;
	printf("SPL: SHA256 4K plain_us=%u trial_us=%u MHCR=%lx/%lx/%lx\n",
	       plain / 4, trial / 4, saved, active, csr_read(C906_MHCR));
	if (memcmp(ref, test, sizeof(ref))) {
		puts("SPL: SHA256 trial mismatch, using uncached verification\n");
		return false;
	}
	puts("SPL: SHA256 trial match\n");
	return active & C906_DCACHE;
}

void d213_probe_done(void)
{
	probed = stamp();
}

void __wrap_sha256_csum_wd(const u8 *input, uint len, u8 *out, uint chunk)
{
	u32 before = measuring ? stamp() : 0;

	if (measuring && hash_cache && len >= SZ_4K) {
		cached_sha256(input, len, out, chunk);
		cached_bytes += len;
	} else {
		__real_sha256_csum_wd(input, len, out, chunk);
	}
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
	void *ret;

	/* Only qualify non-overlapping FIT loads to the lower DDR window. */
	if (payload && copy_cache && len >= SZ_4K &&
	    len <= (ulong)FIT_BUFFER + D213ECV_SLOT_SIZE - (ulong)src &&
	    (ulong)dst >= CFG_SYS_SDRAM_BASE && (ulong)dst < CONFIG_SPL_TEXT_BASE &&
	    len <= CONFIG_SPL_TEXT_BASE - (ulong)dst) {
		ulong saved = cache_begin();

		ret = __real_memmove(dst, src, len);
		cache_end(saved);
		copy_ticks += stamp() - before;
		copy_bytes += len;
		cached_copy_bytes += len;
		before = stamp();
		if (memcmp(dst, src, len)) {
			puts("SPL: copy mismatch, retry uncached\n");
			copy_cache = false;
			__real_memmove(dst, src, len);
			if (memcmp(dst, src, len))
				panic("SPL: DDR copy failed");
		}
		compare_ticks += stamp() - before;
		return ret;
	}
	ret = __real_memmove(dst, src, len);
	if (payload) {
		copy_ticks += stamp() - before;
		copy_bytes += len;
	}
	return ret;
}

void spl_board_prepare_for_boot(void)
{
	u32 end = stamp();

	/* Publish loaded code before the M-mode firmware handoff. */
	asm volatile ("fence rw, rw\n\tfence.i" ::: "memory");
	if (cached_copy_bytes)
		printf("SPL: checked_copy_bytes=%u compare_us=%u\n",
		       cached_copy_bytes, compare_ticks / 4);
	if (attempt != start)
		printf("SPL: retry_overhead_us=%u included in total\n", (attempt - start) / 4);

	printf("SPL: SHA256 cached_bytes=%u setup_us=%u\n", cached_bytes,
	       (verify_start - loaded) / 4);
	printf("SPL: probe_us=%u read_us=%u fit_bytes=%u\n",
	       (probed - attempt) / 4, (loaded - probed) / 4, fdt_totalsize(FIT_BUFFER));
	printf("SPL: sha_us=%u sha_bytes=%u copy_us=%u copy_bytes=%u\n",
	       sha_ticks / 4, sha_bytes, copy_ticks / 4, copy_bytes);
	printf("SPL: fit_us=%u handoff_us=%u total_us=%u\n",
	       (verified - verify_start) / 4, (end - verified) / 4, (end - start) / 4);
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

static int load_nandfit(struct spl_image_info *image, bool fast, int *key)
{
	struct spl_load_info load;
	int ret;

	ret = d213ecv_load_slot(fast);
	loaded = stamp();
	if (ret) {
		printf("SPL: NAND error %d\n", ret);
		return ret;
	}
	if ((IS_ENABLED(CONFIG_D213_SPL_HASH_CACHE) || fast) && !*key && tstc())
		*key = getchar();
	if (fast && *key == 'S') {
		puts("SPL: slow read by request\n");
		return -EAGAIN;
	}
	if (IS_ENABLED(CONFIG_D213_SPL_HASH_CACHE))
		hash_cache = check_hash_cache(*key);
	copy_cache = hash_cache && *key == 'C';
	if (*key == 'C')
		printf("SPL: checked copy %s\n", copy_cache ? "enabled" : "unavailable");
	puts("SPL: verifying FIT\n");
	spl_load_init(&load, read_fit, NULL, 1);
	verify_start = stamp();
	measuring = true;
	ret = spl_load_simple_fit(image, &load, 0, FIT_BUFFER);
	measuring = false;
	verified = stamp();
	return ret;
}

static int spl_nandfit(struct spl_image_info *image, struct spl_boot_device *bootdev)
{
	struct spl_image_info initial = *image;
	bool fast = IS_ENABLED(CONFIG_D213_SPL_NAND_FAST);
	int key = 0, ret;

	/* Enable the C906 instruction cache for PIO and software SHA256. */
	puts("SPL: enabling C906 I-cache\n");
	csr_set(C906_MHCR, BIT(0));
	asm volatile ("fence.i" ::: "memory");
	puts("SPL: probing SPI NAND\n");
	if (IS_ENABLED(CONFIG_D213_SPL_HASH_CACHE))
		puts("SPL: U during NAND read for uncached SHA256, C for checked cached copy\n");
	if (fast)
		puts("SPL: S during NAND read for slow retry, default 50 MHz\n");
	start = stamp();
	attempt = start;
	ret = load_nandfit(image, fast, &key);
	if (!fast || !ret)
		return ret;

	/* A late hash failure may already have populated the image descriptor. */
	printf("SPL: retry NAND at board rate rc=%d\n", ret);
	*image = initial;
	sha_ticks = 0;
	sha_bytes = 0;
	copy_ticks = 0;
	copy_bytes = 0;
	cached_bytes = 0;
	cached_copy_bytes = 0;
	compare_ticks = 0;
	attempt = stamp();
	return load_nandfit(image, false, &key);
}

SPL_LOAD_IMAGE_METHOD("SPI NAND", 0, BOOT_DEVICE_SPI, spl_nandfit);
