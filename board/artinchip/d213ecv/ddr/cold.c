// SPDX-License-Identifier: MIT
/* D213ECV P10 only. Run from SRAM before any DRAM access. */
#include <asm/io.h>
#include "handshake.h"
#include "memcheck.h"
#include "pdat.h"
#include "tpl-ddr.h"

#define UART 0x18710000U

u32 reg_read(uintptr_t addr)
{
	u32 value = __raw_readl(addr);

	__asm__ volatile ("fence iorw, iorw" ::: "memory");
	return value;
}

void reg_write(uintptr_t addr, u32 value)
{
	__raw_writel(value, addr);
	__asm__ volatile ("fence iorw, iorw" ::: "memory");
}

static void put(char c)
{
	for (unsigned int i = 0; i < 100000; i++) {
		if (reg_read(UART + 0x14) & 0x20) {
			reg_write(UART, c);
			return;
		}
	}
}

void text(const char *s)
{
	while (*s)
		put(*s++);
}

void show(const char *name, u32 value)
{
	text(name);
	for (int shift = 28; shift >= 0; shift -= 4)
		put("0123456789abcdef"[(value >> shift) & 15]);
}

void pll_sample(unsigned int stage, u32 ticks, u32 gen,
		unsigned int high, unsigned int samples)
{
	(void)ticks;
	(void)high;
	(void)samples;
	put('0' + stage);
	show(" GEN=", gen);
	text("\r\n");
}

static void progress(void)
{
	put('.');
}

static int full_requested(void)
{
	const u32 ticks = CONFIG_D213_TPL_TEST_WINDOW_MS * 4000U;
	u32 start;

	text(TPL_TAG "T=full at power-on, default sample\r\n");
	start = reg_read(0x19050008);
	/* Bound both a stalled GTC and a continuously busy UART. */
	for (unsigned int i = 0; i < 50000000; i++) {
		if ((reg_read(UART + 0x14) & 1) && (reg_read(UART) & 0xff) == 'T')
			return 1;
		if (reg_read(0x19050008) - start >= ticks)
			break;
	}
	return 0;
}

static long check_ram(int full)
{
	u64 *base = (u64 *)0x40000000UL;
	const size_t words = (128UL << 20) / sizeof(*base);

	for (unsigned int pass = 0; pass < 2; pass++) {
		u64 invert = pass ? ~0ULL : 0;
		size_t i;

		text(pass ? TPL_TAG "inverse write" : TPL_TAG "address write");
		cold_sweep(base, words, invert, full, 0, progress);
		__asm__ volatile ("fence iorw, iorw" ::: "memory");
		text(" verify");
		i = cold_sweep(base, words, invert, full, 1, progress);
		if (i != words) {
			show(" FAIL addr=", (uintptr_t)&base[i]);
			text("\r\n");
			return 0;
		}
		text(" OK\r\n");
	}
	text(full ? TPL_TAG "128 MiB x2 PASS\r\n" : TPL_TAG "sample x2 PASS\r\n");
	return 128;
}

static long train_ddr(void)
{
	int full, rc;

	full = full_requested();
	text(full ? TPL_TAG "full\r\n" : TPL_TAG "sample\r\n");
	rc = restart_pll(1);
	show(TPL_TAG "PLL rc=", rc);
	text("\r\n");
	if (rc || !retrain_setup()) {
		text(TPL_TAG "setup failed\r\n");
		return 0;
	}
	text(TPL_TAG "train\r\n");
	rc = training_handshake(1000000);
	show(TPL_TAG "result=", rc);
	show(" PGSR0=", reg_read(0x18500010));
	show(" STAT=", reg_read(0x18400004));
	text("\r\n");
	if (rc || !open_ports(1000000))
		return 0;
	return check_ram(full);
}

/*
 * The caller supplies the pinned 392-byte PDAT after enabling SID.
 * Only the cold path trains and tests the full physical address range.
 */
int tpl_ddr_init(const void *pdat, unsigned int size, int retained)
{
	struct ddr_param profile;
	u32 sid, expected, observed;
	uintptr_t cache;

	text(retained ? TPL_TAG "retained DDR3\r\n" : TPL_TAG "cold DDR3\r\n");
	__asm__ volatile ("csrr %0, 0x7c1" : "=r"(cache));
	show("MHCR=", cache);
	show(" CLK_DDR=", reg_read(0x18020210));
	show(" GEN=", reg_read(0x18020020));
	text("\r\n");
	/* P10 0x48f8: th.extu a5,a5,23,20. Read only the DDR field. */
	sid = (reg_read(0x19010224) >> 20) & 0xf;
	show(TPL_TAG "SID DDR=", sid);
	text("\r\n");
	if (sid != 0xc) {
		text(TPL_TAG "unsupported DDR variant\r\n");
		return -1;
	}
	if ((cache & 2) || size != 392 || pdat_select(pdat, size, &profile) ||
	    !p10_matches(&profile)) {
		text(TPL_TAG "profile/cache rejected\r\n");
		return -1;
	}
	text(TPL_TAG "PDAT OK 600 MHz 128 MiB\r\n");
	/* The verified NAND load is the first write on a retained boot. */
	if (retained)
		return 0;
	/* P10 DDR3 wrapper at 0x46ca, default for zero TPR6 low byte. */
	reg_write(0x18000028, 0x4b);
	if (train_ddr() != 128)
		return -1;
	/* Replicate P10 0x325e: type in bits 7:6, capacity in 32 MiB units. */
	expected = (profile.type << 6) | (profile.memsize >> 25);
	reg_write(0x190300fc, 0xac);
	reg_write(0x19030104, expected);
	reg_write(0x190300fc, 0);
	observed = reg_read(0x19030104);
	show(TPL_TAG "RTC info=", observed);
	text("\r\n");
	if ((observed & 0xff) != expected)
		text(TPL_TAG "RTC readback mismatch\r\n");
	text(TPL_TAG "handoff\r\n");
	return 0;
}
