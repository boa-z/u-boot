// SPDX-License-Identifier: GPL-2.0+
/* D213ECV-DEMO-V4-0 cold SPI NAND boot, before DRAM or driver model. */
#include "tpl.h"

#define CMU		0x18020000UL
#define CLK_CE		(CMU + 0x418)
#define CLK_UART0	(CMU + 0x840)
#define CLK_GPIO	(CMU + 0x904)
#define CLK_RTC		(CMU + 0x908)
#define CLK_GTC		(CMU + 0x90c)
#define CLK_ENABLE	0x3100
#define GPIO_A		0x18700000UL
#define PA0		(GPIO_A + 0x80)
#define PA1		(GPIO_A + 0x84)
#define UART0		0x18710000UL
#define RTC_KEY		0x190300fcUL
#define RTC_INFO	0x19030100UL
#define GTC		0x19050000UL
#define WAIT_LIMIT	1000000

static unsigned int rd(unsigned long addr)
{
	unsigned int val;

	asm volatile("lw %0, 0(%1)" : "=r" (val) : "r" (addr) : "memory");

	asm volatile("fence iorw, iorw" ::: "memory");
	return val;
}

static void wr(unsigned long addr, unsigned int val)
{
	asm volatile("sw %0, 0(%1)" : : "r" (val), "r" (addr) : "memory");
	asm volatile("fence iorw, iorw" ::: "memory");
}

static void update(unsigned long addr, unsigned int clear, unsigned int set)
{
	wr(addr, (rd(addr) & ~clear) | set);
}

static void clk_start(unsigned long addr, unsigned int div)
{
	wr(addr, (rd(addr) | div) & 31);
	update(addr, 0, CLK_ENABLE);
}

static int delay_us(unsigned int us)
{
	unsigned int start = rd(GTC + 8);
	int i;

	for (i = 0; i < WAIT_LIMIT; i++)
		if (rd(GTC + 8) - start >= 4 * us)
			return 0;
	return -1;
}

static int timer_init(void)
{
	int i;

	if (!(rd(CLK_GTC) & CLK_ENABLE)) {
		clk_start(CLK_GTC, 0);
		update(GTC, 1, 0);
		for (i = 0; i < WAIT_LIMIT; i++)
			if (!(rd(GTC) & 1))
				break;
		if (i == WAIT_LIMIT)
			return -1;
		/* P10 cold boot uses the 24 MHz oscillator, GTC at 4 MHz. */
		update(GTC + 0xc0, 0x1f00, 6 << 8);
		wr(GTC + 8, 0);
		wr(GTC + 12, 0);
		update(GTC, 0, 1);
	}
	return delay_us(1);
}

static int uart_drain(void)
{
	int i;

	for (i = 0; i < WAIT_LIMIT; i++)
		if (rd(UART0 + 0x14) & 0x40)
			return 0;
	return -1;
}

static int uart_init(void)
{
	wr(PA0, 0x325);
	wr(PA1, 0x325);
	if (rd(CLK_UART0) & CLK_ENABLE)
		return uart_drain();
	clk_start(CLK_UART0, 24);
	if (uart_drain())
		return -1;
	wr(UART0 + 0xa4, 1);
	update(UART0 + 12, 0, 0x80);
	wr(UART0 + 4, 0);
	wr(UART0, 26);
	update(UART0 + 12, 0x80, 0);
	wr(UART0 + 0xa4, 0);
	wr(UART0 + 12, 3);
	wr(UART0 + 8, 7);
	return 0;
}

static int upgrade_requested(void)
{
	unsigned int info = rd(RTC_INFO), samples = 0;
	unsigned int mux;
	int i, ret;

	if ((info & 0xf0) == 0x40) {
		wr(RTC_KEY, 0xac);
		wr(RTC_INFO, info & ~0xf0);
		wr(RTC_KEY, 0);
		return 1;
	}
	/* The active-low upgrade key shares PA0 with UART0. */
	mux = rd(PA0);
	wr(PA0, 0x10321);
	ret = delay_us(500);
	if (!ret)
		for (i = 0; i < 4; i++)
			samples |= rd(GPIO_A);
	wr(PA0, mux);
	return ret ? ret : !(samples & 1);
}

static void pll_start(unsigned long addr, unsigned int gen)
{
	unsigned int count;

	update(addr, ~0x7ffb00ceU, gen);
	for (count = 2; count; count--)
		asm volatile("nop; nop; nop; nop; nop; nop");
	update(addr, 0, 0x10000);
	for (count = 200; count; count--)
		asm volatile("nop; nop; nop; nop; nop; nop");
	update(addr, 0, 0x100000);
}

static int clocks_init(void)
{
	/* P10 service setup, before the 600 MHz DDR-specific PLL sequence. */
	update(CMU + 0x44, 0x7f, 16);
	pll_start(CMU + 4, 0x80043100);
	update(CMU + 0x40, 0x7f, 16);
	pll_start(CMU, 0x800c3110);
	pll_start(CMU + 0x20, 0x80042900);
	if (delay_us(100))
		return -1;
	update(CMU + 0x110, 0x11f, 0x104);
	update(CMU + 0x100, 0x11f, 0x104);
	update(CMU + 0x120, 0x11f, 0x10b);
	update(CMU + 0x200, 0x1f031f, 0x10100);
	update(CMU + 0xa0, 0xe, 7);
	return 0;
}

int tpl_old_rom(void)
{
	static const char date[] = "2022-05-23";
	unsigned int byte;
	int i;

	for (i = 0; i < 10; i++) {
		asm volatile("lbu %0, 0(%1)" : "=r" (byte) : "r" (0x60UL + i));
		if (byte != date[i])
			return 0;
	}
	return 1;
}

static int trim(unsigned long reg, unsigned int mask, unsigned int val)
{
	update(reg, mask, val & mask);
	return delay_us(100);
}

static int syscfg_init(int old)
{
	unsigned int (*rom_read)(unsigned int index);
	unsigned int (*rom_query)(void);
	unsigned int a, b, div = 0;

	rom_read = (void *)(old ? 0x4b2UL : 0x42cUL);
	rom_query = (void *)(old ? 0x630UL : 0x5eaUL);
	if (!rom_query())
		div = 5;
	clk_start(CLK_CE, div);
	wr(0x10020000, 0);
	wr(0x10020004, 15);
	wr(0x10020014, ~0U);
	update(CMU + 0x800, 0, CLK_ENABLE);
	/* Only the SYSCFG shadow registers receive the factory trim values. */
	a = rom_read(9);
	if (!a)
		return 0;
	b = rom_read(10);
	return trim(0x18000020, 0xff00, b << 8) ||
	       trim(0x18000024, 0xff00, b) ||
	       trim(0x18000044, 0xff, b >> 24) ||
	       trim(0x18000048, 0xff, a >> 8) ||
	       trim(0x1800004c, 0xff, a);
}

void tpl_platform_exit(void)
{
	uart_drain();
	wr(PA0, 0);
	wr(PA1, 0);
	update(CLK_UART0, CLK_ENABLE, 0);
	update(CLK_GPIO, CLK_ENABLE, 0);
	update(CLK_CE, CLK_ENABLE, 0);
}

enum d213_ddr_state tpl_platform_init(void)
{
	/* P10 defaults to the 2023-02-27 ROM table except on this revision. */
	enum d213_ddr_state state;
	int old = tpl_old_rom();
	int ret;

	/* This board has a fixed UART and key irrespective of DDR PDAT. */
	update(CLK_GPIO, 0, 0x1100);
	if (timer_init()) {
		update(CLK_GPIO, CLK_ENABLE, 0);
		return DDR_UNSAFE;
	}
	update(CLK_RTC, 0, CLK_ENABLE);
	if (uart_init())
		goto out;
	if (!old) {
		ret = upgrade_requested();
		if (ret) {
			if (ret > 0) {
				text(TPL_TAG "ROM download\r\n");
				uart_drain();
				d213_rom_download();
			}
			goto out;
		}
	}
	text(TPL_TAG "SRAM\r\n");
	uart_drain();
	/* WRI flags can accumulate. Let the OS clear them. */
	show(TPL_TAG "WRI=", rd(0x1900f000));
	show(" RTC=", rd(RTC_INFO));
	show(" CLK_DDR=", rd(CMU + 0x210));
	show(" DX0=", rd(0x185001e4));
	text("\r\n");
	state = d213_ddr_state(rd);
	if (state == DDR_RETAINED)
		return state;
	if (state == DDR_UNSAFE) {
		text(TPL_TAG "DDR state rejected, power cycle\r\n");
		goto out;
	}
	if (!clocks_init() && !syscfg_init(old))
		return DDR_COLD;
out:
	tpl_platform_exit();
	return DDR_UNSAFE;
}
