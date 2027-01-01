// SPDX-License-Identifier: GPL-2.0+
/* D213ECV SRAM-only NAND boot. No driver model or global data yet. */
#include <asm/io.h>
#include "tpl.h"

#define AIC		((void *)0x103000UL)
#define GTC_LOW		((void *)0x19050008UL)
#define IMAGE_LIMIT	0x9000U

void tpl_exception(unsigned long cause, unsigned long pc, unsigned long value)
{
	show(TPL_TAG "trap mcause=", cause);
	show(" mepc=", pc);
	show(" mtval=", value);
	text("\r\n");
}

void tpl_main(unsigned long boot, const void *pdat)
{
	u32 offset = readl(AIC + 64), size = readl(AIC + 68);
	u32 length = readl(AIC + 12);
	u32 start, trained, loaded;
	enum d213_ddr_state state;
	unsigned long entry;

	if (length > IMAGE_LIMIT || offset < 0x120 || offset > length ||
	    !size || size > length - offset || pdat != AIC + offset)
		return;
	if ((boot & 15) != 5)
		return;
	state = tpl_platform_init();
	if (state == DDR_UNSAFE)
		return;
	start = readl(GTC_LOW);
	if (tpl_ddr_init(pdat, size, state == DDR_RETAINED)) {
		text(TPL_TAG "DDR failed\r\n");
		goto out;
	}
	trained = readl(GTC_LOW);
	entry = tpl_nand_load(boot);
	loaded = readl(GTC_LOW);
	if (!entry) {
		text(TPL_TAG "NAND rejected\r\n");
		goto out;
	}
	/* Subtract before converting 4 MHz ticks to allow counter wrap. */
	show(TPL_TAG "ddr_us=0x", (trained - start) / 4);
	show(" load_us=0x", (loaded - trained) / 4);
	text("\r\n");
	show(TPL_TAG "jump SPL ", entry);
	text("\r\n");
	tpl_platform_exit();
	asm volatile("fence iorw, iorw\n\tfence.i" ::: "memory");
	((void (*)(unsigned long, const void *))entry)(boot, pdat);
	return;
out:
	tpl_platform_exit();
}
