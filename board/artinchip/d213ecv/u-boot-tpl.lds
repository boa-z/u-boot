/* SPDX-License-Identifier: GPL-2.0+ */
#include <config.h>
OUTPUT_ARCH(riscv)
ENTRY(d213_tpl_start)
SECTIONS
{
	/* BootROM workspace, then 256-byte AIC and 32-byte PBP headers. */
	. = CONFIG_TPL_TEXT_BASE;
	.text : { KEEP(*(.text.d213_tpl)) *(.text*) }
	.rodata : { *(.rodata* .srodata*) }
	.data : { *(.data* .sdata* .got*) }
	ASSERT(d213_tpl_start == 0x103120, "unexpected D213 entry")
	ASSERT(. <= CONFIG_TPL_TEXT_BASE + CONFIG_TPL_MAX_SIZE, "TPL too large")
	/* Leave room for the appended PDAT and AIC digest. */
	.bss 0x10c000 (NOLOAD) : {
		__bss_start = .;
		*(.bss* .sbss* COMMON)
		. = ALIGN(8);
		__bss_end = .;
	}
	ASSERT(. <= 0x110000, "TPL BSS exceeds SRAM allocation")
	rom_context = 0x110000;
	trap_stack = 0x112000;
	/* 16 KiB stack below NAND scratch. Keep upper SRAM free for ROM. */
	tpl_stack = 0x116000;
}
