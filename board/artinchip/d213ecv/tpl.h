/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef D213_TPL_H
#define D213_TPL_H

#include "ddr/tpl-ddr.h"
#include "ddr/retained.h"

void d213_rom_download(void);
int tpl_old_rom(void);
enum d213_ddr_state tpl_platform_init(void);
void tpl_platform_exit(void);
unsigned long tpl_nand_load(unsigned long boot);
void tpl_main(unsigned long boot, const void *pdat);
void tpl_exception(unsigned long cause, unsigned long pc, unsigned long value);

#endif
