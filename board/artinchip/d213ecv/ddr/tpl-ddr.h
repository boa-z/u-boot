/* SPDX-License-Identifier: MIT */
#ifndef D213_TPL_DDR_H
#define D213_TPL_DDR_H

#define TPL_TAG "TPL-05 "

/* A retained controller must never run the cold sweep. */
int tpl_ddr_init(const void *pdat, unsigned int size, int retained);
void text(const char *s);
void show(const char *name, unsigned int value);

#endif
