/* SPDX-License-Identifier: MIT */
#ifndef D213_PDAT_H
#define D213_PDAT_H

#include <linux/stddef.h>
#include <linux/types.h>

struct ddr_param {
	u32 type;
	u32 memsize;
	u32 freq;
	u32 zq;
	u32 odt;
	u32 para1;
	u32 para2;
	u32 mr[7];
	u32 tpr[19];
};

int p10_matches(const struct ddr_param *p);

/*
 * Select the unique 128 MiB DDR3 600 MHz profile from a D213 PDAT blob.
 * Caller supplies a readable SRAM range and a separate output buffer.
 * Returns 0 on success or -1 with output unchanged. Timing words are raw.
 */
int pdat_select(const void *data, size_t len, struct ddr_param *out);

#endif
