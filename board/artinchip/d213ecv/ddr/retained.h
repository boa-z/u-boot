/* SPDX-License-Identifier: MIT */
#ifndef D213_RETAINED_H
#define D213_RETAINED_H

enum d213_ddr_state {
	DDR_UNSAFE = -1,
	DDR_COLD,
	DDR_RETAINED,
};

/*
 * P10 uses DX0LCDLR1 as the trained marker. A stale delay alone is not
 * permission to write DRAM. Match the D213ECV DDR-1 board snapshots and
 * the state left by open_ports(). Do not touch a partially live PLL.
 */
static inline enum d213_ddr_state d213_ddr_state(unsigned int (*read_reg)(unsigned long))
{
	unsigned int clk = read_reg(0x18020210);
	unsigned int dx = read_reg(0x185001e4);
	unsigned int i;

	if (!clk && !dx)
		return DDR_COLD;
	if (clk != 0x000fff01 || !dx || dx == ~0U)
		return DDR_UNSAFE;
	/* Bit 17 of PLL_GEN is not a reliable lock indicator on this board. */
	if ((read_reg(0x18020020) & ~(1U << 17)) != 0x80151800 ||
	    read_reg(0x18020080) != 0xc5a78000 ||
	    read_reg(0x18400000) != 0x00040401 ||
	    (read_reg(0x18500010) & 0x0ff00f7f) != 0xf7f ||
	    (read_reg(0x18400004) & 7) != 1 ||
	    (read_reg(0x18400060) & 1) || (read_reg(0x184001b0) & 1) ||
	    !(read_reg(0x18400324) & 1))
		return DDR_UNSAFE;
	for (i = 0; i < 5; i++)
		if (!(read_reg(0x18400490 + i * 0xb0) & 1))
			return DDR_UNSAFE;
	return DDR_RETAINED;
}

#endif
