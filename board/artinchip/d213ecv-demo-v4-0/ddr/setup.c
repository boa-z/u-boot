// SPDX-License-Identifier: MIT
/* D213ECV P10 controller and PHY setup. Fixed 128 MiB DDR3 profile, no trained values. */
#include <linux/build_bug.h>
#include "handshake.h"
#include "pdat.h"

#define CLK_DDR		0x18020210U
#define CTL(off)	(0x18400000U + (off))
#define PHY(off)	(0x18500000U + (off))
#define SWCTL		CTL(0x320)
#define SWSTAT		CTL(0x324)
#define PORT(n)		CTL(0x404 + (n) * 0xb0)
#define DX(n)		PHY(0x1c0 + (n) * 0x40)

static void update(uintptr_t addr, u32 clear, u32 set)
{
	reg_write(addr, (reg_read(addr) & ~clear) | set);
}

static int wait_set(uintptr_t addr, u32 mask)
{
	for (unsigned int i = 0; i < 1024; i++)
		if (reg_read(addr) & mask)
			return 1;
	return 0;
}

static int commit(void)
{
	reg_write(SWCTL, 1);
	return wait_set(SWSTAT, 1);
}

static int ports(void)
{
	reg_write(SWCTL, 0);
	update(CTL(0x1a0), 0, 0xc0000000);
	update(CTL(0x180), 0, 0xc0000000);
	update(CTL(0x400), 0, 1);
	for (unsigned int i = 0; i <= 2; i += 2) {
		update(PORT(i) + 4, 0, 0x1000);
		update(PORT(i) + 4, 0x3ff, 0);
		update(PORT(i) + 4, 0, 4);
	}
	reg_write(SWCTL, 0);
	for (unsigned int i = 0; i < 5; i++) {
		uintptr_t base = PORT(i);

		update(base, 0, i == 3 ? 0x2000 : 0);
		update(base + 4, 0, 0);
		reg_write(base + 0x90, i == 3 ? 0x100e08 : 0x100e0c);
		reg_write(base + 0x94, 0xf000f);
		reg_write(base + 0x98, i == 2 ? 0x1110e0c : 0x1100e0c);
		reg_write(base + 0x9c, 0xf000f);
	}
	return commit() && commit();
}

static int controller(void)
{
	/* Keep every AXI port closed until training completes. */
	for (unsigned int i = 0; i < 5; i++)
		reg_write(PORT(i) + 0x8c, 0);
	reg_write(CLK_DDR, 0x5fd01);
	reg_write(CTL(0x208), 0);
	reg_write(CTL(0x20c), 0);
	reg_write(CTL(0x210), 0x1f1f);
	reg_write(CTL(0x204), 0x80808);
	reg_write(CTL(0x214), 0x7070707);
	reg_write(CTL(0x218), 0xf0f0f07);
	reg_write(CTL(0), 0x40401);
	reg_write(CTL(0x244), 1);
	reg_write(SWCTL, 0);
	reg_write(CTL(0x240), 0x6000400);
	if (!commit())
		return 0;

	/* DRAMTMG0..5 and 8, verified at 600 MHz only. */
	reg_write(SWCTL, 0);
	reg_write(CTL(0x100), 0x0b0f0a0c);
	reg_write(CTL(0x104), 0x00080310);
	reg_write(CTL(0x108), 0x00000509);
	reg_write(CTL(0x10c), 0x0000400c);
	reg_write(CTL(0x110), 0x05020305);
	reg_write(CTL(0x114), 0x05050403);
	reg_write(CTL(0x120), 0x00000803);
	if (!commit())
		return 0;
	reg_write(SWCTL, 0);
	update(CTL(0xd0), 0, 0x40000000);
	reg_write(CTL(0x1b0), 0);
	if (!commit())
		return 0;
	reg_write(SWCTL, 0);
	reg_write(CTL(0x190), 0x02040102);
	reg_write(CTL(0x194), 0x40101);
	reg_write(CTL(0x64), 0x24004e);
	if (!commit() || !ports())
		return 0;
	reg_write(CTL(0x250), 0x1f05);
	reg_write(CTL(0x254), 0);
	reg_write(CLK_DDR, 0x5ff01);
	reg_write(CLK_DDR, 0x5ff01);
	reg_write(CLK_DDR, 0xfff01);
	reg_write(CTL(0x64), 0x24004e);
	update(CTL(0x60), 0, 2);
	update(CTL(0x60), 2, 0);
	return 1;
}

static void phy(const struct ddr_param *p)
{
	/* Only the observed 15 ns, 300 MHz controller case (WR index 2). */
	/* ceil(15 * 300 / 1000) = 5. Vendor branch 2 selects 0xa00. */
	u32 mr0 = (p->mr[0] & ~0xe00U) | 0xa00U;

	reg_write(PHY(0x44), 0x1000040b);
	reg_write(PHY(0x5c), p->mr[2]);
	reg_write(PHY(0x60), p->mr[3]);
	reg_write(PHY(0x58), p->mr[1]);
	reg_write(PHY(0x54), mr0);
	reg_write(PHY(0x48), 0x8198aa66);
	reg_write(PHY(0x4c), 0x2284e3d8);
	reg_write(PHY(0x50), 0xd0034200);
	reg_write(PHY(0x28), 0x0a3493e1);
	reg_write(PHY(0x2c), 0x0965d4c1);
	update(PHY(0x38), 0, 1);
	update(PHY(0x8c), 0, 0x80000000);
	update(PHY(0x3c), 0, 0xc00000);
	update(PHY(0x0c), 0x180, 0);
	update(PHY(8), 0, 0x2000000);
	update(PHY(0x8c), 0x3ffff, 0x924);
	update(PHY(0x0c), 0x4000000, 0);
	update(PHY(0x3c), 0, 4);
	update(PHY(0x0c), 0, 0x200);
	update(PHY(0x3c), 0x1e0, 0x180);
	update(PHY(0x3c), 0x1e00, 0x800);
	update(PHY(0x40), 0x40001, 0);
	for (unsigned int i = 0; i < 2; i++)
		update(DX(i), 0x3800, 0x2000);
	for (unsigned int i = 0; i < 2; i++)
		update(DX(i), 0, 6);
	update(PHY(0x68), 0xf000000, 0x1000000);
	reg_write(PHY(0x64), 0x10000);
	update(PHY(0x68), 0, 0x10000000);
	update(PHY(0x184), 0xff, p->zq & 0xff);
	update(PHY(0x68), 0xf, 0);
	update(PHY(0x68), 0, 0xf);
	update(PHY(0x18), 0x40000, 0);
}

static const struct ddr_param p10 = {
	.type = 3, .memsize = 128U << 20, .freq = 600000000,
	.zq = 0x80005d5d, .para1 = 0x30da, .para2 = 0x02000000,
	.mr = { 0x1c70, 0x40, 0x18, 0, 0, 0x400, 0x848 },
	.tpr = { 0x0048a192, 0x01b1a94b, 0x00061043, 0x78787896,
		 [8] = 0x06060000, [9] = 0x06060000, [13] = 0x1fc01 },
};

int p10_matches(const struct ddr_param *p)
{
	const unsigned char *expected = (const unsigned char *)&p10;
	const unsigned char *actual = (const unsigned char *)p;

	static_assert(sizeof(p10) == 33 * 4, "unexpected PDAT padding");
	for (unsigned int i = 0; i < sizeof(p10); i++)
		if (actual[i] != expected[i])
			return 0;
	return 1;
}

int retrain_setup(void)
{
	const struct ddr_param *p = &p10;

	if (!controller())
		return 0;
	phy(p);
	return 1;
}
