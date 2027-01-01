// SPDX-License-Identifier: MIT
/* D213 DDR3 600 MHz handshake. See artinchip-linux docs/d213-ddrc-trace.md. */
#include "handshake.h"

#define STAT		0x18400004U
#define RFSHCTL3	0x18400060U
#define DFIMISC		0x184001b0U
#define SWCTL		0x18400320U
#define SWSTAT		0x18400324U
#define PIR		0x18500004U
#define PGSR0		0x18500010U
#define PHY_ERRORS	0x0ff00000U

static int ready(uintptr_t addr, unsigned int polls)
{
	while (polls--)
		if (reg_read(addr) & 1)
			return 1;
	return 0;
}

static int trigger(u32 request, unsigned int polls)
{
	reg_write(PIR, request);
	reg_read(PIR);
	reg_write(PIR, request | 1);
	reg_read(PIR);
	return ready(PGSR0, polls);
}

static int commit_dfi(unsigned int enable, unsigned int polls)
{
	reg_write(SWCTL, 0);
	reg_write(DFIMISC, (reg_read(DFIMISC) & ~1U) | enable);
	reg_write(SWCTL, 1);
	return ready(SWSTAT, polls);
}

enum training_result training_handshake(unsigned int polls)
{
	enum training_result result = TRAIN_COMPLETE;
	u32 refresh;

	if (!ready(PGSR0, polls))
		return AUTO_TIMEOUT;
	if (!trigger(0x7f2, polls))
		return FIRST_TIMEOUT;
	if (!commit_dfi(1, polls))
		return DFI_ENABLE_TIMEOUT;
	if (!ready(STAT, polls))
		return NORMAL_TIMEOUT;

	refresh = reg_read(RFSHCTL3);
	reg_write(RFSHCTL3, refresh | 1);
	if (!commit_dfi(0, polls))
		result = DFI_DISABLE_TIMEOUT;
	else if (!trigger(0xf000, polls))
		result = SECOND_TIMEOUT;
	else if (reg_read(PGSR0) & PHY_ERRORS)
		result = PHY_ERROR;
	/* Restore refresh even when training fails. */
	reg_write(RFSHCTL3, refresh);
	return result;
}

/* P10 DDR3 only. Keep the trained BDLRs and use no software offsets. */
int open_ports(unsigned int polls)
{
	const uintptr_t pgcr0 = 0x18500008, pgcr1 = 0x1850000c;
	u32 status = reg_read(PGSR0);

	if ((status & (PHY_ERRORS | 1)) != 1 || (reg_read(STAT) & 7) != 1 ||
	    reg_read(RFSHCTL3) & 1)
		return 0;
	/* ODT=0 and TPR12=0. See vendor linux-ddr-sequence 0x105166. */
	for (unsigned int i = 0; i < 2; i++) {
		uintptr_t dx = 0x185001c0 + i * 0x40;

		reg_write(dx, reg_read(dx) & ~0x606U);
	}
	reg_write(pgcr1, reg_read(pgcr1) | 0x04000000);
	reg_write(pgcr0, reg_read(pgcr0) & ~0x3fU);
	reg_write(pgcr0, reg_read(pgcr0) & ~0x02000000U);
	if (!commit_dfi(0, polls) || (reg_read(DFIMISC) & 1) ||
	    (reg_read(PGSR0) & (PHY_ERRORS | 1)) != 1 ||
	    (reg_read(STAT) & 7) != 1 || (reg_read(RFSHCTL3) & 1))
		return 0;
	for (unsigned int i = 0; i < 5; i++) {
		uintptr_t port = 0x18400490 + i * 0xb0;

		reg_write(port, 1);
		if (!(reg_read(port) & 1))
			return 0;
	}
	return 1;
}
