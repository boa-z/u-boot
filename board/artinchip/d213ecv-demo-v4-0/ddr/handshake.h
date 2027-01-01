/* SPDX-License-Identifier: MIT */
#ifndef D213_HANDSHAKE_H
#define D213_HANDSHAKE_H

#include <linux/types.h>

enum training_result {
	TRAIN_COMPLETE,
	AUTO_TIMEOUT,
	FIRST_TIMEOUT,
	DFI_ENABLE_TIMEOUT,
	NORMAL_TIMEOUT,
	DFI_DISABLE_TIMEOUT,
	SECOND_TIMEOUT,
	PHY_ERROR,
};

/* SRAM and model diagnostics. The caller supplies ordered register access. */
u32 reg_read(uintptr_t addr);
void reg_write(uintptr_t addr, u32 word);
enum training_result training_handshake(unsigned int polls);
void pll_sample(unsigned int stage, u32 ticks, u32 gen,
		unsigned int high, unsigned int samples);
int retrain_setup(void);
int restart_pll(int spread);
int open_ports(unsigned int polls);

#endif
