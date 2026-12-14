/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __D213ECV_NANDFIT_H
#define __D213ECV_NANDFIT_H

#include <linux/sizes.h>
#include <linux/types.h>

#define D213ECV_SLOT_SIZE	(SZ_16M - SZ_4M)
#define FIT_BUFFER		((void *)0x42300000UL)

void d213_probe_done(void);
int d213_trial_read(void *buf, unsigned int size);
#ifdef CONFIG_SPL_BUILD
void __real_sha256_csum_wd(const u8 *input, uint len, u8 *out, uint chunk);
void __wrap_sha256_csum_wd(const u8 *input, uint len, u8 *out, uint chunk);
void *__real_memmove(void *dst, const void *src, size_t len);
void *__wrap_memmove(void *dst, const void *src, size_t len);
#endif

int d213ecv_load_slot(void);

#endif
