/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __D213ECV_NANDFIT_H
#define __D213ECV_NANDFIT_H

#include <linux/sizes.h>
#include <linux/types.h>

#define D213ECV_SLOT_SIZE (SZ_16M - SZ_4M)
#define FIT_BUFFER ((void *)0x42300000UL)

int d213ecv_load_slot(bool fast);

#endif
