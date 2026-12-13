// SPDX-License-Identifier: MIT
/* D213ECV PDAT layout from Luban tools/scripts/mk_private_resource.py. */
#include "pdat.h"

#define PDAT_DRAM	0x41490001U
#define PDAT_UART	0x41490002U
#define PDAT_JTAG	0x41490003U
#define PDAT_UPGMODE	0x41490004U
#define PDAT_PARTITION	0x41490005U
#define PDAT_END	0x4149ffffU
#define PROFILE_SIZE	(33U * 4)

static u32 read_le32(const u8 *p)
{
	return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 |
	       (u32)p[3] << 24;
}

static const u8 *select_profile(const u8 *p, u32 size)
{
	const u8 *match = NULL;
	u32 count;

	if (size < 4)
		return NULL;
	count = read_le32(p);
	p += 4;
	size -= 4;
	while (size >= PROFILE_SIZE && count) {
		if (read_le32(p) == 3 && read_le32(p + 4) == (128U << 20) &&
		    read_le32(p + 8) == 600000000U) {
			if (match)
				return NULL;
			match = p;
		}
		p += PROFILE_SIZE;
		size -= PROFILE_SIZE;
		count--;
	}
	return size || count ? NULL : match;
}

static void decode_profile(const u8 *p, struct ddr_param *out)
{
	unsigned int i;

	out->type = read_le32(p);
	out->memsize = read_le32(p + 4);
	out->freq = read_le32(p + 8);
	out->zq = read_le32(p + 12);
	out->odt = read_le32(p + 16);
	out->para1 = read_le32(p + 20);
	out->para2 = read_le32(p + 24);
	for (i = 0; i < 7; i++)
		out->mr[i] = read_le32(p + 28 + 4 * i);
	for (i = 0; i < 19; i++)
		out->tpr[i] = read_le32(p + 56 + 4 * i);
}

int pdat_select(const void *data, size_t len, struct ddr_param *out)
{
	const u8 *p = data, *profile = NULL;
	unsigned int seen = 0;

	if (!data || !out)
		return -1;
	while (len >= 8) {
		u32 tag = read_le32(p);
		u32 size = read_le32(p + 4);
		unsigned int bit;

		p += 8;
		len -= 8;
		if (tag == PDAT_END) {
			if (size || len || !profile)
				return -1;
			decode_profile(profile, out);
			return 0;
		}
		if (!size || size > len || size % 4)
			return -1;
		/* Only accept the optional sections used by the two D213 SDKs. */
		if (tag < PDAT_DRAM || tag > PDAT_PARTITION)
			return -1;
		bit = 1U << (tag - PDAT_DRAM);
		if (seen & bit)
			return -1;
		seen |= bit;
		if (tag == PDAT_DRAM) {
			profile = select_profile(p, size);
			if (!profile)
				return -1;
		} else if ((tag == PDAT_UART && size % 20) ||
			   (tag == PDAT_JTAG && (size - 4) % 36) ||
			   (tag == PDAT_UPGMODE && size != 24)) {
			return -1;
		}
		p += size;
		len -= size;
	}
	return -1;
}
