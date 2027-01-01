/* SPDX-License-Identifier: MIT */
#ifndef D213_MEMCHECK_H
#define D213_MEMCHECK_H

#include <linux/compiler.h>
#include <linux/stddef.h>
#include <linux/types.h>

/* Distinct values for every 64-bit word, including across bank boundaries. */
static inline u64 pattern(size_t index, u64 invert)
{
	return (index * 0x9e3779b97f4a7c15ULL) ^ invert;
}

/*
 * Cold boot checks the first and last word of each 4 KiB page by default.
 * Use global word indices so that aliases across pages remain detectable.
 */
static inline size_t cold_sweep(u64 *base, size_t words,
				u64 invert, int full, int readback,
				void (*progress)(void))
{
	const size_t chunk = (8U << 20) / sizeof(*base);
	const size_t page = 4096 / sizeof(*base);

	if (words % chunk)
		return 0;
	for (size_t start = 0; start < words; start += chunk) {
		for (size_t i = start; i < start + chunk; i += full ? 1 : page) {
			size_t last = i + page - 1;

			if (readback) {
				if (READ_ONCE(base[i]) != pattern(i, invert))
					return i;
				if (!full && READ_ONCE(base[last]) != pattern(last, invert))
					return last;
			} else {
				WRITE_ONCE(base[i], pattern(i, invert));
				if (!full)
					WRITE_ONCE(base[last], pattern(last, invert));
			}
		}
		if (full)
			progress();
	}
	return words;
}
#endif
