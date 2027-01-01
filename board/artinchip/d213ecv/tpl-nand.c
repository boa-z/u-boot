// SPDX-License-Identifier: MIT
/* D213ECV NAND TPL, based on artinchip-linux firmware/d213-ddr/nand.c. */
#include <asm/io.h>
#include <linux/types.h>
#include <u-boot/md5.h>

#include "tpl.h"

#define AIC_MAGIC	0x20434941U
#define AICP_MAGIC	0x50434941U
#define AIC_BASE	0x103000UL
#define AIC_HEADER	256U
#define SPL_BASE	0x42000000UL
#define SPL_LIMIT	(128U * 1024)
#define SCRATCH		((u32 *)0x116000UL)
#define SLICE		2048U
#define DATA_PAGES	100U
#define BLOCK_PAGES	64U
#define BLOCKS		1024U
#define ROM_BLOCKS	18U

typedef long (*verify_fn)(u32 *header, u32 magic);
typedef long (*read_fn)(u32 row, void *buffer, u32 size);
typedef int (*query_fn)(void);
typedef void (*set_fn)(int index);
typedef void (*prepare_fn)(void);

/* P10 +0x6088 is relocated to &dispatch, not a BROM-owned pointer.
 * +0xba6 selects descriptors at +0x5ab8 and +0x5ba8. These are the
 * absolute RV64 ROM addresses from their slots 0, 1, 7, 8, 21, 22, 23.
 */
struct nand_rom {
	const u32 *blocks;
	verify_fn verify;
	query_fn query;
	query_fn index;
	set_fn restore;
	prepare_fn prepare;
	read_fn read;
};

static const struct nand_rom roms[] = {
	{ (const u32 *)0x73b8, (verify_fn)0x9d2, (query_fn)0x64e,
	  (query_fn)0x634, (set_fn)0x1370, (prepare_fn)0x13ca, (read_fn)0x1b56 },
	{ (const u32 *)0x72b0, (verify_fn)0x9b8, (query_fn)0x680,
	  (query_fn)0x666, (set_fn)0x12ea, (prepare_fn)0x1344, (read_fn)0x1ae8 },
};

/* 20-byte AICP header, followed by up to 101 entries of 20 bytes.
 * Entry zero describes the table. Use only the first copy of each row.
 */
static u32 rows[DATA_PAGES + 1];

static int sum_ok(const u32 *p, u32 bytes)
{
	u32 sum = 0;

	for (; bytes; bytes -= sizeof(*p))
		sum += *p++;
	return sum == ~0U;
}

static u32 read_table(const struct nand_rom *rom, u32 block)
{
	u32 count, i;

	if (rom->read(block * BLOCK_PAGES, SCRATCH, SLICE)) {
		show("TPL AICP read failed block=", block);
		text("\r\n");
		return 0;
	}
	count = SCRATCH[1];
	if (!sum_ok(SCRATCH, SLICE) || SCRATCH[0] != AICP_MAGIC ||
	    (SCRATCH[2] & 0xffff) != SLICE || count < 2 || count > DATA_PAGES + 1)
		return 0;
	for (i = 1; i < count; i++)
		rows[i] = SCRATCH[(i + 1) * 5];
	show("TPL AICP block=", block);
	show(" entries=", count);
	text("\r\n");
	return count;
}

/* Check only the unsigned, unencrypted D213 development package format.
 * Work on a local header as required by the ROM verifier. The resident
 * outer image may already contain modified TPL globals.
 */
static int header_ok(const struct nand_rom *rom, u32 *h, const u32 *src)
{
	unsigned int i;

	for (i = 0; i < 21; i++)
		h[i] = readl(src + i);
	return h[0] == AIC_MAGIC && h[2] == 0x10001 && !h[8] && !h[9] &&
	       h[3] >= AIC_HEADER + MD5_SUM_LEN && !(h[3] & 3) &&
	       h[10] == h[3] - MD5_SUM_LEN && h[11] == MD5_SUM_LEN &&
	       !rom->verify(h, AIC_MAGIC);
}

static int digest_ok(const u8 *image, u32 size)
{
	u8 digest[MD5_SUM_LEN];
	unsigned int i;

	/* The v1 AIC digest excludes magic, checksum and the digest itself. */
	md5_wd(image + 8, size - 8 - MD5_SUM_LEN, digest, MD5_DEF_CHUNK_SZ);
	for (i = 0; i < MD5_SUM_LEN; i++)
		if (digest[i] != image[size - MD5_SUM_LEN + i])
			return 0;
	return 1;
}

static unsigned long load_spl(const struct nand_rom *rom, u32 count, u32 offset)
{
	u32 index = offset / SLICE + 1, skip = offset % SLICE;
	u32 h[21] __aligned(8);
	u8 *dst = (u8 *)SPL_BASE;
	u32 done = 0, size = 0, n, row;
	const u8 *src;
	void *buf;

	do {
		if (index >= count)
			return 0;
		row = rows[index++];
		buf = size - done >= SLICE ? dst + done : (void *)SCRATCH;
		if (row >= BLOCKS * BLOCK_PAGES || rom->read(row, buf, SLICE)) {
			show("TPL NAND failed row=", row);
			text("\r\n");
			return 0;
		}
		src = (const u8 *)buf + skip;
		if (!done) {
			if (!header_ok(rom, h, (const u32 *)src) ||
			    h[3] > (count - 1) * SLICE - offset ||
			    !h[5] || h[5] > SPL_LIMIT || h[5] > h[10] - AIC_HEADER ||
			    h[6] != SPL_BASE || h[7] != SPL_BASE + AIC_HEADER)
				return 0;
			size = h[3];
		}
		n = SLICE - skip;
		if (n > size - done)
			n = size - done;
		if (buf == SCRATCH) {
			u32 i;

			for (i = 0; i < n; i++)
				dst[done + i] = src[i];
		}
		done += n;
		skip = 0;
	} while (done < size);

	if (!sum_ok((u32 *)dst, size) || !digest_ok(dst, size)) {
		text("TPL AIC checksum or MD5 failed\r\n");
		return 0;
	}
	show("TPL AIC OK bytes=", size);
	text("\r\n");
	return h[7];
}

unsigned long tpl_nand_load(unsigned long boot)
{
	const struct nand_rom *rom;
	u32 h[21] __aligned(8);
	u32 offset, count, index, i, j, block;
	u32 seen[ROM_BLOCKS];
	unsigned long entry;
	bool scanning = false;
	void *reg;

	if ((boot & 15) != 5)
		return 0;
	rom = &roms[tpl_old_rom()];
	if (!header_ok(rom, h, (const u32 *)AIC_BASE))
		return 0;
	offset = h[20];
	if (offset < h[3] || offset - h[3] >= 512 || (offset & 511) ||
	    offset >= DATA_PAGES * SLICE)
		return 0;
	index = rom->index();
	if (index >= 4)
		return 0;
	show("TPL SPI index=", index);
	show(" ROM list=", (unsigned long)rom->blocks);
	text("\r\n");
	/* P10 +0x2d80 and +0x407e..0x4116, before and after the table scan. */
	reg = (void *)(0x10400024UL + (index << 16));
	writel(readl(reg) & ~0xf00U, reg);

	/*
	 * Follow the ROM list once. A repeated block is not an independent
	 * copy. Restore the controller before each payload read, including
	 * when returning from a scan with no usable table.
	 */
	for (i = 0; i < ROM_BLOCKS; i++) {
		block = rom->blocks[i];
		if (block >= BLOCKS)
			break;
		seen[i] = block;
		for (j = 0; j < i; j++)
			if (seen[j] == block)
				break;
		if (j < i)
			continue;
		if (!scanning && rom->query())
			rom->prepare();
		scanning = true;
		count = read_table(rom, block);
		if (!count)
			continue;
		if (rom->query())
			rom->restore(index);
		scanning = false;
		entry = load_spl(rom, count, offset);
		if (entry)
			return entry;
		text("TPL SPL rejected, trying next AICP\r\n");
	}
	if (scanning && rom->query())
		rom->restore(index);
	text("TPL AICP not found\r\n");
	return 0;
}
