// SPDX-License-Identifier: GPL-2.0+
#include <command.h>
#include <image.h>
#include "nandfit.h"

#define BOOT_BUFFER	((void *)0x43000000UL)

static int do_nandfit(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	const void *data;
	int node, size;

	if (d213ecv_load_slot())
		return CMD_RET_FAILURE;
	node = fit_image_get_node(FIT_BUFFER, "linux-fit");
	if (node < 0)
		return CMD_RET_FAILURE;
	data = fdt_getprop(FIT_BUFFER, node, "data", &size);
	if (!data || size < (int)sizeof(struct fdt_header) || size > D213ECV_SLOT_SIZE) {
		puts("Missing or invalid linux-fit payload\n");
		return CMD_RET_FAILURE;
	}
	/* Inline FIT properties may only be four-byte aligned. */
	memcpy(BOOT_BUFFER, data, size);
	if (fit_check_format(BOOT_BUFFER, size) || fdt_totalsize(BOOT_BUFFER) != size) {
		puts("Invalid inner FIT\n");
		return CMD_RET_FAILURE;
	}
	if (memcmp(BOOT_BUFFER, (void *)CONFIG_SYS_LOAD_ADDR, size)) {
		puts("NAND FIT differs from SPL preload\n");
		return CMD_RET_FAILURE;
	}
	printf("NAND FIT matches SPL preload (%d bytes)\n", size);
	return run_command("bootm 43000000#conf-2", 0) ? CMD_RET_FAILURE : 0;
}

U_BOOT_CMD(nandfit, 1, 0, do_nandfit, "Read and boot the D213ECV Falcon Linux FIT",
	   "- compare the NAND copy with the SPL preload before booting");
