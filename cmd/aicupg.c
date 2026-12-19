// SPDX-License-Identifier: GPL-2.0+
/* D213 autonomous AIC.FW USB upgrade command. */
#include <common.h>
#include <command.h>
#include <console.h>
#include <env.h>
#include <g_dnl.h>
#include <usb.h>
#include <linux/delay.h>
#include <artinchip/aicupg.h>

#define AICUPG_WAIT_US 2000000

static int do_usb_protocol_upg(int intf)
{
	struct upg_init init = { .mode_bits = INIT_MODE(UPG_MODE_FULL_DISK_UPGRADE) };
	ulong start = timer_get_us();
	int ret;

	aicupg_initialize(&init);
	ret = usb_gadget_initialize(intf);
	if (ret) {
		printf("AICUPG: USB init failed: %d\n", ret);
		return CMD_RET_FAILURE;
	}
	g_dnl_clear_detach();
	ret = g_dnl_register("usb_dnl_aicupg");
	if (ret)
		goto out;
	printf("AICUPG: autonomous USB upgrade ready\n");
	while (!g_dnl_detach() && !ctrlc()) {
		usb_gadget_handle_interrupts(intf);
		if (timer_get_us() - start > AICUPG_WAIT_US)
			start = timer_get_us();
	}
	g_dnl_unregister();
	ret = CMD_RET_SUCCESS;
out:
	g_dnl_clear_detach();
	usb_gadget_release(intf);
	return ret;
}

static int do_aicupg(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc != 3 || strcmp(argv[1], "usb"))
		return CMD_RET_USAGE;
	return do_usb_protocol_upg(simple_strtoul(argv[2], NULL, 10));
}

U_BOOT_CMD(aicupg, 3, 0, do_aicupg,
	   "ArtInChip autonomous firmware upgrade",
	   "usb <controller> - enter the AIC.FW USB upgrade service");
