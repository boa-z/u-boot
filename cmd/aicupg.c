// SPDX-License-Identifier: GPL-2.0+
/* D213 autonomous AIC.FW USB upgrade command. */
#include <dm.h>
#include <common.h>
#include <command.h>
#include <console.h>
#include <env.h>
#include <g_dnl.h>
#include <usb.h>
#include <linux/delay.h>
#include <artinchip/aicupg.h>

/* The upstreamed gadget path has no vendor GUI success counter. */
void aic_upg_succ_cnt(void)
{
}

#define AICUPG_WAIT_US 2000000

#if CONFIG_IS_ENABLED(DM_USB_GADGET)
static int do_usb_protocol_upg(int intf)
{
	struct upg_init init = { .mode_bits = INIT_MODE(UPG_MODE_FULL_DISK_UPGRADE) };
	int ret;

	aicupg_initialize(&init);
	struct udevice *udc;
	ret = udc_device_get_by_index(intf, &udc);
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
		schedule();
		dm_usb_gadget_handle_interrupts(udc);
	}
	g_dnl_unregister();
	ret = CMD_RET_SUCCESS;
out:
	g_dnl_clear_detach();
	udc_device_put(udc);
	return ret;
}
#else
static int do_usb_protocol_upg(int intf)
{
	printf("AICUPG: no USB gadget controller is enabled\n");
	return CMD_RET_FAILURE;
}
#endif

static int do_aicupg(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	if (argc != 3 || strcmp(argv[1], "usb"))
		return CMD_RET_USAGE;
	return do_usb_protocol_upg(simple_strtoul(argv[2], NULL, 10));
}

U_BOOT_CMD(aicupg, 3, 0, do_aicupg,
	   "ArtInChip autonomous firmware upgrade",
	   "usb <controller> - enter the AIC.FW USB upgrade service");
