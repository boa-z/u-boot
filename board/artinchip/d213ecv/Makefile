# SPDX-License-Identifier: GPL-2.0+
ifdef CONFIG_TPL_BUILD
obj-y += tpl.o tpl-main.o tpl-platform.o tpl-nand.o ddr/
else
obj-$(CONFIG_MTD_SPI_NAND) += slot.o
ifdef CONFIG_XPL_BUILD
obj-y += spl.o
else
obj-$(CONFIG_MTD_SPI_NAND) += nandfit.o
endif
endif
