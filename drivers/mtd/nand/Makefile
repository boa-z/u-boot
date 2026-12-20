# SPDX-License-Identifier: GPL-2.0+

ifeq ($(CONFIG_TPL_BUILD),)

ifeq ($(CONFIG_XPL_BUILD)$(CONFIG_TPL_BUILD),)
nandcore-objs := core.o bbt.o
obj-$(CONFIG_MTD_NAND_CORE) += nandcore.o
obj-$(CONFIG_MTD_RAW_NAND) += raw/
obj-$(CONFIG_MTD_SPI_NAND) += spi/
else
ifdef CONFIG_SPL_MTD_SPI_NAND
obj-y += core.o bbt.o spi/
endif
obj-$(CONFIG_$(PHASE_)NAND_SUPPORT) += raw/
endif

endif
