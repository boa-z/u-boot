.. SPDX-License-Identifier: GPL-2.0+

ArtInChip boards
================

Building D213ECV-DEMO-V4-0
--------------------------

Build OpenSBI for the generic RV64 platform and point ``OPENSBI`` at its
dynamic firmware. With a RISC-V toolchain in your path, run::

    export CROSS_COMPILE=riscv64-linux-gnu-
    export OPENSBI=/path/to/opensbi/build/platform/generic/firmware/fw_dynamic.bin
    make d213ecv_demo_v4_0_defconfig
    make d213ecv_demo_v4_0_tpl.config
    make -j4

Omit the fragment step when building without the DDR TPL. Binman packs
OpenSBI, U-Boot proper and the control device tree into ``u-boot.itb``.
The SPL and optional TPL are separate binaries in ``spl/`` and ``tpl/``.

Booting Linux
-------------

Standard Boot scans MMC and USB in order. Place the Linux FIT on the
boot partition as ``/linux.itb`` and create ``/extlinux/extlinux.conf``::

    default linux
    label linux
        linux /linux.itb

The FIT default configuration selects the kernel and device tree. If the
scan returns, U-Boot tries the Linux FIT preloaded by SPL at 0x41200000.

Port organization
-----------------

The ArtInChip ports are maintained in three layers.  The layers are kept
separate so that a new SoC can reuse the common drivers without inheriting the
board recovery protocol.

``main`` upstream scope
-----------------------

The first upstream series should contain the pieces that are useful to a board
which boots U-Boot normally:

* the D21x clock and reset provider
* pinctrl, watchdog, SID/NVMEM, SDMC and Ethernet drivers
* the SPI memory controller and D213 USB PHY
* the D213ECV-DEMO-V4-0 device tree, board Kconfig, defconfig and MAINTAINERS entry
* the DDR TPL and SPI NAND SPL required by the D213 ROM boot contract

These patches must use the driver model, DT bindings and U-Boot error handling
without referring to Luban, ``aiburn`` or the AICUPG image format.

``next`` review scope
---------------------

The following work is kept in a dependent topic branch until it has hardware
coverage and a clear maintainer for the generic interfaces:

* USB device controller support used by the recovery loader
* SPL NAND retry and cache-accelerated FIT verification
* D21x-specific SPI FIFO and DMA workarounds
* redundant MTD environment support

Each of these patches should explain the ROM hand-off contract and should not
add an ArtInChip image protocol to a generic U-Boot command.

Vendor branch
-------------

The AICUPG command and its ``image.updater.*`` component protocol remain in a
vendor branch.  This includes ``drivers/aicupg``, ``cmd/aicupg.c``, the AICUPG
USB function and the UBI update policy.  They are required for compatibility
with the existing factory tools, but are not prerequisites for normal D21x
boot and should not block the upstream driver series.

Naming rules for additional SoCs
--------------------------------

Use ``ARCH_ARTINCHIP_D21X`` for features shared by the D21x register layout.
The board Kconfig selects it.  Do not make a common driver depend on
``TARGET_D213ECV_DEMO_V4_0``.  SoC-specific registers, clock IDs and DT
compatibles keep the SoC name, for example ``D213_*`` and
``artinchip,d213-*``.  A D211 or D33x port gets its own target and DT binding,
and only selects the family symbol when the register layout is actually
compatible.

Use the board model and revision in the directory and defconfig names. For
example, D213ECV-DEMO-V4-0 uses ``board/artinchip/d213ecv-demo-v4-0`` and
``d213ecv_demo_v4_0_defconfig``.  Factory updater configuration files are
suffixed ``_updater`` and are never selected by a normal boot defconfig.

Changes to avoid in the upstream series
---------------------------------------

Do not modify the generic boot flow, FIT verification policy, USB descriptor
defaults, UBI volume policy, or SPI-NAND geometry solely to match a factory
tool.  Keep performance counters, fixed image offsets, ``image.info`` parsing,
and ``aiburn`` compatibility in the vendor branch.  A hardware workaround
belongs in a driver or DT binding with a documented compatible string.
