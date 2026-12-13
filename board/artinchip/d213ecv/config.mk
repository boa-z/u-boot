# SPDX-License-Identifier: GPL-2.0+
# Keep profiling local to this board's diagnostic SPL.
ifdef CONFIG_SPL_BUILD
LDFLAGS_FINAL += --wrap=sha256_csum_wd --wrap=memmove
endif
