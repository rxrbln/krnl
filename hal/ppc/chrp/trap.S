/* PowerPC 32-bit CHRP exception vectors and user-mode trap entry/exit */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#define PPC_PHYS_MAP_HI 0xC000
#define PPC_HAVE_EXT    1
#define PPC_TRAP_SYNC   0
#include "../common/trap_common.S"
