/* NuBus Power Macintosh (601 + 603/603e) exception vectors, 603 SW TLB miss, and user entry */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#define PPC_PHYS_MAP_HI 0xC000
#define PPC_HAVE_EXT    1
#define PPC_TRAP_SYNC   1
#include "../common/trap_common.S"
#include "../common/ppc603_tlb.S"
