/* PowerPC 32-bit PReP exception vectors, 603 SW TLB miss, and user-mode trap entry/exit */
/* kPhysMapBase = 0x40000000 (so PReP PCI I/O 0x80000000 and PCI MEM 0xC0000000 never collide) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#define PPC_PHYS_MAP_HI 0x4000
#define PPC_HAVE_EXT    1
#define PPC_TRAP_SYNC   1
#include "../common/trap_common.S"
#include "../common/ppc603_tlb.S"
