/* VisionFive 2 entry trampoline for U-Boot's `go`: pass hart 1 and the FDT at
 * 0x46000000 to the krnl image loaded at 0x48000000.  `go` does not call the
 * DM teardown of `bootm`, so U-Boot's DC8200/HDMI scanout stays enabled. */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text
.global _start
_start:
    li a0, 1
    li a1, 0x46000000
    li t0, 0x48000000
    jr t0
