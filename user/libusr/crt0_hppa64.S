/* HP PA-RISC 2.0 (64-bit) user-space ELF entry stub: loads __gp into %r27 (%dp)
 * PC-relatively and branches to _start(arg0).
 * Copyright (C) 2026 René Rebe <rene@exactco.de>
 * SPDX-License-Identifier: GPL-2.0-only
 */

    .section .text.hppa64_crt0, "ax"
    .align 4
    .globl _hppa64_start
    .type _hppa64_start, @function
_hppa64_start:
    ldil    L%__gp, %r27
    ldo     R%__gp(%r27), %r27
    b,n     _start
    .size _hppa64_start, . - _hppa64_start
