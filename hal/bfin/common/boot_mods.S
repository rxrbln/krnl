/* The device tree of the board and the programs of BFIN_MODS (Makefile) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */
#include "modules.h"

    .section .rodata, "a"
    .balign 8
    .global _bfin_board
_bfin_board:
    .incbin "board.dtb"
#define EMBED(sym, name, file)           \
    .balign 16;                          \
    .global _g_mod_##sym##_start;        \
    .global _g_mod_##sym##_end;          \
_g_mod_##sym##_start:                    \
    .incbin file;                        \
_g_mod_##sym##_end:;
BFIN_MODULES(EMBED)
