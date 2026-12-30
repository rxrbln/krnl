/* Blackfin programs, linked at 0 with -q: the kernel moves them by the relocations. C names have a leading underscore. */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

ENTRY(__start)

/* Only code in the first one: the kernel has blocks of memory for that (HalOps::code_block) */
PHDRS
{
    code PT_LOAD FLAGS(5);
    constants PT_LOAD FLAGS(4);
    data PT_LOAD FLAGS(6);
}

SECTIONS
{
    . = 0;

    .text : ALIGN(4096) {
        *(.text.user_entry)
        *(.text .text.*)
    } :code

    .rodata : ALIGN(4096) {
        *(.rodata .rodata.* .srodata .srodata.*)
    } :constants

    .data : ALIGN(4096) {
        . = ALIGN(4);
        PROVIDE_HIDDEN(___init_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
        KEEP(*(.init_array .ctors))
        PROVIDE_HIDDEN(___init_array_end = .);
        PROVIDE_HIDDEN(___fini_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.fini_array.*) SORT_BY_INIT_PRIORITY(.dtors.*)))
        KEEP(*(.fini_array .dtors))
        PROVIDE_HIDDEN(___fini_array_end = .);
        /* Thread-local variables, see user/libc/libc.cc */
        PROVIDE_HIDDEN(___emutls_start = .);
        *(.data.__emutls_v.*)
        PROVIDE_HIDDEN(___emutls_end = .);
        *(.data .data.* .sdata .sdata.*)
    } :data

    .bss : ALIGN(4096) {
        *(.bss .bss.* .sbss .sbss.* COMMON)
    }
    PROVIDE(___user_image_end = .);

    .krnl.modinfo : ALIGN(1) {
        KEEP(*(.krnl.modinfo))
    }

    /DISCARD/ : {
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
