/* HP PA-RISC C3700 (64-bit PA 2.0) kernel linker script (SeaBIOS-hppa64 -kernel ELF at 1 MiB) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

ENTRY(_start)

PHDRS
{
    text PT_LOAD FLAGS(5); /* R | X */
    data PT_LOAD FLAGS(6); /* R | W */
}

SECTIONS
{
    . = 0x00100000;

    .text : ALIGN(4096) {
        *(.text.boot)
        *(.text.iva)
        *(.text .text.* .stub)
    } :text

    .rodata : ALIGN(4096) {
        *(.rodata .rodata.* .srodata .srodata.*)
    } :text

    .data : ALIGN(4096) {
        *(.data .data.* .sdata .sdata.*)
        . = ALIGN(16);
        *(.opd)
        . = ALIGN(16);
        PROVIDE(__gp = .);
        *(.plt)
        *(.dlt)
    } :data

    .bss : ALIGN(4096) {
        _bss_start = .;
        *(.bss .bss.* .sbss .sbss.* COMMON)
        . = ALIGN(64);
        _stack_base = .;
        . += 0x10000; /* 64 KiB kernel boot stack (PA-RISC grows upward) */
        _stack_top = .;
        . = ALIGN(64);
        _trap_stack_base = .;
        . += 0x10000; /* 64 KiB kernel trap stack (PA-RISC grows upward) */
        _trap_stack_top = .;
        _bss_end = .;
    } :data

    . = ALIGN(4096);
    _kernel_end = .;

    /DISCARD/ : {
        *(.interp)
        *(.dynamic)
        *(.dynsym)
        *(.dynstr)
        *(.hash)
        *(.gnu.hash)
        *(.eh_frame)
        *(.comment)
        *(.note.*)
        *(.PARISC.unwind)
    }
}
