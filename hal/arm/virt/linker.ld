/* ARMv7-A QEMU virt kernel linker script (0x40100000, physical and virtual) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

OUTPUT_ARCH(arm)
ENTRY(_start)

PHDRS
{
    kernel PT_LOAD FLAGS(7); /* R | W | X */
}

SECTIONS
{
    . = 0x40100000;
    _kernel_start = .;

    .text : {
        *(.text.boot)
        *(.text.vectors)
        *(.text .text.*)
    } :kernel

    .rodata : ALIGN(4096) {
        *(.rodata .rodata.*)
    } :kernel

    .data : ALIGN(4096) {
        *(.data .data.*)
    } :kernel

    .bss : ALIGN(4096) {
        _bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(16);
        _bss_end = .;
    } :kernel

    . = ALIGN(16384);
    _boot_l1 = .;
    . += 16384; /* 16 KiB kernel TTBR1 L1 page table */

    . = ALIGN(4096);
    _vec_l2 = .;
    . += 4096;  /* 4 KiB page holding 1 KiB L2 table for 0xFFFF0000 high vectors */

    . = ALIGN(16);
    _stack_bottom = .;
    . += 32768; /* 32 KiB SVC boot/trap stack */
    _stack_top = .;

    . = ALIGN(4096);
    _kernel_end = .;

    /DISCARD/ : {
        *(.ARM.exidx* .ARM.extab*)
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
