/* SPARC32 Sun4m (SPARCstation 5/10/20/LX) kernel linker script */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

OUTPUT_ARCH(sparc)
ENTRY(_start)

PHDRS
{
    kernel PT_LOAD FLAGS(7); /* R | W | X */
}

SECTIONS
{
    /* QEMU sun4m OpenBIOS loads ELF32 kernels at 0x00004000 (below cmdline at 0x007FF000). */
    . = 0x00004000;
    _kernel_start = .;

    .text : {
        *(.text.boot)
        . = ALIGN(4096);
        *(.text.traptable)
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

    . = ALIGN(16);
    _stack_bottom = .;
    . += 32768; /* 32 KiB kernel boot stack */
    _stack_top = .;

    . = ALIGN(16);
    _trap_stack_bottom = .;
    . += 32768; /* 32 KiB kernel trap stack */
    _trap_stack_top = .;

    . = ALIGN(4096);
    _kernel_end = .;
    ASSERT(_kernel_end <= 0x01000000, "Kernel image exceeds the 16 MiB kept for it")

    /DISCARD/ : {
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
