/* AArch64 QEMU virt kernel linker script */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

OUTPUT_ARCH(aarch64)
ENTRY(_start)

SECTIONS
{
    /* Supervisor kernel + HAL + embedded boot modules from 0x40200000; RAM above _kernel_end is usable */
    . = 0x40200000;
    _kernel_start = .;

    .text : ALIGN(4096) {
        *(.text.boot)
        *(.text .text.*)
    }

    .rodata : ALIGN(4096) {
        *(.rodata .rodata.*)
    }

    .data : ALIGN(4096) {
        *(.data .data.*)
    }

    .bss : ALIGN(4096) {
        _bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(16);
        _bss_end = .;
    }

    . = ALIGN(16);
    _stack_bottom = .;
    . += 32768; /* 32 KiB EL1 boot stack */
    _stack_top = .;

    . = ALIGN(16);
    _secondary_stack_bottom = .;
    . += 16384; /* 16 KiB EL1 secondary CPU stack */
    _secondary_stack_top = .;

    . = ALIGN(4096);
    _kernel_end = .;
    _kernel_size = _kernel_end - _kernel_start;
    ASSERT(_kernel_end <= 0x48000000, "Kernel image exceeds the 128 MiB boot mapping")

    /DISCARD/ : {
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
