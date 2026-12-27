/* x86 32-bit PC BIOS Multiboot higher-half kernel linker script (0xC0000000) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

OUTPUT_ARCH(i386)
ENTRY(_start)

KERNEL_VMA = 0xC0000000;

SECTIONS
{
    /* Low physical bootstrap: Multiboot header + unpaged _start + 4 KiB boot_pd at 0x00100000 */
    . = 0x00100000;
    _kernel_phys_start = .;

    .boot : ALIGN(4096) {
        KEEP(*(.multiboot))
        *(.text.boot)
        . = ALIGN(4096);
        *(.data.boot)
    }

    /* Higher-half kernel + HAL + embedded boot modules at 0xC0000000 + phys */
    . = ALIGN(4096) + KERNEL_VMA;
    _kernel_start = .;

    .text : AT(ADDR(.text) - KERNEL_VMA) ALIGN(4096) {
        *(.text .text.*)
    }

    .rodata : AT(ADDR(.rodata) - KERNEL_VMA) ALIGN(4096) {
        *(.rodata .rodata.*)
    }

    .data : AT(ADDR(.data) - KERNEL_VMA) ALIGN(4096) {
        _data_start = .;
        *(.data .data.*)
    }

    .bss : AT(ADDR(.bss) - KERNEL_VMA) ALIGN(4096) {
        _bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(16);
        _bss_end = .;
    }

    . = ALIGN(16);
    _stack_bottom = .;
    . += 32768; /* 32 KiB kernel boot stack */
    _stack_top = .;

    . = ALIGN(4096);
    _kernel_end = .;
    _kernel_phys_end = _kernel_end - KERNEL_VMA;
    ASSERT(_kernel_phys_end <= 0x08000000, "Kernel image exceeds 128 MiB early boot window")

    /DISCARD/ : {
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
