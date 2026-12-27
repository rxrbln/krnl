/* AArch64 higher-half kernel linker script (TTBR1 0xFFFF000000000000 + KRNL_BASE) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

OUTPUT_ARCH(aarch64)
ENTRY(_start)

KERNEL_VMA = 0xFFFF000000000000;

SECTIONS
{
    /* Low physical bootstrap at KRNL_BASE (MMU off): _start, hal_secondary_start, boot_l0/boot_l1 */
    . = KRNL_BASE;
    _kernel_phys_start = .;

    .boot : ALIGN(4096) {
        *(.text.boot)
        . = ALIGN(4096);
        _boot_data_start = .;
        *(.data.boot)
        . = ALIGN(4096);
        _boot_data_end = .;
    }

    /* Higher-half kernel + HAL + embedded boot modules at TTBR1 (0xFFFF000000000000 + phys) */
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
        . = ALIGN(16);
        _data_end_phys = . - KERNEL_VMA;
    }

    .bss : AT(ADDR(.bss) - KERNEL_VMA) ALIGN(4096) {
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
    _kernel_size = (_kernel_end - KERNEL_VMA) - _kernel_phys_start;
    ASSERT((_kernel_end - KERNEL_VMA) <= (KRNL_BASE & 0xFFFFFFFFC0000000) + 0x08000000, "Kernel image exceeds the 128 MiB boot mapping")

    /DISCARD/ : {
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
