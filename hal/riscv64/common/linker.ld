/* RISC-V 64-bit higher-half kernel linker script (0xFFFFFFFF80000000 + offset) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

OUTPUT_ARCH(riscv)
ENTRY(_start)

KRNL_GIGA   = KRNL_BASE & 0xFFFFFFFFC0000000;
KERNEL_OFF  = 0xFFFFFFFF80000000 - KRNL_GIGA;

SECTIONS
{
    /* Low physical bootstrap at KRNL_BASE (MMU off): _start, hal_secondary_start, boot_l2 */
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

    /* Higher-half kernel + HAL + embedded boot modules at 0xFFFFFFFF80000000 + (phys - KRNL_GIGA) */
    . = ALIGN(4096) + KERNEL_OFF;
    _kernel_start = .;
    _kernel_phys_offset = KERNEL_OFF;

    .text : AT(ADDR(.text) - KERNEL_OFF) ALIGN(4096) {
        *(.text .text.*)
    }

    .rodata : AT(ADDR(.rodata) - KERNEL_OFF) ALIGN(4096) {
        *(.rodata .rodata.* .srodata .srodata.*)
    }

    .data : AT(ADDR(.data) - KERNEL_OFF) ALIGN(4096) {
        _data_start = .;
        *(.data .data.* .sdata .sdata.*)
    }

    .bss : AT(ADDR(.bss) - KERNEL_OFF) ALIGN(4096) {
        _bss_start = .;
        *(.sbss .sbss.* .bss .bss.* COMMON)
        . = ALIGN(16);
        _bss_end = .;
    }

    . = ALIGN(16);
    _stack_bottom = .;
    . += 32768; /* 32 KiB kernel boot stack */
    _stack_top = .;

    . = ALIGN(4096);
    _kernel_end = .;
    ASSERT((_kernel_end - KERNEL_OFF) <= ALIGN(KRNL_BASE, 0x40000000), "Kernel image exceeds the 1 GiB boot mapping")

    /DISCARD/ : {
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
