/* IA-64 QEMU ia64-vpc bare-metal kernel linker script (loaded at 0x00100000 via -bios) */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

ENTRY(_start)

SECTIONS
{
    . = 0x0000000000100000;
    _kernel_start = .;

    .text : {
        KEEP(*(.text.boot))
        . = ALIGN(32768);
        KEEP(*(.text.ivt))
        . = ALIGN(32768);
        KEEP(*(.text.vmm_ivt))
        *(.text .text.* .gnu.linkonce.t.*)
    }

    .rodata : ALIGN(4096) {
        *(.rodata .rodata.* .srodata .srodata.* .lrodata .lrodata.* .gnu.linkonce.r.*)
        . = ALIGN(8);
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
        KEEP(*(.init_array .ctors))
        PROVIDE_HIDDEN(__init_array_end = .);
    }

    .data : ALIGN(4096) {
        *(.data .data.* .ldata .ldata.* .gnu.linkonce.d.*)
        . = ALIGN(16);
        *(.opd)
    }

    .got : ALIGN(16) {
        *(.got .got.* .IA_64.pltoff .IA_64.pltoff.*)
    }

    .sdata : ALIGN(16) {
        *(.sdata .sdata.* .gnu.linkonce.s.*)
    }

    . = ALIGN(4096);
    _bss_start = .;
    .bss (NOLOAD) : {
        *(.sbss .sbss.* .gnu.linkonce.sb.*)
        *(.bss .bss.* .lbss .lbss.* .gnu.linkonce.b.* COMMON)
        . = ALIGN(4096);
        /* Per-CPU boot stacks & RSE backing stores (16 CPUs: 32 KiB BSP + 64 KiB stack each) */
        _boot_bsp_bases = .;
        . += 16 * 0x8000;
        _boot_stack_bases = .;
        . += 16 * 0x10000;
        /* Per-CPU trap stacks & RSE backing stores (16 CPUs: 32 KiB BSP + 64 KiB stack each) */
        _trap_bsp_bases = .;
        . += 16 * 0x8000;
        _trap_stack_bases = .;
        . += 16 * 0x10000;
    }
    . = ALIGN(4096);
    _bss_end = .;
    _kernel_end = .;

    /DISCARD/ : {
        *(.IA_64.unwind*)
        *(.eh_frame)
        *(.comment)
        *(.note.*)
    }
}
