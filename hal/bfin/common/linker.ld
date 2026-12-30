/* Blackfin kernel at the start of SDRAM; address 0 stays unused. C names have a leading underscore. */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

ENTRY(__start)

SECTIONS
{
    . = 0x1000;

    /* The entry first: a loader can start a raw image at its beginning */
    .start : {
        KEEP(*(.text.start))
        . = ALIGN(4);
    }
    _bfin_fast_load = .;

    /* What calls, interrupts and task switches go through, in the core's own code memory: hal_main copies it there.
       The last 76 bytes stay free (anomaly 05000310). The rest of the kernel has the cache to itself. */
    .fast 0xFFA00000 : AT(_bfin_fast_load) {
        _bfin_fast = .;
        *trap.o(.text)
        *(.text.hal_trap .text.*_18dispatchEv .text.*10user_rangeE* .text.*16task_set_currentE* .text.*14ctx_set_retvalE* .text.*14copy_from_userE*)
        *(.text.*kern_int13schedule_nextE* .text.*Task13enqueue_readyE*)
        *(.text.*Task13dequeue_readyE* .text.*kern_int16any_client_aliveE* .text.*kern_int19note_timer_deadlineE*)
        *(.text.*kern_int10on_syscallE* .text.*kern_int10process_ofE* .text.*kern_int6on_irqE* .text.*kern_int9irq_claimE*)
        *(.text.*kern_int15irq_wake_claimsE* .text.*kern_int22irq_unmask_if_servicedE* .text.*kern_int8irq_openE* .text.*kern_int11irq_consumeE*)
        *(.text.memcpy .text.memset) *_ctzsi2.o(.text) *_ctzdi2.o(.text)
        . = ALIGN(4);
        _bfin_fast_end = .;
    }
    ASSERT(SIZEOF(.fast) <= core_code_bytes - 76, "too much for the core's code memory")

    .core_b 0xFF600000 : AT(_bfin_fast_load + SIZEOF(.fast)) {
        KEEP(*(.text.core_b))
    }
    _bfin_core_b_load = LOADADDR(.core_b);

    .text _bfin_fast_load + SIZEOF(.fast) + SIZEOF(.core_b) : ALIGN(32) {
        *(.text .text.*)
    }

    .rodata : ALIGN(32) {
        *(.rodata .rodata.*)
    }

    .data : ALIGN(32) {
        *(.data .data.*)
    }

    .bss (NOLOAD) : ALIGN(32) {
        _bfin_bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        _bfin_bss_end = .;
    }

    /* The core's own data memory: 16 KB of each bank for the stack of a CPU's kernel */
    _bfin_stack_top = 0xFF804000;
    _bfin_second_stack_top = 0xFF904000;

    . = ALIGN(4096);
    _bfin_kernel_end = .;
    _bfin_far = .;
    ASSERT(. + (SIZEOF(.core_b) != 0 ? 0x20000 : 0) <= 0x400000, "the kernel with its boot programs does not fit below the programs' memory")

    /DISCARD/ : {
        *(.comment)
        *(.note.*)
        *(.eh_frame*)
    }
}
