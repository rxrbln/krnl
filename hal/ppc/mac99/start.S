/* PowerPC 32-bit Mac99 / Apple PowerBook Open Firmware & GRUB2 boot entry */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .data
.balign 8
.globl hal_bootargs
hal_bootargs:
    .space 256
of_finddevice_name: .asciz "finddevice"
of_getprop_name:    .asciz "getprop"
of_write_name:      .asciz "write"
of_chosen_name:     .asciz "/chosen"
of_bootargs_name:   .asciz "bootargs"
of_stdout_name:     .asciz "stdout"
of_banner:          .ascii "[krnl] ppc boot\r\n"

.section .text.boot, "ax"
.global _start

/*
 * Entry from OpenBIOS / Apple Open Firmware 3 / GRUB2 ieee1275 linux loader:
 *   r5 = Open Firmware client interface entry (may be 0 on bare-metal/QEMU)
 *
 * Position-independent up to .Lrelocated: if GRUB2 relocated the ELF away from
 * 0x01000000, we query Open Firmware using runtime-adjusted pointers, enter real
 * mode at our runtime address, copy the image to 0x01000000 via a tiny trampoline
 * at 0x4000, flush caches, and branch to 0x010000xx.
 */
_start:
    /* r28 = delta = runtime(&_start) - link(&_start) */
    bl      .Lpic_here
.Lpic_here:
    mflr    %r28
    lis     %r29, .Lpic_here@ha
    addi    %r29, %r29, .Lpic_here@l
    subf    %r28, %r29, %r28

    /* Save OF entry in r31; skip OF calls if null or unaligned */
    mr      %r31, %r5
    cmplwi  %r31, 0
    beq     .Lno_of
    andi.   %r0, %r31, 3
    bne     .Lno_of

    /* Allocate stack frame on OF stack: 96 bytes (sp+16..sp+63 = OF arg block, sp+64 = stdout_ih) */
    stwu    %r1, -96(%r1)

    /* chosen = finddevice("/chosen") */
    lis     %r4, of_finddevice_name@ha
    addi    %r4, %r4, of_finddevice_name@l
    add     %r4, %r4, %r28
    stw     %r4, 16(%r1)
    li      %r4, 1
    stw     %r4, 20(%r1)
    stw     %r4, 24(%r1)
    lis     %r4, of_chosen_name@ha
    addi    %r4, %r4, of_chosen_name@l
    add     %r4, %r4, %r28
    stw     %r4, 28(%r1)
    li      %r4, -1
    stw     %r4, 32(%r1)
    addi    %r3, %r1, 16
    mtctr   %r31
    bctrl
    lwz     %r30, 32(%r1)       /* r30 = chosen phandle */
    cmpwi   %r30, -1
    beq     .Lof_tree

    /* getprop(chosen, "bootargs", hal_bootargs + delta, 255) */
    lis     %r4, of_getprop_name@ha
    addi    %r4, %r4, of_getprop_name@l
    add     %r4, %r4, %r28
    stw     %r4, 16(%r1)
    li      %r4, 4
    stw     %r4, 20(%r1)
    li      %r4, 1
    stw     %r4, 24(%r1)
    stw     %r30, 28(%r1)
    lis     %r4, of_bootargs_name@ha
    addi    %r4, %r4, of_bootargs_name@l
    add     %r4, %r4, %r28
    stw     %r4, 32(%r1)
    lis     %r4, hal_bootargs@ha
    addi    %r4, %r4, hal_bootargs@l
    add     %r4, %r4, %r28
    stw     %r4, 36(%r1)
    li      %r4, 255
    stw     %r4, 40(%r1)
    li      %r4, 0
    stw     %r4, 44(%r1)
    addi    %r3, %r1, 16
    mtctr   %r31
    bctrl

    /* getprop(chosen, "stdout", &stdout_ih, 4) -> write(stdout_ih, of_banner, 17) */
    li      %r4, 0
    stw     %r4, 64(%r1)
    lis     %r4, of_getprop_name@ha
    addi    %r4, %r4, of_getprop_name@l
    add     %r4, %r4, %r28
    stw     %r4, 16(%r1)
    li      %r4, 4
    stw     %r4, 20(%r1)
    li      %r4, 1
    stw     %r4, 24(%r1)
    stw     %r30, 28(%r1)
    lis     %r4, of_stdout_name@ha
    addi    %r4, %r4, of_stdout_name@l
    add     %r4, %r4, %r28
    stw     %r4, 32(%r1)
    addi    %r4, %r1, 64
    stw     %r4, 36(%r1)
    li      %r4, 4
    stw     %r4, 40(%r1)
    li      %r4, 0
    stw     %r4, 44(%r1)
    addi    %r3, %r1, 16
    mtctr   %r31
    bctrl
    lwz     %r6, 64(%r1)
    cmplwi  %r6, 0
    beq     .Lof_tree

    lis     %r4, of_write_name@ha
    addi    %r4, %r4, of_write_name@l
    add     %r4, %r4, %r28
    stw     %r4, 16(%r1)
    li      %r4, 3
    stw     %r4, 20(%r1)
    li      %r4, 1
    stw     %r4, 24(%r1)
    stw     %r6, 28(%r1)
    lis     %r4, of_banner@ha
    addi    %r4, %r4, of_banner@l
    add     %r4, %r4, %r28
    stw     %r4, 32(%r1)
    li      %r4, 17
    stw     %r4, 36(%r1)
    li      %r4, 0
    stw     %r4, 40(%r1)
    addi    %r3, %r1, 16
    mtctr   %r31
    bctrl

.Lof_tree:
    /* hal_prom_init(of, kernel start, kernel end) flattens the device tree; its GOT points at the load address meanwhile */
    mr      %r3, %r28
    bl      .Lgot2_move
    mr      %r3, %r31
    lis     %r4, _start@ha
    addi    %r4, %r4, _start@l
    rlwinm  %r4, %r4, 0, 2, 31
    lis     %r5, _kernel_end@ha
    addi    %r5, %r5, _kernel_end@l
    rlwinm  %r5, %r5, 0, 2, 31
    lis     %r6, hal_prom_init@ha
    addi    %r6, %r6, hal_prom_init@l
    add     %r6, %r6, %r28
    mtctr   %r6
    bctrl
    neg     %r3, %r28
    bl      .Lgot2_move
    b       .Lof_done

/* Adds r3 to every .got2 word (only hal_prom_init's) at the load address; uses r6-r8 */
.Lgot2_move:
    lis     %r6, _got2_start@ha
    addi    %r6, %r6, _got2_start@l
    add     %r6, %r6, %r28
    lis     %r7, _got2_end@ha
    addi    %r7, %r7, _got2_end@l
    add     %r7, %r7, %r28
1:
    cmplw   %r6, %r7
    bgelr
    lwz     %r8, 0(%r6)
    add     %r8, %r8, %r3
    stw     %r8, 0(%r6)
    addi    %r6, %r6, 4
    b       1b

.Lof_done:
    addi    %r1, %r1, 96
.Lno_of:
    mr      %r5, %r31

    /* Disable external interrupts and address translation (enter clean real mode at runtime address) */
    mfmsr   %r3
    rlwinm  %r3, %r3, 0, 17, 15     /* clear EE (bit 16) */
    rlwinm  %r3, %r3, 0, 28, 25     /* clear IR (bit 26) and DR (bit 27) */
    rlwinm  %r3, %r3, 0, 26, 24     /* clear IP (bit 25 -> vectors at 0x00000000) */
    mtsrr1  %r3
    lis     %r4, .Lreal_mode@ha
    addi    %r4, %r4, .Lreal_mode@l
    add     %r4, %r4, %r28
    mtsrr0  %r4
    rfi

.Lreal_mode:
    /* If already at link address (delta == 0), skip self-relocation */
    /* Check if runtime physical address already equals physical target (_start - 0xC0000000) */
    lis     %r6, _start@ha
    addi    %r6, %r6, _start@l
    add     %r8, %r6, %r28          /* r8 = runtime physical _start */
    rlwinm  %r6, %r6, 0, 2, 31      /* r6 = target physical _start (0x01000000) */
    cmplw   %r8, %r6
    beq     .Lrelocated

    /* Copy tiny overlap-safe relocation trampoline to physical 0x4000 and jump to it */
    lis     %r6, .Ltramp_start@ha
    addi    %r6, %r6, .Ltramp_start@l
    add     %r6, %r6, %r28
    lis     %r7, .Ltramp_end@ha
    addi    %r7, %r7, .Ltramp_end@l
    add     %r7, %r7, %r28
    li      %r8, 0x4000
.Lcopy_tramp:
    cmplw   %r6, %r7
    bge     .Lrun_tramp
    lwz     %r0, 0(%r6)
    stw     %r0, 0(%r8)
    dcbf    0, %r8
    sync
    icbi    0, %r8
    addi    %r6, %r6, 4
    addi    %r8, %r8, 4
    b       .Lcopy_tramp
.Lrun_tramp:
    sync
    isync

    /* Set up trampoline args: r6 = dst phys (_start - 0xC0000000), r7 = _bss_start phys,
     * r8 = src phys (_start + delta), r9 = .Lrelocated phys */
    lis     %r6, _start@ha
    addi    %r6, %r6, _start@l
    add     %r8, %r6, %r28
    rlwinm  %r6, %r6, 0, 2, 31
    lis     %r7, _bss_start@ha
    addi    %r7, %r7, _bss_start@l
    rlwinm  %r7, %r7, 0, 2, 31
    lis     %r9, .Lrelocated@ha
    addi    %r9, %r9, .Lrelocated@l
    rlwinm  %r9, %r9, 0, 2, 31
    li      %r10, 0x4000
    mtctr   %r10
    bctr

/* Position-independent relocation trampoline (runs at physical 0x4000) */
.Ltramp_start:
    subf    %r11, %r6, %r7          /* r11 = byte length */
    cmplw   %r8, %r6                /* src >= dst -> copy forward, else backward */
    blt     .Ltramp_bwd
    mr      %r10, %r6
.Ltramp_fwd:
    cmplw   %r10, %r7
    bge     .Ltramp_flush
    lwz     %r0, 0(%r8)
    stw     %r0, 0(%r10)
    addi    %r8, %r8, 4
    addi    %r10, %r10, 4
    b       .Ltramp_fwd
.Ltramp_bwd:
    add     %r8, %r8, %r11
    mr      %r10, %r7
.Ltramp_bwd_loop:
    cmplw   %r10, %r6
    ble     .Ltramp_flush
    addi    %r8, %r8, -4
    addi    %r10, %r10, -4
    lwz     %r0, 0(%r8)
    stw     %r0, 0(%r10)
    b       .Ltramp_bwd_loop
.Ltramp_flush:
    mr      %r10, %r6
.Ltramp_flush_loop:
    cmplw   %r10, %r7
    bge     .Ltramp_go
    dcbf    0, %r10
    sync
    icbi    0, %r10
    addi    %r10, %r10, 32
    b       .Ltramp_flush_loop
.Ltramp_go:
    sync
    isync
    mtctr   %r9
    bctr
.Ltramp_end:

.Lrelocated:
    /* Running in real mode at physical 0x0100xxxx: map [0xC0000000, 0xD0000000) -> [0, 256 MiB) via IBAT0/DBAT0 */
    li      %r0, 0
    mtibatu 0, %r0; mtibatl 0, %r0
    mtibatu 1, %r0; mtibatl 1, %r0
    mtibatu 2, %r0; mtibatl 2, %r0
    mtibatu 3, %r0; mtibatl 3, %r0
    mtdbatu 0, %r0; mtdbatl 0, %r0
    mtdbatu 1, %r0; mtdbatl 1, %r0
    mtdbatu 2, %r0; mtdbatl 2, %r0
    mtdbatu 3, %r0; mtdbatl 3, %r0
    lis     %r6, 0xC000
    ori     %r6, %r6, 0x1FFE        /* BEPI=0xC0000000, BL=256M, Vs=1, Vp=0 */
    li      %r7, 0x0002             /* BRPN=0, WIMG=0, PP=2 (RW) */
    mtibatl 0, %r7; mtibatu 0, %r6
    mtdbatl 0, %r7; mtdbatu 0, %r6
    isync

    /* Transition via RFI into higher-half .Lhi_start with MSR_IR | MSR_DR enabled */
    mfmsr   %r6
    ori     %r6, %r6, 0x0030        /* IR (0x20) | DR (0x10) */
    mtsrr1  %r6
    lis     %r6, .Lhi_start@ha
    addi    %r6, %r6, .Lhi_start@l
    mtsrr0  %r6
    rfi

.Lhi_start:
    /* Set up higher-half kernel boot stack */
    lis     %r1, _stack_top@ha
    addi    %r1, %r1, _stack_top@l
    li      %r0, 0
    stwu    %r0, -16(%r1)

    /* Zero kernel .bss while preserving r5 */
    lis     %r6, _bss_start@ha
    addi    %r6, %r6, _bss_start@l
    lis     %r7, _bss_end@ha
    addi    %r7, %r7, _bss_end@l
1:
    cmplw   %r6, %r7
    bge     2f
    stw     %r0, 0(%r6)
    addi    %r6, %r6, 4
    b       1b
2:
    mr      %r3, %r5
    bl      hal_main

3:
    b       3b
