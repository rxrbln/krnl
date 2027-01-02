/* HP PA-RISC B160L (32-bit PA 1.1) kernel boot entry */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

    .section .text.boot, "ax"
    .align 4
    .globl _start
_start:
    /* SeaBIOS-hppa enters in physical mode (PSW.C=0, PSW.D=0, PSW.I=0):
     *   %r25 = physical address of kernel command line string (or 0)
     */
    copy    %r25, %r3

    /* Set PSW: physical mode (C=0, D=0), interrupts off (I=0), collect state (Q=1). */
    ldi     0x08, %r1
    mtsm    %r1                 /* Q=1, I=R=M=P=D=C=0 */

    /* Clear space registers sr0..sr7 = 0. */
    mtsp    %r0, %sr0
    mtsp    %r0, %sr1
    mtsp    %r0, %sr2
    mtsp    %r0, %sr3
    mtsp    %r0, %sr4
    mtsp    %r0, %sr5
    mtsp    %r0, %sr6
    mtsp    %r0, %sr7

    /* Zero .bss (_bss_start .. _bss_end). */
    ldil    L%_bss_start, %r1
    ldo     R%_bss_start(%r1), %r4
    ldil    L%_bss_end, %r1
    ldo     R%_bss_end(%r1), %r5
1:
    comb,>>=,n %r4, %r5, 2f
    stw,ma  %r0, 4(%r4)
    b,n     1b
2:
    /* Set up global pointer (%dp = %r27) and upward-growing boot stack (%sp = %r30). */
    ldil    L%$global$, %r27
    ldo     R%$global$(%r27), %r27
    ldil    L%_stack_base, %r30
    ldo     R%_stack_base(%r30), %r30
    ldo     64(%r30), %r30

    /* Install Interruption Vector Address (IVA = cr14, 2048-byte aligned). */
    ldil    L%hppa_iva, %r1
    ldo     R%hppa_iva(%r1), %r1
    mtctl   %r1, %cr14

    /* Enable FPU coprocessor (CCR = cr10 = 0xC0). */
    ldi     0xC0, %r1
    mtctl   %r1, %cr10

    /* Clear EIEM (cr15) and pending EIRR (cr23). */
    mtctl   %r0, %cr15
    ldi     -1, %r1
    mtctl   %r1, %cr23

    /* Jump to C++ hal_main(cmdline_pa). */
    copy    %r3, %r26
    ldil    L%hal_main, %r1
    ldo     R%hal_main(%r1), %r1
    ble     0(%sr0, %r1)
    copy    %r31, %r2

3:
    b,n     3b

    .align 4
    .globl hppa_secondary_start
hppa_secondary_start:
    /* SeaBIOS-hppa secondary CPU rendezvous enters in physical mode (C=0, D=0, I=0)
     * with %cr7 = cpu_hpa (and %r25 = cpu_hpa).
     */
    ldi     0x08, %r1
    mtsm    %r1                 /* Q=1, I=R=M=P=D=C=0 */

    /* Clear space registers sr0..sr7 = 0. */
    mtsp    %r0, %sr0
    mtsp    %r0, %sr1
    mtsp    %r0, %sr2
    mtsp    %r0, %sr3
    mtsp    %r0, %sr4
    mtsp    %r0, %sr5
    mtsp    %r0, %sr6
    mtsp    %r0, %sr7

    /* Set up global pointer (%dp = %r27). */
    ldil    L%$global$, %r27
    ldo     R%$global$(%r27), %r27

    /* Install Interruption Vector Address (IVA = cr14, 2048-byte aligned). */
    ldil    L%hppa_iva, %r1
    ldo     R%hppa_iva(%r1), %r1
    mtctl   %r1, %cr14

    /* Enable FPU coprocessor (CCR = cr10 = 0xC0). */
    ldi     0xC0, %r1
    mtctl   %r1, %cr10

    /* Clear EIEM (cr15) and pending EIRR (cr23). */
    mtctl   %r0, %cr15
    ldi     -1, %r1
    mtctl   %r1, %cr23

    /* Compute cpu_id = (cr7 - g_hppa_cpu0_hpa) >> 12. */
    .word   0x00e008ba          /* mfctl %cr7, %r26 */
    ldil    L%g_hppa_cpu0_hpa, %r1
    ldw     R%g_hppa_cpu0_hpa(%r1), %r1
    sub     %r26, %r1, %r26
    extru   %r26, 19, 20, %r26  /* >> 12 */

    /* Load per-CPU boot stack pointer from g_hppa_cpu_boot_stacks[cpu_id] + 64. */
    ldil    L%g_hppa_cpu_boot_stacks, %r1
    ldo     R%g_hppa_cpu_boot_stacks(%r1), %r1
    sh2add  %r26, %r1, %r1
    ldw     0(%r1), %r30
    ldo     64(%r30), %r30

    /* Jump to C++ hal_secondary_main(cpu_id). */
    ldil    L%hal_secondary_main, %r1
    ldo     R%hal_secondary_main(%r1), %r1
    ble     0(%sr0, %r1)
    copy    %r31, %r2

4:
    b,n     4b
