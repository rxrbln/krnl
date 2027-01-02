/* HP PA-RISC C3700 (64-bit PA 2.0) kernel boot entry */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

    .section .text.boot, "ax"
    .align 4
    .globl _start
_start:
    /* SeaBIOS-hppa64 enters in physical mode (PSW.C=0, PSW.D=0, PSW.I=0):
     *   %r25 = physical address of kernel command line string (or 0)
     */
    copy    %r25, %r3

    /* Configure CR_PSW_DEFAULT (cr6) bit 1 (PDC_PSW_WIDE_BIT) so all traps
     * enter in 64-bit wide mode (PSW.W=1).
     */
    ldi     2, %r1
    .word   0x00c11840          /* mtctl %r1, cr6 (CR_PSW_DEFAULT = PDC_PSW_WIDE_BIT) */

    /* Set PSW: wide mode (W=1), physical mode (C=0, D=0), interrupts off (I=0),
     * collect interruption state (Q=1).
     */
    ldi     0x08, %r1
    mtsm    %r1                 /* Q=1, I=R=M=P=D=C=0 */
    ssm     0x200, %r0          /* PSW.W=1 (PSW_SM_W) */

    /* Zero upper 32 bits of saved cmdline pointer from firmware. */
    depdi   0, 31, 32, %r3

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
    cmpb,*>>=,n %r4, %r5, 2f
    std,ma  %r0, 8(%r4)
    b,n     1b
2:
    /* Set up global pointer (%dp = %r27 = __gp) and upward boot stack (%sp = %r30). */
    ldil    L%__gp, %r27
    ldo     R%__gp(%r27), %r27
    ldil    L%_stack_base, %r30
    ldo     R%_stack_base(%r30), %r30
    ldo     128(%r30), %r30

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
    b,l     hal_main, %r2
    nop

3:
    b,n     3b

    .align 4
    .globl hppa64_secondary_start
hppa64_secondary_start:
    /* SeaBIOS-hppa64 secondary CPU rendezvous enters in narrow physical mode (W=0, C=0, D=0, I=0)
     * with %cr7 = cpu_hpa (and %r25 = cpu_hpa).
     */
    ldi     2, %r1
    .word   0x00c11840          /* mtctl %r1, cr6 (CR_PSW_DEFAULT = PDC_PSW_WIDE_BIT) */

    ldi     0x08, %r1
    mtsm    %r1                 /* Q=1, I=R=M=P=D=C=0 */
    ssm     0x200, %r0          /* PSW.W=1 (PSW_SM_W) */

    /* Clear space registers sr0..sr7 = 0. */
    mtsp    %r0, %sr0
    mtsp    %r0, %sr1
    mtsp    %r0, %sr2
    mtsp    %r0, %sr3
    mtsp    %r0, %sr4
    mtsp    %r0, %sr5
    mtsp    %r0, %sr6
    mtsp    %r0, %sr7

    /* Set up global pointer (%dp = %r27 = __gp). */
    ldil    L%__gp, %r27
    ldo     R%__gp(%r27), %r27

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
    ldo     R%g_hppa_cpu0_hpa(%r1), %r1
    ldd     0(%r1), %r1
    sub     %r26, %r1, %r26
    extrd,u %r26, 51, 8, %r26   /* (diff >> 12) & 0xFF */

    /* Load per-CPU boot stack pointer from g_hppa_cpu_boot_stacks[cpu_id] + 128. */
    ldil    L%g_hppa_cpu_boot_stacks, %r1
    ldo     R%g_hppa_cpu_boot_stacks(%r1), %r1
    shladd  %r26, 3, %r1, %r1
    ldd     0(%r1), %r30
    ldo     128(%r30), %r30

    /* Jump to C++ hal_secondary_main(cpu_id). */
    b,l     hal_secondary_main, %r2
    nop

4:
    b,n     4b
