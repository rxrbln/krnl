/* HP PA-RISC 1.1 IVA vector table, trap/syscall dispatch, TLB insert, and FPU save/load */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * TrapFrame32 layout (192 bytes, 64-byte aligned, fits in TaskContext::storage[320]):
 *   0..124   r[0..31]  (r[30] = saved %sp)
 *   128      ipsw      (cr22)
 *   132      iiaoq0    (cr18 head)
 *   136      iiaoq1    (cr18 tail)
 *   140      iir       (cr19)
 *   144      ior       (cr21)
 *   148      isr       (cr20)
 *   152      sar       (cr11)
 *   156      cr27      (TLS pointer)
 *   160      vector    (0..31)
 *   164      sr4       (user space ID, 0 for kernel)
 *   168..191 reserved
 */

    .section .text.iva, "ax"
    .align 2048
    .globl hppa_iva
hppa_iva:
.macro IVA_VEC num
    .align 32
    mtctl   %r1, %cr24
    mtctl   %r28, %cr25
    mtctl   %r29, %cr26
    ldi     \num, %r28
    ldil    L%hppa_trap_common, %r1
    be,n    R%hppa_trap_common(%sr0, %r1)
.endm

    IVA_VEC 0
    IVA_VEC 1
    IVA_VEC 2
    IVA_VEC 3
    IVA_VEC 4
    IVA_VEC 5
    IVA_VEC 6
    IVA_VEC 7
    IVA_VEC 8
    IVA_VEC 9
    IVA_VEC 10
    IVA_VEC 11
    IVA_VEC 12
    IVA_VEC 13
    IVA_VEC 14
    IVA_VEC 15
    IVA_VEC 16
    IVA_VEC 17
    IVA_VEC 18
    IVA_VEC 19
    IVA_VEC 20
    IVA_VEC 21
    IVA_VEC 22
    IVA_VEC 23
    IVA_VEC 24
    IVA_VEC 25
    IVA_VEC 26
    IVA_VEC 27
    IVA_VEC 28
    IVA_VEC 29
    IVA_VEC 30
    IVA_VEC 31

    .text
    .align 4
hppa_trap_common:
    /* Entered in physical mode (PSW.C=0, PSW.D=0, PSW.I=0, PSW.Q=0).
     * cr24 = saved r1, cr25 = saved r28, cr26 = saved r29, r28 = vector num.
     * Save r30 (sp) in cr28, check privilege level of IIAOQ head (cr18 & 3).
     */
    mtctl   %r30, %cr28
    mfctl   %cr18, %r29
    extru,= %r29, 31, 2, %r0    /* PL == 0 (kernel)? */
    b,n     1f
    /* From kernel: keep current kernel sp. */
    b       2f
    copy    %r30, %r1
1:
    /* From user (PL != 0): switch to this CPU's kernel trap stack (cr30->trap_stack_base). */
    mfctl   %cr30, %r1
    ldw     0(%r1), %r1
2:
    /* Frame starts at %r1; advance %sp past 192-byte TrapFrame32 + 64-byte call frame. */
    ldo     256(%r1), %r30

    /* Store GPRs into TrapFrame32 at 0(%r1)..124(%r1). */
    stw     %r0,    0(%r1)
    mfctl   %cr24, %r29
    stw     %r29,   4(%r1)      /* r1 */
    stw     %r2,    8(%r1)
    stw     %r3,   12(%r1)
    stw     %r4,   16(%r1)
    stw     %r5,   20(%r1)
    stw     %r6,   24(%r1)
    stw     %r7,   28(%r1)
    stw     %r8,   32(%r1)
    stw     %r9,   36(%r1)
    stw     %r10,  40(%r1)
    stw     %r11,  44(%r1)
    stw     %r12,  48(%r1)
    stw     %r13,  52(%r1)
    stw     %r14,  56(%r1)
    stw     %r15,  60(%r1)
    stw     %r16,  64(%r1)
    stw     %r17,  68(%r1)
    stw     %r18,  72(%r1)
    stw     %r19,  76(%r1)
    stw     %r20,  80(%r1)
    stw     %r21,  84(%r1)
    stw     %r22,  88(%r1)
    stw     %r23,  92(%r1)
    stw     %r24,  96(%r1)
    stw     %r25, 100(%r1)
    stw     %r26, 104(%r1)
    stw     %r27, 108(%r1)
    mfctl   %cr25, %r29
    stw     %r29, 112(%r1)      /* r28 */
    mfctl   %cr26, %r29
    stw     %r29, 116(%r1)      /* r29 */
    mfctl   %cr28, %r29
    stw     %r29, 120(%r1)      /* r30 (sp) */
    stw     %r31, 124(%r1)

    /* Save interruption control registers. */
    mfctl   %cr22, %r29         /* ipsw */
    stw     %r29, 128(%r1)
    mfctl   %cr18, %r29         /* iiaoq0 */
    stw     %r29, 132(%r1)
    mtctl   %r0, %cr18          /* advance IIAOQ */
    mfctl   %cr18, %r29         /* iiaoq1 */
    stw     %r29, 136(%r1)
    mfctl   %cr19, %r29         /* iir */
    stw     %r29, 140(%r1)
    mfctl   %cr21, %r29         /* ior */
    stw     %r29, 144(%r1)
    mfctl   %cr20, %r29         /* isr */
    stw     %r29, 148(%r1)
    mfctl   %cr11, %r29         /* sar */
    stw     %r29, 152(%r1)
    mfctl   %cr27, %r29         /* TLS */
    stw     %r29, 156(%r1)
    stw     %r28, 160(%r1)      /* vector */
    mfsp    %sr4, %r29
    stw     %r29, 164(%r1)      /* sr4 */

    /* Re-enable PSW.Q (state collection) while keeping PSW.I=0, C=0, D=0. */
    ssm     0x08, %r0

    /* Load kernel %dp and call hal_trap_dispatch(frame). */
    copy    %r1, %r3            /* callee-saved %r3 = frame ptr */
    copy    %r1, %r26           /* arg0 = frame ptr */
    ldil    L%$global$, %r27
    ldo     R%$global$(%r27), %r27
    ldil    L%hal_trap_dispatch, %r1
    ldo     R%hal_trap_dispatch(%r1), %r1
    ble     0(%sr0, %r1)
    copy    %r31, %r2

    copy    %r3, %r26
    /* Fall through to hppa_restore_frame(%r26 = frame). */

/* [[noreturn]] void hal_enter_user_mode_asm(const TrapFrame32* frame) */
    .align 4
    .globl hal_enter_user_mode_asm
    .type hal_enter_user_mode_asm, @function
hal_enter_user_mode_asm:
hppa_restore_frame:
    /* Clear PSW.Q and PSW.I before writing interruption queues. */
    rsm     0x09, %r0
    copy    %r26, %r1

    /* Restore space registers sr4..sr7 and IIASQ (cr17). */
    ldw     164(%r1), %r29
    mtsp    %r29, %sr4
    mtsp    %r29, %sr5
    mtsp    %r29, %sr6
    mtsp    %r29, %sr7
    mtctl   %r29, %cr17         /* iiasq0 */
    mtctl   %r29, %cr17         /* iiasq1 */

    /* Restore IPSW, IIAOQ0, IIAOQ1, SAR, cr27 (TLS). */
    ldw     128(%r1), %r29
    mtctl   %r29, %cr22         /* ipsw */
    ldw     132(%r1), %r29
    mtctl   %r29, %cr18         /* iiaoq0 */
    ldw     136(%r1), %r29
    mtctl   %r29, %cr18         /* iiaoq1 */
    ldw     152(%r1), %r29
    mtctl   %r29, %cr11         /* sar */
    ldw     156(%r1), %r29
    mtctl   %r29, %cr27         /* TLS */

    /* Restore GPRs r2..r31, then r1 last via cr24. */
    ldw       4(%r1), %r29
    mtctl   %r29, %cr24
    ldw       8(%r1), %r2
    ldw      12(%r1), %r3
    ldw      16(%r1), %r4
    ldw      20(%r1), %r5
    ldw      24(%r1), %r6
    ldw      28(%r1), %r7
    ldw      32(%r1), %r8
    ldw      36(%r1), %r9
    ldw      40(%r1), %r10
    ldw      44(%r1), %r11
    ldw      48(%r1), %r12
    ldw      52(%r1), %r13
    ldw      56(%r1), %r14
    ldw      60(%r1), %r15
    ldw      64(%r1), %r16
    ldw      68(%r1), %r17
    ldw      72(%r1), %r18
    ldw      76(%r1), %r19
    ldw      80(%r1), %r20
    ldw      84(%r1), %r21
    ldw      88(%r1), %r22
    ldw      92(%r1), %r23
    ldw      96(%r1), %r24
    ldw     100(%r1), %r25
    ldw     104(%r1), %r26
    ldw     108(%r1), %r27
    ldw     112(%r1), %r28
    ldw     116(%r1), %r29
    ldw     120(%r1), %r30
    ldw     124(%r1), %r31
    mfctl   %cr24, %r1
    rfi
    nop

/* void hppa_itlb_insert(uint32_t space, uint32_t va, uint32_t pa_field, uint32_t prot) */
    .align 4
    .globl hppa_itlb_insert
    .type hppa_itlb_insert, @function
hppa_itlb_insert:
    mtsp    %r26, %sr1
    iitlba  %r24, (%sr1, %r25)
    iitlbp  %r23, (%sr1, %r25)
    bv,n    %r0(%r2)

/* void hppa_dtlb_insert(uint32_t space, uint32_t va, uint32_t pa_field, uint32_t prot) */
    .align 4
    .globl hppa_dtlb_insert
    .type hppa_dtlb_insert, @function
hppa_dtlb_insert:
    mtsp    %r26, %sr1
    idtlba  %r24, (%sr1, %r25)
    idtlbp  %r23, (%sr1, %r25)
    bv,n    %r0(%r2)

/* void hppa_tlb_purge_page(uint32_t space, uint32_t va) */
    .align 4
    .globl hppa_tlb_purge_page
    .type hppa_tlb_purge_page, @function
hppa_tlb_purge_page:
    mtsp    %r26, %sr1
    pitlb   %r0(%sr1, %r25)
    pdtlb   %r0(%sr1, %r25)
    sync
    bv,n    %r0(%r2)

/* void hppa_tlb_flush_local() */
    .align 4
    .globl hppa_tlb_flush_local
    .type hppa_tlb_flush_local, @function
hppa_tlb_flush_local:
    pitlbe  %r0(%sr0, %r0)
    pdtlbe  %r0(%sr0, %r0)
    sync
    bv,n    %r0(%r2)

/* FPU context save/restore (%fr0..%fr31 = 256 bytes). */
    .align 4
    .globl hppa_fpu_save
    .type hppa_fpu_save, @function
hppa_fpu_save:
    fstds,ma %fr0,  8(%r26)
    fstds,ma %fr1,  8(%r26)
    fstds,ma %fr2,  8(%r26)
    fstds,ma %fr3,  8(%r26)
    fstds,ma %fr4,  8(%r26)
    fstds,ma %fr5,  8(%r26)
    fstds,ma %fr6,  8(%r26)
    fstds,ma %fr7,  8(%r26)
    fstds,ma %fr8,  8(%r26)
    fstds,ma %fr9,  8(%r26)
    fstds,ma %fr10, 8(%r26)
    fstds,ma %fr11, 8(%r26)
    fstds,ma %fr12, 8(%r26)
    fstds,ma %fr13, 8(%r26)
    fstds,ma %fr14, 8(%r26)
    fstds,ma %fr15, 8(%r26)
    fstds,ma %fr16, 8(%r26)
    fstds,ma %fr17, 8(%r26)
    fstds,ma %fr18, 8(%r26)
    fstds,ma %fr19, 8(%r26)
    fstds,ma %fr20, 8(%r26)
    fstds,ma %fr21, 8(%r26)
    fstds,ma %fr22, 8(%r26)
    fstds,ma %fr23, 8(%r26)
    fstds,ma %fr24, 8(%r26)
    fstds,ma %fr25, 8(%r26)
    fstds,ma %fr26, 8(%r26)
    fstds,ma %fr27, 8(%r26)
    fstds,ma %fr28, 8(%r26)
    fstds,ma %fr29, 8(%r26)
    fstds,ma %fr30, 8(%r26)
    fstds    %fr31, 0(%r26)
    bv,n     %r0(%r2)

    .align 4
    .globl hppa_fpu_load
    .type hppa_fpu_load, @function
hppa_fpu_load:
    fldds,ma 8(%r26), %fr0
    fldds,ma 8(%r26), %fr1
    fldds,ma 8(%r26), %fr2
    fldds,ma 8(%r26), %fr3
    fldds,ma 8(%r26), %fr4
    fldds,ma 8(%r26), %fr5
    fldds,ma 8(%r26), %fr6
    fldds,ma 8(%r26), %fr7
    fldds,ma 8(%r26), %fr8
    fldds,ma 8(%r26), %fr9
    fldds,ma 8(%r26), %fr10
    fldds,ma 8(%r26), %fr11
    fldds,ma 8(%r26), %fr12
    fldds,ma 8(%r26), %fr13
    fldds,ma 8(%r26), %fr14
    fldds,ma 8(%r26), %fr15
    fldds,ma 8(%r26), %fr16
    fldds,ma 8(%r26), %fr17
    fldds,ma 8(%r26), %fr18
    fldds,ma 8(%r26), %fr19
    fldds,ma 8(%r26), %fr20
    fldds,ma 8(%r26), %fr21
    fldds,ma 8(%r26), %fr22
    fldds,ma 8(%r26), %fr23
    fldds,ma 8(%r26), %fr24
    fldds,ma 8(%r26), %fr25
    fldds,ma 8(%r26), %fr26
    fldds,ma 8(%r26), %fr27
    fldds,ma 8(%r26), %fr28
    fldds,ma 8(%r26), %fr29
    fldds,ma 8(%r26), %fr30
    fldds    0(%r26), %fr31
    bv,n     %r0(%r2)
