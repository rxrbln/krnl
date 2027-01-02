/* HP PA-RISC 2.0 (64-bit) IVA vector table, trap/syscall dispatch, TLB insert, and FPU save/load */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * TrapFrame64 layout (384 bytes, 64-byte aligned, fits in TaskContext::storage[384]):
 *   0..248   r[0..31]  (r[30] = saved %sp)
 *   256      ipsw      (cr22)
 *   264      iiaoq0    (cr18 head)
 *   272      iiaoq1    (cr18 tail)
 *   280      iir       (cr19)
 *   288      ior       (cr21)
 *   296      isr       (cr20)
 *   304      sar       (cr11, wide 6-bit via mfctl,w)
 *   312      cr27      (64-bit TLS pointer)
 *   320      vector    (0..31)
 *   328      sr4       (user space ID, 0 for kernel)
 *   336..383 reserved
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
    b,n     hppa_trap_common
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
    /* Entered in 64-bit wide physical mode (PSW.W=1, C=0, D=0, I=0, Q=0).
     * cr24 = saved r1, cr25 = saved r28, cr26 = saved r29, r28 = vector num.
     * Save r30 (sp) in cr28, check privilege level of IIAOQ head (cr18 & 3).
     */
    mtctl   %r30, %cr28
    mfctl   %cr18, %r29
    extrd,u %r29, 63, 2, %r29
    cmpib,*<>,n 0, %r29, 1f     /* PL != 0 (user)? */
    /* From kernel: keep current kernel sp. */
    b       2f
    copy    %r30, %r1
1:
    /* From user (PL != 0): switch to this CPU's kernel trap stack (cr30->trap_stack_base). */
    mfctl   %cr30, %r1
    ldd     0(%r1), %r1
2:
    /* Frame starts at %r1; advance %sp past 384-byte TrapFrame64 + 128-byte call frame. */
    ldo     512(%r1), %r30

    /* Store 64-bit GPRs into TrapFrame64 at 0(%r1)..248(%r1). */
    std     %r0,    0(%r1)
    mfctl   %cr24, %r29
    std     %r29,   8(%r1)      /* r1 */
    std     %r2,   16(%r1)
    std     %r3,   24(%r1)
    std     %r4,   32(%r1)
    std     %r5,   40(%r1)
    std     %r6,   48(%r1)
    std     %r7,   56(%r1)
    std     %r8,   64(%r1)
    std     %r9,   72(%r1)
    std     %r10,  80(%r1)
    std     %r11,  88(%r1)
    std     %r12,  96(%r1)
    std     %r13, 104(%r1)
    std     %r14, 112(%r1)
    std     %r15, 120(%r1)
    std     %r16, 128(%r1)
    std     %r17, 136(%r1)
    std     %r18, 144(%r1)
    std     %r19, 152(%r1)
    std     %r20, 160(%r1)
    std     %r21, 168(%r1)
    std     %r22, 176(%r1)
    std     %r23, 184(%r1)
    std     %r24, 192(%r1)
    std     %r25, 200(%r1)
    std     %r26, 208(%r1)
    std     %r27, 216(%r1)
    mfctl   %cr25, %r29
    std     %r29, 224(%r1)      /* r28 */
    mfctl   %cr26, %r29
    std     %r29, 232(%r1)      /* r29 */
    mfctl   %cr28, %r29
    std     %r29, 240(%r1)      /* r30 (sp) */
    std     %r31, 248(%r1)

    /* Save interruption control registers. */
    mfctl   %cr22, %r29         /* ipsw */
    std     %r29, 256(%r1)
    mfctl   %cr18, %r29         /* iiaoq0 */
    std     %r29, 264(%r1)
    mtctl   %r0, %cr18          /* advance IIAOQ */
    mfctl   %cr18, %r29         /* iiaoq1 */
    std     %r29, 272(%r1)
    mfctl   %cr19, %r29         /* iir */
    std     %r29, 280(%r1)
    mfctl   %cr21, %r29         /* ior */
    std     %r29, 288(%r1)
    mfctl   %cr20, %r29         /* isr */
    std     %r29, 296(%r1)
    mfctl,w %cr11, %r29         /* wide 6-bit SAR */
    std     %r29, 304(%r1)
    mfctl   %cr27, %r29         /* TLS */
    std     %r29, 312(%r1)
    std     %r28, 320(%r1)      /* vector */
    mfsp    %sr4, %r29
    std     %r29, 328(%r1)      /* sr4 */

    /* Re-enable PSW.Q (state collection) while keeping PSW.W=1, I=0, C=0, D=0. */
    ssm     0x08, %r0

    /* Load kernel %dp (__gp) and call hal_trap_dispatch(frame). */
    copy    %r1, %r3            /* callee-saved %r3 = frame ptr */
    copy    %r1, %r26           /* arg0 = frame ptr */
    ldil    L%__gp, %r27
    ldo     R%__gp(%r27), %r27
    b,l     hal_trap_dispatch, %r2
    nop

    copy    %r3, %r26
    /* Fall through to hppa_restore_frame(%r26 = frame). */

/* [[noreturn]] void hal_enter_user_mode_asm(const TrapFrame64* frame) */
    .align 4
    .globl hal_enter_user_mode_asm
    .type hal_enter_user_mode_asm, @function
hal_enter_user_mode_asm:
hppa_restore_frame:
    /* Clear PSW.Q and PSW.I before writing interruption queues (PSW.W stays 1). */
    rsm     0x09, %r0
    copy    %r26, %r1

    /* Restore space registers sr4..sr7 and IIASQ (cr17). */
    ldd     328(%r1), %r29
    mtsp    %r29, %sr4
    mtsp    %r29, %sr5
    mtsp    %r29, %sr6
    mtsp    %r29, %sr7
    mtctl   %r29, %cr17         /* iiasq0 */
    mtctl   %r29, %cr17         /* iiasq1 */

    /* Restore IPSW, IIAOQ0, IIAOQ1, SAR, cr27 (TLS). */
    ldd     256(%r1), %r29
    mtctl   %r29, %cr22         /* ipsw */
    ldd     264(%r1), %r29
    mtctl   %r29, %cr18         /* iiaoq0 */
    ldd     272(%r1), %r29
    mtctl   %r29, %cr18         /* iiaoq1 */
    ldd     304(%r1), %r29
    mtctl   %r29, %cr11         /* sar */
    ldd     312(%r1), %r29
    mtctl   %r29, %cr27         /* TLS */

    /* Restore 64-bit GPRs r2..r31, then r1 last via cr24. */
    ldd       8(%r1), %r29
    mtctl   %r29, %cr24
    ldd      16(%r1), %r2
    ldd      24(%r1), %r3
    ldd      32(%r1), %r4
    ldd      40(%r1), %r5
    ldd      48(%r1), %r6
    ldd      56(%r1), %r7
    ldd      64(%r1), %r8
    ldd      72(%r1), %r9
    ldd      80(%r1), %r10
    ldd      88(%r1), %r11
    ldd      96(%r1), %r12
    ldd     104(%r1), %r13
    ldd     112(%r1), %r14
    ldd     120(%r1), %r15
    ldd     128(%r1), %r16
    ldd     136(%r1), %r17
    ldd     144(%r1), %r18
    ldd     152(%r1), %r19
    ldd     160(%r1), %r20
    ldd     168(%r1), %r21
    ldd     176(%r1), %r22
    ldd     184(%r1), %r23
    ldd     192(%r1), %r24
    ldd     200(%r1), %r25
    ldd     208(%r1), %r26
    ldd     216(%r1), %r27
    ldd     224(%r1), %r28
    ldd     232(%r1), %r29
    ldd     240(%r1), %r30
    ldd     248(%r1), %r31
    mfctl   %cr24, %r1
    rfi
    nop

/* void hppa64_itlb_insert(uint64_t space, uint64_t va, uint64_t pa_field, uint64_t prot) */
    .align 4
    .globl hppa64_itlb_insert
    .type hppa64_itlb_insert, @function
hppa64_itlb_insert:
    rsm     0x09, %r0           /* clear Q & I before writing CR_IIASQ/CR_IIAOQ */
    /* IIASQ/IIAOQ are 2-deep queues: writing twice shifts (space, va) into the front element. */
    mtctl   %r26, %cr17         /* CR_IIASQ back */
    mtctl   %r26, %cr17         /* CR_IIASQ front */
    mtctl   %r25, %cr18         /* CR_IIAOQ back */
    mtctl   %r25, %cr18         /* CR_IIAOQ front */
    iitlbt  %r24, %r23
    ssm     0x08, %r0           /* restore Q=1 */
    bve,n   (%r2)

/* void hppa64_dtlb_insert(uint64_t space, uint64_t va, uint64_t pa_field, uint64_t prot) */
    .align 4
    .globl hppa64_dtlb_insert
    .type hppa64_dtlb_insert, @function
hppa64_dtlb_insert:
    rsm     0x09, %r0           /* clear Q & I before writing CR_ISR/CR_IOR */
    mtctl   %r26, %cr20         /* CR_ISR = space */
    mtctl   %r25, %cr21         /* CR_IOR = va */
    idtlbt  %r24, %r23
    ssm     0x08, %r0           /* restore Q=1 */
    bve,n   (%r2)

/* void hppa64_tlb_purge_page(uint64_t space, uint64_t va) */
    .align 4
    .globl hppa64_tlb_purge_page
    .type hppa64_tlb_purge_page, @function
hppa64_tlb_purge_page:
    mtsp    %r26, %sr1
    pitlb   %r0(%sr1, %r25)
    pdtlb   %r0(%sr1, %r25)
    sync
    bve,n   (%r2)

/* void hppa64_tlb_flush_local() */
    .align 4
    .globl hppa64_tlb_flush_local
    .type hppa64_tlb_flush_local, @function
hppa64_tlb_flush_local:
    pitlbe  %r0(%sr0, %r0)
    pdtlbe  %r0(%sr0, %r0)
    sync
    bve,n   (%r2)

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
    bve,n    (%r2)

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
    bve,n    (%r2)
