/* Intel IA-64 VT-i VMM Interruption Vector Table (32 KiB) and Host<->Guest World Switch */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/* VtiHostState offsets (must match hal/common/ia64_vti_guest.h) */
#define HS_GP        0x000
#define HS_R4        0x008
#define HS_R5        0x010
#define HS_R6        0x018
#define HS_R7        0x020
#define HS_SP        0x028
#define HS_TP        0x030
#define HS_B(n)      (0x038 + (n) * 8)
#define HS_PR        0x068
#define HS_PFS       0x070
#define HS_UNAT      0x078
#define HS_LC        0x080
#define HS_EC        0x088
#define HS_FPSR      0x090
#define HS_RSC       0x098
#define HS_BSP       0x0A0
#define HS_BSPSTORE  0x0A8
#define HS_RNAT      0x0B0
#define HS_IVA       0x0B8
#define HS_RR(n)     (0x0C0 + (n) * 8)
#define HS_KR(n)     (0x100 + (n) * 8)
#define HS_FPU       0x140

/* VtiGuestState offsets (must match hal/common/ia64_vti_guest.h) */
#define GS_R(n)      ((n) * 8)
#define GS_B(n)      (0x100 + (n) * 8)
#define GS_PR        0x140
#define GS_HOST_IPSR 0x148
#define GS_IIP       0x150
#define GS_IFS       0x158
#define GS_IFA       0x160
#define GS_ISR       0x168
#define GS_IIM       0x170
#define GS_ITIR      0x178
#define GS_IIPA      0x180
#define GS_IHA       0x188
#define GS_PFS       0x190
#define GS_UNAT      0x198
#define GS_CCV       0x1A0
#define GS_LC        0x1A8
#define GS_EC        0x1B0
#define GS_FPSR      0x1B8
#define GS_RSC       0x1C0
#define GS_BSP       0x1C8
#define GS_BSPSTORE  0x1D0
#define GS_RNAT      0x1D8
#define GS_NDIRTY    0x1E0
#define GS_K_BSP_END 0x1E8
#define GS_K_RNAT    0x1F0
#define GS_RSE_PA    0x1F8
#define GS_FPU_PA    0x200
#define GS_RR(n)     (0x208 + (n) * 8)
#define GS_KR(n)     (0x248 + (n) * 8)
#define GS_EXIT_VEC  0x288
#define GS_HOST_PA   0x290

/* ============================================================================
 * 32 KiB-aligned VT-i VMM Interruption Vector Table (passed to PAL_VP_INIT_ENV)
 * Entered from VT-i guest mode (PSR.vm=1 -> 0) with PSR.ic=0, PSR.i=0, PSR.bn=0.
 * ============================================================================ */
    .section .text.vmm_ivt, "ax"
    .align 32768
    .global ia64_vmm_ivt
    .explicit
ia64_vmm_ivt:

.macro VMM_IVT_ENTRY offset, vec_id
    .org ia64_vmm_ivt + \offset
    movl r16 = \vec_id
    ;;
    br.sptk.many ia64_vti_exit_common
    ;;
.endm

    VMM_IVT_ENTRY 0x0000, 0x0000   /* VHPT Translation */
    VMM_IVT_ENTRY 0x0400, 0x0400   /* Instruction TLB */
    VMM_IVT_ENTRY 0x0800, 0x0800   /* Data TLB */
    VMM_IVT_ENTRY 0x0C00, 0x0C00   /* Alternate Instruction TLB */
    VMM_IVT_ENTRY 0x1000, 0x1000   /* Alternate Data TLB */
    VMM_IVT_ENTRY 0x1400, 0x1400   /* Data Nested TLB */
    VMM_IVT_ENTRY 0x1800, 0x1800   /* Instruction Key Miss */
    VMM_IVT_ENTRY 0x1C00, 0x1C00   /* Data Key Miss */
    VMM_IVT_ENTRY 0x2000, 0x2000   /* Dirty-Bit */
    VMM_IVT_ENTRY 0x2400, 0x2400   /* Instruction Access-Bit */
    VMM_IVT_ENTRY 0x2800, 0x2800   /* Data Access-Bit */
    VMM_IVT_ENTRY 0x2C00, 0x2C00   /* Break Instruction */
    VMM_IVT_ENTRY 0x3000, 0x3000   /* External Interrupt */
    VMM_IVT_ENTRY 0x5000, 0x5000   /* Page Not Present */
    VMM_IVT_ENTRY 0x5100, 0x5100   /* Key Permission */
    VMM_IVT_ENTRY 0x5200, 0x5200   /* Instruction Access Rights */
    VMM_IVT_ENTRY 0x5300, 0x5300   /* Data Access Rights */
    VMM_IVT_ENTRY 0x5400, 0x5400   /* General Exception */
    VMM_IVT_ENTRY 0x5500, 0x5500   /* Disabled FP-Register */
    VMM_IVT_ENTRY 0x5600, 0x5600   /* NaT Consumption */
    VMM_IVT_ENTRY 0x5700, 0x5700   /* Speculation */
    VMM_IVT_ENTRY 0x5900, 0x5900   /* Debug */
    VMM_IVT_ENTRY 0x5A00, 0x5A00   /* Unaligned Reference */
    VMM_IVT_ENTRY 0x5B00, 0x5B00   /* Unsupported Data Reference */
    VMM_IVT_ENTRY 0x5C00, 0x5C00   /* Floating-Point Fault */
    VMM_IVT_ENTRY 0x5D00, 0x5D00   /* Floating-Point Trap */
    VMM_IVT_ENTRY 0x5E00, 0x5E00   /* Lower-Privilege Transfer */
    VMM_IVT_ENTRY 0x5F00, 0x5F00   /* Taken Branch Trap */
    VMM_IVT_ENTRY 0x6000, 0x6000   /* Single Step Trap */
    VMM_IVT_ENTRY 0x6100, 0x6100   /* Intel VT-i Virtualization Fault */
    VMM_IVT_ENTRY 0x6200, 0x6200   /* Intel VT-i Virtual External Interrupt */

    .org ia64_vmm_ivt + 0x8000

/* ============================================================================
 * uint64_t ia64_vti_enter(VtiGuestState* guest, VtiHostState* host)
 *   r32 = VtiGuestState* (physical)
 *   r33 = VtiHostState*  (physical)
 * Returns the VT-i VMM IVT exit vector in r8.
 * ============================================================================ */
    .section .text, "ax"
    .align 16
    .global ia64_vti_enter
    .type ia64_vti_enter, @function
    .proc ia64_vti_enter
ia64_vti_enter:
    alloc r2 = ar.pfs, 2, 0, 0, 0
    ;;
    /* Save host callee-saved registers into VtiHostState (r33). */
    mov r14 = r32               /* unbanked guest* */
    mov r15 = r33               /* unbanked host* */
    ;;
    adds r16 = HS_GP, r15
    ;;
    st8 [r16] = r1, 8           /* HS_GP */
    ;;
    st8 [r16] = r4, 8           /* HS_R4 */
    ;;
    st8 [r16] = r5, 8           /* HS_R5 */
    ;;
    st8 [r16] = r6, 8           /* HS_R6 */
    ;;
    st8 [r16] = r7, 8           /* HS_R7 */
    ;;
    st8 [r16] = r12, 8          /* HS_SP */
    ;;
    st8 [r16] = r13, 8          /* HS_TP */
    mov r17 = b0
    ;;
    st8 [r16] = r17, 8          /* HS_B(0) */
    mov r17 = b1
    ;;
    st8 [r16] = r17, 8          /* HS_B(1) */
    mov r17 = b2
    ;;
    st8 [r16] = r17, 8          /* HS_B(2) */
    mov r17 = b3
    ;;
    st8 [r16] = r17, 8          /* HS_B(3) */
    mov r17 = b4
    ;;
    st8 [r16] = r17, 8          /* HS_B(4) */
    mov r17 = b5
    ;;
    st8 [r16] = r17, 8          /* HS_B(5) */
    mov r17 = pr
    ;;
    st8 [r16] = r17, 8          /* HS_PR */
    ;;
    st8 [r16] = r2, 8           /* HS_PFS */
    mov r17 = ar.unat
    ;;
    st8 [r16] = r17, 8          /* HS_UNAT */
    mov r17 = ar.lc
    ;;
    st8 [r16] = r17, 8          /* HS_LC */
    mov r17 = ar.ec
    ;;
    st8 [r16] = r17, 8          /* HS_EC */
    mov r17 = ar.fpsr
    ;;
    st8 [r16] = r17, 8          /* HS_FPSR */
    ;;

    /* Disable host interrupts/collection, ensure FP enabled, and flush host RSE cleanly. */
    rsm psr.i | psr.ic | psr.dfh | psr.dfl
    ;;
    srlz.d
    srlz.i
    ;;
    mov r17 = ar.rsc
    ;;
    mov ar.rsc = r0
    ;;
    flushrs
    ;;
    mov r18 = ar.bsp
    mov r19 = ar.bspstore
    mov r20 = ar.rnat
    ;;
    st8 [r16] = r17, 8          /* HS_RSC */
    ;;
    st8 [r16] = r18, 8          /* HS_BSP */
    ;;
    st8 [r16] = r19, 8          /* HS_BSPSTORE */
    ;;
    st8 [r16] = r20, 8          /* HS_RNAT */
    mov r17 = cr.iva
    ;;
    st8 [r16] = r17, 8          /* HS_IVA */
    ;;

    /* Save host rr[0..7]. */
    mov r18 = r0
    mov r19 = 1
    ;;
    shl r19 = r19, 61
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    mov r17 = rr[r18]
    ;;
    st8 [r16] = r17, 8
    add r18 = r18, r19
    ;;
    .endr

    /* Save host ar.k0..ar.k7. */
    .irp idx, 0,1,2,3,4,5,6,7
    mov r17 = ar.k\idx
    ;;
    st8 [r16] = r17, 8
    ;;
    .endr

    /* Save host callee-saved FP registers f2..f5, f16..f31 into HS_FPU (0x140). */
    adds r16 = HS_FPU, r15
    ;;
    .irp n, 2,3,4,5,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    stf.spill [r16] = f\n, 16
    ;;
    .endr

    /* Switch to bank 0; record g_vti_active_guest[cpu] = guest* (r14). */
    bsw.0
    ;;
    mov r20 = r14               /* bank-0 r20 = VtiGuestState* */
    mov r31 = cr.lid
    ;;
    extr.u r31 = r31, 24, 4     /* cpu_id */
    ;;
    shl r27 = r31, 3
    movl r28 = g_vti_active_guest
    ;;
    add r28 = r28, r27
    ;;
    st8 [r28] = r20
    ;;

    /* Load guest shadow rr[0..7] into hardware rr[0..7]. */
    adds r21 = GS_RR(0), r20
    mov r22 = r0
    mov r23 = 1
    ;;
    shl r23 = r23, 61
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    ld8 r24 = [r21], 8
    ;;
    mov rr[r22] = r24
    add r22 = r22, r23
    ;;
    srlz.d
    ;;
    .endr
    srlz.i
    ;;

    /* Load guest ar.k0..ar.k7. */
    adds r21 = GS_KR(0), r20
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    ld8 r24 = [r21], 8
    ;;
    mov ar.k\idx = r24
    ;;
    .endr

    /* Discard host RSE clean frames and load guest dirty RSE partition. */
    mov ar.rsc = r0
    ;;
    loadrs
    ;;
    adds r21 = GS_NDIRTY, r20
    ;;
    ld8 r27 = [r21], 8          /* ndirty */
    ;;
    ld8 r28 = [r21], 8          /* k_bsp_end */
    ;;
    ld8 r29 = [r21]             /* k_rnat */
    ;;
    cmp.ne p6, p7 = r0, r27
    ;;
(p7) br.cond.dpnt.few 1f
    ;;
    mov ar.bspstore = r28
    ;;
    mov ar.rnat = r29
    shl r30 = r27, 16
    ;;
    mov ar.rsc = r30
    ;;
    loadrs
    ;;
    mov ar.rsc = r0
    ;;
1:
    /* Rebase ar.bspstore to guest bspstore and restore guest rnat & rsc. */
    adds r21 = GS_RSC, r20
    ;;
    ld8 r23 = [r21], 8          /* rsc */
    ;;
    adds r21 = 8, r21           /* skip bsp */
    ;;
    ld8 r25 = [r21], 8          /* bspstore */
    ;;
    ld8 r26 = [r21]             /* rnat */
    ;;
    mov ar.bspstore = r25
    ;;
    mov ar.rnat = r26
    mov ar.rsc = r23
    ;;

    /* Load guest cr.ipsr (with PSR.vm=1 | PSR.bn=1), cr.iip, cr.ifs and ARs. */
    adds r21 = GS_HOST_IPSR, r20
    ;;
    ld8 r22 = [r21], 8          /* host_ipsr */
    ;;
    mov cr.ipsr = r22
    ld8 r22 = [r21], 8          /* iip */
    ;;
    mov cr.iip = r22
    ld8 r22 = [r21], 8          /* ifs */
    ;;
    mov cr.ifs = r22
    adds r21 = GS_PFS, r20
    ;;
    ld8 r22 = [r21], 8          /* pfs */
    ;;
    mov ar.pfs = r22
    ld8 r22 = [r21], 8          /* unat */
    ;;
    mov ar.unat = r22
    ld8 r22 = [r21], 8          /* ccv */
    ;;
    mov ar.ccv = r22
    ld8 r22 = [r21], 8          /* lc */
    ;;
    mov ar.lc = r22
    ld8 r22 = [r21], 8          /* ec */
    ;;
    mov ar.ec = r22
    ld8 r22 = [r21], 8          /* fpsr */
    ;;
    mov ar.fpsr = r22
    ;;

    /* Load guest branch registers b0..b7. */
    adds r21 = GS_B(0), r20
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    ld8 r22 = [r21], 8
    ;;
    mov b\idx = r22
    ;;
    .endr

    /* Load guest FPU registers f2..f127 from guest->fpu_pa. */
    adds r28 = GS_FPU_PA, r20
    ;;
    ld8 r28 = [r28]
    ;;
    cmp.eq p6, p7 = r0, r28
    ;;
(p6) br.cond.dpnt.few 2f
    ;;
    .irp n, 2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    ldf.fill f\n = [r28], 16
    ;;
    .endr
    .irp n, 32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,119,120,121,122,123,124,125,126,127
    ldf.fill f\n = [r28], 16
    ;;
    .endr
2:

    /* Load guest predicates (after cmp.eq above). */
    adds r21 = GS_PR, r20
    ;;
    ld8 r22 = [r21]
    ;;
    mov pr = r22, -1
    ;;

    /* Load guest bank-1 r16..r31 using unbanked r14 as pointer. */
    adds r14 = GS_R(16), r20
    ;;
    bsw.1
    ;;
    .irp n, 16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    ld8 r\n = [r14], 8
    ;;
    .endr
    bsw.0
    ;;

    /* Load guest unbanked r1..r15 using bank-0 r20. */
    adds r21 = GS_R(1), r20
    ;;
    .irp n, 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
    ld8 r\n = [r21], 8
    ;;
    .endr

    /* Enter native VT-i guest execution (PSR.vm = 1, PSR.bn = 1)! */
    rfi
    ;;
    .endp ia64_vti_enter
    .size ia64_vti_enter, . - ia64_vti_enter

/* ============================================================================
 * VT-i Exit Common Handler (reached from ia64_vmm_ivt with PSR.vm=0, PSR.bn=0, r16=vec)
 * Saves complete guest state into g_vti_active_guest[cpu], restores VtiHostState,
 * and returns exit_vec in r8 to ia64_vti_enter's caller!
 * ============================================================================ */
    .align 16
    .global ia64_vti_exit_common
    .type ia64_vti_exit_common, @function
    .proc ia64_vti_exit_common
ia64_vti_exit_common:
    mov r17 = pr
    cover
    ;;
    mov r18 = cr.ipsr
    mov r19 = cr.iip
    mov r22 = cr.ifs
    ;;
    mov r23 = cr.ifa
    mov r24 = cr.isr
    mov r25 = cr.iim
    ;;
    mov r26 = cr.itir
    mov r27 = cr.iipa
    mov r28 = cr.iha
    ;;
    /* Enter physical mode (IT=0, DT=0, RT=0, IC=0, I=0, CPL=0, BN=0, VM=0) via rfi. */
    movl r29 = ia64_vti_exit_phys
    ;;
    mov cr.ipsr = r0
    mov cr.iip = r29
    mov cr.ifs = r0
    ;;
    rfi
    ;;

ia64_vti_exit_phys:
    mov r31 = cr.lid
    ;;
    extr.u r31 = r31, 24, 4
    ;;
    shl r29 = r31, 3
    movl r30 = g_vti_active_guest
    ;;
    add r30 = r30, r29
    ;;
    ld8 r20 = [r30]             /* bank-0 r20 = VtiGuestState* */
    ;;
    st8 [r30] = r0              /* clear active guest on this CPU */
    ;;

    /* Save guest unbanked r1..r15. */
    adds r21 = GS_R(1), r20
    ;;
    .irp n, 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
    st8 [r21] = r\n, 8
    ;;
    .endr

    /* Save guest bank-1 r16..r31 using unbanked r14. */
    adds r14 = GS_R(16), r20
    ;;
    bsw.1
    ;;
    .irp n, 16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    st8 [r14] = r\n, 8
    ;;
    .endr
    bsw.0
    ;;

    /* Save guest branch registers b0..b7. */
    adds r21 = GS_B(0), r20
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    mov r29 = b\idx
    ;;
    st8 [r21] = r29, 8
    ;;
    .endr

    /* Save pr (r17) and captured interruption CRs (r18,r19,r22..r28). */
    st8 [r21] = r17, 8          /* GS_PR */
    ;;
    st8 [r21] = r18, 8          /* GS_HOST_IPSR */
    ;;
    st8 [r21] = r19, 8          /* GS_IIP */
    ;;
    st8 [r21] = r22, 8          /* GS_IFS */
    ;;
    st8 [r21] = r23, 8          /* GS_IFA */
    ;;
    st8 [r21] = r24, 8          /* GS_ISR */
    ;;
    st8 [r21] = r25, 8          /* GS_IIM */
    ;;
    st8 [r21] = r26, 8          /* GS_ITIR */
    ;;
    st8 [r21] = r27, 8          /* GS_IIPA */
    ;;
    st8 [r21] = r28, 8          /* GS_IHA */
    mov r29 = ar.pfs
    ;;
    st8 [r21] = r29, 8          /* GS_PFS */
    mov r29 = ar.unat
    ;;
    st8 [r21] = r29, 8          /* GS_UNAT */
    mov r29 = ar.ccv
    ;;
    st8 [r21] = r29, 8          /* GS_CCV */
    mov r29 = ar.lc
    ;;
    st8 [r21] = r29, 8          /* GS_LC */
    mov r29 = ar.ec
    ;;
    st8 [r21] = r29, 8          /* GS_EC */
    mov r29 = ar.fpsr
    ;;
    st8 [r21] = r29, 8          /* GS_FPSR */
    ;;

    /* Save guest RSE state & flush dirty stacked regs into guest->rse_buf_pa. */
    mov r23 = ar.rsc
    ;;
    mov ar.rsc = r0
    ;;
    mov r24 = ar.bsp
    mov r25 = ar.bspstore
    mov r26 = ar.rnat
    ;;
    sub r27 = r24, r25          /* ndirty */
    st8 [r21] = r23, 8          /* GS_RSC */
    ;;
    st8 [r21] = r24, 8          /* GS_BSP */
    ;;
    st8 [r21] = r25, 8          /* GS_BSPSTORE */
    ;;
    st8 [r21] = r26, 8          /* GS_RNAT */
    ;;
    st8 [r21] = r27, 8          /* GS_NDIRTY */
    ;;
    adds r28 = GS_RSE_PA, r20
    mov r29 = 0x1F8
    ;;
    ld8 r28 = [r28]
    and r29 = r29, r25
    ;;
    add r28 = r28, r29
    ;;
    mov ar.bspstore = r28
    ;;
    flushrs
    ;;
    mov r29 = ar.bspstore       /* k_bsp_end */
    mov r30 = ar.rnat           /* k_rnat */
    ;;
    st8 [r21] = r29, 8          /* GS_K_BSP_END */
    ;;
    st8 [r21] = r30, 8          /* GS_K_RNAT */
    ;;

    /* Save guest ar.k0..ar.k7 and exit_vec (r16). */
    adds r21 = GS_KR(0), r20
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    mov r29 = ar.k\idx
    ;;
    st8 [r21] = r29, 8
    ;;
    .endr
    st8 [r21] = r16, 8          /* GS_EXIT_VEC */
    ;;
    ld8 r15 = [r21]             /* GS_HOST_PA -> unbanked r15 = VtiHostState* */
    mov r8 = r16                /* return exit_vec in unbanked r8 */
    ;;

    /* Save guest FPU f2..f127 into guest->fpu_pa. */
    adds r28 = GS_FPU_PA, r20
    ;;
    ld8 r28 = [r28]
    ;;
    cmp.eq p6, p7 = r0, r28
    ;;
(p6) br.cond.dpnt.few 3f
    ;;
    .irp n, 2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    stf.spill [r28] = f\n, 16
    ;;
    .endr
    .irp n, 32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,112,113,114,115,116,117,118,119,120,121,122,123,124,125,126,127
    stf.spill [r28] = f\n, 16
    ;;
    .endr
3:

    /* Restore host rr[0..7], ar.k0..k7, cr.iva, and host RSE state from VtiHostState (r15). */
    adds r21 = HS_RR(0), r15
    mov r22 = r0
    mov r23 = 1
    ;;
    shl r23 = r23, 61
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    ld8 r24 = [r21], 8
    ;;
    mov rr[r22] = r24
    add r22 = r22, r23
    ;;
    srlz.d
    ;;
    .endr
    srlz.i
    ;;
    .irp idx, 0,1,2,3,4,5,6,7
    ld8 r24 = [r21], 8
    ;;
    mov ar.k\idx = r24
    ;;
    .endr

    adds r21 = HS_RSC, r15
    ;;
    ld8 r23 = [r21], 8          /* HS_RSC */
    ;;
    ld8 r24 = [r21], 8          /* HS_BSP */
    ;;
    ld8 r25 = [r21], 8          /* HS_BSPSTORE */
    ;;
    ld8 r26 = [r21], 8          /* HS_RNAT */
    ;;
    ld8 r27 = [r21]             /* HS_IVA */
    ;;
    mov cr.iva = r27
    mov ar.rsc = r0
    ;;
    loadrs                      /* discard guest clean frames */
    ;;
    mov ar.bspstore = r24       /* host BSP == flushed host BSPSTORE */
    ;;
    mov ar.rnat = r26
    mov ar.rsc = r23
    ;;

    /* Switch back to bank-1 and re-enable PSR.ic (keep PSR.i=0 for caller). */
    ssm psr.ic
    ;;
    srlz.d
    srlz.i
    ;;
    bsw.1
    ;;

    /* Restore host callee-saved FP registers f2..f5, f16..f31 from HS_FPU (0x140). */
    adds r16 = HS_FPU, r15
    ;;
    .irp n, 2,3,4,5,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    ldf.fill f\n = [r16], 16
    ;;
    .endr

    /* Restore host callee-saved registers and return exit_vec (r8) to caller of ia64_vti_enter. */
    adds r16 = HS_GP, r15
    ;;
    ld8 r1 = [r16], 8
    ;;
    ld8 r4 = [r16], 8
    ;;
    ld8 r5 = [r16], 8
    ;;
    ld8 r6 = [r16], 8
    ;;
    ld8 r7 = [r16], 8
    ;;
    ld8 r12 = [r16], 8
    ;;
    ld8 r13 = [r16], 8
    ;;
    .irp idx, 0,1,2,3,4,5
    ld8 r17 = [r16], 8
    ;;
    mov b\idx = r17
    ;;
    .endr
    ld8 r17 = [r16], 8          /* HS_PR */
    ;;
    mov pr = r17, -1
    ld8 r17 = [r16], 8          /* HS_PFS */
    ;;
    mov ar.pfs = r17
    ld8 r17 = [r16], 8          /* HS_UNAT */
    ;;
    mov ar.unat = r17
    ld8 r17 = [r16], 8          /* HS_LC */
    ;;
    mov ar.lc = r17
    ld8 r17 = [r16], 8          /* HS_EC */
    ;;
    mov ar.ec = r17
    ld8 r17 = [r16], 8          /* HS_FPSR */
    ;;
    mov ar.fpsr = r17
    ;;
    br.ret.sptk.many b0
    ;;
    .endp ia64_vti_exit_common
    .size ia64_vti_exit_common, . - ia64_vti_exit_common

    .section .bss
    .align 8
    .global g_vti_active_guest
g_vti_active_guest:
    .skip 16 * 8
