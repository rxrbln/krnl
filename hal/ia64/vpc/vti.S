/* Intel IA-64 VT-i VMM Interruption Vector Table (32 KiB) and 2-Wide Bundled Host<->Guest World Switch */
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
#define HS_PTA       0x140
#define HS_FPU       0x150

/* VtiGuestState offsets (must match hal/common/ia64_vti_guest.h) */
#define GS_R(n)       ((n) * 8)
#define GS_B(n)       (0x100 + (n) * 8)
#define GS_PR         0x140
#define GS_HOST_IPSR  0x148
#define GS_IIP        0x150
#define GS_IFS        0x158
#define GS_IFA        0x160
#define GS_ISR        0x168
#define GS_IIM        0x170
#define GS_ITIR       0x178
#define GS_IIPA       0x180
#define GS_IHA        0x188
#define GS_PFS        0x190
#define GS_UNAT       0x198
#define GS_CCV        0x1A0
#define GS_LC         0x1A8
#define GS_EC         0x1B0
#define GS_FPSR       0x1B8
#define GS_RSC        0x1C0
#define GS_BSP        0x1C8
#define GS_BSPSTORE   0x1D0
#define GS_RNAT       0x1D8
#define GS_NDIRTY     0x1E0
#define GS_K_BSP_END  0x1E8
#define GS_K_RNAT     0x1F0
#define GS_RSE_PA     0x1F8
#define GS_FPU_PA     0x200
#define GS_RR(n)      (0x208 + (n) * 8)
#define GS_KR(n)      (0x248 + (n) * 8)
#define GS_EXIT_VEC   0x288
#define GS_HOST_PA    0x290
#define GS_SHADOW_PTA 0x298

/* Dual-issue helper macros for paired 16-byte FPU spill/fill (2 M-ops per cycle on Itanium 2) */
.macro SPILL_FP_PAIR p0, p1, fa, fb
    stf.spill [\p0] = f\fa, 32
    stf.spill [\p1] = f\fb, 32
    ;;
.endm

.macro FILL_FP_PAIR p0, p1, fa, fb
    ldf.fill f\fa = [\p0], 32
    ldf.fill f\fb = [\p1], 32
    ;;
.endm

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
 * Lazy High-FPU Load/Save (f32..f127, 96 regs = 48 dual-issue pairs).
 * Host kernel is compiled with -mfixed-range=f32-f127, so these run ONCE per
 * Hypervisor::run() call rather than on every in-kernel VT-i exit!
 * ============================================================================ */
    .section .text, "ax"
    .align 16
    .global ia64_vti_fpu_hi_load
    .type ia64_vti_fpu_hi_load, @function
    .proc ia64_vti_fpu_hi_load
ia64_vti_fpu_hi_load:
    alloc r2 = ar.pfs, 1, 0, 0, 0
    rsm psr.dfh
    ;;
    srlz.d
    mov r14 = r32
    adds r15 = 16, r32
    ;;
    FILL_FP_PAIR r14, r15, 32, 33
    FILL_FP_PAIR r14, r15, 34, 35
    FILL_FP_PAIR r14, r15, 36, 37
    FILL_FP_PAIR r14, r15, 38, 39
    FILL_FP_PAIR r14, r15, 40, 41
    FILL_FP_PAIR r14, r15, 42, 43
    FILL_FP_PAIR r14, r15, 44, 45
    FILL_FP_PAIR r14, r15, 46, 47
    FILL_FP_PAIR r14, r15, 48, 49
    FILL_FP_PAIR r14, r15, 50, 51
    FILL_FP_PAIR r14, r15, 52, 53
    FILL_FP_PAIR r14, r15, 54, 55
    FILL_FP_PAIR r14, r15, 56, 57
    FILL_FP_PAIR r14, r15, 58, 59
    FILL_FP_PAIR r14, r15, 60, 61
    FILL_FP_PAIR r14, r15, 62, 63
    FILL_FP_PAIR r14, r15, 64, 65
    FILL_FP_PAIR r14, r15, 66, 67
    FILL_FP_PAIR r14, r15, 68, 69
    FILL_FP_PAIR r14, r15, 70, 71
    FILL_FP_PAIR r14, r15, 72, 73
    FILL_FP_PAIR r14, r15, 74, 75
    FILL_FP_PAIR r14, r15, 76, 77
    FILL_FP_PAIR r14, r15, 78, 79
    FILL_FP_PAIR r14, r15, 80, 81
    FILL_FP_PAIR r14, r15, 82, 83
    FILL_FP_PAIR r14, r15, 84, 85
    FILL_FP_PAIR r14, r15, 86, 87
    FILL_FP_PAIR r14, r15, 88, 89
    FILL_FP_PAIR r14, r15, 90, 91
    FILL_FP_PAIR r14, r15, 92, 93
    FILL_FP_PAIR r14, r15, 94, 95
    FILL_FP_PAIR r14, r15, 96, 97
    FILL_FP_PAIR r14, r15, 98, 99
    FILL_FP_PAIR r14, r15, 100, 101
    FILL_FP_PAIR r14, r15, 102, 103
    FILL_FP_PAIR r14, r15, 104, 105
    FILL_FP_PAIR r14, r15, 106, 107
    FILL_FP_PAIR r14, r15, 108, 109
    FILL_FP_PAIR r14, r15, 110, 111
    FILL_FP_PAIR r14, r15, 112, 113
    FILL_FP_PAIR r14, r15, 114, 115
    FILL_FP_PAIR r14, r15, 116, 117
    FILL_FP_PAIR r14, r15, 118, 119
    FILL_FP_PAIR r14, r15, 120, 121
    FILL_FP_PAIR r14, r15, 122, 123
    FILL_FP_PAIR r14, r15, 124, 125
    FILL_FP_PAIR r14, r15, 126, 127
    mov ar.pfs = r2
    br.ret.sptk.many b0
    ;;
    .endp ia64_vti_fpu_hi_load
    .size ia64_vti_fpu_hi_load, . - ia64_vti_fpu_hi_load

    .align 16
    .global ia64_vti_fpu_hi_save
    .type ia64_vti_fpu_hi_save, @function
    .proc ia64_vti_fpu_hi_save
ia64_vti_fpu_hi_save:
    alloc r2 = ar.pfs, 1, 0, 0, 0
    rsm psr.dfh
    ;;
    srlz.d
    mov r14 = r32
    adds r15 = 16, r32
    ;;
    SPILL_FP_PAIR r14, r15, 32, 33
    SPILL_FP_PAIR r14, r15, 34, 35
    SPILL_FP_PAIR r14, r15, 36, 37
    SPILL_FP_PAIR r14, r15, 38, 39
    SPILL_FP_PAIR r14, r15, 40, 41
    SPILL_FP_PAIR r14, r15, 42, 43
    SPILL_FP_PAIR r14, r15, 44, 45
    SPILL_FP_PAIR r14, r15, 46, 47
    SPILL_FP_PAIR r14, r15, 48, 49
    SPILL_FP_PAIR r14, r15, 50, 51
    SPILL_FP_PAIR r14, r15, 52, 53
    SPILL_FP_PAIR r14, r15, 54, 55
    SPILL_FP_PAIR r14, r15, 56, 57
    SPILL_FP_PAIR r14, r15, 58, 59
    SPILL_FP_PAIR r14, r15, 60, 61
    SPILL_FP_PAIR r14, r15, 62, 63
    SPILL_FP_PAIR r14, r15, 64, 65
    SPILL_FP_PAIR r14, r15, 66, 67
    SPILL_FP_PAIR r14, r15, 68, 69
    SPILL_FP_PAIR r14, r15, 70, 71
    SPILL_FP_PAIR r14, r15, 72, 73
    SPILL_FP_PAIR r14, r15, 74, 75
    SPILL_FP_PAIR r14, r15, 76, 77
    SPILL_FP_PAIR r14, r15, 78, 79
    SPILL_FP_PAIR r14, r15, 80, 81
    SPILL_FP_PAIR r14, r15, 82, 83
    SPILL_FP_PAIR r14, r15, 84, 85
    SPILL_FP_PAIR r14, r15, 86, 87
    SPILL_FP_PAIR r14, r15, 88, 89
    SPILL_FP_PAIR r14, r15, 90, 91
    SPILL_FP_PAIR r14, r15, 92, 93
    SPILL_FP_PAIR r14, r15, 94, 95
    SPILL_FP_PAIR r14, r15, 96, 97
    SPILL_FP_PAIR r14, r15, 98, 99
    SPILL_FP_PAIR r14, r15, 100, 101
    SPILL_FP_PAIR r14, r15, 102, 103
    SPILL_FP_PAIR r14, r15, 104, 105
    SPILL_FP_PAIR r14, r15, 106, 107
    SPILL_FP_PAIR r14, r15, 108, 109
    SPILL_FP_PAIR r14, r15, 110, 111
    SPILL_FP_PAIR r14, r15, 112, 113
    SPILL_FP_PAIR r14, r15, 114, 115
    SPILL_FP_PAIR r14, r15, 116, 117
    SPILL_FP_PAIR r14, r15, 118, 119
    SPILL_FP_PAIR r14, r15, 120, 121
    SPILL_FP_PAIR r14, r15, 122, 123
    SPILL_FP_PAIR r14, r15, 124, 125
    SPILL_FP_PAIR r14, r15, 126, 127
    mov ar.pfs = r2
    br.ret.sptk.many b0
    ;;
    .endp ia64_vti_fpu_hi_save
    .size ia64_vti_fpu_hi_save, . - ia64_vti_fpu_hi_save

/* ============================================================================
 * uint64_t ia64_vti_enter(VtiGuestState* guest, VtiHostState* host)
 *   r32 = VtiGuestState* (physical)
 *   r33 = VtiHostState*  (physical)
 * Returns the VT-i VMM IVT exit vector in r8.
 * Note: guest high FPU (f32..f127) is managed lazily by Hypervisor::run().
 * ============================================================================ */
    .align 16
    .global ia64_vti_enter
    .type ia64_vti_enter, @function
    .proc ia64_vti_enter
ia64_vti_enter:
    alloc r2 = ar.pfs, 2, 0, 0, 0
    mov r14 = r32               /* unbanked guest* */
    mov r15 = r33               /* unbanked host* */
    ;;
    /* Save host callee-saved registers 2-wide into VtiHostState (r15). */
    adds r16 = HS_GP, r15
    adds r17 = HS_R4, r15
    mov r18 = b0
    mov r19 = b1
    ;;
    st8 [r16] = r1, 16          /* HS_GP */
    st8 [r17] = r4, 16          /* HS_R4 */
    mov r20 = b2
    mov r21 = b3
    ;;
    st8 [r16] = r5, 16          /* HS_R5 */
    st8 [r17] = r6, 16          /* HS_R6 */
    mov r22 = b4
    mov r23 = b5
    ;;
    st8 [r16] = r7, 16          /* HS_R7 */
    st8 [r17] = r12, 16         /* HS_SP */
    mov r24 = pr
    mov r25 = ar.unat
    ;;
    st8 [r16] = r13, 16         /* HS_TP */
    st8 [r17] = r18, 16         /* HS_B(0) */
    mov r26 = ar.lc
    mov r27 = ar.ec
    ;;
    st8 [r16] = r19, 16         /* HS_B(1) */
    st8 [r17] = r20, 16         /* HS_B(2) */
    mov r28 = ar.fpsr
    ;;
    st8 [r16] = r21, 16         /* HS_B(3) */
    st8 [r17] = r22, 16         /* HS_B(4) */
    ;;
    st8 [r16] = r23, 16         /* HS_B(5) */
    st8 [r17] = r24, 16         /* HS_PR */
    ;;
    st8 [r16] = r2, 16          /* HS_PFS */
    st8 [r17] = r25, 16         /* HS_UNAT */
    ;;
    st8 [r16] = r26, 16         /* HS_LC */
    st8 [r17] = r27, 16         /* HS_EC */
    ;;
    st8 [r16] = r28, 16         /* HS_FPSR */
    /* Disable host interrupts/collection, ensure FP enabled, and flush host RSE cleanly. */
    rsm psr.i | psr.ic | psr.dfh | psr.dfl
    ;;
    srlz.d
    srlz.i
    mov r20 = ar.rsc
    ;;
    mov ar.rsc = r0
    ;;
    flushrs
    ;;
    mov r21 = ar.bsp
    mov r22 = ar.bspstore
    mov r23 = ar.rnat
    mov r24 = cr.iva
    ;;
    st8 [r17] = r20, 16         /* HS_RSC */
    st8 [r16] = r21, 16         /* HS_BSP */
    mov r25 = cr.pta
    ;;
    st8 [r17] = r22, 16         /* HS_BSPSTORE */
    st8 [r16] = r23, 16         /* HS_RNAT */
    ;;
    st8 [r17] = r24             /* HS_IVA */
    adds r16 = HS_PTA, r15
    ;;
    st8 [r16] = r25             /* HS_PTA */
    adds r16 = HS_RR(0), r15
    adds r17 = HS_RR(1), r15
    mov r18 = r0
    mov r19 = 1
    ;;
    shl r19 = r19, 61
    ;;
    /* Save host rr[0..7] in pairs. */
    .irp idx, 0,2,4,6
    mov r20 = rr[r18]
    add r18 = r18, r19
    ;;
    mov r21 = rr[r18]
    add r18 = r18, r19
    ;;
    st8 [r16] = r20, 16
    st8 [r17] = r21, 16
    ;;
    .endr

    /* Save host ar.k0..ar.k7 in pairs. */
    adds r16 = HS_KR(0), r15
    adds r17 = HS_KR(1), r15
    mov r20 = ar.k0
    mov r21 = ar.k1
    ;;
    st8 [r16] = r20, 16
    st8 [r17] = r21, 16
    mov r22 = ar.k2
    mov r23 = ar.k3
    ;;
    st8 [r16] = r22, 16
    st8 [r17] = r23, 16
    mov r24 = ar.k4
    mov r25 = ar.k5
    ;;
    st8 [r16] = r24, 16
    st8 [r17] = r25, 16
    mov r26 = ar.k6
    mov r27 = ar.k7
    ;;
    st8 [r16] = r26
    st8 [r17] = r27
    /* Save host callee-saved FP registers f2..f5, f16..f31 (10 pairs) into HS_FPU (0x150). */
    adds r16 = HS_FPU, r15
    adds r17 = HS_FPU + 16, r15
    ;;
    SPILL_FP_PAIR r16, r17, 2, 3
    SPILL_FP_PAIR r16, r17, 4, 5
    SPILL_FP_PAIR r16, r17, 16, 17
    SPILL_FP_PAIR r16, r17, 18, 19
    SPILL_FP_PAIR r16, r17, 20, 21
    SPILL_FP_PAIR r16, r17, 22, 23
    SPILL_FP_PAIR r16, r17, 24, 25
    SPILL_FP_PAIR r16, r17, 26, 27
    SPILL_FP_PAIR r16, r17, 28, 29
    SPILL_FP_PAIR r16, r17, 30, 31

    /* Switch to bank 0; record g_vti_active_guest[cpu] = guest* (r14). */
    bsw.0
    ;;
    mov r20 = r14               /* bank-0 r20 = VtiGuestState* */
    mov r31 = cr.lid
    adds r21 = GS_RR(0), r14
    mov r22 = r0
    ;;
    extr.u r31 = r31, 24, 4     /* cpu_id */
    mov r23 = 1
    movl r28 = g_vti_active_guest
    ;;
    shl r27 = r31, 3
    shl r23 = r23, 61
    ;;
    add r28 = r28, r27
    ;;
    st8 [r28] = r20
    ;;

    /* Load guest shadow rr[0..7] into hardware rr[0..7]; single srlz.d after all 8 distinct RRs. */
    .irp idx, 0,1,2,3,4,5,6,7
    ld8 r24 = [r21], 8
    ;;
    mov rr[r22] = r24
    add r22 = r22, r23
    ;;
    .endr
    srlz.d
    ;;

    /* Load guest shadow cr.pta (hardware shadow VHPT, or 0 if disabled). */
    adds r21 = GS_SHADOW_PTA, r20
    ;;
    ld8 r24 = [r21]
    ;;
    mov cr.pta = r24
    ;;
    srlz.d
    srlz.i
    ;;

    /* Load guest ar.k0..ar.k7 in pairs. */
    adds r21 = GS_KR(0), r20
    adds r22 = GS_KR(1), r20
    ;;
    ld8 r24 = [r21], 16
    ld8 r25 = [r22], 16
    ;;
    mov ar.k0 = r24
    mov ar.k1 = r25
    ld8 r26 = [r21], 16
    ld8 r27 = [r22], 16
    ;;
    mov ar.k2 = r26
    mov ar.k3 = r27
    ld8 r24 = [r21], 16
    ld8 r25 = [r22], 16
    ;;
    mov ar.k4 = r24
    mov ar.k5 = r25
    ld8 r26 = [r21], 16
    ld8 r27 = [r22], 16
    ;;
    mov ar.k6 = r26
    mov ar.k7 = r27
    /* Discard host RSE clean frames and load guest dirty RSE partition. */
    mov ar.rsc = r0
    ;;
    loadrs
    adds r21 = GS_NDIRTY, r20
    adds r22 = GS_K_BSP_END, r20
    ;;
    ld8 r27 = [r21], 16         /* ndirty */
    ld8 r28 = [r22]             /* k_bsp_end */
    ;;
    ld8 r29 = [r21]             /* k_rnat */
    cmp.ne p6, p7 = r0, r27
    ;;
(p7) br.cond.dpnt.few 1f
    ;;
    mov ar.bspstore = r28
    shl r30 = r27, 16
    ;;
    mov ar.rnat = r29
    mov ar.rsc = r30
    ;;
    loadrs
    ;;
    mov ar.rsc = r0
    ;;
1:
    /* Rebase ar.bspstore to guest bspstore and restore guest rnat & rsc. */
    adds r21 = GS_RSC, r20
    adds r22 = GS_BSPSTORE, r20
    ;;
    ld8 r23 = [r21]             /* rsc */
    ld8 r25 = [r22], 8          /* bspstore */
    ;;
    ld8 r26 = [r22]             /* rnat */
    mov ar.bspstore = r25
    ;;
    mov ar.rnat = r26
    mov ar.rsc = r23
    /* Load guest cr.ipsr, cr.iip, cr.ifs and ARs 2-wide. */
    adds r21 = GS_HOST_IPSR, r20
    adds r22 = GS_IIP, r20
    ;;
    ld8 r24 = [r21], 16         /* host_ipsr */
    ld8 r25 = [r22], 16         /* iip */
    ;;
    mov cr.ipsr = r24
    mov cr.iip = r25
    ld8 r26 = [r21]             /* ifs */
    adds r21 = GS_PFS, r20
    adds r22 = GS_UNAT, r20
    ;;
    mov cr.ifs = r26
    ld8 r24 = [r21], 16         /* pfs */
    ld8 r25 = [r22], 16         /* unat */
    ;;
    mov ar.pfs = r24
    mov ar.unat = r25
    ld8 r26 = [r21], 16         /* ccv */
    ld8 r27 = [r22], 16         /* lc */
    ;;
    mov ar.ccv = r26
    mov ar.lc = r27
    ld8 r24 = [r21]             /* ec */
    ld8 r25 = [r22]             /* fpsr */
    ;;
    mov ar.ec = r24
    mov ar.fpsr = r25
    /* Load guest branch registers b0..b7 in pairs. */
    adds r21 = GS_B(0), r20
    adds r22 = GS_B(1), r20
    ;;
    ld8 r24 = [r21], 16
    ld8 r25 = [r22], 16
    ;;
    mov b0 = r24
    mov b1 = r25
    ld8 r26 = [r21], 16
    ld8 r27 = [r22], 16
    ;;
    mov b2 = r26
    mov b3 = r27
    ld8 r24 = [r21], 16
    ld8 r25 = [r22], 16
    ;;
    mov b4 = r24
    mov b5 = r25
    ld8 r26 = [r21]
    ld8 r27 = [r22]
    ;;
    mov b6 = r26
    mov b7 = r27

    /* Load guest low FPU registers f2..f31 (15 pairs) from guest->fpu_pa.
     * High FPU (f32..f127) stays live in hardware across in-kernel exits! */
    adds r28 = GS_FPU_PA, r20
    ;;
    ld8 r28 = [r28]
    ;;
    cmp.eq p6, p7 = r0, r28
    adds r29 = 16, r28
    ;;
(p6) br.cond.dpnt.few 2f
    ;;
    FILL_FP_PAIR r28, r29, 2, 3
    FILL_FP_PAIR r28, r29, 4, 5
    FILL_FP_PAIR r28, r29, 6, 7
    FILL_FP_PAIR r28, r29, 8, 9
    FILL_FP_PAIR r28, r29, 10, 11
    FILL_FP_PAIR r28, r29, 12, 13
    FILL_FP_PAIR r28, r29, 14, 15
    FILL_FP_PAIR r28, r29, 16, 17
    FILL_FP_PAIR r28, r29, 18, 19
    FILL_FP_PAIR r28, r29, 20, 21
    FILL_FP_PAIR r28, r29, 22, 23
    FILL_FP_PAIR r28, r29, 24, 25
    FILL_FP_PAIR r28, r29, 26, 27
    FILL_FP_PAIR r28, r29, 28, 29
    FILL_FP_PAIR r28, r29, 30, 31
2:
    /* Load guest predicates & set up pointers for bank-1 r16..r31. */
    adds r21 = GS_PR, r20
    adds r14 = GS_R(16), r20
    adds r15 = GS_R(17), r20
    ;;
    ld8 r22 = [r21]
    ;;
    mov pr = r22, -1
    bsw.1
    ;;
    /* Load guest bank-1 r16..r31 2-wide using unbanked r14/r15. */
    ld8 r16 = [r14], 16
    ld8 r17 = [r15], 16
    ;;
    ld8 r18 = [r14], 16
    ld8 r19 = [r15], 16
    ;;
    ld8 r20 = [r14], 16
    ld8 r21 = [r15], 16
    ;;
    ld8 r22 = [r14], 16
    ld8 r23 = [r15], 16
    ;;
    ld8 r24 = [r14], 16
    ld8 r25 = [r15], 16
    ;;
    ld8 r26 = [r14], 16
    ld8 r27 = [r15], 16
    ;;
    ld8 r28 = [r14], 16
    ld8 r29 = [r15], 16
    ;;
    ld8 r30 = [r14]
    ld8 r31 = [r15]
    ;;
    bsw.0
    ;;
    /* Load guest unbanked r1..r15 2-wide using bank-0 r21/r22. */
    adds r21 = GS_R(1), r20
    adds r22 = GS_R(2), r20
    ;;
    ld8 r1 = [r21], 16
    ld8 r2 = [r22], 16
    ;;
    ld8 r3 = [r21], 16
    ld8 r4 = [r22], 16
    ;;
    ld8 r5 = [r21], 16
    ld8 r6 = [r22], 16
    ;;
    ld8 r7 = [r21], 16
    ld8 r8 = [r22], 16
    ;;
    ld8 r9 = [r21], 16
    ld8 r10 = [r22], 16
    ;;
    ld8 r11 = [r21], 16
    ld8 r12 = [r22], 16
    ;;
    ld8 r13 = [r21], 16
    ld8 r14 = [r22]
    ;;
    ld8 r15 = [r21]
    ;;
    /* Enter native VT-i guest execution (PSR.vm = 1, PSR.bn = 1)! */
    rfi
    ;;
    .endp ia64_vti_enter
    .size ia64_vti_enter, . - ia64_vti_enter

/* ============================================================================
 * VT-i Exit Common Handler (reached from ia64_vmm_ivt with PSR.vm=0, PSR.bn=0, r16=vec)
 * Saves complete guest state (except lazy f32..f127) into g_vti_active_guest[cpu],
 * restores VtiHostState 2-wide, and returns exit_vec in r8 to ia64_vti_enter's caller!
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
    mov r23 = cr.ifa
    ;;
    mov r24 = cr.isr
    mov r25 = cr.iim
    mov r26 = cr.itir
    mov r27 = cr.iipa
    ;;
    mov r28 = cr.iha
    movl r29 = ia64_vti_exit_phys
    ;;
    /* Enter physical mode (IT=0, DT=0, RT=0, IC=0, I=0, CPL=0, BN=0, VM=0) via rfi. */
    mov cr.ipsr = r0
    mov cr.iip = r29
    mov cr.ifs = r0
    ;;
    rfi
    ;;

ia64_vti_exit_phys:
    mov r31 = cr.lid
    movl r30 = g_vti_active_guest
    ;;
    extr.u r31 = r31, 24, 4
    ;;
    shl r29 = r31, 3
    ;;
    add r30 = r30, r29
    ;;
    ld8 r20 = [r30]             /* bank-0 r20 = VtiGuestState* */
    ;;
    st8 [r30] = r0              /* clear active guest on this CPU */
    adds r21 = GS_R(1), r20
    adds r29 = GS_R(2), r20
    ;;
    /* Save guest unbanked r1..r15 2-wide using bank-0 r21/r29. */
    st8 [r21] = r1, 16
    st8 [r29] = r2, 16
    ;;
    st8 [r21] = r3, 16
    st8 [r29] = r4, 16
    ;;
    st8 [r21] = r5, 16
    st8 [r29] = r6, 16
    ;;
    st8 [r21] = r7, 16
    st8 [r29] = r8, 16
    ;;
    st8 [r21] = r9, 16
    st8 [r29] = r10, 16
    ;;
    st8 [r21] = r11, 16
    st8 [r29] = r12, 16
    ;;
    st8 [r21] = r13, 16
    st8 [r29] = r14
    ;;
    st8 [r21] = r15
    /* Save guest bank-1 r16..r31 2-wide using unbanked r14/r15. */
    adds r14 = GS_R(16), r20
    adds r15 = GS_R(17), r20
    ;;
    bsw.1
    ;;
    st8 [r14] = r16, 16
    st8 [r15] = r17, 16
    ;;
    st8 [r14] = r18, 16
    st8 [r15] = r19, 16
    ;;
    st8 [r14] = r20, 16
    st8 [r15] = r21, 16
    ;;
    st8 [r14] = r22, 16
    st8 [r15] = r23, 16
    ;;
    st8 [r14] = r24, 16
    st8 [r15] = r25, 16
    ;;
    st8 [r14] = r26, 16
    st8 [r15] = r27, 16
    ;;
    st8 [r14] = r28, 16
    st8 [r15] = r29, 16
    ;;
    st8 [r14] = r30
    st8 [r15] = r31
    ;;
    bsw.0
    ;;
    /* Save guest branch registers b0..b7 2-wide. */
    adds r21 = GS_B(0), r20
    adds r29 = GS_B(1), r20
    mov r30 = b0
    mov r31 = b1
    ;;
    st8 [r21] = r30, 16
    st8 [r29] = r31, 16
    mov r30 = b2
    mov r31 = b3
    ;;
    st8 [r21] = r30, 16
    st8 [r29] = r31, 16
    mov r30 = b4
    mov r31 = b5
    ;;
    st8 [r21] = r30, 16
    st8 [r29] = r31, 16
    mov r30 = b6
    mov r31 = b7
    ;;
    st8 [r21] = r30, 16
    st8 [r29] = r31, 16
    ;;
    /* Save pr (r17) and captured interruption CRs (r18,r19,r22..r28) 2-wide. */
    st8 [r21] = r17, 16         /* GS_PR */
    st8 [r29] = r18, 16         /* GS_HOST_IPSR */
    ;;
    st8 [r21] = r19, 16         /* GS_IIP */
    st8 [r29] = r22, 16         /* GS_IFS */
    ;;
    st8 [r21] = r23, 16         /* GS_IFA */
    st8 [r29] = r24, 16         /* GS_ISR */
    ;;
    st8 [r21] = r25, 16         /* GS_IIM */
    st8 [r29] = r26, 16         /* GS_ITIR */
    mov r30 = ar.pfs
    mov r31 = ar.unat
    ;;
    st8 [r21] = r27, 16         /* GS_IIPA */
    st8 [r29] = r28, 16         /* GS_IHA */
    mov r18 = ar.ccv
    mov r19 = ar.lc
    ;;
    st8 [r21] = r30, 16         /* GS_PFS */
    st8 [r29] = r31, 16         /* GS_UNAT */
    mov r22 = ar.ec
    mov r23 = ar.fpsr
    ;;
    st8 [r21] = r18, 16         /* GS_CCV */
    st8 [r29] = r19, 16         /* GS_LC */
    ;;
    st8 [r21] = r22, 16         /* GS_EC */
    st8 [r29] = r23, 16         /* GS_FPSR */
    /* Save guest RSE state & flush dirty stacked regs into guest->rse_buf_pa. */
    mov r23 = ar.rsc
    ;;
    mov ar.rsc = r0
    ;;
    mov r24 = ar.bsp
    mov r25 = ar.bspstore
    mov r26 = ar.rnat
    adds r28 = GS_RSE_PA, r20
    ;;
    sub r27 = r24, r25          /* ndirty */
    st8 [r21] = r23, 16         /* GS_RSC */
    st8 [r29] = r24, 16         /* GS_BSP */
    ld8 r28 = [r28]             /* rse_buf_pa */
    ;;
    st8 [r21] = r25, 16         /* GS_BSPSTORE */
    st8 [r29] = r26, 16         /* GS_RNAT */
    mov r30 = 0x1F8
    ;;
    st8 [r21] = r27, 16         /* GS_NDIRTY */
    and r30 = r30, r25
    ;;
    add r28 = r28, r30
    ;;
    mov ar.bspstore = r28
    ;;
    flushrs
    ;;
    mov r24 = ar.bspstore       /* k_bsp_end */
    mov r25 = ar.rnat           /* k_rnat */
    ;;
    st8 [r29] = r24             /* GS_K_BSP_END */
    st8 [r21] = r25             /* GS_K_RNAT */
    /* Save guest ar.k0..ar.k7 in pairs, exit_vec, and load host_pa -> unbanked r15. */
    adds r21 = GS_KR(0), r20
    adds r29 = GS_KR(1), r20
    mov r24 = ar.k0
    mov r25 = ar.k1
    ;;
    st8 [r21] = r24, 16
    st8 [r29] = r25, 16
    mov r26 = ar.k2
    mov r27 = ar.k3
    ;;
    st8 [r21] = r26, 16
    st8 [r29] = r27, 16
    mov r24 = ar.k4
    mov r25 = ar.k5
    ;;
    st8 [r21] = r24, 16
    st8 [r29] = r25, 16
    mov r26 = ar.k6
    mov r27 = ar.k7
    ;;
    st8 [r21] = r26, 16
    st8 [r29] = r27, 16
    mov r8 = r16                /* return exit_vec in unbanked r8 */
    ;;
    st8 [r21] = r16             /* GS_EXIT_VEC */
    ld8 r15 = [r29]             /* GS_HOST_PA -> unbanked r15 = VtiHostState* */
    adds r28 = GS_FPU_PA, r20
    ;;
    /* Save guest low FPU f2..f31 (15 pairs) into guest->fpu_pa.
     * High FPU (f32..f127) stays live in hardware until Hypervisor::run() exits! */
    ld8 r28 = [r28]
    ;;
    cmp.eq p6, p7 = r0, r28
    adds r29 = 16, r28
    ;;
(p6) br.cond.dpnt.few 3f
    ;;
    SPILL_FP_PAIR r28, r29, 2, 3
    SPILL_FP_PAIR r28, r29, 4, 5
    SPILL_FP_PAIR r28, r29, 6, 7
    SPILL_FP_PAIR r28, r29, 8, 9
    SPILL_FP_PAIR r28, r29, 10, 11
    SPILL_FP_PAIR r28, r29, 12, 13
    SPILL_FP_PAIR r28, r29, 14, 15
    SPILL_FP_PAIR r28, r29, 16, 17
    SPILL_FP_PAIR r28, r29, 18, 19
    SPILL_FP_PAIR r28, r29, 20, 21
    SPILL_FP_PAIR r28, r29, 22, 23
    SPILL_FP_PAIR r28, r29, 24, 25
    SPILL_FP_PAIR r28, r29, 26, 27
    SPILL_FP_PAIR r28, r29, 28, 29
    SPILL_FP_PAIR r28, r29, 30, 31
3:
    /* Restore host rr[0..7], cr.pta, ar.k0..k7, cr.iva, and host RSE state from VtiHostState (r15). */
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
    .endr
    srlz.d
    ;;
    adds r21 = HS_PTA, r15
    ;;
    ld8 r24 = [r21]
    ;;
    mov cr.pta = r24
    ;;
    srlz.d
    srlz.i
    adds r21 = HS_KR(0), r15
    adds r22 = HS_KR(1), r15
    ;;
    ld8 r24 = [r21], 16
    ld8 r25 = [r22], 16
    ;;
    mov ar.k0 = r24
    mov ar.k1 = r25
    ld8 r26 = [r21], 16
    ld8 r27 = [r22], 16
    ;;
    mov ar.k2 = r26
    mov ar.k3 = r27
    ld8 r24 = [r21], 16
    ld8 r25 = [r22], 16
    ;;
    mov ar.k4 = r24
    mov ar.k5 = r25
    ld8 r26 = [r21]
    ld8 r27 = [r22]
    ;;
    mov ar.k6 = r26
    mov ar.k7 = r27
    adds r21 = HS_RSC, r15
    adds r22 = HS_BSP, r15
    ;;
    ld8 r23 = [r21], 16         /* HS_RSC */
    ld8 r24 = [r22], 16         /* HS_BSP */
    ;;
    ld8 r26 = [r22]             /* HS_RNAT */
    adds r21 = HS_IVA, r15
    ;;
    ld8 r27 = [r21]             /* HS_IVA */
    mov ar.rsc = r0
    ;;
    mov cr.iva = r27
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
    /* Restore host callee-saved FP registers f2..f5, f16..f31 (10 pairs) from HS_FPU (0x150). */
    adds r16 = HS_FPU, r15
    adds r17 = HS_FPU + 16, r15
    ;;
    FILL_FP_PAIR r16, r17, 2, 3
    FILL_FP_PAIR r16, r17, 4, 5
    FILL_FP_PAIR r16, r17, 16, 17
    FILL_FP_PAIR r16, r17, 18, 19
    FILL_FP_PAIR r16, r17, 20, 21
    FILL_FP_PAIR r16, r17, 22, 23
    FILL_FP_PAIR r16, r17, 24, 25
    FILL_FP_PAIR r16, r17, 26, 27
    FILL_FP_PAIR r16, r17, 28, 29
    FILL_FP_PAIR r16, r17, 30, 31

    /* Restore host callee-saved registers 2-wide and return exit_vec (r8) to caller of ia64_vti_enter. */
    adds r16 = HS_GP, r15
    adds r17 = HS_R4, r15
    ;;
    ld8 r1 = [r16], 16          /* HS_GP */
    ld8 r4 = [r17], 16          /* HS_R4 */
    ;;
    ld8 r5 = [r16], 16          /* HS_R5 */
    ld8 r6 = [r17], 16          /* HS_R6 */
    ;;
    ld8 r7 = [r16], 16          /* HS_R7 */
    ld8 r12 = [r17], 16         /* HS_SP */
    ;;
    ld8 r13 = [r16], 16         /* HS_TP */
    ld8 r18 = [r17], 16         /* HS_B(0) */
    ;;
    mov b0 = r18
    ld8 r19 = [r16], 16         /* HS_B(1) */
    ld8 r20 = [r17], 16         /* HS_B(2) */
    ;;
    mov b1 = r19
    mov b2 = r20
    ld8 r21 = [r16], 16         /* HS_B(3) */
    ld8 r22 = [r17], 16         /* HS_B(4) */
    ;;
    mov b3 = r21
    mov b4 = r22
    ld8 r23 = [r16], 16         /* HS_B(5) */
    ld8 r24 = [r17], 16         /* HS_PR */
    ;;
    mov b5 = r23
    mov pr = r24, -1
    ld8 r25 = [r16], 16         /* HS_PFS */
    ld8 r26 = [r17], 16         /* HS_UNAT */
    ;;
    mov ar.pfs = r25
    mov ar.unat = r26
    ld8 r27 = [r16], 16         /* HS_LC */
    ld8 r28 = [r17], 16         /* HS_EC */
    ;;
    mov ar.lc = r27
    mov ar.ec = r28
    ld8 r29 = [r16]             /* HS_FPSR */
    ;;
    mov ar.fpsr = r29
    br.ret.sptk.many b0
    ;;
    .endp ia64_vti_exit_common
    .size ia64_vti_exit_common, . - ia64_vti_exit_common

    .section .bss
    .align 8
    .global g_vti_active_guest
g_vti_active_guest:
    .skip 16 * 8
