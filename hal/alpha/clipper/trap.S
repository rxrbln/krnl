/* DEC Alpha OSF/1 PALcode trap/syscall entry and user-mode return */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * OSF/1 PALcode pushes a 48-byte hardware frame on kernel $sp before entering
 * any ent* vector:
 *   0($sp)  = ps (bit 3: 0=kernel, 8=user; bits 2:0: IPL)
 *   8($sp)  = pc
 *   16($sp) = saved $gp
 *   24($sp) = saved $16 (a0)
 *   32($sp) = saved $17 (a1)
 *   40($sp) = saved $18 (a2)
 *
 * Our TrapFrame64 layout (304 bytes = 38 * 8, fits in TaskContext::storage[320]):
 *   0..240  (r[0..30]): GPRs $0..$30 (r[29]=saved gp, r[30]=usp/ksp)
 *   248     ps
 *   256     pc
 *   264     unique (TLS register via rdunique/wrunique)
 *   272     trap_kind (0=int, 1=arith, 2=mm, 3=if, 4=una, 5=sys)
 *   280     arg0 (entry $16)
 *   288     arg1 (entry $17)
 *   296     arg2 (entry $18)
 */

    .text
    .set noat

.macro SAVE_TRAP kind
    lda     $sp, -304($sp)
    stq     $0,   0($sp)
    stq     $1,   8($sp)
    stq     $2,  16($sp)
    stq     $3,  24($sp)
    stq     $4,  32($sp)
    stq     $5,  40($sp)
    stq     $6,  48($sp)
    stq     $7,  56($sp)
    stq     $8,  64($sp)
    stq     $9,  72($sp)
    stq     $10, 80($sp)
    stq     $11, 88($sp)
    stq     $12, 96($sp)
    stq     $13, 104($sp)
    stq     $14, 112($sp)
    stq     $15, 120($sp)
    /* Save PAL entry arguments ($16, $17, $18) in arg0..arg2 before loading saved a0..a2. */
    stq     $16, 280($sp)
    stq     $17, 288($sp)
    stq     $18, 296($sp)
    stq     $19, 152($sp)
    stq     $20, 160($sp)
    stq     $21, 168($sp)
    stq     $22, 176($sp)
    stq     $23, 184($sp)
    stq     $24, 192($sp)
    stq     $25, 200($sp)
    stq     $26, 208($sp)
    stq     $27, 216($sp)
    stq     $28, 224($sp)

    /* Copy PAL hardware frame (at 304($sp)..344($sp)) into TrapFrame64. */
    ldq     $1, 304($sp)    /* ps */
    ldq     $2, 312($sp)    /* pc */
    ldq     $3, 320($sp)    /* saved gp */
    ldq     $4, 328($sp)    /* saved a0 ($16) */
    ldq     $5, 336($sp)    /* saved a1 ($17) */
    ldq     $6, 344($sp)    /* saved a2 ($18) */
    stq     $1, 248($sp)
    stq     $2, 256($sp)
    stq     $3, 232($sp)    /* r[29] = gp */
    stq     $4, 128($sp)    /* r[16] = a0 */
    stq     $5, 136($sp)    /* r[17] = a1 */
    stq     $6, 144($sp)    /* r[18] = a2 */

    /* Save user stack pointer (rdusp) and TLS (rdunique). */
    call_pal 0x3a           /* rdusp -> $0 */
    stq     $0, 240($sp)    /* r[30] = usp */
    call_pal 0x9e           /* rdunique -> $0 */
    stq     $0, 264($sp)    /* unique */

    lda     $1, \kind($31)
    stq     $1, 272($sp)    /* trap_kind */

    /* Mask all interrupts (IPL = 7) while inside kernel trap/syscall handler. */
    lda     $16, 7($31)
    call_pal 0x35           /* swpipl 7 */

    mov     $sp, $16
    br      $27, 1f
    .align 3
    .quad   hal_trap_dispatch
1:
    lda     $27, 7($27)
    bic     $27, 7, $27
    ldq     $27, 0($27)
    jsr     $26, ($27), 0
    br      $31, alpha_trap_return
.endm

    .align 4
    .globl alpha_entInt
alpha_entInt:
    SAVE_TRAP 0

    .align 4
    .globl alpha_entArith
alpha_entArith:
    SAVE_TRAP 1

    .align 4
    .globl alpha_entMM
alpha_entMM:
    SAVE_TRAP 2

    .align 4
    .globl alpha_entIF
alpha_entIF:
    SAVE_TRAP 3

    .align 4
    .globl alpha_entUna
alpha_entUna:
    SAVE_TRAP 4

    .align 4
    .globl alpha_entSys
alpha_entSys:
    SAVE_TRAP 5

    .align 4
    .globl alpha_trap_return
alpha_trap_return:
    /* Write back USP and unique (TLS) if returning to user mode (ps & 8). */
    ldq     $1, 248($sp)
    and     $1, 8, $2
    beq     $2, 1f
    ldq     $16, 240($sp)
    call_pal 0x38           /* wrusp */
    ldq     $16, 264($sp)
    call_pal 0x9f           /* wrunique */
1:
    /* Update 48-byte PAL return frame at 304($sp)..344($sp). */
    ldq     $1, 248($sp)    /* ps */
    ldq     $2, 256($sp)    /* pc */
    ldq     $3, 232($sp)    /* gp */
    ldq     $4, 128($sp)    /* a0 */
    ldq     $5, 136($sp)    /* a1 */
    ldq     $6, 144($sp)    /* a2 */
    stq     $1, 304($sp)
    stq     $2, 312($sp)
    stq     $3, 320($sp)
    stq     $4, 328($sp)
    stq     $5, 336($sp)
    stq     $6, 344($sp)

    ldq     $0,   0($sp)
    ldq     $1,   8($sp)
    ldq     $2,  16($sp)
    ldq     $3,  24($sp)
    ldq     $4,  32($sp)
    ldq     $5,  40($sp)
    ldq     $6,  48($sp)
    ldq     $7,  56($sp)
    ldq     $8,  64($sp)
    ldq     $9,  72($sp)
    ldq     $10, 80($sp)
    ldq     $11, 88($sp)
    ldq     $12, 96($sp)
    ldq     $13, 104($sp)
    ldq     $14, 112($sp)
    ldq     $15, 120($sp)
    ldq     $19, 152($sp)
    ldq     $20, 160($sp)
    ldq     $21, 168($sp)
    ldq     $22, 176($sp)
    ldq     $23, 184($sp)
    ldq     $24, 192($sp)
    ldq     $25, 200($sp)
    ldq     $26, 208($sp)
    ldq     $27, 216($sp)
    ldq     $28, 224($sp)
    lda     $sp, 304($sp)
    call_pal 0x3f           /* rti */

/* [[noreturn]] void hal_enter_user_mode_asm(const TrapFrame64* frame) */
    .align 4
    .globl hal_enter_user_mode_asm
    .type hal_enter_user_mode_asm, @function
hal_enter_user_mode_asm:
    mov     $16, $1
    /* Reset kernel stack to top and reserve 48-byte PAL rti frame. */
    br      $2, 1f
    .align 3
    .quad   _stack_top
1:
    lda     $2, 7($2)
    bic     $2, 7, $2
    ldq     $sp, 0($2)
    lda     $sp, -48($sp)
    stq     $1, 0($sp)      /* the PALcode calls may change $1 */
    ldq     $16, 240($1)
    call_pal 0x38           /* wrusp */
    ldq     $1, 0($sp)
    ldq     $16, 264($1)
    call_pal 0x9f           /* wrunique */
    ldq     $1, 0($sp)

    ldq     $2, 248($1)     /* ps (8 = user mode, IPL 0) */
    ldq     $3, 256($1)     /* pc */
    ldq     $4, 232($1)     /* gp */
    ldq     $5, 128($1)     /* a0 */
    ldq     $6, 136($1)     /* a1 */
    ldq     $7, 144($1)     /* a2 */
    stq     $2,  0($sp)
    stq     $3,  8($sp)
    stq     $4, 16($sp)
    stq     $5, 24($sp)
    stq     $6, 32($sp)
    stq     $7, 40($sp)

    ldq     $0,   0($1)
    ldq     $2,  16($1)
    ldq     $3,  24($1)
    ldq     $4,  32($1)
    ldq     $5,  40($1)
    ldq     $6,  48($1)
    ldq     $7,  56($1)
    ldq     $8,  64($1)
    ldq     $9,  72($1)
    ldq     $10, 80($1)
    ldq     $11, 88($1)
    ldq     $12, 96($1)
    ldq     $13, 104($1)
    ldq     $14, 112($1)
    ldq     $15, 120($1)
    ldq     $19, 152($1)
    ldq     $20, 160($1)
    ldq     $21, 168($1)
    ldq     $22, 176($1)
    ldq     $23, 184($1)
    ldq     $24, 192($1)
    ldq     $25, 200($1)
    ldq     $26, 208($1)
    ldq     $27, 216($1)
    ldq     $28, 224($1)
    ldq     $1,   8($1)
    call_pal 0x3f           /* rti */

/* FPU context save/restore (f0..f30 + fpcr = 32 * 8 = 256 bytes). */
    .align 4
    .globl alpha_fpu_save
    .type alpha_fpu_save, @function
alpha_fpu_save:
    stt     $f0,    0($16)
    stt     $f1,    8($16)
    stt     $f2,   16($16)
    stt     $f3,   24($16)
    stt     $f4,   32($16)
    stt     $f5,   40($16)
    stt     $f6,   48($16)
    stt     $f7,   56($16)
    stt     $f8,   64($16)
    stt     $f9,   72($16)
    stt     $f10,  80($16)
    stt     $f11,  88($16)
    stt     $f12,  96($16)
    stt     $f13, 104($16)
    stt     $f14, 112($16)
    stt     $f15, 120($16)
    stt     $f16, 128($16)
    stt     $f17, 136($16)
    stt     $f18, 144($16)
    stt     $f19, 152($16)
    stt     $f20, 160($16)
    stt     $f21, 168($16)
    stt     $f22, 176($16)
    stt     $f23, 184($16)
    stt     $f24, 192($16)
    stt     $f25, 200($16)
    stt     $f26, 208($16)
    stt     $f27, 216($16)
    stt     $f28, 224($16)
    stt     $f29, 232($16)
    stt     $f30, 240($16)
    mf_fpcr $f0
    stt     $f0,  248($16)
    ldt     $f0,    0($16)
    ret     $31, ($26), 1

    .align 4
    .globl alpha_fpu_load
    .type alpha_fpu_load, @function
alpha_fpu_load:
    ldt     $f0,  248($16)
    mt_fpcr $f0
    ldt     $f0,    0($16)
    ldt     $f1,    8($16)
    ldt     $f2,   16($16)
    ldt     $f3,   24($16)
    ldt     $f4,   32($16)
    ldt     $f5,   40($16)
    ldt     $f6,   48($16)
    ldt     $f7,   56($16)
    ldt     $f8,   64($16)
    ldt     $f9,   72($16)
    ldt     $f10,  80($16)
    ldt     $f11,  88($16)
    ldt     $f12,  96($16)
    ldt     $f13, 104($16)
    ldt     $f14, 112($16)
    ldt     $f15, 120($16)
    ldt     $f16, 128($16)
    ldt     $f17, 136($16)
    ldt     $f18, 144($16)
    ldt     $f19, 152($16)
    ldt     $f20, 160($16)
    ldt     $f21, 168($16)
    ldt     $f22, 176($16)
    ldt     $f23, 184($16)
    ldt     $f24, 192($16)
    ldt     $f25, 200($16)
    ldt     $f26, 208($16)
    ldt     $f27, 216($16)
    ldt     $f28, 224($16)
    ldt     $f29, 232($16)
    ldt     $f30, 240($16)
    ret     $31, ($26), 1
