// setjmp and longjmp: the registers that a function has to keep, of every ABI we build for
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// The thread pointer is not kept: a jump stays in its thread. The size of jmp_buf is in libc/setjmp.h.

#if defined(__bfin__)
#define setjmp _setjmp
#define longjmp _longjmp
#endif

.section .text.setjmp, "ax", %progbits
.globl setjmp
.globl longjmp
.type setjmp, %function
.type longjmp, %function
.balign 16

#if defined(__x86_64__)

setjmp:
    movq %rbx, 0(%rdi)
    movq %rbp, 8(%rdi)
    movq %r12, 16(%rdi)
    movq %r13, 24(%rdi)
    movq %r14, 32(%rdi)
    movq %r15, 40(%rdi)
    leaq 8(%rsp), %rax
    movq %rax, 48(%rdi)
    movq 0(%rsp), %rax
    movq %rax, 56(%rdi)
    stmxcsr 64(%rdi)
    fnstcw 68(%rdi)
    xorl %eax, %eax
    ret

longjmp:
    movl %esi, %eax
    testl %eax, %eax
    jnz 1f
    incl %eax
1:
    movq 0(%rdi), %rbx
    movq 8(%rdi), %rbp
    movq 16(%rdi), %r12
    movq 24(%rdi), %r13
    movq 32(%rdi), %r14
    movq 40(%rdi), %r15
    // the control bits are kept, the status flags are those of the moment
    stmxcsr 72(%rdi)
    movl 72(%rdi), %ecx
    andl $0x3f, %ecx
    movl 64(%rdi), %edx
    andl $~0x3f, %edx
    orl %edx, %ecx
    movl %ecx, 72(%rdi)
    ldmxcsr 72(%rdi)
    fldcw 68(%rdi)
    movq 48(%rdi), %rsp
    jmpq *56(%rdi)

#elif defined(__i386__)

setjmp:
    movl 4(%esp), %eax
    movl %ebx, 0(%eax)
    movl %esi, 4(%eax)
    movl %edi, 8(%eax)
    movl %ebp, 12(%eax)
    leal 4(%esp), %ecx
    movl %ecx, 16(%eax)
    movl 0(%esp), %ecx
    movl %ecx, 20(%eax)
    fnstcw 24(%eax)
    xorl %eax, %eax
    ret

longjmp:
    movl 4(%esp), %edx
    movl 8(%esp), %eax
    testl %eax, %eax
    jnz 1f
    incl %eax
1:
    movl 0(%edx), %ebx
    movl 4(%edx), %esi
    movl 8(%edx), %edi
    movl 12(%edx), %ebp
    fldcw 24(%edx)
    movl 16(%edx), %esp
    jmpl *20(%edx)

#elif defined(__aarch64__)

setjmp:
    stp x19, x20, [x0, #0]
    stp x21, x22, [x0, #16]
    stp x23, x24, [x0, #32]
    stp x25, x26, [x0, #48]
    stp x27, x28, [x0, #64]
    stp x29, x30, [x0, #80]
    mov x2, sp
    str x2, [x0, #96]
    stp d8, d9, [x0, #112]
    stp d10, d11, [x0, #128]
    stp d12, d13, [x0, #144]
    stp d14, d15, [x0, #160]
    mov w0, #0
    ret

longjmp:
    ldp x19, x20, [x0, #0]
    ldp x21, x22, [x0, #16]
    ldp x23, x24, [x0, #32]
    ldp x25, x26, [x0, #48]
    ldp x27, x28, [x0, #64]
    ldp x29, x30, [x0, #80]
    ldr x2, [x0, #96]
    mov sp, x2
    ldp d8, d9, [x0, #112]
    ldp d10, d11, [x0, #128]
    ldp d12, d13, [x0, #144]
    ldp d14, d15, [x0, #160]
    cmp w1, #0
    csinc w0, w1, wzr, ne
    ret

#elif defined(__riscv) && __riscv_xlen == 32

setjmp:
    sw ra, 0(a0)
    sw sp, 4(a0)
    sw s0, 8(a0)
    sw s1, 12(a0)
    sw s2, 16(a0)
    sw s3, 20(a0)
    sw s4, 24(a0)
    sw s5, 28(a0)
    sw s6, 32(a0)
    sw s7, 36(a0)
    sw s8, 40(a0)
    sw s9, 44(a0)
    sw s10, 48(a0)
    sw s11, 52(a0)
    fsd fs0, 56(a0)
    fsd fs1, 64(a0)
    fsd fs2, 72(a0)
    fsd fs3, 80(a0)
    fsd fs4, 88(a0)
    fsd fs5, 96(a0)
    fsd fs6, 104(a0)
    fsd fs7, 112(a0)
    fsd fs8, 120(a0)
    fsd fs9, 128(a0)
    fsd fs10, 136(a0)
    fsd fs11, 144(a0)
    li a0, 0
    ret

longjmp:
    lw ra, 0(a0)
    lw sp, 4(a0)
    lw s0, 8(a0)
    lw s1, 12(a0)
    lw s2, 16(a0)
    lw s3, 20(a0)
    lw s4, 24(a0)
    lw s5, 28(a0)
    lw s6, 32(a0)
    lw s7, 36(a0)
    lw s8, 40(a0)
    lw s9, 44(a0)
    lw s10, 48(a0)
    lw s11, 52(a0)
    fld fs0, 56(a0)
    fld fs1, 64(a0)
    fld fs2, 72(a0)
    fld fs3, 80(a0)
    fld fs4, 88(a0)
    fld fs5, 96(a0)
    fld fs6, 104(a0)
    fld fs7, 112(a0)
    fld fs8, 120(a0)
    fld fs9, 128(a0)
    fld fs10, 136(a0)
    fld fs11, 144(a0)
    seqz a0, a1
    add a0, a0, a1
    ret

#elif defined(__riscv)

setjmp:
    sd ra, 0(a0)
    sd sp, 8(a0)
    sd s0, 16(a0)
    sd s1, 24(a0)
    sd s2, 32(a0)
    sd s3, 40(a0)
    sd s4, 48(a0)
    sd s5, 56(a0)
    sd s6, 64(a0)
    sd s7, 72(a0)
    sd s8, 80(a0)
    sd s9, 88(a0)
    sd s10, 96(a0)
    sd s11, 104(a0)
    fsd fs0, 112(a0)
    fsd fs1, 120(a0)
    fsd fs2, 128(a0)
    fsd fs3, 136(a0)
    fsd fs4, 144(a0)
    fsd fs5, 152(a0)
    fsd fs6, 160(a0)
    fsd fs7, 168(a0)
    fsd fs8, 176(a0)
    fsd fs9, 184(a0)
    fsd fs10, 192(a0)
    fsd fs11, 200(a0)
    li a0, 0
    ret

longjmp:
    ld ra, 0(a0)
    ld sp, 8(a0)
    ld s0, 16(a0)
    ld s1, 24(a0)
    ld s2, 32(a0)
    ld s3, 40(a0)
    ld s4, 48(a0)
    ld s5, 56(a0)
    ld s6, 64(a0)
    ld s7, 72(a0)
    ld s8, 80(a0)
    ld s9, 88(a0)
    ld s10, 96(a0)
    ld s11, 104(a0)
    fld fs0, 112(a0)
    fld fs1, 120(a0)
    fld fs2, 128(a0)
    fld fs3, 136(a0)
    fld fs4, 144(a0)
    fld fs5, 152(a0)
    fld fs6, 160(a0)
    fld fs7, 168(a0)
    fld fs8, 176(a0)
    fld fs9, 184(a0)
    fld fs10, 192(a0)
    fld fs11, 200(a0)
    sext.w a1, a1
    seqz a0, a1
    add a0, a0, a1
    ret

#elif defined(__powerpc__)

#if defined(__powerpc64__)
#define PUT std
#define GET ld
#define WORD 8
#else
#define PUT stw
#define GET lwz
#define WORD 4
#endif
#define FLOATS (24 * WORD)

#define WORDS .irp r, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
#define AT_WORD ((\r - 10) * WORD)(3)
#define AT_FLOAT (FLOATS + (\r - 14) * 8)(3)

setjmp:
    mflr 0
    mfcr 5
    PUT 0, 0(3)
    PUT 1, WORD(3)
    PUT 5, (2 * WORD)(3)
#if defined(__powerpc64__)
    PUT 2, (3 * WORD)(3)
#endif
    WORDS
    PUT \r, AT_WORD
    stfd \r, AT_FLOAT
    .endr
    li 3, 0
    blr

longjmp:
    GET 0, 0(3)
    GET 1, WORD(3)
    GET 5, (2 * WORD)(3)
#if defined(__powerpc64__)
    GET 2, (3 * WORD)(3)
#endif
    WORDS
    GET \r, AT_WORD
    lfd \r, AT_FLOAT
    .endr
    mtlr 0
    mtcrf 0x38, 5
    mr. 3, 4
    bnelr
    li 3, 1
    blr

#elif defined(__mips64)

.set noreorder
setjmp:
    sd $16, 0($4)
    sd $17, 8($4)
    sd $18, 16($4)
    sd $19, 24($4)
    sd $20, 32($4)
    sd $21, 40($4)
    sd $22, 48($4)
    sd $23, 56($4)
    sd $28, 64($4)
    sd $29, 72($4)
    sd $30, 80($4)
    sd $31, 88($4)
    sdc1 $f24, 96($4)
    sdc1 $f25, 104($4)
    sdc1 $f26, 112($4)
    sdc1 $f27, 120($4)
    sdc1 $f28, 128($4)
    sdc1 $f29, 136($4)
    sdc1 $f30, 144($4)
    sdc1 $f31, 152($4)
    jr $31
    move $2, $0

longjmp:
    ld $16, 0($4)
    ld $17, 8($4)
    ld $18, 16($4)
    ld $19, 24($4)
    ld $20, 32($4)
    ld $21, 40($4)
    ld $22, 48($4)
    ld $23, 56($4)
    ld $28, 64($4)
    ld $29, 72($4)
    ld $30, 80($4)
    ld $31, 88($4)
    ldc1 $f24, 96($4)
    ldc1 $f25, 104($4)
    ldc1 $f26, 112($4)
    ldc1 $f27, 120($4)
    ldc1 $f28, 128($4)
    ldc1 $f29, 136($4)
    ldc1 $f30, 144($4)
    ldc1 $f31, 152($4)
    sltiu $2, $5, 1
    jr $31
    addu $2, $2, $5
.set reorder

#elif defined(__mips__)

// o32: $s0-$s7, $gp, $sp, $fp, $ra and the doubles $f20-$f30
.set noreorder
setjmp:
    sw $16, 0($4)
    sw $17, 4($4)
    sw $18, 8($4)
    sw $19, 12($4)
    sw $20, 16($4)
    sw $21, 20($4)
    sw $22, 24($4)
    sw $23, 28($4)
    sw $28, 32($4)
    sw $29, 36($4)
    sw $30, 40($4)
    sw $31, 44($4)
    sdc1 $f20, 48($4)
    sdc1 $f22, 56($4)
    sdc1 $f24, 64($4)
    sdc1 $f26, 72($4)
    sdc1 $f28, 80($4)
    sdc1 $f30, 88($4)
    jr $31
    move $2, $0

longjmp:
    lw $16, 0($4)
    lw $17, 4($4)
    lw $18, 8($4)
    lw $19, 12($4)
    lw $20, 16($4)
    lw $21, 20($4)
    lw $22, 24($4)
    lw $23, 28($4)
    lw $28, 32($4)
    lw $29, 36($4)
    lw $30, 40($4)
    lw $31, 44($4)
    ldc1 $f20, 48($4)
    ldc1 $f22, 56($4)
    ldc1 $f24, 64($4)
    ldc1 $f26, 72($4)
    ldc1 $f28, 80($4)
    ldc1 $f30, 88($4)
    sltiu $2, $5, 1
    jr $31
    addu $2, $2, $5
.set reorder

#elif defined(__arm__)
.syntax unified
.arm
setjmp:
    stmia r0!, {r4-r11, sp, lr}
#if defined(__VFP_FP__)
    vstmia r0!, {d8-d15}
#endif
    mov r0, #0
    bx lr

longjmp:
    ldmia r0!, {r4-r11, sp, lr}
#if defined(__VFP_FP__)
    vldmia r0!, {d8-d15}
#endif
    movs r0, r1
    moveq r0, #1
    bx lr

#elif defined(__sparc__) && defined(__arch64__)

// The windows hold the registers of the callers. A jump writes them all to the stack and lets restore read back the
// one of the function that called setjmp. Floating-point registers belong to the callee.
setjmp:
    stx %sp, [%o0]
    stx %o7, [%o0 + 8]
    retl
    mov 0, %o0

longjmp:
    save %sp, -176, %sp // flushw leaves out the window it runs in: that may be the one of setjmp's caller
    flushw
    ldx [%i0], %fp
    ldx [%i0 + 8], %i7
    sra %i1, 0, %i1
    movrz %i1, 1, %i1
    ret
    restore %i1, 0, %o0

#elif defined(__sparc__)

setjmp:
    st  %sp, [%o0]
    st  %o7, [%o0 + 4]
    retl
    mov 0, %o0

longjmp:
    save %sp, -96, %sp
    ta  3 // ST_FLUSH_WINDOWS
    ld  [%i0], %fp
    ld  [%i0 + 4], %i7
    cmp %i1, 0
    bne 1f
    nop
    mov 1, %i1
1:
    ret
    restore %i1, 0, %o0

#elif defined(__ia64__)

.explicit
setjmp:
    alloc r2 = ar.pfs, 1, 0, 0, 0
    ;;
    mov r3 = ar.unat
    mov r14 = r32
    ;;
    st8 [r14] = r1, 8       /* gp */
    ;;
    st8 [r14] = r4, 8
    ;;
    st8 [r14] = r5, 8
    ;;
    st8 [r14] = r6, 8
    ;;
    st8 [r14] = r7, 8
    ;;
    st8 [r14] = r12, 8      /* sp */
    ;;
    mov r15 = b0
    ;;
    st8 [r14] = r15, 8
    mov r15 = b1
    ;;
    st8 [r14] = r15, 8
    mov r15 = b2
    ;;
    st8 [r14] = r15, 8
    mov r15 = b3
    ;;
    st8 [r14] = r15, 8
    mov r15 = b4
    ;;
    st8 [r14] = r15, 8
    mov r15 = b5
    ;;
    st8 [r14] = r15, 8
    mov r15 = ar.lc
    ;;
    st8 [r14] = r15, 8
    mov r15 = pr
    ;;
    st8 [r14] = r15, 8
    ;;
    st8 [r14] = r2, 8       /* ar.pfs */
    ;;
    st8 [r14] = r3, 8       /* ar.unat */
    mov r15 = ar.bsp
    ;;
    st8 [r14] = r15, 8      /* ar.bsp */
    mov r8 = 0
    ;;
    mov ar.pfs = r2
    br.ret.sptk.many b0
    ;;

longjmp:
    alloc r2 = ar.pfs, 2, 0, 0, 0
    ;;
    flushrs
    ;;
    mov r14 = r32
    mov r8 = r33
    ;;
    cmp.eq p6, p7 = 0, r8
    ;;
(p6) mov r8 = 1
    ld8 r1 = [r14], 8
    ;;
    ld8 r4 = [r14], 8
    ;;
    ld8 r5 = [r14], 8
    ;;
    ld8 r6 = [r14], 8
    ;;
    ld8 r7 = [r14], 8
    ;;
    ld8 r12 = [r14], 8
    ;;
    ld8 r15 = [r14], 8
    ;;
    mov b0 = r15
    ld8 r15 = [r14], 8
    ;;
    mov b1 = r15
    ld8 r15 = [r14], 8
    ;;
    mov b2 = r15
    ld8 r15 = [r14], 8
    ;;
    mov b3 = r15
    ld8 r15 = [r14], 8
    ;;
    mov b4 = r15
    ld8 r15 = [r14], 8
    ;;
    mov b5 = r15
    ld8 r15 = [r14], 8
    ;;
    mov ar.lc = r15
    ld8 r15 = [r14], 8
    ;;
    mov pr = r15, -1
    ld8 r16 = [r14], 8      /* saved ar.pfs */
    ;;
    ld8 r17 = [r14], 8      /* saved ar.unat */
    ;;
    ld8 r18 = [r14], 8      /* saved ar.bsp */
    ;;
    mov r19 = ar.rsc
    ;;
    and r20 = ~3, r19       /* mode = 0 */
    ;;
    mov ar.rsc = r20
    ;;
    mov ar.bspstore = r18
    ;;
    invala
    mov ar.rsc = r19
    mov ar.unat = r17
    mov ar.pfs = r16
    ;;
    br.ret.sptk.many b0
    ;;

#elif defined(__alpha__)

setjmp:
    stq     $9,  0($16)
    stq     $10, 8($16)
    stq     $11, 16($16)
    stq     $12, 24($16)
    stq     $13, 32($16)
    stq     $14, 40($16)
    stq     $15, 48($16)
    stq     $26, 56($16)    /* ra */
    stq     $30, 64($16)    /* sp */
    stt     $f2, 72($16)
    stt     $f3, 80($16)
    stt     $f4, 88($16)
    stt     $f5, 96($16)
    stt     $f6, 104($16)
    stt     $f7, 112($16)
    stt     $f8, 120($16)
    stt     $f9, 128($16)
    clr     $0
    ret     $31, ($26), 1

longjmp:
    ldq     $9,  0($16)
    ldq     $10, 8($16)
    ldq     $11, 16($16)
    ldq     $12, 24($16)
    ldq     $13, 32($16)
    ldq     $14, 40($16)
    ldq     $15, 48($16)
    ldq     $26, 56($16)    /* ra */
    ldq     $30, 64($16)    /* sp */
    ldt     $f2, 72($16)
    ldt     $f3, 80($16)
    ldt     $f4, 88($16)
    ldt     $f5, 96($16)
    ldt     $f6, 104($16)
    ldt     $f7, 112($16)
    ldt     $f8, 120($16)
    ldt     $f9, 128($16)
    mov     $17, $0
    cmoveq  $0, 1, $0
    ret     $31, ($26), 1

#elif defined(__hppa__) && defined(__LP64__)

setjmp:
    std     %r3,    0(%r26)
    std     %r4,    8(%r26)
    std     %r5,   16(%r26)
    std     %r6,   24(%r26)
    std     %r7,   32(%r26)
    std     %r8,   40(%r26)
    std     %r9,   48(%r26)
    std     %r10,  56(%r26)
    std     %r11,  64(%r26)
    std     %r12,  72(%r26)
    std     %r13,  80(%r26)
    std     %r14,  88(%r26)
    std     %r15,  96(%r26)
    std     %r16, 104(%r26)
    std     %r17, 112(%r26)
    std     %r18, 120(%r26)
    std     %r2,  128(%r26)   /* rp */
    std     %r27, 136(%r26)   /* dp */
    std     %r30, 144(%r26)   /* sp */
    fstd    %fr12, 152(%r26)
    fstd    %fr13, 160(%r26)
    fstd    %fr14, 168(%r26)
    fstd    %fr15, 176(%r26)
    fstd    %fr16, 184(%r26)
    fstd    %fr17, 192(%r26)
    fstd    %fr18, 200(%r26)
    fstd    %fr19, 208(%r26)
    fstd    %fr20, 216(%r26)
    fstd    %fr21, 224(%r26)
    bve     (%r2)
    ldi     0, %r28

longjmp:
    ldd       0(%r26), %r3
    ldd       8(%r26), %r4
    ldd      16(%r26), %r5
    ldd      24(%r26), %r6
    ldd      32(%r26), %r7
    ldd      40(%r26), %r8
    ldd      48(%r26), %r9
    ldd      56(%r26), %r10
    ldd      64(%r26), %r11
    ldd      72(%r26), %r12
    ldd      80(%r26), %r13
    ldd      88(%r26), %r14
    ldd      96(%r26), %r15
    ldd     104(%r26), %r16
    ldd     112(%r26), %r17
    ldd     120(%r26), %r18
    ldd     128(%r26), %r2    /* rp */
    ldd     136(%r26), %r27   /* dp */
    ldd     144(%r26), %r30   /* sp */
    fldd    152(%r26), %fr12
    fldd    160(%r26), %fr13
    fldd    168(%r26), %fr14
    fldd    176(%r26), %fr15
    fldd    184(%r26), %fr16
    fldd    192(%r26), %fr17
    fldd    200(%r26), %fr18
    fldd    208(%r26), %fr19
    fldd    216(%r26), %fr20
    fldd    224(%r26), %fr21
    cmpib,<> 0, %r25, 1f
    copy    %r25, %r28
    ldi     1, %r28
1:
    bve,n   (%r2)

#elif defined(__hppa__)

setjmp:
    stw     %r3,   0(%r26)
    stw     %r4,   4(%r26)
    stw     %r5,   8(%r26)
    stw     %r6,  12(%r26)
    stw     %r7,  16(%r26)
    stw     %r8,  20(%r26)
    stw     %r9,  24(%r26)
    stw     %r10, 28(%r26)
    stw     %r11, 32(%r26)
    stw     %r12, 36(%r26)
    stw     %r13, 40(%r26)
    stw     %r14, 44(%r26)
    stw     %r15, 48(%r26)
    stw     %r16, 52(%r26)
    stw     %r17, 56(%r26)
    stw     %r18, 60(%r26)
    stw     %r2,  64(%r26)   /* rp */
    stw     %r30, 68(%r26)   /* sp */
    bv      %r0(%r2)
    ldi     0, %r28

longjmp:
    ldw      0(%r26), %r3
    ldw      4(%r26), %r4
    ldw      8(%r26), %r5
    ldw     12(%r26), %r6
    ldw     16(%r26), %r7
    ldw     20(%r26), %r8
    ldw     24(%r26), %r9
    ldw     28(%r26), %r10
    ldw     32(%r26), %r11
    ldw     36(%r26), %r12
    ldw     40(%r26), %r13
    ldw     44(%r26), %r14
    ldw     48(%r26), %r15
    ldw     52(%r26), %r16
    ldw     56(%r26), %r17
    ldw     60(%r26), %r18
    ldw     64(%r26), %r2    /* rp */
    ldw     68(%r26), %r30   /* sp */
    comib,<> 0, %r25, 1f
    copy    %r25, %r28
    ldi     1, %r28
1:
    bv,n    %r0(%r2)

#elif defined(__i860__)

/* jmp_buf: r1, sp, fp, r4-r15, f2-f7 (the callee-saved state); from the musl port */
setjmp:
	st.l	%r1,0(%r16)
	st.l	%sp,4(%r16)
	st.l	%fp,8(%r16)
	st.l	%r4,12(%r16)
	st.l	%r5,16(%r16)
	st.l	%r6,20(%r16)
	st.l	%r7,24(%r16)
	st.l	%r8,28(%r16)
	st.l	%r9,32(%r16)
	st.l	%r10,36(%r16)
	st.l	%r11,40(%r16)
	st.l	%r12,44(%r16)
	st.l	%r13,48(%r16)
	st.l	%r14,52(%r16)
	st.l	%r15,56(%r16)
	fst.l	%f2,60(%r16)
	fst.l	%f3,64(%r16)
	fst.l	%f4,68(%r16)
	fst.l	%f5,72(%r16)
	fst.l	%f6,76(%r16)
	fst.l	%f7,80(%r16)
	bri	%r1
	mov	%r0,%r16

longjmp:
	mov	%r17,%r18
	btne	0,%r18,1f
	or	1,%r0,%r18
1:	ld.l	4(%r16),%sp
	ld.l	8(%r16),%fp
	ld.l	12(%r16),%r4
	ld.l	16(%r16),%r5
	ld.l	20(%r16),%r6
	ld.l	24(%r16),%r7
	ld.l	28(%r16),%r8
	ld.l	32(%r16),%r9
	ld.l	36(%r16),%r10
	ld.l	40(%r16),%r11
	ld.l	44(%r16),%r12
	ld.l	48(%r16),%r13
	ld.l	52(%r16),%r14
	ld.l	56(%r16),%r15
	fld.l	60(%r16),%f2
	fld.l	64(%r16),%f3
	fld.l	68(%r16),%f4
	fld.l	72(%r16),%f5
	fld.l	76(%r16),%f6
	fld.l	80(%r16),%f7
	ld.l	0(%r16),%r1
	bri	%r1
	mov	%r18,%r16

#elif defined(__m68k__)

setjmp:
    move.l  4(%sp), %a0
    movem.l %d2-%d7/%a2-%a6, (%a0)
    move.l  %sp, 44(%a0)
    move.l  (%sp), 48(%a0)
    moveq   #0, %d0
    rts

longjmp:
    move.l  4(%sp), %a0
    move.l  8(%sp), %d0
    bne.s   1f
    moveq   #1, %d0
1:
    movem.l (%a0), %d2-%d7/%a2-%a6
    move.l  44(%a0), %sp
    move.l  48(%a0), (%sp)
    rts

.globl __m68k_read_tp
.type __m68k_read_tp, @function
__m68k_read_tp:
    trap    #2
    rts
.size __m68k_read_tp, . - __m68k_read_tp

#elif defined(__bfin__)

setjmp:
    P0 = R0;
    [P0++] = R4;
    [P0++] = R5;
    [P0++] = R6;
    [P0++] = R7;
    [P0++] = P3;
    [P0++] = P4;
    [P0++] = P5;
    [P0++] = FP;
    [P0++] = SP;
    R0 = RETS;
    [P0] = R0;
    R0 = 0;
    RTS;

longjmp:
    P0 = R0;
    R0 = R1;
    CC = R0 == 0;
    IF !CC JUMP 1f;
    R0 = 1;
1:
    R4 = [P0++];
    R5 = [P0++];
    R6 = [P0++];
    R7 = [P0++];
    P3 = [P0++];
    P4 = [P0++];
    P5 = [P0++];
    FP = [P0++];
    SP = [P0++];
    R1 = [P0];
    RETS = R1;
    RTS;

#else
#error "setjmp of this architecture"
#endif

.size longjmp, . - longjmp

// _setjmp is the same: neither keeps the signal mask
#if defined(__bfin__)
.globl __setjmp
.type __setjmp, %function
.set __setjmp, _setjmp
#else
.globl _setjmp
.type _setjmp, %function
.set _setjmp, setjmp
#endif
