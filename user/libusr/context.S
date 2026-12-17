// setjmp and longjmp: the registers that a function has to keep, of every ABI we build for
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// The thread pointer is not kept: a jump stays in its thread. The size of jmp_buf is in libc/setjmp.h.

.section .text.setjmp, "ax", @progbits
.globl setjmp
.globl longjmp
.type setjmp, @function
.type longjmp, @function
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

#elif defined(__sparc__)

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

#else
#error "setjmp of this architecture"
#endif

.size longjmp, . - longjmp
