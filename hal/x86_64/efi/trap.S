/* x86_64 IDT stubs, syscall/sysret, and ring-3 trap entry/exit */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text, "ax"
.code64

.global hal_gdt_flush
.global hal_enter_user_mode_asm
.global hal_resume_user_frame_asm
.global hal_ipi_entry
.global hal_lapic_timer_entry
.global hal_spurious_entry
.global hal_int80_entry
.global hal_syscall_entry
.global hal_exception_entries
.global hal_ap_trampoline_start
.global hal_ap_trampoline_end
.global hal_rdmsr_safe
.global hal_rdmsr_insn
.global hal_rdmsr_fault
.global hal_wrmsr_safe
.global hal_wrmsr_insn

/*
 * MS x64 ABI (used by UEFI): args in rcx, rdx, r8, r9.
 * void hal_gdt_flush(uint64_t gdt_ptr_addr)
 */
hal_gdt_flush:
    lgdt (%rcx)
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    xor %eax, %eax
    mov %ax, %fs
    mov %ax, %gs
    /* Far return to reload CS = 0x08 */
    pushq $0x08
    lea .Lgdt_done(%rip), %rax
    pushq %rax
    lretq
.Lgdt_done:
    ret

/*
 * void hal_enter_user_mode_asm(uint64_t entry, uint64_t user_sp, uint64_t arg0)
 *   rcx = entry
 *   rdx = user_sp
 *   r8  = arg0 (passed in rdi to SysV ELF user_main)
 */
hal_enter_user_mode_asm:
    cli
    mov $0x1B, %ax        /* Ring 3 data selector (0x18 | 3) */
    mov %ax, %ds
    mov %ax, %es
    /* Keep %fs and %gs: the bases are the thread pointer and, behind swapgs, the kernel's per-CPU record. */

    pushq $0x1B           /* SS */
    pushq %rdx            /* RSP */
    pushq $0x00000202     /* RFLAGS: IF=1, IOPL=0, reserved bit 1=1 */
    pushq $0x23           /* CS: Ring 3 64-bit code selector (0x20 | 3) */
    pushq %rcx            /* RIP */
    mov %r8, %rdi
    xor %rax, %rax
    xor %rbx, %rbx
    xor %rcx, %rcx
    xor %rdx, %rdx
    xor %rsi, %rsi
    xor %rbp, %rbp
    xor %r8, %r8
    xor %r9, %r9
    xor %r10, %r10
    xor %r11, %r11
    xor %r12, %r12
    xor %r13, %r13
    xor %r14, %r14
    xor %r15, %r15
    swapgs
    iretq

/*
 * Resume any saved TrapFrame64 (freshly initialized or preempted) onto the
 * per-CPU kernel trap stack and iretq to Ring 3 with full register state.
 * MS x64 ABI: rcx = const TrapFrame64* tf, rdx = uint64_t kstack_top.
 */
hal_resume_user_frame_asm:
    cli
    mov $0x1B, %ax        /* Ring 3 data selector (0x18 | 3) */
    mov %ax, %ds
    mov %ax, %es
    /* Keep %fs and %gs: their bases are the thread pointer and the per-CPU record. */
    mov %rdx, %rsp
    sub $176, %rsp        /* sizeof(TrapFrame64) == 22 * 8 == 176 */
    mov %rcx, %rsi
    mov %rsp, %rdi
    mov $22, %rcx
    cld
    rep movsq
    jmp .Ltrap_iret

/* Entries of the interrupt vectors 0x20..0xEF, 16 bytes each */
.balign 16
.global hal_vector_entries
hal_vector_entries:
.set vec, 0x20
.rept 0xF0 - 0x20
    .balign 16
    pushq $0
    pushq $vec
    jmp hal_trap_common
    .set vec, vec + 1
.endr

hal_ipi_entry:
    pushq $0
    pushq $0xF0
    jmp hal_trap_common

hal_lapic_timer_entry:
    pushq $0
    pushq $0xF1
    jmp hal_trap_common

hal_spurious_entry:
    iretq

hal_int80_entry:
    pushq $0              /* dummy error code */
    pushq $0x80           /* vector 0x80 = legacy int $0x80 syscall */
    jmp hal_trap_common

/*
 * Fast-path x86_64 SYSCALL/SYSRET entry (IA32_LSTAR).
 * On entry from Ring 3:
 *   rcx = user RIP, r11 = user RFLAGS, rax = syscall num,
 *   rdi = arg0, rsi = arg1, rdx = arg2, rsp = user RSP, IF = 0 (FMASK).
 *   %gs:8 = per-CPU kernel trap stack top, %gs:16 = user_rsp_scratch.
 */
hal_syscall_entry:
    swapgs                /* switch to kernel IA32_GS_BASE (this Cpu record) */
    movq %rsp, %gs:16     /* save user RSP in Cpu::user_rsp_scratch */
    movq %gs:8, %rsp      /* switch to per-CPU kernel trap stack (16-byte aligned) */
    cld

    /* Construct exact TrapFrame64 layout matching hal_trap_common */
    pushq $0x1B           /* ss (Ring 3 data selector) */
    pushq %gs:16          /* rsp (user RSP) */
    pushq %r11            /* rflags */
    pushq $0x23           /* cs (Ring 3 64-bit code selector) */
    pushq %rcx            /* rip */
    pushq $0              /* error_code */
    pushq $0x80           /* vector */

    pushq %r15
    pushq %r14
    pushq %r13
    pushq %r12
    pushq %r11
    pushq %r10
    pushq %r9
    pushq %r8
    pushq %rbp
    pushq %rdi
    pushq %rsi
    pushq %rdx
    pushq %rcx
    pushq %rbx
    pushq %rax

    /* MS x64 ABI: 1st arg in rcx + 32-byte shadow space; rsp is 16-byte aligned */
    mov %rsp, %rcx
    sub $32, %rsp
    call hal_trap_handler
    add $32, %rsp

    /* Use sysretq only if returning to the same syscall caller with CS=0x23 and canonical user RIP */
    test %rax, %rax
    jz .Ltrap_iret
    cmpq $0x23, 144(%rsp)
    jne .Ltrap_iret
    movq 136(%rsp), %rcx
    shrq $47, %rcx
    jnz .Ltrap_iret

    popq %rax
    popq %rbx
    addq $8, %rsp         /* skip rcx (sysretq loads RIP into rcx) */
    popq %rdx
    popq %rsi
    popq %rdi
    popq %rbp
    popq %r8
    popq %r9
    popq %r10
    addq $8, %rsp         /* skip r11 (sysretq loads RFLAGS into r11) */
    popq %r12
    popq %r13
    popq %r14
    popq %r15
    addq $16, %rsp        /* skip vector + error_code */
    popq %rcx             /* user RIP */
    addq $8, %rsp         /* skip cs */
    popq %r11             /* user RFLAGS */
    popq %rsp             /* user RSP */
    swapgs                /* restore user GS before returning to Ring 3 */
    sysretq

/* Entries of the exceptions 0..31, 16 bytes each; NMI, double fault and machine check have a stack of their own */
.balign 16
hal_exception_entries:
.set vec, 0
.rept 32
    .balign 16
    .if !(vec == 8 || (vec >= 10 && vec <= 14) || vec == 17 || vec == 21 || vec == 29 || vec == 30)
    pushq $0              /* the CPU pushes no error code */
    .endif
    pushq $vec
    .if vec == 2 || vec == 8 || vec == 18
    jmp hal_fatal_common
    .else
    jmp hal_trap_common
    .endif
    .set vec, vec + 1
.endr

/* GS may still be the user's here: the handler finds its CPU by the stack. */
hal_fatal_common:
    cld
    pushq %r15
    pushq %r14
    pushq %r13
    pushq %r12
    pushq %r11
    pushq %r10
    pushq %r9
    pushq %r8
    pushq %rbp
    pushq %rdi
    pushq %rsi
    pushq %rdx
    pushq %rcx
    pushq %rbx
    pushq %rax
    mov %rsp, %rcx
    sub $32, %rsp
    call hal_fatal_handler

hal_trap_common:
    testb $3, 24(%rsp)    /* came from Ring 3? (CS.RPL != 0) */
    jz .Ltrap_from_kern
    swapgs                /* switch to kernel IA32_GS_BASE */
.Ltrap_from_kern:
    cld
    pushq %r15
    pushq %r14
    pushq %r13
    pushq %r12
    pushq %r11
    pushq %r10
    pushq %r9
    pushq %r8
    pushq %rbp
    pushq %rdi
    pushq %rsi
    pushq %rdx
    pushq %rcx
    pushq %rbx
    pushq %rax

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es

    /* MS x64 ABI: 1st arg in rcx + 32-byte shadow space; rsp is 16-byte aligned */
    mov %rsp, %rcx
    sub $32, %rsp
    call hal_trap_handler
    add $32, %rsp

.Ltrap_iret:
    popq %rax
    popq %rbx
    popq %rcx
    popq %rdx
    popq %rsi
    popq %rdi
    popq %rbp
    popq %r8
    popq %r9
    popq %r10
    popq %r11
    popq %r12
    popq %r13
    popq %r14
    popq %r15
    add $16, %rsp         /* pop vector + error_code */
    testb $3, 8(%rsp)     /* returning to Ring 3? (CS.RPL != 0) */
    jz .Ltrap_iret_kern
    swapgs                /* restore user GS before returning to Ring 3 */
.Ltrap_iret_kern:
    iretq

/*
 * int hal_rdmsr_safe(uint32_t msr, uint64_t* out), MS x64 ABI: ecx = msr, rdx = out.
 * A #GP at hal_rdmsr_insn resumes at hal_rdmsr_fault (hal_trap_handler fixup).
 */
hal_rdmsr_safe:
    mov %rdx, %r8
hal_rdmsr_insn:
    rdmsr
    mov %eax, (%r8)
    mov %edx, 4(%r8)
    xor %eax, %eax
    ret
hal_rdmsr_fault:
    mov $1, %eax
    ret

/* int hal_wrmsr_safe(uint32_t msr, uint64_t value): ecx = msr, rdx = value; faults as above. */
hal_wrmsr_safe:
    mov %edx, %eax
    shr $32, %rdx
hal_wrmsr_insn:
    wrmsr
    xor %eax, %eax
    ret

/*
 * 16-bit real mode -> 32-bit protected mode -> 64-bit long mode AP trampoline.
 * Copied to physical address 0x8000 (SIPI vector 0x08). Mailbox at 0x8F00.
 */
.code16
hal_ap_trampoline_start:
    cli
    cld
    xor %ax, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    lgdtl 0x8F48
    mov %cr0, %eax
    or $0x1, %eax
    mov %eax, %cr0
    ljmpl $0x08, $(0x8000 + (.Lap_pm32 - hal_ap_trampoline_start))

.code32
.Lap_pm32:
    mov $0x18, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    mov %ax, %fs
    mov %ax, %gs

    mov %cr4, %eax
    or $0xA0, %eax        /* CR4.PAE | CR4.PGE */
    mov %eax, %cr4

    mov 0x8F00, %eax      /* CR3 (kernel PML4 < 4 GiB) */
    mov %eax, %cr3

    mov $0xC0000080, %ecx /* IA32_EFER */
    rdmsr
    or 0x8F20, %eax       /* LME | optional NXE */
    or $0x100, %eax       /* EFER.LME */
    wrmsr

    mov %cr0, %eax
    or $0x80000000, %eax  /* CR0.PG */
    mov %eax, %cr0

    ljmpl $0x10, $(0x8000 + (.Lap_lm64 - hal_ap_trampoline_start))

.code64
.Lap_lm64:
    mov $0x18, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    mov %ax, %fs
    mov %ax, %gs

    movabs $0x8F08, %rax
    mov (%rax), %rsp
    sub $32, %rsp         /* MS x64 shadow space */
    movabs $0x8F18, %rax
    mov (%rax), %rcx      /* 1st arg: secondary_kernel_main */
    movabs $0x8F50, %rax
    mov (%rax), %rdx      /* 2nd arg: this CPU's record */
    movabs $0x8F10, %rax
    mov (%rax), %rax      /* hal_secondary_main */
    movabs $0x8F58, %rbx
    movl $1, (%rbx)       /* the mailbox is free for the next CPU */
    call *%rax
.Lap_halt:
    cli
    hlt
    jmp .Lap_halt
hal_ap_trampoline_end:

/*
 * Position independent, copied to one identity-mapped page outside both images.
 * MS x64 arguments: relocated code32_start, boot_params (the next page).
 * Use the end of this page for the far return into 32-bit protected mode.
 */
.code64
.global hal_reboot_start
.global hal_reboot_end
hal_reboot_start:
    cli
    cld
    mov %rdx, %rsp
    mov %ecx, %ebx
    mov %edx, %esi
    lea .Lreboot_gdt(%rip), %rax
    mov %rax, .Lreboot_gdtr+2(%rip)
    lgdt .Lreboot_gdtr(%rip)
    mov %cr4, %rax
    and $~((1 << 17) | (1 << 7)), %rax  /* clear PCIDE before PG and flush global translations */
    mov %rax, %cr4
    pushq $0x10
    lea .Lreboot32(%rip), %rax
    pushq %rax
    lretq

.code32
.Lreboot32:
    mov $0x18, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    mov %ax, %fs
    mov %ax, %gs
    mov %cr0, %eax
    and $0x7fffffff, %eax
    mov %eax, %cr0
    mov $0xc0000080, %ecx
    rdmsr
    and $~0x101, %eax                    /* EFER.LME and SCE */
    wrmsr
    mov %ebx, %edx
    xor %ebx, %ebx
    xor %eax, %eax
    xor %edi, %edi
    xor %ebp, %ebp
    jmp *%edx
.align 8
.Lreboot_gdt:
    .quad 0, 0x00af9a000000ffff, 0x00cf9a000000ffff, 0x00cf92000000ffff
.Lreboot_gdtr:
    .word 31
    .quad 0
hal_reboot_end:
.code64
