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
.global hal_rdpmc_group
.global hal_rdpmc_end
.global hal_rdpmc_fault
.global hal_rdmsr_safe
.global hal_rdmsr_insn
.global hal_rdmsr_fault
.global hal_wrmsr_safe
.global hal_wrmsr_insn
.global hal_probe_read
.global hal_probe_insn
.global hal_svm_vmenter
.global hal_vmx_vmenter
.global hal_vmx_vmexit_entry
.global hal_user32_enter
.global hal_user32_stubs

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
    jnz .Ltrap_need_swapgs
    /* Ring-0 fault in .Ltrap_iret after swapgs (e.g. #GP on iretq): restore kernel GS */
    pushq %rax
    lea .Ltrap_after_swapgs(%rip), %rax
    cmpq %rax, 24(%rsp)
    jb .Ltrap_r0_noswap
    lea .Ltrap_after_iret(%rip), %rax
    cmpq %rax, 24(%rsp)
    jae .Ltrap_r0_noswap
    popq %rax
    jmp .Ltrap_need_swapgs
.Ltrap_r0_noswap:
    popq %rax
    jmp .Ltrap_from_kern
.Ltrap_need_swapgs:
    swapgs                /* switch to kernel IA32_GS_BASE */
.Ltrap_from_kern:
    pushq $0x2            /* clear DF, NT, TF, IF, and SMAP AC on IDT entry */
    popfq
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
.Ltrap_after_swapgs:
    iretq
.Ltrap_after_iret:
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

/* bool hal_rdpmc_group(uint64_t* values). Keep the destination in a
 * volatile register. A fault discards the entire partial group. */
.p2align 4
hal_rdpmc_group:
    mov %rcx, %r8
.macro read_pmc selector, offset
    mov $\selector, %ecx
    rdpmc
    shl $32, %rdx
    or %rdx, %rax
    mov %rax, \offset(%r8)
.endm
    read_pmc 0x40000000, 0
    read_pmc 0x40000001, 8
    read_pmc 0x40000002, 16
    read_pmc 0, 24
    read_pmc 1, 32
    read_pmc 2, 40
    read_pmc 3, 48
hal_rdpmc_end:
    mov $1, %eax
    ret
hal_rdpmc_fault:
    xor %eax, %eax
    ret

/* int hal_probe_read(const void* va, uint64_t* out): rcx = va, rdx = out; a fault at hal_probe_insn returns 1. */
hal_probe_read:
hal_probe_insn:
    mov (%rcx), %rax
    mov %rax, (%rdx)
    xor %eax, %eax
    ret

/* int hal_wrmsr_safe(uint32_t msr, uint64_t value): ecx = msr, rdx = value; faults as above. */
hal_wrmsr_safe:
    mov %edx, %eax
    shr $32, %rdx
hal_wrmsr_insn:
    wrmsr
    xor %eax, %eax
    ret

/* 32-entry RSB stuffing sequence on VMEXIT to prevent guest-poisoned return predictions */
.macro FILL_RSB
    mov $16, %eax
90:
    call 92f
91:
    pause
    lfence
    jmp 91b
92:
    call 94f
93:
    pause
    lfence
    jmp 93b
94:
    add $16, %rsp
    dec %eax
    jnz 90b
.endm

/* Load all guest GPRs from VmxGuestRegs* in %rcx (loading %rcx itself last) */
.macro VMX_LOAD_GPRS
    mov 0x00(%rcx), %rax
    mov 0x08(%rcx), %rbx
    mov 0x18(%rcx), %rdx
    mov 0x20(%rcx), %rsi
    mov 0x28(%rcx), %rdi
    mov 0x30(%rcx), %rbp
    mov 0x38(%rcx), %r8
    mov 0x40(%rcx), %r9
    mov 0x48(%rcx), %r10
    mov 0x50(%rcx), %r11
    mov 0x58(%rcx), %r12
    mov 0x60(%rcx), %r13
    mov 0x68(%rcx), %r14
    mov 0x70(%rcx), %r15
    mov 0x10(%rcx), %rcx
.endm

/*
 * void hal_svm_vmenter(uint64_t vmcb_pa, SvmGuestRegs* regs)
 * MS x64 ABI: rcx = vmcb_pa, rdx = regs.
 * Caller holds GIF=0 with guest VMLOAD active; executes one VMRUN slice.
 */
hal_svm_vmenter:
    pushq %rbx
    pushq %rbp
    pushq %rdi
    pushq %rsi
    pushq %r12
    pushq %r13
    pushq %r14
    pushq %r15
    pushq %rdx            /* 0(%rsp): SvmGuestRegs* regs */

    mov %rcx, %r8         /* preserve vmcb_pa across optional L1D flush */
    cmpl $0, g_vm_l1d_flush(%rip)
    jz .Lsvm_no_l1d
    mov $0x10B, %ecx      /* IA32_FLUSH_CMD */
    mov $1, %eax
    xor %edx, %edx
    wrmsr
    mov (%rsp), %rdx      /* reload regs */
.Lsvm_no_l1d:
    mov %r8, %rax         /* rax = guest vmcb_pa for vmrun */

    mov 0x00(%rdx), %rbx
    mov 0x08(%rdx), %rcx
    mov 0x18(%rdx), %rsi
    mov 0x20(%rdx), %rdi
    mov 0x28(%rdx), %rbp
    mov 0x30(%rdx), %r8
    mov 0x38(%rdx), %r9
    mov 0x40(%rdx), %r10
    mov 0x48(%rdx), %r11
    mov 0x50(%rdx), %r12
    mov 0x58(%rdx), %r13
    mov 0x60(%rdx), %r14
    mov 0x68(%rdx), %r15
    mov 0x10(%rdx), %rdx

    cmpl $0, g_vm_md_clear(%rip)
    jz .Lsvm_no_verw
    verw g_vm_verw_sel(%rip)
.Lsvm_no_verw:
    sti                   /* a host interrupt ends VMRUN; GIF keeps it pending outside */
    vmrun %rax
    cli

    xchg %rdx, (%rsp)     /* rdx = regs, 0(%rsp) = guest rdx */
    mov %rbx, 0x00(%rdx)
    mov %rcx, 0x08(%rdx)
    mov %rsi, 0x18(%rdx)
    mov %rdi, 0x20(%rdx)
    mov %rbp, 0x28(%rdx)
    mov %r8,  0x30(%rdx)
    mov %r9,  0x38(%rdx)
    mov %r10, 0x40(%rdx)
    mov %r11, 0x48(%rdx)
    mov %r12, 0x50(%rdx)
    mov %r13, 0x58(%rdx)
    mov %r14, 0x60(%rdx)
    mov %r15, 0x68(%rdx)
    popq %rcx             /* guest rdx */
    mov %rcx, 0x10(%rdx)

    FILL_RSB
    xor %eax, %eax
    xor %ecx, %ecx
    xor %edx, %edx
    xor %r8d, %r8d
    xor %r9d, %r9d
    xor %r10d, %r10d
    xor %r11d, %r11d

    popq %r15
    popq %r14
    popq %r13
    popq %r12
    popq %rsi
    popq %rdi
    popq %rbp
    popq %rbx
    ret

/*
 * bool hal_vmx_vmenter(VmxGuestRegs* regs, uint32_t launched, uintptr_t* host_rsp_cache)
 * MS x64 ABI: rcx = regs, edx = launched (0 = vmlaunch, 1 = vmresume), r8 = host_rsp_cache.
 * Returns true on VM-exit (via hal_vmx_vmexit_entry), false if vmlaunch/vmresume fails.
 */
hal_vmx_vmenter:
    pushq %rbx
    pushq %rbp
    pushq %rdi
    pushq %rsi
    pushq %r12
    pushq %r13
    pushq %r14
    pushq %r15
    pushq %rcx            /* 0(%rsp): VmxGuestRegs* regs */

    cmpq %rsp, (%r8)
    je .Lvmx_rsp_ok
    mov $0x6C14, %rax     /* VMCS_HOST_RSP */
    vmwrite %rsp, %rax
    mov %rsp, (%r8)
.Lvmx_rsp_ok:

    mov %edx, %r9d        /* preserve launched across optional L1D flush */
    cmpl $0, g_vm_l1d_flush(%rip)
    jz .Lvmx_no_l1d
    mov $0x10B, %ecx      /* IA32_FLUSH_CMD */
    mov $1, %eax
    xor %edx, %edx
    wrmsr
    mov (%rsp), %rcx      /* reload regs */
.Lvmx_no_l1d:
    test %r9d, %r9d
    jz .Lvmx_do_launch

    VMX_LOAD_GPRS
    cmpl $0, g_vm_md_clear(%rip)
    jz .Lvmx_resume
    verw g_vm_verw_sel(%rip)
.Lvmx_resume:
    vmresume
    jmp .Lvmx_fail

.Lvmx_do_launch:
    VMX_LOAD_GPRS
    cmpl $0, g_vm_md_clear(%rip)
    jz .Lvmx_launch
    verw g_vm_verw_sel(%rip)
.Lvmx_launch:
    vmlaunch

.Lvmx_fail:
    popq %rcx
    xor %eax, %eax
    xor %ecx, %ecx
    xor %edx, %edx
    xor %r8d, %r8d
    xor %r9d, %r9d
    xor %r10d, %r10d
    xor %r11d, %r11d
    popq %r15
    popq %r14
    popq %r13
    popq %r12
    popq %rsi
    popq %rdi
    popq %rbp
    popq %rbx
    ret

hal_vmx_vmexit_entry:
    xchg %rcx, (%rsp)     /* rcx = regs, (%rsp) = guest rcx */
    mov %rax, 0x00(%rcx)
    mov %rbx, 0x08(%rcx)
    mov %rdx, 0x18(%rcx)
    mov %rsi, 0x20(%rcx)
    mov %rdi, 0x28(%rcx)
    mov %rbp, 0x30(%rcx)
    mov %r8,  0x38(%rcx)
    mov %r9,  0x40(%rcx)
    mov %r10, 0x48(%rcx)
    mov %r11, 0x50(%rcx)
    mov %r12, 0x58(%rcx)
    mov %r13, 0x60(%rcx)
    mov %r14, 0x68(%rcx)
    mov %r15, 0x70(%rcx)
    popq %rax             /* guest rcx */
    mov %rax, 0x10(%rcx)

    FILL_RSB
    xor %ecx, %ecx
    xor %edx, %edx
    xor %r8d, %r8d
    xor %r9d, %r9d
    xor %r10d, %r10d
    xor %r11d, %r11d

    popq %r15
    popq %r14
    popq %r13
    popq %r12
    popq %rsi
    popq %rdi
    popq %rbp
    popq %rbx
    mov $1, %eax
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

/*
 * ACPI S3 Suspend-to-RAM entry & resume (MS x64 ABI).
 * int32_t hal_s3_suspend_enter(S3Context64* ctx, uint16_t pm1a_cnt, uint16_t pm1a_val,
 *                              uint16_t pm1b_cnt, uint16_t pm1b_val);
 * Returns 0 on S3 resume (via hal_s3_resume_entry), or -1 if hardware ignored SLP_EN.
 */
.global hal_s3_suspend_enter
.global hal_s3_resume_entry
hal_s3_suspend_enter:
    cli
    mov %rbx, 0x00(%rcx)
    mov %rbp, 0x08(%rcx)
    mov %rdi, 0x10(%rcx)
    mov %rsi, 0x18(%rcx)
    mov %r12, 0x20(%rcx)
    mov %r13, 0x28(%rcx)
    mov %r14, 0x30(%rcx)
    mov %r15, 0x38(%rcx)
    mov %rsp, 0x40(%rcx)
    pushfq
    popq %rax
    mov %rax, 0x48(%rcx)
    mov %cr0, %rax
    mov %rax, 0x50(%rcx)
    mov %cr3, %rax
    mov %rax, 0x58(%rcx)
    mov %cr4, %rax
    mov %rax, 0x60(%rcx)
    sgdt 0x68(%rcx)
    sidt 0x78(%rcx)

    movzwl 40(%rsp), %r10d    /* pm1b_val */
    wbinvd

    mov %r8w, %ax
    outw %ax, %dx             /* PM1a_CNT = (SLP_TYPa << 10) | SLP_EN */
    test %r9w, %r9w
    jz .Ls3_wait64
    mov %r9w, %dx
    mov %r10w, %ax
    outw %ax, %dx             /* PM1b_CNT = (SLP_TYPb << 10) | SLP_EN */
.Ls3_wait64:
    mov $0x4000000, %ecx
.Ls3_spin64:
    pause
    dec %ecx
    jnz .Ls3_spin64
    mov $-1, %eax
    ret

hal_s3_resume_entry:
    cli
    cld
    mov 0x60(%rcx), %rax
    mov %rax, %cr4
    mov 0x58(%rcx), %rax
    mov %rax, %cr3
    mov 0x50(%rcx), %rax
    mov %rax, %cr0
    lgdt 0x68(%rcx)
    lidt 0x78(%rcx)

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    xor %eax, %eax
    mov %ax, %fs
    mov %ax, %gs

    pushq $0x08
    lea .Ls3_cs64(%rip), %rax
    pushq %rax
    lretq
.Ls3_cs64:
    mov 0x40(%rcx), %rsp
    mov 0x00(%rcx), %rbx
    mov 0x08(%rcx), %rbp
    mov 0x10(%rcx), %rdi
    mov 0x18(%rcx), %rsi
    mov 0x20(%rcx), %r12
    mov 0x28(%rcx), %r13
    mov 0x30(%rcx), %r14
    mov 0x38(%rcx), %r15
    mov 0x48(%rcx), %rax
    and $~0x200, %rax
    pushq %rax
    popfq
    xor %eax, %eax
    ret

/*
 * ACPI S4 (Suspend-to-Disk) context save/resume and physical page restore trampoline.
 * int32_t hal_s4_save_context(S3Context64* ctx): returns 0 when saving, 1 when resumed via hal_s4_resume_entry.
 */
.global hal_s4_save_context
.global hal_s4_resume_entry
.global hal_s4_restore_trampoline_start
.global hal_s4_restore_trampoline_end

hal_s4_save_context:
    cli
    mov %rbx, 0x00(%rcx)
    mov %rbp, 0x08(%rcx)
    mov %rdi, 0x10(%rcx)
    mov %rsi, 0x18(%rcx)
    mov %r12, 0x20(%rcx)
    mov %r13, 0x28(%rcx)
    mov %r14, 0x30(%rcx)
    mov %r15, 0x38(%rcx)
    lea 8(%rsp), %rax          /* caller's RSP after ret */
    mov %rax, 0x40(%rcx)
    mov 0(%rsp), %rax          /* caller's return RIP */
    mov %rax, 0x88(%rcx)
    pushfq
    popq %rax
    mov %rax, 0x48(%rcx)
    mov %cr0, %rax
    mov %rax, 0x50(%rcx)
    mov %cr3, %rax
    mov %rax, 0x58(%rcx)
    mov %cr4, %rax
    mov %rax, 0x60(%rcx)
    sgdt 0x68(%rcx)
    sidt 0x78(%rcx)
    xor %eax, %eax
    ret

hal_s4_resume_entry:
    cli
    cld
    mov 0x60(%rcx), %rax
    mov %rax, %cr4
    mov 0x58(%rcx), %rax
    mov %rax, %cr3
    mov 0x50(%rcx), %rax
    mov %rax, %cr0
    lgdt 0x68(%rcx)
    lidt 0x78(%rcx)

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    xor %eax, %eax
    mov %ax, %fs
    mov %ax, %gs

    pushq $0x08
    lea .Ls4_cs64(%rip), %rax
    pushq %rax
    lretq
.Ls4_cs64:
    mov 0x40(%rcx), %rsp
    mov 0x88(%rcx), %rdx       /* saved return RIP */
    mov 0x00(%rcx), %rbx
    mov 0x08(%rcx), %rbp
    mov 0x10(%rcx), %rdi
    mov 0x18(%rcx), %rsi
    mov 0x20(%rcx), %r12
    mov 0x28(%rcx), %r13
    mov 0x30(%rcx), %r14
    mov 0x38(%rcx), %r15
    mov 0x48(%rcx), %rax
    and $~0x200, %rax
    pushq %rax
    popfq
    mov $1, %eax
    jmp *%rdx

/* Position-independent S4 page-copy trampoline copied to physical 0x8000 (mailbox at 0x8F00). */
hal_s4_restore_trampoline_start:
    cli
    cld
    mov $0x8F00, %rbx
    mov %cr4, %rax
    and $~(1 << 7), %rax       /* clear CR4.PGE to flush all Boot #2 global TLB entries & PCIDs */
    mov %rax, %cr4
    mov 0x00(%rbx), %rax       /* safe_cr3 (identity-maps all RAM, RWX) */
    mov %rax, %cr3
    mov $0x8EF0, %rsp
    mov 0x08(%rbx), %r8        /* ops_pa (page-chained S4CopyOp[]) */
    mov 0x10(%rbx), %r9        /* op_count */
.Ls4_loop64:
    test %r9, %r9
    jz .Ls4_done64
    mov 0x00(%r8), %rsi        /* src_pa (0 = zero-fill, or next ops page PA if dst == ~0) */
    mov 0x08(%r8), %rdi        /* dst_pa (~0 = chain to next ops page) */
    cmp $-1, %rdi
    je .Ls4_chain64
    mov $512, %rcx             /* 512 * 8 = 4096 bytes */
    test %rsi, %rsi
    jz .Ls4_zero64
    rep movsq
    jmp .Ls4_next64
.Ls4_zero64:
    xor %eax, %eax
    rep stosq
.Ls4_next64:
    add $16, %r8
    dec %r9
    jmp .Ls4_loop64
.Ls4_chain64:
    mov %rsi, %r8
    jmp .Ls4_loop64
.Ls4_done64:
    wbinvd
    mov 0x18(%rbx), %rax       /* resume_cr3 (Boot #1's kernel CR3) */
    mov %rax, %cr3
    mov 0x28(%rbx), %rcx       /* resume_ctx (&g_s3_ctx, MS x64 arg 0) */
    mov 0x20(%rbx), %rax       /* resume_entry (hal_s4_resume_entry) */
    jmp *%rax
hal_s4_restore_trampoline_end:

/*
 * x86_64 32-bit compatibility-mode Ring-3 VM backend (kVmCapUser32) entry & trap trampoline.
 * Runs in the higher-half direct-map alias (kDirectBase = 0xFFFF800000000000) while vm_cr3 is active
 * because vm_cr3 replaces PML4[0] (0..4 GiB) with the 32-bit guest's isolated page tables.
 *
 * User32TrapFrame* hal_user32_enter(const User32EntryRegs* regs_hi, uint64_t vm_cr3, uint64_t host_cr3)
 * MS x64 ABI: rcx = regs_hi (kDirectBase-aliased), rdx = vm_cr3, r8 = host_cr3.
 * Caller has set IA32_GS_BASE = kDirectBase + &Cpu, IA32_KERNEL_GS_BASE = 0, high-half GDTR/IDTR/TR/LDTR.
 *
 * User32EntryRegs offsets:
 *   0x00:rax, 0x08:rbx, 0x10:rcx, 0x18:rdx, 0x20:rsi, 0x28:rdi, 0x30:rbp,
 *   0x38:rip, 0x40:cs,  0x48:rflags, 0x50:rsp, 0x58:ss,
 *   0x60:es,  0x68:ds,  0x70:fs,  0x78:gs
 */
.code64
.balign 16
hal_user32_enter:
    pushq %rbx
    pushq %rbp
    pushq %rdi
    pushq %rsi
    pushq %r12
    pushq %r13
    pushq %r14
    pushq %r15
    pushfq
    cli

    movq %r8,  %gs:40          /* Cpu::user32_host_cr3 (store BEFORE host_rsp!) */
    movq %rsp, %gs:32          /* Cpu::user32_host_rsp */

    /* Jump into higher-half direct-map alias before switching CR3 away from the low identity map. */
    movabs $0xFFFF800000000000, %r10
    lea .Luser32_enter_hi(%rip), %r11
    addq %r10, %r11
    addq %r10, %rsp
    jmp *%r11

.Luser32_enter_hi:
    movq %rdx, %cr3            /* load isolated guest 4-level page table */

    pushq 0x58(%rcx)           /* ss */
    pushq 0x50(%rcx)           /* rsp (zero-extended 32-bit esp) */
    pushq 0x48(%rcx)           /* rflags */
    pushq 0x40(%rcx)           /* cs (32-bit compatibility Ring-3 code selector) */
    pushq 0x38(%rcx)           /* rip (zero-extended 32-bit eip) */

    /* Load guest es, fs, ds before swapgs (none of these touch IA32_GS_BASE). */
    mov 0x60(%rcx), %ax
    mov %ax, %es
    mov 0x70(%rcx), %ax
    mov %ax, %fs
    mov 0x68(%rcx), %ax
    mov %ax, %ds

    mov 0x78(%rcx), %r11       /* guest gs selector */
    mov 0x00(%rcx), %rax
    mov 0x08(%rcx), %rbx
    mov 0x18(%rcx), %rdx
    mov 0x20(%rcx), %rsi
    mov 0x28(%rcx), %rdi
    mov 0x30(%rcx), %rbp
    mov 0x10(%rcx), %rcx
    xor %r8d, %r8d
    xor %r9d, %r9d
    xor %r10d, %r10d
    xor %r12d, %r12d
    xor %r13d, %r13d
    xor %r14d, %r14d
    xor %r15d, %r15d

    swapgs                     /* park kDirectBase+&Cpu in IA32_KERNEL_GS_BASE */
.Luser32_after_swapgs:
    mov %r11w, %gs
    xor %r11d, %r11d
    iretq
.Luser32_after_iret:

/* 256 vector entry stubs for g_user32_idt (16 bytes each), entered via kDirectBase alias. */
.balign 16
hal_user32_stubs:
.set u32_vec, 0
.rept 256
    .balign 16
    .if !(u32_vec == 8 || (u32_vec >= 10 && u32_vec <= 14) || u32_vec == 17 || u32_vec == 21 || u32_vec == 29 || u32_vec == 30)
    pushq $0
    .endif
    pushq $u32_vec
    jmp hal_user32_trap_common
    .set u32_vec, u32_vec + 1
.endr

.balign 16
hal_user32_trap_common:
    testb $3, 24(%rsp)         /* came from Ring 3? */
    jnz .Luser32_from_r3
    /* Ring-0 fault during segment load/iretq or NMI/#MC: ensure kernel GS base before restoring host CR3. */
    pushq %rax
    lea .Luser32_after_swapgs(%rip), %rax
    cmpq %rax, 24(%rsp)        /* 16 + 8 = rip */
    jb .Luser32_r0_noswap
    lea .Luser32_after_iret(%rip), %rax
    cmpq %rax, 24(%rsp)
    jae .Luser32_r0_noswap
    swapgs
.Luser32_r0_noswap:
    cmpq $0, %gs:32            /* inside hal_user32_enter? */
    jne .Luser32_r0_inside
    /* Ring-0 trap outside hal_user32_enter: already on host CR3 & kernel stack. */
    cmpq $2, 8(%rsp)           /* NMI? Resume Ring-0 & unblock NMI latch cleanly */
    je .Luser32_r0_outside_nmi
.Luser32_r0_fatal_halt:
    cli
    hlt
    jmp .Luser32_r0_fatal_halt
.Luser32_r0_outside_nmi:
    popq %rax
    addq $16, %rsp             /* pop u32_vec + error_code */
    iretq
.Luser32_r0_inside:
    popq %rax
    movq (%rsp), %r8           /* pushed u32_vec */
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    xor %eax, %eax
    mov %ax, %fs
    movq %gs:40, %rcx          /* host_cr3 */
    movq %gs:32, %rdx          /* host_rsp */
    movq $0, %gs:32
    movq %rcx, %cr3
    movq %rdx, %rsp
    xor %eax, %eax             /* default nullptr -> #GP exit */
    cmpq $2, %r8               /* NMI? */
    je .Luser32_r0_host_vec
    cmpq $8, %r8               /* #DF? */
    je .Luser32_r0_host_vec
    cmpq $18, %r8              /* #MC? */
    jne .Luser32_ret
.Luser32_r0_host_vec:
    movq %r8, %rax             /* small integer 1..255 -> deferred host exception */
    cmpq $2, %r8
    jne .Luser32_ret
    /* Unblock hardware NMI latch via self-targeting iretq before returning. */
    movq %rsp, %rcx
    pushq $0x10
    pushq %rcx
    pushfq
    pushq $0x08
    lea .Luser32_ret(%rip), %rcx
    pushq %rcx
    iretq
.Luser32_ret:
    popfq
    popq %r15
    popq %r14
    popq %r13
    popq %r12
    popq %rsi
    popq %rdi
    popq %rbp
    popq %rbx
    ret

.Luser32_from_r3:
    swapgs                     /* restore IA32_GS_BASE = kDirectBase + &Cpu */
    pushq $0x2                 /* clear DF, NT, TF, IF, and SMAP AC */
    popfq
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

    xor %eax, %eax
    mov %ds, %ax
    pushq %rax
    mov %es, %ax
    pushq %rax
    mov %fs, %ax
    pushq %rax
    mov %gs, %ax               /* reading %gs selector preserves IA32_GS_BASE */
    pushq %rax

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    xor %eax, %eax
    mov %ax, %fs

    movq %rsp, %rax            /* return User32TrapFrame* (kDirectBase-aliased) */
    movq 152(%rsp), %r8        /* f->vector */
    movq %gs:40, %rcx          /* host_cr3 */
    movq %gs:32, %rdx          /* host_rsp */
    movq $0, %gs:32
    movq %rcx, %cr3            /* restore host page tables */
    movq %rdx, %rsp            /* restore original host stack */
    cmpq $2, %r8               /* NMI from Ring 3? Unblock hardware NMI latch */
    jne .Luser32_ret
    movq %rsp, %rcx
    pushq $0x10
    pushq %rcx
    pushfq
    pushq $0x08
    lea .Luser32_ret(%rip), %rcx
    pushq %rcx
    iretq
