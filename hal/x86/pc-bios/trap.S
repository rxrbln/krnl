/* x86 32-bit IDT stubs and ring-3 trap entry/exit */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .text, "ax"
.code32

.global hal_gdt_flush
.global hal_enter_user_mode_asm
.global hal_resume_user_frame_asm
.global hal_syscall_entry
.global hal_sysenter_entry
.global hal_amd_syscall_entry
.global hal_amd_kstack
.global hal_ipi_entry
.global hal_lapic_timer_entry
.global hal_spurious_entry
.global hal_exception_entries
.global hal_ap_trampoline_start
.global hal_ap_trampoline_end
.global hal_rdmsr_safe
.global hal_rdmsr_insn
.global hal_rdmsr_fault
.global hal_wrmsr_safe
.global hal_wrmsr_insn
.global hal_vm86_enter
.global hal_vm86_return
.global hal_vmx_vmenter
.global hal_vmx_vmexit_entry

/* void hal_gdt_flush(uint32_t gdt_ptr_addr) */
hal_gdt_flush:
    mov 4(%esp), %eax
    lgdt (%eax)
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %fs
    mov %ax, %gs
    mov %ax, %ss
    ljmp $0x08, $.Lgdt_done
.Lgdt_done:
    ret

/* void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp) */
hal_enter_user_mode_asm:
    mov 4(%esp), %eax     /* entry */
    mov 8(%esp), %ecx     /* user_sp */

    mov $0x23, %dx        /* Ring 3 data selector (0x20 | 3) */
    mov %dx, %ds
    mov %dx, %es
    mov %dx, %fs
    mov %dx, %gs

    pushl $0x23           /* SS */
    pushl %ecx            /* ESP */
    pushl $0x00000202     /* EFLAGS: IF=1, IOPL=0, reserved bit 1=1 */
    pushl $0x1B           /* CS: Ring 3 code selector (0x18 | 3) */
    pushl %eax            /* EIP */
    xor %eax, %eax
    xor %ebx, %ebx
    xor %ecx, %ecx
    xor %edx, %edx
    xor %esi, %esi
    xor %edi, %edi
    xor %ebp, %ebp
    iret

/*
 * Resume any saved 32-bit TrapFrame onto kstack_top - 76 and iret to Ring 3.
 * cdecl: 4(%esp) = const TrapFrame* tf, 8(%esp) = uint32_t kstack_top.
 */
hal_resume_user_frame_asm:
    cli
    mov 4(%esp), %esi     /* src TrapFrame* */
    mov 8(%esp), %edx     /* kstack_top */
    sub $76, %edx         /* sizeof(TrapFrame) == 19 * 4 == 76 */
    mov %edx, %esp
    mov %esp, %edi
    mov $19, %ecx
    cld
    rep movsl
    pop %gs
    pop %fs
    pop %es
    pop %ds
    popa
    add $8, %esp          /* pop vector + error_code */
    iret

/*
 * Common trap frame (pushed onto Ring-0 stack):
 *   gs, fs, es, ds
 *   edi, esi, ebp, esp_dummy, ebx, edx, ecx, eax  (pusha)
 *   vector, error_code
 *   eip, cs, eflags, [user_esp, user_ss]          (pushed by CPU)
 */
/* Entries of the interrupt vectors 0x20..0xEF, 16 bytes each */
.balign 16
.global hal_vector_entries
hal_vector_entries:
.set vec, 0x20
.rept 0xF0 - 0x20
    .balign 16
    pushl $0
    pushl $vec
    jmp hal_trap_common
    .set vec, vec + 1
.endr

hal_syscall_entry:
    pushl $0              /* dummy error code */
    pushl $0x80           /* vector 0x80 = syscall */
    jmp hal_trap_common

/* Byte offset of Cpu::vm86_host_esp above &Cpu::stack[sizeof(Cpu::stack)] (checked by static_assert in hal.cc). */
.equ CPU_VM86_HOST_ESP_OFF, 0

/*
 * Intel/AMD 32-bit SYSENTER entry (vDSO at 0xFF000000):
 *   eax = num, ebx = arg0, ecx = arg1, edx = user_eip (0xFF00000A), ebp = user_esp
 */
hal_sysenter_entry:
    cmpl $0, %ss:CPU_VM86_HOST_ESP_OFF(%esp)
    jne .Lsysenter_from_vm
    pushl $0x23           /* user_ss */
    pushl %ebp            /* user_esp */
    pushfl                /* eflags */
    orl $0x200, (%esp)    /* user IF=1 */
    pushl $0x1B           /* user_cs */
    pushl %edx            /* user_eip */
    pushl $0              /* error_code */
    pushl $0x80           /* vector 0x80 = syscall */
    pushl $0x2            /* clear live NT, AC, DF, TF, IF before Ring-0 execution */
    popfl
    pusha
    push %ds
    push %es
    push %fs
    push %gs
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    push %esp
    call hal_trap_handler
    add $4, %esp
    /* Fast SYSEXIT only if returning to vDSO sysenter caller with CS=0x1B, TF=0, IOPL=0 */
    cmpl $0x1B, 60(%esp)
    jne .Lfast_iret
    testl $0x3100, 64(%esp)
    jnz .Lfast_iret
    cmpl $0xFF00000A, 56(%esp)
    jne .Lfast_iret
    pop %gs
    pop %fs
    pop %es
    pop %ds
    popa
    mov 8(%esp), %edx     /* user_eip */
    mov 20(%esp), %ecx    /* user_esp */
    sti
    sysexit

/*
 * AMD K6-2/K6-III/K7 32-bit SYSCALL entry (vDSO at 0xFF000000):
 *   eax = num, ebx = arg0, edx = arg1, ecx = user_eip (0xFF000004), esp = user_esp
 */
hal_amd_syscall_entry:
    xchg %esp, %ss:hal_amd_kstack
    cmpl $0, %ss:CPU_VM86_HOST_ESP_OFF(%esp)
    jne .Lamd_syscall_from_vm
    pushl $0x23           /* user_ss */
    pushl %ss:hal_amd_kstack /* user_esp */
    pushfl
    orl $0x200, (%esp)    /* user IF=1 */
    pushl $0x1B           /* user_cs */
    pushl %ecx            /* user_eip */
    pushl $0              /* error_code */
    pushl $0x80           /* vector 0x80 = syscall */
    mov %esp, %ecx
    add $28, %ecx
    mov %ecx, %ss:hal_amd_kstack
    mov %edx, %ecx        /* restore arg1 into ecx for TrapFrame */
    pushl $0x2            /* clear live NT, AC, DF, TF, IF before Ring-0 execution */
    popfl
    pusha
    push %ds
    push %es
    push %fs
    push %gs
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    push %esp
    call hal_trap_handler
    add $4, %esp
    /* Fast SYSRET only if returning to vDSO syscall caller with CS=0x1B, TF=0, IOPL=0 */
    cmpl $0x1B, 60(%esp)
    jne .Lfast_iret
    testl $0x3100, 64(%esp)
    jnz .Lfast_iret
    cmpl $0xFF000004, 56(%esp)
    jne .Lfast_iret
    pop %gs
    pop %fs
    pop %es
    pop %ds
    popa
    mov 8(%esp), %ecx     /* user_eip */
    mov 20(%esp), %esp    /* user_esp (IF=0, sysret sets IF=1 atomically) */
    sysret

.Lfast_iret:
    pop %gs
    pop %fs
    pop %es
    pop %ds
    popa
    add $8, %esp
    iret

/* Guest in VM86/ring-3 executed SYSENTER or AMD SYSCALL: bounce back to vm86_run() as #GP(0) without touching cpu.stack. */
.Lamd_syscall_from_vm:
    mov %esp, %ss:hal_amd_kstack
.Lsysenter_from_vm:
    cld
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    xor %eax, %eax
    mov %ax, %fs
    mov %ax, %gs
    mov %ss:CPU_VM86_HOST_ESP_OFF(%esp), %ecx
    movl $0, %ss:CPU_VM86_HOST_ESP_OFF(%esp)
    jmp .Lvm86_return_regs

.section .data
.balign 4
hal_amd_kstack:
    .long 0
.section .text, "ax"

hal_ipi_entry:
    pushl $0
    pushl $0xF0           /* vector 0xF0 = cross-core IPI */
    jmp hal_trap_common

hal_lapic_timer_entry:
    pushl $0
    pushl $0xF1           /* vector 0xF1 = per-CPU LAPIC timer */
    jmp hal_trap_common

hal_spurious_entry:
    iret

/* Entries of the exceptions 0..31, 16 bytes each */
.balign 16
hal_exception_entries:
.set vec, 0
.rept 32
    .balign 16
    .if !(vec == 8 || (vec >= 10 && vec <= 14) || vec == 17 || vec == 21 || vec == 29 || vec == 30)
    pushl $0              /* the CPU pushes no error code */
    .endif
    pushl $vec
    jmp hal_trap_common
    .set vec, vec + 1
.endr

hal_trap_common:
    pushl $0x2            /* clear DF, NT, TF, IF, and SMAP AC on IDT entry */
    popfl
    pusha
    push %ds
    push %es
    push %fs
    push %gs

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es

    /* Harden NMI/#MC landing in .Lvm_ring3_espfix while %ss == kGdtEspFix*8: convert %esp to flat linear address. */
    mov %ss, %ax
    cmp $0x10, %ax
    jne .Ltrap_espfix
.Ltrap_call:
    push %esp
    call hal_trap_handler
    add $4, %esp

    pop %gs
    pop %fs
    pop %es
    pop %ds
    popa
    add $8, %esp          /* pop vector + error_code */
    iret

.Ltrap_espfix:
    addl %ss:0, %esp      /* %ss:0 holds flat linear base of Cpu::vm86_stack */
    mov $0x10, %ax
    mov %ax, %ss
    jmp .Ltrap_call

/*
 * int hal_rdmsr_safe(uint32_t msr, uint64_t* out), cdecl.
 * A #GP at hal_rdmsr_insn resumes at hal_rdmsr_fault (hal_trap_handler fixup).
 */
hal_rdmsr_safe:
    mov 4(%esp), %ecx
hal_rdmsr_insn:
    rdmsr
    mov 8(%esp), %ecx
    mov %eax, (%ecx)
    mov %edx, 4(%ecx)
    xor %eax, %eax
    ret
hal_rdmsr_fault:
    mov $1, %eax
    ret

/* int hal_wrmsr_safe(uint32_t msr, uint64_t value), cdecl; faults as above. */
hal_wrmsr_safe:
    mov 4(%esp), %ecx
    mov 8(%esp), %eax
    mov 12(%esp), %edx
hal_wrmsr_insn:
    wrmsr
    xor %eax, %eax
    ret

/*
 * bool hal_vmx_vmenter(VmxGuestRegs* regs, uint32_t launched, uintptr_t* host_rsp_cache), as on x86_64:
 * the registers are the low halves of 8-byte slots. False if the entry fails.
 */
hal_vmx_vmenter:
    push %ebp
    push %ebx
    push %esi
    push %edi
    pushl 20(%esp)        /* 0(%esp): regs */
    mov 32(%esp), %edx    /* host_rsp_cache */
    cmp %esp, (%edx)
    je .Lvmx_rsp_ok
    mov $0x6C14, %eax     /* VMCS_HOST_RSP */
    vmwrite %esp, %eax
    mov %esp, (%edx)
.Lvmx_rsp_ok:

    mov (%esp), %ecx
    cmpl $0, 28(%esp)     /* launched; the MOVs keep the flags */
    mov 0x00(%ecx), %eax
    mov 0x08(%ecx), %ebx
    mov 0x18(%ecx), %edx
    mov 0x20(%ecx), %esi
    mov 0x28(%ecx), %edi
    mov 0x30(%ecx), %ebp
    mov 0x10(%ecx), %ecx
    jz .Lvmx_launch
    vmresume
    jmp .Lvmx_fail
.Lvmx_launch:
    vmlaunch
.Lvmx_fail:
    pop %ecx
    xor %eax, %eax
    xor %ecx, %ecx
    xor %edx, %edx
    jmp .Lvmx_return

hal_vmx_vmexit_entry:
    xchg %ecx, (%esp)     /* ecx = regs, 0(%esp) = guest ecx */
    mov %eax, 0x00(%ecx)
    mov %ebx, 0x08(%ecx)
    mov %edx, 0x18(%ecx)
    mov %esi, 0x20(%ecx)
    mov %edi, 0x28(%ecx)
    mov %ebp, 0x30(%ecx)
    popl 0x10(%ecx)
    /* 32-entry RSB fill to mitigate Spectre-RSB on VM-exit */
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
    add $8, %esp
    dec %eax
    jnz 90b
    xor %ecx, %ecx
    xor %edx, %edx
    mov $1, %eax
.Lvmx_return:
    pop %edi
    pop %esi
    pop %ebx
    pop %ebp
    ret

/*
 * Vm86TrapFrame* hal_vm86_enter(const Vm86EntryRegs* regs, uint32_t* host_esp_slot, uint32_t espfix_ss)
 * cdecl: 4(%esp)=regs, 8(%esp)=host_esp_slot, 12(%esp)=espfix_ss.
 * Saves host callee-saved regs + ESP and enters VM86/ring-3 via IRET (caller already loaded vm_cr3).
 * Vm86EntryRegs layout (dwords):
 *   0:eax, 4:ebx, 8:ecx, 12:edx, 16:esi, 20:edi, 24:ebp,
 *   28:eip, 32:cs, 36:eflags, 40:esp, 44:ss, 48:es, 52:ds, 56:fs, 60:gs
 */
hal_vm86_enter:
    push %ebp
    push %ebx
    push %esi
    push %edi
    pushfl
    cli
    mov 24(%esp), %eax    /* regs */
    mov 28(%esp), %edx    /* host_esp_slot */
    mov 32(%esp), %esi    /* espfix_ss (0 or kGdtEspFix*8) */
    mov %esp, (%edx)      /* save host_esp for hal_vm86_return */

    testl $0x20000, 36(%eax)
    jz .Lvm_ring3

    /* Push 9-dword hardware VM86 iret frame */
    pushl 60(%eax)        /* gs */
    pushl 56(%eax)        /* fs */
    pushl 52(%eax)        /* ds */
    pushl 48(%eax)        /* es */
    pushl 44(%eax)        /* ss */
    pushl 40(%eax)        /* esp */
    pushl 36(%eax)        /* eflags (VM=1, IF=1, IOPL=0) */
    pushl 32(%eax)        /* cs */
    pushl 28(%eax)        /* eip */

    mov 4(%eax), %ebx
    mov 8(%eax), %ecx
    mov 12(%eax), %edx
    mov 16(%eax), %esi
    mov 20(%eax), %edi
    mov 24(%eax), %ebp
    mov 0(%eax), %eax
    iret

.Lvm_ring3:               /* protected mode: vm_can_enter() has checked the selectors */
    testl %esi, %esi
    jnz .Lvm_ring3_espfix
    pushl 44(%eax)        /* ss */
    pushl 40(%eax)        /* esp */
    pushl 36(%eax)        /* eflags */
    pushl 32(%eax)        /* cs */
    pushl 28(%eax)        /* eip */
    mov 48(%eax), %es
    movzwl 56(%eax), %ebx
    testl %ebx, %ebx
    jz 1f
    mov %bx, %fs
1:
    movzwl 60(%eax), %ebx
    testl %ebx, %ebx
    jz 2f
    mov %bx, %gs
2:
    mov 4(%eax), %ebx
    mov 8(%eax), %ecx
    mov 12(%eax), %edx
    mov 16(%eax), %esi
    mov 20(%eax), %edi
    mov 24(%eax), %ebp
    pushl 52(%eax)        /* ds */
    mov 0(%eax), %eax
    pop %ds
    iret

.Lvm_ring3_espfix:        /* 16-bit ring-3 SS: IRET from kGdtEspFix:0xE00 so ESP[31:16] == 0 */
    pushl %esi            /* 4(%esp): kGdtEspFix * 8 (selector for atomic LSS) */
    pushl $0xE00          /* 0(%esp): 0xE00 (offset for atomic LSS, leaves ~3.5 KiB stack headroom for NMI/#MC) */
    pushl 52(%eax)        /* guest ds */
    mov 48(%eax), %es
    movzwl 56(%eax), %ebx
    testl %ebx, %ebx
    jz 3f
    mov %bx, %fs
3:
    movzwl 60(%eax), %ebx
    testl %ebx, %ebx
    jz 4f
    mov %bx, %gs
4:
    mov 4(%eax), %ebx
    mov 8(%eax), %ecx
    mov 12(%eax), %edx
    mov 16(%eax), %esi
    mov 20(%eax), %edi
    mov 24(%eax), %ebp
    mov 0(%eax), %eax
    pop %ds
    lss (%esp), %esp      /* atomically switch SS=kGdtEspFix*8 and ESP=0xE00 */
    iret

/* [[noreturn]] void hal_vm86_return(uint32_t host_esp, Vm86TrapFrame* frame) */
hal_vm86_return:
    mov 4(%esp), %ecx     /* host_esp */
    mov 8(%esp), %eax     /* return value = Vm86TrapFrame* */
.Lvm86_return_regs:
    mov %ecx, %esp
    popfl
    pop %edi
    pop %esi
    pop %ebx
    pop %ebp
    ret

/*
 * 16-bit -> 32-bit AP startup trampoline, copied to physical 0x8000 by cpu_start().
 * Boot parameters placed by BSP at 0x8F00..0x8F1B:
 *   0x8F00: kernel CR3 (g_kern_pd)
 *   0x8F04: CR4 bits (PSE | optional PGE/SMEP/SMAP)
 *   0x8F08: AP boot ESP
 *   0x8F0C: hal_secondary_main
 *   0x8F10: entry (secondary_kernel_main)
 *   0x8F14: Cpu record of the started CPU
 *   0x8F18: set to 1 here once the parameters are read
 */
.align 16
hal_ap_trampoline_start:
.code16
    cli
    cld
    xor %ax, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %ss
    lgdt (0x8000 + (.Lap_gdtr - hal_ap_trampoline_start))
    mov %cr0, %eax
    or $1, %eax
    mov %eax, %cr0
    ljmpl $0x08, $(0x8000 + (.Lap_pm32 - hal_ap_trampoline_start))

.code32
.Lap_pm32:
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %fs
    mov %ax, %gs
    mov %ax, %ss

    mov 0x8F00, %eax      /* kernel CR3 */
    mov %eax, %cr3
    mov %cr4, %eax
    or 0x8F04, %eax       /* PSE | optional PGE/SMEP/SMAP */
    mov %eax, %cr4
    mov %cr0, %eax
    and $0xFFFFFFF3, %eax
    or $0x80010022, %eax  /* PG | WP | NE | MP */
    mov %eax, %cr0
    fninit

    mov 0x8F08, %esp      /* AP boot stack */
    pushl 0x8F14          /* arg1: this CPU's record */
    pushl 0x8F10          /* arg0: entry */
    mov 0x8F0C, %eax      /* hal_secondary_main */
    movl $1, 0x8F18       /* the mailbox is free for the next CPU */
    call *%eax
.Lap_halt:
    cli
    hlt
    jmp .Lap_halt

.align 8
.Lap_gdt:
    .quad 0x0000000000000000
    .quad 0x00CF9A000000FFFF /* 0x08: 32-bit flat code */
    .quad 0x00CF92000000FFFF /* 0x10: 32-bit flat data */
.Lap_gdt_end:
.Lap_gdtr:
    .word (.Lap_gdt_end - .Lap_gdt - 1)
    .long (0x8000 + (.Lap_gdt - hal_ap_trampoline_start))
hal_ap_trampoline_end:

/*
 * kexec, copied to a page mapped at its physical address and entered there:
 * ebx = this page, esi = payload, ecx = its bytes, edx = entry, edi = Multiboot information
 */
.global hal_reboot_start, hal_reboot_end
hal_reboot_start:
    cli
    cld
    lea 4096(%ebx), %esp
    lea (.Lreboot_gdt - hal_reboot_start)(%ebx), %eax
    mov %eax, (.Lreboot_gdtr - hal_reboot_start + 2)(%ebx)
    lgdt (.Lreboot_gdtr - hal_reboot_start)(%ebx)
    pushl $0x08
    lea (.Lreboot_flat - hal_reboot_start)(%ebx), %eax
    push %eax
    lret
.Lreboot_flat:
    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %fs
    mov %ax, %gs
    mov %ax, %ss
    mov %cr0, %eax
    and $0x7FFAFFF1, %eax         /* PG, AM, WP, TS, EM and MP off */
    mov %eax, %cr0
    xor %eax, %eax
    mov %eax, %cr3
    /* eax is 0: the features of CR4 are for paging and tasks, _start sets PSE */
    mov %eax, %cr4
    mov %edi, %ebx
    mov $0x00100000, %edi         /* below the source, so a forward copy may overlap it */
    add $3, %ecx
    shr $2, %ecx
    rep movsl
    mov $0x2BADB002, %eax         /* Multiboot 1 magic */
    jmp *%edx
.align 8
.Lreboot_gdt:
    .quad 0, 0x00CF9A000000FFFF, 0x00CF92000000FFFF
.Lreboot_gdtr:
    .word 23
    .long 0
hal_reboot_end:

/*
 * ACPI S3 Suspend-to-RAM entry & resume (32-bit cdecl).
 * int32_t hal_s3_suspend_enter(S3Context32* ctx, uint32_t pm1a_cnt, uint32_t pm1a_val,
 *                              uint32_t pm1b_cnt, uint32_t pm1b_val);
 * Returns 0 on S3 resume (via hal_s3_resume_entry), or -1 if hardware ignored SLP_EN.
 */
.code32
.global hal_s3_suspend_enter, hal_s3_resume_entry
hal_s3_suspend_enter:
    cli
    mov 4(%esp), %ecx         /* ctx */
    mov %ebx, 0x00(%ecx)
    mov %esi, 0x04(%ecx)
    mov %edi, 0x08(%ecx)
    mov %ebp, 0x0C(%ecx)
    mov %esp, 0x10(%ecx)
    pushfl
    popl %eax
    mov %eax, 0x14(%ecx)
    mov %cr0, %eax
    mov %eax, 0x18(%ecx)
    mov %cr3, %eax
    mov %eax, 0x1C(%ecx)
    mov %cr4, %eax
    mov %eax, 0x20(%ecx)
    sgdt 0x24(%ecx)
    sidt 0x2C(%ecx)

    mov 8(%esp), %edx         /* pm1a_cnt */
    mov 12(%esp), %eax        /* pm1a_val */
    mov 16(%esp), %esi        /* pm1b_cnt */
    mov 20(%esp), %edi        /* pm1b_val */
    wbinvd

    outw %ax, %dx             /* PM1a_CNT */
    test %esi, %esi
    jz .Ls3_wait32
    mov %esi, %edx
    mov %edi, %eax
    outw %ax, %dx             /* PM1b_CNT */
.Ls3_wait32:
    mov $0x4000000, %eax
.Ls3_spin32:
    pause
    dec %eax
    jnz .Ls3_spin32
    mov 0x04(%ecx), %esi
    mov 0x08(%ecx), %edi
    mov $-1, %eax
    ret

hal_s3_resume_entry:
    cli
    cld
    mov 4(%esp), %ecx         /* S3Context32* ctx */
    mov 0x20(%ecx), %eax
    mov %eax, %cr4
    mov 0x1C(%ecx), %eax
    mov %eax, %cr3
    mov 0x18(%ecx), %eax
    mov %eax, %cr0
    lgdt 0x24(%ecx)
    lidt 0x2C(%ecx)

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %fs
    mov %ax, %gs
    mov %ax, %ss
    ljmp $0x08, $.Ls3_cs32
.Ls3_cs32:
    mov 0x10(%ecx), %esp
    mov 0x00(%ecx), %ebx
    mov 0x04(%ecx), %esi
    mov 0x08(%ecx), %edi
    mov 0x0C(%ecx), %ebp
    mov 0x14(%ecx), %eax
    and $~0x200, %eax
    pushl %eax
    popfl
    xor %eax, %eax
    ret

/*
 * ACPI S4 (Suspend-to-Disk) context save/resume and physical page restore trampoline.
 * int32_t hal_s4_save_context(S3Context32* ctx): returns 0 when saving, 1 when resumed via hal_s4_resume_entry.
 */
.global hal_s4_save_context, hal_s4_resume_entry
.global hal_s4_restore_trampoline_start, hal_s4_restore_trampoline_end

hal_s4_save_context:
    cli
    mov 4(%esp), %ecx
    mov %ebx, 0x00(%ecx)
    mov %esi, 0x04(%ecx)
    mov %edi, 0x08(%ecx)
    mov %ebp, 0x0C(%ecx)
    lea 4(%esp), %eax          /* caller's ESP after ret */
    mov %eax, 0x10(%ecx)
    mov 0(%esp), %eax          /* caller's return EIP */
    mov %eax, 0x34(%ecx)
    pushfl
    popl %eax
    mov %eax, 0x14(%ecx)
    mov %cr0, %eax
    mov %eax, 0x18(%ecx)
    mov %cr3, %eax
    mov %eax, 0x1C(%ecx)
    mov %cr4, %eax
    mov %eax, 0x20(%ecx)
    sgdt 0x24(%ecx)
    sidt 0x2C(%ecx)
    xor %eax, %eax
    ret

hal_s4_resume_entry:
    cli
    cld
    mov 4(%esp), %ecx
    mov 0x20(%ecx), %eax
    mov %eax, %cr4
    mov 0x1C(%ecx), %eax
    mov %eax, %cr3
    mov 0x18(%ecx), %eax
    mov %eax, %cr0
    lgdt 0x24(%ecx)
    lidt 0x2C(%ecx)

    mov $0x10, %ax
    mov %ax, %ds
    mov %ax, %es
    mov %ax, %fs
    mov %ax, %gs
    mov %ax, %ss
    ljmp $0x08, $.Ls4_cs32
.Ls4_cs32:
    mov 0x10(%ecx), %esp
    mov 0x34(%ecx), %edx       /* saved return EIP */
    mov 0x00(%ecx), %ebx
    mov 0x04(%ecx), %esi
    mov 0x08(%ecx), %edi
    mov 0x0C(%ecx), %ebp
    mov 0x14(%ecx), %eax
    and $~0x200, %eax
    pushl %eax
    popfl
    mov $1, %eax
    jmp *%edx

/* Position-independent S4 page-copy trampoline copied to physical 0x8000 (mailbox at 0x8F00). */
hal_s4_restore_trampoline_start:
    cli
    cld
    mov %cr0, %eax
    and $0x7FFFFFFF, %eax      /* disable paging for flat 32-bit physical copy */
    mov %eax, %cr0
    mov $0x8F00, %ebx
    mov $0x8EF0, %esp
    mov 0x00(%ebx), %edx       /* ops_pa (page-chained S4CopyOp[]) */
    mov 0x04(%ebx), %ebp       /* op_count */
.Ls4_loop32:
    test %ebp, %ebp
    jz .Ls4_done32
    mov 0x00(%edx), %esi       /* src_pa (0 = zero-fill, or next ops page PA if dst == ~0) */
    mov 0x08(%edx), %edi       /* dst_pa (~0 = chain to next ops page) */
    cmp $-1, %edi
    je .Ls4_chain32
    mov $1024, %ecx            /* 1024 * 4 = 4096 bytes */
    test %esi, %esi
    jz .Ls4_zero32
    rep movsl
    jmp .Ls4_next32
.Ls4_zero32:
    xor %eax, %eax
    rep stosl
.Ls4_next32:
    add $16, %edx
    dec %ebp
    jmp .Ls4_loop32
.Ls4_chain32:
    mov %esi, %edx
    jmp .Ls4_loop32
.Ls4_done32:
    wbinvd
    mov 0x08(%ebx), %eax       /* resume_cr3 (Boot #1's g_kern_pd with [0] identity-mapped) */
    mov %eax, %cr3
    mov %cr0, %eax
    or  $0x80000000, %eax      /* re-enable paging */
    mov %eax, %cr0
    pushl 0x10(%ebx)           /* resume_ctx */
    pushl $0
    mov 0x0C(%ebx), %eax       /* resume_entry (hal_s4_resume_entry) */
    jmp *%eax
hal_s4_restore_trampoline_end:
