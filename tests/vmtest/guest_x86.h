// Self-test of the VM interface on x86: real mode, VM86 0F system ops, and ring-3 protected mode (espfix32 / DPMI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

constexpr uint32_t kGuestCap = abi::kVmCapRealMode;
constexpr uint64_t kGuestBase = 0;

inline uint64_t make_x86_desc(uint32_t base, uint32_t limit, uint8_t access, uint8_t flags) {
    return (static_cast<uint64_t>(limit & 0xFFFFu)) |
           (static_cast<uint64_t>(base & 0xFFFFFFu) << 16) |
           (static_cast<uint64_t>(access) << 40) |
           (static_cast<uint64_t>((limit >> 16) & 0xFu) << 48) |
           (static_cast<uint64_t>(flags & 0xFu) << 52) |
           (static_cast<uint64_t>(base >> 24) << 56);
}

inline bool run_real_mode_guest(abi::IoRing& ring, int32_t vm_fd, uint8_t* guest_mem, const abi::VmCaps& caps) {
    // INT 0x60 handler at 0000:1100: mov bx, 0x4242; iret
    static constexpr uint8_t kInt60Handler[] = {0xBB, 0x42, 0x42, 0xCF};
    memcpy(guest_mem + 0x1100, kInt60Handler, sizeof(kInt60Handler));
    const uint16_t ivt60[2] = {0x1100u, 0x0000u};
    memcpy(guest_mem + 0x60 * 4u, ivt60, sizeof(ivt60));

    // 16-bit real-mode guest at GPA 0x1000:
    //  1. Prints "Hi from VM!\n" to COM1 (0x3F8) and writes 0xCAFEBABE to [0x2000].
    //  2. Executes privileged 0F system ops that trap in VM86 (TOPBENCH regression):
    //     MOV EAX, CR0 (must report PE=0), INVD, WBINVD, CLTS, MOV EAX, DR0.
    //  3. Verifies CLI/STI/PUSHF/POPF virtual IF and software INT 0x60 + IRET.
    static constexpr uint8_t kGuestCode[] = {
        0xBE, 0x80, 0x10,                                     // mov si, 0x1080
        0xBA, 0xF8, 0x03,                                     // mov dx, 0x03F8
        0xAC,                                                 // .loop: lodsb
        0x84, 0xC0,                                           // test al, al
        0x74, 0x03,                                           // jz .done
        0xEE,                                                 // out dx, al
        0xEB, 0xF8,                                           // jmp .loop
        0x66, 0xC7, 0x06, 0x00, 0x20, 0xBE, 0xBA, 0xFE, 0xCA, // .done: mov dword [0x2000], 0xCAFEBABE
        0x0F, 0x20, 0xC0,                                     // mov eax, cr0 (TOPBENCH PE check)
        0x66, 0xA3, 0x04, 0x20,                               // mov [0x2004], eax
        0x0F, 0x08,                                           // invd
        0x0F, 0x09,                                           // wbinvd
        0x0F, 0x06,                                           // clts
        0x0F, 0x21, 0xC0,                                     // mov eax, dr0
        0x66, 0xA3, 0x08, 0x20,                               // mov [0x2008], eax
        0xFA, 0x9C, 0x59,                                     // cli; pushf; pop cx (IF=0)
        0xFB, 0x9C, 0x5A,                                     // sti; pushf; pop dx (IF=1)
        0x31, 0xDB,                                           // xor bx, bx
        0xCD, 0x60,                                           // int 0x60 -> bx=0x4242
        0xB8, 0x37, 0x13,                                     // mov ax, 0x1337
        0xF4,                                                 // hlt
    };
    static constexpr char kMsg[] = "Hi from VM!\n";
    memcpy(guest_mem + 0x1000, kGuestCode, sizeof(kGuestCode));
    memcpy(guest_mem + 0x1080, kMsg, sizeof(kMsg));

    abi::VmRegs regs{};
    if (vm_op(ring, vm_fd, abi::kVmGetRegs, &regs) != 0) {
        printf("[vmtest] kVmGetRegs failed\n");
        return false;
    }
    regs.rip = 0x1000ULL;
    regs.rsp = 0x7000ULL;
    regs.rflags = 0x2ULL;
    if (vm_op(ring, vm_fd, abi::kVmSetRegs, &regs) != 0) {
        printf("[vmtest] kVmSetRegs failed\n");
        return false;
    }

    char serial_out[64]{};
    size_t serial_len = 0;
    uint32_t exits = 0;
    bool halted = false;
    for (uint32_t step = 0; step < 64u; ++step) {
        abi::VmRun run{};
        const abi::VmExit& ex = run.exit;
        if (vm_op(ring, vm_fd, abi::kVmRun, &run) != 0) {
            printf("[vmtest] kVmRun failed at step %u\n", step);
            return false;
        }
        ++exits;
        if (ex.reason == abi::kVmExitIo) {
            if (!ex.io_is_in && ex.io_port == 0x3F8u && serial_len + 1u < sizeof(serial_out)) {
                serial_out[serial_len++] = static_cast<char>(ex.io_data & 0xFFu);
                serial_out[serial_len] = '\0';
            }
            continue;
        }
        if (ex.reason == abi::kVmExitHlt) {
            halted = true;
            break;
        }
        if (ex.reason == abi::kVmExitIntr) continue;
        printf("[vmtest] real-mode unexpected VMEXIT reason=%u vendor=0x%llx info1=0x%llx info2=0x%llx\n",
               ex.reason, static_cast<unsigned long long>(ex.vendor_code),
               static_cast<unsigned long long>(ex.vendor_info1), static_cast<unsigned long long>(ex.vendor_info2));
        return false;
    }

    abi::VmRegs end_regs{};
    (void)vm_op(ring, vm_fd, abi::kVmGetRegs, &end_regs);
    uint32_t magic = 0, cr0_read = 0xFFFFFFFFu;
    memcpy(&magic, guest_mem + 0x2000, sizeof(magic));
    memcpy(&cr0_read, guest_mem + 0x2004, sizeof(cr0_read));

    const bool ok = halted && (end_regs.rax & 0xFFFFu) == 0x1337u && (end_regs.rbx & 0xFFFFu) == 0x4242u &&
                    (end_regs.rcx & 0x200u) == 0u && (end_regs.rdx & 0x200u) == 0x200u &&
                    magic == 0xCAFEBABEu && (cr0_read & 1u) == 0u && strcmp(serial_out, kMsg) == 0;
    printf("[vmtest] real-mode: exits=%u halted=%u ax=0x%x bx=0x%x cx=0x%x dx=0x%x cr0=0x%x %s\n",
           exits, halted ? 1u : 0u, static_cast<unsigned>(end_regs.rax & 0xFFFFu),
           static_cast<unsigned>(end_regs.rbx & 0xFFFFu), static_cast<unsigned>(end_regs.rcx & 0xFFFFu),
           static_cast<unsigned>(end_regs.rdx & 0xFFFFu), cr0_read, ok ? "OK" : "FAIL");
    if (!ok) return false;

    if (caps.backend != abi::kVmBackendVm86) return true;

    // VM86-specific real-mode shadow CR0 write (non-PE) and RDMSR exit forwarding
    static constexpr uint8_t kVm86Sys[] = {
        0x0F, 0x20, 0xC0,                         // mov eax, cr0
        0x66, 0x0D, 0x00, 0x00, 0x00, 0x40,       // or eax, 0x40000000 (CD)
        0x0F, 0x22, 0xC0,                         // mov cr0, eax (PE=0)
        0x66, 0x31, 0xC0,                         // xor eax, eax
        0x0F, 0x20, 0xC0,                         // mov eax, cr0
        0x66, 0xA3, 0x10, 0x20,                   // mov [0x2010], eax
        0x66, 0xB9, 0x10, 0x00, 0x00, 0x00,       // mov ecx, 0x10 (IA32_TIME_STAMP_COUNTER)
        0x0F, 0x32,                               // rdmsr -> kVmExitMsr
        0x66, 0xA3, 0x14, 0x20,                   // mov [0x2014], eax
        0x66, 0x89, 0x16, 0x18, 0x20,             // mov [0x2018], edx
        0xF4,                                     // hlt
    };
    memcpy(guest_mem + 0x1200, kVm86Sys, sizeof(kVm86Sys));
    regs.rip = 0x1200ULL;
    regs.rsp = 0x7000ULL;
    regs.rflags = 0x2ULL;
    if (vm_op(ring, vm_fd, abi::kVmSetRegs, &regs) != 0) return false;

    bool got_msr = false, sys_halted = false;
    abi::VmRun run{};
    for (uint32_t step = 0; step < 32u; ++step) {
        if (vm_op(ring, vm_fd, abi::kVmRun, &run) != 0) return false;
        const abi::VmExit& ex = run.exit;
        run.flags = 0;
        if (ex.reason == abi::kVmExitMsr && ex.io_is_in && ex.mmio_gpa == 0x10u) {
            got_msr = true;
            run.rax = 0x11223344u;
            run.rdx = 0x55667788u;
            run.flags = abi::kVmRunGprs;
            continue;
        }
        if (ex.reason == abi::kVmExitHlt) {
            sys_halted = true;
            break;
        }
        if (ex.reason == abi::kVmExitIntr) continue;
        printf("[vmtest] vm86-sys unexpected VMEXIT reason=%u vendor=0x%llx info1=0x%llx\n",
               ex.reason, static_cast<unsigned long long>(ex.vendor_code), static_cast<unsigned long long>(ex.vendor_info1));
        return false;
    }
    uint32_t cr0_cd = 0, msr_lo = 0, msr_hi = 0;
    memcpy(&cr0_cd, guest_mem + 0x2010, sizeof(cr0_cd));
    memcpy(&msr_lo, guest_mem + 0x2014, sizeof(msr_lo));
    memcpy(&msr_hi, guest_mem + 0x2018, sizeof(msr_hi));
    const bool sys_ok = got_msr && sys_halted && cr0_cd == 0x40000010u && msr_lo == 0x11223344u && msr_hi == 0x55667788u;
    printf("[vmtest] vm86-sys: cr0=0x%x msr=%08x:%08x %s\n", cr0_cd, msr_hi, msr_lo, sys_ok ? "OK" : "FAIL");
    return sys_ok;
}

inline bool run_user32_guest(abi::IoRing& ring, uint32_t shm_id, uint8_t* guest_mem) {
    // Ring-3 protected-mode (DPMI / kVmCapUser32) regression test:
    //  1. 32-bit CS (0x0007) + 16-bit SS (0x0017, base 0x3000, limit 0x0FFF): exercises espfix32 IRET
    //     trampoline (DJGPP/Quake #SS at add [esp+4], eax when ESP[31:16] was left dirty).
    //  2. DPMI BDA selector 0x0040 reads linear 0x0410.
    //  3. Ring-3 fast-path #GP(0) STI and scalar OUT 0x3F8.
    //  4. Ring-3 INT 0x80 reflects as kVmExitFault #GP(0x80<<3|2) instead of invoking the host syscall.
    const int32_t vm_fd = vm_op(ring, -1, abi::kVmCreate, reinterpret_cast<void*>(static_cast<uintptr_t>(abi::kVmCreateUser32)));
    if (vm_fd < 0) {
        printf("[vmtest] user32 kVmCreate failed (%d)\n", vm_fd);
        return false;
    }
    auto close_vm = [&] { usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(vm_fd), 0, 0, 0, 305)); };

    abi::VmMapReq map{};
    map.gpa = kGuestBase;
    map.size = 65536u;
    map.shm_id = shm_id;
    map.flags = abi::kVmMapWritable;
    if (vm_op(ring, vm_fd, abi::kVmMapMem, &map) != 0) {
        printf("[vmtest] user32 kVmMapMem failed\n");
        close_vm();
        return false;
    }

    const uint64_t ldt[3] = {
        make_x86_desc(0x00000000u, 0xFFFFFu, 0xFAu, 0xCu), // 0x0007: 32-bit flat ring-3 code
        make_x86_desc(0x00000000u, 0xFFFFFu, 0xF2u, 0xCu), // 0x000F: 32-bit flat ring-3 data
        make_x86_desc(0x00003000u, 0x00FFFu, 0xF2u, 0x0u), // 0x0017: 16-bit ring-3 stack (B=0, limit 0x0FFF)
    };
    abi::VmLdtReq ldt_req{0u, 3u, reinterpret_cast<uintptr_t>(ldt)};
    if (vm_op(ring, vm_fd, abi::kVmSetLdt, &ldt_req) != 0) {
        printf("[vmtest] user32 kVmSetLdt failed\n");
        close_vm();
        return false;
    }

    const uint32_t s4 = 0x11223344u, s8 = 0x01020304u, bda_val = 0xBEEF1234u;
    memcpy(guest_mem + 0x3FF4, &s4, sizeof(s4)); // SS:0FF4
    memcpy(guest_mem + 0x3FF8, &s8, sizeof(s8)); // SS:0FF8
    memcpy(guest_mem + 0x0410, &bda_val, sizeof(bda_val)); // BDA 0040:0010

    static constexpr uint8_t kPmCode[] = {
        0x8B, 0x44, 0x24, 0x04,                   // mov eax, [esp+4]   (faults #SS if ESP[31:16] != 0)
        0x03, 0x44, 0x24, 0x08,                   // add eax, [esp+8]   -> 0x12243648
        0x89, 0xE3,                               // mov ebx, esp       -> 0x00000FF0
        0x50, 0x5A,                               // push eax; pop edx  -> edx = 0x12243648
        0xA3, 0x00, 0x21, 0x00, 0x00,             // mov [0x2100], eax
        0x89, 0x1D, 0x04, 0x21, 0x00, 0x00,       // mov [0x2104], ebx
        0x89, 0x15, 0x08, 0x21, 0x00, 0x00,       // mov [0x2108], edx
        0x66, 0xB8, 0x40, 0x00,                   // mov ax, 0x0040 (DPMI BDA selector)
        0x8E, 0xE0,                               // mov fs, ax
        0x64, 0xA1, 0x10, 0x00, 0x00, 0x00,       // mov eax, [fs:0x10] -> 0xBEEF1234
        0xA3, 0x0C, 0x21, 0x00, 0x00,             // mov [0x210C], eax
        0xFB,                                     // sti (fast-path #GP(0) in-kernel)
        0x66, 0xBA, 0xF8, 0x03,                   // mov dx, 0x03F8
        0xB0, 0x50,                               // mov al, 'P'
        0xEE,                                     // out dx, al (fast-path #GP(0) -> kVmExitIo)
        0xCD, 0x80,                               // int 0x80 -> kVmExitFault #GP(0x402)
    };
    constexpr uint32_t kInt80Rip = 0x1800u + static_cast<uint32_t>(sizeof(kPmCode)) - 2u;
    memcpy(guest_mem + 0x1800, kPmCode, sizeof(kPmCode));

    abi::VmRegs regs{};
    regs.cr0 = 1u; // PE=1 (ring-3 protected mode)
    regs.cs.selector = 0x0007u;
    regs.ds.selector = regs.es.selector = 0x000Fu;
    regs.ss.selector = 0x0017u; // 16-bit stack!
    regs.rip = 0x1800u;
    regs.rsp = 0x0FF0u;
    regs.rflags = 0x2u; // IF=0 initially so STI is observed via irq_ready
    if (vm_op(ring, vm_fd, abi::kVmSetRegs, &regs) != 0) {
        printf("[vmtest] user32 kVmSetRegs failed\n");
        close_vm();
        return false;
    }

    bool got_io = false, got_sti = false, got_int80 = false;
    uint32_t fault_vec = 0, fault_err = 0;
    uint64_t fault_rip = 0;
    for (uint32_t step = 0; step < 32u; ++step) {
        abi::VmRun run{};
        if (vm_op(ring, vm_fd, abi::kVmRun, &run) != 0) {
            printf("[vmtest] user32 kVmRun failed at step %u\n", step);
            close_vm();
            return false;
        }
        const abi::VmExit& ex = run.exit;
        if (ex.reason == abi::kVmExitIo && !ex.io_is_in && ex.io_port == 0x3F8u && ex.io_size == 1u && (ex.io_data & 0xFFu) == 'P') {
            got_io = true;
            got_sti = ex.irq_ready != 0;
            continue;
        }
        if (ex.reason == abi::kVmExitFault) {
            fault_vec = static_cast<uint32_t>(ex.mmio_gpa);
            fault_err = static_cast<uint32_t>(ex.vendor_info1);
            fault_rip = run.rip;
            got_int80 = fault_vec == 13u && fault_err == ((0x80u << 3) | 2u) && fault_rip == kInt80Rip;
            break;
        }
        if (ex.reason == abi::kVmExitIntr) continue;
        printf("[vmtest] user32 unexpected VMEXIT reason=%u vendor=0x%llx info1=0x%llx\n",
               ex.reason, static_cast<unsigned long long>(ex.vendor_code), static_cast<unsigned long long>(ex.vendor_info1));
        close_vm();
        return false;
    }
    close_vm();

    uint32_t out_eax = 0, out_esp = 0, out_edx = 0, out_bda = 0;
    memcpy(&out_eax, guest_mem + 0x2100, sizeof(out_eax));
    memcpy(&out_esp, guest_mem + 0x2104, sizeof(out_esp));
    memcpy(&out_edx, guest_mem + 0x2108, sizeof(out_edx));
    memcpy(&out_bda, guest_mem + 0x210C, sizeof(out_bda));

    const bool ok = got_io && got_sti && got_int80 && out_eax == 0x12243648u && out_esp == 0x00000FF0u &&
                    out_edx == 0x12243648u && out_bda == 0xBEEF1234u;
    printf("[vmtest] user32 (espfix32/bda/gp): eax=0x%x esp=0x%x edx=0x%x bda=0x%x io=%u sti=%u int80=%u(vec=%u err=0x%x rip=0x%llx) %s\n",
           out_eax, out_esp, out_edx, out_bda, got_io ? 1u : 0u, got_sti ? 1u : 0u, got_int80 ? 1u : 0u,
           fault_vec, fault_err, static_cast<unsigned long long>(fault_rip), ok ? "OK" : "FAIL");
    return ok;
}

inline bool run_guest(abi::IoRing& ring, int32_t vm_fd, uint8_t* guest_mem, uint32_t shm_id) {
    abi::VmCaps caps{};
    if (vm_op(ring, -1, abi::kVmQuery, &caps) != 0) return false;
    if (!run_real_mode_guest(ring, vm_fd, guest_mem, caps)) return false;
    if ((caps.caps & abi::kVmCapUser32) != 0u && !run_user32_guest(ring, shm_id, guest_mem)) return false;
    return true;
}
