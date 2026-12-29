// vrtl: Linux x86-64 and i386 user-space ABI (software RIR JIT + SVM/VT-x hardware VM)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "linux_user.h"

#include "hw/x86_cpuid.h"
#include "hw/x86_regs.h"
#include "libc/stdio.h"
#include "libc/string.h"

namespace vrtl {

LinuxUser::LinuxUser(Vm& vm, const char* sysroot) : _vm(vm), _abi(sysroot) {}

bool LinuxUser::is_elf(const char* path, bool* is_64) {
    const LinuxArch a = LinuxAbi::probe_elf(path);
    if (a != LinuxArch::kX86_64 && a != LinuxArch::kI386) return false;
    if (is_64) *is_64 = (a == LinuxArch::kX86_64);
    return true;
}

bool LinuxUser::user_segment(uint16_t sel, abi::x86::VmSeg& out) const {
    uint64_t base = 0;
    uint32_t limit = 0;
    if (!_abi.i386_tls(sel, base, limit)) return false;
    out = abi::x86::VmSeg{sel, hw::kSegData32, limit, base};
    return true;
}

bool LinuxUser::start(Machine& machine, const char* path, int argc, char* const* argv, char* const* envp) {
    const LinuxArch arch = LinuxAbi::probe_elf(path);
    if (arch != LinuxArch::kX86_64 && arch != LinuxArch::kI386) {
        fprintf(stderr, "vrtl: %s: not an x86 or x86-64 Linux ELF\n", path);
        return false;
    }
    const bool mode64 = (arch == LinuxArch::kX86_64);
#if defined(__linux__)
    (void)_vm;
    uint8_t* arena_base = nullptr;
    const uint64_t arena_size = 0;
#else
    uint8_t* arena_base = _vm.ram_at(0, _vm.ram_size());
    const uint64_t arena_size = _vm.ram_size();
#endif
    uint64_t entry = 0, sp = 0;
    if (!_abi.load(arch, path, argc, argv, envp, arena_base, arena_size, 0, entry, sp)) return false;

    abi::x86::VmRegs r{};
    r.rip = entry;
    r.rsp = sp;
    r.rflags = hw::kEflagsFixed | hw::kEflagsIf;
    if (mode64) {
        r.cr0 = hw::kCr0Pe | hw::kCr0Et | hw::kCr0Ne | hw::kCr0Pg;
        r.cr4 = hw::kCr4Pae | hw::kCr4Osfxsr | hw::kCr4Osxmmexcpt;
        r.efer = hw::kEferSce | hw::kEferLme | hw::kEferLma | hw::kEferNxe;
        r.cs = {0x33u, hw::kSegCode64, 0xFFFFFFFFu, 0};
        r.ds = r.es = r.ss = r.fs = r.gs = {0x2Bu, hw::kSegData32, 0xFFFFFFFFu, 0};
    } else {
        r.cr0 = hw::kCr0Pe | hw::kCr0Et | hw::kCr0Ne;
        r.cr4 = hw::kCr4Osfxsr | hw::kCr4Osxmmexcpt;
        r.cs = {0x23u, hw::kSegCode32, 0xFFFFFFFFu, 0};
        r.ds = r.es = r.ss = r.fs = r.gs = {0x2Bu, hw::kSegData32, 0xFFFFFFFFu, 0};
    }
    return machine.cpu(0).set_regs(r);
}

bool LinuxUser::user_syscall(Machine& machine, abi::x86::VmRegs& regs, bool mode64) {
    if (mode64) {
        regs.rax = static_cast<uint64_t>(_abi.syscall_x86_64(regs.rax, regs.rdi, regs.rsi, regs.rdx, regs.r10, regs.r8, regs.r9, regs.fs.base, regs.gs.base));
    } else {
        regs.rax = static_cast<uint32_t>(_abi.syscall_i386(static_cast<uint32_t>(regs.rax), static_cast<uint32_t>(regs.rbx), static_cast<uint32_t>(regs.rcx),
                                                           static_cast<uint32_t>(regs.rdx), static_cast<uint32_t>(regs.rsi), static_cast<uint32_t>(regs.rdi),
                                                           static_cast<uint32_t>(regs.rbp)));
    }
    std::vector<std::pair<uint64_t, uint64_t>> dirty;
    if (_abi.take_dirty_exec(dirty)) {
        Jit& jit = machine.cpu(0).interpreter().jit();
        if (dirty.empty()) jit.invalidate_code();
        else for (const auto& [start, end] : dirty) jit.invalidate_range(start, end - start);
    }
    if (_abi.stopped()) {
        machine.stop(Machine::Stop::kPowerOff);
        return false;
    }
    return true;
}

#if defined(__x86_64__)
int LinuxUser::run_hw(Vm& vm, const char* path, int argc, char* const* argv, char* const* envp, const char* sysroot) {
    constexpr uint64_t kReserved = 16384u;
    const uint64_t ram_bytes = vm.ram_size();
    uint8_t* const ram = vm.ram_at(0, ram_bytes);
    if (!ram || ram_bytes < (1u << 20)) return 1;

    LinuxAbi abi(sysroot);
    uint64_t entry = 0, sp = 0;
    if (!abi.load(LinuxArch::kX86_64, path, argc, argv, envp, ram, ram_bytes, kReserved, entry, sp)) return 1;

    // Top 16 KiB: PML4 (4K), PDPT with 4 x 1 GiB identity pages (4K), GDT (4K), SYSCALL bootstrap + VMMCALL/VMCALL stub + 64-byte syscall slot (4K).
    const uint64_t top = ram_bytes - kReserved;
    const uint64_t pml4_gpa = top, pdpt_gpa = top + 4096u, gdt_gpa = top + 8192u, stub_gpa = top + 12288u, lstar_gpa = stub_gpa + 64u, slot_gpa = stub_gpa + 256u;
    memset(ram + top, 0, kReserved);

    auto* pml4 = reinterpret_cast<uint64_t*>(ram + pml4_gpa);
    auto* pdpt = reinterpret_cast<uint64_t*>(ram + pdpt_gpa);
    auto* gdt = reinterpret_cast<uint64_t*>(ram + gdt_gpa);
    pml4[0] = pdpt_gpa | 0x07ull;
    for (uint64_t i = 0; i < 4u; ++i) pdpt[i] = (i << 30) | 0x87ull; // P|W|U|PS (1 GiB RWX)
    gdt[1] = 0x00AF9A000000FFFFull; // 0x08: 64-bit Ring 0 code
    gdt[2] = 0x00CF92000000FFFFull; // 0x10: Ring 0 data
    gdt[3] = 0x00008B0000000067ull; // 0x18: 64-bit busy TSS

    // Bootstrap in 64-bit Ring 0: program STAR/LSTAR/SFMASK via WRMSR, zero RAX/RCX/RDX, then jump to ELF entry.
    uint8_t* p = ram + stub_gpa;
    auto emit = [&](const void* src, size_t n) { memcpy(p, src, n); p += n; };
    auto emit32 = [&](uint32_t v) { emit(&v, 4u); };
    auto emit64 = [&](uint64_t v) { emit(&v, 8u); };
    // STAR = (0x0010 << 48) | (0x0008 << 32)
    emit("\xB9\x81\x00\x00\xC0\x31\xC0\xBA\x08\x00\x10\x00\x0F\x30", 14u);
    // LSTAR = lstar_gpa
    emit("\xB9\x82\x00\x00\xC0\xB8", 6u);
    emit32(static_cast<uint32_t>(lstar_gpa));
    emit("\xBA", 1u);
    emit32(static_cast<uint32_t>(lstar_gpa >> 32));
    emit("\x0F\x30", 2u);
    // SFMASK = 0; xor eax,eax; xor ecx,ecx; xor edx,edx; jmp qword ptr [rip+0]
    emit("\xB9\x84\x00\x00\xC0\x31\xC0\x31\xD2\x0F\x30\x31\xC9\xFF\x25\x00\x00\x00\x00", 19u);
    emit64(entry);

    // LSTAR trampoline: spill syscall args into guest slot_gpa, hypercall, reload RAX, and JMP RCX.
    // Because SFMASK == 0 and none of these instructions touch RFLAGS, RFLAGS stays intact with zero kernel get_regs/set_regs.
    p = ram + lstar_gpa;
    auto emit_rip_mem = [&](uint8_t rex, uint8_t op, uint8_t modrm, uint32_t slot_idx) {
        const uint8_t hdr[3] = {rex, op, modrm};
        emit(hdr, 3u);
        const uint64_t next_rip = static_cast<uint64_t>(p - ram) + 4u;
        emit32(static_cast<uint32_t>(static_cast<int32_t>(slot_gpa + slot_idx * 8u - next_rip)));
    };
    emit_rip_mem(0x48u, 0x89u, 0x05u, 0u); // mov [slot+0], rax
    emit_rip_mem(0x48u, 0x89u, 0x3Du, 1u); // mov [slot+8], rdi
    emit_rip_mem(0x48u, 0x89u, 0x35u, 2u); // mov [slot+16], rsi
    emit_rip_mem(0x48u, 0x89u, 0x15u, 3u); // mov [slot+24], rdx
    emit_rip_mem(0x4Cu, 0x89u, 0x15u, 4u); // mov [slot+32], r10
    emit_rip_mem(0x4Cu, 0x89u, 0x05u, 5u); // mov [slot+40], r8
    emit_rip_mem(0x4Cu, 0x89u, 0x0Du, 6u); // mov [slot+48], r9
    const uint8_t hcall[3] = {0x0Fu, 0x01u, static_cast<uint8_t>(vm.caps().backend == abi::kVmBackendIntelVtx ? 0xC1u : 0xD9u)};
    emit(hcall, 3u);
    emit_rip_mem(0x48u, 0x8Bu, 0x05u, 7u); // mov rax, [slot+56]
    emit("\xFF\xE1", 2u);                  // jmp rcx

    abi::x86::VmRegs regs{};
    regs.rip = stub_gpa;
    regs.rsp = sp;
    regs.rflags = hw::kEflagsFixed;
    regs.cr0 = hw::kCr0Pe | hw::kCr0Et | hw::kCr0Ne | hw::kCr0Pg;
    regs.cr3 = pml4_gpa;
    regs.cr4 = hw::kCr4Pae | hw::kCr4Osfxsr | hw::kCr4Osxmmexcpt;
    regs.efer = hw::kEferSce | hw::kEferLme | hw::kEferLma | hw::kEferNxe;
    regs.cs = {0x08u, hw::kSegCode64, 0xFFFFFFFFu, 0};
    regs.ds = regs.es = regs.ss = regs.fs = regs.gs = {0x10u, hw::kSegData32, 0xFFFFFFFFu, 0};
    regs.ldtr = {0, hw::kSegLdt, 0xFFFFu, 0};
    regs.tr = {0x18u, hw::kSegTss32, 0x0067u, 0};
    regs.gdtr = {0, 0, 0x0027u, gdt_gpa};
    if (!vm.set_regs(regs)) return fputs("vrtl: hardware VM rejected 64-bit Linux state\n", stderr), 1;

    uint64_t fs_base = 0, gs_base = 0;
    auto* const slot = reinterpret_cast<uint64_t*>(ram + slot_gpa);
    abi::x86::VmRun run{};
    for (;;) {
        const int32_t rc = vm.call(vm.ring(), abi::kVmRun, &run, 0);
        run.flags = 0;
        if (rc != 0) return fprintf(stderr, "vrtl: hardware VM run error %d\n", rc), 1;
        switch (run.exit.reason) {
        case abi::kVmExitIntr:
            continue;
        case abi::kVmExitVmmcall: {
            const uint64_t old_fs = fs_base, old_gs = gs_base;
            const int64_t ret = abi.syscall_x86_64(slot[0], slot[1], slot[2], slot[3], slot[4], slot[5], slot[6], fs_base, gs_base);
            if (abi.stopped()) return abi.exit_code();
            slot[7] = static_cast<uint64_t>(ret);
            if (fs_base != old_fs || gs_base != old_gs) {
                if (!vm.get_regs(regs)) return 1;
                regs.fs.base = fs_base, regs.gs.base = gs_base;
                if (!vm.set_regs(regs)) return 1;
            }
            break;
        }
        case abi::kVmExitCpuid: {
            using namespace hw::cpuid;
            const uint32_t leaf = static_cast<uint32_t>(run.rax);
            run.rax = run.rbx = run.rcx = run.rdx = 0;
            if (leaf == kLeafVendor) {
                run.rax = kLeafStructuredFeatures;
                run.rbx = kVendorIntelEbx, run.rdx = kVendorIntelEdx, run.rcx = kVendorIntelEcx;
            } else if (leaf == kLeafFeatures) {
                run.rax = signature(6, 15, 1);
                run.rcx = l1_ecx::kSse3 | l1_ecx::kSsse3 | l1_ecx::kSse41 | l1_ecx::kSse42 | l1_ecx::kPopcnt;
                run.rdx = l1_edx::kFpu | l1_edx::kTsc | l1_edx::kCx8 | l1_edx::kCmov | l1_edx::kMmx | l1_edx::kFxsr |
                          l1_edx::kSse | l1_edx::kSse2;
            } else if (leaf == kLeafExtMax) {
                run.rax = kLeafExtFeatures;
            } else if (leaf == kLeafExtFeatures) {
                run.rdx = ext1_edx::kSyscall | ext1_edx::kNx | ext1_edx::kLm;
            }
            run.flags = abi::kVmRunGprs;
            break;
        }
        default:
            fprintf(stderr, "vrtl: x86-64 hardware VM exited reason=%u rip=0x%llx\n", run.exit.reason, static_cast<unsigned long long>(run.rip));
            return 1;
        }
    }
}
#else
int LinuxUser::run_hw(Vm&, const char*, int, char* const*, char* const*, const char*) { return 1; }
#endif

} // namespace vrtl
