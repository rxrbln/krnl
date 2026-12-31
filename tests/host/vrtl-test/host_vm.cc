// Host tests of vrtl: a VM without a kernel, whose CPU never runs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "host_vm.h"
#include "hw/x86_regs.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

abi::x86::VmRegs g_regs;

#ifdef __i386__
// The page of the kernel that i386 programs call. Here each call fails, as others do under Linux.
[[gnu::constructor]] static void map_system_calls() {
    static constexpr uint8_t kCode[] = {0xB8, 0xF7, 0xFF, 0xFF, 0xFF, 0xC3}; // mov eax, -9; ret
    void* const at = reinterpret_cast<void*>(0xFF000000u);
    if (mmap(at, 4096, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) != at) perror("0xFF000000"), exit(1);
    memcpy(at, kCode, sizeof(kCode));
}
#endif

namespace vrtl {

Vm::~Vm() { free(_ram); }
bool Vm::create(uint64_t bytes, bool, uint64_t) {
    _ram = static_cast<uint8_t*>(calloc(1, bytes));
    _ram_size = bytes;
    _caps.max_gpa = 1ull << 40;
    return _ram;
}
bool Vm::create_software(uint64_t bytes, bool user) {
    _software = true;
    _caps = {};
    _caps.backend = abi::kVmBackendNone;
    _caps.caps = abi::kVmCapRealMode | (user ? abi::kVmCapUser32 : (abi::kVmCapProtected32 | abi::kVmCapLong64 | abi::kVmCapNestedPaging)) | abi::kVmCapIrqInject;
    _caps.max_vcpus = 1;
    _caps.max_gpa = 1ull << 32;
    _ram = static_cast<uint8_t*>(calloc(1, bytes));
    _ram_size = bytes;
    _ram_base = 0;
    return _ram != nullptr;
}
void Vm::hide(uint64_t gpa, uint64_t bytes) {
    if (bytes == 0) return;
    const uint64_t end = gpa > ~uint64_t{0} - bytes ? ~uint64_t{0} : gpa + bytes;
    bool changed = false;
    for (uint32_t i = 0; i < _shown_count;) {
        const uint64_t sgpa = _shown[i].gpa, send = sgpa + _shown[i].bytes;
        if (gpa >= send || sgpa >= end) { ++i; continue; }
        changed = true;
        uint8_t* const shost = _shown[i].host;
        const uint8_t swrit = _shown[i].writable;
        const bool keep_left = sgpa < gpa, keep_right = send > end;
        if (keep_left && keep_right && _shown_count < kMaxShown) {
            _shown[i].bytes = gpa - sgpa;
            _shown[_shown_count++] = {end, send - end, shost + (end - sgpa), swrit};
            ++i;
        } else if (keep_left) {
            _shown[i].bytes = gpa - sgpa;
            ++i;
        } else if (keep_right) {
            _shown[i] = {end, send - end, shost + (end - sgpa), swrit};
            ++i;
        } else {
            for (uint32_t j = i + 1u; j < _shown_count; ++j) _shown[j - 1u] = _shown[j];
            --_shown_count;
        }
    }
    if (changed) _shown_seq += 2u, ++_map_gen;
}
bool Vm::map(uint64_t gpa, uint64_t bytes, bool) { return hide(gpa, bytes), ++_map_gen, true; }
bool Vm::unmap(uint64_t gpa, uint64_t bytes) { return hide(gpa, bytes), ++_map_gen, true; }
bool Vm::create_memory(uint64_t bytes, Memory& m) {
    m = {static_cast<uint8_t*>(calloc(1, bytes)), bytes, 1};
    return m.host;
}
bool Vm::show(uint64_t gpa, uint64_t bytes, const Memory& m, uint64_t offset, bool writable) {
    if (!m.host || bytes == 0 || bytes > m.bytes || offset > m.bytes - bytes) return false;
    hide(gpa, bytes);
    if (_shown_count >= kMaxShown) return false;
    _shown[_shown_count++] = {gpa, bytes, m.host + offset, static_cast<uint8_t>(writable ? 1u : 0u)};
    _shown_seq += 2u;
    ++_map_gen;
    return true;
}
bool Vm::set_ldt(uint32_t first, uint32_t count, const uint64_t* descriptors) {
    if (first + count > _ldt.size()) _ldt.resize(first + count, 0);
    for (uint32_t i = 0; i < count; ++i) _ldt[first + i] = descriptors ? descriptors[i] : 0;
    return true;
}
bool Vm::decode_ldt(uint16_t sel, abi::x86::VmSeg& out, bool* not_present) const {
    if (not_present) *not_present = false;
    if ((sel & 0xFFFCu) == 0) return out = {sel, 0, 0, 0}, true;
    const uint32_t i = sel >> 3;
    if (!(sel & 4u) || i >= _ldt.size()) return false;
    const uint64_t d = _ldt[i];
    constexpr uint64_t kUserSeg = 7ull << 44; // S=1, DPL=3
    if ((d & kUserSeg) != kUserSeg) return false;
    const uint32_t base = static_cast<uint32_t>((d >> 16 & 0xFFFFFFu) | (d >> 32 & 0xFF000000u));
    uint32_t limit = static_cast<uint32_t>((d & 0xFFFFu) | ((d >> 32) & 0xF0000u));
    if (d & (1ull << 55)) limit = (limit << 12) | 0xFFFu;
    const uint16_t attrib = static_cast<uint16_t>((d >> 40 & 0xFFu) | (d >> 44 & 0xF00u));
    out = {sel, attrib, limit, base};
    if (!(d & (1ull << 47))) {
        if (not_present) *not_present = true;
        return false;
    }
    return true;
}
bool Vm::set_regs(const abi::x86::VmRegs& r) {
    if (!_software) return memcpy(&g_regs, &r, sizeof(r)), true;
    _soft_regs = r;
    abi::x86::VmSeg* const segs[] = {&_soft_regs.cs, &_soft_regs.ds, &_soft_regs.es, &_soft_regs.ss, &_soft_regs.fs, &_soft_regs.gs};
    if (_soft_regs.cr0 & hw::kCr0Pe) {
        if (!_ldt.empty()) {
            for (abi::x86::VmSeg* s : segs) {
                if ((s->selector & 0xFFFCu) == 0x0040u) *s = {s->selector, static_cast<uint16_t>(hw::kSegData16 | 0x60u), 0xFFFFu, 0x400u};
                else if ((s->selector & 4u) && !decode_ldt(s->selector, *s)) *s = {s->selector, 0, 0, 0};
            }
        }
    } else {
        for (abi::x86::VmSeg* s : segs) {
            const bool unreal = s != &_soft_regs.cs && s->limit > 0xFFFFu;
            *s = {s->selector, unreal ? s->attrib : static_cast<uint16_t>(s == &_soft_regs.cs ? hw::kSegCode16 : hw::kSegData16),
                  unreal ? s->limit : 0xFFFFu, static_cast<uint64_t>(s->selector) << 4};
        }
    }
    return true;
}
int32_t Vm::call(abi::IoRing&, abi::VmOp op, void* arg, uint64_t, uint64_t, uint64_t) {
    op == abi::kVmGetRegs ? memcpy(arg, &g_regs, sizeof(g_regs)) : memcpy(&g_regs, arg, sizeof(g_regs));
    return 0;
}
int32_t Vm::run_with_regs(abi::IoRing&, uint32_t, const abi::x86::VmRegs&, abi::x86::VmRun&) { return -1; }
bool Vm::msi(uint64_t, uint32_t) { return false; }
bool Vm::add_vcpu() { return false; }
void Vm::kick(uint32_t) {}

} // namespace vrtl
