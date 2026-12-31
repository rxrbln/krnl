// vrtl: DPMI: interrupts, exceptions and calls between protected and real mode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "dos.h"
#include "dos_data.h"
#include "dpmi.h"

#include "hw/i8259.h"
#include "libc/stdio.h"
#include "libc/string.h"

#include <iterator>

namespace vrtl {

using namespace hw;

constexpr uint64_t kArithmetic = kEflagsCf | kEflagsPf | kEflagsAf | kEflagsZf | kEflagsSf | kEflagsDf | kEflagsOf;

static void low(uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
static abi::x86::VmSeg segment(uint32_t selector) { return {static_cast<uint16_t>(selector), 0, 0, 0}; } // the kernel takes the rest from the LDT

void Dpmi::set(abi::x86::VmRegs& g, bool protected_mode) {
    _protected = protected_mode;
    g.cr0 = protected_mode ? kCr0Pe : 0;
}

// Values on the client's stack, as words or for a 32-bit client doublewords; the first is pushed first.
void Dpmi::push(abi::x86::VmRegs& g, std::initializer_list<uint32_t> values) {
    const bool big = wide(g.ss.selector);
    for (const uint32_t v : values) {
        const uint32_t sp = static_cast<uint32_t>(g.rsp) - (_wide ? 4u : 2u);
        big ? void(g.rsp = sp) : low(g.rsp, sp);
        const uint32_t at = address(g.ss.selector, big ? sp : sp & 0xFFFFu);
        _wide ? _vm.put(at, v) : _vm.put(at, static_cast<uint16_t>(v));
    }
}

uint32_t Dpmi::pop(abi::x86::VmRegs& g) {
    const bool big = wide(g.ss.selector);
    const uint32_t sp = static_cast<uint32_t>(g.rsp), at = address(g.ss.selector, big ? sp : sp & 0xFFFFu);
    big ? void(g.rsp = sp + (_wide ? 4u : 2u)) : low(g.rsp, sp + (_wide ? 4u : 2u));
    return _wide ? _vm.get<uint32_t>(at) : _vm.get<uint16_t>(at);
}

bool Dpmi::save(const abi::x86::VmRegs& g, Kind kind, uint32_t block) {
    if (_saved.size() == kSlices) return false;
    _saved.push_back({kind, _protected, g, block});
    return true;
}

// On the next part of the host's real mode stack; g has the other registers.
void Dpmi::enter_real(abi::x86::VmRegs& g, uint16_t cs, uint16_t ip, bool interrupt) {
    const uint32_t sp = (kSlices + 1u - _saved.size()) * kRealSlice - (interrupt ? 6u : 4u);
    set(g, false);
    g.ss = segment(_real_stack), g.rsp = sp;
    const uint16_t frame[3] = {static_cast<uint16_t>(kDpmiStubs + kRealReturn * kDpmiStub), kRom, static_cast<uint16_t>(g.rflags)};
    for (uint32_t i = 0; i < (interrupt ? 3u : 2u); ++i) _vm.put(linear(_real_stack, sp + i * 2u), frame[i]);
    g.cs = segment(cs), g.rip = ip;
    if (interrupt) g.rflags &= ~(kEflagsIf | kEflagsTf);
}

// On the next part of the locked stack, with interrupts off
void Dpmi::enter_protected(abi::x86::VmRegs& g, const Address& to) {
    set(g, true);
    g.ss = segment(_locked), g.rsp = (kSlices + 1u - _saved.size()) * kLockedSlice;
    g.cs = segment(to.selector), g.rip = to.offset;
    g.rflags &= ~(kEflagsIf | kEflagsTf);
}

void Dpmi::reflect(abi::x86::VmRegs& g, uint32_t vector, Kind kind) {
    const uint16_t ip = _vm.get<uint16_t>(vector * 4u), cs = _vm.get<uint16_t>(vector * 4u + 2u);
    if (kind == Kind::kRealInterrupt && vector == 0x08u && cs == kRom && ip == kHandlers + kTimer * kHandler) {
        constexpr uint32_t kDefault1c = (static_cast<uint32_t>(kRom) << 16) | (0x1Cu * kStub);
        if (_vectors[0x1Cu].selector == kHostSelector &&
            _vm.get<uint32_t>(0x1Cu * 4u) == kDefault1c &&
            _vm.get<uint8_t>(linear(kRom, 0x1Cu * kStub)) == 0xCFu) {
            const uint32_t ticks = _vm.get<uint32_t>(0x400u + kTicks) + 1u;
            _vm.put(0x400u + kTicks, ticks < kTicksPerDay ? ticks : 0u);
            if (const uint8_t remaining = _vm.get<uint8_t>(0x400u + kMotorTimeout)) {
                _vm.put(0x400u + kMotorTimeout, static_cast<uint8_t>(remaining - 1u));
                if (remaining == 1u)
                    _vm.put(0x400u + kMotorStatus, static_cast<uint8_t>(_vm.get<uint8_t>(0x400u + kMotorStatus) & 0xF0u));
            }
            uint32_t eoi = kPicEoi;
            _machine->port_io(kPic1Cmd, false, 1u, eoi);
            return;
        }
    }
    if (kind == Kind::kReflected && cs == kRom) {
        if (vector == 0x1Au && (ip == 0x1Au * kStub || ip == kFastInt1A) && ((g.rax >> 8) & 0xFFu) == 0) {
            const uint32_t ticks = _vm.get<uint32_t>(0x400u + kTicks);
            low(g.rcx, ticks >> 16), low(g.rdx, ticks);
            g.rax &= ~0xFFull;
            g.rflags &= ~kEflagsCf;
            return;
        }
        if (vector == 0x16u && (ip == 0x16u * kStub || ip == kFastInt16)) {
            const uint8_t fn = static_cast<uint8_t>(g.rax >> 8);
            if (fn == 0x01u || fn == 0x11u) {
                const uint16_t head = _vm.get<uint16_t>(0x400u + kHead), tail = _vm.get<uint16_t>(0x400u + kTail);
                if (head == tail) g.rflags |= kEflagsZf;
                else low(g.rax, _vm.get<uint16_t>(0x400u + head)), g.rflags &= ~kEflagsZf;
                return;
            }
            if (fn == 0x02u || fn == 0x12u) {
                g.rax = (g.rax & ~0xFFull) | _vm.get<uint8_t>(0x400u + kShift);
                return;
            }
        }
        if (vector == 0x21u && (ip == 0x21u * kStub || ip == kFastInt21)) {
            const uint8_t fn = static_cast<uint8_t>(g.rax >> 8);
            if ((fn == 0x0Bu || (fn == 0x06u && (g.rdx & 0xFFu) == 0xFFu)) &&
                _vm.get<uint8_t>(linear(kDosData, kFastKeySlow)) == 0u &&
                _vm.get<uint16_t>(0x400u + kHead) == _vm.get<uint16_t>(0x400u + kTail)) {
                g.rax &= ~0xFFull;
                if (fn == 0x06u) g.rflags |= kEflagsZf;
                return;
            }
        }
        if (vector == Mouse::kVector && ip == Mouse::kVector * kStub && _dos.mouse()) {
            const uint16_t ax = static_cast<uint16_t>(g.rax);
            if (ax != 0x0009 && ax != 0x000C && ax != 0x0014 && ax != 0x0016 && ax != 0x0017) {
                if (ax == 0x0000 || ax == 0x0021) _mouse_handler = {}, _mouse_mask = 0;
                _dos.mouse()->call(*_machine, g);
                return;
            }
        }
    }
    if (!save(g, kind)) return broken(g, "too many nested interrupts");
    g.ds = g.es = g.fs = g.gs = segment(_real_stack);
    enter_real(g, cs, ip, true);
}

void Dpmi::interrupt(abi::x86::VmRegs& g, uint32_t vector) {
    const Address& to = _vectors[vector];
    if (to.selector == kHostSelector) return reflect(g, vector, Kind::kRealInterrupt);
    if (!save(g, Kind::kInterrupt)) return broken(g, "too many nested interrupts");
    const uint32_t flags = static_cast<uint32_t>(g.rflags & ~kEflagsIopl);
    if (!_protected) g.ds = g.es = g.fs = g.gs = {};
    enter_protected(g, to);
    push(g, {flags, kHostSelector, kDpmiHalts + kReturn});
}

// Standard DPMI MS-DOS Protected-Mode API translation (INT 21h)
bool Dpmi::translate_int21(abi::x86::VmRegs& g) {
    const uint8_t fn = static_cast<uint8_t>(g.rax >> 8);
    const uint8_t al = static_cast<uint8_t>(g.rax);
    auto set_offset = [&](uint64_t& r, uint32_t v) { _wide ? void(r = v) : low(r, v); };
    switch (fn) {
    case 0x1A: // Set DTA
        _pm_dta = {g.ds.selector, reach(g.rdx)};
        return true;
    case 0x2F: // Get DTA
        g.es = segment(_pm_dta.selector);
        set_offset(g.rbx, _pm_dta.offset);
        return true;
    case 0x25: // Set PM Interrupt Vector
        if (g.ds.selector != kHostSelector && !descriptor(g.ds.selector)) return true;
        _vectors[al] = {g.ds.selector, reach(g.rdx)};
        if (al == 0x31u && _machine) _machine->set_dpmi_int31_hooked(_vectors[0x31].selector != kHostSelector);
        return true;
    case 0x35: // Get PM Interrupt Vector
        g.es = segment(_vectors[al].selector);
        set_offset(g.rbx, _vectors[al].offset);
        return true;
    case 0x34: { // Get InDOS Flag Pointer
        const uint16_t s = segment_to_descriptor(kDosData);
        if (!s) return low(g.rax, 8), g.rflags |= kEflagsCf, true;
        g.es = segment(s);
        set_offset(g.rbx, kInDos);
        return true;
    }
    case 0x48: { // Allocate DOS Memory Block -> DPMI 0100h
        abi::x86::VmRegs tmp = g;
        low(tmp.rax, 0x0100);
        if (const uint16_t err = dos_memory(tmp)) {
            low(g.rax, err == 0x8011 ? 8u : err), low(g.rbx, static_cast<uint32_t>(tmp.rbx));
            g.rflags |= kEflagsCf;
        } else {
            low(g.rax, static_cast<uint32_t>(tmp.rdx));
            g.rflags &= ~kEflagsCf;
        }
        return true;
    }
    case 0x49: { // Free DOS Memory Block -> DPMI 0101h
        abi::x86::VmRegs tmp = g;
        low(tmp.rax, 0x0101), low(tmp.rdx, g.es.selector);
        if (const uint16_t err = dos_memory(tmp)) {
            low(g.rax, err), g.rflags |= kEflagsCf;
        } else {
            g.ds = tmp.ds, g.es = tmp.es, g.fs = tmp.fs, g.gs = tmp.gs;
            g.rflags &= ~kEflagsCf;
        }
        return true;
    }
    case 0x4A: { // Resize DOS Memory Block -> DPMI 0102h
        abi::x86::VmRegs tmp = g;
        low(tmp.rax, 0x0102), low(tmp.rdx, g.es.selector);
        if (const uint16_t err = dos_memory(tmp)) {
            low(g.rax, err), low(g.rbx, static_cast<uint32_t>(tmp.rbx)), g.rflags |= kEflagsCf;
        } else {
            g.ds = tmp.ds, g.es = tmp.es, g.fs = tmp.fs, g.gs = tmp.gs;
            g.rflags &= ~kEflagsCf;
        }
        return true;
    }
    case 0x50: { // Set Current PSP (PM selector in BX)
        const uint16_t sel = static_cast<uint16_t>(g.rbx);
        const uint64_t* const d = descriptor(sel);
        if (!d) return false;
        const uint32_t b = base(*d);
        if (b < 0x100000u && (b & 0xFu) == 0u) {
            _dos.set_psp(static_cast<uint16_t>(b >> 4));
            _psp_sel = sel;
        }
        return true;
    }
    case 0x51:
    case 0x62: { // Get Current PSP (returns PM selector in BX)
        const uint16_t cur = _dos.psp();
        uint16_t sel = _psp_sel;
        const uint64_t* const d = sel ? descriptor(sel) : nullptr;
        if (!d || base(*d) != (static_cast<uint32_t>(cur) << 4)) sel = segment_to_descriptor(cur);
        low(g.rbx, sel);
        return true;
    }
    case 0x52: { // Get List of Lists (returns PM ES:BX)
        const uint16_t s = segment_to_descriptor(kDosData);
        if (!s) return low(g.rax, 8), g.rflags |= kEflagsCf, true;
        g.es = segment(s);
        set_offset(g.rbx, kLists);
        return true;
    }
    case 0x63:
        if (al == 0x00) { // Get DBCS Lead Byte Table (returns PM DS:SI)
            const uint16_t s = segment_to_descriptor(kDosData);
            if (!s) return low(g.rax, 8), g.rflags |= kEflagsCf, true;
            g.ds = segment(s);
            set_offset(g.rsi, kNoLeadBytes + 2u);
            g.rax &= ~0xFFull;
            return true;
        }
        break;
    case 0x5D:
        if (al == 0x06) { // Get DOS Swappable Data Area
            const uint16_t s = segment_to_descriptor(kDosData);
            if (!s) return low(g.rax, 8), g.rflags |= kEflagsCf, true;
            g.ds = segment(s);
            set_offset(g.rsi, kCritErr);
            low(g.rcx, 2), low(g.rdx, 2);
            g.rflags &= ~kEflagsCf;
            return true;
        }
        break;
    default: break;
    }

    // Pointer-bearing INT 21h functions: translate via real-mode transfer buffer when IVT 21h is unhooked ROM DOS.
    const uint16_t ivt_ip = _vm.get<uint16_t>(0x21u * 4u), ivt_cs = _vm.get<uint16_t>(0x21u * 4u + 2u);
    if (ivt_cs != kRom || (ivt_ip != 0x21u * kStub && ivt_ip != kFastInt21)) return false;

    const uint16_t xfer_seg = static_cast<uint16_t>(_real_stack + (kSlices + 1u) * kRealSlice / 16u);
    const uint32_t xfer_lin = linear(xfer_seg, 0);
    const uint16_t stk_sp = static_cast<uint16_t>((kSlices + 1u - _saved.size()) * kRealSlice - 16u);
    auto run_dos = [&](abi::x86::VmRegs& rm) {
        _dos.call_int21_sync(rm, _real_stack, stk_sp);
    };
    auto copy_back_regs = [&](const abi::x86::VmRegs& rm) {
        g.rax = rm.rax, g.rbx = rm.rbx, g.rcx = rm.rcx, g.rdx = rm.rdx;
        g.rflags = (g.rflags & ~kArithmetic) | (rm.rflags & kArithmetic);
    };
    auto copy_asciiz = [&](uint32_t src_lin, uint32_t dst_off, uint32_t max_len) -> bool {
        if (src_lin == ~0u || dst_off + max_len > kXferBytes) return false;
        for (uint32_t i = 0; i < max_len; ++i) {
            const uint8_t* const p = _vm.at(src_lin + i, 1);
            if (!p) return false;
            _vm.put(xfer_lin + dst_off + i, *p);
            if (*p == 0) return true;
        }
        _vm.put(xfer_lin + dst_off + max_len - 1u, static_cast<uint8_t>(0));
        return true;
    };

    switch (fn) {
    case 0x0E: case 0x19: case 0x2A: case 0x2C: case 0x30: case 0x33:
    case 0x3E: case 0x42: case 0x45: case 0x46: case 0x57: {
        abi::x86::VmRegs rm = g;
        run_dos(rm);
        copy_back_regs(rm);
        return true;
    }
    case 0x44: {
        if (al != 0x00 && al != 0x01 && al != 0x06 && al != 0x07 &&
            al != 0x08 && al != 0x09 && al != 0x0A && al != 0x0E) return false;
        abi::x86::VmRegs rm = g;
        run_dos(rm);
        copy_back_regs(rm);
        return true;
    }
    case 0x1B:
    case 0x1C: { // Get Drive Allocation Info (returns PM DS:BX -> media ID byte)
        abi::x86::VmRegs rm = g;
        run_dos(rm);
        copy_back_regs(rm);
        if ((rm.rax & 0xFFu) != 0xFFu) {
            const uint16_t s = segment_to_descriptor(rm.ds.selector);
            if (s) g.ds = segment(s);
        }
        return true;
    }
    case 0x29: { // Parse Filename DS:(E)SI -> ES:(E)DI (37-byte FCB)
        const uint32_t src = address(g.ds.selector, reach(g.rsi)), dst = address(g.es.selector, reach(g.rdi));
        if (src == ~0u || dst == ~0u) return false;
        uint32_t slen = 0;
        for (; slen < 259u; ++slen) {
            const uint8_t* const p = _vm.at(src + slen, 1);
            if (!p) break;
            _vm.put(xfer_lin + slen, *p);
            if (*p == 0 || *p == '\r' || *p == '\n') { ++slen; break; }
        }
        _vm.put(xfer_lin + slen, static_cast<uint8_t>(0));
        if (const uint8_t* const fcb_in = _vm.at(dst, 37u)) _vm.copy_to(xfer_lin + 0x200u, fcb_in, 37u);
        abi::x86::VmRegs rm = g;
        rm.ds = rm.es = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rsi, 0), low(rm.rdi, 0x200u);
        run_dos(rm);
        copy_back_regs(rm);
        const uint32_t adv = static_cast<uint32_t>(rm.rsi & 0xFFFFu);
        set_offset(g.rsi, reach(g.rsi) + adv);
        if (const uint8_t* const fcb_out = _vm.at(xfer_lin + 0x200u, 37u)) _vm.copy_to(dst, fcb_out, 37u);
        return true;
    }
    case 0x09: { // Write '$'-terminated string at DS:(E)DX
        const uint32_t src = address(g.ds.selector, reach(g.rdx));
        if (src == ~0u) return false;
        uint32_t off = 0;
        while (off < 0x10000u) {
            uint32_t chunk = 0;
            bool done = false;
            while (chunk < kXferBytes - 1u) {
                const uint8_t* const p = _vm.at(src + off + chunk, 1);
                if (!p) { done = true; break; }
                if (*p == '$') { done = true; break; }
                _vm.put(xfer_lin + chunk, *p);
                ++chunk;
            }
            _vm.put(xfer_lin + chunk, static_cast<uint8_t>('$'));
            abi::x86::VmRegs rm = g;
            rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
            low(rm.rdx, 0);
            run_dos(rm);
            off += chunk;
            if (done) break;
        }
        g.rax = (g.rax & ~0xFFull) | '$';
        return true;
    }
    case 0x38: { // Get/Set Country Info
        if ((g.rdx & 0xFFFFu) == 0xFFFFu) return false;
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rdx, 0);
        run_dos(rm);
        copy_back_regs(rm);
        if (!(rm.rflags & kEflagsCf)) {
            const uint32_t dst = address(g.ds.selector, reach(g.rdx));
            if (const uint8_t* const p = _vm.at(xfer_lin, kCountryBytes); p && dst != ~0u) _vm.copy_to(dst, p, kCountryBytes);
        }
        return true;
    }
    case 0x39: case 0x3A: case 0x3B: case 0x3C: case 0x3D: case 0x41: case 0x43: case 0x5B: {
        const uint32_t src = address(g.ds.selector, reach(g.rdx));
        if (!copy_asciiz(src, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rdx, 0);
        run_dos(rm);
        copy_back_regs(rm);
        return true;
    }
    case 0x3F: { // Read from handle into DS:(E)DX
        const uint16_t handle = static_cast<uint16_t>(g.rbx);
        if (_dos.is_console_handle(handle)) return false;
        const uint32_t dst = address(g.ds.selector, reach(g.rdx));
        const uint32_t total = reach(g.rcx);
        if (total && (dst == ~0u || uint64_t{dst} + total > 0x100000000ull)) return low(g.rax, 5), g.rflags |= kEflagsCf, true;
        uint32_t done = 0;
        uint16_t err = 0;
        if (_dos.direct_io(handle, false, dst, total, done, err)) {
            if (err && done == 0) low(g.rax, err), g.rflags |= kEflagsCf;
            else _wide ? void(g.rax = done) : low(g.rax, done), g.rflags &= ~kEflagsCf;
            return true;
        }
        bool failed = false;
        do {
            const uint32_t want = total - done < kXferBytes ? total - done : kXferBytes;
            abi::x86::VmRegs rm = g;
            rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
            low(rm.rdx, 0), low(rm.rcx, want);
            run_dos(rm);
            if (rm.rflags & kEflagsCf) {
                failed = true, err = static_cast<uint16_t>(rm.rax);
                break;
            }
            const uint32_t got = static_cast<uint32_t>(rm.rax & 0xFFFFu);
            if (got) {
                const uint8_t* const p = _vm.at(xfer_lin, got);
                const bool ok = p && (_machine ? _machine->copy_to_guest(dst + done, p, got) : _vm.copy_to(dst + done, p, got));
                if (!ok) { failed = true, err = 5; break; }
                if (_vm.software() && _machine) _machine->cpu(0).interpreter().jit().invalidate_range(dst + done, got);
            }
            done += got;
            if (got < want) break;
        } while (done < total);
        if (failed && done == 0) {
            low(g.rax, err), g.rflags |= kEflagsCf;
        } else {
            _wide ? void(g.rax = done) : low(g.rax, done);
            g.rflags &= ~kEflagsCf;
        }
        return true;
    }
    case 0x40: { // Write to handle from DS:(E)DX
        const uint16_t handle = static_cast<uint16_t>(g.rbx);
        const uint32_t src = address(g.ds.selector, reach(g.rdx));
        const uint32_t total = reach(g.rcx);
        if (total && (src == ~0u || uint64_t{src} + total > 0x100000000ull)) return low(g.rax, 5), g.rflags |= kEflagsCf, true;
        uint32_t done = 0;
        uint16_t err = 0;
        if (_dos.direct_io(handle, true, src, total, done, err)) {
            if (err && done == 0) low(g.rax, err), g.rflags |= kEflagsCf;
            else _wide ? void(g.rax = done) : low(g.rax, done), g.rflags &= ~kEflagsCf;
            return true;
        }
        bool failed = false;
        do {
            const uint32_t want = total - done < kXferBytes ? total - done : kXferBytes;
            if (want) {
                uint8_t* const xp = _vm.at(xfer_lin, want);
                if (!xp) { failed = true, err = 5; break; }
                const bool ok = _machine ? _machine->copy_from_guest(src + done, xp, want)
                                         : ([&] { const uint8_t* const p = _vm.at(src + done, want); return p && (memcpy(xp, p, want), true); })();
                if (!ok) { failed = true, err = 5; break; }
            }
            abi::x86::VmRegs rm = g;
            rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
            low(rm.rdx, 0), low(rm.rcx, want);
            run_dos(rm);
            if (rm.rflags & kEflagsCf) {
                failed = true, err = static_cast<uint16_t>(rm.rax);
                break;
            }
            const uint32_t put = static_cast<uint32_t>(rm.rax & 0xFFFFu);
            done += put;
            if (put < want) break;
        } while (done < total);
        if (failed && done == 0) {
            low(g.rax, err), g.rflags |= kEflagsCf;
        } else {
            _wide ? void(g.rax = done) : low(g.rax, done);
            g.rflags &= ~kEflagsCf;
        }
        return true;
    }
    case 0x47: { // Get Current Directory into DS:(E)SI
        const uint32_t dst = address(g.ds.selector, reach(g.rsi));
        if (dst == ~0u) return low(g.rax, 15), g.rflags |= kEflagsCf, true;
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rsi, 0);
        run_dos(rm);
        copy_back_regs(rm);
        if (!(rm.rflags & kEflagsCf)) {
            for (uint32_t i = 0; i < 64u; ++i) {
                const uint8_t c = _vm.get<uint8_t>(xfer_lin + i);
                _vm.put(dst + i, c);
                if (c == 0) break;
            }
        }
        return true;
    }
    case 0x4E:
    case 0x4F: { // FindFirst / FindNext using PM DTA
        constexpr uint32_t kDtaOff = 0x200, kDtaBytes = 43;
        const uint32_t pm_dta = address(_pm_dta.selector, _pm_dta.offset);
        if (pm_dta == ~0u) return low(g.rax, 18), g.rflags |= kEflagsCf, true;
        if (fn == 0x4E) {
            const uint32_t src = address(g.ds.selector, reach(g.rdx));
            if (!copy_asciiz(src, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
        } else if (const uint8_t* const p = _vm.at(pm_dta, kDtaBytes)) {
            _vm.copy_to(xfer_lin + kDtaOff, p, kDtaBytes);
        }
        const uint16_t old_seg = _dos.dta_seg(), old_off = _dos.dta_off();
        _dos.set_dta(xfer_seg, kDtaOff);
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rdx, 0);
        run_dos(rm);
        _dos.set_dta(old_seg, old_off);
        copy_back_regs(rm);
        if (!(rm.rflags & kEflagsCf)) {
            if (const uint8_t* const p = _vm.at(xfer_lin + kDtaOff, kDtaBytes)) _vm.copy_to(pm_dta, p, kDtaBytes);
        }
        return true;
    }
    case 0x56: { // Rename DS:(E)DX -> ES:(E)DI
        const uint32_t src = address(g.ds.selector, reach(g.rdx)), dst = address(g.es.selector, reach(g.rdi));
        if (!copy_asciiz(src, 0, 260) || !copy_asciiz(dst, 0x100, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
        abi::x86::VmRegs rm = g;
        rm.ds = rm.es = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rdx, 0), low(rm.rdi, 0x100);
        run_dos(rm);
        copy_back_regs(rm);
        return true;
    }
    case 0x5A: { // Create Temporary File
        const uint32_t dst = address(g.ds.selector, reach(g.rdx));
        if (!copy_asciiz(dst, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rdx, 0);
        run_dos(rm);
        copy_back_regs(rm);
        if (!(rm.rflags & kEflagsCf)) {
            for (uint32_t i = 0; i < 260u; ++i) {
                const uint8_t c = _vm.get<uint8_t>(xfer_lin + i);
                _vm.put(dst + i, c);
                if (c == 0) break;
            }
        }
        return true;
    }
    case 0x5D:
        if (al == 0x0A) { // Set Extended Error Info
            const uint32_t src = address(g.ds.selector, reach(g.rdx));
            if (src != ~0u) {
                if (const uint8_t* const p = _vm.at(src, 22)) _vm.copy_to(xfer_lin, p, 22);
                abi::x86::VmRegs rm = g;
                rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
                low(rm.rdx, 0);
                run_dos(rm);
                copy_back_regs(rm);
                return true;
            }
        }
        return false;
    case 0x60: { // Canonicalize Path DS:(E)SI -> ES:(E)DI
        const uint32_t src = address(g.ds.selector, reach(g.rsi)), dst = address(g.es.selector, reach(g.rdi));
        if (!copy_asciiz(src, 0, 260) || dst == ~0u) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
        abi::x86::VmRegs rm = g;
        rm.ds = rm.es = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rsi, 0), low(rm.rdi, 0x100);
        run_dos(rm);
        copy_back_regs(rm);
        if (!(rm.rflags & kEflagsCf)) {
            for (uint32_t i = 0; i < 128u; ++i) {
                const uint8_t c = _vm.get<uint8_t>(xfer_lin + 0x100u + i);
                _vm.put(dst + i, c);
                if (c == 0) break;
            }
        }
        return true;
    }
    case 0x65: { // Get Extended Country Info / Uppercase
        if (al == 0x20 || al == 0x23) {
            abi::x86::VmRegs rm = g;
            run_dos(rm);
            copy_back_regs(rm);
            return true;
        }
        if (al == 0x21 || al == 0x22) {
            const uint32_t buf = address(g.ds.selector, reach(g.rdx));
            if (buf == ~0u) return false;
            uint32_t len = 0;
            if (al == 0x21) {
                len = static_cast<uint32_t>(g.rcx & 0xFFFFu);
                if (len > kXferBytes) return false;
                if (len) {
                    const uint8_t* const p = _vm.at(buf, len);
                    if (!p) return false;
                    _vm.copy_to(xfer_lin, p, len);
                }
            } else {
                if (!copy_asciiz(buf, 0, kXferBytes)) return false;
                while (len < kXferBytes && _vm.get<uint8_t>(xfer_lin + len) != 0) ++len;
            }
            abi::x86::VmRegs rm = g;
            rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
            low(rm.rdx, 0);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf) && len) {
                if (const uint8_t* const p = _vm.at(xfer_lin, len)) _vm.copy_to(buf, p, len);
            }
            return true;
        }
        if (al == 0x01 || al == 0x02 || al == 0x04 || al == 0x05 || al == 0x06 || al == 0x07) {
            const uint32_t dst = address(g.es.selector, reach(g.rdi));
            const uint32_t room = static_cast<uint32_t>(g.rcx & 0xFFFFu);
            if (dst == ~0u || room > kXferBytes) return false;
            abi::x86::VmRegs rm = g;
            rm.es = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
            low(rm.rdi, 0);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf)) {
                const uint32_t n = static_cast<uint32_t>(rm.rcx & 0xFFFFu);
                if (al != 0x01 && n >= 5u) {
                    const uint16_t seg = _vm.get<uint16_t>(xfer_lin + 3u);
                    if (const uint16_t sel = segment_to_descriptor(seg)) _vm.put(xfer_lin + 3u, sel);
                }
                if (n && n <= room) {
                    if (const uint8_t* const p = _vm.at(xfer_lin, n)) _vm.copy_to(dst, p, n);
                }
            }
            return true;
        }
        return false;
    }
    case 0x69: { // Get Disk Serial Number (25 bytes to DS:(E)DX)
        if (al != 0x00) return false;
        const uint32_t dst = address(g.ds.selector, reach(g.rdx));
        if (dst == ~0u) return false;
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rdx, 0);
        run_dos(rm);
        copy_back_regs(rm);
        if (!(rm.rflags & kEflagsCf)) {
            if (const uint8_t* const p = _vm.at(xfer_lin, 25u)) _vm.copy_to(dst, p, 25u);
        }
        return true;
    }
    case 0x6C: { // Extended Open/Create DS:(E)SI
        const uint32_t src = address(g.ds.selector, reach(g.rsi));
        if (!copy_asciiz(src, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
        abi::x86::VmRegs rm = g;
        rm.ds = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        low(rm.rsi, 0);
        run_dos(rm);
        copy_back_regs(rm);
        return true;
    }
    case 0x71: { // Win95 LFN API
        abi::x86::VmRegs rm = g;
        rm.ds = rm.es = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
        switch (al) {
        case 0xA1: // FindClose
            run_dos(rm);
            copy_back_regs(rm);
            return true;
        case 0x39: case 0x3A: case 0x3B: case 0x41: case 0x43: {
            const uint32_t src = address(g.ds.selector, reach(g.rdx));
            if (!copy_asciiz(src, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
            low(rm.rdx, 0);
            run_dos(rm);
            copy_back_regs(rm);
            return true;
        }
        case 0x47: {
            const uint32_t dst = address(g.ds.selector, reach(g.rsi));
            if (dst == ~0u) return low(g.rax, 15), g.rflags |= kEflagsCf, true;
            low(rm.rsi, 0);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf)) {
                for (uint32_t i = 0; i < 260u; ++i) {
                    const uint8_t c = _vm.get<uint8_t>(xfer_lin + i);
                    _vm.put(dst + i, c);
                    if (c == 0) break;
                }
            }
            return true;
        }
        case 0x4E: case 0x4F: {
            constexpr uint32_t kFindBytes = 318u;
            const uint32_t dst = address(g.es.selector, reach(g.rdi));
            if (dst == ~0u) return low(g.rax, 18), g.rflags |= kEflagsCf, true;
            if (al == 0x4E) {
                const uint32_t src = address(g.ds.selector, reach(g.rdx));
                if (!copy_asciiz(src, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
                low(rm.rdx, 0);
            }
            low(rm.rdi, 0x200u);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf)) {
                if (const uint8_t* const p = _vm.at(xfer_lin + 0x200u, kFindBytes)) _vm.copy_to(dst, p, kFindBytes);
            }
            return true;
        }
        case 0x56: {
            const uint32_t src = address(g.ds.selector, reach(g.rdx)), dst = address(g.es.selector, reach(g.rdi));
            if (!copy_asciiz(src, 0, 260) || !copy_asciiz(dst, 0x200u, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
            low(rm.rdx, 0), low(rm.rdi, 0x200u);
            run_dos(rm);
            copy_back_regs(rm);
            return true;
        }
        case 0x60: {
            const uint32_t src = address(g.ds.selector, reach(g.rsi)), dst = address(g.es.selector, reach(g.rdi));
            if (!copy_asciiz(src, 0, 260) || dst == ~0u) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
            low(rm.rsi, 0), low(rm.rdi, 0x200u);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf)) {
                for (uint32_t i = 0; i < 260u; ++i) {
                    const uint8_t c = _vm.get<uint8_t>(xfer_lin + 0x200u + i);
                    _vm.put(dst + i, c);
                    if (c == 0) break;
                }
            }
            return true;
        }
        case 0x6C: {
            const uint32_t src = address(g.ds.selector, reach(g.rsi));
            if (!copy_asciiz(src, 0, 260)) return low(g.rax, 3), g.rflags |= kEflagsCf, true;
            low(rm.rsi, 0);
            run_dos(rm);
            copy_back_regs(rm);
            return true;
        }
        case 0xA0: {
            const uint32_t dst = address(g.es.selector, reach(g.rdi));
            const uint32_t room = static_cast<uint32_t>(g.rcx & 0xFFFFu);
            if (dst == ~0u || room > 260u) return false;
            low(rm.rdi, 0x200u);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf) && room) {
                for (uint32_t i = 0; i < room; ++i) {
                    const uint8_t c = _vm.get<uint8_t>(xfer_lin + 0x200u + i);
                    _vm.put(dst + i, c);
                    if (c == 0) break;
                }
            }
            return true;
        }
        case 0xA6: {
            constexpr uint32_t kInfoBytes = 52u;
            const uint32_t dst = address(g.ds.selector, reach(g.rdx));
            if (dst == ~0u) return false;
            low(rm.rdx, 0);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf)) {
                if (const uint8_t* const p = _vm.at(xfer_lin, kInfoBytes)) _vm.copy_to(dst, p, kInfoBytes);
            }
            return true;
        }
        case 0xA7: {
            if ((g.rbx & 0xFFu) == 0) {
                const uint32_t src = address(g.ds.selector, reach(g.rsi));
                if (src == ~0u) return false;
                if (const uint8_t* const p = _vm.at(src, 8u)) _vm.copy_to(xfer_lin, p, 8u);
                low(rm.rsi, 0);
                run_dos(rm);
                copy_back_regs(rm);
                return true;
            }
            const uint32_t dst = address(g.es.selector, reach(g.rdi));
            if (dst == ~0u) return false;
            low(rm.rdi, 0);
            run_dos(rm);
            copy_back_regs(rm);
            if (!(rm.rflags & kEflagsCf)) {
                if (const uint8_t* const p = _vm.at(xfer_lin, 8u)) _vm.copy_to(dst, p, 8u);
            }
            return true;
        }
        default: return false;
        }
    }
    default: return false;
    }
}

// Standard DPMI BIOS video translation (INT 10h) for pointer-bearing functions when IVT 10h is unhooked ROM BIOS.
bool Dpmi::translate_int10(abi::x86::VmRegs& g) {
    if (!_machine) return false;
    const uint16_t ivt_ip = _vm.get<uint16_t>(0x10u * 4u), ivt_cs = _vm.get<uint16_t>(0x10u * 4u + 2u);
    if (ivt_cs != kRom || ivt_ip != 0x10u * kStub) return false;

    const uint8_t fn = static_cast<uint8_t>(g.rax >> 8), al = static_cast<uint8_t>(g.rax);
    const uint16_t xfer_seg = static_cast<uint16_t>(_real_stack + (kSlices + 1u) * kRealSlice / 16u);
    const uint32_t xfer_lin = linear(xfer_seg, 0);
    const uint16_t stk_sp = static_cast<uint16_t>((kSlices + 1u - _saved.size()) * kRealSlice - 16u);
    auto run_video = [&](abi::x86::VmRegs& rm) {
        _dos.call_int10_sync(*_machine, rm, _real_stack, stk_sp);
    };
    auto copy_back = [&](const abi::x86::VmRegs& rm) {
        g.rax = rm.rax, g.rbx = rm.rbx, g.rcx = rm.rcx, g.rdx = rm.rdx;
        g.rflags = (g.rflags & ~kArithmetic) | (rm.rflags & kArithmetic);
    };
    auto xfer_es = [&](abi::x86::VmRegs& rm) {
        rm.es = {xfer_seg, kSegData16, 0xFFFF, xfer_lin};
    };

    switch (fn) {
    case 0x10: {
        if (al == 0x02 || al == 0x09 || al == 0x12 || al == 0x17) {
            const bool write_to_vga = al == 0x02 || al == 0x12;
            const uint32_t cnt = (al == 0x02 || al == 0x09) ? 17u
                               : ((g.rcx & 0xFFFFu) > 256u ? 256u : static_cast<uint32_t>(g.rcx & 0xFFFFu)) * 3u;
            const uint32_t pm_buf = address(g.es.selector, reach(g.rdx));
            if (cnt && pm_buf == ~0u) return false;
            if (write_to_vga && cnt) {
                const uint8_t* const p = _vm.at(pm_buf, cnt);
                if (!p) return false;
                _vm.copy_to(xfer_lin, p, cnt);
            }
            abi::x86::VmRegs rm = g;
            xfer_es(rm);
            low(rm.rdx, 0);
            run_video(rm);
            copy_back(rm);
            if (!write_to_vga && cnt) {
                if (const uint8_t* const p = _vm.at(xfer_lin, cnt)) _vm.copy_to(pm_buf, p, cnt);
            }
            return true;
        }
        abi::x86::VmRegs rm = g;
        run_video(rm);
        copy_back(rm);
        return true;
    }
    case 0x11: {
        if (al == 0x00 || al == 0x10) {
            const uint32_t h = (g.rbx >> 8) & 0xFFu, n = g.rcx & 0xFFFFu;
            const uint32_t bytes = n * h;
            if (bytes > kXferBytes) return false;
            const uint32_t pm_buf = address(g.es.selector, reach(g.rbp));
            if (bytes && pm_buf == ~0u) return false;
            if (bytes) {
                const uint8_t* const p = _vm.at(pm_buf, bytes);
                if (!p) return false;
                _vm.copy_to(xfer_lin, p, bytes);
            }
            abi::x86::VmRegs rm = g;
            xfer_es(rm);
            low(rm.rbp, 0);
            run_video(rm);
            copy_back(rm);
            return true;
        }
        if (al == 0x30) {
            abi::x86::VmRegs rm = g;
            run_video(rm);
            copy_back(rm);
            const uint16_t sel = segment_to_descriptor(rm.es.selector);
            if (sel) g.es = segment(sel);
            _wide ? void(g.rbp = rm.rbp & 0xFFFFu) : low(g.rbp, static_cast<uint32_t>(rm.rbp));
            return true;
        }
        if (al == 0x20 || al == 0x21) return false; // installs real-mode IVT font pointer
        abi::x86::VmRegs rm = g;
        run_video(rm);
        copy_back(rm);
        return true;
    }
    case 0x13: {
        const uint32_t per = (al & 2u) ? 2u : 1u;
        const uint32_t bytes = static_cast<uint32_t>(g.rcx & 0xFFFFu) * per;
        if (bytes > kXferBytes) return false;
        const uint32_t pm_buf = address(g.es.selector, reach(g.rbp));
        if (bytes && pm_buf == ~0u) return false;
        if (bytes) {
            const uint8_t* const p = _vm.at(pm_buf, bytes);
            if (!p) return false;
            _vm.copy_to(xfer_lin, p, bytes);
        }
        abi::x86::VmRegs rm = g;
        xfer_es(rm);
        low(rm.rbp, 0);
        run_video(rm);
        copy_back(rm);
        return true;
    }
    case 0x1B: {
        const uint32_t pm_buf = address(g.es.selector, reach(g.rdi));
        if (pm_buf == ~0u) return false;
        abi::x86::VmRegs rm = g;
        xfer_es(rm);
        low(rm.rdi, 0);
        run_video(rm);
        copy_back(rm);
        if ((rm.rax & 0xFFu) == 0x1Bu) {
            const uint16_t sft_seg = _vm.get<uint16_t>(xfer_lin + 2u);
            if (const uint16_t sel = segment_to_descriptor(sft_seg)) _vm.put(xfer_lin + 2u, sel);
            if (const uint8_t* const p = _vm.at(xfer_lin, 64u)) _vm.copy_to(pm_buf, p, 64u);
        }
        return true;
    }
    case 0x1C: {
        if (al == 0x01 || al == 0x02) {
            abi::x86::VmRegs q = g;
            low(q.rax, 0x1C00u);
            run_video(q);
            const uint32_t bytes = static_cast<uint32_t>(q.rbx & 0xFFFFu) * 64u;
            if (!bytes || bytes > kXferBytes) return false;
            const uint32_t pm_buf = address(g.es.selector, reach(g.rbx));
            if (pm_buf == ~0u) return false;
            if (al == 0x02) {
                const uint8_t* const p = _vm.at(pm_buf, bytes);
                if (!p) return false;
                _vm.copy_to(xfer_lin, p, bytes);
            }
            abi::x86::VmRegs rm = g;
            xfer_es(rm);
            low(rm.rbx, 0);
            run_video(rm);
            copy_back(rm);
            if (al == 0x01) {
                if (const uint8_t* const p = _vm.at(xfer_lin, bytes)) _vm.copy_to(pm_buf, p, bytes);
            }
            return true;
        }
        abi::x86::VmRegs rm = g;
        run_video(rm);
        copy_back(rm);
        return true;
    }
    case 0x4F: {
        if (al == 0x04) {
            const uint8_t dl = static_cast<uint8_t>(g.rdx);
            if (dl == 0x01 || dl == 0x02) {
                abi::x86::VmRegs q = g;
                low(q.rdx, 0u);
                run_video(q);
                const uint32_t bytes = static_cast<uint32_t>(q.rbx & 0xFFFFu) * 64u;
                if (!bytes || bytes > kXferBytes) return false;
                const uint32_t pm_buf = address(g.es.selector, reach(g.rbx));
                if (pm_buf == ~0u) return false;
                if (dl == 0x02) {
                    const uint8_t* const p = _vm.at(pm_buf, bytes);
                    if (!p) return false;
                    _vm.copy_to(xfer_lin, p, bytes);
                }
                abi::x86::VmRegs rm = g;
                xfer_es(rm);
                low(rm.rbx, 0);
                run_video(rm);
                copy_back(rm);
                if (dl == 0x01 && (rm.rax & 0xFFFFu) == 0x004Fu) {
                    if (const uint8_t* const p = _vm.at(xfer_lin, bytes)) _vm.copy_to(pm_buf, p, bytes);
                }
                return true;
            }
            abi::x86::VmRegs rm = g;
            run_video(rm);
            copy_back(rm);
            return true;
        }
        if (al == 0x09) {
            const uint32_t cnt = (g.rcx & 0xFFFFu) > 256u ? 256u : static_cast<uint32_t>(g.rcx & 0xFFFFu);
            const uint32_t bytes = cnt * 4u;
            const uint32_t pm_buf = address(g.es.selector, reach(g.rdi));
            if (bytes && pm_buf == ~0u) return false;
            const bool get = (g.rbx & 0x7Fu) == 1u;
            if (!get && bytes) {
                const uint8_t* const p = _vm.at(pm_buf, bytes);
                if (!p) return false;
                _vm.copy_to(xfer_lin, p, bytes);
            }
            abi::x86::VmRegs rm = g;
            xfer_es(rm);
            low(rm.rdi, 0);
            run_video(rm);
            copy_back(rm);
            if (get && bytes) {
                if (const uint8_t* const p = _vm.at(xfer_lin, bytes)) _vm.copy_to(pm_buf, p, bytes);
            }
            return true;
        }
        if (al == 0x0A) {
            abi::x86::VmRegs rm = g;
            run_video(rm);
            copy_back(rm);
            if ((rm.rax & 0xFFFFu) == 0x004Fu) {
                const uint16_t sel = segment_to_descriptor(rm.es.selector);
                if (sel) g.es = segment(sel);
                _wide ? void(g.rdi = rm.rdi & 0xFFFFu) : low(g.rdi, static_cast<uint32_t>(rm.rdi));
            }
            return true;
        }
        if (al == 0x02 || al == 0x03 || al == 0x05 || al == 0x06 || al == 0x07 || al == 0x08) {
            abi::x86::VmRegs rm = g;
            run_video(rm);
            copy_back(rm);
            return true;
        }
        return false;
    }
    default:
        if (fn <= 0x0Fu || fn == 0x12u || fn == 0x1Au) {
            abi::x86::VmRegs rm = g;
            run_video(rm);
            copy_back(rm);
            return true;
        }
        return false;
    }
}

// An INT n that no handler of the client has taken
void Dpmi::default_handler(abi::x86::VmRegs& g, uint32_t vector) {
    const uint32_t ax = g.rax & 0xFFFFu;
    if (vector == 0x31) return int31(g);
    if (vector == 0x10 && translate_int10(g)) return;
    if (vector == 0x15 && (ax >> 8) == 0xC0u) {
        const uint16_t ivt_ip = _vm.get<uint16_t>(0x15u * 4u), ivt_cs = _vm.get<uint16_t>(0x15u * 4u + 2u);
        if (ivt_cs == kRom && ivt_ip == 0x15u * kStub) {
            if (const uint16_t sel = segment_to_descriptor(kRom)) {
                g.es = segment(sel);
                _wide ? void(g.rbx = 0xE6F5u) : low(g.rbx, 0xE6F5u);
                g.rax &= ~0xFF00ull;
                g.rflags &= ~kEflagsCf;
                return;
            }
        }
    }
    if (vector == 0x21 && ax >> 8 == 0x4C) return end(g, static_cast<uint8_t>(ax));
    if (vector == 0x21 && translate_int21(g)) return;
    if (vector == 0x2F && ax == 0x1680) {
        g.rax &= ~0xFFull;
        if (_machine && !_machine->pic_pending()) _machine->wait();
        return;
    }
    if (vector == 0x2F && ax == 0x1686) return low(g.rax, 0); // in protected mode
    if (vector == 0x2F && ax == 0x168A) {                     // Get Vendor-Specific DPMI API ("MS-DOS")
        const uint32_t at = address(g.ds.selector, reach(g.rsi));
        char vendor[16]{};
        if (at != ~0u) {
            for (uint32_t i = 0; i < sizeof(vendor) - 1u; ++i) {
                const uint8_t* const p = _vm.at(at + i, 1);
                if (!p || !(vendor[i] = static_cast<char>(*p))) break;
            }
        }
        if (strcmp(vendor, "MS-DOS") == 0) {
            g.rax &= ~0xFFull;
            g.es = segment(kHostSelector);
            _wide ? void(g.rdi = kDpmiHalts + kMsdosApi) : low(g.rdi, kDpmiHalts + kMsdosApi);
            return;
        }
    }
    if (vector == Mouse::kVector) {
        if (ax == 0x0000 || ax == 0x0021) {
            _mouse_handler = {}, _mouse_mask = 0;
        } else if (ax == 0x0009) {
            if (Mouse* const m = _dos.mouse()) {
                m->set_gfx_cursor(static_cast<int16_t>(g.rbx), static_cast<int16_t>(g.rcx), address(g.es.selector, reach(g.rdx)));
            }
            return;
        } else if (ax == 0x000C || ax == 0x0014) {
            const Address old = _mouse_handler;
            const uint16_t old_mask = _mouse_mask;
            _mouse_mask = static_cast<uint16_t>(g.rcx);
            _mouse_handler = {g.es.selector, reach(g.rdx)};
            if (Mouse* const m = _dos.mouse()) {
                const bool on = _mouse_mask && _mouse_handler.selector;
                m->set_callback(on ? _mouse_mask : 0u, on ? kRom : 0u, on ? static_cast<uint16_t>(kDpmiStubs + kMouseCallback * kDpmiStub) : 0u);
            }
            if (ax == 0x0014) {
                low(g.rcx, old_mask);
                if (_wide) g.rdx = old.offset;
                else low(g.rdx, old.offset);
                g.es = old.selector ? segment(old.selector) : abi::x86::VmSeg{};
            }
            return;
        } else if (ax == 0x0016) {
            if (Mouse* const m = _dos.mouse()) m->save_state(address(g.es.selector, reach(g.rdx)));
            return;
        } else if (ax == 0x0017) {
            if (Mouse* const m = _dos.mouse()) m->restore_state(address(g.es.selector, reach(g.rdx)));
            return;
        }
    }
    const bool device = (vector >= 0x08 && vector < 0x10) || (vector >= 0x70 && vector < 0x78);
    reflect(g, vector, device ? Kind::kRealInterrupt : Kind::kReflected);
}

void Dpmi::load(abi::x86::VmRegs& g, const RealCall& c) {
    g.rdi = c.edi, g.rsi = c.esi, g.rbp = c.ebp, g.rbx = c.ebx, g.rdx = c.edx, g.rcx = c.ecx, g.rax = c.eax;
    g.es = segment(c.es), g.ds = segment(c.ds), g.fs = segment(c.fs), g.gs = segment(c.gs);
    g.rflags = (c.flags & (kArithmetic | kEflagsIf)) | kEflagsFixed;
}

void Dpmi::store(const abi::x86::VmRegs& g, RealCall& c) {
    auto u32 = [](uint64_t v) { return static_cast<uint32_t>(v); };
    c.edi = u32(g.rdi), c.esi = u32(g.rsi), c.ebp = u32(g.rbp), c.ebx = u32(g.rbx), c.edx = u32(g.rdx), c.ecx = u32(g.rcx), c.eax = u32(g.rax);
    c.es = g.es.selector, c.ds = g.ds.selector, c.fs = g.fs.selector, c.gs = g.gs.selector;
    c.flags = static_cast<uint16_t>(g.rflags);
}

// Functions 0300h to 0302h, which return with real_return()
void Dpmi::call_real(abi::x86::VmRegs& g, bool interrupt, bool vector) {
    const uint32_t block = address(g.es.selector, reach(g.rdi)), words = g.rcx & 0xFFFFu, which = g.rbx & 0xFFu;
    const uint32_t from = address(g.ss.selector, wide(g.ss.selector) ? g.rsp : g.rsp & 0xFFFFu);
    if (!_vm.at(block, sizeof(RealCall)) || !_vm.at(from, words * 2u) || words * 2u > kRealSlice / 2u) {
        low(g.rax, 0x8021), g.rflags |= kEflagsCf;
        return;
    }
    RealCall c = _vm.get<RealCall>(block);
    const uint16_t cs = vector ? _vm.get<uint16_t>(which * 4u + 2u) : uint16_t{c.cs}, ip = vector ? _vm.get<uint16_t>(which * 4u) : uint16_t{c.ip};
    if (vector && interrupt && words == 0 && cs == kRom) {
        if (which == Mouse::kVector && ip == Mouse::kVector * kStub && _dos.mouse()) {
            const uint16_t ax = static_cast<uint16_t>(c.eax);
            if (ax == 0x0000 || ax == 0x0021) _mouse_handler = {}, _mouse_mask = 0;
            abi::x86::VmRegs tmp{};
            load(tmp, c);
            _dos.mouse()->call(*_machine, tmp);
            store(tmp, c);
            _vm.put(block, c);
            g.rflags &= ~kEflagsCf;
            return;
        }
        if (which == 0x21u && (ip == 0x21u * kStub || ip == kFastInt21)) {
            const uint8_t fn = static_cast<uint8_t>(c.eax >> 8);
            if ((fn == 0x0Bu || (fn == 0x06u && (c.edx & 0xFFu) == 0xFFu)) &&
                _vm.get<uint8_t>(linear(kDosData, kFastKeySlow)) == 0u &&
                _vm.get<uint16_t>(0x400u + kHead) == _vm.get<uint16_t>(0x400u + kTail)) {
                c.eax &= ~0xFFu;
                if (fn == 0x06u) c.flags |= static_cast<uint16_t>(kEflagsZf);
                _vm.put(block, c);
                g.rflags &= ~kEflagsCf;
                return;
            }
        }
        if (which == 0x1Au && (ip == 0x1Au * kStub || ip == kFastInt1A) && ((c.eax >> 8) & 0xFFu) == 0) {
            const uint32_t ticks = _vm.get<uint32_t>(0x400u + kTicks);
            c.ecx = (c.ecx & ~0xFFFFu) | (ticks >> 16);
            c.edx = (c.edx & ~0xFFFFu) | (ticks & 0xFFFFu);
            c.eax &= ~0xFFu;
            c.flags &= ~static_cast<uint16_t>(kEflagsCf);
            _vm.put(block, c);
            g.rflags &= ~kEflagsCf;
            return;
        }
        if (which == 0x16u && (ip == 0x16u * kStub || ip == kFastInt16)) {
            const uint8_t fn = static_cast<uint8_t>(c.eax >> 8);
            if (fn == 0x01u || fn == 0x11u) {
                const uint16_t head = _vm.get<uint16_t>(0x400u + kHead), tail = _vm.get<uint16_t>(0x400u + kTail);
                if (head == tail) c.flags |= static_cast<uint16_t>(kEflagsZf);
                else {
                    c.eax = (c.eax & ~0xFFFFu) | _vm.get<uint16_t>(0x400u + head);
                    c.flags &= ~static_cast<uint16_t>(kEflagsZf);
                }
                _vm.put(block, c);
                g.rflags &= ~kEflagsCf;
                return;
            }
            if (fn == 0x02u || fn == 0x12u) {
                c.eax = (c.eax & ~0xFFu) | _vm.get<uint8_t>(0x400u + kShift);
                _vm.put(block, c);
                g.rflags &= ~kEflagsCf;
                return;
            }
        }
    }
    if (!save(g, Kind::kCalled, block)) {
        low(g.rax, 0x8021), g.rflags |= kEflagsCf;
        return;
    }
    load(g, c);
    enter_real(g, cs, ip, interrupt);
    if (interrupt) g.rflags &= ~kEflagsIf;
    const uint32_t frame = interrupt ? 6 : 4;
    const uint16_t dst_ss = c.ss || c.sp ? uint16_t{c.ss} : _real_stack;
    const uint16_t dst_sp = c.ss || c.sp ? uint16_t{c.sp} : static_cast<uint16_t>(g.rsp + frame);
    const uint32_t down = words * 2u + frame;
    uint16_t returns[3];
    for (uint32_t i = 0; i < 3; ++i) returns[i] = _vm.get<uint16_t>(linear(_real_stack, g.rsp + i * 2u));
    for (uint32_t i = 0; i < words; ++i) _vm.put(linear(dst_ss, static_cast<uint16_t>(dst_sp - words * 2u + i * 2u)), _vm.get<uint16_t>(from + i * 2u));
    for (uint32_t i = 0; i < frame / 2u; ++i) _vm.put(linear(dst_ss, static_cast<uint16_t>(dst_sp - down + i * 2u)), returns[i]);
    g.ss = segment(dst_ss), g.rsp = static_cast<uint16_t>(dst_sp - down);
}

void Dpmi::real_return(abi::x86::VmRegs& g) {
    if (_saved.empty()) return broken(g, "a return without a call");
    const Saved s = _saved.back();
    _saved.pop_back();
    const abi::x86::VmRegs real = g;
    g = s.regs;
    set(g, s.protected_mode);
    if (s.kind == Kind::kRealInterrupt) return;
    if (s.kind == Kind::kReflected) {
        g.rax = real.rax, g.rbx = real.rbx, g.rcx = real.rcx, g.rdx = real.rdx, g.rsi = real.rsi, g.rdi = real.rdi, g.rbp = real.rbp;
        g.rflags = (g.rflags & ~kArithmetic) | (real.rflags & kArithmetic);
        return;
    }
    if (s.kind != Kind::kCalled) return broken(g, "a return from the wrong mode");
    RealCall c = _vm.get<RealCall>(s.block);
    store(real, c);
    _vm.put(s.block, c);
    g.rflags &= ~kEflagsCf;
}

// The client's handler has ended: by IRET, or RETF for an exception.
void Dpmi::protected_return(abi::x86::VmRegs& g, bool exception) {
    if (_saved.empty()) return broken(g, "a return without a call");
    const Saved s = _saved.back();
    _saved.pop_back();
    if (exception) {
        if (s.kind != Kind::kException && s.kind != Kind::kExtException) return broken(g, "a return from no exception");
        pop(g); // the error code
        const uint32_t ip = pop(g), cs = pop(g), flags = pop(g), sp = pop(g), ss = pop(g);
        if (s.kind == Kind::kExtException) {
            const uint32_t es = pop(g), ds = pop(g), fs = pop(g), gs = pop(g);
            g.es = segment(es), g.ds = segment(ds), g.fs = segment(fs), g.gs = segment(gs);
            set(g, s.protected_mode);
        }
        g.rip = ip, g.cs = segment(cs), g.rsp = sp, g.ss = segment(ss);
        g.rflags = (flags & (kArithmetic | kEflagsTf)) | kEflagsFixed | (s.regs.rflags & kEflagsIf);
        return;
    }
    if (s.kind == Kind::kCallback) {
        const uint32_t addr = address(g.es.selector, reach(g.rdi));
        if (addr == ~0u || !_vm.at(addr, sizeof(RealCall))) return broken(g, "invalid real-mode callback register block");
        const RealCall c = _vm.get<RealCall>(addr);
        load(g, c);
        g.cs = segment(c.cs), g.rip = c.ip, g.ss = segment(c.ss), g.rsp = c.sp;
        return set(g, false);
    }
    if (s.kind != Kind::kInterrupt && s.kind != Kind::kMouseCallback) return broken(g, "a return from the wrong mode");
    g = s.regs;
    set(g, s.protected_mode);
}

void Dpmi::mouse_callback(abi::x86::VmRegs& g) {
    if (!_mouse_handler.selector || !descriptor(_mouse_handler.selector)) return;
    if (!save(g, Kind::kMouseCallback)) return;
    const uint16_t ax = static_cast<uint16_t>(g.rax), bx = static_cast<uint16_t>(g.rbx), cx = static_cast<uint16_t>(g.rcx),
                   dx = static_cast<uint16_t>(g.rdx), si = static_cast<uint16_t>(g.rsi), di = static_cast<uint16_t>(g.rdi);
    enter_protected(g, _mouse_handler);
    g.rax = ax, g.rbx = bx, g.rcx = cx, g.rdx = dx, g.rsi = si, g.rdi = di;
    g.ds = g.es = g.fs = g.gs = {};
    const bool code32 = wide(_mouse_handler.selector), big = wide(g.ss.selector);
    for (const uint32_t v : {uint32_t{kHostSelector}, uint32_t{kDpmiHalts + kMouseReturn}}) {
        const uint32_t sp = static_cast<uint32_t>(g.rsp) - (code32 ? 4u : 2u);
        big ? void(g.rsp = sp) : low(g.rsp, sp);
        const uint32_t at = address(g.ss.selector, big ? sp : sp & 0xFFFFu);
        code32 ? _vm.put(at, v) : _vm.put(at, static_cast<uint16_t>(v));
    }
}

// Real mode called the address of a callback.
void Dpmi::callback(abi::x86::VmRegs& g, uint32_t index) {
    const Callback& c = _callbacks[index];
    if (!c.code.selector || !descriptor(c.code.selector) || !descriptor(c.block.selector)) return broken(g, "a call of a freed callback");
    uint64_t* const stack_desc = descriptor(c.stack);
    if (!stack_desc) return broken(g, "invalid callback stack selector");
    const uint32_t block = address(c.block.selector, c.block.offset);
    if (!_vm.at(block, sizeof(RealCall))) return broken(g, "invalid callback register block");
    RealCall r{};
    store(g, r);
    r.cs = kRom, r.ip = static_cast<uint16_t>(kDpmiStubs + (kFirstCallback + index) * kDpmiStub), r.ss = g.ss.selector, r.sp = static_cast<uint16_t>(g.rsp);
    _vm.put(block, r);
    if (!save(g, Kind::kCallback, block)) return broken(g, "too many nested interrupts");
    set_base(*stack_desc, static_cast<uint32_t>(r.ss) << 4);
    update(c.stack);
    const uint32_t flags = static_cast<uint32_t>(g.rflags);
    enter_protected(g, c.code);
    g.ds = segment(c.stack), g.rsi = r.sp;
    g.es = segment(c.block.selector), g.rdi = c.block.offset;
    g.fs = g.gs = {};
    push(g, {flags, kHostSelector, kDpmiHalts + kReturn});
}

// --- Exceptions ---

void Dpmi::exception(abi::x86::VmRegs& g, uint32_t vector, uint32_t error) {
    if (vector >= std::size(_exceptions)) return broken(g, "bad exception");
    const auto u32 = [](uint64_t v) { return static_cast<uint32_t>(v); };
    const Address& ext = _protected ? _pm_ext_exceptions[vector] : _rm_ext_exceptions[vector];
    if (ext.selector && ext.selector != kHostSelector) {
        const abi::x86::VmRegs at = g;
        const uint32_t info = _protected ? 0u : 1u;
        if (!save(g, Kind::kExtException)) return broken(g, "too many nested exceptions");
        enter_protected(g, ext);
        if (_wide) {
            push(g, {info, 0u, 0u, at.gs.selector, at.fs.selector, at.ds.selector, at.es.selector, at.ss.selector, u32(at.rsp), u32(at.rflags & ~kEflagsIopl), at.cs.selector, u32(at.rip), error,
                     kHostSelector, kDpmiHalts + kExceptionReturn});
        } else {
            push(g, {info, 0u, 0u, 0u, 0u, at.gs.selector, at.fs.selector, at.ds.selector, at.es.selector, at.ss.selector, u32(at.rsp), u32(at.rflags & ~kEflagsIopl), at.cs.selector, u32(at.rip),
                     error, kHostSelector, kDpmiHalts + kExceptionReturn});
        }
        return;
    }
    const Address& to = _exceptions[vector];
    if (to.selector == kHostSelector) {
        if (vector < 8 && vector != 6) return interrupt(g, vector);
        fprintf(stderr, "\r\nvrtl: exception %u, error code %x at %04x:%08x, stack %04x:%08x\r\n", vector, error, g.cs.selector, static_cast<unsigned>(g.rip), g.ss.selector,
                static_cast<unsigned>(g.rsp));
        return end(g, 255);
    }
    const abi::x86::VmRegs at = g;
    if (!save(g, Kind::kException)) return broken(g, "too many nested exceptions");
    enter_protected(g, to);
    push(g, {at.ss.selector, u32(at.rsp), u32(at.rflags & ~kEflagsIopl), at.cs.selector, u32(at.rip), error, kHostSelector, kDpmiHalts + kExceptionReturn});
}

void Dpmi::fault(abi::x86::VmRegs& g, uint32_t vector, uint32_t error) {
    constexpr uint32_t kInt = 2; // of the error code: it is a vector
    if (vector == kVecGp && g.cs.selector == kHostSelector && g.rip >= kDpmiHalts) {
        const uint32_t halt = static_cast<uint32_t>(g.rip) - kDpmiHalts;
        if (halt == kReturn || halt == kExceptionReturn || halt == kMouseReturn) return protected_return(g, halt == kExceptionReturn);
        if (halt == kToReal) return switch_mode(g, false);
        // The others were called: back to the caller, by RETF or IRET
        const uint32_t ip = pop(g), cs = pop(g);
        g.rip = ip, g.cs = segment(cs);
        if (halt == kSaveProtected) return;
        if (halt == kMsdosApi) {
            low(g.rax, 0x8001), g.rflags |= kEflagsCf;
            return;
        }
        if (halt >= kDefaultException) return broken(g, "an exception that nobody handles");
        const uint32_t flags = pop(g);
        g.rflags = (g.rflags & ~(kArithmetic | kEflagsIf)) | (flags & (kArithmetic | kEflagsIf));
        return default_handler(g, halt);
    }
    if (vector == kVecGp && (error & 7u) == kInt) {
        const uint32_t at = address(g.cs.selector, g.rip);
        uint32_t pref = 0;
        uint32_t len = 0;
        for (; pref < kMaxInsn; ++pref) {
            const uint8_t b = _vm.get<uint8_t>(at + pref);
            if (b == 0xCDu) { len = 2u; break; }
            if (b == 0xCEu || b == 0xCCu) { len = 1u; break; }
            if (b == 0x26u || b == 0x2Eu || b == 0x36u || b == 0x3Eu || b == 0x64u || b == 0x65u ||
                b == 0x66u || b == 0x67u || b == 0xF0u || b == 0xF2u || b == 0xF3u) continue;
            break;
        }
        if (len == 0u) return exception(g, vector, error);
        g.rip += pref + len;
        vector = error >> 3 & 0xFFu;
    } else if (vector == kVecGp && error == 0 && (g.rflags & kEflagsIf) && _vm.get<uint8_t>(address(g.cs.selector, g.rip)) == 0xF4) { // HLT
        ++g.rip;
        return _machine->wait();
    } else if (vector != 3) {
        return exception(g, vector, error);
    }
    // INT n
    const Address& to = _vectors[vector];
    if (to.selector == kHostSelector) return default_handler(g, vector);
    push(g, {static_cast<uint32_t>(g.rflags & ~kEflagsIopl), g.cs.selector, static_cast<uint32_t>(g.rip)});
    g.rflags &= ~(kEflagsTf | kEflagsIf);
    g.cs = segment(to.selector), g.rip = to.offset;
}

} // namespace vrtl
