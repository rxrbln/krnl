// vrtl: DPMI: the functions of INT 31h (DPMI 0.9 + 1.0)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "dos.h"
#include "dpmi.h"

#include "libc/string.h"

#include <iterator>

namespace vrtl {

using namespace hw;

enum : uint16_t { kUnsupported = 0x8001, kNoCallback = 0x8015, kBadValue = 0x8021, kBadAddress = 0x8024 };

static void low(uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }

void Dpmi::int31(abi::x86::VmRegs& g) {
    sync_dpmi1_state();
    const uint32_t ax = g.rax & 0xFFFFu;
    uint16_t error = 0;
    switch (ax >> 8) {
    case 0x00: error = descriptors(g); break;
    case 0x01: error = dos_memory(g); break;
    case 0x02: error = vectors(g); break;
    case 0x03:
        if (ax <= 0x0302) return call_real(g, ax != 0x0301, ax == 0x0300);
        error = translate(g);
        break;
    case 0x04:
        if (ax == 0x0400) {
            low(g.rax, kDpmiVersion), low(g.rbx, 0x0001), g.rcx = (g.rcx & ~0xFFull) | 4u, low(g.rdx, 0x0870); // 1.0, 32 bits, 486, PIC vectors
        } else if (ax == 0x0401) { // DPMI 1.0 Get Capabilities
            const uint32_t buf = address(g.es.selector, reach(g.rdi));
            if (!_vm.at(buf, 128)) {
                error = kBadAddress;
            } else {
                uint8_t info[128]{};
                info[0] = 1; // host major version
                info[1] = 0; // host minor version
                constexpr char kVendor[] = "vrtl DPMI 1.0";
                memcpy(info + 2, kVendor, sizeof(kVendor));
                _vm.copy_to(buf, info, sizeof(info));
                // Bit 0: Page Accessed/Dirty, Bit 4: Demand Zero Fill
                low(g.rax, 0x0011u), low(g.rcx, 0), low(g.rdx, 0);
            }
        } else {
            error = kUnsupported;
        }
        break;
    case 0x05:
    case 0x08: error = memory(g); break;
    case 0x06:
    case 0x07: // nothing is paged
        if (ax == 0x0604) low(g.rbx, 0), low(g.rcx, 4096);
        break;
    case 0x09: {
        if (ax > 0x0902) {
            error = kUnsupported;
            break;
        }
        const bool was = g.rflags & kEflagsIf;
        if (ax != 0x0902) g.rflags = ax & 1u ? g.rflags | kEflagsIf : g.rflags & ~kEflagsIf;
        g.rax = (g.rax & ~0xFFull) | was;
        break;
    }
    case 0x0E:
        if (ax == 0x0E00) low(g.rax, 0x0045); // there is a coprocessor, for the client too, of a 486
        else if (ax != 0x0E01) error = kUnsupported;
        break;
    default: error = kUnsupported;
    }
    g.rflags = error ? g.rflags | kEflagsCf : g.rflags & ~kEflagsCf;
    if (error) low(g.rax, error);
}

// Functions 02xxh (including DPMI 1.0 0210h-0213h extended exception handlers)
uint16_t Dpmi::vectors(abi::x86::VmRegs& g) {
    const uint32_t which = g.rbx & 0xFFu, function = g.rax & 0xFFu;
    if (function < 2) {
        uint16_t v[2] = {_vm.get<uint16_t>(which * 4u), _vm.get<uint16_t>(which * 4u + 2u)};
        if (function == 0) return low(g.rcx, v[1]), low(g.rdx, v[0]), uint16_t{0};
        v[0] = static_cast<uint16_t>(g.rdx), v[1] = static_cast<uint16_t>(g.rcx);
        _vm.put(which * 4u, v);
        return 0;
    }
    if (function >= 0x10u && function <= 0x13u) {
        if (which >= std::size(_exceptions)) return kBadValue;
        const bool is_rm = (function & 1u) != 0;
        const bool is_set = function >= 0x12u;
        Address& slot = is_rm ? _rm_ext_exceptions[which] : _pm_ext_exceptions[which];
        if (is_set) {
            if (!descriptor(static_cast<uint32_t>(g.rcx))) return 0x8022;
            slot = {static_cast<uint16_t>(g.rcx), reach(g.rdx)};
            return 0;
        }
        const Address a = slot.selector ? slot : (is_rm ? Address{kHostSelector, kDpmiHalts + kDefaultException + which} : _exceptions[which]);
        low(g.rcx, a.selector);
        if (_wide) g.rdx = a.offset;
        else low(g.rdx, a.offset);
        return 0;
    }
    if (function > 5 || (function < 4 && which >= std::size(_exceptions))) return function > 5 ? kUnsupported : kBadValue;
    Address& a = function < 4 ? _exceptions[which] : _vectors[which];
    if (function & 1u) {
        if (!descriptor(static_cast<uint32_t>(g.rcx))) return 0x8022;
        a = {static_cast<uint16_t>(g.rcx), reach(g.rdx)};
        return 0;
    }
    low(g.rcx, a.selector);
    if (_wide) g.rdx = a.offset;
    else low(g.rdx, a.offset);
    return 0;
}

// Functions 0303h to 0306h
uint16_t Dpmi::translate(abi::x86::VmRegs& g) {
    auto real = [](uint32_t index) { return static_cast<uint16_t>(kDpmiStubs + index * kDpmiStub); };
    auto index_register = [&](uint64_t& r, uint32_t v) { _wide ? void(r = v) : low(r, v); };
    switch (g.rax & 0xFFu) {
    case 0x03:
        if (!descriptor(g.ds.selector) || !descriptor(g.es.selector)) return 0x8022;
        for (uint32_t i = 0; i < kDpmiCallbacks; ++i) {
            Callback& c = _callbacks[i];
            if (c.code.selector) continue;
            if (!c.stack && !(c.stack = selector_for(0, 0xFFFF, kSegData16))) return 0x8011;
            c.code = {g.ds.selector, reach(g.rsi)}, c.block = {g.es.selector, reach(g.rdi)};
            low(g.rcx, kRom), low(g.rdx, real(kFirstCallback + i));
            return 0;
        }
        return kNoCallback;
    case 0x04: {
        const uint32_t off = g.rdx & 0xFFFFu, base_off = real(kFirstCallback);
        if ((g.rcx & 0xFFFFu) != kRom || off < base_off || ((off - base_off) % kDpmiStub) != 0) return kBadAddress;
        const uint32_t i = (off - base_off) / kDpmiStub;
        if (i >= kDpmiCallbacks || !_callbacks[i].code.selector) return kBadAddress;
        _callbacks[i].code = {};
        return 0;
    }
    case 0x05: // there is no state to save
        low(g.rax, 0), low(g.rbx, kRom), low(g.rcx, real(kSaveState) + 2u); // its far return
        low(g.rsi, kHostSelector), index_register(g.rdi, kDpmiHalts + kSaveProtected);
        return 0;
    case 0x06:
        low(g.rbx, kRom), low(g.rcx, real(kToProtected));
        low(g.rsi, kHostSelector), index_register(g.rdi, kDpmiHalts + kToReal);
        return 0;
    default: return kUnsupported;
    }
}

} // namespace vrtl
