// vrtl: DPMI: interrupts, exceptions and calls between protected and real mode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "dos.h"
#include "dos_data.h"
#include "dpmi.h"

#include "hw/i8259.h"
#include "libc/stdio.h"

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

// An INT n that no handler of the client has taken
void Dpmi::default_handler(abi::x86::VmRegs& g, uint32_t vector) {
    const uint32_t ax = g.rax & 0xFFFFu;
    if (vector == 0x31) return int31(g);
    if (vector == 0x21 && ax >> 8 == 0x4C) return end(g, static_cast<uint8_t>(ax));
    if (vector == 0x2F && ax == 0x1680) {
        g.rax &= ~0xFFull;
        if (_machine && !_machine->pic_pending()) _machine->wait();
        return;
    }
    if (vector == 0x2F && ax == 0x1686) return low(g.rax, 0);          // in protected mode
    if (vector == Mouse::kVector) {
        if (ax == 0x0000 || ax == 0x0021) {
            _mouse_handler = {}, _mouse_mask = 0;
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
    const uint16_t cs = vector ? _vm.get<uint16_t>(which * 4u + 2u) : c.cs, ip = vector ? _vm.get<uint16_t>(which * 4u) : c.ip;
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
    const uint16_t dst_ss = c.ss || c.sp ? c.ss : _real_stack;
    const uint16_t dst_sp = c.ss || c.sp ? c.sp : static_cast<uint16_t>(g.rsp + frame);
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
        const RealCall c = _vm.get<RealCall>(address(g.es.selector, reach(g.rdi)));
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
