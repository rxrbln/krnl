// vrtl: DPMI: installation, the client's start and end, and switches of the mode
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dpmi.h"

#include <iterator>

#include "bios_data.h"
#include "dos.h"
#include "dos_data.h"

#include "libc/stdio.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

static void low(uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
static abi::x86::VmSeg segment(uint32_t selector) { return {static_cast<uint16_t>(selector), 0, 0, 0}; }

void Dpmi::install(Machine& machine) {
    _machine = &machine;
    for (uint32_t i = 0; i < kFirstCallback + kDpmiCallbacks; ++i) {
        const uint8_t code[kDpmiStub] = {0xE6, kFirmwarePort, 0xCB, 0x90}; // OUT; RETF
        _vm.put(linear(kRom, kDpmiStubs + i * kDpmiStub), code);
    }
    constexpr uint8_t kHlt = 0xF4;
    if (uint8_t* const p = _vm.at(linear(kRom, kDpmiHalts), kDefaultException + 32u))
        memset(p, kHlt, kDefaultException + 32u);
}

void Dpmi::push_client() {
    Client c;
    c.wide = _wide;
    c.table = std::move(_table);
    c.used = std::move(_used);
    c.saved = std::move(_saved);
    memcpy(c.vectors, _vectors, sizeof(_vectors));
    memcpy(c.exceptions, _exceptions, sizeof(_exceptions));
    c.mouse_handler = _mouse_handler;
    memcpy(c.pm_ext_exceptions, _pm_ext_exceptions, sizeof(_pm_ext_exceptions));
    memcpy(c.rm_ext_exceptions, _rm_ext_exceptions, sizeof(_rm_ext_exceptions));
    memcpy(c.callbacks, _callbacks, sizeof(_callbacks));
    c.linear_blocks = std::move(_linear_blocks);
    c.phys_maps = std::move(_phys_maps);
    c.dpmi1_owner = _dpmi1_owner;
    c.real_stack = _real_stack, c.locked = _locked, c.mouse_mask = _mouse_mask;
    c.locked_base = _locked_base;
    c.environment = _environment, c.psp = _psp, c.psp_sel = _psp_sel, c.pm_dta = _pm_dta;
    _clients.push_back(std::move(c));
}

void Dpmi::pop_client() {
    Client c = std::move(_clients.back());
    _clients.pop_back();
    _wide = c.wide;
    _table = std::move(c.table);
    _used = std::move(c.used);
    _saved = std::move(c.saved);
    memcpy(_vectors, c.vectors, sizeof(_vectors));
    memcpy(_exceptions, c.exceptions, sizeof(_exceptions));
    _mouse_handler = c.mouse_handler;
    memcpy(_pm_ext_exceptions, c.pm_ext_exceptions, sizeof(_pm_ext_exceptions));
    memcpy(_rm_ext_exceptions, c.rm_ext_exceptions, sizeof(_rm_ext_exceptions));
    memcpy(_callbacks, c.callbacks, sizeof(_callbacks));
    _linear_blocks = std::move(c.linear_blocks);
    _phys_maps = std::move(c.phys_maps);
    _dpmi1_owner = c.dpmi1_owner;
    _real_stack = c.real_stack, _locked = c.locked, _mouse_mask = c.mouse_mask;
    _locked_base = c.locked_base;
    _environment = c.environment, _psp = c.psp, _psp_sel = c.psp_sel, _pm_dta = c.pm_dta;
}

void Dpmi::sync_ldt(size_t old_count) {
    const size_t n = _table.size() > old_count ? _table.size() : old_count;
    if (!n) return;
    std::vector<uint64_t> buf(n, 0);
    for (size_t i = 0; i < _table.size(); ++i) buf[i] = _table[i];
    _vm.set_ldt(0, static_cast<uint32_t>(n), buf.data());
}

void Dpmi::describe(abi::x86::VmRegs& g) {
    if (_protected || (_active && _clients.size() >= kMaxClients)) return;
    low(g.rax, 0), low(g.rbx, 1), g.rcx = (g.rcx & ~0xFFull) | 4u, low(g.rdx, kDpmiVersion); // 32-bit programs, a 486, version 1.0
    low(g.rsi, ((kSlices + 1u) * kRealSlice + kXferBytes) / 16u);                           // paragraphs for real stacks + DOS translation buffer
    g.es = {kRom, hw::kSegData16, 0xFFFF, uint64_t{kRom} << 4};
    low(g.rdi, kDpmiStubs + kEnter * kDpmiStub);
}

void Dpmi::enter(abi::x86::VmRegs& g) {
    const uint32_t stack = linear(g.ss.selector, g.rsp);
    const uint16_t ip = _vm.get<uint16_t>(stack), cs = _vm.get<uint16_t>(stack + 2u);
    const bool nested = _active;
    const size_t old_ldt = _table.size();
    if (nested) {
        if (_clients.size() >= kMaxClients) {
            g.rflags |= kEflagsCf, low(g.rax, 0x8011);
            return;
        }
        push_client();
    }
    _wide = g.rax & 1u;
    _real_stack = g.es.selector, _psp = _dos.psp();
    _table.assign(kFirstSelector, 0), _used.assign(kFirstSelector, 0);
    _memory.free_all(client_owner()), _saved.clear();
    _linear_blocks.clear(), _phys_maps.clear(), _dpmi1_owner = 0;
    _mouse_handler = {}, _mouse_mask = 0;
    if (Mouse* const m = _dos.mouse()) m->set_callback(0, 0, 0);
    for (Callback& c : _callbacks) c = {};
    for (uint32_t i = 0; i < std::size(_vectors); ++i) _vectors[i] = {kHostSelector, kDpmiHalts + i};
    for (uint32_t i = 0; i < std::size(_exceptions); ++i) _exceptions[i] = {kHostSelector, kDpmiHalts + kDefaultException + i};
    for (Address& a : _pm_ext_exceptions) a = {};
    for (Address& a : _rm_ext_exceptions) a = {};

    _used[kHostSelector >> 3] = 1;
    _table[kHostSelector >> 3] = make(linear(kRom, 0), 0xFFFF, kSegCode16);
    sync_ldt(old_ldt);
    constexpr uint32_t kLocked = (kSlices + 1u) * kLockedSlice;
    _locked_base = _memory.allocate(kLocked, client_owner());
    _locked = _locked_base ? selector_for(_locked_base, kLocked - 1u, _wide ? kSegData32 : kSegData16) : 0;
    const uint32_t environment = linear(_psp, kPspEnv);
    _environment = _vm.get<uint16_t>(environment);
    const uint16_t code = selector_for(static_cast<uint32_t>(cs) << 4, 0xFFFF, kSegCode16), data = selector_for(static_cast<uint32_t>(g.ds.selector) << 4, 0xFFFF, kSegData16);
    const uint16_t ss = g.ss.selector == g.ds.selector ? data : selector_for(static_cast<uint32_t>(g.ss.selector) << 4, 0xFFFF, kSegData16);
    const uint16_t psp = selector_for(linear(_psp, 0), kPspBytes - 1u, kSegData16);
    const uint16_t env = _environment ? selector_for(linear(_environment, 0), 0xFFFF, kSegData16) : 0;
    if (!_locked || !psp || (_environment && !env)) {
        _memory.free_all(client_owner());
        if (nested) {
            const size_t cur_ldt = _table.size();
            pop_client();
            sync_ldt(cur_ldt);
            if (Mouse* const m = _dos.mouse()) {
                const bool on = _mouse_mask && _mouse_handler.selector;
                m->set_callback(on ? _mouse_mask : 0u, on ? kRom : 0u, on ? static_cast<uint16_t>(kDpmiStubs + kMouseCallback * kDpmiStub) : 0u);
            }
        }
        g.rflags |= kEflagsCf, low(g.rax, 0x8011);
        return;
    }
    _vm.put(environment, env);
    _psp_sel = psp;
    _pm_dta = {psp, kPspTail};
    _active = true;
    if (_machine) _machine->set_dpmi_int31_hooked(_vectors[0x31].selector != kHostSelector);
    set(g, true);
    g.cs = segment(code), g.rip = ip;
    g.ss = segment(ss), g.rsp = static_cast<uint16_t>(g.rsp + 4u);
    g.ds = segment(data), g.es = segment(psp), g.fs = g.gs = {};
    g.rflags &= ~(kEflagsCf | kEflagsVm);
}

void Dpmi::stub(abi::x86::VmRegs& g, uint32_t index) {
    if (index == kEnter) return enter(g);
    if (!_active) return;
    if (index == kToProtected) return switch_mode(g, true);
    if (index == kRealReturn) return real_return(g);
    if (index == kMouseCallback) return mouse_callback(g);
    if (index >= kFirstCallback && index < kFirstCallback + kDpmiCallbacks) callback(g, index - kFirstCallback);
}

// Function 0306h's addresses: AX, CX, DX, (E)BX, SI and (E)DI are the new DS, ES, SS, (E)SP, CS and (E)IP.
void Dpmi::switch_mode(abi::x86::VmRegs& g, bool to_protected) {
    set(g, to_protected);
    g.ds = segment(static_cast<uint32_t>(g.rax)), g.es = segment(static_cast<uint32_t>(g.rcx)), g.ss = segment(static_cast<uint32_t>(g.rdx)), g.cs = segment(static_cast<uint32_t>(g.rsi));
    g.fs = g.gs = {};
    g.rsp = to_protected ? reach(g.rbx) : g.rbx & 0xFFFFu, g.rip = to_protected ? reach(g.rdi) : g.rdi & 0xFFFFu;
}

// The client ends as a DOS program does: with INT 21h, AH=4Ch in real mode.
void Dpmi::end(abi::x86::VmRegs& g, uint8_t code) {
    const uint16_t ending_psp = _psp, ending_real_stack = _real_stack;
    _vm.put(linear(_psp, kPspEnv), _environment);
    _memory.free_all(client_owner());
    const size_t old_ldt = _table.size();
    if (!_clients.empty()) {
        pop_client();
        sync_ldt(old_ldt);
        if (Mouse* const m = _dos.mouse()) {
            const bool on = _mouse_mask && _mouse_handler.selector;
            m->set_callback(on ? _mouse_mask : 0u, on ? kRom : 0u, on ? static_cast<uint16_t>(kDpmiStubs + kMouseCallback * kDpmiStub) : 0u);
        }
        _active = true;
        if (_machine) _machine->set_dpmi_int31_hooked(_vectors[0x31].selector != kHostSelector);
    } else {
        _active = false;
        _saved.clear();
        _table.clear();
        _used.clear();
        sync_ldt(old_ldt);
        _linear_blocks.clear();
        _phys_maps.clear();
        _dpmi1_owner = 0;
        _psp = 0;
        _mouse_handler = {}, _mouse_mask = 0;
        if (Mouse* const m = _dos.mouse()) m->set_callback(0, 0, 0);
        if (_machine) _machine->set_dpmi_int31_hooked(false);
    }
    g.ds = g.es = g.fs = g.gs = segment(ending_psp);
    g.rflags = kEflagsFixed;
    const uint16_t saved_stack = _real_stack;
    _real_stack = ending_real_stack;
    enter_real(g, kRom, 0x21 * kStub, true);
    _real_stack = saved_stack;
    low(g.rax, 0x4C00u | code);
}

// Called from Dos::end() when a DOS process terminates in real mode: clean up if it owns the active DPMI client.
void Dpmi::on_dos_end(uint16_t psp) {
    if (!_active || _psp != psp) return;
    _vm.put(linear(_psp, kPspEnv), _environment);
    _memory.free_all(client_owner());
    const size_t old_ldt = _table.size();
    if (!_clients.empty()) {
        pop_client();
        sync_ldt(old_ldt);
        if (Mouse* const m = _dos.mouse()) {
            const bool on = _mouse_mask && _mouse_handler.selector;
            m->set_callback(on ? _mouse_mask : 0u, on ? kRom : 0u, on ? static_cast<uint16_t>(kDpmiStubs + kMouseCallback * kDpmiStub) : 0u);
        }
        _active = true;
        _protected = false;
        if (_machine) _machine->set_dpmi_int31_hooked(_vectors[0x31].selector != kHostSelector);
    } else {
        _active = false;
        _protected = false;
        _table.clear();
        _used.clear();
        sync_ldt(old_ldt);
        _saved.clear();
        _linear_blocks.clear();
        _phys_maps.clear();
        _dpmi1_owner = 0;
        _psp = 0;
        _mouse_handler = {}, _mouse_mask = 0;
        if (Mouse* const m = _dos.mouse()) m->set_callback(0, 0, 0);
        if (_machine) _machine->set_dpmi_int31_hooked(false);
    }
}

void Dpmi::broken(abi::x86::VmRegs& g, const char* why) {
    fprintf(stderr, "\r\nvrtl: DPMI: %s at %04x:%08x\r\n", why, g.cs.selector, static_cast<unsigned>(g.rip));
    end(g, 255);
}

} // namespace vrtl
