// vrtl: a DPMI 1.0 host: DOS programs in protected mode, where the VM has that only in ring 3
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "high_memory.h"
#include "hw/x86_regs.h"
#include "machine.h"

#include "abi/endian.h"
#include <initializer_list>
#include <vector>

namespace vrtl {

class Dos;

constexpr uint16_t kDpmiVersion = 0x0100; // 1.00

// Code of the host in the ROM: an OUT and a far return for real mode, and HLTs, which fault in ring 3.
constexpr uint16_t kDpmiStubs = 0xE00, kDpmiHalts = 0x1000;
constexpr uint32_t kDpmiStub = 4, kDpmiCallbacks = 16;

class Dpmi {
public:
    Dpmi(Vm& vm, Dos& dos, HighMemory& memory) : _vm(vm), _dos(dos), _memory(memory) {}

    static bool wanted(const abi::VmCaps& caps) { return (caps.caps & abi::kVmCapUser32) && !(caps.caps & abi::kVmCapProtected32); }
    void install(Machine& machine);
    bool installed() const { return _machine != nullptr; }
    bool active() const { return _active; }
    bool protected_mode() const { return _protected; }
    uint16_t psp() const { return _psp; }
    void on_dos_end(uint16_t psp);

    void describe(abi::x86::VmRegs& g);             // INT 2Fh, AX=1687h
    void stub(abi::x86::VmRegs& g, uint32_t index); // from real mode
    void fault(abi::x86::VmRegs& g, uint32_t vector, uint32_t error);
    void interrupt(abi::x86::VmRegs& g, uint32_t vector); // of a device, or INT n in protected mode
    // Whether interrupt() has to deliver a vector
    bool takes(uint32_t vector) const { return _protected || (_active && _vectors[vector].selector != kHostSelector); }
    uint32_t vm86_run_flags() const {
        if (!_active) return 0u;
        if (!_protected) {
            return (_vectors[0x1C].selector != kHostSelector ||
                    _vectors[0x23].selector != kHostSelector ||
                    _vectors[0x24].selector != kHostSelector)
                       ? abi::x86::kVmRunTrapDpmiInts
                       : 0u;
        }
        return _vectors[0x31].selector == kHostSelector ? abi::x86::kVmRunFastDpmiInt31 : 0u;
    }

private:
    enum Stub : uint32_t { kEnter, kToProtected, kRealReturn, kSaveState, kMouseCallback, kFirstCallback };
    enum Halt : uint32_t { kDefault, kReturn = 256, kExceptionReturn, kToReal, kSaveProtected, kMouseReturn, kMsdosApi, kDefaultException };
    enum class Kind : uint8_t { kReflected, kCalled, kRealInterrupt, kInterrupt, kException, kExtException, kCallback, kMouseCallback };
    static constexpr uint16_t kHostSelector = 1 << 3 | 7;
    static constexpr uint32_t kFirstSelector = 16, kSelectors = 8192;
    static constexpr uint32_t kSlices = 12, kRealSlice = 0x400, kLockedSlice = 0x1000, kXferBytes = 0x1000; // stacks + 4 KiB DOS translation buffer

    struct Address {
        uint16_t selector = 0;
        uint32_t offset = 0;
    };
    struct Saved { // what goes on after a call into the other mode
        Kind kind;
        bool protected_mode;
        abi::x86::VmRegs regs;
        uint32_t block; // real mode call structure
    };
    struct [[gnu::packed]] RealCall {
        abi::Le<uint32_t> edi, esi, ebp, reserved, ebx, edx, ecx, eax;
        abi::Le<uint16_t> flags, es, ds, fs, gs, ip, cs, sp, ss;
    };
    struct Callback {
        Address code, block;
        uint16_t stack = 0; // selector of the real mode stack
    };
    struct LinearBlock {
        uint32_t base = 0, size = 0;
        std::vector<uint16_t> attrs;
    };
    struct PhysMap {
        uint32_t base = 0, size = 0;
    };

    static constexpr uint32_t kMaxClients = 16;
    struct Client {
        bool wide = false;
        std::vector<uint64_t> table;
        std::vector<uint8_t> used;
        std::vector<Saved> saved;
        Address vectors[256]{}, exceptions[32]{}, mouse_handler{};
        Address pm_ext_exceptions[32]{}, rm_ext_exceptions[32]{};
        Callback callbacks[kDpmiCallbacks]{};
        std::vector<LinearBlock> linear_blocks;
        std::vector<PhysMap> phys_maps;
        uint32_t dpmi1_owner = 0;
        uint16_t real_stack = 0, locked = 0, mouse_mask = 0;
        uint32_t locked_base = 0;
        uint16_t environment = 0, psp = 0, psp_sel = 0;
        Address pm_dta{};
    };

    HighMemory::Owner client_owner() const { return static_cast<HighMemory::Owner>(HighMemory::kDpmi + _clients.size()); }
    void push_client();
    void pop_client();
    void sync_ldt(size_t old_count);

    // Descriptors
    uint64_t* descriptor(uint32_t selector);
    bool protected_selector(uint32_t selector) const;
    bool update(uint32_t selector);
    uint16_t allocate_selectors(uint32_t n);
    uint16_t selector_for(uint32_t base, uint32_t limit, uint16_t attributes);
    uint16_t segment_to_descriptor(uint16_t seg);
    static uint64_t make(uint32_t base, uint32_t limit, uint16_t attributes);
    static uint32_t base(uint64_t d) { return static_cast<uint32_t>((d >> 16 & 0xFFFFFFu) | (d >> 32 & 0xFF000000u)); }
    static uint16_t attributes(uint64_t d) { return static_cast<uint16_t>((d >> 40 & 0xFFu) | (d >> 44 & 0xF00u)); }
    void set_base(uint64_t& d, uint32_t base);
    bool set_limit(uint64_t& d, uint32_t limit);
    uint32_t address(uint16_t selector, uint64_t offset); // linear
    bool wide(uint16_t selector);                         // the D bit
    uint32_t reach(uint64_t r) const { return static_cast<uint32_t>(_wide ? r : r & 0xFFFFu); }

    // Memory above the first megabyte
    void sync_dpmi1_state();
    LinearBlock* find_linear(uint32_t handle);

    // INT 31h
    void int31(abi::x86::VmRegs& g);
    uint16_t descriptors(abi::x86::VmRegs& g); // these return an error or 0
    uint16_t dos_memory(abi::x86::VmRegs& g);
    uint16_t vectors(abi::x86::VmRegs& g);
    uint16_t translate(abi::x86::VmRegs& g);
    uint16_t memory(abi::x86::VmRegs& g);

    // Calls into the other mode
    void push(abi::x86::VmRegs& g, std::initializer_list<uint32_t> values);
    uint32_t pop(abi::x86::VmRegs& g);
    void set(abi::x86::VmRegs& g, bool protected_mode);
    bool save(const abi::x86::VmRegs& g, Kind kind, uint32_t block = 0);
    void enter_real(abi::x86::VmRegs& g, uint16_t cs, uint16_t ip, bool interrupt);
    void enter_protected(abi::x86::VmRegs& g, const Address& to);
    void reflect(abi::x86::VmRegs& g, uint32_t vector, Kind kind);
    void call_real(abi::x86::VmRegs& g, bool interrupt, bool vector);
    void load(abi::x86::VmRegs& g, const RealCall& c);
    void store(const abi::x86::VmRegs& g, RealCall& c);
    void real_return(abi::x86::VmRegs& g);
    void protected_return(abi::x86::VmRegs& g, bool exception);
    void callback(abi::x86::VmRegs& g, uint32_t index);
    void mouse_callback(abi::x86::VmRegs& g);
    void default_handler(abi::x86::VmRegs& g, uint32_t vector);
    bool translate_int10(abi::x86::VmRegs& g);
    bool translate_int21(abi::x86::VmRegs& g);
    void exception(abi::x86::VmRegs& g, uint32_t vector, uint32_t error);
    void switch_mode(abi::x86::VmRegs& g, bool to_protected);

    void enter(abi::x86::VmRegs& g);
    void end(abi::x86::VmRegs& g, uint8_t code);
    void broken(abi::x86::VmRegs& g, const char* why);

    Vm& _vm;
    Dos& _dos;
    Machine* _machine = nullptr;
    bool _active = false, _protected = false, _wide = false;
    std::vector<uint64_t> _table;
    std::vector<uint8_t> _used;
    HighMemory& _memory;
    std::vector<Saved> _saved;
    Address _vectors[256], _exceptions[32], _mouse_handler{};
    Address _pm_ext_exceptions[32]{}, _rm_ext_exceptions[32]{};
    Callback _callbacks[kDpmiCallbacks];
    std::vector<LinearBlock> _linear_blocks;
    std::vector<PhysMap> _phys_maps;
    uint32_t _dpmi1_owner = 0;
    uint16_t _real_stack = 0, _locked = 0, _mouse_mask = 0; // segment, selector, mouse event mask
    uint32_t _locked_base = 0;
    uint16_t _environment = 0, _psp = 0, _psp_sel = 0;
    Address _pm_dta{};
    std::vector<Client> _clients; // suspended parent DPMI clients
};

} // namespace vrtl
