// vrtl: interpreter for code that accesses memory of devices; it leaves the hot parts to the JIT
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vm.h"
#include "jit.h"
#include "jit_state.h"
#include "x86_decode.h"
#include "x87.h"

#include <vector>

namespace vrtl {

class Vga;

class Cpu;
class Machine;

class Interpreter {
public:
    static constexpr uint32_t kHot = 256, kSoftHot = 160; // times until an instruction's region is translated

    Interpreter(Machine& machine, Cpu& cpu, uint32_t hot = kHot) : _machine(machine), _cpu(cpu), _hot(hot) { _state.interpreter = this; } // hot 0: never

    // Carries out the guest's instruction, and those after it as long as they keep using devices, which saves
    // an exit for each. Leaves the others to the CPU, as those it does not know or that fault.
    // False if that is already the first one.
    // With masked only while interrupts are off. With other CPUs in the machine it carries out just one, as its accesses
    // to RAM are not atomic.
    bool run(uint64_t until, bool masked = false, abi::x86::VmRegs* preloaded = nullptr, uint32_t initial_linger = 0);
    bool deliver_event(uint32_t vector, bool has_err, uint32_t err);
    bool translate_va(uint64_t va, uint64_t& gpa) { return translate(va, false, gpa); }
    void translate(bool on);
    const Jit& jit() const { return _jit; }
    Jit& jit() { return _jit; }
    JitState& state() { return _state; }
    void flush_tlb(bool keep_global = false);
    void invlpg(uint64_t va);
    bool if_flag() const { return (_g.rflags & 0x200ull) != 0; }
    uint64_t take_executed() {
        const uint64_t e = _executed;
        _executed = 0;
        return e;
    }
    bool take_access_fault(uint32_t& address, bool& is_write) {
        if (!_access_fault) return false;
        address = _access_address;
        is_write = _access_write;
        _access_fault = false;
        return true;
    }
    bool take_fault(uint32_t& vec, uint32_t& err) {
        if (!_fault) return false;
        _fault = false, vec = _fault_vec, err = _fault_err;
        return true;
    }
    int32_t take_fault_vec() {
        if (!_fault) return -1;
        _fault = false;
        return static_cast<int32_t>(_fault_vec);
    }

private:
    friend class Jit;
    friend struct JitCalls;

    // About as many instructions as an exit costs time
    static constexpr uint32_t kLinger = 256, kClock = 1024, kSoftClock = 65536, kLeastClock = 512;
    static constexpr size_t kPages = sizeof(uintptr_t) == 8 ? JitState::kLines64 : JitState::kLines,
                            kInsns = kHaveJit ? 16384 : 4096; // without a backend it is a small machine

    struct Page {
        uint64_t va = ~0ull, gpa = 0;
        uint8_t* host = nullptr; // or a device
        uint32_t gen = 0;
        bool write = false, global = false, exec = false, ro_shown = false;
        Vga* planes = nullptr; // the device, if it is the VGA's planes and needs no lock
    };
    struct Cached {
        uint64_t va = ~0ull;
        uint8_t mode = 0;
        uint8_t bytes[16]{};
        Insn insn{};
        uint32_t hits = 0, checked_gen = 0;
        uint64_t cr3 = 0;
        JitShape shape{};
        Region* region = nullptr;
    };
    struct Operand {
        bool memory = false;
        uint8_t reg = 0;
        uint64_t va = 0;
    };

    // Memory; these clear _ok where the CPU would fault.
    uint8_t* user_ptr(uint64_t va, uint32_t bytes = 1) const;
    bool translate(uint64_t va, bool write, uint64_t& gpa, uint32_t* flags = nullptr, bool exec = false);
    const Page* page(uint64_t va, bool write, bool exec = false);
    const Page* planes(uint64_t va, uint32_t bytes, bool write); // of an access that is all in the VGA's planes, else nullptr
    uint64_t linear(Seg seg, uint64_t offset, uint32_t bytes, bool write);
    uint64_t load(uint64_t va, uint32_t bytes);
    void store(uint64_t va, uint32_t bytes, uint64_t v);
    void flush(bool unpaged_pe_switch = false);
    void note_large(uint64_t va, uint64_t mask);
    void update_cpl();
    void fill(uint64_t va); // the line of translated code
    size_t code(uint64_t va, const uint8_t*& p, uint8_t (&joined)[kMaxInsn]); // bytes of code at p, or 0
    Cached* fetch();
    void set_shape();
    JitState::Segment jit_segment(Seg seg, const abi::x86::VmSeg& desc);
    Region* region(Cached& c, bool backedge = false);
    bool run_region(Region& r, uint32_t& instructions);

    bool attempt(const Insn& in); // changes nothing if it fails

    bool step(const Insn& in);
    bool step_0f(const Insn& in);
    bool step_x87(const Insn& in);
    bool step_sse(const Insn& in);
    bool step_sse_38(const Insn& in);
    bool step_sse_3a(const Insn& in);
    bool string(const Insn& in);
    uint32_t plane_run(const Insn& in, bool from, uint32_t most);
    uint32_t ram_run(const Insn& in, bool from, uint32_t most);
    uint32_t ram_run_rev(const Insn& in, bool from, uint32_t most);
    uint32_t ram_scan_cmp(const Insn& in, uint32_t most, bool& finished);
    bool string_io(const Insn& in);
    bool multiply(const Insn& in, const Operand& o);
    bool ports_allowed() const;
    bool port(const Insn& in, uint16_t port, bool input);

    uint64_t& gpr(uint32_t n);
    uint64_t reg(uint32_t n, uint32_t bytes, bool rex);
    void set_reg(uint32_t n, uint32_t bytes, bool rex, uint64_t v);
    uint64_t offset(const Insn& in);
    Operand operand(const Insn& in, uint32_t bytes, bool write);
    uint64_t get(const Operand& o, uint32_t bytes, bool rex) { return o.memory ? load(o.va, bytes) : reg(o.reg, bytes, rex); }
    void put(const Operand& o, uint32_t bytes, bool rex, uint64_t v) { o.memory ? store(o.va, bytes, v) : set_reg(o.reg, bytes, rex, v); }
    void push(uint32_t bytes, uint64_t v);
    uint64_t pop(uint32_t bytes);
    void jump(uint64_t to, uint32_t bytes);
    bool read_desc(uint16_t sel, abi::x86::VmSeg& out, bool system16 = false, bool* not_present = nullptr, uint64_t* raw = nullptr);
    bool load_seg(Seg seg, uint16_t sel);
    bool check_far_target(uint16_t to_cs, uint64_t to_ip, bool is_ret, abi::x86::VmSeg& cs_desc, uint32_t& new_cpl, uint64_t* gate = nullptr);
    bool guest_tables() const;
    bool far_transfer(uint16_t sel, uint64_t ip, uint32_t bytes, uint64_t next, bool call);
    bool call_gate(uint16_t sel, uint64_t gate, uint32_t next);
    void clear_priv_data_segs(uint32_t new_cpl);
    bool deliver_pm(uint32_t vec, bool has_err, uint32_t err, uint64_t ret_ip, bool soft_int = false);
    bool raise_fault(uint32_t vec, bool has_err = false, uint32_t err = 0);

    Machine& _machine;
    Cpu& _cpu;
    uint32_t _hot;
    JitState _state{};
    abi::x86::VmRegs& _g = _state.g;
    Jit _jit{*this};
    JitShape _shape{};
    uint8_t _mode = 0, _stack = 0, _cpl = 0; // bytes of addresses in the code and stack segments, active TLB ring (0=sup, 1=user)
    bool _ok = true, _device = false, _vga_device = false, _last = false, _supervisor = false, _linux_user = false;
    bool _access_fault = false, _access_write = false;
    uint32_t _access_address = 0;
    bool _pf_fault = false, _fault = false, _fault_has_err = false;
    uint32_t _pf_err = 0, _fault_vec = 0, _fault_err = 0;
    uint64_t _pf_va = 0, _dr[8]{}, _executed = 0;
    uint64_t _looked_at = 0;                         // at the clock, by software CPUs
    uint32_t _clock = 0, _clock_limit = kLeastClock; // the instructions since then, and those until the next look
    uint64_t& _cr2 = _state.cr2;
    bool _region_changed = false; // by an instruction that the interpreter carries out for translated code
    static constexpr uint32_t kMaxLarge = 64;
    struct LargeRange {
        uint64_t base = 0, mask = 0;
    };
    uint64_t _tlb_cr0 = 0, _tlb_cr3 = 0, _tlb_cr4 = 0, _tlb_efer = 0;
    uint32_t _tlb_map_gen = 0, _tlb_gen = 1, _global_gen = 1;
    abi::x86::VmRegs _hw_last_g{};
    uint32_t _hw_last_map_gen = 0;
    bool _hw_last_valid = false, _hw_jit_stale = false;
    struct ShapeCache {
        bool valid = false;
        bool linux_user = false;
        uint8_t mode = 0, stack = 0, cpl = 0, vga_view = 0;
        uint32_t map_gen = 0;
        uint64_t cr0_bits = 0, rflags_vm = 0, efer_lma = 0;
        abi::x86::VmSeg segs[6]{};
        uint8_t* user_base = nullptr;
        uint64_t user_size = 0;
    } _shape_cache{};
    LargeRange _large[kMaxLarge]{};
    uint32_t _large_count = 0;
    bool _large_overflow = false;
    std::vector<Page> _pages[2]{};
    Page _user_pages[2]{};
    uint8_t _user_page_idx = 0;
    std::vector<Cached> _insns{};
    X87& _x87 = _state.x87;
    JitState::Sse& _sse = _state.sse;
};

} // namespace vrtl
