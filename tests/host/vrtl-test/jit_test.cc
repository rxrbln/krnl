// Host test: vrtl's JIT against its interpreter, on random programs of 16 and 32 bits
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// jit_test [programs [seed]]: both have to end each program with the same registers and memory.

#include "abi/endian.h"
#include "host_vm.h"
#include "hw/x86_regs.h"
#include "vrtl/linux_abi.h"
#include "vrtl/x86/dos.h"
#include "vrtl/x86/fw_cfg.h"
#include "vrtl/x86/gus.h"
#include "vrtl/x86/ide.h"
#include "vrtl/x86/midi.h"
#include "vrtl/x86/mouse.h"
#include "vrtl/x86/pflash.h"
#include "vrtl/x86/pit.h"
#include "vrtl/x86/rtc.h"
#include "vrtl/x86/snapshot.h"
#include "vrtl/x86/xms.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <random>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/stat.h>
#include <type_traits>
#include <unistd.h>
#include <vector>

using namespace vrtl;

namespace {

constexpr uint32_t kRam = 0x100000, kCode = 0x1000, kPml4 = 0x20000, kData = 0x40000, kStack = 0x90000;
constexpr uint32_t kRealSeg = 0x1000; // of data and stack in real mode
constexpr uint64_t kHighBase = 0xFFFFFFFF80000000ull;

// Numbers, or arrays of them, in the guest's memory, which is little-endian
template <class T> void guest_order(uint8_t* to, const uint8_t* from) {
    constexpr size_t kBytes = sizeof(std::remove_all_extents_t<T>);
    for (size_t i = 0; i < sizeof(T); ++i) to[i] = from[abi::is_big_endian() ? i ^ (kBytes - 1u) : i];
}
template <class T> void to_guest(uint8_t* to, const T& v) { guest_order<T>(to, reinterpret_cast<const uint8_t*>(&v)); }
template <class T> void from_guest(T& v, const uint8_t* from) { guest_order<T>(reinterpret_cast<uint8_t*>(&v), from); }

struct Program {
    std::vector<uint8_t> code{};
    abi::x86::VmRegs regs{};
    std::vector<uint8_t> data{};
    bool paging64 = false;
};

static void setup_pml4(uint8_t* ram) {
    auto put64 = [&](uint32_t off, uint64_t v) { to_guest(ram + off, v); };
    // Map [0, 2 MiB) identity and [0xFFFFFFFF80000000, +2 MiB) -> [0, 2 MiB) with A/D pre-set
    put64(kPml4 + 0 * 8, (kPml4 + 0x1000u) | 0x63u);
    put64(kPml4 + 511 * 8, (kPml4 + 0x3000u) | 0x63u);
    put64(kPml4 + 0x1000u + 0 * 8, (kPml4 + 0x2000u) | 0x63u);
    put64(kPml4 + 0x2000u + 0 * 8, 0x00000000ull | 0xE3u);
    put64(kPml4 + 0x3000u + 510 * 8, (kPml4 + 0x4000u) | 0x63u);
    put64(kPml4 + 0x4000u + 0 * 8, 0x00000000ull | 0xE3u);
}

class Generator {
public:
    explicit Generator(uint32_t seed) : _random(seed) {}

    Program make(uint32_t kind) {
        _p = Program{};
        _wide = kind != 2;
        _long = kind >= 3;
        _high = kind == 4;
        set_registers(kind);
        const uint32_t loops = below(3) + 1u;
        for (uint32_t i = 0; i < loops; ++i) _long ? loop64() : loop();
        emit({0xF4}); // HLT is the CPU's
        _p.data.resize(kRam - kData);
        for (uint8_t& b : _p.data) b = static_cast<uint8_t>(_random());
        return _p;
    }

private:
    uint32_t below(uint32_t n) { return static_cast<uint32_t>(_random()) % n; }
    void emit(std::initializer_list<uint32_t> bytes) {
        for (const uint32_t b : bytes) _p.code.push_back(static_cast<uint8_t>(b));
    }
    void number(uint64_t v, uint32_t bytes) {
        for (uint32_t i = 0; i < bytes; ++i) emit({static_cast<uint32_t>(v >> i * 8u)});
    }
    uint32_t interesting() {
        constexpr uint32_t kValues[] = {0, 1, 2, 0x7F, 0x80, 0xFF, 0x7FFF, 0x8000, 0xFFFF, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFF};
        return below(2) ? kValues[below(12)] : static_cast<uint32_t>(_random());
    }
    uint64_t interesting64() {
        constexpr uint64_t kValues[] = {0, 1, 2, 0x7F, 0x80, 0xFF, 0x7FFF, 0x8000, 0xFFFF, 0x7FFFFFFFull, 0x80000000ull, 0xFFFFFFFFull,
                                        0x7FFFFFFFFFFFFFFFull, 0x8000000000000000ull, 0xFFFFFFFFFFFFFFFFull, 0x123456789ABCDEF0ull};
        if (below(2)) return kValues[below(16)];
        return (uint64_t{_random()} << 32) | _random();
    }

    void set_registers(uint32_t kind) {
        abi::x86::VmRegs& g = _p.regs;
        if (_long) {
            uint64_t* const r[] = {&g.rax, &g.rbx, &g.rdx, &g.rsi, &g.rdi, &g.rbp, &g.r8, &g.r9, &g.r10, &g.r11, &g.r12, &g.r13, &g.r14, &g.r15};
            for (uint64_t* v : r) *v = interesting64();
            g.rflags = 0x202;
            const uint64_t base = _high ? kHighBase : 0ull;
            const abi::x86::VmSeg data{0x10, 0x93, 0xFFFFFFFFu, 0};
            g.ds = g.es = g.ss = g.fs = g.gs = data;
            g.fs.base = base + kData + 0x1000u;
            g.gs.base = base + kData + 0x2000u;
            g.cs = {0x08, static_cast<uint16_t>(0x9Bu | hw::kSegLong), 0xFFFFFFFFu, 0};
            g.cr0 = hw::kCr0Pe | hw::kCr0Et | (_high ? hw::kCr0Pg : 0u);
            g.cr3 = _high ? kPml4 : 0;
            g.cr4 = _high ? hw::kCr4Pae : 0;
            g.efer = hw::kEferLme | hw::kEferLma;
            g.rip = base + kCode;
            g.rsp = base + kStack;
            _p.paging64 = _high;
            return;
        }
        uint64_t* const r[] = {&g.rax, &g.rbx, &g.rdx, &g.rsi, &g.rdi, &g.rbp};
        for (uint64_t* v : r) *v = interesting();
        g.rflags = 0x202;
        const uint32_t limit = kind == 0 ? 0xFFFFFFFFu : kind == 1 ? kRam - kData - 1u : 0xFFFFu;
        const uint32_t base = kind == 0 ? 0 : kind == 1 ? kData : kRealSeg * 16u;
        const uint16_t big = _wide ? hw::kSegDefault32 : 0;
        const abi::x86::VmSeg data{static_cast<uint16_t>(kRealSeg), static_cast<uint16_t>(0x93u | big), limit, base};
        g.ds = g.es = g.ss = g.fs = g.gs = data;
        g.cs = {0, static_cast<uint16_t>(0x9Bu | big), _wide ? 0xFFFFFFFFu : 0xFFFFu, 0};
        if (kind == 1) g.gs.attrib = static_cast<uint16_t>(0x91u | big); // read only
        g.cr0 = _wide ? 0x11 : 0x10;
        g.rip = kCode;
        g.rsp = kind == 0 ? kStack : 0x8000;
    }

    bool counter(uint32_t reg, bool byte) const { return (reg & (byte ? 3u : 7u)) == 1; }

    // ModRM with its displacement; registers that the loops need are not written.
    void modrm(uint32_t reg, bool byte) {
        const uint32_t mode = below(3) ? 3 : below(3);
        uint32_t rm = below(8);
        if (mode == 3) {
            while (counter(rm, byte) || (!byte && rm == 4)) rm = below(8);
            return emit({0xC0u | reg << 3 | rm});
        }
        emit({mode << 6 | reg << 3 | rm});
        if (_wide) {
            uint32_t base = rm;
            if (rm == 4) base = below(8), emit({below(4) << 6 | below(8) << 3 | base});
            if (mode == 0 && base == 5) number(_p.regs.ds.base ? below(0x8000) : kData + below(0x8000), 4);
        } else if (mode == 0 && rm == 6) {
            number(static_cast<uint32_t>(_random()), 2);
        }
        if (mode == 1) emit({static_cast<uint32_t>(_random())});
        if (mode == 2) number(below(4) ? below(0x1000) : static_cast<uint32_t>(_random()), _wide ? 4 : 2);
    }

    // Makes an address of a register that points to data
    void point() {
        constexpr uint32_t kPointers[] = {3, 5, 6, 7};
        const uint32_t r = kPointers[below(4)];
        emit({0x81, 0xE0u | r});
        number(0x3FFF, _wide ? 4 : 2);
        if (!_wide || _p.regs.ds.base) return;
        emit({0x81, 0xC8u | r});
        number(kData, 4);
    }

    void instruction() {
        uint32_t reg = below(8);
        const bool byte = below(3) == 0;
        const bool narrow = !byte && below(4) == 0;
        const uint32_t w = byte ? 0 : 1, size = byte ? 1 : _wide != narrow ? 4 : 2;
        while (counter(reg, byte) || (!byte && reg == 4)) reg = below(8);
        const uint32_t kind = below(26);
        if (kind == 0 || kind == 1) return point();
        if (narrow) emit({0x66});
        if (below(16) == 0) emit({below(2) ? 0x26u : 0x65u});
        switch (kind) {
        case 2: case 3: case 4: case 5: emit({below(8) << 3 | below(2) << 1 | w}), modrm(reg, byte); break;
        case 6: emit({below(8) << 3 | 4u | w}), number(interesting(), size); break;
        case 7: case 8: emit({0x80u | w}), modrm(below(8), byte), number(interesting(), size); break;
        case 9: emit({0x83}), modrm(below(8), false), emit({interesting()}); break;
        case 10: case 11: emit({0x88u | below(2) << 1 | w}), modrm(reg, byte); break;
        case 12: emit({0xC0u | w}), modrm(below(8), byte), emit({below(33)}); break;
        case 13: emit({0xD0u | w | below(2) << 1}), modrm(below(8), byte); break;
        case 14: emit({(below(2) ? 0x40u : 0x48u) | (reg == 1 || reg == 4 ? 0 : reg)}); break;
        case 15: emit({0xF6u | w}); {
            const uint32_t which = below(8);
            modrm(which, byte);
            if (which < 2) number(interesting(), size);
            break;
        }
        case 16: emit({0x0F, (below(2) ? 0xB6u : 0xBEu) | below(2)}), modrm(byte && (reg == 1 || reg == 4) ? 0 : reg, true); break;
        case 17: emit({0x0F, 0x90u | below(16)}), modrm(0, true); break;
        case 18: emit({0x0F, 0x40u | below(16)}), modrm(byte && (reg == 1 || reg == 4) ? 2 : reg, false); break;
        case 19: emit({0x0F, 0xAF}), modrm(byte && (reg == 1 || reg == 4) ? 2 : reg, false); break;
        case 20: emit({below(2) ? 0x69u : 0x6Bu}); {
            const uint32_t op = _p.code.back();
            modrm(byte && (reg == 1 || reg == 4) ? 2 : reg, false);
            number(interesting(), op == 0x6B ? 1 : byte ? (_wide ? 4 : 2) : size);
            break;
        }
        case 21: emit({0x0F, below(2) ? 0xA4u : 0xACu}), modrm(byte && (reg == 1 || reg == 4) ? 2 : reg, false), emit({below(17)}); break;
        case 22: emit({0x8D, 0x40u | (byte && (reg == 1 || reg == 4) ? 0 : reg) << 3 | (reg == 4 ? 0 : reg), interesting()}); break;
        case 23: emit({0x98u | below(2)}); break;
        case 24: emit({0x50u | (reg == 4 && byte ? 0 : reg)}), emit({0x58u | (byte && (reg == 1 || reg == 4) ? 0 : reg)}); break;
        default: emit({byte ? 0xA8u : 0xA9u}), number(interesting(), size); break;
        }
    }

    void loop() {
        emit({0xB9u}); // CX
        number(below(30) + 10u, _wide ? 4 : 2);
        const size_t start = _p.code.size();
        const uint32_t n = below(12) + 1u;
        for (uint32_t i = 0; i < n; ++i) {
            if (below(5)) {
                instruction();
                continue;
            }
            emit({0x70u | below(16), 0});
            const size_t from = _p.code.size();
            for (uint32_t k = below(3) + 1u; k; --k) instruction();
            _p.code[from - 1u] = static_cast<uint8_t>(_p.code.size() - from);
        }
        const size_t back = _p.code.size() - start;
        if (back < 100 && below(3) == 0) return emit({0xE2u, 0u - static_cast<uint32_t>(back) - 2u});
        emit({0x49, 0x0F, 0x85});
        number(0u - static_cast<uint32_t>(back) - (_wide ? 7u : 5u), _wide ? 4 : 2);
    }

    uint32_t pick_reg64(bool allow_sp = false, bool byte_norex = false) {
        for (;;) {
            const uint32_t r = byte_norex ? below(8) : below(16);
            if (r == 1) continue; // RCX is loop counter
            if (byte_norex && r == 5) continue; // CH aliases RCX
            if (!allow_sp && r == 4 && !byte_norex) continue; // RSP
            return r;
        }
    }

    // Points a register into the data region [base + kData, base + kData + 0x3FFF]
    void point64() {
        constexpr uint32_t kPtrs[] = {3, 5, 6, 7, 8, 9, 12, 13};
        const uint32_t r = kPtrs[below(8)];
        const uint64_t target = (_high ? kHighBase : 0ull) + kData + (below(0x400) << 3);
        emit({0x48u | (r >> 3), 0xB8u | (r & 7u)});
        number(target, 8);
    }

    // ModRM for 64-bit mode with REX already emitted for (reg, rm, idx).
    // Uses reg/reg, [base+disp], or [RIP+disp32] pointing into data.
    void emit_modrm64(uint32_t reg, uint32_t rm, uint32_t mem_kind, bool fsgs) {
        if (mem_kind == 0) {
            emit({0xC0u | (reg & 7u) << 3 | (rm & 7u)});
            return;
        }
        if (mem_kind == 1 && !fsgs) {
            // RIP-relative into kData + small offset (RIP is base + kCode + current_pos + 5)
            emit({(reg & 7u) << 3 | 5u});
            const int64_t next_rip = static_cast<int64_t>(kCode + _p.code.size() + 4u);
            const int64_t target = static_cast<int64_t>(kData + (below(0x200) << 3));
            number(static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int32_t>(target - next_rip))), 4);
            return;
        }
        if (fsgs) {
            // [FS/GS + disp32] via SIB disp32-only (mod=0, rm=4, sib=0x25)
            emit({(reg & 7u) << 3 | 4u, 0x25u});
            number(below(0x200) << 3, 4);
            return;
        }
        // [base + disp8] where base is rm (never 4 or 12 without SIB)
        const uint32_t lo = rm & 7u;
        emit({0x40u | (reg & 7u) << 3 | lo});
        if (lo == 4) emit({0x24u});
        emit({below(64) & 0xF8u});
    }

    void instruction64() {
        const uint32_t kind = below(27);
        if (kind == 0 || kind == 1) return point64();
        const uint32_t sz_pick = below(4); // 0=byte, 1=16, 2=32, 3=64
        const bool byte = sz_pick == 0;
        const bool is16 = sz_pick == 1;
        const bool is64 = sz_pick == 3;
        const bool norex_byte = byte && below(3) == 0;
        const uint32_t w = byte ? 0 : 1, size = byte ? 1 : is16 ? 2 : is64 ? 8 : 4;
        const uint32_t imm_size = size == 8 ? 4 : size;
        const uint32_t reg = pick_reg64(false, norex_byte);
        const bool want_mem = !norex_byte && below(4) == 0;
        const bool fsgs = want_mem && below(4) == 0;
        const uint32_t mem_kind = !want_mem ? 0 : (below(2) ? 1 : 2);
        const uint32_t rm = mem_kind == 2 ? (uint32_t[]){3, 5, 6, 7, 8, 9, 12, 13}[below(8)] : pick_reg64(false, norex_byte);

        auto prefix = [&](uint32_t r_field, uint32_t b_field, bool force_w, bool allow_66 = true, bool allow_fsgs = true) {
            if (allow_fsgs && fsgs) emit({below(2) ? 0x64u : 0x65u});
            if (allow_66 && is16) emit({0x66});
            const uint32_t rex = (force_w ? 8u : 0u) | ((r_field & 8u) >> 1) | ((b_field & 8u) >> 3);
            if (rex || (!norex_byte && byte && (r_field >= 4 || b_field >= 4))) emit({0x40u | rex});
        };

        switch (kind) {
        case 2: case 3: case 4: case 5: { // ALU r, r/m or r/m, r
            const uint32_t to_reg = below(2);
            prefix(reg, mem_kind == 1 ? 0 : rm, is64);
            emit({below(8) << 3 | to_reg << 1 | w});
            emit_modrm64(reg, rm, mem_kind, fsgs);
            break;
        }
        case 6: // ALU al/ax/eax/rax, imm
            prefix(0, 0, is64, true, false);
            emit({below(8) << 3 | 4u | w});
            number(interesting(), imm_size);
            break;
        case 7: case 8: // 0x80/81 r/m, imm
            prefix(0, mem_kind == 1 ? 0 : rm, is64);
            emit({0x80u | w});
            emit_modrm64(below(8), rm, mem_kind, fsgs);
            number(interesting(), imm_size);
            break;
        case 9: // 0x83 r/m, imm8
            prefix(0, mem_kind == 1 ? 0 : rm, is64, !byte);
            emit({0x83});
            emit_modrm64(below(8), rm, mem_kind, fsgs);
            emit({interesting()});
            break;
        case 10: case 11: { // MOV r, r/m or r/m, r
            const uint32_t to_reg = below(2);
            prefix(reg, mem_kind == 1 ? 0 : rm, is64);
            emit({0x88u | to_reg << 1 | w});
            emit_modrm64(reg, rm, mem_kind, fsgs);
            break;
        }
        case 12: // SHL/SHR/SAR/ROL/ROR imm
            prefix(0, mem_kind == 1 ? 0 : rm, is64);
            emit({0xC0u | w});
            emit_modrm64(below(8), rm, mem_kind, fsgs);
            emit({below(is64 ? 65 : 33)});
            break;
        case 13: // SHL/SHR/SAR/ROL/ROR 1 or CL
            prefix(0, mem_kind == 1 ? 0 : rm, is64);
            emit({0xD0u | w | below(2) << 1});
            emit_modrm64(below(8), rm, mem_kind, fsgs);
            break;
        case 14: { // MOV r64, imm64 or MOV r32, imm32 or MOV r8, imm8
            const uint32_t dst = pick_reg64(false, norex_byte);
            prefix(0, dst, is64, true, false);
            emit({(byte ? 0xB0u : 0xB8u) | (dst & 7u)});
            number(is64 ? interesting64() : interesting(), size);
            break;
        }
        case 15: { // F6/F7: TEST/NOT/NEG/MUL/IMUL (skip DIV/IDIV random faults)
            const uint32_t which = below(6);
            prefix(0, mem_kind == 1 ? 0 : rm, is64);
            emit({0xF6u | w});
            emit_modrm64(which, rm, mem_kind, fsgs);
            if (which < 2) number(interesting(), imm_size);
            break;
        }
        case 16: // MOVZX / MOVSX
            prefix(reg, mem_kind == 1 ? 0 : rm, is64, !byte);
            emit({0x0F, (below(2) ? 0xB6u : 0xBEu) | below(2)});
            emit_modrm64(reg, rm, mem_kind, fsgs);
            break;
        case 17: // MOVSXD r64/r32, r/m32
            prefix(reg, mem_kind == 1 ? 0 : rm, below(2) != 0, false);
            emit({0x63});
            emit_modrm64(reg, rm, mem_kind, fsgs);
            break;
        case 18: // SETcc
            prefix(0, mem_kind == 1 ? 0 : rm, false, false);
            emit({0x0F, 0x90u | below(16)});
            emit_modrm64(0, rm, mem_kind, fsgs);
            break;
        case 19: // CMOVcc
            prefix(reg, mem_kind == 1 ? 0 : rm, is64, !byte);
            emit({0x0F, 0x40u | below(16)});
            emit_modrm64(reg, rm, mem_kind, fsgs);
            break;
        case 20: // IMUL r, r/m (0F AF) or IMUL r, r/m, imm (69/6B)
            prefix(reg, mem_kind == 1 ? 0 : rm, is64, !byte);
            if (below(2)) {
                emit({0x0F, 0xAF});
                emit_modrm64(reg, rm, mem_kind, fsgs);
            } else {
                const uint32_t op = below(2) ? 0x69u : 0x6Bu;
                emit({op});
                emit_modrm64(reg, rm, mem_kind, fsgs);
                number(interesting(), op == 0x6B ? 1 : (is16 ? 2 : 4));
            }
            break;
        case 21: // SHLD / SHRD imm or CL
            prefix(reg, mem_kind == 1 ? 0 : rm, is64, !byte);
            if (below(2)) {
                emit({0x0F, below(2) ? 0xA4u : 0xACu});
                emit_modrm64(reg, rm, mem_kind, fsgs);
                emit({below(is64 ? 64 : 32)});
            } else {
                emit({0x0F, below(2) ? 0xA5u : 0xADu});
                emit_modrm64(reg, rm, mem_kind, fsgs);
            }
            break;
        case 22: { // BSWAP r32 / r64
            const uint32_t dst = pick_reg64();
            prefix(0, dst, is64, false, false);
            emit({0x0F, 0xC8u | (dst & 7u)});
            break;
        }
        case 23: { // BT / BTS / BTR / BTC reg, reg or reg, imm8
            const uint32_t dst = pick_reg64(), src = pick_reg64();
            prefix(src, dst, is64, !byte, false);
            if (below(2)) {
                constexpr uint32_t kBt[] = {0xA3, 0xAB, 0xB3, 0xBB};
                emit({0x0F, kBt[below(4)], 0xC0u | (src & 7u) << 3 | (dst & 7u)});
            } else {
                emit({0x0F, 0xBA, 0xC0u | (4u + below(4)) << 3 | (dst & 7u), below(64)});
            }
            break;
        }
        case 24: { // BSF / BSR (32/64)
            const uint32_t dst = pick_reg64(), src = pick_reg64();
            prefix(dst, src, is64, false, false);
            emit({0x0F, below(2) ? 0xBCu : 0xBDu, 0xC0u | (dst & 7u) << 3 | (src & 7u)});
            break;
        }
        case 25: { // PUSH / POP r64 (including R8..R15 pairs for stack coalescing)
            const uint32_t r1 = pick_reg64(), r2 = pick_reg64();
            if (r1 >= 8) emit({0x41});
            emit({0x50u | (r1 & 7u)});
            if (r2 >= 8) emit({0x41});
            emit({0x50u | (r2 & 7u)});
            if (r2 >= 8) emit({0x41});
            emit({0x58u | (r2 & 7u)});
            if (r1 >= 8) emit({0x41});
            emit({0x58u | (r1 & 7u)});
            break;
        }
        default: { // LEA / CBW/CWDE/CDQE / CWD/CDQ/CQO / INC/DEC r/m
            const uint32_t sub = below(3);
            if (sub == 0) {
                prefix(reg, rm, is64, false, false);
                emit({0x8D});
                emit_modrm64(reg, rm, 2, false);
            } else if (sub == 1) {
                prefix(0, 0, is64, true, false);
                emit({0x98u | below(2)});
            } else {
                prefix(0, rm, is64, true, false);
                emit({0xFEu | w, 0xC0u | below(2) << 3 | (rm & 7u)});
            }
            break;
        }
        }
    }

    void loop64() {
        // Point base regs into data before loop so memory operands are always valid
        point64();
        point64();
        emit({0xB9u}); // mov ecx, count (zero-extends to rcx)
        number(below(25) + 10u, 4);
        const size_t start = _p.code.size();
        const uint32_t n = below(12) + 1u;
        for (uint32_t i = 0; i < n; ++i) {
            if (below(5)) {
                instruction64();
                continue;
            }
            emit({0x70u | below(16), 0});
            const size_t from = _p.code.size();
            for (uint32_t k = below(3) + 1u; k; --k) instruction64();
            _p.code[from - 1u] = static_cast<uint8_t>(_p.code.size() - from);
        }
        const size_t back = _p.code.size() - start;
        if (back < 100 && below(3) == 0) return emit({0xE2u, 0u - static_cast<uint32_t>(back) - 2u});
        emit({0x48, 0xFF, 0xC9, 0x0F, 0x85}); // dec rcx; jnz start
        number(0u - static_cast<uint32_t>(back) - 9u, 4);
    }

    std::mt19937 _random;
    Program _p{};
    bool _wide = true, _long = false, _high = false;
};

struct Result {
    abi::x86::VmRegs regs{};
    std::vector<uint8_t> ram{};
    bool ended = false;
    Jit::Counts jit{};
};

struct Bench {
    Vm vm{};
    Console console{};
    PciBus pci{};
    Machine machine{vm, console, pci};
    Bench() { vm.create(kRam); }

    Result run(const Program& p, uint32_t hot) {
        uint8_t* const ram = vm.at(0, kRam);
        memset(ram, 0, kRam);
        if (p.paging64) setup_pml4(ram);
        memcpy(ram + kCode, p.code.data(), p.code.size());
        memcpy(ram + kData, p.data.data(), p.data.size());
        machine.cpu(0).set_regs(p.regs);
        Interpreter interpreter(machine, machine.cpu(0), hot);
        Result r;
        constexpr uint32_t kRuns = 1024; // of some thousand instructions: the time is over at once
        for (uint32_t i = 0; i < kRuns && !r.ended; ++i) r.ended = !interpreter.run(0);
        machine.cpu(0).get_regs(r.regs);
        r.jit = interpreter.jit().counts();
        r.ram.assign(ram, ram + kRam);
        return r;
    }
};

struct SoftBench {
    Vm vm{};
    Console console{};
    PciBus pci{};
    Machine machine{vm, console, pci};
    SoftBench() { vm.create_software(kRam); }

    Result run(const Program& p, uint32_t hot) {
        uint8_t* const ram = vm.at(0, kRam);
        memset(ram, 0, kRam);
        if (p.paging64) setup_pml4(ram);
        memcpy(ram + kCode, p.code.data(), p.code.size());
        memcpy(ram + kData, p.data.data(), p.data.size());
        vm.set_regs(p.regs);
        Interpreter interpreter(machine, machine.cpu(0), hot);
        Result r;
        constexpr uint32_t kRuns = 1024;
        for (uint32_t i = 0; i < kRuns && !r.ended; ++i) r.ended = !interpreter.run(0);
        machine.cpu(0).get_regs(r.regs);
        r.jit = interpreter.jit().counts();
        r.ram.assign(ram, ram + kRam);
        return r;
    }
};

bool same(const Program& p, const Result& a, const Result& b) {
    if (!memcmp(&a.regs, &b.regs, sizeof(a.regs)) && a.ram == b.ram) return true;
    const uint64_t *const x = &a.regs.rax, *const y = &b.regs.rax;
    constexpr const char* kNames[] = {"ax", "bx", "cx", "dx", "si", "di", "bp", "sp", "r8", "r9", "r10", "r11", "r12", "r13", "r14", "r15", "ip", "flags"};
    for (uint32_t i = 0; i < sizeof(kNames) / sizeof(kNames[0]); ++i)
        if (x[i] != y[i]) printf("  %s: interpreter %llx, JIT %llx\n", kNames[i], static_cast<unsigned long long>(x[i]), static_cast<unsigned long long>(y[i]));
    for (uint32_t i = 0, shown = 0; i < kRam && shown < 4; ++i)
        if (a.ram[i] != b.ram[i]) printf("  [%x]: interpreter %02x, JIT %02x\n", i, a.ram[i], b.ram[i]), ++shown;
    printf("  code:");
    for (const uint8_t c : p.code) printf(" %02x", c);
    printf("\n");
    return false;
}

// Code that changes the immediate and the displacement of a loop before each use, as games do
Program patching() {
    Program p = Generator(1).make(0);
    p.code = {0xBE, 200, 0, 0, 0,                         // mov esi, 200
              0x89, 0x35, 0x1D, 0x10, 0, 0,               // outer: mov [imm], esi
              0x81, 0x05, 0x23, 0x10, 0, 0, 4, 0, 0, 0,   // add dword [disp], 4
              0xB9, 60, 0, 0, 0,                          // mov ecx, 60
              0x90,                                       // nop
              0x81, 0xC3, 0, 0, 0, 0,                     // inner: add ebx, imm
              0x01, 0x1D, 0, 0, 5, 0,                     // add [disp], ebx
              0x49, 0x75, 0xF1,                           // dec ecx; jnz inner
              0x4E, 0x75, 0xD8,                           // dec esi; jnz outer
              0xF4};
    return p;
}

// Directed 64-bit long-mode test at high canonical addresses (0xFFFFFFFF80001000) via 4-level PML4 paging:
// exercises R8..R15, REX.W/R/B, SPL/DIL vs AH/BH, 32-bit zero-ext, MOV imm64, MOVSXD, CQO, BSWAP64,
// MUL/IMUL/DIV/IDIV 64, shifts >31, SHLD/SHRD 64, BT*/BSF/BSR 64, RIP-relative, FS/GS bases,
// 64-bit CALL/RET + coalesced PUSH/POP, and REP STOSQ/MOVSQ.
Program long_mode_directed() {
    Program p = Generator(42).make(4);
    p.code.clear();
    auto emit = [&](std::initializer_list<uint32_t> bs) {
        for (const uint32_t b : bs) p.code.push_back(static_cast<uint8_t>(b));
    };
    auto imm32 = [&](uint32_t v) {
        for (uint32_t i = 0; i < 4; ++i) p.code.push_back(static_cast<uint8_t>(v >> i * 8u));
    };
    auto imm64 = [&](uint64_t v) {
        for (uint32_t i = 0; i < 8; ++i) p.code.push_back(static_cast<uint8_t>(v >> i * 8u));
    };

    // mov ecx, 32 (loop count so JIT compiles and executes the loop)
    emit({0xB9}); imm32(32);
    const size_t loop_start = p.code.size();

    // mov r8, 0x1122334455667788; mov r9, 0xFEDCBA9876543210
    emit({0x49, 0xB8}); imm64(0x1122334455667788ull);
    emit({0x49, 0xB9}); imm64(0xFEDCBA9876543210ull);
    // 32-bit write zero-extends: mov r8d, r9d (r8 upper 32 bits must become 0)
    emit({0x45, 0x89, 0xC8});
    // movsxd r10, r8d (sign-extends 0x76543210 positive -> +); neg r8d; movsxd r11, r8d (negative -> 0xFFFFFFFF...)
    emit({0x4D, 0x63, 0xD0});
    emit({0x41, 0xF7, 0xD8});
    emit({0x4D, 0x63, 0xD8});
    // REX byte regs: mov dil, 0x5A (40 B7 5A) vs mov bh, 0xA5 (B7 A5)
    emit({0x40, 0xB7, 0x5A, 0xB7, 0xA5});
    // 64-bit BSWAP r9 (49 0F C9)
    emit({0x49, 0x0F, 0xC9});
    // 64-bit shift > 31: shl r10, 37; sar r11, 40; shld r10, r9, 41
    emit({0x49, 0xC1, 0xE2, 37});
    emit({0x49, 0xC1, 0xFB, 40});
    emit({0x4D, 0x0F, 0xA4, 0xCA, 41});
    // 64-bit BT/BTS/BTR/BTC at bit 55: bts r10, 55; btc r10, 55; setc al
    emit({0x49, 0x0F, 0xBA, 0xEA, 55});
    emit({0x49, 0x0F, 0xBA, 0xFA, 55});
    emit({0x0F, 0x92, 0xC0});
    // 64-bit BSF / BSR: bsf r12, r9; bsr r13, r9
    emit({0x4D, 0x0F, 0xBC, 0xE1});
    emit({0x4D, 0x0F, 0xBD, 0xE9});
    // 64-bit IMUL (0F AF), IMUL imm (69), MUL (F7 /4), CQO (48 99), IDIV (F7 /7)
    emit({0x4D, 0x0F, 0xAF, 0xE2}); // imul r12, r10
    emit({0x49, 0x69, 0xE8}); imm32(0x12345679u); // imul r13, r8, imm32
    emit({0x48, 0x89, 0xD0}); // mov rax, rdx
    emit({0x49, 0xF7, 0xE1}); // mul r9 (rdx:rax = rax * r9)
    emit({0x48, 0x99});       // cqo
    emit({0x49, 0xC7, 0xC6}); imm32(137); // mov r14, 137
    emit({0x49, 0xF7, 0xFE}); // idiv r14
    // RIP-relative store & load into kData + 0x100
    {
        emit({0x4C, 0x89, 0x15}); // mov [rip+disp32], r10
        const int32_t d = static_cast<int32_t>((kData + 0x100u) - (kCode + p.code.size() + 4u));
        imm32(static_cast<uint32_t>(d));
        emit({0x4C, 0x03, 0x1D}); // add r11, [rip+disp32]
        const int32_t d2 = static_cast<int32_t>((kData + 0x100u) - (kCode + p.code.size() + 4u));
        imm32(static_cast<uint32_t>(d2));
    }
    // FS: and GS: 64-bit base access
    emit({0x64, 0x4C, 0x89, 0x1C, 0x25}); imm32(0x40); // mov [fs:0x40], r11
    emit({0x65, 0x4C, 0x03, 0x24, 0x25}); imm32(0x40); // add r12, [gs:0x40]
    // 64-bit coalesced PUSH/POP (R10, R11, R12)
    emit({0x41, 0x52, 0x41, 0x53, 0x41, 0x54});
    emit({0x41, 0x5C, 0x41, 0x5B, 0x41, 0x5A});
    // 64-bit CALL rel32 to leaf subroutine right after HLT
    emit({0xE8});
    const size_t call_disp_at = p.code.size();
    imm32(0);
    // 64-bit REP STOSQ + REP MOVSQ (4 qwords in kData + 0x400..0x440)
    emit({0x51}); // push rcx
    emit({0x48, 0xBF}); imm64(kHighBase + kData + 0x400u); // mov rdi, ...
    emit({0xB9}); imm32(4); // mov ecx, 4
    emit({0xF3, 0x48, 0xAB}); // rep stosq
    emit({0x48, 0xBE}); imm64(kHighBase + kData + 0x400u); // mov rsi, ...
    emit({0x48, 0xBF}); imm64(kHighBase + kData + 0x480u); // mov rdi, ...
    emit({0xB9}); imm32(4); // mov ecx, 4
    emit({0xF3, 0x48, 0xA5}); // rep movsq
    emit({0x59}); // pop rcx
    // dec rcx; jnz loop_start
    emit({0x48, 0xFF, 0xC9, 0x0F, 0x85});
    imm32(0u - static_cast<uint32_t>(p.code.size() + 4u - loop_start));
    emit({0xF4}); // hlt

    // Leaf subroutine: add rax, r11; xor rax, r12; ret
    const size_t sub_at = p.code.size();
    const uint32_t call_rel = static_cast<uint32_t>(sub_at - (call_disp_at + 4u));
    to_guest(&p.code[call_disp_at], call_rel);
    emit({0x4C, 0x01, 0xD8, 0x4C, 0x31, 0xE0, 0xC3});
    return p;
}

// Directed 64-bit SSE2 test exercising all JITted packed/scalar ops and corner cases
// (SWAR PCMPEQB/W/D, PMOVMSKB, PSHUFD, PADD/PSUB B/W/D/Q, PMINUB/PMAXUB,
// AND/ANDN/OR/XOR PS/PD, MOVQ F3 7E / 66 D6, MIN/MAX SD/SS, CVTTSD2SI/CVTTSS2SI,
// and a glibc-style strlen loop), storing all results to RAM for bit-exact checking.
Program sse2_directed() {
    Program p = Generator(77).make(4);
    p.code.clear();
    auto put64 = [&](size_t off, uint64_t v) { to_guest(p.data.data() + off, v); };
    auto put32 = [&](size_t off, uint32_t v) { to_guest(p.data.data() + off, v); };
    // Input vectors at kData + 0x00..0x9F (all corner byte/word/dword/qword patterns)
    // v0 @ 0x00: 00 01 7F 80 FF 00 7F 80 | 00 01 7F 80 FF 55 AA FE
    put64(0x00, 0x807F00FF807F0100ull);
    put64(0x08, 0xFEAA55FF807F0100ull);
    // v1 @ 0x10: 00 00 80 7F FF 01 80 7F | 01 00 7F 80 00 55 AA FF
    put64(0x10, 0x7F8001FF7F800000ull);
    put64(0x18, 0xFFAA5500807F0001ull);
    // v2 @ 0x20: word/dword boundary cases
    put64(0x20, 0xFFFF80007FFF0000ull);
    put64(0x28, 0x800000007FFFFFFFull);
    // v3 @ 0x30: partner for v2
    put64(0x30, 0x000180000001FFFFull);
    put64(0x38, 0x8000000000000001ull);
    // Scalar doubles @ 0x40..0x7F: -42.75, 137.9, -0.0, +0.0, NaN, +2^31, -2^31, +2^63
    put64(0x40, 0xC045600000000000ull); // -42.75
    put64(0x48, 0x40613CCCCCCCCCCDull); // 137.9
    put64(0x50, 0x8000000000000000ull); // -0.0
    put64(0x58, 0x0000000000000000ull); // +0.0
    put64(0x60, 0x7FF8000000000000ull); // qNaN
    put64(0x68, 0x41E0000000000000ull); // +2^31 (overflow for i32, valid for i64)
    put64(0x70, 0xC1E0000000000000ull); // -2^31 (exact INT32_MIN)
    put64(0x78, 0x43E0000000000000ull); // +2^63 (overflow for i64)
    // Scalar floats @ 0x80..0x97: -19.75f, 250.25f, qNaNf, +2^31f, -2^31f, -Inf
    put32(0x80, 0xC19E0000u); // -19.75f
    put32(0x84, 0x437A4000u); // 250.25f
    put32(0x88, 0x7FC00000u); // qNaNf
    put32(0x8C, 0x4F000000u); // +2^31f
    put32(0x90, 0xCF000000u); // -2^31f
    put32(0x94, 0xFF800000u); // -Inf
    // Null-terminated 37-byte string at kData + 0xA0 for glibc-style strlen
    for (uint32_t i = 0; i < 37; ++i) p.data[0xA0 + i] = static_cast<uint8_t>('A' + (i % 26));
    p.data[0xA0 + 37] = 0;

    auto emit = [&](std::initializer_list<uint32_t> bs) {
        for (const uint32_t b : bs) p.code.push_back(static_cast<uint8_t>(b));
    };
    auto imm32 = [&](uint32_t v) {
        for (uint32_t i = 0; i < 4; ++i) p.code.push_back(static_cast<uint8_t>(v >> i * 8u));
    };
    auto imm64 = [&](uint64_t v) {
        for (uint32_t i = 0; i < 8; ++i) p.code.push_back(static_cast<uint8_t>(v >> i * 8u));
    };
    // Helper: movdqu [rdi + disp], xmm0 (F3 0F 7F 87 disp32)
    uint32_t out_off = 0x200;
    auto save_xmm0 = [&] {
        emit({0xF3, 0x0F, 0x7F, 0x87}); imm32(out_off);
        out_off += 16;
    };
    auto save_rax = [&] {
        emit({0x48, 0x89, 0x87}); imm32(out_off);
        out_off += 8;
    };

    // rdi = high canonical kData, ecx = 16 loop iterations so JIT runs in Tier 2
    emit({0x48, 0xBF}); imm64(kHighBase + kData);
    emit({0xB9}); imm32(16);
    const size_t loop_start = p.code.size();

    // Load xmm1=[rdi+0x00], xmm2=[rdi+0x10], xmm3=[rdi+0x20], xmm4=[rdi+0x30]
    emit({0xF3, 0x0F, 0x6F, 0x0F});             // movdqu xmm1, [rdi]
    emit({0xF3, 0x0F, 0x6F, 0x57, 0x10});       // movdqu xmm2, [rdi+0x10]
    emit({0xF3, 0x0F, 0x6F, 0x5F, 0x20});       // movdqu xmm3, [rdi+0x20]
    emit({0xF3, 0x0F, 0x6F, 0x67, 0x30});       // movdqu xmm4, [rdi+0x30]

    // PCMPEQB/W/D (general + self)
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x66, 0x0F, 0x74, 0xC2}); save_xmm0(); // pcmpeqb xmm0, xmm2
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0x75, 0xC4}); save_xmm0(); // pcmpeqw xmm0, xmm4
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0x76, 0xC4}); save_xmm0(); // pcmpeqd xmm0, xmm4
    emit({0x66, 0x0F, 0x74, 0xC0}); save_xmm0();                         // pcmpeqb xmm0, xmm0

    // PMOVMSKB into eax and r11d
    emit({0x66, 0x0F, 0xD7, 0xC1}); save_rax();             // pmovmskb eax, xmm1
    emit({0x66, 0x44, 0x0F, 0xD7, 0xDA});                   // pmovmskb r11d, xmm2
    emit({0x4C, 0x89, 0x9F}); imm32(out_off); out_off += 8; // mov [rdi+out], r11

    // PSHUFD (reverse 0x1B, broadcast 0x55, in-place xmm0)
    emit({0x66, 0x0F, 0x70, 0xC1, 0x1B}); save_xmm0();
    emit({0x66, 0x0F, 0x70, 0xC0, 0x55}); save_xmm0();

    // PADD/PSUB B/W/D/Q
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x66, 0x0F, 0xFC, 0xC2}); save_xmm0(); // paddb
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x66, 0x0F, 0xF8, 0xC2}); save_xmm0(); // psubb
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0xFD, 0xC4}); save_xmm0(); // paddw
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0xF9, 0xC4}); save_xmm0(); // psubw
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0xFE, 0xC4}); save_xmm0(); // paddd
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0xFA, 0xC4}); save_xmm0(); // psubd
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0xD4, 0xC4}); save_xmm0(); // paddq
    emit({0x66, 0x0F, 0x6F, 0xC3, 0x66, 0x0F, 0xFB, 0xC4}); save_xmm0(); // psubq

    // PMINUB / PMAXUB
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x66, 0x0F, 0xDA, 0xC2}); save_xmm0(); // pminub
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x66, 0x0F, 0xDE, 0xC2}); save_xmm0(); // pmaxub

    // ANDPS / ANDNPS / ORPS / XORPS / ANDPD / XORPD (general r != rm and mem)
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x0F, 0x54, 0xC2}); save_xmm0();       // andps xmm0, xmm2
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x0F, 0x55, 0xC2}); save_xmm0();       // andnps xmm0, xmm2
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x0F, 0x56, 0xC2}); save_xmm0();       // orps xmm0, xmm2
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x0F, 0x57, 0x47, 0x10}); save_xmm0(); // xorps xmm0, [rdi+0x10]
    emit({0x66, 0x0F, 0x6F, 0xC1, 0x66, 0x0F, 0x57, 0xC2}); save_xmm0(); // xorpd xmm0, xmm2

    // MOVQ F3 0F 7E (load reg & mem -> clears high 64) and 66 0F D6 (store reg & mem)
    emit({0x66, 0x0F, 0x76, 0xC0, 0xF3, 0x0F, 0x7E, 0xC1}); save_xmm0();       // movq xmm0, xmm1
    emit({0x66, 0x0F, 0x76, 0xC0, 0xF3, 0x0F, 0x7E, 0x47, 0x18}); save_xmm0(); // movq xmm0, [rdi+0x18]
    emit({0x66, 0x0F, 0x76, 0xC0, 0x66, 0x0F, 0xD6, 0xC8}); save_xmm0();       // movq xmm0, xmm1 (66 D6)
    emit({0x66, 0x0F, 0xD6, 0x8F}); imm32(out_off); out_off += 8;              // movq [rdi+out], xmm1

    // Scalar MINSD / MAXSD / MINSS / MAXSS (normal, -0/+0, NaN in arg1 & arg2)
    emit({0xF2, 0x0F, 0x10, 0x47, 0x40, 0xF2, 0x0F, 0x5D, 0x47, 0x48}); save_xmm0(); // minsd(-42.75, 137.9)
    emit({0xF2, 0x0F, 0x10, 0x47, 0x40, 0xF2, 0x0F, 0x5F, 0x47, 0x48}); save_xmm0(); // maxsd(-42.75, 137.9)
    emit({0xF2, 0x0F, 0x10, 0x47, 0x50, 0xF2, 0x0F, 0x5D, 0x47, 0x58}); save_xmm0(); // minsd(-0.0, +0.0)
    emit({0xF2, 0x0F, 0x10, 0x47, 0x60, 0xF2, 0x0F, 0x5D, 0x47, 0x48}); save_xmm0(); // minsd(NaN, 137.9)
    emit({0xF2, 0x0F, 0x10, 0x47, 0x48, 0xF2, 0x0F, 0x5F, 0x47, 0x60}); save_xmm0(); // maxsd(137.9, NaN)
    emit({0xF3, 0x0F, 0x10, 0x87}); imm32(0x80);
    emit({0xF3, 0x0F, 0x5D, 0x87}); imm32(0x84); save_xmm0(); // minss(-19.75f, 250.25f)
    emit({0xF3, 0x0F, 0x10, 0x87}); imm32(0x80);
    emit({0xF3, 0x0F, 0x5F, 0x87}); imm32(0x88); save_xmm0(); // maxss(-19.75f, NaNf)

    // CVTTSD2SI & CVTTSS2SI (32-bit & 64-bit, normal + boundary + NaN + overflow)
    emit({0xF2, 0x0F, 0x2C, 0x47, 0x40}); save_rax();             // cvttsd2si eax, -42.75
    emit({0xF2, 0x48, 0x0F, 0x2C, 0x47, 0x48}); save_rax();       // cvttsd2si rax, 137.9
    emit({0xF2, 0x0F, 0x2C, 0x47, 0x60}); save_rax();             // cvttsd2si eax, NaN -> 0x80000000
    emit({0xF2, 0x0F, 0x2C, 0x47, 0x68}); save_rax();             // cvttsd2si eax, +2^31 -> 0x80000000
    emit({0xF2, 0x48, 0x0F, 0x2C, 0x47, 0x68}); save_rax();       // cvttsd2si rax, +2^31 -> 0x80000000
    emit({0xF2, 0x0F, 0x2C, 0x47, 0x70}); save_rax();             // cvttsd2si eax, -2^31 -> 0x80000000
    emit({0xF2, 0x48, 0x0F, 0x2C, 0x47, 0x78}); save_rax();       // cvttsd2si rax, +2^63 -> INT64_MIN
    emit({0xF3, 0x0F, 0x2C, 0x87}); imm32(0x80); save_rax();      // cvttss2si eax, -19.75f
    emit({0xF3, 0x48, 0x0F, 0x2C, 0x87}); imm32(0x8C); save_rax();// cvttss2si rax, +2^31f
    emit({0xF3, 0x0F, 0x2C, 0x87}); imm32(0x94); save_rax();      // cvttss2si eax, -Inf

    // Mini glibc-style strlen on kData + 0xA0 -> result in r12
    emit({0x48, 0x8D, 0xB7}); imm32(0xA0);  // lea rsi, [rdi+0xA0]
    emit({0x4C, 0x8D, 0x66, 0x00});         // lea r12, [rsi] (base)
    emit({0x66, 0x0F, 0xEF, 0xED});         // pxor xmm5, xmm5
    const size_t sl_loop = p.code.size();
    emit({0xF3, 0x0F, 0x6F, 0x06});         // movdqu xmm0, [rsi]
    emit({0x66, 0x0F, 0x74, 0xC5});         // pcmpeqb xmm0, xmm5
    emit({0x66, 0x0F, 0xD7, 0xC0});         // pmovmskb eax, xmm0
    emit({0x85, 0xC0, 0x75, 0x06});         // test eax, eax; jnz +6
    emit({0x48, 0x83, 0xC6, 0x10});         // add rsi, 16
    emit({0xEB, static_cast<uint8_t>(sl_loop - (p.code.size() + 2u))}); // jmp sl_loop
    emit({0x0F, 0xBC, 0xC0});               // bsf eax, eax
    emit({0x48, 0x01, 0xC6});               // add rsi, rax
    emit({0x4C, 0x29, 0xE6});               // sub rsi, r12
    emit({0x48, 0x89, 0xB7}); imm32(out_off); out_off += 8; // mov [rdi+out], rsi

    // dec ecx; jnz loop_start; hlt
    emit({0xFF, 0xC9, 0x0F, 0x85});
    imm32(0u - static_cast<uint32_t>(p.code.size() + 4u - loop_start));
    emit({0xF4});
    return p;
}

// Each packed SSE operation in a loop of its own, on registers and on memory, in 32-bit (kind 0) or 64-bit code (kind 4)
Program packed_directed(uint32_t kind) {
    Program p = Generator(78).make(kind);
    p.code.clear();
    constexpr uint64_t kInputs[][2] = {
        {0x807F00FF807F0100ull, 0xFEAA55FF807F0100ull}, {0x7F8001FF7F800000ull, 0x010F8E0480830D02ull}, // bytes, the second one also selects them
        {0xFFFF80007FFF0000ull, 0x800000007FFFFFFFull}, {0x000180000001FFFFull, 0x8000000000000001ull}, // words
        {0x437A4000C19E0000ull, 0x3F800000BF400000ull}, {0xC0000000437A4000ull, 0x3E99999A7F000000ull}, // floats
        {0x4F0000007FC00001ull, 0xCF0000014B7FFFFFull}, {0x00000000FF800000ull, 0x8000000000000000ull}, // NaN, 2^31, -Inf, zeros
        {0xC045600000000000ull, 0x40613CCCCCCCCCCDull}, {0x7FF8000000000001ull, 0x3FB999999999999Aull}}; // doubles
    constexpr uint32_t kInputCount = sizeof(kInputs) / sizeof(kInputs[0]);
    for (uint32_t i = 0; i < kInputCount; ++i) to_guest(p.data.data() + i * 16u, kInputs[i]);
    auto emit = [&](std::initializer_list<uint32_t> bytes) {
        for (const uint32_t b : bytes) p.code.push_back(static_cast<uint8_t>(b));
    };
    auto imm32 = [&](uint32_t v) { emit({v & 0xFFu, v >> 8 & 0xFFu, v >> 16 & 0xFFu, v >> 24}); };
    auto at_edi = [&](std::initializer_list<uint32_t> bytes, uint32_t reg, uint32_t disp) { emit(bytes), emit({0x87u | reg << 3}), imm32(disp); };
    uint32_t out = 0x200;
    auto save = [&](bool xmm) { xmm ? at_edi({0xF3, 0x0F, 0x7F}, 0, out) : at_edi({0x89}, 0, out), out += 16; };
    emit({0xBF}), imm32(kData); // mov edi, kData
    // body() for pairs of the inputs in xmm0 and xmm2
    auto loops = [&](auto&& body) {
        for (uint32_t i = 0; i < kInputCount; ++i) {
            const uint32_t with = i ^ 1u;
            emit({0xB9}), imm32(16);
            const size_t start = p.code.size();
            at_edi({0x66, 0x0F, 0x6F}, 0, i * 16u), at_edi({0xF3, 0x0F, 0x6F}, 2, with * 16u);
            body(with * 16u);
            emit({0xFF, 0xC9, 0x0F, 0x85}), imm32(static_cast<uint32_t>(start - (p.code.size() + 4u))); // dec ecx; jnz
        }
    };
    struct Case {
        uint8_t prefix, op, imm, sse4;
    };
    std::vector<Case> cases;
    for (const uint32_t op : {0x51, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5C, 0x5D, 0x5E, 0x5F})
        for (const uint8_t prefix : {0x00, 0x66}) cases.push_back({prefix, static_cast<uint8_t>(op), 0, 0});
    for (const uint32_t op : {0x60, 0x61, 0x62, 0x64, 0x65, 0x66, 0x68, 0x69, 0x6A, 0x6C, 0x6D, 0x74, 0x75, 0x76, 0xD4, 0xD5, 0xDA, 0xDB, 0xDE, 0xDF, 0xEB, 0xEF, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE})
        cases.push_back({0x66, static_cast<uint8_t>(op), 0, 0});
    cases.insert(cases.end(), {{0, 0x5B, 0, 0}, {0xF3, 0x5B, 0, 0}, {0x66, 0x00, 0, 1}, {0x66, 0x40, 0, 1}});
    for (const uint8_t imm : {0x1B, 0x4E, 0x88, 0xDD, 0x44, 0xEE, 0xB1, 0x93, 0xFF}) cases.push_back({0x66, 0x70, imm, 0}), cases.push_back({0, 0xC6, imm, 0});
    for (const uint8_t imm : {0, 1, 2, 3}) cases.push_back({0x66, 0xC6, imm, 0});
    for (const Case& k : cases)
        loops([&](uint32_t with) {
            for (const bool mem : {false, true}) {
                if (k.prefix) emit({k.prefix});
                emit({0x0F});
                if (k.sse4) emit({0x38});
                mem ? at_edi({k.op}, 0, with) : emit({k.op, 0xC2});
                if (k.op == 0x70 || k.op == 0xC6) emit({k.imm});
                save(true);
            }
        });
    for (const uint32_t sub : {0xD0, 0xE0, 0xF0}) // psrld, psrad, pslld
        for (const uint32_t by : {0, 5, 31, 32}) loops([&](uint32_t) { emit({0x66, 0x0F, 0x72, sub, by}), save(true); });
    for (const uint32_t sub : {0xD8, 0xF8}) // psrldq, pslldq
        for (const uint32_t by : {0, 1, 8, 13, 16}) loops([&](uint32_t) { emit({0x66, 0x0F, 0x73, sub, by}), save(true); });
    loops([&](uint32_t with) {
        emit({0x0F, 0x50, 0xC0}), save(false);             // movmskps eax, xmm0
        emit({0x66, 0x0F, 0x50, 0xC2}), save(false);       // movmskpd eax, xmm2
        emit({0x66, 0x0F, 0xD7, 0xC0}), save(false);       // pmovmskb eax, xmm0
        emit({0x66, 0x0F, 0x38, 0x17, 0xC2, 0x0F, 0x94, 0xC0, 0x0F, 0x92, 0xC4}), save(false); // ptest xmm0, xmm2; sete al; setb ah
        emit({0x66, 0x0F, 0x38, 0x17, 0xC0, 0x0F, 0x94, 0xC0, 0x0F, 0x92, 0xC4}), save(false); // ptest xmm0, xmm0
        emit({0x66, 0x0F, 0x7E, 0xD0}), save(false);       // movd eax, xmm2
        emit({0x66, 0x0F, 0x6E, 0xC0}), save(true);        // movd xmm0, eax
        at_edi({0x66, 0x0F, 0x7E}, 2, out), out += 16;     // movd [edi+out], xmm2
        at_edi({0x0F, 0x16}, 0, with), save(true);         // movhps xmm0, [edi+with]
        at_edi({0x66, 0x0F, 0x12}, 0, with + 8u), save(true); // movlpd
        at_edi({0x0F, 0x13}, 2, out), out += 16;           // movlps [edi+out], xmm2
        at_edi({0x66, 0x0F, 0x17}, 0, out), out += 16;     // movhpd
        emit({0x0F, 0x12, 0xC2}), save(true);              // movhlps xmm0, xmm2
        emit({0x0F, 0x16, 0xC2}), save(true);              // movlhps xmm0, xmm2
        emit({0xF3, 0x0F, 0x7E, 0xC2}), save(true);        // movq xmm0, xmm2
        at_edi({0xF3, 0x0F, 0x7E}, 0, with), save(true);   // movq xmm0, [edi+with]
        emit({0x66, 0x0F, 0xD6, 0xC2}), save(true);        // movq xmm2, xmm0
        at_edi({0x66, 0x0F, 0xD6}, 2, out), out += 16;     // movq [edi+out], xmm2
        at_edi({0x0F, 0x28}, 0, with), emit({0x0F, 0x28, 0xC8, 0x0F, 0x58, 0xC9}); // movaps xmm0, [edi+with]; movaps xmm1, xmm0; addps xmm1, xmm1
        at_edi({0x66, 0x0F, 0x29}, 1, out), out += 16;     // movapd [edi+out], xmm1
    });
    emit({0xF4});
    return p;
}

// Directed regression test for SSA dominance across IN AL/AX, DX (preserving AH / upper EAX)
// and CMPXCHG [mem], r on mismatch (preserving r when first read inside the branch).
Program io_cmpxchg_directed() {
    Program p = Generator(7).make(2); // 16-bit real mode
    p.regs.rax = 0x12345678u;
    p.regs.rbx = 0;
    p.regs.rsi = 0xCAFEu;
    p.regs.rdi = 0x0100u;
    p.code = {
        0xBA, 0xC6, 0x03,       // mov dx, 0x3c6 (VGA DAC mask + 0x3c7: stateless deterministic readback)
        0xB0, 0x55,             // mov al, 0x55
        0xEE,                   // out dx, al
        0xB9, 0x20, 0x00,       // mov cx, 32
        // loop: (off 9)
        0xB8, 0x11, 0xA7,       // mov ax, 0xA711 (AH = 0xA7)
        0xEC,                   // in al, dx  -> AX must become 0xA755, upper EAX kept
        0x01, 0xC3,             // add bx, ax
        0x8A, 0xC4,             // mov al, ah -> AL = 0xA7 (X-Wing palette pattern)
        0x01, 0xC3,             // add bx, ax
        0xED,                   // in ax, dx  -> AX = 0x0055, preserves upper 16 bits of EAX
        0x01, 0xC3,             // add bx, ax
        0xE2, 0xF1,             // loop -15 (back to off 9)
        // Fresh join block for CMPXCHG mismatch where SI is not pre-loaded in this block:
        0xB9, 0x20, 0x00,       // mov cx, 32
        0xC7, 0x05, 0x99, 0x99, // mov word [di], 0x9999
        // loop2: (off 31)
        0xB8, 0x00, 0x00,       // mov ax, 0x0000 (!= [di])
        0x0F, 0xB1, 0x35,       // cmpxchg [di], si (mismatch: must not define SI only on match)
        0x01, 0xF3,             // add bx, si
        0xE2, 0xF6,             // loop -10 (back to off 31)
        0xF4                    // hlt
    };
    return p;
}

// Directed regression test for x87 FBLD / FBSTP packed BCD (Landmark 6.0).
bool test_x87_bcd() {
    Program p = Generator(9).make(2); // 16-bit real mode (DS base = kRealSeg * 16 = 0x10000)
    p.regs.rdi = 0x0000u;
    p.regs.ds.base = p.regs.es.base = kData;
    p.regs.ds.selector = p.regs.es.selector = static_cast<uint16_t>(kData >> 4);
    p.data.assign(kRam - kData, 0);
    // [0..9]: +123456789012 -> 12 90 78 56 34 12 00 00 00 00
    const uint8_t bcd_pos[10] = {0x12, 0x90, 0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x00, 0x00};
    // [20..29]: -9876543210 -> 10 32 54 76 98 00 00 00 00 80
    const uint8_t bcd_neg[10] = {0x10, 0x32, 0x54, 0x76, 0x98, 0x00, 0x00, 0x00, 0x00, 0x80};
    const double d_round = -42.4, d_ovf = 1e20;
    memcpy(&p.data[0], bcd_pos, 10);
    memcpy(&p.data[20], bcd_neg, 10);
    to_guest(&p.data[40], d_round);
    to_guest(&p.data[60], d_ovf);
    p.code = {
        0xDB, 0xE3,             // fninit
        0xDF, 0x25,             // fbld tbyte [di]        -> +123456789012
        0xDF, 0x75, 10,         // fbstp tbyte [di+10]
        0xDF, 0x65, 20,         // fbld tbyte [di+20]     -> -9876543210
        0xD9, 0xE0,             // fchs                   -> +9876543210
        0xDF, 0x75, 30,         // fbstp tbyte [di+30]
        0xDD, 0x45, 40,         // fld qword [di+40]      -> -42.4
        0xDF, 0x75, 50,         // fbstp tbyte [di+50]    -> -42
        0xDD, 0x45, 60,         // fld qword [di+60]      -> 1e20 (overflow)
        0xDF, 0x75, 70,         // fbstp tbyte [di+70]    -> BCD indefinite
        0xF4                    // hlt
    };
    const uint8_t exp_neg_flipped[10] = {0x10, 0x32, 0x54, 0x76, 0x98, 0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t exp_m42[10] = {0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80};
    const uint8_t exp_indef[10] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0xFF, 0xFF};
    SoftBench sw0, sw1;
    const Result a = sw0.run(p, 0), b = sw1.run(p, 4);
    if (!a.ended || !b.ended || !same(p, a, b)) return false;
    return !memcmp(&a.ram[kData + 10], bcd_pos, 10) &&
           !memcmp(&a.ram[kData + 30], exp_neg_flipped, 10) &&
           !memcmp(&a.ram[kData + 50], exp_m42, 10) &&
           !memcmp(&a.ram[kData + 70], exp_indef, 10);
}

// Stop at the first interruptible boundary with a device tick pending.
bool test_sti_shadow() {
    auto check = [](uint8_t next, uint32_t flags, uint32_t length, bool enabled, uint32_t hot) {
        SoftBench sw;
        const uint8_t code[] = {0xFB, next, 0x40, 0xF4}; // STI; next; INC AX; HLT
        to_guest(sw.vm.at(kCode, sizeof(code)), code);
        abi::x86::VmRegs g{};
        g.cs = {0, 0x9B, 0xFFFF, 0};
        g.ds = g.es = g.ss = {0, 0x93, 0xFFFF, 0};
        g.cr0 = 0x10;
        g.rip = kCode;
        g.rflags = flags;
        g.rsp = 0x7000;
        sw.vm.set_regs(g);
        sw.machine.request_tick();
        Interpreter interp(sw.machine, sw.machine.cpu(0), hot);
        if (!interp.run(0) || !sw.vm.get_regs(g)) return false;
        // PUSHF in the shadow must already see IF set.
        if (next == 0x9C && (g.rsp != 0x6FFE || !(sw.vm.get<uint16_t>(g.rsp) & 0x200u))) return false;
        return g.rip == kCode + length && ((g.rflags & 0x200u) != 0) == enabled;
    };
    for (uint32_t hot : {0u, 1u}) {
        if (!check(0x90, 2, 2, true, hot) || !check(0x9C, 2, 2, true, hot) ||
            !check(0xFB, 2, 2, true, hot) || !check(0xFA, 2, 3, false, hot) ||
            !check(0xF4, 2, 1, true, hot) || !check(0x90, 0x202, 1, true, hot)) return false;
    }
    return true;
}

// Directed regression test for SB16 DSP 0xE2 DMA ID, immediate 1-byte DMA probe, and port-out IRQ exit (X-Wing).
bool test_sb16_dma_id_and_probe() {
    auto run_once = [](bool use_jit) -> bool {
        Vm vm{};
        Console console{};
        PciBus pci{};
        if (!vm.create_software(kRam)) return false;
        Machine machine(vm, console, pci);
        machine.add_sound();
        machine.translate(use_jit);
        uint8_t* const ram = vm.at(0, kRam);
        memset(ram, 0, kRam);

        // IRQ 5 (INT 0x0D) handler at 0000:1200:
        //   inc word [0x2000]; mov dx, 0x22E; in al, dx; mov al, 0x20; out 0x20, al; iret
        static constexpr uint8_t kIrq5[] = {
            0x50, 0x52,                         // push ax; push dx
            0xFF, 0x06, 0x00, 0x20,             // inc word [0x2000]
            0xBA, 0x2E, 0x02, 0xEC,             // mov dx, 0x22E; in al, dx (DSP IRQ8 ack)
            0xB0, 0x20, 0xE6, 0x20,             // mov al, 0x20; out 0x20, al (PIC EOI)
            0x5A, 0x58, 0xCF                    // pop dx; pop ax; iret
        };
        to_guest(ram + 0x1200, kIrq5);
        const uint16_t ivt_irq5[2] = {0x1200u, 0x0000u};
        to_guest(ram + 0x0D * 4u, ivt_irq5);

        // Real-mode guest at 0000:1000:
        //  1. Unmask IRQ 5 on PIC1.
        //  2. Reset SB16 DSP (0x226) and verify 0xAA on 0x22A -> [0x2002].
        //  3. Program DMA ch 1 write to [0x2010] (2 bytes) and send DSP 0xE2 0x55 and 0xE2 0xAA.
        //  4. Program DMA ch 1 read from [0x2020] (1 byte), STI, send DSP 0x14 0x00 0x00, spin until IRQ 5 fires, CLI, HLT.
        static constexpr uint8_t kSbCode[] = {
            // Unmask IRQ 5 on PIC1 (vector base 0x08)
            0xB0, 0x11, 0xE6, 0x20,             // ICW1
            0xB0, 0x08, 0xE6, 0x21,             // ICW2 = 0x08
            0xB0, 0x04, 0xE6, 0x21,             // ICW3
            0xB0, 0x01, 0xE6, 0x21,             // ICW4
            0xB0, 0xDF, 0xE6, 0x21,             // OCW1 = unmask IRQ 5 only
            // DSP reset
            0xBA, 0x26, 0x02, 0xB0, 0x01, 0xEE, // out 0x226, 1
            0xB0, 0x00, 0xEE,                   // out 0x226, 0
            0xBA, 0x2A, 0x02, 0xEC,             // in al, 0x22A -> 0xAA
            0xA2, 0x02, 0x20,                   // mov [0x2002], al
            // DMA ch 1 write (mode 0x45: single, inc, write to mem, ch 1), addr 0x2010, count 1 (2 bytes)
            0xB0, 0x05, 0xE6, 0x0A,             // mask ch 1
            0xB0, 0x00, 0xE6, 0x0C,             // clear flip-flop
            0xB0, 0x45, 0xE6, 0x0B,             // mode 0x45
            0xB0, 0x10, 0xE6, 0x02,             // addr lo = 0x10
            0xB0, 0x20, 0xE6, 0x02,             // addr hi = 0x20
            0xB0, 0x00, 0xE6, 0x83,             // page = 0
            0xB0, 0x01, 0xE6, 0x03,             // count lo = 1 (2 bytes)
            0xB0, 0x00, 0xE6, 0x03,             // count hi = 0
            0xB0, 0x01, 0xE6, 0x0A,             // unmask ch 1
            // Two DSP 0xE2 DMA ID commands: 0x55 -> 0x6D, 0xAA -> 0x7C
            0xBA, 0x2C, 0x02,
            0xB0, 0xE2, 0xEE, 0xB0, 0x55, 0xEE,
            0xB0, 0xE2, 0xEE, 0xB0, 0xAA, 0xEE,
            // DMA ch 1 read (mode 0x49: single, inc, read from mem, ch 1), addr 0x2020, count 0 (1 byte)
            0xB0, 0x05, 0xE6, 0x0A,
            0xB0, 0x00, 0xE6, 0x0C,
            0xB0, 0x49, 0xE6, 0x0B,
            0xB0, 0x20, 0xE6, 0x02,
            0xB0, 0x20, 0xE6, 0x02,
            0xB0, 0x00, 0xE6, 0x83,
            0xB0, 0x00, 0xE6, 0x03,
            0xB0, 0x00, 0xE6, 0x03,
            0xB0, 0x01, 0xE6, 0x0A,
            // STI + 1-byte single-cycle DMA probe (0x14 0x00 0x00) -> immediate IRQ 5
            0xFB,                               // sti
            0xBA, 0x2C, 0x02,
            0xB0, 0x14, 0xEE,
            0xB0, 0x00, 0xEE,
            0xB0, 0x00, 0xEE,
            // Wait up to 256 iterations for [0x2000] != 0
            0xB9, 0x00, 0x01,                   // mov cx, 256
            0x83, 0x3E, 0x00, 0x20, 0x00,       // cmp word [0x2000], 0
            0x75, 0x02,                         // jnz +2
            0xE2, 0xF7,                         // loop -9
            0xFA, 0xF4                          // cli; hlt
        };
        to_guest(ram + kCode, kSbCode);

        abi::x86::VmRegs g{};
        g.cs = {0, 0x9B, 0xFFFF, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0, 0x93, 0xFFFF, 0};
        g.cr0 = 0x10;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = 0x2;
        vm.set_regs(g);

        const Machine::Stop stop = machine.run();
        uint16_t irq_cnt = 0;
        from_guest(irq_cnt, ram + 0x2000);
        const bool ok = stop == Machine::Stop::kHalted && ram[0x2002] == 0xAAu &&
                        ram[0x2010] == 0x6Du && ram[0x2011] == 0x7Cu && irq_cnt == 1u;
        if (!ok)
            printf("  sb16(jit=%d): stop=%d ready=0x%02x e2=%02x,%02x irq=%u\n",
                   use_jit ? 1 : 0, static_cast<int>(stop), ram[0x2002], ram[0x2010], ram[0x2011], irq_cnt);
        return ok;
    };
    return run_once(false) && run_once(true);
}

// Directed regression test for Unreal Mode (flat real mode: SPEEDSYS):
// enters PM, loads 4 GiB descriptors into DS/ES, returns to real mode, reloads DS/ES=0 (must keep 4 GiB limit),
// and accesses memory above 1 MiB via 32-bit SIB addressing (mov eax, [esi+ecx*8]) and REP MOVSD.
bool test_unreal_mode() {
    auto run_once = [](bool use_jit) -> bool {
        constexpr uint32_t kMem = 2u << 20; // 2 MiB
        Vm vm{};
        Console console{};
        PciBus pci{};
        if (!vm.create_software(kMem)) return false;
        Machine machine(vm, console, pci);
        machine.translate(use_jit);
        uint8_t* const ram = vm.at(0, kMem);
        memset(ram, 0, kMem);

        // GDT at 0x0500: entry 0 = null, entry 1 (sel 0x08) = flat 4 GiB data (base 0, limit 0xFFFFF, 4K, RW)
        const uint64_t gdt[2] = {0ull, 0x00CF92000000FFFFull};
        to_guest(ram + 0x0500, gdt);
        to_guest(ram + 0x0520, uint16_t{15});
        to_guest(ram + 0x0522, uint32_t{0x0500});

        // Seed 16 bytes at 0x110000 (above 1 MiB)
        const uint32_t src_words[4] = {0x11223344u, 0x55667788u, 0x99AABBCCu, 0xDDEEFF00u};
        to_guest(ram + 0x110000, src_words);

        // Real-mode code at 0000:1000:
        static constexpr uint8_t kUnrealCode[] = {
            0x0F, 0x01, 0x16, 0x20, 0x05,       // lgdt [0x0520]
            0x0F, 0x20, 0xC0,                   // mov eax, cr0
            0x0C, 0x01,                         // or al, 1
            0x0F, 0x22, 0xC0,                   // mov cr0, eax (PE=1)
            0xB9, 0x08, 0x00,                   // mov cx, 8
            0x8E, 0xD9,                         // mov ds, cx (4 GiB limit)
            0x8E, 0xC1,                         // mov es, cx (4 GiB limit)
            0x24, 0xFE,                         // and al, 0xFE
            0x0F, 0x22, 0xC0,                   // mov cr0, eax (PE=0 -> Unreal Mode)
            0x31, 0xC0,                         // xor ax, ax
            0x8E, 0xD8,                         // mov ds, ax (must preserve 4 GiB limit!)
            0x8E, 0xC0,                         // mov es, ax (must preserve 4 GiB limit!)
            // SIB read above 1 MiB: esi = 0x00310000, ecx = 0xFFFC0000 -> esi + ecx*8 = 0x00110000
            0x66, 0xBE, 0x00, 0x00, 0x31, 0x00, // mov esi, 0x00310000
            0x66, 0xB9, 0x00, 0x00, 0xFC, 0xFF, // mov ecx, 0xFFFC0000
            0x66, 0x67, 0x8B, 0x04, 0xCE,       // mov eax, [esi + ecx*8] -> 0x11223344
            0x66, 0xA3, 0x00, 0x20,             // mov [0x2000], eax
            // REP MOVSD 4 dwords from 0x110000 to 0x120000
            0xFC,                               // cld
            0x66, 0xBE, 0x00, 0x00, 0x11, 0x00, // mov esi, 0x00110000
            0x66, 0xBF, 0x00, 0x00, 0x12, 0x00, // mov edi, 0x00120000
            0x66, 0xB9, 0x04, 0x00, 0x00, 0x00, // mov ecx, 4
            0xF3, 0x66, 0x67, 0xA5,             // rep movsd
            0xFA, 0xF4                          // cli; hlt
        };
        to_guest(ram + kCode, kUnrealCode);

        abi::x86::VmRegs g{};
        g.cs = {0, 0x9B, 0xFFFF, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0, 0x93, 0xFFFF, 0};
        g.cr0 = 0x10;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = 0x2;
        vm.set_regs(g);

        const Machine::Stop stop = machine.run();
        uint32_t got = 0;
        from_guest(got, ram + 0x2000);
        return stop == Machine::Stop::kHalted && got == 0x11223344u && !memcmp(ram + 0x120000, ram + 0x110000, sizeof(src_words));
    };
    return run_once(false) && run_once(true);
}

static bool test_bios_banner_and_dos_hlt() {
    Vm vm{};
    Console console{};
    PciBus pci{};
    if (!vm.create_software(0x200000)) return false;
    Dos dos{vm, console};
    Machine machine(vm, console, pci, &dos);
    dos.install(machine);

    // Verify F000 ROM contains a classic "198x"/"199x" copyright banner followed by [, -] and A-Z
    // (SPEEDSYS scans F000:0000..FFFA for this pattern and leaks DS=F000 if absent).
    const uint8_t* rom = vm.at(0xF0000u, 0x10000u);
    bool found_banner = false;
    for (uint32_t i = 0; i + 6 < 0x10000u; ++i) {
        if (rom[i] == '1' && rom[i + 1] == '9' && (rom[i + 2] == '8' || rom[i + 2] == '9') &&
            (rom[i + 4] == ' ' || rom[i + 4] == ',' || rom[i + 4] == '-') &&
            rom[i + 5] >= 'A' && rom[i + 5] <= 'Z') {
            found_banner = true;
            break;
        }
    }
    if (!found_banner) return false;

    // Verify DOS guest executing CLI; HLT (SPEEDSYS DPMI/V86 yield) continues to next instruction instead of halting the VM.
    static constexpr uint8_t kCodeBytes[] = {
        0xFA,                               // cli
        0xF4,                               // hlt (must yield, not kill VM)
        0xC7, 0x06, 0x00, 0x20, 0x5A, 0x5A, // mov word [0x2000], 0x5A5A
        0xB8, 0x00, 0x4C,                   // mov ax, 0x4C00
        0xCD, 0x21                          // int 0x21 (DOS terminate)
    };
    uint8_t* ram = vm.at(0, 0x10000);
    to_guest(ram + kCode, kCodeBytes);
    abi::x86::VmRegs g{};
    g.cs = {0, 0x9B, 0xFFFF, 0};
    g.ds = g.es = g.ss = g.fs = g.gs = {0, 0x93, 0xFFFF, 0};
    g.cr0 = 0x10;
    g.rip = kCode;
    g.rsp = 0x7000;
    g.rflags = 0x202;
    vm.set_regs(g);

    const Machine::Stop stop = machine.run();
    uint16_t marker = 0;
    from_guest(marker, ram + 0x2000);
    return stop == Machine::Stop::kPowerOff && marker == 0x5A5Au;
}

static bool test_sb16_dma_live_and_single_cycle() {
    // Regression test for SECOND.EXE SB Pro DMA cursor polling + IN-port IRQ delivery:
    // 1) Program DMA ch1 with 100 bytes and start single-cycle 8-bit 20000 Hz DMA (10 bytes -> 0.5 ms).
    // 2) Spin reading DMA ch1 count (IN AL, 0x03) until IRQ 5 fires and count has decreased by 10.
    //    Before the fix, DMA reads did not run Sb16::run(now) and IN-port polls did not break on pic_pending().
    auto run_once = [](bool use_jit) -> bool {
        constexpr uint32_t kMem = 1u << 20;
        Vm vm{};
        Console console{};
        PciBus pci{};
        if (!vm.create_software(kMem)) return false;
        Machine machine(vm, console, pci);
        machine.add_sound();
        machine.start_devices();
        machine.translate(use_jit);
        uint8_t* const ram = vm.at(0, kMem);
        memset(ram, 0, kMem);

        // IRQ 5 (INT 0Dh) handler at 0000:2200: ack 0x22E, EOI 0x20, inc word [0x2000], iret.
        static constexpr uint8_t kIrq5[] = {
            0x50, 0x52,                         // push ax; push dx
            0xBA, 0x2E, 0x02, 0xEC,             // mov dx, 0x22E; in al, dx
            0xB0, 0x20, 0xE6, 0x20,             // mov al, 0x20; out 0x20, al
            0xFF, 0x06, 0x00, 0x20,             // inc word [0x2000]
            0x5A, 0x58, 0xCF                    // pop dx; pop ax; iret
        };
        to_guest(ram + 0x2200, kIrq5);
        const uint16_t ivt5[2] = {0x2200u, 0x0000u};
        to_guest(ram + 0x0D * 4u, ivt5);
        memset(ram + 0x3000, 0x80, 128);

        static constexpr uint8_t kCodeBytes[] = {
            0xFA,                               // cli
            0xE4, 0x21, 0x24, 0xDF, 0xE6, 0x21, // unmask IRQ 5 on PIC1
            // Reset SB DSP
            0xBA, 0x26, 0x02, 0xB0, 0x01, 0xEE, // out 0x226, 1
            0xB0, 0x00, 0xEE,                   // out 0x226, 0
            0xBA, 0x2A, 0x02, 0xEC,             // in al, 0x22A (0xAA)
            // Program DMA ch1: 0x003000, count = 99 (100 bytes), single-mode read (0x49)
            0xB0, 0x05, 0xE6, 0x0A,             // mask ch1
            0x30, 0xC0, 0xE6, 0x0C,             // clear flip-flop
            0xB0, 0x49, 0xE6, 0x0B,             // mode 0x49 (ch1 read)
            0xB0, 0x00, 0xE6, 0x02,             // addr lo = 0x00
            0xB0, 0x30, 0xE6, 0x02,             // addr hi = 0x30
            0xB0, 0x00, 0xE6, 0x83,             // page = 0
            0xB0, 0x63, 0xE6, 0x03,             // count lo = 99
            0xB0, 0x00, 0xE6, 0x03,             // count hi = 0
            0xB0, 0x01, 0xE6, 0x0A,             // unmask ch1
            // Set time constant 206 (~20000 Hz) and start 10-byte single-cycle 8-bit DMA (cmd 0x14, len 9)
            0xBA, 0x2C, 0x02,
            0xB0, 0x40, 0xEE, 0xB0, 0xCE, 0xEE, // 0x40, 206
            0xB0, 0x14, 0xEE, 0xB0, 0x09, 0xEE, 0xB0, 0x00, 0xEE, // 0x14, 9, 0 (10 bytes = 0.5 ms)
            0xFB,                               // sti
            // Poll DMA ch1 count (IN AL, 0x03) until IRQ 5 fires (must happen well before 10 ms tick!)
            0x30, 0xC0, 0xE6, 0x0C,             // clear flip-flop
            0xE4, 0x03, 0x88, 0xC3,             // in al, 3; mov bl, al
            0xE4, 0x03, 0x88, 0xC7,             // in al, 3; mov bh, al
            0x83, 0x3E, 0x00, 0x20, 0x00,       // cmp word [0x2000], 0
            0x74, 0xEF,                         // jz poll_loop (-17)
            // Read final DMA ch1 count into [0x2002]
            0x30, 0xC0, 0xE6, 0x0C,
            0xE4, 0x03, 0x88, 0xC3,
            0xE4, 0x03, 0x88, 0xC7,
            0x89, 0x1E, 0x02, 0x20,             // mov [0x2002], bx
            0xFA, 0xF4                          // cli; hlt
        };
        to_guest(ram + kCode, kCodeBytes);

        abi::x86::VmRegs g{};
        g.cs = {0, 0x9B, 0xFFFF, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0, 0x93, 0xFFFF, 0};
        g.cr0 = 0x10;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = 0x2;
        vm.set_regs(g);

        const uint64_t t0 = now_ns();
        const Machine::Stop stop = machine.run();
        const uint64_t elapsed_ms = (now_ns() - t0) / 1'000'000u;
        uint16_t irqs = 0, final_cnt = 0;
        from_guest(irqs, ram + 0x2000);
        from_guest(final_cnt, ram + 0x2002);
        return stop == Machine::Stop::kHalted && irqs == 1u && final_cnt == 89u && elapsed_ms < 50u;
    };
    return run_once(false) && run_once(true);
}

// A terminal block can select another VGA plane before writing its first pixel.
bool test_vga_plane_after_out() {
    Bench bench;
    Vga& vga = bench.machine.vga();
    if (!vga.set_mode(0x13)) return false;
    uint32_t unchain = 0x0604, plane0 = 0x0102;
    bench.machine.port_io(hw::kVgaSeqIndex, false, 2, unchain);
    bench.machine.port_io(hw::kVgaSeqIndex, false, 2, plane0);
    uint8_t* const pixels = vga.direct()->base;
    if (!pixels) return false;
    uint8_t* const plane1 = pixels + (abi::is_big_endian() ? -1 : 1);
    *pixels = *plane1 = 0;

    // Compile directly so the test doesn't depend on asynchronous tier promotion.
    const uint8_t code[] = {0xE2, 0xFE, 0x66, 0xEF, 0x88, 0x1F}; // loop $ / out dx,ax / mov [edi],bl
    Region r;
    r.shape = {4, 4, 0x3F, 7};
    r.rip = kCode;
    for (size_t off = 0; off < sizeof(code);) {
        JitInsn n{kCode + off};
        if (!decode(code + off, sizeof(code) - off, 4, n.in)) return false;
        r.insns.push_back(n);
        off += n.in.len;
    }
    r.blocks = {{0, 1, 0, 1, kCode, kCode + 2, 2, 1}, {1, 2, -1, -1, 0, kCode + sizeof(code), 1, 0}};
    r.has_loop = true;
    if (!compile(r, 1)) return false;
    Interpreter interp(bench.machine, bench.machine.cpu(0), 4);
    JitState& s = interp.state();
    s.g.rip = kCode;
    s.g.rcx = 2;
    s.g.rdx = hw::kVgaSeqIndex;
    s.g.rax = 0x0202; // plane 1
    s.g.rdi = Vga::kWindow;
    s.g.rbx = 0x5A;
    s.budget = 32;
    s.direct_ram = bench.vm.at(0, kRam);
    s.direct_end = Vga::kWindow - 3;
    s.high_end = kRam;
    s.page_map = interp.jit().page_map(kRam);
    s.vga_direct = vga.direct();
    s.dispatch = interp.jit().dispatch_table();
    interp.jit().exec(r, s);
    return !s.retry && *pixels == 0 && *plane1 == 0x5A;
}

// Security regression (S3): Mode X direct write bank overflow (_bank = 0xFFFFu must disable _direct, not wrap to 0).
bool test_vga_bank_overflow() {
    Vga vga;
    if (!vga.set_mode(0x13)) return false;
    uint8_t seq4 = 0x06u; // unchain Chain-4 -> Mode X planar
    vga.io(hw::kVgaSeqIndex, false, seq4, 0);
    uint8_t idx = hw::kVgaSeqMemory;
    vga.io(hw::kVgaSeqIndex, false, idx, 0);
    vga.io(hw::kVgaSeqData, false, seq4, 0);
    idx = hw::kVgaSeqMap;
    uint8_t plane0 = 0x01u;
    vga.io(hw::kVgaSeqIndex, false, idx, 0);
    vga.io(hw::kVgaSeqData, false, plane0, 0);
    if (vga.view() != Vga::View::kPlanes) return false;
    if (!vga.direct()->base || vga.direct()->limit[0] != Vga::kPlane) return false;
    vga.set_bank(0xFFFFu);
    if (vga.direct()->base != nullptr || vga.direct()->limit[0] != 0) return false;
    vga.set_bank(0);
    return vga.direct()->base != nullptr && vga.direct()->limit[0] == Vga::kPlane;
}

// Security regression (S4 + S10): DOS FCB rename cannot escape via '../', LFN glob is linear-time, LFN handles capped.
bool test_dos_fcb_and_lfn_hardening() {
    char saved_cwd[512]{};
    if (!getcwd(saved_cwd, sizeof(saved_cwd))) return false;
    char root_tpl[] = "/tmp/vrtl_dos_sec_XXXXXX";
    char* const root = mkdtemp(root_tpl);
    if (!root) return false;
    const std::string jail = std::string(root) + "/jail";
    const std::string escaped = std::string(root) + "/esc";
    const std::string victim = jail + "/a.txt";
    const std::string long_file = jail + "/aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
    const std::string com_path = jail + "/test.com";
    bool ok = false;
    if (mkdir(jail.c_str(), 0700) == 0) {
        auto write_file = [](const std::string& p, const void* data, size_t len) -> bool {
            const int fd = open(p.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
            if (fd < 0) return false;
            const ssize_t w = write(fd, data, len);
            close(fd);
            return w == static_cast<ssize_t>(len);
        };
        // COM program loaded at 0x100:
        // 1) INT 21h AH=17h with FCB at 0x200: old="A       TXT", new="../ESC     " -> expect AL=0xFF stored at [0x300]
        // 2) INT 21h AH=714Eh with pathological glob "*a*a*...*b" at 0x240 -> must complete fast, CF=1
        // 3) Loop 260x INT 21h AH=714Eh with "*" at 0x280 without closing -> expect failure (AX=4 kNoHandles) once >256, count at [0x302]
        // 4) INT 20h exit
        std::vector<uint8_t> com(0x300, 0);
        size_t ip = 0;
        auto emit = [&](std::initializer_list<uint8_t> bs) {
            for (uint8_t b : bs) com[ip++] = b;
        };
        // 1) FCB rename
        emit({0xBA, 0x00, 0x02, 0xB4, 0x17, 0xCD, 0x21, 0xA2, 0x00, 0x03}); // mov dx,0x200; mov ah,0x17; int 21h; mov [0x300],al
        // 2) Pathological LFN FindFirst: AX=714Eh, CX=0x00FF, DX=0x240, DI=0x320, SI=0
        emit({0xB8, 0x4E, 0x71, 0xB9, 0xFF, 0x00, 0xBA, 0x40, 0x02, 0xBF, 0x20, 0x03, 0x31, 0xF6, 0xCD, 0x21});
        // 3) Open 260 LFN FindFirst handles on "*" without closing, count successes in BP
        emit({0x31, 0xED, 0xBB, 0x04, 0x01}); // xor bp,bp; mov bx,260
        const size_t loop_at = ip;
        emit({0xB8, 0x4E, 0x71, 0xB9, 0xFF, 0x00, 0xBA, 0x80, 0x02, 0xBF, 0x20, 0x03, 0x31, 0xF6, 0xCD, 0x21});
        emit({0x72, 0x01, 0x45}); // jc +1; inc bp
        emit({0x4B, 0x75, static_cast<uint8_t>(static_cast<int8_t>(loop_at - (ip + 3)))}); // dec bx; jnz loop_at
        emit({0x89, 0x2E, 0x02, 0x03, 0xCD, 0x20}); // mov [0x302],bp; int 20h
        // FCB at offset 0x100 in com (= 0x200 in PSP):
        com[0x100] = 0;
        memcpy(&com[0x101], "A       TXT", 11);
        memcpy(&com[0x111], "../ESC     ", 11);
        const char* pat = "*a*a*a*a*a*a*a*a*a*a*a*a*a*a*a*a*a*a*a*b";
        memcpy(&com[0x140], pat, strlen(pat) + 1u);
        com[0x180] = '*', com[0x181] = '\0';

        if (write_file(victim, "ok", 2) && write_file(long_file, "x", 1) && write_file(com_path, com.data(), com.size()) && chdir(jail.c_str()) == 0) {
            Vm vm;
            Console console;
            PciBus pci;
            if (vm.create_software(2u << 20, true)) {
                Dos dos(vm, console);
                Machine machine(vm, console, pci, &dos);
                machine.translate(false);
                if (dos.start(machine, "test.com", 0, nullptr)) {
                    const uint64_t t0 = now_ns();
                    const Machine::Stop stop = machine.run();
                    const uint64_t elapsed_ms = (now_ns() - t0) / 1'000'000u;
                    abi::x86::VmRegs r{};
                    vm.get_regs(r);
                    const uint32_t psp_base = static_cast<uint32_t>(r.ds.base);
                    const uint8_t fcb_al = vm.get<uint8_t>(psp_base + 0x300u);
                    const uint16_t lfn_ok = vm.get<uint16_t>(psp_base + 0x302u);
                    struct stat st{};
                    const bool no_escape = lstat(escaped.c_str(), &st) != 0 && lstat(victim.c_str(), &st) == 0;
                    ok = (stop == Machine::Stop::kPowerOff) && (fcb_al == 0xFFu) && no_escape && (elapsed_ms < 200u) && (lfn_ok == 256u);
                }
            }
            (void)chdir(saved_cwd);
        }
    }
    (void)unlink(com_path.c_str());
    (void)unlink(long_file.c_str());
    (void)unlink(victim.c_str());
    (void)unlink(escaped.c_str());
    (void)rmdir(jail.c_str());
    (void)rmdir(root);
    return ok;
}

// Security + perf regression (S1, S5, S8, S15, P6): LinuxAbi bounded arena, -EFAULT on OOB, mmap overflow/recycling, sysroot & FD isolation, PPC64 poll.
bool test_linux_abi_hardening() {
    char root_tpl[] = "/tmp/vrtl_sysroot_XXXXXX";
    char* const root = mkdtemp(root_tpl);
    if (!root) return false;
    const std::string inside = std::string(root) + "/inside.txt";
    const std::string elf_path = std::string(root) + "/tiny.elf";
    bool ok = false;
    auto write_all_file = [](const std::string& p, const void* data, size_t len) -> bool {
        const int fd = open(p.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0700);
        if (fd < 0) return false;
        const ssize_t w = write(fd, data, len);
        close(fd);
        return w == static_cast<ssize_t>(len);
    };
    // Build a minimal valid ELF (x86-64 on 64-bit host, i386 on 32-bit host) with 1 PT_LOAD page.
    std::vector<uint8_t> elf(4096, 0);
    const LinuxArch arch = sizeof(uintptr_t) == 8 ? LinuxArch::kX86_64 : LinuxArch::kI386;
    if constexpr (sizeof(uintptr_t) == 8) {
        struct { uint8_t id[16]; abi::Le<uint16_t> type, mach; abi::Le<uint32_t> ver; abi::Le<uint64_t> entry, phoff, shoff; abi::Le<uint32_t> flags; abi::Le<uint16_t> ehsz, phent, phnum, shent, shnum, shstr; } eh{};
        struct { abi::Le<uint32_t> type, flags; abi::Le<uint64_t> off, va, pa, filesz, memsz, align; } ph{};
        eh.id[0] = 0x7F, eh.id[1] = 'E', eh.id[2] = 'L', eh.id[3] = 'F', eh.id[4] = 2, eh.id[5] = 1, eh.id[6] = 1;
        eh.type = 3, eh.mach = 62, eh.ver = 1, eh.entry = 0x1000, eh.phoff = 64, eh.ehsz = 64, eh.phent = 56, eh.phnum = 1;
        ph.type = 1, ph.flags = 5, ph.off = 0, ph.va = 0, ph.pa = 0, ph.filesz = 4096, ph.memsz = 4096, ph.align = 4096;
        memcpy(elf.data(), &eh, sizeof(eh));
        memcpy(elf.data() + 64, &ph, sizeof(ph));
    } else {
        struct { uint8_t id[16]; abi::Le<uint16_t> type, mach; abi::Le<uint32_t> ver, entry, phoff, shoff, flags; abi::Le<uint16_t> ehsz, phent, phnum, shent, shnum, shstr; } eh{};
        struct { abi::Le<uint32_t> type, off, va, pa, filesz, memsz, flags, align; } ph{};
        eh.id[0] = 0x7F, eh.id[1] = 'E', eh.id[2] = 'L', eh.id[3] = 'F', eh.id[4] = 1, eh.id[5] = 1, eh.id[6] = 1;
        eh.type = 3, eh.mach = 3, eh.ver = 1, eh.entry = 0x1000, eh.phoff = 52, eh.ehsz = 52, eh.phent = 32, eh.phnum = 1;
        ph.type = 1, ph.flags = 5, ph.off = 0, ph.va = 0, ph.pa = 0, ph.filesz = 4096, ph.memsz = 4096, ph.align = 4096;
        memcpy(elf.data(), &eh, sizeof(eh));
        memcpy(elf.data() + 52, &ph, sizeof(ph));
    }
    if (write_all_file(inside, "hello", 5) && write_all_file(elf_path, elf.data(), elf.size())) {
        LinuxAbi abi(root);
        char arg0[] = "tiny.elf";
        char* argv_arr[] = {arg0, nullptr};
        uint64_t entry = 0, sp = 0;
        if (abi.load(arch, elf_path.c_str(), 1, argv_arr, nullptr, nullptr, 0, 0, entry, sp) &&
            abi.host_base() != nullptr && abi.arena_size() >= (64ull << 20)) {
            uint64_t fs = 0, gs = 0;
            auto call = [&](uint64_t nr_gen, uint64_t a0 = 0, uint64_t a1 = 0, uint64_t a2 = 0, uint64_t a3 = 0, uint64_t a4 = 0, uint64_t a5 = 0) {
                return abi.syscall_generic(nr_gen, a0, a1, a2, a3, a4, a5);
            };
            // OOB guest pointers must return -EFAULT
            const int64_t oob_read = call(63, 0, abi.arena_size() + 4096u, 16);
            const int64_t oob_uname = call(160, abi.arena_size() - 8u);
            const int64_t oob_rand = call(278, 0, 16);
            // mmap integer overflow must return -ENOMEM
            const int64_t ovf_mmap = call(222, 0, ~uint64_t{0} - 100u, 3, 0x22, static_cast<uint64_t>(-1ll), 0);
            // Non-exec munmap must NOT dirty code; exec munmap MUST dirty code; VA must be recycled
            const int64_t m1 = call(222, 0, 8192, 3, 0x22, static_cast<uint64_t>(-1ll), 0);
            (void)abi.take_code_dirty();
            const int64_t u1 = call(215, static_cast<uint64_t>(m1), 8192);
            const bool clean_after_data_unmap = !abi.take_code_dirty();
            const int64_t m2 = call(222, 0, 8192, 7, 0x22, static_cast<uint64_t>(-1ll), 0); // recycled + PROT_EXEC
            (void)abi.take_code_dirty();
            const int64_t u2 = call(215, static_cast<uint64_t>(m2), 8192);
            const bool dirty_after_exec_unmap = abi.take_code_dirty();
            // Sysroot confinement & FD isolation
            const int64_t buf_va = call(222, 0, 4096, 3, 0x22, static_cast<uint64_t>(-1ll), 0);
            uint8_t* const buf = abi.host_base() + static_cast<uintptr_t>(buf_va);
            strcpy(reinterpret_cast<char*>(buf), "/../../../../etc/passwd");
            const int64_t esc_fd = call(56, static_cast<uint64_t>(-100ll), static_cast<uint64_t>(buf_va), 0, 0);
            strcpy(reinterpret_cast<char*>(buf), "/inside.txt");
            const int64_t ok_fd = call(56, static_cast<uint64_t>(-100ll), static_cast<uint64_t>(buf_va), 0, 0);
            const int64_t rd_bad_fd = call(63, 777, static_cast<uint64_t>(buf_va + 256u), 5);
            const int64_t rd_ok = ok_fd >= 3 ? call(63, static_cast<uint64_t>(ok_fd), static_cast<uint64_t>(buf_va + 256u), 5) : -1;
            const bool got_hello = rd_ok == 5 && memcmp(buf + 256u, "hello", 5) == 0;
            if (ok_fd >= 3) (void)call(57, static_cast<uint64_t>(ok_fd));
            // getrandom + PPC64 poll (nr=167) must not be -ENOSYS
            memset(buf + 512u, 0, 32);
            const int64_t gr = call(278, static_cast<uint64_t>(buf_va + 512u), 32);
            uint8_t any_nz = 0;
            for (int i = 0; i < 32; ++i) any_nz |= buf[512 + i];
            const int64_t ppc_poll = abi.syscall_ppc64(167, 0, 0, 0, 0, 0, 0);
            const int64_t x64_bad = abi.syscall_x86_64(0, 999, static_cast<uint64_t>(buf_va), 4, 0, 0, 0, fs, gs);
            ok = (oob_read == -EFAULT) && (oob_uname == -EFAULT) && (oob_rand == -EFAULT) && (ovf_mmap == -ENOMEM) &&
                 (m1 > 0 && u1 == 0 && clean_after_data_unmap) && (m2 == m1 && u2 == 0 && dirty_after_exec_unmap) &&
                 (esc_fd < 0) && (ok_fd >= 3) && (rd_bad_fd == -EBADF) && got_hello && (gr == 32 && any_nz != 0) &&
                 (ppc_poll == 0) && (x64_bad == -EBADF);
        }
    }
    (void)unlink(inside.c_str());
    (void)unlink(elf_path.c_str());
    (void)rmdir(root);
    return ok;
}

// Perf + correctness regression (P7): x87 FILD m64 + FIST/FISTP m16/m32/m64 in JIT across nearest-even, trunc, and floor rounding modes.
bool test_x87_fist_and_fild64_jit() {
    auto run_case = [](uint16_t cw, uint32_t hot, int16_t& o16, int32_t& o32, int64_t& o64, int32_t& tie_even, int32_t& tie_odd, Jit::Counts& counts) -> bool {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(hot != 0);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        // Data at 0x2000: [0]=double(2.5), [8]=double(3.5), [16]=double(-1.3), [24]=int64(0x0000123456789ABC), [32]=cw
        const double d0 = 2.5, d1 = 3.5, d2 = -1.3;
        const int64_t i64_in = 1234567890123LL;
        to_guest(ram + 0x2000, d0);
        to_guest(ram + 0x2008, d1);
        to_guest(ram + 0x2010, d2);
        to_guest(ram + 0x2018, i64_in);
        to_guest(ram + 0x2020, cw);
        // 32-bit flat loop (500 iterations so JIT compiles & runs it):
        //   fldcw [0x2020]
        //   mov ecx, 500
        // loop:
        //   fld qword [0x2000]       ; 2.5
        //   fistp dword [0x2040]     ; tie_even
        //   fld qword [0x2008]       ; 3.5
        //   fist dword [0x2044]      ; tie_odd (no pop)
        //   fistp word [0x2048]      ; o16
        //   fld qword [0x2010]       ; -1.3
        //   fistp dword [0x204C]     ; o32
        //   fild qword [0x2018]      ; 1234567890123
        //   fistp qword [0x2050]     ; o64
        //   dec ecx; jnz loop; hlt
        static constexpr uint8_t kCodeBytes[] = {
            0xD9, 0x2D, 0x20, 0x20, 0x00, 0x00,             // fldcw [0x2020]
            0xB9, 0xF4, 0x01, 0x00, 0x00,                   // mov ecx, 500
            // loop (offset 11):
            0xDD, 0x05, 0x00, 0x20, 0x00, 0x00,             // fld qword [0x2000]
            0xDB, 0x1D, 0x40, 0x20, 0x00, 0x00,             // fistp dword [0x2040]
            0xDD, 0x05, 0x08, 0x20, 0x00, 0x00,             // fld qword [0x2008]
            0xDB, 0x15, 0x44, 0x20, 0x00, 0x00,             // fist dword [0x2044]
            0xDF, 0x1D, 0x48, 0x20, 0x00, 0x00,             // fistp word [0x2048]
            0xDD, 0x05, 0x10, 0x20, 0x00, 0x00,             // fld qword [0x2010]
            0xDB, 0x1D, 0x4C, 0x20, 0x00, 0x00,             // fistp dword [0x204C]
            0xDF, 0x2D, 0x18, 0x20, 0x00, 0x00,             // fild qword [0x2018]
            0xDF, 0x3D, 0x50, 0x20, 0x00, 0x00,             // fistp qword [0x2050]
            0x49,                                           // dec ecx
            0x75, 0xC7,                                     // jnz -57 -> offset 11
            0xF4                                            // hlt
        };
        to_guest(ram + kCode, kCodeBytes);
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        counts = machine.cpu(0).interpreter().jit().counts();
        from_guest(tie_even, ram + 0x2040);
        from_guest(tie_odd, ram + 0x2044);
        from_guest(o16, ram + 0x2048);
        from_guest(o32, ram + 0x204C);
        from_guest(o64, ram + 0x2050);
        return stop == Machine::Stop::kHalted;
    };
    for (const uint16_t cw : {uint16_t{0x037F}, uint16_t{0x0F7F}, uint16_t{0x077F}}) {
        int16_t i16 = 0, j16 = 0;
        int32_t i32 = 0, j32 = 0, ie = 0, je = 0, io = 0, jo = 0;
        int64_t i64 = 0, j64 = 0;
        Jit::Counts ic{}, jc{};
        if (!run_case(cw, 0, i16, i32, i64, ie, io, ic) || !run_case(cw, 4, j16, j32, j64, je, jo, jc)) return false;
        if (i16 != j16 || i32 != j32 || i64 != j64 || ie != je || io != jo) return false;
        if (cw == 0x037F && (je != 2 || jo != 4 || j16 != 4 || j32 != -1 || j64 != 1234567890123LL)) return false;
        if (cw == 0x0F7F && (je != 2 || jo != 3 || j16 != 3 || j32 != -1 || j64 != 1234567890123LL)) return false;
        if (cw == 0x077F && (je != 2 || jo != 3 || j16 != 3 || j32 != -2 || j64 != 1234567890123LL)) return false;
        if (!jc.translated || !jc.entered) return false;
    }
    // Verify lossless 64-bit FILD/FXCH/FISTP/FISTTP/FSTP-m80/cross-block semantics (Pentium 64-bit x87 memcpy).
    auto run_exact64 = [](bool jit_on, uint64_t out[6], Jit::Counts& counts) -> bool {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(jit_on);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        const uint64_t in0 = 0x7FEDCBA987654321ULL;
        const uint64_t in1 = 0x8000000000000001ULL;
        const uint64_t in2 = 0xFEDCBA9876543215ULL;
        const uint64_t in3 = 1000ULL;
        const int32_t add32 = 23;
        to_guest(ram + 0x2100, in0);
        to_guest(ram + 0x2108, in1);
        to_guest(ram + 0x2110, in2);
        to_guest(ram + 0x2118, in3);
        to_guest(ram + 0x2120, add32);
        // mov ecx, 500
        // loop:
        //   fild qword [0x2100]; fild qword [0x2108]; fxch st1; fistp qword [0x2140]; fistp qword [0x2148]
        //   fild qword [0x2110]; fisttp qword [0x2150]
        //   fild qword [0x2100]; fstp tbyte [0x2180]; fld tbyte [0x2180]; fistp qword [0x2158]
        //   fild qword [0x2108]; test ecx, 1; jz .join; nop; .join: fistp qword [0x2160]
        //   fild qword [0x2118]; fiadd dword [0x2120]; fistp qword [0x2168]
        //   dec ecx; jnz loop; hlt
        static constexpr uint8_t kCodeBytes[] = {
            0xB9, 0xF4, 0x01, 0x00, 0x00,                   // mov ecx, 500
            // loop (off 5):
            0xDF, 0x2D, 0x00, 0x21, 0x00, 0x00,             // fild qword [0x2100]
            0xDF, 0x2D, 0x08, 0x21, 0x00, 0x00,             // fild qword [0x2108]
            0xD9, 0xC9,                                     // fxch st(1)
            0xDF, 0x3D, 0x40, 0x21, 0x00, 0x00,             // fistp qword [0x2140] -> in0
            0xDF, 0x3D, 0x48, 0x21, 0x00, 0x00,             // fistp qword [0x2148] -> in1
            0xDF, 0x2D, 0x10, 0x21, 0x00, 0x00,             // fild qword [0x2110]
            0xDD, 0x0D, 0x50, 0x21, 0x00, 0x00,             // fisttp qword [0x2150] -> in2
            0xDF, 0x2D, 0x00, 0x21, 0x00, 0x00,             // fild qword [0x2100]
            0xDB, 0x3D, 0x80, 0x21, 0x00, 0x00,             // fstp tbyte [0x2180]
            0xDB, 0x2D, 0x80, 0x21, 0x00, 0x00,             // fld tbyte [0x2180]
            0xDF, 0x3D, 0x58, 0x21, 0x00, 0x00,             // fistp qword [0x2158] -> in0
            0xDF, 0x2D, 0x08, 0x21, 0x00, 0x00,             // fild qword [0x2108]
            0xF7, 0xC1, 0x01, 0x00, 0x00, 0x00,             // test ecx, 1
            0x74, 0x01,                                     // jz +1 (.join)
            0x90,                                           // nop
            0xDF, 0x3D, 0x60, 0x21, 0x00, 0x00,             // fistp qword [0x2160] -> in1 (cross-block)
            0xDF, 0x2D, 0x18, 0x21, 0x00, 0x00,             // fild qword [0x2118] (1000)
            0xDA, 0x05, 0x20, 0x21, 0x00, 0x00,             // fiadd dword [0x2120] (+23)
            0xDF, 0x3D, 0x68, 0x21, 0x00, 0x00,             // fistp qword [0x2168] -> 1023
            0x49,                                           // dec ecx
            0x75, 0x98,                                     // jnz -104 -> off 5
            0xF4                                            // hlt
        };
        to_guest(ram + kCode, kCodeBytes);
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        counts = machine.cpu(0).interpreter().jit().counts();
        for (int i = 0; i < 6; ++i) from_guest(out[i], ram + 0x2140 + i * 8);
        return stop == Machine::Stop::kHalted;
    };
    uint64_t io64[6]{}, jo64[6]{};
    Jit::Counts ic64{}, jc64{};
    if (!run_exact64(false, io64, ic64) || !run_exact64(true, jo64, jc64)) return false;
    const uint64_t expect64[6] = {0x7FEDCBA987654321ULL, 0x8000000000000001ULL, 0xFEDCBA9876543215ULL,
                                  0x7FEDCBA987654321ULL, 0x8000000000000001ULL, 1023ULL};
    for (int i = 0; i < 6; ++i) {
        if (io64[i] != expect64[i] || jo64[i] != expect64[i]) return false;
    }
    if (!jc64.translated || !jc64.entered) return false;
    return true;
}

// Keep the worker state deterministic by marking a translated region pending
// without starting a compiler thread that could finish during the switch.
bool test_pending_mode_switch(bool enable_paging) {
    Vm vm;
    Console console;
    PciBus pci;
    if (!vm.create_software(2u << 20)) return false;
    Machine machine(vm, console, pci);
    machine.translate(true);
    machine.set_cycles(1);
    auto& interp = machine.cpu(0).interpreter();
    auto& jit = interp.jit();
    constexpr uint8_t code[] = {
        0x90, 0x43, 0xEB, 0xFD, // nop; inc bx; jmp back to inc
        0x0F, 0x01, 0xF0,       // lmsw ax
        0x0F, 0x22, 0xC0        // mov cr0,eax
    };
    uint8_t* const ram = vm.at(kCode, sizeof(code));
    memcpy(ram, code, sizeof(code));
    abi::x86::VmRegs g{};
    g.cs = {0, 0x9B, 0xFFFF, 0};
    g.ds = g.es = g.ss = g.fs = g.gs = {0, 0x93, 0xFFFF, 0};
    g.cr0 = 0x10;
    g.rflags = 2;
    auto step = [&](unsigned offset, unsigned ax) {
        interp.take_executed();
        g.rip = kCode + offset;
        g.rax = ax;
        return vm.set_regs(g) && interp.run(0) && vm.get_regs(g);
    };
    if (!step(0, 0)) return false;
    Region* const r = jit.translate(kCode + 1);
    if (!r || !jit.enter(*r)) return false;
    r->rejit_pending = true;
    const auto gen = r->rejit_gen;
    if (!step(4, 1) || g.cr0 != 0x11 || !r->rejit_pending || r->rejit_gen != gen) return false;
    if (!step(7, 0x10) || g.cr0 != 0x10 || !r->rejit_pending || r->rejit_gen != gen) return false;
    if (enable_paging) {
        if (!step(7, 0x80000011u) || g.cr0 != 0x80000011u) return false;
        return !r->rejit_pending && r->rejit_gen != gen;
    }
    ram[1] = 0x4B; // dec bx replaces inc bx while the translation awaits verification
    return !jit.enter(*r) && !r->rejit_pending && r->rejit_gen != gen;
}

// Security regression (S14): 8-byte memory access past 32-bit segment limit must NOT bypass JIT bounds check.
bool test_jit_seg_limit_8byte() {
    auto run_once = [](bool jit_on, uint32_t& out_ecx) -> bool {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(jit_on);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        // Loop 400 times loading qword [eax], where eax starts at 0x0FF0 (valid within DS.limit=0x1005) and steps to 0x1000 (0x1000..0x1007 > 0x1005!) on iteration 300.
        // mov ecx, 400; mov eax, 0xFF0
        // loop: cmp ecx, 100; jne +5; mov eax, 0x1000; fld qword [eax]; fstp st0; dec ecx; jnz loop; hlt
        static constexpr uint8_t kCodeBytes[] = {
            0xB9, 0x90, 0x01, 0x00, 0x00,       // mov ecx, 400
            0xB8, 0xF0, 0x0F, 0x00, 0x00,       // mov eax, 0x0FF0
            // loop (offset 10):
            0x83, 0xF9, 0x64,                   // cmp ecx, 100
            0x75, 0x05,                         // jne +5
            0xB8, 0x00, 0x10, 0x00, 0x00,       // mov eax, 0x1000
            0xDD, 0x00,                         // fld qword [eax]
            0xDD, 0xD8,                         // fstp st0
            0x49,                               // dec ecx
            0x75, 0xEF,                         // jnz -17 -> offset 10
            0xF4                                // hlt
        };
        to_guest(ram + kCode, kCodeBytes);
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ss = g.es = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.ds = {0x18, hw::kSegData32, 0x1005u, 0x2000u}; // limit=0x1005: 4-byte [0x1000] ok, 8-byte [0x1000] OOB!
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        vm.get_regs(g);
        out_ecx = static_cast<uint32_t>(g.rcx);
        return stop != Machine::Stop::kHalted; // must fault/stop at ecx == 100, NOT reach hlt!
    };
    uint32_t interp_ecx = 0, jit_ecx = 0;
    return run_once(false, interp_ecx) && run_once(true, jit_ecx) && interp_ecx == 100u && jit_ecx == 100u;
}

// Perf/JIT regression: BSF/BSR + JZ/JNZ fusion, packed FP SSE (ADDPS/MULPS/SUBPD/SQRTPD), and 64-bit DIV/IDIV.
bool test_jit_div64_bsf_packed_sse() {
    auto run_bsf_sse = [](bool jit_on, uint32_t& out_a, uint32_t& out_b, float (&out_f)[4], double (&out_d)[2], Jit::Counts& counts) -> bool {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(jit_on);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        const float fa[4] = {1.5f, 2.0f, 3.25f, 4.0f};
        const float fb[4] = {0.5f, 3.0f, 1.75f, 2.0f};
        const double da[2] = {16.0, 25.0};
        const double db[2] = {7.0, 9.0};
        to_guest(ram + 0x2000, fa);
        to_guest(ram + 0x2010, fb);
        to_guest(ram + 0x2020, da);
        to_guest(ram + 0x2030, db);
        // 32-bit flat loop (400 iters):
        //   mov ecx, 400; xor eax, eax; xor ebx, ebx
        // loop:
        //   mov edx, 0x00108000; bsf esi, edx; jz skip1; add eax, esi
        // skip1:
        //   xor edx, edx; bsr edi, edx; jnz skip2; inc ebx
        // skip2:
        //   movups xmm0, [0x2000]; addps xmm0, [0x2010]; mulps xmm0, [0x2010]; movups [0x2040], xmm0
        //   movupd xmm1, [0x2020]; subpd xmm1, [0x2030]; sqrtpd xmm1, xmm1; movupd [0x2050], xmm1
        //   dec ecx; jnz loop; hlt
        static constexpr uint8_t kCodeBytes[] = {
            0xB9, 0x90, 0x01, 0x00, 0x00,                   // mov ecx, 400
            0x31, 0xC0, 0x31, 0xDB,                         // xor eax, eax; xor ebx, ebx
            // loop (offset 9):
            0xBA, 0x00, 0x80, 0x10, 0x00,                   // mov edx, 0x00108000 (bit 15 lowest)
            0x0F, 0xBC, 0xF2,                               // bsf esi, edx -> 15, ZF=0
            0x74, 0x02,                                     // jz +2
            0x01, 0xF0,                                     // add eax, esi
            0x31, 0xD2,                                     // xor edx, edx
            0x0F, 0xBD, 0xFA,                               // bsr edi, edx -> ZF=1
            0x75, 0x01,                                     // jnz +1
            0x43,                                           // inc ebx
            0x0F, 0x10, 0x05, 0x00, 0x20, 0x00, 0x00,       // movups xmm0, [0x2000]
            0x0F, 0x58, 0x05, 0x10, 0x20, 0x00, 0x00,       // addps xmm0, [0x2010]
            0x0F, 0x59, 0x05, 0x10, 0x20, 0x00, 0x00,       // mulps xmm0, [0x2010]
            0x0F, 0x11, 0x05, 0x40, 0x20, 0x00, 0x00,       // movups [0x2040], xmm0
            0x66, 0x0F, 0x10, 0x0D, 0x20, 0x20, 0x00, 0x00, // movupd xmm1, [0x2020]
            0x66, 0x0F, 0x5C, 0x0D, 0x30, 0x20, 0x00, 0x00, // subpd xmm1, [0x2030]
            0x66, 0x0F, 0x51, 0xC9,                         // sqrtpd xmm1, xmm1
            0x66, 0x0F, 0x11, 0x0D, 0x50, 0x20, 0x00, 0x00, // movupd [0x2050], xmm1
            0x49,                                           // dec ecx
            0x75, 0xB1,                                     // jnz -79 -> offset 9
            0xF4                                            // hlt
        };
        to_guest(ram + kCode, kCodeBytes);
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.cr4 = hw::kCr4Osfxsr;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        vm.get_regs(g);
        counts = machine.cpu(0).interpreter().jit().counts();
        out_a = static_cast<uint32_t>(g.rax);
        out_b = static_cast<uint32_t>(g.rbx);
        from_guest(out_f, ram + 0x2040);
        from_guest(out_d, ram + 0x2050);
        return stop == Machine::Stop::kHalted;
    };
    uint32_t ia = 0, ib = 0, ja = 0, jb = 0;
    float if4[4]{}, jf4[4]{};
    double id2[2]{}, jd2[2]{};
    Jit::Counts ic{}, jc{};
    if (!run_bsf_sse(false, ia, ib, if4, id2, ic) || !run_bsf_sse(true, ja, jb, jf4, jd2, jc)) return false;
    if (ia != 6000u || ib != 400u || ja != ia || jb != ib) {
        printf("  bsf fail: ia=%u ib=%u ja=%u jb=%u\n", ia, ib, ja, jb);
        return false;
    }
    if (memcmp(if4, jf4, sizeof(if4)) != 0 || memcmp(id2, jd2, sizeof(id2)) != 0) {
        printf("  sse mismatch: f=%f/%f %f/%f d=%f/%f %f/%f\n", if4[0], jf4[0], if4[1], jf4[1], id2[0], jd2[0], id2[1], jd2[1]);
        return false;
    }
    if (jf4[0] != 1.0f || jf4[1] != 15.0f || jd2[0] != 3.0 || jd2[1] != 4.0) {
        printf("  sse val fail: f=%f %f d=%f %f\n", jf4[0], jf4[1], jd2[0], jd2[1]);
        return false;
    }
    if (!jc.translated || !jc.entered) {
        printf("  bsf/sse jit not entered: tr=%u ent=%llu\n", jc.translated, static_cast<unsigned long long>(jc.entered));
        return false;
    }

    if constexpr (sizeof(uintptr_t) == 8) {
        // 64-bit DIV/IDIV in long mode
        auto run_div64 = [](bool jit_on, uint64_t& q_u, uint64_t& r_u, int64_t& q_s, int64_t& r_s, Jit::Counts& counts) -> bool {
            Vm vm;
            Console console;
            PciBus pci;
            if (!vm.create_software(2u << 20, true)) return false;
            Machine machine(vm, console, pci);
            machine.translate(jit_on);
            uint8_t* const ram = vm.ram_at(0, 2u << 20);
            setup_pml4(ram);
            uint8_t kCode64[] = {
                0x48, 0xC7, 0xC1, 0x90, 0x01, 0x00, 0x00,                         // mov rcx, 400
                0x49, 0xC7, 0xC0, 0x07, 0xCA, 0x9A, 0x3B,                         // mov r8, 1000000007
                // loop (offset 14):
                0x48, 0xB8, 0, 0, 0, 0, 0, 0, 0, 0,                               // mov rax, imm64 (u_num) at +16
                0x48, 0x31, 0xD2,                                                 // xor rdx, rdx
                0x49, 0xF7, 0xF0,                                                 // div r8
                0x49, 0x89, 0xC1,                                                 // mov r9, rax
                0x49, 0x89, 0xD2,                                                 // mov r10, rdx
                0x48, 0xB8, 0, 0, 0, 0, 0, 0, 0, 0,                               // mov rax, imm64 (s_num) at +38
                0x48, 0x99,                                                       // cqo
                0x49, 0xF7, 0xF8,                                                 // idiv r8
                0x49, 0x89, 0xC3,                                                 // mov r11, rax
                0x49, 0x89, 0xD4,                                                 // mov r12, rdx
                0x48, 0xFF, 0xC9,                                                 // dec rcx
                0x75, 0xD0,                                                       // jnz -48 -> offset 14
                0xF4                                                              // hlt
            };
            const uint64_t u_num = 0x0000123456789ABCull;
            const int64_t s_num = -9876543210123LL;
            to_guest(kCode64 + 16, u_num);
            to_guest(kCode64 + 38, s_num);
            to_guest(ram + kCode, kCode64);
            abi::x86::VmRegs g{};
            g.cs = {0x08, hw::kSegCode64, 0xFFFFFFFFu, 0};
            g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
            g.cr0 = hw::kCr0Pe | hw::kCr0Pg | hw::kCr0Et;
            g.cr3 = kPml4;
            g.cr4 = hw::kCr4Pae | hw::kCr4Osfxsr;
            g.efer = hw::kEferLme | hw::kEferLma;
            g.rip = kCode;
            g.rsp = 0x7000;
            g.rflags = hw::kEflagsFixed;
            vm.set_regs(g);
            const Machine::Stop stop = machine.run();
            vm.get_regs(g);
            counts = machine.cpu(0).interpreter().jit().counts();
            q_u = g.r9, r_u = g.r10, q_s = static_cast<int64_t>(g.r11), r_s = static_cast<int64_t>(g.r12);
            return stop == Machine::Stop::kHalted;
        };
        uint64_t iqu = 0, iru = 0, jqu = 0, jru = 0;
        int64_t iqs = 0, irs = 0, jqs = 0, jrs = 0;
        Jit::Counts dc1{}, dc2{};
        if (!run_div64(false, iqu, iru, iqs, irs, dc1) || !run_div64(true, jqu, jru, jqs, jrs, dc2)) return false;
        const uint64_t exp_qu = 0x0000123456789ABCull / 1000000007ull;
        const uint64_t exp_ru = 0x0000123456789ABCull % 1000000007ull;
        const int64_t exp_qs = -9876543210123LL / 1000000007LL;
        const int64_t exp_rs = -9876543210123LL % 1000000007LL;
        if (jqu != exp_qu || jru != exp_ru || jqs != exp_qs || jrs != exp_rs) {
            printf("  div64 val fail: u=%llu/%llu s=%lld/%lld\n", static_cast<unsigned long long>(jqu), static_cast<unsigned long long>(jru),
                   static_cast<long long>(jqs), static_cast<long long>(jrs));
            return false;
        }
        if (iqu != jqu || iru != jru || iqs != jqs || irs != jrs || !dc2.translated || !dc2.entered) {
            printf("  div64 jit fail: tr=%u ent=%llu\n", dc2.translated, static_cast<unsigned long long>(dc2.entered));
            return false;
        }
    }
    return true;
}

// Retro feature regression: true 64-bit MMX registers aliased to x87 ST(0..7) + EMMS tag clearing.
bool test_mmx_x87_aliasing() {
    auto run_once = [](bool jit_on, uint64_t& out_mm, uint16_t& tag_after_mmx, uint16_t& tag_after_emms) -> bool {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(jit_on);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        const uint64_t v0 = 0x0000000300000005ull;
        const uint64_t v1 = 0x0000000400000007ull;
        to_guest(ram + 0x2000, v0);
        to_guest(ram + 0x2008, v1);
        // movq mm0, [0x2000]; paddd mm0, [0x2008]; movq [0x2010], mm0
        // fnstenv [0x2020] (offset +8 = tag word -> no register is empty)
        // emms
        // fnstenv [0x2040] (offset +8 = tag word -> 0xFFFF)
        // hlt
        static constexpr uint8_t kCodeBytes[] = {
            0x0F, 0x6F, 0x05, 0x00, 0x20, 0x00, 0x00, // movq mm0, [0x2000]
            0x0F, 0xFE, 0x05, 0x08, 0x20, 0x00, 0x00, // paddd mm0, [0x2008]
            0x0F, 0x7F, 0x05, 0x10, 0x20, 0x00, 0x00, // movq [0x2010], mm0
            0xD9, 0x35, 0x20, 0x20, 0x00, 0x00,       // fnstenv [0x2020]
            0x0F, 0x77,                               // emms
            0xD9, 0x35, 0x40, 0x20, 0x00, 0x00,       // fnstenv [0x2040]
            0xF4                                      // hlt
        };
        to_guest(ram + kCode, kCodeBytes);
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        from_guest(out_mm, ram + 0x2010);
        from_guest(tag_after_mmx, ram + 0x2028);
        from_guest(tag_after_emms, ram + 0x2048);
        return stop == Machine::Stop::kHalted;
    };
    uint64_t om1 = 0, om2 = 0;
    uint16_t tm1 = 0, te1 = 0, tm2 = 0, te2 = 0;
    if (!run_once(false, om1, tm1, te1) || !run_once(true, om2, tm2, te2)) return false;
    const bool full = !(tm1 & tm1 >> 1 & 0x5555u) && tm2 == tm1;
    return om1 == 0x000000070000000Cull && om2 == om1 && full && te1 == 0xFFFFu && te2 == 0xFFFFu;
}

// SSE's NaNs on every host: the first operand that is one, made quiet, else the negative default
static bool test_sse_nans() {
    constexpr uint32_t kIn = 0x2000, kOut = 0x2100;
    constexpr uint64_t kDoubles[] = {0, 0x3FF0000000000000ull, 0xBFF0000000000000ull, 0x7FF8123440000000ull, 0xFFF800000000BEEFull, 0x7FF0000020000000ull};
    constexpr uint32_t kFloats[] = {0x7FC01234u, 0x3F800000u, 0xFFC00055u, 0xBF800000u, 0x3F800000u, 0xFFC00055u, 0x7FC01234u, 0x3F800000u, 0};
    enum : uint8_t { kZero, kOne, kMinusOne, kA, kB, kSignaling };
    struct Case {
        uint8_t prefix, op, a, b;
        uint64_t result;
    };
    constexpr uint64_t kDefault = 0xFFF8000000000000ull;
    static constexpr Case kCases[] = {
        {0xF2, 0x5E, kZero, kZero, kDefault},
        {0xF2, 0x58, kA, kOne, kDoubles[kA]},
        {0xF2, 0x58, kOne, kA, kDoubles[kA]},
        {0xF2, 0x58, kA, kB, kDoubles[kA]},
        {0xF2, 0x59, kB, kA, kDoubles[kB]},
        {0xF2, 0x5C, kSignaling, kOne, 0x7FF8000020000000ull},
        {0xF2, 0x51, kOne, kMinusOne, kDefault},
        {0xF2, 0x5D, kOne, kSignaling, kDoubles[kSignaling]}, // MINSD gives its second operand as it is
        {0xF2, 0x5A, kZero, kA, 0x7FC091A2u},
        {0xF3, 0x5A, kZero, 16, 0x7FF8024680000000ull},
        {0xF3, 0x5E, 24, 24, 0xFFC00000u},
        {0xF3, 0x5C, 17, 16, kFloats[0]},
        {0x66, 0x5E, kZero, kZero, kDefault},         // and 1 / 1 in the upper lane
        {0x66, 0x51, kMinusOne, kMinusOne, kDefault}, // and that of A
    };
    for (bool jit : {false, true}) {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(jit);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        to_guest(ram + kIn, kDoubles);
        to_guest(ram + kIn + 64, kFloats);
        std::vector<uint8_t> code = {0xB9, 0x90, 0x01, 0, 0}; // mov ecx, 400
        const size_t loop = code.size();
        // op xmm0, [address]; an operand from 16 on is a float
        auto op = [&](uint8_t prefix, uint8_t o, uint32_t address) {
            if (prefix) code.push_back(prefix);
            for (uint32_t b : {0x0Fu, static_cast<uint32_t>(o), 0x05u}) code.push_back(static_cast<uint8_t>(b));
            for (uint32_t i = 0; i < 32; i += 8) code.push_back(static_cast<uint8_t>(address >> i));
        };
        auto at = [&](uint8_t i) { return i < 16 ? kIn + i * 8u : kIn + 64 + (i - 16u) * 4u; };
        uint32_t out = kOut;
        for (const Case& c : kCases) {
            op(0x66, 0x10, at(c.a < 16 ? c.a : 0)); // MOVUPD
            if (c.a >= 16) op(0xF3, 0x10, at(c.a));
            op(c.prefix, c.op, at(c.b));
            op(0x66, 0x11, out), out += 16;
        }
        op(0, 0x10, kIn + 64), op(0, 0x58, kIn + 80), op(0, 0x11, out); // ADDPS: A B' | 1 -1 and 1 B' | A 1
        const uint32_t back = static_cast<uint32_t>(loop) - static_cast<uint32_t>(code.size() + 7);
        for (uint32_t b : {0x49u, 0x0Fu, 0x85u, back & 0xFFu, back >> 8 & 0xFFu, back >> 16 & 0xFFu, back >> 24, 0xF4u})
            code.push_back(static_cast<uint8_t>(b));
        memcpy(ram + kCode, code.data(), code.size());
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.cr4 = hw::kCr4Osfxsr;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        if (machine.run() != Machine::Stop::kHalted) return false;
        bool ok = true;
        auto check = [&](uint32_t address, uint64_t want, uint32_t bytes, const char* what) {
            const uint64_t got = bytes == 8 ? vm.get<uint64_t>(address) : vm.get<uint32_t>(address);
            if (got == want) return;
            printf("NaN of %s at %x, JIT %d: %llx, not %llx\n", what, address, jit, static_cast<unsigned long long>(got),
                   static_cast<unsigned long long>(want)), ok = false;
        };
        out = kOut;
        for (const Case& c : kCases) {
            const bool single = (c.prefix == 0xF3) != (c.op == 0x5A);
            check(out, c.result, single ? 4 : 8, "scalar SSE"), out += 16;
        }
        check(out - 24, kDoubles[kOne], 8, "DIVPD"), check(out - 8, kDoubles[kA], 8, "SQRTPD");
        check(out, kFloats[0], 4, "ADDPS"), check(out + 4, kFloats[2], 4, "ADDPS"), check(out + 8, kFloats[2], 4, "ADDPS"), check(out + 12, 0, 4, "ADDPS");
        if (!ok) return false;
    }
    return true;
}

// A program that waits by HLT gets each interrupt of a timer of 22 kHz.
static bool test_halted_timer() {
    Vm vm{};
    Console console{};
    PciBus pci{};
    if (!vm.create_software(kRam)) return false;
    Machine machine(vm, console, pci);
    constexpr uint16_t kCount = 2200, kHandler = kCode + 0x100;
    const uint8_t code[] = {
        0xFA,                                           // cli
        0xB0, 0x11, 0xE6, 0x20, 0xB0, 0x08, 0xE6, 0x21, // the PIC: vectors from 8, only interrupt 0
        0xB0, 0x04, 0xE6, 0x21, 0xB0, 0x01, 0xE6, 0x21, 0xB0, 0xFE, 0xE6, 0x21,
        0xB0, 0x34, 0xE6, 0x43, 0xB0, 54, 0xE6, 0x40, 0xB0, 0x00, 0xE6, 0x40, // the PIT: 1193182 / 54 Hz
        0x31, 0xC9, 0xFB,                               // xor cx, cx; sti
        0xF4, 0x81, 0xF9, kCount & 0xFF, kCount >> 8,   // hlt; cmp cx, n
        0x72, 0xF9, 0xFA, 0xF4,                         // jb the hlt; cli; hlt
    };
    const uint8_t handler[] = {0x41, 0x50, 0xB0, 0x20, 0xE6, 0x20, 0x58, 0xCF}; // inc cx; push ax; the end of it; pop ax; iret
    to_guest(vm.at(kCode, sizeof(code)), code);
    to_guest(vm.at(kHandler, sizeof(handler)), handler);
    vm.put<uint16_t>(8 * 4, kHandler), vm.put<uint16_t>(8 * 4 + 2, 0);
    abi::x86::VmRegs g{};
    g.cs = {0, 0x9B, 0xFFFF, 0};
    g.ds = g.es = g.ss = {0, 0x93, 0xFFFF, 0};
    g.cr0 = 0x10;
    g.rip = kCode, g.rsp = 0x7000;
    g.rflags = 2;
    vm.set_regs(g);
    const uint64_t start = now_ns();
    return machine.run() == Machine::Stop::kHalted && now_ns() - start < 500'000'000u; // 100 ms, or 2.5 s with sleeps of milliseconds
}

// A software CPU stops soon after its next event is due, and a paced one where that belongs.
static bool test_run_until() {
    Vm vm{};
    Console console{};
    PciBus pci{};
    if (!vm.create_software(kRam)) return false;
    Dos dos(vm, console);
    Machine machine(vm, console, pci, &dos);
    const uint8_t loop[] = {0x40, 0xEB, 0xFD}; // inc ax; jmp back
    to_guest(vm.at(kCode, sizeof(loop)), loop);
    for (uint32_t hot : {0u, 4u}) {
        Interpreter interp(machine, machine.cpu(0), hot);
        auto run = [&](uint64_t ns) {
            abi::x86::VmRegs g{};
            g.cs = {0, 0x9B, 0xFFFF, 0};
            g.ds = g.es = g.ss = {0, 0x93, 0xFFFF, 0};
            g.cr0 = 0x10;
            g.rip = kCode;
            g.rflags = 2;
            vm.set_regs(g);
            const uint64_t until = ns ? now_ns() + ns : 0;
            const bool ran = interp.run(until);
            const uint64_t n = interp.take_executed();
            return ran && now_ns() >= until ? n : 0;
        };
        const uint64_t far = run(100'000'000);
        if (!far || run(0) > 65536) return false;
        const uint64_t near = run(1'000'000), next = run(0);
        if (near >= far || next > 2048) return false;
        machine.set_cycles(100'000);
        const uint64_t paced = run(0);
        for (uint64_t ns : {1'000'000'000ull, 500'000ull}) {
            const uint64_t until = now_ns() + ns, most = ns < 1'000'000 ? 50'000 : 100'000;
            const bool ran = interp.run(until);
            const uint64_t n = interp.take_executed();
            if (!ran || n > most + 8 || (ns > 1'000'000 && n < most)) return false;
        }
        machine.set_cycles(0);
        if (paced > 8) return false;
    }
    return true;
}

// Samples that a program writes by its timer keep their times, however late and in whatever blocks they are mixed.
static bool test_direct_dac() {
    constexpr uint32_t kStep = 20'000, kFrames = 500, kEvery = 50'000; // 50 kHz of output, 20 kHz of samples
    constexpr int32_t kGain[2] = {65536, 32768};
    DirectDac dac;
    const uint64_t t0 = 1'000'000;
    auto sample = [](uint64_t i) { return static_cast<int32_t>(i * 7919u % 251u - 125u) * 256; };
    for (uint32_t i = 0; i < kStep * kFrames / kEvery; ++i) dac.write(sample(i), t0 + uint64_t{i} * kEvery);
    std::vector<int32_t> out(kFrames * 2u);
    for (uint32_t from = 0, n = 0; from < kFrames; from += n) {
        n = from ? kFrames - from : 123;
        dac.mix(&out[from * 2u], n, t0 + uint64_t{from} * kStep, kStep, kGain);
    }
    for (uint32_t f = 0; f < kFrames; ++f) {
        const uint64_t at = uint64_t{f} * kStep, end = at + kStep, i = at / kEvery, change = (i + 1u) * kEvery;
        const int64_t before = change < end ? change - at : kStep;
        const int64_t want = (sample(i) * before + sample(i + 1u) * (kStep - before)) / kStep;
        if (llabs(out[f * 2u] - want) > 1 || llabs(out[f * 2u + 1u] - want / 2) > 1) return false;
    }
    for (uint32_t s = 0; s < 2 && dac.active(); ++s) { // it falls silent
        out.assign(50'000 * 2u, 0);
        dac.mix(out.data(), 50'000, t0 + kStep * kFrames + s * 1'000'000'000ull, kStep, kGain);
    }
    return !dac.active();
}

// Retro feature regression: CMOS RTC periodic IRQ 8, PC speaker synthesis, custom INT 33h mouse cursor, XMS UMBs.
bool test_retro_hw_rtc_pit_mouse_xms() {
    // 1) CMOS RTC periodic IRQ 8 (1024 Hz = rate 6)
    {
        Rtc rtc;
        uint8_t idx = 0x0Au, val = 0x26u; // Reg A: 1024 Hz
        rtc.io(0x70, false, idx, 1000);
        rtc.io(0x71, false, val, 1000);
        idx = 0x0Bu, val = 0x42u; // Reg B: PIE=1, 24h
        rtc.io(0x70, false, idx, 1000);
        rtc.io(0x71, false, val, 1000);
        const uint64_t due = rtc.next_irq();
        if (due == kNever || due <= 1000 || rtc.irq()) return false;
        if (!rtc.tick(due) || !rtc.irq()) return false;
        idx = 0x0Cu;
        uint8_t reg_c = 0;
        rtc.io(0x70, false, idx, due);
        rtc.io(0x71, true, reg_c, due);
        if ((reg_c & 0xC0u) != 0xC0u || rtc.irq()) return false;
    }
    // Descent II programs channel 0 for about 120 Hz. Each deadline must
    // advance by one period even after many seconds of fractional ticks.
    {
        Pit pit;
        uint8_t cmd = 0x34, lo = 9943 & 0xFF, hi = 9943 >> 8;
        pit.io(0x43, false, cmd, 1000);
        pit.io(0x40, false, lo, 1000);
        pit.io(0x40, false, hi, 1000);
        for (unsigned i = 0; i < 3600; ++i) {
            const uint64_t due = pit.next_irq();
            if (pit.irq_due(due - 1) || !pit.irq_due(due)) return false;
            const uint64_t delta = pit.next_irq() - due;
            if (delta < 8'330'000 || delta > 8'340'000) return false;
        }
    }
    // 2) PC speaker PIT channel 2 square wave
    {
        Pit pit;
        uint8_t cmd = 0xB6u; // ch2, lobyte/hibyte, mode 3 square wave
        pit.io(0x43, false, cmd, 1000);
        uint8_t lo = 0xA8u, hi = 0x04u; // reload=1192 (~1000 Hz, period ~1ms)
        pit.io(0x42, false, lo, 1000);
        pit.io(0x42, false, hi, 1000);
        uint8_t p61 = 0x03u; // gate2 + speaker data
        pit.io(0x61, false, p61, 1000);
        if (!pit.speaker_on()) return false;
        const int32_t s1 = pit.speaker_sample(1000 + 100'000); // first half -> +3600
        const int32_t s2 = pit.speaker_sample(1000 + 700'000); // second half -> -3600
        if (s1 <= 0 || s2 >= 0 || s1 != -s2) return false;
    }
    // 3) Custom INT 33h cursor (09h) + exclusion rect (10h) + XMS UMBs (10h/11h/12h)
    {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(4u << 20, true)) return false;
        Machine machine(vm, console, pci);
        Mouse mouse(vm);
        mouse.install();
        abi::x86::VmRegs g{};
        g.rax = 0x0000;
        mouse.call(machine, g); // reset
        g.rax = 0x0001;
        mouse.call(machine, g); // show
        // Set custom 16x16 cursor masks at 0x2000 (ES=0x0200, DX=0)
        uint16_t masks[32]{};
        for (int i = 0; i < 16; ++i) masks[i] = 0xFFFFu, masks[16 + i] = static_cast<uint16_t>(1u << i);
        to_guest(vm.ram_at(0x2000, sizeof(masks)), masks);
        g.rax = 0x0009, g.rbx = 3, g.rcx = 5, g.rdx = 0, g.es = {0x0200, hw::kSegData16, 0xFFFFu, 0x2000u};
        mouse.call(machine, g);
        int16_t hx = 0, hy = 0;
        uint16_t sm[16]{}, cm[16]{};
        if (!mouse.custom_cursor(hx, hy, sm, cm) || hx != 3 || hy != 5 || cm[7] != 0x0080u) return false;
        // Exclusion rect (100,50)-(200,100)
        g.rax = 0x0010, g.rcx = 100, g.rdx = 50, g.rsi = 200, g.rdi = 100;
        mouse.call(machine, g);
        int32_t px = 0, py = 0;
        mouse.moved(machine, 150, 75, 640, 200, 0);
        if (mouse.pointer(machine, 640, 200, px, py)) return false; // hidden on entering exclusion rect
        g.rax = 0x0001;
        mouse.call(machine, g); // show again per INT 33h AX=10h semantics
        mouse.moved(machine, 10, 10, 640, 200, 0);
        if (!mouse.pointer(machine, 640, 200, px, py)) return false; // visible again

        // XMS UMBs: allocate 0x0400 paragraphs (16 KiB), resize to 0x0800 (32 KiB), free, re-alloc full 0x1000 (64 KiB)
        HighMemory hm(vm);
        Xms xms(vm, hm);
        xms.install();
        abi::x86::VmRegs xr{};
        xr.rax = 0x1000, xr.rdx = 0x0400;
        xms.call(xr);
        if ((xr.rax & 0xFFFFu) != 1u || (xr.rbx & 0xFFFFu) != 0xE000u) return false;
        const uint16_t seg = static_cast<uint16_t>(xr.rbx);
        xr.rax = 0x1200, xr.rbx = 0x0800, xr.rdx = seg;
        xms.call(xr);
        if ((xr.rax & 0xFFFFu) != 1u) return false;
        xr.rax = 0x1100, xr.rdx = seg;
        xms.call(xr);
        if ((xr.rax & 0xFFFFu) != 1u) return false;
        // Request too much (0x2000 > 0x1000) -> fails with BL=0xB0, DX=0x1000
        xr.rax = 0x1000, xr.rdx = 0x2000;
        xms.call(xr);
        if ((xr.rax & 0xFFFFu) != 0u || (xr.rbx & 0xFFu) != 0xB0u || (xr.rdx & 0xFFFFu) != 0x1000u) return false;
    }
    return true;
}

// Modern Linux/container regression: 64-bit PCI BAR1+BAR2 relocation > 4 GiB + LinuxAbi sockets/epoll/select/ppoll/mremap.
bool test_pci_bar64_and_linux_abi_io() {
    // 1) 64-bit PCI BAR1+BAR2 relocation above 4 GiB
    {
        struct DummySink : IrqSink {
            void message(uint64_t, uint32_t) override {}
            void lines_changed() override {}
        } sink;
        struct DummyPci : PciDevice {
            uint32_t reg = 0xCAFEBABEu;
            DummyPci() : PciDevice({0x1AF4, 0x1040, 0x0001, 0x00, 0x00}, 0x20, 0x1000, 1) {}
            void port_io(uint32_t, bool, uint32_t, uint32_t&) override {}
            void memory_io(uint32_t at, bool in, uint32_t, uint32_t& v) override {
                if (at == 0) {
                    if (in) v = reg;
                    else reg = v;
                }
            }
        } dev;
        PciBus pci;
        if (!pci.add(dev)) return false;
        pci.connect(sink);
        uint32_t bar1 = 0;
        pci.ecam((1u << 15) + 0x14u, true, 4, bar1);
        if ((bar1 & 0x0Fu) != 0x04u) return false; // 64-bit memory BAR type
        // Relocate BAR1+BAR2 to 0x10_1000_0000ull
        uint32_t lo = 0x10000000u, hi = 0x00000010u, cmd = 0x0003u;
        pci.ecam((1u << 15) + 0x14u, false, 4, lo);
        pci.ecam((1u << 15) + 0x18u, false, 4, hi);
        pci.ecam((1u << 15) + 0x04u, false, 4, cmd);
        uint32_t read_back = 0;
        if (!pci.memory(0x1010000000ull, true, 4, read_back) || read_back != 0xCAFEBABEu) return false;
        uint32_t wr = 0x12345678u;
        if (!pci.memory(0x1010000000ull, false, 4, wr)) return false;
        if (!pci.memory(0x1010000000ull, true, 4, read_back) || read_back != 0x12345678u) return false;
    }
    // 2) LinuxAbi socket + pipe2 + epoll + select + ppoll + mremap MREMAP_FIXED overlap check
    {
        char root_tpl[] = "/tmp/vrtl_abi_io_XXXXXX";
        char* const root = mkdtemp(root_tpl);
        if (!root) return false;
        const std::string elf_path = std::string(root) + "/tiny.elf";
        std::vector<uint8_t> elf(4096, 0);
        const LinuxArch arch = sizeof(uintptr_t) == 8 ? LinuxArch::kX86_64 : LinuxArch::kI386;
        if constexpr (sizeof(uintptr_t) == 8) {
            struct { uint8_t id[16]; abi::Le<uint16_t> type, mach; abi::Le<uint32_t> ver; abi::Le<uint64_t> entry, phoff, shoff; abi::Le<uint32_t> flags; abi::Le<uint16_t> ehsz, phent, phnum, shent, shnum, shstr; } eh{};
            struct { abi::Le<uint32_t> type, flags; abi::Le<uint64_t> off, va, pa, filesz, memsz, align; } ph{};
            eh.id[0] = 0x7F, eh.id[1] = 'E', eh.id[2] = 'L', eh.id[3] = 'F', eh.id[4] = 2, eh.id[5] = 1, eh.id[6] = 1;
            eh.type = 3, eh.mach = 62, eh.ver = 1, eh.entry = 0x1000, eh.phoff = 64, eh.ehsz = 64, eh.phent = 56, eh.phnum = 1;
            ph.type = 1, ph.flags = 5, ph.off = 0, ph.va = 0, ph.pa = 0, ph.filesz = 4096, ph.memsz = 4096, ph.align = 4096;
            memcpy(elf.data(), &eh, sizeof(eh));
            memcpy(elf.data() + 64, &ph, sizeof(ph));
        } else {
            struct { uint8_t id[16]; abi::Le<uint16_t> type, mach; abi::Le<uint32_t> ver, entry, phoff, shoff, flags; abi::Le<uint16_t> ehsz, phent, phnum, shent, shnum, shstr; } eh{};
            struct { abi::Le<uint32_t> type, off, va, pa, filesz, memsz, flags, align; } ph{};
            eh.id[0] = 0x7F, eh.id[1] = 'E', eh.id[2] = 'L', eh.id[3] = 'F', eh.id[4] = 1, eh.id[5] = 1, eh.id[6] = 1;
            eh.type = 3, eh.mach = 3, eh.ver = 1, eh.entry = 0x1000, eh.phoff = 52, eh.ehsz = 52, eh.phent = 32, eh.phnum = 1;
            ph.type = 1, ph.flags = 5, ph.off = 0, ph.va = 0, ph.pa = 0, ph.filesz = 4096, ph.memsz = 4096, ph.align = 4096;
            memcpy(elf.data(), &eh, sizeof(eh));
            memcpy(elf.data() + 52, &ph, sizeof(ph));
        }
        bool ok = false;
        const int efd = open(elf_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0700);
        if (efd >= 0 && write(efd, elf.data(), elf.size()) == static_cast<ssize_t>(elf.size())) {
            close(efd);
            LinuxAbi abi;
            char arg0[] = "tiny.elf";
            char* argv_arr[] = {arg0, nullptr};
            uint64_t entry = 0, sp = 0;
            if (abi.load(arch, elf_path.c_str(), 1, argv_arr, nullptr, nullptr, 0, 0, entry, sp)) {
                auto call = [&](uint64_t nr, uint64_t a0 = 0, uint64_t a1 = 0, uint64_t a2 = 0, uint64_t a3 = 0, uint64_t a4 = 0, uint64_t a5 = 0) {
                    return abi.syscall_generic(nr, a0, a1, a2, a3, a4, a5);
                };
                const int64_t buf_va = call(222, 0, 8192, 3, 0x22, static_cast<uint64_t>(-1ll), 0);
                uint8_t* const buf = abi.host_base() + static_cast<uintptr_t>(buf_va);
                // MREMAP_FIXED overlapping source must fail with -EINVAL
                const int64_t bad_remap = call(216, static_cast<uint64_t>(buf_va), 8192, 16384, 3 /* MAYMOVE|FIXED */, static_cast<uint64_t>(buf_va + 4096));
                // UDP socket with Linux SOCK_NONBLOCK (04000) bound to 0.0.0.0:0 + getsockname
                const int64_t sfd = call(198, AF_INET, SOCK_DGRAM | 00004000, 0);
                sockaddr_in sin{};
                sin.sin_family = AF_INET;
                sin.sin_addr.s_addr = htonl(INADDR_ANY);
                sin.sin_port = 0;
                memcpy(buf, &sin, sizeof(sin));
                buf[0] = AF_INET, buf[1] = 0; // the program's byte order
                const int64_t brc = sfd >= 3 ? call(200, static_cast<uint64_t>(sfd), static_cast<uint64_t>(buf_va), sizeof(sin)) : -1;
                abi::Le<uint32_t> slen = sizeof(sin);
                memcpy(buf + 64, &slen, 4);
                const int64_t gnrc = brc == 0 ? call(204, static_cast<uint64_t>(sfd), static_cast<uint64_t>(buf_va), static_cast<uint64_t>(buf_va + 64)) : -1;
                memcpy(&sin, buf, sizeof(sin));
                if (sfd >= 3) (void)call(57, static_cast<uint64_t>(sfd));
                // Pipe + epoll_create1 + epoll_ctl + epoll_wait + pselect6 + ppoll (works even without loopback)
                const int64_t prc = call(59, static_cast<uint64_t>(buf_va + 96), 0);
                const int32_t pf[2] = {prc == 0 ? Vm::load<int32_t>(buf + 96) : -1, prc == 0 ? Vm::load<int32_t>(buf + 100) : -1};
                const int64_t epfd = call(20, 0);
                struct [[gnu::packed]] EpEvX86 { abi::Le<uint32_t> ev; abi::Le<uint64_t> data; } ev_in{1u /* EPOLLIN */, 0xDEADBEEF12345678ull};
                memcpy(buf + 128, &ev_in, sizeof(ev_in));
                const int64_t ctl = (epfd >= 3 && prc == 0) ? call(21, static_cast<uint64_t>(epfd), 1, static_cast<uint64_t>(pf[0]), static_cast<uint64_t>(buf_va + 128)) : -1;
                memcpy(buf + 256, "ping", 4);
                const int64_t wr = prc == 0 ? call(64, static_cast<uint64_t>(pf[1]), static_cast<uint64_t>(buf_va + 256), 4) : -1;
                const int64_t n_ep = ctl == 0 ? call(22, static_cast<uint64_t>(epfd), static_cast<uint64_t>(buf_va + 384), 4, 50) : -1;
                EpEvX86 ev_out{};
                memcpy(&ev_out, buf + 384, sizeof(ev_out));
                memset(buf + 512, 0, 128);
                if (pf[0] >= 0) buf[512 + (pf[0] >> 3)] = static_cast<uint8_t>(1u << (pf[0] & 7));
                const abi::Le<uint64_t> ts[2] = {0, 50'000'000};
                memcpy(buf + 640, ts, sizeof(ts));
                const int64_t n_sel = pf[0] >= 0 ? call(72, static_cast<uint64_t>(pf[0] + 1), static_cast<uint64_t>(buf_va + 512), 0, 0, static_cast<uint64_t>(buf_va + 640)) : -1;
                const struct { abi::Le<uint32_t> fd; abi::Le<uint16_t> events, revents; } pfd{static_cast<uint32_t>(pf[0]), POLLIN, 0};
                memcpy(buf + 704, &pfd, sizeof(pfd));
                const int64_t n_pp = pf[0] >= 0 ? call(73, static_cast<uint64_t>(buf_va + 704), 1, static_cast<uint64_t>(buf_va + 640)) : -1;
                const int64_t rd = pf[0] >= 0 ? call(63, static_cast<uint64_t>(pf[0]), static_cast<uint64_t>(buf_va + 768), 16) : -1;
                if (epfd >= 3) (void)call(57, static_cast<uint64_t>(epfd));
                if (pf[0] >= 0) (void)call(57, static_cast<uint64_t>(pf[0]));
                if (pf[1] >= 0) (void)call(57, static_cast<uint64_t>(pf[1]));
                ok = (bad_remap == -EINVAL) && (brc == 0) && (gnrc == 0) && (sin.sin_port != 0) && (wr == 4) &&
                     (n_ep == 1) && (ev_out.ev & 1u) && (ev_out.data == 0xDEADBEEF12345678ull) &&
                     (n_sel == 1) && (n_pp == 1) && (rd == 4) && (memcmp(buf + 768, "ping", 4) == 0);
            }
        } else if (efd >= 0) {
            close(efd);
        }
        (void)unlink(elf_path.c_str());
        (void)rmdir(root);
        if (!ok) return false;
    }
    return true;
}

// x86-64-v2 regression: POPCNT, MOVBE, CRC32, CMPXCHG16B, LAHF/SAHF64, SSSE3 (PSHUFB/PALIGNR/PABSD), SSE4.1 (PMULLD/PTEST/ROUNDPS), SSE4.2 (PCMPGTQ).
bool test_x86_64_v2() {
    auto run_v2 = [](bool jit_on, uint32_t& out_pop, uint32_t& out_movbe, uint32_t& out_crc, uint32_t& out_pmul, uint32_t& out_ptest, uint32_t& out_cmpgtq, Jit::Counts& counts) -> bool {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(2u << 20, true)) return false;
        Machine machine(vm, console, pci);
        machine.translate(jit_on);
        uint8_t* const ram = vm.ram_at(0, 2u << 20);
        const uint32_t be_src = 0x12345678u;
        const int32_t va[4] = {-3, 5, -7, 11};
        const int32_t vb[4] = {4, 6, 8, 2};
        const int64_t qa[2] = {100, -50};
        const int64_t qb[2] = {50, 20};
        to_guest(ram + 0x2000, be_src);
        to_guest(ram + 0x2010, va);
        to_guest(ram + 0x2020, vb);
        to_guest(ram + 0x2030, qa);
        to_guest(ram + 0x2040, qb);
        // 32-bit flat loop (400 iters):
        //   mov ecx, 400
        // loop:
        //   mov eax, 0xA55A0F0F; popcnt ebx, eax                -> ebx = 16
        //   movbe edx, [0x2000]                                 -> edx = 0x78563412
        //   xor esi, esi; crc32 esi, edx                        -> Castagnoli CRC32
        //   movdqu xmm0, [0x2010]; pabsd xmm0, xmm0             -> {3,5,7,11}
        //   pmulld xmm0, [0x2020]; movdqu [0x2050], xmm0        -> {12,30,56,22}
        //   ptest xmm0, xmm0; setnz al; movzx edi, al           -> edi = 1 (ZF=0)
        //   movdqu xmm1, [0x2030]; pcmpgtq xmm1, [0x2040]; movdqu [0x2060], xmm1 -> {-1, 0}
        //   dec ecx; jnz loop; hlt
        static constexpr uint8_t kCodeV2[] = {
            0xB9, 0x90, 0x01, 0x00, 0x00,                         // mov ecx, 400
            // loop (offset 5):
            0xB8, 0x0F, 0x0F, 0x5A, 0xA5,                         // mov eax, 0xA55A0F0F
            0xF3, 0x0F, 0xB8, 0xD8,                               // popcnt ebx, eax
            0x0F, 0x38, 0xF0, 0x15, 0x00, 0x20, 0x00, 0x00,       // movbe edx, [0x2000]
            0x31, 0xF6,                                           // xor esi, esi
            0xF2, 0x0F, 0x38, 0xF1, 0xF2,                         // crc32 esi, edx
            0xF3, 0x0F, 0x6F, 0x05, 0x10, 0x20, 0x00, 0x00,       // movdqu xmm0, [0x2010]
            0x66, 0x0F, 0x38, 0x1E, 0xC0,                         // pabsd xmm0, xmm0
            0x66, 0x0F, 0x38, 0x40, 0x05, 0x20, 0x20, 0x00, 0x00, // pmulld xmm0, [0x2020]
            0xF3, 0x0F, 0x7F, 0x05, 0x50, 0x20, 0x00, 0x00,       // movdqu [0x2050], xmm0
            0x66, 0x0F, 0x38, 0x17, 0xC0,                         // ptest xmm0, xmm0
            0x0F, 0x95, 0xC0,                                     // setnz al
            0x0F, 0xB6, 0xF8,                                     // movzx edi, al
            0xF3, 0x0F, 0x6F, 0x0D, 0x30, 0x20, 0x00, 0x00,       // movdqu xmm1, [0x2030]
            0x66, 0x0F, 0x38, 0x37, 0x0D, 0x40, 0x20, 0x00, 0x00, // pcmpgtq xmm1, [0x2040]
            0xF3, 0x0F, 0x7F, 0x0D, 0x60, 0x20, 0x00, 0x00,       // movdqu [0x2060], xmm1
            0x49,                                                 // dec ecx
            0x75, 0xA3,                                           // jnz -93 -> offset 5
            0xF4                                                  // hlt
        };
        to_guest(ram + kCode, kCodeV2);
        abi::x86::VmRegs g{};
        g.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
        g.ds = g.es = g.ss = g.fs = g.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
        g.cr0 = hw::kCr0Pe | hw::kCr0Et;
        g.cr4 = hw::kCr4Osfxsr;
        g.rip = kCode;
        g.rsp = 0x7000;
        g.rflags = hw::kEflagsFixed;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        vm.get_regs(g);
        counts = machine.cpu(0).interpreter().jit().counts();
        out_pop = static_cast<uint32_t>(g.rbx);
        out_movbe = static_cast<uint32_t>(g.rdx);
        out_crc = static_cast<uint32_t>(g.rsi);
        out_ptest = static_cast<uint32_t>(g.rdi);
        uint32_t pm[4]{};
        uint64_t cg[2]{};
        from_guest(pm, ram + 0x2050);
        from_guest(cg, ram + 0x2060);
        out_pmul = pm[0] + pm[1] + pm[2] + pm[3];
        out_cmpgtq = (cg[0] == ~0ull && cg[1] == 0ull) ? 1u : 0u;
        return stop == Machine::Stop::kHalted;
    };
    uint32_t ip = 0, im = 0, icrc = 0, ipm = 0, ipt = 0, icg = 0;
    uint32_t jp = 0, jm = 0, jcrc = 0, jpm = 0, jpt = 0, jcg = 0;
    Jit::Counts c0{}, c1{};
    if (!run_v2(false, ip, im, icrc, ipm, ipt, icg, c0) || !run_v2(true, jp, jm, jcrc, jpm, jpt, jcg, c1)) return false;
    if (ip != 16u || im != 0x78563412u || ipm != 120u || ipt != 1u || icg != 1u || icrc == 0) return false;
    return ip == jp && im == jm && icrc == jcrc && ipm == jpm && ipt == jpt && icg == jcg && c1.translated && c1.entered;
}

// Retro + Boot regression: MPU-401 intelligent mode, GUS GF1 wavetable mix, IDE/FDC, Pflash CFI, FwCfg DMA, Snapshot roundtrip.
bool test_retro_new_hw_and_boot() {
    // 1) MPU-401 Intelligent Mode (reset -> ACK, version 0xAC -> 0xFE 0x15, rev 0xAD -> 0xFE 0x01)
    {
        MidiPort port;
        Mpu401 mpu(port);
        uint8_t v = 0xFF;
        mpu.io(0x331, false, v, 1000); // reset -> intelligent mode
        if (!mpu.intelligent()) return false;
        mpu.io(0x330, true, v, 1000);
        if (v != 0xFE) return false;
        v = 0xAC;
        mpu.io(0x331, false, v, 1000); // version
        uint8_t a1 = 0, a2 = 0;
        mpu.io(0x330, true, a1, 1000);
        mpu.io(0x330, true, a2, 1000);
        if (a1 != 0xFE || a2 != 0x15) return false;
    }
    // 2) Gravis UltraSound (GUS): DRAM poke/peek + 1 active voice mixing non-zero PCM
    {
        Vm vm;
        if (!vm.create_software(1u << 20, true)) return false;
        Dma dma(vm);
        Gus gus;
        auto wr = [&](uint16_t p, uint8_t val) { gus.io(p, false, val, dma, 1000); };
        auto rd = [&](uint16_t p) { uint8_t val = 0; gus.io(p, true, val, dma, 1000); return val; };
        wr(0x343, 0x4C); wr(0x345, 0x03); // GF1 reset + DAC enable
        // Write 64-byte ramp into GUS DRAM at address 0 via 0x43/0x44/0x347
        for (uint32_t i = 0; i < 64; ++i) {
            wr(0x343, 0x43); wr(0x344, static_cast<uint8_t>(i)); wr(0x345, 0);
            wr(0x343, 0x44); wr(0x345, 0);
            wr(0x347, static_cast<uint8_t>(60)); // constant positive 8-bit signed PCM
        }
        wr(0x343, 0x43); wr(0x344, 5); wr(0x345, 0);
        wr(0x343, 0x44); wr(0x345, 0);
        if (rd(0x347) != 60) return false;
        // Verify GF1 0x3X3 data-bus latch readback:
        // - Second Reality writes 0x01 / 0x00 to 0x343 and reads back 0x01 / 0x00
        // - MASI GUS drivers (Jazz Jackrabbit) write 0x343=0x0E, 0x345=0xCE and read back 0xCE from 0x343
        wr(0x343, 0x01); if (rd(0x343) != 0x01u) return false;
        wr(0x343, 0x00); if (rd(0x343) != 0x00u) return false;
        wr(0x343, 0x0E); wr(0x345, 0xCE); // 15 active voices -> bus latch 0xCE
        if (rd(0x343) != 0xCEu) return false;
        // Verify 0x24F=0 latches combined GF1/MIDI IRQ (bit 6) and 0x24F=5 clears IRQ latches without clobbering IRQ line
        wr(0x240, 0x4B); wr(0x24F, 0x00); wr(0x24B, 0x45); // IRQ 11 combined
        if (gus.irq_line() != 11u) return false;
        wr(0x24F, 0x05); wr(0x24B, 0x00); // clear IRQ latches only
        if (gus.irq_line() != 11u) return false;
        // Verify Timer 2 IRQ assertion and clear
        wr(0x343, 0x4C); wr(0x345, 0x07); // GF1 reset + DAC + IRQ enable
        wr(0x343, 0x47); wr(0x345, 0xFF); // Timer 2 = 1 tick (320 us)
        wr(0x343, 0x45); wr(0x345, 0x08); // Enable Timer 2 IRQ
        wr(0x248, 0x04); wr(0x249, 0x02); // Start Timer 2
        if (gus.due() == kNever) return false;
        gus.tick(gus.due());
        if (!gus.irq() || (rd(0x246) & 0x08u) == 0) return false;
        wr(0x248, 0x04); wr(0x249, 0x80); // Clear timer status/IRQ
        if (gus.irq()) return false;
        wr(0x248, 0x04); wr(0x249, 0x00); // Stop timers
        // Verify PCI INTx IRQ pool never collides with ISA SB16 (IRQ 5/7) or GUS (IRQ 11)
        for (uint32_t slot = 1; slot <= 8; ++slot) {
            const uint8_t irq = PciBus::irq_of(slot);
            if (irq == 5u || irq == 7u || irq == 11u || irq >= 16u) return false;
        }
        // Verify --sound device selector parsing (auto/none/explicit masks)
        {
            GuestSpec gs;
            if (!gs.want_virtio_sound() || gs.isa_sound_mask(false) != kSoundNone || gs.isa_sound_mask(true) != kSoundAllIsa) return false;
            if (!gs.parse_sound("none") || gs.has_sound() || gs.want_virtio_sound() || gs.isa_sound_mask(true) != kSoundNone) return false;
            if (!gs.parse_sound("gus") || gs.want_virtio_sound() || gs.isa_sound_mask(false) != kSoundGus || gs.isa_sound_mask(true) != kSoundGus) return false;
            if (!gs.parse_sound("virtio,sb16") || !gs.want_virtio_sound() || (gs.isa_sound_mask(false) & kSoundGus) != 0u || (gs.isa_sound_mask(false) & kSoundSb16) == 0u) return false;
            if (!gs.parse_sound("adlib") || gs.want_virtio_sound() || gs.isa_sound_mask(true) != kSoundAdlib) return false;
            if (!gs.parse_sound("sb16,gus") || gs.want_virtio_sound() || (gs.isa_sound_mask(false) & (kSoundSb16 | kSoundGus)) != (kSoundSb16 | kSoundGus)) return false;
            if (gs.parse_sound("bogus") || gs.parse_sound("gus,") || gs.parse_sound("")) return false;
        }
        // Verify DMA channel/flip-flop port classification helpers
        if (!Dma::is_clear_flipflop(0x0C, false) || !Dma::is_clear_flipflop(0xD8, false) || Dma::is_clear_flipflop(0x0C, true)) return false;
        if (!Dma::affects_channel(0x03, true, 1) || Dma::affects_channel(0x03, true, 5) || Dma::affects_channel(0x0C, false, 1)) return false;
        // Start voice 0 looping 0..63 with max volume
        wr(0x342, 0);
        wr(0x343, 0x0E); wr(0x345, 0xCD); // 14 active voices
        wr(0x343, 0x01); wr(0x344, 0x00); wr(0x345, 0x04); // freq = 1.0x (0x0400)
        wr(0x343, 0x02); wr(0x344, 0x00); wr(0x345, 0x00); // start hi=0
        wr(0x343, 0x03); wr(0x344, 0x00); wr(0x345, 0x00); // start lo=0
        wr(0x343, 0x04); wr(0x344, 0x00); wr(0x345, 0x00); // end hi=0
        wr(0x343, 0x05); wr(0x344, 0x00); wr(0x345, 0x80); // end lo -> ~64
        wr(0x343, 0x09); wr(0x344, 0x00); wr(0x345, 0xF0); // high volume
        wr(0x343, 0x0C); wr(0x345, 7);                     // center pan
        wr(0x343, 0x00); wr(0x345, 0x08);                  // 8-bit, forward loop, running
        if (!gus.active()) return false;
        int32_t accum[32 * 2]{};
        gus.mix(accum, 32, 44100);
        int64_t energy = 0;
        for (int32_t s : accum) energy += s < 0 ? -s : s;
        if (energy == 0) return false;
    }
    // 3) IDE IDENTIFY + FDC VERSION + Pflash CFI + FwCfg + Snapshot roundtrip
    {
        char tmp_tpl[] = "/tmp/vrtl_hw_XXXXXX";
        char* const dir = mkdtemp(tmp_tpl);
        if (!dir) return false;
        const std::string disk_p = std::string(dir) + "/hd.img";
        const std::string rom_p = std::string(dir) + "/ovmf.bin";
        const std::string snap_p = std::string(dir) + "/vm.snap";
        bool ok = false;
        const int dfd = open(disk_p.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
        const int rfd = open(rom_p.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
        if (dfd >= 0 && rfd >= 0) {
            std::vector<uint8_t> sec(4096, 0x5A);
            sec[510] = 0x55, sec[511] = 0xAA;
            const bool wrote = write(dfd, sec.data(), sec.size()) == 4096 && write(rfd, sec.data(), sec.size()) == 4096;
            close(rfd);
            if (wrote) {
                // IDE IDENTIFY (0xEC) + READ SECTOR 0 (0x20)
                Ide ide;
                ide.attach_disk(0, dfd, 4096, false, false);
                uint32_t v = 0xE0;
                ide.io(0x1F6, false, 1, v);
                v = 0xEC;
                ide.io(0x1F7, false, 1, v);
                uint32_t id0 = 0;
                ide.io(0x1F0, true, 2, id0);
                // Drain remaining 255 words of IDENTIFY
                for (int i = 1; i < 256; ++i) ide.io(0x1F0, true, 2, v);
                // Read LBA 0
                v = 1; ide.io(0x1F2, false, 1, v);
                v = 0; ide.io(0x1F3, false, 1, v); ide.io(0x1F4, false, 1, v); ide.io(0x1F5, false, 1, v);
                v = 0x20; ide.io(0x1F7, false, 1, v);
                uint16_t words[256]{};
                for (int i = 0; i < 256; ++i) { ide.io(0x1F0, true, 2, v); words[i] = static_cast<uint16_t>(v); }
                const bool ide_ok = (id0 == 0x0040u) && (words[255] == 0xAA55u);

                // FDC VERSION (0x10 -> 0x90)
                Fdc fdc;
                Vm vm;
                const bool vm_ok = vm.create_software(2u << 20, true);
                Dma dma(vm);
                uint8_t fv = 0x10;
                fdc.io(0x3F5, false, fv, dma);
                fdc.io(0x3F5, true, fv, dma);
                const bool fdc_ok = (fv == 0x90u);

                // Pflash CFI Query (0x98 -> 'Q','R','Y')
                Pflash pf;
                const bool pf_load = pf.load(rom_p.c_str(), true);
                pf.write(pf.base(), 1, 0x98);
                const bool pf_ok = pf_load && pf.read(pf.base() + 0x20, 1) == 'Q' && pf.read(pf.base() + 0x22, 1) == 'R' && pf.read(pf.base() + 0x24, 1) == 'Y';

                // FwCfg signature ("QEMU")
                FwCfg fw;
                fw.init(vm, 2);
                uint32_t sel = 0;
                fw.io(FwCfg::kPortSel, false, 2, sel, vm);
                char sig[4]{};
                for (int i = 0; i < 4; ++i) { uint32_t ch = 0; fw.io(FwCfg::kPortData, true, 1, ch, vm); sig[i] = static_cast<char>(ch); }
                const bool fw_ok = memcmp(sig, "QEMU", 4) == 0;

                // Snapshot save + load roundtrip
                Console console;
                PciBus pci;
                Machine machine(vm, console, pci);
                abi::x86::VmRegs r0{}, r1{};
                r0.rax = 0x1122334455667788ull, r0.rip = 0x1234;
                vm.set_regs(r0);
                vm.put(0x3000u, uint32_t{0xDEADBEEFu});
                bool snap_ok = false;
                if (save_snapshot(machine, snap_p.c_str())) {
                    vm.put(0x3000u, uint32_t{0});
                    r1.rax = 0;
                    vm.set_regs(r1);
                    if (load_snapshot(machine, snap_p.c_str())) {
                        vm.get_regs(r1);
                        snap_ok = (r1.rax == r0.rax && r1.rip == r0.rip && vm.get<uint32_t>(0x3000u) == 0xDEADBEEFu);
                    }
                }
                ok = vm_ok && ide_ok && fdc_ok && pf_ok && fw_ok && snap_ok;
            }
            close(dfd);
        } else {
            if (dfd >= 0) close(dfd);
            if (rfd >= 0) close(rfd);
        }
        (void)unlink(disk_p.c_str());
        (void)unlink(rom_p.c_str());
        (void)unlink(snap_p.c_str());
        (void)rmdir(dir);
        if (!ok) return false;
    }
    return true;
}

bool test_round7_regressions() {
    // 1. JIT fused UCOMISS + JB on promoted scalar float XMM regs (_xmm_ss_mask),
    //    try_fold_branch with identical SSA GPR write on both arms, and ROL r, CL with live CF.
    {
        Program p = Generator(91).make(0);
        p.code.clear();
        const float init_a = 1.0f, step_b = 1.5f, lim_c = 25.0f;
        to_guest(p.data.data() + 0, init_a);
        to_guest(p.data.data() + 4, step_b);
        to_guest(p.data.data() + 8, lim_c);
        auto& c = p.code;
        auto emit = [&](std::initializer_list<uint8_t> b) { c.insert(c.end(), b); };
        auto u32 = [&](uint32_t v) { c.push_back(v & 0xFF); c.push_back((v >> 8) & 0xFF); c.push_back((v >> 16) & 0xFF); c.push_back((v >> 24) & 0xFF); };
        // mov esi, kData; movss xmm0,[esi]; movss xmm1,[esi+4]; movss xmm2,[esi+8]; xor eax,eax
        emit({0xBE}); u32(kData);
        emit({0xF3, 0x0F, 0x10, 0x06});             // movss xmm0, [esi]
        emit({0xF3, 0x0F, 0x10, 0x4E, 0x04});       // movss xmm1, [esi+4]
        emit({0xF3, 0x0F, 0x10, 0x56, 0x08});       // movss xmm2, [esi+8]
        emit({0x31, 0xC0});                         // xor eax, eax
        // loop1: addss xmm0, xmm1; inc eax; ucomiss xmm0, xmm2; jb loop1
        const size_t l1 = c.size();
        emit({0xF3, 0x0F, 0x58, 0xC1});             // addss xmm0, xmm1
        emit({0x40});                               // inc eax
        emit({0x0F, 0x2E, 0xC2});                   // ucomiss xmm0, xmm2
        emit({0x72, static_cast<uint8_t>(static_cast<int8_t>(l1 - (c.size() + 2)))});
        emit({0xF3, 0x0F, 0x11, 0x46, 0x10});       // movss [esi+16], xmm0

        // Diamond with identical SSA GPR write (mov ecx, ebx) on both arms + ROL r, CL with live CF
        emit({0xBB}); u32(0x13579BDFu);             // mov ebx, 0x13579BDF
        emit({0xB9}); u32(0x00000003u);             // mov ecx, 3 (cl = 3)
        emit({0xBA}); u32(0x00000000u);             // mov edx, 0
        emit({0xBF}); u32(0x00000020u);             // mov edi, 32
        const size_t l2 = c.size();
        emit({0xF7, 0xC7}); u32(1u);                // test edi, 1
        emit({0x74, 0x07});                         // jz else_arm (skip 7 bytes: mov ebp,ebx [2] + add edx,1 [3] + jmp +5 [2])
        emit({0x89, 0xDD});                         // mov ebp, ebx
        emit({0x83, 0xC2, 0x01});                   // add edx, 1
        emit({0xEB, 0x05});                         // jmp join (skip 5 bytes)
        emit({0x89, 0xDD});                         // mov ebp, ebx
        emit({0x83, 0xEA, 0x01});                   // sub edx, 1
        emit({0x01, 0xEA});                         // add edx, ebp
        emit({0xD3, 0xC3});                         // rol ebx, cl (CF live into adc!)
        emit({0x83, 0xD2, 0x00});                   // adc edx, 0
        emit({0x4F});                               // dec edi
        emit({0x75, static_cast<uint8_t>(static_cast<int8_t>(l2 - (c.size() + 2)))});
        emit({0xF4});                               // hlt

        Bench bench;
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        if (!a.ended || !b.ended || !same(p, a, b) || !b.jit.translated || !b.jit.entered) return false;
        // Verify loop1 actually ran 16 iterations (1.0 + 16*1.5 = 25.0) and ebp == ebx
        if (a.regs.rax != 16u || b.regs.rax != 16u) return false;
    }

    // 2. Vm::hide partial split of a 3-page shown region
    {
        Vm vm;
        if (!vm.create_software(1u << 20)) return false;
        Vm::Memory m{};
        if (!vm.create_memory(3u * 4096u, m)) return false;
        memset(m.host, 0xAA, 3u * 4096u);
        vm.put(0x20000u, uint32_t{0x11111111u});
        vm.put(0x21000u, uint32_t{0x22222222u});
        vm.put(0x22000u, uint32_t{0x33333333u});
        if (!vm.show(0x20000u, 3u * 4096u, m, 0, false)) return false;
        if (vm.get<uint32_t>(0x20000u) != 0xAAAAAAAAu || vm.get<uint32_t>(0x21000u) != 0xAAAAAAAAu || vm.get<uint32_t>(0x22000u) != 0xAAAAAAAAu) return false;
        if (!vm.unmap(0x21000u, 4096u)) return false;
        // Page 0 and page 2 must still see shown memory (0xAAAAAAAA), middle page restored to RAM (0x22222222)
        if (vm.get<uint32_t>(0x20000u) != 0xAAAAAAAAu || vm.get<uint32_t>(0x21000u) != 0x22222222u || vm.get<uint32_t>(0x22000u) != 0xAAAAAAAAu) return false;
        if (!vm.is_readonly_shown(0x20000u, 4096u) || vm.is_readonly_shown(0x21000u, 4096u) || !vm.is_readonly_shown(0x22000u, 4096u)) return false;
    }

    // 3. HighMemory::allocate_at & owns cross-owner check
    {
        Vm vm;
        if (!vm.create_software(4u << 20)) return false;
        HighMemory hm(vm);
        const uint32_t a = hm.allocate(0x10000u, HighMemory::kXms);
        const uint32_t b = hm.allocate_at(0x200000u, 0x20000u, HighMemory::kDpmi);
        if (!a || b != 0x200000u) return false;
        if (!hm.owns(a, HighMemory::kXms) || hm.owns(a, HighMemory::kDpmi)) return false;
        if (!hm.owns(b, HighMemory::kDpmi) || hm.owns(b, HighMemory::kXms)) return false;
        if (hm.allocate_at(0x210000u, 0x10000u, HighMemory::kDpmi) != 0u) return false; // overlaps b
    }

    return true;
}

bool test_round8_regressions() {
    // 1. JIT try_fold_branch live-flags preservation (cmp; je .skip; mov; .skip: jl),
    //    UCOMISD + JE/JNE fusion, CVTSD2SS/CVTSS2SD in XMM slots, FLDCW hoisted-base cache, and ARPL in 32-bit PM.
    {
        Program p = Generator(92).make(0);
        p.code.clear();
        const double d_val = 2.25, d_lim = 10.25, d_step = 1.0;
        const uint16_t cw_trunc = 0x0F7Fu;
        to_guest(p.data.data() + 0, d_val);
        to_guest(p.data.data() + 8, d_lim);
        to_guest(p.data.data() + 16, d_step);
        to_guest(p.data.data() + 24, cw_trunc);
        auto& c = p.code;
        auto emit = [&](std::initializer_list<uint8_t> b) { c.insert(c.end(), b); };
        auto u32 = [&](uint32_t v) { c.push_back(v & 0xFF); c.push_back((v >> 8) & 0xFF); c.push_back((v >> 16) & 0xFF); c.push_back((v >> 24) & 0xFF); };

        // Part A: try_fold_branch with flags LIVE across folded skip-branch (cmp; je +5; mov edx, 99; jl .neg)
        emit({0xB8}); u32(0xFFFFFFF0u);             // mov eax, -16
        emit({0xBB}); u32(0u);                      // mov ebx, 0
        emit({0x31, 0xD2});                         // xor edx, edx
        emit({0x31, 0xF6});                         // xor esi, esi
        emit({0x31, 0xFF});                         // xor edi, edi
        emit({0xB9}); u32(32u);                     // mov ecx, 32
        const size_t l1 = c.size();
        emit({0x39, 0xD8});                         // cmp eax, ebx
        emit({0x74, 0x05});                         // je .skip (skip mov edx, 99 [5 bytes])
        emit({0xBA}); u32(99u);                     // mov edx, 99 (does NOT touch flags!)
        // .skip: flags from cmp eax, ebx MUST still be live for jl!
        emit({0x7C, 0x05});                         // jl .neg (skip add esi, 1 [3] + jmp +3 [2])
        emit({0x83, 0xC6, 0x01});                   // add esi, 1
        emit({0xEB, 0x03});                         // jmp .next
        // .neg:
        emit({0x83, 0xC7, 0x01});                   // add edi, 1
        // .next:
        emit({0x40});                               // inc eax
        emit({0x49});                               // dec ecx
        emit({0x75, static_cast<uint8_t>(static_cast<int8_t>(l1 - (c.size() + 2)))});

        // Part B: CVTSD2SS / CVTSS2SD + UCOMISD + JNE fusion + FLDCW hoisted-base cache
        emit({0xBD}); u32(kData);                   // mov ebp, kData
        emit({0xF2, 0x0F, 0x10, 0x45, 0x00});       // movsd xmm0, [ebp+0]
        emit({0xF2, 0x0F, 0x10, 0x4D, 0x08});       // movsd xmm1, [ebp+8]
        emit({0xF2, 0x0F, 0x10, 0x55, 0x10});       // movsd xmm2, [ebp+16]
        emit({0x31, 0xC0});                         // xor eax, eax
        const size_t l2 = c.size();
        emit({0xF2, 0x0F, 0x5A, 0xC0});             // cvtsd2ss xmm0, xmm0
        emit({0xF3, 0x0F, 0x5A, 0xC0});             // cvtss2sd xmm0, xmm0
        emit({0xF2, 0x0F, 0x58, 0xC2});             // addsd xmm0, xmm2
        emit({0xF2, 0x0F, 0x11, 0x45, 0x20});       // movsd [ebp+32], xmm0
        emit({0xD9, 0x6D, 0x18});                   // fldcw [ebp+24]
        emit({0xDD, 0x45, 0x20});                   // fld qword [ebp+32]
        emit({0xDB, 0x5D, 0x28});                   // fistp dword [ebp+40]
        emit({0x03, 0x45, 0x28});                   // add eax, [ebp+40]
        emit({0x66, 0x0F, 0x2E, 0xC1});             // ucomisd xmm0, xmm1
        emit({0x75, static_cast<uint8_t>(static_cast<int8_t>(l2 - (c.size() + 2)))});

        // Part C: ARPL in 32-bit protected mode
        emit({0x66, 0xBB, 0x13, 0x00});             // mov bx, 0x0013
        emit({0x66, 0xBA, 0x10, 0x00});             // mov dx, 0x0010
        emit({0x63, 0xDA});                         // arpl dx, bx -> dx=0x0013, ZF=1
        emit({0x0F, 0x94, 0xC1});                   // setz cl
        emit({0x63, 0xDA});                         // arpl dx, bx -> dx=0x0013, ZF=0
        emit({0x0F, 0x95, 0xC5});                   // setnz ch
        emit({0xF4});                               // hlt

        SoftBench bench;
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        if (!a.ended || !b.ended || !same(p, a, b) || !b.jit.translated || !b.jit.entered) return false;
        // 16 negative iterations (-16..-1) -> edi == 16; 16 non-negative (0..15) -> esi == 16
        if (a.regs.rdi != 16u || a.regs.rsi != 16u) return false;
        // ARPL: dx == 0x0013, cl == 1, ch == 1
        if ((a.regs.rdx & 0xFFFFu) != 0x0013u || (a.regs.rcx & 0xFFFFu) != 0x0101u) return false;
    }

    // 2. 16-bit real mode DS base hoisting
    {
        Program p = Generator(93).make(2);
        p.code.clear();
        for (uint32_t i = 0; i < 16; ++i) {
            const uint16_t v = static_cast<uint16_t>(i * 3u + 1u);
            to_guest(p.data.data() + i * 2u, v);
        }
        auto& c = p.code;
        auto emit = [&](std::initializer_list<uint8_t> b) { c.insert(c.end(), b); };
        emit({0x31, 0xC0});                         // xor ax, ax
        emit({0xB9, 0x20, 0x00});                   // mov cx, 32
        const size_t l = c.size();
        emit({0xBB, 0x00, 0x00});                   // mov bx, 0
        emit({0x03, 0x07});                         // add ax, [bx]
        emit({0x03, 0x47, 0x02});                   // add ax, [bx+2]
        emit({0x03, 0x47, 0x04});                   // add ax, [bx+4]
        emit({0x03, 0x47, 0x06});                   // add ax, [bx+6]
        emit({0x89, 0x47, 0x10});                   // mov [bx+16], ax
        emit({0x49});                               // dec cx
        emit({0x75, static_cast<uint8_t>(static_cast<int8_t>(l - (c.size() + 2)))});
        emit({0xF4});                               // hlt
        Bench bench;
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        if (!a.ended || !b.ended || !same(p, a, b) || !b.jit.translated || !b.jit.entered) return false;
    }

    // 3. 64-bit REPNE SCASQ fast path
    if constexpr (sizeof(uintptr_t) == 8) {
        Program p = Generator(94).make(3);
        p.code.clear();
        for (uint64_t i = 0; i < 16; ++i) {
            const uint64_t v = (i == 11) ? 0xCAFEBABE12345678ull : (i + 1ull);
            to_guest(p.data.data() + i * 8u, v);
        }
        auto& c = p.code;
        auto emit = [&](std::initializer_list<uint8_t> b) { c.insert(c.end(), b); };
        auto u64 = [&](uint64_t v) { for (int i = 0; i < 8; ++i) c.push_back(static_cast<uint8_t>(v >> (i * 8))); };
        emit({0x48, 0xB8}); u64(0xCAFEBABE12345678ull); // mov rax, sentinel
        emit({0x48, 0xBF}); u64(kData);                 // mov rdi, kData
        emit({0x48, 0xC7, 0xC1, 0x10, 0x00, 0x00, 0x00}); // mov rcx, 16
        emit({0xFC});                                   // cld
        emit({0xF2, 0x48, 0xAF});                       // repne scasq
        emit({0xF4});                                   // hlt
        Bench bench;
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        if (!a.ended || !b.ended || !same(p, a, b)) return false;
        if (a.regs.rcx != 4u || a.regs.rdi != kData + 12u * 8u) return false;
    }

    // 4. Mouse INT 33h AX=0005h returns current button state in AX and press count in BX
    {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(1u << 20, true)) return false;
        Machine machine(vm, console, pci);
        Mouse mouse(vm);
        mouse.install();
        abi::x86::VmRegs g{};
        g.rax = 0x0000;
        mouse.call(machine, g);
        mouse.moved(machine, 100, 50, 640, 200, 1u); // left button pressed
        g.rax = 0x0005, g.rbx = 0;
        mouse.call(machine, g);
        if ((g.rax & 0xFFFFu) != 1u || (g.rbx & 0xFFFFu) != 1u) return false;
    }

    return true;
}

bool test_pm16_and_dpmi_msdos() {
    // 1. 16-bit PM: LTR marks 286 TSS busy (0x81->0x83), LAR/LSL/VERR succeed on P=0 descriptor,
    //    Ring-3 INT uses 286 TSS SP0/SS0 at +2/+4, and Ring-3 HLT raises #GP(0) at HLT's own IP.
    {
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(1u << 20, false)) return false;
        Machine machine(vm, console, pci);
        machine.translate(false);

        auto desc = [](uint32_t base, uint32_t limit, uint8_t access, uint8_t flags = 0) -> uint64_t {
            return (limit & 0xFFFFu) | (uint64_t{base & 0xFFFFFFu} << 16) | (uint64_t{access} << 40) |
                   (uint64_t{(limit >> 16) & 0xFu} << 48) | (uint64_t{flags & 0xFu} << 52) | (uint64_t{base >> 24} << 56);
        };
        auto gate16 = [](uint16_t sel, uint16_t off, uint8_t access) -> uint64_t {
            return uint64_t{off} | (uint64_t{sel} << 16) | (uint64_t{access} << 40);
        };
        constexpr uint32_t kGdt = 0x1000, kIdt = 0x1100, kTss = 0x1200, kCode0 = 0x2000, kCode3 = 0x3000, kData = 0x4000;
        vm.put<uint64_t>(kGdt + 0x08, desc(kCode0, 0xFFFF, 0x9A)); // 0x08: ring0 code16
        vm.put<uint64_t>(kGdt + 0x10, desc(kData,  0xFFFF, 0x92)); // 0x10: ring0 data/stack16
        vm.put<uint64_t>(kGdt + 0x18, desc(kCode3, 0xFFFF, 0xFA)); // 0x1B: ring3 code16
        vm.put<uint64_t>(kGdt + 0x20, desc(kData,  0xFFFF, 0xF2)); // 0x23: ring3 data/stack16
        vm.put<uint64_t>(kGdt + 0x28, desc(kTss,   0x002B, 0x81)); // 0x28: 286 available TSS
        vm.put<uint64_t>(kGdt + 0x30, desc(kData,  0x0123, 0x72)); // 0x33: P=0 DPL=3 data16

        // 286 TSS: SP0 at +2 = 0x0800, SS0 at +4 = 0x0010
        vm.put<uint16_t>(kTss + 2, 0x0800);
        vm.put<uint16_t>(kTss + 4, 0x0010);

        // IDT: vec 0x0D (#GP -> 0008:0080), vec 0x31 (INT 31h DPL=3 -> 0008:0040)
        vm.put<uint64_t>(kIdt + 0x0D * 8u, gate16(0x0008, 0x0080, 0x87)); // 16-bit trap gate
        vm.put<uint64_t>(kIdt + 0x31 * 8u, gate16(0x0008, 0x0040, 0xE7)); // 16-bit trap gate, DPL=3

        // Ring-0 entry (0008:0000): LTR 0x28, push Ring-3 IRET frame (SS=0x23, SP=0x0400, FLAGS=0x3002, CS=0x1B, IP=0), IRET
        static constexpr uint8_t r0_entry[] = {
            0xB8, 0x28, 0x00, 0x0F, 0x00, 0xD8, // mov ax, 0x28; ltr ax
            0x6A, 0x23,                         // push 0x0023 (ring3 SS)
            0x68, 0x00, 0x04,                   // push 0x0400 (ring3 SP)
            0x68, 0x02, 0x30,                   // push 0x3002 (FLAGS, IOPL=3)
            0x6A, 0x1B,                         // push 0x001B (ring3 CS)
            0x6A, 0x00,                         // push 0x0000 (ring3 IP)
            0xCF,                               // iret -> ring 3
        };
        // Ring-0 INT 31h handler (0008:0040): mov bx, 0x0010; mov ds, bx; mov [0], ax; inc word [2]; iret
        static constexpr uint8_t r0_int31[] = {
            0xBB, 0x10, 0x00, 0x8E, 0xDB,       // mov bx, 0x10; mov ds, bx
            0xA3, 0x00, 0x00,                   // mov [0], ax
            0xFF, 0x06, 0x02, 0x00,             // inc word [2]
            0xCF,                               // iret
        };
        // Ring-0 #GP handler (0008:0080): pop err -> [4], pop ip -> [6], pop cs -> [8], hlt (ring 0)
        static constexpr uint8_t r0_gp[] = {
            0xBB, 0x10, 0x00, 0x8E, 0xDB,       // mov bx, 0x10; mov ds, bx
            0x58, 0xA3, 0x04, 0x00,             // pop ax (err); mov [4], ax
            0x58, 0xA3, 0x06, 0x00,             // pop ax (ip);  mov [6], ax
            0x58, 0xA3, 0x08, 0x00,             // pop ax (cs);  mov [8], ax
            0xF4,                               // hlt (ring 0)
        };
        // Ring-3 code (001B:0000): test LAR/LSL/VERR on P=0 selector 0x33, INT 31h, then HLT (at offset 0x1F)
        static constexpr uint8_t r3_code[] = {
            0xB9, 0x33, 0x00,                   // 00: mov cx, 0x33 (P=0 data16)
            0x31, 0xC0,                         // 03: xor ax, ax
            0x0F, 0x02, 0xD1,                   // 05: lar dx, cx -> DX=0x7200, ZF=1
            0x75, 0x14,                         // 08: jnz fail (0x1E)
            0x81, 0xFA, 0x00, 0x72,             // 0A: cmp dx, 0x7200
            0x75, 0x0E,                         // 0E: jne fail
            0x0F, 0x03, 0xD1,                   // 10: lsl dx, cx -> DX=0x0123, ZF=1
            0x75, 0x09,                         // 13: jnz fail
            0x81, 0xFA, 0x23, 0x01,             // 15: cmp dx, 0x0123
            0x75, 0x03,                         // 19: jne fail
            0x0F, 0x00, 0xE1,                   // 1B: verr cx -> ZF=1
            0x75, 0x03,                         // 1E: jnz +3 (skip ok)
            0xB8, 0xA5, 0x5A,                   // 20: mov ax, 0x5AA5
            0xCD, 0x31,                         // 23: int 0x31
            0xF4,                               // 25: hlt (ring 3 -> #GP(0) with IP=0x0025!)
        };
        vm.copy_to(kCode0, r0_entry, sizeof(r0_entry));
        vm.copy_to(kCode0 + 0x40, r0_int31, sizeof(r0_int31));
        vm.copy_to(kCode0 + 0x80, r0_gp, sizeof(r0_gp));
        vm.copy_to(kCode3, r3_code, sizeof(r3_code));

        abi::x86::VmRegs g{};
        g.cr0 = hw::kCr0Pe;
        g.rflags = hw::kEflagsFixed;
        g.gdtr = {0, 0, 0x3F, kGdt};
        g.idtr = {0, 0, 0x2FF, kIdt};
        g.cs = {0x0008, hw::kSegCode16, 0xFFFF, kCode0};
        g.ss = g.ds = g.es = {0x0010, hw::kSegData16, 0xFFFF, kData};
        g.rsp = 0x0900;
        g.rip = 0;
        vm.set_regs(g);
        const Machine::Stop stop = machine.run();
        if (stop != Machine::Stop::kHalted) return false;
        // LTR marked TSS descriptor busy (0x81 -> 0x83)
        if (((vm.get<uint64_t>(kGdt + 0x28) >> 40) & 0xFFu) != 0x83u) return false;
        // LAR/LSL/VERR passed and INT 31h switched stacks via 286 TSS
        if (vm.get<uint16_t>(kData + 0) != 0x5AA5u || vm.get<uint16_t>(kData + 2) != 1u) return false;
        // Ring-3 HLT trapped with #GP(0) at IP=0x0025, CS=0x001B
        if (vm.get<uint16_t>(kData + 4) != 0u || vm.get<uint16_t>(kData + 6) != 0x0025u || vm.get<uint16_t>(kData + 8) != 0x001Bu) return false;
    }

    // 2. DOS kRootPsp + INT 21h/5D06h + DPMI INT 2Fh/168Ah "MS-DOS" + PM INT 21h (51h/1Ah/2Fh/5D06h) + P=0 LDT LAR
    {
        char path[] = "/tmp/vrtl_dpmi_msdos_XXXXXX";
        const int fd = mkstemp(path);
        if (fd < 0) return false;
        // Tiny .COM at CS:0100h:
        //  - Check PSP[0x16] != self && parent->PSP[0x16] == parent
        //  - Check RM INT 21h/5D06h (CF=0)
        //  - Enter 16-bit DPMI (INT 2Fh/1687h), query INT 2Fh/168Ah "MS-DOS" (AL=0)
        //  - Check PM INT 21h/51h (BX == ES PSP sel), 1Ah/2Fh DTA, 5D06h (CF=0)
        //  - Allocate 1 LDT selector, set access=0x72 (P=0), check LAR -> ZF=1 & DX=0x7200
        //  - Exit via INT 21h/4C00h (or 4C01h..4C09h on failure)
        static constexpr uint8_t com[] = {
            // 0100: check kRootPsp chain
            0x8C, 0xD8,                         // mov ax, ds (self PSP)
            0x8B, 0x1E, 0x16, 0x00,             // mov bx, [0x16] (parent)
            0x39, 0xC3,                         // cmp bx, ax
            0x74, 0x7A,                         // je fail1 (0x0184)
            0x8E, 0xC3,                         // mov es, bx
            0x26, 0x39, 0x1E, 0x16, 0x00,       // cmp es:[0x16], bx
            0x75, 0x71,                         // jne fail1 (0x0184)
            // 0113: RM INT 21h / 5D06h
            0x1E,                               // push ds
            0xB8, 0x06, 0x5D, 0xCD, 0x21,       // mov ax, 5D06h; int 21h
            0x1F,                               // pop ds
            0x72, 0x68,                         // jc fail1 (0x0184)
            // 011C: INT 2Fh / 1687h (DPMI check + enter 16-bit)
            0xB8, 0x87, 0x16, 0xCD, 0x2F,       // mov ax, 1687h; int 2Fh
            0x09, 0xC0, 0x75, 0x5F,             // or ax, ax; jnz fail1 (0x0184)
            0x89, 0x3E, 0x90, 0x01,             // mov [0x190], di
            0x8C, 0x06, 0x92, 0x01,             // mov [0x192], es
            0x8C, 0xD8, 0x05, 0x00, 0x10,       // mov ax, ds; add ax, 0x1000 (room for host private area)
            0x8E, 0xC0,                         // mov es, ax
            0x31, 0xC0,                         // xor ax, ax (16-bit client)
            0xFF, 0x1E, 0x90, 0x01,             // call far [0x190]
            0x72, 0x48,                         // jc fail1 (0x0184)
            // 013C: PM INT 2Fh / 168Ah "MS-DOS" (string at 0x194)
            0x06,                               // push es (save PSP sel)
            0xB8, 0x8A, 0x16,                   // mov ax, 168Ah
            0xBE, 0x94, 0x01,                   // mov si, 0x0194 ("MS-DOS")
            0xCD, 0x2F,                         // int 2Fh
            0x07,                               // pop es
            0x3C, 0x00, 0x75, 0x3A,             // cmp al, 0; jne fail1 (0x0184)
            // 014A: PM INT 21h / 51h -> BX == ES (PSP sel)
            0xB4, 0x51, 0xCD, 0x21,             // mov ah, 51h; int 21h
            0x8C, 0xC0, 0x39, 0xC3, 0x75, 0x30, // mov ax, es; cmp bx, ax; jne fail1
            // 0154: PM INT 21h / 1Ah + 2Fh (DTA round-trip)
            0xBA, 0x34, 0x12, 0xB4, 0x1A, 0xCD, 0x21, // mov dx, 1234h; mov ah, 1Ah; int 21h
            0xB4, 0x2F, 0xCD, 0x21,             // mov ah, 2Fh; int 21h
            0x81, 0xFB, 0x34, 0x12, 0x75, 0x1F, // cmp bx, 1234h; jne fail1
            // 0165: Allocate LDT selector, set access=0x72 (P=0), check LAR
            0x31, 0xC0, 0xB9, 0x01, 0x00, 0xCD, 0x31, // ax=0, cx=1, int 31h
            0x72, 0x16,                         // jc fail1
            0x89, 0xC3,                         // mov bx, ax
            0xB8, 0x09, 0x00, 0xB9, 0x72, 0x00, 0xCD, 0x31, // set rights 0x0072 (P=0)
            0x72, 0x0A,                         // jc fail1
            0x0F, 0x02, 0xD3,                   // lar dx, bx
            0x75, 0x05,                         // jnz fail1
            0xB8, 0x00, 0x4C, 0xCD, 0x21,       // mov ax, 4C00h; int 21h (PASS!)
            // 0184: fail1
            0xB8, 0x01, 0x4C, 0xCD, 0x21,       // mov ax, 4C01h; int 21h
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,    // pad 0189..0193
            'M', 'S', '-', 'D', 'O', 'S', 0,    // 0194: "MS-DOS\0"
        };
        const bool wrote = write(fd, com, sizeof(com)) == static_cast<ssize_t>(sizeof(com));
        close(fd);
        if (!wrote) return unlink(path), false;
        Vm vm;
        Console console;
        PciBus pci;
        if (!vm.create_software(4u << 20, true)) return unlink(path), false;
        Dos dos(vm, console);
        Machine machine(vm, console, pci, &dos);
        machine.translate(true);
        dos.set_ems(0);
        dos.set_dpmi(1);
        const bool started = dos.start(machine, path, 0, nullptr);
        unlink(path);
        if (!started) return false;
        const Machine::Stop stop = machine.run();
        if (stop != Machine::Stop::kPowerOff || dos.exit_code() != 0) return false;
    }

    return true;
}

bool test_round9_regressions() {
    // 1. FFREEP ST(0) (0xDF C0): frees ST(0) and increments TOP without raising IE/SF stack underflow.
    {
        SoftBench soft;
        Program p = Generator(1).make(0);
        // Loop 8x so both interpreter and JIT exercise FFREEP ST(0).
        p.code = {
            0xB9, 0x08, 0x00, 0x00, 0x00, // mov ecx, 8
            0xDB, 0xE3,                   // .loop: fninit
            0xD9, 0xE8,                   // fld1
            0xD9, 0xE8,                   // fld1
            0xDF, 0xC0,                   // ffreep st(0)
            0xDF, 0xE0,                   // fnstsw ax
            0x49, 0x75, 0xF3,             // dec ecx; jnz .loop
            0xF4,                         // hlt
        };
        const Result a = soft.run(p, 0), b = soft.run(p, 4);
        if (!a.ended || !b.ended) return false;
        const uint16_t sw_a = static_cast<uint16_t>(a.regs.rax), sw_b = static_cast<uint16_t>(b.regs.rax);
        // IE (bit 0) and SF (bit 6) must be 0; TOP (bits 13..11) must be 7 (one item remaining on stack).
        if ((sw_a & 0x41u) != 0u || ((sw_a >> 11) & 7u) != 7u || sw_a != sw_b) return false;
    }

    // 2. Flat 32-bit PM CS: CS-relative read succeeds while CS-relative write faults #GP(0) in both interp and JIT.
    {
        auto run_case = [](bool use_jit) -> bool {
            Vm vm;
            Console console;
            PciBus pci;
            if (!vm.create_software(4u << 20, true)) return false;
            Machine machine(vm, console, pci, nullptr);
            machine.translate(use_jit);
            constexpr uint32_t kGdt = 0x2000, kIdt = 0x3000, kCode = 0x4000, kGpHandler = 0x4200, kData = 0x5000;
            // GDT: 0x08 = flat 32-bit readable code (base 0, lim 4G), 0x10 = flat 32-bit rw data (base 0, lim 4G)
            vm.put(kGdt + 0x08, 0x00CF9A000000FFFFull);
            vm.put(kGdt + 0x10, 0x00CF92000000FFFFull);
            // IDT[13] (#GP): 32-bit interrupt gate -> 0x08:kGpHandler
            const uint64_t gp_gate = (uint64_t{kGpHandler} & 0xFFFFu) | (0x0008ull << 16) | (0x8E00ull << 32) |
                                     ((uint64_t{kGpHandler} & 0xFFFF0000ull) << 32);
            vm.put(kIdt + 13u * 8u, gp_gate);
            vm.put(kData, 0x11223344u);
            // Loop 8 times reading cs:[kData] into ebx (warms up flat-CS JIT), then attempt `mov cs:[kData], eax` -> #GP(0)
            static constexpr uint8_t code[] = {
                0xB9, 0x08, 0x00, 0x00, 0x00,             // mov ecx, 8
                0x2E, 0x8B, 0x1D, 0x00, 0x50, 0x00, 0x00, // .loop: mov ebx, cs:[0x5000]
                0x49, 0x75, 0xF6,                         // dec ecx; jnz .loop
                0xB8, 0xAA, 0xBB, 0xCC, 0xDD,             // mov eax, 0xDDCCBBAA
                0x2E, 0x89, 0x05, 0x00, 0x50, 0x00, 0x00, // mov cs:[0x5000], eax -> #GP(0)!
                0xF4,                                     // hlt (must not be reached with unmodified marker)
            };
            // #GP handler: pop err -> [0x5004], set [0x5008]=0xCAFEBABE, hlt
            static constexpr uint8_t gp[] = {
                0x58,                                     // pop eax (error code)
                0xA3, 0x04, 0x50, 0x00, 0x00,             // mov [0x5004], eax
                0xC7, 0x05, 0x08, 0x50, 0x00, 0x00, 0xBE, 0xBA, 0xFE, 0xCA, // mov dword [0x5008], 0xCAFEBABE
                0xF4,                                     // hlt
            };
            vm.copy_to(kCode, code, sizeof(code));
            vm.copy_to(kGpHandler, gp, sizeof(gp));
            abi::x86::VmRegs g{};
            g.cr0 = hw::kCr0Pe;
            g.rflags = hw::kEflagsFixed;
            g.gdtr = {0, 0, 0x17, kGdt};
            g.idtr = {0, 0, 0xFF, kIdt};
            g.cs = {0x0008, hw::kSegCode32, 0xFFFFFFFFu, 0};
            g.ss = g.ds = g.es = g.fs = g.gs = {0x0010, hw::kSegData32, 0xFFFFFFFFu, 0};
            g.rsp = 0x7000;
            g.rip = kCode;
            vm.set_regs(g);
            if (machine.run() != Machine::Stop::kHalted) return false;
            vm.get_regs(g);
            return g.rbx == 0x11223344u && vm.get<uint32_t>(kData) == 0x11223344u &&
                   vm.get<uint32_t>(kData + 4) == 0u && vm.get<uint32_t>(kData + 8) == 0xCAFEBABEu;
        };
        if (!run_case(false) || !run_case(true)) return false;
    }

    // 3. Real-mode set_real_seg() invalidates cached cw_mem for FLDCW.
    {
        SoftBench soft;
        Program p = Generator(1).make(2);
        // seg 0x0200:[0x0000] = 0x0F7F (truncate), seg 0x0210:[0x0000] = 0x037F (nearest)
        // Loop 20 times in JIT: DS=0x0200 -> fldcw [0]; DS=0x0210 -> fldcw [0]; fnstcw [2]; mov ax, [2]; hlt
        p.code = {
            0xB8, 0x00, 0x02, 0x8E, 0xD8,             // mov ax, 0x0200; mov ds, ax
            0xC7, 0x06, 0x00, 0x00, 0x7F, 0x0F,       // mov word [0], 0x0F7F
            0xB8, 0x10, 0x02, 0x8E, 0xD8,             // mov ax, 0x0210; mov ds, ax
            0xC7, 0x06, 0x00, 0x00, 0x7F, 0x03,       // mov word [0], 0x037F
            0xB9, 0x14, 0x00,                         // mov cx, 20
            // .loop:
            0xB8, 0x00, 0x02, 0x8E, 0xD8,             // mov ax, 0x0200; mov ds, ax
            0xD9, 0x2E, 0x00, 0x00,                   // fldcw [0]
            0xB8, 0x10, 0x02, 0x8E, 0xD8,             // mov ax, 0x0210; mov ds, ax
            0xD9, 0x2E, 0x00, 0x00,                   // fldcw [0]
            0x49, 0x75, 0xEB,                         // dec cx; jnz .loop
            0xD9, 0x3E, 0x02, 0x00,                   // fnstcw [2]
            0xA1, 0x02, 0x00,                         // mov ax, [2]
            0xF4,                                     // hlt
        };
        const Result a = soft.run(p, 0), b = soft.run(p, 4);
        if (!a.ended || !b.ended || b.jit.entered == 0 || (a.regs.rax & 0xFFFFu) != 0x037Fu || (b.regs.rax & 0xFFFFu) != 0x037Fu) return false;
    }

    return true;
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t programs = argc > 1 ? static_cast<uint32_t>(atoi(argv[1])) : 300, seed = argc > 2 ? static_cast<uint32_t>(atoi(argv[2])) : 1;
    Bench bench;
    uint32_t failed = 0, endless = 0, translated = 0, refused = 0;
    uint64_t entered = 0;
    {
        const Program p = patching();
        const Result a = bench.run(p, 0), b = bench.run(p, 16);
        if (!a.ended || !b.ended || !same(p, a, b)) printf("patched code: FAILED\n"), ++failed;
    }
    {
        const Program p = io_cmpxchg_directed();
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        translated += b.jit.translated, refused += b.jit.failed, entered += b.jit.entered;
        if (!a.ended || !b.ended || !same(p, a, b) || !b.jit.translated || !b.jit.entered)
            printf("io/cmpxchg directed (tier-2): FAILED (ended=%d/%d translated=%u entered=%llu)\n", a.ended, b.ended, b.jit.translated, static_cast<unsigned long long>(b.jit.entered)), ++failed;
        SoftBench soft;
        const Result c = soft.run(p, 4);
        translated += c.jit.translated, refused += c.jit.failed, entered += c.jit.entered;
        if (!c.ended || !same(p, a, c) || !c.jit.translated || !c.jit.entered)
            printf("io/cmpxchg directed (tier-1): FAILED (ended=%d translated=%u entered=%llu)\n", c.ended, c.jit.translated, static_cast<unsigned long long>(c.jit.entered)), ++failed;
    }
    {
        const Program p = long_mode_directed();
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        translated += b.jit.translated, refused += b.jit.failed, entered += b.jit.entered;
        if (!a.ended || !b.ended || !same(p, a, b) || (sizeof(uintptr_t) == 8 && (!b.jit.translated || !b.jit.entered)))
            printf("long mode directed (tier-2): FAILED (ended=%d/%d translated=%u entered=%llu)\n", a.ended, b.ended, b.jit.translated, static_cast<unsigned long long>(b.jit.entered)), ++failed;
        SoftBench soft;
        const Result c = soft.run(p, 4);
        translated += c.jit.translated, refused += c.jit.failed, entered += c.jit.entered;
        if (!c.ended || !same(p, a, c) || (sizeof(uintptr_t) == 8 && (!c.jit.translated || !c.jit.entered)))
            printf("long mode directed (tier-1): FAILED (ended=%d translated=%u entered=%llu)\n", c.ended, c.jit.translated, static_cast<unsigned long long>(c.jit.entered)), ++failed;
    }
    {
        const Program p = sse2_directed();
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        translated += b.jit.translated, refused += b.jit.failed, entered += b.jit.entered;
        if (!a.ended || !b.ended || !same(p, a, b) || (sizeof(uintptr_t) == 8 && (!b.jit.translated || !b.jit.entered)))
            printf("sse2 directed (tier-2): FAILED (ended=%d/%d translated=%u entered=%llu)\n", a.ended, b.ended, b.jit.translated, static_cast<unsigned long long>(b.jit.entered)), ++failed;
        SoftBench soft;
        const Result c = soft.run(p, 4);
        translated += c.jit.translated, refused += c.jit.failed, entered += c.jit.entered;
        if (!c.ended || !same(p, a, c) || (sizeof(uintptr_t) == 8 && (!c.jit.translated || !c.jit.entered)))
            printf("sse2 directed (tier-1): FAILED (ended=%d translated=%u entered=%llu)\n", c.ended, c.jit.translated, static_cast<unsigned long long>(c.jit.entered)), ++failed;
    }
    for (const uint32_t kind : {0u, 4u}) {
        const Program p = packed_directed(kind);
        const Result a = bench.run(p, 0);
        SoftBench soft;
        const Result tiers[] = {soft.run(p, 4), bench.run(p, 4)};
        for (const Result& b : tiers) {
            translated += b.jit.translated, refused += b.jit.failed, entered += b.jit.entered;
            if (!a.ended || !b.ended || !same(p, a, b) || ((kind == 0 || sizeof(uintptr_t) == 8) && !b.jit.entered))
                printf("packed SSE directed (%s, tier-%d): FAILED (ended=%d/%d translated=%u entered=%llu)\n", kind ? "64 bits" : "32 bits", static_cast<int>(&b - tiers) + 1, a.ended, b.ended, b.jit.translated, static_cast<unsigned long long>(b.jit.entered)), ++failed;
        }
    }
    {
        if (!test_x87_bcd()) printf("x87 FBLD/FBSTP directed: FAILED\n"), ++failed;
        if (!test_sti_shadow()) printf("STI interrupt shadow: FAILED\n"), ++failed;
        if (!test_sb16_dma_id_and_probe()) printf("sb16 DSP 0xE2 / 1-byte DMA probe directed: FAILED\n"), ++failed;
        if (!test_unreal_mode()) printf("unreal mode directed: FAILED\n"), ++failed;
        if (!test_bios_banner_and_dos_hlt()) printf("bios banner / dos cli+hlt directed: FAILED\n"), ++failed;
        if (!test_sb16_dma_live_and_single_cycle()) printf("sb16 live DMA / single-cycle directed: FAILED\n"), ++failed;
        if (!test_vga_plane_after_out()) printf("VGA plane after OUT: FAILED\n"), ++failed;
        if (!test_vga_bank_overflow()) printf("vga bank overflow security: FAILED\n"), ++failed;
        if (!test_dos_fcb_and_lfn_hardening()) printf("dos fcb rename / lfn glob security: FAILED\n"), ++failed;
        if (!test_linux_abi_hardening()) printf("linux_abi bounds / sysroot / fd security: FAILED\n"), ++failed;
        if (!test_x87_fist_and_fild64_jit()) printf("x87 FIST/FISTP/FILD64 JIT: FAILED\n"), ++failed;
        if (!test_pending_mode_switch(false) || !test_pending_mode_switch(true)) printf("pending JIT mode switch: FAILED\n"), ++failed;
        if (!test_jit_seg_limit_8byte()) printf("jit 8-byte segment limit security: FAILED\n"), ++failed;
        if (!test_jit_div64_bsf_packed_sse()) printf("jit 64-bit DIV/BSF/packed SSE: FAILED\n"), ++failed;
        if (!test_mmx_x87_aliasing()) printf("mmx x87 aliasing / EMMS: FAILED\n"), ++failed;
        if (!test_direct_dac()) printf("samples by the program: FAILED\n"), ++failed;
        if (!test_run_until()) printf("run until an event: FAILED\n"), ++failed;
        if (!test_sse_nans()) printf("NaNs of SSE: FAILED\n"), ++failed;
        if (!test_halted_timer()) printf("a fast timer and HLT: FAILED\n"), ++failed;
        if (!test_retro_hw_rtc_pit_mouse_xms()) printf("retro hw (RTC IRQ8/speaker/cursor/UMB): FAILED\n"), ++failed;
        if (!test_pci_bar64_and_linux_abi_io()) printf("pci 64-bit BAR / linux_abi sockets+epoll+select: FAILED\n"), ++failed;
        if (!test_x86_64_v2()) printf("x86-64-v2 (POPCNT/MOVBE/CRC32/SSSE3/SSE4.1/4.2): FAILED\n"), ++failed;
        if (!test_retro_new_hw_and_boot()) printf("retro hw (MPU401/GUS/IDE/FDC/Pflash/FwCfg/Snapshot): FAILED\n"), ++failed;
        if (!test_round7_regressions()) printf("round7 regressions (UCOMISS/fold/ROL-CL/Vm::hide/HighMemory): FAILED\n"), ++failed;
        if (!test_round8_regressions()) printf("round8 regressions (fold-flags/UCOMISD-JE/CVTSD2SS/FLDCW/ARPL/real16-DS/SCASQ/mouse): FAILED\n"), ++failed;
        if (!test_pm16_and_dpmi_msdos()) printf("pm16 TSS/HLT/LAR & DPMI MS-DOS extensions: FAILED\n"), ++failed;
        if (!test_round9_regressions()) printf("round9 regressions (FFREEP/flat-CS-RO/real-seg-FLDCW): FAILED\n"), ++failed;
    }
    const uint32_t kinds = sizeof(uintptr_t) == 8 ? 5u : 3u;
    constexpr const char* kKindNames[] = {"flat", "segments", "16 bits", "64 bits", "64 bits paged"};
    for (uint32_t i = 0; i < programs; ++i) {
        const uint32_t kind = i % kinds;
        const Program p = Generator(seed + i).make(kind);
        const Result a = bench.run(p, 0), b = bench.run(p, 4);
        translated += b.jit.translated, refused += b.jit.failed, entered += b.jit.entered;
        if (!a.ended || !b.ended) ++endless;
        else if (!same(p, a, b)) {
            printf("program %u (%s): FAILED\n", seed + i, kKindNames[kind]);
            if (++failed == 5) break;
        }
    }
    printf("vrtl JIT: %u programs, %u without an end, %u failed; %u regions translated, %u refused, entered %llu times\n", programs, endless, failed, translated, refused, static_cast<unsigned long long>(entered));
    return failed || refused || !translated ? 1 : 0;
}
