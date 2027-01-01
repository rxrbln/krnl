// vrtl: a virtual CPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "cpu.h"

#include "bios_data.h"
#include "hw/kvm_para.h"
#include "hw/x86_regs.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "machine.h"

namespace vrtl {

using namespace hw;

static uint64_t min(uint64_t a, uint64_t b) { return a < b ? a : b; }

Cpu::Cpu(Machine& machine, Vm& vm, uint32_t index) : _machine(machine), _vm(vm), _index(index), _lapic(machine, index) {
    usr::ring_init(_ring);
    if (const char* e = getenv("VRTL_STATS"); e && e[0] && e[0] != '0') {
        _stats = new Stats();
        _stats->start_ns = now_ns();
    }
}

Cpu::~Cpu() {
    if (!_stats) return;
    const uint64_t total_ns = now_ns() - _stats->start_ns;
    const uint64_t cs = total_ns ? total_ns / 10'000'000ull : 100ull;
    const uint64_t runs = _stats->runs;
    const uint64_t runs_per_s = total_ns
        ? (runs <= (~0ull / 1'000'000'000ull) ? (runs * 1'000'000'000ull) / total_ns
                                              : runs / (total_ns >= 1'000'000'000ull ? total_ns / 1'000'000'000ull : 1ull))
        : runs;
    const uint64_t pct10 = total_ns
        ? (_stats->run_ns <= (~0ull / 1000ull) ? (_stats->run_ns * 1000ull) / total_ns
                                               : ((_stats->run_ns / 1000ull) * 1000ull) / (total_ns >= 1000ull ? total_ns / 1000ull : 1ull))
        : 0ull;
    const uint64_t us10 = runs ? (_stats->run_ns / 100ull) / runs : 0ull;
    fprintf(stderr, "\r\n=== vrtl stats (%llu.%02llus, cpu%u) ===\r\n",
            static_cast<unsigned long long>(cs / 100ull), static_cast<unsigned long long>(cs % 100ull), _index);
    fprintf(stderr, "runs=%llu (%llu/s) kVmRun=%llu.%llu%% (%llu.%lluus/exit) interp_coalesce=%llu\r\n",
            static_cast<unsigned long long>(runs), static_cast<unsigned long long>(runs_per_s),
            static_cast<unsigned long long>(pct10 / 10ull), static_cast<unsigned long long>(pct10 % 10ull),
            static_cast<unsigned long long>(us10 / 10ull), static_cast<unsigned long long>(us10 % 10ull),
            static_cast<unsigned long long>(_stats->interp_runs));
    fprintf(stderr, "exits: io=%llu mmio=%llu hlt=%llu int=%llu cpuid=%llu msr=%llu intr=%llu fault=%llu fpu=%llu vendor=%llu\r\n",
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitIo]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitMmio]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitHlt]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitInt]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitCpuid]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitMsr]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitIntr]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitFault]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitFpu]),
            static_cast<unsigned long long>(_stats->reasons[abi::kVmExitVendor]));
    fprintf(stderr, "top io:");
    for (int k = 0; k < 16; ++k) {
        int best = -1;
        for (int i = 0; i < 32; ++i)
            if (_stats->io[i].used && _stats->io[i].n && (best < 0 || _stats->io[i].n > _stats->io[best].n)) best = i;
        if (best < 0) break;
        fprintf(stderr, " %s:%x=%llu", _stats->io[best].in ? "in" : "out", _stats->io[best].port,
                static_cast<unsigned long long>(_stats->io[best].n));
        _stats->io[best].n = 0;
    }
    if (_stats->io_other) fprintf(stderr, " other=%llu", static_cast<unsigned long long>(_stats->io_other));
    fprintf(stderr, "\r\ntop mmio:");
    for (int k = 0; k < 8; ++k) {
        int best = -1;
        for (int i = 0; i < 16; ++i)
            if (_stats->mmio[i].used && _stats->mmio[i].n && (best < 0 || _stats->mmio[i].n > _stats->mmio[best].n)) best = i;
        if (best < 0) break;
        fprintf(stderr, " %llx=%llu", static_cast<unsigned long long>(_stats->mmio[best].page),
                static_cast<unsigned long long>(_stats->mmio[best].n));
        _stats->mmio[best].n = 0;
    }
    if (_stats->mmio_other) fprintf(stderr, " other=%llu", static_cast<unsigned long long>(_stats->mmio_other));
    fprintf(stderr, "\r\ntop fw (rom_ip:ah):");
    for (int k = 0; k < 12; ++k) {
        int best = -1;
        for (int i = 0; i < 64; ++i)
            if (_stats->fw[i].used && _stats->fw[i].n && (best < 0 || _stats->fw[i].n > _stats->fw[best].n)) best = i;
        if (best < 0) break;
        const uint32_t key = _stats->fw[best].key;
        fprintf(stderr, " %04x:%02x=%llu", key >> 8, key & 0xFFu, static_cast<unsigned long long>(_stats->fw[best].n));
        _stats->fw[best].n = 0;
    }
    if (_stats->fw_other) fprintf(stderr, " other=%llu", static_cast<unsigned long long>(_stats->fw_other));
    if (_stats->reasons[abi::kVmExitFault]) {
        fprintf(stderr, "\r\ntop fault (tag:detail):");
        for (int k = 0; k < 12; ++k) {
            int best = -1;
            for (int i = 0; i < 256; ++i)
                if (_stats->fault[i].used && _stats->fault[i].n && (best < 0 || _stats->fault[i].n > _stats->fault[best].n)) best = i;
            if (best < 0) break;
            const uint32_t key = _stats->fault[best].key;
            fprintf(stderr, " %02x:%06x=%llu", key >> 24, key & 0xFFFFFFu, static_cast<unsigned long long>(_stats->fault[best].n));
            _stats->fault[best].n = 0;
        }
        if (_stats->fault_other) fprintf(stderr, " other=%llu", static_cast<unsigned long long>(_stats->fault_other));
    }
    fprintf(stderr, "\r\n");
    delete _stats;
}

bool Cpu::run_software(abi::x86::VmRun& r) {
    r.out_count = 0;
    abi::x86::VmRegs g{};
    if (!get_regs(g)) return false;
    if (r.flags & abi::x86::kVmRunGprs) {
        g.rax = r.rax, g.rbx = r.rbx, g.rcx = r.rcx, g.rdx = r.rdx, g.rip = r.rip;
        set_regs(g);
    }
    if (r.event & abi::x86::kVmEventValid) {
        const uint32_t vec = r.event & 0xFFu;
        if (!(g.cr0 & kCr0Pe)) {
            auto push16 = [&](uint16_t v) {
                const uint16_t sp = static_cast<uint16_t>(g.rsp - 2u);
                g.rsp = (g.rsp & ~0xFFFFull) | sp;
                _vm.put((g.ss.base + sp) & 0xFFFFFFFFu, v);
            };
            push16(static_cast<uint16_t>(g.rflags));
            push16(g.cs.selector);
            push16(static_cast<uint16_t>(g.rip));
            g.rflags &= ~(kEflagsIf | kEflagsTf);
            const uint16_t to_ip = _vm.get<uint16_t>(vec * 4u), to_cs = _vm.get<uint16_t>(vec * 4u + 2u);
            g.cs = {to_cs, kSegCode16, 0xFFFF, static_cast<uint64_t>(to_cs) << 4};
            g.rip = to_ip;
            set_regs(g);
        } else if (!_machine.firmware() || (!_machine.firmware()->linux_user() && !_machine.firmware()->protected_mode())) {
            const bool has_err = (r.event & abi::x86::kVmEventError) != 0;
            if (!_interpreter.deliver_event(vec, has_err, r.event_error)) {
                r.exit = {};
                r.exit.reason = abi::kVmExitShutdown;
                return true;
            }
            get_regs(g);
        }
    } else if ((r.flags & abi::x86::kVmRunIrqWindow) && (g.rflags & kEflagsIf)) {
        r.rax = g.rax, r.rbx = g.rbx, r.rcx = g.rcx, r.rdx = g.rdx, r.rip = g.rip, r.rflags = g.rflags;
        r.exit = {};
        r.exit.reason = abi::kVmExitIntr;
        r.exit.irq_ready = 1;
        return true;
    }
    const uint64_t until = r.limit_us ? now_ns() + static_cast<uint64_t>(r.limit_us) * 1000u : kNever;
    const bool ran = _interpreter.run(until);
    if (!get_regs(g)) return false;
    r.rax = g.rax, r.rbx = g.rbx, r.rcx = g.rcx, r.rdx = g.rdx, r.rip = g.rip, r.rflags = g.rflags;
    r.exit = {};
    r.exit.irq_ready = (g.rflags & kEflagsIf) ? 1 : 0;
    if (_machine.stopped()) {
        r.exit.reason = abi::kVmExitIntr;
        return true;
    }
    const bool long64 = (g.efer & kEferLma) && (g.cs.attrib & kSegLong);
    const uint64_t va = long64 ? g.rip : (g.cs.base + g.rip) & 0xFFFFFFFFu;
    uint8_t insn_buf[2]{};
    const uint8_t* p = nullptr;
    uint32_t plen = 0;
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        uint8_t* const base = _machine.firmware()->user_host_base();
        const uint64_t limit = _machine.firmware()->user_arena_size();
        const uint64_t eff = long64 ? va : static_cast<uint32_t>(va);
        if (base && eff < limit) {
            if (limit - eff >= 2u) {
                p = base + static_cast<uintptr_t>(eff);
                plen = 2u;
            } else {
                insn_buf[0] = base[static_cast<uintptr_t>(eff)];
                p = insn_buf;
                plen = 1u;
            }
        }
    } else if (g.cr0 & kCr0Pg) {
        uint64_t gpa = 0;
        if (_interpreter.translate_va(va, gpa)) {
            if ((va & 0xFFFu) <= 0xFFEu) {
                p = _vm.at(gpa, 2);
                if (p) plen = 2u;
            }
            if (!p) {
                if (const uint8_t* const b0 = _vm.at(gpa, 1)) {
                    insn_buf[0] = *b0;
                    plen = 1u;
                    uint64_t gpa1 = 0;
                    if (_interpreter.translate_va(long64 ? va + 1u : (va + 1u) & 0xFFFFFFFFu, gpa1))
                        if (const uint8_t* const b1 = _vm.at(gpa1, 1)) insn_buf[1] = *b1, plen = 2u;
                    p = insn_buf;
                }
            }
        }
    } else {
        p = _vm.at(va, 2);
        if (p) {
            plen = 2u;
        } else if (const uint8_t* const b0 = _vm.at(va, 1)) {
            insn_buf[0] = *b0;
            p = insn_buf;
            plen = 1u;
        }
    }
    auto advance_rip = [&](uint64_t len) {
        g.rip = long64 ? g.rip + len : (g.rip + len) & ((g.cs.attrib & kSegDefault32) ? 0xFFFFFFFFu : 0xFFFFu);
        set_regs(g);
        r.rip = g.rip;
    };
    if ((g.cr0 & kCr0Pe) && _machine.firmware() && _machine.firmware()->protected_mode()) {
        uint32_t vec = 0, err = 0;
        if (_interpreter.take_fault(vec, err)) {
            r.exit.reason = abi::kVmExitFault;
            r.exit.mmio_gpa = vec;
            r.exit.vendor_info1 = err;
            return true;
        }
    }
    if (p && plen >= 1u) {
        if ((g.cr0 & kCr0Pe) && _machine.firmware() && _machine.firmware()->protected_mode()) {
            // Ring-3 DPMI protected mode: HLT and INT n fault as #GP(0) / #GP(vec*8+2), INT 3 as #BP.
            if (p[0] == 0xF4) {
                r.exit.reason = abi::kVmExitFault;
                r.exit.mmio_gpa = kVecGp;
                r.exit.vendor_info1 = 0;
                return true;
            }
            if (p[0] == 0xCD && plen >= 2u) {
                r.exit.reason = abi::kVmExitFault;
                r.exit.mmio_gpa = kVecGp;
                r.exit.vendor_info1 = (static_cast<uint64_t>(p[1]) << 3) | 2u;
                return true;
            }
            if (p[0] == 0xCC) {
                advance_rip(1);
                r.exit.reason = abi::kVmExitFault;
                r.exit.mmio_gpa = 3;
                r.exit.vendor_info1 = 0;
                return true;
            }
        } else if (p[0] == 0xF4 && (!((g.cr0 & kCr0Pe) && ((g.cs.attrib >> 5) & 3u) != 0))) { // HLT (real mode or ring 0)
            advance_rip(1);
            r.exit.reason = abi::kVmExitHlt;
            r.exit.insn_len = 1;
            return true;
        }
        if (_machine.firmware() && p[0] == 0xE6 && plen >= 2u && (p[1] == kFirmwarePort || p[1] == kVideoPort)) { // OUT imm8, AL
            advance_rip(2);
            r.exit.reason = abi::kVmExitIo;
            r.exit.io_port = p[1];
            r.exit.io_size = 1;
            r.exit.io_is_in = 0;
            r.exit.io_data = static_cast<uint32_t>(g.rax & 0xFFu);
            r.exit.insn_len = 2;
            return true;
        }
        if (_machine.firmware() && p[0] == 0xEE && ((g.rdx & 0xFFFFu) == kFirmwarePort || (g.rdx & 0xFFFFu) == kVideoPort)) { // OUT DX, AL
            advance_rip(1);
            r.exit.reason = abi::kVmExitIo;
            r.exit.io_port = static_cast<uint32_t>(g.rdx & 0xFFFFu);
            r.exit.io_size = 1;
            r.exit.io_is_in = 0;
            r.exit.io_data = static_cast<uint32_t>(g.rax & 0xFFu);
            r.exit.insn_len = 1;
            return true;
        }
    }
    if (ran) {
        r.exit.reason = abi::kVmExitIntr;
        return true;
    }
    r.exit.reason = abi::kVmExitVendor;
    r.exit.vendor_code = p ? static_cast<uint64_t>(p[0]) | (plen >= 2u ? (static_cast<uint64_t>(p[1]) << 8) : 0u) : 0;
    r.exit.vendor_info1 = va;
    return true;
}

bool Cpu::run(abi::x86::VmRun& r) {
    if (_vm.software()) return run_software(r);
    r.flags |= abi::x86::kVmRunMmio;
    if (_mmio_complete_pending) {
        r.flags |= abi::x86::kVmRunMmioComplete;
        r.mmio_data = _mmio_complete_data;
        _mmio_complete_pending = false;
    }
    r.out_count = 0;
    const uint64_t t0 = _stats ? now_ns() : 0;
    int32_t e = 0;
    if (_regs_dirty) {
        _regs_dirty = false;
        e = _vm.run_with_regs(_ring, _index, _pending_regs, r);
    } else {
        e = _vm.call(_ring, abi::kVmRun, &r, _index);
    }
    if (_stats) {
        _stats->run_ns += now_ns() - t0;
        ++_stats->runs;
        const uint32_t reason = r.exit.reason;
        if (reason < 16u) ++_stats->reasons[reason];
        if (reason == abi::kVmExitIo) {
            const uint16_t port = static_cast<uint16_t>(r.exit.io_port);
            const uint8_t dir = r.exit.io_is_in ? 1u : 0u;
            int slot = -1;
            for (int i = 0; i < 32; ++i) {
                if (!_stats->io[i].used) { slot = i; break; }
                if (_stats->io[i].port == port && _stats->io[i].in == dir) { slot = i; break; }
            }
            if (slot >= 0) {
                if (!_stats->io[slot].used) _stats->io[slot] = {port, dir, 1u, 1u};
                else ++_stats->io[slot].n;
            } else {
                ++_stats->io_other;
            }
        } else if (reason == abi::kVmExitMmio) {
            const uint64_t pg = r.exit.mmio_gpa & ~0xFFFull;
            int slot = -1;
            for (int i = 0; i < 16; ++i) {
                if (!_stats->mmio[i].used) { slot = i; break; }
                if (_stats->mmio[i].page == pg) { slot = i; break; }
            }
            if (slot >= 0) {
                if (!_stats->mmio[slot].used) _stats->mmio[slot] = {pg, 1u, true};
                else ++_stats->mmio[slot].n;
            } else {
                ++_stats->mmio_other;
            }
        }
    }
    if (e == abi::kErrNoMem) fprintf(stderr, "\r\nvrtl: the host has no memory left for the guest\r\n");
    else if (e != 0) fprintf(stderr, "\r\nvrtl: the kernel cannot run CPU %u: error %d\r\n", _index, e);
    return e == 0;
}

bool Cpu::handle(abi::x86::VmRun& r, uint64_t until, uint64_t& now) {
    if (__builtin_expect(r.out_count != 0u, 0)) {
        const uint32_t count = r.out_count > abi::x86::kVmOutBufMax ? abi::x86::kVmOutBufMax : r.out_count;
        for (uint32_t i = 0; i < count;) {
            const abi::x86::VmOutEntry& e = r.out_buf[i];
            if (e.port == hw::kVgaDacData && e.size == 1u) {
                uint8_t dac_bytes[abi::x86::kVmOutBufMax];
                uint32_t run_len = 0;
                while (i < count && r.out_buf[i].port == hw::kVgaDacData && r.out_buf[i].size == 1u)
                    dac_bytes[run_len++] = static_cast<uint8_t>(r.out_buf[i++].data);
                _machine.vga_write_dac_bulk(dac_bytes, run_len);
                continue;
            }
            if (e.size >= 1u && e.size <= 4u) {
                uint32_t v = e.data;
                _machine.port_io(e.port, false, e.size, v, now);
            }
            ++i;
        }
        r.out_count = 0;
    }
    const abi::x86::VmExit& ex = r.exit;
    Firmware* const firmware = _machine.firmware();
    constexpr uint32_t kVgaPortStreakBit = 1u << 16;
    const bool is_vga_io = ex.reason == abi::kVmExitIo && ex.io_size != 0 && Vga::has(static_cast<uint16_t>(ex.io_port));
    const bool prev_vga_io = (_vga_status_polls & kVgaPortStreakBit) != 0;
    if (ex.reason != abi::kVmExitIntr) {
        if (ex.reason != abi::kVmExitIo || !ex.io_is_in || ex.io_port != hw::kVgaStatus) _vga_status_polls &= ~0xFFFFu;
        if (is_vga_io) _vga_status_polls |= kVgaPortStreakBit;
        else _vga_status_polls &= ~kVgaPortStreakBit;
    }
    switch (ex.reason) {
    case abi::kVmExitIntr:
        return true;
    case abi::kVmExitInt: // VM86: the CPU leaves INT n to us
        // Those of the timer, Ctrl-C and critical errors go to protected mode as the devices' do.
        if ((ex.mmio_gpa == 0x1C || ex.mmio_gpa == 0x23 || ex.mmio_gpa == 0x24) && interrupt(r, static_cast<uint32_t>(ex.mmio_gpa))) return true;
        r.event = abi::x86::kVmEventSoftInt | static_cast<uint32_t>(ex.mmio_gpa & 0xFFu);
        return true;
    case abi::kVmExitIo: {
        if (!ex.io_size) {
            now = 0;
            const bool ran = _interpreter.run(until);
            r.exit.irq_ready = ran && _interpreter.if_flag() ? 1u : 0u;
            return ran;
        }
        if (ex.io_size > 4) return false;
        if (firmware && (ex.io_port == kFirmwarePort || ex.io_port == kVideoPort) && !ex.io_is_in) {
            now = 0;
            const uint8_t vfn = static_cast<uint8_t>(ex.io_data);
            if (ex.io_port == kVideoPort && (vfn == 5u || vfn == 7u) && !_stats) {
                abi::x86::VmRegs regs{};
                regs.rbx = r.rbx, regs.rcx = r.rcx, regs.rdx = r.rdx;
                firmware->video_service(_machine, regs, vfn);
                r.exit.irq_ready = (r.rflags & kEflagsIf) ? 1u : 0u;
                return true;
            }
            abi::x86::VmRegs regs{};
            if (!get_regs(regs)) return false;
            if (_stats) {
                const uint32_t key = ((static_cast<uint32_t>(regs.rip) & 0xFFFFu) << 8) | ((static_cast<uint32_t>(regs.rax) >> 8) & 0xFFu);
                bool put = false;
                for (int i = 0; i < 64; ++i) {
                    if (!_stats->fw[i].used) { _stats->fw[i] = {key, 1u, true}; put = true; break; }
                    if (_stats->fw[i].key == key) { ++_stats->fw[i].n; put = true; break; }
                }
                if (!put) ++_stats->fw_other;
            }
            if (ex.io_port == kFirmwarePort) {
                firmware->service(_machine, regs);
                // Fold real-mode ROM IRET directly into regs before set_regs (saves a VM86 #GP + kVmRun roundtrip).
                if (!(regs.cr0 & kCr0Pe) && regs.cs.selector == kRom && !(regs.rflags & kEflagsTf)) {
                    const uint8_t* const op = _vm.at((static_cast<uint32_t>(kRom) << 4) + (regs.rip & 0xFFFFu), 1);
                    const uint32_t sp = static_cast<uint32_t>(regs.rsp & 0xFFFFu);
                    if (op && *op == 0xCFu && sp <= 0xFFFAu) {
                        if (const uint8_t* const st = _vm.at((static_cast<uint32_t>(regs.ss.selector) << 4) + sp, 6)) {
                            const uint16_t ip = static_cast<uint16_t>(st[0] | (static_cast<uint16_t>(st[1]) << 8));
                            const uint16_t cs = static_cast<uint16_t>(st[2] | (static_cast<uint16_t>(st[3]) << 8));
                            const uint16_t fl = static_cast<uint16_t>(st[4] | (static_cast<uint16_t>(st[5]) << 8));
                            constexpr uint64_t kRmIretFlags = kEflagsCf | kEflagsPf | kEflagsAf | kEflagsZf | kEflagsSf |
                                                              kEflagsTf | kEflagsIf | kEflagsDf | kEflagsOf | kEflagsIopl | kEflagsNt;
                            regs.rip = ip;
                            regs.cs.selector = cs;
                            regs.cs.base = static_cast<uint64_t>(cs) << 4;
                            regs.rsp = (regs.rsp & ~0xFFFFull) | static_cast<uint16_t>(sp + 6u);
                            regs.rflags = (regs.rflags & ~0xFFFFull) | (fl & kRmIretFlags) | kEflagsFixed;
                        }
                    }
                }
            } else {
                firmware->video_service(_machine, regs, static_cast<uint8_t>(ex.io_data));
            }
            r.exit.irq_ready = (regs.rflags & kEflagsIf) ? 1u : 0u;
            return set_regs(regs);
        }
        uint32_t v = ex.io_data;
        _machine.port_io(static_cast<uint16_t>(ex.io_port), ex.io_is_in, ex.io_size, v, now);
        if (_machine.take_port_slept()) now = 0;
        if (!ex.io_is_in) {
            if (!_vm.software() && firmware && !(r.rflags & kEflagsTf)) {
                // Coalesce VGA DAC/Seq/CRTC/GC bursts, DMA programming, and SB16/OPL bursts on HW VMs to avoid
                // kernel VM-exit roundtrips on every byte (now cheap since HW exits keep compiled JIT regions).
                const uint16_t p = static_cast<uint16_t>(ex.io_port);
                const bool planar = _machine.vga().is_planes_view();
                const bool vga_index = p == hw::kVgaDacWrite || p == hw::kVgaCrtcIndex;
                const bool coalesce_vga = p == hw::kVgaDacData ||
                                          p == hw::kVgaCrtcData ||
                                          p == hw::kVgaGcIndex || p == hw::kVgaGcData ||
                                          (vga_index && (planar || prev_vga_io)) ||
                                          ((p == hw::kVgaSeqIndex || p == hw::kVgaSeqData) && planar);
                const bool coalesce_snd = (_machine.has_sound() && ((Sb16::has(p) && !Sb16::is_opl_data(p)) || Gus::has(p) || Dma::has(p)));
                if (coalesce_vga || coalesce_snd) {
                    if (coalesce_vga) _vga_status_polls &= ~kVgaPortStreakBit;
                    if (_stats) ++_stats->interp_runs;
                    now = 0;
                    // Use planar 4096 linger only for VGA bursts; keep short 64-insn window for SB16/DMA
                    // so audio mixers return promptly to native HW execution (while still coalescing I/O bursts).
                    const uint32_t linger_hint = coalesce_vga ? (planar ? 4096u : 0u)
                                               : (Gus::has(p) || Sb16::is_opl(p)) ? 0u : 64u;
                    if (_interpreter.run(until, false, nullptr, linger_hint)) r.exit.irq_ready = _interpreter.if_flag() ? 1u : 0u;
                }
            }
            return true;
        }
        const uint64_t mask = ex.io_size == 4 ? ~0ull : (1ull << ex.io_size * 8u) - 1u;
        uint32_t vga_polls = _vga_status_polls & 0xFFFFu;
        if (!_vm.software() && firmware && ex.io_port == hw::kVgaStatus && !_machine.vga().graphics()) {
            if (vga_polls < 0xFFFFu) ++vga_polls;
            _vga_status_polls = (_vga_status_polls & ~0xFFFFu) | vga_polls;
        }
        const bool coalesce_in = !_vm.software() && firmware && !(r.rflags & kEflagsTf) &&
            ((ex.io_port == hw::kVgaStatus && (_machine.vga().graphics() || vga_polls >= 2u)) ||
             (_machine.has_sound() && (ex.io_port == Sb16::kBase + 0x0Cu || ex.io_port == hw::kAdLibBase)));
        if (coalesce_in) {
            abi::x86::VmRegs regs{};
            if (get_regs(regs)) {
                regs.rax = (regs.rax & ~mask) | (v & (mask & 0xFFFFFFFFu));
                if (ex.io_port == hw::kVgaStatus) _vga_status_polls &= ~0xFFFFu;
                _vga_status_polls &= ~kVgaPortStreakBit;
                if (_stats) ++_stats->interp_runs;
                now = 0;
                const uint32_t linger_hint = ex.io_port == Sb16::kBase + 0x0Cu ? 64u : 0u;
                if (_interpreter.run(until, false, &regs, linger_hint)) {
                    r.exit.irq_ready = _interpreter.if_flag() ? 1u : 0u;
                    return true;
                }
            }
        }
        r.rax = (r.rax & ~mask) | (v & (mask & 0xFFFFFFFFu));
        r.flags |= abi::x86::kVmRunGprs;
        return true;
    }
    case abi::kVmExitHlt:
        now = 0;
        if (!(r.rflags & kEflagsIf)) {
            // DOS programs under DPMI/V86 (e.g. SPEEDSYS) execute HLT with IF=0 as a V86 monitor timeslice yield.
            if (firmware && !firmware->linux_user()) return true;
            _halted = true;
            _cli_hlt = true;
            set_dead(true);
            _machine.cpu_halted();
            return true;
        }
        _halted = true;
        return true;
    case abi::kVmExitFpu:
        if (firmware && firmware->linux_user()) {
            abi::x86::VmRegs regs{};
            if (get_regs(regs) && firmware->user_exception(regs, 0xC0000090u, static_cast<uint32_t>(regs.rip), false))
                return set_regs(regs);
            report(r);
            _machine.stop(Machine::Stop::kError);
            return true;
        }
        _machine.fpu_error();
        if (r.rflags & kEflagsIf) return true;
        report(r);
        _machine.stop(Machine::Stop::kHalted); // the CPU would wait for ever
        return true;
    case abi::kVmExitCpuid:
        cpuid(r, (r.exit_flags & abi::x86::kVmExitFlagOsxsave) != 0u);
        r.flags |= abi::x86::kVmRunGprs;
        return true;
    case abi::kVmExitMsr: {
        uint64_t v = (r.rdx << 32) | (r.rax & 0xFFFFFFFFu);
        if (!msr(static_cast<uint32_t>(ex.mmio_gpa), ex.io_is_in, v)) {
            r.rip -= ex.insn_len;
            r.event = abi::x86::kVmEventFault | abi::x86::kVmEventError | kVecGp;
            r.event_error = 0;
        } else if (ex.io_is_in) {
            r.rax = v & 0xFFFFFFFFu;
            r.rdx = v >> 32;
        }
        r.flags |= abi::x86::kVmRunGprs;
        return true;
    }
    case abi::kVmExitMmio:
        if (ex.io_size != 0u && ex.io_size <= 8u && device(ex.mmio_gpa)) {
            const bool vga_planar_win = ex.mmio_gpa >= 0xA0000u && ex.mmio_gpa < 0xC0000u &&
                                        !_vm.software() && firmware && _machine.vga().is_planes_view();
            if (abi::x86::vm_exit_writes(ex)) {
                device_store(ex.mmio_gpa, ex.io_size, r.mmio_data);
                if (vga_planar_win) {
                    if (_stats) ++_stats->interp_runs;
                    now = 0;
                    if (_interpreter.run(until, false, nullptr, 4096u)) r.exit.irq_ready = _interpreter.if_flag() ? 1u : 0u;
                }
                return true;
            }
            if (!vga_planar_win) {
                _mmio_complete_data = device_load(ex.mmio_gpa, ex.io_size);
                _mmio_complete_pending = true;
                r.exit.irq_ready = 0;
                return true;
            }
        }
        now = 0;
        if (device(ex.mmio_gpa) && _interpreter.run(until)) {
            r.exit.irq_ready = _interpreter.if_flag() ? 1u : 0u;
            return true;
        }
        // Kernel advanced guest RIP for decoded MMIO writes; restore RIP before reporting/faulting non-device writes.
        if (abi::x86::vm_exit_writes(ex) && ex.io_size != 0u && ex.insn_len != 0u) {
            r.rip -= ex.insn_len;
            abi::x86::VmRegs regs{};
            if (get_regs(regs)) {
                regs.rip -= ex.insn_len;
                (void)set_regs(regs);
            }
        }
        r.exit.irq_ready = 0;
        if (firmware && firmware->linux_user()) {
            abi::x86::VmRegs regs{};
            if (get_regs(regs) && firmware->user_exception(regs, 0xC0000005u, static_cast<uint32_t>(ex.mmio_gpa), ex.io_is_in == 0u))
                return set_regs(regs);
        }
        return fault(r, kVecPf, static_cast<uint32_t>(ex.vendor_info1));
    case abi::kVmExitEoi:
        _machine.end_of_interrupt(static_cast<uint32_t>(ex.mmio_gpa));
        return true;
    case abi::kVmExitFault:
        now = 0;
        if (_stats) {
            uint32_t fkey = (static_cast<uint32_t>(ex.mmio_gpa & 0xFFu) << 24) |
                            (static_cast<uint32_t>(ex.vendor_info2 & 0xFFu) << 16) |
                            static_cast<uint32_t>(ex.vendor_info1 & 0xFFFFu);
            abi::x86::VmRegs sg{};
            if (ex.mmio_gpa == kVecGp && get_regs(sg)) {
                if ((ex.vendor_info1 & 7u) == 2u) {
                    const uint32_t vec = static_cast<uint32_t>((ex.vendor_info1 >> 3) & 0xFFu);
                    uint32_t ax = static_cast<uint32_t>(sg.rax & 0xFFFFu);
                    const uint32_t ah = ax >> 8;
                    if (vec == 0x21u && ah != 0x42u && ah != 0x44u && ah != 0x65u && ah != 0x71u) ax &= 0xFF00u;
                    else if (vec != 0x21u && vec != 0x31u) ax &= 0xFF00u;
                    fkey = (0xCDu << 24) | (vec << 16) | ax;
                } else if (ex.vendor_info1 == 0u && ex.vendor_info2 == 0u) {
                    const uint64_t lin = sg.cs.base + sg.rip;
                    const uint8_t b0 = _vm.get<uint8_t>(lin), b1 = _vm.get<uint8_t>(lin + 1u);
                    fkey = (0x0Du << 24) | (static_cast<uint32_t>(b0) << 16) | (static_cast<uint32_t>(b1) << 8);
                }
            }
            bool rec = false;
            for (auto& s : _stats->fault) {
                if (!s.used) { s.used = true; s.key = fkey; s.n = 1; rec = true; break; }
                if (s.key == fkey) { ++s.n; rec = true; break; }
            }
            if (!rec) ++_stats->fault_other;
        }
        // Native Ring-3 (kVmCapUser32) INT 0x80 for Win32 / Linux user-mode API thunks
        if (firmware && firmware->linux_user() && ex.mmio_gpa == kVecGp && ex.vendor_info1 == ((0x80u << 3) | 2u)) {
            r.rip += 2u; // hal/x86 backs eip up to the 2-byte CD 80 instruction
            const int fast = firmware->user_syscall_fast(_machine, r);
            if (fast > 0) return true;
            if (fast < 0) return false;
            abi::x86::VmRegs regs{};
            if (!get_regs(regs)) return false;
            regs.rip += 2u;
            if (!firmware->user_syscall(_machine, regs, false)) return false;
            r.exit.irq_ready = (regs.rflags & kEflagsIf) ? 1u : 0u;
            return set_regs(regs);
        }
        // Ports and flags (skip interpreter on DPMI PM HLT stubs tagged vendor_info2 == 0xF4)
        if (ex.mmio_gpa == kVecGp && ex.vendor_info1 == 0 && ex.vendor_info2 != 0xF4u && _interpreter.run(until)) {
            r.exit.irq_ready = _interpreter.if_flag() ? 1u : 0u;
            return true;
        }
        r.exit.irq_ready = 0;
        if (firmware && firmware->linux_user()) {
            const uint32_t vec = static_cast<uint32_t>(ex.mmio_gpa);
            const uint32_t code = vec == kVecDe ? 0xC0000094u
                                : vec == kVecBp ? 0x80000003u
                                : vec == kVecUd ? 0xC000001Du
                                : 0xC0000005u;
            abi::x86::VmRegs regs{};
            if (get_regs(regs) && firmware->user_exception(regs, code, static_cast<uint32_t>(regs.rip), false))
                return set_regs(regs);
        }
        return fault(r, static_cast<uint32_t>(ex.mmio_gpa), static_cast<uint32_t>(ex.vendor_info1));
    case abi::kVmExitVendor:
        if (firmware && _vm.software()) {
            uint32_t addr = 0;
            bool is_write = false;
            const bool access = _interpreter.take_access_fault(addr, is_write);
            const int32_t fvec = _interpreter.take_fault_vec();
            const bool fetch = firmware->linux_user() && ex.vendor_info1 >= firmware->user_arena_size();
            if (fetch) addr = static_cast<uint32_t>(ex.vendor_info1), is_write = false;
            const bool ud = fvec == static_cast<int32_t>(kVecUd) || ex.vendor_code == 0x0b0f || (ex.vendor_code & 0x38ff) == 0x38ff;
            const bool de = fvec == static_cast<int32_t>(kVecDe);
            const bool bp = fvec == static_cast<int32_t>(kVecBp);
            const bool mf = fvec == static_cast<int32_t>(kVecMf);
            abi::x86::VmRegs regs{};
            if ((access || fetch || ud || de || bp || mf) && get_regs(regs)) {
                const uint32_t code = mf ? 0xC0000090u : de ? 0xC0000094u : bp ? 0x80000003u : ud ? 0xC000001Du : 0xC0000005u;
                const uint32_t exc_addr = (access || fetch) ? addr : static_cast<uint32_t>(regs.rip);
                if (firmware->user_exception(regs, code, exc_addr, is_write)) return set_regs(regs);
            }
        }
        now = 0;
        if (_vm.caps().backend == abi::kVmBackendVm86 && ex.vendor_code == kVecGp && _interpreter.run(until)) {
            r.exit.irq_ready = _interpreter.if_flag() ? 1u : 0u;
            return true;
        }
        return false;
    case abi::kVmExitVmmcall:
        now = 0;
        if (firmware && firmware->linux_user()) {
            const int fast = firmware->user_syscall_fast(_machine, r);
            if (fast > 0) return true;
            if (fast < 0) return false;
            abi::x86::VmRegs regs{};
            if (!get_regs(regs)) return false;
            if (!firmware->user_syscall(_machine, regs, false)) return false;
            r.exit.irq_ready = (regs.rflags & kEflagsIf) ? 1u : 0u;
            return set_regs(regs);
        }
        // KVM's, of which there are none
        r.rax = static_cast<uint64_t>(-int64_t{kKvmErrNoCall});
        r.flags |= abi::x86::kVmRunGprs;
        return true;
    case abi::kVmExitShutdown: // a triple fault is how some guests reset
        _machine.stop(Machine::Stop::kReset);
        return true;
    default:
        return false;
    }
}

bool Cpu::flush_gprs(abi::x86::VmRun& r) {
    if (!(r.flags & abi::x86::kVmRunGprs)) return true;
    abi::x86::VmRegs regs{};
    if (!get_regs(regs)) return false;
    regs.rax = r.rax, regs.rbx = r.rbx, regs.rcx = r.rcx, regs.rdx = r.rdx, regs.rip = r.rip;
    r.flags &= ~abi::x86::kVmRunGprs;
    return set_regs(regs);
}

bool Cpu::interrupt(abi::x86::VmRun& r, uint32_t vector) {
    Firmware* const firmware = _machine.firmware();
    abi::x86::VmRegs regs{};
    if (!firmware || !firmware->takes(vector) || !get_regs(regs)) return false;
    if (r.flags & abi::x86::kVmRunGprs) {
        regs.rax = r.rax, regs.rbx = r.rbx, regs.rcx = r.rcx, regs.rdx = r.rdx, regs.rip = r.rip;
        r.flags &= ~abi::x86::kVmRunGprs;
    }
    firmware->interrupt(regs, vector);
    r.exit.irq_ready = (regs.rflags & kEflagsIf) ? 1u : 0u;
    return set_regs(regs);
}

bool Cpu::fault(abi::x86::VmRun& r, uint32_t vector, uint32_t error) {
    Firmware* const firmware = _machine.firmware();
    abi::x86::VmRegs regs{};
    if (!firmware || !firmware->protected_mode() || !get_regs(regs)) return false;
    constexpr uint16_t kDpmiHostSel = (1u << 3) | 7u;
    constexpr uint32_t kDpmiInt31Halt = 0x1000u + 0x31u;
    const bool set_vec31 = vector == kVecGp && (regs.rax & 0xFFFFu) == 0x0205u && (regs.rbx & 0xFFu) == 0x31u &&
                           (((error & 7u) == 2u && ((error >> 3) & 0xFFu) == 0x31u) ||
                            (regs.cs.selector == kDpmiHostSel && regs.rip == kDpmiInt31Halt));
    const uint16_t vec31_sel = static_cast<uint16_t>(regs.rcx);
    firmware->fault(regs, vector, error);
    if (set_vec31 && !(regs.rflags & kEflagsCf)) {
        _machine.set_dpmi_int31_hooked(vec31_sel != kDpmiHostSel);
    }
    r.exit.irq_ready = (regs.rflags & kEflagsIf) ? 1u : 0u;
    return set_regs(regs);
}

void Cpu::report(const abi::x86::VmRun& r) {
    _machine.flush_output();
    const abi::x86::VmExit& ex = r.exit;
    auto x = [](uint64_t v) { return static_cast<unsigned long long>(v); };
    if (ex.reason == abi::kVmExitMmio) fprintf(stderr, "\r\nvrtl: cannot emulate the guest's %s 0x%llx", ex.io_is_in ? "read of" : "write to", x(ex.mmio_gpa));
    else if (ex.reason == abi::kVmExitFpu) fprintf(stderr, "\r\nvrtl: x87 error with interrupts off");
    else fprintf(stderr, "\r\nvrtl: unhandled exit %u", ex.reason);
    fprintf(stderr, " of CPU %u (%s code 0x%llx info 0x%llx 0x%llx)\r\n", _index, abi::vm_backend_name(_vm.caps().backend), x(ex.vendor_code), x(ex.vendor_info1), x(ex.vendor_info2));
    abi::x86::VmRegs g{};
    if (!get_regs(g)) return;
    fprintf(stderr, "rip %04x:%016llx rflags %llx rsp %04x:%016llx\r\ncr0 %llx cr3 %llx cr4 %llx efer %llx\r\n", g.cs.selector, x(g.rip), x(g.rflags), g.ss.selector, x(g.rsp),
            x(g.cr0), x(g.cr3), x(g.cr4), x(g.efer));
    fprintf(stderr, "rax %016llx rbx %016llx rcx %016llx rdx %016llx\r\nrsi %016llx rdi %016llx rbp %016llx\r\n", x(g.rax), x(g.rbx), x(g.rcx), x(g.rdx), x(g.rsi), x(g.rdi), x(g.rbp));
    if (g.efer & kEferLma)
        fprintf(stderr, "r8  %016llx r9  %016llx r10 %016llx r11 %016llx\r\nr12 %016llx r13 %016llx r14 %016llx r15 %016llx\r\n", x(g.r8), x(g.r9), x(g.r10), x(g.r11), x(g.r12), x(g.r13), x(g.r14), x(g.r15));
}

bool Cpu::device(uint64_t gpa) const { return _machine.device(gpa); }

uint64_t Cpu::device_load(uint64_t gpa, uint32_t bytes) {
    if (gpa - kLapicBase < kLapicBytes && _lapic.in_memory()) return _lapic.read(static_cast<uint32_t>(gpa - kLapicBase));
    return _machine.device_load(gpa, bytes);
}

void Cpu::device_store(uint64_t gpa, uint32_t bytes, uint64_t v) {
    if (gpa - kLapicBase < kLapicBytes && _lapic.in_memory()) _lapic.write(static_cast<uint32_t>(gpa - kLapicBase), static_cast<uint32_t>(v));
    else _machine.device_store(gpa, bytes, v);
}

// --- Its thread ---

bool Cpu::start() {
    _stopped = _dead = _index != 0;
    return _thread.start<Cpu, &Cpu::work>(*this);
}

void Cpu::signal() {
    __atomic_add_fetch(&_signals, 1u, __ATOMIC_SEQ_CST);
    switch (__atomic_exchange_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST)) {
    case kGuest: _vm.kick(_index); break;
    case kHalted: futex_wake(_state); break;
    default:
        if (_vm.irqchip() && _index > 0) _vm.kick(_index);
        break;
    }
}

void Cpu::init() {
    __atomic_store_n(&_asked, uint32_t{kInit}, __ATOMIC_SEQ_CST);
    signal();
}

void Cpu::startup(uint32_t page) {
    set_dead(false);
    const uint32_t p = page & 0xFFu;
    uint32_t is = __atomic_load_n(&_asked, __ATOMIC_SEQ_CST);
    while (!__atomic_compare_exchange_n(&_asked, &is, (is & ~0xFFu) | kStartup | p, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {}
    signal();
}

void Cpu::nmi() {
    set_dead(false);
    __atomic_or_fetch(&_asked, uint32_t{kNmi}, __ATOMIC_SEQ_CST);
    signal();
}

void Cpu::take_signals(abi::x86::VmRun& r) {
    const uint32_t asked = __atomic_load_n(&_asked, __ATOMIC_SEQ_CST) ? __atomic_exchange_n(&_asked, 0u, __ATOMIC_SEQ_CST) : 0;
    if (asked & kInit) {
        _lapic.reset();
        _stopped = true, _halted = false, _cli_hlt = false, _regs_dirty = false, _mmio_complete_pending = false;
        set_dead(true);
        r = abi::x86::VmRun{};
    }
    if ((asked & kStartup) && _stopped) {
        abi::x86::VmRegs g{};
        const uint32_t page = asked & 0xFFu;
        g.rflags = kEflagsFixed;
        g.cr0 = kCr0Et;
        g.cs = {static_cast<uint16_t>(page << 8), kSegCode16, 0xFFFF, page << 12};
        g.ds = g.es = g.ss = g.fs = g.gs = {0, kSegData16, 0xFFFF, 0};
        g.ldtr = {0, kSegLdt, 0xFFFF, 0};
        g.tr = {0, kSegTss32, 0xFFFF, 0};
        g.gdtr = g.idtr = {0, 0, 0xFFFF, 0};
        _mmio_complete_pending = false;
        _stopped = !set_regs(g);
        _cli_hlt = false;
        set_dead(_stopped);
        r = abi::x86::VmRun{};
    }
    if ((asked & kNmi) && !_stopped) {
        if (r.event & abi::x86::kVmEventValid) __atomic_or_fetch(&_asked, uint32_t{kNmi}, __ATOMIC_SEQ_CST);
        else r.event = abi::x86::kVmEventNmi | kVecNmi, _halted = false, _cli_hlt = false, set_dead(false);
    }
    if (_stopped || _cli_hlt) set_dead(true);
}

// Sleeps unless a signal came since seen, up to the time.
void Cpu::wait(uint32_t seen, uint64_t until) {
    __atomic_store_n(&_state, uint32_t{kHalted}, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) == seen) {
        const uint64_t now = now_ns();
        futex_wait(_state, kHalted, until == kNever ? kNever : until > now ? until - now : 0);
    }
    __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
}

void Cpu::work() {
    abi::x86::VmRun r{};
    if (_vm.irqchip()) {
        if (_index > 0) {
            // AP fast path with in-kernel LAPIC: wait once for startup(0), then run without userspace _lapic/cr8/SEQ_CST flips.
            while (!_machine.stopped() && _stopped) {
                const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
                take_signals(r);
                if (_stopped) wait(seen, kNever);
            }
            while (!_machine.stopped()) {
                if (_halted) {
                    const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
                    if (_machine.stopped()) break;
                    wait(seen, kNever);
                    continue;
                }
                r.limit_us = 0;
                if (!run(r)) {
                    flush_regs();
                    return _machine.stop(Machine::Stop::kError);
                }
                r.flags = 0;
                r.event = 0;
                if (!handle(r, kNever) && !_machine.stopped()) {
                    report(r);
                    flush_regs();
                    _machine.stop(Machine::Stop::kError);
                }
            }
            flush_regs();
            return;
        }
        // BSP (CPU 0) with in-kernel LAPIC: skip dead userspace _lapic & r.cr8; skip tick() when PIT/RTC/sound are idle/masked.
        while (!_machine.stopped()) {
            const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
            if (__builtin_expect(__atomic_load_n(&_asked, __ATOMIC_RELAXED) != 0u, 0)) take_signals(r);
            if (_stopped) {
                wait(seen, kNever);
                continue;
            }
            const bool need_tick = _machine.next_tick_ns() != kNever || _machine.irq_pending();
            uint64_t now = 0;
            uint64_t until = kNever;
            bool pic = false;
            if (need_tick) {
                now = now_ns();
                pic = _machine.tick(now, until);
            }
            const bool user_only = (_machine.firmware() && _machine.firmware()->linux_user()) ||
                                   (!_vm.software() && !(_vm.caps().caps & abi::kVmCapIrqInject));
            if (pic && !user_only && !_cli_hlt) {
                _halted = false;
                if (!r.exit.irq_ready || (r.event & abi::x86::kVmEventValid)) r.flags |= abi::x86::kVmRunIrqWindow;
                else if (const int32_t from_pic = _machine.pic_ack(); from_pic >= 0) r.event = abi::x86::kVmEventIrq | static_cast<uint32_t>(from_pic);
            }
            if (_halted && !(r.event & abi::x86::kVmEventValid)) {
                wait(seen, until);
                continue;
            }
            r.limit_us = until == kNever ? 0u : (until > now ? static_cast<uint32_t>(min((until - now) / 1000u, 1'000'000u) + 1u) : 1u);
            __atomic_store_n(&_state, uint32_t{kGuest}, __ATOMIC_SEQ_CST);
            if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) != seen) {
                __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
                r.flags &= ~abi::x86::kVmRunIrqWindow;
                continue;
            }
            const bool ok = run(r);
            __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
            if (!ok) {
                flush_regs();
                return _machine.stop(Machine::Stop::kError);
            }
            r.flags = 0;
            r.event = 0;
            if (!handle(r, until) && !_machine.stopped()) {
                report(r);
                flush_regs();
                _machine.stop(Machine::Stop::kError);
            }
        }
        flush_regs();
        return;
    }
    while (!_machine.stopped()) {
        const uint32_t seen = __atomic_load_n(&_signals, __ATOMIC_SEQ_CST);
        take_signals(r);
        if (_stopped) {
            wait(seen, kNever);
            continue;
        }
        const uint64_t lapic_due = _lapic.deadline();
        const bool machine_need = _index == 0 && (_machine.next_tick_ns() != kNever || _machine.irq_pending());
        const bool need_now = lapic_due != kNever || machine_need;
        const uint64_t now = need_now ? now_ns() : 0;
        if (lapic_due != kNever) _lapic.tick(now);
        uint64_t until = kNever;
        const bool user_only = (_machine.firmware() && _machine.firmware()->linux_user()) ||
                               (!_vm.software() && !(_vm.caps().caps & abi::kVmCapIrqInject));
        const bool pic = machine_need && _machine.tick(now, until) && !user_only && _lapic.takes_pic();
        const int32_t vector = user_only ? -1 : (pic ? 0 : _lapic.pending());
        until = min(until, _lapic.deadline());
        if (vector >= 0 && !_cli_hlt) {
            _halted = false;
            if (!r.exit.irq_ready || (r.event & abi::x86::kVmEventValid)) r.flags |= abi::x86::kVmRunIrqWindow;
            else if (!pic) {
                _lapic.ack(static_cast<uint32_t>(vector));
                r.event = abi::x86::kVmEventIrq | static_cast<uint32_t>(vector);
            } else if (const int32_t from_pic = _machine.pic_ack(); from_pic >= 0) r.event = abi::x86::kVmEventIrq | static_cast<uint32_t>(from_pic);
        }
        if (_halted && !(r.event & abi::x86::kVmEventValid)) {
            wait(seen, _cli_hlt && _index != 0 ? kNever : until);
            continue;
        }
        r.limit_us = until == kNever ? 0 : until > now ? static_cast<uint32_t>(min((until - now) / 1000u, 1'000'000u) + 1u) : 1u;
        __atomic_store_n(&_state, uint32_t{kGuest}, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&_signals, __ATOMIC_SEQ_CST) != seen) {
            __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_SEQ_CST);
            r.flags &= ~abi::x86::kVmRunIrqWindow;
            continue;
        }
        const uint8_t tpr_in = static_cast<uint8_t>((_lapic.read(kApicTpr) >> 4) & 0xFu);
        r.cr8 = tpr_in;
        const bool ok = run(r);
        __atomic_store_n(&_state, uint32_t{kBusy}, __ATOMIC_RELEASE);
        if (!ok) {
            flush_regs();
            return _machine.stop(Machine::Stop::kError);
        }
        if ((r.cr8 & 0xFu) != tpr_in) _lapic.write(kApicTpr, uint32_t{r.cr8 & 0xFu} << 4);
        r.flags = 0;
        r.event = 0;
        if (!handle(r, until) && !_machine.stopped()) {
            report(r);
            flush_regs();
            _machine.stop(Machine::Stop::kError);
        }
    }
    flush_regs();
}

} // namespace vrtl
