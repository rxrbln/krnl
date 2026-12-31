// vrtl: the PC around the virtual CPUs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "acpi.h"
#include "hw/acpi_tables.h"
#include "hw/i8254.h"
#include "hw/i8259.h"
#include "hw/mc146818.h"
#include "hw/x86_regs.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

namespace {

struct OptionalGuard {
    Mutex* m;
    explicit OptionalGuard(Mutex* mutex) : m(mutex) { if (m) m->lock(); }
    ~OptionalGuard() { if (m) m->unlock(); }
    OptionalGuard(const OptionalGuard&) = delete;
    OptionalGuard& operator=(const OptionalGuard&) = delete;
};

} // namespace

constexpr uint32_t kIrqTimer = 0, kIrqKbd = 1, kIrqUart = 4, kIrqRtc = 8, kIrqAux = 12, kIrqFpu = 13;
constexpr uint32_t kTimerPin = 2; // of the I/O APIC
constexpr uint16_t kPort92 = 0x92, kFpuBusy = 0xF0, kGameport = 0x201, kLpt1Base = 0x378;

Machine::Machine(Vm& vm, Console& console, PciBus& pci, Firmware* firmware, Screen* screen) : _vm(vm), _console(console), _pci(pci), _firmware(firmware), _screen(screen) {
    _cpus.push(new Cpu(*this, vm, 0));
    if (_vm.software()) {
        _dma.set_write_hook([](void* ctx, uint64_t gpa, uint64_t bytes) {
            auto* m = static_cast<Machine*>(ctx);
            for (Cpu* c : m->_cpus) c->interpreter().jit().invalidate_range(gpa, bytes);
        }, this);
    }
}

Machine::~Machine() {
    for (Cpu* c : _cpus) delete c;
}

bool Machine::set_cpus(uint32_t n) {
    for (uint32_t i = cpus(); i < n; ++i) {
        if (_vm.add_vcpu() && _cpus.push(new Cpu(*this, _vm, i))) continue;
        fprintf(stderr, "vrtl: the kernel cannot add CPU %u\n", i);
        return false;
    }
    _apic = true;
    if (!_vm.irqchip() && !_vm.software() && (_vm.caps().caps & abi::kVmCapLapic) != 0u) {
        (void)_vm.create_irqchip();
    }
    _pci.connect(*this);
    write_acpi(_vm, n, _pci.level_irqs());
    _fw_cfg.init(_vm, n);
    return true;
}

bool Machine::boot_pflash(const char* path, bool read_only) {
    if (!_pflash.load(path, read_only)) return false;
    _fw_cfg.init(_vm, cpus());
    abi::x86::VmRegs regs{};
    _vm.get_regs(regs);
    regs.cs = {0xF000, hw::kSegCode16, 0xFFFFu, 0xFFFF0000ull};
    regs.ds = regs.es = regs.ss = regs.fs = regs.gs = {0, hw::kSegData16, 0xFFFFu, 0};
    regs.rip = 0xFFF0;
    regs.rflags = hw::kEflagsFixed;
    regs.cr0 = hw::kCr0Et;
    return _vm.set_regs(regs);
}

void Machine::translate(bool on) {
    for (Cpu* c : _cpus) c->interpreter().translate(on && cpus() == 1);
}

void Machine::add_sound(uint32_t mask) {
    _sound_mask = mask & kSoundAllIsa;
    if (!_sound_mask) {
        _sound.reset();
        return;
    }
    _sound = std::make_unique<Sb16>(_vm, _dma, (_sound_mask & (kSoundSb16 | kSoundSpeaker)) ? &_pit : nullptr,
                                    (_sound_mask & kSoundGus) ? &_gus : nullptr, _firmware, this);
}

// --- Interrupts ---

void Machine::set_irq(uint32_t irq, bool on) {
    _pics.set_irq(irq, on);
    if (_apic) _ioapic.set(irq == kIrqTimer ? kTimerPin : irq, on);
}

void Machine::update_lines() {
    if (!_pics.in_service(kIrqKbd)) _ps2.next_key();
    set_irq(kIrqKbd, _ps2.irq());
    set_irq(kIrqUart, _uart.irq());
    set_irq(kIrqRtc, _rtc.irq());
    set_irq(kIrqAux, _ps2.aux_irq() || _mouse_irq);
    uint32_t sb_line = _sb_irq_line, gus_line = _gus_irq_line;
    bool sb_irq = false, gus_irq = false;
    if (_sound) {
        sb_line = _sound->irq_line(), sb_irq = _sound->irq();
        gus_line = _sound->gus_irq_line(), gus_irq = _sound->gus_irq();
    } else {
        gus_line = _gus.irq_line(), gus_irq = _gus.irq();
    }
    if (sb_line != _sb_irq_line) set_irq(_sb_irq_line, false), _sb_irq_line = sb_line;
    if (gus_line != _gus_irq_line) set_irq(_gus_irq_line, false), _gus_irq_line = gus_line;
    set_irq(Ide::kIrqLine, _ide.irq());
    set_irq(Fdc::kIrqLine, _fdc.irq());
    uint32_t pci = 0;
    for (size_t i = 0; i < _pci.size(); ++i) pci |= static_cast<uint32_t>(_pci[i].irq()) << _pci[i].irq_line();
    const uint32_t pci_lines = _pci.level_irqs();
    uint32_t snd_mask = 0;
    if (sb_irq && sb_line < 16u) snd_mask |= 1u << sb_line;
    if (gus_irq && gus_line < 16u) snd_mask |= 1u << gus_line;
    if (!(pci_lines >> sb_line & 1u)) set_irq(sb_line, (snd_mask >> sb_line & 1u) != 0u);
    if (gus_line != sb_line && !(pci_lines >> gus_line & 1u)) set_irq(gus_line, (snd_mask >> gus_line & 1u) != 0u);
    for (uint32_t lines = pci_lines; lines; lines &= lines - 1u) {
        const uint32_t irq = static_cast<uint32_t>(__builtin_ctz(lines));
        set_irq(irq, ((pci | snd_mask) >> irq & 1u) != 0u);
    }
    const bool pending = _pics.pending();
    if (_apic) {
        const bool was = __atomic_exchange_n(&_pic_pending, pending, __ATOMIC_SEQ_CST);
        if (pending && !was) _cpus[0]->signal();
    } else {
        __atomic_store_n(&_pic_pending, pending, __ATOMIC_RELAXED);
    }
}

uint64_t Machine::update_deadlines() {
    uint64_t due = kNever;
    bool pit_needed = true;
    if (_vm.irqchip()) {
        uint8_t imr1 = 0xFF;
        _pics.io(kPic1Data, true, imr1);
        pit_needed = ((imr1 & (1u << kIrqTimer)) == 0u) || !_ioapic_timer_masked;
    }
    if (pit_needed) {
        const uint64_t pit_due = _pit.next_irq();
        if (pit_due < due) due = pit_due;
    }
    if (_rtc.next_irq() < due) due = _rtc.next_irq();
    if (_sound && _sound->due() < due) due = _sound->due();
    _next_tick_ns.store(due);
    return due;
}

void Machine::lines_changed() {
    OptionalGuard guard(_apic ? &_mutex : nullptr);
    update_lines();
}

void Machine::mouse_irq(bool on) {
    OptionalGuard guard(_apic ? &_mutex : nullptr);
    _mouse_irq = on;
    update_lines();
}

void Machine::fpu_error() {
    OptionalGuard guard(_apic ? &_mutex : nullptr);
    set_irq(kIrqFpu, true);
    const bool pending = _pics.pending();
    if (_apic) {
        const bool was = __atomic_exchange_n(&_pic_pending, pending, __ATOMIC_SEQ_CST);
        if (pending && !was) _cpus[0]->signal();
    } else {
        __atomic_store_n(&_pic_pending, pending, __ATOMIC_RELAXED);
    }
}

bool Machine::tick_slow(uint64_t now, uint64_t& due) {
    OptionalGuard guard(_apic ? &_mutex : nullptr);
    _vga_poll_count = 0, _vga_poll_seen = 0;
    __atomic_exchange_n(&_tick_pending, false, __ATOMIC_ACQ_REL);
    if (_pit.irq_due(now)) {
        // In software mode on slow hosts a wall-clock PIT tick can expire while the previous
        // IRQ0 handler is still in service. Avoid latching a back-to-back IRR edge on top of
        // an in-service IRQ0, which would otherwise re-enter immediately after PIC EOI before
        // IRET and overflow DPMI's nested interrupt stack (e.g. Jazz Jackrabbit on Atom).
        if (!(_vm.software() && !_apic && _pics.in_service(kIrqTimer))) {
            set_irq(kIrqTimer, false);
            set_irq(kIrqTimer, true);
        }
    }
    if (_rtc.tick(now)) set_irq(kIrqRtc, true);
    bool sound_ran = false;
    if (_sound && now >= _sound->due()) _sound->run(now), sound_ran = true;
    if (!_apic || sound_ran) update_lines(); // keys come without a port being used; APIC needs sound timer/DMA IRQs
    due = update_deadlines();
    const bool pending = _pics.pending();
    __atomic_store_n(&_pic_pending, pending, _apic ? __ATOMIC_RELEASE : __ATOMIC_RELAXED);
    return pending;
}

int32_t Machine::pic_ack() {
    OptionalGuard guard(_apic ? &_mutex : nullptr);
    const int32_t vector = _pics.pending() ? _pics.ack() : -1;
    __atomic_store_n(&_pic_pending, _pics.pending(), _apic ? __ATOMIC_RELEASE : __ATOMIC_RELAXED);
    return vector;
}

bool Machine::interrupt(const Interrupt& i, uint32_t shorthand, uint32_t from) {
    if (_vm.irqchip() && shorthand == 0u) {
        const uint64_t addr = kMsiAddress | (static_cast<uint64_t>(i.dest & 0xFFu) << kMsiDestShift) | (i.logical ? kMsiLogical : 0u);
        const uint32_t data = (i.vector & 0xFFu) | (static_cast<uint32_t>(i.mode) << kApicModeShift) | (i.level ? kApicLevel : 0u);
        const bool ok = _vm.msi(addr, data);
        // In-kernel VirtLapic handles EOI without exiting to userspace; do not latch IOAPIC RemoteIRR permanently.
        return i.level ? false : ok;
    }
    enum { kSelf = 1, kAll, kOthers };
    bool delivered = false;
    auto can_accept = [](Cpu* c) {
        uint64_t base = 0;
        return !c->dead() && c->lapic().msr(kMsrApicBase, true, base) && (base & kApicBaseEnable) != 0 &&
               (c->lapic().read(kApicSvr) & kApicSvrEnable) != 0;
    };
    auto deliver = [&](Cpu* c) {
        switch (i.mode) {
        case kApicFixed:
        case kApicLowest:
            if (!can_accept(c)) return false;
            if (c->lapic().raise(i.vector, i.level)) c->signal();
            if (i.vector >= 16u && i.vector < 256u) delivered = true;
            return i.mode == kApicLowest;
        case kApicNmi: c->nmi(); delivered = true; break;
        case kApicInit: c->init(); delivered = true; break;
        case kApicStartup: c->startup(i.vector); delivered = true; break;
        default: break;
        }
        return false;
    };
    if (!shorthand && !i.logical && i.dest < _cpus.size() && _cpus[i.dest]->lapic().id() == i.dest) {
        (void)deliver(_cpus[i.dest]);
        return delivered;
    }
    for (Cpu* c : _cpus) {
        const uint32_t id = c->lapic().id();
        if (!(shorthand == kSelf ? id == from : shorthand == kAll || (shorthand == kOthers ? id != from : c->lapic().accepts(i.dest, i.logical)))) continue;
        if (deliver(c)) return delivered;
    }
    return delivered;
}

void Machine::end_of_interrupt(uint32_t vector) {
    Guard guard(_mutex);
    _ioapic.end_of_interrupt(vector);
}

void Machine::message(uint64_t address, uint32_t data) {
    if ((address & kMsiAddressMask) != kMsiAddress) return;
    if (_vm.irqchip()) {
        (void)_vm.msi(address, data);
        return;
    }
    interrupt({.dest = static_cast<uint32_t>(address >> kMsiDestShift) & 0xFFu, .vector = data & 0xFFu, .mode = static_cast<ApicMode>((data & kApicModeMask) >> kApicModeShift),
               .logical = (address & kMsiLogical) != 0, .level = false});
}

void Machine::cpu_halted() {
    for (const Cpu* c : _cpus)
        if (!c->dead()) return;
    stop(Stop::kHalted);
}

// --- Memory and ports ---

uint64_t Machine::device_load(uint64_t gpa, uint32_t bytes) {
    if (bytes > 8u) bytes = 8u;
    uint64_t v = 0;
    if (in_window(gpa)) {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        for (uint32_t i = 0; i < bytes; ++i) v |= static_cast<uint64_t>(in_window(gpa + i) ? _vga.load(static_cast<uint32_t>(gpa + i - Vga::kWindow)) : 0xFFu) << i * 8u;
        return v;
    }
    if (gpa - kIoApicBase < kIoApicBytes && _apic) {
        Guard guard(_mutex);
        return _ioapic.read(static_cast<uint32_t>(gpa - kIoApicBase));
    }
    if (_pflash.contains(gpa, bytes)) {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        return _pflash.read(gpa, bytes);
    }
    if (gpa >= 0xB0000000ull && gpa < 0xB1000000ull) {
        for (uint32_t i = 0; i < bytes; i += 4) {
            uint32_t part = 0;
            _pci.ecam(static_cast<uint32_t>(gpa - 0xB0000000ull + i), true, bytes - i < 4 ? bytes - i : 4, part);
            v |= static_cast<uint64_t>(part) << i * 8u;
        }
        return v;
    }
    for (uint32_t i = 0; i < bytes; i += 4) {
        uint32_t part = 0;
        if (!_pci.memory(gpa + i, true, bytes - i < 4 ? bytes - i : 4, part)) return ~0ull;
        v |= static_cast<uint64_t>(part) << i * 8u;
    }
    return v;
}

bool Machine::copy_to_guest(uint64_t gpa, const void* src, uint64_t len) {
    if (!len) return true;
    if (!vga_planes_overlap(gpa, len)) return _vm.copy_to(gpa, src, len);
    const auto* const bytes = static_cast<const uint8_t*>(src);
    uint64_t pos = 0;
    if (gpa < Vga::kWindow) {
        const uint64_t pre = Vga::kWindow - gpa;
        if (!_vm.copy_to(gpa, bytes, pre)) return false;
        pos += pre;
    }
    const uint64_t win_start = gpa + pos - Vga::kWindow;
    const uint64_t win_avail = Vga::kPlane - win_start;
    const uint64_t win_len = (len - pos) < win_avail ? (len - pos) : win_avail;
    if (win_len) {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        _vga.store_copy(static_cast<uint32_t>(win_start), bytes + pos, static_cast<uint32_t>(win_len));
        pos += win_len;
    }
    if (pos < len) return _vm.copy_to(gpa + pos, bytes + pos, len - pos);
    return true;
}

bool Machine::copy_from_guest(uint64_t gpa, void* dst, uint64_t len) {
    if (!len) return true;
    if (!vga_planes_overlap(gpa, len)) {
        const uint8_t* const p = _vm.at(gpa, len);
        if (!p) return false;
        memcpy(dst, p, len);
        return true;
    }
    auto* const bytes = static_cast<uint8_t*>(dst);
    uint64_t pos = 0;
    if (gpa < Vga::kWindow) {
        const uint64_t pre = Vga::kWindow - gpa;
        const uint8_t* const p = _vm.at(gpa, pre);
        if (!p) return false;
        memcpy(bytes, p, pre);
        pos += pre;
    }
    const uint64_t win_start = gpa + pos - Vga::kWindow;
    const uint64_t win_avail = Vga::kPlane - win_start;
    const uint64_t win_len = (len - pos) < win_avail ? (len - pos) : win_avail;
    if (win_len) {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        for (uint64_t i = 0; i < win_len; ++i)
            bytes[pos + i] = _vga.load(static_cast<uint32_t>(win_start + i));
        pos += win_len;
    }
    if (pos < len) {
        const uint8_t* const p = _vm.at(gpa + pos, len - pos);
        if (!p) return false;
        memcpy(bytes + pos, p, len - pos);
    }
    return true;
}

void Machine::device_store(uint64_t gpa, uint32_t bytes, uint64_t v) {
    if (bytes > 8u) bytes = 8u;
    if (in_window(gpa)) {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        for (uint32_t i = 0; i < bytes && in_window(gpa + i); ++i) _vga.store(static_cast<uint32_t>(gpa + i - Vga::kWindow), static_cast<uint8_t>(v >> i * 8u));
    } else if (gpa - kIoApicBase < kIoApicBytes && _apic) {
        bool wake_timer = false;
        {
            Guard guard(_mutex);
            const uint32_t at = static_cast<uint32_t>(gpa - kIoApicBase);
            const uint32_t val = static_cast<uint32_t>(v);
            _ioapic.write(at, val);
            if (at == kIoApicSelect) {
                _ioapic_sel = val & 0xFFu;
            } else if (at == kIoApicWindow && _ioapic_sel == kIoApicRegEntries + kTimerPin * 2u) {
                const bool masked = (val & kIoApicMasked) != 0u;
                if (masked != _ioapic_timer_masked) {
                    _ioapic_timer_masked = masked;
                    update_deadlines();
                    if (!masked) {
                        request_tick();
                        wake_timer = true;
                    }
                }
            }
        }
        if (wake_timer) _cpus[0]->signal();
    } else if (_pflash.contains(gpa, bytes)) {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        _pflash.write(gpa, bytes, static_cast<uint32_t>(v));
    } else if (gpa >= 0xB0000000ull && gpa < 0xB1000000ull) {
        for (uint32_t i = 0; i < bytes; i += 4) {
            uint32_t part = static_cast<uint32_t>(v >> i * 8u);
            _pci.ecam(static_cast<uint32_t>(gpa - 0xB0000000ull + i), false, bytes - i < 4 ? bytes - i : 4, part);
        }
    } else {
        for (uint32_t i = 0; i < bytes; i += 4) {
            uint32_t part = static_cast<uint32_t>(v >> i * 8u);
            _pci.memory(gpa + i, false, bytes - i < 4 ? bytes - i : 4, part);
        }
    }
}

bool Machine::update_window() {
    using View = Vga::View;
    const View view = _vga.view(), was = _view;
    if (view == was && (view != View::kBank || _vga.bank() == _bank)) return false;
    const bool ram = view == View::kRam || view == View::kChained, was_ram = was == View::kRam || was == View::kChained;
    if (was == View::kChained && view == View::kPlanes) _vga.unchain(_vm.at(Vga::kWindow, Vga::kPlane));
    _view = view, _bank = _vga.bank();
    bool ok = true;
    if (view == View::kBank) ok = _vm.show(Vga::kWindow, Vbe::kBank, _vga.vbe().memory(), uint64_t{_bank} * Vbe::kBank);
    else if (ram != was_ram || was == View::kBank) ok = _vm.map(Vga::kWindow, Vga::kPlane, ram);
    if (!ok) {
        fprintf(stderr, "vrtl: the kernel cannot map the VGA's memory\n");
        stop(Stop::kError);
    } else if (view == View::kChained && was == View::kPlanes) {
        _vga.chain(_vm.at(Vga::kWindow, Vga::kPlane));
    }
    return true;
}

// The ACPI timer and power registers
bool Machine::power_io(uint16_t port, bool in, uint32_t size, uint32_t& v, uint64_t& now) {
    if (port < kAcpiEvent || port >= kAcpiTimer + 4u) return false;
    if (port == kAcpiControl && !in && (v & kAcpiCntSleep)) stop(Stop::kPowerOff);
    if (port == kAcpiEvent + 2u && !in) _power_enable = static_cast<uint16_t>(v);
    if (!in) return true;
    if (!now) now = now_ns();
    const uint64_t seconds = now / 1'000'000'000u;
    v = 0;
    if (port == kAcpiControl) v = kAcpiCntSciEnable;
    else if (port == kAcpiEvent + 2u) v = _power_enable;
    else if (port >= kAcpiTimer) v = static_cast<uint32_t>(seconds * kAcpiTimerHz + now % 1'000'000'000u * kAcpiTimerHz / 1'000'000'000u) >> (port - kAcpiTimer) * 8u;
    if (size < 4) v &= (1u << size * 8u) - 1u;
    return true;
}

bool Machine::port_io(uint16_t port, bool in, uint32_t size, uint32_t& v, uint64_t now) {
    if (size > 4u) size = 4u;
    if (in) v = 0xFFFFFFFFu; // nothing there
    if ((_pci.size() != 0u || (port >= 0xCF8u && port <= 0xCFFu)) && _pci.io(port, in, size, v)) return false;
    const bool vga_status_in = in && size == 1u && (port == kVgaStatus || port == kVgaStatus - (kVgaColorFirst - kVgaFirst));
    const bool is_vga = Vga::has(port) && (size == 1u || Vga::has(static_cast<uint16_t>(port + size - 1u)));
    bool window_changed = false;
    {
        OptionalGuard guard(_apic ? &_mutex : nullptr);
        if (!vga_status_in) _vga_poll_count = 0, _vga_poll_seen = 0;
        if (!is_vga) {
            if (power_io(port, in, size, v, now)) return false;
            uint64_t fw_gpa = 0, fw_len = 0;
            if (_fw_cfg.io(port, in, size, v, _vm, &fw_gpa, &fw_len)) {
                if (fw_len && _vm.software())
                    for (Cpu* c : _cpus) c->interpreter().jit().invalidate_range(fw_gpa, fw_len);
                return false;
            }
            if (Ide::has(port) && _ide.io(port, in, size, v)) {
                update_lines();
                return false;
            }
        }
        bool vga_touched = false, other_touched = false, uart_touched = false, pit_touched = false, deadline_touched = false;
        _sound_port_event = 0;
        for (uint32_t i = 0; i < size; ++i) {
            const uint16_t p = static_cast<uint16_t>(port + i);
            uint8_t b = static_cast<uint8_t>(v >> i * 8u);
            const bool is_opl_out = !in && sb_port_enabled(p) && Sb16::is_opl(p);
            const bool is_spk_out = !in && (p == kPort61 || p == kPitCh1 || p == kPitCh2 || p == kLpt1Base ||
                                            (p == kPitCmd && ((b >> 6) != 0u || (b & kPitLowHigh) == kPitLatch)));
            const bool is_fast_audio_out = is_opl_out || is_spk_out;
            const uint64_t prev_sound_due = (is_fast_audio_out && _sound) ? _sound->due() : 0u;
            if (!port_byte(p, in, b, now)) continue;
            if (in) v = (v & ~(0xFFu << i * 8u)) | static_cast<uint32_t>(b) << i * 8u;
            if (Vga::has(p)) {
                if (!in && _vga.may_change_window(p)) vga_touched = true;
            } else if (is_fast_audio_out) {
                if (_sound && _sound->due() != prev_sound_due) other_touched = true, deadline_touched = true;
            } else if (has_gus() && Gus::has(p)) {
                if (_sound_port_event & 1u) other_touched = true;
                if (_sound_port_event & 2u) other_touched = true, deadline_touched = true;
                _sound_port_event = 0;
            } else if (Dma::has(p)) {
                if (_sound_port_event & 1u) other_touched = true;
                if (_sound_port_event & 2u) other_touched = true, deadline_touched = true;
                _sound_port_event = 0;
                if (!in && !Dma::is_clear_flipflop(p, in)) {
                    other_touched = true;
                    if (_sound) deadline_touched = true;
                }
            } else if (!(in && ((p >= kPitCh0 && p <= kPitCmd) || p == kPort61 ||
                                p == kPic1Cmd || p == kPic1Data || p == kPic2Cmd || p == kPic2Data ||
                                p == kPs2Stat || p == kLpt1Base + 1u ||
                                (_sound && ((Sb16::is_opl(p) && !_sound->opl_timers_active()) ||
                                            p == Sb16::kBase + hw::kSbDspWrite || p == Sb16::kBase + hw::kSbDspRead ||
                                            p == Sb16::kBase + hw::kSbMixerAddr || p == Sb16::kBase + hw::kSbMixerData)))) &&
                       p != kGameport &&
                       !(!in && p == kPitCmd && ((b & kPitLowHigh) == kPitLatch || (b & kPitReadBack) == kPitReadBack)) &&
                       !(!in && _sound && p == Sb16::kBase + hw::kSbMixerAddr)) {
                other_touched = true;
                if (p >= kCom1 && p < kCom1 + kUartRegs) uart_touched = true;
                if ((p >= kPitCh0 && p <= kPitCmd) || (_vm.irqchip() && (p == kPic1Cmd || p == kPic1Data))) pit_touched = true;
                if (!in && ((p >= kPitCh0 && p <= kPitCmd) || p == kPort61 || p == kCmosData ||
                            (_vm.irqchip() && (p == kPic1Cmd || p == kPic1Data)) ||
                            (_sound && (Sb16::has(p) || p == kLpt1Base)))) deadline_touched = true;
            }
        }
        window_changed = vga_touched && !in && update_window();
        if (other_touched) {
            update_lines();
            if (deadline_touched) {
                update_deadlines();
                request_tick();
            }
            if (_apic) {
                if (uart_touched && (_uart.waiting() || (_full && _uart.room()))) _waker.wake();
                if ((pit_touched || deadline_touched) && !in) _cpus[0]->signal(); // it waits for the timer/sound deadline
            }
        }
    }
    if (vga_status_in && _firmware && !_apic && !_vga.colors_by_line()) {
        // Vertical-retrace spin-wait relief: once hblank (bit 0) has toggled both 0 and 1 while vblank (bit 3)
        // stayed constant, the guest is waiting for vblank, not hblank. Sleep/yield so snd-srv & gpu-srv run freely.
        const bool retrace = (v & kVgaStatusRetrace) != 0u, blank = (v & kVgaStatusBlank) != 0u;
        if (retrace != _vga_poll_retrace) {
            _vga_poll_retrace = retrace, _vga_poll_count = 1, _vga_poll_seen = blank ? 2u : 1u;
        } else {
            _vga_poll_seen |= blank ? 2u : 1u;
            // Keep timer checks responsive between status polling loops for a few frames.
            if (++_vga_poll_count == 16u) _vga_poll_until = (now ? now : now_ns()) + 50'000'000u;
            if (_vga_poll_count >= 16u && _vga_poll_seen == 3u && !irq_pending()) {
                const uint64_t poll_now = now ? now : now_ns();
                uint64_t target = _vga.retrace_edge(poll_now);
                const uint64_t next_t = next_tick_ns();
                if (next_t < target) target = next_t;
                if (_next_frame < target) target = _next_frame;
                if (poll_now >= next_t || poll_now >= _next_frame) {
                    _vga_poll_break = true;
                    _vga_poll_count = 0;
                } else if (target > poll_now + 1'500'000u) {
                    // Wake 1 ms early so host scheduler jitter never overshoots VBlank or delays PIT/SB16 IRQs.
                    const uint64_t ms = (target - poll_now - 1'000'000u) / 1'000'000u;
                    poll(nullptr, 0, static_cast<int>(ms > 10u ? 10u : ms));
                    _vga_poll_count = 0;
                    _port_slept = true;
                    const uint64_t after = now_ns();
                    if (after >= next_t || after >= _next_frame) _vga_poll_break = true;
                } else if (target > poll_now + 1'000'000u && (_vga_poll_count & 15u) == 0u) {
                    usleep(0);
                    _port_slept = true;
                }
            }
        }
    }
    return window_changed;
}

bool Machine::port_byte(uint16_t port, bool in, uint8_t& v, uint64_t& now) {
    auto get_now = [&]() -> uint64_t {
        if (!now) now = now_ns();
        return now;
    };
    if (port >= 0x100u) {
        if (Vga::has(port)) {
            const uint64_t t = _vga.needs_now(port, in) ? get_now() : 0;
            _vga.io(port, in, v, t);
            return true;
        }
        if (sb_port_enabled(port)) {
            if (in && port == Sb16::kBase + 0x0Cu) {
                v = 0x7Fu;
                return true;
            }
            if (in && Sb16::is_opl(port) && !_sound->opl_timers_active()) {
                v = 0;
                return true;
            }
            const uint64_t t = (!in && Sb16::is_opl(port) && !Sb16::is_opl_data(port)) ? 0u : get_now();
            _sound->io(port, in, v, t);
            return true;
        }
        if (has_gus() && Gus::has(port)) {
            bool wake = false;
            {
                Guard ag(_sound->mutex());
                const bool was_active = _gus.active();
                const bool was_irq = _gus.irq();
                const uint32_t was_line = _gus.irq_line();
                const uint64_t t = _gus.needs_now(port, in) ? get_now() : 0;
                _gus.io(port, in, v, _dma, t);
                const bool dl = _gus.take_deadline_changed();
                const bool irq_chg = _gus.irq() != was_irq || _gus.irq_line() != was_line;
                if (!in && !was_active && _gus.active()) {
                    _sound->notify_extra_locked(t ? t : get_now()), wake = true;
                    _sound_port_event |= 3u;
                } else if (dl || irq_chg) {
                    _sound->refresh_due_locked();
                    if (irq_chg) _sound_port_event |= 1u;
                    if (dl) _sound_port_event |= 2u;
                }
            }
            if (wake) _sound->wake_worker();
            return true;
        }
        if (port >= kCom1 && port < kCom1 + kUartRegs) {
            _uart.io(port - kCom1, in, v);
            return true;
        }
        if (Fdc::has(port)) {
            if (_sound) {
                Guard ag(_sound->mutex());
                if (_fdc.io(port, in, v, _dma)) return true;
            } else if (_fdc.io(port, in, v, _dma)) {
                return true;
            }
        }
        if (port == kGameport) {
            if (!_gameport) { if (in) v = 0xffu; return true; }
            const uint64_t t = get_now();
            if (!in) _joy_start = t;
            else {
                // Centered analog joystick discharges in ~550 us; buttons bits 7..4 active-low (1 = unpressed).
                const uint8_t axes = _joy_start && t >= _joy_start && (t - _joy_start) < 550'000u ? 0x0Fu : 0x00u;
                v = static_cast<uint8_t>(0xF0u | axes);
            }
            return true;
        }
        if (port >= kLpt1Base && port <= kLpt1Base + 2u) {
            if (port == kLpt1Base) {
                if (in) v = _lpt_data;
                else {
                    _lpt_data = v;
                    if (has_speaker()) _sound->covox_write(v, get_now());
                }
            } else if (port == kLpt1Base + 1u) {
                if (in) v = 0xDFu; // printer/Disney Sound Source ready (not busy, FIFO not full)
            } else {
                if (in) v = _lpt_ctrl;
                else _lpt_ctrl = v;
            }
            return true;
        }
        if (!in && port == kAcpiResetPort && (v & 4u)) stop(Stop::kReset);
        return false;
    }
    if (_pics.io(port, in, v)) return true;
    if (port == kPort61 || (port >= kPitCh0 && port <= kPitCmd)) {
        const uint64_t t = get_now();
        const bool spk = has_speaker();
        const bool lock_spk = spk && !in &&
            (port == kPort61 || port == kPitCh2 ||
             (port == kPitCmd && (v >> 6) == 2u && (v & kPitLowHigh) != kPitLatch && (v & kPitReadBack) != kPitReadBack));
        bool ok = false;
        bool wake_spk = false;
        if (lock_spk) {
            Guard ag(_sound->mutex());
            ok = _pit.io(port, in, v, t);
            if (ok && _pit.take_speaker_touched()) wake_spk = _sound->notify_speaker_locked(t);
        } else {
            ok = _pit.io(port, in, v, t);
            if (ok && !in && spk && _pit.take_speaker_touched()) _sound->notify_speaker(t);
            else if (ok && !in) (void)_pit.take_speaker_touched();
        }
        if (wake_spk) _sound->wake_worker();
        return ok;
    }
    if (port == kPs2Data || port == kPs2Stat) {
        _ps2.io(port, in, v);
        if (_ps2.reset()) stop(Stop::kReset);
        return true;
    }
    if (Dma::has(port)) {
        if (_sound && !Dma::is_clear_flipflop(port, in) && _sound->dma_active()) {
            Guard ag(_sound->mutex());
            if (Dma::affects_channel(port, in, _sound->dma_channel())) {
                const bool was_irq = _sound->irq();
                _sound->sync_dma_locked(get_now(), !in);
                if (_sound->irq() != was_irq) _sound_port_event |= 3u;
            }
            _dma.io(port, in, v);
        } else {
            _dma.io(port, in, v);
        }
        return true;
    }
    if (port == kCmosIndex || port == kCmosData) {
        _rtc.io(port, in, v, get_now());
        return true;
    }
    if (port == kPort92) {
        if (in) v = _port92;
        else _port92 = v;
        if (!in && (v & 1u)) stop(Stop::kReset);
        return true;
    }
    if (port == kFpuBusy) {
        if (!in) set_irq(kIrqFpu, false);
        return true;
    }
    return false;
}

void Machine::start_devices() {
    uint64_t now = 0;
    auto out = [this, &now](uint16_t port, uint8_t v) { port_byte(port, false, v, now); };
    constexpr uint8_t kMasterBase = 0x08, kSlaveBase = 0x70;
    out(kPic1Cmd, kPicIcw1 | kPicIcw1Icw4), out(kPic1Data, kMasterBase), out(kPic1Data, 1u << kPicCascadeIrq), out(kPic1Data, 1);
    out(kPic2Cmd, kPicIcw1 | kPicIcw1Icw4), out(kPic2Data, kSlaveBase), out(kPic2Data, kPicCascadeIrq), out(kPic2Data, 1);
    out(kPic1Data, static_cast<uint8_t>(~(1u << kIrqTimer | 1u << kIrqKbd | 1u << kPicCascadeIrq)));
    out(kPitCmd, 0x36), out(kPitCh0, 0), out(kPitCh0, 0); // 18.2 Hz
    _rtc.set_memory(_vm.ram_size());
    _ps2.enable();
    update_deadlines();
    request_tick();
}

} // namespace vrtl
