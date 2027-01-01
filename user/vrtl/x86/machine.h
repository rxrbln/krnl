// vrtl: the PC around the virtual CPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "console.h"
#include "cpu.h"
#include "devices.h"
#include "dma.h"
#include "fw_cfg.h"
#include "gus.h"
#include "ide.h"
#include "image.h"
#include "ioapic.h"
#include "kvm_clock.h"
#include "pci.h"
#include "pflash.h"
#include "pic.h"
#include "pit.h"
#include "ps2.h"
#include "rtc.h"
#include "sb16.h"
#include "stop.h"
#include "screen.h"
#include "sync.h"
#include "uart.h"
#include "vga.h"
#include "vm.h"

#include <memory>

namespace vrtl {

// Services of a BIOS in the host: an OUT to this port calls it.
class Machine;
class Mouse;
constexpr uint16_t kFirmwarePort = 0xE5, kVideoPort = 0xE6; // the latter for the code of VBE that programs call in protected mode
class Firmware {
public:
    virtual void service(Machine& machine, abi::x86::VmRegs& regs) = 0;
    virtual void video_service(Machine& machine, abi::x86::VmRegs& regs, uint8_t function) = 0;
    virtual void type(Machine& machine, uint8_t c) = 0; // a byte of the terminal, which is the keyboard
    virtual bool room(Machine& machine) const = 0;      // for such a byte
    virtual uint32_t guest_tsc_khz(uint32_t khz) const { return khz; }
    virtual Mouse* mouse() { return nullptr; }          // its driver for the pointer of the screen
    // Protected mode in ring 3 (kVmCapUser32), where the CPU leaves all interrupts and exceptions to the firmware
    virtual bool protected_mode() const { return false; }
    virtual bool takes(uint32_t /*vector*/) const { return false; }
    virtual uint32_t vm86_run_flags() const { return 0u; }
    virtual void interrupt(abi::x86::VmRegs& /*regs*/, uint32_t /*vector*/) {}
    virtual void fault(abi::x86::VmRegs& /*regs*/, uint32_t /*vector*/, uint32_t /*error*/) {}
    // Linux user-mode ABI: guest memory lives inside a bounded host arena.
    virtual bool linux_user() const { return false; }
    virtual uint8_t* user_host_base() const { return nullptr; }
    virtual uint64_t user_arena_size() const { return 0; }
    virtual bool user_exception(abi::x86::VmRegs&, uint32_t, uint32_t, bool = false) { return false; }
    virtual bool user_syscall(Machine& /*machine*/, abi::x86::VmRegs& /*regs*/, bool /*mode64*/) { return false; }
    // Optional fast path for kVmExitVmmcall that avoids get_regs()/set_regs() kernel round-trips.
    // Returns 1 if handled (run.rax / run.flags updated), 0 to fall back to full get_regs/user_syscall/set_regs, -1 to stop.
    virtual int  user_syscall_fast(Machine& /*machine*/, abi::x86::VmRun& /*run*/) { return 0; }
    virtual uint32_t user_run_limit_us() const { return 0; }
    virtual bool user_timer_due() const { return true; }
    virtual bool user_timer(Machine&, abi::x86::VmRegs&) { return false; }
    virtual bool user_segment(uint16_t /*sel*/, abi::x86::VmSeg& /*out*/) const { return false; }
    virtual bool audio_active() const { return false; }
    virtual void mix_audio(int32_t* /*stereo_accum*/, size_t /*frames*/, uint32_t /*rate*/) {}

protected:
    ~Firmware() = default;
};

// A message to local APICs
struct Interrupt {
    uint32_t dest, vector;
    hw::ApicMode mode;
    bool logical, level;
};

class Machine final : public IrqSink {
public:
    using Stop = vrtl::Stop;
    using enum vrtl::Stop;
    static const char* stop_name(Stop s) { return vrtl::stop_name(s); }

    // With one CPU and no local APIC, which only DOS programs do with
    Machine(Vm& vm, Console& console, PciBus& pci, Firmware* firmware = nullptr, Screen* screen = nullptr);
    ~Machine();
    bool set_cpus(uint32_t n); // with local APICs and ACPI, for a kernel; prints why not
    void translate(bool on);
    void add_sound(uint32_t mask = kSoundAllIsa); // attach selected ISA sound hardware (SB16/OPL3/MPU-401/GUS/speaker)
    bool has_sound() const { return _sound != nullptr; }
    bool has_sb16() const { return _sound && (_sound_mask & kSoundSb16) != 0u; }
    bool has_gus() const { return _sound && (_sound_mask & kSoundGus) != 0u; }
    bool has_adlib() const { return _sound && (_sound_mask & (kSoundSb16 | kSoundAdlib)) != 0u; }
    bool has_mpu401() const { return _sound && (_sound_mask & (kSoundSb16 | kSoundMpu401)) != 0u; }
    bool has_speaker() const { return _sound && (_sound_mask & (kSoundSb16 | kSoundSpeaker)) != 0u; }
    bool sb_port_enabled(uint16_t port) const {
        if (!_sound) return false;
        if (port >= hw::kAdLibBase && port < hw::kAdLibBase + hw::kOplPorts) return has_adlib();
        if (Mpu401::has(port)) return has_mpu401();
        if (port >= Sb16::kBase && port < Sb16::kBase + hw::kSbPorts) return has_sb16();
        return false;
    }
    Sb16* sound() { return _sound.get(); }
    bool single_irq_pending() const { return _sound && _sound->single_irq_pending(); }
    Ide& ide() { return _ide; }
    Fdc& fdc() { return _fdc; }
    Gus& gus() { return _gus; }
    Pflash& pflash() { return _pflash; }
    FwCfg& fw_cfg() { return _fw_cfg; }
    bool boot_pflash(const char* path, bool read_only = true);
    void disable_gameport() { _gameport = false; }
    bool gameport() const { return _gameport; }
    void set_cycles(uint32_t per_ms) { _cycles_per_ms = per_ms; }
    uint32_t cycles_per_ms() const { return _cycles_per_ms; }

    // Runs the guest until it stops; the registers of the first CPU have been set.
    Stop run();
    void stop(Stop why); // from any thread; the first reason counts
    bool stopped() const { return __atomic_load_n(&_stop, __ATOMIC_RELAXED) != Stop::kNone; }

    Vm& vm() { return _vm; }
    Firmware* firmware() { return _firmware; }
    Ps2& ps2() {
        request_tick();
        return _ps2;
    }
    Vga& vga() { return _vga; }
    void vga_write_dac_bulk(const uint8_t* src, uint32_t count) {
        if (_apic) _mutex.lock();
        _vga.write_dac_bulk(src, count);
        if (_apic) _mutex.unlock();
    }
    bool screen_shown() const { return _screen && _screen->shows(_vga); }
    void wait(); // HLT of DOS
    uint32_t cpus() const { return static_cast<uint32_t>(_cpus.size()); }
    Cpu& cpu(uint32_t i) { return *_cpus[i]; }
    bool has_apic() const { return _apic; }
    bool has_irqchip() const { return _vm.irqchip(); }
    uint32_t calibrate_tsc() {
        if (!_tsc_khz) _tsc_khz = measure_tsc_khz();
        return _tsc_khz;
    }
    uint32_t tsc_khz() const { return _firmware ? _firmware->guest_tsc_khz(_tsc_khz) : _tsc_khz; }
    const KvmClock& clock() const { return _clock; }

    // Memory of a device, or of nothing, and the ports; true if the devices' memory has changed its place
    // The VGA, if the page at gpa has its planes and only one thread uses the machine: no lock is needed then.
    Vga* planes(uint64_t gpa) { return !_apic && in_window(gpa) ? &_vga : nullptr; }
    bool vga_planes_overlap(uint64_t gpa, uint64_t len) const {
        return _view == Vga::View::kPlanes && len != 0 && gpa < Vga::kWindow + Vga::kPlane &&
               (gpa >= Vga::kWindow || len > Vga::kWindow - gpa);
    }
    bool copy_to_guest(uint64_t gpa, const void* src, uint64_t len);
    bool copy_from_guest(uint64_t gpa, void* dst, uint64_t len);
    bool device(uint64_t gpa) const { return in_window(gpa) || _pflash.contains(gpa, 1) || (gpa >= 0xB0000000ull && gpa < 0xB1000000ull) || (gpa >= _vm.ram_low_size() && !_vm.at(gpa, 1)); }
    uint64_t device_load(uint64_t gpa, uint32_t bytes);
    void device_store(uint64_t gpa, uint32_t bytes, uint64_t v);
    bool port_io(uint16_t port, bool in, uint32_t size, uint32_t& v, uint64_t now = 0);
    bool update_window(); // after a change of the VGA's registers

    // Interrupts. shorthand and from as an APIC's command has them
    bool interrupt(const Interrupt& i, uint32_t shorthand = 0, uint32_t from = 0);
    void end_of_interrupt(uint32_t vector);
    void message(uint64_t address, uint32_t data) override;
    void lines_changed() override;
    void fpu_error();
    void mouse_irq(bool on); // of the firmware's mouse driver
    bool tick(uint64_t now, uint64_t& due) { // the timer; true if the 8259A have an interrupt
        const uint64_t next = _next_tick_ns.load();
        if (now < next && !__atomic_load_n(&_tick_pending, __ATOMIC_ACQUIRE)) {
            due = next;
            return __atomic_load_n(&_pic_pending, __ATOMIC_ACQUIRE);
        }
        return tick_slow(now, due);
    }
    void request_tick() { __atomic_store_n(&_tick_pending, true, __ATOMIC_RELEASE); }
    void wake_vcpu_irq() {
        __atomic_store_n(&_tick_pending, true, __ATOMIC_RELEASE);
        if (_apic) lines_changed();
        else if (!_vm.software()) _vm.kick(0);
    }
    bool vga_polling() const { return !_apic && _vga_poll_until != 0; }
    // Only the single-threaded PC loop can read channel 0 without the machine lock.
    uint64_t retrace_pit_ns(uint64_t now) const { return !_apic && now < _vga_poll_until ? _pit.next_irq() : kNever; }
    uint64_t next_tick_ns() const { return _next_tick_ns.load(); }
    bool pic_pending() const { return __atomic_load_n(&_pic_pending, __ATOMIC_ACQUIRE); }
    bool irq_pending() const { return __atomic_load_n(&_pic_pending, __ATOMIC_ACQUIRE) || __atomic_load_n(&_tick_pending, __ATOMIC_ACQUIRE); }
    void set_dpmi_int31_hooked(bool hooked) { _dpmi_int31_hooked = hooked; }
    bool take_port_slept() {
        const bool s = _port_slept;
        _port_slept = false;
        return s;
    }
    bool take_poll_break() {
        const bool b = _vga_poll_break;
        _vga_poll_break = false;
        return b;
    }
    int32_t pic_ack();                      // its vector, or -1
    void cpu_halted();                      // for ever, unless another one wakes it

    void start_devices(); // sets them up as a BIOS does
    void flush_output();
    Mutex& device_mutex() { return _mutex; }

private:
    // Input is polled for this often while a DOS program runs
    static constexpr uint64_t kInputNs = 10'000'000, kFrameNs = 1'000'000'000 / 60;
    uint64_t frame_interval_ns() const {
        const uint64_t v = _vga.frame_ns();
        constexpr uint64_t kMinNs = 1'000'000'000 / 75, kMaxNs = 1'000'000'000 / 30;
        return v >= kMinNs && v <= kMaxNs ? v : kFrameNs;
    }

    void run_alone();
    void run_cpus();
    void take_input(int ms); // waiting for it up to ms (-1: until there is some)
    void show_frame(uint64_t now, bool force_poll = false);
    bool in_window(uint64_t gpa) const { return _view == Vga::View::kPlanes && gpa - Vga::kWindow < Vga::kPlane; }
    bool port_byte(uint16_t port, bool in, uint8_t& v, uint64_t& now);
    bool power_io(uint16_t port, bool in, uint32_t size, uint32_t& v, uint64_t& now);
    void set_irq(uint32_t irq, bool on);
    void update_lines();
    uint64_t update_deadlines();
    bool tick_slow(uint64_t now, uint64_t& due);

    // 64-bit atomic timestamp without emitting x87 fildll/fistpll on 32-bit x86 (single-writer seqlock on 32-bit).
    struct AtomicU64 {
        uint64_t load() const {
            if constexpr (sizeof(uintptr_t) == 4) {
                for (;;) {
                    const uint32_t s0 = __atomic_load_n(&seq, __ATOMIC_ACQUIRE);
                    if (s0 & 1u) continue;
                    const uint32_t l = lo, h = hi;
                    __atomic_thread_fence(__ATOMIC_ACQUIRE);
                    if (__atomic_load_n(&seq, __ATOMIC_RELAXED) == s0) return (static_cast<uint64_t>(h) << 32) | l;
                }
            } else {
                return __atomic_load_n(&val, __ATOMIC_ACQUIRE);
            }
        }
        void store(uint64_t v) {
            if constexpr (sizeof(uintptr_t) == 4) {
                const uint32_t s = __atomic_load_n(&seq, __ATOMIC_RELAXED);
                __atomic_store_n(&seq, s + 1u, __ATOMIC_RELAXED);
                __atomic_thread_fence(__ATOMIC_RELEASE);
                lo = static_cast<uint32_t>(v);
                hi = static_cast<uint32_t>(v >> 32);
                __atomic_store_n(&seq, s + 2u, __ATOMIC_RELEASE);
            } else {
                __atomic_store_n(&val, v, __ATOMIC_RELEASE);
            }
        }
        alignas(8) uint64_t val = 0;
        uint32_t seq = 0, lo = 0, hi = 0;
    };

    Vm& _vm;
    Console& _console;
    PciBus& _pci;
    Firmware* _firmware;
    Screen* _screen;
    usr::Vec<Cpu*> _cpus;
    Mutex _mutex; // for the devices below. Threads of PCI devices take it after their own.
    Pics _pics;
    IoApic _ioapic{*this};
    Pit _pit;
    Uart _uart{_console};
    Ps2 _ps2;
    Rtc _rtc;
    Dma _dma{_vm};
    Gus _gus;
    Ide _ide;
    Fdc _fdc;
    Pflash _pflash;
    FwCfg _fw_cfg;
    std::unique_ptr<Sb16> _sound;
    Vga _vga;
    Waker _waker; // of the thread of the console
    Vga::View _view = Vga::View::kRam; // at Vga::kWindow
    uint32_t _bank = 0;
    bool _mouse_irq = false;
    bool _apic = false, _pic_pending = false, _tick_pending = true, _full = false; // _full: input waits for room in the UART
    uint8_t _port92 = 2; // A20 is open
    uint16_t _power_enable = 0;
    uint64_t _vga_poll_until = 0;
    uint32_t _vga_poll_count = 0;
    uint8_t _vga_poll_seen = 0, _screen_state = 0xFFu;
    bool _vga_poll_retrace = false, _vga_poll_break = false;
    bool _ioapic_timer_masked = true, _dpmi_int31_hooked = false, _port_slept = false;
    uint32_t _ioapic_sel = 0;
    uint64_t _next_frame = kNever, _next_text_poll = 0;
    AtomicU64 _next_tick_ns{};
    uint32_t _tsc_khz = 0, _cycles_per_ms = 0;
    bool _gameport = true;
    uint64_t _joy_start = 0;
    uint32_t _sb_irq_line = 5, _gus_irq_line = 11, _sound_mask = 0;
    uint8_t _sound_port_event = 0;
    uint8_t _lpt_data = 0x80, _lpt_ctrl = 0x0C;
    KvmClock _clock;
    Stop _stop = Stop::kNone;
};

// Load a guest and set the registers for its entry; print why they cannot.
constexpr unsigned long kMaxMib = 65536; // up to 64 GiB (> 3 GiB splits RAM above the 3..4 GiB PCI hole)
constexpr unsigned long kMaxCpus = 254; // with 8 bits of an APIC ID
bool can_run_kernel(Vm& vm, uint32_t cpus); // prints why not
bool load_kernel(Vm& vm, const Image& kernel, const Image& initrd, const char* cmdline);

constexpr uint64_t kRealMemory = 0x110000; // what real mode can address

} // namespace vrtl
