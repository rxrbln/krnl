// vrtl: compact binary VM / DOS save-state snapshots (v1 DOS & v2 SMP/APIC sparse zero-RLE)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snapshot.h"

#include "clock.h"
#include "hw/apic.h"
#include "hw/i8254.h"
#include "hw/i8259.h"
#include "hw/kvm_para.h"
#include "hw/x86_regs.h"
#include "machine.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

#include <vector>

namespace vrtl {

namespace {

using namespace hw;

constexpr uint64_t kSnapMagic = 0x50414E534C545256ull; // "VRTLSNAP"
constexpr uint32_t kSnapVersionV1 = kSnapshotVersionV1;
constexpr uint32_t kVersion = kSnapshotVersionV2;
constexpr uint32_t kPage = 4096;

constexpr uint32_t kSnapV2FlagApic = 1u << 0;
constexpr uint32_t kSnapV2FlagSoftware = 1u << 1;
constexpr uint32_t kSnapFlagWide = 1u << 2; // of both: a SnapWide behind the state of each CPU

constexpr uint16_t kPageEncRaw = 0;
constexpr uint16_t kPageEncZeroRle = 1;

struct [[gnu::packed]] SnapPrefix {
    uint64_t magic;
    uint32_t version;
    uint32_t flags;
};

struct [[gnu::packed]] SnapHeaderV1Body {
    uint64_t ram_size;
    abi::x86::VmRegs regs;
    uint32_t x87_sw, x87_cw, x87_tw, mxcsr;
    uint64_t x87_st[8];
    uint8_t xmm[16][16];
};

struct [[gnu::packed]] SnapHeaderV1 {
    SnapPrefix prefix;
    SnapHeaderV1Body body;
};

struct [[gnu::packed]] SnapV2Header {
    uint64_t ram_size;
    uint32_t cpu_count;
    uint32_t tsc_khz;
    // KvmClock anchor at save time (resynced to host time on restore)
    uint64_t clock_wall_sec;
    uint64_t clock_wall_nsec;
    uint64_t clock_tsc;
    uint64_t clock_mono_ns;
    uint32_t clock_mul;
    int8_t clock_shift;
    uint8_t clock_pad[3];
    // 8259A PIC state
    uint8_t pic_elcr1, pic_elcr2;
    uint8_t pic_master_imr, pic_slave_imr;
    uint8_t pic_master_irr, pic_slave_irr;
    uint8_t pic_master_isr, pic_slave_isr;
    // 8254 PIT state
    uint8_t pit_port61;
    uint8_t pit_pad[3];
    uint16_t pit_count[3];
    uint16_t pit_pad2;
    // 82093AA I/O APIC state
    uint32_t ioapic_select;
    uint32_t ioapic_id;
    uint64_t ioapic_entries[IoApic::kPins];
};

struct [[gnu::packed]] SnapV2Cpu {
    abi::x86::VmRegs regs;
    uint32_t x87_sw, x87_cw, x87_tw, mxcsr;
    uint64_t x87_st[8];
    uint8_t xmm[16][16];
    uint64_t kernel_gs_base;
    // Per-CPU Local APIC state
    uint64_t apic_base;
    uint64_t tsc_deadline;
    uint32_t lapic_tpr, lapic_svr, lapic_ldr, lapic_dfr;
    uint32_t lapic_lvt[6];
    uint32_t lapic_timer_init, lapic_timer_div;
};

struct [[gnu::packed]] SnapWide { // the x87's registers that are no doubles
    uint16_t se[8];
    uint32_t registers;
};

struct [[gnu::packed]] SnapV2PageHdr {
    uint32_t index;
    uint16_t encoding;
    uint16_t bytes;
};

bool write_all(int fd, const void* p, size_t n) {
    const auto* b = static_cast<const uint8_t*>(p);
    while (n) {
        const ssize_t w = write(fd, b, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;
        b += w, n -= static_cast<size_t>(w);
    }
    return true;
}

bool read_all(int fd, void* p, size_t n) {
    auto* b = static_cast<uint8_t*>(p);
    while (n) {
        const ssize_t r = read(fd, b, n);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) return false;
        b += r, n -= static_cast<size_t>(r);
    }
    return true;
}

template <class Snap> void put_x87(Snap& s, SnapWide& wide, const X87& x) {
    s.x87_cw = x.cw, s.x87_sw = x.sw, s.x87_tw = x.tw;
    memcpy(s.x87_st, x.st, sizeof(x.st));
    memcpy(wide.se, x.se, sizeof(x.se));
    wide.registers = x.wide;
}

template <class Snap> void get_x87(const Snap& s, const SnapWide& wide, X87& x) {
    x.cw = static_cast<uint16_t>(s.x87_cw), x.sw = static_cast<uint16_t>(s.x87_sw);
    memcpy(x.st, s.x87_st, sizeof(x.st));
    memcpy(x.se, wide.se, sizeof(x.se));
    x.wide = static_cast<uint8_t>(wide.registers);
    x.set_tags(static_cast<uint16_t>(s.x87_tw));
}

bool page_zero(const uint8_t* p) {
    uint64_t acc = 0;
    for (size_t i = 0; i < kPage; i += 8) {
        uint64_t v = 0;
        memcpy(&v, p + i, 8);
        acc |= v;
    }
    return acc == 0;
}

// Encodes a 4 KiB page using 64-bit word zero-run skipping.
// Returns encoded byte count if strictly smaller than kPage, else 0 (use raw).
uint16_t encode_zero_rle(const uint8_t* page, uint8_t* out, size_t out_cap) {
    constexpr size_t kWords = kPage / 8u;
    size_t pos = 0;
    size_t i = 0;
    while (i < kWords) {
        uint16_t skip = 0;
        while (i < kWords) {
            uint64_t w = 0;
            memcpy(&w, page + i * 8u, 8u);
            if (w != 0u) break;
            ++skip, ++i;
        }
        if (i >= kWords) break;
        const size_t data_start = i;
        uint16_t data = 0;
        while (i < kWords) {
            uint64_t w = 0;
            memcpy(&w, page + i * 8u, 8u);
            if (w == 0u) break;
            ++data, ++i;
        }
        const size_t chunk = 4u + size_t{data} * 8u;
        if (pos + chunk >= kPage || pos + chunk > out_cap) return 0;
        memcpy(out + pos, &skip, 2u);
        memcpy(out + pos + 2u, &data, 2u);
        memcpy(out + pos + 4u, page + data_start * 8u, size_t{data} * 8u);
        pos += chunk;
    }
    return static_cast<uint16_t>(pos);
}

bool decode_zero_rle(const uint8_t* in, size_t in_len, uint8_t* page) {
    constexpr size_t kWords = kPage / 8u;
    size_t pos = 0, word = 0;
    while (pos < in_len) {
        if (in_len - pos < 4u) return false;
        uint16_t skip = 0, data = 0;
        memcpy(&skip, in + pos, 2u);
        memcpy(&data, in + pos + 2u, 2u);
        pos += 4u;
        if (word + skip > kWords) return false;
        word += skip;
        if (data == 0u || word + data > kWords) return false;
        const size_t bytes = size_t{data} * 8u;
        if (in_len - pos < bytes) return false;
        memcpy(page + word * 8u, in + pos, bytes);
        pos += bytes;
        word += data;
    }
    return pos == in_len;
}

bool get_vcpu_regs(Vm& vm, uint32_t c, abi::x86::VmRegs& r) {
    if (vm.software()) return c == 0 ? vm.get_regs(r) : false;
    return vm.call(vm.ring(), abi::kVmGetRegs, &r, c) == 0;
}

bool set_vcpu_regs(Vm& vm, uint32_t c, const abi::x86::VmRegs& r) {
    if (vm.software()) return c == 0 ? vm.set_regs(r) : false;
    return vm.call(vm.ring(), abi::kVmSetRegs, const_cast<abi::x86::VmRegs*>(&r), c) == 0;
}

uint8_t port_in8(Machine& m, uint16_t port) {
    uint32_t v = 0;
    m.port_io(port, true, 1u, v);
    return static_cast<uint8_t>(v);
}

void port_out8(Machine& m, uint16_t port, uint8_t v) {
    uint32_t w = v;
    m.port_io(port, false, 1u, w);
}

constexpr uint32_t kLapicLvtRegs[6] = {
    kApicLvtTimer, kApicLvtThermal, kApicLvtPerf, kApicLvtLint0, kApicLvtLint1, kApicLvtError,
};

void save_v2_platform(Machine& machine, SnapV2Header& h) {
    Vm& vm = machine.vm();
    h.ram_size = vm.ram_size();
    h.cpu_count = machine.cpus();
    h.tsc_khz = machine.tsc_khz();
    h.clock_mono_ns = now_ns();
    h.clock_tsc = rdtsc();
    timespec rt{};
    if (clock_gettime(CLOCK_REALTIME, &rt) == 0) {
        h.clock_wall_sec = rt.tv_sec > 0 ? static_cast<uint64_t>(rt.tv_sec) : 0u;
        h.clock_wall_nsec = rt.tv_nsec > 0 ? static_cast<uint64_t>(rt.tv_nsec) : 0u;
    }
    // Capture KvmClock anchor via its pvclock MSRs using a preserved 32-byte scratch at ram_base.
    if (uint8_t* const scratch = vm.ram_at(vm.ram_base(), sizeof(PvclockTime))) {
        uint8_t saved[sizeof(PvclockTime)];
        memcpy(saved, scratch, sizeof(saved));
        uint64_t gpa = vm.ram_base();
        if (machine.clock().msr(vm, kMsrKvmWallClock, false, gpa)) {
            PvclockWall wall{};
            memcpy(&wall, scratch, sizeof(wall));
            if (wall.sec || wall.nsec) h.clock_wall_sec = wall.sec, h.clock_wall_nsec = wall.nsec;
        }
        uint64_t sys = vm.ram_base() | kKvmSystemTimeEnable;
        if (machine.clock().msr(vm, kMsrKvmSystemTime, false, sys)) {
            PvclockTime pt{};
            memcpy(&pt, scratch, sizeof(pt));
            h.clock_tsc = pt.tsc_timestamp;
            h.clock_mul = pt.tsc_to_system_mul;
            h.clock_shift = pt.tsc_shift;
        }
        memcpy(scratch, saved, sizeof(saved));
    }
    // PIC state
    h.pic_elcr1 = port_in8(machine, kElcr1);
    h.pic_elcr2 = port_in8(machine, kElcr2);
    h.pic_master_imr = port_in8(machine, kPic1Data);
    h.pic_slave_imr = port_in8(machine, kPic2Data);
    port_out8(machine, kPic1Cmd, kPicReadIrr);
    h.pic_master_irr = port_in8(machine, kPic1Cmd);
    port_out8(machine, kPic1Cmd, kPicReadIsr);
    h.pic_master_isr = port_in8(machine, kPic1Cmd);
    port_out8(machine, kPic1Cmd, kPicReadIrr);
    port_out8(machine, kPic2Cmd, kPicReadIrr);
    h.pic_slave_irr = port_in8(machine, kPic2Cmd);
    port_out8(machine, kPic2Cmd, kPicReadIsr);
    h.pic_slave_isr = port_in8(machine, kPic2Cmd);
    port_out8(machine, kPic2Cmd, kPicReadIrr);

    // PIT state (port 0x61 + latched 16-bit counters for channels 0..2)
    h.pit_port61 = static_cast<uint8_t>(port_in8(machine, kPort61) & (kPort61Gate2 | kPort61Speaker));
    for (uint32_t ch = 0; ch < 3u; ++ch) {
        port_out8(machine, kPitCmd, static_cast<uint8_t>(pit_channel(ch) | kPitLatch));
        const uint8_t lo = port_in8(machine, static_cast<uint16_t>(kPitCh0 + ch));
        const uint8_t hi = port_in8(machine, static_cast<uint16_t>(kPitCh0 + ch));
        h.pit_count[ch] = static_cast<uint16_t>(lo | (uint16_t{hi} << 8));
    }

    // I/O APIC state
    if (machine.has_apic()) {
        h.ioapic_select = static_cast<uint32_t>(machine.device_load(kIoApicBase + kIoApicSelect, 4u));
        machine.device_store(kIoApicBase + kIoApicSelect, 4u, kIoApicRegId);
        h.ioapic_id = static_cast<uint32_t>(machine.device_load(kIoApicBase + kIoApicWindow, 4u));
        for (uint32_t pin = 0; pin < IoApic::kPins; ++pin) {
            machine.device_store(kIoApicBase + kIoApicSelect, 4u, kIoApicRegEntries + pin * 2u);
            const uint32_t lo = static_cast<uint32_t>(machine.device_load(kIoApicBase + kIoApicWindow, 4u));
            machine.device_store(kIoApicBase + kIoApicSelect, 4u, kIoApicRegEntries + pin * 2u + 1u);
            const uint32_t hi = static_cast<uint32_t>(machine.device_load(kIoApicBase + kIoApicWindow, 4u));
            h.ioapic_entries[pin] = uint64_t{lo} | (uint64_t{hi} << 32);
        }
        machine.device_store(kIoApicBase + kIoApicSelect, 4u, h.ioapic_select);
    }
}

void restore_v2_platform(Machine& machine, const SnapV2Header& h) {
    // Resync KvmClock anchor to current host realtime + TSC so guest clocks stay monotonic and valid.
    const uint32_t khz = h.tsc_khz ? h.tsc_khz : (machine.tsc_khz() ? machine.tsc_khz() : 1'000'000u);
    const_cast<KvmClock&>(machine.clock()).start(khz);

    // Clear stale PIC ISR bits, then restore ELCR + IMR
    for (int i = 0; i < 8; ++i) {
        port_out8(machine, kPic2Cmd, kPicEoi);
        port_out8(machine, kPic1Cmd, kPicEoi);
    }
    port_out8(machine, kElcr1, h.pic_elcr1);
    port_out8(machine, kElcr2, h.pic_elcr2);
    port_out8(machine, kPic1Data, h.pic_master_imr);
    port_out8(machine, kPic2Data, h.pic_slave_imr);

    // Restore PIT port 0x61 and active channels
    port_out8(machine, kPort61, static_cast<uint8_t>(h.pit_port61 & (kPort61Gate2 | kPort61Speaker)));
    for (uint32_t ch = 0; ch < 3u; ++ch) {
        if (ch == 0u || h.pit_count[ch] != 0u) {
            port_out8(machine, kPitCmd, static_cast<uint8_t>(pit_channel(ch) | kPitLowHigh | kPitSquare));
            port_out8(machine, static_cast<uint16_t>(kPitCh0 + ch), static_cast<uint8_t>(h.pit_count[ch] & 0xFFu));
            port_out8(machine, static_cast<uint16_t>(kPitCh0 + ch), static_cast<uint8_t>(h.pit_count[ch] >> 8));
        }
    }

    // Restore I/O APIC redirection table, ID, and selector
    if (machine.has_apic()) {
        machine.device_store(kIoApicBase + kIoApicSelect, 4u, kIoApicRegId);
        machine.device_store(kIoApicBase + kIoApicWindow, 4u, h.ioapic_id);
        for (uint32_t pin = 0; pin < IoApic::kPins; ++pin) {
            const uint64_t entry = h.ioapic_entries[pin];
            machine.device_store(kIoApicBase + kIoApicSelect, 4u, kIoApicRegEntries + pin * 2u + 1u);
            machine.device_store(kIoApicBase + kIoApicWindow, 4u, static_cast<uint32_t>(entry >> 32));
            machine.device_store(kIoApicBase + kIoApicSelect, 4u, kIoApicRegEntries + pin * 2u);
            machine.device_store(kIoApicBase + kIoApicWindow, 4u, static_cast<uint32_t>(entry));
        }
        machine.device_store(kIoApicBase + kIoApicSelect, 4u, h.ioapic_select);
    }
}

bool save_snapshot_v1(Machine& machine, const char* path) {
    Vm& vm = machine.vm();
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot save state %s: %s\n", path, strerror(errno)), false;

    SnapHeaderV1 h{};
    SnapWide wide{};
    h.prefix.magic = kSnapMagic;
    h.prefix.version = kSnapVersionV1;
    h.prefix.flags = 0;
    h.body.ram_size = vm.ram_size();
    h.body.mxcsr = 0x1F80u;
    h.body.x87_cw = 0x037Fu;
    h.body.x87_tw = 0xFFFFu;
    abi::x86::VmRegs regs{};
    vm.get_regs(regs), h.body.regs = regs;
    if (vm.software()) {
        const auto& st = machine.cpu(0).interpreter().state();
        h.body.mxcsr = st.sse.mxcsr;
        memcpy(h.body.xmm, st.sse.xmm, sizeof(h.body.xmm));
        put_x87(h.body, wide, st.x87);
        if (wide.registers) h.prefix.flags = kSnapFlagWide;
    }
    const uint64_t low_pages = vm.ram_low_size() / kPage;
    const uint64_t high_pages = vm.ram_high_size() / kPage;
    if (low_pages >= ~uint32_t{0} || high_pages >= ~uint32_t{0} - low_pages) {
        close(fd);
        return fprintf(stderr, "vrtl: RAM too large for snapshot format\n"), false;
    }
    bool ok = write_all(fd, &h, sizeof(h)) && (!wide.registers || write_all(fd, &wide, sizeof(wide)));
    // Sparse page stream: [uint32_t page_index] + [4096 bytes], terminated by ~0u.
    for (uint64_t i = 0; ok && i < low_pages; ++i) {
        const uint8_t* const p = vm.ram_at(vm.ram_base() + i * kPage, kPage);
        if (!p || page_zero(p)) continue;
        const uint32_t idx = static_cast<uint32_t>(i);
        ok = write_all(fd, &idx, sizeof(idx)) && write_all(fd, p, kPage);
    }
    for (uint64_t i = 0; ok && i < high_pages; ++i) {
        const uint8_t* const p = vm.ram_at(Vm::kHighRam + i * kPage, kPage);
        if (!p || page_zero(p)) continue;
        const uint32_t idx = static_cast<uint32_t>(low_pages + i);
        ok = write_all(fd, &idx, sizeof(idx)) && write_all(fd, p, kPage);
    }
    const uint32_t end_mark = ~0u;
    ok = ok && write_all(fd, &end_mark, sizeof(end_mark));
    close(fd);
    if (!ok) fprintf(stderr, "vrtl: failed writing state %s\n", path);
    return ok;
}

bool load_snapshot_v1(Machine& machine, const char* path, int fd, uint32_t flags) {
    Vm& vm = machine.vm();
    SnapHeaderV1Body h{};
    SnapWide wide{};
    if ((flags & ~kSnapFlagWide) != 0u || !read_all(fd, &h, sizeof(h)) || (flags && !read_all(fd, &wide, sizeof(wide)))) {
        close(fd);
        return fprintf(stderr, "vrtl: %s is not a valid vrtl snapshot\n", path), false;
    }
    if (h.ram_size == 0 || (h.ram_size % kPage) != 0 || h.ram_size > vm.ram_size()) {
        close(fd);
        return fprintf(stderr, "vrtl: snapshot requires %llu MiB RAM\n", static_cast<unsigned long long>(h.ram_size >> 20)), false;
    }
    if (uint8_t* const low = vm.ram_at(vm.ram_base(), vm.ram_low_size())) memset(low, 0, static_cast<size_t>(vm.ram_low_size()));
    if (vm.ram_high_size()) {
        if (uint8_t* const high = vm.ram_at(Vm::kHighRam, vm.ram_high_size())) memset(high, 0, static_cast<size_t>(vm.ram_high_size()));
    }
    const uint64_t low_pages = vm.ram_low_size() / kPage;
    const uint64_t high_pages = vm.ram_high_size() / kPage;
    const uint64_t snap_pages = h.ram_size / kPage;
    const uint64_t max_pages = (low_pages + high_pages) < snap_pages ? (low_pages + high_pages) : snap_pages;
    uint32_t idx = 0;
    uint64_t prev_idx = 0, loaded_pages = 0;
    bool have_prev = false, saw_end = false;
    while (read_all(fd, &idx, sizeof(idx))) {
        if (idx == ~0u) {
            saw_end = true;
            break;
        }
        if (idx >= max_pages || (have_prev && idx <= prev_idx) || loaded_pages >= max_pages) {
            close(fd);
            return fprintf(stderr, "vrtl: corrupt snapshot page index in %s\n", path), false;
        }
        prev_idx = idx;
        have_prev = true;
        ++loaded_pages;
        const uint64_t gpa = idx < low_pages ? (vm.ram_base() + uint64_t{idx} * kPage) : (Vm::kHighRam + uint64_t{idx - low_pages} * kPage);
        uint8_t* const dst = vm.ram_at(gpa, kPage);
        if (!dst || !read_all(fd, dst, kPage)) {
            close(fd);
            return false;
        }
    }
    close(fd);
    if (!saw_end) return fprintf(stderr, "vrtl: truncated snapshot %s\n", path), false;
    if (!vm.set_regs(h.regs)) return fprintf(stderr, "vrtl: rejected CPU registers in %s\n", path), false;
    for (uint32_t c = 0; c < machine.cpus(); ++c) {
        auto& interp = machine.cpu(c).interpreter();
        auto& st = interp.state();
        if (vm.software() && c == 0) {
            st.sse.mxcsr = h.mxcsr & 0xFFFFu;
            memcpy(st.sse.xmm, h.xmm, sizeof(h.xmm));
            get_x87(h, wide, st.x87);
        }
        st.flags = 0;
        interp.flush_tlb();
        interp.jit().invalidate_code();
    }
    return true;
}

bool load_snapshot_v2(Machine& machine, const char* path, int fd, uint32_t flags) {
    Vm& vm = machine.vm();
    SnapV2Header h{};
    if ((flags & ~(kSnapV2FlagApic | kSnapV2FlagSoftware | kSnapFlagWide)) != 0u || !read_all(fd, &h, sizeof(h))) {
        close(fd);
        return fprintf(stderr, "vrtl: %s is not a valid v2 snapshot\n", path), false;
    }
    if (h.ram_size == 0 || (h.ram_size % kPage) != 0 || h.ram_size > vm.ram_size()) {
        close(fd);
        return fprintf(stderr, "vrtl: snapshot requires %llu MiB RAM\n", static_cast<unsigned long long>(h.ram_size >> 20)), false;
    }
    if (h.cpu_count == 0 || h.cpu_count > kMaxCpus) {
        close(fd);
        return fprintf(stderr, "vrtl: invalid CPU count %u in %s\n", h.cpu_count, path), false;
    }
    if ((h.cpu_count > machine.cpus() || ((flags & kSnapV2FlagApic) && !machine.has_apic())) && !machine.set_cpus(h.cpu_count)) {
        close(fd);
        return fprintf(stderr, "vrtl: snapshot requires %u CPUs\n", h.cpu_count), false;
    }

    std::vector<SnapV2Cpu> cpus(h.cpu_count);
    std::vector<SnapWide> wide(h.cpu_count);
    for (uint32_t c = 0; c < h.cpu_count; ++c) {
        if (!read_all(fd, &cpus[c], sizeof(SnapV2Cpu)) || ((flags & kSnapFlagWide) && !read_all(fd, &wide[c], sizeof(SnapWide)))) {
            close(fd);
            return fprintf(stderr, "vrtl: truncated CPU state in %s\n", path), false;
        }
    }

    // Zero guest RAM before loading sparse non-zero pages
    if (uint8_t* const low = vm.ram_at(vm.ram_base(), vm.ram_low_size())) memset(low, 0, static_cast<size_t>(vm.ram_low_size()));
    if (vm.ram_high_size()) {
        if (uint8_t* const high = vm.ram_at(Vm::kHighRam, vm.ram_high_size())) memset(high, 0, static_cast<size_t>(vm.ram_high_size()));
    }

    const uint64_t low_pages = vm.ram_low_size() / kPage;
    const uint64_t high_pages = vm.ram_high_size() / kPage;
    const uint64_t snap_pages = h.ram_size / kPage;
    const uint64_t max_pages = (low_pages + high_pages) < snap_pages ? (low_pages + high_pages) : snap_pages;
    uint8_t rle_buf[kPage];
    SnapV2PageHdr ph{};
    uint64_t prev_idx = 0, loaded_pages = 0;
    bool have_prev = false, saw_end = false;
    while (read_all(fd, &ph, sizeof(ph))) {
        if (ph.index == ~0u) {
            saw_end = true;
            break;
        }
        if (ph.index >= max_pages || (have_prev && ph.index <= prev_idx) || loaded_pages >= max_pages) {
            close(fd);
            return fprintf(stderr, "vrtl: corrupt snapshot page index in %s\n", path), false;
        }
        prev_idx = ph.index;
        have_prev = true;
        ++loaded_pages;
        const uint64_t gpa = ph.index < low_pages ? (vm.ram_base() + uint64_t{ph.index} * kPage) : (Vm::kHighRam + uint64_t{ph.index - low_pages} * kPage);
        uint8_t* const dst = vm.ram_at(gpa, kPage);
        if (!dst) {
            close(fd);
            return false;
        }
        if (ph.encoding == kPageEncRaw) {
            if (ph.bytes != kPage || !read_all(fd, dst, kPage)) {
                close(fd);
                return fprintf(stderr, "vrtl: corrupt raw page in %s\n", path), false;
            }
        } else if (ph.encoding == kPageEncZeroRle) {
            if (ph.bytes > kPage || !read_all(fd, rle_buf, ph.bytes) || !decode_zero_rle(rle_buf, ph.bytes, dst)) {
                close(fd);
                return fprintf(stderr, "vrtl: corrupt compressed page in %s\n", path), false;
            }
        } else {
            close(fd);
            return fprintf(stderr, "vrtl: unknown page encoding %u in %s\n", ph.encoding, path), false;
        }
    }
    close(fd);
    if (!saw_end) return fprintf(stderr, "vrtl: truncated snapshot %s\n", path), false;

    for (uint32_t c = 0; c < h.cpu_count; ++c) {
        if (!set_vcpu_regs(vm, c, cpus[c].regs)) return fprintf(stderr, "vrtl: rejected CPU %u registers in %s\n", c, path), false;
        auto& cpu = machine.cpu(c);
        auto& interp = cpu.interpreter();
        auto& st = interp.state();
        st.sse.mxcsr = cpus[c].mxcsr & 0xFFFFu;
        memcpy(st.sse.xmm, cpus[c].xmm, sizeof(cpus[c].xmm));
        get_x87(cpus[c], wide[c], st.x87);
        st.kernel_gs_base = cpus[c].kernel_gs_base;
        st.flags = 0;
        interp.flush_tlb();
        interp.jit().invalidate_code();
        if (machine.has_apic()) {
            auto& lapic = cpu.lapic();
            lapic.reset();
            if (h.tsc_khz) lapic.set_tsc_khz(h.tsc_khz);
            uint64_t base = cpus[c].apic_base;
            lapic.msr(kMsrApicBase, false, base);
            lapic.write(kApicTpr, cpus[c].lapic_tpr);
            lapic.write(kApicSvr, cpus[c].lapic_svr);
            lapic.write(kApicLdr, cpus[c].lapic_ldr);
            lapic.write(kApicDfr, cpus[c].lapic_dfr);
            for (uint32_t l = 0; l < 6u; ++l) lapic.write(kLapicLvtRegs[l], cpus[c].lapic_lvt[l]);
            lapic.write(kApicTimerDiv, cpus[c].lapic_timer_div);
            if (cpus[c].lapic_timer_init) lapic.write(kApicTimerInit, cpus[c].lapic_timer_init);
            if (cpus[c].tsc_deadline) {
                uint64_t dl = cpus[c].tsc_deadline;
                lapic.msr(kMsrTscDeadline, false, dl);
            }
        }
    }
    restore_v2_platform(machine, h);
    return true;
}

} // namespace

bool save_snapshot_v2(Machine& machine, const char* path) {
    Vm& vm = machine.vm();
    const uint64_t low_pages = vm.ram_low_size() / kPage;
    const uint64_t high_pages = vm.ram_high_size() / kPage;
    if (low_pages >= ~uint32_t{0} || high_pages >= ~uint32_t{0} - low_pages) {
        return fprintf(stderr, "vrtl: RAM too large for snapshot format\n"), false;
    }
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot save state %s: %s\n", path, strerror(errno)), false;

    bool any_wide = false;
    for (uint32_t c = 0; c < machine.cpus(); ++c) any_wide |= machine.cpu(c).interpreter().state().x87.wide != 0;
    const SnapPrefix prefix{
        kSnapMagic,
        kVersion,
        (machine.has_apic() ? kSnapV2FlagApic : 0u) | (vm.software() ? kSnapV2FlagSoftware : 0u) | (any_wide ? kSnapFlagWide : 0u),
    };
    SnapV2Header h{};
    save_v2_platform(machine, h);

    bool ok = write_all(fd, &prefix, sizeof(prefix)) && write_all(fd, &h, sizeof(h));
    for (uint32_t c = 0; ok && c < h.cpu_count; ++c) {
        SnapV2Cpu sc{};
        sc.mxcsr = 0x1F80u;
        sc.x87_cw = 0x037Fu;
        sc.x87_tw = 0xFFFFu;
        abi::x86::VmRegs regs{};
        ok = get_vcpu_regs(vm, c, regs), sc.regs = regs;
        auto& cpu = machine.cpu(c);
        const auto& st = cpu.interpreter().state();
        sc.mxcsr = st.sse.mxcsr;
        memcpy(sc.xmm, st.sse.xmm, sizeof(sc.xmm));
        SnapWide wide{};
        put_x87(sc, wide, st.x87);
        sc.kernel_gs_base = st.kernel_gs_base;
        if (machine.has_apic()) {
            auto& lapic = cpu.lapic();
            uint64_t base = 0, deadline = 0;
            lapic.msr(kMsrApicBase, true, base), sc.apic_base = base;
            lapic.msr(kMsrTscDeadline, true, deadline), sc.tsc_deadline = deadline;
            sc.lapic_tpr = lapic.read(kApicTpr);
            sc.lapic_svr = lapic.read(kApicSvr);
            sc.lapic_ldr = lapic.read(kApicLdr);
            sc.lapic_dfr = lapic.read(kApicDfr);
            for (uint32_t l = 0; l < 6u; ++l) sc.lapic_lvt[l] = lapic.read(kLapicLvtRegs[l]);
            sc.lapic_timer_init = lapic.read(kApicTimerInit);
            sc.lapic_timer_div = lapic.read(kApicTimerDiv);
        }
        ok = ok && write_all(fd, &sc, sizeof(sc)) && (!any_wide || write_all(fd, &wide, sizeof(wide)));
    }

    uint8_t rle_buf[kPage];
    auto write_page = [&](uint32_t idx, const uint8_t* p) -> bool {
        if (!p || page_zero(p)) return true;
        const uint16_t rle_len = encode_zero_rle(p, rle_buf, sizeof(rle_buf));
        if (rle_len > 0u) {
            const SnapV2PageHdr ph{idx, kPageEncZeroRle, rle_len};
            return write_all(fd, &ph, sizeof(ph)) && write_all(fd, rle_buf, rle_len);
        }
        const SnapV2PageHdr ph{idx, kPageEncRaw, static_cast<uint16_t>(kPage)};
        return write_all(fd, &ph, sizeof(ph)) && write_all(fd, p, kPage);
    };
    for (uint64_t i = 0; ok && i < low_pages; ++i) {
        ok = write_page(static_cast<uint32_t>(i), vm.ram_at(vm.ram_base() + i * kPage, kPage));
    }
    for (uint64_t i = 0; ok && i < high_pages; ++i) {
        ok = write_page(static_cast<uint32_t>(low_pages + i), vm.ram_at(Vm::kHighRam + i * kPage, kPage));
    }
    const SnapV2PageHdr end_mark{~0u, 0u, 0u};
    ok = ok && write_all(fd, &end_mark, sizeof(end_mark));
    close(fd);
    if (!ok) fprintf(stderr, "vrtl: failed writing state %s\n", path);
    return ok;
}

bool save_snapshot(Machine& machine, const char* path) {
    if (machine.cpus() == 1u && !machine.has_apic()) return save_snapshot_v1(machine, path);
    return save_snapshot_v2(machine, path);
}

bool load_snapshot(Machine& machine, const char* path) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open state %s: %s\n", path, strerror(errno)), false;
    SnapPrefix prefix{};
    if (!read_all(fd, &prefix, sizeof(prefix)) || prefix.magic != kSnapMagic) {
        close(fd);
        return fprintf(stderr, "vrtl: %s is not a valid vrtl snapshot\n", path), false;
    }
    if (prefix.version == kSnapVersionV1) return load_snapshot_v1(machine, path, fd, prefix.flags);
    if (prefix.version == kVersion) return load_snapshot_v2(machine, path, fd, prefix.flags);
    close(fd);
    return fprintf(stderr, "vrtl: unsupported snapshot version %u in %s\n", prefix.version, path), false;
}

} // namespace vrtl
