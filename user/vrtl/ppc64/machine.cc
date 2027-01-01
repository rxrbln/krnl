// vrtl: the PowerPC 64 sPAPR machine: kernel loader, device tree and MMIO/IRQ routing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "abi/elf.h"
#include "abi/endian.h"
#include "hw/ppc_radix.h"
#include "libc/stdio.h"
#include "libc/string.h"

namespace vrtl::ppc64 {

namespace {

constexpr uint32_t kPhandleXics = 1;
constexpr uint32_t kDefaultTbHz = 512'000'000u;

uint32_t high(uint64_t v) { return FdtWriter::high(v); }
uint32_t low(uint64_t v) { return FdtWriter::low(v); }

uint64_t bswap_n(uint64_t v, uint32_t bytes) {
    if (bytes == 2u) return abi::bswap16(static_cast<uint16_t>(v));
    if (bytes == 4u) return abi::bswap32(static_cast<uint32_t>(v));
    if (bytes == 8u) return abi::bswap64(v);
    return v & 0xFFu;
}

} // namespace

Machine::Machine(Vm& vm, Console& console, PciBus& pci, uint32_t cpus) : Board(vm, console, pci), _xics(cpus) {
    uint8_t ier = hw::kUartIerRx;
    _uart.io(hw::kUartIer, false, ier);
    for (uint32_t i = 0; i < cpus; ++i) _cpus.push_back(std::make_unique<Vcpu>(*this, vm, i));
}

void Machine::set_lpcr_bits(uint64_t mask, uint64_t val, uint32_t caller) {
    uint64_t cur = __atomic_load_n(&_lpcr, __ATOMIC_SEQ_CST);
    for (;;) {
        const uint64_t next = (cur & ~mask) | (val & mask);
        if (__atomic_compare_exchange_n(&_lpcr, &cur, next, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) break;
    }
    for (uint32_t i = 0; i < cpus(); ++i)
        if (i != caller) _cpus[i]->notify_lpcr();
}

void Machine::sync_irqs_locked() {
    for (uint32_t i = 0; i < cpus(); ++i) _cpus[i]->set_external(_xics.pending(i));
}

bool Machine::load_kernel(const Image& kernel, uint64_t& entry, uint64_t& end, bool& guest_le) {
    constexpr uint64_t kVirtMask = ~0xC000000000000000ull;
    constexpr uint8_t kElfClass64 = 2, kElfDataLsb = 1, kElfDataMsb = 2;
    constexpr uint16_t kEmPpc64 = 21;

    if (kernel.size >= 64u && memcmp(kernel.data, "\x7F" "ELF", 4) == 0 && kernel.data[4] == kElfClass64 &&
        (kernel.data[5] == kElfDataLsb || kernel.data[5] == kElfDataMsb)) {
        guest_le = kernel.data[5] == kElfDataLsb;
        auto rd16 = [&](size_t off) { return guest_le ? abi::rd_le16(kernel.data + off) : abi::rd_be16(kernel.data + off); };
        auto rd32 = [&](size_t off) { return guest_le ? abi::rd_le32(kernel.data + off) : abi::rd_be32(kernel.data + off); };
        auto rd64 = [&](size_t off) { return guest_le ? abi::rd_le64(kernel.data + off) : abi::rd_be64(kernel.data + off); };

        const uint16_t machine = rd16(18), phentsize = rd16(54), phnum = rd16(56);
        const uint64_t e_entry = rd64(24), phoff = rd64(32);
        if (machine != kEmPpc64 || phentsize < 56u || phoff > kernel.size || phnum > (kernel.size - phoff) / phentsize)
            return fputs("vrtl: unsupported PowerPC 64 ELF kernel\n", stderr), false;

        entry = e_entry & kVirtMask;
        end = 0;
        for (uint16_t i = 0; i < phnum; ++i) {
            const size_t ph = static_cast<size_t>(phoff + static_cast<uint64_t>(i) * phentsize);
            const uint32_t p_type = rd32(ph + 0);
            const uint64_t p_offset = rd64(ph + 8), p_vaddr = rd64(ph + 16), p_paddr = rd64(ph + 24);
            const uint64_t p_filesz = rd64(ph + 32), p_memsz = rd64(ph + 40);
            if (p_type != abi::elf::kPtLoad || !p_memsz) continue;
            const uint64_t pa = p_paddr & kVirtMask;
            if (p_filesz > p_memsz || p_offset > kernel.size || p_filesz > kernel.size - p_offset ||
                !_vm.zero(pa, p_memsz) || !_vm.copy_to(pa, kernel.data + p_offset, p_filesz)) {
                fprintf(stderr, "vrtl: the kernel does not fit the memory at %llx\n", static_cast<unsigned long long>(pa));
                return false;
            }
            if (pa + p_memsz > end) end = pa + p_memsz;
            if (e_entry >= p_vaddr && e_entry - p_vaddr < p_memsz) entry = (e_entry - p_vaddr) + pa;
        }
        if (end) return true;
        return fputs("vrtl: PowerPC 64 ELF has no loadable segments\n", stderr), false;
    }

    // Flat binary image loaded at GPA 0
    guest_le = !abi::is_big_endian();
    entry = 0;
    end = kernel.size;
    if (!kernel.size || !_vm.copy_to(0, kernel.data, kernel.size))
        return fputs("vrtl: the kernel does not fit the memory\n", stderr), false;
    return true;
}

std::vector<uint8_t> Machine::device_tree(const char* cmdline, const Image& initrd, uint64_t rtas_base) const {
    const uint32_t tb_hz = _vm.caps().counter_hz ? static_cast<uint32_t>(_vm.caps().counter_hz) : kDefaultTbHz;
    FdtWriter t;
    t.begin("");
    t.property("#address-cells", {2});
    t.property("#size-cells", {2});
    t.property("compatible", "ibm,pseries");
    t.property("model", "IBM pSeries (vrtl)");
    t.property("interrupt-parent", {kPhandleXics});

    // /chosen
    t.begin("chosen");
    t.property("bootargs", cmdline);
    t.property("linux,stdout-path", "/vdevice/vty@30000000");
    t.property("stdout-path", "/vdevice/vty@30000000");
    if (initrd.size) {
        const uint64_t at = initrd_at(initrd);
        t.property("linux,initrd-start", {high(at), low(at)});
        t.property("linux,initrd-end", {high(at + initrd.size), low(at + initrd.size)});
    }
    // Option Vector 5: LPAR | SPLPAR (byte 2), XICS (byte 23 = 0), Radix MMU (byte 24 = 0x40, no GTSE)
    uint8_t ov5[28]{};
    ov5[0] = 0x00, ov5[1] = 26, ov5[2] = 0xC0, ov5[24] = 0x40;
    t.bytes("ibm,architecture-vec-5", ov5, sizeof(ov5));
    t.end();

    // /memory@0
    t.begin(FdtWriter::node("memory", kRam));
    t.property("device_type", "memory");
    t.property("reg", {0, 0, high(_vm.ram_size()), low(_vm.ram_size())});
    t.end();

    // /cpus
    t.begin("cpus");
    t.property("#address-cells", {1});
    t.property("#size-cells", {0});
    uint8_t pa_features[66]{};
    pa_features[0] = 64; // length of following bytes
    pa_features[2 + 0] = 0xF6, pa_features[2 + 1] = 0x3F, pa_features[2 + 2] = 0xC7;
    pa_features[2 + 3] = 0xC0, pa_features[2 + 4] = 0x80, pa_features[2 + 5] = 0xF0;
    pa_features[2 + 6] = 0x80, pa_features[2 + 40] = 0x80; // Radix MMU
    for (uint32_t i = 0; i < cpus(); ++i) {
        t.begin(FdtWriter::node("PowerPC,POWER9", i));
        t.property("device_type", "cpu");
        t.property("reg", {i});
        t.property("status", "okay");
        t.property("cpu-version", {0x004E1200u});
        t.property("ibm,ppc-interrupt-server#s", {i});
        t.property("clock-frequency", {1'000'000'000u});
        t.property("timebase-frequency", {tb_hz});
        t.property("64-bit");
        t.property("ibm,pft-size", {0, 24});
        t.property("mmu-type", "ibm,radix");
        t.bytes("ibm,pa-features", pa_features, sizeof(pa_features));
        t.property("ibm,processor-radix-AP-encodings", {0x0000000Cu, 0xA0000010u, 0x20000015u, 0x4000001Eu});
        t.property("d-cache-block-size", {128});
        t.property("i-cache-block-size", {128});
        t.property("d-cache-size", {0x8000u});
        t.property("i-cache-size", {0x8000u});
        t.end();
    }
    t.end();

    // /interrupt-controller (XICS)
    t.begin("interrupt-controller");
    static constexpr char kXicsCompat[] = "ibm,ppc-xicp\0ibm,ppc-xics";
    t.bytes("compatible", kXicsCompat, sizeof(kXicsCompat));
    t.property("device_type", "PowerPC-External-Interrupt-Presentation");
    t.property("interrupt-controller");
    t.property("#interrupt-cells", {2});
    t.property("#address-cells", {0});
    t.property("ibm,interrupt-server-ranges", {0, cpus()});
    t.property("phandle", {kPhandleXics});
    t.property("linux,phandle", {kPhandleXics});
    t.end();

    // /vdevice/vty@30000000
    t.begin("vdevice");
    t.property("compatible", "IBM,vdevice");
    t.property("device_type", "vdevice");
    t.property("#address-cells", {1});
    t.property("#size-cells", {0});
    t.property("#interrupt-cells", {2});
    t.property("interrupt-parent", {kPhandleXics});
    t.begin("vty@30000000");
    t.property("compatible", "hvterm1");
    t.property("device_type", "serial");
    t.property("reg", {0x30000000u});
    t.property("interrupts", {Xics::kVtyIrq, 0});
    t.property("interrupt-parent", {kPhandleXics});
    t.end();
    t.end();

    // /rtas
    t.begin("rtas");
    t.property("linux,rtas-base", {static_cast<uint32_t>(rtas_base)});
    t.property("linux,rtas-entry", {static_cast<uint32_t>(rtas_base)});
    t.property("rtas-entry", {static_cast<uint32_t>(rtas_base)});
    t.property("rtas-size", {kRtasSize});
    t.property("rtas-version", {1});
    t.property("rtas-event-scan-rate", {0});
    t.property("power-off", {kRtasPowerOff});
    t.property("system-reboot", {kRtasSystemReboot});
    t.property("get-time-of-day", {kRtasGetTimeOfDay});
    t.property("ibm,read-pci-config", {kRtasReadPciConfig});
    t.property("ibm,write-pci-config", {kRtasWritePciConfig});
    t.property("read-pci-config", {kRtasReadPciConfig});
    t.property("write-pci-config", {kRtasWritePciConfig});
    t.property("start-cpu", {kRtasStartCpu});
    t.property("stop-self", {kRtasStopSelf});
    t.property("ibm,set-xive", {kRtasSetXive});
    t.property("ibm,get-xive", {kRtasGetXive});
    t.property("ibm,int-off", {kRtasIntOff});
    t.property("ibm,int-on", {kRtasIntOn});
    t.end();

    // /pci@800000020000000
    t.begin(FdtWriter::node("pci", kPhbBuid));
    static constexpr char kPciCompat[] = "IBM,python\0pci";
    t.bytes("compatible", kPciCompat, sizeof(kPciCompat));
    t.property("device_type", "pci");
    t.property("#address-cells", {3});
    t.property("#size-cells", {2});
    t.property("#interrupt-cells", {1});
    t.property("ibm,my-drc-index", {0x40000000u});
    t.property("reg", {high(kPhbBuid), low(kPhbBuid), 0, 0});
    t.property("bus-range", {0, 0});
    t.property("clock-frequency", {0x01FCA055u});
    t.property("ranges", {0x01000000u, 0, 0, high(kPciIo), low(kPciIo), 0, PciBus::kPortsEnd,
                          0x02000000u, 0, kPciMmio, 0, kPciMmio, 0, kPciMmioBytes});
    t.property("interrupt-map-mask", {PciBus::kLastSlot << 11, 0, 0, 7u});
    std::vector<uint32_t> irq_map;
    for (uint32_t slot = 1; slot <= PciBus::kLastSlot; ++slot)
        irq_map.insert(irq_map.end(), {slot << 11, 0, 0, 1u, kPhandleXics, Xics::kPciIrqBase + (slot - 1u) % PciBus::kLines, 1u});
    t.property("interrupt-map", irq_map.data(), irq_map.size());
    t.end();

    t.end();
    return t.finish();
}

bool Machine::load(const Image& kernel, const Image& initrd, const char* cmdline) {
    uint64_t entry = 0, end = 0;
    bool guest_le = false;
    if (!load_kernel(kernel, entry, end, guest_le)) return false;

    // Place the big-endian RTAS trampoline stub (mr r4, r3; li r3, 0; ori r3, r3, 0xF000; sc 1; blr) above the kernel
    const uint64_t rtas_base = (end + 0xFFFFull) & ~0xFFFFull;
    static constexpr uint32_t kRtasStub[] = {0x7C641B78u, 0x38600000u, 0x6063F000u, 0x44000022u, 0x4E800020u};
    uint8_t rtas_bytes[sizeof(kRtasStub)];
    for (size_t i = 0; i < sizeof(kRtasStub) / sizeof(kRtasStub[0]); ++i) abi::wr_be32(rtas_bytes + i * 4u, kRtasStub[i]);
    if (!_vm.zero(rtas_base, kRtasSize) || !_vm.copy_to(rtas_base, rtas_bytes, sizeof(rtas_bytes)))
        return fputs("vrtl: the memory is too small for RTAS\n", stderr), false;

    uint64_t tree_at = 0;
    if (!place(rtas_base + kRtasSize, initrd, device_tree(cmdline, initrd, rtas_base), tree_at)) return false;

    for (uint32_t i = 1; i < cpus(); ++i)
        if (!_vm.add_vcpu()) return fputs("vrtl: no more CPUs\n", stderr), false;

    __atomic_store_n(&_lpcr, guest_le ? hw::ppc::kLpcrIle : 0ull, __ATOMIC_SEQ_CST);
    return _cpus[0]->power_on(entry, tree_at);
}

bool Machine::start_cpus() {
    bool started = true;
    for (auto& c : _cpus) started = c->start() && started;
    return started;
}

void Machine::signal_cpus() {
    for (auto& c : _cpus) c->signal();
}

void Machine::join_cpus() {
    for (auto& c : _cpus) c->join();
}

void Machine::update_lines() {
    _xics.set_level(Xics::kVtyIrq, _uart.irq());
    bool lines[PciBus::kLines];
    pci_lines(lines);
    for (uint32_t i = 0; i < PciBus::kLines; ++i) _xics.set_level(Xics::kPciIrqBase + i, lines[i]);
    sync_irqs_locked();
}

size_t Machine::vty_read(uint8_t out[16]) {
    Guard guard(_mutex);
    const bool prev_irq = _uart.irq();
    const bool waited = _uart.waiting();
    size_t n = 0;
    while (n < 16u) {
        uint8_t lsr = 0;
        _uart.io(hw::kUartLsr, true, lsr);
        if (!(lsr & hw::kUartLsrDr)) break;
        uint8_t ch = 0;
        _uart.io(hw::kUartRbr, true, ch);
        out[n++] = ch;
    }
    if (_uart.irq() != prev_irq) update_lines();
    wake_console(!waited && _uart.waiting());
    return n;
}

uint64_t Machine::mmio(uint64_t gpa, bool write, uint32_t bytes, uint64_t v, bool le) {
    if (!bytes || bytes > 8u) return 0;
    if (uint8_t* p = _vm.at(gpa, bytes)) {
        if (write) {
            if (bytes == 1u) *p = static_cast<uint8_t>(v);
            else if (bytes == 2u) le ? abi::wr_le16(p, static_cast<uint16_t>(v)) : abi::wr_be16(p, static_cast<uint16_t>(v));
            else if (bytes == 4u) le ? abi::wr_le32(p, static_cast<uint32_t>(v)) : abi::wr_be32(p, static_cast<uint32_t>(v));
            else if (bytes == 8u) le ? abi::wr_le64(p, v) : abi::wr_be64(p, v);
            return 0;
        }
        if (bytes == 1u) return *p;
        if (bytes == 2u) return le ? abi::rd_le16(p) : abi::rd_be16(p);
        if (bytes == 4u) return le ? abi::rd_le32(p) : abi::rd_be32(p);
        if (bytes == 8u) return le ? abi::rd_le64(p) : abi::rd_be64(p);
        return 0;
    }

    auto pci_rw = [&](uint64_t addr, uint32_t sz, uint32_t word) -> uint32_t {
        if (addr >= kPciIo && addr - kPciIo < PciBus::kPortsEnd) {
            if (!write) word = ~0u;
            _pci.io(static_cast<uint16_t>(addr - kPciIo), !write, sz, word);
            return word;
        }
        if (!write) word = 0;
        if (!_pci.memory(addr, !write, sz, word)) word = 0;
        return word;
    };

    const uint64_t le_in = le ? v : bswap_n(v, bytes);
    uint64_t le_out = 0;
    if (bytes == 8u) {
        const uint32_t lo = pci_rw(gpa, 4u, static_cast<uint32_t>(le_in));
        const uint32_t hi = pci_rw(gpa + 4u, 4u, static_cast<uint32_t>(le_in >> 32));
        le_out = (static_cast<uint64_t>(hi) << 32) | lo;
    } else {
        le_out = pci_rw(gpa, bytes, static_cast<uint32_t>(le_in));
    }
    return write ? 0 : (le ? le_out : bswap_n(le_out, bytes));
}

} // namespace vrtl::ppc64
