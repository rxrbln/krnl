// vrtl: the RISC-V machine: its devices, its device tree and the thread of the console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"

namespace vrtl::riscv {

namespace {

constexpr uint32_t kUartClock = 1'843'200; // the 16550's usual crystal
// Linux's boot image header (Documentation/arch/riscv/boot-image-header.rst)
constexpr size_t kImageTextOffset = 8, kImageSize = 16, kImageMagic = 0x38;
constexpr uint32_t kImageMagicValue = 0x05435352; // "RSC\x05"

uint32_t high(uint64_t v) { return FdtWriter::high(v); }
uint32_t low(uint64_t v) { return FdtWriter::low(v); }
std::string node(const char* name, uint64_t at) { return FdtWriter::node(name, at); }

} // namespace

Machine::Machine(Vm& vm, Console& console, PciBus& pci, uint32_t harts) : Board(vm, console, pci), _plic(harts) {
    for (uint32_t i = 0; i < harts; ++i) _harts.push_back(std::make_unique<Hart>(*this, vm, i));
}

// What every 64-bit hart with the kernel's own user programs has; the guest may find more by itself.
std::vector<uint8_t> Machine::device_tree(const char* cmdline, const Image& initrd) const {
    const uint32_t plic = harts() + 1u; // phandles: 1 + n for the interrupt controller of hart n
    FdtWriter t;
    t.begin("");
    t.property("#address-cells", {2});
    t.property("#size-cells", {2});
    t.property("compatible", "riscv-virtio");
    t.property("model", "vrtl");

    describe_boot(t, cmdline, "/soc/" + node("serial", kUart), initrd);

    t.begin("cpus");
    t.property("#address-cells", {1});
    t.property("#size-cells", {0});
    t.property("timebase-frequency", {static_cast<uint32_t>(_vm.caps().counter_hz)});
    for (uint32_t i = 0; i < harts(); ++i) {
        static constexpr char kExtensions[] = "i\0m\0a\0f\0d\0c\0zicsr\0zifencei";
        t.begin(node("cpu", i));
        t.property("device_type", "cpu");
        t.property("reg", {i});
        t.property("status", "okay");
        t.property("compatible", "riscv");
        t.property("riscv,isa", "rv64imafdc_zicsr_zifencei");
        t.property("riscv,isa-base", "rv64i");
        t.bytes("riscv,isa-extensions", kExtensions, sizeof(kExtensions));
        t.property("mmu-type", "riscv,sv39");
        t.begin("interrupt-controller");
        t.property("#interrupt-cells", {1});
        t.property("interrupt-controller");
        t.property("compatible", "riscv,cpu-intc");
        t.property("phandle", {i + 1u});
        t.end();
        t.end();
    }
    t.end();

    t.begin("soc");
    t.property("#address-cells", {2});
    t.property("#size-cells", {2});
    t.property("compatible", "simple-bus");
    t.property("ranges");

    constexpr uint32_t kSupervisorExternal = 9;
    std::vector<uint32_t> cells;
    for (uint32_t i = 0; i < harts(); ++i) cells.insert(cells.end(), {i + 1u, kSupervisorExternal});
    t.begin(node("plic", kPlic));
    static constexpr char kPlicNames[] = "sifive,plic-1.0.0\0riscv,plic0";
    t.bytes("compatible", kPlicNames, sizeof(kPlicNames));
    t.property("reg", {high(kPlic), low(kPlic), 0, static_cast<uint32_t>(kPlicBytes)});
    t.property("#interrupt-cells", {1});
    t.property("#address-cells", {0});
    t.property("interrupt-controller");
    t.property("interrupts-extended", cells.data(), cells.size());
    t.property("riscv,ndev", {Plic::kSources - 1u});
    t.property("phandle", {plic});
    t.end();

    t.begin(node("serial", kUart));
    t.property("compatible", "ns16550a");
    t.property("reg", {high(kUart), low(kUart), 0, static_cast<uint32_t>(kUartBytes)});
    t.property("clock-frequency", {kUartClock});
    t.property("interrupts", {kUartIrq});
    t.property("interrupt-parent", {plic});
    t.end();

    t.begin(node("rtc", kRtc));
    t.property("compatible", "google,goldfish-rtc");
    t.property("reg", {high(kRtc), low(kRtc), 0, static_cast<uint32_t>(kRtcBytes)});
    t.end();

    describe_pci(t, kEcam, kPorts, [plic](std::vector<uint32_t>& map, uint32_t irq) { map.insert(map.end(), {plic, irq}); });

    t.end();
    t.end();
    return t.finish();
}

bool Machine::load(const Image& kernel, const Image& initrd, const char* cmdline) {
    if (!_vm.caps().counter_hz || _vm.caps().counter_hz > 0xFFFFFFFFu) return fputs("vrtl: the kernel does not tell the frequency of the time counter\n", stderr), false;
    uint64_t entry = 0, end = 0;
    if (!kernel.load_elf(_vm, entry, end)) {
        if (end) return false;
        uint32_t magic = 0;
        uint64_t offset = 0, bytes = 0;
        if (kernel.size > kImageMagic + sizeof(magic)) {
            memcpy(&magic, kernel.data + kImageMagic, sizeof(magic));
            memcpy(&offset, kernel.data + kImageTextOffset, sizeof(offset));
            memcpy(&bytes, kernel.data + kImageSize, sizeof(bytes));
        }
        if (magic != kImageMagicValue) return fputs("vrtl: the kernel is neither an ELF file nor a RISC-V Linux image\n", stderr), false;
        const uint64_t span = bytes > kernel.size ? bytes : kernel.size;
        if (offset > _vm.ram_size() || span > _vm.ram_size() - offset) return fputs("vrtl: the kernel does not fit the memory\n", stderr), false;
        entry = kRam + offset, end = entry + span;
        if (!_vm.copy_to(entry, kernel.data, kernel.size)) return fputs("vrtl: the kernel does not fit the memory\n", stderr), false;
    }
    uint64_t tree_at = 0;
    if (!place(end, initrd, device_tree(cmdline, initrd), tree_at)) return false;
    for (uint32_t i = 1; i < harts(); ++i)
        if (!_vm.add_vcpu()) return fputs("vrtl: no more harts\n", stderr), false;
    return _harts[0]->power_on(entry, tree_at);
}

bool Machine::start_cpus() {
    bool started = true;
    for (auto& h : _harts) started = h->start() && started;
    return started;
}

void Machine::signal_cpus() {
    for (auto& h : _harts) h->signal();
}

void Machine::join_cpus() {
    for (auto& h : _harts) h->join();
}

void Machine::update_lines() {
    _plic.set_level(kUartIrq, _uart.irq());
    bool lines[PciBus::kLines];
    pci_lines(lines);
    for (uint32_t i = 0; i < PciBus::kLines; ++i) _plic.set_level(kPciIrq + i, lines[i]);
    for (uint32_t i = 0; i < harts(); ++i) _harts[i]->set_external(_plic.output(i));
}

uint64_t Machine::device(uint64_t gpa, bool write, uint32_t bytes, uint64_t v) {
    uint32_t word = static_cast<uint32_t>(v);
    if (gpa - kUart < kUartBytes) return uart_io(static_cast<uint32_t>(gpa - kUart), write, static_cast<uint8_t>(v));
    if (gpa - kRtc < kRtcBytes) {
        if (write) return 0;
        const uint32_t off = static_cast<uint32_t>(gpa - kRtc);
        Guard guard(_mutex);
        if (off == 0x00u) {
            timespec ts{};
            clock_gettime(CLOCK_REALTIME, &ts);
            const uint64_t ns = static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ull + static_cast<uint64_t>(ts.tv_nsec);
            _rtc_high = static_cast<uint32_t>(ns >> 32);
            return static_cast<uint32_t>(ns);
        }
        if (off == 0x04u) return _rtc_high;
        return 0;
    }
    if (gpa - kPlic < kPlicBytes) {
        Guard guard(_mutex);
        if (bytes == 4) _plic.io(static_cast<uint32_t>(gpa - kPlic), !write, word);
        update_lines();
        return word;
    }
    return pci_io(gpa, kEcam, kPorts, write, bytes, word);
}

} // namespace vrtl::riscv
