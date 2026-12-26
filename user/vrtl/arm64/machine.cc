// vrtl: the AArch64 machine: its devices and what it loads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"

#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"

namespace vrtl::arm64 {

namespace {

// Linux's boot image header (Documentation/arch/arm64/booting.rst); images without a size are those before Linux 3.17
constexpr size_t kImageTextOffset = 8, kImageSize = 16, kImageMagic = 56;
constexpr uint32_t kImageMagicValue = 0x644D5241; // "ARM\x64"
constexpr uint64_t kOldTextOffset = 0x80000, kMaxTree = 0x200000;

} // namespace

Machine::Machine(Vm& vm, Console& console, PciBus& pci, uint32_t cpus)
    : Board(vm, console, pci) {
    static_assert(kPciIrq + PciBus::kLines <= kLines);
    for (uint32_t i = 0; i < cpus; ++i) _cpus.push_back(std::make_unique<Vcpu>(*this, vm, i));
}

bool Machine::load(const Image& kernel, const Image& initrd, const char* cmdline) {
    if (!_vm.caps().counter_hz) return fputs("vrtl: the kernel does not tell the frequency of the counter\n", stderr), false;
    if (!_vm.create_irq_chip(kGicDistributor, gic_v3() ? kGicRedistributors : kGicCpu, kLines))
        return fputs("vrtl: the kernel has no interrupt controller for guests on this machine\n", stderr), false;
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
        if (magic != kImageMagicValue) return fputs("vrtl: the kernel is neither an ELF file nor an AArch64 Linux image\n", stderr), false;
        if (!bytes) offset = kOldTextOffset;
        const uint64_t span = bytes > kernel.size ? bytes : kernel.size;
        if (offset > _vm.ram_size() || span > _vm.ram_size() - offset) return fputs("vrtl: the kernel does not fit the memory\n", stderr), false;
        entry = kRam + offset, end = entry + span;
        if (!_vm.copy_to(entry, kernel.data, kernel.size)) return fputs("vrtl: the kernel does not fit the memory\n", stderr), false;
    }
    const std::vector<uint8_t> tree = device_tree(cmdline, initrd);
    uint64_t tree_at = 0;
    if (tree.size() > kMaxTree) return fputs("vrtl: the device tree is too large\n", stderr), false;
    if (!place(end, initrd, tree, tree_at)) return false;
    for (uint32_t i = 1; i < cpus(); ++i)
        if (!_vm.add_vcpu()) return fputs("vrtl: no more CPUs\n", stderr), false;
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

// The kernel has the controller: it hears of the lines that change
void Machine::set_line(uint32_t irq, bool on) {
    if (_levels[irq - hw::gic::kPrivate] == on) return;
    _levels[irq - hw::gic::kPrivate] = on;
    _vm.set_irq(irq, on);
}

void Machine::update_lines() {
    set_line(kUartIrq, _uart.irq());
    bool lines[PciBus::kLines];
    pci_lines(lines);
    for (uint32_t i = 0; i < PciBus::kLines; ++i) set_line(kPciIrq + i, lines[i]);
}

uint64_t Machine::device(uint64_t gpa, bool write, uint32_t bytes, uint64_t v) {
    if (gpa - kUart < kUartBytes) return uart_io(static_cast<uint32_t>(gpa - kUart), write, static_cast<uint8_t>(v));
    if (gpa - kRtc < kRtcBytes) {
        if (write) return 0;
        static constexpr uint8_t kPl031Id[8] = {0x31, 0x10, 0x04, 0x00, 0x0D, 0xF0, 0x05, 0xB1};
        const uint32_t off = static_cast<uint32_t>(gpa - kRtc);
        if (off == 0x000u) return static_cast<uint32_t>(time(nullptr));
        if (off == 0x00Cu) return 1u; // RTCCR enabled
        if (off >= 0xFE0u && off < 0x1000u && (off & 3u) == 0u) return kPl031Id[(off - 0xFE0u) >> 2];
        return 0;
    }
    return pci_io(gpa, kEcam, kPorts, write, bytes, static_cast<uint32_t>(v));
}

} // namespace vrtl::arm64
