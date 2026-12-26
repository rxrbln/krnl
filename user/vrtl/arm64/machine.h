// vrtl: the AArch64 machine around the CPUs: memory, the kernel's GIC, a 16550 and PCI, described by a device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "board.h"
#include "vcpu.h"

#include "hw/arm_gic.h"
#include "hw/uart16550.h"

#include <memory>
#include <vector>

namespace vrtl::arm64 {

class Machine final : public Board {
public:
    using Stop = vrtl::Stop;
    static const char* stop_name(Stop s) { return vrtl::stop_name(s); }

    // Where things are, as far as it goes as on QEMU's virt machine, which kernels know
    static constexpr uint64_t kRam = 0x40000000, kGicDistributor = 0x08000000, kGicCpu = 0x08010000, kGicRedistributors = 0x080A0000, kUart = 0x09000000, kRtc = 0x09010000;
    static constexpr uint64_t kUartBytes = hw::kUartRegs, kRtcBytes = 0x1000, kEcam = 0x3F000000, kPorts = 0x3EFF0000;
    static constexpr uint32_t kPciMemory = 0x10000000;
    static constexpr uint8_t kUartIrq = 33, kPciIrq = 35; // interrupts of the GIC, where the shared ones begin at 32
    static constexpr uint32_t kLines = 64;                // all of them
    // As many CPUs as the kernel's controller has: a GICv3 has room for its redistributors up to the UART; 0 without one
    static uint32_t max_cpus(const abi::VmCaps& caps) {
        constexpr uint32_t kRoom = static_cast<uint32_t>((kUart - kGicRedistributors) / hw::gic::kREnd);
        return caps.caps & abi::kVmCapGicV3 ? (caps.max_vcpus < kRoom ? caps.max_vcpus : kRoom) : caps.caps & abi::kVmCapGicV2 ? abi::kVmGicV2Cpus : 0;
    }

    Machine(Vm& vm, Console& console, PciBus& pci, uint32_t cpus);
    // Puts the kernel, the initial RAM disk and the device tree into memory, and CPU 0 at the entry; prints why not.
    bool load(const Image& kernel, const Image& initrd, const char* cmdline);

    uint32_t cpus() const { return static_cast<uint32_t>(_cpus.size()); }
    Vcpu& cpu(uint32_t i) { return *_cpus[i]; }
    uint64_t count_offset() const { return _count_offset; } // the virtual counters of the CPUs began at 0 with the machine

    // For the CPUs: a load or store of a device, or of nothing
    uint64_t device(uint64_t gpa, bool write, uint32_t bytes, uint64_t v);

private:
    std::vector<uint8_t> device_tree(const char* cmdline, const Image& initrd) const;
    bool start_cpus() override;
    void signal_cpus() override;
    void join_cpus() override;
    void update_lines() override;
    void set_line(uint32_t irq, bool on);
    bool gic_v3() const { return _vm.caps().caps & abi::kVmCapGicV3; }

    std::vector<std::unique_ptr<Vcpu>> _cpus;
    std::vector<bool> _levels = std::vector<bool>(kLines - hw::gic::kPrivate); // of the shared interrupts, as the kernel has them
    uint64_t _count_offset = Vcpu::count();
};

} // namespace vrtl::arm64
