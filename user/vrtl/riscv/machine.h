// vrtl: the RISC-V machine around the harts: memory, a PLIC, a 16550 and PCI, described by a device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "board.h"
#include "hart.h"
#include "plic.h"

#include <memory>
#include <vector>

namespace vrtl::riscv {

class Machine final : public Board {
public:
    using Stop = vrtl::Stop;
    static const char* stop_name(Stop s) { return vrtl::stop_name(s); }

    // Where things are, as far as it goes as on QEMU's virt machine, which kernels know
    static constexpr uint64_t kRam = 0x80000000, kPlic = 0x0C000000, kPlicBytes = 0x600000, kUart = 0x10000000, kUartBytes = 0x100, kRtc = 0x00101000, kRtcBytes = 0x1000;
    static constexpr uint64_t kEcam = 0x30000000, kPorts = 0x03000000;
    static constexpr uint32_t kPciMemory = 0x40000000;
    static constexpr uint8_t kUartIrq = 10, kPciIrq = 32;

    Machine(Vm& vm, Console& console, PciBus& pci, uint32_t harts);
    // Puts the kernel, the initial RAM disk and the device tree into memory, and hart 0 at the entry; prints why not.
    bool load(const Image& kernel, const Image& initrd, const char* cmdline);

    uint32_t harts() const { return static_cast<uint32_t>(_harts.size()); }
    Hart& hart(uint32_t i) { return *_harts[i]; }

    // For the harts: a load or store of a device, or of nothing
    uint64_t device(uint64_t gpa, bool write, uint32_t bytes, uint64_t v);

private:
    std::vector<uint8_t> device_tree(const char* cmdline, const Image& initrd) const;
    bool start_cpus() override;
    void signal_cpus() override;
    void join_cpus() override;
    void update_lines() override;

    std::vector<std::unique_ptr<Hart>> _harts;
    Plic _plic;
    uint32_t _rtc_high = 0;
};

} // namespace vrtl::riscv
