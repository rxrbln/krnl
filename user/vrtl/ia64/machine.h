// vrtl: Intel IA-64 virtual machine (ia64-vpc platform, IOSAPIC, Local SAPIC, UART, RTC, PCIe ECAM, PAL/SAL/ACPI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "board.h"
#include "iosapic.h"
#include "vcpu.h"

#include <memory>
#include <vector>

namespace vrtl::ia64 {

class Machine final : public Board {
public:
    using Stop = vrtl::Stop;
    static const char* stop_name(Stop s) { return vrtl::stop_name(s); }

    // Memory map matching hal/ia64/vpc/hal.cc and standard IA-64 ACPI/SAPIC layouts
    static constexpr uint64_t kRam            = 0x0000000000000000ULL;
    static constexpr uint64_t kMaxMib         = 3072u;
    static constexpr uint64_t kKernelLoadBase = 0x0000000000100000ULL;
    static constexpr uint64_t kIosapicBase    = 0x0000000080110000ULL;
    static constexpr uint64_t kLocalSapicBase = 0x00000000FEE00000ULL;
    static constexpr uint64_t kRtcBase        = 0x00000000FFEF0000ULL;
    static constexpr uint64_t kUartBase       = 0x00000047F0000000ULL;
    static constexpr uint64_t kPciEcamBase    = 0x0000007FF0000000ULL;
    static constexpr uint64_t kPciIoBase      = 0x0000800010000000ULL;
    static constexpr uint64_t kAcpiPmIoOff    = 0x2000ULL;
    static constexpr uint32_t kPciMmioBase    = 0xC0000000u;
    static constexpr uint8_t  kUartIrq        = 4u;
    static constexpr uint8_t  kPciIrqBase     = 16u;

    Machine(Vm& vm, Console& console, PciBus& pci, uint32_t cpus);

    bool load(const Image& kernel, const Image& initrd, const char* cmdline);
    uint32_t cpus() const { return static_cast<uint32_t>(_cpus.size()); }
    PciBus& pci() { return _pci; }

    // Handle guest MMIO load/store to UART, IOSAPIC, Local SAPIC IPI, RTC, ACPI PM, PCI ECAM/MMIO/IO.
    uint64_t device(uint64_t gpa, bool write, uint32_t bytes, uint64_t val);

    // MSI/MSI-X delivery into Local SAPIC
    void message(uint64_t addr, uint32_t data) override;

private:
    bool load_kernel(const Image& kernel, uint64_t& entry, uint64_t& end);
    bool start_cpus() override;
    void signal_cpus() override;
    void join_cpus() override;
    void update_lines() override;

    void deliver_irq(const Iosapic::Delivery& d);

    std::vector<std::unique_ptr<Vcpu>> _cpus;
    Iosapic  _iosapic{};
    uint64_t _entry_iip = kKernelLoadBase;
    bool     _uart_level = false;
    bool     _pci_levels[PciBus::kLines]{};
};

} // namespace vrtl::ia64
