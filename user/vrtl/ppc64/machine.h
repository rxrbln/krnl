// vrtl: the PowerPC 64 sPAPR machine: memory, XICS, VTY, RTAS and PCI, described by a device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "board.h"
#include "spapr.h"

#include <memory>
#include <vector>

namespace vrtl::ppc64 {

class Machine final : public Board {
public:
    using Stop = vrtl::Stop;
    static const char* stop_name(Stop s) { return vrtl::stop_name(s); }

    // Guest physical address layout (contiguous RAM up to 3 GiB, PCI windows above)
    static constexpr uint64_t kRam = 0;
    static constexpr unsigned long kMaxMib = Vm::kPciHole >> 20; // 3072 MiB
    static constexpr uint64_t kPhbBuid = 0x800000020000000ull;
    static constexpr uint32_t kPciMmio = 0xC0000000u, kPciMmioBytes = 0x10000000u;
    static constexpr uint64_t kPciIo = 0xD0000000ull;
    static constexpr uint8_t kPciIrqBase = 1;
    static constexpr uint32_t kRtasSize = 0x10000u;

    Machine(Vm& vm, Console& console, PciBus& pci, uint32_t cpus);

    // Loads 64-bit ELF (BE or LE) or flat kernel, RTAS stub, initrd, FDT, and starts CPU 0.
    bool load(const Image& kernel, const Image& initrd, const char* cmdline);

    uint32_t cpus() const { return static_cast<uint32_t>(_cpus.size()); }
    Vcpu& cpu(uint32_t i) { return *_cpus[i]; }
    Xics& xics() { return _xics; }
    Mutex& lock() { return _mutex; }
    void sync_irqs_locked();

    // Device MMIO/IO access (le = true for little-endian value order, false for big-endian)
    uint64_t mmio(uint64_t gpa, bool write, uint32_t bytes, uint64_t v, bool le);
    void pci_config(uint32_t ecam_at, bool in, uint32_t bytes, uint32_t& v) { _pci.ecam(ecam_at, in, bytes, v); }
    size_t vty_read(uint8_t out[16]);

    uint64_t lpcr() const { return __atomic_load_n(&_lpcr, __ATOMIC_SEQ_CST); }
    void set_lpcr_bits(uint64_t mask, uint64_t val, uint32_t caller);
    uint64_t process_table() const { return __atomic_load_n(&_process_table, __ATOMIC_SEQ_CST); }
    void set_process_table(uint64_t pt) { __atomic_store_n(&_process_table, pt, __ATOMIC_SEQ_CST); }

private:
    bool load_kernel(const Image& kernel, uint64_t& entry, uint64_t& end, bool& guest_le);
    std::vector<uint8_t> device_tree(const char* cmdline, const Image& initrd, uint64_t rtas_base) const;
    bool start_cpus() override;
    void signal_cpus() override;
    void join_cpus() override;
    void update_lines() override;

    std::vector<std::unique_ptr<Vcpu>> _cpus;
    Xics _xics;
    uint64_t _lpcr = 0;
    uint64_t _process_table = 0;
};

} // namespace vrtl::ppc64
