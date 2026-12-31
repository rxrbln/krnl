// vrtl: QEMU fw_cfg firmware configuration device (0x510/0x511 + DMA 0x514/0x518)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vm.h"

#include <stdint.h>
#include <string>
#include <vector>

namespace vrtl {

// Exposes machine configuration (RAM, SMP, E820, ACPI) to OVMF / SeaBIOS via QEMU's fw_cfg protocol.
class FwCfg {
public:
    static constexpr uint16_t kPortSel = 0x510, kPortData = 0x511, kPortDmaHi = 0x514, kPortDmaLo = 0x518;

    void init(const Vm& vm, uint32_t cpus);
    void add_file(const char* name, const void* data, size_t size);
    bool add_acpi_from_vm(const Vm& vm);
    void add_smbios();
    bool io(uint16_t port, bool in, uint32_t size, uint32_t& v, Vm& vm, uint64_t* dma_gpa = nullptr, uint64_t* dma_len = nullptr);

private:
    struct File {
        uint16_t selector = 0;
        std::string name;
        std::vector<uint8_t> data;
    };

    const std::vector<uint8_t>* find(uint16_t sel) const;
    void do_dma(Vm& vm, uint64_t* dma_gpa, uint64_t* dma_len);
    void rebuild_dir();

    std::vector<File> _files;
    std::vector<uint8_t> _dir;
    uint16_t _sel = 0;
    uint64_t _offset = 0;
    uint64_t _dma_addr = 0;
    uint64_t _ram_size = 0;
    uint16_t _cpus = 1;
};

} // namespace vrtl
