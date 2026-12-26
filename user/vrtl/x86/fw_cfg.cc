// vrtl: QEMU fw_cfg firmware configuration device (0x510/0x511 + DMA 0x514/0x518)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fw_cfg.h"

#include "abi/endian.h"
#include "libc/string.h"

namespace vrtl {

namespace {

constexpr uint16_t kSelSignature = 0x0000, kSelId = 0x0001, kSelRamSize = 0x0003, kSelNbCpus = 0x0005, kSelMaxCpus = 0x000F, kSelFileDir = 0x0019, kSelFileFirst = 0x0020;
constexpr uint32_t kDmaError = 1u << 0, kDmaRead = 1u << 1, kDmaSkip = 1u << 2, kDmaSelect = 1u << 3, kDmaWrite = 1u << 4;

struct [[gnu::packed]] FwCfgDmaAccess {
    uint32_t control_be;
    uint32_t length_be;
    uint64_t address_be;
};

struct [[gnu::packed]] FwCfgFileEnt {
    uint32_t size_be;
    uint16_t select_be;
    uint16_t reserved;
    char name[56];
};

struct [[gnu::packed]] E820Entry {
    uint64_t addr, len;
    uint32_t type;
};

} // namespace

void FwCfg::init(const Vm& vm, uint32_t cpus) {
    _files.clear();
    _ram_size = vm.ram_low_size();
    _cpus = static_cast<uint16_t>(cpus ? cpus : 1u);
    std::vector<E820Entry> e820;
    e820.push_back({0, vm.ram_low_size(), 1});
    if (vm.ram_high_size()) e820.push_back({Vm::kHighRam, vm.ram_high_size(), 1});
    add_file("etc/e820", e820.data(), e820.size() * sizeof(E820Entry));
    const uint32_t wait = 0;
    add_file("etc/boot-fail-wait", &wait, sizeof(wait));
}

void FwCfg::add_file(const char* name, const void* data, size_t size) {
    for (File& f : _files) {
        if (f.name == name) {
            f.data.assign(static_cast<const uint8_t*>(data), static_cast<const uint8_t*>(data) + size);
            rebuild_dir();
            return;
        }
    }
    File f{};
    f.selector = static_cast<uint16_t>(kSelFileFirst + _files.size());
    f.name = name;
    f.data.assign(static_cast<const uint8_t*>(data), static_cast<const uint8_t*>(data) + size);
    _files.push_back(std::move(f));
    rebuild_dir();
}

void FwCfg::rebuild_dir() {
    _dir.resize(4u + _files.size() * sizeof(FwCfgFileEnt));
    const uint32_t count_be = abi::cpu_to_be32(static_cast<uint32_t>(_files.size()));
    memcpy(_dir.data(), &count_be, 4);
    for (size_t i = 0; i < _files.size(); ++i) {
        FwCfgFileEnt ent{};
        ent.size_be = abi::cpu_to_be32(static_cast<uint32_t>(_files[i].data.size()));
        ent.select_be = abi::cpu_to_be16(_files[i].selector);
        const size_t n = _files[i].name.size() < 55u ? _files[i].name.size() : 55u;
        memcpy(ent.name, _files[i].name.data(), n);
        memcpy(_dir.data() + 4u + i * sizeof(FwCfgFileEnt), &ent, sizeof(ent));
    }
}

const std::vector<uint8_t>* FwCfg::find(uint16_t sel) const {
    if (sel == kSelFileDir) return &_dir;
    for (const File& f : _files)
        if (f.selector == sel) return &f.data;
    return nullptr;
}

void FwCfg::do_dma(Vm& vm) {
    uint8_t* const hdr_p = vm.at(_dma_addr, sizeof(FwCfgDmaAccess));
    if (!hdr_p) return;
    FwCfgDmaAccess acc{};
    memcpy(&acc, hdr_p, sizeof(acc));
    const uint32_t ctrl = abi::be32_to_cpu(acc.control_be);
    const uint32_t len = abi::be32_to_cpu(acc.length_be);
    const uint64_t gpa = abi::be64_to_cpu(acc.address_be);
    if (ctrl & kDmaSelect) _sel = static_cast<uint16_t>(ctrl >> 16), _offset = 0;

    uint32_t status = 0;
    if (ctrl & kDmaRead) {
        uint8_t* const dst = len ? vm.at(gpa, len) : nullptr;
        if (len && !dst) status = kDmaError;
        else {
            const uint8_t* src = nullptr;
            size_t avail = 0;
            uint8_t tmp[8]{};
            if (_sel == kSelSignature) src = reinterpret_cast<const uint8_t*>("QEMU"), avail = 4;
            else if (_sel == kSelId) { const uint32_t id = 3u; memcpy(tmp, &id, 4); src = tmp, avail = 4; }
            else if (_sel == kSelRamSize) { memcpy(tmp, &_ram_size, 8); src = tmp, avail = 8; }
            else if (_sel == kSelNbCpus || _sel == kSelMaxCpus) { memcpy(tmp, &_cpus, 2); src = tmp, avail = 2; }
            else if (const auto* f = find(_sel)) src = f->data(), avail = f->size();
            for (uint32_t i = 0; i < len; ++i) dst[i] = (src && _offset < avail) ? src[_offset++] : 0u;
        }
    } else if (ctrl & kDmaSkip) {
        _offset += len;
    } else if (ctrl & kDmaWrite) {
        status = kDmaError; // read-only config items
    }
    const uint32_t done_be = abi::cpu_to_be32(status);
    memcpy(hdr_p, &done_be, 4);
}

bool FwCfg::io(uint16_t port, bool in, uint32_t size, uint32_t& v, Vm& vm) {
    if (port == kPortSel) {
        if (!in) _sel = static_cast<uint16_t>(v), _offset = 0;
        else v = 0;
        return true;
    }
    if (port == kPortData) {
        if (in) {
            const uint8_t* src = nullptr;
            size_t avail = 0;
            uint8_t tmp[8]{};
            if (_sel == kSelSignature) src = reinterpret_cast<const uint8_t*>("QEMU"), avail = 4;
            else if (_sel == kSelId) { const uint32_t id = 3u; memcpy(tmp, &id, 4); src = tmp, avail = 4; }
            else if (_sel == kSelRamSize) { memcpy(tmp, &_ram_size, 8); src = tmp, avail = 8; }
            else if (_sel == kSelNbCpus || _sel == kSelMaxCpus) { memcpy(tmp, &_cpus, 2); src = tmp, avail = 2; }
            else if (const auto* f = find(_sel)) src = f->data(), avail = f->size();
            v = (src && _offset < avail) ? src[_offset++] : 0u;
        }
        return true;
    }
    if (port == kPortDmaHi && size == 4) {
        if (in) v = 0x51454D55u; // "QEMU" BE signature read
        else _dma_addr = (static_cast<uint64_t>(abi::be32_to_cpu(v)) << 32) | (_dma_addr & 0xFFFFFFFFull);
        return true;
    }
    if (port == kPortDmaLo && size == 4) {
        if (in) v = 0x20434647u; // " CFG" BE signature read
        else {
            _dma_addr = (_dma_addr & ~0xFFFFFFFFull) | abi::be32_to_cpu(v);
            do_dma(vm);
        }
        return true;
    }
    return false;
}

} // namespace vrtl
