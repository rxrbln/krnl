// vrtl: CFI parallel NOR flash (pflash01) for UEFI / OVMF firmware images
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace vrtl {

// Maps a BIOS / OVMF flash image at the top of the 4 GiB physical address space (0x100000000 - size).
// Supports standard Intel/QEMU CFI query (0x98), status register (0x70/0x50), block erase (0x20/0xD0),
// and byte/word programming (0x10/0x40) for writable NVRAM variable stores.
class Pflash {
public:
    bool load(const char* path, bool read_only = true);
    bool empty() const { return _data.empty(); }
    uint64_t base() const { return _base; }
    uint64_t size() const { return static_cast<uint64_t>(_data.size()); }
    bool contains(uint64_t gpa, uint32_t bytes) const {
        return !_data.empty() && gpa >= _base && gpa - _base < _data.size() && bytes <= _data.size() - (gpa - _base);
    }

    uint32_t read(uint64_t gpa, uint32_t bytes);
    void write(uint64_t gpa, uint32_t bytes, uint32_t v);

private:
    enum Mode : uint8_t { kArray, kStatus, kCfiQuery, kReadId, kProgram, kEraseConfirm };

    uint8_t cfi_byte(uint32_t offset) const;

    std::vector<uint8_t> _data;
    uint64_t _base = 0;
    bool _read_only = true;
    Mode _mode = kArray;
    uint8_t _status = 0x80; // ready
    int _fd = -1;
};

} // namespace vrtl
