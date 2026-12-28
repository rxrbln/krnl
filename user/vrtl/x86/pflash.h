// vrtl: CFI parallel NOR flash (pflash01) for UEFI / OVMF firmware images
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <memory>
#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace vrtl {

// Maps a BIOS / OVMF flash image at the top of the 4 GiB physical address space (0x100000000 - size),
// with optional split read-only CODE + read-write VARS immediately below CODE.
// Supports standard Intel/QEMU CFI query (0x98), status register (0x70/0x50), block erase (0x20/0xD0),
// single byte/word programming (0x10/0x40), and buffered write programming (0xE8/0xD0).
class Pflash {
public:
    Pflash() = default;
    ~Pflash();
    Pflash(const Pflash&) = delete;
    Pflash& operator=(const Pflash&) = delete;

    bool load(const char* path, bool read_only = true);
    bool load(const char* path, bool read_only, uint64_t top);
    bool load_vars(const char* path, bool read_only = false);
    bool empty() const { return _data.empty(); }
    bool read_only() const { return _read_only; }
    uint64_t base() const { return _base; }
    uint64_t size() const { return static_cast<uint64_t>(_data.size()); }
    const Pflash* vars() const { return _vars.get(); }
    Pflash* vars() { return _vars.get(); }
    bool contains(uint64_t gpa, uint32_t bytes) const {
        return contains_self(gpa, bytes) || (_vars && _vars->contains(gpa, bytes));
    }

    uint32_t read(uint64_t gpa, uint32_t bytes);
    void write(uint64_t gpa, uint32_t bytes, uint32_t v);

private:
    enum Mode : uint8_t {
        kArray,
        kStatus,
        kCfiQuery,
        kReadId,
        kProgram,
        kEraseConfirm,
        kBufferCount,
        kBufferData,
        kBufferConfirm,
    };

    struct BufWrite {
        size_t off = 0;
        uint8_t len = 0;
        uint32_t val = 0;
    };

    bool contains_self(uint64_t gpa, uint32_t bytes) const {
        return !_data.empty() && gpa >= _base && gpa - _base < _data.size() && bytes <= _data.size() - (gpa - _base);
    }
    uint8_t cfi_byte(uint32_t offset) const;

    std::vector<uint8_t> _data;
    std::vector<BufWrite> _buf;
    std::unique_ptr<Pflash> _vars;
    uint64_t _base = 0;
    uint32_t _buf_remaining = 0;
    bool _read_only = true;
    Mode _mode = kArray;
    uint8_t _status = 0x80; // ready
    int _fd = -1;
};

} // namespace vrtl
