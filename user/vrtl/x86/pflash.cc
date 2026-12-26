// vrtl: CFI parallel NOR flash (pflash01) for UEFI / OVMF firmware images
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pflash.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {
constexpr uint32_t kSectorSize = 4096u;
constexpr uint64_t kMaxFlash = 16ull << 20; // 16 MiB max firmware flash
} // namespace

bool Pflash::load(const char* path, bool read_only) {
    if (_fd >= 0) close(_fd), _fd = -1;
    _data.clear();
    _read_only = read_only;
    const int fd = open(path, (read_only ? O_RDONLY : O_RDWR) | O_CLOEXEC);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open firmware %s: %s\n", path, strerror(errno)), false;
    const off_t len = lseek(fd, 0, SEEK_END);
    if (len <= 0 || static_cast<uint64_t>(len) > kMaxFlash || (len & 4095) != 0) {
        close(fd);
        return fprintf(stderr, "vrtl: firmware %s must be page-aligned and <= 16 MiB\n", path), false;
    }
    _data.resize(static_cast<size_t>(len));
    size_t got = 0;
    while (got < _data.size()) {
        const ssize_t r = pread(fd, _data.data() + got, _data.size() - got, static_cast<off_t>(got));
        if (r <= 0) {
            close(fd);
            _data.clear();
            return fprintf(stderr, "vrtl: failed reading firmware %s\n", path), false;
        }
        got += static_cast<size_t>(r);
    }
    if (read_only) close(fd);
    else _fd = fd;
    _base = 0x100000000ull - _data.size();
    _mode = kArray;
    _status = 0x80;
    return true;
}

uint8_t Pflash::cfi_byte(uint32_t offset) const {
    const uint32_t idx = offset >> 1; // 16-bit bus width addressing
    uint8_t log2_size = 0;
    for (size_t s = _data.size(); s > 1; s >>= 1) ++log2_size;
    const uint32_t sectors = static_cast<uint32_t>(_data.size() / kSectorSize) - 1u;
    switch (idx) {
    case 0x10: return 'Q';
    case 0x11: return 'R';
    case 0x12: return 'Y';
    case 0x13: return 0x01; // Intel command set
    case 0x14: return 0x00;
    case 0x15: return 0x31; // primary extended table
    case 0x16: return 0x00;
    case 0x1B: return 0x45; // Vcc min
    case 0x1C: return 0x55; // Vcc max
    case 0x20: return 0x08;
    case 0x21: return 0x08;
    case 0x22: return 0x0A;
    case 0x27: return log2_size;
    case 0x28: return 0x01; // x16 device interface
    case 0x29: return 0x00;
    case 0x2A: return 0x05; // max multi-byte write 32 bytes
    case 0x2B: return 0x00;
    case 0x2C: return 0x01; // 1 erase block region
    case 0x2D: return static_cast<uint8_t>(sectors & 0xFFu);
    case 0x2E: return static_cast<uint8_t>((sectors >> 8) & 0xFFu);
    case 0x2F: return static_cast<uint8_t>((kSectorSize >> 8) & 0xFFu);
    case 0x30: return static_cast<uint8_t>((kSectorSize >> 16) & 0xFFu);
    case 0x31: return 'P';
    case 0x32: return 'R';
    case 0x33: return 'I';
    case 0x34: return '1';
    case 0x35: return '0';
    default: return 0;
    }
}

uint32_t Pflash::read(uint64_t gpa, uint32_t bytes) {
    if (!contains(gpa, bytes)) return ~0u;
    const size_t off = static_cast<size_t>(gpa - _base);
    if (_mode == kArray) {
        uint32_t v = 0;
        memcpy(&v, _data.data() + off, bytes <= 4 ? bytes : 4);
        return v;
    }
    if (_mode == kStatus) return _status;
    if (_mode == kReadId) {
        const uint32_t idx = static_cast<uint32_t>(off & 0xFFu);
        if (idx == 0) return 0x0089u; // Intel manufacturer ID
        if (idx == 2) return 0x0018u; // device ID
        return 0;
    }
    if (_mode == kCfiQuery) return cfi_byte(static_cast<uint32_t>(off & 0xFFu));
    return 0;
}

void Pflash::write(uint64_t gpa, uint32_t bytes, uint32_t v) {
    if (!contains(gpa, bytes)) return;
    const size_t off = static_cast<size_t>(gpa - _base);
    if (_mode == kProgram) {
        if (!_read_only) {
            const uint32_t n = bytes <= 4 ? bytes : 4;
            for (uint32_t i = 0; i < n; ++i) _data[off + i] &= static_cast<uint8_t>(v >> (i * 8u));
            if (_fd >= 0) (void)pwrite(_fd, _data.data() + off, n, static_cast<off_t>(off));
        }
        _status = 0x80;
        _mode = kArray;
        return;
    }
    const uint8_t cmd = static_cast<uint8_t>(v);
    if (_mode == kEraseConfirm) {
        if (cmd == 0xD0 && !_read_only) {
            const size_t blk = off & ~(size_t{kSectorSize} - 1u);
            memset(_data.data() + blk, 0xFF, kSectorSize);
            if (_fd >= 0) (void)pwrite(_fd, _data.data() + blk, kSectorSize, static_cast<off_t>(blk));
        }
        _status = 0x80;
        _mode = kStatus;
        return;
    }
    switch (cmd) {
    case 0xFF: _mode = kArray; break;
    case 0x70: _mode = kStatus; break;
    case 0x50: _status = 0x80; _mode = kArray; break;
    case 0x90: _mode = kReadId; break;
    case 0x98: _mode = kCfiQuery; break;
    case 0x10:
    case 0x40: _mode = kProgram; break;
    case 0x20: _mode = kEraseConfirm; break;
    default: _mode = kArray; break;
    }
}

} // namespace vrtl
