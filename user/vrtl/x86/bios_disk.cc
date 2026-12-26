// vrtl: the BIOS: hard disks, which are images or block devices of the host (INT 13h)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "common/disk_size.h"
#include "dos.h"

#include "hw/x86_regs.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

#include <string>

namespace vrtl {

using namespace hw;

namespace {

constexpr uint32_t kSector = 512, kPerTrack = 63, kMaxCylinders = 1024;
constexpr uint8_t kFirstDisk = 0x80;
enum : uint8_t { kOk = 0, kBadCommand = 1, kProtected = 3, kNotFound = 4, kNoDisk = 0x80 };

} // namespace

Bios::~Bios() {
    for (const Disk& d : _disks) close(d.fd);
}

bool Bios::add_disk(const char* spec) {
    constexpr std::string_view kReadOnly = ",ro";
    std::string path = spec;
    const bool read_only = path.size() > kReadOnly.size() && std::string_view(path).substr(path.size() - kReadOnly.size()) == kReadOnly;
    if (read_only) path.resize(path.size() - kReadOnly.size());
    const int fd = open(path.c_str(), (read_only ? O_RDONLY : O_RDWR) | O_CLOEXEC);
    const off_t bytes = fd < 0 ? -1 : !strncmp(path.c_str(), "/dev/blk", 8) ? static_cast<off_t>(usr::disk_bytes(path.c_str())) : lseek(fd, 0, SEEK_END);
    if (bytes < static_cast<off_t>(kSector)) {
        fprintf(stderr, "vrtl: cannot use %s as a disk: %s\n", path.c_str(), bytes < 0 ? strerror(errno) : "it is empty");
        if (fd >= 0) close(fd);
        return false;
    }
    const uint64_t sectors = static_cast<uint64_t>(bytes) / kSector;
    // 16 heads up to the 504 MiB that 1024 cylinders have with them
    _disks.push_back({fd, sectors, sectors > uint64_t{kMaxCylinders} * 16u * kPerTrack ? 255u : 16u, read_only});
    return true;
}

// Sectors from or to the program's memory, or only looked for
uint8_t Bios::disk_transfer(const Disk& d, uint64_t sector, uint32_t count, uint32_t at, int how, uint32_t& done) {
    done = 0;
    if (how == 1 && d.read_only) return kProtected;
    const uint32_t start = at;
    uint8_t status = kOk;
    for (; done < count; ++done, ++sector, at += kSector) {
        uint8_t* const p = _vm.at(at, kSector);
        if (sector >= d.sectors || !p) { status = kNotFound; break; }
        const off_t where = static_cast<off_t>(sector * kSector);
        if (how == 0 && pread(d.fd, p, kSector, where) != static_cast<ssize_t>(kSector)) { status = kNotFound; break; }
        if (how == 1 && pwrite(d.fd, p, kSector, where) != static_cast<ssize_t>(kSector)) { status = kNotFound; break; }
    }
    if (how == 0 && done && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(start, uint64_t{done} * kSector);
    return status;
}

void Bios::disk() {
    abi::x86::VmRegs& g = *_g;
    const uint8_t function = ah(), drive = static_cast<uint8_t>(g.rdx);
    const auto finish = [&](uint8_t status) {
        _disk_status = status;
        set_high(g.rax, status);
        set_flag(kEflagsCf, status != kOk);
    };
    if (function == 0x01) return set_high(g.rax, _disk_status), set_flag(kEflagsCf, _disk_status != kOk);
    if (drive < kFirstDisk || static_cast<size_t>(drive - kFirstDisk) >= _disks.size()) return finish(function == 0x00 ? kOk : drive < kFirstDisk ? kBadCommand : kNoDisk);
    const Disk& d = _disks[drive - kFirstDisk];
    const uint64_t per_cylinder = uint64_t{d.heads} * kPerTrack;
    const uint32_t cylinders = d.sectors / per_cylinder < kMaxCylinders ? static_cast<uint32_t>(d.sectors / per_cylinder) : kMaxCylinders;
    uint32_t done = 0;
    switch (function) {
    case 0x00: case 0x0C: case 0x0D: case 0x10: case 0x11: case 0x47: return finish(kOk);
    case 0x02: case 0x03: case 0x04: { // by cylinder, head and sector
        const uint32_t cl = static_cast<uint8_t>(g.rcx), cylinder = (g.rcx >> 8 & 0xFFu) | (cl & 0xC0u) << 2, head = g.rdx >> 8 & 0xFFu, sector = cl & 63u;
        if (!sector || sector > kPerTrack || head >= d.heads) return finish(kNotFound);
        const uint8_t status = disk_transfer(d, (uint64_t{cylinder} * d.heads + head) * kPerTrack + sector - 1u, al(), linear(g.es.selector, g.rbx), function - 2, done);
        set_low(g.rax, done);
        return finish(status);
    }
    case 0x08: {
        const uint32_t last = cylinders ? cylinders - 1u : 0u;
        set16(g.rcx, (last & 0xFFu) << 8 | (last >> 2 & 0xC0u) | kPerTrack);
        set16(g.rdx, (d.heads - 1u) << 8 | _disks.size());
        set16(g.rbx, 0);
        return finish(kOk);
    }
    case 0x15: { // a fixed disk of so many sectors
        const uint64_t sectors = uint64_t{cylinders} * per_cylinder;
        set16(g.rcx, static_cast<uint32_t>(sectors >> 16)), set16(g.rdx, static_cast<uint32_t>(sectors));
        _disk_status = kOk;
        set_high(g.rax, 3);
        return set_flag(kEflagsCf, false);
    }
    case 0x41: // the functions with 64-bit sector numbers are there
        if ((g.rbx & 0xFFFFu) != 0x55AAu) return finish(kBadCommand);
        set16(g.rbx, 0xAA55), set16(g.rcx, 1);
        _disk_status = kOk;
        set_high(g.rax, 0x21);
        return set_flag(kEflagsCf, false);
    case 0x42: case 0x43: case 0x44: {
        struct [[gnu::packed]] Packet {
            uint8_t size, reserved;
            uint16_t count, offset, segment;
            uint64_t sector;
        };
        const uint32_t at = linear(g.ds.selector, g.rsi);
        Packet p = _vm.get<Packet>(at);
        if (p.size < sizeof(p)) return finish(kBadCommand);
        const uint8_t status = disk_transfer(d, p.sector, p.count, linear(p.segment, p.offset), function - 0x42, done);
        p.count = static_cast<uint16_t>(done);
        _vm.put(at, p);
        return finish(status);
    }
    case 0x48: {
        struct [[gnu::packed]] Parameters {
            uint16_t size, flags;
            uint32_t cylinders, heads, per_track;
            uint64_t sectors;
            uint16_t sector_bytes;
        };
        const Parameters p{sizeof(Parameters), 2, cylinders, d.heads, kPerTrack, d.sectors, kSector}; // 2: the geometry is valid
        if (_vm.get<uint16_t>(linear(g.ds.selector, g.rsi)) < sizeof(p) || !_vm.put(linear(g.ds.selector, g.rsi), p)) return finish(kBadCommand);
        return finish(kOk);
    }
    default: return finish(kBadCommand);
    }
}

} // namespace vrtl
