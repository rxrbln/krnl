// vrtl: the BIOS: hard disks, which are images or block devices of the host (INT 13h)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "common/disk_size.h"
#include "dos.h"

#include "hw/x86_regs.h"
#include "abi/endian.h"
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
    for (const Disk& d : _floppies) close(d.fd);
}

int Bios::disk_fd(size_t i, uint64_t& bytes, bool& read_only) const {
    if (i >= _disks.size()) return -1;
    bytes = _disks[i].sectors * kSector;
    read_only = _disks[i].read_only;
    return _disks[i].fd;
}

int Bios::floppy_fd(size_t i, uint64_t& bytes, bool& read_only) const {
    if (i >= _floppies.size()) return -1;
    bytes = _floppies[i].sectors * kSector;
    read_only = _floppies[i].read_only;
    return _floppies[i].fd;
}

bool Bios::add_floppy(const char* spec) {
    constexpr std::string_view kReadOnly = ",ro";
    std::string path = spec;
    const bool read_only = path.size() > kReadOnly.size() && std::string_view(path).substr(path.size() - kReadOnly.size()) == kReadOnly;
    if (read_only) path.resize(path.size() - kReadOnly.size());
    const int fd = open(path.c_str(), (read_only ? O_RDONLY : O_RDWR) | O_CLOEXEC);
    const off_t bytes = fd < 0 ? -1 : lseek(fd, 0, SEEK_END);
    if (bytes < static_cast<off_t>(kSector)) {
        fprintf(stderr, "vrtl: cannot use %s as a floppy: %s\n", path.c_str(), bytes < 0 ? strerror(errno) : "it is empty");
        if (fd >= 0) close(fd);
        return false;
    }
    const uint64_t sectors = static_cast<uint64_t>(bytes) / kSector;
    uint32_t heads = 2, spt = 18;
    if (sectors <= 720) heads = 2, spt = 9;
    else if (sectors <= 1440) heads = 2, spt = 9;
    else if (sectors <= 2400) heads = 2, spt = 15;
    else if (sectors <= 2880) heads = 2, spt = 18;
    else heads = 2, spt = 36;
    _floppies.push_back({fd, sectors, heads, spt, read_only});
    return true;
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
    _disks.push_back({fd, sectors, sectors > uint64_t{kMaxCylinders} * 16u * kPerTrack ? 255u : 16u, kPerTrack, read_only});
    return true;
}

bool Bios::boot_disk(Machine& machine, uint8_t drive) {
    install(machine);
    const bool is_floppy = drive < 2;
    const Disk* d = nullptr;
    if (is_floppy && drive < _floppies.size()) d = &_floppies[drive];
    else if (!is_floppy && drive >= kFirstDisk && static_cast<size_t>(drive - kFirstDisk) < _disks.size()) d = &_disks[drive - kFirstDisk];
    else if (!_floppies.empty()) d = &_floppies[0], drive = 0;
    else if (!_disks.empty()) d = &_disks[0], drive = kFirstDisk;
    if (!d) return fputs("vrtl: no bootable floppy or disk image attached\n", stderr), false;
    uint32_t done = 0;
    if (disk_transfer(*d, 0, 1, 0x7C00, 0, done) != kOk || done != 1)
        return fputs("vrtl: cannot read boot sector\n", stderr), false;
    if (_vm.get<uint16_t>(0x7DFEu) != 0xAA55u)
        return fputs("vrtl: boot sector lacks 0xAA55 signature\n", stderr), false;
    abi::x86::VmRegs regs{};
    _vm.get_regs(regs);
    regs.cs = {0, hw::kSegCode16, 0xFFFFu, 0};
    regs.ds = regs.es = regs.ss = regs.fs = regs.gs = {0, hw::kSegData16, 0xFFFFu, 0};
    regs.rip = 0x7C00;
    regs.rsp = 0x7C00;
    regs.rdx = drive;
    regs.rflags = hw::kEflagsFixed | hw::kEflagsIf;
    return _vm.set_regs(regs);
}

// Sectors from or to the program's memory, or only looked for
uint8_t Bios::disk_transfer(const Disk& d, uint64_t sector, uint32_t count, uint32_t at, int how, uint32_t& done) {
    done = 0;
    if (how == 1 && d.read_only) return kProtected;
    const uint64_t start = at;
    uint8_t status = kOk;
    if (count > 0 && sector < d.sectors) {
        const uint32_t avail = static_cast<uint32_t>(std::min<uint64_t>(count, d.sectors - sector));
        const uint64_t total_bytes = uint64_t{avail} * kSector;
        if (total_bytes <= 0xFFFFFFFFull - start) {
            if (uint8_t* const bulk = _vm.at(start, total_bytes)) {
                if (how == 2) {
                    done = avail;
                    status = (avail == count) ? kOk : kNotFound;
                    return status;
                }
                const off_t where = static_cast<off_t>(sector * kSector);
                size_t moved = 0;
                while (moved < static_cast<size_t>(total_bytes)) {
                    const ssize_t n = (how == 0)
                        ? pread(d.fd, bulk + moved, static_cast<size_t>(total_bytes) - moved, where + static_cast<off_t>(moved))
                        : pwrite(d.fd, bulk + moved, static_cast<size_t>(total_bytes) - moved, where + static_cast<off_t>(moved));
                    if (n < 0) {
                        if (errno == EINTR) continue;
                        break;
                    }
                    if (n == 0) break;
                    moved += static_cast<size_t>(n);
                }
                done = static_cast<uint32_t>(moved / kSector);
                if (done < count) status = kNotFound;
                if (how == 0 && done && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(start, uint64_t{done} * kSector);
                return status;
            }
        }
    }
    uint64_t cur = at;
    for (; done < count; ++done, ++sector, cur += kSector) {
        if (cur > ~uint32_t{0} - kSector) { status = kNotFound; break; }
        uint8_t* const p = _vm.at(cur, kSector);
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
    const bool is_floppy = drive < 2;
    const Disk* dp = nullptr;
    if (is_floppy && drive < _floppies.size()) dp = &_floppies[drive];
    else if (!is_floppy && drive >= kFirstDisk && static_cast<size_t>(drive - kFirstDisk) < _disks.size()) dp = &_disks[drive - kFirstDisk];
    if (!dp) return finish(function == 0x00 ? kOk : kNoDisk);
    const Disk& d = *dp;
    const uint32_t spt = d.spt ? d.spt : kPerTrack;
    const uint64_t per_cylinder = uint64_t{d.heads} * spt;
    const uint32_t cylinders = d.sectors / per_cylinder < kMaxCylinders ? static_cast<uint32_t>(d.sectors / per_cylinder) : kMaxCylinders;
    uint32_t done = 0;
    switch (function) {
    case 0x00: case 0x0C: case 0x0D: case 0x10: case 0x11: case 0x47: return finish(kOk);
    case 0x02: case 0x03: case 0x04: { // by cylinder, head and sector
        const uint32_t cl = static_cast<uint8_t>(g.rcx), cylinder = (g.rcx >> 8 & 0xFFu) | (cl & 0xC0u) << 2, head = g.rdx >> 8 & 0xFFu, sector = cl & 63u;
        if (!sector || sector > spt || head >= d.heads) return finish(kNotFound);
        const uint8_t status = disk_transfer(d, (uint64_t{cylinder} * d.heads + head) * spt + sector - 1u, al(), linear(g.es.selector, g.rbx), function - 2, done);
        set_low(g.rax, done);
        return finish(status);
    }
    case 0x08: {
        const uint32_t last = cylinders ? cylinders - 1u : 0u;
        set16(g.rcx, (last & 0xFFu) << 8 | (last >> 2 & 0xC0u) | spt);
        set16(g.rdx, (d.heads - 1u) << 8 | (is_floppy ? _floppies.size() : _disks.size()));
        set16(g.rbx, is_floppy ? (spt >= 18 ? 4u : 3u) : 0u);
        return finish(kOk);
    }
    case 0x15: { // a fixed disk or floppy
        if (is_floppy) {
            _disk_status = kOk;
            set_high(g.rax, 2); // floppy with change-line
            return set_flag(kEflagsCf, false);
        }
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
            abi::Le<uint16_t> count, offset, segment;
            abi::Le<uint64_t> sector;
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
            abi::Le<uint16_t> size, flags;
            abi::Le<uint32_t> cylinders, heads, per_track;
            abi::Le<uint64_t> sectors;
            abi::Le<uint16_t> sector_bytes;
        };
        const Parameters p{sizeof(Parameters), 2, cylinders, d.heads, spt, d.sectors, kSector}; // 2: the geometry is valid
        if (_vm.get<uint16_t>(linear(g.ds.selector, g.rsi)) < sizeof(p) || !_vm.put(linear(g.ds.selector, g.rsi), p)) return finish(kBadCommand);
        return finish(kOk);
    }
    default: return finish(kBadCommand);
    }
}

} // namespace vrtl
