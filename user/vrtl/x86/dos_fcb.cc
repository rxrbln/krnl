// vrtl: DOS: files by control blocks, the functions of DOS 1
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "abi/endian.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr uint8_t kHidden = 2, kSystemFile = 4, kDirectory = 0x10;
constexpr uint8_t kDone = 0, kFailed = 0xFF, kNothing = 1, kNoRoom = 2, kPart = 3; // in AL
constexpr uint32_t kBlockRecords = 128, kNewName = 0x11, kExtendedHead = 7;

struct [[gnu::packed]] Fcb {
    uint8_t drive;
    char name[kName + kExtension];
    abi::Le<uint16_t> block, record_size;
    abi::Le<uint32_t> size;
    abi::Le<uint16_t> date, time;
    uint8_t file; // 1 + its index while it is open
    abi::Le<uint16_t> next, directory; // of a search
    uint8_t reserved[3];
    uint8_t record;
    abi::Le<uint32_t> random; // its highest byte is not there with records of 64 bytes and more
};
static_assert(sizeof(Fcb) == 37);

std::string name_of(const char (&padded)[kName + kExtension]) {
    std::string s;
    auto push = [&](char c) -> bool {
        if (c == '\0' || c == '/' || c == '\\' || c == ':') return false;
        s += c;
        return true;
    };
    for (size_t i = 0; i < kName && padded[i] != ' '; ++i)
        if (!push(padded[i])) return {};
    for (size_t i = kName; i < sizeof(padded) && padded[i] != ' '; ++i) {
        if (i == kName) s += '.';
        if (!push(padded[i])) return {};
    }
    if (s == "." || s == "..") return {};
    return s;
}

bool matches(const char (&pattern)[kName + kExtension], const char* name) {
    char padded[kName + kExtension];
    pad(name, padded);
    for (size_t i = 0; i < sizeof(padded); ++i)
        if (pattern[i] != '?' && upper(pattern[i]) != padded[i]) return false;
    return true;
}

uint32_t random_of(const Fcb& f) { return f.record_size < 64u ? uint32_t{f.random} : f.random & 0xFFFFFFu; }
void set_random(Fcb& f, uint32_t v) { f.random = f.record_size < 64u ? v : (f.random & 0xFF000000u) | (v & 0xFFFFFFu); }

} // namespace

void Dos::fcb() {
    uint32_t at = linear(_g->ds.selector, _g->rdx);
    const bool extended = _vm.get<uint8_t>(at) == 0xFF;
    const uint8_t attribute = extended ? _vm.get<uint8_t>(at + 6u) : 0;
    if (extended) at += kExtendedHead;
    Fcb f = _vm.get<Fcb>(at);
    const auto answer = [this](uint8_t al) { set_low(_g->rax, al); };
    uint32_t done = 0;
    auto resolve_fcb_drive = [&](uint8_t fcb_drive, uint8_t& drv) -> bool {
        if (fcb_drive == 0u) drv = _cur_drive;
        else if (fcb_drive <= 26u) drv = static_cast<uint8_t>(fcb_drive - 1u);
        else return false;
        return drv < 26u && _drives[drv].mounted;
    };
    auto fcb_path = [](uint8_t drv, const std::string& name) -> std::string {
        if (name.empty()) return {};
        std::string p;
        p.push_back(static_cast<char>('A' + drv));
        p.push_back(':');
        p += name;
        return p;
    };
    switch (ah()) {
    case 0x0F:
    case 0x16: {
        uint8_t drv = _cur_drive;
        if (!resolve_fcb_drive(f.drive, drv)) return answer(kFailed);
        size_t index = 0;
        const std::string name = fcb_path(drv, name_of(f.name));
        if (name.empty()) return answer(kFailed);
        uint16_t error = open_index(name, 2, ah() == 0x16 ? O_CREAT | O_TRUNC : 0, index);
        if (error == kDenied && ah() == 0x0F) error = open_index(name, 0, 0, index);
        if (error || _files[index].kind != File::kHost) {
            if (!error) close_index(static_cast<uint8_t>(index));
            return answer(kFailed);
        }
        struct stat st{};
        (void)fstat(_files[index].fd, &st);
        _files[index].fcb_owned = true;
        _files[index].fcb_psp = _psp;
        const uint64_t fsz = st.st_size > 0 ? static_cast<uint64_t>(st.st_size) : 0ull;
        f.drive = static_cast<uint8_t>(drv + 1u), f.block = 0, f.record_size = 128;
        f.size = fsz > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(fsz);
        f.file = static_cast<uint8_t>(index + 1u);
        uint16_t time, date;
        dos_time(st.st_mtime, time, date), f.time = time, f.date = date;
        _vm.put(at, f);
        return answer(kDone);
    }
    case 0x10:
        if (!f.file || f.file > _files.size() || _files[f.file - 1u].kind != File::kHost || !_files[f.file - 1u].fcb_owned) return answer(kFailed);
        _files[f.file - 1u].fcb_owned = false;
        _files[f.file - 1u].fcb_psp = 0;
        close_index(static_cast<uint8_t>(f.file - 1u));
        f.file = 0;
        _vm.put(at, f);
        return answer(kDone);
    case 0x11:
    case 0x12: return answer(fcb_search(at, extended, attribute, ah() == 0x11));
    case 0x13:
    case 0x17: return answer(fcb_each(at, ah() == 0x17));
    case 0x14:
    case 0x15: return answer(fcb_transfer(at, 1, false, ah() == 0x15, done));
    case 0x21:
    case 0x22: return answer(fcb_transfer(at, 1, true, ah() == 0x22, done));
    case 0x27:
    case 0x28: {
        const uint8_t status = fcb_transfer(at, static_cast<uint16_t>(_g->rcx), true, ah() == 0x28, done);
        set16(_g->rcx, done);
        return answer(status);
    }
    case 0x23: {
        uint8_t drv = _cur_drive;
        if (!resolve_fcb_drive(f.drive, drv) || !f.record_size) return answer(kFailed);
        const std::string qualified = fcb_path(drv, name_of(f.name));
        if (qualified.empty()) return answer(kFailed);
        uint64_t fsize = 0;
        if (_drives[drv].iso_fd >= 0) {
            std::string canon;
            uint32_t lba = 0, sz = 0;
            bool is_dir = false;
            if (!canonical(qualified, canon, &drv) || !iso_lookup(drv, canon, lba, sz, is_dir) || is_dir) return answer(kFailed);
            fsize = sz;
        } else {
            std::string path;
            struct stat st{};
            if (host_path(qualified, path) != kOk || lstat(path.c_str(), &st) != 0 || S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) return answer(kFailed);
            fsize = static_cast<uint64_t>(st.st_size);
        }
        set_random(f, static_cast<uint32_t>((fsize + f.record_size - 1u) / f.record_size));
        _vm.put(at, f);
        return answer(kDone);
    }
    default: // 24h
        set_random(f, f.block * kBlockRecords + f.record);
        return void(_vm.put(at, f));
    }
}

// Records at the place of the block: the current one, or with `random` the one of that field, which block reads and writes
// (27h and 28h, any number of records) move on.
uint8_t Dos::fcb_transfer(uint32_t at, uint32_t records, bool random, bool write, uint32_t& done) {
    Fcb f = _vm.get<Fcb>(at);
    const bool block = ah() == 0x27 || ah() == 0x28;
    if (!f.file || f.file > _files.size() || _files[f.file - 1u].kind != File::kHost || !_files[f.file - 1u].fcb_owned || !f.record_size) return kNothing;
    const int fd = _files[f.file - 1u].fd;
    uint32_t record = random ? random_of(f) : f.block * kBlockRecords + f.record;
    const uint64_t position = uint64_t{record} * f.record_size, bytes = uint64_t{records} * f.record_size;
    const uint32_t dta_lin = linear(_dta[0], _dta[1]);
    uint8_t* const data = _vm.at(dta_lin, bytes);
    uint8_t status = kDone;
    if (!data || uint32_t{_dta[1]} + bytes > 0x10000u) return kNoRoom;
    const bool planar = bytes != 0 && _machine && _machine->vga_planes_overlap(dta_lin, bytes);
    if (write && !records) { // sets the size of the file
        if (position > 0xFFFFFFFFull) return kNothing;
        if (ftruncate(fd, static_cast<off_t>(position)) != 0) return kNothing;
        f.size = static_cast<uint32_t>(position);
        if (_files[f.file - 1u].host_size >= 0) {
            _files[f.file - 1u].host_size = static_cast<int64_t>(position);
            note_host_size(_files[f.file - 1u].path, static_cast<int64_t>(position), &_files[f.file - 1u]);
        }
    } else if (write) {
        std::vector<uint8_t> scratch;
        const uint8_t* src = data;
        if (planar) {
            scratch.resize(bytes);
            if (!_machine->copy_from_guest(dta_lin, scratch.data(), bytes)) return kNothing;
            src = scratch.data();
        }
        const ssize_t n = pwrite(fd, src, bytes, static_cast<off_t>(position));
        done = n > 0 ? static_cast<uint32_t>(n) / f.record_size : 0;
        if (done < records) status = kNothing; // the disk is full
        if (position + uint64_t{done} * f.record_size > f.size) f.size = static_cast<uint32_t>(position + uint64_t{done} * f.record_size);
        if (_files[f.file - 1u].host_size >= 0 && static_cast<int64_t>(f.size) > _files[f.file - 1u].host_size) {
            _files[f.file - 1u].host_size = static_cast<int64_t>(f.size);
            note_host_size(_files[f.file - 1u].path, static_cast<int64_t>(f.size), &_files[f.file - 1u]);
        }
    } else {
        std::vector<uint8_t> scratch;
        uint8_t* dst = data;
        if (planar) {
            scratch.resize(bytes);
            dst = scratch.data();
        }
        const ssize_t n = pread(fd, dst, bytes, static_cast<off_t>(position));
        const uint64_t got = n > 0 ? static_cast<uint64_t>(n) : 0;
        done = static_cast<uint32_t>((got + f.record_size - 1u) / f.record_size);
        if (got < bytes) {
            memset(dst + got, 0, uint64_t{done} * f.record_size - got); // the rest of a record
            status = got % f.record_size ? kPart : kNothing;
        }
        if (planar && done) _machine->copy_to_guest(dta_lin, dst, uint64_t{done} * f.record_size);
        if (done && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(dta_lin, uint64_t{done} * f.record_size);
    }
    if (!random || block) record += done;
    f.block = static_cast<uint16_t>(record / kBlockRecords), f.record = static_cast<uint8_t>(record % kBlockRecords);
    if (block) set_random(f, record);
    _vm.put(at, f);
    return status;
}

// 11h and 12h: the next entry of the current directory that the block's name with '?' has, as a directory entry behind a
// drive in the transfer area
uint8_t Dos::fcb_search(uint32_t at, bool extended, uint8_t attribute, bool first) {
    struct [[gnu::packed]] Found {
        uint8_t drive;
        char name[kName + kExtension];
        uint8_t attribute, reserved[10];
        abi::Le<uint16_t> time, date, cluster;
        abi::Le<uint32_t> size;
    };
    static_assert(sizeof(Found) == 33);
    Fcb f = _vm.get<Fcb>(at);
    uint8_t drv = _cur_drive;
    if (f.drive != 0u) {
        if (f.drive > 26u || !_drives[f.drive - 1u].mounted) return kFailed;
        drv = static_cast<uint8_t>(f.drive - 1u);
    }
    if (first) f.next = 0;
    const std::string cur_dir = std::string(1, static_cast<char>('A' + drv)) + ":" + _drives[drv].cwd;
    uint16_t slot = f.directory;
    if (first ? !start_search(cur_dir, slot) : !resume_search(slot)) return kFailed;
    f.directory = slot;
    if (!first && f.directory < _searched.size() && _searched[f.directory].size() >= 2u && _searched[f.directory][1] == ':')
        drv = static_cast<uint8_t>(upper(_searched[f.directory][0]) - 'A');
    for (size_t idx = f.next; idx < _listing.size() && idx < 0xFFFFu; ++idx) {
        const Entry& e = _listing[idx];
        if ((e.attribute & (kHidden | kSystemFile | kDirectory) & ~attribute) || e.name[0] == '.' || !matches(f.name, e.name)) continue;
        f.next = static_cast<uint16_t>(idx + 1u);
        _vm.put(at, f);
        Found found{};
        found.drive = static_cast<uint8_t>(drv + 1u), found.attribute = e.attribute, found.time = e.time, found.date = e.date, found.size = e.size;
        pad(e.name, found.name);
        uint32_t to = linear(_dta[0], _dta[1]);
        if (extended) {
            const uint8_t head[kExtendedHead] = {0xFF, 0, 0, 0, 0, 0, attribute};
            _vm.put(to, head);
            to += kExtendedHead;
        }
        _vm.put(to, found);
        return kDone;
    }
    _vm.put(at, f);
    return kFailed;
}

// 13h and 17h: deletes or renames the files of the current directory that the name has. The new name is in the block from
// 11h on, and has the characters of the old one where it has '?'.
uint8_t Dos::fcb_each(uint32_t at, bool rename_them) {
    const Fcb f = _vm.get<Fcb>(at);
    uint8_t drv = _cur_drive;
    if (f.drive != 0u) {
        if (f.drive > 26u || !_drives[f.drive - 1u].mounted) return kFailed;
        drv = static_cast<uint8_t>(f.drive - 1u);
    }
    if (drv >= 26u || !_drives[drv].mounted || _drives[drv].read_only || _drives[drv].iso_fd >= 0) return kFailed;
    struct Name {
        char padded[kName + kExtension];
    };
    const Name pattern = _vm.get<Name>(at + kNewName);
    _listed = ~size_t{0};
    int dir_fd = -1;
    if (resolve_dir_fd(drv, _drives[drv].cwd, dir_fd) != kOk) return kFailed;
    struct FdGuard {
        int fd;
        ~FdGuard() {
            if (fd >= 0) close(fd);
        }
    } guard{dir_fd};
    const std::string dir_dos = std::string(1, static_cast<char>('A' + drv)) + ":" + _drives[drv].cwd;
#if !defined(__linux__)
    std::string directory;
    if (host_path(dir_dos, directory) != kOk) return kFailed;
#endif
    if (!list(dir_dos)) return kFailed;
    bool any = false;
    for (const Entry& e : _listing) {
        if ((e.attribute & kDirectory) || !matches(f.name, e.name)) continue;
        struct stat st{};
#if defined(__linux__)
        if (fstatat(dir_fd, e.host.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0 || S_ISLNK(st.st_mode)) continue;
        if (!rename_them) {
            any |= unlinkat(dir_fd, e.host.c_str(), 0) == 0;
            continue;
        }
#else
        const std::string from = directory + '/' + e.host;
        if (lstat(from.c_str(), &st) != 0 || S_ISLNK(st.st_mode)) continue;
        if (!rename_them) {
            any |= unlink(from.c_str()) == 0;
            continue;
        }
#endif
        Name to{};
        pad(e.name, to.padded);
        for (size_t i = 0; i < sizeof(to.padded); ++i)
            if (pattern.padded[i] != '?') to.padded[i] = upper(pattern.padded[i]);
        std::string name = name_of(to.padded), path;
        for (char& c : name) c = c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c;
        if (name.empty() || name.find_first_of("/\\:") != std::string::npos || name == "." || name == "..") return kFailed;
        const std::string qualified_dst = std::string(1, static_cast<char>('A' + drv)) + ":" + name;
        if (host_path(qualified_dst, path) != kNoFile) return kFailed; // exists or invalid path
#if defined(__linux__)
        if (fstatat(dir_fd, name.c_str(), &st, AT_SYMLINK_NOFOLLOW) == 0) return kFailed;
        if (renameat(dir_fd, e.host.c_str(), dir_fd, name.c_str()) != 0) return kFailed;
#else
        const std::string dst = directory + '/' + name;
        if (lstat(dst.c_str(), &st) == 0) return kFailed;
        if (rename(from.c_str(), dst.c_str()) != 0) return kFailed;
#endif
        any = true;
    }
    return any ? kDone : kFailed;
}

} // namespace vrtl
