// vrtl: DOS: the functions for long file names of Windows 95 (INT 21h, AH=71h)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "abi/endian.h"
#include "libc/string.h"
#include "libc/strings.h"
#include "libc/sys/stat.h"

namespace vrtl {

using namespace hw;

namespace {

constexpr uint16_t kNoLongNames = 0x7100; // the error of a DOS without these functions, and of those missing here
constexpr uint32_t kMaxPath = 260, kMaxName = 255;
constexpr uint8_t kHidden = 2, kSystemFile = 4, kDirectory = 0x10;

struct [[gnu::packed]] FindData {
    abi::Le<uint32_t> attributes;
    abi::Le<uint64_t> created, accessed, written;
    abi::Le<uint32_t> size_high, size_low;
    uint8_t reserved[8];
    char name[kMaxPath], alias[14];
};
static_assert(sizeof(FindData) == 318);

// 100 ns since 1601
uint64_t windows_time(int64_t unix_time) { return static_cast<uint64_t>(unix_time + 11644473600ll) * 10'000'000u; }
int64_t unix_time(uint64_t t) { return static_cast<int64_t>(t / 10'000'000u) - 11644473600ll; }

// '*' is any number of characters and '?' one, whatever the case (O(N*M) iterative matcher)
bool glob(const char* pattern, const char* name) {
    const char *star = nullptr, *match = nullptr;
    while (*name) {
        if (*pattern == '*') {
            star = pattern++;
            match = name;
        } else if (*pattern == '?' || upper(*pattern) == upper(*name)) {
            ++pattern, ++name;
        } else if (star) {
            pattern = star + 1;
            name = ++match;
        } else {
            return false;
        }
    }
    while (*pattern == '*') ++pattern;
    return !*pattern;
}

} // namespace

void Dos::long_names() {
    const uint8_t function = al();
    const uint16_t bx = static_cast<uint16_t>(_g->rbx);
    switch (function) {
    case 0x41:
        if (_g->rsi & 0xFFFFu) return fail(kNoLongNames); // with wildcards
        [[fallthrough]];
    case 0x39: case 0x3A: case 0x3B: case 0x47: case 0x56: case 0x6C:
    case 0x43: // those of DOS, with names as they are
        if (function == 0x43 && (bx & 0xFFu) > 1u) return fail(kNoLongNames); // times
        set16(_g->rax, static_cast<uint32_t>(function) << 8 | (function == 0x43 ? bx & 0xFFu : 0u));
        _long = true;
        int21();
        _long = false;
        return;
    case 0x4E: return answer(long_find(true));
    case 0x4F: return answer(long_find(false));
    case 0xA1:
        if (!bx || bx > _long_searches.size() || !_long_searches[bx - 1u].used) return fail(kBadHandle);
        _long_searches[bx - 1u] = {};
        return set_flag(kEflagsCf, false);
    case 0x60: {
        std::string path;
        uint8_t drv = _cur_drive;
        _long = true;
        const bool ok = canonical(text(linear(_g->ds.selector, _g->rsi)), path, &drv);
        _long = false;
        if (!ok) return fail(kNoPath);
        path = std::string(1, static_cast<char>('A' + drv)) + ":" + path;
        if (!_vm.copy_to(linear(_g->es.selector, _g->rdi), path.c_str(), path.size() + 1u)) return fail(kDenied);
        return set_flag(kEflagsCf, false);
    }
    case 0xA0: {
        constexpr char kSystem[] = "HOST";
        constexpr uint16_t kKeepsCase = 0x0002, kLongNames = 0x4000;
        if ((_g->rcx & 0xFFFFu) < sizeof(kSystem) || !_vm.copy_to(linear(_g->es.selector, _g->rdi), kSystem, sizeof(kSystem))) return fail(kDenied);
        set16(_g->rbx, kKeepsCase | kLongNames), set16(_g->rcx, kMaxName), set16(_g->rdx, kMaxPath);
        return set_flag(kEflagsCf, false);
    }
    case 0xA6: {
        struct [[gnu::packed]] Info {
            abi::Le<uint32_t> attributes;
            abi::Le<uint64_t> created, accessed, written;
            abi::Le<uint32_t> volume, size_high, size_low, links, id_high, id_low;
        };
        const File* const f = file(bx);
        struct stat st{};
        if (!f || f->kind != File::kHost || fstat(f->fd, &st) != 0) return fail(kBadHandle);
        const uint64_t t = windows_time(st.st_mtime), size = static_cast<uint64_t>(st.st_size), id = static_cast<uint64_t>(st.st_ino);
        const Info info{st.st_mode & 0200u ? 0x20u : 0x21u, t, t, t, 0, static_cast<uint32_t>(size >> 32), static_cast<uint32_t>(size), 1, static_cast<uint32_t>(id >> 32), static_cast<uint32_t>(id)};
        if (!_vm.put(linear(_g->ds.selector, _g->rdx), info)) return fail(kDenied);
        return set_flag(kEflagsCf, false);
    }
    case 0xA7: { // between the times of Windows and those of DOS
        uint16_t time = static_cast<uint16_t>(_g->rcx), date = static_cast<uint16_t>(_g->rdx);
        if ((bx & 0xFFu) == 0) {
            dos_time(static_cast<time_t>(unix_time(_vm.get<uint64_t>(linear(_g->ds.selector, _g->rsi)))), time, date);
            set16(_g->rcx, time), set16(_g->rdx, date), set16(_g->rbx, 0);
        } else {
            tm t{};
            t.tm_year = (date >> 9) + 80, t.tm_mon = (date >> 5 & 15) - 1, t.tm_mday = date & 31, t.tm_hour = time >> 11, t.tm_min = time >> 5 & 63, t.tm_sec = (time & 31) * 2, t.tm_isdst = -1;
            if (!_vm.put(linear(_g->es.selector, _g->rdi), windows_time(mktime(&t)))) return fail(kDenied);
        }
        return set_flag(kEflagsCf, false);
    }
    default: return fail(kNoLongNames);
    }
}

// 714Eh and 714Fh: what a pattern has in a directory, each with its long name and that of DOS
uint16_t Dos::long_find(bool first) {
    size_t slot = static_cast<uint16_t>(_g->rbx);
    if (first) {
        const std::string name = text(linear(_g->ds.selector, _g->rdx));
        const size_t cut = name.find_last_of("\\/:");
        std::string directory;
        uint8_t drv = _cur_drive;
        _long = true;
        bool ok = canonical(cut == std::string::npos ? "" : name.substr(0, cut + 1), directory, &drv);
        if (ok) ok = list(std::string(1, static_cast<char>('A' + drv)) + ":" + directory);
        _long = false;
        _listed = ~size_t{0};
        if (!ok) return kNoPath;
        constexpr size_t kMaxLongSearches = 256;
        for (slot = 0; slot < _long_searches.size() && _long_searches[slot].used;) ++slot;
        if (slot == _long_searches.size()) {
            if (_long_searches.size() >= kMaxLongSearches) return kNoHandles;
            _long_searches.emplace_back();
        }
        LongSearch& s = _long_searches[slot++];
        s.used = true, s.psp = _psp, s.next = 0, s.entries = std::move(_listing), s.allowed = static_cast<uint8_t>(_g->rcx), s.required = static_cast<uint8_t>(_g->rcx >> 8);
        s.pattern = cut == std::string::npos ? name : name.substr(cut + 1);
        if (s.pattern == "*.*") s.pattern = "*";
        _listing.clear();
    }
    if (!slot || slot > _long_searches.size() || !_long_searches[slot - 1u].used) return kBadHandle;
    LongSearch& s = _long_searches[slot - 1u];
    while (s.next < s.entries.size()) {
        const Entry& e = s.entries[s.next++];
        if ((e.attribute & (kHidden | kSystemFile | kDirectory) & ~s.allowed) || (e.attribute & s.required) != s.required) continue;
        if (!glob(s.pattern.c_str(), e.host.c_str()) && !glob(s.pattern.c_str(), e.name)) continue;
        FindData d{};
        d.attributes = e.attribute, d.size_low = e.size;
        d.created = d.accessed = d.written = (_g->rsi & 0xFFFFu) == 1 ? uint64_t{e.date} << 16 | e.time : windows_time(e.modified);
        memcpy(d.name, e.host.c_str(), e.host.size() < sizeof(d.name) ? e.host.size() : sizeof(d.name) - 1u);
        if (strcasecmp(e.name, e.host.c_str()) != 0) memcpy(d.alias, e.name, sizeof(e.name));
        if (!_vm.put(linear(_g->es.selector, _g->rdi), d)) {
            if (first) s = {};
            return kDenied;
        }
        if (first) set16(_g->rax, static_cast<uint32_t>(slot));
        set16(_g->rcx, 0);
        return kOk;
    }
    if (first) s = {};
    return first ? kNoFile : kNoMoreFiles;
}

} // namespace vrtl
