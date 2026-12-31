// vrtl: DOS: file names and searches
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "abi/endian.h"
#include "libc/dirent.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/strings.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

namespace {

constexpr uint8_t kReadOnly = 1, kHidden = 2, kSystemFile = 4, kLabel = 8, kDirectory = 0x10, kArchive = 0x20;

} // namespace

bool is_dos_name(const char* s) {
    const char* dot = strchr(s, '.');
    const size_t base = dot ? static_cast<size_t>(dot - s) : strlen(s), extension = dot ? strlen(dot + 1) : 0;
    if (base == 0 || base > kName || extension > kExtension || (dot && (extension == 0 || strchr(dot + 1, '.')))) return false;
    for (; *s; ++s)
        if (static_cast<uint8_t>(*s) <= ' ' || strchr("\"*+,/:;<=>?[\\]|", *s)) return false;
    return true;
}

void pad(const std::string& s, char (&out)[kName + kExtension]) {
    memset(out, ' ', sizeof(out));
    size_t at = 0, end = kName;
    for (const char c : s) {
        if (c == '.' && end == kName) at = kName, end = sizeof(out);
        else if (c == '*') while (at < end) out[at++] = '?';
        else if (at < end) out[at++] = upper(c);
    }
}

std::string dos_alias(const char* name) {
    std::string out;
    if (is_dos_name(name)) {
        for (; *name; ++name) out += upper(*name);
        return out;
    }
    const auto valid = [](char c) { return static_cast<uint8_t>(c) > ' ' && static_cast<uint8_t>(c) < 0x80 && !strchr(".\"*+,/:;<=>?[\\]|", c); };
    const char* dot = strrchr(name, '.');
    if (dot == name) dot = nullptr;
    uint32_t hash = 0;
    for (const char* p = name; *p; ++p) {
        if (out.size() < 2 && (!dot || p < dot) && valid(*p)) out += upper(*p);
        hash = hash * 31u + static_cast<uint8_t>(*p);
    }
    char digits[8];
    snprintf(digits, sizeof(digits), "%04X~1", static_cast<unsigned>((hash ^ hash >> 16) & 0xFFFFu));
    out += digits;
    size_t extension = 0;
    for (const char* p = dot ? dot + 1 : ""; *p && extension < kExtension; ++p)
        if (valid(*p)) out += extension++ ? "" : ".", out += upper(*p);
    return out;
}

// INT 21h, AH=29h: a file name at DS:SI into the control block at ES:DI
void Dos::parse_name() {
    const uint8_t how = al();
    const uint32_t from = linear(_g->ds.selector, _g->rsi), to = linear(_g->es.selector, _g->rdi);
    constexpr uint32_t kMaxParse = 0x1000;
    uint32_t at = 0;
    auto c = [&] { return at < kMaxParse && _vm.at(from + at, 1) ? _vm.get<char>(from + at) : '\0'; };
    auto is = [](char x, const char* set) { return x && strchr(set, x); };
    if (how & 1u) while (is(c(), ":;,=+ \t")) ++at;
    else while (is(c(), " \t")) ++at;
    uint8_t drive = 0, _answer = 0;
    if (c() && at + 1u < kMaxParse && _vm.get<char>(from + at + 1u) == ':') {
        const uint8_t ch = capital(static_cast<uint8_t>(c()));
        drive = static_cast<uint8_t>(ch - '@');
        if (ch < 'A' || ch > 'Z' || !_drives[drive - 1u].mounted) _answer = 0xFF;
        at += 2;
    }
    if (drive || !(how & 2u)) _vm.put(to, drive);
    auto part = [&](uint32_t where, uint32_t size, bool keep) {
        uint32_t n = 0;
        for (; static_cast<uint8_t>(c()) > ' ' && !is(c(), ".\"/\\[]:|<>+=;,"); ++at) {
            const bool star = c() == '*';
            if ((star || c() == '?') && !_answer) _answer = 1;
            for (bool more = true; more && n < size; more = star) _vm.put(to + where + n++, star ? '?' : static_cast<char>(capital(static_cast<uint8_t>(c()))));
        }
        for (const bool any = n; n < size && (any || !keep); ++n) _vm.put(to + where + n, ' ');
    };
    part(1, 8, how & 4u);
    const bool dot = c() == '.';
    at += dot;
    if (dot) part(9, 3, false);
    else if (!(how & 8u)) {
        if (uint8_t* const p = _vm.at(to + 9u, 3)) memset(p, ' ', 3);
    }
    set16(_g->rsi, static_cast<uint32_t>(_g->rsi) + at);
    set_low(_g->rax, _answer);
}

bool Dos::list(const std::string& directory) {
    std::string canon;
    uint8_t drv = _cur_drive;
    _listing.clear();
    if (!canonical(directory, canon, &drv)) return false;
    if (_drives[drv].iso_fd >= 0) return iso_list(drv, canon);
    int dir_fd = -1;
    if (resolve_dir_fd(drv, canon, dir_fd) != kOk) return false;
#if defined(__linux__)
    DIR* d = fdopendir(dir_fd);
    if (!d) return close(dir_fd), false;
    while (const dirent* e = readdir(d)) {
        const bool dots = !strcmp(e->d_name, ".") || !strcmp(e->d_name, "..");
        if (dots && canon == "\\") continue;
        struct stat st{};
        if (fstatat(dirfd(d), e->d_name, &st, AT_SYMLINK_NOFOLLOW) != 0 || S_ISLNK(st.st_mode)) continue;
#else
    close(dir_fd);
    std::string path;
    if (host_path(directory, path, false, &drv) != kOk) return false;
    DIR* d = opendir(path.c_str());
    if (!d) return false;
    while (const dirent* e = readdir(d)) {
        const bool dots = !strcmp(e->d_name, ".") || !strcmp(e->d_name, "..");
        if (dots && canon == "\\") continue;
        struct stat st{};
        if (lstat((path + '/' + e->d_name).c_str(), &st) != 0 || S_ISLNK(st.st_mode)) continue;
#endif
        Entry x{};
        const std::string alias = dots ? e->d_name : dos_alias(e->d_name);
        memcpy(x.name, alias.c_str(), alias.size() < sizeof(x.name) ? alias.size() : sizeof(x.name) - 1u);
        x.host = e->d_name, x.modified = st.st_mtime;
        x.attribute = static_cast<uint8_t>((S_ISDIR(st.st_mode) ? kDirectory : kArchive) | ((st.st_mode & 0200u) && !_drives[drv].read_only ? 0 : kReadOnly));
        dos_time(st.st_mtime, x.time, x.date);
        x.size = S_ISDIR(st.st_mode) ? 0 : static_cast<uint64_t>(st.st_size) > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(st.st_size);
        _listing.push_back(x);
    }
    closedir(d);
    return true;
}

bool Dos::start_search(const std::string& directory, uint16_t& slot) {
    _listed = ~size_t{0};
    if (!list(directory)) return false;
    size_t i = 0;
    while (i < _searched.size() && _searched[i] != directory) ++i;
    if (i == _searched.size()) {
        constexpr size_t kMaxSearched = 256;
        if (_searched.size() < kMaxSearched) {
            _searched.push_back(directory);
        } else {
            i = _searched_next++ % kMaxSearched;
            _searched[i] = directory;
        }
    }
    slot = static_cast<uint16_t>(i), _listed = i;
    return true;
}

bool Dos::resume_search(uint16_t slot) {
    if (slot >= _searched.size()) return false;
    if (_listed == slot) return true;
    _listed = slot;
    return list(_searched[slot]);
}

// The state of a search is in the first 21 bytes of the program's transfer area.
uint16_t Dos::find(bool first) {
    struct [[gnu::packed]] Search {
        uint8_t drive;
        char pattern[kName + kExtension];
        uint8_t attribute;
        abi::Le<uint16_t> next, directory;
        abi::Le<uint32_t> unused;
        uint8_t found;
        abi::Le<uint16_t> time, date;
        abi::Le<uint32_t> size;
        char name[13];
    };
    static_assert(sizeof(Search) == 43);
    const uint32_t at = linear(_dta[0], _dta[1]);
    Search s = _vm.get<Search>(at);
    if (first) {
        const std::string name = text(linear(_g->ds.selector, _g->rdx));
        const size_t cut = name.find_last_of("\\/:");
        std::string directory;
        uint8_t drv = _cur_drive;
        if (!canonical(cut == std::string::npos ? "" : name.substr(0, cut + 1), directory, &drv)) return kNoPath;
        const std::string full_dir = std::string(1, static_cast<char>('A' + drv)) + ":" + directory;
        const std::string pattern = cut == std::string::npos ? name : name.substr(cut + 1);
        s = Search{};
        s.drive = static_cast<uint8_t>(drv + 1u);
        s.attribute = static_cast<uint8_t>(_g->rcx);
        pad(pattern, s.pattern);
        uint16_t slot = 0;
        if (!start_search(full_dir, slot)) return kNoPath;
        s.directory = slot;
        if (s.attribute == kLabel) return kNoMoreFiles; // the drive has none
    } else if (!resume_search(s.directory)) {
        return kNoMoreFiles;
    }
    for (size_t idx = s.next; idx < _listing.size() && idx < 0xFFFFu; ++idx) {
        const Entry& e = _listing[idx];
        if (e.attribute & (kHidden | kSystemFile | kDirectory) & ~s.attribute) continue;
        char name[kName + kExtension];
        if (e.name[0] == '.') memset(name, ' ', sizeof(name)), memcpy(name, e.name, strlen(e.name));
        else pad(e.name, name);
        bool same = true;
        for (size_t i = 0; i < sizeof(name); ++i) same = same && (s.pattern[i] == '?' || s.pattern[i] == name[i]);
        if (!same) continue;
        s.next = static_cast<uint16_t>(idx + 1u);
        s.found = e.attribute, s.time = e.time, s.date = e.date, s.size = e.size;
        memcpy(s.name, e.name, sizeof(s.name));
        _vm.put(at, s);
        set16(_g->rax, 0);
        return kOk;
    }
    _vm.put(at, s);
    return first ? kNoFile : kNoMoreFiles;
}

} // namespace vrtl
