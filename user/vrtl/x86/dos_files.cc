// vrtl: DOS: files. Drive C is the current directory of the host.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "abi/endian.h"
#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/strings.h"
#include "libc/sys/stat.h"
#include "libc/sys/time.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

namespace {

enum Device { kNoDevice, kCon, kNul };
Device device(const std::string& name, bool ems) {
    size_t at = name.find_last_of("\\/:");
    std::string s = at == std::string::npos ? name : name.substr(at + 1);
    s = s.substr(0, s.find('.'));
    if (!strcasecmp(s.c_str(), "CON")) return kCon;
    for (const char* n : {"NUL", "AUX", "PRN", "COM1", "COM2", "LPT1", "LPT2", "LPT3"})
        if (!strcasecmp(s.c_str(), n)) return kNul;
    return ems && !strcasecmp(s.c_str(), Ems::kDevice) ? kNul : kNoDevice;
}

} // namespace

void dos_time(time_t when, uint16_t& time, uint16_t& date) {
    tm t{};
    localtime_r(&when, &t);
    if (t.tm_year < 80) t = tm{}, t.tm_year = 80, t.tm_mday = 1;
    time = static_cast<uint16_t>(t.tm_hour << 11 | t.tm_min << 5 | t.tm_sec / 2);
    date = static_cast<uint16_t>((t.tm_year - 80) << 9 | (t.tm_mon + 1) << 5 | t.tm_mday);
}

Dos::~Dos() {
    for (File& f : _files)
        if (f.kind == File::kHost) close(f.fd);
    for (Drive& d : _drives)
        if (d.dir_fd >= 0) close(d.dir_fd);
}

static uint32_t msf_to_lba(uint32_t m, uint32_t s, uint32_t f) { return (m * 60u + s) * 75u + f; }
static uint32_t lba_to_msf_bcd(uint32_t lba) {
    lba += 150u; // standard 2-second pregap
    const uint32_t f = lba % 75u, s = (lba / 75u) % 60u, m = lba / (75u * 60u);
    return (m << 16) | (s << 8) | f;
}

bool Dos::add_drive(char letter, const char* path, bool read_only, bool is_cd) {
    const uint8_t idx = static_cast<uint8_t>(upper(letter) - 'A');
    if (idx >= 26 || !path || !*path) return false;
    Drive& d = _drives[idx];
    if (d.is_cd) _cd_audio.stop();
    if (d.dir_fd >= 0) close(d.dir_fd), d.dir_fd = -1;
    d.reset();
    d.root.clear();
    d.cwd = "\\";
    d.mounted = d.read_only = d.is_cd = false;
    struct stat st{};
    if (stat(path, &st) != 0) {
        fprintf(stderr, "vrtl: cannot mount %c: at %s: %s\n", 'A' + idx, path, strerror(errno));
        return false;
    }
    std::string resolved(path);
    if (resolved[0] != '/') {
        char cwd_buf[1024]{};
        if (::getcwd(cwd_buf, sizeof(cwd_buf))) {
            std::string base(cwd_buf);
            if (resolved == ".") resolved = base;
            else if (resolved.size() >= 2u && resolved[0] == '.' && resolved[1] == '/')
                resolved = (base == "/" ? base : base + "/") + resolved.substr(2u);
            else
                resolved = (base == "/" ? base : base + "/") + resolved;
        }
    }
    while (resolved.size() > 1u && resolved.back() == '/') resolved.pop_back();
    if (S_ISREG(st.st_mode) && is_cd) {
        if (!d.mount(path)) return fprintf(stderr, "vrtl: cannot mount CD image %s\n", path), false;
        d.root = resolved;
        d.mounted = true, d.read_only = true, d.is_cd = true;
        return true;
    }
    if (!S_ISDIR(st.st_mode)) {
        fprintf(stderr, "vrtl: %s is not a directory\n", path);
        return false;
    }
    const int fd = ::open(path, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open %s: %s\n", path, strerror(errno)), false;
    d.root = resolved;
    d.dir_fd = fd, d.mounted = true, d.read_only = read_only || is_cd, d.is_cd = is_cd;
    return true;
}

bool Dos::add_cdrom(const char* path) {
    for (uint8_t d = 3; d < 26; ++d)
        if (!_drives[d].mounted) return add_drive(static_cast<char>('A' + d), path, true, true);
    return false;
}

bool Dos::iso_lookup(uint8_t drive, const std::string& canon, uint32_t& lba, uint32_t& size, bool& is_dir) const {
    CdImage::Entry e;
    if (drive >= 26 || !_drives[drive].lookup(canon, e)) return false;
    lba = e.lba, size = e.size, is_dir = e.dir;
    return true;
}

bool Dos::iso_list(uint8_t drive, const std::string& canon) {
    CdImage::Entry dir;
    std::vector<CdImage::Entry> entries;
    if (drive >= 26 || !_drives[drive].lookup(canon, dir) || !_drives[drive].list(dir, entries)) return false;
    for (const auto& e : entries) {
        const bool dot = e.name == "." || e.name == "..";
        if (dot && canon == "\\") continue;
        Entry x{};
        const std::string alias = dot ? e.name : dos_alias(e.name.c_str());
        memcpy(x.name, alias.c_str(), alias.size() < sizeof(x.name) ? alias.size() : sizeof(x.name) - 1u);
        x.host = e.name;
        x.attribute = static_cast<uint8_t>((e.dir ? 0x10u : 0x20u) | 1u);
        x.size = e.dir ? 0u : e.size;
        _listing.push_back(x);
    }
    return true;
}

bool Dos::mscdex() {
    const uint16_t ax = static_cast<uint16_t>(_g->rax);
    if ((ax & 0xFF00u) != 0x1500u) return false;
    uint16_t count = 0, first = 0;
    for (uint8_t d = 0; d < 26; ++d)
        if (_drives[d].mounted && _drives[d].is_cd) {
            if (!count) first = d;
            ++count;
        }
    if (!count) return false;
    switch (ax & 0xFFu) {
    case 0x00: return set16(_g->rbx, count), set16(_g->rcx, first), true;
    case 0x0B: {
        const uint16_t d = static_cast<uint16_t>(_g->rcx);
        set16(_g->rbx, 0xADAD);
        set16(_g->rax, d < 26 && _drives[d].mounted && _drives[d].is_cd ? 1 : 0);
        return true;
    }
    case 0x0C: return set16(_g->rbx, 0x0219), true; // MSCDEX 2.25
    case 0x0D: {
        uint32_t at = linear(_g->es.selector, _g->rbx);
        for (uint8_t d = 0; d < 26; ++d)
            if (_drives[d].mounted && _drives[d].is_cd) _vm.put(at++, d);
        return true;
    }
    case 0x08: { // Absolute CD-ROM sector read (2048-byte sectors)
        const uint16_t d = static_cast<uint16_t>(_g->rcx);
        if (d >= 26 || _drives[d].iso_fd < 0) return set16(_g->rax, kBadDrive), set_flag(kEflagsCf, true), true;
        const uint32_t sector = (static_cast<uint32_t>(_g->rsi) << 16) | static_cast<uint16_t>(_g->rdi);
        const uint32_t nsec = static_cast<uint16_t>(_g->rdx);
        if (uint64_t{sector} + nsec > 0x100000000ull) return set16(_g->rax, kDenied), set_flag(kEflagsCf, true), true;
        const uint32_t bytes = nsec * 2048u;
        const uint32_t at = linear(_g->es.selector, _g->rbx);
        uint8_t* const dst = _vm.at(at, bytes);
        if (!dst) return set16(_g->rax, kDenied), set_flag(kEflagsCf, true), true;
        for (uint32_t s = 0; s < nsec; ++s) {
            if (!_drives[d].read_sector(sector + s, dst + s * 2048u)) {
                if (s && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, s * 2048u);
                return set16(_g->rax, kDenied), set_flag(kEflagsCf, true), true;
            }
        }
        if (bytes && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, bytes);
        return set_flag(kEflagsCf, false), true;
    }
    case 0x10: { // Send device driver request (including CD-DA audio IOCTLs & Play/Stop/Resume)
        const uint16_t drv = static_cast<uint16_t>(_g->rcx);
        const Drive* const dp = drv < 26 && _drives[drv].mounted && _drives[drv].is_cd ? &_drives[drv] : &_drives[first];
        const uint32_t req = linear(_g->es.selector, _g->rbx);
        if (!_vm.at(req, 18)) return set_flag(kEflagsCf, true), true;
        const uint8_t cmd = _vm.get<uint8_t>(req + 2u);
        uint16_t status = 0x0100u; // DONE
        if (cdda_playing()) status |= 0x0200u; // BUSY (audio playing)
        if (cmd == 3) { // IOCTL_INPUT
            const uint32_t xfer = linear(_vm.get<uint16_t>(req + 16u), _vm.get<uint16_t>(req + 14u));
            const uint8_t sub = _vm.get<uint8_t>(xfer);
            const uint8_t first_trk = dp->tracks.empty() ? 1 : dp->tracks.front().number;
            const uint8_t last_trk = dp->tracks.empty() ? 1 : dp->tracks.back().number;
            const uint32_t leadout = dp->tracks.empty() ? 75u * 60u : dp->tracks.back().start_lba + dp->tracks.back().length_lba;
            if (sub == 6) _vm.put(xfer + 1u, uint32_t{0x00000210u}); // door closed, data+audio
            else if (sub == 9) _vm.put(xfer + 1u, uint8_t{1});       // media not changed
            else if (sub == 10) { // Audio Disk Info
                _vm.put(xfer + 1u, first_trk);
                _vm.put(xfer + 2u, last_trk);
                _vm.put(xfer + 3u, lba_to_msf_bcd(leadout));
            } else if (sub == 11) { // Audio Track Info
                const uint8_t want = _vm.get<uint8_t>(xfer + 1u);
                uint32_t start = 0;
                uint8_t ctrl = 0x40; // data
                for (const CueTrack& t : dp->tracks)
                    if (t.number == want) { start = t.start_lba, ctrl = t.audio ? 0x00u : 0x40u; break; }
                _vm.put(xfer + 2u, lba_to_msf_bcd(start));
                _vm.put(xfer + 6u, ctrl);
            } else if (sub == 12) { // Audio Q-Channel Info
                const uint32_t cur_lba = _cd_audio.position();
                uint8_t trk = first_trk;
                uint32_t rel = 0;
                for (const CueTrack& t : dp->tracks)
                    if (cur_lba >= t.start_lba && cur_lba < t.start_lba + t.length_lba) {
                        trk = t.number, rel = cur_lba - t.start_lba;
                        break;
                    }
                const uint32_t rmin = rel / (75u * 60u), rsec = (rel / 75u) % 60u, rfrm = rel % 75u;
                const uint32_t amsf = lba_to_msf_bcd(cur_lba);
                _vm.put(xfer + 1u, uint8_t{0x01});
                _vm.put(xfer + 2u, trk);
                _vm.put(xfer + 3u, uint8_t{1});
                _vm.put(xfer + 4u, static_cast<uint8_t>(rmin));
                _vm.put(xfer + 5u, static_cast<uint8_t>(rsec));
                _vm.put(xfer + 6u, static_cast<uint8_t>(rfrm));
                _vm.put(xfer + 7u, uint8_t{0});
                _vm.put(xfer + 8u, static_cast<uint8_t>(amsf >> 16));
                _vm.put(xfer + 9u, static_cast<uint8_t>(amsf >> 8));
                _vm.put(xfer + 10u, static_cast<uint8_t>(amsf));
            } else if (sub == 15) { // Audio Status Info
                _vm.put(xfer + 1u, static_cast<uint16_t>(_cd_audio.paused() ? 1u : 0u));
                _vm.put(xfer + 3u, lba_to_msf_bcd(_cd_audio.position()));
                _vm.put(xfer + 7u, lba_to_msf_bcd(_cd_audio.end_lba()));
            }
        } else if (cmd == 132 && _vm.at(req, 22)) { // Play Audio
            const uint8_t addr_mode = _vm.get<uint8_t>(req + 13u);
            uint32_t start = _vm.get<uint32_t>(req + 14u);
            const uint32_t nsec = _vm.get<uint32_t>(req + 18u);
            if (addr_mode == 1) { // Red Book MSF
                const uint32_t lba = msf_to_lba((start >> 16) & 0xFFu, (start >> 8) & 0xFFu, start & 0xFFu);
                start = lba >= 150u ? lba - 150u : 0u;
            }
            const uint64_t end64 = uint64_t{start} + nsec;
            _cd_audio.play(*dp, start, end64 > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(end64));
            if (nsec > 0 && _machine && _machine->sound()) _machine->sound()->notify_extra(now_ns());
            status = 0x0300u;
        } else if (cmd == 133) { // Stop / Pause Audio
            if (_cd_audio.playing()) _cd_audio.pause();
            else _cd_audio.stop();
            status = 0x0100u;
        } else if (cmd == 136) { // Resume Audio
            const bool resumed = _cd_audio.resume();
            if (resumed) status = 0x0300u;
            if (resumed && _machine && _machine->sound()) _machine->sound()->notify_extra(now_ns());
        }
        _vm.put(req + 3u, status);
        return set_flag(kEflagsCf, false), true;
    }
    default: return set_flag(kEflagsCf, false), true;
    }
}

uint16_t Dos::dos_error() {
    switch (errno) {
    case ENOENT: return kNoFile;
    case ENOTDIR: return kNoPath;
    case EMFILE: return kNoHandles;
    case EEXIST: return kExists;
    default: return kDenied;
    }
}

bool Dos::canonical(const std::string& name, std::string& out, uint8_t* drive_out) const {
    size_t at = 0;
    uint8_t drv = _cur_drive;
    if (name.size() > 1 && name[1] == ':') {
        const char u = upper(name[0]);
        if (u < 'A' || u > 'Z') return false;
        drv = static_cast<uint8_t>(u - 'A');
        at = 2;
    }
    if (drv >= 26 || !_drives[drv].mounted) return false;
    if (drive_out) *drive_out = drv;
    const bool absolute = at < name.size() && (name[at] == '\\' || name[at] == '/');
    const std::string& cwd = _drives[drv].cwd;
    std::string path = absolute || cwd == "\\" ? std::string() : cwd;
    while (at < name.size()) {
        size_t end = name.find_first_of("\\/", at);
        if (end == std::string::npos) end = name.size();
        const std::string part = name.substr(at, end - at);
        at = end + 1;
        if (part.empty() || part == ".") continue;
        if (part == "..") {
            if (path.empty()) return false;
            path.resize(path.rfind('\\'));
            continue;
        }
        if (_long) {
            path += '\\', path += part;
            continue;
        }
        // DOS cuts what is too long and strips trailing spaces from 8.3 name and extension.
        const size_t dot = part.find('.');
        std::string base = part.substr(0, dot).substr(0, kName);
        while (!base.empty() && base.back() == ' ') base.pop_back();
        if (base.empty()) return false;
        std::string cut = base;
        if (dot != std::string::npos && dot + 1 < part.size()) {
            std::string ext = part.substr(dot + 1, kExtension);
            while (!ext.empty() && ext.back() == ' ') ext.pop_back();
            if (!ext.empty()) cut += '.' + ext;
        }
        path += '\\';
        for (const char c : cut) path += upper(c);
    }
    out = path.empty() ? "\\" : path;
    return true;
}

// The file whatever the case of its name; a new one gets small letters.
uint16_t Dos::host_path(const std::string& name, std::string& out, bool create, uint8_t* drive_out) const {
    std::string path;
    uint8_t drv = _cur_drive;
    if (!canonical(name, path, &drv)) return kNoPath;
    if (drive_out) *drive_out = drv;
    if (_drives[drv].iso_fd >= 0) return kDenied;
    out = _drives[drv].root;
    for (size_t at = 1; at < path.size();) {
        size_t end = path.find('\\', at);
        if (end == std::string::npos) end = path.size();
        const std::string part = path.substr(at, end - at);
        at = end + 1;
        const bool last = at > path.size();
        std::string lower;
        lower.reserve(part.size());
        for (const char c : part) lower += c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c;

        std::string candidate = out + '/' + part;
        struct stat st{};
        bool matched = lstat(candidate.c_str(), &st) == 0;
        if (!matched && lower != part) {
            candidate = out + '/' + lower;
            matched = lstat(candidate.c_str(), &st) == 0;
        }
        if (matched) {
            if (S_ISLNK(st.st_mode)) return kDenied;
            if (!last && !S_ISDIR(st.st_mode)) return kNoPath;
            out = candidate;
            continue;
        }

        DIR* d = opendir(out.c_str());
        if (!d) return kNoPath;
        std::string found;
        const bool alias = part.find('~') != std::string::npos; // of a name DOS cannot have
        while (const dirent* e = readdir(d))
            if (!strcasecmp(e->d_name, part.c_str()) || (alias && !strcasecmp(dos_alias(e->d_name).c_str(), part.c_str()))) {
                found = e->d_name;
                break;
            }
        closedir(d);
        if (!found.empty()) {
            candidate = out + '/' + found;
            if (lstat(candidate.c_str(), &st) != 0) return last ? kNoFile : kNoPath;
            if (S_ISLNK(st.st_mode)) return kDenied;
            if (!last && !S_ISDIR(st.st_mode)) return kNoPath;
            out = candidate;
            continue;
        }
        if (!last || !create) return last ? kNoFile : kNoPath;
        out += '/';
        out += _long ? part : lower;
    }
    return kOk;
}

uint16_t Dos::resolve_dir_fd(uint8_t drv, const std::string& canon, int& dir_fd) const {
    dir_fd = -1;
    if (drv >= 26u || !_drives[drv].mounted || _drives[drv].dir_fd < 0) return kNoPath;
    if (canon.empty() || canon[0] != '\\') return kNoPath;
#ifdef O_NOFOLLOW
    constexpr int kNoFollow = O_NOFOLLOW;
#else
    constexpr int kNoFollow = 0;
#endif
    int cur = openat(_drives[drv].dir_fd, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (cur < 0) return dos_error();
#if !defined(__linux__)
    std::string cur_path = _drives[drv].root;
#endif
    for (size_t at = 1; at < canon.size();) {
        size_t end = canon.find('\\', at);
        if (end == std::string::npos) end = canon.size();
        const std::string part = canon.substr(at, end - at);
        at = end + 1;
        if (part.empty() || part == "." || part == "..") {
            close(cur);
            return kNoPath;
        }
        std::string lower;
        lower.reserve(part.size());
        for (const char c : part) lower += c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c;

        int next = openat(cur, part.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
        std::string matched_name = part;
        if (next < 0 && lower != part) {
            next = openat(cur, lower.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
            matched_name = lower;
        }
        if (next < 0) {
#ifdef ELOOP
            if (errno == ELOOP) {
                close(cur);
                return kDenied;
            }
#endif
            if (errno == ENOTDIR) {
                close(cur);
                return kNoPath;
            }
            std::string found;
            const bool alias = part.find('~') != std::string::npos;
#if defined(__linux__)
            const int scan_fd = openat(cur, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
            if (scan_fd >= 0) {
                DIR* d = fdopendir(scan_fd);
                if (d) {
                    while (const dirent* e = readdir(d))
                        if (!strcasecmp(e->d_name, part.c_str()) || (alias && !strcasecmp(dos_alias(e->d_name).c_str(), part.c_str()))) {
                            found = e->d_name;
                            break;
                        }
                    closedir(d);
                } else {
                    close(scan_fd);
                }
            }
#else
            if (DIR* d = opendir(cur_path.c_str())) {
                while (const dirent* e = readdir(d))
                    if (!strcasecmp(e->d_name, part.c_str()) || (alias && !strcasecmp(dos_alias(e->d_name).c_str(), part.c_str()))) {
                        found = e->d_name;
                        break;
                    }
                closedir(d);
            }
#endif
            if (found.empty() || found == "." || found == "..") {
                close(cur);
                return kNoPath;
            }
            next = openat(cur, found.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
            matched_name = found;
            if (next < 0) {
                const int err = errno;
                close(cur);
#ifdef ELOOP
                if (err == ELOOP) return kDenied;
#else
                (void)err;
#endif
                return kNoPath;
            }
        }
        close(cur);
        cur = next;
#if !defined(__linux__)
        cur_path += '/';
        cur_path += matched_name;
#else
        (void)matched_name;
#endif
    }
    dir_fd = cur;
    return kOk;
}

uint16_t Dos::resolve_parent_fd(uint8_t drv, const std::string& canon, int& parent_fd, std::string& leaf, bool create) const {
    parent_fd = -1;
    leaf.clear();
    if (drv >= 26u || !_drives[drv].mounted || _drives[drv].dir_fd < 0) return kNoPath;
    if (canon.size() <= 1u || canon[0] != '\\') return kDenied;
    const size_t sep = canon.rfind('\\');
    const std::string parent_canon = sep == 0 ? std::string("\\") : canon.substr(0, sep);
    const std::string part = canon.substr(sep + 1u);
    if (part.empty() || part == "." || part == "..") return kNoPath;
    int dir = -1;
    if (const uint16_t err = resolve_dir_fd(drv, parent_canon, dir)) return err;

    std::string lower;
    lower.reserve(part.size());
    for (const char c : part) lower += c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c;

#if defined(__linux__)
    struct stat st{};
    if (fstatat(dir, part.c_str(), &st, AT_SYMLINK_NOFOLLOW) == 0) {
        parent_fd = dir;
        leaf = part;
        return kOk;
    }
    if (lower != part && fstatat(dir, lower.c_str(), &st, AT_SYMLINK_NOFOLLOW) == 0) {
        parent_fd = dir;
        leaf = lower;
        return kOk;
    }
    std::string found;
    const bool alias = part.find('~') != std::string::npos;
    const int scan_fd = openat(dir, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (scan_fd >= 0) {
        DIR* d = fdopendir(scan_fd);
        if (d) {
            while (const dirent* e = readdir(d))
                if (!strcasecmp(e->d_name, part.c_str()) || (alias && !strcasecmp(dos_alias(e->d_name).c_str(), part.c_str()))) {
                    found = e->d_name;
                    break;
                }
            closedir(d);
        } else {
            close(scan_fd);
        }
    }
    if (!found.empty() && found != "." && found != "..") {
        parent_fd = dir;
        leaf = found;
        return kOk;
    }
    if (!create) {
        close(dir);
        return kNoFile;
    }
    parent_fd = dir;
    leaf = _long ? part : lower;
    return kOk;
#else
    const std::string full_dos = std::string(1, static_cast<char>('A' + drv)) + ":" + canon;
    std::string resolved;
    const uint16_t err = host_path(full_dos, resolved, create);
    if (err != kOk) {
        close(dir);
        return err;
    }
    const size_t sl = resolved.rfind('/');
    leaf = sl == std::string::npos ? resolved : resolved.substr(sl + 1u);
    parent_fd = dir;
    return kOk;
#endif
}

// --- Handles: a byte of the program's table is an index into _files. ---

uint16_t Dos::jft(uint16_t psp, uint32_t& at) const {
    const uint32_t table = _vm.get<uint32_t>(linear(psp, 0x34));
    at = linear(static_cast<uint16_t>(table >> 16), table);
    return _vm.get<uint16_t>(linear(psp, 0x32));
}

Dos::File* Dos::file(uint16_t handle) {
    uint32_t at = 0;
    if (handle >= jft(_psp, at)) return nullptr;
    const uint8_t index = _vm.get<uint8_t>(at + handle);
    return index < _files.size() && _files[index].kind != File::kFree ? &_files[index] : nullptr;
}

uint16_t Dos::new_handle(uint8_t index, uint16_t& handle) {
    uint32_t at = 0;
    const uint16_t n = jft(_psp, at);
    for (handle = 0; handle < n; ++handle) {
        if (_vm.get<uint8_t>(at + handle) != 0xFF) continue;
        _vm.put(at + handle, index);
        return kOk;
    }
    return kNoHandles;
}

void Dos::close_index(uint8_t index) {
    if (index >= _files.size() || _files[index].kind == File::kFree || --_files[index].refs) return;
    if (_files[index].kind == File::kHost) close(_files[index].fd);
    _files[index] = File{};
}

uint16_t Dos::close_handle(uint16_t handle) {
    uint32_t at = 0;
    if (!file(handle)) return kBadHandle;
    jft(_psp, at);
    close_index(_vm.get<uint8_t>(at + handle));
    _vm.put(at + handle, static_cast<uint8_t>(0xFF));
    return kOk;
}

int Dos::open_host(const std::string& host, int flags, uint16_t& error, uint8_t drive, int64_t* out_size) const {
    if (drive >= 26 || _drives[drive].dir_fd < 0) {
        error = kDenied;
        return -1;
    }
    const int root_fd = _drives[drive].dir_fd;
    const std::string& root = _drives[drive].root;
    if (host.size() <= root.size() + 1u || host.compare(0, root.size(), root) != 0 || host[root.size()] != '/') {
        error = kDenied;
        return -1;
    }
#ifdef O_NOFOLLOW
    constexpr int kNoFollow = O_NOFOLLOW;
#else
    constexpr int kNoFollow = 0;
#endif
    int dir = root_fd;
    const char* p = host.c_str() + root.size() + 1u;
    std::string leaf;
    for (;;) {
        const char* slash = strchr(p, '/');
        if (!slash) {
            leaf.assign(p);
            if (leaf.empty() || leaf == "." || leaf == "..") {
                if (dir != root_fd) close(dir);
                error = kDenied;
                return -1;
            }
            break;
        }
        const std::string comp(p, static_cast<size_t>(slash - p));
        if (comp.empty() || comp == "." || comp == "..") {
            if (dir != root_fd) close(dir);
            error = kDenied;
            return -1;
        }
        const int next = openat(dir, comp.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
        const int saved = errno;
        if (dir != root_fd) close(dir);
        if (next < 0) {
            errno = saved;
            error = dos_error();
            return -1;
        }
        dir = next;
        p = slash + 1;
    }
    const bool truncate = (flags & O_TRUNC) != 0;
    const int open_flags = (flags & ~O_TRUNC) | O_CLOEXEC | kNoFollow;
    const int fd = openat(dir, leaf.c_str(), open_flags, 0666);
    const int saved = errno;
    if (dir != root_fd) close(dir);
    if (fd < 0) {
        errno = saved;
        error = dos_error();
        return -1;
    }
    struct stat st{};
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        close(fd);
        error = kDenied;
        return -1;
    }
    if (truncate && ftruncate(fd, 0) != 0) {
        const uint16_t err = dos_error();
        close(fd);
        error = err;
        return -1;
    }
    if (out_size) *out_size = truncate ? 0 : static_cast<int64_t>(st.st_size);
    error = kOk;
    return fd;
}

bool Dos::sync_host_pos(File& f) {
    if (f.host_size < 0 || f.host_pos == f.host_synced_pos) return true;
    const off_t at = lseek(f.fd, static_cast<off_t>(f.host_pos), SEEK_SET);
    if (at < 0) return false;
    f.host_synced_pos = f.host_pos = static_cast<int64_t>(at);
    return true;
}

void Dos::note_host_size(const std::string& path, int64_t size, const File* skip) {
    if (path.empty()) return;
    for (File& other : _files) {
        if (&other != skip && other.kind == File::kHost && other.host_size >= 0 && other.path == path) {
            other.host_size = size;
        }
    }
}

uint16_t Dos::open_index(const std::string& name, uint8_t mode, int flags, size_t& index) {
    if (name.empty()) return kNoFile;
    File f{File::kHost, -1, 1, {}};
    if (const Device d = device(name, _ems.installed())) {
        f.kind = d == kCon ? File::kConsole : File::kNull;
    } else {
        std::string canon;
        uint8_t drv = _cur_drive;
        if (!canonical(name, canon, &drv)) return kNoPath;
        if (_drives[drv].iso_fd >= 0) {
            if ((flags & (O_CREAT | O_TRUNC)) || mode != 0) return kDenied;
            uint32_t lba = 0, sz = 0;
            bool is_dir = false;
            if (!iso_lookup(drv, canon, lba, sz, is_dir)) return kNoFile;
            if (is_dir) return kDenied;
            f.kind = File::kIso, f.iso_drive = drv, f.iso_offset = uint64_t{lba} * 2048u, f.iso_size = sz, f.iso_pos = 0;
        } else {
            const uint8_t acc_mode = (mode == 4u) ? 0u : mode;
            if (acc_mode > 2u) return kDenied;
            if (acc_mode == 0u && (flags & O_TRUNC)) return kDenied;
            if (_drives[drv].read_only && ((flags & (O_CREAT | O_TRUNC)) || acc_mode != 0)) return kDenied;
            if (const uint16_t error = host_path(name, f.path, flags & O_CREAT, &drv)) return error;
            struct stat st{};
            if (lstat(f.path.c_str(), &st) == 0 && (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode))) return kDenied;
            const int open_flags = flags | (acc_mode == 0 ? O_RDONLY : acc_mode == 1 ? O_WRONLY : O_RDWR) | O_NONBLOCK;
            uint16_t error = kOk;
            f.drive = drv;
            f.read_only = _drives[drv].read_only;
            f.fd = open_host(f.path, open_flags, error, drv, &f.host_size);
            if (f.fd < 0) return error;
            f.host_pos = f.host_synced_pos = 0;
            if (flags & O_TRUNC) note_host_size(f.path, 0);
        }
    }
    for (index = 0; index < _files.size() && _files[index].kind != File::kFree;) ++index;
    if (index >= 0xFF) {
        if (f.fd >= 0) close(f.fd);
        return kNoHandles;
    }
    if (index == _files.size()) _files.push_back(f);
    else _files[index] = f;
    return kOk;
}

uint16_t Dos::open_file(const std::string& name, uint8_t mode, int flags, uint16_t& handle) {
    size_t index = 0;
    uint16_t error = open_index(name, mode, flags, index);
    if (!error && (error = new_handle(static_cast<uint8_t>(index), handle)) != kOk) close_index(static_cast<uint8_t>(index));
    return error;
}

void Dos::extended_open() {
    const uint16_t action = static_cast<uint16_t>(_g->rdx);
    const std::string name = text(linear(_g->ds.selector, _g->rsi));
    if (name.empty()) return fail(kNoFile);
    bool exists = false;
    if (device(name, _ems.installed()) != kNoDevice) {
        exists = true;
    } else {
        std::string canon;
        uint8_t drv = _cur_drive;
        if (!canonical(name, canon, &drv)) return fail(kNoPath);
        if (_drives[drv].iso_fd >= 0) {
            uint32_t lba = 0, sz = 0;
            bool is_dir = false;
            exists = iso_lookup(drv, canon, lba, sz, is_dir);
        } else {
            std::string path;
            exists = host_path(name, path) == kOk;
        }
    }
    if (exists ? !(action & 3u) : !(action & 0x10u)) return fail(exists ? kExists : kNoFile);
    uint16_t handle = 0;
    if (const uint16_t error = open_file(name, static_cast<uint8_t>(_g->rbx & 7u), !exists ? O_CREAT : action & 2u ? O_TRUNC : 0, handle)) return fail(error);
    set16(_g->rcx, !exists ? 2 : action & 2u ? 3 : 1);
    result(handle);
}

bool Dos::direct_io(uint16_t handle, bool write_op, uint32_t linear_addr, uint32_t total, uint32_t& done, uint16_t& err) {
    done = 0;
    err = 0;
    File* f = file(handle);
    if (!f) { err = kBadHandle; return true; }
    if (f->kind == File::kConsole) return false;
    if (uint64_t{linear_addr} + total > 0x100000000ull) { err = kDenied; return true; }
    if (_machine && _machine->vga_planes_overlap(linear_addr, total)) return false;
    if (f->kind == File::kNull) return true;
    if (write_op) {
        if (f->kind == File::kIso) { err = kDenied; return true; }
        if (!sync_host_pos(*f)) { err = kDenied; return true; }
        if (!total) {
            const off_t pos = f->host_size >= 0 ? static_cast<off_t>(f->host_pos) : lseek(f->fd, 0, SEEK_CUR);
            if (pos < 0 || ftruncate(f->fd, pos) != 0) { err = kDenied; return true; }
            if (f->host_size >= 0) {
                f->host_size = static_cast<int64_t>(pos);
                note_host_size(f->path, f->host_size, f);
            }
            return true;
        }
        const uint8_t* const from = _vm.at(linear_addr, total);
        if (!from) { err = kDenied; return true; }
        for (ssize_t w = 0; done < total; done += static_cast<uint32_t>(w)) {
            if ((w = write(f->fd, from + done, total - done)) <= 0) {
                f->host_pos += done;
                f->host_synced_pos = f->host_pos;
                if (f->host_size >= 0 && f->host_pos > f->host_size) {
                    f->host_size = f->host_pos;
                    note_host_size(f->path, f->host_size, f);
                }
                if (done || errno == ENOSPC) return true;
                err = kDenied;
                return true;
            }
        }
        f->host_pos += done;
        f->host_synced_pos = f->host_pos;
        if (f->host_size >= 0 && f->host_pos > f->host_size) {
            f->host_size = f->host_pos;
            note_host_size(f->path, f->host_size, f);
        }
        return true;
    }
    if (!total) return true;
    uint8_t* const to = _vm.at(linear_addr, total);
    if (!to) { err = kDenied; return true; }
    if (f->kind == File::kIso) {
        if (f->iso_pos >= f->iso_size) return true;
        const Drive& dr = _drives[f->iso_drive];
        const uint32_t avail = f->iso_size - f->iso_pos;
        const uint32_t n = total < avail ? total : avail;
        if (dr.iso_sector_size == 2048u && dr.iso_data_offset == 0) {
            const ssize_t r = pread(dr.iso_fd, to, n, static_cast<off_t>(uint64_t{f->iso_offset} + f->iso_pos));
            if (r < 0) { err = kDenied; return true; }
            done = static_cast<uint32_t>(r);
        } else {
            uint8_t sec[2048]{};
            while (done < n) {
                const uint64_t abs_pos = uint64_t{f->iso_offset} + f->iso_pos + done;
                if (abs_pos / 2048u > 0xFFFFFFFFull || !dr.read_sector(static_cast<uint32_t>(abs_pos / 2048u), sec)) break;
                const uint32_t in_sec = static_cast<uint32_t>(abs_pos % 2048u);
                const uint32_t chunk = (2048u - in_sec) < (n - done) ? (2048u - in_sec) : (n - done);
                memcpy(to + done, sec + in_sec, chunk);
                done += chunk;
            }
        }
        f->iso_pos += done;
        if (done && _vm.software() && _machine) _machine->cpu(0).interpreter().jit().invalidate_range(linear_addr, done);
        return true;
    }
    if (!sync_host_pos(*f)) { err = kDenied; return true; }
    for (ssize_t r = 0; done < total && (r = read(f->fd, to + done, total - done)) != 0; done += static_cast<uint32_t>(r)) {
        if (r < 0) {
            f->host_pos += done;
            f->host_synced_pos = f->host_pos;
            if (done && _vm.software() && _machine) _machine->cpu(0).interpreter().jit().invalidate_range(linear_addr, done);
            err = kDenied;
            return true;
        }
    }
    f->host_pos += done;
    f->host_synced_pos = f->host_pos;
    if (done && _vm.software() && _machine) _machine->cpu(0).interpreter().jit().invalidate_range(linear_addr, done);
    return true;
}

void Dos::read_file() {
    File* f = file(static_cast<uint16_t>(_g->rbx));
    const uint32_t at = linear(_g->ds.selector, _g->rdx), want = static_cast<uint16_t>(_g->rcx);
    uint8_t* to = _vm.at(at, want);
    if (!f) return fail(kBadHandle);
    if (!to) return fail(kDenied);
    if (f->kind == File::kNull || !want) return result(0);
    const bool planar = _machine && _machine->vga_planes_overlap(at, want);
    if (f->kind == File::kIso) {
        if (f->iso_pos >= f->iso_size) return result(0);
        const Drive& dr = _drives[f->iso_drive];
        const uint32_t avail = f->iso_size - f->iso_pos;
        const uint32_t n = want < avail ? want : avail;
        uint32_t done = 0;
        std::vector<uint8_t> scratch;
        uint8_t* dst = to;
        if (planar) {
            scratch.resize(n);
            dst = scratch.data();
        }
        if (dr.iso_sector_size == 2048u && dr.iso_data_offset == 0) {
            const ssize_t r = pread(dr.iso_fd, dst, n, static_cast<off_t>(uint64_t{f->iso_offset} + f->iso_pos));
            if (r < 0) return fail(kDenied);
            done = static_cast<uint32_t>(r);
        } else {
            uint8_t sec[2048]{};
            while (done < n) {
                const uint64_t abs_pos = uint64_t{f->iso_offset} + f->iso_pos + done;
                if (abs_pos / 2048u > 0xFFFFFFFFull || !dr.read_sector(static_cast<uint32_t>(abs_pos / 2048u), sec)) break;
                const uint32_t in_sec = static_cast<uint32_t>(abs_pos % 2048u);
                const uint32_t chunk = (2048u - in_sec) < (n - done) ? (2048u - in_sec) : (n - done);
                memcpy(dst + done, sec + in_sec, chunk);
                done += chunk;
            }
        }
        if (planar && done) _machine->copy_to_guest(at, dst, done);
        f->iso_pos += done;
        if (done && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, done);
        return result(static_cast<uint16_t>(done));
    }
    if (f->kind == File::kHost) {
        if (!sync_host_pos(*f)) return fail(kDenied);
        uint32_t n = 0;
        if (planar) {
            uint8_t buf[4096];
            while (n < want) {
                const uint32_t chunk = (want - n) < sizeof(buf) ? (want - n) : static_cast<uint32_t>(sizeof(buf));
                const ssize_t r = read(f->fd, buf, chunk);
                if (r < 0) {
                    f->host_pos += n;
                    f->host_synced_pos = f->host_pos;
                    if (n && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, n);
                    return fail(kDenied);
                }
                if (r == 0) break;
                _machine->copy_to_guest(at + n, buf, static_cast<uint32_t>(r));
                n += static_cast<uint32_t>(r);
            }
        } else {
            for (ssize_t r = 0; n < want && (r = read(f->fd, to + n, want - n)) != 0; n += static_cast<uint32_t>(r))
                if (r < 0) {
                    f->host_pos += n;
                    f->host_synced_pos = f->host_pos;
                    if (n && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, n);
                    return fail(kDenied);
                }
        }
        f->host_pos += n;
        f->host_synced_pos = f->host_pos;
        if (n && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, n);
        return result(static_cast<uint16_t>(n));
    }
    if (!_console.is_terminal()) {
        uint32_t n = 0;
        for (int c = 0; n < want && (c = _console.read(-1)) >= 0;) {
            const uint8_t b = static_cast<uint8_t>(c);
            if (planar) _machine->copy_to_guest(at + n, &b, 1u);
            else to[n] = b;
            ++n;
            if (c == '\n') break;
        }
        return result(static_cast<uint16_t>(n));
    }
    // A line of the keyboard; what does not fit is for the next call.
    while (_input.empty()) {
        uint16_t code = 0;
        if (!key(true, code)) return again();
        const uint8_t c = static_cast<uint8_t>(code);
        if (c == 3) return echo(c), put_char('\r'), put_char('\n'), end(0, 1);
        if (c == '\b') {
            if (!_line.empty()) _line.pop_back(), put_char('\b'), put_char(' '), put_char('\b');
        } else if (c == '\r') {
            put_char('\r'), put_char('\n');
            _input = !_line.empty() && _line[0] == 0x1A ? std::string() : _line + "\r\n";
            _input_at = 0;
            _line.clear();
            if (_input.empty()) return result(0); // Ctrl-Z ends the input
        } else if (c) {
            _line += static_cast<char>(c);
            echo(c);
        }
    }
    const size_t left = _input.size() - _input_at, n = left < want ? left : want;
    if (planar) _machine->copy_to_guest(at, _input.data() + _input_at, n);
    else memcpy(to, _input.data() + _input_at, n);
    _input_at += n;
    if (_input_at == _input.size()) _input.clear(), _input_at = 0;
    _vm.put(linear(kDosData, kFastKeySlow), static_cast<uint8_t>(_input_at < _input.size() ? 1u : 0u));
    result(static_cast<uint16_t>(n));
}

void Dos::write_file() {
    File* f = file(static_cast<uint16_t>(_g->rbx));
    const uint32_t at = linear(_g->ds.selector, _g->rdx), n = static_cast<uint16_t>(_g->rcx);
    const uint8_t* from = _vm.at(at, n);
    if (!f) return fail(kBadHandle);
    if (!from) return fail(kDenied);
    if (f->kind == File::kIso) return fail(kDenied);
    std::vector<uint8_t> scratch;
    if (n && _machine && _machine->vga_planes_overlap(at, n)) {
        scratch.resize(n);
        if (!_machine->copy_from_guest(at, scratch.data(), n)) return fail(kDenied);
        from = scratch.data();
    }
    if (f->kind == File::kHost) {
        if (!sync_host_pos(*f)) return fail(kDenied);
        if (!n) {
            const off_t pos = f->host_size >= 0 ? static_cast<off_t>(f->host_pos) : lseek(f->fd, 0, SEEK_CUR);
            if (pos < 0 || ftruncate(f->fd, pos) != 0) return fail(kDenied);
            if (f->host_size >= 0) {
                f->host_size = static_cast<int64_t>(pos);
                note_host_size(f->path, f->host_size, f);
            }
            return result(0);
        }
        uint32_t done = 0;
        for (ssize_t w = 0; done < n; done += static_cast<uint32_t>(w))
            if ((w = write(f->fd, from + done, n - done)) <= 0) {
                f->host_pos += done;
                f->host_synced_pos = f->host_pos;
                if (f->host_size >= 0 && f->host_pos > f->host_size) {
                    f->host_size = f->host_pos;
                    note_host_size(f->path, f->host_size, f);
                }
                if (done || errno == ENOSPC) break; // DOS tells of a full disk by the count
                return fail(kDenied);
            }
        f->host_pos += done;
        f->host_synced_pos = f->host_pos;
        if (f->host_size >= 0 && f->host_pos > f->host_size) {
            f->host_size = f->host_pos;
            note_host_size(f->path, f->host_size, f);
        }
        return result(static_cast<uint16_t>(done));
    }
    if (f->kind == File::kConsole && f->fd == 2 && !_console.shares_errors()) {
        _console.flush();
        if (write(2, from, n) < 0) return fail(kDenied);
    } else if (f->kind == File::kConsole) {
        for (uint32_t i = 0; i < n; ++i) put_char(from[i]);
    }
    result(static_cast<uint16_t>(n));
}

// --- INT 21h, AH=44h and 57h ---

void Dos::device_control() {
    const uint8_t function = al();
    if (function == 0x08) return result(1); // a fixed disk
    if (function == 0x09 || function == 0x0E) return set16(_g->rdx, 0), result(0);
    const File* f = file(static_cast<uint16_t>(_g->rbx));
    if (!f) return fail(kBadHandle);
    switch (function) {
    case 0x00: {
        // Input and output are one device in DOS, but two here
        const int fd = f->fd == 2 ? 2 : static_cast<uint16_t>(_g->rbx) == 1u ? 1 : 0;
        const bool terminal = fd == 0 ? _console.is_terminal() : (fd == 1 && _machine->screen_shown()) || isatty(fd);
        uint16_t info = 0x80D3;
        if (f->kind == File::kIso) info = static_cast<uint16_t>(f->iso_drive & 0x3Fu);
        else if (f->kind == File::kHost) info = static_cast<uint16_t>(f->drive & 0x3Fu);
        else if (f->kind == File::kConsole && !terminal) info = 0x0002;
        else if (f->kind == File::kNull) info = 0x8084;
        return set16(_g->rdx, info), result(info);
    }
    case 0x01: return set_flag(kEflagsCf, false);
    case 0x06: {
        uint16_t code = 0;
        bool ready = f->kind != File::kConsole || !_console.is_terminal() || !_input.empty() || key(false, code);
        if (f->kind == File::kIso) {
            ready = f->iso_pos < f->iso_size;
        } else if (f->kind == File::kHost) {
            if (f->host_size >= 0) {
                ready = f->host_pos < f->host_size;
            } else {
                const off_t now = lseek(f->fd, 0, SEEK_CUR);
                struct stat st{};
                ready = fstat(f->fd, &st) == 0 && now < st.st_size;
            }
        }
        return result(ready ? 0xFF : 0);
    }
    case 0x07: return result(0xFF);
    case 0x0A: return set16(_g->rdx, 0), result(0);
    default: return fail(kBadFunction);
    }
}

void Dos::file_time() {
    const File* f = file(static_cast<uint16_t>(_g->rbx));
    if (!f) return fail(kBadHandle);
    uint16_t time = 0, date = 0;
    if (al() == 0) {
        struct stat st{};
        if (f->kind == File::kHost && f->fd >= 0 && fstat(f->fd, &st) == 0) dos_time(st.st_mtime, time, date);
        return set16(_g->rcx, time), set16(_g->rdx, date), set_flag(kEflagsCf, false);
    }
    if (al() != 1) return fail(kBadFunction);
    time = static_cast<uint16_t>(_g->rcx), date = static_cast<uint16_t>(_g->rdx);
    tm t{};
    t.tm_year = 80 + (date >> 9), t.tm_mon = (date >> 5 & 15) - 1, t.tm_mday = date & 31;
    t.tm_hour = time >> 11, t.tm_min = time >> 5 & 63, t.tm_sec = (time & 31) * 2, t.tm_isdst = -1;
    const time_t when_sec = mktime(&t);
    if (f->kind == File::kIso) return fail(kDenied);
    if (f->kind == File::kHost) {
        if (f->read_only || (f->drive < 26u && _drives[f->drive].read_only)) return fail(kDenied);
        if (f->fd < 0) return fail(kDenied);
        struct stat fd_st{};
        if (fstat(f->fd, &fd_st) != 0 || !S_ISREG(fd_st.st_mode)) return fail(kDenied);
#if defined(__linux__)
        const timespec times[2] = {{when_sec, 0}, {when_sec, 0}};
        if (futimens(f->fd, times) != 0) return fail(dos_error());
#else
        if (f->path.empty() || f->path == ".") return fail(kDenied);
        struct stat st{};
        if (lstat(f->path.c_str(), &st) != 0 || S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) return fail(kDenied);
        if (st.st_dev != fd_st.st_dev || st.st_ino != fd_st.st_ino) return fail(kDenied);
        const timeval when{when_sec, 0}, times[2] = {when, when};
        if (utimes(f->path.c_str(), times) != 0) return fail(dos_error());
#endif
    }
    set_flag(kEflagsCf, false);
}

} // namespace vrtl
