// vrtl: DOS: files. Drive C is the current directory of the host.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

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
    for (Drive& d : _drives) {
        if (d.dir_fd >= 0) close(d.dir_fd);
        if (d.iso_fd >= 0) close(d.iso_fd);
    }
}

bool Dos::add_drive(char letter, const char* path, bool read_only, bool is_cd) {
    const uint8_t idx = static_cast<uint8_t>(upper(letter) - 'A');
    if (idx >= 26 || !path || !*path) return false;
    Drive& d = _drives[idx];
    if (d.dir_fd >= 0) close(d.dir_fd), d.dir_fd = -1;
    if (d.iso_fd >= 0) close(d.iso_fd), d.iso_fd = -1;
    d = Drive{};
    struct stat st{};
    if (stat(path, &st) != 0) {
        fprintf(stderr, "vrtl: cannot mount %c: at %s: %s\n", 'A' + idx, path, strerror(errno));
        return false;
    }
    if (S_ISREG(st.st_mode) && is_cd) {
        const int fd = ::open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) return fprintf(stderr, "vrtl: cannot open ISO %s: %s\n", path, strerror(errno)), false;
        uint8_t pvd[2048]{};
        if (pread(fd, pvd, sizeof(pvd), 16 * 2048) != sizeof(pvd) || pvd[0] != 1 || memcmp(pvd + 1, "CD001", 5) != 0) {
            close(fd);
            return fprintf(stderr, "vrtl: %s is not a valid ISO-9660 image\n", path), false;
        }
        uint32_t root_lba = 0, root_size = 0;
        memcpy(&root_lba, pvd + 158, 4);
        memcpy(&root_size, pvd + 166, 4);
        d.root = path, d.iso_fd = fd, d.iso_root_lba = root_lba, d.iso_root_size = root_size;
        d.mounted = true, d.read_only = true, d.is_cd = true;
        return true;
    }
    if (!S_ISDIR(st.st_mode)) {
        fprintf(stderr, "vrtl: %s is not a directory\n", path);
        return false;
    }
    const int fd = ::open(path, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open %s: %s\n", path, strerror(errno)), false;
    d.root = path;
    while (d.root.size() > 1u && d.root.back() == '/') d.root.pop_back();
    d.dir_fd = fd, d.mounted = true, d.read_only = read_only || is_cd, d.is_cd = is_cd;
    return true;
}

bool Dos::add_cdrom(const char* path) {
    for (uint8_t d = 3; d < 26; ++d)
        if (!_drives[d].mounted) return add_drive(static_cast<char>('A' + d), path, true, true);
    return false;
}

bool Dos::iso_lookup(uint8_t drive, const std::string& canon, uint32_t& lba, uint32_t& size, bool& is_dir) const {
    if (drive >= 26 || _drives[drive].iso_fd < 0) return false;
    const Drive& d = _drives[drive];
    lba = d.iso_root_lba, size = d.iso_root_size, is_dir = true;
    if (canon == "\\") return true;
    for (size_t at = 1; at < canon.size();) {
        size_t end = canon.find('\\', at);
        if (end == std::string::npos) end = canon.size();
        const std::string want = canon.substr(at, end - at);
        at = end + 1;
        if (!is_dir || size > (4u << 20)) return false;
        std::vector<uint8_t> buf(size);
        if (pread(d.iso_fd, buf.data(), size, static_cast<off_t>(lba) * 2048) != static_cast<ssize_t>(size)) return false;
        bool found = false;
        for (size_t off = 0; off < size;) {
            const uint8_t rec_len = buf[off];
            if (!rec_len) {
                off = (off + 2048u) & ~2047u;
                continue;
            }
            if (off + rec_len > size || rec_len < 34) break;
            const uint8_t id_len = buf[off + 32];
            if (33u + id_len <= rec_len && !(id_len == 1 && (buf[off + 33] == 0 || buf[off + 33] == 1))) {
                std::string name(reinterpret_cast<const char*>(&buf[off + 33]), id_len);
                if (const size_t semi = name.find(';'); semi != std::string::npos) name.resize(semi);
                if (!name.empty() && name.back() == '.') name.pop_back();
                if (!strcasecmp(name.c_str(), want.c_str())) {
                    memcpy(&lba, &buf[off + 2], 4);
                    memcpy(&size, &buf[off + 10], 4);
                    is_dir = (buf[off + 25] & 2u) != 0;
                    found = true;
                    break;
                }
            }
            off += rec_len;
        }
        if (!found) return false;
    }
    return true;
}

bool Dos::iso_list(uint8_t drive, const std::string& canon) {
    uint32_t lba = 0, size = 0;
    bool is_dir = false;
    if (!iso_lookup(drive, canon, lba, size, is_dir) || !is_dir || size > (4u << 20)) return false;
    const Drive& d = _drives[drive];
    std::vector<uint8_t> buf(size);
    if (pread(d.iso_fd, buf.data(), size, static_cast<off_t>(lba) * 2048) != static_cast<ssize_t>(size)) return false;
    for (size_t off = 0; off < size;) {
        const uint8_t rec_len = buf[off];
        if (!rec_len) {
            off = (off + 2048u) & ~2047u;
            continue;
        }
        if (off + rec_len > size || rec_len < 34) break;
        const uint8_t id_len = buf[off + 32];
        if (33u + id_len <= rec_len) {
            std::string name;
            if (id_len == 1 && buf[off + 33] == 0) name = ".";
            else if (id_len == 1 && buf[off + 33] == 1) name = "..";
            else {
                name.assign(reinterpret_cast<const char*>(&buf[off + 33]), id_len);
                if (const size_t semi = name.find(';'); semi != std::string::npos) name.resize(semi);
                if (!name.empty() && name.back() == '.') name.pop_back();
            }
            if (!((name == "." || name == "..") && canon == "\\")) {
                Entry x{};
                const std::string alias = (name == "." || name == "..") ? name : dos_alias(name.c_str());
                memcpy(x.name, alias.c_str(), alias.size() < sizeof(x.name) ? alias.size() : sizeof(x.name) - 1u);
                x.host = name;
                const bool dir = (buf[off + 25] & 2u) != 0;
                x.attribute = static_cast<uint8_t>((dir ? 0x10u : 0x20u) | 1u); // read-only
                uint32_t fsz = 0;
                memcpy(&fsz, &buf[off + 10], 4);
                x.size = dir ? 0u : fsz;
                _listing.push_back(x);
            }
        }
        off += rec_len;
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
        const uint32_t bytes = nsec * 2048u;
        uint8_t* const dst = _vm.at(linear(_g->es.selector, _g->rbx), bytes);
        if (!dst || pread(_drives[d].iso_fd, dst, bytes, static_cast<off_t>(sector) * 2048) != static_cast<ssize_t>(bytes))
            return set16(_g->rax, kDenied), set_flag(kEflagsCf, true), true;
        return set_flag(kEflagsCf, false), true;
    }
    case 0x10: { // Send device driver request
        const uint32_t req = linear(_g->es.selector, _g->rbx);
        if (!_vm.at(req, 18)) return set_flag(kEflagsCf, true), true;
        const uint8_t cmd = _vm.get<uint8_t>(req + 2u);
        if (cmd == 3) { // IOCTL_INPUT
            const uint32_t xfer = linear(_vm.get<uint16_t>(req + 16u), _vm.get<uint16_t>(req + 14u));
            const uint8_t sub = _vm.get<uint8_t>(xfer);
            if (sub == 6) _vm.put(xfer + 1u, uint32_t{0x00000210u}); // door closed, data+audio
            else if (sub == 9) _vm.put(xfer + 1u, uint8_t{1});       // media not changed
            else if (sub == 10) _vm.put(xfer + 1u, uint8_t{1}), _vm.put(xfer + 2u, uint8_t{1}), _vm.put(xfer + 3u, uint32_t{0x00050000u}); // 1 track
        }
        _vm.put(req + 3u, uint16_t{0x0100u}); // DONE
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
        // DOS cuts what is too long.
        const size_t dot = part.find('.');
        std::string cut = part.substr(0, dot).substr(0, kName);
        if (dot != std::string::npos && dot + 1 < part.size()) cut += '.' + part.substr(dot + 1, kExtension);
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

int Dos::open_host(const std::string& host, int flags, uint16_t& error, uint8_t drive) const {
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
    error = kOk;
    return fd;
}

uint16_t Dos::open_index(const std::string& name, uint8_t mode, int flags, size_t& index) {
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
            f.kind = File::kIso, f.iso_drive = drv, f.iso_offset = lba * 2048u, f.iso_size = sz, f.iso_pos = 0;
        } else {
            if (_drives[drv].read_only && ((flags & (O_CREAT | O_TRUNC)) || mode != 0)) return kDenied;
            if (const uint16_t error = host_path(name, f.path, flags & O_CREAT, &drv)) return error;
            struct stat st{};
            if (lstat(f.path.c_str(), &st) == 0 && (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode))) return kDenied;
            const int open_flags = flags | (mode == 0 ? O_RDONLY : mode == 1 ? O_WRONLY : O_RDWR) | O_NONBLOCK;
            uint16_t error = kOk;
            f.fd = open_host(f.path, open_flags, error, drv);
            if (f.fd < 0) return error;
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
    std::string path;
    const bool exists = host_path(name, path) == kOk;
    if (exists ? !(action & 3u) : !(action & 0x10u)) return fail(exists ? kExists : kNoFile);
    uint16_t handle = 0;
    if (const uint16_t error = open_file(name, static_cast<uint8_t>(_g->rbx & 7u), !exists ? O_CREAT : action & 2u ? O_TRUNC : 0, handle)) return fail(error);
    set16(_g->rcx, !exists ? 2 : action & 2u ? 3 : 1);
    result(handle);
}

void Dos::read_file() {
    File* f = file(static_cast<uint16_t>(_g->rbx));
    const uint32_t at = linear(_g->ds.selector, _g->rdx), want = static_cast<uint16_t>(_g->rcx);
    uint8_t* to = _vm.at(at, want);
    if (!f) return fail(kBadHandle);
    if (!to) return fail(kDenied);
    if (f->kind == File::kNull || !want) return result(0);
    if (f->kind == File::kIso) {
        if (f->iso_pos >= f->iso_size) return result(0);
        const uint32_t avail = f->iso_size - f->iso_pos;
        const uint32_t n = want < avail ? want : avail;
        const ssize_t r = pread(_drives[f->iso_drive].iso_fd, to, n, static_cast<off_t>(f->iso_offset + f->iso_pos));
        if (r < 0) return fail(kDenied);
        f->iso_pos += static_cast<uint32_t>(r);
        if (r && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, static_cast<uint32_t>(r));
        return result(static_cast<uint16_t>(r));
    }
    if (f->kind == File::kIso) return fail(kDenied);
    if (f->kind == File::kHost) {
        uint32_t n = 0;
        for (ssize_t r = 0; n < want && (r = read(f->fd, to + n, want - n)) != 0; n += static_cast<uint32_t>(r))
            if (r < 0) {
                if (n && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, n);
                return fail(kDenied);
            }
        if (n && _vm.software()) _machine->cpu(0).interpreter().jit().invalidate_range(at, n);
        return result(static_cast<uint16_t>(n));
    }
    if (!_console.is_terminal()) {
        uint32_t n = 0;
        for (int c = 0; n < want && (c = _console.read(-1)) >= 0;) {
            to[n++] = static_cast<uint8_t>(c);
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
    memcpy(to, _input.data() + _input_at, n);
    _input_at += n;
    if (_input_at == _input.size()) _input.clear(), _input_at = 0;
    result(static_cast<uint16_t>(n));
}

void Dos::write_file() {
    const File* f = file(static_cast<uint16_t>(_g->rbx));
    const uint32_t n = static_cast<uint16_t>(_g->rcx);
    const uint8_t* from = _vm.at(linear(_g->ds.selector, _g->rdx), n);
    if (!f) return fail(kBadHandle);
    if (!from) return fail(kDenied);
    if (f->kind == File::kIso) return fail(kDenied);
    if (f->kind == File::kHost) {
        if (!n) return answer(ftruncate(f->fd, lseek(f->fd, 0, SEEK_CUR)) == 0 ? kOk : kDenied), set16(_g->rax, 0);
        uint32_t done = 0;
        for (ssize_t w = 0; done < n; done += static_cast<uint32_t>(w))
            if ((w = write(f->fd, from + done, n - done)) <= 0) {
                if (done || errno == ENOSPC) break; // DOS tells of a full disk by the count
                return fail(kDenied);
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
        const bool terminal = f->fd == 2 ? isatty(2) : _console.is_terminal();
        const uint16_t info = f->kind == File::kHost || (f->kind == File::kConsole && !terminal) ? 0x0002 : f->kind == File::kNull ? 0x8084 : 0x80D3;
        return set16(_g->rdx, info), result(info);
    }
    case 0x01: return set_flag(kEflagsCf, false);
    case 0x06: {
        uint16_t code = 0;
        bool ready = f->kind != File::kConsole || !_console.is_terminal() || !_input.empty() || key(false, code);
        if (f->kind == File::kIso) return fail(kDenied);
    if (f->kind == File::kHost) {
            const off_t now = lseek(f->fd, 0, SEEK_CUR);
            struct stat st{};
            ready = fstat(f->fd, &st) == 0 && now < st.st_size;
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
    const timeval when{mktime(&t), 0}, times[2] = {when, when};
    if (f->kind == File::kIso) return fail(kDenied);
    if (f->kind == File::kHost) {
        if (f->fd < 0 || f->path.empty() || f->path == ".") return fail(kDenied);
        struct stat st{}, fd_st{};
        if (fstat(f->fd, &fd_st) != 0 || !S_ISREG(fd_st.st_mode)) return fail(kDenied);
        if (lstat(f->path.c_str(), &st) != 0 || S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode)) return fail(kDenied);
        if (st.st_dev != fd_st.st_dev || st.st_ino != fd_st.st_ino) return fail(kDenied);
        utimes(f->path.c_str(), times);
    }
    set_flag(kEflagsCf, false);
}

} // namespace vrtl
