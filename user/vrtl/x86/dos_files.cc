// vrtl: DOS: files. Drive C is the current directory of the host.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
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
    if (_root_fd >= 0) close(_root_fd);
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

bool Dos::canonical(const std::string& name, std::string& out) const {
    size_t at = 0;
    if (name.size() > 1 && name[1] == ':') {
        if (upper(name[0]) != 'C') return false;
        at = 2;
    }
    const bool absolute = at < name.size() && (name[at] == '\\' || name[at] == '/');
    std::string path = absolute || _directory == "\\" ? std::string() : _directory;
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
uint16_t Dos::host_path(const std::string& name, std::string& out, bool create) const {
    std::string path;
    if (!canonical(name, path)) return kNoPath;
    out = ".";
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

int Dos::open_host(const std::string& host, int flags, uint16_t& error) const {
    if (_root_fd < 0 || host.size() <= 2 || host[0] != '.' || host[1] != '/') {
        error = kDenied;
        return -1;
    }
#ifdef O_NOFOLLOW
    constexpr int kNoFollow = O_NOFOLLOW;
#else
    constexpr int kNoFollow = 0;
#endif
    int dir = _root_fd;
    const char* p = host.c_str() + 2;
    std::string leaf;
    for (;;) {
        const char* slash = strchr(p, '/');
        if (!slash) {
            leaf.assign(p);
            if (leaf.empty() || leaf == "." || leaf == "..") {
                if (dir != _root_fd) close(dir);
                error = kDenied;
                return -1;
            }
            break;
        }
        const std::string comp(p, static_cast<size_t>(slash - p));
        if (comp.empty() || comp == "." || comp == "..") {
            if (dir != _root_fd) close(dir);
            error = kDenied;
            return -1;
        }
        const int next = openat(dir, comp.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
        const int saved = errno;
        if (dir != _root_fd) close(dir);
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
    if (dir != _root_fd) close(dir);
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
        if (const uint16_t error = host_path(name, f.path, flags & O_CREAT)) return error;
        struct stat st{};
        if (lstat(f.path.c_str(), &st) == 0 && (S_ISLNK(st.st_mode) || !S_ISREG(st.st_mode))) return kDenied;
        const int open_flags = flags | (mode == 0 ? O_RDONLY : mode == 1 ? O_WRONLY : O_RDWR) | O_NONBLOCK;
        uint16_t error = kOk;
        f.fd = open_host(f.path, open_flags, error);
        if (f.fd < 0) return error;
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
    const File* f = file(static_cast<uint16_t>(_g->rbx));
    const uint32_t at = linear(_g->ds.selector, _g->rdx), want = static_cast<uint16_t>(_g->rcx);
    uint8_t* to = _vm.at(at, want);
    if (!f) return fail(kBadHandle);
    if (!to) return fail(kDenied);
    if (f->kind == File::kNull || !want) return result(0);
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
