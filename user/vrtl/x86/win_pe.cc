// vrtl: Win32 PE32 executable & DLL loader, base relocations, exports, IAT imports, path translation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

uint16_t get16(const uint8_t* p) { return Vm::load<uint16_t>(p); }
uint32_t get32(const uint8_t* p) { return Vm::load<uint32_t>(p); }

int dup_cloexec(int fd) {
    if (fd < 0) return -1;
    const int nfd = ::dup(fd);
    if (nfd >= 0) (void)::fcntl(nfd, F_SETFD, FD_CLOEXEC);
    return nfd;
}

std::string join_host_path(const std::string& base, const std::string& name) {
    if (base.empty()) return name;
    if (base.back() == '/') return base + name;
    return base + "/" + name;
}

// Case-insensitive lookup inside an open directory fd (without following symlinks)
bool find_entry_ci_fd(int dir_fd, const std::string& dir_path, const std::string& name, std::string& matched_out) {
    if (dir_fd < 0 || name.empty() || name == "." || name == "..") return false;
#if defined(__linux__)
    (void)dir_path;
    const int dfd = dup_cloexec(dir_fd);
    if (dfd < 0) return false;
    DIR* d = ::fdopendir(dfd);
    if (!d) {
        ::close(dfd);
        return false;
    }
#else
    (void)dir_fd;
    DIR* d = ::opendir(dir_path.empty() ? "." : dir_path.c_str());
    if (!d) return false;
#endif
    const std::string want = Win::to_lower(name);
    bool found = false;
    while (dirent* e = ::readdir(d)) {
        if (e->d_name[0] == '.' && (e->d_name[1] == '\0' || (e->d_name[1] == '.' && e->d_name[2] == '\0'))) continue;
        if (Win::to_lower(e->d_name) == want) {
            matched_out = e->d_name;
            found = true;
            break;
        }
    }
    ::closedir(d);
    return found;
}

// Stat entry inside an open directory fd without following symlinks
bool stat_entry_nofollow(int dir_fd, const std::string& dir_path, const std::string& name, struct stat& st) {
#if defined(__linux__)
    (void)dir_path;
    return ::fstatat(dir_fd, name.c_str(), &st, AT_SYMLINK_NOFOLLOW) == 0;
#else
    (void)dir_fd;
    const std::string full = join_host_path(dir_path, name);
    return ::lstat(full.c_str(), &st) == 0;
#endif
}

} // namespace

void Win::add_drive(char letter, const char* host_path, bool is_cdrom, bool read_only) {
    if (!host_path || !*host_path) return;
    if (letter >= 'a' && letter <= 'z') letter = static_cast<char>(letter - 'a' + 'A');
    if (letter < 'A' || letter > 'Z') return;
    std::string dir(host_path);
    if (char* const real = ::realpath(host_path, nullptr)) dir = real, ::free(real);
    DriveMap& dm = _drives[letter - 'A'];
    if (dm.dir_fd >= 0) {
        ::close(dm.dir_fd);
        dm.dir_fd = -1;
    }
    dm.image.reset();
    struct stat st{};
    if (is_cdrom && ::stat(dir.c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
        if (!dm.image.mount(dir.c_str())) {
            fprintf(stderr, "vrtl: cannot mount CD image %s\n", dir.c_str());
            dm.host_dir.clear();
            return;
        }
    } else {
        dm.dir_fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    }
    dm.host_dir = dir;
    dm.cdrom = is_cdrom;
    dm.read_only = read_only || is_cdrom;
}

const CdImage* Win::cd_image() const {
    for (const auto& d : _drives)
        for (const auto& track : d.image.tracks)
            if (track.audio && track.length_lba) return &d.image;
    return nullptr;
}

static std::string cd_path(const std::vector<std::string>& comps) {
    std::string path;
    for (const auto& comp : comps) {
        path += '\\';
        path += comp;
    }
    return path.empty() ? "\\" : path;
}

Win::ResolvedPath Win::resolve_win_path(const std::string& win_path) const {
    ResolvedPath rp;
    if (win_path.empty()) return rp;
    std::string p = win_path;
    for (char& c : p) if (c == '\\') c = '/';

    bool rooted = false;
    char drive = _cur_drive;
    bool explicit_drive = false;
    if (p.size() >= 2 && ((p[0] >= 'A' && p[0] <= 'Z') || (p[0] >= 'a' && p[0] <= 'z')) && p[1] == ':') {
        drive = (p[0] >= 'a' && p[0] <= 'z') ? static_cast<char>(p[0] - 'a' + 'A') : p[0];
        explicit_drive = true;
        p = p.substr(2);
        if (!p.empty() && p[0] == '/') {
            rooted = true;
            while (!p.empty() && p[0] == '/') p.erase(p.begin());
        }
    } else if (!p.empty() && p[0] == '/') {
        // Rooted on current drive — never pass through raw POSIX host paths!
        rooted = true;
        while (!p.empty() && p[0] == '/') p.erase(p.begin());
    }

    const int d = drive - 'A';
    if (d < 0 || d >= 26) return rp;
    if (!_drives[d].host_dir.empty()) {
        rp.root_fd = _drives[d].dir_fd;
        if (_drives[d].image.iso_fd >= 0) rp.image = &_drives[d].image;
        rp.root_path = _drives[d].host_dir;
        rp.read_only = _drives[d].read_only || _drives[d].cdrom;
    } else if (drive == 'C' && _exe_dir_fd >= 0) {
        rp.root_fd = _exe_dir_fd;
        rp.root_path = _exe_dir;
        rp.read_only = false;
    } else {
        return rp;
    }
    if (rp.root_fd < 0 && !rp.image) return rp;
    rp.drive = drive;

    // Seed relative paths with guest CWD components on the current drive
    if (!rooted && (!explicit_drive || drive == _cur_drive)) {
        std::string cw = _win_cwd;
        for (char& c : cw) if (c == '\\') c = '/';
        size_t start = 0;
        if (cw.size() >= 2 && cw[1] == ':') start = 2;
        while (start < cw.size() && cw[start] == '/') ++start;
        while (start < cw.size()) {
            const size_t next = cw.find('/', start);
            const std::string seg = next == std::string::npos ? cw.substr(start) : cw.substr(start, next - start);
            start = next == std::string::npos ? cw.size() : next + 1u;
            if (!seg.empty() && seg != "." && seg != "..") rp.comps.push_back(seg);
        }
    }

    // Parse and normalize components; reject any traversal above drive root
    size_t pos = 0;
    while (pos < p.size()) {
        const size_t next = p.find('/', pos);
        const std::string seg = next == std::string::npos ? p.substr(pos) : p.substr(pos, next - pos);
        pos = next == std::string::npos ? p.size() : next + 1u;
        if (seg.empty() || seg == ".") continue;
        if (seg == "..") {
            if (rp.comps.empty()) return ResolvedPath{}; // reject traversal above drive root
            rp.comps.pop_back();
            continue;
        }
        rp.comps.push_back(seg);
    }

    rp.valid = true;
    return rp;
}

int Win::open_dir_nofollow(const ResolvedPath& rp, size_t count, std::string* resolved_path) const {
    if (!rp.valid || rp.root_fd < 0 || count > rp.comps.size()) return -1;
    int cur_fd = dup_cloexec(rp.root_fd);
    if (cur_fd < 0) return -1;
    std::string cur_path = rp.root_path;

    for (size_t i = 0; i < count; ++i) {
        const std::string& seg = rp.comps[i];
        std::string matched = seg;
        int next_fd = ::openat(cur_fd, seg.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        if (next_fd < 0) {
            if (find_entry_ci_fd(cur_fd, cur_path, seg, matched)) {
                next_fd = ::openat(cur_fd, matched.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
            }
        }
        if (next_fd < 0) {
            ::close(cur_fd);
            return -1;
        }
        struct stat st{};
        if (::fstat(next_fd, &st) != 0 || !S_ISDIR(st.st_mode)) {
            ::close(next_fd);
            ::close(cur_fd);
            return -1;
        }
#if !defined(__linux__)
        {
            struct stat lst{};
            if (::lstat(join_host_path(cur_path, matched).c_str(), &lst) != 0 || S_ISLNK(lst.st_mode)) {
                ::close(next_fd);
                ::close(cur_fd);
                return -1;
            }
        }
#endif
        ::close(cur_fd);
        cur_fd = next_fd;
        cur_path = join_host_path(cur_path, matched);
    }

    if (resolved_path) *resolved_path = std::move(cur_path);
    return cur_fd;
}

int Win::win_open(const std::string& win_path, int flags, uint32_t mode, bool write_intent,
                  bool* out_ro, bool* out_is_dir) const {
    if (out_ro) *out_ro = false;
    if (out_is_dir) *out_is_dir = false;
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid || rp.comps.empty()) return -1;
    if (out_ro) *out_ro = rp.read_only;
    if (write_intent && rp.read_only) return -1;
    if (rp.image) {
        CdImage::Entry file;
        if (!rp.image->lookup(cd_path(rp.comps), file)) return -1;
        if (out_is_dir) *out_is_dir = file.dir;
        return rp.image->open_file(file);
    }

    std::string parent_path;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size() - 1u, &parent_path);
    if (dir_fd < 0) return -1;

    std::string leaf = rp.comps.back();
    struct stat lst{};
    bool has_stat = stat_entry_nofollow(dir_fd, parent_path, leaf, lst);
    if (!has_stat) {
        std::string matched;
        if (find_entry_ci_fd(dir_fd, parent_path, leaf, matched)) {
            leaf = matched;
            has_stat = stat_entry_nofollow(dir_fd, parent_path, leaf, lst);
        }
    }
    if (has_stat) {
        if (S_ISLNK(lst.st_mode)) {
            ::close(dir_fd);
            return -1;
        }
        if (S_ISDIR(lst.st_mode)) {
            if (out_is_dir) *out_is_dir = true;
            ::close(dir_fd);
            return -1;
        }
    }

    const bool want_trunc = (flags & O_TRUNC) != 0;
    const int oflags = (flags & ~O_TRUNC) | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC;
    const int fd = (oflags & O_CREAT) ? ::openat(dir_fd, leaf.c_str(), oflags, mode)
                                      : ::openat(dir_fd, leaf.c_str(), oflags);
    ::close(dir_fd);
    if (fd < 0) return -1;
    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        if (out_is_dir && S_ISDIR(st.st_mode)) *out_is_dir = true;
        ::close(fd);
        return -1;
    }
    const int cur_fl = ::fcntl(fd, F_GETFL, 0);
    if (cur_fl >= 0 && (cur_fl & O_NONBLOCK)) (void)::fcntl(fd, F_SETFL, cur_fl & ~O_NONBLOCK);
    if (want_trunc && ::ftruncate(fd, 0) != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

bool Win::win_read_file(const std::string& win_path, std::vector<uint8_t>& bytes, size_t max_bytes) const {
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid) return false;
    if (rp.image) {
        CdImage::Entry file;
        if (!rp.image->lookup(cd_path(rp.comps), file) || file.dir || file.size > max_bytes) return false;
        bytes.reserve(file.size);
        return rp.image->read_file(file, bytes);
    }
    const int fd = win_open(win_path, O_RDONLY, 0, false);
    if (fd < 0) return false;
    struct stat st{};
    if (fstat(fd, &st) != 0 || st.st_size < 0 || static_cast<uint64_t>(st.st_size) > max_bytes) {
        close(fd);
        return false;
    }
    bytes.resize(st.st_size);
    size_t done = 0;
    while (done < bytes.size()) {
        const ssize_t n = pread(fd, bytes.data() + done, bytes.size() - done, done);
        if (n <= 0) break;
        done += n;
    }
    close(fd);
    return done == bytes.size();
}

bool Win::win_stat(const std::string& win_path, struct stat& st, bool* out_ro) const {
    if (out_ro) *out_ro = false;
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid) return false;
    if (out_ro) *out_ro = rp.read_only;
    if (rp.image) {
        CdImage::Entry file;
        if (!rp.image->lookup(cd_path(rp.comps), file)) return false;
        st = {};
        st.st_mode = file.dir ? S_IFDIR | 0555 : S_IFREG | 0444;
        st.st_size = file.size;
        return true;
    }
    if (rp.comps.empty()) return ::fstat(rp.root_fd, &st) == 0;

    std::string parent_path;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size() - 1u, &parent_path);
    if (dir_fd < 0) return false;

    std::string leaf = rp.comps.back();
    bool ok = stat_entry_nofollow(dir_fd, parent_path, leaf, st);
    if (!ok) {
        std::string matched;
        if (find_entry_ci_fd(dir_fd, parent_path, leaf, matched)) {
            leaf = matched;
            ok = stat_entry_nofollow(dir_fd, parent_path, leaf, st);
        }
    }
    ok = ok && !S_ISLNK(st.st_mode);
    ::close(dir_fd);
    return ok;
}

bool Win::win_unlink(const std::string& win_path, bool* out_ro) const {
    if (out_ro) *out_ro = false;
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid || rp.comps.empty()) return false;
    if (out_ro) *out_ro = rp.read_only;
    if (rp.read_only) return false;

    std::string parent_path;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size() - 1u, &parent_path);
    if (dir_fd < 0) return false;

    std::string leaf = rp.comps.back();
    struct stat st{};
    bool has_st = stat_entry_nofollow(dir_fd, parent_path, leaf, st);
    if (!has_st) {
        std::string matched;
        if (find_entry_ci_fd(dir_fd, parent_path, leaf, matched)) {
            leaf = matched;
            has_st = stat_entry_nofollow(dir_fd, parent_path, leaf, st);
        }
    }
    if (!has_st || S_ISLNK(st.st_mode) || S_ISDIR(st.st_mode)) {
        ::close(dir_fd);
        return false;
    }
#if defined(__linux__)
    const bool ok = ::unlinkat(dir_fd, leaf.c_str(), 0) == 0;
#else
    const bool ok = ::unlink(join_host_path(parent_path, leaf).c_str()) == 0;
#endif
    ::close(dir_fd);
    return ok;
}

bool Win::win_mkdir(const std::string& win_path, uint32_t* out_err) const {
    if (out_err) *out_err = 3u;
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid) return false;
    if (rp.comps.empty()) {
        if (out_err) *out_err = 183u; // ERROR_ALREADY_EXISTS (drive root already exists)
        return false;
    }
    if (rp.read_only) {
        if (out_err) *out_err = 5u; // ERROR_ACCESS_DENIED
        return false;
    }

    std::string parent_path;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size() - 1u, &parent_path);
    if (dir_fd < 0) return false;

    const std::string& leaf = rp.comps.back();
    struct stat st{};
    std::string matched;
    if (stat_entry_nofollow(dir_fd, parent_path, leaf, st) || find_entry_ci_fd(dir_fd, parent_path, leaf, matched)) {
        if (out_err) *out_err = 183u; // ERROR_ALREADY_EXISTS
        ::close(dir_fd);
        return false;
    }

#if defined(__linux__)
    const int rc = ::mkdirat(dir_fd, leaf.c_str(), 0755);
#else
    const int rc = ::mkdir(join_host_path(parent_path, leaf).c_str(), 0755);
#endif
    const int err = errno;
    ::close(dir_fd);
    if (rc == 0) {
        if (out_err) *out_err = 0u;
        return true;
    }
    if (out_err) {
        if (err == EEXIST) *out_err = 183u; // ERROR_ALREADY_EXISTS
        else if (err == EACCES || err == EROFS) *out_err = 5u; // ERROR_ACCESS_DENIED
        else *out_err = 3u; // ERROR_PATH_NOT_FOUND
    }
    return false;
}

bool Win::win_rmdir(const std::string& win_path, bool* out_ro) const {
    if (out_ro) *out_ro = false;
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid || rp.comps.empty()) return false;
    if (out_ro) *out_ro = rp.read_only;
    if (rp.read_only) return false;

    std::string parent_path;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size() - 1u, &parent_path);
    if (dir_fd < 0) return false;

    std::string leaf = rp.comps.back();
    struct stat st{};
    bool has_st = stat_entry_nofollow(dir_fd, parent_path, leaf, st);
    if (!has_st) {
        std::string matched;
        if (find_entry_ci_fd(dir_fd, parent_path, leaf, matched)) {
            leaf = matched;
            has_st = stat_entry_nofollow(dir_fd, parent_path, leaf, st);
        }
    }
    if (!has_st || S_ISLNK(st.st_mode) || !S_ISDIR(st.st_mode)) {
        ::close(dir_fd);
        return false;
    }
#if defined(__linux__)
    const bool ok = ::unlinkat(dir_fd, leaf.c_str(), AT_REMOVEDIR) == 0;
#else
    const bool ok = ::rmdir(join_host_path(parent_path, leaf).c_str()) == 0;
#endif
    ::close(dir_fd);
    return ok;
}

bool Win::win_rename(const std::string& src_win, const std::string& dst_win, bool* out_ro) const {
    if (out_ro) *out_ro = false;
    const ResolvedPath srp = resolve_win_path(src_win);
    const ResolvedPath drp = resolve_win_path(dst_win);
    if (!srp.valid || srp.comps.empty() || !drp.valid || drp.comps.empty()) return false;
    if (srp.read_only || drp.read_only) {
        if (out_ro) *out_ro = true;
        return false;
    }

    std::string src_parent, dst_parent;
    const int src_dfd = open_dir_nofollow(srp, srp.comps.size() - 1u, &src_parent);
    if (src_dfd < 0) return false;
    const int dst_dfd = open_dir_nofollow(drp, drp.comps.size() - 1u, &dst_parent);
    if (dst_dfd < 0) {
        ::close(src_dfd);
        return false;
    }

    std::string src_leaf = srp.comps.back();
    std::string dst_leaf = drp.comps.back();
    struct stat st{};
    bool has_src = stat_entry_nofollow(src_dfd, src_parent, src_leaf, st);
    if (!has_src) {
        std::string matched;
        if (find_entry_ci_fd(src_dfd, src_parent, src_leaf, matched)) {
            src_leaf = matched;
            has_src = stat_entry_nofollow(src_dfd, src_parent, src_leaf, st);
        }
    }
    struct stat dst_st{};
    bool has_dst = stat_entry_nofollow(dst_dfd, dst_parent, dst_leaf, dst_st);
    if (!has_dst) {
        std::string matched;
        if (find_entry_ci_fd(dst_dfd, dst_parent, dst_leaf, matched)) {
            dst_leaf = matched;
            has_dst = stat_entry_nofollow(dst_dfd, dst_parent, dst_leaf, dst_st);
        }
    }

    if (!has_src || S_ISLNK(st.st_mode)) {
        ::close(src_dfd);
        ::close(dst_dfd);
        return false;
    }
    if (has_dst && S_ISLNK(dst_st.st_mode)) {
        ::close(src_dfd);
        ::close(dst_dfd);
        return false;
    }

#if defined(__linux__)
    const bool ok = ::renameat(src_dfd, src_leaf.c_str(), dst_dfd, dst_leaf.c_str()) == 0;
#else
    const bool ok = ::rename(join_host_path(src_parent, src_leaf).c_str(),
                             join_host_path(dst_parent, dst_leaf).c_str()) == 0;
#endif
    ::close(src_dfd);
    ::close(dst_dfd);
    return ok;
}

uint64_t Win::filetime(const timespec& t) {
    const int64_t s = t.tv_sec > 0 ? t.tv_sec : 946684800; // 2000-01-01 for a file without a time
    return static_cast<uint64_t>(s + 11644473600) * 10'000'000u + static_cast<uint64_t>(t.tv_nsec) / 100u;
}

Win::FindEntry Win::find_entry(const struct stat& st, bool read_only) {
    FindEntry fe;
    fe.attrs = (S_ISDIR(st.st_mode) ? 0x10u : 0x20u) | (read_only ? 0x01u : 0u); // FILE_ATTRIBUTE_READONLY
    fe.size = S_ISDIR(st.st_mode) ? 0u : static_cast<uint64_t>(st.st_size);
    fe.id = static_cast<uint64_t>(st.st_ino);
    fe.created = filetime(st.st_ctim);
    fe.accessed = filetime(st.st_atim);
    fe.written = filetime(st.st_mtim);
    return fe;
}

bool Win::win_find_entries(const std::string& dir_win, const std::string& pattern, FindState& out) const {
    const ResolvedPath rp = resolve_win_path(dir_win.empty() ? _win_cwd : dir_win);
    if (!rp.valid) return false;

    if (rp.image) {
        CdImage::Entry dir;
        std::vector<CdImage::Entry> entries;
        if (!rp.image->lookup(cd_path(rp.comps), dir) || !rp.image->list(dir, entries)) return false;
        out.entries.clear();
        out.pos = 0;
        for (const auto& entry : entries) {
            if (!wildcard_match(pattern.c_str(), entry.name.c_str())) continue;
            FindEntry fe;
            fe.name = entry.name;
            fe.attrs = entry.dir ? 0x11u : 0x21u;
            fe.size = entry.dir ? 0u : entry.size;
            out.entries.push_back(std::move(fe));
        }
        return !out.entries.empty();
    }

    std::string resolved_dir;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size(), &resolved_dir);
    if (dir_fd < 0) return false;

#if defined(__linux__)
    const int dfd = dup_cloexec(dir_fd);
    if (dfd < 0) {
        ::close(dir_fd);
        return false;
    }
    DIR* d = ::fdopendir(dfd);
    if (!d) {
        ::close(dfd);
        ::close(dir_fd);
        return false;
    }
#else
    DIR* d = ::opendir(resolved_dir.empty() ? "." : resolved_dir.c_str());
    if (!d) {
        ::close(dir_fd);
        return false;
    }
#endif

    out.entries.clear();
    out.pos = 0;
    while (dirent* e = ::readdir(d)) {
        if (!wildcard_match(pattern.c_str(), e->d_name)) continue;
        struct stat st{};
        if (!stat_entry_nofollow(dir_fd, resolved_dir, e->d_name, st)) continue;
        if (S_ISLNK(st.st_mode)) continue;
        FindEntry fe = find_entry(st, rp.read_only);
        fe.name = e->d_name;
        out.entries.push_back(std::move(fe));
    }
    ::closedir(d);
    ::close(dir_fd);
    return !out.entries.empty();
}

std::string Win::translate_path(const std::string& win_path) const {
    const ResolvedPath rp = resolve_win_path(win_path);
    if (!rp.valid || rp.image) return {};
    if (rp.comps.empty()) return rp.root_path;

    std::string parent_path;
    const int dir_fd = open_dir_nofollow(rp, rp.comps.size() - 1u, &parent_path);
    if (dir_fd < 0) return {};

    std::string leaf = rp.comps.back();
    struct stat st{};
    if (!stat_entry_nofollow(dir_fd, parent_path, leaf, st)) {
        std::string matched;
        if (find_entry_ci_fd(dir_fd, parent_path, leaf, matched)) leaf = matched;
    }
    ::close(dir_fd);
    return join_host_path(parent_path, leaf);
}

Win::Module* Win::find_module_by_name(const std::string& name_lower) {
    for (Module& m : _modules) {
        if (m.name == name_lower) return &m;
    }
    // Also match without ".dll" suffix
    const std::string with_dll = name_lower.find('.') == std::string::npos ? (name_lower + ".dll") : name_lower;
    for (Module& m : _modules) {
        if (m.name == with_dll) return &m;
    }
    return nullptr;
}

Win::Module* Win::find_module_by_handle(uint32_t hmod) {
    if (hmod == 0) hmod = _main_hmodule;
    for (Module& m : _modules) {
        if (m.base == hmod) return &m;
    }
    return nullptr;
}

uint32_t Win::get_proc_address(uint32_t hmod, const std::string& name, uint16_t ordinal) {
    Module* m = find_module_by_handle(hmod);
    if (!m) return 0;
    if (m->builtin) {
        return resolve_api(m->name, name, ordinal, false);
    }
    if (!name.empty()) {
        const auto it = m->exports_by_name.find(name);
        if (it != m->exports_by_name.end()) return it->second;
    }
    if (ordinal != 0) {
        const auto it = m->exports_by_ord.find(ordinal);
        if (it != m->exports_by_ord.end()) return it->second;
    }
    return 0;
}

uint32_t Win::load_pe_module(const std::string& host_path, const std::string& mod_name, bool is_exe,
                             std::vector<uint32_t>* init_dlls) {
    const std::string lname = to_lower(mod_name);
    if (Module* existing = find_module_by_name(lname)) {
        ++existing->ref_count;
        return existing->base;
    }
    const int oflags = is_exe ? (O_RDONLY | O_CLOEXEC) : (O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    const int fd = ::open(host_path.c_str(), oflags);
    if (fd < 0) return 0;
    return load_pe_module_fd(fd, host_path, mod_name, is_exe, init_dlls);
}

uint32_t Win::load_pe_module_fd(int fd, const std::string& host_path, const std::string& mod_name, bool is_exe,
                                std::vector<uint32_t>* init_dlls) {
    const std::string lname = to_lower(mod_name);
    if (Module* existing = find_module_by_name(lname)) {
        if (fd >= 0) ::close(fd);
        ++existing->ref_count;
        return existing->base;
    }
    if (fd < 0) return 0;
    if (_modules.size() >= 256u) {
        ::close(fd);
        return 0;
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 0x80) {
        ::close(fd);
        return 0;
    }
    const uint64_t file_size = static_cast<uint64_t>(st.st_size);
    auto read_at = [&](uint64_t off, uint8_t* dst, size_t len) -> bool {
        if (off > file_size || len > file_size - off) return false;
        if (::lseek(fd, static_cast<off_t>(off), SEEK_SET) < 0) return false;
        size_t got = 0;
        while (got < len) {
            const ssize_t n = ::read(fd, dst + got, len - got);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) return false;
            got += static_cast<size_t>(n);
        }
        return true;
    };

    uint8_t dos[64]{};
    if (!read_at(0, dos, sizeof(dos)) || dos[0] != 'M' || dos[1] != 'Z') {
        ::close(fd);
        return 0;
    }
    const uint32_t pe_off = get32(dos + 0x3C);
    uint8_t pe_sig_coff[24]{};
    if (!read_at(pe_off, pe_sig_coff, sizeof(pe_sig_coff)) || memcmp(pe_sig_coff, "PE\0\0", 4) != 0) {
        ::close(fd);
        return 0;
    }

    const uint8_t* coff = pe_sig_coff + 4u;
    const uint16_t machine = get16(coff + 0);
    const uint16_t num_sec = get16(coff + 2);
    const uint16_t opt_sz  = get16(coff + 16);
    if (machine != 0x014Cu || opt_sz < 96u || num_sec > 96u) {
        ::close(fd);
        return 0;
    }
    std::vector<uint8_t> opt_and_secs(size_t{opt_sz} + size_t{num_sec} * 40u);
    if (!read_at(static_cast<uint64_t>(pe_off) + 24u, opt_and_secs.data(), opt_and_secs.size())) {
        ::close(fd);
        return 0;
    }

    const uint8_t* opt = opt_and_secs.data();
    if (get16(opt + 0) != 0x010Bu) { ::close(fd); return 0; } // PE32 only
    const uint32_t entry_rva    = get32(opt + 16);
    const uint32_t pref_base    = get32(opt + 28);
    const uint64_t raw_img_sz   = get32(opt + 56);
    if (raw_img_sz == 0 || raw_img_sz > 0xFFFFF000ull || raw_img_sz > _arena_size / 2u) { ::close(fd); return 0; }
    const uint32_t img_size     = static_cast<uint32_t>((raw_img_sz + 4095ull) & ~4095ull);
    const uint32_t hdr_size     = get32(opt + 60);
    const uint32_t num_rvas     = get32(opt + 92);
    if (img_size == 0 || img_size > _arena_size / 2u || entry_rva >= img_size) { ::close(fd); return 0; }

    auto dir_entry = [&](uint32_t idx, uint32_t& rva, uint32_t& sz) -> bool {
        if (idx >= num_rvas || static_cast<uint64_t>(idx + 1u) * 8ull > opt_sz - 96u) return false;
        rva = get32(opt + 96u + idx * 8u);
        sz  = get32(opt + 96u + idx * 8u + 4u);
        if (rva == 0 || sz == 0 || rva >= img_size) return false;
        if (sz > img_size - rva) sz = img_size - rva;
        return true;
    };

    // Images share the allocation map with heaps and surfaces. Honor the
    // preferred address exactly, especially for images without relocations.
    uint32_t load_base = vm_alloc(pref_base, img_size, 65536u, true);
    uint32_t rel_rva = 0, rel_sz = 0;
    if (!load_base && dir_entry(5u /* BASERELOC */, rel_rva, rel_sz)) {
        if (is_exe) {
            load_base = vm_alloc(0, img_size, 65536u);
        } else {
            // Place relocatable DLLs high so ordinary allocations can grow up.
            uint64_t end = _arena_size;
            for (size_t i = _vm_blocks.size(); i-- > 0;) {
                const auto& block = _vm_blocks[i];
                if (block.free) continue;
                if (end >= img_size && ((end - img_size) & ~65535ull) >= uint64_t{block.va} + block.size) break;
                end = block.va;
            }
            if (end >= uint64_t{kExeDefaultVa} + img_size)
                load_base = vm_alloc(static_cast<uint32_t>(end - img_size) & ~65535u, img_size, 65536u, true);
        }
    }
    if (!load_base || static_cast<uint64_t>(load_base) + img_size > _arena_size) { ::close(fd); return 0; }

    // Stream PE headers + sections directly from fd (supports huge appended overlays like 600MB MPQ installers)
    const uint32_t copy_hdr = (static_cast<uint64_t>(hdr_size) < file_size)
                                  ? (hdr_size < img_size ? hdr_size : img_size)
                                  : (file_size < img_size ? static_cast<uint32_t>(file_size) : img_size);
    if (copy_hdr && !read_at(0, _base + load_base, copy_hdr)) {
        (void)vm_free(load_base);
        ::close(fd);
        return 0;
    }

    const uint8_t* secs = opt + opt_sz;
    for (uint16_t i = 0; i < num_sec; ++i) {
        const uint8_t* sh = secs + size_t{i} * 40u;
        const uint32_t vaddr = get32(sh + 12);
        const uint32_t rsize = get32(sh + 16);
        const uint32_t roff  = get32(sh + 20);
        // Watcom may give .bss a nonzero raw size but no file offset.
        // Keep the zero-filled allocation instead of copying the DOS header.
        if (roff == 0 || rsize == 0 || static_cast<uint64_t>(roff) >= file_size || vaddr >= img_size) continue;
        uint32_t n = rsize;
        if (static_cast<uint64_t>(n) > file_size - roff) n = static_cast<uint32_t>(file_size - roff);
        if (n > img_size - vaddr) n = img_size - vaddr;
        if (static_cast<uint64_t>(load_base) + vaddr + n > _arena_size) {
            (void)vm_free(load_base);
            ::close(fd);
            return 0;
        }
        if (!read_at(roff, _base + load_base + vaddr, n)) {
            (void)vm_free(load_base);
            ::close(fd);
            return 0;
        }
    }
    ::close(fd);

    // 1. Apply .reloc base relocations if relocated away from preferred ImageBase
    const int32_t delta = static_cast<int32_t>(load_base - pref_base);
    if (delta != 0) {
        if (rel_sz) {
            uint32_t off = 0;
            while (off <= rel_sz && rel_sz - off >= 8u &&
                   static_cast<uint64_t>(rel_rva) + off + 8ull <= img_size) {
                const uint32_t page_rva = rd32(load_base + rel_rva + off);
                const uint32_t blk_sz   = rd32(load_base + rel_rva + off + 4u);
                if (blk_sz < 8u || blk_sz > rel_sz - off) break;
                const uint32_t count = (blk_sz - 8u) / 2u;
                for (uint32_t k = 0; k < count; ++k) {
                    const uint16_t ent = rd16(load_base + rel_rva + off + 8u + k * 2u);
                    const uint16_t ty  = ent >> 12;
                    const uint16_t ro  = ent & 0x0FFFu;
                    if (ty == 3u /* HIGHLOW */ && static_cast<uint64_t>(page_rva) + ro + 4ull <= img_size) {
                        const uint32_t target_va = load_base + page_rva + ro;
                        wr32(target_va, rd32(target_va) + static_cast<uint32_t>(delta));
                    }
                }
                off += blk_sz;
            }
        }
    }

    // Register module BEFORE resolving imports (prevents cycles between mutually importing DLLs)
    const size_t mod_idx = _modules.size();
    {
        Module m;
        m.name = lname;
        m.host_path = host_path;
        m.base = load_base;
        m.image_size = img_size;
        m.entry_va = entry_rva ? (load_base + entry_rva) : 0;
        uint32_t rrva = 0, rsz = 0;
        if (dir_entry(2u /* RESOURCE */, rrva, rsz)) {
            m.rsrc_rva = rrva;
            m.rsrc_size = rsz;
        }
        m.ref_count = 1;
        m.builtin = false;
        m.dll_main_done = is_exe;
        _modules.push_back(std::move(m));
    }

    // 2. Parse Export Directory (for DLLs like Storm.dll / smackw32.dll)
    {
        uint32_t exp_rva = 0, exp_sz = 0;
        if (dir_entry(0u /* EXPORT */, exp_rva, exp_sz) && img_size - exp_rva >= 40u) {
            const uint32_t ord_base  = rd32(load_base + exp_rva + 16u);
            const uint32_t raw_funcs = rd32(load_base + exp_rva + 20u);
            const uint32_t raw_names = rd32(load_base + exp_rva + 24u);
            const uint32_t num_funcs = raw_funcs > 65536u ? 65536u : raw_funcs;
            const uint32_t num_names = raw_names > 65536u ? 65536u : raw_names;
            const uint32_t funcs_rva = rd32(load_base + exp_rva + 28u);
            const uint32_t names_rva = rd32(load_base + exp_rva + 32u);
            const uint32_t ords_rva  = rd32(load_base + exp_rva + 36u);
            const uint64_t exp_end   = static_cast<uint64_t>(exp_rva) + exp_sz;
            Module& m = _modules[mod_idx];
            for (uint32_t i = 0; i < num_funcs && static_cast<uint64_t>(funcs_rva) + uint64_t{i} * 4ull + 4ull <= img_size; ++i) {
                const uint32_t fn_rva = rd32(load_base + funcs_rva + i * 4u);
                if (!fn_rva || fn_rva >= img_size) continue;
                if (fn_rva >= exp_rva && fn_rva < exp_end) continue; // forwarder resolved lazily
                m.exports_by_ord[static_cast<uint16_t>(ord_base + i)] = load_base + fn_rva;
            }
            for (uint32_t i = 0; i < num_names &&
                 static_cast<uint64_t>(names_rva) + uint64_t{i} * 4ull + 4ull <= img_size &&
                 static_cast<uint64_t>(ords_rva) + uint64_t{i} * 2ull + 2ull <= img_size; ++i) {
                const uint32_t nrva = rd32(load_base + names_rva + i * 4u);
                const uint16_t oidx = rd16(load_base + ords_rva + i * 2u);
                if (!nrva || nrva >= img_size || oidx >= num_funcs) continue;
                if (static_cast<uint64_t>(funcs_rva) + uint64_t{oidx} * 4ull + 4ull > img_size) continue;
                const uint32_t fn_rva = rd32(load_base + funcs_rva + uint32_t{oidx} * 4u);
                if (!fn_rva || fn_rva >= img_size) continue;
                if (fn_rva >= exp_rva && fn_rva < exp_end) continue; // forwarder resolved lazily
                const std::string ename = read_cstr(load_base + nrva, 256u);
                // Win95 flat thunk DLLs export an LS01 descriptor. Their
                // entry points jump through code generated by the Win16
                // loader. Treat them as missing when that loader is absent.
                if (!is_exe && img_size - fn_rva >= 16u &&
                    memcmp(_base + load_base + fn_rva, "LS01", 4u) == 0 &&
                    memcmp(_base + load_base + fn_rva + 12u, "LB01", 4u) == 0) {
                    _modules.pop_back();
                    (void)vm_free(load_base);
                    return 0;
                }
                if (!ename.empty()) m.exports_by_name[ename] = load_base + fn_rva;
            }
        }
    }

    // 3. Resolve Import Directory (IAT)
    {
        uint32_t imp_rva = 0, imp_sz = 0;
        if (dir_entry(1u /* IMPORT */, imp_rva, imp_sz)) {
            for (uint32_t off = 0; off <= imp_sz && imp_sz - off >= 20u &&
                 static_cast<uint64_t>(imp_rva) + off + 20ull <= img_size; off += 20u) {
                const uint32_t orig_first = rd32(load_base + imp_rva + off + 0u);
                const uint32_t name_rva   = rd32(load_base + imp_rva + off + 12u);
                const uint32_t first_thk  = rd32(load_base + imp_rva + off + 16u);
                if (!name_rva && !first_thk) break;
                if (!name_rva || name_rva >= img_size || !first_thk || first_thk >= img_size) continue;

                const std::string dll_name = to_lower(read_cstr(load_base + name_rva, 256u));
                uint32_t dep_hmod = 0;
                if (Module* dm = find_module_by_name(dll_name)) {
                    dep_hmod = dm->base;
                } else if (dll_name.find('/') == std::string::npos && dll_name.find('\\') == std::string::npos &&
                           dll_name != "." && dll_name != "..") {
                    // Attempt to load real guest DLL from EXE directory or guest CWD without following symlinks
                    int dfd = -1;
                    std::string dep_host;
                    if (_exe_dir_fd >= 0) {
                        dfd = ::openat(_exe_dir_fd, dll_name.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
                        if (dfd >= 0) {
                            dep_host = join_host_path(_exe_dir, dll_name);
                        } else {
                            std::string matched;
                            if (find_entry_ci_fd(_exe_dir_fd, _exe_dir, dll_name, matched)) {
                                dfd = ::openat(_exe_dir_fd, matched.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
                                if (dfd >= 0) dep_host = join_host_path(_exe_dir, matched);
                            }
                        }
                    }
                    if (dfd < 0) {
                        dfd = win_open(dll_name, O_RDONLY, 0, false);
                        if (dfd >= 0) dep_host = translate_path(dll_name);
                    }
                    if (dfd >= 0) {
                        dep_hmod = load_pe_module_fd(dfd, dep_host, dll_name, false, init_dlls);
                    }
                }
                Module* dep_mod = dep_hmod ? find_module_by_handle(dep_hmod) : nullptr;
                const uint32_t lookup_rva = orig_first ? orig_first : first_thk;
                for (uint32_t slot = 0;
                     static_cast<uint64_t>(lookup_rva) + uint64_t{slot} * 4ull + 4ull <= img_size &&
                     static_cast<uint64_t>(first_thk) + uint64_t{slot} * 4ull + 4ull <= img_size; ++slot) {
                    const uint32_t ent = rd32(load_base + lookup_rva + slot * 4u);
                    if (ent == 0) break;
                    uint32_t resolved = 0;
                    if (ent & 0x80000000u) {
                        const uint16_t ord = static_cast<uint16_t>(ent & 0xFFFFu);
                        if (dep_mod && !dep_mod->builtin) resolved = get_proc_address(dep_mod->base, "", ord);
                        if (!resolved) resolved = resolve_api(dll_name, "", ord, true);
                    } else if (static_cast<uint64_t>(ent) + 2ull < img_size) {
                        const std::string fname = read_cstr(load_base + ent + 2u, 256u);
                        if (dep_mod && !dep_mod->builtin) resolved = get_proc_address(dep_mod->base, fname, 0);
                        if (!resolved) resolved = resolve_api(dll_name, fname, 0, true);
                    }
                    wr32(load_base + first_thk + slot * 4u, resolved);
                }
            }
        }
    }

    invalidate_jit(load_base, img_size);
    if (!is_exe && init_dlls) init_dlls->push_back(load_base);
    return load_base;
}

} // namespace vrtl
