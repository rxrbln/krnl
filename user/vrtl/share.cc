// vrtl: a directory of the host that the guest uses as a file system
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "share.h"

#include "common/fs_space.h"
#if !defined(__linux__)
#include "common/ring_client.h"
#include "common/shm_map.h"
#endif
#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/time.h"
#include "libc/sys/uio.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr uint32_t kFilePermissions = 0777, kDirPermissions = 01777;
#ifdef O_NOFOLLOW
constexpr int kNoFollow = O_NOFOLLOW;
#else
constexpr int kNoFollow = 0;
#endif

bool is_name(std::string_view name) { return !name.empty() && name != "." && name != ".." && name.find('/') == name.npos && name.find('\0') == name.npos; }

int result(int r) { return r < 0 ? errno : 0; }

} // namespace

bool ShareSpec::parse(const char* text) {
    constexpr std::string_view kReadOnly = ",ro";
    std::string_view all = text;
    const size_t equals = all.find('=');
    if (equals == all.npos || equals == 0 || equals + 1 == all.size()) return false;
    read_only = all.size() > kReadOnly.size() && all.substr(all.size() - kReadOnly.size()) == kReadOnly;
    if (read_only) all = all.substr(0, all.size() - kReadOnly.size());
    tag = std::string(all.substr(0, equals));
    directory = std::string(all.substr(equals + 1));
    return !directory.empty();
}

Share::DirFd::~DirFd() {
    if (owned && fd >= 0) close(fd);
}

Share::Share(const ShareSpec& spec, int root_fd)
    : _directory(spec.directory), _root_fd(root_fd), _root_dir(std::make_shared<DirFd>(root_fd, false)), _read_only(spec.read_only) {
    while (!_directory.empty() && _directory.back() == '/') _directory.pop_back(); // paths go on with one
    _nodes.emplace(kRoot, Node{0, {}, 1, 0, S_IFDIR, false, {}, _root_dir});
}

Share::~Share() {
    _nodes.clear();
    _root_dir.reset();
    if (_root_fd >= 0) close(_root_fd);
}

Share* Share::open(const ShareSpec& spec) {
    std::string dir = spec.directory;
    while (dir.size() > 1u && dir.back() == '/') dir.pop_back();
    const int root_fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
    struct stat st{};
    int error = root_fd < 0 ? errno : result(fstat(root_fd, &st));
    if (!error && !S_ISDIR(st.st_mode)) error = ENOTDIR;
    if (!error) return new Share(spec, root_fd);
    if (root_fd >= 0) close(root_fd);
    fprintf(stderr, "vrtl: cannot share %s: %s\n", spec.directory.c_str(), strerror(error));
    return nullptr;
}

std::string Share::key(Id directory, std::string_view name) {
    std::string k(reinterpret_cast<const char*>(&directory), sizeof(directory));
    k.append(name.data(), name.size());
    return k;
}

int Share::path_of(Id id, std::string& path, uint32_t* kind) {
    Guard guard(_mutex);
    std::vector<const std::string*> names;
    size_t depth = 0;
    for (Id at = id; at != kRoot;) {
        if (++depth > kMaxNodes) return EIO;
        const auto it = _nodes.find(at);
        if (it == _nodes.end()) return EBADF;
        if (it->second.gone) return ENOENT;
        if (at == id && kind) *kind = it->second.kind;
        names.push_back(&it->second.name);
        at = it->second.parent;
    }
    if (id == kRoot && kind) *kind = S_IFDIR;
    path = _directory;
    for (size_t i = names.size(); i-- > 0;) path += '/', path += *names[i];
    if (path.empty()) path = "/";
    return 0;
}

int Share::path_in(Id directory, std::string_view name, std::string& path) {
    uint32_t kind = 0;
    if (!is_name(name)) return EINVAL;
    if (const int error = path_of(directory, path, &kind)) return error;
    if (kind != S_IFDIR) return ENOTDIR;
    if (path != "/") path += '/';
    path.append(name.data(), name.size());
    return 0;
}

int Share::verify_no_symlinks(const std::string& path, bool check_leaf) const {
    const size_t base = _directory.size();
    if (path.size() <= base + 1u) return 0;
    for (size_t pos = base; pos < path.size();) {
        const size_t next = path.find('/', pos + 1u);
        const bool is_leaf = next == path.npos;
        if (is_leaf && !check_leaf) break;
        const std::string sub = is_leaf ? path : path.substr(0, next);
        struct stat st{};
        if (lstat(sub.c_str(), &st) != 0) return errno;
        if (S_ISLNK(st.st_mode)) return is_leaf ? EOPNOTSUPP : ENOTDIR;
        if (!is_leaf && !S_ISDIR(st.st_mode)) return ENOTDIR;
        if (is_leaf) break;
        pos = next;
    }
    return 0;
}

int Share::dir_fd_of(Id id, DirFdPtr& out) {
    if (id == kRoot) {
        out = _root_dir;
        return 0;
    }
    struct Step {
        Id id;
        std::string name;
    };
    std::vector<Step> steps;
    DirFdPtr base;
    {
        Guard guard(_mutex);
        size_t depth = 0;
        for (Id at = id;;) {
            if (++depth > kMaxNodes) return EIO;
            const auto it = _nodes.find(at);
            if (it == _nodes.end()) return EBADF;
            if (it->second.gone) return ENOENT;
            if (it->second.kind != S_IFDIR) return ENOTDIR;
            if (it->second.dir_fd) {
                base = it->second.dir_fd;
                break;
            }
            if (at == kRoot) {
                base = _root_dir;
                break;
            }
            steps.push_back({at, it->second.name});
            at = it->second.parent;
        }
    }
    DirFdPtr cur = std::move(base);
    for (size_t i = steps.size(); i-- > 0;) {
        const int fd = openat(cur->fd, steps[i].name.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
        if (fd < 0) return errno;
        DirFdPtr next = std::make_shared<DirFd>(fd, true);
        {
            Guard guard(_mutex);
            if (_cached_dirs < kMaxDirFds) {
                if (const auto it = _nodes.find(steps[i].id); it != _nodes.end() && !it->second.gone && !it->second.dir_fd) {
                    it->second.dir_fd = next;
                    ++_cached_dirs;
                }
            }
        }
        cur = std::move(next);
    }
    out = std::move(cur);
    return 0;
}

int Share::open_regular(Id parent_id, std::string_view name, int flags, const struct stat* expected, mode_t create_mode) {
    if (!is_name(name)) return -EINVAL;
    DirFdPtr parent;
    if (const int err = dir_fd_of(parent_id, parent)) return -err;
    const std::string leaf(name);
    const int oflags = (flags & ~O_TRUNC) | O_CLOEXEC | O_NONBLOCK | kNoFollow;
    const int fd = (oflags & O_CREAT) ? openat(parent->fd, leaf.c_str(), oflags, create_mode) : openat(parent->fd, leaf.c_str(), oflags);
    if (fd < 0) return -errno;
    struct stat fst{};
    if (fstat(fd, &fst) != 0) {
        const int err = errno;
        close(fd);
        return -err;
    }
    if (!S_ISREG(fst.st_mode) || (expected && (fst.st_ino != expected->st_ino || fst.st_dev != expected->st_dev))) {
        close(fd);
        return -ENOENT;
    }
    return fd;
}

int Share::enter_stat(Id directory, std::string_view name, const struct stat& st, Id& id) {
    const std::string k = key(directory, name);
    Guard guard(_mutex);
    const auto parent = _nodes.find(directory);
    if (parent == _nodes.end()) return EBADF;
    if (parent->second.gone) return ENOENT;
    if (const auto known = _names.find(k); known != _names.end()) {
        Node& n = _nodes.find(known->second)->second;
        if (n.kind == (st.st_mode & S_IFMT)) {
            ++n.lookup_refs;
            id = known->second;
            return 0;
        }
        n.gone = true; // the host has replaced it
        if (n.dir_fd && n.dir_fd->owned) n.dir_fd.reset(), --_cached_dirs;
        _names.erase(k);
    }
    if (_nodes.size() >= kMaxNodes) return ENOMEM;
    ++parent->second.child_refs;
    id = _next++;
    _nodes.emplace(id, Node{directory, std::string(name), 1, 0, st.st_mode & S_IFMT, false, {}, {}});
    _names.emplace(k, id);
    return 0;
}

// The node of an existing file, which may be known already
int Share::enter(Id directory, std::string_view name, const std::string& path, Id& id, struct stat& st) {
    if (lstat(path.c_str(), &st) != 0) return errno;
    return enter_stat(directory, name, st, id);
}

bool Share::keep(Id id) {
    Guard guard(_mutex);
    const auto it = _nodes.find(id);
    if (it == _nodes.end()) return false;
    ++it->second.lookup_refs;
    return true;
}

void Share::forget(Id id, uint64_t times) {
    Guard guard(_mutex);
    if (id == kRoot) return;
    auto it = _nodes.find(id);
    if (it == _nodes.end()) return;
    __atomic_add_fetch(&_gen, 1u, __ATOMIC_RELEASE);
    Node& first = it->second;
    first.lookup_refs -= times < first.lookup_refs ? times : first.lookup_refs;
    while (id != kRoot) {
        it = _nodes.find(id);
        if (it == _nodes.end()) return;
        Node& n = it->second;
        if (n.lookup_refs || n.child_refs) return;
        if (!n.gone) _names.erase(key(n.parent, n.name));
        if (n.dir_fd && n.dir_fd->owned) n.dir_fd.reset(), --_cached_dirs;
        const Id parent = n.parent;
        _nodes.erase(it);
        id = parent;
        if (id != kRoot) {
            if (const auto pit = _nodes.find(id); pit != _nodes.end() && pit->second.child_refs) --pit->second.child_refs;
        }
    }
}

void Share::reset() {
    Guard guard(_mutex);
    _nodes.clear();
    _names.clear();
    _cached_dirs = 0;
    _nodes.emplace(kRoot, Node{0, {}, 1, 0, S_IFDIR, false, {}, _root_dir});
    _next = kRoot + 1u;
    __atomic_add_fetch(&_gen, 1u, __ATOMIC_RELEASE);
}

// The name leads to something else from now on.
Share::Id Share::detach(Id directory, std::string_view name) {
    Guard guard(_mutex);
    const auto it = _names.find(key(directory, name));
    if (it == _names.end()) return 0;
    const Id id = it->second;
    Node& n = _nodes.find(id)->second;
    n.gone = true;
    if (n.dir_fd && n.dir_fd->owned) n.dir_fd.reset(), --_cached_dirs;
    _names.erase(it);
    __atomic_add_fetch(&_gen, 1u, __ATOMIC_RELEASE);
    return id;
}

int Share::look(Id id, const std::string& path, struct stat& st) const {
    return result(id == kRoot ? fstat(_root_fd, &st) : lstat(path.c_str(), &st));
}

int Share::lookup(Id directory, std::string_view name, Id& id, struct stat& st) {
    if (!is_name(name)) return EINVAL;
    Paths paths(*this, false);
#if defined(__linux__)
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    const std::string leaf(name);
    if (fstatat(dir->fd, leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0) return errno;
    return enter_stat(directory, name, st, id);
#else
    std::string path;
    if (const int error = path_in(directory, name, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    return enter(directory, name, path, id, st);
#endif
}

int Share::stat_entry(Id directory, ShareEntry& entry) {
    if (!is_name(entry.name)) return EINVAL;
    struct stat st{};
    Paths paths(*this, false);
#if defined(__linux__)
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    if (fstatat(dir->fd, entry.name.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0) return errno;
#else
    std::string path;
    if (const int error = path_in(directory, entry.name, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    if (lstat(path.c_str(), &st) != 0) return errno;
#endif
    entry.inode = st.st_ino;
    entry.mode = st.st_mode;
    return 0;
}

int Share::locate(Id id, Id& directory, std::string& name) {
    Guard guard(_mutex);
    const auto it = _nodes.find(id);
    if (it == _nodes.end()) return EBADF;
    if (id == kRoot) return EBUSY;
    if (it->second.gone) return ENOENT;
    directory = it->second.parent, name = it->second.name;
    return 0;
}

int Share::attributes(Id id, struct stat& st) {
    Paths paths(*this, false);
#if defined(__linux__)
    if (id == kRoot) return result(fstat(_root_fd, &st));
    Id parent_id = kRoot;
    std::string leaf;
    const int error = locate(id, parent_id, leaf);
    if (error != ENOENT) {
        if (error) return error;
        DirFdPtr dir;
        if (const int derr = dir_fd_of(parent_id, dir)) return derr;
        return result(fstatat(dir->fd, leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW));
    }
#else
    std::string path;
    const int error = path_of(id, path);
    if (error != ENOENT) {
        if (error) return error;
        if (const int sym_err = verify_no_symlinks(path, false)) return sym_err;
        return look(id, path, st);
    }
#endif
    std::vector<std::weak_ptr<ShareFile>> files;
    {
        Guard guard(_mutex);
        if (const auto it = _nodes.find(id); it != _nodes.end()) files = it->second.files;
    }
    for (const auto& f : files)
        if (const ShareFilePtr open = f.lock()) return result(fstat(open->fd, &st));
    return ENOENT;
}

int Share::change(Id id, const Change& c, const ShareFile* file) {
    uint32_t kind = 0;
    struct stat st{};
    if (_read_only) return EROFS;
    const uint32_t what = c.what & ~(kUid | kGid); // never chown host files from guest
    if ((what & kSize) && c.size > static_cast<uint64_t>(INT64_MAX)) return EINVAL;
    const bool resized = (what & kSize) && file && file->fd >= 0; // it may have no name any more
    if (resized && ftruncate(file->fd, static_cast<off_t>(c.size)) != 0) return errno;
    const bool chmodded = (what & kMode) && file && file->fd >= 0;
    if (chmodded && fchmod(file->fd, c.mode & kFilePermissions) != 0 && errno != ENOSYS) return errno;
    const uint32_t remaining = what & ~((resized ? kSize : 0u) | (chmodded ? kMode : 0u));
    if (!remaining) return 0;
    Paths paths(*this, false);
    Id parent_id = kRoot;
    std::string leaf;
#if defined(__linux__)
    if (id == kRoot) {
        kind = S_IFDIR;
        if (fstat(_root_fd, &st) != 0) return errno;
    } else {
        {
            Guard guard(_mutex);
            const auto it = _nodes.find(id);
            if (it == _nodes.end()) return EBADF;
            if (it->second.gone) return ENOENT;
            kind = it->second.kind;
            parent_id = it->second.parent;
            leaf = it->second.name;
        }
        DirFdPtr pdir;
        if (const int derr = dir_fd_of(parent_id, pdir)) return derr;
        if (fstatat(pdir->fd, leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0) return errno;
    }
#else
    std::string path;
    if (const int error = path_of(id, path, &kind)) return error;
    if (const int error = verify_no_symlinks(path, id != kRoot)) return error;
    if (const int error = look(id, path, st)) return error;
    if (id != kRoot) {
        if (const int loc_err = locate(id, parent_id, leaf)) return loc_err;
    }
#endif
    if ((st.st_mode & S_IFMT) != kind) return ENOENT;
    if (kind == S_IFLNK) return EOPNOTSUPP; // the host would follow it
    if ((remaining & kSize) && kind != S_IFREG) return kind == S_IFDIR ? EISDIR : EINVAL;
    if (kind == S_IFREG && (remaining & (kSize | kMode))) {
        const int fd = open_regular(parent_id, leaf, (remaining & kSize) ? O_WRONLY : O_RDONLY, &st);
        if (fd < 0) return -fd;
        int error = 0;
        if ((remaining & kSize) && ftruncate(fd, static_cast<off_t>(c.size)) != 0) error = errno;
        if (!error && (remaining & kMode) && fchmod(fd, c.mode & kFilePermissions) != 0 && errno != ENOSYS) error = errno;
        close(fd);
        if (error) return error;
    } else if (remaining & kMode) {
        int r = -1;
        if (id == kRoot) {
            r = fchmod(_root_fd, c.mode & kDirPermissions);
        } else if (kind == S_IFDIR) {
            DirFdPtr dir;
            if (const int derr = dir_fd_of(id, dir)) return derr;
            r = fchmod(dir->fd, c.mode & kDirPermissions);
        } else {
            return EOPNOTSUPP; // avoid path-based chmod() symlink TOCTOU on special files
        }
        if (r != 0 && errno != ENOSYS) return errno;
    }
    if (remaining & (kAtime | kMtime)) {
#if defined(__linux__)
        const timespec times[2] = {{static_cast<time_t>(remaining & kAtime ? c.atime : static_cast<uint64_t>(st.st_atime)), 0},
                                   {static_cast<time_t>(remaining & kMtime ? c.mtime : static_cast<uint64_t>(st.st_mtime)), 0}};
        if (id == kRoot) {
            if (futimens(_root_fd, times) != 0) return errno;
        } else {
            DirFdPtr dir;
            if (const int derr = dir_fd_of(parent_id, dir)) return derr;
            if (utimensat(dir->fd, leaf.c_str(), times, AT_SYMLINK_NOFOLLOW) != 0) return errno;
        }
#else
        const timeval times[2] = {{static_cast<time_t>(remaining & kAtime ? c.atime : static_cast<uint64_t>(st.st_atime)), 0},
                                  {static_cast<time_t>(remaining & kMtime ? c.mtime : static_cast<uint64_t>(st.st_mtime)), 0}};
        if (utimes(path.c_str(), times) != 0) return errno;
#endif
    }
    return 0;
}

void Share::opened(Id id, const ShareFilePtr& file) {
    Guard guard(_mutex);
    const auto it = _nodes.find(id);
    if (it == _nodes.end()) return;
    auto& files = it->second.files;
    for (size_t i = 0; i < files.size();) {
        if (files[i].expired()) files[i] = files.back(), files.pop_back();
        else ++i;
    }
    files.push_back(file);
}

int Share::open(Id id, int flags, ShareFilePtr& file) {
    if (_read_only && ((flags & O_ACCMODE) != O_RDONLY || flags & O_TRUNC)) return EROFS;
    Paths paths(*this, false);
    uint32_t kind = 0;
    Id parent_id = kRoot;
    std::string leaf;
    {
        Guard guard(_mutex);
        const auto it = _nodes.find(id);
        if (it == _nodes.end()) return EBADF;
        if (it->second.gone) return ENOENT;
        kind = it->second.kind;
        parent_id = it->second.parent;
        leaf = it->second.name;
    }
    ShareFilePtr f = std::make_shared<ShareFile>();
    if (kind == S_IFDIR) {
        if ((flags & O_ACCMODE) != O_RDONLY) return EISDIR;
#if defined(__linux__)
        if (const int error = list(id, {}, f->entries)) return error;
#else
        struct stat st{};
        std::string path;
        if (const int error = path_of(id, path)) return error;
        if (const int error = verify_no_symlinks(path, false)) return error;
        if (const int error = look(id, path, st)) return error;
        if (!S_ISDIR(st.st_mode)) return ENOTDIR;
        if (const int error = list(id, path, f->entries)) return error;
#endif
        file = std::move(f);
        return 0;
    }
    if (kind != S_IFREG) return kind == S_IFLNK ? ENOENT : EOPNOTSUPP;
    const bool trunc = (flags & O_TRUNC) != 0;
    const int fd = open_regular(parent_id, leaf, flags & O_ACCMODE, nullptr);
    if (fd < 0) return -fd;
    if (trunc && ftruncate(fd, 0) != 0) {
        const int err = errno;
        close(fd);
        return err;
    }
    f->fd = fd;
    file = std::move(f);
    opened(id, file);
    return 0;
}

int Share::create(Id directory, std::string_view name, int flags, uint32_t mode, Owner /*owner*/, Id& id, struct stat& st, ShareFilePtr& file) {
    if (_read_only) return EROFS;
    if (!is_name(name)) return EINVAL;
    Paths paths(*this, true);
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    const std::string leaf(name);
#if defined(__linux__)
    const bool exists = fstatat(dir->fd, leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) == 0;
#else
    std::string path;
    if (const int error = path_in(directory, name, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    const bool exists = lstat(path.c_str(), &st) == 0;
#endif
    if (exists && (flags & O_EXCL || !S_ISREG(st.st_mode))) return EEXIST;
    const bool trunc = (flags & O_TRUNC) != 0;
    const int fd = open_regular(directory, name, (flags & O_ACCMODE) | (exists ? 0 : O_CREAT | O_EXCL), exists ? &st : nullptr, 0600);
    if (fd < 0) return -fd;
    if (exists && trunc && ftruncate(fd, 0) != 0) {
        const int err = errno;
        close(fd);
        return err;
    }
    file = std::make_shared<ShareFile>(fd);
    int error = 0;
    if (!exists && fchmod(file->fd, mode & kFilePermissions) != 0 && errno != ENOSYS) error = errno;
    if (!error && fstat(file->fd, &st) != 0) error = errno;
    if (!error) error = enter_stat(directory, name, st, id);
    if (!error) opened(id, file);
    else file.reset();
    return error;
}

int Share::make_directory(Id directory, std::string_view name, uint32_t mode, Owner /*owner*/, Id& id, struct stat& st) {
    if (_read_only) return EROFS;
    if (!is_name(name)) return EINVAL;
    Paths paths(*this, true);
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    const std::string leaf(name);
#if defined(__linux__)
    if (mkdirat(dir->fd, leaf.c_str(), 0700) != 0) return errno;
    const int dfd = openat(dir->fd, leaf.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
    if (dfd < 0) return errno;
    int err = 0;
    if (fchmod(dfd, mode & kDirPermissions) != 0 && errno != ENOSYS) err = errno;
    if (!err && fstat(dfd, &st) != 0) err = errno;
    close(dfd);
    if (err) return err;
    return enter_stat(directory, name, st, id);
#else
    std::string path;
    if (const int error = path_in(directory, name, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    if (mkdir(path.c_str(), 0700) != 0) return errno;
    const int dfd = openat(dir->fd, leaf.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
    if (dfd < 0) return errno;
    int err = 0;
    if (fchmod(dfd, mode & kDirPermissions) != 0 && errno != ENOSYS) err = errno;
    if (!err && fstat(dfd, &st) != 0) err = errno;
    close(dfd);
    if (err) return err;
    return enter_stat(directory, name, st, id);
#endif
}

int Share::make_node(Id directory, std::string_view name, uint32_t mode, Id& id, struct stat& st) {
    if (_read_only) return EROFS;
    if (!is_name(name)) return EINVAL;
    const uint32_t ftype = mode & 0170000u;
    if (ftype != 0010000u /* S_IFIFO */ && ftype != 0140000u /* S_IFSOCK */) return EPERM;
#if defined(__linux__)
    Paths paths(*this, true);
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    const std::string leaf(name);
    if (mknodat(dir->fd, leaf.c_str(), ftype | (mode & kFilePermissions), 0) != 0) return errno;
    if (fchmodat(dir->fd, leaf.c_str(), mode & kFilePermissions, 0) != 0 && errno != ENOSYS) return errno;
    if (fstatat(dir->fd, leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0) return errno;
    return enter_stat(directory, name, st, id);
#else
    (void)directory, (void)name, (void)mode, (void)id, (void)st;
    return EPERM;
#endif
}

int Share::hard_link(Id target_id, Id directory, std::string_view name, Id& id, struct stat& st) {
    if (_read_only) return EROFS;
    if (!is_name(name)) return EINVAL;
#if defined(__linux__)
    Paths paths(*this, true);
    Id old_parent = kRoot;
    std::string old_leaf;
    if (const int error = locate(target_id, old_parent, old_leaf)) return error;
    DirFdPtr old_dir, new_dir;
    if (const int error = dir_fd_of(old_parent, old_dir)) return error;
    if (const int error = dir_fd_of(directory, new_dir)) return error;
    const std::string new_leaf(name);
    if (linkat(old_dir->fd, old_leaf.c_str(), new_dir->fd, new_leaf.c_str(), 0) != 0) return errno;
    if (fstatat(new_dir->fd, new_leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0) return errno;
    return enter_stat(directory, name, st, id);
#else
    (void)target_id, (void)directory, (void)name, (void)id, (void)st;
    return EPERM;
#endif
}

int Share::make_link(Id directory, std::string_view name, const std::string& target, Id& id, struct stat& st) {
    if (_read_only) return EROFS;
    if (!is_name(name) || target.empty() || target.size() > abi::kPathMax || target.find('\0') != target.npos) return EINVAL;
    Paths paths(*this, true);
#if defined(__linux__)
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    const std::string leaf(name);
    if (symlinkat(target.c_str(), dir->fd, leaf.c_str()) != 0) return errno;
    if (fstatat(dir->fd, leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0) return errno;
    return enter_stat(directory, name, st, id);
#else
    std::string path;
    if (const int error = path_in(directory, name, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    if (symlink(target.c_str(), path.c_str()) != 0) return errno;
    return enter(directory, name, path, id, st);
#endif
}

int Share::read_link(Id id, std::string& target) {
    Paths paths(*this, false);
    target.resize(abi::kPathMax);
#if defined(__linux__)
    Id parent_id = kRoot;
    std::string leaf;
    if (const int error = locate(id, parent_id, leaf)) return error;
    DirFdPtr dir;
    if (const int error = dir_fd_of(parent_id, dir)) return error;
    const ssize_t n = readlinkat(dir->fd, leaf.c_str(), target.data(), target.size());
#else
    std::string path;
    if (const int error = path_of(id, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    const ssize_t n = readlink(path.c_str(), target.data(), target.size());
#endif
    if (n < 0) return errno;
    target.resize(static_cast<size_t>(n));
    return 0;
}

int Share::remove(Id directory, std::string_view name, bool is_directory, Id* removed) {
    if (removed) *removed = 0;
    if (_read_only) return EROFS;
    if (!is_name(name)) return EINVAL;
    Paths paths(*this, true);
#if defined(__linux__)
    DirFdPtr dir;
    if (const int error = dir_fd_of(directory, dir)) return error;
    const std::string leaf(name);
    if (unlinkat(dir->fd, leaf.c_str(), is_directory ? AT_REMOVEDIR : 0) != 0) return errno;
#else
    std::string path;
    if (const int error = path_in(directory, name, path)) return error;
    if (const int error = verify_no_symlinks(path, false)) return error;
    if ((is_directory ? rmdir(path.c_str()) : unlink(path.c_str())) != 0) return errno;
#endif
    const Id id = detach(directory, name);
    if (removed) *removed = id;
    return 0;
}

int Share::rename(Id from, std::string_view name, Id to, std::string_view new_name, bool replace, Id* replaced, Id* abandoned) {
    if (replaced) *replaced = 0;
    if (abandoned) *abandoned = 0;
    struct stat st{};
    if (_read_only) return EROFS;
    if (!is_name(name) || !is_name(new_name)) return EINVAL;
    Paths paths(*this, true);
#if defined(__linux__)
    if (from == to && name == new_name) return 0;
    DirFdPtr old_dir, new_dir;
    if (const int error = dir_fd_of(from, old_dir)) return error;
    if (const int error = dir_fd_of(to, new_dir)) return error;
    const std::string old_leaf(name), new_leaf(new_name);
    if (!replace && fstatat(new_dir->fd, new_leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW) == 0) return EEXIST;
    if (renameat(old_dir->fd, old_leaf.c_str(), new_dir->fd, new_leaf.c_str()) != 0) return errno;
#else
    std::string old_path, new_path;
    if (const int error = path_in(from, name, old_path)) return error;
    if (const int error = path_in(to, new_name, new_path)) return error;
    if (const int error = verify_no_symlinks(old_path, false)) return error;
    if (const int error = verify_no_symlinks(new_path, false)) return error;
    if (old_path == new_path) return 0;
    if (new_path.size() > old_path.size() && new_path[old_path.size()] == '/' && new_path.compare(0, old_path.size(), old_path) == 0) return EINVAL;
    if (!replace && lstat(new_path.c_str(), &st) == 0) return EEXIST;
    if (::rename(old_path.c_str(), new_path.c_str()) != 0) return errno;
#endif
    const Id rep = detach(to, new_name);
    if (replaced) *replaced = rep;
    Id left = 0;
    {
        Guard guard(_mutex);
        const auto it = _names.find(key(from, name));
        if (it == _names.end()) return 0;
        const Id id = it->second;
        Node& n = _nodes.find(id)->second;
        _names.erase(it);
        const auto parent = _nodes.find(to);
        if (parent == _nodes.end()) { // forgotten meanwhile
            n.gone = true;
            if (n.dir_fd && n.dir_fd->owned) n.dir_fd.reset(), --_cached_dirs;
            if (abandoned) *abandoned = id;
            return 0;
        }
        ++parent->second.child_refs;
        left = n.parent;
        if (left != kRoot) {
            if (const auto old_p = _nodes.find(left); old_p != _nodes.end() && old_p->second.child_refs) --old_p->second.child_refs;
        }
        n.parent = to, n.name = std::string(new_name);
        _names.emplace(key(to, new_name), id);
    }
    if (left != kRoot) forget(left, 0);
    return 0;
}

int Share::list(Id id, const std::string& path, std::vector<ShareEntry>& entries) {
    struct stat st{};
#if defined(__linux__)
    (void)path;
    DirFdPtr dir;
    if (const int error = dir_fd_of(id, dir)) return error;
    const int fd = openat(dir->fd, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return errno;
    if (fstat(fd, &st) != 0) {
        const int err = errno;
        close(fd);
        return err;
    }
    DIR* d = fdopendir(fd);
    if (!d) {
        const int err = errno;
        close(fd);
        return err;
    }
#else
    if (const int error = look(id, path, st)) return error;
    DIR* d = opendir(path.c_str());
    if (!d) return errno;
#endif
    entries.push_back({".", static_cast<uint32_t>(st.st_ino), static_cast<uint32_t>(st.st_mode)});
    uint32_t parent_ino = static_cast<uint32_t>(st.st_ino);
    if (id != kRoot) {
        Id parent_id = kRoot;
        {
            Guard guard(_mutex);
            if (const auto it = _nodes.find(id); it != _nodes.end()) parent_id = it->second.parent;
        }
        DirFdPtr pdir;
        struct stat pst{};
        if (dir_fd_of(parent_id, pdir) == 0 && fstat(pdir->fd, &pst) == 0) parent_ino = static_cast<uint32_t>(pst.st_ino);
    }
    entries.push_back({"..", parent_ino, S_IFDIR});
    constexpr size_t kMaxDirEntries = 65536u;
    while (entries.size() < kMaxDirEntries) {
        const dirent* e = readdir(d);
        if (!e) break;
        if (!is_name(e->d_name)) continue;
        uint32_t mode = e->d_type == DT_DIR ? S_IFDIR : e->d_type == DT_REG ? S_IFREG : 0u;
        uint32_t ino = 0;
#if defined(__linux__)
        if (!mode) {
            if (e->d_type == DT_LNK) mode = S_IFLNK;
            else if (e->d_type == DT_FIFO) mode = S_IFIFO;
            else if (e->d_type == DT_SOCK) mode = S_IFSOCK;
            else if (e->d_type == DT_CHR) mode = S_IFCHR;
            else if (e->d_type == DT_BLK) mode = S_IFBLK;
        }
        if (mode) ino = static_cast<uint32_t>(e->d_ino);
#endif
        entries.push_back({e->d_name, ino, mode});
    }
    closedir(d);
    return 0;
}

ShareFile::~ShareFile() {
    if (fd >= 0) close(fd);
}

#if !defined(__linux__)
namespace {

int share_err_from_abi(int32_t r) {
    switch (r) {
    case abi::kErrNoEnt: return ENOENT;
    case abi::kErrTooBig: return E2BIG;
    case abi::kErrExists: return EEXIST;
    case abi::kErrBusy: return EBUSY;
    case abi::kErrXDev: return EXDEV;
    case abi::kErrNotEmpty: return ENOTEMPTY;
    case abi::kErrNotDir: return ENOTDIR;
    case abi::kErrWouldBlock: return EAGAIN;
    case abi::kErrBadFd: return EBADF;
    case abi::kErrPerm: return EPERM;
    case abi::kErrNoMem: return ENOMEM;
    case abi::kErrReset: return EPIPE;
    case abi::kErrInval: return EINVAL;
    case abi::kErrNotImpl: return ENOSYS;
    case abi::kErrTimedOut: return ETIMEDOUT;
    default: return EIO;
    }
}

struct ShareIoBuf {
    abi::IoRing ring;
    uint32_t shm_id;
    uint8_t* shm_buf;
    bool ring_ready;
    bool shm_failed;

    void ensure_ring() {
        if (!ring_ready) {
            usr::ring_init(ring);
            ring_ready = true;
        }
    }

    bool ensure_shm() {
        ensure_ring();
        if (shm_buf) return true;
        if (shm_failed) return false;
        const int32_t sid = usr::shm_create(ring, usr::kClientShmWindow);
        if (sid <= 0) {
            shm_failed = true;
            return false;
        }
        const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(sid), usr::kClientShmWindow);
        if (!va) {
            (void)usr::shm_unmap(ring, static_cast<uint32_t>(sid));
            shm_failed = true;
            return false;
        }
        shm_id = static_cast<uint32_t>(sid);
        shm_buf = reinterpret_cast<uint8_t*>(va);
        return true;
    }
};

ShareIoBuf& thread_share_io() {
    static thread_local ShareIoBuf io{};
    return io;
}

} // namespace
#endif

int64_t ShareFile::transfer(const Chain& chain, bool in, size_t from, size_t n, uint64_t at) const {
    if (fd < 0) return -EBADF;
    if (at > static_cast<uint64_t>(INT64_MAX) || n > static_cast<uint64_t>(INT64_MAX) - at) return -EINVAL;
    if (n == 0) return 0;
    size_t done = 0;
    int error = 0;
#if defined(__linux__)
    constexpr int kMaxIov = 64;
    iovec iov[kMaxIov]{};
    int count = 0;
    size_t queued = 0;
    auto flush = [&]() -> bool {
        ssize_t r;
        do {
            if (count == 1) r = in ? pread(fd, iov[0].iov_base, iov[0].iov_len, static_cast<off_t>(at + done)) : pwrite(fd, iov[0].iov_base, iov[0].iov_len, static_cast<off_t>(at + done));
            else r = in ? preadv(fd, iov, count, static_cast<off_t>(at + done)) : pwritev(fd, iov, count, static_cast<off_t>(at + done));
        } while (r < 0 && errno == EINTR);
        const size_t expected = queued;
        count = 0, queued = 0;
        if (r < 0) {
            error = errno;
            return false;
        }
        done += static_cast<size_t>(r);
        return static_cast<size_t>(r) == expected;
    };
    const bool ok = chain.each(in, from, n, [&](uint8_t* data, size_t part) {
        if (count && static_cast<uint8_t*>(iov[count - 1].iov_base) + iov[count - 1].iov_len == data) {
            iov[count - 1].iov_len += part;
            queued += part;
            return true;
        }
        if (count == kMaxIov && !flush()) return false;
        iov[count++] = {data, part};
        queued += part;
        return true;
    });
    if (ok && queued) (void)flush();
#else
    ShareIoBuf& io = thread_share_io();
    int8_t srv = __atomic_load_n(&_server, __ATOMIC_RELAXED);
    if (srv < 0) {
        io.ensure_ring();
        const int32_t st = usr::ring_call(io.ring, usr::make_sqe(abi::OpCode::kFileStatus, static_cast<uint32_t>(fd), 0, 0, abi::kStatusGet, 1));
        srv = (st >= 0 && (static_cast<uint32_t>(st) & (abi::kStatusServer | abi::kStatusPipe | abi::kStatusTerminal)) == abi::kStatusServer) ? 1 : 0;
        __atomic_store_n(&_server, srv, __ATOMIC_RELAXED);
    }
    if (srv == 1 && io.ensure_shm()) {
        Chain& mut_chain = const_cast<Chain&>(chain);
        while (done < n) {
            const size_t rem = n - done;
            const uint32_t chunk = rem < usr::kClientShmWindow ? static_cast<uint32_t>(rem) : usr::kClientShmWindow;
            if (!in) {
                const size_t copied = chain.read(from + done, io.shm_buf, chunk);
                if (copied != chunk) {
                    error = EIO;
                    break;
                }
            }
            abi::Sqe sq = usr::make_sqe(in ? abi::OpCode::kRead : abi::OpCode::kWrite, static_cast<uint32_t>(fd), 0, chunk, 0, 2);
            sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            sq.offset = 0;
            sq.aux[0] = io.shm_id;
            sq.aux[1] = at + done;
            const int32_t r = usr::call_service(io.ring, sq);
            if (r == abi::kErrReset && in) break;
            if (r < 0) {
                error = share_err_from_abi(r);
                break;
            }
            if (r == 0) break;
            const size_t got = static_cast<size_t>(r) < chunk ? static_cast<size_t>(r) : chunk;
            if (in) {
                const size_t copied = mut_chain.write(from + done, io.shm_buf, got);
                if (copied != got) {
                    error = EIO;
                    break;
                }
            }
            done += got;
            if (got < chunk) break;
        }
        return error && !done ? -error : static_cast<int64_t>(done);
    }
    uint8_t* run_ptr = nullptr;
    size_t run_len = 0;
    auto flush = [&]() -> bool {
        ssize_t r;
        do {
            r = in ? pread(fd, run_ptr, run_len, static_cast<off_t>(at + done)) : pwrite(fd, run_ptr, run_len, static_cast<off_t>(at + done));
        } while (r < 0 && errno == EINTR);
        const size_t expected = run_len;
        run_ptr = nullptr, run_len = 0;
        if (r < 0) {
            error = errno;
            return false;
        }
        done += static_cast<size_t>(r);
        return static_cast<size_t>(r) == expected;
    };
    const bool ok = chain.each(in, from, n, [&](uint8_t* data, size_t part) {
        if (run_len && run_ptr + run_len == data) {
            run_len += part;
            return true;
        }
        if (run_len && !flush()) return false;
        run_ptr = data, run_len = part;
        return true;
    });
    if (ok && run_len) (void)flush();
#endif
    return error && !done ? -error : static_cast<int64_t>(done);
}

int share_open_flags(uint32_t v) {
    constexpr uint32_t kAccess = 3, kExclusive = 0200, kTruncate = 01000;
    constexpr int kModes[] = {O_RDONLY, O_WRONLY, O_RDWR, O_RDWR};
    return kModes[v & kAccess] | (v & kExclusive ? O_EXCL : 0) | (v & kTruncate ? O_TRUNC : 0);
}

// Only the root of a file system of the host has the file with the numbers.
int Share::space(abi::FsSpace& space) {
    for (std::string at = _directory;; at.resize(at.rfind('/'))) {
        const int fd = ::open((at + "/" + usr::kFsSpaceName).c_str(), O_RDONLY | O_CLOEXEC);
        const bool ok = fd >= 0 && read(fd, &space, sizeof(space)) == sizeof(space) && space.block_size;
        if (fd >= 0) close(fd);
        if (ok) return 0;
        if (at.rfind('/') == at.npos) return ENOSYS;
    }
}

} // namespace vrtl
