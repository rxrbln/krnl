// vrtl: a directory of the host that the guest uses as a file system
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "sync.h"
#include "virtio.h"
#include "libc/sys/stat.h"

#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vrtl {

struct ShareSpec {
    std::string tag, directory;
    bool read_only = false;
    bool unchanging = false; // the guest may keep all it has seen

    bool parse(const char* text); // TAG=DIRECTORY[,ro]
};

struct ShareEntry {
    std::string name;
    uint32_t inode, mode;
    uint8_t type() const { return static_cast<uint8_t>((mode & S_IFMT) >> 12); } // DT_*
};

// A file or directory that the guest has open
struct ShareFile {
    ShareFile() = default;
    explicit ShareFile(int fd_) : fd(fd_) {}
    ~ShareFile();
    ShareFile(const ShareFile&) = delete;
    ShareFile& operator=(const ShareFile&) = delete;

    // Between the file and the memory of the guest; how many bytes, or a negative errno
    int64_t transfer(const Chain& chain, bool in, size_t from, size_t n, uint64_t at) const;

    int fd = -1;
    std::vector<ShareEntry> entries; // of a directory
#if !defined(__linux__)
    mutable int8_t _server = -1;
#endif
};

using ShareFilePtr = std::shared_ptr<ShareFile>;

// Results are 0 or an errno, which has the same numbers for Linux.
// The guest names files by the ID of their directory and a name in it. It cannot get out of the directory: it reads its links
// itself, so none is ever followed here, and whatever replaces the parts of a path waits until nobody uses one.
class Share {
public:
    using Id = uint64_t;
    static constexpr Id kRoot = 1;

    struct Owner {
        uint32_t uid, gid;
    };
    enum : uint32_t { kMode = 1, kUid = 2, kGid = 4, kSize = 8, kAtime = 16, kMtime = 32 };
    struct Change {
        uint32_t what, mode, uid, gid;
        uint64_t size, atime, mtime;
    };

    // Prints why it cannot open the directory.
    static Share* open(const ShareSpec& spec);
    ~Share();

    // Each ID that a call returns has to be given back once.
    int lookup(Id directory, std::string_view name, Id& id, struct stat& st);
    bool keep(Id id); // once more
    void forget(Id id, uint64_t times = 1);
    void reset();
    uint64_t generation() const { return __atomic_load_n(&_gen, __ATOMIC_ACQUIRE); }
    bool read_only() const { return _read_only; }
    // Where a file is now
    int locate(Id id, Id& directory, std::string& name);

    int attributes(Id id, struct stat& st);
    int stat_entry(Id directory, ShareEntry& entry);
    int change(Id id, const Change& c, const ShareFile* file); // the file if it is open
    int open(Id id, int flags, ShareFilePtr& file);        // or a directory
    int create(Id directory, std::string_view name, int flags, uint32_t mode, Owner owner, Id& id, struct stat& st, ShareFilePtr& file);
    int make_directory(Id directory, std::string_view name, uint32_t mode, Owner owner, Id& id, struct stat& st);
    int make_node(Id directory, std::string_view name, uint32_t mode, Id& id, struct stat& st);
    int make_link(Id directory, std::string_view name, const std::string& target, Id& id, struct stat& st);
    int hard_link(Id target_id, Id directory, std::string_view name, Id& id, struct stat& st);
    int read_link(Id id, std::string& target);
    int remove(Id directory, std::string_view name, bool is_directory, Id* removed = nullptr);
    int rename(Id from, std::string_view name, Id to, std::string_view new_name, bool replace, Id* replaced = nullptr, Id* abandoned = nullptr);
    int space(abi::FsSpace& space);

private:
    static constexpr size_t kMaxNodes = 16384, kMaxDirFds = 256;

    struct DirFd {
        int fd = -1;
        bool owned = true;
        DirFd(int f, bool o) : fd(f), owned(o) {}
        ~DirFd();
        DirFd(const DirFd&) = delete;
        DirFd& operator=(const DirFd&) = delete;
    };
    using DirFdPtr = std::shared_ptr<DirFd>;

    struct Node {
        Id parent;
        std::string name;
        uint64_t lookup_refs; // of the guest
        uint64_t child_refs;  // of the nodes in it
        uint32_t kind; // S_IFMT
        bool gone;     // removed, but the guest still has it
        std::vector<std::weak_ptr<ShareFile>> files; // open ones
        DirFdPtr dir_fd{};
    };
    // Where nothing on a path may change, or where it does
    class Paths {
    public:
        Paths(Share& share, bool changes) : _lock(share._paths) { changes ? pthread_rwlock_wrlock(&_lock) : pthread_rwlock_rdlock(&_lock); }
        ~Paths() { pthread_rwlock_unlock(&_lock); }
        Paths(const Paths&) = delete;
        Paths& operator=(const Paths&) = delete;

    private:
        pthread_rwlock_t& _lock;
    };

    Share(const ShareSpec& spec, int root_fd);

    static std::string key(Id directory, std::string_view name);
    // With the paths locked
    int path_of(Id id, std::string& path, uint32_t* kind = nullptr);
    int path_in(Id directory, std::string_view name, std::string& path);
    int dir_fd_of(Id id, DirFdPtr& out);
    int verify_no_symlinks(const std::string& path, bool check_leaf) const;
    int open_regular(Id parent_id, std::string_view name, int flags, const struct stat* expected, mode_t create_mode = 0);
    int enter_stat(Id directory, std::string_view name, const struct stat& st, Id& id);
    int enter(Id directory, std::string_view name, const std::string& path, Id& id, struct stat& st);
    int list(Id id, const std::string& path, std::vector<ShareEntry>& entries); // with . and ..
    void opened(Id id, const ShareFilePtr& file);
    Id detach(Id directory, std::string_view name);
    int look(Id id, const std::string& path, struct stat& st) const; // without following a link, but the share itself may be one

    std::string _directory;
    int _root_fd = -1;
    DirFdPtr _root_dir;
    bool _read_only;
    pthread_rwlock_t _paths = PTHREAD_RWLOCK_INITIALIZER;
    Mutex _mutex; // for what follows
    std::unordered_map<Id, Node> _nodes;
    std::unordered_map<std::string, Id> _names; // by key()
    size_t _cached_dirs = 0;
    Id _next = kRoot + 1u;
    alignas(8) uint64_t _gen = 0;
};

// Flags of open() on Linux, without what has no meaning here
int share_open_flags(uint32_t linux_flags);

} // namespace vrtl
