// vrtl: shared Linux user-space ABI (ELF loader, stack/auxv, and syscall emulation for x86/x86-64/AArch64/RISC-V/PPC64)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "linux_abi.h"

#include "clock.h"
#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/ioctl.h"
#include "libc/sys/mman.h"
#include "libc/sys/socket.h"
#include "libc/sys/stat.h"
#include "libc/sys/uio.h"
#include "libc/termios.h"
#include "libc/time.h"
#include "libc/unistd.h"

#if defined(__linux__)
#include <sys/syscall.h>
#endif

namespace vrtl {

namespace {

constexpr uint64_t kPage = 4096;
constexpr int kMaxGuestFds = 1024;
constexpr uint64_t page_down(uint64_t x) { return x & ~(kPage - 1u); }
constexpr bool page_up_checked(uint64_t x, uint64_t& out) {
    if (x > ~uint64_t{0} - (kPage - 1u)) return false;
    out = (x + kPage - 1u) & ~(kPage - 1u);
    return true;
}

constexpr uint8_t kElfClass32 = 1, kElfClass64 = 2;
constexpr uint16_t kEtExec = 2, kEtDyn = 3, kEm386 = 3, kEmPpc64 = 21, kEmX86_64 = 62, kEmAArch64 = 183, kEmRiscv = 243;
constexpr uint32_t kPtLoad = 1, kPtInterp = 3, kPtPhdr = 6, kPfExec = 1;
constexpr uint32_t kLinuxMapFixed = 0x10u, kLinuxMapAnon = 0x20u;

struct Elf64Ehdr {
    uint8_t ident[16];
    uint16_t type, machine;
    uint32_t version;
    uint64_t entry, phoff, shoff;
    uint32_t flags;
    uint16_t ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};
struct Elf64Phdr {
    uint32_t type, flags;
    uint64_t offset, vaddr, paddr, filesz, memsz, align;
};
struct Elf32Ehdr {
    uint8_t ident[16];
    uint16_t type, machine;
    uint32_t version, entry, phoff, shoff, flags;
    uint16_t ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};
struct Elf32Phdr {
    uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

// Linux x86-64 struct stat (144 bytes)
struct LinuxStatX64 {
    uint64_t st_dev, st_ino, st_nlink;
    uint32_t st_mode, st_uid, st_gid, pad0;
    uint64_t st_rdev;
    int64_t st_size, st_blksize, st_blocks;
    int64_t st_atime_s;
    uint64_t st_atime_ns;
    int64_t st_mtime_s;
    uint64_t st_mtime_ns;
    int64_t st_ctime_s;
    uint64_t st_ctime_ns;
    int64_t reserved[3];
};
static_assert(sizeof(LinuxStatX64) == 144);

// Linux asm-generic struct stat (128 bytes — exact layout for AArch64 and RISC-V 64)
struct LinuxStatGeneric {
    uint64_t st_dev, st_ino;
    uint32_t st_mode, st_nlink, st_uid, st_gid;
    uint64_t st_rdev, pad1;
    int64_t st_size;
    int32_t st_blksize, pad2;
    int64_t st_blocks, st_atime_s;
    uint64_t st_atime_ns;
    int64_t st_mtime_s;
    uint64_t st_mtime_ns;
    int64_t st_ctime_s;
    uint64_t st_ctime_ns;
    uint32_t unused[2];
};
static_assert(sizeof(LinuxStatGeneric) == 128);

// Linux i386 struct stat64 (96 bytes)
struct __attribute__((packed)) LinuxStat64_32 {
    uint64_t st_dev;
    uint32_t pad1, __st_ino, st_mode, st_nlink, st_uid, st_gid;
    uint64_t st_rdev;
    uint32_t pad2;
    int64_t st_size;
    uint32_t st_blksize;
    uint64_t st_blocks;
    uint32_t st_atime_s, st_atime_ns, st_mtime_s, st_mtime_ns, st_ctime_s, st_ctime_ns;
    uint64_t st_ino;
};
static_assert(sizeof(LinuxStat64_32) == 96);

// Linux i386 legacy struct stat (64 bytes)
struct LinuxStat32 {
    uint32_t st_dev, st_ino;
    uint16_t st_mode, st_nlink, st_uid, st_gid;
    uint32_t st_rdev, st_size, st_blksize, st_blocks;
    uint32_t st_atime_s, st_atime_ns, st_mtime_s, st_mtime_ns, st_ctime_s, st_ctime_ns, unused[2];
};
static_assert(sizeof(LinuxStat32) == 64);

// Linux struct statx (256 bytes, identical across architectures)
struct LinuxStatxTs {
    int64_t tv_sec;
    uint32_t tv_nsec, reserved;
};
struct LinuxStatx {
    uint32_t mask, blksize;
    uint64_t attributes;
    uint32_t nlink, uid, gid;
    uint16_t mode, pad0;
    uint64_t ino, size, blocks, attributes_mask;
    LinuxStatxTs atime, btime, ctime, mtime;
    uint32_t rdev_major, rdev_minor, dev_major, dev_minor;
    uint64_t mnt_id;
    uint32_t dio_mem_align, dio_offset_align;
    uint64_t spare[12];
};
static_assert(sizeof(LinuxStatx) == 256);

void fill_stat_x64(LinuxStatX64& d, const struct stat& s) {
    memset(&d, 0, sizeof(d));
    d.st_dev = static_cast<uint64_t>(s.st_dev), d.st_ino = static_cast<uint64_t>(s.st_ino), d.st_nlink = static_cast<uint64_t>(s.st_nlink);
    d.st_mode = static_cast<uint32_t>(s.st_mode), d.st_uid = static_cast<uint32_t>(s.st_uid), d.st_gid = static_cast<uint32_t>(s.st_gid);
    d.st_size = static_cast<int64_t>(s.st_size), d.st_blksize = static_cast<int64_t>(s.st_blksize ? s.st_blksize : 4096), d.st_blocks = static_cast<int64_t>(s.st_blocks);
    d.st_atime_s = static_cast<int64_t>(s.st_atim.tv_sec), d.st_atime_ns = static_cast<uint64_t>(s.st_atim.tv_nsec);
    d.st_mtime_s = static_cast<int64_t>(s.st_mtim.tv_sec), d.st_mtime_ns = static_cast<uint64_t>(s.st_mtim.tv_nsec);
    d.st_ctime_s = static_cast<int64_t>(s.st_ctim.tv_sec), d.st_ctime_ns = static_cast<uint64_t>(s.st_ctim.tv_nsec);
}

void fill_stat_generic(LinuxStatGeneric& d, const struct stat& s) {
    memset(&d, 0, sizeof(d));
    d.st_dev = static_cast<uint64_t>(s.st_dev), d.st_ino = static_cast<uint64_t>(s.st_ino);
    d.st_mode = static_cast<uint32_t>(s.st_mode), d.st_nlink = static_cast<uint32_t>(s.st_nlink);
    d.st_uid = static_cast<uint32_t>(s.st_uid), d.st_gid = static_cast<uint32_t>(s.st_gid);
    d.st_size = static_cast<int64_t>(s.st_size), d.st_blksize = static_cast<int32_t>(s.st_blksize ? s.st_blksize : 4096), d.st_blocks = static_cast<int64_t>(s.st_blocks);
    d.st_atime_s = static_cast<int64_t>(s.st_atim.tv_sec), d.st_atime_ns = static_cast<uint64_t>(s.st_atim.tv_nsec);
    d.st_mtime_s = static_cast<int64_t>(s.st_mtim.tv_sec), d.st_mtime_ns = static_cast<uint64_t>(s.st_mtim.tv_nsec);
    d.st_ctime_s = static_cast<int64_t>(s.st_ctim.tv_sec), d.st_ctime_ns = static_cast<uint64_t>(s.st_ctim.tv_nsec);
}

void fill_stat64_32(LinuxStat64_32& d, const struct stat& s) {
    memset(&d, 0, sizeof(d));
    d.st_dev = static_cast<uint64_t>(s.st_dev), d.__st_ino = static_cast<uint32_t>(s.st_ino), d.st_ino = static_cast<uint64_t>(s.st_ino);
    d.st_mode = static_cast<uint32_t>(s.st_mode), d.st_nlink = static_cast<uint32_t>(s.st_nlink);
    d.st_uid = static_cast<uint32_t>(s.st_uid), d.st_gid = static_cast<uint32_t>(s.st_gid);
    d.st_size = static_cast<int64_t>(s.st_size), d.st_blksize = static_cast<uint32_t>(s.st_blksize ? s.st_blksize : 4096), d.st_blocks = static_cast<uint64_t>(s.st_blocks);
    d.st_atime_s = static_cast<uint32_t>(s.st_atim.tv_sec), d.st_atime_ns = static_cast<uint32_t>(s.st_atim.tv_nsec);
    d.st_mtime_s = static_cast<uint32_t>(s.st_mtim.tv_sec), d.st_mtime_ns = static_cast<uint32_t>(s.st_mtim.tv_nsec);
    d.st_ctime_s = static_cast<uint32_t>(s.st_ctim.tv_sec), d.st_ctime_ns = static_cast<uint32_t>(s.st_ctim.tv_nsec);
}

void fill_stat32(LinuxStat32& d, const struct stat& s) {
    memset(&d, 0, sizeof(d));
    d.st_dev = static_cast<uint32_t>(s.st_dev), d.st_ino = static_cast<uint32_t>(s.st_ino);
    d.st_mode = static_cast<uint16_t>(s.st_mode), d.st_nlink = static_cast<uint16_t>(s.st_nlink);
    d.st_uid = static_cast<uint16_t>(s.st_uid), d.st_gid = static_cast<uint16_t>(s.st_gid);
    d.st_size = static_cast<uint32_t>(s.st_size), d.st_blksize = static_cast<uint32_t>(s.st_blksize ? s.st_blksize : 4096), d.st_blocks = static_cast<uint32_t>(s.st_blocks);
    d.st_atime_s = static_cast<uint32_t>(s.st_atim.tv_sec), d.st_atime_ns = static_cast<uint32_t>(s.st_atim.tv_nsec);
    d.st_mtime_s = static_cast<uint32_t>(s.st_mtim.tv_sec), d.st_mtime_ns = static_cast<uint32_t>(s.st_mtim.tv_nsec);
    d.st_ctime_s = static_cast<uint32_t>(s.st_ctim.tv_sec), d.st_ctime_ns = static_cast<uint32_t>(s.st_ctim.tv_nsec);
}

void fill_statx(LinuxStatx& d, const struct stat& s) {
    memset(&d, 0, sizeof(d));
    d.mask = 0x7FFu;
    d.blksize = static_cast<uint32_t>(s.st_blksize ? s.st_blksize : 4096);
    d.nlink = static_cast<uint32_t>(s.st_nlink), d.uid = static_cast<uint32_t>(s.st_uid), d.gid = static_cast<uint32_t>(s.st_gid);
    d.mode = static_cast<uint16_t>(s.st_mode), d.ino = static_cast<uint64_t>(s.st_ino);
    d.size = static_cast<uint64_t>(s.st_size), d.blocks = static_cast<uint64_t>(s.st_blocks);
    d.atime = {static_cast<int64_t>(s.st_atim.tv_sec), static_cast<uint32_t>(s.st_atim.tv_nsec), 0};
    d.ctime = {static_cast<int64_t>(s.st_ctim.tv_sec), static_cast<uint32_t>(s.st_ctim.tv_nsec), 0};
    d.mtime = {static_cast<int64_t>(s.st_mtim.tv_sec), static_cast<uint32_t>(s.st_mtim.tv_nsec), 0};
}

int translate_open_flags(uint32_t f, bool alt_bits) {
    int out = 0;
    const uint32_t acc = f & 3u;
    out |= acc == 0 ? O_RDONLY : acc == 1 ? O_WRONLY : O_RDWR;
    if (f & 00000100u) out |= O_CREAT;
    if (f & 00000200u) out |= O_EXCL;
    if (f & 00001000u) out |= O_TRUNC;
    if (f & 00002000u) out |= O_APPEND;
    if (f & 00004000u) out |= O_NONBLOCK;
    if (f & (alt_bits ? 00040000u : 00200000u)) out |= O_DIRECTORY;
    if (f & (alt_bits ? 00100000u : 00400000u)) out |= O_NOFOLLOW;
    if (f & 02000000u) out |= O_CLOEXEC;
    return out;
}

int64_t ret_errno(int64_t r) { return r < 0 ? -static_cast<int64_t>(errno ? errno : EIO) : r; }

bool read_all(int fd, void* dst, size_t n, off_t off) {
    uint8_t* p = static_cast<uint8_t*>(dst);
    size_t done = 0;
    while (done < n) {
        const ssize_t r = pread(fd, p + done, n - done, off + static_cast<off_t>(done));
        if (r <= 0) return false;
        done += static_cast<size_t>(r);
    }
    return true;
}

void fill_random(uint8_t* dst, size_t len) {
    size_t done = 0;
    const int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        while (done < len) {
            const ssize_t r = read(fd, dst + done, len - done);
            if (r <= 0) break;
            done += static_cast<size_t>(r);
        }
        close(fd);
    }
    if (done < len) {
        uint64_t s = now_ns() ^ 0x9E3779B97F4A7C15ull ^ static_cast<uint64_t>(getpid());
        for (; done < len; ++done) {
            s ^= s << 13, s ^= s >> 7, s ^= s << 17;
            dst[done] = static_cast<uint8_t>(s);
        }
    }
}

bool normalize_virtual_path(const std::string& base_cwd, const char* path, std::string& out) {
    if (!path || !*path) return false;
    std::string combined = path[0] == '/' ? std::string(path) : (base_cwd == "/" ? ("/" + std::string(path)) : (base_cwd + "/" + path));
    std::vector<std::string> parts;
    size_t i = 0;
    while (i < combined.size()) {
        while (i < combined.size() && combined[i] == '/') ++i;
        const size_t start = i;
        while (i < combined.size() && combined[i] != '/') ++i;
        if (i == start) break;
        const std::string seg = combined.substr(start, i - start);
        if (seg == ".") continue;
        if (seg == "..") {
            if (!parts.empty()) parts.pop_back();
        } else {
            parts.push_back(seg);
        }
    }
    out = "/";
    for (size_t k = 0; k < parts.size(); ++k) {
        if (k) out += '/';
        out += parts[k];
    }
    return true;
}

bool has_dotdot_component(const char* p) {
    if (!p) return false;
    while (*p) {
        while (*p == '/') ++p;
        const char* s = p;
        while (*p && *p != '/') ++p;
        if (p - s == 2 && s[0] == '.' && s[1] == '.') return true;
    }
    return false;
}

enum : uint64_t {
    kAtNull = 0, kAtPhdr = 3, kAtPhent = 4, kAtPhnum = 5, kAtPagesz = 6, kAtBase = 7, kAtFlags = 8,
    kAtEntry = 9, kAtUid = 11, kAtEuid = 12, kAtGid = 13, kAtEgid = 14, kAtPlatform = 15,
    kAtHwcap = 16, kAtClktck = 17, kAtSecure = 23, kAtRandom = 25, kAtExecfn = 31,
};

uint16_t elf_machine_for(LinuxArch a) {
    switch (a) {
    case LinuxArch::kX86_64: return kEmX86_64;
    case LinuxArch::kI386: return kEm386;
    case LinuxArch::kAArch64: return kEmAArch64;
    case LinuxArch::kRiscv64: return kEmRiscv;
    case LinuxArch::kPpc64: return kEmPpc64;
    default: return 0;
    }
}

const char* platform_for(LinuxArch a) {
    switch (a) {
    case LinuxArch::kX86_64: return "x86_64";
    case LinuxArch::kI386: return "i686";
    case LinuxArch::kAArch64: return "aarch64";
    case LinuxArch::kRiscv64: return "riscv64";
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    case LinuxArch::kPpc64: return "ppc64";
#else
    case LinuxArch::kPpc64: return "ppc64le";
#endif
    default: return "unknown";
    }
}

uint64_t hwcap_for(LinuxArch a) {
    switch (a) {
    case LinuxArch::kX86_64:
    case LinuxArch::kI386: return 0x078BFBFDu; // FPU/TSC/CMOV/MMX/FXSR/SSE/SSE2
    case LinuxArch::kAArch64: return 3u;       // FP | ASIMD
    case LinuxArch::kRiscv64: return 0x112Du;  // IMAFDC
    case LinuxArch::kPpc64: return 0x5C000080u; // PPC_FEATURE_64 | HAS_ALTIVEC | HAS_FPU | HAS_MMU | HAS_VSX
    default: return 0;
    }
}

} // namespace

LinuxAbi::LinuxAbi(const char* sysroot) : _fds{0, 1, 2} {
    if (sysroot && *sysroot) _sysroot = sysroot;
    else if (const char* env = getenv("VRTL_SYSROOT"); env && *env) _sysroot = env;
    while (_sysroot.size() > 1 && _sysroot.back() == '/') _sysroot.pop_back();
}

LinuxAbi::~LinuxAbi() {
    for (auto& [gfd, ds] : _dirs)
        if (ds.dir) closedir(static_cast<DIR*>(ds.dir));
    _dirs.clear();
    for (size_t i = 0; i < _fds.size(); ++i) {
        const int hfd = _fds[i];
        _fds[i] = -1;
        if (hfd <= 2) continue;
        bool shared = false;
        for (size_t j = i + 1; j < _fds.size(); ++j)
            if (_fds[j] == hfd) shared = true;
        if (!shared) close(hfd);
    }
    if (_arena_mmap && _host_base && _arena_size) munmap(_host_base, static_cast<size_t>(_arena_size));
}

LinuxArch LinuxAbi::probe_elf(const char* path) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return LinuxArch::kNone;
    uint8_t h[20]{};
    const ssize_t n = read(fd, h, sizeof(h));
    close(fd);
    if (n < 20 || h[0] != 0x7F || h[1] != 'E' || h[2] != 'L' || h[3] != 'F') return LinuxArch::kNone;
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    if (h[5] != 2) return LinuxArch::kNone;
    const uint16_t type = static_cast<uint16_t>((h[16] << 8) | h[17]);
    const uint16_t mach = static_cast<uint16_t>((h[18] << 8) | h[19]);
#else
    if (h[5] != 1) return LinuxArch::kNone;
    const uint16_t type = static_cast<uint16_t>(h[16] | (h[17] << 8));
    const uint16_t mach = static_cast<uint16_t>(h[18] | (h[19] << 8));
#endif
    if (type != kEtExec && type != kEtDyn) return LinuxArch::kNone;
    if (h[4] == kElfClass64) {
        if (mach == kEmX86_64) return LinuxArch::kX86_64;
        if (mach == kEmAArch64) return LinuxArch::kAArch64;
        if (mach == kEmRiscv) return LinuxArch::kRiscv64;
        if (mach == kEmPpc64) return LinuxArch::kPpc64;
    } else if (h[4] == kElfClass32 && mach == kEm386) {
        return LinuxArch::kI386;
    }
    return LinuxArch::kNone;
}

uint8_t* LinuxAbi::guest_slice(uint64_t va, uint64_t len) const {
    if (!_host_base) return nullptr;
    if (!_mode64) va &= 0xFFFFFFFFu;
    if (len && va == 0) return nullptr;
    if (va > _arena_size || len > _arena_size - va) return nullptr;
    return _host_base + static_cast<uintptr_t>(va);
}

bool LinuxAbi::copy_guest_cstr(uint64_t va, std::string& out, size_t max_len) const {
    if (!va || !_host_base) return false;
    if (!_mode64) va &= 0xFFFFFFFFu;
    if (va >= _arena_size) return false;
    const uint64_t avail = _arena_size - va;
    const size_t limit = avail < max_len ? static_cast<size_t>(avail) : max_len;
    const char* const p = reinterpret_cast<const char*>(_host_base + static_cast<uintptr_t>(va));
    const void* const nul = memchr(p, '\0', limit);
    if (!nul) return false;
    out.assign(p, static_cast<size_t>(static_cast<const char*>(nul) - p));
    return true;
}

bool LinuxAbi::resolve_path(const char* guest_path, std::string& out) const {
    if (!guest_path || !*guest_path) return false;
    if (_sysroot.empty()) {
        out = guest_path;
        return true;
    }
    std::string virt;
    if (!normalize_virtual_path(_guest_cwd, guest_path, virt)) return false;
    out = _sysroot == "/" ? virt : (_sysroot + virt);
    return true;
}

bool LinuxAbi::resolve_guest_path(uint64_t va, std::string& out) const {
    std::string raw;
    if (!copy_guest_cstr(va, raw)) return false;
    return resolve_path(raw.c_str(), out);
}

int LinuxAbi::to_host_fd(int gfd) const {
    if (gfd < 0 || static_cast<size_t>(gfd) >= _fds.size()) return -1;
    const int h = _fds[static_cast<size_t>(gfd)];
    return h < 0 ? -1 : h;
}

int LinuxAbi::alloc_guest_fd(int hfd, int min_fd) {
    if (hfd < 0) return -1;
    if (min_fd < 0) min_fd = 0;
    if (min_fd >= kMaxGuestFds) {
        close(hfd);
        return -EMFILE;
    }
    for (int i = min_fd; i < static_cast<int>(_fds.size()); ++i) {
        if (_fds[static_cast<size_t>(i)] == -1) {
            _fds[static_cast<size_t>(i)] = hfd;
            return i;
        }
    }
    if (static_cast<int>(_fds.size()) < min_fd) _fds.resize(static_cast<size_t>(min_fd), -1);
    if (static_cast<int>(_fds.size()) >= kMaxGuestFds) {
        close(hfd);
        return -EMFILE;
    }
    const int gfd = static_cast<int>(_fds.size());
    _fds.push_back(hfd);
    return gfd;
}

int64_t LinuxAbi::sys_close(int gfd) {
    if (gfd >= 0 && static_cast<size_t>(gfd) < _fds.size() && _fds[static_cast<size_t>(gfd)] <= -1000) {
        const size_t ep_idx = static_cast<size_t>(-1000 - _fds[static_cast<size_t>(gfd)]);
        _fds[static_cast<size_t>(gfd)] = -1;
        if (ep_idx < _epolls.size()) _epolls[ep_idx].used = false, _epolls[ep_idx].entries.clear();
        return 0;
    }
    if (const auto it = _dirs.find(gfd); it != _dirs.end()) {
        if (it->second.dir) closedir(static_cast<DIR*>(it->second.dir));
        _dirs.erase(it);
    }
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    _fds[static_cast<size_t>(gfd)] = -1;
    if (hfd <= 2) return 0;
    for (int f : _fds)
        if (f == hfd) return 0;
    return ret_errno(close(hfd));
}

int64_t LinuxAbi::sys_dup(int gfd, int min_fd, bool cloexec) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    if (min_fd < 0 || min_fd >= kMaxGuestFds) return -EINVAL;
    const int nh = dup(hfd);
    if (nh < 0) return ret_errno(nh);
    if (cloexec) (void)fcntl(nh, F_SETFD, FD_CLOEXEC);
    return alloc_guest_fd(nh, min_fd);
}

int64_t LinuxAbi::sys_dup2(int old_gfd, int new_gfd, bool cloexec, bool is_dup3) {
    const int hfd = to_host_fd(old_gfd);
    if (hfd < 0) return -EBADF;
    if (new_gfd < 0 || new_gfd >= kMaxGuestFds) return -EBADF;
    if (old_gfd == new_gfd) return is_dup3 ? -EINVAL : new_gfd;
    const int nh = dup(hfd);
    if (nh < 0) return ret_errno(nh);
    if (cloexec) (void)fcntl(nh, F_SETFD, FD_CLOEXEC);
    if (static_cast<size_t>(new_gfd) >= _fds.size()) _fds.resize(static_cast<size_t>(new_gfd) + 1u, -1);
    if (_fds[static_cast<size_t>(new_gfd)] >= 0) (void)sys_close(new_gfd);
    _fds[static_cast<size_t>(new_gfd)] = nh;
    return new_gfd;
}

int64_t LinuxAbi::sys_pipe2(uint64_t fds_va, uint32_t flags, bool alt_bits) {
    uint8_t* const out = guest_slice(fds_va, 8);
    if (!out) return -EFAULT;
    int hfds[2]{-1, -1};
    const int rc = pipe2(hfds, translate_open_flags(flags, alt_bits) & (O_CLOEXEC | O_NONBLOCK));
    if (rc < 0) return ret_errno(rc);
    const int g0 = alloc_guest_fd(hfds[0]);
    if (g0 < 0) {
        close(hfds[1]);
        return g0;
    }
    const int g1 = alloc_guest_fd(hfds[1]);
    if (g1 < 0) {
        (void)sys_close(g0);
        return g1;
    }
    const int32_t gfds[2] = {g0, g1};
    memcpy(out, gfds, sizeof(gfds));
    return 0;
}

int64_t LinuxAbi::sys_poll(uint64_t fds_va, uint64_t nfds, int timeout) {
    if (nfds > 1024u) return -EINVAL;
    if (!nfds) return ret_errno(poll(nullptr, 0, timeout));
    uint8_t* const raw = guest_slice(fds_va, nfds * sizeof(pollfd));
    if (!raw) return -EFAULT;
    pollfd small[16]{};
    std::vector<pollfd> big;
    pollfd* pfds = small;
    if (nfds > 16u) {
        big.resize(static_cast<size_t>(nfds));
        pfds = big.data();
    }
    memcpy(pfds, raw, static_cast<size_t>(nfds * sizeof(pollfd)));
    bool bad[16]{};
    std::vector<bool> bad_big;
    if (nfds > 16u) bad_big.resize(static_cast<size_t>(nfds), false);
    for (uint64_t i = 0; i < nfds; ++i) {
        if (pfds[i].fd >= 0) {
            const int hfd = to_host_fd(pfds[i].fd);
            if (hfd < 0) {
                pfds[i].fd = -1;
                if (nfds > 16u) bad_big[static_cast<size_t>(i)] = true;
                else bad[i] = true;
            } else {
                pfds[i].fd = hfd;
            }
        }
    }
    int64_t rc = ret_errno(poll(pfds, static_cast<nfds_t>(nfds), timeout));
    if (rc < 0) return rc;
    pollfd orig{};
    for (uint64_t i = 0; i < nfds; ++i) {
        memcpy(&orig, raw + i * sizeof(pollfd), sizeof(pollfd));
        const bool is_bad = nfds > 16u ? bad_big[static_cast<size_t>(i)] : bad[i];
        if (is_bad) {
#ifdef POLLNVAL
            orig.revents = POLLNVAL;
#else
            orig.revents = 0x20;
#endif
            ++rc;
        } else {
            orig.revents = pfds[i].revents;
        }
        memcpy(raw + i * sizeof(pollfd), &orig, sizeof(pollfd));
    }
    return rc;
}

int64_t LinuxAbi::sys_ppoll(uint64_t fds_va, uint64_t nfds, uint64_t ts_va, bool time64) {
    int timeout = -1;
    if (ts_va) {
        int64_t sec = 0, nsec = 0;
        if (time64) {
            int64_t ts[2]{};
            const uint8_t* const p = guest_slice(ts_va, sizeof(ts));
            if (!p) return -EFAULT;
            memcpy(ts, p, sizeof(ts));
            sec = ts[0], nsec = ts[1];
        } else {
            int32_t ts[2]{};
            const uint8_t* const p = guest_slice(ts_va, sizeof(ts));
            if (!p) return -EFAULT;
            memcpy(ts, p, sizeof(ts));
            sec = ts[0], nsec = ts[1];
        }
        if (sec < 0 || nsec < 0 || nsec >= 1'000'000'000) return -EINVAL;
        const int64_t ms = sec * 1000 + (nsec + 999'999) / 1'000'000;
        timeout = ms > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(ms);
    }
    return sys_poll(fds_va, nfds, timeout);
}

int64_t LinuxAbi::sys_select(int nfds, uint64_t r_va, uint64_t w_va, uint64_t e_va, uint64_t tv_va, bool is_pselect, bool time64) {
    if (nfds < 0 || nfds > kMaxGuestFds) return -EINVAL;
    int timeout = -1;
    if (tv_va) {
        int64_t sec = 0, sub = 0;
        if (time64) {
            int64_t tv[2]{};
            const uint8_t* const p = guest_slice(tv_va, sizeof(tv));
            if (!p) return -EFAULT;
            memcpy(tv, p, sizeof(tv));
            sec = tv[0], sub = tv[1];
        } else {
            int32_t tv[2]{};
            const uint8_t* const p = guest_slice(tv_va, sizeof(tv));
            if (!p) return -EFAULT;
            memcpy(tv, p, sizeof(tv));
            sec = tv[0], sub = tv[1];
        }
        if (sec < 0 || sub < 0) return -EINVAL;
        const int64_t ms = sec * 1000 + (is_pselect ? (sub + 999'999) / 1'000'000 : (sub + 999) / 1000);
        timeout = ms > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(ms);
    }
    const size_t nbytes = static_cast<size_t>((nfds + 7) / 8);
    uint8_t* const rb = r_va && nbytes ? guest_slice(r_va, nbytes) : nullptr;
    uint8_t* const wb = w_va && nbytes ? guest_slice(w_va, nbytes) : nullptr;
    uint8_t* const eb = e_va && nbytes ? guest_slice(e_va, nbytes) : nullptr;
    if ((r_va && nbytes && !rb) || (w_va && nbytes && !wb) || (e_va && nbytes && !eb)) return -EFAULT;
    std::vector<pollfd> pfds;
    std::vector<int> gfds;
    for (int fd = 0; fd < nfds; ++fd) {
        const uint8_t mask = static_cast<uint8_t>(1u << (fd & 7));
        const size_t idx = static_cast<size_t>(fd >> 3);
        short ev = 0;
        if (rb && (rb[idx] & mask)) ev |= POLLIN;
        if (wb && (wb[idx] & mask)) ev |= POLLOUT;
#ifdef POLLPRI
        if (eb && (eb[idx] & mask)) ev |= POLLPRI;
#endif
        if (!ev) continue;
        const int hfd = to_host_fd(fd);
        if (hfd < 0) return -EBADF;
        pfds.push_back({hfd, ev, 0});
        gfds.push_back(fd);
    }
    const int rc = poll(pfds.empty() ? nullptr : pfds.data(), static_cast<nfds_t>(pfds.size()), timeout);
    if (rc < 0) return ret_errno(rc);
    if (rb) memset(rb, 0, nbytes);
    if (wb) memset(wb, 0, nbytes);
    if (eb) memset(eb, 0, nbytes);
    int total = 0;
    for (size_t i = 0; i < pfds.size(); ++i) {
        const short rev = pfds[i].revents;
        const uint8_t mask = static_cast<uint8_t>(1u << (gfds[i] & 7));
        const size_t idx = static_cast<size_t>(gfds[i] >> 3);
        short rmask = POLLIN | POLLHUP;
        short wmask = POLLOUT;
#ifdef POLLERR
        rmask |= POLLERR;
        wmask |= POLLERR;
#endif
        if (rb && (rev & rmask)) rb[idx] |= mask, ++total;
        if (wb && (rev & wmask)) wb[idx] |= mask, ++total;
#ifdef POLLPRI
        if (eb && (rev & POLLPRI)) eb[idx] |= mask, ++total;
#endif
    }
    return total;
}

int64_t LinuxAbi::sys_getdents64(int gfd, uint64_t buf_va, uint64_t count) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    uint8_t* const dst = guest_slice(buf_va, count);
    if (!dst) return -EFAULT;
#if defined(__linux__) && defined(SYS_getdents64)
    return ret_errno(static_cast<int64_t>(::syscall(SYS_getdents64, hfd, dst, static_cast<size_t>(count))));
#else
    const auto it = _dirs.find(gfd);
    if (it == _dirs.end() || it->second.host_path.empty()) return -ENOTDIR;
    if (!it->second.dir) {
        it->second.dir = opendir(it->second.host_path.c_str());
        if (!it->second.dir) return ret_errno(-1);
    }
    DIR* const d = static_cast<DIR*>(it->second.dir);
    size_t pos = 0;
    while (pos + 24u < count) {
        const dirent* const e = readdir(d);
        if (!e) break;
        const size_t nlen = strlen(e->d_name);
        const size_t reclen = (19u + nlen + 1u + 7u) & ~size_t{7};
        if (pos + reclen > count) break;
        struct [[gnu::packed]] Dirent64Hdr {
            uint64_t d_ino, d_off;
            uint16_t d_reclen;
            uint8_t d_type;
        } hdr{++it->second.offset, it->second.offset, static_cast<uint16_t>(reclen), e->d_type};
        memcpy(dst + pos, &hdr, sizeof(hdr));
        memcpy(dst + pos + 19u, e->d_name, nlen + 1u);
        if (reclen > 19u + nlen + 1u) memset(dst + pos + 19u + nlen + 1u, 0, reclen - (19u + nlen + 1u));
        pos += reclen;
    }
    return static_cast<int64_t>(pos);
#endif
}

static int translate_sock_flags(int linux_flags) {
    int f = 0;
    if (linux_flags & 00004000) f |= SOCK_NONBLOCK;
    if (linux_flags & 02000000) f |= SOCK_CLOEXEC;
    return f;
}

int64_t LinuxAbi::sys_socket(int domain, int type, int proto) {
    const int base_type = type & 0xFF;
    const int htype = base_type | translate_sock_flags(type);
    const int hfd = socket(domain, htype, proto);
    if (hfd < 0) return ret_errno(hfd);
    return alloc_guest_fd(hfd);
}

int64_t LinuxAbi::sys_bind_connect(bool is_connect, int gfd, uint64_t addr_va, uint32_t addrlen) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    if (addrlen > sizeof(sockaddr_storage)) return -EINVAL;
    const uint8_t* const src = guest_slice(addr_va, addrlen);
    if (!src) return -EFAULT;
    sockaddr_storage ss{};
    memcpy(&ss, src, addrlen);
    return ret_errno(is_connect ? connect(hfd, reinterpret_cast<const sockaddr*>(&ss), addrlen)
                                : bind(hfd, reinterpret_cast<const sockaddr*>(&ss), addrlen));
}

int64_t LinuxAbi::sys_listen(int gfd, int backlog) {
    const int hfd = to_host_fd(gfd);
    return hfd < 0 ? -EBADF : ret_errno(listen(hfd, backlog));
}

int64_t LinuxAbi::sys_accept4(int gfd, uint64_t addr_va, uint64_t len_va, int flags) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    sockaddr_storage ss{};
    socklen_t slen = sizeof(ss);
    uint32_t glen = 0;
    if (addr_va && len_va) {
        const uint8_t* const lp = guest_slice(len_va, 4);
        if (!lp) return -EFAULT;
        memcpy(&glen, lp, 4);
        if (glen < slen) slen = glen;
    }
    const int nfd = accept4(hfd, addr_va ? reinterpret_cast<sockaddr*>(&ss) : nullptr, addr_va ? &slen : nullptr, translate_sock_flags(flags));
    if (nfd < 0) return ret_errno(nfd);
    if (addr_va && len_va) {
        const uint32_t copy = slen < glen ? slen : glen;
        if (copy) {
            uint8_t* const dst = guest_slice(addr_va, copy);
            if (!dst) return close(nfd), -EFAULT;
            memcpy(dst, &ss, copy);
        }
        uint8_t* const lp = guest_slice(len_va, 4);
        const uint32_t out_len = slen;
        if (lp) memcpy(lp, &out_len, 4);
    }
    return alloc_guest_fd(nfd);
}

int64_t LinuxAbi::sys_sendto(int gfd, uint64_t buf_va, size_t len, int flags, uint64_t addr_va, uint32_t addrlen) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const uint8_t* const src = len ? guest_slice(buf_va, len) : nullptr;
    if (len && !src) return -EFAULT;
    if (addr_va && addrlen) {
        if (addrlen > sizeof(sockaddr_storage)) return -EINVAL;
        const uint8_t* const ap = guest_slice(addr_va, addrlen);
        if (!ap) return -EFAULT;
        sockaddr_storage ss{};
        memcpy(&ss, ap, addrlen);
        return ret_errno(sendto(hfd, src, len, flags, reinterpret_cast<const sockaddr*>(&ss), addrlen));
    }
    return ret_errno(send(hfd, src, len, flags));
}

int64_t LinuxAbi::sys_recvfrom(int gfd, uint64_t buf_va, size_t len, int flags, uint64_t addr_va, uint64_t len_va) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    uint8_t* const dst = len ? guest_slice(buf_va, len) : nullptr;
    if (len && !dst) return -EFAULT;
    sockaddr_storage ss{};
    socklen_t slen = sizeof(ss);
    uint32_t glen = 0;
    if (addr_va && len_va) {
        const uint8_t* const lp = guest_slice(len_va, 4);
        if (!lp) return -EFAULT;
        memcpy(&glen, lp, 4);
    }
    const ssize_t r = addr_va ? recvfrom(hfd, dst, len, flags, reinterpret_cast<sockaddr*>(&ss), &slen) : recv(hfd, dst, len, flags);
    if (r < 0) return ret_errno(r);
    if (addr_va && len_va) {
        const uint32_t copy = slen < glen ? slen : glen;
        if (copy) {
            uint8_t* const adst = guest_slice(addr_va, copy);
            if (!adst) return -EFAULT;
            memcpy(adst, &ss, copy);
        }
        uint8_t* const lp = guest_slice(len_va, 4);
        const uint32_t out_len = slen;
        if (lp) memcpy(lp, &out_len, 4);
    }
    return static_cast<int64_t>(r);
}

int64_t LinuxAbi::sys_shutdown(int gfd, int how) {
    const int hfd = to_host_fd(gfd);
    return hfd < 0 ? -EBADF : ret_errno(shutdown(hfd, how));
}

int64_t LinuxAbi::sys_sockname(bool peer, int gfd, uint64_t addr_va, uint64_t len_va) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const uint8_t* const lp_in = guest_slice(len_va, 4);
    if (!lp_in) return -EFAULT;
    uint32_t glen = 0;
    memcpy(&glen, lp_in, 4);
    sockaddr_storage ss{};
    socklen_t slen = sizeof(ss);
    const int rc = peer ? getpeername(hfd, reinterpret_cast<sockaddr*>(&ss), &slen)
                        : getsockname(hfd, reinterpret_cast<sockaddr*>(&ss), &slen);
    if (rc < 0) return ret_errno(rc);
    const uint32_t copy = slen < glen ? slen : glen;
    if (copy) {
        uint8_t* const dst = guest_slice(addr_va, copy);
        if (!dst) return -EFAULT;
        memcpy(dst, &ss, copy);
    }
    uint8_t* const lp = guest_slice(len_va, 4);
    const uint32_t out_len = slen;
    memcpy(lp, &out_len, 4);
    return 0;
}

int64_t LinuxAbi::sys_setsockopt(int gfd, int level, int optname, uint64_t val_va, uint32_t optlen) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    if (optlen > 256u) return -EINVAL;
    const uint8_t* const src = optlen ? guest_slice(val_va, optlen) : nullptr;
    if (optlen && !src) return -EFAULT;
    return ret_errno(setsockopt(hfd, level, optname, src, optlen));
}

int64_t LinuxAbi::sys_getsockopt(int gfd, int level, int optname, uint64_t val_va, uint64_t len_va) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const uint8_t* const lp_in = guest_slice(len_va, 4);
    if (!lp_in) return -EFAULT;
    uint32_t glen = 0;
    memcpy(&glen, lp_in, 4);
    if (glen > 256u) glen = 256u;
    uint8_t buf[256]{};
    socklen_t slen = glen;
    const int rc = getsockopt(hfd, level, optname, buf, &slen);
    if (rc < 0) return ret_errno(rc);
    const uint32_t copy = slen < glen ? slen : glen;
    if (copy) {
        uint8_t* const dst = guest_slice(val_va, copy);
        if (!dst) return -EFAULT;
        memcpy(dst, buf, copy);
    }
    uint8_t* const lp = guest_slice(len_va, 4);
    const uint32_t out_len = slen;
    memcpy(lp, &out_len, 4);
    return 0;
}

int64_t LinuxAbi::sys_epoll_create1(uint32_t /*flags*/) {
    size_t idx = 0;
    while (idx < _epolls.size() && _epolls[idx].used) ++idx;
    if (idx == _epolls.size()) _epolls.emplace_back();
    _epolls[idx].used = true;
    _epolls[idx].entries.clear();
    for (int i = 3; i < static_cast<int>(_fds.size()); ++i) {
        if (_fds[static_cast<size_t>(i)] == -1) {
            _fds[static_cast<size_t>(i)] = -1000 - static_cast<int>(idx);
            return i;
        }
    }
    if (static_cast<int>(_fds.size()) >= kMaxGuestFds) return _epolls[idx].used = false, -EMFILE;
    const int gfd = static_cast<int>(_fds.size());
    _fds.push_back(-1000 - static_cast<int>(idx));
    return gfd;
}

int64_t LinuxAbi::sys_epoll_ctl(int epfd, int op, int fd, uint64_t ev_va) {
    if (epfd < 0 || static_cast<size_t>(epfd) >= _fds.size() || _fds[static_cast<size_t>(epfd)] > -1000) return -EINVAL;
    const size_t idx = static_cast<size_t>(-1000 - _fds[static_cast<size_t>(epfd)]);
    if (idx >= _epolls.size() || !_epolls[idx].used) return -EBADF;
    if (to_host_fd(fd) < 0) return -EBADF;
    auto& m = _epolls[idx].entries;
    if (op == 2) return m.erase(fd) ? 0 : -ENOENT;
    const size_t ev_size = (_arch == LinuxArch::kX86_64 || _arch == LinuxArch::kI386) ? 12u : 16u;
    const uint8_t* const src = guest_slice(ev_va, ev_size);
    if (!src) return -EFAULT;
    uint32_t events = 0;
    uint64_t data = 0;
    memcpy(&events, src, 4);
    memcpy(&data, src + (ev_size == 12u ? 4u : 8u), 8);
    if (op == 1) {
        if (m.find(fd) != m.end()) return -EEXIST;
        m[fd] = {events, data};
        return 0;
    }
    if (op == 3) {
        if (m.find(fd) == m.end()) return -ENOENT;
        m[fd] = {events, data};
        return 0;
    }
    return -EINVAL;
}

int64_t LinuxAbi::sys_epoll_wait(int epfd, uint64_t evs_va, int maxevents, int timeout) {
    if (maxevents <= 0 || maxevents > 1024) return -EINVAL;
    if (epfd < 0 || static_cast<size_t>(epfd) >= _fds.size() || _fds[static_cast<size_t>(epfd)] > -1000) return -EINVAL;
    const size_t idx = static_cast<size_t>(-1000 - _fds[static_cast<size_t>(epfd)]);
    if (idx >= _epolls.size() || !_epolls[idx].used) return -EBADF;
    const size_t ev_size = (_arch == LinuxArch::kX86_64 || _arch == LinuxArch::kI386) ? 12u : 16u;
    uint8_t* const dst = guest_slice(evs_va, static_cast<uint64_t>(maxevents) * ev_size);
    if (!dst) return -EFAULT;
    std::vector<pollfd> pfds;
    std::vector<uint64_t> datas;
    for (const auto& [gfd, e] : _epolls[idx].entries) {
        const int hfd = to_host_fd(gfd);
        if (hfd < 0) continue;
        short pev = 0;
        if (e.events & 1u) pev |= POLLIN;
        if (e.events & 4u) pev |= POLLOUT;
#ifdef POLLPRI
        if (e.events & 2u) pev |= POLLPRI;
#endif
        pfds.push_back({hfd, pev, 0});
        datas.push_back(e.data);
    }
    const int rc = poll(pfds.empty() ? nullptr : pfds.data(), static_cast<nfds_t>(pfds.size()), timeout);
    if (rc <= 0) return ret_errno(rc);
    int out = 0;
    for (size_t i = 0; i < pfds.size() && out < maxevents; ++i) {
        if (!pfds[i].revents) continue;
        uint32_t rev = 0;
        if (pfds[i].revents & POLLIN) rev |= 1u;
#ifdef POLLPRI
        if (pfds[i].revents & POLLPRI) rev |= 2u;
#endif
        if (pfds[i].revents & POLLOUT) rev |= 4u;
#ifdef POLLERR
        if (pfds[i].revents & POLLERR) rev |= 8u;
#endif
        if (pfds[i].revents & POLLHUP) rev |= 16u;
        uint8_t* const slot = dst + static_cast<size_t>(out) * ev_size;
        memset(slot, 0, ev_size);
        memcpy(slot, &rev, 4);
        memcpy(slot + (ev_size == 12u ? 4u : 8u), &datas[i], 8);
        ++out;
    }
    return out;
}

int64_t LinuxAbi::sys_eventfd2(uint32_t initval, uint32_t flags) {
    int p[2]{-1, -1};
    const int pflags = ((flags & 00004000u) ? O_NONBLOCK : 0) | ((flags & 02000000u) ? O_CLOEXEC : 0);
    if (pipe2(p, pflags) < 0) return ret_errno(-1);
    if (initval) {
        const uint64_t v = initval;
        (void)write(p[1], &v, sizeof(v));
    }
    close(p[1]);
    return alloc_guest_fd(p[0]);
}

int64_t LinuxAbi::sys_kill(int pid, int sig) {
    if (pid != 0 && pid != getpid()) return -ESRCH;
    if (sig == 0) return 0;
    if (sig == 6 || sig == 9 || sig == 11 || sig == 15) _exit_code = 128 + sig, _stopped = true;
    return 0;
}

void LinuxAbi::note_exec_map(uint64_t start, uint64_t end) {
    if (end <= start) return;
    _exec_maps.push_back({start, end});
}

bool LinuxAbi::unmap_exec_overlap(uint64_t start, uint64_t end) {
    bool hit = false;
    for (size_t i = 0; i < _exec_maps.size();) {
        auto [a, b] = _exec_maps[i];
        if (b <= start || a >= end) {
            ++i;
            continue;
        }
        hit = true;
        if (a < start && b > end) {
            _exec_maps[i] = {a, start};
            _exec_maps.push_back({end, b});
            ++i;
        } else if (a < start) {
            _exec_maps[i].second = start;
            ++i;
        } else if (b > end) {
            _exec_maps[i].first = end;
            ++i;
        } else {
            _exec_maps.erase(_exec_maps.begin() + static_cast<ptrdiff_t>(i));
        }
    }
    return hit;
}

bool LinuxAbi::load_elf(const char* path, uint64_t base_hint, LoadedElf& out) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open %s\n", path), false;
    struct stat st{};
    if (fstat(fd, &st) < 0 || st.st_size < 16) return close(fd), false;
    const uint64_t file_size = static_cast<uint64_t>(st.st_size);
    out = LoadedElf{};
    uint8_t ident[16]{};
    if (!read_all(fd, ident, sizeof(ident), 0) || ident[0] != 0x7F || ident[1] != 'E' || ident[2] != 'L' || ident[3] != 'F') {
        close(fd);
        return false;
    }
    const bool elf64 = ident[4] == kElfClass64;
    if (elf64 != _mode64) return close(fd), false;
    const uint16_t want_mach = elf_machine_for(_arch);
    uint16_t type = 0, phnum = 0, phent = 0;
    uint32_t eflags = 0;
    uint64_t phoff = 0, entry = 0;
    if (elf64) {
        Elf64Ehdr eh{};
        if (file_size < sizeof(eh) || !read_all(fd, &eh, sizeof(eh), 0) || eh.machine != want_mach) return close(fd), false;
        type = eh.type, phnum = eh.phnum, phent = eh.phentsize, phoff = eh.phoff, entry = eh.entry, eflags = eh.flags;
        if (phent < sizeof(Elf64Phdr)) return close(fd), false;
    } else {
        Elf32Ehdr eh{};
        if (file_size < sizeof(eh) || !read_all(fd, &eh, sizeof(eh), 0) || eh.machine != want_mach) return close(fd), false;
        type = eh.type, phnum = eh.phnum, phent = eh.phentsize, phoff = eh.phoff, entry = eh.entry, eflags = eh.flags;
        if (phent < sizeof(Elf32Phdr)) return close(fd), false;
    }
    if (phnum == 0 || phnum > 1024u || phoff > file_size || uint64_t{phnum} * phent > file_size - phoff) return close(fd), false;
    struct Seg {
        uint32_t type, flags;
        uint64_t off, vaddr, filesz, memsz;
    };
    std::vector<Seg> segs;
    segs.reserve(phnum);
    uint64_t min_va = ~0ull, max_va = 0;
    for (uint16_t i = 0; i < phnum; ++i) {
        Seg s{};
        if (elf64) {
            Elf64Phdr ph{};
            if (!read_all(fd, &ph, sizeof(ph), static_cast<off_t>(phoff + uint64_t{i} * phent))) return close(fd), false;
            s = {ph.type, ph.flags, ph.offset, ph.vaddr, ph.filesz, ph.memsz};
        } else {
            Elf32Phdr ph{};
            if (!read_all(fd, &ph, sizeof(ph), static_cast<off_t>(phoff + uint64_t{i} * phent))) return close(fd), false;
            s = {ph.type, ph.flags, ph.offset, ph.vaddr, ph.filesz, ph.memsz};
        }
        segs.push_back(s);
        if (s.type == kPtLoad && s.memsz) {
            if (s.filesz > s.memsz || s.vaddr > ~uint64_t{0} - s.memsz) return close(fd), false;
            if (s.off > file_size || s.filesz > file_size - s.off) return close(fd), false;
            if (s.vaddr < min_va) min_va = s.vaddr;
            if (s.vaddr + s.memsz > max_va) max_va = s.vaddr + s.memsz;
        }
        if (s.type == kPtInterp && s.filesz > 1 && s.filesz < 4096) {
            if (s.off > file_size || s.filesz > file_size - s.off) return close(fd), false;
            out.interp.resize(static_cast<size_t>(s.filesz));
            if (!read_all(fd, out.interp.data(), static_cast<size_t>(s.filesz), static_cast<off_t>(s.off))) return close(fd), false;
            while (!out.interp.empty() && out.interp.back() == '\0') out.interp.pop_back();
        }
    }
    if (min_va >= max_va) return close(fd), false;
    uint64_t max_up = 0;
    if (!page_up_checked(max_va, max_up)) return close(fd), false;
    uint64_t bias = 0;
    if (type == kEtDyn) {
        const uint64_t min_down = page_down(min_va);
        if (base_hint < min_down) return close(fd), false;
        bias = base_hint - min_down;
    }
    if (bias > _arena_size || max_up > _arena_size - bias) return close(fd), false;
    uint64_t phdr_va = 0;
    for (const Seg& s : segs) {
        if (s.type == kPtPhdr) phdr_va = bias + s.vaddr;
        if (s.type != kPtLoad || !s.memsz) continue;
        const uint64_t dst_va = bias + s.vaddr;
        uint8_t* const dst = guest_slice(dst_va, s.memsz);
        if (!dst) return close(fd), false;
        if (s.filesz && !read_all(fd, dst, static_cast<size_t>(s.filesz), static_cast<off_t>(s.off))) return close(fd), false;
        if (s.memsz > s.filesz) memset(dst + static_cast<size_t>(s.filesz), 0, static_cast<size_t>(s.memsz - s.filesz));
        if (s.flags & kPfExec) {
            uint64_t seg_end = 0;
            if (page_up_checked(dst_va + s.memsz, seg_end)) note_exec_map(page_down(dst_va), seg_end);
        }
        if (!phdr_va && phoff >= s.off && phoff < s.off + s.filesz) phdr_va = dst_va + (phoff - s.off);
    }
    close(fd);
    out.entry = bias + entry, out.phdr = phdr_va, out.load_bias = bias;
    out.min_va = bias + page_down(min_va), out.max_va = bias + max_up;
    out.elf_flags = eflags, out.phent = phent, out.phnum = phnum;
    return true;
}

bool LinuxAbi::load(LinuxArch arch, const char* path, int argc, char* const* argv, char* const* envp,
                    uint8_t* arena_base, uint64_t arena_size, uint64_t reserved_top, uint64_t& entry_out, uint64_t& sp_out) {
    _arch = arch;
    _mode64 = arch != LinuxArch::kI386;
    if (path[0] == '/') _exe_path = path;
    else {
        char cwd[512];
        _exe_path = getcwd(cwd, sizeof(cwd)) ? (std::string(cwd) + "/" + path) : (std::string("/") + path);
    }
    _stopped = false;
    _exit_code = 0;
    _free_maps.clear();
    _exec_maps.clear();
    _dirty_exec.clear();
    if (_mode64 && !arena_base && sizeof(uintptr_t) < 8) return fprintf(stderr, "vrtl: 64-bit ELF requires a 64-bit host\n"), false;

    if (arena_base) {
        _host_base = arena_base;
        _arena_size = arena_size > reserved_top ? arena_size - reserved_top : 0;
        if (_arena_size < (4ull << 20)) return fprintf(stderr, "vrtl: insufficient guest arena memory\n"), false;
    } else {
        // Always isolate guest memory inside a bounded anonymous arena (never raw 0-offset host VA).
        uint64_t kArena = sizeof(uintptr_t) == 8 ? (1ull << 30) : (256ull << 20);
        int flags = MAP_PRIVATE | MAP_ANONYMOUS;
#if defined(__linux__) && defined(MAP_NORESERVE)
        flags |= MAP_NORESERVE;
#endif
        void* const p = mmap(nullptr, static_cast<size_t>(kArena), PROT_READ | PROT_WRITE, flags, -1, 0);
        if (p == MAP_FAILED) return fprintf(stderr, "vrtl: cannot reserve guest address space\n"), false;
        _host_base = static_cast<uint8_t*>(p);
        _arena_size = kArena;
        _arena_mmap = true;
    }

    LoadedElf main_elf{}, interp_elf{};
    const uint64_t main_hint = _arena_size >= (256ull << 20) ? 0x04000000ull : 0x01000000ull;
    if (!load_elf(path, main_hint, main_elf)) return fprintf(stderr, "vrtl: failed to load ELF %s\n", path), false;
    uint64_t entry = main_elf.entry, interp_base = 0;
    uint32_t entry_flags = main_elf.elf_flags;
    if (!main_elf.interp.empty()) {
        std::string ipath;
        if (!resolve_path(main_elf.interp.c_str(), ipath)) return false;
        const uint64_t ihint = _arena_size >= (256ull << 20) ? 0x10000000ull : 0x02000000ull;
        if (!load_elf(ipath.c_str(), ihint, interp_elf)) {
            fprintf(stderr, "vrtl: failed to load ELF interpreter %s (set VRTL_SYSROOT or --sysroot)\n", ipath.c_str());
            return false;
        }
        entry = interp_elf.entry;
        interp_base = interp_elf.load_bias;
        entry_flags = interp_elf.elf_flags;
    }
    _ppc_toc = 0;
    if (_arch == LinuxArch::kPpc64 && (entry_flags & 3u) != 2u) {
        // ELFv1 (classic big-endian PPC64): e_entry points to an OPD descriptor {code_addr, toc_r2, env_r11}.
        uint64_t opd[2]{};
        uint8_t* const opd_p = guest_slice(entry, sizeof(opd));
        if (!opd_p) return false;
        memcpy(opd, opd_p, sizeof(opd));
        entry = opd[0], _ppc_toc = opd[1];
    }

    constexpr uint64_t kStackSize = 8ull << 20;
    _brk_start = _brk_cur = main_elf.max_va;
    const uint64_t stk_size = _arena_size >= (64ull << 20) ? kStackSize : (_arena_size / 8u & ~(kPage - 1u));
    const uint64_t stack_top = _arena_size - kPage;
    if (stack_top <= stk_size + kPage) return false;
    _mmap_top = _mmap_hi = _mmap_touched = page_down(stack_top - stk_size - kPage);
    _brk_limit = _mmap_top > (16ull << 20) ? _mmap_top - (16ull << 20) : _mmap_top;
    if (_brk_start > _brk_limit) return false;

    uint64_t sp = stack_top & ~15ull;
    auto push_bytes = [&](const void* src, size_t n, uint64_t& out_va) -> bool {
        if (sp < n || sp - n < _mmap_hi) return false;
        sp -= n;
        uint8_t* const dst = guest_slice(sp, n);
        if (!dst) return false;
        memcpy(dst, src, n);
        out_va = sp;
        return true;
    };
    uint8_t rand16[16]{};
    fill_random(rand16, sizeof(rand16));
    uint64_t rand_va = 0, plat_va = 0, execfn_va = 0;
    const char* plat = platform_for(arch);
    const char* execfn = path;
    if (!_sysroot.empty()) {
        if (strncmp(path, _sysroot.c_str(), _sysroot.size()) == 0 && (path[_sysroot.size()] == '/' || path[_sysroot.size()] == '\0'))
            _exe_path = path[_sysroot.size()] ? std::string(path + _sysroot.size()) : std::string("/");
        else {
            const char* base = strrchr(path, '/');
            _exe_path = std::string("/") + (base ? base + 1 : path);
        }
        execfn = _exe_path.c_str();
    }
    if (!push_bytes(rand16, sizeof(rand16), rand_va) ||
        !push_bytes(plat, strlen(plat) + 1u, plat_va) ||
        !push_bytes(execfn, strlen(execfn) + 1u, execfn_va)) return false;

    std::vector<uint64_t> argv_vas, envp_vas;
    for (int i = 0; i < argc; ++i) {
        uint64_t va = 0;
        if (!push_bytes(argv[i], strlen(argv[i]) + 1u, va)) return false;
        argv_vas.push_back(va);
    }
    if (envp) {
        for (int i = 0; envp[i]; ++i) {
            uint64_t va = 0;
            if (!push_bytes(envp[i], strlen(envp[i]) + 1u, va)) return false;
            envp_vas.push_back(va);
        }
    } else {
        const char* def_env = "PATH=/usr/local/bin:/usr/bin:/bin";
        uint64_t va = 0;
        if (!push_bytes(def_env, strlen(def_env) + 1u, va)) return false;
        envp_vas.push_back(va);
    }

    const std::pair<uint64_t, uint64_t> auxv[] = {
        {kAtPhdr, main_elf.phdr}, {kAtPhent, main_elf.phent}, {kAtPhnum, main_elf.phnum}, {kAtPagesz, kPage},
        {kAtBase, interp_base}, {kAtFlags, 0}, {kAtEntry, main_elf.entry},
        {kAtUid, static_cast<uint64_t>(getuid())}, {kAtEuid, static_cast<uint64_t>(geteuid())},
        {kAtGid, static_cast<uint64_t>(getgid())}, {kAtEgid, static_cast<uint64_t>(getegid())},
        {kAtPlatform, plat_va}, {kAtHwcap, hwcap_for(arch)}, {kAtClktck, 100}, {kAtSecure, 0},
        {kAtRandom, rand_va}, {kAtExecfn, execfn_va}, {kAtNull, 0},
    };
    const size_t word = _mode64 ? 8u : 4u;
    const size_t words = 1u + argv_vas.size() + 1u + envp_vas.size() + 1u + sizeof(auxv) / sizeof(auxv[0]) * 2u;
    if (sp < words * word + 16u || sp - words * word < _mmap_hi) return false;
    sp = (sp - words * word) & ~15ull;
    uint64_t cur = sp;
    auto put_word = [&](uint64_t v) {
        uint8_t* const dst = guest_slice(cur, word);
        if (_mode64) memcpy(dst, &v, 8);
        else {
            const uint32_t v32 = static_cast<uint32_t>(v);
            memcpy(dst, &v32, 4);
        }
        cur += word;
    };
    put_word(static_cast<uint64_t>(argc));
    for (uint64_t a : argv_vas) put_word(a);
    put_word(0);
    for (uint64_t e : envp_vas) put_word(e);
    put_word(0);
    for (const auto& [k, v] : auxv) put_word(k), put_word(v);
    entry_out = entry;
    sp_out = sp;
    return true;
}

bool LinuxAbi::i386_tls(uint16_t sel, uint64_t& base, uint32_t& limit) const {
    const uint32_t idx = sel >> 3;
    if (idx >= 12u && idx < 15u && _tls_valid[idx - 12u]) {
        base = _tls_base[idx - 12u], limit = _tls_limit[idx - 12u];
        return true;
    }
    return false;
}

int64_t LinuxAbi::sys_brk(uint64_t addr) {
    if (!_mode64) addr &= 0xFFFFFFFFu;
    if (addr == 0 || addr < _brk_start || addr > _brk_limit) return static_cast<int64_t>(_brk_cur);
    if (addr > _brk_cur) {
        uint8_t* const dst = guest_slice(_brk_cur, addr - _brk_cur);
        if (!dst) return static_cast<int64_t>(_brk_cur);
        memset(dst, 0, static_cast<size_t>(addr - _brk_cur));
    }
    _brk_cur = addr;
    return static_cast<int64_t>(_brk_cur);
}

int64_t LinuxAbi::sys_mmap(uint64_t addr, uint64_t len, int prot, int flags, int fd, uint64_t off) {
    if (!len) return -EINVAL;
    uint64_t span = 0;
    if (!page_up_checked(len, span) || span > _arena_size) return -ENOMEM;
    const bool anon = (flags & kLinuxMapAnon) != 0, fixed = (flags & kLinuxMapFixed) != 0;
    int hfd = -1;
    if (!anon) {
        hfd = to_host_fd(fd);
        if (hfd < 0) return -EBADF;
    }
    uint64_t va = 0;
    bool fresh_zero = false;
    if (fixed && addr) {
        if (!_mode64) addr &= 0xFFFFFFFFu;
        if (addr & (kPage - 1u)) return -EINVAL;
        va = addr;
        if (!va || va > _arena_size || span > _arena_size - va) return -ENOMEM;
        if (unmap_exec_overlap(va, va + span)) _code_dirty = true, _dirty_exec.push_back({va, va + span});
    } else {
        // First try to recycle a freed VA hole before growing _mmap_top downward.
        for (size_t i = 0; i < _free_maps.size(); ++i) {
            const uint64_t f_start = _free_maps[i].first, f_end = _free_maps[i].second;
            if (f_end - f_start >= span) {
                va = f_start;
                if (f_end - f_start == span) _free_maps.erase(_free_maps.begin() + static_cast<ptrdiff_t>(i));
                else _free_maps[i].first += span;
                break;
            }
        }
        if (!va) {
            if (span >= _mmap_top || _mmap_top - span <= _brk_cur + kPage) return -ENOMEM;
            _mmap_top = page_down(_mmap_top - span);
            va = _mmap_top;
            if (_arena_mmap && va + span <= _mmap_touched) {
                _mmap_touched = va;
                fresh_zero = true;
            }
        }
    }
    uint8_t* const dst = guest_slice(va, span);
    if (!dst) return -ENOMEM;
    if (!fresh_zero) memset(dst, 0, static_cast<size_t>(span));
    if (!anon) {
        size_t done = 0;
        while (done < len) {
            const ssize_t r = pread(hfd, dst + done, static_cast<size_t>(len - done), static_cast<off_t>(off + done));
            if (r <= 0) break;
            done += static_cast<size_t>(r);
        }
    }
    if (prot & 4) {
        note_exec_map(va, va + span);
        _code_dirty = true;
        _dirty_exec.push_back({va, va + span});
    }
    return static_cast<int64_t>(va);
}

int64_t LinuxAbi::sys_munmap(uint64_t addr, uint64_t len) {
    if (!len) return -EINVAL;
    if (!_mode64) addr &= 0xFFFFFFFFu;
    uint64_t end = 0;
    const uint64_t start = page_down(addr);
    if (addr > ~uint64_t{0} - len || !page_up_checked(addr + len, end) || start >= _arena_size || end > _arena_size) return -EINVAL;
    if (unmap_exec_overlap(start, end)) _code_dirty = true, _dirty_exec.push_back({start, end});
    if (start >= _mmap_top && end <= _mmap_hi && start < end) {
#if defined(__linux__) && defined(MADV_DONTNEED)
        if (_arena_mmap) (void)madvise(_host_base + static_cast<uintptr_t>(start), static_cast<size_t>(end - start), MADV_DONTNEED);
#endif
        _free_maps.push_back({start, end});
        // Coalesce adjacent freed regions so repeated mmap/munmap doesn't fragment the arena.
        for (size_t i = _free_maps.size(); i > 1; --i) {
            if (_free_maps[i - 1].first < _free_maps[i - 2].first) std::swap(_free_maps[i - 1], _free_maps[i - 2]);
            else break;
        }
        for (size_t i = 0; i + 1 < _free_maps.size();) {
            if (_free_maps[i].second >= _free_maps[i + 1].first) {
                if (_free_maps[i + 1].second > _free_maps[i].second) _free_maps[i].second = _free_maps[i + 1].second;
                _free_maps.erase(_free_maps.begin() + static_cast<ptrdiff_t>(i + 1));
            } else {
                ++i;
            }
        }
    }
    return 0;
}

int64_t LinuxAbi::sys_mprotect(uint64_t addr, uint64_t len, int prot) {
    if (!len) return 0;
    if (!_mode64) addr &= 0xFFFFFFFFu;
    uint64_t end = 0;
    const uint64_t start = page_down(addr);
    if (addr > ~uint64_t{0} - len || !page_up_checked(addr + len, end) || end > _arena_size) return -ENOMEM;
    if (prot & 4) {
        note_exec_map(start, end);
        _code_dirty = true;
        _dirty_exec.push_back({start, end});
    }
    return 0;
}

int64_t LinuxAbi::sys_mremap(uint64_t old_addr, uint64_t old_len, uint64_t new_len, uint64_t flags, uint64_t new_addr) {
    if (!new_len) return -EINVAL;
    uint64_t old_span = 0, new_span = 0;
    if (!page_up_checked(old_len, old_span) || !page_up_checked(new_len, new_span)) return -ENOMEM;
    if (new_span <= old_span) return static_cast<int64_t>(old_addr);
    if (!(flags & 1u)) return -ENOMEM;
    const uint8_t* const src = guest_slice(old_addr, old_len);
    if (!src) return -EFAULT;
    if (flags & 2u) {
        const uint64_t na = _mode64 ? new_addr : static_cast<uint32_t>(new_addr);
        const uint64_t oa = _mode64 ? old_addr : static_cast<uint32_t>(old_addr);
        if ((na & (kPage - 1u)) || (na < oa + old_span && oa < na + new_span)) return -EINVAL;
    }
    const int64_t dst_va = sys_mmap((flags & 2u) ? new_addr : 0, new_len, 3, kLinuxMapAnon | ((flags & 2u) ? kLinuxMapFixed : 0), -1, 0);
    if (dst_va < 0) return dst_va;
    uint8_t* const dst = guest_slice(static_cast<uint64_t>(dst_va), old_len);
    if (!dst) return -EFAULT;
    memcpy(dst, src, static_cast<size_t>(old_len));
    (void)sys_munmap(old_addr, old_len);
    return dst_va;
}

int64_t LinuxAbi::sys_ioctl(int fd, uint32_t cmd, uint64_t arg) {
    const int hfd = to_host_fd(fd);
    if (hfd < 0) return -EBADF;
    if (cmd == 0x5401u || cmd == 0x402C7413u) { // TCGETS (x86/generic + PowerPC)
        termios t{};
        if (tcgetattr(hfd, &t) < 0) return -ENOTTY;
        if (arg) {
            uint8_t* const dst = guest_slice(arg, 36);
            if (!dst) return -EFAULT;
            memset(dst, 0, 36);
        }
        return 0;
    }
    if (cmd == 0x5413u || cmd == 0x40087468u) { // TIOCGWINSZ (x86/generic + PowerPC)
        winsize ws{25, 80, 0, 0};
        if (ioctl(hfd, TIOCGWINSZ, &ws) < 0) return -ENOTTY;
        if (arg) {
            uint8_t* const dst = guest_slice(arg, sizeof(ws));
            if (!dst) return -EFAULT;
            memcpy(dst, &ws, sizeof(ws));
        }
        return 0;
    }
    return -ENOTTY;
}

int64_t LinuxAbi::sys_fcntl(int fd, int cmd, uint64_t arg) {
    const int hfd = to_host_fd(fd);
    if (hfd < 0) return -EBADF;
    const bool alt_open_bits = _arch == LinuxArch::kAArch64 || _arch == LinuxArch::kPpc64;
    if (cmd == 0) return sys_dup(fd, static_cast<int>(arg), false);
    if (cmd == 1) return ret_errno(fcntl(hfd, F_GETFD));
    if (cmd == 2) return ret_errno(fcntl(hfd, F_SETFD, static_cast<int>(arg)));
    if (cmd == 3) return ret_errno(fcntl(hfd, F_GETFL));
    if (cmd == 4) return hfd <= 2 ? 0 : ret_errno(fcntl(hfd, F_SETFL, translate_open_flags(static_cast<uint32_t>(arg), alt_open_bits)));
    if (cmd == 1030) return sys_dup(fd, static_cast<int>(arg), true);
    return -EINVAL;
}

int64_t LinuxAbi::sys_readv_writev(bool is_write, int fd, uint64_t iov_va, int cnt) {
    const int hfd = to_host_fd(fd);
    if (hfd < 0) return -EBADF;
    if (cnt < 0 || cnt > 1024) return -EINVAL;
    if (cnt == 0) return 0;
    const uint64_t ent_size = _mode64 ? 16u : 8u;
    const uint8_t* const table = guest_slice(iov_va, static_cast<uint64_t>(cnt) * ent_size);
    if (!table) return -EFAULT;
    iovec small[16]{};
    std::vector<iovec> big;
    iovec* iov = small;
    if (cnt > 16) {
        big.resize(static_cast<size_t>(cnt));
        iov = big.data();
    }
    for (int i = 0; i < cnt; ++i) {
        uint64_t base = 0, len = 0;
        if (_mode64) {
            uint64_t pair[2]{};
            memcpy(pair, table + static_cast<size_t>(i) * 16u, 16);
            base = pair[0], len = pair[1];
        } else {
            uint32_t pair[2]{};
            memcpy(pair, table + static_cast<size_t>(i) * 8u, 8);
            base = pair[0], len = pair[1];
        }
        uint8_t* ptr = nullptr;
        if (len) {
            ptr = guest_slice(base, len);
            if (!ptr) return -EFAULT;
        }
        iov[i] = {ptr, static_cast<size_t>(len)};
    }
    return ret_errno(is_write ? writev(hfd, iov, cnt) : readv(hfd, iov, cnt));
}

int64_t LinuxAbi::sys_clock_get(bool res, uint64_t clk, uint64_t out_va, bool time64) {
    timespec ts{};
    const clockid_t cid = (clk == 1 || clk == 4 || clk == 6) ? CLOCK_MONOTONIC : CLOCK_REALTIME;
    if (!res) {
        if (clock_gettime(cid, &ts) < 0) return ret_errno(-1);
    } else {
        ts = {0, 1};
    }
    if (out_va) {
        if (time64) {
            int64_t out[2] = {static_cast<int64_t>(ts.tv_sec), static_cast<int64_t>(ts.tv_nsec)};
            uint8_t* const dst = guest_slice(out_va, sizeof(out));
            if (!dst) return -EFAULT;
            memcpy(dst, out, sizeof(out));
        } else {
            uint32_t out[2] = {static_cast<uint32_t>(ts.tv_sec), static_cast<uint32_t>(ts.tv_nsec)};
            uint8_t* const dst = guest_slice(out_va, sizeof(out));
            if (!dst) return -EFAULT;
            memcpy(dst, out, sizeof(out));
        }
    }
    return 0;
}

int64_t LinuxAbi::sys_statx(int32_t dfd, uint64_t path_va, uint32_t flags, uint64_t out_va) {
    uint8_t* const dst = guest_slice(out_va, sizeof(LinuxStatx));
    if (!dst) return -EFAULT;
    std::string raw;
    if (path_va && !copy_guest_cstr(path_va, raw)) return -EFAULT;
    struct stat st{};
    int rc = -1;
    if ((flags & 0x1000u) && raw.empty()) {
        const int hfd = to_host_fd(dfd);
        if (hfd < 0) return -EBADF;
        rc = fstat(hfd, &st);
    } else if (dfd == -100) {
        std::string rp;
        if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
        rc = (flags & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
    } else {
        return -ENOSYS;
    }
    if (rc < 0) return ret_errno(rc);
    LinuxStatx sx{};
    fill_statx(sx, st);
    memcpy(dst, &sx, sizeof(sx));
    return 0;
}

int64_t LinuxAbi::sys_getrandom(uint64_t buf_va, size_t len) {
    if (!len) return 0;
    uint8_t* const dst = guest_slice(buf_va, len);
    if (!dst) return -EFAULT;
    fill_random(dst, len);
    return static_cast<int64_t>(len);
}

int64_t LinuxAbi::sys_uname(uint64_t buf_va, const char* machine_name) {
    struct { char sys[65], node[65], rel[65], ver[65], mach[65], dom[65]; } u{};
    uint8_t* const dst = guest_slice(buf_va, sizeof(u));
    if (!dst) return -EFAULT;
    strcpy(u.sys, "Linux");
    gethostname(u.node, sizeof(u.node) - 1u);
    strcpy(u.rel, "6.12.0-vrtl");
    strcpy(u.ver, "#1 SMP");
    strcpy(u.mach, machine_name);
    memcpy(dst, &u, sizeof(u));
    return 0;
}

int64_t LinuxAbi::sys_readlinkat(int32_t dfd, uint64_t path_va, uint64_t buf_va, size_t len) {
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    uint8_t* const dst = len ? guest_slice(buf_va, len) : nullptr;
    if (len && !dst) return -EFAULT;
    if (raw == "/proc/self/exe") {
        const size_t n = _exe_path.size() < len ? _exe_path.size() : len;
        if (n) memcpy(dst, _exe_path.data(), n);
        return static_cast<int64_t>(n);
    }
    if (dfd != -100) return -ENOSYS;
    std::string rp;
    if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
    return ret_errno(readlink(rp.c_str(), reinterpret_cast<char*>(dst), len));
}

// Linux asm-generic 64-bit syscall table (AArch64 + RISC-V 64)
int64_t LinuxAbi::syscall_generic(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5) {
    const bool aa64 = _arch == LinuxArch::kAArch64 || _arch == LinuxArch::kPpc64;
    switch (nr) {
    case 17: { // getcwd
        if (!a1) return -EINVAL;
        uint8_t* const dst = guest_slice(a0, a1);
        if (!dst) return -EFAULT;
        if (!_sysroot.empty()) {
            if (_guest_cwd.size() + 1u > a1) return -ERANGE;
            memcpy(dst, _guest_cwd.c_str(), _guest_cwd.size() + 1u);
            return static_cast<int64_t>(_guest_cwd.size() + 1u);
        }
        char* const res = getcwd(reinterpret_cast<char*>(dst), static_cast<size_t>(a1));
        return res ? static_cast<int64_t>(strlen(res) + 1u) : -static_cast<int64_t>(errno ? errno : ERANGE);
    }
    case 19: return sys_eventfd2(static_cast<uint32_t>(a0), static_cast<uint32_t>(a1));
    case 20: return sys_epoll_create1(static_cast<uint32_t>(a0));
    case 21: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 22: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 23: return sys_dup(static_cast<int>(a0));
    case 24: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), (a2 & 02000000u) != 0, true);
    case 25: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 29: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 34: { // mkdirat
        if (static_cast<int32_t>(a0) != -100) return -ENOSYS;
        std::string rp;
        if (!resolve_guest_path(a1, rp)) return -EFAULT;
        return ret_errno(mkdir(rp.c_str(), static_cast<mode_t>(a2)));
    }
    case 35: { // unlinkat
        if (static_cast<int32_t>(a0) != -100) return -ENOSYS;
        std::string rp;
        if (!resolve_guest_path(a1, rp)) return -EFAULT;
        return ret_errno((a2 & 0x200u) ? rmdir(rp.c_str()) : unlink(rp.c_str()));
    }
    case 46: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(ftruncate(hfd, static_cast<off_t>(a1)));
    }
    case 48: case 439: { // faccessat / faccessat2
        if (static_cast<int32_t>(a0) != -100) return -ENOSYS;
        std::string rp;
        if (!resolve_guest_path(a1, rp)) return -EFAULT;
        return ret_errno(access(rp.c_str(), static_cast<int>(a2)));
    }
    case 49: { // chdir
        std::string raw, rp;
        if (!copy_guest_cstr(a0, raw)) return -EFAULT;
        if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
        if (!_sysroot.empty()) {
            struct stat st{};
            if (stat(rp.c_str(), &st) < 0) return ret_errno(-1);
            if (!S_ISDIR(st.st_mode)) return -ENOTDIR;
            normalize_virtual_path(_guest_cwd, raw.c_str(), _guest_cwd);
            return 0;
        }
        return ret_errno(chdir(rp.c_str()));
    }
    case 52: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(fchmod(hfd, static_cast<mode_t>(a1)));
    }
    case 56: { // openat
        const int32_t gdfd = static_cast<int32_t>(a0);
        std::string raw, opened_path;
        if (!copy_guest_cstr(a1, raw)) return -EFAULT;
        const int hflags = translate_open_flags(static_cast<uint32_t>(a2), aa64);
        int hfd = -1;
        if (gdfd == -100 || (!raw.empty() && raw[0] == '/')) {
            if (!resolve_path(raw.c_str(), opened_path)) return -ENOENT;
            hfd = open(opened_path.c_str(), hflags, static_cast<mode_t>(a3));
        } else {
            const int hdfd = to_host_fd(gdfd);
            if (hdfd < 0) return -EBADF;
            if (!_sysroot.empty() && has_dotdot_component(raw.c_str())) return -EACCES;
            hfd = openat(hdfd, raw.c_str(), hflags, static_cast<mode_t>(a3));
        }
        if (hfd < 0) return ret_errno(hfd);
        const int gfd = alloc_guest_fd(hfd);
        if (gfd >= 0 && !opened_path.empty()) {
            struct stat dst_st{};
            if ((hflags & O_DIRECTORY) || (fstat(hfd, &dst_st) == 0 && S_ISDIR(dst_st.st_mode)))
                _dirs[gfd] = {opened_path, nullptr, 0};
        }
        return gfd;
    }
    case 57: return sys_close(static_cast<int>(a0));
    case 59: return sys_pipe2(a0, static_cast<uint32_t>(a1), aa64);
    case 61: return sys_getdents64(static_cast<int>(a0), a1, a2);
    case 62: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(lseek(hfd, static_cast<off_t>(a1), static_cast<int>(a2)));
    }
    case 63: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = a2 ? guest_slice(a1, a2) : nullptr;
        if (a2 && !dst) return -EFAULT;
        return ret_errno(read(hfd, dst, static_cast<size_t>(a2)));
    }
    case 64: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        const uint8_t* const src = a2 ? guest_slice(a1, a2) : nullptr;
        if (a2 && !src) return -EFAULT;
        return ret_errno(write(hfd, src, static_cast<size_t>(a2)));
    }
    case 65: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 66: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 67: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = a2 ? guest_slice(a1, a2) : nullptr;
        if (a2 && !dst) return -EFAULT;
        return ret_errno(pread(hfd, dst, static_cast<size_t>(a2), static_cast<off_t>(a3)));
    }
    case 68: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        const uint8_t* const src = a2 ? guest_slice(a1, a2) : nullptr;
        if (a2 && !src) return -EFAULT;
        return ret_errno(pwrite(hfd, src, static_cast<size_t>(a2), static_cast<off_t>(a3)));
    }
    case 72: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 73: return sys_ppoll(a0, a1, a2, true);
    case 78: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, static_cast<size_t>(a3));
    case 79: { // newfstatat
        const int32_t gdfd = static_cast<int32_t>(a0);
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatGeneric));
        if (!dst) return -EFAULT;
        std::string raw;
        if (a1 && !copy_guest_cstr(a1, raw)) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && raw.empty()) {
            const int hfd = to_host_fd(gdfd);
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else if (gdfd == -100) {
            std::string rp;
            if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStatGeneric ls{};
        fill_stat_generic(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 80: { // fstat
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatGeneric));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int rc = fstat(hfd, &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatGeneric ls{};
        fill_stat_generic(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 82: case 83: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(fsync(hfd));
    }
    case 93: case 94: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0; // exit / exit_group
    case 96: return static_cast<int64_t>(getpid()); // set_tid_address
    case 98: case 99: return 0; // futex / set_robust_list
    case 101: { // nanosleep
        struct { int64_t s, ns; } req{};
        const uint8_t* const src = guest_slice(a0, sizeof(req));
        if (!src) return -EFAULT;
        memcpy(&req, src, sizeof(req));
        timespec ts{static_cast<time_t>(req.s), static_cast<long>(req.ns)}, rem{};
        const int rc = nanosleep(&ts, &rem);
        if (rc < 0 && a1) {
            uint8_t* const dst = guest_slice(a1, sizeof(req));
            if (dst) {
                struct { int64_t s, ns; } o{static_cast<int64_t>(rem.tv_sec), static_cast<int64_t>(rem.tv_nsec)};
                memcpy(dst, &o, sizeof(o));
            }
        }
        return ret_errno(rc);
    }
    case 113: return sys_clock_get(false, a0, a1, true);
    case 114: return sys_clock_get(true, a0, a1, true);
    case 123: { // sched_getaffinity
        if (a1 < 8) return -EINVAL;
        uint8_t* const dst = guest_slice(a2, a1);
        if (!dst) return -EFAULT;
        memset(dst, 0, static_cast<size_t>(a1));
        dst[0] = 1;
        return 8;
    }
    case 124: return 0; // sched_yield
    case 132: case 134: case 135: return 0; // sigaltstack, rt_sigaction, rt_sigprocmask
    case 160: return sys_uname(a0, platform_for(_arch));
    case 166: return static_cast<int64_t>(umask(static_cast<mode_t>(a0)));
    case 167: return 0; // prctl
    case 169: { // gettimeofday
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        if (a0) {
            int64_t tv[2] = {static_cast<int64_t>(ts.tv_sec), static_cast<int64_t>(ts.tv_nsec / 1000)};
            uint8_t* const dst = guest_slice(a0, sizeof(tv));
            if (!dst) return -EFAULT;
            memcpy(dst, tv, sizeof(tv));
        }
        if (a1) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            memset(dst, 0, 8);
        }
        return 0;
    }
    case 129: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));
    case 131: return sys_kill(static_cast<int>(a0), static_cast<int>(a2));
    case 172: case 173: case 178: return static_cast<int64_t>(getpid()); // getpid / getppid / gettid
    case 174: return static_cast<int64_t>(getuid());
    case 175: return static_cast<int64_t>(geteuid());
    case 176: return static_cast<int64_t>(getgid());
    case 177: return static_cast<int64_t>(getegid());
    case 179: { // sysinfo
        if (a0) {
            uint8_t* const dst = guest_slice(a0, 112);
            if (!dst) return -EFAULT;
            memset(dst, 0, 112);
        }
        return 0;
    }
    case 198: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 200: return sys_bind_connect(false, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 201: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 202: return sys_accept4(static_cast<int>(a0), a1, a2, 0);
    case 203: return sys_bind_connect(true, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 204: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 205: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 206: return sys_sendto(static_cast<int>(a0), a1, static_cast<size_t>(a2), static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 207: return sys_recvfrom(static_cast<int>(a0), a1, static_cast<size_t>(a2), static_cast<int>(a3), a4, a5);
    case 208: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, static_cast<uint32_t>(a4));
    case 209: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 210: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 214: return sys_brk(a0);
    case 215: return sys_munmap(a0, a1);
    case 216: return sys_mremap(a0, a1, a2, a3, a4);
    case 222: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(a4), a5);
    case 226: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 233: return 0; // madvise
    case 242: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 260: return -ECHILD; // wait4
    case 261: { // prlimit64
        if (a3) {
            uint64_t lim[2] = {~0ull, ~0ull};
            if (a1 == 3) lim[0] = 8ull << 20;
            else if (a1 == 7) lim[0] = 1024, lim[1] = 4096;
            uint8_t* const dst = guest_slice(a3, sizeof(lim));
            if (!dst) return -EFAULT;
            memcpy(dst, lim, sizeof(lim));
        }
        return 0;
    }
    case 276: { // renameat2
        if (static_cast<int32_t>(a0) != -100 || static_cast<int32_t>(a2) != -100) return -ENOSYS;
        std::string p0, p1;
        if (!resolve_guest_path(a1, p0) || !resolve_guest_path(a3, p1)) return -EFAULT;
        return ret_errno(rename(p0.c_str(), p1.c_str()));
    }
    case 278: return sys_getrandom(a0, static_cast<size_t>(a1));
    case 291: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);
    case 293: return -ENOSYS; // rseq
    default: return -ENOSYS;
    }
}

int64_t LinuxAbi::syscall_x86_64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5,
                                 uint64_t& fs_base, uint64_t& gs_base) {
    switch (nr) {
    case 0: return syscall_generic(63, a0, a1, a2, 0, 0, 0);
    case 1: return syscall_generic(64, a0, a1, a2, 0, 0, 0);
    case 2: return syscall_generic(56, static_cast<uint64_t>(-100ll), a0, a1, a2, 0, 0);
    case 3: return sys_close(static_cast<int>(a0));
    case 4: case 6: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int rc = nr == 4 ? stat(rp.c_str(), &st) : lstat(rp.c_str(), &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 5: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int rc = fstat(hfd, &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 7: return sys_poll(a0, a1, static_cast<int>(a2));
    case 8: return syscall_generic(62, a0, a1, a2, 0, 0, 0);
    case 9: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(a4), a5);
    case 10: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 11: return sys_munmap(a0, a1);
    case 12: return sys_brk(a0);
    case 13: case 14: case 131: return 0;
    case 16: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 17: return syscall_generic(67, a0, a1, a2, a3, 0, 0);
    case 18: return syscall_generic(68, a0, a1, a2, a3, 0, 0);
    case 19: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 20: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 21: return syscall_generic(48, static_cast<uint64_t>(-100ll), a0, a1, 0, 0, 0);
    case 22: return sys_pipe2(a0, 0, false);
    case 23: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, false, true);
    case 24: case 28: return 0;
    case 25: return sys_mremap(a0, a1, a2, a3, a4);
    case 32: return sys_dup(static_cast<int>(a0));
    case 33: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);
    case 35: return syscall_generic(101, a0, a1, 0, 0, 0, 0);
    case 39: case 110: case 186: return static_cast<int64_t>(getpid());
    case 41: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 42: return sys_bind_connect(true, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 43: return sys_accept4(static_cast<int>(a0), a1, a2, 0);
    case 44: return sys_sendto(static_cast<int>(a0), a1, static_cast<size_t>(a2), static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 45: return sys_recvfrom(static_cast<int>(a0), a1, static_cast<size_t>(a2), static_cast<int>(a3), a4, a5);
    case 48: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 49: return sys_bind_connect(false, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 50: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 51: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 52: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 54: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, static_cast<uint32_t>(a4));
    case 55: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 60: case 231: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0;
    case 61: return -ECHILD; // wait4
    case 62: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));
    case 63: return sys_uname(a0, "x86_64");
    case 72: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 74: case 75: return syscall_generic(82, a0, 0, 0, 0, 0, 0);
    case 77: return syscall_generic(46, a0, a1, 0, 0, 0, 0);
    case 79: return syscall_generic(17, a0, a1, 0, 0, 0, 0);
    case 80: return syscall_generic(49, a0, 0, 0, 0, 0, 0);
    case 82: {
        std::string p0, p1;
        if (!resolve_guest_path(a0, p0) || !resolve_guest_path(a1, p1)) return -EFAULT;
        return ret_errno(rename(p0.c_str(), p1.c_str()));
    }
    case 83: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(mkdir(rp.c_str(), static_cast<mode_t>(a1)));
    }
    case 84: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(rmdir(rp.c_str()));
    }
    case 86: {
        std::string p0, p1;
        if (!resolve_guest_path(a0, p0) || !resolve_guest_path(a1, p1)) return -EFAULT;
        return ret_errno(link(p0.c_str(), p1.c_str()));
    }
    case 87: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(unlink(rp.c_str()));
    }
    case 88: {
        std::string target, linkp;
        if (!copy_guest_cstr(a0, target) || !resolve_guest_path(a1, linkp)) return -EFAULT;
        return ret_errno(symlink(target.c_str(), linkp.c_str()));
    }
    case 89: return sys_readlinkat(-100, a0, a1, static_cast<size_t>(a2));
    case 90: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(chmod(rp.c_str(), static_cast<mode_t>(a1)));
    }
    case 91: return syscall_generic(52, a0, a1, 0, 0, 0, 0);
    case 95: return static_cast<int64_t>(umask(static_cast<mode_t>(a0)));
    case 96: return syscall_generic(169, a0, a1, 0, 0, 0, 0);
    case 97: return syscall_generic(261, 0, a0, 0, a1, 0, 0);
    case 99: return syscall_generic(179, a0, 0, 0, 0, 0, 0);
    case 102: return static_cast<int64_t>(getuid());
    case 104: return static_cast<int64_t>(getgid());
    case 107: return static_cast<int64_t>(geteuid());
    case 108: return static_cast<int64_t>(getegid());
    case 157: return 0;
    case 158: { // arch_prctl
        if (a0 == 0x1002) { fs_base = a1; return 0; }
        if (a0 == 0x1001) { gs_base = a1; return 0; }
        if (a0 == 0x1003) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            memcpy(dst, &fs_base, 8);
            return 0;
        }
        if (a0 == 0x1004) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            memcpy(dst, &gs_base, 8);
            return 0;
        }
        return -EINVAL;
    }
    case 201: {
        const int64_t t = static_cast<int64_t>(time(nullptr));
        if (a0) {
            uint8_t* const dst = guest_slice(a0, 8);
            if (!dst) return -EFAULT;
            memcpy(dst, &t, 8);
        }
        return t;
    }
    case 202: case 273: return 0;
    case 204: return syscall_generic(123, a0, a1, a2, 0, 0, 0);
    case 213: return sys_epoll_create1(0);
    case 217: return sys_getdents64(static_cast<int>(a0), a1, a2);
    case 218: return static_cast<int64_t>(getpid());
    case 228: return sys_clock_get(false, a0, a1, true);
    case 229: return sys_clock_get(true, a0, a1, true);
    case 232: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 233: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 234: return sys_kill(static_cast<int>(a0), static_cast<int>(a2));
    case 257: return syscall_generic(56, a0, a1, a2, a3, 0, 0);
    case 262: { // newfstatat (x86-64 stat layout)
        const int32_t gdfd = static_cast<int32_t>(a0);
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        std::string raw;
        if (a1 && !copy_guest_cstr(a1, raw)) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && raw.empty()) {
            const int hfd = to_host_fd(gdfd);
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else if (gdfd == -100) {
            std::string rp;
            if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 263: return syscall_generic(35, a0, a1, a2, 0, 0, 0);
    case 267: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, static_cast<size_t>(a3));
    case 269: case 439: return syscall_generic(48, a0, a1, a2, 0, 0, 0);
    case 270: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 271: return sys_ppoll(a0, a1, a2, true);
    case 281: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 284: return sys_eventfd2(static_cast<uint32_t>(a0), 0);
    case 288: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 290: return sys_eventfd2(static_cast<uint32_t>(a0), static_cast<uint32_t>(a1));
    case 291: return sys_epoll_create1(static_cast<uint32_t>(a0));
    case 292: return syscall_generic(24, a0, a1, a2, 0, 0, 0);
    case 293: return syscall_generic(59, a0, a1, 0, 0, 0, 0);
    case 302: return syscall_generic(261, a0, a1, a2, a3, 0, 0);
    case 318: return sys_getrandom(a0, static_cast<size_t>(a1));
    case 332: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);
    case 334: return -ENOSYS;
    default: return -ENOSYS;
    }
}

int64_t LinuxAbi::syscall_i386(uint32_t nr, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4, uint32_t a5) {
    switch (nr) {
    case 1: case 252: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0;
    case 3: return syscall_generic(63, a0, a1, a2, 0, 0, 0);
    case 4: return syscall_generic(64, a0, a1, a2, 0, 0, 0);
    case 5: return syscall_generic(56, static_cast<uint64_t>(-100ll), a0, a1, a2, 0, 0);
    case 6: return sys_close(static_cast<int>(a0));
    case 10: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(unlink(rp.c_str()));
    }
    case 12: return syscall_generic(49, a0, 0, 0, 0, 0, 0);
    case 13: {
        const uint32_t t = static_cast<uint32_t>(time(nullptr));
        if (a0) {
            uint8_t* const dst = guest_slice(a0, 4);
            if (!dst) return -EFAULT;
            memcpy(dst, &t, 4);
        }
        return static_cast<int64_t>(t);
    }
    case 19: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(lseek(hfd, static_cast<int32_t>(a1), static_cast<int>(a2)));
    }
    case 20: case 64: case 224: case 258: return static_cast<int64_t>(getpid());
    case 24: case 199: return static_cast<int64_t>(getuid());
    case 33: return syscall_generic(48, static_cast<uint64_t>(-100ll), a0, a1, 0, 0, 0);
    case 37: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));
    case 38: {
        std::string p0, p1;
        if (!resolve_guest_path(a0, p0) || !resolve_guest_path(a1, p1)) return -EFAULT;
        return ret_errno(rename(p0.c_str(), p1.c_str()));
    }
    case 39: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(mkdir(rp.c_str(), static_cast<mode_t>(a1)));
    }
    case 40: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(rmdir(rp.c_str()));
    }
    case 41: return sys_dup(static_cast<int>(a0));
    case 42: return sys_pipe2(a0, 0, false);
    case 45: return sys_brk(a0);
    case 47: case 200: return static_cast<int64_t>(getgid());
    case 49: case 201: return static_cast<int64_t>(geteuid());
    case 50: case 202: return static_cast<int64_t>(getegid());
    case 54: return sys_ioctl(static_cast<int>(a0), a1, a2);
    case 55: case 221: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 60: return static_cast<int64_t>(umask(static_cast<mode_t>(a0)));
    case 63: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);
    case 78: {
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        if (a0) {
            uint32_t tv[2] = {static_cast<uint32_t>(ts.tv_sec), static_cast<uint32_t>(ts.tv_nsec / 1000)};
            uint8_t* const dst = guest_slice(a0, sizeof(tv));
            if (!dst) return -EFAULT;
            memcpy(dst, tv, sizeof(tv));
        }
        if (a1) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            memset(dst, 0, 8);
        }
        return 0;
    }
    case 85: return sys_readlinkat(-100, a0, a1, a2);
    case 90: {
        uint32_t ma[6]{};
        const uint8_t* const src = guest_slice(a0, sizeof(ma));
        if (!src) return -EFAULT;
        memcpy(ma, src, sizeof(ma));
        return sys_mmap(ma[0], ma[1], static_cast<int>(ma[2]), static_cast<int>(ma[3]), static_cast<int32_t>(ma[4]), ma[5]);
    }
    case 91: return sys_munmap(a0, a1);
    case 93: return syscall_generic(46, a0, a1, 0, 0, 0, 0);
    case 106: case 107: case 108: {
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStat32));
        if (!dst) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if (nr == 108) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else {
            std::string rp;
            if (!resolve_guest_path(a0, rp)) return -EFAULT;
            rc = nr == 106 ? stat(rp.c_str(), &st) : lstat(rp.c_str(), &st);
        }
        if (rc < 0) return ret_errno(rc);
        LinuxStat32 ls{};
        fill_stat32(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 114: return -ECHILD; // wait4
    case 122: return sys_uname(a0, "i686");
    case 125: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 142: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, false, false);
    case 140: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = guest_slice(a3, 8);
        if (!dst) return -EFAULT;
        const off_t r_off = lseek(hfd, static_cast<off_t>((static_cast<int64_t>(a1) << 32) | a2), static_cast<int>(a4));
        if (r_off < 0) return ret_errno(-1);
        const int64_t out = static_cast<int64_t>(r_off);
        memcpy(dst, &out, 8);
        return 0;
    }
    case 145: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 146: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 162: {
        uint32_t req[2]{};
        const uint8_t* const src = guest_slice(a0, sizeof(req));
        if (!src) return -EFAULT;
        memcpy(req, src, sizeof(req));
        timespec ts{static_cast<time_t>(req[0]), static_cast<long>(req[1])}, rem{};
        const int rc = nanosleep(&ts, &rem);
        if (rc < 0 && a1) {
            uint8_t* const dst = guest_slice(a1, sizeof(req));
            if (dst) {
                uint32_t o[2] = {static_cast<uint32_t>(rem.tv_sec), static_cast<uint32_t>(rem.tv_nsec)};
                memcpy(dst, o, sizeof(o));
            }
        }
        return ret_errno(rc);
    }
    case 163: return sys_mremap(a0, a1, a2, a3, a4);
    case 168: return sys_poll(a0, a1, static_cast<int>(a2));
    case 174: case 175: case 186: case 219: case 240: case 311: case 422: return 0;
    case 183: return syscall_generic(17, a0, a1, 0, 0, 0, 0);
    case 191: {
        if (a1) {
            uint32_t lim[2] = {a0 == 3 ? (8u << 20) : a0 == 7 ? 1024u : ~0u, a0 == 7 ? 4096u : ~0u};
            uint8_t* const dst = guest_slice(a1, sizeof(lim));
            if (!dst) return -EFAULT;
            memcpy(dst, lim, sizeof(lim));
        }
        return 0;
    }
    case 192: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int32_t>(a4), uint64_t{a5} << 12);
    case 195: case 196: case 197: {
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStat64_32));
        if (!dst) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if (nr == 197) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else {
            std::string rp;
            if (!resolve_guest_path(a0, rp)) return -EFAULT;
            rc = nr == 195 ? stat(rp.c_str(), &st) : lstat(rp.c_str(), &st);
        }
        if (rc < 0) return ret_errno(rc);
        LinuxStat64_32 ls{};
        fill_stat64_32(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 220: return syscall_generic(61, a0, a1, a2, 0, 0, 0);
    case 243: { // set_thread_area
        struct { uint32_t entry_number, base_addr, limit, flags; } ud{};
        uint8_t* const p = guest_slice(a0, sizeof(ud));
        if (!p) return -EFAULT;
        memcpy(&ud, p, sizeof(ud));
        int32_t entry = static_cast<int32_t>(ud.entry_number);
        if (entry == -1) entry = 12;
        if (entry < 12 || entry >= 15) return -EINVAL;
        const uint32_t slot = static_cast<uint32_t>(entry - 12);
        _tls_base[slot] = ud.base_addr;
        _tls_limit[slot] = (ud.flags & 0x10u) ? ((ud.limit << 12) | 0xFFFu) : ud.limit;
        _tls_valid[slot] = true;
        ud.entry_number = static_cast<uint32_t>(entry);
        memcpy(p, &ud, sizeof(ud));
        return 0;
    }
    case 254: return sys_epoll_create1(0);
    case 255: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 256: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 265: return sys_clock_get(false, a0, a1, false);
    case 266: return sys_clock_get(true, a0, a1, false);
    case 270: return sys_kill(static_cast<int>(a0), static_cast<int>(a2));
    case 295: return syscall_generic(56, a0, a1, a2, a3, 0, 0);
    case 300: {
        const int32_t gdfd = static_cast<int32_t>(a0);
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStat64_32));
        if (!dst) return -EFAULT;
        std::string raw;
        if (a1 && !copy_guest_cstr(a1, raw)) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && raw.empty()) {
            const int hfd = to_host_fd(gdfd);
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else if (gdfd == -100) {
            std::string rp;
            if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStat64_32 ls{};
        fill_stat64_32(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 308: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, false);
    case 309: return sys_ppoll(a0, a1, a2, false);
    case 319: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 323: return sys_eventfd2(a0, 0);
    case 328: return sys_eventfd2(a0, a1);
    case 329: return sys_epoll_create1(a0);
    case 330: return syscall_generic(24, a0, a1, a2, 0, 0, 0);
    case 331: return syscall_generic(59, a0, a1, 0, 0, 0, 0);
    case 340: return syscall_generic(261, a0, a1, a2, a3, 0, 0);
    case 355: return sys_getrandom(a0, a1);
    case 359: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 361: return sys_bind_connect(false, static_cast<int>(a0), a1, a2);
    case 362: return sys_bind_connect(true, static_cast<int>(a0), a1, a2);
    case 363: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 364: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 365: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 366: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 367: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 368: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 369: return sys_sendto(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 371: return sys_recvfrom(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 373: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 383: return sys_statx(static_cast<int32_t>(a0), a1, a2, a4);
    case 386: return -ENOSYS;
    case 403: return sys_clock_get(false, a0, a1, true);
    case 406: return sys_clock_get(true, a0, a1, true);
    default: return -ENOSYS;
    }
}

int64_t LinuxAbi::syscall_ppc64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5) {
    switch (nr) {
    case 1: return syscall_generic(93, a0, 0, 0, 0, 0, 0);                                     // exit
    case 3: return syscall_generic(63, a0, a1, a2, 0, 0, 0);                                   // read
    case 4: return syscall_generic(64, a0, a1, a2, 0, 0, 0);                                   // write
    case 5: return syscall_generic(56, static_cast<uint64_t>(-100ll), a0, a1, a2, 0, 0);       // open
    case 6: return sys_close(static_cast<int>(a0));                                            // close
    case 10: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(unlink(rp.c_str()));
    }
    case 12: return syscall_generic(49, a0, 0, 0, 0, 0, 0);                                    // chdir
    case 13: { // time
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        const int64_t sec = static_cast<int64_t>(ts.tv_sec);
        if (a0) {
            uint8_t* const dst = guest_slice(a0, sizeof(sec));
            if (!dst) return -EFAULT;
            memcpy(dst, &sec, sizeof(sec));
        }
        return sec;
    }
    case 19: return syscall_generic(62, a0, a1, a2, 0, 0, 0);                                  // lseek
    case 20: case 64: case 207: return static_cast<int64_t>(getpid());                         // getpid / getppid / gettid
    case 24: return static_cast<int64_t>(getuid());
    case 33: return syscall_generic(48, static_cast<uint64_t>(-100ll), a0, a1, 0, 0, 0);
    case 37: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));       // access
    case 38: {
        std::string p0, p1;
        if (!resolve_guest_path(a0, p0) || !resolve_guest_path(a1, p1)) return -EFAULT;
        return ret_errno(rename(p0.c_str(), p1.c_str()));
    }
    case 39: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(mkdir(rp.c_str(), static_cast<mode_t>(a1)));
    }
    case 40: {
        std::string rp;
        if (!resolve_guest_path(a0, rp)) return -EFAULT;
        return ret_errno(rmdir(rp.c_str()));
    }
    case 41: return sys_dup(static_cast<int>(a0));                                             // dup
    case 42: return sys_pipe2(a0, 0, true);                                                    // pipe
    case 45: return sys_brk(a0);
    case 47: return static_cast<int64_t>(getgid());
    case 49: return static_cast<int64_t>(geteuid());
    case 50: return static_cast<int64_t>(getegid());
    case 54: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 55: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 63: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);        // dup2
    case 78: return syscall_generic(169, a0, a1, 0, 0, 0, 0);                                  // gettimeofday
    case 85: return sys_readlinkat(-100, a0, a1, static_cast<size_t>(a2));
    case 90: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(static_cast<int32_t>(a4)), a5);
    case 91: return sys_munmap(a0, a1);
    case 93: return syscall_generic(46, a0, a1, 0, 0, 0, 0);                                   // ftruncate
    case 106: case 107: case 108: { // stat / lstat / fstat (144-byte LinuxStatX64 matches PPC64 struct stat)
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if (nr == 108) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else {
            std::string rp;
            if (!resolve_guest_path(a0, rp)) return -EFAULT;
            rc = nr == 107 ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        }
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 122: return sys_uname(a0, platform_for(_arch));
    case 125: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 145: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 146: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 162: return syscall_generic(101, a0, a1, 0, 0, 0, 0);                                 // nanosleep
    case 163: return sys_mremap(a0, a1, a2, a3, a4);
    case 167: return sys_poll(a0, a1, static_cast<int>(a2));                                   // poll
    case 173: case 174: case 185: case 205: case 221: case 300: return 0;                      // signals, madvise, futex, robust_list
    case 179: return syscall_generic(67, a0, a1, a2, a3, 0, 0);                                // pread64
    case 180: return syscall_generic(68, a0, a1, a2, a3, 0, 0);                                // pwrite64
    case 182: return syscall_generic(17, a0, a1, 0, 0, 0, 0);                                  // getcwd
    case 190: return syscall_generic(261, 0, a0, 0, a1, 0, 0);                                 // ugetrlimit
    case 202: return syscall_generic(61, a0, a1, a2, 0, 0, 0);                                 // getdents64
    case 232: return static_cast<int64_t>(getpid());                                           // set_tid_address
    case 234: return syscall_generic(94, a0, 0, 0, 0, 0, 0);                                   // exit_group
    case 246: return sys_clock_get(false, a0, a1, true);
    case 247: return sys_clock_get(true, a0, a1, true);
    case 286: return syscall_generic(56, a0, a1, a2, a3, 0, 0);                                // openat
    case 287: return syscall_generic(34, a0, a1, a2, 0, 0, 0);                                 // mkdirat
    case 291: { // newfstatat (144-byte PPC64 struct stat)
        const int32_t gdfd = static_cast<int32_t>(a0);
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        std::string raw;
        if (a1 && !copy_guest_cstr(a1, raw)) return -EFAULT;
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && raw.empty()) {
            const int hfd = to_host_fd(gdfd);
            if (hfd < 0) return -EBADF;
            rc = fstat(hfd, &st);
        } else if (gdfd == -100) {
            std::string rp;
            if (!resolve_path(raw.c_str(), rp)) return -ENOENT;
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(dst, &ls, sizeof(ls));
        return 0;
    }
    case 292: return syscall_generic(35, a0, a1, a2, 0, 0, 0);                                 // unlinkat
    case 293: return syscall_generic(276, a0, a1, a2, a3, 0, 0);                               // renameat
    case 296: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, static_cast<size_t>(a3));
    case 297: case 439: return syscall_generic(48, a0, a1, a2, 0, 0, 0);                       // faccessat / faccessat2
    case 316: return syscall_generic(24, a0, a1, a2, 0, 0, 0);                                 // dup3
    case 317: return syscall_generic(59, a0, a1, 0, 0, 0, 0);                                  // pipe2
    case 325: return syscall_generic(261, a0, a1, a2, a3, 0, 0);                               // prlimit64
    case 326: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 327: return sys_bind_connect(false, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 328: return sys_bind_connect(true, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 329: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 330: return sys_accept4(static_cast<int>(a0), a1, a2, 0);
    case 331: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 332: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 335: return sys_sendto(static_cast<int>(a0), a1, static_cast<size_t>(a2), static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 337: return sys_recvfrom(static_cast<int>(a0), a1, static_cast<size_t>(a2), static_cast<int>(a3), a4, a5);
    case 338: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 339: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, static_cast<uint32_t>(a4));
    case 340: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 344: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 236: return sys_epoll_create1(0);
    case 237: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 238: case 303: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 280: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 281: return sys_ppoll(a0, a1, a2, true);
    case 307: return sys_eventfd2(static_cast<uint32_t>(a0), 0);
    case 314: return sys_eventfd2(static_cast<uint32_t>(a0), static_cast<uint32_t>(a1));
    case 315: return sys_epoll_create1(static_cast<uint32_t>(a0));
    case 250: return sys_kill(static_cast<int>(a0), static_cast<int>(a2));
    case 114: return -ECHILD;
    case 359: return sys_getrandom(a0, static_cast<size_t>(a1));
    case 383: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);
    default: return -ENOSYS;
    }
}

} // namespace vrtl
