// vrtl: shared Linux user-space ABI (ELF loader, stack/auxv, and syscall emulation for x86/x86-64/AArch64/RISC-V/PPC64)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "linux_abi.h"

#include "abi/endian.h"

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
#include "libc/sys/time.h"
#include "libc/sys/uio.h"
#include "libc/termios.h"
#include "libc/time.h"
#include "libc/unistd.h"

#if defined(__linux__)
#include <sys/statfs.h>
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
constexpr uint16_t kEtExec = 2, kEtDyn = 3, kEm386 = 3, kEmPpc64 = 21, kEmIa64 = 50, kEmX86_64 = 62, kEmAArch64 = 183, kEmRiscv = 243;
constexpr uint32_t kPtLoad = 1, kPtInterp = 3, kPtPhdr = 6, kPfExec = 1;
constexpr uint32_t kLinuxMapShared = 0x01u, kLinuxMapFixed = 0x10u, kLinuxMapAnon = 0x20u;
constexpr uint16_t kLinuxAfUnix = 1, kLinuxAfNetlink = 16, kLinuxAfPacket = 17;
constexpr size_t kSunPathMax = 108;
constexpr int kMaxSymlinkDepth = 40;
constexpr int64_t kUtimeNow = 0x3FFFFFFF;
constexpr int64_t kUtimeOmit = 0x3FFFFFFE;
#ifdef ELOOP
constexpr int kEloop = ELOOP;
#else
constexpr int kEloop = 40;
#endif

struct Elf64Ehdr {
    static constexpr char kFields[] = "111111111111111122488842";
    uint8_t ident[16];
    uint16_t type, machine;
    uint32_t version;
    uint64_t entry, phoff, shoff;
    uint32_t flags;
    uint16_t ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};
struct Elf64Phdr {
    static constexpr char kFields[] = "448";
    uint32_t type, flags;
    uint64_t offset, vaddr, paddr, filesz, memsz, align;
};
struct Elf32Ehdr {
    static constexpr char kFields[] = "111111111111111122444442";
    uint8_t ident[16];
    uint16_t type, machine;
    uint32_t version, entry, phoff, shoff, flags;
    uint16_t ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};
struct Elf32Phdr {
    static constexpr char kFields[] = "4";
    uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

// Linux x86-64 struct stat (144 bytes)
struct LinuxStatX64 {
    static constexpr char kFields[] = "88844448";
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
    static constexpr char kFields[] = "8844448884488888884";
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
    static constexpr char kFields[] = "8444444848484444448";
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
    static constexpr char kFields[] = "4422224";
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
    static constexpr char kFields[] = "44844422888884484484484444448448";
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

struct LinuxSysinfo64 {
    static constexpr char kFields[] = "88888888882248844";
    int64_t uptime;
    uint64_t loads[3];
    uint64_t totalram;
    uint64_t freeram;
    uint64_t sharedram;
    uint64_t bufferram;
    uint64_t totalswap;
    uint64_t freeswap;
    uint16_t procs;
    uint16_t pad;
    uint32_t pad2;
    uint64_t totalhigh;
    uint64_t freehigh;
    uint32_t mem_unit;
    uint32_t pad3;
};
static_assert(sizeof(LinuxSysinfo64) == 112);

struct LinuxSysinfo32 {
    static constexpr char kFields[] = "4444444444224";
    int32_t uptime;
    uint32_t loads[3];
    uint32_t totalram;
    uint32_t freeram;
    uint32_t sharedram;
    uint32_t bufferram;
    uint32_t totalswap;
    uint32_t freeswap;
    uint16_t procs;
    uint16_t pad;
    uint32_t totalhigh;
    uint32_t freehigh;
    uint32_t mem_unit;
    uint8_t pad3[8];
};
static_assert(sizeof(LinuxSysinfo32) == 64);

struct LinuxStatfs64 {
    static constexpr char kFields[] = "8888888448";
    int64_t f_type;
    int64_t f_bsize;
    uint64_t f_blocks;
    uint64_t f_bfree;
    uint64_t f_bavail;
    uint64_t f_files;
    uint64_t f_ffree;
    int32_t f_fsid[2];
    int64_t f_namelen;
    int64_t f_frsize;
    int64_t f_flags;
    int64_t f_spare[4];
};
static_assert(sizeof(LinuxStatfs64) == 120);

struct LinuxStatfs32 {
    static constexpr char kFields[] = "4";
    uint32_t f_type, f_bsize, f_blocks, f_bfree, f_bavail, f_files, f_ffree;
    int32_t f_fsid[2];
    uint32_t f_namelen, f_frsize, f_flags, f_spare[4];
};
static_assert(sizeof(LinuxStatfs32) == 64);

struct __attribute__((packed)) LinuxStatfs64_32 {
    static constexpr char kFields[] = "44888884";
    uint32_t f_type, f_bsize;
    uint64_t f_blocks, f_bfree, f_bavail, f_files, f_ffree;
    int32_t f_fsid[2];
    uint32_t f_namelen, f_frsize, f_flags, f_spare[4];
};
static_assert(sizeof(LinuxStatfs64_32) == 84);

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

bool write_all(int fd, const void* src, size_t n, off_t off) {
    const uint8_t* p = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < n) {
        const ssize_t r = pwrite(fd, p + done, n - done, off + static_cast<off_t>(done));
        if (r <= 0) {
            if (r < 0 && errno == EINTR) continue;
            return false;
        }
        done += static_cast<size_t>(r);
    }
    return true;
}

int dup_cloexec(int hfd) {
#if defined(__linux__) && defined(F_DUPFD_CLOEXEC)
    return fcntl(hfd, F_DUPFD_CLOEXEC, 0);
#else
    const int nh = dup(hfd);
    if (nh >= 0) (void)fcntl(nh, F_SETFD, FD_CLOEXEC);
    return nh;
#endif
}

uint64_t timerfd_now_ns(int clockid) {
    if (clockid == 0 || clockid == 8) { // CLOCK_REALTIME / CLOCK_REALTIME_ALARM
        timespec ts{};
        if (clock_gettime(CLOCK_REALTIME, &ts) == 0 && ts.tv_sec >= 0)
            return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000ull + static_cast<uint64_t>(ts.tv_nsec);
    }
    return now_ns();
}

struct GuestMsghdr64 {
    static constexpr char kFields[] = "844888844";
    uint64_t msg_name;
    uint32_t msg_namelen;
    uint32_t pad0;
    uint64_t msg_iov;
    uint64_t msg_iovlen;
    uint64_t msg_control;
    uint64_t msg_controllen;
    int32_t msg_flags;
    uint32_t pad1;
};
static_assert(sizeof(GuestMsghdr64) == 56);

struct GuestMsghdr32 {
    static constexpr char kFields[] = "4";
    uint32_t msg_name;
    uint32_t msg_namelen;
    uint32_t msg_iov;
    uint32_t msg_iovlen;
    uint32_t msg_control;
    uint32_t msg_controllen;
    int32_t msg_flags;
};
static_assert(sizeof(GuestMsghdr32) == 28);

struct LinuxTermiosGeneric {
    static constexpr char kFields[] = "44441";
    uint32_t c_iflag, c_oflag, c_cflag, c_lflag;
    uint8_t c_line;
    uint8_t c_cc[19];
};
static_assert(sizeof(LinuxTermiosGeneric) == 36);

struct LinuxTermiosPpc {
    static constexpr char kFields[] = "4444111111111111111111114";
    uint32_t c_iflag, c_oflag, c_cflag, c_lflag;
    uint8_t c_cc[19];
    uint8_t c_line;
    uint32_t c_ispeed, c_ospeed;
};
static_assert(sizeof(LinuxTermiosPpc) == 44);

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

void push_path_components_rev(const char* path, std::vector<std::string>& pending) {
    if (!path || !*path) return;
    std::vector<std::string> comps;
    const char* p = path;
    while (*p) {
        while (*p == '/') ++p;
        const char* s = p;
        while (*p && *p != '/') ++p;
        if (p > s) comps.emplace_back(s, static_cast<size_t>(p - s));
    }
    for (size_t i = comps.size(); i-- > 0;) pending.push_back(std::move(comps[i]));
}

enum : uint64_t {
    kAtNull = 0, kAtPhdr = 3, kAtPhent = 4, kAtPhnum = 5, kAtPagesz = 6, kAtBase = 7, kAtFlags = 8,
    kAtEntry = 9, kAtUid = 11, kAtEuid = 12, kAtGid = 13, kAtEgid = 14, kAtPlatform = 15,
    kAtHwcap = 16, kAtClktck = 17, kAtSecure = 23, kAtRandom = 25, kAtExecfn = 31,
};

constexpr const char* kPollFields = "422"; // struct pollfd

// The port and the address are in network byte order, the scope of an IPv6 address is not.
const char* sockaddr_fields(uint16_t family) {
    if (family == kLinuxAfNetlink) return "224";
    return family == AF_INET6 ? "2" "1111111111" "1111111111" "11" "4" : "21";
}

// An int, or struct linger and timeval of the socket level; other values are strings and addresses.
const char* sockopt_fields(int level, size_t len) {
    if (len == 4 || (level == SOL_SOCKET && len == 8)) return "4";
    return level == SOL_SOCKET && len == 16 ? "8" : "1";
}

uint16_t elf_machine_for(LinuxArch a) {
    switch (a) {
    case LinuxArch::kX86_64: return kEmX86_64;
    case LinuxArch::kI386: return kEm386;
    case LinuxArch::kAArch64: return kEmAArch64;
    case LinuxArch::kRiscv64: return kEmRiscv;
    case LinuxArch::kPpc64: return kEmPpc64;
    case LinuxArch::kIa64: return kEmIa64;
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
    case LinuxArch::kIa64: return "ia64";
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
    case LinuxArch::kIa64: return 1u;           // IA64 long-branch / standard features
    default: return 0;
    }
}

} // namespace

LinuxAbi::ResolvedSysroot::~ResolvedSysroot() {
    if (parent_owned && parent_fd >= 0) close(parent_fd);
}

LinuxAbi::LinuxAbi(const char* sysroot) : _fds{0, 1, 2} {
    if (sysroot && *sysroot) _sysroot = sysroot;
    else if (const char* env = getenv("VRTL_SYSROOT"); env && *env) _sysroot = env;
    while (_sysroot.size() > 1 && _sysroot.back() == '/') _sysroot.pop_back();
    if (!_sysroot.empty()) _sysroot_fd = open(_sysroot.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
}

LinuxAbi::~LinuxAbi() {
    clear_shared_maps(true);
    for (auto& [gfd, ds] : _dirs)
        if (ds.dir) closedir(static_cast<DIR*>(ds.dir));
    _dirs.clear();
    for (auto& ef : _eventfds)
        if (ef.used && ef.write_hfd >= 0) close(ef.write_hfd);
    _eventfds.clear();
    _eventfd_map.clear();
    for (auto& tf : _timerfds)
        if (tf.used && tf.write_hfd >= 0) close(tf.write_hfd);
    _timerfds.clear();
    _timerfd_map.clear();
    for (size_t i = 0; i < _fds.size(); ++i) {
        const int hfd = _fds[i];
        _fds[i] = -1;
        if (hfd <= 2) continue;
        bool shared = false;
        for (size_t j = i + 1; j < _fds.size(); ++j)
            if (_fds[j] == hfd) shared = true;
        if (!shared) close(hfd);
    }
    if (_sysroot_fd >= 0) close(_sysroot_fd), _sysroot_fd = -1;
    if (_arena_mmap && _host_base && _arena_size) munmap(_host_base, static_cast<size_t>(_arena_size));
}

LinuxArch LinuxAbi::probe_elf(const char* path) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return LinuxArch::kNone;
    uint8_t h[20]{};
    const ssize_t n = read(fd, h, sizeof(h));
    close(fd);
    if (n < 20 || h[0] != 0x7F || h[1] != 'E' || h[2] != 'L' || h[3] != 'F') return LinuxArch::kNone;
    const bool big = h[5] == 2;
    const uint16_t type = static_cast<uint16_t>(h[big ? 17 : 16] | (h[big ? 16 : 17] << 8));
    const uint16_t mach = static_cast<uint16_t>(h[big ? 19 : 18] | (h[big ? 18 : 19] << 8));
    if (big != (abi::is_big_endian() && mach == kEmPpc64)) return LinuxArch::kNone;
    if (type != kEtExec && type != kEtDyn) return LinuxArch::kNone;
    if (h[4] == kElfClass64) {
        if (mach == kEmX86_64) return LinuxArch::kX86_64;
        if (mach == kEmAArch64) return LinuxArch::kAArch64;
        if (mach == kEmRiscv) return LinuxArch::kRiscv64;
        if (mach == kEmPpc64) return LinuxArch::kPpc64;
        if (mach == kEmIa64) return LinuxArch::kIa64;
    } else if (h[4] == kElfClass32 && mach == kEm386) {
        return LinuxArch::kI386;
    }
    return LinuxArch::kNone;
}

void LinuxAbi::order(void* at, size_t bytes, const char* fields) const {
    if (!_swap) return;
    uint8_t* p = static_cast<uint8_t*>(at);
    for (size_t n = 0; (n = static_cast<size_t>(*fields - '0')) <= bytes && bytes; p += n, bytes -= n) {
        for (size_t i = 0; i < n / 2u; ++i) std::swap(p[i], p[n - 1u - i]);
        if (fields[1]) ++fields;
    }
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

bool LinuxAbi::resolve_sysroot(int32_t dfd, const char* raw_path, bool follow_last, ResolvedSysroot& out, int& err_out) const {
    if (_sysroot_fd < 0) return err_out = ENOENT, false;
    if (!raw_path || !*raw_path) return err_out = ENOENT, false;
    const size_t raw_len = strlen(raw_path);
    const bool trailing_slash = raw_len > 0 && raw_path[raw_len - 1u] == '/';

    std::string base_virt;
    if (raw_path[0] == '/') {
        base_virt = "/";
    } else if (dfd == AT_FDCWD) {
        base_virt = _guest_cwd;
    } else {
        const int hdfd = to_host_fd(dfd);
        if (hdfd < 0) return err_out = EBADF, false;
        const auto it = _dirs.find(dfd);
        if (it != _dirs.end() && !it->second.guest_path.empty()) {
            base_virt = it->second.guest_path;
        } else {
            struct stat dst{};
            if (fstat(hdfd, &dst) < 0) return err_out = (errno ? errno : EBADF), false;
            return err_out = (S_ISDIR(dst.st_mode) ? EACCES : ENOTDIR), false;
        }
    }

    std::vector<std::string> pending;
    push_path_components_rev(raw_path, pending);
    if (base_virt != "/") push_path_components_rev(base_virt.c_str(), pending);

    struct DirFrame {
        std::string name;
        int fd;
    };
    struct FrameStack {
        std::vector<DirFrame> frames;
        ~FrameStack() { clear(); }
        void clear() {
            for (const auto& f : frames)
                if (f.fd >= 0) close(f.fd);
            frames.clear();
        }
    } stack;

    auto cur_fd = [&]() -> int { return stack.frames.empty() ? _sysroot_fd : stack.frames.back().fd; };
    auto build_virt = [&](const std::string& leaf) -> std::string {
        std::string v = "/";
        for (size_t i = 0; i < stack.frames.size(); ++i) {
            if (i) v += '/';
            v += stack.frames[i].name;
        }
        if (!leaf.empty()) {
            if (v.size() > 1u) v += '/';
            v += leaf;
        }
        return v;
    };
    auto build_host = [&](const std::string& virt) -> std::string {
        if (_sysroot == "/") return virt;
        return virt == "/" ? _sysroot : (_sysroot + virt);
    };

    std::string leaf;
    int symlinks = 0;
    while (!pending.empty()) {
        std::string comp = std::move(pending.back());
        pending.pop_back();
        if (comp.empty() || comp == ".") continue;
        if (comp == "..") {
            if (!stack.frames.empty()) {
                close(stack.frames.back().fd);
                stack.frames.pop_back();
            }
            continue;
        }
        const bool is_last = pending.empty();
        char linkbuf[4096];
        bool is_link = false;
        ssize_t link_len = 0;
        bool missing = false;
#if defined(__linux__)
        link_len = readlinkat(cur_fd(), comp.c_str(), linkbuf, sizeof(linkbuf) - 1u);
        if (link_len >= 0) {
            is_link = true;
        } else if (errno == ENOENT) {
            missing = true;
        } else if (errno != EINVAL) {
            return err_out = (errno ? errno : EIO), false;
        }
#else
        const std::string cand_host = build_host(build_virt(comp));
        struct stat cand_st{};
        if (lstat(cand_host.c_str(), &cand_st) == 0) {
            if (S_ISLNK(cand_st.st_mode)) {
                is_link = true;
                link_len = readlink(cand_host.c_str(), linkbuf, sizeof(linkbuf) - 1u);
                if (link_len < 0) return err_out = (errno ? errno : EIO), false;
            }
        } else if (errno == ENOENT) {
            missing = true;
        } else {
            return err_out = (errno ? errno : EIO), false;
        }
#endif
        if (is_link) {
            if (is_last && !follow_last && !trailing_slash) {
                leaf = std::move(comp);
                break;
            }
            if (++symlinks > kMaxSymlinkDepth) return err_out = kEloop, false;
            if (link_len <= 0) return err_out = ENOENT, false;
            if (static_cast<size_t>(link_len) >= sizeof(linkbuf) - 1u) return err_out = ENAMETOOLONG, false;
            linkbuf[link_len] = '\0';
            if (linkbuf[0] == '/') stack.clear();
            push_path_components_rev(linkbuf, pending);
            if (pending.size() > 4096u) return err_out = ENAMETOOLONG, false;
            continue;
        }
        if (missing) {
            if (is_last) {
                leaf = std::move(comp);
                break;
            }
            return err_out = ENOENT, false;
        }
        if (is_last) {
            leaf = std::move(comp);
            break;
        }
        const int next_fd = openat(cur_fd(), comp.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
        if (next_fd < 0) return err_out = (errno ? errno : EIO), false;
        stack.frames.push_back({std::move(comp), next_fd});
    }

    out.virt_path = build_virt(leaf);
    out.host_path = build_host(out.virt_path);
    out.leaf = std::move(leaf);
    out.trailing_slash = trailing_slash;
    if (stack.frames.empty()) {
        out.parent_fd = _sysroot_fd;
        out.parent_owned = false;
    } else {
        out.parent_fd = stack.frames.back().fd;
        out.parent_owned = true;
        stack.frames.back().fd = -1; // transferred to out
    }
    return true;
}

int64_t LinuxAbi::resolve_unconfined_at(int32_t dfd, const char* raw_path, std::string& host_out) const {
    if (!raw_path || !*raw_path) return -ENOENT;
    if (dfd == AT_FDCWD || raw_path[0] == '/') {
        host_out = raw_path;
        return 0;
    }
    const int hdfd = to_host_fd(dfd);
    if (hdfd < 0) return -EBADF;
    const auto it = _dirs.find(dfd);
    if (it != _dirs.end() && !it->second.host_path.empty()) {
        host_out = it->second.host_path == "/" ? ("/" + std::string(raw_path)) : (it->second.host_path + "/" + raw_path);
        return 0;
    }
    struct stat st{};
    if (fstat(hdfd, &st) < 0) return ret_errno(-1);
    return S_ISDIR(st.st_mode) ? -ENOSYS : -ENOTDIR;
}

bool LinuxAbi::translate_sockaddr(bool is_connect, const uint8_t* src, uint32_t addrlen, void* dst_storage, uint32_t& out_len, int& err_out) const {
    if (addrlen > sizeof(sockaddr_storage)) return err_out = EINVAL, false;
    memset(dst_storage, 0, sizeof(sockaddr_storage));
    if (addrlen < 2u) {
        if (addrlen) memcpy(dst_storage, src, addrlen);
        out_len = addrlen;
        return true;
    }
    uint16_t fam = 0;
    get(fam, src);
    if (!_sysroot.empty()) {
        if (fam == kLinuxAfNetlink || fam == kLinuxAfPacket) return err_out = EAFNOSUPPORT, false;
        if (fam == kLinuxAfUnix) {
            if (addrlen == 2u) {
                memcpy(dst_storage, &fam, 2u);
                out_len = 2u;
                return true;
            }
            const char* const sp = reinterpret_cast<const char*>(src + 2u);
            const size_t avail = (addrlen - 2u) < kSunPathMax ? (addrlen - 2u) : kSunPathMax;
            if (sp[0] == '\0') return err_out = EACCES, false; // reject host abstract UNIX sockets under sysroot
            const void* const nul = memchr(sp, '\0', avail);
            const size_t plen = nul ? static_cast<size_t>(static_cast<const char*>(nul) - sp) : avail;
            const std::string raw(sp, plen);
            ResolvedSysroot res;
            if (!resolve_sysroot(AT_FDCWD, raw.c_str(), is_connect, res, err_out)) return false;
            if (res.leaf.empty()) return err_out = EACCES, false;
            if (res.host_path.size() >= kSunPathMax) return err_out = ENAMETOOLONG, false;
            uint8_t* const dst = static_cast<uint8_t*>(dst_storage);
            memcpy(dst, &fam, 2u);
            memcpy(dst + 2u, res.host_path.data(), res.host_path.size() + 1u);
            out_len = static_cast<uint32_t>(2u + res.host_path.size() + 1u);
            return true;
        }
    }
    memcpy(dst_storage, src, addrlen);
    order(dst_storage, addrlen, sockaddr_fields(fam));
    out_len = addrlen;
    return true;
}

void LinuxAbi::put_sockaddr(uint8_t* to, const void* storage, uint32_t len) const {
    memcpy(to, storage, len);
    order(to, len, sockaddr_fields(static_cast<const sockaddr_storage*>(storage)->ss_family));
}

void LinuxAbi::untranslate_sockaddr(void* storage, uint32_t& len) const {
    if (_sysroot.empty() || _sysroot == "/" || len <= 2u) return;
    uint8_t* const p = static_cast<uint8_t*>(storage);
    uint16_t fam = 0;
    memcpy(&fam, p, 2u);
    if (fam != kLinuxAfUnix) return;
    const char* const sp = reinterpret_cast<const char*>(p + 2u);
    const size_t avail = (len - 2u) < kSunPathMax ? (len - 2u) : kSunPathMax;
    if (!avail || sp[0] == '\0') return;
    const void* const nul = memchr(sp, '\0', avail);
    const size_t plen = nul ? static_cast<size_t>(static_cast<const char*>(nul) - sp) : avail;
    if (plen >= _sysroot.size() && memcmp(sp, _sysroot.data(), _sysroot.size()) == 0 &&
        (plen == _sysroot.size() || sp[_sysroot.size()] == '/')) {
        const std::string virt = plen == _sysroot.size() ? "/" : std::string(sp + _sysroot.size(), plen - _sysroot.size());
        memset(p + 2u, 0, kSunPathMax);
        memcpy(p + 2u, virt.data(), virt.size() + 1u);
        len = static_cast<uint32_t>(2u + virt.size() + 1u);
    }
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
    for (EpollInst& ep : _epolls) {
        if (ep.used) ep.entries.erase(gfd);
    }
    if (const auto it = _eventfd_map.find(gfd); it != _eventfd_map.end()) {
        const size_t idx = it->second;
        _eventfd_map.erase(it);
        if (idx < _eventfds.size() && _eventfds[idx].used && --_eventfds[idx].refs == 0) {
            if (_eventfds[idx].write_hfd >= 0) close(_eventfds[idx].write_hfd);
            _eventfds[idx] = EventFdInst{};
        }
    }
    if (const auto it = _timerfd_map.find(gfd); it != _timerfd_map.end()) {
        const size_t idx = it->second;
        _timerfd_map.erase(it);
        if (idx < _timerfds.size() && _timerfds[idx].used && --_timerfds[idx].refs == 0) {
            if (_timerfds[idx].write_hfd >= 0) close(_timerfds[idx].write_hfd);
            _timerfds[idx] = TimerFdInst{};
        }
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
    const int ngfd = alloc_guest_fd(nh, min_fd);
    if (ngfd >= 0) {
        if (const auto it = _dirs.find(gfd); it != _dirs.end())
            _dirs[ngfd] = DirState{it->second.host_path, it->second.guest_path, nullptr, 0, false, 0, {}};
        if (const auto it = _eventfd_map.find(gfd); it != _eventfd_map.end()) {
            _eventfd_map[ngfd] = it->second;
            ++_eventfds[it->second].refs;
        }
        if (const auto it = _timerfd_map.find(gfd); it != _timerfd_map.end()) {
            _timerfd_map[ngfd] = it->second;
            ++_timerfds[it->second].refs;
        }
    }
    return ngfd;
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
    if (_fds[static_cast<size_t>(new_gfd)] != -1) (void)sys_close(new_gfd);
    _fds[static_cast<size_t>(new_gfd)] = nh;
    if (const auto it = _dirs.find(old_gfd); it != _dirs.end())
        _dirs[new_gfd] = DirState{it->second.host_path, it->second.guest_path, nullptr, 0, false, 0, {}};
    if (const auto it = _eventfd_map.find(old_gfd); it != _eventfd_map.end()) {
        _eventfd_map[new_gfd] = it->second;
        ++_eventfds[it->second].refs;
    }
    if (const auto it = _timerfd_map.find(old_gfd); it != _timerfd_map.end()) {
        _timerfd_map[new_gfd] = it->second;
        ++_timerfds[it->second].refs;
    }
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
    put(out, gfds);
    return 0;
}

int64_t LinuxAbi::poll_with_timers(void* pfds_ptr, const int* gfds, size_t n, int timeout, bool has_immediate) {
    pollfd* const pfds = static_cast<pollfd*>(pfds_ptr);
    if (_timerfd_map.empty() || n == 0 || !gfds)
        return ret_errno(poll(n ? pfds : nullptr, static_cast<nfds_t>(n), has_immediate ? 0 : timeout));

    const uint64_t end_ns = timeout > 0 ? (now_ns() + static_cast<uint64_t>(timeout) * 1'000'000ull) : 0;
    for (;;) {
        int step_timeout = has_immediate ? 0 : timeout;
        if (!has_immediate && timeout > 0) {
            const uint64_t cur = now_ns();
            if (cur >= end_ns) step_timeout = 0;
            else {
                const uint64_t rem_ms = ((end_ns - cur) + 999'999ull) / 1'000'000ull;
                step_timeout = rem_ms > 0x7FFFFFFFull ? 0x7FFFFFFF : static_cast<int>(rem_ms);
            }
        }
        bool waited_for_timer = false;
        uint64_t min_rem_ns = ~0ull;
        for (size_t i = 0; i < n; ++i) {
            if (pfds[i].fd < 0 || gfds[i] < 0) continue;
            const auto it = _timerfd_map.find(gfds[i]);
            if (it == _timerfd_map.end() || it->second >= _timerfds.size() || !_timerfds[it->second].used) continue;
            timerfd_sync(it->second, pfds[i].fd);
            const TimerFdInst& tf = _timerfds[it->second];
            if ((pfds[i].events & POLLIN) == 0) continue;
            if (tf.expirations > 0) {
                step_timeout = 0;
            } else if (tf.deadline_ns != 0) {
                const uint64_t now = timerfd_now_ns(tf.clockid);
                const uint64_t rem_ns = tf.deadline_ns > now ? (tf.deadline_ns - now) : 0;
                if (rem_ns < min_rem_ns) min_rem_ns = rem_ns;
            }
        }
        if (min_rem_ns != ~0ull && step_timeout != 0) {
            const uint64_t t_ms = (min_rem_ns + 999'999ull) / 1'000'000ull;
            const int clamped = t_ms > 0x7FFFFFFFull ? 0x7FFFFFFF : static_cast<int>(t_ms);
            if (step_timeout < 0 || clamped < step_timeout) {
                step_timeout = clamped;
                waited_for_timer = true;
            }
        }
        const int rc = poll(pfds, static_cast<nfds_t>(n), step_timeout);
        if (rc < 0) return ret_errno(rc);
        int64_t ready = rc;
        uint64_t post_min_rem = ~0ull;
        for (size_t i = 0; i < n; ++i) {
            if (pfds[i].fd < 0 || gfds[i] < 0) continue;
            const auto it = _timerfd_map.find(gfds[i]);
            if (it == _timerfd_map.end() || it->second >= _timerfds.size() || !_timerfds[it->second].used) continue;
            timerfd_sync(it->second, pfds[i].fd);
            const TimerFdInst& tf = _timerfds[it->second];
            if ((pfds[i].events & POLLIN) == 0) continue;
            if (tf.expirations > 0) {
                if ((pfds[i].revents & POLLIN) == 0) {
                    if (pfds[i].revents == 0) ++ready;
                    pfds[i].revents |= POLLIN;
                }
            } else if (tf.deadline_ns != 0) {
                const uint64_t now = timerfd_now_ns(tf.clockid);
                const uint64_t rem_ns = tf.deadline_ns > now ? (tf.deadline_ns - now) : 0;
                if (rem_ns < post_min_rem) post_min_rem = rem_ns;
            }
        }
        if (ready > 0 || has_immediate || !waited_for_timer || timeout == 0 || (timeout > 0 && now_ns() >= end_ns))
            return ready;
        if (post_min_rem != ~0ull && post_min_rem > 0 && step_timeout == 0) {
            const uint64_t nap_ns = post_min_rem < 1'000'000ull ? post_min_rem : 1'000'000ull;
            timespec nap{0, static_cast<long>(nap_ns)};
            if (nanosleep(&nap, nullptr) < 0 && errno == EINTR) return -EINTR;
        }
    }
}

int64_t LinuxAbi::sys_poll(uint64_t fds_va, uint64_t nfds, int timeout) {
    if (nfds > 1024u) return -EINVAL;
    if (!nfds) return ret_errno(poll(nullptr, 0, timeout));
    uint8_t* const raw = guest_slice(fds_va, nfds * sizeof(pollfd));
    if (!raw) return -EFAULT;
    pollfd small[16]{};
    int gfd_small[16]{};
    std::vector<pollfd> big;
    std::vector<int> gfd_big;
    pollfd* pfds = small;
    int* gfds = gfd_small;
    if (nfds > 16u) {
        big.resize(static_cast<size_t>(nfds));
        gfd_big.resize(static_cast<size_t>(nfds));
        pfds = big.data();
        gfds = gfd_big.data();
    }
    for (uint64_t i = 0; i < nfds; ++i) get(pfds[i], raw + i * sizeof(pollfd), kPollFields);
    bool bad[16]{};
    bool ef_out[16]{};
    std::vector<bool> bad_big, ef_out_big;
    if (nfds > 16u) bad_big.resize(static_cast<size_t>(nfds), false), ef_out_big.resize(static_cast<size_t>(nfds), false);
    bool has_immediate = false;
    for (uint64_t i = 0; i < nfds; ++i) {
        gfds[i] = -1;
        if (pfds[i].fd >= 0) {
            const int gfd = pfds[i].fd;
            const int hfd = to_host_fd(gfd);
            if (hfd < 0) {
                pfds[i].fd = -1;
                if (nfds > 16u) bad_big[static_cast<size_t>(i)] = true;
                else bad[i] = true;
                has_immediate = true;
            } else {
                gfds[i] = gfd;
                if ((pfds[i].events & POLLOUT) != 0) {
                    if (const auto it = _eventfd_map.find(gfd); it != _eventfd_map.end() && it->second < _eventfds.size() &&
                        _eventfds[it->second].used && _eventfds[it->second].counter < ~uint64_t{0} - 1ull) {
                        if (nfds > 16u) ef_out_big[static_cast<size_t>(i)] = true;
                        else ef_out[i] = true;
                        has_immediate = true;
                    }
                }
                pfds[i].fd = hfd;
            }
        }
    }
    int64_t rc = poll_with_timers(pfds, gfds, static_cast<size_t>(nfds), timeout, has_immediate);
    if (rc < 0) return rc;
    pollfd orig{};
    for (uint64_t i = 0; i < nfds; ++i) {
        get(orig, raw + i * sizeof(pollfd), kPollFields);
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
            const bool add_out = nfds > 16u ? ef_out_big[static_cast<size_t>(i)] : ef_out[i];
            if (add_out) {
                if (!orig.revents) ++rc;
                orig.revents |= POLLOUT;
            }
        }
        put(raw + i * sizeof(pollfd), orig, kPollFields);
    }
    return rc;
}

bool LinuxAbi::get_time(uint64_t va, bool time64, int64_t& sec, int64_t& sub) const {
    const uint8_t* const p = guest_slice(va, time64 ? 16u : 8u);
    if (!p) return false;
    int32_t t[2]{};
    if (time64) return get(sec, p), get(sub, p + 8), true;
    get(t, p);
    return sec = t[0], sub = t[1], true;
}

bool LinuxAbi::put_time(uint64_t va, bool time64, int64_t sec, int64_t sub) const {
    uint8_t* const p = guest_slice(va, time64 ? 16u : 8u);
    if (!p) return false;
    const int32_t t[2] = {static_cast<int32_t>(sec), static_cast<int32_t>(sub)};
    if (time64) put(p, sec), put(p + 8, sub);
    else put(p, t);
    return true;
}

int64_t LinuxAbi::sys_ppoll(uint64_t fds_va, uint64_t nfds, uint64_t ts_va, bool time64) {
    int timeout = -1;
    if (ts_va) {
        int64_t sec = 0, nsec = 0;
        if (!get_time(ts_va, time64, sec, nsec)) return -EFAULT;
        if (sec < 0 || nsec < 0 || nsec >= 1'000'000'000) return -EINVAL;
        if (sec >= 0x7FFFFFFF / 1000) {
            timeout = 0x7FFFFFFF;
        } else {
            const int64_t ms = sec * 1000 + (nsec + 999'999) / 1'000'000;
            timeout = ms > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(ms);
        }
    }
    return sys_poll(fds_va, nfds, timeout);
}

int64_t LinuxAbi::sys_select(int nfds, uint64_t r_va, uint64_t w_va, uint64_t e_va, uint64_t tv_va, bool is_pselect, bool time64) {
    if (nfds < 0 || nfds > kMaxGuestFds) return -EINVAL;
    int timeout = -1;
    if (tv_va) {
        int64_t sec = 0, sub = 0;
        if (!get_time(tv_va, time64, sec, sub)) return -EFAULT;
        if (sec < 0 || sub < 0 || sub >= (is_pselect ? 1'000'000'000ll : 1'000'000ll)) return -EINVAL;
        if (sec >= 0x7FFFFFFF / 1000) {
            timeout = 0x7FFFFFFF;
        } else {
            const int64_t ms = sec * 1000 + (is_pselect ? (sub + 999'999) / 1'000'000 : (sub + 999) / 1000);
            timeout = ms > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int>(ms);
        }
    }
    // The sets are longs: bit 0 is in the last byte of a big-endian program's.
    const size_t flip = abi::is_big_endian() && !_swap ? 7u : 0u;
    const size_t nbytes = static_cast<size_t>(flip ? (nfds + 63) / 64 * 8 : (nfds + 7) / 8);
    uint8_t* const rb = r_va && nbytes ? guest_slice(r_va, nbytes) : nullptr;
    uint8_t* const wb = w_va && nbytes ? guest_slice(w_va, nbytes) : nullptr;
    uint8_t* const eb = e_va && nbytes ? guest_slice(e_va, nbytes) : nullptr;
    if ((r_va && nbytes && !rb) || (w_va && nbytes && !wb) || (e_va && nbytes && !eb)) return -EFAULT;
    std::vector<pollfd> pfds;
    std::vector<int> gfds;
    bool has_immediate = false;
    for (int fd = 0; fd < nfds; ++fd) {
        const uint8_t mask = static_cast<uint8_t>(1u << (fd & 7));
        const size_t idx = static_cast<size_t>(fd >> 3) ^ flip;
        short ev = 0;
        if (rb && (rb[idx] & mask)) ev |= POLLIN;
        if (wb && (wb[idx] & mask)) ev |= POLLOUT;
#ifdef POLLPRI
        if (eb && (eb[idx] & mask)) ev |= POLLPRI;
#endif
        if (!ev) continue;
        const int hfd = to_host_fd(fd);
        if (hfd < 0) return -EBADF;
        if (ev & POLLOUT) {
            if (const auto eit = _eventfd_map.find(fd); eit != _eventfd_map.end() &&
                eit->second < _eventfds.size() && _eventfds[eit->second].used &&
                _eventfds[eit->second].counter < UINT64_MAX - 1u) {
                has_immediate = true;
            }
        }
        pfds.push_back({hfd, ev, 0});
        gfds.push_back(fd);
    }
    const int64_t rc = poll_with_timers(pfds.empty() ? nullptr : pfds.data(), gfds.empty() ? nullptr : gfds.data(), pfds.size(), has_immediate ? 0 : timeout, false);
    if (rc < 0) return rc;
    if (rb) memset(rb, 0, nbytes);
    if (wb) memset(wb, 0, nbytes);
    if (eb) memset(eb, 0, nbytes);
    int total = 0;
    for (size_t i = 0; i < pfds.size(); ++i) {
        short rev = pfds[i].revents;
        if (pfds[i].events & POLLOUT) {
            if (const auto eit = _eventfd_map.find(gfds[i]); eit != _eventfd_map.end() &&
                eit->second < _eventfds.size() && _eventfds[eit->second].used &&
                _eventfds[eit->second].counter < UINT64_MAX - 1u) {
                rev |= POLLOUT;
            }
        }
        const uint8_t mask = static_cast<uint8_t>(1u << (gfds[i] & 7));
        const size_t idx = static_cast<size_t>(gfds[i] >> 3) ^ flip;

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
    const auto it = _dirs.find(gfd);

    if (it == _dirs.end() || it->second.host_path.empty()) return -ENOTDIR;
    if (!it->second.dir) {
        it->second.dir = opendir(it->second.host_path.c_str());
        if (!it->second.dir) return ret_errno(-1);
    }
    DIR* const d = static_cast<DIR*>(it->second.dir);
    size_t pos = 0;
    for (;;) {
        const char* name = nullptr;
        uint8_t dtype = 0;
        if (it->second.has_pending) {
            name = it->second.pending_name.c_str();
            dtype = it->second.pending_type;
        } else {
            const dirent* const e = readdir(d);
            if (!e) break;
            name = e->d_name;
            dtype = e->d_type;
        }
        const size_t nlen = strlen(name);
        const size_t reclen = (19u + nlen + 1u + 7u) & ~size_t{7};
        if (pos + reclen > count) {
            if (!it->second.has_pending) {
                it->second.has_pending = true;
                it->second.pending_type = dtype;
                it->second.pending_name.assign(name, nlen);
            }
            return pos == 0 ? -EINVAL : static_cast<int64_t>(pos);
        }
        struct [[gnu::packed]] Dirent64Hdr {
            uint64_t d_ino, d_off;
            uint16_t d_reclen;
            uint8_t d_type;
        } hdr{++it->second.offset, it->second.offset, static_cast<uint16_t>(reclen), dtype};
        put(dst + pos, hdr, "8821");
        memcpy(dst + pos + 19u, name, nlen + 1u);
        if (reclen > 19u + nlen + 1u) memset(dst + pos + 19u + nlen + 1u, 0, reclen - (19u + nlen + 1u));
        pos += reclen;
        if (it->second.has_pending) {
            it->second.has_pending = false;
            it->second.pending_name.clear();
        }
    }
    return static_cast<int64_t>(pos);
}

static int translate_sock_flags(int linux_flags) {
    int f = 0;
    if (linux_flags & 00004000) f |= SOCK_NONBLOCK;
    if (linux_flags & 02000000) f |= SOCK_CLOEXEC;
    return f;
}

int64_t LinuxAbi::sys_socket(int domain, int type, int proto) {
    if (!_sysroot.empty() && (domain == kLinuxAfNetlink || domain == kLinuxAfPacket)) return -EAFNOSUPPORT;
    const int base_type = type & 0xFF;
    const int htype = base_type | translate_sock_flags(type);
    const int hfd = socket(domain, htype, proto);
    if (hfd < 0) return ret_errno(hfd);
    return alloc_guest_fd(hfd);
}

int64_t LinuxAbi::sys_socketpair(int domain, int type, int proto, uint64_t sv_va) {
    uint8_t* const out = guest_slice(sv_va, 8);
    if (!out) return -EFAULT;
    if (!_sysroot.empty() && (domain == kLinuxAfNetlink || domain == kLinuxAfPacket)) return -EAFNOSUPPORT;
#if defined(__linux__)
    const int base_type = type & 0xFF;
    const int htype = base_type | translate_sock_flags(type);
    int hfds[2]{-1, -1};
    if (socketpair(domain, htype, proto, hfds) < 0) return ret_errno(-1);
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
    put(out, gfds);
    return 0;
#else
    (void)domain, (void)type, (void)proto;
    return -EAFNOSUPPORT;
#endif
}

int64_t LinuxAbi::sys_bind_connect(bool is_connect, int gfd, uint64_t addr_va, uint32_t addrlen) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    if (addrlen > sizeof(sockaddr_storage)) return -EINVAL;
    const uint8_t* const src = guest_slice(addr_va, addrlen);
    if (!src) return -EFAULT;
    sockaddr_storage ss{};
    uint32_t hlen = 0;
    int err = 0;
    if (!translate_sockaddr(is_connect, src, addrlen, &ss, hlen, err)) return -err;
    return ret_errno(is_connect ? connect(hfd, reinterpret_cast<const sockaddr*>(&ss), hlen)
                                : bind(hfd, reinterpret_cast<const sockaddr*>(&ss), hlen));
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
        get(glen, lp);
        if (glen < slen && _sysroot.empty()) slen = glen;
    }
    const int nfd = accept4(hfd, addr_va ? reinterpret_cast<sockaddr*>(&ss) : nullptr, addr_va ? &slen : nullptr, translate_sock_flags(flags));
    if (nfd < 0) return ret_errno(nfd);
    if (addr_va && len_va) {
        uint32_t out_len = slen <= sizeof(ss) ? slen : static_cast<uint32_t>(sizeof(ss));
        untranslate_sockaddr(&ss, out_len);
        const uint32_t avail = out_len <= sizeof(ss) ? out_len : static_cast<uint32_t>(sizeof(ss));
        const uint32_t copy = avail < glen ? avail : glen;
        if (copy) {
            uint8_t* const dst = guest_slice(addr_va, copy);
            if (!dst) return close(nfd), -EFAULT;
            put_sockaddr(dst, &ss, copy);
        }
        uint8_t* const lp = guest_slice(len_va, 4);
        if (lp) put(lp, out_len);
    }
    return alloc_guest_fd(nfd);
}

int64_t LinuxAbi::sys_sendto(int gfd, uint64_t buf_va, uint64_t len, int flags, uint64_t addr_va, uint32_t addrlen) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const uint8_t* const src = len ? guest_slice(buf_va, len) : nullptr;
    if (len && !src) return -EFAULT;
    if (addr_va && addrlen) {
        if (addrlen > sizeof(sockaddr_storage)) return -EINVAL;
        const uint8_t* const ap = guest_slice(addr_va, addrlen);
        if (!ap) return -EFAULT;
        sockaddr_storage ss{};
        uint32_t hlen = 0;
        int err = 0;
        if (!translate_sockaddr(true, ap, addrlen, &ss, hlen, err)) return -err;
        return ret_errno(sendto(hfd, src, static_cast<size_t>(len), flags, reinterpret_cast<const sockaddr*>(&ss), hlen));
    }
    return ret_errno(send(hfd, src, static_cast<size_t>(len), flags));
}

int64_t LinuxAbi::sys_recvfrom(int gfd, uint64_t buf_va, uint64_t len, int flags, uint64_t addr_va, uint64_t len_va) {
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
        get(glen, lp);
    }
    const ssize_t r = addr_va ? recvfrom(hfd, dst, static_cast<size_t>(len), flags, reinterpret_cast<sockaddr*>(&ss), &slen)
                              : recv(hfd, dst, static_cast<size_t>(len), flags);
    if (r < 0) return ret_errno(r);
    if (addr_va && len_va) {
        uint32_t out_len = slen <= sizeof(ss) ? slen : static_cast<uint32_t>(sizeof(ss));
        untranslate_sockaddr(&ss, out_len);
        const uint32_t avail = out_len <= sizeof(ss) ? out_len : static_cast<uint32_t>(sizeof(ss));
        const uint32_t copy = avail < glen ? avail : glen;
        if (copy) {
            uint8_t* const adst = guest_slice(addr_va, copy);
            if (!adst) return -EFAULT;
            put_sockaddr(adst, &ss, copy);
        }
        uint8_t* const lp = guest_slice(len_va, 4);
        if (lp) put(lp, out_len);
    }
    return static_cast<int64_t>(r);
}

int64_t LinuxAbi::sys_sendmsg(int gfd, uint64_t msg_va, int flags) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    uint64_t name_va = 0, iov_va = 0, iovlen = 0, ctrl_va = 0, ctrllen = 0;
    uint32_t namelen = 0;
    if (_mode64) {
        GuestMsghdr64 gm{};
        const uint8_t* const p = guest_slice(msg_va, sizeof(gm));
        if (!p) return -EFAULT;
        get(gm, p);
        name_va = gm.msg_name, namelen = gm.msg_namelen;
        iov_va = gm.msg_iov, iovlen = gm.msg_iovlen;
        ctrl_va = gm.msg_control, ctrllen = gm.msg_controllen;
    } else {
        GuestMsghdr32 gm{};
        const uint8_t* const p = guest_slice(msg_va, sizeof(gm));
        if (!p) return -EFAULT;
        get(gm, p);
        name_va = gm.msg_name, namelen = gm.msg_namelen;
        iov_va = gm.msg_iov, iovlen = gm.msg_iovlen;
        ctrl_va = gm.msg_control, ctrllen = gm.msg_controllen;
    }
    if (iovlen > 1024u) return -EMSGSIZE;
    if (ctrllen > 4096u) return -EINVAL;
    if (ctrllen && (!ctrl_va || !guest_slice(ctrl_va, ctrllen))) return -EFAULT;

    iovec small[16]{};
    std::vector<iovec> big;
    iovec* iov = small;
    if (iovlen > 16u) {
        big.resize(static_cast<size_t>(iovlen));
        iov = big.data();
    }
    if (iovlen) {
        const uint64_t ent_size = _mode64 ? 16u : 8u;
        const uint8_t* const table = guest_slice(iov_va, iovlen * ent_size);
        if (!table) return -EFAULT;
        for (uint64_t i = 0; i < iovlen; ++i) {
            uint64_t base = 0, len = 0;
            if (_mode64) {
                uint64_t pair[2]{};
                get(pair, table + static_cast<size_t>(i) * 16u);
                base = pair[0], len = pair[1];
            } else {
                uint32_t pair[2]{};
                get(pair, table + static_cast<size_t>(i) * 8u);
                base = pair[0], len = pair[1];
            }
            uint8_t* ptr = nullptr;
            if (len) {
                ptr = guest_slice(base, len);
                if (!ptr) return -EFAULT;
            }
            iov[i] = {ptr, static_cast<size_t>(len)};
        }
    }

    msghdr hm{};
    sockaddr_storage ss{};
    if (namelen) {
        if (!name_va) return -EINVAL;
        if (namelen > sizeof(sockaddr_storage)) return -EINVAL;
        const uint8_t* const ap = guest_slice(name_va, namelen);
        if (!ap) return -EFAULT;
        uint32_t hlen = 0;
        int err = 0;
        if (!translate_sockaddr(true, ap, namelen, &ss, hlen, err)) return -err;
        hm.msg_name = &ss;
        hm.msg_namelen = hlen;
    }
    hm.msg_iov = iovlen ? iov : nullptr;
    hm.msg_iovlen = static_cast<decltype(hm.msg_iovlen)>(iovlen);
    return ret_errno(sendmsg(hfd, &hm, flags));
}

int64_t LinuxAbi::sys_recvmsg(int gfd, uint64_t msg_va, int flags) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    GuestMsghdr64 gm64{};
    GuestMsghdr32 gm32{};
    uint64_t name_va = 0, iov_va = 0, iovlen = 0, ctrl_va = 0, ctrllen = 0;
    uint32_t namelen = 0;
    if (_mode64) {
        const uint8_t* const p = guest_slice(msg_va, sizeof(gm64));
        if (!p) return -EFAULT;
        get(gm64, p);
        name_va = gm64.msg_name, namelen = gm64.msg_namelen;
        iov_va = gm64.msg_iov, iovlen = gm64.msg_iovlen;
        ctrl_va = gm64.msg_control, ctrllen = gm64.msg_controllen;
    } else {
        const uint8_t* const p = guest_slice(msg_va, sizeof(gm32));
        if (!p) return -EFAULT;
        get(gm32, p);
        name_va = gm32.msg_name, namelen = gm32.msg_namelen;
        iov_va = gm32.msg_iov, iovlen = gm32.msg_iovlen;
        ctrl_va = gm32.msg_control, ctrllen = gm32.msg_controllen;
    }
    if (iovlen > 1024u) return -EMSGSIZE;
    if (ctrllen && (!ctrl_va || !guest_slice(ctrl_va, ctrllen))) return -EFAULT;

    iovec small[16]{};
    std::vector<iovec> big;
    iovec* iov = small;
    if (iovlen > 16u) {
        big.resize(static_cast<size_t>(iovlen));
        iov = big.data();
    }
    if (iovlen) {
        const uint64_t ent_size = _mode64 ? 16u : 8u;
        const uint8_t* const table = guest_slice(iov_va, iovlen * ent_size);
        if (!table) return -EFAULT;
        for (uint64_t i = 0; i < iovlen; ++i) {
            uint64_t base = 0, len = 0;
            if (_mode64) {
                uint64_t pair[2]{};
                get(pair, table + static_cast<size_t>(i) * 16u);
                base = pair[0], len = pair[1];
            } else {
                uint32_t pair[2]{};
                get(pair, table + static_cast<size_t>(i) * 8u);
                base = pair[0], len = pair[1];
            }
            uint8_t* ptr = nullptr;
            if (len) {
                ptr = guest_slice(base, len);
                if (!ptr) return -EFAULT;
            }
            iov[i] = {ptr, static_cast<size_t>(len)};
        }
    }

    msghdr hm{};
    sockaddr_storage ss{};
    if (name_va && namelen) {
        hm.msg_name = &ss;
        hm.msg_namelen = sizeof(ss);
    }
    hm.msg_iov = iovlen ? iov : nullptr;
    hm.msg_iovlen = static_cast<decltype(hm.msg_iovlen)>(iovlen);
    const ssize_t r = recvmsg(hfd, &hm, flags);
    if (r < 0) return ret_errno(r);

    uint32_t out_namelen = namelen;
    if (name_va && namelen) {
        out_namelen = hm.msg_namelen <= sizeof(ss) ? hm.msg_namelen : static_cast<uint32_t>(sizeof(ss));
        untranslate_sockaddr(&ss, out_namelen);
        const uint32_t avail = out_namelen <= sizeof(ss) ? out_namelen : static_cast<uint32_t>(sizeof(ss));
        const uint32_t copy = avail < namelen ? avail : namelen;
        if (copy) {
            uint8_t* const adst = guest_slice(name_va, copy);
            if (!adst) return -EFAULT;
            put_sockaddr(adst, &ss, copy);
        }
    }
    if (_mode64) {
        if (name_va && namelen) gm64.msg_namelen = out_namelen;
        gm64.msg_controllen = 0;
        gm64.msg_flags = hm.msg_flags;
        uint8_t* const dst = guest_slice(msg_va, sizeof(gm64));
        if (!dst) return -EFAULT;
        put(dst, gm64);
    } else {
        if (name_va && namelen) gm32.msg_namelen = out_namelen;
        gm32.msg_controllen = 0;
        gm32.msg_flags = hm.msg_flags;
        uint8_t* const dst = guest_slice(msg_va, sizeof(gm32));
        if (!dst) return -EFAULT;
        put(dst, gm32);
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
    get(glen, lp_in);
    sockaddr_storage ss{};
    socklen_t slen = sizeof(ss);
    const int rc = peer ? getpeername(hfd, reinterpret_cast<sockaddr*>(&ss), &slen)
                        : getsockname(hfd, reinterpret_cast<sockaddr*>(&ss), &slen);
    if (rc < 0) return ret_errno(rc);
    uint32_t out_len = slen <= sizeof(ss) ? slen : static_cast<uint32_t>(sizeof(ss));
    untranslate_sockaddr(&ss, out_len);
    const uint32_t avail = out_len <= sizeof(ss) ? out_len : static_cast<uint32_t>(sizeof(ss));
    const uint32_t copy = avail < glen ? avail : glen;
    if (copy) {
        uint8_t* const dst = guest_slice(addr_va, copy);
        if (!dst) return -EFAULT;
        put_sockaddr(dst, &ss, copy);
    }
    uint8_t* const lp = guest_slice(len_va, 4);
    put(lp, out_len);
    return 0;
}

int64_t LinuxAbi::sys_setsockopt(int gfd, int level, int optname, uint64_t val_va, uint32_t optlen) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    if (optlen > 256u) return -EINVAL;
    const uint8_t* const src = optlen ? guest_slice(val_va, optlen) : nullptr;
    if (optlen && !src) return -EFAULT;
    uint8_t buf[256]{};
    if (optlen) memcpy(buf, src, optlen);
    order(buf, optlen, sockopt_fields(level, optlen));
    return ret_errno(setsockopt(hfd, level, optname, buf, optlen));
}

int64_t LinuxAbi::sys_getsockopt(int gfd, int level, int optname, uint64_t val_va, uint64_t len_va) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const uint8_t* const lp_in = guest_slice(len_va, 4);
    if (!lp_in) return -EFAULT;
    uint32_t glen = 0;
    get(glen, lp_in);
    if (glen > 256u) glen = 256u;
    uint8_t buf[256]{};
    socklen_t slen = glen;
    const int rc = getsockopt(hfd, level, optname, buf, &slen);
    if (rc < 0) return ret_errno(rc);
    const uint32_t copy = slen < glen ? slen : glen;
    if (copy) {
        uint8_t* const dst = guest_slice(val_va, copy);
        if (!dst) return -EFAULT;
        order(buf, copy, sockopt_fields(level, copy));
        memcpy(dst, buf, copy);
    }
    uint8_t* const lp = guest_slice(len_va, 4);
    const uint32_t out_len = slen;
    put(lp, out_len);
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
    get(events, src);
    get(data, src + (ev_size == 12u ? 4u : 8u));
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
    std::vector<int> gfds;
    std::vector<uint64_t> datas;
    std::vector<bool> ef_out;
    bool has_immediate = false;
    for (const auto& [gfd, e] : _epolls[idx].entries) {
        const int hfd = to_host_fd(gfd);
        if (hfd < 0) continue;
        short pev = 0;
        if (e.events & 1u) pev |= POLLIN;
        if (e.events & 4u) pev |= POLLOUT;
#ifdef POLLPRI
        if (e.events & 2u) pev |= POLLPRI;
#endif
        bool add_out = false;
        if ((e.events & 4u) != 0) {
            if (const auto it = _eventfd_map.find(gfd); it != _eventfd_map.end() && it->second < _eventfds.size() &&
                _eventfds[it->second].used && _eventfds[it->second].counter < ~uint64_t{0} - 1ull) {
                add_out = true;
                has_immediate = true;
            }
        }
        pfds.push_back({hfd, pev, 0});
        gfds.push_back(gfd);
        datas.push_back(e.data);
        ef_out.push_back(add_out);
    }
    const int64_t rc = poll_with_timers(pfds.empty() ? nullptr : pfds.data(), gfds.empty() ? nullptr : gfds.data(), pfds.size(), timeout, has_immediate);
    if (rc < 0) return rc;
    if (rc == 0 && !has_immediate) return 0;
    int out = 0;
    for (size_t i = 0; i < pfds.size() && out < maxevents; ++i) {
        short rev_p = pfds[i].revents;
        if (ef_out[i]) rev_p |= POLLOUT;
        if (!rev_p) continue;
        uint32_t rev = 0;
        if (rev_p & POLLIN) rev |= 1u;
#ifdef POLLPRI
        if (rev_p & POLLPRI) rev |= 2u;
#endif
        if (rev_p & POLLOUT) rev |= 4u;
#ifdef POLLERR
        if (rev_p & POLLERR) rev |= 8u;
#endif
        if (rev_p & POLLHUP) rev |= 16u;
        uint8_t* const slot = dst + static_cast<size_t>(out) * ev_size;
        memset(slot, 0, ev_size);
        put(slot, rev);
        put(slot + (ev_size == 12u ? 4u : 8u), datas[i]);
        ++out;
    }
    return out;
}

int64_t LinuxAbi::sys_eventfd2(uint32_t initval, uint32_t flags) {
    int p[2]{-1, -1};
    const int pflags = O_NONBLOCK | ((flags & 02000000u) ? O_CLOEXEC : 0);
    if (pipe2(p, pflags) < 0) return ret_errno(-1);
    size_t idx = 0;
    while (idx < _eventfds.size() && _eventfds[idx].used) ++idx;
    if (idx == _eventfds.size()) _eventfds.emplace_back();
    const int gfd = alloc_guest_fd(p[0]);
    if (gfd < 0) {
        close(p[1]);
        return gfd;
    }
    _eventfds[idx] = EventFdInst{true, p[1], static_cast<uint64_t>(initval), (flags & 1u) != 0, (flags & 00004000u) != 0, 1u};
    _eventfd_map[gfd] = idx;
    if (initval) {
        const uint8_t tok = 1;
        (void)write(p[1], &tok, 1);
    }
    return gfd;
}

int64_t LinuxAbi::eventfd_read(size_t idx, int hfd, uint64_t& val_out) {
    if (idx >= _eventfds.size() || !_eventfds[idx].used) return -EBADF;
    EventFdInst& ef = _eventfds[idx];
    if (ef.counter == 0) {
        if (ef.nonblock) return -EAGAIN;
        pollfd pfd{hfd, POLLIN, 0};
        const int rc = poll(&pfd, 1, -1);
        if (rc < 0) return ret_errno(rc);
        if (ef.counter == 0) return -EAGAIN;
    }
    const uint64_t val = ef.semaphore ? 1ull : ef.counter;
    ef.counter -= val;
    if (ef.counter == 0) {
        uint8_t drain[16];
        while (read(hfd, drain, sizeof(drain)) > 0) {}
    }
    val_out = val;
    return 8;
}

int64_t LinuxAbi::eventfd_write(size_t idx, uint64_t val) {
    if (idx >= _eventfds.size() || !_eventfds[idx].used) return -EBADF;
    EventFdInst& ef = _eventfds[idx];
    if (val == ~uint64_t{0}) return -EINVAL;
    if (val > (~uint64_t{0} - 1ull) - ef.counter) return -EAGAIN;
    const bool was_zero = ef.counter == 0;
    ef.counter += val;
    if (was_zero && ef.counter > 0 && ef.write_hfd >= 0) {
        const uint8_t tok = 1;
        (void)write(ef.write_hfd, &tok, 1);
    }
    return 8;
}

void LinuxAbi::timerfd_sync(size_t idx, int hfd) {
    if (idx >= _timerfds.size() || !_timerfds[idx].used) return;
    TimerFdInst& tf = _timerfds[idx];
    if (tf.deadline_ns != 0) {
        const uint64_t now = timerfd_now_ns(tf.clockid);
        if (now >= tf.deadline_ns) {
            if (tf.interval_ns > 0) {
                const uint64_t fires = 1ull + (now - tf.deadline_ns) / tf.interval_ns;
                tf.expirations = (tf.expirations > ~uint64_t{0} - fires) ? ~uint64_t{0} : (tf.expirations + fires);
                const uint64_t advance = fires > (~uint64_t{0} - tf.deadline_ns) / tf.interval_ns
                                             ? (~uint64_t{0} - tf.deadline_ns)
                                             : (fires * tf.interval_ns);
                tf.deadline_ns += advance;
            } else {
                tf.expirations += 1ull;
                tf.deadline_ns = 0;
            }
        }
    }
    if (tf.expirations > 0 && !tf.signaled) {
        if (tf.write_hfd >= 0) {
            const uint8_t tok = 1;
            (void)write(tf.write_hfd, &tok, 1);
            tf.signaled = true;
        }
    } else if (tf.expirations == 0 && tf.signaled) {
        uint8_t drain[16];
        while (read(hfd, drain, sizeof(drain)) > 0) {}
        tf.signaled = false;
    }
}

int64_t LinuxAbi::timerfd_read(size_t idx, int hfd, uint64_t& val_out) {
    if (idx >= _timerfds.size() || !_timerfds[idx].used) return -EBADF;
    TimerFdInst& tf = _timerfds[idx];
    timerfd_sync(idx, hfd);
    while (tf.expirations == 0) {
        if (tf.nonblock) return -EAGAIN;
        if (tf.deadline_ns == 0) {
            pollfd pfd{hfd, POLLIN, 0};
            const int rc = poll(&pfd, 1, -1);
            if (rc < 0) return ret_errno(rc);
            timerfd_sync(idx, hfd);
            if (tf.expirations == 0) return -EAGAIN;
            break;
        }
        const uint64_t now = timerfd_now_ns(tf.clockid);
        if (now < tf.deadline_ns) {
            const uint64_t rem = tf.deadline_ns - now;
            timespec req{static_cast<time_t>(rem / 1'000'000'000ull), static_cast<long>(rem % 1'000'000'000ull)};
            if (nanosleep(&req, nullptr) < 0) return ret_errno(-1);
        }
        timerfd_sync(idx, hfd);
    }
    val_out = tf.expirations;
    tf.expirations = 0;
    uint8_t drain[16];
    while (read(hfd, drain, sizeof(drain)) > 0) {}
    tf.signaled = false;
    return 8;
}

int64_t LinuxAbi::sys_timerfd_create(int clockid, uint32_t flags) {
    if (clockid != 0 && clockid != 1 && clockid != 7 && clockid != 8 && clockid != 9) return -EINVAL;
    if ((flags & ~(00004000u | 02000000u)) != 0) return -EINVAL;
    int p[2]{-1, -1};
    const int pflags = O_NONBLOCK | ((flags & 02000000u) ? O_CLOEXEC : 0);
    if (pipe2(p, pflags) < 0) return ret_errno(-1);
    size_t idx = 0;
    while (idx < _timerfds.size() && _timerfds[idx].used) ++idx;
    if (idx == _timerfds.size()) _timerfds.emplace_back();
    const int gfd = alloc_guest_fd(p[0]);
    if (gfd < 0) {
        close(p[1]);
        return gfd;
    }
    _timerfds[idx] = TimerFdInst{true, p[1], clockid, 0, 0, 0, (flags & 00004000u) != 0, false, 1u};
    _timerfd_map[gfd] = idx;
    return gfd;
}

int64_t LinuxAbi::sys_timerfd_gettime(int gfd, uint64_t cur_va, bool time64) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const auto it = _timerfd_map.find(gfd);
    if (it == _timerfd_map.end() || it->second >= _timerfds.size() || !_timerfds[it->second].used) return -EINVAL;
    if (!cur_va) return -EFAULT;
    timerfd_sync(it->second, hfd);
    const TimerFdInst& tf = _timerfds[it->second];
    uint64_t rem_ns = 0;
    if (tf.deadline_ns != 0) {
        const uint64_t now = timerfd_now_ns(tf.clockid);
        rem_ns = tf.deadline_ns > now ? (tf.deadline_ns - now) : 0;
    }
    if (time64) {
        int64_t out[4] = {
            static_cast<int64_t>(tf.interval_ns / 1'000'000'000ull),
            static_cast<int64_t>(tf.interval_ns % 1'000'000'000ull),
            static_cast<int64_t>(rem_ns / 1'000'000'000ull),
            static_cast<int64_t>(rem_ns % 1'000'000'000ull),
        };
        uint8_t* const dst = guest_slice(cur_va, sizeof(out));
        if (!dst) return -EFAULT;
        put(dst, out);
    } else {
        int32_t out[4] = {
            static_cast<int32_t>(tf.interval_ns / 1'000'000'000ull),
            static_cast<int32_t>(tf.interval_ns % 1'000'000'000ull),
            static_cast<int32_t>(rem_ns / 1'000'000'000ull),
            static_cast<int32_t>(rem_ns % 1'000'000'000ull),
        };
        uint8_t* const dst = guest_slice(cur_va, sizeof(out));
        if (!dst) return -EFAULT;
        put(dst, out);
    }
    return 0;
}

int64_t LinuxAbi::sys_timerfd_settime(int gfd, int flags, uint64_t new_va, uint64_t old_va, bool time64) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const auto it = _timerfd_map.find(gfd);
    if (it == _timerfd_map.end() || it->second >= _timerfds.size() || !_timerfds[it->second].used) return -EINVAL;
    if ((flags & ~3) != 0) return -EINVAL;
    if (!new_va) return -EFAULT;
    int64_t v[4]{};
    if (time64) {
        const uint8_t* const p = guest_slice(new_va, sizeof(v));
        if (!p) return -EFAULT;
        get(v, p);
    } else {
        int32_t v32[4]{};
        const uint8_t* const p = guest_slice(new_va, sizeof(v32));
        if (!p) return -EFAULT;
        get(v32, p);
        for (int i = 0; i < 4; ++i) v[i] = v32[i];
    }
    if (v[0] < 0 || v[1] < 0 || v[1] >= 1'000'000'000 || v[2] < 0 || v[3] < 0 || v[3] >= 1'000'000'000) return -EINVAL;
    if (old_va) {
        const int64_t grc = sys_timerfd_gettime(gfd, old_va, time64);
        if (grc < 0) return grc;
    }
    TimerFdInst& tf = _timerfds[it->second];
    tf.expirations = 0;
    if (tf.signaled) {
        uint8_t drain[16];
        while (read(hfd, drain, sizeof(drain)) > 0) {}
        tf.signaled = false;
    }
    auto to_ns = [](int64_t s, int64_t ns) -> uint64_t {
        if (s > 18'000'000'000ll) return ~uint64_t{0} - 1'000'000'000ull;
        return static_cast<uint64_t>(s) * 1'000'000'000ull + static_cast<uint64_t>(ns);
    };
    tf.interval_ns = to_ns(v[0], v[1]);
    if (v[2] == 0 && v[3] == 0) {
        tf.deadline_ns = 0;
    } else {
        const uint64_t val_ns = to_ns(v[2], v[3]);
        if ((flags & 1) != 0) { // TFD_TIMER_ABSTIME
            tf.deadline_ns = val_ns;
        } else {
            const uint64_t now = timerfd_now_ns(tf.clockid);
            tf.deadline_ns = (val_ns > ~uint64_t{0} - now) ? ~uint64_t{0} : (now + val_ns);
        }
    }
    timerfd_sync(it->second, hfd);
    return 0;
}

int64_t LinuxAbi::sys_rt_sigaction(int sig, uint64_t act_va, uint64_t oldact_va, uint64_t sigsetsize) {
    if (sig < 1 || sig > 64 || sigsetsize != 8u) return -EINVAL;
    if (act_va && (sig == 9 || sig == 19)) return -EINVAL; // SIGKILL / SIGSTOP cannot be caught or ignored
    const bool has_restorer = _arch != LinuxArch::kRiscv64;
    const size_t sa_sz = !_mode64 ? 20u : (has_restorer ? 32u : 24u);
    SigAction next{};
    if (act_va) {
        const uint8_t* const src = guest_slice(act_va, sa_sz);
        if (!src) return -EFAULT;
        if (!_mode64) {
            uint32_t h = 0, fl = 0, rst = 0;
            uint64_t m = 0;
            get(h, src);
            get(fl, src + 4);
            get(rst, src + 8);
            get(m, src + 12);
            next = {h, fl, rst, m};
        } else if (has_restorer) {
            uint64_t q[4]{};
            get(q, src);
            next = {q[0], q[1], q[2], q[3]};
        } else {
            uint64_t q[3]{};
            get(q, src);
            next = {q[0], q[1], 0, q[2]};
        }
        next.mask &= ~((1ull << 8) | (1ull << 18));
    }
    const SigAction prev = _sigactions[sig - 1];
    if (oldact_va) {
        uint8_t* const dst = guest_slice(oldact_va, sa_sz);
        if (!dst) return -EFAULT;
        if (!_mode64) {
            const uint32_t h = static_cast<uint32_t>(prev.handler);
            const uint32_t fl = static_cast<uint32_t>(prev.flags);
            const uint32_t rst = static_cast<uint32_t>(prev.restorer);
            put(dst, h);
            put(dst + 4, fl);
            put(dst + 8, rst);
            put(dst + 12, prev.mask);
        } else if (has_restorer) {
            const uint64_t q[4] = {prev.handler, prev.flags, prev.restorer, prev.mask};
            put(dst, q);
        } else {
            const uint64_t q[3] = {prev.handler, prev.flags, prev.mask};
            put(dst, q);
        }
    }
    if (act_va) _sigactions[sig - 1] = next;
    return 0;
}

int64_t LinuxAbi::sys_rt_sigprocmask(int how, uint64_t set_va, uint64_t oldset_va, uint64_t sigsetsize) {
    if (sigsetsize != 8u) return -EINVAL;
    uint64_t new_set = 0;
    if (set_va) {
        if (how != 0 && how != 1 && how != 2) return -EINVAL;
        const uint8_t* const src = guest_slice(set_va, 8);
        if (!src) return -EFAULT;
        get(new_set, src);
    }
    const uint64_t prev = _sigmask;
    if (oldset_va) {
        uint8_t* const dst = guest_slice(oldset_va, 8);
        if (!dst) return -EFAULT;
        put(dst, prev);
    }
    if (set_va) {
        if (how == 0) _sigmask |= new_set;       // SIG_BLOCK
        else if (how == 1) _sigmask &= ~new_set; // SIG_UNBLOCK
        else _sigmask = new_set;                 // SIG_SETMASK
        _sigmask &= ~((1ull << 8) | (1ull << 18)); // SIGKILL / SIGSTOP cannot be blocked
    }
    return 0;
}

int64_t LinuxAbi::sys_kill(int pid, int sig) {
    if (sig < 0 || sig > 64) return -EINVAL;
    const int self = static_cast<int>(getpid());
    if (pid != 0 && pid != -1 && pid != self && pid != -self) return -ESRCH;
    if (sig == 0) return 0;
    if (sig == 9) {
        _exit_code = 128 + sig;
        _stopped = true;
        return 0;
    }
    const uint64_t bit = 1ull << static_cast<unsigned>(sig - 1);
    if ((_sigmask & bit) != 0) return 0;
    const uint64_t handler = _sigactions[sig - 1].handler;
    if (handler == 1u) return 0; // SIG_IGN
    if (sig == 1 || sig == 2 || sig == 3 || sig == 4 || sig == 5 || sig == 6 || sig == 7 || sig == 8 ||
        sig == 11 || sig == 13 || sig == 14 || sig == 15) {
        if (handler == 0u || sig == 6 || sig == 11 || sig == 15) {
            _exit_code = 128 + sig;
            _stopped = true;
        }
    }
    return 0;
}

int64_t LinuxAbi::sys_tgkill(int tgid, int tid, int sig) {
    if (tgid <= 0 || tid <= 0 || sig < 0 || sig > 64) return -EINVAL;
    const int self = static_cast<int>(getpid());
    if (tgid != self || tid != self) return -ESRCH;
    return sys_kill(self, sig);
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

void LinuxAbi::claim_free_map_overlap(uint64_t start, uint64_t end) {
    for (size_t i = 0; i < _free_maps.size();) {
        const uint64_t a = _free_maps[i].first, b = _free_maps[i].second;
        if (b <= start || a >= end) {
            ++i;
            continue;
        }
        if (a < start && b > end) {
            _free_maps[i] = {a, start};
            _free_maps.insert(_free_maps.begin() + static_cast<ptrdiff_t>(i + 1), {end, b});
            i += 2;
        } else if (a < start) {
            _free_maps[i].second = start;
            ++i;
        } else if (b > end) {
            _free_maps[i].first = end;
            ++i;
        } else {
            _free_maps.erase(_free_maps.begin() + static_cast<ptrdiff_t>(i));
        }
    }
}

bool LinuxAbi::load_elf_fd(int fd, uint64_t base_hint, LoadedElf& out) {
    if (fd < 0) return false;
    struct stat st{};
    if (fstat(fd, &st) < 0 || st.st_size < 16) return false;
    const uint64_t file_size = static_cast<uint64_t>(st.st_size);
    out = LoadedElf{};
    uint8_t ident[16]{};
    if (!read_all(fd, ident, sizeof(ident), 0) || ident[0] != 0x7F || ident[1] != 'E' || ident[2] != 'L' || ident[3] != 'F') return false;
    const bool elf64 = ident[4] == kElfClass64;
    if (elf64 != _mode64) return false;
    const auto read_struct = [&](auto& v, uint64_t at) {
        uint8_t raw[sizeof(v)];
        if (!read_all(fd, raw, sizeof(raw), static_cast<off_t>(at))) return false;
        get(v, raw);
        return true;
    };
    const uint16_t want_mach = elf_machine_for(_arch);
    uint16_t type = 0, phnum = 0, phent = 0;
    uint32_t eflags = 0;
    uint64_t phoff = 0, entry = 0;
    if (elf64) {
        Elf64Ehdr eh{};
        if (file_size < sizeof(eh) || !read_struct(eh, 0) || eh.machine != want_mach) return false;
        type = eh.type, phnum = eh.phnum, phent = eh.phentsize, phoff = eh.phoff, entry = eh.entry, eflags = eh.flags;
        if (phent < sizeof(Elf64Phdr)) return false;
    } else {
        Elf32Ehdr eh{};
        if (file_size < sizeof(eh) || !read_struct(eh, 0) || eh.machine != want_mach) return false;
        type = eh.type, phnum = eh.phnum, phent = eh.phentsize, phoff = eh.phoff, entry = eh.entry, eflags = eh.flags;
        if (phent < sizeof(Elf32Phdr)) return false;
    }
    if (phnum == 0 || phnum > 1024u || phoff > file_size || uint64_t{phnum} * phent > file_size - phoff) return false;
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
            if (!read_struct(ph, phoff + uint64_t{i} * phent)) return false;
            s = {ph.type, ph.flags, ph.offset, ph.vaddr, ph.filesz, ph.memsz};
        } else {
            Elf32Phdr ph{};
            if (!read_struct(ph, phoff + uint64_t{i} * phent)) return false;
            s = {ph.type, ph.flags, ph.offset, ph.vaddr, ph.filesz, ph.memsz};
        }
        segs.push_back(s);
        if (s.type == kPtLoad && s.memsz) {
            if (s.filesz > s.memsz || s.vaddr > ~uint64_t{0} - s.memsz) return false;
            if (s.off > file_size || s.filesz > file_size - s.off) return false;
            if (s.vaddr < min_va) min_va = s.vaddr;
            if (s.vaddr + s.memsz > max_va) max_va = s.vaddr + s.memsz;
        }
        if (s.type == kPtInterp && s.filesz > 1 && s.filesz < 4096) {
            if (s.off > file_size || s.filesz > file_size - s.off) return false;
            out.interp.resize(static_cast<size_t>(s.filesz));
            if (!read_all(fd, out.interp.data(), static_cast<size_t>(s.filesz), static_cast<off_t>(s.off))) return false;
            while (!out.interp.empty() && out.interp.back() == '\0') out.interp.pop_back();
        }
    }
    if (min_va >= max_va) return false;
    uint64_t max_up = 0;
    if (!page_up_checked(max_va, max_up)) return false;
    uint64_t bias = 0;
    if (type == kEtDyn) {
        const uint64_t min_down = page_down(min_va);
        if (base_hint < min_down) return false;
        bias = base_hint - min_down;
    }
    if (bias > _arena_size || max_up > _arena_size - bias || entry > _arena_size - bias) return false;
    uint64_t phdr_va = 0;
    for (const Seg& s : segs) {
        if (s.type == kPtPhdr) phdr_va = bias + s.vaddr;
        if (s.type != kPtLoad || !s.memsz) continue;
        const uint64_t dst_va = bias + s.vaddr;
        uint8_t* const dst = guest_slice(dst_va, s.memsz);
        if (!dst) return false;
        if (s.filesz && !read_all(fd, dst, static_cast<size_t>(s.filesz), static_cast<off_t>(s.off))) return false;
        if (s.memsz > s.filesz) memset(dst + static_cast<size_t>(s.filesz), 0, static_cast<size_t>(s.memsz - s.filesz));
        if (s.flags & kPfExec) {
            uint64_t seg_end = 0;
            if (page_up_checked(dst_va + s.memsz, seg_end)) note_exec_map(page_down(dst_va), seg_end);
        }
        if (!phdr_va && phoff >= s.off && phoff < s.off + s.filesz) phdr_va = dst_va + (phoff - s.off);
    }
    out.entry = bias + entry, out.phdr = phdr_va, out.load_bias = bias;
    out.min_va = bias + page_down(min_va), out.max_va = bias + max_up;
    out.elf_flags = eflags, out.phent = phent, out.phnum = phnum;
    return true;
}

bool LinuxAbi::load_elf(const char* path, uint64_t base_hint, LoadedElf& out) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open %s\n", path), false;
    const bool ok = load_elf_fd(fd, base_hint, out);
    close(fd);
    return ok;
}

bool LinuxAbi::load(LinuxArch arch, const char* path, int argc, char* const* argv, char* const* envp,
                    uint8_t* arena_base, uint64_t arena_size, uint64_t reserved_top, uint64_t& entry_out, uint64_t& sp_out) {
    _arch = arch;
    _mode64 = arch != LinuxArch::kI386;
    _swap = abi::is_big_endian() && arch != LinuxArch::kPpc64;
    if (path[0] == '/') _exe_path = path;
    else {
        char cwd[512];
        _exe_path = getcwd(cwd, sizeof(cwd)) ? (std::string(cwd) + "/" + path) : (std::string("/") + path);
    }
    _stopped = false;
    _exit_code = 0;
    clear_shared_maps(false);
    for (auto& sa : _sigactions) sa = SigAction{};
    _sigmask = 0;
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
        uint64_t ihint = _arena_size >= (256ull << 20) ? 0x10000000ull : 0x02000000ull;
        if (main_elf.max_va > ihint) ihint = (main_elf.max_va + (16ull << 20) + 0xFFFull) & ~0xFFFull;
        bool loaded_interp = false;
        if (!_sysroot.empty()) {
            ResolvedSysroot res;
            int err = 0;
            if (resolve_sysroot(AT_FDCWD, main_elf.interp.c_str(), true, res, err) && !res.leaf.empty()) {
                const int ifd = openat(res.parent_fd, res.leaf.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
                if (ifd >= 0) {
                    loaded_interp = load_elf_fd(ifd, ihint, interp_elf);
                    close(ifd);
                }
            }
        } else {
            loaded_interp = load_elf(main_elf.interp.c_str(), ihint, interp_elf);
        }
        if (!loaded_interp) {
            fprintf(stderr, "vrtl: failed to load ELF interpreter %s (set VRTL_SYSROOT or --sysroot)\n", main_elf.interp.c_str());
            return false;
        }
        if (interp_elf.min_va < main_elf.max_va && main_elf.min_va < interp_elf.max_va) {
            fprintf(stderr, "vrtl: ELF interpreter overlaps main binary\n");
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
        get(opd, opd_p);
        entry = opd[0], _ppc_toc = opd[1];
    }

    constexpr uint64_t kStackSize = 8ull << 20;
    _brk_start = _brk_cur = main_elf.max_va;
    const uint64_t stk_size = _arena_size >= (64ull << 20) ? kStackSize : (_arena_size / 8u & ~(kPage - 1u));
    const uint64_t stack_top = _arena_size - kPage;
    if (stack_top <= stk_size + kPage) return false;
    _mmap_top = _mmap_hi = _mmap_touched = page_down(stack_top - stk_size - kPage);
    _brk_limit = _mmap_top > (16ull << 20) ? _mmap_top - (16ull << 20) : _mmap_top;
    if (interp_elf.min_va > _brk_start && interp_elf.min_va < _brk_limit) _brk_limit = page_down(interp_elf.min_va);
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
        if (_mode64) put(dst, v);
        else put(dst, static_cast<uint32_t>(v));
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

int64_t LinuxAbi::flush_shared_maps(uint64_t start, uint64_t end, bool do_fsync) {
    if (end <= start) return 0;
    for (const SharedMap& m : _shared_maps) {
        if (m.hfd < 0 || !m.writable) continue;
        const uint64_t lo = start > m.start ? start : m.start;
        const uint64_t hi_lim = m.map_end < m.end ? m.map_end : m.end;
        const uint64_t hi = end < hi_lim ? end : hi_lim;
        if (lo >= hi) continue;
        struct stat st{};
        if (fstat(m.hfd, &st) < 0) return ret_errno(-1);
        if (st.st_size <= 0) continue;
        const uint64_t fsize = static_cast<uint64_t>(st.st_size);
        const uint64_t off = m.file_off + (lo - m.start);
        if (off >= fsize) continue;
        const uint64_t avail = fsize - off;
        const uint64_t n = (hi - lo) < avail ? (hi - lo) : avail;
        const uint8_t* const src = guest_slice(lo, n);
        if (!src) continue;
        if (!write_all(m.hfd, src, static_cast<size_t>(n), static_cast<off_t>(off))) return ret_errno(-1);
        if (do_fsync && fsync(m.hfd) < 0) return ret_errno(-1);
    }
    return 0;
}

void LinuxAbi::unmap_shared_overlap(uint64_t start, uint64_t end) {
    if (_shared_maps.empty() || end <= start) return;
    (void)flush_shared_maps(start, end, false);
    for (size_t i = 0; i < _shared_maps.size();) {
        SharedMap& m = _shared_maps[i];
        if (m.end <= start || m.start >= end) {
            ++i;
            continue;
        }
        if (m.start < start && m.end > end) {
            SharedMap right = m;
            right.start = end;
            right.file_off = m.file_off + (end - m.start);
            right.hfd = m.hfd >= 0 ? dup_cloexec(m.hfd) : -1;
            m.end = start;
            if (m.map_end > start) m.map_end = start;
            if (right.hfd >= 0) _shared_maps.push_back(right);
            ++i;
        } else if (m.start < start) {
            m.end = start;
            if (m.map_end > start) m.map_end = start;
            ++i;
        } else if (m.end > end) {
            m.file_off += (end - m.start);
            m.start = end;
            if (m.map_end < end) m.map_end = end;
            ++i;
        } else {
            if (m.hfd >= 0) close(m.hfd);
            _shared_maps.erase(_shared_maps.begin() + static_cast<ptrdiff_t>(i));
        }
    }
}

void LinuxAbi::clear_shared_maps(bool flush) {
    if (flush && !_shared_maps.empty()) (void)flush_shared_maps(0, _arena_size, false);
    for (SharedMap& m : _shared_maps)
        if (m.hfd >= 0) close(m.hfd), m.hfd = -1;
    _shared_maps.clear();
}

int64_t LinuxAbi::sys_mmap(uint64_t addr, uint64_t len, int prot, int flags, int fd, uint64_t off) {
    if (!len) return -EINVAL;
    uint64_t span = 0;
    if (!page_up_checked(len, span) || span > _arena_size) return -ENOMEM;
    const bool anon = (flags & kLinuxMapAnon) != 0, fixed = (flags & kLinuxMapFixed) != 0;
    const bool shared = !anon && (flags & kLinuxMapShared) != 0;
    int hfd = -1;
    int sh_fd = -1;
    bool fd_writable = false;
    if (!anon) {
        if ((off & (kPage - 1u)) != 0 || off > static_cast<uint64_t>(INT64_MAX) - len) return -EINVAL;
        hfd = to_host_fd(fd);
        if (hfd < 0) return -EBADF;
        struct stat st{};
        if (fstat(hfd, &st) != 0) return ret_errno(-1);
        if (!S_ISREG(st.st_mode)) return -ENODEV;
        const int fl = fcntl(hfd, F_GETFL);
        if (fl < 0) return ret_errno(-1);
        const int acc = fl & O_ACCMODE;
        if (acc == O_WRONLY) return -EACCES;
        fd_writable = (acc == O_RDWR);
        if (shared) {
            if ((prot & 2) && !fd_writable) return -EACCES;
            constexpr size_t kMaxSharedMaps = 256u;
            if (_shared_maps.size() >= kMaxSharedMaps) return -ENOMEM;
            sh_fd = dup_cloexec(hfd);
            if (sh_fd < 0) return ret_errno(sh_fd);
        }
    }
    uint64_t va = 0;
    bool fresh_zero = false;
    if (fixed) {
        if (!_mode64) addr &= 0xFFFFFFFFu;
        if (!addr) {
            if (sh_fd >= 0) close(sh_fd);
            return -EPERM;
        }
        if (addr & (kPage - 1u)) {
            if (sh_fd >= 0) close(sh_fd);
            return -EINVAL;
        }
        va = addr;
        if (va > _arena_size || span > _arena_size - va) {
            if (sh_fd >= 0) close(sh_fd);
            return -ENOMEM;
        }
        if (va < _mmap_touched) _mmap_touched = va;
        unmap_shared_overlap(va, va + span);
        claim_free_map_overlap(va, va + span);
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
            if (span >= _mmap_top || _mmap_top - span <= _brk_cur + kPage) {
                if (sh_fd >= 0) close(sh_fd);
                return -ENOMEM;
            }
            _mmap_top = page_down(_mmap_top - span);
            va = _mmap_top;
            if (_arena_mmap && va + span <= _mmap_touched) {
                _mmap_touched = va;
                fresh_zero = true;
            }
        }
    }
    uint8_t* const dst = guest_slice(va, span);
    if (!dst) {
        if (sh_fd >= 0) close(sh_fd);
        return -ENOMEM;
    }
    if (!fresh_zero) memset(dst, 0, static_cast<size_t>(span));
    if (!anon) {
        size_t done = 0;
        while (done < len) {
            const ssize_t r = pread(hfd, dst + done, static_cast<size_t>(len - done), static_cast<off_t>(off + done));
            if (r < 0) {
                if (errno == EINTR) continue;
                const int64_t err = ret_errno(-1);
                if (sh_fd >= 0) close(sh_fd);
                return err;
            }
            if (r == 0) break;
            done += static_cast<size_t>(r);
        }
    }
    if (sh_fd >= 0) _shared_maps.push_back(SharedMap{va, va + span, va + len, off, sh_fd, (prot & 2) != 0, fd_writable});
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
    if (addr & (kPage - 1u)) return -EINVAL;
    uint64_t end = 0;
    const uint64_t start = page_down(addr);
    if (addr > ~uint64_t{0} - len || !page_up_checked(addr + len, end) || start >= _arena_size || end > _arena_size) return -EINVAL;
    unmap_shared_overlap(start, end);
    if (unmap_exec_overlap(start, end)) _code_dirty = true, _dirty_exec.push_back({start, end});
#if defined(__linux__) && defined(MADV_DONTNEED)
    if (_arena_mmap && start >= kPage && end <= _mmap_hi) { // whole pages of the host, which may be larger
        static const uint64_t page = static_cast<uint64_t>(sysconf(_SC_PAGESIZE));
        const uint64_t from = (start + page - 1u) & ~(page - 1u), to = end & ~(page - 1u);
        if (from < to) (void)madvise(_host_base + static_cast<uintptr_t>(from), static_cast<size_t>(to - from), MADV_DONTNEED);
    }
#endif
    if (start >= _mmap_top && end <= _mmap_hi && start < end) {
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

int64_t LinuxAbi::sys_msync(uint64_t addr, uint64_t len, int flags) {
    if (!_mode64) addr &= 0xFFFFFFFFu;
    if ((addr & (kPage - 1u)) != 0) return -EINVAL;
    if ((flags & ~7) != 0 || (flags & 5) == 5) return -EINVAL;
    if (!len) return 0;
    uint64_t end = 0;
    if (addr > ~uint64_t{0} - len || !page_up_checked(addr + len, end) || addr >= _arena_size || end > _arena_size) return -ENOMEM;
    return flush_shared_maps(addr, end, (flags & 4) != 0);
}

int64_t LinuxAbi::sys_mprotect(uint64_t addr, uint64_t len, int prot) {
    if (!_mode64) addr &= 0xFFFFFFFFu;
    if (addr & (kPage - 1u)) return -EINVAL;
    if (!len) return 0;
    uint64_t end = 0;
    const uint64_t start = page_down(addr);
    if (addr > ~uint64_t{0} - len || !page_up_checked(addr + len, end) || end > _arena_size) return -ENOMEM;
    if (prot & 2) {
        for (const SharedMap& m : _shared_maps)
            if (m.end > start && m.start < end && !m.fd_writable) return -EACCES;
        for (SharedMap& m : _shared_maps)
            if (m.end > start && m.start < end) m.writable = true;
    }
    if (prot & 4) {
        note_exec_map(start, end);
        _code_dirty = true;
        _dirty_exec.push_back({start, end});
    }
    return 0;
}

int64_t LinuxAbi::sys_mremap(uint64_t old_addr, uint64_t old_len, uint64_t new_len, uint64_t flags, uint64_t new_addr) {
    if (!new_len) return -EINVAL;
    if (!_mode64) old_addr &= 0xFFFFFFFFu;
    if (old_addr & (kPage - 1u)) return -EINVAL;
    uint64_t old_span = 0, new_span = 0;
    if (!page_up_checked(old_len, old_span) || !page_up_checked(new_len, new_span)) return -ENOMEM;
    if (new_span <= old_span && !(flags & 2u)) {
        if (new_span < old_span) (void)sys_munmap(old_addr + new_span, old_span - new_span);
        return static_cast<int64_t>(old_addr);
    }
    if (!(flags & 1u)) return -ENOMEM;
    const uint64_t copy_len = old_len < new_len ? old_len : new_len;
    const uint8_t* const src = guest_slice(old_addr, copy_len);
    if (!src) return -EFAULT;
    if (flags & 2u) {
        const uint64_t na = _mode64 ? new_addr : static_cast<uint32_t>(new_addr);
        if ((na & (kPage - 1u)) || old_addr > _arena_size || old_span > _arena_size - old_addr ||
            na > _arena_size || new_span > _arena_size - na ||
            (na < old_addr + old_span && old_addr < na + new_span)) return -EINVAL;
    }
    int prot = 3;
    for (const auto& ex : _exec_maps) {
        if (ex.second > old_addr && ex.first < old_addr + old_span) { prot |= 4; break; }
    }
    const int64_t dst_va = sys_mmap((flags & 2u) ? new_addr : 0, new_len, prot, kLinuxMapAnon | ((flags & 2u) ? kLinuxMapFixed : 0), -1, 0);
    if (dst_va < 0) return dst_va;
    uint8_t* const dst = guest_slice(static_cast<uint64_t>(dst_va), copy_len);
    if (!dst) return -EFAULT;
    memcpy(dst, src, static_cast<size_t>(copy_len));
    (void)sys_munmap(old_addr, old_len);
    return dst_va;
}

int64_t LinuxAbi::sys_ioctl(int fd, uint32_t cmd, uint64_t arg) {
    const int hfd = to_host_fd(fd);
    if (hfd < 0) return -EBADF;
    if (cmd == 0x5401u || cmd == 0x402C7413u) { // TCGETS (x86/generic + PowerPC)
        if (!isatty(hfd)) return -ENOTTY;
        if (arg) {
            if (cmd == 0x402C7413u) { // PowerPC 44-byte struct termios
                uint8_t* const dst = guest_slice(arg, sizeof(LinuxTermiosPpc));
                if (!dst) return -EFAULT;
                LinuxTermiosPpc t{};
                t.c_iflag = 0x0300u; // ICRNL | IXON
                t.c_oflag = 0x0003u; // OPOST | ONLCR
                t.c_cflag = 0x0B0Fu; // CS8 | CREAD | B38400
                t.c_lflag = 0x058Eu; // ISIG | ICANON | ECHO | ECHOE | ECHOK | IEXTEN
                t.c_cc[0] = 3;       // VINTR (^C)
                t.c_cc[1] = 28;      // VQUIT (^\)
                t.c_cc[2] = 127;     // VERASE (DEL)
                t.c_cc[3] = 21;      // VKILL (^U)
                t.c_cc[4] = 4;       // VEOF (^D)
                t.c_cc[5] = 1;       // VMIN
                t.c_cc[7] = 0;       // VTIME
                t.c_cc[10] = 23;     // VWERASE (^W)
                t.c_cc[11] = 18;     // VREPRINT (^R)
                t.c_cc[12] = 26;     // VSUSP (^Z)
                t.c_cc[13] = 17;     // VSTART (^Q)
                t.c_cc[14] = 19;     // VSTOP (^S)
                t.c_cc[15] = 22;     // VLNEXT (^V)
                t.c_cc[16] = 15;     // VDISCARD (^O)
                t.c_ispeed = 38400u;
                t.c_ospeed = 38400u;
                put(dst, t);
            } else { // x86/generic 36-byte struct termios
                uint8_t* const dst = guest_slice(arg, sizeof(LinuxTermiosGeneric));
                if (!dst) return -EFAULT;
                LinuxTermiosGeneric t{};
                t.c_iflag = 0x0500u; // ICRNL | IXON
                t.c_oflag = 0x0005u; // OPOST | ONLCR
                t.c_cflag = 0x00BFu; // CS8 | CREAD | B38400
                t.c_lflag = 0x8A3Bu; // ISIG | ICANON | ECHO | ECHOE | ECHOK | ECHOCTL | ECHOKE | IEXTEN
                t.c_cc[0] = 3;       // VINTR (^C)
                t.c_cc[1] = 28;      // VQUIT (^\)
                t.c_cc[2] = 127;     // VERASE (DEL)
                t.c_cc[3] = 21;      // VKILL (^U)
                t.c_cc[4] = 4;       // VEOF (^D)
                t.c_cc[5] = 0;       // VTIME
                t.c_cc[6] = 1;       // VMIN
                t.c_cc[8] = 17;      // VSTART (^Q)
                t.c_cc[9] = 19;      // VSTOP (^S)
                t.c_cc[10] = 26;     // VSUSP (^Z)
                t.c_cc[12] = 18;     // VREPRINT (^R)
                t.c_cc[13] = 15;     // VDISCARD (^O)
                t.c_cc[14] = 23;     // VWERASE (^W)
                t.c_cc[15] = 22;     // VLNEXT (^V)
                put(dst, t);
            }
        }
        return 0;
    }
    if (cmd == 0x5413u || cmd == 0x40087468u) { // TIOCGWINSZ (x86/generic + PowerPC)
        winsize ws{25, 80, 0, 0};
        if (ioctl(hfd, TIOCGWINSZ, &ws) < 0) return -ENOTTY;
        if (arg) {
            uint8_t* const dst = guest_slice(arg, sizeof(ws));
            if (!dst) return -EFAULT;
            put(dst, ws, "2");
        }
        return 0;
    }
    if (cmd == 0x5421u || cmd == 0x8004667Eu) { // FIONBIO (x86/generic + PowerPC)
        const uint8_t* const src = guest_slice(arg, 4);
        if (!src) return -EFAULT;
        int32_t nb = 0;
        get(nb, src);
        if (const auto it = _eventfd_map.find(fd); it != _eventfd_map.end() && it->second < _eventfds.size()) {
            _eventfds[it->second].nonblock = nb != 0;
            return 0;
        }
        if (const auto it = _timerfd_map.find(fd); it != _timerfd_map.end() && it->second < _timerfds.size()) {
            _timerfds[it->second].nonblock = nb != 0;
            return 0;
        }
        if (hfd <= 2) return 0;
        const int fl = fcntl(hfd, F_GETFL);
        if (fl < 0) return ret_errno(fl);
        return ret_errno(fcntl(hfd, F_SETFL, nb ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK)));
    }
    if (cmd == 0x541Bu || cmd == 0x4004667Fu) { // FIONREAD (x86/generic + PowerPC)
        uint8_t* const dst = guest_slice(arg, 4);
        if (!dst) return -EFAULT;
        if (const auto it = _eventfd_map.find(fd); it != _eventfd_map.end() && it->second < _eventfds.size() && _eventfds[it->second].used) {
            const int32_t out = _eventfds[it->second].counter > 0 ? 8 : 0;
            put(dst, out);
            return 0;
        }
        if (const auto it = _timerfd_map.find(fd); it != _timerfd_map.end() && it->second < _timerfds.size() && _timerfds[it->second].used) {
            timerfd_sync(it->second, hfd);
            const int32_t out = _timerfds[it->second].expirations > 0 ? 8 : 0;
            put(dst, out);
            return 0;
        }
#if defined(__linux__)
        int n = 0;
        if (ioctl(hfd, FIONREAD, &n) < 0) return ret_errno(-1);
        const int32_t out = static_cast<int32_t>(n);
        put(dst, out);
        return 0;
#else
        struct stat st{};
        int32_t out = 0;
        if (fstat(hfd, &st) == 0 && S_ISREG(st.st_mode)) {
            const off_t cur = lseek(hfd, 0, SEEK_CUR);
            if (cur >= 0 && st.st_size > cur) {
                const off_t rem = st.st_size - cur;
                out = rem > 0x7FFFFFFF ? 0x7FFFFFFF : static_cast<int32_t>(rem);
            }
        } else {
            pollfd pfd{hfd, POLLIN, 0};
            if (poll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN)) out = 1;
        }
        put(dst, out);
        return 0;
#endif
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
    if (cmd == 3) {
        if (const auto it = _eventfd_map.find(fd); it != _eventfd_map.end() && it->second < _eventfds.size() && _eventfds[it->second].used)
            return 2 | (_eventfds[it->second].nonblock ? 00004000 : 0);
        if (const auto it = _timerfd_map.find(fd); it != _timerfd_map.end() && it->second < _timerfds.size() && _timerfds[it->second].used)
            return 2 | (_timerfds[it->second].nonblock ? 00004000 : 0);
        return ret_errno(fcntl(hfd, F_GETFL));
    }
    if (cmd == 4) {
        const int hflags = translate_open_flags(static_cast<uint32_t>(arg), alt_open_bits);
        if (const auto it = _eventfd_map.find(fd); it != _eventfd_map.end() && it->second < _eventfds.size()) {
            _eventfds[it->second].nonblock = (hflags & O_NONBLOCK) != 0;
            return 0;
        }
        if (const auto it = _timerfd_map.find(fd); it != _timerfd_map.end() && it->second < _timerfds.size()) {
            _timerfds[it->second].nonblock = (hflags & O_NONBLOCK) != 0;
            return 0;
        }
        return hfd <= 2 ? 0 : ret_errno(fcntl(hfd, F_SETFL, hflags));
    }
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
    uint64_t total_len = 0;
    for (int i = 0; i < cnt; ++i) {
        uint64_t base = 0, len = 0;
        if (_mode64) {
            uint64_t pair[2]{};
            get(pair, table + static_cast<size_t>(i) * 16u);
            base = pair[0], len = pair[1];
        } else {
            uint32_t pair[2]{};
            get(pair, table + static_cast<size_t>(i) * 8u);
            base = pair[0], len = pair[1];
        }
        uint8_t* ptr = nullptr;
        if (len) {
            ptr = guest_slice(base, len);
            if (!ptr) return -EFAULT;
        }
        iov[i] = {ptr, static_cast<size_t>(len)};
        total_len += len;
    }
    if (const auto it = _eventfd_map.find(fd); it != _eventfd_map.end()) {
        if (total_len < 8u) return -EINVAL;
        if (is_write) {
            uint8_t raw[8]{};
            size_t got = 0;
            for (int i = 0; i < cnt && got < 8u; ++i) {
                const size_t n = iov[i].iov_len < (8u - got) ? iov[i].iov_len : (8u - got);
                if (n) memcpy(raw + got, iov[i].iov_base, n), got += n;
            }
            uint64_t val = 0;
            get(val, raw);
            return eventfd_write(it->second, val);
        }
        uint64_t val = 0;
        const int64_t r = eventfd_read(it->second, hfd, val);
        if (r < 0) return r;
        uint8_t raw[8]{};
        put(raw, val);
        size_t put = 0;
        for (int i = 0; i < cnt && put < 8u; ++i) {
            const size_t n = iov[i].iov_len < (8u - put) ? iov[i].iov_len : (8u - put);
            if (n) memcpy(iov[i].iov_base, raw + put, n), put += n;
        }
        return r;
    }
    if (const auto it = _timerfd_map.find(fd); it != _timerfd_map.end()) {
        if (is_write) return -EINVAL;
        if (total_len < 8u) return -EINVAL;
        uint64_t val = 0;
        const int64_t r = timerfd_read(it->second, hfd, val);
        if (r < 0) return r;
        uint8_t raw[8]{};
        put(raw, val);
        size_t put = 0;
        for (int i = 0; i < cnt && put < 8u; ++i) {
            const size_t n = iov[i].iov_len < (8u - put) ? iov[i].iov_len : (8u - put);
            if (n) memcpy(iov[i].iov_base, raw + put, n), put += n;
        }
        return r;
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
    return !out_va || put_time(out_va, time64, ts.tv_sec, ts.tv_nsec) ? 0 : -EFAULT;
}

int64_t LinuxAbi::sys_nanosleep(int clk, uint32_t flags, uint64_t req_va, uint64_t rem_va, bool time64) {
    int64_t sec = 0, nsec = 0;
    if (!get_time(req_va, time64, sec, nsec)) return -EFAULT;
    if (sec < 0 || nsec < 0 || nsec >= 1'000'000'000) return -EINVAL;
    if (flags & 1u) { // TIMER_ABSTIME
        const uint64_t now = timerfd_now_ns(clk);
        sec -= static_cast<int64_t>(now / 1'000'000'000ull), nsec -= static_cast<int64_t>(now % 1'000'000'000ull);
        if (nsec < 0) --sec, nsec += 1'000'000'000;
        if (sec < 0) return 0;
        rem_va = 0;
    }
    const timespec ts{static_cast<time_t>(sec), static_cast<long>(nsec)};
    timespec rem{};
    const int64_t rc = ret_errno(nanosleep(&ts, &rem));
    if (rc < 0 && rem_va && !put_time(rem_va, time64, rem.tv_sec, rem.tv_nsec)) return -EFAULT;
    return rc;
}

int64_t LinuxAbi::sys_umask(uint32_t mask) {
    const uint32_t old = _umask;
    _umask = mask & 0777u;
    return static_cast<int64_t>(old);
}

int64_t LinuxAbi::stat_at(int32_t dfd, uint64_t path_va, uint32_t flags, void* st_out) const {
    struct stat& st = *static_cast<struct stat*>(st_out);
    std::string raw;
    if (path_va && !copy_guest_cstr(path_va, raw)) return -EFAULT;
    if ((flags & 0x1000u) && raw.empty()) {
        const int hfd = to_host_fd(dfd);
        if (hfd < 0) return -EBADF;
        return ret_errno(fstat(hfd, &st));
    }
    if (raw.empty()) return -ENOENT;
    const bool nofollow = (flags & 0x100u) != 0;
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(dfd, raw.c_str(), !nofollow, res, err)) return -err;
        if (res.leaf.empty()) return ret_errno(fstat(res.parent_fd, &st));
#if defined(__linux__)
        const int rc = fstatat(res.parent_fd, res.leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW);
#else
        const int rc = lstat(res.host_path.c_str(), &st);
#endif
        if (rc < 0) return ret_errno(rc);
        if (res.trailing_slash && !S_ISDIR(st.st_mode)) return -ENOTDIR;
        return 0;
    }
    if (dfd == AT_FDCWD || raw[0] == '/') return ret_errno(nofollow ? lstat(raw.c_str(), &st) : stat(raw.c_str(), &st));
#if defined(__linux__)
    const int hdfd = to_host_fd(dfd);
    if (hdfd < 0) return -EBADF;
    return ret_errno(fstatat(hdfd, raw.c_str(), &st, nofollow ? AT_SYMLINK_NOFOLLOW : 0));
#else
    std::string rp;
    const int64_t rerr = resolve_unconfined_at(dfd, raw.c_str(), rp);
    if (rerr < 0) return rerr;
    return ret_errno(nofollow ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st));
#endif
}

int64_t LinuxAbi::sys_openat(int32_t gdfd, uint64_t path_va, uint32_t flags, uint32_t mode, bool alt_bits) {
    std::string raw, opened_host, opened_guest;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    const int hflags = translate_open_flags(flags, alt_bits);
    const mode_t eff_mode = static_cast<mode_t>(mode & ~_umask);
    int hfd = -1;
    if (!_sysroot.empty()) {
        const bool follow_last = !(hflags & O_NOFOLLOW) && ((hflags & (O_CREAT | O_EXCL)) != (O_CREAT | O_EXCL));
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), follow_last, res, err)) return -err;
        if (res.trailing_slash && (hflags & O_CREAT)) return -EISDIR;
        const int open_flags = hflags | O_NOFOLLOW | (res.trailing_slash ? O_DIRECTORY : 0);
        hfd = res.leaf.empty() ? openat(res.parent_fd, ".", open_flags, eff_mode)
                               : openat(res.parent_fd, res.leaf.c_str(), open_flags, eff_mode);
        opened_host = res.host_path;
        opened_guest = res.virt_path;
    } else if (gdfd == AT_FDCWD || (!raw.empty() && raw[0] == '/')) {
        hfd = open(raw.c_str(), hflags, eff_mode);
        opened_host = raw;
    } else {
        const int hdfd = to_host_fd(gdfd);
        if (hdfd < 0) return -EBADF;
        hfd = openat(hdfd, raw.c_str(), hflags, eff_mode);
        if (const auto it = _dirs.find(gdfd); it != _dirs.end() && !it->second.host_path.empty())
            opened_host = it->second.host_path == "/" ? ("/" + raw) : (it->second.host_path + "/" + raw);
    }
    if (hfd < 0) return ret_errno(hfd);
    const int gfd = alloc_guest_fd(hfd);
    if (gfd >= 0 && (!opened_host.empty() || !opened_guest.empty())) {
        struct stat dst_st{};
        if ((hflags & O_DIRECTORY) || (fstat(hfd, &dst_st) == 0 && S_ISDIR(dst_st.st_mode)))
            _dirs[gfd] = DirState{opened_host, opened_guest, nullptr, 0, false, 0, {}};
    }
    return gfd;
}

int64_t LinuxAbi::sys_mkdirat(int32_t gdfd, uint64_t path_va, uint32_t mode) {
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    const mode_t eff_mode = static_cast<mode_t>(mode & ~_umask);
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), false, res, err)) return -err;
        if (res.leaf.empty()) return -EEXIST;
#if defined(__linux__)
        return ret_errno(mkdirat(res.parent_fd, res.leaf.c_str(), eff_mode));
#else
        return ret_errno(mkdir(res.host_path.c_str(), eff_mode));
#endif
    }
    if (gdfd == AT_FDCWD || (!raw.empty() && raw[0] == '/')) return ret_errno(mkdir(raw.c_str(), eff_mode));
#if defined(__linux__)
    const int hdfd = to_host_fd(gdfd);
    if (hdfd < 0) return -EBADF;
    return ret_errno(mkdirat(hdfd, raw.c_str(), eff_mode));
#else
    std::string rp;
    const int64_t rerr = resolve_unconfined_at(gdfd, raw.c_str(), rp);
    if (rerr < 0) return rerr;
    return ret_errno(mkdir(rp.c_str(), eff_mode));
#endif
}

int64_t LinuxAbi::sys_unlinkat(int32_t gdfd, uint64_t path_va, uint32_t flags) {
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    const bool is_dir = (flags & 0x200u) != 0;
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), false, res, err)) return -err;
        if (res.leaf.empty()) return is_dir ? -EBUSY : -EISDIR;
#if defined(__linux__)
        return ret_errno(unlinkat(res.parent_fd, res.leaf.c_str(), is_dir ? AT_REMOVEDIR : 0));
#else
        return ret_errno(is_dir ? rmdir(res.host_path.c_str()) : unlink(res.host_path.c_str()));
#endif
    }
    if (gdfd == AT_FDCWD || (!raw.empty() && raw[0] == '/')) return ret_errno(is_dir ? rmdir(raw.c_str()) : unlink(raw.c_str()));
#if defined(__linux__)
    const int hdfd = to_host_fd(gdfd);
    if (hdfd < 0) return -EBADF;
    return ret_errno(unlinkat(hdfd, raw.c_str(), is_dir ? AT_REMOVEDIR : 0));
#else
    std::string rp;
    const int64_t rerr = resolve_unconfined_at(gdfd, raw.c_str(), rp);
    if (rerr < 0) return rerr;
    return ret_errno(is_dir ? rmdir(rp.c_str()) : unlink(rp.c_str()));
#endif
}

int64_t LinuxAbi::sys_faccessat(int32_t gdfd, uint64_t path_va, int mode, uint32_t flags) {
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    const bool nofollow = (flags & 0x100u) != 0;
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), !nofollow, res, err)) return -err;
#if defined(__linux__)
        return ret_errno(faccessat(res.parent_fd, res.leaf.empty() ? "." : res.leaf.c_str(), mode, res.leaf.empty() ? 0 : AT_SYMLINK_NOFOLLOW));
#else
        return ret_errno(access(res.host_path.c_str(), mode));
#endif
    }
    if (gdfd == AT_FDCWD || (!raw.empty() && raw[0] == '/')) return ret_errno(access(raw.c_str(), mode));
#if defined(__linux__)
    const int hdfd = to_host_fd(gdfd);
    if (hdfd < 0) return -EBADF;
    return ret_errno(faccessat(hdfd, raw.c_str(), mode, nofollow ? AT_SYMLINK_NOFOLLOW : 0));
#else
    std::string rp;
    const int64_t rerr = resolve_unconfined_at(gdfd, raw.c_str(), rp);
    if (rerr < 0) return rerr;
    return ret_errno(access(rp.c_str(), mode));
#endif
}

int64_t LinuxAbi::sys_fchmodat(int32_t gdfd, uint64_t path_va, uint32_t mode, uint32_t flags) {
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    const bool nofollow = (flags & 0x100u) != 0;
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), !nofollow, res, err)) return -err;
        if (res.leaf.empty()) return ret_errno(fchmod(res.parent_fd, static_cast<mode_t>(mode)));
#if defined(__linux__)
        return ret_errno(fchmodat(res.parent_fd, res.leaf.c_str(), static_cast<mode_t>(mode), nofollow ? AT_SYMLINK_NOFOLLOW : 0));
#else
        return ret_errno(chmod(res.host_path.c_str(), static_cast<mode_t>(mode)));
#endif
    }
    if (gdfd == AT_FDCWD || (!raw.empty() && raw[0] == '/')) return ret_errno(chmod(raw.c_str(), static_cast<mode_t>(mode)));
#if defined(__linux__)
    const int hdfd = to_host_fd(gdfd);
    if (hdfd < 0) return -EBADF;
    return ret_errno(fchmodat(hdfd, raw.c_str(), static_cast<mode_t>(mode), nofollow ? AT_SYMLINK_NOFOLLOW : 0));
#else
    std::string rp;
    const int64_t rerr = resolve_unconfined_at(gdfd, raw.c_str(), rp);
    if (rerr < 0) return rerr;
    return ret_errno(chmod(rp.c_str(), static_cast<mode_t>(mode)));
#endif
}

int64_t LinuxAbi::sys_renameat2(int32_t olddfd, uint64_t oldpath_va, int32_t newdfd, uint64_t newpath_va, uint32_t flags) {
    std::string oldraw, newraw;
    if (!copy_guest_cstr(oldpath_va, oldraw) || !copy_guest_cstr(newpath_va, newraw)) return -EFAULT;
    if (!_sysroot.empty()) {
        ResolvedSysroot r0, r1;
        int err = 0;
        if (!resolve_sysroot(olddfd, oldraw.c_str(), false, r0, err)) return -err;
        if (!resolve_sysroot(newdfd, newraw.c_str(), false, r1, err)) return -err;
        if (r0.leaf.empty() || r1.leaf.empty()) return -EBUSY;
#if defined(__linux__)
#if defined(SYS_renameat2)
        if (flags) return ret_errno(static_cast<int64_t>(::syscall(SYS_renameat2, r0.parent_fd, r0.leaf.c_str(), r1.parent_fd, r1.leaf.c_str(), flags)));
#else
        if (flags) return -ENOSYS;
#endif
        return ret_errno(renameat(r0.parent_fd, r0.leaf.c_str(), r1.parent_fd, r1.leaf.c_str()));
#else
        if (flags) return -ENOSYS;
        return ret_errno(rename(r0.host_path.c_str(), r1.host_path.c_str()));
#endif
    }
#if defined(__linux__)
    const int h0 = (olddfd == AT_FDCWD || (!oldraw.empty() && oldraw[0] == '/')) ? AT_FDCWD : to_host_fd(olddfd);
    if (olddfd != AT_FDCWD && (oldraw.empty() || oldraw[0] != '/') && h0 < 0) return -EBADF;
    const int h1 = (newdfd == AT_FDCWD || (!newraw.empty() && newraw[0] == '/')) ? AT_FDCWD : to_host_fd(newdfd);
    if (newdfd != AT_FDCWD && (newraw.empty() || newraw[0] != '/') && h1 < 0) return -EBADF;
#if defined(SYS_renameat2)
    if (flags) return ret_errno(static_cast<int64_t>(::syscall(SYS_renameat2, h0, oldraw.c_str(), h1, newraw.c_str(), flags)));
#else
    if (flags) return -ENOSYS;
#endif
    return ret_errno(renameat(h0, oldraw.c_str(), h1, newraw.c_str()));
#else
    if (flags) return -ENOSYS;
    std::string p0, p1;
    int64_t e = resolve_unconfined_at(olddfd, oldraw.c_str(), p0);
    if (e < 0) return e;
    e = resolve_unconfined_at(newdfd, newraw.c_str(), p1);
    if (e < 0) return e;
    return ret_errno(rename(p0.c_str(), p1.c_str()));
#endif
}

int64_t LinuxAbi::sys_linkat(int32_t olddfd, uint64_t oldpath_va, int32_t newdfd, uint64_t newpath_va, uint32_t flags) {
    std::string oldraw, newraw;
    if (!copy_guest_cstr(oldpath_va, oldraw) || !copy_guest_cstr(newpath_va, newraw)) return -EFAULT;
    const bool follow_old = (flags & 0x400u) != 0; // AT_SYMLINK_FOLLOW
    if (!_sysroot.empty()) {
        ResolvedSysroot r0, r1;
        int err = 0;
        if (!resolve_sysroot(olddfd, oldraw.c_str(), follow_old, r0, err)) return -err;
        if (!resolve_sysroot(newdfd, newraw.c_str(), false, r1, err)) return -err;
        if (r0.leaf.empty() || r1.leaf.empty()) return -EPERM;
#if defined(__linux__)
        return ret_errno(linkat(r0.parent_fd, r0.leaf.c_str(), r1.parent_fd, r1.leaf.c_str(), 0));
#else
        return ret_errno(link(r0.host_path.c_str(), r1.host_path.c_str()));
#endif
    }
#if defined(__linux__)
    const int h0 = (olddfd == AT_FDCWD || (!oldraw.empty() && oldraw[0] == '/')) ? AT_FDCWD : to_host_fd(olddfd);
    if (olddfd != AT_FDCWD && (oldraw.empty() || oldraw[0] != '/') && h0 < 0) return -EBADF;
    const int h1 = (newdfd == AT_FDCWD || (!newraw.empty() && newraw[0] == '/')) ? AT_FDCWD : to_host_fd(newdfd);
    if (newdfd != AT_FDCWD && (newraw.empty() || newraw[0] != '/') && h1 < 0) return -EBADF;
    return ret_errno(linkat(h0, oldraw.c_str(), h1, newraw.c_str(), follow_old ? AT_SYMLINK_FOLLOW : 0));
#else
    std::string p0, p1;
    int64_t e = resolve_unconfined_at(olddfd, oldraw.c_str(), p0);
    if (e < 0) return e;
    e = resolve_unconfined_at(newdfd, newraw.c_str(), p1);
    if (e < 0) return e;
    return ret_errno(link(p0.c_str(), p1.c_str()));
#endif
}

int64_t LinuxAbi::sys_symlinkat(uint64_t target_va, int32_t newdfd, uint64_t linkpath_va) {
    std::string target, linkraw;
    if (!copy_guest_cstr(target_va, target) || !copy_guest_cstr(linkpath_va, linkraw)) return -EFAULT;
    if (!_sysroot.empty()) {
        ResolvedSysroot r1;
        int err = 0;
        if (!resolve_sysroot(newdfd, linkraw.c_str(), false, r1, err)) return -err;
        if (r1.leaf.empty()) return -EEXIST;
#if defined(__linux__)
        return ret_errno(symlinkat(target.c_str(), r1.parent_fd, r1.leaf.c_str()));
#else
        return ret_errno(symlink(target.c_str(), r1.host_path.c_str()));
#endif
    }
#if defined(__linux__)
    const int h1 = (newdfd == AT_FDCWD || (!linkraw.empty() && linkraw[0] == '/')) ? AT_FDCWD : to_host_fd(newdfd);
    if (newdfd != AT_FDCWD && (linkraw.empty() || linkraw[0] != '/') && h1 < 0) return -EBADF;
    return ret_errno(symlinkat(target.c_str(), h1, linkraw.c_str()));
#else
    std::string p1;
    const int64_t e = resolve_unconfined_at(newdfd, linkraw.c_str(), p1);
    if (e < 0) return e;
    return ret_errno(symlink(target.c_str(), p1.c_str()));
#endif
}

int64_t LinuxAbi::sys_utimensat(int32_t gdfd, uint64_t path_va, uint64_t times_va, uint32_t flags, bool time64) {
    timespec ts[2]{};
    if (times_va) {
        int64_t s[2]{}, ns[2]{};
        if (time64) {
            int64_t raw[4]{};
            const uint8_t* const p = guest_slice(times_va, sizeof(raw));
            if (!p) return -EFAULT;
            get(raw, p);
            s[0] = raw[0], ns[0] = raw[1], s[1] = raw[2], ns[1] = raw[3];
        } else {
            int32_t raw[4]{};
            const uint8_t* const p = guest_slice(times_va, sizeof(raw));
            if (!p) return -EFAULT;
            get(raw, p);
            s[0] = raw[0], ns[0] = raw[1], s[1] = raw[2], ns[1] = raw[3];
        }
        for (int i = 0; i < 2; ++i) {
            if (ns[i] != kUtimeNow && ns[i] != kUtimeOmit && (ns[i] < 0 || ns[i] >= 1'000'000'000)) return -EINVAL;
            ts[i].tv_sec = static_cast<time_t>(s[i]);
            ts[i].tv_nsec = static_cast<long>(ns[i]);
        }
    }
    if (!path_va) {
        const int hfd = to_host_fd(gdfd);
        if (hfd < 0) return -EBADF;
#if defined(__linux__)
        return ret_errno(futimens(hfd, times_va ? ts : nullptr));
#else
        return -ENOSYS;
#endif
    }
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    const bool nofollow = (flags & 0x100u) != 0;
#if defined(__linux__)
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), !nofollow, res, err)) return -err;
        return ret_errno(utimensat(res.parent_fd, res.leaf.empty() ? "." : res.leaf.c_str(),
                                   times_va ? ts : nullptr, res.leaf.empty() ? 0 : AT_SYMLINK_NOFOLLOW));
    }
    const int hdfd = (gdfd == AT_FDCWD || (!raw.empty() && raw[0] == '/')) ? AT_FDCWD : to_host_fd(gdfd);
    if (gdfd != AT_FDCWD && (raw.empty() || raw[0] != '/') && hdfd < 0) return -EBADF;
    return ret_errno(utimensat(hdfd, raw.c_str(), times_va ? ts : nullptr, nofollow ? AT_SYMLINK_NOFOLLOW : 0));
#else
    std::string rp;
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(gdfd, raw.c_str(), !nofollow, res, err)) return -err;
        rp = res.host_path;
    } else {
        const int64_t e = resolve_unconfined_at(gdfd, raw.c_str(), rp);
        if (e < 0) return e;
    }
    if (!times_va) return ret_errno(utimes(rp.c_str(), nullptr));
    struct stat cur_st{};
    bool have_st = false;
    timespec now_ts{};
    bool have_now = false;
    timeval tv[2]{};
    for (int i = 0; i < 2; ++i) {
        if (ts[i].tv_nsec == kUtimeNow) {
            if (!have_now) clock_gettime(CLOCK_REALTIME, &now_ts), have_now = true;
            tv[i] = {now_ts.tv_sec, static_cast<suseconds_t>(now_ts.tv_nsec / 1000)};
        } else if (ts[i].tv_nsec == kUtimeOmit) {
            if (!have_st) {
                if ((nofollow ? lstat(rp.c_str(), &cur_st) : stat(rp.c_str(), &cur_st)) < 0) return ret_errno(-1);
                have_st = true;
            }
            const timespec& src_ts = (i == 0) ? cur_st.st_atim : cur_st.st_mtim;
            tv[i] = {src_ts.tv_sec, static_cast<suseconds_t>(src_ts.tv_nsec / 1000)};
        } else {
            tv[i] = {ts[i].tv_sec, static_cast<suseconds_t>(ts[i].tv_nsec / 1000)};
        }
    }
    return ret_errno(utimes(rp.c_str(), tv));
#endif
}

void LinuxAbi::put_statfs(uint8_t* dst, int mode, int64_t type, int64_t bsize, uint64_t blocks, uint64_t bfree, uint64_t bavail,
                          uint64_t files, uint64_t ffree, int32_t fsid0, int32_t fsid1, int64_t namelen, int64_t frsize, int64_t flags) const {
    if (mode == 0) {
        LinuxStatfs64 s{};
        s.f_type = type, s.f_bsize = bsize, s.f_blocks = blocks, s.f_bfree = bfree, s.f_bavail = bavail;
        s.f_files = files, s.f_ffree = ffree, s.f_fsid[0] = fsid0, s.f_fsid[1] = fsid1;
        s.f_namelen = namelen, s.f_frsize = frsize, s.f_flags = flags;
        put(dst, s);
    } else if (mode == 1) {
        LinuxStatfs32 s{};
        s.f_type = static_cast<uint32_t>(type), s.f_bsize = static_cast<uint32_t>(bsize);
        s.f_blocks = static_cast<uint32_t>(blocks), s.f_bfree = static_cast<uint32_t>(bfree), s.f_bavail = static_cast<uint32_t>(bavail);
        s.f_files = static_cast<uint32_t>(files), s.f_ffree = static_cast<uint32_t>(ffree);
        s.f_fsid[0] = fsid0, s.f_fsid[1] = fsid1;
        s.f_namelen = static_cast<uint32_t>(namelen), s.f_frsize = static_cast<uint32_t>(frsize), s.f_flags = static_cast<uint32_t>(flags);
        put(dst, s);
    } else {
        LinuxStatfs64_32 s{};
        s.f_type = static_cast<uint32_t>(type), s.f_bsize = static_cast<uint32_t>(bsize);
        s.f_blocks = blocks, s.f_bfree = bfree, s.f_bavail = bavail, s.f_files = files, s.f_ffree = ffree;
        s.f_fsid[0] = fsid0, s.f_fsid[1] = fsid1;
        s.f_namelen = static_cast<uint32_t>(namelen), s.f_frsize = static_cast<uint32_t>(frsize), s.f_flags = static_cast<uint32_t>(flags);
        put(dst, s);
    }
}

int64_t LinuxAbi::sys_statfs(uint64_t path_va, uint64_t buf_va, int mode) {
    const size_t out_sz = mode == 0 ? sizeof(LinuxStatfs64) : (mode == 1 ? sizeof(LinuxStatfs32) : sizeof(LinuxStatfs64_32));
    uint8_t* const dst = guest_slice(buf_va, out_sz);
    if (!dst) return -EFAULT;
#if defined(__linux__)
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    struct statfs sfs{};
    int rc = -1;
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(AT_FDCWD, raw.c_str(), true, res, err)) return -err;
        const int fd = res.leaf.empty() ? openat(res.parent_fd, ".", O_RDONLY | O_CLOEXEC)
                                        : openat(res.parent_fd, res.leaf.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        if (fd >= 0) {
            rc = ::fstatfs(fd, &sfs);
            close(fd);
        } else {
            rc = ::statfs(res.host_path.c_str(), &sfs);
        }
    } else {
        rc = ::statfs(raw.c_str(), &sfs);
    }
    if (rc < 0) return ret_errno(rc);
    int32_t fsid[2]{};
    memcpy(fsid, &sfs.f_fsid, sizeof(fsid) < sizeof(sfs.f_fsid) ? sizeof(fsid) : sizeof(sfs.f_fsid));
    put_statfs(dst, mode, static_cast<int64_t>(sfs.f_type), static_cast<int64_t>(sfs.f_bsize),
                     static_cast<uint64_t>(sfs.f_blocks), static_cast<uint64_t>(sfs.f_bfree), static_cast<uint64_t>(sfs.f_bavail),
                     static_cast<uint64_t>(sfs.f_files), static_cast<uint64_t>(sfs.f_ffree), fsid[0], fsid[1],
                     static_cast<int64_t>(sfs.f_namelen), static_cast<int64_t>(sfs.f_frsize ? sfs.f_frsize : sfs.f_bsize),
                     static_cast<int64_t>(sfs.f_flags));
    return 0;
#else
    struct stat st{};
    const int64_t rc = stat_at(AT_FDCWD, path_va, 0, &st);
    if (rc < 0) return rc;
    put_statfs(dst, mode, 0xEF53, 4096, 1048576, 524288, 524288, 262144, 131072, 0, 0, 255, 4096, 0);
    return 0;
#endif
}

int64_t LinuxAbi::sys_fstatfs(int gfd, uint64_t buf_va, int mode) {
    const int hfd = to_host_fd(gfd);
    if (hfd < 0) return -EBADF;
    const size_t out_sz = mode == 0 ? sizeof(LinuxStatfs64) : (mode == 1 ? sizeof(LinuxStatfs32) : sizeof(LinuxStatfs64_32));
    uint8_t* const dst = guest_slice(buf_va, out_sz);
    if (!dst) return -EFAULT;
#if defined(__linux__)
    struct statfs sfs{};
    if (::fstatfs(hfd, &sfs) < 0) return ret_errno(-1);
    int32_t fsid[2]{};
    memcpy(fsid, &sfs.f_fsid, sizeof(fsid) < sizeof(sfs.f_fsid) ? sizeof(fsid) : sizeof(sfs.f_fsid));
    put_statfs(dst, mode, static_cast<int64_t>(sfs.f_type), static_cast<int64_t>(sfs.f_bsize),
                     static_cast<uint64_t>(sfs.f_blocks), static_cast<uint64_t>(sfs.f_bfree), static_cast<uint64_t>(sfs.f_bavail),
                     static_cast<uint64_t>(sfs.f_files), static_cast<uint64_t>(sfs.f_ffree), fsid[0], fsid[1],
                     static_cast<int64_t>(sfs.f_namelen), static_cast<int64_t>(sfs.f_frsize ? sfs.f_frsize : sfs.f_bsize),
                     static_cast<int64_t>(sfs.f_flags));
    return 0;
#else
    struct stat st{};
    if (fstat(hfd, &st) < 0) return ret_errno(-1);
    put_statfs(dst, mode, 0xEF53, 4096, 1048576, 524288, 524288, 262144, 131072, 0, 0, 255, 4096, 0);
    return 0;
#endif
}

int64_t LinuxAbi::sys_sysinfo(uint64_t buf_va, bool mode64) {
    if (!buf_va) return -EFAULT;
    const int64_t uptime = static_cast<int64_t>(now_ns() / 1'000'000'000ull);
    const uint64_t totalram = _arena_size;
    uint64_t freeram = _mmap_top > _brk_cur ? (_mmap_top - _brk_cur) : 0;
    for (const auto& [a, b] : _free_maps)
        if (b > a) freeram += (b - a);
    if (freeram > totalram) freeram = totalram;
    if (mode64) {
        uint8_t* const dst = guest_slice(buf_va, sizeof(LinuxSysinfo64));
        if (!dst) return -EFAULT;
        LinuxSysinfo64 si{};
        si.uptime = uptime;
        si.totalram = totalram;
        si.freeram = freeram;
        si.procs = 1;
        si.mem_unit = 1;
        put(dst, si);
    } else {
        uint8_t* const dst = guest_slice(buf_va, sizeof(LinuxSysinfo32));
        if (!dst) return -EFAULT;
        LinuxSysinfo32 si{};
        si.uptime = static_cast<int32_t>(uptime);
        si.totalram = static_cast<uint32_t>(totalram);
        si.freeram = static_cast<uint32_t>(freeram);
        si.procs = 1;
        si.mem_unit = 1;
        put(dst, si);
    }
    return 0;
}

int64_t LinuxAbi::sys_statx(int32_t dfd, uint64_t path_va, uint32_t flags, uint64_t out_va) {
    uint8_t* const dst = guest_slice(out_va, sizeof(LinuxStatx));
    if (!dst) return -EFAULT;
    struct stat st{};
    const int64_t rc = stat_at(dfd, path_va, flags, &st);
    if (rc < 0) return rc;
    LinuxStatx sx{};
    fill_statx(sx, st);
    put(dst, sx);
    return 0;
}

int64_t LinuxAbi::sys_getrandom(uint64_t buf_va, uint64_t len) {
    if (!len) return 0;
    const uint64_t n = len > 33554431ull ? 33554431ull : len;
    uint8_t* const dst = guest_slice(buf_va, n);
    if (!dst) return -EFAULT;
    fill_random(dst, static_cast<size_t>(n));
    return static_cast<int64_t>(n);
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

int64_t LinuxAbi::sys_readlinkat(int32_t dfd, uint64_t path_va, uint64_t buf_va, uint64_t len) {
    std::string raw;
    if (!copy_guest_cstr(path_va, raw)) return -EFAULT;
    uint8_t* const dst = len ? guest_slice(buf_va, len) : nullptr;
    if (len && !dst) return -EFAULT;
    const size_t nlen = static_cast<size_t>(len);
    if (raw == "/proc/self/exe") {
        const size_t n = _exe_path.size() < nlen ? _exe_path.size() : nlen;
        if (n) memcpy(dst, _exe_path.data(), n);
        return static_cast<int64_t>(n);
    }
    if (!_sysroot.empty()) {
        ResolvedSysroot res;
        int err = 0;
        if (!resolve_sysroot(dfd, raw.c_str(), false, res, err)) return -err;
        if (res.leaf.empty()) return -EINVAL;
#if defined(__linux__)
        return ret_errno(readlinkat(res.parent_fd, res.leaf.c_str(), reinterpret_cast<char*>(dst), nlen));
#else
        return ret_errno(readlink(res.host_path.c_str(), reinterpret_cast<char*>(dst), nlen));
#endif
    }
    if (dfd == AT_FDCWD || (!raw.empty() && raw[0] == '/'))
        return ret_errno(readlink(raw.c_str(), reinterpret_cast<char*>(dst), nlen));
#if defined(__linux__)
    const int hdfd = to_host_fd(dfd);
    if (hdfd < 0) return -EBADF;
    return ret_errno(readlinkat(hdfd, raw.c_str(), reinterpret_cast<char*>(dst), nlen));
#else
    std::string rp;
    const int64_t rerr = resolve_unconfined_at(dfd, raw.c_str(), rp);
    if (rerr < 0) return rerr;
    return ret_errno(readlink(rp.c_str(), reinterpret_cast<char*>(dst), nlen));
#endif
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
    case 34: return sys_mkdirat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2));
    case 35: return sys_unlinkat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2));
    case 36: return sys_symlinkat(a0, static_cast<int32_t>(a1), a2);
    case 37: return sys_linkat(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4));
    case 43: return sys_statfs(a0, a1, 0);
    case 44: return sys_fstatfs(static_cast<int>(a0), a1, 0);
    case 46: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(ftruncate(hfd, static_cast<off_t>(a1)));
    }
    case 48: case 439: return sys_faccessat(static_cast<int32_t>(a0), a1, static_cast<int>(a2), nr == 439 ? static_cast<uint32_t>(a3) : 0u);
    case 49: { // chdir
        std::string raw;
        if (!copy_guest_cstr(a0, raw)) return -EFAULT;
        if (!_sysroot.empty()) {
            ResolvedSysroot res;
            int err = 0;
            if (!resolve_sysroot(AT_FDCWD, raw.c_str(), true, res, err)) return -err;
            struct stat st{};
#if defined(__linux__)
            const int rc = res.leaf.empty() ? fstat(res.parent_fd, &st) : fstatat(res.parent_fd, res.leaf.c_str(), &st, AT_SYMLINK_NOFOLLOW);
#else
            const int rc = res.leaf.empty() ? fstat(res.parent_fd, &st) : lstat(res.host_path.c_str(), &st);
#endif
            if (rc < 0) return ret_errno(rc);
            if (!S_ISDIR(st.st_mode)) return -ENOTDIR;
            _guest_cwd = res.virt_path;
            return 0;
        }
        return ret_errno(chdir(raw.c_str()));
    }
    case 52: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(fchmod(hfd, static_cast<mode_t>(a1)));
    }
    case 53: return sys_fchmodat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), static_cast<uint32_t>(a3));
    case 56: return sys_openat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), static_cast<uint32_t>(a3), aa64);
    case 57: return sys_close(static_cast<int>(a0));
    case 59: return sys_pipe2(a0, static_cast<uint32_t>(a1), aa64);
    case 61: return sys_getdents64(static_cast<int>(a0), a1, a2);
    case 62: {
        const int gfd = static_cast<int>(a0);
        const int hfd = to_host_fd(gfd);
        if (hfd < 0) return -EBADF;
        if (a1 == 0 && static_cast<int>(a2) == SEEK_SET) {
            if (const auto it = _dirs.find(gfd); it != _dirs.end()) {
                if (it->second.dir) rewinddir(static_cast<DIR*>(it->second.dir));
                it->second.offset = 0;
                it->second.has_pending = false;
                it->second.pending_name.clear();
            }
        }
        return ret_errno(lseek(hfd, static_cast<off_t>(a1), static_cast<int>(a2)));
    }
    case 63: {
        const int gfd = static_cast<int>(a0);
        const int hfd = to_host_fd(gfd);
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = a2 ? guest_slice(a1, a2) : nullptr;
        if (a2 && !dst) return -EFAULT;
        if (const auto it = _eventfd_map.find(gfd); it != _eventfd_map.end()) {
            if (a2 < 8u) return -EINVAL;
            uint64_t val = 0;
            const int64_t r = eventfd_read(it->second, hfd, val);
            if (r >= 0) put(dst, val);
            return r;
        }
        if (const auto it = _timerfd_map.find(gfd); it != _timerfd_map.end()) {
            if (a2 < 8u) return -EINVAL;
            uint64_t val = 0;
            const int64_t r = timerfd_read(it->second, hfd, val);
            if (r >= 0) put(dst, val);
            return r;
        }
        return ret_errno(read(hfd, dst, static_cast<size_t>(a2)));
    }
    case 64: {
        const int gfd = static_cast<int>(a0);
        const int hfd = to_host_fd(gfd);
        if (hfd < 0) return -EBADF;
        const uint8_t* const src = a2 ? guest_slice(a1, a2) : nullptr;
        if (a2 && !src) return -EFAULT;
        if (const auto it = _eventfd_map.find(gfd); it != _eventfd_map.end()) {
            if (a2 < 8u) return -EINVAL;
            uint64_t val = 0;
            get(val, src);
            return eventfd_write(it->second, val);
        }
        if (_timerfd_map.find(gfd) != _timerfd_map.end()) return -EINVAL;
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
    case 78: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, a3);
    case 79: { // newfstatat
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatGeneric));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int64_t rc = stat_at(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a3), &st);
        if (rc < 0) return rc;
        LinuxStatGeneric ls{};
        fill_stat_generic(ls, st);
        put(dst, ls);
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
        put(dst, ls);
        return 0;
    }
    case 82: case 83: {
        const int hfd = to_host_fd(static_cast<int>(a0));
        return hfd < 0 ? -EBADF : ret_errno(fsync(hfd));
    }
    case 85: return sys_timerfd_create(static_cast<int>(a0), static_cast<uint32_t>(a1));
    case 86: return sys_timerfd_settime(static_cast<int>(a0), static_cast<int>(a1), a2, a3, true);
    case 87: return sys_timerfd_gettime(static_cast<int>(a0), a1, true);
    case 88: return sys_utimensat(static_cast<int32_t>(a0), a1, a2, static_cast<uint32_t>(a3), true);
    case 93: case 94: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0; // exit / exit_group
    case 96: return static_cast<int64_t>(getpid()); // set_tid_address
    case 98: case 99: return 0; // futex / set_robust_list
    case 101: return sys_nanosleep(1, 0, a0, a1, true);
    case 113: return sys_clock_get(false, a0, a1, true);
    case 114: return sys_clock_get(true, a0, a1, true);
    case 115: return sys_nanosleep(static_cast<int>(a0), static_cast<uint32_t>(a1), a2, a3, true);
    case 123: { // sched_getaffinity
        if (a1 < 8) return -EINVAL;
        uint8_t* const dst = guest_slice(a2, a1);
        if (!dst) return -EFAULT;
        memset(dst, 0, static_cast<size_t>(a1));
        dst[0] = 1;
        return 8;
    }
    case 124: return 0; // sched_yield
    case 132: return 0; // sigaltstack
    case 134: return sys_rt_sigaction(static_cast<int>(a0), a1, a2, a3);
    case 135: return sys_rt_sigprocmask(static_cast<int>(a0), a1, a2, a3);
    case 160: return sys_uname(a0, platform_for(_arch));
    case 166: return sys_umask(static_cast<uint32_t>(a0));
    case 167: return 0; // prctl
    case 169: { // gettimeofday
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        if (a0) {
            int64_t tv[2] = {static_cast<int64_t>(ts.tv_sec), static_cast<int64_t>(ts.tv_nsec / 1000)};
            uint8_t* const dst = guest_slice(a0, sizeof(tv));
            if (!dst) return -EFAULT;
            put(dst, tv);
        }
        if (a1) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            memset(dst, 0, 8);
        }
        return 0;
    }
    case 129: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));
    case 131: return sys_tgkill(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 172: case 173: case 178: return static_cast<int64_t>(getpid()); // getpid / getppid / gettid
    case 174: return static_cast<int64_t>(getuid());
    case 175: return static_cast<int64_t>(geteuid());
    case 176: return static_cast<int64_t>(getgid());
    case 177: return static_cast<int64_t>(getegid());
    case 179: return sys_sysinfo(a0, true);
    case 198: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 199: return sys_socketpair(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 200: return sys_bind_connect(false, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 201: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 202: return sys_accept4(static_cast<int>(a0), a1, a2, 0);
    case 203: return sys_bind_connect(true, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 204: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 205: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 206: return sys_sendto(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 207: return sys_recvfrom(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 208: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, static_cast<uint32_t>(a4));
    case 209: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 210: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 211: return sys_sendmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 212: return sys_recvmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 214: return sys_brk(a0);
    case 215: return sys_munmap(a0, a1);
    case 216: return sys_mremap(a0, a1, a2, a3, a4);
    case 222: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(a4), a5);
    case 226: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 227: return sys_msync(a0, a1, static_cast<int>(a2));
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
            put(dst, lim);
        }
        return 0;
    }
    case 276: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4));
    case 278: return sys_getrandom(a0, a1);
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
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int64_t rc = stat_at(AT_FDCWD, a0, nr == 6 ? 0x100u : 0u, &st);
        if (rc < 0) return rc;
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        put(dst, ls);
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
        put(dst, ls);
        return 0;
    }
    case 7: return sys_poll(a0, a1, static_cast<int>(a2));
    case 8: return syscall_generic(62, a0, a1, a2, 0, 0, 0);
    case 9: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(a4), a5);
    case 10: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 11: return sys_munmap(a0, a1);
    case 12: return sys_brk(a0);
    case 13: return sys_rt_sigaction(static_cast<int>(a0), a1, a2, a3);
    case 14: return sys_rt_sigprocmask(static_cast<int>(a0), a1, a2, a3);
    case 131: return 0; // sigaltstack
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
    case 26: return sys_msync(a0, a1, static_cast<int>(a2));
    case 32: return sys_dup(static_cast<int>(a0));
    case 33: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);
    case 35: return syscall_generic(101, a0, a1, 0, 0, 0, 0);
    case 39: case 110: case 186: return static_cast<int64_t>(getpid());
    case 41: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 42: return sys_bind_connect(true, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 43: return sys_accept4(static_cast<int>(a0), a1, a2, 0);
    case 44: return sys_sendto(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 45: return sys_recvfrom(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 46: return sys_sendmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 47: return sys_recvmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 48: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 49: return sys_bind_connect(false, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 50: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 51: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 52: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 53: return sys_socketpair(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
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
    case 82: return sys_renameat2(AT_FDCWD, a0, AT_FDCWD, a1, 0);
    case 83: return sys_mkdirat(AT_FDCWD, a0, static_cast<uint32_t>(a1));
    case 84: return sys_unlinkat(AT_FDCWD, a0, 0x200u);
    case 86: return sys_linkat(AT_FDCWD, a0, AT_FDCWD, a1, 0);
    case 87: return sys_unlinkat(AT_FDCWD, a0, 0);
    case 88: return sys_symlinkat(a0, AT_FDCWD, a1);
    case 89: return sys_readlinkat(AT_FDCWD, a0, a1, a2);
    case 90: return sys_fchmodat(AT_FDCWD, a0, static_cast<uint32_t>(a1), 0);
    case 91: return syscall_generic(52, a0, a1, 0, 0, 0, 0);
    case 95: return sys_umask(static_cast<uint32_t>(a0));
    case 96: return syscall_generic(169, a0, a1, 0, 0, 0, 0);
    case 97: return syscall_generic(261, 0, a0, 0, a1, 0, 0);
    case 99: return sys_sysinfo(a0, true);
    case 102: return static_cast<int64_t>(getuid());
    case 104: return static_cast<int64_t>(getgid());
    case 107: return static_cast<int64_t>(geteuid());
    case 108: return static_cast<int64_t>(getegid());
    case 137: return sys_statfs(a0, a1, 0);
    case 138: return sys_fstatfs(static_cast<int>(a0), a1, 0);
    case 157: return 0;
    case 158: { // arch_prctl
        if (a0 == 0x1002) { if (a1 >= (1ull << 47)) return -EPERM; fs_base = a1; return 0; }
        if (a0 == 0x1001) { if (a1 >= (1ull << 47)) return -EPERM; gs_base = a1; return 0; }
        if (a0 == 0x1003) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            put(dst, fs_base);
            return 0;
        }
        if (a0 == 0x1004) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            put(dst, gs_base);
            return 0;
        }
        return -EINVAL;
    }
    case 201: {
        const int64_t t = static_cast<int64_t>(time(nullptr));
        if (a0) {
            uint8_t* const dst = guest_slice(a0, 8);
            if (!dst) return -EFAULT;
            put(dst, t);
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
    case 230: return sys_nanosleep(static_cast<int>(a0), static_cast<uint32_t>(a1), a2, a3, true);
    case 232: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 233: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 234: return sys_tgkill(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 257: return syscall_generic(56, a0, a1, a2, a3, 0, 0);
    case 258: return sys_mkdirat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2));
    case 262: { // newfstatat (x86-64 stat layout)
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int64_t rc = stat_at(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a3), &st);
        if (rc < 0) return rc;
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        put(dst, ls);
        return 0;
    }
    case 263: return sys_unlinkat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2));
    case 264: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, 0);
    case 265: return sys_linkat(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4));
    case 266: return sys_symlinkat(a0, static_cast<int32_t>(a1), a2);
    case 267: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, a3);
    case 268: return sys_fchmodat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), static_cast<uint32_t>(a3));
    case 269: case 439: return sys_faccessat(static_cast<int32_t>(a0), a1, static_cast<int>(a2), nr == 439 ? static_cast<uint32_t>(a3) : 0u);
    case 270: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 271: return sys_ppoll(a0, a1, a2, true);
    case 280: return sys_utimensat(static_cast<int32_t>(a0), a1, a2, static_cast<uint32_t>(a3), true);
    case 281: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 283: return sys_timerfd_create(static_cast<int>(a0), static_cast<uint32_t>(a1));
    case 284: return sys_eventfd2(static_cast<uint32_t>(a0), 0);
    case 286: return sys_timerfd_settime(static_cast<int>(a0), static_cast<int>(a1), a2, a3, true);
    case 287: return sys_timerfd_gettime(static_cast<int>(a0), a1, true);
    case 288: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 290: return sys_eventfd2(static_cast<uint32_t>(a0), static_cast<uint32_t>(a1));
    case 291: return sys_epoll_create1(static_cast<uint32_t>(a0));
    case 292: return syscall_generic(24, a0, a1, a2, 0, 0, 0);
    case 293: return syscall_generic(59, a0, a1, 0, 0, 0, 0);
    case 302: return syscall_generic(261, a0, a1, a2, a3, 0, 0);
    case 316: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4));
    case 318: return sys_getrandom(a0, a1);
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
    case 9: return sys_linkat(AT_FDCWD, a0, AT_FDCWD, a1, 0);
    case 10: return sys_unlinkat(AT_FDCWD, a0, 0);
    case 12: return syscall_generic(49, a0, 0, 0, 0, 0, 0);
    case 13: {
        const uint32_t t = static_cast<uint32_t>(time(nullptr));
        if (a0) {
            uint8_t* const dst = guest_slice(a0, 4);
            if (!dst) return -EFAULT;
            put(dst, t);
        }
        return static_cast<int64_t>(t);
    }
    case 15: return sys_fchmodat(AT_FDCWD, a0, a1, 0);
    case 19: return syscall_generic(62, a0, static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(a1))), a2, 0, 0, 0);
    case 20: case 64: case 224: case 258: return static_cast<int64_t>(getpid());
    case 24: case 199: return static_cast<int64_t>(getuid());
    case 33: return sys_faccessat(AT_FDCWD, a0, static_cast<int>(a1), 0);
    case 37: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));
    case 38: return sys_renameat2(AT_FDCWD, a0, AT_FDCWD, a1, 0);
    case 39: return sys_mkdirat(AT_FDCWD, a0, a1);
    case 40: return sys_unlinkat(AT_FDCWD, a0, 0x200u);
    case 41: return sys_dup(static_cast<int>(a0));
    case 42: return sys_pipe2(a0, 0, false);
    case 45: return sys_brk(a0);
    case 47: case 200: return static_cast<int64_t>(getgid());
    case 49: case 201: return static_cast<int64_t>(geteuid());
    case 50: case 202: return static_cast<int64_t>(getegid());
    case 54: return sys_ioctl(static_cast<int>(a0), a1, a2);
    case 55: case 221: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 60: return sys_umask(a0);
    case 63: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);
    case 78: {
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        if (a0) {
            uint32_t tv[2] = {static_cast<uint32_t>(ts.tv_sec), static_cast<uint32_t>(ts.tv_nsec / 1000)};
            uint8_t* const dst = guest_slice(a0, sizeof(tv));
            if (!dst) return -EFAULT;
            put(dst, tv);
        }
        if (a1) {
            uint8_t* const dst = guest_slice(a1, 8);
            if (!dst) return -EFAULT;
            memset(dst, 0, 8);
        }
        return 0;
    }
    case 83: return sys_symlinkat(a0, AT_FDCWD, a1);
    case 85: return sys_readlinkat(AT_FDCWD, a0, a1, a2);
    case 90: {
        uint32_t ma[6]{};
        const uint8_t* const src = guest_slice(a0, sizeof(ma));
        if (!src) return -EFAULT;
        get(ma, src);
        return sys_mmap(ma[0], ma[1], static_cast<int>(ma[2]), static_cast<int>(ma[3]), static_cast<int32_t>(ma[4]), ma[5]);
    }
    case 91: return sys_munmap(a0, a1);
    case 93: return syscall_generic(46, a0, a1, 0, 0, 0, 0);
    case 94: return syscall_generic(52, a0, a1, 0, 0, 0, 0);
    case 99: return sys_statfs(a0, a1, 1);
    case 100: return sys_fstatfs(static_cast<int>(a0), a1, 1);
    case 102: { // socketcall: the direct calls below with their arguments in memory
        static constexpr struct { uint16_t nr; uint8_t args; } kCalls[] = {
            {359, 3}, {361, 3}, {362, 3}, {363, 2}, {364, 3}, {367, 3}, {368, 3}, {360, 4}, {369, 4},
            {371, 4}, {369, 6}, {371, 6}, {373, 2}, {366, 5}, {365, 5}, {370, 3}, {372, 3}, {364, 4},
        };
        if (a0 - 1u >= sizeof(kCalls) / sizeof(kCalls[0])) return -EINVAL;
        const auto& call = kCalls[a0 - 1u];
        uint32_t a[6]{};
        const uint8_t* const src = guest_slice(a1, call.args * 4u);
        if (!src) return -EFAULT;
        for (uint32_t i = 0; i < call.args; ++i) get(a[i], src + i * 4u);
        return syscall_i386(call.nr, a[0], a[1], a[2], a[3], a[4], a[5]);
    }
    case 106: case 107: case 108: {
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStat32));
        if (!dst) return -EFAULT;
        struct stat st{};
        int64_t rc = -1;
        if (nr == 108) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = ret_errno(fstat(hfd, &st));
        } else {
            rc = stat_at(AT_FDCWD, a0, nr == 107 ? 0x100u : 0u, &st);
        }
        if (rc < 0) return rc;
        LinuxStat32 ls{};
        fill_stat32(ls, st);
        put(dst, ls);
        return 0;
    }
    case 114: return -ECHILD; // wait4
    case 116: return sys_sysinfo(a0, false);
    case 122: return sys_uname(a0, "i686");
    case 125: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 142: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, false, false);
    case 144: return sys_msync(a0, a1, static_cast<int>(a2));
    case 140: {
        const int gfd = static_cast<int>(a0);
        const int hfd = to_host_fd(gfd);
        if (hfd < 0) return -EBADF;
        uint8_t* const dst = guest_slice(a3, 8);
        if (!dst) return -EFAULT;
        const uint64_t uoff = (uint64_t{a1} << 32) | (a2 & 0xFFFFFFFFull);
        const off_t r_off = lseek(hfd, static_cast<off_t>(static_cast<int64_t>(uoff)), static_cast<int>(a4));
        if (r_off < 0) return ret_errno(-1);
        if (static_cast<int>(a4) == SEEK_SET && r_off == 0) {
            if (const auto it = _dirs.find(gfd); it != _dirs.end() && it->second.dir) {
                rewinddir(static_cast<DIR*>(it->second.dir));
                it->second.has_pending = false;
            }
        }
        const int64_t out = static_cast<int64_t>(r_off);
        put(dst, out);
        return 0;
    }
    case 145: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 146: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 162: return sys_nanosleep(1, 0, a0, a1, false);
    case 163: return sys_mremap(a0, a1, a2, a3, a4);
    case 168: return sys_poll(a0, a1, static_cast<int>(a2));
    case 174: return sys_rt_sigaction(static_cast<int>(a0), a1, a2, a3);
    case 175: return sys_rt_sigprocmask(static_cast<int>(a0), a1, a2, a3);
    case 186: case 219: case 240: case 311: case 422: return 0;
    case 183: return syscall_generic(17, a0, a1, 0, 0, 0, 0);
    case 191: {
        if (a1) {
            uint32_t lim[2] = {a0 == 3 ? (8u << 20) : a0 == 7 ? 1024u : ~0u, a0 == 7 ? 4096u : ~0u};
            uint8_t* const dst = guest_slice(a1, sizeof(lim));
            if (!dst) return -EFAULT;
            put(dst, lim);
        }
        return 0;
    }
    case 192: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int32_t>(a4), uint64_t{a5} << 12);
    case 195: case 196: case 197: {
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStat64_32));
        if (!dst) return -EFAULT;
        struct stat st{};
        int64_t rc = -1;
        if (nr == 197) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = ret_errno(fstat(hfd, &st));
        } else {
            rc = stat_at(AT_FDCWD, a0, nr == 196 ? 0x100u : 0u, &st);
        }
        if (rc < 0) return rc;
        LinuxStat64_32 ls{};
        fill_stat64_32(ls, st);
        put(dst, ls);
        return 0;
    }
    case 220: return syscall_generic(61, a0, a1, a2, 0, 0, 0);
    case 243: { // set_thread_area
        struct { uint32_t entry_number, base_addr, limit, flags; } ud{};
        uint8_t* const p = guest_slice(a0, sizeof(ud));
        if (!p) return -EFAULT;
        get(ud, p, "4");
        int32_t entry = static_cast<int32_t>(ud.entry_number);
        if (entry == -1) {
            for (int32_t i = 0; i < 3; ++i) {
                if (!_tls_valid[static_cast<uint32_t>(i)]) { entry = 12 + i; break; }
            }
            if (entry == -1) return -ESRCH;
        }
        if (entry < 12 || entry >= 15) return -EINVAL;
        const uint32_t slot = static_cast<uint32_t>(entry - 12);
        _tls_base[slot] = ud.base_addr;
        _tls_limit[slot] = (ud.flags & 0x10u) ? ((ud.limit << 12) | 0xFFFu) : ud.limit;
        _tls_valid[slot] = true;
        ud.entry_number = static_cast<uint32_t>(entry);
        put(p, ud, "4");
        return 0;
    }
    case 254: return sys_epoll_create1(0);
    case 255: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 256: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 265: return sys_clock_get(false, a0, a1, false);
    case 266: return sys_clock_get(true, a0, a1, false);
    case 267: case 407: return sys_nanosleep(static_cast<int>(a0), a1, a2, a3, nr == 407);
    case 268: return a1 == sizeof(LinuxStatfs64_32) ? sys_statfs(a0, a2, 2) : -EINVAL;
    case 269: return a1 == sizeof(LinuxStatfs64_32) ? sys_fstatfs(static_cast<int>(a0), a2, 2) : -EINVAL;
    case 270: return sys_tgkill(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 295: return syscall_generic(56, a0, a1, a2, a3, 0, 0);
    case 296: return sys_mkdirat(static_cast<int32_t>(a0), a1, a2);
    case 300: {
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStat64_32));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int64_t rc = stat_at(static_cast<int32_t>(a0), a1, a3, &st);
        if (rc < 0) return rc;
        LinuxStat64_32 ls{};
        fill_stat64_32(ls, st);
        put(dst, ls);
        return 0;
    }
    case 301: return sys_unlinkat(static_cast<int32_t>(a0), a1, a2);
    case 302: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, 0);
    case 303: return sys_linkat(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, a4);
    case 304: return sys_symlinkat(a0, static_cast<int32_t>(a1), a2);
    case 305: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, a3);
    case 306: return sys_fchmodat(static_cast<int32_t>(a0), a1, a2, a3);
    case 307: case 439: return sys_faccessat(static_cast<int32_t>(a0), a1, static_cast<int>(a2), nr == 439 ? a3 : 0u);
    case 308: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, false);
    case 309: return sys_ppoll(a0, a1, a2, false);
    case 319: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 320: return sys_utimensat(static_cast<int32_t>(a0), a1, a2, a3, false);
    case 322: return sys_timerfd_create(static_cast<int>(a0), a1);
    case 323: return sys_eventfd2(a0, 0);
    case 325: return sys_timerfd_settime(static_cast<int>(a0), static_cast<int>(a1), a2, a3, false);
    case 326: return sys_timerfd_gettime(static_cast<int>(a0), a1, false);
    case 328: return sys_eventfd2(a0, a1);
    case 329: return sys_epoll_create1(a0);
    case 330: return syscall_generic(24, a0, a1, a2, 0, 0, 0);
    case 331: return syscall_generic(59, a0, a1, 0, 0, 0, 0);
    case 340: return syscall_generic(261, a0, a1, a2, a3, 0, 0);
    case 353: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, a4);
    case 355: return sys_getrandom(a0, a1);
    case 359: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 360: return sys_socketpair(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 361: return sys_bind_connect(false, static_cast<int>(a0), a1, a2);
    case 362: return sys_bind_connect(true, static_cast<int>(a0), a1, a2);
    case 363: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 364: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 365: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 366: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 367: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 368: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 369: return sys_sendto(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 370: return sys_sendmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 371: return sys_recvfrom(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 372: return sys_recvmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 373: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 383: return sys_statx(static_cast<int32_t>(a0), a1, a2, a4);
    case 386: return -ENOSYS;
    case 403: return sys_clock_get(false, a0, a1, true);
    case 406: return sys_clock_get(true, a0, a1, true);
    case 410: return sys_timerfd_gettime(static_cast<int>(a0), a1, true);
    case 411: return sys_timerfd_settime(static_cast<int>(a0), static_cast<int>(a1), a2, a3, true);
    case 412: return sys_utimensat(static_cast<int32_t>(a0), a1, a2, a3, true);
    case 413: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 414: return sys_ppoll(a0, a1, a2, true);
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
    case 9: return sys_linkat(AT_FDCWD, a0, AT_FDCWD, a1, 0);                                  // link
    case 10: return sys_unlinkat(AT_FDCWD, a0, 0);                                             // unlink
    case 12: return syscall_generic(49, a0, 0, 0, 0, 0, 0);                                    // chdir
    case 13: { // time
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        const int64_t sec = static_cast<int64_t>(ts.tv_sec);
        if (a0) {
            uint8_t* const dst = guest_slice(a0, sizeof(sec));
            if (!dst) return -EFAULT;
            put(dst, sec);
        }
        return sec;
    }
    case 15: return sys_fchmodat(AT_FDCWD, a0, static_cast<uint32_t>(a1), 0);                  // chmod
    case 19: return syscall_generic(62, a0, a1, a2, 0, 0, 0);                                  // lseek
    case 20: case 64: case 207: return static_cast<int64_t>(getpid());                         // getpid / getppid / gettid
    case 24: return static_cast<int64_t>(getuid());
    case 33: return sys_faccessat(AT_FDCWD, a0, static_cast<int>(a1), 0);                      // access
    case 37: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));
    case 38: return sys_renameat2(AT_FDCWD, a0, AT_FDCWD, a1, 0);                              // rename
    case 39: return sys_mkdirat(AT_FDCWD, a0, static_cast<uint32_t>(a1));                      // mkdir
    case 40: return sys_unlinkat(AT_FDCWD, a0, 0x200u);                                        // rmdir
    case 41: return sys_dup(static_cast<int>(a0));                                             // dup
    case 42: return sys_pipe2(a0, 0, true);                                                    // pipe
    case 45: return sys_brk(a0);
    case 47: return static_cast<int64_t>(getgid());
    case 49: return static_cast<int64_t>(geteuid());
    case 50: return static_cast<int64_t>(getegid());
    case 54: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 55: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 60: return sys_umask(static_cast<uint32_t>(a0));                                      // umask
    case 63: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);        // dup2
    case 78: return syscall_generic(169, a0, a1, 0, 0, 0, 0);                                  // gettimeofday
    case 83: return sys_symlinkat(a0, AT_FDCWD, a1);                                           // symlink
    case 85: return sys_readlinkat(AT_FDCWD, a0, a1, a2);
    case 90: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(static_cast<int32_t>(a4)), a5);
    case 91: return sys_munmap(a0, a1);
    case 93: return syscall_generic(46, a0, a1, 0, 0, 0, 0);                                   // ftruncate
    case 94: return syscall_generic(52, a0, a1, 0, 0, 0, 0);                                   // fchmod
    case 99: return sys_statfs(a0, a1, 0);                                                     // statfs
    case 100: return sys_fstatfs(static_cast<int>(a0), a1, 0);                                 // fstatfs
    case 106: case 107: case 108: { // stat / lstat / fstat (144-byte LinuxStatX64 matches PPC64 struct stat)
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        int64_t rc = -1;
        if (nr == 108) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = ret_errno(fstat(hfd, &st));
        } else {
            rc = stat_at(AT_FDCWD, a0, nr == 107 ? 0x100u : 0u, &st);
        }
        if (rc < 0) return rc;
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        put(dst, ls);
        return 0;
    }
    case 116: return sys_sysinfo(a0, true);                                                    // sysinfo
    case 122: return sys_uname(a0, platform_for(_arch));
    case 125: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 144: return sys_msync(a0, a1, static_cast<int>(a2));
    case 145: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 146: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 162: return syscall_generic(101, a0, a1, 0, 0, 0, 0);                                 // nanosleep
    case 163: return sys_mremap(a0, a1, a2, a3, a4);
    case 167: return sys_poll(a0, a1, static_cast<int>(a2));                                   // poll
    case 173: return sys_rt_sigaction(static_cast<int>(a0), a1, a2, a3);                       // rt_sigaction
    case 174: return sys_rt_sigprocmask(static_cast<int>(a0), a1, a2, a3);                     // rt_sigprocmask
    case 185: case 205: case 221: case 300: return 0;                                          // sigaltstack, madvise, futex, robust_list
    case 179: return syscall_generic(67, a0, a1, a2, a3, 0, 0);                                // pread64
    case 180: return syscall_generic(68, a0, a1, a2, a3, 0, 0);                                // pwrite64
    case 182: return syscall_generic(17, a0, a1, 0, 0, 0, 0);                                  // getcwd
    case 190: return syscall_generic(261, 0, a0, 0, a1, 0, 0);                                 // ugetrlimit
    case 202: return syscall_generic(61, a0, a1, a2, 0, 0, 0);                                 // getdents64
    case 232: return static_cast<int64_t>(getpid());                                           // set_tid_address
    case 234: return syscall_generic(94, a0, 0, 0, 0, 0, 0);                                   // exit_group
    case 246: return sys_clock_get(false, a0, a1, true);
    case 247: return sys_clock_get(true, a0, a1, true);
    case 248: return sys_nanosleep(static_cast<int>(a0), static_cast<uint32_t>(a1), a2, a3, true);
    case 286: return syscall_generic(56, a0, a1, a2, a3, 0, 0);                                // openat
    case 287: return syscall_generic(34, a0, a1, a2, 0, 0, 0);                                 // mkdirat
    case 291: { // newfstatat (144-byte PPC64 struct stat)
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int64_t rc = stat_at(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a3), &st);
        if (rc < 0) return rc;
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        put(dst, ls);
        return 0;
    }
    case 292: return sys_unlinkat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2));    // unlinkat
    case 293: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, 0); // renameat
    case 294: return sys_linkat(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4)); // linkat
    case 295: return sys_symlinkat(a0, static_cast<int32_t>(a1), a2);                          // symlinkat
    case 296: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, a3);
    case 297: return sys_fchmodat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), static_cast<uint32_t>(a3)); // fchmodat
    case 298: case 439: return sys_faccessat(static_cast<int32_t>(a0), a1, static_cast<int>(a2), nr == 439 ? static_cast<uint32_t>(a3) : 0u); // faccessat / faccessat2
    case 304: return sys_utimensat(static_cast<int32_t>(a0), a1, a2, static_cast<uint32_t>(a3), true); // utimensat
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
    case 333: return sys_socketpair(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 357: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4)); // renameat2
    case 335: return sys_sendto(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 337: return sys_recvfrom(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 338: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 339: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, static_cast<uint32_t>(a4));
    case 340: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 341: return sys_sendmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 342: return sys_recvmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 344: return sys_accept4(static_cast<int>(a0), a1, a2, static_cast<int>(a3));
    case 236: return sys_epoll_create1(0);
    case 237: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 238: case 303: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 280: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 281: return sys_ppoll(a0, a1, a2, true);
    case 306: return sys_timerfd_create(static_cast<int>(a0), static_cast<uint32_t>(a1));
    case 307: return sys_eventfd2(static_cast<uint32_t>(a0), 0);
    case 311: return sys_timerfd_settime(static_cast<int>(a0), static_cast<int>(a1), a2, a3, true);
    case 312: return sys_timerfd_gettime(static_cast<int>(a0), a1, true);
    case 314: return sys_eventfd2(static_cast<uint32_t>(a0), static_cast<uint32_t>(a1));
    case 315: return sys_epoll_create1(static_cast<uint32_t>(a0));
    case 250: return sys_tgkill(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 114: return -ECHILD;
    case 359: return sys_getrandom(a0, a1);
    case 383: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);
    default: return -ENOSYS;
    }
}

// Linux IA-64 syscall table (arch/ia64/include/uapi/asm/unistd.h, base = 1024).
int64_t LinuxAbi::syscall_ia64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5) {
    switch (nr) {
    case 1025: return syscall_generic(93, a0, 0, 0, 0, 0, 0);                                   // exit
    case 1027: return syscall_generic(63, a0, a1, a2, 0, 0, 0);                                 // read
    case 1028: return syscall_generic(64, a0, a1, a2, 0, 0, 0);                                 // write
    case 1029: return sys_close(static_cast<int>(a0));                                          // close
    case 1030: return sys_openat(AT_FDCWD, a0, static_cast<uint32_t>(a1) | 0x241u, static_cast<uint32_t>(a2), false); // creat
    case 1031: return sys_linkat(AT_FDCWD, a0, AT_FDCWD, a1, 0);                                // link
    case 1032: return sys_unlinkat(AT_FDCWD, a0, 0);                                            // unlink
    case 1034: return sys_openat(AT_FDCWD, a0, static_cast<uint32_t>(a1), static_cast<uint32_t>(a2), false); // open
    case 1035: return syscall_generic(49, a0, 0, 0, 0, 0, 0);                                   // chdir
    case 1036: return sys_fchmodat(AT_FDCWD, a0, static_cast<uint32_t>(a1), 0);                 // chmod
    case 1039: return syscall_generic(62, a0, a1, a2, 0, 0, 0);                                 // lseek
    case 1040: return static_cast<int64_t>(getpid());                                           // getpid
    case 1041: return static_cast<int64_t>(getpid());                                           // getppid
    case 1044: return static_cast<int64_t>(getuid());                                           // getuid
    case 1045: return static_cast<int64_t>(geteuid());                                          // geteuid
    case 1047: return static_cast<int64_t>(getgid());                                           // getgid
    case 1048: return static_cast<int64_t>(getegid());                                          // getegid
    case 1054: return sys_faccessat(AT_FDCWD, a0, static_cast<int>(a1), 0);                     // access
    case 1056: return sys_kill(static_cast<int>(a0), static_cast<int>(a1));                     // kill
    case 1057: return sys_renameat2(AT_FDCWD, a0, AT_FDCWD, a1, 0);                             // rename
    case 1058: return sys_mkdirat(AT_FDCWD, a0, static_cast<uint32_t>(a1));                     // mkdir
    case 1059: return sys_unlinkat(AT_FDCWD, a0, 0x200u);                                       // rmdir
    case 1060: return sys_brk(a0);                                                              // brk
    case 1061: return sys_dup(static_cast<int>(a0));                                            // dup
    case 1062: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);           // ioctl
    case 1063: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);                // fcntl
    case 1064: return sys_umask(static_cast<uint32_t>(a0));                                     // umask
    case 1066: return sys_dup2(static_cast<int>(a0), static_cast<int>(a1), false, false);       // dup2
    case 1079: return syscall_generic(169, a0, a1, 0, 0, 0, 0);                                 // gettimeofday
    case 1084: return sys_symlinkat(a0, AT_FDCWD, a1);                                          // symlink
    case 1086: return sys_readlinkat(AT_FDCWD, a0, a1, a2);                                     // readlink
    case 1091: return syscall_generic(46, a0, a1, 0, 0, 0, 0);                                  // ftruncate
    case 1092: return syscall_generic(52, a0, a1, 0, 0, 0, 0);                                  // fchmod
    case 1097: return sys_statfs(a0, a1, 0);                                                    // statfs
    case 1098: return sys_fstatfs(static_cast<int>(a0), a1, 0);                                 // fstatfs
    case 1106: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));  // readv
    case 1107: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));   // writev
    case 1112: return sys_poll(a0, a1, static_cast<int>(a2));                                   // poll
    case 1116: return sys_sysinfo(a0, true);                                                    // sysinfo
    case 1130: return sys_uname(a0, platform_for(_arch));                                       // uname
    case 1151: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(static_cast<int32_t>(a4)), a5); // mmap
    case 1152: return sys_munmap(a0, a1);                                                       // munmap
    case 1155: return sys_mprotect(a0, a1, static_cast<int>(a2));                               // mprotect
    case 1156: return sys_mremap(a0, a1, a2, a3, a4);                                           // mremap
    case 1157: return sys_msync(a0, a1, static_cast<int>(a2));                                  // msync
    case 1168: return syscall_generic(101, a0, a1, 0, 0, 0, 0);                                 // nanosleep
    case 1172: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(static_cast<int32_t>(a4)), a5 << 12); // mmap2
    case 1177: return sys_rt_sigaction(static_cast<int>(a0), a1, a2, a3);                       // rt_sigaction
    case 1179: return sys_rt_sigprocmask(static_cast<int>(a0), a1, a2, a3);                     // rt_sigprocmask
    case 1184: return syscall_generic(17, a0, a1, 0, 0, 0, 0);                                  // getcwd
    case 1190: return sys_socket(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 1191: return sys_bind_connect(false, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 1192: return sys_bind_connect(true, static_cast<int>(a0), a1, static_cast<uint32_t>(a2));
    case 1193: return sys_listen(static_cast<int>(a0), static_cast<int>(a1));
    case 1194: return sys_accept4(static_cast<int>(a0), a1, a2, 0);
    case 1195: return sys_sockname(false, static_cast<int>(a0), a1, a2);
    case 1196: return sys_sockname(true, static_cast<int>(a0), a1, a2);
    case 1197: return sys_socketpair(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 1200: return sys_sendto(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, static_cast<uint32_t>(a5));
    case 1201: return sys_recvfrom(static_cast<int>(a0), a1, a2, static_cast<int>(a3), a4, a5);
    case 1202: return sys_shutdown(static_cast<int>(a0), static_cast<int>(a1));
    case 1203: return sys_setsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, static_cast<uint32_t>(a4));
    case 1204: return sys_getsockopt(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3, a4);
    case 1205: return sys_sendmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 1206: return sys_recvmsg(static_cast<int>(a0), a1, static_cast<int>(a2));
    case 1210: case 1211: case 1212: { // stat / lstat / fstat
        uint8_t* const dst = guest_slice(a1, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        int64_t rc = -1;
        if (nr == 1212) {
            const int hfd = to_host_fd(static_cast<int>(a0));
            if (hfd < 0) return -EBADF;
            rc = ret_errno(fstat(hfd, &st));
        } else {
            rc = stat_at(AT_FDCWD, a0, nr == 1211 ? 0x100u : 0u, &st);
        }
        if (rc < 0) return rc;
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        put(dst, ls);
        return 0;
    }
    case 1214: return syscall_generic(61, a0, a1, a2, 0, 0, 0);                                 // getdents64
    case 1215: return syscall_generic(67, a0, a1, a2, a3, 0, 0);                                // pread64
    case 1216: return syscall_generic(68, a0, a1, a2, a3, 0, 0);                                // pwrite64
    case 1230: return static_cast<int64_t>(getpid());                                           // gettid
    case 1233: return static_cast<int64_t>(getpid());                                           // set_tid_address
    case 1236: return syscall_generic(94, a0, 0, 0, 0, 0, 0);                                   // exit_group
    case 1243: return sys_epoll_create1(0);                                                     // epoll_create
    case 1244: return sys_epoll_ctl(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2), a3);
    case 1245: return sys_epoll_wait(static_cast<int>(a0), a1, static_cast<int>(a2), static_cast<int>(a3));
    case 1254: return sys_clock_get(false, a0, a1, true);                                       // clock_gettime
    case 1255: return sys_clock_get(true, a0, a1, true);                                        // clock_getres
    case 1256: return sys_nanosleep(static_cast<int>(a0), static_cast<uint32_t>(a1), a2, a3, true); // clock_nanosleep
    case 1259: return sys_tgkill(static_cast<int>(a0), static_cast<int>(a1), static_cast<int>(a2));
    case 1282: return syscall_generic(56, a0, a1, a2, a3, 0, 0);                                // openat
    case 1283: return syscall_generic(34, a0, a1, a2, 0, 0, 0);                                 // mkdirat
    case 1287: { // newfstatat
        uint8_t* const dst = guest_slice(a2, sizeof(LinuxStatX64));
        if (!dst) return -EFAULT;
        struct stat st{};
        const int64_t rc = stat_at(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a3), &st);
        if (rc < 0) return rc;
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        put(dst, ls);
        return 0;
    }
    case 1288: return sys_unlinkat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2));    // unlinkat
    case 1289: return sys_renameat2(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, 0);
    case 1290: return sys_linkat(static_cast<int32_t>(a0), a1, static_cast<int32_t>(a2), a3, static_cast<uint32_t>(a4));
    case 1291: return sys_symlinkat(a0, static_cast<int32_t>(a1), a2);
    case 1292: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, a3);
    case 1293: return sys_fchmodat(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), 0);
    case 1294: return sys_faccessat(static_cast<int32_t>(a0), a1, static_cast<int>(a2), 0);
    case 1295: return sys_select(static_cast<int>(a0), a1, a2, a3, a4, true, true);
    case 1296: return sys_ppoll(a0, a1, a2, true);
    case 1309: return sys_eventfd2(static_cast<uint32_t>(a0), 0);
    case 1310: return sys_timerfd_create(static_cast<int>(a0), static_cast<uint32_t>(a1));
    case 1312: return sys_timerfd_settime(static_cast<int>(a0), static_cast<int>(a1), a2, a3, true);
    case 1313: return sys_timerfd_gettime(static_cast<int>(a0), a1, true);
    case 1316: return sys_eventfd2(static_cast<uint32_t>(a0), static_cast<uint32_t>(a1));
    case 1317: return sys_epoll_create1(static_cast<uint32_t>(a0));
    case 1318: return syscall_generic(59, a0, a1, 0, 0, 0, 0);                                  // pipe2
    case 1319: return syscall_generic(24, a0, a1, a2, 0, 0, 0);                                 // dup3
    case 1326: return syscall_generic(261, a0, a1, a2, a3, 0, 0);                               // prlimit64
    case 1338: return sys_getrandom(a0, a1);                                                    // getrandom
    case 1350: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);   // statx
    case 1185: case 1231: case 1298: case 1154: return 0; // sigaltstack, futex, set_robust_list, madvise
    default: return -ENOSYS;
    }
}

} // namespace vrtl
