// vrtl: shared Linux user-space ABI (ELF loader, stack/auxv, and syscall emulation for x86/x86-64/AArch64/RISC-V/PPC64)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "linux_abi.h"

#include "clock.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/ioctl.h"
#include "libc/sys/mman.h"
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
constexpr uint64_t page_down(uint64_t x) { return x & ~(kPage - 1u); }
constexpr uint64_t page_up(uint64_t x) { return (x + kPage - 1u) & ~(kPage - 1u); }

constexpr uint8_t kElfClass32 = 1, kElfClass64 = 2;
constexpr uint16_t kEtExec = 2, kEtDyn = 3, kEm386 = 3, kEmPpc64 = 21, kEmX86_64 = 62, kEmAArch64 = 183, kEmRiscv = 243;
constexpr uint32_t kPtLoad = 1, kPtInterp = 3, kPtPhdr = 6;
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

int translate_open_flags(uint32_t f, bool aarch64) {
    int out = 0;
    const uint32_t acc = f & 3u;
    out |= acc == 0 ? O_RDONLY : acc == 1 ? O_WRONLY : O_RDWR;
    if (f & 00000100u) out |= O_CREAT;
    if (f & 00000200u) out |= O_EXCL;
    if (f & 00001000u) out |= O_TRUNC;
    if (f & 00002000u) out |= O_APPEND;
    if (f & 00004000u) out |= O_NONBLOCK;
    if (f & (aarch64 ? 00040000u : 00200000u)) out |= O_DIRECTORY;
    if (f & (aarch64 ? 00100000u : 00400000u)) out |= O_NOFOLLOW;
    if (f & 02000000u) out |= O_CLOEXEC;
    return out;
}

int translate_prot(int p) {
    int out = 0;
    if (p & 1) out |= PROT_READ;
    if (p & 2) out |= PROT_WRITE;
    if (p & 4) out |= PROT_EXEC;
    return out;
}

int64_t ret_errno(int64_t r) { return r < 0 ? -static_cast<int64_t>(errno ? errno : EIO) : r; }
int host_dirfd(int32_t gfd) { return gfd == -100 ? AT_FDCWD : gfd; }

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

LinuxAbi::LinuxAbi(const char* sysroot) {
    if (sysroot && *sysroot) _sysroot = sysroot;
    else if (const char* env = getenv("VRTL_SYSROOT"); env && *env) _sysroot = env;
}

LinuxAbi::~LinuxAbi() {
    for (const auto& [ptr, sz] : _host_maps) munmap(ptr, sz);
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

std::string LinuxAbi::resolve_path(const char* guest_path) const {
    if (!guest_path) return {};
    if (!_sysroot.empty() && guest_path[0] == '/') {
        std::string cand = _sysroot + guest_path;
        struct stat st{};
        if (stat(cand.c_str(), &st) == 0) return cand;
    }
    return guest_path;
}

bool LinuxAbi::map_guest(uint64_t va, uint64_t len, int prot) {
    const uint64_t start = page_down(va), end = page_up(va + len);
    if (end <= start) return true;
    const uint64_t span = end - start;
    if (_host_base) return end <= _arena_size;
    void* const p = mmap(reinterpret_cast<void*>(static_cast<uintptr_t>(start)), static_cast<size_t>(span), prot | PROT_WRITE,
                         MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
    if (p == MAP_FAILED) return false;
    _host_maps.push_back({p, static_cast<size_t>(span)});
    return true;
}

bool LinuxAbi::load_elf(const char* path, uint64_t base_hint, LoadedElf& out) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open %s\n", path), false;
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
        if (!read_all(fd, &eh, sizeof(eh), 0) || eh.machine != want_mach) return close(fd), false;
        type = eh.type, phnum = eh.phnum, phent = eh.phentsize, phoff = eh.phoff, entry = eh.entry, eflags = eh.flags;
    } else {
        Elf32Ehdr eh{};
        if (!read_all(fd, &eh, sizeof(eh), 0) || eh.machine != want_mach) return close(fd), false;
        type = eh.type, phnum = eh.phnum, phent = eh.phentsize, phoff = eh.phoff, entry = eh.entry, eflags = eh.flags;
    }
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
            if (s.vaddr < min_va) min_va = s.vaddr;
            if (s.vaddr + s.memsz > max_va) max_va = s.vaddr + s.memsz;
        }
        if (s.type == kPtInterp && s.filesz > 1 && s.filesz < 4096) {
            out.interp.resize(static_cast<size_t>(s.filesz));
            if (!read_all(fd, out.interp.data(), static_cast<size_t>(s.filesz), static_cast<off_t>(s.off))) return close(fd), false;
            while (!out.interp.empty() && out.interp.back() == '\0') out.interp.pop_back();
        }
    }
    if (min_va >= max_va) return close(fd), false;
    const uint64_t span = page_up(max_va) - page_down(min_va);
    uint64_t bias = 0;
    if (type == kEtDyn) {
        if (!_host_base) {
            void* const p = mmap(reinterpret_cast<void*>(static_cast<uintptr_t>(base_hint)), static_cast<size_t>(span), PROT_READ | PROT_WRITE,
                                 MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
            if (p == MAP_FAILED) return close(fd), false;
            _host_maps.push_back({p, static_cast<size_t>(span)});
            bias = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(p)) - page_down(min_va);
        } else {
            bias = base_hint - page_down(min_va);
            if (bias + max_va > _arena_size) return close(fd), false;
        }
    } else if (!_host_base) {
        if (!map_guest(min_va, max_va - min_va, PROT_READ | PROT_WRITE)) return close(fd), false;
    } else if (max_va > _arena_size) {
        return close(fd), false;
    }
    uint64_t phdr_va = 0;
    for (const Seg& s : segs) {
        if (s.type == kPtPhdr) phdr_va = bias + s.vaddr;
        if (s.type != kPtLoad || !s.memsz) continue;
        const uint64_t dst_va = bias + s.vaddr;
        if (s.filesz && !read_all(fd, guest_ptr(dst_va), static_cast<size_t>(s.filesz), static_cast<off_t>(s.off))) return close(fd), false;
        if (s.memsz > s.filesz) memset(guest_ptr(dst_va + s.filesz), 0, static_cast<size_t>(s.memsz - s.filesz));
        if (!phdr_va && phoff >= s.off && phoff < s.off + s.filesz) phdr_va = dst_va + (phoff - s.off);
    }
    close(fd);
    out.entry = bias + entry, out.phdr = phdr_va, out.load_bias = bias;
    out.min_va = bias + page_down(min_va), out.max_va = bias + page_up(max_va);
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
    if (_mode64 && !arena_base && sizeof(uintptr_t) < 8) return fprintf(stderr, "vrtl: 64-bit ELF requires a 64-bit host\n"), false;

    if (arena_base) {
        _host_base = arena_base;
        _arena_size = arena_size > reserved_top ? arena_size - reserved_top : 0;
        if (_arena_size < (4ull << 20)) return fprintf(stderr, "vrtl: insufficient guest arena memory\n"), false;
    } else {
        bool use_arena = !_mode64;
        if (_mode64) {
            const int fd = open(path, O_RDONLY);
            if (fd < 0) return false;
            Elf64Ehdr eh{};
            bool need_probe = false;
            uint64_t min_va = ~0ull, max_va = 0;
            if (read_all(fd, &eh, sizeof(eh), 0) && eh.type == kEtExec) {
                need_probe = true;
                for (uint16_t i = 0; i < eh.phnum; ++i) {
                    Elf64Phdr ph{};
                    if (read_all(fd, &ph, sizeof(ph), static_cast<off_t>(eh.phoff + uint64_t{i} * eh.phentsize)) && ph.type == kPtLoad && ph.memsz) {
                        if (ph.vaddr < min_va) min_va = ph.vaddr;
                        if (ph.vaddr + ph.memsz > max_va) max_va = ph.vaddr + ph.memsz;
                    }
                }
            }
            close(fd);
            if (need_probe && min_va < max_va) {
                const uint64_t lo = page_down(min_va), span = page_up(max_va) - lo;
                void* const probe = mmap(reinterpret_cast<void*>(static_cast<uintptr_t>(lo)), static_cast<size_t>(span), PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
                if (probe == MAP_FAILED) use_arena = true;
                else {
                    const bool exact = reinterpret_cast<uintptr_t>(probe) == static_cast<uintptr_t>(lo);
                    munmap(probe, static_cast<size_t>(span));
                    if (!exact) use_arena = true;
                }
            }
        }
        if (use_arena) {
#if defined(__linux__) && defined(MAP_NORESERVE)
            constexpr uint64_t kArena = sizeof(uintptr_t) == 8 ? (1ull << 30) : (256ull << 20);
            void* const p = mmap(nullptr, static_cast<size_t>(kArena), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
            if (p != MAP_FAILED) {
                _host_base = static_cast<uint8_t*>(p);
                _arena_size = kArena;
                _arena_mmap = true;
            }
#endif
            if (!_host_base) return fprintf(stderr, "vrtl: cannot reserve guest address space\n"), false;
        }
    }

    LoadedElf main_elf{}, interp_elf{};
    const uint64_t main_hint = !_host_base ? 0x550000000000ull : (_arena_size >= (256ull << 20) ? 0x04000000ull : 0x01000000ull);
    if (!load_elf(path, main_hint, main_elf)) return fprintf(stderr, "vrtl: failed to load ELF %s\n", path), false;
    uint64_t entry = main_elf.entry, interp_base = 0;
    uint32_t entry_flags = main_elf.elf_flags;
    if (!main_elf.interp.empty()) {
        const std::string ipath = resolve_path(main_elf.interp.c_str());
        const uint64_t ihint = !_host_base ? 0x7F0000000000ull : (_arena_size >= (256ull << 20) ? 0x10000000ull : 0x02000000ull);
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
        memcpy(opd, guest_ptr(entry), sizeof(opd));
        entry = opd[0], _ppc_toc = opd[1];
    }

    constexpr uint64_t kStackSize = 8ull << 20;
    uint64_t stack_top = 0;
    if (!_host_base) {
        constexpr uint64_t kBrkReserve = 64ull << 20;
        void* const brk_mem = mmap(reinterpret_cast<void*>(static_cast<uintptr_t>(main_elf.max_va)), static_cast<size_t>(kBrkReserve),
                                   PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (brk_mem == MAP_FAILED) return false;
        _host_maps.push_back({brk_mem, static_cast<size_t>(kBrkReserve)});
        _brk_start = _brk_cur = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(brk_mem));
        _brk_limit = _brk_start + kBrkReserve;
        void* const stk = mmap(nullptr, static_cast<size_t>(kStackSize), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (stk == MAP_FAILED) return false;
        _host_maps.push_back({stk, static_cast<size_t>(kStackSize)});
        stack_top = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(stk)) + kStackSize - 64u;
    } else {
        _brk_start = _brk_cur = main_elf.max_va;
        const uint64_t stk_size = _arena_size >= (64ull << 20) ? kStackSize : (_arena_size / 8u & ~(kPage - 1u));
        stack_top = _arena_size - kPage;
        _mmap_top = page_down(stack_top - stk_size - kPage);
        _brk_limit = _mmap_top > (16ull << 20) ? _mmap_top - (16ull << 20) : _mmap_top;
    }

    uint64_t sp = stack_top & ~15ull;
    auto push_bytes = [&](const void* src, size_t n) -> uint64_t {
        sp -= n;
        memcpy(guest_ptr(sp), src, n);
        return sp;
    };
    uint8_t rand16[16];
    for (uint32_t i = 0; i < 16; ++i) rand16[i] = static_cast<uint8_t>((now_ns() >> (i * 3u)) ^ (i * 0x5Au + 0x13u));
    const uint64_t rand_va = push_bytes(rand16, sizeof(rand16));
    const char* plat = platform_for(arch);
    const uint64_t plat_va = push_bytes(plat, strlen(plat) + 1u);
    const uint64_t execfn_va = push_bytes(path, strlen(path) + 1u);

    std::vector<uint64_t> argv_vas, envp_vas;
    for (int i = 0; i < argc; ++i) argv_vas.push_back(push_bytes(argv[i], strlen(argv[i]) + 1u));
    if (envp) {
        for (int i = 0; envp[i]; ++i) envp_vas.push_back(push_bytes(envp[i], strlen(envp[i]) + 1u));
    } else {
        const char* def_env = "PATH=/usr/local/bin:/usr/bin:/bin";
        envp_vas.push_back(push_bytes(def_env, strlen(def_env) + 1u));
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
    sp = (sp - words * word) & ~15ull;
    uint64_t cur = sp;
    auto put_word = [&](uint64_t v) {
        if (_mode64) memcpy(guest_ptr(cur), &v, 8);
        else {
            const uint32_t v32 = static_cast<uint32_t>(v);
            memcpy(guest_ptr(cur), &v32, 4);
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
    if (addr == 0 || addr < _brk_start || addr > _brk_limit) return static_cast<int64_t>(_brk_cur);
    if (addr > _brk_cur) memset(guest_ptr(_brk_cur), 0, static_cast<size_t>(addr - _brk_cur));
    _brk_cur = addr;
    return static_cast<int64_t>(_brk_cur);
}

int64_t LinuxAbi::sys_mmap(uint64_t addr, uint64_t len, int prot, int flags, int fd, uint64_t off) {
    if (!len) return -EINVAL;
    const uint64_t span = page_up(len);
    const bool anon = (flags & kLinuxMapAnon) != 0, fixed = (flags & kLinuxMapFixed) != 0;
    if (!_host_base) {
        int hflags = MAP_PRIVATE | (anon ? MAP_ANONYMOUS : 0) | (fixed ? MAP_FIXED : 0);
        const int hprot = translate_prot(prot);
        void* const p = mmap(reinterpret_cast<void*>(static_cast<uintptr_t>(addr)), static_cast<size_t>(span),
                             anon ? hprot : (hprot | PROT_READ), hflags, anon ? -1 : fd, anon ? 0 : static_cast<off_t>(off));
        if (p == MAP_FAILED) return -static_cast<int64_t>(errno ? errno : ENOMEM);
        if (prot & 4) _code_dirty = true;
        return static_cast<int64_t>(reinterpret_cast<uintptr_t>(p));
    }
    uint64_t va = 0;
    if (fixed && addr) {
        va = page_down(addr);
        if (va + span > _arena_size) return -ENOMEM;
    } else {
        if (span >= _mmap_top || _mmap_top - span <= _brk_cur + kPage) return -ENOMEM;
        _mmap_top = page_down(_mmap_top - span);
        va = _mmap_top;
    }
    memset(guest_ptr(va), 0, static_cast<size_t>(span));
    if (!anon && fd >= 0) {
        size_t done = 0;
        while (done < len) {
            const ssize_t r = pread(fd, guest_ptr(va + done), static_cast<size_t>(len - done), static_cast<off_t>(off + done));
            if (r <= 0) break;
            done += static_cast<size_t>(r);
        }
    }
    if (prot & 4) _code_dirty = true;
    return static_cast<int64_t>(va);
}

int64_t LinuxAbi::sys_munmap(uint64_t addr, uint64_t len) {
    if (!len) return -EINVAL;
    _code_dirty = true;
    if (!_host_base) return ret_errno(munmap(reinterpret_cast<void*>(static_cast<uintptr_t>(addr)), static_cast<size_t>(page_up(len))));
    return 0;
}

int64_t LinuxAbi::sys_mprotect(uint64_t addr, uint64_t len, int prot) {
    if (prot & 4) _code_dirty = true;
    if (!_host_base) return ret_errno(mprotect(reinterpret_cast<void*>(static_cast<uintptr_t>(page_down(addr))),
                                               static_cast<size_t>(page_up(len + (addr & (kPage - 1u)))), translate_prot(prot)));
    return 0;
}

int64_t LinuxAbi::sys_mremap(uint64_t old_addr, uint64_t old_len, uint64_t new_len, uint64_t flags, uint64_t new_addr) {
    if (!new_len) return -EINVAL;
    if (page_up(new_len) <= page_up(old_len)) return static_cast<int64_t>(old_addr);
    if (!(flags & 1u)) return -ENOMEM;
    const int64_t dst = sys_mmap((flags & 2u) ? new_addr : 0, new_len, 3, kLinuxMapAnon | ((flags & 2u) ? kLinuxMapFixed : 0), -1, 0);
    if (dst < 0) return dst;
    memcpy(guest_ptr(static_cast<uint64_t>(dst)), guest_ptr(old_addr), static_cast<size_t>(old_len));
    sys_munmap(old_addr, old_len);
    return dst;
}

int64_t LinuxAbi::sys_ioctl(int fd, uint32_t cmd, uint64_t arg) {
    if (cmd == 0x5401u || cmd == 0x402C7413u) { // TCGETS (x86/generic + PowerPC)
        termios t{};
        if (tcgetattr(fd, &t) < 0) return -ENOTTY;
        if (arg) memset(guest_ptr(arg), 0, 36);
        return 0;
    }
    if (cmd == 0x5413u || cmd == 0x40087468u) { // TIOCGWINSZ (x86/generic + PowerPC)
        winsize ws{25, 80, 0, 0};
        if (ioctl(fd, TIOCGWINSZ, &ws) < 0) return -ENOTTY;
        if (arg) memcpy(guest_ptr(arg), &ws, sizeof(ws));
        return 0;
    }
    return -ENOTTY;
}

int64_t LinuxAbi::sys_fcntl(int fd, int cmd, uint64_t arg) {
    const bool alt_open_bits = _arch == LinuxArch::kAArch64 || _arch == LinuxArch::kPpc64;
    if (cmd == 0) return ret_errno(fcntl(fd, F_DUPFD, static_cast<int>(arg)));
    if (cmd == 1) return ret_errno(fcntl(fd, F_GETFD));
    if (cmd == 2) return ret_errno(fcntl(fd, F_SETFD, static_cast<int>(arg)));
    if (cmd == 3) return ret_errno(fcntl(fd, F_GETFL));
    if (cmd == 4) return ret_errno(fcntl(fd, F_SETFL, translate_open_flags(static_cast<uint32_t>(arg), alt_open_bits)));
    if (cmd == 1030) return ret_errno(fcntl(fd, F_DUPFD_CLOEXEC, static_cast<int>(arg)));
    return -EINVAL;
}

int64_t LinuxAbi::sys_readv_writev(bool is_write, int fd, uint64_t iov_va, int cnt) {
    if (cnt < 0 || cnt > 1024) return -EINVAL;
    std::vector<iovec> iov(static_cast<size_t>(cnt));
    for (int i = 0; i < cnt; ++i) {
        if (_mode64) {
            uint64_t pair[2]{};
            memcpy(pair, guest_ptr(iov_va + static_cast<uint64_t>(i) * 16u), 16);
            iov[static_cast<size_t>(i)] = {pair[0] ? guest_ptr(pair[0]) : nullptr, static_cast<size_t>(pair[1])};
        } else {
            uint32_t pair[2]{};
            memcpy(pair, guest_ptr(iov_va + static_cast<uint32_t>(i) * 8u), 8);
            iov[static_cast<size_t>(i)] = {pair[0] ? guest_ptr(pair[0]) : nullptr, pair[1]};
        }
    }
    return ret_errno(is_write ? writev(fd, iov.data(), cnt) : readv(fd, iov.data(), cnt));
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
            memcpy(guest_ptr(out_va), out, sizeof(out));
        } else {
            uint32_t out[2] = {static_cast<uint32_t>(ts.tv_sec), static_cast<uint32_t>(ts.tv_nsec)};
            memcpy(guest_ptr(out_va), out, sizeof(out));
        }
    }
    return 0;
}

int64_t LinuxAbi::sys_statx(int32_t dfd, uint64_t path_va, uint32_t flags, uint64_t out_va) {
    const int hdfd = host_dirfd(dfd);
    const char* p = path_va ? reinterpret_cast<const char*>(guest_ptr(path_va)) : nullptr;
    struct stat st{};
    int rc = -1;
    if ((flags & 0x1000u) && (!p || !*p)) rc = fstat(hdfd, &st);
    else if (hdfd == AT_FDCWD) {
        const std::string rp = resolve_path(p);
        rc = (flags & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
    } else return -ENOSYS;
    if (rc < 0) return ret_errno(rc);
    LinuxStatx sx{};
    fill_statx(sx, st);
    memcpy(guest_ptr(out_va), &sx, sizeof(sx));
    return 0;
}

int64_t LinuxAbi::sys_getrandom(uint64_t buf_va, size_t len) {
    uint8_t* dst = guest_ptr(buf_va);
    uint64_t s = now_ns() ^ 0x9E3779B97F4A7C15ull;
    for (size_t i = 0; i < len; ++i) {
        s ^= s << 13, s ^= s >> 7, s ^= s << 17;
        dst[i] = static_cast<uint8_t>(s);
    }
    return static_cast<int64_t>(len);
}

int64_t LinuxAbi::sys_uname(uint64_t buf_va, const char* machine_name) {
    struct { char sys[65], node[65], rel[65], ver[65], mach[65], dom[65]; } u{};
    strcpy(u.sys, "Linux");
    gethostname(u.node, sizeof(u.node) - 1u);
    strcpy(u.rel, "6.12.0-vrtl");
    strcpy(u.ver, "#1 SMP");
    strcpy(u.mach, machine_name);
    memcpy(guest_ptr(buf_va), &u, sizeof(u));
    return 0;
}

int64_t LinuxAbi::sys_readlinkat(int32_t dfd, uint64_t path_va, uint64_t buf_va, size_t len) {
    const int hdfd = host_dirfd(dfd);
    const char* p = path_va ? reinterpret_cast<const char*>(guest_ptr(path_va)) : nullptr;
    if (p && !strcmp(p, "/proc/self/exe")) {
        const size_t n = _exe_path.size() < len ? _exe_path.size() : len;
        memcpy(guest_ptr(buf_va), _exe_path.data(), n);
        return static_cast<int64_t>(n);
    }
    if (hdfd != AT_FDCWD) return -ENOSYS;
    return ret_errno(readlink(resolve_path(p).c_str(), reinterpret_cast<char*>(guest_ptr(buf_va)), len));
}

// Linux asm-generic 64-bit syscall table (AArch64 + RISC-V 64)
int64_t LinuxAbi::syscall_generic(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5) {
    auto cstr = [&](uint64_t p) -> const char* { return p ? reinterpret_cast<const char*>(guest_ptr(p)) : nullptr; };
    const bool aa64 = _arch == LinuxArch::kAArch64 || _arch == LinuxArch::kPpc64;
    switch (nr) {
    case 17: { // getcwd
        if (!a1) return -EINVAL;
        char* const res = getcwd(reinterpret_cast<char*>(guest_ptr(a0)), static_cast<size_t>(a1));
        return res ? static_cast<int64_t>(strlen(res) + 1u) : -static_cast<int64_t>(errno ? errno : ERANGE);
    }
    case 23: return ret_errno(dup(static_cast<int>(a0)));
    case 24: return ret_errno(dup3(static_cast<int>(a0), static_cast<int>(a1), (a2 & 02000000u) ? O_CLOEXEC : 0));
    case 25: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 29: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 34: return host_dirfd(static_cast<int32_t>(a0)) == AT_FDCWD ? ret_errno(mkdir(cstr(a1), static_cast<mode_t>(a2))) : -ENOSYS;
    case 35: return host_dirfd(static_cast<int32_t>(a0)) == AT_FDCWD ? ret_errno((a2 & 0x200u) ? rmdir(cstr(a1)) : unlink(cstr(a1))) : -ENOSYS;
    case 46: return ret_errno(ftruncate(static_cast<int>(a0), static_cast<off_t>(a1)));
    case 48: case 439: return host_dirfd(static_cast<int32_t>(a0)) == AT_FDCWD ? ret_errno(access(resolve_path(cstr(a1)).c_str(), static_cast<int>(a2))) : -ENOSYS;
    case 49: return ret_errno(chdir(cstr(a0)));
    case 52: return ret_errno(fchmod(static_cast<int>(a0), static_cast<mode_t>(a1)));
    case 56: { // openat
        const int dfd = host_dirfd(static_cast<int32_t>(a0));
        const std::string p = dfd == AT_FDCWD ? resolve_path(cstr(a1)) : std::string(cstr(a1) ? cstr(a1) : "");
        return ret_errno(openat(dfd, p.c_str(), translate_open_flags(static_cast<uint32_t>(a2), aa64), static_cast<mode_t>(a3)));
    }
    case 57: return ret_errno(close(static_cast<int>(a0)));
    case 59: { // pipe2
        int fds[2]{};
        const int rc = pipe2(fds, translate_open_flags(static_cast<uint32_t>(a1), aa64) & (O_CLOEXEC | O_NONBLOCK));
        if (rc < 0) return ret_errno(rc);
        memcpy(guest_ptr(a0), fds, sizeof(fds));
        return 0;
    }
    case 61: { // getdents64
#if defined(__linux__) && defined(SYS_getdents64)
        return ret_errno(static_cast<int64_t>(::syscall(SYS_getdents64, static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2))));
#else
        return -ENOSYS;
#endif
    }
    case 62: return ret_errno(lseek(static_cast<int>(a0), static_cast<off_t>(a1), static_cast<int>(a2)));
    case 63: return ret_errno(read(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2)));
    case 64: return ret_errno(write(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2)));
    case 65: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 66: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 67: return ret_errno(pread(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2), static_cast<off_t>(a3)));
    case 68: return ret_errno(pwrite(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2), static_cast<off_t>(a3)));
    case 78: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, static_cast<size_t>(a3));
    case 79: { // newfstatat
        const int dfd = host_dirfd(static_cast<int32_t>(a0));
        const char* p = cstr(a1);
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && (!p || !*p)) rc = fstat(dfd, &st);
        else if (dfd == AT_FDCWD) {
            const std::string rp = resolve_path(p);
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStatGeneric ls{};
        fill_stat_generic(ls, st);
        memcpy(guest_ptr(a2), &ls, sizeof(ls));
        return 0;
    }
    case 80: { // fstat
        struct stat st{};
        const int rc = fstat(static_cast<int>(a0), &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatGeneric ls{};
        fill_stat_generic(ls, st);
        memcpy(guest_ptr(a1), &ls, sizeof(ls));
        return 0;
    }
    case 82: case 83: return ret_errno(fsync(static_cast<int>(a0)));
    case 93: case 94: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0; // exit / exit_group
    case 96: return static_cast<int64_t>(getpid()); // set_tid_address
    case 98: case 99: return 0; // futex / set_robust_list
    case 101: { // nanosleep
        struct { int64_t s, ns; } req{};
        memcpy(&req, guest_ptr(a0), sizeof(req));
        timespec ts{static_cast<time_t>(req.s), static_cast<long>(req.ns)}, rem{};
        const int rc = nanosleep(&ts, &rem);
        if (rc < 0 && a1) {
            struct { int64_t s, ns; } o{static_cast<int64_t>(rem.tv_sec), static_cast<int64_t>(rem.tv_nsec)};
            memcpy(guest_ptr(a1), &o, sizeof(o));
        }
        return ret_errno(rc);
    }
    case 113: return sys_clock_get(false, a0, a1, true);
    case 114: return sys_clock_get(true, a0, a1, true);
    case 123: { // sched_getaffinity
        if (a1 < 8) return -EINVAL;
        memset(guest_ptr(a2), 0, static_cast<size_t>(a1));
        uint8_t one = 1;
        memcpy(guest_ptr(a2), &one, 1);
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
            memcpy(guest_ptr(a0), tv, sizeof(tv));
        }
        if (a1) memset(guest_ptr(a1), 0, 8);
        return 0;
    }
    case 172: case 173: case 178: return static_cast<int64_t>(getpid()); // getpid / getppid / gettid
    case 174: return static_cast<int64_t>(getuid());
    case 175: return static_cast<int64_t>(geteuid());
    case 176: return static_cast<int64_t>(getgid());
    case 177: return static_cast<int64_t>(getegid());
    case 179: if (a0) memset(guest_ptr(a0), 0, 112); return 0; // sysinfo
    case 214: return sys_brk(a0);
    case 215: return sys_munmap(a0, a1);
    case 216: return sys_mremap(a0, a1, a2, a3, a4);
    case 222: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(a4), a5);
    case 226: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 233: return 0; // madvise
    case 261: { // prlimit64
        if (a3) {
            uint64_t lim[2] = {~0ull, ~0ull};
            if (a1 == 3) lim[0] = 8ull << 20;
            else if (a1 == 7) lim[0] = 1024, lim[1] = 4096;
            memcpy(guest_ptr(a3), lim, sizeof(lim));
        }
        return 0;
    }
    case 276: return host_dirfd(static_cast<int32_t>(a0)) == AT_FDCWD && host_dirfd(static_cast<int32_t>(a2)) == AT_FDCWD ? ret_errno(rename(cstr(a1), cstr(a3))) : -ENOSYS;
    case 278: return sys_getrandom(a0, static_cast<size_t>(a1));
    case 291: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);
    case 293: return -ENOSYS; // rseq
    default: return -ENOSYS;
    }
}

int64_t LinuxAbi::syscall_x86_64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5,
                                 uint64_t& fs_base, uint64_t& gs_base) {
    auto cstr = [&](uint64_t p) -> const char* { return p ? reinterpret_cast<const char*>(guest_ptr(p)) : nullptr; };
    switch (nr) {
    case 0: return ret_errno(read(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2)));
    case 1: return ret_errno(write(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2)));
    case 2: return ret_errno(open(resolve_path(cstr(a0)).c_str(), translate_open_flags(static_cast<uint32_t>(a1), false), static_cast<mode_t>(a2)));
    case 3: return ret_errno(close(static_cast<int>(a0)));
    case 4: case 6: {
        const std::string p = resolve_path(cstr(a0));
        struct stat st{};
        const int rc = nr == 4 ? stat(p.c_str(), &st) : lstat(p.c_str(), &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(guest_ptr(a1), &ls, sizeof(ls));
        return 0;
    }
    case 5: {
        struct stat st{};
        const int rc = fstat(static_cast<int>(a0), &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(guest_ptr(a1), &ls, sizeof(ls));
        return 0;
    }
    case 7: return ret_errno(poll(reinterpret_cast<pollfd*>(guest_ptr(a0)), static_cast<nfds_t>(a1), static_cast<int>(a2)));
    case 8: return ret_errno(lseek(static_cast<int>(a0), static_cast<off_t>(a1), static_cast<int>(a2)));
    case 9: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(a4), a5);
    case 10: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 11: return sys_munmap(a0, a1);
    case 12: return sys_brk(a0);
    case 13: case 14: case 131: return 0;
    case 16: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 17: return ret_errno(pread(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2), static_cast<off_t>(a3)));
    case 18: return ret_errno(pwrite(static_cast<int>(a0), guest_ptr(a1), static_cast<size_t>(a2), static_cast<off_t>(a3)));
    case 19: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 20: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 21: return ret_errno(access(resolve_path(cstr(a0)).c_str(), static_cast<int>(a1)));
    case 22: { int fds[2]{}; const int rc = pipe(fds); if (rc < 0) return ret_errno(rc); memcpy(guest_ptr(a0), fds, sizeof(fds)); return 0; }
    case 24: case 28: return 0;
    case 25: return sys_mremap(a0, a1, a2, a3, a4);
    case 32: return ret_errno(dup(static_cast<int>(a0)));
    case 33: return ret_errno(dup2(static_cast<int>(a0), static_cast<int>(a1)));
    case 35: return syscall_generic(101, a0, a1, 0, 0, 0, 0);
    case 39: case 110: case 186: return static_cast<int64_t>(getpid());
    case 60: case 231: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0;
    case 63: return sys_uname(a0, "x86_64");
    case 72: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 74: case 75: return ret_errno(fsync(static_cast<int>(a0)));
    case 77: return ret_errno(ftruncate(static_cast<int>(a0), static_cast<off_t>(a1)));
    case 79: return syscall_generic(17, a0, a1, 0, 0, 0, 0);
    case 80: return ret_errno(chdir(cstr(a0)));
    case 82: return ret_errno(rename(cstr(a0), cstr(a1)));
    case 83: return ret_errno(mkdir(cstr(a0), static_cast<mode_t>(a1)));
    case 84: return ret_errno(rmdir(cstr(a0)));
    case 86: return ret_errno(link(cstr(a0), cstr(a1)));
    case 87: return ret_errno(unlink(cstr(a0)));
    case 88: return ret_errno(symlink(cstr(a0), cstr(a1)));
    case 89: return sys_readlinkat(-100, a0, a1, static_cast<size_t>(a2));
    case 90: return ret_errno(chmod(cstr(a0), static_cast<mode_t>(a1)));
    case 91: return ret_errno(fchmod(static_cast<int>(a0), static_cast<mode_t>(a1)));
    case 95: return static_cast<int64_t>(umask(static_cast<mode_t>(a0)));
    case 96: return syscall_generic(169, a0, a1, 0, 0, 0, 0);
    case 97: return syscall_generic(261, 0, a0, 0, a1, 0, 0);
    case 99: if (a0) memset(guest_ptr(a0), 0, 112); return 0;
    case 102: return static_cast<int64_t>(getuid());
    case 104: return static_cast<int64_t>(getgid());
    case 107: return static_cast<int64_t>(geteuid());
    case 108: return static_cast<int64_t>(getegid());
    case 157: return 0;
    case 158: { // arch_prctl
        if (a0 == 0x1002) { fs_base = a1; return 0; }
        if (a0 == 0x1001) { gs_base = a1; return 0; }
        if (a0 == 0x1003) { memcpy(guest_ptr(a1), &fs_base, 8); return 0; }
        if (a0 == 0x1004) { memcpy(guest_ptr(a1), &gs_base, 8); return 0; }
        return -EINVAL;
    }
    case 201: { const int64_t t = static_cast<int64_t>(time(nullptr)); if (a0) memcpy(guest_ptr(a0), &t, 8); return t; }
    case 202: case 273: return 0;
    case 204: return syscall_generic(123, a0, a1, a2, 0, 0, 0);
    case 217: return syscall_generic(61, a0, a1, a2, 0, 0, 0);
    case 218: return static_cast<int64_t>(getpid());
    case 228: return sys_clock_get(false, a0, a1, true);
    case 229: return sys_clock_get(true, a0, a1, true);
    case 257: return syscall_generic(56, a0, a1, a2, a3, 0, 0);
    case 262: { // newfstatat (x86-64 stat layout)
        const int dfd = host_dirfd(static_cast<int32_t>(a0));
        const char* p = cstr(a1);
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && (!p || !*p)) rc = fstat(dfd, &st);
        else if (dfd == AT_FDCWD) {
            const std::string rp = resolve_path(p);
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(guest_ptr(a2), &ls, sizeof(ls));
        return 0;
    }
    case 263: return syscall_generic(35, a0, a1, a2, 0, 0, 0);
    case 267: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, static_cast<size_t>(a3));
    case 269: case 439: return syscall_generic(48, a0, a1, a2, 0, 0, 0);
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
    auto cstr = [&](uint32_t p) -> const char* { return p ? reinterpret_cast<const char*>(guest_ptr(p)) : nullptr; };
    switch (nr) {
    case 1: case 252: _exit_code = static_cast<int>(a0 & 0xFFu), _stopped = true; return 0;
    case 3: return ret_errno(read(static_cast<int>(a0), guest_ptr(a1), a2));
    case 4: return ret_errno(write(static_cast<int>(a0), guest_ptr(a1), a2));
    case 5: return ret_errno(open(resolve_path(cstr(a0)).c_str(), translate_open_flags(a1, false), static_cast<mode_t>(a2)));
    case 6: return ret_errno(close(static_cast<int>(a0)));
    case 10: return ret_errno(unlink(cstr(a0)));
    case 12: return ret_errno(chdir(cstr(a0)));
    case 13: { const uint32_t t = static_cast<uint32_t>(time(nullptr)); if (a0) memcpy(guest_ptr(a0), &t, 4); return static_cast<int64_t>(t); }
    case 19: return ret_errno(lseek(static_cast<int>(a0), static_cast<int32_t>(a1), static_cast<int>(a2)));
    case 20: case 64: case 224: case 258: return static_cast<int64_t>(getpid());
    case 24: case 199: return static_cast<int64_t>(getuid());
    case 33: return ret_errno(access(resolve_path(cstr(a0)).c_str(), static_cast<int>(a1)));
    case 38: return ret_errno(rename(cstr(a0), cstr(a1)));
    case 39: return ret_errno(mkdir(cstr(a0), static_cast<mode_t>(a1)));
    case 40: return ret_errno(rmdir(cstr(a0)));
    case 41: return ret_errno(dup(static_cast<int>(a0)));
    case 42: { int fds[2]{}; const int rc = pipe(fds); if (rc < 0) return ret_errno(rc); memcpy(guest_ptr(a0), fds, sizeof(fds)); return 0; }
    case 45: return sys_brk(a0);
    case 47: case 200: return static_cast<int64_t>(getgid());
    case 49: case 201: return static_cast<int64_t>(geteuid());
    case 50: case 202: return static_cast<int64_t>(getegid());
    case 54: return sys_ioctl(static_cast<int>(a0), a1, a2);
    case 55: case 221: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 60: return static_cast<int64_t>(umask(static_cast<mode_t>(a0)));
    case 63: return ret_errno(dup2(static_cast<int>(a0), static_cast<int>(a1)));
    case 78: {
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        if (a0) { uint32_t tv[2] = {static_cast<uint32_t>(ts.tv_sec), static_cast<uint32_t>(ts.tv_nsec / 1000)}; memcpy(guest_ptr(a0), tv, sizeof(tv)); }
        if (a1) memset(guest_ptr(a1), 0, 8);
        return 0;
    }
    case 85: return sys_readlinkat(-100, a0, a1, a2);
    case 90: { uint32_t ma[6]{}; memcpy(ma, guest_ptr(a0), sizeof(ma)); return sys_mmap(ma[0], ma[1], static_cast<int>(ma[2]), static_cast<int>(ma[3]), static_cast<int32_t>(ma[4]), ma[5]); }
    case 91: return sys_munmap(a0, a1);
    case 93: return ret_errno(ftruncate(static_cast<int>(a0), static_cast<off_t>(a1)));
    case 106: case 107: case 108: {
        struct stat st{};
        const int rc = nr == 108 ? fstat(static_cast<int>(a0), &st) : (nr == 106 ? stat(resolve_path(cstr(a0)).c_str(), &st) : lstat(resolve_path(cstr(a0)).c_str(), &st));
        if (rc < 0) return ret_errno(rc);
        LinuxStat32 ls{};
        fill_stat32(ls, st);
        memcpy(guest_ptr(a1), &ls, sizeof(ls));
        return 0;
    }
    case 122: return sys_uname(a0, "i686");
    case 125: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 140: {
        const off_t r_off = lseek(static_cast<int>(a0), static_cast<off_t>((static_cast<int64_t>(a1) << 32) | a2), static_cast<int>(a4));
        if (r_off < 0) return ret_errno(-1);
        const int64_t out = static_cast<int64_t>(r_off);
        memcpy(guest_ptr(a3), &out, 8);
        return 0;
    }
    case 145: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 146: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 162: {
        uint32_t req[2]{};
        memcpy(req, guest_ptr(a0), sizeof(req));
        timespec ts{static_cast<time_t>(req[0]), static_cast<long>(req[1])}, rem{};
        const int rc = nanosleep(&ts, &rem);
        if (rc < 0 && a1) { uint32_t o[2] = {static_cast<uint32_t>(rem.tv_sec), static_cast<uint32_t>(rem.tv_nsec)}; memcpy(guest_ptr(a1), o, sizeof(o)); }
        return ret_errno(rc);
    }
    case 163: return sys_mremap(a0, a1, a2, a3, a4);
    case 174: case 175: case 186: case 219: case 240: case 311: case 422: return 0;
    case 183: return syscall_generic(17, a0, a1, 0, 0, 0, 0);
    case 191: { if (a1) { uint32_t lim[2] = {a0 == 3 ? (8u << 20) : a0 == 7 ? 1024u : ~0u, a0 == 7 ? 4096u : ~0u}; memcpy(guest_ptr(a1), lim, sizeof(lim)); } return 0; }
    case 192: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int32_t>(a4), uint64_t{a5} << 12);
    case 195: case 196: case 197: {
        struct stat st{};
        const int rc = nr == 197 ? fstat(static_cast<int>(a0), &st) : (nr == 195 ? stat(resolve_path(cstr(a0)).c_str(), &st) : lstat(resolve_path(cstr(a0)).c_str(), &st));
        if (rc < 0) return ret_errno(rc);
        LinuxStat64_32 ls{};
        fill_stat64_32(ls, st);
        memcpy(guest_ptr(a1), &ls, sizeof(ls));
        return 0;
    }
    case 220: return syscall_generic(61, a0, a1, a2, 0, 0, 0);
    case 243: { // set_thread_area
        struct { uint32_t entry_number, base_addr, limit, flags; } ud{};
        memcpy(&ud, guest_ptr(a0), sizeof(ud));
        int32_t entry = static_cast<int32_t>(ud.entry_number);
        if (entry == -1) entry = 12;
        if (entry < 12 || entry >= 15) return -EINVAL;
        const uint32_t slot = static_cast<uint32_t>(entry - 12);
        _tls_base[slot] = ud.base_addr;
        _tls_limit[slot] = (ud.flags & 0x10u) ? ((ud.limit << 12) | 0xFFFu) : ud.limit;
        _tls_valid[slot] = true;
        ud.entry_number = static_cast<uint32_t>(entry);
        memcpy(guest_ptr(a0), &ud, sizeof(ud));
        return 0;
    }
    case 265: return sys_clock_get(false, a0, a1, false);
    case 266: return sys_clock_get(true, a0, a1, false);
    case 295: return syscall_generic(56, a0, a1, a2, a3, 0, 0);
    case 300: {
        const int dfd = host_dirfd(static_cast<int32_t>(a0));
        const char* p = cstr(a1);
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && (!p || !*p)) rc = fstat(dfd, &st);
        else if (dfd == AT_FDCWD) {
            const std::string rp = resolve_path(p);
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStat64_32 ls{};
        fill_stat64_32(ls, st);
        memcpy(guest_ptr(a2), &ls, sizeof(ls));
        return 0;
    }
    case 330: return syscall_generic(24, a0, a1, a2, 0, 0, 0);
    case 331: return syscall_generic(59, a0, a1, 0, 0, 0, 0);
    case 340: return syscall_generic(261, a0, a1, a2, a3, 0, 0);
    case 355: return sys_getrandom(a0, a1);
    case 383: return sys_statx(static_cast<int32_t>(a0), a1, a2, a4);
    case 386: return -ENOSYS;
    case 403: return sys_clock_get(false, a0, a1, true);
    case 406: return sys_clock_get(true, a0, a1, true);
    default: return -ENOSYS;
    }
}

int64_t LinuxAbi::syscall_ppc64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5) {
    auto cstr = [&](uint64_t va) -> const char* { return va ? reinterpret_cast<const char*>(guest_ptr(va)) : nullptr; };
    switch (nr) {
    case 1: return syscall_generic(93, a0, 0, 0, 0, 0, 0);                                     // exit
    case 3: return syscall_generic(63, a0, a1, a2, 0, 0, 0);                                   // read
    case 4: return syscall_generic(64, a0, a1, a2, 0, 0, 0);                                   // write
    case 5: return ret_errno(open(resolve_path(cstr(a0)).c_str(), translate_open_flags(static_cast<uint32_t>(a1), true), static_cast<mode_t>(a2)));
    case 6: return syscall_generic(57, a0, 0, 0, 0, 0, 0);                                     // close
    case 10: return ret_errno(unlink(cstr(a0)));
    case 12: return ret_errno(chdir(cstr(a0)));
    case 13: { // time
        timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        const int64_t sec = static_cast<int64_t>(ts.tv_sec);
        if (a0) memcpy(guest_ptr(a0), &sec, sizeof(sec));
        return sec;
    }
    case 19: return syscall_generic(62, a0, a1, a2, 0, 0, 0);                                  // lseek
    case 20: case 64: case 207: return static_cast<int64_t>(getpid());                         // getpid / getppid / gettid
    case 24: return static_cast<int64_t>(getuid());
    case 33: return ret_errno(access(resolve_path(cstr(a0)).c_str(), static_cast<int>(a1)));
    case 38: return ret_errno(rename(cstr(a0), cstr(a1)));
    case 39: return ret_errno(mkdir(cstr(a0), static_cast<mode_t>(a1)));
    case 40: return ret_errno(rmdir(cstr(a0)));
    case 41: return syscall_generic(23, a0, 0, 0, 0, 0, 0);                                    // dup
    case 42: return syscall_generic(59, a0, 0, 0, 0, 0, 0);                                    // pipe
    case 45: return sys_brk(a0);
    case 47: return static_cast<int64_t>(getgid());
    case 49: return static_cast<int64_t>(geteuid());
    case 50: return static_cast<int64_t>(getegid());
    case 54: return sys_ioctl(static_cast<int>(a0), static_cast<uint32_t>(a1), a2);
    case 55: return sys_fcntl(static_cast<int>(a0), static_cast<int>(a1), a2);
    case 63: return ret_errno(dup2(static_cast<int>(a0), static_cast<int>(a1)));
    case 78: return syscall_generic(169, a0, a1, 0, 0, 0, 0);                                  // gettimeofday
    case 85: return sys_readlinkat(-100, a0, a1, static_cast<size_t>(a2));
    case 90: return sys_mmap(a0, a1, static_cast<int>(a2), static_cast<int>(a3), static_cast<int>(static_cast<int32_t>(a4)), a5);
    case 91: return sys_munmap(a0, a1);
    case 93: return ret_errno(ftruncate(static_cast<int>(a0), static_cast<off_t>(a1)));
    case 106: case 107: case 108: { // stat / lstat / fstat (144-byte LinuxStatX64 matches PPC64 struct stat)
        struct stat st{};
        const int rc = nr == 108 ? fstat(static_cast<int>(a0), &st)
                     : nr == 107 ? lstat(resolve_path(cstr(a0)).c_str(), &st)
                                 : stat(resolve_path(cstr(a0)).c_str(), &st);
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(guest_ptr(a1), &ls, sizeof(ls));
        return 0;
    }
    case 122: return sys_uname(a0, platform_for(_arch));
    case 125: return sys_mprotect(a0, a1, static_cast<int>(a2));
    case 145: return sys_readv_writev(false, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 146: return sys_readv_writev(true, static_cast<int>(a0), a1, static_cast<int>(a2));
    case 162: return syscall_generic(101, a0, a1, 0, 0, 0, 0);                                 // nanosleep
    case 163: return sys_mremap(a0, a1, a2, a3, a4);
    case 167: return syscall_generic(73, a0, a1, a2, 0, 0, 0);                                 // poll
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
        const int dfd = host_dirfd(static_cast<int32_t>(a0));
        const char* p = cstr(a1);
        struct stat st{};
        int rc = -1;
        if ((a3 & 0x1000u) && (!p || !*p)) rc = fstat(dfd, &st);
        else if (dfd == AT_FDCWD) {
            const std::string rp = resolve_path(p);
            rc = (a3 & 0x100u) ? lstat(rp.c_str(), &st) : stat(rp.c_str(), &st);
        } else return -ENOSYS;
        if (rc < 0) return ret_errno(rc);
        LinuxStatX64 ls{};
        fill_stat_x64(ls, st);
        memcpy(guest_ptr(a2), &ls, sizeof(ls));
        return 0;
    }
    case 292: return syscall_generic(35, a0, a1, a2, 0, 0, 0);                                 // unlinkat
    case 293: return host_dirfd(static_cast<int32_t>(a0)) == AT_FDCWD && host_dirfd(static_cast<int32_t>(a2)) == AT_FDCWD ? ret_errno(rename(cstr(a1), cstr(a3))) : -ENOSYS;
    case 296: return sys_readlinkat(static_cast<int32_t>(a0), a1, a2, static_cast<size_t>(a3));
    case 297: case 439: return syscall_generic(48, a0, a1, a2, 0, 0, 0);                       // faccessat / faccessat2
    case 316: return syscall_generic(24, a0, a1, a2, 0, 0, 0);                                 // dup3
    case 317: return syscall_generic(59, a0, a1, 0, 0, 0, 0);                                  // pipe2
    case 325: return syscall_generic(261, a0, a1, a2, a3, 0, 0);                               // prlimit64
    case 359: return sys_getrandom(a0, static_cast<size_t>(a1));
    case 383: return sys_statx(static_cast<int32_t>(a0), a1, static_cast<uint32_t>(a2), a4);
    default: return -ENOSYS;
    }
}

} // namespace vrtl
