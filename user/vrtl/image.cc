// vrtl: a file of a guest in memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "image.h"

#include "abi/elf.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

Image::~Image() { free(data); }

bool Image::read(const char* path) {
    constexpr uint64_t kMaxImageBytes = sizeof(size_t) > 4u ? (1024ull << 20) : (256ull << 20);
    free(data);
    data = nullptr;
    size = 0;
    errno = 0;
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    struct stat st{};
    uint64_t expected = 0;
    if (fd >= 0 && fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 0) {
        expected = static_cast<uint64_t>(st.st_size);
        if (expected <= kMaxImageBytes) {
            const size_t target = static_cast<size_t>(expected);
            data = static_cast<uint8_t*>(malloc(target));
            while (data && size < target) {
                const ssize_t n = ::read(fd, data + size, target - size);
                if (n < 0 && errno == EINTR) continue;
                if (n <= 0) break;
                size += static_cast<size_t>(n);
            }
        } else {
            errno = EFBIG;
        }
    }
    const int error = errno;
    if (fd >= 0) close(fd);
    if (data && expected && size == static_cast<size_t>(expected)) return true;
    free(data);
    data = nullptr;
    size = 0;
    fprintf(stderr, "vrtl: cannot read %s: %s\n", path, error ? strerror(error) : "no data");
    return false;
}

// The segments of a 64-bit ELF kernel at their physical addresses
bool Image::load_elf(Vm& vm, uint64_t& entry, uint64_t& end) const {
    abi::elf::Elf64Ehdr h{};
    constexpr uint8_t kClass64 = 2;
    if (!data || size < sizeof(h)) return false;
    memcpy(&h, data, sizeof(h));
    if (memcmp(h.e_ident, "\x7F" "ELF", 4) != 0 || h.e_ident[4] != kClass64 || h.e_phentsize != sizeof(abi::elf::Elf64Phdr) || h.e_phoff > size || h.e_phnum > (size - h.e_phoff) / sizeof(abi::elf::Elf64Phdr)) return false;
    entry = h.e_entry, end = 0;
    const size_t phoff = static_cast<size_t>(h.e_phoff);
    for (uint32_t i = 0; i < h.e_phnum; ++i) {
        abi::elf::Elf64Phdr p{};
        memcpy(&p, data + phoff + size_t{i} * sizeof(p), sizeof(p));
        if (p.p_type != abi::elf::kPtLoad || !p.p_memsz) continue;
        if (p.p_memsz > ~size_t{0} || p.p_filesz > p.p_memsz || p.p_offset > size || p.p_filesz > size - p.p_offset || p.p_paddr > ~uint64_t{0} - p.p_memsz) {
            fprintf(stderr, "vrtl: the kernel does not fit the memory at %llx\n", static_cast<unsigned long long>(p.p_paddr));
            return false;
        }
        uint8_t* const dst = vm.at(p.p_paddr, p.p_memsz);
        if (!dst) {
            fprintf(stderr, "vrtl: the kernel does not fit the memory at %llx\n", static_cast<unsigned long long>(p.p_paddr));
            return false;
        }
        const size_t filesz = static_cast<size_t>(p.p_filesz);
        const size_t memsz = static_cast<size_t>(p.p_memsz);
        if (filesz) memcpy(dst, data + static_cast<size_t>(p.p_offset), filesz);
        if (memsz > filesz) memset(dst + filesz, 0, memsz - filesz);
        if (p.p_paddr + p.p_memsz > end) end = p.p_paddr + p.p_memsz;
        if (h.e_entry >= p.p_vaddr && h.e_entry - p.p_vaddr < p.p_memsz) entry = h.e_entry - p.p_vaddr + p.p_paddr;
    }
    return end != 0;
}

} // namespace vrtl
