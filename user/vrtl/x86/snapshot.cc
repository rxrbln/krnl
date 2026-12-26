// vrtl: compact binary VM / DOS save-state snapshots (zero-page RLE compressed)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snapshot.h"

#include "machine.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr uint64_t kSnapMagic = 0x50414E534C545256ull; // "VRTLSNAP"
constexpr uint32_t kSnapVersion = 1;
constexpr uint32_t kPage = 4096;

struct [[gnu::packed]] SnapHeader {
    uint64_t magic;
    uint32_t version;
    uint32_t flags;
    uint64_t ram_size;
    abi::x86::VmRegs regs;
    uint32_t x87_sw, x87_cw, x87_tw, mxcsr;
    double x87_st[8];
    uint8_t xmm[16][16];
};

bool write_all(int fd, const void* p, size_t n) {
    const auto* b = static_cast<const uint8_t*>(p);
    while (n) {
        const ssize_t w = write(fd, b, n);
        if (w <= 0) return false;
        b += w, n -= static_cast<size_t>(w);
    }
    return true;
}

bool read_all(int fd, void* p, size_t n) {
    auto* b = static_cast<uint8_t*>(p);
    while (n) {
        const ssize_t r = read(fd, b, n);
        if (r <= 0) return false;
        b += r, n -= static_cast<size_t>(r);
    }
    return true;
}

bool page_zero(const uint8_t* p) {
    uint64_t acc = 0;
    for (size_t i = 0; i < kPage; i += 8) {
        uint64_t v = 0;
        memcpy(&v, p + i, 8);
        acc |= v;
    }
    return acc == 0;
}

} // namespace

bool save_snapshot(Machine& machine, const char* path) {
    Vm& vm = machine.vm();
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot save state %s: %s\n", path, strerror(errno)), false;

    SnapHeader h{};
    h.magic = kSnapMagic;
    h.version = kSnapVersion;
    h.ram_size = vm.ram_size();
    vm.get_regs(h.regs);
    if (vm.software()) {
        const auto& st = machine.cpu(0).interpreter().state();
        h.mxcsr = st.sse.mxcsr;
        memcpy(h.xmm, st.sse.xmm, sizeof(h.xmm));
        h.x87_cw = st.x87.cw;
        h.x87_sw = st.x87.sw;
        h.x87_tw = st.x87.tw;
        for (int i = 0; i < 8; ++i) h.x87_st[i] = st.x87.st[i];
    }
    bool ok = write_all(fd, &h, sizeof(h));
    // Sparse page stream: [uint32_t page_index] + [4096 bytes], terminated by ~0u.
    const uint64_t pages = vm.ram_low_size() / kPage;
    for (uint64_t i = 0; ok && i < pages; ++i) {
        const uint8_t* const p = vm.ram_at(i * kPage, kPage);
        if (!p || page_zero(p)) continue;
        const uint32_t idx = static_cast<uint32_t>(i);
        ok = write_all(fd, &idx, sizeof(idx)) && write_all(fd, p, kPage);
    }
    const uint32_t end_mark = ~0u;
    ok = ok && write_all(fd, &end_mark, sizeof(end_mark));
    close(fd);
    if (!ok) fprintf(stderr, "vrtl: failed writing state %s\n", path);
    return ok;
}

bool load_snapshot(Machine& machine, const char* path) {
    Vm& vm = machine.vm();
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return fprintf(stderr, "vrtl: cannot open state %s: %s\n", path, strerror(errno)), false;

    SnapHeader h{};
    if (!read_all(fd, &h, sizeof(h)) || h.magic != kSnapMagic || h.version != kSnapVersion) {
        close(fd);
        return fprintf(stderr, "vrtl: %s is not a valid vrtl snapshot\n", path), false;
    }
    if (h.ram_size > vm.ram_size()) {
        close(fd);
        return fprintf(stderr, "vrtl: snapshot requires %llu MiB RAM\n", static_cast<unsigned long long>(h.ram_size >> 20)), false;
    }
    // Zero existing low RAM before loading sparse non-zero pages
    if (uint8_t* const low = vm.ram_at(0, vm.ram_low_size())) memset(low, 0, static_cast<size_t>(vm.ram_low_size()));
    const uint64_t max_pages = vm.ram_low_size() / kPage;
    uint32_t idx = 0;
    while (read_all(fd, &idx, sizeof(idx)) && idx != ~0u) {
        if (idx >= max_pages) {
            close(fd);
            return false;
        }
        uint8_t* const dst = vm.ram_at(uint64_t{idx} * kPage, kPage);
        if (!dst || !read_all(fd, dst, kPage)) {
            close(fd);
            return false;
        }
    }
    close(fd);
    vm.set_regs(h.regs);
    if (vm.software()) {
        auto& st = machine.cpu(0).interpreter().state();
        st.sse.mxcsr = h.mxcsr;
        memcpy(st.sse.xmm, h.xmm, sizeof(h.xmm));
        st.x87.cw = static_cast<uint16_t>(h.x87_cw);
        st.x87.sw = static_cast<uint16_t>(h.x87_sw);
        st.x87.tw = static_cast<uint16_t>(h.x87_tw);
        for (int i = 0; i < 8; ++i) st.x87.st[i] = h.x87_st[i];
        machine.cpu(0).interpreter().jit().invalidate_code();
    }
    return true;
}

} // namespace vrtl
