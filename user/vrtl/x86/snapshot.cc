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
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;
        b += w, n -= static_cast<size_t>(w);
    }
    return true;
}

bool read_all(int fd, void* p, size_t n) {
    auto* b = static_cast<uint8_t*>(p);
    while (n) {
        const ssize_t r = read(fd, b, n);
        if (r < 0 && errno == EINTR) continue;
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
    h.mxcsr = 0x1F80u;
    h.x87_cw = 0x037Fu;
    h.x87_tw = 0xFFFFu;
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
    const uint64_t low_pages = vm.ram_low_size() / kPage;
    const uint64_t high_pages = vm.ram_high_size() / kPage;
    if (low_pages >= ~uint32_t{0} || high_pages >= ~uint32_t{0} - low_pages) {
        close(fd);
        return fprintf(stderr, "vrtl: RAM too large for snapshot format\n"), false;
    }
    bool ok = write_all(fd, &h, sizeof(h));
    // Sparse page stream: [uint32_t page_index] + [4096 bytes], terminated by ~0u.
    for (uint64_t i = 0; ok && i < low_pages; ++i) {
        const uint8_t* const p = vm.ram_at(vm.ram_base() + i * kPage, kPage);
        if (!p || page_zero(p)) continue;
        const uint32_t idx = static_cast<uint32_t>(i);
        ok = write_all(fd, &idx, sizeof(idx)) && write_all(fd, p, kPage);
    }
    for (uint64_t i = 0; ok && i < high_pages; ++i) {
        const uint8_t* const p = vm.ram_at(Vm::kHighRam + i * kPage, kPage);
        if (!p || page_zero(p)) continue;
        const uint32_t idx = static_cast<uint32_t>(low_pages + i);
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
    if (!read_all(fd, &h, sizeof(h)) || h.magic != kSnapMagic || h.version != kSnapVersion || h.flags != 0u) {
        close(fd);
        return fprintf(stderr, "vrtl: %s is not a valid vrtl snapshot\n", path), false;
    }
    if (h.ram_size == 0 || (h.ram_size % kPage) != 0 || h.ram_size > vm.ram_size()) {
        close(fd);
        return fprintf(stderr, "vrtl: snapshot requires %llu MiB RAM\n", static_cast<unsigned long long>(h.ram_size >> 20)), false;
    }
    // Zero existing RAM (low and high) before loading sparse non-zero pages
    if (uint8_t* const low = vm.ram_at(vm.ram_base(), vm.ram_low_size())) memset(low, 0, static_cast<size_t>(vm.ram_low_size()));
    if (vm.ram_high_size()) {
        if (uint8_t* const high = vm.ram_at(Vm::kHighRam, vm.ram_high_size())) memset(high, 0, static_cast<size_t>(vm.ram_high_size()));
    }
    const uint64_t low_pages = vm.ram_low_size() / kPage;
    const uint64_t high_pages = vm.ram_high_size() / kPage;
    const uint64_t snap_pages = h.ram_size / kPage;
    const uint64_t max_pages = (low_pages + high_pages) < snap_pages ? (low_pages + high_pages) : snap_pages;
    uint32_t idx = 0;
    uint64_t prev_idx = 0, loaded_pages = 0;
    bool have_prev = false, saw_end = false;
    while (read_all(fd, &idx, sizeof(idx))) {
        if (idx == ~0u) {
            saw_end = true;
            break;
        }
        if (idx >= max_pages || (have_prev && idx <= prev_idx) || loaded_pages >= max_pages) {
            close(fd);
            return fprintf(stderr, "vrtl: corrupt snapshot page index in %s\n", path), false;
        }
        prev_idx = idx;
        have_prev = true;
        ++loaded_pages;
        const uint64_t gpa = idx < low_pages ? (vm.ram_base() + uint64_t{idx} * kPage) : (Vm::kHighRam + uint64_t{idx - low_pages} * kPage);
        uint8_t* const dst = vm.ram_at(gpa, kPage);
        if (!dst || !read_all(fd, dst, kPage)) {
            close(fd);
            return false;
        }
    }
    close(fd);
    if (!saw_end) return fprintf(stderr, "vrtl: truncated snapshot %s\n", path), false;
    if (!vm.set_regs(h.regs)) return fprintf(stderr, "vrtl: rejected CPU registers in %s\n", path), false;
    for (uint32_t c = 0; c < machine.cpus(); ++c) {
        auto& interp = machine.cpu(c).interpreter();
        auto& st = interp.state();
        if (vm.software() && c == 0) {
            st.sse.mxcsr = h.mxcsr & 0xFFFFu;
            memcpy(st.sse.xmm, h.xmm, sizeof(h.xmm));
            st.x87.cw = static_cast<uint16_t>(h.x87_cw);
            st.x87.sw = static_cast<uint16_t>(h.x87_sw);
            st.x87.tw = static_cast<uint16_t>(h.x87_tw);
            for (int i = 0; i < 8; ++i) st.x87.st[i] = h.x87_st[i];
        }
        st.flags = 0;
        interp.flush_tlb();
        interp.jit().invalidate_code();
    }
    return true;
}

} // namespace vrtl
