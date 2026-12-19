// SPDX-License-Identifier: GPL-2.0-only
// Run on an idle GPU with hardware pipe enabled. The placement and fallback
// counters belong to the whole device. This test never changes scanout.
#include "common/drm2d.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {
alignas(4096) abi::IoRing ring;
constexpr unsigned side = 512;
uint32_t pixels[side * side];

struct Stats {
    unsigned long total = 0, high = 0, above = 0, sw_blits = 0;

    bool read_ctl(const char* phase) {
        static char text[16384];
        const int fd = open("/dev/fb0/ctl", O_RDONLY);
        if (fd < 0) return false;
        const auto n = read(fd, text, sizeof(text) - 1);
        close(fd);
        if (n <= 0 || size_t(n) == sizeof(text) - 1) return false;
        text[n] = 0;
        const char *h = strstr(text, " bo_high_kib="), *a = strstr(text, " bo_above4g_kib=");
        if (!h || !a || !strstr(text, " draw_sw=")) {
            printf("missing or truncated VRAM counters in /dev/fb0/ctl (%ld bytes)\n", long(n));
            return false;
        }
        const char* t = strstr(text, " high_total_kib=");
        if (!t) return false;
        total = strtoul(strchr(t, '=') + 1, nullptr, 10);
        high = strtoul(strchr(h, '=') + 1, nullptr, 10);
        above = strtoul(strchr(a, '=') + 1, nullptr, 10);
        for (const char* p = text; (p = strstr(p, " pipe_sw[blit:")); ++p) {
            p = strstr(p, "]=");
            if (!p) return false;
            sw_blits += strtoul(p + 2, nullptr, 10);
        }
        printf("%s high=%lu KiB above4g=%lu KiB software_blits=%lu\n", phase, high, above, sw_blits);
        return true;
    }
};

uint32_t texture(usr::Drm2d& drm, unsigned dim = side, unsigned levels = 2) {
    abi::DrmReq q{};
    q.op = uint32_t(abi::DrmOp::kGemCreate);
    q.flags = abi::kGemFlagTexture;
    q.x = abi::kTexUseSampled | abi::kTexUseTarget;
    q.width = q.height = dim;
    q.levels = levels;
    q.target = uint32_t(abi::PipeTexTarget::k2D);
    q.fmt = uint32_t(abi::PipeFmt::kB8G8R8A8Unorm);
    abi::DrmResp r{};
    const int status = drm.call(q, r);
    if (status) printf("create texture failed %d\n", status);
    return status ? 0 : r.handle;
}

// Each 2x2 block has a distinct colour and an exact linear-filtered mip value.
uint32_t colour(unsigned x, unsigned y) {
    return 0xff000000u | (x << 16) | (y << 8) | (x ^ y);
}

bool verify(usr::Drm2d& drm, uint32_t id, const uint32_t* page, uint32_t handle, unsigned level, bool zero) {
    abi::DrmReq q{};
    q.op = uint32_t(abi::DrmOp::kReadPixels);
    q.handle = handle;
    q.levels = level;
    q.width = side >> level;
    q.height = 4096 / (q.width * 4);
    q.cs_shm_id = id;
    q.cs_bytes = 4096;
    for (q.y = 0; q.y < q.width; q.y += q.height) {
        abi::DrmResp r{};
        const int status = drm.call(q, r);
        if (status || r.width != q.width || r.height != q.height) {
            printf("read texture=%u level=%u y=%u failed %d\n", handle, level, q.y, status);
            return false;
        }
        for (unsigned i = 0; i < 1024; ++i) {
            const unsigned x = i % q.width, y = q.y + i / q.width;
            const uint32_t expected = zero ? 0 : colour(x >> (1 - level), y >> (1 - level));
            if (page[i] != expected) {
                printf("texture=%u level=%u (%u,%u) expected=%08x got=%08x\n", handle, level, x, y, expected, page[i]);
                return false;
            }
        }
    }
    return true;
}

bool blit(usr::Drm2d& drm, uint32_t dst, uint32_t src, unsigned level) {
    drm.begin(abi::GpuCmdOp::kPipeBlit);
    drm.put(dst, level, 0, 0, 0, side >> level, side >> level, src, 0, 0, 0, 0, side, side,
            level ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest);
    drm.end();
    const int status = drm.submit();
    if (status) printf("blit dst=%u src=%u level=%u failed %d\n", dst, src, level, status);
    return !status;
}

bool probe(usr::Drm2d& drm, uint32_t id, const uint32_t* page) {
    Stats baseline, first, live, done;
    if (!baseline.read_ctl("before")) return false;
    constexpr unsigned kib = (side * side + side * side / 4) * 4 / 1024;
    const uint32_t a = texture(drm);
    if (!a || !first.read_ctl("texture A") || first.high < baseline.high + kib || first.above < baseline.above + kib) return false;
    const uint32_t b = texture(drm);
    if (!b || a == b || !live.read_ctl("texture B") || live.high < first.high + kib || live.above < first.above + kib) return false;
    for (unsigned y = 0; y < side; ++y)
        for (unsigned x = 0; x < side; ++x) pixels[y * side + x] = colour(x / 2, y / 2);
    if (!drm.write(a, abi::Fmt2d::kArgb8888, 0, 0, side, side, pixels, side * 4)) {
        printf("texture upload failed\n");
        return false;
    }
    if (!verify(drm, id, page, a, 0, false) || !verify(drm, id, page, b, 0, true) ||
        !blit(drm, b, a, 0) || !blit(drm, a, a, 1) ||
        !verify(drm, id, page, b, 0, false) || !verify(drm, id, page, a, 1, false)) return false;
    drm.destroy(b);
    drm.destroy(a);
    return done.read_ctl("released") && done.high == baseline.high && done.above == baseline.above &&
           done.sw_blits == baseline.sw_blits;
}
// Hold every 16 MiB chunk concurrently. Distinct end markers catch
// address truncation and aliasing between the two sides of 4 GiB.
bool capacity(usr::Drm2d& drm, uint32_t id, const uint32_t* page) {
    Stats before, live, done;
    if (!before.read_ctl("capacity start") || before.high) return false;
    constexpr unsigned dim = 2048, kib = dim * dim * 4 / 1024;
    uint32_t handles[512];
    const auto count = before.total / kib;
    if (!count || count > 512) return false;
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t marker = 0xffabcdefu ^ i;
        handles[i] = texture(drm, dim, 1);
        if (!handles[i] || !drm.write(handles[i], abi::Fmt2d::kArgb8888, dim - 1, dim - 1, 1, 1, &marker, 4)) return false;
    }
    if (!live.read_ctl("capacity live") || live.high != count * kib) return false;
    for (unsigned i = 0; i < count; ++i) {
        abi::DrmReq q{};
        q.op = uint32_t(abi::DrmOp::kReadPixels);
        q.handle = handles[i];
        q.width = q.height = 1;
        q.x = q.y = dim - 1;
        q.cs_shm_id = id;
        q.cs_bytes = 4096;
        abi::DrmResp r{};
        if (drm.call(q, r) || page[0] != (0xffabcdefu ^ i)) return printf("marker mismatch %u\n", i), false;
        drm.destroy(handles[i]);
    }
    return done.read_ctl("capacity released") && !done.high && !done.above;
}
} // namespace

extern "C" int main(int argc, char** argv) {
    usr::ring_init(ring);
    usr::Drm2d drm(ring);
    if (!drm.open() || !(drm.caps & abi::kDrmCapPipeHw)) return printf("hardware pipe required\n"), 1;
    // A SHM GEM page is registered with this DRM client and permits typed
    // kReadPixels at any mip level. Drm2d::read only supports raw 2D surfaces.
    abi::DrmReq q{};
    q.op = uint32_t(abi::DrmOp::kGemCreate);
    q.flags = abi::kGemFlagShm;
    q.width = q.height = 32;
    q.bpp = 32;
    abi::DrmResp r{};
    if (drm.call(q, r) || !r.shm_id) return printf("readback page creation failed\n"), 1;
    auto* page = reinterpret_cast<uint32_t*>(usr::shm_map(ring, r.shm_id, 4096));
    if (!page) return printf("readback page mapping failed\n"), 1;
    const bool ok = probe(drm, r.shm_id, page) &&
        (argc < 2 || (strcmp(argv[1], "--capacity") == 0 && capacity(drm, r.shm_id, page)));
    usr::shm_unmap(ring, r.shm_id);
    drm.destroy(r.handle);
    printf("vram-probe %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
