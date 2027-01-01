// Host test of mode sets that move video memory: the driver maps its frame elsewhere (as bcm-vc4 does when the
// firmware places it anew), and BOs created before follow the new mapping instead of keeping the old one.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mock_kernel.h"
#include "soft_card.h"

namespace {

int g_checks, g_failed;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) ++g_failed, printf("FAIL %s\n", what);
}

constexpr uint32_t kW = 320, kH = 200;
constexpr uint64_t kVram = 4u << 20;
std::vector<uint32_t> g_frame[2] = {std::vector<uint32_t>(kVram / 4), std::vector<uint32_t>(kVram / 4)};
uint32_t g_mapped; // the frame pixels[0] is in
fb::FbDev g_card;

bool move_mode(fb::FbDev* self, uint32_t w, uint32_t h, uint32_t depth) {
    if (depth != 24 || uint64_t{w} * h * 4 * 2 > kVram) return false;
    g_mapped ^= 1u;
    self->pixels = g_frame[g_mapped].data();
    self->width = w, self->height = h, self->pitch = w * 4, self->fb_bytes = size_t{w} * 4 * h;
    return true;
}

struct File {
    uint32_t pid, fid, shm;
    explicit File(uint32_t p) : pid(p), fid(static_cast<uint32_t>(mock::g_kernel.open_drm(p))), shm(100 + p) {
        mock::g_kernel.shm[shm].resize(1u << 16);
    }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, len ? shm : 0, len, mock::Kernel::kDrm, 0, fid);
        return mock::g_kernel.wait(r);
    }
    abi::DrmResp ask(const abi::DrmReq& r) {
        abi::DrmResp a{};
        memcpy(mem(), &r, sizeof(r));
        if (post(abi::OpCode::kWrite, sizeof(r)) < 0 || post(abi::OpCode::kRead, sizeof(a)) < 0) return a.status = abi::kErrIo, a;
        return memcpy(&a, mem(), sizeof(a)), a;
    }
    void leave() { mock::g_kernel.close_drm(pid, fid); }
};

const GemBo* bo(uint32_t h) {
    for (const GemBo& b : g_gem_bos)
        if (b.used && b.handle == h) return &b;
    return nullptr;
}

void boot_modes() {
    fb::FbDev d{};
    d.width = 640, d.height = 480, d.vram_bytes = 8u << 20;
    d.set_depth(32);
    d.hw_get_modes = [](fb::FbDev*, gpu::Vec<abi::DrmModeInfo>& modes) {
        abi::DrmModeInfo m{};
        m.width = 800, m.height = 600;
        (void)modes.push(m);
        m.width = 1366, m.height = 768, m.flags = abi::kDrmModeFlagPreferred;
        (void)modes.push(m);
    };
    static unsigned calls;
    d.hw_set_mode = [](fb::FbDev* dev, uint32_t w, uint32_t h, uint32_t depth) {
        ++calls;
        if (w != 1366 || h != 768 || depth != 32) return false;
        dev->width = w, dev->height = h;
        return true;
    };
    for (auto arg : {"", "vbe=1", "xvbe=1366x768", "vbe=1366x768x", "vbe=800x600", "vbe=1366x768 vbe=1"})
        check(!boot_mode(&d, arg) && !calls, "ignore unavailable or unrequested preferred mode");
    d.vram_bytes = 1366 * 768 * 4 - 1;
    check(!boot_mode(&d, "vbe=preferred") && !calls, "insufficient memory");
    ++d.vram_bytes;
    check(boot_mode(&d, "quiet vbe=1366x768 test") && calls == 1, "explicit preferred size");
    check(!boot_mode(&d, "vbe=preferred") && calls == 1, "already running preferred mode");
    d.width = 640, d.height = 480;
    check(boot_mode(&d, "vbe=preferred") && calls == 2, "use advertised dimensions");
    d.width = 640, d.height = 480;
    d.hw_crtc_count = [](fb::FbDev*) { return 2u; };
    check(!boot_mode(&d, "vbe=preferred") && calls == 2, "leave multi-output configuration intact");
    d.hw_crtc_count = nullptr;
    d.hw_set_mode = [](fb::FbDev*, uint32_t, uint32_t, uint32_t) { return false; };
    check(!boot_mode(&d, "vbe=preferred") && d.width == 640, "driver refusal keeps firmware mode");
}

void moving_mode_set() {
    File a(51);
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagVram, r.width = 64, r.height = 64;
    const uint32_t h = a.ask(r).handle;
    const GemBo* b = bo(h);
    check(b && b->in_vram && !b->sys && b->vram_off >= g_card.fb_bytes, "an offscreen BO in video memory");
    if (!b) return;
    const uint64_t off = b->vram_off;
    check(b->pixels == g_frame[0].data() + off / 4, "at the first mapping");

    abi::DrmReq m{};
    m.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc), m.width = 256, m.height = 200, m.bpp = 24; // within the old frame: the BO behind it stays
    check(a.ask(m).status == 0 && g_mapped == 1, "the mode set moves the frame");
    b = bo(h);
    check(b && b->vram_off == off && b->pixels == g_frame[1].data() + off / 4, "the BO follows the new mapping");
    a.leave();
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_frame[0].data(), d.hw_present = true;
    d.width = kW, d.height = kH, d.pitch = kW * 4, d.bpp = 32, d.fb_bytes = size_t{kW} * 4 * kH;
    d.depths = fb::kDepth24, d.vram_bytes = kVram;
    d.hw_set_mode = move_mode;
    return &d;
}

int main() {
    boot_modes();
    std::thread(server_main, 0).detach();
    moving_mode_set();
    printf("mode_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
