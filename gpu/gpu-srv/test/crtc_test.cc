// Host test of multi-CRTC DRM/KMS ops and /dev/fb0/crtcs in gpu-srv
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

constexpr uint32_t kW0 = 1280, kH0 = 720, kP0 = kW0 * 4;
constexpr uint64_t kVram = 32u << 20;
std::vector<uint32_t> g_vram(kVram / 4);
fb::FbDev g_card;

uint8_t g_edid0[128] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x11};
uint8_t g_edid1[128] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x22};

struct MockCrtc1 {
    bool connected = true;
    bool enabled = false;
    uint32_t w = 0, h = 0, pitch = 0, scanout = 0;
    uint32_t flips = 0, detects = 0;
} g_c1;

uint32_t g_c0_scanout = 0;

uint32_t mock_crtc_count(fb::FbDev*) { return 2u; }

bool mock_crtc_info(fb::FbDev* self, uint32_t crtc, fb::CrtcState& out) {
    out = {};
    if (crtc == 0u) {
        out.id = 0u;
        out.flags = abi::kCrtcFlagConnected | abi::kCrtcFlagEnabled | abi::kCrtcFlagPrimary | abi::kCrtcFlagModeset;
        out.width = self->width, out.height = self->height, out.pitch = self->pitch, out.bpp = 32u, out.refresh_hz = 60u;
        out.preferred_w = kW0, out.preferred_h = kH0, out.scanout_off = g_c0_scanout;
        out.connector = abi::ConnectorKind::kLvds;
        memcpy(out.name, "LVDS-1", 7);
        return true;
    }
    if (crtc == 1u) {
        out.id = 1u;
        out.flags = (g_c1.connected ? abi::kCrtcFlagConnected : 0u) |
                    (g_c1.enabled ? abi::kCrtcFlagEnabled : 0u) | abi::kCrtcFlagModeset;
        out.width = g_c1.w, out.height = g_c1.h, out.pitch = g_c1.pitch, out.bpp = 32u;
        out.refresh_hz = g_c1.enabled ? 60u : 0u;
        out.preferred_w = 1920u, out.preferred_h = 1080u, out.scanout_off = g_c1.scanout;
        out.connector = abi::ConnectorKind::kHdmi;
        memcpy(out.name, "HDMI-1", 7);
        return true;
    }
    return false;
}

void mock_crtc_get_modes(fb::FbDev*, uint32_t crtc, gpu::Vec<abi::DrmModeInfo>& out) {
    if (crtc == 0u) {
        abi::DrmModeInfo m{};
        m.width = kW0, m.height = kH0, m.refresh_hz = 60u, m.flags = abi::kDrmModeFlagPreferred;
        (void)out.push(m);
    } else if (crtc == 1u) {
        abi::DrmModeInfo m1{}, m2{};
        m1.width = 1920u, m1.height = 1080u, m1.refresh_hz = 60u, m1.flags = abi::kDrmModeFlagPreferred;
        m2.width = 1280u, m2.height = 720u, m2.refresh_hz = 60u;
        (void)out.push(m1);
        (void)out.push(m2);
    }
}

bool mock_crtc_get_edid(fb::FbDev*, uint32_t crtc, const uint8_t*& data, size_t& len) {
    if (crtc == 0u) return data = g_edid0, len = sizeof(g_edid0), true;
    if (crtc == 1u) return data = g_edid1, len = sizeof(g_edid1), true;
    return false;
}

bool mock_crtc_set_mode(fb::FbDev*, uint32_t crtc, uint32_t w, uint32_t h, uint32_t depth, uint32_t pitch, uint32_t off) {
    if (crtc != 1u) return false;
    if (w == 0u && h == 0u) {
        g_c1.enabled = false, g_c1.w = g_c1.h = g_c1.pitch = g_c1.scanout = 0u;
        return true;
    }
    if (depth != 32u || (w != 1280u && w != 1920u)) return false;
    g_c1.enabled = true, g_c1.w = w, g_c1.h = h, g_c1.pitch = pitch ? pitch : w * 4u, g_c1.scanout = off;
    return true;
}

bool mock_crtc_set_scanout(fb::FbDev*, uint32_t crtc, uint32_t off, uint32_t pitch, bool) {
    if (crtc != 1u || !g_c1.enabled) return false;
    g_c1.scanout = off;
    if (pitch) g_c1.pitch = pitch;
    ++g_c1.flips;
    return true;
}

bool mock_crtc_detect(fb::FbDev*, uint32_t crtc) {
    if (crtc != 1u) return crtc == 0u;
    ++g_c1.detects;
    return true;
}

struct Client {
    uint32_t pid, fid, shm, data_shm;
    explicit Client(uint32_t p)
        : pid(p), fid(static_cast<uint32_t>(mock::g_kernel.open_drm(p))), shm(100 + p), data_shm(200 + p) {
        mock::g_kernel.shm[shm].resize(1u << 16);
        mock::g_kernel.shm[data_shm].resize(1u << 16);
    }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    uint8_t* data() { return mock::g_kernel.shm[data_shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len, const char* ep = mock::Kernel::kDrm, uint32_t s = 0, uint32_t f = 0) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, s ? s : (len ? shm : 0), len, ep, 0, f ? f : fid);
        return mock::g_kernel.wait(r);
    }
    abi::DrmResp ask(const abi::DrmReq& r) {
        abi::DrmResp a{};
        memcpy(mem(), &r, sizeof(r));
        const int32_t wr = post(abi::OpCode::kWrite, sizeof(r));
        if (wr < 0) return a.status = wr, a;
        if (post(abi::OpCode::kRead, sizeof(a)) < 0) return a.status = abi::kErrIo, a;
        return memcpy(&a, mem(), sizeof(a)), a;
    }
    std::string read_ep(const char* ep) {
        memset(data(), 0, 4096);
        const int32_t n = post(abi::OpCode::kRead, 4096, ep, data_shm, 0);
        return n > 0 ? std::string(reinterpret_cast<const char*>(data()), static_cast<size_t>(n)) : "";
    }
    int32_t write_ep(const char* ep, const char* txt) {
        const size_t n = strlen(txt);
        memcpy(data(), txt, n);
        return post(abi::OpCode::kWrite, static_cast<uint32_t>(n), ep, data_shm, 0);
    }
    void leave() { mock::g_kernel.close_drm(pid, fid); }
};

void test_multi_crtc() {
    Client c(60);

    // 1. Capabilities and CRTC enumeration
    abi::DrmReq q{};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
    abi::DrmResp r = c.ask(q);
    check(r.status == 0 && (r.caps & abi::kDrmCapMultiCrtc) != 0u, "kGetResources sets kDrmCapMultiCrtc");

    // Register data_shm as allowed via a small read or pass shm directly
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeGetCrtcs);
    q.cs_shm_id = c.shm, q.cs_shm_off = 4096, q.cs_bytes = 4096;
    r = c.ask(q);
    check(r.status == 0 && r.handle == 2u && r.size == 2u * sizeof(abi::DrmCrtcInfo), "kModeGetCrtcs returns 2 CRTCs");
    abi::DrmCrtcInfo crtcs[2]{};
    memcpy(crtcs, c.mem() + 4096, sizeof(crtcs));
    check(crtcs[0].id == 0u && strcmp(crtcs[0].name, "LVDS-1") == 0 && (crtcs[0].flags & abi::kCrtcFlagPrimary), "CRTC 0 is LVDS-1 primary");
    check(crtcs[1].id == 1u && strcmp(crtcs[1].name, "HDMI-1") == 0 && crtcs[1].connector == uint8_t(abi::ConnectorKind::kHdmi) &&
          (crtcs[1].flags & abi::kCrtcFlagConnected) && !(crtcs[1].flags & abi::kCrtcFlagEnabled), "CRTC 1 is HDMI-1 connected disabled");

    // 2. Per-CRTC modes and EDID
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeGetModes);
    q.target = 1u, q.cs_shm_id = c.shm, q.cs_shm_off = 4096, q.cs_bytes = 4096;
    r = c.ask(q);
    check(r.status == 0 && r.handle == 2u, "CRTC 1 reports 2 modes");
    abi::DrmModeInfo modes[2]{};
    memcpy(modes, c.mem() + 4096, sizeof(modes));
    check(modes[0].width == 1920u && modes[1].width == 1280u, "CRTC 1 mode list has 1920x1080 and 1280x720");

    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeGetEdid);
    q.target = 1u, q.cs_shm_id = c.shm, q.cs_shm_off = 4096, q.cs_bytes = 256;
    r = c.ask(q);
    check(r.status == 0 && r.size == 128u && c.mem()[4096 + 8] == 0x22u, "CRTC 1 EDID matches g_edid1");

    q.target = 2u;
    check(c.ask(q).status == abi::kErrInval, "invalid CRTC index refused");

    // 3. Clone mode on CRTC 1 and primary scanout flip propagation
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc);
    q.target = 1u, q.flags = abi::kModeCrtcClone, q.width = 1280u, q.height = 720u, q.bpp = 32u;
    r = c.ask(q);
    check(r.status == 0 && g_c1.enabled && g_c1.w == 1280u && g_c1.h == 720u && g_c1.scanout == 0u, "CRTC 1 clone enabled at 1280x720");

    // Allocate a VRAM BO for CRTC 0 and flip CRTC 0 -> cloned CRTC 1 must follow!
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), q.flags = abi::kGemFlagVram, q.width = kW0, q.height = kH0;
    const abi::DrmResp bo0 = c.ask(q);
    check(bo0.status == 0 && bo0.handle != 0u && bo0.vram_off > 0u, "allocated primary flip BO");
    const uint32_t flips_before = g_c1.flips;
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc), q.target = 0u, q.handle = bo0.handle;
    r = c.ask(q);
    check(r.status == 0 && g_c0_scanout == bo0.vram_off && g_c1.scanout == bo0.vram_off && g_c1.flips == flips_before + 1u,
          "primary scanout switch propagates to cloned CRTC 1");

    // 4. Independent extended BO on CRTC 1 + kPageFlip(target=1) + BO-close unbind
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), q.flags = abi::kGemFlagVram, q.width = 1920u, q.height = 1080u;
    const abi::DrmResp bo1 = c.ask(q);
    check(bo1.status == 0 && bo1.handle != 0u, "allocated 1920x1080 BO for CRTC 1");
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc);
    q.target = 1u, q.handle = bo1.handle, q.width = 1920u, q.height = 1080u, q.bpp = 32u;
    r = c.ask(q);
    check(r.status == 0 && g_c1.w == 1920u && g_c1.h == 1080u && g_c1.scanout == bo1.vram_off && g_c1.pitch == 1920u * 4u,
          "CRTC 1 bound to independent 1920x1080 BO");

    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), q.flags = abi::kGemFlagVram, q.width = 1920u, q.height = 1080u;
    const abi::DrmResp bo2 = c.ask(q);
    check(bo2.status == 0 && bo2.handle != 0u, "allocated second 1920x1080 BO for CRTC 1 flip");
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip), q.target = 1u, q.handle = bo2.handle;
    r = c.ask(q);
    check(r.status == 0 && g_c1.scanout == bo2.vram_off && g_c0_scanout == bo0.vram_off,
          "kPageFlip target=1 flips CRTC 1 without affecting CRTC 0");

    // Closing bo2 unbinds CRTC 1 back to primary scanout
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), q.handle = bo2.handle;
    check(c.ask(q).status == 0 && g_c1.scanout == g_c0_scanout, "closing CRTC 1 BO safely restores scanout");

    // 5. Disable via kModeCrtcDisable
    q = {};
    q.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc), q.target = 1u, q.flags = abi::kModeCrtcDisable;
    check(c.ask(q).status == 0 && !g_c1.enabled, "kModeCrtcDisable turns off CRTC 1");

    // 6. /dev/fb0/crtcs text readout and /dev/fb0/ctl crtc commands
    check(c.write_ep("/dev/fb0/ctl", "crtc 1 detect") > 0 && g_c1.detects == 1u, "/dev/fb0/ctl crtc 1 detect");
    check(c.write_ep("/dev/fb0/ctl", "crtc 1 clone") > 0 && g_c1.enabled && g_c1.w == 1280u && g_c1.h == 720u,
          "/dev/fb0/ctl crtc 1 clone picks 1:1 1280x720");
    const std::string txt = c.read_ep("/dev/fb0/crtcs");
    check(txt.find("0 LVDS-1 connected enabled primary 1280x720@60") != std::string::npos, "/dev/fb0/crtcs lists CRTC 0");
    check(txt.find("1 HDMI-1 connected enabled clone 1280x720@60") != std::string::npos, "/dev/fb0/crtcs lists CRTC 1 clone");
    check(c.write_ep("/dev/fb0/ctl", "crtc 1 off") > 0 && !g_c1.enabled, "/dev/fb0/ctl crtc 1 off");

    c.leave();
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock-multi", d.pixels = g_vram.data(), d.hw_present = true;
    d.width = kW0, d.height = kH0, d.pitch = kP0, d.bpp = 32, d.fb_bytes = size_t{kP0} * kH0;
    d.depths = fb::kDepth32, d.vram_bytes = kVram;
    d.hw_set_scanout = [](fb::FbDev*, uint32_t off, bool) { return g_c0_scanout = off, true; };
    d.hw_crtc_count = mock_crtc_count;
    d.hw_crtc_info = mock_crtc_info;
    d.hw_crtc_get_modes = mock_crtc_get_modes;
    d.hw_crtc_get_edid = mock_crtc_get_edid;
    d.hw_crtc_set_mode = mock_crtc_set_mode;
    d.hw_crtc_set_scanout = mock_crtc_set_scanout;
    d.hw_crtc_detect = mock_crtc_detect;
    return &d;
}

int main() {
    std::thread(server_main, 0).detach();
    test_multi_crtc();
    printf("crtc_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
