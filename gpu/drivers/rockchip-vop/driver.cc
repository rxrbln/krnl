// Rockchip VOP1 (RK3326 / PX30 VOPB + PWM1 backlight) & VOP2 (RK3588 / RK3568) scanout display driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/fb_drv.h"

namespace fb {
namespace {

// Rockchip PX30 / RK3326 VOP1 (VOPB) register offsets (base 0xFF460000).
constexpr uint32_t kVopRegCfgDone    = 0x0000u;
constexpr uint32_t kVopVersionInfo   = 0x0004u;
constexpr uint32_t kVopSysCtrl       = 0x0008u;
constexpr uint32_t kVopIntrClear0    = 0x0014u;
constexpr uint32_t kVopIntrRawSts0   = 0x001Cu;
constexpr uint32_t kVopWin0Ctrl0     = 0x0030u;
constexpr uint32_t kVopWin0Vir       = 0x003Cu;
constexpr uint32_t kVopWin0YrgbMst   = 0x0040u;
constexpr uint32_t kVopWin0ActInfo   = 0x0048u;
constexpr uint32_t kVopWin0DspInfo   = 0x004Cu;

constexpr uint32_t kVopSysStandbyEn  = 1u << 22;
constexpr uint32_t kVopIntrFs        = 1u << 3;
constexpr uint32_t kVopIntrFsNew     = 1u << 4;
constexpr uint32_t kVopWin0En        = 1u << 0;
constexpr uint32_t kVopWin0FmtMask   = 0x7u << 1; // 0 = ARGB8888

// Rockchip VOP2 (RK3568 / RK3588) register offsets (base 0xFDD90000 on RK3588).
constexpr uint32_t kVop2RegCfgDone        = 0x0000u;
constexpr uint32_t kVop2GlbCfgDoneEn      = 1u << 15;
constexpr uint32_t kVop2VersionRk3588     = 0x40176786u;

constexpr uint32_t vop2_vp_int_clr(uint32_t vp)     { return 0x00A4u + vp * 0x10u; }
constexpr uint32_t vop2_vp_int_raw_sts(uint32_t vp) { return 0x00ACu + vp * 0x10u; }
constexpr uint32_t kVop2IntrFsNew         = 1u << 4;
constexpr uint32_t kVop2IntrFsField       = 1u << 15;

// VOP2 Overlay registers
constexpr uint32_t kVop2OvlCtrl           = 0x0600u;
constexpr uint32_t kVop2OvlPortSel        = 0x0608u;
constexpr uint32_t kVop2OvlRegDoneImd     = 1u << 28;

// VOP2 Video Port registers (VP0=0x0C00, VP1=0x0D00, VP2=0x0E00, VP3=0x0F00)
constexpr uint32_t vop2_vp_base(uint32_t vp) { return 0x0C00u + vp * 0x100u; }
constexpr uint32_t kVop2VpDspCtrl         = 0x00u;
constexpr uint32_t kVop2VpStandby         = 1u << 31;
constexpr uint32_t kVop2VpHtotalHsEnd     = 0x48u;
constexpr uint32_t kVop2VpHactStEnd       = 0x4Cu;
constexpr uint32_t kVop2VpVtotalVsEnd     = 0x50u;
constexpr uint32_t kVop2VpVactStEnd       = 0x54u;

// VOP2 Cluster0..3 windows (0x1000, 0x1200, 0x1400, 0x1600)
constexpr uint32_t vop2_cluster_base(uint32_t idx) { return 0x1000u + idx * 0x200u; }
constexpr uint32_t kVop2ClusterWinCtrl0   = 0x00u;
constexpr uint32_t kVop2ClusterWinYrgbMst = 0x10u;
constexpr uint32_t kVop2ClusterWinVir     = 0x18u;
constexpr uint32_t kVop2ClusterWinActInfo = 0x20u;
constexpr uint32_t kVop2ClusterWinDspInfo = 0x24u;
constexpr uint32_t kVop2ClusterWinDspSt   = 0x28u;
constexpr uint32_t kVop2ClusterTransform  = 0x3Cu;
constexpr uint32_t kVop2ClusterCtrl       = 0x100u;
constexpr uint32_t kVop2ClusterEn         = 1u << 0;
constexpr uint32_t kVop2ClusterAfbcEn     = 1u << 1;
constexpr uint32_t kVop2ClusterLbModeMask = 0xFu << 4;
constexpr uint32_t kVop2ClusterLbModeRgb  = 0x4u << 4; // 4x4096 RGB linear line buffer

// VOP2 Esmart0..3 windows (0x1800, 0x1A00, 0x1C00, 0x1E00)
constexpr uint32_t vop2_esmart_base(uint32_t idx) { return 0x1800u + idx * 0x200u; }
constexpr uint32_t kVop2SmartCtrl0        = 0x00u;
constexpr uint32_t kVop2SmartReg0Ctrl     = 0x10u;
constexpr uint32_t kVop2SmartReg0YrgbMst  = 0x14u;
constexpr uint32_t kVop2SmartReg0Vir      = 0x1Cu;
constexpr uint32_t kVop2SmartReg0ActInfo  = 0x20u;
constexpr uint32_t kVop2SmartReg0DspInfo  = 0x24u;
constexpr uint32_t kVop2SmartReg0DspSt    = 0x28u;
constexpr uint32_t kVop2SmartColorKey     = 0xD0u;

// Common VOP2 window ctrl bits (Cluster WIN_CTRL0 & Esmart REGION0_CTRL)
constexpr uint32_t kVop2WinEn             = 1u << 0;
constexpr uint32_t kVop2WinFmtMask        = 0x1Fu << 1; // 0 = ARGB8888
constexpr uint32_t kVop2WinRbSwap         = 1u << 14;

// Rockchip PWM0..3 controller (base 0xFF200000); R36S LCD backlight uses PWM1 (+0x10).
constexpr uint32_t kPwmChStride      = 0x10u;
constexpr uint32_t kPwmBacklightCh   = 1u;
constexpr uint32_t kPwmPeriodHpr     = 0x04u;
constexpr uint32_t kPwmDutyLpr       = 0x08u;
constexpr uint32_t kPwmCtrl          = 0x0Cu;

constexpr uint32_t kPwmCtrlEn        = 1u << 0;
constexpr uint32_t kPwmCtrlModeCont  = 1u << 1;
constexpr uint32_t kPwmCtrlDutyPos   = 1u << 3;
constexpr uint32_t kPwmDefaultPeriod = 25000u; // ~1 kHz at 24 MHz

inline uint32_t rd32(volatile uint32_t* base, uint32_t off) {
    return base[off >> 2];
}

inline void wr32(volatile uint32_t* base, uint32_t off, uint32_t val) {
    base[off >> 2] = val;
}

inline void dma_barrier() {
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

bool cstr_contains(const char* haystack, const char* needle) {
    if (!haystack || !needle || !*needle) return false;
    for (const char* p = haystack; *p; ++p) {
        size_t i = 0;
        while (needle[i] && p[i] == needle[i]) ++i;
        if (!needle[i]) return true;
    }
    return false;
}

struct RkVop {
    FbDev fb{};
    abi::IoRing* ring = nullptr;
    volatile uint32_t* vop = nullptr;
    volatile uint32_t* pwm = nullptr;
    uint64_t fb_pa = 0;
    uint32_t vop_version = 0;
    uint32_t pwm_period = kPwmDefaultPeriod;
    uint32_t backlight_pct = 80u;
    bool is_vop2 = false;
    bool is_rk3588 = false;
    uint32_t vp_id = 0;        // VOP2 active Video Port (0..3)
    uint32_t win_idx = 0;      // VOP2 active window index (0..3)
    bool win_is_cluster = false;
    uint32_t boot_w = 0, boot_h = 0;
    bool active = false;

    void set_backlight(uint32_t pct) {
        if (pct > 100u) pct = 100u;
        backlight_pct = pct;
        if (!pwm) return;
        const uint32_t ch = kPwmBacklightCh * kPwmChStride;
        uint32_t period = rd32(pwm, ch + kPwmPeriodHpr);
        if (period < 100u || period > 0x00FFFFFFu) {
            period = pwm_period ? pwm_period : kPwmDefaultPeriod;
            wr32(pwm, ch + kPwmPeriodHpr, period);
        } else {
            pwm_period = period;
        }
        const uint32_t duty = static_cast<uint32_t>((static_cast<uint64_t>(period) * pct) / 100u);
        wr32(pwm, ch + kPwmDutyLpr, duty);
        const uint32_t ctrl = kPwmCtrlModeCont | kPwmCtrlDutyPos | (pct > 0u ? kPwmCtrlEn : 0u);
        wr32(pwm, ch + kPwmCtrl, ctrl);
    }

    void wait_vsync_vop1() const {
        if (!vop) return;
        if ((rd32(vop, kVopSysCtrl) & kVopSysStandbyEn) != 0) return;
        // Clear pending frame-start flag and wait for the next VSync pulse (~16.7ms at 60Hz).
        wr32(vop, kVopIntrClear0, kVopIntrFs | kVopIntrFsNew);
        for (uint32_t spin = 0; spin < 25000u; ++spin) {
            const uint32_t raw = rd32(vop, kVopIntrRawSts0);
            if ((raw & (kVopIntrFs | kVopIntrFsNew)) != 0) {
                wr32(vop, kVopIntrClear0, kVopIntrFs | kVopIntrFsNew);
                return;
            }
            if ((spin & 255u) == 255u && ring) {
                (void)usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 145));
            }
        }
    }

    void wait_vsync_vop2() const {
        if (!vop) return;
        const uint32_t vp_ctrl = rd32(vop, vop2_vp_base(vp_id) + kVop2VpDspCtrl);
        if ((vp_ctrl & kVop2VpStandby) != 0) return;
        const uint32_t clr_reg = vop2_vp_int_clr(vp_id);
        const uint32_t raw_reg = vop2_vp_int_raw_sts(vp_id);
        const uint32_t mask = kVop2IntrFsNew | kVop2IntrFsField;
        wr32(vop, clr_reg, mask);
        for (uint32_t spin = 0; spin < 25000u; ++spin) {
            if ((rd32(vop, raw_reg) & mask) != 0) {
                wr32(vop, clr_reg, mask);
                return;
            }
            if ((spin & 255u) == 255u && ring) {
                (void)usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 145));
            }
        }
    }

    void vop2_cfg_done() const {
        const uint32_t bit = 1u << vp_id;
        wr32(vop, kVop2RegCfgDone, kVop2GlbCfgDoneEn | bit | (bit << 16));
    }

    // Discover active VOP2 Video Port (VP0..VP3) and adopt U-Boot's enabled Esmart/Cluster window if any.
    void vop2_discover() {
        const uint32_t max_vps = is_rk3588 ? 4u : 3u;
        vp_id = 0u;
        boot_w = 0u;
        boot_h = 0u;
        for (uint32_t vp = 0; vp < max_vps; ++vp) {
            const uint32_t base = vop2_vp_base(vp);
            const uint32_t ctrl = rd32(vop, base + kVop2VpDspCtrl);
            if ((ctrl & kVop2VpStandby) != 0) continue;
            const uint32_t hact = rd32(vop, base + kVop2VpHactStEnd);
            const uint32_t vact = rd32(vop, base + kVop2VpVactStEnd);
            const uint32_t hst = (hact >> 16) & 0x1FFFu, hend = hact & 0x1FFFu;
            const uint32_t vst = (vact >> 16) & 0x1FFFu, vend = vact & 0x1FFFu;
            if (hend > hst && vend > vst) {
                vp_id = vp;
                boot_w = hend - hst;
                boot_h = vend - vst;
                break;
            }
        }

        // Check OVL_PORT_SEL for an already-enabled Esmart (bits 24..31) or Cluster (bits 16..23) window on vp_id.
        const uint32_t port_sel = rd32(vop, kVop2OvlPortSel);
        const uint32_t max_esmart = is_rk3588 ? 4u : 2u;
        const uint32_t max_cluster = is_rk3588 ? 4u : 2u;

        win_is_cluster = false;
        win_idx = 0u;
        bool adopted = false;

        for (uint32_t i = 0; i < max_esmart; ++i) {
            const uint32_t base = vop2_esmart_base(i);
            const uint32_t routed_vp = (port_sel >> (24u + i * 2u)) & 3u;
            if ((rd32(vop, base + kVop2SmartReg0Ctrl) & kVop2WinEn) != 0 && routed_vp == vp_id) {
                win_is_cluster = false;
                win_idx = i;
                adopted = true;
                break;
            }
        }
        if (!adopted) {
            for (uint32_t i = 0; i < max_cluster; ++i) {
                const uint32_t base = vop2_cluster_base(i);
                const uint32_t routed_vp = (port_sel >> (16u + i * 2u)) & 3u;
                if ((rd32(vop, base + kVop2ClusterWinCtrl0) & kVop2WinEn) != 0 && routed_vp == vp_id) {
                    win_is_cluster = true;
                    win_idx = i;
                    adopted = true;
                    break;
                }
            }
        }
        if (!adopted) {
            // Route Esmart0 (linear scanout) to vp_id.
            win_is_cluster = false;
            win_idx = 0u;
            const uint32_t shift = 24u + win_idx * 2u;
            const uint32_t new_sel = (port_sel & ~(3u << shift)) | ((vp_id & 3u) << shift);
            wr32(vop, kVop2OvlPortSel, new_sel);
            wr32(vop, kVop2OvlCtrl, rd32(vop, kVop2OvlCtrl) | kVop2OvlRegDoneImd);
        }
    }

    void commit_scanout_vop1(uint64_t pa, uint32_t pitch, uint32_t w, uint32_t h, bool vsync) {
        if (!vop || !pa) return;
        // Preserve U-Boot MIPI-DSI panel timings; update Win0 scanout base, stride, and format.
        const uint32_t ctrl0 = (rd32(vop, kVopWin0Ctrl0) & ~kVopWin0FmtMask) | kVopWin0En;
        wr32(vop, kVopWin0Ctrl0, ctrl0);
        wr32(vop, kVopWin0Vir, pitch >> 2);
        wr32(vop, kVopWin0YrgbMst, static_cast<uint32_t>(pa));
        if (w && h) {
            const uint32_t info = ((h - 1u) << 16) | (w - 1u);
            if (rd32(vop, kVopWin0ActInfo) == 0u) wr32(vop, kVopWin0ActInfo, info);
            if (rd32(vop, kVopWin0DspInfo) == 0u) wr32(vop, kVopWin0DspInfo, info);
        }
        dma_barrier();
        wr32(vop, kVopRegCfgDone, 1u);
        if (vsync) wait_vsync_vop1();
    }

    void commit_scanout_vop2(uint64_t pa, uint32_t pitch, uint32_t w, uint32_t h, bool vsync) {
        if (!vop || !pa || !w || !h) return;
        const uint32_t info = ((h - 1u) << 16) | ((w - 1u) & 0xFFFFu);
        const uint32_t vir = (pitch + 3u) >> 2;
        const bool rb_swap = (fb.fmt == abi::Fmt2d::kXbgr8888);

        if (win_is_cluster) {
            const uint32_t base = vop2_cluster_base(win_idx);
            uint32_t cctrl = rd32(vop, base + kVop2ClusterCtrl);
            cctrl = (cctrl & ~(kVop2ClusterAfbcEn | kVop2ClusterLbModeMask)) | kVop2ClusterEn | kVop2ClusterLbModeRgb;
            wr32(vop, base + kVop2ClusterCtrl, cctrl);
            wr32(vop, base + kVop2ClusterTransform, 0u);
            wr32(vop, base + kVop2ClusterWinVir, vir & 0xFFFFu);
            wr32(vop, base + kVop2ClusterWinYrgbMst, static_cast<uint32_t>(pa));
            wr32(vop, base + kVop2ClusterWinActInfo, info);
            wr32(vop, base + kVop2ClusterWinDspInfo, info);
            wr32(vop, base + kVop2ClusterWinDspSt, 0u);
            uint32_t ctrl0 = rd32(vop, base + kVop2ClusterWinCtrl0);
            ctrl0 = (ctrl0 & ~(kVop2WinFmtMask | kVop2WinRbSwap)) | kVop2WinEn | (rb_swap ? kVop2WinRbSwap : 0u);
            wr32(vop, base + kVop2ClusterWinCtrl0, ctrl0);
        } else {
            const uint32_t base = vop2_esmart_base(win_idx);
            wr32(vop, base + kVop2SmartCtrl0, rd32(vop, base + kVop2SmartCtrl0) & ~3u); // disable Y2R/R2Y
            wr32(vop, base + kVop2SmartColorKey, 0u);
            wr32(vop, base + kVop2SmartReg0Vir, vir & 0xFFFFu);
            wr32(vop, base + kVop2SmartReg0YrgbMst, static_cast<uint32_t>(pa));
            wr32(vop, base + kVop2SmartReg0ActInfo, info);
            wr32(vop, base + kVop2SmartReg0DspInfo, info);
            wr32(vop, base + kVop2SmartReg0DspSt, 0u);
            uint32_t ctrl0 = rd32(vop, base + kVop2SmartReg0Ctrl);
            ctrl0 = (ctrl0 & ~(kVop2WinFmtMask | kVop2WinRbSwap)) | kVop2WinEn | (rb_swap ? kVop2WinRbSwap : 0u);
            wr32(vop, base + kVop2SmartReg0Ctrl, ctrl0);
        }
        dma_barrier();
        vop2_cfg_done();
        if (vsync) wait_vsync_vop2();
    }

    void commit_scanout(uint64_t pa, uint32_t pitch, uint32_t w, uint32_t h, bool vsync) {
        if (is_vop2) commit_scanout_vop2(pa, pitch, w, h, vsync);
        else commit_scanout_vop1(pa, pitch, w, h, vsync);
    }
};

RkVop g_vop{};

bool vop_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    if (!self || !g_vop.vop || !g_vop.fb_pa) return false;
    if ((vram_off & 3u) != 0) return false;
    if (static_cast<uint64_t>(vram_off) + self->fb_bytes > self->vram_bytes) return false;
    g_vop.commit_scanout(g_vop.fb_pa + vram_off, self->pitch, self->width, self->height, vsync);
    return true;
}

bool vop2_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    if (!self || !g_vop.is_vop2 || depth != 32u || !width || !height || width > 4096u || height > 2160u) return false;
    const uint32_t pitch = (width * 4u + 63u) & ~63u;
    const size_t bytes = static_cast<size_t>((static_cast<uint64_t>(pitch) * height + 4095u) & ~4095ULL);
    if (bytes > self->vram_bytes) return false;
    self->width = width;
    self->height = height;
    self->pitch = pitch;
    self->fb_bytes = bytes;
    (void)self->set_depth(depth);
    g_vop.commit_scanout_vop2(g_vop.fb_pa, pitch, width, height, false);
    return true;
}

void vop_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    if (!self || !self->width || !self->height) return;
    abi::DrmModeInfo info{};
    info.width = static_cast<uint16_t>(self->width);
    info.height = static_cast<uint16_t>(self->height);
    info.refresh_hz = 60u;

    bool have_hw_timing = false;
    if (g_vop.is_vop2 && g_vop.vop) {
        const uint32_t base = vop2_vp_base(g_vop.vp_id);
        const uint32_t ht_hs = rd32(g_vop.vop, base + kVop2VpHtotalHsEnd);
        const uint32_t hact = rd32(g_vop.vop, base + kVop2VpHactStEnd);
        const uint32_t vt_vs = rd32(g_vop.vop, base + kVop2VpVtotalVsEnd);
        const uint32_t vact = rd32(g_vop.vop, base + kVop2VpVactStEnd);
        const uint32_t htotal = (ht_hs >> 16) & 0x1FFFu;
        const uint32_t hs_len = ht_hs & 0x1FFFu;
        const uint32_t hst = (hact >> 16) & 0x1FFFu, hend = hact & 0x1FFFu;
        const uint32_t vtotal = (vt_vs >> 16) & 0x1FFFu;
        const uint32_t vs_len = vt_vs & 0x1FFFu;
        const uint32_t vst = (vact >> 16) & 0x1FFFu, vend = vact & 0x1FFFu;
        if (htotal > hend && hend > hst && vtotal > vend && vend > vst) {
            const uint32_t hfp = htotal - hend;
            const uint32_t vfp = vtotal - vend;
            info.width = static_cast<uint16_t>(hend - hst);
            info.height = static_cast<uint16_t>(vend - vst);
            info.hsync_start = static_cast<uint16_t>(info.width + hfp);
            info.hsync_end = static_cast<uint16_t>(info.hsync_start + hs_len);
            info.htotal = static_cast<uint16_t>(htotal);
            info.vsync_start = static_cast<uint16_t>(info.height + vfp);
            info.vsync_end = static_cast<uint16_t>(info.vsync_start + vs_len);
            info.vtotal = static_cast<uint16_t>(vtotal);
            info.clock_khz = static_cast<uint32_t>((static_cast<uint64_t>(htotal) * vtotal * 60u) / 1000u);
            have_hw_timing = true;
        }
    }
    if (!have_hw_timing) {
        info.hsync_start = static_cast<uint16_t>(self->width + 16u);
        info.hsync_end = static_cast<uint16_t>(info.hsync_start + 96u);
        info.htotal = static_cast<uint16_t>(info.hsync_end + 48u);
        info.vsync_start = static_cast<uint16_t>(self->height + 10u);
        info.vsync_end = static_cast<uint16_t>(info.vsync_start + 2u);
        info.vtotal = static_cast<uint16_t>(info.vsync_end + 33u);
        info.clock_khz = static_cast<uint32_t>((static_cast<uint64_t>(info.htotal) * info.vtotal * 60u) / 1000u);
    }
    info.flags = abi::kDrmModeFlagCurrent | abi::kDrmModeFlagPreferred |
                 abi::kDrmModeFlagNHSync | abi::kDrmModeFlagNVSync;
    (void)out.push(info);
}

void append_str(gpu::Vec<char>& out, const char* s) {
    while (s && *s) (void)out.push(*s++);
}

void append_u32(gpu::Vec<char>& out, uint32_t v) {
    char buf[12];
    unsigned n = 0;
    do {
        buf[n++] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    } while (v && n < sizeof(buf));
    while (n) (void)out.push(buf[--n]);
}

void vop_status(FbDev*, gpu::Vec<char>& out) {
    if (g_vop.is_vop2) {
        append_str(out, " vop2_vp=");
        append_u32(out, g_vop.vp_id);
        append_str(out, g_vop.win_is_cluster ? " win=cluster" : " win=esmart");
        append_u32(out, g_vop.win_idx);
    } else {
        append_str(out, " backlight=");
        append_u32(out, g_vop.backlight_pct);
    }
}

bool str_eq(const char* a, size_t len, const char* b) {
    size_t i = 0;
    for (; i < len && b[i] != '\0'; ++i) {
        if (a[i] != b[i]) return false;
    }
    return i == len && b[i] == '\0';
}

bool vop_set(FbDev*, const char* key, size_t len, uint32_t value) {
    if (!g_vop.is_vop2 && str_eq(key, len, "backlight")) {
        g_vop.set_backlight(value);
        return true;
    }
    return false;
}

bool dma_alloc_fb(abi::IoRing& ring, uint32_t bytes, uint64_t& pa, uintptr_t& va) {
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, bytes, 0, 142);
    uint64_t v = 0;
    pa = 0;
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    sqe.aux[1] = reinterpret_cast<uintptr_t>(&v);
    if (usr::ring_call(ring, sqe) != 0 || !pa || !v) return false;
    va = static_cast<uintptr_t>(v);
    return true;
}

} // namespace

FbDev* probe_rk_vop(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    if (dev.kind != abi::kPlatformRkVop || !dev.mmio_va || g_vop.active) return nullptr;
    // Only bind the VOP instance (not the companion PWM platform device on RK3326).
    if (dev.mmio_size < 0x100u) return nullptr;

    g_vop = RkVop{};
    g_vop.ring = &ring;
    g_vop.vop = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(dev.mmio_va));
    g_vop.vop_version = rd32(g_vop.vop, kVopVersionInfo);

    const bool compat_vop2 = cstr_contains(dev.compat, "rk3588") || cstr_contains(dev.compat, "rk3568") ||
                             cstr_contains(dev.compat, "rk3566") || cstr_contains(dev.compat, "vop2");
    const bool ver_vop2 = (g_vop.vop_version >> 24) >= 0x40u && g_vop.vop_version != 0xFFFFFFFFu;
    g_vop.is_vop2 = (compat_vop2 || ver_vop2) && dev.mmio_size >= 0x2000u;
    g_vop.is_rk3588 = cstr_contains(dev.compat, "rk3588") || g_vop.vop_version == kVop2VersionRk3588;

    if (g_vop.is_vop2) {
        g_vop.vop2_discover();
    } else {
        // Map the companion Rockchip PWM controller (second kPlatformRkVop entry on RK3326/R36S).
        for (uint32_t i = 0; i < 8u; ++i) {
            abi::PlatformDevInfo pdev{};
            abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&pdev),
                                         sizeof(pdev), abi::kDevMapPlatform, 143);
            map.aux[0] = i;
            map.aux[1] = abi::kPlatformRkVop;
            const int32_t rc = usr::ring_call(ring, map);
            if (rc == abi::kErrNoEnt) break;
            if (rc == 0 && pdev.kind == abi::kPlatformRkVop && pdev.mmio_va && pdev.mmio_va != dev.mmio_va) {
                g_vop.pwm = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(pdev.mmio_va));
                break;
            }
        }
    }

    // Reuse U-Boot simple-framebuffer if present, else allocate DMA FB.
    uint32_t width = 0, height = 0, pitch = 0;
    uintptr_t fb_va = 0;
    uint64_t fb_pa = 0;
    size_t vram_bytes = 0;

    abi::FbBootInfo boot{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&boot),
                                           sizeof(boot), 6, 144)) == 0 &&
        boot.present && boot.fb_va && boot.fb_dma && boot.width && boot.height && boot.bpp == 32u) {
        width = boot.width;
        height = boot.height;
        pitch = boot.pitch ? boot.pitch : (width * 4u);
        fb_va = static_cast<uintptr_t>(boot.fb_va);
        fb_pa = boot.fb_dma;
        vram_bytes = boot.mapped_bytes ? boot.mapped_bytes
                                       : static_cast<size_t>((static_cast<uint64_t>(pitch) * height + 4095u) & ~4095ULL);
    } else {
        constexpr uint32_t kMaxDma = abi::kDmaAllocMaxPages * 4096u;
        const uint32_t req_w = (g_vop.is_vop2 && g_vop.boot_w && g_vop.boot_w <= 1920u) ? g_vop.boot_w : 640u;
        const uint32_t req_h = (g_vop.is_vop2 && g_vop.boot_h && g_vop.boot_h <= 1080u) ? g_vop.boot_h : 480u;
        const uint32_t req_pitch = (req_w * 4u + 63u) & ~63u;
        const uint32_t req_bytes = static_cast<uint32_t>((static_cast<uint64_t>(req_pitch) * req_h + 4095u) & ~4095ULL);
        if (req_bytes <= kMaxDma && dma_alloc_fb(ring, req_bytes, fb_pa, fb_va)) {
            width = req_w;
            height = req_h;
            pitch = req_pitch;
            vram_bytes = req_bytes;
        } else if (dma_alloc_fb(ring, 640u * 480u * 4u, fb_pa, fb_va)) {
            width = 640u;
            height = 480u;
            pitch = width * 4u;
            vram_bytes = 640u * 480u * 4u;
        } else if (dma_alloc_fb(ring, kMaxDma, fb_pa, fb_va)) {
            width = 320u;
            height = 200u;
            pitch = width * 4u;
            vram_bytes = kMaxDma;
        } else {
            return nullptr;
        }
    }

    g_vop.fb_pa = fb_pa;
    g_vop.active = true;
    if (!g_vop.is_vop2 && g_vop.pwm) {
        // Read current backlight duty if U-Boot already enabled PWM1, else set 80%.
        const uint32_t ch = kPwmBacklightCh * kPwmChStride;
        const uint32_t period = rd32(g_vop.pwm, ch + kPwmPeriodHpr);
        const uint32_t duty = rd32(g_vop.pwm, ch + kPwmDutyLpr);
        if (period >= 100u && period <= 0x00FFFFFFu && duty <= period &&
            (rd32(g_vop.pwm, ch + kPwmCtrl) & kPwmCtrlEn) != 0) {
            g_vop.pwm_period = period;
            g_vop.backlight_pct = static_cast<uint32_t>((static_cast<uint64_t>(duty) * 100u) / period);
        } else {
            g_vop.set_backlight(80u);
        }
    }

    FbDev& fb = g_vop.fb;
    fb = FbDev{};
    fb.name = g_vop.is_vop2 ? "rockchip-vop2" : "rockchip-vop";
    fb.hw_present = true;
    fb.hw_info = g_vop.is_vop2 ? (g_vop.is_rk3588 ? "Rockchip RK3588 VOP2" : "Rockchip RK3568 VOP2")
                               : "Rockchip RK3326 VOPB + PWM1 backlight";
    fb.width = width;
    fb.height = height;
    fb.pitch = pitch;
    fb.bpp = 32u;
    fb.pixels = reinterpret_cast<volatile uint32_t*>(fb_va);
    fb.fb_bytes = static_cast<size_t>((static_cast<uint64_t>(pitch) * height + 4095u) & ~4095ULL);
    fb.fb_dma = fb_pa;
    fb.vram_bytes = vram_bytes;
    fb.hw_set_scanout = vop_set_scanout;
    fb.hw_get_modes = vop_get_modes;
    fb.hw_status = vop_status;
    fb.hw_set = vop_set;
    if (g_vop.is_vop2) fb.hw_set_mode = vop2_set_mode;

    g_vop.commit_scanout(fb_pa, pitch, width, height, false);

    if (g_vop.is_vop2) {
        usr::KlogLine(ring).s("[rk-vop2] ver=0x").x(g_vop.vop_version, 8)
            .s(" vp=").u(g_vop.vp_id).s(g_vop.win_is_cluster ? " cluster" : " esmart").u(g_vop.win_idx)
            .s(" ").u(width).s("x").u(height).s("x32 pa=0x").x(static_cast<uint32_t>(fb_pa));
    } else {
        usr::KlogLine(ring).s("[rk-vop] VOPB ver=0x").x(g_vop.vop_version, 8)
            .s(" ").u(width).s("x").u(height).s("x32 pa=0x").x(static_cast<uint32_t>(fb_pa))
            .s(" bl=").u(g_vop.backlight_pct).s("%");
    }
    return &fb;
}

} // namespace fb
