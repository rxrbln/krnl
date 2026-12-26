// Vendor-neutral display modes: EDID parsing, VESA DMT/CVT timings and mode selection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/common/mode.h"
#include "abi/syscall.h"

namespace fb::modes {
namespace {

#include "dmt_data.h"

struct Cea {
    uint8_t vic, aspect;
    uint32_t clock;
    uint16_t hd, hss, hse, ht, vd, vss, vse, vt;
};
// Linux drivers/gpu/drm/drm_edid.c:786-970 (edid_cea_modes_1), progressive formats up to 148.5 MHz
constexpr Cea kCea[] = {
    {1, 1, 25175, 640, 656, 752, 800, 480, 490, 492, 525},
    {2, 1, 27000, 720, 736, 798, 858, 480, 489, 495, 525},
    {4, 2, 74250, 1280, 1390, 1430, 1650, 720, 725, 730, 750},
    {16, 2, 148500, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125},
    {17, 1, 27000, 720, 732, 796, 864, 576, 581, 586, 625},
    {19, 2, 74250, 1280, 1720, 1760, 1980, 720, 725, 730, 750},
    {31, 2, 148500, 1920, 2448, 2492, 2640, 1080, 1084, 1089, 1125},
    {32, 2, 74250, 1920, 2558, 2602, 2750, 1080, 1084, 1089, 1125},
    {33, 2, 74250, 1920, 2448, 2492, 2640, 1080, 1084, 1089, 1125},
    {34, 2, 74250, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125},
};

constexpr uint32_t kMinClock = 25000; // nouveau_connector_mode_valid() lower bound

ModeTiming from_row(const DmtRow& r) {
    ModeTiming m;
    m.clock = r.clock;
    m.hdisplay = r.hd, m.hsync_start = r.hss, m.hsync_end = r.hse, m.htotal = r.ht;
    m.vdisplay = r.vd, m.vsync_start = r.vss, m.vsync_end = r.vse, m.vtotal = r.vt;
    m.flags = r.flags;
    return m;
}

bool same_timing(const ModeTiming& a, const ModeTiming& b) {
    return a.clock == b.clock && a.hdisplay == b.hdisplay && a.hsync_start == b.hsync_start &&
           a.hsync_end == b.hsync_end && a.htotal == b.htotal && a.vdisplay == b.vdisplay &&
           a.vsync_start == b.vsync_start && a.vsync_end == b.vsync_end && a.vtotal == b.vtotal && a.flags == b.flags;
}

// Interlaced and stereo modes are not driven by this driver and are dropped.
void add_mode(EdidInfo& e, const ModeTiming& m) {
    if (!m.clock || (m.flags & kModeInterlace)) return;
    for (size_t i = 0; i < e.modes.size(); ++i)
        if (same_timing(e.modes[i], m)) return;
    e.modes.push(m);
}

// drm_edid.c drm_mode_detailed() field layout.
bool parse_dtd(const uint8_t* p, ModeTiming& m) {
    const uint32_t clock = (p[0] | p[1] << 8) * 10u;
    const uint32_t hact = (p[4] & 0xf0u) << 4 | p[2], hblank = (p[4] & 0x0fu) << 8 | p[3];
    const uint32_t vact = (p[7] & 0xf0u) << 4 | p[5], vblank = (p[7] & 0x0fu) << 8 | p[6];
    const uint32_t hso = (p[11] & 0xc0u) << 2 | p[8], hsw = (p[11] & 0x30u) << 4 | p[9];
    const uint32_t vso = (p[11] & 0x0cu) << 2 | p[10] >> 4, vsw = (p[11] & 0x03u) << 4 | (p[10] & 0x0fu);
    if (!clock || hact < 64 || vact < 64 || !hsw || !vsw) return false;
    if (p[17] & 0x20) return false; // stereo
    m = ModeTiming{};
    m.clock = clock;
    m.hdisplay = static_cast<uint16_t>(hact);
    m.hsync_start = static_cast<uint16_t>(hact + hso);
    m.hsync_end = static_cast<uint16_t>(m.hsync_start + hsw);
    m.htotal = static_cast<uint16_t>(hact + hblank);
    m.vdisplay = static_cast<uint16_t>(vact);
    m.vsync_start = static_cast<uint16_t>(vact + vso);
    m.vsync_end = static_cast<uint16_t>(m.vsync_start + vsw);
    m.vtotal = static_cast<uint16_t>(vact + vblank);
    if (m.hsync_end > m.htotal) m.htotal = static_cast<uint16_t>(m.hsync_end + 1);
    if (m.vsync_end > m.vtotal) m.vtotal = static_cast<uint16_t>(m.vsync_end + 1);
    m.flags = (p[17] & 0x02 ? kModePHSync : kModeNHSync) | (p[17] & 0x04 ? kModePVSync : kModeNVSync);
    if (p[17] & 0x80) m.flags |= kModeInterlace;
    return true;
}

void add_std(EdidInfo& e, uint8_t a, uint8_t b) {
    if ((a == 0x00 && b == 0x00) || (a == 0x01 && b == 0x01) || (a == 0x20 && b == 0x20)) return;
    const uint32_t w = (a + 31u) * 8u, hz = (b & 0x3fu) + 60u;
    uint32_t h;
    switch (b >> 6) {
    case 0: h = e.revision < 3 ? w : w * 10 / 16; break;
    case 1: h = w * 3 / 4; break;
    case 2: h = w * 4 / 5; break;
    default: h = w * 9 / 16; break;
    }
    // drm_mode_std(): reduced-blanking DMT first for digital sinks, then DMT, then CVT for EDID 1.4.
    ModeTiming m;
    if ((e.digital && mode_dmt(w, h, hz, true, m)) || mode_dmt(w, h, hz, false, m) ||
        (e.cvt_std && mode_cvt(w, h, hz, false, m)))
        add_mode(e, m);
}

void parse_descriptor(EdidInfo& e, const uint8_t* p) {
    switch (p[3]) {
    case 0xfd: { // display range limits
        e.min_vhz = p[5], e.max_vhz = p[6], e.min_hkhz = p[7], e.max_hkhz = p[8];
        if (e.revision >= 4) {
            if (p[4] & 0x01) e.min_vhz += 255;
            if (p[4] & 0x02) e.max_vhz += 255;
            if (p[4] & 0x04) e.min_hkhz += 255;
            if (p[4] & 0x08) e.max_hkhz += 255;
        }
        e.max_clock = p[9] * 10000u;
        e.has_range = e.max_vhz && e.max_hkhz;
        break;
    }
    case 0xfa: // additional standard timings
        for (uint32_t i = 0; i < 6; ++i) add_std(e, p[5 + i * 2], p[6 + i * 2]);
        break;
    case 0xf7: // established timings III
        for (uint32_t i = 0; i < 6; ++i)
            for (int j = 7; j >= 0; --j) {
                const uint32_t idx = i * 8 + static_cast<uint32_t>(7 - j);
                ModeTiming m;
                if (idx < sizeof(kEst3Modes) / sizeof(kEst3Modes[0]) && (p[6 + i] & (1u << j)) &&
                    mode_dmt(kEst3Modes[idx].w, kEst3Modes[idx].h, kEst3Modes[idx].hz, kEst3Modes[idx].rb, m))
                    add_mode(e, m);
            }
        break;
    default: break;
    }
}

bool block_ok(const uint8_t* p) {
    uint8_t sum = 0;
    for (uint32_t i = 0; i < 128; ++i) sum = static_cast<uint8_t>(sum + p[i]);
    return sum == 0;
}

void parse_cea(EdidInfo& e, const uint8_t* p) {
    struct CtaVic { uint8_t vic; uint16_t w, h; };
    static constexpr CtaVic kCtaVics[] = {
        {1, 640, 480}, {4, 1280, 720}, {16, 1920, 1080},
    };
    const uint32_t d = p[2];
    if (p[1] >= 2 && (p[3] & 0x40u)) e.pcm_rates |= 0x07u; // basic audio
    if (d >= 4 && d <= 127) {
        for (uint32_t i = 4; i < d;) {
            const uint32_t tag = p[i] >> 5, len = p[i] & 0x1fu;
            if (i + 1 + len > d) break;
            if (tag == 3 && len >= 3 && p[i + 1] == 0x03 && p[i + 2] == 0x0c && p[i + 3] == 0x00) {
                e.hdmi = true;
            } else if (tag == 1 && p[1] >= 3) {
                for (uint32_t j = 1; j + 2 <= len; j += 3) // PCM with 16 bits, for at least two channels
                    if ((p[i + j] >> 3 & 0x0fu) == 1 && (p[i + j] & 7u) && (p[i + j + 2] & 1u)) e.pcm_rates |= p[i + j + 1] & 0x7fu;
            } else if (tag == 2 && p[1] >= 3) {
                for (uint32_t j = 0; j < len; ++j) {
                    const uint8_t svd = p[i + 1 + j];
                    const uint8_t vic = svd & 0x7fu;
                    if (!vic || vic > 64u) continue;
                    for (const auto& v : kCtaVics) {
                        ModeTiming m;
                        if (vic == v.vic && mode_dmt(v.w, v.h, 60, false, m)) {
                            m.preferred = (svd & 0x80u) != 0;
                            add_mode(e, m);
                        }
                    }
                }
            }
            i += 1 + len;
        }
    }
    if (d < 4) return;
    for (uint32_t i = d; i + 18 <= 127; i += 18) {
        ModeTiming m;
        if (!p[i] && !p[i + 1]) break;
        if (parse_dtd(p + i, m)) add_mode(e, m);
    }
}

} // namespace

uint32_t mode_refresh(const ModeTiming& m) {
    const uint32_t den = static_cast<uint32_t>(m.htotal) * m.vtotal;
    if (!den) return 0;
    const uint64_t num = static_cast<uint64_t>(m.clock) * 1000u * ((m.flags & kModeInterlace) ? 2u : 1u);
    return static_cast<uint32_t>((num + den / 2) / den);
}

bool mode_dmt(uint32_t w, uint32_t h, uint32_t hz, bool rb, ModeTiming& out) {
    for (const auto& r : kDmtModes) {
        if (r.hd != w || r.vd != h || r.rb != rb) continue;
        const ModeTiming m = from_row(r);
        if (mode_refresh(m) != hz) continue;
        out = m;
        return true;
    }
    return false;
}

// drm_modes.c drm_cvt_mode() without margins and interlace; the pixel clock is rounded down to the
// 250 kHz CVT step as the VESA CVT 1.2 formula requires.
bool mode_cvt(uint32_t w, uint32_t h, uint32_t hz, bool reduced, ModeTiming& out) {
    constexpr uint32_t kHv = 1000, kMinVPorch = 3, kMinVBPorch = 6, kGran = 8, kClockStep = 250;
    if (!w || !h || w > 0x7fff || h > 0x7fff || hz > 240) return false;
    if (!hz) hz = 60;
    const uint32_t vfield = hz;
    const uint32_t hd = w - w % kGran, vd = h;
    uint32_t vsync;
    if (!(vd % 3) && vd * 4 / 3 == w) vsync = 4;
    else if (!(vd % 9) && vd * 16 / 9 == w) vsync = 5;
    else if (!(vd % 10) && vd * 16 / 10 == w) vsync = 6;
    else if ((!(vd % 4) && vd * 5 / 4 == w) || (!(vd % 9) && vd * 15 / 9 == w)) vsync = 7;
    else vsync = 10;

    ModeTiming m;
    uint32_t hperiod, htotal, hss, hse, vtotal;
    if (!reduced) {
        constexpr uint32_t kMinVsyncBp = 550, kHsyncPct = 8;
        constexpr int32_t kMPrime = 600 * 128 / 256, kCPrime = (40 - 20) * 128 / 256 + 20;
        hperiod = (kHv * 1000000 - kMinVsyncBp * kHv * vfield) * 2 / ((vd + kMinVPorch) * 2 * vfield);
        if (!hperiod) return false;
        uint32_t vsbp = kMinVsyncBp * kHv / hperiod + 1;
        if (vsbp < vsync + kMinVPorch) vsbp = vsync + kMinVPorch;
        vtotal = vd + vsbp + kMinVPorch;
        int32_t pct = kCPrime * static_cast<int32_t>(kHv) - kMPrime * static_cast<int32_t>(hperiod / 1000) -
                      kMPrime * static_cast<int32_t>(hperiod % 1000) / 1000;
        if (pct < 20 * static_cast<int32_t>(kHv)) pct = 20 * static_cast<int32_t>(kHv);
        uint32_t hblank = hd * static_cast<uint32_t>(pct) / (100 * kHv - static_cast<uint32_t>(pct));
        hblank -= hblank % (2 * kGran);
        htotal = hd + hblank;
        hse = hd + hblank / 2;
        hss = hse - htotal * kHsyncPct / 100;
        hss += kGran - hss % kGran;
        m.flags = kModeNHSync | kModePVSync;
    } else {
        constexpr uint32_t kRbMinVblank = 460, kRbHSync = 32, kRbHBlank = 160, kRbVfPorch = 3;
        hperiod = (kHv * 1000000 - kRbMinVblank * kHv * vfield) / (vd * vfield);
        if (!hperiod) return false;
        uint32_t vbi = kRbMinVblank * kHv / hperiod + 1;
        if (vbi < kRbVfPorch + vsync + kMinVBPorch) vbi = kRbVfPorch + vsync + kMinVBPorch;
        vtotal = vd + vbi;
        htotal = hd + kRbHBlank;
        hse = hd + kRbHBlank / 2;
        hss = hse - kRbHSync;
        m.flags = kModePHSync | kModeNVSync;
    }
    if (htotal > 0xffff || vtotal > 0xffff) return false;
    uint32_t clock = static_cast<uint32_t>((static_cast<uint64_t>(htotal) * kHv * 1000) / hperiod);
    clock -= clock % kClockStep;
    m.clock = clock;
    m.hdisplay = static_cast<uint16_t>(hd), m.hsync_start = static_cast<uint16_t>(hss);
    m.hsync_end = static_cast<uint16_t>(hse), m.htotal = static_cast<uint16_t>(htotal);
    m.vdisplay = static_cast<uint16_t>(vd);
    m.vsync_start = static_cast<uint16_t>(vd + kMinVPorch); // CVT_MIN_V_PORCH == CVT_RB_VFPORCH
    m.vsync_end = static_cast<uint16_t>(m.vsync_start + vsync);
    m.vtotal = static_cast<uint16_t>(vtotal);
    out = m;
    return true;
}

bool edid_parse(const uint8_t* data, size_t len, EdidInfo& e) {
    static constexpr uint8_t kHdr[8] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00};
    e.modes.clear();
    e.raw.clear();
    e.valid = e.digital = e.hdmi = e.has_range = e.cvt_std = false;
    e.max_clock = e.min_vhz = e.max_vhz = e.min_hkhz = e.max_hkhz = 0;
    e.pcm_rates = 0;
    if (!data || len < 128 || !block_ok(data)) return false;
    for (uint32_t i = 0; i < 8; ++i)
        if (data[i] != kHdr[i]) return false;
    if (data[18] != 1) return false;
    if (e.raw.resize(len)) {
        for (size_t i = 0; i < len; ++i) e.raw[i] = data[i];
    }
    e.revision = data[19];
    e.digital = (data[20] & 0x80) != 0;
    // drm standard_timing_level(): EDID 1.4 with continuous frequency support generates CVT timings.
    e.cvt_std = e.revision >= 4 && (data[24] & 0x01);

    const bool first_preferred = e.revision >= 4 || (data[24] & 0x02);
    for (uint32_t i = 0; i < 4; ++i) {
        const uint8_t* p = data + 54 + i * 18;
        if (p[0] || p[1]) {
            ModeTiming m;
            if (parse_dtd(p, m)) {
                m.preferred = i == 0 && first_preferred && !(m.flags & kModeInterlace);
                add_mode(e, m);
            }
        } else {
            parse_descriptor(e, p);
        }
    }

    // Extension blocks: CEA-861 detailed timings and the HDMI vendor block.
    const size_t blocks = len / 128;
    for (size_t b = 1; b < blocks && b <= data[126]; ++b) {
        const uint8_t* p = data + b * 128;
        if (block_ok(p) && p[0] == 0x02) parse_cea(e, p);
    }

    const uint32_t est = data[35] | data[36] << 8 | (data[37] & 0x80u) << 9;
    for (uint32_t i = 0; i < sizeof(kEstModes) / sizeof(kEstModes[0]); ++i)
        if (est & (1u << i)) add_mode(e, from_row(kEstModes[i]));
    for (uint32_t i = 0; i < 8; ++i) add_std(e, data[38 + i * 2], data[39 + i * 2]);

    e.valid = !e.modes.failed();
    return e.valid;
}

bool mode_in_range(const EdidInfo& e, const ModeTiming& m) {
    if (!e.has_range || !m.htotal) return true;
    if (e.max_clock && m.clock > e.max_clock) return false;
    const uint32_t hkhz = (m.clock * 1000u / m.htotal + 500u) / 1000u, vhz = mode_refresh(m);
    return hkhz >= e.min_hkhz && hkhz <= e.max_hkhz && vhz >= e.min_vhz && vhz <= e.max_vhz;
}

bool mode_pick(const EdidInfo* e, uint32_t w, uint32_t h, uint32_t max_clock, ModeTiming& out) {
    const bool have = e && e->valid;
    auto usable = [&](const ModeTiming& m) {
        return m.hdisplay == w && m.vdisplay == h && m.clock >= kMinClock && m.clock <= max_clock &&
               !(m.flags & kModeInterlace) && (!have || mode_in_range(*e, m));
    };
    if (have) {
        int best = -1;
        uint32_t best_score = ~0u;
        for (size_t i = 0; i < e->modes.size(); ++i) {
            const ModeTiming& m = e->modes[i];
            if (!usable(m)) continue;
            const uint32_t r = mode_refresh(m);
            const uint32_t score = m.preferred ? 0 : 1 + (r > 60 ? r - 60 : 60 - r) * 2 + (r < 60);
            if (score < best_score) best = static_cast<int>(i), best_score = score;
        }
        if (best >= 0) {
            out = e->modes[static_cast<size_t>(best)];
            return true;
        }
        if (!e->has_range) return false;
    }
    const bool rb_ok = have && e->digital;
    ModeTiming m;
    if (mode_dmt(w, h, 60, false, m) && usable(m)) return out = m, true;
    if (rb_ok && mode_dmt(w, h, 60, true, m) && usable(m)) return out = m, true;
    if (mode_cvt(w, h, 60, false, m) && usable(m)) return out = m, true;
    if (rb_ok && mode_cvt(w, h, 60, true, m) && usable(m)) return out = m, true;
    return false;
}

bool mode_preferred(const EdidInfo& e, uint32_t max_clock, ModeTiming& out) {
    if (!e.valid) return false;
    int best = -1;
    for (size_t i = 0; i < e.modes.size(); ++i) {
        const ModeTiming& m = e.modes[i];
        if (m.clock < kMinClock || m.clock > max_clock || !mode_in_range(e, m)) continue;
        if (m.preferred) {
            best = static_cast<int>(i);
            break;
        }
        const ModeTiming* b = best < 0 ? nullptr : &e.modes[static_cast<size_t>(best)];
        const uint32_t area = uint32_t{m.hdisplay} * m.vdisplay, barea = b ? uint32_t{b->hdisplay} * b->vdisplay : 0;
        if (!b || area > barea || (area == barea && mode_refresh(m) == 60 && mode_refresh(*b) != 60)) best = static_cast<int>(i);
    }
    if (best < 0) return false;
    out = e.modes[static_cast<size_t>(best)];
    return true;
}

uint8_t mode_cea_vic(const ModeTiming& m, uint8_t* aspect) {
    for (const Cea& c : kCea) {
        if (m.hdisplay != c.hd || m.hsync_start != c.hss || m.hsync_end != c.hse || m.htotal != c.ht) continue;
        if (m.vdisplay != c.vd || m.vsync_start != c.vss || m.vsync_end != c.vse || m.vtotal != c.vt) continue;
        // 0.5% covers the 1000/1001 variants of each format
        const uint32_t d = m.clock > c.clock ? m.clock - c.clock : c.clock - m.clock;
        if (d * 200 > c.clock || (m.flags & kModeInterlace)) continue;
        if (aspect) *aspect = c.aspect;
        return c.vic;
    }
    if (aspect) *aspect = 0;
    return 0;
}

} // namespace fb::modes
