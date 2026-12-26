// NVIDIA Tesla/Fermi EVO display: core/cursor channels, supervisor handling, modesetting, flips, cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The NV50 display family from G80 to GF100 (GT214 class) per nouveau nvkm/engine/disp/{nv50,g84,g94,gt200,
// gt215,mcp77,mcp89}.c; methods follow dispnv50/{core507d,core827d,head507d,head827d,sor507d,dac507d,
// curs507a}.c. Class differences come from DispClass. Supervisor interrupts are polled.

#include "drivers/nv-common/disp.h"
#include "drivers/nv-common/ddc.h"
#include "drivers/nv-common/init.h"
#include "drivers/nv-common/pll.h"
#include "abi/syscall.h"
#include "core/mem.h"

namespace fb::nv {

//                           name     core    827d   sors sor_state  dma_part  hdmi_khz sor_war
constinit const DispClass kDispNv50 = {"nv50", 0x507d, false, 2, 0x610b70, 1u << 16, 165000, false};
constinit const DispClass kDispG84 = {"g84", 0x827d, true, 2, 0x610b70, 1u << 16, 165000, false};
constinit const DispClass kDispG94 = {"g94", 0x887d, true, 4, 0x610794, 1u << 16, 165000, true};
constinit const DispClass kDispGt200 = {"gt200", 0x837d, true, 2, 0x610b70, 1u << 16, 165000, false};
constinit const DispClass kDispMcp77 = {"mcp77", 0x887d, true, 4, 0x610794, 1u << 16, 165000, false};
constinit const DispClass kDispGt215 = {"gt215", 0x857d, true, 4, 0x610794, 1u << 16, 165000, false};
constinit const DispClass kDispMcp89 = {"mcp89", 0x857d, true, 4, 0x610794, 1u << 16, 165000, false};
constinit const DispClass kDispGf100 = {"gf100", 0x857d, true, 4, 0x610794, 2u << 16, 225000, false};

bool evo_raster(const ModeTiming& m, EvoRaster& r) {
    if (!m.clock || (m.flags & modes::kModeInterlace) || m.hsync_start < m.hdisplay || m.vsync_start < m.vdisplay ||
        m.vtotal < m.vdisplay + 3 || m.hsync_end <= m.hsync_start || m.vsync_end <= m.vsync_start ||
        m.htotal < m.hsync_end || m.vtotal < m.vsync_end)
        return false;
    r = EvoRaster{};
    r.clock = m.clock;
    r.h_active = m.htotal;
    r.h_synce = m.hsync_end - m.hsync_start - 1u;
    r.h_blanke = m.htotal - m.hsync_start - 1u;
    r.h_blanks = r.h_blanke + m.hdisplay;
    r.v_active = m.vtotal;
    r.v_synce = m.vsync_end - m.vsync_start - 1u;
    r.v_blanke = m.vtotal - m.vsync_start - 1u;
    r.v_blanks = r.v_blanke + m.vdisplay;
    r.blankus = static_cast<uint32_t>(
        (static_cast<uint64_t>(r.v_active - m.vdisplay - 2u) * r.h_active * 1000u) / m.clock);
    r.v_blank2e = 0;
    r.v_blank2s = 1;
    return true;
}

namespace {

using modes::kModeNHSync;
using modes::kModeNVSync;
using modes::kModePHSync;
using modes::kModePVSync;

// EVO channel control and user areas (nv50_disp_core_init / nv50_disp_pioc_init).
constexpr uint32_t kChanCtrl = 0x610200, kChanPush = 0x610204, kUser = 0x640000;
constexpr uint32_t kChidCore = 0, kChidCurs = 7; // cursor PIO channel is 7 + head
constexpr uint32_t kHandleSync = 0xf0000000, kHandleVram = 0xf0000001, kHandleVramBl = 0xf0000002;
constexpr uint32_t kKindGeneric8bx2 = 0x70; // block-linear colour, not bank swizzled
constexpr uint32_t kPushBytes = 0x1000, kSyncBytes = 0x1000, kInstBytes = 0x10000, kRamhtBytes = 0x1000;
constexpr uint32_t kRamhtBits = 9;
constexpr uint64_t kTimeout = 2000 * kMsec;

// Core channel methods (cl507d.h / cl827d.h); kCtxDmaLut and kCtxDmaCursor exist from 827d on.
constexpr uint32_t kUpdate = 0x080, kNotifierCtl = 0x084, kCtxDmaNotifier = 0x088, kGetCaps = 0x08c;
constexpr uint32_t dac_ctrl(uint32_t i) { return 0x400 + i * 0x80; }
constexpr uint32_t dac_pol(uint32_t i) { return 0x404 + i * 0x80; }
constexpr uint32_t sor_ctrl(uint32_t i) { return 0x600 + i * 0x40; }
constexpr uint32_t hm(uint32_t head, uint32_t m) { return m + head * 0x400; }
constexpr uint32_t kPixelClock = 0x804, kHeadControl = 0x808, kOverscan = 0x810, kRasterSize = 0x814;
constexpr uint32_t kSyncEnd = 0x818, kBlankEnd = 0x81c, kBlankStart = 0x820, kVertBlank2 = 0x824;
constexpr uint32_t kVertBlankDmi = 0x828, kDefaultBase = 0x82c, kLutLo = 0x840, kCtxDmaLut = 0x85c;
constexpr uint32_t kOffset = 0x860, kSize = 0x868, kStorage = 0x86c, kParams = 0x870, kCtxDmaIso = 0x874;
constexpr uint32_t kCursorCtl = 0x880, kCursorOffset = 0x884, kCtxDmaCursor = 0x89c, kDither = 0x8a0;
constexpr uint32_t kScaler = 0x8a4, kProcamp = 0x8a8, kPointIn = 0x8c0, kSizeIn = 0x8c8, kSizeOut = 0x8d8;
constexpr uint32_t kSizeOutMin = 0x8dc, kBaseUsage = 0x900, kOvlyUsage = 0x904;

constexpr uint32_t kNotifyEnable = 0x80000000; // MODE_WRITE, OFFSET 0, NOTIFY_ENABLE
constexpr uint32_t kCursorOn = 0x85000000;     // ENABLE | A8R8G8B8 | W64_H64 | ALPHA_BLEND
constexpr uint32_t kCursorOff = 0x05000000;
constexpr uint32_t kFormatA8R8G8B8 = 0xcf << 8;
constexpr uint32_t kProtoTmdsA = 1, kProtoTmdsB = 2, kProtoDualTmds = 5;

// Assembly (+0) / armed (+4) state mirrors.
constexpr uint32_t head_mirror(uint32_t head, uint32_t reg, bool arm) { return reg + head * 0x540 + (arm ? 4 : 0); }

Disp& D(Gpu& d) { return *d.disp; }

// ---- instance memory: RAMHT and context DMA objects ----

void ramht_insert(Gpu& d, uint32_t handle, uint32_t obj_off, uint32_t chid) {
    Disp& s = D(d);
    uint32_t hash = 0;
    for (uint32_t h = handle; h; h >>= kRamhtBits) hash ^= h & ((1u << kRamhtBits) - 1);
    hash ^= chid << (kRamhtBits - 4);
    const uint32_t entries = kRamhtBytes / 8;
    for (uint32_t i = 0; i < entries; ++i) {
        const uint32_t co = (hash + i) % entries;
        const uint64_t at = s.inst.vram + co * 8u;
        if (d.vrd32(at + 4)) continue;
        d.vwr32(at + 0, handle);
        d.vwr32(at + 4, (chid << 28 | chid) | obj_off << 10);
        return;
    }
}

void ctxdma(Gpu& d, uint32_t obj_off, uint64_t start, uint64_t limit, uint32_t kind = 0) {
    const uint64_t at = D(d).inst.vram + obj_off;
    // usernv50.c: KIND (pitch without class arguments), PRIV_US, VRAM target, RDWR; word 5 per class.
    d.vwr32(at + 0x00, (kind << 22) | (1u << 20) | 0x3d | 0x00010000 | 0x00080000);
    d.vwr32(at + 0x04, static_cast<uint32_t>(limit));
    d.vwr32(at + 0x08, static_cast<uint32_t>(start));
    d.vwr32(at + 0x0c, static_cast<uint32_t>(limit >> 32) << 24 | static_cast<uint32_t>(start >> 32));
    d.vwr32(at + 0x10, 0);
    d.vwr32(at + 0x14, D(d).cls->dma_part);
}

// ---- interrupt / supervisor servicing ----

// nv50_dac_state / nv50_sor_state / g94_sor_state
void ior_state(Gpu& d, bool sor, uint32_t id, bool arm, IorState& st) {
    const DispClass& c = *D(d).cls;
    const uint32_t ctrl = d.mmio.rd((sor ? c.sor_state : 0x610b58) + id * 8 + (arm ? 4 : 0));
    st.proto_evo = (ctrl >> 8) & 0xf;
    st.head = ctrl & 3;
    st.link = 0;
    if (sor) {
        switch (st.proto_evo) {
        case 0: st.link = 1; break; // LVDS
        case 1: st.link = 1; break;
        case 2: st.link = 2; break;
        case 5: st.link = 3; break;
        case 8: st.link = c.sor_state == 0x610794 ? 1 : 0; break; // DP
        case 9: st.link = c.sor_state == 0x610794 ? 2 : 0; break;
        default: break;
        }
    }
}

const DcbOutput* outp_at(Disp& s, int8_t idx) {
    return idx >= 0 && static_cast<size_t>(idx) < s.outs.size() ? &s.outs[static_cast<size_t>(idx)] : nullptr;
}

bool ied(Gpu& d, uint32_t head, const DcbOutput& o, OutpEntry& e) {
    const uint32_t l = o.link & 1 ? 1 : o.link & 2 ? 2 : 0; // ffs(link)
    const uint16_t mask = static_cast<uint16_t>((0x100u << head) | l << 6 | o.or_mask);
    return ied_outp_match(D(d).bios, o.hasht, mask, e);
}

void run_script(Gpu& d, uint16_t script, const DcbOutput& o, uint32_t ior, uint32_t link, uint32_t head) {
    Disp& s = D(d);
    InitArgs a{&o, static_cast<int>(ior), static_cast<int>(link), static_cast<int>(head)};
    if (script && !bios_init_run(d, s.bios, script, a)) ++s.errors;
}

// OffInt1/OffInt2 of the output currently attached (nv50_disp_super_ied_off).
void ied_off(Gpu& d, uint32_t head, uint32_t id) {
    Disp& s = D(d);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const bool sor = pass == 1;
        const uint32_t n = sor ? s.cls->sors : kDispDacs;
        for (uint32_t i = 0; i < n; ++i) {
            IorState& arm = sor ? s.sor_arm[i] : s.dac_arm[i];
            if (!(arm.head & (1u << head))) continue;
            OutpEntry e;
            const DcbOutput* o = outp_at(s, arm.outp);
            if (o && ied(d, head, *o, e)) run_script(d, e.script[id], *o, i, arm.link, head);
            return;
        }
    }
}

// OnInt2/OnInt3 for the output being attached (nv50_disp_super_ied_on); returns the OR or -1.
int ied_on(Gpu& d, uint32_t head, uint32_t id, bool& is_sor) {
    Disp& s = D(d);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const bool sor = pass == 1;
        const uint32_t n = sor ? s.cls->sors : kDispDacs;
        for (uint32_t i = 0; i < n; ++i) {
            IorState& asy = sor ? s.sor_asy[i] : s.dac_asy[i];
            if (!(asy.head & (1u << head))) continue;
            is_sor = sor;
            const DcbOutput* o = outp_at(s, asy.outp);
            OutpEntry e;
            OcfgEntry c;
            const uint8_t flags = sor && asy.link == 3 ? 0x01 : 0x00;
            if (o && ied(d, head, *o, e) && ied_ocfg_match(s.bios, e, asy.proto_evo, flags, c)) {
                const uint16_t script = ied_oclk_match(s.bios, c.clkcmp[id], s.head_khz[head]);
                run_script(d, script, *o, i, asy.link, head);
            }
            return static_cast<int>(i);
        }
    }
    return -1;
}

// ---- G94/G96/G98 TMDS workaround (g94_sor_war_2 / war_3) ----

bool war_needed(Gpu& d, uint32_t sor) {
    const uint8_t p = D(d).sor_asy[sor].proto_evo;
    if (p != 1 && p != 2 && p != 5) return false;
    const uint32_t v = d.mmio.rd(0x614300 + sor * 0x800) & 0x00030000;
    return v == 0 || v == 0x00030000;
}

void war_2(Gpu& d, uint32_t sor) {
    const Mmio& m = d.mmio;
    const uint32_t soff = sor * 0x800;
    if (!war_needed(d, sor)) return;
    m.mask(0x00e840, 0x80000000, 0x80000000);
    m.mask(0x614300 + soff, 0x03000000, 0x03000000);
    m.mask(0x61c10c + soff, 0x00000001, 0x00000001);
    m.mask(0x61c00c + soff, 0x0f000000, 0x00000000);
    m.mask(0x61c008 + soff, 0xff000000, 0x14000000);
    delay_us(m, 400);
    m.mask(0x61c008 + soff, 0xff000000, 0x00000000);
    m.mask(0x61c00c + soff, 0x0f000000, 0x01000000);
    if (m.rd(0x61c004 + soff) & 1) m.wr(0x61c040 + soff + (m.rd(0x61c030 + soff) & 0xf) * 4, 0x1f008000);
}

void war_3(Gpu& d, uint32_t sor) {
    const Mmio& m = d.mmio;
    const uint32_t soff = sor * 0x800;
    if (!war_needed(d, sor)) return;
    const uint32_t pwr = m.rd(0x61c004 + soff);
    if (pwr & 1) {
        const uint32_t seq = m.rd(0x61c030 + soff), pd = (seq & 0xf00) >> 8, pu = seq & 0xf;
        m.wr(0x61c040 + soff + pd * 4, 0x1f008000);
        (void)m.wait_eq(0x61c030 + soff, 0x10000000, 0);
        m.mask(0x61c004 + soff, 0x80000001, 0x80000000);
        (void)m.wait_eq(0x61c030 + soff, 0x10000000, 0);
        m.wr(0x61c040 + soff + pd * 4, 0x00002000);
        m.wr(0x61c040 + soff + pu * 4, 0x1f000000);
    }
    m.mask(0x61c10c + soff, 0x00000001, 0);
    m.mask(0x614300 + soff, 0x03000000, 0);
    if (pwr & 1) m.mask(0x61c004 + soff, 0x80000001, 0x80000001);
    // g94_sor_war_update_sppll1(): SPPLL1 off once no SOR clock selects it.
    for (uint32_t i = 0; i < D(d).cls->sors; ++i) {
        const uint32_t clk = m.rd(0x614300 + i * 0x800) & 0x03000000;
        if (clk == 0x02000000 || clk == 0x03000000) return;
    }
    m.mask(0x00e840, 0x80000000, 0);
}

void supervisor(Gpu& d, uint32_t pending) {
    Disp& s = D(d);
    const Mmio& m = d.mmio;
    // The DP link is already trained. Never run the TMDS clock or link scripts for it.
    if (s.dp_control) {
        m.wr(0x610030, 0x80000000);
        return;
    }
    const uint32_t super = m.rd(0x610030);
    if (pending & 0x10) {
        for (uint32_t h = 0; h < kDispHeads; ++h) s.head_khz[h] = m.rd(head_mirror(h, 0x610ad0, false)) & 0x3fffff;
        for (uint32_t i = 0; i < kDispDacs; ++i) {
            ior_state(d, false, i, true, s.dac_arm[i]);
            ior_state(d, false, i, false, s.dac_asy[i]);
        }
        for (uint32_t i = 0; i < s.cls->sors; ++i) {
            ior_state(d, true, i, true, s.sor_arm[i]);
            ior_state(d, true, i, false, s.sor_asy[i]);
        }
        for (uint32_t h = 0; h < kDispHeads; ++h)
            if ((super & (0x20u << h)) && (super & (0x80u << h))) ied_off(d, h, 1);
    } else if (pending & 0x20) {
        for (uint32_t h = 0; h < kDispHeads; ++h)
            if (super & (0x80u << h)) ied_off(d, h, 2);
        for (uint32_t h = 0; h < kDispHeads; ++h)
            if ((super & (0x200u << h)) && s.head_khz[h] &&
                !pll_set(d, s.bios, kPllVpll0 + h, s.head_khz[h]))
                ++s.errors;
        for (uint32_t h = 0; h < kDispHeads; ++h) {
            if (!(super & (0x80u << h))) continue;
            bool sor = false;
            const int ior = ied_on(d, h, 0, sor);
            if (ior < 0) continue;
            m.mask(0x614200 + h * 0x800, 0x0000000f, 0); // RG clock divider: SOR/DAC use 0
            const uint32_t off = static_cast<uint32_t>(ior) * 0x800;
            if (sor) {
                const uint32_t div = s.sor_asy[ior].link == 3;
                m.mask(0x614300 + off, 0x00000707, div << 8 | div);
                if (s.cls->sor_war) war_2(d, static_cast<uint32_t>(ior));
            } else {
                m.mask(0x614280 + off, 0x07070707, 0);
            }
        }
    } else if (pending & 0x40) {
        for (uint32_t h = 0; h < kDispHeads; ++h) {
            bool sor = false;
            if (!(super & (0x80u << h))) continue;
            const int ior = ied_on(d, h, 1, sor);
            if (ior >= 0 && sor && s.cls->sor_war) war_3(d, static_cast<uint32_t>(ior));
        }
    }
    m.wr(0x610030, 0x80000000);
}

void service(Gpu& d) {
    Disp& s = D(d);
    const Mmio& m = d.mmio;
    uint32_t intr0 = m.rd(0x610020);
    while (intr0 & 0x001f0000) {
        const uint32_t chid = static_cast<uint32_t>(__builtin_ctz(intr0 & 0x001f0000)) - 16;
        s.last_error = m.rd(0x610080 + chid * 8);
        ++s.errors;
        m.wr(0x610020, 0x00010000u << chid);
        m.wr(0x610080 + chid * 8, 0x90000000);
        intr0 &= ~(0x00010000u << chid);
    }
    const uint32_t intr1 = m.rd(0x610024);
    if (intr1 & 0x70) {
        m.wr(0x610024, intr1 & 0x70);
        supervisor(d, intr1 & 0x70);
    }
}

// ---- core channel push buffer (nv50_dmac_kick / _wind / _wait) ----

uint32_t get_ptr(Gpu& d) { return (d.mmio.rd(kUser + kChidCore * 0x1000 + 4) >> 2) & 0x3ff; }

void put_ptr(Gpu& d, uint32_t dw) {
    Disp& s = D(d);
    // EVO fetches from VRAM behind BAR1 writes: flush before moving PUT.
    d.bar_flush();
    d.mmio.wr(kUser + kChidCore * 0x1000, dw << 2);
    s.put = dw;
}

template <class C> bool poll(Gpu& d, C&& done, uint64_t timeout = kTimeout) {
    const uint64_t end = d.mmio.ns() + timeout;
    for (;;) {
        service(d);
        if (done()) return true;
        if (d.mmio.ns() > end) return false;
    }
}

bool kick(Gpu& d) {
    Disp& s = D(d);
    const uint32_t n = static_cast<uint32_t>(s.batch.size());
    if (s.batch.failed()) {
        s.batch.reset();
        return false;
    }
    if (!n) return true;
    if (n > s.max) return false;
    if (s.cur + n >= s.max) {
        if (get_ptr(d) == 0 && !poll(d, [&] { return get_ptr(d) != 0; })) return false;
        d.vwr32(s.push.vram + s.cur * 4u, evo_jump(0));
        s.cur = 0;
        put_ptr(d, 0);
    }
    auto free = [&] {
        const uint32_t get = get_ptr(d);
        return get > s.cur ? get - s.cur - 5 : s.max - s.cur;
    };
    if (!poll(d, [&] { const uint32_t f = free(); return f >= n && f <= s.max; })) return false;
    for (uint32_t i = 0; i < n; ++i) d.vwr32(s.push.vram + (s.cur + i) * 4u, s.batch[i]);
    s.cur += n;
    s.batch.clear();
    put_ptr(d, s.cur);
    return true;
}

void mthd(Gpu& d, uint32_t m, uint32_t v) {
    Disp& s = D(d);
    s.batch.push(evo_mthd_hdr(m, 1));
    s.batch.push(v);
}

bool sync_wait(Gpu& d, uint32_t word) {
    return poll(d, [&] { return d.vrd32(D(d).sync.vram + word * 4u) & 1u; });
}

// UPDATE, optionally bracketed by the completion notifier (core507d_update / ntfy_wait_done).
bool update(Gpu& d, bool wait, bool queue = false) {
    const bool notify = wait || queue;
    if (notify) {
        d.vwr32(D(d).sync.vram, 0);
        mthd(d, kNotifierCtl, kNotifyEnable);
    }
    mthd(d, kUpdate, 0);
    if (notify) mthd(d, kNotifierCtl, 0);
    return kick(d) && (!wait || sync_wait(d, 0));
}

// ---- channel bring-up ----

bool core_init(Gpu& d) {
    Disp& s = D(d);
    const Mmio& m = d.mmio;
    if ((m.rd(kChanCtrl) & 0x009f0000) == 0x00020000) m.mask(kChanCtrl, 0x00800000, 0x00800000);
    if ((m.rd(kChanCtrl) & 0x003f0000) == 0x00030000) m.mask(kChanCtrl, 0x00600000, 0x00600000);
    m.wr(kChanPush, static_cast<uint32_t>(s.push.vram >> 8) | 1u); // VRAM target
    m.wr(0x610208, 0x00010000);
    m.wr(0x61020c, 0x00000000);
    m.mask(kChanCtrl, 0x00000010, 0x00000010);
    m.wr(kUser, 0);
    m.wr(kChanCtrl, 0x01000013);
    if (!m.wait_eq(kChanCtrl, 0x80000000, 0)) return false;
    s.cur = s.put = 0;
    s.evo = true;
    mthd(d, kCtxDmaNotifier, kHandleSync);
    if (!kick(d)) return false;
    // GET_CAPABILITIES doubles as the first notifier round trip (core507d_caps_init).
    d.vwr32(s.sync.vram + 4, 0);
    mthd(d, kNotifierCtl, kNotifyEnable);
    mthd(d, kGetCaps, 0);
    mthd(d, kNotifierCtl, 0);
    return kick(d) && sync_wait(d, 1);
}

void core_fini(Gpu& d) {
    const Mmio& m = d.mmio;
    m.mask(kChanCtrl, 0x00000010, 0);
    m.mask(kChanCtrl, 0x00000003, 0);
    (void)m.wait_eq(kChanCtrl, 0x001e0000, 0);
    D(d).evo = false;
}

bool curs_init(Gpu& d) {
    const Mmio& m = d.mmio;
    const uint32_t ctrl = kChanCtrl + (kChidCurs + D(d).head) * 0x10;
    m.wr(ctrl, 0x00002000);
    if (!m.wait_eq(ctrl, 0x00030000, 0)) return false;
    m.wr(ctrl, 0x00000001);
    return D(d).curs_chan = m.wait_eq(ctrl, 0x00030000, 0x00010000);
}

// nv50_disp_init: capability mirrors, VBIOS hand-over, instance pointer, interrupt enables.
bool disp_hw_init(Gpu& d) {
    Disp& s = D(d);
    const Mmio& m = d.mmio;
    m.wr(0x610184, m.rd(0x614004));
    for (uint32_t h = 0; h < kDispHeads; ++h)
        for (uint32_t r = 0; r < 4; ++r) m.wr(0x610190 + h * 0x10 + r * 4, m.rd(0x616100 + h * 0x800 + r * 4));
    for (uint32_t i = 0; i < kDispDacs; ++i) m.wr(0x6101d0 + i * 4, m.rd(0x61a000 + i * 0x800));
    for (uint32_t i = 0; i < s.cls->sors; ++i) m.wr(0x6101e0 + i * 4, m.rd(0x61c000 + i * 0x800));
    for (uint32_t i = 0; i < 3; ++i) m.wr(0x6101f0 + i * 4, m.rd(0x61e000 + i * 0x800));
    if (m.rd(0x610024) & 0x00000100) {
        m.wr(0x610024, 0x00000100);
        m.mask(0x6194e8, 0x00000001, 0);
        if (!m.wait_eq(0x6194e8, 0x00000002, 0)) return false;
    }
    m.wr(0x610010, static_cast<uint32_t>(s.inst.vram >> 8) | 9);
    m.wr(0x61002c, 0x00000370);
    m.wr(0x610028, 0x00000000);

    // A firmware-trained DP link must keep its existing power state.
    if (s.dp_control) return true;

    // nvkm_disp_init(): every OR's normal (attached) power state fully on.
    for (uint32_t i = 0; i < kDispDacs; ++i) {
        if (!(s.dac_mask & (1u << i))) continue;
        const uint32_t r = 0x61a004 + i * 0x800;
        (void)m.wait_eq(r, 0x80000000, 0);
        m.mask(r, 0xc0000055, 0x80000000);
        (void)m.wait_eq(r, 0x80000000, 0);
    }
    for (uint32_t i = 0; i < s.cls->sors; ++i) {
        if (!(s.sor_mask & (1u << i))) continue;
        const uint32_t r = 0x61c004 + i * 0x800;
        (void)m.wait_eq(r, 0x80000000, 0);
        m.mask(r, 0x80000001, 0x80000001);
        (void)m.wait_eq(r, 0x80000000, 0);
        (void)m.wait_eq(0x61c030 + i * 0x800, 0x10000000, 0);
    }
    return true;
}

// ---- output selection ----

bool outp_ior(const Disp& s, const DcbOutput& o, bool& sor, uint32_t& id, uint8_t& proto) {
    if (o.location != 0 || !o.or_mask) return false;
    id = static_cast<uint32_t>(__builtin_ctz(o.or_mask));
    switch (o.type) {
    case kDcbAnalog: sor = false, proto = 0; return id < kDispDacs;
    case kDcbTmds: sor = true, proto = 1; return id < s.cls->sors;
    case kDcbLvds: sor = true, proto = 0; return id < s.cls->sors;
    case kDcbDp: sor = true, proto = 8; return id < s.cls->sors;
    default: return false;
    }
}

// nvkm_outp_init(): which DCB outputs the VBIOS left attached to a head.
int find_lit_output(Gpu& d) {
    Disp& s = D(d);
    int best = -1;
    for (size_t i = 0; i < s.outs.size(); ++i) {
        const DcbOutput& o = s.outs[i];
        bool sor = false;
        uint32_t id = 0;
        uint8_t proto = 0;
        if (!outp_ior(s, o, sor, id, proto)) continue;
        IorState& arm = sor ? s.sor_arm[id] : s.dac_arm[id];
        ior_state(d, sor, id, true, arm);
        uint8_t p = 0xff;
        if (!sor) p = arm.proto_evo == 0 ? 0 : 0xff;
        else if (arm.proto_evo == 0) p = 0;
        else if (arm.proto_evo == 1 || arm.proto_evo == 2 || arm.proto_evo == 5) p = 1;
        else if (arm.proto_evo == 8 || arm.proto_evo == 9) p = 8;
        if (o.type == kDcbDp && (!arm.link || (o.link && !(o.link & arm.link)))) continue;
        if (!arm.head || p != proto) continue;
        arm.outp = static_cast<int8_t>(i);
        if (best < 0) best = static_cast<int>(i);
    }
    return best;
}

bool read_edid(Gpu& d, const DcbOutput& o) {
    Disp& s = D(d);
    CcbEntry ccb;
    gpu::Vec<uint8_t> raw;
    s.edid = modes::EdidInfo{};
    return ccb_entry(s.bios, o.i2c_index, ccb) && ddc_read_edid(d, ccb, raw) &&
           modes::edid_parse(raw.data(), raw.size(), s.edid) && s.edid.valid;
}

// Cold start: the first DCB TMDS/CRT output whose DDC returns an EDID, on its lowest allowed head.
bool pick_cold_output(Gpu& d) {
    Disp& s = D(d);
    for (size_t i = 0; i < s.outs.size(); ++i) {
        const DcbOutput& o = s.outs[i];
        bool sor = false;
        uint32_t id = 0;
        uint8_t proto = 0;
        if ((o.type != kDcbTmds && o.type != kDcbAnalog) || !outp_ior(s, o, sor, id, proto)) continue;
        if (!(o.heads & ((1u << kDispHeads) - 1)) || !read_edid(d, o) || s.edid.modes.empty()) continue;
        s.outp = static_cast<int>(i);
        s.head = static_cast<uint32_t>(__builtin_ctz(o.heads));
        return true;
    }
    s.edid = modes::EdidInfo{};
    return false;
}

// Keeps the lit output (s.outp) and its armed head when its monitor answers; false leaves the choice to
// pick_cold_output.
bool keep_lit_output(Gpu& d) {
    Disp& s = D(d);
    if (s.outp < 0) return false;
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    bool sor = false;
    uint32_t id = 0;
    uint8_t proto = 0;
    if ((o.type != kDcbTmds && o.type != kDcbAnalog) || !outp_ior(s, o, sor, id, proto)) return false;
    const uint8_t heads = sor ? s.sor_arm[id].head : s.dac_arm[id].head;
    if (!heads || !read_edid(d, o) || s.edid.modes.empty()) {
        s.edid = modes::EdidInfo{};
        return false;
    }
    s.head = static_cast<uint32_t>(__builtin_ctz(heads));
    return s.head < kDispHeads;
}

uint32_t max_clock(Disp& s) {
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    if (o.type == kDcbAnalog) return o.crt_maxfreq ? o.crt_maxfreq : 350000;
    if (s.edid.valid && s.edid.hdmi) return s.cls->hdmi_khz;
    return o.duallink ? 330000 : 165000;
}

// Boot raster rebuilt from the armed head state mirrors (inverse of evo_raster()).
bool boot_timing(Gpu& d, ModeTiming& t) {
    Disp& s = D(d);
    const Mmio& m = d.mmio;
    const uint32_t h = s.head;
    const uint32_t be = m.rd(head_mirror(h, 0x610ae8, true)), bs = m.rd(head_mirror(h, 0x610af0, true));
    const uint32_t tot = m.rd(head_mirror(h, 0x610af8, true)), se = m.rd(head_mirror(h, 0x610b00, true));
    const uint32_t hbe = be & 0xffff, vbe = be >> 16, hbs = bs & 0xffff, vbs = bs >> 16;
    const uint32_t ht = tot & 0xffff, vt = tot >> 16;
    if (hbs <= hbe || vbs <= vbe || ht <= hbe + 1 || vt <= vbe + 1) return false;
    t = ModeTiming{};
    t.clock = m.rd(head_mirror(h, 0x610ad0, true)) & 0x3fffff;
    t.hdisplay = static_cast<uint16_t>(hbs - hbe), t.vdisplay = static_cast<uint16_t>(vbs - vbe);
    t.htotal = static_cast<uint16_t>(ht), t.vtotal = static_cast<uint16_t>(vt);
    t.hsync_start = static_cast<uint16_t>(ht - hbe - 1), t.vsync_start = static_cast<uint16_t>(vt - vbe - 1);
    t.hsync_end = static_cast<uint16_t>(t.hsync_start + (se & 0xffff) + 1);
    t.vsync_end = static_cast<uint16_t>(t.vsync_start + (se >> 16) + 1);
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    const uint32_t id = static_cast<uint32_t>(__builtin_ctz(o.or_mask));
    const uint32_t pol =
        o.type == kDcbAnalog ? m.rd(0x610bdc + id * 8 + 4) : m.rd(s.cls->sor_state + id * 8 + 4) >> 12;
    t.flags = (pol & 1 ? kModeNHSync : kModePHSync) | (pol & 2 ? kModeNVSync : kModePVSync);
    return t.clock != 0;
}

// Keep the firmware's DP transport (lanes, clock, transfer units and panel
// power). Only adopt a live, unambiguous route and its exact armed raster.
bool keep_dp(Gpu& d) {
    Disp& s = D(d);
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    bool sor = false;
    uint32_t id = 0;
    uint8_t proto = 0;
    if (o.type != kDcbDp || !outp_ior(s, o, sor, id, proto)) return false;
    const IorState& arm = s.sor_arm[id];
    if (!arm.head || (arm.head & (arm.head - 1)) || !(o.heads & arm.head)) return false;
    s.head = static_cast<uint32_t>(__builtin_ctz(arm.head));
    ModeTiming t{};
    EvoRaster r;
    if (!boot_timing(d, t) || !evo_raster(t, r) || !t.hdisplay || !t.vdisplay) return false;
    d.log("display: firmware DP width ", t.hdisplay, " height ", t.vdisplay);
    s.mode = t;
    s.surf = d.scanout_vram;
    s.pitch = 0; // the firmware surface may be scaled or tiled, not a known linear fallback
    s.dp_control = d.mmio.rd(s.cls->sor_state + id * 8 + 4);
    return true;
}

// ---- head programming ----

void push_cursor(Gpu& d, bool on) {
    Disp& s = D(d);
    const uint32_t h = s.head;
    // 507d takes the cursor image through the ISO context DMA.
    if (on) {
        mthd(d, hm(h, kCursorCtl), kCursorOn);
        mthd(d, hm(h, kCursorOffset), static_cast<uint32_t>((s.curs.vram + s.curs_idx * kCursorSize) >> 8));
        if (s.cls->m827d) mthd(d, hm(h, kCtxDmaCursor), kHandleVram);
    } else {
        mthd(d, hm(h, kCursorCtl), kCursorOff);
        if (s.cls->m827d) mthd(d, hm(h, kCtxDmaCursor), 0);
    }
}

bool program(Gpu& d, const ModeTiming& t, uint64_t surf, uint32_t pitch) {
    Disp& s = D(d);
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    EvoRaster r;
    if (!evo_raster(t, r) || (pitch & 0xff) || (pitch >> 8) > 0x3ff || (surf & 0xff)) return false;
    bool sor = false;
    uint32_t id = 0;
    uint8_t proto = 0;
    if (!outp_ior(s, o, sor, id, proto)) return false;
    const uint32_t h = s.head, nh = (t.flags & kModeNHSync) ? 1 : 0, nv = (t.flags & kModeNVSync) ? 1 : 0;

    // The armed SOR can be live while the assembly register is empty. Submit
    // the entire firmware route, including DP protocol, sync polarity and depth.
    if (s.dp_control) {
        mthd(d, sor_ctrl(id), s.dp_control);
    } else {
        // Software OR routing for the supervisor scripts (nvkm_outp_acquire / route).
        IorState& asy = sor ? s.sor_asy[id] : s.dac_asy[id];
        IorState& arm = sor ? s.sor_arm[id] : s.dac_arm[id];
        asy.outp = arm.outp = static_cast<int8_t>(s.outp);

        if (sor) {
            uint32_t p = kProtoTmdsB;
            if (o.link & 1) p = t.clock >= 165000 && o.duallink && !s.edid.hdmi ? kProtoDualTmds : kProtoTmdsA;
            mthd(d, sor_ctrl(id), (1u << h) | p << 8 | nh << 12 | nv << 13);
        } else {
            mthd(d, dac_ctrl(id), 1u << h);
            mthd(d, dac_pol(id), nh | nv << 1);
        }
    }

    const uint32_t wh = t.hdisplay | static_cast<uint32_t>(t.vdisplay) << 16;
    mthd(d, hm(h, kScaler), 0);
    mthd(d, hm(h, kSizeIn), wh);
    mthd(d, hm(h, kSizeOut), wh);
    mthd(d, hm(h, kSizeOutMin), wh);
    mthd(d, hm(h, kPixelClock), r.clock | 2u << 22);
    mthd(d, hm(h, kHeadControl), 0);
    mthd(d, hm(h, kOverscan), 0);
    mthd(d, hm(h, kRasterSize), r.h_active | r.v_active << 16);
    mthd(d, hm(h, kSyncEnd), r.h_synce | r.v_synce << 16);
    mthd(d, hm(h, kBlankEnd), r.h_blanke | r.v_blanke << 16);
    mthd(d, hm(h, kBlankStart), r.h_blanks | r.v_blanks << 16);
    mthd(d, hm(h, kVertBlank2), r.v_blank2s | r.v_blank2e << 16);
    mthd(d, hm(h, kVertBlankDmi), r.blankus & 0xfff);
    mthd(d, hm(h, kDefaultBase), 0);
    mthd(d, hm(h, kOffset), static_cast<uint32_t>(surf >> 8));
    mthd(d, hm(h, kSize), wh);
    mthd(d, hm(h, kStorage), (pitch >> 8) << 8 | 1u << 20); // pitch layout, one GOB
    mthd(d, hm(h, kParams), kFormatA8R8G8B8); // 507d KIND_PITCH/PART_STRIDE_256 and 827d X1_AA/LINEAR are 0
    mthd(d, hm(h, kCtxDmaIso), kHandleVram);
    mthd(d, hm(h, kPointIn), 0);
    mthd(d, hm(h, kBaseUsage), 0);       // base channel unused: the core surface is scanned out
    mthd(d, hm(h, kOvlyUsage), 1u << 8); // BPP_16, not usable
    if (!s.dp_control) mthd(d, hm(h, kDither), 0); // preserve DP dithering
    mthd(d, hm(h, kProcamp), 1024u << 8);
    mthd(d, hm(h, kLutLo), 0);
    if (s.cls->m827d) mthd(d, hm(h, kCtxDmaLut), 0);
    push_cursor(d, s.curs_on); // full head state on every modeset, as nv50_head_atomic_check() does
    const uint32_t errors = s.errors;
    if (!update(d, true)) return false;
    if (s.dp_control) {
        const uint64_t armed = uint64_t{d.mmio.rd(head_mirror(s.head, 0x610a84, true))} << 8;
        d.log("display: DP armed surface ", armed, " channel error ", s.last_error);
        if (armed != surf || s.errors != errors) return false;
    }
    s.mode = t;
    s.surf = surf;
    s.pitch = pitch;
    s.blocks = 0;
    s.fb_w = t.hdisplay;
    s.fb_h = t.vdisplay;
    return true;
}

void clear_fb(Gpu& d, uint32_t pitch, uint32_t h) {
    volatile uint32_t* p = d.base.pixels;
    const size_t n = static_cast<size_t>(pitch) / 4 * h;
    for (size_t i = 0; i < n; ++i) p[i] = 0;
}

bool cursor_pos(Gpu& d) {
    Disp& s = D(d);
    if (!s.curs_chan) return false;
    const Mmio& m = d.mmio;
    const uint32_t user = kUser + (kChidCurs + s.head) * 0x1000;
    if (!m.wait(100 * kMsec, [&] { return (m.rd(user + 0x08) & 0x3f) >= 4; })) return false;
    const uint32_t x = static_cast<uint32_t>(s.curs_x - static_cast<int32_t>(s.hot_x)) & 0xffff;
    const uint32_t y = static_cast<uint32_t>(s.curs_y - static_cast<int32_t>(s.hot_y)) & 0xffff;
    m.wr(user + 0x84, x | y << 16);
    m.wr(user + 0x80, 0); // UPDATE, not interlocked with core
    return true;
}

// ---- FbDev hooks ----

Gpu& dev(FbDev* self) { return *reinterpret_cast<Gpu*>(self); }

bool evo_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t bpp) {
    return bpp == 32 && disp_set_mode(dev(self), w, h);
}

bool evo_set_scanout(FbDev* self, uint32_t off, bool vsync) {
    Gpu& d = dev(self);
    if (uint64_t{off} + d.base.fb_bytes > d.base.vram_bytes) return false;
    return disp_flip(d, d.scanout_vram + off, 0, vsync);
}

bool evo_cursor_set(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y) {
    Gpu& d = dev(self);
    Disp& s = D(d);
    service(d);
    if (!s.evo) return false;
    const uint32_t next = s.curs_idx ^ 1;
    const uint64_t at = s.curs.vram + next * kCursorSize;
    for (uint32_t i = 0; i < 64 * 64; ++i) d.vwr32(at + i * 4u, argb ? argb[i] : 0);
    s.curs_idx = next;
    s.hot_x = hot_x & 63, s.hot_y = hot_y & 63;
    if (s.curs_on) {
        push_cursor(d, true);
        if (!update(d, false)) return false;
    }
    return cursor_pos(d);
}

bool evo_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    Gpu& d = dev(self);
    Disp& s = D(d);
    service(d);
    if (!s.evo) return false;
    s.curs_x = x, s.curs_y = y;
    const bool ok = cursor_pos(d);
    if (visible != s.curs_on) {
        s.curs_on = visible;
        push_cursor(d, visible);
        if (!update(d, false)) return false;
    }
    return ok;
}

bool alloc_objects(Gpu& d) {
    Disp& s = D(d);
    s.inst = d.alloc(d.gpu_heap, kInstBytes, kInstBytes);
    s.push = d.alloc(d.cpu_heap, kPushBytes, 0x1000);
    s.sync = d.alloc(d.cpu_heap, kSyncBytes, 0x1000);
    s.curs = d.alloc(d.cpu_heap, 2 * kCursorSize, 0x1000);
    if (!s.inst || !s.push || !s.sync || !s.curs) return false;
    d.vfill(s.inst);
    d.vfill(s.push);
    d.vfill(s.sync);
    d.vfill(s.curs);
    s.max = kPushBytes / 4 - 1 - 12; // the last 12 dwords are unusable before GV100
    ctxdma(d, kRamhtBytes + 0x00, s.sync.vram, s.sync.vram + kSyncBytes - 1);
    ctxdma(d, kRamhtBytes + 0x20, 0, d.vram_size - 1);
    ramht_insert(d, kHandleSync, kRamhtBytes + 0x00, kChidCore);
    ramht_insert(d, kHandleVram, kRamhtBytes + 0x20, kChidCore);
    // G84+ display reads block-linear images through a context DMA of their kind (nouveau wndw.c ctxdma).
    if (s.cls->m827d) {
        ctxdma(d, kRamhtBytes + 0x40, 0, d.vram_size - 1, kKindGeneric8bx2);
        ramht_insert(d, kHandleVramBl, kRamhtBytes + 0x40, kChidCore);
    }
    return true;
}

} // namespace

// Core channel mirrors of HEAD_SET_OFFSET (0x610a84) and HEAD_SET_STORAGE (0x610b20), +4 armed, after
// nouveau g84.c g84_disp_core_mthd_head, which g94/gt215 (GF100) use as well
void disp_scanout_status(Gpu& d, gpu::Vec<char>& out, bool (*copy)(Gpu& g, uint64_t surf, uint64_t& key, uint32_t& pitch)) {
    if (!d.disp || !D(d).evo) return;
    const uint32_t h = D(d).head;
    const uint64_t surf = uint64_t{d.mmio.rd(head_mirror(h, 0x610a84, true))} << 8;
    const uint32_t storage = d.mmio.rd(head_mirror(h, 0x610b20, true));
    const bool linear = storage & 1u << 20;
    uint64_t key = surf;
    uint32_t pitch = storage & 0xfff00;
    char buf[80];
    size_t n = 0;
    if (!linear && !(copy && copy(d, surf, key, pitch))) {
        n = usr::append_str(buf, n, " scanout_blocklinear=");
        n = usr::append_uint(buf, n, surf);
    } else {
        n = usr::append_str(buf, n, " scanout=");
        n = key >= d.scanout_vram ? usr::append_uint(buf, n, key - d.scanout_vram) : usr::append_str(buf, n, "below");
        n = usr::append_str(buf, n, ":");
        n = usr::append_uint(buf, n, pitch);
        if (!linear) n = usr::append_str(buf, n, " scanout_copy=1");
    }
    (void)out.append(buf, n);
}

bool disp_pending(Gpu& d) {
    if (!D(d).flip_pending) return false;
    service(d);
    return !(d.vrd32(D(d).sync.vram) & 1u);
}

static bool finish_update(Gpu& d) {
    if (!D(d).flip_pending) return true;
    if (!sync_wait(d, 0)) return false;
    D(d).flip_pending = false;
    return true;
}

bool disp_flip(Gpu& d, uint64_t surf, uint32_t blocks, bool vsync, bool queue) {
    Disp& s = D(d);
    service(d);
    if (!s.evo || (surf & 0xff) || (blocks && (!s.cls->m827d || blocks > 0x3ff))) return false;
    if (queue ? s.flip_pending : !finish_update(d)) return false;
    if (surf == s.surf && blocks == s.blocks && !vsync) return true;
    const uint32_t h = s.head;
    mthd(d, hm(h, kOffset), static_cast<uint32_t>(surf >> 8));
    if (blocks != s.blocks) {
        // HEAD_SET_STORAGE: PITCH in GOBs and BLOCKLINEAR, one GOB high; HEAD_SET_PARAMS KIND
        mthd(d, hm(h, kStorage), blocks ? blocks << 8 : (s.pitch >> 8) << 8 | 1u << 20);
        mthd(d, hm(h, kParams), kFormatA8R8G8B8 | (blocks ? kKindGeneric8bx2 << 16 : 0));
        mthd(d, hm(h, kCtxDmaIso), blocks ? kHandleVramBl : kHandleVram);
        push_cursor(d, s.curs_on); // a new ISO context DMA needs the cursor state again (head507d.c)
    }
    // GT218 still scans the previous surface until EVO latches UPDATE. With only two
    // buffers, returning at submission lets the next draw overwrite that live surface.
    // Wait for the latch on buffer changes even when the client requested an async flip.
    const bool retire = d.chipset == 0xa8 && (surf != s.surf || blocks != s.blocks);
    if (!update(d, vsync || (retire && !queue), queue)) return false;
    s.flip_pending = queue;
    s.surf = surf;
    s.blocks = blocks;
    return true;
}

bool disp_set_mode(Gpu& d, uint32_t w, uint32_t h) {
    Disp& s = D(d);
    service(d);
    if (!s.evo || s.outp < 0 || !finish_update(d)) return false;
    ModeTiming t;
    if (s.dp_control) {
        if (w != s.mode.hdisplay || h != s.mode.vdisplay) return false;
        t = s.mode;
    } else if (!modes::mode_pick(s.edid.valid ? &s.edid : nullptr, w, h, max_clock(s), t)) {
        // Without a listed timing only the current raster may be reprogrammed.
        if (w != s.mode.hdisplay || h != s.mode.vdisplay) return false;
        t = s.mode;
    }
    const uint32_t pitch = ((w + 63u) & ~63u) * 4u;
    const size_t bytes = static_cast<size_t>(pitch) * h;
    if (bytes > d.base.vram_bytes) return false;

    const ModeTiming old = s.mode;
    const uint64_t old_surf = s.blocks ? d.scanout_vram : s.surf; // the fail-safe restores a pitch surface
    const uint32_t old_pitch = s.pitch;
    const bool same_layout = pitch == d.base.pitch && old_surf == d.scanout_vram;
    if (!same_layout) clear_fb(d, pitch, h);
    if (!program(d, t, d.scanout_vram, pitch)) {
        // Fail safe: put the previous configuration back.
        if (old.clock && old_pitch) (void)program(d, old, old_surf, old_pitch);
        return false;
    }
    FbDev& b = d.base;
    b.width = w;
    b.height = h;
    b.pitch = pitch;
    b.fb_bytes = bytes;
    if (s.curs_on) (void)cursor_pos(d);
    return true;
}

bool disp_init(Gpu& d, const DispClass& cls) {
    if (!d.disp) d.disp = gpu::make<Disp>();
    if (!d.disp) return false;
    Disp& s = *d.disp;
    const Mmio& m = d.mmio;
    s.cls = &cls;
    auto fail = [&](const char* why) {
        const char* parts[] = {"ok ", d.ops ? d.ops->name : "nv", ", boot fb: ", why};
        size_t n = 0;
        for (const char* p : parts)
            for (; *p && n + 1 < sizeof(s.status_buf); ++p) s.status_buf[n++] = *p;
        s.status_buf[n] = 0;
        s.status = s.status_buf;
        s.why = why;
        return false;
    };

    if (s.bios.data.empty() && !bios_shadow(d, s.bios)) return fail("VBIOS shadow failed");
    if (s.outs.empty() && (!dcb_parse(s.bios, s.outs) || s.outs.empty())) return fail("no DCB 4.x table");
    s.dac_mask = (m.rd(0x614004) & 0x00700000) >> 20;
    s.sor_mask = (m.rd(0x614004) & (cls.sors == 2 ? 0x03000000u : 0x0f000000u)) >> 24;

    s.outp = find_lit_output(d);
    const bool cold = !d.base.width;
    ModeTiming boot;
    s.dp_control = 0;
    // A trained DP panel can be live even on a text-mode boot. Try it before
    // searching for a TMDS/CRT monitor, which needs a readable EDID.
    if (s.outp >= 0) (void)keep_dp(d);
    if (!s.dp_control && cold) {
        if (!keep_lit_output(d) && !pick_cold_output(d)) return fail("no TMDS/CRT output with a monitor EDID");
        s.mode = ModeTiming{};
        s.surf = d.scanout_vram;
        s.pitch = 0;
    } else if (!s.dp_control) {
        if (s.outp < 0) return fail("no active VBIOS output");
        const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
        if (o.type != kDcbTmds && o.type != kDcbAnalog) return fail("active output is not TMDS/CRT");
        bool sor = false;
        uint32_t id = 0;
        uint8_t proto = 0;
        (void)outp_ior(s, o, sor, id, proto);
        const uint8_t heads = sor ? s.sor_arm[id].head : s.dac_arm[id].head;
        s.head = static_cast<uint32_t>(__builtin_ctz(heads));
        if (s.head >= kDispHeads) return fail("bad head");
        (void)read_edid(d, o);

        // A VBIOS VESA mode leaves no matching EVO core state: use a standard timing for the framebuffer size.
        if (!boot_timing(d, boot) || boot.hdisplay != d.base.width || boot.vdisplay != d.base.height) {
            d.log("display: no EVO raster for the boot framebuffer, mirrors show width ", boot.hdisplay, " height ",
                  boot.vdisplay);
            if (!modes::mode_pick(s.edid.valid ? &s.edid : nullptr, d.base.width, d.base.height, max_clock(s), boot))
                return fail("no timing for the boot framebuffer size");
        }
        s.mode = boot;
        s.surf = d.scanout_vram;
        s.pitch = d.base.pitch;
    }

    if (!alloc_objects(d)) return fail("VRAM allocation failed");
    if (!disp_hw_init(d)) return fail("VBIOS hand-over timed out");
    if (!core_init(d)) {
        core_fini(d);
        return fail("core channel init failed");
    }
    (void)curs_init(d);

    if (s.dp_control) {
        if (disp_set_mode(d, s.mode.hdisplay, s.mode.vdisplay)) return true;
        d.log("display: DP scanout failed, errors ", s.errors, " last method ", s.last_error);
        core_fini(d);
        return fail("DP surface takeover failed");
    }

    // Take over with the EDID preferred mode when it fits, otherwise re-program the boot raster.
    for (size_t i = 0; i < s.edid.modes.size(); ++i) {
        const ModeTiming& p = s.edid.modes[i];
        if (p.preferred && disp_set_mode(d, p.hdisplay, p.vdisplay)) return true;
    }
    if (cold) {
        for (size_t i = 0; i < s.edid.modes.size(); ++i)
            if (disp_set_mode(d, s.edid.modes[i].hdisplay, s.edid.modes[i].vdisplay)) return true;
        core_fini(d);
        return fail("no EDID mode could be set");
    }
    if (disp_set_mode(d, boot.hdisplay, boot.vdisplay)) return true;
    if (program(d, boot, s.surf, s.pitch)) return true;
    return fail("takeover modeset failed");
}

const char* disp_status(const Gpu& d) { return d.disp ? d.disp->status : "display: out of memory"; }

void disp_hook(Gpu& d) {
    if (!d.disp || !d.disp->evo) return;
    FbDev& b = d.base;
    b.hw_set_mode = evo_set_mode;
    b.hw_set_scanout = evo_set_scanout;
    if (d.disp->dp_control) {
        // Without EDID the server would otherwise advertise generic VESA modes.
        b.hw_get_modes = [](FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
            const ModeTiming& t = D(dev(self)).mode;
            abi::DrmModeInfo m{};
            m.width = t.hdisplay, m.height = t.vdisplay;
            m.refresh_hz = modes::mode_refresh(t), m.clock_khz = t.clock;
            m.hsync_start = t.hsync_start, m.hsync_end = t.hsync_end, m.htotal = t.htotal;
            m.vsync_start = t.vsync_start, m.vsync_end = t.vsync_end, m.vtotal = t.vtotal;
            m.flags = abi::kDrmModeFlagPreferred |
                      (t.flags & kModeNHSync ? abi::kDrmModeFlagNHSync : abi::kDrmModeFlagPHSync) |
                      (t.flags & kModeNVSync ? abi::kDrmModeFlagNVSync : abi::kDrmModeFlagPVSync);
            (void)out.push(m);
        };
    }
    if (d.disp->edid.valid && !d.disp->edid.raw.empty()) {
        b.edid_data = d.disp->edid.raw.data();
        b.edid_len  = d.disp->edid.raw.size();
    }
    if (d.disp->curs_chan) {
        b.hw_cursor = true;
        b.hw_cursor_set = evo_cursor_set;
        b.hw_cursor_move = evo_cursor_move;
    }
}

} // namespace fb::nv
