// NVIDIA GF119+ EVO display: core/cursor channels, supervisor, TMDS/CRT/DP modesetting, flips and cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods and fields per NVIDIA's cl917d.h/cl927d.h/cl917a.h (open-gpu-doc classes/display), the core notifier
// per CORE_NOTIFIER_3 there, underflow reporting per open-gpu-doc gk104-disable-underflow-reporting. Interrupt and
// state registers per envytools rnndb/display/g80_pdisplay.xml where it has them; channel bring-up, supervisor
// sequence, context DMAs and state mirrors follow nouveau nvkm/engine/disp/{gf119,nv50}.c, dma/usergf119.c and
// dispnv50/{head907d,head917d,core507d}.c. The supervisor is polled.

#include "drivers/nv-common/disp_gf119.h"
#include "drivers/nv-common/ddc.h"
#include "drivers/nv-common/init.h"
#include "drivers/nv-common/pll.h"
#include "drivers/common/edid.h"
#include "abi/syscall.h"
#include "core/mem.h"

namespace fb::nv {

//                                     name     core    BL kind  HDMI kHz
constinit const DispGf119Class kDispGk104 = {"gk104", 0x917d, 0xfe, 297000};
constinit const DispGf119Class kDispGk110 = {"gk110", 0x927d, 0xfe, 297000};
constinit const DispGf119Class kDispGm107 = {"gm107", 0x947d, 0xfe, 297000};
constinit const DispGf119Class kDispGm200 = {"gm200", 0x957d, 0xfe, 594000};
constinit const DispGf119Class kDispGp100 = {"gp100", 0x977d, 0xfe, 594000};
constinit const DispGf119Class kDispGp102 = {"gp102", 0x987d, 0xfe, 594000};

bool gf119_dp_detect(Gpu& g, const DcbOutput& o);
bool gf119_dp_train(Gpu& g, uint32_t sor, uint32_t khz);
void gf119_dp_disable(Gpu& g, const DcbOutput& o, uint32_t sor, uint8_t link);
void gf119_dp_super_2_2(Gpu& g, uint32_t head, uint32_t sor);
uint32_t gf119_dp_max_khz(const Gpu& g);

namespace {

using modes::kModeNHSync;
using modes::kModeNVSync;
using modes::kModePHSync;
using modes::kModePVSync;

// Channel control 0x610490 + ctrl * 0x10, user areas 0x640000 + user * 0x1000; core 0, cursors 13 + head.
constexpr uint32_t kChanCtrl = 0x610490, kChanPush = 0x610494, kUser = 0x640000;
constexpr uint32_t kChidCore = 0, kChidCurs = 13;
// Method state mirrors: armed at 0x640000 + method, assembly at 0x660000 + method.
constexpr uint32_t kArm = 0x640000, kAsy = 0x660000;
constexpr uint32_t kHandleSync = 0xf0000000, kHandleVram = 0xf0000001, kHandleScan = 0xf0000002,
                   kHandleScanBl = 0xf0000003;
constexpr uint32_t kPushBytes = 0x1000, kSyncBytes = 0x1000, kInstBytes = 0x10000, kRamhtBytes = 0x1000;
constexpr uint32_t kRamhtBits = 9;
constexpr uint32_t kMaxDacs = 4, kMaxSors = 8, kMaxHeads = 4; // 0x612004 masks and the method layout
constexpr uint64_t kTimeout = 2000 * kMsec;

// Core channel methods (cl917d.h).
constexpr uint32_t kUpdate = 0x080, kNotifierCtl = 0x084, kCtxDmaNotifier = 0x088, kGetCaps = 0x08c;
constexpr uint32_t dac_ctrl(uint32_t i) { return 0x180 + i * 0x20; }
constexpr uint32_t sor_ctrl(uint32_t i) { return 0x200 + i * 0x20; }
constexpr uint32_t hm(uint32_t head, uint32_t m) { return m + head * 0x300; }
constexpr uint32_t kOutRes = 0x404, kHeadCtrl = 0x408, kOverscan = 0x410, kRasterSize = 0x414, kSyncEnd = 0x418;
constexpr uint32_t kBlankEnd = 0x41c, kBlankStart = 0x420, kVertBlank2 = 0x424, kDefaultBase = 0x42c;
constexpr uint32_t kOlutLo = 0x448, kPclk = 0x450, kPclkCfg = 0x454, kPclkMax = 0x458, kCtxDmaLut = 0x45c;
constexpr uint32_t kOffset = 0x460, kSize = 0x468, kStorage = 0x46c, kParams = 0x470, kCtxDmaIso = 0x474;
constexpr uint32_t kCursorCtl = 0x480, kCursorOffset = 0x484, kCtxDmaCursor = 0x48c, kScaler = 0x494;
constexpr uint32_t kProcamp = 0x498, kDither = 0x4a0, kPointIn = 0x4b0, kSizeIn = 0x4b8, kSizeOut = 0x4c0;
constexpr uint32_t kSizeOutMin = 0x4c4, kSizeOutMax = 0x4c8, kBaseUsage = 0x4d0, kOvlyUsage = 0x4d4;

constexpr uint32_t kNotifyEnable = 0x80000000;                 // NOTIFY_ENABLE, MODE_WRITE, OFFSET 0
constexpr uint32_t kCursorOn = 0x80000000 | 1u << 24 | 1u << 26; // ENABLE, A8R8G8B8, W64_H64, ALPHA_BLEND
constexpr uint32_t kCursorOff = 1u << 24 | 1u << 26;
constexpr uint32_t kFormatA8R8G8B8 = 0xcf << 8;
constexpr uint32_t kStoragePitch = 1u << 24; // MEMORY_LAYOUT_PITCH
constexpr uint32_t kClkCustom = 2u << 20;    // PIXEL_CLOCK_CONFIGURATION_MODE_CLK_CUSTOM
constexpr uint32_t kDepth24 = 5;             // CONTROL_OUTPUT_RESOURCE_PIXEL_DEPTH_BPP_24_444
// nouveau head907d_or(): lock pins INTERNAL_SCAN_LOCK_0/INTERNAL_FLIP_LOCK_0 with NO_LOCK, stereo pin per head.
constexpr uint32_t head_control(uint32_t h) { return 0x18u << 10 | 0x18u << 15 | 0x1eu << 20 | (0x18u + h) << 25; }
constexpr uint32_t kProtoTmdsA = 1, kProtoTmdsB = 2, kProtoDualTmds = 5, kProtoDpA = 8, kProtoDpB = 9;

DispGf119& D(Gpu& d) { return *d.disp_gf119; }

// ---- instance memory: RAMHT and context DMA objects ----

// nvkm_ramht_insert() with gf119_disp_dmac_bind(): context = chid << 27 | object offset << 9 | 1.
void ramht_insert(Gpu& d, uint32_t handle, uint32_t obj_off, uint32_t chid) {
    DispGf119& s = D(d);
    uint32_t hash = 0;
    for (uint32_t h = handle; h; h >>= kRamhtBits) hash ^= h & ((1u << kRamhtBits) - 1);
    hash ^= chid << (kRamhtBits - 4);
    const uint32_t entries = kRamhtBytes / 8;
    for (uint32_t i = 0; i < entries; ++i) {
        const uint64_t at = s.inst.vram + ((hash + i) % entries) * 8u;
        if (d.vrd32(at + 4)) continue;
        d.vwr32(at + 0, handle);
        d.vwr32(at + 4, chid << 27 | obj_off << 9 | 1u);
        return;
    }
}

// gf119_dmaobj_bind(): KIND 27:20, PAGE 6 (0 big, 1 small), VRAM target; start and limit in 256 byte units.
void ctxdma(Gpu& d, uint32_t obj_off, uint64_t start, uint64_t limit, uint32_t kind, bool small_page) {
    const uint64_t at = D(d).inst.vram + obj_off;
    d.vwr32(at + 0x00, kind << 20 | (small_page ? 1u : 0u) << 6 | 0x9);
    d.vwr32(at + 0x04, static_cast<uint32_t>(start >> 8));
    d.vwr32(at + 0x08, static_cast<uint32_t>(limit >> 8));
    d.vwr32(at + 0x0c, 0);
    d.vwr32(at + 0x10, 0);
    d.vwr32(at + 0x14, 0);
}

// ---- state mirrors ----

void ior_state(Gpu& d, bool sor, uint32_t id, bool arm, Gf119Ior& st) {
    const uint32_t ctrl = d.mmio.rd((arm ? kArm : kAsy) + (sor ? sor_ctrl(id) : dac_ctrl(id)));
    st.proto_evo = (ctrl >> 8) & 0xf;
    st.head = ctrl & 0xf;
    st.link = 0;
    if (!sor) return;
    switch (st.proto_evo) {
    case 0: // LVDS
    case kProtoTmdsA:
    case kProtoDpA: st.link = 1; break;
    case kProtoTmdsB:
    case kProtoDpB: st.link = 2; break;
    case kProtoDualTmds: st.link = 3; break;
    default: break;
    }
}

void head_state(Gpu& d, uint32_t h, Gf119Head& st) {
    const Mmio& m = d.mmio;
    const uint32_t o = kAsy + h * 0x300;
    const uint32_t size = m.rd(o + kRasterSize), be = m.rd(o + kBlankEnd), bs = m.rd(o + kBlankStart);
    st.htotal = size & 0xffff, st.vtotal = static_cast<uint16_t>(size >> 16);
    st.hblanke = be & 0xffff, st.vblanke = static_cast<uint16_t>(be >> 16);
    st.hblanks = bs & 0xffff, st.vblanks = static_cast<uint16_t>(bs >> 16);
    st.hz = m.rd(o + kPclk) & 0x7fffffff;
    switch ((m.rd(o + kOutRes) >> 6) & 0xf) {
    case 6: st.depth = 30; break;
    case kDepth24: st.depth = 24; break;
    default: st.depth = 18; break; // BPP_18_444 and DEFAULT (nouveau gf119_head_state)
    }
}

void read_iors(Gpu& d, bool asy) {
    DispGf119& s = D(d);
    for (uint32_t i = 0; i < s.dac_arm.size(); ++i) {
        if (!(s.dac_mask & (1u << i))) continue;
        ior_state(d, false, i, true, s.dac_arm[i]);
        if (asy) ior_state(d, false, i, false, s.dac_asy[i]);
    }
    for (uint32_t i = 0; i < s.sor_arm.size(); ++i) {
        if (!(s.sor_mask & (1u << i))) continue;
        ior_state(d, true, i, true, s.sor_arm[i]);
        if (asy) ior_state(d, true, i, false, s.sor_asy[i]);
    }
}

const DcbOutput* outp_at(DispGf119& s, int8_t idx) {
    return idx >= 0 && static_cast<size_t>(idx) < s.outs.size() ? &s.outs[static_cast<size_t>(idx)] : nullptr;
}

// ---- supervisor (gf119_disp_super, nv50_disp_super_*) ----

bool ied(Gpu& d, uint32_t head, uint32_t ior, const DcbOutput& o, OutpEntry& e) {
    const uint32_t l = o.link & 1 ? 1 : o.link & 2 ? 2 : 0; // ffs(link)
    const uint16_t mask = static_cast<uint16_t>((0x100u << head) | l << 6 | (1u << ior));
    return ied_outp_match(D(d).bios, o.hasht, mask, e);
}

void run_script(Gpu& d, uint16_t script, const DcbOutput& o, uint32_t ior, uint32_t link, uint32_t head) {
    InitArgs a{&o, static_cast<int>(ior), static_cast<int>(link), static_cast<int>(head)};
    if (script && !bios_init_run(d, D(d).bios, script, a)) ++D(d).errors;
}

// OffInt1/OffInt2 of the OR armed on the head.
void ied_off(Gpu& d, uint32_t head, uint32_t id) {
    DispGf119& s = D(d);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        gpu::Vec<Gf119Ior>& arms = pass ? s.sor_arm : s.dac_arm;
        for (uint32_t i = 0; i < arms.size(); ++i) {
            if (!(arms[i].head & (1u << head))) continue;
            OutpEntry e;
            const DcbOutput* o = outp_at(s, arms[i].outp);
            if (o && ied(d, head, i, *o, e)) run_script(d, e.script[id], *o, i, arms[i].link, head);
            return;
        }
    }
}

// The OR being attached to the head: index, or -1.
int ior_asy(DispGf119& s, uint32_t head, bool& sor) {
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const gpu::Vec<Gf119Ior>& asys = pass ? s.sor_asy : s.dac_asy;
        for (uint32_t i = 0; i < asys.size(); ++i) {
            if (!(asys[i].head & (1u << head))) continue;
            sor = pass == 1;
            return static_cast<int>(i);
        }
    }
    return -1;
}

// OnInt2/OnInt3 for the clock of the head (nv50_disp_super_ied_on).
void ied_on(Gpu& d, uint32_t head, uint32_t ior, bool sor, uint32_t id) {
    DispGf119& s = D(d);
    const Gf119Ior& asy = sor ? s.sor_asy[ior] : s.dac_asy[ior];
    const DcbOutput* o = outp_at(s, asy.outp);
    OutpEntry e;
    OcfgEntry c;
    const uint8_t flags = sor && asy.link == 3 ? 0x01 : 0x00;
    if (o && ied(d, head, ior, *o, e) && ied_ocfg_match(s.bios, e, asy.proto_evo, flags, c))
        run_script(d, ied_oclk_match(s.bios, c.clkcmp[id], s.head_asy[head].hz / 1000), *o, ior, asy.link, head);
}

// nv50_disp_super_2_2: OnInt2, RG clock divider, DP symbols and watermark, OR clock (gf119_sor/dac_clock).
void super_2_2(Gpu& d, uint32_t h) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    bool sor = false;
    const int ior = ior_asy(s, h, sor);
    if (ior < 0) return;
    const uint32_t id = static_cast<uint32_t>(ior), off = id * 0x800;
    ied_on(d, h, id, sor, 0);
    m.mask(0x612200 + h * 0x800, 0x0000000f, 0); // RG clock divider: SOR/DAC use 0
    if (!sor) {
        m.mask(0x612280 + off, 0x07070707, 0);
        return;
    }
    const Gf119Ior& asy = s.sor_asy[id];
    if (asy.proto_evo == kProtoDpA || asy.proto_evo == kProtoDpB) gf119_dp_super_2_2(d, h, id);
    if (asy.proto_evo == kProtoTmdsA || asy.proto_evo == kProtoTmdsB || asy.proto_evo == kProtoDualTmds)
        m.mask(0x612300 + off, 0x007c0000, 0x0au << 18); // TMDS link speed below 340 MHz
    const uint32_t div = asy.link == 3;
    m.mask(0x612300 + off, 0x00000707, div << 8 | div);
}

void supervisor(Gpu& d, uint32_t pending) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    ++s.supers;
    gpu::Vec<uint32_t> mask;
    for (uint32_t h = 0; h < s.head_asy.size(); ++h)
        if (!mask.push(s.head_mask & (1u << h) ? m.rd(0x6101d4 + h * 0x800) : 0)) ++s.errors;
    const uint32_t heads = static_cast<uint32_t>(mask.size());
    if (pending & 1) {
        for (uint32_t h = 0; h < heads; ++h)
            if (s.head_mask & (1u << h)) head_state(d, h, s.head_asy[h]);
        read_iors(d, true);
        for (uint32_t h = 0; h < heads; ++h)
            if (mask[h] & 0x00001000) ied_off(d, h, 1);
    } else if (pending & 2) {
        for (uint32_t h = 0; h < heads; ++h)
            if (mask[h] & 0x00001000) ied_off(d, h, 2);
        for (uint32_t h = 0; h < heads; ++h) {
            const uint32_t khz = s.head_asy[h].hz / 1000;
            if ((mask[h] & 0x00010000) && khz && !pll_set(d, s.bios, kPllVpll0 + h, khz)) ++s.errors;
        }
        for (uint32_t h = 0; h < heads; ++h)
            if (mask[h] & 0x00001000) super_2_2(d, h);
    } else if (pending & 4) {
        for (uint32_t h = 0; h < heads; ++h) {
            bool sor = false;
            const int ior = (mask[h] & 0x00001000) ? ior_asy(s, h, sor) : -1;
            if (ior >= 0) ied_on(d, h, static_cast<uint32_t>(ior), sor, 1);
        }
    }
    for (uint32_t h = 0; h < heads; ++h)
        if (s.head_mask & (1u << h)) m.wr(0x6101d4 + h * 0x800, 0);
    m.wr(0x6101d0, 0x80000000);
}

// gf119_disp_intr: channel events, channel errors, supervisor requests and head interrupts.
void service(Gpu& d) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    const uint32_t intr = m.rd(0x610088);
    if (intr & 0x00000001) m.wr(0x61008c, m.rd(0x61008c));
    if (intr & 0x00000002) {
        const uint32_t stat = m.rd(0x61009c);
        if (stat) {
            const uint32_t chid = static_cast<uint32_t>(__builtin_ctz(stat));
            s.last_error = m.rd(0x6101f0 + chid * 12);
            ++s.errors;
            m.wr(0x61009c, 1u << chid);
            m.wr(0x6101f0 + chid * 12, 0x90000000);
        }
    }
    if (intr & 0x00100000) {
        const uint32_t stat = m.rd(0x6100ac);
        if (stat & 7) {
            m.wr(0x6100ac, stat & 7);
            supervisor(d, stat & 7);
        }
        if (stat & ~7u) m.wr(0x6100ac, stat & ~7u);
    }
    for (uint32_t h = 0; h < kMaxHeads; ++h) {
        if (!(intr & (0x01000000u << h))) continue;
        m.mask(0x6100bc + h * 0x800, 0, 0);
        (void)m.rd(0x6100c0 + h * 0x800);
    }
}

// ---- core channel push buffer (nv50_dmac kick / wind / wait) ----

uint32_t get_ptr(Gpu& d) { return (d.mmio.rd(kUser + kChidCore * 0x1000 + 4) >> 2) & 0x3ff; }

void put_ptr(Gpu& d, uint32_t dw) {
    d.bar_flush(); // EVO fetches from VRAM behind BAR1 writes
    d.mmio.wr(kUser + kChidCore * 0x1000, dw << 2);
    D(d).put = dw;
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
    DispGf119& s = D(d);
    const uint32_t n = static_cast<uint32_t>(s.batch.size());
    if (s.batch.failed()) {
        s.batch.reset();
        return false;
    }
    if (!n) return true;
    if (n > s.max) {
        s.batch.clear();
        return false;
    }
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
    DispGf119& s = D(d);
    (void)s.batch.push(evo_mthd_hdr(m, 1));
    (void)s.batch.push(v);
}

bool sync_wait(Gpu& d, uint32_t word) {
    return poll(d, [&] { return d.vrd32(D(d).sync.vram + word * 4u) & 1u; });
}

// UPDATE, optionally bracketed by the completion notifier (core507d_update / ntfy_wait_done).
bool update(Gpu& d, bool wait) {
    if (wait) {
        d.vwr32(D(d).sync.vram, 0);
        mthd(d, kNotifierCtl, kNotifyEnable);
    }
    mthd(d, kUpdate, 0);
    if (wait) mthd(d, kNotifierCtl, 0);
    return kick(d) && (!wait || sync_wait(d, 0));
}

// ---- channel bring-up ----

void core_fini(Gpu& d) {
    const Mmio& m = d.mmio;
    m.mask(kChanCtrl, 0x00000010, 0);
    m.mask(kChanCtrl, 0x00000003, 0);
    (void)m.wait_eq(kChanCtrl, 0x001e0000, 0);
    D(d).evo = false;
}

// gf119_disp_core_init, then SET_CONTEXT_DMA_NOTIFIER and GET_CAPABILITIES (core907d_caps_init).
bool core_init(Gpu& d) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    if (m.rd(kChanCtrl) & 0x00000013) core_fini(d); // left active by an earlier instance
    m.wr(kChanPush, static_cast<uint32_t>(s.push.vram >> 8) | 1u); // VRAM target
    m.wr(kChanPush + 4, 0x00010000);
    m.wr(kChanPush + 8, 0x00000001);
    m.mask(kChanCtrl, 0x00000010, 0x00000010);
    m.wr(kUser, 0);
    m.wr(kChanCtrl, 0x01000013);
    if (!m.wait_eq(kChanCtrl, 0x80000000, 0)) return false;
    m.mask(0x6100a0, 1u << kChidCore, 1u << kChidCore); // channel error reporting (gf119_disp_chan_intr)
    s.cur = s.put = 0;
    s.evo = true;
    mthd(d, kCtxDmaNotifier, kHandleSync);
    if (!kick(d)) return false;
    d.vwr32(s.sync.vram + 4 * 4, 0); // CORE_NOTIFIER_3_CAPABILITIES_4
    mthd(d, kNotifierCtl, kNotifyEnable);
    mthd(d, kGetCaps, 0);
    mthd(d, kNotifierCtl, 0);
    return kick(d) && sync_wait(d, 4);
}

// gf119_disp_pioc_init / _fini for the cursor channel of the head.
bool curs_init(Gpu& d) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    const uint32_t chid = kChidCurs + s.head, ctrl = kChanCtrl + chid * 0x10;
    if (m.rd(ctrl) & 1) {
        m.mask(ctrl, 0x00000001, 0);
        if (!m.wait_eq(ctrl, 0x00030000, 0)) return false;
    }
    m.wr(ctrl, 0x00000001);
    s.curs_chan = m.wait_eq(ctrl, 0x00030000, 0x00010000);
    if (s.curs_chan) m.mask(0x6100a0, 1u << chid, 1u << chid);
    return s.curs_chan;
}

// gf119_disp_init: capability mirrors, VBIOS hand-over, instance pointer, interrupt enables; then every OR's
// normal power state fully on (nvkm_disp_init, nv50_dac_power / nv50_sor_power).
bool disp_hw_init(Gpu& d) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    for (uint32_t h = 0; h < kMaxHeads; ++h) {
        if (!(s.head_mask & (1u << h))) continue;
        for (uint32_t r = 0; r < 3; ++r) m.wr(0x6101b4 + h * 0x800 + r * 4, m.rd(0x616104 + h * 0x800 + r * 4));
    }
    for (uint32_t i = 0; i < kMaxDacs; ++i)
        if (s.dac_mask & (1u << i)) m.wr(0x6101c0 + i * 0x800, m.rd(0x61a000 + i * 0x800));
    // 0x6301c4 as nouveau writes it; possibly meant to be 0x6101c4 (open question)
    for (uint32_t i = 0; i < kMaxSors; ++i)
        if (s.sor_mask & (1u << i)) m.wr(0x6301c4 + i * 0x800, m.rd(0x61c000 + i * 0x800));
    if (m.rd(0x6100ac) & 0x00000100) {
        m.wr(0x6100ac, 0x00000100);
        m.mask(0x6194e8, 0x00000001, 0);
        if (!m.wait_eq(0x6194e8, 0x00000002, 0)) return false;
    }
    m.wr(0x610010, static_cast<uint32_t>(s.inst.vram >> 8) | 9);
    m.wr(0x610090, 0x00000000);
    m.wr(0x6100a0, 0x00000000);
    m.wr(0x6100b0, 0x00000307);
    // NV_PDISP_RG_UNDERFLOW(i): ENABLE off, UNDERFLOWED cleared (write 1), MODE REPEAT
    for (uint32_t h = 0; h < kMaxHeads; ++h)
        if (s.head_mask & (1u << h)) m.mask(0x616308 + h * 0x800, 0x00000111, 0x00000010);

    for (uint32_t i = 0; i < kMaxDacs; ++i) {
        if (!(s.dac_mask & (1u << i))) continue;
        const uint32_t r = 0x61a004 + i * 0x800;
        (void)m.wait_eq(r, 0x80000000, 0);
        m.mask(r, 0xc0000055, 0x80000000);
        (void)m.wait_eq(r, 0x80000000, 0);
    }
    for (uint32_t i = 0; i < kMaxSors; ++i) {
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

bool is_dp(const DcbOutput& o) { return o.type == kDcbDp; }

bool outp_ior(const DispGf119& s, const DcbOutput& o, bool& sor, uint32_t& id) {
    if (o.location != 0 || !o.or_mask) return false;
    id = static_cast<uint32_t>(__builtin_ctz(o.or_mask));
    switch (o.type) {
    case kDcbAnalog: sor = false; return s.dac_mask & (1u << id);
    case kDcbTmds:
    case kDcbDp: sor = true; return s.sor_mask & (1u << id);
    default: return false; // LVDS and TV are not handled
    }
}

Gf119Ior& arm_of(DispGf119& s, bool sor, uint32_t id) { return sor ? s.sor_arm[id] : s.dac_arm[id]; }

// nvkm_outp_init(): which DCB outputs the VBIOS left attached to a head.
int find_lit_output(Gpu& d) {
    DispGf119& s = D(d);
    int best = -1;
    for (size_t i = 0; i < s.outs.size(); ++i) {
        const DcbOutput& o = s.outs[i];
        bool sor = false;
        uint32_t id = 0;
        if (!outp_ior(s, o, sor, id)) continue;
        Gf119Ior& arm = arm_of(s, sor, id);
        ior_state(d, sor, id, true, arm);
        const uint8_t p = arm.proto_evo;
        const bool match = !sor ? p == 0
                           : is_dp(o) ? p == kProtoDpA || p == kProtoDpB
                                      : p == kProtoTmdsA || p == kProtoTmdsB || p == kProtoDualTmds;
        if (!arm.head || !match) continue;
        arm.outp = static_cast<int8_t>(i);
        if (best < 0) best = static_cast<int>(i);
    }
    return best;
}

bool read_edid(Gpu& d, const DcbOutput& o) {
    DispGf119& s = D(d);
    gpu::Vec<uint8_t> raw;
    s.edid = modes::EdidInfo{};
    bool ok = false;
    if (is_dp(o)) {
        ok = gf119_dp_detect(d, o) && edid_read_all(s.dp.aux.ad, raw);
    } else {
        CcbEntry ccb;
        ok = ccb_entry(s.bios, o.i2c_index, ccb) && ddc_read_edid(d, ccb, raw);
    }
    return ok && modes::edid_parse(raw.data(), raw.size(), s.edid) && s.edid.valid;
}

// Cold start: the first DCB TMDS/CRT/DP output whose sink returns an EDID, on its lowest allowed head.
bool pick_cold_output(Gpu& d) {
    DispGf119& s = D(d);
    for (size_t i = 0; i < s.outs.size(); ++i) {
        const DcbOutput& o = s.outs[i];
        bool sor = false;
        uint32_t id = 0;
        if (!outp_ior(s, o, sor, id) || !(o.heads & s.head_mask)) continue;
        if (!read_edid(d, o) || s.edid.modes.empty()) continue;
        s.outp = static_cast<int>(i);
        s.head = static_cast<uint32_t>(__builtin_ctz(o.heads & s.head_mask));
        return true;
    }
    s.edid = modes::EdidInfo{};
    return false;
}

// Keeps the lit output and its armed head when its sink answers.
bool keep_lit_output(Gpu& d) {
    DispGf119& s = D(d);
    if (s.outp < 0) return false;
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    bool sor = false;
    uint32_t id = 0;
    if (!outp_ior(s, o, sor, id)) return false;
    const uint8_t heads = arm_of(s, sor, id).head & s.head_mask;
    if (!heads || !read_edid(d, o) || s.edid.modes.empty()) {
        s.edid = modes::EdidInfo{};
        return false;
    }
    s.head = static_cast<uint32_t>(__builtin_ctz(heads));
    return true;
}

uint32_t max_clock(Gpu& d) {
    DispGf119& s = D(d);
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    if (o.type == kDcbAnalog) return o.crt_maxfreq ? o.crt_maxfreq : 350000;
    if (is_dp(o)) return gf119_dp_max_khz(d);
    if (s.edid.valid && s.edid.hdmi) return s.cls->hdmi_khz;
    return o.duallink ? 330000 : 165000;
}

// Boot raster rebuilt from the armed head state (inverse of evo_raster()).
bool boot_timing(Gpu& d, ModeTiming& t) {
    DispGf119& s = D(d);
    const Mmio& m = d.mmio;
    const uint32_t o = kArm + s.head * 0x300;
    const uint32_t be = m.rd(o + kBlankEnd), bs = m.rd(o + kBlankStart), tot = m.rd(o + kRasterSize);
    const uint32_t se = m.rd(o + kSyncEnd), res = m.rd(o + kOutRes);
    const uint32_t hbe = be & 0xffff, vbe = be >> 16, hbs = bs & 0xffff, vbs = bs >> 16;
    const uint32_t ht = tot & 0xffff, vt = tot >> 16;
    if (hbs <= hbe || vbs <= vbe || ht <= hbe + 1 || vt <= vbe + 1) return false;
    t = ModeTiming{};
    t.clock = (m.rd(o + kPclk) & 0x7fffffff) / 1000;
    t.hdisplay = static_cast<uint16_t>(hbs - hbe), t.vdisplay = static_cast<uint16_t>(vbs - vbe);
    t.htotal = static_cast<uint16_t>(ht), t.vtotal = static_cast<uint16_t>(vt);
    t.hsync_start = static_cast<uint16_t>(ht - hbe - 1), t.vsync_start = static_cast<uint16_t>(vt - vbe - 1);
    t.hsync_end = static_cast<uint16_t>(t.hsync_start + (se & 0xffff) + 1);
    t.vsync_end = static_cast<uint16_t>(t.vsync_start + (se >> 16) + 1);
    t.flags = (res & 0x08 ? kModeNHSync : kModePHSync) | (res & 0x10 ? kModeNVSync : kModePVSync);
    return t.clock != 0;
}

// ---- head programming ----

void push_cursor(Gpu& d, bool on) {
    DispGf119& s = D(d);
    const uint32_t h = s.head;
    if (on) {
        mthd(d, hm(h, kCursorCtl), kCursorOn);
        mthd(d, hm(h, kCursorOffset), static_cast<uint32_t>((s.curs.vram + s.curs_idx * kCursorSize) >> 8));
        mthd(d, hm(h, kCtxDmaCursor), kHandleVram);
    } else {
        mthd(d, hm(h, kCursorCtl), kCursorOff);
        mthd(d, hm(h, kCtxDmaCursor), 0);
    }
}

bool storage(const DispGf119& s, uint32_t pitch, bool bl, uint8_t block_h, uint32_t& out) {
    (void)s;
    if (bl) {
        // PITCH counts 64 byte GOB columns, BLOCK_HEIGHT log2 GOBs (ONE_GOB to THIRTYTWO_GOBS)
        if (!pitch || (pitch & 63) || (pitch >> 6) > 0x1fff || block_h > 5) return false;
        out = (pitch >> 6) << 8 | block_h;
        return true;
    }
    if (!pitch || (pitch & 0xff) || (pitch >> 8) > 0x1fff) return false;
    out = (pitch >> 8) << 8 | kStoragePitch;
    return true;
}

void push_surface(Gpu& d, uint64_t surf, uint32_t st, bool bl) {
    const uint32_t h = D(d).head;
    mthd(d, hm(h, kOffset), static_cast<uint32_t>(surf >> 8));
    mthd(d, hm(h, kStorage), st);
    mthd(d, hm(h, kParams), kFormatA8R8G8B8); // SUPER_SAMPLE_X1_AA, GAMMA_LINEAR
    mthd(d, hm(h, kCtxDmaIso), bl ? kHandleScanBl : kHandleScan);
}

// Detaches every other DAC/SOR armed on the head; collects DP SORs (index | link << 8) to release afterwards.
void detach_others(Gpu& d, bool sor, uint32_t id, gpu::Vec<uint32_t>& dp_released) {
    DispGf119& s = D(d);
    const uint32_t h = s.head;
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const bool is_sor = pass == 1;
        gpu::Vec<Gf119Ior>& arms = is_sor ? s.sor_arm : s.dac_arm;
        for (uint32_t i = 0; i < arms.size(); ++i) {
            if (!(arms[i].head & (1u << h)) || (is_sor == sor && i == id)) continue;
            const uint32_t reg = is_sor ? sor_ctrl(i) : dac_ctrl(i);
            const uint32_t ctrl = d.mmio.rd(kArm + reg) & ~(1u << h);
            mthd(d, reg, (ctrl & 0xf) ? ctrl : 0);
            const DcbOutput* o = outp_at(s, arms[i].outp);
            if (is_sor && o && is_dp(*o)) (void)dp_released.push(i | uint32_t{arms[i].link} << 8);
        }
    }
}

void refresh_arm(Gpu& d) { read_iors(d, false); }

// One core update per modeset (two for a DisplayPort SOR that is lit already): OR control, then the head state.
bool program(Gpu& d, const ModeTiming& t, uint64_t surf, uint32_t pitch, bool bl, uint8_t block_h) {
    DispGf119& s = D(d);
    const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
    EvoRaster r;
    uint32_t st = 0;
    bool sor = false;
    uint32_t id = 0;
    if (!evo_raster(t, r) || (surf & 0xff) || !storage(s, pitch, bl, block_h, st) || !outp_ior(s, o, sor, id))
        return false;
    const uint32_t h = s.head, nh = (t.flags & kModeNHSync) ? 1 : 0, nv = (t.flags & kModeNVSync) ? 1 : 0;

    if (is_dp(o)) {
        // nouveau disables the head before training a link it drives (nv50_sor_atomic_disable, nvkm_dp_release)
        if (s.sor_arm[id].head) {
            const uint32_t ctrl = d.mmio.rd(kArm + sor_ctrl(id));
            mthd(d, sor_ctrl(id), 0);
            if (!update(d, true)) return false;
            refresh_arm(d);
            gf119_dp_disable(d, o, id, (ctrl >> 8 & 0xf) == kProtoDpB ? 2 : 1);
        }
        if (!gf119_dp_train(d, id, t.clock)) return false;
    }

    // Software OR routing for the supervisor scripts (nvkm_outp_acquire).
    Gf119Ior& asy = sor ? s.sor_asy[id] : s.dac_asy[id];
    Gf119Ior& arm = arm_of(s, sor, id);
    asy.outp = arm.outp = static_cast<int8_t>(s.outp);

    gpu::Vec<uint32_t> released;
    detach_others(d, sor, id, released);
    uint32_t depth = 0;
    if (!sor) {
        mthd(d, dac_ctrl(id), 1u << h); // PROTOCOL_RGB_CRT
    } else if (is_dp(o)) {
        mthd(d, sor_ctrl(id), 1u << h | (o.link & 1 ? kProtoDpA : kProtoDpB) << 8);
        depth = kDepth24;
    } else {
        uint32_t p = kProtoTmdsB;
        if (o.link & 1) p = t.clock >= 165000 && o.duallink && !s.edid.hdmi ? kProtoDualTmds : kProtoTmdsA;
        mthd(d, sor_ctrl(id), 1u << h | p << 8);
    }

    const uint32_t wh = t.hdisplay | static_cast<uint32_t>(t.vdisplay) << 16;
    mthd(d, hm(h, kOutRes), nh << 3 | nv << 4 | depth << 6);
    mthd(d, hm(h, kHeadCtrl), head_control(h));
    mthd(d, hm(h, kProcamp), 1024u << 8); // RGB, SAT_COS of nouveau's default vibrance, VESA range
    mthd(d, hm(h, kDither), 0);
    mthd(d, hm(h, kOvlyUsage), 1u << 8); // BPP_16, not usable
    mthd(d, hm(h, kBaseUsage), 0);       // base channel unused: the core surface is scanned out
    push_cursor(d, s.curs_on);
    push_surface(d, surf, st, bl);
    mthd(d, hm(h, kSize), wh);
    mthd(d, hm(h, kPointIn), 0);
    mthd(d, hm(h, kOlutLo), 0);
    mthd(d, hm(h, kCtxDmaLut), 0);
    mthd(d, hm(h, kOverscan), 0);
    mthd(d, hm(h, kRasterSize), r.h_active | r.v_active << 16);
    mthd(d, hm(h, kSyncEnd), r.h_synce | r.v_synce << 16);
    mthd(d, hm(h, kBlankEnd), r.h_blanke | r.v_blanke << 16);
    mthd(d, hm(h, kBlankStart), r.h_blanks | r.v_blanks << 16);
    mthd(d, hm(h, kVertBlank2), r.v_blank2s | r.v_blank2e << 16);
    mthd(d, hm(h, kDefaultBase), 0);
    mthd(d, hm(h, kPclk), r.clock * 1000u);
    mthd(d, hm(h, kPclkCfg), kClkCustom);
    mthd(d, hm(h, kPclkMax), r.clock * 1000u);
    mthd(d, hm(h, kScaler), 0); // one tap each way
    mthd(d, hm(h, kSizeIn), wh);
    mthd(d, hm(h, kSizeOut), wh);
    mthd(d, hm(h, kSizeOutMin), wh);
    mthd(d, hm(h, kSizeOutMax), wh);
    if (!update(d, true)) return false;
    refresh_arm(d);
    for (uint32_t r : released) {
        const DcbOutput* old = outp_at(s, s.sor_arm[r & 0xff].outp);
        if (old) gf119_dp_disable(d, *old, r & 0xff, static_cast<uint8_t>(r >> 8));
    }
    s.mode = t;
    s.surf = surf;
    s.pitch = pitch;
    s.blocklinear = bl;
    s.block_h = block_h;
    return true;
}

void clear_fb(Gpu& d, uint32_t pitch, uint32_t h) {
    volatile uint32_t* p = d.base.pixels;
    const size_t n = static_cast<size_t>(pitch) / 4 * h;
    for (size_t i = 0; i < n; ++i) p[i] = 0;
}

// Cursor channel (cl917a.h): FREE count, SET_CURSOR_HOT_SPOT_POINTS_OUT(0), UPDATE without core interlock.
bool cursor_pos(Gpu& d) {
    DispGf119& s = D(d);
    if (!s.curs_chan) return false;
    const Mmio& m = d.mmio;
    const uint32_t user = kUser + (kChidCurs + s.head) * 0x1000;
    if (!m.wait(100 * kMsec, [&] { return (m.rd(user + 0x08) & 0x3f) >= 4; })) return false;
    const uint32_t x = static_cast<uint32_t>(s.curs_x - static_cast<int32_t>(s.hot_x)) & 0xffff;
    const uint32_t y = static_cast<uint32_t>(s.curs_y - static_cast<int32_t>(s.hot_y)) & 0xffff;
    m.wr(user + 0x84, x | y << 16);
    m.wr(user + 0x80, 0);
    return true;
}

// ---- FbDev hooks ----

Gpu& dev(FbDev* self) { return *reinterpret_cast<Gpu*>(self); }

bool hook_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t bpp) {
    return bpp == 32 && gf119_disp_set_mode(dev(self), w, h);
}

bool hook_set_scanout(FbDev* self, uint32_t off, bool vsync) {
    Gpu& d = dev(self);
    if (uint64_t{off} + d.base.fb_bytes > d.base.vram_bytes) return false;
    return gf119_disp_flip(d, d.scanout_vram + off, d.base.pitch, false, 0, vsync);
}

bool hook_cursor_set(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y) {
    Gpu& d = dev(self);
    DispGf119& s = D(d);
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

bool hook_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    Gpu& d = dev(self);
    DispGf119& s = D(d);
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
    DispGf119& s = D(d);
    if (!s.inst) s.inst = d.alloc(d.gpu_heap, kInstBytes, kInstBytes);
    if (!s.inst) s.inst = d.alloc(d.cpu_heap, kInstBytes, kInstBytes);
    if (!s.push) s.push = d.alloc(d.cpu_heap, kPushBytes, 0x1000);
    if (!s.sync) s.sync = d.alloc(d.cpu_heap, kSyncBytes, 0x1000);
    if (!s.curs) s.curs = d.alloc(d.cpu_heap, 2 * kCursorSize, 0x1000);
    if (!s.inst || !s.push || !s.sync || !s.curs) return false;
    d.vfill(s.inst);
    d.vfill(s.push);
    d.vfill(s.sync);
    d.vfill(s.curs);
    s.max = kPushBytes / 4 - 1 - 12; // the last 12 dwords are unusable before GV100
    // usergf119.c: core channel objects pitch kind with small pages, image context DMAs with big pages
    ctxdma(d, kRamhtBytes + 0x00, s.sync.vram, s.sync.vram + kSyncBytes - 1, 0, true);
    ctxdma(d, kRamhtBytes + 0x20, 0, d.vram_size - 1, 0, true);
    ctxdma(d, kRamhtBytes + 0x40, 0, d.vram_size - 1, 0, false);
    ctxdma(d, kRamhtBytes + 0x60, 0, d.vram_size - 1, s.cls->bl_kind, false);
    ramht_insert(d, kHandleSync, kRamhtBytes + 0x00, kChidCore);
    ramht_insert(d, kHandleVram, kRamhtBytes + 0x20, kChidCore);
    ramht_insert(d, kHandleScan, kRamhtBytes + 0x40, kChidCore);
    ramht_insert(d, kHandleScanBl, kRamhtBytes + 0x60, kChidCore);
    return true;
}

bool size_state(DispGf119& s, uint32_t heads) {
    return s.dac_arm.resize(kMaxDacs) && s.dac_asy.resize(kMaxDacs) && s.sor_arm.resize(kMaxSors) &&
           s.sor_asy.resize(kMaxSors) && s.head_asy.resize(heads);
}

} // namespace

void gf119_disp_scanout_status(Gpu& d, gpu::Vec<char>& out,
                               bool (*copy)(Gpu& g, uint64_t surf, uint64_t& key, uint32_t& pitch)) {
    if (!d.disp_gf119 || !D(d).evo) return;
    const uint32_t o = kArm + D(d).head * 0x300;
    const uint64_t surf = uint64_t{d.mmio.rd(o + kOffset)} << 8;
    const uint32_t st = d.mmio.rd(o + kStorage);
    const bool linear = st & kStoragePitch;
    uint64_t key = surf;
    uint32_t pitch = linear ? (st & 0x1fff00) : ((st >> 8) & 0x1fff) << 6;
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

bool gf119_disp_flip(Gpu& d, uint64_t surf, uint32_t pitch, bool blocklinear, uint8_t block_h, bool vsync) {
    if (!d.disp_gf119) return false;
    DispGf119& s = D(d);
    service(d);
    uint32_t st = 0;
    if (!s.evo || (surf & 0xff) || !storage(s, pitch, blocklinear, block_h, st)) return false;
    const uint64_t bytes = uint64_t{pitch} * s.mode.vdisplay;
    if (surf + bytes > d.vram_size) return false;
    const bool layout = pitch != s.pitch || blocklinear != s.blocklinear || block_h != s.block_h;
    if (surf == s.surf && !layout && !vsync) return true;
    if (layout) push_surface(d, surf, st, blocklinear);
    else mthd(d, hm(s.head, kOffset), static_cast<uint32_t>(surf >> 8));
    if (!update(d, vsync)) return false;
    s.surf = surf;
    s.pitch = pitch;
    s.blocklinear = blocklinear;
    s.block_h = block_h;
    return true;
}

bool gf119_disp_set_mode(Gpu& d, uint32_t w, uint32_t h) {
    if (!d.disp_gf119) return false;
    DispGf119& s = D(d);
    service(d);
    if (!s.evo || s.outp < 0) return false;
    ModeTiming t;
    if (!modes::mode_pick(s.edid.valid ? &s.edid : nullptr, w, h, max_clock(d), t)) {
        // Without a listed timing only the current raster may be reprogrammed.
        if (w != s.mode.hdisplay || h != s.mode.vdisplay) return false;
        t = s.mode;
    }
    const uint32_t pitch = ((w + 63u) & ~63u) * 4u;
    const size_t bytes = static_cast<size_t>(pitch) * h;
    if (bytes > d.base.vram_bytes) return false;

    const ModeTiming old = s.mode;
    const bool old_scan = s.surf == d.scanout_vram && !s.blocklinear;
    const uint32_t old_pitch = old_scan ? s.pitch : d.base.pitch; // the fail-safe restores the console surface
    if (pitch != d.base.pitch || !old_scan) clear_fb(d, pitch, h);
    if (!program(d, t, d.scanout_vram, pitch, false, 0)) {
        if (old.clock) (void)program(d, old, d.scanout_vram, old_pitch, false, 0);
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

bool gf119_disp_init(Gpu& d, const DispGf119Class& cls) {
    if (!d.disp_gf119) d.disp_gf119 = gpu::make<DispGf119>();
    if (!d.disp_gf119) return false;
    DispGf119& s = *d.disp_gf119;
    const Mmio& m = d.mmio;
    s.cls = &cls;
    auto fail = [&](const char* why) {
        const char* parts[] = {"ok ", cls.name, ", boot fb: ", why};
        size_t n = 0;
        for (const char* p : parts)
            for (; *p && n + 1 < sizeof(s.status_buf); ++p) s.status_buf[n++] = *p;
        s.status_buf[n] = 0;
        s.status = s.status_buf;
        return false;
    };

    if (s.bios.data.empty() && !bios_shadow(d, s.bios)) return fail("VBIOS shadow failed");
    if (s.outs.empty() && (!dcb_parse(s.bios, s.outs) || s.outs.empty())) return fail("no DCB 4.x table");
    // gf119_head_cnt / gf119_dac_cnt / gf119_sor_cnt
    const uint32_t caps = m.rd(0x612004);
    const uint32_t heads = m.rd(0x022448);
    s.head_mask = caps & 0xf & ((1u << (heads < kMaxHeads ? heads : kMaxHeads)) - 1);
    s.dac_mask = (caps >> 4) & 0xf;
    s.sor_mask = (caps >> 8) & 0xff;
    if (!s.head_mask || !size_state(s, kMaxHeads)) return fail("no display heads");

    s.outp = find_lit_output(d);
    // Without a boot framebuffer a TMDS/CRT/DP output with an EDID is lit, preferring the one already lit.
    const bool cold = !d.base.width;
    ModeTiming boot;
    if (cold) {
        if (!keep_lit_output(d) && !pick_cold_output(d)) return fail("no TMDS/CRT/DP output with a monitor EDID");
        s.mode = ModeTiming{};
        s.surf = d.scanout_vram;
        s.pitch = 0;
    } else {
        if (s.outp < 0) return fail("no active VBIOS output");
        const DcbOutput& o = s.outs[static_cast<size_t>(s.outp)];
        bool sor = false;
        uint32_t id = 0;
        if (!outp_ior(s, o, sor, id)) return fail("active output is not TMDS/CRT/DP");
        const uint8_t hs = arm_of(s, sor, id).head & s.head_mask;
        if (!hs) return fail("bad head");
        s.head = static_cast<uint32_t>(__builtin_ctz(hs));
        (void)read_edid(d, o);
        // A VBIOS VESA mode may leave no matching EVO head state: use a standard timing for the framebuffer size.
        if (!boot_timing(d, boot) || boot.hdisplay != d.base.width || boot.vdisplay != d.base.height) {
            d.log("display: no EVO raster for the boot framebuffer, mirrors show width ", boot.hdisplay, " height ",
                  boot.vdisplay);
            if (!modes::mode_pick(s.edid.valid ? &s.edid : nullptr, d.base.width, d.base.height, max_clock(d), boot))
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

    // Take over with the EDID preferred mode when it fits, otherwise re-program the boot raster.
    for (size_t i = 0; i < s.edid.modes.size(); ++i) {
        const ModeTiming& p = s.edid.modes[i];
        if (p.preferred && gf119_disp_set_mode(d, p.hdisplay, p.vdisplay)) return true;
    }
    if (cold) {
        for (size_t i = 0; i < s.edid.modes.size(); ++i)
            if (gf119_disp_set_mode(d, s.edid.modes[i].hdisplay, s.edid.modes[i].vdisplay)) return true;
        core_fini(d);
        return fail("no EDID mode could be set");
    }
    if (gf119_disp_set_mode(d, boot.hdisplay, boot.vdisplay)) return true;
    if (program(d, boot, s.surf, s.pitch, false, 0)) return true;
    return fail("takeover modeset failed");
}

const char* gf119_disp_status(const Gpu& d) { return d.disp_gf119 ? d.disp_gf119->status : "display: out of memory"; }

void gf119_disp_hook(Gpu& d) {
    if (!d.disp_gf119 || !d.disp_gf119->evo) return;
    DispGf119& s = *d.disp_gf119;
    FbDev& b = d.base;
    s.status = "ok";
    b.hw_set_mode = hook_set_mode;
    b.hw_set_scanout = hook_set_scanout;
    if (s.edid.valid && !s.edid.raw.empty()) {
        b.edid_data = s.edid.raw.data();
        b.edid_len = s.edid.raw.size();
    }
    if (s.curs_chan) {
        b.hw_cursor = true;
        b.hw_cursor_set = hook_cursor_set;
        b.hw_cursor_move = hook_cursor_move;
    }
}

} // namespace fb::nv
