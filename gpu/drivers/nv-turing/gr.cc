// NVIDIA Turing / Ampere / Ada PGRAPH bring-up: GSP-RM or legacy FECS/GPCCS ctxsw microcode, golden context & GR chan
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "tur.h"

namespace fb::tur {
namespace {

using namespace nv::gf100;

// Per-chip GR context parameters (Linux nouveau nvkm/engine/gr/ctxtu102.c, ctxga102.c)
struct GrCfg {
    uint16_t chipset;
    uint8_t ppc_nr;
    uint16_t gpm_fifo_depth, token_limit;
};

constexpr GrCfg kGrCfg[] = {
    // Turing (SM75)
    {0x162, 2, 0x180, 0x900}, // TU102
    {0x164, 2, 0x180, 0x900}, // TU104
    {0x166, 2, 0x180, 0x7c0}, // TU106
    {0x168, 2, 0x180, 0x600}, // TU116
    {0x167, 1, 0x180, 0x600}, // TU117
    // Ampere (SM80 / SM86)
    {0x170, 2, 0x180, 0x900}, // GA100
    {0x172, 2, 0x180, 0x900}, // GA102
    {0x174, 2, 0x180, 0x900}, // GA104
    {0x176, 2, 0x180, 0x7c0}, // GA106
    {0x177, 1, 0x180, 0x600}, // GA107
    // Ada Lovelace (SM89)
    {0x192, 2, 0x180, 0x900}, // AD102
    {0x193, 2, 0x180, 0x900}, // AD103
    {0x194, 2, 0x180, 0x900}, // AD104
    {0x196, 2, 0x180, 0x7c0}, // AD106
    {0x197, 1, 0x180, 0x600}, // AD107
};

constexpr uint32_t kGpcEsr[] = {0x0420, 0x0900, 0x1028, 0x0824};
constexpr uint32_t kTrapEn[] = {0x400108, 0x400138, 0x400118, 0x400130, 0x40011c, 0x400134};
constexpr uint32_t kBundleSize = 0x3000, kPagepoolSize = 0x20000;
constexpr uint32_t kAttribNrMax = 0x324, kAttribNr = 0x218, kAlphaNrMax = 0x7ff, kAlphaNr = 0x648;

const GrCfg* cfg_find(uint32_t chipset) {
    for (const GrCfg& c : kGrCfg)
        if (c.chipset == chipset) return &c;
    return nullptr;
}

void apply_mmio(const Mmio& m, const gpu::Vec<GrInit>& l) {
    for (const GrInit& e : l) m.wr(e.addr, e.data);
}

void apply_bundles(const Mmio& m, const gpu::Vec<GrInit>& l) {
    m.wr(0x400208, 0x80000000);
    for (size_t i = 0; i < l.size(); ++i) {
        if (!i || l[i].data != l[i - 1].data) m.wr(0x400204, l[i].data);
        m.wr(0x400200, l[i].addr);
        if ((l[i].addr & 0xffff) == 0xe100) (void)wait_idle(m);
        (void)m.wait_eq(0x400700, 0x4, 0);
    }
    m.wr(0x400208, 0);
}

void apply_methods(const Mmio& m, const gpu::Vec<GrMthd>& l) {
    for (size_t i = 0; i < l.size(); ++i) {
        if (!i || l[i].data != l[i - 1].data) m.wr(0x40448c, l[i].data);
        m.wr(0x404488, 0x80000000 | l[i].cls | uint32_t{l[i].mthd} << 14);
    }
}

bool fecs_cmd(const Mmio& m, uint32_t mthd, uint32_t arg, uint32_t clear, uint32_t done, uint32_t err) {
    if (clear == ~0u) m.wr(0x409800, 0);
    else m.mask(0x409800, clear, 0);
    m.wr(0x409500, arg);
    m.wr(0x409504, mthd);
    bool failed = false;
    const bool ok = m.wait(2000 * kMsec, [&] {
        const uint32_t s = m.rd(0x409800);
        failed = s & err;
        return failed || (s & done);
    });
    return ok && !failed;
}

uint32_t fecs_query(const Mmio& m, uint32_t mthd) {
    m.wr(0x409800, 0);
    m.wr(0x409500, 0);
    m.wr(0x409504, mthd);
    uint32_t v = 0;
    (void)m.wait(2000 * kMsec, [&] { return (v = m.rd(0x409800)) != 0; });
    return v;
}

void falcon_start(const Mmio& m, uint32_t base) {
    if (m.rd(base + 0x100) & 0x40) m.wr(base + 0x130, 2);
    else m.wr(base + 0x100, 2);
}

bool ucode_fits(const Mmio& m, uint32_t base, const GrUcode& u) {
    const uint32_t caps = m.rd(base + 0x108);
    return u.code.size() * 4 <= (caps & 0x1ff) * 256u && u.data.size() * 4 <= ((caps >> 9) & 0xff) * 256u;
}

bool init_ctxctl(Device& d) {
    const Mmio& m = d.mmio;
    const GrFw& fw = d.gr.fw;
    if (!ucode_fits(m, kFecs, fw.fecs) || !ucode_fits(m, kGpccs, fw.gpccs))
        return d.fail("gr: ctxsw microcode larger than the falcon memory");
    m.wr(0x260, 0);
    falcon_load(m, kFecs, fw.fecs.data.data(), fw.fecs.data.size(), fw.fecs.code.data(), fw.fecs.code.size());
    falcon_load(m, kGpccs, fw.gpccs.data.data(), fw.gpccs.data.size(), fw.gpccs.code.data(), fw.gpccs.code.size());
    m.wr(0x260, 1);

    m.wr(0x409800, 0);
    m.wr(0x41a10c, 0);
    m.wr(0x40910c, 0);
    falcon_start(m, kGpccs);
    falcon_start(m, kFecs);
    if (!m.wait_eq(0x409800, 1, 1)) return d.fail("gr: ctxsw microcode does not start");

    m.wr(0x409800, 0);
    m.wr(0x409500, 0x7fffffff);
    m.wr(0x409504, 0x21);
    Gr& gr = d.gr;
    gr.ctx_size = fecs_query(m, 0x10);
    gr.zcull_size = fecs_query(m, 0x16);
    gr.pm_size = fecs_query(m, 0x25);
    if (!gr.ctx_size || gr.ctx_size > (64u << 20) || (gr.ctx_size & 3)) return d.fail("gr: bad context image size");
    return true;
}

void init_units(Device& d) {
    const Mmio& m = d.mmio;
    const GrTopo& t = d.gr.topo;
    m.mask(0x400500, 0x00010001, 0);
    m.wr(0x418880, m.rd(0x100c80) & 1);
    m.wr(0x4188a4, 0x03000000);
    for (uint32_t r = 0x418888; r <= 0x418894; r += 4) m.wr(r, 0);
    m.wr(0x4188b4, static_cast<uint32_t>(d.gr.mmu_wr.vram >> 8));
    m.wr(0x4188b8, static_cast<uint32_t>(d.gr.mmu_rd.vram >> 8));

    apply_mmio(m, d.gr.fw.nonctx);
    (void)wait_idle(m);
    m.wr(gpc_unit(0, 0x3018), 1);
    init_zcull(m, t, 0x41bfd4);
    m.wr(0x4188ac, m.rd(0x100800));
    const uint32_t fbps = m.rd(0x120074);
    m.mask(0x408850, 0xf, fbps);
    m.mask(0x408958, 0xf, fbps);
    m.wr(0x400500, 0x00010001);

    m.wr(0x400100, 0xffffffff);
    m.wr(0x40013c, 0xffffffff);
    m.wr(0x400124, 0x00000002);
    m.wr(0x409c24, 0x000e0000);
    m.wr(0x404000, 0xc0000000);
    m.wr(0x404600, 0xc0000000);
    m.wr(0x408030, 0xc0000000);
    m.wr(0x406018, 0xc0000000);
    m.wr(0x404490, 0xc0000000);
    m.wr(0x407020, 0x40000000);
    m.wr(0x405840, 0xc0000000);
    m.wr(0x405844, 0x00ffffff);
    m.mask(0x419cc0, 8, 8);
    for (uint32_t g = 0; g < t.gpc_nr; ++g)
        for (uint32_t tpc = 0; tpc < t.tpc_nr[g]; ++tpc) m.wr(tpc_unit(g, tpc, 0x48c), 0xc0000000);
    for (uint32_t g = 0; g < t.gpc_nr; ++g)
        for (uint32_t p = 0; p < t.ppc_nr; ++p)
            if (t.ppc_mask[g] & (1u << p)) m.wr(ppc_unit(g, p, 0x038), 0xc0000000);
    for (uint32_t g = 0; g < t.gpc_nr; ++g) {
        for (uint32_t r : kGpcEsr) m.wr(gpc_unit(g, r), 0xc0000000);
        for (uint32_t tpc = 0; tpc < t.tpc_nr[g]; ++tpc) {
            m.wr(tpc_unit(g, tpc, 0x508), 0xffffffff);
            m.wr(tpc_unit(g, tpc, 0x50c), 0xffffffff);
            m.wr(tpc_unit(g, tpc, 0x224), 0xc0000000);
            m.wr(tpc_unit(g, tpc, 0x084), 0xc0000000);
            m.wr(tpc_unit(g, tpc, 0x644), 0x001ffffe);
            m.wr(tpc_unit(g, tpc, 0x64c), 0x0000000f);
        }
        m.wr(gpc_unit(g, 0x2c90), 0xffffffff);
        m.wr(gpc_unit(g, 0x2c94), 0xffffffff);
    }
    for (uint32_t r = 0; r < t.rop_nr; ++r) {
        m.wr(rop_unit(r, 0x144), 0x40000000);
        m.wr(rop_unit(r, 0x070), 0x40000000);
        m.wr(rop_unit(r, 0x204), 0xffffffff);
        m.wr(rop_unit(r, 0x208), 0xffffffff);
    }
    for (uint32_t r : kTrapEn) m.wr(r, 0xffffffff);
    m.wr(0x400054, 0x34ce3464);
    init_zbc(m);
}

template <class Wr> void ctx_buffers(Device& d, const GrCfg& c, Wr&& wr) {
    const Gr& gr = d.gr;
    const GrTopo& t = gr.topo;
    const uint64_t pp = gr.pagepool.va(), cb = gr.bundle_cb.va(), ab = gr.attrib_cb.va();
    wr(0x40800c, static_cast<uint32_t>(pp >> 8));
    wr(0x408010, 0x80000000 | (kPagepoolSize >> 8));
    wr(0x419004, static_cast<uint32_t>(pp >> 8));
    wr(0x419008, 0);
    wr(0x4064cc, 0x80000000);
    wr(0x408004, static_cast<uint32_t>(cb >> 8));
    wr(0x408008, 0x80000000 | (kBundleSize >> 8));
    wr(0x418808, static_cast<uint32_t>(cb >> 8));
    wr(0x41880c, 0x80000000 | (kBundleSize >> 8));
    const uint32_t state_limit = c.gpm_fifo_depth < kBundleSize / 0x20 ? c.gpm_fifo_depth : kBundleSize / 0x20;
    wr(0x4064c8, state_limit << 16 | c.token_limit);
    wr(0x418810, 0x80000000 | static_cast<uint32_t>(ab >> 12));
    wr(0x419848, 0x10000000 | static_cast<uint32_t>(ab >> 12));

    wr(0x405830, kAttribNr << 16 | kAlphaNr);
    wr(0x4064c4, (kAlphaNr / 4) << 16 | 0xffff);
    uint32_t bo = 0, ao = kAttribNrMax * t.tpc_total;
    for (uint32_t g = 0; g < t.gpc_nr; ++g)
        for (uint32_t p = 0; p < t.ppc_nr; ++p) {
            if (!(t.ppc_mask[g] & (1u << p))) continue;
            const uint32_t n = t.ppc_tpc_nr[g][p];
            wr(ppc_unit(g, p, 0xc0), 1u << 28 | (kAttribNr * n) << 16 | bo);
            bo += kAttribNrMax * n;
            wr(ppc_unit(g, p, 0xe4), (kAlphaNr * n) << 16 | ao);
            ao += kAlphaNrMax * n;
        }
}

void alpha_beta(const Mmio& m, const GrTopo& t) {
    for (uint32_t i = 0; i < 32; ++i) {
        uint32_t atarget = t.tpc_total * i / 32;
        if (!atarget) atarget = 1;
        uint32_t btarget = t.tpc_total - atarget;
        bool alpha = atarget < btarget;
        uint64_t amask = 0, bmask = 0;
        for (uint32_t g = 0; g < t.gpc_nr; ++g)
            for (uint32_t p = 0; p < t.ppc_nr; ++p) {
                uint32_t n = t.ppc_tpc_nr[g][p], abits, bbits;
                if (alpha) {
                    abits = atarget ? n : 0;
                    bbits = n - abits;
                } else {
                    bbits = btarget ? n : 0;
                    abits = n - bbits;
                }
                uint32_t pmask = t.ppc_tpc_mask[g][p];
                while (n-- > abits) pmask &= pmask - 1;
                amask |= uint64_t{pmask} << (g * 8);
                bmask |= uint64_t{pmask ^ t.ppc_tpc_mask[g][p]} << (g * 8);
                atarget -= abits < atarget ? abits : atarget;
                btarget -= bbits < btarget ? bbits : btarget;
                if (abits || bbits) alpha = !alpha;
            }
        for (uint32_t j = 0; j < t.gpc_nr; j += 4, amask >>= 32, bmask >>= 32) {
            m.wr(0x406800 + i * 0x20 + j, static_cast<uint32_t>(amask));
            m.wr(0x406c00 + i * 0x20 + j, static_cast<uint32_t>(bmask));
        }
    }
}

void generate_main(Device& d, const GrCfg& c) {
    const Mmio& m = d.mmio;
    const GrTopo& t = d.gr.topo;
    m.wr(0x260, 0);
    apply_mmio(m, d.gr.fw.ctx);
    (void)wait_idle(m);
    const uint32_t idle_timeout = m.mask(0x404154, ~0u, 0);
    ctx_buffers(d, c, [&](uint32_t r, uint32_t v) { m.wr(r, v); });
    m.mask(0x418c6c, 0x1, 0x1);
    m.mask(0x41980c, 0x10, 0x10);
    m.mask(0x41be08, 0x4, 0x4);
    m.mask(0x4064c0, 0x80000000, 0x80000000);
    m.mask(0x405800, 0x08000000, 0x08000000);
    m.mask(0x419c00, 0x8, 0x8);

    sm_ids(m, t);
    num_tpc_per_gpc(m, t);
    rop_mapping(m, t, 0x41bf00);
    alpha_beta(m, t);
    for (uint32_t i = 0; i < 8; ++i) m.wr(0x4064d0 + i * 4, 0);
    m.wr(0x405b00, t.tpc_total << 8 | t.gpc_nr);
    (void)wait_idle(m);

    apply_bundles(m, d.gr.fw.bundle);
    m.wr(0x404154, idle_timeout);
    apply_methods(m, d.gr.fw.method);
    m.wr(0x260, 1);
    (void)wait_idle(m);
}

bool alloc_buffers(Device& d) {
    Gr& gr = d.gr;
    const GrTopo& t = gr.topo;
    gr.mmu_wr = d.alloc(d.gpu_heap, 0x1000);
    gr.mmu_rd = d.alloc(d.gpu_heap, 0x1000);
    gr.pagepool = d.alloc(d.gpu_heap, kPagepoolSize, 0x1000);
    gr.bundle_cb = d.alloc(d.gpu_heap, kBundleSize, 0x1000);
    gr.attrib_cb = d.alloc(d.gpu_heap, 0x20ull * (kAttribNrMax + kAlphaNrMax) * t.tpc_total, 0x1000);
    gr.mmio_list = d.alloc(d.gpu_heap, 0x1000, 0x1000);
    return gr.mmu_wr && gr.mmu_rd && gr.pagepool && gr.bundle_cb && gr.attrib_cb && gr.mmio_list;
}

bool golden_context(Device& d, const GrCfg& c, const Chan& ch) {
    const Mmio& m = d.mmio;
    Gr& gr = d.gr;
    m.wr(0x404170, 0x12);
    if (!m.wait_eq(0x404170, 0x10, 0)) return d.fail("gr: fe power on timeout");
    m.wr(0x409614, 0x70);
    udelay(m, 10'000);
    m.mask(0x409614, 0x700, 0x700);
    udelay(m, 10'000);
    (void)m.rd(0x409614);
    m.wr(0x404170, 0x10);
    if (!m.wait_eq(0x404170, 0x10, 0)) return d.fail("gr: fe power auto timeout");
    m.wr(0x40802c, 1);

    gr.ctx = d.alloc(d.gpu_heap, gr.ctx_size, 0x1000);
    gr.golden = d.alloc(d.gpu_heap, gr.ctx_size, 0x1000);
    if (!gr.ctx || !gr.golden) return d.fail("gr: no vram for the context");
    d.vfill(gr.ctx);
    d.vwr32(ch.inst.vram + 0x210, static_cast<uint32_t>(gr.ctx.va()) | 4);
    d.vwr32(ch.inst.vram + 0x214, static_cast<uint32_t>(gr.ctx.va() >> 32));
    vm_flush(d);

    const uint32_t inst = 0x80000000 | static_cast<uint32_t>(ch.inst.vram >> 12);
    if (!fecs_cmd(m, 0x03, inst, 0x30, 0x10, 0x20)) return d.fail("gr: context bind failed");
    d.vwr32(gr.ctx.vram + 0x1c, 1);
    d.vwr32(gr.ctx.vram + 0x20, 0);
    d.vwr32(gr.ctx.vram + 0x28, 0);
    d.vwr32(gr.ctx.vram + 0x2c, 0);
    generate_main(d, c);
    if (!fecs_cmd(m, 0x09, inst, 0x3, 0x1, 0x2)) return d.fail("gr: golden context save failed");
    m.mask(0x409b00, 0x80000000, 0);

    for (uint32_t i = 0; i < gr.ctx_size; i += 4) d.vwr32(gr.golden.vram + i, d.vrd32(gr.ctx.vram + i));
    gr.mmio_pairs = 0;
    ctx_buffers(d, c, [&](uint32_t r, uint32_t v) {
        d.vwr32(gr.mmio_list.vram + gr.mmio_pairs * 8, r);
        d.vwr32(gr.mmio_list.vram + gr.mmio_pairs * 8 + 4, v);
        ++gr.mmio_pairs;
    });
    const uint64_t list = gr.mmio_list.va();
    d.vwr32(gr.ctx.vram + 0xf4, 0);
    d.vwr32(gr.ctx.vram + 0xf8, 0);
    d.vwr32(gr.ctx.vram + 0x10, gr.mmio_pairs);
    d.vwr32(gr.ctx.vram + 0x14, static_cast<uint32_t>(list));
    d.vwr32(gr.ctx.vram + 0x18, static_cast<uint32_t>(list >> 32));
    vm_flush(d);
    return true;
}

bool bind_objects(Device& d) {
    Chan& ch = d.chans[static_cast<size_t>(d.gr.chan)];
    Ring r(d, ch);
    const uint32_t cls[4] = {d.chip->cls3d, d.chip->cls_compute, d.chip->cls_i2m, kClass2d};
    {
        Pb pb(r, 8);
        if (!pb.ok()) return d.fail("gr: push buffer full");
        for (uint32_t s = 0; s < 4; ++s) pb.sq(s, 0x0000, cls[s]);
    }
    return fence_wait(r, fence_emit(r)) || d.fail("gr: objects not bound");
}

} // namespace

bool gr_init(Device& d) {
    const Mmio& m = d.mmio;
    const GrCfg* c = cfg_find(d.chipset);
    const Engine* eng = nullptr;
    for (const Engine& e : d.engines)
        if (e.type == EngType::kGr) eng = &e;
    if (!c || !eng) return d.fail("gr: no PGRAPH in the device info table");
    if (d.gsp.mode == GspMode::kGspRequired) return d.fail("gr: Ada requires GSP-RM firmware (boot-FB fallback)");

    const char* why = nullptr;
    if (!gr_fw_load(d.fw_loader, *d.chip, d.gr.fw, why)) {
        d.log(why);
        if (d.gr.fw.file[0]) d.log("gr: file ", ~0ull, d.gr.fw.file);
        if (d.gr.fw.bad) d.log("gr: entry ", d.gr.fw.bad);
        return d.fail(why);
    }

    if (!d.chip->ampere()) {
        const uint32_t bit = 1u << (eng->reset >= 0 ? eng->reset : 12);
        m.mask(0x200, bit, 0);
        (void)m.rd(0x200);
        m.mask(0x200, bit, bit);
        (void)m.rd(0x200);
    }

    GrTopo& t = d.gr.topo;
    if (!discover(m, t, c->ppc_nr)) return d.fail("gr: bad topology");
    compute_tiles(t);
    if (!alloc_buffers(d)) return d.fail("gr: no vram for the global buffers");
    init_units(d);
    if (!init_ctxctl(d)) return false;

    const int32_t idx = chan_new(d, *eng);
    if (idx < 0) return false;
    d.gr.chan = idx;
    return golden_context(d, *c, d.chans[static_cast<size_t>(idx)]) && bind_objects(d);
}

void gr_poll_errors(Device& d) {
    const uint32_t st = d.mmio.rd(0x400100);
    if (!st) return;
    d.log("gr: trap ", st, " fecs ", d.mmio.rd(0x409c18));
    d.mmio.wr(0x400100, st);
}

} // namespace fb::tur
