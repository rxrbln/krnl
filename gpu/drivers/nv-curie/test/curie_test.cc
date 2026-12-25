// Host test of the nv-curie driver: a GeForce FX 5200 (NV34), 6600 (NV43) with a DVI-I panel, 7900 (G71) and the C51 IGP
// without VBIOS run on the model of emu.h. The VBIOS tables of the test (BIT, PLL limits, DCB 3.0, I2C, TMDS, FP) give the
// outputs, the monitor answers on the DDC lines of its connector; checks of the mode, VPLL, routing, cursor, 2D and fences
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-curie/driver.cc"
#include "drivers/nv-curie/display.cc"
#include "drivers/nv-curie/grctx.cc"
#include "drivers/nv-curie/test/emu.h"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

extern "C" {
char __user_image_end[16]; // for the probe, which is not part of this test
}

static emu::Card g_emu;
static std::string g_where;
static uint32_t g_checks = 0, g_failed = 0, g_attach_3d = 0;

// the pipe itself is tested by nv-common/test/run_nv40_pipe.sh
void fb::curie::attach_3d(CurieDev*) { ++g_attach_3d; }

namespace fb::nv {
uint32_t mock_rd(uint32_t reg) { return g_emu.read(reg); }
void mock_wr(uint32_t reg, uint32_t v) { g_emu.write(reg, v); }
volatile uint32_t* mock_base() { return nullptr; }
} // namespace fb::nv

namespace {

namespace C = fb::curie;
using fb::nv::DcbOutput;

void check(bool ok, const char* f, ...) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    va_list ap;
    va_start(ap, f);
    std::fprintf(stdout, "FAIL %s: ", g_where.c_str());
    std::vfprintf(stdout, f, ap);
    std::fprintf(stdout, "\n");
    va_end(ap);
}

// EDID 1.3 with one detailed timing: analog or digital input
std::vector<uint8_t> edid(bool digital, const uint8_t (&dtd)[18]) {
    std::vector<uint8_t> e(128);
    const uint8_t head[] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x38, 0xa3, 0x01, 0x00, 0, 0, 0, 0, 1, 20, 1, 3,
                            static_cast<uint8_t>(digital ? 0x80 : 0x0e), 30, 23, 0x78, 0x0a};
    std::memcpy(e.data(), head, sizeof(head));
    std::memcpy(&e[54], dtd, sizeof(dtd));
    for (int i = 72; i < 126; i += 18) e[i + 3] = 0x10;
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + e[i]);
    e[127] = static_cast<uint8_t>(-sum);
    return e;
}
// 1024x768 at 65 MHz, negative syncs; 1280x1024 at 108 MHz, positive syncs
constexpr uint8_t kDtd1024[18] = {0x64, 0x19, 0x00, 0x40, 0x41, 0x00, 0x26, 0x30, 0x18, 0x88, 0x36, 0x00, 0x2c, 0x01, 0x11, 0x00, 0x00, 0x18};
constexpr uint8_t kDtd1280[18] = {0x30, 0x2a, 0x00, 0x98, 0x51, 0x00, 0x2a, 0x40, 0x30, 0x70, 0x13, 0x00, 0x2c, 0x01, 0x11, 0x00, 0x00, 0x1e};

// A VBIOS image with the tables the driver reads
struct Rom {
    std::vector<uint8_t> b = std::vector<uint8_t>(0x10000);
    uint32_t top = 0x200;
    void w8(uint32_t a, uint32_t v) { b[a] = static_cast<uint8_t>(v); }
    void w16(uint32_t a, uint32_t v) { w8(a, v), w8(a + 1, v >> 8); }
    void w32(uint32_t a, uint32_t v) { w16(a, v), w16(a + 2, v >> 16); }
    uint32_t alloc(uint32_t n) {
        const uint32_t a = top;
        top += (n + 15) & ~15u;
        return a;
    }
};

struct Out {
    uint8_t type, or_mask, i2c, location;
};

struct Board {
    const char* name;
    uint32_t chipset, device, vram_mb, strap;
    bool rom;
    std::vector<Out> outs;
    // monitor: on which I2C index (CCB entry), digital
    int monitor_i2c;
    bool digital;
    const uint8_t* dtd;
};

constexpr uint8_t kCcbDrive[2] = {0x3f, 0x37};

std::vector<uint8_t> make_rom(const Board& bd) {
    Rom r;
    r.w16(0, 0xaa55), r.w8(2, 0x80), r.w16(0x18, 0x40);
    r.w32(0x40, 0x52494350), r.w16(0x44, 0x10de), r.w16(0x46, bd.device), r.w16(0x4a, 0x18), r.w16(0x50, 0x80), r.w8(0x54, 0), r.w8(0x55, 0x80);
    // BIT: 'i' version, 'C' PLL limits, 'T' TMDS, 'D' FP
    const uint32_t bit = 0x100;
    const uint8_t sig[5] = {0xff, 0xb8, 'B', 'I', 'T'};
    for (uint32_t i = 0; i < 5; ++i) r.w8(bit + i, sig[i]);
    r.w8(bit + 8, 12), r.w8(bit + 9, 6), r.w8(bit + 10, 4);
    auto entry = [&](uint32_t i, char id, uint32_t ver, uint32_t len, uint32_t off) {
        const uint32_t e = bit + 12 + 6 * i;
        r.w8(e, static_cast<uint8_t>(id)), r.w8(e + 1, ver), r.w16(e + 2, len), r.w16(e + 4, off);
    };
    const uint32_t info = r.alloc(8);
    r.w8(info + 2, bd.chipset), r.w8(info + 3, 5);
    entry(0, 'i', 2, 8, info);
    // PLL limits: version 0x10 on NV3x (one entry for all), 0x21 by register on NV4x
    const uint32_t cbit = r.alloc(10), pll = r.alloc(0x80);
    r.w16(cbit + 8, pll);
    entry(1, 'C', 1, 10, cbit);
    if (bd.chipset < 0x40) {
        r.w8(pll, 0x10);
        const uint32_t d = pll + 1;
        // NV34 has single stage VPLLs: no second VCO
        r.w32(d + 0, 200000), r.w32(d + 4, 400000), r.w32(d + 8, 0), r.w32(d + 12, 0), r.w32(d + 16, 1000), r.w32(d + 20, 0);
    } else {
        r.w8(pll, 0x21), r.w8(pll + 1, 4), r.w8(pll + 2, 0x20), r.w8(pll + 3, 2);
        for (uint32_t i = 0; i < 2; ++i) {
            const uint32_t e = pll + 4 + 0x20 * i;
            r.w32(e, i ? 0x680520 : 0x680508);
            r.w16(e + 4, 400), r.w16(e + 6, 1000), r.w16(e + 8, 400), r.w16(e + 10, 1000);
            r.w16(e + 12, 5), r.w16(e + 14, 5), r.w16(e + 16, 30), r.w16(e + 18, 400);
            r.w8(e + 20, 1), r.w8(e + 21, 255), r.w8(e + 22, 1), r.w8(e + 23, 13);
            r.w8(e + 24, 1), r.w8(e + 25, 31), r.w8(e + 26, 1), r.w8(e + 27, 4), r.w8(e + 29, 6);
        }
    }
    // TMDS: version 1.1, the scripts of both outputs by pixel clock: each writes the script mark register
    const uint32_t tbit = r.alloc(2), tmds = r.alloc(16), cmp = r.alloc(16), script = r.alloc(16);
    entry(2, 'T', 1, 2, tbit);
    r.w16(tbit, tmds);
    r.w8(tmds, 0x11), r.w16(tmds + 11, cmp), r.w16(tmds + 13, cmp);
    r.w16(cmp, 16500), r.w16(cmp + 2, script), r.w16(cmp + 4, 0), r.w16(cmp + 6, script);
    r.w8(script, 0x7a), r.w32(script + 1, emu::Card::kScriptMark), r.w32(script + 5, 1), r.w8(script + 9, 0x71);
    // FP table version 2.0 with the least front porch
    const uint32_t dbit = r.alloc(4), fp = r.alloc(8);
    entry(3, 'D', 1, 4, dbit);
    r.w16(dbit + 2, fp);
    r.w8(fp, 0x20), r.w8(fp + 4, 0x10);
    // DCB 3.0 and its I2C table
    const uint32_t dcb = r.alloc(0x20 + 8 * (bd.outs.size() + 1)), i2c = r.alloc(16);
    r.w16(0x36, dcb);
    r.w8(dcb, 0x30), r.w8(dcb + 1, 0x16), r.w8(dcb + 2, static_cast<uint8_t>(bd.outs.size() + 1)), r.w8(dcb + 3, 8), r.w16(dcb + 4, i2c);
    r.w32(dcb + 6, 0x4edcbdcb);
    for (size_t i = 0; i < bd.outs.size(); ++i) {
        const Out& o = bd.outs[i];
        const uint32_t e = dcb + 0x16 + 8 * static_cast<uint32_t>(i);
        r.w32(e, o.type | uint32_t{o.i2c} << 4 | 3u << 8 | uint32_t{o.location} << 20 | uint32_t{o.or_mask} << 24);
        r.w32(e + 4, o.type == fb::nv::kDcbAnalog ? 40 : 0);
    }
    r.w8(i2c, 0x30), r.w8(i2c + 1, 5), r.w8(i2c + 2, 2), r.w8(i2c + 3, 4), r.w8(i2c + 4, 0);
    for (uint32_t i = 0; i < 2; ++i) r.w8(i2c + 5 + 4 * i, kCcbDrive[i]), r.w8(i2c + 6 + 4 * i, kCcbDrive[i] - 1), r.w8(i2c + 8 + 4 * i, fb::nv::kCcbNv04Bit);
    return r.b;
}

C::CurieDev& dev() { return C::g_curie; }

// Z compression words of the tile regions in PFB and PGRAPH of NV43 and G71 (nouveau fb nv41.c:30, gr nv40.c:173,
// gr/regs.h:209-273); NV34 and C51 have none (fb nv10, nv44; gr nv20 without them on NV34, nv44)
constexpr uint32_t kZcompWords[] = {0x100700, 0x4009c0, 0x4069c0, 0x400e00, 0x4068c0};

bool open(const Board& bd, emu::DdcSlave& mon) {
    g_emu = emu::Card{};
    g_emu.chipset = bd.chipset;
    g_emu.error = [](const std::string& s) { check(false, "card: %s", s.c_str()); };
    g_emu.vram.assign(size_t{bd.vram_mb} << 20, 0);
    g_emu.crystal = bd.strap == 0x00400000 ? 27000 : bd.strap == 0x40 ? 14318 : 13500;
    g_emu.reg[C::kPextdevBoot0 / 4] = bd.strap;
    g_emu.reg[C::kPfbSize / 4] = bd.vram_mb << 20;
    g_emu.reg[C::kPmcUnits / 4] = 0x00000f03;
    if (bd.rom) g_emu.bios = make_rom(bd);
    g_emu.reg[0x001850 / 4] = g_emu.reg[0x088050 / 4] = 1; // ROM shadow on, as after reset
    for (const uint32_t z : kZcompWords) // Z compression a previous driver left on
        for (uint32_t i = 0; i < 15; ++i) g_emu.reg[z / 4 + i] = 0x80000000u | i;
    g_emu.head[0].cr[0x52] = 0x40;
    mon = emu::DdcSlave{};
    g_emu.ddc.clear();
    if (bd.monitor_i2c >= 0) {
        mon.edid = edid(bd.digital, *reinterpret_cast<const uint8_t(*)[18]>(bd.dtd));
        g_emu.ddc[kCcbDrive[bd.monitor_i2c]] = &mon;
    }
    fb::nv::mock_rd8 = [](uint32_t r) { return g_emu.read8(r); };
    fb::nv::mock_wr8 = [](uint32_t r, uint8_t v) { g_emu.write8(r, v); };
    C::CurieDev& d = dev();
    d.~CurieDev();
    new (&d) C::CurieDev();
    d.chipset = bd.chipset, d.pci_device = bd.device;
    d.bar1 = g_emu.vram.data(), d.bar1_size = g_emu.vram.size();
    return C::open_card(&d);
}

// The mode as the CRTC registers of head A have it
struct Timing {
    uint32_t htotal, hdisplay, vtotal, vdisplay, pitch;
};
Timing crtc_timing() {
    const uint8_t* cr = g_emu.head[0].cr;
    Timing t;
    t.htotal = ((cr[0x00] | (cr[0x2d] & 1u) << 8) + 5) * 8;
    t.hdisplay = ((cr[0x01] | (cr[0x2d] >> 1 & 1u) << 8) + 1) * 8;
    t.vtotal = (cr[0x06] | (cr[0x07] & 1u) << 8 | (cr[0x07] >> 5 & 1u) << 9 | (cr[0x25] & 1u) << 10 | (cr[0x41] & 1u) << 11) + 2;
    t.vdisplay = (cr[0x12] | (cr[0x07] >> 1 & 1u) << 8 | (cr[0x07] >> 6 & 1u) << 9 | (cr[0x25] >> 1 & 1u) << 10 | (cr[0x41] >> 2 & 1u) << 11) + 1;
    t.pitch = (cr[0x13] | (cr[0x19] >> 5 & 7u) << 8 | (cr[0x42] >> 6 & 1u) << 11) * 8;
    return t;
}

uint32_t px(uint32_t off) { return g_emu.load(off, 4); }

void test_board(const Board& bd) {
    g_where = bd.name;
    emu::DdcSlave mon;
    const bool ok = open(bd, mon);
    check(ok, "open");
    if (!ok) return;
    C::CurieDev& d = dev();
    fb::FbDev& b = d.base;
    check(bd.rom ? g_emu.prom_reads > 0 : g_emu.prom_reads == 0, "VBIOS reads %u", static_cast<uint32_t>(g_emu.prom_reads));
    check(g_emu.reg[(bd.chipset < 0x40 ? 0x001850 : 0x088050) / 4] & 1, "ROM shadow restored");
    // the NV41 and NV47 sets of NV43 (12 regions) and G71 (15) cleared
    const std::vector<uint32_t> zc = bd.chipset == 0x43 ? std::vector<uint32_t>{0x100700, 0x4009c0, 0x4069c0}
                                     : bd.chipset == 0x49 ? std::vector<uint32_t>{0x100700, 0x400e00, 0x4068c0}
                                                          : std::vector<uint32_t>{};
    for (const uint32_t z : zc) {
        uint32_t left = 0;
        for (uint32_t i = 0; i < (bd.chipset == 0x49 ? 15u : 12u); ++i) left += g_emu.reg[z / 4 + i] != 0;
        check(!left, "Z compression at %x: %u regions left on", z, left);
    }
    // the monitor's mode at 32 bpp, on the output its connector has
    const uint32_t want_w = bd.dtd == kDtd1280 ? 1280 : 1024, want_h = bd.dtd == kDtd1280 ? 1024 : 768;
    const uint32_t want_khz = bd.dtd == kDtd1280 ? 108000 : 65000;
    check(b.width == want_w && b.height == want_h && b.bpp == 32, "mode %ux%u %u bpp", b.width, b.height, b.bpp);
    check(b.edid_len == 128, "EDID of %u bytes", static_cast<uint32_t>(b.edid_len));
    const Timing t = crtc_timing();
    check(t.hdisplay == want_w && t.vdisplay == want_h, "CRTC display %ux%u", t.hdisplay, t.vdisplay);
    check(t.pitch == b.pitch && b.pitch == want_w * 4, "pitch %u, CRTC %u", b.pitch, t.pitch);
    check((g_emu.head[0].cr[0x28] & 0x7f) == 3, "CR28 %x", g_emu.head[0].cr[0x28]);
    const uint32_t khz = g_emu.vpll_khz();
    check(khz * 1000ull > want_khz * 995ull && khz * 1000ull < want_khz * 1005ull, "VPLL %u kHz for %u", khz, want_khz);
    const uint32_t pllsel = g_emu.reg[C::kPramdacPllSel / 4];
    check((pllsel & C::kPllSelVpll1) == C::kPllSelVpll1 && !(pllsel & 0x800), "PLL select %x", pllsel);
    check(bd.chipset < 0x40 || (pllsel & C::kPllSelUseVpll2), "PLL select %x: VPLL2 use bit of NV4x", pllsel);
    check(g_emu.head[0].cr[0x44] == 0, "head A owns the VGA ports");
    check(g_emu.reg[C::kPcrtcCursor / 4] == C::kCursorCfg, "cursor config %x", g_emu.reg[C::kPcrtcCursor / 4]);
    const bool dig = d.outp >= 0 && d.outs[static_cast<size_t>(d.outp)].type == fb::nv::kDcbTmds;
    check(dig == bd.digital, "digital output %d", dig);
    if (dig) {
        check(g_emu.script_marks == 1, "TMDS script ran %u times", static_cast<uint32_t>(g_emu.script_marks));
        check((g_emu.head[0].cr[0x28] & 0x80) && (g_emu.head[0].cr[0x33] & 0x3b) == 0x0b, "CR28 %x CR33 %x", g_emu.head[0].cr[0x28], g_emu.head[0].cr[0x33]);
        check(g_emu.reg[C::kRamdacFpHoriz / 4] == want_w - 1 && g_emu.reg[C::kRamdacFpVert / 4] == want_h - 1, "FP display end %u, %u",
              g_emu.reg[C::kRamdacFpHoriz / 4], g_emu.reg[C::kRamdacFpVert / 4]);
        const uint32_t tg = g_emu.reg[C::kRamdacFpTgCtrl / 4];
        check((tg & 0x30000000u) == C::kTgDispenPos && (tg & 0x11) == 0x11, "FP_TG_CONTROL %x", tg);
        check(g_emu.reg[C::kRamdacFpTmdsCtrl / 4] == 4 && g_emu.reg[C::kRamdacFpTmdsData / 4] == 0x80, "TMDS register 4: %x %x",
              g_emu.reg[C::kRamdacFpTmdsCtrl / 4], g_emu.reg[C::kRamdacFpTmdsData / 4]);
    } else {
        check((g_emu.head[0].cr[0x33] & 0x3b) == 0, "CR33 %x on a DAC", g_emu.head[0].cr[0x33]);
        const uint8_t om = d.outs[static_cast<size_t>(d.outp)].or_mask;
        const uint32_t clk = g_emu.reg[(0x68052c + ((om & 0xc) ? 0x68u : 0u) + ((om & 0xa) ? 0x2000u : 0u)) / 4];
        check((clk & 0x101) == 1, "DACCLK %x of OR %x", clk, om);
    }
    // the reserved areas lie below the instance memory and within the aperture
    check(d.push_off + C::kPushBytes <= g_emu.vram.size() - C::kRaminTop && d.cursor_off + C::kCursorBytes <= d.push_off, "areas %x %x", d.push_off,
          d.cursor_off);
    check(b.vram_bytes == d.usable && b.fb_bytes <= d.usable, "usable %x", d.usable);
    check(d.sem_off + C::kSemBytes <= d.cursor_off && d.query_off + C::kQueryBytes <= d.sem_off && d.fp_off + C::kFpArenaBytes <= d.query_off &&
              d.usable == d.fp_off && !(d.fp_off & 63),
          "3D areas %x %x %x", d.sem_off, d.query_off, d.fp_off);

    // PGRAPH context of channel 0: the image with its initial values; NV4x: the program, loaded once and current
    check(d.ctx_3d && g_attach_3d == 1, "3D context %d, attached %u", d.ctx_3d, g_attach_3d);
    g_attach_3d = 0;
    {
        gpu::Vec<uint32_t> prog;
        gpu::Vec<C::GrDef> defs;
        uint32_t words = 0;
        const bool nv40 = bd.chipset >= 0x40;
        check(nv40 ? C::nv40_grctx(bd.chipset, prog, defs, words) : C::nv30_grctx(bd.chipset, defs, words), "context generated");
        const uint32_t inst = C::kGrCtxInst >> 4;
        uint32_t bad_defs = 0;
        for (const C::GrDef& g : defs) bad_defs += g_emu.inst(C::kGrCtxInst + 4 * g.word) != (nv40 && !g.word ? inst : g.value);
        check(!bad_defs && words > 0x400, "%u of %u initial values differ, %u words", bad_defs, static_cast<uint32_t>(defs.size()), words);
        if (nv40) {
            check(g_emu.ctxprog.size() == prog.size() && !std::memcmp(g_emu.ctxprog.data(), prog.data(), 4 * prog.size()), "context program of %u words",
                  static_cast<uint32_t>(g_emu.ctxprog.size()));
            check(g_emu.inst(C::kGrCtxInst) == inst, "context word 0 %x", g_emu.inst(C::kGrCtxInst));
            check(g_emu.reg[C::kGrCtxCur / 4] == (C::kGrCtxLoaded | inst) && g_emu.reg[C::kFifoGrCtx / 4] == inst, "current context %x, PFIFO %x",
                  g_emu.reg[C::kGrCtxCur / 4], g_emu.reg[C::kFifoGrCtx / 4]);
            check(g_emu.reg[C::kGrCpFlags / 4] & C::kGrCpFlagLoad, "load flag");
        } else {
            check(g_emu.reg[C::kGrCtxTable / 4] == C::kGrCtxTableInst >> 4 && g_emu.inst(C::kGrCtxTableInst) == inst && !g_emu.inst(C::kGrCtxTableInst + 4),
                  "context table %x: %x", g_emu.reg[C::kGrCtxTable / 4], g_emu.inst(C::kGrCtxTableInst));
            check(g_emu.reg[C::kGrCtxCtl / 4] == 0x10000100, "CTX_CONTROL %x", g_emu.reg[C::kGrCtxCtl / 4]);
        }
        check(g_emu.reg[C::kGrFifo / 4] == 1, "PGRAPH FIFO access");
        const uint32_t cls = g_emu.inst(C::obj_at(&d, C::kObj3d)) & 0xffff;
        check(cls == (bd.chipset == 0x34 ? 0x0697u : bd.chipset < 0x40 ? 0x0397u : C::is_nv44(&d) ? 0x4497u : 0x4097u), "3D class %x", cls);
        const uint32_t sem0 = g_emu.inst(C::obj_at(&d, C::kObjSem)), sem2 = g_emu.inst(C::obj_at(&d, C::kObjSem) + 8);
        check((sem0 & 0xfff) == C::kDmaInMemory && (sem2 & ~0xfffu) + (sem0 >> 20) == d.sem_off, "semaphore DMA %x %x", sem0, sem2);
        const uint32_t q0 = g_emu.inst(C::obj_at(&d, C::kObjQuery)), q2 = g_emu.inst(C::obj_at(&d, C::kObjQuery) + 8);
        check((q0 & 0xfff) == C::kDmaInMemory && (q2 & ~0xfffu) + (q0 >> 20) == d.query_off, "query DMA %x %x", q0, q2);
    }

    // cursor: premultiplied, the partial alpha one higher; the position less the hotspot
    std::vector<uint32_t> cur(64 * 64, 0);
    cur[0] = 0xff102030, cur[1] = 0x80ff0000, cur[2] = 0x00ffffff;
    check(b.hw_cursor_set(&b, cur.data(), 3, 4), "cursor set");
    check(px(d.cursor_off) == 0xff102030 && px(d.cursor_off + 4) == 0x81800000 && px(d.cursor_off + 8) == 0, "cursor pixels %x %x %x",
          px(d.cursor_off), px(d.cursor_off + 4), px(d.cursor_off + 8));
    check(b.hw_cursor_move(&b, 1, 100, true), "cursor move");
    const uint8_t* cr = g_emu.head[0].cr;
    const uint32_t cur_at = (cr[0x30] & 0x7fu) << 17 | (cr[0x31] >> 2 & 0x3fu) << 11 | uint32_t{cr[0x2f]} << 24;
    check(cur_at == d.cursor_off && (cr[0x31] & 1) && (cr[0x30] & 0x80), "cursor at %x shown %u", cur_at, cr[0x31] & 1u);
    check(g_emu.reg[C::kRamdacCursorPos / 4] == (96u << 16 | 0xfffe), "cursor position %x", g_emu.reg[C::kRamdacCursorPos / 4]);
    check(b.hw_cursor_move(&b, 1, 100, false) && !(g_emu.head[0].cr[0x31] & 1), "cursor hidden");

    // 2D: fill, overlapping blit, a fence after them
    const uint32_t pitch_px = b.pitch / 4;
    check(b.hw_fill_rect(&b, 0, pitch_px, 10, 20, 30, 40, 0x00123456), "fill");
    check(b.hw_blit_2d(&b, 0, 0, pitch_px, 15, 25, 10, 20, 30, 40), "blit");
    const uint64_t token = b.hw_fence(&b);
    check(token && b.hw_fence_passed(&b, token), "fence %u", static_cast<uint32_t>(token));
    uint32_t bad = 0;
    for (uint32_t y = 0; y < 80; ++y)
        for (uint32_t x = 0; x < 60; ++x) {
            const bool in = (x >= 10 && x < 40 && y >= 20 && y < 60) || (x >= 15 && x < 45 && y >= 25 && y < 65);
            bad += px(y * b.pitch + x * 4) != (in ? 0x00123456u : 0u);
        }
    check(!bad, "%u pixels of fill and blit differ", bad);
    // many small fills: the push buffer wraps
    for (uint32_t i = 0; i < 20000; ++i) b.hw_fill_rect(&b, 0, pitch_px, i % 100, 200, 1, 1, i);
    check(px(200 * b.pitch + 99 * 4) == 19999 && !d.dead && d.lockups == 0, "after the wrap: %x", px(200 * b.pitch + 99 * 4));
    check(b.hw_fence_passed(&b, b.hw_fence(&b)), "fence after the wrap");
    // a second mode at 16 bpp, a flip
    check(b.hw_set_mode(&b, want_w, want_h, 16) && b.bpp == 16 && (g_emu.head[0].cr[0x28] & 0x7f) == 2, "the mode at 16 bpp");
    check(!b.hw_set_mode(&b, 640, 480, 16), "a mode the monitor does not list");
    check((g_emu.reg[C::kPramdacGeneral / 4] & C::kGenAltMode), "565 in GENERAL_CONTROL %x", g_emu.reg[C::kPramdacGeneral / 4]);
    check(b.hw_set_scanout(&b, 0x100000, false) && g_emu.reg[C::kPcrtcStart / 4] == 0x100000, "flip");
    std::printf("%-22s %ux%u %s, VPLL %u kHz, %u kicks, %u push words, %u fills, %u blits\n", bd.name, want_w, want_h, dig ? "TMDS" : "DAC", khz,
                static_cast<uint32_t>(g_emu.kicks), static_cast<uint32_t>(g_emu.words), static_cast<uint32_t>(g_emu.fills),
                static_cast<uint32_t>(g_emu.blits));
}

} // namespace

int main() {
    using fb::nv::kDcbAnalog;
    using fb::nv::kDcbTmds;
    const Board boards[] = {
        {"GeForce FX 5200 NV34", 0x34, 0x0322, 64, 0, true, {{kDcbAnalog, 1, 0, 0}}, 0, false, kDtd1024},
        {"GeForce 6600 NV43", 0x43, 0x0141, 128, 0x00400000, true,
         {{kDcbAnalog, 1, 0, 0}, {kDcbAnalog, 2, 1, 0}, {kDcbTmds, 1, 1, 0}}, 1, true, kDtd1280},
        {"GeForce 7900 G71", 0x49, 0x0290, 256, 0x00400000, true, {{kDcbTmds, 1, 1, 0}, {kDcbAnalog, 2, 0, 0}}, 0, false, kDtd1280},
        {"GeForce 6150 C51", 0x4e, 0x0242, 64, 0x40, false, {}, 0, false, kDtd1024},
    };
    for (const Board& bd : boards) test_board(bd);
    std::printf("CURIE TEST %s (%u checks, %u failed)\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
