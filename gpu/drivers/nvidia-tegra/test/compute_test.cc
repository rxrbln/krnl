// Host unit test for NVIDIA Tegra20/30 GR3D compute shader lowering and pipe_dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "host_alloc.h"
#include "emu.h"
#include "common/mem.h"
#include "core/shader/jit.h"
#include "drivers/nvidia-tegra/accel2d.h"
#include "drivers/nvidia-tegra/gr3d_draw.h"
#include "drivers/nvidia-tegra/gr3d_regs.h"
#include <cstdio>
#include <cstring>

namespace gpu::shader::jit {
uint32_t state_regs(const Module&) { return 0; }
Compiled* compile(const Module&, const uint32_t*, const uint16_t*, const uint32_t*, uint32_t, uint32_t) { return nullptr; }
void destroy(Compiled*) {}
void run(const Compiled*, RunCtx*) {}
} // namespace gpu::shader::jit

using namespace fb::tegra;
using namespace fb::tegra::gr3d;
namespace P = gpu::pipe;
namespace S = gpu::shader;

static int g_fail = 0, g_checks = 0;
#define CHECK(c)                                                                         \
    do {                                                                                 \
        ++g_checks;                                                                      \
        if (!(c)) ++g_fail, std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); \
    } while (0)

namespace {

inline S::Src immsrc(uint32_t idx, uint8_t swz = S::kSwzId) {
    return {S::File::kImm, swz, false, false, 0, 0, idx, S::kNoRel};
}

Soc soc_of(bool t30) {
    Soc s;
    s.chip = t30 ? Chip::kTegra30 : Chip::kTegra20;
    s.car = emu::kCar, s.pmc = emu::kPmc, s.mc = emu::kMc;
    return s;
}

constexpr uint32_t kVram = 16u << 20;

struct Rig {
    emu::Model m;
    Driver drv;
    fb::FbDev fb;
    uint64_t next = 1u << 20;
    explicit Rig(bool t30) : m(96u << 20, t30) {
        emu::install(m);
        drv.dev.soc = soc_of(t30);
        drv.dev.host.base = emu::kHost1x;
        drv.dev.pages = emu::page_source(m);
        CHECK(drv.dev.mmu.init(drv.dev.soc, emu::table_alloc(m)) && device_init(drv.dev));
        CHECK(bo_alloc(drv.dev, kVram, drv.vram));
        fb.vram_bytes = kVram, fb.width = 640, fb.height = 480, fb.pitch = 2560;
        attach_2d(fb, drv);
        g_gr3d = Gr3d{};
        attach_gr3d(fb, drv);
    }
    ~Rig() {
        if (g_gr3d.cs_vs) {
            usr::destroy(g_gr3d.cs_vs);
            g_gr3d.cs_vs = nullptr;
        }
        g_gr3d.job.arena.release(drv.dev);
        device_fini(drv.dev);
    }
    uint64_t take(uint64_t bytes, uint64_t align = 4096) {
        next = (next + align - 1u) & ~(align - 1u);
        const uint64_t at = next;
        next += bytes;
        CHECK(next <= kVram);
        return at;
    }
};

// Build a 2-output GR3D compute shader:
//   sbuf0[gid] = (float(gid.x), float(gid.y), float(lidx), float(ng.x)) + ubo0[0]
//   sbuf1[gid] = (float(wgid.x), float(wgid.y), float(lid.x), float(lid.y))
S::Module build_gr3d_cs(uint32_t lx, uint32_t ly) {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = lx, m.local_size[1] = ly, m.local_size[2] = 1;
    S::ConstBuf cb;
    cb.binding = 0, cb.vec4s = 1;
    m.cbufs.push(cb);
    m.sbuf(0, true);
    m.sbuf(1, true);
    const uint32_t in_gid = m.input(S::Sem::kGlobalId);
    const uint32_t in_wgid = m.input(S::Sem::kGroupId);
    const uint32_t in_lid = m.input(S::Sem::kLocalId);
    const uint32_t in_lidx = m.input(S::Sem::kLocalIndex);
    const uint32_t in_ng = m.input(S::Sem::kNumGroups);
    const uint32_t t0 = m.temp(), t1 = m.temp(), t_addr = m.temp();
    const uint32_t imm = m.imm_u(0, 0, 0, 0);
    m.emit(S::Op::kI2F, S::rdst(t0, 0x3), S::isrc(in_gid));
    m.emit(S::Op::kI2F, S::rdst(t0, 0x4), S::isrc(in_lidx, S::swz_rep(0)));
    m.emit(S::Op::kI2F, S::rdst(t0, 0x8), S::isrc(in_ng, S::swz_rep(0)));
    m.emit(S::Op::kAdd, S::rdst(t0, 0xf), S::rsrc(t0), S::csrc(0, 0));
    m.emit(S::Op::kI2F, S::rdst(t1, 0x3), S::isrc(in_wgid));
    m.emit(S::Op::kI2F, S::rdst(t1, 0xc), S::isrc(in_lid, S::swz(0, 0, 0, 1)));
    m.emit(S::Op::kMov, S::rdst(t_addr, 0x1), immsrc(imm, S::swz_rep(0)));
    {
        S::Inst& s0 = m.emit(S::Op::kStG, S::Dst{S::File::kNone, 0xf}, S::rsrc(t_addr, S::swz_rep(0)), S::rsrc(t0));
        s0.unit = 0;
        S::Inst& s1 = m.emit(S::Op::kStG, S::Dst{S::File::kNone, 0xf}, S::rsrc(t_addr, S::swz_rep(0)), S::rsrc(t1));
        s1.unit = 1;
    }
    return m;
}

void test_chip(bool t30) {
    Rig r(t30);
    abi::PipeCaps caps{};
    r.fb.pipe_caps(&r.fb, caps);
    CHECK((caps.features & abi::kPipeFeatCompute) != 0);
    CHECK(caps.max_cs_threads == 256 && caps.max_cs_size_z == 1 && caps.max_cs_storage_bufs == fp::kMaxRts);
    CHECK(r.fb.pipe_dispatch && r.fb.pipe_dispatch_supported);

    // Unsupported compute features rejected cleanly at shader creation
    {
        S::Module bad = build_gr3d_cs(4, 4);
        bad.shared_bytes = 64;
        CHECK(r.fb.pipe_shader_create(&r.fb, bad) == nullptr);
        bad.shared_bytes = 0;
        bad.local_size[2] = 2;
        CHECK(r.fb.pipe_shader_create(&r.fb, bad) == nullptr);
        bad.local_size[2] = 1;
        bad.emit(S::Op::kBarrier, {});
        CHECK(r.fb.pipe_shader_create(&r.fb, bad) == nullptr);
    }

    // Valid 2D multi-output compute shader compiles and lowers to GR3D FP
    S::Module cs_ir = build_gr3d_cs(4, 2);
    CHECK(S::validate(cs_ir));
    P::Shader* cs = r.fb.pipe_shader_create(&r.fb, cs_ir);
    if (!cs) std::fprintf(stderr, "cs create failed: %s\n", r.fb.pipe_reason ? r.fb.pipe_reason : "(null)");
    CHECK(cs != nullptr);
    if (!cs) return;

    constexpr uint32_t gx = 2, gy = 2, w = gx * 4, h = gy * 2;
    const uint64_t bytes = uint64_t{w} * h * 16u;
    const uint64_t out0 = r.take(4096);
    const uint64_t out1 = r.take(4096);
    const uint64_t ind = r.take(4096);

    const float ubo[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    P::State st{};
    st.cs = cs, st.cs_ir = &cs_ir;
    st.cb[P::kStageCs][0].cpu = reinterpret_cast<const uint8_t*>(ubo);
    st.cb[P::kStageCs][0].bytes = sizeof(ubo);

    P::Dispatch dp{};
    dp.groups[0] = gx, dp.groups[1] = gy, dp.groups[2] = 1;
    // Unbound SSBOs declined
    CHECK(!r.fb.pipe_dispatch_supported(&r.fb, st, dp));

    // Misaligned SSBO declined
    st.sbuf[0] = {out0 + 4, bytes};
    st.sbuf[1] = {out1, bytes};
    CHECK(!r.fb.pipe_dispatch_supported(&r.fb, st, dp));

    // Undersized SSBO declined
    st.sbuf[0] = {out0, bytes - 16};
    CHECK(!r.fb.pipe_dispatch_supported(&r.fb, st, dp));

    // Valid bindings accepted
    st.sbuf[0] = {out0, bytes};
    st.sbuf[1] = {out1, bytes};
    CHECK(r.fb.pipe_dispatch_supported(&r.fb, st, dp));

    // 3D dispatch declined
    P::Dispatch dp3d = dp;
    dp3d.groups[2] = 2;
    CHECK(!r.fb.pipe_dispatch_supported(&r.fb, st, dp3d));

    // Direct dispatch submits GR3D Host1x gather and advances syncpt
    const uint32_t sp = r.drv.dev.gr3d.syncpt;
    const uint32_t before = r.m.syncpt[sp];
    const size_t writes_before = r.m.gr3d.size();
    CHECK(r.fb.pipe_dispatch(&r.fb, st, dp));
    r.fb.hw_wait_idle(&r.fb);
    CHECK(r.m.syncpt[sp] > before);
    CHECK(r.m.gr3d.size() > writes_before);

    // Verify GR3D programmed RT0 and RT1 pointers to our output SSBO IOVAs!
    const uint32_t iova0 = r.drv.iova(out0), iova1 = r.drv.iova(out1);
    bool saw_rt0 = false, saw_rt1 = false;
    for (size_t i = writes_before; i < r.m.gr3d.size(); ++i) {
        if (r.m.gr3d[i].reg == rt_ptr(fp::color_rt(0)) && r.m.gr3d[i].value == iova0) saw_rt0 = true;
        if (r.m.gr3d[i].reg == rt_ptr(fp::color_rt(1)) && r.m.gr3d[i].value == iova1) saw_rt1 = true;
    }
    CHECK(saw_rt0 && saw_rt1);

    // Indirect dispatch
    auto* ip = reinterpret_cast<uint32_t*>(r.drv.vram.cpu + ind);
    ip[0] = abi::cpu_to_le32(1), ip[1] = abi::cpu_to_le32(2), ip[2] = abi::cpu_to_le32(1);
    P::Dispatch idp{};
    idp.indirect = {ind, 12};
    CHECK(r.fb.pipe_dispatch_supported(&r.fb, st, idp));
    const uint32_t before_ind = r.m.syncpt[sp];
    CHECK(r.fb.pipe_dispatch(&r.fb, st, idp));
    r.fb.hw_wait_idle(&r.fb);
    CHECK(r.m.syncpt[sp] > before_ind);

    r.fb.pipe_shader_destroy(&r.fb, cs);
}

} // namespace

int main() {
    test_chip(true);  // Tegra30
    test_chip(false); // Tegra20
    std::printf("nvidia-tegra compute_test: %d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
