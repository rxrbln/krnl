// Host unit test for Vivante GC2000+ (HALTI2+) compute shader compilation and pipe_dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/vivante-gc/test/rig.h"
#include "drivers/vivante-gc/cg.h"
#include "drivers/vivante-gc/draw.h"
#include "drivers/vivante-gc/isa.h"
#include "drivers/vivante-gc/test/gc_sim.h"
#include "drivers/vivante-gc/test/model3d.h"

namespace S = gpu::shader;

namespace {

inline S::Src immsrc(uint32_t idx, uint8_t swz = S::kSwzId) {
    return {S::File::kImm, swz, false, false, 0, 0, idx, S::kNoRel};
}

constexpr Chip kPreHalti{"GC1000", 0x1000, 0x5037, 1, false, false, false, -1, 256, 1};
constexpr Chip kGc2000{"GC2000+", 0x2000, 0x5108, 2, true, true, false, 2, 512, 8};
constexpr Chip kGc7000{"GC7000", 0x7000, 0x6202, 1, true, true, true, 5, 512, 16};

// Build CS: out[gid.x] = in[gid.x] + ubo.x + gid.y * ubo.y + lidx
S::Module build_vec_add_cs(uint32_t lx, uint32_t ly, uint32_t lz) {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = lx, m.local_size[1] = ly, m.local_size[2] = lz;
    S::ConstBuf cb;
    cb.binding = 0, cb.vec4s = 1;
    m.cbufs.push(cb);
    m.sbuf(0, false); // input SSBO
    m.sbuf(1, true);  // output SSBO
    const uint32_t in_gid = m.input(S::Sem::kGlobalId);
    const uint32_t in_lidx = m.input(S::Sem::kLocalIndex);
    const uint32_t in_ng = m.input(S::Sem::kNumGroups);
    const uint32_t t_off = m.temp();
    const uint32_t t_val = m.temp();
    const uint32_t t_tmp = m.temp();
    const uint32_t imm2 = m.imm_u(2, 0, 0, 0);
    // byte_off = (gid.y * ubo.z + gid.x) << 2
    m.emit(S::Op::kIMul, S::rdst(t_tmp, 1), S::isrc(in_gid, S::swz_rep(1)), S::csrc(0, 0, S::swz_rep(2)));
    m.emit(S::Op::kIAdd, S::rdst(t_tmp, 1), S::rsrc(t_tmp, S::swz_rep(0)), S::isrc(in_gid, S::swz_rep(0)));
    m.emit(S::Op::kShl, S::rdst(t_off, 1), S::rsrc(t_tmp, S::swz_rep(0)), immsrc(imm2, S::swz_rep(0)));
    // t_val.x = sbuf0[t_off]
    {
        S::Inst& ld = m.emit(S::Op::kLdG, S::rdst(t_val, 1), S::rsrc(t_off, S::swz_rep(0)));
        ld.unit = 0;
    }
    // t_val.x += ubo.x + lidx + ng.x
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::csrc(0, 0, S::swz_rep(0)));
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::isrc(in_lidx, S::swz_rep(0)));
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::isrc(in_ng, S::swz_rep(0)));
    // sbuf1[t_off] = t_val.x
    {
        S::Inst& st = m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1}, S::rsrc(t_off, S::swz_rep(0)),
                             S::rsrc(t_val, S::swz_rep(0)));
        st.unit = 1;
    }
    return m;
}

// Build CS with shared memory (LdS, StS, AtomS) and Barrier
S::Module build_shared_barrier_cs() {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = 4, m.local_size[1] = 1, m.local_size[2] = 1;
    m.shared_bytes = 64;
    m.sbuf(0, true);
    const uint32_t in_lid = m.input(S::Sem::kLocalId);
    const uint32_t in_gid = m.input(S::Sem::kGlobalId);
    const uint32_t t_off = m.temp();
    const uint32_t t_val = m.temp();
    const uint32_t imm2 = m.imm_u(2, 1, 0, 0);
    // off = lid.x << 2
    m.emit(S::Op::kShl, S::rdst(t_off, 1), S::isrc(in_lid, S::swz_rep(0)), immsrc(imm2, S::swz_rep(0)));
    // shared[off] = gid.x
    m.emit(S::Op::kStS, S::Dst{S::File::kNone, 1}, S::rsrc(t_off, S::swz_rep(0)), S::isrc(in_gid, S::swz_rep(0)));
    // barrier()
    m.emit(S::Op::kBarrier, {});
    // t_val.x = shared[off]
    m.emit(S::Op::kLdS, S::rdst(t_val, 1), S::rsrc(t_off, S::swz_rep(0)));
    // atomicAdd(shared[0], 1)
    {
        S::Inst& at = m.emit(S::Op::kAtomS, S::rdst(t_val, 2), immsrc(imm2, S::swz_rep(2)), immsrc(imm2, S::swz_rep(1)));
        at.atom = S::AtomOp::kAdd;
    }
    // sbuf0[gid.x << 2] = t_val.x
    m.emit(S::Op::kShl, S::rdst(t_off, 1), S::isrc(in_gid, S::swz_rep(0)), immsrc(imm2, S::swz_rep(0)));
    {
        S::Inst& st = m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1}, S::rsrc(t_off, S::swz_rep(0)),
                             S::rsrc(t_val, S::swz_rep(0)));
        st.unit = 0;
    }
    return m;
}

void test_pre_halti_rejected() {
    Rig r(kPreHalti);
    check(attach_draw(r.fb, r.d), "attach draw");
    abi::PipeCaps caps{};
    r.fb.pipe_caps(&r.fb, caps);
    check(!(caps.features & abi::kPipeFeatCompute), "pre-HALTI2: kPipeFeatCompute absent");
    check(!r.fb.pipe_dispatch && !r.fb.pipe_dispatch_supported, "pre-HALTI2: no dispatch hooks");
    S::Module m = build_vec_add_cs(4, 1, 1);
    check(r.fb.pipe_shader_create(&r.fb, m) == nullptr, "pre-HALTI2: CS create rejected");
}

void test_cg_shared_and_barrier() {
    ShaderLimits lim;
    lim.halti = 2, lim.temps = 64, lim.uniforms = 256, lim.instructions = 512, lim.rts = 8;
    S::Module m = build_shared_barrier_cs();
    Shader sh;
    const char* err = cg_compile(lim, m, sh);
    check(!err, "shared+barrier CS compiles");
    if (err) {
        std::printf("  cg_compile err: %s\n", err);
        return;
    }
    check(sh.local_size[0] == 4 && sh.local_size[1] == 1 && sh.local_size[2] == 1, "local_size preserved");
    check(sh.shared_bytes == 64, "shared_bytes preserved");
    bool saw_barrier = false, saw_lds_local = false, saw_sts_local = false, saw_atoms_local = false;
    for (uint32_t i = 0; i < sh.instructions(); ++i) {
        const uint32_t* w = sh.code.data() + i * 4;
        const uint32_t opc = (w[0] & 0x3fu) | ((w[2] >> 16 & 1u) << 6);
        const bool local = (w[1] >> 8 & 1u) != 0; // bit 40 = word 1 bit 8
        if (opc == static_cast<uint32_t>(isa::Opc::kBarrier)) saw_barrier = true;
        if (opc == static_cast<uint32_t>(isa::Opc::kLoad) && local) saw_lds_local = true;
        if (opc == static_cast<uint32_t>(isa::Opc::kStore) && local) saw_sts_local = true;
        if (opc == static_cast<uint32_t>(isa::Opc::kAtomicAdd) && local) saw_atoms_local = true;
    }
    check(saw_barrier, "ISA contains BARRIER (0x2a)");
    check(saw_lds_local, "ISA contains LOAD.local (bit 40)");
    check(saw_sts_local, "ISA contains STORE.local (bit 40)");
    check(saw_atoms_local, "ISA contains ATOMIC_ADD.local (bit 40)");

    // Oversized shared memory rejected
    m.shared_bytes = 32768;
    Shader sh2;
    check(cg_compile(lim, m, sh2) != nullptr, "shared > 16 KiB rejected");
}

void test_dispatch_and_simulate(const Chip& chip) {
    Rig r(chip);
    check(attach_draw(r.fb, r.d), "attach draw");
    abi::PipeCaps caps{};
    r.fb.pipe_caps(&r.fb, caps);
    check((caps.features & abi::kPipeFeatCompute) != 0, "HALTI2+: kPipeFeatCompute advertised");
    check(caps.max_cs_threads > 0 && caps.max_cs_shared == 16384 && caps.max_cs_storage_bufs == P::kMaxStorageBufs,
          "HALTI2+: CS caps populated");
    check(r.fb.pipe_dispatch && r.fb.pipe_dispatch_supported, "HALTI2+: dispatch hooks wired");

    constexpr uint32_t lx = 4, ly = 2, lz = 1;
    constexpr uint32_t gx = 2, gy = 2, gz = 1;
    constexpr uint32_t total_x = gx * lx, total_y = gy * ly, total = total_x * total_y;
    S::Module m = build_vec_add_cs(lx, ly, lz);
    check(S::validate(m), "CS module valid");
    P::Shader* cs = r.fb.pipe_shader_create(&r.fb, m);
    check(cs != nullptr, "HALTI2+: CS shader created");
    if (!cs) return;

    uint8_t *in_cpu = nullptr, *out_cpu = nullptr, *ind_cpu = nullptr;
    const uint64_t in_off = r.take(4096, in_cpu);
    const uint64_t out_off = r.take(4096, out_cpu);
    const uint64_t ind_off = r.take(4096, ind_cpu);
    auto* in_u32 = reinterpret_cast<uint32_t*>(in_cpu);
    auto* out_u32 = reinterpret_cast<uint32_t*>(out_cpu);
    for (uint32_t i = 0; i < total; ++i) in_u32[i] = 100 + i * 3, out_u32[i] = 0;

    const uint32_t ubo[4] = {7u, 0u, total_x, 0u};
    P::State st{};
    st.cs = cs, st.cs_ir = &m;
    st.cb[P::kStageCs][0].cpu = reinterpret_cast<const uint8_t*>(ubo);
    st.cb[P::kStageCs][0].bytes = sizeof(ubo);

    // Unbound SSBO declined
    P::Dispatch dp{};
    dp.groups[0] = gx, dp.groups[1] = gy, dp.groups[2] = gz;
    check(!r.fb.pipe_dispatch_supported(&r.fb, st, dp), "unbound SSBO declined");

    // Misaligned SSBO declined
    st.sbuf[0] = {in_off + 2, 256};
    st.sbuf[1] = {out_off, 256};
    check(!r.fb.pipe_dispatch_supported(&r.fb, st, dp), "misaligned SSBO declined");

    // Valid bindings accepted
    st.sbuf[0] = {in_off, total * 4};
    st.sbuf[1] = {out_off, total * 4};
    check(r.fb.pipe_dispatch_supported(&r.fb, st, dp), "valid dispatch supported");

    // Zero workgroup dispatch succeeds as no-op
    P::Dispatch zero_dp{};
    zero_dp.groups[0] = 0, zero_dp.groups[1] = 1, zero_dp.groups[2] = 1;
    check(r.fb.pipe_dispatch(&r.fb, st, zero_dp), "zero-group dispatch no-op");

    // Direct dispatch
    check(r.fb.pipe_dispatch(&r.fb, st, dp), "direct pipe_dispatch succeeds");
    r.fb.hw_wait_idle(&r.fb);
    r.errors(chip.name);

    // Inspect CL hardware state registers recorded by the command stream model!
    check(r.g.st(cl::kKicker) == cl::kKick, "CL_KICKER == 0xbadabeeb", r.g.st(cl::kKicker), cl::kKick);
    check(r.g.st(cl::kConfig) == (1u | (3u << 24)), "CL_CONFIG dims=2D, value_order=3", r.g.st(cl::kConfig));
    check(r.g.st(cl::kGlobalX) == total_x && r.g.st(cl::kGlobalY) == total_y && r.g.st(cl::kGlobalZ) == 1,
          "CL_GLOBAL_X/Y/Z programmed");
    check(r.g.st(cl::kWorkgroupX) == cl::workgroup(lx, gx), "CL_WORKGROUP_X programmed", r.g.st(cl::kWorkgroupX));
    check(r.g.st(cl::kWorkgroupY) == cl::workgroup(ly, gy), "CL_WORKGROUP_Y programmed", r.g.st(cl::kWorkgroupY));
    check(r.g.st(cl::kWorkgroupCountX) == gx - 1 && r.g.st(cl::kWorkgroupCountY) == gy - 1,
          "CL_WORKGROUP_COUNT_X/Y programmed");
    check(r.g.st(cl::kWorkgroupSizeX) == lx - 1 && r.g.st(cl::kWorkgroupSizeY) == ly - 1,
          "CL_WORKGROUP_SIZE_X/Y programmed");
    check(r.g.st(gl::kFlushCache) == (gl::kFlushShaderL1 | gl::kFlushShaderL2 | gl::kFlushTexture | gl::kFlushTextureVs),
          "post-dispatch cache flush emitted", r.g.st(gl::kFlushCache));
    check(r.g.st(gl::kSemaphoreToken) == sync::token(sync::kFe, sync::kPe), "post-dispatch FE->PE stall semaphore emitted");

    // Extract uploaded shader code and uniforms from the hardware model and execute on gc_sim!
    std::vector<uint32_t> code, uni;
    uint32_t temps = 0;
    r.g.shader_code(false, code, uni, temps);
    check(!code.empty() && temps >= 2, "CS code uploaded to hardware state", code.size(), temps);

    gcsim::Machine mach;
    mach.cfg = r.g.core.sh;
    mach.uniforms = uni;
    mach.mem = [&](uint32_t va, uint32_t& v) { return r.g.shader_load(va, v); };
    mach.store = [&](uint32_t va, uint32_t v) {
        uint64_t b = 0;
        if (!r.g.translate(va, b, true)) return false;
        r.g.mem.wr32(b, v);
        return true;
    };

    for (uint32_t wy = 0; wy < gy; ++wy) {
        for (uint32_t wx = 0; wx < gx; ++wx) {
            for (uint32_t lyi = 0; lyi < ly; ++lyi) {
                for (uint32_t lxi = 0; lxi < lx; ++lxi) {
                    mach.reset();
                    mach.reg(0, 0, 0) = lxi, mach.reg(0, 1, 0) = lyi, mach.reg(0, 2, 0) = 0; // local ID
                    mach.reg(1, 0, 0) = wx, mach.reg(1, 1, 0) = wy, mach.reg(1, 2, 0) = 0;   // workgroup ID
                    const bool ok = mach.run(code.data(), static_cast<uint32_t>(code.size() / 4), 1);
                    check(ok && mach.errors.empty(), "gc_sim CS thread executed cleanly");
                    if (!mach.errors.empty()) {
                        for (const auto& e : mach.errors) std::printf("  sim err: %s\n", e.c_str());
                        mach.errors.clear();
                    }
                }
            }
        }
    }

    // Verify exact output in memory!
    uint32_t mismatches = 0;
    for (uint32_t wy = 0; wy < gy; ++wy) {
        for (uint32_t wx = 0; wx < gx; ++wx) {
            for (uint32_t lyi = 0; lyi < ly; ++lyi) {
                for (uint32_t lxi = 0; lxi < lx; ++lxi) {
                    const uint32_t gidx = wx * lx + lxi, gidy = wy * ly + lyi;
                    const uint32_t idx = gidy * total_x + gidx;
                    const uint32_t lidx = lyi * lx + lxi;
                    const uint32_t want = in_u32[idx] + ubo[0] + lidx + gx;
                    if (out_u32[idx] != want) ++mismatches;
                }
            }
        }
    }
    check(mismatches == 0, "all 32 compute invocations produced exact expected results", mismatches);

    // Indirect dispatch test
    auto* ind = reinterpret_cast<uint32_t*>(ind_cpu);
    ind[0] = 3, ind[1] = 1, ind[2] = 1;
    P::Dispatch idp{};
    idp.indirect = {ind_off, 12};
    check(r.fb.pipe_dispatch_supported(&r.fb, st, idp), "indirect dispatch supported");
    check(r.fb.pipe_dispatch(&r.fb, st, idp), "indirect dispatch succeeds");
    r.fb.hw_wait_idle(&r.fb);
    check(r.g.st(cl::kWorkgroupCountX) == 2 && r.g.st(cl::kWorkgroupCountY) == 0 && r.g.st(cl::kWorkgroupCountZ) == 0,
          "indirect dispatch updated CL_WORKGROUP_COUNT_X/Y/Z");

    r.fb.pipe_shader_destroy(&r.fb, cs);
}

} // namespace

int main() {
    test_pre_halti_rejected();
    test_cg_shared_and_barrier();
    test_dispatch_and_simulate(kGc2000);
    test_dispatch_and_simulate(kGc7000);
    std::printf("vivante-gc compute_test: %u checks, %u failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
