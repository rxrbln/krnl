// Host test suite for AMD R600/R700 (TeraScale 1) compute shader compiler & SQ execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "sq.h"
#include "drivers/amd-r600/compile.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

namespace S = gpu::shader;
namespace E = emu::r600;
using fb::r600::CompileOptions;
using fb::r600::ShaderInfo;
using fb::r600::isa::Chip;
using S::File;
using S::Op;
using S::Sem;

constexpr uint8_t kX = S::swz_rep(0), kY = S::swz_rep(1), kZ = S::swz_rep(2), kW = S::swz_rep(3);

int g_pass = 0, g_fail = 0;

void check(bool ok, const char* msg) {
    if (ok) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("FAIL: %s\n", msg);
    }
}

uint32_t f2u(float f) { return std::bit_cast<uint32_t>(f); }
float u2f(uint32_t u) { return std::bit_cast<float>(u); }

// Helper to compile a compute module and execute all threads on the R600/R700 SQ emulator.
struct CsRun {
    Chip chip = Chip::kR600;
    uint32_t groups[3] = {1, 1, 1};
    std::vector<uint32_t> sbuf[4]; // input/output dword arrays
    std::vector<uint32_t> ubo0;    // optional constant buffer 0 (vec4s * 4 dwords)
    ShaderInfo info;
    std::vector<std::string> errs;
    std::string compile_err;
};

bool run_compute(const S::Module& m, CsRun& r) {
    CompileOptions co;
    co.chip = r.chip;
    co.sbuf_resource_base = 0;
    co.tex_resource_base = 17;
    co.cbuf_resource_base = 33;

    fb::r600::isa::Program prog(r.chip);
    const char* err = fb::r600::compile(m, co, prog, r.info);
    if (err) {
        r.compile_err = err;
        return false;
    }

    const uint32_t lx = m.local_size[0] ? m.local_size[0] : 1u;
    const uint32_t ly = m.local_size[1] ? m.local_size[1] : 1u;
    const uint32_t lz = m.local_size[2] ? m.local_size[2] : 1u;
    const uint32_t lsize = lx * ly * lz;
    const uint32_t total = r.groups[0] * r.groups[1] * r.groups[2] * lsize;

    // Virtual memory layout:
    // 0x001000: shader bytecode
    // 0x020000: UBO 0 (if used)
    // 0x030000: driver constants (groups.xyz, local_size)
    // 0x040000 + b * 0x10000: storage buffers 0..3 (read resources)
    std::vector<uint8_t> mem(0x100000, 0);
    if (prog.size() * 4 + 0x1000 > 0x20000) {
        r.compile_err = "program too large";
        return false;
    }
    std::memcpy(&mem[0x1000], prog.data(), prog.size() * 4);

    uint64_t cbuf[16] = {};
    uint32_t cbuf_lines[16] = {};
    for (const fb::r600::ConstPlace& cp : r.info.consts) {
        if (cp.binding == 0 && !r.ubo0.empty()) {
            const size_t bytes = std::min(r.ubo0.size() * 4, size_t(0x10000));
            std::memcpy(&mem[0x20000], r.ubo0.data(), bytes);
            cbuf[cp.bank] = 0x20000;
            cbuf_lines[cp.bank] = (cp.vec4s + 15) / 16;
        }
    }
    if (r.info.driver_vec4s) {
        uint32_t drv[8] = {r.groups[0], r.groups[1], r.groups[2], lx, ly, lz, lx * ly, lsize};
        std::memcpy(&mem[0x30000], drv, sizeof(drv));
        cbuf[r.info.driver_bank] = 0x30000;
        cbuf_lines[r.info.driver_bank] = (r.info.driver_vec4s + 15) / 16;
    }

    std::vector<uint32_t> res(64 * 7, 0);
    for (uint32_t b = 0; b < 4; ++b) {
        if (r.sbuf[b].empty()) continue;
        const uint64_t base = 0x40000 + uint64_t(b) * 0x10000;
        const size_t bytes = r.sbuf[b].size() * 4;
        std::memcpy(&mem[base], r.sbuf[b].data(), bytes);
        uint32_t* w = &res[(co.sbuf_resource_base + b) * 7];
        w[0] = uint32_t(base);
        w[1] = uint32_t(bytes - 1);
        w[2] = uint32_t((base >> 32) & 0xff) | (4u << 8); // stride = 4 bytes
        w[6] = 3u << 30;
    }
    for (const fb::r600::ConstPlace& cp : r.info.consts) {
        if (cp.rel) {
            uint32_t* w = &res[(co.cbuf_resource_base + cp.bank) * 7];
            w[0] = uint32_t(cbuf[cp.bank]);
            w[1] = cp.vec4s * 16u - 1;
            w[2] = 16u << 8;
            w[6] = 3u << 30;
        }
    }

    E::Stage st;
    st.family = r.chip == Chip::kR700 ? E::Family::kR700 : E::Family::kR600;
    st.pixel = false;
    st.start = 0x1000;
    st.gprs = r.info.gprs;
    st.stack = r.info.stack_entries(4);
    st.clause_temps = 4;
    st.dx9_consts = false;
    st.cbuf = cbuf;
    st.cbuf_size = cbuf_lines;
    st.res = res.data();
    st.nres = 64;
    st.mem.at = [&](uint64_t a, uint64_t n) -> uint8_t* { return a + n <= mem.size() ? &mem[a] : nullptr; };
    st.stream = [&](uint32_t buf, uint32_t dword, uint32_t /*lane*/, uint32_t val) {
        if (buf < 4 && dword < r.sbuf[buf].size()) r.sbuf[buf][dword] = val;
    };
    st.error = [&](const std::string& s) { r.errs.push_back(s); };

    // Execute in wavefronts of up to 64 invocations (R0.x = global linear invocation ID)
    for (uint32_t base_id = 0; base_id < total; base_id += 64) {
        const uint32_t n = std::min(64u, total - base_id);
        E::Lanes lanes;
        lanes.resize(n);
        for (uint32_t l = 0; l < n; ++l) lanes.reg(l, 0)[0] = base_id + l;
        E::run(st, lanes);
    }
    return r.errs.empty();
}

// ------------------------------------------------------------------ 1. 3D ID calculation (pow2 + non-pow2 + unit)

void test_ids(Chip chip, uint32_t lx, uint32_t ly, uint32_t lz, uint32_t gx, uint32_t gy, uint32_t gz, const char* tag) {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = lx, m.local_size[1] = ly, m.local_size[2] = lz;
    m.temps = 4;
    // Inputs: 0=GlobalId, 1=LocalId, 2=GroupId, 3=LocalIndex, 4=NumGroups
    m.input(Sem::kGlobalId);
    m.input(Sem::kLocalId);
    m.input(Sem::kGroupId);
    m.input(Sem::kLocalIndex);
    m.input(Sem::kNumGroups);
    for (uint8_t b = 0; b < 4; ++b) m.sbuf(b, true);

    const uint32_t sx = gx * lx, sxy = sx * gy * ly;
    m.imm_u(sx, sxy, 16, 0);
    // t0.x = global.x + global.y * sx + global.z * sxy
    m.emit(Op::kIMul, S::rdst(0, 0x1), S::isrc(0, kY), S::msrc(0, kX));
    m.emit(Op::kIAdd, S::rdst(0, 0x1), S::rsrc(0, kX), S::isrc(0, kX));
    m.emit(Op::kIMul, S::rdst(0, 0x2), S::isrc(0, kZ), S::msrc(0, kY));
    m.emit(Op::kIAdd, S::rdst(0, 0x1), S::rsrc(0, kX), S::rsrc(0, kY));
    // t1.x = t0.x * 16 (byte offset for vec4)
    m.emit(Op::kIMul, S::rdst(1, 0x1), S::rsrc(0, kX), S::msrc(0, kZ));
    // sbuf[0][t1.x] = vec4(GlobalId.xyz, LocalIndex.x)
    m.emit(Op::kMov, S::rdst(2, 0x7), S::isrc(0));
    m.emit(Op::kMov, S::rdst(2, 0x8), S::isrc(3, kX));
    { auto& i = m.emit(Op::kStG, S::rdst(0, 0xf), S::rsrc(1, kX), S::rsrc(2)); i.unit = 0; }
    // sbuf[1][t1.x] = LocalId.xyzw
    { auto& i = m.emit(Op::kStG, S::rdst(0, 0xf), S::rsrc(1, kX), S::isrc(1)); i.unit = 1; }
    // sbuf[2][t1.x] = GroupId.xyzw
    { auto& i = m.emit(Op::kStG, S::rdst(0, 0xf), S::rsrc(1, kX), S::isrc(2)); i.unit = 2; }
    // sbuf[3][t1.x] = NumGroups.xyzw
    { auto& i = m.emit(Op::kStG, S::rdst(0, 0xf), S::rsrc(1, kX), S::isrc(4)); i.unit = 3; }
    m.emit(Op::kRet);

    const uint32_t total = gx * gy * gz * lx * ly * lz;
    CsRun run;
    run.chip = chip;
    run.groups[0] = gx, run.groups[1] = gy, run.groups[2] = gz;
    for (uint32_t b = 0; b < 4; ++b) run.sbuf[b].assign(total * 4, 0xdeadbeefu);

    const bool ok = run_compute(m, run);
    if (!ok) {
        std::printf("  %s compile_err='%s' errs=%zu\n", tag, run.compile_err.c_str(), run.errs.size());
        for (const auto& e : run.errs) std::printf("    emu: %s\n", e.c_str());
    }
    check(ok, tag);
    check(run.info.cs_has_ids, "IDs: cs_has_ids set");
    check(run.info.sbuf_writes == 0xfu, "IDs: sbuf_writes == 0xf");
    check(run.info.sbuf_reads == 0u, "IDs: sbuf_reads == 0");

    bool all_match = true;
    for (uint32_t gz_i = 0; gz_i < gz; ++gz_i)
        for (uint32_t gy_i = 0; gy_i < gy; ++gy_i)
            for (uint32_t gx_i = 0; gx_i < gx; ++gx_i)
                for (uint32_t lz_i = 0; lz_i < lz; ++lz_i)
                    for (uint32_t ly_i = 0; ly_i < ly; ++ly_i)
                        for (uint32_t lx_i = 0; lx_i < lx; ++lx_i) {
                            const uint32_t gix = gx_i * lx + lx_i;
                            const uint32_t giy = gy_i * ly + ly_i;
                            const uint32_t giz = gz_i * lz + lz_i;
                            const uint32_t lidx = lz_i * ly * lx + ly_i * lx + lx_i;
                            const uint32_t idx = (gix + giy * sx + giz * sxy) * 4;
                            if (run.sbuf[0][idx + 0] != gix || run.sbuf[0][idx + 1] != giy ||
                                run.sbuf[0][idx + 2] != giz || run.sbuf[0][idx + 3] != lidx ||
                                run.sbuf[1][idx + 0] != lx_i || run.sbuf[1][idx + 1] != ly_i ||
                                run.sbuf[1][idx + 2] != lz_i ||
                                run.sbuf[2][idx + 0] != gx_i || run.sbuf[2][idx + 1] != gy_i ||
                                run.sbuf[2][idx + 2] != gz_i ||
                                run.sbuf[3][idx + 0] != gx || run.sbuf[3][idx + 1] != gy ||
                                run.sbuf[3][idx + 2] != gz) {
                                all_match = false;
                            }
                        }
    check(all_match, tag);
}

// ------------------------------------------------------------------ 2. Float + UBO vector SAXPY (kLdG + UBO + kStG)

void test_saxpy(Chip chip) {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = 16, m.local_size[1] = 1, m.local_size[2] = 1;
    m.temps = 4;
    m.input(Sem::kGlobalId);
    m.cbuf(0, 1); // c0.x = alpha, c0.y = beta
    for (uint8_t b = 0; b < 3; ++b) m.sbuf(b, b == 2);
    m.imm_u(4, 0, 0, 0);

    m.emit(Op::kIMul, S::rdst(0, 0x1), S::isrc(0, kX), S::msrc(0, kX));
    { auto& i = m.emit(Op::kLdG, S::rdst(1, 0x1), S::rsrc(0, kX)); i.unit = 0; }
    { auto& i = m.emit(Op::kLdG, S::rdst(2, 0x1), S::rsrc(0, kX)); i.unit = 1; }
    m.emit(Op::kMad, S::rdst(3, 0x1), S::rsrc(1, kX), S::csrc(0, 0, kX), S::rsrc(2, kX));
    m.emit(Op::kAdd, S::rdst(3, 0x1), S::rsrc(3, kX), S::csrc(0, 0, kY));
    { auto& i = m.emit(Op::kStG, S::rdst(0, 0x1), S::rsrc(0, kX), S::rsrc(3)); i.unit = 2; }
    m.emit(Op::kRet);

    const uint32_t N = 64;
    CsRun run;
    run.chip = chip;
    run.groups[0] = 4, run.groups[1] = 1, run.groups[2] = 1;
    run.ubo0 = {f2u(2.5f), f2u(-1.25f), 0, 0};
    run.sbuf[0].resize(N);
    run.sbuf[1].resize(N);
    run.sbuf[2].assign(N, 0);
    for (uint32_t i = 0; i < N; ++i) {
        run.sbuf[0][i] = f2u(float(i) * 0.5f);
        run.sbuf[1][i] = f2u(float(N - i));
    }
    const bool ok = run_compute(m, run);
    check(ok, chip == Chip::kR600 ? "R600 SAXPY run" : "R700 SAXPY run");
    check(run.info.sbuf_reads == 0x3u && run.info.sbuf_writes == 0x4u, "SAXPY sbuf masks");
    bool match = true;
    for (uint32_t i = 0; i < N; ++i) {
        const float exp = (float(i) * 0.5f) * 2.5f + float(N - i) - 1.25f;
        const float got = u2f(run.sbuf[2][i]);
        if (std::fabs(got - exp) > 1e-4f) match = false;
    }
    check(match, chip == Chip::kR600 ? "R600 SAXPY values" : "R700 SAXPY values");
}

// ------------------------------------------------------------------ 3. In-place RMW + partial mask + kMemBar + If/Loop

void test_rmw_flow(Chip chip) {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = 8, m.local_size[1] = 1, m.local_size[2] = 1;
    m.temps = 5;
    m.input(Sem::kGlobalId);
    m.sbuf(0, true);
    m.imm_u(16, 1, 0, 100);

    // t0.x = gid.x * 16 (vec4 byte offset)
    m.emit(Op::kIMul, S::rdst(0, 0x1), S::isrc(0, kX), S::msrc(0, kX));
    // t1 = sbuf0[t0.x] (vec4)
    { auto& i = m.emit(Op::kLdG, S::rdst(1, 0xf), S::rsrc(0, kX)); i.unit = 0; }
    // t2.x = gid.x & 1
    m.emit(Op::kAnd, S::rdst(2, 0x1), S::isrc(0, kX), S::msrc(0, kY));
    // if (t2.x != 0) { sum = 0; k = 0; loop { if (k >= t1.x) break; sum += k; k += 1; } t1.z = sum; } else { t1.z = t1.y + 100; }
    m.emit(Op::kIf, {}, S::rsrc(2, kX));
    m.emit(Op::kMov, S::rdst(3, 0x3), S::msrc(0, kZ));
    m.emit(Op::kLoop);
    m.emit(Op::kUGe, S::rdst(4, 0x1), S::rsrc(3, kY), S::rsrc(1, kX));
    m.emit(Op::kIf, {}, S::rsrc(4, kX));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, S::rdst(3, 0x1), S::rsrc(3, kX), S::rsrc(3, kY));
    m.emit(Op::kIAdd, S::rdst(3, 0x2), S::rsrc(3, kY), S::msrc(0, kY));
    m.emit(Op::kEndLoop);
    m.emit(Op::kMov, S::rdst(1, 0x4), S::rsrc(3, kX));
    m.emit(Op::kElse);
    m.emit(Op::kIAdd, S::rdst(1, 0x4), S::rsrc(1, kY), S::msrc(0, kW));
    m.emit(Op::kEndIf);
    m.emit(Op::kMemBar);
    // Store ONLY .z (mask 0x4) back into sbuf0[t0.x] — leaves .x, .y, .w untouched!
    { auto& i = m.emit(Op::kStG, S::rdst(0, 0x4), S::rsrc(0, kX), S::rsrc(1)); i.unit = 0; }
    m.emit(Op::kRet);

    const uint32_t N = 16;
    CsRun run;
    run.chip = chip;
    run.groups[0] = 2, run.groups[1] = 1, run.groups[2] = 1;
    run.sbuf[0].resize(N * 4);
    for (uint32_t i = 0; i < N; ++i) {
        run.sbuf[0][i * 4 + 0] = i + 2;
        run.sbuf[0][i * 4 + 1] = i * 7;
        run.sbuf[0][i * 4 + 2] = 0x55555555u;
        run.sbuf[0][i * 4 + 3] = 0xaaaa0000u | i;
    }
    const bool ok = run_compute(m, run);
    check(ok, chip == Chip::kR600 ? "R600 RMW+flow run" : "R700 RMW+flow run");
    check(run.info.sbuf_reads == 0x1u && run.info.sbuf_writes == 0x1u, "RMW sbuf masks");
    bool match = true;
    for (uint32_t i = 0; i < N; ++i) {
        const uint32_t n = i + 2;
        const uint32_t exp_z = (i & 1) ? (n * (n - 1) / 2) : (i * 7 + 100);
        if (run.sbuf[0][i * 4 + 0] != n || run.sbuf[0][i * 4 + 1] != i * 7 ||
            run.sbuf[0][i * 4 + 2] != exp_z || run.sbuf[0][i * 4 + 3] != (0xaaaa0000u | i))
            match = false;
    }
    check(match, chip == Chip::kR600 ? "R600 RMW+flow values" : "R700 RMW+flow values");
}

// ------------------------------------------------------------------ 4. Clean rejection of unsupported compute features

void test_declines() {
    auto compile_cs = [](const S::Module& m) -> const char* {
        CompileOptions co;
        fb::r600::isa::Program p(Chip::kR600);
        ShaderInfo info;
        return fb::r600::compile(m, co, p, info);
    };

    // Shared memory
    {
        S::Module m; m.stage = S::Stage::kCompute; m.shared_bytes = 64;
        m.emit(Op::kRet);
        check(compile_cs(m) != nullptr, "decline shared_bytes > 0");
    }
    // Workgroup barrier
    {
        S::Module m; m.stage = S::Stage::kCompute;
        m.emit(Op::kBarrier);
        m.emit(Op::kRet);
        check(compile_cs(m) != nullptr, "decline Op::kBarrier");
    }
    // Atomics
    {
        S::Module m; m.stage = S::Stage::kCompute; m.temps = 2;
        m.sbuf(0, true);
        auto& a = m.emit(Op::kAtomG, S::rdst(0, 0x1), S::rsrc(1, kX), S::rsrc(1, kY), S::rsrc(1, kZ));
        a.unit = 0;
        m.emit(Op::kRet);
        check(compile_cs(m) != nullptr, "decline Op::kAtomG");
    }
    // Storage buffer binding >= 4
    {
        S::Module m; m.stage = S::Stage::kCompute; m.temps = 1;
        m.sbuf(4, true);
        m.emit(Op::kRet);
        check(compile_cs(m) != nullptr, "decline sbuf binding >= 4");
    }
}

} // namespace

int main() {
    for (Chip chip : {Chip::kR600, Chip::kR700}) {
        test_ids(chip, 4, 2, 2, 3, 2, 2, chip == Chip::kR600 ? "R600 IDs pow2 4x2x2" : "R700 IDs pow2 4x2x2");
        test_ids(chip, 3, 5, 2, 2, 3, 2, chip == Chip::kR600 ? "R600 IDs non-pow2 3x5x2" : "R700 IDs non-pow2 3x5x2");
        test_ids(chip, 1, 1, 1, 5, 3, 2, chip == Chip::kR600 ? "R600 IDs unit 1x1x1" : "R700 IDs unit 1x1x1");
        test_saxpy(chip);
        test_rmw_flow(chip);
    }
    test_declines();
    std::printf("amd-r600 compute test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
