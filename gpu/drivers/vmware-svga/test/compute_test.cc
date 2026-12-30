// Host unit test for VMware SVGA3D SM5 compute shader DXBC translation and pipe_dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

#include "drivers/vmware-svga/sm4.h"
#include "drivers/vmware-svga/svga.h"

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
} // namespace usr

namespace S = gpu::shader;
namespace P = gpu::pipe;
using namespace fb::svga;
using fb::FbDev;

namespace {

uint32_t g_checks = 0, g_fails = 0;
void check(bool ok, const char* what, uint64_t a = 0, uint64_t b = 0) {
    ++g_checks;
    if (!ok && ++g_fails < 40)
        std::printf("FAIL %s (0x%llx 0x%llx)\n", what, (unsigned long long)a, (unsigned long long)b);
}

inline S::Src immsrc(uint32_t idx, uint8_t swz = S::kSwzId) {
    return {S::File::kImm, swz, false, false, 0, 0, idx, S::kNoRel};
}

struct CmdRec {
    bool dx = false;
    uint32_t id = 0;
    std::vector<uint32_t> body;
};
std::vector<CmdRec> g_cmds;
std::vector<uint32_t> g_pending_words;
bool g_pending_dx = false;
std::vector<std::unique_ptr<uint8_t[]>> g_pages;
uint64_t g_next_pa = 0x10000000ull;

void flush_pending_cmd() {
    if (g_pending_words.size() < 2) return;
    CmdRec r;
    r.dx = g_pending_dx;
    r.id = abi::le32_to_cpu(g_pending_words[0]);
    const uint32_t body_bytes = abi::le32_to_cpu(g_pending_words[1]);
    r.body.resize(body_bytes / 4);
    for (uint32_t i = 0; i < body_bytes / 4 && 2 + i < g_pending_words.size(); ++i)
        r.body[i] = abi::le32_to_cpu(g_pending_words[2 + i]);
    g_cmds.push_back(std::move(r));
    g_pending_words.clear();
}

} // namespace

// Minimal stubs for cmdbuf/gb/display/query hooks so pipe.cc + mem.cc + sm4.cc run standalone
namespace fb::svga {

uint32_t port_in32(uint16_t) { return 0; }
void port_out32(uint16_t, uint32_t) {}
void host_yield() {}
uint64_t host_clock() { static uint64_t t = 0; return t += 1000; }

bool host_mem_alloc(uint32_t bytes, bool, DevMem& m) {
    const uint32_t aligned = (bytes + kPage - 1) & ~(kPage - 1);
    g_pages.emplace_back(new uint8_t[aligned]());
    m.cpu = g_pages.back().get(), m.bytes = aligned, m.shm = 1;
    m.bus.clear();
    for (uint32_t off = 0; off < aligned; off += kPage) {
        if (!m.bus.push(g_next_pa)) return false;
        g_next_pa += kPage;
    }
    return true;
}

void host_mem_free(DevMem& m) { m = {}; }

uint32_t IdPool::take() {
    for (uint32_t i = 0; i < limit; ++i) {
        if (i >= used.size() && !used.resize(i + 1)) return kInvalidId;
        if (!used[i]) return used[i] = 1, i;
    }
    return kInvalidId;
}

void IdPool::give(uint32_t id) {
    if (id < used.size()) used[id] = 0;
}

uint32_t* cmd_space(SvgaDev& d, bool dx, uint32_t words) {
    flush_pending_cmd();
    g_pending_dx = dx;
    g_pending_words.assign(words, 0);
    ++d.gb.seq_last;
    return g_pending_words.data();
}

bool cb_flush(SvgaDev& d) {
    flush_pending_cmd();
    d.gb.seq_done = d.gb.seq_last;
    return true;
}

bool cb_passed(SvgaDev& d, uint64_t seq) { return seq <= d.gb.seq_done; }
uint64_t cb_fence(SvgaDev& d) { return cb_flush(d), d.gb.seq_last; }

bool cb_wait(SvgaDev& d, uint64_t seq) {
    flush_pending_cmd();
    if (seq > d.gb.seq_done) d.gb.seq_done = d.gb.seq_last;
    return true;
}

bool cb_idle(SvgaDev& d) { return cb_flush(d); }

bool mob_create(SvgaDev& d, uint32_t bytes, Mob& out) {
    out.id = d.gb.mobs.take();
    if (out.id == kInvalidId) return false;
    return d.sys.mem_alloc(bytes, false, out.data);
}

bool mob_create_pages(SvgaDev& d, Mob& m) {
    m.id = d.gb.mobs.take();
    return m.id != kInvalidId;
}

void mob_destroy(SvgaDev& d, Mob& m) {
    if (m.id != kInvalidId) d.gb.mobs.give(m.id);
    d.sys.mem_free(m.data);
    m = {};
}

bool cotable_grow(SvgaDev& d, uint32_t type, uint32_t bytes) {
    if (type >= kCoCount) return false;
    if (d.gb.cotable[type].id == kInvalidId) {
        if (!mob_create(d, bytes, d.gb.cotable[type])) return false;
    } else {
        d.gb.cotable[type].data.bytes = bytes;
    }
    return true;
}

void display_hooks(FbDev&) {}
ResDesc color_desc(const SvgaDev&, abi::PipeFmt, uint32_t, uint32_t) { return {}; }
void query_hooks(FbDev&) {}
bool query_sync(SvgaDev&, uint32_t) { return true; }
void query_fini(SvgaDev&) {}

} // namespace fb::svga

namespace {

S::Module build_full_cs() {
    S::Module m;
    m.stage = S::Stage::kCompute;
    m.local_size[0] = 8, m.local_size[1] = 2, m.local_size[2] = 1;
    m.shared_bytes = 256;
    S::ConstBuf cb;
    cb.binding = 0, cb.vec4s = 1;
    m.cbufs.push(cb);
    m.sbuf(0, false);
    m.sbuf(1, true);
    const uint32_t in_gid = m.input(S::Sem::kGlobalId);
    const uint32_t in_wgid = m.input(S::Sem::kGroupId);
    const uint32_t in_lid = m.input(S::Sem::kLocalId);
    const uint32_t in_lidx = m.input(S::Sem::kLocalIndex);
    const uint32_t in_ng = m.input(S::Sem::kNumGroups);
    const uint32_t t_off = m.temp(), t_val = m.temp(), t_old = m.temp();
    const uint32_t imm = m.imm_u(2, 1, 0, 42);
    // t_off.x = gid.x << 2
    m.emit(S::Op::kShl, S::rdst(t_off, 1), S::isrc(in_gid, S::swz_rep(0)), immsrc(imm, S::swz_rep(0)));
    // t_val.x = u0[t_off] + cb0[0].x + wgid.x + lid.x + lidx + ng.x
    {
        S::Inst& ld = m.emit(S::Op::kLdG, S::rdst(t_val, 1), S::rsrc(t_off, S::swz_rep(0)));
        ld.unit = 0;
    }
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::csrc(0, 0, S::swz_rep(0)));
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::isrc(in_wgid, S::swz_rep(0)));
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::isrc(in_lid, S::swz_rep(0)));
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::isrc(in_lidx, S::swz_rep(0)));
    m.emit(S::Op::kIAdd, S::rdst(t_val, 1), S::rsrc(t_val, S::swz_rep(0)), S::isrc(in_ng, S::swz_rep(0)));
    // shared[lidx << 2] = t_val.x; barrier(); t_val.x = shared[lidx << 2]
    m.emit(S::Op::kShl, S::rdst(t_old, 1), S::isrc(in_lidx, S::swz_rep(0)), immsrc(imm, S::swz_rep(0)));
    m.emit(S::Op::kStS, S::Dst{S::File::kNone, 1}, S::rsrc(t_old, S::swz_rep(0)), S::rsrc(t_val, S::swz_rep(0)));
    m.emit(S::Op::kBarrier, {});
    m.emit(S::Op::kLdS, S::rdst(t_val, 1), S::rsrc(t_old, S::swz_rep(0)));
    m.emit(S::Op::kMemBar, {});
    // atomicAdd(u1[0], 1), atomicCmpXchg(u1[4], 42, 1)
    {
        S::Inst& at = m.emit(S::Op::kAtomG, S::rdst(t_old, 1), immsrc(imm, S::swz_rep(2)),
                             immsrc(imm, S::swz_rep(1)), immsrc(imm, S::swz_rep(2)));
        at.unit = 1, at.atom = S::AtomOp::kAdd;
    }
    {
        S::Inst& cx = m.emit(S::Op::kAtomG, S::rdst(t_old, 1), immsrc(imm, S::swz_rep(0)),
                             immsrc(imm, S::swz_rep(1)), immsrc(imm, S::swz_rep(3)));
        cx.unit = 1, cx.atom = S::AtomOp::kCmpXchg;
    }
    // u1[t_off] = t_val.x
    {
        S::Inst& st = m.emit(S::Op::kStG, S::Dst{S::File::kNone, 1}, S::rsrc(t_off, S::swz_rep(0)),
                             S::rsrc(t_val, S::swz_rep(0)));
        st.unit = 1;
    }
    return m;
}

void test_dxbc_compute_translation() {
    S::Module m = build_full_cs();
    check(S::validate(m), "CS IR validates");
    Sm4Key k;
    sm4_key_init(k);
    gpu::Vec<uint32_t> tok;

    // SM4 without SM5 declines compute
    k.sm5 = false;
    check(sm4_emit(m, k, tok) != nullptr, "SM4 rejects CS");

    // SM5 emits cs_5_0
    k.sm5 = true;
    const char* err = sm4_emit(m, k, tok);
    check(err == nullptr, "SM5 emits CS DXBC");
    if (err) {
        std::printf("  sm4_emit err: %s\n", err);
        return;
    }
    check(tok.size() >= 10, "non-trivial CS DXBC stream", tok.size());
    check(tok[0] == ((5u << 16) | (5u << 4) | 0u), "version token is cs_5_0 (0x00050050)", tok[0]);
    check(tok[1] == tok.size(), "token length header matches stream size", tok[1], tok.size());

    // Walk every instruction token and verify opcode framing & SM5 compute opcodes!
    bool saw_gflags_raw = false, saw_tg = false, saw_uav0 = false, saw_uav1 = false, saw_tgsm = false;
    bool saw_tid = false, saw_tgid = false, saw_tgroup = false, saw_tflat = false;
    bool saw_ld_raw = false, saw_st_raw = false, saw_iadd_atom = false, saw_cmpx_atom = false;
    bool saw_sync_all = false, saw_sync_mem = false, saw_ret = false;
    uint32_t pc = 2;
    while (pc < tok.size()) {
        const uint32_t hdr = tok[pc];
        const uint32_t opc = hdr & 0x7ffu;
        const uint32_t len = (hdr >> 24) & 0x7fu;
        check(len >= 1 && pc + len <= tok.size(), "DXBC instruction length valid", opc, len);
        if (len < 1 || pc + len > tok.size()) break;
        if (opc == 106 && (hdr & (1u << 14))) saw_gflags_raw = true;
        if (opc == 155 && len == 4 && tok[pc + 1] == 8 && tok[pc + 2] == 2 && tok[pc + 3] == 1) saw_tg = true;
        if (opc == 157 && len == 3 && ((tok[pc + 1] >> 12) & 0xffu) == 30) {
            if (tok[pc + 2] == 0) saw_uav0 = true;
            if (tok[pc + 2] == 1) saw_uav1 = true;
        }
        if (opc == 159 && len == 4 && ((tok[pc + 1] >> 12) & 0xffu) == 31 && tok[pc + 3] == 256) saw_tgsm = true;
        if (opc == 95 && len == 2) {
            const uint32_t ot = (tok[pc + 1] >> 12) & 0xffu;
            if (ot == 32) saw_tid = true;
            if (ot == 33) saw_tgid = true;
            if (ot == 34) saw_tgroup = true;
            if (ot == 36) saw_tflat = true;
        }
        if (opc == 165) saw_ld_raw = true;
        if (opc == 166) saw_st_raw = true;
        if (opc == 180) saw_iadd_atom = true;
        if (opc == 185) saw_cmpx_atom = true;
        if (opc == 190 && ((hdr >> 11) & 0xfu) == 0xfu) saw_sync_all = true;
        if (opc == 190 && ((hdr >> 11) & 0xfu) == 0xeu) saw_sync_mem = true;
        if (opc == 62) saw_ret = true;
        pc += len;
    }
    check(pc == tok.size(), "DXBC stream walks cleanly to end");
    check(saw_gflags_raw, "dcl_globalFlags enableRawAndStructuredBuffers");
    check(saw_tg, "dcl_thread_group 8, 2, 1");
    check(saw_uav0 && saw_uav1, "dcl_uav_raw u0 and u1");
    check(saw_tgsm, "dcl_tgsm_raw g0, 256");
    check(saw_tid && saw_tgid && saw_tgroup && saw_tflat, "dcl_input vThreadID/GroupID/InGroup/Flattened");
    check(saw_ld_raw && saw_st_raw, "ld_raw and store_raw emitted");
    check(saw_iadd_atom && saw_cmpx_atom, "imm_atomic_iadd and imm_atomic_cmp_exch emitted");
    check(saw_sync_all && saw_sync_mem, "sync (barrier + membar) emitted");
    check(saw_ret, "ret emitted");

    // Validation rejections
    m.shared_bytes = 65536;
    check(sm4_emit(m, k, tok) != nullptr, "shared > 32 KiB rejected");
    m.shared_bytes = 256;
    m.local_size[0] = 2048;
    check(sm4_emit(m, k, tok) != nullptr, "workgroup > 1024 rejected");
}

void init_dev(SvgaDev& d, bool sm5) {
    d = SvgaDev{};
    d.gb.ready = true, d.gb.cid = 1, d.gb.cap2 = kCap2Dx2 | kCap2Dx3;
    d.gb.mobs.limit = 1024, d.gb.surfaces.limit = 1024;
    d.gb.devcaps.resize(kDevCapMax);
    for (uint32_t& v : d.gb.devcaps) v = 0;
    d.gb.devcaps[kDevCap3d] = 1, d.gb.devcaps[kDevCapDxContext] = 1, d.gb.devcaps[kDevCapSm41] = 1;
    d.gb.devcaps[kDevCapSm5] = sm5 ? 1u : 0u;
    d.gb.devcaps[kDevCapMaxTextureWidth] = 8192;
    mem_init(d);
    pipe_hooks(d.base);
}

const CmdRec* find_cmd(uint32_t id, size_t start = 0) {
    flush_pending_cmd();
    for (size_t i = start; i < g_cmds.size(); ++i)
        if (g_cmds[i].id == id) return &g_cmds[i];
    return nullptr;
}

void test_svga_pipe_dispatch() {
    // 1. SM4-only device: no compute advertised, no dispatch hooks
    {
        auto dev = std::make_unique<SvgaDev>();
        g_cmds.clear();
        init_dev(*dev, false);
        abi::PipeCaps caps{};
        dev->base.pipe_caps(&dev->base, caps);
        check(!(caps.features & abi::kPipeFeatCompute), "SM4-only: no kPipeFeatCompute");
        check(dev->base.pipe_dispatch == nullptr && dev->base.pipe_dispatch_supported == nullptr,
              "SM4-only: dispatch hooks null");
        S::Module m = build_full_cs();
        check(dev->base.pipe_shader_create(&dev->base, m) == nullptr, "SM4-only: CS create rejected");
        pipe_fini(*dev);
    }

    // 2. SM5 device: full compute dispatch pipeline
    {
        auto dev = std::make_unique<SvgaDev>();
        g_cmds.clear();
        init_dev(*dev, true);
        FbDev& fb = dev->base;
        abi::PipeCaps caps{};
        fb.pipe_caps(&fb, caps);
        check(caps.level == static_cast<uint32_t>(abi::PipeLevel::kSm4), "SM5: PipeLevel::kSm4");
        check((caps.features & abi::kPipeFeatCompute) != 0, "SM5: kPipeFeatCompute advertised");
        check(caps.max_cs_threads == 1024 && caps.max_cs_shared == 32768 && caps.max_cs_storage_bufs == kSm5Uavs,
              "SM5: CS caps populated");
        check(fb.pipe_dispatch && fb.pipe_dispatch_supported, "SM5: dispatch hooks wired");

        S::Module m = build_full_cs();
        P::Shader* cs = fb.pipe_shader_create(&fb, m);
        check(cs != nullptr, "SM5: CS shader created");
        if (!cs) {
            pipe_fini(*dev);
            return;
        }

        uint8_t *b0_cpu = nullptr, *b1_cpu = nullptr, *ind_cpu = nullptr;
        uint64_t b0_off = 0, b1_off = 0, ind_off = 0;
        check(fb.hw_sys_take(&fb, 4096, b0_off, b0_cpu), "alloc SSBO 0");
        check(fb.hw_sys_take(&fb, 4096, b1_off, b1_cpu), "alloc SSBO 1");
        check(fb.hw_sys_take(&fb, 4096, ind_off, ind_cpu), "alloc indirect BO");

        const uint32_t ubo[4] = {11, 22, 33, 44};
        P::State st{};
        st.cs = cs, st.cs_ir = &m;
        st.cb[P::kStageCs][0].cpu = reinterpret_cast<const uint8_t*>(ubo);
        st.cb[P::kStageCs][0].bytes = sizeof(ubo);

        P::Dispatch dp{};
        dp.groups[0] = 4, dp.groups[1] = 3, dp.groups[2] = 2;
        check(!fb.pipe_dispatch_supported(&fb, st, dp), "unbound SSBO declined");

        st.sbuf[0] = {b0_off + 2, 256};
        st.sbuf[1] = {b1_off, 256};
        check(!fb.pipe_dispatch_supported(&fb, st, dp), "misaligned SSBO declined");

        st.sbuf[0] = {b0_off, 256};
        st.sbuf[1] = {b1_off, 256};
        check(fb.pipe_dispatch_supported(&fb, st, dp), "valid dispatch supported");

        // Direct dispatch
        flush_pending_cmd();
        g_cmds.clear();
        check(fb.pipe_dispatch(&fb, st, dp), "direct DXDispatch succeeds");
        const CmdRec* def_surf = find_cmd(kCmdDefineGbSurfaceV3);
        check(def_surf && def_surf->body.size() >= 3 &&
              (def_surf->body[2] & (kSurfBindUaviewHi | kSurfBindRawViewsHi)) == (kSurfBindUaviewHi | kSurfBindRawViewsHi),
              "DEFINE_GB_SURFACE_V3 has BIND_UAVIEW | BIND_RAW_VIEWS");
        const CmdRec* def_sh = find_cmd(kCmdDxDefineShader);
        check(def_sh && def_sh->dx && def_sh->body.size() >= 2 && def_sh->body[1] == kShaderCs,
              "DXDefineShader emitted with kShaderCs (6)");
        const CmdRec* def_uav = find_cmd(kCmdDxDefineUaView);
        check(def_uav && def_uav->dx && def_uav->body.size() >= 7 &&
              def_uav->body[2] == kFmtR32Typeless && def_uav->body[3] == kResBuffer && def_uav->body[6] == kUaBufferRaw,
              "DXDefineUAView emitted with R32_TYPELESS, BUFFER, RAW");
        const CmdRec* set_sh = find_cmd(kCmdDxSetShader);
        check(set_sh && set_sh->dx && set_sh->body.size() >= 2 && set_sh->body[1] == kShaderCs,
              "DXSetShader emitted with kShaderCs (6)");
        const CmdRec* set_uav = find_cmd(kCmdDxSetCsUaViews);
        check(set_uav && set_uav->dx && set_uav->body.size() == 3 && set_uav->body[0] == 0,
              "DXSetCSUAViews emitted for u0..u1");
        const CmdRec* disp = find_cmd(kCmdDxDispatch);
        check(disp && disp->dx && disp->body.size() == 3 &&
              disp->body[0] == 4 && disp->body[1] == 3 && disp->body[2] == 2,
              "DXDispatch emitted with (4, 3, 2)");

        // Sync readback triggers READBACK_GB_SURFACE on UAV buffer
        flush_pending_cmd();
        g_cmds.clear();
        check(fb.hw_sync_read(&fb, b1_off, 0, 0, 1, 1), "hw_sync_read succeeds after dispatch");
        check(find_cmd(kCmdReadbackGbSurface) != nullptr, "hw_sync_read emitted READBACK_GB_SURFACE for dirty UAV");

        // Indirect dispatch
        auto* ind = reinterpret_cast<uint32_t*>(ind_cpu);
        ind[0] = 5, ind[1] = 2, ind[2] = 1;
        P::Dispatch idp{};
        idp.indirect = {ind_off, 12};
        check(fb.pipe_dispatch_supported(&fb, st, idp), "indirect dispatch supported");
        flush_pending_cmd();
        g_cmds.clear();
        check(fb.pipe_dispatch(&fb, st, idp), "DXDispatchIndirect succeeds");
        const CmdRec* idisp = find_cmd(kCmdDxDispatchIndirect);
        check(idisp && idisp->dx && idisp->body.size() == 2 && idisp->body[1] == 0,
              "DXDispatchIndirect emitted with byte offset 0");

        fb.pipe_shader_destroy(&fb, cs);
        fb.hw_sys_give(&fb, b0_off);
        fb.hw_sys_give(&fb, b1_off);
        fb.hw_sys_give(&fb, ind_off);
        pipe_fini(*dev);
    }
}

} // namespace

int main() {
    test_dxbc_compute_translation();
    test_svga_pipe_dispatch();
    std::printf("vmware-svga compute_test: %u checks, %u failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
