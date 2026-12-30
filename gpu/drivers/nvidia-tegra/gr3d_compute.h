// NVIDIA Tegra20/30 GR3D compute lowering & fullscreen-quad GPGPU dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nvidia-tegra/gr3d_draw.h"

namespace fb::tegra::gr3d {

namespace detail_cs {

namespace P = gpu::pipe;
namespace S = gpu::shader;

inline S::Src cs_remap_src(const S::Src& s, const gpu::Vec<uint32_t>& in_map) {
    if (s.file != S::File::kInput) return s;
    S::Src r = s;
    r.file = S::File::kTemp;
    r.index = in_map[s.index];
    return r;
}

inline bool lower_compute_to_fs(const S::Module& cs, S::Module& fs, ShaderObj::CsInfo& info, const char** why) {
    info = {};
    fs = S::Module{};
    if (cs.stage != S::Stage::kCompute) return *why = "not compute stage", false;
    if (!cs.outputs.empty()) return *why = "compute outputs", false;
    if (!cs.images.empty()) return *why = "compute images unsupported on GR3D", false;
    if (cs.shared_bytes) return *why = "shared memory unsupported on GR3D", false;
    const uint32_t lx = cs.local_size[0] ? cs.local_size[0] : 1u;
    const uint32_t ly = cs.local_size[1] ? cs.local_size[1] : 1u;
    const uint32_t lz = cs.local_size[2] ? cs.local_size[2] : 1u;
    if (lz != 1 || lx > 256 || ly > 256 || lx * ly > 256) return *why = "compute workgroup size", false;
    info.local[0] = lx, info.local[1] = ly, info.local[2] = lz;

    // Validate ops and collect output storage buffer bindings (up to fp::kMaxRts)
    for (const S::Inst& in : cs.code) {
        if (in.op == S::Op::kBarrier || in.op == S::Op::kMemBar) return *why = "barriers unsupported on GR3D", false;
        if (in.op == S::Op::kLdS || in.op == S::Op::kStS || in.op == S::Op::kAtomS || in.op == S::Op::kAtomG ||
            in.op == S::Op::kLdG || in.op == S::Op::kLdImg || in.op == S::Op::kStImg || in.op == S::Op::kAtomImg)
            return *why = "memory op unsupported on GR3D", false;
        if (in.op == S::Op::kStG) {
            bool seen = false;
            for (uint32_t k = 0; k < info.nouts; ++k) seen |= info.out_sbuf[k] == in.unit;
            if (!seen) {
                if (info.nouts >= fp::kMaxRts) return *why = "too many compute output buffers", false;
                info.out_sbuf[info.nouts++] = in.unit;
            }
        }
    }
    if (!info.nouts) return *why = "compute shader has no storage output", false;

    // GR3D FP uses constant buffer 0 only; place the 2 driver param vec4s after the user's cb0 vec4s
    uint32_t cb0_vec4s = 0;
    for (const S::ConstBuf& c : cs.cbufs) {
        if (c.binding != 0) return *why = "compute cbuf other than 0 unsupported on GR3D", false;
        cb0_vec4s = c.vec4s;
    }
    if (cb0_vec4s + 2u > 128u) return *why = "too many compute constants", false;
    info.drv_cb = static_cast<uint16_t>(cb0_vec4s); // vec4 offset inside cb[0]

    fs.stage = S::Stage::kFragment;
    if (!fs.samplers.append(cs.samplers.data(), cs.samplers.size()) ||
        !fs.imm.append(cs.imm.data(), cs.imm.size()) ||
        !fs.arrays.append(cs.arrays.data(), cs.arrays.size()))
        return *why = "out of memory", false;
    S::ConstBuf dcb;
    dcb.binding = 0, dcb.vec4s = cb0_vec4s + 2u;
    if (!fs.cbufs.push(dcb)) return *why = "out of memory", false;
    fs.temps = cs.temps;

    gpu::Vec<uint32_t> in_map;
    if (!in_map.resize(cs.inputs.size())) return *why = "out of memory", false;
    bool need_fc = false;
    for (size_t i = 0; i < cs.inputs.size(); ++i) {
        const S::Sem sem = cs.inputs[i].sem;
        if (sem != S::Sem::kGlobalId && sem != S::Sem::kGroupId && sem != S::Sem::kLocalId &&
            sem != S::Sem::kLocalIndex && sem != S::Sem::kNumGroups)
            return *why = "compute input", false;
        if (sem != S::Sem::kNumGroups) need_fc = true;
        in_map[i] = fs.temp();
    }
    const uint32_t in_fc = need_fc ? fs.input(S::Sem::kFragCoord) : 0u;
    uint32_t out_idx[fp::kMaxRts] = {};
    for (uint32_t k = 0; k < info.nouts; ++k) out_idx[k] = fs.output(S::Sem::kColor, static_cast<uint8_t>(k));

    // Prologue: derive compute IDs from FragCoord.xy and driver slots in cb[0][cb0_vec4s..+1]
    // c[0][cb0_vec4s + 0] = (lx, ly, gx, gy), c[0][cb0_vec4s + 1] = (1/lx, 1/ly, 0, 1)
    uint32_t t_gid_f = 0, t_wg_f = 0, t_lid_f = 0;
    if (need_fc) {
        t_gid_f = fs.temp();
        t_wg_f = fs.temp();
        t_lid_f = fs.temp();
        // t_gid_f.xy = floor(FragCoord.xy), .z = 0
        fs.emit(S::Op::kFloor, S::rdst(t_gid_f, 0x3), S::isrc(in_fc));
        fs.emit(S::Op::kMov, S::rdst(t_gid_f, 0x4), S::csrc(0, cb0_vec4s + 1, S::swz_rep(2)));
        // t_wg_f.xy = floor(t_gid_f.xy * (1/lx, 1/ly)), .z = 0
        fs.emit(S::Op::kMul, S::rdst(t_wg_f, 0x3), S::rsrc(t_gid_f), S::csrc(0, cb0_vec4s + 1));
        fs.emit(S::Op::kFloor, S::rdst(t_wg_f, 0x3), S::rsrc(t_wg_f));
        fs.emit(S::Op::kMov, S::rdst(t_wg_f, 0x4), S::csrc(0, cb0_vec4s + 1, S::swz_rep(2)));
        // t_lid_f.xy = t_gid_f.xy - t_wg_f.xy * (lx, ly), .z = 0
        const uint32_t t_prod = fs.temp();
        fs.emit(S::Op::kMul, S::rdst(t_prod, 0x3), S::rsrc(t_wg_f), S::csrc(0, cb0_vec4s));
        S::Src neg_prod = S::rsrc(t_prod);
        neg_prod.neg = true;
        fs.emit(S::Op::kAdd, S::rdst(t_lid_f, 0x3), S::rsrc(t_gid_f), neg_prod);
        fs.emit(S::Op::kMov, S::rdst(t_lid_f, 0x4), S::csrc(0, cb0_vec4s + 1, S::swz_rep(2)));
    }
    for (size_t i = 0; i < cs.inputs.size(); ++i) {
        const S::Sem sem = cs.inputs[i].sem;
        const uint32_t dst_t = in_map[i];
        if (sem == S::Sem::kGlobalId) {
            fs.emit(S::Op::kF2I, S::rdst(dst_t, 0x7), S::rsrc(t_gid_f));
        } else if (sem == S::Sem::kGroupId) {
            fs.emit(S::Op::kF2I, S::rdst(dst_t, 0x7), S::rsrc(t_wg_f));
        } else if (sem == S::Sem::kLocalId) {
            fs.emit(S::Op::kF2I, S::rdst(dst_t, 0x7), S::rsrc(t_lid_f));
        } else if (sem == S::Sem::kLocalIndex) {
            const uint32_t t = fs.temp();
            fs.emit(S::Op::kMad, S::rdst(t, 0x1), S::rsrc(t_lid_f, S::swz_rep(1)),
                    S::csrc(0, cb0_vec4s, S::swz_rep(0)), S::rsrc(t_lid_f, S::swz_rep(0)));
            fs.emit(S::Op::kF2I, S::rdst(dst_t, 0x1), S::rsrc(t, S::swz_rep(0)));
        } else if (sem == S::Sem::kNumGroups) {
            fs.emit(S::Op::kF2I, S::rdst(dst_t, 0x3), S::csrc(0, cb0_vec4s, S::swz(2, 3, 2, 3)));
            fs.emit(S::Op::kF2I, S::rdst(dst_t, 0x4), S::csrc(0, cb0_vec4s + 1, S::swz_rep(3)));
        }
    }

    // Rewrite body instructions; kStG writes into RT slot color output
    for (const S::Inst& in : cs.code) {
        if (in.op == S::Op::kStG) {
            uint32_t slot = 0;
            for (uint32_t k = 0; k < info.nouts; ++k)
                if (info.out_sbuf[k] == in.unit) slot = k;
            fs.emit(S::Op::kMov, S::odst(out_idx[slot], in.dst.mask), cs_remap_src(in.src[1], in_map));
            continue;
        }
        S::Inst copy = in;
        for (uint32_t s = 0; s < 3; ++s) copy.src[s] = cs_remap_src(in.src[s], in_map);
        if (!fs.code.push(copy)) return *why = "out of memory", false;
    }
    if (fs.failed() || !S::validate(fs)) return *why = "lowered compute FS invalid", false;
    info.valid = true;
    return true;
}

inline bool ensure_cs_vs(Gr3d& g) {
    if (g.cs_vs) return g.cs_vs->ok;
    g.cs_vs_ir = S::Module{};
    g.cs_vs_ir.stage = S::Stage::kVertex;
    const uint32_t in = g.cs_vs_ir.input(S::Sem::kGeneric, 0);
    const uint32_t pos = g.cs_vs_ir.output(S::Sem::kPosition);
    g.cs_vs_ir.emit(S::Op::kMov, S::odst(pos), S::isrc(in));
    ShaderObj* vs = usr::make<ShaderObj>();
    if (!vs) return false;
    vs->stage = S::Stage::kVertex, vs->id = new_id(g);
    vs->ok = vp::compile(g.cs_vs_ir, vp::kTegra, vs->vp, &vs->why);
    vs->colors_clamped = true;
    g.cs_vs = vs;
    return vs->ok;
}

inline bool dispatch_validate(Gr3d& g, const P::State& st, const P::Dispatch& d, bool resolve_indirect,
                              uint32_t groups[3], const char** why) {
    if (!g.drv || !g.drv->gr3d_on) return *why = "gr3d off", false;
    ShaderObj* o = obj(st.cs);
    if (!o || o->stage != S::Stage::kCompute || !o->cs.valid) return *why = "compute shader", false;
    if (d.indirect.size) {
        if (d.indirect.size < 12 || d.indirect.vram + 12 > g.drv->vram.bytes)
            return *why = "dispatch indirect bounds", false;
        if (resolve_indirect) {
            if (!idle(g)) return *why = "gr3d idle", false;
            const uint8_t* ptr = g.drv->vram.cpu + d.indirect.vram;
            for (uint32_t i = 0; i < 3; ++i) {
                uint32_t v = 0;
                __builtin_memcpy(&v, ptr + i * 4, 4);
                groups[i] = abi::le32_to_cpu(v);
            }
        } else {
            groups[0] = groups[1] = groups[2] = 1;
        }
    } else {
        for (uint32_t i = 0; i < 3; ++i) groups[i] = d.groups[i];
    }
    if (!d.indirect.size || resolve_indirect) {
        if (groups[2] != 1 && groups[2] != 0) return *why = "3D compute dispatch unsupported on GR3D", false;
        const uint64_t w = uint64_t{groups[0]} * o->cs.local[0];
        const uint64_t h = uint64_t{groups[1]} * o->cs.local[1];
        if (w > kMaxTexSize || h > kMaxTexSize) return *why = "compute grid exceeds GR3D target size", false;
        const uint64_t need = w * h * 16u;
        for (uint32_t k = 0; k < o->cs.nouts; ++k) {
            const uint8_t b = o->cs.out_sbuf[k];
            const P::Mem& m = st.sbuf[b];
            if (!m.size || (m.vram & 15u) || m.size < need || m.vram + need > g.drv->vram.bytes)
                return *why = "compute output buffer", false;
        }
    } else {
        for (uint32_t k = 0; k < o->cs.nouts; ++k) {
            const uint8_t b = o->cs.out_sbuf[k];
            const P::Mem& m = st.sbuf[b];
            if (!m.size || (m.vram & 15u) || m.vram + m.size > g.drv->vram.bytes)
                return *why = "compute output buffer", false;
        }
    }
    return true;
}

inline bool dispatch_run(Gr3d& g, P::State& st, const P::Dispatch& d, const char** why) {
    uint32_t groups[3] = {};
    if (!dispatch_validate(g, st, d, true, groups, why)) return false;
    if (!groups[0] || !groups[1] || !groups[2]) return true;
    if (!ensure_cs_vs(g)) return *why = "compute VS", false;
    ShaderObj* o = obj(st.cs);
    const uint32_t w = groups[0] * o->cs.local[0];
    const uint32_t h = groups[1] * o->cs.local[1];
    const uint32_t pitch = w * 16u;

    P::State qs;
    qs.vs = reinterpret_cast<P::Shader*>(g.cs_vs), qs.vs_ir = &g.cs_vs_ir;
    qs.fs = st.cs, qs.fs_ir = &o->cs.fs_ir;
    qs.ncolor = o->cs.nouts;
    for (uint32_t k = 0; k < o->cs.nouts; ++k) {
        const P::Mem& m = st.sbuf[o->cs.out_sbuf[k]];
        qs.color[k].mem = {m.vram, uint64_t{pitch} * h};
        qs.color[k].fmt = abi::PipeFmt::kR32G32B32A32Float;
        qs.color[k].width = w, qs.color[k].height = h, qs.color[k].pitch = pitch;
        qs.blend[k].color_mask = 0xf;
    }
    qs.vp = {0.0f, 0.0f, static_cast<float>(w), static_cast<float>(h), 0.0f, 1.0f};
    qs.rs.flags = abi::kPipeRsClipHalfZ;
    qs.rs.cull = abi::PipeCull::kNone;
    // Pack user cb[0] + 2 driver vec4s into one contiguous cb[0] buffer
    const uint32_t user_bytes = uint32_t{o->cs.drv_cb} * 16u;
    const uint32_t total_cb = user_bytes + 32u;
    uint8_t cb_buf[128 * 16];
    __builtin_memset(cb_buf, 0, total_cb);
    uint32_t have_bytes = 0;
    if (const uint8_t* uptr = cbuf_cpu(st.cb[P::kStageCs][0], have_bytes)) {
        const uint32_t n = have_bytes < user_bytes ? have_bytes : user_bytes;
        if (n) __builtin_memcpy(cb_buf, uptr, n);
    }
    const float drv_c[8] = {
        static_cast<float>(o->cs.local[0]), static_cast<float>(o->cs.local[1]),
        static_cast<float>(groups[0]), static_cast<float>(groups[1]),
        1.0f / static_cast<float>(o->cs.local[0]), 1.0f / static_cast<float>(o->cs.local[1]),
        0.0f, 1.0f,
    };
    __builtin_memcpy(cb_buf + user_bytes, drv_c, sizeof(drv_c));
    qs.cb[P::kStageFs][0].cpu = cb_buf;
    qs.cb[P::kStageFs][0].bytes = total_cb;
    for (uint32_t i = 0; i < P::kMaxUnits; ++i) qs.tex[P::kStageFs][i] = st.tex[P::kStageCs][i];
    qs.nattrib = 1;
    qs.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};

    static constexpr float kQuad[16] = {
        -1.0f, -1.0f, 0.0f, 1.0f,
         1.0f, -1.0f, 0.0f, 1.0f,
        -1.0f,  1.0f, 0.0f, 1.0f,
         1.0f,  1.0f, 0.0f, 1.0f,
    };
    uint32_t qwords[16];
    for (uint32_t i = 0; i < 16; ++i) __builtin_memcpy(&qwords[i], &kQuad[i], 4);
    PassVerts pv{qwords, 4, 4, -1};
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangleStrip, dr.count = 4, dr.instances = 1, dr.supported = true;
    return draw(g, qs, dr, why, &pv);
}

} // namespace detail_cs
} // namespace fb::tegra::gr3d
