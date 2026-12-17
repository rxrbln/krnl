// SPIR-V frontend: module parsing, types, constants, variables, interface mapping and finalization
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/spirv/front.h"

namespace gpu::shader::spv {
namespace {

bool str_ok(const In& in, uint32_t at, uint32_t& words) {
    for (uint32_t i = at; i < in.wc; ++i) {
        const uint32_t v = in[i];
        if (!(v & 0xff) || !(v & 0xff00) || !(v & 0xff0000) || !(v & 0xff000000)) {
            words = i - at + 1;
            return true;
        }
    }
    return false;
}

bool str_eq(const In& in, uint32_t at, const char* s) {
    uint32_t words;
    if (!str_ok(in, at, words)) return false;
    for (uint32_t i = 0;; ++i) {
        const char c = static_cast<char>(in[at + i / 4] >> (8 * (i % 4)));
        if (c != s[i]) return false;
        if (!c) return true;
    }
}

bool str_prefix(const In& in, uint32_t at, const char* s) {
    uint32_t words;
    if (!str_ok(in, at, words)) return false;
    for (uint32_t i = 0; s[i]; ++i)
        if (static_cast<char>(in[at + i / 4] >> (8 * (i % 4))) != s[i]) return false;
    return true;
}

constexpr const char* kExtensions[] = {
    "SPV_KHR_storage_buffer_storage_class", "SPV_GOOGLE_decorate_string", "SPV_GOOGLE_hlsl_functionality1",
    "SPV_GOOGLE_user_type", "SPV_KHR_non_semantic_info", "SPV_KHR_terminate_invocation",
    "SPV_EXT_shader_viewport_index_layer",
};

constexpr uint32_t kCaps[] = {
    CapMatrix, CapShader, CapClipDistance, CapCullDistance, CapImageCubeArray, CapSampled1D, CapImage1D,
    CapSampledCubeArray, CapImageQuery, CapDerivativeControl, CapUniformBufferArrayDynamicIndexing,
    CapSampledImageArrayDynamicIndexing, CapStorageImageExtendedFormats, CapStorageImageReadWithoutFormat,
    CapStorageImageWriteWithoutFormat, CapInputAttachment, CapSampledBuffer, CapImageBuffer, CapGeometry, CapGeometryPointSize,
    CapTessellation, CapTessellationPointSize,
    CapSampleRateShading, CapInterpolationFunction, CapMultiViewport, CapShaderViewportIndexLayerEXT,
};

void apply_deco(Deco& d, uint32_t kind, uint32_t v) {
    switch (kind) {
    case DecSpecId: d.spec_id = v; break;
    case DecBlock: d.flags |= kDBlock; break;
    case DecBufferBlock: d.flags |= kDBufferBlock; break;
    case DecRowMajor: d.flags |= kDRowMajor; break;
    case DecColMajor: d.flags |= kDColMajor; break;
    case DecArrayStride: d.array_stride = v; break;
    case DecMatrixStride: d.matrix_stride = v; break;
    case DecBuiltIn: d.builtin = v; break;
    case DecNoPerspective: d.flags |= kDNoPersp; break;
    case DecFlat: d.flags |= kDFlat; break;
    case DecPatch: d.flags |= kDPatch; break;
    case DecCentroid: d.flags |= kDCentroid; break;
    case DecSample: d.flags |= kDSample; break;
    case DecInvariant: d.flags |= kDInvariant; break;
    case DecLocation: d.location = v; break;
    case DecComponent: d.component = v; break;
    case DecIndex: d.index = v; break;
    case DecBinding: d.binding = v; break;
    case DecDescriptorSet: d.set = v; break;
    case DecOffset: d.offset = v; break;
    case DecInputAttachmentIndex: d.input_index = v; break;
    default: break;
    }
}

void merge_deco(Deco& d, const Deco& g) {
    if (g.location != kNo) d.location = g.location;
    if (g.component) d.component = g.component;
    if (g.builtin != kNo) d.builtin = g.builtin;
    if (g.set) d.set = g.set;
    if (g.binding) d.binding = g.binding;
    if (g.offset != kNo) d.offset = g.offset;
    if (g.array_stride) d.array_stride = g.array_stride;
    if (g.matrix_stride) d.matrix_stride = g.matrix_stride;
    if (g.spec_id != kNo) d.spec_id = g.spec_id;
    if (g.index) d.index = g.index;
    if (g.input_index != kNo) d.input_index = g.input_index;
    d.flags |= g.flags;
}

uint32_t sat_mul(uint32_t a, uint32_t b) {
    if (a == kNo || b == kNo) return kNo;
    const uint64_t r = uint64_t{a} * b;
    return r > kMaxSlots ? kNo : static_cast<uint32_t>(r);
}

uint32_t sat_add(uint32_t a, uint32_t b) {
    if (a == kNo || b == kNo) return kNo;
    const uint64_t r = uint64_t{a} + b;
    return r > kMaxSlots ? kNo : static_cast<uint32_t>(r);
}

// IEEE f32 -> f16 -> f32 rounding for OpQuantizeToF16 constants
uint32_t quantize_f16(uint32_t f) {
    const uint32_t sign = f & 0x80000000u, a = f & 0x7fffffffu;
    if (a >= 0x7f800000u) return a > 0x7f800000u ? (sign | 0x7fc00000u) : (sign | 0x7f800000u);
    if (a >= 0x477ff000u) return sign | 0x7f800000u;
    if (a < 0x38800000u) return sign; // denormal halves flush to zero per OpQuantizeToF16
    const uint32_t mant_odd = (a >> 13) & 1;
    const uint32_t r = (a + 0xfffu + mant_odd) & ~0x1fffu;
    return sign | r;
}

} // namespace

bool Front::fail(const char* msg, uint32_t detail) {
    if (!bad_) {
        bad_ = true;
        err.msg = msg, err.word = cur_, err.opcode = detail;
    }
    return false;
}

In Front::fetch(uint32_t off) const {
    In in;
    if (off >= n_) return in;
    const uint32_t w0 = w_[off];
    if (!(w0 >> 16) || off + (w0 >> 16) > n_) return in;
    in.w = w_, in.off = off, in.wc = static_cast<uint16_t>(w0 >> 16), in.op = static_cast<uint16_t>(w0 & 0xffff);
    return in;
}

Id& Front::id(uint32_t x) {
    if (x < ids_.size()) return ids_[x];
    static_assert(sizeof(Id) <= 32);
    fail("id out of bounds", x);
    return ids_[0];
}

const Type* Front::ty(uint32_t tid) {
    if (tid >= ids_.size() || ids_[tid].kind != kIdType) {
        fail("not a type", tid);
        return nullptr;
    }
    return &types_[ids_[tid].a];
}

bool Front::is_value(uint32_t vid) {
    if (vid >= ids_.size()) return false;
    const uint8_t k = ids_[vid].kind;
    return k == kIdConst || k == kIdVal;
}

const Type* Front::val_type(uint32_t vid) {
    if (!is_value(vid)) {
        fail("operand is not a value", vid);
        return nullptr;
    }
    return ty(ids_[vid].type);
}

uint32_t Front::add_type(const Type& t) {
    types_.push(t);
    return static_cast<uint32_t>(types_.size() - 1);
}

uint32_t Front::cpool_alloc(uint32_t slots) {
    const size_t base = cpool_.size() / 4;
    if (slots == kNo || base + slots > kMaxPool || !cpool_.resize(cpool_.size() + size_t{slots} * 4)) {
        fail("constant pool limit");
        return 0;
    }
    return static_cast<uint32_t>(base);
}

const uint32_t* Front::cslot(uint32_t vid, uint32_t slot) {
    static constexpr uint32_t kZero[4] = {};
    if (vid >= ids_.size() || ids_[vid].kind != kIdConst) {
        fail("operand is not a constant", vid);
        return kZero;
    }
    const size_t at = (size_t{ids_[vid].a} + slot) * 4;
    if (at + 4 > cpool_.size()) return kZero;
    return &cpool_[at];
}

bool Front::const_u32(uint32_t vid, uint32_t& v) {
    if (vid >= ids_.size() || ids_[vid].kind != kIdConst) return false;
    const Type* t = ty(ids_[vid].type);
    if (!t || (t->kind != kTInt && t->kind != kTBool)) return false;
    v = cslot(vid, 0)[0];
    return true;
}

uint8_t Front::slot_comps(uint32_t tid, uint32_t slot) {
    for (uint32_t guard = 0; guard <= kMaxTypeDepth; ++guard) {
        const Type* t = ty(tid);
        if (!t) return 4;
        switch (t->kind) {
        case kTBool: case kTInt: case kTFloat: return 1;
        case kTVec: return t->comps;
        case kTMat: return t->comps;
        case kTArr: {
            const Type* e = ty(t->elem);
            if (!e || !e->slots || e->slots == kNo) return 4;
            slot %= e->slots;
            tid = t->elem;
            break;
        }
        case kTStruct: {
            uint32_t k = 0;
            for (uint32_t i = 0; i < t->count; ++i)
                if (members_[t->first + i].slot <= slot) k = i;
            slot -= members_[t->first + k].slot;
            tid = members_[t->first + k].type;
            break;
        }
        default: return 4;
        }
    }
    return 4;
}

bool Front::pass_a() {
    for (uint32_t off = 5; off < n_;) {
        const In in = fetch(off);
        cur_ = off;
        if (!in.wc) return fail("bad instruction length");
        switch (in.op) {
        case OpCapability: {
            if (in.wc < 2) return fail("short instruction", in.op);
            bool known = false;
            for (uint32_t c : kCaps) known |= c == in[1];
            if (!known) return fail("unsupported capability", in[1]);
            if (!opt_.cube_arrays && (in[1] == CapImageCubeArray || in[1] == CapSampledCubeArray))
                return fail("cube map arrays not supported by the device", in[1]);
            if (!opt_.sample_shading && (in[1] == CapSampleRateShading || in[1] == CapInterpolationFunction))
                return fail("sample shading not supported by the device", in[1]);
            if (!opt_.cull_distance && in[1] == CapCullDistance) return fail("cull distances not supported by the device");
            if ((!opt_.multi_viewport && in[1] == CapMultiViewport) || (!opt_.vertex_layer && in[1] == CapShaderViewportIndexLayerEXT))
                return fail("viewport indices not supported by the device", in[1]);
            break;
        }
        case OpExtension: {
            bool known = false;
            for (const char* e : kExtensions) known |= str_eq(in, 1, e);
            if (!known) return fail("unsupported extension");
            break;
        }
        case OpExtInstImport: {
            if (in.wc < 3) return fail("short instruction", in.op);
            Id& x = id(in[1]);
            if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[1]);
            if (str_eq(in, 2, "GLSL.std.450")) x.kind = kIdGlsl;
            else if (str_prefix(in, 2, "NonSemantic.")) x.kind = kIdIgnore;
            else return fail("unsupported extended instruction set");
            break;
        }
        case OpMemoryModel:
            if (in.wc < 3 || in[1] != 0 || in[2] > 1) return fail("unsupported memory model", in[2]);
            mem_model_ = 1;
            break;
        case OpEntryPoint: {
            uint32_t words;
            if (in.wc < 4 || !str_ok(in, 3, words)) return fail("bad entry point");
            constexpr uint8_t kModels[] = {0, 4, 5, 3, 1, 2}; // in the order of Stage
            const uint32_t model = kModels[static_cast<uint8_t>(opt_.stage)];
            if (entry_func_ == kNo && in[1] == model && (!opt_.entry || str_eq(in, 3, opt_.entry)))
                entry_func_ = in[2], entry_ = off;
            break;
        }
        case OpExecutionMode:
        case OpExecutionModeId:
            if (in.wc < 3) return fail("short instruction", in.op);
            if (in[1] != entry_func_) break;
            if (tess_stage()) {
                if (!tess_mode(in[2], in.wc >= 4 ? in[3] : 0, tess_)) return fail("unsupported execution mode", in[2]);
                break;
            }
            switch (in[2]) {
            case ModeOriginUpperLeft: upper_left_ = true; break;
            case ModeOriginLowerLeft: upper_left_ = false; break;
            case ModePixelCenterInteger: pixel_int_ = true; break;
            case ModeEarlyFragmentTests: early_ = true; break;
            case ModeDepthReplacing: depth_repl_ = true; break;
            case ModeDepthGreater: case ModeDepthLess: case ModeDepthUnchanged: break;
            case ModeInputPoints: m_.gs_in = GsPrim::kPoints, gs_modes_ |= 1; break;
            case ModeInputLines: m_.gs_in = GsPrim::kLines, gs_modes_ |= 1; break;
            case ModeInputLinesAdjacency: m_.gs_in = GsPrim::kLinesAdj, gs_modes_ |= 1; break;
            case ModeTriangles: m_.gs_in = GsPrim::kTriangles, gs_modes_ |= 1; break;
            case ModeInputTrianglesAdjacency: m_.gs_in = GsPrim::kTrianglesAdj, gs_modes_ |= 1; break;
            case ModeOutputPoints: m_.gs_out = GsPrim::kPoints, gs_modes_ |= 2; break;
            case ModeOutputLineStrip: m_.gs_out = GsPrim::kLines, gs_modes_ |= 2; break;
            case ModeOutputTriangleStrip: m_.gs_out = GsPrim::kTriangles, gs_modes_ |= 2; break;
            case ModeOutputVertices:
                if (in.wc < 4 || in[3] > kMaxGsVertices) return fail("bad output vertex count", in[3]);
                m_.gs_max_vertices = static_cast<uint16_t>(in[3]), gs_modes_ |= 4;
                break;
            case ModeInvocations:
                if (in.wc < 4 || !in[3] || in[3] > kMaxGsInvocations) return fail("bad invocation count", in[3]);
                m_.gs_invocations = static_cast<uint8_t>(in[3]);
                break;
            case ModeLocalSize:
            case ModeLocalSizeId:
                if (in.wc < 6) return fail("short instruction", in.op);
                for (uint32_t k = 0; k < 3; ++k) {
                    if (in[2] == ModeLocalSize) local_size_[k] = in[3 + k];
                    else local_id_[k] = in[3 + k];
                }
                break;
            default: return fail("unsupported execution mode", in[2]);
            }
            break;
        case OpDecorate:
        case OpDecorateId:
        case OpDecorateString:
            if (in.wc < 3) return fail("short instruction", in.op);
            if (in[1] >= bound_) return fail("id out of bounds", in[1]);
            recs_.push({in[1], kNo, in[2], in[3], kNo});
            break;
        case OpMemberDecorate:
        case OpMemberDecorateString:
            if (in.wc < 4) return fail("short instruction", in.op);
            if (in[1] >= bound_) return fail("id out of bounds", in[1]);
            mrecs_.push({in[1], in[2], in[3], in[4], kNo});
            break;
        case OpDecorationGroup: {
            Id& x = id(in[1]);
            if (in.wc < 2 || !ok() || x.kind != kIdNone) return fail("bad decoration group");
            x.kind = kIdGroup;
            break;
        }
        case OpGroupDecorate:
            if (in.wc < 2 || id(in[1]).kind != kIdGroup) return fail("bad group decorate");
            for (uint32_t i = 2; i < in.wc; ++i) {
                if (in[i] >= bound_) return fail("id out of bounds", in[i]);
                groups_.push(in[1]), groups_.push(in[i]);
            }
            break;
        case OpGroupMemberDecorate:
            if (in.wc < 2 || (in.wc & 1) || id(in[1]).kind != kIdGroup) return fail("bad group member decorate");
            for (uint32_t i = 2; i + 1 < in.wc; i += 2) {
                if (in[i] >= bound_) return fail("id out of bounds", in[i]);
                mrecs_.push({in[i], in[i + 1], kNo, in[1], kNo});
            }
            break;
        default: break;
        }
        off += in.wc;
    }
    if (recs_.failed() || mrecs_.failed() || groups_.failed()) return fail("out of memory");
    if (!mem_model_) return fail("missing OpMemoryModel");
    if (entry_func_ == kNo) return fail("entry point not found");
    return ok();
}

bool Front::finish_decorations() {
    auto slot = [&](uint32_t target) -> Deco* {
        uint32_t& x = deco_index_[target];
        if (x == kNo) {
            if (decos_.size() >= kMaxPool || !decos_.push(Deco{})) return nullptr;
            x = static_cast<uint32_t>(decos_.size() - 1);
        }
        return &decos_[x];
    };
    for (const DecRec& r : recs_) {
        Deco* d = slot(r.target);
        if (!d) return fail("out of memory");
        apply_deco(*d, r.kind, r.value);
    }
    for (size_t i = 0; i + 1 < groups_.size(); i += 2) {
        Deco* d = slot(groups_[i + 1]);
        if (!d) return fail("out of memory");
        const uint32_t g = deco_index_[groups_[i]];
        if (g != kNo) merge_deco(*d, decos_[g]);
    }
    if (!mrecs_.empty()) {
        if (!mhead_.resize(bound_)) return fail("out of memory");
        for (uint32_t& h : mhead_) h = kNo;
        for (uint32_t i = 0; i < mrecs_.size(); ++i) {
            mrecs_[i].next = mhead_[mrecs_[i].target];
            mhead_[mrecs_[i].target] = i;
        }
    }
    return ok();
}

bool Front::pass_b() {
    int64_t func = -1, blk = -1;
    bool in_phis = false, terminated = true, params = false;
    for (uint32_t off = 5; off < n_;) {
        const In in = fetch(off);
        cur_ = off;
        if (!in.wc) return fail("bad instruction length");
        const uint16_t op = in.op;
        if (op == OpLine || op == OpNoLine || op == OpNop || op == OpName || op == OpMemberName || op == OpString ||
            op == OpSource || op == OpSourceContinued || op == OpSourceExtension || op == OpModuleProcessed) {
            if (in_phis && blk >= 0) blocks_[blk].body = off + in.wc;
            off += in.wc;
            continue;
        }
        if (func < 0) {
            if (op == OpFunction) {
                if (in.wc < 5) return fail("short instruction", op);
                Id& x = id(in[2]);
                if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[2]);
                const Type* ft = ty(in[4]);
                if (!ft || ft->kind != kTFunc || ft->elem != in[1]) return fail("bad function type");
                Func f;
                f.id = in[2], f.type = in[4], f.ret = in[1], f.begin = off, f.first_block = static_cast<uint32_t>(blocks_.size());
                x.kind = kIdFunc, x.a = static_cast<uint32_t>(funcs_.size()), x.type = in[1];
                funcs_.push(f);
                func = static_cast<int64_t>(funcs_.size() - 1), blk = -1, terminated = true, params = true;
            } else if (!global_inst(in)) {
                return false;
            }
            off += in.wc;
            continue;
        }
        Func& f = funcs_[func];
        if (op == OpFunctionParameter) {
            if (!params || in.wc < 3) return fail("misplaced function parameter");
            Id& x = id(in[2]);
            if (!ok() || x.kind != kIdNone || x.local) return fail("duplicate id", in[2]);
            x.local = 1, x.type = in[1];
            if (!f.nparams) f.params = off;
            ++f.nparams;
        } else if (op == OpFunctionEnd) {
            if (!terminated) return fail("unterminated block");
            const Type* ft = ty(f.type);
            if (!ft || ft->count != f.nparams) return fail("parameter count mismatch");
            f.end = off, f.nblocks = static_cast<uint32_t>(blocks_.size()) - f.first_block;
            func = -1;
        } else if (op == OpLabel) {
            if (!terminated || in.wc < 2) return fail("misplaced label");
            Id& x = id(in[1]);
            if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[1]);
            Block b;
            b.label = in[1], b.func = static_cast<uint32_t>(func), b.order = static_cast<uint32_t>(blocks_.size()) - f.first_block;
            b.begin = b.body = off + in.wc;
            x.kind = kIdLabel, x.a = static_cast<uint32_t>(blocks_.size());
            blocks_.push(b);
            blk = static_cast<int64_t>(blocks_.size() - 1), in_phis = true, terminated = false, params = false;
        } else {
            if (terminated || blk < 0) return fail("instruction outside block", op);
            Block& b = blocks_[blk];
            if (op == OpPhi) {
                if (!in_phis || in.wc < 3) return fail("misplaced phi");
                Id& x = id(in[2]);
                if (!ok() || x.kind != kIdNone || x.local) return fail("duplicate id", in[2]);
                x.local = 1, x.phi = 1, x.blk = static_cast<uint32_t>(blk), x.type = in[1];
                b.body = off + in.wc;
            } else {
                in_phis = false;
                switch (op) {
                case OpSelectionMerge:
                case OpLoopMerge:
                    if (b.merge || in.wc < (op == OpLoopMerge ? 4 : 3)) return fail("bad merge instruction");
                    b.merge = off;
                    break;
                case OpBranch: case OpBranchConditional: case OpSwitch: case OpReturn: case OpReturnValue:
                case OpKill: case OpUnreachable: case OpTerminateInvocation:
                    b.term = off, b.end = off + in.wc, terminated = true;
                    break;
                default:
                    if (has_result(op)) {
                        if (in.wc < 3) return fail("short instruction", op);
                        Id& x = id(in[2]);
                        if (!ok() || x.kind != kIdNone || x.local) return fail("duplicate id", in[2]);
                        x.local = 1, x.type = in[1];
                    } else if (op == OpTypeVoid || (op >= OpTypeBool && op <= OpTypeFunction) || op == OpDecorate ||
                               op == OpCapability || op == OpEntryPoint) {
                        return fail("global instruction inside function", op);
                    }
                    break;
                }
            }
        }
        off += in.wc;
    }
    if (func >= 0) return fail("unterminated function");
    if (funcs_.failed() || blocks_.failed() || types_.failed() || members_.failed() || params_.failed()) return fail("out of memory");

    // Branch targets must be labels of the same function; count distinct predecessors.
    Vec<uint32_t> stamp;
    if (!stamp.resize(blocks_.size())) return fail("out of memory");
    for (uint32_t& s : stamp) s = kNo;
    for (uint32_t bi = 0; bi < blocks_.size(); ++bi) {
        const Block& b = blocks_[bi];
        const In t = fetch(b.term);
        cur_ = b.term;
        uint32_t first = 0, last = 0, step = 1;
        if (t.op == OpBranch) first = 1, last = 2;
        else if (t.op == OpBranchConditional) first = 2, last = 4;
        else if (t.op == OpSwitch) {
            if (t.wc < 3 || ((t.wc - 3) & 1)) return fail("bad switch");
            first = 2, last = t.wc;
        }
        if (t.wc < last) return fail("short branch");
        for (uint32_t i = first; i < last; i += step) {
            if (t.op == OpSwitch && i > 2 && !((i - 3) & 1)) continue; // literal
            const uint32_t lab = t[i];
            if (lab >= bound_ || ids_[lab].kind != kIdLabel || blocks_[ids_[lab].a].func != b.func)
                return fail("bad branch target", lab);
            const uint32_t tb = ids_[lab].a;
            if (stamp[tb] != bi) stamp[tb] = bi, ++blocks_[tb].preds;
        }
        if (b.merge) {
            const In mi = fetch(b.merge);
            const uint32_t n = mi.op == OpLoopMerge ? 3 : 2;
            for (uint32_t i = 1; i < n; ++i) {
                const uint32_t lab = mi[i];
                if (lab >= bound_ || ids_[lab].kind != kIdLabel || blocks_[ids_[lab].a].func != b.func)
                    return fail("bad merge target", lab);
            }
        }
    }
    const Id& e = id(entry_func_);
    if (!ok() || e.kind != kIdFunc) return fail("entry point is not a function");
    const Func& ef = funcs_[e.a];
    if (ef.nparams || !ef.nblocks) return fail("bad entry point function");
    const Type* rt = ty(ef.ret);
    if (!rt || rt->kind != kTVoid) return fail("entry point must return void");
    return ok();
}

bool Front::global_inst(const In& in) {
    switch (in.op) {
    case OpCapability: case OpExtension: case OpExtInstImport: case OpMemoryModel: case OpEntryPoint:
    case OpExecutionMode: case OpExecutionModeId: case OpDecorate: case OpDecorateId: case OpDecorateString:
    case OpMemberDecorate: case OpMemberDecorateString: case OpDecorationGroup: case OpGroupDecorate:
    case OpGroupMemberDecorate:
        return true;
    case OpExtInst: {
        if (in.wc < 5 || id(in[3]).kind != kIdIgnore) return fail("unsupported global OpExtInst");
        Id& x = id(in[2]);
        if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[2]);
        x.kind = kIdIgnore;
        return true;
    }
    case OpTypeVoid: case OpTypeBool: case OpTypeInt: case OpTypeFloat: case OpTypeVector: case OpTypeMatrix:
    case OpTypeImage: case OpTypeSampler: case OpTypeSampledImage: case OpTypeArray: case OpTypeRuntimeArray:
    case OpTypeStruct: case OpTypePointer: case OpTypeFunction:
        return define_type(in);
    case OpConstantTrue: case OpConstantFalse: case OpConstant: case OpConstantComposite: case OpConstantNull:
    case OpSpecConstantTrue: case OpSpecConstantFalse: case OpSpecConstant: case OpSpecConstantComposite:
    case OpUndef:
        return define_const(in);
    case OpSpecConstantOp:
        return spec_op(in);
    case OpVariable:
        return define_var(in, false);
    default:
        return fail("unsupported global instruction", in.op);
    }
}

const Deco& Front::deco(uint32_t x) {
    static constexpr Deco kNone{};
    if (x >= deco_index_.size() || deco_index_[x] == kNo) return kNone;
    return decos_[deco_index_[x]];
}

bool Front::define_type(const In& in) {
    if (in.wc < 2) return fail("short instruction", in.op);
    Id& x = id(in[1]);
    if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[1]);
    Type t;
    t.slots = 0;
    const Deco& d = deco(in[1]);
    switch (in.op) {
    case OpTypeVoid: t.kind = kTVoid; break;
    case OpTypeBool: t.kind = t.scalar = kTBool, t.slots = 1; break;
    case OpTypeInt:
        if (in.wc < 4 || in[2] != 32) return fail("unsupported integer width", in[2]);
        t.kind = t.scalar = kTInt, t.sign = in[3] != 0, t.slots = 1;
        break;
    case OpTypeFloat:
        if (in.wc < 3 || in[2] != 32) return fail("unsupported float width", in[2]);
        t.kind = t.scalar = kTFloat, t.slots = 1;
        break;
    case OpTypeVector: {
        const Type* c = in.wc >= 4 ? ty(in[2]) : nullptr;
        if (!c || c->kind > kTFloat || c->kind < kTBool || in[3] < 2 || in[3] > 4) return fail("bad vector type");
        t.kind = kTVec, t.scalar = c->kind, t.sign = c->sign, t.comps = static_cast<uint8_t>(in[3]), t.elem = in[2], t.slots = 1;
        t.depth = 1;
        break;
    }
    case OpTypeMatrix: {
        const Type* c = in.wc >= 4 ? ty(in[2]) : nullptr;
        if (!c || c->kind != kTVec || c->scalar != kTFloat || in[3] < 2 || in[3] > 4) return fail("bad matrix type");
        t.kind = kTMat, t.scalar = kTFloat, t.comps = c->comps, t.count = in[3], t.elem = in[2], t.slots = in[3], t.depth = 2;
        break;
    }
    case OpTypeImage: {
        const Type* s = in.wc >= 9 ? ty(in[2]) : nullptr;
        if (!s || (s->kind != kTFloat && s->kind != kTInt && s->kind != kTVoid)) return fail("bad image type");
        t.kind = kTImage, t.elem = in[2], t.dim = static_cast<uint8_t>(in[3] > 7 ? 7 : in[3]);
        t.shadow = in[4] == 1, t.arrayed = in[5] != 0, t.ms = in[6] != 0, t.sampled = static_cast<uint8_t>(in[7] > 2 ? 2 : in[7]);
        t.scalar = s->kind, t.sign = s->sign, t.format = static_cast<uint8_t>(in[8] > 255 ? 255 : in[8]);
        break;
    }
    case OpTypeSampler: t.kind = kTSampler; break;
    case OpTypeSampledImage: {
        const Type* i = in.wc >= 3 ? ty(in[2]) : nullptr;
        if (!i || i->kind != kTImage) return fail("bad sampled image type");
        t = *i;
        t.kind = kTSampled, t.elem = in[2];
        break;
    }
    case OpTypeArray: {
        const Type* e = in.wc >= 4 ? ty(in[2]) : nullptr;
        uint32_t len = 0;
        if (!e || e->kind == kTVoid || e->kind == kTFunc || e->kind == kTPtr || !const_u32(in[3], len) || !len)
            return fail("bad array type");
        t.kind = kTArr, t.elem = in[2], t.count = len, t.slots = sat_mul(e->slots, len), t.elems = sat_mul(e->elems, len);
        t.stride = d.array_stride, t.depth = static_cast<uint8_t>(e->depth + 1);
        t.scalar = e->scalar, t.sign = e->sign;
        break;
    }
    case OpTypeRuntimeArray: {
        const Type* e = in.wc >= 3 ? ty(in[2]) : nullptr;
        if (!e) return false;
        t.kind = kTRtArr, t.elem = in[2], t.slots = kNo, t.elems = kNo, t.stride = d.array_stride;
        t.depth = static_cast<uint8_t>(e->depth + 1);
        break;
    }
    case OpTypeStruct: {
        t.kind = kTStruct, t.first = static_cast<uint32_t>(members_.size()), t.count = in.wc - 2;
        t.block = (d.flags & kDBlock) ? 1 : (d.flags & kDBufferBlock) ? 2 : 0;
        uint32_t slot = 0;
        for (uint32_t i = 2; i < in.wc; ++i) {
            const Type* e = ty(in[i]);
            if (!e || e->kind == kTVoid || e->kind == kTFunc) return fail("bad struct member");
            Member mb;
            mb.type = in[i], mb.slot = slot;
            slot = sat_add(slot, e->slots);
            if (e->depth + 1 > t.depth) t.depth = static_cast<uint8_t>(e->depth + 1);
            members_.push(mb);
        }
        t.slots = slot;
        if (!mhead_.empty()) {
            for (uint32_t r = mhead_[in[1]]; r != kNo; r = mrecs_[r].next) {
                const DecRec& rec = mrecs_[r];
                if (rec.member >= t.count) continue;
                Deco& md = members_[t.first + rec.member].d;
                if (rec.kind == kNo) merge_deco(md, deco(rec.value));
                else apply_deco(md, rec.kind, rec.value);
            }
        }
        break;
    }
    case OpTypePointer: {
        const Type* p = in.wc >= 4 ? ty(in[3]) : nullptr;
        if (!p) return fail("bad pointer type");
        t.kind = kTPtr, t.storage = in[2], t.elem = in[3];
        break;
    }
    case OpTypeFunction: {
        const Type* r = in.wc >= 3 ? ty(in[2]) : nullptr;
        if (!r) return fail("bad function type");
        t.kind = kTFunc, t.elem = in[2], t.first = static_cast<uint32_t>(params_.size()), t.count = in.wc - 3;
        for (uint32_t i = 3; i < in.wc; ++i) {
            if (!ty(in[i])) return false;
            params_.push(in[i]);
        }
        break;
    }
    default: return fail("unsupported type", in.op);
    }
    if (t.depth > kMaxTypeDepth) return fail("type nesting too deep");
    if (t.slots > kMaxSlots) t.slots = kNo;
    x.kind = kIdType, x.a = add_type(t);
    if (types_.failed() || members_.failed() || params_.failed()) return fail("out of memory");
    return true;
}

bool Front::define_const(const In& in) {
    if (in.wc < 3) return fail("short instruction", in.op);
    Id& x = id(in[2]);
    if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[2]);
    const Type* t = ty(in[1]);
    if (!t) return false;
    if (!t->slots || t->slots == kNo) return fail("constant of unsupported type", in.op);
    const uint32_t tslots = t->slots, tkind = t->kind, tcomps = t->comps;
    const uint32_t base = cpool_alloc(tslots);
    if (!ok()) return false;
    uint32_t* p = &cpool_[size_t{base} * 4];
    auto spec_value = [&](uint32_t& v, bool is_bool) {
        const uint32_t sid = deco(in[2]).spec_id;
        if (sid == kNo || !opt_.spec) return;
        for (uint32_t i = 0; i < opt_.spec_count; ++i) {
            const SpecEntry& e = opt_.spec[i];
            if (e.id != sid) continue;
            if ((e.size != 4 && !(is_bool && e.size == 1)) || e.offset > opt_.spec_size || e.size > opt_.spec_size - e.offset || !opt_.spec_data) {
                fail("bad specialization entry", sid);
                return;
            }
            const uint8_t* s = static_cast<const uint8_t*>(opt_.spec_data) + e.offset;
            uint32_t u = 0;
            for (uint32_t k = 0; k < e.size; ++k) u |= uint32_t{s[k]} << (8 * k);
            v = is_bool ? (u ? ~0u : 0u) : u;
            return;
        }
    };
    switch (in.op) {
    case OpConstantTrue: case OpConstantFalse: case OpSpecConstantTrue: case OpSpecConstantFalse:
        if (tkind != kTBool) return fail("bad boolean constant");
        p[0] = (in.op == OpConstantTrue || in.op == OpSpecConstantTrue) ? ~0u : 0u;
        if (in.op >= OpSpecConstantTrue) spec_value(p[0], true);
        break;
    case OpConstant: case OpSpecConstant:
        if (in.wc < 4 || (tkind != kTInt && tkind != kTFloat)) return fail("bad scalar constant");
        p[0] = in[3];
        if (in.op == OpSpecConstant) spec_value(p[0], false);
        break;
    case OpConstantComposite: case OpSpecConstantComposite: {
        const uint32_t n = in.wc - 3;
        if (tkind == kTVec) {
            uint32_t lane = 0;
            for (uint32_t i = 0; i < n; ++i) {
                const Type* ct = val_type(in[3 + i]);
                if (!ct || ids_[in[3 + i]].kind != kIdConst || (ct->kind != kTVec && ct->slots != 1)) return fail("bad vector constant");
                const uint32_t* c = cslot(in[3 + i], 0);
                p = &cpool_[size_t{base} * 4];
                for (uint32_t k = 0; k < ct->comps && lane < 4; ++k) p[lane++] = c[k];
            }
            if (lane != tcomps) return fail("vector constant size mismatch");
        } else {
            uint32_t slot = 0;
            uint32_t want = tkind == kTMat || tkind == kTArr ? t->count : tkind == kTStruct ? t->count : 0;
            if (want != n) return fail("composite constant size mismatch");
            for (uint32_t i = 0; i < n; ++i) {
                const Type* ct = val_type(in[3 + i]);
                if (!ct || ids_[in[3 + i]].kind != kIdConst || ct->slots == kNo || slot + ct->slots > tslots) return fail("bad composite constant");
                for (uint32_t s = 0; s < ct->slots; ++s) {
                    const uint32_t* c = cslot(in[3 + i], s);
                    uint32_t l[4] = {c[0], c[1], c[2], c[3]};
                    p = &cpool_[(size_t{base} + slot + s) * 4];
                    for (uint32_t k = 0; k < 4; ++k) p[k] = l[k];
                }
                slot += ct->slots;
            }
            if (slot != tslots) return fail("composite constant size mismatch");
        }
        break;
    }
    case OpConstantNull: case OpUndef: break;
    default: return fail("bad constant", in.op);
    }
    x.kind = kIdConst, x.type = in[1], x.a = base;
    return ok();
}

bool Front::spec_op(const In& in) {
    if (in.wc < 5) return fail("short instruction", in.op);
    Id& x = id(in[2]);
    if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[2]);
    const Type* t = ty(in[1]);
    if (!t || !t->slots || t->slots == kNo) return fail("bad spec constant op type");
    const uint32_t op = in[3], tslots = t->slots, n = t->kind == kTVec ? t->comps : 1;
    const uint32_t base = cpool_alloc(tslots);
    if (!ok()) return false;
    auto opnd = [&](uint32_t i) -> const uint32_t* {
        if (4 + i >= in.wc) {
            fail("short spec constant op");
            static constexpr uint32_t kZero[4] = {};
            return kZero;
        }
        return cslot(in[4 + i], 0);
    };
    uint32_t r[4] = {};
    switch (op) {
    case OpCompositeExtract: {
        const Type* ct = val_type(in[4]);
        if (!ct || ids_[in[4]].kind != kIdConst) return fail("bad spec extract");
        uint32_t tid = ids_[in[4]].type, slot = 0, cc = 0;
        bool comp_sel = false;
        for (uint32_t i = 5; i < in.wc; ++i) {
            const Type* tt = ty(tid);
            if (!tt) return false;
            const uint32_t k = in[i];
            if (tt->kind == kTVec && !comp_sel) {
                if (k >= tt->comps) return fail("bad extract index");
                cc = k, comp_sel = true, tid = tt->elem;
            } else if (tt->kind == kTMat || tt->kind == kTArr) {
                if (k >= tt->count) return fail("bad extract index");
                const Type* e = ty(tt->elem);
                if (!e) return false;
                slot += k * e->slots, tid = tt->elem;
            } else if (tt->kind == kTStruct) {
                if (k >= tt->count) return fail("bad extract index");
                slot += members_[tt->first + k].slot, tid = members_[tt->first + k].type;
            } else {
                return fail("bad extract index");
            }
        }
        if (tid != in[1]) return fail("extract type mismatch");
        for (uint32_t s = 0; s < tslots; ++s) {
            const uint32_t* c = cslot(in[4], slot + s);
            uint32_t l[4] = {c[0], c[1], c[2], c[3]};
            uint32_t* p = &cpool_[(size_t{base} + s) * 4];
            if (comp_sel) p[0] = l[cc];
            else for (uint32_t k = 0; k < 4; ++k) p[k] = l[k];
        }
        x.kind = kIdConst, x.type = in[1], x.a = base;
        return ok();
    }
    case OpVectorShuffle: {
        const Type* a = val_type(in[4]);
        const Type* b = val_type(in[5]);
        if (!a || !b || t->kind != kTVec || in.wc < 6 + n) return fail("bad spec shuffle");
        const uint32_t na = a->kind == kTVec ? a->comps : 1, nb = b->kind == kTVec ? b->comps : 1;
        const uint32_t* ca = opnd(0);
        const uint32_t* cb = opnd(1);
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t k = in[6 + i];
            r[i] = k == kNo ? 0 : k < na ? ca[k] : k - na < nb ? cb[k - na] : 0;
        }
        break;
    }
    case OpCompositeInsert: {
        if (in.wc < 7) return fail("bad spec insert");
        // object, composite, single level index into vectors only (common case)
        const Type* ct = val_type(in[5]);
        if (!ct || ct->slots != 1 || in.wc != 7 || in[6] >= 4) return fail("unsupported spec insert");
        const uint32_t* c = opnd(1);
        for (uint32_t i = 0; i < 4; ++i) r[i] = c[i];
        r[in[6]] = opnd(0)[0];
        break;
    }
    case OpSelect: {
        const uint32_t* c = opnd(0);
        const uint32_t* a = opnd(1);
        const uint32_t* b = opnd(2);
        const Type* cty = val_type(in[4]);
        if (!cty || tslots != 1) return fail("unsupported spec select");
        for (uint32_t i = 0; i < n; ++i) r[i] = (cty->kind == kTVec ? c[i] : c[0]) ? a[i] : b[i];
        break;
    }
    default: {
        const uint32_t* a = opnd(0);
        const bool unary = op == OpSConvert || op == OpUConvert || op == OpFConvert || op == OpSNegate ||
                           op == OpNot || op == OpLogicalNot || op == OpQuantizeToF16;
        const uint32_t* b = unary ? a : opnd(1);
        const Type* at = val_type(in[4]);
        if (!ok() || !at || at->slots != 1) return fail("bad spec constant operand");
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t u = a[at->kind == kTVec ? i : 0], v = b[at->kind == kTVec ? i : 0];
            const int32_t s = static_cast<int32_t>(u), sv = static_cast<int32_t>(v);
            uint32_t o = 0;
            switch (op) {
            case OpSConvert: case OpUConvert: case OpFConvert: o = u; break;
            case OpQuantizeToF16: o = quantize_f16(u); break;
            case OpSNegate: o = 0u - u; break;
            case OpNot: o = ~u; break;
            case OpLogicalNot: o = u ? 0 : ~0u; break;
            case OpIAdd: o = u + v; break;
            case OpISub: o = u - v; break;
            case OpIMul: o = u * v; break;
            case OpUDiv: o = v ? u / v : 0; break;
            case OpUMod: o = v ? u % v : 0; break;
            case OpSDiv: o = !v || (s == INT32_MIN && sv == -1) ? (v ? u : 0) : static_cast<uint32_t>(s / sv); break;
            case OpSRem: o = !v || (s == INT32_MIN && sv == -1) ? 0 : static_cast<uint32_t>(s % sv); break;
            case OpSMod: {
                int32_t m = !v || (s == INT32_MIN && sv == -1) ? 0 : s % sv;
                if (m && ((m < 0) != (sv < 0))) m += sv;
                o = static_cast<uint32_t>(m);
                break;
            }
            case OpShiftRightLogical: o = u >> (v & 31); break;
            case OpShiftRightArithmetic: o = static_cast<uint32_t>(s >> (v & 31)); break;
            case OpShiftLeftLogical: o = u << (v & 31); break;
            case OpBitwiseOr: case OpLogicalOr: o = u | v; break;
            case OpBitwiseXor: o = u ^ v; break;
            case OpBitwiseAnd: case OpLogicalAnd: o = u & v; break;
            case OpLogicalEqual: o = (!u == !v) ? ~0u : 0; break;
            case OpLogicalNotEqual: o = (!u != !v) ? ~0u : 0; break;
            case OpIEqual: o = u == v ? ~0u : 0; break;
            case OpINotEqual: o = u != v ? ~0u : 0; break;
            case OpULessThan: o = u < v ? ~0u : 0; break;
            case OpSLessThan: o = s < sv ? ~0u : 0; break;
            case OpUGreaterThan: o = u > v ? ~0u : 0; break;
            case OpSGreaterThan: o = s > sv ? ~0u : 0; break;
            case OpULessThanEqual: o = u <= v ? ~0u : 0; break;
            case OpSLessThanEqual: o = s <= sv ? ~0u : 0; break;
            case OpUGreaterThanEqual: o = u >= v ? ~0u : 0; break;
            case OpSGreaterThanEqual: o = s >= sv ? ~0u : 0; break;
            default: return fail("unsupported OpSpecConstantOp", op);
            }
            r[i] = o;
        }
        break;
    }
    }
    if (!ok()) return false;
    uint32_t* p = &cpool_[size_t{base} * 4];
    for (uint32_t i = 0; i < 4; ++i) p[i] = r[i];
    x.kind = kIdConst, x.type = in[1], x.a = base;
    return true;
}

bool Front::define_var(const In& in, bool local) {
    if (in.wc < 4) return fail("short instruction", in.op);
    Id& x = id(in[2]);
    if (!ok() || x.kind != kIdNone) return fail("duplicate id", in[2]);
    const Type* pt = ty(in[1]);
    if (!pt || pt->kind != kTPtr || pt->storage != in[3]) return fail("bad variable type");
    const uint32_t sc = in[3], vtype = pt->elem;
    const Type* t = ty(vtype);
    if (!t) return false;
    if (local != (sc == ScFunction)) return fail("bad variable storage class", sc);
    Var v;
    v.id = in[2], v.sc = sc, v.type = vtype;
    const uint32_t init = in.wc >= 5 ? in[4] : kNo;
    switch (sc) {
    case ScInput: {
        v.backing = kBIn;
        const uint32_t bi = deco(in[2]).builtin;
        if (tess_stage()) {
            if (!per_vertex(in[2], t)) break;
            const Type* e = t->kind == kTArr ? ty(t->elem) : nullptr;
            if (!e || !e->slots || e->slots == kNo || !t->count || t->count > kMaxPatchVertices) return fail("bad tessellation shader input");
            v.vslots = e->slots;
            break;
        }
        if (m_.stage != Stage::kGeometry || bi == BiPrimitiveId || bi == BiInvocationId) break;
        const Type* e = t->kind == kTArr ? ty(t->elem) : nullptr;
        if (!e || !e->slots || e->slots == kNo || t->count != gs_prim_vertices(m_.gs_in)) return fail("bad geometry shader input");
        v.vslots = e->slots;
        break;
    }
    case ScOutput:
    case ScPrivate:
    case ScFunction:
        if (!t->slots || t->slots == kNo) return fail("variable type too large or unsupported");
        if (sc == ScOutput && m_.stage == Stage::kTessCtrl) {
            v.backing = kBControl;
            if (!per_vertex(in[2], t)) break;
            const Type* e = t->kind == kTArr ? ty(t->elem) : nullptr;
            if (!e || !e->slots || !t->count || t->count > kMaxPatchVertices) return fail("bad control shader output");
            v.vslots = e->slots;
            break;
        }
        v.backing = sc == ScOutput ? kBOut : kBReg;
        v.base = temp(t->slots, 1);
        if (sc == ScOutput) {
            v.wbase = static_cast<uint32_t>(written_.size());
            if (!written_.resize(written_.size() + t->slots)) return fail("out of memory");
        }
        break;
    case ScUniform: case ScStorageBuffer:
        if (t->kind == kTRtArr) return fail("runtime descriptor arrays unsupported");
        v.backing = kBUbo;
        break;
    case ScPushConstant: v.backing = kBPush; break;
    case ScUniformConstant: v.backing = kBRes; break;
    case ScWorkgroup: {
        if (m_.stage != Stage::kCompute) return fail("workgroup variable outside a compute shader");
        const uint32_t size = mem_size(vtype);
        if (size == kNo || size > (1u << 16) - shared_) return fail("too much shared memory");
        v.backing = kBShared, v.base = shared_;
        shared_ += size;
        break;
    }
    default: return fail("unsupported storage class", sc);
    }
    vars_.push(v);
    if (vars_.failed()) return fail("out of memory");
    if ((m_.stage == Stage::kCompute || opt_.gfx_storage_buffers) && v.backing == kBUbo &&
        storage_var(static_cast<uint32_t>(vars_.size() - 1)))
        vars_.back().backing = kBSsbo;
    Ptr p;
    p.var = static_cast<uint32_t>(vars_.size() - 1), p.type = vtype;
    ptrs_.push(p);
    if (vars_.failed() || ptrs_.failed()) return fail("out of memory");
    x.kind = kIdPtr, x.type = in[1], x.a = static_cast<uint32_t>(ptrs_.size() - 1);
    if (init != kNo) {
        if (v.backing != kBReg && v.backing != kBOut && v.backing != kBControl) return fail("unsupported variable initializer");
        Vec<Inst>* saved = out_;
        if (!local) out_ = &pro_;
        const Type* it = val_type(init);
        const bool r = v.backing != kBControl          ? store(in[2], init)
                       : !it || it->slots != t->slots ? fail("bad variable initializer")
                                                       : control_init(in[2], init);
        out_ = saved;
        if (!r) return false;
    }
    return ok();
}

bool Front::collect_io(uint32_t type, const Deco& d, uint32_t& loc, uint32_t slot, uint16_t flags, uint32_t builtin, uint32_t depth) {
    const Type* t = ty(type);
    if (!t || depth > kMaxTypeDepth) return fail("bad interface type");
    switch (t->kind) {
    case kTBool: case kTInt: case kTFloat: case kTVec: {
        IoLeaf l{slot, loc, builtin, 0, static_cast<uint8_t>(depth == 0 ? d.component : 0), t->comps, t->scalar, t->sign, flags};
        if (l.comp + l.n > 4) return fail("bad Component decoration");
        if (loc != kNo) ++loc;
        return leaves_.push(l) || fail("out of memory");
    }
    case kTMat:
        for (uint32_t c = 0; c < t->count; ++c) {
            if (!leaves_.push({slot + c, loc, builtin, 0, 0, t->comps, kTFloat, 0, flags})) return fail("out of memory");
            if (loc != kNo) ++loc;
        }
        return true;
    case kTArr: {
        const Type* e = ty(t->elem);
        if (!e || e->slots == kNo || leaves_.size() + t->count > kMaxSlots) return fail("bad interface array");
        const uint32_t es = e->slots, elem = t->elem, cnt = t->count;
        for (uint32_t i = 0; i < cnt; ++i) {
            const size_t first = leaves_.size();
            if (!collect_io(elem, d, loc, slot + i * es, flags, builtin, depth + 1)) return false;
            for (size_t k = first; k < leaves_.size(); ++k) leaves_[k].belem = i;
        }
        return true;
    }
    case kTStruct: {
        const uint32_t first = t->first, cnt = t->count;
        for (uint32_t i = 0; i < cnt; ++i) {
            const Member mb = members_[first + i];
            if (mb.d.location != kNo) loc = mb.d.location;
            const uint32_t bi = mb.d.builtin != kNo ? mb.d.builtin : builtin;
            if (!collect_io(mb.type, mb.d, loc, slot + mb.slot, static_cast<uint16_t>(flags | mb.d.flags), bi, depth + 1)) return false;
        }
        return true;
    }
    default: return fail("unsupported interface type");
    }
}

bool Front::map_input(Var& v) {
    if (v.mapped) return true;
    const Type* t = ty(v.type);
    if (!t || !t->slots || t->slots == kNo) return fail("bad input type");
    leaves_.clear();
    const Deco d = deco(v.id);
    uint32_t loc = d.location;
    const uint32_t nv = v.vslots ? t->count : 1;
    if (!collect_io(v.vslots ? t->elem : v.type, d, loc, 0, d.flags, d.builtin, 0)) return false;
    const uint32_t base = srcs_alloc(t->slots);
    if (!ok()) return false;
    const bool fs = m_.stage == Stage::kFragment;
    for (IoLeaf& l : leaves_) {
        Sem sem = Sem::kGeneric;
        uint32_t index = 0;
        if (m_.stage == Stage::kCompute) {
            if (l.builtin == kNo) return fail("compute shader input without built-in");
            if (!compute_input(l.builtin, sem)) return false;
        } else if (tess_stage() && l.builtin != kNo) {
            if (!tess_input(l, sem, index)) return false;
            if (sem == Sem::kCullDist && !opt_.cull_distance) { // reads are undefined
                for (uint32_t k = 0; k < nv; ++k) srcs_[base + k * v.vslots + l.slot] = imm_s(0);
                continue;
            }
        } else if (m_.stage == Stage::kGeometry && l.builtin != kNo) {
            switch (l.builtin) {
            case BiPrimitiveId: sem = Sem::kPrimitiveId; break;
            case BiInvocationId: sem = Sem::kInvocationId; break;
            case BiPosition: sem = Sem::kPosition; break;
            case BiPointSize: sem = Sem::kPointSize; break;
            case BiClipDistance:
                if (l.belem >= 8) return fail("bad clip distance");
                sem = Sem::kClipDist, index = l.belem / 4, l.comp = static_cast<uint8_t>(l.belem % 4);
                break;
            case BiCullDistance:
                if (!opt_.cull_distance) { // reads are undefined
                    for (uint32_t k = 0; k < nv; ++k) srcs_[base + k * v.vslots + l.slot] = imm_s(0);
                    continue;
                }
                if (l.belem >= 8) return fail("bad cull distance");
                sem = Sem::kCullDist, index = l.belem / 4, l.comp = static_cast<uint8_t>(l.belem % 4);
                break;
            default: return fail("unsupported input built-in", l.builtin);
            }
        } else if (l.builtin != kNo) {
            switch (l.builtin) {
            case BiVertexIndex: case BiVertexId: if (fs) return fail("bad input built-in", l.builtin); sem = Sem::kVertexId; break;
            case BiInstanceIndex: case BiInstanceId: if (fs) return fail("bad input built-in", l.builtin); sem = Sem::kInstanceId; break;
            case BiFragCoord: if (!fs) return fail("bad input built-in", l.builtin); sem = Sem::kFragCoord; break;
            case BiFrontFacing: if (!fs) return fail("bad input built-in", l.builtin); sem = Sem::kFrontFace; break;
            case BiHelperInvocation: if (!fs) return fail("bad input built-in", l.builtin); sem = Sem::kHelper; break;
            case BiPointCoord: if (!fs) return fail("bad input built-in", l.builtin); sem = Sem::kPointCoord; break;
            case BiPrimitiveId: if (!fs) return fail("bad input built-in", l.builtin); sem = Sem::kPrimitiveId; break;
            case BiLayer: if (!fs) return fail("bad input built-in", l.builtin); sem = Sem::kLayer; break;
            case BiCullDistance:
                if (!fs || l.belem >= 8) return fail("bad cull distance");
                sem = Sem::kCullDist, index = l.belem / 4, l.comp = static_cast<uint8_t>(l.belem % 4);
                break;
            case BiViewportIndex:
                if (!fs || !opt_.multi_viewport) return fail("bad input built-in", l.builtin);
                sem = Sem::kViewport;
                break;
            case BiSampleId: case BiSamplePosition: case BiSampleMask:
                if (!fs || !opt_.sample_shading) return fail("unsupported input built-in", l.builtin);
                if (l.builtin == BiSampleMask && l.belem) { // at most 32 samples
                    srcs_[base + l.slot] = imm_s(0);
                    continue;
                }
                sem = l.builtin == BiSampleId ? Sem::kSampleId : l.builtin == BiSampleMask ? Sem::kSampleMask : Sem::kSamplePos;
                break;
            default: return fail("unsupported input built-in", l.builtin);
            }
        } else {
            if (l.loc == kNo || l.loc >= 64) return fail("input without valid Location");
            if (l.flags & kDPatch && m_.stage == Stage::kTessEval) sem = Sem::kPatch;
            else if (l.flags & kDPatch || (l.flags & kDSample && !opt_.sample_shading)) return fail("unsupported input interpolation");
            index = l.loc;
        }
        Interp ip = Interp::kSmooth;
        if (m_.stage == Stage::kCompute || sem == Sem::kPrimitiveId || sem == Sem::kLayer || sem == Sem::kHelper || (sem >= Sem::kSampleId && sem < Sem::kPatch)) ip = Interp::kFlat;
        else if (l.flags & kDFlat || (fs && l.scalar != kTFloat && l.builtin == kNo)) ip = Interp::kFlat;
        else if (l.flags & kDNoPersp) ip = Interp::kNoPerspective;
        const uint8_t mask = static_cast<uint8_t>(mask_n(l.n) << l.comp);
        const uint32_t r = m_.input(sem, static_cast<uint8_t>(index), ip, mask);
        if (m_.failed() || r >= m_.inputs.size()) return fail("out of memory");
        m_.inputs[r].mask |= mask;
        if (l.flags & kDCentroid) m_.inputs[r].centroid = true;
        if (fs && l.flags & kDSample) m_.inputs[r].sample = true;
        const uint8_t c = l.comp;
        const uint8_t sw = swz(c, static_cast<uint8_t>(c + 1 > 3 ? 3 : c + 1), static_cast<uint8_t>(c + 2 > 3 ? 3 : c + 2), 3);
        for (uint32_t k = 0; k < nv; ++k) srcs_[base + k * v.vslots + l.slot] = gsrc(k, r, sw);
        if (refl_) {
            IoBinding b;
            b.location = l.builtin == kNo ? l.loc : kNo, b.builtin = l.builtin, b.component = l.comp, b.comps = l.n;
            b.type = l.scalar == kTFloat ? BaseType::kFloat : l.scalar == kTBool ? BaseType::kBool : l.sign ? BaseType::kInt : BaseType::kUint;
            b.reg = r;
            refl_->inputs.push(b);
        }
    }
    v.base = v.ibase = base, v.mapped = 1;
    return ok();
}

bool Front::map_outputs() {
    const bool fs = m_.stage == Stage::kFragment;
    uint32_t clip = 0, cull = 0;
    for (const Var& v : vars_) {
        if (v.backing != kBOut) continue;
        leaves_.clear();
        const Deco d = deco(v.id);
        uint32_t loc = d.location;
        if (!collect_io(v.type, d, loc, 0, d.flags, d.builtin, 0)) return false;
        for (const IoLeaf& l : leaves_) {
            if (!written_[v.wbase + l.slot]) continue;
            Sem sem = Sem::kGeneric;
            uint32_t index = 0, comp = l.comp, n = l.n;
            if (l.builtin != kNo) {
                switch (l.builtin) {
                case BiPosition: if (fs) return fail("bad output built-in", l.builtin); sem = Sem::kPosition; break;
                case BiPointSize: if (fs) return fail("bad output built-in", l.builtin); sem = Sem::kPointSize, n = 1; break;
                case BiClipDistance:
                    if (fs || l.belem >= 8) return fail("bad clip distance");
                    sem = Sem::kClipDist, index = l.belem / 4, comp = l.belem % 4, n = 1;
                    if (l.belem + 1 > clip) clip = l.belem + 1;
                    break;
                case BiCullDistance:
                    if (fs || l.belem >= 8) return fail("bad cull distance");
                    sem = Sem::kCullDist, index = l.belem / 4, comp = l.belem % 4, n = 1;
                    if (l.belem + 1 > cull) cull = l.belem + 1;
                    break;
                case BiLayer: case BiPrimitiveId: case BiViewportIndex:
                    if (m_.stage != Stage::kGeometry && (fs || !opt_.vertex_layer || l.builtin == BiPrimitiveId))
                        return fail("bad output built-in", l.builtin);
                    if (l.builtin == BiViewportIndex && !opt_.multi_viewport) return fail("unsupported output built-in", l.builtin);
                    sem = l.builtin == BiLayer ? Sem::kLayer : l.builtin == BiViewportIndex ? Sem::kViewport : Sem::kPrimitiveId, n = 1;
                    break;
                case BiSampleMask:
                    if (!fs || !opt_.sample_shading) return fail("unsupported output built-in", l.builtin);
                    if (l.belem) continue;
                    sem = Sem::kSampleMask, n = 1;
                    break;
                case BiFragDepth: if (!fs) return fail("bad output built-in", l.builtin); sem = Sem::kDepth, n = 1; break;
                default: return fail("unsupported output built-in", l.builtin);
                }
            } else {
                if (l.loc == kNo || l.loc >= 64) return fail("output without valid Location");
                if (fs && d.index && (!opt_.dual_source || d.index > 1 || l.loc)) return fail("dual source blending unsupported");
                sem = !fs ? Sem::kGeneric : d.index ? Sem::kColor1 : Sem::kColor, index = l.loc;
            }
            const uint8_t mask = static_cast<uint8_t>(mask_n(n) << comp);
            const uint32_t r = m_.output(sem, static_cast<uint8_t>(index), mask);
            if (m_.failed() || r >= m_.outputs.size()) return fail("out of memory");
            m_.outputs[r].mask |= mask;
            uint8_t s[4] = {0, 0, 0, 0};
            for (uint32_t k = 0; k < n; ++k) s[comp + k] = static_cast<uint8_t>(k);
            outslots_.push({v.base + l.slot, static_cast<uint16_t>(r), mask, swz(s[0], s[1], s[2], s[3])});
            if (refl_) {
                IoBinding b;
                b.location = l.builtin == kNo ? l.loc : kNo, b.builtin = l.builtin, b.component = static_cast<uint8_t>(comp), b.comps = static_cast<uint8_t>(n);
                b.type = l.scalar == kTFloat ? BaseType::kFloat : l.scalar == kTBool ? BaseType::kBool : l.sign ? BaseType::kInt : BaseType::kUint;
                b.reg = r;
                refl_->outputs.push(b);
            }
        }
    }
    if (clip + cull > 8) return fail("more than 8 clip and cull distances");
    if (refl_) refl_->clip_distances = clip, refl_->cull_distances = cull;
    return !outslots_.failed() || fail("out of memory");
}

namespace {

uint32_t buf_size(Front& f, uint32_t tid, uint32_t mstride, bool row_major, uint32_t depth) {
    const Type* t = f.ty(tid);
    if (!t || depth > kMaxTypeDepth) return 0;
    switch (t->kind) {
    case kTBool: case kTInt: case kTFloat: return 4;
    case kTVec: return 4u * t->comps;
    case kTMat: return mstride * (row_major ? t->comps : t->count);
    case kTArr: {
        const uint64_t s = uint64_t{t->stride} * t->count;
        return s > 0x10000000u ? 0x10000000u : static_cast<uint32_t>(s);
    }
    case kTStruct: {
        uint32_t end = 0;
        for (uint32_t i = 0; i < t->count; ++i) {
            const Member mb = f.members_[t->first + i];
            if (mb.d.offset == kNo) continue;
            const uint64_t e = uint64_t{mb.d.offset} + buf_size(f, mb.type, mb.d.matrix_stride, (mb.d.flags & kDRowMajor) != 0, depth + 1);
            if (e > end) end = e > 0x10000000u ? 0x10000000u : static_cast<uint32_t>(e);
        }
        return end;
    }
    default: return 0;
    }
}

} // namespace

bool Front::assign_bindings() {
    // Uniform buffers: rank used (set, binding, element) keys.
    Vec<uint32_t> idx;
    for (uint32_t i = 0; i < cbufs_.size(); ++i) idx.push(i);
    auto key = [&](uint32_t i, uint32_t k) -> uint32_t {
        const Deco& d = deco(vars_[cbufs_[i].var].id);
        return k == 0 ? d.set : k == 1 ? d.binding : cbufs_[i].elem;
    };
    auto less3 = [&](auto kf, uint32_t a, uint32_t b) {
        for (uint32_t k = 0; k < 3; ++k)
            if (kf(a, k) != kf(b, k)) return kf(a, k) < kf(b, k);
        return false;
    };
    if (!sort_idx(idx, [&](uint32_t a, uint32_t b) { return less3(key, a, b); })) return fail("out of memory");
    Vec<uint16_t> final_buf;
    if (!final_buf.resize(cbufs_.size())) return fail("out of memory");
    uint32_t rank = 0;
    for (uint32_t i = 0; i < idx.size(); ++i) {
        if (i && less3(key, idx[i - 1], idx[i])) ++rank;
        const CbufKey& c = cbufs_[idx[i]];
        const Deco& d = deco(vars_[c.var].id);
        int b = static_cast<int>(rank + 1);
        if (opt_.resolver && opt_.resolver->ubo) b = opt_.resolver->ubo(opt_.resolver->ctx, d.set, d.binding, c.elem);
        if (b < 1 || b > 15) return fail("uniform buffer binding out of range", static_cast<uint32_t>(b));
        final_buf[idx[i]] = static_cast<uint16_t>(b);
    }
    // Storage buffer range sizes for OpArrayLength: lowest binding no buffer uses.
    uint16_t sizes = 0;
    if (nsizes_) {
        for (uint16_t b = 1; b <= 15 && !sizes; ++b) {
            bool used = false;
            for (uint16_t f : final_buf) used |= f == b;
            if (!used) sizes = b;
        }
        if (!sizes) return fail("no constant buffer left for storage buffer sizes");
        m_.cbuf(sizes, (nsizes_ * 4 + 15) / 16);
        if (refl_) refl_->sizes_cbuf = sizes;
    }
    // Textures: combined image samplers ranked first, then the rest in order of first use.
    idx.clear();
    for (uint32_t i = 0; i < units_.size(); ++i) idx.push(i);
    auto ukey = [&](uint32_t i, uint32_t k) -> uint32_t {
        const UnitKey& u = units_[i];
        const bool comb = u.svar == kNo && ty(vars_[u.ivar].type) && res_kind(u.ivar) == kTSampled;
        if (k == 0) return comb ? 0 : 1;
        if (!comb) return k == 1 ? i : 0;
        const Deco& d = deco(vars_[u.ivar].id);
        return k == 1 ? d.set : k == 2 ? d.binding : u.ielem;
    };
    auto less4 = [&](uint32_t a, uint32_t b) {
        for (uint32_t k = 0; k < 4; ++k)
            if (ukey(a, k) != ukey(b, k)) return ukey(a, k) < ukey(b, k);
        return false;
    };
    if (!sort_idx(idx, less4)) return fail("out of memory");
    Vec<uint8_t> final_unit;
    if (!final_unit.resize(units_.size())) return fail("out of memory");
    for (uint32_t i = 0; i < idx.size(); ++i) {
        UnitKey& u = units_[idx[i]];
        TexBinding tb = unit_info_[idx[i]];
        const Deco& di = deco(vars_[u.ivar].id);
        tb.image_set = di.set, tb.image_binding = di.binding, tb.image_index = u.ielem;
        tb.combined = u.svar == kNo && res_kind(u.ivar) == kTSampled && tb.kind == TexKind::kSampled;
        if (u.svar != kNo) {
            const Deco& ds = deco(vars_[u.svar].id);
            tb.sampler_set = ds.set, tb.sampler_binding = ds.binding, tb.sampler_index = u.selem;
        }
        int unit = static_cast<int>(i);
        tb.unit = static_cast<uint8_t>(i);
        if (opt_.resolver && opt_.resolver->texture) unit = opt_.resolver->texture(opt_.resolver->ctx, tb);
        if (unit < 0 || unit > 31) return fail("texture unit out of range", static_cast<uint32_t>(unit));
        for (uint32_t k = 0; k < i; ++k)
            if (final_unit[idx[k]] == unit) return fail("duplicate texture unit", static_cast<uint32_t>(unit));
        final_unit[idx[i]] = static_cast<uint8_t>(unit);
        tb.unit = static_cast<uint8_t>(unit);
        m_.sampler(tb.unit, tb.target, tb.ret);
        if (refl_) refl_->textures.push(tb);
    }
    // Patch placeholders in the code.
    for (Inst& in : m_.code) {
        if (op_info(in.op).cls == OpClass::kTex) {
            if (in.unit >= final_unit.size()) return fail("internal: bad unit");
            in.unit = final_unit[in.unit];
        }
        for (Src& s : in.src)
            if (s.file == File::kConst && s.buf == kSizesBuf) {
                s.buf = sizes;
            } else if (s.file == File::kConst && s.buf) {
                if (s.buf > final_buf.size()) return fail("internal: bad cbuf");
                s.buf = final_buf[s.buf - 1];
            }
    }
    for (uint32_t i = 0; i < cbufs_.size(); ++i) {
        const CbufKey& c = cbufs_[i];
        const Var& v = vars_[c.var];
        const Type* t = ty(v.type);
        if (!t) return false;
        const uint32_t st = t->kind == kTArr ? t->elem : v.type;
        const uint32_t size = buf_size(*this, st, 0, false, 0);
        const Type* bt = ty(st);
        if (!bt) return false;
        const bool rt = bt->kind == kTStruct && bt->count && ty(members_[bt->first + bt->count - 1].type) &&
                        ty(members_[bt->first + bt->count - 1].type)->kind == kTRtArr;
        uint32_t vec4s = (size + 15) / 16 > c.vec4s ? (size + 15) / 16 : c.vec4s;
        if (rt) vec4s = kMaxStorageBufferBytes / 16;
        if (vec4s > kMaxStorageBufferBytes / 16) return fail("buffer larger than a constant buffer", size);
        m_.cbuf(final_buf[i], vec4s ? vec4s : 1);
        if (refl_) {
            const Deco& d = deco(v.id);
            UboBinding u;
            u.set = d.set, u.binding = d.binding, u.index = c.elem, u.cbuf = final_buf[i], u.size = size;
            u.storage = storage_var(c.var), u.runtime_array = rt;
            u.size_offset = c.size_off == kNo ? kNoBinding : c.size_off;
            refl_->ubos.push(u);
        }
    }
    if (push_vec4s_) {
        m_.cbuf(0, push_vec4s_);
        if (refl_) refl_->push_constant_size = push_size_;
    }
    if ((m_.stage == Stage::kCompute || !sbufs_.empty() || !imgs_.empty()) && !assign_compute()) return false;
    return ok() && !m_.failed();
}

uint32_t Front::push_block_size(uint32_t tid) { return buf_size(*this, tid, 0, false, 0); }

bool Front::assemble() {
    if (!m_.code.reserve(pro_.size() + code_.size())) return fail("out of memory");
    for (const Inst& in : pro_) m_.code.push(in);
    for (const Inst& in : code_) {
        if (in.op == Op::kNop) {
            if (in.unit != 1) continue;
            for (const OutSlot& o : outslots_) {
                Inst c;
                c.op = Op::kMov, c.dst = odst(o.out, o.mask), c.src[0] = rsrc(o.temp, o.swizzle);
                m_.code.push(c);
            }
            continue;
        }
        m_.code.push(in);
    }
    if (m_.code.failed() || m_.code.size() > kMaxCodePre) return fail("shader too large");
    m_.early_depth = early_;
    return true;
}

bool Front::run() {
    m_ = Module{};
    m_.stage = opt_.stage;
    if (!w_ || n_ < 5) return fail("truncated header");
    if (w_[0] != kMagic) return fail("bad magic");
    version_ = w_[1];
    if (version_ < 0x10000 || version_ > 0x10600 || (version_ & 0xff0000ff)) return fail("unsupported SPIR-V version", version_);
    bound_ = w_[3];
    const uint64_t max_bound = uint64_t{n_} * 16 + 1024;
    if (!bound_ || bound_ > max_bound || bound_ > (1u << 22)) return fail("bad id bound", bound_);
    if (w_[4]) return fail("bad schema");
    if (!ids_.resize(bound_) || !deco_index_.resize(bound_)) return fail("out of memory");
    for (Id& x : ids_) x.blk = kNo;
    for (uint32_t& d : deco_index_) d = kNo;
    upper_left_ = opt_.stage != Stage::kFragment;
    tess_ = opt_.tess;
    if (!pass_a() || (tess_stage() && !tess_modes()) || !finish_decorations() || !pass_b()) return false;
    if (opt_.stage == Stage::kFragment && !upper_left_) return fail("fragment shader without OriginUpperLeft");
    if (opt_.stage == Stage::kCompute && !compute_modes()) return false;
    if (opt_.stage == Stage::kGeometry && gs_modes_ != 7) return fail("geometry shader without primitive types or vertex count");
    work_max_ = uint64_t{n_} * 64 + (1u << 20);

    const Func& f = funcs_[ids_[entry_func_].a];
    funcs_[ids_[entry_func_].a].active = 1;
    Scope s;
    s.kind = kSFunc, s.main = 1;
    scopes_.push(s);
    out_ = &code_;
    const uint8_t pend = emit_seq(f.first_block, kNo, false);
    (void)pend;
    if (!ok()) return false;
    // A trailing return of main is at nesting depth 0: its output copy marker ends the shader.
    if (m_.stage == Stage::kGeometry) { // OpEmitVertex copied the outputs
        if (!code_.empty() && code_.back().op == Op::kRet) code_.pop();
    } else if (!code_.empty() && code_.back().op == Op::kRet && code_.size() >= 2 && code_[code_.size() - 2].op == Op::kNop)
        code_.pop();
    else
        emit(Op::kNop).unit = 1; // final output copies
    if (!map_outputs() || !assemble() || !assign_bindings()) return false;
    const char* e = nullptr;
    if (!gpu::shader::compact_temps(m_, &tcls_, &e)) return fail(e ? e : "temp compaction failed");
    if (!validate(m_, &e)) return fail(e ? e : "IR validation failed");
    if (refl_) {
        refl_->stage = m_.stage;
        refl_->origin_upper_left = upper_left_, refl_->pixel_center_integer = pixel_int_;
        refl_->early_fragment_tests = early_, refl_->depth_replacing = depth_repl_, refl_->uses_discard = discard_;
        if (refl_->inputs.failed() || refl_->outputs.failed() || refl_->ubos.failed() || refl_->textures.failed() ||
            refl_->sbufs.failed() || refl_->images.failed())
            return fail("out of memory");
    }
    return true;
}

} // namespace gpu::shader::spv

namespace gpu::shader {

bool spirv_to_ir(const uint32_t* words, size_t count, const SpirvOptions& opt, Module& out, SpirvReflection* refl,
                 SpirvError* err) {
    out = Module{}; // what both had is from before the session
    if (refl) *refl = SpirvReflection{};
    SpirvError e;
    bool ok = false;
    const bool fits = usr::Session::run([&] {
        // Opposite byte order (SPIR-V 2.3: the magic number gives the endianness): parse a swapped copy.
        const uint32_t* w = words;
        Vec<uint32_t> swapped;
        if (w && count && w[0] == __builtin_bswap32(spv::kMagic)) {
            (void)swapped.resize(count);
            for (size_t i = 0; i < swapped.size(); ++i) swapped[i] = __builtin_bswap32(w[i]);
            w = swapped.data();
        }
        Module made;
        SpirvReflection r;
        spv::Front f(w, count, opt, made, refl ? &r : nullptr);
        ok = f.run();
        e = f.err;
        if (!ok) return;
        out = static_cast<Module&&>(made); // the moves allocate nothing
        if (refl) *refl = static_cast<SpirvReflection&&>(r);
    });
    if (!fits) e.msg = "out of memory", e.no_memory = true;
    if (err) *err = e;
    return fits && ok;
}

} // namespace gpu::shader
