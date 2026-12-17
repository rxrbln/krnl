// SPIR-V frontend internals shared by the translation units under spirv/
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/spirv.h"
#include "core/shader/spirv/defs.h"
#include "common/session.h"

namespace gpu::shader::spv {

constexpr uint32_t kNo = 0xffffffffu;
constexpr uint32_t kMaxSlots = 1u << 16;     // vec4 registers of one type in register form
constexpr uint32_t kMaxTempsPre = 1u << 20;  // temps before compaction
constexpr uint32_t kMaxCodePre = 1u << 20;   // emitted instructions
constexpr uint32_t kMaxPool = 1u << 20;      // constant / value pool entries
constexpr uint32_t kMaxDepth = 96;           // nested constructs and calls
constexpr uint8_t kMaxTypeDepth = 24;

enum IdKind : uint8_t { kIdNone, kIdType, kIdConst, kIdVal, kIdPtr, kIdRes, kIdFunc, kIdLabel, kIdGlsl, kIdIgnore, kIdGroup };

struct Id {
    uint8_t kind = kIdNone;
    uint8_t local = 0; // result of a function body instruction (reset per inlined call)
    uint8_t phi = 0;
    uint32_t type = 0; // result type id
    uint32_t a = 0;    // payload: type / cpool slot / srcs index / ptr / res / func / block
    uint32_t blk = kNo; // defining block of a phi
};

enum TypeKind : uint8_t { kTVoid, kTBool, kTInt, kTFloat, kTVec, kTMat, kTArr, kTRtArr, kTStruct, kTPtr, kTFunc, kTImage, kTSampler, kTSampled };

struct Type {
    uint8_t kind = 0;
    uint8_t scalar = 0; // leaf scalar kind of scalars, vectors and matrices
    uint8_t sign = 0;
    uint8_t comps = 1;  // vector size; rows of a matrix
    uint8_t depth = 0;  // nesting depth
    uint8_t dim = 0, shadow = 0, arrayed = 0, ms = 0, sampled = 0, format = 0;
    uint32_t elem = 0;   // component / column / element / pointee / image / return type id
    uint32_t count = 0;  // matrix columns, array length, struct members, function parameters
    uint32_t slots = 0;  // vec4 registers in register form, kNo when too large
    uint32_t elems = 1;  // descriptor elements (arrays of images / samplers / blocks)
    uint32_t first = 0;  // struct: members_ index; function: params_ index
    uint32_t stride = 0; // ArrayStride
    uint32_t storage = 0;
    uint32_t block = 0;  // struct decorated Block / BufferBlock (1 / 2)
};

enum DecoFlag : uint16_t {
    kDFlat = 1, kDNoPersp = 2, kDCentroid = 4, kDBlock = 8, kDBufferBlock = 16, kDRowMajor = 32, kDColMajor = 64,
    kDSample = 128, kDPatch = 256, kDInvariant = 512,
};

struct Deco {
    uint32_t location = kNo, component = 0, builtin = kNo, set = 0, binding = 0, offset = kNo;
    uint32_t array_stride = 0, matrix_stride = 0, spec_id = kNo, index = 0, input_index = kNo;
    uint16_t flags = 0;
};

struct Member {
    uint32_t type = 0, slot = 0;
    Deco d;
};

struct DecRec {
    uint32_t target, member, kind, value, next;
};

enum Backing : uint8_t { kBReg, kBIn, kBOut, kBUbo, kBPush, kBRes, kBSsbo, kBShared, kBControl }; // kBSsbo, kBShared: compute memory; kBControl: control shader outputs

struct Var {
    uint32_t id = 0, sc = 0, type = 0; // pointee type id
    uint8_t backing = kBReg, arr = 0, mapped = 0;
    uint32_t base = kNo;  // reg/out: temps; in: srcs_; ubo: first cbuf key; res: descriptor key; shared: bytes
    uint32_t wbase = kNo; // out: written_ flags
    uint32_t ibase = kNo; // in: srcs_ of the inputs themselves, also when copied to temps
    uint32_t vslots = 0;  // in, control: slots of one vertex of an array of vertices, 0 for all others
};

struct Ptr {
    uint32_t var = 0, type = 0;
    uint32_t off = 0;                  // slots (registers), bytes (buffers)
    uint32_t elem = 0;                 // descriptor element (resources, arrays of blocks)
    uint32_t dyn = kNo;                // temp holding a dynamic offset in the same unit
    uint32_t vdyn = kNo;               // temp holding the dynamic vertex of an array of vertices
    uint32_t dfirst = 0, dlen = 0, dstep = 0; // slots dyn may select (tessellation interfaces), its multiple
    uint32_t dcomp = kNo;              // temp holding a dynamic vector component (registers)
    uint32_t cstride = 4, mstride = 0; // buffers
    uint32_t texel = kNo;              // OpImageTexelPointer: texels_ index
    uint32_t edyn = kNo, ecount = 0;   // arrays of blocks: temp holding a dynamic element, elements from elem
    uint8_t edyn_c = 0;
    uint8_t dyn_c = 0, vdyn_c = 0, dcomp_c = 0, comp = 0xff, row_major = 0, dyn16 = 1, vcomps = 4;
};

struct Res {
    uint32_t ivar = kNo, ielem = 0, svar = kNo, selem = 0, itype = 0;
    uint32_t dyn = kNo, count = 0; // dynamic element offset temp (image or sampler side), elements from the base
    uint8_t dyn_c = 0, dyn_smp = 0;
};

struct Func {
    uint32_t id = 0, type = 0, ret = 0, begin = 0, end = 0, first_block = 0, nblocks = 0, params = 0, nparams = 0;
    uint8_t active = 0;
};

struct Block {
    uint32_t label = 0, func = 0, order = 0, begin = 0, body = 0, merge = 0, term = 0, end = 0, preds = 0;
    uint8_t emitted = 0;
};

enum ScopeKind : uint8_t { kSFunc, kSLoop, kSCont, kSSel, kSSwitch };
enum LoopMode : uint8_t { kLoopPlain, kLoopInline, kLoopOnce };
enum Pend : uint8_t { kPendSw = 1, kPendRet = 2, kLoopRet = 4, kLoopBrk = 8 };

struct Scope {
    uint8_t kind = 0, mode = 0, main = 0;
    uint32_t merge = kNo, cont = kNo, header = kNo, next_case = kNo;
    uint32_t flag = kNo, fall = kNo, ret = kNo, ret_type = 0;
};

struct UnitKey {
    uint32_t ivar, ielem, svar, selem;
    uint8_t unit;
};

struct CbufKey {
    uint32_t var, elem, vec4s;
    uint32_t size_off; // byte offset of the bound range size in the sizes cbuf, kNo when not queried
};

struct SbufKey {
    uint32_t var, elem, size_off;
    bool writes;
};

struct ImgKey {
    uint32_t var, elem;
    ImageBinding info;
};

struct TexelPtr {
    Res r;
    uint32_t coord; // temp holding the i32 coordinates
};

constexpr uint16_t kSizesBuf = 0xffff; // placeholder cbuf of the storage buffer sizes until assign_bindings

struct ControlSlot {
    Sem sem = Sem::kGeneric;
    uint8_t index = 0, comp = 0, n = 0;
};
struct OutSlot {
    uint32_t temp;
    uint16_t out;
    uint8_t mask, swizzle;
};

struct IoLeaf {
    uint32_t slot, loc, builtin, belem;
    uint8_t comp, n, scalar, sign;
    uint16_t flags;
};

// A fetched instruction with bounds-checked operand access.
struct In {
    const uint32_t* w = nullptr;
    uint32_t off = 0;
    uint16_t wc = 0, op = 0;
    uint32_t operator[](uint32_t i) const { return i < wc ? w[off + i] : 0; }
};

bool tess_mode(uint32_t mode, uint32_t value, SpirvTessModes& t);

class Front {
public:
    Front(const uint32_t* w, size_t n, const SpirvOptions& o, Module& m, SpirvReflection* r) : w_(w), n_(n), opt_(o), m_(m), refl_(r) {}
    bool run();
    SpirvError err;

    // module.cc
    bool fail(const char* msg, uint32_t detail = 0);
    bool ok() const { return !bad_; }
    In fetch(uint32_t off) const;
    bool pass_a();
    bool finish_decorations();
    bool pass_b();
    bool global_inst(const In& in);
    bool define_type(const In& in);
    bool define_const(const In& in);
    bool spec_op(const In& in);
    bool define_var(const In& in, bool local);
    bool assign_bindings();
    bool map_input(Var& v);
    bool collect_io(uint32_t type, const Deco& d, uint32_t& loc, uint32_t slot, uint16_t flags, uint32_t builtin, uint32_t depth);
    bool map_outputs();
    bool assemble();
    uint32_t push_block_size(uint32_t tid);
    uint8_t res_kind(uint32_t var);
    bool storage_var(uint32_t var);
    uint32_t cbuf_key(uint32_t var, uint32_t elem);

    // id / type / value helpers (module.cc)
    Id& id(uint32_t x);
    const Type* ty(uint32_t tid);
    const Type* val_type(uint32_t vid);
    bool is_value(uint32_t vid);
    uint8_t slot_comps(uint32_t tid, uint32_t slot);
    uint32_t member_slot_type(uint32_t tid, uint32_t slot, uint32_t& base);
    const Deco& deco(uint32_t x);
    uint32_t add_type(const Type& t);
    uint32_t cpool_alloc(uint32_t slots);
    const uint32_t* cslot(uint32_t vid, uint32_t slot);
    bool const_u32(uint32_t vid, uint32_t& v);

    // emission helpers (inst.cc)
    uint32_t temp(uint32_t n = 1, uint8_t var_class = 0);
    Inst& emit(Op op, const Dst& d = {}, const Src& a = {}, const Src& b = {}, const Src& c = {});
    Src op1(Op op, uint8_t n, const Src& a);
    Src op2(Op op, uint8_t n, const Src& a, const Src& b);
    Src op3(Op op, uint8_t n, const Src& a, const Src& b, const Src& c);
    Src imm_s(uint32_t bits);
    Src imm_f(float f);
    Src imm4(uint32_t x, uint32_t y, uint32_t z, uint32_t w);
    Src imm4f(float x, float y, float z, float w);
    uint32_t imm_lookup(const uint32_t* l, bool scalar);
    Src vsrc(uint32_t vid, uint32_t slot = 0);
    uint32_t srcs_alloc(uint32_t n);
    void set_val(uint32_t rid, uint32_t type, uint32_t base);
    void set_src(uint32_t rid, uint32_t type, const Src& s);
    uint32_t val_temps(uint32_t rid, uint32_t type, uint32_t n, uint8_t var_class = 0);
    Src gather(const Src* s, const uint8_t* c, uint8_t n);
    Src to_temp(const Src& s, uint8_t n);
    void copy_slots(uint32_t dst_temp, uint32_t vid, uint32_t type, uint32_t nslots, uint32_t first = 0);
    uint8_t slot_mask(uint32_t tid, uint32_t slot) { const uint8_t c = slot_comps(tid, slot); return static_cast<uint8_t>((1u << c) - 1); }
    // Dynamically indexed descriptor arrays: f runs for each element under the condition that the index selects it
    template <class F> bool each_elem(const Ptr& p, F&& f) {
        if (p.edyn == kNo) return f(p);
        for (uint32_t k = 0; k < p.ecount && ok(); ++k) {
            Ptr q = p;
            q.edyn = kNo, q.elem += k;
            emit(Op::kIf, {}, op2(Op::kIEq, 1, rsrc(p.edyn, swz_rep(p.edyn_c)), imm_s(k)));
            if (!f(q)) return false;
            emit(Op::kEndIf);
        }
        return ok();
    }
    template <class F> bool each_res(const Res& r, F&& f) {
        if (r.dyn == kNo) return f(r);
        for (uint32_t k = 0; k < r.count && ok(); ++k) {
            Res q = r;
            q.dyn = kNo, q.ielem += k;
            emit(Op::kIf, {}, op2(Op::kIEq, 1, rsrc(r.dyn, swz_rep(r.dyn_c)), imm_s(k)));
            if (!f(q)) return false;
            emit(Op::kEndIf);
        }
        return ok();
    }

    // instructions (inst.cc)
    bool emit_block(const Block& b);
    bool emit_inst(const In& in);
    bool arith(const In& in);
    bool compare(const In& in);
    bool wide_op(const In& in);
    bool matrix_op(const In& in);
    bool composite(const In& in);
    bool convert(const In& in);
    bool bitfield(const In& in);
    bool access_chain(const In& in);
    bool load(uint32_t rid, uint32_t type, uint32_t pid);
    bool store(uint32_t pid, uint32_t vid);
    bool interpolate(uint32_t rid, uint32_t type, uint32_t pid, Op op, const Src& at);
    bool load_ptr(const Ptr& p0, uint32_t rid, uint32_t type);
    bool store_ptr(const Ptr& p, uint32_t vid, uint32_t slot0);
    bool dyn_block_load(const Ptr& p, uint32_t rid, uint32_t type);
    bool buf_load(const Ptr& p, uint32_t type, uint32_t out_base, uint32_t depth);
    bool array_length(const In& in);
    bool materialize_input(Var& v);
    bool declare_array(Var& v);
    bool dyn_index(Ptr& p, uint32_t idx_id, uint32_t scale, bool bytes);
    Src dyn_rel(const Ptr& p, Src s);
    void mark_written(const Ptr& p, uint32_t type);
    Src sel_comp(const Src& v, const Src& idx, uint8_t n);
    Src bool_or(const Src& a, const Src& b);

    // control flow (cfg.cc)
    uint8_t emit_seq(uint32_t blk, uint32_t stop, bool loop_header_entered);
    uint8_t emit_loop(uint32_t blk);
    int transfer(uint32_t from, uint32_t to, uint32_t stop, bool copies, uint8_t& pend);
    uint8_t arm(uint32_t from, uint32_t to, uint32_t merge);
    uint8_t cond_branch(uint32_t from, const In& in, uint32_t merge, uint32_t stop, bool& end, uint32_t& next);
    uint8_t switch_branch(uint32_t from, const In& in, uint32_t merge);
    uint8_t ret_exit(const In& in);
    void after_nested(uint8_t& pend, uint32_t& guards);
    bool phi_copies(uint32_t from_label, uint32_t to_blk);
    uint32_t phi_val(uint32_t pid);
    bool call(const In& in);
    bool reset_locals(const Func& f);
    uint32_t block_of(uint32_t label);
    bool inside_loop() const;
    bool case_top() const;
    int scope_func() const;
    void close_loop(uint32_t loop_start);

    // GLSL.std.450 (glsl.cc)
    bool ext_inst(const In& in);
    Src atan_poly(const Src& t, uint8_t n);
    Src atan2_core(const Src& y, const Src& x, uint8_t n);
    Src det(const Src* cols, uint32_t n);
    bool inverse(uint32_t rid, uint32_t type, uint32_t mid);
    Src f2h(const Src& f);
    Src h2f(const Src& h);
    Src umsb(const Src& v, uint8_t n);

    // compute (compute.cc)
    uint32_t mem_size(uint32_t tid, uint32_t depth = 0);
    uint32_t sbuf_key(uint32_t var, uint32_t elem, bool writes);
    bool img_unit(const Res& r, bool writes, uint8_t& unit, const Type*& it);
    Src mem_addr(const Ptr& p, uint32_t boff);
    bool mem_access(const Ptr& p, uint32_t type, uint32_t base, uint32_t vid, bool st);
    bool atomic(const In& in);
    bool barrier(const In& in);
    bool texel_ptr(const In& in);
    bool image_cs(const In& in);
    bool image_size_cs(const In& in);
    bool compute_modes();
    bool assign_compute(); // storage buffers and images; graphics stages: storage buffers only
    bool compute_input(uint32_t builtin, Sem& sem);

    // tessellation (tess.cc)
    bool tess_modes();
    bool per_vertex(uint32_t vid, const Type* t);
    bool tess_input(IoLeaf& l, Sem& sem, uint32_t& index);
    bool map_control(Var& v);
    uint32_t control_reg(const ControlSlot& c);
    Src tess_src(const Ptr& p, uint32_t s);
    bool tess_load(const Ptr& p, uint32_t rid, uint32_t type);
    bool control_store(const Ptr& p, uint32_t type, uint32_t vid, uint32_t slot0);
    bool control_init(uint32_t pid, uint32_t vid);
    bool tess_stage() const { return m_.stage == Stage::kTessCtrl || m_.stage == Stage::kTessEval; }
    // Accesses with a dynamic index read or write the interface itself instead of a copy of all of it
    bool tess_io(const Var& v) const { return v.backing == kBControl || (tess_stage() && v.backing == kBIn && v.vslots); }

    // images (image.cc)
    bool image_inst(const In& in);
    bool res_unit(const Res& r, bool dref, uint8_t& unit, TexTarget& tgt, const Type*& it);
    int8_t toff_[3] = {}; // native texel offsets of the next sampling instructions
    bool native_offset(const Src& off, uint8_t spatial, TexTarget tgt);
    Inst* tex_op(const Res& r, const uint8_t* units, const Src* conds, uint32_t n, TexTarget tgt, Op op, const Dst& d,
                 const Src& a, const Src& b = {}, const Src& c = {});
    bool load_res(const Ptr& p, uint32_t rid, uint32_t type);

    // input
    const uint32_t* w_;
    size_t n_;
    const SpirvOptions& opt_;
    Module& m_;
    SpirvReflection* refl_;
    uint32_t bound_ = 0, version_ = 0, cur_ = 0;
    bool bad_ = false;

    // module tables
    Vec<Id> ids_;
    Vec<Deco> decos_;
    Vec<DecRec> recs_, mrecs_;
    Vec<uint32_t> mhead_;
    Vec<uint32_t> groups_; // pairs: group, target / (group, target, member) triples in gmembers_
    Vec<uint32_t> gmembers_;
    Vec<Type> types_;
    Vec<Member> members_;
    Vec<uint32_t> params_;
    Vec<uint32_t> cpool_;
    Vec<Src> srcs_;
    Vec<Var> vars_;
    Vec<Ptr> ptrs_;
    Vec<Res> res_;
    Vec<Func> funcs_;
    Vec<Block> blocks_;
    Vec<Scope> scopes_;
    Vec<uint8_t> written_, tcls_;
    Vec<Inst> code_, pro_;
    Vec<Inst>* out_ = &code_;
    Vec<UnitKey> units_;
    Vec<TexBinding> unit_info_;
    Vec<uint32_t> deco_index_;
    Vec<CbufKey> cbufs_;
    Vec<SbufKey> sbufs_;
    Vec<ImgKey> imgs_;
    Vec<TexelPtr> texels_;
    Vec<OutSlot> outslots_;
    Vec<ControlSlot> control_;
    SpirvTessModes tess_;
    Vec<IoLeaf> leaves_;
    Vec<uint32_t> scratch_;
    Vec<uint32_t> ihash_, shash_, staged_;
    uint32_t staged_pos_ = 0;
    struct BufItem {
        uint32_t tid, off, cstride, mstride, slot;
        uint8_t row_major;
    };
    Vec<BufItem> item_stack_;
    uint32_t ihash_n_ = 0, shash_n_ = 0, pack_imm_ = kNo;
    uint8_t pack_lanes_ = 4;

    uint32_t entry_ = kNo, entry_func_ = kNo, mem_model_ = 0;
    uint64_t work_ = 0, work_max_ = 0;
    uint32_t depth_ = 0;
    uint32_t push_size_ = 0, push_vec4s_ = 0, cur_blk_ = kNo, nsizes_ = 0;
    uint32_t frag_coord_ = kNo, layer_in_ = kNo; // FS inputs of input attachment reads
    uint32_t local_size_[3] = {1, 1, 1}, local_id_[3] = {kNo, kNo, kNo}, shared_ = 0;
    uint32_t gs_modes_ = 0; // input primitive 1, output primitive 2, vertex count 4
    Inst sink_;
    bool upper_left_ = false, pixel_int_ = false, early_ = false, depth_repl_ = false, discard_ = false;
};

inline uint8_t mask_n(uint32_t n) { return static_cast<uint8_t>((1u << (n > 4 ? 4 : n)) - 1); }
inline Src comp(const Src& s, uint8_t c) { return swizzled(s, swz_rep(c)); }
inline uint32_t f2u(float f) { return __builtin_bit_cast(uint32_t, f); }
inline float u2f(uint32_t u) { return __builtin_bit_cast(float, u); }

// Bottom-up merge sort of indices; less(a, b) compares two indices.
template <class Less> bool sort_idx(Vec<uint32_t>& v, Less less) {
    Vec<uint32_t> t;
    if (!t.resize(v.size())) return false;
    for (size_t w = 1; w < v.size(); w *= 2) {
        for (size_t lo = 0; lo < v.size(); lo += 2 * w) {
            const size_t mid = lo + w < v.size() ? lo + w : v.size(), hi = lo + 2 * w < v.size() ? lo + 2 * w : v.size();
            size_t a = lo, b = mid, o = lo;
            while (a < mid && b < hi) t[o++] = less(v[b], v[a]) ? v[b++] : v[a++];
            while (a < mid) t[o++] = v[a++];
            while (b < hi) t[o++] = v[b++];
        }
        for (size_t i = 0; i < v.size(); ++i) v[i] = t[i];
    }
    return true;
}

bool has_result(uint16_t op);

} // namespace gpu::shader::spv
