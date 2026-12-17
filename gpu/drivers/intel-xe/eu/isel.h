// Intel shader compiler: instruction selection state shared by isel.cc, stage.cc, geom.cc, tess.cc and compute.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-xe/eu/cg_int.h"
#include "drivers/intel-xe/eu/msg.h"

namespace fb::xe::eu::cg {

// Operand: a physical register / immediate, or virtual register v (Reg::nr is assigned by allocate()).
struct Opnd {
    Reg r;
    uint32_t v = kNoV;
};

inline constexpr uint32_t kMaxMlen = 11; // GRFs of one sampler payload (brw MAX_SAMPLER_MESSAGE_SIZE)

// Steps of a Gfx6 geometry program in place of EMIT, in Inst::unit (geom60.cc)
enum class Gs6 : uint8_t {
    kEmit,   // not lowered
    kInfo,   // dst.x = maximum of the stream output index, dst.y = g0.2
    kSync,   // s0.x = FF_SYNC sizes, s1.x = primitives; dst.x = first stream output index
    kWrite,  // the outputs as a vertex with the flags s0.x
    kStream, // s0 to element s1.x of stream output declaration dst.index; dst.sat: waits until it is written
    kTail,   // reached by lanes that returned, too
    kEnd,    // s0.x = primitives streamed out
};
const char* lower_gs6(const gpu::shader::Module& in, const CgOptions& o, gpu::shader::Module& out);

class Isel {
public:
    Isel(const gpu::shader::Module& mod, const CgOptions& opt, const Gen& gen, uint32_t width, Program& prog)
        : m(mod), o(opt), p(prog), g(gen), simd(width), wr(width / 8), live_flag(gen.verx10 < 70 ? 1 : 2) {}
    const char* run();

    Vec<VInst> code;
    Vec<VReg> regs;
    uint32_t payload_end = 0; // first GRF after the thread payload

private:
    const gpu::shader::Module& m;
    const CgOptions& o;
    Program& p;
    const Gen& g;
    const uint32_t simd, wr; // dispatch width and the GRFs of one dword per channel
    const uint8_t live_flag;  // flag of the pixels that are not discarded; Gfx6 has f0 only
    const char* err = nullptr;
    VInst sink;
    Vec<uint32_t> tv, ov;   // IR temp / output components -> virtual registers
    Vec<Opnd> in;           // IR input components
    uint32_t push_base = 0, setup_base = 0;
    bool returned = false;
    bool halts = false; // KILL ends the pixel with HALT
    bool live = false;  // stores are only for the pixels in live_flag
    // structured flow; RET inside it sets ret_v and masks the lane off through BREAK or guard IFs
    struct Flow {
        bool loop, ret;
        uint32_t guards;
    };
    Vec<Flow> flow;
    uint32_t top_guards = 0, ret_v = kNoV;
    // FS payload
    uint32_t bary_reg[6] = {}, src_depth_reg = 0, src_w_reg = 0, pos_reg = 0, mask_reg = 0;
    // temp arrays in scratch memory: components in mask, interleaved by lane
    struct ScratchArray {
        uint32_t first, len, base; // base: byte offset within the thread's scratch space
        uint8_t mask, comps;
    };
    Vec<ScratchArray> mem;
    Opnd scratch_hdr, lane_off;
    // constant buffer vec4s pulled by the current IR instruction
    struct Pulled {
        uint16_t buf;
        uint32_t index, rel;
        uint8_t rel_comp;
        Opnd c[4];
    };
    Vec<Pulled> pulled;
    // VUE written: output index per slot, header fields
    Vec<uint32_t> vue_out;
    uint32_t dist_out[8] = {kNoV, kNoV, kNoV, kNoV, kNoV, kNoV, kNoV, kNoV}; // slots 2 and 3: output * 4 + component
    uint32_t point_out = kNoV, layer_out = kNoV, view_out = kNoV;
    // geometry shaders
    struct GsVertexIn { // an input vec4 of a vertex
        uint32_t input, vertex, rel;
        uint8_t rel_comp;
        Opnd c[4];
    };
    struct {
        uint32_t vertices = 0;                            // first GRF of the input vertex handles
        uint32_t max = 0, total = 0, stride = 0, base = 0; // vertices; OWORDs of a vertex and before the first
        uint32_t n = 0;                                   // fixed: vertices written
        uint32_t ctl_bits = 0;                            // of control data: strip ends (cuts) or streams (sid)
        bool fixed = false, cuts = false, sid = false, guard = false, ended = false;
        Opnd handle, count, off, bits;                    // URB handle; vertices so far, their OWORDs, control data not yet written
        Opnd even;                                        // CgOptions::gs_strip: 0 for an odd triangle, else 1 << 30
        Vec<uint32_t> words;                              // fixed: control data
        Vec<GsVertexIn> in, used;                         // read at the start / by the current IR instruction
    } gs;
    // control and evaluation shaders, with the vertex handles and inputs of gs
    struct {
        const PatchLayout* layout = nullptr;
        bool flip = false;      // isolines: the first two outer levels change places
        Opnd patch, own;        // URB handle of the patch; OWORDs to the vertex of this invocation, unless there is only one
        Opnd own_in;            // handle of the input vertex with the number of the invocation
        Vec<uint8_t> is_id;     // temp components that hold that number
        Vec<GsVertexIn> used;   // outputs read by the current IR instruction
    } tess;

    uint32_t new_v(uint32_t grfs, RegKind kind = RegKind::kValue);
    Opnd vtmp(Type t);
    Opnd phys(uint32_t nr, Type t);
    Opnd imm(uint32_t bits, Type t);
    Opnd typed(Opnd o, Type t);
    Opnd vreg(uint32_t v, Type t);
    Opnd materialize(Opnd a);
    Opnd whole(Opnd a); // an operand for math instructions of Gfx6: a register per 8 channels without modifiers
    static Opnd part(Opnd o, uint32_t half); // channels 8 * half .. of an operand
    VInst& width(VInst& v, uint32_t exec, uint32_t group = 0);
    VInst& once(VInst& v); // one channel, whatever the execution mask
    static bool commutative(const Inst& i);
    VInst& emit(Op op, Opnd d, Opnd a = {}, Opnd b = {}, Opnd c = {});
    VInst& push(VInst v);
    void fail(const char* e);
    void cmp(uint8_t cm, Opnd a, Opnd b);
    void pmov(Opnd d, Opnd s);
    bool in_loop() const;
    void open_guard();
    void close_guards();
    void flow_end(bool loop);

    uint32_t& temp_v(uint32_t t, uint32_t c);
    uint32_t& out_v(uint32_t o, uint32_t c);
    const gpu::shader::TempArray* array_of(uint32_t idx) const;
    Opnd array_read(const gpu::shader::Src& s, uint32_t comp);
    void array_write(const gpu::shader::Dst& d, uint32_t comp, Opnd val);
    void port_header();
    void plan_scratch();
    const ScratchArray* scratch_array(uint32_t idx) const;
    bool in_memory(const gpu::shader::Dst& d) const;
    bool scratch_addr(const ScratchArray& a, uint32_t idx, uint32_t rel, uint32_t rel_comp, uint32_t comp, Opnd& off);
    Opnd scratch_read(const ScratchArray& a, const gpu::shader::Src& s, uint32_t comp);
    void scratch_write(const ScratchArray& a, const gpu::shader::Dst& d, uint32_t comp, Opnd val);
    Opnd fetch_raw(const gpu::shader::Src& s, uint32_t comp);
    Opnd fetch(const gpu::shader::Src& s, uint32_t comp, Type t, bool mods);
    int32_t push_slot(uint16_t buf, uint32_t vec4) const;
    Opnd push_const(uint32_t slot, uint32_t comp, Type t);
    bool overlaps(const gpu::shader::Inst& in) const;
    Opnd dst_comp(const gpu::shader::Dst& d, uint32_t c);
    void store(const gpu::shader::Dst& d, uint32_t c, Opnd v);
    void live_only(VInst& send);
    void live_vec4(bool one);
    Opnd of_vertex(Opnd v);

    static Op math_op(gpu::shader::Op op, uint8_t& fn);
    void math(uint8_t fn, Opnd d, Opnd a, bool sat = false);
    void mul_word(Opnd d, Opnd a, Opnd w);
    void imul(Opnd d, Opnd a, Opnd b);
    void idiv(Opnd d, Opnd a, Opnd b, bool sign, bool rem);
    void quad_diff(Opnd d, Opnd s, uint32_t from, uint32_t to, bool sat);
    void alu(const gpu::shader::Inst& in, uint32_t c, Opnd d);
    void inst(const gpu::shader::Inst& in);

    // stage.cc: payloads, messages and the program ends
    const char* plan_constants();
    const char* prologue();
    const char* vs_vec4_prologue();
    const char* epilogue();
    Opnd input(uint32_t idx, uint32_t comp);
    bool used_inputs(Vec<uint8_t>& used) const; // components read anywhere
    Opnd pulled_comp(const gpu::shader::Src& s, uint32_t comp);
    void tex(const gpu::shader::Inst& in);
    Opnd cube_lod(const Opnd p[3], const Opnd g[2][3], Opnd size);
    Opnd grad_lod(const Opnd g[2][3], const Opnd* size, uint32_t n);
    void tex_swizzle(const gpu::shader::Inst& in, uint32_t swz, Opnd res[4]);
    bool int_texture(uint32_t unit) const;
    void cube_coord(Opnd c[3]);
    void kill(const gpu::shader::Inst& in);
    Opnd vote(const gpu::shader::Inst& in); // the same in all channels
    Opnd payload(uint32_t grfs, bool last = false);
    void msg_mov(Opnd msg, uint32_t k, Opnd v); // value at GRF k of a payload
    void msg_header(Opnd msg, Opnd v);
    // Sends mlen GRFs of msg and returns the response of rlen GRFs
    Opnd send(const Msg& d, Opnd msg, uint32_t mlen, uint32_t rlen, bool header = false);
    Opnd resp(Opnd r, uint32_t comp, Type t) const; // component comp of a response
    void sample(const SamplerMsg& s, const Vec<Opnd>& arg, Opnd res[4], uint32_t mask, bool sat, uint32_t dw2 = 0);
    void plan_distances();
    void plan_vue();
    uint32_t bary_mode(const gpu::shader::Io& io) const;
    Opnd interpolated(uint32_t input, uint32_t comp, const Opnd* x, const Opnd* y); // x and y per 8 channels
    void interpolate(const gpu::shader::Inst& in);
    Opnd sample_id();
    void sample_offsets(Opnd xy[2]); // position of the sample in the pixel
    const char* place_attrs(); // at: attribute of each input
    Vec<uint32_t> attr_at;
    Opnd vue_comp(uint32_t slot, uint32_t comp);
    void vue_write(Opnd handle, uint32_t at, const Opnd* off, bool eot);
    // The same for the two vertices of a vec4 dispatch; at and off in 32 byte units
    void vue_write_vec4(uint32_t at, const Opnd* off, bool eot);
    Opnd urb_header_vec4(uint32_t rows, const Opnd* off, const Opnd* channels, bool last);
    void urb_row_vec4(Opnd msg, uint32_t row, Opnd v[4]);
    void rt_writes();

    // geom.cc
    const char* gs_prologue();
    const char* gs_plan();
    Opnd gs_handle(uint32_t v);
    const char* gs_vec4_prologue();
    uint32_t gs_slot(const gpu::shader::Io& io) const; // kNoV: the vertex shader does not write it
    void gs_read(Opnd handle, GsVertexIn& e);
    Opnd gs_attr(uint32_t vertex, uint32_t slot, uint32_t comp) const;
    void gs_read_vec4(GsVertexIn& e);
    void gs_vertex(uint32_t at, const Opnd* off, bool eot);
    Opnd live_or_zero(Opnd v);
    Opnd gs_input(const gpu::shader::Src& s, uint32_t comp);
    void gs_emit(uint32_t stream);
    void gs_end_prim();
    void gs_write_ctl();
    void gs_end();

    bool fixed_inputs(Vec<GsVertexIn>& need) const; // read from a vertex known at compile time, or from the patch

    // tess.cc
    const char* hs_prologue();
    const char* ds_prologue();
    uint32_t patch_slot(const gpu::shader::Io& io) const;
    bool by_id(const gpu::shader::Src& s) const; // the index is the invocation id
    Opnd hs_handle(Opnd idx, uint32_t first);
    Opnd vertex_offset(const gpu::shader::Src& s);
    void patch_read(const gpu::shader::Io& io, const gpu::shader::Src& s, Opnd c[4]);
    void tess_read(const gpu::shader::Src& s, GsVertexIn& e);
    Opnd hs_output(const gpu::shader::Src& s, uint32_t comp);
    void hs_store(const gpu::shader::Dst& d);
    void hs_end();

    // geom60.cc
    const char* gs6_prologue();
    void gs6(const gpu::shader::Inst& in);

    // compute.cc
    const char* cs_prologue();
    void cs_end();
    void sync(uint8_t fn);
    void fence();
    void barrier();
    bool slm_range(Opnd a, uint32_t bytes, bool& pred);
    Opnd selected(Opnd v, bool pred);
    void mem_access(const gpu::shader::Inst& in);
    void mem_atomic(const gpu::shader::Inst& in);
    void atomic_result(const gpu::shader::Inst& in, Opnd old);
    ImageAccess image_access(uint32_t unit) const;
    Opnd y_tiled(const gpu::shader::Inst& in, const ImageAccess& ia, Opnd x, Opnd y, Opnd z, Opnd pitch);
    void image(const gpu::shader::Inst& in);
    void raw_image(const gpu::shader::Inst& in, const ImageAccess& ia, Opnd at, const Opnd val[4], Opnd cmpv,
                   uint32_t back, Opnd raw[4]);
    Opnd calc(Op op, Type t, Opnd a, Opnd b = {}, Opnd c = {});
    Opnd power(Opnd x, float e);
    Opnd unpack_channel(const ImageAccess& ia, const Opnd raw[4], uint32_t k);
    Opnd pack_texel(const ImageAccess& ia, const Opnd v[4], uint32_t dword = 0);
    Opnd pack_ufloat(Opnd x, uint32_t man);
    Opnd unpack_ufloat(Opnd v, uint32_t man);
    Opnd choose(Opnd a, Opnd b);

    // compute60.cc
    uint32_t thread6 = 0; // register of CsThread6
    const char* cs6_start();
    Opnd cs6_thread(uint32_t dw) const;
    void cs6_lanes();
    void fence6();
    void barrier6();
    Opnd dwords(Opnd bytes);
    Opnd behind(Opnd a, uint32_t add);
    bool inside6(const gpu::shader::Inst& in, bool buf, Opnd at, bool& pred);
    Opnd surface6(bool buf, Opnd at);
    void mem_access6(const gpu::shader::Inst& in);
    void mem_atomic6(const gpu::shader::Inst& in, Atomic op);
    Opnd dword6(uint8_t bti, Opnd at, const Opnd* v, bool pred);
    Opnd atomic6(Atomic op, uint8_t bti, Opnd at, Opnd v, Opnd c, bool pred);
    void raw_image6(const gpu::shader::Inst& in, Atomic op, const ImageAccess& ia, Opnd at, const Opnd val[4], Opnd cmpv,
                    Opnd raw[4]);
};

} // namespace fb::xe::eu::cg
