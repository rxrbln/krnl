// CPU interpreter for the shader IR: groups of 4 lanes in lockstep with per-lane execution masks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"

// A Program is a validated Module pre-decoded once (swizzles, operand files, jump targets).
// A Machine holds the mutable per-thread state (SoA register file, constants, CF stack) and runs up to
// kGroups 4-lane groups at a time: 2x2 fragment quads (lane = x + 2 y, Ddx/Ddy use the quad) or vertices.
// Lane masks have bit 4 * group + lane. Callbacks get one group each. Untrusted shaders are bounded by
// kBudget executed instructions per run: lanes still running when a loop back-edge exceeds it are
// terminated and reported as not completed (vertex: clipped, fragment: killed).
namespace gpu::shader::interp {

constexpr uint32_t kLanes = 4, kAllLanes = 0xf;
constexpr uint32_t kGroups = 4, kRunLanes = kGroups * kLanes;
constexpr uint32_t kBudget = 1u << 22;

// vec4 register for 4 lanes: v[component][lane], raw 32-bit values.
struct alignas(16) Reg {
    uint32_t v[4][kLanes];
};

// Texture instruction for the sampling implementation. Sources are swizzled with float
// modifiers applied; dst receives all four components (masking is done by the interpreter).
struct TexReq {
    Op op;
    uint8_t unit;
    TexTarget target;
    TexRet ret;
    uint32_t lanes; // lanes the result is used for; all four hold valid coordinates
    bool quad;      // lanes form a 2x2 quad: implicit derivatives available
    const Reg* src[3];
    Reg* dst;
    const int8_t* offset = nullptr; // three texel offsets (ir::Inst::offset), null for none
};
using TexFn = void (*)(void* user, const TexReq& req);

// Memory, image and atomic instruction. src[0] holds addresses (.x) or i32 image coordinates, src[1] the stored
// data (components in mask) or atomic operand (.x), src[2] the comparand. Loads fill mask, atomics .x of dst.
struct MemReq {
    Op op;
    uint8_t unit;
    TexTarget target;
    TexRet ret;
    AtomOp atom;
    uint8_t mask;
    uint32_t lanes; // active lanes: only these access memory
    const Reg* src[3];
    Reg* dst;
};
using MemFn = void (*)(void* user, const MemReq& req);
// Geometry shaders: EmitVertex (the outputs hold the vertex) or, with end set, EndPrimitive of a stream in the given lanes
using EmitFn = void (*)(void* user, uint32_t lanes, bool end, uint32_t stream);

// Interpolation op: all components of an input at the centroid (at null), a sample (.x i32) or an offset (.xy f32)
using InterpFn = void (*)(void* user, Op op, uint32_t input, const Reg* at, Reg* dst);

struct Program;

// m must have passed validate(); returns nullptr on allocation failure or malformed input.
Program* create(const Module& m);
void destroy(Program* p);

struct Info {
    Stage stage;
    uint32_t inputs, outputs, temps;
    bool kills, writes_depth, early_depth, derivs; // derivs: Ddx/Ddy or implicit-LOD texturing
    bool per_sample;                               // FS: see per_sample(const Module&)
    bool color0_all;                               // FS: kColor 0 goes to every render target
    bool straight;                                 // no control flow, kills or stores: idle lanes may run
    bool pass;                                     // every output is an input as it is, see pass_input()
    bool barrier;                                  // CS, TCS: has Barrier instructions
    bool stores;                                   // writes global memory or images (stores, atomics)
    uint32_t local_size[3], shared_bytes;          // CS: workgroup size and shared memory
    GsPrim gs_in, gs_out;                          // GS: primitive types and vertex limit
    uint32_t gs_max_vertices, gs_invocations;
    uint32_t vertices;                             // input registers per input, 1 except for GS, TCS and TES
    uint32_t patch_vertices;                       // TCS: output vertices
    Domain domain;                                 // TES: domain and modes
    Spacing spacing;
    bool ccw, point_mode;
};
const Info& info(const Program* p);
const Io& input(const Program* p, uint32_t i);
const Io& output(const Program* p, uint32_t i);
uint32_t find_output(const Program* p, Sem sem, uint8_t index); // ~0u if not written
// Word of component c of output o of a vertex in the memory of an output patch; those of the patch are in vertex 0
inline uint32_t patch_word(const Info& i, uint32_t vertex, uint32_t o, uint32_t c) { return (vertex * i.outputs + o) * 4 + c; }
inline uint32_t patch_words(const Info& i) { return patch_word(i, i.patch_vertices, 0, 0); }
uint32_t pass_input(const Program* p, uint32_t output);         // Info::pass: the input an output is

class Machine {
public:
    Machine() = default;
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    // Sizes the register file for p, zeroes temps and constants.
    bool bind(const Program* p);
    // Copies constant buffer `binding` (zero padded to its declared size, extra bytes ignored).
    void set_cbuf(uint16_t binding, const uint8_t* bytes, uint64_t n);
    void set_tex(TexFn fn, void* user) { tex_ = fn, tex_user_ = user; }
    void set_mem(MemFn fn, void* user) { mem_ = fn, mem_user_ = user; }
    void set_interp(InterpFn fn, void* user) { interp_ = fn, interp_user_ = user; } // without: the value in the register
    void set_emit(EmitFn fn, void* user) { emit_ = fn, emit_user_ = user; }
    // Control shaders: memory of the output patch, patch_word() words, and the output vertex of each lane
    void set_patch(uint32_t* words, const uint32_t* vertex, uint32_t lanes) {
        patch_ = words;
        for (uint32_t l = 0; l < lanes && l < kRunLanes; ++l) patch_vtx_[l] = vertex[l];
    }

    // Registers of lane group `group`; the groups of a register follow each other
    Reg* in(uint32_t i, uint32_t vertex = 0, uint32_t group = 0) { return file_.data() + (in_base_ + vertex * inputs_ + i) * kGroups + group; }
    Reg* out(uint32_t i, uint32_t group = 0) { return file_.data() + (out_base_ + i) * kGroups + group; }
    uint32_t group() const { return group_; } // of the callback running

    // Runs the lanes in `lanes` (quad: fragment 2x2 quad semantics). Outputs are zeroed first.
    // Returns the lanes that completed: not killed and within the instruction budget.
    uint32_t run(uint32_t lanes, bool quad);

    // Compute and control shaders: start() then resume() until it returns true; with barriers, resume() returns false at each
    // Barrier, so the caller runs every other group of the workgroup up to it before resuming this one.
    void start(uint32_t lanes, bool quad, bool barriers);
    bool resume();

private:
    struct Frame {
        uint32_t saved, alt, cont, loop;
    };
    struct State {
        uint32_t lanes = 0, exec = 0, done = 0, killed = 0, sp = 0, loop = 0, n = 0, pc = 0, ng = 1;
        bool quad = false, barriers = false;
    };

public:
    // Registers and control state of one invocation group, swapped in and out between barriers
    struct Context {
        State s;
        Vec<Reg> file;
        Vec<Frame> stack;
    };
    bool fork(Context& c) const; // a copy of the current registers
    void swap(Context& c);

    // Executed instruction count of the last run (for tests and statistics).
    uint32_t executed() const { return executed_; }

private:
    State s_;
    MemFn mem_ = nullptr;
    void* mem_user_ = nullptr;
    InterpFn interp_ = nullptr;
    void* interp_user_ = nullptr;
    EmitFn emit_ = nullptr;
    void* emit_user_ = nullptr;
    const Program* p_ = nullptr;
    Vec<Reg> file_;     // temps | inputs | outputs, kGroups each
    Vec<uint32_t> uni_; // immediates | constant buffers, 4 words per vec4
    Vec<Frame> stack_;
    uint32_t in_base_ = 0, out_base_ = 0, executed_ = 0, group_ = 0, inputs_ = 0;
    uint32_t* patch_ = nullptr;
    uint32_t patch_vtx_[kRunLanes] = {};
    TexFn tex_ = nullptr;
    void* tex_user_ = nullptr;
};

} // namespace gpu::shader::interp
