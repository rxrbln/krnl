// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "core/shader/interp.h"
#include "drivers/amd-rdna/rdna_cg.h"
#include "video/nv12.h"
#include <cassert>
#include <cstdio>

namespace nv = gpu::video::nv12;
namespace s = gpu::shader;
namespace i = s::interp;
using namespace fb::rdna;
using gpu::video::Format;

struct Buffers {
    // Visible 4x2 red / blue, padded to 8-byte stride and four luma rows.
    uint32_t src[24] = {0x29295151, 0, 0x29295151, 0, 0, 0, 0, 0, 0x6ef0f05a, 0};
    uint32_t dst[6][12]{};
};

static void memory(void* ptr, const i::MemReq& req) {
    auto& b = *static_cast<Buffers*>(ptr);
    for (unsigned lane = 0; lane < 4; ++lane) {
        if (!(req.lanes & (1u << lane))) continue;
        uint32_t off = req.src[0]->v[0][lane];
        assert(!(off & 3));
        if (req.op == s::Op::kLdG) {
            assert(req.unit == 1 && off < sizeof(b.src));
            req.dst->v[0][lane] = b.src[off / 4];
        } else {
            assert(req.op == s::Op::kStG && !req.unit && off < sizeof(b.dst));
            b.dst[off / 48][(off % 48) / 4] = req.src[1]->v[0][lane];
        }
    }
}

static void check_sampling(Format format) {
    s::Module m;
    assert(nv::build(m, format) && s::validate(m));
    ComputeShader cs;
    assert(compile_compute(Isa::kGfx103, m, cs));
    auto* program = i::create(m);
    i::Machine cpu;
    assert(program && cpu.bind(program));
    Buffers b;
    cpu.set_mem(memory, &b);
    auto* src = reinterpret_cast<uint8_t*>(b.src);
    // Distinct chroma in each column and row detects both axis swaps and
    // incorrect subsampling. Visible image is 4x3 with four allocated rows.
    auto luma = [](unsigned x, unsigned y) { return 16 + int(40*x + 32*y); };
    auto cb = [](unsigned x, unsigned y) { return 32 + int(36*x + 28*y); };
    auto cr = [](unsigned x, unsigned y) { return 224 - int(28*x + 40*y); };
    for (unsigned y = 0; y < 3; ++y) {
        for (unsigned x = 0; x < 4; ++x) {
            if (format == Format::YUYV) {
                src[y*8 + x*2] = luma(x, y);
                src[y*8 + x*2 + 1] = (x & 1) ? cr(x/2, y) : cb(x/2, y);
            } else {
                src[y*8 + x] = luma(x, y);
                if (format == Format::Y8 || (format == Format::YUV440 && y >= 2)) continue;
                src[32 + y*8 + x] = cb(x, y);
                src[(format == Format::YUV440 ? 48 : 64) + y*8 + x] = cr(x, y);
            }
        }
    }
    for (unsigned range = 0; range < 2; ++range) {
        nv::Params params{};
        assert(nv::setup(params, 4, 3, 48, 4, 3, 8, 32, 6, range, format));
        cpu.set_cbuf(0, reinterpret_cast<const uint8_t*>(&params), sizeof(params));
        for (unsigned y = 0; y < 3; ++y) {
            for (unsigned x = 0; x < 4; ++x) {
                cpu.in(0)->v[0][x] = x;
                cpu.in(0)->v[1][x] = y;
            }
            assert(cpu.run(15, false) == 15);
            for (unsigned x = 0; x < 4; ++x) {
                const unsigned cx = format == Format::YUYV ? x/2 : x;
                const unsigned cy = format == Format::YUV440 ? y/2 : y;
                const int u = format == Format::Y8 ? 0 : cb(cx, cy) - 128;
                const int v = format == Format::Y8 ? 0 : cr(cx, cy) - 128;
                const int base = (luma(x, y) - int(params.bias)) * int(params.gain) + 512;
                auto channel = [&](int c) {
                    const int q = (base + c) >> 10;
                    return uint32_t(q < 0 ? 0 : q > 255 ? 255 : q);
                };
                const uint32_t expected = 0xff000000 | (channel(params.rv*v) << 16) |
                    (channel(params.gu*u + params.gv*v) << 8) | channel(params.bu*u);
                assert(b.dst[y][x] == expected);
            }
        }
    }
    i::destroy(program);
    printf("format %u presentation passed, %u VGPRs\n", unsigned(format), cs.num_vgprs);
}

int main() {
    check_sampling(Format::Y8);
    check_sampling(Format::YUYV);
    check_sampling(Format::YUV444);
    check_sampling(Format::YUV440);
    s::Module m;
    assert(nv::build(m) && s::validate(m));
    ComputeShader cs;
    assert(compile_compute(Isa::kGfx103, m, cs));
    auto* program = i::create(m);
    i::Machine machine;
    assert(program && machine.bind(program));
    Buffers b;
    nv::Params params{};
    assert(!nv::setup(params, 8, 6, 28, 4, 2, 8, 32, 6, false));
    assert(nv::setup(params, 8, 6, 48, 4, 2, 8, 32, 6, false));
    machine.set_mem(memory, &b);
    machine.set_cbuf(0, reinterpret_cast<const uint8_t*>(&params), sizeof(params));
    for (unsigned y = 0; y < 6; ++y) {
        for (unsigned x = 0; x < 12; x += 4) {
            for (unsigned j = 0; j < 4; ++j) {
                machine.in(0)->v[0][j] = x + j;
                machine.in(0)->v[1][j] = y;
            }
            assert(machine.run(15, false) == 15);
        }
        for (unsigned x = 0; x < 12; ++x) {
            uint32_t expected = x >= 8 ? 0 : y == 0 || y == 5 ? 0xff000000 : x < 4 ? 0xfffe0000 : 0xff0000ff;
            assert(b.dst[y][x] == expected);
        }
    }
    // Pillarbox full-range greys into a wider target. Mix active and
    // border lanes in the same group, and sample both luma dword ends.
    b.src[0] = b.src[2] = 0xffaa5500;
    b.src[8] = 0x80808080;
    assert(nv::setup(params, 8, 2, 48, 4, 2, 8, 32, 1, true));
    machine.set_cbuf(0, reinterpret_cast<const uint8_t*>(&params), sizeof(params));
    for (unsigned x = 0; x < 8; x += 4) {
        for (unsigned j = 0; j < 4; ++j) {
            machine.in(0)->v[0][j] = x + j;
            machine.in(0)->v[1][j] = 0;
        }
        assert(machine.run(15, false) == 15);
    }
    for (unsigned x = 0; x < 8; ++x) {
        uint32_t grey = x >= 2 && x < 6 ? 85 * (x - 2) : 0;
        assert(b.dst[0][x] == (0xff000000 | grey * 0x010101));
    }
    assert(nv::setup(params, 640, 480, 2560, 1920, 1080, 2048, 2048 * 1088, 2, false));
    assert(params.top == 60 && params.h == 360 && params.w == 640 && params.rv == 1836);
    i::destroy(program);
    // P010 stores 10-bit samples in bits 15:6. Adjacent samples straddle
    // the rounding boundary, so truncating to 8 bits before conversion fails.
    s::Module ten;
    assert(nv::build(ten, Format::P010) && s::validate(ten));
    ComputeShader cs10;
    assert(compile_compute(Isa::kGfx103, ten, cs10));
    auto* p010 = i::create(ten);
    i::Machine cpu;
    assert(p010 && cpu.bind(p010));
    b.src[0] = (401u << 6) | (402u << 22);
    b.src[1] = 1023u << 22;
    b.src[8] = b.src[9] = 0x80008000;
    assert(nv::setup(params, 4, 2, 48, 4, 2, 8, 32, 1, true, Format::P010));
    cpu.set_mem(memory, &b);
    cpu.set_cbuf(0, reinterpret_cast<const uint8_t*>(&params), sizeof(params));
    for (unsigned j = 0; j < 4; ++j) {
        cpu.in(0)->v[0][j] = j;
        cpu.in(0)->v[1][j] = 0;
    }
    assert(cpu.run(15, false) == 15);
    assert(b.dst[0][0] == 0xff646464 && b.dst[0][1] == 0xff656565);
    assert(b.dst[0][2] == 0xff000000 && b.dst[0][3] == 0xffffffff);
    i::destroy(p010);
    printf("NV12 and P010 presentation passed, %u and %u VGPRs\n", cs.num_vgprs, cs10.num_vgprs);
}
