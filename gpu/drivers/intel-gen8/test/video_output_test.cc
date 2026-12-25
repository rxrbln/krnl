// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-gen8/gen8.h"
#include "drivers/intel-gen8/video_output.h"
#include "drivers/intel-xe/eu/gen.h"
#include "core/shader/interp.h"
#include <cassert>
#include <cstdlib>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
}

namespace s = gpu::shader;
namespace i = s::interp;
namespace nv = gpu::video::nv12;
namespace eu = fb::xe::eu;

// Cross the 16-byte columns, 128-byte tile and 32-row boundaries in both planes.
constexpr unsigned width = 134, height = 68, stride = 256, uv = stride * 96, pitch = 144;
struct Buffers {
    uint32_t tiled[(uv + stride * 64) / 4]{};
    uint32_t output[height][pitch]{};
};

void memory(void* data, const i::MemReq& r) {
    auto& b = *static_cast<Buffers*>(data);
    for (unsigned lane = 0; lane < 4; ++lane) {
        if (!(r.lanes & (1u << lane))) continue;
        const unsigned off = r.src[0]->v[0][lane];
        assert(!(off & 3));
        if (r.op == s::Op::kLdG) {
            assert(r.unit == 1 && off < sizeof(b.tiled));
            r.dst->v[0][lane] = b.tiled[off / 4];
        } else {
            assert(r.op == s::Op::kStG && !r.unit && off < sizeof(b.output));
            b.output[off / 4 / pitch][off / 4 % pitch] = r.src[1]->v[0][lane];
        }
    }
}

int main() {
    s::Module m;
    assert(fb::gen8::video_shader(m) && s::validate(m));
    eu::CgOptions o;
    o.gen = eu::gen_for_ip(900);
    o.cs_threads = 56;
    eu::Program cs;
    const char* error = nullptr;
    assert(eu::compile(m, o, cs, &error));

    Buffers b;
    auto byte = [&](unsigned plane, unsigned x, unsigned y) -> uint8_t& {
        unsigned tile = (y / 32) * (stride / 128) + x / 128;
        return reinterpret_cast<uint8_t*>(b.tiled)[plane + tile * 4096 + (x % 128) / 16 * 512 + y % 32 * 16 + x % 16];
    };
    for (unsigned y = 0; y < height; ++y)
        for (unsigned x = 0; x < width; ++x) {
            byte(0, x, y) = (x + 3*y) & 255;
            if (y < height / 2) byte(uv, x, y) = 128;
        }
    nv::Params p{};
    assert(nv::setup(p, width, height, pitch * 4, width, height, stride, uv, 1, true));
    auto* program = i::create(m);
    i::Machine cpu;
    assert(program && cpu.bind(program));
    cpu.set_mem(memory, &b);
    cpu.set_cbuf(0, reinterpret_cast<const uint8_t*>(&p), sizeof(p));
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < pitch; x += 4) {
            for (unsigned k = 0; k < 4; ++k) {
                cpu.in(0)->v[0][k] = x + k;
                cpu.in(0)->v[1][k] = y;
            }
            assert(cpu.run(15, false) == 15);
        }
        for (unsigned x = 0; x < pitch; ++x)
            assert(b.output[y][x] == (x < width ? 0xff000000u | byte(0, x, y) * 0x010101u : 0u));
    }
    i::destroy(program);
}
