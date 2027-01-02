// Intel video output: compile for Haswell and Kaby Lake, then check Y tile addressing with the interpreter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "drivers/intel-common/video_output.h"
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
constexpr unsigned width = 134, height = 68, stride = 384, uv = stride * 96, pitch = 144;
struct Buffers {
    uint8_t tiled[uv + stride * 64]{};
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
            r.dst->v[0][lane] = abi::rd_le32(b.tiled + off);
        } else {
            assert(r.op == s::Op::kStG && !r.unit && off < sizeof(b.output));
            b.output[off / 4 / pitch][off / 4 % pitch] = r.src[1]->v[0][lane];
        }
    }
}

static void check(bool ten) {
    const auto format = ten ? gpu::video::Format::P010 : gpu::video::Format::NV12;
    s::Module m;
    assert(fb::INTEL_NS::video_shader(m, format) && s::validate(m));
    auto compile = [&](unsigned ip, unsigned threads) {
        eu::CgOptions o;
        o.gen = eu::gen_for_ip(ip);
        o.cs_threads = threads;
        eu::Program cs;
        const char* error = nullptr;
        assert(eu::compile(m, o, cs, &error));
    };
    compile(750, eu::kMaxCsThreads);
    compile(900, 56);

    Buffers b;
    auto byte = [&](unsigned plane, unsigned x, unsigned y) -> uint8_t& {
        unsigned tile = (y / 32) * (stride / 128) + x / 128;
        return b.tiled[plane + tile * 4096 + (x % 128) / 16 * 512 + y % 32 * 16 + x % 16];
    };
    auto sample = [&](unsigned plane, unsigned x, unsigned y) -> uint8_t& {
        return byte(plane, ten ? 2 * x + 1 : x, y);
    };
    for (unsigned y = 0; y < height; ++y)
        for (unsigned x = 0; x < width; ++x) {
            sample(0, x, y) = (x + 3*y) & 255;
            if (y < height / 2) sample(uv, x, y) = 128;
        }
    // One orange 2x2 block beyond both UV tile boundaries, full-range BT.709.
    for (unsigned y = 64; y < 66; ++y)
        for (unsigned x = 128; x < 130; ++x) sample(0, x, y) = 128;
    sample(uv, 128, 32) = 64;
    sample(uv, 129, 32) = 192;
    // A three-quarter step in the low two bits must round up at output.
    if (ten) byte(0, 0, 0) = 0xc0;
    nv::Params p{};
    assert(nv::setup(p, width, height, pitch * 4, width, height, stride, uv, 1, true, format));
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
        for (unsigned x = 0; x < pitch; ++x) {
            const bool orange = x / 2 == 64 && y / 2 == 32;
            const uint32_t gray = x < width ? 0xff000000u | (sample(0, x, y) + (ten && !x && !y)) * 0x010101u : 0u;
            assert(b.output[y][x] == (orange ? 0xffe56e09u : gray));
        }
    }
    i::destroy(program);
}

int main() {
    check(false);
    check(true);
}
