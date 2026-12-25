// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "core/shader/interp.h"
#include "drivers/amd-rdna/rdna_cg.h"
#include "video/convert.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace rgb = gpu::video::rgb;
namespace s = gpu::shader;
namespace i = s::interp;
using namespace fb::rdna;
using gpu::video::Format;

struct Buffers {
    uint32_t input[4][64]{};
    uint8_t output[144]{};
    bool written[36]{};
    uint32_t size = 0;
};

static void memory(void* ptr, const i::MemReq& req) {
    auto& b = *static_cast<Buffers*>(ptr);
    for (unsigned lane = 0; lane < 4; ++lane) {
        if (!(req.lanes & (1u << lane))) continue;
        const auto off = req.src[0]->v[0][lane];
        assert(!(off & 3));
        if (req.op == s::Op::kLdG) {
            assert(req.unit == 1 && off < sizeof(b.input) && off % 256 < 40);
            req.dst->v[0][lane] = b.input[off / 256][off % 256 / 4];
        } else {
            assert(req.op == s::Op::kStG && !req.unit && off < b.size && !b.written[off/4]);
            b.written[off/4] = true;
            memcpy(b.output + off, &req.src[1]->v[0][lane], 4);
        }
    }
}

// Independent floating-point reference. Check actual sample locations and
// precision rather than using the shader's coefficients or address helpers.
static void verify(const Buffers& b, Format f, unsigned matrix, bool full) {
    const double kr = matrix == 1 ? .2126 : matrix == 6 ? .299 : .2627;
    const double kb = matrix == 1 ? .0722 : matrix == 6 ? .114 : .0593;
    const bool wide = f == Format::P010, packed = f == Format::YUYV;
    const bool planar = f == Format::YUV444 || f == Format::YUV440;
    const int scale = wide ? 4 : 1, peak = wide ? 1023 : 255;
    const unsigned pitch = wide || packed ? 20 : 12;
    const unsigned dx = planar ? 1 : 2, dy = packed || f == Format::YUV444 ? 1 : 2;
    auto check = [&](unsigned off, double value) {
        assert(off < b.size && b.written[off/4]);
        int v = b.output[off];
        if (wide) {
            assert(!(v & 63));
            v = (v >> 6) | (b.output[off+1] << 2);
        }
        assert(std::abs(v - value) <= 0.55);
    };
    for (unsigned y = 0; y < 4; ++y) {
        for (unsigned x = 0; x < 10; ++x) {
            auto luma = [&](uint32_t p) {
                return kr*((p >> 16)&255) + (1-kr-kb)*((p >> 8)&255) + kb*(p&255);
            };
            const double l = luma(b.input[y][x])/255;
            check(y*pitch + x*(wide || packed ? 2 : 1), full ? l*peak : (16+219*l)*scale);
            if (f == Format::Y8 || x%dx || y%dy) continue;
            double u = 0, v = 0;
            for (unsigned j = 0; j < dy; ++j)
                for (unsigned k = 0; k < dx; ++k) {
                    auto p = b.input[y+j][x+k];
                    u += ((p&255) - luma(p))/(2*(1-kb));
                    v += (((p >> 16)&255) - luma(p))/(2*(1-kr));
                }
            const auto off = packed ? y*pitch + x*2 + 1 : 4*pitch + y/dy*pitch + x*(wide ? 2 : 1);
            const double gain = (full ? peak : 224*scale)/(255.0*dx*dy);
            check(off, 128*scale + gain*u);
            check(off + (planar ? 4*pitch/dy : wide || packed ? 2 : 1), 128*scale + gain*v);
        }
    }
}

int main(int argc, char** argv) {
    FILE* hardware = argc == 2 ? fopen(argv[1], "rb") : nullptr;
    assert(argc == 1 || hardware);
    gpu::video::Conversion job{};
    gpu::video::FrameInfo h{};
    assert(!job.from_rgb(h,Format::NV12,9,4,256,1,false));
    assert(!job.from_rgb(h,Format::YUV440,10,3,256,1,false));
    assert(!job.from_rgb(h,Format::YUYV,10,4,36,1,false));
    assert(!job.from_rgb(h,Format::Y8,10,4,256,7,false));
    assert(!job.from_rgb(h,Format(6),10,4,256,1,false));
    for (unsigned n = 0; n < 6; ++n) {
        auto f = Format(n);
        s::Module m;
        assert(job.from_rgb(h, f, 10, 4, 256, 1, false));
        assert(job.key() == n && job.build(m) && s::validate(m));
        ComputeShader cs;
        assert(compile_compute(Isa::kGfx103, m, cs));
        auto* program = i::create(m);
        i::Machine cpu;
        assert(program && cpu.bind(program));
        const unsigned matrices[] = {1,6,9};
        for (auto matrix : matrices) for (unsigned full = 0; full < 2; ++full) {
            Buffers b{};
            assert(job.from_rgb(h,f,10,4,256,matrix,full));
            const auto& p = job.yuv;
            assert(job.groups_x == 1 && job.groups_y == 4/rgb::rows(f) && job.input == 3*256+40);
            b.size = job.output;
            assert(b.size == h.plane_offset(h.planes(),p.pitch,4) && b.size <= sizeof(b.output));
            for (unsigned y = 0; y < 4; ++y)
                for (unsigned x = 0; x < 10; ++x)
                    b.input[y][x] = 0xab000000 | ((x*47+y*23)&255)<<16 | ((x*13+y*91)&255)<<8 | ((x*73+y*17)&255);
            cpu.set_mem(memory,&b);
            cpu.set_cbuf(0,reinterpret_cast<const uint8_t*>(&p),sizeof(p));
            for (unsigned y = 0; y < 4/rgb::rows(f); ++y)
                for (unsigned x = 0; x < 8; x += 4) {
                    for (unsigned j = 0; j < 4; ++j) {
                        cpu.in(0)->v[0][j] = x+j;
                        cpu.in(0)->v[1][j] = y;
                    }
                    assert(cpu.run(15,false) == 15);
                }
            verify(b,f,matrix,full);
            if (hardware) {
                uint8_t data[sizeof(b.output)];
                assert(fread(data,1,b.size,hardware) == b.size && !memcmp(b.output,data,b.size));
            }
        }
        i::destroy(program);
        // A coded 16x8 surface with a visible 10x4 crop. Chroma starts
        // after all eight luma lines, even when copying only four.
        h.width = 16;
        h.height = 8;
        assert(job.present(h, 64, 130, 72, 576));
        assert(job.key() == n + job.formats && job.input == h.plane_offset(h.planes(),64,8));
        assert(job.output == 71*576+520 && job.groups_x == 3 && job.groups_y == 72);
        assert(job.rgb_out.uv == 512 && job.rgb_out.stride == 64);
        assert(!job.present(h, 64, 130, 72, 0xfffffffc));
        unsigned plane = 0, packed = 0;
        assert(h.copy_planes(64, [&](unsigned src, unsigned dst, unsigned bytes, unsigned rows) {
            assert(src == (plane == 0 ? 0u : plane == 1 ? 512u : f == Format::YUV440 ? 768u : 1024u));
            assert(dst == packed && bytes == h.row_bytes());
            packed += bytes * rows;
            ++plane;
            return true;
        }));
        assert(plane == h.planes() && packed == h.packed_size());
        h.visible_width = 17;
        assert(!job.present(h,64,130,72,576));
        printf("RGB to format %u passed, %u VGPRs\n", n, cs.num_vgprs);
    }
    if (hardware) assert(fgetc(hardware) == EOF && !fclose(hardware));
}
