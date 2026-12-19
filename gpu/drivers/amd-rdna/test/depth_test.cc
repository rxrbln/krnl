// Exercise the same depth transfer IR on the host and in the RDNA compiler.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_depth.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "core/shader/interp.h"
#include "drivers/common/linear_blit.h"
#include <cassert>
#include <cstdio>
#include <vector>

namespace fb::rdna {
static uint32_t dispatches = 0;
static bool fail = false;
static uint64_t stencil_dst = 0;

bool queue_dispatch(Device& d, Queue&, const QueueDispatch& job) {
    ++dispatches;
    const auto* table = reinterpret_cast<const uint8_t*>(d.vram + d.arena);
    const uint64_t linear = abi::rd_le64(table);
    if (linear == d.mc + d.render) {
        assert(abi::rd_le32(table + 8) == d.render_bytes);
        assert(job.groups[0] * job.local[0] == 16384 && job.groups[1] == 4);
        return !fail;
    }
    assert(linear >= d.mc && linear + abi::rd_le32(table + 8) <= d.mc + d.bytes);
    if (job.local[0] == 8) {
        if (job.user_count == 10) stencil_dst = linear;
        else assert(abi::rd_le64(table + 16) == d.mc + d.render);
        assert(job.local[1] == 8 && job.groups[0] == 17 && job.groups[1] == 17);
    } else assert(job.local[0] == 64 && job.groups[0] == 3 && job.groups[1] == 133);
    return !fail;
}
} // namespace fb::rdna

namespace {
namespace ip = gpu::shader::interp;
using namespace fb::rdna;
using namespace gpu::shader;

constexpr uint32_t w = 135, h = 133, stride = 144, sentinel = 0x55ffaa55;
static uint32_t bits(float v) { return __builtin_bit_cast(uint32_t, v); }
static float floating(uint32_t v) { return __builtin_bit_cast(float, v); }
struct Buffers {
    std::vector<uint32_t> linear, tiled, x, y;

    static void access(void* user, const ip::MemReq& r) {
        auto& b = *static_cast<Buffers*>(user);
        assert(r.unit < 4 && r.mask == 1);
        auto& buffer = r.unit == 0 ? b.linear : r.unit == 1 ? b.tiled : r.unit == 2 ? b.x : b.y;
        for (unsigned i = 0; i < 4; ++i) {
            if (!(r.lanes & (1u << i))) continue;
            const uint32_t offset = r.src[0]->v[0][i];
            assert(!(offset & 3u) && offset / 4 < buffer.size());
            if (r.op == Op::kLdG) r.dst->v[0][i] = buffer[offset / 4];
            else {
                assert(r.op == Op::kStG && r.unit <= 1);
                buffer[offset / 4] = r.src[1]->v[0][i];
            }
        }
    }

    void run(depth::OpKind kind, bool packed, uint32_t value = 0, uint32_t mask = 0) {
        Module m;
        assert(depth::build(m, kind, packed));
        assert(validate(m));
        ComputeShader cs;
        for (auto isa : {Isa::kGfx101, Isa::kGfx103, Isa::kGfx11}) assert(compile_compute(isa, m, cs));
        auto* p = ip::create(m);
        ip::Machine v;
        assert(p && v.bind(p));
        const uint32_t c[] = {w, stride * 4, kind == depth::OpKind::kFill ? ~mask : h, value & mask};
        v.set_cbuf(0, reinterpret_cast<const uint8_t*>(c), sizeof(c));
        v.set_mem(access, this);
        const auto round_up = [](uint32_t n, uint32_t align) { return (n + align - 1) / align * align; };
        for (uint32_t row = 0; row < round_up(h, m.local_size[1]); ++row) {
            for (uint32_t col = 0; col < round_up(w, m.local_size[0]); col += 4) {
                for (unsigned k = 0; k < 4; ++k) {
                    v.in(0)->v[0][k] = col + k;
                    v.in(0)->v[1][k] = row;
                    v.in(0)->v[2][k] = 0;
                }
                assert(v.run(15, false) == 15);
            }
        }
        ip::destroy(p);
    }
};

void transfers(bool packed) {
    DepthLayout layout;
    assert(layout.init(Isa::kGfx103, 0x343, w, h));
    Buffers b;
    b.linear.resize(stride * h, sentinel);
    b.tiled.resize(layout.bytes / 4, sentinel);
    for (uint32_t i = 0; i < w; ++i) b.x.push_back(layout.offset(i, 0));
    for (uint32_t i = 0; i < h; ++i) b.y.push_back(layout.offset(0, i));
    const uint32_t special[] = {0, 1, 2, 0x400000, 0x7fffff, 0x800000, 0xfffffe, 0xffffff};
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            const auto i = y * stride + x;
            b.linear[i] = i < 8 ? special[i] : i * 2654435761u;
        }
    }
    auto expected = b.linear;
    b.run(depth::OpKind::kLoad, packed);
    assert(b.linear == expected);
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            const auto v = expected[y * stride + x];
            assert(b.tiled[layout.offset(x, y) / 4] == (packed ? bits(float(v & 0xffffff) / 16777215.0f) : v));
        }
    }
    b.run(depth::OpKind::kStore, packed);
    assert(b.linear == expected);
    if (packed) {
        const float special_z[] = {-1.0f, 0.0f, 0.125f, 0.25f, 0.5f, 0.75f, 1.0f, 2.0f};
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                const auto i = y * stride + x;
                const float z = i < 8 ? special_z[i] : floating(0x31000000u + expected[i] % 0xe800001u);
                const float clamped = z < 0 ? 0 : z > 1 ? 1 : z;
                b.tiled[layout.offset(x, y) / 4] = bits(z);
                expected[i] = (expected[i] & 0xff000000) | static_cast<uint32_t>(double(clamped) * 16777215 + 0.5);
            }
        }
        b.run(depth::OpKind::kStore, true);
        assert(b.linear == expected);
        constexpr uint32_t mask = 0xaaffffffu, value = 0xcc123456u;
        b.run(depth::OpKind::kFill, false, value, mask);
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                auto& ref = expected[y * stride + x];
                ref = (ref & ~mask) | (value & mask);
            }
        assert(b.linear == expected);
    }
}

void ownership() {
    Device d{};
    std::vector<uint32_t> mmio(0x3000), vram(1 << 19);
    d.vram = reinterpret_cast<uintptr_t>(vram.data());
    d.mmio = reinterpret_cast<uintptr_t>(mmio.data());
    d.write(0x263e, 0x343);
    d.queue.ready = true;
    d.mc = 0x100000000;
    d.bytes = 4 * 65536;
    d.render = d.bytes;
    d.render_bytes = 4 * 65536;
    d.arena = 1 << 20;
    d.base.pixels = vram.data();
    d.base.vram_bytes = d.bytes;
    gpu::pipe::Surface a;
    a.width = w, a.height = h, a.pitch = 4 * stride, a.fmt = abi::PipeFmt::kZ24UnormS8Uint;
    a.mem = {d.vram, h * a.pitch};
    auto b = a;
    b.mem.vram += 2 * 65536;
    DepthLayout layout;
    assert(layout.init(Isa::kGfx103, 0x343, w, h));
    assert(depth_resolve(d) && !dispatches);
    assert(depth_acquire(d, a, layout));
    d.z_dirty = true;
    assert(depth_acquire(d, a, layout) && d.z_dirty && dispatches == 1);
    fail = true;
    assert(!depth_acquire(d, b, layout) && !d.z_dirty && !d.cached_z.valid());
    assert(dispatches == 2 && d.z_stores == 0);
    fail = false;
    assert(depth_acquire(d, b, layout) && !d.z_dirty && dispatches == 3);
    assert(d.z_loads == 2 && d.z_stores == 0);
    assert(depth_resolve(d) && !d.cached_z.valid() && dispatches == 3);
    assert(depth_acquire(d, a, layout));
    d.z_dirty = true;
    depth_discard(d);
    assert(!d.z_dirty && !d.cached_z.valid() && dispatches == 4);
    assert(depth_fill(d, a, 0xff000000, 0xff000000) && dispatches == 5);
    assert(!depth_convert(d, b, d.render + 65536, layout, false));
    Module fill;
    assert(fb::linear_blit::build(fill, false) && compile_compute(d.isa, fill, d.fill));
    assert(depth_clear_tiles(d, a, 0x3f800000) && d.z_dirty && dispatches == 6);
    assert(depth_acquire(d, a, layout) && dispatches == 6);
    assert(depth_clear_tiles(d, a, 0) && dispatches == 7 && d.z_stores == 0);
    fail = true;
    assert(!depth_clear_tiles(d, b, 0) && !d.z_dirty && !d.cached_z.valid() && dispatches == 8);
    fail = false;
    assert(depth_clear_tiles(d, b, 0) && d.z_stores == 0 && dispatches == 9);
    assert(depth_clear_tiles(d, a, 0) && d.z_stores == 1 && dispatches == 11);

    // A stopped queue or a failed writeback must not lock the buffer out.
    d.queue.ready = false;
    assert(depth_resolve_host(d, a.mem.vram + 8, 4) && !d.z_dirty && !d.cached_z.valid());
    assert(dispatches == 11);
    d.queue.ready = true;
    assert(depth_clear_tiles(d, a, 0) && d.z_dirty && dispatches == 12);
    assert(depth_resolve_host(d, b.mem.vram + b.mem.size, 4) && d.z_dirty);
    fail = true;
    assert(depth_resolve_host(d, a.mem.vram, a.mem.size) && !d.z_dirty && !d.cached_z.valid());
    fail = false;
    assert(dispatches == 13 && d.z_stores == 1);
    // Two images share the tile arena. Dropping stencil leaves depth
    // resident. Dropping depth writes back a surviving stencil image.
    assert(depth_clear_tiles(d, a, 0));
    d.render_bytes += 65536; // one more tile for stencil
    d.cached_s = b, d.s_dirty = true, d.s_offset = d.render + layout.bytes;
    assert(depth_overlaps(d, b.mem.vram + 4, 1));
    depth_invalidate(d, b.mem.vram, b.mem.size);
    assert(depth_resident(d, a) && d.z_dirty && !d.cached_s.valid() && !d.s_dirty && !stencil_dst);
    d.cached_s = b, d.s_dirty = true, d.s_offset = d.render + layout.bytes;
    assert(stencil_resolve(d) && stencil_dst == d.mc + b.mem.vram - d.vram);
    assert(depth_resident(d, a) && d.z_dirty && !depth_overlaps(d, b.mem.vram, b.mem.size));
    stencil_dst = 0;
    d.cached_s = b, d.s_dirty = true, d.s_offset = d.render + layout.bytes;
    depth_invalidate(d, a.mem.vram, a.mem.size);
    assert(!d.cached_z.valid() && !d.cached_s.valid() && stencil_dst == d.mc + b.mem.vram - d.vram);
    const uint32_t before = dispatches;
    b.mem.vram = d.vram + d.bytes;
    assert(!depth_acquire(d, b, layout) && !depth_fill(d, b, 0, 0xffffff));
    --a.mem.size;
    a.mem.size -= (stride - w) * 4;
    assert(!depth_acquire(d, a, layout) && dispatches == before);
}
} // namespace

int main() {
    ownership();
    transfers(false);
    transfers(true);
    std::puts("RDNA depth transfer tests passed");
}
