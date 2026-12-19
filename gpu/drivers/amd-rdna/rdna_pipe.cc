// Synchronous RDNA compute on the shared pipe's linear system-memory buffers.
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_depth.h"
#include "drivers/amd-rdna/rdna_format.h"
#include "core/mem.h"
#include "core/util/sw_fmt.h"
#include "core/shader/linear_image.h"
#include "drivers/common/linear_blit.h"

namespace fb::rdna {
namespace {
namespace P = gpu::pipe;
namespace S = gpu::shader;

constexpr uint32_t kArena = 16u << 20;
constexpr uint32_t kBuffers = P::kMaxStorageBufs + P::kMaxCbufs;
constexpr uint32_t kCode = (16u * kBuffers + 255u) & ~255u;

// Image formats and strides are resolved at dispatch time. Keep one
// specialization for each shader. Buffer addresses are never part of the key.
struct Program : ShaderBase {
    ComputeShader cs;
    S::LinearImages key;
    bool typed = false;

    bool specialize(Isa isa, const S::Module& ir, const P::State& st) {
        if (ir.images.empty()) return true;
        S::LinearImages next;
        if (!next.plan_views(ir, st.img)) return false;
        if (!cs.code.empty() && key == next) return true;
        const bool raw = next.can_lower(ir);
        if (raw) {
            S::Module lowered;
            if (!next.lower(ir, lowered) || !compile_compute(isa, lowered, cs)) return false;
        } else {
            // Packed texels can share a dword. Use typed stores to update one
            // texel without a read-modify-write race with adjacent invocations.
            if (isa != Isa::kGfx103) return false;
            TypedImage images[P::kMaxImages]{};
            for (const auto& im : ir.images) {
                const auto& v = next.views[im.unit];
                const auto* f = format_info(v.fmt);
                const uint32_t bytes = P::fmt_info(v.fmt).bytes;
                // GFX10 buffer formats end at 32_32_32_32_FLOAT. Reject
                // depth and swapped channel layouts, and partial records.
                if (!f || !f->cb || f->swap || f->img10 > 77 || !bytes || v.pitch % bytes || v.slice % bytes ||
                    v.slice * v.d > UINT32_MAX) return false;
                images[im.unit] = {v.w, v.h, v.d, v.pitch / bytes, static_cast<uint32_t>(v.slice / bytes), next.slot[im.unit]};
            }
            if (!compile_compute(isa, ir, cs, images)) return false;
        }
        typed = !raw;
        key = next;
        return true;
    }
};

struct Range {
    uintptr_t ptr = 0;
    uint32_t size = 0;
    uint64_t off = 0;
    bool writes = false;
    bool direct = false; // off is a validated byte offset in the VRAM aperture
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
};

// One private allocation per queue, reused only after RELEASE_MEM completes.
// Each buffer has its own aligned copy. Decline overlapping views before submission
// so aliasing and writes through more than one binding retain software semantics.
struct Layout {
    Range ranges[kBuffers]{};
    uint32_t end = kCode;
    uint32_t img_table_off = 0, img_units = 0;
    const Device* device = nullptr;

    bool add(uint32_t i, uint64_t ptr, uint64_t size, bool writes, bool gpu = false) {
        if (!size) return true;
        if (i >= kBuffers || !ptr || ptr > UINTPTR_MAX || size > UINTPTR_MAX - ptr || size > UINT32_MAX)
            return false;
        for (const Range& r : ranges)
            if (r.size && (writes || r.writes) && ptr < r.ptr + r.size && r.ptr < ptr + size) return false;
        // A GPU-only range must never fall through to the host memcpy path.
        const uint64_t off = device ? ptr - reinterpret_cast<uintptr_t>(device->base.pixels) : 0;
        const bool offsets = gpu && device && device->base.pipe_draw;
        const bool high = offsets && device->high_range(off, size);
        if (offsets && !high && !device->resident(ptr, size)) return false;
        if (high && (ptr & 3u)) return false;
        if (device && !(ptr & 3u) && (high || device->resident(ptr, size))) {
            ranges[i] = {static_cast<uintptr_t>(ptr), static_cast<uint32_t>(size),
                         ptr - device->vram, writes, true};
            return true;
        }
        if (size > kArena - end) return false;
        ranges[i] = {static_cast<uintptr_t>(ptr), static_cast<uint32_t>(size), end, writes};
        end = (end + static_cast<uint32_t>(size) + 255u) & ~255u;
        return true;
    }

    bool reserve(const ComputeShader& cs) {
        if (cs.code.empty() || cs.code.size() > (kArena - kCode) / 4) return false;
        end = (kCode + static_cast<uint32_t>(cs.code.size()) * 4u + 255u) & ~255u;
        return true;
    }

    uint64_t host(uint64_t mem) const { return device ? host_address(*device, mem) : mem; }

    bool plan(const S::Module& ir, const Program& prog, const P::State& st) {
        if (!reserve(prog.cs)) return false;
        for (const auto& sb : ir.sbufs) {
            if (sb.binding >= P::kMaxStorageBufs) return false;
            const auto& m = st.sbuf[sb.binding];
            if (!add(sb.binding, host(m.vram), m.size, sb.writes, true)) return false;
        }
        for (const auto& im : ir.images) {
            const auto& v = prog.key.views[im.unit];
            const uint64_t ptr = host(st.img[im.unit].tex.mem.vram);
            if (v.offset > UINTPTR_MAX - ptr ||
                !add(prog.key.slot[im.unit], ptr + v.offset, v.slice * v.d, im.writes, true)) return false;
            if (prog.typed) ranges[prog.key.slot[im.unit]].fmt = v.fmt;
        }
        for (const auto& cb : ir.cbufs) {
            if (cb.binding >= P::kMaxCbufs) return false;
            const auto& c = st.cb[2][cb.binding];
            const uint64_t ptr = c.cpu ? reinterpret_cast<uintptr_t>(c.cpu) : c.mem.size ? host(c.mem.vram) : 0;
            if (!add(P::kMaxStorageBufs + cb.binding, ptr, c.bytes, false, !c.cpu)) return false;
        }
        if (!ir.samplers.empty()) {
            if (!device) return false;
            uint32_t units = 1, mip_need = 0;
            for (const auto& smp : ir.samplers) {
                if (smp.unit >= P::kMaxUnits) return false;
                if (uint32_t{smp.unit} + 1u > units) units = uint32_t{smp.unit} + 1u;
                const auto& b = st.tex[2][smp.unit];
                if (!b.bound()) continue;
                uint64_t off = 0, bytes = 0;
                uint32_t samp[4];
                const char* why = nullptr;
                if (!image_view(b.tex, off, bytes, why) || !sampler_descriptor(device->isa, b, samp, why)) return false;
                const uint64_t ptr = host(b.tex.mem.vram);
                if (!device->resident(ptr, b.tex.mem.size) &&
                    !(device->base.pipe_draw && device->high_range(b.tex.mem.vram, b.tex.mem.size))) return false;
                const uint32_t last = b.tex.max_level < b.tex.levels - 1 ? b.tex.max_level : b.tex.levels - 1;
                if (b.tex.samples <= 1 && last > b.tex.base_level) {
                    if (last - b.tex.base_level > 15u) return false;
                    for (uint32_t lvl = b.tex.base_level + 1u; lvl <= last; ++lvl) {
                        P::Texture tk = b.tex;
                        tk.base_level = static_cast<uint8_t>(lvl);
                        if (!image_view(tk, off, bytes, why)) return false;
                    }
                    mip_need += ((32u + 32u * (last - b.tex.base_level + 1u)) + 63u) & ~63u;
                }
            }
            const uint32_t need = ((units * 64u + 63u) & ~63u) + mip_need;
            const uint32_t need_aligned = (need + 255u) & ~255u;
            if (need_aligned > kArena - end) return false;
            img_table_off = end;
            img_units = units;
            end += need_aligned;
        }
        return true;
    }
};

bool launch(Device& d, const ComputeShader& cs, const uint32_t local[3], const Layout& layout, const P::Dispatch& dp,
            const S::Module* ir = nullptr, const P::State* st = nullptr, const uint32_t* raw_tsharp = nullptr) {
    if (d.wait_gfx) (void)d.wait_gfx(d);
    QueueDispatch a{};
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t n = dp.indirect.size >= 12
            ? abi::rd_le32(reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(host_address(d, dp.indirect.vram))) + 4u * i)
            : dp.groups[i];
        if (!n || n > P::kMaxGroups) return true;
        a.groups[i] = a.user[4 + i] = n;
        a.local[i] = local[i];
    }
    const uint64_t table = d.mc + d.arena;
    const uint64_t constants = table + 16u * P::kMaxStorageBufs;
    a.user[0] = static_cast<uint32_t>(table), a.user[1] = static_cast<uint32_t>(table >> 32);
    a.user[2] = static_cast<uint32_t>(constants), a.user[3] = static_cast<uint32_t>(constants >> 32);
    a.user_count = 8;
    if (layout.img_units && ((ir && st) || raw_tsharp)) {
        const uint64_t img_mc = table + layout.img_table_off;
        a.user[8] = static_cast<uint32_t>(img_mc), a.user[9] = static_cast<uint32_t>(img_mc >> 32);
        a.user_count = 10;
    }
    a.shader = table + kCode;
    a.vgprs = cs.num_vgprs;
    a.lds_bytes = cs.lds_bytes;

    auto* cpu = reinterpret_cast<uint8_t*>(d.vram + d.arena);
    __builtin_memset(cpu, 0, kCode);
    for (uint32_t i = 0; i < cs.code.size(); ++i) abi::wr_le32(cpu + kCode + i * 4, cs.code[i]);
    for (uint32_t i = 0; i < kBuffers; ++i) {
        const auto& r = layout.ranges[i];
        const uint64_t addr = (r.direct ? d.mc : table) + r.off;
        auto* desc = cpu + 16u * i;
        if (r.fmt != abi::PipeFmt::kNone) {
            const auto& f = *format_info(r.fmt);
            const uint32_t stride = P::fmt_info(r.fmt).bytes;
            abi::wr_le32(desc, static_cast<uint32_t>(addr));
            abi::wr_le32(desc + 4, static_cast<uint32_t>(addr >> 32) | (stride << 16));
            abi::wr_le32(desc + 8, r.size / stride);
            abi::wr_le32(desc + 12, f.sel | (img_format(d.isa, f) << 12) | (1u << 24) | (1u << 28));
        } else {
            if (r.size < 4) continue;
            raw_buffer(d.isa, desc, addr, r.size);
        }
        if (!r.direct) __builtin_memcpy(cpu + r.off, reinterpret_cast<const void*>(r.ptr), r.size);
    }
    if (layout.img_units && raw_tsharp) {
        uint8_t* itab = cpu + layout.img_table_off;
        __builtin_memset(itab, 0, layout.img_units * 64u);
        for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(itab + 4 * i, raw_tsharp[i]);
    } else if (layout.img_units && ir && st) {
        uint8_t* itab = cpu + layout.img_table_off;
        __builtin_memset(itab, 0, layout.img_units * 64u);
        uint32_t mip_pos = (layout.img_units * 64u + 63u) & ~63u;
        for (const auto& smp : ir->samplers) {
            const auto& b = st->tex[2][smp.unit];
            if (!b.bound()) continue;
            ImageView v;
            uint32_t samp[4];
            const char* why = nullptr;
            const uint64_t mc = d.mc + (host_address(d, b.tex.mem.vram) - d.vram);
            if (!image_descriptor(d.isa, b.tex, mc, v, why) || !sampler_descriptor(d.isa, b, samp, why)) return false;
            uint8_t* dst = itab + 64u * smp.unit;
            for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(dst + 4 * i, v.words[i]);
            for (uint32_t i = 0; i < 4; ++i) abi::wr_le32(dst + 32 + 4 * i, samp[i]);
            const uint32_t last = b.tex.max_level < b.tex.levels - 1 ? b.tex.max_level : b.tex.levels - 1;
            if (b.tex.samples <= 1 && last > b.tex.base_level) {
                const uint32_t count = last - b.tex.base_level + 1u;
                const uint64_t mip_mc = table + layout.img_table_off + mip_pos;
                uint8_t* mt = itab + mip_pos;
                mip_pos += ((32u + 32u * count) + 63u) & ~63u;
                auto mdim = [](uint32_t n, uint32_t l) { return (n >> l) ? (n >> l) : 1u; };
                const uint32_t flags = (count - 1u) | (static_cast<uint32_t>(b.samp.mip) << 4) | (1u << 6);
                auto fbits = [](float v) { return __builtin_bit_cast(uint32_t, v); };
                abi::wr_le32(mt + 0, fbits(b.samp.min_lod));
                abi::wr_le32(mt + 4, fbits(b.samp.max_lod));
                abi::wr_le32(mt + 8, fbits(b.samp.lod_bias));
                abi::wr_le32(mt + 12, flags);
                abi::wr_le32(mt + 16, fbits(static_cast<float>(mdim(b.tex.width, b.tex.base_level))));
                abi::wr_le32(mt + 20, fbits(static_cast<float>(mdim(b.tex.height, b.tex.base_level))));
                const bool is3d = b.tex.target == abi::PipeTexTarget::k3D;
                abi::wr_le32(mt + 24, fbits(static_cast<float>(is3d ? mdim(b.tex.depth, b.tex.base_level) : 1u)));
                abi::wr_le32(mt + 28, 0);
                for (uint32_t k = 0; k < count; ++k) {
                    P::Texture tk = b.tex;
                    tk.base_level = static_cast<uint8_t>(b.tex.base_level + k);
                    ImageView vk;
                    if (!image_descriptor(d.isa, tk, mc, vk, why)) return false;
                    for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(mt + 32u + 32u * k + 4 * i, vk.words[i]);
                }
                abi::wr_le32(dst + 48, static_cast<uint32_t>(mip_mc));
                abi::wr_le32(dst + 52, static_cast<uint32_t>(mip_mc >> 32));
                abi::wr_le32(dst + 56, flags);
                abi::wr_le32(dst + 60, 0);
            }
        }
    }
    if (!queue_dispatch(d, d.queue, a)) {
        if (!d.queue.ready) d.base.hw_info = "compute queue lost";
        return false;
    }
    if (ir) d.cs_invocations += uint64_t{a.groups[0]} * a.groups[1] * a.groups[2] * a.local[0] * a.local[1] * a.local[2];
    d.invalidate();
    for (const Range& r : layout.ranges) {
        const uint32_t bytes = r.fmt == abi::PipeFmt::kNone ? r.size & ~3u : r.size;
        if (!r.direct && r.writes && bytes) readback(d, reinterpret_cast<void*>(r.ptr), cpu + r.off, bytes);
    }
    return true;
}

P::Shader* create(FbDev* self, const S::Module& ir) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (ir.stage != S::Stage::kCompute) return graphics_create(d, ir);
    if (!d.queue.ready) {
        self->pipe_reason = "compute queue lost";
        return nullptr;
    }
    auto* cs = gpu::make<Program>();
    if (!cs) return nullptr;
    if (ir.images.empty() && !compile_compute(d.isa, ir, cs->cs)) {
        self->pipe_reason = "unsupported compute IR or register pressure";
        gpu::destroy(cs);
        return nullptr;
    }
    return reinterpret_cast<P::Shader*>(cs);
}

bool supported(FbDev* self, const P::State& st, const P::Dispatch&) {
    Layout layout;
    auto& d = *reinterpret_cast<Device*>(self);
    auto& prog = *reinterpret_cast<Program*>(st.cs);
    layout.device = &d;
    return d.queue.ready && prog.specialize(d.isa, *st.cs_ir, st) && layout.plan(*st.cs_ir, prog, st);
}

bool dispatch(FbDev* self, P::State& st, const P::Dispatch& dp) {
    auto& d = *reinterpret_cast<Device*>(self);
    const auto& prog = *reinterpret_cast<const Program*>(st.cs);
    Layout layout;
    layout.device = &d;
    return d.queue.ready && layout.plan(*st.cs_ir, prog, st) && launch(d, prog.cs, st.cs_ir->local_size, layout, dp, st.cs_ir, &st);
}

bool dispatch_blit(Device& d, Layout& layout, uint32_t width, uint32_t h, uint32_t dst_pitch,
                   uint32_t src_pitch, uint32_t pixel) {
    const uint32_t params[] = {abi::cpu_to_le32(width), abi::cpu_to_le32(dst_pitch),
                               abi::cpu_to_le32(src_pitch), abi::cpu_to_le32(pixel)};
    const auto& cs = src_pitch ? d.copy : d.fill;
    if (!layout.reserve(cs) || !layout.add(P::kMaxStorageBufs, reinterpret_cast<uintptr_t>(params), sizeof(params), false))
        return false;
    const uint32_t local[] = {linear_blit::kThreads, 1, 1};
    P::Dispatch dp;
    dp.groups[0] = (width + local[0] - 1) / local[0];
    dp.groups[1] = h;
    return launch(d, cs, local, layout, dp);
}

// Use the same native compiler and VMID 0 descriptors for linear video memory.
// Refuse sub-dword edges and overlapping spans before touching the destination.
bool blit(FbDev* self, const Area& dst, const Area* src, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    auto& d = *reinterpret_cast<Device*>(self);
    if (!d.queue.ready || !w || !h || h > P::kMaxGroups || (bytes != 1 && bytes != 2 && bytes != 4)) return false;
    const uint64_t row = uint64_t{w} * bytes;
    if ((row & 3u) || row > P::kMaxGroups * linear_blit::kThreads * 4u) return false;
    Layout layout;
    auto area = [&](const Area& a, Range& r) {
        const uint64_t x = uint64_t{a.x} * bytes;
        if (x + row > a.pitch || (a.pitch & 3u)) return false;
        const uint64_t skip = uint64_t{a.y} * a.pitch + x, size = (h - 1ull) * a.pitch + row;
        if (size > UINT32_MAX || skip > UINT64_MAX - size || !d.gpu_range(a.off, skip + size)) return false;
        const uint64_t off = a.off + skip;
        if (off & 3u) return false;
        const auto origin = reinterpret_cast<uintptr_t>(self->pixels) - d.vram;
        r = {0, static_cast<uint32_t>(size), origin + off, false, true};
        return true;
    };
    Range& to = layout.ranges[0];
    Range& from = layout.ranges[1];
    if (!area(dst, to)) return false;
    if (src && (!area(*src, from) || (to.off < from.off + from.size && from.off < to.off + to.size))) return false;
    if (bytes == 1) pixel = (pixel & 255u) * 0x01010101u;
    if (bytes == 2) pixel = (pixel & 65535u) * 0x00010001u;
    const auto width = static_cast<uint32_t>(row / 4);
    return dispatch_blit(d, layout, width, h, dst.pitch, src ? src->pitch : 0, pixel);
}

void attach_blits(Device& d) {
    S::Module fill, copy;
    if (!linear_blit::build(fill, false) || !linear_blit::build(copy, true) ||
        !compile_compute(d.isa, fill, d.fill) || !compile_compute(d.isa, copy, d.copy)) return;
    d.base.hw_fill_area = [](FbDev* b, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
        return blit(b, a, nullptr, w, h, bytes, pixel);
    };
    d.base.hw_copy_area = [](FbDev* b, const Area& a, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
        return blit(b, a, &src, w, h, bytes, 0);
    };
    d.base.hw_2d_accel = true;
}

// Test the same IR, descriptor, queue and readback path the clients will use.
// Two partial waves exercise group and local IDs, and the final store is out of bounds.
bool smoke(Device& d) {
    S::Module ir;
    ir.stage = S::Stage::kCompute;
    ir.local_size[0] = 8;
    ir.sbuf(0, true);
    const auto id = S::isrc(ir.input(S::Sem::kGlobalId));
    const auto offset = ir.temp(), result = ir.temp();
    ir.emit(S::Op::kShl, S::rdst(offset, 1), id, S::msrc(ir.imm_u(2, 0, 0, 0)));
    ir.emit(S::Op::kIAdd, S::rdst(result, 1), id, S::msrc(ir.imm_u(41, 0, 0, 0)));
    S::Dst dst{};
    dst.mask = 1;
    ir.emit(S::Op::kStG, dst, S::rsrc(offset), S::rsrc(result));
    uint32_t data[16]{};
    Layout layout;
    ComputeShader cs;
    if (ir.failed() || !compile_compute(d.isa, ir, cs)) return false;
    if (!layout.reserve(cs)) return false;
    if (!layout.add(0, reinterpret_cast<uintptr_t>(data), 15 * 4, true)) return false;
    P::Dispatch dp;
    dp.groups[0] = 2;
    auto* guard = reinterpret_cast<volatile uint32_t*>(d.vram + d.arena + layout.ranges[0].off + 60);
    *guard = 0xdecafbad;
    if (!launch(d, cs, ir.local_size, layout, dp) || *guard != 0xdecafbad) return false;
    for (uint32_t i = 0; i < 15; ++i)
        if (abi::le32_to_cpu(data[i]) != 41u + i) return false;
    return true;
}
// Linear windows use the host-addressed pipe, including buffers backed by
// the exposed VRAM heap. Never put a CPU address into a GPU descriptor.
bool linear_depth(Device& d, const P::Surface& zs, Range& out) {
    const uint64_t begin = reinterpret_cast<uintptr_t>(d.base.pixels);
    const bool wide = zs.fmt == abi::PipeFmt::kZ32FloatS8X24Uint;
    const bool z16 = zs.fmt == abi::PipeFmt::kZ16Unorm;
    const uint32_t bpp = wide ? 8u : z16 ? 2u : 4u;
    if (!d.queue.ready || !d.vram || begin < d.vram || zs.mem.vram < begin || (zs.mem.vram & 3u) ||
        !zs.width || !zs.height || zs.width > 16384 || zs.height > 16384 || zs.samples != 1 ||
        zs.layers != 1 || zs.tiling || zs.driver_zs || zs.pitch < zs.width * bpp || (zs.pitch & 3u) ||
        (zs.fmt != abi::PipeFmt::kZ24UnormS8Uint && zs.fmt != abi::PipeFmt::kZ32Float && !wide && !z16)) return false;
    const uint64_t off = zs.mem.vram - begin, absolute = zs.mem.vram - d.vram;
    const uint64_t row_bytes = z16 ? ((uint64_t{zs.width} + 1u) & ~1ull) * 2u : uint64_t{bpp} * zs.width;
    const uint64_t bytes = (zs.height - 1ull) * zs.pitch + row_bytes;
    if (off >= d.base.vram_bytes || bytes > d.base.vram_bytes - off || bytes > zs.mem.size ||
        absolute >= d.bytes || bytes > d.bytes - absolute) return false;
    out = {0, static_cast<uint32_t>(bytes), static_cast<uint32_t>(absolute), false, true};
    return true;
}

bool depth_program(Device& d, ComputeShader& cs, depth::OpKind kind, bool packed, bool wide = false, bool z16 = false) {
    if (!cs.code.empty()) return true;
    S::Module ir;
    return depth::build(ir, kind, packed, wide, z16) && compile_compute(d.isa, ir, cs);
}
} // namespace

bool depth_convert(Device& d, const P::Surface& zs, uint32_t tiled_offset,
                   const DepthLayout& layout, bool store) {
    Layout l;
    if (!linear_depth(d, zs, l.ranges[0]) || !d.render || tiled_offset < d.render || (tiled_offset & 65535) ||
        layout.tiles != (zs.width + 127) / 128 || layout.bytes != layout.tiles * ((zs.height + 127) / 128) * 65536 ||
        uint64_t{tiled_offset} + layout.bytes > uint64_t{d.render} + d.render_bytes) return false;
    l.ranges[1] = {0, layout.bytes, tiled_offset, false, true};
    const bool packed = zs.fmt == abi::PipeFmt::kZ24UnormS8Uint;
    const bool wide = zs.fmt == abi::PipeFmt::kZ32FloatS8X24Uint;
    const bool z16 = zs.fmt == abi::PipeFmt::kZ16Unorm;
    const uint32_t idx = packed ? 1u : wide ? 2u : z16 ? 3u : 0u;
    auto& cs = store ? d.depth_store[idx] : d.depth_load[idx];
    if (!depth_program(d, cs, store ? depth::OpKind::kStore : depth::OpKind::kLoad, packed, wide, z16)) return false;
    const uint32_t params[] = {abi::cpu_to_le32(zs.width), abi::cpu_to_le32(zs.pitch), abi::cpu_to_le32(zs.height), 0};
    gpu::Vec<uint32_t> lut;
    if (!lut.resize(zs.width + zs.height)) return false;
    for (uint32_t x = 0; x < zs.width; ++x) lut[x] = abi::cpu_to_le32(layout.offset(x, 0));
    for (uint32_t y = 0; y < zs.height; ++y) lut[zs.width + y] = abi::cpu_to_le32(layout.offset(0, y));
    if (!l.reserve(cs) || !l.add(2, reinterpret_cast<uintptr_t>(lut.data()), 4u * zs.width, false) ||
        !l.add(3, reinterpret_cast<uintptr_t>(lut.data() + zs.width), 4u * zs.height, false) ||
        !l.add(P::kMaxStorageBufs, reinterpret_cast<uintptr_t>(params), sizeof(params), false)) return false;
    const uint32_t local[] = {8, 8, 1};
    P::Dispatch dp;
    dp.groups[0] = ((z16 && store ? (zs.width + 1u) / 2u : zs.width) + 7u) / 8u;
    dp.groups[1] = (zs.height + 7u) / 8u;
    return launch(d, cs, local, l, dp);
}

bool depth_fill(Device& d, const P::Surface& zs, uint32_t value, uint32_t mask) {
    Layout l;
    if (zs.fmt == abi::PipeFmt::kZ32FloatS8X24Uint || !linear_depth(d, zs, l.ranges[0])) return false;
    if (!mask) return true;
    auto& cs = d.depth_mask;
    const uint32_t params[] = {abi::cpu_to_le32(zs.width), abi::cpu_to_le32(zs.pitch),
                               abi::cpu_to_le32(~mask), abi::cpu_to_le32(value & mask)};
    if (!depth_program(d, cs, depth::OpKind::kFill, false) ||
        !l.reserve(cs) || !l.add(P::kMaxStorageBufs, reinterpret_cast<uintptr_t>(params), sizeof(params), false))
        return false;
    const uint32_t local[] = {64, 1, 1};
    P::Dispatch dp;
    dp.groups[0] = (zs.width + 63) / 64;
    dp.groups[1] = zs.height;
    return launch(d, cs, local, l, dp);
}

bool stencil_store(Device& d, const P::Surface& zs, uint32_t tiled_offset) {
    Layout l;
    if (!linear_depth(d, zs, l.ranges[0]) || !d.render || tiled_offset < d.render || (tiled_offset & 65535)) return false;
    const bool wide = zs.fmt == abi::PipeFmt::kZ32FloatS8X24Uint;
    if (!wide && zs.fmt != abi::PipeFmt::kZ24UnormS8Uint) return false;
    auto& cs = d.stencil_store_cs[wide ? 1 : 0];
    if (cs.code.empty()) {
        S::Module m;
        m.stage = S::Stage::kCompute;
        m.local_size[0] = 8, m.local_size[1] = 8;
        m.cbuf(0, 1);
        m.sbuf(0, true);
        m.sampler(0, S::TexTarget::k2D);
        const auto id = m.input(S::Sem::kGlobalId);
        const auto x = S::isrc(id, S::swz_rep(0)), y = S::isrc(id, S::swz_rep(1));
        const auto param = [](uint8_t c) { return S::csrc(0, 0, S::swz_rep(c)); };
        const auto imm = [&](uint32_t n) { return S::msrc(m.imm_u(n, 0, 0, 0)); };
        const auto reg = [](uint32_t r) { return S::rdst(r, 1); };
        const auto cond = m.temp(), tmp = m.temp(), addr = m.temp(), val = m.temp(), old = m.temp();
        m.emit(S::Op::kULt, reg(cond), x, param(0));
        m.emit(S::Op::kULt, reg(tmp), y, param(2));
        m.emit(S::Op::kAnd, reg(cond), S::rsrc(cond), S::rsrc(tmp));
        m.emit(S::Op::kIf, {}, S::rsrc(cond));
        auto& tx = m.emit(S::Op::kTxf, S::rdst(val, 1), S::isrc(id), imm(0));
        tx.unit = 0, tx.target = S::TexTarget::k2D;
        m.emit(S::Op::kIMul, reg(addr), y, param(1));
        m.emit(S::Op::kShl, reg(tmp), x, imm(wide ? 3u : 2u));
        m.emit(S::Op::kIAdd, reg(addr), S::rsrc(addr), S::rsrc(tmp));
        if (wide) m.emit(S::Op::kIAdd, reg(addr), S::rsrc(addr), imm(4));
        m.emit(S::Op::kLdG, reg(old), S::rsrc(addr));
        if (wide) {
            m.emit(S::Op::kAnd, reg(old), S::rsrc(old), imm(~0xffu));
            m.emit(S::Op::kAnd, reg(val), S::rsrc(val), imm(0xffu));
        } else {
            m.emit(S::Op::kAnd, reg(old), S::rsrc(old), imm(0x00ffffffu));
            m.emit(S::Op::kShl, reg(val), S::rsrc(val), imm(24));
        }
        m.emit(S::Op::kOr, reg(old), S::rsrc(old), S::rsrc(val));
        S::Dst dst{}; dst.mask = 1;
        m.emit(S::Op::kStG, dst, S::rsrc(addr), S::rsrc(old));
        m.emit(S::Op::kEndIf);
        if (m.failed() || !compile_compute(d.isa, m, cs)) return false;
    }
    const uint32_t params[] = {abi::cpu_to_le32(zs.width), abi::cpu_to_le32(zs.pitch), abi::cpu_to_le32(zs.height), 0};
    if (!l.reserve(cs) || !l.add(P::kMaxStorageBufs, reinterpret_cast<uintptr_t>(params), sizeof(params), false)) return false;
    l.img_table_off = (l.end + 255u) & ~255u;
    l.img_units = 1;
    if (l.img_table_off + 256u > kArena) return false;
    l.end = l.img_table_off + 256u;
    uint32_t tsharp[8];
    tiled_stencil_descriptor(d.isa, d.mc + tiled_offset, zs.width, zs.height, tsharp);
    const uint32_t local[] = {8, 8, 1};
    P::Dispatch dp;
    dp.groups[0] = (zs.width + 7u) / 8u;
    dp.groups[1] = (zs.height + 7u) / 8u;
    return launch(d, cs, local, l, dp, nullptr, nullptr, tsharp);
}

// The texture unit knows the sample swizzle, including pipe and layer XORs.
// Unpack one band at a time so the staging allocation fits the compute arena.
static bool ms_fetch(Isa isa, uint32_t words, ComputeShader& cs) {
    using namespace gpu::shader;
    Module m;
    m.stage = Stage::kCompute;
    m.local_size[0] = m.local_size[1] = 8;
    m.cbuf(0, 1);
    m.sbuf(0, true);
    m.sampler(0, TexTarget::k2DMSArray, TexRet::kUint);
    const auto id = m.input(Sem::kGlobalId);
    const auto x = isrc(id, swz_rep(0)), y = isrc(id, swz_rep(1));
    const auto param = [](uint8_t c) { return csrc(0, 0, swz_rep(c)); };
    const auto xy = m.temp(), addr = m.temp(), val = m.temp();
    m.emit(Op::kULt, rdst(addr, 1), x, param(0));
    m.emit(Op::kIf, {}, rsrc(addr));
    m.emit(Op::kMov, rdst(xy, 1), x);
    m.emit(Op::kIAdd, rdst(xy, 2), y, param(1));
    m.emit(Op::kMov, rdst(xy, 4), param(3));
    auto& tx = m.emit(Op::kTxf, rdst(val), rsrc(xy), param(2));
    tx.target = TexTarget::k2DMSArray;
    m.emit(Op::kIMul, rdst(addr, 1), y, param(0));
    m.emit(Op::kIAdd, rdst(addr, 1), rsrc(addr), x);
    m.emit(Op::kIMul, rdst(addr, 1), rsrc(addr), msrc(m.imm_u(words * 4, 0, 0, 0)));
    Dst dst{};
    dst.mask = (1u << words) - 1;
    m.emit(Op::kStG, dst, rsrc(addr), rsrc(val));
    m.emit(Op::kEndIf);
    return !m.failed() && compile_compute(isa, m, cs);
}

bool linearize_ms(FbDev* self, const P::Texture& t) {
    using F = abi::PipeFmt;
    auto& d = *reinterpret_cast<Device*>(self);
    const uint64_t ptr = host_address(d, t.mem.vram);
    const uint64_t bytes = P::linear_offset(t, 1, 0);
    if (!d.queue.ready || !t.driver_layout || t.samples <= 1 || t.levels != 1 || !bytes || bytes > t.mem.size ||
        bytes > UINT32_MAX ||
        !d.resident(ptr, t.mem.size) || (d.wait_gfx && !d.wait_gfx(d))) return false;
    // Keep the original BO intact until every sample and aspect has been read.
    gpu::Vec<uint8_t> linear, band;
    if (!linear.resize(bytes)) return false;
    const uint32_t cpp = P::fmt_info(t.fmt).bytes;
    const bool packed = t.fmt == F::kZ24UnormS8Uint, wide = t.fmt == F::kZ32FloatS8X24Uint;
    for (unsigned aspect = 0; aspect < (packed || wide ? 2u : 1u); ++aspect) {
        auto view = t;
        view.target = abi::PipeTexTarget::k2DMSArray;
        view.layers = t.depth;
        view.stencil = aspect != 0 || t.fmt == F::kS8Uint;
        const uint32_t words = cpp > 4 && !wide ? cpp / 4 : 1;
        if (!view.stencil && P::fmt_info(t.fmt).kind != P::kDepth) {
            // Preserve bits across views, including floating-point NaNs.
            view.fmt = cpp == 1 ? F::kR8Uint : cpp == 2 ? F::kR16Uint : cpp == 4 ? F::kR32Uint :
                       cpp == 8 ? F::kR32G32Uint : F::kR32G32B32A32Uint;
        }
        ComputeShader cs;
        if (!ms_fetch(d.isa, words, cs)) return false;
        const uint32_t row = t.width * 4 * words, rows = row ? (kArena / 2) / row : 0u;
        if (!rows || !band.resize(row * (rows < t.height ? rows : t.height))) return false;
        const char* why = nullptr;
        ImageView iv;
        if (!image_descriptor(d.isa, view, d.mc + ptr - d.vram, iv, why)) return false;
        for (uint32_t layer = 0; layer < t.depth; ++layer) {
            for (uint32_t s = 0; s < t.samples; ++s) {
                for (uint32_t y = 0; y < t.height; y += rows) {
                    const uint32_t n = rows < t.height - y ? rows : t.height - y;
                    const uint32_t params[] = {abi::cpu_to_le32(t.width), abi::cpu_to_le32(y), abi::cpu_to_le32(s), abi::cpu_to_le32(layer)};
                    Layout l;
                    if (!l.reserve(cs) || !l.add(0, reinterpret_cast<uintptr_t>(band.data()), row * n, true) ||
                        !l.add(P::kMaxStorageBufs, reinterpret_cast<uintptr_t>(params), sizeof(params), false)) return false;
                    l.img_units = 1, l.img_table_off = l.end;
                    if (l.end + 256u > kArena) return false;
                    const uint32_t local[] = {8, 8, 1};
                    P::Dispatch dp;
                    dp.groups[0] = (t.width + 7) / 8, dp.groups[1] = (n + 7) / 8;
                    if (!launch(d, cs, local, l, dp, nullptr, nullptr, iv.words)) return false;
                    auto* dst = linear.data() + ((layer * t.samples + s) * t.height + y) * t.width * cpp;
                    if (!packed && !wide && cpp >= 4) __builtin_memcpy(dst, band.data(), row * n);
                    else for (uint32_t i = 0; i < n * t.width; ++i, dst += cpp) {
                        const uint32_t v = abi::rd_le32(band.data() + 4 * i);
                        if (aspect) dst[packed ? 3 : 4] = static_cast<uint8_t>(v);
                        else if (packed) abi::wr_le32(dst, gpu::sw::unorm24(__builtin_bit_cast(float, v)));
                        else if (wide) abi::wr_le64(dst, v);
                        else if (t.fmt == F::kZ16Unorm) abi::wr_le16(dst, gpu::sw::unorm(__builtin_bit_cast(float, v), 65535));
                        else __builtin_memcpy(dst, band.data() + 4 * i, cpp);
                    }
                }
            }
        }
    }
    __builtin_memcpy(reinterpret_cast<void*>(ptr), linear.data(), bytes);
    d.flush();
    return true;
}

void depth_discard(Device& d) {
    d.cached_z = {};
    d.z_dirty = false;
    d.cached_s = {};
    d.s_dirty = false;
    d.s_offset = 0;
}

// The depth attachment can remain bound while the stencil image changes.
bool stencil_resolve(Device& d) {
    const bool ok = !d.s_dirty || (d.queue.ready && stencil_store(d, d.cached_s, d.s_offset));
    d.cached_s = {};
    d.s_dirty = false;
    d.s_offset = 0;
    return ok;
}

// A failed writeback loses the tiles' contents rather than keeping the
// buffer locked out until it is freed.
bool depth_resolve(Device& d) {
    bool ok = true;
    if (d.z_dirty) {
        DepthLayout layout;
        ok = d.queue.ready && layout.init(d.isa, d.read(d.regs.gb_addr_config), d.cached_z.width, d.cached_z.height) &&
             depth_convert(d, d.cached_z, d.render, layout, true);
        if (ok) ++d.z_stores;
    }
    if (!stencil_resolve(d)) ok = false;
    depth_discard(d);
    return ok;
}

static bool overlaps(const P::Surface& surface, uintptr_t start, uint64_t size) {
    if (!size || !surface.valid()) return false;
    const auto& m = surface.mem;
    return start <= m.vram ? m.vram - start < size : start - m.vram < m.size;
}

bool depth_overlaps(const Device& d, uintptr_t start, uint64_t size) {
    return overlaps(d.cached_z, start, size) || overlaps(d.cached_s, start, size);
}

void depth_invalidate(Device& d, uintptr_t start, uint64_t size) {
    if (overlaps(d.cached_s, start, size)) {
        d.cached_s = {};
        d.s_dirty = false;
        d.s_offset = 0;
    }
    if (overlaps(d.cached_z, start, size)) {
        // Stencil tiles follow depth in the arena. Save a surviving stencil
        // image before its tiles become available for the next allocation.
        (void)stencil_resolve(d);
        depth_discard(d);
    }
}

bool depth_resolve_host(Device& d, uintptr_t start, uint64_t size) {
    if (depth_overlaps(d, start, size)) (void)depth_resolve(d);
    return true;
}

bool depth_resident(const Device& d, const P::Surface& zs) {
    const auto& z = d.cached_z;
    return z.valid() && z.mem.vram == zs.mem.vram && z.mem.size == zs.mem.size && z.fmt == zs.fmt &&
           z.width == zs.width && z.height == zs.height && z.pitch == zs.pitch &&
           z.samples == zs.samples && z.layers == zs.layers && !zs.tiling && !zs.driver_zs;
}

// A full depth clear makes the previous depth contents unobservable. The
// stencil byte stays in the linear surface and is merged on writeback.
bool depth_clear_tiles(Device& d, const P::Surface& zs, uint32_t bits) {
    DepthLayout layout;
    Range linear;
    if (!d.render || zs.mem.vram < reinterpret_cast<uintptr_t>(d.base.pixels) + d.base.fb_bytes ||
        !linear_depth(d, zs, linear) || !layout.init(d.isa, d.read(d.regs.gb_addr_config), zs.width, zs.height) ||
        layout.bytes > d.render_bytes || (!depth_resident(d, zs) && !depth_resolve(d))) return false;
    Layout l;
    l.ranges[0] = {0, layout.bytes, d.render, false, true};
    constexpr uint32_t tile = 65536;
    if (!dispatch_blit(d, l, tile / 4, layout.bytes / tile, tile, 0, bits)) return false;
    d.cached_z = zs;
    d.z_dirty = true;
    return true;
}

bool depth_acquire(Device& d, const P::Surface& zs, const DepthLayout& layout) {
    if (depth_resident(d, zs)) return d.queue.ready;
    if (!depth_resolve(d) || !depth_convert(d, zs, d.render, layout, false)) return false;
    ++d.z_loads;
    d.cached_z = zs;
    return true;
}

const char* attach_compute(Device& d) {
    d.arena = d.alloc(kArena, 4096);
    if (!d.arena) return "compute VRAM";
    if (!queue_init(d, d.queue)) return "queue fence";
    if (!smoke(d)) {
        queue_stop(d, d.queue);
        return "compute self-test";
    }
    auto& b = d.base;
    b.hw_stop = [](FbDev* self) {
        Device& dev = *reinterpret_cast<Device*>(self);
        if (self->hw_cursor_move) self->hw_cursor_move(self, 0, 0, false);
        gfx_ring_stop(dev, dev.gfx);
        queue_stop(dev, dev.queue);
    };
    b.pipe_caps = [](FbDev* self, abi::PipeCaps& c) {
        if (!reinterpret_cast<Device*>(self)->queue.ready) return;
        c.features = abi::kPipeFeatCompute;
        c.max_cs_threads = c.max_cs_size_x = c.max_cs_size_y = c.max_cs_size_z = 1024;
        c.max_cs_shared = 65536;
        c.max_cs_storage_bufs = P::kMaxStorageBufs;
    };
    b.pipe_compute_host = true;
    b.pipe_shader_create = create;
    b.pipe_shader_destroy = [](FbDev*, P::Shader* sh) {
        if (reinterpret_cast<ShaderBase*>(sh)->graphics) graphics_destroy(sh);
        else gpu::destroy(reinterpret_cast<Program*>(sh));
    };
    b.pipe_dispatch_supported = supported;
    b.pipe_dispatch = dispatch;
    attach_blits(d);
    return nullptr;
}
} // namespace fb::rdna
