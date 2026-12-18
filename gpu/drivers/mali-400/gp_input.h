// Pack host-addressed pipe draws for Utgard GP attribute fetch and indexed PLBU draws
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/util/sw_fmt.h"

namespace fb::mali {

// Host order until upload. GP inputs are vec4s in shader declaration order.
// For flat shading a second set comes from the primitive's provoking vertex.
// The GP uses those inputs for the varying and the first set for the position.
struct Inputs {
    struct Entry { uint32_t vertex, provoking, slot; };
    gpu::Vec<Entry> cache;
    gpu::Vec<float> data;
    gpu::Vec<uint16_t> indices;
    uint32_t attribs = 0;

    bool prepare(const gpu::pipe::State& st, const gpu::pipe::Draw& draw, bool flat = false, uint32_t limit = UINT16_MAX) {
        namespace P = gpu::pipe;
        using Prim = abi::PipePrim;
        data.clear();
        indices.clear();
        if (!st.vs_ir || draw.instances != 1 || draw.count < 3 || draw.count > UINT16_MAX ||
            draw.prim < Prim::kTriangles || draw.prim > Prim::kPolygon || st.nattrib > P::kMaxAttribs)
            return false;
        const auto& inputs = st.vs_ir->inputs;
        if (inputs.empty() || inputs.size() > P::kMaxAttribs / (flat ? 2u : 1u)) return false;
        attribs = inputs.size() * (flat ? 2 : 1);
        auto mapped = [](const P::Mem& m) { return m.vram && m.vram <= UINTPTR_MAX && m.size <= UINTPTR_MAX - m.vram; };
        const P::Attrib* bound[P::kMaxAttribs]{};
        for (uint32_t i = 0; i < inputs.size(); ++i) {
            const auto& in = inputs[i];
            if (in.sem != gpu::shader::Sem::kGeneric || in.index >= P::kMaxAttribs) return false;
            for (uint32_t a = 0; a < st.nattrib; ++a) {
                const auto& at = st.attrib[a];
                if (at.location != in.index) continue;
                if (at.slot >= P::kMaxVertexBuffers || !P::fmt_is_vertex(at.fmt) || !mapped(st.vb[at.slot].mem)) return false;
                const auto kind = P::fmt_info(at.fmt).kind;
                if (kind == P::kUint || kind == P::kSint) return false;
                bound[i] = &at;
            }
        }

        const auto& ib = st.ib;
        const uint32_t width = ib.index_bytes;
        if (draw.indexed && ((width != 1 && width != 2 && width != 4) || !mapped(ib.mem) ||
            (uint64_t{draw.first} + draw.count) * width > ib.mem.size)) return false;
        const uint32_t restart = draw.indexed ? ib.restart_index & (UINT32_MAX >> (32 - 8 * width)) : 0;
        const bool first = st.rs.flags & abi::kPipeRsFlatFirst;

        // Only host addresses are available here. Stage each referenced input
        // pair once when possible. A hash collision merely repeats a GP vertex.
        cache.clear();
        uint32_t slots = 1;
        while (slots < draw.count) slots *= 2;
        const uint32_t estimate = draw.count < limit ? draw.count : limit;
        if (!cache.resize(slots) || !indices.reserve(estimate) || !data.reserve(estimate * attribs * 4)) return false;
        auto pack = [&](uint32_t id) {
            float values[P::kMaxAttribs * 4];
            for (uint32_t i = 0; i < inputs.size(); ++i) {
                uint32_t v[4];
                if (const auto* at = bound[i]) {
                    const auto& vb = st.vb[at->slot];
                    const uint32_t elem = vb.divisor ? draw.base_instance : id;
                    const uint64_t off = uint64_t{elem} * vb.stride + at->offset;
                    if (off > vb.mem.size || P::fmt_info(at->fmt).bytes > vb.mem.size - off) return false;
                    const auto* p = reinterpret_cast<const uint8_t*>(uintptr_t(vb.mem.vram + off));
                    if (at->fmt == abi::PipeFmt::kR32G32B32A32Float || at->fmt == abi::PipeFmt::kR32G32B32Float) {
                        for (unsigned j = 0; j < 3; ++j) v[j] = abi::rd_le32(p + 4 * j);
                        v[3] = at->fmt == abi::PipeFmt::kR32G32B32A32Float ? abi::rd_le32(p + 12) : gpu::fmath::bits(1);
                    } else gpu::sw::fetch_attr(at->fmt, p, v);
                } else {
                    __builtin_memcpy(v, st.attrib_value[inputs[i].index], sizeof(v));
                }
                __builtin_memcpy(values + i * 4, v, sizeof(v));
            }
            return data.append(values, inputs.size() * 4);
        };
        uint32_t previous = 0, offset = 0, packed = 0;
        auto emit = [&](uint32_t id, uint32_t prov) {
            if (!flat) prov = 0;
            const uint32_t key = id ^ ((prov * 0x9e3779b1u) >> 16);
            Entry& e = cache[key & (slots - 1)];
            if (!e.slot || e.vertex != id || e.provoking != prov) {
                if (packed >= limit || packed >= UINT16_MAX || !pack(id)) return false;
                if (flat) {
                    // The other corners share their provoking inputs. Reserve
                    // before taking an address into the growable input array.
                    const unsigned words = inputs.size() * 4;
                    if (!data.reserve(data.size() + words)) return false;
                    if (packed && previous == prov) {
                        if (!data.append(data.data() + offset, words)) return false;
                    } else {
                        previous = prov;
                        offset = data.size();
                        if (!pack(prov)) return false;
                    }
                }
                e = {id, prov, ++packed};
            }
            return indices.push(static_cast<uint16_t>(e.slot - 1));
        };
        auto tri = [&](uint32_t a, uint32_t b, uint32_t c) {
            const uint32_t prov = first || draw.prim == Prim::kPolygon ? a : c;
            return indices.size() + 3 <= limit && emit(a, prov) && emit(b, prov) && emit(c, prov);
        };

        // Match the shared pipe's winding, quad diagonal and provoking vertex.
        uint32_t n = 0, anchor = 0, a = 0, b = 0;
        for (uint32_t i = 0; i < draw.count; ++i) {
            uint32_t v = draw.first + i;
            if (draw.indexed) {
                const uint64_t off = (uint64_t{draw.first} + i) * width;
                const auto* p = reinterpret_cast<const uint8_t*>(uintptr_t(ib.mem.vram + off));
                const uint32_t raw = width == 1 ? *p : width == 2 ? abi::rd_le16(p) : abi::rd_le32(p);
                if (ib.restart && raw == restart) {
                    n = 0;
                    continue;
                }
                v = raw + static_cast<uint32_t>(draw.base_vertex);
            }
            if (!n) anchor = v;
            switch (draw.prim) {
            case Prim::kTriangles:
                if (n % 3 == 2 && !tri(a, b, v)) return false;
                break;
            case Prim::kTriangleStrip:
                if (n < 2) break;
                if (n & 1) {
                    if (!(first ? tri(a, v, b) : tri(b, a, v))) return false;
                } else if (!tri(a, b, v)) return false;
                break;
            case Prim::kTriangleFan:
                if (n >= 2 && !(first ? tri(b, v, anchor) : tri(anchor, b, v))) return false;
                break;
            case Prim::kPolygon:
                if (n >= 2 && !tri(anchor, b, v)) return false;
                break;
            case Prim::kQuads:
                if (n % 4 == 0) anchor = v;
                if (n % 4 == 3 && !(tri(anchor, a, v) && tri(a, b, v))) return false;
                break;
            case Prim::kQuadStrip:
                if (n >= 3 && (n & 1) && !(tri(anchor, a, v) && tri(b, anchor, v))) return false;
                anchor = a;
                break;
            default: return false;
            }
            a = b, b = v;
            ++n;
        }
        return !indices.empty();
    }
};

} // namespace fb::mali
