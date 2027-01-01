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
    // Triangle lists use a draw-local map. Reuse its allocation without
    // clearing all the hash slots between small indexed draws.
    struct Slot { uint16_t generation, index; };
    gpu::Vec<Slot> remap;
    uint16_t generation = 0;
    gpu::Vec<uint32_t> order;
    gpu::Vec<float> data;
    gpu::Vec<uint16_t> indices;
    uint32_t attribs = 0;

    bool prepare(const gpu::pipe::State& st, const gpu::pipe::Draw& draw, bool flat = false, uint32_t limit = UINT16_MAX,
                 unsigned used = ~0u) {
        namespace P = gpu::pipe;
        using Prim = abi::PipePrim;
        if (!st.vs_ir || draw.instances != 1 || draw.count < 3 || draw.count > UINT16_MAX ||
            draw.prim < Prim::kTriangles || draw.prim > Prim::kPolygon || st.nattrib > P::kMaxAttribs)
            return false;
        const auto& inputs = st.vs_ir->inputs;
        if (inputs.empty() || inputs.size() > P::kMaxAttribs / (flat ? 2u : 1u)) return false;
        attribs = inputs.size() * (flat ? 2 : 1);
        auto mapped = [](const P::Mem& m) { return m.vram && m.vram <= UINTPTR_MAX && m.size <= UINTPTR_MAX - m.vram; };
        // Keep declaration-order slots even for unused inputs. Their
        // bindings need no decoding and the GP sees deterministic zeros.
        // Resolve the buffer, divisor and last complete element once per
        // binding. Indexed draws still check every referenced vertex.
        struct Source {
            const uint8_t* base;
            uint32_t stride, last;
            abi::PipeFmt fmt;
        } src[P::kMaxAttribs];
        for (uint32_t i = 0; i < inputs.size(); ++i) {
            auto& source = src[i];
            source = {};
            if (!(used & (1u << i))) continue;
            const auto& in = inputs[i];
            if (in.sem != gpu::shader::Sem::kGeneric || in.index >= P::kMaxAttribs) return false;
            for (uint32_t a = 0; a < st.nattrib; ++a) {
                const auto& at = st.attrib[a];
                if (at.location != in.index) continue;
                if (at.slot >= P::kMaxVertexBuffers || !P::fmt_is_vertex(at.fmt) || !mapped(st.vb[at.slot].mem)) return false;
                const auto kind = P::fmt_info(at.fmt).kind;
                if (kind == P::kUint || kind == P::kSint) return false;
                const auto& vb = st.vb[at.slot];
                const uint64_t offset = at.offset + (vb.divisor ? uint64_t{draw.base_instance} * vb.stride : 0);
                const unsigned size = P::fmt_info(at.fmt).bytes;
                if (offset > vb.mem.size || size > vb.mem.size - offset) return false;
                const unsigned stride = vb.divisor ? 0 : vb.stride;
                const uint64_t last = stride ? (vb.mem.size - offset - size) / stride : UINT32_MAX;
                source = {reinterpret_cast<const uint8_t*>(uintptr_t(vb.mem.vram + offset)), stride,
                          last < UINT32_MAX ? uint32_t(last) : UINT32_MAX, at.fmt};
            }
        }

        const auto& ib = st.ib;
        const uint32_t width = ib.index_bytes;
        if (draw.indexed && ((width != 1 && width != 2 && width != 4) || !mapped(ib.mem) ||
            (uint64_t{draw.first} + draw.count) * width > ib.mem.size)) return false;
        const bool first = st.rs.flags & abi::kPipeRsFlatFirst;

        uint32_t slots = 1;
        while (slots < draw.count) slots *= 2;
        // Independent triangles need no provoking-vertex duplication or
        // topology conversion. Remap once, then fetch each attribute as a
        // stream so format selection and bounds checks stay outside the loop.
        if (!flat && draw.prim == Prim::kTriangles && (!draw.indexed || !ib.restart)) {
            const unsigned count = draw.count - draw.count % 3;
            if (count > limit || !indices.resize(count) || !order.resize(count)) return false;
            unsigned unique = 0, highest = 0;
            if (!draw.indexed) {
                for (unsigned i = 0; i < count; ++i) {
                    indices[i] = i;
                    order[i] = draw.first + i;
                    if (order[i] > highest) highest = order[i];
                }
                unique = count;
            } else {
                if (!++generation) {
                    remap.clear();
                    ++generation;
                }
                if (remap.size() < slots && !remap.resize(slots)) return false;
                const auto* base = reinterpret_cast<const uint8_t*>(uintptr_t(ib.mem.vram)) + uint64_t{draw.first} * width;
                auto gather = [&](auto read) {
                    for (unsigned i = 0; i < count; ++i) {
                        const uint32_t id = read(i) + static_cast<uint32_t>(draw.base_vertex);
                        auto& e = remap[id & (slots - 1)];
                        if (e.generation != generation || order[e.index] != id) {
                            if (id > highest) highest = id;
                            order[unique] = id;
                            e = {generation, uint16_t(unique++)};
                        }
                        indices[i] = e.index;
                    }
                };
                if (width == 4) gather([&](unsigned i) { return abi::rd_le32(base + 4 * i); });
                else if (width == 2) gather([&](unsigned i) { return abi::rd_le16(base + 2 * i); });
                else gather([&](unsigned i) { return base[i]; });
            }
            // Active attributes overwrite their complete vec4. Zero any
            // holes when the compiler leaves an input unused.
            if ((used & ((1u << attribs) - 1u)) != (1u << attribs) - 1u) data.clear();
            if (!data.resize(unique * attribs * 4)) return false;
            for (unsigned i = 0; i < attribs; ++i) {
                if (!(used & (1u << i))) continue; // resize zeroes unused lanes
                const auto& s = src[i];
                const unsigned stride = attribs * 4;
                auto* dst = data.data() + i * 4;
                if (!s.base) {
                    const auto* v = st.attrib_value[inputs[i].index];
                    for (unsigned j = 0; j < unique; ++j) __builtin_memcpy(dst + j * stride, v, 16);
                    continue;
                }
                if (highest > s.last) return false;
                using F = abi::PipeFmt;
                auto fetch = [&](auto convert) {
                    for (unsigned j = 0; j < unique; ++j) {
                        const auto* p = s.base + uintptr_t(order[j]) * s.stride;
                        convert(dst + j * stride, p);
                    }
                };
                if (s.fmt == F::kR32G32B32A32Float || s.fmt == F::kR32G32B32Float || s.fmt == F::kR32G32Float) {
                    const unsigned lanes = s.fmt == F::kR32G32Float ? 2 : s.fmt == F::kR32G32B32Float ? 3 : 4;
                    fetch([&](float* out, const uint8_t* p) {
                        out[0] = gpu::fmath::from_bits(abi::rd_le32(p));
                        out[1] = gpu::fmath::from_bits(abi::rd_le32(p + 4));
                        out[2] = lanes > 2 ? gpu::fmath::from_bits(abi::rd_le32(p + 8)) : 0.0f;
                        out[3] = lanes == 4 ? gpu::fmath::from_bits(abi::rd_le32(p + 12)) : 1.0f;
                    });
                } else if (s.fmt == F::kR8G8B8A8Unorm) {
                    fetch([](float* out, const uint8_t* p) {
                        for (unsigned k = 0; k < 4; ++k) out[k] = gpu::sw::un8(p[k]);
                    });
                } else {
                    fetch([&](float* out, const uint8_t* p) {
                        uint32_t v[4];
                        gpu::sw::fetch_attr(s.fmt, p, v);
                        __builtin_memcpy(out, v, sizeof(v));
                    });
                }
            }
            return true;
        }
        data.clear();
        indices.clear();
        cache.clear();
        const uint32_t estimate = draw.count < limit ? draw.count : limit;
        if (!cache.resize(slots) || !indices.reserve(estimate) || !data.reserve(estimate * attribs * 4)) return false;
        auto pack = [&](uint32_t id) {
            for (uint32_t i = 0; i < inputs.size(); ++i) {
                uint32_t v[4];
                const auto& source = src[i];
                if (source.base) {
                    if (id > source.last) return false;
                    const auto* p = source.base + uintptr_t(id) * source.stride;
                    if (source.fmt == abi::PipeFmt::kR32G32Float) {
                        v[0] = abi::rd_le32(p);
                        v[1] = abi::rd_le32(p + 4);
                        v[2] = 0;
                        v[3] = gpu::fmath::bits(1);
                    } else if (source.fmt == abi::PipeFmt::kR32G32B32A32Float || source.fmt == abi::PipeFmt::kR32G32B32Float) {
                        for (unsigned j = 0; j < 3; ++j) v[j] = abi::rd_le32(p + 4 * j);
                        v[3] = source.fmt == abi::PipeFmt::kR32G32B32A32Float ? abi::rd_le32(p + 12) : gpu::fmath::bits(1);
                    } else gpu::sw::fetch_attr(source.fmt, p, v);
                } else if (used & (1u << i)) {
                    __builtin_memcpy(v, st.attrib_value[inputs[i].index], sizeof(v));
                } else {
                    __builtin_memset(v, 0, sizeof(v));
                }
                float values[4];
                __builtin_memcpy(values, v, sizeof(v));
                if (!data.append(values, 4)) return false;
            }
            return true;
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
                if (ib.restart && raw == ib.restart_index) {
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
