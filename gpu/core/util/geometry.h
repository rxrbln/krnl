// Identity of vertex fetch and triangle assembly for resident geometry
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"

namespace gpu::pipe {

// Cache inputs, never vertex shader results. Versions name private buffer
// contents across draws. The bound memory length also identifies the binding
// offset within that version. No pointers into mutable client state survive.
struct GeometryKey {
    struct Input {
        uint64_t version = 0, bytes = 0;
        uint32_t offset = 0, stride = 0, divisor = 0;
        PipeFmt format = PipeFmt::kNone;
        uint32_t value[4]{};
        bool operator==(const Input&) const = default;
    } inputs[kMaxAttribs];
    uint64_t ib_version = 0, ib_bytes = 0;
    uint32_t width = 0, restart_index = 0;
    uint32_t first = 0, count = 0, instances = 0, base_instance = 0, ninputs = 0;
    int32_t base_vertex = 0;
    abi::PipePrim prim{};
    bool restart = false, flat = false, flat_first = false;
    bool operator==(const GeometryKey&) const = default;

    // For drivers packing generic float inputs in shader declaration order.
    // Builtins and externally writable buffers always take the uncached path.
    bool capture(const State& st, const Draw& d, bool provoking) {
        *this = {};
        if (!st.vs_ir || st.vs_ir->inputs.size() > kMaxAttribs || st.nattrib > kMaxAttribs) return false;
        prim = d.prim;
        first = d.first;
        count = d.count;
        instances = d.instances;
        base_instance = d.base_instance;
        flat = provoking;
        flat_first = flat && (st.rs.flags & abi::kPipeRsFlatFirst);
        if (d.indexed) {
            const auto& ib = st.ib;
            if (!ib.version) return false;
            ib_version = ib.version;
            ib_bytes = ib.mem.size;
            width = ib.index_bytes;
            restart = ib.restart;
            restart_index = ib.restart_index;
            base_vertex = d.base_vertex;
        }
        const Attrib* bound[kMaxAttribs]{};
        for (unsigned i = 0; i < st.nattrib; ++i) {
            const auto& a = st.attrib[i];
            if (a.location >= kMaxAttribs || a.slot >= kMaxVertexBuffers) return false;
            bound[a.location] = &a;
        }
        for (const auto& io : st.vs_ir->inputs) {
            if (io.sem != shader::Sem::kGeneric || io.index >= kMaxAttribs) return false;
            auto& in = inputs[ninputs++];
            if (const auto* a = bound[io.index]) {
                const auto& vb = st.vb[a->slot];
                if (!vb.version) return false;
                in.version = vb.version;
                in.bytes = vb.mem.size;
                in.offset = a->offset;
                in.format = a->fmt;
                in.stride = vb.stride;
                in.divisor = vb.divisor;
            } else __builtin_memcpy(in.value, st.attrib_value[io.index], sizeof(in.value));
        }
        return true;
    }
};

} // namespace gpu::pipe
