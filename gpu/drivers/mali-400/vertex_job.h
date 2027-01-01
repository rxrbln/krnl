// Private vertex command, shader and attribute storage for Utgard
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// Included in the device namespace. All pointers sent to the GP are
// offsets in the driver's private address space, independent of client BOs.
struct VertexJob {
    static constexpr uint32_t kBase = kGpuVa + (16u << 20);
    // GP descriptors share a fixed DMA window with shader code and indices.
    // Further textured draws can still join using the shared CPU vertex path.
    static constexpr unsigned kDraws = kMaxPpDraws, kBanks = 4;
    static constexpr unsigned kCapacity = kDmaSize / 16;
    static constexpr uint32_t kPosition = kBase + kDmaSize, kColorOut = kPosition + kDmaSize;
    static constexpr uint32_t kInputs = kColorOut + kDmaSize;
    static_assert(kInputs + kBanks * kDmaSize <= kBase + (1u << 22));
    struct Memory {
        alignas(kPageBytes) uint32_t table[kPageBytes / 4];
        // One active frame at a time. Keep its page tables inaccessible as data.
        alignas(kPageBytes) uint32_t scanout[2 * kPageBytes / 4];
        alignas(64) PlbuCommand vs[kDraws * 9];
        // Code and uniforms grow from the front, descriptors from the back.
        // Keep room for sixteen maximum-size draws or many smaller ones.
        alignas(64) uint32_t shader[16 * (512 * 4 + 1024 + 32 + 16)];
        alignas(64) uint16_t elements[kCapacity];
    };
    static_assert(sizeof(Memory) <= kDmaSize);
    Memory* mem = nullptr;
    uint32_t tables_pa = 0;
    uint64_t scanout_dma = 0, scanout_span = 0;
    using Vec4 = uint32_t[4];
    Vec4 *positions = nullptr, *colors = nullptr;
    uint8_t* inputs[kBanks]{};
    unsigned draws = 0, bytes = 0, commands = 0, vertices = 0, indices = 0;
    uint32_t cull;
    P::Rect clip;
    gp::Interval bounds[kDraws][2];
    bool ready = false;

    // These entries describe the bytes already in inputs and elements.
    // A different batch layout invalidates the overlapping suffix. Neither
    // packed data nor BO pointers are held in a second cache.
    struct Resident {
        P::GeometryKey key;
        gp::AttributeBounds attributes;
        unsigned vertices = 0, indices = 0;
        bool valid = false;
    };
    gpu::Vec<Resident> resident;
    uint64_t hits = 0, uploads = 0;

    bool intersects(unsigned x, unsigned y, unsigned w, unsigned h) const {
        for (unsigned i = 0; i < draws; ++i) {
            const auto* b = bounds[i];
            if (b[0].lo <= float(x + w) + 1 && b[0].hi >= float(x) - 1 &&
                b[1].lo <= float(y + h) + 1 && b[1].hi >= float(y) - 1) return true;
        }
        return false;
    }

    bool allocate(Mali400& gpu) {
        uint64_t pa = 0, va = 0;
        if (!Mali400::allocate_window(*gpu.io, pa, va)) return false;
        mem = reinterpret_cast<Memory*>(static_cast<uintptr_t>(va));
        gpu.job->directory[kBase >> 22] = cpu_to_le32(uint32_t(pa) | 1u);
        tables_pa = uint32_t(pa) + offsetof(Memory, scanout);
        for (unsigned off = offsetof(Memory, vs); off < kDmaSize; off += kPageBytes)
            mem->table[off / kPageBytes] = cpu_to_le32((uint32_t(pa) + off) | 7u);
        positions = reinterpret_cast<Vec4*>(map(gpu, kPosition));
        colors = reinterpret_cast<Vec4*>(map(gpu, kColorOut));
        return positions && colors && reserve(gpu, 1);
    }

    uint8_t* map(Mali400& gpu, uint32_t base) {
        uint64_t pa = 0, va = 0;
        if (!Mali400::allocate_window(*gpu.io, pa, va)) return nullptr;
        for (unsigned off = 0; off < kDmaSize; off += kPageBytes)
            mem->table[(base - kBase + off) / kPageBytes] = cpu_to_le32((uint32_t(pa) + off) | 7u);
        return reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    }

    bool reserve(Mali400& gpu, unsigned size) {
        if (size > kBanks * kDmaSize - bytes) return false;
        for (unsigned i = bytes / kDmaSize; i * kDmaSize < bytes + size; ++i) {
            if (!inputs[i]) inputs[i] = map(gpu, kInputs + i * kDmaSize);
            if (!inputs[i]) return false;
        }
        return true;
    }

    unsigned used = 0;
    static unsigned aligned(unsigned n) { return (n + 15u) & ~15u; }
    static constexpr unsigned attribute_offset(unsigned draw) {
        return sizeof(Memory::shader) / 4 - 48 * (draw + 1);
    }
    uint32_t* outputs(unsigned draw) const { return mem->shader + attribute_offset(draw) + 32; }
    bool fits(const gp::Compiler& c) const {
        return draws < kDraws && used + aligned(c.nwords) + aligned(c.program.count * 4) <= attribute_offset(draws);
    }

    bool transformed = false;
    void clear() { transformed = false; used = draws = bytes = commands = vertices = indices = 0; }

    void emit(uint32_t value, uint32_t command) {
        mem->vs[commands++] = {cpu_to_le32(value), cpu_to_le32(command)};
    }

    uint32_t va(const void* field) const {
        return kBase + (reinterpret_cast<uintptr_t>(field) - reinterpret_cast<uintptr_t>(mem));
    }

    uint32_t append(const gp::Program& program, const uint32_t* uniforms, unsigned nwords,
                const float* data, unsigned attribs, unsigned count,
                unsigned nvars = 1, uint32_t var_base = kColorOut, uint32_t pos_base = kPosition,
                uint32_t code_va = 0) {
        transformed = false;
        auto* attrs = mem->shader + attribute_offset(draws);
        const unsigned stride = 16 * attribs;
        for (unsigned i = 0; i < attribs; ++i) {
            attrs[2 * i] = cpu_to_le32(kInputs + bytes + 16 * i);
            attrs[2 * i + 1] = cpu_to_le32((stride << 11) | 3u);
        }
        // Adjacent in the GP address space, separate DMA allocations
        // in the service. A draw may span an allocation boundary.
        unsigned left = count * stride;
        if (!data) {
            bytes += left;
            left = 0;
        }
        while (left) {
            unsigned n = kDmaSize - bytes % kDmaSize;
            if (n > left) n = left;
            auto* dst = inputs[bytes / kDmaSize] + bytes % kDmaSize;
            for (unsigned i = 0; i < n / 4; ++i) abi::wr_le32(dst + i * 4, bits(data[i]));
            data += n / 4;
            bytes += n;
            left -= n;
        }
        auto* out = outputs(draws);
        out[0] = cpu_to_le32(pos_base + 16 * vertices);
        out[1] = cpu_to_le32(0x8020);
        const uint32_t vstride = nvars * 16u;
        for (unsigned vi = 0; vi < nvars; ++vi) {
            out[2 + 2 * vi] = cpu_to_le32(var_base + vertices * vstride + vi * 16u);
            out[3 + 2 * vi] = cpu_to_le32((vstride << 11) | 3u);
        }
        auto* u = mem->shader + used;
        used += aligned(nwords);
        for (unsigned i = 0; i < nwords; ++i) u[i] = cpu_to_le32(uniforms[i]);
        if (!code_va) {
            auto* code = mem->shader + used;
            used += aligned(program.count * 4);
            __builtin_memcpy(code, program.words, program.count * 16);
            code_va = va(code);
        }
        emit(va(u), 0x30000000u | (((nwords + 3) / 4) << 16));
        emit(code_va, 0x40000000u | (program.count << 16));
        emit((program.prefetch << 20) | ((program.count - 1) << 10), 0x10000040u);
        emit((nvars << 8) | ((attribs - 1) << 24), 0x10000042u);
        emit(3, 0x10000041u);
        emit(va(attrs), 0x20000000u | (attribs << 17));
        emit(va(out), 0x20000008u | ((1u + nvars) << 17));
        emit((count << 24) | 1u, count >> 8);
        emit(0, 0x60000000u);
        ++draws;
        vertices += count;
        return code_va;
    }

    void start(Mali400& gpu) {
        const uint32_t base = va(mem->vs);
        gpu.write(kGeometry, base);
        gpu.write(kGeometry + 4, base + commands * sizeof(PlbuCommand));
        gpu.write(kGpCommand, 1);
    }

    bool run(Mali400& gpu, Mali400::Batch* batch = nullptr, bool post = false) {
        if (transformed) return true;
        return gpu.run_job(batch, true, 0, [&] {
            auto& ring = *gpu.io;
            start(gpu);
            if (post && batch) {
                batch->pending_vs = true;
                return true;
            }
            return gpu.complete_job(ring, kGpInterrupt, kGeometryMmu, 1, 0x703e64u) && gpu.flush_l2(ring);
        });
    }

    bool verify(Mali400& gpu) {
        if (!allocate(gpu)) return false;
        static gp::Program code;
        if (!code.copy4(gp::varying(0), gp::attr(0)) || !code.copy4(gp::varying(1), gp::attr(1))) return false;
        constexpr float data[] = {14, 2, 0.25f, 1, 0, 1, 0, 1, 2, 2, 0.25f, 1, 1, 0, 0, 1, 2, 14, 0.25f, 1, 0, 0, 1, 1};
        constexpr uint32_t zero[4]{};
        append(code, zero, 4, data, 2, 3);
        const bool ok = run(gpu);
        clear();
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned k = 0; k < 4; ++k)
                if (abi::le32_to_cpu(positions[i][k]) != bits(data[i * 8 + k]) ||
                    abi::le32_to_cpu(colors[i][k]) != bits(data[i * 8 + 4 + k])) return false;
        if (!ok) return false;
        using namespace gp;
        // Check the GP output-count register and the interleaved stride
        // used for smooth texture coordinates alongside a color.
        if (!code.copy4(varying(2), attr(0))) return false;
        append(code, zero, 4, data, 2, 3, 2);
        const bool interleaved = run(gpu);
        clear();
        if (!interleaved) return false;
        for (unsigned i = 0; i < 3; ++i)
            for (unsigned k = 0; k < 4; ++k)
                if (abi::le32_to_cpu(colors[2 * i][k]) != bits(data[i * 8 + 4 + k]) ||
                    abi::le32_to_cpu(colors[2 * i + 1][k]) != bits(data[i * 8 + k])) return false;
        static Program math;
        if (!math.emit(Op::kRcp, reg(0), uniform(0)) ||
            !math.emit(Op::kRsq, reg(0, 1), uniform(0)) ||
            !math.emit(Op::kMul, reg(0, 2), reg(0, 1), uniform(0)) ||
            !math.emit(Op::kAdd, reg(0, 3), reg(0), reg(0, 2)) ||
            !math.copy4(varying(0), reg(0)) ||
            !math.emit(Op::kLt, reg(1), uniform(0, 1), uniform(0)) ||
            !math.emit(Op::kSelect, reg(1, 1), reg(1), uniform(0), uniform(0, 1)) ||
            !math.emit(Op::kMax, reg(1, 2), uniform(0), uniform(0, 1)) ||
            !math.emit(Op::kMin, reg(1, 3), uniform(0), uniform(0, 1)) ||
            !math.copy4(varying(1), reg(1))) return false;
        constexpr uint32_t values[] = {bits(4), bits(1), 0, 0};
        append(math, values, 4, data, 2, 3);
        const bool result = run(gpu);
        clear();
        constexpr float expected[] = {0.25f, 0.5f, 2, 2.25f, 1, 4, 4, 1};
        for (unsigned i = 0; i < 8; ++i) {
            const auto* v = i < 4 ? positions[0] : colors[0];
            const float f = fm::from_bits(abi::le32_to_cpu(v[i % 4]));
            if (!(f >= expected[i] - 0.00001f && f <= expected[i] + 0.00001f)) return false;
        }
        return result;
    }
};

extern VertexJob vertex;


// Expose just the active writeback target, and only for the duration of
// one render pass. A partial last tile must fit in the reserved padding.
struct DirectFrame {
    static constexpr uint32_t kVa = 32u << 20;
    uint32_t* directory = nullptr;

    bool bind(Mali400& gpu, const FbDev& fb, const P::Surface& c, const P::Rect& area) {
        const uint64_t span = fb.scanout_span;
        if (!fb.scanout_dma || !span || span > (8u << 20) || (fb.scanout_dma | span) % kPageBytes ||
            !fb.scanout_count || fb.scanout_count > 4 ||
            fb.scanout_dma > (uint64_t{1} << 32) - fb.scanout_count * span || c.fmt != abi::PipeFmt::kB8G8R8A8Unorm ||
            c.pitch != fb.pitch || c.pitch != c.width * 4u || c.width % kTileSize ||
            area.x || area.y || area.w != fb.width || area.h != fb.height ||
            uint64_t{c.pitch} * ((area.h + 15) & ~15u) > span) return false;
        const auto offset = c.mem.vram - reinterpret_cast<uintptr_t>(fb.pixels) - fb.fb_bytes;
        const uint64_t dma = fb.scanout_address(offset);
        if (!dma || dma % kPageBytes || dma > (uint64_t{1} << 32) - span) return false;

        // The previous synchronous PP job has drained and detached its
        // directory. Rebind the aperture before the next MMU invalidation.
        const auto base = uint32_t(dma);
        if (vertex.scanout_dma != base || vertex.scanout_span != span) {
            auto& table = vertex.mem->scanout;
            for (unsigned off = 0; off < sizeof(table) / 4 * kPageBytes; off += kPageBytes)
                table[off / kPageBytes] = off < span ? cpu_to_le32((base + off) | 5u) : 0;
            vertex.scanout_dma = base;
            vertex.scanout_span = span;
        }
        directory = gpu.job->directory + (kVa >> 22);
        const auto pa = vertex.tables_pa;
        directory[0] = cpu_to_le32(pa | 1u);
        directory[1] = cpu_to_le32((pa + kPageBytes) | 1u);
        return true;
    }

    ~DirectFrame() {
        if (directory) directory[0] = directory[1] = 0;
    }
};
