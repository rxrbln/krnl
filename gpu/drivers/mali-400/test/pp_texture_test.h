// Utgard fragment sampler and descriptor limits.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

void test_pp_texture_units() {
    using namespace gpu::shader;
    static_assert(kMaxTextures >= 8);
    for (unsigned n : {5u, kMaxTextures, kMaxTextures + 1}) {
        Module fs;
        fs.stage = Stage::kFragment;
        const auto uv = isrc(fs.input(Sem::kTexCoord));
        const auto sum = fs.temp();
        for (unsigned i = 0; i < n; ++i) {
            const auto unit = 2 * i + 1;
            fs.sampler(unit, TexTarget::k2D);
            const auto t = i ? fs.temp() : sum;
            fs.emit(Op::kTex, rdst(t), uv).unit = unit;
            if (i) fs.emit(Op::kAdd, rdst(sum), rsrc(sum), rsrc(t));
        }
        fs.emit(Op::kMov, odst(fs.output(Sem::kColor)), rsrc(sum));
        CompiledFragment cf;
        CHECK(compile_fragment(fs, cf) == (n <= kMaxTextures));
        RenderStateConfig config{};
        config.sampler_count = n;
        config.tex_ptrs_va = 0x1000;
        uint32_t state[16]{};
        CHECK(pack_render_state(config, state) == (n <= kMaxTextures));
        if (n > kMaxTextures) continue;
        CHECK(cf.texture_count == n);
        for (unsigned i = 0; i < n; ++i) CHECK(cf.tex_units[i] == 2 * i + 1);
        unsigned samples = 0;
        for (unsigned pc = 0; pc < cf.program.word_count;) {
            const auto word = abi::le32_to_cpu(cf.program.words[pc]);
            if (!(word & 31u)) { CHECK(false); break; }
            if (word & (1u << (7 + kFieldSampler))) {
                // The 34-bit varying and the 30-bit sampler prefix end on a word boundary.
                CHECK(word & (1u << (7 + kFieldVarying)));
                CHECK((abi::le32_to_cpu(cf.program.words[pc + 3]) & 0xfff) == samples);
                ++samples;
            }
            pc += word & 31u;
        }
        CHECK(samples == n);
        CHECK(abi::le32_to_cpu(state[12]) == config.tex_ptrs_va);
        CHECK(((abi::le32_to_cpu(state[13]) >> 14) & 0x3fffu) == n);
    }

    using namespace fb::mali;
    static abi::IoRing ring{};
    static PpAux::Memory primary{}, secondary{};
    usr::ring_init(ring);
    device.io = &ring;
    pp_aux.mem = &primary;
    spare.mem = &secondary;
    spare.secondary = true;
    // A live reader keeps its old mappings until the next rotation.
    pp_aux.resident_stale = false;
    spare.resident_stale = false;
    constexpr unsigned base = TextureWindow::kBase + TextureWindow::kSize;
    constexpr unsigned entry = TextureWindow::kSize / kPageBytes;
    TextureWindow::set_mapping(base, 0x100007);
    CHECK(spare.resident_stale && primary.resident[entry] && !secondary.resident[entry]);
    rotate_staging();
    CHECK(!pp_aux.resident_stale && !spare.resident_stale);
    CHECK(!memcmp(primary.resident, secondary.resident, sizeof(primary.resident)));
    TextureWindow::set_mapping(base, 0);
    CHECK(spare.resident_stale && primary.resident[entry] && !secondary.resident[entry]);
    rotate_staging();
    CHECK(!primary.resident[entry] && !spare.resident_stale);
    auto start = fake::dma_bytes;
    constexpr unsigned bank = LargeTextures::kBank;
    std::vector<uint32_t> src(1024 * 512, 0x12345678);
    src[bank / 4] = 0xabcdef01;
    gpu::pipe::Texture t{};
    t.mem = {uintptr_t(src.data()), 2 * bank};
    t.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    t.width = 1024;
    t.height = 512;
    gpu::pipe::Sampler sampler{};
    uint32_t bytes = 0;
    CHECK(!texture(t, sampler, bytes, nullptr)); // too big for one staging bank
    CHECK(!texture(t, sampler, bytes, nullptr, nullptr, 0, false, true)); // untracked source
    t.content_version = 42;
    t.mem.size--;
    CHECK(!texture(t, sampler, bytes, nullptr, nullptr, 0, false, true));
    t.mem.size++;
    CHECK(texture(t, sampler, bytes, nullptr, nullptr, 0, false, true) && bytes == 2 * bank);

    LargeTextures cache{};
    unsigned address = 0;
    CHECK(cache.reserve(nullptr, 1, &t, &sampler, &address));
    CHECK(address == PpAux::kLargeVa && fake::dma_bytes == start + 2 * bank);
    auto& slot = cache.slots[0];
    CHECK(!memcmp(slot.dma[0], src.data(), bank));
    CHECK(!memcmp(slot.dma[1], src.data() + bank / 4, bank));
    rotate_staging();
    CHECK(LargeTextures::entries(0, 1) == primary.large[0] + bank / kPageBytes);
    CHECK(abi::le32_to_cpu(*LargeTextures::entries(0, 1)) == (uint32_t(uintptr_t(slot.dma[1])) | 7u));
    CHECK(cache.reserve(nullptr, 1, &t, &sampler, &address));
    CHECK(address == PpAux::kLargeVa && fake::dma_bytes == start + 2 * bank);

    // The new upload cannot clobber a previously queued version.
    src[0] = 0;
    ++t.content_version;
    CHECK(cache.reserve(nullptr, 1, &t, &sampler, &address));
    CHECK(address == PpAux::kLargeVa + 2 * bank && fake::dma_bytes == start + 4 * bank);
    CHECK(memcmp(slot.dma[0], src.data(), 4));
    CHECK(!memcmp(cache.slots[1].dma[0], src.data(), 4));
    cache.pending = 0;
    CHECK(cache.release(0) && cache.release(1));
    CHECK(!*LargeTextures::entries(0, 1) && !*LargeTextures::entries(1, 0));
    CHECK(fake::dma_bytes == start);

    // A failure on the second bank must unwind the first without
    // disturbing pinned slots. Retry once the pages become available.
    unsigned allocations = 0;
    fake::handler = [&](const abi::Sqe& q, int32_t& result) {
        if (q.opcode != uint8_t(abi::OpCode::kDmaAlloc) || ++allocations != 2) return false;
        result = abi::kErrNoMem;
        return true;
    };
    CHECK(!cache.reserve(nullptr, 1, &t, &sampler, &address));
    CHECK(!cache.pending && !*LargeTextures::entries(0, 0) && fake::dma_bytes == start);
    fake::handler = {};
    for (unsigned i = 0; i < LargeTextures::kWide; ++i) {
        ++t.content_version;
        CHECK(cache.reserve(nullptr, 1, &t, &sampler, &address));
        CHECK(address == PpAux::kLargeVa + 2 * bank * i);
    }
    ++t.content_version;
    CHECK(!cache.reserve(nullptr, 1, &t, &sampler, &address));
    src.resize(1024 * 1024);
    src.back() = 0x1234abcd;
    t.mem = {uintptr_t(src.data()), 4 * bank};
    t.height = 1024;
    CHECK(cache.reserve(nullptr, 1, &t, &sampler, &address));
    CHECK(address == PpAux::kLargeVa + 2 * bank * LargeTextures::kWide);
    const auto& big = cache.slots[LargeTextures::kWide];
    CHECK(big.dma[3] && !memcmp(big.dma[3] + bank - 4, &src.back(), 4));
    ++t.content_version;
    CHECK(!cache.reserve(nullptr, 1, &t, &sampler, &address));
    cache.pending = 0;
    for (unsigned i = 0; i < LargeTextures::kSlots; ++i) CHECK(cache.release(i));
    CHECK(fake::dma_bytes == start);
    pp_aux = {};
    spare = {};
    device.io = nullptr;
}
