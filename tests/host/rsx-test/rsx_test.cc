// PS3 RSX host test: push ring, wrap jump, 3D back-end + M2MF fences, M2MF copies, 3D solid fills, NV40/RSX 3D pipe
// (caps, formats, shader compilation, draws, clears, blits, textures, occlusion queries, XDR GART VBs/IBs/textures),
// register-page error recovery and system memory in the XDR pool
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "drivers/nv-common/test/nv40_3d_model.h"
#include "drivers/sony-rsx/chan.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

using namespace fb::rsx;
namespace nv04 = fb::nv04;
namespace nv40 = fb::nv40;
namespace P = gpu::pipe;
namespace S = gpu::shader;

uint32_t g_checks = 0, g_failed = 0;

void expect(const char* what, uint64_t got, uint64_t want) {
    ++g_checks;
    if (got == want) return;
    ++g_failed;
    std::printf("FAIL %s: 0x%llx, expected 0x%llx\n", what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
}

struct Sim {
    static constexpr uint32_t kVramSize = 4u << 20;
    std::vector<uint8_t> dma = std::vector<uint8_t>(4096);
    std::vector<uint8_t> rep = std::vector<uint8_t>(kReportBase + kReportBytes);
    std::vector<uint32_t> ring = std::vector<uint32_t>((1u << 20) / 4); // the XDR pool: ring, then system memory
    std::vector<uint8_t> vram = std::vector<uint8_t>(kVramSize);
    RsxDev d;
    Sim() {
        d.dma_control = dma.data();
        d.reports = rep.data(), d.reports_size = static_cast<uint32_t>(rep.size());
        d.ring_cpu = ring.data();
        d.xdr = reinterpret_cast<uint8_t*>(ring.data()), d.xdr_size = ring.size() * 4;
        d.vram = reinterpret_cast<uintptr_t>(vram.data()), d.vram_size = kVramSize;
        d.cursor_off = kVramSize - (64u << 10);
        d.fp_off = static_cast<uint32_t>(d.cursor_off - kFpArenaBytes);
        d.ring_gpu = abi::kRsxIoBase, d.ring_dw = kRingBytes / 4;
        d.base.vram_bytes = d.fp_off;
        d.base.bpp = 32;
        d.base.pixels = reinterpret_cast<volatile uint32_t*>(vram.data());
        d.put = d.cur = nv04::kPushSkips;
        gpu_idle();
    }
    uint32_t word(uint32_t i) const { return abi::be32_to_cpu(ring[i]); }
    uint32_t reg(uint32_t off) const { return rd_be32(dma.data(), off); }
    void gpu_idle() { wr_be32(dma.data(), kFifoGet, reg(kFifoPut) ? reg(kFifoPut) : d.ring_gpu + d.put * 4); }
};

// Simulated RSX backed by nv40model::Model for end-to-end 3D and 2D-fill pixel verification
struct ModelSim {
    static constexpr uint32_t kVramSize = 4u << 20;
    static constexpr uint32_t kGartBase = 0x10000;
    static constexpr uint32_t kXdrBytes = 1u << 20;
    std::vector<uint8_t> dma = std::vector<uint8_t>(4096);
    std::vector<uint8_t> rep = std::vector<uint8_t>(kReportBase + kReportBytes);
    nv40model::Model m;
    RsxDev d;
    uint32_t ran = nv04::kPushSkips;

    static nv40model::Config make_cfg() {
        nv40model::Config c;
        c.curie = true, c.gpu_be = true, c.vertex_fetch_be = true;
        c.psize_params = true, c.stipple_rsx = true, c.depth_alias_faults = true;
        c.identity_remap = true, c.x16_unsigned = true, c.depth_bounds = true;
        c.obj_3d = kHandle3d, c.dma_vram = kHandleDmaVram, c.dma_gart = kHandleDmaXdr;
        c.dma_sem = kHandleDmaSem, c.dma_query = kHandleDmaReport;
        c.query_base = 0, c.query_bytes = 0; // query reports checked separately in reports area
        c.push_base = kGartBase, c.push_off = kGartBase, c.push_in_gart = true;
        return c;
    }

    ModelSim() : m(make_cfg()) {
        m.vram.assign(kVramSize, 0);
        m.gart.assign(kGartBase + kXdrBytes, 0);
        m.sem.assign(0x1000, 0);
        d.dma_control = dma.data();
        d.reports = rep.data(), d.reports_size = static_cast<uint32_t>(rep.size());
        d.xdr = m.gart.data() + kGartBase, d.xdr_size = kXdrBytes;
        d.ring_cpu = reinterpret_cast<uint32_t*>(d.xdr);
        d.vram = reinterpret_cast<uintptr_t>(m.vram.data()), d.vram_size = kVramSize;
        d.cursor_off = kVramSize - (64u << 10);
        d.fp_off = static_cast<uint32_t>(d.cursor_off - kFpArenaBytes);
        d.ring_gpu = kGartBase, d.ring_dw = kRingBytes / 4;
        d.base.vram_bytes = d.fp_off;
        d.base.bpp = 32;
        d.base.pixels = reinterpret_cast<volatile uint32_t*>(m.vram.data());
        d.put = d.cur = nv04::kPushSkips;
        wr_be32(dma.data(), kFifoGet, d.ring_gpu + d.put * 4);
        d.base.hw_wait_idle = [](fb::FbDev* self) {
            auto* r = reinterpret_cast<RsxDev*>(self);
            nv04::push_kick(r);
            wr_be32(r->dma_control, kFifoGet, r->ring_gpu + r->put * 4);
        };
        attach_3d(d);
        (void)sys_init(d);
        d.base.sys_limit = d.base.sys_reach;
    }

    bool exec() {
        nv04::push_kick(&d);
        const bool ok = m.run(ran, d.put, d.ring_dw);
        if (!ok) std::printf("MODEL ERR: %s\n", m.err.c_str());
        ran = d.put;
        wr_be32(dma.data(), kFifoGet, d.ring_gpu + d.put * 4);
        return ok;
    }

    uint32_t px32(uint32_t off) const { return m.rd32(m.vram, off, true); }
    uint16_t px16(uint32_t off) const { return static_cast<uint16_t>(m.vram[off] << 8 | m.vram[off + 1]); }
    uint8_t px8(uint32_t off) const { return m.vram[off]; }
};

void test_push() {
    Sim s;
    expect("jump target is the ring's IO address", nv04::ring_start(&s.d), abi::kRsxIoBase);
    nv04::push1(&s.d, kSubcSw, nv04::kMthdObject, kHandleSwDriver);
    expect("header big-endian", s.word(8), nv04::push_hdr(0, 0, 1));
    expect("data", s.word(9), kHandleSwDriver);
    expect("no PUT before the kick", s.reg(kFifoPut), 0);
    nv04::push_kick(&s.d);
    expect("PUT is an IO address", s.reg(kFifoPut), abi::kRsxIoBase + 10 * 4);
    s.gpu_idle();
    expect("GET in ring words", ring_get(&s.d), 10);
    wr_be32(s.dma.data(), kFifoGet, 0x01000000); // inside a CALLed buffer
    expect("GET outside the ring keeps the last", ring_get(&s.d), 10);
}

void test_wrap() {
    Sim s;
    const uint32_t end = s.d.ring_dw - 1;
    s.d.cur = s.d.put = end - 2;
    wr_be32(s.dma.data(), kFifoPut, s.d.ring_gpu + s.d.put * 4);
    s.gpu_idle();
    const uint32_t v[4] = {1, 2, 3, 4};
    nv04::push(&s.d, kSubcXfer, kM2mfOffsetIn, v, 4);
    expect("jump back to the ring start", s.word(end - 2), nv04::kPushJump | abi::kRsxIoBase);
    expect("PUT at the skip words", s.reg(kFifoPut), abi::kRsxIoBase + nv04::kPushSkips * 4);
    expect("method after the skips", s.word(nv04::kPushSkips), nv04::push_hdr(kSubcXfer, kM2mfOffsetIn, 4));
    expect("not dead", s.d.dead, 0);
}

void test_fence() {
    expect("sem_swap swaps bytes 0 and 2", sem_swap(0x12345678u), 0x12785634u);
    expect("sem_swap involution", sem_swap(sem_swap(0xdeadbeefu)), 0xdeadbeefu);

    Sim s;
    const uint32_t start = s.d.cur;
    const uint32_t seq = fence_emit(s.d);
    expect("first fence", seq, 1);
    expect("3D started by fence", s.d.p3d.started, 1);
    expect("notifier armed", rd_be32(notifier(s.d, 1), 12), ~0u);

    // Check pushbuf contains 3D object bind, DMA setup, 3D semaphore release and NV406E reference
    bool saw_obj3d = false, saw_dma = false, saw_sem_off = false, saw_sem_rel = false, saw_ref = false;
    for (uint32_t i = start; i < s.d.cur; ++i) {
        if (s.word(i) == nv04::push_hdr(nv04::kSc3d, nv04::kMthdObject, 1) && s.word(i + 1) == kHandle3d) saw_obj3d = true;
        if (s.word(i) == nv04::push_hdr(nv04::kSc3d, nv40::kDmaNotify, 13))
            saw_dma = s.word(i + 2) == kHandleDmaVram && s.word(i + 3) == kHandleDmaXdr &&
                      s.word(i + 10) == kHandleDmaSem && s.word(i + 11) == kHandleDmaReport;
        if (s.word(i) == nv04::push_hdr(nv04::kSc3d, nv40::kSemOffset, 1) && s.word(i + 1) == kSemFenceOff) saw_sem_off = true;
        if (s.word(i) == nv04::push_hdr(nv04::kSc3d, nv40::kSemRelease, 1) && s.word(i + 1) == seq) saw_sem_rel = true;
        if (s.word(i) == nv04::push_hdr(kSubcSw, kMthdReference, 1) && s.word(i + 1) == seq) saw_ref = true;
    }
    expect("fence binds 3D handle 0x31337000", saw_obj3d, 1);
    expect("fence binds VRAM/XDR/SEM/REPORT DMAs", saw_dma, 1);
    expect("fence sets 3D semaphore offset 0xff0", saw_sem_off, 1);
    expect("fence emits 3D back-end semaphore release", saw_sem_rel, 1);
    expect("fence emits NV406E reference", saw_ref, 1);

    // Must wait for REF, 3D semaphore (byte 0/2 swapped), AND M2MF notifier
    expect("not passed before REF", fence_passed(s.d, seq), 0);
    wr_be32(s.dma.data(), kFifoRef, seq);
    expect("not passed before 3D semaphore", fence_passed(s.d, seq), 0);
    wr_be32(s.rep.data(), kSemFenceOff, sem_swap(seq));
    expect("not passed before M2MF notifier", fence_passed(s.d, seq), 0);
    wr_be32(notifier(s.d, 1), 12, 0);
    expect("passed once REF + 3D sem + M2MF notify done", fence_passed(s.d, seq), 1);
    expect("done recorded", s.d.fence_done, seq);
    wr_be32(notifier(s.d, 1), 12, ~0u);
    expect("an older token stays passed", fence_passed(s.d, seq), 1);

    // Byte 0/2 swap matters: unswapped multi-byte value does not pass
    s.gpu_idle();
    const uint32_t seq2 = 0x00010203u;
    s.d.fence_seq = s.d.fence_done = seq2 - 1;
    wr_be32(s.dma.data(), kFifoRef, seq2 - 1);
    wr_be32(s.rep.data(), kSemFenceOff, sem_swap(seq2 - 1));
    for (uint32_t i = 0; i < kNotifyCount; ++i) s.d.notify_seq[i] = 0;
    const uint32_t emitted = fence_emit(s.d);
    expect("multi-byte seq", emitted, seq2);
    wr_be32(s.dma.data(), kFifoRef, seq2);
    wr_be32(notifier(s.d, seq2 % kNotifyCount), 12, 0);
    wr_be32(s.rep.data(), kSemFenceOff, sem_swap(seq2));
    expect("multi-byte swapped semaphore passes", fence_passed(s.d, seq2), 1);

    // The 32-bit counter wraps: tokens compare by signed distance across REF and 3D semaphore
    Sim w;
    w.d.fence_seq = w.d.fence_done = 0xfffffffe;
    wr_be32(w.dma.data(), kFifoRef, 0xfffffffe);
    wr_be32(w.rep.data(), kSemFenceOff, sem_swap(0xfffffffe));
    const uint32_t a = fence_emit(w.d);
    w.gpu_idle();
    const uint32_t b = fence_emit(w.d);
    expect("wrapped token", b, 0);
    wr_be32(w.dma.data(), kFifoRef, 0);
    wr_be32(w.rep.data(), kSemFenceOff, sem_swap(0));
    wr_be32(notifier(w.d, a % kNotifyCount), 12, 0), wr_be32(notifier(w.d, b % kNotifyCount), 12, 0);
    expect("wrapped passed", fence_passed(w.d, b), 1);
    expect("before the wrap passed", fence_passed(w.d, a), 1);
}

void test_copy() {
    Sim s;
    s.d.vram_size = 64u << 20;
    s.d.base.vram_bytes = 64u << 20;
    const fb::Area src{0, 4096, 0, 0}, dst{32u << 20, 4096, 0, 0};
    expect("copy", m2mf_copy(s.d, dst, src, 1024, 3000, 4), 1);
    expect("copy marks engine busy", s.d.p3d.busy, 1);
    uint32_t methods = 0;
    for (uint32_t i = nv04::kPushSkips; i < s.d.cur; ++i)
        if (s.word(i) == nv04::push_hdr(kSubcXfer, kM2mfOffsetIn, 8)) {
            ++methods;
            expect("line length", s.word(i + 5), 4096);
            expect("format", s.word(i + 7), 0x101);
        }
    expect("3000 lines in two parts", methods, 2);
    expect("overlap refused", m2mf_copy(s.d, fb::Area{4096, 4096, 0, 0}, src, 16, 16, 4), 0);
    expect("pitch refused", m2mf_copy(s.d, fb::Area{1u << 20, 0x8000, 0, 0}, src, 16, 16, 4), 0);
    expect("line past pitch refused", m2mf_copy(s.d, dst, fb::Area{0, 64, 0, 0}, 32, 2, 4), 0);
    expect("past memory refused", m2mf_copy(s.d, fb::Area{(64u << 20) - 4096, 4096, 0, 0}, src, 1024, 2, 4), 0);
}

void test_fill() {
    ModelSim ms;
    // 4-byte ARGB8888 fill with non-zero x, y and unaligned offset (64 + 8 -> x + 2)
    expect("fill 32bpp", fill_area(ms.d, fb::Area{0, 256, 4, 3}, 8, 5, 4, 0x12345678u), 1);
    expect("exec fill 32bpp", ms.exec(), 1);
    expect("inside 32bpp pixel (4,3)", ms.px32(3 * 256 + 4 * 4), 0x12345678u);
    expect("inside 32bpp pixel (11,7)", ms.px32(7 * 256 + 11 * 4), 0x12345678u);
    expect("outside 32bpp left (3,3)", ms.px32(3 * 256 + 3 * 4), 0u);
    expect("outside 32bpp right (12,3)", ms.px32(3 * 256 + 12 * 4), 0u);
    expect("outside 32bpp top (4,2)", ms.px32(2 * 256 + 4 * 4), 0u);
    expect("outside 32bpp bottom (4,8)", ms.px32(8 * 256 + 4 * 4), 0u);

    // Unaligned offset (off = 64 + 8 -> 2 pixels into row 0 at 64)
    expect("fill unaligned off", fill_area(ms.d, fb::Area{0x10000 + 8, 256, 1, 0}, 3, 2, 4, 0xaabbccddu), 1);
    expect("exec unaligned", ms.exec(), 1);
    expect("unaligned pixel (0,0) -> byte +12", ms.px32(0x10000 + 12), 0xaabbccddu);
    expect("unaligned pixel before -> untouched", ms.px32(0x10000 + 8), 0u);

    // 2-byte R5G6B5 fill
    expect("fill 16bpp", fill_area(ms.d, fb::Area{0x20000, 128, 2, 1}, 6, 4, 2, 0xf81fu), 1);
    expect("exec fill 16bpp", ms.exec(), 1);
    expect("inside 16bpp pixel", ms.px16(0x20000 + 1 * 128 + 2 * 2), 0xf81fu);
    expect("outside 16bpp pixel", ms.px16(0x20000 + 1 * 128 + 1 * 2), 0u);

    // 1-byte B8 fill
    expect("fill 8bpp", fill_area(ms.d, fb::Area{0x30000, 64, 5, 2}, 10, 3, 1, 0x9cu), 1);
    expect("exec fill 8bpp", ms.exec(), 1);
    expect("inside 8bpp pixel", ms.px8(0x30000 + 2 * 64 + 5), 0x9cu);
    expect("outside 8bpp pixel", ms.px8(0x30000 + 2 * 64 + 4), 0u);

    // Tall fill > 4096 rows (chunked into 2 CLEAR_BUFFERS: 4096 + 40)
    const uint64_t clears_before = ms.m.clears;
    expect("tall fill 4136 rows", fill_area(ms.d, fb::Area{0x40000, 64, 0, 0}, 16, 4136, 4, 0x55aa33ccu), 1);
    expect("exec tall fill", ms.exec(), 1);
    expect("tall fill emitted 2 clears", ms.m.clears - clears_before, 2);
    expect("tall fill first row", ms.px32(0x40000), 0x55aa33ccu);
    expect("tall fill last row", ms.px32(0x40000 + 4135 * 64 + 15 * 4), 0x55aa33ccu);
    expect("fill counter", ms.d.fills, 5);

    // Refusals
    expect("fill 3bpp refused", fill_area(ms.d, fb::Area{0, 256, 0, 0}, 4, 4, 3, 0), 0);
    expect("fill unaligned pitch refused", fill_area(ms.d, fb::Area{0, 100, 0, 0}, 4, 4, 4, 0), 0);
    expect("fill past pitch refused", fill_area(ms.d, fb::Area{0, 64, 10, 0}, 8, 2, 4, 0), 0);
    expect("fill past vram_usable refused", fill_area(ms.d, fb::Area{ms.d.fp_off, 64, 0, 0}, 4, 4, 4, 0), 0);
    expect("fill in XDR refused", fill_area(ms.d, fb::Area{ms.d.sys_base + kRingBytes, 64, 0, 0}, 4, 4, 4, 0), 0);
}

void test_3d_attach_and_caps() {
    Sim s;
    attach_3d(s.d);
    const fb::FbDev& b = s.d.base;
    expect("pipe_caps wired", b.pipe_caps != nullptr, 1);
    expect("pipe_fmt_caps wired", b.pipe_fmt_caps != nullptr, 1);
    expect("pipe_shader_create wired", b.pipe_shader_create != nullptr, 1);
    expect("pipe_shader_destroy wired", b.pipe_shader_destroy != nullptr, 1);
    expect("pipe_draw wired", b.pipe_draw != nullptr, 1);
    expect("pipe_clear wired", b.pipe_clear != nullptr, 1);
    expect("pipe_blit wired", b.pipe_blit != nullptr, 1);
    expect("pipe_blit_region wired", b.pipe_blit_region != nullptr, 1);
    expect("pipe_tex_write wired", b.pipe_tex_write != nullptr, 1);
    expect("pipe_query_create wired", b.pipe_query_create != nullptr, 1);

    abi::PipeCaps caps{};
    b.pipe_caps(&s.d.base, caps);
    expect("SM3 level (NV40/Curie)", caps.level, static_cast<uint32_t>(abi::PipeLevel::kSm3));
    expect("HW + VertexHW + NPOT + Float",
           (caps.features & (abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatNpot | abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat)) ==
               (abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatNpot | abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat),
           1);
    expect("4 MRT targets", caps.max_targets, 4);
    expect("16 FS texture units", caps.max_fs_units, 16);
    expect("depth bounds + mirror clamp",
           (caps.features2 & (abi::kPipeFeat2DepthBounds | abi::kPipeFeat2MirrorClamp)) ==
               (abi::kPipeFeat2DepthBounds | abi::kPipeFeat2MirrorClamp),
           1);
    expect("32-bit occlusion query counter", caps.samples_bits, 32);

    // RSX-specific format capabilities
    const uint32_t bgra = b.pipe_fmt_caps(&s.d.base, abi::PipeFmt::kB8G8R8A8Unorm);
    expect("BGRA8 render+blend+filter+msaa",
           (bgra & (abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter | abi::kFmtCapMultisample)) ==
               (abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter | abi::kFmtCapMultisample),
           1);
    const uint32_t r8 = b.pipe_fmt_caps(&s.d.base, abi::PipeFmt::kR8Unorm);
    expect("R8 renderable via B8 on RSX", (r8 & abi::kFmtCapRender) != 0, 1);
    const uint32_t rg8 = b.pipe_fmt_caps(&s.d.base, abi::PipeFmt::kR8G8Unorm);
    expect("RG8 renderable via G8B8 on RSX", (rg8 & abi::kFmtCapRender) != 0, 1);
    const uint32_t fp32 = b.pipe_fmt_caps(&s.d.base, abi::PipeFmt::kR32G32B32A32Float);
    expect("RGBA32F renderable, no blend", (fp32 & (abi::kFmtCapRender | abi::kFmtCapBlend)) == abi::kFmtCapRender, 1);
    const uint32_t r16s = b.pipe_fmt_caps(&s.d.base, abi::PipeFmt::kR16Snorm);
    expect("R16_SNORM not filtered (RSX X16 unsigned)", (r16s & abi::kFmtCapFilter) == 0, 1);
}

void make_pass_vs(S::Module& m) {
    m.stage = S::Stage::kVertex;
    const uint32_t pos = m.input(S::Sem::kGeneric, 0);
    const uint32_t col = m.input(S::Sem::kGeneric, 1);
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kPosition)), S::isrc(pos));
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kColor, 0)), S::isrc(col));
}

void make_color_fs(S::Module& m) {
    m.stage = S::Stage::kFragment;
    const uint32_t col = m.input(S::Sem::kColor, 0);
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kColor, 0)), S::isrc(col));
}

void make_tex_vs(S::Module& m) {
    m.stage = S::Stage::kVertex;
    const uint32_t pos = m.input(S::Sem::kGeneric, 0);
    const uint32_t tc = m.input(S::Sem::kGeneric, 1);
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kPosition)), S::isrc(pos));
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kGeneric, 0)), S::isrc(tc));
}

void make_tex_fs(S::Module& m) {
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0);
    m.sampler(0, S::TexTarget::k2D);
    S::Inst& tex = m.emit(S::Op::kTex, S::odst(m.output(S::Sem::kColor, 0)), S::isrc(tc));
    tex.unit = 0, tex.target = S::TexTarget::k2D;
}

void store_be_floats(volatile uint8_t* dst, const float* f, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        uint32_t u = 0;
        std::memcpy(&u, &f[i], 4);
        wr_be32(dst, static_cast<uint32_t>(i * 4), u);
    }
}

void test_3d_draw_clear_blit_tex_gart() {
    ModelSim ms;
    fb::FbDev& b = ms.d.base;

    // 1. Compile NV40 VS + FS
    S::Module vs_ir, fs_ir, tvs_ir, tfs_ir;
    make_pass_vs(vs_ir), make_color_fs(fs_ir), make_tex_vs(tvs_ir), make_tex_fs(tfs_ir);
    P::Shader* vs = b.pipe_shader_create(&b, vs_ir);
    P::Shader* fs = b.pipe_shader_create(&b, fs_ir);
    P::Shader* tvs = b.pipe_shader_create(&b, tvs_ir);
    P::Shader* tfs = b.pipe_shader_create(&b, tfs_ir);
    expect("VS compiled", vs != nullptr, 1);
    expect("FS compiled", fs != nullptr, 1);
    expect("tex VS compiled", tvs != nullptr, 1);
    expect("tex FS compiled", tfs != nullptr, 1);

    // 2. Clear a 32x32 BGRA8888 target to blue (0, 0, 1, 1) -> 0xff0000ff
    const uint32_t rt_off = 0x10000, rt_pitch = 128; // 32 * 4 = 128 (multiple of 64)
    P::State st;
    st.color[0].mem = {rt_off, rt_pitch * 32u};
    st.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    st.color[0].width = 32, st.color[0].height = 32, st.color[0].pitch = rt_pitch;
    st.ncolor = 1;
    P::Clear cl;
    cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    cl.color[0] = 0.0f, cl.color[1] = 0.0f, cl.color[2] = 1.0f, cl.color[3] = 1.0f;
    expect("pipe_clear", b.pipe_clear(&b, st, cl), 1);
    expect("exec clear", ms.exec(), 1);
    expect("cleared pixel blue", ms.px32(rt_off + 16 * rt_pitch + 16 * 4), 0xff0000ffu);

    // 3. Draw a red quad covering the right half (x in [0, 1] NDC -> pixels [16, 32)) from a VRAM vertex buffer
    const uint32_t vb_off = 0x20000;
    const float quad_vtx[4 * 8] = {
        0.0f, -1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f,
        1.0f, -1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f,
        1.0f,  1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f,
        0.0f,  1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f,
    };
    store_be_floats(vram_cpu(&ms.d, vb_off), quad_vtx, 32);
    st.vs = vs, st.fs = fs, st.vs_ir = &vs_ir, st.fs_ir = &fs_ir;
    st.vp = {0.0f, 0.0f, 32.0f, 32.0f, 0.0f, 1.0f};
    st.rs.cull = abi::PipeCull::kNone;
    st.vb[0].mem = {vb_off, sizeof(quad_vtx)}, st.vb[0].stride = 32;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    st.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    st.nattrib = 2;
    P::Draw dr;
    dr.prim = abi::PipePrim::kQuads, dr.count = 4;
    expect("pipe_draw_supported", b.pipe_draw_supported(&b, st, dr), 1);
    expect("pipe_draw VRAM", b.pipe_draw(&b, st, dr), 1);
    expect("exec draw VRAM", ms.exec(), 1);
    expect("left half stays blue", ms.px32(rt_off + 16 * rt_pitch + 8 * 4), 0xff0000ffu);
    expect("right half drawn red", ms.px32(rt_off + 16 * rt_pitch + 24 * 4), 0xffff0000u);

    // 4. Blit the 32x32 target to another VRAM surface
    const uint32_t rt2_off = 0x30000;
    P::Surface dst_s = st.color[0];
    dst_s.mem = {rt2_off, rt_pitch * 32u};
    const P::Rect full{0, 0, 32, 32};
    expect("pipe_blit", b.pipe_blit(&b, dst_s, full, st.color[0], full, abi::PipeFilter::kNearest, false, false), 1);
    expect("exec blit", ms.exec(), 1);
    expect("blitted left blue", ms.px32(rt2_off + 16 * rt_pitch + 8 * 4), 0xff0000ffu);
    expect("blitted right red", ms.px32(rt2_off + 16 * rt_pitch + 24 * 4), 0xffff0000u);

    // 5. Texture upload/read + draw with texture, VB, and IB ALL in XDR system memory (DMA1)
    uint64_t gart_tex_off = 0, gart_vb_off = 0, gart_ib_off = 0;
    uint8_t* gart_tex_cpu = nullptr;
    uint8_t* gart_vb_cpu = nullptr;
    uint8_t* gart_ib_cpu = nullptr;
    expect("sys_take tex", sys_take(ms.d, 4096, gart_tex_off, gart_tex_cpu), 1);
    expect("sys_take vb", sys_take(ms.d, 4096, gart_vb_off, gart_vb_cpu), 1);
    expect("sys_take ib", sys_take(ms.d, 4096, gart_ib_off, gart_ib_cpu), 1);

    P::Texture tex;
    tex.fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    tex.target = abi::PipeTexTarget::k2D;
    tex.width = 4, tex.height = 4, tex.levels = 1, tex.driver_layout = true;
    const uint64_t tsz = b.pipe_tex_size(&b, tex);
    expect("swizzled 4x4 tex size", tsz, 64);
    tex.mem = {gart_tex_off, tsz};
    uint32_t green_bgra[16];
    for (uint32_t& px : green_bgra) px = 0xff00ff00u; // opaque green in host-order BGRA8888
    expect("pipe_tex_write XDR", b.pipe_tex_write(&b, tex, 0, 0, 0, 0, 4, 4, green_bgra), 1);
    uint32_t readback[16]{};
    expect("pipe_tex_read XDR", b.pipe_tex_read(&b, tex, 0, 0, 0, 0, 4, 4, readback), 1);
    expect("tex readback matches", readback[7], 0xff00ff00u);

    const float tquad[4 * 8] = {
        -1.0f, -1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f,
         1.0f, -1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f,
         1.0f,  1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f,
        -1.0f,  1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f,
    };
    store_be_floats(gart_vb_cpu, tquad, 32);
    const uint16_t idx[6] = {0, 1, 2, 0, 2, 3};
    for (int i = 0; i < 6; ++i) gart_ib_cpu[2 * i] = static_cast<uint8_t>(idx[i] >> 8), gart_ib_cpu[2 * i + 1] = static_cast<uint8_t>(idx[i]);

    P::State tst;
    tst.color[0] = dst_s, tst.ncolor = 1;
    tst.vs = tvs, tst.fs = tfs, tst.vs_ir = &tvs_ir, tst.fs_ir = &tfs_ir;
    tst.vp = {0.0f, 0.0f, 32.0f, 32.0f, 0.0f, 1.0f};
    tst.rs.cull = abi::PipeCull::kNone;
    tst.tex[1][0].tex = tex;
    tst.tex[1][0].samp.min = tst.tex[1][0].samp.mag = abi::PipeFilter::kNearest;
    tst.tex[1][0].samp.mip = abi::PipeMipFilter::kNone;
    tst.vb[0].mem = {gart_vb_off, sizeof(tquad)}, tst.vb[0].stride = 32;
    tst.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    tst.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    tst.nattrib = 2;
    tst.ib.mem = {gart_ib_off, sizeof(idx)}, tst.ib.index_bytes = 2;
    P::Draw idr;
    idr.prim = abi::PipePrim::kTriangles, idr.indexed = true, idr.count = 6;
    expect("indexed XDR draw supported", b.pipe_draw_supported(&b, tst, idr), 1);
    expect("indexed XDR draw", b.pipe_draw(&b, tst, idr), 1);
    expect("exec indexed XDR draw", ms.exec(), 1);
    expect("XDR texture rendered green", ms.px32(rt2_off + 16 * rt_pitch + 16 * 4), 0xff00ff00u);
    expect("TEX_FORMAT used DMA1", ms.m.state(nv40::kTexOffset + 4) & 3u, nv40::kTexDma1);
    expect("VTX_BUF used DMA1", (ms.m.state(nv40::kVtxBuf) & nv40::kVtxBufDma1) != 0, 1);
    expect("IDX_FMT used DMA1", (ms.m.state(nv40::kIdxBufFormat) & nv40::kIdxDma1) != 0, 1);

    // 6. Render target in XDR system memory is refused cleanly
    P::State bad_rt = tst;
    bad_rt.color[0].mem = {gart_tex_off, 4096};
    expect("XDR render target refused", b.pipe_draw_supported(&b, bad_rt, idr), 0);

    // 7. RSX R8 (kRtB8) & RG8 (kRtG8B8) targets: FP remaps R->B / RG->GB, clear packs B8 / G8B8
    const uint32_t r8_off = 0x50000;
    P::State r8st;
    r8st.color[0].mem = {r8_off, 64 * 16u};
    r8st.color[0].fmt = abi::PipeFmt::kR8Unorm;
    r8st.color[0].width = 16, r8st.color[0].height = 16, r8st.color[0].pitch = 64;
    r8st.ncolor = 1;
    P::Clear r8cl;
    r8cl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    r8cl.color[0] = 0.25f; // ~64
    expect("pipe_clear R8 (B8)", b.pipe_clear(&b, r8st, r8cl), 1);
    r8st.vs = vs, r8st.fs = fs, r8st.vs_ir = &vs_ir, r8st.fs_ir = &fs_ir;
    r8st.vp = {0.0f, 0.0f, 16.0f, 16.0f, 0.0f, 1.0f};
    r8st.rs.cull = abi::PipeCull::kNone;
    r8st.vb[0].mem = {vb_off, sizeof(quad_vtx)}, r8st.vb[0].stride = 32; // right half red=1.0
    r8st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    r8st.attrib[1] = {1, 0, abi::PipeFmt::kR32G32B32A32Float, 16};
    r8st.nattrib = 2;
    expect("pipe_draw R8 (B8)", b.pipe_draw(&b, r8st, dr), 1);
    expect("exec R8 clear+draw", ms.exec(), 1);
    expect("R8 cleared left pixel ~0x40", ms.px8(r8_off + 8 * 64 + 2), 0x40u);
    expect("R8 drawn right pixel 0xff", ms.px8(r8_off + 8 * 64 + 12), 0xffu);

    // 8. RSX FP16 float target clear (drawn quad, since RSX CLEAR_SURFACE rejects float)
    const uint32_t fp16_off = 0x60000;
    P::State fpst;
    fpst.color[0].mem = {fp16_off, 128 * 16u}; // 16 * 8 = 128 bytes/row
    fpst.color[0].fmt = abi::PipeFmt::kR16G16B16A16Float;
    fpst.color[0].width = 16, fpst.color[0].height = 16, fpst.color[0].pitch = 128;
    fpst.ncolor = 1;
    P::Clear fpcl;
    fpcl.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    fpcl.color[0] = 1.0f, fpcl.color[1] = 0.5f, fpcl.color[2] = 0.0f, fpcl.color[3] = 1.0f;
    const uint64_t draws_before_fp16 = ms.m.draws;
    expect("pipe_clear RGBA16F via draw", b.pipe_clear(&b, fpst, fpcl), 1);
    expect("exec RGBA16F clear", ms.exec(), 1);
    expect("RGBA16F clear ran as 3D draw", ms.m.draws > draws_before_fp16, 1);
    // Half-float 1.0 = 0x3c00, 0.5 = 0x3800, 0.0 = 0x0000 (big-endian 16-bit elements: R, G, B, A)
    expect("RGBA16F R=1.0", ms.px16(fp16_off + 8 * 128 + 8 * 8 + 0), 0x3c00u);
    expect("RGBA16F G=0.5", ms.px16(fp16_off + 8 * 128 + 8 * 8 + 2), 0x3800u);
    expect("RGBA16F B=0.0", ms.px16(fp16_off + 8 * 128 + 8 * 8 + 4), 0x0000u);
    expect("RGBA16F A=1.0", ms.px16(fp16_off + 8 * 128 + 8 * 8 + 6), 0x3c00u);

    // 9. Z24S8 depth clear + depth test (kLess) draw
    const uint32_t zs_off = 0x70000;
    const uint64_t zs_bytes = b.pipe_zs_size(&b, abi::PipeFmt::kZ24UnormS8Uint, 32, 32, 128);
    expect("zs_size includes layout record", zs_bytes, 128u * 32u + nv40::kZsRecordBytes);
    P::State zst = st;
    zst.zs.mem = {zs_off, zs_bytes};
    zst.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint;
    zst.zs.width = 32, zst.zs.height = 32, zst.zs.pitch = 128, zst.zs.driver_zs = true;
    P::Clear zcl;
    zcl.mask = abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil | abi::kPipeClearNoMasks;
    zcl.color[0] = 0.0f, zcl.color[1] = 0.0f, zcl.color[2] = 0.0f, zcl.color[3] = 1.0f;
    zcl.depth = 0.25f, zcl.stencil = 0x5a;
    expect("pipe_clear color+Z24S8", b.pipe_clear(&b, zst, zcl), 1);
    // Draw at z=0 NDC -> window depth 0.5 > cleared 0.25: must be rejected by depth test kLess
    zst.ds.depth_test = true, zst.ds.depth_write = true, zst.ds.depth_func = abi::PipeCompare::kLess;
    expect("pipe_draw depth-rejected", b.pipe_draw(&b, zst, dr), 1);
    expect("exec depth clear+rejected draw", ms.exec(), 1);
    expect("depth-rejected pixel stays black", ms.px32(rt_off + 16 * rt_pitch + 24 * 4), 0xff000000u);
    expect("stencil byte cleared to 0x5a", ms.px32(zs_off + 16 * 128 + 24 * 4) & 0xffu, 0x5au);

    // 10. RSX 2-MRT broadcast (no_rt_broadcast = true -> FP copies color 0 to both targets)
    S::Module mrt_fs_ir;
    make_color_fs(mrt_fs_ir);
    mrt_fs_ir.color0_all = true;
    P::Shader* mrt_fs = b.pipe_shader_create(&b, mrt_fs_ir);
    expect("MRT broadcast FS compiled", mrt_fs != nullptr, 1);
    const uint32_t mrt0_off = 0x80000, mrt1_off = 0x90000;
    P::State mst = st;
    mst.fs = mrt_fs, mst.fs_ir = &mrt_fs_ir;
    mst.color[0].mem = {mrt0_off, rt_pitch * 32u};
    mst.color[1] = mst.color[0], mst.color[1].mem = {mrt1_off, rt_pitch * 32u};
    mst.ncolor = 2;
    expect("pipe_draw 2-MRT broadcast", b.pipe_draw(&b, mst, dr), 1);
    expect("exec 2-MRT broadcast", ms.exec(), 1);
    expect("MRT target 0 drawn red", ms.px32(mrt0_off + 16 * rt_pitch + 24 * 4), 0xffff0000u);
    expect("MRT target 1 also drawn red (FP copy)", ms.px32(mrt1_off + 16 * rt_pitch + 24 * 4), 0xffff0000u);

    // 11. Simulate channel error reset -> pipe_reset -> subsequent 3D draw re-initializes 3D cleanly
    pipe_reset(ms.d);
    expect("3D marked unstarted after reset", ms.d.p3d.started, 0);
    P::Clear cl2;
    cl2.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    cl2.color[0] = 0.0f, cl2.color[1] = 1.0f, cl2.color[2] = 1.0f, cl2.color[3] = 1.0f; // cyan
    expect("pipe_clear after reset", b.pipe_clear(&b, st, cl2), 1);
    expect("3D restarted automatically", ms.d.p3d.started, 1);
    expect("exec clear after reset", ms.exec(), 1);
    expect("cyan pixel after reset", ms.px32(rt_off + 16 * rt_pitch + 16 * 4), 0xff00ffffu);

    b.pipe_shader_destroy(&b, mrt_fs);
    sys_give(ms.d, gart_tex_off);
    sys_give(ms.d, gart_vb_off);
    sys_give(ms.d, gart_ib_off);
    b.pipe_shader_destroy(&b, vs);
    b.pipe_shader_destroy(&b, fs);
    b.pipe_shader_destroy(&b, tvs);
    b.pipe_shader_destroy(&b, tfs);
}

void test_3d_queries_and_gart_io() {
    Sim s;
    attach_3d(s.d);
    expect("sys_init", sys_init(s.d), 1);
    s.d.base.sys_limit = s.d.base.sys_reach;
    fb::FbDev& b = s.d.base;

    // Occlusion query uses reports area (DMA 0x66626660, CPU offset kReportBase = 0x1400)
    P::Query* q = b.pipe_query_create(&b, abi::PipeQueryType::kSamplesPassed, 0);
    expect("query created", q != nullptr, 1);
    const uint32_t start = s.d.cur;
    expect("query begin", b.pipe_query_begin(&b, q), 1);
    expect("query end", b.pipe_query_end(&b, q), 1);
    expect("query report slot 0 marked pending in reports+0x1400", rd_be32(s.rep.data(), kReportBase + 12), nv40::kQueryPending);

    bool saw_reset = false, saw_get = false;
    for (uint32_t i = start; i < s.d.cur; ++i) {
        if (s.word(i) == nv04::push_hdr(nv04::kSc3d, nv40::kQueryReset, 1) && s.word(i + 1) == 1) saw_reset = true;
        if (s.word(i) == nv04::push_hdr(nv04::kSc3d, nv40::kQueryGet, 1) && s.word(i + 1) == (1u << 24)) saw_get = true;
    }
    expect("QUERY_RESET emitted", saw_reset, 1);
    expect("QUERY_GET emitted for slot 0", saw_get, 1);

    uint64_t val = 999;
    expect("query pending before GPU writes report",
           static_cast<uint32_t>(b.pipe_query_result(&b, q, false, val)),
           static_cast<uint32_t>(fb::QueryState::kPending));

    // Simulate RSX writing 42 passing samples (big-endian) and status 0 into reports + 0x1400
    wr_be32(s.rep.data(), kReportBase + 8, 42);
    wr_be32(s.rep.data(), kReportBase + 12, 0);
    expect("query ready after report",
           static_cast<uint32_t>(b.pipe_query_result(&b, q, false, val)),
           static_cast<uint32_t>(fb::QueryState::kReady));
    expect("query value == 42", val, 42);
    b.pipe_query_destroy(&b, q);

    // Verify pipe_reset marks live queries as lost and resets 3D state
    P::Query* q2 = b.pipe_query_create(&b, abi::PipeQueryType::kSamplesPassed, 0);
    expect("query2 created", q2 != nullptr, 1);
    expect("query2 begin", b.pipe_query_begin(&b, q2), 1);
    pipe_reset(s.d);
    expect("pipe_reset clears started", s.d.p3d.started, 0);
    expect("pipe_reset clears query_open", s.d.p3d.query_open == nullptr, 1);
    expect("query2 reports kLost after reset",
           static_cast<uint32_t>(b.pipe_query_result(&b, q2, false, val)),
           static_cast<uint32_t>(fb::QueryState::kLost));
    b.pipe_query_destroy(&b, q2);

    // Verify GART IO address mapping with real kRsxIoBase (0x0d000000)
    uint64_t sys_off = 0;
    uint8_t* sys_ptr = nullptr;
    expect("sys_take for IO check", sys_take(s.d, 4096, sys_off, sys_ptr), 1);
    uint32_t io = 0;
    expect("gart_addr maps to kRsxIoBase + kRingBytes", gart_addr(&s.d, sys_off, 4096, io), 1);
    expect("gart IO address exact", io, abi::kRsxIoBase + kRingBytes);
    expect("gart_addr rejects ring region", gart_addr(&s.d, s.d.sys_base, 64, io), 0);
    expect("in_gart true for sys_off", in_gart(&s.d, sys_off), 1);
    expect("in_gart false for VRAM", in_gart(&s.d, 0x1000), 0);
    sys_give(s.d, sys_off);
}

void test_regs() {
    Sim s;
    std::vector<uint8_t> gr(0x1000), fifo(0x2000), bus(0x1000);
    s.d.regs[kRegsPgraph] = gr.data(), s.d.regs[kRegsPfifo] = fifo.data(), s.d.regs[kRegsPbus] = bus.data();
    s.d.hw_channel = 3;
    s.d.intr_en[kRegsPgraph] = 0xffffffff, s.d.intr_en[kRegsPfifo] = 0x017d1111, s.d.intr_en[kRegsPbus] = 0xfffbffef;
    regs_chan_enable(s.d);
    expect("DMA mode bit of our channel", rd_be32(fifo.data(), kPfifoDmaMode), 1u << 3);

    // Foreign channel disable clears only its bit
    wr_be32(fifo.data(), kPfifoDmaMode, (1u << 3) | (1u << 7));
    regs_chan_disable(s.d, 7);
    expect("foreign channel disabled, ours kept", rd_be32(fifo.data(), kPfifoDmaMode), 1u << 3);

    wr_be32(fifo.data(), kPfifoCache1Push0, 1), wr_be32(fifo.data(), kPfifoCache1Pull0, 1);
    expect("running FIFO needs no continue", fifo_unstall(s.d), 0);

    // A dead channel's methods left in CACHE1 are skipped, a latched IOIF error stays masked
    s.d.dead = true;
    wr_be32(fifo.data(), kPfifoCache1Push1, 5);
    wr_be32(fifo.data(), kPfifoCache1Put, 0x40), wr_be32(fifo.data(), kPfifoCache1Get, 0x10);
    wr_be32(bus.data(), kPbusIntr, 0x40);
    regs_recover(s.d);
    expect("CACHE1 GET = PUT", rd_be32(fifo.data(), kPfifoCache1Get), 0x40);
    expect("puller on", rd_be32(fifo.data(), kPfifoCache1Pull0), 1);
    expect("PGRAPH FIFO access", rd_be32(gr.data(), kPgraphFifo) & 1, 1);
    expect("PGRAPH enables", rd_be32(gr.data(), 0x013c), 0xffffffff);
    expect("PFIFO enables", rd_be32(fifo.data(), 0x0140), 0x017d1111);
    expect("PBUS enables without the stuck bit", rd_be32(bus.data(), 0x0140), 0xfffbffef & ~0x40u);

    // Our own killed channel's methods in CACHE1 are also skipped when d.dead is true
    s.d.dead = true;
    wr_be32(fifo.data(), kPfifoCache1Push1, 3);
    wr_be32(fifo.data(), kPfifoCache1Put, 0x90), wr_be32(fifo.data(), kPfifoCache1Get, 0x50);
    regs_recover(s.d);
    expect("killed own channel flushes CACHE1", rd_be32(fifo.data(), kPfifoCache1Get), 0x90);

    // Our live channel's methods stay
    s.d.dead = false;
    wr_be32(fifo.data(), kPfifoCache1Push1, 3);
    wr_be32(fifo.data(), kPfifoCache1Put, 0x80), wr_be32(fifo.data(), kPfifoCache1Get, 0x40);
    regs_recover(s.d);
    expect("live channel keeps CACHE1", rd_be32(fifo.data(), kPfifoCache1Get), 0x40);
}

void test_sys() {
    Sim s;
    s.d.vram_size = 64u << 20;
    s.d.base.vram_bytes = 64u << 20;
    expect("sys init", sys_init(s.d), 1);
    expect("sys base past local memory", s.d.sys_base, 64u << 20);
    s.d.base.sys_limit = 1u << 20;
    uint64_t a = 0, b = 0;
    uint8_t* ca = nullptr;
    uint8_t* cb = nullptr;
    s.d.xdr[kRingBytes] = 0x5a;
    expect("take", sys_take(s.d, 5000, a, ca), 1);
    expect("after the ring", a, s.d.sys_base + kRingBytes);
    expect("cpu mapping", static_cast<uint64_t>(ca - s.d.xdr), kRingBytes);
    expect("zeroed", ca[0], 0);
    expect("whole pages counted", s.d.base.sys_used, 8192);
    expect("second take", sys_take(s.d, 4096, b, cb), 1);
    expect("adjacent", b, a + 8192);
    expect("cpu lookup", static_cast<uint64_t>(sys_cpu(s.d, b + 16, 64) - s.d.xdr), kRingBytes + 8192 + 16);
    expect("no cpu for the ring", sys_cpu(s.d, s.d.sys_base, 64) == nullptr, 1);
    sys_give(s.d, a);
    expect("given back", s.d.base.sys_used, 4096);
    uint64_t c = 0;
    uint8_t* cc = nullptr;
    expect("reuse", sys_take(s.d, 8192, c, cc) && c == a, 1);
    s.d.base.sys_limit = s.d.base.sys_used;
    expect("limit", sys_take(s.d, 4096, c, cc), 0);

    // local to system memory: the M2MF writes through the XDR DMA object at the IO address
    s.d.base.sys_limit = 1u << 20;
    const uint32_t start = s.d.cur;
    expect("copy to system memory", m2mf_copy(s.d, fb::Area{b, 256, 0, 0}, fb::Area{0, 256, 0, 0}, 64, 16, 4), 1);
    bool dma_ok = false, off_ok = false;
    for (uint32_t i = start; i < s.d.cur; ++i) {
        if (s.word(i) == nv04::push_hdr(kSubcXfer, kM2mfDmaNotify, 3)) dma_ok = s.word(i + 2) == kHandleDmaVram && s.word(i + 3) == kHandleDmaXdr;
        if (s.word(i) == nv04::push_hdr(kSubcXfer, kM2mfOffsetIn, 8)) off_ok = s.word(i + 1) == 0 && s.word(i + 2) == abi::kRsxIoBase + kRingBytes + 8192;
    }
    expect("DMA objects in local, out system", dma_ok, 1);
    expect("output at the IO address", off_ok, 1);
    expect("copy into the ring refused", m2mf_copy(s.d, fb::Area{s.d.sys_base, 256, 0, 0}, fb::Area{0, 256, 0, 0}, 64, 1, 4), 0);
    expect("copy past the pool refused", m2mf_copy(s.d, fb::Area{s.d.sys_base + s.d.xdr_size - 128, 256, 0, 0}, fb::Area{0, 256, 0, 0}, 64, 1, 4), 0);
}

} // namespace

int main() {
    test_push();
    test_wrap();
    test_fence();
    test_copy();
    test_fill();
    test_3d_attach_and_caps();
    test_3d_draw_clear_blit_tex_gart();
    test_3d_queries_and_gart_io();
    test_regs();
    test_sys();
    std::printf("%s: %u checks, %u failed\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
