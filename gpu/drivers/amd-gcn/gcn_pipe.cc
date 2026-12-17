// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI) gpu::pipe programmable pipeline backend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/mem.h"
#include "core/util/sw_pipe.h"
#include "drivers/amd-gcn/gcn_internal.h"

namespace fb::gcn {

constexpr size_t kTraceOpsBytes = 65536u;

size_t gcn_settings_str(const GcnDev* d, char* buf, size_t p) {
    const struct {
        const char* key;
        bool on;
    } set[] = {{" upload_gpu=", d->upload_gpu}, {" ring_write=", d->ring_write}, {" tex_2d=", d->tex_2d},
               {" fast_clear=", d->fast_clear}, {" hiz=", d->hiz}, {" dma_clear=", d->dma_clear}, {" blit_draw=", d->blit_draw},
               {" gfx_stores=", d->gfx_stores}, {" msaa=", d->msaa_caps}, {" tess=", d->tess}};
    for (const auto& s : set) p = usr::append_str(buf, p, s.key), buf[p++] = s.on ? '1' : '0';
    return p;
}

// Keeps the newest entries: the oldest whole ones make room
void gcn_trace_op(GcnDev* d, const char* name, const uint32_t* v, uint32_t n, bool ok) {
    if (!d->dbg_trace || (d->trace_copies && name[0] != 'b' && name[0] != 't')) return;
    char b[256];
    size_t p = usr::append_str(b, 0, " op=");
    p = usr::append_str(b, p, name);
    for (uint32_t i = 0u; i < n && p < sizeof(b) - 16u; ++i) b[p++] = i ? ',' : ':', p = usr::append_uint(b, p, v[i]);
    p = usr::append_str(b, p, ok ? "/ok" : "/no");
    if (!ok && d->base.pipe_reason && p < sizeof(b) - 80u)
        b[p++] = '(', p = usr::append_str(b, p, d->base.pipe_reason), b[p++] = ')';
    gpu::Vec<char>& t = d->trace_ops;
    if (t.size() + p > kTraceOpsBytes) {
        size_t cut = t.size() + p - kTraceOpsBytes;
        while (cut < t.size() && t[cut] != ' ') ++cut;
        for (size_t i = cut; i < t.size(); ++i) t[i - cut] = t[i];
        (void)t.resize(t.size() - cut);
    }
    for (size_t i = 0; i < p; ++i) (void)t.push(b[i] == ' ' && i ? '_' : b[i]);
}

const char* img_entry(const GcnDev* d, const gpu::pipe::Image& im, GcnImgEntry& e, uint32_t& val);
bool build_img_table(GcnDev* d, const gpu::pipe::Image* imgs, const GcnPipeShader* cs, uint64_t& mc);

namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;

constexpr uint32_t kPipeMaxUnits   = kGcnTexUnits;
constexpr uint32_t kPipeMaxCbufs   = P::kMaxCbufs; // uniforms in 0, uniform blocks bound as buffers after it
constexpr uint32_t kPipeMaxTargets = P::kMaxTargets; // CB_COLOR0..7

uint32_t f32_bits(float f) {
    uint32_t u = 0u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

GcnDev* gcn_dev(FbDev* self) { return reinterpret_cast<GcnDev*>(self); }

// Declines a pipe operation with the reason gpu-srv reports (FbDev::pipe_reason)
bool no(const GcnDev* d, const char* why, uint32_t val = FbDev::kPipeNoReasonVal) {
    return pipe_decline(d->base, why, val);
}
GcnPipeShader* gcn_sh(P::Shader* s) { return reinterpret_cast<GcnPipeShader*>(s); }

void pipe_shader_destroy_hook(FbDev* self, P::Shader* s);
bool so_position(GcnDev* d, uint64_t start, uint64_t end, bool append, uint64_t& off);
bool so_appendable(const GcnDev* d, uint64_t start);
void so_forget(GcnDev* d, uint64_t start, uint64_t end);

// --- gpu::pipe shader code: the 64 KiB tail pool, then video memory from gpu-srv, least recently drawn evicted ---
uintptr_t vram_cpu(const GcnDev* d, uint64_t off) { return d->shader_va - d->shader_vram_off + off; }

bool code_alloc(GcnDev* d, GcnPipeShader* sh) {
    if (!d->pipe_heap) {
        d->pipe_heap = gpu::make<gpu::RangeHeap>();
        if (!d->pipe_heap || !d->pipe_heap->init(d->shader_vram_off + kShPipeBase, kShPipeBlocks * 256u)) {
            gpu::destroy(d->pipe_heap);
            d->pipe_heap = nullptr;
            return false;
        }
    }
    uint64_t off = d->pipe_heap->alloc(sh->code_bytes, 256u);
    sh->code_tail = off != 0;
    if (!off && (!d->base.vram_take || !d->base.vram_take(&d->base, sh->code_bytes, 256u, off))) return false;
    sh->code_off = off, sh->resident = true;
    return true;
}

// The GPU may still run the code: callers wait for idle first
void code_free(GcnDev* d, GcnPipeShader* sh) {
    if (!sh->resident) return;
    if (sh->code_tail) d->pipe_heap->release(sh->code_off, sh->code_bytes);
    else if (d->base.vram_give) d->base.vram_give(&d->base, sh->code_off, sh->code_bytes);
    sh->resident = false;
}

// Evicts the least recently drawn resident shader other than keep (tail pool ones only when tail is set)
bool code_evict(GcnDev* d, GcnPipeShader* const* keep, uint32_t nkeep, bool tail) {
    GcnPipeShader* victim = nullptr;
    for (GcnPipeShader* sh : d->pipe_shaders) {
        bool kept = false;
        for (uint32_t i = 0; i < nkeep; ++i) kept |= keep[i] == sh;
        if (sh->resident && !kept && (tail || !sh->code_tail) && (!victim || sh->last_use < victim->last_use))
            victim = sh;
    }
    if (!victim) return false;
    if (d->ring_ready) gcn_wait_idle(&d->base);
    code_free(d, victim);
    return true;
}

// Writes the code and invalidates the shader caches
void code_upload(GcnDev* d, const GcnPipeShader* sh) {
    auto* dst = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, sh->code_off));
    for (uint32_t i = 0; i < sh->code_bytes / 4u; ++i) dst[i] = abi::cpu_to_le32(sh->code[i]);
    d->sh_ic_dirty = true;
    gcn_hdp_flush(d);
    if (gcn_ring_wait_space(d, 20u)) {
        gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 1u));
        gcn_ring_emit(d, (4u << 8) | 0x0Fu); // VS_PARTIAL_FLUSH
        gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 1u));
        gcn_ring_emit(d, (4u << 8) | 0x10u); // PS_PARTIAL_FLUSH
        gcn_emit_cache_sync(d, kCoherTcActionEna | kCoherTcl1ActionEna | kCoherShIcActionEna | kCoherShKcActionEna);
        gcn_ring_commit(d);
    }
}

// Code in video memory for a draw that also uses keep
// Makes the shaders of a draw resident (null entries skipped), none evicting another
bool code_resident(GcnDev* d, GcnPipeShader* const* set, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i)
        if (set[i]) set[i]->last_use = d->draw_serial;
    for (uint32_t i = 0; i < n; ++i) {
        GcnPipeShader* sh = set[i];
        if (!sh || sh->resident) continue;
        while (!code_alloc(d, sh))
            if (!code_evict(d, set, n, true)) return false;
        code_upload(d, sh);
    }
    return true;
}

// Scratch ring for lane_bytes per invocation: WAVESIZE as Mesa's ac_compute_scratch_wavesize (1 KiB units, odd),
// WAVES as many as video memory gives up to 32 per CU of the largest GFX6-8 parts, at least Mesa's 32
constexpr uint32_t kScratchMinWaves = 32u;

// Scratch ring records as radeonsi: 32 waves per active CU, at least 32. The Kabini locks up with WAVES 1024 and
// 2048 (1023 and 1100 run): no multiple of 1024
uint32_t scratch_waves(const GcnDev* d) {
    uint32_t w = 32u * d->num_cu;
    if (w < kScratchMinWaves) w = kScratchMinWaves;
    if (!(w & 1023u)) w -= 32u;
    return w;
}
// Runs before the draw's shaders are made resident: any shader outside the tail pool may go
bool scratch_release(GcnDev* d) {
    if (!d->scratch_waves) return false;
    if (d->ring_ready) gcn_wait_idle(&d->base);
    if (d->base.vram_give) d->base.vram_give(&d->base, d->scratch_off, uint64_t{d->scratch_waves} * d->scratch_wave_bytes);
    d->scratch_waves = d->scratch_wave_bytes = 0u;
    return true;
}

bool scratch_ring(GcnDev* d, uint32_t lane_bytes) {
    const uint64_t wave = ((uint64_t{lane_bytes} * 64u + 1023u) & ~uint64_t{1023}) | (d->scratch_even ? 0u : 1024u);
    if (wave > 0x1FFFu * 1024u || !d->base.vram_take) return false;
    if (d->scratch_waves && d->scratch_wave_bytes >= wave && (!d->scratch_cap || d->scratch_waves <= d->scratch_cap)) return true;
    scratch_release(d); // WAVESIZE only changes while the ring is idle
    uint32_t waves = scratch_waves(d);
    while (waves > kScratchMinWaves && waves * wave > d->base.vram_bytes / 4u) waves /= 2u; // a quarter at most
    if (d->scratch_cap) waves = d->scratch_cap;
    for (;;) {
        uint64_t off = 0;
        if (d->base.vram_take(&d->base, waves * wave, 256u, off)) {
            d->scratch_off = off, d->scratch_waves = waves, d->scratch_wave_bytes = static_cast<uint32_t>(wave);
            return true;
        }
        if (waves > kScratchMinWaves && !d->scratch_cap) waves /= 2u;
        else if (!code_evict(d, nullptr, 0u, false)) return false;
    }
}

// gpu-srv is out of video memory: the scratch ring goes first, the geometry rings next, then evicted shaders give
// theirs back
bool query_pages_release(GcnDev* d);
void gs_rings_release(GcnDev* d);
void tess_rings_release(GcnDev* d);

bool gcn_vram_reclaim(FbDev* self) {
    GcnDev* d = gcn_dev(self);
    if (query_pages_release(d)) return true;
    if (scratch_release(d)) return true;
    if (d->esgs_bytes || d->gsvs_bytes) {
        gs_rings_release(d);
        return true;
    }
    if (d->tess_bytes) {
        tess_rings_release(d);
        return true;
    }
    return code_evict(d, nullptr, 0u, false);
}

// --- Format translation helpers ---
struct CbFmtDesc {
    uint32_t data_fmt = 0u;
    uint32_t num_type = 0u;  // CB NUMBER_TYPE: 0 UNORM, 1 SNORM, 4 UINT, 5 SINT, 6 SRGB, 7 FLOAT
    uint32_t comp_swap = 0u; // 0=STD(RGBA), 1=ALT(BGRA), 2=STD_REV(ABGR, BGR)
    uint32_t col_fmt = 4u;   // SPI_SHADER_COL_FORMAT of the export
    uint32_t bpp = 4u;
    bool     is_float = false;
    bool     valid = false;
    bool     internal = false; // raw copies of internal draws only
};
constexpr uint32_t kCbNumUnorm = 0u, kCbNumSnorm = 1u, kCbNumUint = 4u, kCbNumSint = 5u, kCbNumSrgb = 6u,
                   kCbNumFloat = 7u;

// Export format that carries every component the CB format stores and blends: 16-bit ABGR packs where the CB
// keeps at most 16 bits a component, 32-bit exports for 32-bit and 16-bit normalized components (the formats
// ac_choose_spi_color_formats chooses for blending with alpha)
uint32_t spi_col_fmt(uint32_t data_fmt, uint32_t num) {
    const bool sint = num == kCbNumSint, uint = num == kCbNumUint, norm = num == kCbNumUnorm || num == kCbNumSnorm;
    switch (data_fmt) {
        case kGcnCbFmt16: case kGcnCbFmt16_16: case kGcnCbFmt16_16_16_16:
            if (norm) return data_fmt == kGcnCbFmt16 ? kGcnSpi32Ar : kGcnSpi32Abgr;
            break;
        case kGcnCbFmt32: return kGcnSpi32Ar;
        case kGcnCbFmt32_32: case kGcnCbFmt32_32_32_32: return kGcnSpi32Abgr;
        default: break;
    }
    return uint ? kGcnSpiUint16Abgr : sint ? kGcnSpiSint16Abgr : kGcnSpiFp16Abgr;
}

CbFmtDesc map_cb_fmt(P::PipeFmt f) {
    CbFmtDesc d;
    switch (f) {
        case P::PipeFmt::kB8G8R8A8Unorm:     d = {kGcnCbFmt8_8_8_8,    kCbNumUnorm, 1u}; break;
        case P::PipeFmt::kB8G8R8A8Srgb:      d = {kGcnCbFmt8_8_8_8,    kCbNumSrgb,  1u}; break;
        case P::PipeFmt::kR8G8B8A8Srgb:      d = {kGcnCbFmt8_8_8_8,    kCbNumSrgb,  0u}; break;
        case P::PipeFmt::kB5G6R5Unorm:       d = {kGcnCbFmt5_6_5,      kCbNumUnorm, 2u}; break;
        case P::PipeFmt::kB5G5R5A1Unorm:     d = {kGcnCbFmt1_5_5_5,    kCbNumUnorm, 1u}; break;
        case P::PipeFmt::kB4G4R4A4Unorm:     d = {kGcnCbFmt4_4_4_4,    kCbNumUnorm, 1u}; break;
        case P::PipeFmt::kR10G10B10A2Unorm:  d = {kGcnCbFmt2_10_10_10, kCbNumUnorm, 0u}; break;
        case P::PipeFmt::kR10G10B10A2Uint:   d = {kGcnCbFmt2_10_10_10, kCbNumUint,  0u}; break;
        case P::PipeFmt::kR11G11B10Float:    d = {kGcnCbFmt10_11_11,   kCbNumFloat, 0u}; break;
        default: {
            // R, RG, RGBA of 8-, 16- or 32-bit components
            const P::FmtInfo& fi = P::fmt_info(f);
            if (fi.compressed || fi.bgra || fi.srgb || !fi.comps || fi.comps == 3u || fi.bytes % fi.comps) return {};
            const uint32_t cb = fi.bytes / fi.comps;
            static constexpr uint32_t k8[5] = {0u, kGcnCbFmt8, kGcnCbFmt8_8, 0u, kGcnCbFmt8_8_8_8};
            static constexpr uint32_t k16[5] = {0u, kGcnCbFmt16, kGcnCbFmt16_16, 0u, kGcnCbFmt16_16_16_16};
            static constexpr uint32_t k32[5] = {0u, kGcnCbFmt32, kGcnCbFmt32_32, 0u, kGcnCbFmt32_32_32_32};
            d.data_fmt = cb == 1u ? k8[fi.comps] : cb == 2u ? k16[fi.comps] : cb == 4u ? k32[fi.comps] : 0u;
            switch (fi.kind) {
                case P::kUnorm: d.num_type = kCbNumUnorm; break;
                case P::kSnorm: d.num_type = kCbNumSnorm; break;
                case P::kUint:  d.num_type = kCbNumUint; break;
                case P::kSint:  d.num_type = kCbNumSint; break;
                case P::kFloat: d.num_type = cb == 1u ? 0xFFu : kCbNumFloat; break;
                default:        d.num_type = 0xFFu; break;
            }
            if (!d.data_fmt || d.num_type == 0xFFu) return {};
            break;
        }
    }
    d.bpp = P::fmt_info(f).bytes;
    d.is_float = d.num_type == kCbNumFloat;
    d.col_fmt = spi_col_fmt(d.data_fmt, d.num_type);
    d.valid = true;
    return d;
}
// Components CB_SHADER_MASK enables for an export format
uint32_t spi_comp_mask(uint32_t col_fmt) {
    switch (col_fmt) {
        case kGcnSpiZero: return 0u;
        case kGcnSpi32R:  return 0x1u;
        case kGcnSpi32Gr: return 0x3u;
        case kGcnSpi32Ar: return 0x9u;
        default:          return 0xFu;
    }
}

struct ImgFmtDesc {
    uint32_t data_fmt = 0u;
    uint32_t num_fmt = 0u;
    uint8_t  swz[4] = {4u, 5u, 6u, 7u}; // GCN DST_SEL: 0=0, 1=1, 4=X, 5=Y, 6=Z, 7=W
    uint32_t bpp = 4u;
    bool     valid = false;
    bool     internal = false; // plane views of internal depth copies only
};

ImgFmtDesc map_tex_fmt(P::PipeFmt f) {
    switch (f) {
        case P::PipeFmt::kR8G8B8A8Unorm: return {kGcnImgFmt8_8_8_8, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 4u, true};
        case P::PipeFmt::kB8G8R8A8Unorm: return {kGcnImgFmt8_8_8_8, kGcnImgNumUnorm, {6u, 5u, 4u, 7u}, 4u, true};
        case P::PipeFmt::kR8Unorm:       return {kGcnImgFmt8,       kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 1u, true};
        case P::PipeFmt::kR8G8Unorm:     return {kGcnImgFmt8_8,     kGcnImgNumUnorm, {4u, 5u, 0u, 1u}, 2u, true};
        case P::PipeFmt::kB5G6R5Unorm:   return {kGcnImgFmt5_6_5,   kGcnImgNumUnorm, {6u, 5u, 4u, 1u}, 2u, true};
        case P::PipeFmt::kB5G5R5A1Unorm: return {kGcnImgFmt1_5_5_5, kGcnImgNumUnorm, {6u, 5u, 4u, 7u}, 2u, true};
        case P::PipeFmt::kB4G4R4A4Unorm: return {kGcnImgFmt4_4_4_4, kGcnImgNumUnorm, {6u, 5u, 4u, 7u}, 2u, true};
        case P::PipeFmt::kR32Float:      return {kGcnImgFmt32,      kGcnImgNumFloat, {4u, 0u, 0u, 1u}, 4u, true};
        case P::PipeFmt::kR32G32Float:   return {kGcnImgFmt32_32,   kGcnImgNumFloat, {4u, 5u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kR32G32B32A32Float:
            return {kGcnImgFmt32_32_32_32, kGcnImgNumFloat, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kR16G16B16A16Float:
            return {kGcnImgFmt16_16_16_16, kGcnImgNumFloat, {4u, 5u, 6u, 7u}, 8u, true};
        case P::PipeFmt::kR10G10B10A2Unorm:
            return {kGcnImgFmt2_10_10_10, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 4u, true};
        // Depth sources of internal blits; draws keep refusing depth textures
        case P::PipeFmt::kZ16Unorm:      return {kGcnImgFmt16,      kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 2u, true};
        case P::PipeFmt::kZ32Float:      return {kGcnImgFmt32,      kGcnImgNumFloat, {4u, 0u, 0u, 1u}, 4u, true};
        // Z_24 words and packed Z24S8 texels: depth from bits 0-23 (IMG_DATA_FORMAT_8_24, as Mesa samples Z_24)
        case P::PipeFmt::kZ24UnormS8Uint: return {kGcnImgFmt8_24,   kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 4u, true};
        // packed linear texels: the depth word of 32_32 (the DB layout samples its Z_32_FLOAT plane as kZ32Float)
        case P::PipeFmt::kZ32FloatS8X24Uint: return {kGcnImgFmt32_32, kGcnImgNumFloat, {4u, 0u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kR10G10B10A2Uint:
            return {kGcnImgFmt2_10_10_10, kGcnImgNumUint, {4u, 5u, 6u, 7u}, 4u, true};
        case P::PipeFmt::kR8G8B8A8Srgb:  return {kGcnImgFmt8_8_8_8, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 4u, true};
        case P::PipeFmt::kB8G8R8A8Srgb:  return {kGcnImgFmt8_8_8_8, kGcnImgNumSrgb,  {6u, 5u, 4u, 7u}, 4u, true};
        case P::PipeFmt::kR11G11B10Float: return {kGcnImgFmt10_11_11, kGcnImgNumFloat, {4u, 5u, 6u, 1u}, 4u, true};
        case P::PipeFmt::kR9G9B9E5Float: return {kGcnImgFmt5_9_9_9, kGcnImgNumFloat, {4u, 5u, 6u, 1u}, 4u, true};
        // 4x4 blocks: bpp is the bytes of a block
        case P::PipeFmt::kBc1Unorm:      return {kGcnImgFmtBc1,      kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 8u, true};
        case P::PipeFmt::kBc1Srgb:       return {kGcnImgFmtBc1,      kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 8u, true};
        case P::PipeFmt::kBc2Unorm:      return {kGcnImgFmtBc1 + 1u, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc2Srgb:       return {kGcnImgFmtBc1 + 1u, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc3Unorm:      return {kGcnImgFmtBc1 + 2u, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc3Srgb:       return {kGcnImgFmtBc1 + 2u, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc4Unorm:      return {kGcnImgFmtBc1 + 3u, kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kBc4Snorm:      return {kGcnImgFmtBc1 + 3u, kGcnImgNumSnorm, {4u, 0u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kBc5Unorm:      return {kGcnImgFmtBc1 + 4u, kGcnImgNumUnorm, {4u, 5u, 0u, 1u}, 16u, true};
        case P::PipeFmt::kBc5Snorm:      return {kGcnImgFmtBc1 + 4u, kGcnImgNumSnorm, {4u, 5u, 0u, 1u}, 16u, true};
        // BC6H: the number format gives the signedness of the half floats (ac_translate_tex_numformat)
        case P::PipeFmt::kBc6hUfloat:    return {kGcnImgFmtBc1 + 5u, kGcnImgNumUnorm, {4u, 5u, 6u, 1u}, 16u, true};
        case P::PipeFmt::kBc6hSfloat:    return {kGcnImgFmtBc1 + 5u, kGcnImgNumSnorm, {4u, 5u, 6u, 1u}, 16u, true};
        case P::PipeFmt::kBc7Unorm:      return {kGcnImgFmtBc1 + 6u, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc7Srgb:       return {kGcnImgFmtBc1 + 6u, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 16u, true};
        default: break;
    }
    // R, RG, RGBA of 8-, 16- or 32-bit components (R32 / R16 / R8 UINT are also the raw plane words of internal
    // depth copies); 96-bit texels have no mip chains and are not sampled
    const P::FmtInfo& fi = P::fmt_info(f);
    if (fi.compressed || fi.bgra || !fi.comps || fi.bytes % fi.comps) return {};
    uint32_t nf;
    switch (fi.kind) {
        case P::kUnorm: nf = kGcnImgNumUnorm; break;
        case P::kSnorm: nf = kGcnImgNumSnorm; break;
        case P::kUint:  nf = kGcnImgNumUint; break;
        case P::kSint:  nf = kGcnImgNumSint; break;
        case P::kFloat: nf = kGcnImgNumFloat; break;
        default: return {};
    }
    const uint32_t cb = fi.bytes / fi.comps;
    static constexpr uint32_t k8[5] = {0u, kGcnImgFmt8, kGcnImgFmt8_8, 0u, kGcnImgFmt8_8_8_8};
    static constexpr uint32_t k16[5] = {0u, kGcnImgFmt16, kGcnImgFmt16_16, 0u, kGcnImgFmt16_16_16_16};
    static constexpr uint32_t k32[5] = {0u, kGcnImgFmt32, kGcnImgFmt32_32, 0u, kGcnImgFmt32_32_32_32};
    const uint32_t df = cb == 1u ? k8[fi.comps] : cb == 2u ? k16[fi.comps] : cb == 4u ? k32[fi.comps] : 0u;
    if (!df || (nf == kGcnImgNumFloat && cb == 1u)) return {};
    ImgFmtDesc d{df, nf, {4u, 0u, 0u, 1u}, fi.bytes, true};
    for (uint32_t c = 1u; c < fi.comps; ++c) d.swz[c] = static_cast<uint8_t>(4u + c);
    return d;
}

// Row pitch in texels of LINEAR_GENERAL images: 256 bytes and at least 64 texels (addrlib's interleaved rule;
// Kabini reads rows of 8-byte texels 32 apart from 64)
uint32_t lin_pitch_align(uint32_t bpp) { return bpp >= 4u ? 64u : 256u / bpp; }
uint32_t lin_pitch_bytes(uint32_t row, uint32_t bpp) {
    const uint32_t a = lin_pitch_align(bpp) * bpp;
    return (row + a - 1u) / a * a;
}

struct VtxFmtDesc {
    uint32_t data_fmt = 0u;
    uint32_t num_fmt = 0u;
    uint8_t  swz[4] = {4u, 5u, 6u, 7u};
    bool     valid = false;
};

// Vertex attribute formats by component size and kind (ac_get_vtx_format_info): 8 / 16 / 32-bit components, one,
// two or four of them (three only of 32 bits), and the packed 2_10_10_10 and 10_11_11; missing components read 0, 0, 1
VtxFmtDesc map_vtx_fmt(P::PipeFmt f) {
    if (!P::fmt_is_vertex(f)) return {};
    if (f == P::PipeFmt::kR10G10B10A2Unorm) return {kGcnBufFmt2_10_10_10, kGcnBufNumUnorm, {4u, 5u, 6u, 7u}, true};
    if (f == P::PipeFmt::kR11G11B10Float) return {kGcnBufFmt10_11_11, kGcnBufNumFloat, {4u, 5u, 6u, 1u}, true};
    const P::FmtInfo& fi = P::fmt_info(f);
    const uint32_t cb = fi.comps ? fi.bytes / fi.comps : 0u;
    if (fi.srgb || fi.comps * cb != fi.bytes || (fi.comps == 3u && cb != 4u) || (cb == 1u && fi.kind == P::kFloat))
        return {};
    static constexpr uint8_t kData[3][4] = {
        {kGcnBufFmt8, kGcnBufFmt8_8, 0u, kGcnBufFmt8_8_8_8},
        {kGcnBufFmt16, kGcnBufFmt16_16, 0u, kGcnBufFmt16_16_16_16},
        {kGcnBufFmt32, kGcnBufFmt32_32, kGcnBufFmt32_32_32, kGcnBufFmt32_32_32_32}};
    const uint32_t row = cb == 1u ? 0u : cb == 2u ? 1u : cb == 4u ? 2u : 3u;
    if (row > 2u || fi.comps < 1u || fi.comps > 4u) return {};
    uint32_t num = 0u;
    switch (fi.kind) {
        case P::kUnorm:   num = kGcnBufNumUnorm; break;
        case P::kSnorm:   num = kGcnBufNumSnorm; break;
        case P::kUscaled: num = kGcnBufNumUscaled; break;
        case P::kSscaled: num = kGcnBufNumSscaled; break;
        case P::kUint:    num = kGcnBufNumUint; break;
        case P::kSint:    num = kGcnBufNumSint; break;
        case P::kFloat:   num = kGcnBufNumFloat; break;
        default:          return {};
    }
    VtxFmtDesc d{kData[row][fi.comps - 1u], num, {4u, 0u, 0u, 1u}, true};
    for (uint32_t c = 1u; c < fi.comps; ++c) d.swz[c] = static_cast<uint8_t>(4u + c);
    if (fi.bgra) d.swz[0] = 6u, d.swz[2] = 4u;
    return d;
}

uint32_t map_cmp(abi::PipeCompare c) {
    switch (c) {
        case abi::PipeCompare::kNever:        return kGcnCmpNever;
        case abi::PipeCompare::kLess:         return kGcnCmpLess;
        case abi::PipeCompare::kEqual:        return kGcnCmpEqual;
        case abi::PipeCompare::kLessEqual:    return kGcnCmpLEqual;
        case abi::PipeCompare::kGreater:      return kGcnCmpGreater;
        case abi::PipeCompare::kNotEqual:     return kGcnCmpNotEqual;
        case abi::PipeCompare::kGreaterEqual: return kGcnCmpGEqual;
        default:                              return kGcnCmpAlways;
    }
}

uint32_t map_blend_factor(abi::PipeBlendFactor f) {
    switch (f) {
        case abi::PipeBlendFactor::kZero:               return kGcnBlendZero;
        case abi::PipeBlendFactor::kOne:                return kGcnBlendOne;
        case abi::PipeBlendFactor::kSrcColor:           return kGcnBlendSrcColor;
        case abi::PipeBlendFactor::kOneMinusSrcColor:   return kGcnBlendOneMinusSrcCol;
        case abi::PipeBlendFactor::kDstColor:           return kGcnBlendDstColor;
        case abi::PipeBlendFactor::kOneMinusDstColor:   return kGcnBlendOneMinusDstCol;
        case abi::PipeBlendFactor::kSrcAlpha:           return kGcnBlendSrcAlpha;
        case abi::PipeBlendFactor::kOneMinusSrcAlpha:   return kGcnBlendOneMinusSrcA;
        case abi::PipeBlendFactor::kDstAlpha:           return kGcnBlendDstAlpha;
        case abi::PipeBlendFactor::kOneMinusDstAlpha:   return kGcnBlendOneMinusDstA;
        case abi::PipeBlendFactor::kConstColor:         return kGcnBlendConstColor;
        case abi::PipeBlendFactor::kOneMinusConstColor: return kGcnBlendOneMinusConstCol;
        case abi::PipeBlendFactor::kConstAlpha:         return kGcnBlendConstAlpha;
        case abi::PipeBlendFactor::kOneMinusConstAlpha: return kGcnBlendOneMinusConstA;
        case abi::PipeBlendFactor::kSrcAlphaSaturate:   return kGcnBlendSrcAlphaSat;
        case abi::PipeBlendFactor::kSrc1Color:          return kGcnBlendSrc1Color;
        case abi::PipeBlendFactor::kOneMinusSrc1Color:  return kGcnBlendInvSrc1Color;
        case abi::PipeBlendFactor::kSrc1Alpha:          return kGcnBlendSrc1Alpha;
        case abi::PipeBlendFactor::kOneMinusSrc1Alpha:  return kGcnBlendInvSrc1Alpha;
        default:                                        return kGcnBlendOne;
    }
}

uint32_t map_blend_eq(abi::PipeBlendEq eq) {
    switch (eq) {
        case abi::PipeBlendEq::kAdd:             return 0u; // COMB_DST_PLUS_SRC
        case abi::PipeBlendEq::kSubtract:        return 1u; // COMB_SRC_MINUS_DST
        case abi::PipeBlendEq::kReverseSubtract: return 4u; // COMB_DST_MINUS_SRC
        case abi::PipeBlendEq::kMin:             return 2u; // COMB_MIN_DST_SRC
        case abi::PipeBlendEq::kMax:             return 3u; // COMB_MAX_DST_SRC
        default:                                 return 0u;
    }
}

uint32_t map_wrap(abi::PipeWrap w) {
    switch (w) {
        case abi::PipeWrap::kRepeat:         return 0u; // SQ_TEX_WRAP
        case abi::PipeWrap::kMirroredRepeat: return 1u; // SQ_TEX_MIRROR
        case abi::PipeWrap::kClampToEdge:    return 2u; // SQ_TEX_CLAMP_LAST_TEXEL
        case abi::PipeWrap::kClampToBorder:  return 6u; // SQ_TEX_CLAMP_BORDER
        case abi::PipeWrap::kClamp:          return 4u; // SQ_TEX_CLAMP_HALF_BORDER (radeonsi si_tex_wrap)
        default:                             return 0u;
    }
}

uint32_t map_prim(abi::PipePrim p, bool* ok) {
    *ok = true;
    switch (p) {
        case abi::PipePrim::kPoints:        return kVgtPrimPointList;
        case abi::PipePrim::kLines:         return kVgtPrimLineList;
        case abi::PipePrim::kLineStrip:     return kVgtPrimLineStrip;
        case abi::PipePrim::kTriangles:     return kVgtPrimTriList;
        case abi::PipePrim::kTriangleStrip: return kVgtPrimTriStrip;
        case abi::PipePrim::kTriangleFan:   return kVgtPrimTriFan;
        case abi::PipePrim::kLineLoop:      return kVgtPrimLineLoop;
        case abi::PipePrim::kQuads:         return kVgtPrimQuadList;
        case abi::PipePrim::kQuadStrip:     return kVgtPrimQuadStrip;
        case abi::PipePrim::kPolygon:       return kVgtPrimPolygon;
        case abi::PipePrim::kLinesAdj:      return kVgtPrimLineListAdj; // without a GS the VS skips adjacent vertices
        case abi::PipePrim::kLineStripAdj:  return kVgtPrimLineStripAdj;
        case abi::PipePrim::kTrianglesAdj:  return kVgtPrimTriListAdj;
        case abi::PipePrim::kTriangleStripAdj: return kVgtPrimTriStripAdj;
        case abi::PipePrim::kPatches:       return kVgtPrimPatch; // VGT_LS_HS_CONFIG has the vertices
        default: *ok = false; return kVgtPrimTriList;
    }
}

// Typed buffer format of storage image and texel buffer elements (ac_vtx_format_info, BUF_DATA_FORMAT /
// BUF_NUM_FORMAT); stores do not swizzle, so only formats in R, G, B, A order
VtxFmtDesc map_img_fmt(P::PipeFmt f) {
    using F = P::PipeFmt;
    const P::FmtInfo& fi = P::fmt_info(f);
    switch (f) {
        case F::kR10G10B10A2Unorm: return {9u, kGcnBufNumUnorm, {4u, 5u, 6u, 7u}, true}; // 2_10_10_10
        case F::kR10G10B10A2Uint: return {9u, kGcnBufNumUint, {4u, 5u, 6u, 7u}, true};
        case F::kR11G11B10Float: return {6u, kGcnBufNumFloat, {4u, 5u, 6u, 1u}, true}; // 10_11_11
        case F::kB8G8R8A8Unorm: case F::kB8G8R8A8Srgb: case F::kR8G8B8A8Srgb: return {};
        default: break;
    }
    if (fi.compressed || !fi.comps || fi.bytes % fi.comps) return {};
    const uint32_t cb = fi.bytes / fi.comps;
    static constexpr uint32_t k8[5] = {0u, kGcnBufFmt8, kGcnBufFmt8_8, 0u, kGcnBufFmt8_8_8_8};
    static constexpr uint32_t k16[5] = {0u, kGcnBufFmt16, kGcnBufFmt16_16, 0u, kGcnBufFmt16_16_16_16};
    static constexpr uint32_t k32[5] = {0u, kGcnBufFmt32, kGcnBufFmt32_32, kGcnBufFmt32_32_32, kGcnBufFmt32_32_32_32};
    const uint32_t df = cb == 1u ? k8[fi.comps] : cb == 2u ? k16[fi.comps] : cb == 4u ? k32[fi.comps] : 0u;
    uint32_t nf;
    switch (fi.kind) {
        case P::kUnorm: nf = kGcnBufNumUnorm; break;
        case P::kSnorm: nf = kGcnBufNumSnorm; break;
        case P::kUint: nf = kGcnBufNumUint; break;
        case P::kSint: nf = kGcnBufNumSint; break;
        case P::kFloat: nf = cb == 1u ? 0xFFu : kGcnBufNumFloat; break;
        default: nf = 0xFFu; break;
    }
    if (!df || nf == 0xFFu) return {};
    VtxFmtDesc v{df, nf, {4u, 0u, 0u, 1u}, true};
    for (uint32_t c = 1u; c < fi.comps; ++c) v.swz[c] = static_cast<uint8_t>(4u + c);
    return v;
}

uint8_t compose_swz(const uint8_t fmt_swz[4], uint8_t swz_enum) {
    switch (swz_enum) {
        case abi::kPipeSwz0: return 0u;
        case abi::kPipeSwz1: return 1u;
        case abi::kPipeSwzR: return fmt_swz[0];
        case abi::kPipeSwzG: return fmt_swz[1];
        case abi::kPipeSwzB: return fmt_swz[2];
        case abi::kPipeSwzA: return fmt_swz[3];
        default:             return 0u;
    }
}

// SQ_RSRC_IMG_* type of a binding, 0 for targets the draws do not sample: the stored arrays keep an array type
// under 1D and 2D views (si_tex_dim takes the resource target unless the view is a cube)
uint32_t img_type(const P::Texture& t) {
    const bool layered = t.depth > 1u || t.first_layer;
    switch (t.target) {
        case abi::PipeTexTarget::k1D:        return layered ? kGcnImgType1DArray : kGcnImgType1D;
        case abi::PipeTexTarget::k2D:        return layered ? kGcnImgType2DArray : kGcnImgType2D;
        case abi::PipeTexTarget::kRect:      return kGcnImgType2D;
        case abi::PipeTexTarget::k3D:        return kGcnImgType3D;
        case abi::PipeTexTarget::k1DArray:   return kGcnImgType1DArray;
        case abi::PipeTexTarget::k2DArray:   return kGcnImgType2DArray;
        case abi::PipeTexTarget::kCube:
        case abi::PipeTexTarget::kCubeArray: return kGcnImgTypeCube;
        case abi::PipeTexTarget::k2DMS:      return layered ? kGcnImgType2DMsaaArray : kGcnImgType2DMsaa;
        case abi::PipeTexTarget::k2DMSArray: return kGcnImgType2DMsaaArray;
        default:                             return 0u;
    }
}

void write_vsharp(volatile uint32_t* dst, uint64_t mc, uint32_t stride, uint32_t num_records,
                  uint32_t data_fmt, uint32_t num_fmt, const uint8_t swz[4]) {
    dst[0] = abi::cpu_to_le32(static_cast<uint32_t>(mc & 0xFFFFFFFFu));
    dst[1] = abi::cpu_to_le32(static_cast<uint32_t>((mc >> 32) & 0xFFFFu) | ((stride & 0x3FFFu) << 16));
    dst[2] = abi::cpu_to_le32(num_records);
    dst[3] = abi::cpu_to_le32(static_cast<uint32_t>(swz[0]) |
                              (static_cast<uint32_t>(swz[1]) << 3) |
                              (static_cast<uint32_t>(swz[2]) << 6) |
                              (static_cast<uint32_t>(swz[3]) << 9) |
                              ((num_fmt & 0x7u) << 12) |
                              ((data_fmt & 0xFu) << 15));
}

// Ring V# (radeonsi si_set_ring_buffer / ESGS and GSVS descriptors): 32-bit dwords; swizzled ones with ELEMENT_SIZE 4
// bytes, INDEX_STRIDE istride (0..3: 8..64 lanes) and ADD_TID, whose DATA_FORMAT field is part of the stride on GFX8
void write_ring_vsharp(volatile uint32_t* dst, uint64_t mc, uint32_t stride, uint32_t num_records, bool swizzle,
                       uint32_t istride, GcnGen gen) {
    const uint8_t swz[4] = {4u, 5u, 6u, 7u};
    write_vsharp(dst, mc, stride, num_records, kGcnBufFmt32, kGcnBufNumFloat, swz);
    if (!swizzle) return;
    dst[1] = abi::cpu_to_le32(abi::le32_to_cpu(dst[1]) | 1u << 31);
    uint32_t w3 = abi::le32_to_cpu(dst[3]) | 1u << 19 | (istride & 3u) << 21 | 1u << 23;
    if (gen == GcnGen::kVi) w3 &= ~(0xFu << 15);
    dst[3] = abi::cpu_to_le32(w3);
}

// --- gpu::pipe Hooks ---
void pipe_caps_hook(FbDev* self, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatInstancing |
                 abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray | abi::kPipeFeatTexCubeArray |
                 abi::kPipeFeatShadow | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexOffset | abi::kPipeFeatCompute |
                 abi::kPipeFeatTexCompressed | abi::kPipeFeatTexRgtc | abi::kPipeFeatSrgb | abi::kPipeFeatFmtWide |
                 abi::kPipeFeatDepthFloat | abi::kPipeFeatDualSrc | abi::kPipeFeatStreamOut |
                 abi::kPipeFeatGeometry;
    c.features2 = abi::kPipeFeat2TexBptc | abi::kPipeFeat2CullDistance | abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads |
                  abi::kPipeFeat2GroupVote | abi::kPipeFeat2HelperInput | abi::kPipeFeat2FloatExchange;
    // multisampled targets and textures in 2D macro tiles on CIK / VI, at the standard sample locations; sample
    // shading runs every sample
    c.sample_counts = 1u;
    if (gcn_dev(self)->gen != GcnGen::kSi && gcn_dev(self)->msaa_caps) {
        c.sample_counts |= 2u | 4u | 8u, c.features |= abi::kPipeFeatTexMs;
        c.features2 |= abi::kPipeFeat2SampleShading | abi::kPipeFeat2EmptySamples;
    }
    c.max_tex_size = 8192u;
    c.max_cube_size = 8192u;
    c.samples_bits = 63; // ZPASS_DONE counts below the valid bit
    c.max_tex3d_size = 2048u;
    c.max_layers = 2048u; // GFX6-8 (Mesa max_texture_array_layers)
    c.max_fs_units = kPipeMaxUnits;
    c.max_vs_units = kPipeMaxUnits;
    c.max_targets = kPipeMaxTargets;
    c.max_attribs = P::kMaxAttribs;
    c.max_varyings = GcnPipeShader::kMaxParams;
    c.max_cbuf_vec4s = 4096u; // 64 KiB buffers: offsets past the MUBUF immediate go through VGPR offsets
    c.max_vs_insts = 0u;
    c.max_fs_insts = 0u;
    c.max_temps = 0u;
    // workgroups of up to 16 waves on one CU; shared memory within the GFX6 LDS of 32 KiB per workgroup
    c.max_cs_threads = 1024u, c.max_cs_size_x = c.max_cs_size_y = 1024u, c.max_cs_size_z = 64u;
    c.max_cs_shared = 32768u, c.max_cs_storage_bufs = P::kMaxStorageBufs, c.max_cs_images = kGcnMaxImages;
    c.max_texel_buffer = kGcnMaxTexelBuffer;
    // graphics stages access storage buffers (32-bit byte offsets) and images through the tables their texture
    // table points to
    c.max_gfx_storage_bufs = kGcnGfxSbufs, c.max_storage_range = 1u << 31;
    if (gcn_dev(self)->gfx_stores) {
        c.features2 |= abi::kPipeFeat2FragmentStores | abi::kPipeFeat2VertexStores;
        c.max_gfx_images = kGcnMaxImages < P::kMaxGfxImages ? kGcnMaxImages : P::kMaxGfxImages;
    }
    // geometry shaders as radeonsi's legacy GS: 256 vertices of 1024 components; every output takes a vec4 of the
    // GSVS stride (below 16 KiB per GS lane)
    c.max_gs_vertices = 256u, c.max_gs_vec4s = 256u, c.max_gs_inputs = 32u, c.max_gs_outputs = GcnPipeShader::kMaxParams;
    c.max_vertex_streams = S::kMaxVertexStreams; // a GSVS region per stream, those above 0 for stream output
    // tessellation as radeonsi GFX6-8 (LS, HS, the TES in the VS or ES stage): 32 vec4s per vertex, 30 per patch
    // besides the levels; the outputs of all a patch's vertices within an offchip workgroup and the 32 KiB LDS
    if (gcn_dev(self)->tess) {
        c.features2 |= abi::kPipeFeat2Tessellation;
        c.max_patch_vertices = S::kMaxPatchVertices, c.max_tess_level = S::kMaxTessLevel;
        c.max_tess_vec4s = 32u, c.max_patch_vec4s = 30u, c.max_tess_total_vec4s = 1024u;
    }
    c.max_gather_comps = 4u; // TG4 with offsets on every target and format, LODQ
    c.max_aniso = 16u; // MAX_ANISO_RATIO 16:1
    c.max_xfb_components = 64u; // the stores of the VS (radeonsi: 4 vec4 x 16 per buffer)
    c.max_point_size = f32_bits(kGcnMaxPointSize);
    c.max_line_width = f32_bits(kGcnMaxPointSize);
}

// Compiles a module into the shader pool and makes it visible to the shader caches
GcnPipeShader* shader_upload(GcnDev* d, const S::Module& ir, const GcnCgOpts& opts) {
    if (!d->ring_ready || d->shader_va == 0) return no(d, "no command ring"), nullptr;

    GcnShaderProg prog{};
    GcnPipeShader meta{};
    GcnCgOpts o = opts;
    // Tonga (0x692x/0x693x) and Iceland/Topaz (0x690x): Mesa SGPRInitBug
    o.sgpr_init_bug = (d->device_id >= 0x6900u && d->device_id <= 0x690Fu) ||
                      (d->device_id >= 0x6920u && d->device_id <= 0x693Fu);
    if (!gcn_compile_pipe_shader(d->gen, ir, prog, meta, o)) return no(d, "GCN shader compile"), nullptr;

    auto* sh = gpu::make<GcnPipeShader>();
    if (!sh) return no(d, "out of memory"), nullptr;
    *sh = meta;
    sh->code_bytes = (prog.count * 4u + 255u) & ~255u;
    sh->code = static_cast<uint32_t*>(usr::malloc(sh->code_bytes));
    if (!sh->code || prog.overflow || !d->pipe_shaders.push(sh)) {
        usr::free(sh->code);
        gpu::destroy(sh);
        return no(d, "out of memory"), nullptr;
    }
    for (uint32_t i = 0; i < sh->code_bytes / 4u; ++i) sh->code[i] = i < prog.count ? prog.code[i] : 0xBF810000u;
    // The formats of the default exports, and the module that variants for other targets compile from
    if (sh->col_fmt == kGcnColFmtAuto) {
        sh->col_fmt = 0u;
        for (uint32_t i = 0u; i < kPipeMaxTargets; ++i)
            if (sh->mrt_mask >> i & 1u) sh->col_fmt |= (opts.exp_f32 ? kGcnSpi32Abgr : kGcnSpiFp16Abgr) << (i * 4u);
    }
    if (opts.so && opts.so->nbuf) { // the stream output a VS variant writes
        sh->so = gpu::make<GcnSoKey>();
        if (!sh->so || !sh->so->decl.resize(opts.so->ndecl)) {
            pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
            return no(d, "out of memory"), nullptr;
        }
        for (uint32_t i = 0; i < opts.so->ndecl; ++i) sh->so->decl[i] = opts.so->decl[i];
        sh->so->nbuf = opts.so->nbuf;
        for (uint32_t b = 0; b < opts.so->nbuf; ++b)
            sh->so->stride[b] = opts.so->buf[b].stride, sh->so->stream[b] = opts.so->buf[b].stream;
    }
    // the GS inputs an ES variant stores, the TCS inputs an LS variant stores, the TES inputs an HS variant stores
    auto keep = [&](gpu::Vec<GcnGsIn>& v, const GcnGsIn* in, uint32_t n) {
        if (!v.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) v[i] = in[i];
        return true;
    };
    const bool hs_key = opts.hs;
    if ((opts.es || opts.ls || hs_key) && !sh->so) sh->so = gpu::make<GcnSoKey>();
    if (((opts.es || opts.ls || hs_key) && !sh->so) || (opts.es && !keep(sh->so->es, opts.es, opts.es_slots)) ||
        (opts.ls && !keep(sh->so->ls, opts.ls, opts.ls_slots)) ||
        (hs_key && (!keep(sh->so->tes_vtx, opts.tes_vtx, opts.tes_vtx_n) || !keep(sh->so->tes_patch, opts.tes_patch, opts.tes_patch_n)))) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
        return no(d, "out of memory"), nullptr;
    }
    const bool base = opts.col_fmt == kGcnColFmtAuto && !opts.so && !opts.es && !opts.vs_primid && !opts.ls && !hs_key;
    const bool vstage = ir.stage == S::Stage::kVertex || ir.stage == S::Stage::kTessCtrl || ir.stage == S::Stage::kTessEval;
    if (base && (ir.stage == S::Stage::kFragment || vstage) &&
        (!(sh->variants = gpu::make<GcnPsVariants>()) || !S::serialize(ir, sh->variants->wire))) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
        return no(d, "out of memory"), nullptr;
    }
    if (base && (ir.stage == S::Stage::kTessCtrl || ir.stage == S::Stage::kTessEval)) { // the inputs that key variants
        bool ok = (sh->tio = gpu::make<GcnTessIo>()) != nullptr;
        for (uint32_t i = 0; ok && i < ir.inputs.size(); ++i) {
            const S::Io& in = ir.inputs[i];
            if (S::patch_io(in.sem)) ok = sh->tio->patch.push({in.sem, in.index});
            else if (!S::prim_input(in.sem)) ok = sh->tio->vtx.push({in.sem, in.index});
        }
        if (!ok) {
            pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
            return no(d, "out of memory"), nullptr;
        }
        sh->tio->domain = ir.domain, sh->tio->spacing = ir.spacing, sh->tio->ccw = ir.ccw, sh->tio->points = ir.point_mode;
    }
    if (!code_resident(d, &sh, 1u)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
        return no(d, "shader pool full"), nullptr;
    }
    return sh;
}

// The fragment shader compiled for the export formats of the bound targets and the broadcast of colour 0 to
// them (radeonsi's spi_shader_col_format key): fs itself or a variant compiled on first use
bool tri_prim(abi::PipePrim p);

// The vertex shader writing the bound stream output (radeonsi's legacy streamout in the VS): vs itself without
// stream output, else a variant compiled on first use for these captured outputs and strides
bool so_same(const GcnSoKey* k, const P::StreamOut& so) {
    if (!k || k->nbuf != so.nbuf || k->decl.size() != so.ndecl) return false;
    for (uint32_t b = 0; b < so.nbuf; ++b)
        if (k->stride[b] != so.buf[b].stride || k->stream[b] != so.buf[b].stream) return false;
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const P::StreamDecl &a = k->decl[i], &b = so.decl[i];
        if (a.sem != b.sem || a.index != b.index || a.first != b.first || a.count != b.count || a.buffer != b.buffer ||
            a.offset != b.offset)
            return false;
    }
    return true;
}
// Copy shader of a geometry shader (radeonsi si_generate_gs_copy_shader): GS output i is input i (generic i, as
// vertex shader inputs are), read from the GSVS ring and exported as a vertex shader would; outputs only a GS
// writes (primitive id, layer) make it a module that only this driver builds
void gs_copy_module(const GcnGsInfo& gi, S::Module& cm) {
    cm.stage = S::Stage::kVertex;
    for (uint32_t i = 0; i < gi.out.size(); ++i) {
        const S::Io& o = gi.out[i];
        const uint32_t in = cm.input(S::Sem::kGeneric, static_cast<uint8_t>(i));
        cm.emit(S::Op::kMov, S::odst(cm.output(o.sem, o.index, o.mask)), S::isrc(in));
    }
    cm.emit(S::Op::kRet);
}
// primid: without a GS the VS exports the VGT primitive id for an FS that reads it (radeonsi vs_export_prim_id)
// edge: the VS exports the edge flags of polygon edges (edge_flags)
GcnPipeShader* vs_for_stream(GcnDev* d, GcnPipeShader* vs, const P::State& st, const GcnGsInfo* gi = nullptr,
                             bool primid = false, bool edge = false) {
    if (!st.so.nbuf && !primid && !edge) return vs;
    if (!vs->variants) return no(d, "stream output variant"), nullptr;
    for (GcnPipeShader* v : vs->variants->list)
        if (!v->es && v->vs_primid == primid && v->edge_flag == edge && (st.so.nbuf ? so_same(v->so, st.so) : !v->so))
            return v;
    S::Module m;
    if (gi) gs_copy_module(*gi, m);
    else if (!S::deserialize(vs->variants->wire.data(), vs->variants->wire.size(), m))
        return no(d, "stream output variant"), nullptr;
    GcnCgOpts o;
    o.so = &st.so;
    o.gs_copy_max = vs->gs_copy ? vs->gs_max_vert : 0u, o.gs_copy_streams = vs->gs_copy ? vs->gs_streams : 1u;
    o.vs_primid = primid, o.edge_flag = edge;
    GcnPipeShader* v = shader_upload(d, m, o);
    if (!v) return no(d, "stream output variant"), nullptr;
    if (!vs->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}

// The vertex shader before a geometry shader (radeonsi's ES): a variant storing the outputs the GS reads to their
// ESGS ring slots
GcnPipeShader* es_for(GcnDev* d, GcnPipeShader* vs, const GcnGsInfo& gi) {
    auto same = [&](const GcnPipeShader* v) {
        if (!v->es || !v->so || v->so->es.size() != gi.in.size()) return false;
        for (uint32_t i = 0; i < gi.in.size(); ++i)
            if (v->so->es[i].sem != gi.in[i].sem || v->so->es[i].index != gi.in[i].index) return false;
        return true;
    };
    if (!vs->variants) return no(d, "vertex shader variant"), nullptr;
    for (GcnPipeShader* v : vs->variants->list)
        if (same(v)) return v;
    S::Module m;
    if (!S::deserialize(vs->variants->wire.data(), vs->variants->wire.size(), m)) return no(d, "vertex shader variant"), nullptr;
    GcnCgOpts o;
    o.es = gi.in.data(), o.es_slots = gi.in.size();
    GcnPipeShader* v = shader_upload(d, m, o);
    if (!v) return no(d, "vertex shader variant"), nullptr;
    if (!vs->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}

bool same_ins(const gpu::Vec<GcnGsIn>& a, const GcnGsIn* b, uint32_t n) {
    if (a.size() != n) return false;
    for (uint32_t i = 0; i < n; ++i)
        if (a[i].sem != b[i].sem || a[i].index != b[i].index) return false;
    return true;
}
// A variant of the shader created from a module, compiled on first use for these options
template <typename Same>
GcnPipeShader* variant_for(GcnDev* d, GcnPipeShader* sh, const GcnCgOpts& o, Same&& same) {
    if (!sh->variants) return no(d, "shader variant"), nullptr;
    for (GcnPipeShader* v : sh->variants->list)
        if (same(v)) return v;
    S::Module m;
    if (!S::deserialize(sh->variants->wire.data(), sh->variants->wire.size(), m)) return no(d, "shader variant"), nullptr;
    GcnPipeShader* v = shader_upload(d, m, o);
    if (!v) return no(d, "shader variant"), nullptr;
    if (!sh->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}
// The vertex shader before a control shader (radeonsi's LS): a variant storing the outputs the TCS reads to their
// LDS slots
GcnPipeShader* ls_for(GcnDev* d, GcnPipeShader* vs, const GcnTessIo& tcs) {
    GcnCgOpts o;
    o.ls = tcs.vtx.data(), o.ls_slots = tcs.vtx.size();
    return variant_for(d, vs, o, [&](const GcnPipeShader* v) { return v->ls && v->so && same_ins(v->so->ls, o.ls, o.ls_slots); });
}
// The control shader as HS: a variant storing the outputs the TES reads to their offchip slots and the tess factors
// of its domain
GcnPipeShader* hs_for(GcnDev* d, GcnPipeShader* tcs, const GcnTessIo& tes) {
    GcnCgOpts o;
    o.tes_vtx = tes.vtx.data(), o.tes_vtx_n = tes.vtx.size(), o.tes_patch = tes.patch.data(), o.tes_patch_n = tes.patch.size();
    o.tes_domain = static_cast<uint8_t>(tes.domain), o.hs = true;
    auto same = [&](const GcnPipeShader* v) {
        return v != tcs && v->hs_domain == o.tes_domain && v->so && same_ins(v->so->tes_vtx, o.tes_vtx, o.tes_vtx_n) &&
               same_ins(v->so->tes_patch, o.tes_patch, o.tes_patch_n);
    };
    return variant_for(d, tcs, o, same);
}

// Vertices per input primitive of a geometry shader, and whether draws of p feed it
uint32_t gs_in_verts(S::GsPrim p) {
    switch (p) {
        case S::GsPrim::kPoints:        return 1u;
        case S::GsPrim::kLines:         return 2u;
        case S::GsPrim::kLinesAdj:      return 4u;
        case S::GsPrim::kTriangles:     return 3u;
        case S::GsPrim::kTrianglesAdj:  return 6u;
    }
    return 0u;
}
bool gs_takes(S::GsPrim g, abi::PipePrim p) {
    using PP = abi::PipePrim;
    switch (g) {
        case S::GsPrim::kPoints:       return p == PP::kPoints;
        case S::GsPrim::kLines:        return p == PP::kLines || p == PP::kLineStrip || p == PP::kLineLoop;
        case S::GsPrim::kLinesAdj:     return p == PP::kLinesAdj || p == PP::kLineStripAdj;
        case S::GsPrim::kTriangles:    return p == PP::kTriangles || p == PP::kTriangleStrip || p == PP::kTriangleFan;
        case S::GsPrim::kTrianglesAdj: return p == PP::kTrianglesAdj || p == PP::kTriangleStripAdj;
    }
    return false;
}

// Edge flags of the draw's vertices matter for polygons drawn as lines or points; the edges of geometry shader
// output all are boundaries
bool edge_flags(const P::State& st, abi::PipePrim p) {
    using PP = abi::PipePrim;
    const bool poly = p == PP::kTriangles || p == PP::kTriangleStrip || p == PP::kTriangleFan || p == PP::kQuads ||
                      p == PP::kQuadStrip || p == PP::kPolygon;
    return st.edge.on && !st.gs && !st.tes_ir && poly &&
           (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill);
}

// The hardware stages of a draw: the vertex shader (as ES before a geometry shader), the GS and the shader in the
// VS stage (the vertex shader, else the GS copy shader), each with the stream output variant where it applies. With
// tessellation the vertex shader runs as LS, the control shader as HS, and the evaluation shader takes the vertex
// shader's place after them.
struct DrawShaders {
    GcnPipeShader *vx = nullptr, *gs = nullptr, *vs = nullptr, *fs = nullptr, *ls = nullptr, *hs = nullptr, *tes = nullptr;
};
// The primitives the tessellator makes of the evaluation shader's patches
abi::PipePrim tes_prim(const GcnTessIo& t) {
    return t.points ? abi::PipePrim::kPoints : t.domain == S::Domain::kIsolines ? abi::PipePrim::kLines : abi::PipePrim::kTriangles;
}
bool draw_shaders(GcnDev* d, const P::State& st, abi::PipePrim prim, DrawShaders& ds) {
    GcnPipeShader* first = gcn_sh(st.vs);
    if (st.tes) {
        GcnPipeShader *tcs = gcn_sh(st.tcs), *tes = gcn_sh(st.tes);
        if (!d->tess) return no(d, "tessellation switched off");
        if (!tcs || !tcs->tio || !tes->tio) return no(d, "tessellation shaders");
        if (prim != abi::PipePrim::kPatches) return no(d, "tessellation of", pipe_ev(prim));
        ds.ls = ls_for(d, first, *tcs->tio);
        ds.hs = ds.ls ? hs_for(d, tcs, *tes->tio) : nullptr;
        if (!ds.hs) return false;
        first = ds.tes = tes, prim = tes_prim(*tes->tio);
    } else if (prim == abi::PipePrim::kPatches) {
        return no(d, "patches without tessellation");
    }
    if (!st.gs) {
        bool primid = false;
        const GcnPipeShader* fs = gcn_sh(st.fs);
        for (uint32_t k = 0u; k < fs->num_params; ++k) primid |= fs->varyings[k].sem == S::Sem::kPrimitiveId;
        ds.vx = ds.vs = vs_for_stream(d, first, st, nullptr, primid, !st.tes && edge_flags(st, prim));
        return ds.vs != nullptr;
    }
    ds.gs = gcn_sh(st.gs);
    if (!ds.gs->gsi) return no(d, "geometry shader");
    if (!gs_takes(ds.gs->gsi->in_prim, prim)) return no(d, "geometry input primitive", pipe_ev(prim));
    ds.vx = es_for(d, first, *ds.gs->gsi);
    ds.vs = ds.vx ? vs_for_stream(d, ds.gs->gsi->copy, st, ds.gs->gsi) : nullptr;
    return ds.vs != nullptr;
}

// Shader engines (amdgpu's max_shader_engines) of the GFX6-8 parts; 4 when unknown, which sizes rings large enough
uint32_t gcn_num_se(const GcnDev* d) {
    const uint16_t id = d->device_id;
    auto in = [id](uint16_t lo, uint16_t hi) { return id >= lo && id <= hi; };
    if (in(0x6780u, 0x679Fu) || in(0x6800u, 0x681Fu) || in(0x6640u, 0x665Fu) || in(0x67E0u, 0x67FFu) ||
        in(0x6980u, 0x699Fu))
        return 2u; // Tahiti, Pitcairn, Bonaire, Polaris 11 and 12
    if (in(0x6820u, 0x683Fu) || in(0x6600u, 0x663Fu) || in(0x6660u, 0x666Fu) || in(0x9830u, 0x983Fu) ||
        in(0x1304u, 0x131Du) || in(0x9850u, 0x985Fu) || in(0x6900u, 0x691Fu) || in(0x9870u, 0x987Fu) || id == 0x98E4u)
        return 1u; // Verde, Oland, Hainan, Kabini, Kaveri, Mullins, Topaz, Carrizo, Stoney
    return 4u;
}

// ESGS and GSVS ring bytes for the draw's ES and GS (radeonsi si_update_gs_ring_buffers): two waves of 64 lanes
// for each of 32 GS waves per SE, the ESGS ring at least the VGT's vertex reuse depth, 64 MiB per SE at most
void gs_ring_bytes(const GcnDev* d, const GcnPipeShader* gs, uint32_t& esgs, uint32_t& gsvs) {
    const uint64_t se = gcn_num_se(d), waves = 32u * se, align = 256u * se, cap = ((64ull << 20) - 256u) * se;
    const uint64_t es_stride = uint64_t{gs->esgs_slots} * 16u;
    const uint64_t reuse = (d->gen == GcnGen::kVi ? 32u : 16u) * se;
    uint64_t e = waves * 2u * 64u * es_stride * gs_in_verts(gs->gsi->in_prim);
    const uint64_t emin = es_stride * reuse * 64u;
    if (e < emin) e = emin;
    uint64_t g = waves * 2u * 64u * uint64_t{gs->gsvs_comps} * 4u * gs->gs_max_vert * gs->gs_streams;
    e = (e + align - 1u) / align * align, g = (g + align - 1u) / align * align;
    esgs = static_cast<uint32_t>(e < cap ? (e ? e : align) : cap);
    gsvs = static_cast<uint32_t>(g < cap ? g : cap);
}

void gs_rings_release(GcnDev* d) {
    if (!d->esgs_bytes && !d->gsvs_bytes) return;
    if (d->ring_ready) gcn_wait_idle(&d->base);
    if (d->base.vram_give) {
        if (d->esgs_bytes) d->base.vram_give(&d->base, d->esgs_off, d->esgs_bytes);
        if (d->gsvs_bytes) d->base.vram_give(&d->base, d->gsvs_off, d->gsvs_bytes);
    }
    d->esgs_bytes = d->gsvs_bytes = 0u;
}

// Rings of at least these sizes; growing them waits for the GPU and has the next GS draw program the new sizes
bool gs_rings(GcnDev* d, uint32_t esgs, uint32_t gsvs) {
    if (d->esgs_bytes >= esgs && d->gsvs_bytes >= gsvs) return true;
    if (!d->base.vram_take) return false;
    if (d->esgs_bytes > esgs) esgs = d->esgs_bytes;
    if (d->gsvs_bytes > gsvs) gsvs = d->gsvs_bytes;
    gs_rings_release(d);
    uint64_t eo = 0, go = 0;
    while (!d->base.vram_take(&d->base, esgs, 256u, eo))
        if (!code_evict(d, nullptr, 0u, false)) return false;
    while (!d->base.vram_take(&d->base, gsvs, 256u, go))
        if (!code_evict(d, nullptr, 0u, false)) {
            if (d->base.vram_give) d->base.vram_give(&d->base, eo, esgs);
            return false;
        }
    d->esgs_off = eo, d->gsvs_off = go, d->esgs_bytes = esgs, d->gsvs_bytes = gsvs, d->gs_rings_dirty = true;
    return true;
}

// --- Tessellation (radeonsi GFX6-8, ac_fill_tess_info, ac_compute_num_tess_patches) ---
bool dev_in(const GcnDev* d, uint16_t lo, uint16_t hi) { return d->device_id >= lo && d->device_id <= hi; }
bool gcn_hawaii(const GcnDev* d) { return dev_in(d, 0x67A0u, 0x67BFu); }
// GFX8 parts of two or more SEs distribute patches over them (DISTRIBUTION_MODE)
bool distributed_tess(const GcnDev* d) { return d->gen == GcnGen::kVi && gcn_num_se(d) >= 2u; }
// The offchip ring of a workgroup's HS outputs: 8K dwords, 4K on Hawaii (more than 256 workgroups of 8K hang it)
uint32_t gcn_offchip_wg_bytes(const GcnDev* d) { return gcn_hawaii(d) ? 4096u * 4u : 8192u * 4u; }

void tess_rings_release(GcnDev* d) {
    if (!d->tess_bytes) return;
    if (d->ring_ready) gcn_wait_idle(&d->base);
    if (d->base.vram_give) d->base.vram_give(&d->base, d->tess_off, d->tess_bytes + d->tf_bytes);
    d->tess_bytes = d->tf_bytes = d->hs_offchip_wg = 0u;
}
// The offchip ring for 4 workgroups per CU (127 per SE from GFX7 but Carrizo and Stoney, 63 before) and the TF ring
// for 3 workgroups of 64 triangles per CU; the next tessellated draw programs them
bool tess_rings(GcnDev* d) {
    if (d->tess_bytes) return true;
    if (!d->base.vram_take) return false;
    const uint32_t se = gcn_num_se(d), cu = d->num_cu > se ? d->num_cu : se;
    const bool cz = dev_in(d, 0x9870u, 0x987Fu) || d->device_id == 0x98E4u;
    const uint32_t cap = d->gen != GcnGen::kSi && !cz ? 127u : 63u, per_se = 4u * (cu / se);
    const uint32_t wg = (per_se < cap ? per_se : cap) * se;
    const uint32_t off = wg * gcn_offchip_wg_bytes(d), tf = 64u * 16u * 3u * cu;
    uint64_t o = 0;
    while (!d->base.vram_take(&d->base, off + tf, 256u, o))
        if (!code_evict(d, nullptr, 0u, false)) return false;
    d->tess_off = o, d->tess_bytes = off, d->tf_bytes = tf, d->hs_offchip_wg = wg, d->tess_rings_dirty = true;
    return true;
}

// A tessellated draw's workgroups: patches per HS workgroup, LDS bytes, the HS and TES layout SGPRs
struct TessLayout {
    uint32_t patches = 0u, lds = 0u;
    uint32_t hs[6] = {}, tes[4] = {};
};
uint32_t offchip_bytes(uint32_t ocp, uint32_t vslots, uint32_t pslots, uint32_t np) {
    return (np * ocp * 16u + 255u) / 256u * 256u * vslots + (np * 16u + 255u) / 256u * 256u * pslots;
}
bool tess_layout(const GcnDev* d, const GcnPipeShader* hs, uint32_t icp, bool primid, TessLayout& t) {
    const uint32_t ocp = hs->hs_out_cp, wgb = gcn_offchip_wg_bytes(d);
    if (!icp || icp > S::kMaxPatchVertices || !ocp) return false;
    const uint32_t lds_patch = icp * hs->lds_in_stride + hs->lds_out_patch;
    const uint32_t tpp = icp > ocp ? icp : ocp;
    uint32_t np = 192u / tpp;
    if (np > 127u) np = 127u;
    if (gcn_num_se(d) > 1u && !distributed_tess(d) && np > 16u) np = 16u; // balanced over the SEs by the IA
    while (np > 1u && offchip_bytes(ocp, hs->tess_vtx_slots, hs->tess_patch_slots, np) > wgb) --np;
    if (lds_patch && np > 32768u / lds_patch) np = 32768u / lds_patch;
    if (!np) np = 1u;
    const uint32_t threads = np * tpp; // without a partly filled last wave
    if (threads > 64u && 64u - threads % 64u >= (tpp > 8u ? tpp : 8u)) np = (threads & ~63u) / tpp;
    if (d->gen == GcnGen::kSi) { // GFX6 power management: one wave per workgroup, one patch with the primitive id
        if (np > 64u / tpp) np = 64u / tpp;
        if (primid && gcn_num_se(d) == 1u) np = 1u;
    }
    if (!np) np = 1u;
    if (np * lds_patch > 32768u || offchip_bytes(ocp, hs->tess_vtx_slots, hs->tess_patch_slots, np) > wgb) return false;
    const uint32_t attr = (np * ocp * 16u + 255u) / 256u * 256u, pstr = (np * 16u + 255u) / 256u * 256u;
    t.patches = np, t.lds = np * lds_patch;
    const uint32_t in_patch = icp * hs->lds_in_stride;
    const uint32_t h[6] = {in_patch, np * in_patch, attr, attr * hs->tess_vtx_slots, pstr, icp};
    const uint32_t e[4] = {attr, attr * hs->tess_vtx_slots, pstr, ocp};
    for (uint32_t i = 0; i < 6; ++i) t.hs[i] = h[i];
    for (uint32_t i = 0; i < 4; ++i) t.tes[i] = e[i];
    return true;
}

// Blend state as the CB takes it: MIN and MAX ignore their factors, so second-colour factors there become ONE
bool min_max(abi::PipeBlendEq e) { return e == abi::PipeBlendEq::kMin || e == abi::PipeBlendEq::kMax; }
P::Blend cb_blend(const P::Blend& b) {
    P::Blend o = b;
    if (min_max(o.eq_rgb)) o.src_rgb = o.dst_rgb = abi::PipeBlendFactor::kOne;
    if (min_max(o.eq_a)) o.src_a = o.dst_a = abi::PipeBlendFactor::kOne;
    return o;
}
// Logic ops (ROP3, the same for all targets) act on UNORM and integer targets and replace their blending; GL
// ignores them on the others, which the CB cannot do in the same draw (logic_mixed)
bool logic_target(const P::Surface& s) {
    const CbFmtDesc cf = map_cb_fmt(s.fmt);
    return cf.num_type == kCbNumUnorm || cf.num_type == kCbNumUint || cf.num_type == kCbNumSint;
}
uint32_t logic_rop3(const P::State& st, bool* mixed = nullptr) {
    if (mixed) *mixed = false;
    if (!st.ncolor || !st.blend[0].logic || st.blend[0].logic_op == abi::PipeLogicOp::kCopy) return 0xCCu;
    bool on = false, off = false;
    for (uint32_t i = 0u; i < st.ncolor && i < P::kMaxTargets; ++i)
        if (st.color[i].valid()) (logic_target(st.color[i]) ? on : off) = true;
    if (mixed) *mixed = on && off;
    if (!on) return 0xCCu;
    // GL order to the truth table of (source, destination), radeonsi's ROP3 = func | func << 4
    static constexpr uint8_t kFunc[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};
    const uint32_t f = kFunc[static_cast<uint32_t>(st.blend[0].logic_op) & 15u];
    return f | f << 4;
}
// Target 0 blends with the second colour (MRT1, CB_BLEND1_CONTROL ENABLE only, as radeonsi)
bool dual_src(const P::State& st) {
    return st.ncolor && st.color[0].valid() && !P::fmt_is_integer(st.color[0].fmt) && cb_blend(st.blend[0]).dual_source();
}

GcnPipeShader* fs_for_targets(GcnDev* d, GcnPipeShader* fs, const P::State& st, abi::PipePrim prim) {
    uint32_t key = 0u;
    for (uint32_t i = 0u; i < st.ncolor && i < kPipeMaxTargets; ++i) {
        const P::Surface& s = st.color[i];
        if (s.valid()) key |= map_cb_fmt(s.fmt).col_fmt << (i * 4u);
    }
    const uint8_t rt = fs->color0_all && st.ncolor > 1u ? static_cast<uint8_t>(st.ncolor) : 1u;
    // only the targets the shader writes have exports (SPI_SHADER_COL_FORMAT ZERO for the others)
    const uint32_t written = rt > 1u ? (1u << rt) - 1u : fs->mrt_mask;
    for (uint32_t i = 0u; i < kPipeMaxTargets; ++i)
        if (!(written >> i & 1u)) key &= ~(0xFu << (i * 4u));
    const bool dual = dual_src(st) && ((fs->mrt_mask & 1u) || fs->writes_color1);
    if (dual) key = map_cb_fmt(st.color[0].fmt).col_fmt * 0x11u; // MRT0 and MRT1 in target 0's format
    if (!fs->mrt_mask && !dual) key = fs->col_fmt; // no colour exports to adjust
    // raster state in the code: two-sided colour inputs, the colour clamp of float and normalized targets
    // but UNORM ones, which the CB clamps
    bool colors = false;
    for (uint32_t k = 0u; k < fs->num_params; ++k) colors |= fs->varyings[k].sem == S::Sem::kColor;
    uint8_t raster = (st.rs.flags & abi::kPipeRsTwoSide) && colors ? kGcnFsTwoSide : 0u;
    if ((st.rs.flags & abi::kPipeRsPolyStipple) && tri_prim(prim)) {
        if (st.rs.poly_front == abi::PipePolyMode::kFill) raster |= kGcnFsStippleFront;
        if (st.rs.poly_back == abi::PipePolyMode::kFill) raster |= kGcnFsStippleBack;
    }
    uint8_t clamp = 0u;
    if (st.rs.flags & abi::kPipeRsClampFragColor)
        for (uint32_t i = 0u; i < st.ncolor && i < kPipeMaxTargets; ++i) {
            const P::Surface& s = st.color[i];
            if (s.valid() && (written >> i & 1u) && !P::fmt_is_integer(s.fmt) && P::fmt_info(s.fmt).kind != P::kUnorm)
                clamp |= static_cast<uint8_t>(1u << i);
        }
    if (dual && (clamp & 1u)) clamp |= 2u; // the second colour clamps with the first
    // sample shading: every sample shaded (PS_ITER_SAMPLES), InterpS at the locations of the sample count
    const uint32_t n = P::target_samples(st);
    const bool ms = n > 1u && (st.rs.flags & abi::kPipeRsMultisample);
    if (ms && (fs->per_sample || st.ms.per_sample(n))) raster |= kGcnFsPerSample;
    const uint8_t samples = ms && fs->interp_sample ? static_cast<uint8_t>(n) : 0u;
    auto same = [&](const GcnPipeShader* v) {
        return v->col_fmt == key && v->rt_count == (fs->mrt_mask ? rt : fs->rt_count) && v->raster == raster &&
               v->clamp_mask == clamp && v->dual_src == dual && v->samples == samples;
    };
    if (same(fs)) return fs;
    if (!fs->variants) return no(d, "fragment shader variant"), nullptr;
    for (GcnPipeShader* v : fs->variants->list)
        if (same(v)) return v;
    S::Module m;
    if (!S::deserialize(fs->variants->wire.data(), fs->variants->wire.size(), m)) return no(d, "fragment shader variant"), nullptr;
    GcnCgOpts o;
    o.col_fmt = key, o.rt_count = fs->mrt_mask ? rt : fs->rt_count, o.raster = raster, o.clamp_mask = clamp;
    o.dual_src = dual, o.samples = samples;
    GcnPipeShader* v = shader_upload(d, m, o);
    if (v && !fs->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}

// Geometry shader with its copy shader
GcnPipeShader* gs_create(GcnDev* d, const S::Module& ir) {
    auto* gi = gpu::make<GcnGsInfo>();
    if (!gi) return no(d, "out of memory"), nullptr;
    gi->in_prim = ir.gs_in, gi->out_prim = ir.gs_out, gi->invocations = ir.gs_invocations;
    bool ok = true;
    for (const S::Io& in : ir.inputs)
        if (!S::prim_input(in.sem)) ok &= gi->in.push({in.sem, in.index});
    for (const S::Io& o : ir.outputs) ok &= gi->out.push(o);
    S::Module cm;
    gs_copy_module(*gi, cm);
    // the GSVS V# stride of a GS lane's vertices takes 14 bits
    const uint64_t ncomp = uint64_t{ir.outputs.size()} * 4u;
    if (ncomp * ir.gs_max_vertices * 4u >= 16384u) {
        gpu::destroy(gi);
        return no(d, "geometry output size", static_cast<uint32_t>(ncomp * ir.gs_max_vertices)), nullptr;
    }
    GcnPipeShader* gs = ok ? shader_upload(d, ir, GcnCgOpts{}) : nullptr;
    if (gs) {
        GcnCgOpts co;
        co.gs_copy_max = ir.gs_max_vertices, co.gs_copy_streams = static_cast<uint8_t>(S::vertex_streams(ir));
        gi->copy = shader_upload(d, cm, co);
    }
    if (!gs || !gi->copy) {
        if (gs) pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(gs));
        gpu::destroy(gi);
        return ok ? nullptr : (no(d, "out of memory"), nullptr);
    }
    gs->gsi = gi;
    return gs;
}

P::Shader* pipe_shader_create_hook(FbDev* self, const S::Module& ir) {
    GcnDev* d = gcn_dev(self);
    if (ir.stage == S::Stage::kGeometry) return reinterpret_cast<P::Shader*>(gs_create(d, ir));
    return reinterpret_cast<P::Shader*>(shader_upload(d, ir, GcnCgOpts{}));
}

void pipe_shader_destroy_hook(FbDev* self, P::Shader* s) {
    if (!s) return;
    GcnDev* d = gcn_dev(self);
    GcnPipeShader* sh = gcn_sh(s);
    if (sh->resident && d->ring_ready) gcn_wait_idle(self);
    code_free(d, sh);
    for (uint32_t i = 0; i < d->pipe_shaders.size(); ++i)
        if (d->pipe_shaders[i] == sh) {
            d->pipe_shaders[i] = d->pipe_shaders.back();
            d->pipe_shaders.pop();
            break;
        }
    if (sh->variants) {
        for (GcnPipeShader* v : sh->variants->list) pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(v));
        gpu::destroy(sh->variants);
    }
    if (sh->so) gpu::destroy(sh->so);
    if (sh->tio) gpu::destroy(sh->tio);
    if (sh->gsi) {
        if (sh->gsi->copy) pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(sh->gsi->copy));
        gpu::destroy(sh->gsi);
    }
    usr::free(sh->code);
    gpu::destroy(sh);
}

uint32_t map_stencil_op(abi::PipeStencilOp op) {
    switch (op) {
        case abi::PipeStencilOp::kZero:     return kGcnStencilZero;
        case abi::PipeStencilOp::kReplace:  return kGcnStencilReplace;
        case abi::PipeStencilOp::kIncrSat:  return kGcnStencilIncrClamp;
        case abi::PipeStencilOp::kDecrSat:  return kGcnStencilDecrClamp;
        case abi::PipeStencilOp::kInvert:   return kGcnStencilInvert;
        case abi::PipeStencilOp::kIncrWrap: return kGcnStencilIncrWrap;
        case abi::PipeStencilOp::kDecrWrap: return kGcnStencilDecrWrap;
        default:                            return kGcnStencilKeep;
    }
}

// Half of a size in pixels as 12.4 fixed point (PA_SU_POINT_SIZE, _MINMAX, PA_SU_LINE_CNTL)
uint32_t half_12p4(float px) {
    const float h = (px < kGcnMaxPointSize ? px : kGcnMaxPointSize) * 8.0f;
    return h > 0.0f ? static_cast<uint32_t>(h + 0.5f) : 0u;
}
// What the draw rasterizes: lines (line primitives, line polygon modes), points, filled polygons
bool tri_prim(abi::PipePrim p) {
    return p >= abi::PipePrim::kTriangles && p != abi::PipePrim::kLinesAdj && p != abi::PipePrim::kLineStripAdj;
}
bool line_raster(const P::State& st, abi::PipePrim p) {
    return (p != abi::PipePrim::kPoints && !tri_prim(p)) ||
           (tri_prim(p) && (st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine));
}
bool point_raster(const P::State& st, abi::PipePrim p) {
    return p == abi::PipePrim::kPoints ||
           (tri_prim(p) && (st.rs.poly_front == abi::PipePolyMode::kPoint || st.rs.poly_back == abi::PipePolyMode::kPoint));
}

uint32_t map_poly_mode(abi::PipePolyMode m) {
    switch (m) {
        case abi::PipePolyMode::kPoint: return 0u;
        case abi::PipePolyMode::kLine:  return 1u;
        default:                        return 2u;
    }
}

// Multisampled textures (pipe_tex_size) in 2D macro tiles, and render targets on their layers
bool ms_tex_layout(const GcnDev* d, const P::Texture& t, GcnMsLayout& l) {
    const bool t2d = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k2DArray ||
                     t.target == abi::PipeTexTarget::k2DMS || t.target == abi::PipeTexTarget::k2DMSArray;
    return t.samples > 1u && t.driver_layout && t2d &&
           gcn_ms_layout(d, t.fmt, t.samples, t.width, t.height, t.depth, l) && l.bytes <= t.mem.size;
}
bool ms_surf_layout(const GcnDev* d, const P::Surface& s, GcnMsLayout& l) {
    return s.samples > 1u && !s.pitch && s.tex_width == s.width && s.tex_height == s.height && s.level == 0u &&
           uint64_t{s.layer} + (s.layers ? s.layers : 1u) <= s.depth &&
           gcn_ms_layout(d, s.fmt, s.samples, s.tex_width, s.tex_height, s.depth, l) && l.bytes <= s.mem.size;
}
// GPU address of the first slice of such a texture or surface at BO offset vram
uint64_t ms_base(const GcnDev* d, uint64_t vram, const GcnMsLayout& l) {
    const uint64_t mc = d->vram_mc_base + vram;
    return mc + l.start(mc);
}

// T# view of a multisampled texture: its colour or depth slices, or the stencil slices of a depth texture with stencil
// (stencil views, or driver_zs and kR8Uint in the driver's blits): first slice, pitch and tile mode index
struct MsView {
    uint64_t mc = 0;
    uint32_t pitch = 0, tile = 0;
};
bool ms_tex_view(const GcnDev* d, const P::Texture& t, MsView& v) {
    GcnMsLayout l;
    const bool stencil = t.stencil || (t.driver_zs && t.fmt == P::PipeFmt::kR8Uint);
    P::Texture z = t;
    if (stencil) z.fmt = t.stencil ? t.fmt : P::PipeFmt::kZ24UnormS8Uint, z.driver_layout = true, z.stencil = false;
    if (!ms_tex_layout(d, z, l)) return false;
    v.mc = ms_base(d, t.mem.vram, l) + (stencil ? l.s_off : 0u);
    v.pitch = l.c.pitch, v.tile = stencil ? l.s.tile_index : l.c.tile_index;
    return true;
}

// Depth in the DB layout: a single-level BO (pipe_zs_size) or a level of a depth texture (pipe_tex_size)
bool db_layout(const P::Surface& s) {
    return s.driver_zs || (!s.pitch && s.tex_width && P::fmt_info(s.fmt).kind == P::kDepth);
}
// The 1D layouts of single-sampled depth
bool zs_surf_layout(const P::Surface& s, GcnZsLayout& l) {
    if (s.samples > 1u) return false;
    if (s.driver_zs) return gcn_zs_layout(s.fmt, s.width, s.height, s.pitch, l);
    if (db_layout(s)) return gcn_zs_level(s.fmt, s.tex_width, s.tex_height, s.levels, s.level, l, s.depth, s.layer);
    return gcn_zs_layout(s.fmt, s.width, s.height, s.pitch, l);
}

// Why the DB cannot render zs (layout l); nullptr when it can. Linear depth surfaces stay with the CPU.
const char* zs_refusal(const GcnDev* d, const P::Surface& zs, GcnZsLayout& l, uint32_t& val) {
    GcnMsLayout ml;
    if (zs.samples > 1u) { // draws and clears (d): l holds the planes, no 1D layout
        if (!d || !ms_surf_layout(d, zs, ml) || !ml.depth) return "multisampled depth target layout";
        l = {}, l.stencil = ml.stencil, l.db_fmt = ml.db_fmt;
        return nullptr;
    }
    if (!zs_surf_layout(zs, l)) return val = pipe_ev(zs.fmt), "depth target format";
    if (!db_layout(zs)) return "depth target layout";
    if (zs.mem.vram & 255u) return "depth target alignment";
    if (l.total > zs.mem.size) return "depth target size";
    return nullptr;
}

// Layers of a depth texture level for the DB: Z and stencil slices each contiguous at the stride DB_DEPTH_SLICE
// gives, which needs the stencil plane at the depth pitch
bool zs_layered_ok(const GcnDev* d, const P::Surface& zs) {
    GcnZsLayout l;
    GcnMsLayout ml;
    if (zs.samples > 1u) return ms_surf_layout(d, zs, ml);
    if (!db_layout(zs) || zs.driver_zs || zs.layers > 2048u || !zs_surf_layout(zs, l)) return false;
    const uint32_t slices = zs.levels > 1u ? gcn_next_pow2(zs.depth) : zs.depth;
    return uint64_t{zs.layer} + zs.layers <= slices && (!l.stencil || l.s_bytes == uint64_t{l.pitch_px} * l.height_px);
}

// What HTILE adds to a depth BO with hiz on: the slack to its base alignment and its bytes
uint64_t hz_room(const GcnDev* d, const GcnZsLayout& l0, uint32_t slices) {
    GcnHtile h;
    return d->hiz && gcn_db_htile(d, l0.pitch_px, l0.height_px, slices, h) ? h.align - 256u + h.bytes : 0u;
}

uint64_t pipe_zs_size_hook(FbDev* self, abi::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t pitch) {
    GcnZsLayout l;
    return gcn_zs_layout(fmt, width, height, pitch, l) ? l.total + hz_room(gcn_dev(self), l, 1u) : 0u;
}

// Holds the vertex pool while a draw is built: idle waits inside it (shader eviction, scratch) keep its allocations
struct VbHold {
    GcnDev* d;
    explicit VbHold(GcnDev* x) : d(x) { ++d->vb_hold; }
    ~VbHold() { --d->vb_hold; }
};

// Colour textures with mip chains: the LINEAR_ALIGNED chain the texture unit addresses from level 0 (POW2_PAD);
// compressed textures, also single levels, tiled (GCN samples them tiled only)
bool col_chain(const P::Texture& t) {
    const ImgFmtDesc f = map_tex_fmt(t.fmt);
    return (t.levels > 1u || P::fmt_info(t.fmt).compressed) && t.samples <= 1u && f.valid && !f.internal && P::fmt_info(t.fmt).kind != P::kDepth &&
           img_type(t);
}
// Texels per element side: 4x4 blocks of compressed formats
uint32_t tex_blk(P::PipeFmt f) { return P::fmt_info(f).compressed ? 4u : 1u; }
// Tiled chains as radeonsi's si_choose_tiling: compressed always; others with tex_2d (the switch keeps them linear)
// but 1D targets, rows of at most 2 and 3D (no THICK modes here)
bool col_tiled(const GcnDev* d, const P::Texture& t) {
    return P::fmt_info(t.fmt).compressed ||
           (d->tex_2d && t.target != abi::PipeTexTarget::k3D && t.target != abi::PipeTexTarget::k1D &&
            t.target != abi::PipeTexTarget::k1DArray && t.height > 2u);
}
// Tiled chains in 2D_TILED_THIN1 for 2D textures and arrays over 16 texels each way, ARRAY_1D_TILED_THIN1
// otherwise; ml: the macro tile layout of 2D levels. A level 0 that degrades to 1D leaves the whole chain 1D,
// without the 2D base alignment.
bool col_tiling(const GcnDev* d, const P::Texture& t, GcnMacroLayout& ml, GcnTex2d& t2) {
    GcnTexLevel l0;
    return col_tiled(d, t) && d->tex_2d && t.target != abi::PipeTexTarget::k3D && t.width > 16u &&
           t.height > 16u && gcn_tex_2d(d, P::fmt_info(t.fmt).bytes, ml, t2) &&
           gcn_tex_level(P::fmt_info(t.fmt).bytes, t.width, t.height, t.depth, false, t.levels, 0u, 0u, l0, tex_blk(t.fmt),
                         gcn_interleave(d), &t2) &&
           l0.macro;
}
// The level and layer of a chain from the texture start (total included); 2D chains start at the first boundary
// of their base alignment in the BO, which pipe_tex_size_hook leaves room for
bool col_level(const GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, GcnTexLevel& l,
               GcnMacroLayout* mlp = nullptr) {
    GcnMacroLayout ml;
    GcnTex2d t2;
    const bool two = col_tiling(d, t, ml, t2);
    if (!gcn_tex_level(P::fmt_info(t.fmt).bytes, t.width, t.height, t.depth, t.target == abi::PipeTexTarget::k3D,
                       t.levels, level, layer, l, tex_blk(t.fmt), col_tiled(d, t) ? gcn_interleave(d) : 0u,
                       two ? &t2 : nullptr))
        return false;
    if (mlp) *mlp = ml;
    if (two) {
        const uint64_t mc = d->vram_mc_base + t.mem.vram, a = t2.base_align;
        const uint64_t start = ((mc + a - 1u) & ~(a - 1u)) - mc;
        l.off += start, l.total += start;
    }
    return true;
}
bool col_chain_level(const GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, GcnTexLevel& l,
                     GcnMacroLayout* ml = nullptr) {
    return col_level(d, t, level, layer, l, ml) && l.total <= t.mem.size;
}
// Colour surface of a level and layer of such a chain (pitch 0)
bool col_layout(const P::Surface& s) {
    return s.valid() && !s.pitch && s.tex_width && !s.driver_zs && s.samples <= 1u && P::fmt_info(s.fmt).kind != P::kDepth;
}
// The chain texture of a level surface
P::Texture chain_tex(const P::Surface& s) {
    P::Texture t;
    t.mem = s.mem, t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height;
    t.depth = s.depth ? s.depth : 1u, t.levels = s.levels, t.driver_layout = true;
    return t;
}
// A level of a tiled chain: its layout at layer 0 (the CB and the texture unit take the layer as a slice index)
bool col_tiled_level(const GcnDev* d, const P::Surface& s, GcnTexLevel& l) {
    return col_layout(s) && col_level(d, chain_tex(s), s.level, 0u, l) && l.total <= s.mem.size &&
           l.tile_index != kGcnTileLinearAligned;
}
// CMASK of a tiled chain's level 0 as ac_compute_cmask (GFX6-8): a nibble per 8x8 tile over the level 0 pitch and
// rows padded to the pipes' cache lines, a slice per layer, after the chain at pipes x 256 bytes. Only chains over
// 512x512 texels (radeonsi's too_small) with elements of at most 8 bytes; bytes: what it adds to the BO.
struct GcnCmask {
    uint64_t off = 0u, bytes = 0u;
    uint32_t slice_tile_max = 0u, align = 256u;
};
bool cmask_shape(const GcnDev* d, const P::Texture& t, GcnTexLevel& l0, GcnCmask& c) {
    const uint32_t bpe = P::fmt_info(t.fmt).bytes, n = t.depth ? t.depth : 1u;
    if (!d->fast_clear || P::fmt_info(t.fmt).compressed || bpe > 8u || t.samples > 1u || !col_tiled(d, t) ||
        uint64_t{t.width} * t.height * n <= 512u * 512u || !col_level(d, t, 0u, 0u, l0) ||
        l0.tile_index == kGcnTileLinearAligned)
        return false;
    const uint32_t pc = gcn_pipe_config(d), pipes = pc >= 16u ? 16u : pc >= 8u ? 8u : pc >= 4u ? 4u : 2u;
    const uint32_t clw = pipes >= 8u ? 64u : 32u, clh = pipes == 16u ? 64u : pipes == 2u ? 16u : 32u;
    const uint64_t w = (l0.pitch_px + clw * 8u - 1u) / (clw * 8u) * (clw * 8u);
    const uint64_t h = (l0.height + clh * 8u - 1u) / (clh * 8u) * (clh * 8u);
    c.align = pipes * 256u;
    const uint64_t slice = (w * h / 128u + c.align - 1u) / c.align * c.align;
    c.slice_tile_max = static_cast<uint32_t>(w * h / (128u * 128u)) - 1u;
    c.bytes = slice * n;
    return true;
}
// The CMASK of t's level 0 in its BO; false without one or when the BO has no room for it
bool col_cmask(const GcnDev* d, const P::Texture& t, GcnCmask& c) {
    GcnTexLevel l0;
    if (!cmask_shape(d, t, l0, c)) return false;
    const uint64_t mc = d->vram_mc_base + t.mem.vram, end = mc + l0.total;
    c.off = (end + c.align - 1u) / c.align * c.align - mc;
    return c.off + c.bytes <= t.mem.size;
}
GcnFastClear* fc_find(GcnDev* d, uint64_t vram) {
    for (GcnFastClear& f : d->fc)
        if (f.surf.mem.vram == vram) return &f;
    return nullptr;
}
void fc_drop(GcnDev* d, uint64_t lo, uint64_t hi) {
    for (size_t i = 0u; i < d->fc.size();) {
        if (d->fc[i].surf.mem.vram >= lo && d->fc[i].surf.mem.vram < hi) {
            d->fc[i] = d->fc.back();
            d->fc.pop();
        } else {
            ++i;
        }
    }
}
bool fc_eliminate(GcnDev* d, uint64_t vram);
bool fc_resolve_state(GcnDev* d, const P::State& st);
// Fast-cleared level 0s that t samples (from base_level 0) get their clear colour written first
bool fc_resolve_tex(GcnDev* d, const P::Texture& t, uint32_t level0) {
    return !d->fc.size() || !t.driver_layout || level0 || fc_eliminate(d, t.mem.vram);
}

// HTILE codes (ac_descriptors.h): ZMASK expanded, the full Z range, stencil unknown and expanded
constexpr uint32_t kHtileZUncompressed = 0xFFFC000Fu, kHtileZsUncompressed = 0xFFFFF3FFu;
// Level 0, all layers, of a single-sampled DB layout surface s; slices: those its HTILE covers (pow2-padded in chains)
bool hz_level0(const P::Surface& s, P::Surface& z, uint32_t& slices) {
    if (s.samples > 1u || !db_layout(s)) return false;
    z = s, z.level = 0u, z.layer = 0u, z.layers = s.driver_zs ? 1u : s.depth;
    if (!s.driver_zs) z.width = s.tex_width, z.height = s.tex_height;
    slices = s.driver_zs ? 1u : s.levels > 1u ? gcn_next_pow2(s.depth) : s.depth;
    return z.layers != 0u;
}
// HTILE of level 0 z in its BO: after every level at the HTILE base alignment; false when the BO has no room for it
bool hz_shape(const GcnDev* d, const P::Surface& z, uint32_t slices, GcnHtile& h, uint64_t& off) {
    GcnZsLayout l;
    if (!zs_surf_layout(z, l) || !gcn_db_htile(d, l.pitch_px, l.height_px, slices, h)) return false;
    const uint64_t mc = d->vram_mc_base + z.mem.vram, end = mc + l.total;
    off = (end + h.align - 1u) / h.align * h.align - mc;
    return off + h.bytes <= z.mem.size;
}
GcnHiz* hz_find(GcnDev* d, uint64_t vram) {
    for (GcnHiz& h : d->hz)
        if (h.surf.mem.vram == vram) return &h;
    return nullptr;
}
void hz_drop(GcnDev* d, uint64_t lo, uint64_t hi) {
    for (size_t i = 0u; i < d->hz.size();) {
        if (d->hz[i].surf.mem.vram >= lo && d->hz[i].surf.mem.vram < hi) {
            d->hz[i] = d->hz.back();
            d->hz.pop();
        } else {
            ++i;
        }
    }
}
// The HTILE record of level 0 s; nullptr for other levels and surfaces without one. make: with hiz on, a first
// bind makes it with the HTILE in the uncompressed state (radeonsi's initialisation) unless the caller fills it
GcnHiz* hz_of(GcnDev* d, const P::Surface& s, bool make = false, bool init = true) {
    P::Surface z;
    uint32_t slices = 0u;
    if (s.level || !hz_level0(s, z, slices)) return nullptr;
    GcnHiz* h = hz_find(d, s.mem.vram);
    if (h && h->surf.fmt == z.fmt && h->surf.width == z.width && h->surf.height == z.height &&
        h->surf.pitch == z.pitch && h->slices == slices)
        return h;
    if (h) hz_drop(d, s.mem.vram, s.mem.vram + 1u); // another surface in that BO
    GcnHtile ht;
    uint64_t off = 0u;
    if (!make || !d->hiz || !hz_shape(d, z, slices, ht, off) || !d->hz.push(GcnHiz{})) return nullptr;
    if (init && !gcn_emit_dma_fill(d, d->vram_mc_base + z.mem.vram + off,
                           P::fmt_has_stencil(z.fmt) ? kHtileZsUncompressed : kHtileZUncompressed,
                           static_cast<uint32_t>(ht.bytes))) {
        d->hz.pop();
        return nullptr;
    }
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    h = &d->hz.back();
    h->surf = z, h->off = off, h->slice = ht.slice, h->slices = slices;
    return h;
}
bool hz_decompress(GcnDev* d, uint64_t vram);
// Level 0s with HTILE that a draw or dispatch samples or stores to as an image get decompressed first
bool hz_resolve_state(GcnDev* d, const P::State& st) {
    if (!d->hz.size() || &st == d->hz_st || &st == d->fce_st || &st == d->meta_st || &st == d->up_st) return true;
    for (const auto& stage : st.tex)
        for (const P::TexBinding& b : stage)
            if (b.tex.mem.size && !b.tex.base_level && !hz_decompress(d, b.tex.mem.vram)) return false;
    for (const P::Image& im : st.img)
        if (im.tex.mem.size && !im.level && !hz_decompress(d, im.tex.mem.vram)) return false;
    return true;
}

// The level and layer as the linear rows they are; unchanged when not a chain, out of its range or tiled
P::Surface col_linear(const GcnDev* d, const P::Surface& s) {
    GcnTexLevel l;
    const uint32_t bpe = P::fmt_info(s.fmt).bytes;
    if (!col_layout(s) || P::fmt_info(s.fmt).compressed || !col_level(d, chain_tex(s), s.level, s.layer, l) ||
        l.total > s.mem.size || l.tile_index != kGcnTileLinearAligned)
        return s;
    P::Surface o = s;
    // layered: the following slices of the level, contiguous at slice_bytes (checked by col_layered_ok)
    o.mem = {s.mem.vram + l.off, l.slice_bytes * (s.layers ? s.layers : 1u)}, o.pitch = l.pitch_px * bpe;
    o.layer_stride = l.slice_bytes;
    o.tex_width = o.tex_height = 0u, o.depth = o.levels = 1u, o.level = o.layer = 0u;
    return o;
}
// The CB takes the layers of a target as slices of SLICE_TILE_MAX (64-pixel units, rows in 8s) one after the
// other: chain levels store them so, linear surfaces when their layer stride is that slice
uint64_t cb_slice_bytes(const P::Surface& s, uint32_t bpp) {
    const uint32_t pitch_px = s.pitch / bpp;
    return uint64_t{pitch_px} * ((s.height + 7u) & ~7u) * bpp;
}
bool col_layered_ok(const GcnDev* d, const P::Surface& s) {
    GcnMsLayout ml;
    if (s.samples > 1u) return ms_surf_layout(d, s, ml);
    if (s.layers <= 1u) return true;
    if (col_layout(s)) {
        const bool is3d = s.target == abi::PipeTexTarget::k3D;
        const uint32_t n = is3d ? (s.depth >> s.level ? s.depth >> s.level : 1u) : s.depth;
        return uint64_t{s.layer} + s.layers <= n && s.layers <= 2048u;
    }
    const P::FmtInfo& fi = P::fmt_info(s.fmt);
    return s.layers <= 2048u && fi.bytes && s.pitch % fi.bytes == 0u && s.layer_stride == cb_slice_bytes(s, fi.bytes);
}

// Colour targets of a draw or clear as linear rows while it runs
struct ColorViews {
    P::State& st;
    P::Surface saved[P::kMaxTargets];
    ColorViews(const GcnDev* d, P::State& s) : st(s) {
        for (uint32_t i = 0u; i < P::kMaxTargets; ++i) saved[i] = st.color[i], st.color[i] = col_linear(d, st.color[i]);
    }
    ~ColorViews() {
        for (uint32_t i = 0u; i < P::kMaxTargets; ++i) st.color[i] = saved[i];
    }
};

// Colour mip chains in the LINEAR_ALIGNED chain; depth textures (1D, 2D, their arrays, cube maps, any levels) take
// the DB layout of every level and layer, as Mesa tiles every depth surface
uint32_t pipe_fmt_caps_hook(FbDev* self, abi::PipeFmt f);
uint64_t pipe_tex_size_hook(FbDev* self, const P::Texture& t) {
    GcnZsLayout l;
    if (t.samples > 1u) {
        GcnMsLayout ml;
        return (pipe_fmt_caps_hook(self, t.fmt) & abi::kFmtCapMultisample) &&
                       gcn_ms_layout(gcn_dev(self), t.fmt, t.samples, t.width, t.height, t.depth, ml)
                   ? ml.bytes : 0u;
    }
    if (col_chain(t)) {
        GcnDev* d = gcn_dev(self);
        GcnMacroLayout ml;
        GcnTex2d t2;
        GcnTexLevel cl;
        if (!col_level(d, t, 0u, 0u, cl)) return 0u;
        // the chain, and the slack to its base alignment from a 256-byte aligned BO start; CMASK after it
        GcnCmask cm;
        GcnTexLevel l0;
        const uint64_t cmask = cmask_shape(d, t, l0, cm) ? cm.align - 256u + cm.bytes : 0u;
        return cl.total - cl.off + (col_tiling(d, t, ml, t2) ? t2.base_align - 256u : 0u) + cmask;
    }
    if (P::fmt_info(t.fmt).kind != P::kDepth || t.samples > 1u || t.target == abi::PipeTexTarget::k3D ||
        !(img_type(t) || t.target == abi::PipeTexTarget::kRect))
        return 0u;
    if (!gcn_zs_level(t.fmt, t.width, t.height, t.levels, 0u, l, t.depth)) return 0u;
    return l.total + hz_room(gcn_dev(self), l, t.levels > 1u ? gcn_next_pow2(t.depth) : t.depth);
}

// Format capabilities from the maps draws use; blending as radeonsi offers it (colour targets but integer ones);
// multisampled targets on CIK / VI of the formats the texture unit also fetches
uint32_t pipe_fmt_caps_hook(FbDev* self, abi::PipeFmt f) {
    if (f == P::PipeFmt::kNone || f >= P::PipeFmt::kCount) return 0u;
    const P::FmtInfo& fi = P::fmt_info(f);
    uint32_t c = 0u;
    if (map_vtx_fmt(f).valid) c |= abi::kFmtCapVertex;
    if (map_img_fmt(f).valid) c |= abi::kFmtCapTexBuffer;
    const ImgFmtDesc tf = map_tex_fmt(f);
    if (tf.valid && !tf.internal && !P::fmt_is_integer(f)) c |= abi::kFmtCapFilter;
    const CbFmtDesc cf = map_cb_fmt(f);
    GcnZsLayout l;
    if (fi.kind == P::kDepth ? gcn_zs_layout(f, 8u, 8u, 8u * fi.bytes, l) : cf.valid && !cf.internal)
        c |= abi::kFmtCapRender;
    if (fi.kind != P::kDepth && cf.valid && !cf.internal && !P::fmt_is_integer(f)) c |= abi::kFmtCapBlend;
    GcnMsLayout ml;
    if ((c & abi::kFmtCapRender) && tf.valid && !tf.internal && gcn_dev(self)->msaa_caps &&
        gcn_ms_layout(gcn_dev(self), f, 2u, 8u, 8u, 1u, ml))
        c |= abi::kFmtCapMultisample;
    if (f == P::PipeFmt::kS8Uint) c |= abi::kFmtCapTexture; // stencil views: the STENCIL_8 plane as R8_UINT
    return c;
}

// Textures a stage samples: targets, formats and layouts the T# describes
bool tex_stage_ok(GcnDev* d, const P::State& st, uint32_t stg, const GcnPipeShader* sh) {
    const uint32_t mask = sh->tex_mask;
    // graphics storage buffers: dword loads need dword aligned ranges
    for (uint32_t b = 0u; stg != 2u && b < kGcnGfxSbufs; ++b)
        if ((sh->sbuf_mask >> b & 1u) && st.gfx_sbuf[stg][b].size && (st.gfx_sbuf[stg][b].vram & 3u))
            return no(d, "storage buffer alignment", b);
    for (uint32_t i = 0u; stg != 2u && i < sh->img_count; ++i) {
        GcnImgEntry e;
        uint32_t val = FbDev::kPipeNoReasonVal;
        if (sh->img_units[i] >= P::kMaxGfxImages) return no(d, "image unit", sh->img_units[i]);
        if (const char* why = img_entry(d, st.gfx_img[stg][sh->img_units[i]], e, val))
            return no(d, why, val != FbDev::kPipeNoReasonVal ? val : sh->img_units[i]);
    }
    for (uint32_t u = 0u; u < P::kMaxUnits; ++u) {
        if (!((mask >> u) & 1u)) continue;
        if (u >= kPipeMaxUnits) return no(d, "texture unit", u);
        const P::TexBinding& tb = st.tex[stg][u];
        if (!tb.bound()) continue;
        if (tb.tex.target == abi::PipeTexTarget::kBuffer) {
            const VtxFmtDesc bf = map_img_fmt(tb.tex.fmt);
            const P::FmtInfo& fi = P::fmt_info(tb.tex.fmt);
            if (!bf.valid) return no(d, "texel buffer format", pipe_ev(tb.tex.fmt));
            // typed loads address whole components
            if (tb.tex.mem.vram % (bf.data_fmt == 9u || bf.data_fmt == 6u ? 4u : fi.bytes / fi.comps))
                return no(d, "texel buffer alignment", u);
            if (tb.tex.width > kGcnMaxTexelBuffer) return no(d, "texel buffer size", tb.tex.width);
            continue;
        }
        if (!img_type(tb.tex)) return no(d, "texture target", pipe_ev(tb.tex.target));
        if (tb.tex.stencil && !P::fmt_has_stencil(tb.tex.fmt)) return no(d, "stencil view without stencil", pipe_ev(tb.tex.fmt));
        const ImgFmtDesc tf = map_tex_fmt(tb.tex.stencil ? P::PipeFmt::kR8Uint : tb.tex.fmt);
        if (!tf.valid || tf.internal) return no(d, "texture format", pipe_ev(tb.tex.fmt));
        MsView mv;
        if (tb.tex.samples > 1u) {
            if (!ms_tex_view(d, tb.tex, mv)) return no(d, "multisampled texture layout", u);
            continue;
        }
        GcnTexLevel cl;
        if (tb.tex.driver_layout && P::fmt_info(tb.tex.fmt).kind != P::kDepth &&
            (!col_chain(tb.tex) || !col_chain_level(d, tb.tex, 0u, 0u, cl)))
            return no(d, "texture layout", u);
        if (!tb.tex.driver_layout && P::fmt_info(tb.tex.fmt).compressed) return no(d, "linear compressed texture", u);
        // The linear layout gives the T# level 0 only: other base levels and mip filtering stay unsampled
        const uint32_t top = tb.tex.levels ? tb.tex.levels - 1u : 0u;
        const uint32_t last = tb.tex.max_level < top ? tb.tex.max_level : top;
        if (!tb.tex.driver_layout && (tb.tex.base_level ||
                                      (tb.samp.mip != abi::PipeMipFilter::kNone && last > tb.tex.base_level)))
            return no(d, "mipmapped linear texture", u);
    }
    return true;
}

// Multisampled targets: CIK / VI with one sample count for all targets; alpha to one is not done, alpha to coverage
// takes the colour export (the DB would read a depth export's alpha instead)
const char* samples_refusal(const GcnDev* d, const P::State& st) {
    const uint32_t n = P::target_samples(st);
    for (uint32_t i = 0u; i < st.ncolor && i < P::kMaxTargets; ++i)
        if (st.color[i].valid() && st.color[i].samples != n) return "targets of different sample counts";
    if (st.zs.valid() && st.zs.samples != n) return "targets of different sample counts";
    if (n <= 1u) return nullptr;
    if (d->gen == GcnGen::kSi) return "multisampling on SI";
    if ((st.rs.flags & abi::kPipeRsMultisample) && st.ms.alpha_to_one) return "alpha to one";
    if ((st.rs.flags & abi::kPipeRsMultisample) && st.ms.alpha_to_coverage && st.fs &&
        (gcn_sh(st.fs)->writes_depth || gcn_sh(st.fs)->writes_mask))
        return "alpha to coverage with a depth or sample mask output";
    return nullptr;
}

// Raster state the draw would not follow
const char* raster_refusal(const P::State& st, abi::PipePrim p, const GcnPipeShader* fs) {
    const uint32_t f = st.rs.flags;
    (void)fs;
    if ((f & abi::kPipeRsPointSmooth) && point_raster(st, p)) return "smooth points";
    if ((f & abi::kPipeRsLineSmooth) && line_raster(st, p)) return "smooth lines";
    return nullptr;
}

bool pipe_draw_supported_hook(FbDev* self, const P::State& st, const P::Draw& dr) {
    GcnDev* d = gcn_dev(self);
    if (!d->ring_ready) return no(d, "no command ring");
    if (!st.vs || !st.fs) return no(d, "program pair");
    if (dr.instances == 0u) return no(d, "no instances");
    bool prim_ok = false;
    (void)map_prim(dr.prim, &prim_ok);
    if (!prim_ok) return no(d, "primitive", pipe_ev(dr.prim));
    if (dr.indexed && st.ib.index_bytes != 1u && st.ib.index_bytes != 2u && st.ib.index_bytes != 4u)
        return no(d, "index size", st.ib.index_bytes);
    if (dr.indexed && st.ib.index_bytes == 1u && d->gen < GcnGen::kVi && dr.count * 2u > d->vb_pool_bytes / 4u)
        return no(d, "8-bit indices to widen", dr.count);
    if (st.ncolor > kPipeMaxTargets) return no(d, "colour targets", st.ncolor);

    for (uint32_t i = 0u; i < st.ncolor; ++i)
        if (st.color[i].valid() && !col_layered_ok(d, st.color[i]))
            return no(d, st.color[i].samples > 1u ? "multisampled colour target layout" : "layered colour target layout", i);
    if (st.zs.valid() && (st.zs.layers > 1u || st.zs.samples > 1u) && !zs_layered_ok(d, st.zs))
        return no(d, "layered depth target layout");
    if (const char* why = samples_refusal(d, st)) return no(d, why);
    bool logic_mixed = false;
    (void)logic_rop3(st, &logic_mixed);
    if (logic_mixed) return no(d, "logic op with targets it does not apply to");
    if (st.so.nbuf) { // VGT writes points, lines and triangles; strips decompose, the others are not captured
        if (!st.gs && !st.tes && (dr.prim == abi::PipePrim::kLineLoop || dr.prim >= abi::PipePrim::kQuads))
            return no(d, "stream output primitive", pipe_ev(dr.prim));
        for (uint32_t b = 0u; b < st.so.nbuf; ++b) {
            const P::StreamBuffer& sb = st.so.buf[b];
            if ((sb.mem.vram & 3u) || (sb.stride & 3u) || sb.mem.size >= 0x80000000u) return no(d, "stream output buffer", b);
            if (st.so.append && !so_appendable(d, sb.mem.vram)) return no(d, "stream output appended to nothing");
            for (uint32_t k = 0u; k < b; ++k) // one position slot each
                if (st.so.buf[k].mem.vram < sb.mem.vram + sb.mem.size && sb.mem.vram < st.so.buf[k].mem.vram + st.so.buf[k].mem.size)
                    return no(d, "stream output buffers overlapping", b);
        }
    }
    DrawShaders dsh;
    if (!draw_shaders(d, st, dr.prim, dsh)) return false;
    const GcnPipeShader* vs = dsh.vs;
    const abi::PipePrim rprim = dsh.tes ? tes_prim(*dsh.tes->tio) : dr.prim; // what the VS stage passes on
    for (uint32_t i = 0u; i < st.ncolor; ++i) {
        const P::Surface cs = col_linear(d, st.color[i]);
        if (cs.valid() && (!map_cb_fmt(cs.fmt).valid || map_cb_fmt(cs.fmt).internal))
            return no(d, "colour target format", pipe_ev(cs.fmt));
    }
    const GcnPipeShader* fs = fs_for_targets(d, gcn_sh(st.fs), st, rprim);
    if (!fs) return false;
    if (const char* why = raster_refusal(st, rprim, fs)) return no(d, why);
    if (dual_src(st)) { // the second colour takes MRT1, target 1's slot
        // a shader without colours draws nothing (CB_TARGET_MASK 0)
        if (fs->dual_src ? !(fs->mrt_mask & 2u) : (fs->mrt_mask & 1u) || fs->writes_color1)
            return no(d, "dual-source blending export");
        for (uint32_t i = 1u; i < st.ncolor; ++i)
            if (st.color[i].valid()) return no(d, "dual-source blending with several targets");
    }
    for (uint32_t i = 1u; i < st.ncolor; ++i)
        if (st.color[i].valid() && cb_blend(st.blend[i]).dual_source()) return no(d, "dual-source blending on target", i);
    // SPI_TMPRING_SIZE WAVESIZE: 13 bits of 1 KiB per wave
    auto too_big = [](const GcnPipeShader* sh) {
        return sh->uses_scratch && uint64_t{sh->scratch_lane_bytes} * 64u > 0x1FFFu * 1024u - 1024u;
    };
    const GcnPipeShader* const stages[6] = {dsh.vx, dsh.gs, vs, fs, dsh.ls, dsh.hs};
    for (const GcnPipeShader* sh : stages)
        if (sh && too_big(sh)) return no(d, "scratch space", sh->scratch_lane_bytes);
    TessLayout tl;
    if (dsh.hs && (!tess_layout(d, dsh.hs, st.patch_vertices, dsh.hs->uses_tess_primid || dsh.tes->uses_tess_primid, tl)))
        return no(d, "tessellation layout", st.patch_vertices);
    if ((st.rs.clip_mask & ~uint32_t(vs->clip_dist_mask)) != 0u) return no(d, "clip planes", st.rs.clip_mask);
    for (uint32_t i = 0u; i < st.ncolor; ++i) {
        const P::Surface cs = col_linear(d, st.color[i]);
        GcnTexLevel tl;
        if (!cs.valid()) continue;
        if (col_layout(cs) && !col_tiled_level(d, cs, tl)) return no(d, "colour target layout", i);
        if ((cs.mem.vram & 255u) != 0u) return no(d, "colour target alignment");
    }

    if (st.zs.valid() && (st.ds.depth_test || st.ds.depth_write || st.ds.stencil)) {
        GcnZsLayout l;
        uint32_t val = FbDev::kPipeNoReasonVal;
        if (const char* why = zs_refusal(d, st.zs, l, val)) return no(d, why, val);
        if (st.ds.stencil && !l.stencil) return no(d, "stencil without a stencil plane", pipe_ev(st.zs.fmt));
    }

    for (uint32_t i = 0u; i < st.nattrib; ++i) {
        if (st.attrib[i].location >= 16u) return no(d, "vertex attribute location", st.attrib[i].location);
        if (!map_vtx_fmt(st.attrib[i].fmt).valid) return no(d, "vertex attribute format", pipe_ev(st.attrib[i].fmt));
        const uint32_t slot = st.attrib[i].slot;
        if (slot >= P::kMaxVertexBuffers) return no(d, "vertex buffer slot", slot);
    }

    return tex_stage_ok(d, st, 0u, dsh.vx) && tex_stage_ok(d, st, 1u, fs) && (!dsh.gs || tex_stage_ok(d, st, P::kStageGs, dsh.gs));
}

// Constant buffer V# table of a stage (kPipeMaxCbufs x 4 dwords)
uint64_t build_cbuf_table(GcnDev* d, const P::State& st, uint32_t stg, uint32_t mask) {
    if (mask == 0u) return 0u;
    volatile uint32_t* ctab = nullptr;
    const uint64_t ctab_mc = gcn_alloc_vb(d, kPipeMaxCbufs * 4u * 4u, &ctab);
    for (uint32_t i = 0u; i < kPipeMaxCbufs * 4u; ++i) ctab[i] = 0u;
    const uint8_t swz[4] = {4u, 5u, 6u, 7u};
    for (uint32_t b = 0u; b < kPipeMaxCbufs; ++b) {
        if (!((mask >> b) & 1u)) continue;
        const P::CBuf& cb = st.cb[stg][b];
        if (cb.bytes == 0u) continue;
        uint64_t mc = 0u;
        if (cb.cpu) {
            const uint32_t sz = (cb.bytes + 15u) & ~15u;
            volatile uint32_t* dst = nullptr;
            mc = gcn_alloc_vb(d, sz, &dst);
            auto* dst8 = reinterpret_cast<volatile uint8_t*>(dst);
            for (uint32_t i = 0u; i < cb.bytes; ++i) dst8[i] = cb.cpu[i];
            for (uint32_t i = cb.bytes; i < sz; ++i) dst8[i] = 0u;
        } else if (cb.mem.size > 0u) {
            mc = d->vram_mc_base + cb.mem.vram;
        }
        if (mc != 0u) {
            write_vsharp(ctab + b * 4u, mc, 0u, cb.bytes, kGcnBufFmt32_32_32_32, kGcnBufNumFloat, swz);
        }
    }
    return ctab_mc;
}

// Rows of the draw's target: the first colour target, else the depth target
uint32_t target_rows(const P::State& st) {
    for (uint32_t i = 0u; i < st.ncolor && i < kPipeMaxTargets; ++i)
        if (st.color[i].valid()) return st.color[i].height;
    return st.zs.valid() ? st.zs.height : 0u;
}

// Texture T# + sampler S# table of a stage (8 x 12 dwords)
// The scratch V# follows the units (swizzled, 4-byte elements, INDEX_STRIDE 64, ADD_TID as radeonsi/ACO;
// DATA_FORMAT is part of the stride with ADD_TID on GFX8 and stays 0)
// The FS stipple V# and rows follow: row r for target rows y % 32 == r, bit i for x % 32 == i
// Border colours (radeonsi si_translate_border_color): S# word 3 with TRANS_BLACK, OPAQUE_BLACK or OPAQUE_WHITE,
// else REGISTER with the colour's entry in the table, which grows by doubling up to the hardware's 4096 entries
bool wrap_border(abi::PipeWrap w, bool linear) {
    return w == abi::PipeWrap::kClampToBorder || (linear && w == abi::PipeWrap::kClamp);
}
uint32_t border_word(GcnDev* d, const P::Sampler& s) {
    const bool lin = s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear;
    if (!wrap_border(s.wrap[0], lin) && !wrap_border(s.wrap[1], lin) && !wrap_border(s.wrap[2], lin)) return 0u;
    const float* c = s.border;
    if (c[0] == 0.0f && c[1] == 0.0f && c[2] == 0.0f && (c[3] == 0.0f || c[3] == 1.0f)) return c[3] == 0.0f ? 0u : 1u << 30;
    if (c[0] == 1.0f && c[1] == 1.0f && c[2] == 1.0f && c[3] == 1.0f) return 2u << 30;
    GcnBorder b;
    for (uint32_t k = 0u; k < 4u; ++k) b.c[k] = f32_bits(c[k]);
    uint32_t i = 0u;
    while (i < d->bc.size() && __builtin_memcmp(d->bc[i].c, b.c, sizeof b.c)) ++i;
    if (i == d->bc.size()) {
        if (i >= kGcnMaxBorders || !d->base.vram_take) return 0u;
        if (i >= d->bc_cap) {
            const uint32_t cap = d->bc_cap ? d->bc_cap * 2u : 64u;
            uint64_t off = 0;
            if (!d->base.vram_take(&d->base, uint64_t{cap} * sizeof(GcnBorder), 256u, off)) return 0u;
            volatile uint32_t* t = reinterpret_cast<volatile uint32_t*>(d->base.pixels) + off / 4u;
            for (uint32_t e = 0u; e < i; ++e)
                for (uint32_t k = 0u; k < 4u; ++k) t[e * 4u + k] = abi::cpu_to_le32(d->bc[e].c[k]);
            if (d->bc_cap) { // draws in flight read the old table
                if (d->ring_ready) gcn_wait_idle(&d->base);
                if (d->base.vram_give) d->base.vram_give(&d->base, d->bc_off, uint64_t{d->bc_cap} * sizeof(GcnBorder));
            }
            d->bc_off = off, d->bc_cap = cap;
        }
        if (!d->bc.push(b)) return 0u;
        volatile uint32_t* t = reinterpret_cast<volatile uint32_t*>(d->base.pixels) + d->bc_off / 4u + i * 4u;
        for (uint32_t k = 0u; k < 4u; ++k) t[k] = abi::cpu_to_le32(b.c[k]);
    }
    return 3u << 30 | i;
}
// TA_BC_BASE_ADDR of draws, TA_CS_BC_BASE_ADDR of dispatches once a table exists
template <typename Emit>
void emit_border_base(const GcnDev* d, bool compute, Emit&& emit) {
    if (!d->bc_cap) return;
    const uint64_t mc = d->vram_mc_base + d->bc_off;
    const uint32_t v[2] = {static_cast<uint32_t>(mc >> 8), static_cast<uint32_t>(mc >> 40)};
    if (!compute) pm4_set_context_reg_seq(emit, kCtxTaBcBaseAddr, v, d->gen == GcnGen::kSi ? 1u : 2u);
    else if (d->gen == GcnGen::kSi) pm4_set_config_reg(emit, kCfgTaCsBcBaseAddrSi, v[0]);
    else pm4_set_uconfig_reg(emit, kUcTaCsBcBaseAddr, v[0]), pm4_set_uconfig_reg(emit, kUcTaCsBcBaseAddr + 4u, v[1]);
}

uint64_t build_tex_table(GcnDev* d, const P::State& st, uint32_t stg, uint32_t mask, bool scratch, bool stipple = false,
                         uint32_t sbuf_mask = 0u, uint64_t img_mc = 0u) {
    if (mask == 0u && !scratch && !stipple && sbuf_mask == 0u && img_mc == 0u) return 0u;
    volatile uint32_t* ttab = nullptr;
    const uint64_t ttab_mc = gcn_alloc_vb(d, kGcnTexTableDw * 4u, &ttab);
    for (uint32_t i = 0u; i < kGcnTexTableDw; ++i) ttab[i] = 0u;
    if (stipple) { // ABI rows count from the bottom with kPipeRsFragCoordLowerLeft, bit 31 first
        const bool ll = st.rs.flags & abi::kPipeRsFragCoordLowerLeft;
        const uint32_t h = target_rows(st);
        for (uint32_t r = 0u; r < 32u; ++r) {
            const uint32_t w = st.rs.poly_stipple[(ll ? h - 1u - r : r) & 31u];
            uint32_t rev = 0u;
            for (uint32_t b = 0u; b < 32u; ++b) rev |= (w >> (31u - b) & 1u) << b;
            ttab[kGcnStippleRowsDw + r] = abi::cpu_to_le32(rev);
        }
        const uint8_t swz[4] = {4u, 0u, 0u, 0u};
        write_vsharp(ttab + kGcnStippleDescDw, ttab_mc + kGcnStippleRowsDw * 4u, 0u, 32u * 4u, kGcnBufFmt32,
                     kGcnBufNumUint, swz);
    }
    // Storage buffers of a graphics stage: a table of raw dword V#s clamped to the bound ranges, up to the highest used
    if (sbuf_mask) {
        const uint32_t nb = 32u - static_cast<uint32_t>(__builtin_clz(sbuf_mask));
        volatile uint32_t* sv = nullptr;
        const uint64_t sv_mc = gcn_alloc_vb(d, nb * 16u, &sv);
        for (uint32_t b = 0u; b < nb; ++b) {
            const P::Mem& m = st.gfx_sbuf[stg][b];
            for (uint32_t k = 0u; k < 4u; ++k) sv[b * 4u + k] = 0u;
            if (!((sbuf_mask >> b) & 1u) || m.size == 0u) continue;
            const uint8_t swz[4] = {4u, 5u, 6u, 7u};
            const uint32_t n = static_cast<uint32_t>(m.size > 0xFFFFFFFCu ? 0xFFFFFFFCu : m.size & ~uint64_t{3});
            write_vsharp(sv + b * 4u, d->vram_mc_base + m.vram, 0u, n, kGcnBufFmt32, kGcnBufNumFloat, swz);
        }
        ttab[kGcnGfxSbufPtrDw] = abi::cpu_to_le32(static_cast<uint32_t>(sv_mc));
        ttab[kGcnGfxSbufPtrDw + 1u] = abi::cpu_to_le32(static_cast<uint32_t>(sv_mc >> 32));
    }
    ttab[kGcnGfxImgPtrDw] = abi::cpu_to_le32(static_cast<uint32_t>(img_mc));
    ttab[kGcnGfxImgPtrDw + 1u] = abi::cpu_to_le32(static_cast<uint32_t>(img_mc >> 32));
    if (scratch) {
        const uint64_t va = d->vram_mc_base + d->scratch_off;
        volatile uint32_t* v = ttab + kGcnScratchDescDw;
        v[0] = abi::cpu_to_le32(static_cast<uint32_t>(va));
        v[1] = abi::cpu_to_le32(static_cast<uint32_t>(va >> 32) | 1u << 31); // SWIZZLE_ENABLE
        v[2] = abi::cpu_to_le32(0xFFFFFFFFu);
        const uint32_t fmt = d->gen == GcnGen::kVi ? 0u : (kGcnBufNumFloat << 12) | (kGcnBufFmt32 << 15);
        v[3] = abi::cpu_to_le32(fmt | 1u << 19 | 3u << 21 | 1u << 23); // ELEMENT_SIZE 4, INDEX_STRIDE 64, ADD_TID
    }
    for (uint32_t u = 0u; u < kPipeMaxUnits; ++u) {
        if (!((mask >> u) & 1u)) continue;
        const P::TexBinding& tb = st.tex[stg][u];
        if (!tb.bound() || tb.tex.width == 0u || tb.tex.height == 0u) continue;
        if (tb.tex.target == abi::PipeTexTarget::kBuffer) { // V# of typed loads by element index
            const VtxFmtDesc bf = map_img_fmt(tb.tex.fmt);
            uint8_t swz[4];
            for (uint32_t k = 0u; k < 4u; ++k) swz[k] = compose_swz(bf.swz, tb.tex.swizzle[k]);
            write_vsharp(ttab + gcn_tex_dw(u), d->vram_mc_base + tb.tex.mem.vram, P::fmt_info(tb.tex.fmt).bytes,
                         tb.tex.width, bf.data_fmt, bf.num_fmt, swz);
            continue;
        }
        // stencil views sample the STENCIL_8 plane as 8-bit uint, at the depth's pitch and tile mode as the DB keeps it
        const bool zs_plane = (tb.tex.driver_zs || tb.tex.driver_layout) && P::fmt_has_stencil(tb.tex.fmt);
        const ImgFmtDesc tf = map_tex_fmt(tb.tex.stencil ? P::PipeFmt::kR8Uint
                                          : zs_plane && tb.tex.fmt == P::PipeFmt::kZ32FloatS8X24Uint ? P::PipeFmt::kZ32Float
                                                                                                    : tb.tex.fmt);
        if (!tf.valid) continue;

        const uint32_t depth = tb.tex.depth > 0u ? tb.tex.depth : 1u; // 3D slices or stored layers
        // Linear rows of elements (texels, or 4x4 blocks), the T# PITCH in texels
        const uint32_t blk = tex_blk(tb.tex.fmt), ew = (tb.tex.width + blk - 1u) / blk;
        const uint32_t eh = (tb.tex.height + blk - 1u) / blk;
        const uint32_t src_stride = tb.tex.pitch ? tb.tex.pitch : ew * tf.bpp;
        uint32_t pitch_px = src_stride / tf.bpp;
        uint64_t tex_mc = d->vram_mc_base + tb.tex.mem.vram;
        // DB layout: tile index 0, pitch in 8x8 tiles (Mesa ac_tile_mode_index). Depth textures the shaders
        // sample (pitch 0) take level 0 of their layout and the mip chain the texture unit pow2-pads
        MsView mv;
        const bool ms = tb.tex.samples > 1u && ms_tex_view(d, tb.tex, mv); // checked by tex_stage_ok
        const bool zs_chain = !ms && tb.tex.driver_layout && P::fmt_info(tb.tex.fmt).kind == P::kDepth;
        const bool db_tiled = tb.tex.driver_zs || zs_chain;
        // Colour chains: level 0 and its pitch, the texture unit finds the other levels (POW2_PAD)
        GcnTexLevel cl;
        const bool col_drv = !ms && tb.tex.driver_layout && !zs_chain && col_chain_level(d, tb.tex, 0u, 0u, cl);
        const bool chain = zs_chain || col_drv;
        uint32_t base_lvl = 0u, last_lvl = 0u;
        if (col_drv) pitch_px = cl.base_pitch_px, tex_mc += cl.off;
        if (chain) {
            last_lvl = tb.tex.max_level < tb.tex.levels - 1u ? tb.tex.max_level : tb.tex.levels - 1u;
            base_lvl = tb.tex.base_level < last_lvl ? tb.tex.base_level : last_lvl;
        }
        GcnZsLayout zl;
        if (db_tiled && !tb.tex.pitch &&
            (zs_chain ? gcn_zs_level(tb.tex.fmt, tb.tex.width, tb.tex.height, tb.tex.levels, 0u, zl, depth)
                      : gcn_zs_layout(tb.tex.fmt, tb.tex.width, tb.tex.height, 0u, zl))) {
            pitch_px = zl.pitch_px;
            if (tb.tex.stencil) tex_mc += zl.s_off;
        }
        if (db_tiled) pitch_px = (pitch_px + 7u) & ~7u;
        // LINEAR_GENERAL needs its row pitch and a 256-byte base alignment
        const uint32_t align_px = lin_pitch_align(tf.bpp);
        if (ms) tex_mc = mv.mc, pitch_px = mv.pitch, last_lvl = static_cast<uint32_t>(__builtin_ctz(tb.tex.samples));
        if (!ms && !db_tiled && !col_drv && ((pitch_px & (align_px - 1u)) != 0u || (tb.tex.mem.vram & 255u) != 0u)) {
            const uint32_t apitch = (ew + align_px - 1u) & ~(align_px - 1u);
            const uint32_t total_rows = eh * depth;
            const uint32_t need = apitch * total_rows * tf.bpp;
            const uint32_t row_bytes = ew * tf.bpp;
            const volatile uint8_t* src8 =
                total_rows ? gcn_mem_cpu(d, tb.tex.mem.vram, uint64_t{src_stride} * (total_rows - 1u) + row_bytes) : nullptr;
            if (need <= (d->vb_pool_bytes >> 2) && src8) {
                d->vb_write_off = (d->vb_write_off + 255u) & ~255u;
                volatile uint32_t* scratch = nullptr;
                tex_mc = gcn_alloc_vb(d, need, &scratch);
                const uint32_t dst_stride = apitch * tf.bpp;
                // Copied in ring order after the draws and blits that may still write the texels: CP DMA rows, or
                // the CPU once the GPU is idle
                gcn_pipe_flush_rt(d);
                const uint64_t src_mc = d->vram_mc_base + tb.tex.mem.vram;
                bool dma = !((row_bytes | src_stride | src_mc) & 3u);
                for (uint32_t y = 0u; dma && y < total_rows; ++y)
                    dma = gcn_emit_dma_copy(d, tex_mc + uint64_t{y} * dst_stride, src_mc + uint64_t{y} * src_stride, row_bytes);
                if (!dma) {
                    gcn_wait_idle(&d->base);
                    auto* dst8 = reinterpret_cast<volatile uint8_t*>(scratch);
                    for (uint32_t y = 0u; y < total_rows; ++y)
                        for (uint32_t x = 0u; x < row_bytes; ++x) dst8[size_t{y} * dst_stride + x] = src8[size_t{y} * src_stride + x];
                }
                pitch_px = apitch;
            }
        }

        const uint8_t s0 = compose_swz(tf.swz, tb.tex.swizzle[0]);
        const uint8_t s1 = compose_swz(tf.swz, tb.tex.swizzle[1]);
        const uint8_t s2 = compose_swz(tf.swz, tb.tex.swizzle[2]);
        const uint8_t s3 = compose_swz(tf.swz, tb.tex.swizzle[3]);
        const uint32_t hw_type = img_type(tb.tex);
        // Arrays: DEPTH counts the stored layers (cubes for TYPE CUBE), BASE_ARRAY..LAST_ARRAY the view's
        // (si_make_texture_descriptor; cube views keep LAST_ARRAY = BASE_ARRAY)
        const bool is3d = hw_type == kGcnImgType3D, cube = hw_type == kGcnImgTypeCube;
        const uint32_t first = is3d ? 0u : tb.tex.first_layer;
        const uint32_t last = is3d || tb.tex.target == abi::PipeTexTarget::kCube ? first
                              : first + P::view_layers(tb.tex) - 1u;
        const uint32_t t_depth = cube ? (depth / 6u ? depth / 6u : 1u) : depth;

        volatile uint32_t* t = ttab + gcn_tex_dw(u);
        const uint64_t base256 = tex_mc >> 8;
        // debug (set tex_nobc 1): compressed textures sample their blocks as 32-bit channels
        const bool nobc = d->dbg_nobc && P::fmt_info(tb.tex.fmt).compressed;
        const uint32_t t_fmt = !nobc ? tf.data_fmt : P::fmt_info(tb.tex.fmt).bytes == 8u ? kGcnImgFmt32_32
                                                                                          : kGcnImgFmt32_32_32_32;
        const uint32_t t_w = nobc ? (tb.tex.width + 3u) / 4u : tb.tex.width;
        const uint32_t t_h = nobc ? (tb.tex.height + 3u) / 4u : tb.tex.height;
        t[0] = abi::cpu_to_le32(static_cast<uint32_t>(base256 & 0xFFFFFFFFu));
        t[1] = abi::cpu_to_le32(static_cast<uint32_t>((base256 >> 32) & 0xFFu) |
                                ((t_fmt & 0x3Fu) << 20) |
                                ((nobc ? kGcnImgNumUint : tf.num_fmt & 0xFu) << 26));
        t[2] = abi::cpu_to_le32(((t_w - 1u) & 0x3FFFu) | (((t_h - 1u) & 0x3FFFu) << 14) |
                                4u << 28); // PERF_MOD 4, radeonsi's value
        t[3] = abi::cpu_to_le32(static_cast<uint32_t>(s0) |
                                (static_cast<uint32_t>(s1) << 3) |
                                (static_cast<uint32_t>(s2) << 6) |
                                (static_cast<uint32_t>(s3) << 9) | (base_lvl << 12) | (last_lvl << 16) |
                                // TILING_INDEX: 2D for multisampled, 1D depth for DB layouts, level 0's of colour chains
                                // (compressed 2D or 1D thin, else LINEAR_ALIGNED), else LINEAR_GENERAL; LAST_LEVEL
                                // log2 samples for multisampled
                                ((ms ? mv.tile : db_tiled ? kGcnDbTileModeIndex : col_drv ? cl.tile_index
                                  : kGcnTileLinearGeneral) << 20) |
                                ((chain && tb.tex.levels > 1u ? 1u : 0u) << 25) | // POW2_PAD: stored mip chains
                                (hw_type << 28));  // TYPE: SQ_RSRC_IMG_*
        t[4] = abi::cpu_to_le32(((t_depth - 1u) & 0x1FFFu) | (((pitch_px * (nobc ? 1u : blk) - 1u) & 0x3FFFu) << 13));
        t[5] = abi::cpu_to_le32((first & 0x1FFFu) | ((last & 0x1FFFu) << 13)); // BASE_ARRAY, LAST_ARRAY
        t[6] = 0u;
        t[7] = 0u;

        // Sampler S# (4 dwords)
        volatile uint32_t* sm = t + 8u;
        const uint32_t cl_x = map_wrap(tb.samp.wrap[0]);
        const uint32_t cl_y = map_wrap(tb.samp.wrap[1]);
        const uint32_t cl_z = map_wrap(tb.samp.wrap[2]);
        // anisotropy as radeonsi: ratio log2 (1x..16x), ANISO_POINT / ANISO_BILINEAR filters, PERF_MIP ratio + 6
        const uint32_t an = tb.samp.max_aniso;
        const uint32_t ratio = an < 2u ? 0u : an < 4u ? 1u : an < 8u ? 2u : an < 16u ? 3u : 4u;
        const uint32_t aniso_f = an > 1u ? 2u : 0u;
        const uint32_t mag_f = ((tb.samp.mag == abi::PipeFilter::kLinear) ? 1u : 0u) | aniso_f;
        const uint32_t min_f = ((tb.samp.min == abi::PipeFilter::kLinear) ? 1u : 0u) | aniso_f;
        const uint32_t cmp_f = (tb.samp.compare != abi::kPipeNone)
                                   ? map_cmp(static_cast<abi::PipeCompare>(tb.samp.compare)) : 0u;
        sm[0] = abi::cpu_to_le32(cl_x | (cl_y << 3) | (cl_z << 6) | (cmp_f << 12) | // DEPTH_COMPARE_FUNC
                                 (tb.samp.unnormalized ? (1u << 15) : 0u) |        // FORCE_UNNORMALIZED
                                 (tb.samp.cube_faces ? (1u << 28) : 0u) |          // DISABLE_CUBE_WRAP
                                 ratio << 9 | (ratio >> 1) << 16 | ratio << 21);   // MAX_ANISO_RATIO, THRESHOLD, BIAS
        // LOD clamp (u4.8) and MIP_FILTER (NONE / POINT / LINEAR) for mip chains; others sample level 0
        auto lod8 = [](float v) { return v > 0.0f ? (v < 15.0f ? static_cast<uint32_t>(v * 256.0f) : 15u << 8) : 0u; };
        const uint32_t mip_f = !last_lvl || tb.samp.mip == abi::PipeMipFilter::kNone ? 0u
                               : tb.samp.mip == abi::PipeMipFilter::kNearest       ? 1u : 2u;
        sm[1] = abi::cpu_to_le32((last_lvl ? lod8(tb.samp.min_lod) | (lod8(tb.samp.max_lod) << 12) : 0u) |
                                 (ratio ? (ratio + 6u) << 24 : 0u)); // PERF_MIP
        // LOD_BIAS s5.8 within [-16, 16] (as radeonsi on GFX6-8)
        const float lb = tb.samp.lod_bias;
        const float bias = !(lb > -16.0f) ? (lb == lb ? -16.0f : 0.0f) : lb > 16.0f ? 16.0f : lb;
        const uint32_t bias8 = static_cast<uint32_t>(static_cast<int32_t>(bias * 256.0f)) & 0x3FFFu;
        // GFX8 ANISO_OVERRIDE: single-level textures filter without anisotropy (radeonsi's default)
        sm[2] = abi::cpu_to_le32(bias8 | (mag_f << 20) | (min_f << 22) | (mip_f << 26) |
                                 (d->gen == GcnGen::kVi ? 1u << 31 : 0u));
        sm[3] = abi::cpu_to_le32(border_word(d, tb.samp));
    }
    if (stg == 1u) for (uint32_t i = 0u; i < 24u; ++i) d->dbg_tex[i] = ttab[i]; // T# and S# of units 0, 1 for ctl
    return ttab_mc;
}

// Stream output around a draw (radeonsi si_emit_streamout_begin / _end for GFX6-8): the VGT's offsets start at
// each range or, appending, after the last vertex written there, and are stored after the draw
constexpr uint32_t kSoDwords = 2u * 12u + 2u * 4u + abi::kPipeMaxStreamBuffers * 19u; // 2 flushes, configs, buffers
constexpr uint32_t kGsDwords = 160u; // ring sizes, ES and GS programs, VGT geometry state and its reset
constexpr uint32_t kTessDwords = 96u; // ring registers, LS and HS programs, VGT tessellation state
template <typename Emit>
void so_flush(GcnDev* d, Emit&& emit) {
    if (d->gen == GcnGen::kSi) pm4_set_config_reg(emit, kCfgCpStrmoutCntlSi, 0u);
    else pm4_set_uconfig_reg(emit, kUcCpStrmoutCntl, 0u);
    emit(pm4_type3(kPm4EventWrite, 1u));
    emit(kEventSoVgtStreamoutFlush);
    pm4_wait_reg_mem(emit, 3u /*EQUAL, register*/, (d->gen == GcnGen::kSi ? kCfgCpStrmoutCntlSi : kUcCpStrmoutCntl) >> 2,
                     0u, 1u, 1u, 4u); // OFFSET_UPDATE_DONE
}
template <typename Emit>
void so_begin(GcnDev* d, const P::State& st, const uint64_t* pos, Emit&& emit) {
    so_flush(d, emit);
    uint32_t cfg[2] = {0xFu, 0u}; // STREAMOUT_0..3_EN, RAST_STREAM 0; STREAM_n_BUFFER_EN of the buffers' streams
    for (uint32_t b = 0u; b < st.so.nbuf; ++b) cfg[1] |= 1u << (st.so.buf[b].stream * 4u + b);
    pm4_set_context_reg_seq(emit, kCtxVgtStrmoutConfig, cfg, 2u);
    for (uint32_t b = 0u; b < st.so.nbuf; ++b) {
        const P::StreamBuffer& sb = st.so.buf[b];
        const uint32_t sz[2] = {static_cast<uint32_t>(sb.mem.size >> 2), sb.stride >> 2}; // dwords
        pm4_set_context_reg_seq(emit, kCtxVgtStrmoutBufferSize0 + b * 16u, sz, 2u);
        const uint64_t mc = d->vram_mc_base + pos[b];
        emit(pm4_type3(kPm4StrmoutBufferUpdate, 5u));
        if (st.so.append) {
            emit(b << 8 | 1u << 7 | 2u << 1); // SELECT_BUFFER, DATA_TYPE bytes, OFFSET_FROM_MEM
            emit(0u), emit(0u);
            emit(static_cast<uint32_t>(mc)), emit(static_cast<uint32_t>(mc >> 32));
        } else {
            emit(b << 8 | 1u << 7); // OFFSET_FROM_PACKET: the start
            emit(0u), emit(0u), emit(0u), emit(0u);
        }
    }
}
template <typename Emit>
void so_end(GcnDev* d, const P::State& st, const uint64_t* pos, Emit&& emit) {
    so_flush(d, emit);
    for (uint32_t b = 0u; b < st.so.nbuf; ++b) {
        const uint64_t mc = d->vram_mc_base + pos[b];
        emit(pm4_type3(kPm4StrmoutBufferUpdate, 5u));
        emit(b << 8 | 1u << 7 | 3u << 1 | 1u); // OFFSET_NONE, STORE_BUFFER_FILLED_SIZE
        emit(static_cast<uint32_t>(mc)), emit(static_cast<uint32_t>(mc >> 32));
        emit(0u), emit(0u);
        pm4_set_context_reg(emit, kCtxVgtStrmoutBufferSize0 + b * 16u, 0u);
    }
    const uint32_t cfg[2] = {0u, 0u};
    pm4_set_context_reg_seq(emit, kCtxVgtStrmoutConfig, cfg, 2u);
}

// Some colour or depth target has layers for the geometry shader to select
bool layered_targets(const P::State& st) {
    for (uint32_t i = 0u; i < st.ncolor; ++i)
        if (st.color[i].valid() && st.color[i].layers > 1u) return true;
    return st.zs.valid() && st.zs.layers > 1u;
}

// SPI_SHADER_PGM_* of a stage at lo: address, RSRC1 (VGPR and SGPR granules, FLOAT_MODE, DX10_CLAMP, extra
// bits), RSRC2
template <typename Emit>
void stage_program(GcnDev* d, uint32_t lo, const GcnPipeShader* sh, uint32_t rsrc1, uint32_t rsrc2, Emit&& emit) {
    const uint64_t mc = (d->vram_mc_base + sh->code_off) >> 8;
    const uint32_t vg = sh->num_vgprs ? (sh->num_vgprs - 1u) >> 2 : 0u, sg = sh->num_sgprs ? (sh->num_sgprs - 1u) >> 3 : 0u;
    const uint32_t pgm[4] = {static_cast<uint32_t>(mc), static_cast<uint32_t>(mc >> 32),
                             (vg & 0x3Fu) | (sg & 0xFu) << 6 | 0xC0u << 12 | 1u << 21 | rsrc1, rsrc2};
    pm4_set_sh_reg_seq(emit, lo, pgm, 4u);
}

// The legacy geometry pipeline (radeonsi GFX6-8): ES into the ESGS ring, GS from it into the GSVS ring, the copy
// shader in the VS stage; ring sizes change only after VS_PARTIAL_FLUSH and VGT_FLUSH
template <typename Emit>
void gs_program(GcnDev* d, const GcnPipeShader* es, const GcnPipeShader* gs, const uint32_t* es_ud, uint64_t gstab_mc,
                uint64_t gs_cb_mc, uint64_t gs_tex_mc, Emit&& emit, bool tess = false) {
    if (d->gs_rings_dirty) {
        emit(pm4_type3(kPm4EventWrite, 1u));
        emit(kEventVsPartialFlush | 4u << 8);
        emit(pm4_type3(kPm4EventWrite, 1u));
        emit(kEventVgtFlush);
        for (uint32_t i = 0u; i < 2u; ++i) { // ESGS, GSVS in 256-byte units
            const uint32_t sz = (i ? d->gsvs_bytes : d->esgs_bytes) >> 8;
            if (d->gen == GcnGen::kSi) pm4_set_config_reg(emit, kCfgVgtEsgsRingSizeSi + i * 4u, sz);
            else pm4_set_uconfig_reg(emit, kUcVgtEsgsRingSize + i * 4u, sz);
        }
        d->gs_rings_dirty = false;
    }
    // ES: VGPR_COMP_CNT 3 for INSTANCE_ID, USER_SGPR as the VS; the TES: u, v, rel patch (and the patch id),
    // OC_LDS_EN; GS: the GS table, its constants and textures
    const uint32_t eu = tess ? kGcnTesUserSgprs : kGcnVsUserSgprs;
    stage_program(d, kShSpiPgmLoEs, es, tess ? (es->tes_primid ? 3u : 2u) << 24 : es->uses_instance_id ? 3u << 24 : 0u,
                  eu << 1 | (es->uses_scratch ? 1u : 0u) | (tess ? 1u << 7 : 0u), emit);
    pm4_set_sh_reg_seq(emit, kShSpiUserDataEs0, es_ud, eu);
    stage_program(d, kShSpiPgmLoGs, gs, 0u, kGcnGsUserSgprs << 1 | (gs->uses_scratch ? 1u : 0u), emit);
    const uint32_t gs_ud[kGcnGsUserSgprs] = {
        static_cast<uint32_t>(gstab_mc), static_cast<uint32_t>(gstab_mc >> 32),
        static_cast<uint32_t>(gs_cb_mc), static_cast<uint32_t>(gs_cb_mc >> 32),
        static_cast<uint32_t>(gs_tex_mc), static_cast<uint32_t>(gs_tex_mc >> 32), 0u,
    };
    pm4_set_sh_reg_seq(emit, kShSpiUserDataGs0, gs_ud, kGcnGsUserSgprs);
    if (d->gen != GcnGen::kSi) { // CU_EN, WAVE_LIMIT as VS and PS
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Es, 0x003FFFFFu);
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Gs, 0x003FFFFFu);
    }

    const GcnGsInfo& gi = *gs->gsi;
    const uint32_t mv = gs->gs_max_vert, item = uint32_t{gs->gsvs_comps} * mv; // dwords per GS lane and stream
    // ES_EN REAL (tessellation: DS, after LS_EN, HS_EN and DYNAMIC_HS), GS_EN, VS_EN COPY_SHADER
    pm4_set_context_reg(emit, kCtxVgtShaderStagesEn,
                        (tess ? 1u | 1u << 2 | 1u << 3 | 1u << 8 : 2u << 3) | 1u << 5 | 2u << 6);
    // SCENARIO_G, CUT_MODE by the vertex count, ES_WRITE_OPTIMIZE and GS_WRITE_OPTIMIZE
    const uint32_t cut = mv <= 128u ? 3u : mv <= 256u ? 2u : mv <= 512u ? 1u : 0u;
    pm4_set_context_reg(emit, kCtxVgtGsMode, 3u | cut << 4 | 1u << 19 | 1u << 20);
    const uint32_t per[3] = {128u, 64u, 2u}; // GS_PER_ES, ES_PER_GS, GS_PER_VS
    pm4_set_context_reg_seq(emit, kCtxVgtGsPerEs, per, 3u);
    // the streams' regions of a GS lane, each with all outputs (radeonsi si_shader_gs)
    const uint32_t ns = gs->gs_streams;
    const uint32_t offs[3] = {item, item * (ns < 2u ? ns : 2u), item * (ns < 3u ? ns : 3u)};
    pm4_set_context_reg_seq(emit, kCtxVgtGsvsRingOffset1, offs, 3u);
    pm4_set_context_reg(emit, kCtxVgtGsOutPrimType,
                        gi.out_prim == S::GsPrim::kPoints ? 0u : gi.out_prim == S::GsPrim::kLines ? 1u : 2u);
    pm4_set_context_reg(emit, kCtxVgtEsgsRingItemsize, uint32_t{gs->esgs_slots} * 4u);
    pm4_set_context_reg(emit, kCtxVgtGsvsRingItemsize, item * ns);
    pm4_set_context_reg(emit, kCtxVgtGsMaxVertOut, mv);
    const uint32_t vitem[4] = {gs->gsvs_comps, ns >= 2u ? gs->gsvs_comps : 0u, ns >= 3u ? gs->gsvs_comps : 0u,
                               ns >= 4u ? gs->gsvs_comps : 0u};
    pm4_set_context_reg_seq(emit, kCtxVgtGsVertItemsize, vitem, 4u);
    const uint32_t inv = gi.invocations ? gi.invocations : 1u;
    pm4_set_context_reg(emit, kCtxVgtGsInstanceCnt, 1u | (inv < 127u ? inv : 127u) << 2);
}
// Tessellation (radeonsi GFX6-8): the rings, the LS with its LDS allocation and the HS, VGT_LS_HS_CONFIG and
// VGT_TF_PARAM of the TES; the stage enables follow the VS stage (or gs_program)
template <typename Emit>
void tess_program(GcnDev* d, const GcnPipeShader* ls, const GcnPipeShader* hs, const GcnTessIo& tes, const TessLayout& tl,
                  const uint32_t* ls_ud, const uint32_t* hs_ud, Emit&& emit) {
    if (d->tess_rings_dirty) {
        emit(pm4_type3(kPm4EventWrite, 1u));
        emit(kEventVsPartialFlush | 4u << 8);
        emit(pm4_type3(kPm4EventWrite, 1u));
        emit(kEventVgtFlush);
        // OFFCHIP_BUFFERING: workgroups (GFX8: minus 1), OFFCHIP_GRANULARITY 8K dwords (Hawaii 4K); TF ring dwords
        const uint32_t param = (d->hs_offchip_wg - (d->gen == GcnGen::kVi ? 1u : 0u)) | (gcn_hawaii(d) ? 1u << 9 : 0u);
        const uint64_t tf = d->vram_mc_base + d->tess_off + d->tess_bytes;
        if (d->gen == GcnGen::kSi) {
            pm4_set_config_reg(emit, kCfgVgtTfRingSizeSi, d->tf_bytes / 4u);
            pm4_set_config_reg(emit, kCfgVgtTfMemoryBaseSi, static_cast<uint32_t>(tf >> 8));
            pm4_set_config_reg(emit, kCfgVgtHsOffchipParamSi, param);
        } else {
            pm4_set_uconfig_reg(emit, kUcVgtTfRingSize, d->tf_bytes / 4u);
            pm4_set_uconfig_reg(emit, kUcVgtTfRingSize + 4u, param);
            pm4_set_uconfig_reg(emit, kUcVgtTfRingSize + 8u, static_cast<uint32_t>(tf >> 8));
        }
        d->tess_rings_dirty = false;
    }
    // LS: VGPR_COMP_CNT 1 for RelAutoIndex, 2 with INSTANCE_ID; LDS_SIZE in 256 (GFX6) or 512 byte granules. CIK
    // but Hawaii takes RSRC2_LS only when written twice with another LS register between (radeonsi)
    const uint32_t gran = d->gen == GcnGen::kSi ? 256u : 512u;
    const uint32_t rsrc2_ls = kGcnVsUserSgprs << 1 | (ls->uses_scratch ? 1u : 0u) | ((tl.lds + gran - 1u) / gran) << 7;
    if (d->gen == GcnGen::kCik && !gcn_hawaii(d)) pm4_set_sh_reg(emit, kShSpiPgmRsrc2Ls, rsrc2_ls);
    stage_program(d, kShSpiPgmLoLs, ls, (ls->uses_instance_id ? 2u : 1u) << 24, rsrc2_ls, emit);
    pm4_set_sh_reg_seq(emit, kShSpiUserDataLs0, ls_ud, kGcnVsUserSgprs);
    // HS: OC_LDS_EN, the layout user SGPRs
    stage_program(d, kShSpiPgmLoHs, hs, 0u, kGcnHsUserSgprs << 1 | (hs->uses_scratch ? 1u : 0u) | 1u << 7, emit);
    pm4_set_sh_reg_seq(emit, kShSpiUserDataHs0, hs_ud, kGcnHsUserSgprs);
    if (d->gen != GcnGen::kSi) { // CU_EN, WAVE_LIMIT as the other stages
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Ls, 0x003FFFFFu);
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Hs, 0x3Fu);
    }
    // NUM_PATCHES, HS_NUM_INPUT_CP, HS_NUM_OUTPUT_CP; SET_CONTEXT_REG index 2 from CIK on (radeonsi)
    const uint32_t cfg = tl.patches | tl.hs[5] << 8 | uint32_t{hs->hs_out_cp} << 14;
    emit(pm4_type3(kPm4SetContextReg, 2u));
    emit(((kCtxVgtLsHsConfig - kPm4ContextRegBase) >> 2) | (d->gen != GcnGen::kSi ? 2u << 28 : 0u));
    emit(cfg);
    // TYPE, PARTITIONING, TOPOLOGY (GL's counter-clockwise triangles are the VGT's clockwise ones, as v points down
    // there), DISTRIBUTION_MODE on GFX8 parts of several SEs: DONUTS on Tonga, TRAPEZOIDS on Fiji and Polaris
    const uint32_t type = tes.domain == S::Domain::kIsolines ? 0u : tes.domain == S::Domain::kTriangles ? 1u : 2u;
    const uint32_t part = tes.spacing == S::Spacing::kFractionalOdd ? 2u : tes.spacing == S::Spacing::kFractionalEven ? 3u : 0u;
    const uint32_t topo = tes.points ? 0u : tes.domain == S::Domain::kIsolines ? 1u : tes.ccw ? 2u : 3u;
    uint32_t dist = 0u;
    if (distributed_tess(d)) dist = dev_in(d, 0x6920u, 0x693Fu) ? 2u : 3u;
    pm4_set_context_reg(emit, kCtxVgtTfParam, type | part << 2 | topo << 5 | dist << 17);
    const uint32_t lv[2] = {0x42800000u, 0u}; // 64.0, 0.0
    pm4_set_context_reg_seq(emit, kCtxVgtHosMaxTessLevel, lv, 2u);
}

template <typename Emit>
void gs_reset(Emit&& emit) {
    pm4_set_context_reg(emit, kCtxVgtShaderStagesEn, 0u);
    pm4_set_context_reg(emit, kCtxVgtGsMode, 0u);
    pm4_set_context_reg(emit, kCtxVgtGsInstanceCnt, 0u);
}

// The draw's bottom-of-pipe fence, and its VRAM ranges for CPU writes without ring_write: what it reads, and its
// targets (written). Draws that store, stream out or count stay untracked; clean: no untracked work before it.
// Bytes of vertex buffer slot b that draw dr reads, from the start of its mem (bound offset): vertices or instances
// the draw uses times the stride, plus the attributes' extent; the whole bound size where the range is unknown
void vb_read_range(const P::State& st, const P::Draw& dr, uint32_t b, uint64_t& lo, uint64_t& hi) {
    const P::VertexBuffer& vb = st.vb[b];
    uint64_t ext = 0u;
    for (uint32_t i = 0u; i < st.nattrib; ++i)
        if (st.attrib[i].slot == b) {
            const uint64_t e = uint64_t{st.attrib[i].offset} + P::fmt_info(st.attrib[i].fmt).bytes;
            ext = e > ext ? e : ext;
        }
    lo = 0u, hi = vb.mem.size;
    int64_t first = 0, last = -1; // element indices read
    if (vb.divisor) {
        first = dr.base_instance, last = first + (dr.instances + vb.divisor - 1u) / vb.divisor - 1;
    } else if (!dr.indexed) {
        first = dr.first, last = first + int64_t{dr.count} - 1;
    } else if (dr.max_index != 0xffffffffu && dr.min_index <= dr.max_index) {
        first = int64_t{dr.base_vertex} + dr.min_index, last = int64_t{dr.base_vertex} + dr.max_index;
    } else {
        return;
    }
    if (first < 0 || last < first || !ext) return;
    lo = uint64_t(first) * vb.stride, hi = uint64_t(last) * vb.stride + ext;
    if (hi > vb.mem.size) hi = vb.mem.size;
    if (lo > hi) lo = hi;
}

void track_draw(GcnDev* d, const P::State& st, const P::Draw& dr, bool clean) {
    bool ok = gcn_track_fence(d) && clean && !st.so.nbuf && !st.gfx_stores && !st.count_samples && !st.count_prims;
    for (const auto& stage : st.gfx_sbuf)
        for (const P::Mem& m : stage) ok = ok && !m.size;
    for (const auto& stage : st.gfx_img)
        for (const P::Image& im : stage) ok = ok && !im.bound();
    auto add = [&](const P::Mem& m, bool write) {
        if (ok && m.size) ok = gcn_track_add(d, m.vram, m.vram + m.size, write);
    };
    for (uint32_t b = 0u; b < P::kMaxVertexBuffers; ++b) {
        if (!st.vb[b].mem.size) continue;
        uint64_t lo, hi;
        vb_read_range(st, dr, b, lo, hi);
        if (hi > lo) add({st.vb[b].mem.vram + lo, hi - lo}, false);
    }
    if (dr.indexed && st.ib.index_bytes) {
        const uint64_t lo = uint64_t{dr.first} * st.ib.index_bytes, n = uint64_t{dr.count} * st.ib.index_bytes;
        if (lo < st.ib.mem.size) add({st.ib.mem.vram + lo, n < st.ib.mem.size - lo ? n : st.ib.mem.size - lo}, false);
    }
    add(st.edge.mem, false);
    for (const auto& stage : st.cb)
        for (const P::CBuf& cb : stage) add(cb.mem, false);
    for (const auto& stage : st.tex)
        for (const P::TexBinding& tb : stage)
            if (tb.tex.fmt != P::PipeFmt::kNone) add(tb.tex.mem, false);
    for (uint32_t i = 0u; i < st.ncolor; ++i)
        if (st.color[i].valid()) add(st.color[i].mem, true);
    if (st.zs.valid()) add(st.zs.mem, true);
    gcn_track_done(d, ok);
}

// Before a CPU write of [lo, hi): the tracked operations that read the range have passed their fences; idle after
// untracked work or for a range the GPU writes (its data may still sit in the CB, DB and L2 caches)
void cpu_write_wait(GcnDev* d, uint64_t lo, uint64_t hi) {
    if (!d->ring_ready) return;
    if (d->untracked) return ++d->cpu_waits[0], gcn_wait_idle(&d->base);
    if (d->ring_work != d->tracked_work) {
        char first = '_';
        for (uint32_t i = 2u; i <= sizeof(d->ops) && i <= d->nops; ++i) {
            const char c = d->ops[(d->nops - i) % sizeof(d->ops)];
            if (c == 'D' || c == 'b') break;
            if (c != 'W') first = c;
        }
        ++d->cpu_wait_op[static_cast<uint8_t>(first) & 63u];
        return gcn_wait_idle(&d->base);
    }
    uint32_t need = 0u;
    bool used = false;
    for (size_t i = 0u; i < d->busy.size(); ++i) {
        const GcnBusy& b = d->busy[i];
        if (b.lo >= hi || lo >= b.hi) continue;
        if (b.write) return ++d->cpu_waits[1], gcn_wait_idle(&d->base);
        if (!used || static_cast<int32_t>(b.seq - need) > 0) need = b.seq;
        used = true;
    }
    ++d->cpu_waits[used ? 2 : 3];
    if (!used) return;
    const auto* wb = reinterpret_cast<const volatile uint32_t*>(d->wb_va);
    if (d->ring_wptr != d->ring_committed_wptr) gcn_ring_commit(d);
    for (uint32_t spin = 0u; spin < 5000000u; ++spin) {
        if ((spin & 31u) == 0u) gcn_hdp_flush(d);
        if (static_cast<int32_t>(abi::le32_to_cpu(wb[kWbDrawIdx]) - need) >= 0) return;
        asm volatile("" ::: "memory");
    }
    gcn_wait_idle(&d->base); // the idle path takes down a hung ring
}

// Multisampling as radeonsi's si_emit_msaa_config and si_emit_sample_locations: the rasterizer takes the targets'
// samples with kPipeRsMultisample, else every sample follows the pixel centre. The standard locations (gpu::pipe)
// in 1/16 pixel from the centre for all four pixels of the quad, centroid priority by distance from the centre.
// Registers change only with their values (gcn_emit_static_init resets the copy in GcnDev).
void emit_msaa(GcnDev* d, const P::State& st, const P::Blend& b0, bool int0, bool iter, bool dst_linear) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    const uint32_t n = P::target_samples(st), ln = static_cast<uint32_t>(__builtin_ctz(n));
    const bool on = n > 1u && (st.rs.flags & abi::kPipeRsMultisample);
    static constexpr uint32_t kMaxDist[4] = {0u, 4u, 6u, 7u};
    GcnMsaaRegs r;
    if (n > 1u) {
        r.eqaa |= ln | ln << 8 | ln << 12; // anchors, mask export, alpha to mask
        r.locs_n = n;
    }
    if (on) {
        r.aa_config = ln | kMaxDist[ln] << 13 | ln << 20; // MSAA_NUM_SAMPLES, MAX_SAMPLE_DIST, MSAA_EXPOSED_SAMPLES
        r.line_cntl = 1u << 9;                            // EXPAND_LINE_WIDTH
        const uint32_t m = st.ms.mask & ((1u << n) - 1u);
        uint32_t q = 0u;
        for (uint32_t k = 0u; k < 16u; k += n) q |= m << k;
        r.aa_mask = q | q << 16;
        if (iter) r.eqaa |= ln << 4, r.iter = true; // PS_ITER_SAMPLES: every sample
    }
    // alpha to coverage also with one sample (Vulkan); DB_ALPHA_TO_MASK as radeonsi, dithered offsets
    if ((on || n == 1u) && st.ms.alpha_to_coverage && !int0 && b0.color_mask)
        r.a2m = 1u | 3u << 8 | 1u << 10 | 2u << 14 | 1u << 16;
    GcnMsaaRegs& c = d->msaa;
    if (r.locs_n != c.locs_n) {
        uint32_t locs[16] = {}, dist[16] = {};
        if (n > 1u) {
            const float (*pos)[2] = P::sample_positions(n);
            for (uint32_t i = 0u; i < n; ++i) {
                const int32_t x = static_cast<int32_t>(pos[i][0] * 16.0f) - 8, y = static_cast<int32_t>(pos[i][1] * 16.0f) - 8;
                locs[i / 4u] |= (static_cast<uint32_t>(x) & 0xFu) << (i % 4u * 8u) | (static_cast<uint32_t>(y) & 0xFu) << (i % 4u * 8u + 4u);
                dist[i] = static_cast<uint32_t>(x * x + y * y);
            }
        }
        uint32_t regs[16];
        for (uint32_t px = 0u; px < 4u; ++px)
            for (uint32_t k = 0u; k < 4u; ++k) regs[px * 4u + k] = locs[k];
        uint64_t prio = 0u;
        uint32_t used = 0u;
        for (uint32_t k = 0u; k < n && n > 1u; ++k) { // nearest first
            uint32_t best = 0u;
            while (used >> best & 1u) ++best;
            for (uint32_t i = best + 1u; i < n; ++i)
                if (!(used >> i & 1u) && dist[i] < dist[best]) best = i;
            used |= 1u << best;
            for (uint32_t e = k; e < 16u; e += n) prio |= uint64_t{best} << (e * 4u);
        }
        const uint32_t cp[2] = {static_cast<uint32_t>(prio), static_cast<uint32_t>(prio >> 32)};
        pm4_set_context_reg_seq(emit, 0x28BD4u, cp, 2u); // PA_SC_CENTROID_PRIORITY_0/1
        pm4_set_context_reg_seq(emit, 0x28BF8u, regs, 16u); // PA_SC_AA_SAMPLE_LOCS_PIXEL_X0Y0_0 ..
    }
    if (r.line_cntl != c.line_cntl || r.aa_config != c.aa_config) {
        const uint32_t v[2] = {r.line_cntl, r.aa_config};
        pm4_set_context_reg_seq(emit, 0x28BDCu, v, 2u); // PA_SC_LINE_CNTL, PA_SC_AA_CONFIG
    }
    if (r.eqaa != c.eqaa) pm4_set_context_reg(emit, kCtxDbEqaa, r.eqaa);
    if (r.aa_mask != c.aa_mask) {
        const uint32_t v[2] = {r.aa_mask, r.aa_mask};
        pm4_set_context_reg_seq(emit, kCtxPaScAaMaskX0Y0X1Y0, v, 2u);
    }
    if (r.a2m != c.a2m) pm4_set_context_reg(emit, 0x28B70u, r.a2m); // DB_ALPHA_TO_MASK
    r.mode1 = gcn_sc_mode_cntl1(gcn_tile_pipes(d), dst_linear, r.iter);
    if (r.mode1 != c.mode1) pm4_set_context_reg(emit, kCtxPaScModeCntl1, r.mode1);
    if (r.iter != c.iter) pm4_set_context_reg(emit, kCtxSpiBarycCntl, r.iter ? 2u << 16 : 0u);
    c = r;
}

// The draw for /dev/fb0/ctl (last=): primitive, count, indexed; colour 0 and depth format:size; VS and FS VGPRs,
// SGPRs, scratch; fragment textures unit:format:size:target:levels:layout
void describe_draw(GcnDev* d, const P::State& st, const P::Draw& dr, const GcnPipeShader* vs, const GcnPipeShader* fs) {
    char* b = d->dbg_last;
    const size_t cap = sizeof(d->dbg_last) - 24u;
    size_t p = 0;
    auto num = [&](const char* k, uint32_t v) {
        if (p < cap) p = usr::append_str(b, p, k), p = usr::append_uint(b, p, v);
    };
    num("p", static_cast<uint32_t>(dr.prim)), num(",n", dr.count), num(",x", dr.indexed), num(",i", dr.instances);
    if (st.ncolor && st.color[0].valid())
        num(",c", static_cast<uint32_t>(st.color[0].fmt)), num(":", st.color[0].width), num("x", st.color[0].height);
    if (st.zs.valid()) num(",z", static_cast<uint32_t>(st.zs.fmt)), num(":", st.zs.width), num("x", st.zs.height), num(":", st.zs.driver_zs);
    num(",v", vs->num_vgprs), num("/", vs->num_sgprs), num("/", vs->uses_scratch), num("/", vs->num_params);
    num(",f", fs->num_vgprs), num("/", fs->num_sgprs), num("/", fs->uses_scratch), num("/", fs->num_params);
    for (uint32_t u = 0u; u < kPipeMaxUnits; ++u) {
        const P::TexBinding& tb = st.tex[1][u];
        if (!(fs->tex_mask >> u & 1u) || !tb.bound()) continue;
        num(",t", u), num(":", static_cast<uint32_t>(tb.tex.fmt)), num(":", tb.tex.width), num("x", tb.tex.height);
        num(":", static_cast<uint32_t>(tb.tex.target)), num(":", tb.tex.levels), num(":", tb.tex.driver_layout), num(":", tb.tex.pitch);
        num("@", static_cast<uint32_t>(tb.tex.mem.vram >> 10)), num("k+", static_cast<uint32_t>(tb.tex.mem.size));
    }
    b[p] = 0;
    d->dbg_fs.clear();
    if (d->dbg_sync && fs->code)
        for (uint32_t i = 0u; i < fs->code_bytes / 4u; ++i) (void)d->dbg_fs.push(fs->code[i]);
}

// Cache sync after shader stores: L1 and L2 write back and invalidate (TC_ACTION_ENA alone invalidates on VI)
uint32_t coher_l2(const GcnDev* d) {
    return kCoherTcActionEna | kCoherTcl1ActionEna | (d->gen == GcnGen::kVi ? kCoherTcWbActionEna : 0u);
}

bool pipe_draw_hook(FbDev* self, P::State& st, const P::Draw& dr) {
    gcn_op(gcn_dev(self), 'D');
    GcnDev* d = gcn_dev(self);
    if (!d->ring_ready) return no(d, "no command ring");
    if (!st.vs || !st.fs) return no(d, "program pair");
    if (dr.count == 0u) return true;
    if (!fc_resolve_state(d, st) || !hz_resolve_state(d, st)) return false;
    const bool clean = gcn_track_clean(d); // resolves are untracked work
    const uint32_t idles = d->idles;
    const bool has_zs = st.zs.valid() && (st.ds.depth_test || st.ds.depth_write || st.ds.stencil || d->db_decompress);
    if (has_zs) hz_of(d, st.zs, true);
    if (d->vb_write_off + 65536u > d->vb_pool_bytes) gcn_wait_idle(self);
    const VbHold hold(d);
    if (!d->pipeline_inited) gcn_emit_static_init(d);
    // Indices: VGT reads 8-bit ones from GFX8 on; before, they are widened to 16 bits in the vertex pool (radeonsi)
    uint32_t idx_size = st.ib.index_bytes;
    uint64_t ib_mc = d->vram_mc_base + st.ib.mem.vram, ib_bytes = st.ib.mem.size;
    if (dr.indexed && idx_size == 1u && d->gen < GcnGen::kVi) {
        const uint64_t end = uint64_t{dr.first} + dr.count;
        const volatile uint8_t* src = end <= st.ib.mem.size ? gcn_mem_cpu(d, st.ib.mem.vram + dr.first, dr.count) : nullptr;
        if (!src) return no(d, "8-bit index range", dr.count);
        gcn_wait_idle(self); // the indices as earlier GPU work left them
        gcn_reserve_vb(d, dr.count * 2u + 65536u);
        volatile uint32_t* cpu = nullptr;
        ib_mc = gcn_alloc_vb(d, dr.count * 2u, &cpu);
        auto* dst = reinterpret_cast<volatile uint16_t*>(cpu);
        for (uint32_t i = 0u; i < dr.count; ++i) {
            const uint8_t v = src[i];
            dst[i] = abi::cpu_to_le16(st.ib.restart && v == (st.ib.restart_index & 0xFFu) ? 0xFFFFu : v);
        }
        idx_size = 2u, ib_bytes = uint64_t{dr.count} * 2u, ib_mc -= dr.first * 2u; // dr.first indexes the copy at 0
    }

    DrawShaders dsh;
    if (!draw_shaders(d, st, dr.prim, dsh)) return false;
    GcnPipeShader *vx = dsh.vx, *gs = dsh.gs, *vs = dsh.vs, *ls = dsh.ls, *hs = dsh.hs;
    const abi::PipePrim rprim = dsh.tes ? tes_prim(*dsh.tes->tio) : dr.prim;
    const ColorViews views(d, st);
    GcnPipeShader* fs = fs_for_targets(d, gcn_sh(st.fs), st, rprim);
    if (!fs) return false;
    ++d->draw_serial;
    describe_draw(d, st, dr, vs, fs);
    if (d->dbg_trace) { // the draw's first vertex buffer and a word sum of its vertices as the CPU sees them
        const P::VertexBuffer& vb = st.vb[0];
        uint32_t maxi = dr.first + dr.count;
        if (dr.indexed && st.ib.index_bytes == 2u)
            if (const volatile uint8_t* e = gcn_mem_cpu(d, st.ib.mem.vram + uint64_t{dr.first} * 2u, uint64_t{dr.count} * 2u)) {
                maxi = 0u;
                for (uint32_t i = 0; i < dr.count; ++i) maxi = (e[i * 2] | e[i * 2 + 1] << 8) + 1u > maxi ? (e[i * 2] | e[i * 2 + 1] << 8) + 1u : maxi;
            }
        const uint64_t bytes = uint64_t{vb.stride} * maxi;
        const volatile uint8_t* m = bytes && bytes <= vb.mem.size ? gcn_mem_cpu(d, vb.mem.vram, bytes) : nullptr;
        if (m) (void)d->trace_vb.push(vb.mem.vram), (void)d->trace_vb.push(bytes);
        uint32_t sum = 0u;
        for (uint64_t i = 0; m && i + 4u <= bytes; i += 4u) sum += static_cast<uint32_t>(m[i]) | m[i + 1] << 8 | m[i + 2] << 16 | uint32_t{m[i + 3]} << 24;
        uint32_t isum = 0u, i0 = ~0u, ilast = ~0u;
        const uint64_t ib = uint64_t{st.ib.index_bytes} * dr.count;
        const volatile uint8_t* im = dr.indexed && ib ? gcn_mem_cpu(d, st.ib.mem.vram + uint64_t{st.ib.index_bytes} * dr.first, ib) : nullptr;
        for (uint32_t i = 0; im && i < dr.count; ++i) {
            const volatile uint8_t* e = im + uint64_t{i} * st.ib.index_bytes;
            const uint32_t x = st.ib.index_bytes == 1u ? e[0] : st.ib.index_bytes == 2u ? (e[0] | e[1] << 8)
                                                                   : (e[0] | e[1] << 8 | e[2] << 16 | uint32_t{e[3]} << 24);
            isum += x, ilast = x, i0 = i ? i0 : x;
        }
        const uint32_t v[14] = {d->draw_serial, static_cast<uint32_t>(dr.prim), dr.first, dr.count, static_cast<uint32_t>(vb.mem.vram),
                                static_cast<uint32_t>(vb.mem.size), vb.stride, st.nattrib, sum, static_cast<uint32_t>(st.ib.mem.vram),
                                st.ib.index_bytes, isum, i0, ilast};
        gcn_trace_op(d, "draw", v, 14u, true);
    }
    GcnPipeShader* const set[6] = {vx, gs, vs == vx ? nullptr : vs, fs, ls, hs};
    uint32_t lane = 0u;
    for (const GcnPipeShader* sh : set)
        if (sh && sh->uses_scratch && sh->scratch_lane_bytes > lane) lane = sh->scratch_lane_bytes;
    if (lane && !scratch_ring(d, lane)) return no(d, "scratch space", lane);
    uint32_t esgs_bytes = 0u, gsvs_bytes = 0u;
    if (gs) {
        gs_ring_bytes(d, gs, esgs_bytes, gsvs_bytes);
        if (!gs_rings(d, esgs_bytes, gsvs_bytes)) return no(d, "geometry rings", esgs_bytes + gsvs_bytes);
    }
    TessLayout tl;
    if (hs) {
        if (!tess_layout(d, hs, st.patch_vertices, hs->uses_tess_primid || dsh.tes->uses_tess_primid, tl))
            return no(d, "tessellation layout", st.patch_vertices);
        if (!tess_rings(d)) return no(d, "tessellation rings");
    }
    // the shader reading the attributes and the stage 0 tables: the LS with tessellation
    GcnPipeShader* const vfirst = ls ? ls : vx;
    if (!code_resident(d, set, 6u)) return no(d, "shader pool full");

    // Flush CB+DB only when switching render targets or sampling a previously rendered target (RTT)
    uint64_t cur_cb[kPipeMaxTargets];
    for (uint32_t i = 0u; i < kPipeMaxTargets; ++i) cur_cb[i] = i < st.ncolor && st.color[i].valid() ? st.color[i].mem.vram : ~0ULL;
    const uint64_t cur_zs = st.zs.valid() ? st.zs.mem.vram : ~0ULL;
    bool need_rt_flush = false;
    if (d->pipe_cb_dirty) {
        if (__builtin_memcmp(cur_cb, d->last_pipe_cb_vram, sizeof(cur_cb)) || cur_zs != d->last_pipe_zs_vram) {
            need_rt_flush = true;
        } else {
            auto check_rtt = [&](uint32_t stg, uint32_t mask) {
                for (uint32_t u = 0u; u < kPipeMaxUnits; ++u) {
                    if (!((mask >> u) & 1u)) continue;
                    const P::TexBinding& tb = st.tex[stg][u];
                    // the target may be a level or layer inside the texture
                    const uint64_t b = tb.tex.mem.vram;
                    auto in = [&](uint64_t v) { return v == b || (v > b && v - b < tb.tex.mem.size); };
                    bool own = in(d->last_pipe_zs_vram);
                    for (const uint64_t cb : d->last_pipe_cb_vram) own = own || in(cb);
                    if (tb.bound() && own) {
                        need_rt_flush = true;
                        return;
                    }
                }
            };
            check_rtt(0u, vfirst->tex_mask);
            if (!need_rt_flush && hs) check_rtt(P::kStageTcs, hs->tex_mask);
            if (!need_rt_flush && hs) check_rtt(P::kStageTes, vx->tex_mask);
            if (!need_rt_flush) check_rtt(1u, fs->tex_mask);
            if (!need_rt_flush && gs) check_rtt(P::kStageGs, gs->tex_mask);
        }
    }
    if (need_rt_flush) gcn_pipe_flush_rt(d);

    // 1. Build VS Vertex Buffer V# descriptor table (16 x 4 dwords)
    volatile uint32_t* vtab = nullptr;
    const uint64_t vtab_mc = gcn_alloc_vb(d, kGcnVtxTabBytes, &vtab);
    for (uint32_t i = 0u; i < kGcnVtxTabBytes / 4u; ++i) vtab[i] = 0u;

    bool loc_bound[16]{};
    for (uint32_t i = 0u; i < st.nattrib; ++i) {
        const P::Attrib& a = st.attrib[i];
        if (a.location >= 16u || !((vfirst->attrib_mask >> a.location) & 1u)) continue;
        const P::VertexBuffer& vb = st.vb[a.slot];
        const VtxFmtDesc vf = map_vtx_fmt(a.fmt);
        if (!vf.valid || vb.mem.size <= a.offset) continue;
        const uint64_t mc = d->vram_mc_base + vb.mem.vram + a.offset;
        // NUM_RECORDS: bytes on GFX8, whole vertices of STRIDE on GFX6-7
        uint64_t avail = vb.mem.size - a.offset;
        if (d->gen != GcnGen::kVi && vb.stride) {
            const uint32_t fb = P::fmt_info(a.fmt).bytes;
            avail = avail < fb ? 0u : (avail - fb) / vb.stride + 1u;
        }
        const uint32_t num_rec = static_cast<uint32_t>(avail > 0xFFFFFFFFu ? 0xFFFFFFFFu : avail);
        write_vsharp(vtab + a.location * 4u, mc, vb.stride, num_rec, vf.data_fmt, vf.num_fmt, vf.swz);
        if (vb.divisor) {
            uint32_t dv[4];
            gcn_vtx_divisor(vb.divisor, dv);
            for (uint32_t k = 0u; k < 4u; ++k) vtab[(kGcnVtxDivOff / 4u) + a.location * 4u + k] = abi::cpu_to_le32(dv[k]);
        }
        loc_bound[a.location] = true;
    }
    for (uint32_t loc = 0u; loc < 16u; ++loc) {
        if (!((vfirst->attrib_mask >> loc) & 1u) || loc_bound[loc]) continue;
        volatile uint32_t* cmem = nullptr;
        const uint64_t cmc = gcn_alloc_vb(d, 16u, &cmem);
        for (uint32_t k = 0u; k < 4u; ++k) cmem[k] = abi::cpu_to_le32(st.attrib_value[loc][k]);
        const uint8_t swz[4] = {4u, 5u, 6u, 7u};
        write_vsharp(vtab + loc * 4u, cmc, 0u, 16u, kGcnBufFmt32_32_32_32, kGcnBufNumFloat, swz);
    }
    // Geometry: the ES stores to the ESGS ring through its table, the copy shader has a table of its own with the
    // GSVS ring and the stream buffers; the GS table holds the ESGS ring it reads and the GSVS ring it writes
    // Tessellation: the TES (ES or VS) has a table of its own with the offchip ring, the HS one with the offchip
    // and TF rings
    volatile uint32_t* etab = vtab;
    uint64_t etab_mc = vtab_mc, ttab_mc = 0u;
    if (hs) {
        etab_mc = gcn_alloc_vb(d, kGcnVtxTabBytes, &etab);
        for (uint32_t i = 0u; i < kGcnVtxTabBytes / 4u; ++i) etab[i] = 0u;
        const uint64_t tmc = d->vram_mc_base + d->tess_off;
        write_ring_vsharp(etab + kGcnVtxTessOff / 4u, tmc, 0u, d->tess_bytes, false, 0u, d->gen);
        volatile uint32_t* ttab = nullptr;
        ttab_mc = gcn_alloc_vb(d, kGcnTessTabBytes, &ttab);
        write_ring_vsharp(ttab, tmc, 0u, d->tess_bytes, false, 0u, d->gen);
        write_ring_vsharp(ttab + 4u, tmc + d->tess_bytes, 0u, d->tf_bytes, false, 0u, d->gen);
    }
    volatile uint32_t* cvtab = etab;
    uint64_t cvtab_mc = etab_mc, gstab_mc = 0u;
    if (gs) {
        const uint64_t esgs_mc = d->vram_mc_base + d->esgs_off, gsvs_mc = d->vram_mc_base + d->gsvs_off;
        write_ring_vsharp(etab + kGcnVtxRingOff / 4u, esgs_mc, 0u, d->esgs_bytes, true, 3u, d->gen);
        cvtab_mc = gcn_alloc_vb(d, kGcnVtxTabBytes, &cvtab);
        for (uint32_t i = 0u; i < kGcnVtxTabBytes / 4u; ++i) cvtab[i] = 0u;
        write_ring_vsharp(cvtab + kGcnVtxRingOff / 4u, gsvs_mc, 0u, d->gsvs_bytes, false, 0u, d->gen);
        volatile uint32_t* gstab = nullptr;
        gstab_mc = gcn_alloc_vb(d, kGcnGsTabBytes, &gstab);
        write_ring_vsharp(gstab, esgs_mc, 0u, d->esgs_bytes, false, 0u, d->gen);
        const uint32_t stride = 4u * gs->gsvs_comps * gs->gs_max_vert; // a GS lane's vertices of one stream
        for (uint32_t s = 0u; s < gs->gs_streams; ++s) // the streams' regions of a wave one after another
            write_ring_vsharp(gstab + 4u + s * 4u, gsvs_mc + uint64_t{s} * stride * 64u, stride, 64u, true, 1u, d->gen);
    }
    if (vs->edge_flag) { // a byte per vertex as R8 UINT; vertices past the buffer read 0 (no edge)
        const uint8_t swz[4] = {4u, 0u, 0u, 0u};
        const uint32_t stride = st.edge.stride ? st.edge.stride : 1u;
        const uint64_t n = st.edge.mem.size / stride;
        write_vsharp(vtab + kGcnVtxEdgeOff / 4u, d->vram_mc_base + st.edge.mem.vram, stride,
                     static_cast<uint32_t>(n > 0xFFFFFFFFu ? 0xFFFFFFFFu : n), kGcnBufFmt8, kGcnBufNumUint, swz);
    }
    for (uint32_t b = 0u; b < st.so.nbuf; ++b) { // raw V#s of the stream buffers, stores bounded by their size
        const uint8_t swz[4] = {4u, 5u, 6u, 7u};
        const P::StreamBuffer& sb = st.so.buf[b];
        write_vsharp(cvtab + kGcnVtxSoOff / 4u + b * 4u, d->vram_mc_base + sb.mem.vram, 0u,
                     static_cast<uint32_t>(sb.mem.size), kGcnBufFmt32, kGcnBufNumFloat, swz);
    }

    // 2. and 3. Constant buffer and texture tables of the stages
    const uint64_t vs_cb_mc = build_cbuf_table(d, st, 0u, vfirst->cbuf_mask);
    const uint64_t fs_cb_mc = build_cbuf_table(d, st, 1u, fs->cbuf_mask);
    uint64_t img_mc[5] = {};
    if (!build_img_table(d, st.gfx_img[0], vfirst, img_mc[0]) || !build_img_table(d, st.gfx_img[1], fs, img_mc[1]) ||
        !build_img_table(d, st.gfx_img[P::kStageGs], gs, img_mc[2]) ||
        !build_img_table(d, st.gfx_img[P::kStageTcs], hs, img_mc[3]) ||
        !build_img_table(d, st.gfx_img[P::kStageTes], hs ? vx : nullptr, img_mc[4]))
        return false;
    const uint64_t vs_tex_mc =
        build_tex_table(d, st, 0u, vfirst->tex_mask, vfirst->uses_scratch, false, vfirst->sbuf_mask, img_mc[0]);
    // the stage tables of the HS and the TES
    uint64_t tcb[2] = {}, ttex[2] = {};
    for (uint32_t k = 0u; hs && k < 2u; ++k) {
        const GcnPipeShader* sh = k ? vx : hs;
        const uint32_t stage = k ? P::kStageTes : P::kStageTcs;
        tcb[k] = build_cbuf_table(d, st, stage, sh->cbuf_mask);
        ttex[k] = build_tex_table(d, st, stage, sh->tex_mask, sh->uses_scratch, false, sh->sbuf_mask, img_mc[3u + k]);
    }
    const uint64_t gs_cb_mc = gs ? build_cbuf_table(d, st, P::kStageGs, gs->cbuf_mask) : 0u;
    const uint64_t gs_tex_mc =
        gs ? build_tex_table(d, st, P::kStageGs, gs->tex_mask, gs->uses_scratch, false, gs->sbuf_mask, img_mc[2]) : 0u;
    const uint64_t fs_tex_mc = build_tex_table(d, st, 1u, fs->tex_mask, fs->uses_scratch, fs->raster & kGcnFsStipple,
                                               fs->sbuf_mask, img_mc[1]);

    uint64_t so_pos[abi::kPipeMaxStreamBuffers] = {};
    for (uint32_t b = 0u; b < st.so.nbuf; ++b)
        if (!so_position(d, st.so.buf[b].mem.vram, st.so.buf[b].mem.vram + st.so.buf[b].mem.size, st.so.append, so_pos[b]))
            return false;
    if (!gcn_ring_wait_space(d, 477u + (st.so.nbuf || st.count_prims ? kSoDwords : 0u) + (gs ? kGsDwords : 0u) +
                                    (hs ? kTessDwords : 0u)))
        return false;
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };

    gcn_hdp_flush(d);
    uint32_t coher = kCoherTcActionEna | kCoherTcl1ActionEna | kCoherShKcActionEna;
    if (d->sh_ic_dirty) {
        coher |= kCoherShIcActionEna;
        d->sh_ic_dirty = false;
    }
    d->tc_dirty = false;
    gcn_emit_cache_sync(d, coher);
    emit_border_base(d, false, emit);

    // 4. Color Targets (CB_COLOR0..n) + Blend State
    uint32_t fb_w = 0u, fb_h = 0u;
    uint32_t target_mask = 0u;
    bool dst_linear = false;
    uint32_t shader_mask = 0u;
    const bool dual = dual_src(st) && fs->dual_src;
    const uint32_t rop3 = logic_rop3(st);
    for (uint32_t i = 0u; i < kPipeMaxTargets; ++i) {
        const uint32_t cb_reg = kCtxCbColor0Base + i * kCtxCbColorStride;
        if (i < st.ncolor && st.color[i].valid()) {
            const P::Surface& s = st.color[i];
            const CbFmtDesc cf = map_cb_fmt(s.fmt);
            const uint32_t pitch_px = (s.pitch >= cf.bpp) ? (s.pitch / cf.bpp) : s.width;
            const uint32_t p8 = (pitch_px >= 8u) ? ((pitch_px >> 3) - 1u) : 0u;
            const uint32_t h_tiles = (s.height + 7u) >> 3;
            // layered: SLICE_TILE_MAX from the slice stride, CB_COLOR_VIEW SLICE_MAX the last layer
            const uint64_t tiles = s.layers > 1u ? s.layer_stride / cf.bpp / 64u : uint64_t{pitch_px >> 3} * h_tiles;
            const uint32_t slice_max = tiles ? static_cast<uint32_t>(tiles - 1u) : 0u;
            const uint32_t view = s.layers > 1u ? (s.layers - 1u) << 13 : 0u;
            const uint64_t dst_mc = d->vram_mc_base + s.mem.vram;
            // CB_COLORi_INFO: FORMAT[6:2], NUMBER_TYPE[10:8], COMP_SWAP[12:11], BLEND_CLAMP[15] (normalized),
            // BLEND_BYPASS[16] (integer), ROUND_MODE[18] (truncate all but normalized)
            const bool cb_int = cf.num_type == kCbNumUint || cf.num_type == kCbNumSint;
            const bool cb_norm = cf.num_type == kCbNumUnorm || cf.num_type == kCbNumSnorm || cf.num_type == kCbNumSrgb;
            const uint32_t cb_info = (cf.data_fmt << 2) | (cf.num_type << 8) | (cf.comp_swap << 11) |
                                     (cb_norm ? (1u << 15) : 0u) | (cb_int ? (1u << 16) : 0u) | (cb_norm ? 0u : (1u << 18));
            uint32_t cb_vals[6] = {
                static_cast<uint32_t>(dst_mc >> 8),
                p8,
                slice_max,
                view,
                cb_info,
                8u, // TILE_MODE_INDEX = 8 (ARRAY_LINEAR_ALIGNED)
            };
            GcnMsLayout ml;
            if (ms_surf_layout(d, s, ml)) {
                // 2D macro tiles without FMASK and compression: FMASK and CMASK registers as radeonsi without FMASK
                const uint32_t ns = static_cast<uint32_t>(__builtin_ctz(s.samples));
                const uint32_t pt = ml.c.pitch / 8u - 1u, sl = ml.c.pitch / 8u * (ml.c.height / 8u) - 1u;
                // the first slice and SLICE_START: 2D tiles rotate their banks by the slice index
                const uint64_t mbase = ms_base(d, s.mem.vram, ml);
                const uint32_t n = s.layers > 1u ? s.layers : 1u;
                cb_vals[0] = static_cast<uint32_t>(mbase >> 8);
                cb_vals[1] = pt | pt << 20; // TILE_MAX, FMASK_TILE_MAX
                cb_vals[2] = sl;
                cb_vals[3] = s.layer | (s.layer + n - 1u) << 13;
                cb_vals[5] = ml.c.tile_index | ml.c.tile_index << 5 | ns << 12 | ns << 15; // NUM_SAMPLES, NUM_FRAGMENTS
                const uint32_t cm[4] = {cb_vals[0], 0u, cb_vals[0], sl}; // CMASK, CMASK_SLICE, FMASK, FMASK_SLICE
                pm4_set_context_reg_seq(emit, cb_reg + 0x1Cu, cm, 4u);
            }
            GcnTexLevel tl;
            const bool tiled_lvl = col_tiled_level(d, s, tl);
            dst_linear |= cb_vals[5] == 8u && !tiled_lvl; // ARRAY_LINEAR_ALIGNED
            if (tiled_lvl) { // a level of a tiled chain: its start, the layers as slices from SLICE_START
                const uint32_t pt = tl.pitch_px / 8u - 1u, sl = tl.pitch_px / 8u * (tl.height / 8u) - 1u;
                const uint32_t n = s.layers > 1u ? s.layers : 1u;
                cb_vals[0] = static_cast<uint32_t>((dst_mc + tl.off) >> 8);
                cb_vals[1] = pt | pt << 20;
                cb_vals[2] = sl;
                cb_vals[3] = s.layer | (s.layer + n - 1u) << 13;
                cb_vals[5] = tl.tile_index | tl.tile_index << 5;
                // CMASK of a fast-cleared level 0: FAST_CLEAR and the clear words; else neither CMASK nor FMASK
                uint32_t cm[6] = {cb_vals[0], 0u, cb_vals[0], sl, 0u, 0u};
                const GcnFastClear* fc = s.level ? nullptr : fc_find(d, s.mem.vram);
                GcnCmask cmk;
                if (fc && col_cmask(d, chain_tex(s), cmk)) {
                    cb_vals[4] |= 1u << 13;
                    cm[0] = static_cast<uint32_t>((dst_mc + cmk.off) >> 8), cm[1] = cmk.slice_tile_max;
                    cm[4] = fc->words[0], cm[5] = fc->words[1];
                }
                pm4_set_context_reg_seq(emit, cb_reg + 0x1Cu, cm, 6u);
            }
            pm4_set_context_reg_seq(emit, cb_reg, cb_vals, 6u);
            // targets without an export are not written
            const uint32_t exp_mask = spi_comp_mask(fs->col_fmt >> (i * 4u) & 0xFu);
            if (exp_mask) target_mask |= (static_cast<uint32_t>(st.blend[i].color_mask & 0xFu) << (i * 4u));
            shader_mask |= exp_mask << (i * 4u);

            const P::Blend bl = cb_blend(st.blend[i]);
            uint32_t bctl = 0u;
            if (bl.enable && !cb_int && rop3 == 0xCCu) {
                bctl = map_blend_factor(bl.src_rgb) |
                       (map_blend_eq(bl.eq_rgb) << 5) |
                       (map_blend_factor(bl.dst_rgb) << 8) |
                       (map_blend_factor(bl.src_a) << 16) |
                       (map_blend_eq(bl.eq_a) << 21) |
                       (map_blend_factor(bl.dst_a) << 24) |
                       (1u << 29) | // SEPARATE_ALPHA_BLEND
                       (1u << 30);  // ENABLE
            }
            pm4_set_context_reg(emit, kCtxCbBlend0Control + i * 4u, bctl);
            if (fb_w == 0u) { fb_w = s.width; fb_h = s.height; }
        } else {
            pm4_set_context_reg(emit, cb_reg + 0x10u /*INFO*/, 0u);
            // dual-source blending: MRT1 carries the second colour of target 0
            const bool src1 = i == 1u && dual;
            if (src1) shader_mask |= spi_comp_mask(fs->col_fmt >> 4 & 0xFu) << 4;
            pm4_set_context_reg(emit, kCtxCbBlend0Control + i * 4u, src1 ? 1u << 30 : 0u);
        }
    }
    // no colour export at all hangs with dual-source blending (radeonsi)
    if (dual && !(fs->mrt_mask & 3u)) target_mask = 0u;
    const uint32_t bcol[4] = {
        f32_bits(st.blend_color[0]), f32_bits(st.blend_color[1]),
        f32_bits(st.blend_color[2]), f32_bits(st.blend_color[3]),
    };
    pm4_set_context_reg_seq(emit, kCtxCbBlendRed, bcol, 4u);
    pm4_set_context_reg(emit, kCtxCbTargetMask, target_mask);
    pm4_set_context_reg(emit, kCtxCbShaderMask, shader_mask);
    // GFX6-8 ignore the EXEC mask without export memory, so KILL would not apply: 32_R for MRT0 when nothing else is
    // exported, not in CB_SHADER_MASK (radeonsi si_shader_variant_info)
    const uint32_t col_fmt = fs->mrt_mask ? fs->col_fmt : 0u;
    pm4_set_context_reg(emit, kCtxSpiShaderColFormat,
                        col_fmt || fs->writes_depth || fs->writes_mask ? col_fmt : kGcnSpi32R);
    // Stoney's RB+ takes dual-source blending without its optimizations (DISABLE_DUAL_QUAD, SX_MRTn_BLEND_OPT 0)
    const bool rbplus = d->device_id == 0x98E4u;
    // MODE: CB_NORMAL, or CB_ELIMINATE_FAST_CLEAR for the eliminate pass
    pm4_set_context_reg(emit, kCtxCbColorControl,
                        (d->cb_eliminate ? 2u : 1u) << 4 | (rop3 << 16) | (rbplus && dual ? 1u : 0u));
    if (rbplus && dual) pm4_set_context_reg(emit, kCtxSxMrt0BlendOpt, 0u), pm4_set_context_reg(emit, kCtxSxMrt0BlendOpt + 4u, 0u);

    // 5. Depth & Stencil Buffer (DB_Z_INFO + DB_STENCIL_INFO + DB_DEPTH_CONTROL)
    pm4_set_context_reg(emit, kCtxDbRenderControl, d->db_decompress ? 3u << 5 : 0u); // STENCIL_, DEPTH_COMPRESS_DISABLE
    if (has_zs) {
        GcnZsLayout l;
        GcnMsLayout ml;
        const bool ms_zs = ms_surf_layout(d, st.zs, ml);
        if (ms_zs) {
            // 2D macro tiles: the tile modes' splits, the bank fields of the depth's macro tile mode for both planes
            l.stencil = ml.stencil, l.db_fmt = ml.db_fmt;
            l.pitch_px = ml.c.pitch, l.height_px = ml.c.height;
            const uint64_t first = ms_base(d, st.zs.mem.vram, ml) - d->vram_mc_base - st.zs.mem.vram;
            l.z_off = first, l.s_off = first + ml.s_off; // the first slices, DB_DEPTH_VIEW SLICE_START the layer
        } else {
            zs_surf_layout(st.zs, l); // checked by pipe_draw_supported
        }
        if (st.zs.driver_zs) gcn_zs_seen(d, st.zs.mem.vram, st.zs.fmt, st.zs.width, st.zs.height, st.zs.pitch);
        // HTILE as radeonsi on GFX6-8 (ac_init_gfx6_ds_surface): ALLOW_EXPCLEAR, TILE_SURFACE_ENABLE, ZRANGE_PRECISION
        // by the clear value, VI's DECOMPRESS_ON_N_ZPLANES 15; TILE_STENCIL_DISABLE without stencil; ADDR5_SWIZZLE_MASK
        GcnHiz* hz = ms_zs ? nullptr : hz_of(d, st.zs);
        const uint32_t hz_z = !hz ? 0u
                                  : 1u << 27 | 1u << 29 | (hz->zclear != 0.0f ? 1u << 31 : 0u) |
                                        (d->gen == GcnGen::kVi ? 15u << 23 : 0u);
        const bool is_z24s8 = l.stencil;
        const uint32_t pitch_tile = l.pitch_px >> 3, height_tile = l.height_px >> 3;
        const uint32_t zp8 = (pitch_tile > 0u) ? (pitch_tile - 1u) : 0u;
        const uint32_t zh8 = (height_tile > 0u) ? (height_tile - 1u) : 0u;
        const uint32_t zslice = (pitch_tile * height_tile > 0u) ? (pitch_tile * height_tile - 1u) : 0u;
        const uint64_t db_mc = d->vram_mc_base + st.zs.mem.vram;
        const uint32_t zbase = static_cast<uint32_t>((db_mc + l.z_off) >> 8);
        const uint32_t ns = static_cast<uint32_t>(__builtin_ctz(st.zs.samples));
        auto split = [d](uint32_t index) { return (gcn_tile_mode(d, index) >> 11 & 7u) << 13; }; // TILE_SPLIT
        pm4_set_context_reg(emit, 0x2803Cu, ms_zs ? gcn_db_depth_info_2d(d, ml.c) : gcn_db_depth_info(d) | (hz ? 1u : 0u)); // DB_DEPTH_INFO
        pm4_set_context_reg(emit, kCtxDbZInfo, ms_zs ? l.db_fmt | ns << 2 | split(ml.c.tile_index) // NUM_SAMPLES
                                                     : l.db_fmt | (kGcnDbTileModeIndex << 20) | hz_z);
        if (is_z24s8) {
            const uint32_t sbase = static_cast<uint32_t>((db_mc + l.s_off) >> 8);
            pm4_set_context_reg(emit, kCtxDbStencilInfo, ms_zs ? 1u | split(ml.s.tile_index)
                                                               : 1u | (kGcnDbTileModeIndex << 20) | (hz ? 1u << 27 : 0u)); // STENCIL_8
            pm4_set_context_reg(emit, kCtxDbStencilReadBase, sbase);
            pm4_set_context_reg(emit, kCtxDbStencilWriteBase, sbase);
        } else {
            pm4_set_context_reg(emit, kCtxDbStencilInfo, hz ? 1u << 29 : 0u);
        }
        if (hz) {
            pm4_set_context_reg(emit, 0x28014u, static_cast<uint32_t>((db_mc + hz->off + st.zs.layer * hz->slice) >> 8)); // DB_HTILE_DATA_BASE
            const uint32_t clr[2] = {hz->sclear, f32_bits(hz->zclear)};
            pm4_set_context_reg_seq(emit, 0x28028u, clr, 2u); // DB_STENCIL_CLEAR, DB_DEPTH_CLEAR
            if (!d->db_decompress) hz->dirty = true;
        }
        pm4_set_context_reg(emit, 0x28ABCu, hz ? 2u : 0u); // DB_HTILE_SURFACE FULL_CACHE
        // float depth without depth clamping keeps shader depth outside [0, 1]: DISABLE_VIEWPORT_CLAMP (radv)
        const bool zf32 = st.zs.fmt == P::PipeFmt::kZ32Float || st.zs.fmt == P::PipeFmt::kZ32FloatS8X24Uint;
        const bool no_vp_clamp = zf32 && fs->writes_depth && !(st.rs.flags & abi::kPipeRsDepthClamp);
        pm4_set_context_reg(emit, kCtxDbRenderOverride, (hz ? 0u : (2u << 0) | (2u << 2) | (2u << 4)) | // FORCE_HIZ/HIS_DISABLE
                                                             (no_vp_clamp ? 1u << 16 : 0u));
        pm4_set_context_reg(emit, kCtxDbZReadBase, zbase);
        pm4_set_context_reg(emit, kCtxDbZWriteBase, zbase);
        pm4_set_context_reg(emit, kCtxDbDepthSize, (zp8 & 0x7FFu) | ((zh8 & 0x7FFu) << 11));
        pm4_set_context_reg(emit, kCtxDbDepthSlice, zslice & 0x3FFFFFu);
        const uint32_t zfirst = ms_zs ? st.zs.layer : 0u, zn = st.zs.layers > 1u ? st.zs.layers : 1u;
        pm4_set_context_reg(emit, kCtxDbDepthView, zfirst | (zfirst + zn - 1u) << 13); // SLICE_START, SLICE_MAX
        if (fb_w == 0u) { fb_w = st.zs.width; fb_h = st.zs.height; }

        uint32_t db_ctl = 0u;
        if (st.ds.stencil && is_z24s8) {
            db_ctl |= (1u << 0) |                                   // STENCIL_ENABLE
                      (1u << 7) |                                   // BACKFACE_ENABLE
                      ((map_cmp(st.ds.front.func) & 7u) << 8) |     // STENCILFUNC
                      ((map_cmp(st.ds.back.func) & 7u) << 20);      // STENCILFUNC_BF
        }
        if (st.ds.depth_test)  db_ctl |= (1u << 1) | ((map_cmp(st.ds.depth_func) & 7u) << 4);
        if (st.ds.depth_write) db_ctl |= (1u << 2);
        pm4_set_context_reg(emit, kCtxDbDepthControl, db_ctl);

        const uint32_t st_ops = (map_stencil_op(st.ds.front.fail) << 0) |
                                (map_stencil_op(st.ds.front.zpass) << 4) |
                                (map_stencil_op(st.ds.front.zfail) << 8) |
                                (map_stencil_op(st.ds.back.fail) << 12) |
                                (map_stencil_op(st.ds.back.zpass) << 16) |
                                (map_stencil_op(st.ds.back.zfail) << 20);
        pm4_set_context_reg(emit, kCtxDbStencilControl, st_ops);
        // STENCILOPVAL 1: the step of ADD/SUB (incr/decr) ops; REPLACE takes the test value (Mesa si_emit_stencil_ref)
        const uint32_t st_ref_f = static_cast<uint32_t>(st.ds.front.ref) |
                                  (static_cast<uint32_t>(st.ds.front.mask) << 8) |
                                  (static_cast<uint32_t>(st.ds.front.writemask) << 16) | (1u << 24);
        const uint32_t st_ref_b = static_cast<uint32_t>(st.ds.back.ref) |
                                  (static_cast<uint32_t>(st.ds.back.mask) << 8) |
                                  (static_cast<uint32_t>(st.ds.back.writemask) << 16) | (1u << 24);
        pm4_set_context_reg(emit, kCtxDbStencilRefMask, st_ref_f);
        pm4_set_context_reg(emit, kCtxDbStencilRefMaskBf, st_ref_b);
    } else {
        pm4_set_context_reg(emit, kCtxDbZInfo, 0u);
        pm4_set_context_reg(emit, kCtxDbStencilInfo, 0u);
        pm4_set_context_reg(emit, kCtxDbDepthControl, 0u);
    }
    // Z_ORDER as radeonsi's si_shader_ps (never RE_Z: the Kabini locked up with it in alpha-tested draws): early tests
    // DEPTH_BEFORE_SHADER and EARLY_Z_THEN_LATE_Z, EXEC_ON_NOOP for memory writes; memory writes without them LATE_Z
    // with EXEC_ON_HIER_FAIL; else EARLY_Z_THEN_LATE_Z. Z_EXPORT, KILL and MASK_EXPORT_ENABLE; MRTZ 32_R, 32_ABGR,
    // UINT16_ABGR
    const uint32_t z_order = fs->early_depth  ? 1u << 12 | 1u << 4 | (fs->writes_mem ? 1u << 10 : 0u)
                             : fs->writes_mem ? 0u << 4 | 1u << 9
                                              : 1u << 4;
    pm4_set_context_reg(emit, kCtxDbShaderControl, z_order | (fs->writes_depth ? (1u << 0) : 0u) |
                                                       (fs->uses_kill ? (1u << 6) : 0u) | (fs->writes_mask ? 1u << 8 : 0u));
    pm4_set_context_reg(emit, kCtxSpiShaderZFormat,
                        fs->writes_mask ? (fs->writes_depth ? kGcnSpi32Abgr : kGcnSpiUint16Abgr) : fs->writes_depth ? kGcnSpi32R : 0u);
    // DB_COUNT_CONTROL: exact sample counts (PERFECT_ZPASS_COUNTS) only for draws of an open samples query
    uint32_t count_ctl = d->gen == GcnGen::kSi ? 1u : 0u; // ZPASS_INCREMENT_DISABLE; ZPASS_ENABLE = 0 from CIK
    if (st.count_samples)
        count_ctl = d->gen == GcnGen::kSi ? 2u : 2u | 1u << 8 | 1u << 24 | 1u << 28; // + ZPASS, SLICE_EVEN / ODD
    if (st.count_samples) count_ctl |= static_cast<uint32_t>(__builtin_ctz(P::target_samples(st))) << 4; // SAMPLE_RATE
    pm4_set_context_reg(emit, kCtxDbCountControl, count_ctl);

    // 6. Viewport, Clip Space, Scissor, Rasterizer/Culling
    const bool half_z = (st.rs.flags & abi::kPipeRsClipHalfZ) != 0u;
    const bool depth_clamp = (st.rs.flags & abi::kPipeRsDepthClamp) != 0u;
    const float xs = st.vp.w * 0.5f;
    const float xo = st.vp.x + st.vp.w * 0.5f;
    const float ys = st.vp.h * 0.5f;
    const float yo = st.vp.y + st.vp.h * 0.5f;
    const float zs = half_z ? (st.vp.zfar - st.vp.znear) : ((st.vp.zfar - st.vp.znear) * 0.5f);
    const float zo = half_z ? st.vp.znear : ((st.vp.zfar + st.vp.znear) * 0.5f);
    const uint32_t vport[6] = {
        f32_bits(xs), f32_bits(xo), f32_bits(ys), f32_bits(yo), f32_bits(zs), f32_bits(zo),
    };
    pm4_set_context_reg_seq(emit, kCtxPaClVportXscale0, vport, 6u);
    // the DB clamps depth to the depth range only when clamping, otherwise to [0, 1] (radv RADV_DEPTH_CLAMP_MODE_ZERO_TO_ONE)
    const float zmin = !depth_clamp ? 0.0f : (st.vp.znear < st.vp.zfar) ? st.vp.znear : st.vp.zfar;
    const float zmax = !depth_clamp ? 1.0f : (st.vp.znear > st.vp.zfar) ? st.vp.znear : st.vp.zfar;
    pm4_set_context_reg(emit, kCtxPaScVportZmin0, f32_bits(zmin));
    pm4_set_context_reg(emit, kCtxPaScVportZmax0, f32_bits(zmax));
    pm4_set_context_reg(emit, kCtxPaClVteCntl, 0x0000043Fu); // enable X/Y/Z viewport scale+offset, divide by W, VTX_W0_FMT=1 (1/W)
    uint32_t clip_cntl = (half_z ? (1u << 19) : 0u) |
                         (depth_clamp ? ((1u << 26) | (1u << 27)) : 0u) |
                         ((st.rs.flags & abi::kPipeRsDiscard) ? (1u << 22) : 0u); // DX_RASTERIZATION_KILL
    pm4_set_context_reg(emit, kCtxPaClClipCntl, clip_cntl);

    uint32_t su_sc = 0u;
    if (st.rs.cull == abi::PipeCull::kFront || st.rs.cull == abi::PipeCull::kFrontAndBack) su_sc |= (1u << 0);
    if (st.rs.cull == abi::PipeCull::kBack  || st.rs.cull == abi::PipeCull::kFrontAndBack) su_sc |= (1u << 1);
    if ((st.rs.flags & abi::kPipeRsFrontCcw) == 0u) su_sc |= (1u << 2); // FACE=1 => CW is front
    if (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill) {
        su_sc |= (1u << 3) | // POLY_MODE = DUAL_MODE
                 (map_poly_mode(st.rs.poly_front) << 5) |
                 (map_poly_mode(st.rs.poly_back) << 8);
    }
    const bool poly_off = (st.rs.flags & (abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint)) != 0u;
    if (poly_off) {
        su_sc |= (1u << 11) | (1u << 12); // POLY_OFFSET_FRONT_ENABLE | POLY_OFFSET_BACK_ENABLE
        // POLY_OFFSET_NEG_NUM_DB_BITS -16 / -24 / -23 (float) with units x4 / x2 / x1 (Mesa si_create_rs_state)
        const P::PipeFmt zf = st.zs.valid() ? st.zs.fmt : P::PipeFmt::kZ24UnormS8Uint;
        const bool z16 = zf == P::PipeFmt::kZ16Unorm;
        const bool zfloat = zf == P::PipeFmt::kZ32Float || zf == P::PipeFmt::kZ32FloatS8X24Uint;
        const uint32_t db_fmt_cntl = z16 ? (0x100u - 16u) : zfloat ? ((0x100u - 23u) | (1u << 8)) : (0x100u - 24u);
        const float units = st.rs.offset_units * (z16 ? 4.0f : zfloat ? 1.0f : 2.0f);
        pm4_set_context_reg(emit, kCtxPaSuPolyOffsetDbFmtCntl, db_fmt_cntl);
        pm4_set_context_reg(emit, kCtxPaSuPolyOffsetClamp, f32_bits(st.rs.offset_clamp));
        const uint32_t off_vals[4] = {
            f32_bits(st.rs.offset_factor * 16.0f), f32_bits(units),
            f32_bits(st.rs.offset_factor * 16.0f), f32_bits(units),
        };
        pm4_set_context_reg_seq(emit, kCtxPaSuPolyOffsetFrontScale, off_vals, 4u);
    }
    // polygons take their colour from the first vertex (GL)
    if (!(st.rs.flags & abi::kPipeRsFlatFirst) && dr.prim != abi::PipePrim::kPolygon) su_sc |= (1u << 19); // PROVOKING_VTX_LAST
    pm4_set_context_reg(emit, kCtxPaSuScModeCntl, su_sc);

    // Point and line sizes: half sizes in 12.4 fixed point; without per-vertex sizes the range forces the state's
    // (si_create_rs_state). Line stipple restarts per line of a list, per packet of strips and loops.
    const bool vtx_psize = vs->writes_point_size && (st.rs.flags & abi::kPipeRsProgPointSize);
    const uint32_t psize = half_12p4(st.rs.point_size);
    pm4_set_context_reg(emit, kCtxPaSuPointSize, psize | psize << 16);
    pm4_set_context_reg(emit, kCtxPaSuPointMinmax, vtx_psize ? half_12p4(1.0f) | half_12p4(kGcnMaxPointSize) << 16
                                                             : psize | psize << 16);
    pm4_set_context_reg(emit, kCtxPaSuLineCntl, half_12p4(st.rs.line_width));
    const bool stipple = (st.rs.flags & abi::kPipeRsLineStipple) && line_raster(st, rprim);
    if (stipple) {
        const bool per_line = rprim == abi::PipePrim::kLines || rprim == abi::PipePrim::kLinesAdj;
        pm4_set_context_reg(emit, kCtxPaScLineStipple, st.rs.line_pattern | ((st.rs.line_factor - 1u) & 0xFFu) << 16 |
                                                           (per_line ? 1u : 2u) << 29); // AUTO_RESET_CNTL
    }
    const bool msaa = P::target_samples(st) > 1u && (st.rs.flags & abi::kPipeRsMultisample);
    pm4_set_context_reg(emit, kCtxPaScModeCntl0, (stipple ? 1u << 2 : 0u) | (msaa ? 1u : 0u)); // LINE_STIPPLE, MSAA_ENABLE
    emit_msaa(d, st, st.blend[0], st.ncolor && st.color[0].valid() && P::fmt_is_integer(st.color[0].fmt),
              fs->raster & kGcnFsPerSample, dst_linear);
    // the stipple needs SWITCH_ON_EOP (and WD_SWITCH_ON_EOP from CIK)
    // PARTIAL_VS_WAVE_ON with a GS on GFX8, which radeonsi needs on Tonga, Fiji and Polaris against a hang
    uint32_t ia_multi = (hs ? tl.patches - 1u : 0x7Fu) | (stipple ? (1u << 17) | (d->gen != GcnGen::kSi ? 1u << 20 : 0u) : 0u) |
                        (gs && d->gen == GcnGen::kVi ? 1u << 16 : 0u);
    // tessellation (radeonsi si_get_init_multi_vgt_param): a primitive group per HS workgroup; SWITCH_ON_EOI with
    // PARTIAL_ES_WAVE_ON for patch ids, PARTIAL_VS_WAVE_ON against the Tahiti, Pitcairn and Bonaire GS hang, for
    // distributed patches, and with SWITCH_ON_EOI on Hawaii, GFX8 with a GS and instanced Bonaire draws
    if (hs) {
        const bool eoi = hs->uses_tess_primid || dsh.tes->uses_tess_primid;
        const bool old2se = dev_in(d, 0x6780u, 0x679Fu) || dev_in(d, 0x6800u, 0x681Fu) || dev_in(d, 0x6640u, 0x665Fu);
        if (eoi) ia_multi |= 1u << 19 | 1u << 18;
        if (gs && old2se) ia_multi |= 1u << 16;
        if (distributed_tess(d)) ia_multi |= gs ? 1u << 18 : 1u << 16;
        if (eoi && (gcn_hawaii(d) || (d->gen == GcnGen::kVi && gs))) ia_multi |= 1u << 16;
        if (eoi && dev_in(d, 0x6640u, 0x665Fu) && dr.instances > 1u) ia_multi |= 1u << 16;
    }
    if (d->gen == GcnGen::kCik) pm4_set_uconfig_reg(emit, kUcIaMultiVgtParam, ia_multi);
    else pm4_set_context_reg(emit, kCtxIaMultiVgtParam, ia_multi);
    // FLAT_SHADE inputs take the provoking vertex; point sprites replace PT_SPRITE_TEX inputs by (s, t, 0, 1)
    pm4_set_context_reg(emit, kCtxSpiInterpControl0,
                        1u | ((st.rs.flags & abi::kPipeRsPointSprite) ? 1u << 1 : 0u) | 2u << 2 | 3u << 5 | 0u << 8 |
                            1u << 11 | ((st.rs.flags & abi::kPipeRsPointSpriteLowerLeft) ? 1u << 14 : 0u));

    if (fb_w == 0u) fb_w = fb_h = kGcnMaxRtDim; // no target: the viewport and the scissor alone limit the draw
    uint32_t sc_x0 = 0u, sc_y0 = 0u, sc_x1 = fb_w, sc_y1 = fb_h;
    if (st.scissor_en) {
        sc_x0 = st.scissor.x;
        sc_y0 = st.scissor.y;
        sc_x1 = st.scissor.x + st.scissor.w;
        sc_y1 = st.scissor.y + st.scissor.h;
        if (sc_x0 > fb_w) sc_x0 = fb_w;
        if (sc_y0 > fb_h) sc_y0 = fb_h;
        if (sc_x1 > fb_w) sc_x1 = fb_w;
        if (sc_y1 > fb_h) sc_y1 = fb_h;
    }
    const uint32_t sc_tl = (sc_x0 & 0x7FFFu) | ((sc_y0 & 0x7FFFu) << 16);
    const uint32_t sc_br = (sc_x1 & 0x7FFFu) | ((sc_y1 & 0x7FFFu) << 16);
    pm4_set_context_reg(emit, kCtxPaScScreenScissorTl, sc_tl);
    pm4_set_context_reg(emit, kCtxPaScScreenScissorBr, sc_br);
    pm4_set_context_reg(emit, kCtxPaScWindowScissorTl, sc_tl | (1u << 31));
    pm4_set_context_reg(emit, kCtxPaScWindowScissorBr, sc_br);
    pm4_set_context_reg(emit, kCtxPaScGenericScissorTl, sc_tl | (1u << 31));
    pm4_set_context_reg(emit, kCtxPaScGenericScissorBr, sc_br);
    pm4_set_context_reg(emit, kCtxPaScVportScissor0Tl, sc_tl | (1u << 31));
    pm4_set_context_reg(emit, kCtxPaScVportScissor0Br, sc_br);

    // 7. SPI Varying Routing (VS exports -> FS inputs)
    const uint32_t vs_ec = (vs->num_params > 0u) ? (vs->num_params - 1u) : 0u;
    pm4_set_context_reg(emit, kCtxSpiVsOutConfig, vs_ec << 1);
    // position exports come packed: 4COMP for each of them
    uint32_t pos_fmt = 0u;
    for (uint32_t i = 0u; i < vs->pos_exports && i < 4u; ++i) pos_fmt |= 4u << (i * 4u);
    pm4_set_context_reg(emit, kCtxSpiShaderPosFormat, pos_fmt);
    // USE_VTX_POINT_SIZE, USE_VTX_RENDER_TARGET_INDX on layered targets, VS_OUT_MISC_VEC_ENA and _SIDE_BUS_ENA,
    // VS_OUT_CCDIST0/1_VEC_ENA, CLIP_DIST_ENA of the enabled clip distances and CULL_DIST_ENA of the written cull
    // distances (radeonsi si_get_vs_out_cntl)
    const bool misc = vs->writes_point_size || vs->writes_layer || vs->edge_flag;
    const uint32_t dists = vs->clip_dist_mask | vs->cull_dist_mask;
    const uint32_t vs_out_cntl = (st.rs.clip_mask & 0xFFu) | uint32_t{vs->cull_dist_mask} << 8 | (vtx_psize ? 1u << 16 : 0u) |
                                 (vs->edge_flag ? 1u << 17 : 0u) | // USE_VTX_EDGE_FLAG
                                 (vs->writes_layer && layered_targets(st) ? 1u << 18 : 0u) |
                                 (misc ? 1u << 21 | 1u << 24 : 0u) | ((dists & 0x0Fu) ? 1u << 22 : 0u) |
                                 ((dists & 0xF0u) ? 1u << 23 : 0u);
    pm4_set_context_reg(emit, kCtxPaClVsOutCntl, vs_out_cntl);
    // BC_OPTIMIZE_DISABLE: centroid barycentrics also in fully covered quads (the shader does not pick the center)
    pm4_set_context_reg(emit, kCtxSpiPsInControl, (fs->num_params & 0x3Fu) | ((fs->ps_input_ena & 0x44u) ? 1u << 14 : 0u));
    pm4_set_context_reg(emit, kCtxSpiPsInputEna, fs->ps_input_ena);
    pm4_set_context_reg(emit, kCtxSpiPsInputAddr, fs->ps_input_ena);
    for (uint32_t k = 0u; k < fs->num_params; ++k) {
        const auto& fi = fs->varyings[k];
        uint32_t cntl = (3u << 8) | (1u << 5); // default (0,0,0,1) if unmatched
        // unqualified colour inputs follow the flat shading state
        const bool col = fi.sem == S::Sem::kColor || fi.sem == S::Sem::kBackColor;
        const bool flat = fi.interp == S::Interp::kFlat || (col && (st.rs.flags & abi::kPipeRsFlatShade));
        // back colours the VS does not write take the front ones
        for (uint32_t pass = 0u; pass < 2u && (cntl & (1u << 5)); ++pass) {
            const S::Sem want = pass && fi.sem == S::Sem::kBackColor ? S::Sem::kColor : fi.sem;
            for (uint32_t m = 0u; m < vs->num_params; ++m) {
                if (vs->varyings[m].sem == want && vs->varyings[m].index == fi.index) {
                    cntl = (m & 0x1Fu) | (flat ? (1u << 10) : 0u);
                    break;
                }
            }
        }
        if (fi.sem == S::Sem::kPointCoord) cntl = 1u << 17; // PT_SPRITE_TEX
        pm4_set_context_reg(emit, kCtxSpiPsInputCntl0 + k * 4u, cntl);
    }

    // 8. Bind VS & PS Shaders + User Data SGPRs
    const bool tes_vs = hs && !gs, vs_vgt_primid = vs->vs_primid && vs->stage == S::Stage::kVertex;
    if (lane) pm4_set_context_reg(emit, kCtxSpiTmpringSize, d->scratch_waves | (d->scratch_wave_bytes >> 10) << 12);
    const uint64_t vs_mc = (d->vram_mc_base + vs->code_off) >> 8;
    // si_shader_encode_vgprs / _sgprs: allocated registers in granules of 4 VGPRs and 8 SGPRs, minus one
    const uint32_t vs_vgpr_blk = (vs->num_vgprs > 0u) ? ((vs->num_vgprs - 1u) >> 2) : 0u;
    const uint32_t vs_sgpr_blk = (vs->num_sgprs > 0u) ? ((vs->num_sgprs - 1u) >> 3) : 0u;
    const uint32_t vs_pgm[4] = {
        static_cast<uint32_t>(vs_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(vs_mc >> 32),
        (vs_vgpr_blk & 0x3Fu) | ((vs_sgpr_blk & 0xFu) << 6) | (0xC0u << 12) | (1u << 21) /*DX10_CLAMP*/ |
            // VGPR_COMP_CNT: INSTANCE_ID in v3, VSPrimID v2; the TES: u, v, rel patch, the patch id in v3
            (tes_vs ? (vs->tes_primid ? 3u : 2u) << 24 : vs->uses_instance_id ? 3u << 24 : vs_vgt_primid ? 2u << 24 : 0u),
        // USER_SGPR (vtab, vs_cb, vs_tex, base_instance; the TES layout), SCRATCH_EN, SO_BASEn_EN and SO_EN: streamout
        // config, write index and buffer offsets follow the user SGPRs, the TES's offchip offset (OC_LDS_EN), then
        // the scratch wave offset
        ((tes_vs ? kGcnTesUserSgprs : kGcnVsUserSgprs) << 1) | (vs->uses_scratch ? 1u : 0u) | (tes_vs ? 1u << 7 : 0u) |
            (vs->so_nbuf ? ((1u << vs->so_nbuf) - 1u) << 8 | 1u << 12 : 0u),
    };
    pm4_set_sh_reg_seq(emit, kShSpiPgmLoVs, vs_pgm, 4u);
    const uint32_t vx_ud[7] = {
        static_cast<uint32_t>(vtab_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(vtab_mc >> 32),
        static_cast<uint32_t>(vs_cb_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(vs_cb_mc >> 32),
        static_cast<uint32_t>(vs_tex_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(vs_tex_mc >> 32),
        dr.base_instance,
    };
    // the TES: its table, constants and textures, then the attribute stride, patch base, patch stride, output vertices;
    // the HS: the tess table, constants, textures and its layout
    auto lo = [](uint64_t a) { return static_cast<uint32_t>(a); };
    auto hi = [](uint64_t a) { return static_cast<uint32_t>(a >> 32); };
    const uint32_t tes_ud[kGcnTesUserSgprs] = {lo(etab_mc), hi(etab_mc), lo(tcb[1]), hi(tcb[1]), lo(ttex[1]), hi(ttex[1]),
                                               tl.tes[0], tl.tes[1], tl.tes[2], tl.tes[3]};
    const uint32_t hs_ud[kGcnHsUserSgprs] = {lo(ttab_mc), hi(ttab_mc), lo(tcb[0]), hi(tcb[0]), lo(ttex[0]), hi(ttex[0]),
                                             tl.hs[0], tl.hs[1], tl.hs[2], tl.hs[3], tl.hs[4], tl.hs[5]};
    if (hs) tess_program(d, ls, hs, *dsh.tes->tio, tl, vx_ud, hs_ud, emit);
    if (gs) { // the copy shader takes its table only
        const uint32_t cp_ud[7] = {static_cast<uint32_t>(cvtab_mc), static_cast<uint32_t>(cvtab_mc >> 32), 0u, 0u, 0u, 0u, 0u};
        pm4_set_sh_reg_seq(emit, kShSpiUserDataVs0, cp_ud, 7u);
        gs_program(d, vx, gs, hs ? tes_ud : vx_ud, gstab_mc, gs_cb_mc, gs_tex_mc, emit, hs != nullptr);
    } else if (hs) { // LS_EN, HS_EN, VS_EN DS, DYNAMIC_HS
        pm4_set_sh_reg_seq(emit, kShSpiUserDataVs0, tes_ud, kGcnTesUserSgprs);
        pm4_set_context_reg(emit, kCtxVgtShaderStagesEn, 1u | 1u << 2 | 1u << 6 | 1u << 8);
        pm4_set_context_reg(emit, kCtxVgtGsMode, 0u);
    } else {
        pm4_set_sh_reg_seq(emit, kShSpiUserDataVs0, vx_ud, 7u);
        pm4_set_context_reg(emit, kCtxVgtGsMode, vs_vgt_primid ? 1u : 0u); // VSPrimID needs GS SCENARIO_A
    }
    pm4_set_context_reg(emit, kCtxVgtPrimitiveIdEn, vs_vgt_primid ? 1u : 0u);

    const uint64_t ps_mc = (d->vram_mc_base + fs->code_off) >> 8;
    const uint32_t ps_vgpr_blk = (fs->num_vgprs > 0u) ? ((fs->num_vgprs - 1u) >> 2) : 0u;
    const uint32_t ps_sgpr_blk = (fs->num_sgprs > 0u) ? ((fs->num_sgprs - 1u) >> 3) : 0u;
    const uint32_t ps_pgm[4] = {
        static_cast<uint32_t>(ps_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(ps_mc >> 32),
        (ps_vgpr_blk & 0x3Fu) | ((ps_sgpr_blk & 0xFu) << 6) | (0xC0u << 12) | (1u << 21) /*DX10_CLAMP*/,
        (6u << 1) | (fs->uses_scratch ? 1u : 0u), // USER_SGPR = 6 (s[0:1]=ttab, s[2:3]=fs_cb), s6=prim_mask,
                                                   // SCRATCH_EN: wave offset in s7
    };
    pm4_set_sh_reg_seq(emit, kShSpiPgmLoPs, ps_pgm, 4u);
    // s4, s5: FragCoord.y offset and scale
    const P::CoordRows fc = P::coord_rows(st.rs.flags, st.rs.coord_row, fb_h);
    const uint32_t ps_ud[6] = {
        static_cast<uint32_t>(fs_tex_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(fs_tex_mc >> 32),
        static_cast<uint32_t>(fs_cb_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(fs_cb_mc >> 32),
        f32_bits(fc.offset),
        f32_bits(fc.scale),
    };
    pm4_set_sh_reg_seq(emit, kShSpiUserDataPs0, ps_ud, 6u);

    if (st.so.nbuf) so_begin(d, st, so_pos, emit);
    else if (st.count_prims) pm4_set_context_reg(emit, kCtxVgtStrmoutConfig, 0xFu); // primitives generated of each stream

    // 9. Issue Draw (Indexed or Non-Indexed)
    bool prim_ok = false;
    const uint32_t prim_type = map_prim(dr.prim, &prim_ok);
    gcn_emit_prim_type(d, prim_type);
    emit(pm4_type3(kPm4NumInstances, 1u));
    emit(dr.instances);

    if (dr.indexed) {
        const uint32_t idx_shift = idx_size == 4u ? 2u : idx_size == 2u ? 1u : 0u;
        const uint64_t first_mc = ib_mc + (static_cast<uint64_t>(dr.first) << idx_shift);
        const uint32_t max_idx = static_cast<uint32_t>(ib_bytes >> idx_shift);
        pm4_set_context_reg(emit, kCtxVgtIndxOffset, static_cast<uint32_t>(dr.base_vertex));
        pm4_set_context_reg(emit, kCtxVgtMultiPrimIbResetEn, st.ib.restart ? 1u : 0u);
        if (st.ib.restart) {
            const uint32_t ri = idx_size == st.ib.index_bytes ? st.ib.restart_index : 0xFFFFu; // widened: 0xFFFF
            pm4_set_context_reg(emit, kCtxVgtMultiPrimIbResetIndx, ri);
        }
        emit(pm4_type3(kPm4IndexType, 1u));
        emit(idx_size == 4u ? 1u : idx_size == 2u ? 0u : 2u); // VGT_INDEX_16, _32, _8 (GFX8)
        emit(pm4_type3(kPm4DrawIndex2, 5u));
        emit(max_idx);
        emit(static_cast<uint32_t>(first_mc & 0xFFFFFFFFu));
        emit(static_cast<uint32_t>(first_mc >> 32));
        emit(dr.count);
        emit(0x0u); // DI_SRC_SEL_DMA
    } else {
        pm4_set_context_reg(emit, kCtxVgtMultiPrimIbResetEn, 0u);
        pm4_set_context_reg(emit, kCtxVgtIndxOffset, dr.first);
        emit(pm4_type3(kPm4DrawIndexAuto, 2u));
        emit(dr.count);
        emit(0x2u); // DI_SRC_SEL_AUTO_INDEX
    }

    if (st.so.nbuf) so_end(d, st, so_pos, emit);
    if (gs || hs) gs_reset(emit); // later draws, blits and the 2D path run VS and PS only
    else if (st.count_prims) pm4_set_context_reg(emit, kCtxVgtStrmoutConfig, 0u);
    if (st.gfx_stores) { // later commands see the stores: the shaders done, L1 (and L2 write-back) as after dispatches
        emit(pm4_type3(kPm4EventWrite, 1u)), emit((4u << 8) | 0x0Fu); // VS_PARTIAL_FLUSH
        emit(pm4_type3(kPm4EventWrite, 1u)), emit((4u << 8) | 0x10u); // PS_PARTIAL_FLUSH
        gcn_emit_cache_sync(d, coher_l2(d));
    }
    track_draw(d, st, dr, clean || d->idles != idles); // an idle during the draw passed the work before it

    // Defer CB+DB flush across back-to-back draws to the same render target, but kick the CP
    // ring every ~2048 dwords so the GPU overlaps execution with CPU command generation.
    if (((d->ring_wptr - d->ring_committed_wptr) & kRingMaskDw) >= 2048u) gcn_ring_commit(d);
    d->pipe_active = true;
    d->pipe_cb_dirty = true;
    __builtin_memcpy(d->last_pipe_cb_vram, cur_cb, sizeof(cur_cb));
    d->last_pipe_zs_vram = cur_zs;
    gcn_invalidate_cache(d);
    if (d->dbg_sync) gcn_wait_idle(self);
    return true;
}

// --- Internal rectangle draws: clears and blits on the 3D engine (Mesa util_blitter) ---
// Passthrough VS, then FS (export formats follow the targets through fs_for_targets)
enum MetaSh : uint32_t {
    kMetaVs, kMetaEmpty, kMetaClear, kMetaFetch, kMetaSample,
    kMetaFetchZ, kMetaSampleZ, kMetaDetileZS, kMetaStencilBit,
    kMetaFetchMs, kMetaFetchMsZ, kMetaStencilBitMs, kMetaResolve2, kMetaResolve4, kMetaResolve8, kMetaClampGroups,
    kMetaUpload, kMetaDownload,
};
static_assert(kMetaDownload + 1u == kGcnMetaShaders);

// Integer texel coordinates of the floored interpolated coordinate (generic 0) into temp t.xy, lod 0 in t.z
void meta_coords(S::Module& m, uint32_t t) {
    const uint32_t tc = m.input(S::Sem::kGeneric, 0);
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    m.emit(S::Op::kMov, S::rdst(t, 4), S::msrc(m.imm_u(0, 0, 0, 0)));
}
S::Inst& meta_txf(S::Module& m, uint32_t dst, uint32_t coords, uint8_t unit) {
    S::Inst& f = m.emit(S::Op::kTxf, S::rdst(dst), S::rsrc(coords), S::rsrc(coords, S::swz_rep(2)));
    f.unit = unit, f.target = S::TexTarget::k2D;
    return f;
}

S::Module meta_module(MetaSh id) {
    S::Module m;
    if (id == kMetaDownload) { // texels of image 1 at the invocation plus cbuf 0 (x, y, layer) to image 0 there
        m.stage = S::Stage::kCompute;
        m.local_size[0] = m.local_size[1] = 8;
        m.image(0, S::TexTarget::k2DArray, S::TexRet::kUint, false);
        m.image(1, S::TexTarget::k2DArray, S::TexRet::kUint, false);
        m.images[0].writes = true;
        m.cbuf(0, 1);
        const uint32_t gid = m.input(S::Sem::kGlobalId), c = m.temp(), a = m.temp(), v = m.temp();
        m.emit(S::Op::kMov, S::rdst(c, 7), S::isrc(gid));
        m.emit(S::Op::kIAdd, S::rdst(a, 7), S::rsrc(c), S::csrc(0, 0));
        S::Inst& ld = m.emit(S::Op::kLdImg, S::rdst(v), S::rsrc(a));
        ld.unit = 1, ld.target = S::TexTarget::k2DArray;
        S::Inst& st = m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(c), S::rsrc(v));
        st.unit = 0, st.target = S::TexTarget::k2DArray;
        return m;
    }
    if (id == kMetaUpload) { // texels of image 1 at the invocation to image 0 there plus cbuf 0 (x, y, layer)
        m.stage = S::Stage::kCompute;
        m.local_size[0] = m.local_size[1] = 8;
        m.image(0, S::TexTarget::k2DArray, S::TexRet::kUint, false);
        m.image(1, S::TexTarget::k2DArray, S::TexRet::kUint, false);
        m.images[0].writes = true;
        m.cbuf(0, 1);
        const uint32_t gid = m.input(S::Sem::kGlobalId), c = m.temp(), v = m.temp();
        m.emit(S::Op::kMov, S::rdst(c, 7), S::isrc(gid));
        S::Inst& ld = m.emit(S::Op::kLdImg, S::rdst(v), S::rsrc(c));
        ld.unit = 1, ld.target = S::TexTarget::k2DArray;
        m.emit(S::Op::kIAdd, S::rdst(c, 7), S::rsrc(c), S::csrc(0, 0));
        S::Inst& st = m.emit(S::Op::kStImg, S::Dst{S::File::kNone, 0xF, false, 0, 0, S::kNoRel}, S::rsrc(c), S::rsrc(v));
        st.unit = 0, st.target = S::TexTarget::k2DArray;
        return m;
    }
    if (id == kMetaClampGroups) { // indirect workgroup counts of buffer 0 to buffer 1, all 0 when one is above kMaxGroups
        m.stage = S::Stage::kCompute;
        m.sbuf(0, false), m.sbuf(1, true);
        const uint32_t n = m.temp(), in = m.temp();
        const S::Src addr = S::msrc(m.imm_u(0, 0, 0, 0));
        m.emit(S::Op::kLdG, S::rdst(n, 7), addr).unit = 0;
        m.emit(S::Op::kUGe, S::rdst(in, 7), S::msrc(m.imm_u(P::kMaxGroups, P::kMaxGroups, P::kMaxGroups, 0)), S::rsrc(n));
        m.emit(S::Op::kAnd, S::rdst(in, 1), S::rsrc(in, S::swz_rep(0)), S::rsrc(in, S::swz_rep(1)));
        m.emit(S::Op::kAnd, S::rdst(in, 1), S::rsrc(in, S::swz_rep(0)), S::rsrc(in, S::swz_rep(2)));
        m.emit(S::Op::kAnd, S::rdst(n, 7), S::rsrc(n), S::rsrc(in, S::swz_rep(0)));
        m.emit(S::Op::kStG, S::Dst{S::File::kNone, 7, false, 0, 0, S::kNoRel}, addr, S::rsrc(n)).unit = 1;
        return m;
    }
    if (id == kMetaVs) {
        m.stage = S::Stage::kVertex;
        const uint32_t pos = m.input(S::Sem::kGeneric, 0), tc = m.input(S::Sem::kGeneric, 1);
        const uint32_t opos = m.output(S::Sem::kPosition), otc = m.output(S::Sem::kGeneric, 0);
        m.emit(S::Op::kMov, S::odst(opos), S::isrc(pos));
        m.emit(S::Op::kMov, S::odst(otc), S::isrc(tc));
        return m;
    }
    m.stage = S::Stage::kFragment;
    if (id == kMetaEmpty) return m;
    if (id == kMetaDetileZS) { // packed Z24S8 = Z_24 word bits 0-23 | stencil << 24
        const uint32_t o = m.output(S::Sem::kColor), c = m.temp(), z = m.temp(), s = m.temp();
        m.sampler(0, S::TexTarget::k2D), m.sampler(1, S::TexTarget::k2D);
        meta_coords(m, c);
        meta_txf(m, z, c, 0);
        meta_txf(m, s, c, 1);
        m.emit(S::Op::kAnd, S::rdst(z, 1), S::rsrc(z), S::msrc(m.imm_u(0xFFFFFFu, 0, 0, 0)));
        m.emit(S::Op::kShl, S::rdst(s, 1), S::rsrc(s), S::msrc(m.imm_u(24u, 0, 0, 0)));
        m.emit(S::Op::kOr, S::odst(o, 1), S::rsrc(z), S::rsrc(s));
        return m;
    }
    if (id == kMetaStencilBit) { // discards texels whose stencil bit (cbuf 0: shift, bit) is clear
        const uint32_t c = m.temp(), s = m.temp();
        m.sampler(0, S::TexTarget::k2D);
        m.cbuf(0, 1);
        meta_coords(m, c);
        meta_txf(m, s, c, 0);
        m.emit(S::Op::kUShr, S::rdst(s, 1), S::rsrc(s), S::csrc(0, 0, S::swz_rep(0)));
        m.emit(S::Op::kAnd, S::rdst(s, 1), S::rsrc(s), S::csrc(0, 0, S::swz_rep(1)));
        m.emit(S::Op::kIEq, S::rdst(s, 1), S::rsrc(s), S::msrc(m.imm_u(0, 0, 0, 0)));
        m.emit(S::Op::kKill, S::Dst{}, S::rsrc(s));
        return m;
    }
    if (id >= kMetaFetchMs && id <= kMetaResolve8) { // multisampled sources: TXF of the samples (k2DMS)
        const uint32_t c = m.temp(), t = m.temp(), sum = m.temp();
        m.sampler(0, S::TexTarget::k2DMS);
        meta_coords(m, c);
        auto txf = [&](uint32_t dst) {
            S::Inst& f = m.emit(S::Op::kTxf, S::rdst(dst), S::rsrc(c), S::rsrc(c, S::swz_rep(2)));
            f.unit = 0, f.target = S::TexTarget::k2DMS;
        };
        if (id >= kMetaResolve2) { // the average of all samples
            const uint32_t n = 2u << (id - kMetaResolve2);
            for (uint32_t i = 0u; i < n; ++i) {
                m.emit(S::Op::kMov, S::rdst(c, 4), S::msrc(m.imm_u(0, 0, i, 0)));
                txf(i ? t : sum);
                if (i) m.emit(S::Op::kAdd, S::rdst(sum), S::rsrc(sum), S::rsrc(t));
            }
            const float k = 1.0f / static_cast<float>(n);
            m.emit(S::Op::kMul, S::odst(m.output(S::Sem::kColor)), S::rsrc(sum), S::msrc(m.imm_f(k, k, k, k)));
            return m;
        }
        m.cbuf(0, 1); // x: the sample; stencil bits: y shift, z bit
        m.emit(S::Op::kMov, S::rdst(c, 4), S::csrc(0, 0, S::swz_rep(0)));
        txf(t);
        if (id == kMetaStencilBitMs) {
            m.emit(S::Op::kUShr, S::rdst(t, 1), S::rsrc(t), S::csrc(0, 0, S::swz_rep(1)));
            m.emit(S::Op::kAnd, S::rdst(t, 1), S::rsrc(t), S::csrc(0, 0, S::swz_rep(2)));
            m.emit(S::Op::kIEq, S::rdst(t, 1), S::rsrc(t), S::msrc(m.imm_u(0, 0, 0, 0)));
            m.emit(S::Op::kKill, S::Dst{}, S::rsrc(t));
        } else if (id == kMetaFetchMsZ) {
            m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kDepth), 1), S::rsrc(t, S::swz_rep(0)));
        } else {
            m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kColor)), S::rsrc(t));
        }
        return m;
    }
    if (id == kMetaClear) {
        const uint32_t o = m.output(S::Sem::kColor);
        m.cbuf(0, 1);
        m.emit(S::Op::kMov, S::odst(o), S::csrc(0, 0));
        return m;
    }
    const bool depth = id == kMetaFetchZ || id == kMetaSampleZ;
    const bool fetch = id == kMetaFetch || id == kMetaFetchZ;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0);
    const uint32_t o = m.output(depth ? S::Sem::kDepth : S::Sem::kColor);
    m.sampler(0, S::TexTarget::k2D);
    const uint32_t t = m.temp();
    if (fetch) { // texel at the floored unnormalized coordinate, as Mesa's TXF blit shader
        m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
        m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
        m.emit(S::Op::kMov, S::rdst(t, 4), S::msrc(m.imm_u(0, 0, 0, 0)));
        S::Inst& f = m.emit(S::Op::kTxf, S::rdst(t), S::rsrc(t), S::rsrc(t, S::swz_rep(2)));
        f.unit = 0, f.target = S::TexTarget::k2D;
    } else {
        S::Inst& f = m.emit(S::Op::kTex, S::rdst(t), S::isrc(tc));
        f.unit = 0, f.target = S::TexTarget::k2D;
    }
    m.emit(S::Op::kMov, S::odst(o, depth ? 1u : S::kMaskAll), S::rsrc(t, depth ? S::swz_rep(0) : S::kSwzId));
    return m;
}

GcnPipeShader* meta_shader(GcnDev* d, MetaSh id) {
    if (d->meta_sh[id]) return d->meta_sh[id];
    const S::Module m = meta_module(id);
    const char* err = nullptr;
    if (!S::validate(m, &err)) return no(d, "internal shader", id), nullptr;
    return d->meta_sh[id] = shader_upload(d, m, GcnCgOpts{});
}

// Fresh state for an internal draw, kept with the device (gpu::pipe::State is large)
P::State* meta_state(GcnDev* d) {
    if (!d->meta_st && !(d->meta_st = gpu::make<P::State>())) return nullptr;
    return new (d->meta_st) P::State();
}

float ndc(uint32_t v, uint32_t size) { return 2.0f * static_cast<float>(v) / static_cast<float>(size) - 1.0f; }

// Rectangle r of a w x h target as a triangle strip (util_blitter draw_rectangle): depth z through a viewport
// of z scale 1 and offset 0, texture coordinates tc = (x0, y0, x1, y1) at the corners
bool rect_draw(GcnDev* d, P::State& st, const P::Rect& r, uint32_t w, uint32_t h, float z, const float tc[4]) {
    if (!st.vs || !st.fs || !r.w || !r.h) return st.vs && st.fs;
    gcn_reserve_vb(d, 65536u + 256u); // the vertices and the draw's tables come from one pass over the pool
    const VbHold hold(d);
    volatile uint32_t* v = nullptr;
    const uint64_t mc = gcn_alloc_vb(d, 4u * 32u, &v);
    const float x0 = ndc(r.x, w), x1 = ndc(r.x + r.w, w), y0 = ndc(r.y, h), y1 = ndc(r.y + r.h, h);
    const float vtx[4][8] = {
        {x0, y0, z, 1.0f, tc[0], tc[1], 0.0f, 1.0f},
        {x1, y0, z, 1.0f, tc[2], tc[1], 0.0f, 1.0f},
        {x0, y1, z, 1.0f, tc[0], tc[3], 0.0f, 1.0f},
        {x1, y1, z, 1.0f, tc[2], tc[3], 0.0f, 1.0f},
    };
    for (uint32_t i = 0u; i < 32u; ++i) v[i] = abi::cpu_to_le32(f32_bits(vtx[i / 8u][i % 8u]));
    st.vb[0].mem = {mc - d->vram_mc_base, 4u * 32u}, st.vb[0].stride = 32u;
    st.attrib[0] = {0u, 0u, P::PipeFmt::kR32G32B32A32Float, 0u};
    st.attrib[1] = {1u, 0u, P::PipeFmt::kR32G32B32A32Float, 16u};
    st.nattrib = 2u;
    st.vp = {0.0f, 0.0f, static_cast<float>(w), static_cast<float>(h), 0.0f, 1.0f};
    st.rs.flags |= abi::kPipeRsFrontCcw | abi::kPipeRsClipHalfZ | abi::kPipeRsFlatFirst;
    st.rs.cull = abi::PipeCull::kNone;
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangleStrip, dr.count = 4u;
    return pipe_draw_hook(&d->base, st, dr);
}

// Clear region of a w x h surface: the scissor rectangle within it, empty when outside
P::Rect clear_rect(const P::State& st, uint32_t w, uint32_t h) {
    if (!st.scissor_en) return {0u, 0u, w, h};
    const uint32_t x0 = st.scissor.x < w ? st.scissor.x : w, y0 = st.scissor.y < h ? st.scissor.y : h;
    const uint64_t ex = uint64_t{st.scissor.x} + st.scissor.w, ey = uint64_t{st.scissor.y} + st.scissor.h;
    const uint32_t x1 = ex < w ? static_cast<uint32_t>(ex) : w, y1 = ey < h ? static_cast<uint32_t>(ey) : h;
    return {x0, y0, x1 > x0 ? x1 - x0 : 0u, y1 > y0 ? y1 - y0 : 0u};
}

// Colour clear through the colour write mask m as a constant-colour rectangle (util_blitter_clear)
bool clear_color_draw(GcnDev* d, const P::Surface& s, uint8_t m, const P::Rect& r, const P::Clear& c) {
    P::State* st = meta_state(d);
    if (!st) return no(d, "out of memory");
    st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
    st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaClear));
    st->color[0] = s, st->ncolor = 1u;
    st->blend[0].color_mask = m;
    // integer targets take the words as sent
    const void* col = P::fmt_is_integer(s.fmt) ? static_cast<const void*>(c.color_bits) : c.color;
    st->cb[1][0].cpu = static_cast<const uint8_t*>(col), st->cb[1][0].bytes = 16u;
    const float tc[4] = {};
    return rect_draw(d, *st, r, s.width, s.height, 0.0f, tc);
}

// Writes the clear colour of a fast-cleared level 0 into its tiles (radeonsi's eliminate pass: a rectangle per layer
// with CB_ELIMINATE_FAST_CLEAR), its own state, so it may run while meta_st is in use
bool fc_eliminate(GcnDev* d, uint64_t vram) {
    const GcnFastClear* f = fc_find(d, vram);
    if (!f) return true;
    if (!d->fce_st && !(d->fce_st = gpu::make<P::State>())) return no(d, "out of memory");
    const P::Surface surf = f->surf;
    static const float zero[4] = {};
    bool ok = true;
    for (uint32_t z = 0u; ok && z < (surf.layers ? surf.layers : 1u); ++z) {
        P::State* st = new (d->fce_st) P::State();
        st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
        st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaClear));
        st->color[0] = surf, st->color[0].layer = z, st->color[0].layers = 1u, st->ncolor = 1u;
        st->blend[0].color_mask = 0xFu;
        st->cb[1][0].cpu = reinterpret_cast<const uint8_t*>(zero), st->cb[1][0].bytes = 16u;
        d->cb_eliminate = true;
        ok = rect_draw(d, *st, {0u, 0u, surf.width, surf.height}, surf.width, surf.height, 0.0f, zero);
        d->cb_eliminate = false;
    }
    fc_drop(d, vram, vram + 1u);
    return ok;
}

// Decompresses level 0 of the depth at vram in place when drawn since the last time (radeonsi's
// si_blit_decompress_zs_in_place: a rectangle per layer without tests, DEPTH_ and STENCIL_COMPRESS_DISABLE), its own state
bool hz_decompress(GcnDev* d, uint64_t vram) {
    GcnHiz* h = hz_find(d, vram);
    if (!h || !h->dirty) return true;
    if (!d->hz_st && !(d->hz_st = gpu::make<P::State>())) return no(d, "out of memory");
    const P::Surface surf = h->surf;
    h->dirty = false;
    static const float zero[4] = {};
    bool ok = true;
    d->db_decompress = true;
    for (uint32_t z = 0u; ok && z < surf.layers; ++z) {
        P::State* st = new (d->hz_st) P::State();
        st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
        st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaEmpty));
        st->zs = surf, st->zs.layer = z, st->zs.layers = 1u;
        ok = rect_draw(d, *st, {0u, 0u, surf.width, surf.height}, surf.width, surf.height, 0.0f, zero);
    }
    d->db_decompress = false;
    d->pipe_cb_dirty = true;
    gcn_pipe_flush_rt(d);
    return ok;
}

// Fast depth clear as radeonsi on GFX6-8: a clear of all of a level 0 with HTILE fills the HTILE with the clear code
// (HTILE_Z_CLEAR_REG; HTILE_ZS_CLEAR_REG with stencil, which has to be cleared unmasked too) and keeps the values for
// DB_DEPTH_CLEAR and DB_STENCIL_CLEAR. false: not this kind of clear
bool hz_clear(GcnDev* d, const P::State& st, const P::Clear& c, bool nomask) {
    const P::Surface& s = st.zs;
    const bool stencil = P::fmt_has_stencil(s.fmt);
    P::Surface z;
    uint32_t slices = 0u;
    if (!s.valid() || !(c.mask & abi::kPipeClearDepth) || !(nomask || st.ds.depth_write) ||
        (stencil && (!(c.mask & abi::kPipeClearStencil) || !(nomask || st.ds.front.writemask == 0xFFu))) || s.level ||
        s.layer || !hz_level0(s, z, slices) || (s.layers ? s.layers : 1u) != z.layers || s.width != z.width ||
        s.height != z.height)
        return false;
    const P::Rect r = clear_rect(st, s.width, s.height);
    if (r.x || r.y || r.w != s.width || r.h != s.height) return false;
    GcnHiz* h = hz_of(d, s, true, false);
    if (!h) return false;
    d->pipe_cb_dirty = true; // DB data and HTILE of earlier draws reach memory before the fill
    gcn_pipe_flush_rt(d);
    const float cl = !(c.depth > 0.0f) ? 0.0f : c.depth >= 1.0f ? 1.0f : c.depth;
    const uint32_t zr = static_cast<uint32_t>(cl * 16383.0f + 0.5f);
    if (!gcn_emit_dma_fill(d, d->vram_mc_base + s.mem.vram + h->off, stencil ? 0xF0u | zr << 18 : zr << 4 | zr << 18,
                           static_cast<uint32_t>(h->slice * h->slices)))
        return false;
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    if (s.driver_zs) gcn_zs_seen(d, s.mem.vram, s.fmt, s.width, s.height, s.pitch);
    h->zclear = cl, h->dirty = true;
    if (stencil) h->sclear = static_cast<uint8_t>(c.stencil);
    return true;
}

// Fast clear of target i as radeonsi on GFX6-8: an unmasked clear of all of a tiled level 0 with a CMASK fills the
// CMASK with CLEAR_REG (0) and keeps the colour for CB_COLOR_CLEAR_WORD0/1; draws use it until an eliminate.
// false: not this kind of clear
bool fc_clear(GcnDev* d, const P::State& st, uint32_t i, const P::Clear& c, bool nomask) {
    const P::Surface& s = st.color[i];
    GcnTexLevel tl;
    GcnCmask cm;
    uint8_t px[16] = {};
    const uint32_t n = s.depth ? s.depth : 1u;
    const P::Rect r = clear_rect(st, s.width, s.height);
    if (!s.valid() || !col_layout(s) || s.level || s.layer || (s.layers ? s.layers : 1u) != n ||
        (nomask ? 0xFu : (st.blend[i].color_mask & 0xFu)) != 0xFu || s.width != s.tex_width ||
        s.height != s.tex_height || r.x || r.y || r.w != s.width || r.h != s.height || !map_cb_fmt(s.fmt).valid ||
        map_cb_fmt(s.fmt).internal || !col_tiled_level(d, s, tl) || !col_cmask(d, chain_tex(s), cm) ||
        !gpu::sw::sw_pack_clear(s.fmt, c, px))
        return false;
    d->pipe_cb_dirty = true; // CB data and metadata of earlier draws reach memory before the CMASK fill
    gcn_pipe_flush_rt(d);
    if (!gcn_emit_dma_fill(d, d->vram_mc_base + s.mem.vram + cm.off, 0u, static_cast<uint32_t>(cm.bytes))) return false;
    GcnFastClear* f = fc_find(d, s.mem.vram);
    if (!f) {
        if (!d->fc.push(GcnFastClear{})) return false;
        f = &d->fc.back();
    }
    f->surf = s, f->surf.layers = n;
    for (uint32_t k = 0u; k < 2u; ++k)
        f->words[k] = uint32_t{px[4u * k]} | uint32_t{px[4u * k + 1u]} << 8 | uint32_t{px[4u * k + 2u]} << 16 |
                      uint32_t{px[4u * k + 3u]} << 24;
    return true;
}

// Fast-cleared level 0s that a draw or dispatch samples, stores to as an image, or renders to in another texel size
bool fc_resolve_state(GcnDev* d, const P::State& st) {
    if (!d->fc.size() || &st == d->fce_st || &st == d->meta_st || &st == d->up_st) return true;
    for (const auto& stage : st.tex)
        for (const P::TexBinding& b : stage)
            if (b.tex.mem.size && !fc_resolve_tex(d, b.tex, b.tex.base_level)) return false;
    for (const P::Image& im : st.img)
        if (im.tex.mem.size && !fc_resolve_tex(d, im.tex, im.level)) return false;
    for (uint32_t i = 0u; i < st.ncolor; ++i) {
        const GcnFastClear* f = st.color[i].valid() && !st.color[i].level ? fc_find(d, st.color[i].mem.vram) : nullptr;
        if (f && P::fmt_info(f->surf.fmt).bytes != P::fmt_info(st.color[i].fmt).bytes &&
            !fc_eliminate(d, st.color[i].mem.vram))
            return false;
    }
    return true;
}

// Depth and stencil clear as a rectangle: depth ALWAYS with write, stencil REPLACE through the write mask
// (util_blitter dsa_write_depth_stencil, with the stencil write mask of the GL state as st/mesa's clear quad)
bool clear_zs_draw(GcnDev* d, const P::Surface& zs, bool cd, bool cs, uint8_t wmask, const P::Rect& r,
                   const P::Clear& c) {
    P::State* st = meta_state(d);
    if (!st) return no(d, "out of memory");
    st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
    st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaEmpty));
    st->zs = zs;
    st->ds.depth_test = st->ds.depth_write = cd;
    st->ds.depth_func = abi::PipeCompare::kAlways;
    st->ds.stencil = cs;
    P::Stencil& f = st->ds.front;
    f.func = abi::PipeCompare::kAlways;
    f.fail = f.zfail = f.zpass = abi::PipeStencilOp::kReplace;
    f.ref = c.stencil, f.mask = 0xFFu, f.writemask = wmask;
    st->ds.back = f;
    const float z = !(c.depth > 0.0f) ? 0.0f : c.depth >= 1.0f ? 1.0f : c.depth;
    const float tc[4] = {};
    return rect_draw(d, *st, r, zs.width, zs.height, z, tc);
}

uint8_t float_to_unorm8(float v) {
    if (!(v > 0.0f)) return 0u;
    if (v >= 1.0f) return 255u;
    return static_cast<uint8_t>(v * 255.0f + 0.5f);
}

bool cb_linear_pitch_ok(const P::Surface& s);
bool pipe_clear_hook(FbDev* self, P::State& st, const P::Clear& c) {
    gcn_op(gcn_dev(self), 'C');
    GcnDev* d = gcn_dev(self);
    if (!d->ring_ready) return no(d, "no command ring");
    // fast clears first (all layers at once), the rest of the clear without those targets
    if (c.mask & abi::kPipeClearColor) {
        P::Surface keep[P::kMaxTargets];
        uint32_t fast = 0u;
        for (uint32_t i = 0u; i < st.ncolor; ++i)
            if (fc_clear(d, st, i, c, (c.mask & abi::kPipeClearNoMasks) != 0u)) fast |= 1u << i, keep[i] = st.color[i];
        if (fast) {
            for (uint32_t i = 0u; i < st.ncolor; ++i)
                if (fast >> i & 1u) st.color[i] = P::Surface{};
            const bool ok = pipe_clear_hook(self, st, c);
            for (uint32_t i = 0u; i < st.ncolor; ++i)
                if (fast >> i & 1u) st.color[i] = keep[i];
            return ok;
        }
    }
    // fast depth clear (all layers at once), the colour of the clear after it
    if ((c.mask & abi::kPipeClearDepth) && hz_clear(d, st, c, (c.mask & abi::kPipeClearNoMasks) != 0u)) {
        P::Clear rest = c;
        rest.mask &= ~(abi::kPipeClearDepth | abi::kPipeClearStencil);
        if (rest.mask & abi::kPipeClearColor) return pipe_clear_hook(self, st, rest);
        gcn_ring_commit(d);
        return true;
    }
    // layered targets: every layer is cleared, one rectangle each
    uint32_t layers = st.zs.valid() ? st.zs.layers : 1u;
    for (uint32_t i = 0u; i < st.ncolor; ++i)
        if (st.color[i].valid() && st.color[i].layers > layers) layers = st.color[i].layers;
    if (layers > 1u) {
        P::Surface col[P::kMaxTargets], zs = st.zs;
        for (uint32_t i = 0u; i < P::kMaxTargets; ++i) col[i] = st.color[i];
        bool ok = true;
        for (uint32_t k = 0u; ok && k < layers; ++k) {
            auto one = [k](P::Surface& t, const P::Surface& f) {
                t = f;
                if (!f.valid() || f.layers <= 1u) return;
                if (k >= f.layers) t = P::Surface{};
                else if (!f.pitch || f.tex_width) t.layer = f.layer + k, t.layers = 1u; // levels in a chain
                else t.mem = {f.mem.vram + k * f.layer_stride, f.layer_stride}, t.layers = 1u;
            };
            for (uint32_t i = 0u; i < st.ncolor; ++i) one(st.color[i], col[i]);
            one(st.zs, zs);
            ok = pipe_clear_hook(self, st, c);
        }
        for (uint32_t i = 0u; i < P::kMaxTargets; ++i) st.color[i] = col[i];
        st.zs = zs;
        return ok;
    }
    const ColorViews views(d, st);
    const bool nomask = (c.mask & abi::kPipeClearNoMasks) != 0u;
    const char* need_sw = nullptr; // why the clear runs on the CPU: targets the 3D engine cannot render to
    uint32_t sw_val = FbDev::kPipeNoReasonVal;

    if (c.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0u; i < st.ncolor; ++i) {
            const P::Surface& s = st.color[i];
            if (!s.valid() || !(nomask ? 0xFu : (st.blend[i].color_mask & 0xFu))) continue;
            GcnTexLevel tl;
            if (col_layout(s) && !col_tiled_level(d, s, tl)) return no(d, "colour target layout", i);
            // the CPU clears linear rows only
            if (col_layout(s) && (!map_cb_fmt(s.fmt).valid || map_cb_fmt(s.fmt).internal))
                return no(d, "colour clear format", pipe_ev(s.fmt));
            if (!map_cb_fmt(s.fmt).valid || map_cb_fmt(s.fmt).internal) {
                need_sw = "colour clear format", sw_val = pipe_ev(s.fmt);
                break;
            }
            if (s.mem.vram & 255u) {
                need_sw = "colour target alignment";
                break;
            }
        }
    }
    const bool cd = st.zs.valid() && (c.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const bool is_z24s8 = st.zs.fmt == P::PipeFmt::kZ24UnormS8Uint;
    const uint8_t swmask = nomask ? 0xFFu : st.ds.front.writemask;
    const bool cs = st.zs.valid() && (c.mask & abi::kPipeClearStencil) && P::fmt_has_stencil(st.zs.fmt) && swmask;
    GcnZsLayout l;
    uint32_t zs_val = FbDev::kPipeNoReasonVal;
    const char* zs_why = (cd || cs) ? zs_refusal(d, st.zs, l, zs_val) : nullptr;
    // Only linear depth may be cleared by the CPU; the DB layout is the GPU's alone
    if (zs_why && db_layout(st.zs)) return no(d, zs_why, zs_val);
    if (need_sw || zs_why) {
        P::Clear sc = c;
        if (!need_sw) sc.mask &= ~abi::kPipeClearColor;
        if (!zs_why) sc.mask &= ~(abi::kPipeClearDepth | abi::kPipeClearStencil);
        pipe_cpu_done(d->base, need_sw ? need_sw : zs_why, need_sw ? sw_val : zs_val);
        gcn_wait_idle(self);
        auto* base = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d->base.pixels));
        const bool ok = gpu::sw::sw_pipe_clear(base, d->base.vram_bytes, st, sc);
        gcn_hdp_flush(d);
        d->tc_dirty = true;
        if (!ok) return false;
        if (need_sw && zs_why) return true;
    }
    const bool gpu_color = !need_sw && (c.mask & abi::kPipeClearColor);
    const bool gpu_zs = !zs_why && (cd || cs);
    gcn_pipe_flush_rt(d);

    // Clears draw rectangles as radeonsi's (the CB and DB write faster than CP DMA); whole unmasked single-sample RGBA8
    // rows fill by CP DMA with dma_clear and at linear pitches the CB does not take
    if (gpu_color) {
        for (uint32_t i = 0u; i < st.ncolor; ++i) {
            const P::Surface& s = st.color[i];
            if (!s.valid()) continue;
            const uint8_t m = nomask ? 0xFu : (st.blend[i].color_mask & 0xFu);
            if (m == 0u) continue;
            const P::Rect r = clear_rect(st, s.width, s.height);
            if (r.w == 0u || r.h == 0u) continue;
            if (!(d->dma_clear || !cb_linear_pitch_ok(s)) || m != 0xFu || col_layout(s) || s.samples > 1u ||
                (s.fmt != P::PipeFmt::kR8G8B8A8Unorm && s.fmt != P::PipeFmt::kB8G8R8A8Unorm)) {
                if (!clear_color_draw(d, s, m, r, c)) return false;
                continue;
            }
            const CbFmtDesc cf = map_cb_fmt(s.fmt);
            const uint8_t r8 = float_to_unorm8(c.color[0]);
            const uint8_t g8 = float_to_unorm8(c.color[1]);
            const uint8_t b8 = float_to_unorm8(c.color[2]);
            const uint8_t a8 = float_to_unorm8(c.color[3]);
            const uint32_t px = (cf.comp_swap == 1u)
                ? (static_cast<uint32_t>(b8) | (static_cast<uint32_t>(g8) << 8) |
                   (static_cast<uint32_t>(r8) << 16) | (static_cast<uint32_t>(a8) << 24))
                : (static_cast<uint32_t>(r8) | (static_cast<uint32_t>(g8) << 8) |
                   (static_cast<uint32_t>(b8) << 16) | (static_cast<uint32_t>(a8) << 24));
            const uint32_t stride_bytes = (s.pitch >= s.width * 4u) ? s.pitch : (s.width * 4u);
            if (r.x == 0u && r.w * 4u == stride_bytes) {
                const uint64_t dst_mc = d->vram_mc_base + s.mem.vram + static_cast<uint64_t>(r.y) * stride_bytes;
                if (!gcn_emit_dma_fill(d, dst_mc, px, stride_bytes * r.h)) return false;
            } else {
                for (uint32_t row = 0u; row < r.h; ++row) {
                    const uint64_t dst_mc = d->vram_mc_base + s.mem.vram +
                                            static_cast<uint64_t>(r.y + row) * stride_bytes + r.x * 4u;
                    if (!gcn_emit_dma_fill(d, dst_mc, px, r.w * 4u)) return false;
                    if ((row & 63u) == 63u) gcn_ring_commit(d);
                }
            }
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
        }
    }

    // Whole planes of multisampled depth and with dma_clear fill by CP DMA (a constant does not depend on the
    // tiling); others, scissored or stencil-masked clears and level 0s with HTILE (the DB keeps it current) draw
    if (gpu_zs) {
        if (st.zs.driver_zs) gcn_zs_seen(d, st.zs.mem.vram, st.zs.fmt, st.zs.width, st.zs.height, st.zs.pitch);
        const P::Rect r = clear_rect(st, st.zs.width, st.zs.height);
        const bool whole = r.x == 0u && r.y == 0u && r.w == st.zs.width && r.h == st.zs.height;
        if (r.w == 0u || r.h == 0u) {
        } else if (!(d->dma_clear || st.zs.samples > 1u) || !whole || (cs && swmask != 0xFFu) || hz_of(d, st.zs, true)) {
            if (!clear_zs_draw(d, st.zs, cd, cs, swmask, r, c)) return false;
        } else {
            const uint64_t db_mc = d->vram_mc_base + st.zs.mem.vram;
            const float cl = !(c.depth > 0.0f) ? 0.0f : (c.depth >= 1.0f ? 1.0f : c.depth);
            uint32_t zval = f32_bits(c.depth);
            if (st.zs.fmt == P::PipeFmt::kZ16Unorm) {
                const uint32_t z16 = static_cast<uint32_t>(cl * 65535.0f + 0.5f);
                zval = z16 | (z16 << 16);
            } else if (is_z24s8) {
                // Z_24 words hold the depth in bits 0-23 (Mesa samples them as IMG_DATA_FORMAT_8_24)
                zval = static_cast<uint32_t>(static_cast<double>(cl) * 16777215.0 + 0.5);
            }
            uint64_t z_off = l.z_off, z_bytes = l.z_bytes, s_off = l.s_off, s_bytes = l.s_bytes;
            GcnMsLayout ml;
            if (ms_surf_layout(d, st.zs, ml)) { // the bound layers' depth and stencil slices of the 2D planes
                const uint64_t first = ml.start(db_mc), n = st.zs.layers ? st.zs.layers : 1u;
                z_off = first + ml.c.slice_bytes * st.zs.layer, z_bytes = ml.c.slice_bytes * n;
                s_off = first + ml.s_off + ml.s.slice_bytes * st.zs.layer, s_bytes = ml.s.slice_bytes * n;
            }
            if (cd && !gcn_emit_dma_fill(d, db_mc + z_off, zval, static_cast<uint32_t>(z_bytes))) return false;
            const uint32_t sb = c.stencil;
            if (cs && !gcn_emit_dma_fill(d, db_mc + s_off, sb * 0x01010101u, static_cast<uint32_t>(s_bytes)))
                return false;
            gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
        }
    }

    gcn_ring_commit(d);
    return true;
}

// Ring-ordered writes as radeonsi's buffer uploads: the shaders of earlier draws drained, then the bytes inline in
// WRITE_DATA (small) or staged in the vertex pool and copied by CP DMA; the pool waits for idle only when it wraps.
// Dword aligned destinations and sizes only.
constexpr uint32_t kRingWriteInline = 1024u;
bool ring_write_ok(const GcnDev* d, uint64_t dst, uint64_t pitch, uint32_t row, uint32_t rows) {
    return d->ring_ready && d->ring_write && !((dst | pitch | row) & 3u) && row && rows &&
           uint64_t{row} * rows <= (d->vb_pool_bytes >> 2) && gcn_mem_gpu(d, dst, pitch * (rows - 1u) + row);
}
bool ring_write(GcnDev* d, uint64_t dst, uint64_t pitch, const uint8_t* s, uint32_t row, uint32_t rows) {
    const uint32_t bytes = row * rows;
    const bool inline_data = bytes <= kRingWriteInline;
    if (!gcn_ring_wait_space(d, 8u + (inline_data ? rows * 5u + bytes / 4u : 0u))) return false;
    gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 1u));
    gcn_ring_emit(d, (4u << 8) | 0x0Fu); // VS_PARTIAL_FLUSH
    gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 1u));
    gcn_ring_emit(d, (4u << 8) | 0x10u); // PS_PARTIAL_FLUSH
    gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 1u));
    gcn_ring_emit(d, (4u << 8) | 0x07u); // CS_PARTIAL_FLUSH
    if (inline_data) {
        for (uint32_t r = 0u; r < rows; ++r) {
            const uint64_t mc = d->vram_mc_base + dst + pitch * r;
            gcn_ring_emit(d, pm4_type3(kPm4WriteData, 3u + row / 4u));
            gcn_ring_emit(d, (5u << 8) | (1u << 20)); // DST_SEL memory, WR_CONFIRM, ENGINE_SEL ME
            gcn_ring_emit(d, static_cast<uint32_t>(mc));
            gcn_ring_emit(d, static_cast<uint32_t>(mc >> 32));
            for (uint32_t i = 0u; i < row; i += 4u) gcn_ring_emit(d, abi::rd_le32(s + size_t{r} * row + i));
        }
    } else {
        volatile uint32_t* stg = nullptr;
        const uint64_t stg_mc = gcn_alloc_vb(d, bytes, &stg);
        for (uint32_t i = 0u; i < bytes; i += 4u) {
            uint32_t v;
            __builtin_memcpy(&v, s + i, 4u);
            stg[i / 4u] = v;
        }
        gcn_hdp_flush(d);
        for (uint32_t r = 0u; r < rows; ++r)
            if (!gcn_emit_dma_copy(d, d->vram_mc_base + dst + pitch * r, stg_mc + uint64_t{r} * row, row)) return false;
    }
    gcn_ring_commit(d);
    d->tc_dirty = true;
    return true;
}

bool pipe_write_rows_hook(FbDev* self, uint64_t dst, uint64_t pitch, const void* data, uint32_t row, uint32_t rows) {
    gcn_op(gcn_dev(self), 'W');
    GcnDev* d = gcn_dev(self);
    if (!row || !rows) return true;
    if (ring_write_ok(d, dst, pitch, row, rows)) return ring_write(d, dst, pitch, static_cast<const uint8_t*>(data), row, rows);
    volatile uint8_t* p = gcn_mem_cpu(d, dst, pitch * (rows - 1u) + row);
    if (!p) return false;
    cpu_write_wait(d, dst, dst + pitch * (rows - 1u) + row);
    const auto* s = static_cast<const uint8_t*>(data);
    for (uint32_t r = 0u; r < rows; ++r)
        for (uint32_t i = 0u; i < row; ++i) p[pitch * r + i] = s[size_t{r} * row + i];
    gcn_hdp_flush(d);
    d->tc_dirty = true;
    return true;
}

bool pipe_write_hook(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    gcn_op(gcn_dev(self), 'W');
    GcnDev* d = gcn_dev(self);
    if (bytes && ring_write_ok(d, dst, bytes, bytes, 1u)) return ring_write(d, dst, bytes, static_cast<const uint8_t*>(data), bytes, 1u);
    volatile uint8_t* p = gcn_mem_cpu(d, dst, bytes);
    if (!p) return false;
    if (bytes == 0u) return true;
    cpu_write_wait(d, dst, dst + bytes);
    const auto* s = static_cast<const uint8_t*>(data);
    const uint32_t dw = ((dst & 3u) == 0u) ? (bytes >> 2) : 0u;
    if (dw > 0u) {
        auto* p32 = reinterpret_cast<volatile uint32_t*>(p);
        for (uint32_t i = 0u; i < dw; ++i) {
            uint32_t v;
            __builtin_memcpy(&v, s + i * 4u, 4u);
            p32[i] = v;
        }
    }
    for (uint32_t i = dw * 4u; i < bytes; ++i) p[i] = s[i];
    gcn_hdp_flush(d);
    d->tc_dirty = true;
    return true;
}

bool pipe_copy_hook(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    gcn_op(gcn_dev(self), 'Y');
    GcnDev* d = gcn_dev(self);
    if (bytes == 0u) return true;
    if (!gcn_mem_gpu(d, dst, bytes) || !gcn_mem_gpu(d, src, bytes)) return false;
    if (!d->ring_ready || bytes > 0xFFFFFFFFu) return false;
    gcn_pipe_flush_rt(d);
    if (!gcn_emit_dma_copy(d, d->vram_mc_base + dst, d->vram_mc_base + src, static_cast<uint32_t>(bytes))) {
        return false;
    }
    gcn_emit_cache_sync(d, kCoherTcActionEna | kCoherTcl1ActionEna | kCoherCbActionEna | kCoherCb0DestBaseEna);
    gcn_ring_commit(d);
    d->tc_dirty = true;
    return true;
}

// Blit as a rectangle sampling the source (util_blitter_blit_generic): texel fetch when unscaled, filtered
// normalized samples when scaled; depth surfaces of one format copy depth through the Z export
bool is_draw_depth(P::PipeFmt f) { return f == P::PipeFmt::kZ16Unorm || f == P::PipeFmt::kZ32Float; }

// Why a blit cannot draw: formats the CB or the texture unit lacks, depth the DB does not hold
// The uint format of an element size, kNone without one
P::PipeFmt raw_uint_fmt(uint32_t bytes) {
    switch (bytes) {
    case 1u: return P::PipeFmt::kR8Uint;
    case 2u: return P::PipeFmt::kR16Uint;
    case 4u: return P::PipeFmt::kR32Uint;
    case 8u: return P::PipeFmt::kR32G32Uint;
    case 16u: return P::PipeFmt::kR32G32B32A32Uint;
    default: return P::PipeFmt::kNone;
    }
}
const char* blit_draw_refusal(const P::Surface& ds, const P::Surface& ss, uint32_t& val) {
    const bool depth = P::fmt_info(ds.fmt).kind == P::kDepth;
    GcnZsLayout l;
    if (depth) {
        if (ss.fmt != ds.fmt) return val = pipe_ev(ss.fmt), "depth blit between formats";
        if (!is_draw_depth(ds.fmt)) return val = pipe_ev(ds.fmt), "depth blit format";
        if (const char* why = zs_refusal(nullptr, ds, l, val)) return why;
        if (db_layout(ss) && zs_refusal(nullptr, ss, l, val)) return "depth blit source layout";
    } else if (!map_cb_fmt(ds.fmt).valid || map_cb_fmt(ds.fmt).internal) {
        return val = pipe_ev(ds.fmt), "blit destination format";
    }
    if (!map_tex_fmt(ss.fmt).valid || map_tex_fmt(ss.fmt).internal) return val = pipe_ev(ss.fmt), "blit source format";
    // integer texels pass through as raw words: both sides integer or neither
    if (!depth && P::fmt_is_integer(ss.fmt) != P::fmt_is_integer(ds.fmt))
        return val = pipe_ev(ss.fmt), "blit between integer and other formats";
    // linear colour destinations off the CB's 256-byte base alignment take the staged draw (CP DMA rows of dwords)
    if ((ds.mem.vram & 255u) && (depth || !ds.pitch || col_layout(ds) || ((ds.mem.vram | ds.pitch) & 3u)))
        return "blit destination alignment";
    if (depth && (ss.mem.vram & 255u)) return "blit source alignment";
    return nullptr;
}

// Staging of internal copies in the vertex pool: rows of 256-byte aligned pitch, bands that leave room for
// the copy's draws (rect_draw reserves 64 KiB each) so the pool does not wrap under them
constexpr uint32_t kZsDrawReserve = 11u * (65536u + 256u) + 512u;
uint32_t zs_band_rows(const GcnDev* d, uint32_t row_bytes, uint32_t h) {
    const uint32_t room = d->vb_pool_bytes > kZsDrawReserve ? d->vb_pool_bytes - kZsDrawReserve : 0u;
    const uint32_t rows = row_bytes ? room / row_bytes : 0u;
    return rows < h ? rows : h;
}
uint64_t zs_staging(GcnDev* d, uint32_t bytes, volatile uint32_t** cpu) {
    gcn_reserve_vb(d, bytes + kZsDrawReserve);
    d->vb_write_off = (d->vb_write_off + 255u) & ~255u;
    return gcn_alloc_vb(d, bytes, cpu) - d->vram_mc_base;
}

// Linear colour targets the CB takes: pitch in pixels a multiple of max(8, 64 / bpe) (AddrLib SiLib's linear
// pitch alignment); tiled chains and multisampled layouts are pitch 0
bool cb_linear_pitch_ok(const P::Surface& s) {
    const uint32_t bpe = P::fmt_info(s.fmt).bytes, a = 64u / bpe > 8u ? 64u / bpe : 8u;
    return !s.pitch || !bpe || (s.pitch % bpe == 0u && (s.pitch / bpe) % a == 0u);
}
bool blit_draw_tc(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const float tc_px[4],
                  abi::PipeFilter filter, bool scaled);
// Blit draws into targets of other pitches: bands drawn into staging rows of the vertex pool, then copied to the
// destination rows by CP DMA (radeonsi blits to such pitches through a temporary as well)
bool blit_draw_staged(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const float tc_px[4],
                      abi::PipeFilter filter, bool scaled) {
    const uint32_t bpe = P::fmt_info(ds.fmt).bytes, row = dr.w * bpe, sp = (row + 255u) & ~255u;
    const uint32_t band = zs_band_rows(d, sp, dr.h);
    if (!band) return no(d, "blit staging width", dr.w);
    for (uint32_t r = 0u; r < dr.h; r += band) {
        const uint32_t n = dr.h - r < band ? dr.h - r : band;
        volatile uint32_t* stg = nullptr;
        P::Surface ls = ds;
        ls.width = dr.w, ls.height = n, ls.pitch = sp, ls.layers = 1u, ls.layer_stride = 0u;
        ls.mem = {zs_staging(d, sp * n, &stg), uint64_t{sp} * n};
        const float dy = tc_px[3] - tc_px[1];
        const float tc[4] = {tc_px[0], tc_px[1] + dy * static_cast<float>(r) / static_cast<float>(dr.h), tc_px[2],
                             tc_px[1] + dy * static_cast<float>(r + n) / static_cast<float>(dr.h)};
        if (!blit_draw_tc(d, ls, {0u, 0u, dr.w, n}, ss, tc, filter, scaled)) return false;
        d->pipe_cb_dirty = true;
        gcn_pipe_flush_rt(d);
        for (uint32_t i = 0u; i < n; ++i) {
            const uint64_t dmc = d->vram_mc_base + ds.mem.vram + uint64_t{dr.y + r + i} * ds.pitch + uint64_t{dr.x} * bpe;
            if (!gcn_emit_dma_copy(d, dmc, d->vram_mc_base + ls.mem.vram + uint64_t{i} * sp, row)) return false;
            if ((i & 63u) == 63u) gcn_ring_commit(d);
        }
        gcn_emit_cache_sync(d, kCoherTcActionEna | kCoherTcl1ActionEna);
        d->tc_dirty = true;
    }
    return true;
}

// tc: source pixels at the rectangle's corners (x0, y0, x1, y1)
bool blit_draw_tc(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const float tc_px[4],
                  abi::PipeFilter filter, bool scaled) {
    const bool depth = is_draw_depth(ds.fmt);
    if (!depth && (!cb_linear_pitch_ok(ds) || (ds.mem.vram & 255u)))
        return blit_draw_staged(d, ds, dr, ss, tc_px, filter, scaled);
    if (col_layout(ss) && !ss.level && !fc_eliminate(d, ss.mem.vram)) return false;
    if (!ss.level && !hz_decompress(d, ss.mem.vram)) return false;
    P::State* st = meta_state(d);
    if (!st) return no(d, "out of memory");
    const MetaSh fs = depth ? (scaled ? kMetaSampleZ : kMetaFetchZ) : scaled ? kMetaSample : kMetaFetch;
    // sRGB copies of one format move the encoded words (decoding and encoding again need not round-trip)
    const bool raw_srgb = !scaled && ds.fmt == ss.fmt && P::fmt_info(ss.fmt).srgb;
    auto linear = [raw_srgb](P::PipeFmt f) {
        return !raw_srgb ? f : f == P::PipeFmt::kB8G8R8A8Srgb ? P::PipeFmt::kB8G8R8A8Unorm : P::PipeFmt::kR8G8B8A8Unorm;
    };
    st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
    st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, fs));
    if (depth) {
        st->zs = ds;
        st->ds.depth_test = st->ds.depth_write = true;
        st->ds.depth_func = abi::PipeCompare::kAlways;
    } else {
        st->color[0] = ds, st->ncolor = 1u;
        st->color[0].fmt = linear(ds.fmt);
    }
    P::TexBinding& tb = st->tex[1][0];
    tb.tex.mem = ss.mem, tb.tex.fmt = linear(ss.fmt), tb.tex.target = abi::PipeTexTarget::k2D;
    tb.tex.width = ss.width, tb.tex.height = ss.height, tb.tex.pitch = ss.pitch;
    GcnTexLevel tl;
    if (col_tiled_level(d, ss, tl)) { // the level and layer as a 2D view of the tiled chain (BASE_LEVEL, BASE_ARRAY)
        tb.tex = chain_tex(ss);
        tb.tex.fmt = linear(ss.fmt), tb.tex.target = abi::PipeTexTarget::k2D;
        tb.tex.base_level = tb.tex.max_level = ss.level, tb.tex.first_layer = ss.layer, tb.tex.layers = 1u;
    }
    GcnZsLayout sl;
    if (db_layout(ss) && zs_surf_layout(ss, sl)) {
        tb.tex.mem = {ss.mem.vram + sl.z_off, sl.z_bytes};
        tb.tex.driver_zs = true, tb.tex.pitch = sl.pitch_px * sl.z_bpp;
    }
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    // Unscaled blits sample the nearest texel; scaled ones filter as asked (depth: linear mip reductions)
    tb.samp.min = tb.samp.mag = !scaled ? abi::PipeFilter::kNearest : filter;
    tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.min_lod = tb.samp.max_lod = 0.0f;
    float tc[4] = {tc_px[0], tc_px[1], tc_px[2], tc_px[3]};
    if (scaled) {
        tc[0] /= static_cast<float>(ss.width), tc[2] /= static_cast<float>(ss.width);
        tc[1] /= static_cast<float>(ss.height), tc[3] /= static_cast<float>(ss.height);
    }
    return rect_draw(d, *st, dr, ds.width, ds.height, 0.0f, tc);
}
bool blit_draw(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    const float tc[4] = {static_cast<float>(sr.x + (mirror_x ? sr.w : 0u)), static_cast<float>(sr.y + (mirror_y ? sr.h : 0u)),
                         static_cast<float>(sr.x + (mirror_x ? 0u : sr.w)), static_cast<float>(sr.y + (mirror_y ? 0u : sr.h))};
    return blit_draw_tc(d, ds, dr, ss, tc, filter, dr.w != sr.w || dr.h != sr.h);
}

// Nearest-texel view of memory: tiled is the DB layout (tile index 0), else LINEAR_GENERAL
void tex_view(P::TexBinding& tb, uint64_t vram, uint64_t size, P::PipeFmt f, uint32_t w, uint32_t h, uint32_t pitch,
              bool tiled) {
    tb = P::TexBinding{};
    tb.tex.mem = {vram, size}, tb.tex.fmt = f, tb.tex.target = abi::PipeTexTarget::k2D;
    tb.tex.width = w, tb.tex.height = h, tb.tex.pitch = pitch, tb.tex.driver_zs = tiled;
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = abi::PipeFilter::kNearest;
    tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.min_lod = tb.samp.max_lod = 0.0f;
}

// Depth and stencil views of a Z24S8 or Z32FS8 source: the DB layout's depth plane (8_24 / 32 float) and STENCIL_8
// plane, or linear packed texels: Z24S8 as 8_24 and its words (stencil in bits 24-31), Z32FS8 as the depth word of
// 32_32 and the second word (stencil in bits 0-7); returns the stencil shift
uint32_t zs_views(const P::Surface& ss, P::TexBinding& zv, P::TexBinding& sv) {
    GcnZsLayout l;
    const bool f32 = ss.fmt == P::PipeFmt::kZ32FloatS8X24Uint;
    if (db_layout(ss) && zs_surf_layout(ss, l)) {
        tex_view(zv, ss.mem.vram + l.z_off, l.z_bytes, f32 ? P::PipeFmt::kZ32Float : P::PipeFmt::kZ24UnormS8Uint,
                 ss.width, ss.height, l.pitch_px * 4u, true);
        tex_view(sv, ss.mem.vram + l.s_off, l.s_bytes, P::PipeFmt::kR8Uint, ss.width, ss.height, l.pitch_px, true);
        return 0u;
    }
    tex_view(zv, ss.mem.vram, ss.mem.size, ss.fmt, ss.width, ss.height, ss.pitch, false);
    tex_view(sv, ss.mem.vram, ss.mem.size, f32 ? P::PipeFmt::kR32G32Uint : P::PipeFmt::kR32Uint, ss.width, ss.height,
             ss.pitch, false);
    if (f32) sv.tex.swizzle[0] = abi::kPipeSwzG;
    return f32 ? 0u : 24u;
}

// Depth/stencil into a DB layout target: depth through the depth view with the depth export, then the stencil bits as
// eight REPLACE passes that discard where the bit is clear (util_blitter's stencil copy without stencil export)
bool blit_zs(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const float tc[4]) {
    if (!ss.level && !hz_decompress(d, ss.mem.vram)) return false;
    P::TexBinding zv, sv;
    const uint32_t shift = zs_views(ss, zv, sv);
    P::State* st = meta_state(d);
    if (!st) return no(d, "out of memory");
    st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
    st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaFetchZ));
    st->zs = ds;
    st->ds.depth_test = st->ds.depth_write = true;
    st->ds.depth_func = abi::PipeCompare::kAlways;
    st->tex[1][0] = zv;
    if (!rect_draw(d, *st, dr, ds.width, ds.height, 0.0f, tc)) return false;
    P::Clear c{};
    if (!clear_zs_draw(d, ds, false, true, 0xFFu, dr, c)) return false;
    for (uint32_t bit = 0u; bit < 8u; ++bit) {
        const uint32_t sel[4] = {shift, 1u << bit, 0u, 0u};
        if (!(st = meta_state(d))) return no(d, "out of memory");
        st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
        st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaStencilBit));
        st->zs = ds;
        st->ds.stencil = true;
        P::Stencil& f = st->ds.front;
        f.func = abi::PipeCompare::kAlways;
        f.fail = f.zfail = abi::PipeStencilOp::kKeep, f.zpass = abi::PipeStencilOp::kReplace;
        f.ref = 0xFFu, f.mask = 0xFFu, f.writemask = static_cast<uint8_t>(1u << bit);
        st->ds.back = f;
        st->tex[1][0] = sv;
        st->cb[1][0].cpu = reinterpret_cast<const uint8_t*>(sel), st->cb[1][0].bytes = 16u;
        if (!rect_draw(d, *st, dr, ds.width, ds.height, 0.0f, tc)) return false;
    }
    return true;
}

// Rectangle sr of a DB layout surface as linear 32-bit words (Z24S8: z | s << 24, Z16 zero-extended, Z32F bits)
// in a NUMBER_UINT target at dst_vram, pitch_px words per row; Z32FS8 takes one plane per draw (stencil: plane 1)
bool zs_detile_draw(GcnDev* d, const P::Surface& ss, const GcnZsLayout& l, const P::Rect& sr, uint64_t dst_vram,
                    uint32_t pitch_px, uint32_t plane = 0u) {
    P::State* st = meta_state(d);
    if (!st) return no(d, "out of memory");
    const bool packed = l.stencil && ss.fmt == P::PipeFmt::kZ24UnormS8Uint;
    st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
    st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, packed ? kMetaDetileZS : kMetaFetch));
    P::Surface& c = st->color[0];
    c.fmt = P::PipeFmt::kR32Uint, c.width = pitch_px, c.height = sr.h, c.pitch = pitch_px * 4u;
    c.mem = {dst_vram, uint64_t{pitch_px} * 4u * sr.h};
    st->ncolor = 1u;
    if (plane)
        tex_view(st->tex[1][0], ss.mem.vram + l.s_off, l.s_bytes, P::PipeFmt::kR8Uint, ss.width, ss.height, l.pitch_px,
                 true);
    else
        tex_view(st->tex[1][0], ss.mem.vram + l.z_off, l.z_bytes,
                 l.z_bpp == 2u ? P::PipeFmt::kR16Uint : P::PipeFmt::kR32Uint, ss.width, ss.height, l.pitch_px * l.z_bpp,
                 true);
    if (packed)
        tex_view(st->tex[1][1], ss.mem.vram + l.s_off, l.s_bytes, P::PipeFmt::kR8Uint, ss.width, ss.height, l.pitch_px,
                 true);
    const float tc[4] = {static_cast<float>(sr.x), static_cast<float>(sr.y), static_cast<float>(sr.x + sr.w),
                         static_cast<float>(sr.y + sr.h)};
    return rect_draw(d, *st, {0u, 0u, sr.w, sr.h}, pitch_px, sr.h, 0.0f, tc);
}

// Reads x, y, w, h of a DB layout surface as packed texels (gpu::pipe layout of its format) into dst rows of dpitch
// bytes, through detile draws
bool zs_read(GcnDev* d, const P::Surface& ss, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* dst,
             size_t dpitch) {
    GcnZsLayout l;
    uint32_t val = FbDev::kPipeNoReasonVal;
    if (const char* why = zs_refusal(nullptr, ss, l, val)) return no(d, why, val);
    if (uint64_t{x} + w > ss.width || uint64_t{y} + h > ss.height) return no(d, "depth read region");
    if (!ss.level && !hz_decompress(d, ss.mem.vram)) return false;
    // Z32FS8: words of both planes, the stencil plane's after the depth plane's
    const uint32_t bpp = P::fmt_info(ss.fmt).bytes, pitch_px = (w + 63u) & ~63u, planes = bpp / 4u ? bpp / 4u : 1u;
    const uint32_t band = zs_band_rows(d, pitch_px * 4u * planes, h);
    if (!band) return no(d, "depth read width", w);
    gcn_pipe_flush_rt(d);
    for (uint32_t r = 0u; r < h; r += band) {
        const uint32_t n = h - r < band ? h - r : band;
        volatile uint32_t* stg = nullptr;
        const uint64_t sv = zs_staging(d, pitch_px * 4u * n * planes, &stg);
        for (uint32_t p = 0u; p < planes; ++p)
            if (!zs_detile_draw(d, ss, l, {x, y + r, w, n}, sv + uint64_t{pitch_px} * 4u * n * p, pitch_px, p))
                return false;
        d->pipe_cb_dirty = true;
        gcn_pipe_flush_rt(d);
        gcn_wait_idle(&d->base);
        gcn_hdp_flush(d);
        for (uint32_t i = 0u; i < n; ++i) {
            uint8_t* row = dst + size_t{r + i} * dpitch;
            for (uint32_t j = 0u; j < w; ++j)
                for (uint32_t p = 0u; p < planes; ++p) {
                    const uint32_t v = abi::le32_to_cpu(stg[(size_t{p} * n + i) * pitch_px + j]);
                    for (uint32_t b = 0u; b < bpp / planes; ++b)
                        row[size_t{j} * bpp + p * 4u + b] = static_cast<uint8_t>(v >> (8u * b));
                }
        }
    }
    return true;
}

// Writes packed texels (gpu::pipe layout, src rows of spitch bytes) to x, y, w, h of a DB layout surface: staged
// linear rows, then draws that place them in the DB layout
bool zs_write(GcnDev* d, const P::Surface& ds, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint8_t* src,
              size_t spitch) {
    GcnZsLayout l;
    uint32_t val = FbDev::kPipeNoReasonVal;
    if (const char* why = zs_refusal(nullptr, ds, l, val)) return no(d, why, val);
    if (uint64_t{x} + w > ds.width || uint64_t{y} + h > ds.height) return no(d, "depth write region");
    const uint32_t bpp = P::fmt_info(ds.fmt).bytes, pitch = lin_pitch_bytes(w * bpp, bpp);
    const uint32_t band = zs_band_rows(d, pitch, h);
    if (!band) return no(d, "depth write width", w);
    gcn_pipe_flush_rt(d);
    for (uint32_t r = 0u; r < h; r += band) {
        const uint32_t n = h - r < band ? h - r : band;
        volatile uint32_t* stg = nullptr;
        P::Surface ls;
        ls.fmt = ds.fmt, ls.width = w, ls.height = n, ls.pitch = pitch;
        ls.mem = {zs_staging(d, pitch * n, &stg), uint64_t{pitch} * n};
        auto* s8 = reinterpret_cast<volatile uint8_t*>(stg);
        for (uint32_t i = 0u; i < n; ++i)
            for (uint32_t b = 0u; b < w * bpp; ++b) s8[size_t{i} * pitch + b] = src[size_t{r + i} * spitch + b];
        gcn_hdp_flush(d);
        const P::Rect dr{x, y + r, w, n};
        const float tc[4] = {0.0f, 0.0f, static_cast<float>(w), static_cast<float>(n)};
        const bool ok = l.stencil ? blit_zs(d, ds, dr, ls, tc)
                                  : blit_draw(d, ds, dr, ls, {0u, 0u, w, n}, abi::PipeFilter::kNearest, false, false);
        if (!ok) return false;
        if (ds.driver_zs) gcn_zs_seen(d, ds.mem.vram, ds.fmt, ds.width, ds.height, ds.pitch);
    }
    return true;
}

// Level and layer of a depth texture as gpu-srv makes its surface: a driver_zs BO or a slice of the driver layout
P::Surface zs_tex_surface(const P::Texture& t, uint32_t level, uint32_t layer = 0u) {
    P::Surface s;
    s.mem = t.mem, s.fmt = t.fmt, s.level = level, s.layer = layer, s.target = t.target;
    s.width = t.width >> level ? t.width >> level : 1u, s.height = t.height >> level ? t.height >> level : 1u;
    if (t.driver_layout) {
        s.tex_width = t.width, s.tex_height = t.height, s.depth = t.depth, s.levels = t.levels;
    } else {
        s.pitch = t.pitch && !level ? t.pitch : s.width * P::fmt_info(t.fmt).bytes, s.driver_zs = t.driver_zs;
    }
    return s;
}
bool zs_tex(const P::Texture& t, uint32_t level, uint32_t layer) {
    return P::fmt_info(t.fmt).kind == P::kDepth && level < t.levels &&
           ((t.driver_zs && !layer) || (t.driver_layout && layer < t.depth));
}

} // namespace

bool col_upload(GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, const uint8_t* data, bool& done);
bool col_download(GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                  uint32_t h, uint8_t* data, bool& done);

void gcn_zs_seen(GcnDev* d, uint64_t vram, P::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t pitch) {
    for (GcnZsSeen& z : d->zs_seen)
        if (z.vram == vram) {
            z.fmt = fmt, z.width = width, z.height = height, z.pitch = pitch;
            return;
        }
    d->zs_seen.push({vram, fmt, width, height, pitch});
}

namespace {

void hw_vram_free_hook(FbDev* self, uint64_t vram_off, uint64_t bytes) {
    GcnDev* d = gcn_dev(self);
    so_forget(d, vram_off, uint64_t{vram_off} + bytes);
    fc_drop(d, vram_off, uint64_t{vram_off} + bytes);
    hz_drop(d, vram_off, uint64_t{vram_off} + bytes);
    for (size_t i = 0u; i < d->zs_seen.size();) {
        if (d->zs_seen[i].vram >= vram_off && d->zs_seen[i].vram < uint64_t{vram_off} + bytes) {
            d->zs_seen[i] = d->zs_seen.back();
            d->zs_seen.pop();
        } else {
            ++i;
        }
    }
}

// Readback of DB layout depth (gpu-srv reads everything else linearly)
bool hw_read_rect_hook(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y,
                       uint32_t w, uint32_t h, uint32_t* dst) {
    GcnDev* d = gcn_dev(self);
    (void)pitch;
    if (level_off || !d->ring_ready) return false;
    for (const GcnZsSeen& z : d->zs_seen) {
        if (z.vram != vram_off || P::fmt_info(z.fmt).bytes != 4u) continue;
        GcnZsLayout l;
        if (!gcn_zs_layout(z.fmt, z.width, z.height, z.pitch, l)) return false;
        P::Surface s;
        s.fmt = z.fmt, s.width = z.width, s.height = z.height, s.pitch = z.pitch, s.driver_zs = true;
        s.mem = {z.vram, l.total};
        return zs_read(d, s, x, y, w, h, reinterpret_cast<uint8_t*>(dst), size_t{w} * 4u);
    }
    return false;
}

// Copies a region of a colour chain level and layer from or to rows of whole elements at data; false outside the
// level or without a CPU view of VRAM. Linear chains are rows of the level pitch, compressed ones 1D or 2D tiled.
// Uploads and reads of tiled levels go through the GPU (col_upload, col_download); this CPU copy remains for reads
// of linear levels and as their fallback (no ring, texel sizes without a UINT format, upload_gpu off).
bool col_copy(GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, uint8_t* data, bool to_tex) {
    GcnTexLevel l;
    GcnMacroLayout ml;
    const uint32_t lw = t.width >> level ? t.width >> level : 1u, lh = t.height >> level ? t.height >> level : 1u;
    volatile uint8_t* base = gcn_mem_cpu(d, t.mem.vram, t.mem.size);
    if (!base || !t.driver_layout || !col_chain(t) || !col_chain_level(d, t, level, layer, l, &ml) ||
        x > lw || w > lw - x || y > lh || h > lh - y)
        return false;
    const uint32_t bpe = P::fmt_info(t.fmt).bytes, blk = tex_blk(t.fmt);
    if ((x | y) % blk) return false;
    const bool tiled = l.tile_index != kGcnTileLinearAligned;
    const uint32_t ex = x / blk, ey = y / blk, ew = (w + blk - 1u) / blk, eh = (h + blk - 1u) / blk;
    // 2D levels address the slice from the level's first: banks rotate by slice
    volatile uint8_t* lvl = base + l.off - (l.macro ? uint64_t{layer} * l.slice_bytes : 0u);
    for (uint32_t r = 0u; r < eh; ++r)
        for (uint32_t e = 0u; e < ew; ++e) {
            const uint64_t at = l.macro ? gcn_tile2d_off(ml, ex + e, ey + r, layer, l.pitch_px, l.height, bpe)
                                : tiled ? gcn_tile1d_off(ex + e, ey + r, l.pitch_px, bpe)
                                        : (uint64_t{ey + r} * l.pitch_px + ex + e) * bpe;
            uint8_t* p = data + (size_t{r} * ew + e) * bpe;
            for (uint32_t b = 0u; b < bpe; ++b)
                if (to_tex) lvl[at + b] = p[b];
                else p[b] = lvl[at + b];
        }
    return true;
}

bool pipe_tex_write_hook_do(FbDev* self, const P::Texture& tex, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                         uint32_t w, uint32_t h, const void* data) {
    gcn_op(gcn_dev(self), 'T');
    GcnDev* d = gcn_dev(self);
    if (tex.driver_layout && P::fmt_info(tex.fmt).kind != P::kDepth) {
        GcnTexLevel l;
        if (!col_chain(tex) || !col_chain_level(d, tex, level, layer, l)) return no(d, "texture region");
        if (!level && !fc_eliminate(d, tex.mem.vram)) return false;
        bool done = false;
        if (!col_upload(d, tex, level, layer, x, y, w, h, static_cast<const uint8_t*>(data), done)) return false;
        if (done) return true;
        if (d->ring_ready) gcn_wait_idle(self); // draws may still sample it
        if (!col_copy(d, tex, level, layer, x, y, w, h, static_cast<uint8_t*>(const_cast<void*>(data)), true))
            return no(d, "texture region");
        gcn_hdp_flush(d);
        d->tc_dirty = true;
        return true;
    }
    if (!zs_tex(tex, level, layer)) return no(d, "driver layout texture");
    if (!d->ring_ready) return no(d, "no command ring");
    return zs_write(d, zs_tex_surface(tex, level, layer), x, y, w, h, static_cast<const uint8_t*>(data),
                    size_t{w} * P::fmt_info(tex.fmt).bytes);
}

bool pipe_tex_read_hook(FbDev* self, const P::Texture& tex, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                        uint32_t w, uint32_t h, void* data) {
    gcn_op(gcn_dev(self), 'R');
    GcnDev* d = gcn_dev(self);
    if (tex.driver_layout && P::fmt_info(tex.fmt).kind != P::kDepth) {
        GcnTexLevel l;
        if (!col_chain(tex) || !col_chain_level(d, tex, level, layer, l)) return no(d, "texture region");
        if (!level && !fc_eliminate(d, tex.mem.vram)) return false;
        bool done = false;
        if (!col_download(d, tex, level, layer, x, y, w, h, static_cast<uint8_t*>(data), done)) return false;
        if (done) return true;
        gcn_wait_idle(self); // after the draws that rendered to it
        gcn_hdp_flush(d);
        if (!col_copy(d, tex, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false)) return no(d, "texture region");
        return true;
    }
    if (!zs_tex(tex, level, layer)) return no(d, "driver layout texture");
    if (!d->ring_ready) return no(d, "no command ring");
    return zs_read(d, zs_tex_surface(tex, level, layer), x, y, w, h, static_cast<uint8_t*>(data),
                   size_t{w} * P::fmt_info(tex.fmt).bytes);
}

// Blits that involve the DB layout without a draw of the destination's own: Z24S8 targets (depth, then stencil
// bits) and DB layout sources into linear depth (detile, then rows to the linear destination)
bool zs_blit(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const P::Rect& sr,
             bool mirror_x, bool mirror_y, bool& handled) {
    handled = false;
    if (ds.fmt != ss.fmt) return false;
    if (db_layout(ds) && P::fmt_has_stencil(ds.fmt)) {
        GcnZsLayout l;
        uint32_t val = FbDev::kPipeNoReasonVal;
        if (const char* why = zs_refusal(nullptr, ds, l, val)) return handled = true, no(d, why, val);
        if (!db_layout(ss) && ((ss.mem.vram & 255u) || (ss.pitch & 255u))) return false;
        handled = true;
        const float tc[4] = {static_cast<float>(sr.x + (mirror_x ? sr.w : 0u)),
                             static_cast<float>(sr.y + (mirror_y ? sr.h : 0u)),
                             static_cast<float>(sr.x + (mirror_x ? 0u : sr.w)),
                             static_cast<float>(sr.y + (mirror_y ? 0u : sr.h))};
        gcn_pipe_flush_rt(d);
        return blit_zs(d, ds, dr, ss, tc);
    }
    if (!db_layout(ss) || db_layout(ds) || dr.w != sr.w || dr.h != sr.h) return false;
    // Unscaled DB layout to linear (GL's flipped copies into depth textures): rows mirrored on the way out
    handled = true;
    const uint32_t bpp = P::fmt_info(ds.fmt).bytes;
    const uint32_t dpitch = ds.pitch ? ds.pitch : ds.width * bpp;
    volatile uint8_t* const base = gcn_mem_cpu(d, ds.mem.vram, uint64_t{dpitch} * (dr.y + dr.h));
    if (uint64_t{dr.x} + dr.w > ds.width || uint64_t{dr.y} + dr.h > ds.height || !base)
        return no(d, "blit destination region");
    gpu::Vec<uint8_t> tmp;
    if (!tmp.resize(size_t{sr.w} * sr.h * bpp)) return no(d, "out of memory");
    if (!zs_read(d, ss, sr.x, sr.y, sr.w, sr.h, tmp.data(), size_t{sr.w} * bpp)) return false;
    for (uint32_t i = 0u; i < dr.h; ++i) {
        const uint8_t* srow = tmp.data() + size_t{mirror_y ? dr.h - 1u - i : i} * sr.w * bpp;
        volatile uint8_t* drow = base + size_t{dr.y + i} * dpitch + size_t{dr.x} * bpp;
        for (uint32_t j = 0u; j < dr.w; ++j)
            for (uint32_t b = 0u; b < bpp; ++b) drow[size_t{j} * bpp + b] = srow[size_t{mirror_x ? dr.w - 1u - j : j} * bpp + b];
    }
    gcn_hdp_flush(d);
    d->tc_dirty = true;
    return true;
}

} // namespace

// --- Blits of multisampled surfaces (pipe_blit_region): unscaled; to one sample the average of the colour samples
// (integer formats, depth and stencil take sample 0), from one sample to all samples, between equal counts sample by
// sample through the sample mask ---
P::TexBinding ms_binding(const P::Surface& s, P::PipeFmt f, bool stencil) {
    P::TexBinding tb;
    tb.tex.mem = s.mem, tb.tex.fmt = f, tb.tex.target = abi::PipeTexTarget::k2DMS;
    tb.tex.width = s.tex_width, tb.tex.height = s.tex_height, tb.tex.depth = s.depth, tb.tex.samples = s.samples;
    tb.tex.driver_layout = true, tb.tex.driver_zs = stencil, tb.tex.first_layer = s.layer, tb.tex.layers = 1u;
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = abi::PipeFilter::kNearest;
    tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.min_lod = tb.samp.max_lod = 0.0f;
    return tb;
}
P::PipeFmt depth_plane_fmt(P::PipeFmt f) { return f == P::PipeFmt::kZ32FloatS8X24Uint ? P::PipeFmt::kZ32Float : f; }

// Depth and stencil of sample `sample` of ss (single-sampled: its texel) into the samples smask (0: all) of ds;
// linear: single-sampled depth filtered at tc (mip reductions as util_gen_mipmap), stencil stays the nearest texel
bool ms_zs_copy(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const float tc[4],
                uint32_t aspects, uint32_t sample, uint32_t smask, bool linear = false) {
    const bool ms = ss.samples > 1u;
    if (!ms && !ss.level && !hz_decompress(d, ss.mem.vram)) return false;
    P::TexBinding zv, sv;
    uint32_t shift = 0u;
    if (ms) zv = ms_binding(ss, depth_plane_fmt(ss.fmt), false), sv = ms_binding(ss, P::PipeFmt::kR8Uint, true);
    else shift = zs_views(ss, zv, sv);
    const bool filt = linear && !ms;
    if (filt) zv.samp.min = zv.samp.mag = abi::PipeFilter::kLinear;
    const float tcn[4] = {tc[0] / static_cast<float>(ss.width), tc[1] / static_cast<float>(ss.height),
                          tc[2] / static_cast<float>(ss.width), tc[3] / static_cast<float>(ss.height)};
    auto pass = [&](MetaSh fs, const P::TexBinding* tex, uint32_t kind, uint32_t bit) {
        P::State* st = meta_state(d);
        if (!st) return no(d, "out of memory");
        const uint32_t cb[4] = {ms ? sample : shift, ms ? shift : 1u << bit, 1u << bit, 0u};
        st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
        st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, fs));
        st->zs = ds;
        if (smask) st->rs.flags |= abi::kPipeRsMultisample, st->ms.mask = smask;
        if (kind == 0u) {
            st->ds.depth_test = st->ds.depth_write = true;
            st->ds.depth_func = abi::PipeCompare::kAlways;
        } else { // 1: stencil to 0, 2: set the bit where the source has it
            st->ds.stencil = true;
            P::Stencil& f = st->ds.front;
            f.func = abi::PipeCompare::kAlways;
            f.fail = f.zfail = abi::PipeStencilOp::kKeep, f.zpass = abi::PipeStencilOp::kReplace;
            f.ref = kind == 1u ? 0u : 0xFFu, f.mask = 0xFFu, f.writemask = kind == 1u ? 0xFFu : static_cast<uint8_t>(1u << bit);
            st->ds.back = f;
        }
        if (tex) st->tex[1][0] = *tex;
        st->cb[1][0].cpu = reinterpret_cast<const uint8_t*>(cb), st->cb[1][0].bytes = 16u;
        return rect_draw(d, *st, dr, ds.width, ds.height, 0.0f, fs == kMetaSampleZ ? tcn : tc);
    };
    if ((aspects & abi::kPipeBlitDepth) &&
        !pass(ms ? kMetaFetchMsZ : filt ? kMetaSampleZ : kMetaFetchZ, &zv, 0u, 0u))
        return false;
    if (!(aspects & abi::kPipeBlitStencil) || !P::fmt_has_stencil(ds.fmt)) return true;
    if (!pass(kMetaEmpty, nullptr, 1u, 0u)) return false;
    for (uint32_t bit = 0u; bit < 8u; ++bit)
        if (!pass(ms ? kMetaStencilBitMs : kMetaStencilBit, &sv, 2u, bit)) return false;
    return true;
}

// Colour of sample `sample` of ss (resolve: the average with fs kMetaResolve*) into the samples smask (0: all) of ds
bool ms_color_copy(GcnDev* d, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const float tc[4],
                   MetaSh fs, uint32_t sample, uint32_t smask) {
    P::State* st = meta_state(d);
    if (!st) return no(d, "out of memory");
    // sRGB copies of one format move the encoded words
    const bool raw = ds.fmt == ss.fmt && P::fmt_info(ss.fmt).srgb && fs == kMetaFetchMs;
    const P::PipeFmt f = !raw ? ss.fmt : ss.fmt == P::PipeFmt::kB8G8R8A8Srgb ? P::PipeFmt::kB8G8R8A8Unorm
                                                                             : P::PipeFmt::kR8G8B8A8Unorm;
    const uint32_t cb[4] = {sample, 0u, 0u, 0u};
    st->vs = reinterpret_cast<P::Shader*>(meta_shader(d, kMetaVs));
    st->fs = reinterpret_cast<P::Shader*>(meta_shader(d, fs));
    st->color[0] = ds, st->ncolor = 1u;
    if (raw) st->color[0].fmt = f;
    if (smask) st->rs.flags |= abi::kPipeRsMultisample, st->ms.mask = smask;
    st->tex[1][0] = ms_binding(ss, f, false);
    st->cb[1][0].cpu = reinterpret_cast<const uint8_t*>(cb), st->cb[1][0].bytes = 16u;
    return rect_draw(d, *st, dr, ds.width, ds.height, 0.0f, tc);
}

// Single-sampled depth/stencil into the DB layout between depth formats, of one aspect, or scaled (nearest texels,
// depth filtered for linear mip reductions; mirrored): the depth pass and the stencil bit passes; unscaled whole
// copies of one format go to pipe_blit
bool zs_convert_blit(GcnDev* d, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    uint32_t aspects = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (!P::fmt_has_stencil(ds.fmt) || !P::fmt_has_stencil(ss.fmt)) aspects &= ~abi::kPipeBlitStencil;
    const uint32_t all = abi::kPipeBlitDepth | (P::fmt_has_stencil(ds.fmt) ? abi::kPipeBlitStencil : 0u);
    if (!aspects || P::fmt_info(ds.fmt).kind != P::kDepth || P::fmt_info(ss.fmt).kind != P::kDepth ||
        (ds.fmt == ss.fmt && aspects == all && P::unscaled(b)) || !db_layout(ds))
        return false;
    if (!d->ring_ready) return no(d, "no command ring");
    GcnZsLayout l;
    uint32_t val = FbDev::kPipeNoReasonVal;
    if (const char* why = zs_refusal(nullptr, ds, l, val)) return no(d, why, val);
    if (db_layout(ss) ? zs_refusal(nullptr, ss, l, val) != nullptr : ((ss.mem.vram & 255u) || (ss.pitch & 255u)))
        return no(d, "depth blit source layout");
    const P::BlitSpan x = P::blit_span(b, 0u, ds.width, ss.width), y = P::blit_span(b, 1u, ds.height, ss.height);
    if (x.empty() || y.empty()) return true;
    const P::Rect dr{x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    const float tc[4] = {x.s0, y.s0, x.s1, y.s1};
    gcn_pipe_flush_rt(d);
    d->trace_path = 'Z';
    return ms_zs_copy(d, ds, dr, ss, tc, aspects, 0u, 0u, b.filter == abi::PipeFilter::kLinear && !P::unscaled(b));
}

// Single-sampled colour blits that the clip or the surface edges cut (no rectangles for pipe_blit), unscaled ones only
// past the source's edges (gpu-srv clips the rest exactly): one draw over the clipped pixels with the source
// coordinates at their ends
bool col_span_blit(GcnDev* d, const P::Surface& dsurf, const P::Surface& ssurf, const P::Blit& b) {
    if (!(b.mask & abi::kPipeBlitColor) || P::fmt_info(dsurf.fmt).kind == P::kDepth || P::fmt_info(ssurf.fmt).kind == P::kDepth)
        return false;
    auto lo_hi = [](int32_t a, int32_t z, int64_t& l, int64_t& h) { l = a < z ? a : z, h = a < z ? z : a; };
    int64_t dx0, dx1, dy0, dy1, sx0, sx1, sy0, sy1;
    lo_hi(b.dst[0], b.dst[2], dx0, dx1), lo_hi(b.dst[1], b.dst[3], dy0, dy1);
    lo_hi(b.src[0], b.src[2], sx0, sx1), lo_hi(b.src[1], b.src[3], sy0, sy1);
    const bool src_in = sx0 >= 0 && sy0 >= 0 && sx1 <= ssurf.width && sy1 <= ssurf.height;
    if (src_in && (P::unscaled(b) || (dx0 >= b.clip.x && dy0 >= b.clip.y && dx1 <= int64_t{b.clip.x} + b.clip.w &&
                                      dy1 <= int64_t{b.clip.y} + b.clip.h && dx1 <= dsurf.width && dy1 <= dsurf.height)))
        return false;
    if (!d->ring_ready) return no(d, "no command ring");
    const P::Surface ds = col_linear(d, dsurf), ss = col_linear(d, ssurf);
    GcnTexLevel tl;
    if ((col_layout(ds) && !col_tiled_level(d, ds, tl)) || (col_layout(ss) && !col_tiled_level(d, ss, tl)))
        return no(d, "blit surface layout");
    uint32_t val = FbDev::kPipeNoReasonVal;
    if (const char* why = blit_draw_refusal(ds, ss, val)) return no(d, why, val);
    const P::BlitSpan x = P::blit_span(b, 0u, ds.width, ss.width), y = P::blit_span(b, 1u, ds.height, ss.height);
    if (x.empty() || y.empty()) return true;
    const P::Rect dr{x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    const float tc[4] = {x.s0, y.s0, x.s1, y.s1};
    gcn_pipe_flush_rt(d);
    d->trace_path = 'S';
    return blit_draw_tc(d, ds, dr, ss, tc, b.filter, true);
}

bool pipe_blit_region_hook_do(FbDev* self, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    gcn_op(gcn_dev(self), 'G');
    GcnDev* d = gcn_dev(self);
    if (ds.samples <= 1u && ss.samples <= 1u) return zs_convert_blit(d, ds, ss, b) || col_span_blit(d, ds, ss, b);
    if (!d->ring_ready) return no(d, "no command ring");
    d->trace_path = 'M';
    if (!P::unscaled(b)) return no(d, "scaled multisampled blit");
    if (ds.samples > 1u && ss.samples > 1u && ds.samples != ss.samples) return no(d, "multisampled blit between sample counts");
    const bool depth = P::fmt_info(ds.fmt).kind == P::kDepth;
    if (depth != (P::fmt_info(ss.fmt).kind == P::kDepth) || (depth && ds.fmt != ss.fmt))
        return no(d, "multisampled blit between formats", pipe_ev(ss.fmt));
    if (!depth && P::fmt_is_integer(ds.fmt) != P::fmt_is_integer(ss.fmt))
        return no(d, "blit between integer and other formats", pipe_ev(ss.fmt));
    GcnMsLayout ml;
    if (ss.samples > 1u && !ms_surf_layout(d, ss, ml)) return no(d, "multisampled blit source layout");
    if (ds.samples > 1u && !ms_surf_layout(d, ds, ml)) return no(d, "multisampled blit destination layout");
    if (ds.samples <= 1u && (depth ? !db_layout(ds) : (ds.mem.vram & 255u) != 0u))
        return no(d, depth ? "multisampled depth resolve into linear depth" : "blit destination alignment");
    const P::BlitSpan x = P::blit_span(b, 0u, ds.width, ss.width), y = P::blit_span(b, 1u, ds.height, ss.height);
    if (x.empty() || y.empty()) return true;
    const P::Rect dr{x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    const float tc[4] = {x.s0, y.s0, x.s1, y.s1};
    gcn_pipe_flush_rt(d);
    const uint32_t aspects = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (ss.samples <= 1u || ds.samples <= 1u) { // every sample of the destination, or sample 0 / the average of the source
        if (depth) return ms_zs_copy(d, ds, dr, ss, tc, aspects, 0u, 0u);
        if (!(b.mask & abi::kPipeBlitColor)) return true;
        if (ss.samples <= 1u) {
            const P::Rect sr{static_cast<uint32_t>(x.s0 < x.s1 ? x.s0 : x.s1), static_cast<uint32_t>(y.s0 < y.s1 ? y.s0 : y.s1),
                             dr.w, dr.h};
            return blit_draw(d, ds, dr, ss, sr, abi::PipeFilter::kNearest, x.s0 > x.s1, y.s0 > y.s1);
        }
        const MetaSh fs = P::fmt_is_integer(ss.fmt) ? kMetaFetchMs : static_cast<MetaSh>(kMetaResolve2 + __builtin_ctz(ss.samples) - 1);
        return ms_color_copy(d, ds, dr, ss, tc, fs, 0u, 0u);
    }
    for (uint32_t i = 0u; i < ss.samples; ++i) {
        const bool ok = depth ? ms_zs_copy(d, ds, dr, ss, tc, aspects, i, 1u << i)
                              : !(b.mask & abi::kPipeBlitColor) || ms_color_copy(d, ds, dr, ss, tc, kMetaFetchMs, i, 1u << i);
        if (!ok) return false;
    }
    return true;
}

bool pipe_blit_hook_do(FbDev* self, const P::Surface& dsurf, const P::Rect& dr,
                    const P::Surface& ssurf, const P::Rect& sr, abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    gcn_op(gcn_dev(self), 'B');
    GcnDev* d = gcn_dev(self);
    if (!d->base.pixels) return no(d, "no CPU view of VRAM");
    // Levels and layers of linear colour chains are linear rows; tiled ones only draw
    const P::Surface ds = col_linear(d, dsurf), ss = col_linear(d, ssurf);
    GcnTexLevel tl;
    if ((col_layout(ds) && !col_tiled_level(d, ds, tl)) || (col_layout(ss) && !col_tiled_level(d, ss, tl)))
        return no(d, "blit surface layout");
    const bool tiled = col_layout(ds) || col_layout(ss);

    // DB layout depth/stencil: DMA copies only whole surfaces of one layout
    const P::FmtInfo& zfi = P::fmt_info(ds.fmt);
    const bool db_zs = db_layout(ds) || db_layout(ss);
    GcnZsLayout dl;
    if (d->ring_ready && ds.driver_zs && ss.driver_zs && ds.fmt == ss.fmt && !mirror_x && !mirror_y &&
        ds.width == ss.width && ds.height == ss.height && ds.pitch == ss.pitch &&
        dr.x == 0u && dr.y == 0u && sr.x == 0u && sr.y == 0u && dr.w == ds.width && dr.h == ds.height &&
        sr.w == dr.w && sr.h == dr.h && gcn_zs_layout(ds.fmt, ds.width, ds.height, ds.pitch, dl) &&
        dl.total <= ds.mem.size && dl.total <= ss.mem.size && dl.total <= 0xFFFFFFFFu) {
        // the source's data in memory; the destination's HTILE starts over with its next bind
        if (!hz_decompress(d, ss.mem.vram)) return false;
        hz_drop(d, ds.mem.vram, ds.mem.vram + 1u);
        gcn_pipe_flush_rt(d);
        d->trace_path = 'W';
        if (gcn_emit_dma_copy(d, d->vram_mc_base + ds.mem.vram, d->vram_mc_base + ss.mem.vram,
                              static_cast<uint32_t>(dl.total))) {
            gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna | kCoherTcActionEna | kCoherTcl1ActionEna);
            gcn_ring_commit(d);
            d->tc_dirty = true;
            return true;
        }
    }
    // Fast path: 1:1 same-format linear blit via hardware DMA
    if (d->ring_ready && !db_zs && !tiled && !mirror_x && !mirror_y && ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h) {
        gcn_pipe_flush_rt(d);
        const P::FmtInfo& fi = zfi;
        if (!fi.compressed && fi.bytes > 0u) {
            const uint32_t row_bytes = dr.w * fi.bytes;
            const uint32_t dpitch = (ds.pitch >= ds.width * fi.bytes) ? ds.pitch : (ds.width * fi.bytes);
            const uint32_t spitch = (ss.pitch >= ss.width * fi.bytes) ? ss.pitch : (ss.width * fi.bytes);
            if ((row_bytes & 3u) == 0u && ((dr.x * fi.bytes) & 3u) == 0u && ((sr.x * fi.bytes) & 3u) == 0u &&
                (ds.mem.vram & 3u) == 0u && (ss.mem.vram & 3u) == 0u) {
                d->trace_path = 'D';
                if (dr.x == 0u && sr.x == 0u && row_bytes == dpitch && dpitch == spitch) {
                    const uint64_t dmc = d->vram_mc_base + ds.mem.vram + static_cast<uint64_t>(dr.y) * dpitch;
                    const uint64_t smc = d->vram_mc_base + ss.mem.vram + static_cast<uint64_t>(sr.y) * spitch;
                    if (gcn_emit_dma_copy(d, dmc, smc, row_bytes * dr.h)) {
                        gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna | kCoherTcActionEna | kCoherTcl1ActionEna);
                        gcn_ring_commit(d);
                        d->tc_dirty = true;
                        return true;
                    }
                } else {
                    bool ok = true;
                    for (uint32_t row = 0u; row < dr.h; ++row) {
                        const uint64_t dmc = d->vram_mc_base + ds.mem.vram +
                                             static_cast<uint64_t>(dr.y + row) * dpitch + dr.x * fi.bytes;
                        const uint64_t smc = d->vram_mc_base + ss.mem.vram +
                                             static_cast<uint64_t>(sr.y + row) * spitch + sr.x * fi.bytes;
                        if (!gcn_emit_dma_copy(d, dmc, smc, row_bytes)) { ok = false; break; }
                        if ((row & 63u) == 63u) gcn_ring_commit(d);
                    }
                    if (ok) {
                        gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna | kCoherTcActionEna | kCoherTcl1ActionEna);
                        gcn_ring_commit(d);
                        d->tc_dirty = true;
                        return true;
                    }
                }
            }
        }
    }

    if (db_zs && d->ring_ready) {
        bool handled = false;
        const bool ok = zs_blit(d, ds, dr, ss, sr, mirror_x, mirror_y, handled);
        if (handled) {
            d->trace_path = 'z';
            if (ok && ds.driver_zs) gcn_zs_seen(d, ds.mem.vram, ds.fmt, ds.width, ds.height, ds.pitch);
            return ok;
        }
    }
    // Scaled, format-converting, mirrored or unaligned blits draw on the 3D engine; unscaled copies of a format the CB
    // does not write move its bits as the uint format of its element size (radeonsi's resource copies)
    P::Surface rd = ds, rs = ss;
    if (ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h && !db_zs && (!map_cb_fmt(ds.fmt).valid || map_cb_fmt(ds.fmt).internal)) {
        const P::PipeFmt raw = raw_uint_fmt(zfi.bytes);
        if (raw != P::PipeFmt::kNone && !zfi.compressed) rd.fmt = rs.fmt = raw, filter = abi::PipeFilter::kNearest;
    }
    uint32_t val = FbDev::kPipeNoReasonVal;
    const char* why = d->ring_ready ? blit_draw_refusal(rd, rs, val) : "no command ring";
    if (!why) {
        gcn_pipe_flush_rt(d);
        d->trace_path = 'R';
        const bool ok = blit_draw(d, rd, dr, rs, sr, filter, mirror_x, mirror_y);
        if (ok && ds.driver_zs) gcn_zs_seen(d, ds.mem.vram, ds.fmt, ds.width, ds.height, ds.pitch);
        return ok;
    }
    // The CPU addresses linear surfaces only
    if (db_zs || tiled) return no(d, why, val);
    if (mirror_x || mirror_y) return no(d, "mirrored blit");
    pipe_cpu_done(d->base, why, val);
    d->trace_path = 'C';
    if (d->ring_ready) gcn_wait_idle(self);
    auto* base = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d->base.pixels));
    const bool ok = gpu::sw::sw_pipe_blit(base, d->base.vram_bytes, ds, dr, ss, sr, filter);
    gcn_hdp_flush(d);
    d->tc_dirty = true;
    return ok;
}

bool pipe_tex_write_hook(FbDev* self, const P::Texture& tex, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                         uint32_t w, uint32_t h, const void* data) {
    const bool ok = pipe_tex_write_hook_do(self, tex, level, layer, x, y, w, h, data);
    const uint32_t v[11] = {static_cast<uint32_t>(tex.fmt), tex.width, tex.height, tex.levels, tex.driver_layout,
                            level, layer, x, y, w, h};
    gcn_trace_op(gcn_dev(self), "texw", v, 11u, ok);
    return ok;
}

bool pipe_blit_region_hook(FbDev* self, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    gcn_dev(self)->trace_path = '-';
    const bool ok = pipe_blit_region_hook_do(self, ds, ss, b);
    const uint32_t v[27] = {static_cast<uint32_t>(ds.mem.vram >> 10), static_cast<uint32_t>(ds.fmt), ds.width, ds.height,
                            ds.samples, static_cast<uint32_t>(ss.mem.vram >> 10), static_cast<uint32_t>(ss.fmt), ss.width,
                            ss.height, ss.samples, static_cast<uint32_t>(b.dst[0]), static_cast<uint32_t>(b.dst[1]),
                            static_cast<uint32_t>(b.dst[2]), static_cast<uint32_t>(b.dst[3]), static_cast<uint32_t>(b.src[0]),
                            static_cast<uint32_t>(b.src[1]), static_cast<uint32_t>(b.src[2]), static_cast<uint32_t>(b.src[3]),
                            b.clip.x, b.clip.y, b.clip.w << 16 | b.clip.h, b.mask << 4 | static_cast<uint32_t>(b.filter),
                            ds.pitch, ss.pitch, ds.level << 16 | ds.layer, ss.level << 16 | ss.layer,
                            static_cast<uint32_t>(gcn_dev(self)->trace_path)};
    gcn_trace_op(gcn_dev(self), "blitr", v, 27u, ok);
    return ok;
}

bool pipe_blit_hook(FbDev* self, const P::Surface& dsurf, const P::Rect& dr, const P::Surface& ssurf, const P::Rect& sr,
                    abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    gcn_dev(self)->trace_path = '-';
    const bool ok = pipe_blit_hook_do(self, dsurf, dr, ssurf, sr, filter, mirror_x, mirror_y);
    const uint32_t v[19] = {static_cast<uint32_t>(dsurf.mem.vram >> 10), static_cast<uint32_t>(dsurf.fmt), dr.x, dr.y, dr.w, dr.h,
                            static_cast<uint32_t>(ssurf.mem.vram >> 10), static_cast<uint32_t>(ssurf.fmt), sr.x, sr.y, sr.w, sr.h,
                            static_cast<uint32_t>(filter), (mirror_x ? 1u : 0u) | (mirror_y ? 2u : 0u), dsurf.pitch, ssurf.pitch,
                            dsurf.level << 16 | dsurf.layer, ssurf.level << 16 | ssurf.layer,
                            static_cast<uint32_t>(gcn_dev(self)->trace_path)};
    gcn_trace_op(gcn_dev(self), "blit", v, 19u, ok);
    return ok;
}

// --- Compute dispatches (Mesa si_emit_dispatch_packets, GFX6-8) ---

// Storage buffer V#s: raw dwords with num_records = size & ~3; unbound buffers have none
uint64_t build_sbuf_table(GcnDev* d, const P::State& st, uint32_t mask) {
    if (mask == 0u) return 0u;
    volatile uint32_t* t = nullptr;
    const uint64_t mc = gcn_alloc_vb(d, P::kMaxStorageBufs * 16u, &t);
    for (uint32_t i = 0u; i < P::kMaxStorageBufs * 4u; ++i) t[i] = 0u;
    const uint8_t swz[4] = {4u, 5u, 6u, 7u};
    for (uint32_t b = 0u; b < P::kMaxStorageBufs; ++b) {
        const P::Mem& m = st.sbuf[b];
        if (!((mask >> b) & 1u) || m.size == 0u) continue;
        const uint32_t n = static_cast<uint32_t>(m.size > 0xFFFFFFFCu ? 0xFFFFFFFCu : m.size & ~uint64_t{3});
        write_vsharp(t + b * 4u, d->vram_mc_base + m.vram, 0u, n, kGcnBufFmt32, kGcnBufNumFloat, swz);
    }
    return mc;
}

// Image table entry of a bound level, as gpu::sw addresses it (linear layout) or in the colour chain; levels sw
// leaves inaccessible stay zero (no texel inside); nullptr or the reason the GPU cannot access the texels (val:
// the format when it is the reason)
// Storage image T# of one level as radeonsi on GFX6-8: the base at the level (BASE_LEVEL 0), PERF_MOD 4
struct ImgLevel {
    uint64_t mc;
    uint32_t w, h, depth, pitch_px, tile, type, first, last;
    bool pow2;
};
void write_img_tsharp(uint32_t desc[8], const ImgFmtDesc& tf, const ImgLevel& v) {
    uint32_t sw = 0u;
    for (uint32_t k = 0u; k < 4u; ++k) sw |= uint32_t{compose_swz(tf.swz, static_cast<uint8_t>(abi::kPipeSwzR + k))} << (3u * k);
    const uint64_t b256 = v.mc >> 8;
    desc[0] = abi::cpu_to_le32(static_cast<uint32_t>(b256));
    desc[1] = abi::cpu_to_le32(static_cast<uint32_t>(b256 >> 32 & 0xFFu) | (tf.data_fmt & 0x3Fu) << 20 | (tf.num_fmt & 0xFu) << 26);
    desc[2] = abi::cpu_to_le32(((v.w - 1u) & 0x3FFFu) | ((v.h - 1u) & 0x3FFFu) << 14 | 4u << 28);
    desc[3] = abi::cpu_to_le32(sw | (v.tile & 0x1Fu) << 20 | (v.pow2 ? 1u : 0u) << 25 | v.type << 28);
    desc[4] = abi::cpu_to_le32(((v.depth - 1u) & 0x1FFFu) | ((v.pitch_px - 1u) & 0x3FFFu) << 13);
    desc[5] = abi::cpu_to_le32((v.first & 0x1FFFu) | (v.last & 0x1FFFu) << 13);
    desc[6] = desc[7] = 0u;
}

const char* img_entry(const GcnDev* d, const P::Image& im, GcnImgEntry& e, uint32_t& val) {
    e = {};
    const P::Texture& t = im.tex;
    if (!im.bound() || t.samples > 1u || im.level >= t.levels) return nullptr;
    const VtxFmtDesc f = map_img_fmt(t.fmt);
    if (!f.valid) return val = pipe_ev(t.fmt), "storage image format";
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const bool packed = f.data_fmt == 9u || f.data_fmt == 6u;
    const uint32_t bpp = fi.bytes, align = packed ? 4u : fi.bytes / fi.comps; // whole components
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    const uint32_t l = im.level;
    auto mip = [l](uint32_t v) { return v >> l ? v >> l : 1u; };
    const uint32_t w = mip(t.width), h = mip(t.height), n = is3d ? mip(t.depth ? t.depth : 1u) : P::view_layers(t);
    uint64_t off, pitch, slice;
    if (t.driver_layout) {
        GcnTexLevel cl;
        if (!col_chain(t) || !col_chain_level(d, t, l, is3d ? 0u : t.first_layer, cl)) return "storage image layout";
        off = cl.off, pitch = uint64_t{cl.pitch_px} * bpp, slice = cl.slice_bytes;
    } else {
        off = P::linear_offset(t, l, is3d ? 0u : t.first_layer);
        slice = P::level_bytes(t.fmt, t.width, t.height, l), pitch = uint64_t{w} * bpp;
        if (t.pitch && t.levels <= 1u && t.target == abi::PipeTexTarget::k2D && t.pitch >= pitch)
            slice = uint64_t{t.pitch} * (h - 1u) + pitch, pitch = t.pitch;
    }
    if (!n || off > t.mem.size || slice * n > t.mem.size - off) return nullptr;
    const uint64_t va = t.mem.vram + off;
    if (slice * n > 0xFFFFFFFFu) return "storage image size";
    if ((va | pitch | slice) % align) return "storage image alignment";
    // T# as radeonsi on GFX6-8: the base at the level (BASE_LEVEL 0, the level's pitch and tile, POW2_PAD of the
    // chain), 3D as 2D_ARRAY of its slices, the view's layers from BASE_ARRAY; driver chains and linear levels the
    // texture unit addresses as LINEAR_GENERAL (256-byte base and rows, layers pitch * rows apart); others the V#
    const ImgFmtDesc tf = map_tex_fmt(t.fmt);
    const bool cube = t.target == abi::PipeTexTarget::kCube || t.target == abi::PipeTexTarget::kCubeArray;
    const uint32_t type = t.target == abi::PipeTexTarget::kBuffer ? 0u : is3d || cube ? kGcnImgType2DArray : img_type(t);
    GcnTexLevel cl;
    const bool chain = t.driver_layout && col_chain_level(d, t, l, 0u, cl);
    const bool lin = !t.driver_layout && !(va & 255u) && !(pitch % bpp) && !(pitch / bpp % lin_pitch_align(bpp)) &&
                     (n <= 1u || slice == pitch * h) && pitch / bpp <= 0x4000u;
    if (tf.valid && !tf.internal && (type == kGcnImgType1D || type == kGcnImgType2D || type == kGcnImgType1DArray ||
                                     type == kGcnImgType2DArray) && (chain || lin)) {
        const uint32_t first = chain && !is3d ? t.first_layer : 0u;
        write_img_tsharp(e.desc, tf, {d->vram_mc_base + (chain ? t.mem.vram + cl.off : va), w, h,
                                      chain && !is3d ? (t.depth ? t.depth : 1u) : n,
                                      chain ? cl.pitch_px : static_cast<uint32_t>(pitch / bpp),
                                      chain ? cl.tile_index : kGcnTileLinearGeneral, type, first, first + n - 1u,
                                      chain && t.levels > 1u});
        e.tsharp = abi::cpu_to_le32(1u);
    } else if (chain && cl.tile_index != kGcnTileLinearAligned) {
        return "storage image layout"; // the V# addresses linear rows
    } else {
        write_vsharp(e.desc, d->vram_mc_base + va, 0u, static_cast<uint32_t>(slice * n), f.data_fmt, f.num_fmt, f.swz);
    }
    e.w = abi::cpu_to_le32(w);
    e.h = abi::cpu_to_le32(h), e.d = abi::cpu_to_le32(n), e.pitch = abi::cpu_to_le32(static_cast<uint32_t>(pitch));
    e.slice = abi::cpu_to_le32(static_cast<uint32_t>(slice));
    uint32_t sh = 0u;
    while ((1u << sh) < bpp) ++sh;
    e.shift = abi::cpu_to_le32(sh);
    const bool i32 = t.fmt == P::PipeFmt::kR32Uint || t.fmt == P::PipeFmt::kR32Sint;
    e.atomics = abi::cpu_to_le32(i32 ? 1u : t.fmt == P::PipeFmt::kR32Float ? 2u : 0u);
    return nullptr;
}

// Storage image table of the shader's images (GcnImgEntry each), 0 without images; false: refused
bool build_img_table(GcnDev* d, const P::Image* imgs, const GcnPipeShader* cs, uint64_t& mc) {
    mc = 0u;
    if (!cs || !cs->img_count) return true;
    GcnImgEntry e[kGcnMaxImages];
    for (uint32_t i = 0u; i < cs->img_count; ++i) {
        uint32_t val = FbDev::kPipeNoReasonVal;
        if (const char* why = img_entry(d, imgs[cs->img_units[i]], e[i], val))
            return no(d, why, val != FbDev::kPipeNoReasonVal ? val : cs->img_units[i]);
    }
    volatile uint32_t* t = nullptr;
    mc = gcn_alloc_vb(d, cs->img_count * kGcnImgEntryBytes, &t);
    const auto* src = reinterpret_cast<const uint32_t*>(e);
    for (uint32_t i = 0u; i < cs->img_count * kGcnImgEntryBytes / 4u; ++i) t[i] = src[i];
    return true;
}

// One dispatch of a resident compute shader: groups, or (groups null) DISPATCH_INDIRECT of the counts at ng_mc,
// which the shader reads as its workgroup counts; its writes reach memory before the next command
bool cs_launch(GcnDev* d, const P::State& st, const GcnPipeShader* cs, const uint32_t* groups, uint64_t ng_mc,
               uint64_t img_mc = 0u) {
    const uint64_t tex_mc = build_tex_table(d, st, 2u, cs->tex_mask, cs->uses_scratch);
    const uint64_t cb_mc = build_cbuf_table(d, st, 2u, cs->cbuf_mask);
    const uint64_t sb_mc = build_sbuf_table(d, st, cs->sbuf_mask);
    if (!gcn_ring_wait_space(d, 168u)) return false;
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    emit_border_base(d, true, emit);

    gcn_hdp_flush(d);
    uint32_t coher = coher_l2(d) | kCoherShKcActionEna;
    if (d->sh_ic_dirty) coher |= kCoherShIcActionEna, d->sh_ic_dirty = false;
    d->tc_dirty = false;
    gcn_emit_cache_sync(d, coher);

    // all CUs of every shader engine (the CIK / VI compute queue default of amdgpu's MQD)
    const uint32_t cu_en[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    pm4_set_sh_reg_seq(emit, kShComputeStaticThreadMgmtSe0, cu_en, 2u);
    if (d->gen != GcnGen::kSi) pm4_set_sh_reg_seq(emit, kShComputeStaticThreadMgmtSe2, cu_en, 2u);
    if (cs->uses_scratch)
        pm4_set_sh_reg(emit, kShComputeTmpringSize, d->scratch_waves | (d->scratch_wave_bytes >> 10) << 12);
    const uint64_t pc = (d->vram_mc_base + cs->code_off) >> 8;
    const uint32_t pgm[2] = {static_cast<uint32_t>(pc), static_cast<uint32_t>(pc >> 32)};
    pm4_set_sh_reg_seq(emit, kShComputePgmLo, pgm, 2u);
    // LDS_SIZE in granules of 64 dwords (SI) or 128 dwords (CIK / VI), ac_shader_encode_lds_size
    const uint32_t lds_gran = d->gen == GcnGen::kSi ? 256u : 512u;
    const uint32_t lds = (cs->lds_bytes + lds_gran - 1u) / lds_gran;
    const uint32_t rsrc[2] = {
        (((cs->num_vgprs - 1u) >> 2) & 0x3Fu) | ((((cs->num_sgprs - 1u) >> 3) & 0xFu) << 6) | (0xC0u << 12) |
            (1u << 21), // FLOAT_MODE as the graphics stages, DX10_CLAMP
        (cs->uses_scratch ? 1u : 0u) | (kGcnCsUserSgprs << 1) | (7u << 7) | // SCRATCH_EN, USER_SGPR, TGID_X/Y/Z_EN
            ((cs->tid_comps - 1u) << 11) | (lds << 15),                    // TIDIG_COMP_CNT, LDS_SIZE
    };
    pm4_set_sh_reg_seq(emit, kShComputePgmRsrc1, rsrc, 2u);
    const uint32_t threads = cs->local_size[0] * cs->local_size[1] * cs->local_size[2];
    const uint32_t waves = (threads + 63u) / 64u;
    pm4_set_sh_reg(emit, kShComputeResourceLimits, waves % 4u == 0u ? 1u << 22 : 0u); // SIMD_DEST_CNTL
    const uint32_t ud[kGcnCsUserSgprs] = {
        static_cast<uint32_t>(tex_mc), static_cast<uint32_t>(tex_mc >> 32),
        static_cast<uint32_t>(cb_mc),  static_cast<uint32_t>(cb_mc >> 32),
        static_cast<uint32_t>(sb_mc),  static_cast<uint32_t>(sb_mc >> 32),
        static_cast<uint32_t>(ng_mc),  static_cast<uint32_t>(ng_mc >> 32),
        static_cast<uint32_t>(img_mc), static_cast<uint32_t>(img_mc >> 32),
    };
    pm4_set_sh_reg_seq(emit, kShComputeUserData0, ud, kGcnCsUserSgprs);
    pm4_set_sh_reg_seq(emit, kShComputeNumThreadX, cs->local_size, 3u);

    // COMPUTE_SHADER_EN, FORCE_START_AT_000, ORDER_MODE (CIK / VI)
    const uint32_t initiator = 1u | (1u << 2) | (d->gen != GcnGen::kSi ? 1u << 6 : 0u);
    if (groups) {
        emit(pm4_type3(kPm4DispatchDirect, 4u) | kPm4ShaderTypeCompute);
        for (uint32_t c = 0u; c < 3u; ++c) emit(groups[c]);
        emit(initiator);
    } else { // the CP reads the counts from memory, not through L2
        emit(pm4_type3(kPm4PfpSyncMe, 1u));
        emit(0u);
        emit(pm4_type3(kPm4SetBase, 3u) | kPm4ShaderTypeCompute);
        emit(1u); // DISPATCH_INDIRECT base
        emit(static_cast<uint32_t>(ng_mc));
        emit(static_cast<uint32_t>(ng_mc >> 32));
        emit(pm4_type3(kPm4DispatchIndirect, 2u) | kPm4ShaderTypeCompute);
        emit(0u);
        emit(initiator);
    }
    emit(pm4_type3(kPm4EventWrite, 1u));
    emit((4u << 8) | kEventCsPartialFlush);
    gcn_emit_cache_sync(d, coher_l2(d));
    if (((d->ring_wptr - d->ring_committed_wptr) & kRingMaskDw) >= 2048u) gcn_ring_commit(d);
    d->pipe_active = true;
    gcn_invalidate_cache(d);
    return true;
}

// One dispatch of the copy shader cs over w x h invocations: image entries e (T#s, bounds), offset off in cbuf 0
bool img_copy_launch(GcnDev* d, GcnPipeShader* cs, GcnImgEntry e[2], const uint32_t off[4], uint32_t w, uint32_t h) {
    e[0].tsharp = e[1].tsharp = abi::cpu_to_le32(1u);
    volatile uint32_t* it = nullptr;
    const uint64_t img_mc = gcn_alloc_vb(d, cs->img_count * kGcnImgEntryBytes, &it);
    for (uint32_t i = 0u; i < cs->img_count; ++i) {
        const auto* src = reinterpret_cast<const uint32_t*>(&e[cs->img_units[i] ? 1 : 0]);
        for (uint32_t k = 0u; k < kGcnImgEntryBytes / 4u; ++k) it[i * kGcnImgEntryBytes / 4u + k] = src[k];
    }
    if (!d->up_st && !(d->up_st = gpu::make<P::State>())) return no(d, "out of memory");
    P::State* ms = new (d->up_st) P::State();
    ms->cb[2][0].cpu = reinterpret_cast<const uint8_t*>(off), ms->cb[2][0].bytes = 16u;
    if (!d->pipeline_inited) gcn_emit_static_init(d);
    ++d->draw_serial;
    GcnPipeShader* const set[1] = {cs};
    if (!code_resident(d, set, 1u)) return no(d, "shader pool full");
    const uint32_t groups[3] = {(w + 7u) / 8u, (h + 7u) / 8u, 1u};
    volatile uint32_t* ng = nullptr;
    const uint64_t ng_mc = gcn_alloc_vb(d, 16u, &ng);
    for (uint32_t c = 0u; c < 4u; ++c) ng[c] = abi::cpu_to_le32(c < 3u ? groups[c] : 0u);
    return cs_launch(d, *ms, cs, groups, ng_mc, img_mc);
}

// Uploads a region of a colour chain level and layer on the GPU, ordered on the ring after the work that may still
// read it: rows staged in the vertex pool, then CP DMA for whole rows of linear levels, else image_store through the
// level's T# (tiled levels; blocks as UINT texels as radeonsi). done unset: the caller copies with the CPU (no ring,
// texel sizes without a UINT format, rows the pool cannot stage). The staging copy remains until the source can be
// a shared BO of the client in the GART (hw_sys_map).
bool col_upload(GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, const uint8_t* data, bool& done) {
    done = false;
    const uint32_t bpe = P::fmt_info(t.fmt).bytes, blk = tex_blk(t.fmt);
    const P::PipeFmt uf = bpe == 1u ? P::PipeFmt::kR8Uint : bpe == 2u ? P::PipeFmt::kR16Uint : bpe == 4u ? P::PipeFmt::kR32Uint
                        : bpe == 8u ? P::PipeFmt::kR32G32Uint : bpe == 16u ? P::PipeFmt::kR32G32B32A32Uint : P::PipeFmt::kNone;
    GcnTexLevel cl;
    if (!d->ring_ready || !d->upload_gpu || uf == P::PipeFmt::kNone || !col_chain_level(d, t, level, 0u, cl) ||
        !gcn_mem_gpu(d, t.mem.vram, cl.total))
        return true;
    auto mip = [level](uint32_t v) { return v >> level ? v >> level : 1u; };
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    const uint32_t lw = mip(t.width), lh = mip(t.height), n = is3d ? mip(t.depth ? t.depth : 1u) : (t.depth ? t.depth : 1u);
    if (x > lw || w > lw - x || y > lh || h > lh - y || (x | y) % blk || layer >= n) return true; // col_copy refuses
    done = true;
    if (!w || !h) return true;
    const uint32_t ex = x / blk, ey = y / blk, ew = (w + blk - 1u) / blk, eh = (h + blk - 1u) / blk;
    const uint32_t lew = (lw + blk - 1u) / blk, leh = (lh + blk - 1u) / blk;
    const bool dma = cl.tile_index == kGcnTileLinearAligned && ex == 0u && ew == lew;
    const uint32_t row = ew * bpe, pitch = dma ? cl.pitch_px * bpe : lin_pitch_bytes(row, bpe);
    const uint32_t band = zs_band_rows(d, pitch, eh);
    GcnPipeShader* cs = dma ? nullptr : meta_shader(d, kMetaUpload);
    if (!band || (!dma && (!cs || pitch / bpe > 0x4000u))) return done = false, true;
    const uint64_t lvl_mc = d->vram_mc_base + t.mem.vram + cl.off;
    const bool pow2 = t.levels > 1u;
    gcn_pipe_flush_rt(d);
    if (!gcn_ring_wait_space(d, 8u)) return no(d, "no command ring");
    const uint32_t evs[3] = {0x0Fu, 0x10u, kEventCsPartialFlush}; // VS, PS and CS partial flush: readers of the old texels
    for (uint32_t ev : evs) {
        gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 1u));
        gcn_ring_emit(d, 4u << 8 | ev);
    }
    for (uint32_t r = 0u; r < eh; r += band) {
        const uint32_t nr = eh - r < band ? eh - r : band;
        volatile uint32_t* stg = nullptr;
        const uint64_t sv = zs_staging(d, pitch * nr, &stg);
        auto* s8 = reinterpret_cast<volatile uint8_t*>(stg);
        for (uint32_t i = 0u; i < nr; ++i)
            for (uint32_t b = 0u; b < row; ++b) s8[size_t{i} * pitch + b] = data[size_t{r + i} * row + b];
        gcn_hdp_flush(d);
        if (dma) {
            const uint64_t at = lvl_mc + uint64_t{layer} * cl.slice_bytes + uint64_t{ey + r} * pitch;
            if (!gcn_emit_dma_copy(d, at, d->vram_mc_base + sv, (nr - 1u) * pitch + row)) return no(d, "no command ring");
            continue;
        }
        const VbHold hold(d);
        const ImgFmtDesc tf = map_tex_fmt(uf);
        GcnImgEntry e[2] = {};
        write_img_tsharp(e[0].desc, tf, {lvl_mc, lew, leh, n, cl.pitch_px, cl.tile_index, kGcnImgType2DArray, 0u, n - 1u,
                                         pow2});
        write_img_tsharp(e[1].desc, tf, {d->vram_mc_base + sv, ew, nr, 1u, pitch / bpe, kGcnTileLinearGeneral,
                                         kGcnImgType2DArray, 0u, 0u, false});
        // the target's lanes end at the region: x, y, layer below w, h, d
        e[0].w = abi::cpu_to_le32(ex + ew), e[0].h = abi::cpu_to_le32(ey + r + nr), e[0].d = abi::cpu_to_le32(layer + 1u);
        e[1].w = abi::cpu_to_le32(ew), e[1].h = abi::cpu_to_le32(nr), e[1].d = abi::cpu_to_le32(1u);
        const uint32_t off[4] = {ex, ey + r, layer, 0u};
        if (!img_copy_launch(d, cs, e, off, ew, nr)) return false;
    }
    if (dma) gcn_emit_cache_sync(d, kCoherTcActionEna | kCoherTcl1ActionEna);
    gcn_ring_commit(d);
    d->tc_dirty = true;
    return true;
}

// Reads a region of a tiled colour chain level and layer through the GPU: image loads through the level's T# into
// linear staging rows in the vertex pool, then rows to data. done unset: the caller detiles with the CPU (linear
// levels, no ring, texel sizes without a UINT format). The copy out of staging remains while the hook takes a CPU
// pointer.
bool col_download(GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                  uint32_t h, uint8_t* data, bool& done) {
    done = false;
    const uint32_t bpe = P::fmt_info(t.fmt).bytes, blk = tex_blk(t.fmt);
    const P::PipeFmt uf = bpe == 1u ? P::PipeFmt::kR8Uint : bpe == 2u ? P::PipeFmt::kR16Uint : bpe == 4u ? P::PipeFmt::kR32Uint
                        : bpe == 8u ? P::PipeFmt::kR32G32Uint : bpe == 16u ? P::PipeFmt::kR32G32B32A32Uint : P::PipeFmt::kNone;
    GcnTexLevel cl;
    if (!d->ring_ready || !d->upload_gpu || uf == P::PipeFmt::kNone || !col_chain_level(d, t, level, 0u, cl) ||
        cl.tile_index == kGcnTileLinearAligned || !gcn_mem_gpu(d, t.mem.vram, cl.total))
        return true;
    auto mip = [level](uint32_t v) { return v >> level ? v >> level : 1u; };
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    const uint32_t lw = mip(t.width), lh = mip(t.height), n = is3d ? mip(t.depth ? t.depth : 1u) : (t.depth ? t.depth : 1u);
    if (x > lw || w > lw - x || y > lh || h > lh - y || (x | y) % blk || layer >= n || !w || !h) return true;
    const uint32_t ex = x / blk, ey = y / blk, ew = (w + blk - 1u) / blk, eh = (h + blk - 1u) / blk;
    const uint32_t lew = (lw + blk - 1u) / blk, leh = (lh + blk - 1u) / blk;
    const uint32_t row = ew * bpe, pitch = lin_pitch_bytes(row, bpe);
    const uint32_t band = zs_band_rows(d, pitch, eh);
    GcnPipeShader* cs = meta_shader(d, kMetaDownload);
    if (!band || !cs || pitch / bpe > 0x4000u) return true;
    const uint64_t lvl_mc = d->vram_mc_base + t.mem.vram + cl.off;
    const ImgFmtDesc tf = map_tex_fmt(uf);
    gcn_pipe_flush_rt(d); // draws that rendered to it
    for (uint32_t r = 0u; r < eh; r += band) {
        const uint32_t nr = eh - r < band ? eh - r : band;
        volatile uint32_t* stg = nullptr;
        const uint64_t sv = zs_staging(d, pitch * nr, &stg);
        const VbHold hold(d);
        GcnImgEntry e[2] = {};
        write_img_tsharp(e[0].desc, tf, {d->vram_mc_base + sv, ew, nr, 1u, pitch / bpe, kGcnTileLinearGeneral,
                                         kGcnImgType2DArray, 0u, 0u, false});
        write_img_tsharp(e[1].desc, tf, {lvl_mc, lew, leh, n, cl.pitch_px, cl.tile_index, kGcnImgType2DArray, 0u, n - 1u,
                                         t.levels > 1u});
        e[0].w = abi::cpu_to_le32(ew), e[0].h = abi::cpu_to_le32(nr), e[0].d = abi::cpu_to_le32(1u);
        e[1].w = abi::cpu_to_le32(lew), e[1].h = abi::cpu_to_le32(leh), e[1].d = abi::cpu_to_le32(n);
        const uint32_t off[4] = {ex, ey + r, layer, 0u};
        if (!img_copy_launch(d, cs, e, off, ew, nr)) return false;
        gcn_wait_idle(&d->base); // the staged rows reach memory (the hold keeps them)
        gcn_hdp_flush(d);
        const auto* s8 = reinterpret_cast<const volatile uint8_t*>(stg);
        for (uint32_t i = 0u; i < nr; ++i)
            for (uint32_t b = 0u; b < row; ++b) data[size_t{r + i} * row + b] = s8[size_t{i} * pitch + b];
    }
    done = true;
    return true;
}

bool pipe_dispatch_hook(FbDev* self, P::State& st, const P::Dispatch& dp) {
    gcn_op(gcn_dev(self), 'X');
    GcnDev* d = gcn_dev(self);
    if (!d->ring_ready) return no(d, "no command ring");
    GcnPipeShader* cs = st.cs ? gcn_sh(st.cs) : nullptr;
    if (!cs || cs->stage != S::Stage::kCompute) return no(d, "compute shader");
    if (!fc_resolve_state(d, st) || !hz_resolve_state(d, st)) return false;
    const bool indirect = dp.indirect.size >= 12u;
    if (!indirect)
        for (uint32_t c = 0u; c < 3u; ++c)
            if (!dp.groups[c] || dp.groups[c] > P::kMaxGroups) return true; // nothing to run (sw_pipe_dispatch)
    // dword accesses need dword aligned buffers
    if (indirect && (dp.indirect.vram & 3u)) return no(d, "indirect buffer alignment");
    for (uint32_t b = 0u; b < P::kMaxStorageBufs; ++b)
        if ((cs->sbuf_mask >> b & 1u) && st.sbuf[b].size && (st.sbuf[b].vram & 3u))
            return no(d, "storage buffer alignment", b);
    if (!tex_stage_ok(d, st, 2u, cs)) return false;
    if (d->vb_write_off + 65536u > d->vb_pool_bytes) gcn_wait_idle(self);
    const VbHold hold(d);
    if (!d->pipeline_inited) gcn_emit_static_init(d);
    ++d->draw_serial;
    GcnPipeShader* clamp = indirect ? meta_shader(d, kMetaClampGroups) : nullptr;
    if (indirect && !clamp) return false;
    if (cs->uses_scratch && !scratch_ring(d, cs->scratch_lane_bytes)) return no(d, "scratch space", cs->scratch_lane_bytes);
    GcnPipeShader* const set[2] = {cs, clamp};
    if (!code_resident(d, set, 2u)) return no(d, "shader pool full");
    uint64_t img_mc = 0u;
    if (!build_img_table(d, st.img, cs, img_mc)) return false;
    gcn_pipe_flush_rt(d); // rendered targets the shader reads

    volatile uint32_t* ng = nullptr;
    const uint64_t ng_mc = gcn_alloc_vb(d, 16u, &ng);
    if (!indirect) {
        for (uint32_t c = 0u; c < 4u; ++c) ng[c] = abi::cpu_to_le32(c < 3u ? dp.groups[c] : 0u);
        return cs_launch(d, st, cs, dp.groups, ng_mc, img_mc);
    }
    // the counts stay on the GPU: an internal dispatch copies them, all 0 when one is above kMaxGroups
    P::State* ms = meta_state(d);
    if (!ms) return no(d, "out of memory");
    ms->sbuf[0] = {dp.indirect.vram, 12u};
    ms->sbuf[1] = {ng_mc - d->vram_mc_base, 16u};
    const uint32_t one[3] = {1u, 1u, 1u};
    return cs_launch(d, *ms, clamp, one, ng_mc) && cs_launch(d, st, cs, nullptr, ng_mc, img_mc);
}

void gcn_pipe_flush_rt(GcnDev* d) {
    if (!d || !d->ring_ready || !d->pipe_cb_dirty) return;
    if (!gcn_ring_wait_space(d, 26u)) return;
    const bool clean = gcn_track_clean(d); // it writes back what tracked draws rendered: their targets stay busy
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    emit(pm4_type3(kPm4EventWrite, 1u));
    emit((4u << 8) | 0x0Fu); // VS_PARTIAL_FLUSH
    emit(pm4_type3(kPm4EventWrite, 1u));
    emit((4u << 8) | 0x10u); // PS_PARTIAL_FLUSH
    emit(pm4_type3(kPm4EventWrite, 1u));
    emit(kEventFlushAndInvCbMeta); // CMASK and FMASK too, as radeonsi on GFX6-8
    emit(pm4_type3(kPm4EventWrite, 1u));
    emit(kEventFlushAndInvDbMeta); // HTILE
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna | kCoherDbActionEna | kCoherDbDestBaseEna);
    d->pipe_cb_dirty = false;
    d->tc_dirty = true;
    if (clean) d->tracked_work = d->ring_work;
}

namespace {

// ---- Occlusion and fence queries (radeonsi si_query.c) ----
// A samples interval takes a slot: ZPASS_DONE writes each RB's 64-bit count with bit 63 set at rb * 16 when it
// begins and 8 bytes further when it ends. RBs that do not exist leave the zeroed pairs without that bit and
// add nothing. An EOP fence after the end writes the sequence at kQueryFence. Fence queries have only that.
constexpr uint32_t kQueryRbs = 16u; // RB slots of GFX6-8: up to 4 shader engines of 4 RBs
constexpr uint32_t kQueryFence = kQueryRbs * 16u;
constexpr uint32_t kQuerySlot = 512u;
constexpr uint32_t kQueryPage = 4096u;

// Primitive queries (radeonsi): SAMPLE_STREAMOUTSTATS writes {storage needed, written} of stream 0, 64 bits
// each with bit 63 set, at the start of the slot and 16 bytes further; generated needs STREAMOUT_0_EN in draws
struct GcnQuery {
    gpu::Vec<GcnQSlot> pend; // ended intervals whose writes are outstanding
    GcnQSlot open{};
    bool active = false;
    bool fence = false;
    int8_t prims = -1; // dword of the count in a SAMPLE_STREAMOUTSTATS record: 0 generated, 2 written
    uint8_t stream = 0;
    uint64_t total = 0;
};
GcnQuery* gq(P::Query* q) { return reinterpret_cast<GcnQuery*>(q); }

volatile uint32_t* qmem(GcnDev* d, uint64_t off) { return reinterpret_cast<volatile uint32_t*>(vram_cpu(d, off)); }
bool slot_done(GcnDev* d, const GcnQSlot& s) { return abi::le32_to_cpu(qmem(d, s.off)[kQueryFence / 4u]) == s.seq; }

bool slot_alloc(GcnDev* d, GcnQSlot& s) {
    gcn_hdp_flush(d);
    for (size_t i = 0; i < d->qorphans.size();) {
        if (!slot_done(d, d->qorphans[i])) {
            ++i;
            continue;
        }
        if (!d->qfree.push(d->qorphans[i].off)) return false;
        d->qorphans[i] = d->qorphans.back();
        d->qorphans.pop();
    }
    if (d->qfree.empty()) {
        uint64_t off = 0;
        if (!d->base.vram_take || !d->base.vram_take(&d->base, kQueryPage, 256u, off)) return false;
        if (!d->qfree.reserve(d->qfree.size() + kQueryPage / kQuerySlot) || !d->qpages.push(off))
            return d->base.vram_give(&d->base, off, kQueryPage), false;
        for (uint32_t k = 0; k < kQueryPage / kQuerySlot; ++k) (void)d->qfree.push(off + k * kQuerySlot);
    }
    s.off = d->qfree.back();
    d->qfree.pop();
    if (!++d->qseq) ++d->qseq;
    s.seq = d->qseq;
    volatile uint32_t* p = qmem(d, s.off);
    for (uint32_t k = 0; k < kQueryFence / 4u; ++k) p[k] = 0u;
    p[kQueryFence / 4u] = abi::cpu_to_le32(~s.seq);
    gcn_hdp_flush(d);
    return true;
}

// All pages go back once no query holds a slot
bool query_pages_release(GcnDev* d) {
    if (d->qpages.empty() || !d->qorphans.empty() || d->qfree.size() != d->qpages.size() * (kQueryPage / kQuerySlot))
        return false;
    for (uint64_t off : d->qpages) d->base.vram_give(&d->base, off, kQueryPage);
    d->qpages.clear(), d->qfree.clear();
    return true;
}

bool emit_fence(GcnDev* d, const GcnQSlot& s);

// The slot keeping the write position of a stream buffer range: the range's own when appending, else one
// replacing those of overlapping ranges, which the draw starts over; the others return after an EOP fence
// GL moves the range of every draw without a GS: the least recently drawn ranges beyond kSoPosKeep go, so
// appending to them is refused
constexpr uint32_t kSoPosKeep = 64u;
bool so_position(GcnDev* d, uint64_t start, uint64_t end, bool append, uint64_t& off) {
    int64_t keep = -1;
    const uint32_t use = ++d->so_serial;
    for (size_t i = 0; i < d->so_pos.size();) {
        GcnDev::SoPos& p = d->so_pos[i];
        if (append && p.start == start) return p.use = use, off = p.slot.off, true;
        if (append || !(p.start < end && start < p.end)) {
            ++i;
            continue;
        }
        if (keep < 0) {
            p.start = start, p.end = end, p.use = use, keep = static_cast<int64_t>(i++);
            continue;
        }
        if (!d->qorphans.reserve(d->qorphans.size() + 1u) || !emit_fence(d, p.slot)) return no(d, "stream output position");
        (void)d->qorphans.push(p.slot);
        p = d->so_pos.back(), d->so_pos.pop();
    }
    if (keep >= 0) return off = d->so_pos[static_cast<size_t>(keep)].slot.off, true;
    if (append) return no(d, "stream output appended to nothing");
    if (d->so_pos.size() >= kSoPosKeep) {
        size_t old = 0;
        for (size_t i = 1; i < d->so_pos.size(); ++i)
            if (static_cast<int32_t>(d->so_pos[i].use - d->so_pos[old].use) < 0) old = i;
        if (!d->qorphans.reserve(d->qorphans.size() + 1u) || !emit_fence(d, d->so_pos[old].slot))
            return no(d, "stream output position");
        (void)d->qorphans.push(d->so_pos[old].slot);
        d->so_pos[old] = d->so_pos.back(), d->so_pos.pop();
    }
    GcnDev::SoPos p{start, end, {}, use};
    if (!d->so_pos.reserve(d->so_pos.size() + 1u) || !slot_alloc(d, p.slot)) return no(d, "stream output position");
    (void)d->so_pos.push(p);
    off = p.slot.off;
    return true;
}
bool so_appendable(const GcnDev* d, uint64_t start) {
    for (const GcnDev::SoPos& p : d->so_pos)
        if (p.start == start) return true;
    return false;
}
// Positions in freed memory: the slots return once the GPU is done with them
void so_forget(GcnDev* d, uint64_t start, uint64_t end) {
    bool idle = false;
    for (size_t i = 0; i < d->so_pos.size();) {
        if (!(d->so_pos[i].start < end && start < d->so_pos[i].end)) {
            ++i;
            continue;
        }
        if (!idle && d->ring_ready) gcn_wait_idle(&d->base), idle = true;
        (void)d->qfree.push(d->so_pos[i].slot.off); // reserved with the page
        d->so_pos[i] = d->so_pos.back();
        d->so_pos.pop();
    }
}

bool emit_zpass(GcnDev* d, uint64_t off) {
    if (!gcn_ring_wait_space(d, 4u)) return false;
    const uint64_t mc = d->vram_mc_base + off;
    gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 3u));
    gcn_ring_emit(d, kEventZpassDone | 1u << 8);
    gcn_ring_emit(d, static_cast<uint32_t>(mc));
    gcn_ring_emit(d, static_cast<uint32_t>(mc >> 32) & 0xFFFFu);
    return true;
}
// SAMPLE_STREAMOUTSTATS of stream 0, SAMPLE_STREAMOUTSTATS1..3 (event types 1..3) of the others
bool emit_streamstats(GcnDev* d, uint64_t off, uint8_t stream) {
    if (!gcn_ring_wait_space(d, 4u)) return false;
    const uint64_t mc = d->vram_mc_base + off;
    gcn_ring_emit(d, pm4_type3(kPm4EventWrite, 3u));
    gcn_ring_emit(d, (stream ? uint32_t{stream} : kEventSampleStreamoutStats) | 3u << 8);
    gcn_ring_emit(d, static_cast<uint32_t>(mc));
    gcn_ring_emit(d, static_cast<uint32_t>(mc >> 32) & 0xFFFFu);
    return true;
}
bool emit_fence(GcnDev* d, const GcnQSlot& s) {
    if (!gcn_ring_wait_space(d, 6u)) return false;
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    pm4_event_write_eop(emit, kEventBottomOfPipeTs, kEventIdxEop, d->vram_mc_base + s.off + kQueryFence, 1u, 0u, s.seq);
    return true;
}

P::Query* query_create_hook(FbDev* self, abi::PipeQueryType type, uint32_t stream) {
    using T = abi::PipeQueryType;
    if (type != T::kSamplesPassed && type != T::kFence && type != T::kPrimsGenerated && type != T::kPrimsWritten)
        return no(gcn_dev(self), "query type", pipe_ev(type)), nullptr;
    if (stream >= S::kMaxVertexStreams || (stream && type != T::kPrimsGenerated && type != T::kPrimsWritten))
        return no(gcn_dev(self), "query of a vertex stream", stream), nullptr;
    GcnQuery* q = gpu::make<GcnQuery>();
    if (q) q->fence = type == T::kFence, q->prims = type == T::kPrimsGenerated ? 0 : type == T::kPrimsWritten ? 2 : -1;
    if (q) q->stream = static_cast<uint8_t>(stream);
    return reinterpret_cast<P::Query*>(q);
}

void query_destroy_hook(FbDev* self, P::Query* hq) {
    GcnDev* d = gcn_dev(self);
    GcnQuery* q = gq(hq);
    if (!q) return;
    // slots the GPU may still write are reused once their fence passes
    if (q->active && d->ring_ready && emit_fence(d, q->open)) gcn_ring_commit(d), (void)q->pend.push(q->open);
    for (const GcnQSlot& s : q->pend) (void)d->qorphans.push(s);
    gpu::destroy(q);
}

bool query_begin_hook(FbDev* self, P::Query* hq) {
    GcnDev* d = gcn_dev(self);
    GcnQuery* q = gq(hq);
    if (!d->ring_ready) return no(d, "no command ring");
    if (q->active || !q->pend.reserve(q->pend.size() + 1u)) return no(d, "query open");
    if (q->fence) return q->active = true;
    if (!slot_alloc(d, q->open)) return no(d, "query memory");
    if (!(q->prims < 0 ? emit_zpass(d, q->open.off) : emit_streamstats(d, q->open.off, q->stream)))
        return (void)d->qfree.push(q->open.off), no(d, "no command ring");
    gcn_ring_commit(d);
    return q->active = true;
}

bool query_end_hook(FbDev* self, P::Query* hq) {
    GcnDev* d = gcn_dev(self);
    GcnQuery* q = gq(hq);
    if (!q->active || !d->ring_ready) return false;
    if (q->fence && !slot_alloc(d, q->open)) return no(d, "query memory");
    const bool sample = q->fence || (q->prims < 0 ? emit_zpass(d, q->open.off + 8u) : emit_streamstats(d, q->open.off + 16u, q->stream));
    if (!sample || !emit_fence(d, q->open)) return no(d, "no command ring");
    gcn_ring_commit(d);
    q->active = false;
    (void)q->pend.push(q->open); // reserved at begin
    return true;
}

QueryState query_result_hook(FbDev* self, P::Query* hq, bool wait, uint64_t& value) {
    GcnDev* d = gcn_dev(self);
    GcnQuery* q = gq(hq);
    auto collect = [&] {
        gcn_hdp_flush(d);
        for (size_t i = 0; i < q->pend.size();) {
            const GcnQSlot s = q->pend[i];
            if (!slot_done(d, s)) {
                ++i;
                continue;
            }
            volatile uint32_t* p = qmem(d, s.off);
            auto u64 = [&](uint32_t w) { return abi::le32_to_cpu(p[w]) | uint64_t{abi::le32_to_cpu(p[w + 1u])} << 32; };
            for (uint32_t rb = 0; !q->fence && q->prims < 0 && rb < kQueryRbs; ++rb) {
                const uint64_t b = u64(rb * 4u), e = u64(rb * 4u + 2u);
                if ((b >> 63) && (e >> 63)) q->total += e - b;
            }
            if (q->prims >= 0) {
                const uint64_t b = u64(static_cast<uint32_t>(q->prims)), e = u64(static_cast<uint32_t>(q->prims) + 4u);
                if ((b >> 63) && (e >> 63)) q->total += e - b;
            }
            (void)d->qfree.push(s.off);
            q->pend[i] = q->pend.back();
            q->pend.pop();
        }
        return q->pend.empty();
    };
    if (!collect()) {
        if (!wait && d->ring_ready) return QueryState::kPending;
        gcn_wait_idle(&d->base);
        if (!collect()) return (void)no(d, "query results lost"), QueryState::kLost;
    }
    value = q->total;
    return QueryState::kReady;
}

} // namespace

// Debug settings of /dev/fb0/ctl "set <key> <value>": scratch_waves (cap, 0 = computed), scratch_even, sync, tex_2d,
// tex_nobc, cpu_flip, novsync, upload_gpu, ring_write, fast_clear, hiz, dma_clear, blit_draw, gfx_stores, msaa and tess
// (caps of contexts created afterwards), trace
bool hw_set_hook(FbDev* self, const char* key, size_t len, uint32_t v) {
    GcnDev* d = gcn_dev(self);
    auto is = [&](const char* k) {
        size_t i = 0;
        while (i < len && k[i] && k[i] == key[i]) ++i;
        return i == len && !k[i];
    };
    if (is("scratch_waves")) return d->scratch_cap = v, scratch_release(d), true;
    if (is("scratch_even")) return d->scratch_even = v != 0u, scratch_release(d), true;
    if (is("sync")) return d->dbg_sync = v != 0u, true;
    if (is("tex_2d")) return d->tex_2d = v != 0u, true; // for textures sized afterwards
    if (is("tex_nobc")) return d->dbg_nobc = v != 0u, true;
    if (is("cpu_flip")) return d->dbg_cpu_flip = v != 0u, true;
    if (is("novsync")) return d->dbg_novsync = v != 0u, true;
    if (is("upload_gpu")) return d->upload_gpu = v != 0u, true;
    if (is("ring_write")) return d->ring_write = v != 0u, true;
    if (is("fast_clear")) { // pending clears are eliminated: CBs bind no CMASK once off
        bool ok = true;
        while (!v && d->fc.size()) ok = fc_eliminate(d, d->fc[0].surf.mem.vram) && ok;
        return d->fast_clear = v != 0u, ok;
    }
    if (is("hiz")) return d->hiz = v != 0u, true; // for depth BOs sized afterwards
    if (is("dma_clear")) return d->dma_clear = v != 0u, true;
    if (is("blit_draw")) return d->blit_draw = v != 0u, true;
    if (is("gfx_stores")) return d->gfx_stores = v != 0u, true;
    if (is("msaa")) return d->msaa_caps = v != 0u, true;
    if (is("tess")) return d->tess = v != 0u, true;
    if (is("trace")) {
        d->dbg_trace = v != 0u, d->trace_copies = v == 2u, d->trace_next = 0u, d->trace_parsed = d->ring_wptr, d->trace_ops.clear(), d->trace_vb.clear();
        return true;
    }
    return false;
}

void gcn_pipe_attach(GcnDev* d) {
    if (!d || !d->ring_ready) return;
    FbDev& b = d->base;
    b.hw_set              = hw_set_hook;
    b.pipe_caps           = pipe_caps_hook;
    b.pipe_fmt_caps       = pipe_fmt_caps_hook;
    b.pipe_shader_create  = pipe_shader_create_hook;
    b.pipe_shader_destroy = pipe_shader_destroy_hook;
    b.pipe_draw           = pipe_draw_hook;
    b.pipe_draw_supported = pipe_draw_supported_hook;
    b.pipe_dispatch       = pipe_dispatch_hook;
    b.pipe_clear          = pipe_clear_hook;
    b.pipe_blit           = pipe_blit_hook;
    b.pipe_blit_region    = pipe_blit_region_hook;
    b.pipe_zs_size        = pipe_zs_size_hook;
    b.pipe_tex_size       = pipe_tex_size_hook;
    b.pipe_tex_write      = pipe_tex_write_hook;
    b.pipe_tex_read       = pipe_tex_read_hook;
    b.hw_vram_free        = hw_vram_free_hook;
    b.hw_vram_reclaim     = gcn_vram_reclaim;
    b.hw_read_rect        = hw_read_rect_hook;
    b.pipe_write          = pipe_write_hook;
    b.pipe_write_rows     = pipe_write_rows_hook;
    b.pipe_copy           = pipe_copy_hook;
    b.pipe_query_create   = query_create_hook;
    b.pipe_query_destroy  = query_destroy_hook;
    b.pipe_query_begin    = query_begin_hook;
    b.pipe_query_end      = query_end_hook;
    b.pipe_query_result   = query_result_hook;
    // LINEAR_ALIGNED targets and LINEAR_GENERAL textures; each draw flushes HDP and syncs the texture cache
    b.pipe_2d_pitch = 256u, b.pipe_tex_linear = true, b.pipe_cpu_upload = true;
    b.pipe_tex_views = true; // view targets and layer ranges in the T#, FORCE_UNNORMALIZED samplers
}

} // namespace fb::gcn

namespace fb::gcn {
// Busy tracking of ring operations for CPU writes without ring_write (cpu_write_wait): an operation emits its
// bottom-of-pipe fence, adds the ranges it reads and writes, and is done. Read ranges leave once their fence
// passed; written ones stay until the next idle, which flushes the caches.
bool gcn_track_clean(const GcnDev* d) { return !d->untracked && d->ring_work == d->tracked_work; }

bool gcn_track_fence(GcnDev* d) {
    if (!d->wb_va) return false;
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    ++d->draw_fence;
    pm4_event_write_eop(emit, kEventBottomOfPipeTs, kEventIdxEop, d->wb_mc + kWbDrawIdx * 4u, 1u, 0u, d->draw_fence, 0u, 0u);
    const uint32_t passed = abi::le32_to_cpu(reinterpret_cast<const volatile uint32_t*>(d->wb_va)[kWbDrawIdx]);
    size_t keep = 0u;
    for (size_t i = 0u; i < d->busy.size(); ++i)
        if (d->busy[i].write || static_cast<int32_t>(d->busy[i].seq - passed) > 0) d->busy[keep++] = d->busy[i];
    d->busy.resize(keep);
    return true;
}

bool gcn_track_add(GcnDev* d, uint64_t lo, uint64_t hi, bool write) {
    for (size_t i = 0u; i < d->busy.size(); ++i)
        if (d->busy[i].lo == lo && d->busy[i].hi == hi && d->busy[i].write == write) return d->busy[i].seq = d->draw_fence, true;
    return d->busy.push({lo, hi, d->draw_fence, write});
}

void gcn_track_done(GcnDev* d, bool ok) {
    d->untracked = !ok;
    d->tracked_work = d->ring_work;
}
} // namespace fb::gcn

namespace fb::gcn {
// 2D copies of 32-bit pixels as a blit draw (the CB copies faster than CP DMA, which also stalls the CP): large
// rectangles between distinct, aligned surfaces at a pitch the CB takes; false leaves the copy to CP DMA
bool gcn_blit_2d_draw(GcnDev* d, uint32_t dst_off, uint32_t src_off, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                      uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    constexpr uint32_t kMinPixels = 16384u;
    if (!d->ring_ready || !d->pipeline_inited || uint64_t{w} * h < kMinPixels || ((dst_off | src_off) & 255u) || pitch_px % 16u ||
        pitch_px > 16384u || dx + w > pitch_px || sx + w > pitch_px || dy + h > 16384u || sy + h > 16384u)
        return false;
    const uint64_t pb = uint64_t{pitch_px} * 4u;
    const uint64_t d0 = dst_off + uint64_t{dy} * pb, d1 = dst_off + uint64_t{dy + h} * pb;
    const uint64_t s0 = src_off + uint64_t{sy} * pb, s1 = src_off + uint64_t{sy + h} * pb;
    if (d0 < s1 && s0 < d1) return false;
    auto surf = [&](uint32_t off, uint32_t rows) {
        P::Surface s;
        s.fmt = P::PipeFmt::kB8G8R8A8Unorm, s.width = pitch_px, s.height = rows, s.pitch = static_cast<uint32_t>(pb);
        s.mem = {off, pb * rows};
        return s;
    };
    const P::Surface ds = surf(dst_off, dy + h), ss = surf(src_off, sy + h);
    if (!gcn_mem_gpu(d, ds.mem.vram, ds.mem.size) || !gcn_mem_gpu(d, ss.mem.vram, ss.mem.size)) return false;
    uint32_t val = 0u;
    if (blit_draw_refusal(ds, ss, val)) return false;
    if (!blit_draw(d, ds, {dx, dy, w, h}, ss, {sx, sy, w, h}, abi::PipeFilter::kNearest, false, false)) return false;
    gcn_pipe_flush_rt(d); // complete in memory as the CP DMA copy (scanout, CPU)
    return true;
}
} // namespace fb::gcn
