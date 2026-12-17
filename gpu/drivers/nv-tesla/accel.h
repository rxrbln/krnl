// NVIDIA Tesla 3D context shared by the fixed-function hooks (accel3d.cc) and the programmable pipe (pipe.cc)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "nvt.h"
#include "cg/g80_cg.h"

#include "usr/usr.h"

namespace fb::nvt {

inline constexpr uint32_t k3d = 3, k2d = 4, kM2mf = 5, kCp = 6; // Mesa SUBC_3D, SUBC_2D, SUBC_M2MF, SUBC_CP
inline constexpr uint32_t kCpGlobals = 16;              // COMPUTE g[] slots
inline constexpr uint32_t kTexEntries = 2048;           // NV50_TIC/TSC_MAX_ENTRIES
inline constexpr uint32_t kTexAccel = 1024;             // TIC/TSC [0, kTexAccel) for accel3d.cc, the rest for pipe.cc
inline constexpr uint64_t kCodeStage = 512 * 1024;      // initial per stage code window (VP, FP), as Mesa nv50
inline constexpr uint64_t kCodeMax = 16u << 20;         // windows grow up to the 22-bit word branch targets
inline constexpr uint64_t kCodeBias = 1ull << 40;       // code_heap ranges: window offset + kCodeBias
inline constexpr uint32_t kCodeAlign = 0x40;
inline constexpr uint32_t kTlsThreadMin = 256;          // initial l[] per thread; tls_reserve() grows it
inline constexpr uint32_t kCbDriver = 0;                // c[0]: driver constants, IR binding b is c[b + 1]
inline constexpr uint32_t kCbSlots = 16;                // constant buffers per stage
inline constexpr uint32_t kCbBytes = 0x4000;            // per buffer in the constant segment (1024 vec4)
inline constexpr uint32_t kCbUniformBytes = 0x10000;    // c[1], the uniforms: 4096 vec4 (Mesa max_const_buffer0_size)
inline constexpr uint32_t kCbObjectMax = 0x10000;       // buffer objects bound in place (CB_DEF SIZE, Mesa nv50)
inline constexpr uint32_t kCbStages = 3;                // VP, GP, FP
inline constexpr uint32_t kFlushesInFlight = 2;      // gpu-srv command buffers queued on the GPU

constexpr uint32_t fu(float f) { return __builtin_bit_cast(uint32_t, f); }
constexpr uint32_t hi(uint64_t va) { return static_cast<uint32_t>(va >> 32) & 0xff; }
constexpr uint32_t lo(uint64_t va) { return static_cast<uint32_t>(va); }

// ABI comparison 0..7 (GL order) and stencil ops to the OpenGL method enums.
constexpr uint32_t nv_cmp(uint32_t f) { return 0x200 + (f > 7 ? 7 : f); }
constexpr uint32_t nv_stencil_op(uint32_t op) {
    constexpr uint32_t kOps[] = {0x1e00, 0x0000, 0x1e01, 0x1e02, 0x1e03, 0x150a, 0x8507, 0x8508};
    return op < 8 ? kOps[op] : kOps[0];
}

inline uint32_t next_seq(const Device& d) { return d.chan.seq + 1; }
inline void wait_seq(Device& d, uint32_t seq) {
    if (seq && !fence_done(d, seq)) (void)fence_wait(d, seq);
}

// Streaming ring in driver VRAM; a segment is reused once the fence after its last user has passed.
// alloc() may wait on fences, so call it before opening a Pb.
struct Ring {
    Mem mem;
    uint64_t put = 0;
    uint32_t seg_shift = 0, nseg = 0, cur = ~0u;
    gpu::Vec<uint32_t> seq;

    bool init(Device& d, nv::VramHeap& heap, uint32_t shift, uint32_t segs) {
        seg_shift = shift;
        nseg = segs < 2 ? 2 : segs;
        mem = d.alloc(heap, uint64_t{nseg} << seg_shift, 0x1000);
        if (!mem || !seq.resize(nseg)) return false;
        for (uint32_t i = 0; i < nseg; ++i) seq[i] = 0;
        return true;
    }
    [[nodiscard]] uint64_t seg_bytes() const { return uint64_t{1} << seg_shift; }
    bool alloc(Device& d, uint64_t bytes, uint64_t align, uint64_t& vram) {
        if (!bytes || bytes > seg_bytes() || !align || (align & (align - 1))) return false;
        uint64_t at = (put + align - 1) & ~(align - 1);
        if (at + bytes > mem.size) at = 0;
        const uint32_t s0 = static_cast<uint32_t>(at >> seg_shift), s1 = static_cast<uint32_t>((at + bytes - 1) >> seg_shift);
        for (uint32_t s = s0; s <= s1; ++s) {
            if (s != cur) wait_seq(d, seq[s]);
            seq[s] = next_seq(d);
        }
        cur = s1;
        vram = mem.vram + at;
        put = at + bytes;
        return true;
    }
    // After the commands reading [vram, vram + bytes) are in the push buffer: a fence emitted while they
    // were being written (push buffer wrap) does not cover them.
    void used(Device& d, uint64_t vram, uint64_t bytes) {
        const uint64_t at = vram - mem.vram;
        for (uint64_t s = at >> seg_shift; s <= (at + bytes - 1) >> seg_shift; ++s) seq[s] = next_seq(d);
    }
};

// A program resident in the code segment of its stage; START_ID = off.
struct Prog {
    G80Program p;
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    gpu::Vec<gpu::shader::Io> io; // module inputs (FP) or outputs (VP, GP) for linkage
    gpu::Vec<gpu::shader::Io> gp_in; // GP: module inputs
    gpu::shader::GsPrim gs_in_prim = gpu::shader::GsPrim::kPoints; // GP: primitives it takes
    uint32_t off = 0, bytes = 0;
    uint32_t last_use = 0; // fence sequence of the last draw using the code
    bool evictable = false; // keeps its code (unrelocated) to upload again after an eviction; bytes 0 while evicted
    bool color0_all = false;
    // In-driver TG4 / LODQ (shader::lower_gather_lodq): hardware unit u with gather_mask bit u samples unit
    // gather_src[u]'s texture with its nearest filtering copy; program c[lodq_cb] (0 = none) holds the LODQ
    // parameters of units [0, lodq_units). Seamless cube filtering: hardware unit u with seam_mask bit u reads
    // the nearest texels of seam_src[u]'s texture (pipe::seam_sampler, seam_shadow: compared in the shader).
    uint32_t gather_mask = 0, seam_mask = 0, seam_shadow = 0;
    uint8_t gather_src[16] = {}, seam_src[16] = {};
    // Pipe sampler unit bound to unit binding u (units from 16 up take free bindings; 16 up: fetch bindings)
    uint8_t unit_src[32] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    uint32_t lodq_cb = 0, lodq_units = 0;
    Prog* bcast[8] = {};   // gl_FragColor broadcast to n render targets (index n - 1, n >= 2), built on first use
    // Compute shaders with images: compiled per bound image formats (variants of a shell without code); a
    // variant whose compile failed stays as the key's software path
    bool img_shell = false, img_failed = false;
    G80ImgFmt img_key[32] = {}; // per IR image unit
    gpu::Vec<Prog*> img_variants;
    // Fragment program variants: colour results clamped per render target (blend shadows), antialiased line
    // coverage (line_aa_fs); key clamp_unorm | clamp_snorm << 8 | broadcast targets << 16 | kVariantLineAa
    uint32_t variant_key = 0;
    gpu::Vec<Prog*> variants;
    uint32_t line_cb = 0; // program c[line_cb] (0 = none) holds the line_aa_params() constants
    // Vertex programs: geometry programs for antialiased lines (line_aa_gs), per flat output mask and provoking vertex
    struct LineGs {
        uint64_t key;
        Prog* gs;
    };
    gpu::Vec<LineGs> line_gs;
};
inline constexpr uint32_t kVariantLineAa = 1u << 24;

// Zeta surface: a block-linear Z24S8 copy (storage type 0x20) of a pitch Z24S8 gpu-srv BO. The BO stays the
// CPU-visible layout; `active` means the copy is newer and resolve() writes it back with a 2D copy.
struct ZSurf {
    uint64_t key = ~0ull; // gpu-srv VRAM address of the depth BO
    uint64_t vram = 0;    // zeta storage
    Mem shadow;           // driver allocation backing `vram`
    uint32_t pitch_px = 0, height = 0, width_al = 0, height_al = 0; // pixels
    uint32_t last_use = 0;
    bool active = false;
    uint8_t fmt = 0; // ZetaFmt
    uint64_t va = 0; // set: bound in place at this address (multisampled or driver-layout depth), no copy
    uint32_t tile = 0; // tile mode of the storage
    // layered target: layers images src_stride apart in the BO and layer_bytes apart in the copy
    uint32_t layers = 1;
    uint64_t src_stride = 0, layer_bytes = 0;
};
enum ZetaFmt : uint8_t { kZetaFmtZ24S8, kZetaFmtZ32, kZetaFmtZ32S8, kZetaFmtNone = 0xff };
inline uint32_t zeta_bpp(const ZSurf& z) { return z.fmt == kZetaFmtZ32S8 ? 8 : 4; }
inline uint64_t zeta_span(const ZSurf& z) { return z.src_stride * (z.layers - 1) + uint64_t{z.pitch_px} * zeta_bpp(z) * z.height; }
// Window of the zeta storage type of a ZetaFmt (vm.cc)
inline uint64_t zeta_view(uint8_t fmt) { return fmt == kZetaFmtZ32 ? kVmZ32Base : fmt == kZetaFmtZ32S8 ? kVmZ32S8Base : kVmZetaBase; }
// Mesa copies depth formats on M2MF: the 2D engine traps (PROP) in ZF32_X24S8 pages on the G86, Z24S8 copies on 2D
inline bool zeta_m2mf(uint8_t fmt) { return fmt == kZetaFmtZ32 || fmt == kZetaFmtZ32S8; }
// M2MF copy of lines x line_bytes between a block-linear surface (width_bytes x height of tile mode tile) at position
// (x_bytes, y) and a pitch range (Mesa nv50_m2mf_transfer_rect)
void m2mf_tiled(Pb& pb, uint64_t blk, uint32_t width_bytes, uint32_t height, uint32_t x_bytes, uint32_t y, uint64_t lin,
                uint32_t pitch, uint32_t line_bytes, uint32_t lines, bool to_linear, uint32_t tile = 0);
constexpr uint32_t kM2mfTiledLines = 2047;
constexpr uint32_t m2mf_tiled_words(uint32_t lines) { return 11 + 13 * ((lines + kM2mfTiledLines - 1) / kM2mfTiledLines); }

// Block-linear colour copy of a pitch render target: G80 disables zeta while the colour target is pitch
// (measured on G86; Mesa nv50_validate_fb asserts no zeta with a linear target). Draws with depth render here;
// `active` means the copy is newer than the pitch surface, which resolve() brings up to date with a 2D blit.
struct CSurf {
    uint64_t key = ~0ull; // VRAM address of the pitch target
    uint32_t pitch = 0;   // bytes, any (unaligned pitches and bases copy on M2MF)
    uint32_t w = 0, h = 0; // texels of 4 bytes, raw bytes of any format (2D copies are raw)
    Mem mem;
    uint32_t last_use = 0;
    bool active = false;
    bool clean = false; // the copy equals the pitch surface and is reused without a load
    // 16-byte texels: BLOCKLINEAR_128 storage through kVmColor128Base, copied as RGBA32_FLOAT (w a multiple of 4)
    bool b128 = false;
    // layered target: layers images src_stride apart in the BO and layer_bytes apart in the copy (layer 0 at its base)
    uint32_t layers = 1;
    uint64_t src_stride = 0, layer_bytes = 0;
};
// Pitch bytes the copy stands for
inline uint64_t csurf_span(const CSurf& c) { return c.src_stride * (c.layers - 1) + uint64_t{c.pitch} * c.h; }

// Raw 2D copy of a fixed-function texture whose row pitch is not a multiple of the 64 bytes linear TICs
// need (Mesa nv50_miptree_init_layout_linear), or whose base is not 256-byte aligned.
struct TexPad {
    uint64_t key = ~0ull; // VRAM address of the texture
    uint32_t w = 0, h = 0, bpp = 0, pitch = 0;
    Mem mem;
    uint32_t last_use = 0;
    bool valid = false;
};

// Block-linear mip chain of a fixed-function texture: pitch TICs hold one level, so mipmapped sampling reads
// this copy, made by the 2D engine with GOB height 1 (tile mode 0) on every level.
struct TexMip {
    uint64_t key = ~0ull; // VRAM address of level 0
    uint64_t span = 0;    // bytes from key to the end of the last source level
    uint32_t w = 0, h = 0, d = 1, bpp = 0, levels = 0; // d: 3D slices of level 0
    uint32_t layers = 1;  // cube map faces, each with its own mip chain every layer_stride bytes
    uint64_t layer_stride = 0;
    uint8_t zeta = kZetaFmtNone; // depth format (ZetaFmt): written and sampled through its zeta-kind window
    uint64_t va = 0;      // set: sampled at this address (a multisampled image in its storage type's view)
    uint32_t blk = 1;     // texels per block side: 4 for BC formats, whose rows are rows of blocks of bpp bytes
    bool b128 = false;    // 16-byte texels in the driver layout: the BLOCKLINEAR_128 window
    uint32_t tile = 0;    // tile mode of level 0 (TIC 2)
    uint32_t first = 0, count = 0; // sampled levels [first, first + count) of the chain (count 0: all)
    Mem mem;
    uint32_t last_use = 0;
    bool valid = false;
};

inline constexpr uint32_t kFmtBgra8 = 0xcf; // G80_SURFACE_FORMAT_A8R8G8B8
inline constexpr uint32_t kZetaZ24S8 = 0x16;              // G80_ZETA_FORMAT_Z24_S8_UNORM: Z in bits 23:0
inline constexpr uint32_t kZetaZ32 = 0x0a;                // G80_ZETA_FORMAT_Z32_FLOAT
inline constexpr uint32_t kZetaZ32S8 = 0x19;              // G80_ZETA_FORMAT_Z32_S8_X24_FLOAT: Z32F, then S8 X24
inline constexpr uint32_t kRtControl1 = 0x0fac6881;        // RT_CONTROL: map i -> i (076543210 << 4), 1 target
inline constexpr uint32_t kAttrFloat4 = 0x7e080000, kAttrFloat3 = 0x7e100000, kAttrFloat2 = 0x7e200000;
inline constexpr uint32_t kAttrUnorm4Bgra = 0xa4500000; // UNORM 8_8_8_8 with B/R swap
inline constexpr uint32_t kAttrConst = 0x7e080010;      // FLOAT 32_32_32_32 CONST (unused attribute)

// 3D methods (nv50_3d.xml.h)
enum : uint32_t {
    mObject = 0x0000, mSerialize = 0x0110, mDmaNotify = 0x0180, mDmaZeta = 0x0184, mDmaColor = 0x01c0,
    mRtAddress = 0x0200, mVtxFetch = 0x0900, mVpScale = 0x0a00, mVpHoriz = 0x0c00, mDepthRange = 0x0c08,
    mClipRect = 0x0d00, mVbFirst = 0x0d74, mClearColor = 0x0d80, mClearDepth = 0x0d90, mStackAddress = 0x0d94,
    mClearStencil = 0x0da0, mPolyModeFront = 0x0dac, mPolySmooth = 0x0db4, mPolyOffsetPoint = 0x0dc0,
    mWatchdog = 0x0de4, mPrimRestartDa = 0x0de8, mWindowOffset = 0x0df8, mScissorEnable = 0x0e00,
    mCbAddr = 0x0f00, mCbData = 0x0f04, mGpAddress = 0x0f70, mVpAddress = 0x0f7c, mRunout = 0x0f84,
    mColorMaskCommon = 0x0f90, mDepthBoundsRange = 0x0f9c, mFpAddress = 0x0fa4, mUnk0fdc = 0x0fdc, mZetaAddress = 0x0fe0,
    mScreenScissor = 0x0ff4, mVtxPerInstance = 0x1000, mVtxLimit = 0x1080, mVertexIdBase = 0x1118,
    mRtControl = 0x121c, mRtArrayMode = 0x1224, mZetaHoriz = 0x1228, mLinkedTsc = 0x1234, mRtHoriz = 0x1240,
    mCbDefAddress = 0x1280, mFpResultCount = 0x1298, mDepthTest = 0x12cc, mShadeModel = 0x12d4,
    mLocalAddress = 0x12d8, mBlendIndependent = 0x12e4, mDepthWrite = 0x12e8, mAlphaTest = 0x12ec,
    mDepthFunc = 0x130c, mAlphaRef = 0x1310, mTscFlush = 0x1330, mTicFlush = 0x1334, mTexCacheCtl = 0x1338,
    mBlendSeparateAlpha = 0x133c, mBlendEquationRgb = 0x1340, mBlendFuncDstAlpha = 0x1358, mBlendEnableCommon = 0x135c, mBlendEnable = 0x1360,
    mStencilEnable = 0x1380, mStencilFrontRef = 0x1394, mFragColorClamp = 0x13a8, mScreenYControl = 0x13ac,
    mLineWidth = 0x13b0, mTexLimits = 0x13b4, mLanes = 0x1400, mVpStartId = 0x140c, mFpStartId = 0x1414,
    mVtxArrayFlush = 0x142c, mVbElementBase = 0x1434, mClearFlags = 0x143c, mCodeCbFlush = 0x1440,
    mBindTsc = 0x1444, mBindTic = 0x1448, mClipDistanceEnable = 0x1510, mClipDistanceMode = 0x1940, mSampleCntEnable = 0x1514, mCounterReset = 0x1530,
    mPointSize = 0x1518, mPointSprite = 0x1520, mCsaa = 0x15b4, mMsEnable = 0x1534, mZetaEnable = 0x1538, mMsCtrl = 0x153c,
    mNoPerspective = 0x1540, mCondMode = 0x1558, mTscAddress = 0x155c, mLineSmooth = 0x1570,
    mTicAddress = 0x1574, mZcullRegion = 0x1590, mStencilTwoSide = 0x1594, mMsMode = 0x15d0,
    mVertexBegin = 0x15dc, mVertexEnd = 0x15e0, mEdgeFlag = 0x15e4, mPrimRestart = 0x1644,
    mBuiltinAttrEn = 0x164c, mVpAttrEn = 0x1650, mPointSmooth = 0x1658, mPointRasterRules = 0x165c,
    mPointSpriteCtrl = 0x1660, mPointCoordReplaceMap = 0x13c0,
    mLineStipple = 0x166c, mLineStippleData = 0x1680, mPolyStipplePattern = 0x1700, mProvokingLast = 0x1684, mTwoSide = 0x1688, mPolyStipple = 0x168c,
    mSetProgramCb = 0x1694, mVpResultMapSize = 0x16ac, mVpRegAllocTemp = 0x16b0, mVpRegAllocResult = 0x16b8,
    mMsaaMask = 0x0fbc, mVpResultMap = 0x16bc, mGpEnable = 0x1798, mRasterizeEnable = 0x17b4, mStrmoutEnable = 0x17b8,
    mStrmoutParamsLatch = 0x0da4, mStrmoutPrimLimit = 0x0da8, mStrmoutBuffersCtrl = 0x1294, mStrmoutMap = 0x1480,
    mStrmoutAddress = 0x1a80,
    mGpViewportIdEnable = 0x1900, mSemanticPrimId = 0x1914, mCullEnable = 0x1918, mPixelCenterInteger = 0x1924,
    mViewportTransform = 0x192c, mViewVolumeClip = 0x193c, mClipRectsEn = 0x194c, mClipRectsMode = 0x1950,
    mClipIdEnable = 0x197c, mFpInterpolant = 0x1988, mFpRegAllocTemp = 0x198c, mRegMode = 0x19a0,
    mFpControl = 0x19a8, mDepthBounds = 0x19bc, mUnk19c0 = 0x19c0, mLogicOp = 0x19c4, mZetaComp = 0x19cc,
    mClearBuffers = 0x19d0, mRtComp = 0x19e0, mColorMask = 0x1a00, mVtxAttrib = 0x1ac0, mQueryAddress = 0x1b00,
    mFpCtrl196c = 0x196c, mSemanticViewport = 0x0fd4, mLayer = 0x15cc, mDepthClipNegZ = 0x0d7c,
    mVtxAttr4f = 0x0500, mStencilBackRef = 0x0f54, mBlendColor = 0x131c, mPolyOffsetFactor = 0x156c,
    mPolyOffsetUnits = 0x15bc, mPolyOffsetClamp = 0x187c, mVbElementU8Setup = 0x1300, mVbElementU8 = 0x1304,
    mGpStartId = 0x1410, mGpVertexOutputCount = 0x1420, mGpRegAllocTemp = 0x17a0, mGpRegAllocResult = 0x17a8,
    mGpResultMapSize = 0x17ac, mGpOutputPrimitiveType = 0x17b0, mGpResultMap = 0x17fc,
    mVbInstanceBase = 0x1438, mVbElementU32 = 0x15e8, mVbElementU16Setup = 0x15ec, mVbElementU16 = 0x15f0,
};
// 2D methods (nv50_2d.xml.h)
inline constexpr uint32_t k2dDstFormat = 0x0200, k2dSifcBitmap = 0x0800, k2dSifcWidth = 0x0838, k2dSifcData = 0x0860;
inline constexpr uint32_t kSifcChunk = 1792;
// M2MF methods (nv_m2mf.xml.h)
inline constexpr uint32_t kM2mfDmaNotify = 0x0180;

inline constexpr uint32_t kStageVp = 0, kStageGp = 1, kStageFp = 2, kStageCp = 3; // Mesa NV50_SHADER_STAGE_* numbering for BIND_TIC/TSC, CB indices
inline constexpr uint32_t kProgVp = 0x00, kProgGp = 0x20, kProgFp = 0x30;  // SET_PROGRAM_CB program field

inline constexpr uint32_t cb_index(uint32_t stage, uint32_t slot) { return stage * kCbSlots + slot; }
// Driver buffers in the constant segment: per stage c[0], c[1] (kCbUniformBytes), then c[2..15]
inline constexpr uint32_t cb_bytes(uint32_t slot) { return slot == 1 ? kCbUniformBytes : kCbBytes; }
inline constexpr uint64_t kCbStageBytes = kCbUniformBytes + (kCbSlots - 1) * uint64_t{kCbBytes};
inline constexpr uint64_t cb_offset(uint32_t stage, uint32_t slot) {
    return stage * kCbStageBytes + (slot == 0 ? 0 : slot == 1 ? kCbBytes : kCbBytes + kCbUniformBytes + (slot - 2) * uint64_t{kCbBytes});
}

struct PipeCtx;

struct Accel {
    Mem code[2], txc, cb, tls, stack; // code: VP, FP windows
    Ring vtx;
    gpu::RangeHeap code_heap[2]; // window offsets + kCodeBias, so a window moves when it grows
    gpu::Vec<Prog*> code_resident[2]; // evictable programs in each window
    uint32_t code_epoch = 0;          // counts evictions: programs move
    bool code_dirty = false;
    gpu::Vec<Prog*> ff;          // fixed-function programs, keyed by ff_key
    gpu::Vec<uint32_t> ff_key;
    gpu::Vec<uint32_t> tex_seq;
    uint32_t tex_next = 0;
    gpu::Vec<ZSurf> zs;          // depth surfaces in use, most recent last
    ZSurf zcount;                // zeta of sample-counting draws without depth (no BO, never resolved)
    gpu::Vec<CSurf> cs;          // colour copies, most recent last
    gpu::Vec<TexPad> pads;       // padded texture copies, most recent last
    gpu::Vec<TexMip> mips;       // block-linear mip chains, most recent last
    uint32_t flush_seq[kFlushesInFlight]{}; // fences of the last command buffers
    uint32_t flush_next = 0;
    // 2D and flip hooks wrapped to resolve colour copies first
    decltype(FbDev::hw_fill_rect) fill_2d = nullptr;
    decltype(FbDev::hw_blit_2d) blit_2d = nullptr;
    decltype(FbDev::hw_blit_mono1bpp) mono_2d = nullptr;
    decltype(FbDev::hw_set_scanout) set_scanout = nullptr;
    uint32_t tps = 1, mps = 1;   // 0x1540: TP count, MPs per TP
    uint32_t tls_thread = kTlsThreadMin; // l[] bytes per thread the TLS area holds (power of two)
    uint32_t tp2 = 1;            // TP count rounded up to a power of two
    uint32_t fetch_mask = 0;     // vertex arrays enabled by the last draw

    // Fixed-function state from the hw_set_* hooks
    uint32_t flags = 0, sc_x = 0, sc_y = 0, sc_w = 0, sc_h = 0;
    uint32_t alpha_func = 4;
    uint8_t alpha_ref = 128;
    bool fog = false;
    uint32_t fog_rgb = 0;
    uint32_t st_func = 7, st_sfail = 0, st_zfail = 0, st_zpass = 0;
    uint8_t st_ref = 0, st_mask = 0xff, st_wmask = 0xff;
    bool z24s8 = false;
    uint8_t tex_fmt[2]{};
    uint8_t tex_levels[2]{};
    uint32_t tex_mip_off[2][abi::kMaxTexLevels - 1]{}; // gpu-srv offsets of levels 1.. (hw_set_tex_meta)

    // Batched Gouraud triangles: vertices of draws sharing target, depth and state
    struct GVtx {
        float x, y, z;
        uint32_t color;
    };
    gpu::Vec<GVtx> batch;
    uint32_t b_dst = 0, b_pitch = 0, b_z = 0, b_flags = 0;
    bool b_zw = false;

    PipeCtx* pipe = nullptr;
    bool pipe_state = false; // 3D state currently programmed by pipe.cc

    // Compute: driver constant buffers (cb_offset(0, slot) layout), memory barrier scratch, per-group shared
    // memory of a launch (cp_groups groups of cp_group_bytes)
    Mem cp_cb, cp_flush, cp_shared;
    uint32_t cp_groups = 0, cp_group_bytes = 0;
    bool cp_ok = false; // COMPUTE initialised without PGRAPH errors
};

// 2D surface: pitch, or block-linear tile mode 0 through the BLOCKLINEAR view (Mesa nv50_2d_transfer_rect).
struct Surf2d {
    uint64_t va; // channel VA: the view selects the storage type
    uint32_t pitch, w, h;
    bool block;
    uint32_t fmt = kFmtBgra8;
    uint32_t tile = 0; // block-linear tile mode (GOB height and depth, Mesa nv50 tile_mode)
};

// accel3d.cc
void surf2d(Pb& pb, uint32_t mthd, const Surf2d& s);
inline constexpr uint32_t kSurf2dWords = 11;
// Unscaled rectangle of src at (sx, sy) to (dx, dy) of dst, ordered after earlier and before later 3D work.
void copy_rect(Pb& pb, const Surf2d& dst, const Surf2d& src, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy,
               uint32_t w, uint32_t h);
inline constexpr uint32_t kCopyWords = 2 + 2 * kSurf2dWords + 2 + 2 + 13 + 2 + 2;
void emit_fixed_defaults(Pb& pb);
bool code_upload(Device& d, Prog& pr);
// Grows the TLS area to hold `bytes` of l[] per thread; false if VRAM runs out.
bool tls_reserve(Device& d, uint32_t bytes);
// compute.cc
// COMPUTE channel state, own submission after the 3D self-test; sets Accel::cp_ok
void cp_start(Device& d);
void cp_local(Pb& pb, const Accel& a);
bool cp_dispatch(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Dispatch& dp);
void gpu_wait_idle(Device& d); // accel3d.cc
// pipe.cc helpers for compute
bool pipe_resident(Device& d, const Prog* p);
void pipe_busy(Device& d, uint64_t vram, uint64_t bytes, bool write = false);
void pipe_texels(Device& d, uint64_t vram, uint64_t bytes); // texels written there; bytes 0: anywhere
void pipe_writes_wait(Device& d, uint64_t vram, uint64_t bytes);
void pipe_order(Device& d, Pb& pb);
void pipe_after_cp(Device& d, Pb& pb);
// Compute sampler units: TIC/TSC index of unit u in tic[u] for the bits of mask (kHwUnits entries)
bool pipe_cp_textures(Device& d, const gpu::pipe::State& st, const Prog& pr, uint32_t* tic, uint32_t& mask, bool& written);
const Prog* pipe_cp_variant(Device& d, Prog& base, const gpu::pipe::State& st);
void pipe_cs_invocations(Device& d, uint64_t n); // adds a dispatch to the open kCsInvocations query
inline constexpr uint32_t kPipeAfterCpWords = 8;
void code_free(Device& d, Prog& pr);
void batch_flush(Device& d);
// Brings every active colour and depth copy overlapping [vram, vram + bytes) back to its BO (all for bytes 0).
void resolve(Device& d, uint64_t vram = 0, uint64_t bytes = 0);
// Upload staging (d.stage): mapped into the channel VM on first use, false without DMA memory.
bool stage_map(Device& d);
// Window offset and CPU address of the next upload slot (Staging::kSlotBytes) once the GPU finished reading it;
// stage_used with the bytes after queueing the copy out of it, stage_drain before the GPU writes the staging.
bool stage_slot(Device& d, uint32_t& off, uint8_t*& cpu);
bool stage_used(Device& d, uint32_t bytes);
bool stage_drain(Device& d);
// Reads lines rows of line_bytes at (x_bytes, y) of a block-linear surface (width_bytes x height of tile mode tile)
// through the readback buffer: M2MF moves exact bytes; surfaces wider than its 64 KiB rows take the 2D engine as fmt2d.
bool stage_read_tiled(Device& d, uint64_t blk, uint32_t width_bytes, uint32_t height, uint32_t tile, uint32_t x_bytes,
                      uint32_t y, uint32_t line_bytes, uint32_t lines, uint32_t fmt2d, uint32_t texel, uint8_t* out);
// Gives grown staging back after a quiet period
void stage_shrink(Device& d);
// Colour copies only, for command buffer ends and flips; depth copies stay current until resolve().
void resolve_colour(Device& d, uint64_t vram = 0, uint64_t bytes = 0);
// VP_RESULT_MAP, colour semantics and interpolant control for a VP/FP pair (Mesa nv50_fp_linkage_validate).
// rs_flags: kPipeRsTwoSide, kPipeRsProgPointSize and kPipeRsPointSprite of the draw
// so: captured outputs get STRMOUT_MAP entries. pb nullptr only counts the slots; 0: they do not fit.
// With a GP, GP_RESULT_MAP links it to the FP and VP_RESULT_MAP the VP to its inputs (nv50_gp_linkage_validate).
uint32_t emit_linkage(Pb* pb, const Prog& vp, const Prog& fp, uint32_t rs_flags = 0, uint32_t clip_enable = 0,
                      const gpu::pipe::StreamOut* so = nullptr, const Prog* gp = nullptr);
inline constexpr uint32_t kLinkageWords = 2 + 2 + 2 + 17 + 6 + 2 + 2 + 2 + 5 + 2 + 9 + 17 + 2 + 18;
// GP inputs fit VP_RESULT_MAP, from VP results below its constants 0x40 / 0x41
bool gp_linkage_ok(const Prog& vp, const Prog& gp);
// STRMOUT_BUFFERS_CTRL and the per buffer component counts and STRMOUT_MAP offsets
struct SoLayout {
    uint32_t ctrl, size, num[abi::kPipeMaxStreamBuffers], base[abi::kPipeMaxStreamBuffers];
};
bool so_layout(const gpu::pipe::StreamOut& so, SoLayout& l);
// Interpolant components besides HPOS: VP_REG_ALLOC_RESULT above 64 is a DATA_ERROR on a G86 (as Mesa nv50's 15
// FP inputs), though VP_RESULT_MAP holds 17 words.
inline constexpr uint32_t kVaryingSlots = 60;
inline constexpr uint32_t kLinkSlots = 4 + kVaryingSlots;
inline constexpr uint32_t kGpOutputComponents = 1024; // PipeCaps max_gs_vec4s * 4 (Mesa nv50)
static_assert(kLinkSlots <= 17 * 4, "VP_RESULT_MAP words in kLinkageWords");
void emit_program(Pb& pb, const Prog& pr);
inline constexpr uint32_t kProgramWords = 16; // a GP takes 10
// W: a Pb or another method writer
template <class W> void zeta_bind(W& pb, const ZSurf* z) {
    if (!z) {
        pb.mthd(k3d, mZetaEnable, 0);
        return;
    }
    constexpr uint32_t kFmt[] = {kZetaZ24S8, kZetaZ32, kZetaZ32S8};
    const uint64_t va = z->va ? z->va : zeta_view(z->fmt) + z->vram;
    // layers layer_bytes apart (nv50_validate_fb: bit 16 for a single layer)
    pb.mthd(k3d, mZetaAddress, hi(va), lo(va), kFmt[z->fmt], z->tile, static_cast<uint32_t>(z->layer_bytes >> 2));
    pb.mthd(k3d, mZetaEnable, 1);
    pb.mthd(k3d, mZetaHoriz, z->width_al, z->height_al, (z->layers > 1 ? 0u : 1u << 16) | z->layers);
}
inline constexpr uint32_t kZetaWords = 12;
// Colour copy of a pitch target / zeta copy of a Z24S8 BO, made current (`fill`: overwritten completely by the caller).
CSurf* csurf_find(Accel& a, uint64_t key, uint32_t pitch);
CSurf* csurf_acquire(Device& d, uint64_t key, uint32_t pitch, uint32_t w, uint32_t h, bool fill, bool b128 = false,
                     uint32_t layers = 1, uint64_t src_stride = 0);
inline uint64_t csurf_va(const CSurf& c) { return (c.b128 ? kVmColor128Base : kVmColorBase) + c.mem.vram; }
// The copy written back and its pitch surface used instead: 2D and fixed-function users of 4-byte texels.
bool csurf_unwide(Device& d, CSurf*& c);
ZSurf* zeta_find(Accel& a, uint64_t key);
ZSurf* zeta_acquire(Device& d, uint64_t key, uint32_t pitch_px, uint32_t height, bool fill, uint8_t fmt = kZetaFmtZ24S8,
                    uint32_t layers = 1, uint64_t src_stride = 0);
// Zeta for counting samples of draws without depth: the G86 counts none while zeta is disabled.
ZSurf* zeta_count(Device& d, uint32_t pitch_px, uint32_t height, uint32_t layers = 1);
// The pitch range is about to change behind the colour copies (CPU access, 2D engine).
void csurf_dirty(Device& d, uint64_t vram = 0, uint64_t bytes = 0);
void pad_dirty(Device& d, uint64_t vram = 0, uint64_t bytes = 0); // pitch range written: padded copies stale
// Block-linear copy of the mip chain whose levels start at lvl[0 .. levels): made current, used by the next draw.
// Depth formats (zeta) live in zeta-kind pages: the texture unit traps STORAGE_TYPE_MISMATCH on colour-kind ones.
// layers > 1: source level l holds the layers' images back to back from lvl[l] (cube map faces).
uint64_t mip_level_bytes(uint32_t w, uint32_t h, uint32_t bpp, uint32_t l, uint32_t blk = 1);
// Raw 2D format of a texel size for unconverted copies (Mesa nv50_2d_format), 0 if none
inline uint32_t raw_2d_fmt(uint32_t bpp) {
    return bpp == 1 ? 0xf3u : bpp == 2 ? 0xeeu : bpp == 4 ? kFmtBgra8 : bpp == 8 ? 0xcau : bpp == 16 ? 0xc0u : 0u;
}
TexMip* mip_chain(Device& d, const uint64_t* lvl, uint32_t levels, uint32_t w, uint32_t h, uint32_t depth, uint32_t bpp,
                  uint64_t span, uint8_t zeta = kZetaFmtNone, uint32_t layers = 1, uint32_t blk = 1);
inline uint64_t tex_mip_va(const TexMip& m) {
    return m.va ? m.va : (m.zeta != kZetaFmtNone ? zeta_view(m.zeta) : m.b128 ? kVmColor128Base : kVmColorBase) + m.mem.vram;
}
// Block-linear window of native 3D textures (pipe_tex_size) with texels of bpp bytes
inline uint64_t native_base(uint32_t bpp) { return bpp == 16 ? kVmColor128Base : kVmColorBase; }

// pipe.cc
bool pipe_init(Device& d);
void pipe_hook(Device& d);
void pipe_leave(Device& d, Pb& pb); // restores the state accel3d.cc expects; Pb needs kPipeLeaveWords
inline constexpr uint32_t kPipeLeaveWords = 162 + 2 + 2 + 6 + 4 + 3 * kCbSlots * 4; // + constant buffer object restores (VP, FP, GP)

} // namespace fb::nvt
