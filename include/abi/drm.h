// DRM/GPU command-stream opcodes and request/response ABI
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "video.h"

namespace abi {

// Linux DRM / DRI / GEM / KMS-inspired user-space graphics protocol over /dev/dri/card0.
// Clients submit binary DrmReq packets via write() (SHM zero-copy or inline) and read
// DrmResp packets via read(). Command streams (kDrmCsSubmit) carry packed 2D (and future
// 3D) GPU commands in a single IPC submission.

enum class DrmOp : uint32_t {
    kGetResources = 1, // Query display mode, VRAM size, capabilities, driver name
    kGemCreate    = 2, // Allocate GEM buffer object (VRAM scanout or SHM-backed BO)
    kGemClose     = 3, // Destroy GEM buffer object by handle
    kModeSetCrtc  = 4, // Bind GEM handle as active CRTC scanout framebuffer
    kPageFlip     = 5, // Flip / damage-present GEM handle to hardware scanout
    kCsSubmit     = 6, // Submit packed 2D/3D GPU command stream buffer
    kReadPixels   = 7, // Read rectangle of XRGB8888 pixels from GEM BO / scanout into client SHM
                       // (levels = texture mip level; 16-bit textures are expanded to ARGB8888, 64- and 128-bit
                       // texels are two and four words)
    kPipeCaps     = 8, // Write PipeCaps to client SHM (cs_shm_id, cs_shm_off) when kDrmCapPipe is set; flags kPipeCapsFixed
    kModeGetModes = 9, // Write DrmModeInfo[] to client SHM (cs_shm_id, cs_shm_off, max cs_bytes); resp.handle=total count, resp.size=bytes written
    kModeGetEdid  = 10, // Write raw EDID bytes to client SHM (cs_shm_id, cs_shm_off, max cs_bytes); resp.size=total EDID bytes (0 if none)
    kPipeQuery    = 11, // Write PipeQueryResult of pipe query handle to client SHM (cs_shm_id, cs_shm_off); flags kPipeQueryWait
    kBufRead      = 12, // Copy width bytes at offset x of BO handle to client SHM (cs_shm_id, cs_shm_off) after prior work
    kShmRelease   = 13, // The client drops SHM cs_shm_id it presented before: the server unmaps it
    kFormatCaps   = 14, // Write the PipeFmt capability table to client SHM (cs_shm_id, cs_shm_off, max cs_bytes): the
                        // entry count, then one u32 of kFmtCap* per PipeFmt; resp.size = bytes written. kErrNotImpl:
                        // the pipe does not report them, its formats keep their implied capabilities.
    kResetStatus  = 15, // Write DrmResetStatus of the calling client to client SHM (cs_shm_id, cs_shm_off)
    kGemExport    = 16, // Owner exports GEM handle -> returns kernel capability fd via kReplyPassFd (Cqe::flags = fd + 1)
    kGemImport    = 17, // Importer passes capability fd via kSqeFlagPassFd -> grants access, returns handle + BO geometry
    kVenusInfo    = 18, // Write VenusInfo to client SHM (cs_shm_id, cs_shm_off) when kDrmCapVenus is set
    kVenusExec    = 19, // Execute Venus wire command stream (cs_bytes in client SHM); if flags&1 copy reply (up to width bytes) back
    kH264Submit   = 20, // cs_shm_id/off/bytes: one Annex B access unit. Returns fence_seq, visible geometry, native output size and suggested queue depth in handle.
    kVideoReceive = 21, // handle=0 for display order or oldest fence_seq for decode order. Returns delivered fence_seq and nominal frame duration (us, 0 if unknown) in handle.
    kHevcSubmit   = 22, // One Annex B HEVC Main access unit, same fields as kH264Submit.
    kAv1Submit    = 23, // One low-overhead AV1 Main frame, without container headers.
    kJpegSubmit   = 24, // One complete baseline JPEG, including SOI and EOI.
    kRgbToYuv     = 25, // handle = linear XRGB/ARGB source, x = buffer destination, fmt = VideoFormat, y = matrix.
    kH264Encode   = 26, // No SHM queries height alignment in handle. Otherwise width, height, x=QP, cs_bytes=input+output capacity. Returns size.
    kModeGetCrtcs = 27, // Write DrmCrtcInfo[] to client SHM (cs_shm_id, cs_shm_off, max cs_bytes); resp.handle=total count, resp.size=bytes written
    kMpeg2Submit  = 28, // One MPEG-2 elementary stream picture (with sequence header on key frames).
    kMpeg4Submit  = 29, // One MPEG-4 Part 2 / H.263 VOP access unit (with VOL header on key frames).
    kVc1Submit    = 30, // One VC-1 / WMV9 frame access unit (Advanced Annex E or Simple/Main RCV).
    kVp9Submit    = 31, // One VP9 coded frame. Zero fence_seq means hidden output.
};

// kFormatCaps flags of one PipeFmt
constexpr uint32_t kFmtCapRender      = 1u << 0; // colour or depth/stencil target
constexpr uint32_t kFmtCapBlend       = 1u << 1; // colour target with blending
constexpr uint32_t kFmtCapFilter      = 1u << 2; // linear texture filtering
constexpr uint32_t kFmtCapMultisample = 1u << 3; // multisampled target at the PipeCaps sample counts
constexpr uint32_t kFmtCapTexBuffer   = 1u << 4; // texel buffer format
constexpr uint32_t kFmtCapVertex      = 1u << 5; // vertex attribute format
constexpr uint32_t kFmtCapTexture     = 1u << 6; // kS8Uint stencil views and the screen formats kB8G8R8Unorm, kB2G3R3Unorm,
                                                  // kX8B8G8R8Unorm sample and bind as images only where reported
                                                  // (pipe::fmt_texture_by_caps); other formats: fmt_is_texture

// Capability bits reported in DrmResp::caps
constexpr uint32_t kDrmCapDumbBuffer = 1u << 0; // CPU-accessible SHM GEM buffers
constexpr uint32_t kDrmCapVramBo     = 1u << 1; // VRAM-backed scanout/offscreen BOs
constexpr uint32_t kDrmCapPageFlip   = 1u << 2; // KMS page flip & damage present
constexpr uint32_t kDrmCap2dAccel    = 1u << 3; // 2D command stream (fill, blit, text)
constexpr uint32_t kDrmCap3dAccel    = 1u << 4; // 3D command stream (VirGL/Matrox)
constexpr uint32_t kDrmCapMultiCrtc  = 1u << 5; // Multiple display CRTCs via kModeGetCrtcs and DrmReq::target
constexpr uint32_t kDrmCapCsPrevious = 1u << 6; // kCsSubmitPrevious returns the preceding CS status
constexpr uint32_t kDrmCapVp9        = 1u << 7; // 8-bit 4:2:0, profile 0.
constexpr uint32_t kDrmCapPipe       = 1u << 9;  // Programmable pipeline commands (0x0200+), software fallback included
constexpr uint32_t kDrmCapPipeHw     = 1u << 10; // Programmable pipeline executed by the GPU
constexpr uint32_t kDrmCapStencil    = 1u << 8; // Hardware 24-bit Z + 8-bit stencil (Matrox G400/G450/G550)
constexpr uint32_t kDrmCapDepth24    = 1u << 11; // Hardware depth is 24-bit Z + 8-bit stencil only: 16-bit Z draws in software
constexpr uint32_t kDrmCapVp9P010   = 1u << 12; // 10-bit 4:2:0, profile 2.
constexpr uint32_t kDrmCapComposite  = 1u << 13; // 2D surfaces (kGemFlag2d), kComposite, kText and converting kBlit2d
constexpr uint32_t kDrmCapCompositeHw= 1u << 14; // kComposite and kText execute on the GPU
constexpr uint32_t kDrmCapHwScanout  = 1u << 15; // Can switch the displayed BO instead of copying to a fixed framebuffer
constexpr uint32_t kDrmCapShmBuffer  = 1u << 16; // kGemFlagShm with kGemFlagBuffer: buffers shared with the GPU, for all uses of one
constexpr uint32_t kDrmCapTileScanout= 1u << 17; // Flips between buffers in the GPU's layout, which kGemFlagScanout ones do not have
constexpr uint32_t kDrmCapBoScanout  = 1u << 18; // Answer to kGemCreate with kGemFlagScanout: the BO is the screen. Only one can be, others are private

constexpr uint32_t kDrmCapBufferedFlip = 1u << 19; // Accept a final kPresent before the display switches buffers
constexpr uint32_t kDrmCapPrivateWindow = 1u << 20; // Partial presents can copy GPU tiles from private targets
constexpr uint32_t kDrmCapMailbox = 1u << 21; // Four scanout buffers with replaceable pending presentation
constexpr uint32_t kDrmCapModeset = 1u << 22; // The driver can change the display mode at runtime
constexpr uint32_t kDrmCapVenus   = 1u << 23; // VirtIO-GPU Venus (Vulkan command passthrough) available
constexpr uint32_t kDrmCapH264 = 1u << 24; // Progressive 8-bit 4:2:0 H.264, including B pictures and multiple slices.
constexpr uint32_t kDrmCapHevc = 1u << 25;
constexpr uint32_t kDrmCapAv1 = 1u << 26;
constexpr uint32_t kDrmCapHevcP010 = 1u << 27;
constexpr uint32_t kDrmCapAv1P010 = 1u << 28;
constexpr uint32_t kDrmCapJpeg = 1u << 29;
constexpr uint32_t kDrmCapAv1Mono = 1u << 30;
constexpr uint32_t kDrmCapRgbToYuv = 1u << 31;
constexpr uint32_t kRgbFullRange = 1u << 0; // kRgbToYuv only. Default is limited range.

struct VenusInfo {
    uint32_t wire_format_version = 0;
    uint32_t vk_xml_version = 0;
    uint32_t cmd_ser_version = 0;
    uint32_t venus_proto_version = 0;
    uint32_t supports_blob_id_0 = 0;
    uint32_t host_api_version = 0;
    uint32_t host_vendor_id = 0;
    uint32_t host_device_id = 0;
    uint32_t host_device_type = 0;
    uint32_t pad = 0;
    char     host_device_name[64]{};
};

// Most the server maps of one client SHM object; offsets and sizes are checked against the object's own size.
constexpr uint32_t kDrmShmWindowMax = 64u << 20;
// Largest bulk SHM message (request, command stream and payload): uploads in one round trip
constexpr uint32_t kDrmShmBulkBytes = 16u << 20;
// Usual size of a client's SHM object: command streams and small transfers. Larger ones save round trips.
#if (__SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)) || defined(__i386__)
constexpr uint32_t kDrmShmMaxBytes = 65536u;
#else
constexpr uint32_t kDrmShmMaxBytes = 4096u;
#endif

constexpr uint32_t kGemRightImport = 1u << 0; // right a capability needs for kGemImport
// GEM allocation flags (DrmReq::flags for kGemCreate)
constexpr uint32_t kGemFlagShm         = 1u << 0; // Kernel SHM-backed (zero-copy CPU mmap): surfaces of one page, with
                                                  // kDrmCapShmBuffer buffers of any size (docs/gpu-shared-memory.md)
constexpr uint32_t kGemFlagVram        = 1u << 1; // Hardware VRAM-backed (scanout/offscreen)
constexpr uint32_t kGemFlagScanout     = 1u << 2; // Primary scanout framebuffer BO
constexpr uint32_t kGemFlagDepth       = 1u << 3; // 16-bit depth (Z) buffer BO
constexpr uint32_t kGemFlagFmtRgb565   = 1u << 4; // 16-bit RGB565 texture
constexpr uint32_t kGemFlagFmtArgb4444 = 1u << 5; // 16-bit ARGB4444 texture
constexpr uint32_t kGemFlagFmtArgb1555 = 1u << 6; // 16-bit ARGB1555 texture
constexpr uint32_t kGemFlagMipmap      = 1u << 7; // Allocate the full mipmap chain (down to 1x1, floor rule)
constexpr uint32_t kMaxTexDim          = 16384;   // fixed-function texture BO edge limit
constexpr uint32_t kMaxTexLevels       = 15;      // levels of a kMaxTexDim chain
constexpr uint32_t kGemFlagBuffer      = 1u << 9;  // Linear GPU buffer of `width` bytes (vertex/index/constant data)
constexpr uint32_t kGemFlagTexture     = 1u << 10; // Typed texture/render target: width, height, fmt/levels/depth in DrmReq
constexpr uint32_t kGemFlagDepth24S8   = 1u << 8; // 32-bit packed 24-bit Z + 8-bit stencil BO
constexpr uint32_t kGemFlag2d          = 1u << 11; // 2D surface: width, height, fmt (Fmt2d) and pitch in DrmReq; placed in VRAM
                                                   // when the GPU composites (or with kGemFlagVram), else in system memory

// Uses of a kGemFlagTexture, kGemFlagVram colour or depth BO (DrmReq::x), a hint for its layout: every other use still
// works. 0: not known.
constexpr uint32_t kTexUseSampled = 1u << 0; // read by shaders through samplers or texel fetches
constexpr uint32_t kTexUseTarget  = 1u << 1; // colour render target
constexpr uint32_t kTexUseDepth   = 1u << 2; // depth/stencil target
constexpr uint32_t kTexUseStorage = 1u << 3; // storage image (shader loads and stores)
constexpr uint32_t kTexUseScanout = 1u << 4; // displayed
constexpr uint32_t kTexUseAll     = (1u << 5) - 1;

// Page flip / Present flags (DrmReq::flags for kPageFlip, optional word 6 for GpuCmdOp::kPresent)
// Submit flag. Permit 10-bit streams and P010 output (MSB-aligned LE words).
// Video replies identify the native layout in video_format and give pitch and size in bytes.
constexpr uint32_t kVideoAllowP010 = 1u << 2;
constexpr uint32_t kVideoAllowMono = 1u << 3; // AV1 submit accepts native Y8.
// kVideoReceive: native frame to linear GEM buffer x, else SHM, or discard with zero bytes.
// kErrAgain while more input or hardware completion is needed.
constexpr uint32_t kVideoDrain = 1u << 0; // End of stream: release remaining pictures in display order.
// Display directly using scanout BO x as temporary native video storage.
// Requires DRM scanout access. The driver restores the UI on close.
constexpr uint32_t kVideoDisplay = 1u << 2;
constexpr uint32_t kVideoXrgb = 1u << 1; // Convert and scale into linear XRGB surface x (0 = authorized scanout).
constexpr uint32_t kPageFlipFlagVsync = 1u << 0; // Wait for VBLANK latch (tear/flicker-free double buffering)

// End-of-stream, full-screen kPresent. Success acknowledges submission.
// Normally used without Vsync. On supported Pineview targets, combining
// Buffered and Vsync permits a queued, VBlank-latched swap. The client
// must use the same third-buffer discipline even if the server falls back
// to a synchronous swap. Vsync alone always requests a blocking swap.
// The next stream may render a third image. The previous front becomes
// reusable when the next present is acknowledged. Reads of the display,
// front-buffer access and closing the file retire pending presentation.
constexpr uint32_t kPageFlipFlagBuffered = 1u << 1;
// With Buffered, keep only the latest frame behind an armed display latch.
// kCsSubmit returns the superseded handle (zero if none). Keep the two
// preceding non-dropped frames out of the back buffer until the next swap.
constexpr uint32_t kPageFlipFlagMailbox = 1u << 2;

// kReadPixels flags: pixels in the surface's own format, every row padded to 4 bytes (not for mip levels)
constexpr uint32_t kReadPixelsRaw = 1u << 0;

// kCsSubmit flags: DrmReq::handle holds the sum of DrmResetStatus counts the client knows. The answer is kErrReset when the
// file's sum differs, so a submission whose answer is not read still tells of lost work.
constexpr uint32_t kCsSubmitLosses = 1u << 0;
// The next write to a file normally replaces its last reply. With this flag
// the new kCsSubmit also returns the preceding kCsSubmit's status in vram_off
// (zero on success, nonzero on error or if the previous op was not a CS).
constexpr uint32_t kCsSubmitPrevious = 1u << 1;

// kModeSetCrtc flags (DrmReq::flags)
constexpr uint32_t kModeCrtcDisable = 1u << 0; // Turn off the target CRTC
constexpr uint32_t kModeCrtcClone   = 1u << 1; // Mirror CRTC 0's active scanout onto the target CRTC

// Special GEM handle 0 always refers to the active CRTC scanout framebuffer.
constexpr uint32_t kDrmHandleScanout = 0u;

// Fixed 64-byte request packet written to /dev/dri/card0.
// For kDrmCsSubmit, packed GpuCmd packets follow immediately after DrmReq in the same
// write buffer (total length = sizeof(DrmReq) + cs_bytes), or via SHM zero-copy.
struct alignas(8) DrmReq {
    uint32_t op;         // DrmOp
    uint32_t flags;      // Op-specific flags (e.g. kGemFlag*)
    uint32_t handle;     // GEM handle (kGemClose, kModeSetCrtc, kPageFlip)
    uint32_t width;      // Width in pixels (or damage rect w)
    uint32_t height;     // Height in pixels (or damage rect h)
    uint32_t bpp;        // Bits per pixel (32); kModeSetCrtc: screen depth 8, 15, 16, 24 or 32 (0: the current one)
    uint32_t x;          // X offset (CRTC / damage rect); kGemCreate of textures, colour and depth BOs: kTexUse*
    uint32_t y;          // Y offset (CRTC / damage rect)
    uint32_t cs_bytes;   // Byte length of command stream payload following DrmReq
    uint32_t cs_shm_id;  // Optional SHM id for large command stream (0 = inline after DrmReq)
    uint32_t cs_shm_off; // Offset inside cs_shm_id
    uint32_t fmt;        // kGemFlagTexture: PipeFmt; kGemFlag2d: Fmt2d; colour buffers: 0 or the Fmt2d of a screen depth
    uint32_t levels;     // kGemFlagTexture: mip levels (0 = 1)
    uint32_t depth;      // kGemFlagTexture: depth or array layers (0 = 1); 6 * n for cube maps
    uint32_t target;     // kGemFlagTexture: PipeTexTarget; KMS ops (kModeSetCrtc, kPageFlip, kModeGetModes, kModeGetEdid): CRTC index (0 = primary)
    uint32_t pitch;      // kGemFlag2d: row pitch in bytes, a multiple of the pixel size (0 = the server's choice)
                         // kGemFlagTexture: samples per texel (0 = 1), one of PipeCaps::sample_counts
};
static_assert(sizeof(DrmReq) == 64, "DrmReq must be 64 bytes");

// Fixed 64-byte response packet read from /dev/dri/card0.
struct alignas(8) DrmResp {
    int32_t  status;     // 0 on success, negative kErr* on failure
    uint32_t op;         // Echoed DrmOp
    uint32_t handle;     // Allocated GEM handle (kGemCreate) or active CRTC handle
    uint32_t width;      // Active mode width
    uint32_t height;     // Active mode height
    uint32_t pitch;      // Bytes per scanline
    uint32_t bpp;        // Bits per pixel
    uint32_t size;       // BO size in bytes or total VRAM bytes; kCsSubmit: how often the client lost work (DrmResetStatus)
    union {
        uint32_t shm_id; // Shared BO id, or screen Fmt2d for kGetResources and kModeSetCrtc.
        VideoFormat video_format; // Native layout for video replies.
    };
    uint32_t caps;       // kDrmCap* bitmask
    uint32_t vram_off;   // Offset in hardware VRAM for kGemFlagVram BO
                         // kGetResources with kDrmCapShmBuffer: MiB of shared buffers that one client may have
    uint32_t fence_seq;  // Monotonic completion fence sequence number
    char     driver[16]; // Null-terminated driver name (e.g. "boot-fb", "bochs-vbe")
};
static_assert(sizeof(DrmResp) == 64, "DrmResp must be 64 bytes");

// Mode descriptor flags for DrmModeInfo::flags
constexpr uint16_t kDrmModeFlagPreferred = 1u << 0;
constexpr uint16_t kDrmModeFlagCurrent   = 1u << 1;
constexpr uint16_t kDrmModeFlagPHSync    = 1u << 2;
constexpr uint16_t kDrmModeFlagNHSync    = 1u << 3;
constexpr uint16_t kDrmModeFlagPVSync    = 1u << 4;
constexpr uint16_t kDrmModeFlagNVSync    = 1u << 5;

// Display mode descriptor returned by DrmOp::kModeGetModes.
struct alignas(4) DrmModeInfo {
    uint32_t width;      // Active horizontal pixels
    uint32_t height;     // Active vertical lines
    uint32_t refresh_hz; // Refresh rate in Hz (rounded)
    uint32_t clock_khz;  // Pixel clock in kHz (0 if virtual/unspecified)
    uint16_t hsync_start, hsync_end, htotal, pad0;
    uint16_t vsync_start, vsync_end, vtotal;
    uint16_t flags;      // kDrmModeFlag*
};
static_assert(sizeof(DrmModeInfo) == 32, "DrmModeInfo must be 32 bytes");

enum class ConnectorKind : uint8_t {
    kUnknown = 0,
    kLvds    = 1,
    kVga     = 2,
    kDvi     = 3,
    kHdmi    = 4,
    kDp      = 5,
    kEdp     = 6,
    kTv      = 7,
    kVirtual = 8,
};

// CRTC status flags for DrmCrtcInfo::flags
constexpr uint32_t kCrtcFlagConnected = 1u << 0;
constexpr uint32_t kCrtcFlagEnabled   = 1u << 1;
constexpr uint32_t kCrtcFlagPrimary   = 1u << 2;
constexpr uint32_t kCrtcFlagModeset   = 1u << 3;
constexpr uint32_t kCrtcFlagClone     = 1u << 4;

// Display CRTC/output descriptor returned by DrmOp::kModeGetCrtcs.
struct alignas(4) DrmCrtcInfo {
    uint32_t id;          // CRTC index (0 = primary)
    uint32_t flags;       // kCrtcFlag*
    uint32_t width;       // Active mode width (0 if disabled)
    uint32_t height;      // Active mode height (0 if disabled)
    uint32_t pitch;       // Active scanout pitch in bytes
    uint32_t bpp;         // Active bits per pixel
    uint32_t refresh_hz;  // Active refresh rate in Hz
    uint32_t handle;      // Bound GEM handle (0 = primary scanout)
    uint32_t x, y;        // Scanout origin in bound framebuffer
    uint32_t preferred_w; // Preferred / EDID native width (0 if unknown)
    uint32_t preferred_h; // Preferred / EDID native height (0 if unknown)
    uint8_t  connector;   // ConnectorKind
    uint8_t  pad[3];
    char     name[12];    // Null-terminated short output name (e.g. "LVDS-1", "VGA-1", "HDMI-1")
};
static_assert(sizeof(DrmCrtcInfo) == 64, "DrmCrtcInfo must be 64 bytes");

// GPU Command Stream opcodes (packed sequentially inside kDrmCsSubmit payload).
// Every command starts with a 4-byte header: (op:u16, words:u16) where `words` is the
// total command size in 32-bit words (including the 1-word header), enabling forward-
// compatible skipping and future 3D command extensions (0x0100+).
enum class GpuCmdOp : uint16_t {
    kNop          = 0x0000,
    // 2D Engine (0x0001..0x00FF)
    kFillRect     = 0x0001, // [hdr, dst_handle, x, y, w, h, rgb] (7 words)
    kBlit2d       = 0x0002, // [hdr, dst_handle, src_handle, dst_x, dst_y, src_x, src_y, w, h] (9 words)
    kBlitMono1bpp = 0x0003, // [hdr, dst_handle, x, y, w, h, fg_rgb, bg_rgb, packed_1bpp_bits...] (8+N words)
    kPresent      = 0x0004, // [hdr, src_handle, x, y, w, h, (optional flags)] (6 or 7 words): shows this part of src at the
                            //  same place (w, h 0: all); flips if it covers the screen and the display can show src
    kComposite    = 0x0005, // [hdr, dst, src (kPipeNone: solid colour), mask (kPipeNone), op (CompOp), flags (kComp*),
                            //  formats (fmts_2d), colour, clip x, y (i32), w, h, rectangles...], see "2D composition"
    kText         = 0x0006, // [hdr, dst, atlas, flags (kText*), formats (fmts_2d), clip x, y (i32), w, h,
                            //  cell size (w | h << 16), runs...], see "Batched text"
    // 0x0100-0x0115 were the removed triangle and texture commands
    // Programmable pipeline (0x0200+, kDrmCapPipe). Handles are GEM handles; shader ids are per client.
    // Floats are IEEE-754 single precision; state persists per client until changed.
    kPipeShaderCreate   = 0x0200, // [hdr, id, nbytes, gpu::shader wire module...]
    kPipeShaderDestroy  = 0x0201, // [hdr, id]
    kPipeBindShaders    = 0x0202, // [hdr, vs_id, fs_id, optional gs_id (0 = none), optional control id, evaluation id];
                                  //  a geometry shader takes draws of its input primitive type; its stage number in
                                  //  other commands is 3. An evaluation shader (kPipeFeat2Tessellation) takes draws of
                                  //  kPatches, the only ones it takes; with control id 0 the patch passes unchanged and
                                  //  has the default levels. Stage numbers: 4 control, 5 evaluation
    kPipeSetTargets     = 0x0203, // [hdr, ncolor (0..8), zs_handle (kPipeNone), zs_level, zs_layer,
                                  //  (color_handle, level, layer) * ncolor]; layer = array layer, cube face or 3D slice;
                                  //  a kPipeNone colour handle leaves target i unbound; FS colour i goes to target i;
                                  //  optional view format * ncolor (PipeFmt, kNone: the image's);
                                  //  optional samples of draws without targets at 5 + 4 * ncolor (0 = 1; 1, 2, 4, 8, 16
                                  //  within PipeCaps::sample_counts, above 1 needs kPipeFeat2EmptySamples; with a target
                                  //  bound 0 or its count): such draws cover the viewport cut by the scissor up to
                                  //  max_tex_size, all layers;
                                  //  optional stencil_handle, level, layer at 6 + 4 * ncolor (kPipeFeat2StencilTarget;
                                  //  kPipeNone = in zs_handle): its size, level and layers are those of zs_handle;
                                  //  layer kPipeAllLayers or pipe_layers(first, n): clears reach every such layer of the
                                  //  level, draws the one the geometry shader selects from the first on (that without)
    kPipeSetViewport    = 0x0204, // [hdr, x, y, w, h (f32, h < 0 flips), znear, zfar (f32)]
    kPipeSetScissor     = 0x0205, // [hdr, enable, x, y, w, h]; both set number 0 and leave the only one
    kPipeSetBlend       = 0x0206, // [hdr, rt, enable, src_rgb, dst_rgb, eq_rgb, src_a, dst_a, eq_a, color_mask]
    kPipeSetBlendColor  = 0x0207, // [hdr, r, g, b, a (f32)]
    kPipeSetDepthStencil= 0x0208, // [hdr, flags (kPipeDs*), zfunc, front PipeStencil (7), back PipeStencil (7),
                                  //  zmin, zmax (f32, with kPipeDsDepthBounds)]
    kPipeSetRaster      = 0x0209, // [hdr, flags (kPipeRs*), cull, poly_front, poly_back, offset_factor, offset_units,
                                  //  offset_clamp, point_size, line_width (f32), clip_mask, coord_row (optional): the
                                  //  target row FragCoord.y counts from, down, or up with kPipeRsFragCoordLowerLeft;
                                  //  kPipeNone = the edge of the target]
    kPipeSetVertexBuffer= 0x020A, // [hdr, slot, handle (kPipeNone), offset, stride, divisor (0 = per vertex)]
    kPipeSetVertexAttribs=0x020B, // [hdr, count, PipeAttrib * count] (replaces all attribute bindings)
    kPipeSetAttribValue = 0x020C, // [hdr, location, 4 x 32-bit] (current value of an unbound attribute)
    kPipeSetIndexBuffer = 0x020D, // [hdr, handle (kPipeNone), offset, index_bytes (1, 2, 4), restart_en, restart_index]
    kPipeSetConstants   = 0x020E, // [hdr, stage, binding, nbytes, data...] (inline, replaces the binding)
    kPipeBindConstBuffer= 0x020F, // [hdr, stage, binding, handle (kPipeNone), offset, size]
    kPipeSetTexture     = 0x0210, // [hdr, stage, unit, handle (kPipeNone), target, swizzle (4 x u8), base_level, max_level,
                                  //  optional first_layer, layers (0 = to the end), view format (kNone: the image's)]:
                                  //  target, range and format form a view
    kPipeSetSampler     = 0x0211, // [hdr, stage, unit, wrap_s, wrap_t, wrap_r, min, mag, mip, lod_bias, min_lod, max_lod (f32),
                                  //  max_aniso, compare (kPipeNone = off), border r, g, b, a (f32; u32/i32 for integer
                                  //  formats and stencil), optional kPipeSampler*, optional limit of the summed
                                  //  sampler and shader LOD bias (f32, at most 16; default 16)]
    kPipeDraw           = 0x0212, // [hdr, prim, first, count, instances, base_instance]
    kPipeDrawIndexed    = 0x0213, // [hdr, prim, first_index, count, base_vertex (i32), instances, base_instance,
                                  //  optional min_index, max_index: the index values used, before base_vertex]
    kPipeClear          = 0x0214, // [hdr, mask (kPipeClear*), r, g, b, a (f32; u32/i32 for integer targets), depth (f32),
                                  //  stencil]
    kBufWrite           = 0x0215, // [hdr, handle, offset, nbytes, data...]
    kTexWrite           = 0x0216, // [hdr, handle, level, layer, x, y, w, h, data... (texture format, packed rows)]; also
                                  //  2D surfaces (level and layer 0)
    kPipeCopyBuffer     = 0x0217, // [hdr, dst_handle, dst_off, src_handle, src_off, nbytes]
    kPipeBlit           = 0x0218, // [hdr, dst_handle, dst_level, dst_layer, dx, dy, dw, dh, src_handle, src_level,
                                  //  src_layer, sx, sy, sw, sh, filter (PipeFilter)] color surfaces, scaled + converted
    kPipeShaderCreateBo = 0x0219, // [hdr, id, handle, offset, nbytes] wire module read from a buffer (large modules)
    kPipeBlitRegion     = 0x021A, // [hdr, dst_handle, dst_level, dst_layer, src_handle, src_level, src_layer, dx0, dy0,
                                  //  dx1, dy1, sx0, sy0, sx1, sy1 (i32, reversed edges mirror), clip x, y, w, h,
                                  //  mask (kPipeBlit*), filter, optional dst and src view format (kNone: the image's),
                                  //  optional src_layer1, weight (f32 in (0, 1)): colour filtered linearly between the
                                  //  3D slices src_layer and src_layer1 (Vulkan 1.3 section 20.5)]
                                  //  glBlitFramebuffer semantics, see pipe::Blit; the only blit of multisampled
                                  //  textures: unscaled, between equal sample counts, from 1 to all samples, or
                                  //  resolving to 1 (colour: the average, depth, stencil and integers: sample 0)
    kPipeSetLogicOp     = 0x021B, // [hdr, enable, op (PipeLogicOp)] replaces blending on normalized/integer targets
    kPipeSetStipple     = 0x021C, // [hdr, line_factor (1..256), line_pattern (16 bits, bit 0 first), poly rows (32):
                                  //  row 0 at window y % 32 == 0 in the kPipeRsFragCoordLowerLeft orientation,
                                  //  pixel x % 32 == i at bit 31 - i]; used with kPipeRsLineStipple / PolyStipple
    kPipeSetEdgeFlags   = 0x021D, // [hdr, handle (kPipeNone: all edges are boundary edges), offset, stride]: byte
                                  //  per vertex id, nonzero if the edge from the vertex is a boundary edge; applies
                                  //  to triangle lists, quads and polygons; stride 0 is one flag for all vertices
    kPipeQueryBegin     = 0x021E, // [hdr, id (nonzero, per client), type (PipeQueryType) | vertex stream << 8,
                                  //  flags (kPipeQueryResume)] one active query per type and stream; the query object is created on first use
    kPipeQueryEnd       = 0x021F, // [hdr, id]; the result follows with DrmOp::kPipeQuery
    kPipeQueryDestroy   = 0x0220, // [hdr, id] ends the query if active and releases it
    kPipeCopyTexBuffer  = 0x0221, // [hdr, flags (kPipeCopy*), tex_handle, level, layer, x, y, w, h, layers, buf_handle,
                                  //  buf_offset, row_bytes, layer_bytes] raw texels (4x4 blocks when compressed) between
                                  //  a texture region and a buffer; layer = first array layer, cube face or 3D slice
    kPipeSetTexBuffer   = 0x0222, // [hdr, stage, unit, buf_handle (kPipeNone), fmt (PipeFmt), offset, elements, swizzle
                                  //  (optional, as kPipeSetTexture)]: a kBuffer texture over a buffer range,
                                  //  elements <= PipeCaps::max_texel_buffer
    kPipeSetStreamOut   = 0x0223, // [hdr, nbuffers (0..4, 0 = off) | kPipeStreamAppend, ndecls, PipeStreamBuffer * nbuffers,
                                  //  PipeStreamDecl * ndecls (ascending offsets per buffer)]: draws write the vertices
                                  //  of their points, lines and triangles from the start of every buffer range, as
                                  //  long as whole primitives fit in all of them. With kPipeStreamAppend they continue
                                  //  after the last vertex written, also across switching recording off in between.
                                  //  Buffers belong to the vertex stream of their declarations, which is written apart
    kPipeSetSamples     = 0x0224, // [hdr, mask (bit s enables sample s), flags (kPipeMs*), min_shading (f32, optional)]
                                  //  min_shading (kPipeFeat2SampleShading): fraction of the samples of a pixel shaded apart
    kPipeSetMatrix      = 0x0225, // [hdr, which (PipeMatrix), 16 elements in column order]; normals go through the inverse
                                  //  transpose of the modelview matrix, which the server derives
    kPipeSetClipPlane   = 0x0226, // [hdr, index (0..7), a, b, c, d in eye space]; enabled by clip_mask of kPipeSetRaster
    kPipeSetLighting    = 0x0227, // [hdr, flags (kPipeLt*), track (kPipeMat*, << 4 for the back; kPipeMatVertex), model
                                  //  ambient (4), PipeMaterial front, PipeMaterial back]
    kPipeSetLight       = 0x0228, // [hdr, index (0..7), enable, PipeLight]
    kPipeSetTexEnv      = 0x0229, // [hdr, unit, flags (kPipeEnv*), PipeTexEnv]
    kPipeSetTexGen      = 0x022A, // [hdr, unit, modes (PipeTexGen of s, t, r, q, one byte each, s lowest), 4 planes of 4:
                                  //  object space for kObjectLinear, eye space for kEyeLinear]
    kPipeSetFragment    = 0x022B, // [hdr, flags (kPipeFrag*), fog mode (PipeFog), fog r, g, b, density, start, end,
                                  //  alpha func (PipeCompare), alpha ref]
    kPipeSetPoint       = 0x022C, // [hdr, size min, size max (wins when smaller), attenuation constant, linear, quadratic]
    kPipeSetViewports   = 0x022D, // [hdr, n (1..kPipeMaxViewports), (words of kPipeSetViewport and kPipeSetScissor) * n]:
                                  //  kPipeFeat2MultiViewport; shaders select one per primitive with Sem::kViewport,
                                  //  without it or beyond n they get number 0
    kPipeSetTessellation = 0x022E, // [hdr, patch vertices (1..max_patch_vertices), default outer levels (4), inner (2)
                                  //  (f32)]: kPipeFeat2Tessellation
    kPipeFixedFragment = 0x022F, // [hdr, IR bytes, vec4 count, constants, padded serialized IR]. Zero sizes unbind.
    // Compute (kPipeFeatCompute): stage 2 of kPipeSetConstBuffer, kPipeBindConstBuffer, kPipeSetTexture and
    // kPipeSetSampler addresses the compute shader. Commands run in order: the writes of a dispatch, and of the
    // shaders of a draw, are visible to every later command.
    kPipeSetStorageBuffer = 0x0230, // [hdr, stage, slot, buf_handle (kPipeNone), offset, size]: read/write range;
                                  //  stages other than 2 when PipeCaps::max_gfx_storage_bufs, slot below it
    kPipeSetImage       = 0x0231, // [hdr, stage, slot, tex_handle (kPipeNone), fmt (PipeFmt), level, first_layer,
                                  //  layers (0 = to the end)]: texel load, store and atomics on one level; of a 3D
                                  //  texture all slices, or the single one first_layer for 2D images;
                                  //  stages other than 2 when PipeCaps::max_gfx_images, slot below it
    kPipeDispatch       = 0x0232, // [hdr, groups_x, groups_y, groups_z] runs the bound compute shader
    kPipeDispatchIndirect = 0x0233, // [hdr, buf_handle, offset]: three u32 group counts from the buffer
    kPipeBindCompute    = 0x0234, // [hdr, cs_id (kPipeNone)]: independent of kPipeBindShaders
    kPipeSetStorageTexelBuffer = 0x0235, // [hdr, stage, slot, buf_handle (kPipeNone), fmt (PipeFmt), offset, texels]:
                                  //  kPipeSetImage slot over a buffer range, texels <= PipeCaps::max_texel_buffer;
                                  //  the last of the two binds of a slot holds
};

constexpr uint32_t kPipeNone = 0xffffffffu;
constexpr uint32_t kPipeAllLayers = 0xffffffffu;    // kPipeSetTargets, kPipeFeatGeometry
constexpr uint32_t pipe_layers(uint32_t first, uint32_t n) { return n > 1 ? n << 16 | first : first; } // both below 2^16
constexpr uint32_t kPipeMaxViewports = 16, kPipeViewportWords = 11; // kPipeSetViewports
constexpr uint32_t kPipeStreamAppend = 1u << 8;      // kPipeSetStreamOut: continue after the last vertex written

// 2D pixel formats, named from the most to the least significant bit of a little-endian pixel word (DRM fourcc
// order: kRgb888 is stored B, G, R). X bits read as opaque and are undefined after a write.
// Pixels are little-endian words in memory on every host, the channels named from the high bits down: kXrgb8888
// is the bytes B, G, R, X, kRgb565 the low byte (green 2..0, blue) first, kRgb888 the bytes B, G, R.
enum class Fmt2d : uint32_t {
    kNative = 0, // the format the surface was created with
    kRgb565, kBgr565, kXrgb1555, kArgb1555, kArgb4444, kRgb888, kBgr888, kXrgb8888, kArgb8888, kXbgr8888, kAbgr8888,
    kXrgb2101010, kArgb2101010,
    kA8, // alpha only: colour reads as black
    kA1, // 1 bit per pixel, leftmost pixel in bit 7; masks and glyph atlases only
    kRgb332, // 8-bit TrueColor: red in bits 7..5, green 4..2, blue 1..0 (the screen of 8 bpp displays)
    kRgbx8888, // the bytes X, B, G, R: a big-endian word 0xXXBBGGRR (Sun FFB/AFB screens; X is not alpha); PipeFmt::kX8B8G8R8Unorm
    kCount
};

// 2D surfaces are BOs created with kGemFlag2d, the scanout (in the screen's format) and fixed-function colour BOs
// (DrmReq::fmt, else 32 bits: kArgb8888, or kXrgb8888 with kGemFlagScanout; 16 bits: their kGemFlagFmt*). fmts_2d() selects per command how a
// surface is interpreted; the format must have the same number of bits per pixel as the surface.
//
// kFillRect takes 0x00RRGGBB, converted to the surface format with the alpha bits cleared (kA8: alpha in bits 7..0).
// kBlit2d copies bits between surfaces of the same layout (X or A included) and otherwise converts with CompOp::kSrc
// on premultiplied alpha; it clips both rectangles to their surfaces and handles overlap like memmove. kTexWrite
// (level and layer 0) uploads packed rows to 2D surfaces; kA1 rows are padded to bytes, x and w are multiples of 8.
//
// 2D composition. Each rectangle maps the centre of destination pixel x to the source position
//   u = sx + (x - dx + 1/2) * sw / dw   (v, and the mask position, likewise)
// with negative sw or sh mirroring that axis: the source rectangle is [sx + sw, sx). Positions are clamped to the
// part of the source rectangle inside the surface, so edges repeat and neighbouring atlas pixels are never read.
// Nearest takes pixel floor(u); kCompLinear interpolates between pixel centres, on the stored components (kA1 masks
// are always nearest). A position less than 1/64 pixel below a pixel boundary may round up. Every destination
// pixel inside rectangle, clip and surface then becomes, with premultiplied components in [0, 1] and s = source:
//   straight alpha (kCompStraight): s.rgb *= s.a
//   colour c (0xAARRGGBB, straight): s.rgb *= c.rgb * c.a, s.a *= c.a   (global opacity: 0xAAffffff)
//   mask alpha m (alpha of any format, 1 for X formats): s *= m
//   dst = s * Fs + dst * Fd, factors by CompOp, saturated and rounded to nearest
// Without a source, s is the colour c, premultiplied unless kCompStraight is set. Destinations without alpha read
// alpha 1. Pixels outside the rectangles never change. Same-format kSrc without scaling is exact. Otherwise
// one rectangle is within 1 step of the destination format for kClear, kSrc, kDst and kAdd, and within 2 for the
// operators with other factors: a GPU may round the colour and the factors to the precision of the destination
// before it blends. kCompLinear adds 1 step, and 5 or 6-bit sources into 10-bit destinations add 2, as samplers may
// widen them to 8 bits first. Rectangles draw in order; source and mask are read as they were before the command,
// also when they overlap the destination. Rectangles with a zero or negative destination size or
// without source pixels draw nothing. Invalid commands fail before anything is drawn.
enum class CompOp : uint32_t { //   Fs       Fd
    kClear,       //   0        0
    kSrc,         //   1        0
    kDst,         //   0        1
    kOver,        //   1        1 - As
    kOverReverse, //   1 - Ad   1
    kIn,          //   Ad       0
    kInReverse,   //   0        As
    kOut,         //   1 - Ad   0
    kOutReverse,  //   0        1 - As
    kAtop,        //   Ad       1 - As
    kAtopReverse, //   1 - Ad   As
    kXor,         //   1 - Ad   1 - As
    kAdd,         //   1        1
    kCount
};
constexpr uint32_t kCompStraight = 1u << 0; // source alpha (or the solid colour's) is not premultiplied
constexpr uint32_t kCompLinear   = 1u << 1; // bilinear filtering of source and mask
constexpr uint32_t kCompositeWords = 12;    // words before the rectangles

// Rectangle words: dx, dy, dw, dh, then sx, sy, sw, sh with a source and mx, my, mw, mh with a mask (all i32).
constexpr uint32_t comp_rect_words(bool src, bool mask) { return 4u + (src ? 4u : 0u) + (mask ? 4u : 0u); }

// Batched text: glyphs of a kA8 (or other format with alpha) or kA1 atlas, unscaled, in order. Runs follow each other:
//   [x | y << 16 (i16 pixels), glyph count, fg, bg (straight 0xAARRGGBB)], then per glyph
//   [dx | dy << 16 (i16, from the run position), atlas x | y << 16, w | h << 16], or with kTextCells
//   16-bit cell numbers, two per word (low half first): glyph i covers the cell at x + i * cell width and shows
//   atlas cell n, counted in rows of atlas width / cell width cells; a number past the atlas is a blank glyph.
// A pixel with coverage m becomes fg * m Over dst; with kTextBackground bg Over dst first. Atlas rectangles must lie
// inside the atlas. The atlas must not overlap the destination. Rounding as for kOver.
constexpr uint32_t kTextBackground = 1u << 0;
constexpr uint32_t kTextCells      = 1u << 1;
constexpr uint32_t kTextWords = 10, kTextRunWords = 4; // words before the runs, words of a run header

inline constexpr uint32_t fmts_2d(Fmt2d dst, Fmt2d src = Fmt2d::kNative, Fmt2d mask = Fmt2d::kNative) {
    return static_cast<uint32_t>(dst) | static_cast<uint32_t>(src) << 8 | static_cast<uint32_t>(mask) << 16;
}

// GPU generations by what the hardware accelerates (cumulative). The pipe commands always run at the
// level PipeCaps reports for the executing backend; hw_level tells clients what is fast.
//
// kFixed: there are no shader commands; draws take the fixed-function state (kPipeSetMatrix to kPipeSetPoint), vertex
// attributes at the PipeFixedAttrib locations and the textures of stage 1. Texture swizzles, views, layered
// targets and sample queries do not exist. A mode that PipeCaps does not list draws with the closest one
// of the hardware. Textures are only created in the formats and sizes the card can sample, buffers are read by the CPU.
// Only a client that asks with kPipeCapsFixed gets this level, others get kNone on such a card: no shaders in software.
enum class PipeLevel : uint32_t {
    kNone  = 0, // no 3D acceleration
    kFixed = 1, // fixed function only: state commands in place of shaders
    kSm2   = 2, // programmable fragments with static limits, vertex stage may be software (i915, R300)
    kSm3   = 3, // vertex + fragment programs with flow control and vertex texturing (R500, NV40)
    kSm4   = 4, // integer ops, unbounded programs, texture arrays, 8 render targets, instancing (Fermi, GCN)
};

constexpr uint32_t kPipeFeatHw           = 1u << 0;  // draws execute on the GPU
constexpr uint32_t kPipeFeatVertexHw     = 1u << 1;  // vertex programs execute on the GPU (else the CPU runs them: gpu-srv or the driver)
constexpr uint32_t kPipeFeatFallback     = 1u << 2;  // shaders beyond the hardware limits run in software, not fail
constexpr uint32_t kPipeFeatFlowControl  = 1u << 3;  // dynamic branches and loops
constexpr uint32_t kPipeFeatVsTexture    = 1u << 4;
constexpr uint32_t kPipeFeatInteger      = 1u << 5;
constexpr uint32_t kPipeFeatNpot         = 1u << 6;  // non-power-of-two textures with mipmaps and repeat
constexpr uint32_t kPipeFeatTex3d        = 1u << 7;
constexpr uint32_t kPipeFeatTexCube      = 1u << 8;
constexpr uint32_t kPipeFeatTexArray     = 1u << 9;
constexpr uint32_t kPipeFeatTexFloat     = 1u << 10; // filterable half/float textures
constexpr uint32_t kPipeFeatRtFloat      = 1u << 11; // half/float render targets with blending
constexpr uint32_t kPipeFeatTexCompressed= 1u << 12; // BC1-3
constexpr uint32_t kPipeFeatInstancing   = 1u << 13;
constexpr uint32_t kPipeFeatIndepBlend   = 1u << 14; // per render target blend state (implies kPipeFeatIndepEnable)
constexpr uint32_t kPipeFeatDepthClamp   = 1u << 15;
constexpr uint32_t kPipeFeatShadow       = 1u << 16; // depth compare sampling
constexpr uint32_t kPipeFeatTexCubeArray = 1u << 17; // cube map arrays
constexpr uint32_t kPipeFeatIndepEnable  = 1u << 19; // per render target blend enables and colour masks, one blend function
constexpr uint32_t kPipeFeatDepthFloat   = 1u << 24; // kZ32Float and kZ32FloatS8X24Uint
constexpr uint32_t kPipeFeatSrgb         = 1u << 25; // sRGB textures decode to linear space when sampled
constexpr uint32_t kPipeFeatStreamOut    = 1u << 27; // kPipeSetStreamOut, kPipeRsDiscard
constexpr uint32_t kPipeFeatTexRgtc      = 1u << 28; // BC4 and BC5, unsigned and signed
constexpr uint32_t kPipeFeatCubeFaces   = 1u << 18; // kPipeSamplerCubeFaces is followed
constexpr uint32_t kPipeFeatTexMs       = 1u << 29; // multisampled textures are fetched by sample (k2DMS, k2DMSArray)
constexpr uint32_t kPipeFeatCompute      = 1u << 20; // compute shaders, storage buffers and images (PipeCaps max_cs_*)
constexpr uint32_t kPipeFeatTexOffset    = 1u << 21; // constant texel offsets of texture instructions (shader::Inst::offset)
constexpr uint32_t kPipeFeatGeometry    = 1u << 22; // geometry shaders, adjacency, layered targets, primitive queries
constexpr uint32_t kPipeFeatDualSrc     = 1u << 23; // second fragment colour for target 0 (PipeBlendFactor::kSrc1Color ...)
constexpr uint32_t kPipeFeatFmtWide      = 1u << 26; // snorm, 16-bit normalized, packed float and integer formats
// Draws on the GPU honour kPipeSetTexture views: first_layer/layers ranges and targets other than the storage's
// (GL_ARB_texture_view); gpu-srv reports it from FbDev::pipe_tex_views
constexpr uint32_t kPipeFeatTexView      = 1u << 30;
// PipeCaps::features2
constexpr uint32_t kPipeFeat2SampleShading = 1u << 0; // min_shading of kPipeSetSamples, sample inputs, kSampleId, kSamplePos,
                                                      // kSampleMask and the Interp ops of shaders
constexpr uint32_t kPipeFeat2MultiViewport = 1u << 1; // kPipeSetViewports, Sem::kViewport in geometry and fragment shaders
constexpr uint32_t kPipeFeat2VertexLayer   = 1u << 2; // vertex and evaluation shaders write Sem::kLayer, and kViewport with
                                                      // the bit above
constexpr uint32_t kPipeFeat2TexBptc       = 1u << 3; // BC6H and BC7 textures
constexpr uint32_t kPipeFeat2EmptySamples = 1u << 4; // kPipeSetTargets samples of draws without targets
constexpr uint32_t kPipeFeat2CullDistance = 1u << 5; // Sem::kCullDist, at most 8 clip and cull distances together
constexpr uint32_t kPipeFeat2Tessellation = 1u << 6; // control and evaluation shaders, PipePrim::kPatches; max_tess_*
// Stores and atomics on storage buffers and images, MemBar; without the bit the stage only reads them
constexpr uint32_t kPipeFeat2FragmentStores = 1u << 7; // fragment shaders, with Module::early_depth deciding their tests
constexpr uint32_t kPipeFeat2VertexStores = 1u << 8;   // vertex, control, evaluation and geometry shaders
constexpr uint32_t kPipeFeat2PipelineStats = 1u << 9;  // the statistics queries, PipeQueryType::kIaVertices to kCsInvocations
constexpr uint32_t kPipeFeat2DepthBounds = 1u << 10;   // kPipeDsDepthBounds
constexpr uint32_t kPipeFeat2MirrorClamp = 1u << 11;   // PipeWrap::kMirrorClampToEdge
// Math operations keep the error limits of GL_ARB_shader_precision: kDiv 2.5 ulp, kRsq 2, kSqrt, kExp2 and kLog2 3, kPow 16
constexpr uint32_t kPipeFeat2ShaderPrecision = 1u << 12;
constexpr uint32_t kPipeFeat2GroupVote = 1u << 13;       // shader::Op::kVoteAny
constexpr uint32_t kPipeFeat2FineDerivatives = 1u << 14; // kDdx within the pixel's own row of the quad, kDdy within its column
constexpr uint32_t kPipeFeat2TargetReads = 1u << 15;     // a draw may sample texels of its own targets that earlier draws wrote
constexpr uint32_t kPipeFeat2TexEtc2 = 1u << 16;         // ETC2 and EAC textures
constexpr uint32_t kPipeFeat2HelperInput = 1u << 17;     // Sem::kHelper
constexpr uint32_t kPipeFeat2FloatExchange = 1u << 18;   // kAtomImg with AtomOp::kXchg on images of kR32Float
constexpr uint32_t kPipeFeat2Doubles = 1u << 19;         // shader ops of class kD except kDFma
constexpr uint32_t kPipeFeat2DoubleFma = 1u << 20;       // shader::Op::kDFma, rounded once; only with kPipeFeat2Doubles
constexpr uint32_t kPipeFeat2StencilTarget = 1u << 21;   // kPipeSetTargets with stencil from an image of its own

// Experimental vertex/fragment compiler input, independent of GL version and geometry support.
constexpr uint32_t kPipeFeat2Glsl150 = 1u << 22;
// Active GLSL program changes may share a command stream without a submit.
constexpr uint32_t kPipeFeat2ProgramBatch = 1u << 23;
// max_gfx_storage_bufs and max_gfx_images hold for fragment shaders only, the other graphics stages have no slots
constexpr uint32_t kPipeFeat2FragmentStorage = 1u << 24;
// sRGB targets encode from and blend in linear space (GL_FRAMEBUFFER_SRGB); without it they take stored values
constexpr uint32_t kPipeFeat2SrgbRender = 1u << 25;
// Slices of 3D textures can be drawn to directly; without it libGL draws them through a render target and a copy back
// (for layouts that interleave z, as NV2x-NV4x Morton boxes; drivers with linear or tiled 3D slices set it)
constexpr uint32_t kPipeFeat2Tex3dTarget = 1u << 26;

// Limits of the executing backend; 0 = no fixed limit. Point size and line width are f32 bits.
struct PipeCaps {
    uint32_t size;      // sizeof(PipeCaps) as written by the server
    uint32_t level;     // PipeLevel the pipe commands provide
    uint32_t hw_level;  // PipeLevel the GPU accelerates
    uint32_t features;  // kPipeFeat*
    uint32_t max_tex_size, max_tex3d_size, max_cube_size, max_layers;
    // PipeLevel::kFixed: max_fs_units is the texture units of the fixed-function path, at most kPipeFixedUnits
    uint32_t max_fs_units, max_vs_units, max_targets, max_attribs, max_varyings, max_cbuf_vec4s;
    uint32_t max_vs_insts, max_fs_insts, max_temps;
    uint32_t max_point_size, max_line_width; // f32 bits
    uint32_t samples_bits; // counter bits of PipeQueryType::kSamplesPassed, 0 when samples are not counted
    uint32_t point_size_gran, line_width_gran; // antialiased size steps, f32 bits; 0 = integral sizes only
    uint32_t max_texel_buffer; // elements of a kPipeSetTexBuffer texture; 0 = no buffer textures
    uint32_t sample_counts; // supported samples per texel of 2D render targets: bit n (a power of two) for n samples
    uint32_t timer_bits; // bits of PipeQueryType::kTimeElapsed results, 0 when time is not measured
    uint32_t max_cs_threads; // invocations per workgroup, 0 = no compute
    uint32_t max_cs_size_x, max_cs_size_y, max_cs_size_z; // workgroup size limits
    uint32_t max_cs_shared; // shared memory bytes per workgroup
    uint32_t max_cs_storage_bufs, max_cs_images; // kPipeSetStorageBuffer / kPipeSetImage slots of the compute stage
    uint32_t features2; // kPipeFeat2*
    uint32_t max_gs_vertices, max_gs_vec4s; // a geometry shader's output vertices, and vec4s over all of them
    uint32_t max_gs_inputs, max_gs_outputs; // vec4s per vertex
    uint32_t max_gather_comps; // texture gather (with texel offsets) and LOD queries work on every target and format; 0 = no
    uint32_t max_aniso; // highest max_aniso of kPipeSetSampler, below 2 = no anisotropic filtering
    uint32_t max_xfb_components; // kPipeSetStreamOut components per buffer; 0 = not reported
    // Sample locations of 2, 4, 8 and 16 samples, x | y << 4 in 1/16 pixel from the top-left corner of a
    // pixel in memory; a count with all zero entries has the standard locations (gpu::pipe::sample_positions)
    uint8_t sample_pos[4][16];
    // kPipeSetStorageBuffer slots of each graphics stage; 0 = graphics stages read storage buffers
    // through constant buffers (gpu::shader::kMaxStorageBufferBytes)
    uint32_t max_gfx_storage_bufs;
    uint32_t max_storage_range; // bytes of one storage buffer binding in every stage; 0 = kMaxStorageBufferBytes
    // texture units per stage including those only fetched or size-queried (storage image reads, texel buffers,
    // input attachments); max_fs_units of them can sample, 0 = max_fs_units
    uint32_t max_tex_bindings;
    // What PipeLevel::kFixed hardware does, one bit per enumerator; all 0 on the other levels
    uint32_t env_ops;              // PipeEnvOp
    uint32_t blend_src, blend_dst; // PipeBlendFactor
    uint32_t blend_eqs;            // PipeBlendEq
    uint32_t stencil_ops;          // PipeStencilOp; 0 = no stencil
    uint32_t tex_wraps;            // PipeWrap
    uint32_t fixed_flags;          // kPipeFixed*
    uint32_t target_align;         // rendered images are a multiple of this many pixels wide and of one size; 0 = any
    // kPipeFeat2Tessellation
    uint32_t max_patch_vertices, max_tess_level;
    uint32_t max_tess_vec4s;       // per vertex: control shader inputs and outputs, evaluation shader inputs and outputs
    uint32_t max_patch_vec4s;      // per patch, the levels not counted
    uint32_t max_tess_total_vec4s; // control shader outputs of all vertices and of the patch
    uint32_t max_gfx_images;       // kPipeSetImage slots of each graphics stage
    uint32_t max_vertex_streams;   // of geometry shaders, stream output and primitive queries; 0 = only stream 0
    uint32_t stencil_bits;         // of every stencil buffer the pipe draws, whatever its format; 0 = 8
    // PipeLevel::kFixed: the PipeFmt (a 16 bit one) RGB textures of up to 8 bits are stored in, as the hardware
    // samples them without a copy; 0 = kB8G8R8A8Unorm
    uint32_t fixed_tex_rgb;
    uint32_t max_clip_distances; // clip distances (user clip planes) a draw may enable, at least 6; 0 = 8
};
static_assert(sizeof(PipeCaps) == 308);

constexpr uint32_t kPipeCapsFixed = 1u << 0; // DrmOp::kPipeCaps: the client can drive PipeLevel::kFixed

constexpr uint32_t kPipeFixedCrossbar    = 1u << 0; // PipeEnvSrc::kTexture0 + unit
constexpr uint32_t kPipeFixedSepAlpha    = 1u << 1; // blend factors and equations for alpha of their own
constexpr uint32_t kPipeFixedLogicOp     = 1u << 2;
constexpr uint32_t kPipeFixedPolyStipple = 1u << 3; // any pattern
constexpr uint32_t kPipeFixedColorMask   = 1u << 4;
constexpr uint32_t kPipeFixedTwoStencil  = 1u << 5; // stencil state for back faces of its own
constexpr uint32_t kPipeFixedFragment    = 1u << 7; // bounded fragment IR on the fixed T&L path
constexpr uint32_t kPipeFixedRect        = 1u << 6; // PipeTexTarget::kRect without kPipeFeatNpot

// Pixel and vertex formats of the programmable pipeline (memory order as named, little-endian words).
enum class PipeFmt : uint32_t {
    kNone = 0,
    kB8G8R8A8Unorm, kR8G8B8A8Unorm, kB5G6R5Unorm, kB4G4R4A4Unorm, kB5G5R5A1Unorm, kR8Unorm, kR8G8Unorm,
    kR16G16B16A16Float, kR32G32B32A32Float, kR32Float, kR16Float, kR10G10B10A2Unorm,
    kZ16Unorm, kZ24UnormS8Uint, kZ32Float,
    kBc1Unorm, kBc2Unorm, kBc3Unorm, // DXT1/3/5
    // Additional vertex formats
    kR32G32Float, kR32G32B32Float, kR16G16Float,
    kR8G8B8A8Snorm, kR8G8B8A8Uint, kR8G8B8A8Sint, kR16G16Unorm, kR16G16Snorm, kR16G16B16A16Unorm,
    kR16G16B16A16Snorm, kR16G16Sint, kR16G16B16A16Sint, kR32Uint, kR32G32Uint, kR32G32B32Uint,
    kR32G32B32A32Uint, kR32Sint, kR32G32Sint, kR32G32B32Sint, kR32G32B32A32Sint, kR8G8B8A8Uscaled,
    kR16G16Sscaled, kR16G16B16A16Sscaled,
    // Further texture formats
    kR8Snorm, kR8G8Snorm, kR8Uint, kR8Sint, kR8G8Uint, kR8G8Sint, kR16Uint, kR16Sint, kR16G16Uint, kR16G16B16A16Uint,
    kR8G8B8A8Srgb, kB8G8R8A8Srgb,
    kZ32FloatS8X24Uint, // 8 bytes: the depth, then the stencil in the low byte of the second word
    kBc1Srgb, kBc2Srgb, kBc3Srgb,
    kR11G11B10Float, kR9G9B9E5Float, // red in the low bits; the shared exponent format only samples
    kR10G10B10A2Uint, // packed 10/10/10/2-bit integer, after the formats above to keep their numbers
    kBc4Unorm, kBc4Snorm, kBc5Unorm, kBc5Snorm, // RGTC: red, red and green
    kR16Unorm, kR16Snorm,
    kBc6hUfloat, kBc6hSfloat, kBc7Unorm, kBc7Srgb, // BPTC, kPipeFeat2TexBptc
    // kPipeSetTexture view format of a kZ24UnormS8Uint / kZ32FloatS8X24Uint texture: its stencil as uint in R (G, B 0,
    // A 1); drivers able to sample it report kFmtCapTexture for it
    kS8Uint,
    kEtc2Rgb8Unorm, kEtc2Rgb8Srgb, kEtc2Rgb8A1Unorm, kEtc2Rgb8A1Srgb, kEtc2Rgba8Unorm, kEtc2Rgba8Srgb, // kPipeFeat2TexEtc2
    kEacR11Unorm, kEacR11Snorm, kEacRg11Unorm, kEacRg11Snorm,
    // Screen and window formats of 24 and 8 bpp displays: bytes B, G, R (DRM RGB888, packed), and one byte with red in
    // bits 7..5, green 4..2, blue 1..0 (DRM RGB332, GL_UNSIGNED_BYTE_3_3_2)
    kB8G8R8Unorm, kB2G3R3Unorm,
    // Bytes X, B, G, R (the big-endian word 0xXXBBGGRR of Fmt2d::kRgbx8888, Sun FFB/AFB): X is not alpha, it reads as
    // 1 and draws leave it alone
    kX8B8G8R8Unorm,
    kCount
};

// GL order; quads, quad strips and polygons keep their outline for polygon modes (provoking vertex last, polygon first)
enum class PipePrim : uint32_t {
    kPoints, kLines, kLineLoop, kLineStrip, kTriangles, kTriangleStrip, kTriangleFan, kQuads, kQuadStrip, kPolygon,
    kLinesAdj, kLineStripAdj, kTrianglesAdj, kTriangleStripAdj, // kPipeFeatGeometry; adjacent vertices reach only the GS
    kPatches, // kPipeFeat2Tessellation; vertices of an incomplete last patch are ignored
};
enum class PipeCompare : uint32_t { kNever, kLess, kEqual, kLessEqual, kGreater, kNotEqual, kGreaterEqual, kAlways };
enum class PipeStencilOp : uint32_t { kKeep, kZero, kReplace, kIncrSat, kDecrSat, kInvert, kIncrWrap, kDecrWrap };
enum class PipeBlendFactor : uint32_t {
    kZero, kOne, kSrcColor, kOneMinusSrcColor, kDstColor, kOneMinusDstColor, kSrcAlpha, kOneMinusSrcAlpha,
    kDstAlpha, kOneMinusDstAlpha, kConstColor, kOneMinusConstColor, kConstAlpha, kOneMinusConstAlpha, kSrcAlphaSaturate,
    kSrc1Color, kOneMinusSrc1Color, kSrc1Alpha, kOneMinusSrc1Alpha, // kPipeFeatDualSrc
};
enum class PipeBlendEq : uint32_t { kAdd, kSubtract, kReverseSubtract, kMin, kMax };
enum class PipeCull : uint32_t { kNone, kFront, kBack, kFrontAndBack };
enum class PipePolyMode : uint32_t { kFill, kLine, kPoint };
// GL order (GL_CLEAR + n): s = fragment, d = framebuffer bits
enum class PipeLogicOp : uint32_t {
    kClear, kAnd, kAndReverse, kCopy, kAndInverted, kNoop, kXor, kOr, kNor, kEquiv, kInvert, kOrReverse, kCopyInverted,
    kOrInverted, kNand, kSet,
};
// kClamp: GL_CLAMP (GL 2.1 section 3.8.7), coordinates clamped to [0, 1] (rectangles [0, size]); linear filtering
// at the edges blends with the border colour, nearest filtering acts as clamp to edge.
enum class PipeWrap : uint32_t { kRepeat, kMirroredRepeat, kClampToEdge, kClampToBorder, kMirrorClampToEdge, kClamp };
enum class PipeFilter : uint32_t { kNearest, kLinear };
enum class PipeMipFilter : uint32_t { kNone, kNearest, kLinear };
enum class PipeTexTarget : uint32_t { k1D, k2D, k3D, kCube, k1DArray, k2DArray, kCubeArray, kRect, kBuffer,
                                      k2DMS, k2DMSArray }; // multisampled textures, created as k2D and k2DArray

// PipeTexture swizzle selectors
constexpr uint8_t kPipeSwzR = 0, kPipeSwzG = 1, kPipeSwzB = 2, kPipeSwzA = 3, kPipeSwz0 = 4, kPipeSwz1 = 5;

constexpr uint32_t kPipeDsDepthTest  = 1u << 0;
constexpr uint32_t kPipeDsDepthWrite = 1u << 1;
constexpr uint32_t kPipeDsStencil    = 1u << 2;
// Samples pass only where the stored depth lies in [zmin, zmax] (kPipeFeat2DepthBounds); without depth they pass
constexpr uint32_t kPipeDsDepthBounds = 1u << 3;

// Front facing when area = -1/2 * sum(x_i * y_(i+1) - x_(i+1) * y_i) over framebuffer coordinates (y down) is
// positive with kPipeRsFrontCcw set, or negative without (Vulkan's definition: visually counter-clockwise).
constexpr uint32_t kPipeRsFrontCcw      = 1u << 0;
constexpr uint32_t kPipeRsOffsetFill    = 1u << 1;
constexpr uint32_t kPipeRsOffsetLine    = 1u << 2;
constexpr uint32_t kPipeRsOffsetPoint   = 1u << 3;
constexpr uint32_t kPipeRsProgPointSize = 1u << 4; // point size from the vertex shader
constexpr uint32_t kPipeRsPointSprite   = 1u << 5; // sprite rules (GL 4.6 14.4.1), else GL 2.1 3.4 points
constexpr uint32_t kPipeRsFlatFirst     = 1u << 6; // provoking vertex is the first (Vulkan) instead of the last (GL)
constexpr uint32_t kPipeRsClipHalfZ     = 1u << 7; // clip-space z in [0, w] (Vulkan) instead of [-w, w] (GL)
constexpr uint32_t kPipeRsDepthClamp    = 1u << 8;
constexpr uint32_t kPipeRsFragCoordLowerLeft = 1u << 9; // FragCoord.y counted from the bottom (GL window origin)
constexpr uint32_t kPipeRsLineSmooth    = 1u << 10;
constexpr uint32_t kPipeRsPointSpriteLowerLeft = 1u << 11; // PointCoord.t origin at the bottom
constexpr uint32_t kPipeRsFlatShade     = 1u << 12; // colour inputs (primary, secondary) take the provoking vertex value
constexpr uint32_t kPipeRsTwoSide       = 1u << 13; // colour inputs take the back colour outputs on back faces
constexpr uint32_t kPipeRsLineStipple   = 1u << 14; // kPipeSetStipple line pattern; counter restarts per primitive
constexpr uint32_t kPipeRsPolyStipple   = 1u << 15; // kPipeSetStipple pattern masks filled polygons
constexpr uint32_t kPipeRsDiscard       = 1u << 16; // primitives are not rasterized, only written to stream buffers
constexpr uint32_t kPipeRsMultisample   = 1u << 17; // multisampled targets: coverage and depth per sample position, else
                                                    // all samples of a pixel follow its centre
constexpr uint32_t kPipeRsPointSmooth   = 1u << 18; // antialiased round points, without sprite coordinates
constexpr uint32_t kPipeRsClampFragColor = 1u << 19; // colour outputs clamp to [0, 1] before blending (ARB_color_buffer_float);
                                                     // pipes that ignore it rely on the clamp in the shader
constexpr uint32_t kPipeRsWindowLowerLeft = 1u << 20; // GL window y rises against the target rows (row 0 is GL's top): points
                                                      // without kPipeRsPointSprite centre on GL's pixel grid (GL 2.1 3.4.1);
                                                      // libvk never sets it, pipes drawing all points as sprites may ignore it

// kPipeSetSamples flags, applied to the fragment before the depth and stencil tests. The alpha of colour output 0
// selects the covered samples; afterwards alpha becomes 1 in all colour outputs.
constexpr uint32_t kPipeMsAlphaToCoverage = 1u << 0;
constexpr uint32_t kPipeMsAlphaToOne      = 1u << 1;

constexpr uint32_t kPipeBlitColor   = 1u << 0;
constexpr uint32_t kPipeBlitDepth   = 1u << 1;
constexpr uint32_t kPipeBlitStencil = 1u << 2;

constexpr uint32_t kPipeClearColor   = 1u << 0;
constexpr uint32_t kPipeClearDepth   = 1u << 1;
constexpr uint32_t kPipeClearStencil = 1u << 2;
constexpr uint32_t kPipeClearNoMasks = 1u << 8; // ignore write masks (Vulkan); scissor still applies

// Query types: kSamplesPassed counts the samples of draws that pass the depth/stencil tests and are not
// discarded (GL 2.1 section 4.1.7); clears, blits and copies do not count. kTimeElapsed: nanoseconds from the
// completion of the commands before kPipeQueryBegin to the completion of those before kPipeQueryEnd
// (EXT_timer_query). kFence: no value, the result is available once the commands before kPipeQueryEnd completed.
// kTimestamp: time of one clock of the device, in nanoseconds, at the completion of the commands before
// kPipeQueryEnd, or when kPipeQueryEnd executes with kPipeQueryNow (ARB_timer_query).
// kPrimsGenerated and kPrimsWritten (kPipeFeatGeometry) count the primitives after the last vertex stage and those
// that fitted into the stream buffers, of one vertex stream (PipeCaps::max_vertex_streams).
// Statistics (kPipeFeat2PipelineStats), in the order of VkQueryPipelineStatisticFlagBits: vertices and primitives
// the draws assemble, vertex shader invocations, geometry shader invocations and the primitives they emit,
// primitives reaching clipping and those it passes on, fragment shader invocations, patches of control shaders,
// evaluation shader invocations, compute shader invocations of dispatches.
enum class PipeQueryType : uint32_t {
    kSamplesPassed, kTimeElapsed, kFence, kTimestamp, kPrimsGenerated, kPrimsWritten,
    kIaVertices, kIaPrims, kVsInvocations, kGsInvocations, kGsPrims, kClipInvocations, kClipPrims, kFsInvocations,
    kTcsPatches, kTesInvocations, kCsInvocations
};
constexpr uint32_t kPipeQueryTypes = 17;
constexpr uint32_t kPipeQueryStatFirst = 6, kPipeQueryStats = 11;
constexpr uint32_t kPipeQueryNow    = 1u << 1; // kPipeQueryBegin of a kTimestamp
constexpr uint32_t kPipeQueryResume = 1u << 0; // kPipeQueryBegin: add to the previous result instead of restarting
constexpr uint32_t kPipeQueryWait   = 1u << 0; // DrmOp::kPipeQuery: block until the result is available

constexpr uint32_t kPipeQueryReady = 1u; // PipeQueryResult::available: value is final
constexpr uint32_t kPipeQueryLost  = 2u; // a GPU reset took the work, there will be no value

struct PipeQueryResult {
    uint32_t size;      // sizeof(PipeQueryResult) as written by the server
    uint32_t available; // 0 while the work is not finished, else kPipeQuery*
    uint64_t value;
};
static_assert(sizeof(PipeQueryResult) == 16);

// GPU resets that took work of this client, by its part in them. The counts only grow: a context or device keeps those
// of its creation and compares.
struct DrmResetStatus {
    uint32_t size;     // sizeof(DrmResetStatus) as written by the server
    uint32_t guilty;   // only this client had work in the request that did not complete
    uint32_t innocent; // its queued work was lost with the work of another client
    uint32_t unknown;  // several clients shared that request, or the driver cannot tell
    uint32_t flags;    // kReset*
    uint32_t reserved;
};
static_assert(sizeof(DrmResetStatus) == 24);
constexpr uint32_t kResetGpuDown = 1u << 0; // a reset failed, or this process caused too many: nothing of it runs any more
// kPipeCopyTexBuffer flags: direction and the aspect of a packed depth/stencil texel (Z24S8: depth as 4 bytes with
// the 24-bit value in the low bits, upper byte 0 when read and kept when written; stencil as 1 byte)
constexpr uint32_t kPipeCopyToBuffer = 1u << 0;
constexpr uint32_t kPipeCopyDepth    = 1u << 1;
constexpr uint32_t kPipeCopyStencil  = 1u << 2;
// kPipeSetSampler flags: texel-space coordinates, sampling the view's base level
constexpr uint32_t kPipeSamplerUnnormalized = 1u << 0;
constexpr uint32_t kPipeSamplerCubeFaces    = 1u << 1; // cube map faces filter by themselves, not across their edges

// --- Fixed-function state ---
// Vertex attribute locations, those of the GLSL built-ins; the texture coordinates of unit n are at kFixedTexCoord + n
constexpr uint32_t kFixedPosition = 0, kFixedNormal = 2, kFixedColor = 3, kFixedSecondary = 4, kFixedFogCoord = 5,
                   kFixedTexCoord = 8;
constexpr uint32_t kPipeFixedUnits = 8, kPipeFixedLights = 8, kPipeFixedClipPlanes = 8; // the most commands can address

// kPipeSetMatrix: kTexture0 + unit
enum class PipeMatrix : uint32_t { kModelview, kProjection, kTexture0 };

// kPipeSetLighting. Without kPipeLtEnable the colour attributes are the vertex colours. kPipeRsTwoSide lights back faces
// with the back material, kPipeRsFlatShade takes the colours of the provoking vertex.
constexpr uint32_t kPipeLtEnable        = 1u << 0;
constexpr uint32_t kPipeLtLocalViewer   = 1u << 1;
constexpr uint32_t kPipeLtSepSpecular   = 1u << 2; // specular light goes to the secondary colour
constexpr uint32_t kPipeLtNormalize     = 1u << 3; // both also for texture coordinate generation
constexpr uint32_t kPipeLtRescaleNormal = 1u << 4;
// Material members that follow the colour attribute (glColorMaterial)
constexpr uint32_t kPipeMatAmbient = 1u << 0, kPipeMatDiffuse = 1u << 1, kPipeMatSpecular = 1u << 2,
                   kPipeMatEmission = 1u << 3;
// Material values that are vertex attributes of their own (glMaterial between vertices), in place of the members and the
// colour: kPipeMatVertex << slot, slots 0 to 3 the front and 4 to 7 the back members in the order above, 8 both
// shininesses (x front, y back). Slot i is read from location kFixedMaterial[i], some also those of texture units.
constexpr uint32_t kPipeMatVertex = 1u << 8, kPipeMatSlots = 9;
constexpr uint8_t kFixedMaterial[kPipeMatSlots] = {1, 6, 7, 10, 11, 12, 13, 14, 15};

struct PipeMaterial {
    float ambient[4], diffuse[4], specular[4], emission[4];
    float shininess; // 0..128
};
static_assert(sizeof(PipeMaterial) == 68);

struct PipeLight {
    float ambient[4], diffuse[4], specular[4];
    float position[4];  // eye space, w = 0: directional
    float spot_dir[3];  // eye space
    float spot_exponent;
    float spot_cos;     // cosine of the cutoff angle, -1: not a spotlight
    float attenuation[3]; // constant, linear, quadratic
};
static_assert(sizeof(PipeLight) == 96);

// Texture combiner (GL 1.3). The other environment modes of GL are written as these: REPLACE, MODULATE and ADD directly
// with the sources the base format calls for, DECAL as kInterpolate by the texture's alpha, BLEND as kInterpolate by its
// colour between the constant and the previous colour.
enum class PipeEnvOp : uint32_t { kReplace, kModulate, kAdd, kAddSigned, kInterpolate, kSubtract, kDot3Rgb, kDot3Rgba, kBump };
enum class PipeEnvSrc : uint32_t { kTexture, kConstant, kPrimary, kPrevious, kTexture0 = 8 }; // kTexture0 + unit
enum class PipeEnvOperand : uint32_t { kColor, kOneMinusColor, kAlpha, kOneMinusAlpha };      // alpha takes the last two

constexpr uint32_t kPipeEnvEnable       = 1u << 0; // the unit samples its texture
constexpr uint32_t kPipeEnvCoordReplace = 1u << 1; // coordinates across point sprites (kPipeRsPointSprite)

struct PipeTexEnv {
    uint32_t op_rgb, op_a;             // PipeEnvOp, alpha without kDot3*
    uint32_t src_rgb[3], operand_rgb[3]; // PipeEnvSrc, PipeEnvOperand
    uint32_t src_a[3], operand_a[3];
    uint32_t shift_rgb, shift_a;       // result times 1 << shift, 0..2
    float constant[4];
};
static_assert(sizeof(PipeTexEnv) == 80);

enum class PipeTexGen : uint32_t { kOff, kEyeLinear, kObjectLinear, kSphere, kReflection, kNormal };

enum class PipeFog : uint32_t { kOff, kLinear, kExp, kExp2 };
constexpr uint32_t kPipeFragFogCoord = 1u << 0; // fog distance from the attribute instead of the eye distance
constexpr uint32_t kPipeFragColorSum = 1u << 1; // adds the secondary colour after texturing, always on with kPipeLtSepSpecular

struct PipeStencil {
    uint32_t func, fail, zfail, zpass, ref, mask, writemask;
};
static_assert(sizeof(PipeStencil) == 28);

struct PipeAttrib {
    uint32_t location, slot, fmt, offset;
};
static_assert(sizeof(PipeAttrib) == 16);

constexpr uint32_t kPipeMaxStreamBuffers = 4, kPipeMaxStreamDecls = 128;
struct PipeStreamBuffer {
    uint32_t handle, offset, size, stride; // bytes, multiples of 4; stride <= 2048
};
// Components [first, first + count) of vertex output (sem, index) go to offset in the buffer's vertex
struct PipeStreamDecl {
    uint32_t output; // gpu::shader::Sem | index << 8
    uint32_t comps;  // first | count << 8 | buffer << 16 | vertex stream << 24, one stream per buffer
    uint32_t offset;
};
static_assert(sizeof(PipeStreamBuffer) == 16 && sizeof(PipeStreamDecl) == 12);

inline constexpr uint32_t gpu_cmd_hdr(GpuCmdOp op, uint16_t words) {
    return static_cast<uint32_t>(static_cast<uint16_t>(op)) |
           (static_cast<uint32_t>(words) << 16);
}

inline constexpr GpuCmdOp gpu_cmd_op(uint32_t hdr) {
    return static_cast<GpuCmdOp>(hdr & 0xFFFFu);
}

inline constexpr uint16_t gpu_cmd_words(uint32_t hdr) {
    return static_cast<uint16_t>((hdr >> 16) & 0xFFFFu);
}

} // namespace abi
