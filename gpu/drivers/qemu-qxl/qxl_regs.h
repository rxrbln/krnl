// SPICE QXL hardware ABI structures, BAR indices, and I/O port offsets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Reference: Linux drivers/gpu/drm/qxl/qxl_dev.h and QEMU hw/display/qxl.c.

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fb::qxl {

// Magic numbers (little-endian "QXRO" and "QXRA")
inline constexpr uint32_t kRomMagic = 0x4F525851u;
inline constexpr uint32_t kRamMagic = 0x41525851u;

// PCI BAR indices
inline constexpr uint32_t kBarRam  = 0u;
inline constexpr uint32_t kBarVram = 1u;
inline constexpr uint32_t kBarRom  = 2u;
inline constexpr uint32_t kBarIo   = 3u;

// BAR3 I/O port offsets
inline constexpr uint16_t kIoNotifyCmd               = 0u;
inline constexpr uint16_t kIoNotifyCursor            = 1u;
inline constexpr uint16_t kIoUpdateArea              = 2u;
inline constexpr uint16_t kIoUpdateIrq               = 3u;
inline constexpr uint16_t kIoNotifyOom               = 4u;
inline constexpr uint16_t kIoReset                   = 5u;
inline constexpr uint16_t kIoSetMode                 = 6u;
inline constexpr uint16_t kIoLog                     = 7u;
inline constexpr uint16_t kIoMemslotAdd              = 8u;
inline constexpr uint16_t kIoMemslotDel              = 9u;
inline constexpr uint16_t kIoDetachPrimary           = 10u;
inline constexpr uint16_t kIoAttachPrimary           = 11u;
inline constexpr uint16_t kIoCreatePrimary           = 12u;
inline constexpr uint16_t kIoDestroyPrimary          = 13u;
inline constexpr uint16_t kIoDestroySurfaceWait      = 14u;
inline constexpr uint16_t kIoDestroyAllSurfaces      = 15u;
inline constexpr uint16_t kIoUpdateAreaAsync         = 16u;
inline constexpr uint16_t kIoMemslotAddAsync         = 17u;
inline constexpr uint16_t kIoCreatePrimaryAsync      = 18u;
inline constexpr uint16_t kIoDestroyPrimaryAsync     = 19u;
inline constexpr uint16_t kIoDestroySurfaceAsync     = 20u;
inline constexpr uint16_t kIoDestroyAllSurfacesAsync = 21u;
inline constexpr uint16_t kIoFlushSurfacesAsync      = 22u;
inline constexpr uint16_t kIoFlushRelease            = 23u;
inline constexpr uint16_t kIoMonitorsConfigAsync     = 24u;

// Ring sizes
inline constexpr uint32_t kCmdRingSize     = 32u;
inline constexpr uint32_t kCursorRingSize  = 32u;
inline constexpr uint32_t kReleaseRingSize = 8u;
inline constexpr uint32_t kLogBufSize      = 4096u;

// Command types
inline constexpr uint32_t kCmdNop     = 0u;
inline constexpr uint32_t kCmdDraw    = 1u;
inline constexpr uint32_t kCmdUpdate  = 2u;
inline constexpr uint32_t kCmdCursor  = 3u;
inline constexpr uint32_t kCmdMessage = 4u;
inline constexpr uint32_t kCmdSurface = 5u;

// Drawable types
inline constexpr uint8_t kDrawNop         = 0u;
inline constexpr uint8_t kDrawFill        = 1u;
inline constexpr uint8_t kDrawOpaque      = 2u;
inline constexpr uint8_t kDrawCopy        = 3u;
inline constexpr uint8_t kCopyBits        = 4u;
inline constexpr uint8_t kDrawBlend       = 5u;
inline constexpr uint8_t kDrawBlackness   = 6u;
inline constexpr uint8_t kDrawWhiteness   = 7u;
inline constexpr uint8_t kDrawInvers      = 8u;
inline constexpr uint8_t kDrawRop3        = 9u;
inline constexpr uint8_t kDrawStroke      = 10u;
inline constexpr uint8_t kDrawText        = 11u;
inline constexpr uint8_t kDrawTransparent = 12u;
inline constexpr uint8_t kDrawAlphaBlend  = 13u;
inline constexpr uint8_t kDrawComposite   = 14u;

// Effect types
inline constexpr uint8_t kEffectBlend  = 0u;
inline constexpr uint8_t kEffectOpaque = 1u;

// SPICE surface formats
inline constexpr uint32_t kSurfFmtInvalid = 0u;
inline constexpr uint32_t kSurfFmt8A      = 8u;
inline constexpr uint32_t kSurfFmt16_555  = 16u;
inline constexpr uint32_t kSurfFmt32xRGB  = 32u;
inline constexpr uint32_t kSurfFmt16_565  = 80u;
inline constexpr uint32_t kSurfFmt32ARGB  = 96u;

inline constexpr uint32_t kSurfTypePrimary  = 0u;
inline constexpr uint32_t kSurfFlagKeepData = 1u << 0;

// SPICE bitmap formats & flags
inline constexpr uint8_t kBitmapFmtInvalid = 0u;
inline constexpr uint8_t kBitmapFmt8Bit    = 5u;
inline constexpr uint8_t kBitmapFmt16Bit   = 6u;
inline constexpr uint8_t kBitmapFmt24Bit   = 7u;
inline constexpr uint8_t kBitmapFmt32Bit   = 8u;
inline constexpr uint8_t kBitmapFmtRgba    = 9u;

inline constexpr uint8_t kBitmapFlagDirect  = 1u << 0;
inline constexpr uint8_t kBitmapFlagTopDown = 1u << 2;

// SPICE image types
inline constexpr uint8_t kImageTypeBitmap  = 0u;
inline constexpr uint8_t kImageTypeSurface = 104u;

// SPICE clip / brush / ROP / cursor
inline constexpr uint32_t kClipTypeNone   = 0u;
inline constexpr uint32_t kClipTypeRects  = 1u;

inline constexpr uint32_t kBrushTypeNone  = 0u;
inline constexpr uint32_t kBrushTypeSolid = 1u;

inline constexpr uint16_t kRopdOpPut      = 1u << 3;

inline constexpr uint16_t kCursorTypeAlpha = 0u;
inline constexpr uint8_t  kCursorSet       = 0u;
inline constexpr uint8_t  kCursorMove      = 1u;
inline constexpr uint8_t  kCursorHide      = 2u;

inline constexpr uint32_t kCursorDeviceDataSize = 128u;
inline constexpr uint32_t kImageGroupDriverDontCache = 3u;

using QxlPhysical = uint64_t;

#pragma pack(push, 1)

struct QxlPoint {
    int32_t x;
    int32_t y;
};

struct QxlPoint16 {
    int16_t x;
    int16_t y;
};

struct QxlRect {
    int32_t top;
    int32_t left;
    int32_t bottom;
    int32_t right;
};

struct QxlURect {
    uint32_t top;
    uint32_t left;
    uint32_t bottom;
    uint32_t right;
};

struct QxlRom {
    uint32_t magic;
    uint32_t id;
    uint32_t update_id;
    uint32_t compression_level;
    uint32_t log_level;
    uint32_t mode;
    uint32_t modes_offset;
    uint32_t num_io_pages;
    uint32_t pages_offset;
    uint32_t draw_area_offset;
    uint32_t surface0_area_size;
    uint32_t ram_header_offset;
    uint32_t mm_clock;
    // qxl-2
    uint32_t n_surfaces;
    uint64_t flags;
    uint8_t  slots_start;
    uint8_t  slots_end;
    uint8_t  slot_gen_bits;
    uint8_t  slot_id_bits;
    uint8_t  slot_generation;
    // qxl-4
    uint8_t  client_present;
    uint8_t  client_capabilities[58];
    uint32_t client_monitors_config_crc;
    struct {
        uint16_t count;
        uint16_t padding;
        QxlURect heads[64];
    } client_monitors_config;
};

struct QxlMode {
    uint32_t id;
    uint32_t x_res;
    uint32_t y_res;
    uint32_t bits;
    uint32_t stride;
    uint32_t x_mili;
    uint32_t y_mili;
    uint32_t orientation;
};

struct QxlModes {
    uint32_t n_modes;
    QxlMode modes[1];
};

struct QxlCommand {
    QxlPhysical data;
    uint32_t type;
    uint32_t padding;
};

struct QxlMemSlot {
    uint64_t mem_start;
    uint64_t mem_end;
};

struct QxlSurfaceCreate {
    uint32_t width;
    uint32_t height;
    int32_t  stride;
    uint32_t format;
    uint32_t position;
    uint32_t mouse_mode;
    uint32_t flags;
    uint32_t type;
    QxlPhysical mem;
};

struct QxlRingHeader {
    uint32_t num_items;
    uint32_t prod;
    uint32_t notify_on_prod;
    uint32_t cons;
    uint32_t notify_on_cons;
};

struct QxlRamHeader {
    uint32_t magic;
    uint32_t int_pending;
    uint32_t int_mask;
    uint8_t  log_buf[kLogBufSize];
    QxlRingHeader cmd_ring_hdr;
    QxlCommand    cmd_ring[kCmdRingSize];
    QxlRingHeader cursor_ring_hdr;
    QxlCommand    cursor_ring[kCursorRingSize];
    QxlRingHeader release_ring_hdr;
    uint64_t      release_ring[kReleaseRingSize];
    QxlRect       update_area;
    // qxl-2
    uint32_t      update_surface;
    QxlMemSlot    mem_slot;
    QxlSurfaceCreate create_surface;
    uint64_t      flags;
    // qxl-4
    QxlPhysical   monitors_config;
    uint8_t       guest_capabilities[64];
};

union QxlReleaseInfo {
    uint64_t id;
    uint64_t next;
};

struct QxlClip {
    uint32_t type;
    QxlPhysical data;
};

struct QxlPattern {
    QxlPhysical pat;
    QxlPoint pos;
};

struct QxlBrush {
    uint32_t type;
    union {
        uint32_t color;
        QxlPattern pattern;
    } u;
};

struct QxlQMask {
    uint8_t flags;
    QxlPoint pos;
    QxlPhysical bitmap;
};

struct QxlFill {
    QxlBrush brush;
    uint16_t rop_descriptor;
    QxlQMask mask;
};

struct QxlCopy {
    QxlPhysical src_bitmap;
    QxlRect     src_area;
    uint16_t    rop_descriptor;
    uint8_t     scale_mode;
    QxlQMask    mask;
};

struct QxlCopyBits {
    QxlPoint src_pos;
};

struct QxlDrawable {
    QxlReleaseInfo release_info;
    uint32_t surface_id;
    uint8_t  effect;
    uint8_t  type;
    uint8_t  self_bitmap;
    QxlRect  self_bitmap_area;
    QxlRect  bbox;
    QxlClip  clip;
    uint32_t mm_time;
    int32_t  surfaces_dest[3];
    QxlRect  surfaces_rects[3];
    union {
        QxlFill     fill;
        QxlCopy     copy;
        QxlCopyBits copy_bits;
        uint8_t     pad[64];
    } u;
};

struct QxlImageDescriptor {
    uint64_t id;
    uint8_t  type;
    uint8_t  flags;
    uint32_t width;
    uint32_t height;
};

struct QxlBitmap {
    uint8_t     format;
    uint8_t     flags;
    uint32_t    x;
    uint32_t    y;
    uint32_t    stride;
    QxlPhysical palette;
    QxlPhysical data;
};

struct QxlSurfaceId {
    uint32_t surface_id;
};

struct QxlImage {
    QxlImageDescriptor descriptor;
    union {
        QxlBitmap    bitmap;
        QxlSurfaceId surface_image;
    } u;
};

struct QxlDataChunk {
    uint32_t    data_size;
    QxlPhysical prev_chunk;
    QxlPhysical next_chunk;
};

struct QxlCursorHeader {
    uint64_t unique;
    uint16_t type;
    uint16_t width;
    uint16_t height;
    uint16_t hot_spot_x;
    uint16_t hot_spot_y;
};

struct QxlCursor {
    QxlCursorHeader header;
    uint32_t        data_size;
    QxlDataChunk    chunk;
};

struct QxlCursorCmd {
    QxlReleaseInfo release_info;
    uint8_t type;
    union {
        struct {
            QxlPoint16  position;
            uint8_t     visible;
            QxlPhysical shape;
        } set;
        struct {
            uint16_t length;
            uint16_t frequency;
        } trail;
        QxlPoint16 position;
    } u;
    uint8_t device_data[kCursorDeviceDataSize];
};

#pragma pack(pop)

static_assert(sizeof(QxlCommand) == 16u);
static_assert(sizeof(QxlRingHeader) == 20u);
static_assert(sizeof(QxlSurfaceCreate) == 40u);
static_assert(sizeof(QxlCursorHeader) == 18u);
static_assert(sizeof(QxlDataChunk) == 20u);

} // namespace fb::qxl
