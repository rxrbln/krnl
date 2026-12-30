// SPICE QXL KMS modesetting, ROM mode list, and 64x64 ARGB8888 cursor ring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/qemu-qxl/qxl.h"

namespace fb::qxl {

namespace {

constexpr uint32_t kCursorDim = 64u;
constexpr uint32_t kCursorDataBytes = kCursorDim * kCursorDim * 4u;
constexpr uint32_t kCursorShapeTotal = sizeof(QxlCursor) + kCursorDataBytes;

void copy_to_io(volatile void* dst, const void* src, size_t n) {
    auto* d = static_cast<volatile uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < n; ++i) d[i] = s[i];
}

uint32_t spice_surf_fmt(uint32_t depth) {
    switch (depth) {
    case 15u: return kSurfFmt16_555;
    case 16u: return kSurfFmt16_565;
    case 32u: return kSurfFmt32xRGB;
    default:  return kSurfFmtInvalid;
    }
}

void push_unique_mode(gpu::Vec<abi::DrmModeInfo>& out, uint32_t w, uint32_t h,
                      bool preferred, uint32_t cur_w, uint32_t cur_h) {
    if (!w || !h) return;
    for (uint32_t i = 0; i < out.size(); ++i)
        if (out[i].width == w && out[i].height == h) return;
    abi::DrmModeInfo dm{};
    dm.width = w;
    dm.height = h;
    dm.refresh_hz = 60u;
    dm.clock_khz = 0u;
    if (preferred) dm.flags |= abi::kDrmModeFlagPreferred;
    if (w == cur_w && h == cur_h) dm.flags |= abi::kDrmModeFlagCurrent;
    (void)out.push(dm);
}

bool emit_cursor_set(QxlDev* d) {
    if (!d->cursor_shape_valid || !d->cursor_shape_off) return false;
    const uint32_t cmd_off = qxl_pool_alloc(d, sizeof(QxlCursorCmd), 16u);
    if (!cmd_off) return false;

    QxlCursorCmd cc{};
    cc.release_info.id = d->next_release_id++;
    cc.type = kCursorSet;
    cc.u.set.position.x = static_cast<int16_t>(d->cursor_x);
    cc.u.set.position.y = static_cast<int16_t>(d->cursor_y);
    cc.u.set.visible = d->cursor_visible ? 1u : 0u;
    cc.u.set.shape = slot_phys(d->main_slot, d->cursor_shape_off);
    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + cmd_off), &cc, sizeof(cc));

    QxlCommand cmd{};
    cmd.data = slot_phys(d->main_slot, cmd_off);
    cmd.type = kCmdCursor;
    if (!qxl_cursor_ring_push(d, cmd)) return false;
    ++d->cursor_cmds;
    return true;
}

} // namespace

void qxl_hw_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    QxlDev* d = dev_of(self);
    const uint32_t modes_off = d->rom->modes_offset;
    if (modes_off && modes_off + sizeof(uint32_t) <= d->rom_size) {
        const auto* modes = reinterpret_cast<const volatile QxlModes*>(d->rom_va + modes_off);
        const uint32_t n = modes->n_modes;
        const uint64_t max_n = (d->rom_size - modes_off - sizeof(uint32_t)) / sizeof(QxlMode);
        const uint32_t count = n < max_n ? n : static_cast<uint32_t>(max_n);
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t w = modes->modes[i].x_res;
            const uint32_t h = modes->modes[i].y_res;
            const uint32_t bits = modes->modes[i].bits;
            if (bits != 32u && bits != 16u) continue;
            if (uint64_t{w} * h * (bits / 8u) > d->primary_max_bytes) continue;
            const bool pref = (w == 1024u && h == 768u);
            push_unique_mode(out, w, h, pref, self->width, self->height);
        }
    }
    if (out.size() == 0u) {
        constexpr uint32_t kFallback[][2] = {
            {1920u, 1080u}, {1600u, 1200u}, {1280u, 1024u},
            {1280u, 720u},  {1024u, 768u},  {800u, 600u}, {640u, 480u},
        };
        for (const auto& r : kFallback) {
            if (uint64_t{r[0]} * r[1] * 4u <= d->primary_max_bytes) {
                push_unique_mode(out, r[0], r[1], r[0] == 1024u && r[1] == 768u, self->width, self->height);
            }
        }
    }
}

bool qxl_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    QxlDev* d = dev_of(self);
    if (!width || !height || width > 4096u || height > 4096u) return false;
    const uint32_t sfmt = spice_surf_fmt(depth);
    if (sfmt == kSurfFmtInvalid) return false;

    const uint32_t cpp = depth_bpp(depth) / 8u;
    const uint32_t stride = width * cpp;
    if (uint64_t{stride} * height > d->primary_max_bytes) return false;

    if (d->primary_created) {
        (void)qxl_wait_cmd_ring_idle(d);
        qxl_out8(d, kIoDestroyPrimary, 0u);
        d->primary_created = false;
    }

    volatile QxlSurfaceCreate* cs = &d->ram_hdr->create_surface;
    cs->width = width;
    cs->height = height;
    cs->stride = static_cast<int32_t>(stride);
    cs->format = sfmt;
    cs->position = 0u;
    cs->mouse_mode = 1u;
    cs->flags = kSurfFlagKeepData;
    cs->type = kSurfTypePrimary;
    cs->mem = slot_phys(d->main_slot, d->primary_off);
    io_mb();
    qxl_out8(d, kIoCreatePrimary, 0u);

    d->primary_created = true;
    d->primary_stride = stride;
    d->primary_fmt = sfmt;

    self->width = width;
    self->height = height;
    self->pitch = stride;
    self->set_depth(depth);
    self->fb_bytes = static_cast<size_t>(stride) * height;

    if (d->cursor_shape_valid && d->cursor_visible) {
        (void)emit_cursor_set(d);
    }
    return true;
}

bool qxl_hw_set_scanout(FbDev* self, uint32_t vram_off, bool) {
    QxlDev* d = dev_of(self);
    if (vram_off != 0u || !d->primary_created) return false;
    qxl_update_area(d, 0, 0, static_cast<int32_t>(self->width), static_cast<int32_t>(self->height));
    return true;
}

bool qxl_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    QxlDev* d = dev_of(self);
    if (!argb64x64 || !d->cursor_shape_off) return false;

    QxlCursor cur{};
    cur.header.unique = d->cursor_unique++;
    cur.header.type = kCursorTypeAlpha;
    cur.header.width = static_cast<uint16_t>(kCursorDim);
    cur.header.height = static_cast<uint16_t>(kCursorDim);
    cur.header.hot_spot_x = static_cast<uint16_t>(hot_x < kCursorDim ? hot_x : 0u);
    cur.header.hot_spot_y = static_cast<uint16_t>(hot_y < kCursorDim ? hot_y : 0u);
    cur.data_size = kCursorDataBytes;
    cur.chunk.data_size = kCursorDataBytes;
    cur.chunk.prev_chunk = 0u;
    cur.chunk.next_chunk = 0u;

    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + d->cursor_shape_off), &cur, sizeof(cur));
    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + d->cursor_shape_off + sizeof(cur)),
               argb64x64, kCursorDataBytes);

    d->cursor_hot_x = cur.header.hot_spot_x;
    d->cursor_hot_y = cur.header.hot_spot_y;
    d->cursor_shape_valid = true;
    d->cursor_visible = true;
    return emit_cursor_set(d);
}

bool qxl_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    QxlDev* d = dev_of(self);
    if (!d->cursor_shape_off) return false;
    const bool was_visible = d->cursor_visible;
    d->cursor_x = x;
    d->cursor_y = y;
    d->cursor_visible = visible;

    if (!visible) {
        const uint32_t cmd_off = qxl_pool_alloc(d, sizeof(QxlCursorCmd), 16u);
        if (!cmd_off) return false;
        QxlCursorCmd cc{};
        cc.release_info.id = d->next_release_id++;
        cc.type = kCursorHide;
        copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + cmd_off), &cc, sizeof(cc));
        QxlCommand cmd{};
        cmd.data = slot_phys(d->main_slot, cmd_off);
        cmd.type = kCmdCursor;
        if (!qxl_cursor_ring_push(d, cmd)) return false;
        ++d->cursor_cmds;
        return true;
    }

    if (!was_visible && d->cursor_shape_valid) {
        return emit_cursor_set(d);
    }

    const uint32_t cmd_off = qxl_pool_alloc(d, sizeof(QxlCursorCmd), 16u);
    if (!cmd_off) return false;
    QxlCursorCmd cc{};
    cc.release_info.id = d->next_release_id++;
    cc.type = kCursorMove;
    cc.u.position.x = static_cast<int16_t>(x);
    cc.u.position.y = static_cast<int16_t>(y);
    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + cmd_off), &cc, sizeof(cc));

    QxlCommand cmd{};
    cmd.data = slot_phys(d->main_slot, cmd_off);
    cmd.type = kCmdCursor;
    if (!qxl_cursor_ring_push(d, cmd)) return false;
    ++d->cursor_cmds;
    return true;
}

bool qxl_init_device(QxlDev* d, uint32_t init_w, uint32_t init_h, uint32_t init_depth) {
    if (!d->ram_va || !d->rom_va || d->rom_size < sizeof(QxlRom)) return false;
    d->rom = reinterpret_cast<volatile QxlRom*>(d->rom_va);
    if (d->rom->magic != kRomMagic) return false;

    const uint32_t hdr_off = d->rom->ram_header_offset;
    if (hdr_off + sizeof(QxlRamHeader) > d->ram_size) return false;
    d->ram_hdr = reinterpret_cast<volatile QxlRamHeader*>(d->ram_va + hdr_off);

    // Reset device into clean native QXL state
    qxl_out8(d, kIoReset, 0u);
    io_mb();
    if (d->ram_hdr->magic != kRamMagic) return false;

    d->primary_off = d->rom->draw_area_offset;
    d->primary_max_bytes = d->rom->surface0_area_size;
    if (uint64_t{d->primary_off} + d->primary_max_bytes > d->ram_size) {
        if (d->primary_off >= d->ram_size) return false;
        d->primary_max_bytes = static_cast<uint32_t>(d->ram_size - d->primary_off);
    }
    if (d->primary_max_bytes < (256u << 10)) return false;

    // Set up command pool in BAR0 [pages_offset, ram_header_offset)
    uint32_t pstart = d->rom->pages_offset;
    uint32_t pend = hdr_off;
    if (pstart < d->primary_off + d->primary_max_bytes) {
        pstart = d->primary_off + d->primary_max_bytes;
    }
    pstart = (pstart + 15u) & ~15u;
    if (pend > pstart + kCursorShapeTotal + 4096u) {
        d->cursor_shape_off = (pend - kCursorShapeTotal) & ~15u;
        d->pool_start = pstart;
        d->pool_end = d->cursor_shape_off;
        d->pool_cursor = pstart;
    } else if (pend > pstart + 4096u) {
        d->cursor_shape_off = 0u;
        d->pool_start = pstart;
        d->pool_end = pend;
        d->pool_cursor = pstart;
    } else {
        return false;
    }

    qxl_setup_memslots(d);

    FbDev& b = d->base;
    b.name = "qemu-qxl";
    b.hw_present = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(d->ram_va + d->primary_off);
    b.vram_bytes = d->primary_max_bytes;
    b.depths = kDepth15 | kDepth16 | kDepth32;
    b.hw_set_mode = qxl_hw_set_mode;
    b.hw_get_modes = qxl_hw_get_modes;
    b.hw_set_scanout = qxl_hw_set_scanout;
    b.hw_cursor = d->cursor_shape_off != 0u;
    if (b.hw_cursor) {
        b.hw_cursor_set = qxl_hw_cursor_set;
        b.hw_cursor_move = qxl_hw_cursor_move;
    }

    qxl_2d_init(d);

    uint32_t w = init_w ? init_w : 1024u;
    uint32_t h = init_h ? init_h : 768u;
    uint32_t depth = (init_depth && (b.depths & depth_bit(init_depth))) ? init_depth : 32u;
    if (!qxl_hw_set_mode(&b, w, h, depth)) {
        return qxl_hw_set_mode(&b, 1024u, 768u, 32u) || qxl_hw_set_mode(&b, 640u, 480u, 32u);
    }
    return true;
}

} // namespace fb::qxl
