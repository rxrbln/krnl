// SPICE QXL memslots, command/cursor/release rings, and 2D draw ring acceleration
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/qemu-qxl/qxl.h"

namespace fb::qxl {

namespace {

void copy_to_io(volatile void* dst, const void* src, size_t n) {
    auto* d = static_cast<volatile uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < n; ++i) d[i] = s[i];
}

uint8_t bitmap_fmt_for_depth(uint32_t depth, uint32_t cpp) {
    if (cpp == 4u) return kBitmapFmt32Bit;
    if (cpp == 2u) return depth == 15u ? kBitmapFmt16Bit : kBitmapFmt16Bit;
    if (cpp == 1u) return kBitmapFmt8Bit;
    return kBitmapFmtInvalid;
}

uint32_t screen_cpp(const FbDev* self) { return depth_bpp(self->depth()) / 8u; }

bool push_ring(QxlDev* d, volatile QxlRingHeader* hdr, volatile QxlCommand* ring,
               uint32_t ring_size, uint16_t notify_port, const QxlCommand& cmd) {
    // Wait for a free slot in the ring
    for (uint32_t tries = 0; tries < 0x100000u; ++tries) {
        const uint32_t prod = hdr->prod;
        const uint32_t cons = hdr->cons;
        if (prod - cons < hdr->num_items) {
            const uint32_t idx = prod & (ring_size - 1u);
            copy_to_io(&ring[idx], &cmd, sizeof(cmd));
            io_mb();
            hdr->prod = prod + 1u;
            io_mb();
            if (hdr->prod >= hdr->notify_on_prod) {
                qxl_out8(d, notify_port, 0u);
            }
            return true;
        }
        hdr->notify_on_cons = cons + 1u;
        qxl_out8(d, notify_port, 0u);
    }
    return false;
}

bool qxl_fill_primary(QxlDev* d, uint32_t dst_off, uint32_t dst_pitch,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t cpp, uint32_t pixel) {
    if (!d->primary_created || !w || !h) return false;
    if (dst_off != 0u || dst_pitch != d->primary_stride || cpp != screen_cpp(&d->base))
        return false;
    if (x + w > d->base.width || y + h > d->base.height) return false;

    const uint32_t off = qxl_pool_alloc(d, sizeof(QxlDrawable), 16u);
    if (!off) return false;

    QxlDrawable dr{};
    dr.release_info.id = d->next_release_id++;
    dr.surface_id = 0u;
    dr.effect = kEffectOpaque;
    dr.type = kDrawFill;
    dr.self_bitmap = 0u;
    dr.bbox.left = static_cast<int32_t>(x);
    dr.bbox.top = static_cast<int32_t>(y);
    dr.bbox.right = static_cast<int32_t>(x + w);
    dr.bbox.bottom = static_cast<int32_t>(y + h);
    dr.clip.type = kClipTypeNone;
    dr.clip.data = 0u;
    dr.mm_time = d->rom->mm_clock;
    dr.surfaces_dest[0] = -1;
    dr.surfaces_dest[1] = -1;
    dr.surfaces_dest[2] = -1;
    dr.u.fill.brush.type = kBrushTypeSolid;
    dr.u.fill.brush.u.color = pixel;
    dr.u.fill.rop_descriptor = kRopdOpPut;
    dr.u.fill.mask.flags = 0u;
    dr.u.fill.mask.bitmap = 0u;

    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + off), &dr, sizeof(dr));

    QxlCommand cmd{};
    cmd.data = slot_phys(d->main_slot, off);
    cmd.type = kCmdDraw;
    if (!qxl_cmd_ring_push(d, cmd)) return false;

    qxl_update_area(d, dr.bbox.left, dr.bbox.top, dr.bbox.right, dr.bbox.bottom);
    ++d->fills;
    return true;
}

bool qxl_copy_primary(QxlDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t dx, uint32_t dy,
                      uint32_t src_off, uint32_t src_pitch, uint32_t sx, uint32_t sy,
                      uint32_t w, uint32_t h, uint32_t cpp) {
    if (!d->primary_created || !w || !h) return false;
    if (dst_off != 0u || dst_pitch != d->primary_stride || cpp != screen_cpp(&d->base))
        return false;
    if (dx + w > d->base.width || dy + h > d->base.height) return false;

    const bool src_is_primary = (src_off == 0u && src_pitch == d->primary_stride &&
                                 sx + w <= d->base.width && sy + h <= d->base.height);
    if (!src_is_primary) {
        // Offscreen source inside surface0 RAM region (non-overlapping with primary active frame)
        if (!src_pitch || (sx + w) * cpp > src_pitch) return false;
        const uint64_t src_start = uint64_t{d->primary_off} + src_off + uint64_t{sy} * src_pitch + uint64_t{sx} * cpp;
        const uint64_t src_end = uint64_t{d->primary_off} + src_off + uint64_t{sy + h - 1u} * src_pitch + uint64_t{sx + w} * cpp;
        if (src_end > uint64_t{d->primary_off} + d->primary_max_bytes) return false;
        const uint64_t dst_start = uint64_t{d->primary_off} + uint64_t{dy} * dst_pitch + uint64_t{dx} * cpp;
        const uint64_t dst_end = uint64_t{d->primary_off} + uint64_t{dy + h - 1u} * dst_pitch + uint64_t{dx + w} * cpp;
        if (src_start < dst_end && dst_start < src_end) return false;
    }

    const uint32_t img_off = qxl_pool_alloc(d, sizeof(QxlImage), 16u);
    const uint32_t dr_off = qxl_pool_alloc(d, sizeof(QxlDrawable), 16u);
    if (!img_off || !dr_off) return false;

    QxlImage img{};
    img.descriptor.id = (d->next_image_id++ << 32) | kImageGroupDriverDontCache;
    img.descriptor.flags = 0u;
    if (src_is_primary) {
        img.descriptor.type = kImageTypeSurface;
        img.descriptor.width = d->base.width;
        img.descriptor.height = d->base.height;
        img.u.surface_image.surface_id = 0u;
    } else {
        const uint8_t bfmt = bitmap_fmt_for_depth(d->base.depth(), cpp);
        if (bfmt == kBitmapFmtInvalid) return false;
        img.descriptor.type = kImageTypeBitmap;
        img.descriptor.width = w;
        img.descriptor.height = h;
        img.u.bitmap.format = bfmt;
        img.u.bitmap.flags = kBitmapFlagDirect | kBitmapFlagTopDown;
        img.u.bitmap.x = w;
        img.u.bitmap.y = h;
        img.u.bitmap.stride = src_pitch;
        img.u.bitmap.palette = 0u;
        const uint64_t src_ram_off = uint64_t{d->primary_off} + src_off + uint64_t{sy} * src_pitch + uint64_t{sx} * cpp;
        img.u.bitmap.data = slot_phys(d->main_slot, src_ram_off);
    }

    QxlDrawable dr{};
    dr.release_info.id = d->next_release_id++;
    dr.surface_id = 0u;
    dr.effect = kEffectOpaque;
    dr.type = kDrawCopy;
    dr.self_bitmap = 0u;
    dr.bbox.left = static_cast<int32_t>(dx);
    dr.bbox.top = static_cast<int32_t>(dy);
    dr.bbox.right = static_cast<int32_t>(dx + w);
    dr.bbox.bottom = static_cast<int32_t>(dy + h);
    dr.clip.type = kClipTypeNone;
    dr.clip.data = 0u;
    dr.mm_time = d->rom->mm_clock;
    dr.surfaces_dest[0] = src_is_primary ? 0 : -1;
    dr.surfaces_dest[1] = -1;
    dr.surfaces_dest[2] = -1;
    if (src_is_primary) {
        dr.surfaces_rects[0].left = static_cast<int32_t>(sx);
        dr.surfaces_rects[0].top = static_cast<int32_t>(sy);
        dr.surfaces_rects[0].right = static_cast<int32_t>(sx + w);
        dr.surfaces_rects[0].bottom = static_cast<int32_t>(sy + h);
    }
    dr.u.copy.src_bitmap = slot_phys(d->main_slot, img_off);
    dr.u.copy.src_area.left = src_is_primary ? static_cast<int32_t>(sx) : 0;
    dr.u.copy.src_area.top = src_is_primary ? static_cast<int32_t>(sy) : 0;
    dr.u.copy.src_area.right = src_is_primary ? static_cast<int32_t>(sx + w) : static_cast<int32_t>(w);
    dr.u.copy.src_area.bottom = src_is_primary ? static_cast<int32_t>(sy + h) : static_cast<int32_t>(h);
    dr.u.copy.rop_descriptor = kRopdOpPut;
    dr.u.copy.scale_mode = 0u;
    dr.u.copy.mask.flags = 0u;
    dr.u.copy.mask.bitmap = 0u;

    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + img_off), &img, sizeof(img));
    copy_to_io(reinterpret_cast<volatile void*>(d->ram_va + dr_off), &dr, sizeof(dr));

    QxlCommand cmd{};
    cmd.data = slot_phys(d->main_slot, dr_off);
    cmd.type = kCmdDraw;
    if (!qxl_cmd_ring_push(d, cmd)) return false;

    qxl_update_area(d, dr.bbox.left, dr.bbox.top, dr.bbox.right, dr.bbox.bottom);
    ++d->copies;
    return true;
}

bool hw_fill_rect(FbDev* self, uint32_t dst_off, uint32_t pitch_px,
                  uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    const uint32_t cpp = screen_cpp(self);
    return qxl_fill_primary(dev_of(self), dst_off, pitch_px * cpp, x, y, w, h, cpp, rgb);
}

bool hw_blit_2d(FbDev* self, uint32_t dst_off, uint32_t src_off, uint32_t pitch_px,
                uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const uint32_t cpp = screen_cpp(self);
    return qxl_copy_primary(dev_of(self), dst_off, pitch_px * cpp, dx, dy,
                            src_off, pitch_px * cpp, sx, sy, w, h, cpp);
}

bool hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    if (dst.off > UINT32_MAX) return false;
    return qxl_fill_primary(dev_of(self), static_cast<uint32_t>(dst.off), dst.pitch,
                            dst.x, dst.y, w, h, bytes, pixel);
}

bool hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    if (dst.off > UINT32_MAX || src.off > UINT32_MAX) return false;
    return qxl_copy_primary(dev_of(self), static_cast<uint32_t>(dst.off), dst.pitch, dst.x, dst.y,
                            static_cast<uint32_t>(src.off), src.pitch, src.x, src.y, w, h, bytes);
}

} // namespace

void qxl_setup_memslots(QxlDev* d) {
    auto add_slot = [&](QxlSlot& slot, uint8_t index, uint64_t phys_start, uint64_t size) {
        slot.id = static_cast<uint8_t>(d->rom->slots_start + index);
        slot.phys_start = phys_start;
        slot.size = size;
        d->ram_hdr->mem_slot.mem_start = phys_start;
        d->ram_hdr->mem_slot.mem_end = phys_start + size;
        qxl_out8(d, kIoMemslotAdd, slot.id);
        slot.gen = d->rom->slot_generation;
        const uint32_t gen_bits = d->rom->slot_gen_bits;
        const uint32_t id_bits = d->rom->slot_id_bits;
        uint64_t hb = (uint64_t{slot.id} << gen_bits) | slot.gen;
        const uint32_t shift = (gen_bits + id_bits) < 64u ? (64u - (gen_bits + id_bits)) : 0u;
        slot.high_bits = hb << shift;
    };

    add_slot(d->main_slot, 0u, d->ram_phys, d->ram_size);
    if (d->vram_size) {
        add_slot(d->vram_slot, 1u, d->vram_phys, d->vram_size);
    }
}

void qxl_drain_releases(QxlDev* d) {
    volatile QxlRingHeader* hdr = &d->ram_hdr->release_ring_hdr;
    while (hdr->cons != hdr->prod) {
        hdr->cons = hdr->cons + 1u;
    }
}

uint32_t qxl_pool_alloc(QxlDev* d, uint32_t bytes, uint32_t align) {
    if (!bytes || d->pool_end <= d->pool_start) return 0u;
    const uint32_t mask = align - 1u;
    const uint32_t aligned = (d->pool_cursor + mask) & ~mask;
    if (aligned + bytes <= d->pool_end) {
        d->pool_cursor = aligned + bytes;
        return aligned;
    }
    // Wrap around: wait for pending commands to complete and drain releases first
    (void)qxl_wait_cmd_ring_idle(d);
    qxl_drain_releases(d);
    const uint32_t start_aligned = (d->pool_start + mask) & ~mask;
    if (start_aligned + bytes > d->pool_end) return 0u;
    d->pool_cursor = start_aligned + bytes;
    return start_aligned;
}

bool qxl_cmd_ring_push(QxlDev* d, const QxlCommand& cmd) {
    return push_ring(d, &d->ram_hdr->cmd_ring_hdr, d->ram_hdr->cmd_ring,
                     kCmdRingSize, kIoNotifyCmd, cmd);
}

bool qxl_cursor_ring_push(QxlDev* d, const QxlCommand& cmd) {
    return push_ring(d, &d->ram_hdr->cursor_ring_hdr, d->ram_hdr->cursor_ring,
                     kCursorRingSize, kIoNotifyCursor, cmd);
}

void qxl_update_area(QxlDev* d, int32_t left, int32_t top, int32_t right, int32_t bottom) {
    if (!d->primary_created || left >= right || top >= bottom) return;
    d->ram_hdr->update_area.left = left;
    d->ram_hdr->update_area.top = top;
    d->ram_hdr->update_area.right = right;
    d->ram_hdr->update_area.bottom = bottom;
    d->ram_hdr->update_surface = 0u;
    qxl_out8(d, kIoUpdateArea, 0u);
    d->dirty = false;
    ++d->updates;
}

bool qxl_wait_cmd_ring_idle(QxlDev* d) {
    volatile QxlRingHeader* hdr = &d->ram_hdr->cmd_ring_hdr;
    for (uint32_t i = 0; i < 0x100000u; ++i) {
        if (hdr->prod == hdr->cons) return true;
        qxl_out8(d, kIoNotifyCmd, 0u);
    }
    return hdr->prod == hdr->cons;
}

void qxl_hw_wait_idle(FbDev* self) {
    QxlDev* d = dev_of(self);
    (void)qxl_wait_cmd_ring_idle(d);
    qxl_drain_releases(d);
}

void qxl_hw_flush(FbDev* self) {
    QxlDev* d = dev_of(self);
    (void)qxl_wait_cmd_ring_idle(d);
    if (d->primary_created && self->width && self->height) {
        qxl_update_area(d, 0, 0, static_cast<int32_t>(self->width), static_cast<int32_t>(self->height));
    }
    qxl_drain_releases(d);
}

void qxl_2d_init(QxlDev* d) {
    FbDev& b = d->base;
    b.hw_2d_accel = true;
    b.hw_fill_rect = hw_fill_rect;
    b.hw_blit_2d = hw_blit_2d;
    b.hw_fill_area = hw_fill_area;
    b.hw_copy_area = hw_copy_area;
    b.hw_wait_idle = qxl_hw_wait_idle;
    b.hw_flush = qxl_hw_flush;
}

} // namespace fb::qxl
