// QEMU / SPICE QXL hardware device, memslot, ring, 2D renderer, and cursor emulator
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/qemu-qxl/qxl_regs.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace qxl_emu {

using namespace fb::qxl;

struct EmuSlot {
    bool active = false;
    uint64_t phys_start = 0;
    uint64_t phys_end = 0;
    uint8_t* host_ptr = nullptr;
};

struct QxlEmu {
    std::vector<uint8_t> ram;   // BAR0
    std::vector<uint8_t> vram;  // BAR1
    std::vector<uint8_t> rom;   // BAR2
    uint16_t io_base = 0xC000u;
    uint64_t ram_phys = 0xE0000000ull;
    uint64_t vram_phys = 0xE8000000ull;

    EmuSlot slots[16]{};

    // Primary surface state
    bool primary_active = false;
    uint32_t prim_w = 0, prim_h = 0, prim_fmt = 0;
    int32_t prim_stride = 0;
    uint8_t* prim_ptr = nullptr;

    // Cursor state
    bool cursor_visible = false;
    int16_t cursor_x = 0, cursor_y = 0;
    uint16_t cursor_w = 0, cursor_h = 0, cursor_hot_x = 0, cursor_hot_y = 0;
    uint16_t cursor_type = 0;
    std::vector<uint32_t> cursor_pixels;

    // Counters for assertions
    uint32_t resets = 0;
    uint32_t memslot_adds = 0;
    uint32_t primary_creates = 0;
    uint32_t primary_destroys = 0;
    uint32_t draw_fills = 0;
    uint32_t draw_copies_surf = 0;
    uint32_t draw_copies_bmp = 0;
    uint32_t update_areas = 0;
    uint32_t cursor_sets = 0;
    uint32_t cursor_moves = 0;
    uint32_t cursor_hides = 0;
    QxlRect last_update{};

    QxlEmu()
        : ram(8u << 20, 0u), vram(4u << 20, 0u), rom(8192u, 0u) {
        init_rom_and_ram();
    }

    QxlRom* rom_ptr() { return reinterpret_cast<QxlRom*>(rom.data()); }
    QxlRamHeader* hdr_ptr() { return reinterpret_cast<QxlRamHeader*>(ram.data() + rom_ptr()->ram_header_offset); }

    void init_rom_and_ram() {
        QxlRom* r = rom_ptr();
        memset(r, 0, sizeof(*r));
        r->magic = kRomMagic;
        r->id = 0;
        r->update_id = 0;
        r->draw_area_offset = 0u;
        r->surface0_area_size = 4u << 20;
        r->pages_offset = 4u << 20;
        r->num_io_pages = 512u; // 2 MiB command pool
        r->ram_header_offset = (7u << 20);
        r->n_surfaces = 1024u;
        r->slots_start = 1u;
        r->slots_end = 8u;
        r->slot_gen_bits = 8u;
        r->slot_id_bits = 8u;
        r->slot_generation = 1u;

        // Populate QXL ROM modes table
        const uint32_t modes_off = 2048u;
        r->modes_offset = modes_off;
        struct ModeDef { uint32_t w, h, bits; };
        constexpr ModeDef kModes[] = {
            {640u, 480u, 32u}, {800u, 600u, 32u}, {1024u, 768u, 32u},
            {1280u, 720u, 32u}, {1280u, 1024u, 16u}, {1024u, 768u, 16u},
        };
        auto* m = reinterpret_cast<QxlModes*>(rom.data() + modes_off);
        m->n_modes = static_cast<uint32_t>(sizeof(kModes) / sizeof(kModes[0]));
        for (uint32_t i = 0; i < m->n_modes; ++i) {
            m->modes[i].id = i;
            m->modes[i].x_res = kModes[i].w;
            m->modes[i].y_res = kModes[i].h;
            m->modes[i].bits = kModes[i].bits;
            m->modes[i].stride = kModes[i].w * (kModes[i].bits / 8u);
        }

        reset_ram_header();
    }

    void reset_ram_header() {
        QxlRamHeader* h = hdr_ptr();
        memset(h, 0, sizeof(*h));
        h->magic = kRamMagic;
        h->cmd_ring_hdr.num_items = kCmdRingSize;
        h->cmd_ring_hdr.notify_on_prod = 1u;
        h->cursor_ring_hdr.num_items = kCursorRingSize;
        h->cursor_ring_hdr.notify_on_prod = 1u;
        h->release_ring_hdr.num_items = kReleaseRingSize;
        h->release_ring_hdr.notify_on_prod = 1u;
        primary_active = false;
        for (auto& s : slots) s = EmuSlot{};
    }

    uint8_t* resolve(QxlPhysical addr, size_t len) {
        const QxlRom* r = rom_ptr();
        const uint32_t id_shift = 64u - r->slot_id_bits;
        const uint32_t gen_shift = 64u - r->slot_id_bits - r->slot_gen_bits;
        const uint8_t slot_id = static_cast<uint8_t>(addr >> id_shift);
        const uint8_t gen = static_cast<uint8_t>((addr >> gen_shift) & ((1u << r->slot_gen_bits) - 1u));
        const uint64_t off = addr & ((1ull << gen_shift) - 1ull);
        if (slot_id >= 16u || !slots[slot_id].active || gen != r->slot_generation) return nullptr;
        const uint64_t size = slots[slot_id].phys_end - slots[slot_id].phys_start;
        if (off + len > size) return nullptr;
        return slots[slot_id].host_ptr + off;
    }

    uint32_t prim_cpp() const {
        if (prim_fmt == kSurfFmt32xRGB || prim_fmt == kSurfFmt32ARGB) return 4u;
        if (prim_fmt == kSurfFmt16_565 || prim_fmt == kSurfFmt16_555) return 2u;
        return 1u;
    }

    void push_release(uint64_t id) {
        QxlRamHeader* h = hdr_ptr();
        if (h->release_ring_hdr.prod - h->release_ring_hdr.cons < kReleaseRingSize) {
            const uint32_t idx = h->release_ring_hdr.prod & (kReleaseRingSize - 1u);
            h->release_ring[idx] = id;
            ++h->release_ring_hdr.prod;
        }
    }

    void exec_draw(QxlPhysical phys) {
        auto* dr = reinterpret_cast<QxlDrawable*>(resolve(phys, sizeof(QxlDrawable)));
        if (!dr || !primary_active || dr->surface_id != 0u) return;
        const uint32_t cpp = prim_cpp();
        const uint32_t stride = static_cast<uint32_t>(prim_stride);

        const int32_t l = dr->bbox.left < 0 ? 0 : dr->bbox.left;
        const int32_t t = dr->bbox.top < 0 ? 0 : dr->bbox.top;
        const int32_t r = dr->bbox.right > static_cast<int32_t>(prim_w) ? static_cast<int32_t>(prim_w) : dr->bbox.right;
        const int32_t b = dr->bbox.bottom > static_cast<int32_t>(prim_h) ? static_cast<int32_t>(prim_h) : dr->bbox.bottom;
        if (l >= r || t >= b) { push_release(dr->release_info.id); return; }

        if (dr->type == kDrawFill && dr->u.fill.brush.type == kBrushTypeSolid && dr->u.fill.rop_descriptor == kRopdOpPut) {
            const uint32_t col = dr->u.fill.brush.u.color;
            for (int32_t y = t; y < b; ++y) {
                for (int32_t x = l; x < r; ++x) {
                    uint8_t* dst = prim_ptr + static_cast<uint32_t>(y) * stride + static_cast<uint32_t>(x) * cpp;
                    for (uint32_t c = 0; c < cpp; ++c)
                        dst[c] = static_cast<uint8_t>((col >> (c * 8u)) & 0xFFu);
                }
            }
            ++draw_fills;
        } else if (dr->type == kDrawCopy && dr->u.copy.rop_descriptor == kRopdOpPut) {
            auto* img = reinterpret_cast<QxlImage*>(resolve(dr->u.copy.src_bitmap, sizeof(QxlImage)));
            if (img && img->descriptor.type == kImageTypeSurface && img->u.surface_image.surface_id == 0u) {
                const uint32_t w = static_cast<uint32_t>(r - l);
                const uint32_t h = static_cast<uint32_t>(b - t);
                const int32_t sl = dr->u.copy.src_area.left;
                const int32_t st = dr->u.copy.src_area.top;
                // Stage copy to handle arbitrary overlap safely
                std::vector<uint8_t> tmp(w * h * cpp);
                for (uint32_t j = 0; j < h; ++j) {
                    memcpy(tmp.data() + j * w * cpp,
                           prim_ptr + static_cast<uint32_t>(st + static_cast<int32_t>(j)) * stride +
                               static_cast<uint32_t>(sl) * cpp,
                           w * cpp);
                }
                for (uint32_t j = 0; j < h; ++j) {
                    memcpy(prim_ptr + static_cast<uint32_t>(t + static_cast<int32_t>(j)) * stride +
                               static_cast<uint32_t>(l) * cpp,
                           tmp.data() + j * w * cpp,
                           w * cpp);
                }
                ++draw_copies_surf;
            } else if (img && img->descriptor.type == kImageTypeBitmap) {
                const uint32_t w = static_cast<uint32_t>(r - l);
                const uint32_t h = static_cast<uint32_t>(b - t);
                const uint32_t sstride = img->u.bitmap.stride;
                uint8_t* sdata = resolve(img->u.bitmap.data, size_t{h - 1u} * sstride + size_t{w} * cpp);
                if (sdata) {
                    for (uint32_t j = 0; j < h; ++j) {
                        memcpy(prim_ptr + static_cast<uint32_t>(t + static_cast<int32_t>(j)) * stride +
                                   static_cast<uint32_t>(l) * cpp,
                               sdata + j * sstride,
                               w * cpp);
                    }
                    ++draw_copies_bmp;
                }
            }
        }
        push_release(dr->release_info.id);
    }

    void exec_cursor(QxlPhysical phys) {
        auto* cc = reinterpret_cast<QxlCursorCmd*>(resolve(phys, sizeof(QxlCursorCmd)));
        if (!cc) return;
        switch (cc->type) {
        case kCursorSet: {
            cursor_x = cc->u.set.position.x;
            cursor_y = cc->u.set.position.y;
            cursor_visible = cc->u.set.visible != 0u;
            auto* shape = reinterpret_cast<QxlCursor*>(resolve(cc->u.set.shape, sizeof(QxlCursor)));
            if (shape) {
                cursor_type = shape->header.type;
                cursor_w = shape->header.width;
                cursor_h = shape->header.height;
                cursor_hot_x = shape->header.hot_spot_x;
                cursor_hot_y = shape->header.hot_spot_y;
                const uint32_t nbytes = shape->data_size;
                uint8_t* px = resolve(cc->u.set.shape + sizeof(QxlCursor), nbytes);
                if (px && nbytes == uint32_t{cursor_w} * cursor_h * 4u) {
                    cursor_pixels.resize(uint32_t{cursor_w} * cursor_h);
                    memcpy(cursor_pixels.data(), px, nbytes);
                }
            }
            ++cursor_sets;
            break;
        }
        case kCursorMove:
            cursor_x = cc->u.position.x;
            cursor_y = cc->u.position.y;
            ++cursor_moves;
            break;
        case kCursorHide:
            cursor_visible = false;
            ++cursor_hides;
            break;
        default: break;
        }
        push_release(cc->release_info.id);
    }

    void drain_cmd_ring() {
        QxlRamHeader* h = hdr_ptr();
        while (h->cmd_ring_hdr.cons != h->cmd_ring_hdr.prod) {
            const uint32_t idx = h->cmd_ring_hdr.cons & (kCmdRingSize - 1u);
            const QxlCommand cmd = h->cmd_ring[idx];
            ++h->cmd_ring_hdr.cons;
            if (cmd.type == kCmdDraw) exec_draw(cmd.data);
        }
        h->cmd_ring_hdr.notify_on_prod = h->cmd_ring_hdr.prod + 1u;
    }

    void drain_cursor_ring() {
        QxlRamHeader* h = hdr_ptr();
        while (h->cursor_ring_hdr.cons != h->cursor_ring_hdr.prod) {
            const uint32_t idx = h->cursor_ring_hdr.cons & (kCursorRingSize - 1u);
            const QxlCommand cmd = h->cursor_ring[idx];
            ++h->cursor_ring_hdr.cons;
            if (cmd.type == kCmdCursor) exec_cursor(cmd.data);
        }
        h->cursor_ring_hdr.notify_on_prod = h->cursor_ring_hdr.prod + 1u;
    }

    void out8(uint16_t port, uint8_t val) {
        if (port < io_base) return;
        const uint16_t reg = static_cast<uint16_t>(port - io_base);
        QxlRamHeader* h = hdr_ptr();
        switch (reg) {
        case kIoReset:
            ++resets;
            reset_ram_header();
            break;
        case kIoMemslotAdd:
            if (val < 16u) {
                EmuSlot& s = slots[val];
                s.phys_start = h->mem_slot.mem_start;
                s.phys_end = h->mem_slot.mem_end;
                if (s.phys_start == ram_phys && s.phys_end - s.phys_start <= ram.size()) {
                    s.host_ptr = ram.data();
                    s.active = true;
                } else if (s.phys_start == vram_phys && s.phys_end - s.phys_start <= vram.size()) {
                    s.host_ptr = vram.data();
                    s.active = true;
                }
                ++memslot_adds;
            }
            break;
        case kIoCreatePrimary: {
            const QxlSurfaceCreate& cs = h->create_surface;
            prim_ptr = resolve(cs.mem, static_cast<size_t>(cs.stride) * cs.height);
            if (prim_ptr) {
                prim_w = cs.width;
                prim_h = cs.height;
                prim_stride = cs.stride;
                prim_fmt = cs.format;
                primary_active = true;
                ++primary_creates;
            }
            break;
        }
        case kIoDestroyPrimary:
            primary_active = false;
            prim_ptr = nullptr;
            ++primary_destroys;
            break;
        case kIoNotifyCmd:
            drain_cmd_ring();
            break;
        case kIoNotifyCursor:
            drain_cursor_ring();
            break;
        case kIoUpdateArea:
            drain_cmd_ring();
            last_update = h->update_area;
            ++update_areas;
            break;
        default:
            break;
        }
    }
};

} // namespace qxl_emu
