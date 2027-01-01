// Partial presents on a linear framebuffer with two reserved scanout slots.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "drivers/fb_drv.h"

namespace fb {

// Own complete scanout images for a repeated private window. Both
// ordinary slots come from the service heap. The original display is
// the third slot and is restored before any other display access.
template <auto copy_span, auto dma_barrier>
struct WindowMailbox {
    uint32_t offset[3]{};
    unsigned next = 0;
    gpu::pipe::Rect box{};
    bool queued = false, ready = false;
    uint64_t flips = 0, starts = 0, replaced = 0;

    bool active() const { return offset[0] != 0; }
    bool matches(const gpu::pipe::Rect& r) const {
        return r.x == box.x && r.y == box.y && r.w == box.w && r.h == box.h;
    }

    static uint8_t* at(FbDev* d, unsigned off) {
        return reinterpret_cast<uint8_t*>(uintptr_t(d->pixels) + off);
    }

    // Caller owns scanout and can queue offset zero. Both reserved
    // frames must be directly CPU-addressable after the boot surface.
    bool acquire(FbDev* d, const gpu::pipe::Rect& r, bool cpu_copy = true) {
        if (active()) return matches(r);
        const uint64_t span = d->scanout_span;
        if (!d->hw_queue_scanout || !d->hw_set_scanout || !d->scanout_dma ||
            !d->fb_dma || !d->width || !d->height || d->bpp != 32 || d->width > d->pitch / 4 ||
            uint64_t(d->pitch) * d->height > d->fb_bytes || !r.w || !r.h ||
            !d->vram_take || !d->vram_give || d->scanout_count != 2 ||
            !d->pixels || span < d->fb_bytes || span > (8u << 20) || d->vram_bytes < d->fb_bytes + 2 * span ||
            r.x + uint64_t(r.w) > d->width || r.y + uint64_t(r.h) > d->height) return false;
        uint64_t base;
        if (!d->vram_take(d, 2 * span, 4096, base)) return false;
        if (base != d->fb_bytes) {
            d->vram_give(d, base, 2 * span);
            return false;
        }
        ++starts;
        for (unsigned i = 0; i < 2; ++i) {
            offset[i] = base + i * span;
            // A driver can populate both slots itself before the first flip.
            if (!cpu_copy) continue;
            auto* dst = at(d, offset[i]);
            const auto* src = at(d, 0);
            // The PP replaces every pixel in the window before the flip.
            for (unsigned y = 0; y < d->height; ++y, src += d->pitch, dst += d->pitch) {
                if (y < r.y || y >= r.y + r.h) copy_span(dst, src, d->pitch);
                else {
                    const unsigned end = 4 * (r.x + r.w);
                    copy_span(dst, src, 4 * r.x);
                    copy_span(dst + end, src + end, d->pitch - end);
                }
            }
        }
        box = r;
        next = 0;
        return true;
    }

    uint64_t address(FbDev* d) {
        // An unsynchronized client may outrun scanout. Replace only a
        // completed image that has not been submitted to the mixer.
        if (ready) {
            ready = false;
            ++replaced;
        }
        return active() && offset[next] ? d->scanout_address(offset[next] - d->fb_bytes) : d->fb_dma;
    }

    bool retire(FbDev* d) {
        if (!queued) return true;
        if (!d->hw_set_scanout(d, offset[(next + 2) % 3], false)) return false;
        queued = false;
        return true;
    }

    bool submit(FbDev* d, bool wait) {
        if (!ready) return true;
        if (!wait && queued && d->hw_scanout_pending && d->hw_scanout_pending(d)) return true;
        if (!retire(d) || !d->hw_queue_scanout(d, offset[next])) return false;
        ready = false;
        queued = true;
        ++flips;
        next = (next + 1) % 3;
        return true;
    }

    bool show(FbDev* d) {
        ready = active();
        return submit(d, false);
    }

    bool release(FbDev* d) {
        if (!active()) return true;
        if (!submit(d, true) || !retire(d)) return false;
        if (next != 0) {
            const auto* src = at(d, offset[(next + 2) % 3]);
            auto* dst = at(d, 0);
            for (unsigned y = box.y; y < box.y + box.h; ++y) {
                const unsigned off = y * d->pitch + 4 * box.x;
                copy_span(dst + off, src + off, box.w * 4);
            }
            dma_barrier();
            if (!d->hw_set_scanout(d, 0, true)) return false;
        }
        d->vram_give(d, offset[0], 2 * d->scanout_span);
        offset[0] = 0;
        return true;
    }
};

} // namespace fb
