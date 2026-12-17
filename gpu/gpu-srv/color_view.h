// Linear access to colour buffers in the driver's layout (FbDev::color_layout)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gpu-srv/draw2d.h"

namespace gpusrv {

// As the pipe draws to it and copies it
inline gpu::pipe::Surface color_surface(const fb::ColorSurf& c) {
    gpu::pipe::Surface s;
    s.mem = {c.vram_off, c.bytes};
    s.width = c.width, s.height = c.height, s.pitch = c.pitch, s.fmt = c.fmt, s.tiling = c.tiling;
    return s;
}

// Linear rows of a rectangle for the CPU: the driver's view, else a copy that the GPU makes in video memory. One at a time.
class ColorView {
    fb::FbDev* dev_ = nullptr; // open
    fb::ColorSurf s_, copy_;   // copy_.bytes: no view of the driver
    gpu::pipe::Rect r_;
    fb::CpuRows rows_;

    bool blit(bool back) {
        const gpu::pipe::Rect all{0, 0, r_.w, r_.h};
        const gpu::pipe::Surface s = color_surface(s_), c = color_surface(copy_);
        return dev_->pipe_blit && (back ? dev_->pipe_blit(dev_, s, r_, c, all, abi::PipeFilter::kNearest, false, false)
                                        : dev_->pipe_blit(dev_, c, all, s, r_, abi::PipeFilter::kNearest, false, false));
    }
    void drop() {
        if (dev_->hw_wait_idle) dev_->hw_wait_idle(dev_);
        if (dev_->hw_vram_free) dev_->hw_vram_free(dev_, copy_.vram_off, copy_.bytes);
        vram_free(copy_.vram_off, copy_.bytes);
        copy_.bytes = 0;
    }

public:
    ColorView() = default;
    ColorView(const ColorView&) = delete;
    ColorView& operator=(const ColorView&) = delete;
    ~ColorView() { (void)close(false); }

    // r lies inside s. Without keep the caller writes all of it.
    bool open(fb::FbDev* dev, const fb::ColorSurf& s, const gpu::pipe::Rect& r, bool keep) {
        dev_ = dev, s_ = s, r_ = r;
        if (dev->color_cpu_begin(dev, s_, r_, keep, rows_)) return true;
        const uint32_t unit = dev->pipe_2d_pitch > 256 ? dev->pipe_2d_pitch : 256;
        copy_ = {};
        copy_.fmt = s.fmt, copy_.width = r.w, copy_.height = r.h;
        copy_.pitch = (r.w * gpu::pipe::fmt_info(s.fmt).bytes + unit - 1) / unit * unit;
        const uint64_t bytes = uint64_t{copy_.pitch} * r.h;
        if (!vram_alloc(dev, bytes, copy_.vram_off)) return dev_ = nullptr, false;
        copy_.bytes = bytes;
        if (keep && !blit(false)) return drop(), dev_ = nullptr, false;
        if (dev->hw_wait_idle) dev->hw_wait_idle(dev);
        rows_ = {reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(dev->pixels)) + copy_.vram_off, copy_.pitch};
        return true;
    }
    // False: what the CPU wrote did not get into the buffer.
    bool close(bool written) {
        if (!dev_) return !written;
        bool ok = true;
        if (!copy_.bytes) {
            dev_->color_cpu_end(dev_, s_, r_, written);
        } else {
            if (written && dev_->pipe_cpu_wrote) dev_->pipe_cpu_wrote(dev_, copy_.vram_off, copy_.bytes);
            ok = !written || blit(true);
            drop();
        }
        dev_ = nullptr;
        return ok;
    }
    uint32_t pitch() const { return rows_.pitch; }
    uint8_t* at() const { return rows_.at; } // the first pixel of r
    // Where pixel (0, 0) of the whole buffer would be; only r may be accessed
    uint8_t* origin() const {
        const uint64_t skip = uint64_t{r_.y} * rows_.pitch + uint64_t{r_.x} * gpu::pipe::fmt_info(s_.fmt).bytes;
        return reinterpret_cast<uint8_t*>(reinterpret_cast<uintptr_t>(rows_.at) - static_cast<uintptr_t>(skip));
    }
};

} // namespace gpusrv
