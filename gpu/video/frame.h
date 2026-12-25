// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "abi/video.h"

namespace gpu::video {
constexpr uint32_t max_width = 3840, max_height = 2160;
constexpr uint32_t max_access_unit = 1u << 20;

using Format = abi::VideoFormat;

struct FrameInfo {
    uint32_t width = 0, height = 0, visible_width = 0, visible_height = 0;
    uint32_t max_reorder = 0, matrix = 2, time_scale = 0, num_units_in_tick = 0;
    int32_t poc = 0;
    bool full_range = false, ten_bit = false;

    Format format = Format::NV12;
    constexpr bool valid_extent() const {
        return visible_width && visible_height && visible_width <= width && visible_height <= height &&
               width <= max_width && height <= max_height;
    }

    // Source planes start after coded rows. Packed output omits both
    // the row padding and the invisible bottom of every plane.
    template<class Copy>
    bool copy_planes(uint32_t stride, Copy copy) const {
        if (!valid_extent() || stride < row_bytes()) return false;
        for (unsigned i = 0; i < planes(); ++i)
            if (!copy(plane_offset(i, stride, height), plane_offset(i, row_bytes(), visible_height),
                      row_bytes(), rows(i, visible_height))) return false;
        return true;
    }
    constexpr Format native() const { return ten_bit ? Format::P010 : format; }
    constexpr uint32_t sample_bytes() const { return ten_bit || format == Format::YUYV ? 2 : 1; }
    constexpr unsigned planes() const {
        if (format == Format::Y8 || format == Format::YUYV) return 1;
        return format == Format::YUV444 || format == Format::YUV440 ? 3 : 2;
    }
    constexpr unsigned rows(unsigned plane, uint32_t lines) const {
        return !plane || format == Format::YUV444 ? lines : (lines + 1) / 2;
    }
    constexpr uint32_t plane_offset(unsigned plane, uint32_t stride, uint32_t lines) const {
        return plane ? stride * (lines + (plane - 1) * rows(1, lines)) : 0;
    }
    constexpr uint32_t packed_size() const {
        return plane_offset(planes(), row_bytes(), visible_height);
    }
    constexpr uint32_t bits_per_pixel() const {
        return 8 * sample_bytes() * plane_offset(planes(), 1, 2) / 2;
    }
    constexpr uint32_t row_bytes() const { return visible_width * sample_bytes(); }

    // Keep one picture in flight while the client presents the last one.
    constexpr unsigned queue_depth(unsigned limit) const {
        return max_reorder + 2 < limit ? max_reorder + 2 : limit;
    }
};
} // namespace gpu::video
