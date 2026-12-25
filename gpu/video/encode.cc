// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "encode.h"

namespace gpu::video {
int32_t Encoder::submit(uint8_t* data, uint32_t bytes, uint32_t width, uint32_t height,
                        uint32_t qp, uint32_t& written) const {
    written = 0;
    if (!encode) return abi::kErrNotImpl;
    const auto input = abi::avc_input_bytes(width, height);
    if (!input || height % height_align || !data || qp < 1 || qp > 51 ||
        bytes != input + abi::kAvcOutputBytes) return abi::kErrInval;
    uint32_t n = 0;
    const EncodeJob job{data, data + input, width, height, qp, abi::kAvcOutputBytes};
    if (auto rc = encode(device, job, n)) return rc;
    if (!n || n > job.capacity) return abi::kErrIo;
    written = n;
    return 0;
}
} // namespace gpu::video
