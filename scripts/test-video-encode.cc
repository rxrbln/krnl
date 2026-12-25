// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "video/encode.h"
#include "video/avc_headers.h"
#include <cassert>
#include <vector>

using namespace gpu::video;
int main() {
    constexpr unsigned w = 1920, h = 1080;
    constexpr unsigned in = abi::avc_input_bytes(w, h);
    constexpr unsigned bytes = in + abi::kAvcOutputBytes;
    std::vector<uint8_t> mapping(bytes);
    auto* data = mapping.data();
    unsigned calls = 0, written = 0;
    Encoder e;
    assert(e.submit(data, bytes, w, h, 26, written) == abi::kErrNotImpl);
    e.device = &calls;
    e.encode = [](void* device, const EncodeJob& j, uint32_t& n) -> int32_t {
        ++*static_cast<unsigned*>(device);
        assert(j.width == w && j.height == h && j.qp == 26);
        assert(j.output == j.nv12 + in && j.capacity == abi::kAvcOutputBytes);
        n = j.nv12[0] ? j.capacity + 1 : 100;
        return 0;
    };
    assert(e.submit(data, bytes, w, h, 26, written) == abi::kErrInval);
    e.height_align = 2;
    assert(e.submit(nullptr, bytes, w, h, 26, written) == abi::kErrInval);
    assert(e.submit(data, bytes - 1, w, h, 26, written) == abi::kErrInval);
    assert(e.submit(data, bytes, w, h, 0, written) == abi::kErrInval);
    assert(e.submit(data, bytes, w, h, 52, written) == abi::kErrInval);
    assert(!abi::avc_input_bytes(UINT32_MAX, 16) && !abi::avc_input_bytes(16, 17));
    assert(!calls && !written);
    assert(!e.submit(data, bytes, w, h, 26, written) && written == 100);
    data[0] = 1;
    assert(e.submit(data, bytes, w, h, 26, written) == abi::kErrIo && !written);
    uint8_t sets[32];
    for (unsigned width = 16; width <= w; width += 16)
        for (unsigned height = 16; height <= 1088; height += 2) {
            auto n = avc_headers(sets, sizeof(sets) - sizeof(avc_aud), width, height, true);
            assert(n && !avc_headers(sets, n - 1, width, height, true));
        }
}
