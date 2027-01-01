// UVC packed-frame completeness before PPM export
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#define _start uvc_server_start
#include "../../../usb/uvc-srv/main.cc"
#undef _start

int main() {
    UvcDevice d{};
    uint8_t packed[4] = {16, 128, 16, 128};
    d.ready_buf = packed;
    d.ready_fmt = PixelFormat::kYuy2;
    d.frames_ok = 1;

    d.ready_w = 1;
    d.ready_h = 1;
    d.ready_len = 2;
    CHECK(!d.build_ppm());
    CHECK(d.ppm_buf == nullptr && d.ppm_len == 0);

    d.ready_w = 2;
    d.ready_len = 3;
    CHECK(!d.build_ppm());
    CHECK(d.ppm_buf == nullptr && d.ppm_len == 0);

    d.ready_len = sizeof(packed);
    CHECK(d.build_ppm());
    CHECK(d.ppm_buf != nullptr && d.ppm_len > 6 && d.ppm_seq == 1);
    usr::free(d.ppm_buf);
    return fake::result("uvc packed frames");
}
