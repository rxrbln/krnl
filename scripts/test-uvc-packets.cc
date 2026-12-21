// Host-only packet accounting and frame assembly tests.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -Iinclude -Iuser -Iusb -ffunction-sections -Wl,--gc-sections scripts/test-uvc-packets.cc -o /tmp/test-uvc-packets
#define _start uvc_service_entry
#include "../usb/uvc-srv/main.cc"
#undef _start
#include <cassert>

int main() {
    UvcDevice cam{};
    assert(cam.capture_timeout_ms() == 2500);
    cam.vendor = 0x13d3; cam.product = 0x5119;
    assert(cam.capture_timeout_ms() == 6000);
    uint8_t work[4]{}, ready[4]{};
    cam.work_buf = work;
    cam.ready_buf = ready;
    cam.work_cap = cam.ready_cap = 4;
    cam.frames[0].width = 2;
    cam.frames[0].height = 1;
    cam.ready_fmt = PixelFormat::kYuy2;
    const uint8_t empty[] = {2, 2};
    const uint8_t first[] = {2, 1, 1, 2};
    const uint8_t last[] = {2, 3, 3, 4};
    const uint8_t malformed[] = {3, 0};
    cam.process_packet(empty, sizeof(empty));
    assert(cam.eof_packets == 1 && !cam.payload_packets && !cam.frames_ok);
    cam.process_packet(first, sizeof(first));
    cam.process_packet(last, sizeof(last));
    assert(cam.frames_ok == 1 && cam.ready_len == 4 && ready[0] == 1 && ready[3] == 4);
    assert(cam.payload_packets == 2 && cam.eof_packets == 2 && cam.max_packet == 4);
    cam.process_packet(malformed, sizeof(malformed));
    assert(cam.pkts_err == 1 && cam.pkts_rx == 4 && cam.bytes_rx == 12);
    cam.process_packet(first, sizeof(first));
    cam.process_packet(empty, sizeof(empty));
    assert(cam.fid_changes == 1);
    assert(cam.frames_ok == 1 && cam.frames_drop == 1);
}
