// Intel Sandy Bridge and Haswell display: checksums of the frames that a pipe has shown
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "regs.h"

namespace fb::gen6 {

namespace {

constexpr uint32_t kFramesUs = 100000;

uint32_t done_reg(const Device& d) { return d.hsw() ? reg::kErrInt : reg::kDeIir; }
uint32_t done_bit(const Device& d) { return 4u << (d.hsw() ? 3 : 8) * (d.disp.pipe / reg::kPipeStride); }

// A frame ended since the last call; its sums stay until the next one ends.
bool frame_done(const Device& d) {
    if (!d.wait(done_reg(d), done_bit(d), done_bit(d), kFramesUs)) return false;
    d.wr(done_reg(d), done_bit(d));
    return true;
}

} // namespace

// 1: of the plane, 2: of the pipe with cursor and colour conversion, 0: off
bool crc_set(Device& d, uint32_t source) {
    const uint32_t ctl = d.disp.pipe + reg::kCrcCtl;
    if (source > 2 || (source == 2 && d.hsw() && !d.disp.can_scale)) return false; // needs the power well of the fitter
    d.disp.crc = false;
    d.wr(ctl, 0);
    (void)d.rd(ctl);
    if (!source) return true;
    if (d.snb()) { // the identity register latches it without an interrupt
        d.rmw(reg::kDeIer, done_bit(d), 0);
        d.rmw(reg::kDeImr, done_bit(d), 0);
    }
    d.wr(done_reg(d), done_bit(d));
    d.wr(ctl, reg::kCrcEnable | (source == 2 ? 2u << (d.hsw() ? 29 : 28) : 0u));
    d.disp.crc = frame_done(d); // the first sums are wrong, as i915 found
    if (!d.disp.crc) d.wr(ctl, 0);
    return d.disp.crc;
}

// Waits for the end of a frame if there was none since the last call.
bool crc_read(const Device& d, Crc& c) {
    do {
        if (!d.disp.crc || !frame_done(d)) return false;
        c.frame = d.rd(d.disp.pipe + reg::kFrameCount);
        for (uint32_t i = 0; i < (d.snb() ? 3u : 1u); ++i)
            c.sum[i] = d.rd(d.disp.pipe + (d.hsw() ? reg::kCrcHsw : reg::kCrcSnb) + i * 4);
    } while (d.rd(done_reg(d)) & done_bit(d));
    return true;
}

} // namespace fb::gen6
