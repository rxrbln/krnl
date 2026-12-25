// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Navi 23 JPEG 3.0. AMD register sequences from jpeg_v3_0.c, jpeg_v2_0.c
// and Mesa ac_vcn_dec.c. The JRBC ring is independent of the video ring.
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_jpeg.h"

namespace fb::rdna {
namespace {
constexpr uint32_t ring = 0xd0000, ring_words = 4096, test = ring + ring_words * 4;
constexpr uint32_t job_words = 64;
static_assert(test + 8 <= vcn::live && ring >= vcn::probe + vcn::fence + 8);
static_assert(vcn::streams * vcn::slots * job_words < ring_words && !(ring_words % job_words));

struct Packets {
    uint32_t words[128]{};
    unsigned count = 0;
    void reg(uint32_t index, uint32_t value) {
        words[count++] = index;
        words[count++] = value;
    }
    void wait(uint32_t index, uint32_t mask) { reg(0x33000000 | index, mask); }
    void pad(unsigned alignment) {
        while (count % alignment) reg(0x60000000, 0);
    }
    void marker(uint32_t value) {
        reg(0x1bfff, 0x68e04);
        reg(0x18000, value);
    }
};
static_assert(sizeof(Packets::words) <= vcn::fence - vcn::ib);

// The driver generates all commands. Use VMID zero and poll the GPCOM
// memory write, so ring completion needs no interrupt or doorbell mapping.
void enqueue(Device& d, uint32_t fence, uint32_t seq, uint32_t ib = 0, uint32_t length = 0) {
    auto& j = d.vcn.jpeg;
    const uint64_t rb = d.mc + d.vcn.allocation + ring;
    const uint64_t addr = d.mc + fence;
    Packets p;
    p.marker(0x80010000);
    if (length) {
        p.reg(0x4149, 0); // IH_CTRL
        p.reg(0x40cf, 0); // JRBC_IB_VMID
        p.reg(0x40d1, 0); // JPEG_VMID
        p.reg(0x40e8, uint32_t(d.mc + ib));
        p.reg(0x40e9, (d.mc + ib) >> 32);
        p.reg(0x4082, length);
        p.reg(0x40ec, uint32_t(rb));
        p.reg(0x40ed, rb >> 32);
        p.reg(0x20000000, 0); // execute indirect buffer
        p.reg(0x4085, 0x01400200);
        p.reg(0x4084, 2);
        p.wait(0x4089, 2); // JRBC_STATUS.IB_JOB_DONE
    }
    p.reg(0x402a, seq);
    p.reg(0x402b, seq);
    p.reg(0x40ea, uint32_t(addr));
    p.reg(0x40eb, addr >> 32);
    p.reg(0x4029, 8);
    p.reg(0x40004029, 0);
    p.marker(0x10000);
    p.pad(job_words);
    __builtin_memcpy(reinterpret_cast<void*>(d.vram + d.vcn.allocation + ring + j.tail * 4),
                     p.words, job_words * 4);
    j.tail = (j.tail + job_words) % ring_words;
    d.flush();
    d.write(j.base + 0x100, j.tail);
}
} // namespace

bool jpeg_start(Device& d) {
    auto& j = d.vcn.jpeg;
    j.stage = 1;
    j.base = d.ip.base(kHwVcn, 0);
    const auto power = d.vcn.base;
    if (d.vcn.stage != 6 || !j.base || d.ip.version(kHwVcn) != ip_version(3, 0, 16) ||
        (d.read(power + 7) & 2)) return false;
    j.stage = 2;
    if ((d.smu.features & (1u << 22)) && smu_message(d, 0x2c, 0) != 1) return false; // PowerUpJpeg
    j.stage = 3;
    d.write(power, 1u << 22); // PGFSM_CONFIG.UVDJ_PWR_CONFIG
    if (!d.wait(power + 1, 3u << 22, 0, 100000)) return false;
    d.write(power + 10, d.read(power + 10) & ~0x11u);
    auto write = [&](uint32_t reg, uint32_t value) { d.write(j.base + reg, value); };
    auto read = [&](uint32_t reg) { return d.read(j.base + reg); };
    write(0x1e1, read(0x1e1) | 0x83); // dynamic clock gates, delay timers
    write(0x1e0, read(0x1e0) & ~0x1fu);
    write(0x1e1, read(0x1e1) & ~0x1b0000u);
    const auto gfx = d.read(d.regs.gb_addr_config);
    write(0xa6, gfx);
    write(0xec, gfx);
    write(0x192, read(0x192) & ~1u); // release JMI reset
    const uint64_t rb = d.mc + d.vcn.allocation + ring;
    write(0x150, 0);
    write(0x101, 3);
    write(0x166, uint32_t(rb));
    write(0x167, rb >> 32);
    write(0x10a, 0);
    write(0x100, 0);
    write(0x101, 2);
    write(0x113, ring_words);
    j.stage = 4;
    const auto scratch = d.vcn.allocation + test;
    auto* ptr = reinterpret_cast<volatile uint32_t*>(d.vram + scratch);
    *ptr = 0;
    enqueue(d, scratch, 1);
    for (unsigned retry = 0; retry < 1000; ++retry) {
        d.invalidate();
        if (*ptr == 1) {
            j.stage = 5;
            return true;
        }
        d.delay(100);
    }
    return false;
}

bool jpeg_submit(Device& d, uint32_t page, uint32_t seq, uint32_t bytes, const gpu::video::FrameInfo& h) {
    using gpu::video::Format;
    if (d.vcn.jpeg.stage != 5 || !seq || !bytes || bytes > gpu::video::max_access_unit ||
        h.ten_bit || h.format == Format::P010 || !h.width || !h.height ||
        h.width > gpu::video::max_width || h.height > gpu::video::max_height) return false;
    const uint64_t src = d.mc + page + vcn::bitstream, dst = d.mc + page + vcn::output;
    const auto pitch = vcn::row_pitch(h);
    const uint32_t size_dw = ((bytes + 127u) & ~127u) / 4;
    Packets p;
    p.reg(0x402f, 1); // soft reset, synchronize with SCLK
    p.reg(0x408e, 0x01400200);
    p.reg(0x408f, 1u << 16);
    p.wait(0x402f, 1u << 16);
    p.reg(0x402f, 0);
    p.reg(0x408f, 0);
    p.wait(0x402f, 1u << 16);
    p.reg(0x40e1, src >> 32);
    p.reg(0x40e0, uint32_t(src));
    p.reg(0x4001, 0);
    p.reg(0x4004, 0xfffffff0);
    p.reg(0x4002, size_dw);
    // Luma pitch counts groups of 16 pixels. Chroma counts 16-byte groups.
    p.reg(0x401f, (h.format == Format::YUYV ? pitch / 2 : pitch) >> 4);
    p.reg(0x4020, h.planes() > 1 ? pitch >> 4 : 0);
    p.reg(0x4027, 0); // linear addressing and tiling
    p.reg(0x4024, 0);
    p.reg(0x4025, 0);
    p.reg(0x40e3, dst >> 32);
    p.reg(0x40e2, uint32_t(dst));
    for (unsigned plane = 0; plane < 3; ++plane) {
        p.reg(0x402c, plane);
        p.reg(0x402d, plane < h.planes() ? h.plane_offset(plane, pitch, h.height) : 0);
    }
    p.reg(0x400f, 0);
    p.reg(0x401e, 0);
    p.reg(0x401c, 0x14c7);
    p.reg(0x400a, 0xfffffffe);
    p.reg(0x4000, 6); // start
    p.reg(0x408f, size_dw);
    p.reg(0x408e, 0x01400200);
    p.wait(0x4003, 0xffffffff); // input consumed
    p.reg(0x408f, 0xffffffff);
    p.wait(0x401d, 1); // output idle
    p.reg(0x4000, 4); // stop
    p.pad(16);
    __builtin_memcpy(reinterpret_cast<void*>(d.vram + page + vcn::ib), p.words, p.count * 4);
    enqueue(d, page + vcn::fence, seq, page + vcn::ib, p.count);
    return true;
}
} // namespace fb::rdna
