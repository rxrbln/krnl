// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Host model of the VCN3 encode queue, DPG transitions and DMA ownership.
#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_vcn.cc"
#include <cassert>
#include <cstdio>

namespace fb::rdna {
namespace {
Device card;
constexpr unsigned width = 320, height = 238, cap = abi::kAvcOutputBytes;
constexpr auto mem = venc::layout(width, height, cap);
constexpr unsigned buffer = 2 << 20, reg_base = 0x7e00;
alignas(65536) uint8_t memory[buffer + mem.bytes];
uint32_t registers[0x10000];
bool allocated, timeout, overflow, refuse, bad_aud;
unsigned completed;
}

static unsigned messages, last_msg, reject;
bool video_output(Device&, uint32_t, uint32_t, gpu::video::Output, const gpu::video::FrameInfo&) { return false; }
uint32_t smu_message(Device&, uint32_t msg, uint32_t, uint32_t* out) {
    ++messages;
    last_msg = msg;
    if (out) *out = msg == 0x1d ? 417 : 1200;
    return msg == reject ? 0xfd : 1;
}

bool Device::wait(uint32_t dw, uint32_t mask, uint32_t value, uint32_t) const {
    if (dw == reg_base + 4 && value == 1) {
        assert(!(registers[reg_base + 0x14] & 4));
        if (refuse) return false;
        registers[dw] = 1;
    } else if (dw == reg_base + 0x14) {
        assert(registers[dw] & 4);
        registers[dw] |= 8;
    } else if (dw == reg_base + 4 && value == 2) {
        assert(!(registers[dw] & (1u << 31)));
        for (unsigned i = 0; i < 2; ++i) {
            const unsigned reg = reg_base + 0xaa + 5 * i;
            assert(((uint64_t{registers[reg + 1]} << 32) | registers[reg]) ==
                   mc + vcn.allocation + venc::rb + i * venc::rb_bytes);
            assert(registers[reg + 2] == venc::rb_bytes / 4 && !registers[reg + 3] && !registers[reg + 4]);
        }
        registers[dw] = 2;
    }
    return (registers[dw] & mask) == value;
}

void Device::delay(uint32_t) const {
    const uint32_t tail = registers[reg_base + 0xae];
    assert(tail && !(tail % 16) && tail <= 48);
    auto* storage = memory + vcn.allocation;
    const auto* cmd = reinterpret_cast<uint32_t*>(storage + venc::rb) + tail - 16;
    assert(cmd[5] == 3 && cmd[8] == tail / 16 && cmd[9] == 1);
    assert((cmd[6] | uint64_t{cmd[7]} << 32) == mc + vcn.allocation + venc::done);
    if (cmd[0]) {
        assert(allocated && !outside_video(buffer, 1) && !outside_video(buffer - 1, 2));
        assert(outside_video(buffer - 1, 1) && outside_video(buffer + mem.bytes, 1));
        assert(cmd[0] == 2 && cmd[1] == 0 && cmd[4] && cmd[4] <= venc::max_words);
        assert((cmd[2] | uint64_t{cmd[3]} << 32) == mc + vcn.allocation + venc::command);
        auto* ib = reinterpret_cast<uint32_t*>(storage + venc::command);
        assert(ib[0] == 24 && ib[1] == 1 && ib[9] == cmd[8]);
        if (cmd[8] == 2) {
            if (timeout) return;
            auto* frame = memory + buffer;
            assert(frame[mem.input + 239 * mem.pitch] == 73);
            assert(frame[mem.uv + 119 * mem.pitch] == 95);
            auto* feedback = reinterpret_cast<uint32_t*>(frame + mem.feedback);
            feedback[1] = 1;
            constexpr uint8_t sample[] = {0, 0, 0, 1, 9, 0x10, 42};
            feedback[6] = overflow ? cap + 1 : 12;
            feedback[8] = 5;
            __builtin_memcpy(frame + mem.output, sample, sizeof(sample));
            if (bad_aud) frame[mem.output + 4] = 0;
        }
        ++completed;
    }
    *reinterpret_cast<uint32_t*>(storage + venc::done) = cmd[8];
    registers[reg_base + 0xad] = tail;
}

void check() {
    auto& d = card;
    d.vram = reinterpret_cast<uintptr_t>(memory);
    d.mmio = reinterpret_cast<uintptr_t>(registers);
    d.mc = 0x100000000ull;
    d.vcn.base = reg_base;
    d.vcn.allocation = 1 << 20;
    d.base.pixels = reinterpret_cast<uint32_t*>(memory);
    d.base.vram_take = [](FbDev*, uint64_t size, uint64_t align, uint64_t& off) {
        assert(!allocated && size == mem.bytes && align == 65536);
        off = buffer;
        allocated = true;
        return true;
    };
    d.base.vram_give = [](FbDev*, uint64_t off, uint64_t size) {
        assert(allocated && off == buffer && size == mem.bytes);
        allocated = false;
    };
    venc::start(d);
    assert(d.base.encoder && d.vcn.enc.stage == 4);
    constexpr unsigned len = abi::avc_input_bytes(width, height);
    static uint8_t data[len + cap];
    data[(height - 1) * width] = 73;
    data[len - width] = 95;
    uint32_t written = 0;
    auto submit = [&] { return d.base.encoder->submit(data, sizeof(data), width, height, 23, written); };
    d.smu.features = (1u << 22) | (1u << 5);
    assert(vcn::video_active(d, true) && !messages); // inherited policy
    d.smu.dpm_step = 6;
    assert(vcn::video_active(d, true) && d.vcn.soc_floor == 1200 && messages == 3);
    assert(vcn::video_active(d, true) && messages == 3);
    assert(vcn::video_active(d, false) && d.vcn.soc_floor == 417 && messages == 4);
    d.smu.features |= 1u << 4;
    d.vcn.decoder.jpeg_slots = 2;
    vcn::release_if_idle(d);
    assert(d.vcn.jpeg_idle && last_msg == 0x2d);
    reject = 0x2c;
    assert(submit() == abi::kErrIo && !allocated && d.vcn.jpeg_idle);
    reject = 0;
    d.vcn.streams[0].bytes = 4096;
    refuse = true;
    assert(submit() == abi::kErrAgain && !allocated && !written);
    assert(!d.vcn.jpeg_idle && last_msg == 0x2c);
    d.vcn.streams[0].bytes = 0;
    refuse = false;
    assert(!submit() && written == 7 && data[len] == 0 && data[len+4] == 9 && data[len+6] == 42 &&
           !allocated && completed == 3);
    assert(d.vcn.jpeg_idle && last_msg == 0x2d);
    bad_aud = true;
    assert(submit() == abi::kErrIo && !written && !allocated && completed == 6);
    bad_aud = false;
    overflow = true;
    assert(submit() == abi::kErrIo && !written && !allocated && completed == 9);
    timeout = true;
    assert(submit() == abi::kErrIo && !written && allocated && d.vcn.lost && d.vcn.enc.stage == 6);
    assert(submit() == abi::kErrIo && allocated && completed == 10);
    assert(!d.vcn.jpeg_idle && last_msg == 0x2c);
}
} // namespace fb::rdna

int main() {
    fb::rdna::check();
    puts("VCN3 encode ring, DPG, readback bounds and timeout quarantine passed");
}
