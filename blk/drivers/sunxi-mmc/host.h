// Allwinner SD host, native SD initialization and single-block PIO reads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"

namespace blk::sunxi {

enum Reg : uint32_t {
    kControl = 0, kClock = 4, kTimeout = 8, kWidth = 0x0c, kBlock = 0x10, kCount = 0x14,
    kCmd = 0x18, kArg = 0x1c, kResp0 = 0x20, kResp1 = 0x24, kResp2 = 0x28, kResp3 = 0x2c,
    kMask = 0x30, kInterrupt = 0x38, kStatus = 0x3c, kTiming = 0x5c, kSample = 0x144, kFifo = 0x200,
};

constexpr uint32_t kStart = 1u << 31, kWaitData = 1u << 13, kSendClocks = 1u << 15, kUpdateClock = 1u << 21;
constexpr uint32_t kResponse = 1u << 6, kLong = 1u << 7, kCrc = 1u << 8, kData = 1u << 9;
constexpr uint32_t kR1 = kResponse | kCrc, kR2 = kR1 | kLong;
constexpr uint32_t kCmdDone = 4, kDataDone = 8, kResponseTimeout = 1u << 8, kErrors = 0xbfc2;
constexpr uint32_t kEmpty = 4, kBusy = 1u << 9, kPio = 1u << 31;
constexpr uint32_t kHighCapacity = 1u << 30, kReady = 1u << 31;

// The controller returns CSD bits 127:96 in RESP3, down to 31:0 in RESP0.
inline uint64_t sectors(uint32_t high, uint32_t mid, uint32_t low, bool block_addressed) {
    if (block_addressed) {
        if (high >> 30 != 1) return 0;
        const uint32_t size = ((mid & 63u) << 16) | (low >> 16);
        return (uint64_t{size} + 1) << 10;
    }
    const uint32_t len = (mid >> 16) & 15u, mult = (low >> 15) & 7u;
    if (high >> 30 || len < 9 || len > 11) return 0;
    const uint32_t size = ((mid & 1023u) << 2) | (low >> 30);
    const uint64_t count = uint64_t{size + 1} << (len - 9 + mult + 2);
    return count <= (uint64_t{1} << 23) ? count : 0; // 32-bit byte address
}

template<class Bus>
struct Host {
    Bus io{};
    uint64_t blocks = 0;
    uint32_t last_cmd = 0, status = 0;
    bool block_addressed = false;

    template<class Done>
    bool wait(Done done) {
        const uint64_t start = io.now_us();
        for (uint32_t spin = 0; spin < 4000000; ++spin) {
            if (done()) return true;
            if ((spin & 127u) == 127u && io.now_us() - start >= 250000u) return false;
        }
        return false;
    }

    bool clock(uint32_t value) {
        // Mask DAT0 during the update so a busy card cannot hold the clock command.
        io.write(kClock, value | (1u << 31));
        io.write(kCmd, kStart | kUpdateClock | kWaitData);
        if (!wait([&] { return !(io.read(kCmd) & kStart); })) return false;
        io.write(kClock, value);
        return true;
    }

    bool command(uint32_t index, uint32_t arg, uint32_t flags) {
        last_cmd = index;
        io.write(kInterrupt, ~0u);
        io.write(kArg, arg);
        io.write(kCmd, kStart | flags | index);
        return wait([&] {
            status = io.read(kInterrupt);
            return status & (kCmdDone | kErrors);
        }) && !(status & kErrors);
    }

    bool init() {
        blocks = 0;
        io.write(kControl, 7); // Reset bus, FIFO and DMA.
        if (!wait([&] { return !(io.read(kControl) & 7u); })) return false;
        io.write(kControl, kPio);
        io.write(kMask, 0);
        io.write(kTimeout, ~0u);
        io.write(kWidth, 0); // Single data line, standard speed.
        io.write(kTiming, 1u << 31);
        io.write(kSample, 1u << 7);
        constexpr uint32_t enable = 1u << 16;
        if (!clock(enable | 30u)) return false; // 24 MHz / (2 * 30) = 400 kHz
        io.sleep_ms(2);
        if (!command(0, 0, kSendClocks)) return false;
        const bool v2 = command(8, 0x1aau, kR1);
        if (v2 ? (io.read(kResp0) & 0xfffu) != 0x1aau : (status & kErrors) != kResponseTimeout) return false;

        // ACMD41 at 3.2-3.4 V. Request high capacity only after a valid CMD8 echo.
        constexpr uint32_t voltage = 3u << 20;
        uint32_t ocr = 0;
        for (unsigned attempt = 0; attempt < 120; ++attempt) {
            if (!command(55, 0, kR1) || !(io.read(kResp0) & (1u << 5)) ||
                !command(41, voltage | (v2 ? kHighCapacity : 0), kResponse)) return false;
            ocr = io.read(kResp0);
            if (ocr & kReady) break;
            io.sleep_ms(10);
        }
        if (!(ocr & kReady) || !(ocr & voltage)) return false;
        block_addressed = v2 && (ocr & kHighCapacity);
        if (!command(2, 0, kR2) || !command(3, 0, kR1)) return false;
        const uint32_t r6 = io.read(kResp0), rca = r6 & 0xffff0000u;
        if (!rca || (r6 & 0xe000u) || !command(9, rca, kR2)) return false;
        const uint64_t count = sectors(io.read(kResp3), io.read(kResp2), io.read(kResp1), block_addressed);
        if (!count || !command(7, rca, kR1) || !wait([&] { return !(io.read(kStatus) & kBusy); })) return false;
        if (!block_addressed && !command(16, 512, kR1)) return false;
        if (!clock(0) || !clock(enable)) return false; // 24 MHz, no divider
        blocks = count;
        return true;
    }

    bool read(uint64_t sector, uint8_t* dst, uint32_t len) {
        if (sector >= blocks || !dst || !len || len > 512) return false;
        io.write(kBlock, 512);
        io.write(kCount, 512);
        const uint32_t arg = static_cast<uint32_t>(block_addressed ? sector : sector * 512);
        if (!command(17, arg, kR1 | kData | kWaitData) || (io.read(kResp0) & 0xfdffe008u)) return false;
        // Always drain the complete block, including on partial client reads.
        uint32_t off = 0;
        return wait([&] {
            status = io.read(kInterrupt);
            if (status & kErrors) return true;
            if (off == 512) return (status & kDataDone) != 0;
            if (io.read(kStatus) & kEmpty) return false;
            const uint32_t word = io.read(kFifo);
            if (off + 4 <= len) abi::wr_le32(dst + off, word);
            else if (off < len) {
                const uint32_t tail = abi::cpu_to_le32(word);
                __builtin_memcpy(dst + off, &tail, len - off);
            }
            off += 4;
            return false;
        }) && !(status & kErrors);
    }
};

} // namespace blk::sunxi
