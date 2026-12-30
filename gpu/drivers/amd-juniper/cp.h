// Evergreen PM4 ring for direct VBE boot or a Radeon KMS handoff.
// Register layout and fence protocol: Linux radeon/evergreen.c and r600.c.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "dma.h"
#include "drivers/common/amd_fw.h"
#include "drivers/common/pm4.h"

namespace fb::juniper {

// Byte offsets within the reservation. DMA owns the first 64 KiB and its
// fence and probe buffers. Nothing in this layout addresses Linux system RAM.
constexpr uint32_t kCpFence = 68 << 10, kPrograms = 72 << 10, kCpRing = 80 << 10;
constexpr uint32_t kCpWords = 4096, kTarget = 96 << 10;
constexpr uint32_t kMe = 0x86d8, kRb = 0xc104, kRptr = 0x8700, kWptr = 0xc114;
constexpr uint32_t kHalt = (1u << 28) | (1u << 26);
static_assert(kCpRing + kCpWords * 4 <= kTarget && kTarget + 64 * 64 * 4 <= (128 << 10));

inline uint64_t address(const Device& d, uint32_t offset) { return d.mc + kScratch + offset; }

struct Commands {
    Device& d;
    unsigned count = 0;
    bool invalid = false;

    void emit(uint32_t v) {
        if (count >= kCpWords - 1) {
            invalid = true;
            return;
        }
        d.queue[kCpRing / 4 + ((d.cp_tail + count++) & (kCpWords - 1))] = abi::cpu_to_le32(v);
    }
    void packet(uint32_t op, uint32_t words) { emit(pm4_type3(op, words)); }
    // Evergreen COMPUTE_MODE packet header (bit 1 set, Mesa PKT3C)
    void packet_compute(uint32_t op, uint32_t words) { emit(pm4_type3(op, words) | 2u); }
    void set(uint32_t reg, uint32_t value) {
        uint32_t base;
        if (reg >= 0x8000 && reg < 0xac00) {
            packet(kPm4SetConfigReg, 2);
            base = kPm4ConfigRegBase;
        } else if (reg >= 0x28000 && reg < 0x29000) {
            packet(kPm4SetContextReg, 2);
            base = kPm4ContextRegBase;
        } else if (reg >= 0x3cff0 && reg < 0x3ff0c) {
            packet(kPm4SetCtlConst, 2);
            base = kPm4CtlConstBase;
        } else {
            invalid = true;
            return;
        }
        emit((reg - base) / 4);
        emit(value);
    }
    void set_compute(uint32_t reg, uint32_t value) {
        if (reg >= 0x8000 && reg < 0xac00) {
            packet(kPm4SetConfigReg, 2);
            emit((reg - kPm4ConfigRegBase) / 4);
            emit(value);
        } else if (reg >= 0x28000 && reg < 0x29000) {
            packet_compute(kPm4SetContextReg, 2);
            emit((reg - kPm4ContextRegBase) / 4);
            emit(value);
        } else if (reg >= 0x3a200 && reg < 0x3a500) {
            packet_compute(kPm4SetLoopConst, 2);
            emit((reg - 0x3a200u) / 4);
            emit(value);
        } else {
            invalid = true;
        }
    }
    void resource(unsigned slot, const uint32_t* words) {
        packet(kPm4SetResource, 9);
        emit(slot * 8);
        for (unsigned i = 0; i < 8; ++i) emit(words[i]);
    }
    void resource_compute(unsigned slot, const uint32_t* words) {
        packet_compute(kPm4SetResource, 9);
        emit(slot * 8);
        for (unsigned i = 0; i < 8; ++i) emit(words[i]);
    }
    void sync(uint32_t flags) {
        packet(kPm4SurfaceSync, 4);
        emit(flags);
        emit(UINT32_MAX);
        emit(0);
        emit(10);
    }
    bool post() {
        while (!invalid && (count & 15)) emit(pm4_type2());
        if (invalid) {
            d.graphics = "bad-packet";
            return false;
        }
        d.cp_tail = (d.cp_tail + count) & (kCpWords - 1);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        mmio_w32(d.mmio, kFlush, 1);
        (void)mmio_r32(d.mmio, kFlush);
        mmio_w32(d.mmio, kWptr, d.cp_tail);
        count = 0;
        return true;
    }
    bool finish() {
        const uint64_t fence = address(d, kCpFence);
        const uint32_t next = d.cp_seq + 1;
        packet(kPm4EventWriteEop, 5);
        emit(0x514); // CACHE_FLUSH_AND_INV_TS, event index 5
        emit(uint32_t(fence));
        emit(uint32_t(fence >> 32) | (1u << 29)); // 32-bit write, no interrupt
        emit(next);
        emit(0);
        if (!post()) return false;
        for (unsigned i = 0; i < 200000; ++i) {
            if (abi::le32_to_cpu(d.queue[kCpFence / 4]) == next && mmio_r32(d.mmio, kRptr) == d.cp_tail) {
                d.cp_seq = next;
                return true;
            }
        }
        mmio_w32(d.mmio, kMe, kHalt);
        d.graphics = "timeout";
        return false;
    }
};

// Juniper XT defaults from evergreen_gpu_init. The VBE path has linear
// scanout but leaves the graphics address decoder and texture caches off.
inline void native_graphics(uintptr_t m) {
    auto set = [m](unsigned r, uint32_t v) { mmio_w32(m, r, v); };
    set(0x98f8, 0x02010002); // four pipes, one shader engine
    set(0x98fc, 0x3210);     // four render backends
    set(0x2f48, 0x02010002);
    set(0xd0b8, 0x02010002);
    set(0x3f90, 0);
    set(0x9148, 0);
    set(0x3f94, 0);
    set(0x914c, 0);
    set(0x9508, 0x07000002); // texture walker synchronization
    set(0x9058, mmio_r32(m, 0x9058) | (1u << 16));
    set(0xa020, (mmio_r32(m, 0xa020) & ~0x3feu) | (4 << 1));
    set(0xa008, 0x10000);
    set(0x900c, 0x2f0f3f); // SX export partition
    set(0x8bcc, 0x13030100);
    set(0x8974, 1);
    set(0x9100, 0);
    set(0x913c, 4);
    set(0x8cf0, 0x08e00420); // SQ FIFO watermarks
    set(0x8b24, 0x00ff0fff);
    set(0x88c4, 0xc2);
    set(0x88d4, 16);
    set(0x2f4c, mmio_r32(m, 0x2f4c) | 1u);
    set(0x8a14, 7);
}

inline bool start_cp(Device& d) {
    const auto m = d.mmio;
    d.graphics = "busy";
    if ((mmio_r32(m, 0x8010) >> 31) || mmio_r32(m, kRptr) != mmio_r32(m, kWptr)) return false;
    d.graphics = "firmware";
    amd::FirmwareReader fw(*d.io);
    uint8_t *me = nullptr, *pfp = nullptr;
    size_t nm = 0, np = 0;
    bool legacy = false;
    if (!fw.load("JUNIPER", "pfp", &pfp, &np, &legacy) || !legacy || np != 4480 ||
        !fw.load("JUNIPER", "me", &me, &nm, &legacy) || !legacy || nm != 5504) {
        usr::free(me);
        usr::free(pfp);
        return false;
    }
    // Juniper may hand off with the graphics clock stopped. Wake the
    // graphics blocks before GRBM reset, leaving PowerPlay enabled.
    const uint32_t sclk = mmio_r32(m, 0x644);
    const uint32_t awake = sclk & ~((1u << 7) | (1u << 14));
    mmio_w32(m, 0x644, awake);
    mmio_w32(m, 0x644, awake | (1u << 8));
    (void)mmio_r32(m, 0x98f8);
    mmio_w32(m, 0x644, awake);
    (void)mmio_r32(m, 0x98f8);
    mmio_w32(m, 0x8000, 0xff);
    mmio_w32(m, 0x802c, 0xc0000000);
    if (sclk & 0x4080) {
        auto cg = [m](uint32_t reg, uint32_t value) {
            mmio_w32(m, 0x8f8, reg);
            mmio_w32(m, 0x8fc, value);
        };
        for (unsigned i = 0; i < 12; ++i) cg(0x20 + i, 0);
        for (unsigned i = 0; i < 4; ++i) cg(i, UINT32_MAX);
        mmio_w32(m, 0x9150, 0x81f44bc0);
    }
    // Reset only the CP and its dependent graphics blocks. Redirect both
    // writeback destinations before allowing either command processor to run.
    mmio_w32(m, kMe, kHalt);
    (void)mmio_r32(m, kMe);
    mmio_w32(m, kRb, (1u << 27) | (15u << 8) | 3);
    mmio_w32(m, 0xc150, 0);
    for (unsigned i = 0; i < np; i += 4) mmio_w32(m, 0xc154, __builtin_bswap32(abi::rd_le32(pfp + i)));
    mmio_w32(m, 0xc150, 0);
    mmio_w32(m, 0xc15c, 0);
    for (unsigned i = 0; i < nm; i += 4) mmio_w32(m, 0xc160, __builtin_bswap32(abi::rd_le32(me + i)));
    mmio_w32(m, 0xc15c, 0);
    mmio_w32(m, 0xc158, 0);
    usr::free(me);
    usr::free(pfp);
    mmio_w32(m, 0x8020, 0x4721); // CP, PA, SPI, SH, SX, VGT
    for (unsigned i = 0; i < 60000; ++i) (void)mmio_r32(m, 0x8020);
    mmio_w32(m, 0x8020, 0);
    (void)mmio_r32(m, 0x8020);
    if (d.native_boot) native_graphics(m);
    const uint64_t wb = address(d, kCpFence + 256);
    constexpr uint32_t control = (9u << 8) | 11u; // 16 KiB
    mmio_w32(m, 0x8760, 0x2b16);
    mmio_w32(m, 0x8764, 0x30);
    mmio_w32(m, 0xc124, 0);
    mmio_w32(m, 0x8540, 0);
    mmio_w32(m, 0x8544, uint32_t(wb >> 8));
    mmio_w32(m, 0xc10c, uint32_t(wb));
    mmio_w32(m, 0xc110, uint32_t(wb >> 32));
    mmio_w32(m, 0x85bc, 0);
    mmio_w32(m, 0x85c8, 0);
    mmio_w32(m, 0x8704, 0);
    mmio_w32(m, kRb, control | (1u << 31));
    mmio_w32(m, 0xc108, 0);
    mmio_w32(m, kWptr, 0);
    for (unsigned i = 0; i < 4000; ++i) (void)mmio_r32(m, kRb);
    mmio_w32(m, kRb, control);
    mmio_w32(m, 0xc100, uint32_t(address(d, kCpRing) >> 8));
    d.queue[kCpFence / 4] = 0;
    mmio_w32(m, 0xc1fc, 3u << 27);
    mmio_w32(m, 0x8500, 0);
    d.queue[kCpFence / 4 + 64] = 0;
    mmio_w32(m, 0x8504, 0);
    Commands c{d};
    c.packet(0x44, 6); // ME_INITIALIZE, eight contexts
    c.emit(1);
    c.emit(0);
    c.emit(7);
    c.emit(1u << 16);
    c.emit(0);
    c.emit(0);
    if (!c.post()) return false;
    mmio_w32(m, kMe, 0xff);
    for (unsigned i = 0; i < 10000; ++i) (void)mmio_r32(m, kRptr);
    c.emit(pm4_type0(0x8504, 1));
    c.emit(0x12345678);
    c.set(0x8500, 0x6770abcd);
    if (!c.post()) return false;
    for (unsigned i = 0; i < 200000; ++i)
        if (mmio_r32(m, 0x8500) == 0x6770abcd) break;
    if (mmio_r32(m, 0x8500) != 0x6770abcd || mmio_r32(m, 0x8504) != 0x12345678) {
        mmio_w32(m, kMe, kHalt);
        d.graphics = "scratch-failed";
        return false;
    }
    if (!c.finish()) return false;
    d.graphics = "ready";
    return true;
}

} // namespace fb::juniper
