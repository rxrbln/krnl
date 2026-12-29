// Renoir GC 9.3 graphics CP, VMID 0, batched MMIO RB0 submissions.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/renoir_cp.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/common/pm4.h"

namespace fb::rdna {
namespace {
// Dword indices including Renoir GC segment bases 0x2000 and 0xa000.
constexpr uint32_t kSelect = 0x2022, kStat = 0x21a0, kMe = 0x21b6, kHalt = 0x15000000;
constexpr uint32_t kRptr = 0x21c0, kDelay = 0x21c1, kBase = 0x3040, kControl = 0x3041;
constexpr uint32_t kReport = 0x3043, kPoll = 0x3046, kDevice = 0x304b;
constexpr uint32_t kVmid = 0x3051, kWptr = 0x3054, kDoorbell = 0x3059, kActive = 0x3069;
constexpr uint32_t kMaxContext = 0x30ae, kBaseHi = 0x30b1, kScratch = 0xc040;
constexpr uint32_t kRlc = 0xec00, kClockGate = 0xec49, kCsib = 0xeca2;

// Ring size in 8-byte units, followed by separate writeback and RLC pages.
constexpr uint32_t kOrder = 13, kWords = 2u << kOrder, kAlign = 256;
constexpr uint32_t kReadback = kWords * 4, kWriteback = kReadback + 128, kFence = kReadback + 256;
constexpr uint32_t kClear = kReadback + 4096, kBytes = kClear + 4096;
// One batch per fence. Include the largest possible NOP pad at each
// doorbell and reserve room for the metadata flushes, ZPASS_DONE and RELEASE_MEM.
constexpr uint32_t kMaxKicks = kRenoirMaxDwords / kRenoirPushWords + 1;
static_assert(kRenoirMaxDwords + kMaxKicks * (kAlign + 1) + 16 < kWords);

struct Ring {
    const char* state = "off";
    volatile uint32_t* cpu = nullptr;
    uint64_t mc = 0, wp = 0;
    uint32_t pending = 0;
    uint32_t seq = 0, rp = 0, status = 0, me = 0, scratch = 0;
    bool started = false;
    uint32_t saved_addr = 0, saved_read = 0;

    void put(uint32_t x) { cpu[wp++ & (kWords - 1)] = abi::cpu_to_le32(x); }
    void pad(uint32_t tail) {
        uint32_t count = static_cast<uint32_t>(0 - wp - tail) & (kAlign - 1);
        if (count == 1) count += kAlign;
        if (!count) return;
        put(pm4_type3(kPm4Nop, count - 1));
        while (--count) put(0);
    }
    void kick(Device& d) {
        cpu[kWriteback / 4] = abi::cpu_to_le32(static_cast<uint32_t>(wp));
        cpu[kWriteback / 4 + 1] = abi::cpu_to_le32(static_cast<uint32_t>(wp >> 32));
        d.flush();
        d.write(kWptr, static_cast<uint32_t>(wp));
        d.write(kWptr + 1, static_cast<uint32_t>(wp >> 32));
    }
} cp;

// GFX9 clearstate_gfx9.h register extents, including holes. Reset all
// per-context targets on startup, even across a gpu-srv restart.
constexpr uint32_t initial(uint32_t n) {
    constexpr uint32_t tl = 1u << 31, br = 0x40004000, one = 0x3f800000;
    if (n >= 0x094 && n < 0x0b4) return (n & 1) ? br : tl;
    if (n >= 0x0b4 && n < 0x0d4) return (n & 1) ? one : 0;
    switch (n) {
    case 0x00d: case 0x082: case 0x091: // scissors
    case 0x085: case 0x087: case 0x089: case 0x08b: return br;
    case 0x081: case 0x090: return tl;
    case 0x083: return 0xffff;
    case 0x08c: return 0xaa99aaaa;
    case 0x08e: case 0x08f: case 0x30e: case 0x30f: return ~0u; // target, shader and AA masks
    case 0x10c: case 0x10d: return 1u << 24;
    case 0x1b6: return 2;
    case 0x204: return 0x90000;
    case 0x205: return 4;
    case 0x295: return 256;
    case 0x296: return 128;
    case 0x297: return 2;
    case 0x2f7: return 0x1000;
    case 0x2f9: return 5;
    case 0x2fa: case 0x2fb: case 0x2fc: case 0x2fd: return one;
    case 0x311: return 3;
    case 0x316: return 30;
    case 0x317: return 32;
    default: return 0;
    }
}

uint32_t clear_state(volatile uint32_t* data) {
    struct Span { uint16_t first, count; };
    static constexpr Span spans[] = {{0, 212}, {0xd6, 282}, {0x1f5, 4}, {0x200, 157},
                                     {0x2a0, 2}, {0x2a3, 1}, {0x2a5, 66}, {0x2f5, 155}};
    static_assert([] {
        uint32_t len = 9;
        for (const auto& span : spans) len += 2 + span.count;
        return len <= (kBytes - kClear) / 4;
    }());
    uint32_t count = 0;
    auto put = [&](uint32_t v) { data[count++] = abi::cpu_to_le32(v); };
    put(pm4_type3(0x4a, 1)); put(2u << 28); // BEGIN_CLEAR_STATE
    put(pm4_type3(0x28, 2)); put(1u << 31); put(1u << 31); // CONTEXT_CONTROL
    for (const auto& span : spans) {
        put(pm4_type3(kPm4SetContextReg, span.count + 1));
        put(span.first);
        for (uint32_t i = 0; i < span.count; ++i) put(initial(span.first + i));
    }
    put(pm4_type3(0x4a, 1)); put(3u << 28);
    put(pm4_type3(0x12, 1)); put(0);
    return count;
}

bool fence(Device& d) {
    // RELEASE_MEM, CACHE_FLUSH_AND_INV_TS_EVENT at EOP. Write back L2,
    // invalidate L1/L2 and metadata, write a 32-bit sequence without IRQ.
    // Retire both metadata caches before exposing the surfaces. On
    // GFX9 a ZPASS_DONE must immediately precede the timestamp event.
    // Keep its per-RB counters separate from the fence and RPTR.
    cp.pad(16);
    cp.put(pm4_type3(kPm4EventWrite, 1)); cp.put(46); // FLUSH_AND_INV_CB_META
    cp.put(pm4_type3(kPm4EventWrite, 1)); cp.put(44); // FLUSH_AND_INV_DB_META
    cp.put(pm4_type3(kPm4EventWrite, 3)); cp.put(21 | (1u << 8));
    const uint64_t scratch = cp.mc + kReadback + 512;
    cp.put(static_cast<uint32_t>(scratch)); cp.put(static_cast<uint32_t>(scratch >> 32));
    cp.put(pm4_type3(0x49, 7));
    cp.put(0x14 | (5u << 8) | (7u << 15) | (1u << 21));
    cp.put(1u << 29);
    cp.put(static_cast<uint32_t>(cp.mc + kFence));
    cp.put(static_cast<uint32_t>((cp.mc + kFence) >> 32));
    cp.put(++cp.seq); cp.put(0); cp.put(0);
    cp.kick(d);
    const uint64_t start = usr::clock_us(*d.ring);
    for (unsigned i = 0; i < 1000000; ++i) {
        if (abi::le32_to_cpu(cp.cpu[kFence / 4]) == cp.seq) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            return true;
        }
        if (!(i & 255) && usr::clock_us(*d.ring) - start >= 100000) break;
    }
    return false;
}

bool smoke(Device& d, uint32_t count) {
    // Test packet fetch independently of the EOP writeback path.
    cp.state = "preamble";
    for (uint32_t i = 0; i < count; ++i) cp.put(abi::le32_to_cpu(cp.cpu[kClear / 4 + i]));
    cp.put(pm4_type3(kPm4SetBase, 3)); cp.put(3); cp.put(0x8000); cp.put(0x8000); // CE partition
    cp.put(pm4_type3(kPm4SetUconfigReg, 2)); cp.put((2u << 28) | 0x243); cp.put(0); // VGT_INDEX_TYPE
    cp.state = "scratch";
    constexpr uint32_t marker = 0x9c09abcd;
    const uint32_t old = d.read(kScratch);
    d.write(kScratch, ~marker);
    cp.put(pm4_type3(kPm4SetUconfigReg, 2)); cp.put(kScratch - 0xc000); cp.put(marker);
    cp.pad(0);
    cp.kick(d);
    const bool ok = d.wait(kScratch, ~0u, marker, 50000);
    cp.scratch = d.read(kScratch);
    d.write(kScratch, old);
    if (!ok) return false;
    cp.state = "fence";
    return fence(d);
}
} // namespace

bool renoir_cp_start(Device& d) {
    if (!cp.started && cp.cpu && d.bytes >= kBytes && cp.mc == d.mc + d.floor &&
        ((d.bytes - kBytes) & ~4095u) == d.floor) cp = Ring{};
    if (cp.started || cp.cpu || !d.mmio || !d.vram || !d.ring || (d.mc & 4095) ||
        d.mc > (1ull << 48) - d.bytes || sizeof(uintptr_t) < 8) return false;
    cp.state = "busy";
    // Only reset a halted ring with our own RB0 and clear-state addresses.
    // Resetting CP alone can leave stale graphics state after service reload.
    const uint64_t expected = d.mc + ((d.bytes - kBytes) & ~4095u);
    if (d.read(kBase) == static_cast<uint32_t>(expected >> 8) && d.read(kBaseHi) == expected >> 40 &&
        (d.read(kMe) & kHalt) == kHalt && (d.read(0x208d) & 0x50000000) == 0x50000000 &&
        d.read(kCsib) == static_cast<uint32_t>(expected + kClear) && (d.read(kStat) || d.read(kRptr) || !d.read(kActive))) {
        cp.state = "reset";
        d.write(kRlc, d.read(kRlc) & ~1u);
        d.delay(50);
        const uint32_t saved = d.read(0x2008);
        d.write(0x2008, saved | 0x10001u);
        (void)d.read(0x2008);
        d.delay(50);
        d.write(0x2008, saved);
        (void)d.read(0x2008);
        d.delay(50);
        if (!d.wait(kStat, ~0u, 0, 50000)) return false;
        d.write(kActive, 0);
        d.write(kCsib + 2, 0);
    }
    cp.me = d.read(kMe);
    cp.status = d.read(kStat);
    // RB0_ACTIVE and RLC_ENABLE both reset to 1 on Renoir. Check for
    // programmed bases and live firmware work before claiming the queue.
    if (cp.me == ~0u || (cp.me & kHalt) != kHalt || cp.status || d.read(kSelect) ||
        d.read(kCsib + 2) || ((d.read(kActive) & 1) && ((d.read(kBase) && d.read(kBase) != 0xfedcbaefu) || d.read(kBaseHi)))) return false;
    cp.state = "no-vram";
    const uint32_t off = d.alloc(kBytes, 4096);
    if (!off) return false;
    cp.cpu = reinterpret_cast<volatile uint32_t*>(d.vram + off);
    cp.mc = d.mc + off;
    for (uint32_t i = 0; i < kBytes / 4; ++i) cp.cpu[i] = 0;
    const uint32_t count = clear_state(cp.cpu + kClear / 4);
    d.flush();

    d.write(0x2000, d.read(0x2000) | 0xffu); // GRBM read timeout
    d.write(0x230d, 3u << 3); // SH_MEM_CONFIG, unaligned mode
    d.write(0x230a, 0); // SH_MEM_BASES, VMID 0
    const uint32_t rlc = d.read(kRlc);
    d.write(kRlc, rlc & ~1u);
    d.delay(50);
    d.write(kClockGate, 0);
    // Only change the known firmware layout while the RLC and graphics
    // queue are stopped. Both address generators must agree for HTILE.
    cp.saved_addr = d.read(kGbAddrConfig);
    cp.saved_read = d.read(kGbAddrConfigRead);
    if (cp.saved_addr == 0x24000011) {
        d.write(kGbAddrConfig, kRenoirGeometry);
        d.write(kGbAddrConfigRead, kRenoirGeometry);
        (void)d.read(kGbAddrConfig);
    }
    d.write(kCsib + 1, static_cast<uint32_t>((cp.mc + kClear) >> 32));
    d.write(kCsib, static_cast<uint32_t>(cp.mc + kClear));
    d.write(kCsib + 2, count);
    d.write(0xec71, d.read(0xec71) | 15u); // RLC_SPM_MC_CNTL, reserve VMID 15
    d.write(kRlc, rlc | 1u);
    d.delay(50);

    d.write(kActive, 0);
    // Start MEC before RB0. With MEC halted the PFP stalls on the first packet.
    d.write(0x208d, 0);
    d.delay(100);
    d.write(kDelay, 0);
    d.write(kVmid, 0);
    d.write(kDoorbell, 0);
    constexpr uint32_t control = kOrder | ((kOrder - 2) << 8);
    d.write(kControl, control);
    d.write(kWptr, 0);
    d.write(kWptr + 1, 0);
    auto address = [&](uint32_t reg, uint64_t addr) {
        d.write(reg, static_cast<uint32_t>(addr));
        d.write(reg + 1, static_cast<uint32_t>(addr >> 32));
    };
    address(kReport, cp.mc + kReadback);
    address(kPoll, cp.mc + kWriteback);
    d.delay(1000);
    d.write(kControl, control);
    d.write(kBase, static_cast<uint32_t>(cp.mc >> 8));
    d.write(kBaseHi, static_cast<uint32_t>(cp.mc >> 40));
    d.write(kActive, 1);
    d.write(kMaxContext, 7);
    d.write(kDevice, 1);
    d.write(kMe, cp.me | 0x150);
    d.delay(50);
    d.write(kMe, cp.me & ~kHalt);
    d.delay(50);
    cp.started = true;
    if (!smoke(d, count)) {
        renoir_cp_stop(d);
        return false;
    }
    cp.state = "ready";
    return true;
}

void renoir_cp_stop(Device& d) {
    if (!cp.started) return;
    cp.started = false;
    cp.rp = d.read(kRptr);
    cp.status = d.read(kStat);
    d.write(kMe, d.read(kMe) | kHalt);
    d.write(0x208d, 0x50000000);
    d.delay(50);
    if (!d.wait(kStat, ~0u, 0, 50000)) {
        d.base.hw_lost = true;
        return;
    }
    d.write(kActive, 0);
    d.write(kRlc, d.read(kRlc) & ~1u);
    d.delay(50);
    d.write(kCsib + 2, 0);
    if (cp.saved_addr == 0x24000011) {
        d.write(kGbAddrConfig, cp.saved_addr);
        d.write(kGbAddrConfigRead, cp.saved_read);
    }
}

bool renoir_cp_push(Device& d, const uint32_t* pm4, uint32_t count) {
    if (!cp.started || !pm4 || count < kRenoirPushWords || count > kRenoirMaxDwords - cp.pending) return false;
    for (uint32_t i = 0; i < count; ++i) cp.put(pm4[i]);
    cp.pending += count;
    cp.pad(0);
    cp.kick(d);
    return true;
}
bool renoir_cp_submit(Device& d, const uint32_t* pm4, uint32_t count) {
    if (!cp.started || !pm4 || count > kRenoirMaxDwords - cp.pending) return false;
    for (uint32_t i = 0; i < count; ++i) cp.put(pm4[i]);
    cp.pending = 0;
    if (fence(d)) return true;
    cp.state = "timeout";
    d.base.hw_lost = true;
    renoir_cp_stop(d);
    return false;
}

void renoir_cp_status(Device& d, gpu::Vec<char>& out) {
    auto text = [&](const char* s) { while (*s) (void)out.push(*s++); };
    auto hex = [&](const char* key, uint32_t v) {
        text(key);
        for (int n = 28; n >= 0; n -= 4) (void)out.push("0123456789abcdef"[v >> n & 15u]);
    };
    text(" cp="); text(cp.state);
    hex(" cp_rp=", cp.started ? d.read(kRptr) : cp.rp);
    hex(" cp_wp=", static_cast<uint32_t>(cp.wp));
    hex(" cp_status=", cp.started ? d.read(kStat) : cp.status);
    hex(" cp_scratch=", cp.scratch);
    hex(" cp_fence=", cp.cpu ? abi::le32_to_cpu(cp.cpu[kFence / 4]) : 0);
}
} // namespace fb::rdna
