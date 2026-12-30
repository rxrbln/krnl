// Host PM4 test. Link rdna_queue.cc with this file instead of rdna_device.cc.
// SPDX-License-Identifier: GPL-2.0-only

#include "host_alloc.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_queue.h"
#include "abi/endian.h"
#include <assert.h>
#include <cstdio>

namespace fb::rdna {
namespace {
uint32_t mmio[0x10000];
alignas(4096) uint32_t vram[16384];
uint64_t bells[4];
uint64_t consumed;
uint32_t dispatches, reset_attempts;
bool stalled;
QueueDispatch args;

void check_reg(uint32_t reg, uint32_t value, Isa isa) {
    switch (reg) {
    case 0x207: case 0x208: case 0x209: assert(value == args.local[reg - 0x207]); break;
    case 0x20c: assert(value == static_cast<uint32_t>(args.shader >> 8)); break;
    case 0x20d: assert(value == args.shader >> 40); break;
    case 0x212:
        // 17 VGPRs need 32 on RDNA2 and Navi 33, 24 on RDNA1.
        assert((value & 63) == (isa == Isa::kGfx101 ? 2u : 3u));
        assert(value & (1u << 29)); // WGP
        break;
    case 0x213:
        assert((value & 0x1ffe) == ((args.user_count << 1) | 0x1380));
        assert((value >> 15) == (isa == Isa::kGfx101 ? 1u : 2u)); // 512 bytes LDS
        break;
    case 0x215: assert(value == (1u << 22)); break;
    case 0x228: assert(value == 0); break;
    default:
        assert(reg >= 0x240 && reg - 0x240 < args.user_count);
        assert(value == args.user[reg - 0x240]);
    }
}

void consume(const Device& d, uint64_t wptr) {
    assert(wptr == consumed + 64);
    const auto pair = [&](uint32_t lo) { return d.read(lo) | (uint64_t{d.read(lo + 1)} << 32); };
    const uint64_t ring = pair(0x3211) << 8;
    assert(ring >= d.mc && ring - d.mc <= sizeof(vram) - 12288);
    assert(pair(0x3209) == ring + 4096);
    assert((pair(0x322e) << 8) == ring + 8192);
    assert((d.read(0x321a) & 0xf000003f) == 0xd0000009);
    assert(d.read(0x3218) == 0x40000018 && d.read(0x320b) == 1 && d.read(0x320c) == 0);
    assert(d.read(0x320d) == (is_gfx11_plus(d.isa) ? 0x0be05501u : 0x5301u));
    const auto* slot = vram + (ring - d.mc) / 4 + (consumed % 1024);
    uint32_t written = 0;
    bool acquired = false, dispatched = false;
    for (uint32_t n = 0; n < 64;) {
        auto take = [&]() { assert(n < 64); return abi::le32_to_cpu(slot[n++]); };
        const uint32_t header = take(), len = ((header >> 16) & 0x3fff) + 1;
        assert((header >> 30) == 3 && len <= 64 - n);
        const uint32_t end = n + len;
        switch ((header >> 8) & 255) {
        case 0x10: n = end; break;
        case 0x58:
            assert(n == 1 && len == 7);
            assert(abi::le32_to_cpu(slot[end - 1]) == 0xc3b1);
            acquired = true;
            n = end;
            break;
        case 0x76: {
            assert(acquired && !dispatched && len >= 2 && (header & 0xff) == 2);
            uint32_t reg = take();
            while (n < end) {
                check_reg(reg++, take(), d.isa);
                ++written;
            }
            break;
        }
        case 0x15:
            assert(header == 0xc0031502 && written == args.user_count + 9);
            for (uint32_t count : args.groups) assert(take() == count);
            assert(take() == 0x8045);
            dispatched = true;
            ++dispatches;
            break;
        case 0x49: {
            assert(end == 64 && len == 7 && dispatched == (consumed != 0));
            assert((take() & 0x200fff) == 0x200514);
            assert(take() == (1u << 29));
            uint64_t fence = take();
            fence |= uint64_t{take()} << 32;
            assert(fence >= ring + 10240 && fence < ring + 12288 && !(fence & 3));
            assert(take() == static_cast<uint32_t>(wptr));
            assert(take() == 0 && take() == 0);
            vram[(fence - d.mc) / 4] = abi::cpu_to_le32(static_cast<uint32_t>(wptr));
            break;
        }
        default: assert(false);
        }
        assert(n == end);
    }
    consumed = wptr;
}

// The register map keeps the Navi 1x/2x absolute offsets of the former constants.
constexpr Regs kNavi2x = gc103_regs();
static_assert(kNavi2x.grbm_gfx_cntl == 0x2022 && kNavi2x.sh_mem_config == 0x230d && kNavi2x.doorbell_aper == 0xde0);
static_assert(kNavi2x.mec_cntl == 0x21b5 && kNavi2x.me_cntl == 0x21b6 && gc101_regs().mec_cntl == 0x208d);
static_assert(kNavi2x.mec_halt == 0x50000000 && kNavi2x.mec_halted == 0x50000000 && kNavi2x.me_halt == 0x15000000);
static_assert(kNavi2x.fb_base == 0x295c && kNavi2x.fb_top == 0x295d && kNavi2x.fb_offset == 0x2947);
static_assert(kNavi2x.sys_low == 0x2961 && kNavi2x.sys_high == 0x2962 && kNavi2x.context0 == 0x285c);
static_assert(kNavi2x.cp_stat == 0x21a0 && kNavi2x.rlc_boot == 0xee8d && kNavi2x.memsize == 0xde3);
static_assert(kNavi2x.hdp_invalidate == 0xff1 && kNavi2x.hdp_flush == 0xe17 && kNavi2x.psp == 0x16040);
static_assert(kNavi2x.gb_addr_config == 0x263e && kNavi2x.cp(0x1dfc) == 0x305c && kNavi2x.cp(0x1fdf) == 0x323f);
static_assert(kNavi2x.csib == 0xeca2 && !kNavi2x.s2a_doorbell && !kNavi2x.gc1);

void exercise(Isa isa) {
    for (auto& v : mmio) v = 0;
    consumed = bells[3] = 0;
    stalled = false;
    dispatches = reset_attempts = 0;
    Device d{};
    d.isa = isa;
    d.regs = isa == Isa::kGfx101 ? gc101_regs() : isa == Isa::kGfx103 ? gc103_regs()
             : isa == Isa::kGfx11 ? gc11_regs(0x1260, 0xa000, 0x14, 0xd20, 0x10400, 0x16000)
                                  : gc12_regs(0x1260, 0xa000, 0x14, 0xd20, 0x10400, 0x16000);
    const uint32_t grbm = d.regs.grbm_gfx_cntl;
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.vram = reinterpret_cast<uintptr_t>(vram);
    d.doorbell = reinterpret_cast<uintptr_t>(bells);
    d.mc = 0x123400000000ull;
    d.bytes = sizeof(vram);
    d.floor = 4096;
    d.write(grbm, 2);
    Queue q{};
    queue_stop(d, q);
    assert(!queue_init(d, q) && !q.offset);
    d.doorbell_bytes = sizeof(bells);
    d.write(0x320b, 1);
    assert(!queue_init(d, q) && d.read(grbm) == 2 && !q.offset);
    d.write(0x320b, 0);
    if (isa != Isa::kGfx101) {
        stalled = true;
        Queue silent{};
        assert(!queue_init(d, silent) && !silent.ready && reset_attempts == 1);
        assert(!queue_init(d, silent) && reset_attempts == 1);
        // Simulate cold reset with the timed-out allocation still reserved.
        d.write(0x320b, 0);
        bells[3] = 0;
        stalled = false;
        reset_attempts = 0;
    }
    assert(queue_init(d, q) && consumed == 64 && q.ready && d.read(grbm) == 2);
    assert(!queue_init(d, q));
    // A replacement service may recover only a drained, halted queue at
    // its own address. Preserve live work and refuse a foreign MQD.
    queue_stop(d, q);
    assert(reset_attempts == 1);
    reset_attempts = 0;
    d.bytes = q.offset + 12288;
    q = {};
    d.write(0x3213, 64);
    assert(!queue_init(d, q) && !q.offset);
    d.write(0x323f, 64);
    const uint32_t mqd = d.read(0x3209);
    d.write(0x3209, mqd + 4096);
    assert(!queue_init(d, q) && !q.offset);
    d.write(0x3209, mqd);
    consumed = bells[3] = 0;
    assert(queue_init(d, q) && q.ready && consumed == 64);
    args = {d.mc + d.alloc(512, 256), {7, 2, 1}, {32, 2, 2}, {}, 8, 17, 512};
    for (unsigned i = 0; i < 16; ++i) args.user[i] = 7 * i + 3;
    auto reject = [&](QueueDispatch bad) {
        assert(!queue_dispatch(d, q, bad) && q.ready && q.wptr == 64);
    };
    auto bad = args;
    bad.user_count = 17; reject(bad);
    bad = args; bad.groups[1] = 65536; reject(bad);
    bad = args; bad.local[2] = 17; reject(bad);
    bad = args; bad.shader += 4; reject(bad);
    bad = args; bad.lds_bytes = 65537; reject(bad);
    bad = args; bad.local[2] = 16; bad.vgprs = 129; reject(bad);
    for (unsigned i = 0; i < 48; ++i) {
        args.user_count = (i % 3) * 8;
        assert(queue_dispatch(d, q, args) && dispatches == i + 1 && consumed == q.wptr);
    }
    consumed = q.wptr = (1ull << 32) - 64;
    assert(queue_dispatch(d, q, args) && consumed == (1ull << 32));
    if (isa == Isa::kGfx101) {
        queue_stop(d, q);
    } else {
        stalled = true;
        assert(!queue_dispatch(d, q, args));
    }
    queue_stop(d, q);
    assert(!q.ready && reset_attempts == 1 && d.read(grbm) == 2);
    assert(!queue_dispatch(d, q, args) && reset_attempts == 1);
    assert(d.read(d.regs.mec_cntl) == d.regs.mec_halt);
}
} // namespace

void Device::delay(uint32_t) const {
    const uint64_t next = abi::le64_to_cpu(bells[3]);
    if (!stalled && consumed != next) consume(*this, next);
}

bool Device::wait(uint32_t dw, uint32_t mask, uint32_t value, uint32_t) const {
    assert(dw == 0x320b && mask == 1 && !value && read(0x3221) == (stalled ? 2u : 1u));
    ++reset_attempts;
    return !stalled;
}
} // namespace fb::rdna

int main() {
    using namespace fb::rdna;
    exercise(Isa::kGfx101);
    exercise(Isa::kGfx103);
    exercise(Isa::kGfx11);
    exercise(Isa::kGfx12);
    std::puts("RDNA queue tests passed");
}
