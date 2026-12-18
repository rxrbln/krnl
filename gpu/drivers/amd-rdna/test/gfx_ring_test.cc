// Host CP packet and ring lifecycle checks. Link against rdna_gfx_ring.cc.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "abi/endian.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_gfx_ring.h"
#include <cassert>
#include <cstdio>

namespace fb::rdna {
namespace {
alignas(4096) uint32_t vram[327680];
uint32_t mmio[0x10000], commands[kGfxMaxDwords];
uint64_t consumed, bells[256];
uint32_t count, waits;
bool stalled, writing;

// Per generation: CP register map, RB0_CNTL and the reference FNV-1a over
// the clear-state preamble built from AMD's clearstate_gfx10/11.h extents.
struct Gen {
    Isa isa;
    Regs regs;
    uint32_t control, words, hash;
    bool set_base;
    // Absolute MMIO dword offsets of the queue state: RB0 or gfx HQD.
    uint32_t base, base_hi, cntl, active, report, rptr;
};
const Gen* gen;

void consume(const Device& d) {
    auto addr = [&](uint32_t reg) { return d.read(reg) | (uint64_t{d.read(reg + 1)} << 32); };
    const bool gfx11 = gen->isa == Isa::kGfx11;
    const uint32_t bytes = gfx11 ? 65536 : 1048576;
    const uint64_t end = gfx11 ? abi::le64_to_cpu(bells[0x8b]) : addr(0x3054);
    assert(end > consumed && end - consumed < bytes / 4 && !(end & 255));
    const uint64_t ring = (d.read(gen->base) | (uint64_t{d.read(gen->base_hi)} << 32)) << 8;
    assert(ring == d.mc + sizeof(vram) - bytes - 8192);
    const Regs& r = gen->regs;
    assert(d.read(gen->cntl) == gen->control && d.read(gen->active) == 1 && !(d.read(r.me_cntl) & r.me_halt));
    assert(addr(gen->report) == ring + bytes && addr(0x30eb) == ring + bytes + 128);
    assert(addr(r.csib) == ring + bytes + 4096 && d.read(r.csib + 2) == gen->words);
    assert(!d.read(0x3051) && d.read(0x30ae) == 7 && d.read(0x304b) == 1);
    if (gfx11) {
        // Doorbell at GFX_RING0, the MQD image mirrors the HQD registers.
        assert(d.read(0x30ed) == (0x458u | 1u << 30) && d.read(0x305a) == 0x458 && d.read(0x305b) == 0xffc);
        assert(!addr(0x3054) && !d.read(0x31a0) && addr(0x30de) == ring + 67584);
        assert(d.read(0x30fa) == 0x100 && d.read(0x30e5) == 0xa01 && !addr(0x30f1));
        const uint32_t* mqd = vram + (ring + 67584 - d.mc) / 4 + 128;
        for (uint32_t i = 0; i <= 0x1c; ++i) assert(abi::le32_to_cpu(mqd[i]) == d.read(0x30de + i) || i == 0x0a || i == 0x13);
    } else {
        assert(!d.read(0x30ed));
    }
    auto* p = vram + (ring - d.mc) / 4;
    auto take = [&] {
        assert(consumed < end);
        return abi::le32_to_cpu(p[consumed++ & (bytes / 4 - 1)]);
    };
    if (!consumed) {
        // Clear-state register extents and PM4 preamble, zero tile steering.
        uint32_t hash = 2166136261u;
        for (unsigned i = 0; i < gen->words; ++i) {
            const auto word = take();
            assert(word == abi::le32_to_cpu(p[(bytes + 4096) / 4 + i]));
            hash = (hash ^ word) * 16777619u;
        }
        assert(hash == gen->hash);
        if (gen->set_base) assert(take() == 0xc0021100 && take() == 3 && take() == 0x8000 && take() == 0x8000);
    } else {
        assert(take() == 0xc0065800);
        consumed += 6;
        assert(take() == 0xc3b1);
        assert(take() == 0xc0004200 && take() == 0);
        if (!writing) assert(take() == 0xc0001200 && take() == 0);
        for (uint32_t i = 0; i < count; ++i) assert(take() == commands[i]);
    }
    if (consumed + 8 != end) {
        const uint32_t nop = take();
        assert((nop & 0xc000ffff) == 0xc0001000);
        consumed += ((nop >> 16) & 0x3fff) + 1;
    }
    assert(consumed + 8 == end && take() == 0xc0064900);
    assert(take() == 0x0670f514 && take() == (1u << 29));
    uint64_t fence = take();
    fence |= uint64_t{take()} << 32;
    assert(fence == ring + bytes + 256);
    assert(take() == static_cast<uint32_t>(end) && take() == 0 && take() == 0 && consumed == end);
    vram[(fence - d.mc) / 4] = abi::cpu_to_le32(static_cast<uint32_t>(end));
    d.write(gen->rptr, static_cast<uint32_t>(end) & (bytes / 4 - 1));
}

void test(const Gen& g) {
    gen = &g;
    consumed = 0, waits = 0, stalled = false;
    for (auto& v : vram) v = 0;
    for (auto& v : mmio) v = 0;
    const Regs& rg = g.regs;
    const uint32_t grbm = rg.grbm_gfx_cntl, me = rg.me_cntl, mec = rg.mec_cntl, csib = rg.csib + 2;
    Device d{};
    d.isa = g.isa;
    d.regs = g.regs;
    d.vram = reinterpret_cast<uintptr_t>(vram);
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.mc = 0x123400000000ull;
    d.floor = 4096;
    for (auto& b : bells) b = 0;
    d.doorbell = reinterpret_cast<uintptr_t>(bells);
    d.doorbell_bytes = sizeof(bells);
    d.bytes = sizeof(vram);
    d.write(grbm, 4); // keep the MEC selected outside the ring
    d.write(mec, 0x1234);
    GfxRing r;
    assert(!gfx_ring_init(d, r)); // ME active
    d.write(me, 0x15000000);
    d.write(0x31a1, 1);
    assert(!gfx_ring_init(d, r)); // foreign pipe 1
    d.write(0x31a1, 0);
    d.write(g.active, 1);
    assert(!gfx_ring_init(d, r)); // foreign pipe 0
    d.write(g.active, 0);
    d.write(csib, g.words);
    assert(!gfx_ring_init(d, r)); // foreign RLC IB
    d.write(csib, 0);
    d.isa = Isa::kGfx101;
    assert(!gfx_ring_init(d, r) && d.bytes == sizeof(vram) && d.read(grbm) == 4);
    d.isa = g.isa;
    assert(gfx_ring_init(d, r) && r.ready && r.wptr == 1024);
    assert(!gfx_ring_init(d, r));
    assert(!gfx_ring_submit(d, r, nullptr, 1) && !gfx_ring_submit(d, r, commands, 0));
    assert(!gfx_ring_submit(d, r, commands, kGfxMaxDwords + 1));
    for (unsigned i = 0; i < 200; ++i) {
        count = i == 0 ? 235 : i == 1 ? 236 : i == 2 ? kGfxMaxDwords : i * 71 % kGfxMaxDwords + 2;
        commands[0] = 0xc0001000 | ((count - 2) << 16);
        for (unsigned j = 1; j < count; ++j) commands[j] = i * 256 + j;
        assert(gfx_ring_submit(d, r, commands, count) && r.wptr == consumed);
    }
    if (g.isa == Isa::kGfx103) {
        d.base.pixels = vram + 256;
        d.base.vram_bytes = 4096;
        const uint8_t data[] = {1, 2, 3, 4, 5, 6, 7, 8};
        assert(!gfx_ring_write(d, r, 4092, data, 8));
        assert(!gfx_ring_write(d, r, 1, data, 8));
        assert(!gfx_ring_write(d, r, 0, data, 3));
        writing = true;
        count = 6;
        commands[0] = 0xc0043700;
        commands[1] = 0x100500;
        commands[2] = 1024 + 4096 - 8;
        commands[3] = 0x1234;
        commands[4] = 0x04030201;
        commands[5] = 0x08070605;
        assert(gfx_ring_write(d, r, 4088, data, 8) && r.overlaps(4095, 1));
        assert(!r.overlaps(0, 4088) && r.queued_writes == 1);
        assert(gfx_ring_wait_idle(d, r) && !r.overlaps(4095, 1));
        writing = false;
        DrawBatch batch{100, 200, 256, 64, 64, 1};
        count = 6;
        commands[0] = commands[4] = 0xc0001000;
        commands[2] = 0xc0001200; // Second draw's CLEAR_STATE
        commands[1] = commands[3] = commands[5] = 0;
        assert(gfx_ring_submit_async(d, r, commands, 2, true, &batch));
        r.track(100, 64);
        r.track(164, 16);
        assert(!r.overlaps(0, 100) && !r.overlaps(180, 1));
        assert(r.overlaps(99, 2) && r.overlaps(179, 1));
        assert(gfx_ring_submit_async(d, r, commands + 4, 2, true, &batch));
        assert(r.pending_end && r.wptr == consumed);
        for (unsigned i = 0; i < 128; ++i) r.track(256 + 2 * i, 1);
        assert(r.overlaps(0, 1)); // Table full, wait even for unrelated writes.
        assert(gfx_ring_wait_idle(d, r) && r.wptr == consumed);
        assert(!r.pending_end && !r.overlaps(100, 64) && r.draw_batches == 1);
    }
    consumed = r.wptr = (1ull << 32) - 256;
    count = 2;
    commands[0] = 0xc0001000;
    assert(gfx_ring_submit(d, r, commands, count) && consumed == (1ull << 32));
    gfx_ring_stop(d, r);
    assert(!r.ready && d.read(me) == 0x15000000 && !d.read(g.active) && !d.read(csib));
    assert(d.read(grbm) == 4 && d.read(mec) == 0x1234);
    // A new service can restore an empty matching ring, never a live one.
    r = {};
    d.bytes = sizeof(vram);
    d.write(g.active, 1);
    d.write(g.rptr, 64);
    assert(!gfx_ring_init(d, r));
    d.write(g.rptr, 0);
    consumed = 0;
    assert(gfx_ring_init(d, r));
    stalled = true;
    assert(!gfx_ring_submit(d, r, commands, count) && !r.ready && r.rptr == 1024);
    assert(!gfx_ring_submit(d, r, commands, count) && !gfx_ring_init(d, r));
    assert(d.read(me) == 0x15000000 && d.read(grbm) == 4 && d.read(mec) == 0x1234);
    // The CP may consume all command words and stall at EOP. An empty
    // ring is insufficient evidence of completion for a new server.
    d.write(g.rptr, g.isa == Isa::kGfx11 ? static_cast<uint32_t>(abi::le64_to_cpu(bells[0x8b])) : d.read(0x3054));
    d.bytes = sizeof(vram);
    GfxRing replacement;
    assert(!gfx_ring_init(d, replacement) && d.bytes == sizeof(vram));
    assert(waits == 2);
}
} // namespace

void Device::delay(uint32_t us) const {
    if (us == 10 && !stalled) consume(*this);
}

bool Device::wait(uint32_t reg, uint32_t mask, uint32_t value, uint32_t timeout) const {
    assert(reg == 0x21a0 && timeout);
    if (!(read(gen->regs.me_cntl) & gen->regs.me_halt)) return true; // GFX11 unhalt, CP idle
    assert(read(gen->regs.me_cntl) == 0x15000000);
    ++waits;
    return (read(reg) & mask) == value;
}
} // namespace fb::rdna

int main() {
    using namespace fb::rdna;
    test({Isa::kGfx103, gc103_regs(), 0xf11, 949, 0xa01d4f52, true, 0x3040, 0x30b1, 0x3041, 0x31a0, 0x3043, 0x21c0});
    test({Isa::kGfx11, gc11_regs(0x1260, 0xa000, 0x14, 0xd20, 0x10400, 0x16000), 0x20000b0d, 960, 0x914d9892,
          false, 0x30e6, 0x30e7, 0x30ef, 0x30e0, 0x30e9, 0x30e8});
    std::puts("RDNA graphics ring tests passed");
}
