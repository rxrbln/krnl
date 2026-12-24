// Host test of the NVMe driver against a controller that answers late, out of order, never, or with a stale completion
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -Iinclude -Iuser -Iblk scripts/test-nvme.cc -o build/test-nvme && build/test-nvme

#include "fake-kernel.h"

#include <map>
#include <random>
#include <vector>

#include "drivers/nvme/driver.cc"

namespace {

std::mt19937 rnd(1);
alignas(4096) uint32_t regs[4096 / 4 * 2];

struct Controller {
    struct Command {
        blk::NvmeSqe q;
        uint16_t sq;
        uint64_t due;
    };
    struct Queue {
        uint64_t sq = 0, cq = 0;
        uint16_t head = 0, tail = 0;
        bool phase = true;
    };
    std::vector<Command> running;
    std::map<uint64_t, std::vector<uint8_t>> sectors;
    Queue queues[2];
    uint64_t ready_at = 0, ready_takes = 1000;
    std::function<uint64_t()> latency = [] { return uint64_t{20}; }; // ~0 = never
    bool enabled = false, dead = false;
    uint32_t cq_flags = 0;
    unsigned resets = 0, stale = 0, flushes = 0, shutdowns = 0;

    static uint32_t& reg(uintptr_t at) { return regs[at / 4u]; }

    void complete(unsigned qi, uint16_t cid, uint16_t status) {
        Queue& q = queues[qi];
        auto* e = reinterpret_cast<blk::NvmeCqe*>(q.cq) + q.tail;
        e->cid = cid;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        *const_cast<volatile uint16_t*>(&e->status) = static_cast<uint16_t>(status << 1 | q.phase);
        q.tail = static_cast<uint16_t>((q.tail + 1u) % blk::kQDepth);
        if (q.tail == 0) q.phase = !q.phase;
        fake::irq_pending = true;
    }

    uint16_t transfer(const blk::NvmeSqe& q) {
        const bool writes = (q.cdw0 & 0xFFu) == 1u;
        uint32_t left = ((q.cdw12 & 0xFFFFu) + 1u) * 512u;
        uint64_t sector = q.cdw10 | static_cast<uint64_t>(q.cdw11) << 32, at = q.prp1;
        const auto* list = reinterpret_cast<const uint64_t*>(q.prp2);
        const bool is_list = left > 8192u - (q.prp1 & 4095u);
        for (unsigned page = 0; left; ++page) {
            if (page) at = is_list ? list[page - 1u] : q.prp2;
            for (uint32_t n = 4096u - (at & 4095u); n && left; n -= 512u, left -= 512u, at += 512u, ++sector) {
                auto& s = sectors[sector];
                s.resize(512);
                if (writes) memcpy(s.data(), reinterpret_cast<void*>(at), 512);
                else memcpy(reinterpret_cast<void*>(at), s.data(), 512);
            }
        }
        return 0;
    }

    void step() {
        const bool en = (reg(0x14) & 1u) != 0;
        if ((reg(0x14) >> 14 & 3u) == 1u && !(reg(0x1C) & 0xCu)) reg(0x1C) |= 2u << 2, ++shutdowns;
        if (en != enabled) {
            enabled = en;
            ready_at = dead ? ~0ull : fake::now_us + ready_takes;
            if (en) {
                CHECK(fake::dma_on);
                queues[0] = Queue{reg(0x28) | uint64_t{reg(0x2C)} << 32, reg(0x30) | uint64_t{reg(0x34)} << 32};
                queues[1] = Queue{};
                for (unsigned i = 0; i < 4; ++i) reg(0x1000u + 4u * i) = 0;
            } else {
                running.clear();
                ++resets;
            }
        }
        if (ready_at && fake::now_us >= ready_at) reg(0x1C) = enabled, ready_at = 0;
        if (!enabled || !(reg(0x1C) & 1u)) return;
        for (uint16_t qi = 0; qi < 2; ++qi) {
            Queue& q = queues[qi];
            while (q.sq && q.head != reg(0x1000u + 8u * qi)) {
                const blk::NvmeSqe c = reinterpret_cast<const blk::NvmeSqe*>(q.sq)[q.head];
                q.head = static_cast<uint16_t>((q.head + 1u) % blk::kQDepth);
                const uint64_t t = qi ? latency() : 20u;
                running.push_back({c, qi, t == ~0ull ? t : fake::now_us + t});
            }
        }
        for (size_t i = 0; i < running.size();) {
            if (fake::now_us < running[i].due) { ++i; continue; }
            const Command c = running[i];
            running.erase(running.begin() + static_cast<long>(i));
            const auto cid = static_cast<uint16_t>(c.q.cdw0 >> 16);
            if (c.sq == 0) {
                const auto op = c.q.cdw0 & 0xFFu;
                if (op == 5u) {
                    queues[1].cq = c.q.prp1;
                    cq_flags = c.q.cdw11;
                } else if (op == 1u) {
                    queues[1].sq = c.q.prp1;
                }
                complete(0, cid, 0);
                continue;
            }
            if (stale) --stale, complete(1, static_cast<uint16_t>(cid - 100u), 0);
            if ((c.q.cdw0 & 0xFFu) == 0) ++flushes, complete(1, cid, 0);
            else complete(1, cid, transfer(c.q));
        }
    }
} nvme;

std::vector<uint8_t> noise(size_t n) {
    std::vector<uint8_t> v(n);
    for (auto& b : v) b = static_cast<uint8_t>(rnd());
    return v;
}

} // namespace

int main() {
    abi::IoRing ring{};
    usr::ring_init(ring);
    // The default fake reader returns a clock sample on every read. Simulate an absent /proc/cmdline.
    fake::handler = [](const abi::Sqe& q, int32_t& result) {
        if (static_cast<abi::OpCode>(q.opcode) != abi::OpCode::kOpen ||
            std::string(reinterpret_cast<const char*>(q.addr), q.len) != "/proc/cmdline") return false;
        result = abi::kErrNoEnt;
        return true;
    };
    fake::device = [] { nvme.step(); };
    const uint64_t cap = 15u | uint64_t{20} << 24; // 16 entries, ready within 10 s
    regs[0] = static_cast<uint32_t>(cap);
    abi::PciDevInfo pci{};
    pci.present = 1;
    pci.irq = 11;
    pci.bar[0].va = reinterpret_cast<uintptr_t>(regs);
    pci.bar[0].flags = abi::kPciBarMapped;

    regs[0x14 / 4] = regs[0x1C / 4] = 1; // left running by the firmware: no DMA until it has stopped
    nvme.enabled = true;
    nvme.ready_takes = 6000000; // longer than a fixed count of reads, within the limit of the controller
    blk::BlkDev* d = blk::probe_nvme_pci(ring, pci);
    CHECK(d != nullptr);
    if (!d) return fake::result("nvme");
    CHECK(nvme.cq_flags == 3 && regs[0x10 / 4] == 1);
    CHECK(nvme.resets == 1);
    nvme.resets = 0;
    nvme.ready_takes = 1000;
    auto& dev = *reinterpret_cast<blk::NvmeDev*>(d);

    // Batches of every size, data compared with what was written; the completions come out of order.
    constexpr size_t kReqs = 40, kBytes = 65536;
    auto* mem = static_cast<uint8_t*>(aligned_alloc(4096, kReqs * kBytes));
    std::map<uint64_t, std::vector<uint8_t>> want;
    auto batch = [&](size_t n, bool writes) {
        std::vector<blk::DirectReq> r;
        std::vector<std::vector<uint8_t>> data;
        for (size_t i = 0; i < n; ++i) {
            const uint32_t len = (1u + rnd() % 128u) * 512u, off = std::min<uint32_t>(rnd() % 8u * 512u, kBytes - len);
            const uint64_t sector = i * 128u + (writes ? 0u : rnd() % 4u) + (uint64_t{1} << 33);
            r.push_back({writes, sector, reinterpret_cast<uintptr_t>(mem + i * kBytes + off), len, 0});
            data.push_back(noise(len));
            memcpy(reinterpret_cast<void*>(r[i].phys_buf), data[i].data(), len);
        }
        const bool ok = d->io_direct_batch(d, ring, r.data(), n);
        for (size_t i = 0; ok && i < n; ++i) {
            for (uint32_t s = 0; s < r[i].byte_len / 512u; ++s) {
                const uint8_t* at = reinterpret_cast<uint8_t*>(r[i].phys_buf) + s * 512u;
                auto& w = want[r[i].sector + s];
                w.resize(512);
                if (writes) w.assign(at, at + 512);
                else if (memcmp(w.data(), at, 512)) return false;
            }
        }
        return ok;
    };
    nvme.latency = [] { return uint64_t{rnd() % 5000u}; };
    for (int i = 0; i < 400; ++i) CHECK(batch(1u + rnd() % kReqs, i % 2 == 0));
    CHECK(dev.base.irq.wakeups > 100 && dev.base.irq.usable());

    // Slower than the old limits, but answered
    fake::working = 0;
    nvme.latency = [] { return uint64_t{12000000}; };
    CHECK(batch(2, true) && batch(2, false));
    CHECK(fake::working >= 24 && nvme.resets == 0);

    // A completion that belongs to nobody must not end a request, nor move the later ones.
    nvme.latency = [] { return uint64_t{rnd() % 3000u}; };
    nvme.stale = 3;
    for (int i = 0; i < 40; ++i) CHECK(batch(1u + rnd() % 5u, i % 2 == 0));
    CHECK(nvme.stale == 0 && fake::log.find("unknown command") != std::string::npos);

    // Never answered: the request fails in time, and nothing is left that could write to the buffers.
    for (int round = 0; round < 3; ++round) {
        int n = 0;
        nvme.latency = [&] { return n++ == 1 ? ~0ull : uint64_t{50}; };
        const uint64_t t = fake::now_us;
        CHECK(!batch(5, false));
        CHECK(fake::now_us - t >= blk::kIoTimeoutMs * 1000ull && fake::now_us - t < blk::kIoTimeoutMs * 1000ull + 2000000u);
        CHECK(nvme.running.empty() && nvme.resets == static_cast<unsigned>(round) + 1u && dev.running);
        nvme.latency = [] { return uint64_t{rnd() % 300u}; };
        for (int i = 0; i < 20; ++i) CHECK(batch(1u + rnd() % kReqs, i % 2 == 0));
    }

    // Without interrupts
    fake::irq_works = false;
    for (int i = 0; i < 40; ++i) CHECK(batch(1u + rnd() % 3u, i % 2 == 0));
    CHECK(!dev.base.irq.usable());

    // Scatter lists, also with a first and a last part of a page
    const auto data = noise(65536);
    const blk::SgSeg w[] = {{reinterpret_cast<uintptr_t>(mem + 3584), 512}, {reinterpret_cast<uintptr_t>(mem + 8192), 57344}, {reinterpret_cast<uintptr_t>(mem + 69632), 7680}};
    size_t at = 0;
    for (const blk::SgSeg& s : w) memcpy(reinterpret_cast<void*>(s.phys_addr), data.data() + at, s.byte_len), at += s.byte_len;
    CHECK(at == 65536 && d->io_direct_sg(d, ring, true, 9000, w, 3));
    for (uint32_t s = 0; s < 128; ++s) CHECK(!memcmp(nvme.sectors[9000u + s].data(), data.data() + s * 512u, 512));
    const blk::SgSeg hole[] = {{reinterpret_cast<uintptr_t>(mem), 512}, {reinterpret_cast<uintptr_t>(mem + 8192), 512}};
    CHECK(!d->io_direct_sg(d, ring, true, 9000, hole, 2));

    // A controller that does not come back: the disk is off, and that at once.
    nvme.latency = [] { return ~0ull; };
    nvme.dead = true;
    CHECK(!batch(1, false) && !dev.running);
    const uint64_t t = fake::now_us;
    CHECK(!batch(1, false) && fake::now_us - t < 1000);

    // A second controller of its own; handed back it has written its cache, is stopped, and its memory is free.
    nvme = Controller{};
    for (uint32_t& r : regs) r = 0;
    regs[0] = static_cast<uint32_t>(cap);
    const uint64_t before = fake::dma_bytes;
    blk::BlkDev* second = blk::probe_nvme_pci(ring, pci);
    CHECK(second && second != d && fake::dma_bytes > before);
    if (!second) return fake::result("nvme");
    CHECK(second->sync(second, ring) && nvme.flushes == 1);
    second->release(second, ring);
    CHECK(nvme.shutdowns == 1 && !nvme.enabled && fake::dma_bytes == before);
    // Both H10 functions use MSI-X when routed, otherwise the I/O CQ must not raise interrupts.
    pci.vendor = abi::kPciVendIntel;
    pci.device = abi::kPciDevIntelOptaneH10;
    for (bool msix : {false, true}) {
        nvme = Controller{};
        for (auto& r : regs) r = 0;
        regs[0] = static_cast<uint32_t>(cap);
        pci.msix_enabled = msix;
        auto* disk = blk::probe_nvme_pci(ring, pci);
        CHECK(disk != nullptr);
        if (!disk) return fake::result("nvme");
        CHECK(nvme.cq_flags == (msix ? 3u : 1u));
        CHECK(regs[0x10 / 4] == 0);
        CHECK(disk->irq.id == (msix ? pci.irq : 0u));
        char sector[512]{};
        CHECK(disk->read_sector(disk, ring, 0, sector, sizeof(sector)));
        CHECK(disk->read_sector(disk, ring, 1, sector, sizeof(sector)));
        disk->release(disk, ring);
        CHECK(fake::dma_bytes == before);
    }
    return fake::result("nvme");
}
