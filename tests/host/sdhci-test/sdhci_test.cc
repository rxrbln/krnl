// sdhci against a model of the controller with an SD card: clock, bus width, high speed, transfers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include <map>
#include <vector>

#include "drivers/sdhci/driver.cc"

namespace {

constexpr uintptr_t kRegs = 0x40000000u;
constexpr uint32_t kSectors = 64 * 2048;

struct Case {
    const char* compat;
    uint32_t clock_hz, caps, version;
    bool dma, switches; // SD 1.0 knows no CMD6
    uint32_t want_hz;   // 0: base clock as it is
    bool high_speed = true;
};
constexpr Case kPi3{"brcm,bcm2835-sdhci", 200'000'000, 0, 2, false, true, 50'000'000};
constexpr Case kPi5{"brcm,bcm2712-sdhci", 200'000'000, 1u << 22, 2, true, true, 50'000'000};
constexpr Case kOdd{"brcm,bcm2711-emmc2", 250'000'000, 1u << 22, 2, true, false, 25'000'000};
constexpr Case kSlow{"arasan,sdhci-8.9a", 100'000'000, 0, 2, false, true, 25'000'000, false};
constexpr Case kOld{"", 0, 50u << 8, 1, false, true, 50'000'000};
constexpr Case kBare{"", 0, 0, 2, false, true, 0};

struct Model {
    Case c;
    std::map<uint32_t, uint32_t> regs;
    std::map<uint32_t, uint8_t> disk; // by byte
    std::vector<uint8_t> data;        // of the running transfer
    std::vector<std::string> errors;
    size_t at = 0;
    uint32_t status = 0, resp[4]{}, wide = 0, arg = 0, op = 0, blocks = 0;
    uint64_t written_us = 0;
    uint32_t settled = 0;
    bool app = false, high = false, stuck = false, bad_crc = false, late_error = false, ident_over = false, hung = false; // hung: until the reset of the command line

    explicit Model(const Case& k) : c(k) {}
    void fail(const char* what) { errors.push_back(what); }
    uint32_t hz() const {
        const uint32_t v = regs.count(0x2C) ? regs.at(0x2C) : 0, base = c.clock_hz ? c.clock_hz : (c.caps >> 8 & 0xFF) * 1'000'000;
        if ((v & 5) != 5) return 0;
        const uint32_t n = c.version >= 2 ? (v >> 8 & 0xFF) | (v >> 6 & 3) << 8 : v >> 8 & 0xFF;
        return n ? base / (2 * n) : base;
    }
    void done(uint32_t bits = 1) { status |= bits; }
    void command(uint32_t v) {
        op = v >> 24 & 0x3F;
        const bool acmd = app;
        app = false;
        const uint32_t now = hz();
        if (!now && (c.clock_hz || c.caps >> 8 & 0xFF)) fail("command without clock");
        if (!ident_over && now > 400'000 && c.want_hz) fail("too fast for the identification");
        if (now > (high ? 50'000'000u : 25'000'000u) && ident_over && c.want_hz) fail("too fast for the card");
        if (high && !(regs[0x28] & 4)) fail("high speed without the timing of the host");
        if ((regs[0x28] & 2) != wide * 2) fail("bus width differs");
        const bool host_reads = v & 0x10;
        resp[0] = 0x900;
        if (acmd && op == 41) return resp[0] = 0xC0FF8000, done();
        if (acmd && op == 6) return next_wide = arg == 2, done();
        switch (op) {
        case 7: ident_over = true; return done();
        case 0: case 16: return done();
        case 2: return done();
        case 8: return resp[0] = 0x1AA, done();
        case 55: return app = true, done();
        case 3: return resp[0] = 0x12340000, done();
        case 9: { // version 2.0: C_SIZE in bits 69:48
            const uint32_t c_size = kSectors / 1024 - 1;
            const uint32_t high_w = 0x400E0032, mid = 0x5B590000 | c_size >> 16, low = c_size << 16 | 0x7F80;
            resp[3] = high_w >> 8, resp[2] = high_w << 24 | mid >> 8, resp[1] = mid << 24 | low >> 8, resp[0] = low << 24;
            return done();
        }
        case 6: {
            if (!c.switches) return hung = true, void(status |= 1u << 16 | 1u << 15);
            data.assign(64, 0);
            data[13] = c.high_speed ? 2 : 0, data[16] = c.high_speed ? 1 : 0xF;
            if (arg == 0x80FFFFF1 && !c.high_speed) fail("switched to what the card has not");
            if (arg == 0x80FFFFF1) next_high = c.high_speed;
            else if (arg != 0x00FFFFF1) fail("argument of CMD6");
            at = 0, status |= 1 | 0x20;
            return;
        }
        case 17: case 18: case 24: case 25: {
            blocks = op == 18 || op == 25 ? regs[4] >> 16 : 1;
            if ((op == 17 || op == 18) != host_reads) fail("direction");
            if ((regs[4] & 0xFFF) != 512) fail("block length");
            at = 0;
            data.assign(size_t(blocks) * 512, 0);
            const uint32_t first = arg * 512;
            if (host_reads) for (uint32_t i = 0; i < data.size(); ++i) data[i] = disk[first + i];
            if ((blocks > 1) != ((v & 0x26) == 0x26)) fail("several blocks need their count and CMD12");
            if (stuck) return done();
            if (bad_crc) return late_error = true, done();
            if (v & 1) { // DMA
                if (!c.dma) fail("DMA that is not there");
                auto* mem = reinterpret_cast<uint8_t*>(uintptr_t(regs[0]) | dma_high);
                for (uint32_t i = 0; i < data.size(); ++i) host_reads ? void(mem[i] = data[i]) : void(disk[first + i] = mem[i]);
                return done(3);
            }
            return done(host_reads ? 0x21 : 0x11);
        }
        default: return fail("unknown command"), done();
        }
    }
    bool next_wide = false, next_high = false;
    uintptr_t dma_high = 0;
    uint32_t read(uint32_t off) {
        switch (off) {
        case 0x10: case 0x14: case 0x18: case 0x1C: return resp[(off - 0x10) / 4];
        case 0x20: {
            uint32_t v = 0;
            for (uint32_t b = 0; b < 4 && at < data.size(); ++b) v |= uint32_t(data[at++]) << 8 * b;
            if (at == data.size()) {
                status |= 2;
                if (op == 6 && next_high) high = true, next_high = false;
            }
            return v;
        }
        case 0x24: return regs[off] | hung;
        case 0x2C: return regs[off] | (regs[off] & 1 && ++settled > 20 ? 2 : 0);
        case 0x30: return status;
        case 0x40: return c.caps;
        case 0xFC: return c.version << 16;
        default: return regs[off];
        }
    }
    void write(uint32_t off, uint32_t v) {
        // The Arasan controller needs two clocks of the card between writes.
        if (std::string(c.compat) == "brcm,bcm2835-sdhci" && hz() && hz() <= 400'000 && fake::now_us - written_us < 5 && off != 0x20) fail("write too soon after the last");
        written_us = fake::now_us;
        if (off == 0x2C) {
            if (c.want_hz && (regs[off] & 4) && (v & 1) && (regs[off] & 0xFFC0) != (v & 0xFFC0)) fail("divider changed while the clock runs");
            const uint32_t n = v >> 8 & 0xFF;
            if (c.version < 2 && c.want_hz && (n & (n - 1))) fail("divider of version 2");
            if (v & 1u << 25) hung = false;
            if (!(v & 1)) settled = 0;
            if ((v & 4) && settled <= 20) fail("the clock is not stable yet");
            regs[off] = v & 0x00FFFFFF;
            return;
        }
        if (off == 0x30) {
            status &= ~v;
            if (late_error && (v & 1) && v != ~0u) status |= 1u << 15 | 1u << 21, late_error = false; // behind the command
            return;
        }
        if (off == 0x28) {
            if (next_wide != bool(v & 2) && (v & 2)) fail("four lines without the card");
            wide = v >> 1 & 1;
        }
        if (off == 8) arg = v;
        if (off == 0x20) {
            for (uint32_t b = 0; b < 4; ++b) data[at++] = uint8_t(v >> 8 * b);
            if (at == data.size()) {
                for (uint32_t i = 0; i < data.size(); ++i) disk[arg * 512 + i] = data[i];
                status |= 2;
            }
            return;
        }
        regs[off] = v;
        if (off == 0xC) command(v);
    }
};
Model* g_model = nullptr;

void klog(const char* t, size_t n) { fake::log.append(t, n) += '\n'; }

// SDMA has addresses of 32 bits
bool low_memory(const abi::Sqe& q, int32_t& r) {
    if (static_cast<abi::OpCode>(q.opcode) != abi::OpCode::kDmaAlloc) return false;
    void* p = mmap(nullptr, (q.len + 4095u) & ~4095u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_32BIT, -1, 0);
    if (p == MAP_FAILED) return r = abi::kErrNoMem, true;
    if (q.addr) return false;
    *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(q.aux[1])) = reinterpret_cast<uintptr_t>(p);
    *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(q.aux[0])) = reinterpret_cast<uintptr_t>(p);
    return r = 0, true;
}

void ricoh_slot() {
    abi::IoRing ring;
    usr::ring_init(ring);
    const Case ricoh{"R5C822", 0, 0x018021a1, 0, true, true, 33'000'000};
    Model m(ricoh);
    g_model = &m;
    fake::handler = low_memory;
    usr::g_klog_sink = klog;
    abi::PciDevInfo pci{};
    pci.vendor = abi::kPciVendRicoh;
    pci.device = 0x0822;
    pci.bar[0].flags = abi::kPciBarMapped;
    pci.bar[0].size = 256;
    pci.bar[0].va = kRegs;
    m.regs[0x24] = 1u << 17; // stable, empty
    auto* dev = blk::probe_sdhci_pci(ring, pci);
    CHECK(dev && dev->media_ready && dev->media_changed);
    if (!dev || !dev->media_ready || !dev->media_changed) return;
    dev->pci_bdf = abi::pci_encode_bdf(1, 6, 1);
    CHECK(!dev->media_ready(dev, ring, false));
    m.regs[0x24] |= 1u << 16;
    CHECK(dev->media_ready(dev, ring, false));
    CHECK(dev->sectors == kSectors && !dev->media_changed(dev));
    char data[1024]{};
    CHECK(dev->read_sector(dev, ring, 0, data, sizeof(data)));
    CHECK(m.op == 18 && (m.regs[0x0c] & 1));
    const uint32_t buffer = m.regs[0];
    m.status |= 1u << 7; // removal and insertion between polls
    CHECK(dev->media_changed(dev));
    CHECK(!dev->write_sector(dev, ring, 0, data, sizeof(data)));
    CHECK(!dev->media_ready(dev, ring, true) && !dev->sectors);
    m.high = m.ident_over = false;
    CHECK(dev->media_ready(dev, ring, false));
    CHECK(dev->read_sector(dev, ring, 0, data, sizeof(data)) && m.regs[0] == buffer);
    m.regs[0x24] = 1u << 17;
    CHECK(!dev->media_ready(dev, ring, true));
    CHECK(!dev->media_ready(dev, ring, false));
    CHECK(m.errors.empty());
    dev->release(dev, ring);
    fake::handler = nullptr;
}

void run(const Case& c) {
    abi::IoRing ring;
    usr::ring_init(ring);
    Model m(c);
    g_model = &m;
    fake::now_us = 1, fake::sleep_until = 0;
    fake::log.clear();
    fake::handler = low_memory;
    usr::g_klog_sink = klog;
    abi::PlatformDevInfo d{};
    d.mmio_va = kRegs, d.mmio_size = 0x100, d.clock_hz = c.clock_hz;
    snprintf(d.compat, sizeof(d.compat), "%s", c.compat);
    blk::BlkDev* dev = blk::probe_sdhci_platform(ring, d);
    CHECK(dev && dev->sectors == kSectors);
    if (!dev) return;
    if (c.want_hz) {
        char text[64];
        snprintf(text, sizeof(text), ", %u kHz, 4 bit", c.want_hz / 1000);
        CHECK(m.hz() == c.want_hz && m.wide && fake::log.find(text) != std::string::npos);
        CHECK(m.high == (c.want_hz == 50'000'000));
    } else {
        CHECK(!m.wide && !(m.regs[0x2C] & 0xFFC0));
    }
    std::vector<char> out(20 * 512), in(20 * 512);
    for (size_t i = 0; i < out.size(); ++i) out[i] = char(i * 31 + i / 512);
    CHECK(dev->write_sector(dev, ring, 1000, out.data(), out.size()));
    CHECK(dev->read_sector(dev, ring, 1000, in.data(), in.size()) && in == out);
    CHECK(dev->read_sector(dev, ring, 1019, in.data(), 100) && !std::memcmp(in.data(), out.data() + 19 * 512, 100));
    CHECK(!dev->write_sector(dev, ring, kSectors, out.data(), 512));
    m.bad_crc = true;
    uint64_t before = fake::now_us;
    CHECK(!dev->read_sector(dev, ring, 5, in.data(), 512) && fake::now_us - before < 10'000);
    m.bad_crc = false;
    CHECK(dev->read_sector(dev, ring, 1000, in.data(), 512) && !std::memcmp(in.data(), out.data(), 512));
    m.stuck = true;
    before = fake::now_us;
    CHECK(!dev->read_sector(dev, ring, 5, in.data(), 512) && fake::now_us - before > 900'000 && fake::now_us - before < 1'500'000);
    for (const std::string& e : m.errors) fprintf(stderr, "%s: %s\n", c.compat, e.c_str());
    CHECK(m.errors.empty());
    dev->release(dev, ring);
    fake::handler = nullptr;
}

} // namespace

namespace usr {
uint32_t host_mmio_read(uintptr_t addr, uint32_t) { return g_model->read(static_cast<uint32_t>(addr - kRegs)); }
void host_mmio_write(uintptr_t addr, uint32_t, uint32_t v) { g_model->write(static_cast<uint32_t>(addr - kRegs), v); }
} // namespace usr

int main() {
    run(kPi3);
    run(kPi5);
    run(kOdd);
    run(kSlow);
    run(kOld);
    run(kBare);
    ricoh_slot();
    return fake::result("sdhci_test");
}
