// DWC2 host driver against a register model: every transfer type, split transactions, errors, unplugging, cache maintenance
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "common/ring_client.h"
#include "model.h"

#include <cstdlib>
#include <memory>

namespace usr {
int32_t host_ring_call(abi::IoRing& ring, const abi::Sqe& sqe);
}
#define ring_call host_ring_call
#include "usb/core/usb_pipe.cc"
#include "usb/hcd/dwc2.cc"
#undef ring_call

using namespace usb;

namespace {

constexpr uintptr_t kRegs = 0x13500000u;
Core*   g_core = nullptr;
Memory* g_mem = nullptr;
int     g_checks = 0, g_failed = 0;
const char* g_test = "";

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    printf("FAIL %s: %s (%lld, expected %lld)\n", g_test, what, got, want);
}
#define CHECK(x) check((x), #x)
void check_eq(const char* what, long long got, long long want) { check(got == want, what, got, want); }
void check_in(const char* what, long long got, long long lo, long long hi) { check(got >= lo && got <= hi, what, got, got < lo ? lo : hi); }
#define CHECK_EQ(a, b) check_eq(#a " == " #b, (long long)(a), (long long)(b))
#define CHECK_IN(a, lo, hi) check_in(#a " in " #lo ".." #hi, (long long)(a), (long long)(lo), (long long)(hi))

Bytes pattern(size_t n, uint32_t seed) {
    Bytes b(n);
    for (size_t i = 0; i < n; ++i) seed = seed * 1103515245u + 12345u, b[i] = uint8_t(seed >> 16);
    return b;
}

// A bus with the controller and what usb-srv does with it
struct Bench {
    Faults fault{};
    Memory mem{fault};
    Core   core;
    abi::IoRing ring{};
    UsbHcd* hcd = nullptr;
    std::deque<Device> devs{};
    uint64_t wakes = 0;
    uint32_t latency_us = 8, late_us = 0; // from the interrupt to the task, and what is added in turns
    std::function<void()> work = [] {};

    Bench(const char* name, const Config& cfg, const char* compat, bool noncoherent) : core(cfg, mem, fault) {
        g_test = name;
        g_core = &core, g_mem = &mem;
        g_dma = nullptr;
        mem.noncoherent = noncoherent;
        usb_wait_hook = [](abi::IoRing&, uint32_t ms) { g_bench->pass(ms); };
        g_bench = this;
        abi::PlatformDevInfo info{};
        info.mmio_va = kRegs;
        info.dma_offset = cfg.alias;
        strncpy(info.compat, compat, sizeof(info.compat) - 1u);
        hcd = probe_dwc2_mmio(ring, info);
        CHECK(hcd != nullptr);
        if (hcd) CHECK(hcd->irq_enable(hcd, 21u));
    }
    ~Bench() {
        while (hcd && hcd->pipes) usb_pipe_close(hcd, hcd->pipes);
        if (hcd) hcd->stop(hcd);
        for (const std::string& f : fault.list) check(false, f.c_str());
        g_bench = nullptr;
    }

    void delay() { core.advance(core.now + (latency_us + (late_us ? wakes * 37u % late_us : 0u)) * 1000u); }

    void pass(uint32_t ms) {
        const uint64_t end = core.now + (ms ? ms * 1000000ull : 2000ull);
        do {
            core.advance(end, true);
            if (core.irq()) {
                delay();
                (void)hcd->irq_ack(hcd);
            }
        } while (core.now < end);
    }

    // The loop of usb-srv for `ms`, or until `done`
    bool serve(uint32_t ms, const std::function<bool()>& done = [] { return false; }) {
        const uint64_t end = core.now + ms * 1000000ull;
        for (;;) {
            work();
            if (done()) return true;
            if (core.now >= end) return false;
            const uint32_t due = hcd->due_ms(hcd);
            const uint64_t until = due == ~0u ? end : std::min<uint64_t>(end, core.now + due * 1000000ull);
            core.advance(until, true);
            delay();
            ++wakes;
            if (core.irq()) CHECK(hcd->irq_ack(hcd));
            else for (UsbPipe* p = hcd->pipes; p; p = p->next) hcd->pipe_poll(hcd, p);
        }
    }

    UsbSpeed plug(uint32_t speed) {
        core.plug(speed);
        UsbSpeed s{};
        CHECK(hcd->port_changed(hcd, 0));
        CHECK(hcd->port_connected(hcd, 0));
        CHECK(hcd->port_reset(hcd, 0, &s));
        return s;
    }

    Device& add(uint8_t addr, uint8_t speed, uint8_t hub = 0, uint8_t port = 0) {
        Device& d = devs.emplace_back();
        d.addr = addr, d.speed = speed, d.hub = hub, d.port = port;
        core.devices.push_back(&d);
        return d;
    }
    // As the enumeration does it: behind the hub, at address 0, then with an address
    Device& attach(uint8_t addr, uint8_t speed, uint8_t hub, uint8_t port) {
        Device& d = add(0, speed, hub, port);
        CHECK(hcd->hub_child_attach(hcd, hub, port, 4u, UsbSpeed(speed)));
        CHECK_EQ(hcd->control_xfer(hcd, 0, UsbSpeed(speed), 8u, make_setup(0x00u, kReqSetAddress, addr, 0, 0), nullptr, 0), 0);
        CHECK_EQ(d.new_addr, addr);
        d.addr = addr;
        return d;
    }

    UsbPipe* open(const Device& d, uint8_t ep, bool in, uint8_t type, uint16_t max_pkt, uint32_t slots, uint32_t size, uint8_t interval = 1) {
        auto* p = pipes.emplace_back(new UsbPipe).get();
        usb_pipe_endpoint(p, UsbDevice{d.addr, UsbSpeed(d.speed), 64}, ep, in, max_pkt);
        p->is_isoc = type == 1u, p->is_intr = type == 3u;
        p->interval = interval;
        p->slots = p->bufs = slots;
        p->buf_size = size;
        CHECK(usb_pipe_open(hcd, p));
        return p;
    }
    std::deque<std::unique_ptr<UsbPipe>> pipes{};
    static Bench* g_bench;
};
Bench* Bench::g_bench = nullptr;

// Sends or receives a stream with all buffers of a pipe under way
struct Stream {
    Bench& b;
    UsbPipe* p;
    Bytes data{};
    size_t total = 0, at = 0;
    uint32_t errors = 0, want = 0, flying = 0;
    std::vector<uint32_t> lens{};

    Stream(Bench& bench, UsbPipe* pipe, size_t n, const Bytes& out = {}) : b(bench), p(pipe), data(out), total(n) { want = p->buf_size; }
    void fill() {
        while (at < total && flying < p->slots) {
            const uint32_t i = p->tail & (p->bufs - 1u), n = uint32_t(std::min<size_t>(want, total - at));
            if (!p->is_in) memcpy(p->data(i), &data[at], n);
            if (!usb_pipe_submit(b.hcd, p, i, n)) return;
            at += n;
            ++flying;
        }
    }
    void step() {
        UsbXfer x{};
        while (usb_pipe_next(b.hcd, p, &x)) {
            --flying;
            errors += x.state != XferState::kDone;
            lens.push_back(x.len);
            if (p->is_in && x.state == XferState::kDone) data.insert(data.end(), p->data(x.buf), p->data(x.buf) + x.len);
        }
        if (!errors) fill();
    }
    bool done() const { return errors || (at >= total && !flying); }
};

void packets(Endpoint& e, const Bytes& data) {
    for (size_t i = 0; i < data.size(); i += e.mps) e.tx.emplace_back(data.begin() + i, data.begin() + std::min(data.size(), i + e.mps));
}

const Config kBcm = [] {
    Config c;
    c.alias = 0xC0000000u;
    return c;
}();
const Config kJz = [] {
    Config c;
    c.id = 0x4F54281Au;
    c.hw2 = (c.hw2 & ~(15u << 14)) | 15u << 14;
    c.hw4 = 0;
    return c;
}();

void test_core() {
    {
        Config c = kBcm;
        Bench b("core of the BCM2835", c, "brcm,bcm2835-usb", true);
        CHECK_EQ(b.core.regs[0x08u] & 0x3Fu, 0x31u); // DMA, waits for AXI writes, interrupt
        CHECK_EQ(b.core.regs[0x0Cu] & 0x18u, 0u);    // 8 bit UTMI+
        CHECK((b.core.regs[0x0Cu] & 1u << 29) != 0u);
        const uint32_t rx = b.core.regs[0x24u], np = b.core.regs[0x28u], per = b.core.regs[0x100u];
        CHECK_EQ(np & 0xFFFFu, rx);
        CHECK_EQ(per & 0xFFFFu, rx + (np >> 16));
        CHECK_IN(rx, 524u, 4080u);
        CHECK((np >> 16) >= 256u && (per >> 16) >= 768u && rx + (np >> 16) + (per >> 16) <= 4080u);
        CHECK(b.hcd->dma_syncs);
        CHECK(b.plug(2) == UsbSpeed::kHigh);
        CHECK_EQ(b.core.regs[0x404u] & 0xFFFFu, 7499u);
        CHECK(!b.hcd->port_changed(b.hcd, 0)); // the reset is not a change
    }
    {
        Bench b("core of the JZ4780", kJz, "ingenic,jz4780-otg", true);
        CHECK((b.core.regs[0x0Cu] & 1u << 3) != 0u); // 16 bit UTMI+
        CHECK_EQ(b.core.regs[0x00u] & 0xCu, 0u);
        CHECK(b.plug(1) == UsbSpeed::kFull);
        CHECK_EQ(b.core.regs[0x404u] & 0xFFFFu, 29999u);
    }
    {
        Config c = kBcm;
        c.alias = 0, c.id = 0x4F54430Au, c.hw3 = 0x02000068u, c.rx = 512; // new reset handshake, 512 words of FIFO
        Bench b("small core, revision 4.30", c, "snps,dwc2", false);
        const uint32_t rx = b.core.regs[0x24u], np = b.core.regs[0x28u] >> 16, per = b.core.regs[0x100u] >> 16;
        CHECK(rx + np + per <= 512u && rx >= 128u && np >= 64u && per >= 64u);
        CHECK(!b.hcd->dma_syncs || b.mem.syncs);
        CHECK(b.plug(0) == UsbSpeed::kLow);
    }
    Config c = kBcm;
    c.hw2 &= ~(3u << 3);
    Faults f;
    Memory m(f);
    Core core(c, m, f);
    g_core = &core, g_mem = &m, g_dma = nullptr, g_test = "core without DMA";
    abi::IoRing ring{};
    abi::PlatformDevInfo info{};
    info.mmio_va = kRegs;
    CHECK(probe_dwc2_mmio(ring, info) == nullptr);
}

void control(Bench& b, Device& d) {
    const auto speed = UsbSpeed(d.speed);
    const auto mps = uint16_t(d.mps0);
    Bytes buf(4096);
    for (const uint32_t n : {8u, 18u, 64u, 255u, 1000u}) {
        d.reply = pattern(n, n);
        std::fill(buf.begin(), buf.end(), 0);
        CHECK_EQ(b.hcd->control_xfer(b.hcd, d.addr, speed, mps, make_setup(0x80u, 6u, 0x100u, 0, 1024u), buf.data(), 1024u), int32_t(n));
        CHECK(memcmp(buf.data(), d.reply.data(), n) == 0 && !buf[n]);
    }
    const Bytes out = pattern(300, 7);
    CHECK_EQ(b.hcd->control_xfer(b.hcd, d.addr, speed, mps, make_setup(0x21u, 9u, 0x200u, 0, 300u), const_cast<uint8_t*>(out.data()), 300u), 300);
    CHECK(d.got == out);
    // A device that is not ready, one that misses packets, and requests it does not know
    d.reply = pattern(100, 3);
    d.script0 = {Ans::kNone, Ans::kAck, Ans::kNak, Ans::kNak, Ans::kNak, Ans::kNak, Ans::kNone, Ans::kNone};
    CHECK_EQ(b.hcd->control_xfer(b.hcd, d.addr, speed, mps, make_setup(0x80u, 6u, 0x100u, 0, 100u), buf.data(), 100u), 100);
    CHECK(memcmp(buf.data(), d.reply.data(), 100) == 0);
    d.script0 = {Ans::kAck, Ans::kStall};
    CHECK_EQ(b.hcd->control_xfer(b.hcd, d.addr, speed, mps, make_setup(0x80u, 6u, 0x300u, 0, 100u), buf.data(), 100u), -1);
    d.script0 = {Ans::kAck, Ans::kNone, Ans::kNone, Ans::kNone};
    CHECK_EQ(b.hcd->control_xfer(b.hcd, d.addr, speed, mps, make_setup(0x80u, 6u, 0x300u, 0, 100u), buf.data(), 100u), -1);
    d.script0.clear();
    CHECK_EQ(b.hcd->control_xfer(b.hcd, d.addr, speed, mps, make_setup(0x00u, 9u, 1u, 0, 0u), nullptr, 0u), 0);
    // Nobody at the address: fails soon
    const uint64_t t = b.core.now;
    CHECK_EQ(b.hcd->control_xfer(b.hcd, 99u, speed, mps, make_setup(0x80u, 6u, 0x100u, 0, 8u), buf.data(), 8u), -1);
    CHECK(b.core.now - t < 100000000u);
}

void test_control() {
    for (uint8_t speed = 0; speed < 3u; ++speed) {
        Bench b("control transfers", kBcm, "brcm,bcm2835-usb", true);
        b.plug(speed);
        Device& d = b.add(3, speed);
        d.mps0 = speed ? 64 : 8;
        control(b, d);
    }
    Bench b("control transfers behind a hub", kJz, "ingenic,jz4780-otg", true);
    b.plug(2);
    b.add(1, 2);
    control(b, b.attach(2, 1, 1, 3));
    Device& low = b.attach(4, 0, 1, 2);
    low.mps0 = 8;
    control(b, low);
}

void bulk(Bench& b, Device& d, uint32_t mps, size_t n) {
    Endpoint& in = d.eps[16u + 1u];
    Endpoint& out = d.eps[2u];
    in.mps = out.mps = mps;
    UsbPipe* const pi = b.open(d, 1, true, 2, uint16_t(mps), 4, 16384);
    UsbPipe* const po = b.open(d, 2, false, 2, uint16_t(mps), 4, 16384);
    const Bytes a = pattern(n, 1), c = pattern(n, 2);
    // The answers a real device mixes in; single errors have to be repeated without losing or doubling data.
    for (uint32_t i = 0; i < 400u; ++i) {
        in.script.push_back(i % 17u == 5u ? Ans::kNak : i % 41u == 7u ? Ans::kNone : Ans::kAck);
        out.script.push_back(i % 13u == 5u ? Ans::kNak : i % 37u == 7u ? Ans::kNone : i % 19u == 3u && d.speed == 2u ? Ans::kNyet : Ans::kAck);
    }
    packets(in, a);
    Stream si(b, pi, n), so(b, po, n, c);
    b.work = [&] { si.step(), so.step(); };
    CHECK(b.serve(5000, [&] { return si.done() && so.done(); }));
    CHECK(si.data == a);
    CHECK(out.rx == c);
    CHECK_EQ(si.errors + so.errors, 0u);
    // A short packet ends a transfer, a zero length packet as well.
    in.script.clear(), out.script.clear();
    in.tx = {pattern(mps, 5), pattern(13, 6), Bytes{}, pattern(mps, 8)};
    Stream shorts(b, pi, 16384u * 2u + mps);
    b.work = [&] { shorts.step(); };
    CHECK(b.serve(200, [&] { return shorts.done(); }));
    CHECK(shorts.lens.size() == 3u && shorts.lens[0] == mps + 13u && !shorts.lens[1] && shorts.lens[2] == mps);
    out.sizes.clear();
    CHECK(usb_pipe_submit(b.hcd, po, kNoBuf, 0));
    UsbXfer x{};
    CHECK(b.serve(100, [&] { return usb_pipe_next(b.hcd, po, &x); }));
    CHECK(out.sizes.size() == 1u && !out.sizes[0]);
    // A halted endpoint stays halted until it is reset.
    b.work = [] {};
    in.script = {Ans::kStall};
    in.tx.clear();
    CHECK(usb_pipe_submit(b.hcd, pi, 0, 512) && usb_pipe_submit(b.hcd, pi, 1, 512));
    CHECK(b.serve(100, [&] { return usb_pipe_next(b.hcd, pi, &x); }));
    CHECK(x.state == XferState::kError);
    const uint64_t asked = in.asked;
    b.serve(20);
    CHECK_EQ(in.asked, asked);
    CHECK(usb_pipe_recover(b.hcd, pi));
    in.toggle = false;
    in.tx = {pattern(20, 9)};
    CHECK(usb_pipe_submit(b.hcd, pi, 0, 512));
    CHECK(b.serve(100, [&] { return usb_pipe_next(b.hcd, pi, &x); }));
    CHECK(x.state == XferState::kDone && x.len == 20u && memcmp(pi->data(0), pattern(20, 9).data(), 20) == 0);
    // Three errors in a row
    out.script = {Ans::kNone, Ans::kNone, Ans::kNone};
    CHECK(usb_pipe_submit(b.hcd, po, 0, 512));
    CHECK(b.serve(100, [&] { return usb_pipe_next(b.hcd, po, &x); }));
    CHECK(x.state == XferState::kError && out.script.empty());
    // An endpoint without data does not keep the bus and the CPU busy.
    in.asked = 0;
    CHECK(usb_pipe_submit(b.hcd, pi, 0, 512));
    b.wakes = 0;
    b.serve(100);
    CHECK(in.asked > 50u);
    if (d.hub) CHECK_IN(in.asked, 50u, 130u);
    CHECK_IN(b.wakes, 1u, d.hub ? 1500u : 500u);
}

void test_bulk() {
    {
        Bench b("bulk, high speed", kBcm, "brcm,bcm2835-usb", true);
        b.plug(2);
        bulk(b, b.add(3, 2), 512, 700000);
        CHECK(b.core.pings > 0u);
    }
    {
        Bench b("bulk, coherent", kJz, "snps,dwc2", false);
        b.plug(1);
        bulk(b, b.add(3, 1), 64, 100000);
    }
    Bench b("bulk behind a hub", kJz, "ingenic,jz4780-otg", true);
    b.plug(2);
    b.add(1, 2);
    b.core.slow_ns = 150000;
    bulk(b, b.attach(5, 1, 1, 4), 64, 30000);
}

void test_interrupt() {
    for (int split = 0; split < 2; ++split) {
        Bench b(split ? "interrupt behind a hub" : "interrupt, full speed", kBcm, "brcm,bcm2835-usb", true);
        b.plug(split ? 2 : 1);
        if (split) b.add(1, 2);
        Device& d = split ? b.attach(6, 0, 1, 2) : b.add(6, 1);
        Endpoint& e = d.eps[16u + 1u];
        e.type = 3, e.mps = 8;
        UsbPipe* const p = b.open(d, 1, true, 3, 8, 4, 64, 8);
        for (uint32_t i = 0; i < 4u; ++i) CHECK(usb_pipe_submit(b.hcd, p, i, 8));
        std::vector<Bytes> got;
        b.work = [&] {
            UsbXfer x{};
            while (usb_pipe_next(b.hcd, p, &x)) {
                CHECK(x.state == XferState::kDone);
                got.emplace_back(p->data(x.buf), p->data(x.buf) + x.len);
                CHECK(usb_pipe_submit(b.hcd, p, x.buf, 8));
            }
        };
        b.serve(5000); // longer than the frame counter
        CHECK_IN(e.asked, 450u, 640u);
        CHECK(b.wakes < 5000u * 2u);
        CHECK(b.core.sofs < 100u);
        for (uint32_t i = 0; i < 5u; ++i) {
            e.tx.push_back(pattern(i == 3u ? 5 : 8, i));
            if (i == 2u) e.script = {Ans::kNone, Ans::kNone};
            b.serve(40);
        }
        CHECK_EQ(got.size(), 5u);
        for (uint32_t i = 0; i < got.size(); ++i) CHECK(got[i] == pattern(i == 3u ? 5 : 8, i));
    }
}

// Packets of 1 kHz devices, and of a high speed one each microframe
void test_isoc() {
    for (int split = 0; split < 3; ++split) {
        for (const uint32_t bytes : {192u, 182u, 376u, 1000u}) {
            Bench b(split == 2 ? "isochronous behind a hub, busy system" : split ? "isochronous behind a hub" : "isochronous, full speed", kBcm,
                    "brcm,bcm2835-usb", true);
            if (split == 2) b.late_us = 300;
            if (split == 2 && bytes != 182u) continue; // several parts need an answer within a microframe
            b.plug(split ? 2 : 1);
            if (split) b.add(1, 2);
            Device& d = split ? b.attach(6, 1, 1, 2) : b.add(6, 1);
            Endpoint& out = d.eps[1];
            Endpoint& in = d.eps[16u + 2u];
            out.type = in.type = 1, out.mps = in.mps = bytes;
            uint32_t made = 0;
            in.source = [&](Bytes& p) {
                p = pattern(bytes, made++);
                return true;
            };
            constexpr uint32_t kPackets = 3000;
            Bytes all;
            for (uint32_t i = 0; i < kPackets; ++i) {
                const Bytes p = pattern(bytes, i);
                all.insert(all.end(), p.begin(), p.end());
            }
            const uint32_t room = bytes > 512u ? 1024u : bytes > 256u ? 512u : 256u;
            UsbPipe* const po = b.open(d, 1, false, 1, uint16_t(bytes), 16, room);
            UsbPipe* const pi = b.open(d, 2, true, 1, uint16_t(bytes), 16, room);
            Stream so(b, po, all.size(), all), si(b, pi, all.size());
            so.want = si.want = bytes;
            b.work = [&] { so.step(), si.step(); };
            const uint64_t t = b.core.now;
            CHECK(b.serve(3300, [&] { return so.done() && (split == 2 || si.done()); }));
            CHECK_IN((b.core.now - t) / 1000000u, 2990u, 3030u); // the rate of the packets
            CHECK_IN(out.sizes.size(), kPackets * 99u / 100u, kPackets);
            CHECK_IN(si.data.size() / bytes, kPackets * (split == 2 ? 50u : 99u) / 100u, kPackets);
            CHECK(!so.errors && !si.errors);
            if (out.sizes.size() == kPackets) CHECK(out.rx == all);
            const size_t n = si.data.size() / bytes;
            if (n && made == n) CHECK(memcmp(si.data.data(), all.data(), n * bytes) == 0);
            for (size_t i = 1; i < out.frames.size(); ++i) if (out.frames[i] == out.frames[i - 1]) { CHECK(!"two packets in a frame"); break; }
        }
    }
    Bench b("isochronous, three packets in a microframe", kBcm, "brcm,bcm2835-usb", true);
    b.plug(2);
    Device& d = b.add(6, 2);
    Endpoint& in = d.eps[16u + 2u];
    in.type = 1, in.mps = 1024;
    uint32_t made = 0;
    in.source = [&](Bytes& p) {
        p = pattern(made % 3u == 2u ? 500 : 1024, made);
        ++made;
        return true;
    };
    UsbPipe* const p = b.open(d, 2, true, 1, 1024u | 2u << 11, 8, 4096, 1);
    Stream s(b, p, 3000u * 800u);
    s.want = 3000;
    b.work = [&] { s.step(); };
    CHECK(b.serve(1000, [&] { return s.done(); }));
    CHECK_EQ(s.lens.size(), 800u);
    CHECK(s.lens.size() > 10u && s.lens[5] == 2548u);
    Bytes want;
    for (uint32_t i = 0; i < 3u; ++i) {
        const Bytes q = pattern(i == 2u ? 500 : 1024, i);
        want.insert(want.end(), q.begin(), q.end());
    }
    CHECK(s.data.size() > want.size() && memcmp(s.data.data(), want.data(), want.size()) == 0);
}

// More endpoints than channels: idle bulk endpoints give theirs up, all get data and control transfers go on.
void test_channels() {
    Config c = kBcm;
    c.hw2 = (c.hw2 & ~(15u << 14)) | 3u << 14;
    Bench b("more endpoints than channels", c, "brcm,bcm2835-usb", true);
    b.plug(2);
    b.add(1, 2);
    constexpr uint32_t kIdle = 8;
    Device& d = b.add(3, 2);
    Device& key = b.attach(4, 0, 1, 1);
    Endpoint& k = key.eps[16u + 1u];
    k.type = 3, k.mps = 8;
    std::vector<UsbPipe*> idle;
    for (uint32_t i = 0; i < kIdle; ++i) {
        d.eps[16u + 1u + i].mps = 512;
        idle.push_back(b.open(d, uint8_t(1u + i), true, 2, 512, 2, 4096));
        CHECK(usb_pipe_submit(b.hcd, idle[i], 0, 4096));
    }
    UsbPipe* const pk = b.open(key, 1, true, 3, 8, 2, 64, 10);
    CHECK(usb_pipe_submit(b.hcd, pk, 0, 8));
    b.serve(100);
    CHECK(k.asked >= 5u);
    for (uint32_t i = 0; i < kIdle; ++i) CHECK(d.eps[16u + 1u + i].asked > 0u);
    d.reply = pattern(64, 1);
    uint8_t buf[64];
    uint64_t t = b.core.now;
    CHECK_EQ(b.hcd->control_xfer(b.hcd, 3, UsbSpeed::kHigh, 64, make_setup(0x80u, 6u, 0x100u, 0, 64u), buf, 64u), 64);
    CHECK((b.core.now - t) < 5000000u);
    d.eps[2].mps = 512;
    UsbPipe* const po = b.open(d, 2, false, 2, 512, 4, 16384);
    const Bytes data = pattern(500000, 4);
    Stream so(b, po, data.size(), data);
    b.work = [&] { so.step(); };
    t = b.core.now;
    CHECK(b.serve(1000, [&] { return so.done(); }));
    CHECK(d.eps[2].rx == data);
    for (uint32_t i = 0; i < kIdle; ++i) d.eps[16u + 1u + i].tx.push_back(pattern(100, i));
    uint32_t got = 0;
    b.work = [&] {
        for (uint32_t i = 0; i < kIdle; ++i) {
            UsbXfer x{};
            if (usb_pipe_next(b.hcd, idle[i], &x)) got += x.len == 100u && memcmp(idle[i]->data(0), pattern(100, i).data(), 100) == 0;
        }
    };
    CHECK(b.serve(100, [&] { return got == kIdle; }));
    CHECK(b.core.most_busy <= 4u);
}

void test_unplug() {
    Bench b("unplugging", kBcm, "brcm,bcm2835-usb", true);
    b.plug(2);
    b.add(1, 2);
    Device& d = b.add(3, 2);
    d.eps[16u + 1u].mps = 512;
    Device& key = b.attach(4, 1, 1, 1);
    key.eps[16u + 1u].type = 3;
    UsbPipe* const p = b.open(d, 1, true, 2, 512, 4, 4096);
    UsbPipe* const pk = b.open(key, 1, true, 3, 8, 2, 64, 10);
    CHECK(usb_pipe_submit(b.hcd, p, 0, 4096) && usb_pipe_submit(b.hcd, p, 1, 4096) && usb_pipe_submit(b.hcd, pk, 0, 8));
    b.serve(20);
    // Closing and resetting a pipe takes its transfer off the bus.
    UsbPipe* const extra = b.open(d, 2, true, 2, 512, 2, 4096);
    d.eps[16u + 2u].mps = 512;
    CHECK(usb_pipe_submit(b.hcd, extra, 0, 4096));
    b.serve(5);
    CHECK(d.eps[16u + 2u].asked > 0u);
    usb_pipe_close(b.hcd, extra);
    const uint64_t asked = d.eps[16u + 2u].asked;
    b.serve(5);
    CHECK_EQ(d.eps[16u + 2u].asked, asked);

    b.core.unplug();
    b.core.devices.clear();
    uint32_t failed = 0;
    b.work = [&] {
        UsbXfer x{};
        while (usb_pipe_next(b.hcd, p, &x)) failed += x.state == XferState::kError;
        while (usb_pipe_next(b.hcd, pk, &x)) failed += x.state == XferState::kError;
    };
    CHECK(b.serve(50, [&] { return failed >= 2u; }));
    CHECK(b.hcd->ports_event(b.hcd));
    CHECK(b.hcd->port_changed(b.hcd, 0));
    CHECK(!b.hcd->port_changed(b.hcd, 0));
    CHECK(!b.hcd->port_connected(b.hcd, 0));
    b.work = [] {};
    usb_pipe_close(b.hcd, p);
    usb_pipe_close(b.hcd, pk);
    CHECK(!b.core.chan[0].on && !b.core.chan[1].on && !b.core.chan[2].on);
    CHECK(b.plug(1) == UsbSpeed::kFull);
    Device& n = b.add(3, 1);
    bulk(b, n, 64, 5000);

    // A channel that does not halt costs a reset of the core, not the controller.
    n.eps[16u + 5u].mps = 64;
    UsbPipe* const dead = b.open(n, 5, true, 2, 64, 2, 4096);
    CHECK(usb_pipe_submit(b.hcd, dead, 0, 4096));
    b.serve(5);
    b.core.stuck = true;
    const uint32_t resets = b.core.resets;
    usb_pipe_close(b.hcd, dead);
    b.core.unplug();
    b.serve(5);
    b.core.plug(1);
    CHECK(b.hcd->port_changed(b.hcd, 0));
    UsbSpeed s{};
    CHECK(b.hcd->port_reset(b.hcd, 0, &s));
    CHECK(b.core.resets > resets);
    n.reply = pattern(18, 1), n.mps0 = 64;
    uint8_t buf[18];
    CHECK_EQ(b.hcd->control_xfer(b.hcd, 3, UsbSpeed::kFull, 64, make_setup(0x80u, 6u, 0x100u, 0, 18u), buf, 18u), 18);
}

} // namespace

int32_t usr::host_ring_call(abi::IoRing&, const abi::Sqe& sqe) {
    switch (abi::OpCode(sqe.opcode)) {
    case abi::OpCode::kDmaAlloc: return g_mem->alloc(uint32_t(sqe.len), reinterpret_cast<uint64_t*>(uintptr_t(sqe.aux[1])), reinterpret_cast<uint64_t*>(uintptr_t(sqe.aux[0]))) ? abi::kErrOk : abi::kErrNoMem;
    case abi::OpCode::kAdvise: g_mem->sync(uintptr_t(sqe.addr), sqe.len); return g_mem->noncoherent ? abi::kErrOk : abi::kErrNotImpl;
    case abi::OpCode::kIrqClaim: return 0;
    case abi::OpCode::kYield: return 0;
    default: check(false, "unexpected system call", sqe.opcode); return abi::kErrInval;
    }
}
void* usr::malloc(size_t n) { return ::malloc(n); }
void usr::free(void* p) { ::free(p); }
void usr::init_heap(abi::IoRing*) {}
uint32_t usr::host_mmio_read(uintptr_t addr, uint32_t) { return g_core->read(uint32_t(addr - kRegs)); }
void usr::host_mmio_write(uintptr_t addr, uint32_t, uint32_t val) { g_core->write(uint32_t(addr - kRegs), val); }

int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    test_core();
    test_control();
    test_bulk();
    test_interrupt();
    test_isoc();
    test_channels();
    test_unplug();
    printf("dwc2: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
