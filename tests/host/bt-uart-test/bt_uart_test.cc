// Bluetooth over the UART against models of the PL011, the 16550 of the BCM2712 and the chip behind them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include <deque>
#include <map>
#include <vector>

#include "bt/drivers/uart_hci.cc"

namespace {

using Bytes = std::vector<uint8_t>;
constexpr uintptr_t kRegs = 0x40000000u;

struct Case {
    const char* board;
    bool ns16550, flow;
    uint32_t irq, clock_hz;
    uint16_t subversion;
    const char* file;
    uint32_t speed; // in the end
};
constexpr Case kPi3{"raspberrypi,3-model-b", false, false, 57, 48'000'000, 0x2209, "BCM43430A1", 115200};
constexpr Case kPi4{"raspberrypi,4-model-b", false, true, 153, 48'000'000, 0x6119, "BCM4345C0", 2'000'000};
constexpr Case kPi5{"raspberrypi,5-model-b", true, true, 308, 96'000'000, 0x6119, "BCM4345C0", 2'000'000};

std::map<std::string, Bytes> g_files;
std::vector<std::string> g_open;

struct Model {
    Case c;
    std::map<uint32_t, uint32_t> regs;
    uint32_t divisor = 0; // 16550
    std::deque<uint8_t> tx, rx, out; // FIFOs of the UART, what the chip has to say
    Bytes in;
    std::vector<uint16_t> commands;
    std::vector<Bytes> acl;
    Bytes address, written;
    uint32_t baud = 115200, garbled = 0, overruns = 0;
    double credit = 0;
    uint64_t at = 0;
    bool present = true, loading = false, patched = false, overrun = false;

    explicit Model(const Case& k) : c(k) {}
    size_t depth() const { return c.ns16550 ? 32 : 16; }
    double host_baud() const {
        if (c.ns16550) return divisor ? c.clock_hz / 16.0 / divisor : 0;
        const double d = regs.count(0x24) ? regs.at(0x24) + regs.at(0x28) / 64.0 : 0;
        return d ? c.clock_hz / 16.0 / d : 0;
    }
    bool on() const {
        return c.ns16550 ? regs.count(0x0C) && regs.at(0x0C) == 3 && (regs.at(0x10) & 2) : regs.count(0x30) && (regs.at(0x30) & 0x301) == 0x301 && regs.at(0x2C) == 0x70;
    }
    bool host_flow() const { return c.ns16550 ? regs.at(0x10) & 0x20 : (regs.at(0x30) & 0xC000) == 0xC000; }
    bool matched() const { return host_baud() > baud * 0.98 && host_baud() < baud * 1.02; }
    bool irq_on() const { return c.ns16550 ? regs.count(4) && (regs.at(4) & 1) : regs.count(0x38) && (regs.at(0x38) & 0x50) == 0x50; }

    void say(const Bytes& b) { out.insert(out.end(), b.begin(), b.end()); }
    void complete(uint16_t op, const Bytes& more = {}, uint8_t status = 0) {
        Bytes e{4, 0x0E, uint8_t(4 + more.size()), 1, uint8_t(op), uint8_t(op >> 8), status};
        e.insert(e.end(), more.begin(), more.end());
        say(e);
    }
    void command(uint16_t op, const Bytes& p) {
        commands.push_back(op);
        if (loading && op != 0xFC4C && op != 0xFC4E) return void(++garbled);
        switch (op) {
        case 0x0C03: return complete(op);
        case 0x1001: return complete(op, {7, 0, 0, 7, 15, 0, uint8_t(c.subversion), uint8_t(c.subversion >> 8)});
        case 0xFC2E: loading = true; return complete(op);
        case 0xFC4C: written.insert(written.end(), p.begin() + 4, p.end()); return complete(op);
        case 0xFC4E: complete(op); loading = false, patched = true, restart = true; return;
        case 0xFC01: address = p; return complete(op);
        case 0xFC18: next_baud = uint32_t(p[2] | p[3] << 8 | p[4] << 16 | p[5] << 24); return complete(op);
        default: return complete(op, {}, 1);
        }
    }
    bool restart = false;
    uint32_t next_baud = 0;
    void take(uint8_t b) {
        in.push_back(b);
        if (in[0] == 1 && in.size() >= 4 && in.size() == 4u + in[3]) command(uint16_t(in[1] | in[2] << 8), Bytes(in.begin() + 4, in.end())), in.clear();
        else if (in[0] == 2 && in.size() >= 5 && in.size() == 5u + (in[3] | in[4] << 8)) acl.push_back(in), in.clear();
        else if (in[0] != 1 && in[0] != 2) ++garbled, in.clear();
    }
    void run() {
        credit += double(fake::now_us - at) * host_baud() / 10e6;
        at = fake::now_us;
        for (; credit >= 1; credit -= 1) {
            if (!on()) continue;
            if (!tx.empty()) {
                const uint8_t b = tx.front();
                tx.pop_front();
                if (present) matched() ? take(b) : void(++garbled);
            }
            if (!out.empty() && present) {
                if (rx.size() < depth()) {
                    rx.push_back(matched() ? out.front() : uint8_t(0xEE));
                    out.pop_front();
                } else if (!host_flow()) {
                    out.pop_front(), overrun = true, ++overruns;
                }
            } else if (out.empty()) {
                if (next_baud) baud = next_baud, next_baud = 0;
                if (restart) baud = 115200, restart = false;
            }
        }
        fake::irq_pending = irq_on() && !rx.empty();
    }
    uint32_t pop() {
        if (rx.empty()) return 0;
        uint32_t v = rx.front();
        rx.pop_front();
        if (overrun && !c.ns16550) v |= 1u << 11, overrun = false;
        return v;
    }
    uint32_t read(uint32_t off) {
        if (c.ns16550) {
            if (off == 0) return pop();
            if (off != 0x14) return regs[off];
            const uint32_t v = (rx.empty() ? 0 : 1) | (overrun ? 2 : 0) | (tx.empty() ? 0x60 : 0);
            overrun = false;
            return v;
        }
        if (off == 0) return pop();
        if (off == 0x18) return (tx.empty() ? 0 : 8) | (rx.empty() ? 0x10 : 0) | (tx.size() >= depth() ? 0x20 : 0);
        return regs[off];
    }
    void write(uint32_t off, uint32_t v) {
        if (c.ns16550) {
            const bool dlab = regs[0x0C] & 0x80;
            if (dlab && off == 0) return void(divisor = (divisor & 0xFF00) | v);
            if (dlab && off == 4) return void(divisor = (divisor & 0xFF) | v << 8);
            if (off == 0) return push(v);
            if (off == 8 && (v & 2)) rx.clear();
        } else if (off == 0) {
            return push(v);
        }
        regs[off] = v;
    }
    void push(uint32_t v) {
        if (tx.size() >= depth()) ++garbled;
        else tx.push_back(uint8_t(v));
    }
};
Model* g_model = nullptr;

bool answer(const abi::Sqe& q, int32_t& r) {
    auto* at = reinterpret_cast<char*>(static_cast<uintptr_t>(q.addr));
    const auto op = static_cast<abi::OpCode>(q.opcode);
    // As in the kernel: the deadline of a wait that is not repeated does not end a later one
    static uint64_t last;
    if (const uint64_t call = uint64_t{q.opcode} << 32 | q.op_flags; call != last) fake::sleep_until = 0, last = call;
    const Case& c = g_model->c;
    if (op == abi::OpCode::kDevMap && q.op_flags == abi::kDevMapPlatform) {
        if (q.aux[0]) return r = abi::kErrNoEnt, true;
        abi::PlatformDevInfo d{};
        d.mmio_va = kRegs, d.mmio_size = c.ns16550 ? 0x20 : 0x200, d.irq = c.irq, d.kind = abi::kPlatformBcmBtUart, d.clock_hz = c.clock_hz;
        for (uint8_t i = 0; i < 6; ++i) d.mac[i] = uint8_t(0x10 + i);
        snprintf(d.compat, sizeof(d.compat), "%s", c.board);
        std::memcpy(at, &d, sizeof(d));
        return r = 0, true;
    }
    if (op == abi::OpCode::kDevMap && q.op_flags == abi::kDevMapDtProp) {
        const std::string name(reinterpret_cast<const char*>(static_cast<uintptr_t>(q.aux[1])), size_t(q.aux[2]));
        const std::string compat = c.ns16550 ? "brcm,bcm7271-uart" : "arm,pl011";
        if (name == "uart-has-rtscts") return r = c.flow ? 0 : abi::kErrNoEnt, true;
        if (name != "compatible") return r = abi::kErrNoEnt, true;
        if (q.len) std::memcpy(at, compat.c_str(), compat.size() + 1);
        return r = int32_t(compat.size() + 1), true;
    }
    if (op == abi::OpCode::kOpen) {
        const std::string path(at, q.len);
        if (path.rfind("/dev/", 0) == 0) return false;
        if (!g_files.count(path)) return r = abi::kErrNoEnt, true;
        g_open.push_back(path);
        return r = 99 + int32_t(g_open.size()), true;
    }
    if (op != abi::OpCode::kRead || q.handle < 100) return false;
    const Bytes& f = g_files[g_open[q.handle - 100]];
    const size_t from = q.aux[1] < f.size() ? size_t(q.aux[1]) : f.size(), n = std::min<size_t>(f.size() - from, q.len);
    std::memcpy(at, f.data() + from, n);
    return r = int32_t(n), true;
}

void klog(const char* t, size_t n) { fake::log.append(t, n) += '\n'; }

Bytes firmware(size_t blocks) {
    Bytes f;
    for (size_t b = 0; b < blocks; ++b) {
        f.insert(f.end(), {0x4C, 0xFC, 0xFF, uint8_t(b), 0, 0x21, 0});
        for (uint32_t i = 0; i < 251; ++i) f.push_back(uint8_t(b * 7 + i));
    }
    f.insert(f.end(), {0x4E, 0xFC, 4, 0xFF, 0xFF, 0xFF, 0xFF});
    return f;
}

struct Rig {
    abi::IoRing ring;
    Model m;
    bt::UartHciTransport t;
    explicit Rig(const Case& c) : m(c) {
        usr::ring_init(ring);
        g_model = &m;
        g_open.clear();
        fake::now_us = 1, fake::sleep_until = 0, fake::irq_pending = false, fake::irq_works = true;
        fake::log.clear();
        usr::g_klog_sink = klog;
        fake::handler = answer;
        fake::device = [this] { m.run(); };
    }
    ~Rig() { fake::device = nullptr, fake::handler = nullptr; }
    bool logged(const char* s) const { return fake::log.find(s) != std::string::npos; }
};

void test_start(const Case& c) {
    g_files.clear();
    g_files["/lib/firmware/brcm/" + std::string(c.file) + "." + c.board + ".hcd"] = firmware(20);
    g_files["/lib/firmware/brcm/" + std::string(c.file) + ".hcd"] = {1, 2, 3, 4, 5, 6};
    Rig r(c);
    CHECK(r.t.probe(r.ring) && r.t.is_up());
    CHECK(r.m.patched && r.m.written.size() == 20 * 251 && !r.m.garbled && !r.m.overruns);
    CHECK(r.m.baud == c.speed && r.m.matched() && r.m.host_flow() == c.flow);
    CHECK((r.m.address == Bytes{0x10, 0x11, 0x12, 0x13, 0x14, 0x15}));
    CHECK(r.logged("firmware loaded (") && r.logged(c.file));
    CHECK(r.t.irq() == c.irq && r.m.irq_on());
    CHECK(!r.t.retry_firmware(1u << 20));

    // Packets of both kinds in one go, fetched late: with flow control none may get lost
    Bytes want_acl, want_evt, got_acl, got_evt;
    uint8_t buf[1028];
    for (uint32_t i = 0; i < 12; ++i) {
        Bytes a{2, 0x0B, 0x20, 0xF4, 0x01}, e{4, 0x13, 5, 1, 0x0B, 0, uint8_t(i), 0};
        for (uint32_t k = 0; k < 500; ++k) a.push_back(uint8_t(i + k));
        want_acl.insert(want_acl.end(), a.begin() + 1, a.end()), want_evt.insert(want_evt.end(), e.begin() + 1, e.end());
        r.m.say(a), r.m.say(e);
    }
    for (uint32_t i = 0; i < 100000; ++i) {
        usr::sleep_ms(r.ring, c.flow ? 3 : 1);
        size_t n = r.t.poll_event(buf, sizeof(buf));
        got_evt.insert(got_evt.end(), buf, buf + n);
        n = r.t.poll_acl(buf, sizeof(buf));
        got_acl.insert(got_acl.end(), buf, buf + n);
        if (got_acl.size() >= want_acl.size() && got_evt.size() >= want_evt.size()) break;
        if (fake::now_us > 60'000'000) break;
    }
    if (c.flow) CHECK(got_acl == want_acl && got_evt == want_evt);
    CHECK(c.flow ? !r.m.overruns : r.m.overruns == 0 || r.logged("lost bytes"));

    Bytes big(4 + 1021, 0x5A);
    big[0] = 0x0B, big[1] = 0, big[2] = 0xFD, big[3] = 3;
    CHECK(r.t.send_acl(big.data(), big.size()));
    usr::sleep_ms(r.ring, 200);
    CHECK(r.m.acl.size() == 1 && Bytes(r.m.acl[0].begin() + 1, r.m.acl[0].end()) == big);
}

void test_names() {
    for (const char* name : {"/nfs/firmware/brcm/BCM4345C0.hcd", "/lib/firmware/brcm/BCM4345C0.hcd", "/ext2/lib/firmware/brcm/BCM.raspberrypi,4-model-b.hcd"}) {
        g_files.clear();
        g_files[name] = firmware(3);
        Rig r(kPi4);
        CHECK(r.t.probe(r.ring) && r.m.patched);
    }
    g_files.clear();
    Case c = kPi4;
    c.subversion = 0x1234;
    Rig r(c);
    CHECK(r.t.probe(r.ring) && !r.m.patched && r.m.baud == 115200 && r.logged("no firmware known for chip 0x1234"));
}

void test_later_file() {
    g_files.clear();
    Rig r(kPi4);
    CHECK(r.t.probe(r.ring) && !r.m.patched && r.m.baud == 115200);
    CHECK(!r.t.retry_firmware(1000) && !r.t.retry_firmware(1500));
    g_files["/lib/firmware/brcm/BCM4345C0.hcd"] = firmware(2);
    CHECK(!r.t.retry_firmware(2500));
    CHECK(r.t.retry_firmware(3000) && r.t.is_up() && r.m.patched && r.m.baud == 2'000'000);
    CHECK(!r.t.retry_firmware(9000));
    g_files.clear();
    Rig n(kPi4);
    CHECK(n.t.probe(n.ring));
    for (uint32_t i = 1; i < 100; ++i) CHECK(!n.t.retry_firmware(i * 2000));
    CHECK(n.logged("no firmware file brcm/BCM4345C0.hcd") && n.t.is_up());
}

void test_failures() {
    g_files.clear();
    {
        Rig r(kPi3);
        r.m.present = false;
        CHECK(!r.t.probe(r.ring) && !r.t.is_up() && fake::now_us < 1'500'000 && !r.m.irq_on());
        uint8_t b[4]{};
        CHECK(!r.t.poll_event(b, 4) && !r.t.send_cmd(b, 4));
    }
    g_files["/lib/firmware/brcm/BCM43430A1.hcd"] = firmware(2);
    g_files["/lib/firmware/brcm/BCM43430A1.hcd"].resize(300); // cut off
    {
        Rig r(kPi3);
        CHECK(!r.t.probe(r.ring) && r.logged("firmware failed at (258 bytes)"));
    }
    g_files["/lib/firmware/brcm/BCM43430A1.hcd"] = firmware(2);
    g_files["/lib/firmware/brcm/BCM43430A1.hcd"].push_back(0x4C); // more should follow
    {
        Rig r(kPi3);
        CHECK(!r.t.probe(r.ring) && r.logged("firmware failed at (523 bytes)"));
    }
    g_files["/lib/firmware/brcm/BCM43430A1.hcd"].pop_back();
    {
        Rig r(kPi3);
        CHECK(r.t.probe(r.ring));
        r.m.say(Bytes(100, 4));
        usr::sleep_ms(r.ring, 50);
        uint8_t b[260];
        (void)r.t.poll_event(b, sizeof(b)), (void)r.t.poll_event(b, sizeof(b));
        CHECK(r.m.overruns && r.logged("the UART lost bytes"));
    }
    {
        Rig r(kPi3);
        fake::irq_works = false;
        CHECK(r.t.probe(r.ring) && r.m.patched);
    }
    {
        Rig r(kPi3);
        CHECK(r.t.probe(r.ring));
        r.m.say({4, 0x3E, 200});
        r.m.say(Bytes(200, 1));
        r.m.say({4, 0x13, 1, 9});
        uint8_t b[100];
        size_t n = 0;
        for (uint32_t i = 0; i < 200 && !n; ++i) usr::sleep_ms(r.ring, 1), n = r.t.poll_event(b, sizeof(b));
        CHECK(n == 3 && b[0] == 0x13 && b[2] == 9); // the one that is too long does not block the next
    }
}

} // namespace

namespace usr {
uint32_t host_mmio_read(uintptr_t addr, uint32_t) { return g_model->read(static_cast<uint32_t>(addr - kRegs)); }
void host_mmio_write(uintptr_t addr, uint32_t, uint32_t v) { g_model->write(static_cast<uint32_t>(addr - kRegs), v); }
} // namespace usr

int main() {
    test_start(kPi3);
    test_start(kPi4);
    test_start(kPi5);
    test_names();
    test_later_file();
    test_failures();
    return fake::result("bt_uart_test");
}
