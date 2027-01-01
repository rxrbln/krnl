// EHCI and OHCI drivers against controllers that walk the schedules in memory, with a coherent cache and with one that DMA bypasses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb.h"
#include "model.h"

#include <algorithm>
#include <cstdlib>

using namespace usb;

namespace {

Memory* g_mem = nullptr;
struct Host* g_host = nullptr;
int g_checks = 0, g_failed = 0;
const char* g_test = "";
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(printf("FAIL %s, line %d: %s\n", g_test, __LINE__, #c))))

Bytes pattern(size_t n, uint32_t seed) {
    Bytes b(n);
    for (size_t i = 0; i < n; ++i) seed = seed * 1103515245u + 12345u, b[i] = uint8_t(seed >> 16);
    return b;
}

// A device: endpoint 0 answers `reply`, IN endpoints give what `in` holds, OUT endpoints collect.
struct Host {
    Bytes regs = Bytes(0x1000), reply{}, setup{}, out{}, control_out{};
    std::deque<uint8_t> in{};
    uint32_t allocs = 0, uncached = 0;

    uintptr_t base() { return reinterpret_cast<uintptr_t>(regs.data()); }
    uint32_t& r(uint32_t off) { return *reinterpret_cast<uint32_t*>(&regs[off]); }
    static uint32_t rd(uint64_t pa) { uint32_t v = 1; if (const uint8_t* p = g_mem->dma(pa, 4)) memcpy(&v, p, 4); return v; }
    static void wr(uint64_t pa, uint32_t v) { if (uint8_t* p = g_mem->dma(pa, 4)) memcpy(p, &v, 4); }

    // One transfer; returns its length
    uint32_t token(uint32_t pid, uint32_t ep, uint32_t pa, uint32_t len) {
        uint8_t* p = g_mem->dma(pa, len);
        if (len && !p) return 0;
        if (pid == 2u) return setup.assign(p, p + len), len;
        if (pid == 0u) {
            Bytes& to = ep ? out : control_out;
            if (len) to.insert(to.end(), p, p + len);
            return len;
        }
        uint32_t n = 0;
        if (!ep) { n = std::min<uint32_t>(len, uint32_t(reply.size())); if (n) memcpy(p, reply.data(), n); }
        else for (; n < len && !in.empty(); ++n) p[n] = in.front(), in.pop_front();
        return n;
    }
    virtual void step() = 0;
    virtual ~Host() = default;
};

struct Ehci : Host {
    static constexpr uint32_t kOp = 0x10;
    uint32_t resets = 0;
    Ehci() { r(0) = 0x01000000u | kOp; r(4) = 0x1101u; r(8) = 0; r(0xB0) = 0x5u; }

    void queue(uint32_t qh) {
        const uint32_t chars = rd(qh + 4u), ep = chars >> 8 & 15u;
        for (uint32_t td = rd(qh + 16u); !(td & 1u); td = rd(qh + 16u)) {
            const uint32_t tok = rd(td + 8u), len = tok >> 16 & 0x7FFFu;
            if (!(tok & 0x80u)) return;
            if (ep && (tok >> 8 & 3u) == 1u && in.empty()) return; // NAK
            const uint32_t n = token(tok >> 8 & 3u, ep, rd(td + 12u), len);
            wr(td + 8u, (tok & ~0x7FFF0080u) | (len - n) << 16);
            const uint32_t alt = rd(td + 4u);
            wr(qh + 16u, n < len && !(alt & 1u) ? alt : rd(td));
        }
    }
    void isoc(uint32_t itd, uint32_t u) {
        const uint32_t p0 = rd(itd + 0x24u), p1 = rd(itd + 0x28u), t = rd(itd + 4u + u * 4u);
        if (!(t >> 31)) return;
        const uint32_t mps = p1 & 0x7FFu, mult = rd(itd + 0x2Cu) & 3u;
        uint32_t at = (rd(itd + 0x24u + (t >> 12 & 7u) * 4u) & ~0xFFFu) | (t & 0xFFFu);
        uint32_t left = t >> 16 & 0xFFFu, actual = 0;
        for (uint32_t i = 0; i < mult && left; ++i) {
            const uint32_t want = std::min(mps, left);
            const uint32_t n = token(p1 >> 11 & 1u, p0 >> 8 & 15u, at, want);
            at += n, left -= n, actual += n;
            if (n < want) break;
        }
        wr(itd + 4u + u * 4u, (t & 0x0000FFFFu) | actual << 16);
    }
    void step() override {
        uint32_t &cmd = r(kOp), &sts = r(kOp + 4u);
        if (cmd & 2u) {
            ++resets;
            for (uint32_t off = kOp; off < 0x100u; off += 4u) if (off != 0xB0u) r(off) = 0;
            r(0xB0) &= ~0x40u;
        }
        sts = (cmd & 1u ? 0u : 1u << 12) | (cmd >> 4 & 1u) << 14 | (cmd >> 5 & 1u) << 15 | (cmd & 0x40u ? 0x20u : 0u);
        cmd &= ~0x40u;
        if (!(cmd & 1u)) return;
        uint32_t& frame = r(kOp + 0xCu);
        frame = (frame + 8u) & 0x3FFFu;
        for (uint32_t u = 0; cmd & 0x10u && u < 8u; ++u) {
            uint32_t at = rd(r(kOp + 0x14u) + (frame >> 3 & 0x3FFu) * 4u);
            for (uint32_t g = 0; !(at & 1u) && g < 100u; ++g, at = rd(at & ~0x1Fu)) (at & 6u) == 2u ? queue(at & ~0x1Fu) : isoc(at & ~0x1Fu, u);
        }
        if (cmd & 0x20u) {
            const uint32_t head = r(kOp + 0x18u);
            uint32_t at = rd(head) & ~0x1Fu;
            for (uint32_t g = 0; at != head && g < 100u; ++g, at = rd(at) & ~0x1Fu) queue(at);
        }
    }
};

struct Ohci : Host {
    Ohci() { r(0) = 0x10u; r(0x48) = 1u; }

    void queue(uint32_t ed) {
        for (uint32_t g = 0; ed && g < 100u; ++g, ed = rd(ed + 12u)) {
            const uint32_t flags = rd(ed), ep = flags >> 7 & 15u;
            if (flags & 1u << 14) continue;
            for (uint32_t td = rd(ed + 8u) & ~0xFu; td != (rd(ed + 4u) & ~0xFu); td = rd(ed + 8u) & ~0xFu) {
                const uint32_t f = rd(td), be = rd(td + 12u);
                if (flags & 1u << 15) {
                    const uint32_t psw = rd(td + 16u), at = (rd(td + 4u) & ~0xFFFu) | (psw & 0xFFFu);
                    const uint32_t n = token(flags >> 11 & 1u ? 0u : 1u, ep, at, be - at + 1u);
                    wr(td + 16u, (psw & ~0xFFFFu) | (flags >> 11 & 1u ? 0u : n));
                } else {
                    const uint32_t dp = f >> 19 & 3u, cbp = rd(td + 4u), len = cbp ? be - cbp + 1u : 0u;
                    if (ep && dp == 2u && in.empty()) break; // NAK
                    const uint32_t n = token(dp == 0u ? 2u : dp == 1u ? 0u : 1u, ep, cbp, len);
                    wr(td + 4u, n < len ? cbp + n : 0u);
                }
                wr(td, f & 0x0FFFFFFFu);
                wr(ed + 8u, rd(td + 8u));
            }
        }
    }
    void step() override {
        const uint32_t control = r(4), hcca = r(0x18);
        if ((control >> 6 & 3u) != 2u) return;
        const uint32_t frame = (rd(hcca + 0x80u) + 1u) & 0xFFFFu;
        wr(hcca + 0x80u, frame);
        if (control & 4u) queue(rd(hcca + (frame & 31u) * 4u));
        if (control & 0x10u) queue(r(0x20));
        if (control & 0x20u) queue(r(0x28));
    }
};

UsbPipe* open(UsbHcd* hcd, uint8_t ep, bool is_in, uint16_t mps, uint32_t size, bool intr, bool isoc, UsbSpeed speed) {
    auto* p = new UsbPipe{};
    UsbDevice dev{};
    dev.addr = 5, dev.speed = speed, dev.ep0_max_pkt = 64;
    usb_pipe_endpoint(p, dev, ep, is_in, mps);
    p->is_intr = intr, p->is_isoc = isoc;
    p->slots = p->bufs = 4, p->buf_size = size;
    CHECK(usb_pipe_open(hcd, p));
    return p;
}

void close(UsbHcd* hcd, UsbPipe* p) {
    usb_pipe_close(hcd, p);
    delete p;
}

// Buffers in turn, several rounds, so that every one is used again with other data
void stream(UsbHcd* hcd, UsbPipe* p, uint32_t size, bool dirty) {
    Bytes want{}, got{};
    for (uint32_t round = 0; round < 6u; ++round) {
        for (uint32_t i = 0; i < p->bufs; ++i) {
            const uint32_t len = i == 3u && !p->is_isoc ? size - 100u : size; // the last one is short
            const Bytes b = pattern(len, round * 8u + i + 1u);
            want.insert(want.end(), b.begin(), b.end());
            if (p->is_in) g_host->in.insert(g_host->in.end(), b.begin(), b.end());
            else memcpy(p->data(i), b.data(), len);
            if (p->is_in && dirty) memset(p->data(i), 0xEE, size); // the CPU used the buffer before
            CHECK(usb_pipe_submit(hcd, p, i, size - (p->is_in ? 0u : size - len)));
            if (p->is_in && !p->is_isoc && len < size) for (uint32_t t = 0; t < 64u && !g_host->in.empty(); ++t) usb_sleep_ms(*hcd->ring, 1u);
        }
        for (uint32_t i = 0; i < p->bufs; ++i) {
            UsbXfer x{};
            bool done = false;
            for (uint32_t t = 0; t < 200u && !(done = usb_pipe_next(hcd, p, &x)); ++t) usb_sleep_ms(*hcd->ring, 1u);
            CHECK(done && x.state == XferState::kDone);
            if (done && p->is_in) got.insert(got.end(), p->data(x.buf), p->data(x.buf) + x.len);
        }
    }
    CHECK((p->is_in ? got : g_host->out) == want);
    g_host->out.clear();
}

void run(const char* name, bool ehci, bool ingenic) {
    g_test = name;
    Faults fault{};
    Memory mem{fault};
    mem.noncoherent = ingenic;
    g_mem = &mem;
    Ehci e;
    Ohci o;
    g_host = ehci ? static_cast<Host*>(&e) : &o;
    abi::IoRing ring{};
    UsbHcd* hcd = ehci ? probe_ehci_mmio(ring, e.base(), e.regs.size(), nullptr, ingenic) : probe_ohci_mmio(ring, o.base(), nullptr, ingenic);
    CHECK(hcd != nullptr);
    if (!hcd) return;
    if (ehci) CHECK(e.resets == 1u && e.r(0xB0) == (ingenic ? 0x45u : 0x5u));
    CHECK(hcd->dma_syncs == ingenic && (g_host->uncached != 0u) == ingenic);
    const UsbSpeed speed = ehci ? UsbSpeed::kHigh : UsbSpeed::kFull;

    for (uint32_t i = 1; i < 6u; ++i) {
        g_host->reply = pattern(18u + i, i);
        Bytes got(64);
        CHECK(hcd->control_xfer(hcd, 5, speed, 64, make_setup(0x80u, 6u, 0x100u, 0, 64u), got.data(), 64u) == int32_t(18u + i));
        got.resize(18u + i);
        CHECK(got == g_host->reply && g_host->setup.size() == 8u && g_host->setup[1] == 6u);
        Bytes data = pattern(40, i + 50u);
        g_host->control_out.clear();
        CHECK(hcd->control_xfer(hcd, 5, speed, 64, make_setup(0x21u, 9u, 0, 0, 40u), data.data(), 40u) == 40);
        CHECK(g_host->control_out == data && g_host->setup[1] == 9u);
    }
    const uint16_t bulk = ehci ? 512 : 64;
    UsbPipe* const in = open(hcd, 1, true, bulk, 4096, false, false, speed);
    UsbPipe* const out = open(hcd, 2, false, bulk, 4096, false, false, speed);
    UsbPipe* const intr = open(hcd, 3, true, 64, 256, true, false, speed);
    stream(hcd, out, 4096, true);
    stream(hcd, in, 4096, true);
    stream(hcd, intr, 256, true);
    for (UsbPipe* p : {in, out, intr}) close(hcd, p);
    for (const bool is_in : {false, true}) {
        UsbPipe* const iso = open(hcd, 4, is_in, 192, 256, false, true, speed);
        stream(hcd, iso, 192, true);
        close(hcd, iso);
    }
    if (ehci) {
        for (uint32_t additional = 1; additional <= 2; ++additional) {
            for (const bool is_in : {false, true}) {
                const uint16_t mps = static_cast<uint16_t>(512u | additional << 11);
                UsbPipe* const iso = open(hcd, 4, is_in, mps, 4096, false, true, speed);
                const uint32_t len = 512u * (additional + 1u);
                CHECK(!usb_pipe_submit(hcd, iso, 0, len + 1u) && iso->tail == 0);
                stream(hcd, iso, len, true);
                close(hcd, iso);
            }
        }
    }
    const uint64_t syncs = mem.syncs;
    CHECK(ingenic ? syncs != 0u : syncs == 0u);
    CHECK(g_host->allocs > g_host->uncached); // data buffers stay in cached memory
    for (const std::string& f : fault.list) printf("model: %s\n", f.c_str());
    CHECK(fault.list.empty());
    hcd->stop(hcd);
}

} // namespace

int32_t usr::host_ring_call(abi::IoRing&, const abi::Sqe& sqe) {
    switch (abi::OpCode(sqe.opcode)) {
    case abi::OpCode::kDmaAlloc: {
        const bool uncached = sqe.op_flags & abi::kDmaUncached;
        if (!g_mem->alloc(uint32_t(sqe.len), reinterpret_cast<uint64_t*>(uintptr_t(sqe.aux[1])), reinterpret_cast<uint64_t*>(uintptr_t(sqe.aux[0])), uncached)) return abi::kErrNoMem;
        ++g_host->allocs;
        g_host->uncached += uncached;
        return abi::kErrOk;
    }
    case abi::OpCode::kAdvise: g_mem->sync(uintptr_t(sqe.addr), sqe.len); return abi::kErrOk;
    case abi::OpCode::kYield:
    case abi::OpCode::kSleep: g_host->step(); return 0;
    default: ++g_failed; printf("unexpected system call %u\n", unsigned(sqe.opcode)); return abi::kErrInval;
    }
}
void* usr::malloc(size_t n) { return ::malloc(n); }
void usr::free(void* p) { ::free(p); }
void usr::init_heap(abi::IoRing*) {}

int main(int argc, char** argv) {
    static const struct { const char* name; bool ehci, ingenic; } kRuns[] = {
        {"ehci", true, false}, {"ehci ingenic", true, true}, {"ohci", false, false}, {"ohci ingenic", false, true}};
    // The DMA pool of the USB core outlives a controller, so each run is a process of its own.
    if (argc == 2) {
        const auto& r = kRuns[atoi(argv[1]) & 3];
        run(r.name, r.ehci, r.ingenic);
        printf("%s: %d checks, %d failed\n", r.name, g_checks, g_failed);
        return g_failed != 0;
    }
    int rc = 0;
    for (int i = 0; i < 4; ++i) rc |= system((std::string(argv[0]) + " " + std::to_string(i)).c_str());
    return rc != 0;
}
