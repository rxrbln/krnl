// Host test of net/drivers/ath9k/driver.cc: rings, interrupts and channel changes on a model of the DMA engines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <algorithm>

#include "chip.h"
#include "drivers/ath9k/driver.cc"

namespace {

using Bytes = std::vector<uint8_t>;

// Memory for DMA with bus addresses that are not the virtual ones
constexpr uint32_t kBus = 0x10000000;
alignas(4096) uint8_t g_dma[2 << 20];
size_t g_dma_used = 0;
net::wifi::WifiRadio g_radio;

template <class T> T* bus(uint32_t pa, size_t len = sizeof(T)) {
    CHECK(pa >= kBus && pa - kBus + len <= g_dma_used);
    return reinterpret_cast<T*>(g_dma + (pa - kBus));
}

// The engines read the link of the last descriptor again when they are started without a new pointer.
struct Engine {
    uint32_t next = 0, last = 0;
    bool on = false;
    bool ready() {
        if (!on) return false;
        if (!next && last) next = *bus<uint32_t>(last);
        return next != 0;
    }
};

// The other end of the Block Ack agreement: puts frames in order and answers what has arrived
struct AccessPoint {
    uint32_t next = 0, window = 0; // of the sender; 0: no agreement
    std::vector<Bytes> held = std::vector<Bytes>(64);
    std::vector<Bytes> got;
    uint32_t repeated = 0, skipped = 0, requests = 0, jumps = 0;

    void release(bool force) {
        while (!held[next % 64].empty() || force) {
            Bytes& f = held[next % 64];
            if (f.empty()) ++skipped;
            else got.push_back(std::move(f));
            f.clear();
            next = (next + 1) & 4095;
            force = false;
        }
    }
    void data(const Bytes& f) {
        const uint32_t seq = (f[22] | f[23] << 8) >> 4, ahead = (seq - next) & 4095;
        if (ahead >= 2048 || !held[seq % 64].empty()) {
            ++repeated;
            CHECK(f[1] & 8);
            return;
        }
        while (((seq - next) & 4095) >= window && ((seq - next) & 4095) < 2048) { // as an access point does it
            ++jumps;
            release(true);
        }
        held[seq % 64] = f;
        release(false);
    }
    void request(const Bytes& f) {
        ++requests;
        CHECK(f.size() == 20 && f[16] == 4 && f[17] == 0);
        const uint32_t to = (f[18] | f[19] << 8) >> 4;
        if (((to - next) & 4095) >= 2048) return; // a frame before it got through
        while (next != to && ((to - next) & 4095) < 2048) release(true);
        release(false);
    }
};

struct DmaChip : Chip {
    Engine rx, tx;
    std::vector<Bytes> sent;
    std::vector<uint32_t> rates;
    bool ack = true;
    uint32_t doubles = 0;
    AccessPoint ap;
    uint32_t fast_kbps = 1000000, slow_loss = 0; // faster frames get lost, others in slow_loss of 1000 cases
    uint32_t aggregates = 0, most = 0, resets = 0, wrong_class = 0, no_answer = 0, underruns = 0;
    bool deaf = false, stuck = false;

    uint32_t read(uint32_t r) override {
        switch (r) {
        case 0x0008: return rx.on ? 4 : 0;
        case 0x0840: return tx.on ? 1 : 0;
        case 0x0080: return at(0x80) | (at(0x84) & 1 ? 0x40 : 0) | (at(0x88) & 1 ? 0x100 : 0);
        }
        return Chip::read(r);
    }
    void write(uint32_t r, uint32_t v) override {
        switch (r) {
        case 0x000C: CHECK(!rx.on); rx = {v, 0, false}; return;
        case 0x0008: rx.on = v & 0x20 ? false : rx.on || (v & 4); return;
        case 0x0800: CHECK(!tx.on); tx = {v, 0, false}; return;
        case 0x0840: tx.on = tx.on || (v & 1); return;
        case 0x0880: if (v) tx.on = false; return;
        case 0x0080: at(0x80) &= ~v; return; // the transmit bits follow S0 and S1
        case 0x0084: case 0x0088: at(r) &= ~v; return;
        case 0x7000: if (v & 2) { rx = tx = {}; ++resets; stuck = false; } break;
        case 0x7040: if (!v) rx = tx = {}; break;
        }
        Chip::write(r, v);
    }

    // A frame from the air; false if there was no descriptor for it
    bool receive(const Bytes& frame, uint32_t status = 3, uint8_t snr = 40) {
        if (at(0x8048) & (1u << 5 | 1u << 25)) return false;
        if (!rx.ready()) {
            at(0x80) |= 0x10; // end of the list
            return false;
        }
        auto* d = bus<Ar5416RxDesc>(rx.next);
        if (d->ds_rxstatus[8] & 1) ++doubles;
        const size_t head = net::header_len(frame.data()), pad = head & 3;
        CHECK(frame.size() + pad + 4 <= (d->ds_ctl[1] & 0xFFF));
        auto* to = bus<uint8_t>(d->ds_data, frame.size() + pad);
        std::memcpy(to, frame.data(), head);
        std::memset(to + head, 0xEE, pad);
        std::memcpy(to + head + pad, frame.data() + head, frame.size() - head);
        d->ds_rxstatus[1] = static_cast<uint32_t>(frame.size() + pad + 4);
        d->ds_rxstatus[4] = static_cast<uint32_t>(snr) << 24;
        d->ds_rxstatus[8] = status;
        rx.last = rx.next;
        rx.next = d->ds_link;
        at(0x80) |= 1;
        return true;
    }
    static uint32_t kbps(uint32_t code, uint32_t flags) {
        return Rate{static_cast<uint8_t>(code), (flags & 1) != 0, (flags & 2) != 0}.kbps();
    }
    // Sends up to `n` frames or aggregates
    void transmit(unsigned n) {
        while (n-- && !stuck && tx.ready()) {
            std::vector<Ar5416TxDesc*> d;
            for (uint32_t at = tx.next;; at = d.back()->ds_link) {
                d.push_back(bus<Ar5416TxDesc>(at));
                tx.last = at;
                if (d.back()->ds_txstatus[9] & 1) ++doubles;
                CHECK((d.back()->ds_ctl[1] >> 30 & 1) == (d.size() > 1 || (d[0]->ds_ctl[1] >> 29 & 1)));
                if (!(d.back()->ds_ctl[1] >> 29 & 1)) break;
                CHECK(d.back()->ds_link);
            }
            const uint32_t *c = d[0]->ds_ctl, chains = reinterpret_cast<const EepromData*>(&eeprom[0x100])->base.tx_mask;
            std::vector<Bytes> frames;
            uint32_t whole = 0, pad = 0;
            for (auto* x : d) {
                const uint32_t len = x->ds_ctl[1] & 0xFFF, on_air = x->ds_ctl[0] & 0xFFF;
                const auto* p = bus<uint8_t>(x->ds_data, len);
                const uint32_t head = net::header_len(p), fill = len > head ? head & 3 : 0;
                CHECK(on_air == len - fill + 4);
                Bytes f(p, p + head);
                f.insert(f.end(), p + head + fill, p + len);
                frames.push_back(f);
                whole += pad + 4 + on_air;
                pad = (0u - on_air & 3) + (x->ds_ctl[6] >> 18 & 0xFF) * 4;
            }
            const bool aggregate = d.size() > 1, group = frames[0][4] & 1;
            if (aggregate) {
                ++aggregates;
                most = std::max(most, static_cast<uint32_t>(d.size()));
                CHECK((c[6] & 0xFFFF) == whole && whole < 65536 && (!ap.window || d.size() <= ap.window / 2));
            }

            // Each rate in turn, until one gets through
            uint32_t good = 0, final_rate = 0, failures = 0;
            for (unsigned i = 0; i < 4 && !good; ++i) {
                const uint32_t tries = c[2] >> (16 + 4 * i) & 15, code = c[3] >> (8 * i) & 0xFF, flags = c[7] >> (5 * i);
                if (!tries) { CHECK(i); break; }
                CHECK((flags >> 2 & 7) == chains && (code & 0x80 || !(flags & 3)) && (c[4 + i / 2] >> (16 * (i & 1)) & 0x7FFF));
                CHECK(!aggregate || code & 0x80);
                CHECK(!aggregate || (c[4 + i / 2] >> (16 * (i & 1)) & 0x7FFF) < 4200);
                const uint32_t loss = !ack ? 1000 : kbps(code, flags) > fast_kbps ? 970 : slow_loss;
                final_rate = i;
                for (failures = 0; failures < tries && !good; ++failures) {
                    at(0x804C) += (c[4 + i / 2] >> (16 * (i & 1)) & 0x7FFF) + 100;
                    if (group) { good = 1; break; }
                    for (unsigned k = 0; k < d.size(); ++k) if (static_cast<uint32_t>(rand()) % 1000 >= loss) good |= 1u << k;
                    if (good) break;
                }
            }
            for (unsigned k = 0; k < frames.size(); ++k) {
                if (!(good >> k & 1)) continue;
                sent.push_back(frames[k]);
                rates.push_back(c[3]);
                if (frames[k][0] == 0x84) ap.request(frames[k]);
                else if (ap.window && frames[k][0] == 0x88) ap.data(frames[k]);
            }
            auto& st = d.back()->ds_txstatus;
            st[1] = (good ? 1 : 2) | std::min(failures, 15u) << 8;
            st[9] = 1 | final_rate << 21;
            if (aggregate && good) {
                const uint32_t seq = (frames[0][22] | frames[0][23] << 8) >> 4;
                uint64_t map = 0;
                for (unsigned k = 0; k < frames.size(); ++k)
                    if (good >> k & 1) map |= uint64_t{1} << ((((frames[k][22] | frames[k][23] << 8) >> 4) - seq) & 63);
                st[9] |= seq << 1;
                st[3] = static_cast<uint32_t>(map);
                st[4] = static_cast<uint32_t>(map >> 32);
                if (deaf && rand() % 200 == 0) ++no_answer; // the chip got a status without the Block Ack
                else st[0] = 1u << 30;
                if (deaf && rand() % 200 == 0) { st[9] |= 5u << 28; ++wrong_class; }
            }
            if (deaf && rand() % 500 == 0) { st[1] |= 1u << 17; ++underruns; }
            tx.next = d.back()->ds_link;
            at(good ? 0x84 : 0x88) |= 1;
        }
        if (!stuck && !tx.ready()) tx.on = false;
    }
};

Bytes frame(uint32_t n, size_t len = 60) {
    Bytes f(len, static_cast<uint8_t>(n));
    f[0] = 8;
    f[4] = 0;
    std::memcpy(&f[24], &n, 4);
    return f;
}
uint32_t number(const uint8_t* f) {
    uint32_t n;
    std::memcpy(&n, f + 24, 4);
    return n;
}

} // namespace

intptr_t abi::sys_ring_enter(IoRing* ring, uintptr_t) {
    for (; ring->sq_head != ring->sq_tail; ++ring->sq_head) {
        Cqe& c = ring->cq[ring->cq_tail++ & ring->mask];
        c = Cqe{};
        c.user_data = ring->sq[ring->sq_head & ring->mask].user_data;
        c.result = kErrNotImpl;
    }
    return 0;
}

namespace usr {
void init_heap(abi::IoRing*) {}
abi::IoRing* heap_ring() { return nullptr; }
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
} // namespace usr

namespace net {
uintptr_t nic_dma_alloc(NicDev*, abi::IoRing&, uint32_t len, uint64_t* pa, uint64_t limit, bool) {
    CHECK(limit == kDma32);
    *pa = kBus + g_dma_used;
    const auto va = reinterpret_cast<uintptr_t>(g_dma + g_dma_used);
    g_dma_used += (len + 4095) & ~4095u;
    return va;
}
void nic_free(NicDev* n) { std::free(n); }
NicDev* wifi::wifi_create_nic(abi::IoRing&, const WifiRadio& r) {
    g_radio = r;
    return static_cast<NicDev*>(std::calloc(1, sizeof(NicDev)));
}
} // namespace net

int main() {
    DmaChip c;
    make_eeprom(c, 4, 0x16, false, -5);
    g_chip = &c;
    static abi::IoRing ring{};
    ring.mask = sizeof(ring.sq) / sizeof(ring.sq[0]) - 1;
    abi::PciDevInfo pci{};
    pci.vendor = 0x168c;
    pci.bar[0].va = 0x1000;
    pci.bar[0].flags = abi::kPciBarMapped;
    net::NicDev* nic = net::probe_ath9k_pci(ring, pci);
    CHECK(nic);
    if (!nic) return 1;
    net::wifi::WifiRadio& r = g_radio;
    CHECK(r.mac[5] == 4 && r.freq_count == 37);
    CHECK(c.rx.on && !(c.at(0x8048) & (1u << 5 | 1u << 25)) && (c.at(0x8048) & 0x18) == 0x18);

    const uint8_t* f;
    uint32_t len, token;
    int16_t rssi;
    auto pop = [&]() -> int64_t {
        if (!r.rx_80211(r.ctx, &f, &len, &rssi, &token)) return -1;
        const uint32_t n = number(f);
        r.rx_repost(r.ctx, token);
        return n;
    };

    // Reception in bursts of every size, also past the end of the list: none twice, none out of order
    srand(1);
    uint32_t in = 0, out = 0, lost = 0;
    std::vector<uint32_t> expect;
    for (unsigned round = 0; round < 3000; ++round) {
        for (unsigned n = rand() % 90; n--; ++in) {
            if (c.receive(frame(in))) expect.push_back(in);
            else ++lost;
        }
        for (unsigned n = rand() % 90; n--;) {
            const int64_t got = pop();
            if (got < 0) { CHECK(out == expect.size()); break; }
            CHECK(out < expect.size() && got == expect[out]);
            ++out;
        }
        r.ack_irq(r.ctx);
        CHECK(c.read(0x80) == 0);
    }
    while (pop() >= 0) ++out;
    CHECK(out == expect.size() && lost && !c.doubles && len == 60 && rssi == -55);
    // All but one descriptor can be filled.
    unsigned room = 0;
    while (c.receive(frame(in++))) ++room;
    CHECK(room == 63);
    while (pop() >= 0) {}
    // The padding after a header of 26 bytes is gone, only the last frame of an aggregate has a signal level.
    for (size_t size : {26, 27, 28, 29, 1000, 3887}) {
        Bytes q(size);
        for (size_t i = 0; i < size; ++i) q[i] = static_cast<uint8_t>(i * 7);
        q[0] = 0x88;
        q[1] = 2;
        CHECK(c.receive(q, 3 | 1u << 16 | 1u << 17, 0x80) && r.rx_80211(r.ctx, &f, &len, &rssi, &token));
        CHECK(len == size && !std::memcmp(f, q.data(), size) && rssi == -55);
        r.rx_repost(r.ctx, token);
    }
    // A status that never arrives must not stop the reception; the frame after it cannot be trusted.
    CHECK(c.receive(frame(1), 0) && !r.rx_has_pending(r.ctx) && pop() < 0);
    CHECK(c.receive(frame(2)) && r.rx_has_pending(r.ctx) && pop() < 0);
    CHECK(c.receive(frame(3)) && pop() == 3);
    // Bad frames are dropped and give their descriptor back.
    for (unsigned i = 0; i < 200; ++i) {
        CHECK(c.receive(frame(1), i & 1 ? 1 | 4 : 1 | 16));
        CHECK(pop() < 0);
    }
    CHECK(c.receive(frame(77)) && pop() == 77);

    // Transmission: each frame once and in order, whatever the engine does in between
    uint32_t queued = 0, refused = 0;
    c.sent.clear();
    c.rates.clear();
    for (unsigned round = 0; round < 3000; ++round) {
        for (unsigned n = rand() % 40; n--;) {
            const Bytes t = frame(queued);
            if (r.tx_80211(r.ctx, t.data(), t.size(), false)) ++queued;
            else ++refused;
        }
        c.transmit(rand() % 40);
        if (rand() % 3 == 0) r.tx_poll(r.ctx);
        if (rand() % 3 == 0) r.ack_irq(r.ctx);
    }
    for (unsigned i = 0; i < 4; ++i) { c.transmit(40); r.tx_poll(r.ctx); }
    CHECK(c.sent.size() == queued && refused && !c.doubles);
    bool order = true;
    for (uint32_t i = 0; i < c.sent.size(); ++i) order &= number(c.sent[i].data()) == i && c.sent[i].size() == 60;
    CHECK(order);
    r.ack_irq(r.ctx);
    CHECK(c.read(0x80) == 0);
    // The rate rises to the fastest one that gets through.
    r.set_ofdm_rates(r.ctx, 0xFF);
    auto settle = [&](uint32_t limit, uint32_t loss) {
        c.fast_kbps = limit;
        c.slow_loss = loss;
        for (unsigned i = 0; i < 6000; ++i) {
            const Bytes t = frame(i, 1500);
            r.tx_80211(r.ctx, t.data(), t.size(), false);
            c.transmit(4);
        }
        c.fast_kbps = 1000000;
        c.slow_loss = 0;
        return r.tx_rate(r.ctx);
    };
    CHECK(settle(1000000, 0) == 54 && settle(20000, 50) == 18 && settle(40000, 100) == 36 && settle(1000, 0) == 1);
    c.transmit(64);
    char text[320];
    auto count = [&](const char* name) {
        r.diag(r.ctx, text, sizeof(text));
        return static_cast<uint32_t>(std::atoi(std::strstr(text, name) + std::strlen(name)));
    };
    const uint32_t failed_then = count(" failed=");
    c.ack = false;
    Bytes probe = frame(1);
    r.tx_80211(r.ctx, probe.data(), probe.size(), true);
    c.transmit(1);
    r.tx_poll(r.ctx);
    c.ack = true;
    r.tx_80211(r.ctx, probe.data(), probe.size(), true);
    c.transmit(1);
    r.tx_poll(r.ctx);
    CHECK(c.rates.back() == 0x1B1B1B1Bu);
    CHECK(count(" failed=") == failed_then + 1);

    // A channel change with frames in both rings, also while net/wifi holds a frame
    const uint8_t ap[6]{2, 4, 6, 8, 10, 12};
    r.set_bssid(r.ctx, ap);
    for (unsigned i = 0; i < 100; ++i) {
        for (unsigned n = rand() % 70; n--;) c.receive(frame(5));
        for (unsigned n = rand() % 5; n--;) r.tx_80211(r.ctx, probe.data(), probe.size(), true);
        const bool held = r.rx_80211(r.ctx, &f, &len, &rssi, &token);
        CHECK(r.set_freq(r.ctx, i & 1 ? 2412 : 5180));
        CHECK(c.at(0x8008) == 0x08060402 && c.at(0x800C) == 0x0C0A);
        if (held) r.rx_repost(r.ctx, token);
        CHECK(pop() < 0);
        room = 0;
        while (c.receive(frame(room))) ++room;
        CHECK(room == 63);
        for (unsigned n = 0; n < room; ++n) CHECK(pop() == n);
        c.sent.clear();
        CHECK(r.tx_80211(r.ctx, probe.data(), probe.size(), true));
        c.transmit(5);
        CHECK(c.sent.size() == 1);
    }
    CHECK(!r.set_freq(r.ctx, 2484) && !r.set_freq(r.ctx, 4920));
    CHECK(!c.doubles);

    // Filter, radio switch and the periodic calibration
    CHECK((c.at(0x803C) & 0x210) == 0x10);
    r.set_filter(r.ctx, false);
    CHECK((c.at(0x803C) & 0x210) == 0x200);
    CHECK(r.set_radio(r.ctx, false) && !c.rx.on && !(c.at(0x24) & 1) && !r.tx_80211(r.ctx, probe.data(), 60, true));
    CHECK(r.set_freq(r.ctx, 2437) && !c.rx.on);
    CHECK(r.set_radio(r.ctx, true) && c.rx.on && c.receive(frame(9)) && pop() == 9);
    // The receiver is calibrated once enough frames came, then again after 20 minutes.
    r.maintain(r.ctx, 31000);
    CHECK(!(c.at(0x9920) & 0x800) && c.at(0x9920) & 0x10000);
    c.at(0x9C10) = c.at(0x9C14) = 1000000;
    c.measured = true;
    r.maintain(r.ctx, 32000);
    CHECK(c.at(0x9920) & 0x800);
    uint64_t before = c.writes;
    r.maintain(r.ctx, 33000);
    r.maintain(r.ctx, 50000);
    CHECK(c.writes == before);
    r.maintain(r.ctx, 61000);
    CHECK(c.writes != before);
    c.measured = false;
    for (uint32_t t = 91000; t < 1232000; t += 30000) r.maintain(r.ctx, t);
    CHECK(!(c.at(0x9920) & 0x10000));
    r.maintain(r.ctx, 1233000);
    CHECK(c.at(0x9920) & 0x10000);

    // 802.11n: the limits of this chip
    using net::wifi::Channel;
    using net::wifi::Phy;
    Channel ch{.width = 80, .streams = 2, .secondary = 1, .center80 = 42, .short_gi40 = true, .ampdu = 0x17};
    r.limit_channel(r.ctx, 5180, ch);
    CHECK(ch.width == 40 && ch.streams == 2 && ch.secondary == 1);
    ch = {.width = 40, .streams = 2, .secondary = -1, .short_gi40 = true, .ampdu = 0x17};
    r.limit_channel(r.ctx, 2412, ch);
    CHECK(ch.width == 20);

    struct Case { uint16_t freq; int8_t second; uint8_t streams, ampdu; uint32_t limit, loss, least; bool faults, outages; };
    static constexpr Case kCases[] = {
        {2437, 0, 2, 0x17, 1000000, 0, 130, false, false}, {2437, 1, 2, 0x17, 1000000, 0, 150, false, true}, {5240, -1, 2, 0x1B, 1000000, 100, 280, true, false},
        {5180, 1, 1, 0x17, 1000000, 20, 150, false, false}, {5180, 1, 2, 0x03, 100000, 100, 75, true, true}, {2412, 0, 1, 0x1C, 30000, 300, 19, true, false},
        {5745, 1, 2, 0x17, 1000000, 600, 100, true, true}};
    for (const Case& k : kCases) {
        CHECK(r.set_freq(r.ctx, k.freq) && !(c.at(0x9804) & 4));
        r.set_ofdm_rates(r.ctx, 0xFF);
        CHECK(!(c.at(0x803C) & 0x400));
        CHECK(r.set_phy(r.ctx, Phy::Ht, {.width = static_cast<uint8_t>(k.second ? 40 : 20), .streams = k.streams, .secondary = k.second, .short_gi40 = true, .ampdu = k.ampdu}));
        CHECK(((c.at(0x9804) >> 2 & 1) != 0) == (k.second != 0) && c.at(0x803C) & 0x400 && c.at(0x1040) >> 20 == 3);
        c.fast_kbps = k.limit;
        c.slow_loss = k.loss;
        c.deaf = k.faults;
        c.ap = {};
        uint32_t seq = 4000 + static_cast<uint32_t>(rand()) % 90, accepted = 0, refused_ba = 0; // past the end of the numbers
        c.ap.next = seq & 4095;
        const unsigned window = 16;
        CHECK(r.configure_ba(r.ctx, true, static_cast<uint16_t>(seq & 4095), window));
        c.ap.window = window;
        const uint32_t resets_before = c.resets, failed_before = count(" failed=");
        c.aggregates = c.most = c.no_answer = 0;
        uint32_t now = 2000000, mbps = 0;
        for (unsigned round = 0; round < 6000; ++round) {
            for (unsigned n = rand() % 24; n--;) {
                Bytes q = frame(accepted, static_cast<size_t>(rand() % 3 ? 1532 : rand() % 2 ? 60 : 3885));
                q[0] = 0x88;
                q[1] = 0x41;
                q[4] = 2;
                q[22] = static_cast<uint8_t>(seq << 4);
                q[23] = static_cast<uint8_t>(seq >> 4);
                std::memcpy(&q[28], &accepted, 4);
                q[24] = q[25] = 0;
                if (r.tx_80211(r.ctx, q.data(), q.size(), false)) { ++seq; ++accepted; }
                else ++refused_ba;
            }
            r.kick_ba(r.ctx);
            if (rand() % 50 == 0) r.tx_80211(r.ctx, probe.data(), probe.size(), true);
            c.ack = !k.outages || round % 1500 >= 100; // nobody answers for a while
            c.transmit(rand() % 4);
            if (rand() % 1000 == 0 && k.faults) c.stuck = true;
            if (rand() % 2) r.tx_poll(r.ctx);
            if (c.stuck) for (unsigned i = 0; i < 3; ++i) r.maintain(r.ctx, now += 1000);
            CHECK(!c.stuck);
            if (round >= 5000) mbps += r.tx_rate(r.ctx);
        }
        mbps /= 1000;
        c.fast_kbps = 1000000;
        c.slow_loss = 0;
        c.deaf = false;
        for (unsigned i = 0; i < 100; ++i) { c.transmit(4); r.tx_poll(r.ctx); }
        const uint32_t failed = count(" failed=") - failed_before;
        bool in_order = true;
        uint32_t last = 0;
        for (const Bytes& q : c.ap.got) {
            uint32_t n;
            std::memcpy(&n, &q[28], 4);
            in_order &= n >= last && n < accepted;
            last = n + 1;
        }
        std::printf("%u MHz %+d: %u frames, %u aggregates of up to %u, %u Mbit/s, %u given up, %u repeated, %u requests, %u jumps, %u resets\n", k.freq, k.second * 20,
                    accepted, c.aggregates, c.most, mbps, c.ap.skipped, c.ap.repeated, c.ap.requests, c.ap.jumps, c.resets - resets_before);
        CHECK(in_order && c.ap.got.size() + c.ap.skipped == accepted && c.ap.next == (seq & 4095));
        CHECK(k.outages ? c.ap.skipped && c.ap.requests : !c.ap.skipped && !c.ap.jumps);
        CHECK(c.ap.skipped <= failed && mbps >= k.least && c.aggregates > 1000 && c.most == window / 2 && refused_ba);
        CHECK(c.resets - resets_before >= c.no_answer && (k.faults || c.resets == resets_before));
        // The agreement ends with frames in the ring, all buffers come back.
        for (unsigned i = 0; i < 30; ++i) {
            Bytes q = frame(i, 100);
            q[0] = 0x88; q[4] = 2; q[24] = 0; q[22] = static_cast<uint8_t>(seq << 4); q[23] = static_cast<uint8_t>(seq >> 4); ++seq;
            r.tx_80211(r.ctx, q.data(), q.size(), false);
        }
        c.transmit(1);
        r.configure_ba(r.ctx, true, 0, 0);
        c.ap.window = 0;
        c.transmit(9);
        r.tx_poll(r.ctx);
        const auto* dev = static_cast<net::Ath9kDev*>(r.ctx);
        CHECK(dev->free_count == net::kTxBufs && dev->tx_cons == dev->tx_prod && !dev->ba_bursts && dev->ba_head == dev->ba_tail);
        CHECK(!c.doubles);
    }
    CHECK(c.wrong_class && c.underruns && (c.at(0x30) >> 4 & 63) > 8);
    // The key handshake uses the lowest rate, a group frame has no answer.
    Bytes key = frame(1, 131);
    key[0] = 0x08; key[1] = 1; key[4] = 2; key[30] = 0x88; key[31] = 0x8E;
    CHECK(r.tx_80211(r.ctx, key.data(), key.size(), false));
    c.transmit(1);
    CHECK(c.rates.back() == 0x0B0B0B0Bu);
    c.fast_kbps = 1000000;
    CHECK(r.set_freq(r.ctx, 2417));

    // A calibration that fails leaves the radio silent until a channel works again.
    c.cal_hangs = true;
    CHECK(!r.set_freq(r.ctx, 2462) && !r.tx_80211(r.ctx, probe.data(), 60, true) && !r.rx_has_pending(r.ctx));
    c.cal_hangs = false;
    CHECK(r.set_freq(r.ctx, 2462) && c.receive(frame(4)) && pop() == 4);
    // One reset for each lost tick would never let the channel settle: an idle queue is no reason.
    const uint32_t quiet = c.resets;
    for (uint32_t t = 3000000; t < 3020000; t += 1000) r.maintain(r.ctx, t);
    CHECK(c.resets == quiet);
    r.stop(r.ctx);
    CHECK(!c.rx.on && !(c.at(0x24) & 1));
    r.destroy(r.ctx);
    std::free(nic);
    std::printf("dma_test: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed != 0;
}
