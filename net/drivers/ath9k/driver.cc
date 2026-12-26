// Atheros AR9280 (Merlin 2.0, PCI 168c:002a) PCIe Wi-Fi driver: DMA rings and the net/wifi radio
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/ath9k/hw.h"
#include "drivers/ath9k/tx.h"
#include "drivers/nic.h"
#include "wifi/wifi.h"

namespace net {
namespace {

using namespace ath9k;

constexpr uint32_t kRxRing    = 64;
constexpr uint32_t kTxRing    = 64;
constexpr uint32_t kTxBufs    = 64;
constexpr uint32_t kTxReserve = 8;    // buffers for frames that are not part of the Block Ack agreement
constexpr uint32_t kBufStride = 4096; // the largest A-MSDU has 3839 bytes
constexpr uint32_t kRxBufLen  = 4032;
constexpr uint32_t kCalibrateMs = 30000, kReceiverMs = 1000, kReceiverAgainMs = 1200000, kStuckMs = 1000;
constexpr unsigned kBursts = 2;       // one on air, one waiting
constexpr uint8_t  kRetryBit = 8;     // in the second byte of a frame that was sent before
constexpr unsigned kMaxRetries = 10;  // of a frame, each time with several rates
// A descriptor must not cross a 4 KiB page.
static_assert(4096 % sizeof(Ar5416RxDesc) == 0 && 4096 % sizeof(Ar5416TxDesc) == 0);

constexpr uint16_t kFreqs[] = {
    2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
    5180, 5200, 5220, 5240, 5260, 5280, 5300, 5320,
    5500, 5520, 5540, 5560, 5580, 5600, 5620, 5640, 5660, 5680, 5700,
    5745, 5765, 5785, 5805, 5825
};
constexpr size_t kFreqCount = sizeof(kFreqs) / sizeof(kFreqs[0]), kFreqs2Ghz = 13;

// A frame under the Block Ack agreement, kept until the access point has it
struct BaFrame {
    enum : uint8_t { Queued, Sent, Done, Dropped } state;
    uint8_t  buf, retries;
    uint16_t len, seq;
};

// What a descriptor sends; the first one of an aggregate also describes the whole.
struct TxInfo {
    enum : uint8_t { None, Buffer, Agreement } owner;
    uint8_t  buf;
    uint32_t frame;   // of the agreement
    uint8_t  count;   // descriptors up to the one with the status
    bool     bar, rated;
    Series   series[4];
};

struct Ath9kDev {
    Hw       hw;
    uint8_t  bssid[6]{};
    bool     scanning = true;
    bool     radio_on = true;
    bool     running = false; // on a channel with DMA
    uint32_t calibrated_ms = 0, receiver_ms = 0, moving_ms = 0, moving_at = 0;
    bool     receiver_done = false;
    int16_t  last_rssi = -95;
    bool     rx_skip = false;

    uint32_t rx_ok = 0, rx_crc = 0, rx_phy = 0, rx_other = 0;
    uint32_t tx_sent = 0, tx_acked = 0, tx_failed = 0, tx_again = 0, resets = 0;

    // Free running counts: [rx_head, rx_armed) belongs to the chip. One descriptor less than the ring
    // has is armed, as the chip reads the link of the last one again to continue.
    volatile Ar5416RxDesc* rx_ring = nullptr;
    uint64_t rx_ring_pa = 0;
    uint8_t* rx_bufs = nullptr;
    uint64_t rx_bufs_pa = 0;
    uint32_t rx_head = 0, rx_armed = kRxRing - 1;

    volatile Ar5416TxDesc* tx_ring = nullptr;
    uint64_t tx_ring_pa = 0;
    uint8_t* tx_bufs = nullptr;
    uint64_t tx_bufs_pa = 0;
    uint32_t tx_prod = 0, tx_cons = 0;
    TxInfo   tx_info[kTxRing]{};
    uint8_t  free_bufs[kTxBufs]{};
    uint32_t free_count = 0;

    // Sent and queued frames of the agreement in order of their sequence number: [ba_head, ba_tail)
    BaFrame  ba_frames[kTxBufs]{};
    uint32_t ba_head = 0, ba_tail = 0;
    unsigned ba_window = 0;  // 0: no agreement
    unsigned ba_bursts = 0;  // on the ring
    bool     bar_due = false, reset_due = false;

    wifi::BlockAck ba{};
    RateControl rates{};
    bool     ht = false;
    uint32_t max_ampdu = 0;
    unsigned density_us = 0;

    uint32_t rd(uintptr_t r) const { return r32(hw.mmio, r); }
    void wr(uintptr_t r, uint32_t v) const { w32(hw.mmio, r, v); }
    volatile Ar5416RxDesc& rx(uint32_t n) const { return rx_ring[n % kRxRing]; }
    volatile Ar5416TxDesc& tx(uint32_t n) const { return tx_ring[n % kTxRing]; }
    TxInfo& info(uint32_t n) { return tx_info[n % kTxRing]; }
    BaFrame& ba_frame(uint32_t n) { return ba_frames[n % kTxBufs]; }
    uint8_t* buf(uint8_t n) const { return tx_bufs + n * kBufStride; }
    uint32_t buf_pa(uint8_t n) const { return static_cast<uint32_t>(tx_bufs_pa + n * kBufStride); }
    uint32_t tx_room() const { return kTxRing - 1 - (tx_prod - tx_cons); } // the chip reads the link of the last one again
    uint32_t rx_pa(uint32_t n) const { return static_cast<uint32_t>(rx_ring_pa + n % kRxRing * sizeof(Ar5416RxDesc)); }
    uint32_t tx_pa(uint32_t n) const { return static_cast<uint32_t>(tx_ring_pa + n % kTxRing * sizeof(Ar5416TxDesc)); }

    void arm_rx(uint32_t n) const;
    void halt();
    bool restart(uint16_t freq, int second = 0);
    void apply_filter() const;
    void set_queue() const { wr(kArDLclIfsBase, (ht ? 3u : 2u) << 20 | 1023u << 10 | 15u); } // AIFS, CWmax, CWmin
    void reclaim_tx();
    void complete(uint32_t first);
    void start_tx(uint32_t n);
    bool send(const uint8_t* frame, size_t len, bool is_mgmt, bool bar = false);
    bool send_ba(const uint8_t* frame, size_t len);
    void send_bar();
    void push_ba();
    void drop_ba();
    void poll_tx();
};

inline Ath9kDev* dev(void* ctx) { return static_cast<Ath9kDev*>(ctx); }

// The chip may use the descriptor as soon as the one before links to it.
void Ath9kDev::arm_rx(uint32_t n) const {
    volatile Ar5416RxDesc& d = rx(n);
    d.ds_link = 0;
    d.ds_data = abi::cpu_to_le32(static_cast<uint32_t>(rx_bufs_pa + n % kRxRing * kBufStride));
    d.ds_ctl[0] = 0;
    d.ds_ctl[1] = abi::cpu_to_le32(kRxBufLen);
    for (auto& s : d.ds_rxstatus) s = 0;
    nic_mb();
    rx(n - 1).ds_link = abi::cpu_to_le32(rx_pa(n));
    nic_mb();
}

void Ath9kDev::halt() {
    if (!running) return;
    running = false;
    wr(kArIer, kArIerDisable);
    (void)rd(kArIer);
    wr(kArDiagSw, rd(kArDiagSw) | kArDiagRxDis | kArDiagRxAbort);
    wr(kArCr, kArCrRxd);
    wr(kArQTxd, 0x3FFu);
    for (uint32_t i = 0; i < 1000u && ((rd(kArCr) & kArCrRxe) || (rd(kArQTxe) & 0x3FFu)); ++i) delay_us(10);
    wr(kArQTxd, 0);
}

// A channel needs the full reset. Frames of the agreement are sent again, others that were queued are lost.
bool Ath9kDev::restart(uint16_t freq, int second) {
    halt();
    ++resets;
    reset_due = false;
    for (; tx_cons != tx_prod; ++tx_cons) {
        TxInfo& t = info(tx_cons);
        if (t.owner == TxInfo::Buffer) free_bufs[free_count++] = t.buf;
        else if (t.owner == TxInfo::Agreement) {
            ba_frame(t.frame).state = BaFrame::Queued;
            buf(t.buf)[1] |= kRetryBit;
        }
        t.owner = TxInfo::None;
    }
    ba_bursts = 0;
    moving_at = tx_cons;
    receiver_done = false;
    if (!hw.set_channel(freq, second)) return false;
    for (uint32_t n = rx_head; n != rx_armed; ++n) arm_rx(n);
    wr(kArRxdp, rx_pa(rx_head));
    wr(kArCr, kArCrRxe);
    // net/wifi does the encryption
    wr(kArDiagSw, (rd(kArDiagSw) & ~(kArDiagRxDis | kArDiagRxAbort)) | kArDiagEncryptDis | kArDiagDecryptDis);
    running = true;
    apply_filter();
    set_queue();
    wr(kArImr, kArImrDefault);
    wr(kArImrS0, 1u); // queue 0: done
    wr(kArImrS1, 1u); // and failed
    wr(kArIer, kArIerEnable);
    return true;
}

void Ath9kDev::apply_filter() const {
    wr(kArBssId0, bssid[0] | bssid[1] << 8 | bssid[2] << 16 | static_cast<uint32_t>(bssid[3]) << 24);
    wr(kArBssId1, bssid[4] | static_cast<uint32_t>(bssid[5]) << 8);
    wr(kArRxFilter, kArRxFilterUcast | kArRxFilterMcast | kArRxFilterBcast | (ht ? kArRxFilterBar : 0u) |
                    (scanning ? kArRxFilterBeacon : kArRxFilterMyBeacon));
}

// The chip wants the data after the 802.11 header at a multiple of four, in both directions.
uint32_t header_len(const uint8_t* f) {
    const uint32_t type = f[0] >> 2 & 3, subtype = f[0] >> 4;
    if (type == 1) return 16;
    if (type != 2) return 24;
    const bool qos = subtype & 8;
    return 24u + ((f[1] & 3) == 3 ? 6u : 0u) + (qos ? 2u : 0u) + (qos && f[1] & 0x80 ? 4u : 0u);
}
// Returns the length with the padding.
uint32_t copy_padded(uint8_t* to, const uint8_t* frame, size_t len) {
    const uint32_t head = header_len(frame), pad = head & 3;
    if (!pad || len <= head) {
        nic_fast_copy(to, frame, len);
        return static_cast<uint32_t>(len);
    }
    __builtin_memcpy(to, frame, head);
    __builtin_memset(to + head, 0, pad);
    nic_fast_copy(to + head + pad, frame + head, len - head);
    return static_cast<uint32_t>(len + pad);
}

// The last finished descriptor stays as it is: an idle queue starts at the first frame that is not done,
// a busy one reads the link again.
void Ath9kDev::start_tx(uint32_t n) {
    nic_mb();
    tx(n - 1).ds_link = abi::cpu_to_le32(tx_pa(n));
    nic_mb();
    if (!(rd(kArQTxe) & 1u)) {
        uint32_t at = tx_cons;
        while (at != tx_prod && abi::le32_to_cpu(tx(at + info(at).count - 1).ds_txstatus[9]) & kTxSt9Done) at += info(at).count;
        if (at == tx_prod) return;
        wr(kArQTxdpBase, tx_pa(at));
    }
    wr(kArQTxe, 1u);
}

bool Ath9kDev::send(const uint8_t* frame, size_t len, bool is_mgmt, bool bar) {
    for (uint32_t i = 0; !tx_room() || !free_count; ++i) {
        if (i == 200) return false;
        delay_us(10);
        reclaim_tx();
    }
    const uint32_t n = tx_prod;
    TxInfo& t = info(n);
    t = {};
    t.owner = TxInfo::Buffer;
    t.buf = free_bufs[--free_count];
    t.count = 1;
    t.bar = bar;
    const uint32_t padded = copy_padded(buf(t.buf), frame, len), head = header_len(frame);

    TxPlan plan;
    plan.len = static_cast<uint32_t>(len + 4);
    plan.chains = hw.tx_chainmask;
    plan.no_ack = frame[4] & 1;
    // The key handshake has to work before the best rate is known.
    const bool eapol = len >= head + 8 && !(frame[1] & 0x40) && frame[head + 6] == 0x88 && frame[head + 7] == 0x8E;
    const Rate base{hw.freq >= 4800 ? kRate6M : kRate1M};
    if (plan.no_ack) plan.series[0] = {base, 1};
    else if (is_mgmt || eapol) for (unsigned i = 0; i < 4; ++i) plan.series[i] = {base, static_cast<uint8_t>(i ? 4 : 7)};
    else {
        t.rated = true;
        (void)rates.choose(plan.series, true);
        for (unsigned i = 0; i < 4; ++i) t.series[i] = plan.series[i];
        for (Series& s : plan.series) if (!s.tries) { s = {base, 4}; break; }
    }
    fill_tx(tx(n), plan, buf_pa(t.buf), padded, plan.len, Part::Single, 0);
    ++tx_prod;
    ++tx_sent;
    start_tx(n);
    return true;
}

// Takes over a frame of the agreement. The access point must see every sequence number, in time or in a request.
bool Ath9kDev::send_ba(const uint8_t* frame, size_t len) {
    for (uint32_t i = 0; ba_tail - ba_head >= kTxBufs || free_count <= kTxReserve; ++i) {
        if (i == 200) return false;
        delay_us(10);
        reclaim_tx();
        push_ba();
    }
    BaFrame& f = ba_frame(ba_tail);
    f = {BaFrame::Queued, free_bufs[--free_count], 0, static_cast<uint16_t>(len), static_cast<uint16_t>((frame[22] | frame[23] << 8) >> 4)};
    (void)copy_padded(buf(f.buf), frame, len);
    ++ba_tail;
    ++tx_sent;
    if (!ba_bursts) push_ba(); // the others wait for kick_ba or the end of a burst, and go together
    return true;
}

void Ath9kDev::push_ba() {
    if (running && bar_due && ba_window && tx_room() && free_count) send_bar();
    while (running && ba_window && ba_bursts < kBursts) {
        uint32_t at = ba_head;
        while (at != ba_tail && ba_frame(at).state != BaFrame::Queued) ++at;
        auto in_window = [&](uint32_t n) { return ((ba_frame(n).seq - ba_frame(ba_head).seq) & 4095u) < ba_window; };
        uint32_t most = ba_window / 2 ? ba_window / 2 : 1;
        if (most > tx_room()) most = tx_room();
        if (at == ba_tail || !in_window(at) || !most) return;

        TxPlan plan;
        plan.chains = hw.tx_chainmask;
        uint32_t limit = max_ampdu;
        if (rates.choose(plan.series, true)) limit = 0;
        for (const Series& s : plan.series) if (s.tries && s.rate.bytes_in_4ms() < limit) limit = s.rate.bytes_in_4ms();

        const uint32_t first = tx_prod;
        uint32_t count = 0, pad = 0, delims[wifi::BlockAck::window];
        for (; at != ba_tail && count < most && in_window(at); ++at) {
            BaFrame& f = ba_frame(at);
            if (f.state != BaFrame::Queued) continue;
            const uint32_t len = f.len + 4u, more = 4u + len;
            if (count && plan.len + pad + more > limit) break;
            plan.len += pad + more;
            delims[count] = delimiters(len, plan.series[0].rate, density_us);
            pad = (-more & 3u) + delims[count] * 4;
            f.state = BaFrame::Sent;
            TxInfo& t = info(first + count++);
            t = {};
            t.owner = TxInfo::Agreement;
            t.buf = f.buf;
            t.frame = at;
        }
        if (count == 1) plan.len -= 4;
        else ++ba.tx_batches;
        for (uint32_t i = 0; i < count; ++i) {
            const BaFrame& f = ba_frame(info(first + i).frame);
            const Part part = count == 1 ? Part::Single : !i ? Part::First : i + 1 == count ? Part::Last : Part::Middle;
            const uint32_t padded = f.len + (header_len(buf(f.buf)) & 3u);
            fill_tx(tx(first + i), plan, buf_pa(f.buf), padded, f.len + 4u, part, delims[i]);
            if (i) tx(first + i - 1).ds_link = abi::cpu_to_le32(tx_pa(first + i));
        }
        TxInfo& t = info(first);
        t.count = static_cast<uint8_t>(count);
        t.rated = true;
        for (unsigned i = 0; i < 4; ++i) t.series[i] = plan.series[i];
        tx_prod += count;
        ++ba_bursts;
        start_tx(first);
    }
}

// Tells the access point not to wait for frames that were given up.
void Ath9kDev::send_bar() {
    bar_due = false;
    const uint32_t seq = ba_head != ba_tail ? ba_frame(ba_head).seq : (ba_frame(ba_tail - 1).seq + 1u) & 4095u;
    uint8_t f[20] = {0x84, 0};
    __builtin_memcpy(f + 4, bssid, 6);
    __builtin_memcpy(f + 10, hw.mac, 6);
    f[16] = 4; // compressed bitmap, traffic class 0
    f[18] = static_cast<uint8_t>(seq << 4);
    f[19] = static_cast<uint8_t>(seq >> 4);
    if (!send(f, sizeof(f), true, true)) bar_due = true;
}

void Ath9kDev::drop_ba() {
    ba_window = ba_bursts = 0;
    bar_due = false;
    for (uint32_t n = tx_cons; n != tx_prod; ++n) if (info(n).owner == TxInfo::Agreement) info(n).owner = TxInfo::Buffer;
    for (; ba_head != ba_tail; ++ba_head) if (ba_frame(ba_head).state != BaFrame::Sent) free_bufs[free_count++] = ba_frame(ba_head).buf;
}

// The status of a frame or aggregate is in its last descriptor.
void Ath9kDev::complete(uint32_t first) {
    TxInfo& t = info(first);
    volatile Ar5416TxDesc& d = tx(first + t.count - 1);
    const uint32_t st0 = abi::le32_to_cpu(d.ds_txstatus[0]), st1 = abi::le32_to_cpu(d.ds_txstatus[1]), st9 = abi::le32_to_cpu(d.ds_txstatus[9]);
    const bool ok = st1 & kTxSt1Ok, aggregate = t.count > 1, answer = st0 & kTxSt0BlockAck;
    const uint64_t bitmap = abi::le32_to_cpu(d.ds_txstatus[3]) | static_cast<uint64_t>(abi::le32_to_cpu(d.ds_txstatus[4])) << 32;
    const uint32_t bitmap_seq = st9 >> 1 & 4095u;
    if (st1 & kTxSt1Underrun) (void)hw.raise_tx_trigger();
    if (aggregate && ok && answer) ++ba.notifications;
    const bool confused = aggregate && ok && !answer; // the chip can become deaf after that
    reset_due |= confused;

    unsigned good = 0;
    bool burst = false;
    for (uint32_t i = 0; i < t.count; ++i) {
        TxInfo& part = info(first + i);
        bool arrived = ok;
        if (aggregate) {
            // the status is sometimes the one of another traffic class
            const uint8_t* f = buf(part.buf);
            const uint32_t seq = (static_cast<uint32_t>((f[22] | f[23] << 8) >> 4) - bitmap_seq) & 4095u;
            arrived = ok && answer && !(st9 >> 28) && seq < 64 && bitmap >> seq & 1;
        }
        good += arrived;
        if (part.owner == TxInfo::Agreement) {
            BaFrame& f = ba_frame(part.frame);
            if (arrived) f.state = BaFrame::Done;
            else if (++f.retries > kMaxRetries) f.state = BaFrame::Dropped;
            else {
                f.state = BaFrame::Queued;
                buf(f.buf)[1] |= kRetryBit;
                ++tx_again;
            }
            if (f.state != BaFrame::Queued) ++(arrived ? tx_acked : tx_failed);
        } else {
            free_bufs[free_count++] = part.buf;
            if (!t.bar) ++(arrived ? tx_acked : tx_failed);
        }
        burst |= part.owner == TxInfo::Agreement;
        part.owner = TxInfo::None;
    }
    if (burst) --ba_bursts;
    if (t.bar && !ok && ba_window) bar_due = true;
    if (t.rated && !confused) {
        unsigned last = st9 >> 21 & 3, tries = (st1 >> 8 & 15) + 1;
        if (!t.series[last].tries) { // only the base rate got through
            while (last && !t.series[last].tries) --last;
            tries = t.series[last].tries;
            good = 0;
        }
        if (tries > t.series[last].tries) tries = t.series[last].tries;
        rates.report(t.series, last, tries, t.count, good, rd(kArTsf));
    }
    for (; ba_head != ba_tail && ba_frame(ba_head).state >= BaFrame::Done; ++ba_head) {
        free_bufs[free_count++] = ba_frame(ba_head).buf;
        bar_due |= ba_frame(ba_head).state == BaFrame::Dropped;
    }
}

void Ath9kDev::reclaim_tx() {
    while (tx_cons != tx_prod) {
        const uint32_t count = info(tx_cons).count;
        if (!(abi::le32_to_cpu(tx(tx_cons + count - 1).ds_txstatus[9]) & kTxSt9Done)) break;
        nic_mb();
        complete(tx_cons);
        tx_cons += count;
    }
}

void Ath9kDev::poll_tx() {
    if (!running) return;
    reclaim_tx();
    if (reset_due && !restart(hw.freq, hw.secondary)) return;
    push_ba();
    if (tx_cons != tx_prod && !(rd(kArQTxe) & 1u)) start_tx(tx_cons); // linked just when the queue ended
}

// --- WifiRadio callbacks ---

bool ath9k_set_freq(void* ctx, uint16_t freq) {
    auto* d = dev(ctx);
    if (freq >= 4800 ? !d->hw.has_5ghz : !d->hw.has_2ghz) return false;
    size_t i = 0;
    while (i < kFreqCount && kFreqs[i] != freq) ++i;
    if (i == kFreqCount) return false;
    if (!d->radio_on) {
        d->hw.freq = freq;
        return true;
    }
    if (d->running && d->hw.freq == freq && !d->hw.secondary) return true;
    d->drop_ba();
    return d->restart(freq);
}

void ath9k_set_bssid(void* ctx, const uint8_t bssid[6]) {
    __builtin_memcpy(dev(ctx)->bssid, bssid, 6);
    if (dev(ctx)->running) dev(ctx)->apply_filter();
}

void ath9k_set_filter(void* ctx, bool scanning) {
    dev(ctx)->scanning = scanning;
    if (dev(ctx)->running) dev(ctx)->apply_filter();
}

bool ath9k_set_radio(void* ctx, bool on) {
    auto* d = dev(ctx);
    d->radio_on = on;
    if (on) return d->running || d->restart(d->hw.freq, d->hw.secondary);
    d->halt();
    d->wr(kArPhyActive, kArPhyActiveDis);
    return true;
}

bool ath9k_tx_80211(void* ctx, const uint8_t* frame, size_t len, bool is_mgmt) {
    auto* d = dev(ctx);
    if (!d->running || !frame || len < 16u || len > kBufStride - 8u) return false;
    d->reclaim_tx();
    const bool best_effort = (frame[0] & 0xFC) == 0x88 && len >= 26u && !(frame[24] & 15) && !(frame[4] & 1);
    return !is_mgmt && best_effort && d->ba_window ? d->send_ba(frame, len) : d->send(frame, len, is_mgmt);
}

void ath9k_tx_poll(void* ctx) { dev(ctx)->poll_tx(); }

bool usable(const Ath9kDev* d, uint32_t freq) {
    if (freq >= 4800 ? !d->hw.has_5ghz : !d->hw.has_2ghz) return false;
    for (uint16_t f : kFreqs) if (f == freq) return true;
    return false;
}

void ath9k_limit_channel(void* ctx, uint16_t freq, wifi::Channel& ch) {
    const auto* d = dev(ctx);
    if ((d->hw.tx_chainmask & d->hw.rx_chainmask) != 3) ch.streams = 1;
    if (ch.width > 40) ch.width = 40;
    if (ch.width == 40 && !usable(d, static_cast<uint32_t>(freq + 20 * ch.secondary))) ch.width = 20;
}

void ath9k_set_ofdm_rates(void* ctx, uint8_t mask) {
    auto* d = dev(ctx);
    d->ht = false;
    d->drop_ba();
    d->rates.start_legacy(mask, d->hw.freq < 4800);
    if (!d->running) return;
    d->apply_filter();
    d->set_queue();
}

bool ath9k_set_phy(void* ctx, wifi::Phy mode, const wifi::Channel& ch) {
    auto* d = dev(ctx);
    if (mode == wifi::Phy::Legacy) return true;
    static constexpr uint8_t kDensityUs[8] = {0, 1, 1, 1, 2, 4, 8, 16};
    const bool wide = ch.width == 40;
    d->ht = true;
    d->max_ampdu = (8192u << (ch.ampdu & 3)) - 1;
    d->density_us = kDensityUs[ch.ampdu >> 2 & 7];
    d->rates.start_ht(ch.streams, wide, ch.short_gi40);
    const int second = wide ? ch.secondary : 0;
    if (d->hw.secondary != second && !d->restart(d->hw.freq, second)) return false;
    d->apply_filter();
    d->set_queue();
    return true;
}

// The chip answers received aggregates by itself.
bool ath9k_configure_ba(void* ctx, bool tx, uint16_t, unsigned window) {
    if (!tx) return true;
    dev(ctx)->drop_ba();
    dev(ctx)->ba_window = window;
    return true;
}

bool ath9k_rx_has_pending(void* ctx) {
    const auto* d = dev(ctx);
    if (!d->running) return false;
    // The chip can lose the status of a frame, the next one shows that it is over.
    for (uint32_t n = d->rx_head; n != d->rx_armed && n - d->rx_head < 2; ++n)
        if (abi::le32_to_cpu(d->rx(n).ds_rxstatus[8]) & kRxSt8Done) return true;
    return false;
}

// net/wifi is done with the frame at rx_head - 1: frames come back one at a time and in order.
void ath9k_rx_repost(void* ctx, uint32_t) {
    auto* d = dev(ctx);
    d->arm_rx(d->rx_armed++);
    if (d->running) d->wr(kArCr, kArCrRxe); // continues at the new link after the end of the list
}

bool ath9k_rx_80211(void* ctx, const uint8_t** frame_out, uint32_t* len_out, int16_t* rssi_dbm_out, uint32_t* token_out) {
    auto* d = dev(ctx);
    for (uint32_t tries = 0; tries < kRxRing && ath9k_rx_has_pending(ctx); ++tries) {
        const uint32_t n = d->rx_head++;
        volatile Ar5416RxDesc& r = d->rx(n);
        nic_mb();
        const uint32_t st1 = abi::le32_to_cpu(r.ds_rxstatus[1]), st8 = abi::le32_to_cpu(r.ds_rxstatus[8]);
        uint32_t len = st1 & kRxSt1DataLen; // with FCS
        const bool follows = d->rx_skip;
        d->rx_skip = !(st8 & kRxSt8Done) || st1 & kRxSt1More; // the next one belongs to it
        if (follows || !(st8 & kRxSt8Done) || st8 & (kRxSt8CrcErr | kRxSt8PhyErr) || st1 & kRxSt1More || len < 20u || len > kRxBufLen) {
            ++(st8 & kRxSt8CrcErr ? d->rx_crc : st8 & kRxSt8PhyErr ? d->rx_phy : d->rx_other);
            ath9k_rx_repost(ctx, n);
            continue;
        }
        ++d->rx_ok;
        const auto snr = static_cast<int8_t>(abi::le32_to_cpu(r.ds_rxstatus[4]) >> 24);
        if (!(st8 & kRxSt8MoreAggr) && snr != -128) d->last_rssi = static_cast<int16_t>(-95 + snr); // else not measured
        uint8_t* f = d->rx_bufs + n % kRxRing * kBufStride;
        if (const uint32_t head = header_len(f), pad = head & 3; pad && len >= head + pad + 4) {
            __builtin_memmove(f + pad, f, head);
            f += pad;
            len -= pad;
        }
        *frame_out = f;
        *len_out = len - 4u;
        *rssi_dbm_out = d->last_rssi;
        *token_out = n;
        return true;
    }
    return false;
}

void ath9k_ack_irq(void* ctx) {
    const auto* d = dev(ctx);
    if (!d->running) return;
    uint32_t isr = d->rd(kArIsr);
    if (!isr || isr == 0xFFFFFFFFu) return;
    if (isr & kArIsrTx) {
        d->wr(kArIsrS0, d->rd(kArIsrS0));
        d->wr(kArIsrS1, d->rd(kArIsrS1));
        isr &= ~kArIsrTx;
    }
    d->wr(kArIsr, isr);
    (void)d->rd(kArIsr);
}

void ath9k_maintain(void* ctx, uint32_t now_ms) {
    auto* d = dev(ctx);
    if (!d->running) return;
    if (d->tx_cons == d->tx_prod || d->moving_at != d->tx_cons) {
        d->moving_at = d->tx_cons;
        d->moving_ms = now_ms;
    } else if (now_ms - d->moving_ms >= kStuckMs) {
        d->moving_ms = now_ms;
        (void)d->restart(d->hw.freq, d->hw.secondary);
        d->poll_tx();
        return;
    }
    if (now_ms - d->receiver_ms >= (d->receiver_done ? kReceiverAgainMs : kReceiverMs)) {
        d->receiver_ms = now_ms;
        if (d->receiver_done) d->hw.start_calibration();
        d->receiver_done = d->hw.run_calibration();
    }
    if (now_ms - d->calibrated_ms < kCalibrateMs) return;
    d->calibrated_ms = now_ms;
    d->hw.calibrate();
}

void ath9k_diag(void* ctx, char* buf, size_t max_len) {
    const auto* d = dev(ctx);
    if (max_len < 32) return;
    size_t n = 0;
    auto s = [&](const char* p) { while (*p && n + 1 < max_len) buf[n++] = *p++; };
    auto u = [&](uint32_t v) {
        char tmp[10];
        size_t k = 0;
        do { tmp[k++] = static_cast<char>('0' + v % 10u); v /= 10u; } while (v);
        while (k && n + 1 < max_len) buf[n++] = tmp[--k];
    };
    s("rx ok="); u(d->rx_ok); s(" crc="); u(d->rx_crc); s(" phy="); u(d->rx_phy); s(" other="); u(d->rx_other);
    s(" tx="); u(d->tx_sent); s(" acked="); u(d->tx_acked); s(" again="); u(d->tx_again); s(" failed="); u(d->tx_failed);
    s(" resets="); u(d->resets); s(" nf=-"); u(static_cast<uint32_t>(-d->hw.nf[0])); s("/-"); u(static_cast<uint32_t>(-d->hw.nf[1]));
    if (d->hw.cal_failed) s(" calibration failed");
    if (d->hw.has_rfkill() && d->hw.rfkill_blocked()) s(" radio switch off");
    buf[n] = '\0';
}

void ath9k_stop(void* ctx) {
    if (!ctx) return;
    dev(ctx)->halt();
    dev(ctx)->wr(kArImr, 0);
    dev(ctx)->wr(kArPhyActive, kArPhyActiveDis);
}

void ath9k_destroy(void* ctx) {
    if (ctx) usr::free(ctx);
}

} // namespace

NicDev* probe_ath9k_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio) return nullptr;

    usr::init_heap(&ring);
    auto* d = static_cast<Ath9kDev*>(usr::malloc(sizeof(Ath9kDev)));
    if (!d) return nullptr;
    new (d) Ath9kDev{};

    const uint32_t bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    usr::pci_dma_on(ring, bdf);
    // The rings are cached memory: DMA has to snoop.
    (void)usr::pci_clear_no_snoop(ring, bdf);

    if (const char* error = d->hw.start(mmio)) {
        usr::KlogLine(ring).s("ath9k: ").s(error).s(", revision ").x(d->hw.srev, 8);
        usr::free(d);
        return nullptr;
    }
    if (!nic_mac_valid(d->hw.mac)) nic_set_fallback_mac(d->hw.mac, 0x2Au);

    wifi::WifiRadio radio{};
    radio.name = "ath9k";
    __builtin_memcpy(radio.mac, d->hw.mac, 6);
    radio.caps = (d->hw.has_2ghz ? wifi::kWifiCap2Ghz : 0u) | (d->hw.has_5ghz ? wifi::kWifiCap5Ghz : 0u);
    radio.freqs = kFreqs + (d->hw.has_2ghz ? 0 : kFreqs2Ghz);
    radio.freq_count = (d->hw.has_5ghz ? kFreqCount : kFreqs2Ghz) - (d->hw.has_2ghz ? 0 : kFreqs2Ghz);
    radio.irq = pinfo.irq;
    radio.ctx = d;
    radio.set_freq = ath9k_set_freq;
    radio.set_bssid = ath9k_set_bssid;
    radio.set_filter = ath9k_set_filter;
    radio.set_radio = ath9k_set_radio;
    radio.tx_80211 = ath9k_tx_80211;
    radio.rx_has_pending = ath9k_rx_has_pending;
    radio.rx_80211 = ath9k_rx_80211;
    radio.rx_repost = ath9k_rx_repost;
    radio.ack_irq = ath9k_ack_irq;
    radio.tx_poll = ath9k_tx_poll;
    radio.maintain = ath9k_maintain;
    radio.diag = ath9k_diag;
    radio.hears_beacons = true;
    radio.max_phy = wifi::Phy::Ht;
    // short guard interval and CCK at 40 MHz, reception of STBC with one stream; aggregates of 64 KiB, 8 us between frames
    radio.ht_caps = 0x40 | 0x1000 | 0x100;
    radio.ampdu = 6 << 2 | 3;
    radio.tx_rate = [](void* ctx) { return static_cast<uint16_t>(dev(ctx)->rates.best_kbps() / 1000); };
    radio.set_ofdm_rates = ath9k_set_ofdm_rates;
    radio.limit_channel = ath9k_limit_channel;
    radio.set_phy = ath9k_set_phy;
    radio.configure_ba = ath9k_configure_ba;
    radio.kick_ba = [](void* ctx) { dev(ctx)->poll_tx(); };
    radio.ba = &d->ba;
    radio.stop = ath9k_stop;
    radio.destroy = ath9k_destroy;

    NicDev* nic = wifi::wifi_create_nic(ring, radio);
    if (!nic) {
        usr::free(d);
        return nullptr;
    }

    d->rx_ring = reinterpret_cast<volatile Ar5416RxDesc*>(nic_dma_alloc(nic, ring, kRxRing * sizeof(Ar5416RxDesc), &d->rx_ring_pa, kDma32));
    d->tx_ring = reinterpret_cast<volatile Ar5416TxDesc*>(nic_dma_alloc(nic, ring, kTxRing * sizeof(Ar5416TxDesc), &d->tx_ring_pa, kDma32));
    d->rx_bufs = reinterpret_cast<uint8_t*>(nic_dma_alloc(nic, ring, kRxRing * kBufStride, &d->rx_bufs_pa, kDma32));
    d->tx_bufs = reinterpret_cast<uint8_t*>(nic_dma_alloc(nic, ring, kTxBufs * kBufStride, &d->tx_bufs_pa, kDma32));
    for (uint32_t i = 0; i < kTxBufs; ++i) d->free_bufs[d->free_count++] = static_cast<uint8_t>(i);
    d->rates.start_legacy(0, d->hw.has_2ghz);
    const bool memory = d->rx_ring && d->tx_ring && d->rx_bufs && d->tx_bufs;
    if (!memory || !d->restart(radio.freqs[0])) {
        usr::KlogLine(ring).s("ath9k: ").s(memory ? "calibration failed" : "no memory for the rings");
        nic_free(nic);
        usr::free(d);
        return nullptr;
    }

    const uint8_t* m = d->hw.mac;
    usr::KlogLine(ring).s("ath9k: AR9280 ").x(m[0], 2).s(":").x(m[1], 2).s(":").x(m[2], 2).s(":").x(m[3], 2).s(":").x(m[4], 2).s(":").x(m[5], 2)
                       .s(d->hw.has_2ghz ? ", 2.4 GHz" : "").s(d->hw.has_5ghz ? ", 5 GHz" : "")
                       .s(", chains ").u(d->hw.tx_chainmask).s("/").u(d->hw.rx_chainmask).s(", irq ").u(pinfo.irq)
                       .s(d->hw.has_rfkill() && d->hw.rfkill_blocked() ? ", radio switch is off" : "");
    return nic;
}

} // namespace net
