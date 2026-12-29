// VirtIO-Net PCI network interface driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/virtio.h"
#include "drivers/nic.h"

namespace net {
namespace {

using usr::VirtqDesc;
using usr::VirtqUsedElem;
using usr::kVringDescFNext;
using usr::kVringDescFWrite;

constexpr uint32_t kCsum = hw::kVirtioNetFCsum, kGuestCsum = hw::kVirtioNetFGuestCsum, kMac = hw::kVirtioNetFMac;
constexpr uint32_t kStatus = hw::kVirtioNetFStatus;
constexpr uint32_t kHostTso4 = hw::kVirtioNetFHostTso4, kHostTso6 = hw::kVirtioNetFHostTso6;
constexpr uint32_t kRxControl = hw::kVirtioNetFCtrlVq | hw::kVirtioNetFCtrlRx;
constexpr uint8_t kPromisc = 0, kAllMulti = 1; // VIRTIO_NET_CTRL_RX commands
constexpr uint32_t kBufStride       = 1536u;
constexpr uint32_t kTsoBufStride    = 65536u;
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
constexpr uint16_t kMaxRxSlots      = 256u;
constexpr uint16_t kMaxTxSlots      = 64u;
constexpr uint16_t kMaxTsoSlots     = 4u;
#else
constexpr uint16_t kMaxRxSlots      = 64u;
constexpr uint16_t kMaxTxSlots      = 16u;
constexpr uint16_t kMaxTsoSlots     = 2u;
#endif

struct NetQueue {
    uintptr_t va = 0;
    uint64_t pa = 0;
    uint16_t qsz = 8;
    uint32_t avail_off = 0x100;
    uint32_t used_off = 0x200;
    uint16_t avail_idx = 0;
    uint16_t last_used_idx = 0;
    uintptr_t notify_va = 0; // PCI modern only
};

struct VirtioNetDev {
    NicDev base;
    usr::VirtioTransport io;
    size_t hdr_len = 12;
    NetQueue rxq;
    NetQueue txq;
    NetQueue ctrlq;
    bool rx_control = false;
    bool has_csum = false;
    bool has_guest_csum = false;
    bool has_tso4 = false;
    bool has_tso6 = false;
    bool has_status = false;
    bool rx_dirty = false;
    bool tx_dirty = false;
    bool has_pci = false;
    uint32_t pci_bdf = 0;

    uint32_t features(uint32_t offered) {
        rx_control     = (offered & kRxControl) == kRxControl;
        has_csum       = (offered & kCsum) != 0u;
        has_guest_csum = (offered & kGuestCsum) != 0u;
        has_tso4       = has_csum && ((offered & kHostTso4) != 0u);
        has_tso6       = has_csum && ((offered & kHostTso6) != 0u);
        has_status     = (offered & kStatus) != 0u;
        return (offered & kMac) |
               (has_status ? kStatus : 0u) |
               (rx_control ? kRxControl : 0u) |
               (has_csum ? kCsum : 0u) |
               (has_guest_csum ? kGuestCsum : 0u) |
               (has_tso4 ? kHostTso4 : 0u) |
               (has_tso6 ? kHostTso6 : 0u);
    }
    uintptr_t pkt_va = 0;
    uint64_t pkt_pa = 0;
    uintptr_t tso_va = 0;
    uint64_t tso_pa = 0;
    uint16_t rx_slots = 0;
    uint16_t tx_slots = 0;
    uint16_t tso_slots = 0;
    uint32_t tx_buf_base_off = 0;
    uint64_t tx_free_mask = 0;
    uint8_t  tso_free_mask = 0;
    uint16_t tx_in_flight = 0;
    bool     promisc = false;

    void notify_queue(uint16_t qidx) {
        const NetQueue& nq = qidx == 0 ? rxq : qidx == 1 ? txq : ctrlq;
        const auto* used_flags = reinterpret_cast<const volatile uint16_t*>(nq.va + nq.used_off);
        if ((*used_flags & hw::kVringUsedNoNotify) == 0u) io.notify(qidx, nq.notify_va);
    }

    void post_rx_buffers() {
        auto* desc = reinterpret_cast<volatile VirtqDesc*>(rxq.va);
        auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(rxq.va + rxq.avail_off + 2);
        auto* avail_ring = reinterpret_cast<volatile uint16_t*>(rxq.va + rxq.avail_off + 4);
        for (uint16_t i = 0; i < rx_slots; ++i) {
            desc[i].addr  = pkt_pa + static_cast<uint64_t>(i) * kBufStride;
            desc[i].len   = kBufStride;
            desc[i].flags = kVringDescFWrite;
            desc[i].next  = 0;
            avail_ring[rxq.avail_idx % rxq.qsz] = i;
            ++rxq.avail_idx;
        }
        nic_mb();
        *avail_idx_ptr = rxq.avail_idx;
        nic_mb();
        notify_queue(0);
    }
};

void vnet_ack_irq(NicDev* self) {
    reinterpret_cast<VirtioNetDev*>(self)->io.ack_isr();
}

void vnet_reap_tx(VirtioNetDev* d) {
    const auto* used_idx_ptr = reinterpret_cast<const volatile uint16_t*>(d->txq.va + d->txq.used_off + 2);
    const auto* used_ring = reinterpret_cast<const volatile VirtqUsedElem*>(d->txq.va + d->txq.used_off + 4);
    const uint16_t cur_used = *used_idx_ptr;
    if (cur_used == d->txq.last_used_idx) return;
    nic_dma_rmb();
    while (d->txq.last_used_idx != cur_used) {
        const uint32_t slot = static_cast<uint32_t>(d->txq.last_used_idx) % d->txq.qsz;
        const uint32_t desc_id = used_ring[slot].id;
        ++d->txq.last_used_idx;
        if (desc_id < d->tx_slots) {
            const uint64_t bit = 1ULL << desc_id;
            if ((d->tx_free_mask & bit) == 0ULL) {
                d->tx_free_mask |= bit;
                if (d->tx_in_flight > 0u) --d->tx_in_flight;
            }
        } else if (desc_id >= d->tx_slots && desc_id < static_cast<uint32_t>(d->tx_slots + d->tso_slots)) {
            const uint8_t bit = static_cast<uint8_t>(1u << (desc_id - d->tx_slots));
            if ((d->tso_free_mask & bit) == 0u) {
                d->tso_free_mask |= bit;
                if (d->tx_in_flight > 0u) --d->tx_in_flight;
            }
        }
    }
}

void vnet_tx_kick(NicDev* self) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    if (!d->tx_dirty) return;
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->txq.va + d->txq.avail_off + 2);
    nic_dma_wmb();
    *avail_idx_ptr = d->txq.avail_idx;
    nic_mb();
    d->notify_queue(1);
    d->tx_dirty = false;
}

void vnet_rx_kick(NicDev* self) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    if (!d->rx_dirty) return;
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->rxq.va + d->rxq.avail_off + 2);
    nic_dma_wmb();
    *avail_idx_ptr = d->rxq.avail_idx;
    nic_mb();
    d->notify_queue(0);
    d->rx_dirty = false;
}

bool vnet_wait_tx(VirtioNetDev* d, NicDev* self, abi::IoRing& ring, bool drain_all, bool need_tso = false) {
    vnet_tx_kick(self);
    auto is_done = [&]() {
        if (drain_all) return d->tx_in_flight == 0u;
        return need_tso ? (d->tso_free_mask != 0u) : (d->tx_free_mask != 0ULL);
    };
    vnet_reap_tx(d);
    if (is_done()) return true;

    const auto* used_idx_ptr = reinterpret_cast<const volatile uint16_t*>(d->txq.va + d->txq.used_off + 2);
    for (uint32_t spin = 0; spin < 4096u; ++spin) {
        if (*used_idx_ptr != d->txq.last_used_idx) {
            vnet_reap_tx(d);
            if (is_done()) return true;
        }
    }

    if (d->base.irq_id != 0) {
        for (uint32_t tries = 0; tries < 50u && !is_done(); ++tries) {
            if (*used_idx_ptr == d->txq.last_used_idx) {
                abi::Sqe sqe = usr::make_sqe(abi::OpCode::kIrqWait, d->base.irq_id, 0, 0, 5u, 120); // 5 ms bounded wait
                (void)usr::ring_call(ring, sqe);
                d->io.ack_isr();
            }
            vnet_reap_tx(d);
        }
    } else {
        for (uint32_t spin = 0; spin < 200000u && !is_done(); ++spin) {
            if (*used_idx_ptr != d->txq.last_used_idx) {
                vnet_reap_tx(d);
            }
        }
    }
    vnet_reap_tx(d);
    return is_done();
}

// Big-endian machines have legacy devices, with the fields in the CPU's byte order as in the rings. The others are little endian.
void put16(uint8_t* p, uint16_t v) { abi::wr_le16(p, abi::cpu_to_le16(v)); }

void vnet_write_hdr(uint8_t* hdr, size_t hdr_len, const TxOffload* off) {
    for (size_t i = 0; i < hdr_len; ++i) hdr[i] = 0;
    if (!off || (off->flags & TxOffload::kCsumL4) == 0u) return;
    hdr[0] = hw::kVirtioNetHdrNeedsCsum;
    if ((off->flags & TxOffload::kTso) != 0u) {
        hdr[1] = (off->flags & TxOffload::kIpv6) ? 4u : 1u; // VIRTIO_NET_HDR_GSO_TCPV6 / TCPV4
        put16(hdr + 2, static_cast<uint16_t>(off->l2_len + off->l3_len + off->l4_len));
        put16(hdr + 4, off->gso_size);
    }
    put16(hdr + 6, off->csum_start);
    put16(hdr + 8, off->csum_offset);
}

bool vnet_tx_frame_iov(NicDev* self, abi::IoRing& ring,
                       const uint8_t* hdr, size_t hdr_len,
                       const uint8_t* p1, size_t len1,
                       const uint8_t* p2, size_t len2,
                       const TxOffload* offload) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    const size_t total = hdr_len + len1 + len2;
    if (total == 0 || d->tx_slots == 0) return false;

    const bool use_tso = (offload && (offload->flags & TxOffload::kTso) != 0u) || total > 1518u;
    if (use_tso) {
        if (d->tso_slots == 0 || total + d->hdr_len > kTsoBufStride) return false;
        vnet_reap_tx(d);
        if (d->tso_free_mask == 0u && !vnet_wait_tx(d, self, ring, false, true)) return false;
        const uint16_t tslot = static_cast<uint16_t>(__builtin_ctz(d->tso_free_mask));
        if (tslot >= d->tso_slots) return false;

        const uint32_t off = static_cast<uint32_t>(tslot) * kTsoBufStride;
        auto* buf = reinterpret_cast<uint8_t*>(d->tso_va + off);
        vnet_write_hdr(buf, d->hdr_len, offload);
        uint8_t* dst = buf + d->hdr_len;
        if (hdr_len) { nic_fast_copy(dst, hdr, hdr_len); dst += hdr_len; }
        if (len1)    { nic_fast_copy(dst, p1, len1);     dst += len1; }
        if (len2)    { nic_fast_copy(dst, p2, len2); }

        const uint16_t desc_id = static_cast<uint16_t>(d->tx_slots + tslot);
        auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->txq.va);
        auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->txq.va + d->txq.avail_off + 4);
        desc[desc_id].addr  = d->tso_pa + off;
        desc[desc_id].len   = static_cast<uint32_t>(d->hdr_len + total);
        desc[desc_id].flags = 0;
        desc[desc_id].next  = 0;

        d->tso_free_mask &= static_cast<uint8_t>(~(1u << tslot));
        ++d->tx_in_flight;
        avail_ring[d->txq.avail_idx % d->txq.qsz] = desc_id;
        ++d->txq.avail_idx;
        d->tx_dirty = true;
        if (d->tso_free_mask == 0u) vnet_tx_kick(self);
        return true;
    }

    vnet_reap_tx(d);
    if (d->tx_free_mask == 0ULL && !vnet_wait_tx(d, self, ring, false, false)) return false;

    const uint16_t slot = static_cast<uint16_t>(__builtin_ctzll(d->tx_free_mask));
    if (slot >= d->tx_slots) return false;

    const uint32_t buf_off = d->tx_buf_base_off + static_cast<uint32_t>(slot) * kBufStride;
    auto* buf = reinterpret_cast<uint8_t*>(d->pkt_va + buf_off);
    vnet_write_hdr(buf, d->hdr_len, offload);
    uint8_t* dst = buf + d->hdr_len;
    if (hdr_len) { nic_fast_copy(dst, hdr, hdr_len); dst += hdr_len; }
    if (len1)    { nic_fast_copy(dst, p1, len1);     dst += len1; }
    if (len2)    { nic_fast_copy(dst, p2, len2); }

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->txq.va);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->txq.va + d->txq.avail_off + 4);
    desc[slot].addr  = d->pkt_pa + buf_off;
    desc[slot].len   = static_cast<uint32_t>(d->hdr_len + total);
    desc[slot].flags = 0;
    desc[slot].next  = 0;

    d->tx_free_mask &= ~(1ULL << slot);
    ++d->tx_in_flight;
    avail_ring[d->txq.avail_idx % d->txq.qsz] = slot;
    ++d->txq.avail_idx;
    d->tx_dirty = true;
    if (d->tx_free_mask == 0ULL) vnet_tx_kick(self);
    return true;
}

void vnet_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t frame_len) {
    (void)vnet_tx_frame_iov(self, ring, frame, frame_len, nullptr, 0, nullptr, 0, nullptr);
}

bool vnet_resume(NicDev* self, abi::IoRing& ring);

bool vnet_tx_frame_direct(NicDev* self, abi::IoRing& ring, uint32_t shm_id, uint32_t shm_off, size_t frame_len) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    if (shm_id == 0 || frame_len == 0 || frame_len > 1514u || d->tx_slots == 0) return false;
    uint64_t payload_pa = 0;
    abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, static_cast<uint32_t>(frame_len), 1, 113);
    pin.offset = shm_off;
    pin.aux[0] = reinterpret_cast<uintptr_t>(&payload_pa);
    if (usr::ring_call(ring, pin) != 0 || payload_pa == 0) return false;

    if (!vnet_wait_tx(d, self, ring, true)) return false;

    const uint32_t hdr_off = d->tx_buf_base_off;
    auto* buf = reinterpret_cast<uint8_t*>(d->pkt_va + hdr_off);
    for (size_t i = 0; i < d->hdr_len; ++i) buf[i] = 0;

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->txq.va);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->txq.va + d->txq.avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->txq.va + d->txq.avail_off + 4);

    desc[0].addr  = d->pkt_pa + hdr_off;
    desc[0].len   = static_cast<uint32_t>(d->hdr_len);
    desc[0].flags = 1u; // NEXT
    desc[0].next  = 1;
    desc[1].addr  = payload_pa;
    desc[1].len   = static_cast<uint32_t>(frame_len);
    desc[1].flags = 0;
    desc[1].next  = 0;

    d->tx_free_mask &= ~1ULL;
    ++d->tx_in_flight;

    avail_ring[d->txq.avail_idx % d->txq.qsz] = 0;
    nic_mb();
    *avail_idx_ptr = ++d->txq.avail_idx;
    nic_mb();
    d->notify_queue(1);
    if (vnet_wait_tx(d, self, ring, true)) return true;
    // Reset the device on timeout so stale direct-DMA descriptors cannot access freed SHM.
    (void)vnet_resume(self, ring);
    return false;
}

bool vnet_rx_has_pending(const NicDev* self) {
    const auto* d = reinterpret_cast<const VirtioNetDev*>(self);
    const auto* used_idx_ptr = reinterpret_cast<const volatile uint16_t*>(d->rxq.va + d->rxq.used_off + 2);
    return *used_idx_ptr != d->rxq.last_used_idx;
}

bool vnet_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    auto* used_idx_ptr = reinterpret_cast<const volatile uint16_t*>(d->rxq.va + d->rxq.used_off + 2);
    auto* used_ring = reinterpret_cast<const volatile VirtqUsedElem*>(d->rxq.va + d->rxq.used_off + 4);
    if (*used_idx_ptr == d->rxq.last_used_idx) return false;
    nic_dma_rmb();
    const uint32_t slot = d->rxq.last_used_idx % d->rxq.qsz;
    const uint32_t desc_id = used_ring[slot].id;
    const uint32_t rlen = used_ring[slot].len;
    ++d->rxq.last_used_idx;
    *token_out = desc_id;
    d->base.rx_csum_ok = false;
    if (desc_id >= d->rx_slots || rlen <= d->hdr_len || rlen > kBufStride) {
        *frame_out = nullptr;
        *len_out = 0;
        return true;
    }
    const auto* hdr = reinterpret_cast<const volatile uint8_t*>(
        d->pkt_va + static_cast<uintptr_t>(desc_id) * kBufStride);
    d->base.rx_csum_ok = d->has_guest_csum && ((hdr[0] & 0x03u) != 0u);
    *frame_out = hdr + d->hdr_len;
    *len_out = rlen - static_cast<uint32_t>(d->hdr_len);
    return true;
}

void vnet_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    if (token >= d->rx_slots) return;
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->rxq.va + d->rxq.avail_off + 4);
    avail_ring[d->rxq.avail_idx % d->rxq.qsz] = static_cast<uint16_t>(token);
    ++d->rxq.avail_idx;
    d->rx_dirty = true;
    ++d->base.rx_reposted;
}

bool alloc_pkt_pool(VirtioNetDev& d, abi::IoRing& ring) {
    uint16_t rx_slots = (d.rxq.qsz < kMaxRxSlots) ? d.rxq.qsz : kMaxRxSlots;
    uint16_t tso_slots = (d.has_tso4 || d.has_tso6) ? kMaxTsoSlots : 0u;
    if (d.txq.qsz <= tso_slots + 4u) tso_slots = 0u;
    uint16_t max_tx = static_cast<uint16_t>(d.txq.qsz - tso_slots);
    uint16_t tx_slots = (max_tx < kMaxTxSlots) ? max_tx : kMaxTxSlots;
    if (tx_slots > 64u) tx_slots = 64u;
    while (!(d.pkt_va = nic_dma_alloc(&d.base, ring, (static_cast<uint32_t>(rx_slots) + tx_slots) * kBufStride, &d.pkt_pa))) {
        if (rx_slots > 16u) rx_slots /= 2u;
        else if (tx_slots > 8u) tx_slots /= 2u;
        else return false;
    }
    d.rx_slots = rx_slots;
    d.base.rx_ring_size = rx_slots;
    d.tx_slots = tx_slots;
    d.tx_buf_base_off = static_cast<uint32_t>(rx_slots) * kBufStride;
    d.tx_free_mask = (tx_slots == 64u) ? ~0ULL : ((1ULL << tx_slots) - 1ULL);
    d.tx_in_flight = 0;

    d.tso_slots = 0;
    d.tso_free_mask = 0;
    if (tso_slots > 0) {
        while (tso_slots > 0) {
            d.tso_va = nic_dma_alloc(&d.base, ring, static_cast<uint32_t>(tso_slots) * kTsoBufStride, &d.tso_pa);
            if (d.tso_va) break;
            tso_slots /= 2u;
        }
        d.tso_slots = tso_slots;
        d.tso_free_mask = static_cast<uint8_t>((1u << tso_slots) - 1u);
    }
    return true;
}

// One command at a time on queue 2. The four bytes following the used
// ring belong to the request and acknowledgement, even after a timeout.
int32_t rx_mode(VirtioNetDev& d, abi::IoRing& ring, uint8_t command, bool on) {
    NetQueue& q = d.ctrlq;
    const auto* used = reinterpret_cast<const volatile uint16_t*>(q.va + q.used_off + 2);
    if (*used != q.avail_idx) return abi::kErrBusy;
    nic_mb();
    const uint32_t off = q.used_off + 6u + 8u * q.qsz;
    auto* buf = reinterpret_cast<volatile uint8_t*>(q.va + off);
    buf[0] = 0; // class RX
    buf[1] = command;
    buf[2] = on;
    buf[3] = 0xff;
    auto* desc = reinterpret_cast<VirtqDesc*>(q.va);
    desc[0] = {q.pa + off, 2, kVringDescFNext, 1};
    desc[1] = {q.pa + off + 2, 1, kVringDescFNext, 2};
    desc[2] = {q.pa + off + 3, 1, kVringDescFWrite, 0};
    auto* avail = reinterpret_cast<volatile uint16_t*>(q.va + q.avail_off);
    avail[2 + q.avail_idx % q.qsz] = 0;
    nic_mb();
    avail[1] = ++q.avail_idx;
    nic_mb();
    d.notify_queue(2);
    const uint64_t start = usr::clock_us(ring);
    while (*used != q.avail_idx) { // another thread of the host answers
        if (usr::clock_us(ring) - start >= 100'000) return abi::kErrTimedOut;
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
    }
    nic_mb();
    return buf[3] == 0 ? abi::kErrOk : abi::kErrIo;
}

int32_t vnet_set_promisc(NicDev* self, abi::IoRing& ring, bool on) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    const int32_t rc = rx_mode(*d, ring, kPromisc, on);
    if (rc == abi::kErrOk) d->promisc = on;
    return rc;
}

bool vnet_link_up(NicDev* self) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    return !d->has_status || (d->io.cfg<uint16_t>(6u) & 1u) != 0u;
}

void vnet_suspend(NicDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    d->io.reset();
    for (uint32_t i = 0; i < 1000u && d->io.status() != 0u; ++i) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
    }
}

bool vnet_resume(NicDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioNetDev*>(self);
    const bool modern = d->io.is_modern_or_mmio();
    d->io.reset();
    if (d->has_pci) usr::pci_dma_on(ring, d->pci_bdf);
    if (!d->io.negotiate(d->features(d->io.dev_features(0)), modern)) return false;

    for (uint16_t q = 0; q < (d->rx_control ? 3u : 2u); ++q) {
        NetQueue& nq = q == 0 ? d->rxq : q == 1 ? d->txq : d->ctrlq;
        auto* avail = reinterpret_cast<volatile uint16_t*>(nq.va + nq.avail_off);
        auto* used = reinterpret_cast<volatile uint16_t*>(nq.va + nq.used_off);
        avail[0] = 0; avail[1] = 0;
        used[0] = 0; used[1] = 0;
        nq.avail_idx = 0;
        nq.last_used_idx = 0;
        nq.notify_va = d->io.setup_queue(q, nq.qsz, nq.pa, nq.pa + nq.avail_off, nq.pa + nq.used_off);
    }
    d->tx_free_mask = (d->tx_slots == 64u) ? ~0ULL : ((1ULL << d->tx_slots) - 1ULL);
    d->tso_free_mask = d->tso_slots ? static_cast<uint8_t>((1u << d->tso_slots) - 1u) : 0u;
    d->tx_in_flight = 0;
    d->tx_dirty = false;
    d->rx_dirty = false;
    d->io.driver_ok();
    d->post_rx_buffers();
    if (d->rx_control) {
        (void)rx_mode(*d, ring, kAllMulti, true);
        (void)rx_mode(*d, ring, kPromisc, d->promisc);
    }
    return true;
}

void bind_ops(VirtioNetDev& d, abi::IoRing& ring, uint32_t irq) {
    d.base.vlan_mtu = true;
    d.base.name = "virtio-net";
    d.base.needs_rx_poll_sleep = false;
    d.base.offloads = (d.has_csum ? (kNicOffloadTxCsum4 | kNicOffloadTxCsum6) : 0u) |
                      (d.has_guest_csum ? kNicOffloadRxCsum : 0u) |
                      ((d.has_tso4 && d.tso_slots > 0) ? kNicOffloadTso4 : 0u) |
                      ((d.has_tso6 && d.tso_slots > 0) ? kNicOffloadTso6 : 0u);
    d.base.max_tso = (d.tso_slots > 0) ? (kTsoBufStride - 128u) : 0u;
    d.base.tx_frame = vnet_tx_frame;
    d.base.tx_frame_iov = vnet_tx_frame_iov;
    d.base.tx_frame_direct = vnet_tx_frame_direct;
    d.base.tx_kick = vnet_tx_kick;
    d.base.rx_kick = vnet_rx_kick;
    d.base.rx_has_pending = vnet_rx_has_pending;
    d.base.rx_pop = vnet_rx_pop;
    d.base.rx_repost = vnet_rx_repost;
    d.base.ack_irq = vnet_ack_irq;
    if (d.has_status) d.base.link_up = vnet_link_up;
    d.base.suspend = vnet_suspend;
    d.base.resume = vnet_resume;
    // Keep multicast delivery for IPv6 neighbour discovery when narrowing RX.
    if (d.rx_control && rx_mode(d, ring, kAllMulti, true) == abi::kErrOk &&
        rx_mode(d, ring, kPromisc, false) == abi::kErrOk)
        d.base.set_promisc = vnet_set_promisc;
    nic_claim_irq(&d.base, ring, irq);
}

bool init_dev(VirtioNetDev& d, abi::IoRing& ring, const abi::PciDevInfo* pinfo) {
    const bool modern = d.io.is_modern_or_mmio();
    d.hdr_len = modern ? 12u : 10u;

    d.io.reset();
    if (pinfo) {
        d.has_pci = true;
        d.pci_bdf = abi::pci_encode_bdf(pinfo->bus, pinfo->slot, pinfo->func);
        usr::pci_dma_on(ring, *pinfo);
    }
    if (!d.io.negotiate(d.features(d.io.dev_features(0)), modern)) return false;

    for (size_t i = 0; i < 6; ++i) d.base.mac[i] = d.io.cfg_r8(static_cast<uint32_t>(i));

    for (uint16_t q = 0; q < (d.rx_control ? 3 : 2); ++q) {
        NetQueue& nq = q == 0 ? d.rxq : q == 1 ? d.txq : d.ctrlq;
        const uint16_t qmax = d.io.queue_max(q);
        if (qmax < 4u) return false;
        if (modern) {
            const uint16_t want = q == 0 ? kMaxRxSlots : (q == 1 ? static_cast<uint16_t>(kMaxTxSlots + kMaxTsoSlots) : uint16_t{16});
            uint16_t qsz = qmax < want ? qmax : want;
            // Round down to a power of two (VirtIO split queue requirement).
            uint16_t p2 = 4u;
            while (static_cast<uint32_t>(p2) * 2u <= qsz) p2 = static_cast<uint16_t>(p2 * 2u);
            nq.qsz = p2;
            nq.avail_off = 16u * nq.qsz;
            nq.used_off = (nq.avail_off + 6u + 2u * nq.qsz + 63u) & ~63u;
            const uint32_t q_bytes = (nq.used_off + 6u + 8u * nq.qsz + (q == 2 ? 4u : 0u) + 4095u) & ~4095u;
            nq.va = nic_dma_alloc(&d.base, ring, q_bytes, &nq.pa);
        } else {
            nq.qsz = qmax;
            nq.avail_off = 16u * nq.qsz;
            nq.used_off = (nq.avail_off + 6u + 2u * nq.qsz + 4095u) & ~4095u;
            const uint32_t q_bytes = (nq.used_off + 6u + 8u * nq.qsz + (q == 2 ? 4u : 0u) + 4095u) & ~4095u;
            nq.va = nic_dma_alloc(&d.base, ring, q_bytes, &nq.pa, 1ULL << 44);
        }
        if (!nq.va) return false;
        nq.notify_va = d.io.setup_queue(q, nq.qsz, nq.pa, nq.pa + nq.avail_off, nq.pa + nq.used_off);
    }

    if (!alloc_pkt_pool(d, ring)) return false;
    d.io.driver_ok();
    d.post_rx_buffers();
    return true;
}

} // namespace

NicDev* probe_virtio_net_mmio(abi::IoRing& ring, uintptr_t mmio_va, const abi::PciDevInfo& pinfo) {
    if (mmio_va == 0) return nullptr;
    NicProbe<VirtioNetDev> probe(ring);
    if (!probe.dev) return nullptr;
    bool ok = false;
    if (usr::mmio_r32(mmio_va + usr::kVirtioMmioMagic) == usr::kVirtioMagicVal) {
        ok = probe.dev->io.init_mmio_v2(mmio_va, 1u) && init_dev(*probe.dev, ring, nullptr);
    } else {
        probe.dev->io.init_pci_legacy_mmio(mmio_va);
        ok = init_dev(*probe.dev, ring, &pinfo);
    }
    if (!ok) return nullptr;
    bind_ops(*probe.dev, ring, pinfo.irq);
    return probe.done();
}

NicDev* probe_virtio_net_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    NicProbe<VirtioNetDev> probe(ring);
    if (!probe.dev) return nullptr;
    const uintptr_t cap_va = pinfo.virtio.valid ? abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx) : 0u;
    if (cap_va) {
        probe.dev->io.init_pci_modern(pinfo, cap_va);
    } else {
        // Legacy registers in I/O BAR 0 only, reached by port instructions or a memory window.
        if (!abi::pci_bar_is_io(pinfo, 0)) return nullptr;
        const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
        if (mmio) {
            probe.dev->io.init_pci_legacy_mmio(mmio);
        } else {
#if defined(__i386__) || defined(__x86_64__)
            probe.dev->io.init_pci_legacy_io(abi::pci_bar_port(pinfo, 0));
#else
            return nullptr;
#endif
        }
    }
    if (!init_dev(*probe.dev, ring, &pinfo)) return nullptr;
    bind_ops(*probe.dev, ring, pinfo.irq);
    return probe.done();
}

} // namespace net
