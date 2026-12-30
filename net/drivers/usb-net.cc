// USB network functions: probing, transfer queues and link state
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"
#include "common/read_all.h"

namespace net {
namespace {

constexpr uint8_t  kReqSetPacketFilter = 0x43u;
constexpr uint16_t kFilterPromisc = 1u << 0;
constexpr uint16_t kFilterAllMulticast = 1u << 1, kFilterDirected = 1u << 2, kFilterBroadcast = 1u << 3;
constexpr uint8_t  kNotifyConnection = 0x00u;

constexpr uint32_t kRxBytes = 128u * 1024u, kTxBytes = 64u * 1024u; // queued in each direction
constexpr uint32_t kTxWaitMs = 100; // for room in the queue
constexpr uint32_t kTxDirect = 2; // with fewer transfers under way a frame is sent at once instead of collected
constexpr uint32_t kIpMin = 20u;  // minimum IPv4 header size for L3 raw-IP modems

inline UsbNet* self(NicDev* n) { return reinterpret_cast<UsbNet*>(n); }

bool cdc_filter(UsbNet* d, bool on) {
    const uint16_t filter = kFilterDirected | kFilterBroadcast | kFilterAllMulticast | (on ? kFilterPromisc : 0u);
    return usb_net_request(d, 0x21u, kReqSetPacketFilter, filter, d->fn.ctrl_iface) >= 0;
}

int32_t cdc_promisc(NicDev* n, abi::IoRing&, bool on) {
    UsbNet* d = self(n);
    if (d->gone) return abi::kErrReset;
    if (cdc_filter(d, on)) return abi::kErrOk;
    // Some functions accept the normal filter but stall unsupported modes.
    if (on && cdc_filter(d, false)) return abi::kErrNotImpl;
    return abi::kErrIo;
}

void rx_fill(UsbNet* d) {
    for (uint32_t i = 0; i < d->rx.bufs; ++i) {
        if (!d->held[i]) (void)usb::usb_pipe_submit(d->hcd, &d->rx, i, d->rx_size);
    }
}

void rx_release(UsbNet* d, uint32_t buf) {
    if (--d->held[buf] == 0u && !d->gone) (void)usb::usb_pipe_submit(d->hcd, &d->rx, buf, d->rx_size);
}

void recover(UsbNet* d, usb::UsbPipe* p) {
    if (!usb::usb_pipe_recover(d->hcd, p)) d->gone = true;
}

bool tx_full(const UsbNet* d) {
    // A buffer takes up to two transfers.
    return d->tx_busy == d->tx.bufs || d->tx.tail - d->tx.head + 2u > d->tx.slots;
}

void tx_flush(UsbNet* d) {
    const uint32_t buf = d->tx_open;
    if (d->ops->tx_end) d->ops->tx_end(d, d->tx.data(buf));
    d->tx_open = usb::kNoBuf;
    if (!usb::usb_pipe_submit(d->hcd, &d->tx, buf, d->tx_len)) return;
    d->tx_next = buf + 1u == d->tx.bufs ? 0u : buf + 1u;
    ++d->tx_busy;
    if (d->ops->send_zlp && d->tx_len % d->tx.max_pkt == 0u) (void)usb::usb_pipe_submit(d->hcd, &d->tx, usb::kNoBuf, 0u);
}

void tx_reap(UsbNet* d) {
    usb::UsbXfer x{};
    while (!d->gone && usb::usb_pipe_next(d->hcd, &d->tx, &x)) {
        if (x.state != usb::XferState::kDone) {
            recover(d, &d->tx);
            d->tx_busy = 0;
            break;
        }
        if (x.buf != usb::kNoBuf) --d->tx_busy;
    }
    if (!d->gone && d->tx_open != usb::kNoBuf && d->tx_busy < kTxDirect) tx_flush(d);
}

void net_tx_poll(NicDev* n) {
    tx_reap(self(n));
    usb_net_poll_notify(self(n));
}

void net_tx_frame(NicDev* n, abi::IoRing& /*ring*/, const uint8_t* frame, size_t size) {
    auto* d = self(n);
    if (!size || size > d->max_frame) return;
    const uint32_t len = static_cast<uint32_t>(size);
    tx_reap(d);
    if (d->gone) return;
    if (d->tx_open != usb::kNoBuf && !d->ops->tx_add(d, d->tx.data(d->tx_open), frame, len)) tx_flush(d);
    else if (d->tx_open != usb::kNoBuf) ++d->tx_frames;

    if (d->tx_open == usb::kNoBuf) {
        for (uint32_t ms = 0; tx_full(d) && ms < kTxWaitMs && !d->gone;) {
            if (usb::usb_pipe_wait(d->hcd, &d->tx, 10u)) ms += 10u;
            tx_reap(d);
        }
        if (d->gone || tx_full(d)) return;
        d->tx_len = d->tx_frames = 0;
        if (!d->ops->tx_add(d, d->tx.data(d->tx_next), frame, len)) return;
        d->tx_open = d->tx_next;
        d->tx_frames = 1;
    }
    if (d->tx_busy < kTxDirect || d->tx_frames >= d->tx_max_frames) tx_flush(d);
}

bool net_tx_frame_direct(NicDev* /*self*/, abi::IoRing& /*ring*/, uint32_t /*shm_id*/, uint32_t /*shm_off*/, size_t /*len*/) {
    return false;
}

bool net_rx_has_pending(const NicDev* n) {
    auto* d = self(const_cast<NicDev*>(n));
    if (d->gone) return false;
    if (d->cur.buf != usb::kNoBuf) return true;
    if (d->rx.head == d->rx.done) d->hcd->pipe_poll(d->hcd, &d->rx);
    return d->rx.head != d->rx.done;
}

bool net_rx_pop(NicDev* n, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = self(n);
    if (d->tx_open != usb::kNoBuf) tx_reap(d); // an isolated driver is only asked for frames
    for (;;) {
        if (d->cur.buf != usb::kNoBuf) {
            const uint32_t buf = d->cur.buf;
            const uint8_t* frame = nullptr;
            uint32_t len = 0;
            const uint32_t min_len = d->ops->raw_ip ? kIpMin : kEthHeader;
            while (d->ops->rx_next(d, d->rx.data(buf), &d->cur, &frame, &len)) {
                if (len < min_len || len > d->max_frame) continue;
                ++d->held[buf];
                *frame_out = frame;
                *len_out   = len;
                *token_out = buf;
                return true;
            }
            d->cur.buf = usb::kNoBuf;
            rx_release(d, buf);
        }
        usb::UsbXfer x{};
        if (d->gone || !usb::usb_pipe_next(d->hcd, &d->rx, &x)) return false;
        if (x.state != usb::XferState::kDone) {
            ++d->base.rx_overflows;
            recover(d, &d->rx);
            if (!d->gone) rx_fill(d);
            return false;
        }
        d->held[x.buf] = 1;
        d->cur = UsbNetRx{x.buf, x.len, 0, 0, 0};
    }
}

void net_rx_repost(NicDev* n, uint32_t token) {
    auto* d = self(n);
    if (token >= d->held.size() || !d->held[token]) return;
    ++d->base.rx_reposted;
    rx_release(d, token);
}

uint32_t net_arm(NicDev* /*n*/) { return usb::client_arm(); }

bool net_removed(NicDev* n) { return self(n)->gone; }

bool net_link_up(NicDev* n) {
    auto* d = self(n);
    usb_net_poll_notify(d);
    if (d->notify_later && !d->gone) d->notify_later = !usb::usb_pipe_submit(d->hcd, &d->notify, 0, d->notify.max_pkt);
    return !d->gone && d->link;
}

void close(UsbNet* d) {
    if (d->ops && d->ops->stop && !d->gone) d->ops->stop(d);
    if (d->priv_free) {
        d->priv_free(d);
        d->priv_free = nullptr;
        d->priv = nullptr;
    }
    usb::client_close(d->hcd);
    d->hcd = nullptr;
    d->held.reset();
    d->rndis.msg.reset();
}

void net_stop(NicDev* n, abi::IoRing& /*ring*/) { close(self(n)); }

void set_endpoint(const UsbNet* d, usb::UsbPipe* p, uint8_t ep, bool is_in, uint16_t max_pkt, uint8_t burst) {
    *p = usb::UsbPipe{};
    usb::usb_pipe_endpoint(p, usb::client_device(d->hcd), ep, is_in, max_pkt);
    p->max_burst = burst;
}

void open_notify(UsbNet* d) {
    const usb::UsbNetFunction& f = d->fn;
    if (!f.ep_notify || !f.max_pkt_notify) return;
    set_endpoint(d, &d->notify, f.ep_notify, true, f.max_pkt_notify, 0u);
    d->notify.is_intr  = true;
    d->notify.interval = f.notify_interval;
    d->notify.slots    = 2;
    d->notify.bufs     = 1;
    d->notify.buf_size = 1024;
    if (usb::usb_pipe_open(d->hcd, &d->notify)) (void)usb::usb_pipe_submit(d->hcd, &d->notify, 0, d->notify.max_pkt);
    else d->notify = usb::UsbPipe{};
}

bool open_data(UsbNet* d) {
    const usb::UsbNetFunction& f = d->fn;
    auto buf_size = [](uint32_t need) {
        uint32_t n = 2048;
        while (n < need) n *= 2u;
        return n;
    };
    set_endpoint(d, &d->rx, f.ep_in, true, f.max_pkt_in, f.burst_in);
    if (d->rx_size == 0u || d->rx_size > kRxBytes || d->tx_size == 0u || d->tx_size > kTxBytes) return false;
    d->rx.buf_size = buf_size(d->rx_size);
    if (d->rx.buf_size > kRxBytes) return false;
    d->rx.slots = d->rx.bufs = kRxBytes / d->rx.buf_size;
    set_endpoint(d, &d->tx, f.ep_out, false, f.max_pkt_out, f.burst_out);
    d->tx.buf_size = buf_size(d->tx_size);
    if (d->tx.buf_size > kTxBytes) return false;
    d->tx.bufs = kTxBytes / d->tx.buf_size;
    d->tx.slots = 2u * d->tx.bufs;
    return d->held.resize(d->rx.bufs) && usb::usb_pipe_open(d->hcd, &d->rx) && usb::usb_pipe_open(d->hcd, &d->tx);
}

// The preferred kind wins over the order of the configurations.
bool find_function(UsbNet* d, uint8_t kinds) {
    usr::Vec<uint8_t> cfg;
    const usb::UsbDevice& dev = usb::client_device(d->hcd);
    uint8_t value = 0;
    for (uint8_t i = 0; i < dev.configs; ++i) {
        usb::UsbNetFunction f{};
        if (!usb::client_read_config(d->hcd, i, &cfg) || !usb::parse_net(kinds, dev, cfg.data(), static_cast<uint16_t>(cfg.size()), &f)) continue;
        if (d->fn.present && f.kind >= d->fn.kind) continue;
        d->fn = f;
        value = cfg[5];
    }
    return d->fn.present && usb::client_configure(d->hcd, value);
}

bool claim(UsbNet* d) {
    const usb::UsbNetFunction& f = d->fn;
    return usb::client_claim(d->hcd, f.ctrl_iface, "net-srv") && (f.data_iface == f.ctrl_iface || usb::client_claim(d->hcd, f.data_iface, "net-srv"));
}

bool start(UsbNet* d) {
    const usb::UsbNetFunction& f = d->fn;
    auto set_alt = [&](uint8_t iface, uint8_t alt) { return usb_net_request(d, 0x01u, usb::kReqSetInterface, alt, iface) >= 0; };
    if (f.ctrl_alt != 0u && !set_alt(f.ctrl_iface, f.ctrl_alt)) return false;
    if (f.data_iface != f.ctrl_iface) open_notify(d);
    // Alternate setting 0 has no endpoints and resets the function, the other one starts it.
    if (f.data_alt != 0u && !set_alt(f.data_iface, 0u)) return false;
    const uint32_t min_mtu = d->ops->raw_ip ? 68u : kEthMin;
    if (!d->ops->setup(d) || d->max_frame < min_mtu) return false;
    if (f.data_alt != 0u && !set_alt(f.data_iface, f.data_alt)) return false;
    if (!d->notify.slots && f.ep_notify && f.max_pkt_notify) open_notify(d);
    if (!open_data(d)) return false;
    rx_fill(d);
    return d->ops->start(d);
}

} // namespace

int32_t usb_net_request(UsbNet* d, uint8_t type, uint8_t req, uint16_t value, uint16_t index, void* data, uint16_t len) {
    const usb::UsbDevice& v = usb::client_device(d->hcd);
    return d->hcd->control_xfer(d->hcd, v.addr, v.speed, v.ep0_max_pkt, usb::make_setup(type, req, value, index, len), data, len);
}

// iMACAddress names a string of twelve hexadecimal digits in UTF-16.
bool usb_net_cdc_mac(UsbNet* d) {
    const usb::UsbNetFunction& f = d->fn;
    const usb::UsbDevice& v = usb::client_device(d->hcd);
    auto get_string = [&](uint8_t index, uint16_t lang, uint8_t* buf) {
        const usb::SetupPacket s = usb::make_setup(0x80u, usb::kReqGetDescriptor,
                                                   static_cast<uint16_t>((usb::kDescString << 8) | index), lang, 255u);
        const int32_t n = d->hcd->control_xfer(d->hcd, v.addr, v.speed, v.ep0_max_pkt, s, buf, 255u);
        return n >= 4 && buf[1] == usb::kDescString ? (buf[0] < n ? static_cast<int32_t>(buf[0]) : n) : 0;
    };
    uint8_t* mac = d->base.mac;
    uint8_t buf[255]{};
    if (!f.mac_string || get_string(0, 0, buf) < 4) return false;
    const uint16_t lang = abi::rd_le16(buf + 2);
    if (get_string(f.mac_string, lang, buf) < 2 + 12 * 2) return false;
    for (uint32_t i = 0; i < 12u; ++i) {
        const uint16_t c = abi::rd_le16(buf + 2u + i * 2u);
        uint32_t v = 0;
        if (c >= '0' && c <= '9') v = c - '0';
        else if (c >= 'a' && c <= 'f') v = c - 'a' + 10u;
        else if (c >= 'A' && c <= 'F') v = c - 'A' + 10u;
        else return false;
        mac[i / 2u] = static_cast<uint8_t>((mac[i / 2u] << 4) | v);
    }
    if (f.max_segment >= kEthMin && f.max_segment < d->max_frame) d->max_frame = f.max_segment;
    return (mac[0] & 1u) == 0u;
}

// Devicetree binding usb-device: compatible is "usbVID,PID", and the aliases name the network adapters.
bool usb_net_dt_address(UsbNet* d) {
    const usb::UsbDevice& v = usb::client_device(d->hcd);
    usr::Vec<char> want, path, text;
    if (!want.fmt("usb%x,%x", v.vendor, v.product) || !want.push('\0')) return false;
    for (uint32_t n = 0;; ++n) {
        usr::Vec<char> node;
        path.clear();
        if (!path.fmt("/dev/dt/aliases/ethernet%u", n) || !path.push('\0') || !usr::read_all(*d->ring, path.data(), node)) return false;
        path.clear();
        if (!path.fmt("/dev/dt%s/compatible", node.data()) || !path.push('\0') || !usr::read_all(*d->ring, path.data(), text)) continue;
        if (!usr::str_eq(text.data(), want.data())) continue;
        path.clear();
        if (!path.fmt("/dev/dt%s/local-mac-address", node.data()) || !path.push('\0') || !usr::read_all(*d->ring, path.data(), text)) return false;
        if (text.size() != 7u) return false; // with the NUL of read_all
        __builtin_memcpy(d->base.mac, text.data(), 6u);
        return true;
    }
}

void usb_net_cdc_start_filter(UsbNet* d) {
    if (cdc_filter(d, false)) d->base.set_promisc = cdc_promisc;
}

bool usb_net_cdc_notify(UsbNet* d, const uint8_t* msg, uint32_t len) {
    const bool before = d->link;
    if (len >= 8u && msg[0] == 0xA1u && msg[1] == kNotifyConnection) d->link = abi::rd_le16(msg + 2) != 0u;
    return d->link != before;
}

void usb_net_poll_notify(UsbNet* d) {
    usb::UsbXfer x{};
    while (d->notify.slots && !d->gone && usb::usb_pipe_next(d->hcd, &d->notify, &x)) {
        uint8_t msg[16]{};
        uint32_t len = 0;
        if (x.state == usb::XferState::kDone) {
            len = x.len < sizeof(msg) ? x.len : static_cast<uint32_t>(sizeof(msg));
            __builtin_memcpy(msg, d->notify.data(0), len);
        } else {
            recover(d, &d->notify);
            if (d->gone) return;
        }
        // CDC has the device send a notification when something changed. Some repeat the same one at every interval
        // instead of a NAK: those are read again with the next look at the link.
        d->notify_later = len && !d->ops->notify(d, msg, len);
        if (!d->notify_later) (void)usb::usb_pipe_submit(d->hcd, &d->notify, 0, d->notify.max_pkt);
        if (!len) return;
    }
}

uint32_t usb_net_put_frame(uint8_t* dst, const uint8_t* frame, uint32_t len) {
    __builtin_memcpy(dst, frame, len);
    while (len < kEthMin) dst[len++] = 0u;
    return len;
}

NicDev* probe_usb_net(abi::IoRing& ring, const abi::UsbDevInfo& info, const UsbNetFraming* const* framings, size_t count) {
    uint8_t kinds = 0;
    for (size_t i = 0; i < count; ++i) kinds |= usb::net_kind_bit(framings[i]->kind);
    NicProbe<UsbNet> probe(ring);
    UsbNet* d = probe.dev;
    // A function that fails to start leaves the choice to the remaining kinds.
    while (d && kinds) {
        *d = UsbNet{};
        d->ring = &ring;
        d->hcd = usb::client_open(info);
        if (!d->hcd) return nullptr;
        if (!find_function(d, kinds)) {
            close(d);
            return nullptr;
        }
        if (claim(d)) {
            for (size_t i = 0; i < count; ++i) if (framings[i]->kind == d->fn.kind) d->ops = framings[i];
            if (start(d)) break;
        }
        kinds &= static_cast<uint8_t>(~usb::net_kind_bit(d->fn.kind));
        close(d);
    }
    if (!d || !kinds) return nullptr;

    NicDev& b = d->base;
    b.name                = d->ops->name;
    b.raw_ip              = d->ops->raw_ip;
    b.mtu                 = static_cast<uint16_t>(d->ops->raw_ip ? d->max_frame : d->max_frame - kEthHeader);
    b.rx_ring_size        = kRxBytes / 2048u;
    b.needs_rx_poll_sleep = true;
    b.event               = usb::client_event();
    b.arm                 = net_arm;
    b.removed             = net_removed;
    b.tx_frame            = net_tx_frame;
    b.tx_frame_direct     = net_tx_frame_direct;
    b.rx_has_pending      = net_rx_has_pending;
    b.rx_pop              = net_rx_pop;
    b.rx_repost           = net_rx_repost;
    b.tx_poll             = net_tx_poll;
    b.link_up             = net_link_up;
    b.stop                = net_stop;
    return probe.done();
}

} // namespace net
