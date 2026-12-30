// Shared USB-to-serial transport engine: pipe rings, RX/TX buffering, hotplug, and CDC helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-serial/usb_serial.h"

namespace serial {
namespace {

constexpr uint32_t kRxSlots = 4u;
constexpr uint32_t kTxSlots = 4u;
constexpr uint32_t kNotifySlots = 2u;
constexpr uint32_t kTxWaitMs = 200u;
constexpr uint8_t  kMaxPipeErrors = 4u;

constexpr uint8_t kCdcSetLineCoding = 0x20u;
constexpr uint8_t kCdcSetControlLineState = 0x22u;
constexpr uint8_t kCdcSendBreak = 0x23u;
constexpr uint8_t kCdcNotifySerialState = 0x20u;

inline UsbSerial* as_usb(SerialDev* dev) { return reinterpret_cast<UsbSerial*>(dev); }

uint32_t next_pow2(uint32_t v, uint32_t lo, uint32_t hi) {
    uint32_t p = lo;
    while (p < v && p < hi) p <<= 1u;
    return p > hi ? hi : p;
}

uint32_t rx_ring_free(const UsbSerial* d) {
    return (UsbSerial::kRxRingSize - 1u) - ((d->rx_tail - d->rx_head) & (UsbSerial::kRxRingSize - 1u));
}

void rx_ring_push(UsbSerial* d, const uint8_t* src, uint32_t len) {
    const uint32_t avail = rx_ring_free(d);
    if (len > avail) len = avail;
    if (!len) return;
    const uint32_t mask = UsbSerial::kRxRingSize - 1u;
    const uint32_t tail = d->rx_tail & mask;
    const uint32_t first = UsbSerial::kRxRingSize - tail;
    if (len <= first) {
        __builtin_memcpy(d->rx_ring + tail, src, len);
    } else {
        __builtin_memcpy(d->rx_ring + tail, src, first);
        __builtin_memcpy(d->rx_ring, src + first, len - first);
    }
    d->rx_tail += len;
}

void poll_notify(UsbSerial* d) {
    if (!d->notify.slots || d->gone) return;
    usb::UsbXfer x{};
    while (usb::usb_pipe_next(d->hcd, &d->notify, &x)) {
        if (x.state == usb::XferState::kDone && x.buf != usb::kNoBuf && x.len && d->ops->notify) {
            d->ops->notify(d, d->notify.data(x.buf), x.len);
        }
        if (x.state != usb::XferState::kDone) {
            if (!usb::usb_pipe_recover(d->hcd, &d->notify)) {
                d->gone = true;
                return;
            }
            for (uint32_t i = 0; i < d->notify.bufs; ++i) {
                (void)usb::usb_pipe_submit(d->hcd, &d->notify, i, d->notify.buf_size);
            }
            return;
        }
        if (x.buf != usb::kNoBuf) (void)usb::usb_pipe_submit(d->hcd, &d->notify, x.buf, d->notify.buf_size);
    }
}

void poll_rx(UsbSerial* d) {
    if (!d->rx.slots || d->gone) return;
    usb::UsbXfer x{};
    while (usb::usb_pipe_next(d->hcd, &d->rx, &x)) {
        if (x.state != usb::XferState::kDone) {
            if (++d->rx_errors >= kMaxPipeErrors || !usb::usb_pipe_recover(d->hcd, &d->rx)) {
                d->gone = true;
                return;
            }
            for (uint32_t i = 0; i < d->rx.bufs; ++i) {
                (void)usb::usb_pipe_submit(d->hcd, &d->rx, i, d->rx_buf_size);
            }
            return;
        }
        d->rx_errors = 0;
        if (x.buf != usb::kNoBuf && x.len) {
            const uint8_t* raw = d->rx.data(x.buf);
            if (d->ops->rx_decode) {
                uint8_t decoded[512];
                // Decode in bounded chunks (covers bulk buffers up to 4 KiB cleanly without stack bloat).
                if (x.len <= sizeof(decoded)) {
                    const uint32_t n = d->ops->rx_decode(d, raw, x.len, decoded, sizeof(decoded));
                    if (n) rx_ring_push(d, decoded, n);
                } else {
                    const uint32_t mps = d->fn.max_pkt_in ? d->fn.max_pkt_in : 64u;
                    const uint32_t step = (sizeof(decoded) / mps) * mps;
                    const uint32_t chunk_step = step ? step : sizeof(decoded);
                    for (uint32_t off = 0; off < x.len; off += chunk_step) {
                        const uint32_t clen = (x.len - off < chunk_step) ? (x.len - off) : chunk_step;
                        const uint32_t n = d->ops->rx_decode(d, raw + off, clen, decoded, sizeof(decoded));
                        if (n) rx_ring_push(d, decoded, n);
                    }
                }
            } else {
                rx_ring_push(d, raw, x.len);
            }
        }
        if (x.buf != usb::kNoBuf) (void)usb::usb_pipe_submit(d->hcd, &d->rx, x.buf, d->rx_buf_size);
    }
}

void reap_tx(UsbSerial* d) {
    if (!d->tx.slots || d->gone) return;
    usb::UsbXfer x{};
    while (usb::usb_pipe_next(d->hcd, &d->tx, &x)) {
        if (x.state != usb::XferState::kDone) {
            if (++d->tx_errors >= kMaxPipeErrors || !usb::usb_pipe_recover(d->hcd, &d->tx)) {
                d->gone = true;
                d->tx_busy = 0;
                return;
            }
            d->tx_busy = 0;
            return;
        }
        d->tx_errors = 0;
        if (x.buf != usb::kNoBuf && d->tx_busy) --d->tx_busy;
    }
}

Tx serialdev_tx(SerialDev* dev, uint8_t c) {
    UsbSerial* d = as_usb(dev);
    if (d->gone) return Tx::kGone;
    return usb_serial_write(d, &c, 1u) == 1u ? Tx::kSent : (d->gone ? Tx::kGone : Tx::kBusy);
}

bool serialdev_rx(SerialDev* dev, uint8_t* out) {
    UsbSerial* d = as_usb(dev);
    usb_serial_poll(d);
    return usb_serial_read(d, out, 1u) == 1u;
}

bool serialdev_configure(SerialDev* dev, const LineConfig& line) {
    return usb_serial_configure(as_usb(dev), line);
}

bool open_pipes(UsbSerial* d) {
    const usb::UsbDevice& dev = usb::client_device(d->hcd);
    const uint32_t max_buf = d->hcd->max_buf ? d->hcd->max_buf : 4096u;
    const uint32_t rx_want = d->fn.max_pkt_in >= 512u ? (uint32_t{d->fn.max_pkt_in} * 2u) : 512u;
    const uint32_t tx_want = d->fn.max_pkt_out > 512u ? d->fn.max_pkt_out : 512u;
    d->rx_buf_size = next_pow2(rx_want, d->fn.max_pkt_in ? d->fn.max_pkt_in : 64u, max_buf);
    d->tx_buf_size = next_pow2(tx_want, d->fn.max_pkt_out ? d->fn.max_pkt_out : 64u, max_buf);

    usb::usb_pipe_endpoint(&d->rx, dev, d->fn.ep_in, true, d->fn.max_pkt_in);
    d->rx.slots = kRxSlots;
    d->rx.bufs = kRxSlots;
    d->rx.buf_size = d->rx_buf_size;
    if (!usb::usb_pipe_open(d->hcd, &d->rx)) return false;

    usb::usb_pipe_endpoint(&d->tx, dev, d->fn.ep_out, false, d->fn.max_pkt_out);
    d->tx.slots = kTxSlots;
    d->tx.bufs = kTxSlots;
    d->tx.buf_size = d->tx_buf_size;
    if (!usb::usb_pipe_open(d->hcd, &d->tx)) {
        usb::usb_pipe_close(d->hcd, &d->rx);
        return false;
    }

    if (d->fn.ep_notify && d->fn.max_pkt_notify && d->ops->notify) {
        usb::usb_pipe_endpoint(&d->notify, dev, d->fn.ep_notify, true, d->fn.max_pkt_notify);
        d->notify.is_intr = true;
        d->notify.interval = d->fn.notify_interval ? d->fn.notify_interval : 10u;
        d->notify.slots = kNotifySlots;
        d->notify.bufs = kNotifySlots;
        d->notify.buf_size = next_pow2(d->fn.max_pkt_notify, 16u, max_buf);
        if (usb::usb_pipe_open(d->hcd, &d->notify)) {
            for (uint32_t i = 0; i < d->notify.bufs; ++i) {
                (void)usb::usb_pipe_submit(d->hcd, &d->notify, i, d->notify.buf_size);
            }
        }
    }

    for (uint32_t i = 0; i < d->rx.bufs; ++i) {
        (void)usb::usb_pipe_submit(d->hcd, &d->rx, i, d->rx_buf_size);
    }
    return true;
}

} // namespace

int32_t usb_serial_ctrl(UsbSerial* d, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx, void* data, uint16_t len) {
    if (!d || !d->hcd || d->gone) return -1;
    const usb::UsbDevice& dev = usb::client_device(d->hcd);
    const usb::SetupPacket s = usb::make_setup(bm, req, val, idx, len);
    return d->hcd->control_xfer(d->hcd, dev.addr, dev.speed, dev.ep0_max_pkt, s, data, len);
}

bool usb_serial_read_bcd_device(UsbSerial* d) {
    uint8_t desc[18]{};
    const int32_t n = usb_serial_ctrl(d, 0x80u, usb::kReqGetDescriptor,
                                      static_cast<uint16_t>(usb::kDescDevice) << 8, 0u, desc, sizeof(desc));
    if (n < 14) return false;
    d->bcd_device = abi::rd_le16(desc + 12);
    return true;
}

bool usb_serial_cdc_line_coding(UsbSerial* d, const LineConfig& line) {
    uint8_t coding[7]{};
    abi::wr_le32(coding, line.baud ? line.baud : 115200u);
    coding[4] = (line.stop_bits == 2u) ? 2u : 0u;
    coding[5] = (line.parity == 'o') ? 1u : (line.parity == 'e' ? 2u : 0u);
    coding[6] = (line.data_bits >= 5u && line.data_bits <= 8u) ? line.data_bits : 8u;
    return usb_serial_ctrl(d, 0x21u, kCdcSetLineCoding, 0u, d->fn.ctrl_iface, coding, sizeof(coding)) >= 0;
}

bool usb_serial_cdc_control_line_state(UsbSerial* d, bool dtr, bool rts) {
    const uint16_t val = static_cast<uint16_t>((dtr ? 1u : 0u) | (rts ? 2u : 0u));
    return usb_serial_ctrl(d, 0x21u, kCdcSetControlLineState, val, d->fn.ctrl_iface) >= 0;
}

bool usb_serial_cdc_send_break(UsbSerial* d, bool on) {
    return usb_serial_ctrl(d, 0x21u, kCdcSendBreak, on ? 0xFFFFu : 0x0000u, d->fn.ctrl_iface) >= 0;
}

void usb_serial_cdc_notify(UsbSerial* d, const uint8_t* pkt, uint32_t len) {
    // CDC PSTN 1.2 SERIAL_STATE notification (bmRequestType=0xA1, bNotification=0x20, 2-byte LE bitmap at offset 8).
    if (len < 10u || pkt[0] != 0xA1u || pkt[1] != kCdcNotifySerialState) return;
    const uint16_t st = abi::rd_le16(pkt + 8);
    uint8_t m = d->modem_status & kModemCts; // CDC SERIAL_STATE does not report CTS; preserve it
    if (st & 0x0001u) m |= kModemDcd;
    if (st & 0x0002u) m |= kModemDsr;
    if (st & 0x0008u) m |= kModemRi;
    d->modem_status = m;
}

const UsbSerialOps* usb_serial_ops_for(usb::UsbSerialKind kind) {
    switch (kind) {
    case usb::UsbSerialKind::kCdcAcm: return &kUsbSerialCdcAcm;
    case usb::UsbSerialKind::kFtdi:   return &kUsbSerialFtdi;
    case usb::UsbSerialKind::kCp210x: return &kUsbSerialCp210x;
    case usb::UsbSerialKind::kCh34x:  return &kUsbSerialCh34x;
    case usb::UsbSerialKind::kPl2303: return &kUsbSerialPl2303;
    default:                          return nullptr;
    }
}

bool probe_usb_serial(abi::IoRing& ring, const abi::UsbDevInfo& info, usr::Vec<UsbSerial*>& out) {
    usr::Vec<uint8_t> cfg;
    if (!usb::client_selected_config(info, &cfg) || cfg.size() < 9u) return false;

    usb::UsbDevice dev{};
    dev.addr = info.addr;
    dev.speed = static_cast<usb::UsbSpeed>(info.speed);
    dev.ep0_max_pkt = info.ep0_max_pkt;
    dev.vendor = info.vendor;
    dev.product = info.product;
    dev.dev_class = info.dev_class;
    dev.configs = info.configs;
    dev.config_val = info.config;

    usr::Vec<usb::UsbSerialFunction> funcs;
    if (!usb::parse_serial(dev, cfg.data(), static_cast<uint16_t>(cfg.size()), &funcs) || funcs.empty()) return false;

    usb::UsbHcd* hcd = usb::client_open(info);
    if (!hcd) return false;

    auto* shared = usr::make<UsbSerialDevice>();
    if (!shared) {
        usb::client_close(hcd);
        return false;
    }
    shared->hcd = hcd;
    shared->dev_id = info.id;
    shared->refs = 0;

    size_t attached = 0;
    for (size_t i = 0; i < funcs.size(); ++i) {
        const usb::UsbSerialFunction& fn = funcs[i];
        const UsbSerialOps* ops = usb_serial_ops_for(fn.kind);
        if (!ops) continue;
        if (!usb::client_claim(hcd, fn.ctrl_iface, ops->name)) continue;
        if (fn.data_iface != fn.ctrl_iface && !usb::client_claim(hcd, fn.data_iface, ops->name)) continue;

        if (fn.data_alt != 0u) {
            const usb::UsbDevice& dinfo = usb::client_device(hcd);
            const usb::SetupPacket set_alt = usb::make_setup(0x01u, usb::kReqSetInterface, fn.data_alt, fn.data_iface, 0u);
            if (hcd->control_xfer(hcd, dinfo.addr, dinfo.speed, dinfo.ep0_max_pkt, set_alt, nullptr, 0u) < 0) continue;
        }

        auto* port = usr::make<UsbSerial>();
        if (!port) continue;
        port->shared = shared;
        port->hcd = hcd;
        port->ring = &ring;
        port->ops = ops;
        port->fn = fn;
        port->dev_id = info.id;
        port->vendor = info.vendor;
        port->product = info.product;
        port->base.name = ops->name;
        port->base.tx = serialdev_tx;
        port->base.rx = serialdev_rx;
        port->base.configure = serialdev_configure;
        if (funcs.size() > 1u) port->chip_flags |= 1u; // multi-interface device hint (e.g. FT2232/FT4232)

        if ((ops->setup && !ops->setup(port)) || !open_pipes(port)) {
            if (ops->close) ops->close(port);
            usr::destroy(port);
            continue;
        }
        // Apply sensible default 115200 8N1 DTR+RTS on attach.
        (void)usb_serial_configure(port, port->line);
        if (!out.push(port)) {
            usb::usb_pipe_close(hcd, &port->rx);
            usb::usb_pipe_close(hcd, &port->tx);
            usb::usb_pipe_close(hcd, &port->notify);
            if (ops->close) ops->close(port);
            usr::destroy(port);
            continue;
        }
        ++shared->refs;
        ++attached;
    }

    if (attached == 0) {
        usr::destroy(shared);
        usb::client_close(hcd);
        return false;
    }
    return true;
}

void usb_serial_poll(UsbSerial* d) {
    if (!d || d->gone) return;
    if (!usb::client_present(d->dev_id)) {
        d->gone = true;
        return;
    }
    reap_tx(d);
    poll_rx(d);
    poll_notify(d);
}

size_t usb_serial_rx_avail(const UsbSerial* d) {
    if (!d) return 0;
    return (d->rx_tail - d->rx_head) & (UsbSerial::kRxRingSize - 1u);
}

size_t usb_serial_read(UsbSerial* d, uint8_t* dst, size_t len) {
    if (!d || !dst || !len) return 0;
    const size_t avail = usb_serial_rx_avail(d);
    if (!avail) return 0;
    const size_t take = len < avail ? len : avail;
    const uint32_t mask = UsbSerial::kRxRingSize - 1u;
    const uint32_t head = d->rx_head & mask;
    const size_t first = UsbSerial::kRxRingSize - head;
    if (take <= first) {
        __builtin_memcpy(dst, d->rx_ring + head, take);
    } else {
        __builtin_memcpy(dst, d->rx_ring + head, first);
        __builtin_memcpy(dst + first, d->rx_ring, take - first);
    }
    d->rx_head += static_cast<uint32_t>(take);
    return take;
}

size_t usb_serial_write(UsbSerial* d, const uint8_t* src, size_t len) {
    if (!d || !src || !len || d->gone) return 0;
    size_t sent = 0;
    while (sent < len && !d->gone) {
        reap_tx(d);
        if (d->gone) break;
        for (uint32_t waited = 0; d->tx_busy >= d->tx.bufs && waited < kTxWaitMs && !d->gone;) {
            if (usb::usb_pipe_wait(d->hcd, &d->tx, 10u)) waited += 10u;
            reap_tx(d);
        }
        if (d->gone || d->tx_busy >= d->tx.bufs) break;

        const uint32_t chunk = (len - sent < d->tx_buf_size) ? static_cast<uint32_t>(len - sent) : d->tx_buf_size;
        const uint32_t buf = d->tx_next;
        __builtin_memcpy(d->tx.data(buf), src + sent, chunk);
        if (!usb::usb_pipe_submit(d->hcd, &d->tx, buf, chunk)) {
            d->gone = true;
            break;
        }
        d->tx_next = (buf + 1u == d->tx.bufs) ? 0u : buf + 1u;
        ++d->tx_busy;
        sent += chunk;
    }
    return sent;
}

bool usb_serial_configure(UsbSerial* d, const LineConfig& line) {
    if (!d || d->gone || !d->ops || !d->ops->configure) return false;
    d->line = line;
    return d->ops->configure(d, line);
}

bool usb_serial_set_modem(UsbSerial* d, bool dtr, bool rts) {
    if (!d || d->gone || !d->ops) return false;
    d->line.dtr = dtr;
    d->line.rts = rts;
    if (d->ops->set_modem) return d->ops->set_modem(d, dtr, rts);
    return d->ops->configure ? d->ops->configure(d, d->line) : false;
}

bool usb_serial_set_break(UsbSerial* d, bool on) {
    if (!d || d->gone || !d->ops) return false;
    d->break_on = on;
    return d->ops->set_break ? d->ops->set_break(d, on) : false;
}

void usb_serial_close(UsbSerial* d) {
    if (!d) return;
    if (!d->gone && d->ops && d->ops->close) d->ops->close(d);
    if (d->hcd) {
        usb::usb_pipe_close(d->hcd, &d->rx);
        usb::usb_pipe_close(d->hcd, &d->tx);
        usb::usb_pipe_close(d->hcd, &d->notify);
    }
    if (d->shared) {
        if (--d->shared->refs == 0u) {
            usb::client_close(d->shared->hcd);
            usr::destroy(d->shared);
        }
        d->shared = nullptr;
    }
    d->hcd = nullptr;
    usr::destroy(d);
}

} // namespace serial
