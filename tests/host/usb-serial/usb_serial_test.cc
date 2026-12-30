// Host test suite for krnl USB serial drivers:
//   1. USB CDC-ACM (single & multi-port composite, excluding RNDIS)
//   2. FTDI (FT232R, FT2232H dual-channel, baud divisors, 2-byte status stripping across multi-packet transfers)
//   3. Silicon Labs CP210x (CP2102N + legacy CP2101 SET_BAUDDIV fallback + CP2105 dual)
//   4. WCH CH340 / CH341 (baud prescaler/divisor accuracy, active-low modem ctrl, break, interrupt notify)
//   5. Prolific PL2303 (classic HX + HX-N/G-series init, shared CDC-ACM line coding & SERIAL_STATE notify)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "drivers/usb-serial/usb_serial.h"

namespace {

using Bytes = std::vector<uint8_t>;

int g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("FAIL line %d: %s\n", __LINE__, #c))))

struct CtrlLog {
    uint8_t bm, req;
    uint16_t val, idx;
    Bytes data;
};

struct MockUsbSerial {
    uint16_t bcd_device = 0x0600u;
    bool stall_cp_set_baud = false;
    bool reject_pl_classic = false;
    std::vector<CtrlLog> ctrls;
    std::deque<Bytes> rx_pkts[4];     // indexed by ep_num & 3
    std::deque<Bytes> intr_pkts[4];
    std::vector<Bytes> tx_pkts[4];

    int32_t control(const usb::SetupPacket& s, void* data, uint16_t len) {
        const uint16_t val = abi::le16_to_cpu(s.wValue);
        const uint16_t idx = abi::le16_to_cpu(s.wIndex);
        CtrlLog log{s.bmRequestType, s.bRequest, val, idx, {}};
        if ((s.bmRequestType & 0x80u) == 0u && data && len) {
            const auto* p = static_cast<const uint8_t*>(data);
            log.data.assign(p, p + len);
        }
        ctrls.push_back(log);

        // Standard GET_DESCRIPTOR(Device) -> 18-byte device descriptor with bcdDevice.
        if (s.bmRequestType == 0x80u && s.bRequest == usb::kReqGetDescriptor && (val >> 8) == usb::kDescDevice) {
            uint8_t d[18]{};
            d[0] = 18; d[1] = 1;
            d[12] = static_cast<uint8_t>(bcd_device & 0xFFu);
            d[13] = static_cast<uint8_t>(bcd_device >> 8);
            const uint16_t n = len < sizeof(d) ? len : sizeof(d);
            if (data && n) std::memcpy(data, d, n);
            return n;
        }
        // CP2101 legacy fallback test
        if (stall_cp_set_baud && s.bmRequestType == 0x41u && s.bRequest == 0x1Eu) return -1;
        // PL2303 HXN probe test
        if (reject_pl_classic && s.bmRequestType == 0xC0u && s.bRequest == 0x01u) return -1;
        // CH34x GET_VERSION / READ_REG
        if (s.bmRequestType == 0xC0u && s.bRequest == 0x5Fu && data && len >= 2) {
            static_cast<uint8_t*>(data)[0] = 0x31u;
            static_cast<uint8_t*>(data)[1] = 0x00u;
            return 2;
        }
        if ((s.bmRequestType & 0x80u) != 0u && data && len) {
            std::memset(data, 0, len);
            return len;
        }
        return len;
    }

    void poll_pipe(usb::UsbPipe* p) {
        const uint32_t slot_ep = p->ep_num & 3u;
        while (p->done != p->tail) {
            usb::UsbXfer& x = p->slot(p->done);
            if (p->is_in) {
                auto& q = p->is_intr ? intr_pkts[slot_ep] : rx_pkts[slot_ep];
                if (q.empty()) break;
                Bytes pkt = q.front();
                q.pop_front();
                const uint32_t n = pkt.size() < x.len ? static_cast<uint32_t>(pkt.size()) : x.len;
                if (x.buf != usb::kNoBuf && n) std::memcpy(p->data(x.buf), pkt.data(), n);
                x.len = n;
                x.state = usb::XferState::kDone;
                ++p->done;
            } else {
                Bytes pkt;
                if (x.buf != usb::kNoBuf && x.len) {
                    const uint8_t* ptr = p->data(x.buf);
                    pkt.assign(ptr, ptr + x.len);
                }
                tx_pkts[slot_ep].push_back(pkt);
                x.state = usb::XferState::kDone;
                ++p->done;
            }
        }
    }
};

MockUsbSerial* g_mock = nullptr;
bool g_unplugged = false;
Bytes g_cfg;
std::vector<uint8_t> g_claimed;
uint32_t g_open_count = 0;

struct Host {
    usb::UsbHcd hcd{};
    usb::UsbDevice dev{};
};

int32_t hcd_control(usb::UsbHcd*, uint8_t, usb::UsbSpeed, uint16_t, const usb::SetupPacket& s, void* data, uint16_t len) {
    if (g_unplugged || !g_mock) return -1;
    return g_mock->control(s, data, len);
}
bool hcd_pipe_open(usb::UsbHcd*, usb::UsbPipe* p) {
    p->buf_va = reinterpret_cast<uintptr_t>(std::calloc(p->bufs, p->buf_size));
    return p->buf_va != 0;
}
void hcd_pipe_close(usb::UsbHcd*, usb::UsbPipe* p) {
    std::free(reinterpret_cast<void*>(p->buf_va));
    p->buf_va = 0;
}
void hcd_pipe_queue(usb::UsbHcd*, usb::UsbPipe*, uint32_t) {}
bool hcd_pipe_reset(usb::UsbHcd*, usb::UsbPipe*) { return !g_unplugged; }
void hcd_pipe_poll(usb::UsbHcd*, usb::UsbPipe* p) {
    if (g_unplugged) {
        while (p->done != p->tail) {
            p->slot(p->done).state = usb::XferState::kError;
            ++p->done;
        }
        return;
    }
    if (g_mock) g_mock->poll_pipe(p);
}

// Descriptor builders
void add_cfg_hdr(Bytes& b, uint8_t nifaces) {
    b.insert(b.end(), {9, usb::kDescConfig, 0, 0, nifaces, 1, 0, 0x80, 50});
}
void finish_cfg(Bytes& b) {
    b[2] = static_cast<uint8_t>(b.size() & 0xFFu);
    b[3] = static_cast<uint8_t>(b.size() >> 8);
}
void add_iface(Bytes& b, uint8_t num, uint8_t alt, uint8_t neps, uint8_t cls, uint8_t sub, uint8_t proto) {
    b.insert(b.end(), {9, usb::kDescInterface, num, alt, neps, cls, sub, proto, 0});
}
void add_cdc_union(Bytes& b, uint8_t ctrl, uint8_t data) {
    b.insert(b.end(), {5, usb::kDescCsInterface, usb::kCdcUnion, ctrl, data});
}
void add_ep(Bytes& b, uint8_t addr, uint8_t attr, uint16_t mps, uint8_t interval = 0) {
    b.insert(b.end(), {7, usb::kDescEndpoint, addr, attr,
                       static_cast<uint8_t>(mps & 0xFFu), static_cast<uint8_t>(mps >> 8), interval});
}

abi::UsbDevInfo make_info(uint32_t id, uint16_t vid, uint16_t pid, usb::UsbSpeed speed = usb::UsbSpeed::kFull) {
    abi::UsbDevInfo info{};
    info.id = id;
    info.vendor = vid;
    info.product = pid;
    info.speed = static_cast<uint8_t>(speed);
    info.configs = 1;
    info.config = 1;
    info.addr = 3;
    info.ep0_max_pkt = 64;
    info.max_buf = 4096;
    return info;
}

} // namespace

// Mock abi::, usr::, and usb::client_* hooks for host testing (matches tests/host/usb-wwan).
intptr_t abi::sys_ring_enter(IoRing* ring, uintptr_t) {
    for (; ring->sq_head != ring->sq_tail; ++ring->sq_head) {
        const Sqe& q = ring->sq[ring->sq_head & ring->mask];
        Cqe& c = ring->cq[ring->cq_tail & ring->mask];
        c = Cqe{};
        c.user_data = q.user_data;
        c.result = kErrOk;
        ++ring->cq_tail;
    }
    return 0;
}

namespace usr {
void init_heap(abi::IoRing*) {}
abi::IoRing* heap_ring() { return nullptr; }
void* malloc(size_t n) { return std::malloc(n); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void  free(void* p) { std::free(p); }
} // namespace usr

namespace usb {
bool client_selected_config(const abi::UsbDevInfo&, usr::Vec<uint8_t>* out) {
    out->clear();
    for (uint8_t b : g_cfg) (void)out->push(b);
    return true;
}
UsbHcd* client_open(const abi::UsbDevInfo& info) {
    auto* h = new Host{};
    h->hcd.remote = true;
    h->hcd.max_buf = info.max_buf;
    h->hcd.control_xfer = hcd_control;
    h->hcd.pipe_open = hcd_pipe_open;
    h->hcd.pipe_close = hcd_pipe_close;
    h->hcd.pipe_queue = hcd_pipe_queue;
    h->hcd.pipe_poll = hcd_pipe_poll;
    h->hcd.pipe_reset = hcd_pipe_reset;
    h->dev.addr = info.addr;
    h->dev.speed = static_cast<UsbSpeed>(info.speed);
    h->dev.ep0_max_pkt = info.ep0_max_pkt;
    h->dev.vendor = info.vendor;
    h->dev.product = info.product;
    ++g_open_count;
    return &h->hcd;
}
void client_close(UsbHcd* hcd) {
    if (!hcd) return;
    --g_open_count;
    delete reinterpret_cast<Host*>(hcd);
}
const UsbDevice& client_device(const UsbHcd* hcd) { return reinterpret_cast<const Host*>(hcd)->dev; }
bool client_claim(UsbHcd*, uint8_t iface, const char*) {
    g_claimed.push_back(iface);
    return true;
}
bool client_present(uint32_t) { return !g_unplugged; }
} // namespace usb

namespace {

void test_cdc_acm_and_rndis_exclusion() {
    abi::IoRing ring{};
    // 1. Ensure RNDIS (class 02/sub 02/proto 0xFF) is NOT misidentified as CDC-ACM serial!
    Bytes rndis_cfg;
    add_cfg_hdr(rndis_cfg, 2);
    add_iface(rndis_cfg, 0, 0, 1, usb::kClassComm, usb::kSubClassAcm, 0xFFu);
    add_ep(rndis_cfg, 0x81, 3, 16, 10);
    add_iface(rndis_cfg, 1, 0, 2, usb::kClassCdcData, 0, 0);
    add_ep(rndis_cfg, 0x82, 2, 64);
    add_ep(rndis_cfg, 0x02, 2, 64);
    finish_cfg(rndis_cfg);
    usb::UsbDevice rdev{};
    rdev.vendor = 0x1234; rdev.product = 0x5678;
    usr::Vec<usb::UsbSerialFunction> funcs;
    CHECK(!usb::parse_serial(rdev, rndis_cfg.data(), static_cast<uint16_t>(rndis_cfg.size()), &funcs));

    // 2. Dual-port composite CDC-ACM device (e.g. RP2040 / ESP32-S3 / CH343).
    g_cfg.clear();
    add_cfg_hdr(g_cfg, 4);
    add_iface(g_cfg, 0, 0, 1, usb::kClassComm, usb::kSubClassAcm, 0x01u);
    add_cdc_union(g_cfg, 0, 1);
    add_ep(g_cfg, 0x81, 3, 16, 16);
    add_iface(g_cfg, 1, 0, 2, usb::kClassCdcData, 0, 0);
    add_ep(g_cfg, 0x82, 2, 64);
    add_ep(g_cfg, 0x02, 2, 64);
    add_iface(g_cfg, 2, 0, 1, usb::kClassComm, usb::kSubClassAcm, 0x00u);
    add_cdc_union(g_cfg, 2, 3);
    add_ep(g_cfg, 0x83, 3, 16, 16);
    add_iface(g_cfg, 3, 0, 2, usb::kClassCdcData, 0, 0);
    add_ep(g_cfg, 0x83, 2, 64); // EP3 IN (data)
    add_ep(g_cfg, 0x03, 2, 64);
    finish_cfg(g_cfg);

    MockUsbSerial mock;
    g_mock = &mock; g_unplugged = false; g_claimed.clear();
    usr::Vec<serial::UsbSerial*> ports;
    CHECK(serial::probe_usb_serial(ring, make_info(1, 0x2E8Au, 0x000Au), ports));
    CHECK(ports.size() == 2u);
    CHECK(g_open_count == 1u);
    CHECK(g_claimed.size() == 4u);
    CHECK(std::strcmp(ports[0]->ops->name, "cdc-acm") == 0);

    // Verify SET_LINE_CODING (115200 8N1) and SET_CONTROL_LINE_STATE on port 0.
    CHECK(serial::usb_serial_configure(ports[0], {57600u, 7u, 2u, 'e', true, false}));
    bool found_lc = false, found_cls = false;
    for (const auto& c : mock.ctrls) {
        if (c.bm == 0x21u && c.req == 0x20u && c.idx == 0u && c.data.size() == 7u && abi::rd_le32(c.data.data()) == 57600u) {
            CHECK(c.data[4] == 2u && c.data[5] == 2u && c.data[6] == 7u);
            found_lc = true;
        }
        if (c.bm == 0x21u && c.req == 0x22u && c.idx == 0u && c.val == 1u) found_cls = true;
    }
    CHECK(found_lc && found_cls);

    // Break + Interrupt SERIAL_STATE notification (DCD + DSR + RI = 0x000B)
    CHECK(serial::usb_serial_set_break(ports[0], true));
    CHECK(mock.ctrls.back().req == 0x23u && mock.ctrls.back().val == 0xFFFFu);
    mock.intr_pkts[1].push_back({0xA1, 0x20, 0, 0, 0, 0, 2, 0, 0x0B, 0x00});
    mock.rx_pkts[2].push_back({'O', 'K', '\r', '\n'});
    serial::usb_serial_poll(ports[0]);
    CHECK((ports[0]->modem_status & (serial::kModemDcd | serial::kModemDsr | serial::kModemRi)) ==
          (serial::kModemDcd | serial::kModemDsr | serial::kModemRi));
    uint8_t rbuf[16]{};
    CHECK(serial::usb_serial_read(ports[0], rbuf, sizeof(rbuf)) == 4u);
    CHECK(std::memcmp(rbuf, "OK\r\n", 4) == 0);

    // TX write + shared close refcounting across both ports
    const uint8_t msg[] = "AT\r";
    CHECK(serial::usb_serial_write(ports[0], msg, 3) == 3u);
    serial::usb_serial_poll(ports[0]);
    CHECK(mock.tx_pkts[2].size() == 1u && mock.tx_pkts[2][0] == Bytes({'A', 'T', '\r'}));

    serial::usb_serial_close(ports[0]);
    CHECK(g_open_count == 1u); // still held by port 1
    serial::usb_serial_close(ports[1]);
    CHECK(g_open_count == 0u);
}

void test_ftdi_single_and_dual() {
    abi::IoRing ring{};
    // FT2232H dual-channel high-speed device (0x0403:0x6010, bcdDevice=0x0700, 512-byte MPS)
    g_cfg.clear();
    add_cfg_hdr(g_cfg, 2);
    add_iface(g_cfg, 0, 0, 2, 0xFF, 0xFF, 0xFF);
    add_ep(g_cfg, 0x81, 2, 512);
    add_ep(g_cfg, 0x02, 2, 512);
    add_iface(g_cfg, 1, 0, 2, 0xFF, 0xFF, 0xFF);
    add_ep(g_cfg, 0x83, 2, 512);
    add_ep(g_cfg, 0x04, 2, 512);
    finish_cfg(g_cfg);

    MockUsbSerial mock;
    mock.bcd_device = 0x0700u; // FT2232H (12 MHz H-series clock)
    g_mock = &mock; g_unplugged = false; g_claimed.clear();
    usr::Vec<serial::UsbSerial*> ports;
    CHECK(serial::probe_usb_serial(ring, make_info(2, 0x0403u, 0x6010u, usb::UsbSpeed::kHigh), ports));
    CHECK(ports.size() == 2u);
    CHECK(std::strcmp(ports[0]->ops->name, "ftdi") == 0);
    CHECK(ports[0]->chip_variant == 2u); // kFtdiHigh

    // Configure port 1 (channel 2) at 921600 8O1 + break
    mock.ctrls.clear();
    CHECK(serial::usb_serial_configure(ports[1], {921600u, 8u, 1u, 'o', true, true}));
    bool baud_ok = false, data_ok = false, modem_ok = false;
    for (const auto& c : mock.ctrls) {
        if (c.bm == 0x40u && c.req == 0x03u) {
            // H-series channel 2: low byte = 2, bit 9 = 0x0200 (/10 clock)
            CHECK((c.idx & 0x02FFu) == 0x0202u);
            // 12M / 921600 = 13.02 -> div_int = 13
            CHECK((c.val & 0x3FFFu) == 13u);
            baud_ok = true;
        }
        if (c.bm == 0x40u && c.req == 0x04u) {
            CHECK(c.idx == 2u && c.val == (8u | (1u << 8)));
            data_ok = true;
        }
        if (c.bm == 0x40u && c.req == 0x01u) {
            CHECK(c.idx == 2u && c.val == 0x0303u);
            modem_ok = true;
        }
    }
    CHECK(baud_ok && data_ok && modem_ok);

    // Multi-packet FTDI RX: 2 USB packets (512B + 6B), each prefixed with 2-byte status header!
    Bytes multi(512 + 6, 'A');
    multi[0] = 0x31u; multi[1] = 0x60u; // CTS + DSR set in header 0
    multi[512] = 0xB1u; multi[513] = 0x60u; // CTS + DSR + DCD set in header 1
    multi[514] = 'X'; multi[515] = 'Y'; multi[516] = 'Z'; multi[517] = '!';
    mock.rx_pkts[1].push_back(multi);
    // Also push a 2-byte status-only keepalive (0 payload bytes)
    mock.rx_pkts[1].push_back({0xB1u, 0x60u});
    serial::usb_serial_poll(ports[0]);
    CHECK(serial::usb_serial_rx_avail(ports[0]) == 510u + 4u);
    CHECK((ports[0]->modem_status & (serial::kModemCts | serial::kModemDsr | serial::kModemDcd)) ==
          (serial::kModemCts | serial::kModemDsr | serial::kModemDcd));
    uint8_t out[600]{};
    CHECK(serial::usb_serial_read(ports[0], out, sizeof(out)) == 514u);
    CHECK(out[0] == 'A' && out[509] == 'A' && std::memcmp(out + 510, "XYZ!", 4) == 0);

    // Test SerialDev single-byte tx/rx interface
    CHECK(ports[0]->base.tx(&ports[0]->base, 'Q') == serial::Tx::kSent);
    serial::usb_serial_poll(ports[0]);
    CHECK(mock.tx_pkts[2].size() == 1u && mock.tx_pkts[2][0] == Bytes({'Q'}));

    serial::usb_serial_close(ports[0]);
    serial::usb_serial_close(ports[1]);
    CHECK(g_open_count == 0u);
}

void test_cp210x() {
    abi::IoRing ring{};
    g_cfg.clear();
    add_cfg_hdr(g_cfg, 1);
    add_iface(g_cfg, 0, 0, 2, 0xFF, 0, 0);
    add_ep(g_cfg, 0x81, 2, 64);
    add_ep(g_cfg, 0x01, 2, 64);
    finish_cfg(g_cfg);

    // CP2102N normal SET_BAUDRATE + close IFC_ENABLE=0
    MockUsbSerial mock;
    g_mock = &mock; g_unplugged = false;
    usr::Vec<serial::UsbSerial*> ports;
    CHECK(serial::probe_usb_serial(ring, make_info(3, 0x10C4u, 0xEA60u), ports));
    CHECK(ports.size() == 1u && std::strcmp(ports[0]->ops->name, "cp210x") == 0);
    CHECK(serial::usb_serial_configure(ports[0], {230400u, 8u, 2u, 'e', false, true}));
    bool got_enable = false, got_baud = false, got_lctl = false, got_mhs = false;
    for (const auto& c : mock.ctrls) {
        if (c.bm == 0x41u && c.req == 0x00u && c.val == 1u) got_enable = true;
        if (c.bm == 0x41u && c.req == 0x1Eu && c.data.size() == 4u && abi::rd_le32(c.data.data()) == 230400u) got_baud = true;
        if (c.bm == 0x41u && c.req == 0x03u && c.val == ((8u << 8) | (2u << 4) | 2u)) got_lctl = true;
        if (c.bm == 0x41u && c.req == 0x07u && c.val == 0x0302u) got_mhs = true;
    }
    CHECK(got_enable && got_baud && got_lctl && got_mhs);
    serial::usb_serial_close(ports[0]);
    CHECK(mock.ctrls.back().req == 0x00u && mock.ctrls.back().val == 0u); // IFC_ENABLE=0

    // Legacy CP2101 fallback to SET_BAUDDIV (0x01) when SET_BAUDRATE (0x1E) stalls
    MockUsbSerial legacy;
    legacy.stall_cp_set_baud = true;
    g_mock = &legacy;
    ports.clear();
    CHECK(serial::probe_usb_serial(ring, make_info(4, 0x10C4u, 0xEA60u), ports));
    bool got_bauddiv = false;
    for (const auto& c : legacy.ctrls) {
        // 3686400 / 115200 = 32
        if (c.bm == 0x41u && c.req == 0x01u && c.val == 32u) got_bauddiv = true;
    }
    CHECK(got_bauddiv);
    serial::usb_serial_close(ports[0]);
}

void test_ch34x() {
    abi::IoRing ring{};
    g_cfg.clear();
    add_cfg_hdr(g_cfg, 1);
    add_iface(g_cfg, 0, 0, 3, 0xFF, 0x01, 0x02);
    add_ep(g_cfg, 0x82, 2, 32);
    add_ep(g_cfg, 0x02, 2, 32);
    add_ep(g_cfg, 0x81, 3, 8, 1);
    finish_cfg(g_cfg);

    MockUsbSerial mock;
    g_mock = &mock; g_unplugged = false;
    usr::Vec<serial::UsbSerial*> ports;
    CHECK(serial::probe_usb_serial(ring, make_info(5, 0x1A86u, 0x7523u), ports));
    CHECK(ports.size() == 1u && std::strcmp(ports[0]->ops->name, "ch34x") == 0);
    CHECK(ports[0]->chip_variant == 0x31u);

    // Check exact baud encoding accuracy across 9600, 115200, 921600
    auto verify_ch34x_baud = [&](uint32_t baud) {
        mock.ctrls.clear();
        CHECK(serial::usb_serial_configure(ports[0], {baud, 8u, 1u, 'n', true, false}));
        uint16_t reg1312 = 0;
        bool got_modem = false;
        for (const auto& c : mock.ctrls) {
            if (c.bm == 0x40u && c.req == 0x9Au && c.val == 0x1312u) reg1312 = c.idx;
            // DTR=1 (0x20), RTS=0 -> active-low ~0x20 & 0xFF = 0xDF
            if (c.bm == 0x40u && c.req == 0xA4u && c.val == 0xDFu) got_modem = true;
        }
        CHECK(reg1312 != 0u && got_modem);
        const uint8_t code = static_cast<uint8_t>(reg1312 & 0xFFu);
        const uint32_t div = 256u - static_cast<uint32_t>(reg1312 >> 8);
        const uint32_t ps = code & 3u;
        const bool fast = (code & 4u) != 0u;
        const double clk = (fast ? 12000000.0 : 6000000.0) / std::pow(8.0, 3.0 - ps);
        const double actual = clk / div;
        const double rel_err = std::fabs(actual - baud) / baud;
        CHECK(rel_err < 0.01); // < 1% baud error
    };
    verify_ch34x_baud(9600u);
    verify_ch34x_baud(115200u);
    verify_ch34x_baud(921600u);

    // Active-low interrupt status (bit0=CTS=0, bit3=DCD=0 -> CTS & DCD asserted)
    mock.intr_pkts[1].push_back({0x00, 0x00, static_cast<uint8_t>(~(0x01u | 0x08u)), 0x00});
    serial::usb_serial_poll(ports[0]);
    CHECK((ports[0]->modem_status & (serial::kModemCts | serial::kModemDcd)) == (serial::kModemCts | serial::kModemDcd));
    CHECK((ports[0]->modem_status & (serial::kModemDsr | serial::kModemRi)) == 0u);

    serial::usb_serial_close(ports[0]);
}

void test_pl2303_hx_and_hxn_and_unplug() {
    abi::IoRing ring{};
    g_cfg.clear();
    add_cfg_hdr(g_cfg, 1);
    add_iface(g_cfg, 0, 0, 3, 0xFF, 0, 0);
    add_ep(g_cfg, 0x81, 3, 10, 1);
    add_ep(g_cfg, 0x02, 2, 64);
    add_ep(g_cfg, 0x83, 2, 64);
    finish_cfg(g_cfg);

    // 1. Classic PL2303HX (0x067B:0x2303)
    MockUsbSerial hx;
    hx.bcd_device = 0x0300u;
    g_mock = &hx; g_unplugged = false;
    usr::Vec<serial::UsbSerial*> ports;
    CHECK(serial::probe_usb_serial(ring, make_info(6, 0x067Bu, 0x2303u), ports));
    CHECK(ports.size() == 1u && std::strcmp(ports[0]->ops->name, "pl2303") == 0);
    CHECK(ports[0]->chip_variant == 1u); // kPlHx
    // Uses shared CDC-ACM SET_LINE_CODING (0x20) + SET_CONTROL_LINE_STATE (0x22)
    bool has_hx_init = false, has_cdc_lc = false;
    for (const auto& c : hx.ctrls) {
        if (c.bm == 0x40u && c.req == 0x01u && c.val == 0x0002u && c.idx == 0x44u) has_hx_init = true;
        if (c.bm == 0x21u && c.req == 0x20u && c.data.size() == 7u) has_cdc_lc = true;
    }
    CHECK(has_hx_init && has_cdc_lc);
    serial::usb_serial_close(ports[0]);

    // 2. Newer PL2303GC / HX-N (0x067B:0x23A3) + hot-unplug detection
    MockUsbSerial hxn;
    hxn.reject_pl_classic = true;
    g_mock = &hxn; g_unplugged = false;
    ports.clear();
    CHECK(serial::probe_usb_serial(ring, make_info(7, 0x067Bu, 0x23A3u), ports));
    CHECK(ports.size() == 1u && ports[0]->chip_variant == 2u); // kPlHxn
    bool has_hxn_flush = false;
    for (const auto& c : hxn.ctrls) {
        if (c.bm == 0x40u && c.req == 0x80u && c.val == 0x07u && c.idx == 0x03u) has_hxn_flush = true;
    }
    CHECK(has_hxn_flush);

    // Simulate unplug: usb_serial_poll marks port gone cleanly
    g_unplugged = true;
    serial::usb_serial_poll(ports[0]);
    CHECK(ports[0]->gone);
    CHECK(ports[0]->base.tx(&ports[0]->base, 'x') == serial::Tx::kGone);
    serial::usb_serial_close(ports[0]);
    CHECK(g_open_count == 0u);
}

} // namespace

int main() {
    test_cdc_acm_and_rndis_exclusion();
    test_ftdi_single_and_dual();
    test_cp210x();
    test_ch34x();
    test_pl2303_hx_and_hxn_and_unplug();
    std::printf("usb-serial host tests: %d checks, %d failures\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
