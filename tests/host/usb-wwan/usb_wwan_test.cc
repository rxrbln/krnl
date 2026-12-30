// USB CDC-MBIM and Option HSO (GTM 382 0af0:7601) drivers tested against simulated USB modems
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "drivers/usb-net.h"

namespace {

using Bytes = std::vector<uint8_t>;

int g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("line %d: %s\n", __LINE__, #c))))

void put16(Bytes& b, uint16_t v) { b.push_back(static_cast<uint8_t>(v)); b.push_back(static_cast<uint8_t>(v >> 8)); }
void put32(Bytes& b, uint32_t v) { put16(b, static_cast<uint16_t>(v)); put16(b, static_cast<uint16_t>(v >> 16)); }
void put_utf16(Bytes& b, const std::string& s) { for (unsigned char c : s) put16(b, c); }

constexpr uint8_t kUuidBasicConnect[16] = {
    0xA2, 0x89, 0xCC, 0x33, 0xBC, 0xBB, 0x8B, 0x4F,
    0xB6, 0xB0, 0x13, 0x3E, 0xC2, 0xAA, 0xE6, 0xDF,
};
constexpr uint8_t kUuidInternet[16] = {
    0x7E, 0x5E, 0x2A, 0x7E, 0x4E, 0x6F, 0x72, 0x72,
    0x73, 0x6B, 0x65, 0x6E, 0x7E, 0x5E, 0x2A, 0x7E,
};

struct MockDevice {
    virtual ~MockDevice() = default;
    virtual int32_t control(const usb::SetupPacket& s, void* data, uint16_t len) = 0;
    virtual void poll_pipe(usb::UsbPipe* p) = 0;
};

MockDevice* g_dev = nullptr;
bool g_unplugged = false;
Bytes g_config;
uint32_t g_event = 0;
std::vector<uint8_t> g_claimed_ifaces;

struct Host {
    usb::UsbHcd hcd{};
    usb::UsbDevice dev{};
} *g_host = nullptr;

int32_t hcd_control(usb::UsbHcd*, uint8_t, usb::UsbSpeed, uint16_t, const usb::SetupPacket& s, void* data, uint16_t len) {
    if (g_unplugged || !g_dev) return -1;
    return g_dev->control(s, data, len);
}

bool hcd_pipe_open(usb::UsbHcd*, usb::UsbPipe* p) {
    p->buf_va = reinterpret_cast<uintptr_t>(std::calloc(p->bufs, p->buf_size));
    return p->buf_va != 0;
}
void hcd_pipe_close(usb::UsbHcd*, usb::UsbPipe* p) { std::free(reinterpret_cast<void*>(p->buf_va)); p->buf_va = 0; }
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
    if (g_dev) g_dev->poll_pipe(p);
}

// --- Simulated USB CDC-MBIM 1.0 Modem ---

struct MbimMock : MockDevice {
    uint8_t ctrl_alt = 0, data_alt = 0;
    bool opened = false, closed = false;
    bool radio_on = true, pin_locked = true, attached = false, connected = false;
    bool truncate_next_done = false;
    std::string last_apn, last_user, last_pass;
    uint32_t last_auth = 0;
    std::deque<Bytes> encap_q;
    std::deque<Bytes> intr_q;
    std::deque<Bytes> rx_ntbs;
    std::vector<Bytes> tx_packets;
    uint32_t ntb_in_size = 4096;

    void push_resp(const Bytes& msg) {
        encap_q.push_back(msg);
        intr_q.push_back({0xA1, 0x01, 0, 0, 0, 0, 0, 0}); // RESPONSE_AVAILABLE
    }

    Bytes make_done(uint32_t tid, uint32_t cid, uint32_t status, const Bytes& info) {
        Bytes b;
        put32(b, 0x80000003u);
        put32(b, static_cast<uint32_t>(48 + info.size()));
        put32(b, tid);
        put32(b, 1u);
        put32(b, 0u);
        b.insert(b.end(), kUuidBasicConnect, kUuidBasicConnect + 16);
        put32(b, cid);
        put32(b, status);
        put32(b, static_cast<uint32_t>(info.size()));
        b.insert(b.end(), info.begin(), info.end());
        return b;
    }

    void push_done_fragmented(uint32_t tid, uint32_t cid, uint32_t status, const Bytes& info, size_t split) {
        Bytes f0;
        put32(f0, 0x80000003u);
        put32(f0, static_cast<uint32_t>(48 + split));
        put32(f0, tid);
        put32(f0, 2u);
        put32(f0, 0u);
        f0.insert(f0.end(), kUuidBasicConnect, kUuidBasicConnect + 16);
        put32(f0, cid);
        put32(f0, status);
        put32(f0, static_cast<uint32_t>(info.size()));
        f0.insert(f0.end(), info.begin(), info.begin() + static_cast<ptrdiff_t>(split));
        push_resp(f0);

        Bytes f1;
        put32(f1, 0x80000003u);
        put32(f1, static_cast<uint32_t>(20 + (info.size() - split)));
        put32(f1, tid);
        put32(f1, 2u);
        put32(f1, 1u);
        f1.insert(f1.end(), info.begin() + static_cast<ptrdiff_t>(split), info.end());
        push_resp(f1);
    }

    void push_indicate(uint32_t cid, const Bytes& info) {
        Bytes b;
        put32(b, 0x80000007u);
        put32(b, static_cast<uint32_t>(44 + info.size()));
        put32(b, 0u);
        put32(b, 1u);
        put32(b, 0u);
        b.insert(b.end(), kUuidBasicConnect, kUuidBasicConnect + 16);
        put32(b, cid);
        put32(b, static_cast<uint32_t>(info.size()));
        b.insert(b.end(), info.begin(), info.end());
        push_resp(b);
    }

    static std::string read_utf16(const uint8_t* base, uint32_t total, uint32_t off, uint32_t bytes) {
        std::string out;
        if (!bytes || off > total || bytes > total - off) return out;
        for (uint32_t i = 0; i + 1 < bytes; i += 2) out.push_back(static_cast<char>(abi::rd_le16(base + off + i)));
        return out;
    }

    void handle_command(const uint8_t* msg, uint32_t len) {
        if (len < 12) return;
        const uint32_t type = abi::rd_le32(msg), tid = abi::rd_le32(msg + 8);
        if (type == 1u) { // OPEN
            opened = true;
            Bytes r;
            put32(r, 0x80000001u); put32(r, 16u); put32(r, tid); put32(r, 0u);
            push_resp(r);
            return;
        }
        if (type == 2u) { // CLOSE
            closed = true;
            Bytes r;
            put32(r, 0x80000002u); put32(r, 16u); put32(r, tid); put32(r, 0u);
            push_resp(r);
            return;
        }
        if (type != 3u || len < 48u) return;
        const uint32_t cid = abi::rd_le32(msg + 36);
        const uint32_t ctype = abi::rd_le32(msg + 40);
        const uint32_t ilen = abi::rd_le32(msg + 44);
        const uint8_t* info = msg + 48;

        if (cid == 1u) { // DEVICE_CAPS (test multi-fragment reassembly!)
            Bytes body(64, 0);
            abi::wr_le32(body.data() + 16, 0x20u); // LTE
            const uint32_t imei_off = 64u;
            put_utf16(body, "352099001761481");
            abi::wr_le32(body.data() + 40, imei_off);
            abi::wr_le32(body.data() + 44, 30u);
            const uint32_t hw_off = static_cast<uint32_t>(body.size());
            put_utf16(body, "Quectel-EM12");
            abi::wr_le32(body.data() + 56, hw_off);
            abi::wr_le32(body.data() + 60, 24u);
            push_done_fragmented(tid, cid, 0u, body, 40u);
        } else if (cid == 2u) { // SUBSCRIBER_READY
            Bytes body(20, 0);
            abi::wr_le32(body.data(), pin_locked ? 6u : 1u);
            push_resp(make_done(tid, cid, 0u, body));
        } else if (cid == 3u) { // RADIO_STATE
            if (truncate_next_done) {
                truncate_next_done = false;
                Bytes f0;
                put32(f0, 0x80000003u);
                put32(f0, 52u);
                put32(f0, tid);
                put32(f0, 2u); // TotalFragments = 2 (fragment 1 never arrives)
                put32(f0, 0u); // CurrentFragment = 0
                f0.insert(f0.end(), kUuidBasicConnect, kUuidBasicConnect + 16);
                put32(f0, cid);
                put32(f0, 0u); // kStatusSuccess in fragment 0
                put32(f0, 8u);
                put32(f0, 1u);
                push_resp(f0);
                return;
            }
            if (ctype == 1u && ilen >= 4u) radio_on = abi::rd_le32(info) != 0u;
            Bytes body;
            put32(body, 1u);
            put32(body, radio_on ? 1u : 0u);
            push_resp(make_done(tid, cid, 0u, body));
        } else if (cid == 4u && ctype == 1u && ilen >= 24u) { // PIN enter
            const std::string pin = read_utf16(info, ilen, abi::rd_le32(info + 8), abi::rd_le32(info + 12));
            const bool ok = (pin == "1234");
            if (ok) pin_locked = false;
            Bytes body;
            put32(body, 2u);
            put32(body, pin_locked ? 1u : 0u);
            put32(body, 3u);
            push_resp(make_done(tid, cid, ok ? 0u : 22u, body));
        } else if (cid == 9u) { // REGISTER_STATE
            Bytes body(36, 0);
            abi::wr_le32(body.data() + 4, pin_locked ? 1u : 3u); // Home
            abi::wr_le32(body.data() + 12, 0x20u); // LTE
            const uint32_t op_off = 36u;
            put_utf16(body, "T-Mobile");
            abi::wr_le32(body.data() + 28, op_off);
            abi::wr_le32(body.data() + 32, 16u);
            push_resp(make_done(tid, cid, 0u, body));
        } else if (cid == 10u) { // PACKET_SERVICE
            if (ctype == 1u && ilen >= 4u) attached = (abi::rd_le32(info) == 0u);
            Bytes body(28, 0);
            abi::wr_le32(body.data() + 4, attached ? 2u : 4u);
            abi::wr_le32(body.data() + 8, 0x20u);
            push_resp(make_done(tid, cid, 0u, body));
        } else if (cid == 11u) { // SIGNAL_STATE
            Bytes body(20, 0);
            abi::wr_le32(body.data(), 20u); // -73 dBm
            push_resp(make_done(tid, cid, 0u, body));
        } else if (cid == 12u) { // CONNECT
            if (ctype == 1u && ilen >= 60u) {
                const uint32_t act = abi::rd_le32(info + 4);
                if (act == 1u) {
                    last_apn = read_utf16(info, ilen, abi::rd_le32(info + 8), abi::rd_le32(info + 12));
                    last_user = read_utf16(info, ilen, abi::rd_le32(info + 16), abi::rd_le32(info + 20));
                    last_pass = read_utf16(info, ilen, abi::rd_le32(info + 24), abi::rd_le32(info + 28));
                    last_auth = abi::rd_le32(info + 36);
                    connected = true;
                } else {
                    connected = false;
                }
            }
            Bytes body(36, 0);
            abi::wr_le32(body.data() + 4, connected ? 1u : 3u);
            body.insert(body.end(), 0, 0);
            std::memcpy(body.data() + 16, kUuidInternet, 16);
            push_resp(make_done(tid, cid, 0u, body));
        } else if (cid == 15u) { // IP_CONFIGURATION
            Bytes body(60, 0);
            abi::wr_le32(body.data() + 4, 0x0Fu); // v4 addr+gw+dns+mtu
            abi::wr_le32(body.data() + 8, 0x0Fu); // v6 addr+gw+dns+mtu
            // v4 addr: 10.42.0.7/24
            const uint32_t v4a = static_cast<uint32_t>(body.size());
            put32(body, 24u);
            body.insert(body.end(), {10, 42, 0, 7});
            abi::wr_le32(body.data() + 12, 1u);
            abi::wr_le32(body.data() + 16, v4a);
            // v4 gw: 10.42.0.1
            const uint32_t v4g = static_cast<uint32_t>(body.size());
            body.insert(body.end(), {10, 42, 0, 1});
            abi::wr_le32(body.data() + 28, v4g);
            // v4 dns: 1.1.1.1, 8.8.8.8
            const uint32_t v4d = static_cast<uint32_t>(body.size());
            body.insert(body.end(), {1, 1, 1, 1, 8, 8, 8, 8});
            abi::wr_le32(body.data() + 36, 2u);
            abi::wr_le32(body.data() + 40, v4d);
            abi::wr_le32(body.data() + 52, 1420u);
            // v6 addr: 2001:db8::7/64
            const uint32_t v6a = static_cast<uint32_t>(body.size());
            put32(body, 64u);
            body.insert(body.end(), {0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7});
            abi::wr_le32(body.data() + 20, 1u);
            abi::wr_le32(body.data() + 24, v6a);
            // v6 gw: 2001:db8::1
            const uint32_t v6g = static_cast<uint32_t>(body.size());
            body.insert(body.end(), {0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1});
            abi::wr_le32(body.data() + 32, v6g);
            // v6 dns: 2606:4700:4700::1111
            const uint32_t v6d = static_cast<uint32_t>(body.size());
            body.insert(body.end(), {0x26, 0x06, 0x47, 0x00, 0x47, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0x11, 0x11});
            abi::wr_le32(body.data() + 44, 1u);
            abi::wr_le32(body.data() + 48, v6d);
            abi::wr_le32(body.data() + 56, 1400u);
            push_resp(make_done(tid, cid, 0u, body));
        }
    }

    int32_t control(const usb::SetupPacket& s, void* data, uint16_t len) override {
        const uint16_t val = abi::le16_to_cpu(s.wValue), idx = abi::le16_to_cpu(s.wIndex);
        if (s.bmRequestType == 0x01 && s.bRequest == usb::kReqSetInterface) {
            if (idx == 0) ctrl_alt = static_cast<uint8_t>(val);
            if (idx == 1) data_alt = static_cast<uint8_t>(val);
            return 0;
        }
        if (s.bmRequestType == 0xA1 && s.bRequest == 0x80 && len >= 28) { // GET_NTB_PARAMETERS
            uint8_t p[28]{};
            abi::wr_le16(p + 0, 28u);
            abi::wr_le16(p + 2, 1u);     // NTB16
            abi::wr_le32(p + 4, 4096u);  // in_max
            abi::wr_le16(p + 8, 4u);     // in_divisor
            abi::wr_le16(p + 12, 4u);    // in_ndp_align
            abi::wr_le32(p + 16, 4096u); // out_max
            abi::wr_le16(p + 20, 4u);    // out_divisor
            abi::wr_le16(p + 22, 0u);    // out_remainder
            abi::wr_le16(p + 24, 4u);    // out_ndp_align
            abi::wr_le16(p + 26, 8u);    // max_datagrams
            std::memcpy(data, p, 28);
            return 28;
        }
        if (s.bmRequestType == 0x21 && s.bRequest == 0x86 && len == 4) {
            ntb_in_size = abi::rd_le32(static_cast<const uint8_t*>(data));
            return 4;
        }
        if (s.bmRequestType == 0x21 && s.bRequest == 0x00) { // SEND_ENCAPSULATED_COMMAND
            handle_command(static_cast<const uint8_t*>(data), len);
            return len;
        }
        if (s.bmRequestType == 0xA1 && s.bRequest == 0x01) { // GET_ENCAPSULATED_RESPONSE
            if (encap_q.empty()) return 0;
            const Bytes r = encap_q.front();
            encap_q.pop_front();
            const uint16_t n = static_cast<uint16_t>(r.size() < len ? r.size() : len);
            std::memcpy(data, r.data(), n);
            return n;
        }
        return -1;
    }

    void poll_pipe(usb::UsbPipe* p) override {
        while (p->done != p->tail) {
            usb::UsbXfer& x = p->slot(p->done);
            if (p->is_intr) {
                if (intr_q.empty()) return;
                const Bytes m = intr_q.front();
                intr_q.pop_front();
                std::memcpy(p->data(x.buf), m.data(), m.size());
                x.len = static_cast<uint32_t>(m.size());
                x.state = usb::XferState::kDone;
            } else if (p->is_in) {
                if (rx_ntbs.empty()) return;
                const Bytes b = rx_ntbs.front();
                rx_ntbs.pop_front();
                std::memcpy(p->data(x.buf), b.data(), b.size());
                x.len = static_cast<uint32_t>(b.size());
                x.state = usb::XferState::kDone;
            } else {
                // Parse transmitted NTB16 and extract raw IP packets
                const uint8_t* buf = p->data(x.buf);
                if (x.len >= 12 && abi::rd_le32(buf) == 0x484D434Eu) {
                    const uint32_t ndp_off = abi::rd_le16(buf + 10);
                    if (ndp_off + 16 <= x.len && abi::rd_le32(buf + ndp_off) == 0x00535049u) {
                        const uint32_t ndp_len = abi::rd_le16(buf + ndp_off + 4);
                        for (uint32_t off = 8; off + 4 <= ndp_len; off += 4) {
                            const uint32_t at = abi::rd_le16(buf + ndp_off + off);
                            const uint32_t n = abi::rd_le16(buf + ndp_off + off + 2);
                            if (!at || !n) break;
                            tx_packets.emplace_back(buf + at, buf + at + n);
                        }
                    }
                }
                x.state = usb::XferState::kDone;
            }
            ++p->done;
        }
    }

    void enqueue_rx_ntb(const std::vector<Bytes>& pkts) {
        Bytes ntb(12, 0);
        const uint32_t ndp_at = 12u;
        const uint32_t ndp_len = static_cast<uint32_t>(8u + (pkts.size() + 1u) * 4u);
        ntb.resize(ndp_at + ndp_len, 0);
        abi::wr_le32(ntb.data() + ndp_at, 0x00535049u); // "IPS\0"
        abi::wr_le16(ntb.data() + ndp_at + 4, static_cast<uint16_t>(ndp_len));
        for (size_t i = 0; i < pkts.size(); ++i) {
            const uint32_t at = static_cast<uint32_t>(ntb.size());
            ntb.insert(ntb.end(), pkts[i].begin(), pkts[i].end());
            abi::wr_le16(ntb.data() + ndp_at + 8 + i * 4, static_cast<uint16_t>(at));
            abi::wr_le16(ntb.data() + ndp_at + 10 + i * 4, static_cast<uint16_t>(pkts[i].size()));
        }
        abi::wr_le32(ntb.data() + 0, 0x484D434Eu);
        abi::wr_le16(ntb.data() + 4, 12u);
        abi::wr_le16(ntb.data() + 8, static_cast<uint16_t>(ntb.size()));
        abi::wr_le16(ntb.data() + 10, static_cast<uint16_t>(ndp_at));
        rx_ntbs.push_back(ntb);
    }
};

// --- Simulated Option HSO (GTM 382 0af0:7601) Modem (both muxed & bulk layouts) ---

struct HsoMock : MockDevice {
    bool mux_mode = false;
    uint8_t mux_iface = 2;
    uint8_t mux_at_idx = 0;
    bool radio_on = true, pin_locked = false, connected = false, gps_on = false;
    std::string apn, auth_cmd;
    std::string at_out_q, gps_out_q;
    uint8_t intr_mask = 0;
    std::deque<Bytes> rx_pkts;
    std::vector<Bytes> tx_pkts;
    Bytes cur_tx;
    int zlp_count = 0;

    void handle_at_line(const std::string& cmd) {
        if (cmd == "ATE0") {
            at_out_q += "\r\nOK\r\n";
        } else if (cmd == "AT+CGMM") {
            at_out_q += "\r\nGTM382\r\nOK\r\n";
        } else if (cmd == "AT+CGSN") {
            at_out_q += "\r\n353841030123456\r\nOK\r\n";
        } else if (cmd == "AT+CPIN?") {
            at_out_q += pin_locked ? "\r\n+CPIN: SIM PIN\r\nOK\r\n" : "\r\n+CPIN: READY\r\nOK\r\n";
        } else if (cmd.rfind("AT+CPIN=\"", 0) == 0) {
            if (cmd == "AT+CPIN=\"0000\"") { pin_locked = false; at_out_q += "\r\nOK\r\n"; }
            else at_out_q += "\r\n+CME ERROR: 16\r\n";
        } else if (cmd == "AT+COPS?") {
            at_out_q += "\r\n+COPS: 0,0,\"Vodafone.de\",6\r\nOK\r\n";
        } else if (cmd == "AT+CSQ") {
            at_out_q += "\r\n+CSQ: 18,99\r\nOK\r\n"; // -77 dBm
        } else if (cmd == "AT+CGREG?") {
            at_out_q += "\r\n+CGREG: 0,1\r\nOK\r\n";
        } else if (cmd == "AT+CFUN=1") {
            radio_on = true; at_out_q += "\r\nOK\r\n";
        } else if (cmd == "AT+CFUN=0") {
            radio_on = false; connected = false; at_out_q += "\r\nOK\r\n";
        } else if (cmd.rfind("AT+CGDCONT=", 0) == 0) {
            apn = cmd; at_out_q += "\r\nOK\r\n";
        } else if (cmd.rfind("AT_OPDPP=", 0) == 0) {
            auth_cmd = cmd; at_out_q += "\r\nOK\r\n";
        } else if (cmd == "AT_OWANCALL=1,1,0") {
            connected = true; at_out_q += "\r\nOK\r\n";
        } else if (cmd == "AT_OWANCALL=1,0,0") {
            connected = false; at_out_q += "\r\nOK\r\n";
        } else if (cmd == "AT_OWANCALL?") {
            at_out_q += connected ? "\r\n_OWANCALL: 1, 1\r\nOK\r\n" : "\r\n_OWANCALL: 1, 0\r\nOK\r\n";
        } else if (cmd == "AT_OWANDATA?") {
            at_out_q += "\r\n_OWANDATA: 1, 10.64.12.34, 0.0.0.0, 8.8.8.8, 1.1.1.1, 0.0.0.0, 0.0.0.0, 72000\r\nOK\r\n";
        } else if (cmd == "AT_OGPS=2") {
            gps_on = true;
            at_out_q += "\r\nOK\r\n";
            gps_out_q += "$GPGGA,211500.00,5231.1234,N,01324.5678,E,1,08,0.9,35.0,M,45.0,M,,*6A\r\n";
            if (mux_mode) intr_mask |= (1u << 3);
        } else if (cmd == "AT_OGPS=0") {
            gps_on = false; at_out_q += "\r\nOK\r\n";
        } else if (cmd == "ATI") {
            at_out_q += "\r\nManufacturer: Option N.V.\r\nModel: GTM382\r\nOK\r\n";
        } else {
            at_out_q += "\r\nERROR\r\n";
        }
        if (mux_mode && !at_out_q.empty()) intr_mask |= static_cast<uint8_t>(1u << mux_at_idx);
    }

    int32_t control(const usb::SetupPacket& s, void* data, uint16_t len) override {
        const uint16_t val = abi::le16_to_cpu(s.wValue);
        const uint16_t idx = abi::le16_to_cpu(s.wIndex);
        if (s.bmRequestType == 0xC0 && s.bRequest == 0x86 && len >= 4) { // GET_PORT_SPECS
            uint8_t specs[17]{};
            if (mux_mode) {
                specs[mux_iface] = 0x0Cu; // HSO_INTF_MUX
            } else {
                specs[0] = 0x04u; // APP (AT)
                specs[1] = 0x02u; // GPS NMEA
                specs[2] = 0x03u; // GPS Ctrl
                specs[3] = 0x07u; // Network
            }
            const uint16_t n = len < sizeof(specs) ? len : static_cast<uint16_t>(sizeof(specs));
            std::memcpy(data, specs, n);
            return n;
        }
        if (mux_mode && s.bmRequestType == 0x21 && s.bRequest == 0x00) {
            if (val != 0u || idx != mux_at_idx) return -1;
            std::string cmd(static_cast<const char*>(data), len);
            while (!cmd.empty() && (cmd.back() == '\r' || cmd.back() == '\n')) cmd.pop_back();
            handle_at_line(cmd);
            return len;
        }
        if (mux_mode && s.bmRequestType == 0xA1 && s.bRequest == 0x01) {
            if (val != 0u || (idx != mux_at_idx && idx != 3u)) return -1;
            std::string& src = (idx == 3u) ? gps_out_q : at_out_q;
            if (src.empty()) return 0;
            const size_t n = src.size() < len ? src.size() : len;
            std::memcpy(data, src.data(), n);
            src.erase(0, n);
            if (src.empty()) intr_mask &= static_cast<uint8_t>(~(1u << idx));
            return static_cast<int32_t>(n);
        }
        return -1;
    }

    void poll_pipe(usb::UsbPipe* p) override {
        while (p->done != p->tail) {
            usb::UsbXfer& x = p->slot(p->done);
            if (p->is_intr) {
                if (!intr_mask) return;
                p->data(x.buf)[0] = intr_mask;
                x.len = 1u;
                x.state = usb::XferState::kDone;
            } else if (!mux_mode && p->ep_num == 2u && p->is_in) { // Bulk AT IN
                if (at_out_q.empty()) return;
                const size_t n = at_out_q.size() < x.len ? at_out_q.size() : x.len;
                std::memcpy(p->data(x.buf), at_out_q.data(), n);
                at_out_q.erase(0, n);
                x.len = static_cast<uint32_t>(n);
                x.state = usb::XferState::kDone;
            } else if (!mux_mode && p->ep_num == 2u && !p->is_in) { // Bulk AT OUT
                std::string cmd(reinterpret_cast<const char*>(p->data(x.buf)), x.len);
                while (!cmd.empty() && (cmd.back() == '\r' || cmd.back() == '\n')) cmd.pop_back();
                handle_at_line(cmd);
                x.state = usb::XferState::kDone;
            } else if (!mux_mode && p->ep_num == 3u && p->is_in) { // Bulk GPS IN
                if (gps_out_q.empty()) return;
                const size_t n = gps_out_q.size() < x.len ? gps_out_q.size() : x.len;
                std::memcpy(p->data(x.buf), gps_out_q.data(), n);
                gps_out_q.erase(0, n);
                x.len = static_cast<uint32_t>(n);
                x.state = usb::XferState::kDone;
            } else if (!mux_mode && p->ep_num == 4u && p->is_in) { // Bulk GPS Ctrl IN
                if (at_out_q.empty()) return;
                const size_t n = at_out_q.size() < x.len ? at_out_q.size() : x.len;
                std::memcpy(p->data(x.buf), at_out_q.data(), n);
                at_out_q.erase(0, n);
                x.len = static_cast<uint32_t>(n);
                x.state = usb::XferState::kDone;
            } else if (!mux_mode && p->ep_num == 4u && !p->is_in) { // Bulk GPS Ctrl OUT
                std::string cmd(reinterpret_cast<const char*>(p->data(x.buf)), x.len);
                while (!cmd.empty() && (cmd.back() == '\r' || cmd.back() == '\n')) cmd.pop_back();
                handle_at_line(cmd);
                x.state = usb::XferState::kDone;
            } else if (p->is_in) { // Network Bulk IN
                if (rx_pkts.empty()) return;
                const Bytes b = rx_pkts.front();
                rx_pkts.pop_front();
                std::memcpy(p->data(x.buf), b.data(), b.size());
                x.len = static_cast<uint32_t>(b.size());
                x.state = usb::XferState::kDone;
            } else { // Network Bulk OUT
                if (x.buf == usb::kNoBuf) {
                    ++zlp_count;
                    if (!cur_tx.empty()) { tx_pkts.push_back(cur_tx); cur_tx.clear(); }
                } else {
                    cur_tx.insert(cur_tx.end(), p->data(x.buf), p->data(x.buf) + x.len);
                    if (x.len % p->max_pkt != 0u) {
                        tx_pkts.push_back(cur_tx);
                        cur_tx.clear();
                    }
                }
                x.state = usb::XferState::kDone;
            }
            ++p->done;
        }
    }
};

Bytes make_ipv4_pkt(uint16_t len, uint8_t seed) {
    Bytes b(len, 0);
    b[0] = 0x45;
    abi::wr_be16(b.data() + 2, len);
    for (uint16_t i = 20; i < len; ++i) b[i] = static_cast<uint8_t>(seed + i);
    return b;
}

Bytes make_ipv6_pkt(uint16_t payload_len, uint8_t seed) {
    Bytes b(40u + payload_len, 0);
    b[0] = 0x60;
    abi::wr_be16(b.data() + 4, payload_len);
    for (uint16_t i = 0; i < payload_len; ++i) b[40u + i] = static_cast<uint8_t>(seed + i);
    return b;
}

// Dual-mode NCM (alt 0, complete with CDC Ethernet descriptor) / MBIM (alt 1) configuration descriptor
Bytes mbim_dual_config() {
    Bytes b = {
        9, 2, 0, 0, 2, 1, 0, 0xA0, 50,
        // Iface 0 alt 0: NCM comm with Union + CDC Ethernet Functional Descriptor (0x0F)
        9, 4, 0, 0, 1, 0x02, 0x0D, 0x00, 0,
        5, 0x24, 0x06, 0, 1,
        13, 0x24, 0x0F, 1, 0, 0, 0, 0, 0xEA, 0x05, 0, 0, 0,
        7, 5, 0x83, 3, 16, 0, 4,
        // Iface 0 alt 1: MBIM comm (subclass 0x0E)
        9, 4, 0, 1, 1, 0x02, 0x0E, 0x00, 0,
        5, 0x24, 0x06, 0, 1,
        // MBIM functional descriptor (12 bytes): v1.0, max_ctrl=512, max_seg=1500
        12, 0x24, 0x1B, 0x00, 0x01, 0x00, 0x02, 16, 64, 0xDC, 0x05, 0x00,
        7, 5, 0x83, 3, 16, 0, 4,
        // Iface 1 alt 0: CDC data idle
        9, 4, 1, 0, 0, 0x0A, 0x00, 0x00, 0,
        // Iface 1 alt 1: CDC data NCM (proto 0x01)
        9, 4, 1, 1, 2, 0x0A, 0x00, 0x01, 0,
        7, 5, 0x81, 2, 0x00, 0x02, 0,
        7, 5, 0x02, 2, 0x00, 0x02, 0,
        // Iface 1 alt 2: CDC data MBIM (proto 0x02)
        9, 4, 1, 2, 2, 0x0A, 0x00, 0x02, 0,
        7, 5, 0x85, 2, 0x00, 0x02, 0,
        7, 5, 0x06, 2, 0x00, 0x02, 0,
    };
    abi::wr_le16(b.data() + 2, static_cast<uint16_t>(b.size()));
    return b;
}

Bytes hso_mux_config(uint8_t iface = 2u) {
    Bytes b = {
        9, 2, 0, 0, 1, 1, 0, 0xA0, 50,
        // Vendor 0xFF:0xFF:0xFF with Bulk IN/OUT + Interrupt IN (non-zero iface exercises wIndex == mux_idx)
        9, 4, iface, 0, 3, 0xFF, 0xFF, 0xFF, 0,
        7, 5, 0x81, 2, 0x00, 0x02, 0,
        7, 5, 0x01, 2, 0x00, 0x02, 0,
        7, 5, 0x83, 3, 16, 0, 4,
    };
    abi::wr_le16(b.data() + 2, static_cast<uint16_t>(b.size()));
    return b;
}

Bytes hso_bulk_config() {
    Bytes b = {
        9, 2, 0, 0, 4, 1, 0, 0xA0, 50,
        // Iface 0: APP AT (EP2 IN/OUT)
        9, 4, 0, 0, 2, 0xFF, 0xFF, 0xFF, 0,
        7, 5, 0x82, 2, 0x00, 0x02, 0,
        7, 5, 0x02, 2, 0x00, 0x02, 0,
        // Iface 1: GPS NMEA (EP3 IN/OUT)
        9, 4, 1, 0, 2, 0xFF, 0xFF, 0xFF, 0,
        7, 5, 0x83, 2, 0x00, 0x02, 0,
        7, 5, 0x03, 2, 0x00, 0x02, 0,
        // Iface 2: GPS Control (EP4 IN/OUT)
        9, 4, 2, 0, 2, 0xFF, 0xFF, 0xFF, 0,
        7, 5, 0x84, 2, 0x00, 0x02, 0,
        7, 5, 0x04, 2, 0x00, 0x02, 0,
        // Iface 3: Network raw IP (EP1 IN/OUT)
        9, 4, 3, 0, 2, 0xFF, 0xFF, 0xFF, 0,
        7, 5, 0x81, 2, 0x00, 0x02, 0,
        7, 5, 0x01, 2, 0x00, 0x02, 0,
    };
    abi::wr_le16(b.data() + 2, static_cast<uint16_t>(b.size()));
    return b;
}

} // namespace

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
void free(void* p) { std::free(p); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
bool str_eq(const char* a, const char* b) { return !std::strcmp(a, b); }
} // namespace usr

namespace usb {
UsbHcd* client_open(const abi::UsbDevInfo& info) {
    g_host = new Host;
    g_host->hcd.remote = true;
    g_host->hcd.max_buf = info.max_buf;
    g_host->hcd.max_ctrl = 4096;
    g_host->hcd.control_xfer = hcd_control;
    g_host->hcd.pipe_open = hcd_pipe_open;
    g_host->hcd.pipe_close = hcd_pipe_close;
    g_host->hcd.pipe_queue = hcd_pipe_queue;
    g_host->hcd.pipe_poll = hcd_pipe_poll;
    g_host->hcd.pipe_reset = hcd_pipe_reset;
    g_host->dev.addr = 5;
    g_host->dev.vendor = info.vendor;
    g_host->dev.product = info.product;
    g_host->dev.configs = 1;
    g_host->dev.config_val = 1;
    g_host->dev.speed = static_cast<UsbSpeed>(info.speed);
    return &g_host->hcd;
}
void client_close(UsbHcd* hcd) {
    while (hcd->pipes) usb_pipe_close(hcd, hcd->pipes);
    delete g_host;
    g_host = nullptr;
}
const UsbDevice& client_device(const UsbHcd*) { return g_host->dev; }
bool client_read_config(UsbHcd*, uint8_t, usr::Vec<uint8_t>* out) {
    out->clear();
    for (const uint8_t b : g_config) if (!out->push(b)) return false;
    return true;
}
bool client_configure(UsbHcd*, uint8_t value) { return value == 1; }
bool client_claim(UsbHcd*, uint8_t iface, const char*) {
    g_claimed_ifaces.push_back(iface);
    return true;
}
const uint32_t* client_event() { return &g_event; }
uint32_t client_arm() { return g_event; }
} // namespace usb

namespace {

std::vector<Bytes> drain_rx(net::NicDev* nic) {
    std::vector<Bytes> out;
    const volatile uint8_t* f = nullptr;
    uint32_t len = 0, tok = 0;
    while (nic->rx_pop(nic, &f, &len, &tok)) {
        out.emplace_back(const_cast<const uint8_t*>(f), const_cast<const uint8_t*>(f) + len);
        nic->rx_repost(nic, tok);
    }
    return out;
}

void test_mbim() {
    abi::IoRing ring{};
    usr::ring_init(ring);
    MbimMock dev;
    g_dev = &dev;
    g_unplugged = false;
    g_claimed_ifaces.clear();
    g_config = mbim_dual_config();

    abi::UsbDevInfo info{};
    info.vendor = 0x2C7C; info.product = 0x0512; // Quectel EM12
    info.speed = static_cast<uint8_t>(usb::UsbSpeed::kHigh);
    info.max_buf = 16384; info.configs = 1;

    static const net::UsbNetFraming* const kAll[] = {&net::kUsbMbim};
    net::NicDev* nic = net::probe_usb_net(ring, info, kAll, 1);
    CHECK(nic != nullptr);
    if (!nic) return;
    CHECK(nic->raw_ip && nic->wwan != nullptr && nic->mtu == 1500);
    CHECK(dev.ctrl_alt == 1 && dev.data_alt == 2 && dev.opened);
    CHECK(!nic->link_up(nic));

    net::WwanStatus st{};
    CHECK(nic->wwan->status(nic, &st));
    CHECK(st.state == net::WwanState::kLocked && st.pin_required);
    CHECK(std::string(st.imei) == "352099001761481");
    CHECK(std::string(st.model) == "Quectel-EM12");
    CHECK(st.rssi_dbm == -73);

    // Wrong PIN rejected, right PIN unlocks
    CHECK(nic->wwan->unlock_pin(nic, ring, "9999", 4) == abi::kErrPerm);
    CHECK(nic->wwan->unlock_pin(nic, ring, "1234", 4) == abi::kErrOk);
    CHECK(nic->wwan->status(nic, &st) && st.sim_ready && !st.pin_required);
    CHECK(std::string(st.operator_name) == "T-Mobile");
    CHECK(st.tech && std::string(st.tech) == "LTE");

    // Truncated multi-fragment MBIM_COMMAND_DONE must return an error, not fragment 0's kStatusSuccess
    dev.truncate_next_done = true;
    CHECK(nic->wwan->set_radio(nic, ring, false) == abi::kErrIo);
    CHECK(nic->wwan->status(nic, &st) && st.radio_on);

    // Radio toggle
    CHECK(nic->wwan->set_radio(nic, ring, false) == abi::kErrOk);
    CHECK(nic->wwan->status(nic, &st) && !st.radio_on);

    // Connect (automatically brings radio back up + attaches packet service + fetches IPv4/IPv6)
    CHECK(nic->wwan->connect(nic, ring, "internet.telekom", 16, "t-mobile", 8, "tm", 2, net::WwanAuth::kChap) == abi::kErrOk);
    CHECK(dev.radio_on && dev.attached && dev.connected);
    CHECK(dev.last_apn == "internet.telekom" && dev.last_user == "t-mobile" && dev.last_pass == "tm" && dev.last_auth == 2u);
    CHECK(nic->link_up(nic));
    CHECK(nic->wwan->status(nic, &st) && st.state == net::WwanState::kConnected);
    CHECK(st.ip.has_v4 && st.ip.v4_prefix == 24 && st.ip.v4_addr[0] == 10 && st.ip.v4_addr[3] == 7);
    CHECK(st.ip.has_v4_gw && st.ip.v4_gw[3] == 1 && st.ip.v4_dns_count == 2 && st.ip.v4_mtu == 1420);
    CHECK(st.ip.has_v6 && st.ip.v6_prefix == 64 && st.ip.v6_addr[0] == 0x20 && st.ip.v6_addr[15] == 7);
    CHECK(st.ip.has_v6_gw && st.ip.v6_dns_count == 1 && st.ip.v6_mtu == 1400);

    // Raw IPv4 & IPv6 RX/TX over NTB16 ("IPS\0")
    const Bytes p4 = make_ipv4_pkt(84, 0x11), p6 = make_ipv6_pkt(60, 0x22);
    dev.enqueue_rx_ntb({p4, p6});
    const auto got = drain_rx(nic);
    CHECK(got.size() == 2 && got[0] == p4 && got[1] == p6);

    nic->tx_frame(nic, ring, p4.data(), p4.size());
    nic->tx_frame(nic, ring, p6.data(), p6.size());
    nic->tx_poll(nic);
    CHECK(dev.tx_packets.size() == 2 && dev.tx_packets[0] == p4 && dev.tx_packets[1] == p6);

    // Unsolicited INDICATE_STATUS disconnect
    Bytes disc(36, 0);
    abi::wr_le32(disc.data() + 4, 3u); // Deactivated
    dev.push_indicate(12u, disc);
    CHECK(!nic->link_up(nic));
    CHECK(nic->wwan->status(nic, &st) && !st.ip.has_v4 && !st.ip.has_v6);

    nic->stop(nic, ring);
    CHECK(dev.closed);
    net::nic_free(nic);
    g_dev = nullptr;
}

void test_hso(bool mux, uint8_t mux_at_idx = 0u) {
    abi::IoRing ring{};
    usr::ring_init(ring);
    HsoMock dev;
    dev.mux_mode = mux;
    dev.mux_iface = 2u;
    dev.mux_at_idx = mux_at_idx;
    dev.pin_locked = true;
    g_dev = &dev;
    g_unplugged = false;
    g_claimed_ifaces.clear();
    g_config = mux ? hso_mux_config(dev.mux_iface) : hso_bulk_config();

    abi::UsbDevInfo info{};
    info.vendor = 0x0AF0; info.product = 0x7601; // Option GTM 382
    info.speed = static_cast<uint8_t>(usb::UsbSpeed::kHigh);
    info.max_buf = 16384; info.configs = 1;

    static const net::UsbNetFraming* const kAll[] = {&net::kUsbHso};
    net::NicDev* nic = net::probe_usb_net(ring, info, kAll, 1);
    CHECK(nic != nullptr);
    if (!nic) return;
    CHECK(nic->raw_ip && nic->wwan != nullptr && nic->mtu == 1500);
    CHECK(!nic->link_up(nic));

    net::WwanStatus st{};
    CHECK(nic->wwan->status(nic, &st));
    CHECK(std::string(st.model) == "GTM382");
    CHECK(std::string(st.imei) == "353841030123456");
    CHECK(st.state == net::WwanState::kLocked && st.pin_required);
    CHECK(std::string(st.operator_name) == "Vodafone.de");
    CHECK(st.tech && std::string(st.tech) == "HSPA");
    CHECK(st.rssi_dbm == -77);
    CHECK(st.gps_supported);

    // PIN unlock + injection rejection
    CHECK(nic->wwan->unlock_pin(nic, ring, "12\"34", 5) == abi::kErrInval);
    CHECK(nic->wwan->unlock_pin(nic, ring, "9999", 4) == abi::kErrPerm);
    CHECK(nic->wwan->unlock_pin(nic, ring, "0000", 4) == abi::kErrOk);
    CHECK(nic->wwan->status(nic, &st) && st.sim_ready && !st.pin_required);

    // Connect with APN + PAP credentials
    CHECK(nic->wwan->connect(nic, ring, "web.vodafone.de", 15, "user1", 5, "pass1", 5, net::WwanAuth::kPap) == abi::kErrOk);
    CHECK(dev.apn == "AT+CGDCONT=1,\"IP\",\"web.vodafone.de\"");
    CHECK(dev.auth_cmd == "AT_OPDPP=1,1,\"pass1\",\"user1\"");
    CHECK(nic->link_up(nic));
    CHECK(nic->wwan->status(nic, &st) && st.state == net::WwanState::kConnected);
    CHECK(st.ip.has_v4 && st.ip.v4_prefix == 32 && st.ip.v4_addr[0] == 10 && st.ip.v4_addr[3] == 34);
    CHECK(!st.ip.has_v4_gw && st.ip.v4_dns_count == 2 && st.ip.v4_dns[0][0] == 8 && st.ip.v4_dns[1][0] == 1);

    // GPS enable + NMEA capture
    CHECK(nic->wwan->set_gps(nic, ring, true) == abi::kErrOk);
    (void)nic->wwan->tick(nic, ring, 100);
    CHECK(nic->wwan->status(nic, &st) && st.gps_on && std::string(st.gps_nmea).rfind("$GPGGA,", 0) == 0);

    // Raw AT passthrough
    CHECK(nic->wwan->at_cmd(nic, ring, "ATI", 3) == abi::kErrOk);
    CHECK(nic->wwan->status(nic, &st) && std::string(st.last_at).find("GTM382") != std::string::npos);

    // Raw IPv4 RX (with trailing padding trimmed to IP total length) & TX (including 512-byte ZLP test!)
    Bytes p_rx = make_ipv4_pkt(64, 0x33);
    Bytes padded = p_rx;
    padded.resize(80, 0xAA);
    dev.rx_pkts.push_back(padded);
    const auto got = drain_rx(nic);
    CHECK(got.size() == 1 && got[0] == p_rx);

    const Bytes p_exact512 = make_ipv4_pkt(512, 0x44);
    const Bytes p_short = make_ipv4_pkt(100, 0x55);
    nic->tx_frame(nic, ring, p_exact512.data(), p_exact512.size());
    nic->tx_frame(nic, ring, p_short.data(), p_short.size());
    nic->tx_poll(nic);
    CHECK(dev.zlp_count == 1 && dev.tx_pkts.size() == 2 && dev.tx_pkts[0] == p_exact512 && dev.tx_pkts[1] == p_short);

    // Disconnect + unplug recovery
    CHECK(nic->wwan->disconnect(nic, ring) == abi::kErrOk);
    CHECK(!nic->link_up(nic));
    g_unplugged = true;
    CHECK(drain_rx(nic).empty());
    CHECK(nic->wwan->set_radio(nic, ring, true) == abi::kErrReset);

    nic->stop(nic, ring);
    net::nic_free(nic);
    g_dev = nullptr;
}

void test_descriptor_matching() {
    // Option Zero-CD (MSC only) must NOT match HSO
    usb::UsbDevice opt{};
    opt.vendor = 0x0AF0; opt.product = 0x7601;
    Bytes msc_only = {9, 2, 32, 0, 1, 1, 0, 0xA0, 50,
                      9, 4, 0, 0, 2, 0x08, 0x06, 0x50, 0,
                      7, 5, 0x81, 2, 0, 2, 0,
                      7, 5, 0x01, 2, 0, 2, 0};
    usb::UsbNetFunction f{};
    CHECK(!usb::parse_net(0xFF, opt, msc_only.data(), static_cast<uint16_t>(msc_only.size()), &f));

    // Dual-mode NCM/MBIM config with valid CDC Ethernet descriptor on NCM alt 0 still prefers MBIM alt 1 / data alt 2
    usb::UsbDevice mbim_dev{};
    mbim_dev.vendor = 0x1199; mbim_dev.product = 0x9079;
    const Bytes dcfg = mbim_dual_config();
    CHECK(usb::parse_net(0xFF, mbim_dev, dcfg.data(), static_cast<uint16_t>(dcfg.size()), &f));
    CHECK(f.kind == usb::UsbNetKind::kMbim && f.ctrl_alt == 1 && f.data_alt == 2 && f.ep_in == 5 && f.ep_out == 6);
    // And NCM alt 0 is genuinely valid when NCM is requested explicitly
    f = {};
    CHECK(usb::parse_net(usb::net_kind_bit(usb::UsbNetKind::kNcm), mbim_dev, dcfg.data(), static_cast<uint16_t>(dcfg.size()), &f));
    CHECK(f.kind == usb::UsbNetKind::kNcm && f.ctrl_alt == 0 && f.data_alt == 1 && f.ep_in == 1 && f.ep_out == 2);
}

} // namespace

int main() {
    test_descriptor_matching();
    test_mbim();
    test_hso(true, 0u); // Option GTM 382 muxed interface mode (CONTROL subport, iface 2)
    test_hso(true, 1u); // Option GTM 382 muxed interface mode (APP subport fallback, iface 2)
    test_hso(false);    // Option GTM 382 separate bulk interface mode
    std::printf("%s: %d checks, %d failed\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed != 0;
}
