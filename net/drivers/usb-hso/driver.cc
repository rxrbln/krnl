// Option N.V. Globetrotter HSO 3G/HSPA WWAN modem (e.g. GTM 382 0af0:7601):
// raw-IP bulk data plane + muxed/bulk AT control + GPS NMEA
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"

namespace net {
namespace {

// Option HSO USB requests
constexpr uint8_t kReqSendEncap = 0x00u, kReqGetEncap = 0x01u;
constexpr uint8_t kReqGetPortSpecs = 0x86u;

// Option GET_PORT_SPECS interface types (Linux drivers/net/usb/hso.c)
constexpr uint8_t kSpecGps = 0x02u;
constexpr uint8_t kSpecGpsCtrl = 0x03u;
constexpr uint8_t kSpecApp = 0x04u;
constexpr uint8_t kSpecApp2 = 0x05u;
constexpr uint8_t kSpecControl = 0x06u;
constexpr uint8_t kSpecNetwork = 0x07u;
constexpr uint8_t kSpecMux = 0x0Cu;

// Mux subport indices (wValue in SEND/GET_ENCAPSULATED_*, bit index in Interrupt IN mask)
constexpr uint8_t kMuxControl = 0u;
constexpr uint8_t kMuxApp = 1u;
constexpr uint8_t kMuxGps = 3u;

constexpr uint32_t kPollIntervalMs = 2000u;
constexpr uint32_t kMuxChunk = 64u;
constexpr size_t   kAtBufCap = 1024u;

struct HsoIfaceDesc {
    uint8_t iface = 0, alt = 0;
    uint8_t ep_in = 0, ep_out = 0, ep_intr = 0;
    uint16_t max_in = 0, max_out = 0, max_intr = 0;
    uint8_t intr_interval = 0;
};

struct HsoState {
    bool mux_mode = false;
    uint8_t mux_iface = 0;
    uint8_t mux_at_idx = kMuxControl;
    uint8_t mux_gps_idx = kMuxGps;

    // Separate bulk serial pipes (when not using muxed EP0 control/GPS)
    bool has_at_bulk = false;
    bool has_gps_bulk = false;
    bool has_gps_ctrl_bulk = false;
    usb::UsbPipe at_in{}, at_out{};
    usb::UsbPipe gps_in{};
    usb::UsbPipe gps_ctrl_in{}, gps_ctrl_out{};

    // Buffered AT & GPS line assembly
    char at_rx[kAtBufCap]{};
    size_t at_rx_len = 0;
    char gps_line[160]{};
    size_t gps_line_len = 0;

    bool in_at = false;
    uint32_t next_poll_ms = 0;
    WwanStatus st{};
};

inline UsbNet* as_usb(NicDev* n) { return reinterpret_cast<UsbNet*>(n); }
inline HsoState* state_of(UsbNet* d) { return static_cast<HsoState*>(d->priv); }

void copy_str(char* dst, size_t cap, const char* src, size_t len) {
    if (!cap) return;
    const size_t n = len < cap - 1u ? len : cap - 1u;
    if (n) __builtin_memcpy(dst, src, n);
    dst[n] = '\0';
}

bool safe_at_arg(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        const uint8_t c = static_cast<uint8_t>(s[i]);
        if (c < 0x20u || c >= 0x7Fu || c == '"') return false;
    }
    return true;
}

bool starts_with(const char* s, size_t len, const char* pfx) {
    size_t i = 0;
    while (pfx[i]) {
        if (i >= len || s[i] != pfx[i]) return false;
        ++i;
    }
    return true;
}

const char* skip_ws(const char* p, const char* end) {
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    return p;
}

bool parse_uint(const char*& p, const char* end, uint32_t* out) {
    p = skip_ws(p, end);
    if (p >= end || *p < '0' || *p > '9') return false;
    uint32_t v = 0;
    while (p < end && *p >= '0' && *p <= '9') {
        if (v > 429496729u) return false;
        v = v * 10u + static_cast<uint32_t>(*p++ - '0');
    }
    *out = v;
    return true;
}

bool parse_ipv4(const char*& p, const char* end, uint8_t out[4]) {
    p = skip_ws(p, end);
    for (int i = 0; i < 4; ++i) {
        uint32_t oct = 0;
        if (!parse_uint(p, end, &oct) || oct > 255u) return false;
        out[i] = static_cast<uint8_t>(oct);
        if (i < 3) {
            if (p >= end || *p != '.') return false;
            ++p;
        }
    }
    return true;
}

bool ipv4_nonzero(const uint8_t ip[4]) { return (ip[0] | ip[1] | ip[2] | ip[3]) != 0u; }

const char* act_name(uint32_t act) {
    switch (act) {
    case 0u: return "GSM";
    case 2u: return "UMTS";
    case 3u: return "EDGE";
    case 4u: return "HSDPA";
    case 5u: return "HSUPA";
    case 6u: return "HSPA";
    case 7u: return "LTE";
    default: return nullptr;
    }
}

void open_bulk_pipe(UsbNet* d, usb::UsbPipe* p, uint8_t ep, bool is_in, uint16_t max_pkt) {
    *p = usb::UsbPipe{};
    usb::usb_pipe_endpoint(p, usb::client_device(d->hcd), ep, is_in, max_pkt);
    p->slots = 4u;
    p->bufs = 4u;
    p->buf_size = 512u;
    if (!usb::usb_pipe_open(d->hcd, p)) {
        *p = usb::UsbPipe{};
        return;
    }
    if (is_in) {
        for (uint32_t i = 0; i < p->bufs; ++i) (void)usb::usb_pipe_submit(d->hcd, p, i, p->buf_size);
    }
}

void push_gps_bytes(HsoState* h, const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        const char c = static_cast<char>(data[i]);
        if (c == '\r' || c == '\n') {
            if (h->gps_line_len >= 6u && h->gps_line[0] == '$') {
                copy_str(h->st.gps_nmea, sizeof(h->st.gps_nmea), h->gps_line, h->gps_line_len);
            }
            h->gps_line_len = 0u;
        } else if (h->gps_line_len + 1u < sizeof(h->gps_line) && c >= 0x20 && c < 0x7F) {
            h->gps_line[h->gps_line_len++] = c;
        }
    }
}

void push_at_bytes(HsoState* h, const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (h->at_rx_len + 1u < kAtBufCap) h->at_rx[h->at_rx_len++] = static_cast<char>(data[i]);
    }
    h->at_rx[h->at_rx_len] = '\0';
}

void drain_bulk_pipe(UsbNet* d, usb::UsbPipe* p, bool is_gps) {
    HsoState* h = state_of(d);
    if (!h || !p->slots || d->gone) return;
    usb::UsbXfer x{};
    while (usb::usb_pipe_next(d->hcd, p, &x)) {
        if (x.state == usb::XferState::kDone) {
            if (x.len) {
                if (is_gps) push_gps_bytes(h, p->data(x.buf), x.len);
                else push_at_bytes(h, p->data(x.buf), x.len);
            }
            (void)usb::usb_pipe_submit(d->hcd, p, x.buf, p->buf_size);
        } else {
            if (!usb::usb_pipe_recover(d->hcd, p)) {
                d->gone = true;
                return;
            }
            for (uint32_t i = 0; i < p->bufs; ++i) (void)usb::usb_pipe_submit(d->hcd, p, i, p->buf_size);
            return;
        }
    }
}

void drain_mux_subport(UsbNet* d, uint8_t mux_idx, bool is_gps) {
    HsoState* h = state_of(d);
    if (!h || d->gone) return;
    uint8_t buf[kMuxChunk]{};
    for (uint32_t i = 0; i < 8u; ++i) {
        const int32_t n = usb_net_request(d, 0xA1u, kReqGetEncap, mux_idx, h->mux_iface, buf, sizeof(buf));
        if (n <= 0) break;
        if (is_gps) push_gps_bytes(h, buf, static_cast<size_t>(n));
        else push_at_bytes(h, buf, static_cast<size_t>(n));
        if (static_cast<uint32_t>(n) < sizeof(buf)) break;
    }
}

void parse_owancall_line(UsbNet* d, HsoState* h, const char* line, size_t len) {
    const char* p = line;
    const char* end = line + len;
    while (p < end && *p != ':') ++p;
    if (p >= end) return;
    ++p;
    uint32_t cid = 0, st = 0;
    if (!parse_uint(p, end, &cid)) return;
    p = skip_ws(p, end);
    if (p >= end || *p != ',') return;
    ++p;
    if (!parse_uint(p, end, &st)) return;
    if (cid != 1u) return;
    if (st == 1u) {
        h->st.state = WwanState::kConnected;
        h->st.error = nullptr;
        d->link = true;
    } else if (st == 2u) {
        h->st.state = WwanState::kConnecting;
    } else {
        d->link = false;
        if (st == 3u) {
            h->st.state = WwanState::kError;
            h->st.error = "call failed";
        } else if (h->st.state == WwanState::kConnected || h->st.state == WwanState::kConnecting) {
            h->st.state = h->st.sim_ready ? WwanState::kRegistered : WwanState::kIdle;
        }
        if (h->st.ip.has_v4 || h->st.ip.has_v6) {
            const uint32_t gen = h->st.ip.generation + 1u;
            h->st.ip = WwanIpConfig{};
            h->st.ip.generation = gen;
        }
    }
}

void parse_owandata_line(HsoState* h, const char* line, size_t len) {
    // _OWANDATA: 1, <ip>, <gw>, <dns1>, <dns2>, <nbns1>, <nbns2>, <speed>
    const char* p = line;
    const char* end = line + len;
    while (p < end && *p != ':') ++p;
    if (p >= end) return;
    ++p;
    uint32_t cid = 0;
    if (!parse_uint(p, end, &cid) || cid != 1u) return;
    auto comma = [&] {
        p = skip_ws(p, end);
        if (p >= end || *p != ',') return false;
        ++p;
        return true;
    };
    uint8_t ip[4]{}, gw[4]{}, dns1[4]{}, dns2[4]{};
    if (!comma() || !parse_ipv4(p, end, ip) || !ipv4_nonzero(ip)) return;
    WwanIpConfig cfg{};
    cfg.generation = h->st.ip.generation + 1u;
    cfg.has_v4 = true;
    cfg.v4_prefix = 32u;
    __builtin_memcpy(cfg.v4_addr, ip, 4);
    if (comma() && parse_ipv4(p, end, gw) && ipv4_nonzero(gw)) {
        cfg.has_v4_gw = true;
        __builtin_memcpy(cfg.v4_gw, gw, 4);
    }
    if (comma() && parse_ipv4(p, end, dns1) && ipv4_nonzero(dns1)) {
        __builtin_memcpy(cfg.v4_dns[cfg.v4_dns_count++], dns1, 4);
    }
    if (comma() && parse_ipv4(p, end, dns2) && ipv4_nonzero(dns2)) {
        __builtin_memcpy(cfg.v4_dns[cfg.v4_dns_count++], dns2, 4);
    }
    h->st.ip = cfg;
}

void parse_unsolicited_line(UsbNet* d, HsoState* h, const char* line, size_t len) {
    if (starts_with(line, len, "_OWANCALL:")) {
        parse_owancall_line(d, h, line, len);
    } else if (starts_with(line, len, "_OWANDATA:")) {
        parse_owandata_line(h, line, len);
    } else if (starts_with(line, len, "+CPIN:")) {
        const char* p = skip_ws(line + 6, line + len);
        const size_t rem = static_cast<size_t>((line + len) - p);
        if (starts_with(p, rem, "READY")) {
            h->st.sim_ready = true;
            h->st.pin_required = false;
            if (h->st.state == WwanState::kLocked) h->st.state = WwanState::kIdle;
            h->st.error = nullptr;
        } else if (starts_with(p, rem, "SIM PIN")) {
            h->st.sim_ready = false;
            h->st.pin_required = true;
            h->st.state = WwanState::kLocked;
            h->st.error = "pin required";
        }
    } else if (starts_with(line, len, "+CSQ:")) {
        const char* p = line + 5;
        uint32_t rssi = 99u;
        if (parse_uint(p, line + len, &rssi) && rssi <= 31u)
            h->st.rssi_dbm = static_cast<int16_t>(-113 + static_cast<int32_t>(rssi) * 2);
        else h->st.rssi_dbm = 0;
    } else if (starts_with(line, len, "+COPS:")) {
        // +COPS: <mode>,<format>,"<oper>"[,<act>]
        const char* q1 = nullptr;
        const char* q2 = nullptr;
        for (const char* c = line + 6; c < line + len; ++c) {
            if (*c == '"') {
                if (!q1) q1 = c + 1;
                else { q2 = c; break; }
            }
        }
        if (q1 && q2 && q2 > q1) copy_str(h->st.operator_name, sizeof(h->st.operator_name), q1, static_cast<size_t>(q2 - q1));
        if (q2 && q2 + 1 < line + len) {
            const char* p = q2 + 1;
            p = skip_ws(p, line + len);
            if (p < line + len && *p == ',') {
                ++p;
                uint32_t act = 0;
                if (parse_uint(p, line + len, &act)) {
                    if (const char* t = act_name(act)) h->st.tech = t;
                }
            }
        }
    } else if (starts_with(line, len, "+CGREG:") || starts_with(line, len, "+CREG:")) {
        const char* p = line;
        while (p < line + len && *p != ':') ++p;
        if (p < line + len) ++p;
        uint32_t n = 0, stat = 0;
        if (parse_uint(p, line + len, &n)) {
            p = skip_ws(p, line + len);
            if (p < line + len && *p == ',') {
                ++p;
                if (parse_uint(p, line + len, &stat) && !h->st.pin_required &&
                    h->st.state != WwanState::kLocked && h->st.state != WwanState::kConnected && h->st.state != WwanState::kConnecting) {
                    if (stat == 1u || stat == 5u) {
                        h->st.state = WwanState::kRegistered;
                        h->st.error = nullptr;
                    } else if (stat == 2u) {
                        h->st.state = WwanState::kSearching;
                    } else if (stat == 3u) {
                        h->st.state = WwanState::kError;
                        h->st.error = "registration denied";
                    }
                }
            }
        }
    }
}

void process_at_buffer(UsbNet* d, HsoState* h, char* out, size_t out_cap, size_t* out_len, int* done_rc) {
    size_t start = 0;
    for (size_t i = 0; i < h->at_rx_len; ++i) {
        if (h->at_rx[i] != '\r' && h->at_rx[i] != '\n') continue;
        if (i > start) {
            const char* line = h->at_rx + start;
            const size_t l = i - start;
            parse_unsolicited_line(d, h, line, l);
            if (done_rc && *done_rc == 0) {
                if (l == 2u && line[0] == 'O' && line[1] == 'K') {
                    *done_rc = 1;
                } else if ((l == 5u && starts_with(line, l, "ERROR")) || starts_with(line, l, "+CME ERROR") ||
                           starts_with(line, l, "+CMS ERROR")) {
                    *done_rc = -1;
                } else if (out && out_len && *out_len + 1u < out_cap) {
                    if (*out_len && *out_len + 2u < out_cap) out[(*out_len)++] = ';', out[(*out_len)++] = ' ';
                    const size_t avail = out_cap - 1u - *out_len;
                    const size_t take = l < avail ? l : avail;
                    __builtin_memcpy(out + *out_len, line, take);
                    *out_len += take;
                    out[*out_len] = '\0';
                }
            }
        }
        start = i + 1u;
    }
    if (start > 0u) {
        const size_t rem = h->at_rx_len - start;
        if (rem) __builtin_memmove(h->at_rx, h->at_rx + start, rem);
        h->at_rx_len = rem;
        h->at_rx[rem] = '\0';
    }
}

bool send_at_raw(UsbNet* d, HsoState* h, bool use_gps_ctrl, const char* cmd, size_t len) {
    char wire[160]{};
    if (!len || len + 1u >= sizeof(wire)) return false;
    __builtin_memcpy(wire, cmd, len);
    wire[len++] = '\r';

    if (use_gps_ctrl && h->has_gps_ctrl_bulk && h->gps_ctrl_out.slots) {
        __builtin_memcpy(h->gps_ctrl_out.data(0), wire, len);
        if (!usb::usb_pipe_submit(d->hcd, &h->gps_ctrl_out, 0u, static_cast<uint32_t>(len))) return false;
        usb::UsbXfer x{};
        for (uint32_t t = 0; t < 50u && !d->gone; ++t) {
            if (usb::usb_pipe_next(d->hcd, &h->gps_ctrl_out, &x)) return x.state == usb::XferState::kDone;
            usb::usb_sleep_ms(*d->ring, 2u);
        }
        return false;
    }

    if (h->mux_mode) {
        for (size_t off = 0; off < len; off += kMuxChunk) {
            const size_t chunk = len - off < kMuxChunk ? len - off : kMuxChunk;
            if (usb_net_request(d, 0x21u, kReqSendEncap, h->mux_at_idx, h->mux_iface,
                                wire + off, static_cast<uint16_t>(chunk)) < 0) return false;
        }
        return true;
    }

    if (h->has_at_bulk && h->at_out.slots) {
        __builtin_memcpy(h->at_out.data(0), wire, len);
        if (!usb::usb_pipe_submit(d->hcd, &h->at_out, 0u, static_cast<uint32_t>(len))) return false;
        usb::UsbXfer x{};
        for (uint32_t t = 0; t < 50u && !d->gone; ++t) {
            if (usb::usb_pipe_next(d->hcd, &h->at_out, &x)) return x.state == usb::XferState::kDone;
            usb::usb_sleep_ms(*d->ring, 2u);
        }
        return false;
    }
    return false;
}

// Runs one AT command and waits for OK/ERROR. Returns true on OK.
bool run_at(UsbNet* d, const char* cmd, char* out = nullptr, size_t out_cap = 0u, uint32_t tries = 80u, bool use_gps_ctrl = false) {
    HsoState* h = state_of(d);
    if (!h || d->gone) return false;
    size_t len = 0;
    while (cmd[len]) ++len;
    if (out && out_cap) out[0] = '\0';
    size_t out_len = 0;

    // Drain any buffered unsolicited lines first.
    if (h->mux_mode) usb_net_poll_notify(d);
    else drain_bulk_pipe(d, &h->at_in, false);
    process_at_buffer(d, h, nullptr, 0u, nullptr, nullptr);

    h->in_at = true;
    int done_rc = 0;
    const bool sent = send_at_raw(d, h, use_gps_ctrl, cmd, len);
    for (uint32_t t = 0; sent && !d->gone && !done_rc && t < tries; ++t) {
        if (use_gps_ctrl && h->has_gps_ctrl_bulk) {
            drain_bulk_pipe(d, &h->gps_ctrl_in, false);
        } else if (h->mux_mode) {
            usb_net_poll_notify(d);
            drain_mux_subport(d, h->mux_at_idx, false);
        } else {
            drain_bulk_pipe(d, &h->at_in, false);
        }
        process_at_buffer(d, h, out, out_cap, &out_len, &done_rc);
        if (!done_rc) usb::usb_sleep_ms(*d->ring, t < 20u ? 2u : 25u);
    }
    h->in_at = false;
    return done_rc > 0;
}

// --- WwanOps implementation ---

int32_t hso_wwan_set_radio(NicDev* n, abi::IoRing&, bool on) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return abi::kErrReset;
    if (!run_at(d, on ? "AT+CFUN=1" : "AT+CFUN=0")) return abi::kErrIo;
    h->st.radio_on = on;
    if (!on) {
        d->link = false;
        h->st.state = WwanState::kIdle;
    }
    return abi::kErrOk;
}

int32_t hso_wwan_unlock_pin(NicDev* n, abi::IoRing&, const char* pin, size_t pin_len) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return abi::kErrReset;
    if (!pin || !pin_len || pin_len > 16u || !safe_at_arg(pin, pin_len)) return abi::kErrInval;
    char cmd[48]{};
    size_t p = usr::append_str(cmd, 0, "AT+CPIN=\"");
    __builtin_memcpy(cmd + p, pin, pin_len);
    p += pin_len;
    cmd[p++] = '"';
    cmd[p] = '\0';
    if (!run_at(d, cmd)) {
        h->st.error = "pin rejected";
        return abi::kErrPerm;
    }
    (void)run_at(d, "AT+CPIN?");
    (void)run_at(d, "AT+CGREG?");
    return abi::kErrOk;
}

int32_t hso_wwan_connect(NicDev* n, abi::IoRing& ring, const char* apn, size_t apn_len,
                         const char* user, size_t user_len, const char* pass, size_t pass_len, WwanAuth auth) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return abi::kErrReset;
    if (!apn || !apn_len || apn_len >= sizeof(h->st.apn) || user_len > 48u || pass_len > 48u) return abi::kErrInval;
    if (!safe_at_arg(apn, apn_len) || (user_len && !safe_at_arg(user, user_len)) || (pass_len && !safe_at_arg(pass, pass_len)))
        return abi::kErrInval;

    copy_str(h->st.apn, sizeof(h->st.apn), apn, apn_len);
    h->st.error = nullptr;
    if (!h->st.radio_on) (void)hso_wwan_set_radio(n, ring, true);

    char cmd[160]{};
    size_t p = usr::append_str(cmd, 0, "AT+CGDCONT=1,\"IP\",\"");
    __builtin_memcpy(cmd + p, apn, apn_len);
    p += apn_len;
    cmd[p++] = '"';
    cmd[p] = '\0';
    if (!run_at(d, cmd)) {
        h->st.state = WwanState::kError;
        h->st.error = "cgdcont failed";
        return abi::kErrIo;
    }

    if (user_len || pass_len) {
        const uint32_t proto = auth == WwanAuth::kChap ? 2u : 1u;
        p = usr::append_str(cmd, 0, "AT_OPDPP=1,");
        p = usr::append_uint(cmd, p, proto);
        p = usr::append_str(cmd, p, ",\"");
        if (pass_len) { __builtin_memcpy(cmd + p, pass, pass_len); p += pass_len; }
        p = usr::append_str(cmd, p, "\",\"");
        if (user_len) { __builtin_memcpy(cmd + p, user, user_len); p += user_len; }
        cmd[p++] = '"';
        cmd[p] = '\0';
        (void)run_at(d, cmd);
    }

    h->st.state = WwanState::kConnecting;
    if (!run_at(d, "AT_OWANCALL=1,1,0")) {
        h->st.state = WwanState::kError;
        h->st.error = "owancall failed";
        return abi::kErrIo;
    }

    // Poll AT_OWANCALL? until call connects (1) or fails (3).
    for (uint32_t i = 0; i < 20u && !d->gone; ++i) {
        (void)run_at(d, "AT_OWANCALL?");
        if (d->link || h->st.state == WwanState::kError) break;
        usb::usb_sleep_ms(*d->ring, 100u);
    }
    if (!d->link) {
        if (h->st.state != WwanState::kError) {
            h->st.state = WwanState::kError;
            h->st.error = "connect timeout";
        }
        return abi::kErrIo;
    }

    (void)run_at(d, "AT_OWANDATA?");
    (void)run_at(d, "AT+CSQ");
    (void)run_at(d, "AT+COPS?");
    return abi::kErrOk;
}

int32_t hso_wwan_disconnect(NicDev* n, abi::IoRing&) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return abi::kErrReset;
    const bool ok = run_at(d, "AT_OWANCALL=1,0,0");
    d->link = false;
    h->st.state = h->st.sim_ready ? WwanState::kRegistered : WwanState::kIdle;
    if (h->st.ip.has_v4 || h->st.ip.has_v6) {
        const uint32_t gen = h->st.ip.generation + 1u;
        h->st.ip = WwanIpConfig{};
        h->st.ip.generation = gen;
    }
    return ok ? abi::kErrOk : abi::kErrIo;
}

int32_t hso_wwan_set_gps(NicDev* n, abi::IoRing&, bool on) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return abi::kErrReset;
    if (!h->st.gps_supported) return abi::kErrNotImpl;
    const bool use_ctrl = h->has_gps_ctrl_bulk;
    if (!run_at(d, on ? "AT_OGPS=2" : "AT_OGPS=0", nullptr, 0u, 80u, use_ctrl)) return abi::kErrIo;
    h->st.gps_on = on;
    if (!on) h->st.gps_nmea[0] = '\0';
    return abi::kErrOk;
}

int32_t hso_wwan_at_cmd(NicDev* n, abi::IoRing&, const char* cmd, size_t cmd_len) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return abi::kErrReset;
    if (!cmd || !cmd_len || cmd_len >= 120u) return abi::kErrInval;
    for (size_t i = 0; i < cmd_len; ++i) {
        const uint8_t c = static_cast<uint8_t>(cmd[i]);
        if (c < 0x20u || c >= 0x7Fu) return abi::kErrInval;
    }
    char buf[128]{};
    __builtin_memcpy(buf, cmd, cmd_len);
    buf[cmd_len] = '\0';
    const bool ok = run_at(d, buf, h->st.last_at, sizeof(h->st.last_at));
    if (!h->st.last_at[0]) copy_str(h->st.last_at, sizeof(h->st.last_at), ok ? "OK" : "ERROR", ok ? 2u : 5u);
    return ok ? abi::kErrOk : abi::kErrIo;
}

bool hso_wwan_status(NicDev* n, WwanStatus* out) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || !out) return false;
    *out = h->st;
    return true;
}

uint32_t hso_wwan_tick(NicDev* n, abi::IoRing&, uint32_t now_ms) {
    UsbNet* d = as_usb(n);
    HsoState* h = state_of(d);
    if (!h || d->gone) return 0u;
    if (h->mux_mode) {
        usb_net_poll_notify(d);
        if (h->st.gps_on) drain_mux_subport(d, h->mux_gps_idx, true);
    } else {
        if (h->has_at_bulk) drain_bulk_pipe(d, &h->at_in, false);
        if (h->has_gps_bulk) drain_bulk_pipe(d, &h->gps_in, true);
    }
    process_at_buffer(d, h, nullptr, 0u, nullptr, nullptr);
    if (static_cast<int32_t>(now_ms - h->next_poll_ms) >= 0) {
        h->next_poll_ms = now_ms + kPollIntervalMs;
        if (h->st.gps_on && h->mux_mode) drain_mux_subport(d, h->mux_gps_idx, true);
    }
    return kPollIntervalMs;
}

constexpr WwanOps kHsoWwanOps = {
    .connect = hso_wwan_connect,
    .disconnect = hso_wwan_disconnect,
    .unlock_pin = hso_wwan_unlock_pin,
    .set_radio = hso_wwan_set_radio,
    .set_gps = hso_wwan_set_gps,
    .at_cmd = hso_wwan_at_cmd,
    .status = hso_wwan_status,
    .tick = hso_wwan_tick,
};

void hso_free_priv(UsbNet* d) {
    if (auto* h = state_of(d)) {
        if (d->hcd) {
            if (h->at_in.slots) usb::usb_pipe_close(d->hcd, &h->at_in);
            if (h->at_out.slots) usb::usb_pipe_close(d->hcd, &h->at_out);
            if (h->gps_in.slots) usb::usb_pipe_close(d->hcd, &h->gps_in);
            if (h->gps_ctrl_in.slots) usb::usb_pipe_close(d->hcd, &h->gps_ctrl_in);
            if (h->gps_ctrl_out.slots) usb::usb_pipe_close(d->hcd, &h->gps_ctrl_out);
        }
        h->~HsoState();
        usr::free(h);
    }
}

void collect_vendor_ifaces(UsbNet* d, usr::Vec<HsoIfaceDesc>* out) {
    usr::Vec<uint8_t> cfg;
    const usb::UsbDevice& dev = usb::client_device(d->hcd);
    for (uint8_t i = 0; i < dev.configs; ++i) {
        if (!usb::client_read_config(d->hcd, i, &cfg) || cfg.size() < 9u) continue;
        if (dev.config_val && cfg[5] != dev.config_val) continue;
        HsoIfaceDesc cur{};
        bool in_v = false;
        auto push_cur = [&] {
            if (in_v && cur.ep_in && cur.ep_out) (void)out->push(cur);
        };
        const uint16_t len = static_cast<uint16_t>(cfg.size());
        for (uint32_t off = 0; off + 2u <= len && cfg[off] >= 2u && off + cfg[off] <= len; off += cfg[off]) {
            const uint8_t* p = cfg.data() + off;
            if (p[1] == usb::kDescInterface && p[0] >= 9u) {
                push_cur();
                cur = HsoIfaceDesc{};
                in_v = p[5] == 0xFFu && p[6] == 0xFFu && p[7] == 0xFFu;
                cur.iface = p[2];
                cur.alt = p[3];
            } else if (in_v && p[1] == usb::kDescEndpoint && p[0] >= 7u) {
                const uint8_t ep = p[2] & 0x0Fu;
                const bool is_in = (p[2] & 0x80u) != 0u;
                const uint8_t xtype = p[3] & 3u;
                const uint16_t mp = abi::rd_le16(p + 4) & 0x7FFu;
                if (xtype == 2u) {
                    if (is_in) cur.ep_in = ep, cur.max_in = mp;
                    else cur.ep_out = ep, cur.max_out = mp;
                } else if (xtype == 3u && is_in) {
                    cur.ep_intr = ep, cur.max_intr = mp, cur.intr_interval = p[6];
                }
            }
        }
        push_cur();
        return;
    }
}

// --- UsbNetFraming callbacks ---

bool hso_setup(UsbNet* d) {
    auto* h = static_cast<HsoState*>(usr::malloc(sizeof(HsoState)));
    if (!h) return false;
    new (h) HsoState{};
    d->priv = h;
    d->priv_free = hso_free_priv;

    d->max_frame = 1500u;
    d->rx_size = 2048u;
    d->tx_size = 2048u;
    d->tx_max_frames = 1u;

    usr::Vec<HsoIfaceDesc> ifaces;
    collect_vendor_ifaces(d, &ifaces);

    uint8_t specs[17]{};
    const int32_t spec_len = usb_net_request(d, 0xC0u, kReqGetPortSpecs, 0u, 0u, specs, sizeof(specs));
    const bool have_specs = spec_len >= 1;

    const HsoIfaceDesc* net_if = nullptr;
    const HsoIfaceDesc* mux_if = nullptr;
    const HsoIfaceDesc* at_if = nullptr;
    const HsoIfaceDesc* gps_if = nullptr;
    const HsoIfaceDesc* gps_ctrl_if = nullptr;

    if (have_specs) {
        for (const HsoIfaceDesc& it : ifaces) {
            if (it.iface >= static_cast<uint32_t>(spec_len)) continue;
            switch (specs[it.iface]) {
            case kSpecNetwork:  net_if = &it; break;
            case kSpecMux:      mux_if = &it; break;
            case kSpecControl:  at_if = &it; break;
            case kSpecApp:      if (!at_if) at_if = &it; break;
            case kSpecApp2:     if (!at_if) at_if = &it; break;
            case kSpecGps:      gps_if = &it; break;
            case kSpecGpsCtrl:  gps_ctrl_if = &it; break;
            default: break;
            }
        }
    }

    auto claim_extra = [&](uint8_t iface) {
        return iface == d->fn.ctrl_iface || iface == d->fn.data_iface || usb::client_claim(d->hcd, iface, "net-srv");
    };

    if (net_if) {
        if (!claim_extra(net_if->iface)) return false;
        d->fn.data_iface = net_if->iface;
        d->fn.data_alt = net_if->alt;
        d->fn.ep_in = net_if->ep_in;
        d->fn.ep_out = net_if->ep_out;
        d->fn.max_pkt_in = net_if->max_in;
        d->fn.max_pkt_out = net_if->max_out;
        d->fn.ep_notify = 0u;
        d->fn.max_pkt_notify = 0u;
        if (at_if && claim_extra(at_if->iface)) {
            open_bulk_pipe(d, &h->at_in, at_if->ep_in, true, at_if->max_in);
            open_bulk_pipe(d, &h->at_out, at_if->ep_out, false, at_if->max_out);
            h->has_at_bulk = h->at_in.slots != 0u && h->at_out.slots != 0u;
        }
        if (gps_if && claim_extra(gps_if->iface)) {
            open_bulk_pipe(d, &h->gps_in, gps_if->ep_in, true, gps_if->max_in);
            h->has_gps_bulk = h->gps_in.slots != 0u;
            h->st.gps_supported = h->has_gps_bulk;
        }
        if (gps_ctrl_if && claim_extra(gps_ctrl_if->iface)) {
            open_bulk_pipe(d, &h->gps_ctrl_in, gps_ctrl_if->ep_in, true, gps_ctrl_if->max_in);
            open_bulk_pipe(d, &h->gps_ctrl_out, gps_ctrl_if->ep_out, false, gps_ctrl_if->max_out);
            h->has_gps_ctrl_bulk = h->gps_ctrl_in.slots != 0u && h->gps_ctrl_out.slots != 0u;
        }
    } else if (mux_if || d->fn.ep_notify != 0u) {
        if (mux_if) {
            if (!claim_extra(mux_if->iface)) return false;
            d->fn.ctrl_iface = d->fn.data_iface = mux_if->iface;
            d->fn.ctrl_alt = d->fn.data_alt = mux_if->alt;
            d->fn.ep_in = mux_if->ep_in;
            d->fn.ep_out = mux_if->ep_out;
            d->fn.max_pkt_in = mux_if->max_in;
            d->fn.max_pkt_out = mux_if->max_out;
            d->fn.ep_notify = mux_if->ep_intr;
            d->fn.max_pkt_notify = mux_if->max_intr;
            d->fn.notify_interval = mux_if->intr_interval;
        }
        h->mux_mode = true;
        h->mux_iface = d->fn.ctrl_iface;
        h->mux_at_idx = kMuxControl;
        h->mux_gps_idx = kMuxGps;
        h->st.gps_supported = true;
    } else {
        // Fallback without GET_PORT_SPECS or Interrupt IN: use another vendor Bulk IN/OUT interface as AT port.
        for (const HsoIfaceDesc& it : ifaces) {
            if (it.iface == d->fn.data_iface) continue;
            if (claim_extra(it.iface)) {
                open_bulk_pipe(d, &h->at_in, it.ep_in, true, it.max_in);
                open_bulk_pipe(d, &h->at_out, it.ep_out, false, it.max_out);
                h->has_at_bulk = h->at_in.slots != 0u && h->at_out.slots != 0u;
                if (h->has_at_bulk) break;
            }
        }
    }

    if (!h->mux_mode && !h->has_at_bulk) return false;
    d->link = false;
    d->base.wwan = &kHsoWwanOps;
    return true;
}

bool hso_start(UsbNet* d) {
    HsoState* h = state_of(d);
    char resp[128]{};
    // Probe AT control channel (on mux devices fall back from CONTROL=0 to APP=1 if needed).
    if (!run_at(d, "ATE0", nullptr, 0u, 40u) && h->mux_mode) {
        h->mux_at_idx = kMuxApp;
        (void)run_at(d, "ATE0", nullptr, 0u, 40u);
    }
    if (run_at(d, "AT+CGMM", resp, sizeof(resp), 40u) && resp[0]) copy_str(h->st.model, sizeof(h->st.model), resp, usr::cstr_len(resp));
    if (run_at(d, "AT+CGSN", resp, sizeof(resp), 40u) && resp[0]) copy_str(h->st.imei, sizeof(h->st.imei), resp, usr::cstr_len(resp));
    (void)run_at(d, "AT+CPIN?", nullptr, 0u, 40u);
    (void)run_at(d, "AT+COPS?", nullptr, 0u, 40u);
    (void)run_at(d, "AT+CSQ", nullptr, 0u, 40u);
    (void)run_at(d, "AT+CGREG?", nullptr, 0u, 40u);
    (void)run_at(d, "AT_OWANCALL?", nullptr, 0u, 40u);
    if (d->link) (void)run_at(d, "AT_OWANDATA?", nullptr, 0u, 40u);
    return true;
}

bool hso_rx_next(UsbNet* /*d*/, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len) {
    if (rx->pos >= rx->len || rx->len < 20u) return false;
    rx->pos = rx->len;
    const uint8_t ver = data[0] >> 4;
    uint32_t pkt_len = 0u;
    if (ver == 4u) {
        const uint32_t ihl = (data[0] & 0x0Fu) * 4u;
        pkt_len = abi::rd_be16(data + 2);
        if (ihl < 20u || pkt_len < ihl || pkt_len > rx->len) return false;
    } else if (ver == 6u) {
        if (rx->len < 40u) return false;
        pkt_len = 40u + abi::rd_be16(data + 4);
        if (pkt_len > rx->len) return false;
    } else {
        return false;
    }
    *frame = data;
    *len = pkt_len;
    return true;
}

bool hso_tx_add(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len) {
    if (d->tx_len || len > d->tx_size) return false;
    __builtin_memcpy(buf, frame, len);
    d->tx_len = len;
    return true;
}

bool hso_notify(UsbNet* d, const uint8_t* msg, uint32_t len) {
    HsoState* h = state_of(d);
    if (!h || !h->mux_mode || !len) return false;
    const uint8_t mask = msg[0];
    bool handled = false;
    if (mask & (1u << h->mux_at_idx)) {
        drain_mux_subport(d, h->mux_at_idx, false);
        if (!h->in_at) process_at_buffer(d, h, nullptr, 0u, nullptr, nullptr);
        handled = true;
    }
    if (mask & (1u << h->mux_gps_idx)) {
        drain_mux_subport(d, h->mux_gps_idx, true);
        handled = true;
    }
    return handled;
}

void hso_stop(UsbNet* d) {
    HsoState* h = state_of(d);
    if (!h) return;
    if (d->link) (void)run_at(d, "AT_OWANCALL=1,0,0", nullptr, 0u, 10u);
    if (h->st.gps_on) (void)run_at(d, "AT_OGPS=0", nullptr, 0u, 10u, h->has_gps_ctrl_bulk);
}

} // namespace

const UsbNetFraming kUsbHso = {
    .name = "usb-hso",
    .kind = usb::UsbNetKind::kHso,
    .send_zlp = true,
    .setup = hso_setup,
    .start = hso_start,
    .rx_next = hso_rx_next,
    .tx_add = hso_tx_add,
    .tx_end = nullptr,
    .notify = hso_notify,
    .stop = hso_stop,
    .raw_ip = true,
};

} // namespace net
