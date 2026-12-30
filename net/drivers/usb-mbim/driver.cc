// USB CDC Mobile Broadband Interface Model (MBIM 1.0): NTB16 raw-IP data plane + encapsulated CID control plane
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"

namespace net {
namespace {

// CDC / NCM / MBIM control requests
constexpr uint8_t kReqSendEncap = 0x00u, kReqGetEncap = 0x01u;
constexpr uint8_t kReqGetNtbParameters = 0x80u, kReqSetNtbFormat = 0x84u, kReqSetNtbInputSize = 0x86u;
constexpr uint8_t kNotifyNetworkConnection = 0x00u, kNotifyResponseAvailable = 0x01u;

// NTB16 framing constants (MBIM uses "IPS\0" NDP signature for session 0)
constexpr uint32_t kNthSig = 0x484D434Eu;      // "NCMH"
constexpr uint32_t kMbimNdpMask = 0x00FFFFFFu;
constexpr uint32_t kMbimNdpSig = 0x00535049u;  // "IPS\0" (session 0)
constexpr uint32_t kNthLen = 12u, kNdpLen = 8u, kEntryLen = 4u;
constexpr uint32_t kMinBlock = 2048u;

// MBIM message types
constexpr uint32_t kMsgOpen = 0x00000001u, kMsgClose = 0x00000002u, kMsgCommand = 0x00000003u;
constexpr uint32_t kMsgOpenDone = 0x80000001u, kMsgCloseDone = 0x80000002u, kMsgCommandDone = 0x80000003u;
constexpr uint32_t kMsgFuncError = 0x80000004u, kMsgIndicate = 0x80000007u;

constexpr uint32_t kCmdQuery = 0u, kCmdSet = 1u;
constexpr uint32_t kStatusSuccess = 0u;

// MBIM Basic Connect Service UUID (a289cc33-bcbb-8b4f-b6b0-133ec2aae6df, RFC 4122 wire order)
constexpr uint8_t kUuidBasicConnect[16] = {
    0xA2, 0x89, 0xCC, 0x33, 0xBC, 0xBB, 0x8B, 0x4F,
    0xB6, 0xB0, 0x13, 0x3E, 0xC2, 0xAA, 0xE6, 0xDF,
};

// MBIMContextTypeInternet UUID (7e5e2a7e-4e6f-7272-736b-656e7e5e2a7e)
constexpr uint8_t kUuidContextInternet[16] = {
    0x7E, 0x5E, 0x2A, 0x7E, 0x4E, 0x6F, 0x72, 0x72,
    0x73, 0x6B, 0x65, 0x6E, 0x7E, 0x5E, 0x2A, 0x7E,
};

// Basic Connect CIDs
constexpr uint32_t kCidDeviceCaps = 1u;
constexpr uint32_t kCidSubscriberReady = 2u;
constexpr uint32_t kCidRadioState = 3u;
constexpr uint32_t kCidPin = 4u;
constexpr uint32_t kCidRegisterState = 9u;
constexpr uint32_t kCidPacketService = 10u;
constexpr uint32_t kCidSignalState = 11u;
constexpr uint32_t kCidConnect = 12u;
constexpr uint32_t kCidIpConfig = 15u;

constexpr uint32_t kMbimMinCtrl = 64u, kMbimDefaultCtrl = 512u, kMbimMaxReasm = 8192u;
constexpr uint32_t kPollIntervalMs = 2000u;

struct MbimState {
    uint32_t max_ctrl = kMbimDefaultCtrl;
    uint32_t tid = 0;
    bool     busy = false;
    bool     opened = false;
    bool     resp_pending = false;
    uint32_t next_poll_ms = 0;
    uint32_t last_ip_gen = 0;
    bool     attached = false;

    usr::Vec<uint8_t> tx_buf{};
    usr::Vec<uint8_t> rx_buf{};
    usr::Vec<uint8_t> reasm{};
    WwanStatus st{};
};

inline UsbNet* as_usb(NicDev* n) { return reinterpret_cast<UsbNet*>(n); }
inline MbimState* state_of(UsbNet* d) { return static_cast<MbimState*>(d->priv); }

uint32_t alignment(uint32_t v) { return v >= 4u && v <= kMinBlock && !(v & (v - 1u)) ? v : 4u; }

void copy_str(char* dst, size_t cap, const char* src, size_t len) {
    if (!cap) return;
    const size_t n = len < cap - 1u ? len : cap - 1u;
    if (n) __builtin_memcpy(dst, src, n);
    dst[n] = '\0';
}

void utf16_to_ascii(const uint8_t* base, uint32_t total, uint32_t off, uint32_t bytes, char* dst, size_t cap) {
    if (!cap) return;
    dst[0] = '\0';
    if (!bytes || off > total || bytes > total - off) return;
    size_t out = 0;
    for (uint32_t i = 0; i + 1u < bytes && out + 1u < cap; i += 2u) {
        const uint16_t ch = abi::rd_le16(base + off + i);
        if (!ch) break;
        dst[out++] = (ch >= 0x20u && ch < 0x7Fu) ? static_cast<char>(ch) : '?';
    }
    dst[out] = '\0';
}

void ascii_to_utf16(uint8_t* dst, const char* src, size_t len) {
    for (size_t i = 0; i < len; ++i) abi::wr_le16(dst + i * 2u, static_cast<uint8_t>(src[i]));
}

const char* data_class_name(uint32_t dc) {
    if (dc & 0x00000040u) return "5G-SA";
    if (dc & 0x00000020u) return "LTE";
    if (dc & 0x00000010u) return "HSUPA";
    if (dc & 0x00000008u) return "HSDPA";
    if (dc & 0x00000004u) return "UMTS";
    if (dc & 0x00000002u) return "EDGE";
    if (dc & 0x00000001u) return "GPRS";
    if (dc & 0x00010000u) return "1xRTT";
    if (dc & 0x00020000u) return "1xEVDO";
    if (dc & 0x00040000u) return "1xEVDO-A";
    return nullptr;
}

bool send_encap(UsbNet* d, const uint8_t* data, uint32_t len) {
    return usb_net_request(d, 0x21u, kReqSendEncap, 0u, d->fn.ctrl_iface,
                           const_cast<uint8_t*>(data), static_cast<uint16_t>(len)) >= 0;
}

uint32_t get_encap(UsbNet* d, uint8_t* dst, uint32_t cap) {
    const int32_t n = usb_net_request(d, 0xA1u, kReqGetEncap, 0u, d->fn.ctrl_iface, dst, static_cast<uint16_t>(cap));
    if (n < 12) return 0u;
    const uint32_t mlen = abi::rd_le32(dst + 4);
    if (mlen < 12u || mlen > static_cast<uint32_t>(n)) return 0u;
    return mlen;
}

void parse_device_caps(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 64u) return;
    utf16_to_ascii(b, len, abi::rd_le32(b + 40), abi::rd_le32(b + 44), m->st.imei, sizeof(m->st.imei));
    utf16_to_ascii(b, len, abi::rd_le32(b + 56), abi::rd_le32(b + 60), m->st.model, sizeof(m->st.model));
    if (!m->st.model[0]) utf16_to_ascii(b, len, abi::rd_le32(b + 48), abi::rd_le32(b + 52), m->st.model, sizeof(m->st.model));
    if (!m->st.tech) m->st.tech = data_class_name(abi::rd_le32(b + 16));
}

void parse_subscriber_ready(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 4u) return;
    const uint32_t ready = abi::rd_le32(b);
    m->st.sim_ready = (ready == 1u);
    m->st.pin_required = (ready == 6u);
    if (ready == 6u) {
        m->st.state = WwanState::kLocked;
        m->st.error = "pin required";
    } else if (ready == 2u) {
        m->st.state = WwanState::kError;
        m->st.error = "sim not inserted";
    } else if (ready == 3u || ready == 4u) {
        m->st.state = WwanState::kError;
        m->st.error = "sim error";
    } else if (ready == 1u && m->st.state == WwanState::kLocked) {
        m->st.state = WwanState::kIdle;
        m->st.error = nullptr;
    }
}

void parse_radio_state(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 8u) return;
    const uint32_t hw = abi::rd_le32(b), sw = abi::rd_le32(b + 4);
    m->st.radio_on = (hw != 0u && sw != 0u);
    if (!m->st.radio_on && m->st.state != WwanState::kLocked) m->st.state = WwanState::kIdle;
}

void parse_pin(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 8u) return;
    const uint32_t pin_state = abi::rd_le32(b + 4);
    m->st.pin_required = (pin_state == 1u);
    if (pin_state == 0u) {
        m->st.sim_ready = true;
        if (m->st.state == WwanState::kLocked) m->st.state = WwanState::kIdle;
        m->st.error = nullptr;
    } else {
        m->st.state = WwanState::kLocked;
    }
}

void parse_register_state(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 36u) return;
    const uint32_t reg = abi::rd_le32(b + 4);
    const uint32_t dc = abi::rd_le32(b + 12);
    if (const char* t = data_class_name(dc)) m->st.tech = t;
    utf16_to_ascii(b, len, abi::rd_le32(b + 28), abi::rd_le32(b + 32), m->st.operator_name, sizeof(m->st.operator_name));
    if (m->st.pin_required || m->st.state == WwanState::kLocked || m->st.state == WwanState::kConnected || m->st.state == WwanState::kConnecting) return;
    if (reg == 3u || reg == 4u || reg == 5u) {
        m->st.state = WwanState::kRegistered;
        m->st.error = nullptr;
    } else if (reg == 2u) {
        m->st.state = WwanState::kSearching;
    } else if (reg == 6u) {
        m->st.state = WwanState::kError;
        m->st.error = "registration denied";
    }
}

void parse_packet_service(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 12u) return;
    const uint32_t ps = abi::rd_le32(b + 4);
    m->attached = (ps == 2u);
    if (const char* t = data_class_name(abi::rd_le32(b + 8))) m->st.tech = t;
}

void parse_signal_state(MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 4u) return;
    const uint32_t rssi = abi::rd_le32(b);
    if (rssi <= 31u) m->st.rssi_dbm = static_cast<int16_t>(-113 + static_cast<int32_t>(rssi) * 2);
    else m->st.rssi_dbm = 0;
}

void parse_connect(UsbNet* d, MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 36u) return;
    const uint32_t session = abi::rd_le32(b);
    if (session != 0u) return;
    const uint32_t act = abi::rd_le32(b + 4);
    if (act == 1u) { // Activated
        m->st.state = WwanState::kConnected;
        m->st.error = nullptr;
        d->link = true;
    } else if (act == 2u) {
        m->st.state = WwanState::kConnecting;
    } else {
        if (m->st.state == WwanState::kConnected || m->st.state == WwanState::kConnecting)
            m->st.state = m->st.sim_ready ? WwanState::kRegistered : WwanState::kIdle;
        d->link = false;
        if (m->st.ip.has_v4 || m->st.ip.has_v6) {
            const uint32_t gen = m->st.ip.generation + 1u;
            m->st.ip = WwanIpConfig{};
            m->st.ip.generation = gen;
        }
    }
}

void parse_ip_config(UsbNet* d, MbimState* m, const uint8_t* b, uint32_t len) {
    if (len < 60u) return;
    if (abi::rd_le32(b) != 0u) return;
    const uint32_t v4_avail = abi::rd_le32(b + 4);
    const uint32_t v6_avail = abi::rd_le32(b + 8);
    WwanIpConfig cfg{};
    cfg.generation = m->st.ip.generation + 1u;

    if (v4_avail & 1u) {
        const uint32_t cnt = abi::rd_le32(b + 12), off = abi::rd_le32(b + 16);
        if (cnt >= 1u && off <= len && 8u <= len - off) {
            const uint32_t pfx = abi::rd_le32(b + off);
            cfg.has_v4 = true;
            cfg.v4_prefix = static_cast<uint8_t>(pfx <= 32u ? pfx : 32u);
            __builtin_memcpy(cfg.v4_addr, b + off + 4, 4);
        }
    }
    if (v4_avail & 2u) {
        const uint32_t off = abi::rd_le32(b + 28);
        if (off <= len && 4u <= len - off) {
            cfg.has_v4_gw = true;
            __builtin_memcpy(cfg.v4_gw, b + off, 4);
        }
    }
    if (v4_avail & 4u) {
        const uint32_t cnt = abi::rd_le32(b + 36), off = abi::rd_le32(b + 40);
        for (uint32_t i = 0; i < cnt && cfg.v4_dns_count < 2u; ++i) {
            if (off > len || (i + 1u) * 4u > len - off) break;
            __builtin_memcpy(cfg.v4_dns[cfg.v4_dns_count++], b + off + i * 4u, 4);
        }
    }
    if (v4_avail & 8u) {
        const uint32_t mtu = abi::rd_le32(b + 52);
        if (mtu >= 576u && mtu <= d->max_frame) cfg.v4_mtu = static_cast<uint16_t>(mtu);
    }

    if (v6_avail & 1u) {
        const uint32_t cnt = abi::rd_le32(b + 20), off = abi::rd_le32(b + 24);
        if (cnt >= 1u && off <= len && 20u <= len - off) {
            const uint32_t pfx = abi::rd_le32(b + off);
            cfg.has_v6 = true;
            cfg.v6_prefix = static_cast<uint8_t>(pfx <= 128u ? pfx : 64u);
            __builtin_memcpy(cfg.v6_addr, b + off + 4, 16);
        }
    }
    if (v6_avail & 2u) {
        const uint32_t off = abi::rd_le32(b + 32);
        if (off <= len && 16u <= len - off) {
            cfg.has_v6_gw = true;
            __builtin_memcpy(cfg.v6_gw, b + off, 16);
        }
    }
    if (v6_avail & 4u) {
        const uint32_t cnt = abi::rd_le32(b + 44), off = abi::rd_le32(b + 48);
        for (uint32_t i = 0; i < cnt && cfg.v6_dns_count < 2u; ++i) {
            if (off > len || (i + 1u) * 16u > len - off) break;
            __builtin_memcpy(cfg.v6_dns[cfg.v6_dns_count++], b + off + i * 16u, 16);
        }
    }
    if (v6_avail & 8u) {
        const uint32_t mtu = abi::rd_le32(b + 56);
        if (mtu >= 1280u && mtu <= d->max_frame) cfg.v6_mtu = static_cast<uint16_t>(mtu);
    }

    m->st.ip = cfg;
}

void handle_cid(UsbNet* d, MbimState* m, const uint8_t* uuid, uint32_t cid, const uint8_t* info, uint32_t info_len) {
    if (__builtin_memcmp(uuid, kUuidBasicConnect, 16) != 0) return;
    switch (cid) {
    case kCidDeviceCaps:      parse_device_caps(m, info, info_len); break;
    case kCidSubscriberReady: parse_subscriber_ready(m, info, info_len); break;
    case kCidRadioState:      parse_radio_state(m, info, info_len); break;
    case kCidPin:             parse_pin(m, info, info_len); break;
    case kCidRegisterState:   parse_register_state(m, info, info_len); break;
    case kCidPacketService:   parse_packet_service(m, info, info_len); break;
    case kCidSignalState:     parse_signal_state(m, info, info_len); break;
    case kCidConnect:         parse_connect(d, m, info, info_len); break;
    case kCidIpConfig:        parse_ip_config(d, m, info, info_len); break;
    default: break;
    }
}

void handle_unsolicited(UsbNet* d, MbimState* m, const uint8_t* msg, uint32_t len) {
    if (len < 12u) return;
    const uint32_t type = abi::rd_le32(msg);
    if (type != kMsgIndicate || len < 44u) return;
    const uint32_t total_frags = abi::rd_le32(msg + 12), cur_frag = abi::rd_le32(msg + 16);
    if (total_frags != 1u || cur_frag != 0u) return;
    const uint32_t cid = abi::rd_le32(msg + 36);
    const uint32_t ilen = abi::rd_le32(msg + 40);
    if (ilen > len - 44u) return;
    handle_cid(d, m, msg + 20, cid, msg + 44, ilen);
}

// Reassembles a multi-fragment MBIM_COMMAND_DONE or handles a single-fragment control reply.
// Returns status (0 = success), or ~0u on transport/timeout failure.
uint32_t mbim_transact(UsbNet* d, uint32_t msg_type, const uint8_t* req, uint32_t req_len,
                       uint32_t expect_type, uint32_t tid,
                       const uint8_t** out_info = nullptr, uint32_t* out_info_len = nullptr,
                       uint32_t max_tries = 120u) {
    MbimState* m = state_of(d);
    if (!m || d->gone || req_len > m->max_ctrl) return ~0u;
    if (out_info) *out_info = nullptr;
    if (out_info_len) *out_info_len = 0u;
    m->busy = true;
    m->reasm.clear();

    bool ok = send_encap(d, req, req_len);
    uint32_t status = ~0u;
    uint32_t frag_status = ~0u;
    uint32_t expected_frags = 0u, next_frag = 0u;
    uint32_t done_info_len = 0u;

    for (uint32_t t = 0; ok && !d->gone && t < max_tries; ++t) {
        usb_net_poll_notify(d);
        const uint32_t got = get_encap(d, m->rx_buf.data(), m->max_ctrl);
        if (!got) {
            usb::usb_sleep_ms(*d->ring, t < 20u ? 2u : 25u);
            continue;
        }
        const uint8_t* r = m->rx_buf.data();
        const uint32_t rtype = abi::rd_le32(r), rtid = abi::rd_le32(r + 8);
        if (rtype == kMsgIndicate) {
            handle_unsolicited(d, m, r, got);
            continue;
        }
        if (rtype == kMsgFuncError && rtid == tid) {
            status = got >= 16u ? abi::rd_le32(r + 12) : ~0u;
            break;
        }
        if (rtype != expect_type || rtid != tid) continue;

        if (expect_type == kMsgOpenDone || expect_type == kMsgCloseDone) {
            status = got >= 16u ? abi::rd_le32(r + 12) : ~0u;
            break;
        }
        if (expect_type == kMsgCommandDone) {
            if (got < 20u) { status = ~0u; break; }
            const uint32_t total = abi::rd_le32(r + 12), cur = abi::rd_le32(r + 16);
            if (!total || cur >= total) { status = ~0u; break; }
            if (cur == 0u) {
                if (got < 48u) { status = ~0u; break; }
                frag_status = abi::rd_le32(r + 40);
                done_info_len = abi::rd_le32(r + 44);
                expected_frags = total;
                next_frag = 1u;
                const uint32_t chunk = got - 48u;
                if (chunk > kMbimMaxReasm) { status = ~0u; break; }
                if (!m->reasm.resize(chunk)) { status = ~0u; break; }
                if (chunk) __builtin_memcpy(m->reasm.data(), r + 48, chunk);
            } else if (cur == next_frag && total == expected_frags) {
                const uint32_t chunk = got - 20u;
                const size_t prev = m->reasm.size();
                if (prev + chunk > kMbimMaxReasm || !m->reasm.resize(prev + chunk)) { status = ~0u; break; }
                if (chunk) __builtin_memcpy(m->reasm.data() + prev, r + 20, chunk);
                ++next_frag;
            } else {
                continue;
            }
            if (next_frag == expected_frags) {
                if (done_info_len > m->reasm.size()) done_info_len = static_cast<uint32_t>(m->reasm.size());
                if (out_info) *out_info = m->reasm.data();
                if (out_info_len) *out_info_len = done_info_len;
                status = frag_status;
                break;
            }
        }
    }
    (void)msg_type;
    m->busy = false;
    return status;
}

uint32_t mbim_cid(UsbNet* d, uint32_t cid, uint32_t cmd_type, const uint8_t* payload, uint32_t payload_len,
                  const uint8_t** resp = nullptr, uint32_t* resp_len = nullptr, uint32_t tries = 120u) {
    MbimState* m = state_of(d);
    const uint32_t total = 48u + payload_len;
    if (!m || total > m->max_ctrl) return ~0u;
    uint8_t* tx = m->tx_buf.data();
    const uint32_t tid = ++m->tid;
    __builtin_memset(tx, 0, 48u);
    abi::wr_le32(tx + 0, kMsgCommand);
    abi::wr_le32(tx + 4, total);
    abi::wr_le32(tx + 8, tid);
    abi::wr_le32(tx + 12, 1u); // TotalFragments
    abi::wr_le32(tx + 16, 0u); // CurrentFragment
    __builtin_memcpy(tx + 20, kUuidBasicConnect, 16);
    abi::wr_le32(tx + 36, cid);
    abi::wr_le32(tx + 40, cmd_type);
    abi::wr_le32(tx + 44, payload_len);
    if (payload && payload_len) __builtin_memcpy(tx + 48, payload, payload_len);
    return mbim_transact(d, kMsgCommand, tx, total, kMsgCommandDone, tid, resp, resp_len, tries);
}

void mbim_query_cid(UsbNet* d, uint32_t cid, const uint8_t* payload = nullptr, uint32_t payload_len = 0u) {
    MbimState* m = state_of(d);
    const uint8_t* info = nullptr;
    uint32_t ilen = 0;
    if (mbim_cid(d, cid, kCmdQuery, payload, payload_len, &info, &ilen, 60u) == kStatusSuccess && info) {
        handle_cid(d, m, kUuidBasicConnect, cid, info, ilen);
    }
}

void mbim_query_ip_config(UsbNet* d) {
    uint8_t req[60]{}; // MBIM_IP_CONFIGURATION_INFO with SessionId = 0
    mbim_query_cid(d, kCidIpConfig, req, sizeof(req));
}

void mbim_drain_unsolicited(UsbNet* d) {
    MbimState* m = state_of(d);
    if (!m || m->busy || d->gone) return;
    for (uint32_t i = 0; i < 8u; ++i) {
        const uint32_t got = get_encap(d, m->rx_buf.data(), m->max_ctrl);
        if (!got) break;
        handle_unsolicited(d, m, m->rx_buf.data(), got);
    }
    m->resp_pending = false;
}

// --- WwanOps implementation ---

int32_t mbim_wwan_set_radio(NicDev* n, abi::IoRing&, bool on) {
    UsbNet* d = as_usb(n);
    MbimState* m = state_of(d);
    if (!m || d->gone) return abi::kErrReset;
    uint8_t req[4]{};
    abi::wr_le32(req, on ? 1u : 0u);
    const uint8_t* info = nullptr;
    uint32_t ilen = 0;
    const uint32_t st = mbim_cid(d, kCidRadioState, kCmdSet, req, sizeof(req), &info, &ilen);
    if (st != kStatusSuccess) return abi::kErrIo;
    if (info) parse_radio_state(m, info, ilen);
    else m->st.radio_on = on;
    return abi::kErrOk;
}

int32_t mbim_wwan_unlock_pin(NicDev* n, abi::IoRing&, const char* pin, size_t pin_len) {
    UsbNet* d = as_usb(n);
    MbimState* m = state_of(d);
    if (!m || d->gone) return abi::kErrReset;
    if (!pin || !pin_len || pin_len > 16u) return abi::kErrInval;
    uint8_t req[24u + 32u]{};
    const uint32_t pin_bytes = static_cast<uint32_t>(pin_len * 2u);
    abi::wr_le32(req + 0, 2u);        // MBIMPinTypePin1
    abi::wr_le32(req + 4, 0u);        // MBIMPinOperationEnter
    abi::wr_le32(req + 8, 24u);       // PinOffset
    abi::wr_le32(req + 12, pin_bytes);
    ascii_to_utf16(req + 24, pin, pin_len);
    const uint8_t* info = nullptr;
    uint32_t ilen = 0;
    const uint32_t st = mbim_cid(d, kCidPin, kCmdSet, req, 24u + pin_bytes, &info, &ilen);
    if (st != kStatusSuccess) {
        m->st.error = "pin rejected";
        return abi::kErrPerm;
    }
    if (info) parse_pin(m, info, ilen);
    mbim_query_cid(d, kCidSubscriberReady);
    mbim_query_cid(d, kCidRegisterState);
    return abi::kErrOk;
}

int32_t mbim_wwan_connect(NicDev* n, abi::IoRing& ring, const char* apn, size_t apn_len,
                          const char* user, size_t user_len, const char* pass, size_t pass_len, WwanAuth auth) {
    UsbNet* d = as_usb(n);
    MbimState* m = state_of(d);
    if (!m || d->gone) return abi::kErrReset;
    if (!apn || !apn_len || apn_len >= sizeof(m->st.apn) || user_len > 64u || pass_len > 64u) return abi::kErrInval;

    copy_str(m->st.apn, sizeof(m->st.apn), apn, apn_len);
    m->st.error = nullptr;
    if (!m->st.radio_on) (void)mbim_wwan_set_radio(n, ring, true);

    if (!m->attached) {
        uint8_t ps[4]{};
        abi::wr_le32(ps, 0u); // MBIMPacketServiceActionAttach
        const uint8_t* pinfo = nullptr;
        uint32_t pilen = 0;
        if (mbim_cid(d, kCidPacketService, kCmdSet, ps, sizeof(ps), &pinfo, &pilen) == kStatusSuccess && pinfo) {
            parse_packet_service(m, pinfo, pilen);
        }
    }

    auto align4 = [](uint32_t v) { return (v + 3u) & ~3u; };
    const uint32_t apn_bytes = static_cast<uint32_t>(apn_len * 2u);
    const uint32_t user_bytes = static_cast<uint32_t>(user_len * 2u);
    const uint32_t pass_bytes = static_cast<uint32_t>(pass_len * 2u);
    const uint32_t apn_off = 60u;
    const uint32_t user_off = user_bytes ? align4(apn_off + apn_bytes) : 0u;
    const uint32_t pass_off = pass_bytes ? align4((user_bytes ? user_off + user_bytes : apn_off + apn_bytes)) : 0u;
    const uint32_t total = align4(pass_bytes ? pass_off + pass_bytes : user_bytes ? user_off + user_bytes : apn_off + apn_bytes);
    if (48u + total > m->max_ctrl) return abi::kErrInval;

    usr::Vec<uint8_t> req;
    if (!req.resize(total)) return abi::kErrNoMem;
    __builtin_memset(req.data(), 0, total);
    abi::wr_le32(req.data() + 0, 0u);          // SessionId = 0
    abi::wr_le32(req.data() + 4, 1u);          // MBIMActivationCommandActivate
    abi::wr_le32(req.data() + 8, apn_off);
    abi::wr_le32(req.data() + 12, apn_bytes);
    abi::wr_le32(req.data() + 16, user_off);
    abi::wr_le32(req.data() + 20, user_bytes);
    abi::wr_le32(req.data() + 24, pass_off);
    abi::wr_le32(req.data() + 28, pass_bytes);
    abi::wr_le32(req.data() + 32, 0u);          // MBIMCompressionNone
    const uint32_t auth_proto = auth == WwanAuth::kPap ? 1u : auth == WwanAuth::kChap ? 2u : 0u;
    abi::wr_le32(req.data() + 36, auth_proto);
    abi::wr_le32(req.data() + 40, 3u);          // MBIMContextIPTypeIPv4v6
    __builtin_memcpy(req.data() + 44, kUuidContextInternet, 16);
    ascii_to_utf16(req.data() + apn_off, apn, apn_len);
    if (user_bytes) ascii_to_utf16(req.data() + user_off, user, user_len);
    if (pass_bytes) ascii_to_utf16(req.data() + pass_off, pass, pass_len);

    m->st.state = WwanState::kConnecting;
    const uint8_t* info = nullptr;
    uint32_t ilen = 0;
    const uint32_t st = mbim_cid(d, kCidConnect, kCmdSet, req.data(), total, &info, &ilen, 200u);
    if (st != kStatusSuccess || !info) {
        m->st.state = WwanState::kError;
        m->st.error = "connect failed";
        return abi::kErrIo;
    }
    parse_connect(d, m, info, ilen);
    if (d->link) mbim_query_ip_config(d);
    return d->link ? abi::kErrOk : abi::kErrIo;
}

int32_t mbim_wwan_disconnect(NicDev* n, abi::IoRing&) {
    UsbNet* d = as_usb(n);
    MbimState* m = state_of(d);
    if (!m || d->gone) return abi::kErrReset;
    uint8_t req[60]{};
    abi::wr_le32(req + 0, 0u); // SessionId = 0
    abi::wr_le32(req + 4, 0u); // MBIMActivationCommandDeactivate
    __builtin_memcpy(req + 44, kUuidContextInternet, 16);
    const uint8_t* info = nullptr;
    uint32_t ilen = 0;
    const uint32_t st = mbim_cid(d, kCidConnect, kCmdSet, req, sizeof(req), &info, &ilen, 120u);
    if (info) parse_connect(d, m, info, ilen);
    else {
        d->link = false;
        m->st.state = m->st.sim_ready ? WwanState::kRegistered : WwanState::kIdle;
        const uint32_t gen = m->st.ip.generation + 1u;
        m->st.ip = WwanIpConfig{};
        m->st.ip.generation = gen;
    }
    return st == kStatusSuccess ? abi::kErrOk : abi::kErrIo;
}

bool mbim_wwan_status(NicDev* n, WwanStatus* out) {
    UsbNet* d = as_usb(n);
    MbimState* m = state_of(d);
    if (!m || !out) return false;
    *out = m->st;
    return true;
}

uint32_t mbim_wwan_tick(NicDev* n, abi::IoRing&, uint32_t now_ms) {
    UsbNet* d = as_usb(n);
    MbimState* m = state_of(d);
    if (!m || d->gone) return 0u;
    usb_net_poll_notify(d);
    if (m->resp_pending) mbim_drain_unsolicited(d);
    if (static_cast<int32_t>(now_ms - m->next_poll_ms) >= 0) {
        m->next_poll_ms = now_ms + kPollIntervalMs;
        mbim_drain_unsolicited(d);
        if (d->link && !m->st.ip.has_v4 && !m->st.ip.has_v6) mbim_query_ip_config(d);
    }
    return kPollIntervalMs;
}

constexpr WwanOps kMbimWwanOps = {
    .connect = mbim_wwan_connect,
    .disconnect = mbim_wwan_disconnect,
    .unlock_pin = mbim_wwan_unlock_pin,
    .set_radio = mbim_wwan_set_radio,
    .set_gps = nullptr,
    .at_cmd = nullptr,
    .status = mbim_wwan_status,
    .tick = mbim_wwan_tick,
};

void mbim_free_priv(UsbNet* d) {
    if (auto* m = state_of(d)) {
        m->~MbimState();
        usr::free(m);
    }
}

// --- UsbNetFraming callbacks ---

bool mbim_setup(UsbNet* d) {
    const uint8_t iface = d->fn.ctrl_iface;
    auto set = [&](uint8_t req, uint16_t value, void* data, uint16_t len) {
        return usb_net_request(d, 0x21u, req, value, iface, data, len) >= 0;
    };

    uint8_t p[28]{};
    if (usb_net_request(d, 0xA1u, kReqGetNtbParameters, 0u, iface, p, sizeof(p)) < 26) return false;
    const uint32_t in_max = abi::rd_le32(p + 4);
    uint32_t out_max = abi::rd_le32(p + 16);
    const uint32_t max_frames = abi::rd_le16(p + 26);

    if ((p[2] & 2u) && !set(kReqSetNtbFormat, 0u, nullptr, 0u)) return false;

    d->rx_size = in_max;
    if (in_max < kMinBlock || in_max > d->hcd->max_buf) {
        d->rx_size = in_max < kMinBlock ? kMinBlock : d->hcd->max_buf;
        uint8_t size[4];
        abi::wr_le32(size, d->rx_size);
        if (!set(kReqSetNtbInputSize, 0u, size, sizeof(size))) return false;
    }

    if (!out_max) out_max = d->hcd->max_buf;
    d->ncm.out_max = out_max;
    d->tx_size = out_max > d->hcd->max_buf ? d->hcd->max_buf - 1u : out_max;
    const uint32_t fit = d->tx_size / 512u ? d->tx_size / 512u : 1u;
    d->tx_max_frames = max_frames && max_frames < fit ? max_frames : fit;

    const uint32_t ndp_align = alignment(abi::rd_le16(p + 24));
    d->ncm.divisor = alignment(abi::rd_le16(p + 20));
    const uint32_t rem = abi::rd_le16(p + 22);
    d->ncm.remainder = rem < d->ncm.divisor ? rem : 0u;
    d->ncm.ndp_at = (kNthLen + ndp_align - 1u) & ~(ndp_align - 1u);
    d->ncm.data_at = d->ncm.ndp_at + kNdpLen + (d->tx_max_frames + 1u) * kEntryLen;
    const uint32_t overhead = d->ncm.data_at + d->ncm.divisor;
    if (overhead + 68u > d->tx_size) return false;
    d->max_frame = d->fn.max_segment >= 576u ? d->fn.max_segment : 1500u;
    if (d->max_frame > d->tx_size - overhead) d->max_frame = d->tx_size - overhead;

    auto* m = static_cast<MbimState*>(usr::malloc(sizeof(MbimState)));
    if (!m) return false;
    new (m) MbimState{};
    d->priv = m;
    d->priv_free = mbim_free_priv;

    uint32_t ctrl = d->fn.max_ctrl_msg ? d->fn.max_ctrl_msg : kMbimDefaultCtrl;
    if (ctrl < kMbimMinCtrl) ctrl = kMbimMinCtrl;
    if (ctrl > d->hcd->max_ctrl) ctrl = d->hcd->max_ctrl;
    m->max_ctrl = ctrl;
    if (!m->tx_buf.resize(ctrl) || !m->rx_buf.resize(ctrl)) return false;

    // Send MBIM_OPEN_MSG to initialize the control channel.
    uint8_t open_msg[16]{};
    const uint32_t tid = ++m->tid;
    abi::wr_le32(open_msg + 0, kMsgOpen);
    abi::wr_le32(open_msg + 4, sizeof(open_msg));
    abi::wr_le32(open_msg + 8, tid);
    abi::wr_le32(open_msg + 12, m->max_ctrl);
    if (mbim_transact(d, kMsgOpen, open_msg, sizeof(open_msg), kMsgOpenDone, tid) != kStatusSuccess) return false;
    m->opened = true;
    d->link = false;
    d->base.wwan = &kMbimWwanOps;
    return true;
}

bool mbim_start(UsbNet* d) {
    mbim_query_cid(d, kCidDeviceCaps);
    mbim_query_cid(d, kCidSubscriberReady);
    mbim_query_cid(d, kCidRadioState);
    mbim_query_cid(d, kCidRegisterState);
    mbim_query_cid(d, kCidPacketService);
    mbim_query_cid(d, kCidSignalState);
    uint8_t cq[60]{};
    mbim_query_cid(d, kCidConnect, cq, sizeof(cq));
    if (d->link) mbim_query_ip_config(d);
    return true;
}

bool mbim_rx_next(UsbNet* /*d*/, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len) {
    if (!rx->pos) {
        if (rx->len < kNthLen || abi::rd_le32(data) != kNthSig || abi::rd_le16(data + 4) < kNthLen) return false;
        const uint32_t block = abi::rd_le16(data + 8);
        if (block > rx->len) return false;
        if (block) rx->len = block;
        rx->pos = abi::rd_le16(data + 10);
        rx->left = rx->len / (kNdpLen + 2u * kEntryLen);
    }
    while (rx->pos >= kNthLen && rx->pos + kNdpLen <= rx->len) {
        const uint8_t* ndp = data + rx->pos;
        const uint32_t sig = abi::rd_le32(ndp), size = abi::rd_le16(ndp + 4);
        if ((sig & kMbimNdpMask) != kMbimNdpSig || size < kNdpLen + 2u * kEntryLen || size > rx->len - rx->pos) return false;
        const uint8_t session = static_cast<uint8_t>(sig >> 24);
        if (session == 0u) {
            while (kNdpLen + (rx->n + 1u) * kEntryLen <= size) {
                const uint8_t* e = ndp + kNdpLen + rx->n++ * kEntryLen;
                const uint32_t at = abi::rd_le16(e), n = abi::rd_le16(e + 2);
                if (!at || !n) break;
                if (at > rx->len || n > rx->len - at || n < 20u) continue;
                const uint8_t ver = data[at] >> 4;
                if (ver != 4u && ver != 6u) continue;
                *frame = data + at;
                *len = n;
                return true;
            }
        }
        rx->pos = abi::rd_le16(ndp + 6);
        rx->n = 0u;
        if (!rx->left || !--rx->left) return false;
    }
    return false;
}

bool mbim_tx_add(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len) {
    const uint32_t end = d->tx_frames ? d->tx_len : d->ncm.data_at;
    const uint32_t at = end + ((d->ncm.remainder - end) & (d->ncm.divisor - 1u));
    if (d->tx_frames == d->tx_max_frames || at + len > d->tx_size) return false;
    if (!d->tx_frames) __builtin_memset(buf, 0, d->ncm.data_at);
    __builtin_memset(buf + end, 0, at - end);
    __builtin_memcpy(buf + at, frame, len);
    uint8_t* e = buf + d->ncm.ndp_at + kNdpLen + d->tx_frames * kEntryLen;
    abi::wr_le16(e, static_cast<uint16_t>(at));
    abi::wr_le16(e + 2, static_cast<uint16_t>(len));
    d->tx_len = at + len;
    return true;
}

void mbim_tx_end(UsbNet* d, uint8_t* buf) {
    if (d->tx_len % d->tx.max_pkt == 0u && d->tx_len < d->ncm.out_max) buf[d->tx_len++] = 0u;
    abi::wr_le32(buf + 0, kNthSig);
    abi::wr_le16(buf + 4, kNthLen);
    abi::wr_le16(buf + 6, d->ncm.seq++);
    abi::wr_le16(buf + 8, static_cast<uint16_t>(d->tx_len));
    abi::wr_le16(buf + 10, static_cast<uint16_t>(d->ncm.ndp_at));
    uint8_t* ndp = buf + d->ncm.ndp_at;
    abi::wr_le32(ndp + 0, kMbimNdpSig); // "IPS\0" (session 0)
    abi::wr_le16(ndp + 4, static_cast<uint16_t>(kNdpLen + (d->tx_frames + 1u) * kEntryLen));
    abi::wr_le16(ndp + 6, 0u);
}

bool mbim_notify(UsbNet* d, const uint8_t* msg, uint32_t len) {
    MbimState* m = state_of(d);
    if (!m || len < 8u || msg[0] != 0xA1u) return false;
    if (msg[1] == kNotifyResponseAvailable) {
        m->resp_pending = true;
        if (!m->busy) mbim_drain_unsolicited(d);
        return true;
    }
    if (msg[1] == kNotifyNetworkConnection) {
        const bool before = d->link;
        d->link = abi::rd_le16(msg + 2) != 0u;
        return d->link != before;
    }
    return false;
}

void mbim_stop(UsbNet* d) {
    MbimState* m = state_of(d);
    if (!m || !m->opened) return;
    uint8_t close_msg[12]{};
    const uint32_t tid = ++m->tid;
    abi::wr_le32(close_msg + 0, kMsgClose);
    abi::wr_le32(close_msg + 4, sizeof(close_msg));
    abi::wr_le32(close_msg + 8, tid);
    (void)mbim_transact(d, kMsgClose, close_msg, sizeof(close_msg), kMsgCloseDone, tid, nullptr, nullptr, 15u);
    m->opened = false;
}

} // namespace

const UsbNetFraming kUsbMbim = {
    .name = "usb-mbim",
    .kind = usb::UsbNetKind::kMbim,
    .send_zlp = false,
    .setup = mbim_setup,
    .start = mbim_start,
    .rx_next = mbim_rx_next,
    .tx_add = mbim_tx_add,
    .tx_end = mbim_tx_end,
    .notify = mbim_notify,
    .stop = mbim_stop,
    .raw_ip = true,
};

} // namespace net
