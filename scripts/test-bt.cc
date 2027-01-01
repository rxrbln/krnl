// End-to-end host test suite for krnl freestanding Bluetooth stack
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Build & run:
//   mkdir -p objs && g++ -std=c++20 -O2 -Wall -Wextra -Werror -I. -Iinclude scripts/test-bt.cc bt/core/*.cc bt/profiles/*.cc bt/drivers/btmtk.cc -o objs/test-bt && objs/test-bt

#include "bt/core/bt_types.h"
#include "bt/core/gatt.h"
#include "bt/core/hci.h"
#include "bt/core/l2cap.h"
#include "bt/core/sdp.h"
#include "bt/core/smp.h"
#include "bt/core/bond_store.h"
#include "bt/drivers/btmtk.h"
#include "bt/profiles/a2dp.h"
#include "bt/profiles/aptx.h"
#include "bt/profiles/hid.h"
#include "bt/profiles/sbc.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string_view>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (cond) {                                                                         \
            ++g_pass;                                                                       \
        } else {                                                                            \
            ++g_fail;                                                                       \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);            \
        }                                                                                   \
    } while (0)

uint16_t rd_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

void wr_le16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>(v >> 8);
}

void wr_be16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v >> 8);
    p[1] = static_cast<uint8_t>(v & 0xFFu);
}

// Reverses a 16-byte big-endian spec vector into little-endian wire order (or vice versa).
void rev16(const uint8_t in[16], uint8_t out[16]) {
    for (int i = 0; i < 16; ++i) out[i] = in[15 - i];
}

// Mock HCI transport that captures outbound HCI commands & ACL packets and
// delivers queued HCI events & inbound ACL packets on poll.
class MockHciTransport final : public bt::HciTransport {
public:
    bool up = true;
    std::vector<std::vector<uint8_t>> tx_cmds;
    std::vector<std::vector<uint8_t>> tx_acls;
    std::deque<std::vector<uint8_t>>  rx_events;
    std::deque<std::vector<uint8_t>>  rx_acls;

    // Optional auto-responder for HCI commands
    bool auto_init = false;
    size_t fail_acl_after = ~size_t{0};
    uint16_t mock_acl_mtu = 512;
    uint16_t mock_le_acl_mtu = 251;
    bt::BdAddr mock_local_addr = {{0x66, 0x55, 0x44, 0x33, 0x22, 0x11}};

    const char* driver_name() const override { return "mock-hci"; }
    bool is_up() const override { return up; }

    bool send_cmd(const uint8_t* data, size_t len) override {
        if (!up || !data || len < 3) return false;
        tx_cmds.emplace_back(data, data + len);
        if (auto_init) handle_auto_cmd(data, len);
        return true;
    }

    bool send_acl(const uint8_t* data, size_t len) override {
        if (!up || !data || len < 4 || tx_acls.size() >= fail_acl_after) return false;
        tx_acls.emplace_back(data, data + len);
        return true;
    }

    size_t poll_event(uint8_t* buf, size_t cap) override {
        if (!up || rx_events.empty()) return 0;
        const auto pkt = std::move(rx_events.front());
        rx_events.pop_front();
        const size_t n = pkt.size() <= cap ? pkt.size() : cap;
        std::memcpy(buf, pkt.data(), n);
        return n;
    }

    size_t poll_acl(uint8_t* buf, size_t cap) override {
        if (!up || rx_acls.empty()) return 0;
        const auto pkt = std::move(rx_acls.front());
        rx_acls.pop_front();
        const size_t n = pkt.size() <= cap ? pkt.size() : cap;
        std::memcpy(buf, pkt.data(), n);
        return n;
    }

    void push_cmd_complete(uint16_t opcode, const std::vector<uint8_t>& ret_params) {
        std::vector<uint8_t> evt;
        evt.push_back(bt::kHciEvtCommandComplete);
        evt.push_back(static_cast<uint8_t>(3 + ret_params.size()));
        evt.push_back(1); // num_hci_cmd_pkts
        evt.push_back(static_cast<uint8_t>(opcode & 0xFFu));
        evt.push_back(static_cast<uint8_t>(opcode >> 8));
        evt.insert(evt.end(), ret_params.begin(), ret_params.end());
        rx_events.push_back(std::move(evt));
    }

    void push_l2cap_rx(uint16_t handle, uint16_t cid, const std::vector<uint8_t>& payload,
                       size_t max_frag = 0) {
        std::vector<uint8_t> l2(4 + payload.size());
        wr_le16(l2.data(), static_cast<uint16_t>(payload.size()));
        wr_le16(l2.data() + 2, cid);
        if (!payload.empty()) std::memcpy(l2.data() + 4, payload.data(), payload.size());

        const size_t chunk_sz = (max_frag > 0) ? max_frag : l2.size();
        size_t off = 0;
        bool first = true;
        while (off < l2.size()) {
            const size_t n = (l2.size() - off < chunk_sz) ? (l2.size() - off) : chunk_sz;
            std::vector<uint8_t> acl(4 + n);
            const uint16_t pb = first ? 0x2000u : 0x1000u; // PB=2 first, PB=1 continuing
            wr_le16(acl.data(), static_cast<uint16_t>((handle & 0x0FFFu) | pb));
            wr_le16(acl.data() + 2, static_cast<uint16_t>(n));
            std::memcpy(acl.data() + 4, l2.data() + off, n);
            rx_acls.push_back(std::move(acl));
            off += n;
            first = false;
        }
    }

    void push_l2cap_sig_rx(uint16_t handle, uint8_t code, uint8_t id,
                           const std::vector<uint8_t>& body) {
        std::vector<uint8_t> sig(4 + body.size());
        sig[0] = code;
        sig[1] = id;
        wr_le16(sig.data() + 2, static_cast<uint16_t>(body.size()));
        if (!body.empty()) std::memcpy(sig.data() + 4, body.data(), body.size());
        push_l2cap_rx(handle, bt::kCidL2capSig, sig);
    }

    bool has_cmd(uint16_t opcode) const {
        for (const auto& c : tx_cmds) {
            if (c.size() >= 3 && rd_le16(c.data()) == opcode) return true;
        }
        return false;
    }

    const std::vector<uint8_t>* last_cmd(uint16_t opcode) const {
        for (size_t i = tx_cmds.size(); i > 0; --i) {
            if (tx_cmds[i - 1].size() >= 3 && rd_le16(tx_cmds[i - 1].data()) == opcode) {
                return &tx_cmds[i - 1];
            }
        }
        return nullptr;
    }

private:
    void handle_auto_cmd(const uint8_t* data, size_t /*len*/) {
        const uint16_t op = rd_le16(data);
        switch (op) {
            case bt::kHciOpReset:
            case bt::kHciOpSetEventMask:
            case bt::kHciOpWriteSimplePairingMode:
            case bt::kHciOpWriteLeHostSupported:
            case bt::kHciOpLeSetScanParameters:
            case bt::kHciOpLeSetScanEnable:
                push_cmd_complete(op, {0x00});
                break;
            case bt::kHciOpReadBdAddr: {
                std::vector<uint8_t> r = {0x00};
                r.insert(r.end(), mock_local_addr.b, mock_local_addr.b + 6);
                push_cmd_complete(op, r);
                break;
            }
            case bt::kHciOpReadLocalVersionInfo:
                // status, hci_ver=0x0A(5.1), hci_rev(2), lmp_ver=0x0A, mfr=0x000F(Broadcom), lmp_sub(2)
                push_cmd_complete(op, {0x00, 0x0A, 0x01, 0x00, 0x0A, 0x0F, 0x00, 0x02, 0x00});
                break;
            case bt::kHciOpReadBufferSize: {
                std::vector<uint8_t> r(8, 0);
                r[0] = 0x00;
                wr_le16(r.data() + 1, mock_acl_mtu);
                r[3] = 64; // SCO MTU
                wr_le16(r.data() + 4, 8); // ACL max pkts
                wr_le16(r.data() + 6, 4); // SCO max pkts
                push_cmd_complete(op, r);
                break;
            }
            case bt::kHciOpLeReadBufferSize: {
                std::vector<uint8_t> r(4, 0);
                r[0] = 0x00;
                wr_le16(r.data() + 1, mock_le_acl_mtu);
                r[3] = 4; // LE max pkts
                push_cmd_complete(op, r);
                break;
            }
            default:
                break;
        }
    }
};

void init_hci(MockHciTransport& tr, bt::Hci& hci) {
    tr.auto_init = true;
    CHECK(hci.init(0));
    for (int i = 0; i < 16 && !hci.is_ready(); ++i) {
        hci.poll(static_cast<uint32_t>(i * 10));
    }
}

void inject_classic_conn(MockHciTransport& tr, bt::Hci& hci, uint16_t handle, const bt::BdAddr& addr) {
    std::vector<uint8_t> evt(13, 0);
    evt[0] = bt::kHciEvtConnComplete;
    evt[1] = 11;
    evt[2] = 0x00; // status OK
    wr_le16(evt.data() + 3, handle);
    std::memcpy(evt.data() + 5, addr.b, 6);
    evt[11] = 0x01; // ACL
    evt[12] = 0x00; // enc disabled
    tr.rx_events.push_back(std::move(evt));
    hci.poll(100);
}

void inject_le_conn(MockHciTransport& tr, bt::Hci& hci, uint16_t handle,
                    const bt::BdAddr& addr, bt::AddrType atype) {
    std::vector<uint8_t> evt(21, 0);
    evt[0] = bt::kHciEvtLeMeta;
    evt[1] = 19;
    evt[2] = bt::kHciLeSubevtConnComplete;
    evt[3] = 0x00; // status OK
    wr_le16(evt.data() + 4, handle);
    evt[6] = 0x00; // central role
    evt[7] = static_cast<uint8_t>(atype);
    std::memcpy(evt.data() + 8, addr.b, 6);
    tr.rx_events.push_back(std::move(evt));
    hci.poll(100);
}

// Helper: extract L2CAP PDU payload from the latest outbound ACL packet for a given CID
bool extract_last_tx_l2cap(const MockHciTransport& tr, uint16_t expected_cid,
                           std::vector<uint8_t>& out) {
    for (size_t i = tr.tx_acls.size(); i > 0; --i) {
        const auto& acl = tr.tx_acls[i - 1];
        if (acl.size() < 8) continue;
        const uint16_t l2_len = rd_le16(acl.data() + 4);
        const uint16_t cid = rd_le16(acl.data() + 6);
        if (cid == expected_cid && acl.size() >= 8u + l2_len) {
            out.assign(acl.begin() + 8, acl.begin() + 8 + l2_len);
            return true;
        }
    }
    return false;
}

// Helper: complete outgoing L2CAP dynamic channel open on mock side
void mock_accept_l2cap_open(MockHciTransport& tr, bt::Hci& hci, uint16_t handle,
                            uint16_t remote_cid, uint16_t remote_mtu = 672) {
    std::vector<uint8_t> sig;
    CHECK(extract_last_tx_l2cap(tr, bt::kCidL2capSig, sig));
    CHECK(sig.size() >= 8 && sig[0] == bt::kL2capConnReq);
    const uint8_t req_id = sig[1];
    const uint16_t scid = rd_le16(sig.data() + 6);

    // Send ConnRsp (Success)
    std::vector<uint8_t> crsp(8, 0);
    wr_le16(crsp.data() + 0, remote_cid);
    wr_le16(crsp.data() + 2, scid);
    wr_le16(crsp.data() + 4, 0x0000); // Success
    wr_le16(crsp.data() + 6, 0x0000);
    tr.push_l2cap_sig_rx(handle, bt::kL2capConnRsp, req_id, crsp);
    hci.poll(110);

    // Expect local ConfigReq
    CHECK(extract_last_tx_l2cap(tr, bt::kCidL2capSig, sig));
    CHECK(sig.size() >= 8 && sig[0] == bt::kL2capConfigReq);
    const uint8_t cfg_id = sig[1];

    // Send ConfigRsp (Success) for local ConfigReq
    std::vector<uint8_t> cfgrsp(6, 0);
    wr_le16(cfgrsp.data() + 0, scid);
    wr_le16(cfgrsp.data() + 2, 0x0000); // flags
    wr_le16(cfgrsp.data() + 4, 0x0000); // result: success
    tr.push_l2cap_sig_rx(handle, bt::kL2capConfigRsp, cfg_id, cfgrsp);

    // Send remote ConfigReq with MTU option
    std::vector<uint8_t> rcfg(8, 0);
    wr_le16(rcfg.data() + 0, scid);
    wr_le16(rcfg.data() + 2, 0x0000);
    rcfg[4] = 0x01; // Option: MTU
    rcfg[5] = 0x02; // Len: 2
    wr_le16(rcfg.data() + 6, remote_mtu);
    tr.push_l2cap_sig_rx(handle, bt::kL2capConfigReq, 0x55, rcfg);
    hci.poll(120);
}

// ============================================================================
// Test 1: HCI Init + Classic Inquiry/EIR + BLE Advertising Discovery
// ============================================================================
void test_hci_init_and_discovery() {
    MockHciTransport tr;
    bt::Hci hci(&tr);

    bool ready_fired = false;
    int found_count = 0;
    bt::Hci::Callbacks cb{};
    cb.ctx = &ready_fired;
    cb.on_ready = [](void* ctx) { *static_cast<bool*>(ctx) = true; };
    hci.set_callbacks(cb);

    init_hci(tr, hci);
    CHECK(hci.is_ready());
    CHECK(ready_fired);
    CHECK(hci.local_addr() == tr.mock_local_addr);
    CHECK(hci.acl_mtu() == 512);
    CHECK(hci.le_supported());
    CHECK(hci.le_acl_mtu() == 251);
    CHECK(hci.manufacturer() == 0x000Fu);

    // Classic Inquiry + Extended Inquiry Result (EIR with Name + A2DP Sink 0x110B + HID 0x1124)
    CHECK(hci.start_inquiry(8, 0));
    CHECK(tr.has_cmd(bt::kHciOpInquiry));

    bt::BdAddr speaker_addr = {{0x01, 0x02, 0x03, 0x04, 0x05, 0xAA}};
    std::vector<uint8_t> eir(2 + 1 + 14 + 240, 0);
    eir[0] = bt::kHciEvtExtendedInquiryResult;
    eir[1] = static_cast<uint8_t>(eir.size() - 2);
    eir[2] = 1; // num_responses
    std::memcpy(eir.data() + 3, speaker_addr.b, 6);
    eir[9] = 1; // page_scan_rep_mode
    eir[10] = 0;
    eir[11] = 0x14; eir[12] = 0x04; eir[13] = 0x24; // CoD: Audio/Headphones
    eir[14] = 0; eir[15] = 0; // clock offset
    eir[16] = static_cast<uint8_t>(-48); // RSSI = -48 dBm
    // EIR AD structures at offset 17:
    // Complete Local Name (0x09): "KrnlSpeaker" (11 bytes)
    size_t p = 17;
    eir[p++] = 12;
    eir[p++] = 0x09;
    std::memcpy(eir.data() + p, "KrnlSpeaker", 11);
    p += 11;
    // Complete list of 16-bit Service Class UUIDs (0x03): 0x110B (A2DP Sink), 0x1124 (HID)
    eir[p++] = 5;
    eir[p++] = 0x03;
    wr_le16(eir.data() + p, bt::kUuidSdpAudioSink); p += 2;
    wr_le16(eir.data() + p, bt::kUuidSdpHid); p += 2;

    tr.rx_events.push_back(std::move(eir));
    hci.poll(200);

    const bt::DeviceInfo* dev = hci.find_device(speaker_addr);
    CHECK(dev != nullptr);
    if (dev) {
        CHECK(dev->link_type == bt::LinkType::kBrEdr);
        CHECK(dev->rssi == -48);
        CHECK(dev->has_a2dp_sink);
        CHECK(dev->has_hid);
        CHECK(std::strcmp(dev->name, "KrnlSpeaker") == 0);
        ++found_count;
    }

    // BLE Scan + Advertising Report (HOGP Keyboard)
    CHECK(hci.start_le_scan());
    hci.poll(210); // processes SetScanParameters complete -> triggers SetScanEnable
    hci.poll(220);
    CHECK(tr.has_cmd(bt::kHciOpLeSetScanParameters));
    CHECK(tr.has_cmd(bt::kHciOpLeSetScanEnable));

    bt::BdAddr kbd_addr = {{0x10, 0x20, 0x30, 0x40, 0x50, 0xBB}};
    std::vector<uint8_t> adv_data;
    // AD: Complete Local Name "BleKey"
    adv_data.push_back(7);
    adv_data.push_back(0x09);
    for (char c : std::string_view("BleKey")) adv_data.push_back(static_cast<uint8_t>(c));
    // AD: 16-bit UUID 0x1812 (HOGP)
    adv_data.push_back(3);
    adv_data.push_back(0x03);
    adv_data.push_back(0x12);
    adv_data.push_back(0x18);
    // AD: Appearance 0x03C1 (Keyboard)
    adv_data.push_back(3);
    adv_data.push_back(0x19);
    adv_data.push_back(0xC1);
    adv_data.push_back(0x03);

    std::vector<uint8_t> le_evt;
    le_evt.push_back(bt::kHciEvtLeMeta);
    le_evt.push_back(static_cast<uint8_t>(2 + 1 + 1 + 6 + 1 + adv_data.size() + 1));
    le_evt.push_back(bt::kHciLeSubevtAdvReport);
    le_evt.push_back(1); // num_reports
    le_evt.push_back(0x00); // ADV_IND
    le_evt.push_back(static_cast<uint8_t>(bt::AddrType::kRandom));
    le_evt.insert(le_evt.end(), kbd_addr.b, kbd_addr.b + 6);
    le_evt.push_back(static_cast<uint8_t>(adv_data.size()));
    le_evt.insert(le_evt.end(), adv_data.begin(), adv_data.end());
    le_evt.push_back(static_cast<uint8_t>(-62)); // RSSI

    tr.rx_events.push_back(std::move(le_evt));
    hci.poll(230);

    const bt::DeviceInfo* le_dev = hci.find_device(kbd_addr);
    CHECK(le_dev != nullptr);
    if (le_dev) {
        CHECK(le_dev->link_type == bt::LinkType::kLe);
        CHECK(le_dev->addr_type == bt::AddrType::kRandom);
        CHECK(le_dev->rssi == -62);
        CHECK(le_dev->has_hid);
        CHECK(le_dev->appearance == 0x03C1u);
        CHECK(std::strcmp(le_dev->name, "BleKey") == 0);
        ++found_count;
    }
    CHECK(found_count == 2);
}

// ============================================================================
// Test 2: L2CAP Signaling + ACL Fragmentation & Reassembly
// ============================================================================
void test_l2cap_and_acl_frag() {
    MockHciTransport tr;
    tr.mock_acl_mtu = 32; // Force multi-fragment ACL TX!
    bt::Hci hci(&tr);
    bt::L2cap l2cap(&hci);

    init_hci(tr, hci);
    CHECK(hci.acl_mtu() == 32);

    bt::BdAddr peer = {{0x11, 0x22, 0x33, 0x44, 0x55, 0x66}};
    inject_classic_conn(tr, hci, 0x0040, peer);

    struct ChanState {
        bool opened = false;
        uint16_t local_cid = 0;
        uint16_t remote_mtu = 0;
        std::vector<uint8_t> rx_data;
    } st;

    bt::L2capCallbacks cb{};
    cb.ctx = &st;
    cb.on_open = [](void* ctx, uint16_t lcid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t rmtu) {
        auto* s = static_cast<ChanState*>(ctx);
        s->opened = true;
        s->local_cid = lcid;
        s->remote_mtu = rmtu;
    };
    cb.on_data = [](void* ctx, uint16_t /*lcid*/, const uint8_t* data, size_t len) {
        auto* s = static_cast<ChanState*>(ctx);
        s->rx_data.assign(data, data + len);
    };

    const uint16_t lcid = l2cap.connect(0x0040, bt::kPsmAvdtp, 672, cb);
    CHECK(lcid >= bt::L2cap::kBaseDynCid);
    mock_accept_l2cap_open(tr, hci, 0x0040, 0x0077, 800);
    CHECK(st.opened);
    CHECK(st.local_cid == lcid);
    CHECK(st.remote_mtu == 800);

    // Test outbound ACL fragmentation: 80-byte L2CAP payload -> 84-byte PDU -> 3 ACL fragments (32+32+20)
    tr.tx_acls.clear();
    std::vector<uint8_t> big_tx(80);
    for (size_t i = 0; i < big_tx.size(); ++i) big_tx[i] = static_cast<uint8_t>(i * 3u + 1u);
    CHECK(l2cap.send(lcid, big_tx.data(), big_tx.size()));
    CHECK(tr.tx_acls.size() == 3);
    if (tr.tx_acls.size() == 3) {
        const uint16_t pb0 = (rd_le16(tr.tx_acls[0].data()) >> 12) & 0x3u;
        const uint16_t pb1 = (rd_le16(tr.tx_acls[1].data()) >> 12) & 0x3u;
        const uint16_t pb2 = (rd_le16(tr.tx_acls[2].data()) >> 12) & 0x3u;
        CHECK(pb0 == 0u || pb0 == 2u); // First fragment
        CHECK(pb1 == 1u);              // Continuing fragment
        CHECK(pb2 == 1u);              // Continuing fragment
        CHECK(rd_le16(tr.tx_acls[0].data() + 2) == 32);
        CHECK(rd_le16(tr.tx_acls[1].data() + 2) == 32);
        CHECK(rd_le16(tr.tx_acls[2].data() + 2) == 20);
    }

    // Test inbound ACL reassembly across 4 fragments of 17 bytes each
    std::vector<uint8_t> big_rx(64);
    for (size_t i = 0; i < big_rx.size(); ++i) big_rx[i] = static_cast<uint8_t>(0xA0u ^ i);
    tr.push_l2cap_rx(0x0040, lcid, big_rx, 17);
    for (int i = 0; i < 6; ++i) hci.poll(150);
    CHECK(st.rx_data == big_rx);
}

// ============================================================================
// Test 3: Classic SSP + Bond Store + BLE SMP (c1/s1 vectors + full LE pairing)
// ============================================================================
void test_security_classic_and_ble_smp() {
    // 3a. Bluetooth Core Spec Vol 3 Part H Appendix D.1 & D.2 official c1 & s1 test vectors
    // Spec values are given MSB-first; smp_c1/smp_s1 take wire little-endian order (LSB at index 0).
    {
        const uint8_t k_be[16] = {0};
        const uint8_t r_be[16] = {
            0x57, 0x83, 0xD5, 0x21, 0x56, 0xAD, 0x6F, 0x0E,
            0x63, 0x88, 0x27, 0x4E, 0xC6, 0x70, 0x2E, 0xE0
        };
        const uint8_t preq_be[7] = {0x07, 0x07, 0x10, 0x00, 0x00, 0x01, 0x01};
        const uint8_t pres_be[7] = {0x05, 0x00, 0x08, 0x00, 0x00, 0x03, 0x02};
        const uint8_t ia_be[6]   = {0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6};
        const uint8_t ra_be[6]   = {0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6};
        const uint8_t exp_c1_be[16] = {
            0x1E, 0x1E, 0x3F, 0xEF, 0x87, 0x89, 0x88, 0xEA,
            0xD2, 0xA7, 0x4D, 0xC5, 0xBE, 0xF1, 0x3B, 0x86
        };

        uint8_t k[16], r[16], preq[7], pres[7], ia[6], ra[6], got[16], got_be[16];
        rev16(k_be, k);
        rev16(r_be, r);
        for (int i = 0; i < 7; ++i) { preq[i] = preq_be[6 - i]; pres[i] = pres_be[6 - i]; }
        for (int i = 0; i < 6; ++i) { ia[i] = ia_be[5 - i]; ra[i] = ra_be[5 - i]; }

        bt::smp_c1(k, r, preq, pres, 0x01, ia, 0x00, ra, got);
        rev16(got, got_be);
        CHECK(std::memcmp(got_be, exp_c1_be, 16) == 0);
    }
    {
        const uint8_t k_be[16] = {0};
        const uint8_t r1_be[16] = {
            0x00, 0x0F, 0x0E, 0x0D, 0x0C, 0x0B, 0x0A, 0x09,
            0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88
        };
        const uint8_t r2_be[16] = {
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
            0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00
        };
        const uint8_t exp_s1_be[16] = {
            0x9A, 0x1F, 0xE1, 0xF0, 0xE8, 0xB0, 0xF4, 0x9B,
            0x5B, 0x42, 0x16, 0xAE, 0x79, 0x6D, 0xA0, 0x62
        };

        uint8_t k[16], r1[16], r2[16], got[16], got_be[16];
        rev16(k_be, k);
        rev16(r1_be, r1);
        rev16(r2_be, r2);
        bt::smp_s1(k, r1, r2, got);
        rev16(got, got_be);
        CHECK(std::memcmp(got_be, exp_s1_be, 16) == 0);
    }

    // 3b. Classic SSP + Bond Store
    MockHciTransport tr;
    bt::Hci hci(&tr);
    bt::L2cap l2cap(&hci);
    bt::SmpManager smp;
    smp.attach(&hci, &l2cap);
    init_hci(tr, hci);

    const bt::BdAddr classic_peer = {{0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01}};
    // IO Capability Request -> expects IoCapReqReply
    {
        std::vector<uint8_t> evt = {bt::kHciEvtIoCapRequest, 6};
        evt.insert(evt.end(), classic_peer.b, classic_peer.b + 6);
        tr.rx_events.push_back(std::move(evt));
        hci.poll(200);
        CHECK(tr.has_cmd(bt::kHciOpIoCapReqReply));
    }
    // User Confirmation Request -> expects UserConfirmReqReply
    {
        std::vector<uint8_t> evt = {bt::kHciEvtUserConfirmRequest, 10};
        evt.insert(evt.end(), classic_peer.b, classic_peer.b + 6);
        evt.push_back(0x39); evt.push_back(0x30); evt.push_back(0x00); evt.push_back(0x00);
        tr.rx_events.push_back(std::move(evt));
        hci.poll(210);
        CHECK(tr.has_cmd(bt::kHciOpUserConfirmReqReply));
    }
    // Link Key Notification -> stores Classic bond
    const uint8_t classic_key[16] = {
        0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80,
        0x90, 0xA0, 0xB0, 0xC0, 0xD0, 0xE0, 0xF0, 0x01
    };
    {
        std::vector<uint8_t> evt = {bt::kHciEvtLinkKeyNotification, 23};
        evt.insert(evt.end(), classic_peer.b, classic_peer.b + 6);
        evt.insert(evt.end(), classic_key, classic_key + 16);
        evt.push_back(0x04); // Unauthenticated Combination Key
        tr.rx_events.push_back(std::move(evt));
        hci.poll(220);
        const bt::SmpManager::Bond* b = smp.find_bond(classic_peer, false);
        CHECK(b != nullptr);
        if (b) CHECK(std::memcmp(b->key, classic_key, 16) == 0);
    }
    // Link Key Request -> replies with stored key
    {
        std::vector<uint8_t> evt = {bt::kHciEvtLinkKeyRequest, 6};
        evt.insert(evt.end(), classic_peer.b, classic_peer.b + 6);
        tr.rx_events.push_back(std::move(evt));
        hci.poll(230);
        const auto* cmd = tr.last_cmd(bt::kHciOpLinkKeyReqReply);
        CHECK(cmd != nullptr);
        if (cmd && cmd->size() >= 3 + 6 + 16) {
            CHECK(std::memcmp(cmd->data() + 9, classic_key, 16) == 0);
        }
    }

    // 3c. Full BLE Legacy Just-Works SMP Pairing -> LTK Bond
    const bt::BdAddr le_peer = {{0x01, 0x02, 0x03, 0x04, 0x05, 0xCC}};
    inject_le_conn(tr, hci, 0x0041, le_peer, bt::AddrType::kRandom);

    bool pair_cb_ok = false;
    smp.set_pair_callback([](void* ctx, uint16_t /*h*/, const bt::BdAddr& /*p*/, bool ok) {
        *static_cast<bool*>(ctx) = ok;
    }, &pair_cb_ok);

    tr.tx_acls.clear();
    uint8_t fill = 0; // 0: no random numbers yet
    CHECK(!smp.pair_le(0x0041, hci.local_addr(), le_peer, bt::AddrType::kRandom));
    smp.set_random([](void* ctx, uint8_t* out, size_t len) {
        const uint8_t first = *static_cast<uint8_t*>(ctx);
        for (size_t i = 0; first && i < len; ++i) out[i] = static_cast<uint8_t>(first + i);
        return first != 0;
    }, &fill);
    CHECK(!smp.pair_le(0x0041, hci.local_addr(), le_peer, bt::AddrType::kRandom));
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kIdle && tr.tx_acls.empty());
    fill = 0x31;
    CHECK(smp.pair_le(0x0041, hci.local_addr(), le_peer, bt::AddrType::kRandom));
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kWaitPairingRsp);

    std::vector<uint8_t> preq;
    CHECK(extract_last_tx_l2cap(tr, bt::kCidSmp, preq));
    CHECK(preq.size() == 7 && preq[0] == bt::kSmpPairingReq);

    // Responder sends PairingRsp
    const std::vector<uint8_t> pres = {
        bt::kSmpPairingRsp, 0x03, 0x00, 0x01, 0x10, 0x01, 0x01
    };
    tr.push_l2cap_rx(0x0041, bt::kCidSmp, pres);
    hci.poll(240);
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kWaitConfirm);

    // Initiator sent Mconfirm; responder now sends Sconfirm computed with smp_c1
    const uint8_t tk[16] = {0};
    const uint8_t srand_val[16] = {
        0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
        0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x42
    };
    uint8_t sconfirm[16]{};
    bt::smp_c1(tk, srand_val, preq.data(), pres.data(),
               0, hci.local_addr().b, 1, le_peer.b, sconfirm);

    std::vector<uint8_t> cfm_pdu = {bt::kSmpPairingConfirm};
    cfm_pdu.insert(cfm_pdu.end(), sconfirm, sconfirm + 16);
    tr.push_l2cap_rx(0x0041, bt::kCidSmp, cfm_pdu);
    hci.poll(250);
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kWaitRandom);

    // Initiator sent Mrand; capture it to verify STK
    std::vector<uint8_t> mrand_pdu;
    CHECK(extract_last_tx_l2cap(tr, bt::kCidSmp, mrand_pdu));
    CHECK(mrand_pdu.size() == 17 && mrand_pdu[0] == bt::kSmpPairingRandom);
    CHECK(mrand_pdu.size() == 17 && mrand_pdu[1] == 0x31 && mrand_pdu[16] == 0x40);

    // Responder sends Srand
    std::vector<uint8_t> srand_pdu = {bt::kSmpPairingRandom};
    srand_pdu.insert(srand_pdu.end(), srand_val, srand_val + 16);
    tr.push_l2cap_rx(0x0041, bt::kCidSmp, srand_pdu);
    hci.poll(260);
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kWaitEncrypt);

    // Verify HCI LE Start Encryption was sent with expected STK = s1(tk, srand, mrand)
    const auto* enc_cmd = tr.last_cmd(bt::kHciOpLeStartEncryption);
    CHECK(enc_cmd != nullptr);
    if (enc_cmd && enc_cmd->size() >= 3 + 2 + 8 + 2 + 16) {
        uint8_t expected_stk[16]{};
        bt::smp_s1(tk, srand_val, mrand_pdu.data() + 1, expected_stk);
        CHECK(std::memcmp(enc_cmd->data() + 15, expected_stk, 16) == 0);
    }

    // Controller sends Encryption Change (enabled=1)
    std::vector<uint8_t> enc_evt = {bt::kHciEvtEncryptionChange, 4, 0x00, 0x41, 0x00, 0x01};
    tr.rx_events.push_back(std::move(enc_evt));
    hci.poll(270);
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kWaitKeyDist);

    // Responder distributes LTK (EncryptionInformation) + EDIV/Rand (MasterIdentification)
    const uint8_t ltk[16] = {
        0xFE, 0xDC, 0xBA, 0x98, 0x76, 0x54, 0x32, 0x10,
        0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF
    };
    std::vector<uint8_t> enc_info = {bt::kSmpEncryptionInfo};
    enc_info.insert(enc_info.end(), ltk, ltk + 16);
    tr.push_l2cap_rx(0x0041, bt::kCidSmp, enc_info);

    const uint8_t ediv_rand[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    std::vector<uint8_t> master_id = {bt::kSmpMasterIdent, 0x34, 0x12}; // EDIV=0x1234
    master_id.insert(master_id.end(), ediv_rand, ediv_rand + 8);
    tr.push_l2cap_rx(0x0041, bt::kCidSmp, master_id);
    hci.poll(280);

    CHECK(smp.le_state() == bt::SmpManager::LePairState::kDone);
    CHECK(pair_cb_ok);
    const bt::SmpManager::Bond* le_bond = smp.find_bond(le_peer, true);
    CHECK(le_bond != nullptr);
    if (le_bond) {
        CHECK(std::memcmp(le_bond->key, ltk, 16) == 0);
        CHECK(le_bond->ediv == 0x1234u);
        CHECK(std::memcmp(le_bond->rand, ediv_rand, 8) == 0);
    }

    // A disconnect cancels the in-memory session, not the persistent bond.
    tr.rx_events.push_back({bt::kHciEvtDisconnComplete, 4, 0x00, 0x41, 0x00, 0x16});
    hci.poll(290);
    CHECK(smp.le_state() == bt::SmpManager::LePairState::kIdle);
    inject_le_conn(tr, hci, 0x0041, le_peer, bt::AddrType::kRandom);
    CHECK(smp.encrypt_le_bonded(0x0041, le_peer));
    const bt::BdAddr other_peer = {{0x09, 0x09, 0x09, 0x09, 0x09, 0x09}};
    inject_le_conn(tr, hci, 0x0041, other_peer, bt::AddrType::kRandom);
    CHECK(!smp.encrypt_le_bonded(0x0041, le_peer));
}

// ============================================================================
// Test 4: Classic SDP (HID & A2DP Sink) & BLE GATT (Discovery + CCCD + Notify)
// ============================================================================
void test_sdp_and_gatt() {
    MockHciTransport tr;
    bt::Hci hci(&tr);
    bt::L2cap l2cap(&hci);
    bt::SdpClient sdp(&l2cap);
    bt::GattClient gatt(&l2cap);
    init_hci(tr, hci);

    const bt::BdAddr peer = {{0x21, 0x22, 0x23, 0x24, 0x25, 0x26}};
    inject_classic_conn(tr, hci, 0x0040, peer);

    // 4a. Classic SDP HID Query
    bt::SdpResult hid_res{};
    bool sdp_done = false;
    struct SdpCtx { bt::SdpResult* res; bool* done; } sctx{&hid_res, &sdp_done};

    CHECK(sdp.query_service(0x0040, bt::kUuidSdpHid,
        [](void* ctx, uint16_t /*h*/, const bt::SdpResult& r) {
            auto* c = static_cast<SdpCtx*>(ctx);
            *c->res = r;
            *c->done = true;
        }, &sctx));
    mock_accept_l2cap_open(tr, hci, 0x0040, 0x0081);

    // Capture SDP ServiceSearchAttributeRequest on remote_cid 0x0081
    std::vector<uint8_t> sdp_req;
    CHECK(extract_last_tx_l2cap(tr, 0x0081, sdp_req));
    CHECK(sdp_req.size() >= 5 && sdp_req[0] == bt::kSdpServiceSearchAttrReq);
    const uint16_t tx_id = static_cast<uint16_t>((sdp_req[1] << 8) | sdp_req[2]);

    // Build SDP ServiceSearchAttributeResponse with HID record:
    //   Attr 0x0004 (ProtocolDescriptorList): L2CAP PSM 0x0011
    //   Attr 0x000D (AdditionalProtocolDescriptorLists): L2CAP PSM 0x0013
    //   Attr 0x0009 (ProfileDescriptorList): UUID 0x1124, version 0x0100
    //   Attr 0x0206 (HIDDescriptorList): { { 0x22, "\x05\x01\x09\x06" } }
    const std::vector<uint8_t> rec_inner = {
        // Attr 0x0004: ProtocolDescriptorList
        0x09, 0x00, 0x04,
        0x35, 0x08, // DES len 8
            0x35, 0x06, // DES len 6: { UUID16(0x0100=L2CAP), UINT16(0x0011) }
                0x19, 0x01, 0x00,
                0x09, 0x00, 0x11,
        // Attr 0x000D: AdditionalProtocolDescriptorLists
        0x09, 0x00, 0x0D,
        0x35, 0x0A, // DES len 10
            0x35, 0x08, // DES len 8
                0x35, 0x06,
                    0x19, 0x01, 0x00,
                    0x09, 0x00, 0x13,
        // Attr 0x0009: ProfileDescriptorList
        0x09, 0x00, 0x09,
        0x35, 0x08,
            0x35, 0x06,
                0x19, 0x11, 0x24,
                0x09, 0x01, 0x00,
        // Attr 0x0206: HIDDescriptorList
        0x09, 0x02, 0x06,
        0x35, 0x0A,
            0x35, 0x08,
                0x08, 0x22,             // Report descriptor type
                0x25, 0x04, 0x05, 0x01, 0x09, 0x06 // 4-byte descriptor
    };
    std::vector<uint8_t> attr_lists;
    attr_lists.push_back(0x35);
    attr_lists.push_back(static_cast<uint8_t>(2 + rec_inner.size()));
    attr_lists.push_back(0x35);
    attr_lists.push_back(static_cast<uint8_t>(rec_inner.size()));
    attr_lists.insert(attr_lists.end(), rec_inner.begin(), rec_inner.end());

    std::vector<uint8_t> sdp_rsp(5 + 2 + attr_lists.size() + 1, 0);
    sdp_rsp[0] = bt::kSdpServiceSearchAttrRsp;
    wr_be16(sdp_rsp.data() + 1, tx_id);
    wr_be16(sdp_rsp.data() + 3, static_cast<uint16_t>(2 + attr_lists.size() + 1));
    wr_be16(sdp_rsp.data() + 5, static_cast<uint16_t>(attr_lists.size()));
    std::memcpy(sdp_rsp.data() + 7, attr_lists.data(), attr_lists.size());
    sdp_rsp.back() = 0; // continuation_state_len = 0

    // Local CID of SDP channel is 0x0040 (first dynamic CID allocated)
    tr.push_l2cap_rx(0x0040, bt::L2cap::kBaseDynCid, sdp_rsp);
    hci.poll(300);

    CHECK(sdp_done);
    CHECK(hid_res.success);
    CHECK(hid_res.protocol_psm == bt::kPsmHidCtrl);
    CHECK(hid_res.additional_psm == bt::kPsmHidIntr);
    CHECK(hid_res.profile_version == 0x0100u);
    CHECK(hid_res.hid_descriptor_len == 4);

    // 4b. Classic SDP A2DP Sink record parsing
    const std::vector<uint8_t> a2dp_rec = {
        0x35, 0x16,
            0x35, 0x14,
                0x09, 0x00, 0x04,
                0x35, 0x08,
                    0x35, 0x06,
                        0x19, 0x01, 0x00,
                        0x09, 0x00, 0x19, // AVDTP PSM
                0x09, 0x00, 0x09,
                0x35, 0x08,
                    0x35, 0x06,
                        0x19, 0x11, 0x0D, // A2DP Profile
                        0x09, 0x01, 0x03  // v1.3
    };
    // Fix outer DES lengths
    std::vector<uint8_t> a2dp_des = a2dp_rec;
    a2dp_des[1] = static_cast<uint8_t>(a2dp_des.size() - 2);
    a2dp_des[3] = static_cast<uint8_t>(a2dp_des.size() - 4);
    bt::SdpResult a2dp_res{};
    bt::SdpClient::parse_service_records(a2dp_des.data(), a2dp_des.size(), a2dp_res);
    CHECK(a2dp_res.protocol_psm == bt::kPsmAvdtp);
    CHECK(a2dp_res.profile_version == 0x0103u);

    // 4c. BLE GATT Service/Char/Descriptor Discovery + CCCD Write + Notification
    const bt::BdAddr le_peer = {{0x31, 0x32, 0x33, 0x34, 0x35, 0x36}};
    inject_le_conn(tr, hci, 0x0041, le_peer, bt::AddrType::kPublic);

    uint16_t found_svc_start = 0, found_svc_end = 0;
    struct SvcOut { uint16_t* s; uint16_t* e; } sout{&found_svc_start, &found_svc_end};
    CHECK(gatt.discover_primary_services(0x0041,
        [](void* ctx, uint16_t /*h*/, const bt::GattService* svcs, size_t n, bool ok) {
            auto* o = static_cast<SvcOut*>(ctx);
            if (ok && n >= 1 && svcs[0].uuid16 == bt::kUuidGattHidSvc) {
                *o->s = svcs[0].start_handle;
                *o->e = svcs[0].end_handle;
            }
        }, &sout));
    // Respond with ReadByGroupTypeRsp (entry len 6: start=0x0010, end=0x0020, uuid=0x1812)
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttReadByGroupTypeRsp, 6,
        0x10, 0x00, 0x20, 0x00, 0x12, 0x18
    });
    hci.poll(310);
    // Next paginated request gets AttrNotFound -> finishes service discovery
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttErrorRsp, bt::kAttReadByGroupTypeReq, 0x21, 0x00, bt::kAttErrAttrNotFound
    });
    hci.poll(320);
    CHECK(found_svc_start == 0x0010u && found_svc_end == 0x0020u);

    // Discover characteristics
    uint16_t kbd_val_handle = 0;
    CHECK(gatt.discover_characteristics(0x0041, 0x0010, 0x0020,
        [](void* ctx, uint16_t /*h*/, const bt::GattCharacteristic* chars, size_t n, bool ok) {
            if (ok && n >= 1 && chars[0].uuid16 == bt::kUuidGattBootKbd) {
                *static_cast<uint16_t*>(ctx) = chars[0].value_handle;
            }
        }, &kbd_val_handle));
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttReadByTypeRsp, 7,
        0x11, 0x00, 0x12, 0x12, 0x00, 0x22, 0x2A // decl=0x0011, props=0x12, val=0x0012, uuid=0x2A22
    });
    hci.poll(330);
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttErrorRsp, bt::kAttReadByTypeReq, 0x12, 0x00, bt::kAttErrAttrNotFound
    });
    hci.poll(340);
    CHECK(kbd_val_handle == 0x0012u);

    // Discover descriptors (CCCD 0x2902 at handle 0x0013)
    uint16_t cccd_handle = 0;
    CHECK(gatt.discover_descriptors(0x0041, 0x0010, 0x0020,
        [](void* ctx, uint16_t /*h*/, const bt::GattDescriptor* descs, size_t n, bool ok) {
            if (ok && n >= 1 && descs[0].uuid16 == bt::kUuidGattCccd) {
                *static_cast<uint16_t*>(ctx) = descs[0].handle;
            }
        }, &cccd_handle));
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttFindInfoRsp, 0x01, // format 1: 16-bit UUID
        0x13, 0x00, 0x02, 0x29     // handle=0x0013, uuid=0x2902
    });
    hci.poll(350);
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttErrorRsp, bt::kAttFindInfoReq, 0x14, 0x00, bt::kAttErrAttrNotFound
    });
    hci.poll(360);
    CHECK(cccd_handle == 0x0013u);

    // Write CCCD = 0x0001
    bool write_ok = false;
    const uint8_t cccd_en[2] = {0x01, 0x00};
    CHECK(gatt.write_handle(0x0041, cccd_handle, cccd_en, 2,
        [](void* ctx, uint16_t /*h*/, uint16_t /*attr*/, bool ok) {
            *static_cast<bool*>(ctx) = ok;
        }, &write_ok));
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {bt::kAttWriteRsp});
    hci.poll(370);
    CHECK(write_ok);

    // Receive ATT Handle Value Notification
    std::vector<uint8_t> notif_data;
    gatt.set_notification_callback([](void* ctx, uint16_t /*h*/, uint16_t attr,
                                      const uint8_t* data, size_t len) {
        if (attr == 0x0012u) static_cast<std::vector<uint8_t>*>(ctx)->assign(data, data + len);
    }, &notif_data);
    tr.push_l2cap_rx(0x0041, bt::kCidAtt, {
        bt::kAttHandleValueNotif, 0x12, 0x00,
        0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00
    });
    hci.poll(380);
    CHECK(notif_data.size() == 8 && notif_data[0] == 0x02 && notif_data[2] == 0x04);
}

// ============================================================================
// Test 5: Classic HID & BLE HOGP Keyboard/Mouse Event Decoding
// ============================================================================
void test_hid_classic_and_hogp() {
    std::vector<bt::HidInputEvent> events;
    std::vector<uint8_t> last_ctrl;
    bt::HidHost hid;

    struct HidCtx {
        std::vector<bt::HidInputEvent>* evs;
        std::vector<uint8_t>* ctrl;
    } hctx{&events, &last_ctrl};

    bt::HidCallbacks cb{};
    cb.ctx = &hctx;
    cb.send_ctrl = [](void* ctx, const uint8_t* data, size_t len) -> bool {
        static_cast<HidCtx*>(ctx)->ctrl->assign(data, data + len);
        return true;
    };
    cb.on_event = [](void* ctx, const bt::HidInputEvent& ev) {
        static_cast<HidCtx*>(ctx)->evs->push_back(ev);
    };
    hid.set_callbacks(cb);

    // Classic HID SetProtocol(Boot) + Handshake
    CHECK(hid.set_protocol(bt::HidProtocol::kBoot));
    CHECK(last_ctrl.size() == 1 && last_ctrl[0] == bt::kHidThdrSetProtoBoot);
    const uint8_t hs_ok[1] = {0x00};
    hid.on_l2cap_ctrl(hs_ok, 1);
    CHECK(hid.last_handshake() == bt::HidHandshake::kSuccessful);

    // Classic HID Boot Keyboard report (0xA1 + 8 bytes: LShift + 'A', then release)
    const uint8_t kbd_down[9] = {bt::kHidThdrDataInput, 0x02, 0x00, 0x04, 0, 0, 0, 0, 0};
    const uint8_t kbd_up[9]   = {bt::kHidThdrDataInput, 0x00, 0x00, 0x00, 0, 0, 0, 0, 0};
    hid.on_l2cap_intr(kbd_down, sizeof(kbd_down));
    CHECK(events.size() == 2);
    if (events.size() == 2) {
        CHECK(events[0].kind == bt::HidEventKind::kKey && events[0].keycode == 0xE1 && events[0].pressed);
        CHECK(events[1].kind == bt::HidEventKind::kKey && events[1].keycode == 0x04 && events[1].pressed);
    }
    events.clear();
    hid.on_l2cap_intr(kbd_up, sizeof(kbd_up));
    CHECK(events.size() == 2);
    if (events.size() == 2) {
        CHECK(!events[0].pressed && !events[1].pressed);
    }

    // Classic HID Boot Mouse report (0xA1 + 3 bytes: left button + dx=12, dy=-7)
    events.clear();
    const uint8_t mouse_pkt[4] = {bt::kHidThdrDataInput, 0x01, 12, static_cast<uint8_t>(-7)};
    hid.on_l2cap_intr(mouse_pkt, sizeof(mouse_pkt));
    CHECK(events.size() == 1);
    if (events.size() == 1) {
        CHECK(events[0].kind == bt::HidEventKind::kMouse);
        CHECK(events[0].buttons == 0x01 && events[0].dx == 12 && events[0].dy == -7);
    }

    // BLE HOGP notifications (no 0xA1 prefix)
    hid.reset();
    hid.set_gatt_boot_kbd_handle(0x0012);
    hid.set_gatt_boot_mouse_handle(0x0015);
    events.clear();
    const uint8_t hogp_kbd[8] = {0x00, 0x00, 0x05, 0, 0, 0, 0, 0}; // 'B'
    hid.on_gatt_notification(0x0012, hogp_kbd, sizeof(hogp_kbd));
    CHECK(events.size() == 1 && events[0].kind == bt::HidEventKind::kKey &&
          events[0].keycode == 0x05 && events[0].pressed);

    events.clear();
    const uint8_t hogp_mouse[4] = {0x02, static_cast<uint8_t>(-5), 9, 1}; // Right btn, wheel=+1
    hid.on_gatt_notification(0x0015, hogp_mouse, sizeof(hogp_mouse));
    CHECK(events.size() == 1 && events[0].kind == bt::HidEventKind::kMouse &&
          events[0].buttons == 0x02 && events[0].dx == -5 && events[0].dy == 9 && events[0].wheel == 1);
}

// ============================================================================
// Test 6: SBC Encoder (Syncword, CRC-8, Frame Length) + A2DP/AVDTP 1.3 + RTP
// ============================================================================
uint8_t verify_sbc_crc8(const uint8_t* frame, const bt::SbcConfig& cfg) {
    uint8_t crc = 0x0Fu;
    auto feed_bit = [&](uint8_t bit) {
        const bool xp = (((crc & 0x80u) != 0u) ^ (bit != 0u));
        crc = static_cast<uint8_t>((crc << 1) ^ (xp ? 0x1Du : 0x00u));
    };
    auto feed_byte = [&](uint8_t b) {
        for (int i = 7; i >= 0; --i) feed_bit(static_cast<uint8_t>((b >> i) & 1u));
    };
    // Bytes 1 & 2 (header without syncword and without CRC byte)
    feed_byte(frame[1]);
    feed_byte(frame[2]);
    // Following byte 3: join bits (if JointStereo: subbands bits) + scale factors (nch * subbands * 4 bits)
    const int nch = bt::sbc_channels(cfg);
    const int total_bits = (cfg.mode == bt::SbcMode::kJointStereo ? cfg.subbands : 0) +
                           nch * cfg.subbands * 4;
    for (int i = 0; i < total_bits; ++i) {
        const uint8_t b = frame[4 + (i / 8)];
        feed_bit(static_cast<uint8_t>((b >> (7 - (i % 8))) & 1u));
    }
    return crc;
}

void test_sbc_and_a2dp() {
    // 6a. SBC Encoder across 4 distinct A2DP v1.3 configurations
    const bt::SbcConfig configs[] = {
        {44100, 16, 8, bt::SbcMode::kJointStereo, bt::SbcAlloc::kLoudness, 53},
        {48000, 16, 8, bt::SbcMode::kStereo,      bt::SbcAlloc::kLoudness, 51},
        {32000,  8, 4, bt::SbcMode::kMono,        bt::SbcAlloc::kSnr,      26},
        {44100, 12, 8, bt::SbcMode::kDualChannel, bt::SbcAlloc::kLoudness, 32},
    };
    for (const auto& cfg : configs) {
        bt::SbcEncoder enc;
        CHECK(enc.init(cfg));
        const size_t expected_len = bt::sbc_frame_length(cfg);
        CHECK(expected_len > 4);
        CHECK(enc.frame_length() == expected_len);

        const size_t nframes = bt::sbc_pcm_frames_per_sbc_frame(cfg);
        const int nch = bt::sbc_channels(cfg);
        std::vector<int16_t> pcm(nframes * static_cast<size_t>(nch));
        for (size_t i = 0; i < nframes; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(cfg.freq);
            const int16_t s = static_cast<int16_t>(16000.0 * std::sin(2.0 * 3.14159265 * 440.0 * t));
            pcm[i * static_cast<size_t>(nch)] = s;
            if (nch == 2) pcm[i * 2 + 1] = static_cast<int16_t>(s / 2);
        }

        uint8_t out[512]{};
        const size_t written = enc.encode_frame(pcm.data(), out, sizeof(out));
        CHECK(written == expected_len);
        CHECK(out[0] == bt::kSbcSyncword);
        CHECK(out[3] == verify_sbc_crc8(out, cfg));
    }

    // 6b. Full A2DP / AVDTP 1.3 Signaling + RTP+SBC Streaming over L2CAP
    MockHciTransport tr;
    bt::Hci hci(&tr);
    bt::L2cap l2cap(&hci);
    bt::A2dpSource a2dp;
    init_hci(tr, hci);

    const bt::BdAddr spk = {{0x77, 0x66, 0x55, 0x44, 0x33, 0x22}};
    inject_classic_conn(tr, hci, 0x0040, spk);

    uint16_t sig_lcid = 0;
    uint16_t media_lcid = 0;
    constexpr uint16_t kRemoteSigCid = 0x0090;
    constexpr uint16_t kRemoteMediaCid = 0x0091;

    struct A2dpCtx {
        bt::L2cap* l2cap;
        bt::A2dpSource* a2dp;
        uint16_t* sig_lcid;
        uint16_t* media_lcid;
    } actx{&l2cap, &a2dp, &sig_lcid, &media_lcid};

    bt::A2dpCallbacks acb{};
    acb.ctx = &actx;
    acb.send_sig = [](void* ctx, const uint8_t* data, size_t len) -> bool {
        auto* c = static_cast<A2dpCtx*>(ctx);
        return c->l2cap->send(*c->sig_lcid, data, len);
    };
    acb.send_media = [](void* ctx, const uint8_t* data, size_t len) -> bool {
        auto* c = static_cast<A2dpCtx*>(ctx);
        return c->l2cap->send(*c->media_lcid, data, len);
    };
    acb.open_media_channel = [](void* ctx) -> bool {
        auto* c = static_cast<A2dpCtx*>(ctx);
        bt::L2capCallbacks mcb{};
        mcb.ctx = c;
        mcb.on_open = [](void* mctx, uint16_t lcid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t rmtu) {
            auto* ac = static_cast<A2dpCtx*>(mctx);
            *ac->media_lcid = lcid;
            ac->a2dp->on_media_connected(rmtu);
        };
        *c->media_lcid = c->l2cap->connect(0x0040, bt::kPsmAvdtp, 672, mcb);
        return *c->media_lcid != 0;
    };
    a2dp.set_callbacks(acb);

    bt::L2capCallbacks scb{};
    scb.ctx = &actx;
    scb.on_open = [](void* ctx, uint16_t lcid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t /*rmtu*/) {
        auto* c = static_cast<A2dpCtx*>(ctx);
        *c->sig_lcid = lcid;
        c->a2dp->start_discovery();
    };
    scb.on_data = [](void* ctx, uint16_t /*lcid*/, const uint8_t* data, size_t len) {
        static_cast<A2dpCtx*>(ctx)->a2dp->on_sig_pdu(data, len);
    };

    sig_lcid = l2cap.connect(0x0040, bt::kPsmAvdtp, 672, scb);
    mock_accept_l2cap_open(tr, hci, 0x0040, kRemoteSigCid);
    CHECK(a2dp.state() == bt::A2dpState::kDiscovering);

    // 1. AVDTP DISCOVER -> reply with Audio Sink SEP (SEID=1)
    std::vector<uint8_t> pdu;
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    CHECK(pdu.size() == 2 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigDiscover);
    uint8_t tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigDiscover,
        static_cast<uint8_t>(1u << 2), // SEID=1, in_use=0
        static_cast<uint8_t>((bt::kAvdtpMediaAudio << 4) | (bt::kAvdtpTsepSink << 3))
    });
    hci.poll(400);
    CHECK(a2dp.state() == bt::A2dpState::kGettingCapabilities);

    // 2. AVDTP GET_ALL_CAPABILITIES -> reply with MediaTransport + SBC Codec
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    CHECK(pdu.size() == 3 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigGetAllCapabilities);
    tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigGetAllCapabilities,
        bt::kAvdtpSvcMediaTransport, 0x00,
        bt::kAvdtpSvcMediaCodec, 0x06,
        0x00, bt::kA2dpCodecSbc,
        static_cast<uint8_t>(bt::kA2dpSbcFreq44100 | bt::kA2dpSbcFreq48000 | bt::kA2dpSbcModeJointStereo | bt::kA2dpSbcModeStereo),
        static_cast<uint8_t>(bt::kA2dpSbcBlocks16 | bt::kA2dpSbcSubbands8 | bt::kA2dpSbcAllocLoudness),
        2, 53
    });
    hci.poll(410);
    CHECK(a2dp.state() == bt::A2dpState::kConfiguring);

    // 3. AVDTP SET_CONFIGURATION -> accept
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    CHECK(pdu.size() >= 4 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigSetConfiguration);
    tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigSetConfiguration
    });
    hci.poll(420);
    CHECK(a2dp.state() == bt::A2dpState::kOpening);

    // 4. AVDTP OPEN -> accept -> triggers open_media_channel()
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    CHECK(pdu.size() == 3 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigOpen);
    tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigOpen
    });
    hci.poll(430);
    CHECK(media_lcid != 0);
    mock_accept_l2cap_open(tr, hci, 0x0040, kRemoteMediaCid, 672);
    CHECK(a2dp.state() == bt::A2dpState::kStarting);

    // 5. AVDTP START -> accept -> Streaming!
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    CHECK(pdu.size() == 3 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigStart);
    tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigStart
    });
    hci.poll(440);
    CHECK(a2dp.state() == bt::A2dpState::kStreaming);
    CHECK(a2dp.is_streaming());

    // 6. Stream PCM -> verify RTP + SBC media packets over kRemoteMediaCid
    tr.tx_acls.clear();
    std::vector<int16_t> stereo_pcm(1024 * 2); // 1024 stereo frames = 8 SBC frames
    for (size_t i = 0; i < 1024; ++i) {
        const int16_t s = static_cast<int16_t>(12000.0 * std::sin(2.0 * 3.14159265 * 440.0 * static_cast<double>(i) / 44100.0));
        stereo_pcm[i * 2 + 0] = s;
        stereo_pcm[i * 2 + 1] = s;
    }
    const size_t pkts_sent = a2dp.write_pcm(stereo_pcm.data(), 1024);
    CHECK(pkts_sent >= 1);
    CHECK(a2dp.flush_media() || pkts_sent >= 1);

    std::vector<uint8_t> media_pdu;
    CHECK(extract_last_tx_l2cap(tr, kRemoteMediaCid, media_pdu));
    CHECK(media_pdu.size() > bt::A2dpSource::kRtpHeaderLen + 1);
    if (media_pdu.size() > bt::A2dpSource::kRtpHeaderLen + 1) {
        CHECK(media_pdu[0] == 0x80u); // RTP v2
        CHECK(media_pdu[1] == 0x60u); // Dynamic PT 96
        const uint8_t num_sbc_frames = media_pdu[12] & 0x0Fu;
        CHECK(num_sbc_frames >= 1);
        const size_t sbc_flen = bt::sbc_frame_length(a2dp.sbc_config());
        CHECK(media_pdu.size() == 13u + num_sbc_frames * sbc_flen);
        for (uint8_t f = 0; f < num_sbc_frames; ++f) {
            const uint8_t* sf = media_pdu.data() + 13u + f * sbc_flen;
            CHECK(sf[0] == bt::kSbcSyncword);
            CHECK(sf[3] == verify_sbc_crc8(sf, a2dp.sbc_config()));
        }
    }

    // 7. Suspend & Close
    CHECK(a2dp.send_suspend());
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigSuspend
    });
    hci.poll(450);
    CHECK(a2dp.state() == bt::A2dpState::kOpen);

    CHECK(a2dp.send_close());
    CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
    tlabel = static_cast<uint8_t>(pdu[0] >> 4);
    tr.push_l2cap_rx(0x0040, sig_lcid, {
        static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
        bt::kAvdtpSigClose
    });
    hci.poll(460);
    CHECK(a2dp.state() == bt::A2dpState::kIdle);
}

// ============================================================================
// Test 7: aptX & aptX HD Fixed-Point Codec Round-Trip (QMF + ADPCM + SNR)
// ============================================================================
void test_aptx_codec() {
    auto run_roundtrip = [](bt::AptxVariant variant, uint32_t rate,
                            double& out_snr_l, double& out_snr_r) {
        bt::AptxEncoder enc;
        bt::AptxDecoder dec;
        CHECK(enc.init(variant, rate));
        CHECK(dec.init(variant));
        const size_t expected_bpb = (variant == bt::AptxVariant::kAptxHd) ? 6u : 4u;
        CHECK(enc.bytes_per_block() == expected_bpb);
        CHECK(enc.variant() == variant);
        CHECK(enc.sample_rate() == rate);

        constexpr size_t kNumFrames = 2048; // 512 blocks of 4 stereo frames
        std::vector<int16_t> pcm_in(kNumFrames * 2);
        for (size_t i = 0; i < kNumFrames; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(rate);
            pcm_in[i * 2 + 0] = static_cast<int16_t>(16000.0 * std::sin(2.0 * 3.14159265358979 * 1000.0 * t));
            pcm_in[i * 2 + 1] = static_cast<int16_t>(12000.0 * std::sin(2.0 * 3.14159265358979 * 1000.0 * t + 0.5));
        }

        std::vector<uint8_t> encoded((kNumFrames / 4u) * expected_bpb, 0);
        const size_t enc_bytes = enc.encode_samples(pcm_in.data(), kNumFrames,
                                                    encoded.data(), encoded.size());
        CHECK(enc_bytes == encoded.size());

        bool any_nonzero = false;
        for (uint8_t b : encoded) {
            if (b != 0) { any_nonzero = true; break; }
        }
        CHECK(any_nonzero);

        std::vector<int16_t> pcm_out(kNumFrames * 2, 0);
        for (size_t b = 0; b < kNumFrames / 4u; ++b) {
            CHECK(dec.decode_block(encoded.data() + b * expected_bpb, pcm_out.data() + b * 8u));
        }

        // 2-stage 32-tap QMF analysis + synthesis has an exact 90-sample group delay
        constexpr size_t kDelay = 90;
        constexpr size_t kStart = 256; // skip initial filter + predictor warm-up
        constexpr size_t kEnd   = kNumFrames - kDelay;

        auto calc_metrics = [&](int ch, double& snr_db, double& corr) {
            double sig_pow = 0.0, err_pow = 0.0, ref_pow = 0.0, out_pow = 0.0, cross = 0.0;
            for (size_t i = kStart; i < kEnd; ++i) {
                const double r = static_cast<double>(pcm_in[i * 2 + ch]);
                const double y = static_cast<double>(pcm_out[(i + kDelay) * 2 + ch]);
                const double e = y - r;
                sig_pow += r * r;
                err_pow += e * e;
                ref_pow += r * r;
                out_pow += y * y;
                cross   += r * y;
            }
            snr_db = 10.0 * std::log10((sig_pow + 1e-9) / (err_pow + 1e-9));
            corr = cross / (std::sqrt(ref_pow * out_pow) + 1e-9);
        };

        double corr_l = 0.0, corr_r = 0.0;
        calc_metrics(0, out_snr_l, corr_l);
        calc_metrics(1, out_snr_r, corr_r);

        CHECK(corr_l > 0.99);
        CHECK(corr_r > 0.99);
    };

    double aptx_snr_l = 0.0, aptx_snr_r = 0.0;
    run_roundtrip(bt::AptxVariant::kAptx, 44100, aptx_snr_l, aptx_snr_r);
    CHECK(aptx_snr_l > 25.0);
    CHECK(aptx_snr_r > 25.0);

    double aptxhd_snr_l = 0.0, aptxhd_snr_r = 0.0;
    run_roundtrip(bt::AptxVariant::kAptxHd, 48000, aptxhd_snr_l, aptxhd_snr_r);
    CHECK(aptxhd_snr_l > 35.0);
    CHECK(aptxhd_snr_r > 35.0);
    CHECK(aptxhd_snr_l > aptx_snr_l);
    CHECK(aptxhd_snr_r > aptx_snr_r);
}

// ============================================================================
// Test 8: Multi-SEP AVDTP 1.3 Negotiation (aptX HD / aptX Classic / SBC)
// ============================================================================
void test_a2dp_multi_sep_aptx() {
    auto run_negotiation = [](bt::A2dpCodec pref, bt::A2dpCodec expected_codec,
                              uint8_t expected_seid, const char* expected_name) {
        MockHciTransport tr;
        bt::Hci hci(&tr);
        bt::L2cap l2cap(&hci);
        bt::A2dpSource a2dp;
        init_hci(tr, hci);

        a2dp.set_preferred_codec(pref);

        const bt::BdAddr spk = {{0x88, 0x77, 0x66, 0x55, 0x44, 0x33}};
        inject_classic_conn(tr, hci, 0x0040, spk);

        uint16_t sig_lcid = 0;
        uint16_t media_lcid = 0;
        constexpr uint16_t kRemoteSigCid   = 0x00A0;
        constexpr uint16_t kRemoteMediaCid = 0x00A1;

        struct Ctx {
            bt::L2cap* l2cap;
            bt::A2dpSource* a2dp;
            uint16_t* sig_lcid;
            uint16_t* media_lcid;
        } ctx{&l2cap, &a2dp, &sig_lcid, &media_lcid};

        bt::A2dpCallbacks acb{};
        acb.ctx = &ctx;
        acb.send_sig = [](void* c, const uint8_t* data, size_t len) -> bool {
            auto* p = static_cast<Ctx*>(c);
            return p->l2cap->send(*p->sig_lcid, data, len);
        };
        acb.send_media = [](void* c, const uint8_t* data, size_t len) -> bool {
            auto* p = static_cast<Ctx*>(c);
            return p->l2cap->send(*p->media_lcid, data, len);
        };
        acb.open_media_channel = [](void* c) -> bool {
            auto* p = static_cast<Ctx*>(c);
            bt::L2capCallbacks mcb{};
            mcb.ctx = p;
            mcb.on_open = [](void* mc, uint16_t lcid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t rmtu) {
                auto* ac = static_cast<Ctx*>(mc);
                *ac->media_lcid = lcid;
                ac->a2dp->on_media_connected(rmtu);
            };
            *p->media_lcid = p->l2cap->connect(0x0040, bt::kPsmAvdtp, 672, mcb);
            return *p->media_lcid != 0;
        };
        a2dp.set_callbacks(acb);

        bt::L2capCallbacks scb{};
        scb.ctx = &ctx;
        scb.on_open = [](void* c, uint16_t lcid, uint16_t /*h*/, uint16_t /*psm*/, uint16_t /*rmtu*/) {
            auto* p = static_cast<Ctx*>(c);
            *p->sig_lcid = lcid;
            p->a2dp->start_discovery();
        };
        scb.on_data = [](void* c, uint16_t /*lcid*/, const uint8_t* data, size_t len) {
            static_cast<Ctx*>(c)->a2dp->on_sig_pdu(data, len);
        };

        sig_lcid = l2cap.connect(0x0040, bt::kPsmAvdtp, 672, scb);
        mock_accept_l2cap_open(tr, hci, 0x0040, kRemoteSigCid);
        CHECK(a2dp.state() == bt::A2dpState::kDiscovering);

        // 1. DISCOVER -> advertise 3 Audio Sink SEPs: SEID=1 (SBC), SEID=2 (aptX), SEID=3 (aptX HD)
        std::vector<uint8_t> pdu;
        CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
        CHECK(pdu.size() == 2 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigDiscover);
        uint8_t tlabel = static_cast<uint8_t>(pdu[0] >> 4);
        const uint8_t sink_flags = static_cast<uint8_t>((bt::kAvdtpMediaAudio << 4) | (bt::kAvdtpTsepSink << 3));
        tr.push_l2cap_rx(0x0040, sig_lcid, {
            static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
            bt::kAvdtpSigDiscover,
            static_cast<uint8_t>(1u << 2), sink_flags,
            static_cast<uint8_t>(2u << 2), sink_flags,
            static_cast<uint8_t>(3u << 2), sink_flags,
        });
        hci.poll(500);

        // 2. Expect GET_ALL_CAPABILITIES for all 3 SEPs in sequence
        for (uint8_t seid = 1; seid <= 3; ++seid) {
            CHECK(a2dp.state() == bt::A2dpState::kGettingCapabilities);
            CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
            CHECK(pdu.size() == 3 && (pdu[1] & 0x3Fu) == bt::kAvdtpSigGetAllCapabilities);
            CHECK((pdu[2] >> 2) == seid);
            tlabel = static_cast<uint8_t>(pdu[0] >> 4);

            if (seid == 1) {
                // SBC Sink SEP
                tr.push_l2cap_rx(0x0040, sig_lcid, {
                    static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
                    bt::kAvdtpSigGetAllCapabilities,
                    bt::kAvdtpSvcMediaTransport, 0x00,
                    bt::kAvdtpSvcMediaCodec, 0x06,
                    0x00, bt::kA2dpCodecSbc,
                    static_cast<uint8_t>(bt::kA2dpSbcFreq44100 | bt::kA2dpSbcFreq48000 |
                                         bt::kA2dpSbcModeJointStereo | bt::kA2dpSbcModeStereo),
                    static_cast<uint8_t>(bt::kA2dpSbcBlocks16 | bt::kA2dpSbcSubbands8 |
                                         bt::kA2dpSbcAllocLoudness),
                    2, 53
                });
            } else if (seid == 2) {
                // aptX Classic Sink SEP (Vendor 0x0000004F, Codec 0x0001)
                tr.push_l2cap_rx(0x0040, sig_lcid, {
                    static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
                    bt::kAvdtpSigGetAllCapabilities,
                    bt::kAvdtpSvcMediaTransport, 0x00,
                    bt::kAvdtpSvcMediaCodec, 0x09,
                    0x00, bt::kA2dpCodecVendor,
                    0x4F, 0x00, 0x00, 0x00,
                    0x01, 0x00,
                    static_cast<uint8_t>(bt::kA2dpAptxFreq44100 | bt::kA2dpAptxFreq48000 | bt::kA2dpAptxModeStereo)
                });
            } else {
                // aptX HD Sink SEP (Vendor 0x000000D7, Codec 0x0024)
                tr.push_l2cap_rx(0x0040, sig_lcid, {
                    static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
                    bt::kAvdtpSigGetAllCapabilities,
                    bt::kAvdtpSvcMediaTransport, 0x00,
                    bt::kAvdtpSvcMediaCodec, 0x0D,
                    0x00, bt::kA2dpCodecVendor,
                    0xD7, 0x00, 0x00, 0x00,
                    0x24, 0x00,
                    static_cast<uint8_t>(bt::kA2dpAptxFreq44100 | bt::kA2dpAptxFreq48000 | bt::kA2dpAptxModeStereo),
                    0x00, 0x00, 0x00, 0x00
                });
            }
            hci.poll(500 + seid * 10);
        }

        // 3. Verify SET_CONFIGURATION targets the expected SEP & codec IE
        CHECK(a2dp.state() == bt::A2dpState::kConfiguring);
        CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
        CHECK((pdu[1] & 0x3Fu) == bt::kAvdtpSigSetConfiguration);
        CHECK((pdu[2] >> 2) == expected_seid);
        if (expected_codec == bt::A2dpCodec::kAptxHd) {
            CHECK(pdu.size() == 21u); // 2 hdr + 19 params
            CHECK(pdu[7] == 0x0Du && pdu[9] == bt::kA2dpCodecVendor);
            CHECK(pdu[10] == 0xD7u && pdu[14] == 0x24u);
        } else if (expected_codec == bt::A2dpCodec::kAptx) {
            CHECK(pdu.size() == 17u); // 2 hdr + 15 params
            CHECK(pdu[7] == 0x09u && pdu[9] == bt::kA2dpCodecVendor);
            CHECK(pdu[10] == 0x4Fu && pdu[14] == 0x01u);
        } else {
            CHECK(pdu.size() == 14u); // 2 hdr + 12 params
            CHECK(pdu[7] == 0x06u && pdu[9] == bt::kA2dpCodecSbc);
        }

        // Accept SET_CONFIGURATION -> OPEN -> Media L2CAP -> START -> Streaming
        tlabel = static_cast<uint8_t>(pdu[0] >> 4);
        tr.push_l2cap_rx(0x0040, sig_lcid, {
            static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
            bt::kAvdtpSigSetConfiguration
        });
        hci.poll(550);
        CHECK(a2dp.active_codec() == expected_codec);
        CHECK(std::strcmp(bt::codec_name(a2dp.active_codec()), expected_name) == 0);
        CHECK(a2dp.state() == bt::A2dpState::kOpening);

        CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
        tlabel = static_cast<uint8_t>(pdu[0] >> 4);
        tr.push_l2cap_rx(0x0040, sig_lcid, {
            static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
            bt::kAvdtpSigOpen
        });
        hci.poll(560);
        mock_accept_l2cap_open(tr, hci, 0x0040, kRemoteMediaCid, 672);

        CHECK(extract_last_tx_l2cap(tr, kRemoteSigCid, pdu));
        tlabel = static_cast<uint8_t>(pdu[0] >> 4);
        tr.push_l2cap_rx(0x0040, sig_lcid, {
            static_cast<uint8_t>((tlabel << 4) | bt::kAvdtpMsgResponseAccept),
            bt::kAvdtpSigStart
        });
        hci.poll(570);
        CHECK(a2dp.is_streaming());

        // 4. Stream 1024 stereo PCM frames and verify exact packetization per codec
        tr.tx_acls.clear();
        std::vector<int16_t> pcm(1024 * 2);
        for (size_t i = 0; i < 1024; ++i) {
            const int16_t s = static_cast<int16_t>(14000.0 * std::sin(2.0 * 3.14159265 * 1000.0 * static_cast<double>(i) / 44100.0));
            pcm[i * 2 + 0] = s;
            pcm[i * 2 + 1] = s;
        }
        const size_t sent = a2dp.write_pcm(pcm.data(), 1024);
        CHECK(sent >= 1);
        (void)a2dp.flush_media();

        // Collect all transmitted media L2CAP PDUs (may be ACL-fragmented if MTU > ACL MTU)
        std::vector<std::vector<uint8_t>> media_pdus;
        std::vector<uint8_t> cur_pdu;
        uint16_t cur_expected = 0;
        for (const auto& acl : tr.tx_acls) {
            if (acl.size() < 4) continue;
            const uint16_t pb = (rd_le16(acl.data()) >> 12) & 0x3u;
            if (pb == 0u || pb == 2u) {
                if (acl.size() < 8) continue;
                const uint16_t l2_len = rd_le16(acl.data() + 4);
                const uint16_t cid    = rd_le16(acl.data() + 6);
                if (cid == kRemoteMediaCid) {
                    cur_expected = l2_len;
                    cur_pdu.assign(acl.begin() + 8, acl.end());
                    if (cur_pdu.size() == cur_expected) {
                        media_pdus.push_back(cur_pdu);
                        cur_pdu.clear();
                        cur_expected = 0;
                    }
                }
            } else if (pb == 1u && cur_expected > 0) {
                cur_pdu.insert(cur_pdu.end(), acl.begin() + 4, acl.end());
                if (cur_pdu.size() == cur_expected) {
                    media_pdus.push_back(cur_pdu);
                    cur_pdu.clear();
                    cur_expected = 0;
                }
            }
        }

        CHECK(!media_pdus.empty());
        if (!media_pdus.empty()) {
            const auto& first_pkt = media_pdus[0];
            if (expected_codec == bt::A2dpCodec::kAptxHd) {
                // 12-byte RTP header + ((672 - 12) / 6) * 6 = 12 + 660 = 672 bytes
                CHECK(first_pkt.size() == 672u);
                CHECK(first_pkt[0] == 0x80u && first_pkt[1] == 0x60u);
                CHECK((first_pkt.size() - 12u) % 6u == 0u);
                // Total payload bytes across all packets = (1024 / 4) * 6 = 1536 bytes
                size_t total_payload = 0;
                for (const auto& mp : media_pdus) {
                    CHECK(mp.size() > 12u && mp[0] == 0x80u && mp[1] == 0x60u);
                    total_payload += mp.size() - 12u;
                }
                CHECK(total_payload == 256u * 6u);
            } else if (expected_codec == bt::A2dpCodec::kAptx) {
                // NO RTP header! Raw aptX blocks: (672 / 4) * 4 = 672 bytes
                CHECK(first_pkt.size() == 672u);
                CHECK(first_pkt.size() % 4u == 0u);
                // Total payload bytes across all packets = (1024 / 4) * 4 = 1024 bytes
                size_t total_payload = 0;
                for (const auto& mp : media_pdus) {
                    CHECK(mp.size() % 4u == 0u);
                    total_payload += mp.size();
                }
                CHECK(total_payload == 256u * 4u);
            } else {
                // SBC: 12-byte RTP + 1-byte SBC payload header + SBC frames
                CHECK(first_pkt.size() > 13u);
                CHECK(first_pkt[0] == 0x80u && first_pkt[1] == 0x60u);
                CHECK(first_pkt[13] == bt::kSbcSyncword);
            }
        }
    };

    run_negotiation(bt::A2dpCodec::kAuto, bt::A2dpCodec::kAptxHd, 3u, "aptxhd");
    run_negotiation(bt::A2dpCodec::kAptx, bt::A2dpCodec::kAptx,   2u, "aptx");
    run_negotiation(bt::A2dpCodec::kSbc,  bt::A2dpCodec::kSbc,    1u, "sbc");
}

// =============================================================================
// 7. MediaTek MT6639 / MT7927 USB WMT & Firmware Loader Driver
// =============================================================================
void test_btmtk_driver() {
    // VID:PID matching
    CHECK(bt::is_mt6639_usb_bt(0x0489u, 0xE13Au));
    CHECK(bt::is_mediatek_usb_bt(0x0489u, 0xE13Au));
    CHECK(bt::is_mediatek_usb_bt(0x0E8Du, 0x7925u));
    CHECK(!bt::is_mt6639_usb_bt(0x8087u, 0x0033u));
    CHECK(!bt::is_mediatek_usb_bt(0x8087u, 0x0033u));

    // Firmware filename formatting
    char fname[80]{};
    CHECK(bt::mtk_fw_filename(fname, sizeof(fname), 0x6639u, 0x0000u, 0u));
    CHECK(std::string_view(fname) == "mediatek/mt7927/BT_RAM_CODE_MT6639_2_1_hdr.bin");
    CHECK(bt::mtk_fw_filename(fname, sizeof(fname), 0x7925u, 0x0000u, 0u));
    CHECK(std::string_view(fname) == "mediatek/mt7925/BT_RAM_CODE_MT7925_1_1_hdr.bin");
    CHECK(bt::mtk_fw_filename(fname, sizeof(fname), 0x7922u, 0x0000u, 0u));
    CHECK(std::string_view(fname) == "mediatek/BT_RAM_CODE_MT7922_1_1_hdr.bin");

    // WMT HCI command framing & event parsing
    uint8_t cmd_buf[64]{};
    const uint8_t param = 1u;
    const size_t clen = bt::mtk_build_wmt_hci_cmd(bt::kMtkWmtFuncCtrl, 0u, &param, 1u, cmd_buf, sizeof(cmd_buf));
    CHECK(clen == 9u);
    CHECK(cmd_buf[0] == 0x6Fu && cmd_buf[1] == 0xFCu && cmd_buf[2] == 6u);
    CHECK(cmd_buf[3] == 1u && cmd_buf[4] == bt::kMtkWmtFuncCtrl);
    CHECK(cmd_buf[5] == 2u && cmd_buf[6] == 0u && cmd_buf[7] == 0u && cmd_buf[8] == 1u);

    uint32_t st = bt::kMtkWmtInvalid;
    // Short 7-byte FUNC_CTRL ack (flag=0 -> ON_DONE)
    const uint8_t short_funcc[] = { 0xE4u, 5u, 2u, bt::kMtkWmtFuncCtrl, 1u, 0u, 0u };
    CHECK(bt::mtk_parse_wmt_event(bt::kMtkWmtFuncCtrl, short_funcc, sizeof(short_funcc), &st));
    CHECK(st == bt::kMtkWmtOnDone);

    // 9-byte FUNC_CTRL query reply (0x0404 BE -> ON_DONE)
    const uint8_t full_funcc[] = { 0xE4u, 7u, 2u, bt::kMtkWmtFuncCtrl, 3u, 0u, 4u, 0x04u, 0x04u };
    CHECK(bt::mtk_parse_wmt_event(bt::kMtkWmtFuncCtrl, full_funcc, sizeof(full_funcc), &st));
    CHECK(st == bt::kMtkWmtOnDone);

    // PATCH_DWNLD flags: 0 -> UNDONE, 1 -> PROGRESS, 2 -> DONE
    const uint8_t patch_undone[] = { 0xE4u, 5u, 2u, bt::kMtkWmtPatchDwnld, 1u, 0u, 0u };
    const uint8_t patch_done[]   = { 0xE4u, 5u, 2u, bt::kMtkWmtPatchDwnld, 1u, 0u, 2u };
    CHECK(bt::mtk_parse_wmt_event(bt::kMtkWmtPatchDwnld, patch_undone, sizeof(patch_undone), &st));
    CHECK(st == bt::kMtkWmtPatchUndone);
    CHECK(bt::mtk_parse_wmt_event(bt::kMtkWmtPatchDwnld, patch_done, sizeof(patch_done), &st));
    CHECK(st == bt::kMtkWmtPatchDone);
    CHECK(!bt::mtk_parse_wmt_event(bt::kMtkWmtFuncCtrl, patch_done, sizeof(patch_done), &st));

    // Build synthetic 3-section MT6639 firmware:
    //   sec 0: BT section (dlmodecrctype=0x101, 520 bytes -> 3 chunks: 250 + 250 + 20)
    //   sec 1: Non-BT Wi-Fi section (dlmodecrctype=0x20100, 128 bytes -> MUST BE SKIPPED for 0x6639)
    //   sec 2: Zero-size trailer (dlsize=0 -> skipped)
    auto wr32 = [](std::vector<uint8_t>& v, size_t off, uint32_t x) {
        v[off + 0] = static_cast<uint8_t>(x & 0xFFu);
        v[off + 1] = static_cast<uint8_t>((x >> 8) & 0xFFu);
        v[off + 2] = static_cast<uint8_t>((x >> 16) & 0xFFu);
        v[off + 3] = static_cast<uint8_t>((x >> 24) & 0xFFu);
    };
    const size_t sec_base = bt::kMtkFwHeaderSize + bt::kMtkFwGdSize + 3u * bt::kMtkFwSecMapSize;
    std::vector<uint8_t> synth_fw(sec_base + 520u + 128u, 0xAAu);
    wr32(synth_fw, bt::kMtkFwHeaderSize + 12u, 3u); // section_num = 3
    // sec 0 (BT)
    const size_t s0 = bt::kMtkFwHeaderSize + bt::kMtkFwGdSize;
    wr32(synth_fw, s0 + 4u, static_cast<uint32_t>(sec_base));
    wr32(synth_fw, s0 + 8u, 520u);
    wr32(synth_fw, s0 + 12u, 0x00900000u);
    wr32(synth_fw, s0 + 16u, 520u);
    wr32(synth_fw, s0 + 32u, 0x00000101u); // BT section
    // sec 1 (non-BT)
    const size_t s1 = s0 + bt::kMtkFwSecMapSize;
    wr32(synth_fw, s1 + 4u, static_cast<uint32_t>(sec_base + 520u));
    wr32(synth_fw, s1 + 8u, 128u);
    wr32(synth_fw, s1 + 12u, 0x00A00000u);
    wr32(synth_fw, s1 + 16u, 128u);
    wr32(synth_fw, s1 + 32u, 0x00020100u); // non-BT section
    // sec 2 (zero dlsize)
    const size_t s2 = s1 + bt::kMtkFwSecMapSize;
    wr32(synth_fw, s2 + 16u, 0u);

    uint32_t sec_num = 0;
    CHECK(bt::mtk_validate_fw_layout(synth_fw.data(), synth_fw.size(), &sec_num));
    CHECK(sec_num == 3u);
    CHECK(!bt::mtk_validate_fw_layout(synth_fw.data(), 64u, &sec_num));

    bt::MtkSectionInfo si{};
    CHECK(bt::mtk_parse_section(synth_fw.data(), synth_fw.size(), 0u, &si));
    CHECK(bt::mtk_section_is_downloadable(0x6639u, si));
    CHECK(bt::mtk_parse_section(synth_fw.data(), synth_fw.size(), 1u, &si));
    CHECK(!bt::mtk_section_is_downloadable(0x6639u, si));
    CHECK(bt::mtk_section_is_downloadable(0x7925u, si)); // non-6639 downloads all dl_size>0
    CHECK(bt::mtk_parse_section(synth_fw.data(), synth_fw.size(), 2u, &si));
    CHECK(!bt::mtk_section_is_downloadable(0x6639u, si));

    // Mock USB ops for end-to-end mtk_usb_setup() test (with CHIPID=0x0000 fallback -> 0x6639)
    struct MockMtk {
        const std::vector<uint8_t>* fw = nullptr;
        bool already_loaded = false;
        uint32_t ep_rst_written = 0;
        bool func_ctrl_seen = false;
        uint32_t patch_hdr_cmds = 0;
        std::vector<uint8_t> chunk_flags{};
        std::vector<uint8_t> pending_evt{};
        int poll_zeros_left = 1; // exercise 0-length control IN retry
    } mock{};
    mock.fw = &synth_fw;

    bt::MtkUsbOps ops{};
    ops.ctx = &mock;
    ops.reg_read = [](void*, uint32_t /*reg*/, uint32_t* val) -> bool {
        *val = 0u; // simulate MT6639 motherboard returning CHIPID=0x0000
        return true;
    };
    ops.uhw_reg_read = [](void*, uint32_t, uint32_t* val) -> bool {
        *val = 0u;
        return true;
    };
    ops.uhw_reg_write = [](void* c, uint32_t reg, uint32_t val) -> bool {
        auto* m = static_cast<MockMtk*>(c);
        if (reg == bt::kMtkRegEpRstOpt) m->ep_rst_written = val;
        return true;
    };
    ops.send_hci_cmd = [](void* c, const uint8_t* data, size_t len) -> bool {
        auto* m = static_cast<MockMtk*>(c);
        if (len < 8u || data[0] != 0x6Fu || data[1] != 0xFCu) return false;
        const uint8_t op = data[4];
        const uint8_t flag = data[7];
        if (op == bt::kMtkWmtPatchDwnld) {
            if (flag == bt::kMtkWmtPktHeader) {
                ++m->patch_hdr_cmds;
                const uint8_t rflag = m->already_loaded ? 2u : 0u;
                m->pending_evt = { 0xE4u, 5u, 2u, op, 1u, 0u, rflag };
            } else {
                m->chunk_flags.push_back(flag);
                m->pending_evt = { 0xE4u, 5u, 2u, op, 1u, 0u, 0u };
            }
            m->poll_zeros_left = 1;
            return true;
        }
        if (op == bt::kMtkWmtFuncCtrl) {
            m->func_ctrl_seen = (len == 9u && data[8] == 1u);
            m->pending_evt = { 0xE4u, 5u, 2u, op, 1u, 0u, 0u };
            m->poll_zeros_left = 0;
            return true;
        }
        return false;
    };
    ops.recv_wmt_evt = [](void* c, uint8_t* buf, size_t cap) -> int32_t {
        auto* m = static_cast<MockMtk*>(c);
        if (m->poll_zeros_left > 0) {
            --m->poll_zeros_left;
            return 0;
        }
        if (m->pending_evt.empty()) return 0;
        const size_t n = m->pending_evt.size() < cap ? m->pending_evt.size() : cap;
        std::memcpy(buf, m->pending_evt.data(), n);
        m->pending_evt.clear();
        return static_cast<int32_t>(n);
    };
    ops.sleep_ms = [](void*, uint32_t) {};
    ops.load_fw = [](void* c, const char* rel, const uint8_t** out_d, size_t* out_l) -> bool {
        auto* m = static_cast<MockMtk*>(c);
        if (std::string_view(rel) != "mediatek/mt7927/BT_RAM_CODE_MT6639_2_1_hdr.bin") return false;
        *out_d = m->fw->data();
        *out_l = m->fw->size();
        return true;
    };

    bt::MtkSetupResult res{};
    CHECK(bt::mtk_usb_setup(ops, 0x0489u, 0xE13Au, &res));
    CHECK(res.dev_id == 0x6639u);
    CHECK(res.sections_total == 3u);
    CHECK(res.sections_sent == 1u);
    CHECK(res.sections_skipped == 2u);
    CHECK(res.bytes_sent == 520u);
    CHECK(mock.patch_hdr_cmds == 1u);
    CHECK(mock.chunk_flags.size() == 3u);
    CHECK(mock.chunk_flags[0] == bt::kMtkWmtPktStart);
    CHECK(mock.chunk_flags[1] == bt::kMtkWmtPktContinue);
    CHECK(mock.chunk_flags[2] == bt::kMtkWmtPktEnd);
    CHECK(mock.ep_rst_written == bt::kMtkEpRstInOutOpt);
    CHECK(mock.func_ctrl_seen);

    // Second run with already_loaded=true should skip chunk upload cleanly
    mock.already_loaded = true;
    mock.chunk_flags.clear();
    mock.patch_hdr_cmds = 0;
    res = bt::MtkSetupResult{};
    CHECK(bt::mtk_usb_setup(ops, 0x0489u, 0xE13Au, &res));
    CHECK(res.sections_cached == 1u);
    CHECK(res.sections_sent == 0u);
    CHECK(res.bytes_sent == 0u);
    CHECK(mock.chunk_flags.empty());
}

void test_xbox_pad() {
    bt::XboxPad pad{};
    // Classic HIDP interrupt packet captured with both sticks at rest.
    uint8_t data[] = {0xa1, 1, 0x2e, 0x80, 0x2f, 0x7d, 0x4e, 0x82, 0xfd, 0x80,
                      0, 0, 0, 0, 0, 0, 0};
    CHECK(pad.receive(data, sizeof(data)));
    CHECK(pad.x1 == 0x802e && pad.y1 == 0x7d2f);
    CHECK(pad.x2 == 0x824e && pad.y2 == 0x80fd);
    CHECK(!pad.buttons && !pad.hat && !pad.lt && !pad.rt);
    CHECK(!pad.receive(nullptr, sizeof(data)));
    for (size_t n = 0; n < sizeof(data); ++n) CHECK(!pad.receive(data, n));
    const uint8_t battery[] = {0xa1, 4, 0x87};
    CHECK(!pad.receive(battery, sizeof(battery)));
    data[0] = 0xa2;
    CHECK(!pad.receive(data, sizeof(data)));
    data[0] = 0xa1;
    data[1] = 2;
    CHECK(!pad.receive(data, sizeof(data)));
    CHECK(pad.reports == 1 && pad.x1 == 0x802e);
    data[1] = 1;
    for (unsigned button = 1; button <= 0x20; button <<= 1) {
        data[15] = button;
        CHECK(pad.receive(data, sizeof(data)) && pad.buttons == button);
    }
    data[15] = 0;
    data[14] = 1;
    CHECK(pad.receive(data, sizeof(data)) && pad.hat == 1 && pad.buttons == 0);
    const uint8_t stick[] = {0xa1, 1, 0xaa, 0x85, 0xd8, 0x7e, 0x85, 0x3d, 0, 0,
                             0, 0, 0, 0, 0, 0, 0};
    CHECK(pad.receive(stick, sizeof(stick)));
    CHECK(pad.x2 == 15749 && pad.y2 == 0 && pad.hat == 0);
    uint8_t extended[19] = {0xa1, 1, 0, 0, 0xff, 0xff, 0, 0, 0, 0,
                            0xff, 3, 0, 2, 8, 1, 2, 1};
    CHECK(!pad.receive(extended, sizeof(extended)));
    CHECK(pad.receive(extended, 18));
    CHECK(pad.lt == 1023 && pad.rt == 512 && pad.y1 == 65535);
    CHECK(pad.buttons == 0x10201 && pad.hat == 8);
    CHECK(pad.receive(stick, sizeof(stick)) && pad.buttons == 0 && pad.lt == 0 && pad.rt == 0);
}

} // namespace
void test_bond_store() {
    bt::BdAddr local{{1}}, other{{2}}, peer{{3}}, restored{};
    bt::SmpManager smp{}, fresh{};
    bt::SmpManager::Bond b{};
    b.addr = peer;
    b.key[15] = 42;
    CHECK(smp.store_bond(b));
    b.is_le = true;
    b.rand[7] = 37;
    b.ediv = 0xabcd;
    CHECK(smp.store_bond(b));
    bt::BondStore file{};
    auto profile = bt::BondStore::None;
    auto n = file.encode(smp, local, peer, bt::BondStore::Hid);
    CHECK(!file.decode(n - 1, fresh, local, restored, profile));
    CHECK(!file.decode(n, fresh, other, restored, profile));
    file.bytes[bt::BondStore::header + bt::BondStore::record] = 0;
    CHECK(!file.decode(n, fresh, local, restored, profile));
    CHECK(fresh.bond_count() == 0);
    file.bytes[bt::BondStore::header + bt::BondStore::record] = 1;
    CHECK(file.decode(n, fresh, local, restored, profile));
    CHECK(profile == bt::BondStore::Hid && restored == peer);
    auto* le = fresh.find_bond(peer, true);
    auto* classic = fresh.find_bond(peer, false);
    CHECK(le && le->rand[7] == 37 && le->ediv == 0xabcd);
    CHECK(classic && classic->key[15] == 42);
    MockHciTransport tr;
    bt::Hci hci(&tr);
    init_hci(tr, hci);
    bt::ClassicReconnect rc{restored, profile};
    rc.listen(hci, fresh);
    CHECK(rc.listening && rc.allow(fresh, peer) && !rc.allow(fresh, other));
    auto* scan = tr.last_cmd(bt::kHciOpWriteScanEnable);
    CHECK(scan && scan->size() == 4 && scan->back() == 2);
    struct Context { bt::ClassicReconnect& rc; bt::SmpManager& smp; } ctx{rc, fresh};
    bt::Hci::Callbacks callbacks{};
    callbacks.ctx = &ctx;
    callbacks.allow_incoming = [](void* raw, const bt::BdAddr& addr) {
        auto* ctx = static_cast<Context*>(raw);
        return ctx->rc.allow(ctx->smp, addr);
    };
    hci.set_callbacks(callbacks);
    for (auto addr : {other, peer}) {
        std::vector<uint8_t> evt{bt::kHciEvtConnRequest, 10};
        evt.insert(evt.end(), addr.b, addr.b + 6);
        evt.insert(evt.end(), {0, 0, 0, 1});
        tr.rx_events.push_back(evt);
        hci.poll(90);
        CHECK(tr.last_cmd(addr == peer ? bt::kHciOpAcceptConnectionReq : bt::kHciOpRejectConnectionReq));
        if (addr == peer) {
            const auto* accept = tr.last_cmd(bt::kHciOpAcceptConnectionReq);
            CHECK(accept && accept->size() == 10 && accept->back() == 0);
        }
    }
    inject_classic_conn(tr, hci, 0, peer);
    auto* c = hci.find_connection(0);
    CHECK(c && rc.connected(hci, fresh, *c));
    CHECK(tr.last_cmd(bt::kHciOpSetConnEncryption));
    bt::L2cap channels(&hci);
    bt::L2capCallbacks listener{};
    listener.ctx = &hci;
    listener.accept = [](void* ctx, uint16_t handle, uint16_t) {
        auto* link = static_cast<bt::Hci*>(ctx)->find_connection(handle);
        return link && link->encrypted && handle == 0;
    };
    CHECK(channels.register_psm(bt::kPsmHidCtrl, listener));
    const uint8_t request[] = {8,0, 1,0, bt::kL2capConnReq,1, 4,0, 0x11,0, 0x42,0};
    channels.on_acl_rx(0, request, sizeof(request));
    CHECK(!channels.find_channel(bt::L2cap::kBaseDynCid));
    CHECK(!rc.ready(hci, fresh));
    tr.rx_events.push_back({bt::kHciEvtEncryptionChange, 4, 0, 0, 0, 1});
    hci.poll(120);
    CHECK(rc.ready(hci, fresh));
    channels.on_acl_rx(0, request, sizeof(request));
    CHECK(channels.find_channel(bt::L2cap::kBaseDynCid));
    channels.on_acl_rx(0, request, sizeof(request));
    CHECK(!channels.find_channel(bt::L2cap::kBaseDynCid + 1));
    CHECK(!rc.ready(hci, fresh));
    CHECK(fresh.remove_bond(peer));
    rc.listen(hci, fresh);
    CHECK(!rc.listening && !rc.allow(fresh, peer));
    n = file.encode(fresh, local, peer, profile);
    smp.clear_bonds();
    CHECK(file.decode(n, smp, local, restored, profile));
    CHECK(!smp.bond_count() && profile == bt::BondStore::None);
}


static void test_classic_pairing_sequence() {
    MockHciTransport tr;
    bt::Hci hci(&tr);
    init_hci(tr, hci);
    constexpr uint16_t handle = 0x0100;
    const bt::BdAddr pad = {{1, 2, 3, 4, 5, 6}};
    inject_classic_conn(tr, hci, handle, pad);
    CHECK(hci.pair_classic(handle));
    CHECK(tr.has_cmd(bt::kHciOpAuthenticationRequested));
    CHECK(!tr.has_cmd(bt::kHciOpSetConnEncryption));

    // A failure releases the pending request and leaves the link unencrypted.
    tr.rx_events.push_back({bt::kHciEvtAuthenticationComplete, 3, 0x05, 0, 1});
    hci.poll(100);
    CHECK(!tr.has_cmd(bt::kHciOpSetConnEncryption));
    CHECK(hci.pair_classic(handle));

    tr.rx_events.push_back({bt::kHciEvtAuthenticationComplete, 3, 0, 1, 1});
    hci.poll(100);
    CHECK(!tr.has_cmd(bt::kHciOpSetConnEncryption));
    tr.rx_events.push_back({bt::kHciEvtAuthenticationComplete, 3, 0, 0, 1});
    hci.poll(100);
    CHECK(tr.has_cmd(bt::kHciOpSetConnEncryption));
    const auto& cmd = tr.tx_cmds.back();
    CHECK(cmd.size() == 6 && rd_le16(cmd.data() + 3) == handle && cmd[5] == 1);
}

void test_l2cap_timeouts_and_fragment_failure() {
    MockHciTransport tr;
    bt::Hci hci(&tr);
    bt::L2cap l2cap(&hci);
    init_hci(tr, hci);
    constexpr uint16_t handle = 0x0042;
    const uint16_t cid = l2cap.connect(handle, 0x1001, 64, {});
    CHECK(cid != 0);
    const bt::L2cap::Channel* ch = l2cap.find_channel(cid);
    CHECK(ch && ch->state == bt::L2cap::ChannelState::kWaitConnect);

    std::vector<uint8_t> req;
    CHECK(extract_last_tx_l2cap(tr, bt::kCidL2capSig, req) && req.size() == 8);
    const uint8_t id = req[1]; // signaling code, id, length, PSM, local CID
    std::vector<uint8_t> rsp(8);
    wr_le16(rsp.data(), cid);          // remote CID
    wr_le16(rsp.data() + 2, cid);      // source CID
    wr_le16(rsp.data() + 4, 0);        // success
    tr.push_l2cap_sig_rx(handle, bt::kL2capConnRsp, static_cast<uint8_t>(id + 1), rsp);
    hci.poll(1);
    ch = l2cap.find_channel(cid);
    CHECK(ch && ch->state == bt::L2cap::ChannelState::kWaitConnect);

    tr.push_l2cap_sig_rx(handle, bt::kL2capConnRsp, id, rsp);
    hci.poll(2);
    ch = l2cap.find_channel(cid);
    CHECK(ch && ch->state == bt::L2cap::ChannelState::kConfig);

    const size_t sent0 = tr.tx_acls.size();
    l2cap.poll(1000); // first retry
    CHECK(tr.tx_acls.size() > sent0 && l2cap.find_channel(cid) != nullptr);
    l2cap.poll(3000); // second retry
    CHECK(l2cap.find_channel(cid) != nullptr);
    l2cap.poll(6999);
    CHECK(l2cap.find_channel(cid) != nullptr);
    l2cap.poll(7000); // bounded retries are over: the channel closes
    CHECK(l2cap.find_channel(cid) == nullptr);

    const bt::BdAddr peer = {{1, 2, 3, 4, 5, 6}};
    inject_classic_conn(tr, hci, handle, peer);
    tr.fail_acl_after = tr.tx_acls.size() + 1;
    uint8_t payload[2048]{}; // more than one fragment
    CHECK(!hci.send_acl(handle, payload, sizeof(payload)));
    CHECK(hci.find_connection(handle) == nullptr);
}

int main() {
    test_bond_store();
    test_hci_init_and_discovery();
    test_classic_pairing_sequence();
    test_l2cap_and_acl_frag();
    test_l2cap_timeouts_and_fragment_failure();
    test_security_classic_and_ble_smp();
    test_sdp_and_gatt();
    test_hid_classic_and_hogp();
    test_xbox_pad();
    test_sbc_and_a2dp();
    test_aptx_codec();
    test_a2dp_multi_sep_aptx();
    test_btmtk_driver();

    std::printf("test-bt: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
