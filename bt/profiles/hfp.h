// Bluetooth HFP 1.7 (Hands-Free Profile):
// - GSM 07.10 / RFCOMM Multiplexer (L2CAP PSM 0x0003)
// - HFP 1.7 AT Command & SLC State Machine
// - SCO Audio Codecs: CVSD 8 kHz & mSBC Wideband 16 kHz over H2 Header
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bt/profiles/sbc.h"

namespace bt {

// ============================================================================
// 1. RFCOMM Multiplexer (GSM 07.10 over L2CAP PSM 0x0003)
// ============================================================================

constexpr uint8_t kRfcommSabm = 0x2Fu;
constexpr uint8_t kRfcommUa   = 0x63u;
constexpr uint8_t kRfcommDm   = 0x0Fu;
constexpr uint8_t kRfcommDisc = 0x43u;
constexpr uint8_t kRfcommUih  = 0xEFu;
constexpr uint8_t kRfcommPf   = 0x10u;

// RFCOMM Multiplexer Control Channel (DLCI 0) command types (with EA=1, CR=1 for cmd)
constexpr uint8_t kRfcommMccPn  = 0x83u; // Parameter Negotiation
constexpr uint8_t kRfcommMccMsc = 0xE3u; // Modem Status Command
constexpr uint8_t kRfcommMccRls = 0x53u; // Remote Line Status
constexpr uint8_t kRfcommMccRpn = 0x93u; // Remote Port Negotiation
constexpr uint8_t kRfcommMccNsc = 0x11u; // Non-Supported Command

struct RfcommCallbacks {
    void* ctx = nullptr;
    bool (*send_l2cap)(void* ctx, const uint8_t* data, size_t len) = nullptr;
    void (*on_dlc_open)(void* ctx, uint8_t dlci, uint8_t server_channel) = nullptr;
    void (*on_dlc_data)(void* ctx, uint8_t dlci, const uint8_t* data, size_t len) = nullptr;
    void (*on_dlc_close)(void* ctx, uint8_t dlci) = nullptr;
};

class Rfcomm {
public:
    static constexpr size_t   kMaxFrameSize     = 512u;
    static constexpr uint16_t kDefaultMtu       = 127u;
    static constexpr uint8_t  kInitialCredits   = 7u;

    enum class State : uint8_t {
        kIdle = 0,
        kWaitMuxUa,
        kWaitPnRsp,
        kWaitDlcUa,
        kOpen,
    };

    Rfcomm() = default;
    explicit Rfcomm(const RfcommCallbacks& cb) : cb_(cb) {}

    void set_callbacks(const RfcommCallbacks& cb) { cb_ = cb; }

    void reset() {
        state_ = State::kIdle;
        initiator_ = true;
        mux_open_ = false;
        credit_flow_ = false;
        server_channel_ = 0;
        dlci_ = 0;
        mtu_ = kDefaultMtu;
        tx_credits_ = 0;
        rx_credits_ = 0;
    }

    State state() const { return state_; }
    bool is_open() const { return state_ == State::kOpen; }
    uint8_t active_dlci() const { return dlci_; }
    uint8_t server_channel() const { return server_channel_; }
    uint16_t mtu() const { return mtu_; }
    uint8_t tx_credits() const { return tx_credits_; }

    // Standard GSM 07.10 / RFCOMM CRC-8 (reversed polynomial 0xE0)
    static uint8_t compute_fcs(const uint8_t* data, size_t len) {
        uint8_t crc = 0xFFu;
        for (size_t i = 0; i < len; ++i) {
            crc ^= data[i];
            for (int b = 0; b < 8; ++b) {
                crc = (crc & 0x01u) ? static_cast<uint8_t>((crc >> 1) ^ 0xE0u)
                                    : static_cast<uint8_t>(crc >> 1);
            }
        }
        return static_cast<uint8_t>(0xFFu - crc);
    }

    static bool verify_fcs(const uint8_t* data, size_t len, uint8_t fcs) {
        uint8_t crc = 0xFFu;
        for (size_t i = 0; i < len; ++i) {
            crc ^= data[i];
            for (int b = 0; b < 8; ++b) {
                crc = (crc & 0x01u) ? static_cast<uint8_t>((crc >> 1) ^ 0xE0u)
                                    : static_cast<uint8_t>(crc >> 1);
            }
        }
        crc ^= fcs;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x01u) ? static_cast<uint8_t>((crc >> 1) ^ 0xE0u)
                                : static_cast<uint8_t>(crc >> 1);
        }
        return crc == 0xCFu;
    }

    // Initiate RFCOMM connection to remote server channel (1..30)
    bool connect_channel(uint8_t server_ch, uint16_t desired_mtu = 256u) {
        if (server_ch == 0u || server_ch > 30u || !cb_.send_l2cap) return false;
        reset();
        initiator_ = true;
        server_channel_ = server_ch;
        // Initiator opening channel on responder: direction bit D = 0
        dlci_ = static_cast<uint8_t>(server_ch << 1);
        mtu_ = (desired_mtu > kMaxFrameSize) ? static_cast<uint16_t>(kMaxFrameSize) : desired_mtu;
        if (mtu_ < 23u) mtu_ = 23u;
        state_ = State::kWaitMuxUa;
        return send_ctrl_frame(0u, kRfcommSabm | kRfcommPf, true);
    }

    bool disconnect() {
        if (state_ == State::kIdle) return true;
        if (dlci_ != 0u && state_ == State::kOpen) {
            (void)send_ctrl_frame(dlci_, kRfcommDisc | kRfcommPf, true);
        }
        if (mux_open_) {
            (void)send_ctrl_frame(0u, kRfcommDisc | kRfcommPf, true);
        }
        const uint8_t old_dlci = dlci_;
        reset();
        if (old_dlci != 0u && cb_.on_dlc_close) cb_.on_dlc_close(cb_.ctx, old_dlci);
        return true;
    }

    // Send user payload over the active open DLC (splits into MTU-sized UIH frames)
    bool send_data(const uint8_t* data, size_t len) {
        if (state_ != State::kOpen || !data || len == 0u || !cb_.send_l2cap) return false;
        size_t off = 0;
        while (off < len) {
            if (credit_flow_ && tx_credits_ == 0u) return false;
            size_t chunk = len - off;
            if (chunk > mtu_) chunk = mtu_;
            if (!send_uih(dlci_, data + off, chunk, 0u)) return false;
            if (credit_flow_ && tx_credits_ > 0u) --tx_credits_;
            off += chunk;
        }
        return true;
    }

    // Inbound L2CAP PDU on PSM 0x0003
    void on_l2cap_data(const uint8_t* data, size_t len) {
        if (!data || len < 4u) return;

        const uint8_t addr = data[0];
        const uint8_t ctrl = data[1];
        const uint8_t dlci = static_cast<uint8_t>((addr >> 2) & 0x3Fu);
        const uint8_t ftype = static_cast<uint8_t>(ctrl & ~kRfcommPf);
        const bool pf = (ctrl & kRfcommPf) != 0u;

        // Parse 1- or 2-byte length field
        size_t hdr_len = 3u;
        uint16_t payload_len = 0u;
        if (data[2] & 0x01u) {
            payload_len = static_cast<uint16_t>(data[2] >> 1);
        } else {
            if (len < 5u) return;
            hdr_len = 4u;
            payload_len = static_cast<uint16_t>((data[2] >> 1) | (static_cast<uint16_t>(data[3]) << 7));
        }

        const size_t fcs_hdr_len = (ftype == kRfcommUih) ? 2u : hdr_len;
        const bool has_credits = (ftype == kRfcommUih && pf && credit_flow_ && dlci != 0u);
        const size_t credit_bytes = has_credits ? 1u : 0u;
        const size_t expected_len = hdr_len + credit_bytes + payload_len + 1u;
        if (len < expected_len) return;

        const uint8_t rx_fcs = data[expected_len - 1u];
        if (!verify_fcs(data, fcs_hdr_len, rx_fcs)) return;

        const uint8_t* payload = data + hdr_len + credit_bytes;

        if (ftype == kRfcommSabm) {
            if (dlci == 0u) {
                initiator_ = false;
                mux_open_ = true;
                send_ctrl_frame(0u, kRfcommUa | kRfcommPf, false);
            } else {
                dlci_ = dlci;
                server_channel_ = static_cast<uint8_t>(dlci >> 1);
                state_ = State::kOpen;
                send_ctrl_frame(dlci, kRfcommUa | kRfcommPf, false);
                send_msc(dlci, true);
                if (cb_.on_dlc_open) cb_.on_dlc_open(cb_.ctx, dlci_, server_channel_);
            }
            return;
        }

        if (ftype == kRfcommUa) {
            if (dlci == 0u && state_ == State::kWaitMuxUa) {
                mux_open_ = true;
                state_ = State::kWaitPnRsp;
                send_pn(dlci_, mtu_, kInitialCredits);
            } else if (dlci == dlci_ && state_ == State::kWaitDlcUa) {
                state_ = State::kOpen;
                send_msc(dlci_, true);
                if (cb_.on_dlc_open) cb_.on_dlc_open(cb_.ctx, dlci_, server_channel_);
            }
            return;
        }

        if (ftype == kRfcommDm || ftype == kRfcommDisc) {
            if (ftype == kRfcommDisc) {
                send_ctrl_frame(dlci, kRfcommUa | kRfcommPf, false);
            }
            if (dlci == 0u || dlci == dlci_) {
                const uint8_t old_dlci = dlci_;
                reset();
                if (old_dlci != 0u && cb_.on_dlc_close) cb_.on_dlc_close(cb_.ctx, old_dlci);
            }
            return;
        }

        if (ftype == kRfcommUih) {
            if (dlci == 0u) {
                handle_mcc(payload, payload_len);
                return;
            }
            if (has_credits) {
                const uint8_t granted = data[hdr_len];
                if (static_cast<uint16_t>(tx_credits_) + granted > 255u) tx_credits_ = 255u;
                else tx_credits_ = static_cast<uint8_t>(tx_credits_ + granted);
            }
            if (payload_len > 0u) {
                if (credit_flow_ && rx_credits_ > 0u) --rx_credits_;
                if (cb_.on_dlc_data) cb_.on_dlc_data(cb_.ctx, dlci, payload, payload_len);
                // Replenish local RX credits proactively
                if (credit_flow_ && rx_credits_ <= 2u) {
                    const uint8_t add = static_cast<uint8_t>(kInitialCredits - rx_credits_);
                    if (send_uih(dlci_, nullptr, 0u, add)) {
                        rx_credits_ = static_cast<uint8_t>(rx_credits_ + add);
                    }
                }
            }
        }
    }

private:
    uint8_t make_addr(uint8_t dlci, bool is_cmd) const {
        const uint8_t cr = (initiator_ == is_cmd) ? 1u : 0u;
        return static_cast<uint8_t>((dlci << 2) | (cr << 1) | 0x01u);
    }

    bool send_ctrl_frame(uint8_t dlci, uint8_t ctrl, bool is_cmd) {
        if (!cb_.send_l2cap) return false;
        uint8_t pkt[4];
        pkt[0] = make_addr(dlci, is_cmd);
        pkt[1] = ctrl;
        pkt[2] = 0x01u; // length = 0, EA = 1
        pkt[3] = compute_fcs(pkt, 3u);
        return cb_.send_l2cap(cb_.ctx, pkt, 4u);
    }

    bool send_uih(uint8_t dlci, const uint8_t* payload, size_t len, uint8_t grant_credits) {
        if (!cb_.send_l2cap || len > kMaxFrameSize) return false;
        uint8_t pkt[kMaxFrameSize + 8u];
        size_t pos = 0;
        pkt[pos++] = make_addr(dlci, true);
        const bool with_credit = (dlci != 0u && credit_flow_ && grant_credits > 0u);
        pkt[pos++] = with_credit ? static_cast<uint8_t>(kRfcommUih | kRfcommPf) : kRfcommUih;
        if (len < 128u) {
            pkt[pos++] = static_cast<uint8_t>((len << 1) | 0x01u);
        } else {
            pkt[pos++] = static_cast<uint8_t>((len & 0x7Fu) << 1);
            pkt[pos++] = static_cast<uint8_t>((len >> 7) & 0xFFu);
        }
        if (with_credit) {
            pkt[pos++] = grant_credits;
        }
        for (size_t i = 0; i < len; ++i) pkt[pos++] = payload[i];
        pkt[pos++] = compute_fcs(pkt, 2u);
        return cb_.send_l2cap(cb_.ctx, pkt, pos);
    }

    bool send_pn(uint8_t dlci, uint16_t mtu, uint8_t init_credits) {
        uint8_t mcc[10]{};
        mcc[0] = kRfcommMccPn; // PN command (EA=1, CR=1)
        mcc[1] = static_cast<uint8_t>((8u << 1) | 0x01u);
        mcc[2] = static_cast<uint8_t>(dlci & 0x3Fu);
        mcc[3] = 0xF0u; // Credit-based flow control request
        mcc[4] = 0x07u; // Priority
        mcc[5] = 0x00u; // T1
        mcc[6] = static_cast<uint8_t>(mtu & 0xFFu);
        mcc[7] = static_cast<uint8_t>((mtu >> 8) & 0xFFu);
        mcc[8] = 0x00u; // N2
        mcc[9] = init_credits;
        rx_credits_ = init_credits;
        return send_uih(0u, mcc, sizeof(mcc), 0u);
    }

    bool send_msc(uint8_t dlci, bool is_cmd) {
        uint8_t mcc[4]{};
        mcc[0] = is_cmd ? kRfcommMccMsc : static_cast<uint8_t>(kRfcommMccMsc & ~0x02u);
        mcc[1] = static_cast<uint8_t>((2u << 1) | 0x01u);
        mcc[2] = static_cast<uint8_t>((dlci << 2) | 0x03u); // EA=1, CR=1
        mcc[3] = 0x8Du; // DV | RTR | RTC | EA
        return send_uih(0u, mcc, sizeof(mcc), 0u);
    }

    void handle_mcc(const uint8_t* p, size_t len) {
        if (len < 2u) return;
        const uint8_t mtype = p[0];
        const bool is_cmd = (mtype & 0x02u) != 0u;
        const uint8_t mlen = static_cast<uint8_t>(p[1] >> 1);
        if (2u + mlen > len) return;
        const uint8_t* v = p + 2;

        if ((mtype & 0xFCu) == (kRfcommMccPn & 0xFCu) && mlen >= 8u) {
            const uint8_t target_dlci = v[0] & 0x3Fu;
            const uint8_t conv = v[1] & 0xF0u;
            uint16_t peer_mtu = static_cast<uint16_t>(v[4]) | (static_cast<uint16_t>(v[5]) << 8);
            if (peer_mtu == 0u || peer_mtu > kMaxFrameSize) peer_mtu = kDefaultMtu;

            if (!is_cmd) {
                // PN Response to our outgoing PN
                if (state_ == State::kWaitPnRsp && target_dlci == dlci_) {
                    if (peer_mtu < mtu_) mtu_ = peer_mtu;
                    credit_flow_ = (conv == 0xE0u || conv == 0xF0u);
                    tx_credits_ = v[7];
                    state_ = State::kWaitDlcUa;
                    send_ctrl_frame(dlci_, kRfcommSabm | kRfcommPf, true);
                }
            } else {
                // Incoming PN Command -> accept with PN Response
                dlci_ = target_dlci;
                server_channel_ = static_cast<uint8_t>(target_dlci >> 1);
                mtu_ = peer_mtu;
                credit_flow_ = (conv == 0xF0u);
                tx_credits_ = v[7];
                rx_credits_ = kInitialCredits;
                uint8_t rsp[10]{};
                rsp[0] = static_cast<uint8_t>(kRfcommMccPn & ~0x02u); // PN response
                rsp[1] = static_cast<uint8_t>((8u << 1) | 0x01u);
                rsp[2] = target_dlci;
                rsp[3] = credit_flow_ ? 0xE0u : 0x00u;
                rsp[4] = v[2];
                rsp[5] = 0x00u;
                rsp[6] = static_cast<uint8_t>(mtu_ & 0xFFu);
                rsp[7] = static_cast<uint8_t>((mtu_ >> 8) & 0xFFu);
                rsp[8] = 0x00u;
                rsp[9] = credit_flow_ ? kInitialCredits : 0u;
                send_uih(0u, rsp, sizeof(rsp), 0u);
            }
            return;
        }

        if ((mtype & 0xFCu) == (kRfcommMccMsc & 0xFCu) && mlen >= 2u) {
            if (is_cmd) {
                // Echo MSC response
                uint8_t rsp[4]{};
                rsp[0] = static_cast<uint8_t>(kRfcommMccMsc & ~0x02u);
                rsp[1] = static_cast<uint8_t>((2u << 1) | 0x01u);
                rsp[2] = v[0];
                rsp[3] = v[1];
                send_uih(0u, rsp, sizeof(rsp), 0u);
            }
            return;
        }

        if (is_cmd) {
            // Non-Supported Command response
            uint8_t nsc[3] = {kRfcommMccNsc, static_cast<uint8_t>((1u << 1) | 0x01u), mtype};
            send_uih(0u, nsc, sizeof(nsc), 0u);
        }
    }

    RfcommCallbacks cb_{};
    State    state_ = State::kIdle;
    bool     initiator_ = true;
    bool     mux_open_ = false;
    bool     credit_flow_ = false;
    uint8_t  server_channel_ = 0;
    uint8_t  dlci_ = 0;
    uint16_t mtu_ = kDefaultMtu;
    uint8_t  tx_credits_ = 0;
    uint8_t  rx_credits_ = 0;
};

// ============================================================================
// 2. HFP 1.7 Hands-Free Unit AT Command State Machine
// ============================================================================

// HFP 1.7 HF Supported Features (AT+BRSF)
constexpr uint32_t kHfpHfFeatEcNr         = 1u << 0;
constexpr uint32_t kHfpHfFeatCallWaiting  = 1u << 1;
constexpr uint32_t kHfpHfFeatCli          = 1u << 2;
constexpr uint32_t kHfpHfFeatVoiceRec     = 1u << 3;
constexpr uint32_t kHfpHfFeatRemoteVol    = 1u << 4;
constexpr uint32_t kHfpHfFeatEnhCallStat  = 1u << 5;
constexpr uint32_t kHfpHfFeatEnhCallCtrl  = 1u << 6;
constexpr uint32_t kHfpHfFeatCodecNeg     = 1u << 7;
constexpr uint32_t kHfpHfFeatDefault =
    kHfpHfFeatEcNr | kHfpHfFeatCallWaiting | kHfpHfFeatCli |
    kHfpHfFeatRemoteVol | kHfpHfFeatEnhCallStat | kHfpHfFeatCodecNeg;

// HFP 1.7 AG Supported Features (+BRSF)
constexpr uint32_t kHfpAgFeatThreeWay     = 1u << 0;
constexpr uint32_t kHfpAgFeatEcNr         = 1u << 1;
constexpr uint32_t kHfpAgFeatInbandRing   = 1u << 3;
constexpr uint32_t kHfpAgFeatCodecNeg     = 1u << 9;

enum class HfpScoCodec : uint8_t {
    kCvsd = 1, // 8 kHz narrowband CVSD
    kMsbc = 2, // 16 kHz wideband mSBC
};

inline const char* sco_codec_name(HfpScoCodec c) {
    return (c == HfpScoCodec::kMsbc) ? "msbc" : "cvsd";
}

enum class HfpSlcState : uint8_t {
    kIdle = 0,
    kWaitBrsf,
    kWaitBac,
    kWaitCindTest,
    kWaitCindRead,
    kWaitCmer,
    kWaitChldTest,
    kReady,
};

inline const char* hfp_slc_state_name(HfpSlcState s) {
    switch (s) {
        case HfpSlcState::kIdle:         return "idle";
        case HfpSlcState::kWaitBrsf:     return "brsf";
        case HfpSlcState::kWaitBac:      return "bac";
        case HfpSlcState::kWaitCindTest: return "cind_test";
        case HfpSlcState::kWaitCindRead: return "cind_read";
        case HfpSlcState::kWaitCmer:     return "cmer";
        case HfpSlcState::kWaitChldTest: return "chld_test";
        case HfpSlcState::kReady:        return "ready";
    }
    return "idle";
}

struct HfpIndicators {
    uint8_t service   = 0; // 0..1
    uint8_t call      = 0; // 0=none, 1=active
    uint8_t callsetup = 0; // 0=none, 1=incoming, 2=outgoing, 3=alerting
    uint8_t callheld  = 0; // 0=none, 1=active+held, 2=held only
    uint8_t signal    = 0; // 0..5
    uint8_t roam      = 0; // 0..1
    uint8_t battchg   = 0; // 0..5
};

struct HfpCallbacks {
    void* ctx = nullptr;
    bool (*send_at)(void* ctx, const char* data, size_t len) = nullptr;
    void (*on_slc_ready)(void* ctx) = nullptr;
    void (*on_codec_selected)(void* ctx, HfpScoCodec codec) = nullptr;
    void (*on_indicators)(void* ctx, const HfpIndicators& ind) = nullptr;
    void (*on_ring)(void* ctx, const char* caller_id) = nullptr;
    void (*on_volume)(void* ctx, uint8_t speaker_gain, uint8_t mic_gain) = nullptr;
};

class HfpUnit {
public:
    static constexpr size_t kLineBufCap = 256u;

    HfpUnit() = default;
    explicit HfpUnit(const HfpCallbacks& cb) : cb_(cb) {}

    void set_callbacks(const HfpCallbacks& cb) { cb_ = cb; }
    void set_hf_features(uint32_t feat) { hf_features_ = feat; }

    void reset() {
        slc_ = HfpSlcState::kIdle;
        ag_features_ = 0;
        codec_ = HfpScoCodec::kCvsd;
        ind_ = HfpIndicators{};
        idx_service_ = idx_call_ = idx_callsetup_ = idx_callheld_ = 0;
        idx_signal_ = idx_roam_ = idx_battchg_ = 0;
        speaker_gain_ = 12;
        mic_gain_ = 12;
        ringing_ = false;
        inband_ring_ = false;
        ring_count_ = 0;
        caller_id_[0] = '\0';
        line_len_ = 0;
        at_busy_ = false;
        ok_count_ = 0;
        err_count_ = 0;
    }

    HfpSlcState slc_state() const { return slc_; }
    bool is_ready() const { return slc_ == HfpSlcState::kReady; }
    uint32_t ag_features() const { return ag_features_; }
    HfpScoCodec active_codec() const { return codec_; }
    const HfpIndicators& indicators() const { return ind_; }
    uint8_t speaker_gain() const { return speaker_gain_; }
    uint8_t mic_gain() const { return mic_gain_; }
    bool ringing() const { return ringing_; }
    bool inband_ring() const { return inband_ring_; }
    uint32_t ring_count() const { return ring_count_; }
    const char* caller_id() const { return caller_id_; }
    uint32_t ok_count() const { return ok_count_; }
    uint32_t error_count() const { return err_count_; }

    // Start HFP 1.7 Service Level Connection initialization (AT+BRSF -> ... -> AT+CMER)
    bool start_slc() {
        reset();
        slc_ = HfpSlcState::kWaitBrsf;
        char cmd[32];
        const size_t n = fmt_u32_cmd(cmd, "AT+BRSF=", hf_features_);
        return transmit_at(cmd, n);
    }

    // Call control & volume AT commands (usable once SLC is established)
    bool answer() {
        ringing_ = false;
        return send_literal("ATA\r");
    }

    bool hangup() {
        ringing_ = false;
        return send_literal("AT+CHUP\r");
    }

    bool dial(const char* number) {
        if (!number || !number[0]) return false;
        char cmd[64];
        size_t p = 0;
        cmd[p++] = 'A'; cmd[p++] = 'T'; cmd[p++] = 'D';
        for (size_t i = 0; number[i] && p + 3u < sizeof(cmd); ++i) {
            const char c = number[i];
            if ((c >= '0' && c <= '9') || c == '+' || c == '*' || c == '#') {
                cmd[p++] = c;
            }
        }
        cmd[p++] = ';';
        cmd[p++] = '\r';
        return transmit_at(cmd, p);
    }

    bool redial() { return send_literal("AT+BLDN\r"); }

    bool send_chld(uint8_t op) {
        if (op > 4u) return false;
        char cmd[16];
        const size_t n = fmt_u32_cmd(cmd, "AT+CHLD=", op);
        return transmit_at(cmd, n);
    }

    bool set_speaker_gain(uint8_t gain) {
        if (gain > 15u) gain = 15u;
        speaker_gain_ = gain;
        char cmd[16];
        const size_t n = fmt_u32_cmd(cmd, "AT+VGS=", gain);
        return transmit_at(cmd, n);
    }

    bool set_mic_gain(uint8_t gain) {
        if (gain > 15u) gain = 15u;
        mic_gain_ = gain;
        char cmd[16];
        const size_t n = fmt_u32_cmd(cmd, "AT+VGM=", gain);
        return transmit_at(cmd, n);
    }

    bool request_codec_connection() {
        return send_literal("AT+BCC\r");
    }

    bool select_codec(HfpScoCodec codec) {
        codec_ = codec;
        char cmd[16];
        const size_t n = fmt_u32_cmd(cmd, "AT+BCS=", static_cast<uint32_t>(codec));
        return transmit_at(cmd, n);
    }

    bool send_dtmf(char digit) {
        if (!((digit >= '0' && digit <= '9') || digit == '*' || digit == '#' ||
              (digit >= 'A' && digit <= 'D'))) return false;
        char cmd[10] = {'A','T','+','V','T','S','=', digit, '\r', '\0'};
        return transmit_at(cmd, 9u);
    }

    bool send_raw_at(const char* s, size_t len) {
        if (!s || len == 0u) return false;
        return transmit_at(s, len);
    }

    // Feed inbound RFCOMM byte stream from Audio Gateway
    void on_rfcomm_data(const uint8_t* data, size_t len) {
        if (!data || len == 0u) return;
        for (size_t i = 0; i < len; ++i) {
            const char c = static_cast<char>(data[i]);
            if (c == '\r' || c == '\n') {
                if (line_len_ > 0u) {
                    char local[kLineBufCap];
                    const size_t n = line_len_;
                    for (size_t j = 0; j < n; ++j) local[j] = line_buf_[j];
                    local[n] = '\0';
                    line_len_ = 0u; // Clear before callback so reentrant RX is safe
                    handle_line(local, n);
                }
            } else if (line_len_ + 1u < kLineBufCap) {
                line_buf_[line_len_++] = c;
            }
        }
    }

private:
    static bool str_eq(const char* a, size_t alen, const char* lit) {
        size_t i = 0;
        while (lit[i]) {
            if (i >= alen || a[i] != lit[i]) return false;
            ++i;
        }
        return i == alen;
    }

    static bool str_starts(const char* a, size_t alen, const char* pre) {
        size_t i = 0;
        while (pre[i]) {
            if (i >= alen || a[i] != pre[i]) return false;
            ++i;
        }
        return true;
    }

    static bool parse_u32(const char* s, size_t len, size_t& pos, uint32_t& out) {
        while (pos < len && (s[pos] == ' ' || s[pos] == '\t')) ++pos;
        if (pos >= len || s[pos] < '0' || s[pos] > '9') return false;
        uint32_t v = 0;
        while (pos < len && s[pos] >= '0' && s[pos] <= '9') {
            v = v * 10u + static_cast<uint32_t>(s[pos] - '0');
            ++pos;
        }
        out = v;
        return true;
    }

    static size_t fmt_u32_cmd(char* dst, const char* prefix, uint32_t val) {
        size_t p = 0;
        while (prefix[p]) { dst[p] = prefix[p]; ++p; }
        char rev[12];
        size_t rn = 0;
        if (val == 0u) {
            rev[rn++] = '0';
        } else {
            while (val > 0u && rn < sizeof(rev)) {
                rev[rn++] = static_cast<char>('0' + (val % 10u));
                val /= 10u;
            }
        }
        while (rn > 0u) dst[p++] = rev[--rn];
        dst[p++] = '\r';
        dst[p] = '\0';
        return p;
    }

    bool transmit_at(const char* data, size_t len) {
        if (!cb_.send_at) return false;
        at_busy_ = true;
        return cb_.send_at(cb_.ctx, data, len);
    }

    bool send_literal(const char* s) {
        size_t n = 0;
        while (s[n]) ++n;
        return transmit_at(s, n);
    }

    void apply_indicator(uint8_t idx, uint8_t val) {
        if (idx == 0u) return;
        if (idx == idx_service_)   ind_.service = val;
        if (idx == idx_call_) {
            ind_.call = val;
            if (val != 0u) ringing_ = false;
        }
        if (idx == idx_callsetup_) {
            ind_.callsetup = val;
            if (val == 0u) ringing_ = false;
        }
        if (idx == idx_callheld_)  ind_.callheld = val;
        if (idx == idx_signal_)    ind_.signal = val;
        if (idx == idx_roam_)      ind_.roam = val;
        if (idx == idx_battchg_)   ind_.battchg = val;
    }

    void parse_cind_test(const char* s, size_t len) {
        // Parse: ("call",(0,1)),("callsetup",(0-3)),...
        uint8_t idx = 0;
        size_t i = 0;
        while (i < len) {
            if (s[i] == '"') {
                ++i;
                const size_t start = i;
                while (i < len && s[i] != '"') ++i;
                const size_t nlen = i - start;
                if (i < len && s[i] == '"') ++i;
                ++idx;
                const char* name = s + start;
                if (str_eq(name, nlen, "service"))        idx_service_ = idx;
                else if (str_eq(name, nlen, "call"))      idx_call_ = idx;
                else if (str_eq(name, nlen, "callsetup")) idx_callsetup_ = idx;
                else if (str_eq(name, nlen, "call_setup"))idx_callsetup_ = idx;
                else if (str_eq(name, nlen, "callheld"))  idx_callheld_ = idx;
                else if (str_eq(name, nlen, "signal"))    idx_signal_ = idx;
                else if (str_eq(name, nlen, "roam"))      idx_roam_ = idx;
                else if (str_eq(name, nlen, "battchg"))   idx_battchg_ = idx;
            } else {
                ++i;
            }
        }
    }

    void parse_cind_values(const char* s, size_t len) {
        size_t pos = 0;
        uint8_t idx = 1;
        while (pos < len) {
            uint32_t v = 0;
            if (parse_u32(s, len, pos, v)) {
                apply_indicator(idx, static_cast<uint8_t>(v));
                ++idx;
            }
            while (pos < len && s[pos] != ',') ++pos;
            if (pos < len && s[pos] == ',') ++pos;
        }
        if (cb_.on_indicators) cb_.on_indicators(cb_.ctx, ind_);
    }

    void advance_slc_on_ok() {
        switch (slc_) {
            case HfpSlcState::kWaitBrsf:
                if ((ag_features_ & kHfpAgFeatCodecNeg) && (hf_features_ & kHfpHfFeatCodecNeg)) {
                    slc_ = HfpSlcState::kWaitBac;
                    (void)send_literal("AT+BAC=1,2\r");
                } else {
                    slc_ = HfpSlcState::kWaitCindTest;
                    (void)send_literal("AT+CIND=?\r");
                }
                break;

            case HfpSlcState::kWaitBac:
                slc_ = HfpSlcState::kWaitCindTest;
                (void)send_literal("AT+CIND=?\r");
                break;

            case HfpSlcState::kWaitCindTest:
                slc_ = HfpSlcState::kWaitCindRead;
                (void)send_literal("AT+CIND?\r");
                break;

            case HfpSlcState::kWaitCindRead:
                slc_ = HfpSlcState::kWaitCmer;
                (void)send_literal("AT+CMER=3,0,0,1\r");
                break;

            case HfpSlcState::kWaitCmer:
                if (ag_features_ & kHfpAgFeatThreeWay) {
                    slc_ = HfpSlcState::kWaitChldTest;
                    (void)send_literal("AT+CHLD=?\r");
                } else {
                    slc_ = HfpSlcState::kReady;
                    if (cb_.on_slc_ready) cb_.on_slc_ready(cb_.ctx);
                }
                break;

            case HfpSlcState::kWaitChldTest:
                slc_ = HfpSlcState::kReady;
                if (cb_.on_slc_ready) cb_.on_slc_ready(cb_.ctx);
                break;

            default:
                break;
        }
    }

    void handle_line(const char* line, size_t len) {
        // Trim leading spaces
        while (len > 0u && (*line == ' ' || *line == '\t')) { ++line; --len; }
        if (len == 0u) return;

        if (str_eq(line, len, "OK")) {
            ++ok_count_;
            at_busy_ = false;
            if (slc_ != HfpSlcState::kIdle && slc_ != HfpSlcState::kReady) {
                advance_slc_on_ok();
            }
            return;
        }
        if (str_eq(line, len, "ERROR") || str_starts(line, len, "+CME ERROR:")) {
            ++err_count_;
            at_busy_ = false;
            // If AT+BAC or AT+CHLD=? is rejected by an older AG, proceed gracefully
            if (slc_ == HfpSlcState::kWaitBac) {
                slc_ = HfpSlcState::kWaitCindTest;
                (void)send_literal("AT+CIND=?\r");
            } else if (slc_ == HfpSlcState::kWaitChldTest) {
                slc_ = HfpSlcState::kReady;
                if (cb_.on_slc_ready) cb_.on_slc_ready(cb_.ctx);
            }
            return;
        }

        if (str_starts(line, len, "+BRSF:")) {
            size_t pos = 6;
            uint32_t f = 0;
            if (parse_u32(line, len, pos, f)) ag_features_ = f;
            return;
        }

        if (str_starts(line, len, "+CIND:")) {
            if (slc_ == HfpSlcState::kWaitCindTest) {
                parse_cind_test(line + 6, len - 6);
            } else {
                parse_cind_values(line + 6, len - 6);
            }
            return;
        }

        if (str_starts(line, len, "+CIEV:")) {
            size_t pos = 6;
            uint32_t idx = 0, val = 0;
            if (parse_u32(line, len, pos, idx) && pos < len && line[pos] == ',') {
                ++pos;
                if (parse_u32(line, len, pos, val)) {
                    apply_indicator(static_cast<uint8_t>(idx), static_cast<uint8_t>(val));
                    if (cb_.on_indicators) cb_.on_indicators(cb_.ctx, ind_);
                }
            }
            return;
        }

        if (str_starts(line, len, "+BCS:")) {
            size_t pos = 5;
            uint32_t cid = 1;
            if (parse_u32(line, len, pos, cid)) {
                codec_ = (cid == 2u) ? HfpScoCodec::kMsbc : HfpScoCodec::kCvsd;
                char rsp[16];
                const size_t n = fmt_u32_cmd(rsp, "AT+BCS=", static_cast<uint32_t>(codec_));
                (void)transmit_at(rsp, n);
                if (cb_.on_codec_selected) cb_.on_codec_selected(cb_.ctx, codec_);
            }
            return;
        }

        if (str_eq(line, len, "RING")) {
            ringing_ = true;
            ++ring_count_;
            if (cb_.on_ring) cb_.on_ring(cb_.ctx, caller_id_);
            return;
        }

        if (str_starts(line, len, "+CLIP:")) {
            size_t i = 6;
            while (i < len && line[i] != '"') ++i;
            if (i < len && line[i] == '"') {
                ++i;
                size_t p = 0;
                while (i < len && line[i] != '"' && p + 1u < sizeof(caller_id_)) {
                    caller_id_[p++] = line[i++];
                }
                caller_id_[p] = '\0';
            }
            return;
        }

        if (str_starts(line, len, "+VGS:")) {
            size_t pos = 5;
            uint32_t g = 0;
            if (parse_u32(line, len, pos, g) && g <= 15u) {
                speaker_gain_ = static_cast<uint8_t>(g);
                if (cb_.on_volume) cb_.on_volume(cb_.ctx, speaker_gain_, mic_gain_);
            }
            return;
        }

        if (str_starts(line, len, "+VGM:")) {
            size_t pos = 5;
            uint32_t g = 0;
            if (parse_u32(line, len, pos, g) && g <= 15u) {
                mic_gain_ = static_cast<uint8_t>(g);
                if (cb_.on_volume) cb_.on_volume(cb_.ctx, speaker_gain_, mic_gain_);
            }
            return;
        }

        if (str_starts(line, len, "+BSIR:")) {
            size_t pos = 6;
            uint32_t v = 0;
            if (parse_u32(line, len, pos, v)) inband_ring_ = (v != 0u);
            return;
        }
    }

    HfpCallbacks  cb_{};
    HfpSlcState   slc_ = HfpSlcState::kIdle;
    uint32_t      hf_features_ = kHfpHfFeatDefault;
    uint32_t      ag_features_ = 0;
    HfpScoCodec   codec_ = HfpScoCodec::kCvsd;
    HfpIndicators ind_{};

    uint8_t idx_service_   = 0;
    uint8_t idx_call_      = 0;
    uint8_t idx_callsetup_ = 0;
    uint8_t idx_callheld_  = 0;
    uint8_t idx_signal_    = 0;
    uint8_t idx_roam_      = 0;
    uint8_t idx_battchg_   = 0;

    uint8_t  speaker_gain_ = 12;
    uint8_t  mic_gain_ = 12;
    bool     ringing_ = false;
    bool     inband_ring_ = false;
    uint32_t ring_count_ = 0;
    char     caller_id_[32]{};

    char     line_buf_[kLineBufCap]{};
    size_t   line_len_ = 0;
    bool     at_busy_ = false;
    uint32_t ok_count_ = 0;
    uint32_t err_count_ = 0;
};

// ============================================================================
// 3. SCO Audio Codec: CVSD 8 kHz (Bluetooth Core Spec Vol 2 Part B Section 9)
//    64 kbps bitstream (8 bits / 1 byte per 8 kHz 16-bit PCM sample)
// ============================================================================

class CvsdCodec {
public:
    static constexpr int32_t kShift     = 10;
    static constexpr int32_t kDeltaMin  = 10 << kShift;
    static constexpr int32_t kDeltaMax  = 1280 << kShift;
    static constexpr int32_t kAccMax    = 32767 << kShift;
    static constexpr int32_t kAccMin    = -32768 << kShift;

    void reset() {
        enc_ = State{};
        dec_ = State{};
        prev_in_ = 0;
    }

    // Encodes `num_samples` of 8 kHz mono 16-bit PCM into `num_samples` CVSD bytes (8 bits/sample)
    size_t encode(const int16_t* pcm_in, size_t num_samples, uint8_t* cvsd_out) {
        if (!pcm_in || !cvsd_out) return 0u;
        for (size_t i = 0; i < num_samples; ++i) {
            const int32_t target = static_cast<int32_t>(pcm_in[i]);
            const int32_t start  = static_cast<int32_t>(prev_in_);
            uint8_t byte_out = 0u;

            // 8x linear upsampling to 64 kHz delta modulation bitstream
            for (int k = 1; k <= 8; ++k) {
                const int32_t x = start + ((target - start) * k) / 8;
                const int32_t x_q = x << kShift;
                // BT spec §9: b_k = 0 if x >= x_hat (+delta), 1 if x < x_hat (-delta)
                const uint8_t bit = (x_q < enc_.acc) ? 1u : 0u;
                step(enc_, bit);
                byte_out |= static_cast<uint8_t>(bit << (k - 1));
            }
            prev_in_ = pcm_in[i];
            cvsd_out[i] = byte_out;
        }
        return num_samples;
    }

    // Decodes `num_bytes` of CVSD bytes (8 bits/byte) into `num_bytes` 8 kHz mono 16-bit PCM samples
    size_t decode(const uint8_t* cvsd_in, size_t num_bytes, int16_t* pcm_out) {
        if (!cvsd_in || !pcm_out) return 0u;
        for (size_t i = 0; i < num_bytes; ++i) {
            const uint8_t b = cvsd_in[i];
            int64_t sum = 0;
            for (int k = 0; k < 8; ++k) {
                const uint8_t bit = static_cast<uint8_t>((b >> k) & 1u);
                step(dec_, bit);
                sum += (dec_.acc >> kShift);
            }
            // 8-tap boxcar decimation filter (64 kHz -> 8 kHz)
            int32_t s = static_cast<int32_t>(sum >> 3);
            if (s > 32767) s = 32767;
            else if (s < -32768) s = -32768;
            pcm_out[i] = static_cast<int16_t>(s);
        }
        return num_bytes;
    }

private:
    struct State {
        int32_t acc   = 0;
        int32_t delta = kDeltaMin;
        uint8_t hist  = 0xAAu; // 4-bit shift register (alternating init -> no false coincidence)
    };

    static void step(State& st, uint8_t bit) {
        st.hist = static_cast<uint8_t>(((st.hist << 1) | (bit & 1u)) & 0x0Fu);
        // Syllabic companding: J = 4 consecutive identical bits
        if (st.hist == 0x00u || st.hist == 0x0Fu) {
            st.delta += kDeltaMin;
            if (st.delta > kDeltaMax) st.delta = kDeltaMax;
        } else {
            // beta = 1 - 1/1024
            st.delta -= (st.delta >> 10);
            if (st.delta < kDeltaMin) st.delta = kDeltaMin;
        }
        // Accumulator update with leak h = 1 - 1/32
        st.acc += (bit == 0u) ? st.delta : -st.delta;
        if (st.acc > kAccMax) st.acc = kAccMax;
        else if (st.acc < kAccMin) st.acc = kAccMin;
        st.acc -= (st.acc >> 5);
    }

    State   enc_{};
    State   dec_{};
    int16_t prev_in_ = 0;
};

// ============================================================================
// 4. SCO Audio Codec: mSBC Wideband 16 kHz over H2 Header (HFP 1.7 §5.7.2)
//    60-byte eSCO packet: [0x01, SN_byte, 57-byte mSBC frame, 0x00 pad]
// ============================================================================

class MsbcFramer {
public:
    static constexpr size_t  kH2PacketLen   = 60u;
    static constexpr size_t  kH2HeaderLen   = 2u;
    static constexpr uint8_t kH2SyncByte0   = 0x01u;
    static constexpr size_t  kSamplesPerPkt = kMsbcPcmSamples; // 120 samples @ 16 kHz (7.5 ms)

    MsbcFramer() { init(); }

    void init() {
        encoder_.init(msbc_config());
        decoder_.reset();
        tx_seq_ = 0;
        have_rx_seq_ = false;
        last_rx_seq_ = 0;
        rx_buf_len_ = 0;
        rx_packets_ = 0;
        rx_drops_ = 0;
        rx_errors_ = 0;
    }

    static uint8_t h2_seq_byte(uint8_t seq) {
        static constexpr uint8_t kSeqBytes[4] = {0x08u, 0x38u, 0xC8u, 0xF8u};
        return kSeqBytes[seq & 3u];
    }

    static int h2_parse_seq(uint8_t b0, uint8_t b1) {
        if (b0 != kH2SyncByte0) return -1;
        switch (b1) {
            case 0x08u: return 0;
            case 0x38u: return 1;
            case 0xC8u: return 2;
            case 0xF8u: return 3;
            default:    return -1;
        }
    }

    // Encodes 120 mono 16 kHz PCM samples into a 60-byte H2+mSBC eSCO packet
    bool encode_packet(const int16_t pcm120[kSamplesPerPkt], uint8_t out60[kH2PacketLen]) {
        if (!pcm120 || !out60) return false;
        out60[0] = kH2SyncByte0;
        out60[1] = h2_seq_byte(tx_seq_);
        const size_t n = encoder_.encode_frame(pcm120, out60 + kH2HeaderLen, kMsbcFrameLen);
        if (n != kMsbcFrameLen) return false;
        out60[kH2HeaderLen + kMsbcFrameLen] = 0x00u; // 1-byte trailer padding
        tx_seq_ = static_cast<uint8_t>((tx_seq_ + 1u) & 3u);
        return true;
    }

    // Decodes a single aligned 60-byte H2+mSBC packet into 120 mono 16 kHz PCM samples
    size_t decode_packet(const uint8_t pkt60[kH2PacketLen], int16_t out_pcm120[kSamplesPerPkt]) {
        if (!pkt60 || !out_pcm120) return 0u;
        const int seq = h2_parse_seq(pkt60[0], pkt60[1]);
        if (seq < 0 || pkt60[2] != kMsbcSyncword) {
            ++rx_errors_;
            return 0u;
        }
        if (have_rx_seq_) {
            const uint8_t expected = static_cast<uint8_t>((last_rx_seq_ + 1u) & 3u);
            if (static_cast<uint8_t>(seq) != expected) {
                rx_drops_ += static_cast<uint8_t>((seq - expected) & 3u);
            }
        }
        have_rx_seq_ = true;
        last_rx_seq_ = static_cast<uint8_t>(seq);

        const size_t n = decoder_.decode_frame(pkt60 + kH2HeaderLen, kMsbcFrameLen,
                                               out_pcm120, kSamplesPerPkt);
        if (n == kSamplesPerPkt) {
            ++rx_packets_;
            return n;
        }
        ++rx_errors_;
        return 0u;
    }

    // Stream-reassembling RX helper: handles arbitrary SCO packet chunk sizes (24/30/48/60 bytes)
    size_t feed_rx(const uint8_t* data, size_t len,
                   void (*on_pcm)(void* ctx, const int16_t* pcm, size_t samples),
                   void* ctx) {
        if (!data || len == 0u) return 0u;
        size_t total_samples = 0;

        for (size_t i = 0; i < len; ++i) {
            if (rx_buf_len_ < kH2PacketLen) {
                rx_buf_[rx_buf_len_++] = data[i];
            }

            // Resynchronize to H2 header + mSBC syncword if unaligned
            if (rx_buf_len_ >= 3u) {
                if (h2_parse_seq(rx_buf_[0], rx_buf_[1]) < 0 || rx_buf_[2] != kMsbcSyncword) {
                    // Shift left by 1 byte to hunt for sync
                    for (size_t j = 1; j < rx_buf_len_; ++j) rx_buf_[j - 1u] = rx_buf_[j];
                    --rx_buf_len_;
                    continue;
                }
            }

            if (rx_buf_len_ == kH2PacketLen) {
                int16_t pcm[kSamplesPerPkt]{};
                const size_t n = decode_packet(rx_buf_, pcm);
                rx_buf_len_ = 0u;
                if (n > 0u) {
                    total_samples += n;
                    if (on_pcm) on_pcm(ctx, pcm, n);
                }
            }
        }
        return total_samples;
    }

    uint32_t rx_packets() const { return rx_packets_; }
    uint32_t rx_drops() const { return rx_drops_; }
    uint32_t rx_errors() const { return rx_errors_; }
    uint8_t  tx_seq() const { return tx_seq_; }

private:
    SbcEncoder encoder_{};
    SbcDecoder decoder_{};
    uint8_t    tx_seq_ = 0;
    bool       have_rx_seq_ = false;
    uint8_t    last_rx_seq_ = 0;
    uint8_t    rx_buf_[kH2PacketLen]{};
    size_t     rx_buf_len_ = 0;
    uint32_t   rx_packets_ = 0;
    uint32_t   rx_drops_ = 0;
    uint32_t   rx_errors_ = 0;
};

} // namespace bt
