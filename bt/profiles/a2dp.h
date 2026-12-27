// Bluetooth A2DP Source & AVDTP 1.3 Signaling / Media Streaming for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "bt/profiles/aptx.h"
#include "bt/profiles/sbc.h"

#include <stddef.h>
#include <stdint.h>

namespace bt {

// AVDTP 1.3 Packet Types (bits [3:2] of byte 0)
constexpr uint8_t kAvdtpPktSingle   = 0x00u;
constexpr uint8_t kAvdtpPktStart    = 0x01u;
constexpr uint8_t kAvdtpPktContinue = 0x02u;
constexpr uint8_t kAvdtpPktEnd      = 0x03u;

// AVDTP 1.3 Message Types (bits [1:0] of byte 0)
constexpr uint8_t kAvdtpMsgCommand        = 0x00u;
constexpr uint8_t kAvdtpMsgGeneralReject  = 0x01u;
constexpr uint8_t kAvdtpMsgResponseAccept = 0x02u;
constexpr uint8_t kAvdtpMsgResponseReject = 0x03u;

// AVDTP 1.3 Signal Identifiers (bits [5:0] of byte 1)
constexpr uint8_t kAvdtpSigDiscover           = 0x01u;
constexpr uint8_t kAvdtpSigGetCapabilities    = 0x02u;
constexpr uint8_t kAvdtpSigSetConfiguration   = 0x03u;
constexpr uint8_t kAvdtpSigGetConfiguration   = 0x04u;
constexpr uint8_t kAvdtpSigReconfigure        = 0x05u;
constexpr uint8_t kAvdtpSigOpen               = 0x06u;
constexpr uint8_t kAvdtpSigStart              = 0x07u;
constexpr uint8_t kAvdtpSigClose              = 0x08u;
constexpr uint8_t kAvdtpSigSuspend            = 0x09u;
constexpr uint8_t kAvdtpSigAbort              = 0x0Au;
constexpr uint8_t kAvdtpSigGetAllCapabilities = 0x0Cu;

// AVDTP 1.3 Error Codes
constexpr uint8_t kAvdtpErrBadHeaderFormat  = 0x01u;
constexpr uint8_t kAvdtpErrBadLength        = 0x11u;
constexpr uint8_t kAvdtpErrBadAcpSeid       = 0x12u;
constexpr uint8_t kAvdtpErrSepInUse         = 0x13u;
constexpr uint8_t kAvdtpErrSepNotInUse      = 0x14u;
constexpr uint8_t kAvdtpErrBadServCategory  = 0x17u;
constexpr uint8_t kAvdtpErrBadPayloadFormat = 0x18u;
constexpr uint8_t kAvdtpErrNotSupportedCmd  = 0x19u;
constexpr uint8_t kAvdtpErrBadState         = 0x31u;
constexpr uint8_t kAvdtpErrUnsupportedCfg   = 0x29u;

// AVDTP Service Categories
constexpr uint8_t kAvdtpSvcMediaTransport = 0x01u;
constexpr uint8_t kAvdtpSvcMediaCodec     = 0x07u;

// AVDTP Media & Endpoint types
constexpr uint8_t kAvdtpMediaAudio = 0x00u;
constexpr uint8_t kAvdtpTsepSource = 0x00u;
constexpr uint8_t kAvdtpTsepSink   = 0x01u;
constexpr uint8_t kA2dpCodecSbc    = 0x00u;
constexpr uint8_t kA2dpCodecVendor = 0xFFu;

// Vendor-Specific A2DP Codec Identifiers (little-endian on wire)
constexpr uint32_t kA2dpVendorAptx   = 0x0000004Fu; // CSR / Qualcomm aptX
constexpr uint16_t kA2dpCodecIdAptx  = 0x0001u;
constexpr uint32_t kA2dpVendorAptxHd = 0x000000D7u; // Qualcomm Technologies International aptX HD
constexpr uint16_t kA2dpCodecIdAptxHd = 0x0024u;

// A2DP aptX / aptX HD freq & channel mode bitmasks
constexpr uint8_t kA2dpAptxFreq44100  = 0x20u;
constexpr uint8_t kA2dpAptxFreq48000  = 0x10u;
constexpr uint8_t kA2dpAptxModeStereo = 0x02u;

// A2DP SBC Codec Information Element bitmasks
constexpr uint8_t kA2dpSbcFreq16000       = 0x80u;
constexpr uint8_t kA2dpSbcFreq32000       = 0x40u;
constexpr uint8_t kA2dpSbcFreq44100       = 0x20u;
constexpr uint8_t kA2dpSbcFreq48000       = 0x10u;
constexpr uint8_t kA2dpSbcModeMono        = 0x08u;
constexpr uint8_t kA2dpSbcModeDualChannel = 0x04u;
constexpr uint8_t kA2dpSbcModeStereo      = 0x02u;
constexpr uint8_t kA2dpSbcModeJointStereo = 0x01u;
constexpr uint8_t kA2dpSbcBlocks4         = 0x80u;
constexpr uint8_t kA2dpSbcBlocks8         = 0x40u;
constexpr uint8_t kA2dpSbcBlocks12        = 0x20u;
constexpr uint8_t kA2dpSbcBlocks16        = 0x10u;
constexpr uint8_t kA2dpSbcSubbands4       = 0x08u;
constexpr uint8_t kA2dpSbcSubbands8       = 0x04u;
constexpr uint8_t kA2dpSbcAllocSnr        = 0x02u;
constexpr uint8_t kA2dpSbcAllocLoudness   = 0x01u;

enum class A2dpCodec : uint8_t {
    kAuto   = 0,
    kSbc    = 1,
    kAptx   = 2,
    kAptxHd = 3,
};

const char* codec_name(A2dpCodec codec);

enum class A2dpState : uint8_t {
    kIdle = 0,
    kDiscovering,
    kGettingCapabilities,
    kConfiguring,
    kConfigured,
    kOpening,
    kOpen,
    kStarting,
    kStreaming,
    kSuspending,
    kClosing,
    kAborting,
};

struct RemoteSep {
    uint8_t seid       = 0;
    bool    in_use     = false;
    uint8_t media_type = 0;
    uint8_t tsep       = 0;
};

struct SbcCapabilities {
    uint8_t freq_mask     = 0;
    uint8_t mode_mask     = 0;
    uint8_t blocks_mask   = 0;
    uint8_t subbands_mask = 0;
    uint8_t alloc_mask    = 0;
    uint8_t min_bitpool   = 2;
    uint8_t max_bitpool   = 53;
    bool    valid         = false;
};

struct AptxCapabilities {
    uint8_t freq_ch_mask = 0;
    bool    valid        = false;
};

struct DiscoveredCodecSep {
    uint8_t          seid  = 0;
    A2dpCodec        codec = A2dpCodec::kAuto;
    SbcCapabilities  sbc{};
    AptxCapabilities aptx{};
    bool             tried = false;
};

// Decoupled L2CAP transport & lifecycle callbacks for A2DP Source
struct A2dpCallbacks {
    void* ctx = nullptr;

    // Send AVDTP signaling PDU over L2CAP signaling channel (PSM 0x0019)
    bool (*send_sig)(void* ctx, const uint8_t* data, size_t len) = nullptr;
    // Send media packet over L2CAP media channel (second PSM 0x0019)
    bool (*send_media)(void* ctx, const uint8_t* data, size_t len) = nullptr;

    // Called when AVDTP OPEN is accepted; transport should open the media L2CAP channel
    // and then invoke A2dpSource::on_media_connected(mtu).
    bool (*open_media_channel)(void* ctx) = nullptr;
    // Optional: called when AVDTP CLOSE or ABORT completes.
    void (*close_media_channel)(void* ctx) = nullptr;

    // Optional state transition notification
    void (*on_state_change)(void* ctx, A2dpState old_state, A2dpState new_state) = nullptr;
};

class A2dpSource {
public:
    static constexpr size_t kMaxRemoteSeps    = 16;
    static constexpr size_t kMaxCandidateSeps = 8;
    static constexpr size_t kMaxMediaPacket   = 1024;
    static constexpr size_t kRtpHeaderLen     = 12;
    static constexpr size_t kSbcPayloadHdr    = 1;

    A2dpSource() = default;
    explicit A2dpSource(const A2dpCallbacks& cb) : cb_(cb) {}

    void set_callbacks(const A2dpCallbacks& cb) { cb_ = cb; }
    void set_preferred_freq(uint32_t freq) { preferred_freq_ = freq; }
    void set_preferred_codec(A2dpCodec codec) { preferred_codec_ = codec; }
    void set_auto_start(bool auto_start) { auto_start_ = auto_start; }
    void set_local_seid(uint8_t seid) { local_seid_ = (seid >= 1 && seid <= 62) ? seid : 1u; }
    void set_ssrc(uint32_t ssrc) { rtp_ssrc_ = ssrc; }

    void reset();

    // State & negotiated parameters
    A2dpState state() const { return state_; }
    bool is_streaming() const { return state_ == A2dpState::kStreaming; }
    uint8_t remote_seid() const { return active_remote_seid_; }
    A2dpCodec preferred_codec() const { return preferred_codec_; }
    A2dpCodec active_codec() const { return active_codec_; }
    static const char* codec_name(A2dpCodec codec) { return bt::codec_name(codec); }
    const SbcConfig& sbc_config() const { return sbc_cfg_; }
    uint32_t active_sample_rate() const;
    uint16_t media_mtu() const { return media_mtu_; }
    uint8_t last_error_code() const { return last_error_; }

    // AVDTP Source signaling triggers
    bool start_discovery(); // Sends DISCOVER (0x01) -> queries all Sink SEPs -> auto-negotiates up to OPEN
    bool send_get_configuration(); // Sends GET_CONFIGURATION (0x04)
    bool send_reconfigure_sbc(const SbcConfig& cfg); // Sends RECONFIGURE (0x05) when Open
    bool send_start();      // Sends START (0x07)
    bool send_suspend();    // Sends SUSPEND (0x09)
    bool send_close();      // Sends CLOSE (0x08)
    bool send_abort();      // Sends ABORT (0x0A)

    // Inbound AVDTP signaling PDU (from L2CAP signaling channel, PSM 0x0019)
    void on_sig_pdu(const uint8_t* data, size_t len);

    // Media transport channel notifications
    void on_media_connected(uint16_t media_mtu = 672);
    void on_media_disconnected();

    // Audio streaming: buffers interleaved PCM frames (2 samples/frame for stereo/dual/joint/aptX,
    // 1 sample/frame for SBC mono), encodes with the negotiated codec (SBC, aptX, or aptX HD),
    // packetizes per A2DP spec, and transmits via send_media(). Returns number of media packets transmitted.
    size_t write_pcm(const int16_t* pcm_interleaved, size_t num_frames);
    bool   flush_media();

private:
    void set_state(A2dpState next);
    uint8_t next_tx_label();

    bool send_sig_cmd(uint8_t sig_id, const uint8_t* params, size_t param_len);
    bool send_sig_rsp(uint8_t tx_label, uint8_t sig_id, bool accept,
                      const uint8_t* params, size_t param_len);

    void handle_response_accept(uint8_t sig_id, const uint8_t* params, size_t param_len);
    void handle_response_reject(uint8_t sig_id, const uint8_t* params, size_t param_len);
    void handle_incoming_command(uint8_t tx_label, uint8_t sig_id,
                                 const uint8_t* params, size_t param_len);

    bool probe_next_sink_sep(bool use_all_caps);
    bool parse_capabilities(uint8_t seid, const uint8_t* params, size_t len, DiscoveredCodecSep& out_sep);
    bool negotiate_sbc(const SbcCapabilities& remote, SbcConfig& out_cfg) const;
    bool negotiate_aptx_freq(const AptxCapabilities& remote, uint32_t& out_freq) const;
    bool select_and_configure_best_sep();
    bool send_set_configuration_sbc(uint8_t acp_seid, const SbcConfig& cfg);
    bool send_set_configuration_aptx(uint8_t acp_seid, A2dpCodec codec, uint32_t freq);
    bool send_open(uint8_t acp_seid);

    void reset_media_packetizer();
    bool emit_media_packet();

    A2dpCallbacks cb_{};
    A2dpState     state_ = A2dpState::kIdle;
    uint32_t      preferred_freq_ = 44100;
    A2dpCodec     preferred_codec_ = A2dpCodec::kAuto;
    A2dpCodec     active_codec_ = A2dpCodec::kAuto;
    A2dpCodec     pending_codec_ = A2dpCodec::kAuto;
    bool          auto_start_ = true;
    uint8_t       local_seid_ = 1;
    uint8_t       tx_label_ = 0;
    uint8_t       last_error_ = 0;

    // Remote SEP discovery & multi-codec candidate table
    RemoteSep          remote_seps_[kMaxRemoteSeps]{};
    size_t             remote_sep_count_ = 0;
    size_t             probe_sep_index_ = 0;
    DiscoveredCodecSep candidates_[kMaxCandidateSeps]{};
    size_t             candidate_count_ = 0;
    uint8_t            active_remote_seid_ = 0;
    bool               tried_all_caps_ = false;

    // Negotiated codec encoders & media channel state
    SbcConfig     sbc_cfg_{};
    SbcEncoder    encoder_{};
    uint32_t      aptx_freq_ = 44100;
    AptxEncoder   aptx_encoder_{};
    uint16_t      media_mtu_ = 672;
    bool          media_connected_ = false;

    // PCM staging buffer (up to 16 blocks * 8 subbands * 2 channels = 256 samples)
    int16_t       pcm_buf_[128 * 2]{};
    size_t        pcm_frames_buffered_ = 0;

    // Media packet assembly buffer (RTP+SBC, raw aptX, or RTP+aptX HD)
    uint8_t       media_pkt_buf_[kMaxMediaPacket]{};
    size_t        media_pkt_len_ = 0;
    uint16_t      frames_in_pkt_ = 0;
    uint16_t      max_frames_per_pkt_ = 1;
    uint16_t      rtp_seq_ = 0;
    uint32_t      rtp_timestamp_ = 0;
    uint32_t      rtp_ssrc_ = 0x4B524E4Cu; // "KRNL"
};

// Decoupled transport & PCM delivery callbacks for A2DP Sink
struct A2dpSinkCallbacks {
    void* ctx = nullptr;

    // Send AVDTP signaling PDU over L2CAP signaling channel (PSM 0x0019)
    bool (*send_sig)(void* ctx, const uint8_t* data, size_t len) = nullptr;

    // Called when decoded 16-bit interleaved PCM frames are ready
    void (*on_pcm)(void* ctx, const int16_t* pcm_interleaved, size_t num_frames,
                   uint32_t sample_rate, uint8_t channels) = nullptr;

    // Optional: close media L2CAP channel on CLOSE / ABORT
    void (*close_media_channel)(void* ctx) = nullptr;

    // Optional state transition notification
    void (*on_state_change)(void* ctx, A2dpState old_state, A2dpState new_state) = nullptr;
};

// Bluetooth A2DP Sink (AVDTP 1.3 Acceptor + RTP/SBC Depacketizer + SbcDecoder)
class A2dpSink {
public:
    A2dpSink() = default;
    explicit A2dpSink(const A2dpSinkCallbacks& cb) : cb_(cb) {}

    void set_callbacks(const A2dpSinkCallbacks& cb) { cb_ = cb; }
    void set_local_seid(uint8_t seid) { local_seid_ = (seid >= 1 && seid <= 62) ? seid : 2u; }

    void reset();

    A2dpState state() const { return state_; }
    bool is_streaming() const { return state_ == A2dpState::kStreaming; }
    uint8_t local_seid() const { return local_seid_; }
    uint8_t remote_seid() const { return remote_seid_; }
    const SbcConfig& sbc_config() const { return sbc_cfg_; }
    uint32_t sample_rate() const { return configured_ ? sbc_cfg_.freq : 0u; }
    uint8_t  channels() const { return configured_ ? sbc_channels(sbc_cfg_) : 0u; }

    uint32_t rx_packets() const { return rx_packets_; }
    uint32_t rx_frames() const { return rx_frames_; }
    uint32_t rx_drops() const { return rx_drops_; }
    uint32_t rx_errors() const { return rx_errors_; }

    // Inbound AVDTP signaling PDU (from L2CAP signaling channel, PSM 0x0019)
    void on_sig_pdu(const uint8_t* data, size_t len);

    // Media transport channel notifications & inbound RTP+SBC media PDU
    void on_media_connected(uint16_t media_mtu = 672);
    void on_media_disconnected();
    size_t on_media_pdu(const uint8_t* data, size_t len);

    // Optional Sink-initiated signaling commands
    bool send_start();
    bool send_suspend();
    bool send_close();

private:
    void set_state(A2dpState next);
    uint8_t next_tx_label();
    bool send_sig_cmd(uint8_t sig_id, const uint8_t* params, size_t param_len);
    bool send_sig_rsp(uint8_t tx_label, uint8_t sig_id, bool accept,
                      const uint8_t* params, size_t param_len);
    bool parse_sbc_config(const uint8_t* params, size_t len, SbcConfig& out_cfg) const;

    A2dpSinkCallbacks cb_{};
    A2dpState         state_ = A2dpState::kIdle;
    uint8_t           local_seid_ = 2;
    uint8_t           remote_seid_ = 0;
    uint8_t           tx_label_ = 0;
    bool              configured_ = false;
    bool              media_connected_ = false;
    uint16_t          media_mtu_ = 672;
    SbcConfig         sbc_cfg_{};
    SbcDecoder        decoder_{};

    bool              have_rtp_seq_ = false;
    uint16_t          last_rtp_seq_ = 0;
    uint32_t          rx_packets_ = 0;
    uint32_t          rx_frames_ = 0;
    uint32_t          rx_drops_ = 0;
    uint32_t          rx_errors_ = 0;
};

} // namespace bt
