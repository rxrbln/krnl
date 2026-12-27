// Intel iwlegacy and DVM driver for the 3945, 4965 and 1000–6000 series
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-wifi/common.h"
#include "drivers/intel-wifi/rate_8265.h"

namespace net::iwl {
namespace {

// =========================================================================
// Unified 3945 / 4965 / DVM Command & Notification Opcodes (Group 0)
// Verified against Linux iwlegacy/commands.h and iwlwifi/dvm/commands.h
// =========================================================================
constexpr uint8_t kCmdAlive              = 0x01u; // REPLY_ALIVE / N_ALIVE
constexpr uint8_t kCmdError              = 0x02u; // REPLY_ERROR / N_ERROR
constexpr uint8_t kCmdRxon               = 0x10u; // REPLY_RXON / C_RXON
constexpr uint8_t kCmdQosParam           = 0x13u; // REPLY_QOS_PARAM / C_QOS_PARAM
constexpr uint8_t kCmdRxonTiming         = 0x14u; // REPLY_RXON_TIMING / C_RXON_TIMING
constexpr uint8_t kCmdAddSta             = 0x18u; // REPLY_ADD_STA / C_ADD_STA
constexpr uint8_t kCmd3945Rx             = 0x1Bu; // N_3945_RX (3945 only)
constexpr uint8_t kCmdTx                 = 0x1Cu; // REPLY_TX / C_TX
constexpr uint8_t kCmdLeds               = 0x48u; // REPLY_LEDS_CMD / C_LEDS
constexpr uint8_t kCmdTxLinkQuality      = 0x4Eu; // REPLY_TX_LINK_QUALITY_CMD (4965/DVM)
constexpr uint8_t kCmdCoexPrioTable      = 0x5Au; // COEX_PRIORITY_TABLE_CMD (DVM)
constexpr uint8_t kCmdCalibCfg           = 0x65u; // CALIBRATION_CFG_CMD (DVM)
constexpr uint8_t kCmdCalibResNotif      = 0x66u; // CALIBRATION_RES_NOTIFICATION (DVM)
constexpr uint8_t kCmdCalibCompleteNotif = 0x67u; // CALIBRATION_COMPLETE_NOTIFICATION (DVM)
constexpr uint8_t kCmdPowerTable         = 0x77u; // POWER_TABLE_CMD / C_POWER_TBL
constexpr uint8_t kCmdBeaconNotif        = 0x90u; // BEACON_NOTIFICATION / N_BEACON
constexpr uint8_t kCmdTxPowerDbm         = 0x95u; // REPLY_TX_POWER_DBM_CMD (DVM API >= 2)
constexpr uint8_t kCmdTxPwrTable         = 0x97u; // C_TX_PWR_TBL (3945/4965)
constexpr uint8_t kCmdTxPowerDbmV1       = 0x98u; // REPLY_TX_POWER_DBM_CMD_V1 (DVM API == 1)
constexpr uint8_t kCmdBtConfig           = 0x9Bu; // REPLY_BT_CONFIG / C_BT_CONFIG
constexpr uint8_t kCmdStatisticsNotif    = 0x9Du; // STATISTICS_NOTIFICATION / N_STATS
constexpr uint8_t kCmdCardStateNotif     = 0xA1u; // CARD_STATE_NOTIFICATION / N_CARD_STATE
constexpr uint8_t kCmdMissedBeacons      = 0xA2u; // MISSED_BEACONS_NOTIFICATION
constexpr uint8_t kCmdSensitivity        = 0xA8u; // SENSITIVITY_CMD / C_SENSITIVITY (4965/DVM)
constexpr uint8_t kCmdPhyCalib           = 0xB0u; // REPLY_PHY_CALIBRATION_CMD (4965/DVM)
constexpr uint8_t kCmdRxPhy              = 0xC0u; // REPLY_RX_PHY_CMD / N_RX_PHY (4965/DVM)
constexpr uint8_t kCmdRxMpdu             = 0xC1u; // REPLY_RX_MPDU_CMD / N_RX_MPDU (4965/DVM)
constexpr uint8_t kCmdRxLegacy           = 0xC3u; // REPLY_RX / N_RX (4965/DVM legacy)
constexpr uint8_t kCmdCompressedBa       = 0xC5u; // REPLY_COMPRESSED_BA / N_COMPRESSED_BA

// Station table IDs
constexpr uint8_t kApStaId               = 0u;
constexpr uint8_t kIwl3945BroadcastId    = 24u;
constexpr uint8_t kIwl4965BroadcastId    = 31u;
constexpr uint8_t kDvmBroadcastId        = 15u;
constexpr uint8_t kTidNonQos             = 8u;

// ALIVE & Card State flags
constexpr uint32_t kUcodeValidOk         = 1u;
constexpr uint8_t  kAliveSubtypeInit     = 9u;
constexpr uint32_t kCardStateHwDisabled  = 0x01u;
constexpr uint32_t kCardStateSwDisabled  = 0x02u;
constexpr uint32_t kCardStateCtDisabled  = 0x04u;

// RXON device types & flags
constexpr uint8_t  kRxonDevTypeEss       = 3u;
constexpr uint32_t kRxonFlgBand24g       = 1u << 0;
constexpr uint32_t kRxonFlgAutoDetect    = 1u << 2;
constexpr uint32_t kRxonFlgTggProtect    = 1u << 3;
constexpr uint32_t kRxonFlgShortSlot     = 1u << 4;
constexpr uint32_t kRxonFlgTsf2Host      = 1u << 15;
constexpr uint32_t kRxonFlgPrimaryHigh   = 1u << 22;
constexpr uint32_t kRxonFlgMixed40       = 2u << 25;
constexpr uint32_t kStaHt40              = 1u << 21;
constexpr uint32_t kStaDisableMimo       = 1u << 22;
constexpr uint32_t kRateMcsShortGi       = 1u << 13;

// RXON filter flags
constexpr uint32_t kRxonFilterPromisc        = 1u << 0;
constexpr uint32_t kRxonFilterCtl2Host       = 1u << 1;
constexpr uint32_t kRxonFilterAcceptGrp      = 1u << 2;
constexpr uint32_t kRxonFilterDisDecrypt     = 1u << 3;
constexpr uint32_t kRxonFilterDisGrpDecrypt  = 1u << 4;
constexpr uint32_t kRxonFilterAssoc          = 1u << 5;
constexpr uint32_t kRxonFilterBconAware      = 1u << 6;

// RXON rx_chain bit positions (4965 & DVM)
constexpr uint16_t kRxonRxChainValidPos      = 1u;
constexpr uint16_t kRxonRxChainCntPos        = 10u;
constexpr uint16_t kRxonRxChainMimoCntPos    = 12u;

// TX flags (REPLY_TX)
constexpr uint32_t kTxCmdFlgAck          = 1u << 3;
constexpr uint32_t kTxCmdFlgStaRate      = 1u << 4; // TX_CMD_FLG_STA_RATE_MSK (4965/DVM)
constexpr uint32_t kTxCmdFlgSeqCtl       = 1u << 13;
constexpr uint32_t kTxCmdFlgMoreFrag     = 1u << 14;
constexpr uint32_t kTxCmdFlgMhPad        = 1u << 20;
constexpr uint32_t kTxCmdFlgAggCcmp      = 1u << 22;

// Rate PLCP & rate_n_flags bits (verified against Linux dvm/commands.h & iwlegacy/commands.h)
constexpr uint8_t  kRate1mPlcp           = 10u;   // 1 Mbps CCK
constexpr uint8_t  kRate2mPlcp           = 20u;   // 2 Mbps CCK
constexpr uint8_t  kRate5mPlcp           = 55u;   // 5.5 Mbps CCK
constexpr uint8_t  kRate11mPlcp          = 110u;  // 11 Mbps CCK
constexpr uint8_t  kRate6mPlcp           = 0x0Du; // 6 Mbps OFDM
constexpr uint8_t  kRate9mPlcp           = 0x0Fu; // 9 Mbps OFDM
constexpr uint8_t  kRate12mPlcp          = 0x05u; // 12 Mbps OFDM
constexpr uint8_t  kRate18mPlcp          = 0x07u; // 18 Mbps OFDM
constexpr uint8_t  kRate24mPlcp          = 0x09u; // 24 Mbps OFDM
constexpr uint8_t  kRate36mPlcp          = 0x0Bu; // 36 Mbps OFDM
constexpr uint8_t  kRate48mPlcp          = 0x01u; // 48 Mbps OFDM
constexpr uint8_t  kRate54mPlcp          = 0x03u; // 54 Mbps OFDM
constexpr uint32_t kRateMcsCckMsk        = 1u << 9;
constexpr uint32_t kRateMcsAntPos        = 14u;

// Sensitivity table indices & control (4965 & DVM, Linux HD_*_INDEX)
constexpr uint16_t kSensitivityCtrlWorkTable       = 1u;
constexpr uint32_t kTlvEnhanceSensTbl              = 14u;
constexpr size_t   kHdTableSize                    = 11u;
constexpr size_t   kEnhanceHdTableSize             = 23u;
constexpr size_t   kHdMinEnergyCckDetIdx           = 0u;
constexpr size_t   kHdMinEnergyOfdmDetIdx          = 1u;
constexpr size_t   kHdAutoCorr32X1ThAddMinIdx      = 2u;
constexpr size_t   kHdAutoCorr32X1ThAddMinMrcIdx   = 3u;
constexpr size_t   kHdAutoCorr40X4ThAddMinMrcIdx   = 4u;
constexpr size_t   kHdAutoCorr32X4ThAddMinIdx      = 5u;
constexpr size_t   kHdAutoCorr32X4ThAddMinMrcIdx   = 6u;
constexpr size_t   kHdBarkerCorrThAddMinIdx        = 7u;
constexpr size_t   kHdBarkerCorrThAddMinMrcIdx     = 8u;
constexpr size_t   kHdAutoCorr40X4ThAddMinIdx      = 9u;
constexpr size_t   kHdOfdmEnergyThInIdx            = 10u;

// RX status flags (trailing 4-byte status word)
constexpr uint32_t kRxResStatusNoCrc32Err    = 1u << 0;
constexpr uint32_t kRxResStatusNoRxeOverflow = 1u << 1;

// RSSI calibration offsets (dBm = raw - agc - offset)
constexpr int16_t  kIwl3945RssiOffset    = 95;
constexpr int16_t  kIwl4965RssiOffset    = 44;
constexpr int16_t  kIwlDvmRssiOffset     = 44;

// TX status codes
constexpr uint32_t kTxStatusMask         = 0xFFu;
constexpr uint32_t kTxStatusSuccess      = 0x01u;
constexpr uint32_t kTxStatusDirectDone   = 0x02u;

// Calibration config bits (DVM)
constexpr uint32_t kCalibCfgRxBb         = 1u << 0;
constexpr uint32_t kCalibCfgDc           = 1u << 1;
constexpr uint32_t kCalibCfgLo           = 1u << 2;
constexpr uint32_t kCalibCfgTxIq         = 1u << 3;
constexpr uint32_t kCalibCfgRxIq         = 1u << 4;
constexpr uint32_t kCalibCfgCrystal      = 1u << 6;
constexpr uint32_t kCalibInitCfgAll      = kCalibCfgRxBb | kCalibCfgDc | kCalibCfgLo |
                                           kCalibCfgTxIq | kCalibCfgRxIq | kCalibCfgCrystal;
constexpr uint32_t kCalibCfgFlagSendCompleteNtfy = 1u << 0;

// FW PHY config antenna masks (Linux enum iwl_fw_phy_cfg)
constexpr uint32_t kFwPhyCfgTxChainPos   = 16u;
constexpr uint32_t kFwPhyCfgRxChainPos   = 20u;

// TX power DBM command constants (DVM)
constexpr int8_t   kTxPowerAuto          = 0x7F;
constexpr uint8_t  kTxPowerNoClosed      = 1u << 6;

// LED command constants
constexpr uint8_t  kLedLinkId            = 2u;
constexpr uint32_t kLedDefIntervalUs     = 1000u;
constexpr uint8_t  kLedSolidOn           = 11u;

// QoS flags
constexpr uint32_t kQosParamFlgUpdateEdca = 0x01u;

// =========================================================================
// Packed Little-Endian Firmware Command & Notification Structures
// =========================================================================
struct __attribute__((packed)) IwlAliveResp {
    uint8_t  ucode_minor;
    uint8_t  ucode_major;
    uint16_t reserved1;
    uint8_t  sw_rev[8];
    uint8_t  ver_type;
    uint8_t  ver_subtype;
    uint16_t reserved2;
    uint32_t log_event_table_ptr;
    uint32_t error_event_table_ptr;
    uint32_t timestamp;
    uint32_t is_valid;
};
static_assert(sizeof(IwlAliveResp) == 32);

struct __attribute__((packed)) IwlCardStateNotif {
    uint32_t flags;
};
static_assert(sizeof(IwlCardStateNotif) == 4);

// RXON command layouts: 3945 (44B), 4965 (44B), DVM (50B) share the first 44 bytes.
struct __attribute__((packed)) Iwl3945RxonCmd {
    uint8_t  node_addr[6];
    uint16_t reserved1;
    uint8_t  bssid_addr[6];
    uint16_t reserved2;
    uint8_t  wlap_bssid_addr[6];
    uint16_t reserved3;
    uint8_t  dev_type;
    uint8_t  air_propagation;
    uint16_t reserved4;
    uint8_t  ofdm_basic_rates;
    uint8_t  cck_basic_rates;
    uint16_t assoc_id;
    uint32_t flags;
    uint32_t filter_flags;
    uint16_t channel;
    uint16_t reserved5;
};
static_assert(sizeof(Iwl3945RxonCmd) == 44);

struct __attribute__((packed)) Iwl4965RxonCmd {
    uint8_t  node_addr[6];
    uint16_t reserved1;
    uint8_t  bssid_addr[6];
    uint16_t reserved2;
    uint8_t  wlap_bssid_addr[6];
    uint16_t reserved3;
    uint8_t  dev_type;
    uint8_t  air_propagation;
    uint16_t rx_chain;
    uint8_t  ofdm_basic_rates;
    uint8_t  cck_basic_rates;
    uint16_t assoc_id;
    uint32_t flags;
    uint32_t filter_flags;
    uint16_t channel;
    uint8_t  ofdm_ht_single_stream_basic_rates;
    uint8_t  ofdm_ht_dual_stream_basic_rates;
};
static_assert(sizeof(Iwl4965RxonCmd) == 44);

struct __attribute__((packed)) IwlDvmRxonCmd {
    uint8_t  node_addr[6];
    uint16_t reserved1;
    uint8_t  bssid_addr[6];
    uint16_t reserved2;
    uint8_t  wlap_bssid_addr[6];
    uint16_t reserved3;
    uint8_t  dev_type;
    uint8_t  air_propagation;
    uint16_t rx_chain;
    uint8_t  ofdm_basic_rates;
    uint8_t  cck_basic_rates;
    uint16_t assoc_id;
    uint32_t flags;
    uint32_t filter_flags;
    uint16_t channel;
    uint8_t  ofdm_ht_single_stream_basic_rates;
    uint8_t  ofdm_ht_dual_stream_basic_rates;
    uint8_t  ofdm_ht_triple_stream_basic_rates;
    uint8_t  reserved5;
    uint16_t acquisition_data;
    uint16_t reserved6;
};
static_assert(sizeof(IwlDvmRxonCmd) == 50);

struct __attribute__((packed)) IwlRxonTimeCmd {
    uint64_t timestamp;
    uint16_t beacon_interval;
    uint16_t atim_window;
    uint32_t beacon_init_val;
    uint16_t listen_interval;
    uint8_t  dtim_period;
    uint8_t  delta_cp_bss_tbtts;
};
static_assert(sizeof(IwlRxonTimeCmd) == 20);

struct __attribute__((packed)) IwlAcQos {
    uint16_t cw_min;
    uint16_t cw_max;
    uint8_t  aifsn;
    uint8_t  reserved1;
    uint16_t edca_txop;
};
static_assert(sizeof(IwlAcQos) == 8);

struct __attribute__((packed)) IwlQosParamCmd {
    uint32_t qos_flags;
    IwlAcQos ac[4];
};
static_assert(sizeof(IwlQosParamCmd) == 36);

// Station Table commands (3945: 64B, 4965: 68B, DVM: 92B)
struct __attribute__((packed)) IwlStaIdModify {
    uint8_t  addr[6];
    uint16_t reserved1;
    uint8_t  sta_id;
    uint8_t  modify_mask;
    uint16_t reserved2;
};
static_assert(sizeof(IwlStaIdModify) == 12);

struct __attribute__((packed)) Iwl4965KeyInfo {
    uint16_t key_flags;
    uint8_t  tkip_rx_tsc_byte2;
    uint8_t  reserved1;
    uint16_t tkip_rx_ttak[5];
    uint8_t  key_offset;
    uint8_t  reserved2;
    uint8_t  key[16];
};
static_assert(sizeof(Iwl4965KeyInfo) == 32);

struct __attribute__((packed)) IwlDvmKeyInfo {
    Iwl4965KeyInfo base;
    uint64_t       tx_secur_seq_cnt;
    uint64_t       hw_tkip_mic_rx_key;
    uint64_t       hw_tkip_mic_tx_key;
};
static_assert(sizeof(IwlDvmKeyInfo) == 56);

struct __attribute__((packed)) Iwl3945AddStaCmd {
    uint8_t        mode;
    uint8_t        reserved[3];
    IwlStaIdModify sta;
    Iwl4965KeyInfo key;
    uint32_t       station_flags;
    uint32_t       station_flags_msk;
    uint16_t       tid_disable_tx;
    uint16_t       rate_n_flags;
    uint8_t        add_immediate_ba_tid;
    uint8_t        remove_immediate_ba_tid;
    uint16_t       add_immediate_ba_ssn;
};
static_assert(sizeof(Iwl3945AddStaCmd) == 64);

struct __attribute__((packed)) Iwl4965AddStaCmd {
    uint8_t        mode;
    uint8_t        reserved[3];
    IwlStaIdModify sta;
    Iwl4965KeyInfo key;
    uint32_t       station_flags;
    uint32_t       station_flags_msk;
    uint16_t       tid_disable_tx;
    uint16_t       reserved1;
    uint8_t        add_immediate_ba_tid;
    uint8_t        remove_immediate_ba_tid;
    uint16_t       add_immediate_ba_ssn;
    uint16_t       sleep_tx_count;
    uint16_t       reserved2;
};
static_assert(sizeof(Iwl4965AddStaCmd) == 68);

struct __attribute__((packed)) IwlDvmAddStaCmd {
    uint8_t        mode;
    uint8_t        reserved[3];
    IwlStaIdModify sta;
    IwlDvmKeyInfo  key;
    uint32_t       station_flags;
    uint32_t       station_flags_msk;
    uint16_t       tid_disable_tx;
    uint16_t       legacy_reserved;
    uint8_t        add_immediate_ba_tid;
    uint8_t        remove_immediate_ba_tid;
    uint16_t       add_immediate_ba_ssn;
    uint16_t       sleep_tx_count;
    uint16_t       reserved2;
};
static_assert(sizeof(IwlDvmAddStaCmd) == 92);

// Link Quality command (4965 & DVM identical, 88 bytes)
struct __attribute__((packed)) IwlLinkQualGeneralParams {
    uint8_t flags;
    uint8_t mimo_delimiter;
    uint8_t single_stream_ant_msk;
    uint8_t dual_stream_ant_msk;
    uint8_t start_rate_index[4];
};
static_assert(sizeof(IwlLinkQualGeneralParams) == 8);

struct __attribute__((packed)) IwlLinkQualAggParams {
    uint16_t agg_time_limit;
    uint8_t  agg_dis_start_th;
    uint8_t  agg_frame_cnt_limit;
    uint32_t reserved;
};
static_assert(sizeof(IwlLinkQualAggParams) == 8);

struct __attribute__((packed)) IwlLinkQualityCmd {
    uint8_t                  sta_id;
    uint8_t                  reserved1;
    uint16_t                 control;
    IwlLinkQualGeneralParams general_params;
    IwlLinkQualAggParams     agg_params;
    uint32_t                 rs_table[16];
    uint32_t                 reserved2;
};
static_assert(sizeof(IwlLinkQualityCmd) == 88);

// TX Commands (3945: 52B, 4965 & DVM: 56B)
struct __attribute__((packed)) Iwl3945TxCmdHdr {
    uint16_t len;
    uint16_t next_frame_len;
    uint32_t tx_flags;
    uint8_t  rate;
    uint8_t  sta_id;
    uint8_t  tid_tspec;
    uint8_t  sec_ctl;
    uint8_t  key[16];
    uint8_t  tkip_mic[8];
    uint32_t next_frame_info;
    uint32_t life_time;
    uint8_t  supp_rates[2];
    uint8_t  rts_retry_limit;
    uint8_t  data_retry_limit;
    uint16_t pm_frame_timeout;
    uint16_t driver_txop;
};
static_assert(sizeof(Iwl3945TxCmdHdr) == 52);

struct __attribute__((packed)) IwlAgnTxCmdHdr {
    uint16_t len;
    uint16_t next_frame_len;
    uint32_t tx_flags;
    uint8_t  scratch_try_cnt;
    uint8_t  scratch_bt_kill_cnt;
    uint16_t scratch_reserved;
    uint32_t rate_n_flags;
    uint8_t  sta_id;
    uint8_t  sec_ctl;
    uint8_t  initial_rate_index;
    uint8_t  reserved;
    uint8_t  key[16];
    uint16_t next_frame_flags;
    uint16_t reserved2;
    uint32_t life_time;
    uint32_t dram_lsb_ptr;
    uint8_t  dram_msb_ptr;
    uint8_t  rts_retry_limit;
    uint8_t  data_retry_limit;
    uint8_t  tid_tspec;
    uint16_t pm_frame_timeout;
    uint16_t driver_txop;
};
static_assert(sizeof(IwlAgnTxCmdHdr) == 56);

// RX frame structures
struct __attribute__((packed)) Iwl3945RxFrameStatsHdr {
    uint8_t  phy_count;
    uint8_t  id;
    uint8_t  rssi;
    uint8_t  agc;
    uint16_t sig_avg;
    uint16_t noise_diff;
};
static_assert(sizeof(Iwl3945RxFrameStatsHdr) == 8);

struct __attribute__((packed)) Iwl3945RxFrameHdrHdr {
    uint16_t channel;
    uint16_t phy_flags;
    uint8_t  reserved1;
    uint8_t  rate;
    uint16_t len;
};
static_assert(sizeof(Iwl3945RxFrameHdrHdr) == 8);

struct __attribute__((packed)) Iwl3945RxFrameEnd {
    uint32_t status;
    uint64_t timestamp;
    uint32_t beacon_timestamp;
};
static_assert(sizeof(Iwl3945RxFrameEnd) == 16);

struct __attribute__((packed)) IwlRxPhyRes {
    uint8_t  non_cfg_phy_cnt;
    uint8_t  cfg_phy_cnt;
    uint8_t  stat_id;
    uint8_t  reserved1;
    uint64_t timestamp;
    uint32_t beacon_time_stamp;
    uint16_t phy_flags;
    uint16_t channel;
    uint8_t  non_cfg_phy_buf[32];
    uint32_t rate_n_flags;
    uint16_t byte_count;
    uint16_t frame_time;
};
static_assert(sizeof(IwlRxPhyRes) == 60);

struct __attribute__((packed)) IwlRxMpduResStart {
    uint16_t byte_count;
    uint16_t reserved;
};
static_assert(sizeof(IwlRxMpduResStart) == 4);

// Calibration, Power, Coex, TX Power, LED commands
struct __attribute__((packed)) IwlCalibCfgElmnt {
    uint32_t is_enable;
    uint32_t start;
    uint32_t send_res;
    uint32_t apply_res;
    uint32_t reserved;
};

struct __attribute__((packed)) IwlCalibCfgStatus {
    IwlCalibCfgElmnt once;
    IwlCalibCfgElmnt perd;
    uint32_t         flags;
};

struct __attribute__((packed)) IwlCalibCfgCmd {
    IwlCalibCfgStatus ucd_calib_cfg;
    IwlCalibCfgStatus drv_calib_cfg;
    uint32_t          reserved1;
};
static_assert(sizeof(IwlCalibCfgCmd) == 92);

struct __attribute__((packed)) IwlWimaxCoexCmd {
    uint8_t flags;
    uint8_t reserved[3];
    uint8_t sta_prio[16 * 4];
};
static_assert(sizeof(IwlWimaxCoexCmd) == 68);

struct __attribute__((packed)) IwlBtCmd {
    uint8_t  flags;
    uint8_t  lead_time;
    uint8_t  max_kill;
    uint8_t  reserved;
    uint32_t kill_ack_mask;
    uint32_t kill_cts_mask;
};
static_assert(sizeof(IwlBtCmd) == 12);

struct __attribute__((packed)) Iwl3945PowerTableCmd {
    uint16_t flags;
    uint8_t  reserved[2];
    uint32_t rx_data_timeout;
    uint32_t tx_data_timeout;
    uint32_t sleep_interval[5];
};
static_assert(sizeof(Iwl3945PowerTableCmd) == 32);

struct __attribute__((packed)) IwlPowerTableCmd {
    uint16_t flags;
    uint8_t  keep_alive_seconds;
    uint8_t  debug_flags;
    uint32_t rx_data_timeout;
    uint32_t tx_data_timeout;
    uint32_t sleep_interval[5];
    uint32_t keep_alive_beacons;
};
static_assert(sizeof(IwlPowerTableCmd) == 36);

struct __attribute__((packed)) IwlDvmTxPowerDbmCmd {
    int8_t  global_lmt;
    uint8_t flags;
    int8_t  srv_chan_lmt;
    uint8_t reserved;
};
static_assert(sizeof(IwlDvmTxPowerDbmCmd) == 4);

struct __attribute__((packed)) Iwl3945TxPowerPerRate {
    uint8_t rate;
    uint8_t tx_gain;
    uint8_t dsp_atten;
    uint8_t reserved;
};

struct __attribute__((packed)) Iwl3945TxPowerTableCmd {
    uint8_t               band;
    uint8_t               reserved;
    uint16_t              channel;
    Iwl3945TxPowerPerRate power[12];
};
static_assert(sizeof(Iwl3945TxPowerTableCmd) == 52);

struct __attribute__((packed)) Iwl4965TxPowerTableCmd {
    uint8_t  band;
    uint8_t  reserved;
    uint16_t channel;
    uint32_t power_tbl[33];
};
static_assert(sizeof(Iwl4965TxPowerTableCmd) == 136);

struct __attribute__((packed)) IwlLedCmd {
    uint32_t interval;
    uint8_t  id;
    uint8_t  off;
    uint8_t  on;
    uint8_t  reserved;
};
static_assert(sizeof(IwlLedCmd) == 8);

// RX Sensitivity commands (4965 & DVM: legacy 11-entry and DVM enhanced 23-entry)
struct __attribute__((packed)) IwlSensitivityCmd {
    uint16_t control;
    uint16_t table[kHdTableSize];
};
static_assert(sizeof(IwlSensitivityCmd) == 24);

struct __attribute__((packed)) IwlEnhanceSensitivityCmd {
    uint16_t control;
    uint16_t enhance_table[kEnhanceHdTableSize];
};
static_assert(sizeof(IwlEnhanceSensitivityCmd) == 48);

// =========================================================================
// Unified 3945 / 4965 / DVM Device State
// =========================================================================
constexpr size_t kMaxCalibResults = 16;

struct CalibEntry {
    uint8_t          op_code = 0;
    usr::Vec<uint8_t> data{};
};

struct LegacyDvmDev {
    const ChipInfo* chip = nullptr;
    NicDev*         nic = nullptr;
    IwlTrans        trans{};
    FwImage         fw{};

    uint8_t  mac[6]{};
    uint8_t  cur_bssid[6]{};
    bool     has_bssid = false;
    bool     associated = false;
    uint16_t aid = 0;
    bool     ht = false;
    wifi::Channel channel{};
    uint32_t last_tx_rate = 0;
    uint16_t cur_freq_mhz = 2412u;
    bool     promisc_mgmt = true;
    bool     radio_on = true;
    bool     rxon_active = false;
    bool     ap_sta_added = false;
    bool ccmp_key = false;
    uint32_t rx_status = 0, ccmp_tx = 0, ccmp_rx = 0, ccmp_reject = 0;
    uint8_t  bcast_sta_id = kDvmBroadcastId;
    uint8_t  valid_tx_ant = 0x03u;
    uint8_t  valid_rx_ant = 0x03u;

    // Boot & async notification state
    bool     alive_seen = false;
    bool     alive_valid = false;
    uint8_t  alive_subtype = 0;
    bool     card_state_seen = false;
    uint32_t card_state_flags = 0;
    bool     calib_complete = false;
    bool     collecting_calib = false;

    CalibEntry calib[kMaxCalibResults]{};
    size_t     calib_count = 0;

    // Cached PHY result for 4965/DVM REPLY_RX_MPDU_CMD
    IwlRxPhyRes last_phy_res{};
    bool        last_phy_valid = false;

    // Diagnostics counters
    uint32_t hw_rx_ok = 0;
    uint32_t hw_rx_crc = 0;
    uint32_t hw_rx_drop = 0;
    uint32_t hw_tx_sub = 0;
    uint32_t hw_tx_ok = 0;
    uint32_t hw_tx_err = 0;
    uint32_t fw_err_cnt = 0;
    uint32_t notif_cnt = 0;
    wifi::BlockAck* ba = nullptr;
    uint32_t ba_sent = 0, ba_acked = 0;
    ac8265::RateControl rate{};
    unsigned programmed_rate = 0;
    unsigned batch_rate = 0;
    unsigned agg_limit = 0;
    bool agg_dirty = false;
    ~LegacyDvmDev() { if (ba) usr::free(ba); }
};

#include "dvm_ba.inc"

// =========================================================================
// Helpers
// =========================================================================
uint8_t first_antenna_bit(uint8_t ant_mask) {
    if (ant_mask & 0x01u) return 0x01u;
    if (ant_mask & 0x02u) return 0x02u;
    if (ant_mask & 0x04u) return 0x04u;
    return 0x01u;
}

uint8_t popcount_ant(uint8_t ant_mask) {
    uint8_t n = 0;
    if (ant_mask & 0x01u) ++n;
    if (ant_mask & 0x02u) ++n;
    if (ant_mask & 0x04u) ++n;
    return n ? n : 1u;
}

bool is_valid_unicast_bssid(const uint8_t bssid[6]) {
    const uint8_t all_or = static_cast<uint8_t>(bssid[0] | bssid[1] | bssid[2] |
                                                bssid[3] | bssid[4] | bssid[5]);
    const uint8_t all_and = static_cast<uint8_t>(bssid[0] & bssid[1] & bssid[2] &
                                                 bssid[3] & bssid[4] & bssid[5]);
    return all_or != 0u && all_and != 0xFFu && (bssid[0] & 1u) == 0u;
}

void store_calib_result(LegacyDvmDev* d, const uint8_t* payload, uint32_t len) {
    if (!payload || len < 4u) return;
    const uint8_t op = payload[0];

    // Replace existing calibration entry with same op_code if present
    size_t idx = d->calib_count;
    for (size_t i = 0; i < d->calib_count; ++i) {
        if (d->calib[i].op_code == op) {
            idx = i;
            break;
        }
    }
    if (idx >= kMaxCalibResults) return;

    d->calib[idx].op_code = op;
    d->calib[idx].data.clear();
    if (!d->calib[idx].data.append(payload, len)) return;
    if (idx == d->calib_count) ++d->calib_count;
}

int16_t clamp_rssi(int32_t rssi) {
    if (rssi < -110) return -110;
    if (rssi > -5) return -5;
    return static_cast<int16_t>(rssi);
}

int16_t calc_rssi_4965(const IwlRxPhyRes* phy) {
    // Linux il4965_calc_rssi: non_cfg_phy_buf holds il4965_rx_non_cfg_phy
    // offset 0: ant_selection (le16), offset 2: agc_info (le16), offset 4..9: rssi_info[6]
    const uint8_t* buf = phy->non_cfg_phy_buf;
    const uint16_t agc_info = abi::rd_le16(buf + 2);
    const int32_t agc = static_cast<int32_t>((agc_info & 0x3F80u) >> 7);
    const uint16_t phy_flags = abi::le16_to_cpu(phy->phy_flags);
    const uint32_t valid_ant = (phy_flags & 0x0070u) >> 4;

    uint8_t max_rssi = 0;
    for (uint32_t i = 0; i < 3u; ++i) {
        if (valid_ant & (1u << i)) {
            const uint8_t r = buf[4u + (i << 1)];
            if (r > max_rssi) max_rssi = r;
        }
    }
    if (max_rssi == 0u) {
        for (uint32_t i = 0; i < 3u; ++i) {
            const uint8_t r = buf[4u + (i << 1)];
            if (r > max_rssi) max_rssi = r;
        }
    }
    return clamp_rssi(static_cast<int32_t>(max_rssi) - agc - kIwl4965RssiOffset);
}

int16_t calc_rssi_dvm(const IwlRxPhyRes* phy) {
    // Linux iwlagn_calc_rssi: non_cfg_phy_buf holds 8 x __le32
    const uint8_t* buf = phy->non_cfg_phy_buf;
    const uint32_t agc_dw = abi::rd_le32(buf + 1u * 4u);
    const int32_t agc = static_cast<int32_t>((agc_dw & 0xFE00u) >> 9);

    const uint32_t rssi_ab = abi::rd_le32(buf + 2u * 4u);
    const uint32_t rssi_c_dw = abi::rd_le32(buf + 3u * 4u);
    const uint32_t rssi_a = rssi_ab & 0xFFu;
    const uint32_t rssi_b = (rssi_ab >> 16) & 0xFFu;
    const uint32_t rssi_c = rssi_c_dw & 0xFFu;

    uint32_t max_rssi = rssi_a;
    if (rssi_b > max_rssi) max_rssi = rssi_b;
    if (rssi_c > max_rssi) max_rssi = rssi_c;
    return clamp_rssi(static_cast<int32_t>(max_rssi) - agc - kIwlDvmRssiOffset);
}

// =========================================================================
// Async Notification Handler (shared by on_notif and rx_80211)
// =========================================================================
void handle_notif(LegacyDvmDev* d, const RxPacket& pkt) {
    if (pkt.group_id != 0u) return;
    ++d->notif_cnt;

    switch (pkt.cmd_id) {
    case kCmdAlive: {
        if (pkt.payload && pkt.payload_len >= sizeof(IwlAliveResp)) {
            IwlAliveResp resp{};
            __builtin_memcpy(&resp, pkt.payload, sizeof(resp));
            d->alive_seen = true;
            d->alive_subtype = resp.ver_subtype;
            d->alive_valid = (abi::le32_to_cpu(resp.is_valid) == kUcodeValidOk);
            if (d->alive_valid && d->alive_subtype != kAliveSubtypeInit) {
                d->trans.fw_alive = true;
            }
        }
        break;
    }
    case kCmdCardStateNotif: {
        if (pkt.payload && pkt.payload_len >= sizeof(IwlCardStateNotif)) {
            const uint32_t flags = abi::rd_le32(pkt.payload);
            d->card_state_seen = true;
            d->card_state_flags = flags;
            d->trans.rf_killed =
                (flags & (kCardStateHwDisabled | kCardStateSwDisabled | kCardStateCtDisabled)) != 0u;
        }
        break;
    }
    case kCmdCalibResNotif: {
        if (d->collecting_calib && pkt.payload && pkt.payload_len >= 4u) {
            store_calib_result(d, pkt.payload, pkt.payload_len);
        }
        break;
    }
    case kCmdCalibCompleteNotif: {
        d->calib_complete = true;
        break;
    }
    case kCmdRxPhy: {
        if (pkt.payload && pkt.payload_len >= sizeof(IwlRxPhyRes)) {
            __builtin_memcpy(&d->last_phy_res, pkt.payload, sizeof(IwlRxPhyRes));
            d->last_phy_valid = true;
        }
        break;
    }
    case kCmdCompressedBa: {
        if (!d->ba || !pkt.payload || pkt.payload_len < 28u || pkt.payload[8] != kApStaId ||
            pkt.payload[9] != 0 || abi::rd_le16(pkt.payload + 20) != d->trans.txq[2].hw_qid) break;
        ++d->ba->notifications;
        // Retry attempts in this BA and descriptors retired by the scheduler
        // cover different intervals. Only single-frame responses give final status.
        dvm_complete(d, pkt.payload[22]);
        d->ba_sent += pkt.payload[24];
        d->ba_acked += pkt.payload[25];
        const unsigned sent = pkt.payload[24], acked = pkt.payload[25];
        if (d->agg_limit && sent && acked <= sent && d->batch_rate != 0xffu) {
            // A BA covers a variable number of frames. Treat a quarter or
            // more missing as heavy retries, and probe up on clean batches.
            const unsigned retries = acked == sent ? 0 : (sent - acked) * 4 >= sent ? 2 : 1;
            d->rate.complete(d->batch_rate, acked != 0, retries);
        }
        break;
    }
    case kCmdTx: {
        if (d->ba && ((pkt.seq >> 8) & 31u) == d->trans.txq[2].hw_qid) {
            if (!pkt.payload || pkt.payload_len < 40u) break;
            d->last_tx_rate = abi::rd_le32(pkt.payload + 4);
            if (pkt.payload[0] > 1) {
                ++d->ba->tx_batches;
                if (d->last_tx_rate & (1u << 8)) {
                    const unsigned mcs = d->last_tx_rate & 0xffu;
                    d->batch_rate = mcs >= 12 ? mcs - 4 : mcs;
                } else {
                    d->batch_rate = 0xffu;
                }
                break; // Wait for the compressed BA before recycling descriptors.
            }
            if (!dvm_complete(d, pkt.payload[36])) break;
        } else {
            d->trans.reclaim_tx(1u, pkt.seq);
        }
        if (pkt.payload) {
            uint32_t st = 0;
            if (d->chip->family == Family::kIwl3945 && pkt.payload_len >= 12u) {
                st = abi::rd_le32(pkt.payload + 8u) & kTxStatusMask;
            } else if (d->chip->is_6300() && pkt.payload_len >= 36u) {
                st = abi::rd_le16(pkt.payload + 32u) & kTxStatusMask;
                if (st == kTxStatusSuccess || st == kTxStatusDirectDone)
                    d->last_tx_rate = abi::rd_le32(pkt.payload + 4u);
            } else if (pkt.payload_len >= 32u) {
                // il4965_tx_resp: status sits at offset 28..31
                st = abi::rd_le32(pkt.payload + 28u) & kTxStatusMask;
            }
            if (st == kTxStatusSuccess || st == kTxStatusDirectDone) ++d->hw_tx_ok;
            else ++d->hw_tx_err;
        }
        break;
    }
    case kCmdError: {
        ++d->fw_err_cnt;
        break;
    }
    case kCmdStatisticsNotif:
    case kCmdBeaconNotif:
    case kCmdMissedBeacons:
    default:
        break;
    }
}

void on_notif_cb(void* ctx, const RxPacket& pkt) {
    if (ctx) handle_notif(static_cast<LegacyDvmDev*>(ctx), pkt);
}

// Polls RX queue for up to timeout_ms until pred() becomes true.
template <class Pred>
bool wait_rx_event(LegacyDvmDev* d, uint32_t timeout_ms, Pred pred) {
    const uint32_t iters = timeout_ms * 2u; // 500 us per step
    for (uint32_t i = 0; i < iters; ++i) {
        RxPacket pkt{};
        while (d->trans.pop_rx(pkt)) {
            handle_notif(d, pkt);
            d->trans.repost_rx(pkt.slot);
        }
        d->trans.ack_irq();
        if (pred()) return true;
        delay_us(500u);
    }
    return pred();
}

void dvm_drain_txq(LegacyDvmDev* d, uint32_t timeout_ms) {
    auto& q = d->trans.txq[2];
    (void)wait_rx_event(d, timeout_ms, [&]() { return q.read_ptr == q.write_ptr; });
}

// =========================================================================
// Unified Firmware Configuration Commands (TX Power, QoS, STA, LQ, RXON)
// =========================================================================
bool send_power_table_cam(LegacyDvmDev* d) {
    if (d->chip->family == Family::kIwl3945) {
        Iwl3945PowerTableCmd cmd{};
        return d->trans.send_cmd(make_cmd_id(0, kCmdPowerTable), &cmd, sizeof(cmd));
    }
    IwlPowerTableCmd cmd{};
    return d->trans.send_cmd(make_cmd_id(0, kCmdPowerTable), &cmd, sizeof(cmd));
}

bool send_led_state(LegacyDvmDev* d, bool on) {
    IwlLedCmd cmd{};
    cmd.interval = abi::cpu_to_le32(kLedDefIntervalUs);
    cmd.id = kLedLinkId;
    cmd.on = on ? kLedSolidOn : 0u;
    cmd.off = on ? 0u : kLedSolidOn;
    return d->trans.send_cmd(make_cmd_id(0, kCmdLeds), &cmd, sizeof(cmd));
}

bool send_tx_power(LegacyDvmDev* d) {
    const uint8_t ch = freq_to_channel(d->cur_freq_mhz) ? freq_to_channel(d->cur_freq_mhz) : 1u;
    const bool is_24g = d->cur_freq_mhz < 4800u;

    if (d->chip->family == Family::kDvm) {
        IwlDvmTxPowerDbmCmd cmd{};
        cmd.global_lmt = 30; // 15 dBm in half-dBm units
        cmd.flags = kTxPowerNoClosed;
        cmd.srv_chan_lmt = kTxPowerAuto;
        cmd.reserved = 0;
        const uint8_t opcode = (d->fw.api_ver == 1u) ? kCmdTxPowerDbmV1 : kCmdTxPowerDbm;
        return d->trans.send_cmd(make_cmd_id(0, opcode), &cmd, sizeof(cmd));
    }

    if (d->chip->family == Family::kIwl4965) {
        Iwl4965TxPowerTableCmd cmd{};
        cmd.band = is_24g ? 1u : 0u;
        cmd.channel = abi::cpu_to_le16(ch);
        // Nominal conservative gain/DSP attenuation pair for both TX chains (A & B)
        const uint8_t gain = is_24g ? 0x28u : 0x2Cu;
        const uint8_t atten = 110u;
        const uint32_t entry = static_cast<uint32_t>(gain) |
                               (static_cast<uint32_t>(gain) << 8) |
                               (static_cast<uint32_t>(atten) << 16) |
                               (static_cast<uint32_t>(atten) << 24);
        for (size_t i = 0; i < 33; ++i) {
            cmd.power_tbl[i] = abi::cpu_to_le32(entry);
        }
        return d->trans.send_cmd(make_cmd_id(0, kCmdTxPwrTable), &cmd, sizeof(cmd));
    }

    // 3945ABG
    static constexpr uint8_t kPlcpRates[12] = {
        10, 20, 55, 110, // CCK 1, 2, 5.5, 11 Mbps
        13, 15, 5, 7, 9, 11, 1, 3 // OFDM 6..54 Mbps
    };
    Iwl3945TxPowerTableCmd cmd{};
    cmd.band = is_24g ? 1u : 0u;
    cmd.channel = abi::cpu_to_le16(ch);
    const uint8_t gain = is_24g ? 0x28u : 0x2Cu;
    for (size_t i = 0; i < 12; ++i) {
        cmd.power[i].rate = kPlcpRates[i];
        cmd.power[i].tx_gain = gain;
        cmd.power[i].dsp_atten = 110u;
        cmd.power[i].reserved = 0;
    }
    return d->trans.send_cmd(make_cmd_id(0, kCmdTxPwrTable), &cmd, sizeof(cmd));
}

bool send_qos_params(LegacyDvmDev* d) {
    IwlQosParamCmd cmd{};
    cmd.qos_flags = abi::cpu_to_le32(kQosParamFlgUpdateEdca | (d->ht ? 2u : 0u));
    // Standard 802.11 EDCA defaults: BK (0), BE (1), VI (2), VO (3)
    const uint16_t cw_min[4] = { 15u, 15u, 7u, 3u };
    const uint16_t cw_max[4] = { 1023u, 1023u, 15u, 7u };
    const uint8_t  aifsn[4]  = { 7u, 3u, 2u, 2u };
    const uint16_t txop[4]   = { 0u, 0u, 3008u, 1504u };
    for (int i = 0; i < 4; ++i) {
        cmd.ac[i].cw_min = abi::cpu_to_le16(cw_min[i]);
        cmd.ac[i].cw_max = abi::cpu_to_le16(cw_max[i]);
        cmd.ac[i].aifsn = aifsn[i];
        cmd.ac[i].reserved1 = 0;
        cmd.ac[i].edca_txop = abi::cpu_to_le16(txop[i]);
    }
    return d->trans.send_cmd(make_cmd_id(0, kCmdQosParam), &cmd, sizeof(cmd));
}

bool send_rxon_timing(LegacyDvmDev* d) {
    IwlRxonTimeCmd cmd{};
    cmd.timestamp = 0;
    cmd.beacon_interval = abi::cpu_to_le16(100u);
    cmd.atim_window = 0;
    cmd.beacon_init_val = abi::cpu_to_le32(100u * 1024u);
    cmd.listen_interval = abi::cpu_to_le16(1u);
    cmd.dtim_period = 1u;
    cmd.delta_cp_bss_tbtts = 0;
    return d->trans.send_cmd(make_cmd_id(0, kCmdRxonTiming), &cmd, sizeof(cmd));
}

bool fw_has_enhance_sens_tbl(const FwImage& fw) {
    if (!fw.is_tlv || fw.raw.size() < 88u) return false;
    const auto* buf = reinterpret_cast<const uint8_t*>(fw.raw.data());
    const size_t size = fw.raw.size();
    if (abi::rd_le32(buf + 0u) != 0u || abi::rd_le32(buf + 4u) != kIwlTlvMagic) return false;

    size_t pos = 88u;
    while (size - pos >= 8u) {
        const uint32_t tlv_type = abi::rd_le32(buf + pos);
        const uint32_t tlv_len  = abi::rd_le32(buf + pos + 4u);
        const size_t   data_pos = pos + 8u;
        if (tlv_len > size - data_pos) return false;
        const size_t pad = (4u - (tlv_len & 3u)) & 3u;
        if (pad > (size - data_pos) - tlv_len) return false;
        if (tlv_type == kTlvEnhanceSensTbl && tlv_len == 0u) return true;
        pos = data_pos + tlv_len + pad;
    }
    return false;
}

bool is_dvm_hd_v2(uint16_t dev_id) {
    return dev_id == 0x0887u || dev_id == 0x0888u || // Centrino 2230 (2030)
           dev_id == 0x0890u || dev_id == 0x0891u || // Centrino 2200 (2000)
           dev_id == 0x0892u || dev_id == 0x0893u || // Centrino 135
           dev_id == 0x0894u || dev_id == 0x0895u;   // Centrino 105
}

void build_legacy_sensitivity_tbl(uint16_t tbl[kHdTableSize]) {
    tbl[kHdMinEnergyCckDetIdx]         = abi::cpu_to_le16(100u); // nrg_th_cck
    tbl[kHdMinEnergyOfdmDetIdx]        = abi::cpu_to_le16(100u); // nrg_th_ofdm
    tbl[kHdAutoCorr32X1ThAddMinIdx]    = abi::cpu_to_le16(105u); // auto_corr_ofdm_x1
    tbl[kHdAutoCorr32X1ThAddMinMrcIdx] = abi::cpu_to_le16(220u); // auto_corr_ofdm_mrc_x1
    tbl[kHdAutoCorr40X4ThAddMinMrcIdx] = abi::cpu_to_le16(200u); // auto_corr_cck_mrc
    tbl[kHdAutoCorr32X4ThAddMinIdx]    = abi::cpu_to_le16(85u);  // auto_corr_ofdm
    tbl[kHdAutoCorr32X4ThAddMinMrcIdx] = abi::cpu_to_le16(170u); // auto_corr_ofdm_mrc
    tbl[kHdBarkerCorrThAddMinIdx]      = abi::cpu_to_le16(190u); // barker_corr_th_min
    tbl[kHdBarkerCorrThAddMinMrcIdx]   = abi::cpu_to_le16(390u); // barker_corr_th_min_mrc
    tbl[kHdAutoCorr40X4ThAddMinIdx]    = abi::cpu_to_le16(125u); // auto_corr_cck
    tbl[kHdOfdmEnergyThInIdx]          = abi::cpu_to_le16(62u);  // nrg_th_cca
}

bool send_sensitivity_init(LegacyDvmDev* d) {
    if (d->chip->family == Family::kIwl3945) return true;

    uint16_t base_tbl[kHdTableSize]{};
    build_legacy_sensitivity_tbl(base_tbl);

    if (d->chip->family == Family::kDvm && fw_has_enhance_sens_tbl(d->fw)) {
        IwlEnhanceSensitivityCmd cmd{};
        cmd.control = abi::cpu_to_le16(kSensitivityCtrlWorkTable);
        __builtin_memcpy(cmd.enhance_table, base_tbl, sizeof(base_tbl));

        if (is_dvm_hd_v2(d->chip->device_id)) {
            cmd.enhance_table[11] = abi::cpu_to_le16(1u);   // HD_INA_NON_SQUARE_DET_OFDM_DATA_V2
            cmd.enhance_table[12] = abi::cpu_to_le16(1u);   // HD_INA_NON_SQUARE_DET_CCK_DATA_V2
            cmd.enhance_table[13] = abi::cpu_to_le16(1u);   // HD_CORR_11_INSTEAD_OF_CORR_9_EN_DATA_V2
            cmd.enhance_table[14] = abi::cpu_to_le16(600u); // HD_OFDM_NON_SQUARE_DET_SLOPE_MRC_DATA_V2
            cmd.enhance_table[15] = abi::cpu_to_le16(40u);  // HD_OFDM_NON_SQUARE_DET_INTERCEPT_MRC_DATA_V2
            cmd.enhance_table[16] = abi::cpu_to_le16(486u); // HD_OFDM_NON_SQUARE_DET_SLOPE_DATA_V2
            cmd.enhance_table[17] = abi::cpu_to_le16(45u);  // HD_OFDM_NON_SQUARE_DET_INTERCEPT_DATA_V2
            cmd.enhance_table[18] = abi::cpu_to_le16(853u); // HD_CCK_NON_SQUARE_DET_SLOPE_MRC_DATA_V2
            cmd.enhance_table[19] = abi::cpu_to_le16(60u);  // HD_CCK_NON_SQUARE_DET_INTERCEPT_MRC_DATA_V2
            cmd.enhance_table[20] = abi::cpu_to_le16(476u); // HD_CCK_NON_SQUARE_DET_SLOPE_DATA_V2
            cmd.enhance_table[21] = abi::cpu_to_le16(99u);  // HD_CCK_NON_SQUARE_DET_INTERCEPT_DATA_V2
        } else {
            cmd.enhance_table[11] = abi::cpu_to_le16(0u);   // HD_INA_NON_SQUARE_DET_OFDM_DATA_V1
            cmd.enhance_table[12] = abi::cpu_to_le16(0u);   // HD_INA_NON_SQUARE_DET_CCK_DATA_V1
            cmd.enhance_table[13] = abi::cpu_to_le16(0u);   // HD_CORR_11_INSTEAD_OF_CORR_9_EN_DATA_V1
            cmd.enhance_table[14] = abi::cpu_to_le16(668u); // HD_OFDM_NON_SQUARE_DET_SLOPE_MRC_DATA_V1
            cmd.enhance_table[15] = abi::cpu_to_le16(4u);   // HD_OFDM_NON_SQUARE_DET_INTERCEPT_MRC_DATA_V1
            cmd.enhance_table[16] = abi::cpu_to_le16(486u); // HD_OFDM_NON_SQUARE_DET_SLOPE_DATA_V1
            cmd.enhance_table[17] = abi::cpu_to_le16(37u);  // HD_OFDM_NON_SQUARE_DET_INTERCEPT_DATA_V1
            cmd.enhance_table[18] = abi::cpu_to_le16(853u); // HD_CCK_NON_SQUARE_DET_SLOPE_MRC_DATA_V1
            cmd.enhance_table[19] = abi::cpu_to_le16(4u);   // HD_CCK_NON_SQUARE_DET_INTERCEPT_MRC_DATA_V1
            cmd.enhance_table[20] = abi::cpu_to_le16(476u); // HD_CCK_NON_SQUARE_DET_SLOPE_DATA_V1
            cmd.enhance_table[21] = abi::cpu_to_le16(99u);  // HD_CCK_NON_SQUARE_DET_INTERCEPT_DATA_V1
        }
        cmd.enhance_table[22] = 0u;
        return d->trans.send_cmd(make_cmd_id(0, kCmdSensitivity), &cmd, sizeof(cmd));
    }

    IwlSensitivityCmd cmd{};
    cmd.control = abi::cpu_to_le16(kSensitivityCtrlWorkTable);
    __builtin_memcpy(cmd.table, base_tbl, sizeof(base_tbl));
    return d->trans.send_cmd(make_cmd_id(0, kCmdSensitivity), &cmd, sizeof(cmd));
}

bool send_link_quality(LegacyDvmDev* d, uint8_t sta_id, bool async) {
    if (d->chip->family == Family::kIwl3945) return true;

    const bool is_24g = d->cur_freq_mhz < 4800u;
    const uint8_t valid_ant = d->valid_tx_ant ? d->valid_tx_ant : 0x01u;
    const uint8_t ant1 = first_antenna_bit(valid_ant);

    // Collect valid single-TX antennas so retries alternate antennas across rs_table[].
    uint8_t ants[3]{};
    uint8_t ant_cnt = 0u;
    if (valid_ant & 0x01u) ants[ant_cnt++] = 0x01u;
    if (valid_ant & 0x02u) ants[ant_cnt++] = 0x02u;
    if (valid_ant & 0x04u) ants[ant_cnt++] = 0x04u;
    if (ant_cnt == 0u) ants[ant_cnt++] = 0x01u;

    uint8_t dual = static_cast<uint8_t>(valid_ant & ~ant1);
    if (d->chip->is_6300() && (valid_ant & 0x03u) == 0x03u) dual = 0x03u;
    else if (!dual) dual = 0x03u;
    else if (popcount_ant(valid_ant) == 2u) dual = valid_ant;

    IwlLinkQualityCmd lq{};
    lq.sta_id = sta_id;
    lq.general_params.flags = 0u;
    lq.general_params.mimo_delimiter = 0u;
    lq.general_params.single_stream_ant_msk = ant1;
    lq.general_params.dual_stream_ant_msk = dual;
    lq.agg_params.agg_time_limit = abi::cpu_to_le16(4000u);
    lq.agg_params.agg_dis_start_th = 3u;
    lq.agg_params.agg_frame_cnt_limit = sta_id == kApStaId && d->agg_limit ? d->agg_limit : 1u;

    // 2.4 GHz descending fallback: 54->48->36->24->18->12->11->5.5->2->1 Mbps
    static constexpr uint32_t kRates24g[10] = {
        kRate54mPlcp,
        kRate48mPlcp,
        kRate36mPlcp,
        kRate24mPlcp,
        kRate18mPlcp,
        kRate12mPlcp,
        static_cast<uint32_t>(kRate11mPlcp) | kRateMcsCckMsk,
        static_cast<uint32_t>(kRate5mPlcp)  | kRateMcsCckMsk,
        static_cast<uint32_t>(kRate2mPlcp)  | kRateMcsCckMsk,
        static_cast<uint32_t>(kRate1mPlcp)  | kRateMcsCckMsk,
    };
    // 5 GHz descending fallback: 54->48->36->24->18->12->9->6 Mbps
    static constexpr uint32_t kRates5g[8] = {
        kRate54mPlcp,
        kRate48mPlcp,
        kRate36mPlcp,
        kRate24mPlcp,
        kRate18mPlcp,
        kRate12mPlcp,
        kRate9mPlcp,
        kRate6mPlcp,
    };

    const bool is_bcast = (sta_id == d->bcast_sta_id);
    const uint32_t basic_rate = is_24g
                                    ? (static_cast<uint32_t>(kRate1mPlcp) | kRateMcsCckMsk)
                                    : static_cast<uint32_t>(kRate6mPlcp);

    for (unsigned i = 0; i < 16u; ++i) {
        if (d->ht && !is_bcast && i < 12) {
            // DVM and Gen 1 MVM share HT rate words. Fill the retries
            // below the selected rate, ending with legacy fallback.
            const unsigned top = d->rate.index;
            const unsigned index = top - i * top / 11;
            uint32_t word = ac8265::rate_word(false, index, d->channel.width, ant1);
            if (index >= 8) ++lq.general_params.mimo_delimiter;
            if (!i && d->channel.width == 40 && d->channel.short_gi40) word |= kRateMcsShortGi;
            lq.rs_table[i] = abi::cpu_to_le32(word);
            continue;
        }
        uint32_t base_rnf = basic_rate;
        if (!is_bcast) {
            if (is_24g) {
                base_rnf = kRates24g[(i < 10u) ? i : 9u];
            } else {
                base_rnf = kRates5g[(i < 8u) ? i : 7u];
            }
        }
        const uint32_t ant_flags = static_cast<uint32_t>(ants[i % ant_cnt]) << kRateMcsAntPos;
        lq.rs_table[i] = abi::cpu_to_le32(base_rnf | ant_flags);
    }

    if (!d->trans.send_cmd(make_cmd_id(0, kCmdTxLinkQuality), &lq, sizeof(lq),
                           nullptr, nullptr, 500u, async)) return false;
    if (!is_bcast) d->programmed_rate = d->rate.index;
    return true;
}

bool send_add_sta(LegacyDvmDev* d, uint8_t sta_id, const uint8_t addr[6]) {
    uint8_t resp[8]{};
    uint32_t resp_len = sizeof(resp);
    bool ok = false;

    if (d->chip->family == Family::kIwl3945) {
        Iwl3945AddStaCmd cmd{};
        __builtin_memcpy(cmd.sta.addr, addr, 6);
        cmd.sta.sta_id = sta_id;
        ok = d->trans.send_cmd(make_cmd_id(0, kCmdAddSta), &cmd, sizeof(cmd), resp, &resp_len);
    } else if (d->chip->family == Family::kIwl4965) {
        Iwl4965AddStaCmd cmd{};
        __builtin_memcpy(cmd.sta.addr, addr, 6);
        cmd.sta.sta_id = sta_id;
        ok = d->trans.send_cmd(make_cmd_id(0, kCmdAddSta), &cmd, sizeof(cmd), resp, &resp_len);
    } else {
        IwlDvmAddStaCmd cmd{};
        __builtin_memcpy(cmd.sta.addr, addr, 6);
        cmd.sta.sta_id = sta_id;
        if (sta_id == kApStaId && d->ht) {
            const auto& ch = d->channel;
            cmd.station_flags = abi::cpu_to_le32((ch.ampdu_exponent << 19) | (ch.mpdu_spacing << 23) |
                (ch.width == 40 ? kStaHt40 : 0u) | (ch.streams == 1 ? kStaDisableMimo : 0u));
        }
        ok = d->trans.send_cmd(make_cmd_id(0, kCmdAddSta), &cmd, sizeof(cmd), resp, &resp_len);
    }
    if (!ok || (d->chip->is_6300() && (!resp_len || !(resp[0] & 1u)))) return false;
    const bool configured = send_link_quality(d, sta_id);
    return configured || !d->chip->is_6300();
}

uint16_t build_rx_chain(const LegacyDvmDev* d) {
    const uint8_t valid = d->valid_rx_ant ? d->valid_rx_ant : 0x03u;
    uint8_t active_cnt = popcount_ant(valid);
    if (active_cnt > 2u) active_cnt = 2u;
    // The 6300 is kept awake in CAM. Leave both chains receiving so an
    // incoming two-stream PPDU can be decoded without a wakeup transition.
    const uint8_t idle_cnt = d->ht ? d->channel.streams : 1u;

    uint16_t rx_chain = static_cast<uint16_t>(valid << kRxonRxChainValidPos);
    rx_chain |= static_cast<uint16_t>(active_cnt << kRxonRxChainMimoCntPos);
    rx_chain |= static_cast<uint16_t>(idle_cnt << kRxonRxChainCntPos);
    return rx_chain;
}

bool send_rxon_cmd(LegacyDvmDev* d, bool assoc) {
    const uint8_t ch = freq_to_channel(d->cur_freq_mhz) ? freq_to_channel(d->cur_freq_mhz) : 1u;
    const bool is_24g = d->cur_freq_mhz < 4800u;

    uint32_t flags = kRxonFlgTsf2Host;
    if (d->ht && d->channel.width == 40) {
        flags |= kRxonFlgMixed40;
        if (d->channel.secondary < 0) flags |= kRxonFlgPrimaryHigh;
    }
    if (is_24g) {
        flags |= kRxonFlgBand24g | kRxonFlgAutoDetect;
        if (assoc) flags |= kRxonFlgTggProtect;
    } else {
        flags |= kRxonFlgShortSlot;
    }

    // Only the associated 6300 AP station gets a pairwise hardware key.
    uint32_t filter = kRxonFilterAcceptGrp | kRxonFilterDisDecrypt | kRxonFilterDisGrpDecrypt |
                      kRxonFilterBconAware;
    if (assoc && d->chip->is_6300()) filter &= ~kRxonFilterDisDecrypt;
    if (d->promisc_mgmt) {
        filter |= kRxonFilterPromisc | kRxonFilterCtl2Host;
    }
    if (assoc && d->has_bssid) {
        filter |= kRxonFilterAssoc;
    }

    IwlDvmRxonCmd rxon{};
    __builtin_memcpy(rxon.node_addr, d->mac, 6);
    if (d->has_bssid) {
        __builtin_memcpy(rxon.bssid_addr, d->cur_bssid, 6);
    }
    rxon.dev_type = kRxonDevTypeEss;
    rxon.air_propagation = 0;
    rxon.ofdm_basic_rates = 0x15u; // 6, 12, 24 Mbps mandatory OFDM
    rxon.cck_basic_rates = 0x0Fu;  // 1, 2, 5.5, 11 Mbps CCK
    rxon.assoc_id = abi::cpu_to_le16(assoc ? d->aid : 0u);
    rxon.flags = abi::cpu_to_le32(flags);
    rxon.filter_flags = abi::cpu_to_le32(filter);
    rxon.channel = abi::cpu_to_le16(ch);

    if (d->chip->family == Family::kIwl3945) {
        return d->trans.send_cmd(make_cmd_id(0, kCmdRxon), &rxon, sizeof(Iwl3945RxonCmd));
    }

    rxon.rx_chain = abi::cpu_to_le16(build_rx_chain(d));
    rxon.ofdm_ht_single_stream_basic_rates = 0xFFu;
    rxon.ofdm_ht_dual_stream_basic_rates = 0xFFu;

    if (d->chip->family == Family::kIwl4965) {
        return d->trans.send_cmd(make_cmd_id(0, kCmdRxon), &rxon, sizeof(Iwl4965RxonCmd));
    }

    rxon.ofdm_ht_triple_stream_basic_rates = 0xFFu;
    return d->trans.send_cmd(make_cmd_id(0, kCmdRxon), &rxon, sizeof(IwlDvmRxonCmd));
}

bool commit_rxon(LegacyDvmDev* d) {
    if (!d->radio_on || d->trans.rf_killed || !d->trans.fw_alive) return false;

    (void)dvm_reset_ba_txq(d, false);
    d->trans.txq[1].clear_all_tx_keys();
    d->ccmp_key = false;
    // Step 1: Unassociated RXON tunes channel/band/BSSID and resets station table cleanly.
    if (!send_rxon_cmd(d, false)) return false;

    // Step 2: Re-populate broadcast station (and AP station if BSSID is set).
    static constexpr uint8_t kBcastMac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    if (!send_add_sta(d, d->bcast_sta_id, kBcastMac) && d->chip->is_6300()) return false;

    d->ap_sta_added = false;
    if (d->has_bssid) {
        d->ap_sta_added = send_add_sta(d, kApStaId, d->cur_bssid);
        if (!d->ap_sta_added && d->chip->is_6300()) return false;
    }

    // Step 3: Program QoS EDCA parameters.
    (void)send_qos_params(d);

    // Step 4: If associated with a specific AP BSSID, send RXON_TIMING, commit associated RXON,
    //         and refresh the AP station's multi-rate Link Quality table.
    if (d->associated && d->has_bssid) {
        (void)send_rxon_timing(d);
        if (!send_rxon_cmd(d, true) && d->chip->is_6300()) return false;
        if (d->ap_sta_added) {
            (void)send_link_quality(d, kApStaId);
        }
    }

    // Step 5: RXON wipes internal TX power table — always restore TX power afterward.
    (void)send_tx_power(d);

    d->rxon_active = true;
    return true;
}

// =========================================================================
// Firmware Boot Sequence (Two-Stage for 4965/DVM with INIT, Single-Stage for 3945)
// =========================================================================
// Both images need the board-specific oscillator trim before starting the radio.
bool send_crystal_calibration(LegacyDvmDev* d) {
    if (!d->trans.crystal_valid) return false;
    constexpr uint8_t kCrystalOpcode = 15u;
    const uint8_t crystal[] = {kCrystalOpcode, 0u, 1u, 1u, d->trans.crystal_caps[0], d->trans.crystal_caps[1], 0u, 0u};
    return d->trans.send_cmd(kCmdPhyCalib, crystal, sizeof(crystal));
}

bool boot_firmware(LegacyDvmDev* d) {
    d->trans.fw_alive = false;
    d->rxon_active = false;
    d->ap_sta_added = false;
    d->last_phy_valid = false;
    d->calib_count = 0;

    // Two-stage boot when INIT uCode is present (4965 & DVM 1000/2000/5000/6000)
    if (d->fw.has_init && d->chip->family != Family::kIwl3945) {
        d->alive_seen = false;
        d->alive_valid = false;
        d->calib_complete = false;
        d->collecting_calib = (d->chip->family == Family::kDvm);

        if (!d->trans.start_fw(d->fw, FwImgKind::kInit)) return false;

        if (!wait_rx_event(d, 1500u, [&]() { return d->alive_seen; }) || !d->alive_valid) {
            d->collecting_calib = false;
            return false;
        }

        if (d->chip->family == Family::kDvm) {
            if (d->chip->is_6300()) {
                IwlWimaxCoexCmd coex{};
                if (!d->trans.send_cmd(kCmdCoexPrioTable, &coex, sizeof(coex)) ||
                    !send_crystal_calibration(d)) return false;
            }
            IwlCalibCfgCmd ccfg{};
            const uint32_t all = abi::cpu_to_le32(d->chip->is_6300() ? 0xFFFFFFFFu : kCalibInitCfgAll);
            ccfg.ucd_calib_cfg.once.is_enable = all;
            ccfg.ucd_calib_cfg.once.start = all;
            ccfg.ucd_calib_cfg.once.send_res = all;
            ccfg.ucd_calib_cfg.flags = abi::cpu_to_le32(kCalibCfgFlagSendCompleteNtfy);
            (void)d->trans.send_cmd(make_cmd_id(0, kCmdCalibCfg), &ccfg, sizeof(ccfg));
            (void)wait_rx_event(d, 2500u, [&]() { return d->calib_complete; });
        }
        d->collecting_calib = false;
        if (d->chip->is_6300() && (!d->calib_complete || !d->calib_count)) return false;

        // Reset NIC cleanly before launching runtime uCode
        const bool stopped = d->trans.apm_stop();
        if (d->chip->is_6300() && !stopped) return false;
        if (!d->trans.apm_init()) return false;
        // Reset clears the flow handler registers. Reuse the existing DMA allocations.
        if (d->chip->is_6300() && !d->trans.alloc_rings()) return false;
    }

    // Runtime uCode load (single-stage for 3945 or stage 2 for 4965/DVM)
    d->alive_seen = false;
    d->alive_valid = false;
    d->card_state_seen = false;

    if (!d->trans.start_fw(d->fw, FwImgKind::kRegular)) return false;

    if (!wait_rx_event(d, 1500u, [&]() { return d->alive_seen; }) || !d->alive_valid) {
        return false;
    }

    // Briefly drain initial CARD_STATE_NOTIFICATION if firmware sends one right after ALIVE
    (void)wait_rx_event(d, 30u, [&]() { return d->card_state_seen; });
    if ((r32(d->trans.mmio, kCsrGpCntrl) & kCsrGpHwRfKillSw) == 0u) {
        d->trans.rf_killed = true;
    }
    d->trans.fw_alive = true;

    if (d->trans.rf_killed) return true;

    // Post-ALIVE runtime initialization
    if (d->chip->family == Family::kDvm) {
        IwlWimaxCoexCmd coex{};
        (void)d->trans.send_cmd(make_cmd_id(0, kCmdCoexPrioTable), &coex, sizeof(coex));

        if (d->chip->is_6300() && !send_crystal_calibration(d)) return false;

        // Replay INIT calibration results to runtime uCode
        for (size_t i = 0; i < d->calib_count; ++i) {
            if (!d->calib[i].data.empty()) {
                (void)d->trans.send_cmd(make_cmd_id(0, kCmdPhyCalib),
                                        d->calib[i].data.data(),
                                        static_cast<uint32_t>(d->calib[i].data.size()));
            }
        }
    } else {
        IwlBtCmd bt{};
        (void)d->trans.send_cmd(make_cmd_id(0, kCmdBtConfig), &bt, sizeof(bt));
    }

    (void)send_power_table_cam(d);
    (void)send_led_state(d, true);
    const bool tuned = commit_rxon(d);
    if (d->chip->is_6300() && !tuned) return false;
    (void)send_sensitivity_init(d);
    if (d->chip->is_6300()) {
        d->trans.ack_irq();
        w32(d->trans.mmio, kCsrIntMask, kCsrIntBitFhRx | kCsrIntBitSwRx | kCsrIntBitRxPeriodic |
            kCsrIntBitSwErr | kCsrIntBitHwErr);
    }
    return true;
}

// =========================================================================
// WifiRadio Callbacks
// =========================================================================
bool iwl_set_freq(void* ctx, uint16_t freq_mhz) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d || !freq_to_channel(freq_mhz)) return false;
    if (freq_mhz >= 4800u && !d->chip->has_5ghz) return false;
    if (d->cur_freq_mhz == freq_mhz && d->rxon_active) return true;
    d->cur_freq_mhz = freq_mhz;
    if (!d->radio_on || d->trans.rf_killed || !d->trans.fw_alive) return true;
    return commit_rxon(d);
}

void iwl_set_bssid(void* ctx, const uint8_t bssid[6]) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d) return;
    const bool valid = bssid && is_valid_unicast_bssid(bssid);
    if (valid == d->has_bssid && (!valid || __builtin_memcmp(d->cur_bssid, bssid, 6) == 0)) {
        if (!valid && d->associated) {
            d->associated = false;
            if (d->radio_on && !d->trans.rf_killed && d->trans.fw_alive) {
                (void)commit_rxon(d);
            }
        }
        return;
    }
    d->aid = 0;
    d->ht = false;
    d->channel = {};
    d->last_tx_rate = 0;
    if (valid) {
        __builtin_memcpy(d->cur_bssid, bssid, 6);
        d->has_bssid = true;
        d->associated = false;
    } else {
        __builtin_memset(d->cur_bssid, 0, 6);
        d->has_bssid = false;
        d->associated = false;
    }
    if (d->radio_on && !d->trans.rf_killed && d->trans.fw_alive) {
        (void)commit_rxon(d);
    }
}

void iwl_set_filter(void* ctx, bool promisc_mgmt) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d) return;
    const bool want_assoc = !promisc_mgmt && d->has_bssid && (!d->chip->is_6300() || d->aid);
    if (d->promisc_mgmt == promisc_mgmt && d->associated == want_assoc) return;
    d->promisc_mgmt = promisc_mgmt;
    d->associated = want_assoc;
    if (d->radio_on && !d->trans.rf_killed && d->trans.fw_alive) {
        (void)commit_rxon(d);
    }
}

void limit_6300_channel(void* ctx, uint16_t freq, wifi::Channel& ch) {
    const auto* d = static_cast<LegacyDvmDev*>(ctx);
    if ((d->valid_rx_ant & d->valid_tx_ant & 3u) != 3u) ch.streams = 1;
    if (ch.width < 40 || !ch.secondary) {
        ch.width = 20;
        return;
    }
    // Band 6 and 7 EEPROM entries refer to the lower channel of each pair.
    constexpr uint8_t lower_channels[] = {1, 2, 3, 4, 5, 6, 7, 36, 44, 52, 60, 100, 108, 116, 124, 132, 149, 157};
    const int lower = freq_to_channel(freq) - (ch.secondary < 0 ? 4 : 0);
    ch.width = 20;
    for (unsigned i = 0; i < sizeof(lower_channels); ++i) {
        if (lower == lower_channels[i] && (d->trans.ht40_pairs & (1u << i))) ch.width = 40;
    }
}

bool set_6300_phy(void* ctx, wifi::Phy mode, const wifi::Channel& ch) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d->has_bssid || !d->aid) return false;
    d->ht = mode == wifi::Phy::Ht;
    d->channel = d->ht ? ch : wifi::Channel{};
    d->rate.reset(ch.streams == 2 ? 0xfff : 0xff);
    d->rate.index = ch.streams == 2 ? 11 : 7;
    d->associated = true;
    d->last_tx_rate = 0;
    return commit_rxon(d);
}

uint16_t tx_rate_6300(void* ctx) {
    const auto* d = static_cast<LegacyDvmDev*>(ctx);
    const uint32_t word = d->last_tx_rate;
    if (!(word & (1u << 8))) {
        if (word & kRateMcsCckMsk) return (word & 0xffu) / 10;
        for (unsigned i = 0; i < 8; ++i)
            if ((word & 0xffu) == ac8265::kPlcp[i]) return ac8265::kMbps[i];
        return 0;
    }
    const unsigned streams = ((word >> 3) & 3u) + 1u;
    const unsigned width = word & (1u << 11) ? 40 : 20;
    const unsigned mbps = streams == 2 && (word & 7u) >= 4
        ? ac8265::mbps((word & 7u) + 4, width)
        : ac8265::mbps(word & 7u, width) * streams;
    return word & kRateMcsShortGi ? (mbps * 10u + 4u) / 9u : mbps;
}

bool iwl_set_radio(void* ctx, bool on) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d) return false;
    if (d->radio_on == on) return true;
    d->radio_on = on;
    if (!on) {
        (void)dvm_reset_ba_txq(d, false);
        d->trans.txq[1].clear_all_tx_keys();
        if (d->trans.fw_alive && !d->trans.rf_killed) {
            (void)send_led_state(d, false);
        }
        d->rxon_active = false;
        d->ccmp_key = false;
        d->trans.apm_stop();
        d->trans.fw_alive = false;
        return true;
    }
    if (!d->trans.apm_init()) return false;
    return boot_firmware(d);
}

// Slot zero belongs to the AP. Unassociated RXON clears the station table.
bool set_6300_key(void* ctx, const uint8_t* tk) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    d->ccmp_key = false;
    if (!tk || !d->associated || !d->ap_sta_added || !d->trans.fw_alive) return false;
    IwlDvmAddStaCmd cmd{};
    cmd.mode = 1; // Modify existing station.
    __builtin_memcpy(cmd.sta.addr, d->cur_bssid, 6);
    cmd.sta.sta_id = kApStaId;
    cmd.sta.modify_mask = 1; // Modify key only.
    cmd.key.base.key_flags = abi::cpu_to_le16(2u | (1u << 3)); // CCMP, mapped
    __builtin_memcpy(cmd.key.base.key, tk, 16);
    uint8_t status = 0;
    uint32_t len = sizeof(status);
    const bool ok = d->trans.send_cmd(kCmdAddSta, &cmd, sizeof(cmd), &status, &len);
    for (volatile uint8_t& byte : cmd.key.base.key) byte = 0;
    d->ccmp_key = ok && len && status == 1;
    return d->ccmp_key;
}

wifi::RxCrypto rx_6300_crypto(void* ctx, const uint8_t* f, size_t) {
    auto& d = *static_cast<LegacyDvmDev*>(ctx);
    constexpr uint32_t kDecrypted = 1u << 11;
    if ((f[4] & 1) || !(f[1] & 0x40) || (f[0] & 12) != 8 || !(d.rx_status & kDecrypted))
        return wifi::RxCrypto::Software;
    if (!d.ccmp_key || !ccmp_verified(d.rx_status)) {
        ++d.ccmp_reject;
        return wifi::RxCrypto::Reject;
    }
    ++d.ccmp_rx;
    return wifi::RxCrypto::CcmpVerified;
}

bool iwl_tx_80211(void* ctx, const uint8_t* frame, size_t len, bool is_mgmt, const uint8_t* tk) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d || !d->radio_on || d->trans.rf_killed || !d->trans.fw_alive) return false;
    constexpr size_t kHtFrameLimit = wifi::kAmsduMax + 26u + 16u; // QoS MAC header and CCMP overhead
    if (!frame || len < 16u || len > (d->ht ? kHtFrameLimit : 2346u)) return false;

    const uint16_t fc = abi::rd_le16(frame);
    const bool is_data = (fc & wifi::kFcTypeMask) == wifi::kFcTypeData;
    const bool is_mcast = (frame[4] & 1u) != 0u;
    const bool is_24g = d->cur_freq_mhz < 4800u;
    const uint8_t sta_id = (is_mgmt || is_mcast || !d->has_bssid || !d->ap_sta_added)
                               ? d->bcast_sta_id
                               : kApStaId;
    const bool is_assoc_ucast_data =
        !is_mgmt && is_data && !is_mcast && d->associated && d->has_bssid && d->ap_sta_added;

    const bool qos = d->ht && is_data && (fc & wifi::kFcQosData) && len >= 26;
    // WifiSta owns QoS sequence numbers, including the BA starting sequence.
    uint32_t tx_flags = qos ? 0u : kTxCmdFlgSeqCtl;
    if (!is_mcast) tx_flags |= kTxCmdFlgAck;
    if ((fc & wifi::kFcMoreFrag) != 0u) tx_flags |= kTxCmdFlgMoreFrag;

    // 4965/DVM/3945 expect DWORD-aligned payload after 26/30-byte MAC headers with MH_PAD set.
    uint8_t pad_buf[kHtFrameLimit + 2u];
    const uint8_t* tx_frame = frame;
    uint32_t tx_frame_len = static_cast<uint32_t>(len);
    const size_t mac_hdr_len = wifi::ieee80211_hdr_len(fc);
    if ((mac_hdr_len & 3u) != 0u && mac_hdr_len < len && len + 2u <= sizeof(pad_buf)) {
        __builtin_memcpy(pad_buf, frame, mac_hdr_len);
        pad_buf[mac_hdr_len] = 0;
        pad_buf[mac_hdr_len + 1u] = 0;
        __builtin_memcpy(pad_buf + mac_hdr_len + 2u, frame + mac_hdr_len, len - mac_hdr_len);
        tx_frame = pad_buf;
        tx_frame_len = static_cast<uint32_t>(len + 2u);
        tx_flags |= kTxCmdFlgMhPad;
    }

    bool ok = false;
    if (d->chip->family == Family::kIwl3945) {
        Iwl3945TxCmdHdr tx{};
        tx.len = abi::cpu_to_le16(static_cast<uint16_t>(len));
        tx.next_frame_len = 0;
        tx.tx_flags = abi::cpu_to_le32(tx_flags);
        tx.rate = is_assoc_ucast_data ? kRate24mPlcp : (is_24g ? kRate1mPlcp : kRate6mPlcp);
        tx.sta_id = sta_id;
        tx.tid_tspec = 0;
        tx.sec_ctl = 0; // WifiSta handles WEP/TKIP/CCMP in software
        tx.life_time = abi::cpu_to_le32(0xFFFFFFFFu);
        tx.supp_rates[0] = 0xFFu;
        tx.supp_rates[1] = is_24g ? 0x0Fu : 0x00u;
        tx.rts_retry_limit = 7u;
        tx.data_retry_limit = is_mgmt ? 7u : 15u;
        tx.pm_frame_timeout = abi::cpu_to_le16(is_mgmt ? 3u : 0u);
        tx.driver_txop = 0;
        ok = d->trans.send_tx_frame(&tx, sizeof(tx), tx_frame, tx_frame_len);
    } else {
        if (is_assoc_ucast_data) {
            // Let firmware walk the AP station's multi-rate LQ fallback table.
            tx_flags |= kTxCmdFlgStaRate;
        }
        const uint8_t ant1 = first_antenna_bit(d->valid_tx_ant);
        uint32_t rnf = (static_cast<uint32_t>(ant1) << kRateMcsAntPos);
        if (is_24g) {
            rnf |= static_cast<uint32_t>(kRate1mPlcp) | kRateMcsCckMsk;
        } else {
            rnf |= static_cast<uint32_t>(kRate6mPlcp);
        }

        IwlAgnTxCmdHdr tx{};
        tx.len = abi::cpu_to_le16(static_cast<uint16_t>(len));
        tx.next_frame_len = 0;
        tx.tx_flags = abi::cpu_to_le32(tx_flags);
        tx.rate_n_flags = abi::cpu_to_le32(rnf);
        tx.sta_id = sta_id;
        tx.sec_ctl = 0; // WifiSta handles WEP/TKIP/CCMP in software
        tx.initial_rate_index = 0;
        tx.life_time = abi::cpu_to_le32(0xFFFFFFFFu);
        tx.dram_lsb_ptr = 0;
        tx.dram_msb_ptr = 0;
        tx.rts_retry_limit = 60u;
        tx.data_retry_limit = is_mgmt ? 7u : 15u;
        const bool aggregate = qos && is_assoc_ucast_data && d->ba && d->ba->tx;
        if (aggregate) {
            if (!d->agg_dirty && d->programmed_rate != d->rate.index)
                (void)send_link_quality(d, kApStaId, true);
            const auto& q = d->trans.txq[2];
            if (uint8_t(q.write_ptr - q.read_ptr) >= d->agg_limit ||
                uint8_t(abi::rd_le16(frame + 22) >> 4) != q.write_ptr) return false;
        }
        if (tk) {
            if (!d->ccmp_key || !is_assoc_ucast_data) return false;
            // DVM requires the aggregate CCMP flag on the scheduler queue.
            if (aggregate) tx.tx_flags |= abi::cpu_to_le32(kTxCmdFlgAggCcmp);
            tx.sec_ctl = kTxSecCcmp;
            __builtin_memcpy(tx.key, tk, sizeof(tx.key));
        }
        tx.tid_tspec = qos ? (frame[24] & 15u) : kTidNonQos;
        tx.pm_frame_timeout = abi::cpu_to_le16(is_mgmt ? 3u : 0u);
        tx.driver_txop = 0;
        ok = d->trans.send_tx_frame(&tx, sizeof(tx), tx_frame, tx_frame_len, aggregate ? 2 : 1);
        if (tk) {
            for (volatile uint8_t& byte : tx.key) byte = 0;
            if (ok) ++d->ccmp_tx;
        }
        if (aggregate && ok) d->agg_dirty = true;
    }

    if (ok) ++d->hw_tx_sub;
    return ok;
}

bool iwl_rx_has_pending(void* ctx) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    return d && d->trans.rx_has_pending();
}

bool iwl_rx_80211(void* ctx, const uint8_t** frame_out, uint32_t* len_out,
                  int16_t* rssi_dbm_out, uint32_t* token_out) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d) return false;

    RxPacket pkt{};
    while (d->trans.pop_rx(pkt)) {
        if (pkt.group_id != 0u || !pkt.payload) {
            d->trans.repost_rx(pkt.slot);
            continue;
        }

        // 3945ABG inline RX packet (N_3945_RX = 0x1B)
        if (d->chip->family == Family::kIwl3945 && pkt.cmd_id == kCmd3945Rx) {
            if (pkt.payload_len < sizeof(Iwl3945RxFrameStatsHdr)) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            Iwl3945RxFrameStatsHdr stats{};
            __builtin_memcpy(&stats, pkt.payload, sizeof(stats));
            if (stats.phy_count > 20u) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            const uint32_t hdr_off = sizeof(Iwl3945RxFrameStatsHdr) + stats.phy_count;
            const uint32_t frame_off = hdr_off + sizeof(Iwl3945RxFrameHdrHdr);
            if (frame_off > pkt.payload_len) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            Iwl3945RxFrameHdrHdr hdr{};
            __builtin_memcpy(&hdr, pkt.payload + hdr_off, sizeof(hdr));
            const uint32_t frame_len = abi::le16_to_cpu(hdr.len);
            if (frame_len < 10u || frame_off + frame_len + sizeof(Iwl3945RxFrameEnd) > pkt.payload_len) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            const uint32_t status = abi::rd_le32(pkt.payload + frame_off + frame_len);
            if (!(status & kRxResStatusNoCrc32Err) || !(status & kRxResStatusNoRxeOverflow)) {
                ++d->hw_rx_crc;
                d->trans.repost_rx(pkt.slot);
                continue;
            }

            ++d->hw_rx_ok;
            *frame_out = pkt.payload + frame_off;
            *len_out = frame_len;
            *rssi_dbm_out = clamp_rssi(static_cast<int32_t>(stats.rssi) - kIwl3945RssiOffset);
            *token_out = pkt.slot;
            return true;
        }

        // 4965 / DVM split RX: PHY notification (0xC0) followed by MPDU (0xC1)
        if (d->chip->family != Family::kIwl3945 && pkt.cmd_id == kCmdRxMpdu) {
            if (pkt.payload_len < sizeof(IwlRxMpduResStart) + 4u) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            const uint32_t frame_len = abi::rd_le16(pkt.payload);
            const uint32_t frame_off = sizeof(IwlRxMpduResStart);
            if (frame_len < 10u || frame_off + frame_len + 4u > pkt.payload_len) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            const uint32_t status = abi::rd_le32(pkt.payload + frame_off + frame_len);
            if (!(status & kRxResStatusNoCrc32Err) || !(status & kRxResStatusNoRxeOverflow)) {
                ++d->hw_rx_crc;
                d->trans.repost_rx(pkt.slot);
                continue;
            }

            int16_t rssi = -65;
            if (d->last_phy_valid) {
                rssi = (d->chip->family == Family::kIwl4965)
                           ? calc_rssi_4965(&d->last_phy_res)
                           : calc_rssi_dvm(&d->last_phy_res);
            }
            ++d->hw_rx_ok;
            d->rx_status = status;
            *frame_out = pkt.payload + frame_off;
            *len_out = frame_len;
            *rssi_dbm_out = rssi;
            *token_out = pkt.slot;
            return true;
        }

        // 4965 / DVM combined legacy RX (REPLY_RX / N_RX = 0xC3)
        if (d->chip->family != Family::kIwl3945 && pkt.cmd_id == kCmdRxLegacy) {
            if (pkt.payload_len < sizeof(IwlRxPhyRes) + 4u) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            IwlRxPhyRes phy{};
            __builtin_memcpy(&phy, pkt.payload, sizeof(phy));
            if (phy.cfg_phy_cnt > 20u) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            const uint32_t frame_off = sizeof(IwlRxPhyRes) + phy.cfg_phy_cnt;
            const uint32_t frame_len = abi::le16_to_cpu(phy.byte_count);
            if (frame_len < 10u || frame_off + frame_len + 4u > pkt.payload_len) {
                ++d->hw_rx_drop;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            const uint32_t status = abi::rd_le32(pkt.payload + frame_off + frame_len);
            if (!(status & kRxResStatusNoCrc32Err) || !(status & kRxResStatusNoRxeOverflow)) {
                ++d->hw_rx_crc;
                d->trans.repost_rx(pkt.slot);
                continue;
            }

            const int16_t rssi = (d->chip->family == Family::kIwl4965)
                                     ? calc_rssi_4965(&phy)
                                     : calc_rssi_dvm(&phy);
            ++d->hw_rx_ok;
            d->rx_status = status;
            *frame_out = pkt.payload + frame_off;
            *len_out = frame_len;
            *rssi_dbm_out = rssi;
            *token_out = pkt.slot;
            return true;
        }

        // All other packets (REPLY_RX_PHY_CMD, CARD_STATE, REPLY_TX, STATS, BEACON, ALIVE, etc.)
        handle_notif(d, pkt);
        d->trans.repost_rx(pkt.slot);
    }
    return false;
}

void iwl_rx_repost(void* ctx, uint32_t token) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (d) d->trans.repost_rx(token);
}

void iwl_ack_irq(void* ctx) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (d) d->trans.ack_irq();
}

void iwl_tx_poll(void* ctx) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (d) d->trans.tx_poll();
}

void iwl_diag(void* ctx, char* buf, size_t max_len) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d || !buf || max_len < 32u) return;

    size_t n = 0;
    auto app_s = [&](const char* s) {
        while (*s && n + 1u < max_len) buf[n++] = *s++;
    };
    auto app_u = [&](uint32_t v) {
        char tmp[12];
        size_t k = 0;
        do { tmp[k++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
        while (k && n + 1u < max_len) buf[n++] = tmp[--k];
    };
    auto app_x = [&](uint32_t v, int digs) {
        static constexpr char kHex[] = "0123456789abcdef";
        for (int i = digs - 1; i >= 0 && n + 1u < max_len; --i) {
            buf[n++] = kHex[(v >> (i * 4)) & 0xFu];
        }
    };

    const char* fam = (d->chip->family == Family::kIwl3945) ? "3945" :
                      (d->chip->family == Family::kIwl4965) ? "4965" : "dvm";
    app_s(fam);
    app_s(" fw="); app_u(d->trans.fw_alive ? 1u : 0u);
    app_s(" rf="); app_u(d->trans.rf_killed ? 0u : 1u);
    app_s(" rev="); app_x(d->trans.hw_rev, 4);
    app_s(" rx="); app_u(d->hw_rx_ok); app_s("/"); app_u(d->hw_rx_crc);
    app_s(" tx="); app_u(d->hw_tx_sub); app_s("/"); app_u(d->hw_tx_ok); app_s("/"); app_u(d->hw_tx_err);
    app_s(" cmd="); app_u(d->trans.cmd_ok); app_s("/"); app_u(d->trans.cmd_err);
    if (d->chip->is_6300()) {
        app_s(" ccmp_tx="); app_u(d->ccmp_tx);
        app_s(" ccmp_rx="); app_u(d->ccmp_rx);
        app_s(" reject="); app_u(d->ccmp_reject);
        app_s(" ba_tx="); app_u(d->ba_sent); app_s("/"); app_u(d->ba_acked);
        app_s(" q="); app_u(uint8_t(d->trans.txq[1].write_ptr - d->trans.txq[1].read_ptr));
        app_s("/"); app_u(uint8_t(d->trans.txq[2].write_ptr - d->trans.txq[2].read_ptr));
    }
    app_s(" err="); app_u(d->fw_err_cnt);
    buf[n] = '\0';
}

void iwl_stop(void* ctx) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d) return;
    if (d->trans.fw_alive && !d->trans.rf_killed) {
        (void)send_led_state(d, false);
    }
    d->rxon_active = false;
    d->trans.stop();
}

void iwl_destroy(void* ctx) {
    auto* d = static_cast<LegacyDvmDev*>(ctx);
    if (!d) return;
    d->trans.free_rings();
    d->~LegacyDvmDev();
    usr::free(d);
}

} // namespace

// =========================================================================
// Unified Probe Entry Point (3945ABG, 4965AGN, DVM 1000/2000/5000/6000)
// =========================================================================
NicDev* probe_legacy_dvm(abi::IoRing& ring, const abi::PciDevInfo& pinfo, const ChipInfo& chip) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio) return nullptr;

    usr::init_heap(&ring);
    auto* d = static_cast<LegacyDvmDev*>(usr::malloc(sizeof(LegacyDvmDev)));
    if (!d) return nullptr;
    new (d) LegacyDvmDev{};
    d->chip = &chip;

    if (chip.family == Family::kIwl3945) {
        d->bcast_sta_id = kIwl3945BroadcastId;
        d->valid_tx_ant = 0x03u;
        d->valid_rx_ant = 0x03u;
    } else if (chip.family == Family::kIwl4965) {
        d->bcast_sta_id = kIwl4965BroadcastId;
        d->valid_tx_ant = 0x03u; // ANT_AB
        d->valid_rx_ant = 0x07u; // ANT_ABC
    } else {
        d->bcast_sta_id = kDvmBroadcastId;
        d->valid_tx_ant = 0x03u;
        d->valid_rx_ant = 0x03u;
    }

    const uint32_t bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    usr::pci_dma_on(ring, bdf);
    (void)usr::pci_clear_no_snoop(ring, bdf);

    d->trans.ring = &ring;
    d->trans.chip = &chip;
    d->trans.mmio = mmio;
    d->trans.bdf = bdf;
    d->trans.irq = pinfo.irq;
    d->trans.on_notif = on_notif_cb;
    d->trans.on_notif_ctx = d;

    if (!d->trans.apm_init()) {
        usr::KlogLine(ring).s("iwl: ").s(chip.name).s(" apm_init failed");
        d->~LegacyDvmDev();
        usr::free(d);
        return nullptr;
    }

    if (!d->trans.read_eeprom_mac(d->mac) || !nic_mac_valid(d->mac)) {
        nic_set_fallback_mac(d->mac, static_cast<uint8_t>(chip.device_id & 0xFFu));
    }
    __builtin_memcpy(d->trans.mac, d->mac, 6);

    if (!load_iwl_firmware(ring, chip, d->fw, d->trans.hw_rev, d->trans.hw_rf_id)) {
        usr::KlogLine(ring).s("iwl: ").s(chip.name).s(" firmware load failed");
        d->trans.apm_stop();
        d->~LegacyDvmDev();
        usr::free(d);
        return nullptr;
    }

    // Extract antenna masks from TLV phy_cfg if present (DVM)
    if (chip.family == Family::kDvm && d->fw.phy_cfg != 0u) {
        const uint8_t tx_ant = static_cast<uint8_t>((d->fw.phy_cfg >> kFwPhyCfgTxChainPos) & 0x07u);
        const uint8_t rx_ant = static_cast<uint8_t>((d->fw.phy_cfg >> kFwPhyCfgRxChainPos) & 0x07u);
        if (tx_ant) d->valid_tx_ant = tx_ant;
        if (rx_ant) d->valid_rx_ant = rx_ant;
    }

    wifi::WifiRadio radio{};
    radio.name = (chip.family == Family::kIwl3945) ? "iwl3945" :
                 (chip.family == Family::kIwl4965) ? "iwl4965" : "iwldvm";
    __builtin_memcpy(radio.mac, d->mac, 6);
    radio.caps = wifi::kWifiCap2Ghz | (chip.has_5ghz ? wifi::kWifiCap5Ghz : 0u);
    if (chip.has_5ghz) {
        radio.freqs = kFreqsDual;
        radio.freq_count = sizeof(kFreqsDual) / sizeof(kFreqsDual[0]);
    } else {
        radio.freqs = kFreqs2Ghz;
        radio.freq_count = sizeof(kFreqs2Ghz) / sizeof(kFreqs2Ghz[0]);
    }
    // The 6300 locks TX on passive channels until it hears traffic.
    radio.passive_scan = chip.is_6300();
    if (chip.is_6300()) {
        dvm_setup_ba(d, radio);
        radio.max_phy = wifi::Phy::Ht;
        radio.ht_caps = (1u << 5) | (1u << 6); // Receive short GI at 20 and 40 MHz
        radio.prefer_5ghz = true;
        radio.limit_channel = limit_6300_channel;
        radio.set_aid = [](void* ctx, uint16_t aid) { static_cast<LegacyDvmDev*>(ctx)->aid = aid; };
        radio.set_phy = set_6300_phy;
        radio.tx_rate = tx_rate_6300;
        radio.set_rx_ccmp = set_6300_key;
        radio.rx_crypto = rx_6300_crypto;
        radio.tx_ccmp = [](void* ctx, const uint8_t* f, size_t len, const uint8_t* tk) {
            return iwl_tx_80211(ctx, f, len, false, tk);
        };
    }
    radio.irq = pinfo.irq;
    radio.ctx = d;
    radio.set_freq = iwl_set_freq;
    radio.set_bssid = iwl_set_bssid;
    radio.set_filter = iwl_set_filter;
    radio.set_radio = iwl_set_radio;
    radio.tx_80211 = [](void* ctx, const uint8_t* f, size_t len, bool mgmt) {
        return iwl_tx_80211(ctx, f, len, mgmt, nullptr);
    };
    radio.rx_has_pending = iwl_rx_has_pending;
    radio.rx_80211 = iwl_rx_80211;
    radio.rx_repost = iwl_rx_repost;
    radio.ack_irq = iwl_ack_irq;
    radio.tx_poll = chip.is_6300() ? nullptr : iwl_tx_poll;
    radio.diag = iwl_diag;
    radio.stop = iwl_stop;
    radio.destroy = iwl_destroy;

    NicDev* nic = wifi::wifi_create_nic(ring, radio);
    if (!nic) {
        d->trans.apm_stop();
        d->~LegacyDvmDev();
        usr::free(d);
        return nullptr;
    }
    d->nic = nic;
    d->trans.nic = nic;
    if (chip.is_6300() && nic->irq_id) nic->tx_poll = nullptr;

    if (!d->trans.alloc_rings()) {
        usr::KlogLine(ring).s("iwl: ").s(chip.name).s(" alloc_rings failed");
        d->trans.apm_stop();
        nic_free(nic);
        d->~LegacyDvmDev();
        usr::free(d);
        return nullptr;
    }

    if (!boot_firmware(d)) {
        usr::KlogLine(ring).s("iwl: ").s(chip.name).s(" fw boot failed (").s(d->fw.filename).s(")");
        d->trans.stop();
        d->trans.free_rings();
        nic_free(nic);
        d->~LegacyDvmDev();
        usr::free(d);
        return nullptr;
    }

    usr::KlogLine(ring).s("iwl: ").s(chip.name)
                       .s(" rev=0x").x(d->trans.hw_rev, 4)
                       .s(" fw=").s(d->fw.filename)
                       .s(" mac=").x(d->mac[0], 2).s(":").x(d->mac[1], 2).s(":").x(d->mac[2], 2)
                       .s(":").x(d->mac[3], 2).s(":").x(d->mac[4], 2).s(":").x(d->mac[5], 2)
                       .s(" ant=").u(d->valid_tx_ant).s("/").u(d->valid_rx_ant)
                       .s(" 5g=").u(chip.has_5ghz ? 1u : 0u)
                       .s(" rf=").u(d->trans.rf_killed ? 0u : 1u)
                       .s(" irq=").u(pinfo.irq);
    return nic;
}

} // namespace net::iwl
