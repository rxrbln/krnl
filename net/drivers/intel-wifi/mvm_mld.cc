// Unified Intel iwlwifi MVM (7000/8000/9000 Gen 1 + 22000/AX200 Gen 2 + AX210/AX211/AX411 Gen 3)
// and MLD (BE200/BE201/BE202 Wi-Fi 7 Gen 4) op-mode backend on top of IwlTrans.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-wifi/common.h"
#include "drivers/intel-wifi/rate_8265.h"

namespace net::iwl {
namespace {

// =========================================================================
// Firmware Command Groups & Opcodes (Linux 7.4 fw/api/commands.h, mac-cfg.h,
// datapath.h, nvm-reg.h, dvm/commands.h)
// =========================================================================
constexpr uint8_t kGrpLegacy      = 0x00u;
constexpr uint8_t kGrpSystem      = 0x02u;
constexpr uint8_t kGrpMacConf     = 0x03u;
constexpr uint8_t kGrpDataPath    = 0x05u;
constexpr uint8_t kGrpRegNvm      = 0x0Cu;

// LEGACY_GROUP (0x00) opcodes
constexpr uint8_t kCmdAlive              = 0x01u; // UCODE_ALIVE_NTFY
constexpr uint8_t kCmdReplyError         = 0x02u; // REPLY_ERROR
constexpr uint8_t kCmdInitComplete       = 0x04u; // INIT_COMPLETE_NOTIF
constexpr uint8_t kCmdPhyContext         = 0x08u; // PHY_CONTEXT_CMD
constexpr uint8_t kCmdAddSta             = 0x18u; // ADD_STA
constexpr uint8_t kCmdRemoveSta          = 0x19u; // REMOVE_STA
constexpr uint8_t kCmdTx                 = 0x1Cu; // TX_CMD
constexpr uint8_t kCmdScdQueueCfg        = 0x1Du; // SCD_QUEUE_CFG (Gen 1 & Gen 2 v2)
constexpr uint8_t kCmdMacContext         = 0x28u; // MAC_CONTEXT_CMD
constexpr uint8_t kCmdTimeEvent          = 0x29u; // TIME_EVENT_CMD
constexpr uint8_t kCmdTimeEventNotif     = 0x2Au; // TIME_EVENT_NOTIFICATION
constexpr uint8_t kCmdBindingContext     = 0x2Bu; // BINDING_CONTEXT_CMD
constexpr uint8_t kCmdTimeQuota          = 0x2Cu; // TIME_QUOTA_CMD
constexpr uint8_t kCmdLq                 = 0x4Eu; // LQ_CMD
constexpr uint8_t kCmdPhyConfig          = 0x6Au; // PHY_CONFIGURATION_CMD
constexpr uint8_t kCmdCalibResPhyDb      = 0x6Bu; // CALIB_RES_NOTIF_PHY_DB
constexpr uint8_t kCmdNvmAccess          = 0x88u; // NVM_ACCESS_CMD
constexpr uint8_t kCmdTxAntConfig        = 0x98u; // TX_ANT_CONFIGURATION_CMD
constexpr uint8_t kCmdStatisticsNotif    = 0x9Du; // STATISTICS_NOTIFICATION
constexpr uint8_t kCmdCardStateNotif     = 0xA1u; // CARD_STATE_NOTIFICATION
constexpr uint8_t kCmdMissedBeaconsNotif = 0xA2u; // MISSED_BEACONS_NOTIFICATION
constexpr uint8_t kCmdMfuartLoadNotif    = 0xB1u; // MFUART_LOAD_NOTIFICATION
constexpr uint8_t kCmdRxPhy              = 0xC0u; // REPLY_RX_PHY_CMD (7000/8000)
constexpr uint8_t kCmdRxMpdu             = 0xC1u; // REPLY_RX_MPDU_CMD
constexpr uint8_t kCmdBaNotif            = 0xC5u; // BA_NOTIF

// SYSTEM_GROUP (0x02) opcodes
constexpr uint8_t kSysInitExtendedCfg    = 0x03u; // INIT_EXTENDED_CFG_CMD

// MAC_CONF_GROUP (0x03) opcodes (MVM/MLD API)
constexpr uint8_t kMacCfgSessionProt      = 0x05u; // SESSION_PROTECTION_CMD
constexpr uint8_t kMacCfgMacConfig        = 0x08u; // MAC_CONFIG_CMD
constexpr uint8_t kMacCfgLinkConfig       = 0x09u; // LINK_CONFIG_CMD
constexpr uint8_t kMacCfgStaConfig        = 0x0Au; // STA_CONFIG_CMD
constexpr uint8_t kMacCfgStaRemove        = 0x0Cu; // STA_REMOVE_CMD
constexpr uint8_t kMacCfgSessionProtNotif = 0xFBu; // SESSION_PROTECTION_NOTIF

// DATA_PATH_GROUP (0x05) opcodes
constexpr uint8_t kDpDqaEnable           = 0x00u; // DQA_ENABLE_CMD
constexpr uint8_t kDpTlcMngConfig        = 0x0Fu; // TLC_MNG_CONFIG_CMD
constexpr uint8_t kDpScdQueueConfig      = 0x17u; // SCD_QUEUE_CONFIG_CMD

// REGULATORY_AND_NVM_GROUP (0x0C) opcodes
constexpr uint8_t kRegNvmAccessComplete  = 0x00u; // NVM_ACCESS_COMPLETE
constexpr uint8_t kRegNvmGetInfo         = 0x02u; // NVM_GET_INFO
constexpr uint8_t kRegPnvmInitComplete   = 0xFEu; // PNVM_INIT_COMPLETE_NTFY

// =========================================================================
// Firmware API Enum Constants (Linux 7.4 fw/api/*.h)
// =========================================================================
constexpr uint16_t kAliveStatusOk        = 0xCAFEu;
constexpr uint16_t kAliveFlgRfKill       = 1u << 0;

constexpr uint32_t kInitFlagNvm          = 1u << 1; // IWL_INIT_NVM
constexpr uint32_t kInitFlagPhy          = 1u << 2; // IWL_INIT_PHY

// Context actions & IDs (fw/api/context.h)
constexpr uint32_t kCtxtActionAdd        = 1u;
constexpr uint32_t kCtxtActionModify     = 2u;
constexpr uint32_t kCtxtActionRemove     = 3u;
constexpr uint32_t kCtxtInvalid          = 0xFFFFFFFFu;
constexpr uint32_t kCtxtIdInvalid        = 0xFFu;

// PHY bands in firmware wire format (fw/api/phy-ctxt.h)
constexpr uint8_t kPhyBand5              = 0u;
constexpr uint8_t kPhyBand24             = 1u;
constexpr uint8_t kPhyBand6              = 2u;


// PHY RX chain info bit positions (fw/api/phy-ctxt.h)
constexpr uint32_t kPhyRxChainValidPos   = 1u;
constexpr uint32_t kPhyRxChainCntPos     = 10u;
constexpr uint32_t kPhyRxChainMimoCntPos = 12u;

// MAC types & filter flags (fw/api/mac.h, fw/api/mac-cfg.h)
constexpr uint32_t kFwMacTypeBssSta      = 5u;

constexpr uint32_t kMacFilterInPromisc   = 1u << 0;
constexpr uint32_t kMacFilterInCtrlMgmt  = 1u << 1;
constexpr uint32_t kMacFilterAcceptGrp   = 1u << 2;
constexpr uint32_t kMacFilterDisDecrypt  = 1u << 3;
constexpr uint32_t kMacFilterDisGrpDecr  = 1u << 4;
constexpr uint32_t kMacFilterInBeacon    = 1u << 6;

constexpr uint32_t kMacCfgFilterPromisc  = 1u << 0;
constexpr uint32_t kMacCfgFilterCtrlMgmt = 1u << 1;
constexpr uint32_t kMacCfgFilterGrp      = 1u << 2;
constexpr uint32_t kMacCfgFilterBeacon   = 1u << 3;
constexpr uint32_t kMacCfgFilterBcastPrb = 1u << 4;

constexpr uint32_t kMacQosFlgUpdateEdca  = 1u << 0;

// MLD Link modify flags (fw/api/mac-cfg.h)
constexpr uint32_t kLinkModifyActive     = 1u << 0;
constexpr uint32_t kLinkModifyRatesInfo  = 1u << 1;
constexpr uint32_t kLinkModifyQosParams  = 1u << 3;

// Station IDs & types (fw/api/sta.h, fw/api/mac-cfg.h)
constexpr uint8_t  kStaIdAp              = 0u;
constexpr uint8_t  kStaIdBcast           = 1u;
constexpr uint8_t  kStaModeAdd           = 0u;
constexpr uint8_t  kStaModeModify        = 1u;
constexpr uint8_t  kStaModifyQueues      = 1u << 7;
constexpr uint8_t  kMvmStaTypeLink       = 0u; // IWL_STA_LINK
constexpr uint8_t  kMvmStaTypeGenPurpose = 1u; // IWL_STA_GENERAL_PURPOSE
constexpr uint32_t kMldStaTypePeer       = 0u; // STATION_TYPE_PEER
constexpr uint32_t kMldStaTypeBcastMgmt  = 1u; // STATION_TYPE_BCAST_MGMT

// TXQ / SCD configuration (fw/api/txq.h, fw/api/tx.h, fw/api/datapath.h)
constexpr uint8_t  kScdCfgEnableQueue    = 1u;
constexpr uint8_t  kMvmTxFifoBe          = 1u;
constexpr uint16_t kTxqCfgEnableQueue    = 1u << 0;
constexpr uint32_t kScdQueueOpAdd        = 0u;
constexpr uint32_t kScdQueueOpRemove     = 1u;
constexpr uint8_t  kTidNonQos            = 0u;
constexpr uint8_t  kAxMgmtTid            = 15u;
constexpr uint8_t  kTidMgmt              = 8u; // IWL_MAX_TID_COUNT

// Time Event & Session Protection constants (fw/api/time-event.h)
constexpr uint32_t kTeBssStaAggressiveAssoc = 0u;
constexpr uint8_t  kTeV2FragNone            = 0u;
constexpr uint16_t kTeV2NotifHostEventStart = 1u << 0;
constexpr uint16_t kTeV2NotifHostEventEnd   = 1u << 1;
constexpr uint16_t kTeV2StartImmediately    = 1u << 11;
constexpr uint32_t kSessionProtConfAssoc    = 0u;

// TX command flags & rates (fw/api/tx.h, fw/api/rs.h)
constexpr uint32_t kTxCmdFlgAck          = 1u << 3;
constexpr uint32_t kTxCmdFlgStaRate      = 1u << 4; // TX_CMD_FLG_STA_RATE
constexpr uint32_t kTxCmdLifeTimeInf     = 0xFFFFFFFFu;
constexpr uint16_t kTxCmdFlagsCmdRate    = 1u << 0; // IWL_TX_FLAGS_CMD_RATE
constexpr uint16_t kTxCmdFlagsEncDis     = 1u << 1; // IWL_TX_FLAGS_ENCRYPT_DIS
constexpr uint16_t kTxCmdFlagsHighPri    = 1u << 2; // IWL_TX_FLAGS_HIGH_PRI
constexpr uint32_t kTxOffldMhSizeShift   = 8u;

// Rate encoding v1 (Gen 1/2) & v2/v3 (Gen 3/4) (fw/api/rs.h)
constexpr uint32_t kRate1MPlcp           = 10u;
constexpr uint32_t kRate2MPlcp           = 20u;
constexpr uint32_t kRate5MPlcp           = 55u;
constexpr uint32_t kRate11MPlcp          = 110u;
constexpr uint32_t kRate6MPlcp           = 13u;
constexpr uint32_t kRate9MPlcp           = 15u;
constexpr uint32_t kRate12MPlcp          = 5u;
constexpr uint32_t kRate18MPlcp          = 7u;
constexpr uint32_t kRate24MPlcp          = 9u;
constexpr uint32_t kRate36MPlcp          = 11u;
constexpr uint32_t kRate48MPlcp          = 1u;
constexpr uint32_t kRate54MPlcp          = 3u;
constexpr uint32_t kRateMcsCckV1         = 1u << 9;
constexpr uint32_t kRateMcsAntA          = 1u << 14;
constexpr uint32_t kRateMcsAntB          = 2u << 14;
constexpr uint32_t kRateMcsModCckV2      = 0u << 8;
constexpr uint32_t kRateMcsModOfdmV2     = 1u << 8;
constexpr uint32_t kRate24MOfdmIdxV2     = 4u; // 0=6M,1=9M,2=12M,3=18M,4=24M,5=36M,6=48M,7=54M

// LQ & TLC rate scaling constants (fw/api/rs.h)
constexpr uint32_t kLqSsParamsValid      = 1u << 31;
constexpr uint8_t  kTlcChWidth20Mhz      = 0u;
constexpr uint8_t  kTlcModeNonHt         = 0u;
constexpr uint16_t kTlcNonHtRates2G      = 0x0FFFu; // CCK 1..11 + OFDM 6..54 Mbps
constexpr uint16_t kTlcNonHtRates5G      = 0x0FF0u; // OFDM 6..54 Mbps

// RX MPDU flags & status (fw/api/rx.h)
constexpr uint8_t  kRxMflg1MicCrcMask    = 0xF0u;
constexpr uint8_t  kRxMflg2Pad           = 0x20u;

// Card state flags (fw/api/alive.h)
constexpr uint32_t kCardStateHwDisabled  = 1u << 0;
constexpr uint32_t kCardStateSwDisabled  = 1u << 1;
constexpr uint32_t kCardStateCtKill      = 1u << 2;

// NVM access constants (fw/api/nvm-reg.h, iwl-nvm-parse.c)
constexpr uint8_t  kNvmReadOp            = 0u;
constexpr uint16_t kNvmSecHw             = 0u;
constexpr uint16_t kNvmSecMacOverride    = 11u;
constexpr uint16_t kNvmHwAddrByteOff     = 0x15u * 2u; // word 0x15

// =========================================================================
// Packed Little-Endian Firmware Command & Notification Structures
// Verified against Linux 7.4 drivers/net/wireless/intel/iwlwifi/fw/api/
// =========================================================================

struct [[gnu::packed]] InitExtendedCfgCmd {
    uint32_t init_flags;
};
static_assert(sizeof(InitExtendedCfgCmd) == 4);

struct [[gnu::packed]] NvmAccessCompleteCmd {
    uint32_t reserved;
};
static_assert(sizeof(NvmAccessCompleteCmd) == 4);

struct [[gnu::packed]] NvmAccessCmd {
    uint8_t  op_code;
    uint8_t  target;
    uint16_t type;
    uint16_t offset;
    uint16_t length;
};
static_assert(sizeof(NvmAccessCmd) == 8);

struct [[gnu::packed]] NvmAccessRespHdr {
    uint16_t offset;
    uint16_t length;
    uint16_t type;
    uint16_t status;
};
static_assert(sizeof(NvmAccessRespHdr) == 8);

struct [[gnu::packed]] NvmGetInfoCmd {
    uint32_t reserved;
};
static_assert(sizeof(NvmGetInfoCmd) == 4);

struct [[gnu::packed]] NvmGetInfoRspHdr {
    uint32_t general_flags;
    uint16_t nvm_version;
    uint8_t  board_type;
    uint8_t  n_hw_addrs;
    uint32_t mac_sku_flags;
    uint32_t tx_chains;
    uint32_t rx_chains;
};
static_assert(sizeof(NvmGetInfoRspHdr) == 20);

struct [[gnu::packed]] TxAntCfgCmd {
    uint32_t valid;
};
static_assert(sizeof(TxAntCfgCmd) == 4);

struct [[gnu::packed]] PhyCfgCmdV1 {
    uint32_t phy_cfg;
    uint32_t flow_trigger;
    uint32_t event_trigger;
};
static_assert(sizeof(PhyCfgCmdV1) == 12);

struct [[gnu::packed]] PhyCfgCmdV3 {
    uint32_t phy_cfg;
    uint32_t flow_trigger;
    uint32_t event_trigger;
    uint32_t filter_cfg_chains[4];
};
static_assert(sizeof(PhyCfgCmdV3) == 28);

struct [[gnu::packed]] DqaEnableCmd {
    uint32_t cmd_queue;
};
static_assert(sizeof(DqaEnableCmd) == 4);

// PHY_CONTEXT_CMD (0x08) v1 (Gen 1 / Gen 2 without 6 GHz)
struct [[gnu::packed]] PhyContextCmdV1 {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t apply_time;
    uint32_t tx_param_color;
    uint8_t  band;
    uint8_t  channel;
    uint8_t  width;
    uint8_t  ctrl_pos;
    uint32_t txchain_info;
    uint32_t rxchain_info;
    uint32_t acquisition_data;
    uint32_t dsp_cfg_flags;
};
static_assert(sizeof(PhyContextCmdV1) == 36);

// PHY_CONTEXT_CMD (0x08) v3/v4/v6 (Gen 2 6G / Gen 3 / Gen 4 MLD)
struct [[gnu::packed]] PhyContextCmdV3 {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t channel;
    uint8_t  band;
    uint8_t  width;
    uint8_t  ctrl_pos;
    uint8_t  ci_reserved;
    uint32_t lmac_id;
    uint32_t rxchain_info;
    uint32_t dsp_cfg_flags;
    uint8_t  secondary_ctrl_chnl_loc;
    uint8_t  reserved[3];
};
static_assert(sizeof(PhyContextCmdV3) == 32);

struct [[gnu::packed]] AcQos {
    uint16_t cw_min;
    uint16_t cw_max;
    uint8_t  aifsn;
    uint8_t  fifos_mask;
    uint16_t edca_txop;
};
static_assert(sizeof(AcQos) == 8);

struct [[gnu::packed]] MacDataSta {
    uint32_t is_assoc;
    uint32_t dtim_time;
    uint64_t dtim_tsf;
    uint32_t bi;
    uint32_t reserved1;
    uint32_t dtim_interval;
    uint32_t data_policy;
    uint32_t listen_interval;
    uint32_t assoc_id;
    uint32_t assoc_beacon_arrive_time;
};
static_assert(sizeof(MacDataSta) == 44);

// MAC_CONTEXT_CMD (0x28) (MVM): 100 + max union size (48 for p2p_sta) = 148 bytes
struct [[gnu::packed]] MacCtxCmd {
    uint32_t   id_and_color;
    uint32_t   action;
    uint32_t   mac_type;
    uint32_t   tsf_id;
    uint8_t    node_addr[6];
    uint16_t   reserved_for_node_addr;
    uint8_t    bssid_addr[6];
    uint16_t   reserved_for_bssid_addr;
    uint32_t   cck_rates;
    uint32_t   ofdm_rates;
    uint32_t   protection_flags;
    uint32_t   cck_short_preamble;
    uint32_t   short_slot;
    uint32_t   filter_flags;
    uint32_t   qos_flags;
    AcQos      ac[5]; // AC_NUM + 1
    MacDataSta sta;
    uint32_t   union_pad; // matches iwl_mac_data_p2p_sta size (48 bytes)
};
static_assert(sizeof(MacCtxCmd) == 148);

// BINDING_CONTEXT_CMD (0x2B) v1 (24B) & v2 (28B)
struct [[gnu::packed]] BindingCmdV1 {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t macs[3];
    uint32_t phy;
};
static_assert(sizeof(BindingCmdV1) == 24);

struct [[gnu::packed]] BindingCmdV2 {
    BindingCmdV1 v1;
    uint32_t     lmac_id;
};
static_assert(sizeof(BindingCmdV2) == 28);

// TIME_QUOTA_CMD (0x2C) v1 (48B)
struct [[gnu::packed]] TimeQuotaDataV1 {
    uint32_t id_and_color;
    uint32_t quota;
    uint32_t max_duration;
};
struct [[gnu::packed]] TimeQuotaCmdV1 {
    TimeQuotaDataV1 quotas[4];
};
static_assert(sizeof(TimeQuotaCmdV1) == 48);

// TIME_EVENT_CMD (0x29) & response / notification (fw/api/time-event.h)
struct [[gnu::packed]] TimeEventCmd {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t id;
    uint32_t apply_time;
    uint32_t max_delay;
    uint32_t depends_on;
    uint32_t interval;
    uint32_t duration;
    uint8_t  repeat;
    uint8_t  max_frags;
    uint16_t policy;
};
static_assert(sizeof(TimeEventCmd) == 36);

struct [[gnu::packed]] TimeEventResp {
    uint32_t status;
    uint32_t id;
    uint32_t unique_id;
    uint32_t id_and_color;
};
static_assert(sizeof(TimeEventResp) == 16);

struct [[gnu::packed]] TimeEventNotif {
    uint32_t timestamp;
    uint32_t session_id;
    uint32_t unique_id;
    uint32_t id_and_color;
    uint32_t action;
    uint32_t status;
};
static_assert(sizeof(TimeEventNotif) == 24);

// MAC_CONF_GROUP (0x03) SESSION_PROTECTION_CMD (0x05) & NOTIF (0xFB)
struct [[gnu::packed]] SessionProtCmd {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t conf_id;
    uint32_t duration_tu;
    uint32_t repetition_count;
    uint32_t interval;
};
static_assert(sizeof(SessionProtCmd) == 24);

struct [[gnu::packed]] SessionProtNotif {
    uint32_t mac_link_id;
    uint32_t status;
    uint32_t start;
    uint32_t conf_id;
};
static_assert(sizeof(SessionProtNotif) == 16);

// LQ_CMD (0x4E) (Gen 1) & DATA_PATH_GROUP (0x05) TLC_MNG_CONFIG_CMD (0x0F) (Gen 2/3/4)
struct [[gnu::packed]] LqCmd {
    uint8_t  sta_id;
    uint8_t  reduced_tpc;
    uint16_t control;
    uint8_t  flags;
    uint8_t  mimo_delim;
    uint8_t  single_stream_ant_msk;
    uint8_t  dual_stream_ant_msk;
    uint8_t  initial_rate_index[4];
    uint16_t agg_time_limit;
    uint8_t  agg_disable_start_th;
    uint8_t  agg_frame_cnt_limit;
    uint32_t reserved2;
    uint32_t rs_table[16];
    uint32_t ss_params;
};
static_assert(sizeof(LqCmd) == 88);

// Binary-compatible with iwl_tlc_config_cmd_v3 for NON_HT mode (all trailing fields zero)
struct [[gnu::packed]] TlcConfigCmdV4 {
    uint8_t  sta_id;
    uint8_t  reserved1[3];
    uint8_t  max_ch_width;
    uint8_t  mode;
    uint8_t  chains;
    uint8_t  sgi_ch_width_supp;
    uint16_t flags;
    uint16_t non_ht_rates;
    uint16_t ht_rates[2][3];
    uint16_t max_mpdu_len;
    uint16_t max_tx_op;
};
static_assert(sizeof(TlcConfigCmdV4) == 28);

struct [[gnu::packed]] TlcConfigCmdV6 {
    uint32_t sta_mask;
    uint32_t phy_id;
    uint8_t  max_ch_width;
    uint8_t  mode;
    uint8_t  chains;
    uint8_t  sgi_ch_width_supp;
    uint16_t flags;
    uint16_t non_ht_rates;
    uint32_t ht_rates[2][3];
    uint16_t max_mpdu_len;
    uint16_t max_tx_op;
};
static_assert(sizeof(TlcConfigCmdV6) == 44);

struct [[gnu::packed]] RemoveStaCmd {
    uint8_t sta_id;
    uint8_t reserved[3];
};
static_assert(sizeof(RemoveStaCmd) == 4);

struct [[gnu::packed]] MldRemoveStaCmd {
    uint32_t sta_id;
};
static_assert(sizeof(MldRemoveStaCmd) == 4);

// ADD_STA (0x18) v7 (44B) & v10 (48B)
struct [[gnu::packed]] AddStaCmdV7 {
    uint8_t  add_modify;
    uint8_t  awake_acs;
    uint16_t tid_disable_tx;
    uint32_t mac_id_n_color;
    uint8_t  addr[6];
    uint16_t reserved2;
    uint8_t  sta_id;
    uint8_t  modify_mask;
    uint16_t reserved3;
    uint32_t station_flags;
    uint32_t station_flags_msk;
    uint8_t  add_immediate_ba_tid;
    uint8_t  remove_immediate_ba_tid;
    uint16_t add_immediate_ba_ssn;
    uint16_t sleep_tx_count;
    uint16_t sleep_state_flags;
    uint16_t assoc_id;
    uint16_t beamform_flags;
    uint32_t tfd_queue_msk;
};
static_assert(sizeof(AddStaCmdV7) == 44);

struct [[gnu::packed]] AddStaCmdV10 {
    uint8_t  add_modify;
    uint8_t  awake_acs;
    uint16_t tid_disable_tx;
    uint32_t mac_id_n_color;
    uint8_t  addr[6];
    uint16_t reserved2;
    uint8_t  sta_id;
    uint8_t  modify_mask;
    uint16_t reserved3;
    uint32_t station_flags;
    uint32_t station_flags_msk;
    uint8_t  add_immediate_ba_tid;
    uint8_t  remove_immediate_ba_tid;
    uint16_t add_immediate_ba_ssn;
    uint16_t sleep_tx_count;
    uint8_t  sleep_state_flags;
    uint8_t  station_type;
    uint16_t assoc_id;
    uint16_t beamform_flags;
    uint32_t tfd_queue_msk;
    uint16_t rx_ba_window;
    uint8_t  sp_length;
    uint8_t  uapsd_acs;
};
static_assert(sizeof(AddStaCmdV10) == 48);

// SCD_QUEUE_CFG (0x1D) Gen 1 (12B) & Gen 2 v2 (24B)
struct [[gnu::packed]] ScdTxqCfgCmd {
    uint8_t  token;
    uint8_t  sta_id;
    uint8_t  tid;
    uint8_t  scd_queue;
    uint8_t  action;
    uint8_t  aggregate;
    uint8_t  tx_fifo;
    uint8_t  window;
    uint16_t ssn;
    uint16_t reserved;
};
static_assert(sizeof(ScdTxqCfgCmd) == 12);

struct [[gnu::packed]] TxQueueCfgCmd {
    uint8_t  sta_id;
    uint8_t  tid;
    uint16_t flags;
    uint32_t cb_size;
    uint64_t byte_cnt_addr;
    uint64_t tfdq_addr;
};
static_assert(sizeof(TxQueueCfgCmd) == 24);

// DATA_PATH_GROUP (0x05) SCD_QUEUE_CONFIG_CMD (0x17) ADD & REMOVE (both 36B union size)
struct [[gnu::packed]] ScdQueueCfgAddCmd {
    uint32_t operation;
    uint32_t sta_mask;
    uint8_t  tid;
    uint8_t  reserved[3];
    uint32_t flags;
    uint32_t cb_size;
    uint64_t bc_dram_addr;
    uint64_t tfdq_dram_addr;
};
static_assert(sizeof(ScdQueueCfgAddCmd) == 36);

struct [[gnu::packed]] ScdQueueCfgRemoveCmd {
    uint32_t operation;
    uint32_t sta_mask;
    uint32_t tid;
    uint8_t  pad[24];
};
static_assert(sizeof(ScdQueueCfgRemoveCmd) == 36);

struct [[gnu::packed]] TxQueueCfgRsp {
    uint16_t queue_number;
    uint16_t flags;
    uint16_t write_pointer;
    uint16_t reserved;
};
static_assert(sizeof(TxQueueCfgRsp) == 8);

// MLD MAC_CONF_GROUP (0x03) commands: MAC_CONFIG_CMD (0x08), LINK_CONFIG_CMD (0x09), STA_CONFIG_CMD (0x0A)
struct [[gnu::packed]] MacClientData {
    uint8_t  is_assoc;
    uint8_t  esr_transition_timeout;
    uint16_t medium_sync_delay;
    uint16_t assoc_id;
    uint16_t reserved1;
    uint16_t data_policy;
    uint16_t reserved2;
    uint32_t ctwin;
};
static_assert(sizeof(MacClientData) == 16);

struct [[gnu::packed]] MacConfigCmdV3 {
    uint32_t      id_and_color;
    uint32_t      action;
    uint32_t      mac_type;
    uint8_t       local_mld_addr[6];
    uint16_t      reserved_for_local_mld_addr;
    uint32_t      filter_flags;
    uint8_t       he_support;
    uint8_t       he_ap_support;
    uint8_t       eht_support;
    uint8_t       uhr_support;
    uint32_t      wifi_gen_reserved;
    uint32_t      nic_not_ack_enabled;
    MacClientData client;
};
static_assert(sizeof(MacConfigCmdV3) == 52);

struct [[gnu::packed]] MacConfigCmdV4 {
    MacConfigCmdV3 v3;
    uint32_t       nan_union_pad; // matches iwl_mac_nan_data (20B vs 16B client)
};
static_assert(sizeof(MacConfigCmdV4) == 56);

struct [[gnu::packed]] HeBackoffConf {
    uint16_t cwmin;
    uint16_t cwmax;
    uint16_t aifsn;
    uint16_t mu_time;
};
static_assert(sizeof(HeBackoffConf) == 8);

struct [[gnu::packed]] NpcaParams {
    uint16_t dis_subch_bmap;
    uint8_t  switch_delay;
    uint8_t  switch_back_delay;
    uint8_t  initial_qsrc;
    uint8_t  min_dur_threshold;
    uint8_t  flags;
    uint8_t  reserved;
};
static_assert(sizeof(NpcaParams) == 8);

struct [[gnu::packed]] LinkConfigCmd {
    uint32_t      action;
    uint32_t      link_id;
    uint32_t      mac_id;
    uint32_t      phy_id;
    uint8_t       local_link_addr[6];
    uint16_t      reserved_for_local_link_addr;
    uint32_t      modify_mask;
    uint32_t      active;
    uint8_t       block_tx;
    uint8_t       modify_bandwidth;
    uint8_t       reserved1[2];
    uint32_t      cck_rates;
    uint32_t      ofdm_rates;
    uint32_t      cck_short_preamble;
    uint32_t      short_slot;
    uint32_t      protection_flags;
    uint32_t      qos_flags;
    AcQos         ac[5];
    uint8_t       htc_trig_based_pkt_ext;
    uint8_t       rand_alloc_ecwmin;
    uint8_t       rand_alloc_ecwmax;
    uint8_t       ndp_fdbk_buff_th_exp;
    HeBackoffConf trig_based_txf[4];
    uint32_t      bi;
    uint32_t      dtim_interval;
    uint16_t      puncture_mask;
    uint16_t      frame_time_rts_th;
    uint32_t      flags;
    uint32_t      flags_mask;
    uint8_t       ref_bssid_addr[6];
    uint16_t      reserved_for_ref_bssid_addr;
    uint8_t       bssid_index;
    uint8_t       bss_color;
    uint8_t       spec_link_id;
    uint8_t       ul_mu_data_disable;
    uint8_t       ibss_bssid_addr[6];
    uint16_t      reserved_for_ibss_bssid_addr;
    NpcaParams    npca_params;
    AcQos         prio_edca_params;
    uint32_t      reserved3[4];
};
static_assert(sizeof(LinkConfigCmd) == 208);

struct [[gnu::packed]] StaConfigCmdV2 {
    uint32_t sta_id;
    uint32_t link_id;
    uint8_t  peer_mld_address[6];
    uint16_t reserved_for_peer_mld_address;
    uint8_t  peer_link_address[6];
    uint16_t reserved_for_peer_link_address;
    uint32_t station_type;
    uint32_t assoc_id;
    uint32_t beamform_flags;
    uint32_t mfp;
    uint32_t mimo;
    uint32_t mimo_protection;
    uint32_t ack_enabled;
    uint32_t trig_rnd_alloc;
    uint32_t tx_ampdu_spacing;
    uint32_t tx_ampdu_max_size;
    uint32_t sp_length;
    uint32_t uapsd_acs;
    uint8_t  pkt_ext[2][5][2];
    uint32_t htc_flags;
    uint8_t  use_ldpc_x2_cw;
    uint8_t  use_icf;
    uint8_t  dps_pad_time;
    uint8_t  dps_trans_delay;
    uint8_t  mic_prep_pad_delay;
    uint8_t  mic_compute_pad_delay;
    uint8_t  reserved[2];
};
static_assert(sizeof(StaConfigCmdV2) == 104);

struct [[gnu::packed]] StaConfigCmdV3 {
    uint32_t sta_id;
    uint32_t link_mask;
    uint8_t  peer_mld_address[6];
    uint16_t reserved_for_peer_mld_address;
    uint8_t  peer_link_address[6];
    uint16_t reserved_for_peer_link_address;
    uint32_t station_type;
    uint32_t assoc_id;
    uint32_t beamform_flags;
    uint32_t mfp;
    uint32_t mimo;
    uint32_t mimo_protection;
    uint32_t ack_enabled;
    uint8_t  cip_defer;
    uint8_t  epp_robust;
    uint16_t reserved1;
    uint32_t tx_ampdu_spacing;
    uint32_t tx_ampdu_max_size;
    uint32_t sp_length;
    uint32_t uapsd_acs;
    uint8_t  pkt_ext[2][5][2];
    uint32_t htc_flags;
    uint8_t  use_ldpc_x2_cw;
    uint8_t  use_icf;
    uint8_t  dps_pad_time;
    uint8_t  dps_trans_delay;
    uint8_t  dps_enabled;
    uint8_t  mic_prep_pad_delay;
    uint8_t  mic_compute_pad_delay;
    uint8_t  nmi_sta_id;
    uint8_t  ndi_local_addr[6];
    uint8_t  reserved[2];
};
static_assert(sizeof(StaConfigCmdV3) == 112);

// TX_CMD (0x1C) headers (Gen 1 v6, Gen 2 v9, Gen 3/4 v10+)
struct [[gnu::packed]] TxCmdV6Params {
    uint16_t len;
    uint16_t offload_assist;
    uint32_t tx_flags;
    uint8_t  try_cnt;
    uint8_t  btkill_cnt;
    uint16_t scratch_reserved;
    uint32_t rate_n_flags;
    uint8_t  sta_id;
    uint8_t  sec_ctl;
    uint8_t  initial_rate_index;
    uint8_t  reserved2;
    uint8_t  key[16];
    uint32_t reserved3;
    uint32_t life_time;
    uint32_t dram_lsb_ptr;
    uint8_t  dram_msb_ptr;
    uint8_t  rts_retry_limit;
    uint8_t  data_retry_limit;
    uint8_t  tid_tspec;
    uint16_t pm_frame_timeout;
    uint16_t reserved4;
};
static_assert(sizeof(TxCmdV6Params) == 56);

struct [[gnu::packed]] DramSecInfo {
    uint32_t pn_low;
    uint16_t pn_high;
    uint16_t aux_info;
};
static_assert(sizeof(DramSecInfo) == 8);

struct [[gnu::packed]] TxCmdGen2 {
    uint16_t    len;
    uint16_t    offload_assist;
    uint32_t    flags;
    DramSecInfo dram_info;
    uint32_t    rate_n_flags;
};
static_assert(sizeof(TxCmdGen2) == 20);

struct [[gnu::packed]] TxCmdGen3 {
    uint16_t    len;
    uint16_t    flags;
    uint32_t    offload_assist;
    DramSecInfo dram_info;
    uint32_t    rate_n_flags;
    uint32_t    driver_timestamp;
    uint8_t     reserved[4];
};
static_assert(sizeof(TxCmdGen3) == 28);

// RX PHY & MPDU descriptors (fw/api/rx.h)
struct [[gnu::packed]] RxPhyInfo {
    uint8_t  non_cfg_phy_cnt;
    uint8_t  cfg_phy_cnt;
    uint8_t  stat_id;
    uint8_t  reserved1;
    uint32_t system_timestamp;
    uint64_t timestamp;
    uint32_t beacon_time_stamp;
    uint16_t phy_flags;
    uint16_t channel;
    uint32_t non_cfg_phy[8];
    uint32_t rate_n_flags;
    uint32_t byte_count;
    uint8_t  mac_active_msk;
    uint8_t  mac_context_info;
    uint16_t frame_time;
};
static_assert(sizeof(RxPhyInfo) == 68);

struct [[gnu::packed]] RxMpduResStart {
    uint16_t byte_count;
    uint16_t assist;
};
static_assert(sizeof(RxMpduResStart) == 4);

struct [[gnu::packed]] RxMpduDescCommon {
    uint16_t mpdu_len;
    uint8_t  mac_flags1;
    uint8_t  mac_flags2;
    uint8_t  amsdu_info;
    uint16_t phy_info;
    uint8_t  mac_phy_band;
    uint32_t l3l4_or_phy4;
    uint32_t status;
    uint32_t reorder_data;
};
static_assert(sizeof(RxMpduDescCommon) == 20);

struct [[gnu::packed]] RxMpduDescV1 {
    RxMpduDescCommon common;
    uint32_t         dw7;
    uint32_t         dw8;
    uint32_t         rate_n_flags;
    uint8_t          energy_a;
    uint8_t          energy_b;
    uint8_t          channel;
    uint8_t          mac_context;
    uint32_t         gp2_on_air_rise;
    uint64_t         tsf_or_phy01;
};
static_assert(sizeof(RxMpduDescV1) == 48);

struct [[gnu::packed]] RxMpduDescV3 {
    RxMpduDescCommon common;
    uint32_t         dw7;
    uint32_t         dw8;
    uint32_t         partial_hash;
    uint16_t         raw_xsum;
    uint8_t          reserved_xsum;
    uint8_t          mac_context;
    uint32_t         rate_n_flags;
    uint8_t          energy_a;
    uint8_t          energy_b;
    uint8_t          channel;
    uint8_t          ru;
    uint32_t         gp2_on_air_rise;
    uint64_t         tsf_or_phy01;
    uint32_t         phy_data5;
    uint32_t         reserved;
};
static_assert(sizeof(RxMpduDescV3) == 64);

// =========================================================================
// MVM/MLD Device Context
// =========================================================================
constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct Gen1RateState {
    wifi::BlockAck ba{};
    wifi::BlockAck::Extension rx_storage{};
    ac8265::RateControl rate{};
    wifi::Phy phy = wifi::Phy::Legacy;
    uint8_t base_rate = 0, programmed = 0xff, limit = 0;
    uint8_t sent[2][kTxRingCount]{};
    bool dirty = false;

    wifi::Channel channel{};
    uint8_t single_ant = 1;
    static constexpr unsigned tx_window = 48; // Leave headroom in the 64-entry software ring.
    static_assert(tx_window < kTxRingCount - 4);
    uint32_t fw_tx = 0, fw_rx = 0, pending_rx = 0, rx80 = 0;

    uint32_t word(unsigned index) const {
        return ac8265::rate_word(phy == wifi::Phy::Vht, index, channel.width, single_ant);
    }

    // A BA bitmap describes retransmissions, not descriptor ownership. The
    // scheduler SSN is the first entry still owned by firmware.
    unsigned reclaim(IwlTrans::TxQueue& q, uint8_t next, bool ack, unsigned retries) {
        const uint8_t count = next - q.read_ptr;
        if (!count || count > uint8_t(q.write_ptr - q.read_ptr)) return 0;
        // A TX response or Block Ack supplies one result for the batch.
        // Repeating its loss count for each reclaimed descriptor makes a
        // single partial BA trigger multiple rate changes.
        rate.complete(sent[1][q.read_ptr % kTxRingCount], ack, retries);
        while (q.read_ptr != next) {
            q.clear_tx_key(q.read_ptr);
            q.read_ptr = (q.read_ptr + 1) & 255u;
        }
        return count;
    }
};

struct MvmMldDev {
    Gen1RateState* ac = nullptr;
    ~MvmMldDev() { if (ac) { ac->~Gen1RateState(); usr::free(ac); } }
    IwlTrans        trans{};
    struct AxBlockAck : wifi::BlockAck {
        Extension storage{};
        AxBlockAck() { extra = &storage; }
    };
    struct AxState {
        AxBlockAck* ba = nullptr;
        wifi::Phy phy = wifi::Phy::Legacy;
        wifi::Channel channel{};
        ac8265::RateControl rate{};
        uint8_t sent[kTxRingCount]{};
        uint32_t last_rate = 0;
        ~AxState() { if (ba) usr::free(ba); }
    } ax;
    const ChipInfo* chip = nullptr;
    uint16_t        nvm_freqs[sizeof(kFreqsDual) / sizeof(kFreqsDual[0])]{};
    uint16_t        nvm_flags[sizeof(kFreqsDual) / sizeof(kFreqsDual[0])]{};
    size_t          nvm_freq_count = 0;
    uint8_t         mac[6]{};
    uint8_t         cur_bssid[6]{};
    uint16_t        cur_freq_mhz = 2412u;
    uint8_t         valid_tx_ant = 0x03u;
    uint8_t         valid_rx_ant = 0x03u;
    uint32_t        fw_ucode_ver = 0;
    uint32_t        fw_api_ver = 0;
    uint32_t        fw_phy_cfg = 0;
    bool            is_mld = false;
    bool            promisc_mgmt = true;
    bool            radio_on = true;
    bool            associated = false;
    uint16_t        aid = 0;
    uint32_t        rx_gp2 = 0;
    MacDataSta      timing{};
    bool            phy_added = false;
    bool            mac_added = false;
    bool            link_added = false;
    bool            link_active = false;
    bool            binding_added = false;
    bool            bcast_sta_added = false;
    bool            ap_sta_added = false;
    uint8_t         sta_key_size = 0; // Zero keeps pairwise crypto in software.
    bool            ccmp_key = false;
    uint32_t        rx_status = 0;
    unsigned        hw_tx = 0, hw_rx = 0, rejected = 0, software = 0;
    bool            ap_txq_ready = false;
    bool            rate_scale_ready = false;
    bool            use_scd_cfg_v3 = false;
    bool            dynamic_quota = false;
    uint8_t         phy_context_ver = 0;
    bool            te_active = false;
    uint32_t        te_uid = 0;
    bool            session_prot_active = false;
    uint8_t         lq_color = 0;
    bool            mld_mac_v4 = false;
    bool            mld_sta_v3 = true;

    // INIT PHY database notifications replayed in type order at runtime.
    usr::Vec<uint8_t> phy_db;
    bool phy_db_error = false;
    bool collect_phy_db = false;

    // Boot / async notification state
    volatile bool   got_alive = false;
    volatile bool   alive_ok = false;
    volatile bool   got_init_complete = false;
    volatile bool   got_pnvm_complete = false;
    bool            seen_rx_phy = false;
    int16_t         last_phy_rssi = -65;

    // RX / TX diagnostics
    uint32_t        rx_ok = 0;
    uint32_t        rx_err = 0;
    uint32_t        rx_control = 0;
    uint32_t        tx_sub = 0;
    uint32_t        tx_done = 0;
    uint32_t        notif_cnt = 0;

    // Scratch buffer used when removing 2-byte post-header alignment padding
    uint8_t         rx_unpad_buf[kRxBufSize]{};
};

// =========================================================================
// Helpers: Band, Antenna, RSSI, Default EDCA
// =========================================================================
inline uint8_t freq_to_fw_band(uint16_t freq_mhz) {
    if (freq_mhz >= 5925u) return kPhyBand6;
    if (freq_mhz >= 4800u) return kPhyBand5;
    return kPhyBand24;
}

inline uint8_t popcount8(uint8_t v) {
    uint8_t c = 0;
    while (v) {
        c = static_cast<uint8_t>(c + (v & 1u));
        v >>= 1;
    }
    return c;
}

inline int16_t decode_rssi_dbm(uint8_t energy_a, uint8_t energy_b) {
    const int16_t ea = energy_a ? static_cast<int16_t>(-static_cast<int16_t>(energy_a)) : -128;
    const int16_t eb = energy_b ? static_cast<int16_t>(-static_cast<int16_t>(energy_b)) : -128;
    int16_t rssi = (ea > eb) ? ea : eb;
    if (rssi < -100 || rssi > -10) rssi = -65;
    return rssi;
}

inline uint32_t make_tx_rate_n_flags(const ChipInfo& chip, uint16_t freq_mhz,
                                     uint8_t tx_ant, bool fast_data = false) {
    const bool is_2g = (freq_mhz < 4800u);
    const uint32_t ant = (tx_ant & 1u) ? kRateMcsAntA : ((tx_ant & 2u) ? kRateMcsAntB : kRateMcsAntA);
    if (chip.trans >= TransGen::kGen3 || chip.is_ax200()) {
        // Rate format v2/v3 (AX210 / BE200):
        //   CCK idx 0 = 1 Mbps, Legacy OFDM idx 0 = 6 Mbps, idx 4 = 24 Mbps
        if (fast_data) return kRateMcsModOfdmV2 | kRate24MOfdmIdxV2 | ant;
        return (is_2g ? kRateMcsModCckV2 : kRateMcsModOfdmV2) | ant;
    }
    // Rate format v1 (7000/8000/9000 / AX200): PLCP code in bits 7:0
    if (fast_data) return kRate24MPlcp | ant;
    if (is_2g) return kRate1MPlcp | kRateMcsCckV1 | ant;
    return kRate6MPlcp | ant;
}

void fill_default_edca(AcQos ac[5], bool is_mld, TransGen trans) {
    // Standard 802.11 EDCA parameters (AC_BK=0, AC_BE=1, AC_VI=2, AC_VO=3)
    const uint16_t cw_min[4] = {15u, 15u, 7u, 3u};
    const uint16_t cw_max[4] = {1023u, 1023u, 15u, 7u};
    const uint8_t  aifsn[4]  = {7u, 3u, 2u, 2u};
    const uint16_t txop[4]   = {0u, 0u, 3008u, 1504u};
    // FIFO mapping per generation (fw/api/txq.h)
    const uint8_t fifo_gen1[4] = {0u, 1u, 2u, 3u};
    const uint8_t fifo_gen2[4] = {1u, 2u, 3u, 4u};
    const uint8_t fifo_bz[4]   = {0u, 1u, 2u, 3u};
    const uint8_t* fifos = is_mld ? fifo_bz : (trans >= TransGen::kGen2 ? fifo_gen2 : fifo_gen1);

    for (int i = 0; i < 4; ++i) {
        ac[i].cw_min     = abi::cpu_to_le16(cw_min[i]);
        ac[i].cw_max     = abi::cpu_to_le16(cw_max[i]);
        ac[i].aifsn      = aifsn[i];
        ac[i].fifos_mask = static_cast<uint8_t>(1u << fifos[i]);
        ac[i].edca_txop  = abi::cpu_to_le16(txop[i]);
    }
    ac[4] = {};
}

// =========================================================================
// Async Firmware Notification Handler
// =========================================================================
void handle_notif(MvmMldDev* d, const RxPacket& pkt) {
    // A later synchronous command can also deliver the outstanding LQ reply.
    if (pkt.group_id == kGrpLegacy && pkt.cmd_id == kCmdLq && d->chip->uses_split_init()) {
        auto& q = d->trans.txq[0];
        if (q.read_ptr != q.write_ptr && pkt.seq == ((q.hw_qid << 8) | q.read_ptr)) {
            q.read_ptr = (q.read_ptr + 1) & 255u;
            ++d->trans.cmd_ok;
        }
        return;
    }
    ++d->notif_cnt;

    if (pkt.group_id == kGrpLegacy) {
        switch (pkt.cmd_id) {
        case kCmdAlive: {
            if (pkt.payload && pkt.payload_len >= 4u) {
                const uint16_t status = abi::rd_le16(pkt.payload);
                const uint16_t flags  = abi::rd_le16(pkt.payload + 2u);
                d->alive_ok = (status == kAliveStatusOk);
                if (flags & kAliveFlgRfKill) d->trans.rf_killed = true;
            } else {
                d->alive_ok = !d->chip->uses_split_init();
            }
            d->got_alive = true;
            d->trans.fw_alive = d->alive_ok;
            break;
        }
        case kCmdCalibResPhyDb: {
            if (!d->collect_phy_db) break;
            const size_t pos = d->phy_db.size();
            const size_t n = pkt.payload_len >= 4 ? 4u + abi::rd_le16(pkt.payload + 2) : 0;
            if (!n || n > pkt.payload_len || n >= k8265BufferSize - 4u || pos + n > 128 * 1024 ||
                !d->phy_db.resize(pos + n)) {
                d->phy_db_error = true;
                break;
            }
            __builtin_memcpy(d->phy_db.data() + pos, pkt.payload, n);
            break;
        }
        case kCmdInitComplete:
            d->got_init_complete = true;
            break;
        case kCmdTx: {
            const uint16_t ax_qid = (pkt.payload && pkt.payload_len >= 40u)
                ? abi::rd_le16(pkt.payload + 36u)
                : static_cast<uint16_t>((pkt.seq >> 8) & 0x1Fu);
            if (d->chip->is_ax200() && pkt.payload_len >= 44 && d->ax.phy != wifi::Phy::Legacy &&
                ax_qid == d->trans.txq[2].hw_qid) {
                const uint8_t status = pkt.payload[pkt.payload_len - 8];
                if (d->rate_scale_ready) d->ax.last_rate = abi::rd_le32(pkt.payload + 4);
                else d->ax.rate.complete(d->ax.sent[pkt.seq % kTxRingCount], status == 1 || status == 2, pkt.payload[3]);
            }
            if (d->ac && pkt.payload_len >= 44) {
                auto& ac = *d->ac;
                const uint32_t rate = abi::rd_le32(pkt.payload + 4);
                if (rate & ((1u << 26) | (1u << 8))) ac.fw_tx = rate;
                const unsigned qid = (pkt.seq >> 8) & 31u;
                const auto* end = pkt.payload + pkt.payload_len;
                const bool ack = end[-8] == 1 || end[-8] == 2;
                if (d->trans.txq[2].tfd_va && qid == d->trans.txq[2].hw_qid) {
                    if (pkt.payload[0] > 1) ++ac.ba.tx_batches;
                    else d->tx_done += ac.reclaim(d->trans.txq[2], end[-4], ack, pkt.payload[3]);
                    break;
                }
                auto& q = d->trans.txq[1];
                if (qid != q.hw_qid) break;
                if (uint8_t(pkt.seq - q.read_ptr) < uint8_t(q.write_ptr - q.read_ptr))
                    ac.rate.complete(ac.sent[0][pkt.seq % kTxRingCount], ack, pkt.payload[3]);
            }
            uint32_t txq_idx = 1u;
            if (d->chip && d->chip->trans >= TransGen::kGen2 && d->ap_txq_ready) {
                // Gen 2/3/4 iwl_tx_resp carries tx_queue (le16) at payload offset 36
                if (pkt.payload && pkt.payload_len >= 40u) {
                    if (ax_qid == d->trans.txq[2].hw_qid) {
                        txq_idx = 2u;
                    } else if (ax_qid != d->trans.txq[1].hw_qid &&
                               ((pkt.seq >> 8) & 0x1Fu) == d->trans.txq[2].hw_qid) {
                        txq_idx = 2u;
                    }
                } else if (((pkt.seq >> 8) & 0x1Fu) == d->trans.txq[2].hw_qid) {
                    txq_idx = 2u;
                }
            }
            // AX200 aggregated A-MPDUs stay owned by firmware until BA_NOTIF reports the next TFD.
            if (d->chip && d->chip->is_ax200() && d->ax.ba && txq_idx == 2u &&
                pkt.payload && pkt.payload_len >= 1u && pkt.payload[0] > 1u) {
                break;
            }
            ++d->tx_done;
            d->trans.reclaim_tx(txq_idx, pkt.seq);
            break;
        }
        case kCmdBaNotif:
            if (d->ax.ba && d->chip->is_ax200()) {
                // API 77 compressed BA v5 reports the next TFD to reclaim per queue.
                const auto* p = pkt.payload;
                if (!p || pkt.payload_len < 32 || p[4] != kStaIdAp) break;
                const unsigned count = abi::rd_le16(p + 28);
                if (count > (pkt.payload_len - 32u) / 8u) break;
                auto& q = d->trans.txq[2];
                for (unsigned i = 0; i < count; ++i) {
                    const auto* t = p + 32 + 8 * i;
                    if (abi::rd_le16(t) != q.hw_qid || t[5]) continue;
                    const unsigned end = abi::rd_le16(t + 2);
                    if (end >= 256) continue;
                    const uint8_t used = end - q.read_ptr;
                    if (!used || used > uint8_t(q.write_ptr - q.read_ptr)) continue;
                    d->trans.reclaim_tx(2, uint8_t(end - 1u));
                    d->ax.last_rate = abi::rd_le32(p + 24);
                    d->tx_done += used;
                    ++d->ax.ba->notifications;
                    if (used > 1) ++d->ax.ba->tx_batches;
                }
                break;
            }
            if (d->ac && pkt.payload_len >= 26 && pkt.payload[8] == kStaIdAp && !pkt.payload[9] &&
                d->trans.txq[2].tfd_va && abi::rd_le16(pkt.payload + 20) == d->trans.txq[2].hw_qid) {
                ++d->ac->ba.notifications;
                unsigned sent = pkt.payload[24], acked = pkt.payload[25];
                d->tx_done += d->ac->reclaim(d->trans.txq[2], pkt.payload[22], acked != 0,
                                             sent > acked ? sent - acked : 0);
            } else if (!d->ac) ++d->tx_done;
            break;
        case kCmdTimeEventNotif:
            if (pkt.payload && pkt.payload_len >= sizeof(TimeEventNotif)) {
                const uint32_t uid    = abi::rd_le32(pkt.payload + 8u);
                const uint32_t action = abi::rd_le32(pkt.payload + 16u);
                const uint32_t status = abi::rd_le32(pkt.payload + 20u);
                if (d->te_active && uid == d->te_uid &&
                    ((action & kTeV2NotifHostEventEnd) != 0u || status == 0u)) {
                    d->te_active = false;
                }
            }
            break;
        case kCmdCardStateNotif:
            if (pkt.payload && pkt.payload_len >= 4u) {
                const uint32_t st = abi::rd_le32(pkt.payload);
                d->trans.rf_killed = (st & (kCardStateHwDisabled | kCardStateSwDisabled | kCardStateCtKill)) != 0u;
            }
            break;
        case kCmdRxPhy:
            if (pkt.payload && pkt.payload_len >= sizeof(RxPhyInfo)) {
                const uint32_t rate = abi::rd_le32(pkt.payload + offsetof(RxPhyInfo, rate_n_flags));
                if (d->ac) {
                    d->ac->pending_rx = rate;
                    d->rx_gp2 = abi::rd_le32(pkt.payload + offsetof(RxPhyInfo, system_timestamp));
                }
                const uint32_t energy = abi::rd_le32(pkt.payload + offsetof(RxPhyInfo, non_cfg_phy) + 4u);
                d->last_phy_rssi = decode_rssi_dbm(static_cast<uint8_t>(energy & 0xFFu),
                                                   static_cast<uint8_t>((energy >> 8) & 0xFFu));
                d->seen_rx_phy = true;
            }
            break;
        case kCmdReplyError:
        case kCmdStatisticsNotif:
        case kCmdMissedBeaconsNotif:
        case kCmdMfuartLoadNotif:
        default:
            break;
        }
        return;
    }

    if (pkt.group_id == kGrpMacConf && pkt.cmd_id == kMacCfgSessionProtNotif) {
        if (pkt.payload && pkt.payload_len >= sizeof(SessionProtNotif)) {
            const uint32_t status = abi::rd_le32(pkt.payload + 4u);
            const uint32_t start  = abi::rd_le32(pkt.payload + 8u);
            if (status == 0u || start == 0u) {
                d->session_prot_active = false;
            }
        }
        return;
    }

    if (pkt.group_id == kGrpRegNvm && pkt.cmd_id == kRegPnvmInitComplete) {
        d->got_pnvm_complete = true;
    }
}

void mvm_on_notif(void* ctx, const RxPacket& pkt) {
    if (ctx) handle_notif(static_cast<MvmMldDev*>(ctx), pkt);
}

bool wait_for_notif(MvmMldDev* d, volatile bool* flag, uint32_t timeout_ms) {
    for (uint32_t ms = 0; ms < timeout_ms; ++ms) {
        if (*flag) return true;
        d->trans.ack_irq();
        RxPacket pkt{};
        while (d->trans.pop_rx(pkt)) {
            handle_notif(d, pkt);
            d->trans.repost_rx(pkt.slot);
            if (*flag) return true;
        }
        if (*flag) return true;
        delay_us(1000u);
    }
    return *flag;
}

// =========================================================================
// Firmware Boot & NVM MAC / Antenna Discovery
// =========================================================================
bool query_nvm_access_mac(MvmMldDev* d, uint8_t out_mac[6]) {
    uint8_t resp[kCmdMaxPayload]{};
    uint32_t resp_len = 0;

    // 1) Try MAC_OVERRIDE section (8000/9000 family: word 1 = byte offset 2, native byte order)
    if (!d->chip->is_7260()) {
        NvmAccessCmd cmd{};
        cmd.op_code = kNvmReadOp;
        cmd.target  = 0u;
        cmd.type    = abi::cpu_to_le16(kNvmSecMacOverride);
        cmd.offset  = abi::cpu_to_le16(0u);
        cmd.length  = abi::cpu_to_le16(16u);
        resp_len = sizeof(resp);
        if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdNvmAccess), &cmd, sizeof(cmd), resp, &resp_len) &&
            resp_len >= sizeof(NvmAccessRespHdr) + 8u) {
            const uint16_t st  = abi::rd_le16(resp + 6u);
            const uint16_t len = abi::rd_le16(resp + 2u);
            if (st == 0u && len >= 8u && resp_len >= sizeof(NvmAccessRespHdr) + 8u) {
                const uint8_t* m = resp + sizeof(NvmAccessRespHdr) + 2u;
                static constexpr uint8_t kReservedMac[6] = {0x02, 0xCC, 0xAA, 0xFF, 0xEE, 0x00};
                if (nic_mac_valid(m) && __builtin_memcmp(m, kReservedMac, 6) != 0) {
                    __builtin_memcpy(out_mac, m, 6);
                    return true;
                }
            }
        }
    }

    // 2) Try HW section 0 (7000 family: HW_ADDR at word 0x15 = byte offset 0x2A, 16-bit LE swapped)
    {
        NvmAccessCmd cmd{};
        cmd.op_code = kNvmReadOp;
        cmd.target  = 0u;
        cmd.type    = abi::cpu_to_le16(kNvmSecHw);
        cmd.offset  = abi::cpu_to_le16(0u);
        cmd.length  = abi::cpu_to_le16(128u);
        resp_len = sizeof(resp);
        if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdNvmAccess), &cmd, sizeof(cmd), resp, &resp_len) &&
            resp_len >= sizeof(NvmAccessRespHdr) + kNvmHwAddrByteOff + 6u) {
            const uint16_t st  = abi::rd_le16(resp + 6u);
            const uint16_t len = abi::rd_le16(resp + 2u);
            if (st == 0u && len >= kNvmHwAddrByteOff + 6u) {
                const uint8_t* p = resp + sizeof(NvmAccessRespHdr) + kNvmHwAddrByteOff;
                uint8_t cand[6] = {p[1], p[0], p[3], p[2], p[5], p[4]};
                if (nic_mac_valid(cand)) {
                    __builtin_memcpy(out_mac, cand, 6);
                    return true;
                }
            }
        }
    }

    return false;
}

bool send_phy_config_cmd(MvmMldDev* d, uint32_t phy_cfg) {
    if (d->chip->trans >= TransGen::kGen3) {
        PhyCfgCmdV3 cmd{};
        cmd.phy_cfg = abi::cpu_to_le32(phy_cfg);
        if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdPhyConfig), &cmd, sizeof(cmd))) {
            return true;
        }
    }
    PhyCfgCmdV1 cmd1{};
    cmd1.phy_cfg = abi::cpu_to_le32(phy_cfg);
    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdPhyConfig), &cmd1, sizeof(cmd1));
}

void send_tx_ant_config(MvmMldDev* d) {
    TxAntCfgCmd cmd{};
    cmd.valid = abi::cpu_to_le32(d->valid_tx_ant);
    (void)d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdTxAntConfig), &cmd, sizeof(cmd));
}

void query_nvm_get_info(MvmMldDev* d) {
    NvmGetInfoCmd cmd{};
    uint8_t resp[kCmdMaxPayload]{};
    uint32_t resp_len = sizeof(resp);
    if (d->trans.send_cmd(make_cmd_id(kGrpRegNvm, kRegNvmGetInfo), &cmd, sizeof(cmd), resp, &resp_len) &&
        resp_len >= sizeof(NvmGetInfoRspHdr)) {
        const uint32_t tx_c = abi::rd_le32(resp + 12u) & 0x07u;
        const uint32_t rx_c = abi::rd_le32(resp + 16u) & 0x07u;
        if (d->chip->is_ax200() && resp_len >= 128) {
            const bool v4 = resp_len >= 28 + 110 * 4;
            const unsigned count = v4 ? abi::rd_le32(resp + 24) : 51;
            for (uint16_t freq : kFreqsDual) {
                const unsigned ch = freq_to_channel(freq);
                const unsigned idx = ch < 14 ? ch - 1 : ch < 149 ? 14 + (ch - 36) / 4 : 42 + (ch - 149) / 4;
                if (idx >= count) continue;
                const auto flags = abi::rd_le16(resp + (v4 ? 28 + 4 * idx : 24 + 2 * idx));
                if (!(flags & 1)) continue;
                d->nvm_flags[d->nvm_freq_count] = flags;
                d->nvm_freqs[d->nvm_freq_count++] = freq;
            }
        }
        if (tx_c) d->valid_tx_ant = static_cast<uint8_t>(tx_c);
        if (rx_c) d->valid_rx_ant = static_cast<uint8_t>(rx_c);
    }
    // Re-read PRPH/OTP MAC now that firmware has initialized the MAC/OTP path
    if (!nic_mac_valid(d->mac)) {
        uint8_t cand[6]{};
        if (d->trans.read_eeprom_mac(cand) && nic_mac_valid(cand)) {
            __builtin_memcpy(d->mac, cand, 6);
        }
    }
}

bool read_gen1_channels(MvmMldDev* d) {
    NvmAccessCmd reg{};
    // The 7260 stores its channel table at word 0x20 of the software section.
    const bool ac7260 = d->chip->is_7260();
    reg.type = abi::cpu_to_le16(ac7260 ? 1 : 3);
    reg.offset = abi::cpu_to_le16(ac7260 ? 0x40 : 0);
    reg.length = abi::cpu_to_le16(128);
    uint8_t response[sizeof(NvmAccessRespHdr) + 128]{};
    uint32_t size = sizeof(response);
    if (!d->trans.send_cmd(kCmdNvmAccess, &reg, sizeof(reg), response, &size) ||
        size < sizeof(NvmAccessRespHdr) || abi::rd_le16(response + 6) != 0) return false;
    const uint32_t len = abi::rd_le16(response + 2);
    if (len > size - sizeof(NvmAccessRespHdr)) return false;
    const auto* flags = response + sizeof(NvmAccessRespHdr);
    for (uint16_t freq : kFreqsDual) {
        const unsigned ch = freq_to_channel(freq);
        // The 7260 omits the reserved slots between channels 64 and 100.
        unsigned idx = ch < 14 ? ch - 1 : ch < 149 ? 14 + (ch - 36) / 4 : 42 + (ch - 149) / 4;
        if (ac7260 && ch >= 100) idx -= 8;
        if (idx >= len / 2) continue;
        const uint16_t f = abi::rd_le16(flags + 2 * idx);
        if ((f & 1u) && (ch > 14 || (f & 8u))) {
            d->nvm_flags[d->nvm_freq_count] = f;
            d->nvm_freqs[d->nvm_freq_count++] = freq;
        }
    }
    return d->nvm_freq_count != 0;
}

bool prepare_gen1_image(MvmMldDev* d, const FwImage& fw) {
    auto& tr = d->trans;
    const uint32_t phy = fw.phy_cfg;
    const uint32_t radio = ((phy & 3u) << 10) | ((phy & 12u) << 12) | ((phy & 48u) << 8);
    w32(tr.mmio, kCsrHwIfConfig, (r32(tr.mmio, kCsrHwIfConfig) & ~0xFF0Fu) |
                                 radio | ((tr.hw_rev & 3u) << 2));
    return tr.alloc_rings();
}

bool boot_gen1_image(MvmMldDev* d, const FwImage& fw, FwImgKind kind) {
    auto& tr = d->trans;
    const bool init = kind == FwImgKind::kInit;
    const auto& image = init ? fw.init_paging : fw.rt_paging;
    if (d->chip->is_8265() && (!image.css.len || image.css.len > 4096 || !image.pages.len ||
        image.pages.len != fw.paging_size || (fw.paging_size & 4095u))) return false;
    d->got_alive = false;
    d->alive_ok = false;
    if (!tr.start_fw(fw, kind) || !d->got_alive || !d->alive_ok) return false;
    usr::KlogLine(*tr.ring).s("iwlwifi: ").s(d->chip->is_7260() ? "7260" : "8265").s(init ? " ALIVE INIT" : " ALIVE REGULAR");

    if (d->chip->is_8265()) {
        // The first page authenticates the image. The remaining pages are
        // addressed in 32 KiB blocks and must remain mapped until reset.
        const uint32_t blocks = (fw.paging_size - 1u) / 32768u + 1u;
        if (blocks > 32 || 4096u + blocks * 32768u > tr.fw_dma_bytes || (tr.fw_dma_pa & 4095u)) return false;
        __builtin_memset(tr.fw_dma_va, 0, tr.fw_dma_bytes);
        __builtin_memcpy(tr.fw_dma_va, image.css.data, image.css.len);
        __builtin_memcpy(tr.fw_dma_va + 4096, image.pages.data, image.pages.len);
        uint32_t pages[36]{};
        pages[0] = abi::cpu_to_le32(0x300u | (((fw.paging_size - 1u) / 4096u) % 8u + 1u));
        pages[1] = abi::cpu_to_le32(15);
        pages[2] = abi::cpu_to_le32(blocks);
        pages[3] = abi::cpu_to_le32(tr.fw_dma_pa >> 12);
        for (unsigned i = 0; i < blocks; ++i)
            pages[4 + i] = abi::cpu_to_le32((tr.fw_dma_pa >> 12) + 1u + i * 8u);
        if (!tr.send_cmd(0x014F, pages, sizeof(pages))) return false;
    }

    if (init) {
        const bool have_mac = d->chip->is_7260() ? query_nvm_access_mac(d, d->mac) : tr.read_eeprom_mac(d->mac);
        if (!have_mac || !read_gen1_channels(d)) return false;
    }
    if (!(r32(tr.mmio, kCsrGpCntrl) & kCsrGpHwRfKillSw)) return false;
    const uint32_t ant = abi::cpu_to_le32(d->valid_tx_ant);
    if (!tr.send_cmd(kCmdTxAntConfig, &ant, sizeof(ant))) return false;
    if (!init) {
        for (unsigned type = 1; type <= 5; ++type) {
            for (size_t pos = 0; pos < d->phy_db.size();) {
                const auto* data = d->phy_db.data() + pos;
                const uint32_t len = 4u + abi::rd_le16(data + 2);
                if (abi::rd_le16(data) == type && !tr.send_cmd(0x6C, data, len)) return false;
                pos += len;
            }
        }
    }
    const PhyCfgCmdV1 cfg{abi::cpu_to_le32(fw.phy_cfg), abi::cpu_to_le32(image.flow),
                          abi::cpu_to_le32(image.event)};
    d->collect_phy_db = init;
    if (!tr.send_cmd(kCmdPhyConfig, &cfg, sizeof(cfg))) return false;
    if (init) {
        const bool done = wait_for_notif(d, &d->got_init_complete, 2000);
        d->collect_phy_db = false;
        usr::KlogLine(*tr.ring).s("iwlwifi: calibration done=").u(done).s(" bytes=").u(d->phy_db.size()).s(" error=").u(d->phy_db_error);
        return done && !d->phy_db_error && !d->phy_db.empty();
    }
    d->phy_db.reset();
    if (d->chip->is_7260()) return true; // Fixed queues, no DQA.
    DqaEnableCmd dqa{};
    dqa.cmd_queue = abi::cpu_to_le32(tr.txq[0].hw_qid);
    return tr.send_cmd(make_cmd_id(kGrpDataPath, kDpDqaEnable), &dqa, sizeof(dqa));
}

bool boot_firmware(MvmMldDev* d, const FwImage& fw) {
    // Derive initial valid antenna masks from firmware TLV phy_cfg if present
    const uint8_t fw_tx_ant = static_cast<uint8_t>((fw.phy_cfg >> 16) & 0x07u);
    const uint8_t fw_rx_ant = static_cast<uint8_t>((fw.phy_cfg >> 20) & 0x07u);
    if (fw_tx_ant) d->valid_tx_ant = fw_tx_ant;
    if (fw_rx_ant) d->valid_rx_ant = fw_rx_ant;

    if (d->chip->uses_split_init()) {
        const unsigned cpus = d->chip->is_7260() ? 1u : 2u;
        if (!fw.has_init || fw.num_cpus != cpus || !fw.phy_cfg) return false;
        if (!prepare_gen1_image(d, fw) || !boot_gen1_image(d, fw, FwImgKind::kInit)) return false;
        d->trans.apm_stop();
        // Reset destroys FH state. Reuse the mappings but reset descriptor
        // contents, consumer indices and queue bases before loading runtime.
        return d->trans.apm_init() && prepare_gen1_image(d, fw) && boot_gen1_image(d, fw, FwImgKind::kRegular);
    }
    if (fw.has_init) {
        // Split INIT + REGULAR firmware (Gen 1: 7000/8000/9000)
        d->got_alive = false;
        d->alive_ok = false;
        d->got_init_complete = false;
        if (!d->trans.start_fw(fw, FwImgKind::kInit)) return false;
        if (!wait_for_notif(d, &d->got_alive, 2000u) || !d->alive_ok) return false;

        if (!nic_mac_valid(d->mac)) {
            uint8_t cand[6]{};
            if (query_nvm_access_mac(d, cand)) __builtin_memcpy(d->mac, cand, 6);
        }

        send_tx_ant_config(d);
        (void)send_phy_config_cmd(d, fw.phy_cfg);
        (void)wait_for_notif(d, &d->got_init_complete, 2000u);

        // Restart into REGULAR runtime firmware
        d->trans.apm_stop();
        if (!d->trans.apm_init()) return false;

        d->got_alive = false;
        d->alive_ok = false;
        if (!d->trans.start_fw(fw, FwImgKind::kRegular)) return false;
        if (!wait_for_notif(d, &d->got_alive, 2000u) || !d->alive_ok) return false;

        send_tx_ant_config(d);
        (void)send_phy_config_cmd(d, fw.phy_cfg);

        // Best-effort DQA enable on newer Gen 1 (8000/9000) firmware
        if (fw.api_ver >= 29u) {
            DqaEnableCmd dqa{};
            dqa.cmd_queue = abi::cpu_to_le32(d->trans.txq[0].hw_qid);
            (void)d->trans.send_cmd(make_cmd_id(kGrpDataPath, kDpDqaEnable), &dqa, sizeof(dqa));
        }
        return true;
    }

    // Unified single-image firmware (Gen 2 AX200 / Gen 3 AX210 / Gen 4 BE200)
    d->got_alive = false;
    d->alive_ok = false;
    d->got_init_complete = false;
    d->got_pnvm_complete = false;
    if (!d->trans.start_fw(fw, FwImgKind::kRegular)) return false;
    if (!wait_for_notif(d, &d->got_alive, 2000u) || !d->alive_ok) {
        usr::KlogLine(*d->trans.ring).s(d->got_alive ? "iwlwifi: bad ALIVE status" : "iwlwifi: ALIVE notification timeout");
        return false;
    }

    // Inform firmware which init commands we will send before INIT_COMPLETE_NOTIF
    InitExtendedCfgCmd ext_cfg{};
    // The AX200 uses unified firmware without host PHY calibration.
    const bool ax200 = d->chip->is_ax200();
    ext_cfg.init_flags = abi::cpu_to_le32(ax200 ? kInitFlagNvm : (d->is_mld ? kInitFlagPhy : (kInitFlagNvm | kInitFlagPhy)));
    if (!d->trans.send_cmd(make_cmd_id(kGrpSystem, kSysInitExtendedCfg), &ext_cfg, sizeof(ext_cfg)) && ax200) return false;

    if (!d->is_mld) {
        NvmAccessCompleteCmd nvm_done{};
        if (!d->trans.send_cmd(make_cmd_id(kGrpRegNvm, kRegNvmAccessComplete), &nvm_done, sizeof(nvm_done)) && ax200) return false;
    }

    if (!ax200) (void)send_phy_config_cmd(d, fw.phy_cfg);
    if (!wait_for_notif(d, &d->got_init_complete, 2000u) && ax200) {
        usr::KlogLine(*d->trans.ring).s("iwlwifi: INIT_COMPLETE timeout");
        return false;
    }

    query_nvm_get_info(d);
    send_tx_ant_config(d);
    return true;
}

// =========================================================================
// Shared PHY Context (PHY_CONTEXT_CMD = 0x08)
// =========================================================================
bool phy_ctxt_apply(MvmMldDev* d, uint16_t freq_mhz, uint32_t action,
                    const wifi::Channel& channel = {}) {
    const uint8_t ch = freq_to_channel(freq_mhz);
    if (ch == 0u) return false;
    const uint8_t fw_band = freq_to_fw_band(freq_mhz);
    const uint8_t rx_cnt = popcount8(d->valid_rx_ant) ? popcount8(d->valid_rx_ant) : 1u;
    const uint32_t rxchain = (static_cast<uint32_t>(d->valid_rx_ant) << kPhyRxChainValidPos) |
                             (static_cast<uint32_t>(rx_cnt) << kPhyRxChainCntPos) |
                             (static_cast<uint32_t>(rx_cnt) << kPhyRxChainMimoCntPos);

    if (d->phy_context_ver >= 3 || d->chip->trans >= TransGen::kGen3 || d->is_mld || d->chip->has_6ghz) {
        PhyContextCmdV3 cmd{};
        cmd.id_and_color = abi::cpu_to_le32(0u);
        cmd.action       = abi::cpu_to_le32(action);
        cmd.channel      = abi::cpu_to_le32(static_cast<uint32_t>(ch));
        cmd.band         = fw_band;
        cmd.width        = ac8265::width_code(channel.width);
        const int center = channel.width == 80 ? channel.center80 : ch + 2 * channel.secondary;
        cmd.ctrl_pos     = channel.width == 20 ? 0 : ac8265::ctrl_pos(ch, center);
        cmd.lmac_id      = abi::cpu_to_le32(0u);
        if (d->phy_context_ver != 4) cmd.rxchain_info = abi::cpu_to_le32(rxchain); // reserved in v4
        cmd.dsp_cfg_flags = 0u;
        if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdPhyContext), &cmd, sizeof(cmd))) {
            if (d->phy_context_ver == 4 && action != kCtxtActionRemove) {
                // RLC_CONFIG_CMD v2 carries the RX chain selection separately.
                struct { uint32_t phy, chains, reserved[6]; } rlc{};
                rlc.chains = abi::cpu_to_le32(rxchain);
                return d->trans.send_cmd(make_cmd_id(kGrpDataPath, 0x08), &rlc, sizeof(rlc));
            }
            return true;
        }
        if (d->is_mld) return false;
    }

    PhyContextCmdV1 cmd1{};
    cmd1.id_and_color     = abi::cpu_to_le32(0u);
    cmd1.action           = abi::cpu_to_le32(action);
    cmd1.apply_time       = 0u;
    cmd1.tx_param_color   = 0u;
    cmd1.band             = fw_band;
    cmd1.channel          = ch;
    cmd1.width            = ac8265::width_code(channel.width);
    const int center = channel.width == 80 ? channel.center80 : ch + 2 * channel.secondary;
    cmd1.ctrl_pos         = channel.width == 20 ? 0 : ac8265::ctrl_pos(ch, center);
    cmd1.txchain_info     = abi::cpu_to_le32(d->valid_tx_ant);
    cmd1.rxchain_info     = abi::cpu_to_le32(rxchain);
    cmd1.acquisition_data = 0u;
    cmd1.dsp_cfg_flags    = 0u;
    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdPhyContext), &cmd1, sizeof(cmd1));
}

// =========================================================================
// MVM Path (Gen 1/2/3): MAC_CONTEXT_CMD, BINDING_CONTEXT_CMD, TIME_QUOTA_CMD,
// ADD_STA, and TX Queue Configuration
// =========================================================================
bool mvm_send_mac_ctx(MvmMldDev* d, uint32_t action) {
    MacCtxCmd cmd{};
    cmd.id_and_color = abi::cpu_to_le32(0u);
    cmd.action       = abi::cpu_to_le32(action);
    cmd.mac_type     = abi::cpu_to_le32(kFwMacTypeBssSta);
    cmd.tsf_id       = abi::cpu_to_le32(0u);
    __builtin_memcpy(cmd.node_addr, d->mac, 6);
    if (nic_mac_valid(d->cur_bssid)) {
        __builtin_memcpy(cmd.bssid_addr, d->cur_bssid, 6);
    } else {
        __builtin_memcpy(cmd.bssid_addr, kBcastMac, 6);
    }
    cmd.cck_rates  = abi::cpu_to_le32(0x0Fu); // 1, 2, 5.5, 11 Mbps
    cmd.ofdm_rates = abi::cpu_to_le32(0x15u); // 6, 12, 24 Mbps mandatory

    // Group frames continue through software authentication.
    uint32_t f = kMacFilterAcceptGrp | kMacFilterDisDecrypt | kMacFilterDisGrpDecr |
                 kMacFilterInBeacon | kMacFilterInCtrlMgmt;
    if (d->ccmp_key) f &= ~kMacFilterDisDecrypt;
    if (d->promisc_mgmt) f |= kMacFilterInPromisc;
    // Keep the 7260's scan and handshake filters until the pairwise key
    // is installed. API 17 can fault on other stations' aggregated traffic
    // when all data and control frames are forwarded to the host.
    if (d->chip->is_7260() && d->ccmp_key) f &= ~(kMacFilterInPromisc | kMacFilterInCtrlMgmt);
    if (!d->radio_on) f = 0u;
    cmd.filter_flags = abi::cpu_to_le32(f);

    const bool beacon_timing = d->chip->mvm_aggregation && !d->chip->is_8265();
    cmd.qos_flags = abi::cpu_to_le32(kMacQosFlgUpdateEdca | (beacon_timing ? 2u : 0u));
    fill_default_edca(cmd.ac, false, d->chip->trans);

    cmd.sta.is_assoc      = abi::cpu_to_le32(d->associated ? 1u : 0u);
    cmd.sta.bi            = abi::cpu_to_le32(100u);
    cmd.sta.dtim_interval = abi::cpu_to_le32(d->associated ? 100u : 0u);
    cmd.sta.listen_interval = abi::cpu_to_le32(1u);
    cmd.sta.assoc_id      = abi::cpu_to_le32(d->associated ? 1u : 0u);

    if (d->timing.is_assoc && d->associated) cmd.sta = d->timing;
    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdMacContext), &cmd, sizeof(cmd));
}

// =========================================================================
// Time Event (MVM: TIME_EVENT_CMD 0x29) & Session Protection (MLD/Gen2+:
// MAC_CONF_GROUP 0x03 / SESSION_PROTECTION_CMD 0x05)
// =========================================================================
bool mld_start_session_prot(MvmMldDev* d, uint32_t duration_tu) {
    SessionProtCmd cmd{};
    cmd.id_and_color = abi::cpu_to_le32(0u);
    cmd.action       = abi::cpu_to_le32(kCtxtActionAdd);
    cmd.conf_id      = abi::cpu_to_le32(kSessionProtConfAssoc);
    cmd.duration_tu  = abi::cpu_to_le32(duration_tu);
    if (d->trans.send_cmd(make_cmd_id(kGrpMacConf, kMacCfgSessionProt), &cmd, sizeof(cmd))) {
        d->session_prot_active = true;
        return true;
    }
    return false;
}

void mld_stop_session_prot(MvmMldDev* d) {
    if (!d->session_prot_active) return;
    SessionProtCmd cmd{};
    cmd.id_and_color = abi::cpu_to_le32(0u);
    cmd.action       = abi::cpu_to_le32(kCtxtActionRemove);
    cmd.conf_id      = abi::cpu_to_le32(kSessionProtConfAssoc);
    (void)d->trans.send_cmd(make_cmd_id(kGrpMacConf, kMacCfgSessionProt), &cmd, sizeof(cmd));
    d->session_prot_active = false;
}

void mvm_stop_time_event(MvmMldDev* d) {
    if (d->session_prot_active) {
        mld_stop_session_prot(d);
    }
    if (!d->te_active) return;
    TimeEventCmd cmd{};
    cmd.id_and_color = abi::cpu_to_le32(0u);
    cmd.action       = abi::cpu_to_le32(kCtxtActionRemove);
    cmd.id           = abi::cpu_to_le32(d->te_uid);
    (void)d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdTimeEvent), &cmd, sizeof(cmd));
    d->te_active = false;
    d->te_uid = 0u;
}

bool mvm_start_time_event(MvmMldDev* d, uint32_t duration_tu, uint32_t id = kTeBssStaAggressiveAssoc) {
    // Newer Gen 2/3 MVM firmwares (AX200 API>=46, AX210) use SESSION_PROTECTION_CMD
    if (d->chip->trans >= TransGen::kGen3 ||
        (d->chip->trans == TransGen::kGen2 && d->fw_api_ver >= 46u)) {
        if (mld_start_session_prot(d, duration_tu)) {
            return true;
        }
    }

    if (d->te_active) {
        mvm_stop_time_event(d);
    }

    TimeEventCmd cmd{};
    cmd.id_and_color = abi::cpu_to_le32(0u);
    cmd.action       = abi::cpu_to_le32(kCtxtActionAdd);
    cmd.id           = abi::cpu_to_le32(id);
    cmd.apply_time   = abi::cpu_to_le32(0u);
    cmd.max_delay    = abi::cpu_to_le32(duration_tu < 500u ? 100u : 500u);
    cmd.depends_on   = abi::cpu_to_le32(0u);
    cmd.interval     = abi::cpu_to_le32(1u);
    cmd.duration     = abi::cpu_to_le32(duration_tu);
    cmd.repeat       = 1u;
    cmd.max_frags    = kTeV2FragNone;
    cmd.policy       = abi::cpu_to_le16(static_cast<uint16_t>(
        kTeV2NotifHostEventStart | kTeV2NotifHostEventEnd | kTeV2StartImmediately));

    uint8_t resp[32]{};
    uint32_t resp_len = sizeof(resp);
    if (!d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdTimeEvent), &cmd, sizeof(cmd), resp, &resp_len)) {
        // Fallback to SESSION_PROTECTION_CMD on Gen 2 firmware that removed TIME_EVENT_CMD
        if (d->chip->trans >= TransGen::kGen2) {
            return mld_start_session_prot(d, duration_tu);
        }
        return false;
    }
    if (resp_len >= sizeof(TimeEventResp)) {
        const uint32_t status = abi::rd_le32(resp + 0u);
        const uint32_t uid    = abi::rd_le32(resp + 8u);
        if (status == 0u || (status & 1u) != 0u) {
            d->te_uid = uid;
            d->te_active = true;
            return true;
        }
        return false;
    }
    d->te_active = true;
    return true;
}

void start_channel_protection(MvmMldDev* d, uint32_t duration_tu) {
    if (!d || !d->radio_on || !d->mac_added) return;
    if (d->is_mld) {
        (void)mld_start_session_prot(d, duration_tu);
    } else {
        (void)mvm_start_time_event(d, duration_tu, kTeBssStaAggressiveAssoc);
    }
}

void stop_channel_protection(MvmMldDev* d) {
    if (!d) return;
    if (d->is_mld) {
        mld_stop_session_prot(d);
    } else {
        mvm_stop_time_event(d);
    }
}

// =========================================================================
// Rate Scaling Configuration: LQ_CMD (Gen 1) & TLC_MNG_CONFIG_CMD (Gen 2/3/4)
// =========================================================================
bool mvm_send_lq_cmd(MvmMldDev* d, uint8_t sta_id) {
    LqCmd cmd{};
    cmd.sta_id = sta_id;
    d->lq_color = static_cast<uint8_t>((d->lq_color + 1u) & 0x07u);
    cmd.flags = static_cast<uint8_t>(d->lq_color << 1);
    cmd.mimo_delim = 0u;

    const uint8_t ant_s = (d->valid_tx_ant & 1u) ? 1u : ((d->valid_tx_ant & 2u) ? 2u : 1u);
    const uint8_t ant_d = (d->valid_tx_ant & 3u) ? static_cast<uint8_t>(d->valid_tx_ant & 3u) : 1u;
    cmd.single_stream_ant_msk = ant_s;
    cmd.dual_stream_ant_msk   = ant_d;
    for (int i = 0; i < 4; ++i) cmd.initial_rate_index[i] = 0u;
    cmd.agg_time_limit       = abi::cpu_to_le16(4000u);
    cmd.agg_disable_start_th = 3u;
    cmd.agg_frame_cnt_limit  = 1u; // No A-MPDU aggregation without ADDBA
    cmd.ss_params            = abi::cpu_to_le32(kLqSsParamsValid);

    const uint32_t ant1 = (ant_s == 2u) ? kRateMcsAntB : kRateMcsAntA;
    const uint32_t ant2 = (ant_d == 3u) ? ((ant1 == kRateMcsAntA) ? kRateMcsAntB : kRateMcsAntA) : ant1;
    const bool is_2g = (d->cur_freq_mhz < 4800u);

    // Multi-rate retry chain: 54 -> 48 -> 36 -> 24 -> 18 -> 12 -> 11 -> 5.5 -> 2 -> 1 Mbps (2.4 GHz)
    //                         54 -> 48 -> 36 -> 24 -> 18 -> 12 -> 9 -> 6 Mbps (5 GHz)
    static constexpr uint32_t kRates2G[16] = {
        kRate54MPlcp,
        kRate48MPlcp,
        kRate36MPlcp,
        kRate24MPlcp,
        kRate18MPlcp,
        kRate12MPlcp,
        kRate11MPlcp | kRateMcsCckV1,
        kRate5MPlcp  | kRateMcsCckV1,
        kRate2MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
        kRate1MPlcp  | kRateMcsCckV1,
    };
    static constexpr uint32_t kRates5G[16] = {
        kRate54MPlcp, kRate48MPlcp, kRate36MPlcp, kRate24MPlcp,
        kRate18MPlcp, kRate12MPlcp, kRate9MPlcp,  kRate6MPlcp,
        kRate6MPlcp,  kRate6MPlcp,  kRate6MPlcp,  kRate6MPlcp,
        kRate6MPlcp,  kRate6MPlcp,  kRate6MPlcp,  kRate6MPlcp,
    };

    const uint32_t* tbl = is_2g ? kRates2G : kRates5G;
    for (int i = 0; i < 16; ++i) {
        const uint32_t ant = (i & 1) ? ant2 : ant1;
        cmd.rs_table[i] = abi::cpu_to_le32(tbl[i] | ant);
    }

    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdLq), &cmd, sizeof(cmd));
}

bool send_tlc_config(MvmMldDev* d, uint8_t sta_id) {
    const uint8_t chains = (d->valid_tx_ant & 0x03u) ? static_cast<uint8_t>(d->valid_tx_ant & 0x03u) : 0x01u;
    const uint16_t non_ht = (d->cur_freq_mhz < 4800u) ? kTlcNonHtRates2G : kTlcNonHtRates5G;
    const uint16_t cid = make_cmd_id(kGrpDataPath, kDpTlcMngConfig);

    if (d->is_mld) {
        // MLD (BE200): TLC_MNG_CONFIG_CMD v6 (44B)
        TlcConfigCmdV6 cmd6{};
        cmd6.sta_mask     = abi::cpu_to_le32(1u << sta_id);
        cmd6.phy_id       = abi::cpu_to_le32(0u);
        cmd6.max_ch_width = kTlcChWidth20Mhz;
        cmd6.mode         = kTlcModeNonHt;
        cmd6.chains       = chains;
        cmd6.non_ht_rates = abi::cpu_to_le16(non_ht);
        if (d->trans.send_cmd(cid, &cmd6, sizeof(cmd6))) {
            return true;
        }
    }

    // Gen 2/3 MVM (AX200/AX210): TLC_MNG_CONFIG_CMD v3/v4 (28B)
    TlcConfigCmdV4 cmd4{};
    cmd4.sta_id       = sta_id;
    cmd4.max_ch_width = kTlcChWidth20Mhz;
    cmd4.mode         = kTlcModeNonHt;
    cmd4.chains       = chains;
    cmd4.non_ht_rates = abi::cpu_to_le16(non_ht);
    if (d->chip->is_ax200() && d->ax.phy != wifi::Phy::Legacy) {
        cmd4.max_ch_width = ac8265::width_code(d->ax.channel.width);
        cmd4.mode = d->ax.phy == wifi::Phy::Vht ? 2 : 1;
        cmd4.ht_rates[0][0] = abi::cpu_to_le16(0xff);
        if (d->ax.channel.streams == 2) cmd4.ht_rates[1][0] = abi::cpu_to_le16(0xff);
        if (d->ax.phy == wifi::Phy::Vht && d->ax.channel.width == 80) {
            const auto& ch = d->ax.channel;
            for (unsigned i = 0; i < ch.streams; ++i)
                cmd4.ht_rates[i][0] = abi::cpu_to_le16((1u << (8 + ch.vht_mcs[i])) - 1);
            if (ch.sgi80) cmd4.sgi_ch_width_supp = 4;
            if (ch.ldpc) cmd4.flags = abi::cpu_to_le16(2);
        }
        cmd4.max_mpdu_len = abi::cpu_to_le16(d->ax.channel.large_mpdu ? 7991 : 3895);
        return d->trans.send_cmd(cid, &cmd4, sizeof(cmd4));
    }
    if (d->trans.send_cmd(cid, &cmd4, sizeof(cmd4))) {
        return true;
    }
    // Very early Gen 2 v2 API is 4 bytes shorter (24B)
    if (d->chip->trans == TransGen::kGen2) {
        return d->trans.send_cmd(cid, &cmd4, sizeof(cmd4) - 4u);
    }
    return false;
}

bool mvm_send_binding(MvmMldDev* d, uint32_t action) {
    BindingCmdV2 cmd{};
    cmd.v1.id_and_color = abi::cpu_to_le32(0u);
    cmd.v1.action       = abi::cpu_to_le32(action);
    cmd.v1.macs[0]      = abi::cpu_to_le32(0u);
    cmd.v1.macs[1]      = abi::cpu_to_le32(kCtxtInvalid);
    cmd.v1.macs[2]      = abi::cpu_to_le32(kCtxtInvalid);
    cmd.v1.phy          = abi::cpu_to_le32(0u);
    cmd.lmac_id         = abi::cpu_to_le32(0u);

    if (d->chip->trans >= TransGen::kGen2) {
        if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdBindingContext), &cmd, sizeof(BindingCmdV2))) {
            return true;
        }
    }
    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdBindingContext), &cmd.v1, sizeof(BindingCmdV1));
}

bool mvm_send_time_quota(MvmMldDev* d) {
    if (d->dynamic_quota) return true;
    if (d->chip->is_8265()) {
        // API 36 has a fourth (low-latency) dword in each quota.
        struct Quota { TimeQuotaDataV1 quota; uint32_t low_latency; } quotas[4]{};
        quotas[0].quota.quota = abi::cpu_to_le32(128u);
        for (unsigned i = 1; i < 4; ++i) quotas[i].quota.id_and_color = abi::cpu_to_le32(kCtxtInvalid);
        return d->trans.send_cmd(kCmdTimeQuota, quotas, sizeof(quotas));
    }
    TimeQuotaCmdV1 cmd{};
    cmd.quotas[0].id_and_color = abi::cpu_to_le32(0u);
    cmd.quotas[0].quota        = abi::cpu_to_le32(128u);
    cmd.quotas[0].max_duration = abi::cpu_to_le32(0u);
    for (int i = 1; i < 4; ++i) {
        cmd.quotas[i].id_and_color = abi::cpu_to_le32(kCtxtInvalid);
    }
    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdTimeQuota), &cmd, sizeof(cmd));
}

bool mvm_add_sta(MvmMldDev* d, uint8_t sta_id, const uint8_t addr[6], uint8_t sta_type, bool modify) {
    const uint32_t qmask = (d->chip->trans == TransGen::kGen1)
                               ? (1u << d->trans.txq[1].hw_qid)
                               : 0u;
    if (d->chip->trans >= TransGen::kGen2 || d->chip->use_tfh || d->chip->is_8265()) {
        AddStaCmdV10 cmd{};
        cmd.add_modify     = modify ? kStaModeModify : kStaModeAdd;
        cmd.tid_disable_tx = abi::cpu_to_le16(0xFFFFu);
        cmd.mac_id_n_color = abi::cpu_to_le32(0u);
        __builtin_memcpy(cmd.addr, addr, 6);
        cmd.sta_id         = sta_id;
        cmd.modify_mask    = modify ? kStaModifyQueues : 0u;
        cmd.station_type   = sta_type;
        if (d->chip->is_8265()) cmd.station_flags_msk = abi::cpu_to_le32(0x3C000000u);
        cmd.tfd_queue_msk  = abi::cpu_to_le32(qmask);
        if (d->chip->is_ax200()) {
            uint8_t resp[4]{};
            uint32_t n = sizeof(resp);
            return d->trans.send_cmd(kCmdAddSta, &cmd, sizeof(cmd), resp, &n) && n == 4 && resp[0] == 1;
        }
        if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdAddSta), &cmd, sizeof(cmd))) {
            return true;
        }
    }

    AddStaCmdV7 cmd7{};
    cmd7.add_modify     = modify ? kStaModeModify : kStaModeAdd;
    cmd7.tid_disable_tx = abi::cpu_to_le16(0xFFFFu);
    cmd7.mac_id_n_color = abi::cpu_to_le32(0u);
    __builtin_memcpy(cmd7.addr, addr, 6);
    cmd7.sta_id         = sta_id;
    cmd7.modify_mask    = modify ? kStaModifyQueues : 0u;
    cmd7.tfd_queue_msk  = abi::cpu_to_le32(qmask);
    return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdAddSta), &cmd7, sizeof(cmd7));
}

// Reserve key slot zero for the associated AP's pairwise CCMP key.
bool set_pairwise_key(MvmMldDev* d, const uint8_t* tk) {
    uint8_t cmd[76]{kStaIdAp, 0};
    if (!d->sta_key_size || d->sta_key_size > sizeof(cmd)) return false;
    abi::wr_le16(cmd + 2, (1u << 3) | (tk ? 2u : 1u << 11));
    if (tk) __builtin_memcpy(cmd + 4, tk, 16);
    uint8_t status[4]{};
    uint32_t len = sizeof(status);
    const bool ok = d->trans.send_cmd(kCmdAddStaKey, cmd, d->sta_key_size, status, &len) &&
                    len == sizeof(status) && status[0] == 1;
    __builtin_memset(cmd, 0, sizeof(cmd));
    d->ccmp_key = ok && tk;
    return ok;
}

void mvm_remove_sta(MvmMldDev* d, uint8_t sta_id) {
    if (sta_id == kStaIdAp && d->ccmp_key) (void)set_pairwise_key(d, nullptr);
    RemoveStaCmd cmd{};
    cmd.sta_id = sta_id;
    (void)d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdRemoveSta), &cmd, sizeof(cmd));
}

bool configure_tx_queue_gen2_plus(MvmMldDev* d, uint32_t txq_idx, uint32_t sta_mask, uint8_t tid) {
    if (txq_idx != 1u && txq_idx != 2u) return false;
    const uint64_t tfd_pa = d->trans.txq[txq_idx].tfd_pa;
    const uint64_t bc_pa  = (txq_idx == 2u) ? d->trans.bc_tbl2_pa : d->trans.bc_tbl_pa;
    if (tfd_pa == 0u || bc_pa == 0u) return false;

    // Firmware TX aggregation needs the full AX200 TID queue.
    const unsigned descriptors = d->chip->is_ax200() && txq_idx == 2 ? 256 : kTxRingCount;
    uint32_t cb_exp = 0;
    for (uint32_t n = descriptors; n > 8u; n >>= 1) ++cb_exp;

    auto apply_rsp = [&](const uint8_t* resp, uint32_t resp_len) -> bool {
        if (resp_len >= sizeof(TxQueueCfgRsp)) {
            const uint16_t qnum  = abi::rd_le16(resp);
            const uint16_t flags = abi::rd_le16(resp + 2u);
            const uint16_t wptr  = abi::rd_le16(resp + 4u);
            if (qnum >= 512u || (d->chip->is_ax200() && !qnum)) return false;
            if (flags && !(d->chip->is_ax200() && d->use_scd_cfg_v3 && flags == 1)) return false;
            d->trans.txq[txq_idx].hw_qid    = qnum;
            d->trans.txq[txq_idx].write_ptr = wptr & (d->chip->is_ax200() ? 255u : kTxRingCount - 1u);
            d->trans.txq[txq_idx].read_ptr  = d->trans.txq[txq_idx].write_ptr;
            return true;
        }
        return true;
    };

    uint8_t resp[64]{};
    uint32_t resp_len = sizeof(resp);

    // Gen 3/4 (and Gen 2 firmwares using v3+): DATA_PATH_GROUP (0x05) / SCD_QUEUE_CONFIG_CMD (0x17)
    if (d->chip->trans >= TransGen::kGen3 || d->is_mld || d->use_scd_cfg_v3) {
        ScdQueueCfgAddCmd cmd{};
        cmd.operation      = abi::cpu_to_le32(kScdQueueOpAdd);
        cmd.sta_mask       = abi::cpu_to_le32(sta_mask);
        cmd.tid            = tid;
        cmd.flags          = abi::cpu_to_le32(0u);
        cmd.cb_size        = abi::cpu_to_le32(cb_exp);
        cmd.bc_dram_addr   = abi::cpu_to_le64(bc_pa);
        cmd.tfdq_dram_addr = abi::cpu_to_le64(tfd_pa);
        if (d->trans.send_cmd(make_cmd_id(kGrpDataPath, kDpScdQueueConfig), &cmd, sizeof(cmd), resp, &resp_len) &&
            apply_rsp(resp, resp_len)) {
            d->use_scd_cfg_v3 = true;
            return true;
        }
    }

    // Firmware advertising v3 no longer implements legacy SCD_QUEUE_CFG.
    if (d->chip->is_ax200() && d->use_scd_cfg_v3) return false;

    // Gen 2 legacy TVQM: LEGACY_GROUP (0x00) / SCD_QUEUE_CFG (0x1D) with TxQueueCfgCmd
    TxQueueCfgCmd cmd2{};
    cmd2.sta_id        = (sta_mask & (1u << kStaIdBcast)) ? kStaIdBcast : kStaIdAp;
    cmd2.tid           = tid;
    cmd2.flags         = abi::cpu_to_le16(kTxqCfgEnableQueue);
    cmd2.cb_size       = abi::cpu_to_le32(cb_exp);
    cmd2.byte_cnt_addr = abi::cpu_to_le64(bc_pa);
    cmd2.tfdq_addr     = abi::cpu_to_le64(tfd_pa);
    resp_len = sizeof(resp);
    if (d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdScdQueueCfg), &cmd2, sizeof(cmd2), resp, &resp_len) &&
        apply_rsp(resp, resp_len)) {
        return true;
    }

    // Fallback: try wide DATA_PATH_GROUP / SCD_QUEUE_CONFIG_CMD on Gen 2 firmware that uses v3
    if (d->chip->trans == TransGen::kGen2 && !d->use_scd_cfg_v3) {
        ScdQueueCfgAddCmd cmd3{};
        cmd3.operation      = abi::cpu_to_le32(kScdQueueOpAdd);
        cmd3.sta_mask       = abi::cpu_to_le32(sta_mask);
        cmd3.tid            = tid;
        cmd3.flags          = abi::cpu_to_le32(0u);
        cmd3.cb_size        = abi::cpu_to_le32(cb_exp);
        cmd3.bc_dram_addr   = abi::cpu_to_le64(bc_pa);
        cmd3.tfdq_dram_addr = abi::cpu_to_le64(tfd_pa);
        resp_len = sizeof(resp);
        if (d->trans.send_cmd(make_cmd_id(kGrpDataPath, kDpScdQueueConfig), &cmd3, sizeof(cmd3), resp, &resp_len) &&
            apply_rsp(resp, resp_len)) {
            d->use_scd_cfg_v3 = true;
            return true;
        }
    }
    return false;
}

void remove_tx_queue_gen2_plus(MvmMldDev* d, uint32_t sta_mask, uint8_t tid) {
    if (d->chip->trans < TransGen::kGen2) return;

    if (d->use_scd_cfg_v3 || d->chip->trans >= TransGen::kGen3 || d->is_mld) {
        ScdQueueCfgRemoveCmd cmd{};
        cmd.operation = abi::cpu_to_le32(kScdQueueOpRemove);
        cmd.sta_mask  = abi::cpu_to_le32(sta_mask);
        cmd.tid       = abi::cpu_to_le32(tid);
        if (d->trans.send_cmd(make_cmd_id(kGrpDataPath, kDpScdQueueConfig), &cmd, sizeof(cmd))) {
            return;
        }
        if (d->is_mld) return;
    }

    TxQueueCfgCmd cmd2{};
    cmd2.sta_id = (sta_mask & (1u << kStaIdBcast)) ? kStaIdBcast : kStaIdAp;
    cmd2.tid    = tid;
    cmd2.flags  = abi::cpu_to_le16(0u);
    (void)d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdScdQueueCfg), &cmd2, sizeof(cmd2));
}

bool mvm_configure_tx_queue(MvmMldDev* d) {
    if (d->chip->trans == TransGen::kGen1) {
        ScdTxqCfgCmd cmd{};
        cmd.token     = 0u;
        cmd.sta_id    = d->chip->is_8265() ? kStaIdAp : kStaIdBcast;
        if (d->chip->is_8265()) {
            if (!d->trans.fw_alive) return false;
            w32(d->trans.mmio, kHbusTargWptr, d->trans.txq[1].hw_qid << 8);
        }
        cmd.tid       = kTidNonQos;
        cmd.scd_queue = static_cast<uint8_t>(d->trans.txq[1].hw_qid);
        cmd.action    = kScdCfgEnableQueue;
        cmd.aggregate = 0u;
        cmd.tx_fifo   = kMvmTxFifoBe;
        cmd.window    = static_cast<uint8_t>(kTxRingCount);
        cmd.ssn       = 0u;
        return d->trans.send_cmd(make_cmd_id(kGrpLegacy, kCmdScdQueueCfg), &cmd, sizeof(cmd));
    }
    // Gen 2/3: allocate txq[1] exclusively for broadcast/management STA
    if (configure_tx_queue_gen2_plus(d, 1u, 1u << kStaIdBcast, kTidMgmt)) {
        return true;
    }
    return configure_tx_queue_gen2_plus(d, 1u, 1u << kStaIdBcast, kTidNonQos);
}

// =========================================================================
// MLD Path (Gen 4 BE200/BE201/BE202): MAC_CONF_GROUP (0x03)
// MAC_CONFIG_CMD (0x08), LINK_CONFIG_CMD (0x09), STA_CONFIG_CMD (0x0A)
// =========================================================================
bool mld_send_mac_cfg(MvmMldDev* d, uint32_t action) {
    MacConfigCmdV4 cmd{};
    cmd.v3.id_and_color = abi::cpu_to_le32(0u);
    cmd.v3.action       = abi::cpu_to_le32(action);
    cmd.v3.mac_type     = abi::cpu_to_le32(kFwMacTypeBssSta);
    __builtin_memcpy(cmd.v3.local_mld_addr, d->mac, 6);

    uint32_t f = kMacCfgFilterGrp | kMacCfgFilterBeacon | kMacCfgFilterCtrlMgmt;
    if (d->promisc_mgmt) f |= kMacCfgFilterPromisc | kMacCfgFilterBcastPrb;
    if (!d->radio_on) f = 0u;
    cmd.v3.filter_flags = abi::cpu_to_le32(f);

    cmd.v3.he_support      = 1u;
    cmd.v3.eht_support     = 1u;
    cmd.v3.client.is_assoc = d->associated ? 1u : 0u;
    cmd.v3.client.assoc_id = abi::cpu_to_le16(d->associated ? 1u : 0u);

    const uint16_t cid = make_cmd_id(kGrpMacConf, kMacCfgMacConfig);
    if (d->mld_mac_v4) {
        return d->trans.send_cmd(cid, &cmd, sizeof(MacConfigCmdV4));
    }
    if (d->trans.send_cmd(cid, &cmd.v3, sizeof(MacConfigCmdV3))) {
        return true;
    }
    if (d->trans.send_cmd(cid, &cmd, sizeof(MacConfigCmdV4))) {
        d->mld_mac_v4 = true;
        return true;
    }
    return false;
}

bool mld_send_link_cfg(MvmMldDev* d, uint32_t action, bool active, uint32_t modify_mask) {
    LinkConfigCmd cmd{};
    cmd.action  = abi::cpu_to_le32(action);
    cmd.link_id = abi::cpu_to_le32(0u);
    cmd.mac_id  = abi::cpu_to_le32(0u);
    cmd.phy_id  = abi::cpu_to_le32(action == kCtxtActionAdd ? kCtxtIdInvalid : 0u);
    __builtin_memcpy(cmd.local_link_addr, d->mac, 6);
    cmd.modify_mask = abi::cpu_to_le32(modify_mask);
    cmd.active      = abi::cpu_to_le32(active ? 1u : 0u);
    // Keep block_tx = 0 (since LINK_CONFIG_CMD v5+, byte 0 of the old v1 listen_lmac slot is block_tx)
    cmd.block_tx    = 0u;

    cmd.cck_rates  = abi::cpu_to_le32(0x0Fu);
    cmd.ofdm_rates = abi::cpu_to_le32(0x15u);
    cmd.qos_flags  = abi::cpu_to_le32(kMacQosFlgUpdateEdca);
    fill_default_edca(cmd.ac, true, d->chip->trans);
    cmd.bi            = abi::cpu_to_le32(100u);
    cmd.dtim_interval = abi::cpu_to_le32(d->associated ? 100u : 0u);

    if (nic_mac_valid(d->cur_bssid)) {
        __builtin_memcpy(cmd.ref_bssid_addr, d->cur_bssid, 6);
    }
    cmd.spec_link_id = 0u;

    return d->trans.send_cmd(make_cmd_id(kGrpMacConf, kMacCfgLinkConfig), &cmd, sizeof(cmd));
}

bool mld_send_sta_cfg(MvmMldDev* d, uint32_t sta_id, const uint8_t addr[6], uint32_t sta_type) {
    const uint16_t cid = make_cmd_id(kGrpMacConf, kMacCfgStaConfig);

    auto fill_v3 = [&]() -> StaConfigCmdV3 {
        StaConfigCmdV3 cmd{};
        cmd.sta_id       = abi::cpu_to_le32(sta_id);
        cmd.link_mask    = abi::cpu_to_le32(1u << 0);
        __builtin_memcpy(cmd.peer_mld_address, addr, 6);
        __builtin_memcpy(cmd.peer_link_address, addr, 6);
        cmd.station_type = abi::cpu_to_le32(sta_type);
        cmd.mimo         = abi::cpu_to_le32(popcount8(d->valid_rx_ant) > 1u ? 1u : 0u);
        __builtin_memset(cmd.pkt_ext, 7, sizeof(cmd.pkt_ext)); // IWL_HE_PKT_EXT_NONE
        return cmd;
    };

    auto fill_v2 = [&]() -> StaConfigCmdV2 {
        StaConfigCmdV2 cmd{};
        cmd.sta_id       = abi::cpu_to_le32(sta_id);
        cmd.link_id      = abi::cpu_to_le32(0u);
        __builtin_memcpy(cmd.peer_mld_address, addr, 6);
        __builtin_memcpy(cmd.peer_link_address, addr, 6);
        cmd.station_type = abi::cpu_to_le32(sta_type);
        cmd.mimo         = abi::cpu_to_le32(popcount8(d->valid_rx_ant) > 1u ? 1u : 0u);
        __builtin_memset(cmd.pkt_ext, 7, sizeof(cmd.pkt_ext)); // IWL_HE_PKT_EXT_NONE
        return cmd;
    };

    if (d->mld_sta_v3) {
        const StaConfigCmdV3 cmd3 = fill_v3();
        if (d->trans.send_cmd(cid, &cmd3, sizeof(cmd3))) return true;
        const StaConfigCmdV2 cmd2 = fill_v2();
        if (d->trans.send_cmd(cid, &cmd2, sizeof(cmd2))) {
            d->mld_sta_v3 = false;
            return true;
        }
        return false;
    }

    const StaConfigCmdV2 cmd2 = fill_v2();
    return d->trans.send_cmd(cid, &cmd2, sizeof(cmd2));
}

void mld_remove_sta(MvmMldDev* d, uint32_t sta_id) {
    MldRemoveStaCmd cmd{};
    cmd.sta_id = abi::cpu_to_le32(sta_id);
    (void)d->trans.send_cmd(make_cmd_id(kGrpMacConf, kMacCfgStaRemove), &cmd, sizeof(cmd));
}

// =========================================================================
// Unified Radio Context Bringup (MVM + MLD)
// =========================================================================
bool bringup_radio_contexts(MvmMldDev* d) {
    d->cur_freq_mhz = d->nvm_freq_count ? d->nvm_freqs[0] : kFreqs2Ghz[0];
    if (phy_ctxt_apply(d, d->cur_freq_mhz, kCtxtActionAdd)) {
        d->phy_added = true;
    }

    if (d->is_mld) {
        if (mld_send_mac_cfg(d, kCtxtActionAdd)) {
            d->mac_added = true;
        }
        if (mld_send_link_cfg(d, kCtxtActionAdd, false, 0u)) {
            d->link_added = true;
            if (mld_send_link_cfg(d, kCtxtActionModify, true,
                                  kLinkModifyActive | kLinkModifyRatesInfo | kLinkModifyQosParams)) {
                d->link_active = true;
            }
        }
        if (mld_send_sta_cfg(d, kStaIdBcast, kBcastMac, kMldStaTypeBcastMgmt)) {
            d->bcast_sta_added = true;
        }
        // Allocate txq[1] exclusively for broadcast/management STA; txq[2] is added per-AP in set_bssid()
        if (!configure_tx_queue_gen2_plus(d, 1u, 1u << kStaIdBcast, kTidMgmt)) {
            (void)configure_tx_queue_gen2_plus(d, 1u, 1u << kStaIdBcast, kTidNonQos);
        }
        return d->phy_added || d->mac_added;
    }

    if (d->chip->is_8265()) {
        if (!d->phy_added || !mvm_configure_tx_queue(d)) return false;
        d->mac_added = mvm_send_mac_ctx(d, kCtxtActionAdd);
        d->binding_added = d->mac_added && mvm_send_binding(d, kCtxtActionAdd);
        return d->binding_added && mvm_send_time_quota(d);
    }

    // MVM path (Gen 1/2/3)
    if (mvm_send_mac_ctx(d, kCtxtActionAdd)) {
        d->mac_added = true;
    }
    if (mvm_send_binding(d, kCtxtActionAdd)) {
        d->binding_added = true;
    }
    mvm_send_time_quota(d);
    // AX200 client mode uses one peer for management and data. A wildcard
    // station here captures the AP's RX traffic and prevents BA matching.
    if (d->chip->is_ax200()) return d->phy_added && d->mac_added && d->binding_added;
    if (mvm_add_sta(d, kStaIdBcast, kBcastMac, kMvmStaTypeGenPurpose, false)) {
        d->bcast_sta_added = true;
    }
    (void)mvm_configure_tx_queue(d);
    return d->phy_added || d->mac_added;
}

// =========================================================================
// WifiRadio Callbacks
// =========================================================================
bool mvm_mld_set_freq(void* ctx, uint16_t freq_mhz) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d || !d->chip) return false;
    const uint8_t ch = freq_to_channel(freq_mhz);
    if (ch == 0u) return false;
    if (freq_mhz >= 5925u && !d->chip->has_6ghz) return false;
    if (freq_mhz >= 4800u && freq_mhz < 5925u && !d->chip->has_5ghz) return false;

    if (d->nvm_freq_count) {
        size_t i = 0;
        while (i < d->nvm_freq_count && d->nvm_freqs[i] != freq_mhz) ++i;
        if (i == d->nvm_freq_count) return false;
    }
    const bool unassoc_scan = !d->chip->is_8265() && !d->associated && !nic_mac_valid(d->cur_bssid);
    if (freq_mhz == d->cur_freq_mhz && d->phy_added && d->ax.channel.width == 20 &&
        (!d->ac || d->ac->channel.width == 20)) {
        // Still start/refresh scan dwell Time Event when WifiSta starts scanning on the current channel
        if (unassoc_scan && d->radio_on && d->mac_added) {
            start_channel_protection(d, 180u);
        }
        return true;
    }

    const bool band_changed = (freq_to_fw_band(freq_mhz) != freq_to_fw_band(d->cur_freq_mhz));
    const uint32_t action = d->phy_added ? kCtxtActionModify : kCtxtActionAdd;
    if (!phy_ctxt_apply(d, freq_mhz, action)) {
        // CDB firmware may require remove + re-add across band switches
        if (!(d->phy_added && band_changed &&
              phy_ctxt_apply(d, d->cur_freq_mhz, kCtxtActionRemove) &&
              phy_ctxt_apply(d, freq_mhz, kCtxtActionAdd))) {
            return false;
        }
    }

    d->phy_added = true;
    if (d->ac) d->ac->channel = {};
    d->ax.channel = {};
    d->cur_freq_mhz = freq_mhz;

    if (d->is_mld && d->link_added && band_changed) {
        (void)mld_send_link_cfg(d, kCtxtActionModify, d->radio_on, kLinkModifyRatesInfo);
    }

    if (unassoc_scan && d->radio_on && d->mac_added) {
        // Keep radio awake ~180 TU on newly tuned channel so firmware receives Beacons & Probe Responses
        start_channel_protection(d, 180u);
    } else if (d->associated && band_changed && d->ap_sta_added) {
        // Refresh rate table when switching bands (e.g. CCK is disallowed on 5/6 GHz)
        d->rate_scale_ready = (d->chip->trans == TransGen::kGen1)
                                  ? mvm_send_lq_cmd(d, kStaIdAp)
                                  : send_tlc_config(d, kStaIdAp);
    }
    return true;
}

void mvm_mld_set_bssid(void* ctx, const uint8_t bssid[6]) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d || !bssid) return;

    d->aid = 0;
    d->timing = {};
    const bool valid = nic_mac_valid(bssid);
    if (!valid) {
        // WifiSta queues DEAUTH immediately before clearing the BSSID.
        // Give the data queue a bounded chance to finish before removing its station.
        if (d->ac && d->ap_sta_added) {
            auto& tr = d->trans;
            const auto& q = tr.txq[1];
            for (unsigned ms = 0; ms < 50 && tr.fw_alive && q.read_ptr != q.write_ptr; ++ms) {
                RxPacket pkt{};
                for (unsigned i = 0; i < kRxRingCount && tr.pop_rx(pkt); ++i) {
                    handle_notif(d, pkt);
                    tr.repost_rx(pkt.slot);
                }
                if (q.read_ptr != q.write_ptr) usr::sleep_ms(*tr.ring, 1);
            }
        }
        // Teardown AP STA & per-STA TXQ (entering disconnect or scan)
        d->associated = false;
        d->rate_scale_ready = false;
        stop_channel_protection(d);
        __builtin_memset(d->cur_bssid, 0, 6);

        if (d->chip->trans >= TransGen::kGen2 && d->ap_txq_ready) {
            remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kTidNonQos);
            if (d->chip->is_ax200()) remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kAxMgmtTid);
            d->ap_txq_ready = false;
        }
        if (d->ap_sta_added) {
            if (d->is_mld) {
                mld_remove_sta(d, kStaIdAp);
            } else {
                mvm_remove_sta(d, kStaIdAp);
            }
            d->ap_sta_added = false;
        }

        if (d->is_mld) {
            if (d->mac_added) (void)mld_send_mac_cfg(d, kCtxtActionModify);
            if (d->link_added) {
                (void)mld_send_link_cfg(d, kCtxtActionModify, d->radio_on, kLinkModifyRatesInfo);
            }
        } else {
            if (d->mac_added) (void)mvm_send_mac_ctx(d, kCtxtActionModify);
        }
        return;
    }

    // Reconnecting/roaming to a different AP: cleanly remove previous AP TXQ & STA first
    const bool bssid_changed = (__builtin_memcmp(d->cur_bssid, bssid, 6) != 0);
    if (bssid_changed && d->ap_txq_ready && d->chip->trans >= TransGen::kGen2) {
        remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kTidNonQos);
        if (d->chip->is_ax200()) remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kAxMgmtTid);
        d->ap_txq_ready = false;
    }
    if (bssid_changed && d->ap_sta_added) {
        if (d->is_mld) {
            mld_remove_sta(d, kStaIdAp);
        } else {
            mvm_remove_sta(d, kStaIdAp);
        }
        d->ap_sta_added = false;
    }

    d->ax.phy = wifi::Phy::Legacy;
    __builtin_memcpy(d->cur_bssid, bssid, 6);
    d->associated = false;
    d->rate_scale_ready = false;

    if (d->is_mld) {
        if (d->mac_added) (void)mld_send_mac_cfg(d, kCtxtActionModify);
        if (d->link_added) {
            d->link_active = d->radio_on;
            (void)mld_send_link_cfg(d, kCtxtActionModify, d->radio_on,
                                    kLinkModifyActive | kLinkModifyRatesInfo | kLinkModifyQosParams);
        }
        if (mld_send_sta_cfg(d, kStaIdAp, bssid, kMldStaTypePeer)) {
            d->ap_sta_added = true;
        }
    } else {
        if (d->mac_added) (void)mvm_send_mac_ctx(d, kCtxtActionModify);
        if (mvm_add_sta(d, kStaIdAp, bssid, kMvmStaTypeLink, d->ap_sta_added)) {
            d->ap_sta_added = true;
        }
    }

    // On Gen 2/3/4, dynamically allocate per-STA AP queue on txq[2]
    if (d->chip->trans >= TransGen::kGen2 && d->ap_sta_added && !d->ap_txq_ready) {
        if (d->chip->is_ax200() && !configure_tx_queue_gen2_plus(d, 1u, 1u << kStaIdAp, kAxMgmtTid)) return;
        d->ap_txq_ready = configure_tx_queue_gen2_plus(d, 2u, 1u << kStaIdAp, kTidNonQos);
        if (!d->ap_txq_ready && d->chip->is_ax200()) remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kAxMgmtTid);
    }

    if (d->ac) {
        if (d->ap_sta_added) mvm_start_time_event(d, 900u, 0u);
        return;
    }

    // Protect Auth / Assoc / 4-way handshake for ~2.5s so firmware stays awake on-channel
    start_channel_protection(d, 2500u);
}

void mvm_mld_set_filter(void* ctx, bool promisc_mgmt) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d) return;
    // WifiSta selects the filter before AUTH. No association ID has been
    // negotiated yet, so wait for the response AID and the next TIM beacon.
    if (d->ac || d->chip->mvm_aggregation) return;
    d->promisc_mgmt = promisc_mgmt;

    const bool have_bssid = nic_mac_valid(d->cur_bssid);
    if (!promisc_mgmt && have_bssid) {
        // Transition into associated state with full multi-rate scaling
        d->associated = true;
        if (d->is_mld) {
            if (d->mac_added) (void)mld_send_mac_cfg(d, kCtxtActionModify);
            if (d->link_added) {
                d->link_active = d->radio_on;
                (void)mld_send_link_cfg(d, kCtxtActionModify, d->radio_on,
                                        kLinkModifyActive | kLinkModifyRatesInfo | kLinkModifyQosParams);
            }
            if (d->ap_sta_added) {
                d->rate_scale_ready = send_tlc_config(d, kStaIdAp);
            }
        } else {
            if (d->mac_added) (void)mvm_send_mac_ctx(d, kCtxtActionModify);
            mvm_send_time_quota(d);
            if (d->ap_sta_added) {
                d->rate_scale_ready = (d->chip->trans == TransGen::kGen1)
                                          ? mvm_send_lq_cmd(d, kStaIdAp)
                                          : send_tlc_config(d, kStaIdAp);
            }
        }
        // MAC/Link is now associated & scheduled via quota/active link; stop temporary assoc TE
        stop_channel_protection(d);
        return;
    }

    if (promisc_mgmt && !have_bssid) {
        d->associated = false;
        d->rate_scale_ready = false;
    }

    if (!d->mac_added) return;
    if (d->is_mld) {
        (void)mld_send_mac_cfg(d, kCtxtActionModify);
    } else {
        (void)mvm_send_mac_ctx(d, kCtxtActionModify);
    }
}

bool mvm_mld_set_radio(void* ctx, bool on) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d) return false;
    d->radio_on = on;
    if (d->is_mld) {
        if (d->link_added) {
            d->link_active = on;
            (void)mld_send_link_cfg(d, kCtxtActionModify, on, kLinkModifyActive);
        }
        if (d->mac_added) (void)mld_send_mac_cfg(d, kCtxtActionModify);
        return true;
    }
    if (d->mac_added) (void)mvm_send_mac_ctx(d, kCtxtActionModify);
    return true;
}

bool program_gen1_rates(MvmMldDev* d) {
    auto& ac = *d->ac;
    const unsigned mcs = ac.rate.index;
    if (ac.programmed == mcs) return true;
    // Install the first table before TX. Subsequent Gen 1 updates can use
    // the old table until the new one takes effect. Leave MPDUs in the
    // normal RX path and coalesce changes while one update is in flight.
    const bool async = d->chip->uses_split_init() && ac.programmed != 0xff;
    const auto& q = d->trans.txq[0];
    if (async && q.read_ptr != q.write_ptr) return true;
    LqCmd cmd{};
    cmd.single_stream_ant_msk = ac.single_ant;
    cmd.dual_stream_ant_msk = d->valid_tx_ant & 3;
    cmd.agg_time_limit = abi::cpu_to_le16(4000);
    cmd.agg_disable_start_th = 3;
    cmd.agg_frame_cnt_limit = ac.limit;
    for (unsigned i = 0; i < 16; ++i) {
        const unsigned step = i / 3;
        if (step <= mcs && mcs - step >= 8) ++cmd.mimo_delim;
        const uint32_t basic = (ac.single_ant << 14) | ac8265::kPlcp[ac.base_rate];
        cmd.rs_table[i] = abi::cpu_to_le32(step <= mcs ? ac.word(mcs - step) : basic);
    }
    if (!d->trans.send_cmd(kCmdLq, &cmd, sizeof(cmd), nullptr, nullptr, 500u, async)) return false;
    ac.programmed = mcs;
    return true;
}

void kick_gen1(void* ctx) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d->trans.fw_alive || !d->ac->dirty) return;
    auto& q = d->trans.txq[2];
    nic_dma_wmb();
    w32(d->trans.mmio, kHbusTargWptr, (q.hw_qid << 8) | q.write_ptr);
    d->ac->dirty = false;
}

bool configure_gen1_ba(void* ctx, bool tx, uint16_t ssn, unsigned win) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d->ac || !d->ap_sta_added || !d->trans.fw_alive) return false;
    const auto& ba = d->ac->ba;
    if (win > (tx ? ba.tx_window : ba.capacity())) return false;
    auto& ac = *d->ac;
    auto& tr = d->trans;
    // v7 shares the fields used here through tfd_queue_msk, but lacks rx_ba_window.
    static_assert(offsetof(AddStaCmdV10, rx_ba_window) == sizeof(AddStaCmdV7));
    const auto sta_size = d->chip->is_7260() ? sizeof(AddStaCmdV7) : sizeof(AddStaCmdV10);
    AddStaCmdV10 sta{};
    sta.add_modify = kStaModeModify;
    if (!tx) {
        sta.modify_mask = win ? 8 : 16; // add/remove immediate BA, TID zero
        sta.add_immediate_ba_ssn = abi::cpu_to_le16(ssn);
        sta.rx_ba_window = abi::cpu_to_le16(win);
        return tr.send_cmd(kCmdAddSta, &sta, sta_size);
    }
    auto& q = tr.txq[2];
    ScdTxqCfgCmd cfg{};
    cfg.scd_queue = q.hw_qid;
    if (win) {
        ac.limit = win;
        ac.programmed = 0xff;
        q.read_ptr = q.write_ptr = ssn & 255u;
        w32(tr.mmio, kHbusTargWptr, (q.hw_qid << 8) | q.write_ptr);
        cfg.action = kScdCfgEnableQueue;
        cfg.aggregate = 1;
        cfg.tx_fifo = kMvmTxFifoBe;
        cfg.window = win;
        cfg.ssn = abi::cpu_to_le16(ssn);
        if (!tr.send_cmd(kCmdScdQueueCfg, &cfg, sizeof(cfg))) return false;
    } else {
        kick_gen1(d);
        for (unsigned ms = 0; ms < 250 && tr.fw_alive && q.read_ptr != q.write_ptr; ++ms) {
            RxPacket pkt{};
            for (unsigned i = 0; i < kRxRingCount && tr.pop_rx(pkt); ++i) {
                handle_notif(d, pkt);
                tr.repost_rx(pkt.slot);
            }
            if (q.read_ptr != q.write_ptr) usr::sleep_ms(*tr.ring, 1);
        }
    }
    // API 36 requires the queue to remain mapped until SCD disable.
    sta.modify_mask = 0x82;
    sta.tid_disable_tx = abi::cpu_to_le16(win ? 0xfffe : 0xffff);
    sta.tfd_queue_msk = abi::cpu_to_le32((1u << tr.txq[1].hw_qid) | (1u << q.hw_qid));
    // The station flags constrain our transmissions to the peer's RX limits.
    const auto& ch = ac.channel;
    const unsigned exponent = ac.phy == wifi::Phy::Vht ? ch.vht_ampdu_exponent : ch.ampdu_exponent;
    const unsigned flags = (ch.mpdu_spacing << 23) | ((exponent < 3 ? exponent : 3u) << 19);
    sta.station_flags = abi::cpu_to_le32(flags);
    sta.station_flags_msk = abi::cpu_to_le32((7u << 23) | (7u << 19));
    uint8_t status[4]{};
    uint32_t len = sizeof(status);
    const bool ok = d->chip->is_7260()
        ? tr.send_cmd(kCmdAddSta, &sta, sta_size, status, &len) && len == sizeof(status) && status[0] == 1
        : tr.send_cmd(kCmdAddSta, &sta, sta_size);
    if (win && ok) return true;
    cfg = {};
    cfg.scd_queue = q.hw_qid;
    return tr.send_cmd(kCmdScdQueueCfg, &cfg, sizeof(cfg)) && ok;
}

bool mvm_mld_tx_80211(void* ctx, const uint8_t* frame, size_t len, bool is_mgmt, const uint8_t* tk) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d || !d->radio_on || !frame || len < 16u || len > d->trans.txq[2].stride - 64u) return false;

    const uint16_t fc = abi::rd_le16(frame);
    const size_t mac_hdr_len = wifi::ieee80211_hdr_len(fc);
    if (len < mac_hdr_len) return false;

    const bool is_bcast = (frame[4] & 1u) != 0u;
    const bool have_bssid = nic_mac_valid(d->cur_bssid);
    const bool is_ap_unicast = (!is_bcast && have_bssid);
    // Wait for ADD_STA before sending to the selected AP.
    if (d->ac && (!d->ap_sta_added || __builtin_memcmp(frame + 4, d->cur_bssid, 6))) return false;
    const bool ax = d->chip->is_ax200() && d->chip->mvm_aggregation;
    const bool use_data_rate = !is_mgmt && is_ap_unicast && (d->associated || (ax && d->aid));
    const bool use_fw_rs = use_data_rate && !d->ac && d->rate_scale_ready && (!ax || (fc & 0x80u));

    const bool qos = d->ac && !is_mgmt && (fc & 0x80u);
    const bool aggregate = qos && d->ac->ba.tx;
    const bool per_sta = d->chip->trans >= TransGen::kGen2 && is_ap_unicast && d->ap_txq_ready;
    // Passive scan has no transmit queue until the AP station exists.
    if (d->chip->is_ax200() && !per_sta) return false;
    const bool ax_data = d->chip->is_ax200() && !is_mgmt && (fc & 0x80u);
    const uint32_t txq_idx = (aggregate || (per_sta && (!d->chip->is_ax200() || ax_data))) ? 2u : 1u;
    uint32_t rate_n_flags = use_fw_rs
                                      ? 0u
                                      : make_tx_rate_n_flags(*d->chip, d->cur_freq_mhz,
                                                             d->valid_tx_ant, use_data_rate);
    if (ax_data && use_data_rate && !use_fw_rs && d->ax.phy != wifi::Phy::Legacy) {
        const unsigned i = d->ax.rate.index;
        rate_n_flags = ((d->ax.phy == wifi::Phy::Vht ? 3u : 2u) << 8) |
                       (i < 8 ? i : 16 + i - 4) | (ac8265::width_code(d->ax.channel.width) << 11) |
                       ((i < 8 ? (d->valid_tx_ant & -d->valid_tx_ant) : 3u) << 14);
        d->ax.sent[d->trans.txq[txq_idx].write_ptr % kTxRingCount] = i;
    }
    uint32_t offload_assist = static_cast<uint32_t>((mac_hdr_len / 2u) << kTxOffldMhSizeShift);
    // An A-MSDU immediately follows the QoS header. Pad ordinary QoS data
    // to a dword boundary and tell the firmware to skip those two bytes.
    if (ax_data && mac_hdr_len == 26) offload_assist |= (frame[24] & 0x80) ? 1u << 14 : 1u << 13;

    bool ok = false;
    if (d->chip->trans == TransGen::kGen1) {
        // Gen 1 (7000/8000/9000): iwl_tx_cmd_v6_params
        TxCmdV6Params hdr{};
        hdr.len            = abi::cpu_to_le16(static_cast<uint16_t>(len));
        hdr.offload_assist = abi::cpu_to_le16(static_cast<uint16_t>(offload_assist));
        uint32_t tx_flags  = is_bcast ? 0u : kTxCmdFlgAck;
        if (use_fw_rs) tx_flags |= kTxCmdFlgStaRate;
        hdr.tx_flags           = abi::cpu_to_le32(tx_flags);
        hdr.rate_n_flags       = abi::cpu_to_le32(rate_n_flags);
        hdr.sta_id             = (is_ap_unicast && d->ap_sta_added) ? kStaIdAp : kStaIdBcast;
        hdr.sec_ctl            = 0u; // Software crypto in WifiSta
        hdr.initial_rate_index = 0u;
        hdr.life_time          = abi::cpu_to_le32(kTxCmdLifeTimeInf);
        hdr.rts_retry_limit    = 60u;
        hdr.data_retry_limit   = is_mgmt ? 7u : 15u;
        hdr.tid_tspec          = is_mgmt ? kTidMgmt : kTidNonQos;
        hdr.pm_frame_timeout   = abi::cpu_to_le16(is_mgmt ? 2u : 0u);
        if (d->ac) {
            auto& ac = *d->ac;
            auto& q = d->trans.txq[txq_idx];
            if (aggregate) {
                if (uint8_t(q.write_ptr - q.read_ptr) >= ac.limit ||
                    uint8_t(abi::rd_le16(frame + 22) >> 4) != q.write_ptr) return false;
                if (!ac.dirty && !program_gen1_rates(d)) return false;
                tx_flags |= kTxCmdFlgStaRate;
                if (d->chip->is_8265()) tx_flags |= 1u << 19;
            }
            if (qos) tx_flags |= 1u << 20;
            const bool basic = is_mgmt || (!qos && ac.phy != wifi::Phy::Legacy);
            const uint8_t selected = basic ? ac.base_rate : aggregate ? ac.programmed : ac.rate.index;
            const uint32_t code = qos ? ac.word(selected) : (ac.single_ant << 14) | ac8265::kPlcp[selected];
            ac.sent[txq_idx - 1][q.write_ptr % kTxRingCount] = basic ? 0xff : selected;
            hdr.rate_n_flags = abi::cpu_to_le32(code);
            hdr.tx_flags = abi::cpu_to_le32(tx_flags);
            hdr.offload_assist = 0;
            hdr.rts_retry_limit = hdr.data_retry_limit = 7;
            hdr.tid_tspec = 0;
            hdr.pm_frame_timeout = abi::cpu_to_le16(is_mgmt ? 3u : 0u);
        }
        if (tk) {
            hdr.sec_ctl = kTxSecCcmp;
            __builtin_memcpy(hdr.key, tk, sizeof(hdr.key));
        }
        ok = d->trans.send_tx_frame(&hdr, sizeof(hdr), frame, static_cast<uint32_t>(len), txq_idx);
    } else if (d->chip->trans == TransGen::kGen2) {
        // Gen 2 (22000/AX200): iwl_tx_cmd_v9
        TxCmdGen2 hdr{};
        hdr.len            = abi::cpu_to_le16(static_cast<uint16_t>(len));
        hdr.offload_assist = abi::cpu_to_le16(static_cast<uint16_t>(offload_assist));
        uint32_t flags     = tk ? 0u : static_cast<uint32_t>(kTxCmdFlagsEncDis);
        if (!use_fw_rs) flags |= kTxCmdFlagsCmdRate;
        if (is_mgmt) flags |= kTxCmdFlagsHighPri;
        hdr.flags          = abi::cpu_to_le32(flags);
        hdr.rate_n_flags   = abi::cpu_to_le32(rate_n_flags);
        ok = d->trans.send_tx_frame(&hdr, sizeof(hdr), frame, static_cast<uint32_t>(len), txq_idx);
    } else {
        // Gen 3 (AX210/AX211/AX411) & Gen 4 (BE200/BE201/BE202): iwl_tx_cmd
        TxCmdGen3 hdr{};
        hdr.len            = abi::cpu_to_le16(static_cast<uint16_t>(len));
        uint16_t flags     = kTxCmdFlagsEncDis;
        if (!use_fw_rs) flags |= kTxCmdFlagsCmdRate;
        if (is_mgmt) flags |= kTxCmdFlagsHighPri;
        hdr.flags          = abi::cpu_to_le16(flags);
        hdr.offload_assist = abi::cpu_to_le32(offload_assist);
        hdr.rate_n_flags   = abi::cpu_to_le32(rate_n_flags);
        ok = d->trans.send_tx_frame(&hdr, sizeof(hdr), frame, static_cast<uint32_t>(len), txq_idx);
    }

    if (ok && aggregate) d->ac->dirty = true;
    if (ok && tk) ++d->hw_tx;
    if (ok) ++d->tx_sub;
    return ok;
}

bool mvm_mld_rx_has_pending(void* ctx) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    return d && d->trans.rx_has_pending();
}

bool decode_rx_mpdu(MvmMldDev* d, const RxPacket& pkt,
                    const uint8_t** frame_out, uint32_t* len_out, int16_t* rssi_out) {
    if (!pkt.payload || pkt.payload_len < sizeof(RxMpduResStart) + 16u) return false;

    const bool use_legacy = (d->chip->trans == TransGen::kGen1) &&
                            (d->seen_rx_phy || !d->chip->use_tfh);

    if (use_legacy) {
        // 7000/8000 legacy REPLY_RX_MPDU_CMD: RxMpduResStart (4B) + frame + trailing le32 status
        const uint32_t byte_cnt = abi::rd_le16(pkt.payload);
        if (byte_cnt < 16u || sizeof(RxMpduResStart) + byte_cnt + 4u > pkt.payload_len) {
            return false;
        }
        const uint32_t status = abi::rd_le32(pkt.payload + sizeof(RxMpduResStart) + byte_cnt);
        d->rx_status = status;
        if ((status & (kRxStatusCrcOk | kRxStatusOverrunOk)) != (kRxStatusCrcOk | kRxStatusOverrunOk)) {
            return false;
        }
        *frame_out = pkt.payload + sizeof(RxMpduResStart);
        const auto* frame = *frame_out;
        if (d->ac && (d->ac->pending_rx & ((1u << 26) | (1u << 8))) &&
            (frame[0] & 12) == 8 && !__builtin_memcmp(frame + 4, d->mac, 6) &&
            !__builtin_memcmp(frame + 10, d->cur_bssid, 6)) {
            d->ac->fw_rx = d->ac->pending_rx;
            if (((d->ac->fw_rx >> 11) & 3) == 2) ++d->ac->rx80;
        }
        *len_out   = byte_cnt;
        *rssi_out  = d->last_phy_rssi;
        return true;
    }

    // Modern MQ RX: 9000 & Gen 2 (v1 = 48B), Gen 3 & Gen 4 (v3 = 64B)
    const bool use_v3 = (d->chip->trans >= TransGen::kGen3);
    const size_t desc_size = use_v3 ? sizeof(RxMpduDescV3) : sizeof(RxMpduDescV1);
    if (pkt.payload_len < desc_size + 16u) return false;

    const uint32_t mpdu_len  = abi::rd_le16(pkt.payload + 0u);
    const uint8_t mac_flags1 = pkt.payload[2u];
    const uint8_t mac_flags2 = pkt.payload[3u];
    const uint32_t status    = abi::rd_le32(pkt.payload + 12u);
    d->rx_status = status;

    if ((status & (kRxStatusCrcOk | kRxStatusOverrunOk)) != (kRxStatusCrcOk | kRxStatusOverrunOk)) {
        return false;
    }
    if (mpdu_len < 16u || desc_size + mpdu_len > pkt.payload_len) return false;

    const size_t energy_off = use_v3 ? offsetof(RxMpduDescV3, energy_a) : offsetof(RxMpduDescV1, energy_a);
    const int16_t rssi = decode_rssi_dbm(pkt.payload[energy_off], pkt.payload[energy_off + 1u]);

    const uint8_t* raw = pkt.payload + desc_size;
    const uint16_t fc = abi::rd_le16(raw);
    // MQ inserts alignment padding after the IV of a decrypted frame.
    const size_t hdrlen = wifi::ieee80211_hdr_len(fc) +
                          (d->ccmp_key && ccmp_verified(status) ? 8u : 0u);
    const uint32_t pad_len = (mac_flags2 & kRxMflg2Pad) ? 2u : 0u;
    const uint32_t mic_crc_len = static_cast<uint32_t>((mac_flags1 & kRxMflg1MicCrcMask) >> 3);

    if (mpdu_len < hdrlen + pad_len) return false;
    uint32_t out_len = mpdu_len - pad_len;
    if (mic_crc_len <= 12u && out_len >= hdrlen + mic_crc_len) {
        out_len -= mic_crc_len;
    }
    if (out_len < 16u || out_len > kRxBufSize) return false;

    if (pad_len != 0u) {
        // Remove the alignment pad while retaining the replay counter.
        __builtin_memcpy(d->rx_unpad_buf, raw, hdrlen);
        const uint32_t tail = out_len - static_cast<uint32_t>(hdrlen);
        if (tail > 0u) {
            __builtin_memcpy(d->rx_unpad_buf + hdrlen, raw + hdrlen + pad_len, tail);
        }
        *frame_out = d->rx_unpad_buf;
    } else {
        *frame_out = raw;
    }
    *len_out  = out_len;
    *rssi_out = rssi;
    return true;
}

bool mvm_mld_rx_80211(void* ctx, const uint8_t** frame_out, uint32_t* len_out,
                      int16_t* rssi_dbm_out, uint32_t* token_out) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d) return false;

    for (uint32_t tries = 0; tries < d->trans.rx_count; ++tries) {
        RxPacket pkt{};
        if (!d->trans.pop_rx(pkt)) return false;

        if (pkt.group_id == kGrpLegacy && pkt.cmd_id == kCmdRxMpdu) {
            if (decode_rx_mpdu(d, pkt, frame_out, len_out, rssi_dbm_out)) {
                if (d->aid && !d->associated && *len_out >= 36 &&
                    (*frame_out)[0] == 0x80 && !__builtin_memcmp(*frame_out + 16, d->cur_bssid, 6)) {
                    const auto* b = *frame_out;
                    for (size_t i = 36; i + 2 <= *len_out; i += 2 + b[i+1]) {
                        if (i + 2 + b[i+1] > *len_out) break;
                        if (b[i] != 5 || b[i+1] < 4 || !b[i+3]) continue;
                        const uint32_t interval = abi::rd_le16(b + 32);
                        if (!interval || b[i+2] >= b[i+3]) break;
                        const uint32_t delta = interval * b[i+2] * 1024u;
                        const uint32_t gp2 = d->ac ? d->rx_gp2 : abi::rd_le32(pkt.payload + offsetof(RxMpduDescV1, gp2_on_air_rise));
                        auto& t = d->timing;
                        t.bi = abi::cpu_to_le32(interval);
                        t.dtim_interval = abi::cpu_to_le32(interval * b[i+3]);
                        t.dtim_time = abi::cpu_to_le32(gp2 + delta);
                        t.dtim_tsf = abi::cpu_to_le64(abi::rd_le64(b + 24) + delta);
                        t.assoc_beacon_arrive_time = abi::cpu_to_le32(gp2);
                        t.assoc_id = abi::cpu_to_le32(d->aid);
                        t.listen_interval = abi::cpu_to_le32(1);
                        t.is_assoc = abi::cpu_to_le32(1);
                        break;
                    }
                }
                ++d->rx_ok;
                *token_out = pkt.slot;
                return true;
            }
            // WifiSta consumes management and data, not short CTS/ACK frames.
            if (d->chip->uses_split_init() && pkt.gen1_short_control()) {
                ++d->rx_control;
                d->trans.repost_rx(pkt.slot);
                continue;
            }
            ++d->rx_err;
            d->trans.repost_rx(pkt.slot);
            continue;
        }

        handle_notif(d, pkt);
        d->trans.repost_rx(pkt.slot);
    }
    return false;
}

void mvm_mld_rx_repost(void* ctx, uint32_t token) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d) return;
    d->trans.repost_rx(token);
    // Return the beacon buffer before submitting a synchronous command.
    if (d->timing.is_assoc && !d->associated) {
        d->associated = true;
        if (!mvm_send_mac_ctx(d, kCtxtActionModify)) d->associated = false;
        else if (!d->ac) stop_channel_protection(d);
    }
}

void mvm_mld_ack_irq(void* ctx) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (d) d->trans.ack_irq();
}

void mvm_mld_tx_poll(void* ctx) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (d) d->trans.tx_poll();
}

void mvm_mld_diag(void* ctx, char* buf, size_t max_len) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d || max_len < 32u) return;
    size_t n = 0;
    auto app_s = [&](const char* s) {
        while (*s && n + 1u < max_len) buf[n++] = *s++;
    };
    auto app_u = [&](uint32_t v) {
        char tmp[12];
        size_t k = 0;
        do {
            tmp[k++] = static_cast<char>('0' + (v % 10u));
            v /= 10u;
        } while (v);
        while (k && n + 1u < max_len) buf[n++] = tmp[--k];
    };

    app_s(d->is_mld ? "iwlmld" : "iwlmvm");
    if (d->ccmp_key || d->hw_tx) {
        app_s(" ccmp_tx="); app_u(d->hw_tx);
        app_s(" ccmp_rx="); app_u(d->hw_rx);
        app_s(" bad="); app_u(d->rejected);
        app_s(" sw="); app_u(d->software);
    }
    if (d->ac && d->ac->phy != wifi::Phy::Legacy && d->ap_sta_added) {
        auto show = [&](const char* label, uint32_t rate) {
            if (!rate) return;
            app_s(label);
            app_s((rate & (1u << 26)) ? "V" : "H");
            app_u(20u << ((rate >> 11) & 3));
            app_s("x"); app_u(1 + ((rate >> ((rate & (1u << 26)) ? 4 : 3)) & 3));
            app_s("/"); app_u(rate & ((rate & (1u << 26)) ? 15 : 7));
        };
        show(" txphy=", d->ac->fw_tx);
        show(" rxphy=", d->ac->fw_rx);
        app_s(" cmd="); app_u(d->trans.cmd_ok); app_s("/"); app_u(d->trans.cmd_err);
        app_s(" rx80="); app_u(d->ac->rx80);
        app_s(" rxerr="); app_u(d->rx_err);
        app_s(" ctl="); app_u(d->rx_control);
        buf[n] = '\0';
        return;
    }
    app_s(" g"); app_u(static_cast<uint32_t>(d->chip->trans));
    app_s(" api="); app_u(d->fw_api_ver);
    app_s(" rx="); app_u(d->rx_ok); app_s("/"); app_u(d->rx_err);
    if (d->rx_control) { app_s(" ctl="); app_u(d->rx_control); }
    app_s(" tx="); app_u(d->tx_sub); app_s("/"); app_u(d->tx_done);
    app_s(" cmd="); app_u(d->trans.cmd_ok); app_s("/"); app_u(d->trans.cmd_err);
    app_s(" irq="); app_u(d->trans.irq_count);
    app_s(" ch="); app_u(freq_to_channel(d->cur_freq_mhz));
    if (d->associated) app_s(" assoc");
    if (d->rate_scale_ready) app_s(" rs");
    if (d->ap_txq_ready) { app_s(" q2="); app_u(d->trans.txq[2].hw_qid); }
    if (d->trans.rf_killed) app_s(" rfkill");
    buf[n] = '\0';
}

void mvm_mld_stop(void* ctx) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d) return;
    stop_channel_protection(d);
    if (d->chip && d->chip->trans >= TransGen::kGen2 && d->ap_txq_ready) {
        remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kTidNonQos);
        if (d->chip->is_ax200()) remove_tx_queue_gen2_plus(d, 1u << kStaIdAp, kAxMgmtTid);
        d->ap_txq_ready = false;
    }
    if (d->is_mld && d->link_active) {
        (void)mld_send_link_cfg(d, kCtxtActionModify, false, kLinkModifyActive);
        d->link_active = false;
    }
    d->trans.stop();
}

void mvm_mld_destroy(void* ctx) {
    auto* d = static_cast<MvmMldDev*>(ctx);
    if (!d) return;
    d->~MvmMldDev();
    usr::free(d);
}

} // namespace

// =========================================================================
// Public Probe Entry Point: net::iwl::probe_mvm_mld
// =========================================================================
static NicDev* start_mvm(abi::IoRing&, const ChipInfo&, uint32_t, uintptr_t, uint32_t, wifi::WifiRadio*);

NicDev* probe_mvm_mld(abi::IoRing& ring, const abi::PciDevInfo& pinfo, const ChipInfo& chip) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio) return nullptr;

    usr::init_heap(&ring);

    const uint32_t bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    usr::pci_dma_on(ring, bdf);
    (void)usr::pci_clear_no_snoop(ring, bdf);

    return start_mvm(ring, chip, bdf, mmio, pinfo.irq, nullptr);
}

static NicDev* start_mvm(abi::IoRing& ring, const ChipInfo& chip, uint32_t bdf, uintptr_t mmio,
                         uint32_t irq, wifi::WifiRadio* replace) {
    auto* d = static_cast<MvmMldDev*>(usr::malloc(sizeof(MvmMldDev)));
    if (!d) return nullptr;
    new (d) MvmMldDev{};

    // Temporary NicDev for pre-wifi_create_nic DMA allocations (transferred on success, freed on error)
    auto* tmp_nic = static_cast<NicDev*>(usr::malloc(sizeof(NicDev)));
    if (!tmp_nic) {
        d->~MvmMldDev();
        usr::free(d);
        return nullptr;
    }
    new (tmp_nic) NicDev{};

    NicDev* registered = replace ? static_cast<MvmMldDev*>(replace->ctx)->trans.nic : nullptr;
    bool apm_started = false;
    auto fail_cleanup = [&]() -> NicDev* {
        if (apm_started && !d->trans.stop()) {
            // Quarantine this attempt's mappings until the next confirmed
            // bus-master stop. Do not return live DMA to another device.
            if (registered && !registered->dma) registered->dma = tmp_nic->dma;
            tmp_nic->dma = nullptr;
        }
        nic_free(tmp_nic);
        d->~MvmMldDev();
        usr::free(d);
        return nullptr;
    };

    d->chip   = &chip;
    if (chip.is_8265() || chip.is_ax200()) d->promisc_mgmt = false;
    d->is_mld = (chip.family == Family::kMld);

    d->trans.ring         = &ring;
    d->trans.nic          = tmp_nic;
    d->trans.chip         = &chip;
    d->trans.mmio         = mmio;
    d->trans.bdf          = bdf;
    d->trans.irq          = irq;
    d->trans.watch_fw     = chip.is_7260() || chip.is_8265() || chip.is_ax200();
    d->trans.wide_cmd     = (chip.trans >= TransGen::kGen2 || chip.family == Family::kMld);
    d->trans.on_notif     = mvm_on_notif;
    d->trans.on_notif_ctx = d;

    // Power up NIC first so CSR_HW_REV & CSR_HW_RF_ID are populated for CNVi firmware selection
    if (!d->trans.apm_init()) {
        usr::KlogLine(ring).s("iwlwifi: apm_init failed for ").s(chip.name);
        return fail_cleanup();
    }
    apm_started = true;

    // Load exact .ucode (and optional .pnvm on Gen 3/4) for this silicon step + CNVi RF module
    FwImage fw{};
    if (!load_iwl_firmware(ring, chip, fw, d->trans.hw_rev, d->trans.hw_rf_id)) {
        usr::KlogLine(ring).s("iwlwifi: firmware load failed for ").s(chip.name);
        return fail_cleanup();
    }
    d->fw_ucode_ver   = fw.ucode_ver;
    d->fw_api_ver     = fw.api_ver;
    if (chip.is_ax200()) {
        d->dynamic_quota = fw.dynamic_quota;
        d->use_scd_cfg_v3 = fw.scd_queue_ver >= 3;
        d->phy_context_ver = fw.phy_context_ver;
    }
    d->fw_phy_cfg     = fw.phy_cfg;
    d->trans.wide_cmd = (chip.trans >= TransGen::kGen2 || chip.family == Family::kMld || fw.uses_wide_cmd);

    // Initial PRPH/OTP MAC attempt (may succeed immediately on Gen 2/3/4)
    if (!chip.uses_split_init()) (void)d->trans.read_eeprom_mac(d->mac);

    if (!chip.uses_split_init() && !d->trans.alloc_rings()) {
        usr::KlogLine(ring).s("iwlwifi: alloc_rings failed for ").s(chip.name);
        return fail_cleanup();
    }

    if (!boot_firmware(d, fw)) {
        usr::KlogLine(ring).s("iwlwifi: firmware boot failed for ").s(chip.name)
                           .s(" fw=").s(fw.filename);
        return fail_cleanup();
    }

    // Fallback MAC if neither PRPH nor NVM returned a valid address
    if (!nic_mac_valid(d->mac)) {
        nic_set_fallback_mac(d->mac, static_cast<uint8_t>(chip.device_id & 0xFFu));
    }
    __builtin_memcpy(d->trans.mac, d->mac, 6);

    // Bring up PHY context, MAC/Link context, broadcast & AP stations, and data TX queue
    if (!bringup_radio_contexts(d) && (chip.is_8265() || replace)) return fail_cleanup();
    if (replace && (__builtin_memcmp(d->mac, replace->mac, 6) || !d->trans.fw_alive)) return fail_cleanup();

    // Construct WifiRadio and create NicDev
    wifi::WifiRadio radio{};
    radio.name = d->is_mld ? "iwlmld" : "iwlmvm";
    __builtin_memcpy(radio.mac, d->mac, 6);
    if (chip.is_ax200()) {
        radio.passive_scan = true;
        radio.prefer_5ghz = true;
        radio.limit_channel = [](void* ctx, uint16_t freq, wifi::Channel& ch) {
            const auto* dev = static_cast<MvmMldDev*>(ctx);
            ac8265::limit_channel(ch, freq, dev->valid_tx_ant & dev->valid_rx_ant,
                                  dev->nvm_freqs, dev->nvm_flags, dev->nvm_freq_count);
        };
        radio.set_phy = [](void* ctx, wifi::Phy mode, const wifi::Channel& ch) {
            auto* dev = static_cast<MvmMldDev*>(ctx);
            if (ch.width != 20 && !phy_ctxt_apply(dev, dev->cur_freq_mhz, kCtxtActionModify, ch)) return false;
            if (ch.width != 20 || ch.streams != 1) {
                AddStaCmdV10 sta{};
                sta.add_modify = kStaModeModify;
                sta.sta_id = kStaIdAp;
                sta.tid_disable_tx = abi::cpu_to_le16(0xffff);
                sta.station_flags_msk = abi::cpu_to_le32(0x3c000000u | (7u << 19) | (7u << 23));
                const unsigned exponent = mode == wifi::Phy::Vht && ch.vht_ampdu_exponent < 3 ? ch.vht_ampdu_exponent : 3u;
                sta.station_flags = abi::cpu_to_le32((exponent << 19) | (7u << 23) | (ac8265::width_code(ch.width) << 26) |
                                                     ((ch.streams - 1u) << 28));
                if (!dev->trans.send_cmd(kCmdAddSta, &sta, sizeof(sta))) return false;
            }
            dev->ax.channel = ch;
            dev->ax.phy = mode;
            dev->ax.last_rate = 0;
            dev->rate_scale_ready = mode != wifi::Phy::Legacy && dev->fw_api_ver == 77 && send_tlc_config(dev, kStaIdAp);
            dev->ax.rate.reset(ch.streams == 2 ? 0xfff : 0xff);
            return true;
        };
        radio.tx_rate = [](void* ctx) -> uint16_t {
            const auto* dev = static_cast<MvmMldDev*>(ctx);
            // Gen2 TX responses and compressed BA carry the firmware rate in v2 format.
            const auto rate = dev->ax.last_rate;
            if (dev->rate_scale_ready && rate) {
                const unsigned mod = (rate >> 8) & 7, width = (rate >> 11) & 7, mcs = rate & 15;
                if ((mod == 2 || mod == 3) && width < 3 && mcs <= 9) {
                    constexpr unsigned quarters[][10] = {
                        {26, 52, 78, 104, 156, 208, 234, 260, 312, 0},
                        {54, 108, 162, 216, 324, 432, 486, 540, 648, 720},
                        {117, 234, 351, 468, 702, 936, 1053, 1170, 1404, 1560},
                    };
                    const unsigned q = quarters[width][mcs] * (1 + ((rate >> 4) & 1));
                    return (rate & (1u << 20)) ? (q * 10 + 18) / 36 : (q + 2) / 4;
                }
                if (mod == 1) return ac8265::kMbps[rate & 7];
            }
            return dev->ax.phy == wifi::Phy::Legacy ? 24 : ac8265::mbps(dev->ax.rate.index, dev->ax.channel.width);
        };
        auto* mem = usr::malloc(sizeof(MvmMldDev::AxBlockAck));
        if (!mem) return fail_cleanup();
        radio.ba = d->ax.ba = new (mem) MvmMldDev::AxBlockAck{};
        radio.configure_ba = [](void* ctx, bool tx, uint16_t ssn, unsigned win) {
            auto* dev = static_cast<MvmMldDev*>(ctx);
            if (tx || !dev->ap_sta_added || !dev->trans.fw_alive || win > dev->ax.ba->capacity()) return false;
            // RX_BAID_ALLOCATION_CONFIG_CMD v2, AP station mask, TID 0.
            uint32_t cmd[4]{abi::cpu_to_le32(win ? 0 : 2), abi::cpu_to_le32(1u << kStaIdAp), 0,
                            abi::cpu_to_le32(ssn | (win << 16))};
            uint8_t id[4]{};
            uint32_t len = sizeof(id);
            return dev->trans.send_cmd(make_cmd_id(kGrpDataPath, 0x16), cmd, sizeof(cmd), id, &len) &&
                   (!win || (len >= 4 && abi::rd_le32(id) < 32));
        };
        if (d->fw_api_ver == 77) {
            d->sta_key_size = 76; // ADD_STA_KEY v3
            radio.firmware_pn = radio.rx_mic_stripped = true;
        }
        radio.prefer_strong_5ghz = true;
        radio.ampdu_64k = true;
        radio.vht_tx_mcs9 = true;
        radio.large_amsdu_tx = true;
        radio.tx_busy = [](void* ctx) {
            const auto& q = static_cast<MvmMldDev*>(ctx)->trans.txq[2];
            return uint8_t(q.write_ptr - q.read_ptr) >= 4;
        };
        radio.tx_pending = [](void* ctx) {
            const auto& q = static_cast<MvmMldDev*>(ctx)->trans.txq[2];
            return q.write_ptr != q.read_ptr;
        };
        // Leave space for a pending A-MSDU and control traffic. At the
        // hard limit the transport would poll completions inside TX.
        radio.tx_congested = [](void* ctx) {
            const auto& q = static_cast<MvmMldDev*>(ctx)->trans.txq[2];
            return uint8_t(q.write_ptr - q.read_ptr) >= kTxRingCount - 16;
        };
        // Firmware manages TX BA. The host negotiates only RX BA.
        radio.ba->rx_only = true;
        radio.set_aid = [](void* ctx, uint16_t aid) { static_cast<MvmMldDev*>(ctx)->aid = aid; };
    }
    radio.caps = wifi::kWifiCap2Ghz |
                 (chip.has_5ghz ? wifi::kWifiCap5Ghz : 0u) |
                 (chip.has_6ghz ? wifi::kWifiCap6Ghz : 0u);
    if (d->nvm_freq_count) {
        radio.freqs = d->nvm_freqs;
        radio.freq_count = d->nvm_freq_count;
    } else if (chip.has_6ghz) {
        radio.freqs      = kFreqsTri;
        radio.freq_count = sizeof(kFreqsTri) / sizeof(kFreqsTri[0]);
    } else if (chip.has_5ghz) {
        radio.freqs      = kFreqsDual;
        radio.freq_count = sizeof(kFreqsDual) / sizeof(kFreqsDual[0]);
    } else {
        radio.freqs      = kFreqs2Ghz;
        radio.freq_count = sizeof(kFreqs2Ghz) / sizeof(kFreqs2Ghz[0]);
    }
    if (chip.uses_split_init()) {
        auto* mem = usr::malloc(sizeof(Gen1RateState));
        if (!mem) return fail_cleanup();
        d->ac = new (mem) Gen1RateState{};
        radio.ba = &d->ac->ba;
        radio.configure_ba = configure_gen1_ba;
        radio.kick_ba = kick_gen1;
        radio.ba->extra = &d->ac->rx_storage;
        radio.ba->tx_window = Gen1RateState::tx_window;
        radio.ampdu_64k = true;
        radio.tx_pending = [](void* ctx) {
            auto* dev = static_cast<MvmMldDev*>(ctx);
            const auto& q = dev->trans.txq[dev->ac->ba.tx ? 2 : 1];
            return q.write_ptr != q.read_ptr;
        };
        radio.prefer_5ghz = true;
        if (chip.is_8265()) {
            if (d->fw_api_ver == 36) d->sta_key_size = 64;
            radio.large_amsdu_tx = true;
            radio.tx_busy = [](void* ctx) {
                auto* dev = static_cast<MvmMldDev*>(ctx);
                const auto& q = dev->trans.txq[dev->ac->ba.tx ? 2 : 1];
                return uint8_t(q.write_ptr - q.read_ptr) >= 4;
            };
        }

        radio.passive_scan = true;
        radio.ofdm_only = true;
        radio.set_ofdm_rates = [](void* ctx, uint8_t mask) {
            auto& ac = *static_cast<MvmMldDev*>(ctx)->ac;
            ac.phy = wifi::Phy::Legacy;
            ac.rate.reset(mask);
            ac.base_rate = ac.rate.index;
            __builtin_memset(ac.sent, 0xff, sizeof(ac.sent));
        };
        if (chip.is_7260()) {
            if (d->fw_api_ver == 17) d->sta_key_size = 64;
            radio.set_aid = [](void* ctx, uint16_t aid) { static_cast<MvmMldDev*>(ctx)->aid = aid; };
        }
        d->ac->single_ant = (d->valid_tx_ant & 1) ? 1 : 2;
        radio.limit_channel = [](void* ctx, uint16_t freq, wifi::Channel& ch) {
            const auto* dev = static_cast<MvmMldDev*>(ctx);
            ac8265::limit_channel(ch, freq, dev->valid_tx_ant & dev->valid_rx_ant,
                                  dev->nvm_freqs, dev->nvm_flags, dev->nvm_freq_count);
            // Two-stream HT on the 7260 stalls under sustained 2.4 GHz traffic.
            // Keep both chains available for 5 GHz VHT.
            if (dev->chip->is_7260() && freq < 3000) ch.streams = 1;
        };
        radio.set_phy = [](void* ctx, wifi::Phy mode, const wifi::Channel& ch) {
            auto* dev = static_cast<MvmMldDev*>(ctx);
            auto& ac = *dev->ac;
            if (ch.width != 20 && !phy_ctxt_apply(dev, dev->cur_freq_mhz, kCtxtActionModify, ch)) return false;
            ac.channel = ch;
            if (ch.width != 20 || ch.streams != 1) {
                auto modify = [&](auto sta) {
                    sta.add_modify = kStaModeModify;
                    sta.sta_id = kStaIdAp;
                    sta.station_flags_msk = abi::cpu_to_le32(0x3c000000u);
                    sta.station_flags = abi::cpu_to_le32((ac8265::width_code(ch.width) << 26) |
                                                         ((ch.streams - 1u) << 28));
                    return dev->trans.send_cmd(kCmdAddSta, &sta, sizeof(sta));
                };
                const bool ok = dev->chip->is_7260() ? modify(AddStaCmdV7{}) : modify(AddStaCmdV10{});
                if (!ok) return false;
            }
            ac.phy = mode;
            ac.fw_tx = ac.fw_rx = ac.rx80 = 0;
            ac.programmed = 0xff;
            if (mode != wifi::Phy::Legacy) ac.rate.reset(ch.streams == 2 ? 0xfff : 0xff);
            return true;
        };
        radio.tx_rate = [](void* ctx) -> uint16_t {
            const auto& ac = *static_cast<MvmMldDev*>(ctx)->ac;
            return ac.phy == wifi::Phy::Legacy ? ac8265::kMbps[ac.rate.index]
                                                : ac8265::mbps(ac.rate.index, ac.channel.width);
        };
    }
    radio.irq            = irq;
    radio.ctx            = d;
    radio.set_freq       = mvm_mld_set_freq;
    radio.set_bssid      = mvm_mld_set_bssid;
    radio.set_filter     = mvm_mld_set_filter;
    radio.set_radio      = mvm_mld_set_radio;
    radio.tx_80211 = [](void* ctx, const uint8_t* f, size_t len, bool mgmt) {
        return mvm_mld_tx_80211(ctx, f, len, mgmt, nullptr);
    };
    if (d->sta_key_size) {
        radio.set_rx_ccmp = [](void* ctx, const uint8_t* tk) {
            auto* dev = static_cast<MvmMldDev*>(ctx);
            if (!dev->ap_sta_added || !set_pairwise_key(dev, tk)) return false;
            if (!mvm_send_mac_ctx(dev, kCtxtActionModify)) {
                dev->ccmp_key = false;
                return false;
            }
            return true;
        };
        radio.rx_crypto = [](void* ctx, const uint8_t* f, size_t) {
            auto& dev = *static_cast<MvmMldDev*>(ctx);
            if (!dev.ccmp_key || (f[4] & 1) || !(f[1] & 0x40) || (f[0] & 12) != 8)
                return wifi::RxCrypto::Software;
            if (!(dev.rx_status & (0xfu << 8))) {
                ++dev.software;
                return wifi::RxCrypto::Software;
            }
            if (!ccmp_verified(dev.rx_status)) {
                ++dev.rejected;
                return wifi::RxCrypto::Reject;
            }
            ++dev.hw_rx;
            return wifi::RxCrypto::CcmpVerified;
        };
        radio.tx_ccmp = [](void* ctx, const uint8_t* f, size_t len, const uint8_t* tk) {
            auto* dev = static_cast<MvmMldDev*>(ctx);
            return dev->ccmp_key && mvm_mld_tx_80211(ctx, f, len, false, tk);
        };
    }
    radio.rx_has_pending = mvm_mld_rx_has_pending;
    radio.rx_80211       = mvm_mld_rx_80211;
    radio.rx_repost      = mvm_mld_rx_repost;
    radio.ack_irq        = mvm_mld_ack_irq;
    radio.tx_poll        = mvm_mld_tx_poll;
    radio.diag           = mvm_mld_diag;
    radio.stop           = mvm_mld_stop;
    radio.destroy        = mvm_mld_destroy;

    if (d->trans.watch_fw) {
        radio.failed = [](void* ctx) { return !static_cast<MvmMldDev*>(ctx)->trans.fw_alive; };
        radio.restart = [](wifi::WifiRadio& current) {
            auto& tr = static_cast<MvmMldDev*>(current.ctx)->trans;
            usr::KlogLine(*tr.ring).s("iwlwifi: restarting ").s(tr.chip->name);
            if (!tr.stop()) {
                usr::KlogLine(*tr.ring).s("iwlwifi: DMA stop unconfirmed, deferring restart");
                return false;
            }
            nic_recycle_dma(tr.nic);
            return start_mvm(*tr.ring, *tr.chip, tr.bdf, tr.mmio, tr.irq, &current) != nullptr;
        };
    }

    // Keep the registered NIC, its IRQ claim and the station's join target.
    // Install the new callbacks only after a complete firmware boot.
    NicDev* nic = registered ? registered : wifi::wifi_create_nic(ring, radio);
    if (!nic) {
        usr::KlogLine(ring).s("iwlwifi: wifi_create_nic failed for ").s(chip.name);
        return fail_cleanup();
    }

    // The 8265 reports TX completions through RX. With the IRQ claimed,
    // ack_irq already reads CSR_INT and clears the TX causes on every arm.
    // Keep tx_poll for the fallback where the line could not be claimed.
    if (chip.is_8265() && nic->irq_id) nic->tx_poll = nullptr;

    // Transfer DMA allocation list from tmp_nic to the real NicDev
    nic->dma = tmp_nic->dma;
    tmp_nic->dma = nullptr;
    usr::free(tmp_nic);
    if (replace) {
        mvm_mld_destroy(replace->ctx);
        *replace = radio;
    }
    d->trans.nic = nic;
    if ((chip.is_7260() || chip.is_8265()) && nic->irq_id) {
        // The command and firmware paths poll before wifi_create_nic claims
        // the line. Wake net-srv for RX (including TX replies) only after
        // ownership is established. A failed claim leaves polling enabled.
        d->trans.ack_irq();
        w32(mmio, kCsrIntMask, kCsrIntBitFhRx | kCsrIntBitSwRx | kCsrIntBitRxPeriodic |
            kCsrIntBitSwErr | kCsrIntBitHwErr);
    }

    usr::KlogLine(ring).s(d->is_mld ? "iwlmld: " : "iwlmvm: ").s(chip.name)
                       .s(" gen=").u(static_cast<uint32_t>(chip.trans))
                       .s(" fw=").s(fw.filename)
                       .s(" mac=").x(d->mac[0], 2).s(":").x(d->mac[1], 2).s(":").x(d->mac[2], 2)
                       .s(":").x(d->mac[3], 2).s(":").x(d->mac[4], 2).s(":").x(d->mac[5], 2)
                       .s(" ant=").u(d->valid_tx_ant).s("/").u(d->valid_rx_ant)
                       .s(" 5g=").u(chip.has_5ghz ? 1u : 0u)
                       .s(" 6g=").u(chip.has_6ghz ? 1u : 0u)
                       .s(" irq=").u(nic->irq_id);
    return nic;
}

} // namespace net::iwl
