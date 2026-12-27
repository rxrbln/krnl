// Intel PRO/Wireless 2100 (ipw2100) and 2200BG / 2915ABG (ipw2200) Mini-PCI FullMAC Wi-Fi driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-wifi/common.h"

#include "common/random.h"
#include "crypto/aes_modes.h"
#include "crypto/hmac.h"
#include "crypto/md5.h"
#include "crypto/rc4.h"
#include "crypto/sha1.h"
#include "wifi/crypto.h"
#include "wifi/ieee80211.h"

namespace net::iwl {
namespace {

// =========================================================================
// Shared IPW2x00 CSR Registers & Bit Definitions (Linux ipw2100.h / ipw2200.h)
// =========================================================================
constexpr uint32_t kIpwInta                 = 0x0008u; // IPW_INTA_RW / IPW_REG_INTA
constexpr uint32_t kIpwIntaMask             = 0x000Cu; // IPW_INTA_MASK_R / IPW_REG_INTA_MASK
constexpr uint32_t kIpwIndirectAddr         = 0x0010u; // IPW_INDIRECT_ADDR
constexpr uint32_t kIpwIndirectData         = 0x0014u; // IPW_INDIRECT_DATA
constexpr uint32_t kIpwAutoincAddr          = 0x0018u; // IPW_AUTOINC_ADDR
constexpr uint32_t kIpwAutoincData          = 0x001Cu; // IPW_AUTOINC_DATA
constexpr uint32_t kIpwResetReg             = 0x0020u; // IPW_RESET_REG
constexpr uint32_t kIpwGpCntrl              = 0x0024u; // IPW_GP_CNTRL_RW
constexpr uint32_t kIpwGpioReg              = 0x0030u; // IPW_REG_GPIO (RF-kill & LEDs)
constexpr uint32_t kIpwDoaDebugStart        = 0x0090u; // IPW2100 DOA debug area / IPW2200 flush read
constexpr uint32_t kIpwDoaDebugEnd          = 0x00FFu;
constexpr uint32_t kIpwDoaDebugValue        = 0xD55555D5u;
constexpr uint32_t kIpwSharedLowerBound     = 0x0200u;
constexpr uint32_t kIpwReadIntReg           = 0x0FF4u; // IPW2200 PLL activation
constexpr uint32_t kIpwDomain1End           = 0x1000u;

// Shared internal SRAM/peripheral registers (accessed indirectly)
constexpr uint32_t kIpwInternalCmdEvent     = 0x00300004u;
constexpr uint32_t kIpwMemHaltAndReset      = 0x003000E0u;
constexpr uint32_t kIpwHaltResetOn          = 0x80000000u;
constexpr uint32_t kIpwHaltResetOff         = 0x00000000u;

// Shared RESET_REG bits
constexpr uint32_t kIpwResetPrinceton       = 1u << 0;
constexpr uint32_t kIpwResetSwReset         = 1u << 7;
constexpr uint32_t kIpwResetMasterDisabled  = 1u << 8;
constexpr uint32_t kIpwResetStopMaster      = 1u << 9;

// Shared GP_CNTRL bits
constexpr uint32_t kIpwGpClockReady         = 1u << 0;
constexpr uint32_t kIpwGpHostAllowsStandby  = 1u << 1;
constexpr uint32_t kIpwGpInitDone           = 1u << 2;

// Shared GPIO / INTA bits
constexpr uint32_t kIpwGpioRfKill           = 0x00010000u;
constexpr uint32_t kIpwIntaFwInitDone       = 0x01000000u;
constexpr uint32_t kIpwIntaFatalError       = 0x40000000u;
constexpr uint32_t kIpwIntaParityError      = 0x80000000u;

// =========================================================================
// Shared IPW2x00 Indirect SRAM Accessors (Endian-Independent)
// =========================================================================
inline uint32_t ipw_read_indirect32(uintptr_t mmio, uint32_t addr) {
    w32(mmio, kIpwIndirectAddr, addr & ~3u);
    return r32(mmio, kIpwIndirectData);
}

inline void ipw_write_indirect32(uintptr_t mmio, uint32_t addr, uint32_t val) {
    w32(mmio, kIpwIndirectAddr, addr & ~3u);
    w32(mmio, kIpwIndirectData, val);
}

inline uint16_t ipw_read_indirect16(uintptr_t mmio, uint32_t addr) {
    w32(mmio, kIpwIndirectAddr, addr & ~3u);
    return r16(mmio, kIpwIndirectData + (addr & 2u));
}

inline void ipw_write_indirect16(uintptr_t mmio, uint32_t addr, uint16_t val) {
    w32(mmio, kIpwIndirectAddr, addr & ~3u);
    w16(mmio, kIpwIndirectData + (addr & 2u), val);
}

inline uint8_t ipw_read_indirect8(uintptr_t mmio, uint32_t addr) {
    w32(mmio, kIpwIndirectAddr, addr & ~3u);
    const uint32_t word = r32(mmio, kIpwIndirectData);
    return static_cast<uint8_t>((word >> ((addr & 3u) * 8u)) & 0xFFu);
}

inline void ipw_write_indirect8(uintptr_t mmio, uint32_t addr, uint8_t val) {
    w32(mmio, kIpwIndirectAddr, addr & ~3u);
    w8(mmio, kIpwIndirectData + (addr & 3u), val);
}

void ipw_write_sram_block(uintptr_t mmio, uint32_t addr, const uint8_t* data, uint32_t len) {
    if (!len) return;
    uint32_t aligned = addr & ~3u;
    const uint32_t diff = addr - aligned;
    if (diff) {
        w32(mmio, kIpwIndirectAddr, aligned);
        for (uint32_t i = diff; i < 4u && len > 0u; ++i, --len, ++data) {
            w8(mmio, kIpwIndirectData + i, *data);
        }
        aligned += 4u;
    }
    if (len >= 4u) {
        w32(mmio, kIpwAutoincAddr, aligned);
        for (; len >= 4u; len -= 4u, data += 4u, aligned += 4u) {
            w32(mmio, kIpwAutoincData, abi::rd_le32(data));
        }
    }
    if (len > 0u) {
        w32(mmio, kIpwIndirectAddr, aligned);
        for (uint32_t i = 0u; len > 0u; ++i, --len, ++data) {
            w8(mmio, kIpwIndirectData + i, *data);
        }
    }
}

void ipw_read_sram_block(uintptr_t mmio, uint32_t addr, uint8_t* out, uint32_t len) {
    if (!len) return;
    uint32_t aligned = addr & ~3u;
    const uint32_t diff = addr - aligned;
    if (diff) {
        w32(mmio, kIpwIndirectAddr, aligned);
        for (uint32_t i = diff; i < 4u && len > 0u; ++i, --len, ++out) {
            *out = r8(mmio, kIpwIndirectData + i);
        }
        aligned += 4u;
    }
    if (len >= 4u) {
        w32(mmio, kIpwAutoincAddr, aligned);
        for (; len >= 4u; len -= 4u, out += 4u, aligned += 4u) {
            abi::wr_le32(out, r32(mmio, kIpwAutoincData));
        }
    }
    if (len > 0u) {
        w32(mmio, kIpwIndirectAddr, aligned);
        for (uint32_t i = 0u; len > 0u; ++i, --len, ++out) {
            *out = r8(mmio, kIpwIndirectData + i);
        }
    }
}

void ipw_zero_sram(uintptr_t mmio, uint32_t start, uint32_t bytes) {
    uint32_t words = bytes >> 2;
    if (!words) return;
    w32(mmio, kIpwAutoincAddr, start);
    while (words--) w32(mmio, kIpwAutoincData, 0u);
}

bool ipw_stop_master(uintptr_t mmio, uint32_t timeout_us) {
    set_bits(mmio, kIpwResetReg, kIpwResetStopMaster);
    return poll_bit(mmio, kIpwResetReg, kIpwResetMasterDisabled, kIpwResetMasterDisabled, timeout_us);
}

// =========================================================================
// IPW2100 Specific Definitions (Linux ipw2100.h / ipw2100.c)
// =========================================================================
constexpr uint32_t kIpw2100TxBdBase         = kIpwSharedLowerBound + 0x00u;
constexpr uint32_t kIpw2100TxBdSize         = kIpwSharedLowerBound + 0x04u;
constexpr uint32_t kIpw2100RxBdBase         = kIpwSharedLowerBound + 0x40u;
constexpr uint32_t kIpw2100RxStatusBase     = kIpwSharedLowerBound + 0x44u;
constexpr uint32_t kIpw2100RxBdSize         = kIpwSharedLowerBound + 0x48u;
constexpr uint32_t kIpw2100TxReadIdx        = kIpwSharedLowerBound + 0x80u;
constexpr uint32_t kIpw2100RxReadIdx        = kIpwSharedLowerBound + 0xA0u;
constexpr uint32_t kIpw2100OrdTable1        = kIpwSharedLowerBound + 0x180u;
constexpr uint32_t kIpw2100OrdTable2        = kIpwSharedLowerBound + 0x184u;
constexpr uint32_t kIpw2100TxWriteIdx       = kIpwSharedLowerBound + 0xD80u;        // 0x0F80
constexpr uint32_t kIpw2100RxWriteIdx       = kIpwSharedLowerBound + 0xD80u + 0x20u; // 0x0FA0

constexpr uint32_t kIpw2100ControlReg       = 0x00220000u;
constexpr uint32_t kIpw2100ControlPhyOff    = 0x00000008u;
constexpr uint32_t kIpw2100CmdPhyOff        = 0x00000001u;

constexpr uint32_t kIpw2100Gpio1Mask        = 0x0000000Cu;
constexpr uint32_t kIpw2100Gpio3Mask        = 0x000000C0u;
constexpr uint32_t kIpw2100Gpio1Enable      = 0x00000008u;
constexpr uint32_t kIpw2100GpioLedOff       = 0x00002000u;

constexpr uint32_t kIpw2100IntaTxXfer       = 0x00000001u;
constexpr uint32_t kIpw2100IntaRxXfer       = 0x00000002u;
constexpr uint32_t kIpw2100IntaTxComplete   = 0x00000004u;
constexpr uint32_t kIpw2100IntaMaskAll      = 0xC1010013u;

// IPW2100 Host Commands
constexpr uint32_t kIpw2100CmdHostComplete  = 2u;
constexpr uint32_t kIpw2100CmdSystemConfig  = 6u;
constexpr uint32_t kIpw2100CmdSsid          = 8u;
constexpr uint32_t kIpw2100CmdMandatoryBssid= 9u;
constexpr uint32_t kIpw2100CmdAdapterAddr   = 11u;
constexpr uint32_t kIpw2100CmdPortType      = 12u;
constexpr uint32_t kIpw2100CmdRtsThreshold  = 15u;
constexpr uint32_t kIpw2100CmdPowerMode     = 17u;
constexpr uint32_t kIpw2100CmdTxRates       = 18u;
constexpr uint32_t kIpw2100CmdBasicTxRates  = 19u;
constexpr uint32_t kIpw2100CmdWepKeyInfo    = 20u;
constexpr uint32_t kIpw2100CmdWepKeyIndex   = 25u;
constexpr uint32_t kIpw2100CmdWepFlags      = 26u;
constexpr uint32_t kIpw2100CmdSend          = 33u;
constexpr uint32_t kIpw2100CmdBroadcastScan = 43u;
constexpr uint32_t kIpw2100CmdCardDisable   = 44u;
constexpr uint32_t kIpw2100CmdSetScanOpts   = 46u;
constexpr uint32_t kIpw2100CmdPrePowerDown  = 58u;
constexpr uint32_t kIpw2100CmdCardDisPhyOff = 61u;
constexpr uint32_t kIpw2100CmdMsduTxRates   = 62u;
constexpr uint32_t kIpw2100CmdSetSecInfo    = 67u;
constexpr uint32_t kIpw2100CmdDisassocBssid = 68u;
constexpr uint32_t kIpw2100CmdSetWpaIe      = 69u;

// IPW2100 Port Types, System Config, Scan Options & Security Bits
constexpr uint32_t kIpw2100PortBss          = 1u;
constexpr uint32_t kIpw2100CfgPreambleAuto  = 0x00010u;
constexpr uint32_t kIpw2100Cfg8021xEnable   = 0x04000u;
constexpr uint32_t kIpw2100CfgBssMask       = 0x08000u;
constexpr uint32_t kIpw2100CfgIbssMask      = 0x10000u;
constexpr uint32_t kIpw2100RegChanMask      = 0x00003FFFu;
constexpr uint32_t kIpw2100ScanNoAssociate  = 1u << 0;
constexpr uint32_t kIpw2100ScanMixedCell    = 1u << 1;
constexpr uint32_t kIpw2100PrivacyCapable   = 0x0008u;

constexpr uint32_t kIpw2100CipherNone       = 1u << 0;
constexpr uint32_t kIpw2100CipherWep40      = 1u << 1;
constexpr uint32_t kIpw2100CipherTkip       = 1u << 2;
constexpr uint32_t kIpw2100CipherCcmp       = 1u << 4;
constexpr uint32_t kIpw2100CipherWep104     = 1u << 5;

constexpr uint8_t  kIpw2100AuthOpen         = 0u;
constexpr uint8_t  kIpw2100AuthShared       = 1u;

// IPW2100 Status Change Values
constexpr uint32_t kIpw2100StateAssociated  = 1u << 2;
constexpr uint32_t kIpw2100StateAssnLost    = 1u << 3;
constexpr uint32_t kIpw2100StateScanDone    = 1u << 5;
constexpr uint32_t kIpw2100StateRfKill      = 1u << 8;
constexpr uint32_t kIpw2100StateScanning    = 1u << 11;

// IPW2100 BD Status & RX Status Types
constexpr uint8_t  kIpw2100BdTx8023         = 0x00u;
constexpr uint8_t  kIpw2100BdNotLastFrag    = 0x01u;
constexpr uint8_t  kIpw2100BdTxCommand      = 0x02u;
constexpr uint8_t  kIpw2100BdIntEnable      = 0x08u;

constexpr uint16_t kIpw2100StatTypeMask     = 0x000Fu;
constexpr uint16_t kIpw2100StatCmdStatus    = 0u;
constexpr uint16_t kIpw2100StatStatusChange = 1u;
constexpr uint16_t kIpw2100StatP80211Data   = 2u;
constexpr uint16_t kIpw2100StatP8023Data    = 3u;
constexpr uint8_t  kIpw2100StatFlagCrcErr   = 1u << 2;

// IPW2100 Ordinals
constexpr uint32_t kIpw2100OrdPersDbLock    = 120u;
constexpr uint32_t kIpw2100OrdCardDisabled  = 157u;
constexpr uint32_t kIpw2100OrdRssiAvgCurr   = 173u;
constexpr uint32_t kIpw2100OrdOurFreq       = 189u;
constexpr uint32_t kIpw2100OrdCurrTxRate    = 192u;
constexpr uint32_t kIpw2100OrdEepromDbAddr  = 204u;
constexpr uint32_t kIpw2100OrdEepromIbssCh  = 207u;
constexpr uint32_t kIpw2100OrdTab2Start     = 1000u;
constexpr uint32_t kIpw2100OrdAdapterMac    = 1001u;
constexpr uint32_t kIpw2100OrdAssnApBssid   = 1014u;

constexpr uint32_t kIpw2100RxRing           = 64u;
constexpr uint32_t kIpw2100TxRing           = 64u;
constexpr uint32_t kIpw2100RxBufStride      = 2560u;
constexpr uint32_t kIpw2100RxNicBufLen      = 2340u; // 2312 + 24 + 4
constexpr uint32_t kIpw2100TxBufStride      = 2048u;

struct [[gnu::packed]] Ipw2100Bd {
    uint32_t host_addr;
    uint32_t buf_length;
    uint8_t  status;
    uint8_t  num_fragments;
    uint8_t  reserved[6];
};
static_assert(sizeof(Ipw2100Bd) == 16);

struct [[gnu::packed]] Ipw2100Status {
    uint32_t frame_size;
    uint16_t status_fields;
    uint8_t  flags;
    uint8_t  rssi;
};
static_assert(sizeof(Ipw2100Status) == 8);

struct [[gnu::packed]] Ipw2100CmdHeader {
    uint32_t host_command_reg;
    uint32_t host_command_reg1;
    uint32_t sequence;
    uint32_t host_command_len_reg;
    uint32_t host_command_params_reg[100];
    uint32_t cmd_status_reg;
    uint32_t cmd_status_params_reg[3];
    uint32_t rxq_base_ptr;
    uint32_t rxq_next_ptr;
    uint32_t rxq_host_ptr;
    uint32_t txq_base_ptr;
    uint32_t txq_next_ptr;
    uint32_t txq_host_ptr;
    uint32_t tx_status_reg;
    uint32_t reserved;
    uint32_t status_change_reg;
    uint32_t reserved1[3];
    uint32_t ordinal1_ptr;
    uint32_t ordinal2_ptr;
};
static_assert(sizeof(Ipw2100CmdHeader) == 488);

struct [[gnu::packed]] Ipw2100DataHeader {
    uint32_t host_command_reg;
    uint32_t host_command_reg1;
    uint8_t  encrypted;
    uint8_t  needs_encryption;
    uint8_t  wep_index;
    uint8_t  key_size;
    uint8_t  key[16];
    uint8_t  reserved[10];
    uint8_t  src_addr[6];
    uint8_t  dst_addr[6];
    uint16_t fragment_size;
};
static_assert(sizeof(Ipw2100DataHeader) == 52);

struct [[gnu::packed]] Ipw2100SecurityInfo {
    uint32_t allowed_ciphers;
    uint16_t version;
    uint8_t  auth_mode;
    uint8_t  replay_counters_number;
    uint8_t  unicast_using_group;
};
static_assert(sizeof(Ipw2100SecurityInfo) == 9);

struct [[gnu::packed]] Ipw2100WepKey {
    uint8_t idx;
    uint8_t len;
    uint8_t key[13];
};
static_assert(sizeof(Ipw2100WepKey) == 15);

struct [[gnu::packed]] Ipw2100WpaAssocFrame {
    uint16_t fixed_ie_mask;
    uint16_t capab_info;
    uint16_t listen_interval;
    uint8_t  current_ap[6];
    uint32_t var_ie_len;
    uint8_t  var_ie[384];
};
static_assert(sizeof(Ipw2100WpaAssocFrame) == 400);

// =========================================================================
// IPW2200BG / 2915ABG Specific Definitions (Linux ipw2200.h / ipw2200.c)
// =========================================================================
constexpr uint32_t kIpw2200BitIntHostSramRd = 1u << 29;
constexpr uint32_t kIpw2200SramUpperBound   = 0x00030000u;
constexpr uint32_t kIpw2200SramDmaControl   = 0x00027000u;
constexpr uint32_t kIpw2200DmaICbBase       = 0x003000A0u;
constexpr uint32_t kIpw2200DmaIDmaControl   = 0x003000A4u;
constexpr uint32_t kIpw2200DmaICurrentCb    = 0x003000D0u;
constexpr uint32_t kIpw2200DmaCtrlConst     = 0x00540000u;
constexpr uint32_t kIpw2200DmaCbStart       = 0x00000100u;
constexpr uint32_t kIpw2200DmaCbStopAbort   = 0x00000C00u;
constexpr uint32_t kIpw2200CbMaxLength      = 0x1FFFu;
constexpr uint32_t kIpw2200CbMaxElems       = 64u;

constexpr uint32_t kIpw2200CbValid          = 0x80000000u;
constexpr uint32_t kIpw2200CbSrcLe          = 0x08000000u;
constexpr uint32_t kIpw2200CbDestLe         = 0x04000000u;
constexpr uint32_t kIpw2200CbSrcAutoinc     = 0x00800000u;
constexpr uint32_t kIpw2200CbSrcIoGated     = 0x00400000u;
constexpr uint32_t kIpw2200CbSrcSizeLong    = 0x00200000u;
constexpr uint32_t kIpw2200CbDestAutoinc    = 0x00080000u;
constexpr uint32_t kIpw2200CbDestSizeLong   = 0x00020000u;

// Dino/Baseband registers
constexpr uint32_t kIpw2200BbCtrlStatus     = 0x00200000u;
constexpr uint32_t kIpw2200BbRxFifoRead     = 0x00200004u;
constexpr uint32_t kIpw2200BbCtrlStore      = 0x00200010u;
constexpr uint8_t  kIpw2200DinoEnableSys    = 0x80u;
constexpr uint8_t  kIpw2200DinoEnableCs     = 0x40u;
constexpr uint8_t  kIpw2200DinoRxFifoData   = 0x01u;

// Microwire EEPROM registers
constexpr uint32_t kIpw2200EepromAccess     = 0x00300040u;
constexpr uint32_t kIpw2200EepromLoadDis    = kIpwSharedLowerBound + 0x81Cu;
constexpr uint32_t kIpw2200EepromData       = kIpwSharedLowerBound + 0x820u;
constexpr uint32_t kIpw2200Country         = 0x26u * 2u;
constexpr uint32_t kIpw2200EepromMacOff     = 0x21u * 2u; // EEPROM_MAC_ADDRESS
constexpr uint32_t kIpw2200EepromVerOff     = 0x24u * 2u + 1u;
constexpr uint32_t kIpw2200EepromSk         = 1u << 0;
constexpr uint32_t kIpw2200EepromCs         = 1u << 1;
constexpr uint32_t kIpw2200EepromDi         = 1u << 2;
constexpr uint32_t kIpw2200EepromDo         = 1u << 4;

// Queue CSR registers
constexpr uint32_t kIpw2200TxCmdBdBase      = 0x0200u;
constexpr uint32_t kIpw2200TxCmdBdSize      = 0x0204u;
constexpr uint32_t kIpw2200TxQ0BdBase       = 0x0208u;
constexpr uint32_t kIpw2200TxQ0BdSize       = 0x020Cu;
constexpr uint32_t kIpw2200TxQ1BdBase       = 0x0210u;
constexpr uint32_t kIpw2200TxQ1BdSize       = 0x0214u;
constexpr uint32_t kIpw2200TxQ2BdBase       = 0x0218u;
constexpr uint32_t kIpw2200TxQ2BdSize       = 0x021Cu;
constexpr uint32_t kIpw2200TxQ3BdBase       = 0x0220u;
constexpr uint32_t kIpw2200TxQ3BdSize       = 0x0224u;
constexpr uint32_t kIpw2200TxCmdReadIdx     = 0x0280u;
constexpr uint32_t kIpw2200TxQ0ReadIdx      = 0x0284u;
constexpr uint32_t kIpw2200TxQ1ReadIdx      = 0x0288u;
constexpr uint32_t kIpw2200TxQ2ReadIdx      = 0x028Cu;
constexpr uint32_t kIpw2200TxQ3ReadIdx      = 0x0290u;
constexpr uint32_t kIpw2200RxReadIdx        = 0x02A0u;
constexpr uint32_t kIpw2200RfdsTableLower   = 0x0500u;
constexpr uint32_t kIpw2200TxCmdWriteIdx    = 0x0F80u;
constexpr uint32_t kIpw2200TxQ0WriteIdx     = 0x0F84u;
constexpr uint32_t kIpw2200TxQ1WriteIdx     = 0x0F88u;
constexpr uint32_t kIpw2200TxQ2WriteIdx     = 0x0F8Cu;
constexpr uint32_t kIpw2200TxQ3WriteIdx     = 0x0F90u;
constexpr uint32_t kIpw2200RxWriteIdx       = 0x0FA0u;

// IPW2200 Interrupt Bits
constexpr uint32_t kIpw2200IntaTxCmdQueue   = 0x00000800u;
constexpr uint32_t kIpw2200IntaTxQ1         = 0x00001000u;
constexpr uint32_t kIpw2200IntaTxQ2         = 0x00002000u;
constexpr uint32_t kIpw2200IntaTxQ3         = 0x00004000u;
constexpr uint32_t kIpw2200IntaTxQ4         = 0x00008000u;
constexpr uint32_t kIpw2200IntaRfKillDone   = 0x04000000u;
constexpr uint32_t kIpw2200IntaMaskAll      = 0xC731F832u;

// IPW2200 Host Commands
constexpr uint8_t  kIpw2200CmdHostComplete  = 2u;
constexpr uint8_t  kIpw2200CmdSystemConfig  = 6u;
constexpr uint8_t  kIpw2200CmdSsid          = 8u;
constexpr uint8_t  kIpw2200CmdAdapterAddr   = 11u;
constexpr uint8_t  kIpw2200CmdRtsThreshold  = 15u;
constexpr uint8_t  kIpw2200CmdWepKey        = 18u;
constexpr uint8_t  kIpw2200CmdAssociate     = 21u;
constexpr uint8_t  kIpw2200CmdSuppRates     = 22u;
constexpr uint8_t  kIpw2200CmdScanAbort     = 23u;
constexpr uint8_t  kIpw2200CmdScanReqExt    = 26u;
constexpr uint8_t  kIpw2200CmdRsnCapa       = 31u; // IPW_CMD_RSN_CAPABILITIES (RSN/WPA IE)
constexpr uint8_t  kIpw2200CmdCardDisable   = 33u;
constexpr uint8_t  kIpw2200CmdSeedNumber    = 34u;
constexpr uint8_t  kIpw2200CmdTxPower       = 35u;
constexpr uint8_t  kIpw2200CmdSensCalib     = 42u;

// IPW2200 Frame, Assoc, Scan & TFD constants
constexpr uint8_t  kIpw2200ModeA            = 0u;
constexpr uint8_t  kIpw2200ModeB            = 1u;
constexpr uint8_t  kIpw2200ModeG            = 2u;
constexpr uint8_t  kIpw2200AuthOpen         = 0u;
constexpr uint8_t  kIpw2200AuthSharedKey    = 1u;
constexpr uint8_t  kIpw2200HcAssociate      = 0u;
constexpr uint8_t  kIpw2200HcDisassociate   = 2u;
constexpr uint8_t  kIpw2200DinoCmdWepKey    = 0x08u;
constexpr uint8_t  kIpw2200DinoCmdTx        = 0x0Bu;
constexpr uint8_t  kIpw2200TxFrameType      = 0x00u;
constexpr uint8_t  kIpw2200TxHostCmdType    = 0x01u;
constexpr uint8_t  kIpw2200RxNotifType      = 0x03u;
constexpr uint8_t  kIpw2200RxFrameType      = 0x09u;
constexpr uint8_t  kIpw2200TfdNeedIrq       = 0x04u;
constexpr uint8_t  kIpw2200DctShortPre      = 0x04u;
constexpr uint8_t  kIpw2200DctNoWep         = 0x20u;
constexpr uint8_t  kIpw2200DctAckReqd       = 0x80u;
constexpr uint8_t  kIpw2200DctExtCck        = 0x01u;
constexpr uint8_t  kIpw2200DctExtOfdm       = 0x00u;
constexpr uint8_t  kIpw2200DcwSecTypeWep    = 0x00u;

// IPW2200 Scan Types
constexpr uint8_t  kIpw2200ScanPassive      = 1u;
constexpr uint8_t  kIpw2200ScanActiveBcast  = 3u;
constexpr uint8_t  kIpw2200ScanActiveDirect = 4u;

// IPW2200 Notifications & CMAS States
constexpr uint8_t  kIpw2200NotifAssoc       = 10u;
constexpr uint8_t  kIpw2200NotifAuth        = 11u;
constexpr uint8_t  kIpw2200NotifScanDone    = 13u;
constexpr uint8_t  kIpw2200NotifBeaconState = 17u;
constexpr uint8_t  kIpw2200CmasInit         = 0u;
constexpr uint8_t  kIpw2200CmasAuth         = 9u;
constexpr uint8_t  kIpw2200CmasAssoc        = 12u;
constexpr uint32_t kIpw2200BeaconMissing    = 1u;

constexpr uint32_t kIpw2200CmdRing          = 8u;
constexpr uint32_t kIpw2200TxRing           = 64u;
constexpr uint32_t kIpw2200AuxTxRing        = 8u;
constexpr uint32_t kIpw2200RxRing           = 32u;
constexpr uint32_t kIpw2200RxBufStride      = 3072u; // >= IPW_RX_BUF_SIZE (3000)
constexpr uint32_t kIpw2200TxBufStride      = 2048u;

struct [[gnu::packed]] Ipw2200TxRxCtrl {
    uint8_t message_type;
    uint8_t rx_seq_num;
    uint8_t control_bits;
    uint8_t reserved;
};
static_assert(sizeof(Ipw2200TxRxCtrl) == 4);

struct [[gnu::packed]] Ipw2200TfdCmd {
    uint8_t  index;
    uint8_t  length;
    uint16_t reserved;
    uint8_t  payload[120];
};
static_assert(sizeof(Ipw2200TfdCmd) == 124);

struct [[gnu::packed]] Ipw2200TfdData {
    uint32_t work_area_ptr;
    uint8_t  station_number;
    uint8_t  reserved1;
    uint16_t reserved2;
    uint8_t  cmd_id;
    uint8_t  seq_num;
    uint16_t len;
    uint8_t  priority;
    uint8_t  tx_flags;
    uint8_t  tx_flags_ext;
    uint8_t  key_index;
    uint8_t  wepkey[16];
    uint8_t  rate;
    uint8_t  antenna;
    uint16_t next_packet_duration;
    uint16_t next_frag_len;
    uint16_t back_off_counter;
    uint8_t  retrylimit;
    uint16_t cwcurrent;
    uint8_t  reserved3;
    uint8_t  mchdr_area[40]; // 24..32 byte 802.11 header + uivplaceholder/pad
    uint32_t num_chunks;
    uint32_t chunk_ptr[6];
    uint16_t chunk_len[6];
};
static_assert(sizeof(Ipw2200TfdData) == 124);

struct [[gnu::packed]] Ipw2200TfdFrame {
    Ipw2200TxRxCtrl ctrl;
    union {
        Ipw2200TfdData data;
        Ipw2200TfdCmd  cmd;
        uint8_t        raw[124];
    } u;
};
static_assert(sizeof(Ipw2200TfdFrame) == 128);

struct [[gnu::packed]] Ipw2200RxFrame {
    uint32_t reserved1;
    uint8_t  parent_tsf[4];
    uint8_t  received_channel;
    uint8_t  frame_status;
    uint8_t  rate;
    uint8_t  rssi;
    uint8_t  agc;
    uint8_t  rssi_dbm;
    uint16_t signal;
    uint16_t noise;
    uint8_t  antenna_and_phy;
    uint8_t  control;
    uint8_t  rtscts_rate;
    uint8_t  rtscts_seen;
    uint16_t length;
};
static_assert(sizeof(Ipw2200RxFrame) == 24);

constexpr uint32_t kIpw2200RxFrameHdrSize = sizeof(Ipw2200TxRxCtrl) + sizeof(Ipw2200RxFrame);
static_assert(kIpw2200RxFrameHdrSize == 28);

struct [[gnu::packed]] Ipw2200SysConfig {
    uint8_t bt_coexistence;
    uint8_t reserved1;
    uint8_t answer_broadcast_ssid_probe;
    uint8_t accept_all_data_frames;
    uint8_t accept_non_directed_frames;
    uint8_t exclude_unicast_unencrypted;
    uint8_t disable_unicast_decryption;
    uint8_t exclude_multicast_unencrypted;
    uint8_t disable_multicast_decryption;
    uint8_t antenna_diversity;
    uint8_t pass_crc_to_host;
    uint8_t dot11g_auto_detection;
    uint8_t enable_cts_to_self;
    uint8_t enable_multicast_filtering;
    uint8_t bt_coexist_collision_thr;
    uint8_t silence_threshold;
    uint8_t accept_all_mgmt_bcpr;
    uint8_t accept_all_mgmt_frames;
    uint8_t pass_noise_stats_to_host;
    uint8_t reserved3;
};
static_assert(sizeof(Ipw2200SysConfig) == 20);

struct [[gnu::packed]] Ipw2200ScanRequestExt {
    uint32_t full_scan_index;
    uint8_t  channels_list[54];
    uint8_t  scan_type[27];
    uint8_t  reserved;
    uint16_t dwell_time[5];
};
static_assert(sizeof(Ipw2200ScanRequestExt) == 96);

struct [[gnu::packed]] Ipw2200Associate {
    uint8_t  channel;
    uint8_t  auth_type_key; // low 4 bits = auth_type, high 4 bits = auth_key (endian-independent)
    uint8_t  assoc_type;
    uint8_t  reserved;
    uint16_t policy_support;
    uint8_t  preamble_length;
    uint8_t  ieee_mode;
    uint8_t  bssid[6];
    uint32_t assoc_tsf_msw;
    uint32_t assoc_tsf_lsw;
    uint16_t capability;
    uint16_t listen_interval;
    uint16_t beacon_interval;
    uint8_t  dest[6];
    uint16_t atim_window;
    uint8_t  smr;
    uint8_t  reserved1;
    uint16_t reserved2;
};
static_assert(sizeof(Ipw2200Associate) == 40);

struct [[gnu::packed]] Ipw2200SupportedRates {
    uint8_t ieee_mode;
    uint8_t num_rates;
    uint8_t purpose;
    uint8_t reserved;
    uint8_t supported_rates[12];
};
static_assert(sizeof(Ipw2200SupportedRates) == 16);

struct [[gnu::packed]] Ipw2200ChanTxPower {
    uint8_t channel_number;
    int8_t  tx_power;
};

struct [[gnu::packed]] Ipw2200TxPower {
    uint8_t            num_channels;
    uint8_t            ieee_mode;
    Ipw2200ChanTxPower channels[37];
};
static_assert(sizeof(Ipw2200TxPower) == 76);

struct [[gnu::packed]] Ipw2200WepKey {
    uint8_t cmd_id;
    uint8_t seq_num;
    uint8_t key_index;
    uint8_t key_size;
    uint8_t key[16];
};
static_assert(sizeof(Ipw2200WepKey) == 20);

struct [[gnu::packed]] Ipw2200SensCalib {
    uint16_t beacon_rssi_raw;
    uint16_t reserved;
};
static_assert(sizeof(Ipw2200SensCalib) == 4);

// =========================================================================
// FullMAC Station Types & Constants
// =========================================================================
constexpr size_t   kIpwMaxBss         = 32u;
constexpr size_t   kIpwEthRxSlots     = 16u;
constexpr size_t   kIpwEthMaxFrame    = 1536u;
constexpr uint32_t kIpwScanTimeoutMs  = 4000u;
constexpr uint32_t kIpwAssocTimeoutMs = 6000u;
constexpr uint32_t kIpwEapolTimeoutMs = 8000u;
constexpr uint32_t kIpwReconnectMs    = 3000u;

constexpr uint8_t kRsnOui[3] = {0x00, 0x0F, 0xAC};
constexpr uint8_t kWpaOui[4] = {0x00, 0x50, 0xF2, 0x01};
constexpr uint8_t k5gChans[24] = {
    36, 40, 44, 48, 52, 56, 60, 64,
    100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140,
    149, 153, 157, 161, 165
};

enum class TargetAuth : uint8_t { kNone = 0, kOpen, kWep, kWpa };

struct IpwBssEntry {
    WifiBss    info{};
    uint16_t   cap = 0;
    uint16_t   beacon_interval = 100;
    uint32_t   tsf_lo = 0;
    uint32_t   tsf_hi = 0;
    uint8_t    rates[12]{};
    uint8_t    rates_len = 0;
    bool       has_ofdm = false;
    bool       has_rsn = false;
    bool       has_wpa = false;
    WifiCipher rsn_pairwise = WifiCipher::kNone;
    WifiCipher rsn_group    = WifiCipher::kNone;
    WifiCipher wpa_pairwise = WifiCipher::kNone;
    WifiCipher wpa_group    = WifiCipher::kNone;
    uint32_t   last_seen_ms = 0;
};

// =========================================================================
// Unified IPW2x00 FullMAC Driver State (base MUST be first for NicProbe)
// =========================================================================
struct Ipw2x00Dev {
    NicDev          base{}; // MUST be first member for NicProbe / nic_free
    abi::IoRing*    ring = nullptr;
    int32_t         rng_fd = -1;
    const ChipInfo* chip = nullptr;
    uintptr_t       mmio = 0;
    uint32_t        bdf = 0;
    uint32_t        irq = 0;
    uint8_t         mac[6]{};
    uint16_t        cur_freq_mhz = 2412u;
    uint8_t         cur_channel = 1u;
    bool            radio_on = true;
    bool            rf_killed = false;
    bool            is_2100 = false;
    bool            fw_running = false;
    bool            scanning = false;
    bool            adapter_enabled = false;

    // IPW2100 ordinal table & HW features
    uint32_t        ord_tab1_addr = 0;
    uint32_t        ord_tab1_size = 0;
    uint32_t        ord_tab2_addr = 0;
    uint32_t        ord_tab2_size = 0;
    bool            has_rfkill_hw = false;
    uint16_t        ipw2100_fw_ver = 0;

    // IPW2200 EEPROM & firmware info
    uint8_t         eeprom[256]{};
    uint32_t        ipw2200_fw_ver = 0;
    uint32_t        scan_seq = 0;
    uint8_t         tx_seq = 0;

    // IPW2100 DMA rings
    volatile Ipw2100Bd*     rx21_bd = nullptr;
    uint64_t                rx21_bd_pa = 0;
    volatile Ipw2100Status* rx21_st = nullptr;
    uint64_t                rx21_st_pa = 0;
    uint8_t*                rx21_bufs = nullptr;
    uint64_t                rx21_bufs_pa = 0;
    uint32_t                rx21_cur = 0;
    uint32_t                rx21_write = 0;

    volatile Ipw2100Bd*     tx21_bd = nullptr;
    uint64_t                tx21_bd_pa = 0;
    uint8_t*                tx21_bufs = nullptr;
    uint64_t                tx21_bufs_pa = 0;
    Ipw2100DataHeader*      tx21_hdrs = nullptr;
    uint64_t                tx21_hdrs_pa = 0;
    Ipw2100CmdHeader*       tx21_cmd = nullptr;
    uint64_t                tx21_cmd_pa = 0;
    uint32_t                tx21_next = 0;
    uint32_t                tx21_oldest = 0;
    uint32_t                tx21_cmd_seq = 0;

    // IPW2200 DMA rings
    volatile Ipw2200TfdFrame* cmd22_bd = nullptr;
    uint64_t                  cmd22_bd_pa = 0;
    uint32_t                  cmd22_write = 0;
    uint32_t                  cmd22_read = 0;

    volatile Ipw2200TfdFrame* tx22_bd = nullptr;
    uint64_t                  tx22_bd_pa = 0;
    uint8_t*                  tx22_bufs = nullptr;
    uint64_t                  tx22_bufs_pa = 0;
    uint32_t                  tx22_write = 0;
    uint32_t                  tx22_read = 0;

    uint8_t*                  aux22_bd = nullptr; // Queues 1..3 minimal rings
    uint64_t                  aux22_bd_pa = 0;

    uint8_t*                  rx22_bufs = nullptr;
    uint64_t                  rx22_bufs_pa = 0;
    uint32_t                  rx22_read = 0;
    uint32_t                  rx22_write = 0;
    uint8_t                   rx22_slot_buf[kIpw2200RxRing]{};
    uint8_t                   rx22_free_pool[kIpw2200RxRing]{};
    uint32_t                  rx22_free_head = 0;
    uint32_t                  rx22_free_tail = 0;
    uint32_t                  rx22_free_count = 0;

    // FullMAC Station State
    WifiState       state = WifiState::kIdle;
    const char*     last_error = nullptr;
    bool            auto_reconnect = true;
    bool            fw_associated = false;
    bool            pending_connect = false;
    bool            has_target = false;

    TargetAuth      target_auth = TargetAuth::kNone;
    uint8_t         target_ssid[32]{};
    uint8_t         target_ssid_len = 0;
    uint8_t         wep_key[13]{};
    uint8_t         wep_key_len = 0;
    uint8_t         pmk[32]{};
    bool            have_pmk = false;

    uint8_t         bssid[6]{};
    int16_t         rssi_dbm = 0;
    uint16_t        tx_rate_mbps = 0;
    WifiSec         active_sec = WifiSec::kOpen;
    WifiCipher      pairwise_cipher = WifiCipher::kNone;
    WifiCipher      group_cipher = WifiCipher::kNone;
    bool            wep_shared_key = false;
    uint8_t         assoc_ieee_mode = kIpw2200ModeG;
    bool            assoc_short_pre = false;
    Ipw2200Associate last_assoc_req{};

    // RSN/WPA IE & 4-Way / Group Key Handshake State
    uint8_t         sec_ie[32]{};
    size_t          sec_ie_len = 0;
    uint8_t         snonce[32]{};
    uint8_t         anonce[32]{};
    uint8_t         ptk[64]{}; // KCK[16], KEK[16], TK[16], RX_MIC[8], TX_MIC[8]
    bool            ptk_valid = false;
    uint8_t         gtk[32]{}; // TK[16], RX_MIC[8], TX_MIC[8]
    uint8_t         gtk_id = 1;
    bool            gtk_valid = false;
    uint64_t        tx_pn = 1;
    uint64_t        rx_pn_unicast[16]{};
    uint16_t        rx_pn_unicast_init_mask = 0;
    uint64_t        rx_pn_group = 0;
    bool            rx_pn_group_init = false;
    uint32_t        wep_iv = 1;
    uint64_t        last_eapol_replay = 0;
    bool            have_eapol_replay = false;
    uint16_t        dot11_tx_seq = 0;

    // Timers
    uint32_t        last_now_ms = 0;
    uint32_t        scan_deadline_ms = 0;
    uint32_t        state_deadline_ms = 0;
    uint32_t        reconnect_after_ms = 0;

    // Deferred events (raised during RX ring drain, acted upon safely outside RX loop)
    bool            ev_scan_done = false;
    bool            ev_fw_auth = false;
    bool            ev_fw_assoc = false;
    bool            ev_fw_lost = false;
    bool            ev_beacon_loss = false;

    // Scan BSS table
    IpwBssEntry     bss_list[kIpwMaxBss]{};
    size_t          bss_count = 0;

    // Decrypted 802.3 Ethernet RX queue delivered to net-srv
    uint8_t         eth_rx_buf[kIpwEthRxSlots][kIpwEthMaxFrame]{};
    uint16_t        eth_rx_len[kIpwEthRxSlots]{};
    uint8_t         eth_rx_head = 0;
    uint8_t         eth_rx_tail = 0;

    // Stats & diagnostic counters
    uint64_t        tx_frames = 0;
    uint64_t        rx_frames = 0;
    uint32_t        tx_mgmt = 0;
    uint32_t        rx_mgmt = 0;
    uint32_t        tx_crypto_err = 0;
    uint32_t        rx_group_pn = 0;
    uint32_t        rx_unicast_pn = 0;
    uint32_t        rx_group_invalid = 0;
    uint32_t        rx_unicast_invalid = 0;
    uint32_t        rx_group_ok = 0;
    uint32_t        rx_crypto_err = 0;
    uint32_t        irq_count = 0;
    uint32_t        rx_ok = 0;
    uint32_t        rx_drop = 0;
    uint32_t        tx_ok = 0;
    uint32_t        tx_drop = 0;
    uint32_t        cmd_ok = 0;
    uint32_t        cmd_err = 0;
    uint32_t        fw_errors = 0;
};

// =========================================================================
// Shared Utility & 802.11 IE / Crypto Helpers
// =========================================================================
inline Ipw2x00Dev* ipw_self(NicDev* nic) {
    return reinterpret_cast<Ipw2x00Dev*>(nic);
}

inline uint32_t ipw_now_ms(abi::IoRing& ring) {
    const uint64_t us = usr::clock_us(ring);
    return us ? static_cast<uint32_t>(us / 1000u) : 0u;
}

inline bool time_due(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

inline uint64_t rd_be64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v = (v << 8) | p[i];
    return v;
}

bool is_zero_mac(const uint8_t m[6]) {
    return (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0u;
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool decode_hex(const char* s, size_t n, uint8_t* out, size_t out_len) {
    if (n != out_len * 2u) return false;
    for (size_t i = 0u; i < out_len; ++i) {
        const int hi = hex_nibble(s[i * 2u]);
        const int lo = hex_nibble(s[i * 2u + 1u]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

WifiCipher suite_to_cipher(uint8_t suite) {
    switch (suite) {
    case wifi::kCipherWep40:  return WifiCipher::kWep40;
    case wifi::kCipherWep104: return WifiCipher::kWep104;
    case wifi::kCipherTkip:   return WifiCipher::kTkip;
    case wifi::kCipherCcmp:   return WifiCipher::kCcmp;
    default:                  return WifiCipher::kNone;
    }
}

uint8_t cipher_to_suite(WifiCipher c) {
    switch (c) {
    case WifiCipher::kWep40:  return wifi::kCipherWep40;
    case WifiCipher::kWep104: return wifi::kCipherWep104;
    case WifiCipher::kTkip:   return wifi::kCipherTkip;
    case WifiCipher::kCcmp:   return wifi::kCipherCcmp;
    default:                  return wifi::kCipherCcmp;
    }
}

void parse_rsn_or_wpa(const uint8_t* body, size_t len, const uint8_t oui[3],
                      WifiCipher* group_out, WifiCipher* pairwise_out) {
    if (len < 6u) return;
    if (abi::rd_le16(body) != 1u) return;
    size_t pos = 2u;
    if (pos + 4u > len) return;
    if (__builtin_memcmp(body + pos, oui, 3u) == 0) *group_out = suite_to_cipher(body[pos + 3u]);
    pos += 4u;
    if (pos + 2u > len) return;
    const uint16_t pw_count = abi::rd_le16(body + pos);
    pos += 2u;
    WifiCipher best = WifiCipher::kNone;
    for (uint16_t i = 0u; i < pw_count && pos + 4u <= len; ++i, pos += 4u) {
        if (__builtin_memcmp(body + pos, oui, 3u) != 0) continue;
        const WifiCipher c = suite_to_cipher(body[pos + 3u]);
        if (c == WifiCipher::kCcmp || (best == WifiCipher::kNone && c == WifiCipher::kTkip)) best = c;
    }
    if (best != WifiCipher::kNone) *pairwise_out = best;
}

void build_rsn_ie(WifiCipher group, WifiCipher pairwise, uint8_t out[32], size_t* out_len) {
    uint8_t* p = out;
    *p++ = wifi::kIeRsn;
    *p++ = 20u;
    abi::wr_le16(p, 1u); p += 2;
    __builtin_memcpy(p, kRsnOui, 3u); p[3] = cipher_to_suite(group); p += 4;
    abi::wr_le16(p, 1u); p += 2;
    __builtin_memcpy(p, kRsnOui, 3u); p[3] = cipher_to_suite(pairwise); p += 4;
    abi::wr_le16(p, 1u); p += 2;
    __builtin_memcpy(p, kRsnOui, 3u); p[3] = wifi::kAkmPsk; p += 4;
    abi::wr_le16(p, 0u); p += 2;
    *out_len = static_cast<size_t>(p - out);
}

void build_wpa_ie(WifiCipher group, WifiCipher pairwise, uint8_t out[32], size_t* out_len) {
    uint8_t* p = out;
    *p++ = wifi::kIeVendor;
    *p++ = 22u;
    __builtin_memcpy(p, kWpaOui, 4u); p += 4;
    abi::wr_le16(p, 1u); p += 2;
    __builtin_memcpy(p, kWpaOui, 3u); p[3] = cipher_to_suite(group); p += 4;
    abi::wr_le16(p, 1u); p += 2;
    __builtin_memcpy(p, kWpaOui, 3u); p[3] = cipher_to_suite(pairwise); p += 4;
    abi::wr_le16(p, 1u); p += 2;
    __builtin_memcpy(p, kWpaOui, 3u); p[3] = wifi::kAkmPsk; p += 4;
    *out_len = static_cast<size_t>(p - out);
}

void compute_eapol_mic(uint16_t key_ver, const uint8_t kck[16], const uint8_t* eapol, size_t len, uint8_t mic_out[16]) {
    if (key_ver == wifi::kKeyInfoVerHmacMd5) {
        crypto::hmac<crypto::Md5>(mic_out, kck, 16u, eapol, len);
    } else {
        uint8_t full[20];
        crypto::hmac<crypto::Sha1>(full, kck, 16u, eapol, len);
        __builtin_memcpy(mic_out, full, 16u);
    }
}

bool extract_gtk_from_kde(const uint8_t* data, size_t len, uint8_t* gtk_out, size_t* gtk_len_out, uint8_t* key_id_out) {
    size_t pos = 0u;
    while (pos + 2u <= len) {
        const uint8_t tag = data[pos];
        const uint8_t dlen = data[pos + 1u];
        if (tag == 0xDDu && dlen == 0u) break;
        if (pos + 2u + dlen > len) break;
        if (tag == 0xDDu && dlen >= 6u &&
            data[pos + 2u] == 0x00u && data[pos + 3u] == 0x0Fu &&
            data[pos + 4u] == 0xACu && data[pos + 5u] == 0x01u) {
            const uint8_t kid = static_cast<uint8_t>(data[pos + 6u] & 3u);
            const size_t klen = static_cast<size_t>(dlen - 6u);
            if (klen == 16u || klen == 32u) {
                __builtin_memcpy(gtk_out, data + pos + 8u, klen);
                *gtk_len_out = klen;
                *key_id_out = kid;
                return true;
            }
        }
        pos += 2u + dlen;
    }
    return false;
}

void rc4_wpa1_key_decrypt(const uint8_t kek[16], const uint8_t iv[16], const uint8_t* in, uint8_t* out, size_t len) {
    uint8_t rc4key[32];
    __builtin_memcpy(rc4key, iv, 16u);
    __builtin_memcpy(rc4key + 16u, kek, 16u);
    crypto::Rc4 rc4(rc4key, sizeof(rc4key));
    rc4.skip(256u); // WPA1 requires discarding first 256 keystream bytes
    rc4.crypt(out, in, len);
}

bool ipw_fill_random(Ipw2x00Dev* d, uint8_t* dst, size_t len) {
    return d->ring && usr::try_random(*d->ring, d->rng_fd, dst, len);
}

bool ipw_rf_kill_active(Ipw2x00Dev* d) {
    if (d->is_2100) {
        if (!d->has_rfkill_hw) {
            d->rf_killed = false;
            return false;
        }
        uint32_t val = 0u;
        for (uint32_t i = 0u; i < 5u; ++i) {
            delay_us(40u);
            const uint32_t reg = r32(d->mmio, kIpwGpioReg);
            val = (val << 1) | ((reg & kIpwGpioRfKill) ? 0u : 1u);
        }
        d->rf_killed = (val == 0u);
        return d->rf_killed;
    }
    // IPW2200/2915: bit 16 == 0 means hardware RF kill is active
    d->rf_killed = ((r32(d->mmio, kIpwGpioReg) & kIpwGpioRfKill) == 0u);
    return d->rf_killed;
}

void ipw_reset_crypto_state(Ipw2x00Dev* d) {
    d->ptk_valid = false;
    d->gtk_valid = false;
    d->have_eapol_replay = false;
    d->last_eapol_replay = 0u;
    d->tx_pn = 1u;
    __builtin_memset(d->rx_pn_unicast, 0, sizeof(d->rx_pn_unicast));
    d->rx_pn_unicast_init_mask = 0u;
    d->rx_pn_group = 0u;
    d->rx_pn_group_init = false;
}

// Forward declarations for shared RX/event dispatch
void ipw_handle_rx_80211(Ipw2x00Dev* d, const uint8_t* frame, size_t len,
                         int16_t rssi_dbm, uint8_t rx_ch, bool is_5g, uint32_t now_ms);
bool ipw_send_data_80211(Ipw2x00Dev* d, const uint8_t da[6], const uint8_t sa[6],
                         const uint8_t* plain, size_t plain_len, bool encrypt);

// =========================================================================
// IPW2100 Implementation (HW Init, Ordinals, Commands, FullMAC Assoc/Scan/Data)
// =========================================================================
bool ipw2100_sw_reset_and_clock(uintptr_t mmio) {
    w32(mmio, kIpwResetReg, kIpwResetSwReset);
    if (!poll_bit(mmio, kIpwResetReg, kIpwResetPrinceton, kIpwResetPrinceton, 10000u)) {
        return false;
    }
    w32(mmio, kIpwGpCntrl, kIpwGpInitDone);
    if (!poll_bit(mmio, kIpwGpCntrl, kIpwGpClockReady, kIpwGpClockReady, 200000u)) {
        return false;
    }
    set_bits(mmio, kIpwGpCntrl, kIpwGpHostAllowsStandby);
    return true;
}

bool ipw2100_verify_hw(uintptr_t mmio) {
    for (uint32_t addr = kIpwDoaDebugStart; addr < kIpwDoaDebugEnd; addr += 4u) {
        if (r32(mmio, addr) != kIpwDoaDebugValue) return false;
    }
    constexpr uint32_t kTest1 = 0x76543210u;
    constexpr uint32_t kTest2 = 0xFEDCBA98u;
    for (uint32_t i = 0u; i < 5u; ++i) {
        w32(mmio, kIpwSharedLowerBound + 0x30u, kTest1);
        w32(mmio, kIpwSharedLowerBound + 0x34u, kTest2);
        if (r32(mmio, kIpwSharedLowerBound + 0x30u) == kTest1 &&
            r32(mmio, kIpwSharedLowerBound + 0x34u) == kTest2) {
            return true;
        }
    }
    return false;
}

bool ipw2100_load_ucode(uintptr_t mmio, const uint8_t* uc, uint32_t uc_size) {
    if (!uc || uc_size < 2u || (uc_size & 1u) != 0u) return false;

    // Symbol control
    ipw_write_indirect16(mmio, kIpw2100ControlReg, 0x0703u); (void)r32(mmio, 0u);
    ipw_write_indirect16(mmio, kIpw2100ControlReg, 0x0707u); (void)r32(mmio, 0u);

    // HW config: FIFO width = 16
    ipw_write_indirect8(mmio, 0x00210014u, 0x72u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210014u, 0x72u); (void)r32(mmio, 0u);

    // EN_CS_ACCESS reset control store pointer
    ipw_write_indirect8(mmio, 0x00210000u, 0x40u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210000u, 0x00u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210000u, 0x40u); (void)r32(mmio, 0u);

    // Stream microcode into Symbol baseband
    for (uint32_t i = 0u; i < uc_size; i += 2u) {
        ipw_write_indirect8(mmio, 0x00210010u, uc[i]);
        ipw_write_indirect8(mmio, 0x00210010u, uc[i + 1u]);
    }

    // Reset CS pointer & first enable (flushes garbage in RX FIFO)
    ipw_write_indirect8(mmio, 0x00210000u, 0x00u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210000u, 0x00u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210000u, 0x80u); (void)r32(mmio, 0u);

    // Reset external baseband reg & re-apply HW config
    ipw_write_indirect16(mmio, kIpw2100ControlReg, 0x0703u); (void)r32(mmio, 0u);
    ipw_write_indirect16(mmio, kIpw2100ControlReg, 0x0707u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210014u, 0x72u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210014u, 0x72u); (void)r32(mmio, 0u);

    // Second enable
    ipw_write_indirect8(mmio, 0x00210000u, 0x00u); (void)r32(mmio, 0u);
    ipw_write_indirect8(mmio, 0x00210000u, 0x80u);

    // Wait for Symbol enabled bit
    bool enabled = false;
    for (uint32_t i = 0u; i < 20u; ++i) {
        delay_us(10u);
        if (ipw_read_indirect8(mmio, 0x00210000u) & 0x01u) {
            enabled = true;
            break;
        }
    }
    if (!enabled) return false;

    // Read 28-byte symbol_alive_response (14 LE 16-bit words from 0x210004)
    uint8_t resp[28]{};
    for (uint32_t i = 0u; i < 30u; ++i) {
        for (uint32_t j = 0u; j < 14u; ++j) {
            abi::wr_le16(resp + j * 2u, ipw_read_indirect16(mmio, 0x00210004u));
        }
        // byte 0 = cmd_id (1), byte 27 = ucode_valid (1)
        if (resp[0] == 1u && resp[27] == 1u) return true;
        delay_us(10u);
    }
    return false;
}

bool ipw2100_load_fw_chunks(uintptr_t mmio, const uint8_t* fw, uint32_t fw_size) {
    uint32_t off = 0u;
    while (off < fw_size) {
        if (fw_size - off < 6u) return false;
        const uint32_t addr = abi::rd_le32(fw + off);
        const uint16_t len = abi::rd_le16(fw + off + 4u);
        off += 6u;
        if (len > 32u || len > fw_size - off) return false;
        ipw_write_sram_block(mmio, addr, fw + off, len);
        off += len;
    }
    return true;
}

void ipw2100_init_ordinals(Ipw2x00Dev* d) {
    d->ord_tab1_addr = r32(d->mmio, kIpw2100OrdTable1);
    d->ord_tab2_addr = r32(d->mmio, kIpw2100OrdTable2);
    if (d->ord_tab1_addr) d->ord_tab1_size = ipw_read_indirect32(d->mmio, d->ord_tab1_addr);
    if (d->ord_tab2_addr) d->ord_tab2_size = ipw_read_indirect32(d->mmio, d->ord_tab2_addr) & 0xFFFFu;
}

bool ipw2100_get_ordinal(const Ipw2x00Dev* d, uint32_t ord, void* out, uint32_t* len) {
    if (!d->ord_tab1_addr || !out || !len) return false;
    if (ord >= 1u && ord < d->ord_tab1_size) {
        if (*len < 4u) return false;
        const uint32_t addr = ipw_read_indirect32(d->mmio, d->ord_tab1_addr + (ord << 2));
        const uint32_t val = ipw_read_indirect32(d->mmio, addr);
        __builtin_memcpy(out, &val, sizeof(val));
        *len = 4u;
        return true;
    }
    if (ord >= kIpw2100OrdTab2Start && ord < kIpw2100OrdTab2Start + d->ord_tab2_size) {
        const uint32_t idx = ord - kIpw2100OrdTab2Start;
        const uint32_t addr = ipw_read_indirect32(d->mmio, d->ord_tab2_addr + (idx << 3));
        const uint32_t finfo = ipw_read_indirect32(d->mmio, d->ord_tab2_addr + (idx << 3) + 4u);
        const uint32_t field_len = finfo & 0xFFFFu;
        const uint32_t field_cnt = (finfo >> 16) & 0xFFFFu;
        const uint32_t total = field_len * field_cnt;
        if (total > *len) return false;
        *len = total;
        if (total > 0u) ipw_read_sram_block(d->mmio, addr, static_cast<uint8_t*>(out), total);
        return true;
    }
    return false;
}

bool ipw2100_set_ordinal(const Ipw2x00Dev* d, uint32_t ord, uint32_t val) {
    if (!d->ord_tab1_addr || ord < 1u || ord >= d->ord_tab1_size) return false;
    const uint32_t addr = ipw_read_indirect32(d->mmio, d->ord_tab1_addr + (ord << 2));
    ipw_write_indirect32(d->mmio, addr, val);
    return true;
}

void ipw2100_query_assoc_ordinals(Ipw2x00Dev* d) {
    uint8_t bssid[6]{};
    uint32_t blen = 6u;
    if (ipw2100_get_ordinal(d, kIpw2100OrdAssnApBssid, bssid, &blen) && !is_zero_mac(bssid)) {
        __builtin_memcpy(d->bssid, bssid, 6u);
    }
    uint32_t ch = 0u;
    uint32_t len = sizeof(ch);
    if (ipw2100_get_ordinal(d, kIpw2100OrdOurFreq, &ch, &len) && ch >= 1u && ch <= 14u) {
        d->cur_channel = static_cast<uint8_t>(ch);
        d->cur_freq_mhz = channel_to_freq(d->cur_channel, 0u);
    }
    uint32_t rate = 0u;
    len = sizeof(rate);
    if (ipw2100_get_ordinal(d, kIpw2100OrdCurrTxRate, &rate, &len)) {
        switch (rate & 0x0Fu) {
        case 0x01u: d->tx_rate_mbps = 1u; break;
        case 0x02u: d->tx_rate_mbps = 2u; break;
        case 0x04u: d->tx_rate_mbps = 5u; break;
        case 0x08u: d->tx_rate_mbps = 11u; break;
        default:    d->tx_rate_mbps = 11u; break;
        }
    }
    uint32_t rssi = 0u;
    len = sizeof(rssi);
    if (ipw2100_get_ordinal(d, kIpw2100OrdRssiAvgCurr, &rssi, &len) && rssi != 0u) {
        d->rssi_dbm = static_cast<int16_t>(rssi & 0xFFu) - 98;
    }
}

void ipw2100_handle_status_change(Ipw2x00Dev* d, uint32_t st) {
    if (st == kIpw2100StateRfKill) {
        d->rf_killed = true;
        d->fw_associated = false;
        d->ev_fw_lost = true;
    } else if (st == kIpw2100StateScanning) {
        d->scanning = true;
    } else if (st == kIpw2100StateScanDone) {
        d->scanning = false;
        d->ev_scan_done = true;
    } else if (st == kIpw2100StateAssociated) {
        ipw2100_query_assoc_ordinals(d);
        d->fw_associated = true;
        d->ev_fw_assoc = true;
    } else if (st == kIpw2100StateAssnLost) {
        d->fw_associated = false;
        d->ev_fw_lost = true;
    }
}

void ipw2100_reclaim_tx(Ipw2x00Dev* d) {
    const uint32_t hw_r = r32(d->mmio, kIpw2100TxReadIdx);
    if (hw_r < kIpw2100TxRing) d->tx21_oldest = hw_r;
}

uint32_t ipw2100_tx_free_bds(const Ipw2x00Dev* d) {
    return (d->tx21_oldest + kIpw2100TxRing - d->tx21_next - 1u) % kIpw2100TxRing;
}

void ipw2100_init_queues_hw(Ipw2x00Dev* d) {
    for (uint32_t i = 0u; i < kIpw2100RxRing; ++i) {
        const uint32_t buf_pa = static_cast<uint32_t>(d->rx21_bufs_pa + static_cast<uint64_t>(i) * kIpw2100RxBufStride);
        d->rx21_bd[i].host_addr = abi::cpu_to_le32(buf_pa);
        d->rx21_bd[i].buf_length = abi::cpu_to_le32(kIpw2100RxNicBufLen);
        d->rx21_bd[i].status = 0u;
        d->rx21_bd[i].num_fragments = 0u;
        d->rx21_st[i].frame_size = 0u;
        d->rx21_st[i].status_fields = 0u;
        d->rx21_st[i].flags = 0u;
        d->rx21_st[i].rssi = 0u;
    }
    d->rx21_cur = 0u;
    d->rx21_write = kIpw2100RxRing - 1u;
    d->tx21_next = 0u;
    d->tx21_oldest = 0u;
    nic_dma_wmb();

    // TX queue CSRs
    w32(d->mmio, kIpw2100TxBdBase, static_cast<uint32_t>(d->tx21_bd_pa));
    w32(d->mmio, kIpw2100TxBdSize, kIpw2100TxRing);
    w32(d->mmio, kIpw2100TxReadIdx, 0u);
    w32(d->mmio, kIpw2100TxWriteIdx, 0u);

    // RX queue & status queue CSRs
    w32(d->mmio, kIpw2100RxBdBase, static_cast<uint32_t>(d->rx21_bd_pa));
    w32(d->mmio, kIpw2100RxBdSize, kIpw2100RxRing);
    w32(d->mmio, kIpw2100RxReadIdx, 0u);
    w32(d->mmio, kIpw2100RxWriteIdx, d->rx21_write);
    w32(d->mmio, kIpw2100RxStatusBase, static_cast<uint32_t>(d->rx21_st_pa));
}

bool ipw2100_send_cmd(Ipw2x00Dev* d, uint32_t cmd_id, const void* params, uint32_t param_len,
                      uint32_t timeout_ms = 500u) {
    if (!d->fw_running || param_len > sizeof(d->tx21_cmd->host_command_params_reg)) return false;

    ipw2100_reclaim_tx(d);
    if (ipw2100_tx_free_bds(d) < 3u) {
        ++d->cmd_err;
        return false;
    }

    __builtin_memset(d->tx21_cmd, 0, sizeof(Ipw2100CmdHeader));
    d->tx21_cmd->host_command_reg = abi::cpu_to_le32(cmd_id);
    d->tx21_cmd->host_command_reg1 = 0u;
    d->tx21_cmd->sequence = abi::cpu_to_le32(++d->tx21_cmd_seq);
    d->tx21_cmd->host_command_len_reg = abi::cpu_to_le32(param_len);
    if (params && param_len > 0u) {
        __builtin_memcpy(d->tx21_cmd->host_command_params_reg, params, param_len);
    }

    const uint32_t idx = d->tx21_next;
    volatile Ipw2100Bd& bd = d->tx21_bd[idx];
    bd.host_addr = abi::cpu_to_le32(static_cast<uint32_t>(d->tx21_cmd_pa));
    bd.buf_length = abi::cpu_to_le32(sizeof(Ipw2100CmdHeader));
    bd.num_fragments = 1u;
    bd.status = kIpw2100BdTxCommand | kIpw2100BdIntEnable;

    d->tx21_next = (idx + 1u) % kIpw2100TxRing;
    nic_dma_wmb();
    w32(d->mmio, kIpw2100TxWriteIdx, d->tx21_next);

    // Poll RX ring for COMMAND_STATUS_VAL completion while preserving status changes
    bool done = false;
    for (uint32_t elapsed = 0u; elapsed < timeout_ms * 1000u; elapsed += 50u) {
        const uint32_t inta = r32(d->mmio, kIpwInta);
        if (inta && inta != 0xFFFFFFFFu) {
            if (inta & (kIpwIntaFatalError | kIpwIntaParityError)) {
                w32(d->mmio, kIpwInta, inta & (kIpwIntaFatalError | kIpwIntaParityError));
                ++d->fw_errors;
                ++d->cmd_err;
                return false;
            }
            if (inta & (kIpw2100IntaTxXfer | kIpw2100IntaTxComplete | kIpw2100IntaRxXfer)) {
                w32(d->mmio, kIpwInta, inta & (kIpw2100IntaTxXfer | kIpw2100IntaTxComplete | kIpw2100IntaRxXfer));
            }
        }

        ipw2100_reclaim_tx(d);

        const uint32_t hw_rx = r32(d->mmio, kIpw2100RxReadIdx);
        if (hw_rx < kIpw2100RxRing) {
            while (d->rx21_cur != hw_rx) {
                nic_dma_rmb();
                const uint32_t slot = d->rx21_cur;
                const uint32_t flen = abi::le32_to_cpu(d->rx21_st[slot].frame_size);
                const uint16_t st = abi::le16_to_cpu(d->rx21_st[slot].status_fields) & kIpw2100StatTypeMask;
                const uint8_t* buf = d->rx21_bufs + static_cast<size_t>(slot) * kIpw2100RxBufStride;

                if (st == kIpw2100StatCmdStatus) {
                    done = true;
                } else if (st == kIpw2100StatStatusChange && flen >= 4u) {
                    ipw2100_handle_status_change(d, abi::rd_le32(buf));
                } else if (st == kIpw2100StatP80211Data || st == kIpw2100StatP8023Data) {
                    if (d->tx21_oldest == d->tx21_next) {
                        done = true;
                        break;
                    }
                    // Preserve incoming mgmt/data frames by processing them if we must advance RX
                    const uint8_t flags = d->rx21_st[slot].flags;
                    const int16_t rssi = static_cast<int16_t>(d->rx21_st[slot].rssi) - 98;
                    if ((flags & kIpw2100StatFlagCrcErr) == 0u && flen >= 16u && flen <= kIpw2100RxNicBufLen) {
                        ipw_handle_rx_80211(d, buf, flen, rssi, d->cur_channel, false, d->last_now_ms);
                    }
                }
                d->rx21_bd[slot].status = 0u;
                d->rx21_st[slot].status_fields = 0u;
                d->rx21_write = slot;
                d->rx21_cur = (slot + 1u) % kIpw2100RxRing;
                nic_dma_wmb();
                w32(d->mmio, kIpw2100RxWriteIdx, d->rx21_write);
                if (done) break;
            }
        }
        if (done) break;
        delay_us(50u);
    }

    if (done) {
        ++d->cmd_ok;
        delay_us(2000u); // IPW2100 firmware command settle delay
        return true;
    }
    ++d->cmd_err;
    return false;
}

bool ipw2100_wait_card_state(Ipw2x00Dev* d, uint32_t want_disabled) {
    for (uint32_t us = 0u; us < 100000u; us += 100u) {
        uint32_t st = 0u;
        uint32_t len = sizeof(st);
        if (ipw2100_get_ordinal(d, kIpw2100OrdCardDisabled, &st, &len)) {
            if (st == want_disabled) {
                d->adapter_enabled = (want_disabled == 0u);
                return true;
            }
        }
        delay_us(100u);
    }
    return false;
}

bool ipw2100_disable_adapter(Ipw2x00Dev* d) {
    if (!d->adapter_enabled) return true;
    if (!ipw2100_send_cmd(d, kIpw2100CmdCardDisable, nullptr, 0u)) return false;
    return ipw2100_wait_card_state(d, 1u);
}

bool ipw2100_enable_adapter(Ipw2x00Dev* d) {
    if (d->adapter_enabled) return true;
    if (ipw_rf_kill_active(d)) return false;
    if (!ipw2100_send_cmd(d, kIpw2100CmdHostComplete, nullptr, 0u)) return false;
    return ipw2100_wait_card_state(d, 0u);
}

bool ipw2100_send_sys_config(Ipw2x00Dev* d, bool batch_mode) {
    if (!batch_mode) (void)ipw2100_disable_adapter(d);

    uint32_t ibss_mask = 0x87FFu;
    uint32_t len = sizeof(ibss_mask);
    (void)ipw2100_get_ordinal(d, kIpw2100OrdEepromIbssCh, &ibss_mask, &len);

    // FullMAC Infrastructure BSS mode (no monitor bit!)
    uint32_t cfg[3];
    const uint32_t flags = kIpw2100CfgBssMask | kIpw2100CfgIbssMask |
                           kIpw2100Cfg8021xEnable | kIpw2100CfgPreambleAuto;
    cfg[0] = abi::cpu_to_le32(flags);
    cfg[1] = abi::cpu_to_le32(kIpw2100RegChanMask);
    cfg[2] = abi::cpu_to_le32(kIpw2100RegChanMask & ibss_mask);

    const bool ok = ipw2100_send_cmd(d, kIpw2100CmdSystemConfig, cfg, sizeof(cfg));
    if (!batch_mode) (void)ipw2100_enable_adapter(d);
    return ok;
}

bool ipw2100_set_essid_hw(Ipw2x00Dev* d, const uint8_t* ssid, uint8_t ssid_len, bool allow_assoc, bool batch_mode) {
    if (!batch_mode) (void)ipw2100_disable_adapter(d);

    uint8_t buf[32]{};
    uint32_t len = ssid_len;
    if (ssid && ssid_len > 0u) {
        if (len > 32u) len = 32u;
        __builtin_memcpy(buf, ssid, len);
    } else if (!allow_assoc) {
        // Linux ipw2100_set_essid workaround: FW ignores NOASSOCIATE with empty SSID,
        // so use a bogus 32-byte SSID when disassociated/idle.
        for (uint32_t i = 0u; i < 32u; ++i) buf[i] = static_cast<uint8_t>(0x18u + i);
        len = 32u;
    }

    const bool ok = ipw2100_send_cmd(d, kIpw2100CmdSsid, buf, len);
    if (!batch_mode) (void)ipw2100_enable_adapter(d);
    return ok;
}

bool ipw2100_set_scan_options(Ipw2x00Dev* d, bool allow_assoc, bool mixed_cell) {
    uint32_t flags = 0u;
    if (!allow_assoc) flags |= kIpw2100ScanNoAssociate;
    if (mixed_cell) flags |= kIpw2100ScanMixedCell;
    const uint32_t opts[2] = {abi::cpu_to_le32(flags), abi::cpu_to_le32(kIpw2100RegChanMask)};
    return ipw2100_send_cmd(d, kIpw2100CmdSetScanOpts, opts, sizeof(opts));
}

bool ipw2100_start_scan(Ipw2x00Dev* d) {
    if (!d->fw_running || !d->radio_on || d->rf_killed) return false;
    if (!d->adapter_enabled && !ipw2100_enable_adapter(d)) return false;
    (void)ipw2100_set_scan_options(d, d->fw_associated, d->active_sec != WifiSec::kOpen);
    const uint32_t p = 0u;
    if (ipw2100_send_cmd(d, kIpw2100CmdBroadcastScan, &p, sizeof(p))) {
        d->scanning = true;
        return true;
    }
    return false;
}

bool ipw2100_start_assoc(Ipw2x00Dev* d, const IpwBssEntry* bss) {
    if (!d->fw_running || !d->radio_on || d->rf_killed) return false;

    (void)ipw2100_disable_adapter(d);

    // 1. Security information
    Ipw2100SecurityInfo sec{};
    uint32_t ciphers = kIpw2100CipherNone;
    if (d->active_sec == WifiSec::kWep) {
        ciphers = kIpw2100CipherWep40 | kIpw2100CipherWep104;
    } else if (d->active_sec == WifiSec::kWpa) {
        ciphers = kIpw2100CipherWep40 | kIpw2100CipherWep104 | kIpw2100CipherTkip;
    } else if (d->active_sec == WifiSec::kWpa2) {
        ciphers = kIpw2100CipherWep40 | kIpw2100CipherWep104 | kIpw2100CipherTkip | kIpw2100CipherCcmp;
    }
    sec.allowed_ciphers = abi::cpu_to_le32(ciphers);
    sec.version = 0u;
    sec.auth_mode = (d->active_sec == WifiSec::kWep && d->wep_shared_key) ? kIpw2100AuthShared : kIpw2100AuthOpen;
    sec.replay_counters_number = 0u;
    sec.unicast_using_group = 0u;
    (void)ipw2100_send_cmd(d, kIpw2100CmdSetSecInfo, &sec, sizeof(sec));

    // 2. WEP keys / WPA IE / Privacy flags
    if (d->active_sec == WifiSec::kWep && (d->wep_key_len == 5u || d->wep_key_len == 13u)) {
        Ipw2100WepKey wk{};
        wk.idx = 0u;
        wk.len = d->wep_key_len;
        __builtin_memcpy(wk.key, d->wep_key, d->wep_key_len);
        (void)ipw2100_send_cmd(d, kIpw2100CmdWepKeyInfo, &wk, sizeof(wk));
        const uint32_t idx = abi::cpu_to_le32(0u);
        (void)ipw2100_send_cmd(d, kIpw2100CmdWepKeyIndex, &idx, sizeof(idx));
        const uint32_t wf = abi::cpu_to_le32(kIpw2100PrivacyCapable);
        (void)ipw2100_send_cmd(d, kIpw2100CmdWepFlags, &wf, sizeof(wf));
    } else if ((d->active_sec == WifiSec::kWpa || d->active_sec == WifiSec::kWpa2) && d->sec_ie_len > 0u) {
        const uint32_t wf = abi::cpu_to_le32(kIpw2100PrivacyCapable);
        (void)ipw2100_send_cmd(d, kIpw2100CmdWepFlags, &wf, sizeof(wf));

        Ipw2100WpaAssocFrame wpa{};
        wpa.fixed_ie_mask = 0u;
        const uint32_t vlen = (d->sec_ie_len <= sizeof(wpa.var_ie)) ? static_cast<uint32_t>(d->sec_ie_len) : static_cast<uint32_t>(sizeof(wpa.var_ie));
        wpa.var_ie_len = abi::cpu_to_le32(vlen);
        __builtin_memcpy(wpa.var_ie, d->sec_ie, vlen);
        (void)ipw2100_send_cmd(d, kIpw2100CmdSetWpaIe, &wpa, sizeof(wpa));
    } else {
        const uint32_t wf = abi::cpu_to_le32(0u);
        (void)ipw2100_send_cmd(d, kIpw2100CmdWepFlags, &wf, sizeof(wf));
    }

    // 3. Mandatory BSSID (if known from scan) + ESSID + Scan options (allow association)
    if (bss && !is_zero_mac(bss->info.bssid)) {
        (void)ipw2100_send_cmd(d, kIpw2100CmdMandatoryBssid, bss->info.bssid, 6u);
    } else {
        (void)ipw2100_send_cmd(d, kIpw2100CmdMandatoryBssid, nullptr, 0u);
    }
    (void)ipw2100_set_essid_hw(d, d->target_ssid, d->target_ssid_len, true, true);
    (void)ipw2100_set_scan_options(d, true, d->active_sec != WifiSec::kOpen);

    // 4. Re-enable adapter so firmware initiates 802.11 auth + assoc
    return ipw2100_enable_adapter(d);
}

void ipw2100_disassociate(Ipw2x00Dev* d) {
    if (!d->fw_running) return;
    if (d->fw_associated && !is_zero_mac(d->bssid)) {
        (void)ipw2100_send_cmd(d, kIpw2100CmdDisassocBssid, d->bssid, 6u, 150u);
    }
    (void)ipw2100_disable_adapter(d);
    (void)ipw2100_send_cmd(d, kIpw2100CmdMandatoryBssid, nullptr, 0u, 150u);
    (void)ipw2100_set_essid_hw(d, nullptr, 0u, false, true);
    (void)ipw2100_set_scan_options(d, false, false);
    if (d->radio_on && !d->rf_killed) {
        (void)ipw2100_enable_adapter(d);
    }
    d->fw_associated = false;
}

bool ipw2100_boot(Ipw2x00Dev* d, abi::IoRing& ring, const uint8_t* raw, size_t raw_len) {
    if (raw_len < 12u) {
        usr::KlogLine(ring).s("ipw2100: firmware too small (").u(static_cast<uint32_t>(raw_len)).s(")");
        return false;
    }
    const uint16_t ver = abi::rd_le16(raw + 0u);
    const uint16_t mode = abi::rd_le16(raw + 2u);
    const uint32_t fw_size = abi::rd_le32(raw + 4u);
    const uint32_t uc_size = abi::rd_le32(raw + 8u);
    (void)mode;

    if (((ver & 0xFFu) != 1u && ver != 2u) ||
        static_cast<uint64_t>(12u) + fw_size + uc_size > raw_len) {
        usr::KlogLine(ring).s("ipw2100: bad fw header ver=0x").x(ver, 4)
                           .s(" fw=").u(fw_size).s(" uc=").u(uc_size);
        return false;
    }
    d->ipw2100_fw_ver = ver;

    const uint8_t* fw_data = raw + 12u;
    const uint8_t* uc_data = fw_data + fw_size;

    NicDev* dma_nic = &d->base;
    const uintptr_t rx_bd_va = nic_dma_alloc(dma_nic, ring, kIpw2100RxRing * sizeof(Ipw2100Bd), &d->rx21_bd_pa, kDma32);
    const uintptr_t rx_st_va = nic_dma_alloc(dma_nic, ring, kIpw2100RxRing * sizeof(Ipw2100Status), &d->rx21_st_pa, kDma32);
    const uintptr_t rx_bf_va = nic_dma_alloc(dma_nic, ring, kIpw2100RxRing * kIpw2100RxBufStride, &d->rx21_bufs_pa, kDma32);
    const uintptr_t tx_bd_va = nic_dma_alloc(dma_nic, ring, kIpw2100TxRing * sizeof(Ipw2100Bd), &d->tx21_bd_pa, kDma32);
    const uintptr_t tx_bf_va = nic_dma_alloc(dma_nic, ring, kIpw2100TxRing * kIpw2100TxBufStride, &d->tx21_bufs_pa, kDma32);
    const uintptr_t tx_hd_va = nic_dma_alloc(dma_nic, ring, kIpw2100TxRing * sizeof(Ipw2100DataHeader), &d->tx21_hdrs_pa, kDma32);
    const uintptr_t tx_cm_va = nic_dma_alloc(dma_nic, ring, sizeof(Ipw2100CmdHeader), &d->tx21_cmd_pa, kDma32);
    if (!rx_bd_va || !rx_st_va || !rx_bf_va || !tx_bd_va || !tx_bf_va || !tx_hd_va || !tx_cm_va) {
        usr::KlogLine(ring).s("ipw2100: DMA ring allocation failed");
        return false;
    }
    d->rx21_bd = reinterpret_cast<volatile Ipw2100Bd*>(rx_bd_va);
    d->rx21_st = reinterpret_cast<volatile Ipw2100Status*>(rx_st_va);
    d->rx21_bufs = reinterpret_cast<uint8_t*>(rx_bf_va);
    d->tx21_bd = reinterpret_cast<volatile Ipw2100Bd*>(tx_bd_va);
    d->tx21_bufs = reinterpret_cast<uint8_t*>(tx_bf_va);
    d->tx21_hdrs = reinterpret_cast<Ipw2100DataHeader*>(tx_hd_va);
    d->tx21_cmd = reinterpret_cast<Ipw2100CmdHeader*>(tx_cm_va);

    // Disable interrupts during firmware boot
    w32(d->mmio, kIpwIntaMask, 0u);

    // 1. SW reset & clock stabilization
    if (!ipw2100_sw_reset_and_clock(d->mmio)) {
        usr::KlogLine(ring).s("ipw2100: sw_reset_and_clock failed");
        return false;
    }
    if (!ipw2100_verify_hw(d->mmio)) {
        usr::KlogLine(ring).s("ipw2100: hardware verify failed");
        return false;
    }

    // 2. Hold ARC & load microcode into Symbol baseband
    ipw_write_indirect32(d->mmio, kIpwMemHaltAndReset, kIpwHaltResetOn);
    w32(d->mmio, kIpwResetReg, 0u);
    if (!ipw2100_load_ucode(d->mmio, uc_data, uc_size)) {
        usr::KlogLine(ring).s("ipw2100: microcode load failed");
        return false;
    }

    // 3. Release ARC halt & reset/clock again before firmware upload
    ipw_write_indirect32(d->mmio, kIpwMemHaltAndReset, kIpwHaltResetOff);
    if (!ipw2100_sw_reset_and_clock(d->mmio)) {
        usr::KlogLine(ring).s("ipw2100: second sw_reset_and_clock failed");
        return false;
    }

    // 4. Upload firmware chunks to SRAM
    if (!ipw2100_load_fw_chunks(d->mmio, fw_data, fw_size)) {
        usr::KlogLine(ring).s("ipw2100: firmware chunk upload failed");
        return false;
    }

    // 5. Zero out Domain 1 shared SRAM regions (silicon requirement)
    ipw_zero_sram(d->mmio, 0x0002F200u, 0x0002F510u - 0x0002F200u);
    ipw_zero_sram(d->mmio, 0x0002F610u, 0x0002F630u - 0x0002F610u);
    ipw_zero_sram(d->mmio, 0x0002FA00u, 0x0002FA20u - 0x0002FA00u);
    ipw_zero_sram(d->mmio, 0x0002FC00u, 0x0002FC10u - 0x0002FC00u);
    ipw_zero_sram(d->mmio, 0x0002FF80u, 0x00030000u - 0x0002FF80u);

    // 6. Initialize DMA queues & GPIO, then release ARC
    ipw2100_init_queues_hw(d);
    w32(d->mmio, kIpwGpioReg, kIpw2100Gpio3Mask | kIpw2100Gpio1Enable | kIpw2100GpioLedOff);
    w32(d->mmio, kIpwResetReg, 0u);

    // 7. Wait for FW_INIT_DONE
    bool init_done = false;
    for (uint32_t ms = 0u; ms < 2000u; ms += 10u) {
        const uint32_t inta = r32(d->mmio, kIpwInta);
        if (inta & kIpwIntaFwInitDone) {
            w32(d->mmio, kIpwInta, kIpwIntaFwInitDone);
            init_done = true;
            break;
        }
        if (inta & (kIpwIntaFatalError | kIpwIntaParityError)) {
            w32(d->mmio, kIpwInta, inta & (kIpwIntaFatalError | kIpwIntaParityError));
        }
        delay_us(10000u);
    }
    if (!init_done) {
        usr::KlogLine(ring).s("ipw2100: firmware init timeout");
        return false;
    }

    // Clear any pending interrupts & allow FW GPIO1/GPIO3 writes
    const uint32_t pend = r32(d->mmio, kIpwInta) & kIpw2100IntaMaskAll;
    if (pend) w32(d->mmio, kIpwInta, pend);
    set_bits(d->mmio, kIpwGpioReg, kIpw2100Gpio1Mask | kIpw2100Gpio3Mask);

    d->fw_running = true;
    ipw2100_init_ordinals(d);

    // Check HW RF-kill feature bit from EEPROM SRAM block
    uint32_t eep_addr = 0u;
    uint32_t len = sizeof(eep_addr);
    if (ipw2100_get_ordinal(d, kIpw2100OrdEepromDbAddr, &eep_addr, &len) && eep_addr != 0u) {
        const uint32_t feat = ipw_read_indirect32(d->mmio, eep_addr + 0x20u);
        d->has_rfkill_hw = (((feat >> 24) & 0x01u) == 0u); // reverse polarity in EEPROM
    }

    // Clear persistent DB lock
    (void)ipw2100_set_ordinal(d, kIpw2100OrdPersDbLock, 0u);

    // Read MAC from ordinal IPW_ORD_STAT_ADAPTER_MAC
    uint32_t mac_len = 6u;
    if (!ipw2100_get_ordinal(d, kIpw2100OrdAdapterMac, d->mac, &mac_len) || !nic_mac_valid(d->mac)) {
        nic_set_fallback_mac(d->mac, 0x21u);
    }

    // Enable interrupts & configure FullMAC BSS adapter
    w32(d->mmio, kIpwIntaMask, kIpw2100IntaMaskAll);

    (void)ipw2100_send_cmd(d, kIpw2100CmdAdapterAddr, d->mac, 6u);
    const uint32_t port_type = abi::cpu_to_le32(kIpw2100PortBss);
    (void)ipw2100_send_cmd(d, kIpw2100CmdPortType, &port_type, sizeof(port_type));
    (void)ipw2100_send_sys_config(d, true);

    const uint32_t rates = abi::cpu_to_le32(0x0Fu); // 1, 2, 5.5, 11 Mbps
    (void)ipw2100_send_cmd(d, kIpw2100CmdBasicTxRates, &rates, sizeof(rates));
    (void)ipw2100_send_cmd(d, kIpw2100CmdTxRates, &rates, sizeof(rates));
    (void)ipw2100_send_cmd(d, kIpw2100CmdMsduTxRates, &rates, sizeof(rates));

    const uint32_t pwr_cam = abi::cpu_to_le32(0u);
    (void)ipw2100_send_cmd(d, kIpw2100CmdPowerMode, &pwr_cam, sizeof(pwr_cam));
    const uint32_t rts = abi::cpu_to_le32(2304u);
    (void)ipw2100_send_cmd(d, kIpw2100CmdRtsThreshold, &rts, sizeof(rts));

    // Stay unassociated until explicit join()
    (void)ipw2100_send_cmd(d, kIpw2100CmdMandatoryBssid, nullptr, 0u);
    (void)ipw2100_set_essid_hw(d, nullptr, 0u, false, true);
    (void)ipw2100_set_scan_options(d, false, false);

    if (!ipw_rf_kill_active(d)) {
        (void)ipw2100_enable_adapter(d);
    }
    return true;
}

bool ipw2100_tx_data(Ipw2x00Dev* d, const uint8_t da[6], const uint8_t sa[6],
                     const uint8_t* body, size_t body_len, bool encrypted) {
    if (!d->fw_running || !d->radio_on || d->rf_killed || body_len == 0u || body_len > kIpw2100TxBufStride) {
        ++d->tx_drop;
        return false;
    }
    ipw2100_reclaim_tx(d);
    if (ipw2100_tx_free_bds(d) < 4u) {
        ++d->tx_drop;
        return false;
    }

    const uint32_t idx0 = d->tx21_next;
    const uint32_t idx1 = (idx0 + 1u) % kIpw2100TxRing;
    Ipw2100DataHeader& dh = d->tx21_hdrs[idx0];
    __builtin_memset(&dh, 0, sizeof(dh));
    dh.host_command_reg = abi::cpu_to_le32(kIpw2100CmdSend);
    dh.host_command_reg1 = 0u;
    dh.encrypted = encrypted ? 1u : 0u;
    dh.needs_encryption = 0u; // Software WEP/TKIP/CCMP already applied
    __builtin_memcpy(dh.src_addr, sa, 6u);
    __builtin_memcpy(dh.dst_addr, da, 6u);
    dh.fragment_size = 0u;

    uint8_t* dst = d->tx21_bufs + static_cast<size_t>(idx1) * kIpw2100TxBufStride;
    nic_fast_copy(dst, body, body_len);

    volatile Ipw2100Bd& bd0 = d->tx21_bd[idx0];
    bd0.host_addr = abi::cpu_to_le32(static_cast<uint32_t>(d->tx21_hdrs_pa + static_cast<uint64_t>(idx0) * sizeof(Ipw2100DataHeader)));
    bd0.buf_length = abi::cpu_to_le32(sizeof(Ipw2100DataHeader));
    bd0.num_fragments = 2u;
    bd0.status = kIpw2100BdTx8023 | kIpw2100BdNotLastFrag;

    volatile Ipw2100Bd& bd1 = d->tx21_bd[idx1];
    bd1.host_addr = abi::cpu_to_le32(static_cast<uint32_t>(d->tx21_bufs_pa + static_cast<uint64_t>(idx1) * kIpw2100TxBufStride));
    bd1.buf_length = abi::cpu_to_le32(static_cast<uint32_t>(body_len));
    bd1.num_fragments = 0u;
    bd1.status = kIpw2100BdTx8023 | kIpw2100BdIntEnable;

    d->tx21_next = (idx1 + 1u) % kIpw2100TxRing;
    nic_dma_wmb();
    w32(d->mmio, kIpw2100TxWriteIdx, d->tx21_next);
    ++d->tx_ok;
    return true;
}

bool ipw2100_hw_rx_pending(const Ipw2x00Dev* d) {
    if (!d->fw_running) return false;
    const uint32_t hw_r = r32(d->mmio, kIpw2100RxReadIdx);
    return hw_r < kIpw2100RxRing && hw_r != d->rx21_cur;
}

void ipw2100_rx_repost(Ipw2x00Dev* d, uint32_t slot) {
    if (slot >= kIpw2100RxRing) return;
    d->rx21_bd[slot].status = 0u;
    d->rx21_st[slot].status_fields = 0u;
    d->rx21_write = slot;
    nic_dma_wmb();
    w32(d->mmio, kIpw2100RxWriteIdx, d->rx21_write);
}

void ipw2100_poll_rx(Ipw2x00Dev* d, uint32_t now_ms) {
    if (!d->fw_running) return;
    const uint32_t hw_r = r32(d->mmio, kIpw2100RxReadIdx);
    if (hw_r >= kIpw2100RxRing) return;

    uint32_t budget = 32u;
    while (d->rx21_cur != hw_r && budget-- > 0u) {
        const uint32_t slot = d->rx21_cur;
        d->rx21_cur = (slot + 1u) % kIpw2100RxRing;
        nic_dma_rmb();

        const uint32_t flen = abi::le32_to_cpu(d->rx21_st[slot].frame_size);
        const uint16_t st_type = abi::le16_to_cpu(d->rx21_st[slot].status_fields) & kIpw2100StatTypeMask;
        const uint8_t flags = d->rx21_st[slot].flags;
        const int16_t rssi_dbm = static_cast<int16_t>(d->rx21_st[slot].rssi) - 98;
        const uint8_t* buf = d->rx21_bufs + static_cast<size_t>(slot) * kIpw2100RxBufStride;

        if (st_type == kIpw2100StatStatusChange && flen >= 4u) {
            ipw2100_handle_status_change(d, abi::rd_le32(buf));
        } else if (st_type == kIpw2100StatP80211Data || st_type == kIpw2100StatP8023Data) {
            if ((flags & kIpw2100StatFlagCrcErr) == 0u && flen >= 16u && flen <= kIpw2100RxNicBufLen) {
                ++d->rx_ok;
                ipw_handle_rx_80211(d, buf, flen, rssi_dbm, d->cur_channel, false, now_ms);
            } else {
                ++d->rx_drop;
            }
        }
        ipw2100_rx_repost(d, slot);
    }
}

void ipw2100_stop_hw(Ipw2x00Dev* d) {
    if (!d->mmio) return;
    if (d->fw_running && d->fw_errors == 0u) {
        (void)ipw2100_send_cmd(d, kIpw2100CmdCardDisPhyOff, nullptr, 0u, 100u);
        for (uint32_t i = 0u; i < 20u; ++i) {
            const uint32_t c = ipw_read_indirect32(d->mmio, kIpw2100ControlReg);
            const uint32_t e = ipw_read_indirect32(d->mmio, kIpwInternalCmdEvent);
            if ((c & kIpw2100ControlPhyOff) && (e & kIpw2100CmdPhyOff)) break;
            delay_us(5000u);
        }
        (void)ipw2100_send_cmd(d, kIpw2100CmdPrePowerDown, nullptr, 0u, 100u);
    }
    w32(d->mmio, kIpwIntaMask, 0u);
    w32(d->mmio, kIpwGpioReg, kIpw2100Gpio3Mask | kIpw2100Gpio1Enable | kIpw2100GpioLedOff);
    (void)ipw_stop_master(d->mmio, 1000u);
    w32(d->mmio, kIpwResetReg, kIpwResetSwReset);
    d->fw_running = false;
    d->adapter_enabled = false;
    d->fw_associated = false;
}

// =========================================================================
// IPW2200BG / 2915ABG Implementation (HW Init, EEPROM, DMA, FullMAC Commands)
// =========================================================================
void ipw2200_disable_interrupts(uintptr_t mmio) {
    w32(mmio, kIpwIntaMask, ~kIpw2200IntaMaskAll);
}

void ipw2200_enable_interrupts(uintptr_t mmio) {
    w32(mmio, kIpwIntaMask, kIpw2200IntaMaskAll);
}

bool ipw2200_stop_nic(uintptr_t mmio) {
    w32(mmio, kIpwResetReg, kIpwResetStopMaster);
    const bool ok = poll_bit(mmio, kIpwResetReg, kIpwResetMasterDisabled, kIpwResetMasterDisabled, 500000u);
    set_bits(mmio, kIpwResetReg, kIpwResetPrinceton);
    return ok;
}

void ipw2200_start_nic(uintptr_t mmio) {
    clear_bits(mmio, kIpwResetReg, kIpwResetMasterDisabled | kIpwResetStopMaster | kIpwResetPrinceton);
    set_bits(mmio, kIpwGpCntrl, kIpwGpHostAllowsStandby);
}

bool ipw2200_init_nic(uintptr_t mmio) {
    set_bits(mmio, kIpwGpCntrl, kIpwGpInitDone);
    w32(mmio, kIpwReadIntReg, kIpw2200BitIntHostSramRd);
    if (!poll_bit(mmio, kIpwGpCntrl, kIpwGpClockReady, kIpwGpClockReady, 250000u)) {
        return false;
    }
    set_bits(mmio, kIpwResetReg, kIpwResetSwReset);
    delay_us(10u);
    set_bits(mmio, kIpwGpCntrl, kIpwGpInitDone);
    return true;
}

void ipw2200_eeprom_write_reg(uintptr_t mmio, uint32_t data) {
    ipw_write_indirect32(mmio, kIpw2200EepromAccess, data);
    delay_us(2u);
}

void ipw2200_eeprom_write_bit(uintptr_t mmio, uint8_t bit) {
    const uint32_t d = bit ? kIpw2200EepromDi : 0u;
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs | d);
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs | d | kIpw2200EepromSk);
}

uint16_t ipw2200_eeprom_read_u16(uintptr_t mmio, uint8_t addr) {
    ipw2200_eeprom_write_reg(mmio, 0u);
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs);
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs | kIpw2200EepromSk);
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs);

    // Start bit (1) + READ opcode (0x2 = 10b) + 8-bit word address
    ipw2200_eeprom_write_bit(mmio, 1u);
    ipw2200_eeprom_write_bit(mmio, 1u);
    ipw2200_eeprom_write_bit(mmio, 0u);
    for (int i = 7; i >= 0; --i) {
        ipw2200_eeprom_write_bit(mmio, static_cast<uint8_t>((addr >> i) & 1u));
    }

    // Dummy bit
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs);

    uint16_t r = 0u;
    for (int i = 0; i < 16; ++i) {
        ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs | kIpw2200EepromSk);
        ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs);
        const uint32_t v = ipw_read_indirect32(mmio, kIpw2200EepromAccess);
        r = static_cast<uint16_t>((r << 1) | ((v & kIpw2200EepromDo) ? 1u : 0u));
    }

    // Deselect
    ipw2200_eeprom_write_reg(mmio, 0u);
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromCs);
    ipw2200_eeprom_write_reg(mmio, 0u);
    ipw2200_eeprom_write_reg(mmio, kIpw2200EepromSk);
    return r;
}

void ipw2200_read_and_init_eeprom(Ipw2x00Dev* d) {
    for (uint32_t i = 0u; i < 128u; ++i) {
        const uint16_t w = ipw2200_eeprom_read_u16(d->mmio, static_cast<uint8_t>(i));
        abi::wr_le16(d->eeprom + i * 2u, w);
    }
    if (d->eeprom[kIpw2200EepromVerOff] != 0u) {
        for (uint32_t i = 0u; i < 256u; ++i) {
            w8(d->mmio, kIpw2200EepromData + i, d->eeprom[i]);
        }
        w32(d->mmio, kIpw2200EepromLoadDis, 0u);
    } else {
        w32(d->mmio, kIpw2200EepromLoadDis, 1u);
    }
    __builtin_memcpy(d->mac, d->eeprom + kIpw2200EepromMacOff, 6u);
    if (!nic_mac_valid(d->mac)) nic_set_fallback_mac(d->mac, 0x22u);
}

bool ipw2200_load_ucode(uintptr_t mmio, const uint8_t* data, uint32_t len) {
    if (!data || len < 2u || (len & 1u) != 0u) return false;
    if (!ipw_stop_master(mmio, 100000u)) return false;

    for (uint32_t addr = kIpwSharedLowerBound; addr < kIpwDomain1End; addr += 4u) {
        w32(mmio, addr, 0u);
    }

    // Halt ARC, release Princeton reset, unhalt ARC
    ipw_write_indirect32(mmio, kIpwMemHaltAndReset, kIpwHaltResetOn);
    delay_us(5000u);
    clear_bits(mmio, kIpwResetReg, kIpwResetPrinceton);
    delay_us(5000u);
    ipw_write_indirect32(mmio, kIpwMemHaltAndReset, kIpwHaltResetOff);
    delay_us(1000u);

    // Reset baseband PHY
    ipw_write_indirect32(mmio, kIpwInternalCmdEvent, 1u);
    delay_us(1000u);
    ipw_write_indirect32(mmio, kIpwInternalCmdEvent, 0u);
    delay_us(1000u);

    // Enable DINO control store
    ipw_write_indirect8(mmio, kIpw2200BbCtrlStatus, 0u);
    ipw_write_indirect8(mmio, kIpw2200BbCtrlStatus, kIpw2200DinoEnableCs);
    delay_us(1000u);

    // Write ucode 16-bit word by word (must rewrite indirect addr each word per hardware errata)
    for (uint32_t i = 0u; i < len; i += 2u) {
        ipw_write_indirect16(mmio, kIpw2200BbCtrlStore, abi::rd_le16(data + i));
    }

    // Enable DINO system
    ipw_write_indirect8(mmio, kIpw2200BbCtrlStatus, 0u);
    ipw_write_indirect8(mmio, kIpw2200BbCtrlStatus, kIpw2200DinoEnableSys);

    // Wait for alive response in RX FIFO
    bool ready = false;
    for (uint32_t i = 0u; i < 100u; ++i) {
        if (ipw_read_indirect8(mmio, kIpw2200BbCtrlStatus) & kIpw2200DinoRxFifoData) {
            ready = true;
            break;
        }
        delay_us(1000u);
    }

    bool ok = false;
    if (ready) {
        uint8_t alive[28]{};
        for (uint32_t i = 0u; i < 7u; ++i) {
            abi::wr_le32(alive + i * 4u, ipw_read_indirect32(mmio, kIpw2200BbRxFifoRead));
        }
        // alive_command (offset 0) == 1 && ucode_valid (offset 25) == 1
        ok = (alive[0] == 1u && alive[25] == 1u);
    }

    // Disable DINO before firmware launch (hardware requirement)
    ipw_write_indirect8(mmio, kIpw2200BbCtrlStatus, 0u);
    return ok;
}

bool ipw2200_load_firmware_dma(uintptr_t mmio, uint8_t* stage_va, uint64_t stage_pa, size_t stage_cap,
                               const uint8_t* data, uint32_t len) {
    ipw_zero_sram(mmio, kIpw2200SramDmaControl, kIpw2200CbMaxElems * 16u);
    ipw_write_indirect32(mmio, kIpw2200DmaICbBase, kIpw2200SramDmaControl);

    uint32_t cb_count = 0u;
    uint32_t stage_off = 0u;
    uint32_t off = 0u;

    while (off < len) {
        if (len - off < 8u) return false;
        const uint32_t dest_base = abi::rd_le32(data + off);
        const uint32_t chunk_len = abi::rd_le32(data + off + 4u);
        off += 8u;
        if (chunk_len > len - off) return false;

        uint32_t rem = chunk_len;
        uint32_t dest = dest_base;
        const uint8_t* src = data + off;
        while (rem > 0u) {
            const uint32_t slice = (rem > kIpw2200CbMaxLength) ? kIpw2200CbMaxLength : rem;
            if (cb_count >= kIpw2200CbMaxElems) return false;
            const uint32_t aligned_off = (stage_off + 3u) & ~3u;
            if (aligned_off + slice > stage_cap) return false;

            nic_fast_copy(stage_va + aligned_off, src, slice);
            const uint32_t src_pa = static_cast<uint32_t>(stage_pa + aligned_off);
            const uint32_t ctrl = kIpw2200CbValid | kIpw2200CbSrcLe | kIpw2200CbDestLe |
                                  kIpw2200CbSrcAutoinc | kIpw2200CbSrcIoGated |
                                  kIpw2200CbDestAutoinc | kIpw2200CbSrcSizeLong |
                                  kIpw2200CbDestSizeLong | slice;
            const uint32_t status = ctrl ^ src_pa ^ dest;

            const uint32_t cb_addr = kIpw2200SramDmaControl + cb_count * 16u;
            ipw_write_indirect32(mmio, cb_addr + 0u, ctrl);
            ipw_write_indirect32(mmio, cb_addr + 4u, src_pa);
            ipw_write_indirect32(mmio, cb_addr + 8u, dest);
            ipw_write_indirect32(mmio, cb_addr + 12u, status);

            ++cb_count;
            stage_off = aligned_off + slice;
            src += slice;
            dest += slice;
            rem -= slice;
        }
        off += chunk_len;
    }

    if (cb_count == 0u) return false;
    nic_dma_wmb();

    clear_bits(mmio, kIpwResetReg, kIpwResetMasterDisabled | kIpwResetStopMaster);
    ipw_write_indirect32(mmio, kIpw2200DmaIDmaControl, kIpw2200DmaCtrlConst | kIpw2200DmaCbStart);

    uint32_t cur_idx = 0u;
    uint32_t prev_idx = 0u;
    uint32_t watchdog = 0u;
    for (;;) {
        const uint32_t cur_cb = ipw_read_indirect32(mmio, kIpw2200DmaICurrentCb);
        cur_idx = (cur_cb >= kIpw2200SramDmaControl) ? ((cur_cb - kIpw2200SramDmaControl) / 16u) : 0u;
        if (cur_idx >= cb_count) break;
        delay_us(50u);
        if (cur_idx > prev_idx) {
            prev_idx = cur_idx;
            watchdog = 0u;
        } else if (++watchdog > 400u) {
            ipw_write_indirect32(mmio, kIpw2200DmaIDmaControl, kIpw2200DmaCtrlConst | kIpw2200DmaCbStopAbort);
            return false;
        }
    }

    ipw_write_indirect32(mmio, kIpw2200DmaIDmaControl, kIpw2200DmaCtrlConst | kIpw2200DmaCbStopAbort);
    set_bits(mmio, kIpwResetReg, kIpwResetMasterDisabled | kIpwResetStopMaster);
    return true;
}

void ipw2200_init_tx_queue_hw(uintptr_t mmio, uint32_t base_reg, uint32_t size_reg,
                              uint32_t read_reg, uint32_t write_reg, uint64_t pa, uint32_t count) {
    w32(mmio, base_reg, static_cast<uint32_t>(pa));
    w32(mmio, size_reg, count);
    w32(mmio, read_reg, 0u);
    w32(mmio, write_reg, 0u);
    (void)r32(mmio, kIpwDoaDebugStart);
}

void ipw2200_init_queues_hw(Ipw2x00Dev* d) {
    d->cmd22_write = d->cmd22_read = 0u;
    d->tx22_write = d->tx22_read = 0u;

    ipw2200_init_tx_queue_hw(d->mmio, kIpw2200TxCmdBdBase, kIpw2200TxCmdBdSize,
                             kIpw2200TxCmdReadIdx, kIpw2200TxCmdWriteIdx, d->cmd22_bd_pa, kIpw2200CmdRing);
    ipw2200_init_tx_queue_hw(d->mmio, kIpw2200TxQ0BdBase, kIpw2200TxQ0BdSize,
                             kIpw2200TxQ0ReadIdx, kIpw2200TxQ0WriteIdx, d->tx22_bd_pa, kIpw2200TxRing);

    const uint32_t aux_stride = kIpw2200AuxTxRing * sizeof(Ipw2200TfdFrame);
    ipw2200_init_tx_queue_hw(d->mmio, kIpw2200TxQ1BdBase, kIpw2200TxQ1BdSize,
                             kIpw2200TxQ1ReadIdx, kIpw2200TxQ1WriteIdx, d->aux22_bd_pa + 0u * aux_stride, kIpw2200AuxTxRing);
    ipw2200_init_tx_queue_hw(d->mmio, kIpw2200TxQ2BdBase, kIpw2200TxQ2BdSize,
                             kIpw2200TxQ2ReadIdx, kIpw2200TxQ2WriteIdx, d->aux22_bd_pa + 1u * aux_stride, kIpw2200AuxTxRing);
    ipw2200_init_tx_queue_hw(d->mmio, kIpw2200TxQ3BdBase, kIpw2200TxQ3BdSize,
                             kIpw2200TxQ3ReadIdx, kIpw2200TxQ3WriteIdx, d->aux22_bd_pa + 2u * aux_stride, kIpw2200AuxTxRing);
}

void ipw2200_rx_restock(Ipw2x00Dev* d) {
    uint32_t orig_w = d->rx22_write;
    while (d->rx22_free_count > 0u) {
        int32_t space = static_cast<int32_t>(d->rx22_read) - static_cast<int32_t>(d->rx22_write);
        if (space <= 0) space += static_cast<int32_t>(kIpw2200RxRing);
        if (space <= 2) break;

        const uint8_t buf_idx = d->rx22_free_pool[d->rx22_free_head];
        d->rx22_free_head = (d->rx22_free_head + 1u) % kIpw2200RxRing;
        --d->rx22_free_count;

        const uint32_t pa = static_cast<uint32_t>(d->rx22_bufs_pa + static_cast<uint64_t>(buf_idx) * kIpw2200RxBufStride);
        d->rx22_slot_buf[d->rx22_write] = buf_idx;
        w32(d->mmio, kIpw2200RfdsTableLower + d->rx22_write * 4u, pa);
        d->rx22_write = (d->rx22_write + 1u) % kIpw2200RxRing;
    }
    if (d->rx22_write != orig_w) {
        nic_dma_wmb();
        w32(d->mmio, kIpw2200RxWriteIdx, d->rx22_write);
    }
}

void ipw2200_init_rx_ring_hw(Ipw2x00Dev* d) {
    d->rx22_read = 0u;
    d->rx22_write = 0u;
    d->rx22_free_head = 0u;
    d->rx22_free_tail = 0u;
    d->rx22_free_count = kIpw2200RxRing;
    for (uint32_t i = 0u; i < kIpw2200RxRing; ++i) {
        d->rx22_free_pool[i] = static_cast<uint8_t>(i);
    }
    ipw2200_rx_restock(d);
    w32(d->mmio, kIpw2200RxReadIdx, 0u);
}

void ipw2200_reclaim_tx(Ipw2x00Dev* d) {
    const uint32_t hw_cmd_r = r32(d->mmio, kIpw2200TxCmdReadIdx);
    if (hw_cmd_r < kIpw2200CmdRing) d->cmd22_read = hw_cmd_r;
    const uint32_t hw_tx_r = r32(d->mmio, kIpw2200TxQ0ReadIdx);
    if (hw_tx_r < kIpw2200TxRing) d->tx22_read = hw_tx_r;
}

uint32_t ipw2200_queue_space(uint32_t read_idx, uint32_t write_idx, uint32_t n_bd) {
    int32_t s = static_cast<int32_t>(read_idx) - static_cast<int32_t>(write_idx);
    if (s <= 0) s += static_cast<int32_t>(n_bd);
    s -= 2;
    return (s > 0) ? static_cast<uint32_t>(s) : 0u;
}

bool ipw2200_send_cmd(Ipw2x00Dev* d, uint8_t cmd_id, const void* payload, uint8_t len,
                      uint32_t timeout_ms = 500u) {
    if (!d->fw_running || len > sizeof(Ipw2200TfdCmd::payload)) return false;

    ipw2200_reclaim_tx(d);
    if (ipw2200_queue_space(d->cmd22_read, d->cmd22_write, kIpw2200CmdRing) == 0u) {
        ++d->cmd_err;
        return false;
    }

    const uint32_t slot = d->cmd22_write;
    Ipw2200TfdFrame tfd{};
    tfd.ctrl.message_type = kIpw2200TxHostCmdType;
    tfd.ctrl.control_bits = kIpw2200TfdNeedIrq;
    tfd.u.cmd.index = cmd_id;
    tfd.u.cmd.length = len;
    if (payload && len > 0u) {
        __builtin_memcpy(tfd.u.cmd.payload, payload, len);
    }
    __builtin_memcpy(const_cast<Ipw2200TfdFrame*>(&d->cmd22_bd[slot]), &tfd, sizeof(tfd));

    const uint32_t next_w = (slot + 1u) % kIpw2200CmdRing;
    d->cmd22_write = next_w;
    nic_dma_wmb();
    w32(d->mmio, kIpw2200TxCmdWriteIdx, next_w);
    (void)r32(d->mmio, kIpwDoaDebugStart);

    for (uint32_t elapsed = 0u; elapsed < timeout_ms * 1000u; elapsed += 50u) {
        const uint32_t inta = r32(d->mmio, kIpwInta);
        if (inta && inta != 0xFFFFFFFFu) {
            if (inta & (kIpwIntaFatalError | kIpwIntaParityError)) {
                w32(d->mmio, kIpwInta, inta & (kIpwIntaFatalError | kIpwIntaParityError));
                ++d->fw_errors;
                ++d->cmd_err;
                return false;
            }
            if (inta & kIpw2200IntaRfKillDone) {
                w32(d->mmio, kIpwInta, kIpw2200IntaRfKillDone);
                d->rf_killed = true;
                ++d->cmd_err;
                return false;
            }
            if (inta & kIpw2200IntaTxCmdQueue) {
                w32(d->mmio, kIpwInta, kIpw2200IntaTxCmdQueue);
                ipw2200_reclaim_tx(d);
                ++d->cmd_ok;
                return true;
            }
        }
        ipw2200_reclaim_tx(d);
        if (d->cmd22_read == next_w) {
            ++d->cmd_ok;
            return true;
        }
        delay_us(50u);
    }

    usr::KlogLine(*d->ring).s("ipw2200: command timeout id=").u(cmd_id)
        .s(" read=").u(d->cmd22_read).s(" write=").u(next_w).s(" int=").x(r32(d->mmio, kIpwInta), 8);
    ++d->cmd_err;
    return false;
}

bool ipw2200_send_sys_config(Ipw2x00Dev* d, bool associating = false) {
    Ipw2200SysConfig cfg{};
    cfg.bt_coexistence = 0u;
    cfg.answer_broadcast_ssid_probe = 0u;
    cfg.accept_all_data_frames = 0u;
    cfg.accept_non_directed_frames = 1u;
    cfg.exclude_unicast_unencrypted = 0u;
    cfg.disable_unicast_decryption = 1u;   // Software WEP/TKIP/CCMP decrypt handles all ciphers cleanly
    cfg.exclude_multicast_unencrypted = 0u;
    cfg.disable_multicast_decryption = 1u; // Software GTK/WEP decrypt avoids HW TKIP/mixed-cipher bugs
    cfg.antenna_diversity = 0u; // BOTH
    cfg.pass_crc_to_host = 0u;
    cfg.dot11g_auto_detection = associating && d->assoc_ieee_mode == kIpw2200ModeG;
    cfg.enable_cts_to_self = 0u;
    cfg.enable_multicast_filtering = 0u;
    cfg.silence_threshold = 0x1Eu;
    cfg.accept_all_mgmt_bcpr = 0u;
    cfg.accept_all_mgmt_frames = 0u;
    cfg.pass_noise_stats_to_host = 1u;
    return ipw2200_send_cmd(d, kIpw2200CmdSystemConfig, &cfg, sizeof(cfg));
}

// Intel EEPROM geography ZZA has channels 1..11 and two 5 GHz groups.
// Use the same list for power configuration and scan requests.
struct IpwChannels {
    const uint8_t* a;
    uint8_t count_a, count_bg;
};

IpwChannels ipw2200_channels(const Ipw2x00Dev* d) {
    static constexpr uint8_t zza[] = {36, 40, 44, 48, 52, 56, 60, 64, 149, 153, 157, 161, 165};
    if (__builtin_memcmp(d->eeprom + kIpw2200Country, "ZZA", 3) == 0)
        return {zza, sizeof(zza), 11};
    return {k5gChans, sizeof(k5gChans), 13};
}

bool ipw2200_send_tx_power(Ipw2x00Dev* d) {
    const auto channels = ipw2200_channels(d);
    Ipw2200TxPower pwr{};
    pwr.ieee_mode = kIpw2200ModeG;
    pwr.num_channels = channels.count_bg;
    for (uint8_t i = 0u; i < channels.count_bg; ++i) {
        pwr.channels[i].channel_number = static_cast<uint8_t>(i + 1u);
        pwr.channels[i].tx_power = 20;
    }
    if (!ipw2200_send_cmd(d, kIpw2200CmdTxPower, &pwr, sizeof(pwr))) return false;
    pwr.ieee_mode = kIpw2200ModeB;
    if (!ipw2200_send_cmd(d, kIpw2200CmdTxPower, &pwr, sizeof(pwr))) return false;

    if (d->chip->has_5ghz) {
        __builtin_memset(&pwr, 0, sizeof(pwr));
        pwr.ieee_mode = kIpw2200ModeA;
        pwr.num_channels = channels.count_a;
        for (uint8_t i = 0u; i < channels.count_a; ++i) {
            pwr.channels[i].channel_number = channels.a[i];
            pwr.channels[i].tx_power = 20;
        }
        if (!ipw2200_send_cmd(d, kIpw2200CmdTxPower, &pwr, sizeof(pwr))) return false;
    }
    return true;
}

bool ipw2200_send_supported_rates(Ipw2x00Dev* d, uint8_t ieee_mode, uint8_t purpose,
                                  const uint8_t* bss_rates, uint8_t bss_rates_len) {
    Ipw2200SupportedRates r{};
    r.ieee_mode = ieee_mode;
    r.purpose = purpose; // 1 = IPW_RATE_CAPABILITIES, 0 = IPW_RATE_CONNECT

    if (bss_rates && bss_rates_len > 0u) {
        r.num_rates = (bss_rates_len > 12u) ? 12u : bss_rates_len;
        __builtin_memcpy(r.supported_rates, bss_rates, r.num_rates);
        return ipw2200_send_cmd(d, kIpw2200CmdSuppRates, &r, sizeof(r));
    }

    if (ieee_mode == kIpw2200ModeA) {
        static constexpr uint8_t kRatesA[8] = {0x8Cu, 0x12u, 0x98u, 0x24u, 0xB0u, 0x48u, 0x60u, 0x6Cu};
        r.num_rates = 8u;
        __builtin_memcpy(r.supported_rates, kRatesA, 8u);
    } else if (ieee_mode == kIpw2200ModeB) {
        static constexpr uint8_t kRatesB[4] = {0x82u, 0x84u, 0x0Bu, 0x16u};
        r.num_rates = 4u;
        __builtin_memcpy(r.supported_rates, kRatesB, 4u);
    } else {
        static constexpr uint8_t kRatesBg[12] = {
            0x82u, 0x84u, 0x0Bu, 0x16u, 0x0Cu, 0x12u, 0x18u, 0x24u, 0x30u, 0x48u, 0x60u, 0x6Cu
        };
        r.num_rates = 12u;
        __builtin_memcpy(r.supported_rates, kRatesBg, 12u);
    }
    return ipw2200_send_cmd(d, kIpw2200CmdSuppRates, &r, sizeof(r));
}

inline void ipw2200_set_scan_type(Ipw2200ScanRequestExt& scan, uint8_t index, uint8_t scan_type) {
    if (index & 1u) {
        scan.scan_type[index / 2u] =
            static_cast<uint8_t>((scan.scan_type[index / 2u] & 0xF0u) | (scan_type & 0x0Fu));
    } else {
        scan.scan_type[index / 2u] =
            static_cast<uint8_t>((scan.scan_type[index / 2u] & 0x0Fu) | ((scan_type & 0x0Fu) << 4));
    }
}

bool ipw2200_start_scan(Ipw2x00Dev* d, const uint8_t* direct_ssid, uint8_t direct_ssid_len) {
    if (!d->fw_running || !d->radio_on || d->rf_killed) return false;
    if (d->scanning) {
        (void)ipw2200_send_cmd(d, kIpw2200CmdScanAbort, nullptr, 0u, 150u);
        d->scanning = false;
    }

    uint8_t active_type = kIpw2200ScanActiveBcast;
    if (direct_ssid && direct_ssid_len > 0u) {
        const uint8_t slen = (direct_ssid_len > 32u) ? 32u : direct_ssid_len;
        if (ipw2200_send_cmd(d, kIpw2200CmdSsid, direct_ssid, slen, 200u)) {
            active_type = kIpw2200ScanActiveDirect;
        }
    }

    const auto channels = ipw2200_channels(d);
    Ipw2200ScanRequestExt scan{};
    scan.full_scan_index = abi::cpu_to_le32(++d->scan_seq);
    const uint16_t passive_dwell = d->fw_associated ? 90u : 120u;
    scan.dwell_time[kIpw2200ScanPassive] = abi::cpu_to_le16(passive_dwell);
    scan.dwell_time[2] = abi::cpu_to_le16(25u);
    scan.dwell_time[kIpw2200ScanActiveBcast] = abi::cpu_to_le16(25u);
    scan.dwell_time[kIpw2200ScanActiveDirect] = abi::cpu_to_le16(25u);

    uint8_t idx = 0u;
    if (d->chip->has_5ghz) {
        const uint8_t start = idx;
        for (uint8_t i = 0u; i < channels.count_a; ++i) {
            const uint8_t ch = channels.a[i];
            if (d->fw_associated && ch == d->cur_channel) continue;
            ++idx;
            scan.channels_list[idx] = ch;
            const bool dfs = (ch >= 52u && ch <= 140u);
            ipw2200_set_scan_type(scan, idx, dfs ? kIpw2200ScanPassive : active_type);
        }
        if (idx != start) {
            scan.channels_list[start] = static_cast<uint8_t>((kIpw2200ModeA << 6) | (idx - start));
            ++idx;
        }
    }

    {
        const uint8_t start = idx;
        for (uint8_t ch = 1u; ch <= channels.count_bg; ++ch) {
            if (d->fw_associated && ch == d->cur_channel) continue;
            ++idx;
            scan.channels_list[idx] = ch;
            ipw2200_set_scan_type(scan, idx, active_type);
        }
        if (idx != start) {
            scan.channels_list[start] = static_cast<uint8_t>((kIpw2200ModeB << 6) | (idx - start));
        }
    }

    if (ipw2200_send_cmd(d, kIpw2200CmdScanReqExt, &scan, sizeof(scan), 250u)) {
        d->scanning = true;
        return true;
    }
    return false;
}

bool ipw2200_start_assoc(Ipw2x00Dev* d, const IpwBssEntry& bss) {
    if (!d->fw_running || !d->radio_on || d->rf_killed) return false;
    if (d->scanning) {
        (void)ipw2200_send_cmd(d, kIpw2200CmdScanAbort, nullptr, 0u, 150u);
        d->scanning = false;
    }

    const bool is_5g = (bss.info.freq_mhz >= 5000u);
    uint8_t ieee_mode = is_5g ? kIpw2200ModeA : (bss.has_ofdm || bss.rates_len == 0u ? kIpw2200ModeG : kIpw2200ModeB);
    d->assoc_ieee_mode = ieee_mode;
    d->assoc_short_pre = !is_5g && ((bss.cap & wifi::kCapShortPre) != 0u);

    // 1. Install WEP key for firmware Shared Key authentication if WEP
    if (d->active_sec == WifiSec::kWep && (d->wep_key_len == 5u || d->wep_key_len == 13u)) {
        Ipw2200WepKey wk{};
        wk.cmd_id = kIpw2200DinoCmdWepKey;
        wk.seq_num = 0u;
        wk.key_index = static_cast<uint8_t>(0u | kIpw2200DcwSecTypeWep);
        wk.key_size = d->wep_key_len;
        __builtin_memcpy(wk.key, d->wep_key, d->wep_key_len);
        (void)ipw2200_send_cmd(d, kIpw2200CmdWepKey, &wk, sizeof(wk), 250u);
    }

    // 2. Install RSN / WPA IE via IPW_CMD_RSN_CAPABILITIES (31)
    if ((d->active_sec == WifiSec::kWpa || d->active_sec == WifiSec::kWpa2) && d->sec_ie_len > 0u) {
        (void)ipw2200_send_cmd(d, kIpw2200CmdRsnCapa, d->sec_ie, static_cast<uint8_t>(d->sec_ie_len), 250u);
    }

    // 3. Send ESSID & connect supported rates & sys config & sensitivity calibration
    if (!ipw2200_send_cmd(d, kIpw2200CmdSsid, d->target_ssid, d->target_ssid_len, 250u)) return false;
    (void)ipw2200_send_supported_rates(d, ieee_mode, 0u, bss.rates, bss.rates_len);
    if (!ipw2200_send_sys_config(d, true)) return false;

    int32_t sens_raw = static_cast<int32_t>(bss.info.signal_dbm) + 112;
    if (sens_raw < 10) sens_raw = 10;
    if (sens_raw > 100) sens_raw = 100;
    Ipw2200SensCalib calib{};
    calib.beacon_rssi_raw = abi::cpu_to_le16(static_cast<uint16_t>(sens_raw));
    (void)ipw2200_send_cmd(d, kIpw2200CmdSensCalib, &calib, sizeof(calib), 200u);

    // 4. Build and send IPW_CMD_ASSOCIATE (21)
    Ipw2200Associate assoc{};
    assoc.channel = bss.info.channel ? bss.info.channel : 1u;
    const uint8_t auth_type = (d->active_sec == WifiSec::kWep && d->wep_shared_key)
                                  ? kIpw2200AuthSharedKey : kIpw2200AuthOpen;
    assoc.auth_type_key = static_cast<uint8_t>(auth_type & 0x0Fu); // key_index 0 in high nibble
    assoc.assoc_type = kIpw2200HcAssociate;
    if (d->active_sec == WifiSec::kWpa || d->active_sec == WifiSec::kWpa2) {
        assoc.policy_support = abi::cpu_to_le16(0x0002u); // RSN active
    }
    assoc.preamble_length = d->assoc_short_pre ? kIpw2200DctShortPre : 0u;
    assoc.ieee_mode = ieee_mode;
    __builtin_memcpy(assoc.bssid, bss.info.bssid, 6u);
    __builtin_memcpy(assoc.dest, bss.info.bssid, 6u);
    assoc.assoc_tsf_msw = abi::cpu_to_le32(bss.tsf_hi);
    assoc.assoc_tsf_lsw = abi::cpu_to_le32(bss.tsf_lo);

    uint16_t cap = bss.cap ? bss.cap : wifi::kCapEss;
    cap |= wifi::kCapEss;
    if (d->active_sec != WifiSec::kOpen) cap |= wifi::kCapPrivacy;
    else cap &= static_cast<uint16_t>(~wifi::kCapPrivacy);
    if (!d->assoc_short_pre) cap &= static_cast<uint16_t>(~wifi::kCapShortPre);
    assoc.capability = abi::cpu_to_le16(cap);
    assoc.listen_interval = abi::cpu_to_le16(10u);
    assoc.beacon_interval = abi::cpu_to_le16(bss.beacon_interval ? bss.beacon_interval : 100u);

    d->last_assoc_req = assoc;
    return ipw2200_send_cmd(d, kIpw2200CmdAssociate, &assoc, sizeof(assoc), 300u);
}

void ipw2200_disassociate(Ipw2x00Dev* d) {
    if (!d->fw_running) return;
    if (d->fw_associated || !is_zero_mac(d->last_assoc_req.bssid)) {
        Ipw2200Associate dis = d->last_assoc_req;
        dis.assoc_type = kIpw2200HcDisassociate;
        (void)ipw2200_send_cmd(d, kIpw2200CmdAssociate, &dis, sizeof(dis), 200u);
        __builtin_memset(&d->last_assoc_req, 0, sizeof(d->last_assoc_req));
    }
    d->fw_associated = false;
}

bool ipw2200_boot(Ipw2x00Dev* d, abi::IoRing& ring, const uint8_t* raw, size_t raw_len) {
    if (raw_len < 16u) {
        usr::KlogLine(ring).s("ipw2200: firmware too small (").u(static_cast<uint32_t>(raw_len)).s(")");
        return false;
    }
    const uint32_t ver = abi::rd_le32(raw + 0u);
    const uint32_t boot_size = abi::rd_le32(raw + 4u);
    const uint32_t ucode_size = abi::rd_le32(raw + 8u);
    const uint32_t fw_size = abi::rd_le32(raw + 12u);

    if (static_cast<uint64_t>(16u) + boot_size + ucode_size + fw_size > raw_len ||
        boot_size == 0u || ucode_size == 0u || fw_size == 0u) {
        usr::KlogLine(ring).s("ipw2200: invalid fw header ver=0x").x(ver, 8)
                           .s(" boot=").u(boot_size).s(" uc=").u(ucode_size).s(" fw=").u(fw_size);
        return false;
    }
    d->ipw2200_fw_ver = ver;

    const uint8_t* boot_img = raw + 16u;
    const uint8_t* ucode_img = boot_img + boot_size;
    const uint8_t* fw_img = ucode_img + ucode_size;

    NicDev* dma_nic = &d->base;
    const uintptr_t cmd_va = nic_dma_alloc(dma_nic, ring, kIpw2200CmdRing * sizeof(Ipw2200TfdFrame), &d->cmd22_bd_pa, kDma32);
    const uintptr_t tx_va = nic_dma_alloc(dma_nic, ring, kIpw2200TxRing * sizeof(Ipw2200TfdFrame), &d->tx22_bd_pa, kDma32);
    const uintptr_t aux_va = nic_dma_alloc(dma_nic, ring, 3u * kIpw2200AuxTxRing * sizeof(Ipw2200TfdFrame), &d->aux22_bd_pa, kDma32);
    const uintptr_t txb_va = nic_dma_alloc(dma_nic, ring, kIpw2200TxRing * kIpw2200TxBufStride, &d->tx22_bufs_pa, kDma32);
    const uintptr_t rxb_va = nic_dma_alloc(dma_nic, ring, kIpw2200RxRing * kIpw2200RxBufStride, &d->rx22_bufs_pa, kDma32);
    if (!cmd_va || !tx_va || !aux_va || !txb_va || !rxb_va) {
        usr::KlogLine(ring).s("ipw2200: DMA ring allocation failed");
        return false;
    }
    d->cmd22_bd = reinterpret_cast<volatile Ipw2200TfdFrame*>(cmd_va);
    d->tx22_bd = reinterpret_cast<volatile Ipw2200TfdFrame*>(tx_va);
    d->aux22_bd = reinterpret_cast<uint8_t*>(aux_va);
    d->tx22_bufs = reinterpret_cast<uint8_t*>(txb_va);
    d->rx22_bufs = reinterpret_cast<uint8_t*>(rxb_va);

    // Temporary DMA staging buffer for firmware upload (freed immediately after boot)
    auto* stage_nic = static_cast<NicDev*>(usr::malloc(sizeof(NicDev)));
    if (!stage_nic) return false;
    new (stage_nic) NicDev{};

    uint32_t stage_bytes = (boot_size > fw_size) ? boot_size : fw_size;
    stage_bytes = (stage_bytes + 4096u + 4095u) & ~4095u;
    if (stage_bytes > 512u * 1024u) stage_bytes = 512u * 1024u;
    uint64_t stage_pa = 0u;
    const uintptr_t stage_va = nic_dma_alloc(stage_nic, ring, stage_bytes, &stage_pa, kDma32);
    if (!stage_va) {
        nic_free(stage_nic);
        usr::KlogLine(ring).s("ipw2200: staging DMA alloc failed");
        return false;
    }
    auto* stage_ptr = reinterpret_cast<uint8_t*>(stage_va);

    bool booted = false;
    for (uint32_t attempt = 0u; attempt < 3u; ++attempt) {
        ipw2200_disable_interrupts(d->mmio);
        w32(d->mmio, kIpwInta, kIpw2200IntaMaskAll);

        (void)ipw2200_stop_nic(d->mmio);
        if (!ipw2200_init_nic(d->mmio)) {
            usr::KlogLine(ring).s("ipw2200: init_nic failed");
            break;
        }

        ipw_zero_sram(d->mmio, 0u, kIpw2200SramUpperBound);

        // 1. DMA boot firmware & wait for FW_INITIALIZATION_DONE
        if (!ipw2200_load_firmware_dma(d->mmio, stage_ptr, stage_pa, stage_bytes, boot_img, boot_size)) {
            usr::KlogLine(ring).s("ipw2200: boot fw DMA failed");
            break;
        }
        ipw2200_start_nic(d->mmio);
        if (!poll_bit(d->mmio, kIpwInta, kIpwIntaFwInitDone, kIpwIntaFwInitDone, 500000u)) {
            usr::KlogLine(ring).s("ipw2200: boot fw init timeout");
            break;
        }
        w32(d->mmio, kIpwInta, kIpwIntaFwInitDone);

        // 2. Load DINO baseband microcode
        if (!ipw2200_load_ucode(d->mmio, ucode_img, ucode_size)) {
            usr::KlogLine(ring).s("ipw2200: ucode load failed");
            break;
        }

        // 3. Stop NIC & DMA main BSS firmware
        (void)ipw2200_stop_nic(d->mmio);
        if (!ipw2200_load_firmware_dma(d->mmio, stage_ptr, stage_pa, stage_bytes, fw_img, fw_size)) {
            usr::KlogLine(ring).s("ipw2200: main fw DMA failed");
            break;
        }

        w32(d->mmio, kIpw2200EepromLoadDis, 0u);
        ipw2200_init_queues_hw(d);
        ipw2200_disable_interrupts(d->mmio);
        w32(d->mmio, kIpwInta, kIpw2200IntaMaskAll);

        ipw2200_start_nic(d->mmio);
        if (r32(d->mmio, kIpwInta) & kIpwIntaParityError) {
            continue; // retry on parity error (Linux ipw_load behavior)
        }

        if (!poll_bit(d->mmio, kIpwInta, kIpwIntaFwInitDone, kIpwIntaFwInitDone, 500000u)) {
            usr::KlogLine(ring).s("ipw2200: main fw init timeout");
            break;
        }
        w32(d->mmio, kIpwInta, kIpwIntaFwInitDone);
        booted = true;
        break;
    }

    nic_free(stage_nic);
    if (!booted) return false;

    ipw2200_read_and_init_eeprom(d);
    ipw2200_enable_interrupts(d->mmio);
    ipw2200_init_rx_ring_hw(d);
    w32(d->mmio, kIpwInta, kIpw2200IntaMaskAll);

    d->fw_running = true;

    // Configure firmware (mirrors Linux ipw_config)
    if (!ipw_rf_kill_active(d)) {
        (void)ipw2200_send_tx_power(d);
        (void)ipw2200_send_cmd(d, kIpw2200CmdAdapterAddr, d->mac, 6u);
        (void)ipw2200_send_sys_config(d);
        (void)ipw2200_send_supported_rates(d, kIpw2200ModeG, 1u, nullptr, 0u);

        uint8_t rts[4]{};
        abi::wr_le16(rts, 2304u);
        (void)ipw2200_send_cmd(d, kIpw2200CmdRtsThreshold, rts, sizeof(rts));

        // Keep firmware defaults for retries and power until the adapter is running.
        uint32_t seed = abi::cpu_to_le32(0x13572468u ^ (static_cast<uint32_t>(d->mac[4]) << 8) ^ d->mac[5]);
        (void)ipw2200_send_cmd(d, kIpw2200CmdSeedNumber, &seed, sizeof(seed));

        if (ipw2200_send_cmd(d, kIpw2200CmdHostComplete, nullptr, 0u)) {
            d->adapter_enabled = true;
        }
    }
    return true;
}

bool ipw2200_tx_data(Ipw2x00Dev* d, const uint8_t hdr24[24], const uint8_t* body, size_t body_len) {
    if (!d->fw_running || !d->radio_on || d->rf_killed || body_len == 0u || body_len > kIpw2200TxBufStride) {
        ++d->tx_drop;
        return false;
    }

    ipw2200_reclaim_tx(d);
    if (ipw2200_queue_space(d->tx22_read, d->tx22_write, kIpw2200TxRing) == 0u) {
        ++d->tx_drop;
        return false;
    }

    const uint32_t slot = d->tx22_write;
    Ipw2200TfdFrame tfd{};
    tfd.ctrl.message_type = kIpw2200TxFrameType;
    tfd.ctrl.control_bits = kIpw2200TfdNeedIrq;
    tfd.u.data.station_number = 0u; // BSS AP
    tfd.u.data.cmd_id = kIpw2200DinoCmdTx;
    tfd.u.data.seq_num = ++d->tx_seq;
    tfd.u.data.len = abi::cpu_to_le16(static_cast<uint16_t>(body_len));

    uint8_t tx_flags = kIpw2200DctNoWep; // Software crypto handles WEP/TKIP/CCMP
    if ((hdr24[4] & 1u) == 0u) tx_flags |= kIpw2200DctAckReqd; // RA = unicast BSSID => ACK expected
    if (d->assoc_short_pre) tx_flags |= kIpw2200DctShortPre;
    tfd.u.data.tx_flags = tx_flags;
    tfd.u.data.tx_flags_ext = (d->assoc_ieee_mode == kIpw2200ModeB) ? kIpw2200DctExtCck : kIpw2200DctExtOfdm;

    __builtin_memcpy(tfd.u.data.mchdr_area, hdr24, 24u);
    const uint16_t fc = abi::rd_le16(hdr24);
    abi::wr_le16(tfd.u.data.mchdr_area, static_cast<uint16_t>(fc & ~wifi::kFcMoreFrag));

    uint8_t* dst = d->tx22_bufs + static_cast<size_t>(slot) * kIpw2200TxBufStride;
    nic_fast_copy(dst, body, body_len);
    const uint32_t pay_pa = static_cast<uint32_t>(d->tx22_bufs_pa + static_cast<uint64_t>(slot) * kIpw2200TxBufStride);
    tfd.u.data.num_chunks = abi::cpu_to_le32(1u);
    tfd.u.data.chunk_ptr[0] = abi::cpu_to_le32(pay_pa);
    tfd.u.data.chunk_len[0] = abi::cpu_to_le16(static_cast<uint16_t>(body_len));

    __builtin_memcpy(const_cast<Ipw2200TfdFrame*>(&d->tx22_bd[slot]), &tfd, sizeof(tfd));
    d->tx22_write = (slot + 1u) % kIpw2200TxRing;
    nic_dma_wmb();
    w32(d->mmio, kIpw2200TxQ0WriteIdx, d->tx22_write);
    ++d->tx_ok;
    return true;
}

bool ipw2200_hw_rx_pending(const Ipw2x00Dev* d) {
    if (!d->fw_running) return false;
    const uint32_t hw_r = r32(d->mmio, kIpw2200RxReadIdx);
    return hw_r < kIpw2200RxRing && hw_r != d->rx22_read;
}

void ipw2200_rx_repost(Ipw2x00Dev* d, uint32_t buf_idx) {
    if (buf_idx >= kIpw2200RxRing || d->rx22_free_count >= kIpw2200RxRing) return;
    d->rx22_free_pool[d->rx22_free_tail] = static_cast<uint8_t>(buf_idx);
    d->rx22_free_tail = (d->rx22_free_tail + 1u) % kIpw2200RxRing;
    ++d->rx22_free_count;
    ipw2200_rx_restock(d);
}

void ipw2200_handle_notification(Ipw2x00Dev* d, const uint8_t* pkt) {
    // Layout: 4B rx_hdr + 8B reserved + 1B subtype (12) + 1B flags (13) + 2B size (14..15) + payload (16..)
    const uint8_t subtype = pkt[12];
    const uint16_t size = abi::rd_le16(pkt + 14u);

    switch (subtype) {
    case kIpw2200NotifScanDone:
        d->scanning = false;
        d->ev_scan_done = true;
        break;
    case kIpw2200NotifAuth:
        if (size >= 1u) {
            const uint8_t cmas = pkt[16];
            if (cmas == kIpw2200CmasAuth) {
                d->ev_fw_auth = true;
            } else if (cmas == kIpw2200CmasInit) {
                d->fw_associated = false;
                d->ev_fw_lost = true;
            }
        }
        break;
    case kIpw2200NotifAssoc:
        if (size >= 1u) {
            const uint8_t cmas = pkt[16];
            if (cmas == kIpw2200CmasAssoc) {
                d->fw_associated = true;
                d->ev_fw_assoc = true;
            } else if (cmas == kIpw2200CmasInit || (cmas == kIpw2200CmasAuth && d->fw_associated)) {
                d->fw_associated = false;
                d->ev_fw_lost = true;
            }
        }
        break;
    case kIpw2200NotifBeaconState:
        if (size >= 8u && d->fw_associated) {
            const uint32_t st = abi::rd_le32(pkt + 16u);
            // The 2915ABG reports successive misses as 06 06 22 01,
            // 07 07 22 01, ... . The last byte can also be zero. Reading
            // those status bytes as a count caused immediate disassociation.
            // Preserve ordinary LE32 reports and genuine threshold crossings.
            const uint32_t report = abi::rd_le32(pkt + 20u);
            const bool packed = d->ipw2200_fw_ver == 0x00030001u && report > 0xffffu;
            const uint32_t missed = packed ? pkt[20] : report;
            if (st == kIpw2200BeaconMissing && missed > 24u) {
                d->ev_beacon_loss = true;
            }
        }
        break;
    default:
        break;
    }
}

void ipw2200_poll_rx(Ipw2x00Dev* d, uint32_t now_ms) {
    if (!d->fw_running) return;
    const uint32_t hw_r = r32(d->mmio, kIpw2200RxReadIdx);
    if (hw_r >= kIpw2200RxRing) return;

    uint32_t budget = 32u;
    while (d->rx22_read != hw_r && budget-- > 0u) {
        const uint32_t slot = d->rx22_read;
        const uint8_t buf_idx = d->rx22_slot_buf[slot];
        d->rx22_read = (slot + 1u) % kIpw2200RxRing;
        nic_dma_rmb();

        const uint8_t* pkt = d->rx22_bufs + static_cast<size_t>(buf_idx) * kIpw2200RxBufStride;
        const uint8_t msg_type = pkt[0];

        if (msg_type == kIpw2200RxNotifType) {
            ipw2200_handle_notification(d, pkt);
        } else if (msg_type == kIpw2200RxFrameType) {
            Ipw2200RxFrame rf{};
            __builtin_memcpy(&rf, pkt + sizeof(Ipw2200TxRxCtrl), sizeof(rf));
            const uint32_t flen = abi::le16_to_cpu(rf.length);
            if (flen >= 16u && flen <= kIpw2200RxBufStride - kIpw2200RxFrameHdrSize) {
                const uint8_t* fdata = pkt + kIpw2200RxFrameHdrSize;
                const int16_t rssi_dbm = static_cast<int16_t>(rf.rssi_dbm) - 112;
                const bool is_5g = ((rf.control & 1u) == 0u) || (rf.received_channel > 14u);
                ++d->rx_ok;
                ipw_handle_rx_80211(d, fdata, flen, rssi_dbm, rf.received_channel, is_5g, now_ms);
            } else {
                ++d->rx_drop;
            }
        }
        ipw2200_rx_repost(d, buf_idx);
    }
}

void ipw2200_stop_hw(Ipw2x00Dev* d) {
    if (!d->mmio) return;
    if (d->fw_running && d->adapter_enabled) {
        if (d->scanning) {
            (void)ipw2200_send_cmd(d, kIpw2200CmdScanAbort, nullptr, 0u, 100u);
            d->scanning = false;
        }
        ipw2200_disassociate(d);
        const uint32_t phy_off = 0u;
        (void)ipw2200_send_cmd(d, kIpw2200CmdCardDisable, &phy_off, sizeof(phy_off), 100u);
    }
    ipw2200_disable_interrupts(d->mmio);
    (void)ipw2200_stop_nic(d->mmio);
    d->fw_running = false;
    d->adapter_enabled = false;
    d->fw_associated = false;
}

// =========================================================================
// Shared FullMAC 802.11 Management, EAPOL 4-Way Handshake & Data Bridge
// =========================================================================
bool ipw_send_data_80211(Ipw2x00Dev* d, const uint8_t da[6], const uint8_t sa[6],
                         const uint8_t* plain, size_t plain_len, bool encrypt) {
    if (plain_len == 0u || plain_len > 1600u) return false;

    uint8_t hdr24[24]{};
    const uint16_t fc = static_cast<uint16_t>(
        wifi::kFcTypeData | wifi::kFcData | wifi::kFcToDs | (encrypt ? wifi::kFcProtected : 0u));
    abi::wr_le16(hdr24 + 0u, fc);
    abi::wr_le16(hdr24 + 2u, 0u);
    __builtin_memcpy(hdr24 + 4u, d->bssid, 6u); // A1 = BSSID
    __builtin_memcpy(hdr24 + 10u, sa, 6u);      // A2 = SA
    __builtin_memcpy(hdr24 + 16u, da, 6u);      // A3 = DA
    abi::wr_le16(hdr24 + 22u, static_cast<uint16_t>((d->dot11_tx_seq++ & 0x0FFFu) << 4));

    uint8_t body[1640];
    size_t body_len = 0u;
    if (!encrypt) {
        __builtin_memcpy(body, plain, plain_len);
        body_len = plain_len;
    } else if (d->active_sec == WifiSec::kWep) {
        uint8_t iv[3] = {
            static_cast<uint8_t>(d->wep_iv),
            static_cast<uint8_t>(d->wep_iv >> 8),
            static_cast<uint8_t>(d->wep_iv >> 16),
        };
        ++d->wep_iv;
        body_len = wifi::wep_encrypt(d->wep_key, d->wep_key_len, 0u, iv, plain, plain_len, body);
    } else if (d->pairwise_cipher == WifiCipher::kCcmp && d->ptk_valid) {
        body_len = wifi::ccmp_encrypt_frame(d->ptk + 32u, 0u, d->tx_pn++, hdr24, 24u, plain, plain_len, body);
    } else if (d->pairwise_cipher == WifiCipher::kTkip && d->ptk_valid) {
        body_len = wifi::tkip_encrypt_frame(d->ptk + 32u, d->ptk + 56u, 0u, d->tx_pn++,
                                            sa, da, sa, 0u, plain, plain_len, body);
    } else {
        ++d->tx_crypto_err;
        return false;
    }

    if (body_len == 0u) {
        ++d->tx_crypto_err;
        return false;
    }

    const bool ok = d->is_2100 ? ipw2100_tx_data(d, da, sa, body, body_len, encrypt)
                               : ipw2200_tx_data(d, hdr24, body, body_len);
    if (ok) ++d->tx_frames;
    return ok;
}

void ipw_send_eapol_key(Ipw2x00Dev* d, uint8_t desc_type, uint16_t key_info, uint16_t key_len,
                        const uint8_t replay[8], const uint8_t nonce[32],
                        const uint8_t* key_data, size_t key_data_len, bool encrypt_80211) {
    uint8_t llc_buf[8 + 4 + 95 + 64]{};
    __builtin_memcpy(llc_buf, wifi::kLlcSnapHdr, 6u);
    abi::wr_be16(llc_buf + 6u, wifi::kEtherTypeEapol);

    uint8_t* e = llc_buf + 8u;
    const size_t body_len = 95u + key_data_len;
    e[0] = 1u; // EAPOL v1
    e[1] = wifi::kEapolTypeKey;
    abi::wr_be16(e + 2u, static_cast<uint16_t>(body_len));

    uint8_t* k = e + 4u;
    k[0] = desc_type;
    abi::wr_be16(k + 1u, key_info);
    abi::wr_be16(k + 3u, key_len);
    __builtin_memcpy(k + 5u, replay, 8u);
    if (nonce) __builtin_memcpy(k + 13u, nonce, 32u);
    abi::wr_be16(k + 93u, static_cast<uint16_t>(key_data_len));
    if (key_data && key_data_len > 0u) __builtin_memcpy(k + 95u, key_data, key_data_len);

    if (key_info & wifi::kKeyInfoMic) {
        uint8_t mic[16];
        compute_eapol_mic(key_info & wifi::kKeyInfoVerMask, d->ptk, e, 4u + body_len, mic);
        __builtin_memcpy(k + 77u, mic, 16u);
    }

    (void)ipw_send_data_80211(d, d->bssid, d->mac, llc_buf, 8u + 4u + body_len, encrypt_80211);
}

void ipw_handle_eapol(Ipw2x00Dev* d, const uint8_t* eapol, size_t len, bool was_encrypted, uint32_t now_ms) {
    if (len < 4u + 95u || eapol[1] != wifi::kEapolTypeKey) return;
    const size_t body_len = abi::rd_be16(eapol + 2u);
    if (4u + body_len > len || body_len < 95u) return;

    const uint8_t* k = eapol + 4u;
    const uint8_t desc_type = k[0];
    if (desc_type != wifi::kKeyDescRsn && desc_type != wifi::kKeyDescWpa) return;

    const uint16_t key_info = abi::rd_be16(k + 1u);
    const uint16_t key_ver  = key_info & wifi::kKeyInfoVerMask;
    const uint16_t key_len  = abi::rd_be16(k + 3u);
    const uint8_t* replay   = k + 5u;
    const uint8_t* nonce    = k + 13u;
    const uint8_t* key_iv   = k + 45u;
    const uint8_t* key_mic  = k + 77u;
    const uint16_t kd_len   = abi::rd_be16(k + 93u);
    if (95u + kd_len > body_len) return;
    const uint8_t* kd       = k + 95u;

    const uint64_t rc = rd_be64(replay);
    if (d->have_eapol_replay && rc <= d->last_eapol_replay && (key_info & wifi::kKeyInfoMic)) return;

    const bool is_pairwise = (key_info & wifi::kKeyInfoPairwise) != 0u;
    const bool has_ack     = (key_info & wifi::kKeyInfoAck) != 0u;
    const bool has_mic     = (key_info & wifi::kKeyInfoMic) != 0u;
    const bool has_install = (key_info & wifi::kKeyInfoInstall) != 0u;
    const bool has_secure  = (key_info & wifi::kKeyInfoSecure) != 0u;
    const bool enc_kd      = (key_info & wifi::kKeyInfoEncKeyData) != 0u;

    if (!has_ack) return;

    // --- 4-Way Handshake Message 1: Pairwise + Ack, no MIC ---
    if (is_pairwise && !has_mic && !has_install) {
        if (!d->have_pmk) return;
        if (d->state == WifiState::kConnected && !was_encrypted) return;
        if (!ipw_fill_random(d, d->snonce, 32u)) return; // AP will retransmit M1
        __builtin_memcpy(d->anonce, nonce, 32u);
        const size_t ptk_len = (d->pairwise_cipher == WifiCipher::kTkip) ? 64u : 48u;
        wifi::wpa_derive_ptk(d->pmk, d->bssid, d->mac, d->anonce, d->snonce, d->ptk, ptk_len);
        if (d->state != WifiState::kConnected) d->ptk_valid = false;
        d->last_eapol_replay = rc;
        d->have_eapol_replay = true;

        const uint16_t m2_info = static_cast<uint16_t>(key_ver | wifi::kKeyInfoPairwise | wifi::kKeyInfoMic);
        const uint16_t m2_klen = (desc_type == wifi::kKeyDescRsn) ? 0u : key_len;
        ipw_send_eapol_key(d, desc_type, m2_info, m2_klen, replay, d->snonce, d->sec_ie, d->sec_ie_len,
                           was_encrypted && d->ptk_valid);
        d->state_deadline_ms = now_ms + kIpwEapolTimeoutMs;
        return;
    }

    // Subsequent messages require valid MIC under KCK (ptk[0..15])
    if (!has_mic) return;
    uint8_t verify_buf[512];
    const size_t eapol_len = 4u + body_len;
    if (eapol_len > sizeof(verify_buf)) return;
    __builtin_memcpy(verify_buf, eapol, eapol_len);
    __builtin_memset(verify_buf + 4u + 77u, 0, 16u);
    uint8_t calc_mic[16];
    compute_eapol_mic(key_ver, d->ptk, verify_buf, eapol_len, calc_mic);
    if (!crypto::equal(calc_mic, key_mic, 16u)) {
        ++d->rx_crypto_err;
        if (d->state == WifiState::kHandshake) {
            d->last_error = "bad_psk";
            d->state = WifiState::kError;
        }
        return;
    }
    d->last_eapol_replay = rc;
    d->have_eapol_replay = true;

    // --- 4-Way Handshake Message 3: Pairwise + Ack + MIC ---
    if (is_pairwise) {
        if (!crypto::equal(nonce, d->anonce, 32u)) {
            ++d->rx_crypto_err;
            return;
        }
        if (enc_kd) {
            if (key_ver == wifi::kKeyInfoVerHmacSha1) {
                if (kd_len < 24u || (kd_len & 7u) != 0u || kd_len > 256u) {
                    ++d->rx_crypto_err;
                    d->last_error = "gtk_unwrap";
                    return;
                }
                uint8_t unwrapped[256];
                if (!crypto::aes_key_unwrap(unwrapped, d->ptk + 16u, kd, (kd_len / 8u) - 1u)) {
                    ++d->rx_crypto_err;
                    d->last_error = "gtk_unwrap";
                    return;
                }
                size_t gtk_len = 0u;
                uint8_t kid = 1u;
                if (extract_gtk_from_kde(unwrapped, kd_len - 8u, d->gtk, &gtk_len, &kid)) {
                    d->gtk_id = kid;
                    d->gtk_valid = true;
                    d->rx_pn_group = 0u;
                    d->rx_pn_group_init = false;
                }
            }
        }

        // Send M4 BEFORE enabling PTK so M4 is sent unencrypted per IEEE 802.11i
        const uint16_t m4_info = static_cast<uint16_t>(
            key_ver | wifi::kKeyInfoPairwise | wifi::kKeyInfoMic |
            (has_secure ? wifi::kKeyInfoSecure : 0u));
        ipw_send_eapol_key(d, desc_type, m4_info, 0u, replay, nullptr, nullptr, 0u,
                           was_encrypted && d->ptk_valid);

        d->ptk_valid = true;
        d->tx_pn = 1u;
        __builtin_memset(d->rx_pn_unicast, 0, sizeof(d->rx_pn_unicast));
        d->rx_pn_unicast_init_mask = 0u;
        d->state = WifiState::kConnected;
        d->last_error = nullptr;
        return;
    }

    // --- Group Key Handshake Message 1: !Pairwise + Ack + MIC + Secure ---
    if (!is_pairwise && has_secure && kd_len > 0u && kd_len <= 128u) {
        if (key_ver == wifi::kKeyInfoVerHmacSha1 && kd_len >= 24u && (kd_len & 7u) == 0u) {
            uint8_t unwrapped[128];
            if (crypto::aes_key_unwrap(unwrapped, d->ptk + 16u, kd, (kd_len / 8u) - 1u)) {
                size_t gtk_len = 0u;
                uint8_t kid = static_cast<uint8_t>((key_info & wifi::kKeyInfoIdxMask) >> 4);
                if (extract_gtk_from_kde(unwrapped, kd_len - 8u, d->gtk, &gtk_len, &kid)) {
                    d->gtk_id = kid;
                    d->gtk_valid = true;
                } else if (kd_len - 8u == 16u || kd_len - 8u == 32u) {
                    __builtin_memcpy(d->gtk, unwrapped, kd_len - 8u);
                    d->gtk_id = kid;
                    d->gtk_valid = true;
                }
                d->rx_pn_group = 0u;
                d->rx_pn_group_init = false;
            }
        } else if (key_ver == wifi::kKeyInfoVerHmacMd5 && (kd_len == 16u || kd_len == 32u)) {
            rc4_wpa1_key_decrypt(d->ptk + 16u, key_iv, kd, d->gtk, kd_len);
            d->gtk_id = static_cast<uint8_t>((key_info & wifi::kKeyInfoIdxMask) >> 4);
            d->gtk_valid = true;
            d->rx_pn_group = 0u;
            d->rx_pn_group_init = false;
        }
        const uint16_t gm2_info = static_cast<uint16_t>(
            key_ver | (key_info & wifi::kKeyInfoIdxMask) | wifi::kKeyInfoMic | wifi::kKeyInfoSecure);
        ipw_send_eapol_key(d, desc_type, gm2_info, 0u, replay, nullptr, nullptr, 0u, d->ptk_valid);
    }
}

void ipw_handle_beacon_or_probe(Ipw2x00Dev* d, const uint8_t* f, size_t len,
                                int16_t rssi_dbm, uint8_t rx_ch, bool is_5g, uint32_t now_ms) {
    if (len < 24u + 12u) return;
    const uint8_t* bssid = f + 16u;
    const uint32_t tsf_lo = abi::rd_le32(f + 24u);
    const uint32_t tsf_hi = abi::rd_le32(f + 28u);
    const uint16_t beacon_int = abi::rd_le16(f + 32u);
    const uint16_t cap = abi::rd_le16(f + 34u);

    if (d->state == WifiState::kConnected && __builtin_memcmp(bssid, d->bssid, 6u) == 0) {
        d->rssi_dbm = rssi_dbm;
    }

    uint8_t ssid[32]{};
    uint8_t ssid_len = 0u;
    uint8_t ds_ch = 0u;
    uint8_t rates[12]{};
    uint8_t rates_len = 0u;
    bool has_ofdm = is_5g;
    bool has_rsn = false, has_wpa = false;
    WifiCipher rsn_pw = WifiCipher::kNone, rsn_grp = WifiCipher::kNone;
    WifiCipher wpa_pw = WifiCipher::kNone, wpa_grp = WifiCipher::kNone;

    size_t pos = 36u;
    while (pos + 2u <= len) {
        const uint8_t id = f[pos];
        const uint8_t ilen = f[pos + 1u];
        if (pos + 2u + ilen > len) break;
        const uint8_t* body = f + pos + 2u;
        if (id == wifi::kIeSsid && ilen <= 32u) {
            ssid_len = ilen;
            if (ilen) __builtin_memcpy(ssid, body, ilen);
        } else if (id == wifi::kIeDsParamSet && ilen == 1u) {
            ds_ch = body[0];
        } else if (id == wifi::kIeSuppRates || id == wifi::kIeExtSuppRates) {
            for (uint8_t i = 0u; i < ilen; ++i) {
                const uint8_t rv = static_cast<uint8_t>(body[i] & 0x7Fu);
                // 6, 9, 12, 18, 24, 36, 48, 54 Mbps are OFDM rates
                if (rv == 12u || rv == 18u || rv == 24u || rv == 36u ||
                    rv == 48u || rv == 72u || rv == 96u || rv == 108u) {
                    has_ofdm = true;
                }
                if (rates_len < 12u) rates[rates_len++] = body[i];
            }
        } else if (id == wifi::kIeRsn && ilen >= 6u) {
            has_rsn = true;
            parse_rsn_or_wpa(body, ilen, kRsnOui, &rsn_grp, &rsn_pw);
        } else if (id == wifi::kIeVendor && ilen >= 10u && __builtin_memcmp(body, kWpaOui, 4u) == 0) {
            has_wpa = true;
            parse_rsn_or_wpa(body + 4u, ilen - 4u, kWpaOui, &wpa_grp, &wpa_pw);
        }
        pos += 2u + ilen;
    }

    // Find existing entry by BSSID or allocate/replace weakest
    size_t idx = d->bss_count;
    for (size_t i = 0u; i < d->bss_count; ++i) {
        if (__builtin_memcmp(d->bss_list[i].info.bssid, bssid, 6u) == 0) {
            idx = i;
            break;
        }
    }
    if (idx == d->bss_count) {
        if (d->bss_count < kIpwMaxBss) {
            idx = d->bss_count++;
        } else {
            size_t worst = 0u;
            for (size_t i = 1u; i < kIpwMaxBss; ++i) {
                if (d->bss_list[i].info.signal_dbm < d->bss_list[worst].info.signal_dbm) worst = i;
            }
            if (rssi_dbm <= d->bss_list[worst].info.signal_dbm) return;
            idx = worst;
        }
        d->bss_list[idx] = IpwBssEntry{};
        __builtin_memcpy(d->bss_list[idx].info.bssid, bssid, 6u);
    }

    IpwBssEntry& e = d->bss_list[idx];
    if (ssid_len > 0u) {
        e.info.ssid_len = ssid_len;
        __builtin_memcpy(e.info.ssid, ssid, ssid_len);
    }
    const uint8_t ch = ds_ch ? ds_ch : (rx_ch ? rx_ch : d->cur_channel);
    const uint8_t band = (is_5g || ch > 14u) ? 1u : 0u;
    const uint16_t freq = channel_to_freq(ch, band);
    e.info.channel = ch;
    e.info.freq_mhz = freq ? freq : d->cur_freq_mhz;
    e.info.signal_dbm = rssi_dbm;
    e.cap = cap;
    e.beacon_interval = beacon_int ? beacon_int : 100u;
    e.tsf_lo = tsf_lo;
    e.tsf_hi = tsf_hi;
    if (rates_len > 0u) {
        e.rates_len = rates_len;
        __builtin_memcpy(e.rates, rates, rates_len);
    }
    e.has_ofdm = has_ofdm;
    e.has_rsn = has_rsn;
    e.has_wpa = has_wpa;
    e.rsn_pairwise = rsn_pw;
    e.rsn_group = rsn_grp;
    e.wpa_pairwise = wpa_pw;
    e.wpa_group = wpa_grp;
    e.last_seen_ms = now_ms;

    if (has_rsn && has_wpa) {
        e.info.sec = WifiSec::kWpaWpa2;
        e.info.cipher = (rsn_pw != WifiCipher::kNone) ? rsn_pw : WifiCipher::kCcmp;
        e.info.secure = true;
    } else if (has_rsn) {
        e.info.sec = WifiSec::kWpa2;
        e.info.cipher = (rsn_pw != WifiCipher::kNone) ? rsn_pw : WifiCipher::kCcmp;
        e.info.secure = true;
    } else if (has_wpa) {
        e.info.sec = WifiSec::kWpa;
        e.info.cipher = (wpa_pw != WifiCipher::kNone) ? wpa_pw : WifiCipher::kTkip;
        e.info.secure = true;
    } else if (cap & wifi::kCapPrivacy) {
        e.info.sec = WifiSec::kWep;
        e.info.cipher = WifiCipher::kWep104;
        e.info.secure = true;
    } else {
        e.info.sec = WifiSec::kOpen;
        e.info.cipher = WifiCipher::kNone;
        e.info.secure = false;
    }
}

void ipw_handle_rx_data(Ipw2x00Dev* d, const uint8_t* f, size_t len, uint32_t now_ms) {
    if (d->state != WifiState::kConnected && d->state != WifiState::kHandshake) return;
    if (len < 24u) return;

    const uint16_t fc = abi::rd_le16(f);
    const uint16_t subtype = fc & wifi::kFcSubtypeMask;
    if (subtype == wifi::kFcNullData || subtype == wifi::kFcQosNull) return;
    // Infrastructure STA receives FromDS=1, ToDS=0: A1=DA, A2=BSSID, A3=SA
    if ((fc & (wifi::kFcToDs | wifi::kFcFromDs)) != wifi::kFcFromDs) return;
    if (is_zero_mac(d->bssid)) {
        // IPW2100 firmware may populate IPW_ORD_STAT_ASSN_AP_BSSID slightly after ASSOCIATED;
        // learn BSSID from the first FromDS data/EAPOL frame if still unset.
        if (d->is_2100 && d->fw_associated) {
            ipw2100_query_assoc_ordinals(d);
            if (is_zero_mac(d->bssid)) __builtin_memcpy(d->bssid, f + 10u, 6u);
        } else {
            return;
        }
    }
    if (__builtin_memcmp(f + 10u, d->bssid, 6u) != 0) return;

    const uint8_t* da = f + 4u;
    const uint8_t* sa = f + 16u;
    // Drop our own echoed multicast/broadcast packets
    if (__builtin_memcmp(sa, d->mac, 6u) == 0) return;

    const bool is_group = (da[0] & 1u) != 0u;
    if (!is_group && __builtin_memcmp(da, d->mac, 6u) != 0) return;

    const size_t hdr_len = wifi::ieee80211_hdr_len(fc);
    if (len <= hdr_len) return;

    const uint8_t* body = f + hdr_len;
    const size_t body_len = len - hdr_len;
    uint8_t plain_buf[1600];
    const uint8_t* plain = body;
    size_t plain_len = body_len;

    if (fc & wifi::kFcProtected) {
        if (body_len > sizeof(plain_buf)) return;
        const bool is_qos = (fc & 0x0080u) != 0u;
        const uint8_t prio = is_qos ? static_cast<uint8_t>(f[24] & 0x0Fu) : 0u;

        if (d->active_sec == WifiSec::kWep) {
            plain_len = wifi::wep_decrypt(d->wep_key, d->wep_key_len, body, body_len, plain_buf);
        } else {
            const WifiCipher cipher = is_group ? d->group_cipher : d->pairwise_cipher;
            const bool have_key = is_group ? d->gtk_valid : d->ptk_valid;
            if (!have_key) return;
            uint64_t pn = 0u;
            uint8_t kid = 0u;
            if (cipher == WifiCipher::kCcmp) {
                const uint8_t* tk = is_group ? d->gtk : (d->ptk + 32u);
                plain_len = wifi::ccmp_decrypt_frame(tk, f, hdr_len, body, body_len, plain_buf, &pn, &kid);
            } else if (cipher == WifiCipher::kTkip) {
                const uint8_t* tk = is_group ? d->gtk : (d->ptk + 32u);
                const uint8_t* mkey = is_group ? (d->gtk + 16u) : (d->ptk + 48u);
                plain_len = wifi::tkip_decrypt_frame(tk, mkey, f + 10u, da, sa, prio, body, body_len, plain_buf, &pn, &kid);
            } else {
                plain_len = 0u;
            }
            if (plain_len > 0u) {
                if (is_group) {
                    if (d->rx_pn_group_init && pn <= d->rx_pn_group) {
                        ++d->rx_group_pn;
                        ++d->rx_crypto_err;
                        return;
                    }
                    ++d->rx_group_ok;
                    d->rx_pn_group = pn;
                    d->rx_pn_group_init = true;
                } else {
                    const uint8_t tid = static_cast<uint8_t>(prio & 0x0Fu);
                    const uint16_t bit = static_cast<uint16_t>(1u << tid);
                    if ((d->rx_pn_unicast_init_mask & bit) != 0u && pn <= d->rx_pn_unicast[tid]) {
                        ++d->rx_unicast_pn;
                        ++d->rx_crypto_err;
                        return;
                    }
                    d->rx_pn_unicast[tid] = pn;
                    d->rx_pn_unicast_init_mask |= bit;
                }
            }
        }
        if (plain_len == 0u) {
            if (is_group) ++d->rx_group_invalid;
            else ++d->rx_unicast_invalid;
            ++d->rx_crypto_err;
            return;
        }
        plain = plain_buf;
    }

    // Verify LLC/SNAP header (AA AA 03 00 00 00 <ethertype>)
    if (plain_len < 8u || __builtin_memcmp(plain, wifi::kLlcSnapHdr, 6u) != 0) return;
    const uint16_t ethertype = abi::rd_be16(plain + 6u);
    if (ethertype == wifi::kEtherTypeEapol) {
        ipw_handle_eapol(d, plain + 8u, plain_len - 8u, (fc & wifi::kFcProtected) != 0u, now_ms);
        return;
    }

    if (d->state != WifiState::kConnected) return;
    if (d->active_sec != WifiSec::kOpen && !(fc & wifi::kFcProtected)) return;

    const uint8_t next_tail = static_cast<uint8_t>((d->eth_rx_tail + 1u) & (kIpwEthRxSlots - 1u));
    if (next_tail == d->eth_rx_head) return; // RX queue full

    const size_t eth_len = 12u + (plain_len - 6u);
    if (eth_len > kIpwEthMaxFrame) return;

    uint8_t* out = d->eth_rx_buf[d->eth_rx_tail];
    __builtin_memcpy(out + 0u, da, 6u);
    __builtin_memcpy(out + 6u, sa, 6u);
    __builtin_memcpy(out + 12u, plain + 6u, plain_len - 6u);
    d->eth_rx_len[d->eth_rx_tail] = static_cast<uint16_t>(eth_len);
    d->eth_rx_tail = next_tail;
    ++d->rx_frames;
}

void ipw_handle_rx_80211(Ipw2x00Dev* d, const uint8_t* frame, size_t len,
                         int16_t rssi_dbm, uint8_t rx_ch, bool is_5g, uint32_t now_ms) {
    if (len < 16u) return;
    const uint16_t fc = abi::rd_le16(frame);
    const uint16_t type = fc & wifi::kFcTypeMask;
    if (type == wifi::kFcTypeMgmt) {
        ++d->rx_mgmt;
        const uint16_t subtype = fc & wifi::kFcSubtypeMask;
        if (subtype == wifi::kFcBeacon || subtype == wifi::kFcProbeResp) {
            ipw_handle_beacon_or_probe(d, frame, len, rssi_dbm, rx_ch, is_5g, now_ms);
        }
    } else if (type == wifi::kFcTypeData) {
        ipw_handle_rx_data(d, frame, len, now_ms);
    }
}

// =========================================================================
// FullMAC Station Control & Deferred Event Service
// =========================================================================
const IpwBssEntry* ipw_find_best_bss(const Ipw2x00Dev* d, const uint8_t* ssid, uint8_t ssid_len) {
    const IpwBssEntry* best = nullptr;
    for (size_t i = 0u; i < d->bss_count; ++i) {
        const IpwBssEntry& b = d->bss_list[i];
        if (b.info.ssid_len != ssid_len) continue;
        if (__builtin_memcmp(b.info.ssid, ssid, ssid_len) != 0) continue;
        if (!best || b.info.signal_dbm > best->info.signal_dbm) best = &b;
    }
    return best;
}

void ipw_begin_connect_to_bss(Ipw2x00Dev* d, const IpwBssEntry* b, uint32_t now_ms) {
    ipw_reset_crypto_state(d);
    d->sec_ie_len = 0u;
    d->fw_associated = false;

    if (b) {
        __builtin_memcpy(d->bssid, b->info.bssid, 6u);
        d->cur_freq_mhz = b->info.freq_mhz ? b->info.freq_mhz : 2412u;
        d->cur_channel = b->info.channel ? b->info.channel : freq_to_channel(d->cur_freq_mhz);
        d->rssi_dbm = b->info.signal_dbm;
    } else {
        __builtin_memset(d->bssid, 0, 6u);
    }

    if (d->target_auth == TargetAuth::kOpen) {
        d->active_sec = WifiSec::kOpen;
        d->pairwise_cipher = WifiCipher::kNone;
        d->group_cipher = WifiCipher::kNone;
    } else if (d->target_auth == TargetAuth::kWep) {
        d->active_sec = WifiSec::kWep;
        d->pairwise_cipher = (d->wep_key_len == 5u) ? WifiCipher::kWep40 : WifiCipher::kWep104;
        d->group_cipher = d->pairwise_cipher;
    } else if (d->target_auth == TargetAuth::kWpa) {
        if (!b || b->has_rsn) {
            d->active_sec = WifiSec::kWpa2;
            d->pairwise_cipher = (b && b->rsn_pairwise != WifiCipher::kNone) ? b->rsn_pairwise : WifiCipher::kCcmp;
            d->group_cipher = (b && b->rsn_group != WifiCipher::kNone) ? b->rsn_group : d->pairwise_cipher;
            build_rsn_ie(d->group_cipher, d->pairwise_cipher, d->sec_ie, &d->sec_ie_len);
        } else {
            d->active_sec = WifiSec::kWpa;
            d->pairwise_cipher = (b->wpa_pairwise != WifiCipher::kNone) ? b->wpa_pairwise : WifiCipher::kTkip;
            d->group_cipher = (b->wpa_group != WifiCipher::kNone) ? b->wpa_group : WifiCipher::kTkip;
            build_wpa_ie(d->group_cipher, d->pairwise_cipher, d->sec_ie, &d->sec_ie_len);
        }
    }

    bool ok = false;
    if (d->is_2100) {
        ok = ipw2100_start_assoc(d, b);
    } else if (b) {
        ok = ipw2200_start_assoc(d, *b);
    }

    if (ok) {
        d->state = WifiState::kAuth;
        d->last_error = nullptr;
        d->state_deadline_ms = now_ms + kIpwAssocTimeoutMs;
    } else {
        d->state = WifiState::kError;
        d->last_error = "assoc_cmd";
        d->reconnect_after_ms = now_ms + kIpwReconnectMs;
    }
}

void ipw_finish_scan(Ipw2x00Dev* d, uint32_t now_ms) {
    d->scanning = false;
    if (d->pending_connect && d->has_target) {
        d->pending_connect = false;
        const IpwBssEntry* b = ipw_find_best_bss(d, d->target_ssid, d->target_ssid_len);
        if (b || d->is_2100) {
            d->wep_shared_key = false;
            ipw_begin_connect_to_bss(d, b, now_ms);
            return;
        }
        d->state = WifiState::kError;
        d->last_error = "no_ap";
        d->reconnect_after_ms = now_ms + kIpwReconnectMs;
        return;
    }

    if (d->state == WifiState::kScanning) {
        if (d->fw_associated && (d->active_sec == WifiSec::kOpen || d->active_sec == WifiSec::kWep || d->ptk_valid)) {
            d->state = WifiState::kConnected;
        } else {
            d->state = WifiState::kIdle;
        }
    }
}

void ipw_service_events(Ipw2x00Dev* d, uint32_t now_ms) {
    if (d->ev_scan_done) {
        d->ev_scan_done = false;
        ipw_finish_scan(d, now_ms);
    }

    if (d->ev_fw_auth) {
        d->ev_fw_auth = false;
        if (d->state == WifiState::kAuth) {
            d->state = WifiState::kAssoc;
            d->state_deadline_ms = now_ms + kIpwAssocTimeoutMs;
        }
    }

    if (d->ev_fw_assoc) {
        d->ev_fw_assoc = false;
        if (!d->is_2100) {
            // The association command already uses the selected band configuration.
            // Reprogramming it here can stall the 2915ABG before the first EAPOL frame.
            d->tx_rate_mbps = (d->assoc_ieee_mode == kIpw2200ModeB) ? 11u : 54u;
        }
        if (d->state == WifiState::kAuth || d->state == WifiState::kAssoc ||
            (d->is_2100 && d->has_target && d->state != WifiState::kConnected && d->state != WifiState::kHandshake)) {
            if (d->active_sec == WifiSec::kOpen || d->active_sec == WifiSec::kWep) {
                d->state = WifiState::kConnected;
                d->last_error = nullptr;
            } else {
                d->state = WifiState::kHandshake;
                d->last_error = nullptr;
                d->state_deadline_ms = now_ms + kIpwEapolTimeoutMs;
            }
        }
    }

    if (d->ev_beacon_loss) {
        d->ev_beacon_loss = false;
        if (!d->is_2100 && d->fw_associated) {
            ipw2200_disassociate(d);
            d->ev_fw_lost = true;
        }
    }

    if (d->ev_fw_lost) {
        d->ev_fw_lost = false;
        const bool was_connecting = (d->state == WifiState::kAuth || d->state == WifiState::kAssoc);
        const bool was_active = (was_connecting || d->state == WifiState::kHandshake || d->state == WifiState::kConnected);
        if (was_connecting && d->active_sec == WifiSec::kWep && !d->wep_shared_key) {
            // Retry WEP association once with Shared Key authentication
            d->wep_shared_key = true;
            const IpwBssEntry* b = ipw_find_best_bss(d, d->target_ssid, d->target_ssid_len);
            if (b || d->is_2100) {
                ipw_begin_connect_to_bss(d, b, now_ms);
                return;
            }
        }
        if (was_active) {
            ipw_reset_crypto_state(d);
            d->tx_rate_mbps = 0u;
            d->last_error = d->rf_killed ? "rfkill" : (was_connecting ? "assoc_failed" : "disassoc");
            d->state = WifiState::kError;
            d->reconnect_after_ms = now_ms + kIpwReconnectMs;
        }
    }
}

void ipw_poll_rx(Ipw2x00Dev* d, uint32_t now_ms) {
    d->last_now_ms = now_ms;
    if (!d->fw_running) return;
    if (d->is_2100) ipw2100_poll_rx(d, now_ms);
    else ipw2200_poll_rx(d, now_ms);
    ipw_service_events(d, now_ms);
}

int32_t ipw_start_scan_common(Ipw2x00Dev* d, uint32_t now_ms, bool direct_target) {
    if (!d->fw_running || !d->radio_on || ipw_rf_kill_active(d)) return abi::kErrIo;
    d->last_now_ms = now_ms;
    d->last_error = nullptr;
    d->ev_scan_done = false;
    if (!d->fw_associated) d->bss_count = 0u;

    bool ok = false;
    if (d->is_2100) {
        ok = ipw2100_start_scan(d);
    } else {
        const uint8_t* ssid = (direct_target && d->target_ssid_len > 0u) ? d->target_ssid : nullptr;
        const uint8_t slen = (direct_target && d->target_ssid_len > 0u) ? d->target_ssid_len : 0u;
        ok = ipw2200_start_scan(d, ssid, slen);
    }
    if (!ok) {
        d->last_error = "scan command failed";
        return abi::kErrIo;
    }

    d->state = WifiState::kScanning;
    d->scan_deadline_ms = now_ms + kIpwScanTimeoutMs;
    return abi::kErrOk;
}

void ipw_prepare_new_join(Ipw2x00Dev* d) {
    if (d->fw_associated || d->state == WifiState::kAuth || d->state == WifiState::kAssoc ||
        d->state == WifiState::kHandshake || d->state == WifiState::kConnected) {
        if (d->is_2100) ipw2100_disassociate(d);
        else ipw2200_disassociate(d);
    }
    ipw_reset_crypto_state(d);
    d->state = WifiState::kIdle;
    d->last_error = nullptr;
    d->pending_connect = false;
    d->wep_shared_key = false;
    d->tx_rate_mbps = 0u;
    d->ev_fw_auth = d->ev_fw_assoc = d->ev_fw_lost = d->ev_beacon_loss = false;
}

// =========================================================================
// Direct FullMAC NicDev Callbacks
// =========================================================================
void ipw_nic_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t len) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    if (d->state != WifiState::kConnected || !frame || len < 14u || len > 1518u) return;

    uint8_t llc[1536];
    __builtin_memcpy(llc, wifi::kLlcSnapHdr, 6u);
    __builtin_memcpy(llc + 6u, frame + 12u, len - 12u); // EtherType + payload
    const size_t llc_len = 6u + (len - 12u);
    const bool enc = (d->active_sec != WifiSec::kOpen);
    (void)ipw_send_data_80211(d, frame + 0u, frame + 6u, llc, llc_len, enc);
}

bool ipw_nic_rx_has_pending(const NicDev* self) {
    auto* d = const_cast<Ipw2x00Dev*>(reinterpret_cast<const Ipw2x00Dev*>(self));
    if (d->fw_running && (d->is_2100 ? ipw2100_hw_rx_pending(d) : ipw2200_hw_rx_pending(d))) {
        ipw_poll_rx(d, d->ring ? ipw_now_ms(*d->ring) : d->last_now_ms);
    }
    return d->eth_rx_head != d->eth_rx_tail;
}

bool ipw_nic_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    Ipw2x00Dev* d = ipw_self(self);
    ipw_poll_rx(d, d->ring ? ipw_now_ms(*d->ring) : d->last_now_ms);
    if (d->eth_rx_head == d->eth_rx_tail) return false;
    const uint8_t slot = d->eth_rx_head;
    d->eth_rx_head = static_cast<uint8_t>((d->eth_rx_head + 1u) & (kIpwEthRxSlots - 1u));
    *frame_out = d->eth_rx_buf[slot];
    *len_out = d->eth_rx_len[slot];
    *token_out = slot;
    return true;
}

void ipw_nic_rx_repost(NicDev* /*self*/, uint32_t /*token*/) {
    // Ethernet RX slots are static; hardware RX descriptors are reposted inside ipw_poll_rx.
}

void ipw_nic_ack_irq(NicDev* self) {
    Ipw2x00Dev* d = ipw_self(self);
    if (!d || !d->mmio) return;
    const uint32_t inta = r32(d->mmio, kIpwInta);
    if (inta == 0u || inta == 0xFFFFFFFFu) return;

    w32(d->mmio, kIpwInta, inta);
    ++d->irq_count;

    if (inta & (kIpwIntaFatalError | kIpwIntaParityError)) {
        ++d->fw_errors;
    }
    if (d->is_2100) {
        if (inta & (kIpw2100IntaTxXfer | kIpw2100IntaTxComplete)) {
            ipw2100_reclaim_tx(d);
        }
    } else {
        if (inta & kIpw2200IntaRfKillDone) {
            d->rf_killed = true;
            d->fw_associated = false;
            d->ev_fw_lost = true;
        }
        if (inta & (kIpw2200IntaTxCmdQueue | kIpw2200IntaTxQ1 | kIpw2200IntaTxQ2 |
                    kIpw2200IntaTxQ3 | kIpw2200IntaTxQ4)) {
            ipw2200_reclaim_tx(d);
        }
    }
}

void ipw_nic_tx_poll(NicDev* self) {
    Ipw2x00Dev* d = ipw_self(self);
    if (!d || !d->fw_running) return;
    if (d->is_2100) ipw2100_reclaim_tx(d);
    else ipw2200_reclaim_tx(d);
}

bool ipw_nic_link_up(NicDev* self) {
    return ipw_self(self)->state == WifiState::kConnected;
}

void ipw_nic_stop(NicDev* self, abi::IoRing& ring) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    if (d->rng_fd >= 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(d->rng_fd), 0, 0, 0, 3));
        d->rng_fd = -1;
    }
    if (d->is_2100) ipw2100_stop_hw(d);
    else ipw2200_stop_hw(d);
}

// =========================================================================
// Direct FullMAC WifiOps Callbacks
// =========================================================================
int32_t ipw_wifi_scan(NicDev* self, abi::IoRing& ring) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    return ipw_start_scan_common(d, ipw_now_ms(ring), false);
}

bool ipw_wifi_bss(NicDev* self, uint32_t index, WifiBss* out) {
    Ipw2x00Dev* d = ipw_self(self);
    if (index >= d->bss_count || !out) return false;

    uint8_t order[kIpwMaxBss];
    for (size_t i = 0u; i < d->bss_count; ++i) order[i] = static_cast<uint8_t>(i);
    for (size_t i = 1u; i < d->bss_count; ++i) {
        const uint8_t key = order[i];
        size_t j = i;
        while (j > 0u && d->bss_list[order[j - 1u]].info.signal_dbm < d->bss_list[key].info.signal_dbm) {
            order[j] = order[j - 1u];
            --j;
        }
        order[j] = key;
    }
    *out = d->bss_list[order[index]].info;
    return true;
}

int32_t ipw_wifi_join(NicDev* self, abi::IoRing& ring, const uint8_t* ssid, size_t ssid_len,
                      const char* passphrase, size_t passphrase_len) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    if (!d->radio_on || ipw_rf_kill_active(d)) return abi::kErrIo;
    if (!ssid || ssid_len == 0u || ssid_len > 32u) return abi::kErrInval;

    const bool is_wpa = (passphrase != nullptr && passphrase_len > 0u);
    uint8_t new_pmk[32]{};
    if (is_wpa) {
        if (passphrase_len < 8u || passphrase_len > 64u) return abi::kErrInval;
        if (passphrase_len == 64u) {
            if (!decode_hex(passphrase, 64u, new_pmk, 32u)) return abi::kErrInval;
        } else {
            crypto::pbkdf2<crypto::Sha1>(new_pmk, 32u, passphrase, passphrase_len, ssid, ssid_len, 4096u);
        }
    }

    ipw_prepare_new_join(d);
    d->target_ssid_len = static_cast<uint8_t>(ssid_len);
    __builtin_memcpy(d->target_ssid, ssid, ssid_len);
    d->has_target = true;
    d->wep_key_len = 0u;

    if (is_wpa) {
        d->target_auth = TargetAuth::kWpa;
        __builtin_memcpy(d->pmk, new_pmk, 32u);
        d->have_pmk = true;
    } else {
        d->target_auth = TargetAuth::kOpen;
        d->have_pmk = false;
    }

    const uint32_t now_ms = ipw_now_ms(ring);
    d->last_now_ms = now_ms;
    const IpwBssEntry* b = ipw_find_best_bss(d, d->target_ssid, d->target_ssid_len);
    if (b) {
        ipw_begin_connect_to_bss(d, b, now_ms);
        return abi::kErrOk;
    }

    d->pending_connect = true;
    return ipw_start_scan_common(d, now_ms, true);
}

int32_t ipw_wifi_join_wep(NicDev* self, abi::IoRing& ring, const uint8_t* ssid, size_t ssid_len,
                          const uint8_t* key, size_t key_len) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    if (!d->radio_on || ipw_rf_kill_active(d)) return abi::kErrIo;
    if (!ssid || ssid_len == 0u || ssid_len > 32u) return abi::kErrInval;
    if (!key || (key_len != 5u && key_len != 13u)) return abi::kErrInval;

    ipw_prepare_new_join(d);
    d->target_auth = TargetAuth::kWep;
    d->target_ssid_len = static_cast<uint8_t>(ssid_len);
    __builtin_memcpy(d->target_ssid, ssid, ssid_len);
    __builtin_memcpy(d->wep_key, key, key_len);
    d->wep_key_len = static_cast<uint8_t>(key_len);
    d->have_pmk = false;
    d->has_target = true;

    const uint32_t now_ms = ipw_now_ms(ring);
    d->last_now_ms = now_ms;
    const IpwBssEntry* b = ipw_find_best_bss(d, d->target_ssid, d->target_ssid_len);
    if (b) {
        ipw_begin_connect_to_bss(d, b, now_ms);
        return abi::kErrOk;
    }

    d->pending_connect = true;
    return ipw_start_scan_common(d, now_ms, true);
}

int32_t ipw_wifi_leave(NicDev* self, abi::IoRing& ring) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    d->has_target = false;
    d->pending_connect = false;
    d->target_auth = TargetAuth::kNone;
    d->target_ssid_len = 0u;
    d->have_pmk = false;
    d->wep_key_len = 0u;

    if (d->is_2100) ipw2100_disassociate(d);
    else ipw2200_disassociate(d);

    ipw_reset_crypto_state(d);
    __builtin_memset(d->bssid, 0, 6u);
    d->active_sec = WifiSec::kOpen;
    d->pairwise_cipher = WifiCipher::kNone;
    d->group_cipher = WifiCipher::kNone;
    d->tx_rate_mbps = 0u;
    d->state = WifiState::kIdle;
    d->last_error = nullptr;
    return abi::kErrOk;
}

int32_t ipw_wifi_set_radio(NicDev* self, abi::IoRing& ring, bool on) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    if (!d->fw_running) return abi::kErrIo;
    d->radio_on = on;

    if (!on) {
        (void)ipw_wifi_leave(self, ring);
        if (d->is_2100) {
            return ipw2100_disable_adapter(d) ? abi::kErrOk : abi::kErrIo;
        }
        if (d->scanning) {
            (void)ipw2200_send_cmd(d, kIpw2200CmdScanAbort, nullptr, 0u, 150u);
            d->scanning = false;
        }
        const uint32_t phy_off = abi::cpu_to_le32(1u);
        d->adapter_enabled = false;
        return ipw2200_send_cmd(d, kIpw2200CmdCardDisable, &phy_off, sizeof(phy_off), 200u)
                   ? abi::kErrOk : abi::kErrIo;
    }

    if (ipw_rf_kill_active(d)) return abi::kErrIo;
    if (d->is_2100) {
        return ipw2100_enable_adapter(d) ? abi::kErrOk : abi::kErrIo;
    }
    if (!d->adapter_enabled) {
        if (!ipw2200_send_cmd(d, kIpw2200CmdHostComplete, nullptr, 0u, 250u)) return abi::kErrIo;
        d->adapter_enabled = true;
    }
    return abi::kErrOk;
}

int32_t ipw_wifi_set_freq(NicDev* self, abi::IoRing& ring, uint16_t freq_mhz) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    const uint8_t ch = freq_to_channel(freq_mhz);
    if (ch == 0u) return abi::kErrInval;
    if (freq_mhz >= 5000u && !d->chip->has_5ghz) return abi::kErrInval;
    d->cur_freq_mhz = freq_mhz;
    d->cur_channel = ch;
    return abi::kErrOk;
}

int32_t ipw_wifi_set_auto_reconnect(NicDev* self, bool on) {
    ipw_self(self)->auto_reconnect = on;
    return abi::kErrOk;
}

void ipw_format_diag(const Ipw2x00Dev* d, char* buf, size_t max_len) {
    if (!d || !d->mmio || max_len < 32u) return;
    size_t n = 0u;
    auto app_s = [&](const char* s) {
        while (*s && n + 1u < max_len) buf[n++] = *s++;
    };
    auto app_u = [&](uint32_t v) {
        char tmp[12];
        size_t k = 0u;
        do { tmp[k++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
        while (k && n + 1u < max_len) buf[n++] = tmp[--k];
    };
    auto app_x = [&](uint32_t v, int digs) {
        static constexpr char kHex[] = "0123456789abcdef";
        for (int i = digs - 1; i >= 0 && n + 1u < max_len; --i) {
            buf[n++] = kHex[(v >> (i * 4)) & 0xFu];
        }
    };

    app_s(d->is_2100 ? "ipw2100-fullmac" : "ipw2200-fullmac");
    app_s(" ch="); app_u(d->cur_channel);
    app_s(" rfk="); app_u(d->rf_killed ? 1u : 0u);
    app_s(" bss="); app_u(static_cast<uint32_t>(d->bss_count));
    app_s(" inta="); app_x(r32(d->mmio, kIpwInta), 8);
    app_s(" rx="); app_u(d->rx_ok); app_s("/"); app_u(d->rx_drop);
    app_s(" tx="); app_u(d->tx_ok); app_s("/"); app_u(d->tx_drop);
    app_s(" cmd="); app_u(d->cmd_ok); app_s("/"); app_u(d->cmd_err);
    app_s(" irq="); app_u(d->irq_count);
    if (!d->is_2100) {
        app_s(" fwerr="); app_u(d->fw_errors);
        app_s(" cq="); app_u(r32(d->mmio, kIpw2200TxCmdReadIdx));
        app_s("/"); app_u(r32(d->mmio, kIpw2200TxCmdWriteIdx));
        app_s(" rq="); app_u(r32(d->mmio, kIpw2200RxReadIdx));
        app_s("/"); app_u(r32(d->mmio, kIpw2200RxWriteIdx));
        app_s(" reset="); app_x(r32(d->mmio, kIpwResetReg), 8);
        app_s(" gp="); app_x(r32(d->mmio, kIpwGpCntrl), 8);
        app_s(" mask="); app_x(r32(d->mmio, kIpwIntaMask), 8);
        app_s(" geo=");
        for (unsigned i = 0; i < 3; ++i) {
            const auto c = d->eeprom[kIpw2200Country + i];
            if (n + 1u < max_len) buf[n++] = c >= 'A' && c <= 'Z' ? c : '?';
        }
    }
    buf[n] = '\0';
}

bool ipw_wifi_status(NicDev* self, WifiStatus* out) {
    if (!out) return false;
    Ipw2x00Dev* d = ipw_self(self);
    *out = WifiStatus{};
    out->state = d->state;
    out->error = d->last_error ? d->last_error : "none";
    out->ssid_len = d->target_ssid_len;
    if (d->target_ssid_len > 0u) __builtin_memcpy(out->ssid, d->target_ssid, d->target_ssid_len);
    __builtin_memcpy(out->bssid, d->bssid, 6u);
    out->freq_mhz = d->cur_freq_mhz;
    out->channel = d->cur_channel;
    out->rssi_dbm = d->rssi_dbm;
    out->sec = d->active_sec;
    out->cipher = d->pairwise_cipher;
    out->tx_rate_mbps = (d->state == WifiState::kConnected)
                            ? (d->tx_rate_mbps ? d->tx_rate_mbps : (d->is_2100 ? 11u : 54u))
                            : 0u;
    out->radio_on = d->radio_on && !d->rf_killed;
    out->auto_reconnect = d->auto_reconnect;
    out->tx_frames = d->tx_frames;
    out->rx_frames = d->rx_frames;
    out->tx_mgmt = d->tx_mgmt;
    out->rx_mgmt = d->rx_mgmt;
    out->tx_crypto_err = d->tx_crypto_err;
    out->rx_group_pn = d->rx_group_pn;
    out->rx_unicast_pn = d->rx_unicast_pn;
    out->rx_group_invalid = d->rx_group_invalid;
    out->rx_unicast_invalid = d->rx_unicast_invalid;
    out->rx_group_ok = d->rx_group_ok;
    out->rx_crypto_err = d->rx_crypto_err;
    ipw_format_diag(d, out->hw_diag, sizeof(out->hw_diag));
    return true;
}

uint32_t ipw_wifi_tick(NicDev* self, abi::IoRing& ring, uint32_t now_ms) {
    Ipw2x00Dev* d = ipw_self(self);
    d->ring = &ring;
    d->last_now_ms = now_ms;

    ipw_nic_tx_poll(self);
    ipw_poll_rx(d, now_ms);

    if (d->is_2100 && d->fw_associated && is_zero_mac(d->bssid)) {
        ipw2100_query_assoc_ordinals(d);
    }

    // Scan timeout handling (~4s)
    if (d->state == WifiState::kScanning) {
        if (time_due(now_ms, d->scan_deadline_ms)) {
            if (!d->is_2100 && d->scanning) {
                (void)ipw2200_send_cmd(d, kIpw2200CmdScanAbort, nullptr, 0u, 150u);
            }
            ipw_finish_scan(d, now_ms);
        } else {
            return 50u;
        }
    }

    // Auth / Assoc / EAPOL handshake timeout handling
    if (d->state == WifiState::kAuth || d->state == WifiState::kAssoc || d->state == WifiState::kHandshake) {
        if (time_due(now_ms, d->state_deadline_ms)) {
            if ((d->state == WifiState::kAuth || d->state == WifiState::kAssoc) &&
                d->active_sec == WifiSec::kWep && !d->wep_shared_key) {
                d->wep_shared_key = true;
                const IpwBssEntry* b = ipw_find_best_bss(d, d->target_ssid, d->target_ssid_len);
                if (b || d->is_2100) {
                    ipw_begin_connect_to_bss(d, b, now_ms);
                    return 50u;
                }
            }
            if (d->is_2100) ipw2100_disassociate(d);
            else ipw2200_disassociate(d);
            ipw_reset_crypto_state(d);
            d->last_error = "timeout";
            d->state = WifiState::kError;
            d->reconnect_after_ms = now_ms + kIpwReconnectMs;
        } else {
            return 50u;
        }
    }

    // Optional auto-reconnect on disconnect/timeout (never loop on bad PSK)
    if (d->auto_reconnect && d->radio_on && d->has_target && d->state == WifiState::kError) {
        const bool bad_psk = d->last_error &&
                             d->last_error[0] == 'b' && d->last_error[1] == 'a' &&
                             d->last_error[2] == 'd' && d->last_error[3] == '_' &&
                             d->last_error[4] == 'p' && d->last_error[5] == 's' &&
                             d->last_error[6] == 'k' && d->last_error[7] == '\0';
        if (!bad_psk && !ipw_rf_kill_active(d)) {
            if (time_due(now_ms, d->reconnect_after_ms)) {
                d->pending_connect = true;
                if (ipw_start_scan_common(d, now_ms, true) == abi::kErrOk) {
                    return 50u;
                }
                d->reconnect_after_ms = now_ms + kIpwReconnectMs;
            }
            return 250u;
        }
    }

    return 0u;
}

constexpr WifiOps kIpwWifiOps = {
    ipw_wifi_scan,
    ipw_wifi_bss,
    ipw_wifi_join,
    ipw_wifi_join_wep,
    ipw_wifi_leave,
    ipw_wifi_set_radio,
    ipw_wifi_set_freq,
    ipw_wifi_set_auto_reconnect,
    ipw_wifi_status,
    ipw_wifi_tick,
};

} // namespace

// =========================================================================
// Public Entry Point (Direct FullMAC NicDev + WifiOps)
// =========================================================================
NicDev* probe_ipw2x00(abi::IoRing& ring, const abi::PciDevInfo& pinfo, const ChipInfo& chip) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio) return nullptr;

    usr::init_heap(&ring);

    // Load exact Linux firmware image via shared loader
    FwImage fw{};
    if (!load_iwl_firmware(ring, chip, fw)) {
        if (fw.raw.empty() && chip.fw_prefix) {
            (void)load_fw_file(ring, chip.fw_prefix, fw.raw);
        }
    }
    if (fw.raw.empty()) {
        usr::KlogLine(ring).s(chip.name ? chip.name : "ipw2x00")
                           .s(": missing firmware '")
                           .s(chip.fw_prefix ? chip.fw_prefix : "?")
                           .s("'");
        return nullptr;
    }

    NicProbe<Ipw2x00Dev> probe(ring);
    Ipw2x00Dev* d = probe.dev;
    if (!d) return nullptr;

    d->ring = &ring;
    d->chip = &chip;
    d->mmio = mmio;
    d->bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    d->irq = pinfo.irq;
    d->is_2100 = (chip.family == Family::kIpw2100);

    // Disable the IPW2200 PCI retry timeout before starting DMA. Otherwise
    // a host entering an idle state can stall the command and receive rings.
    if (!d->is_2100) {
        uint32_t cfg = 0;
        if (usr::pci_cfg_read32(ring, d->bdf, 0x40, &cfg) && (cfg & 0xff00u))
            usr::pci_cfg_write_masked(ring, d->bdf, 0x40, 0u, 0xff00u);
    }
    usr::pci_dma_on(ring, d->bdf);

    const auto* raw_bytes = reinterpret_cast<const uint8_t*>(fw.raw.data());
    const bool ok = d->is_2100 ? ipw2100_boot(d, ring, raw_bytes, fw.raw.size())
                               : ipw2200_boot(d, ring, raw_bytes, fw.raw.size());
    fw.reset();

    if (!ok) {
        if (d->is_2100) ipw2100_stop_hw(d);
        else ipw2200_stop_hw(d);
        return nullptr; // NicProbe destructor calls nic_free(&d->base) cleanly
    }

    d->base.name = d->is_2100 ? "ipw2100" : "ipw2200";
    __builtin_memcpy(d->base.mac, d->mac, 6u);
    d->base.mtu = 1500u;
    d->base.wifi = &kIpwWifiOps;
    d->base.rx_ring_size = kIpwEthRxSlots;
    d->base.tx_frame = ipw_nic_tx_frame;
    if (!d->is_2100) {
        // Avoid contending for airtime with every other full-size TCP segment.
        // TCP still handles startup, gap recovery and the ACK deadline.
        d->base.bulk_ack_ms = 4u;
        d->base.defer_bulk_ack = [](const NicDev*) { return true; };
    }
    d->base.rx_has_pending = ipw_nic_rx_has_pending;
    d->base.rx_pop = ipw_nic_rx_pop;
    d->base.rx_repost = ipw_nic_rx_repost;
    d->base.ack_irq = ipw_nic_ack_irq;
    d->base.tx_poll = ipw_nic_tx_poll;
    d->base.link_up = ipw_nic_link_up;
    d->base.stop = ipw_nic_stop;

    if (pinfo.irq) (void)nic_claim_irq(&d->base, ring, pinfo.irq);

    usr::KlogLine(ring).s(d->base.name).s(": ").s(chip.name ? chip.name : "Intel PRO/Wireless")
                       .s(" (FullMAC) mac=").x(d->mac[0], 2).s(":").x(d->mac[1], 2).s(":").x(d->mac[2], 2)
                       .s(":").x(d->mac[3], 2).s(":").x(d->mac[4], 2).s(":").x(d->mac[5], 2)
                       .s(" 5g=").u(chip.has_5ghz ? 1u : 0u)
                       .s(" rfk=").u(d->rf_killed ? 1u : 0u)
                       .s(" fw=0x").x(d->is_2100 ? static_cast<uint32_t>(d->ipw2100_fw_ver) : d->ipw2200_fw_ver, 8)
                       .s(" irq=").u(pinfo.irq);
    return probe.done();
}

} // namespace net::iwl
