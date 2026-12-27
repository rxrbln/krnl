// Shared Intel Wi-Fi device, firmware and PCIe transport definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// Supports all 5 Intel Wi-Fi families: ipw2100/2200, iwlegacy (3945/4965),
// iwlwifi DVM (1000-6000), iwlwifi MVM (7000-9000 & AX200/AX210), and iwlwifi MLD (BE200).

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "abi/pci.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "common/read_all.h"
#include "common/ring_client.h"
#include "common/vec.h"
#include "drivers/nic.h"
#include "wifi/wifi.h"

namespace net::iwl {

// =========================================================================
// Intel Wi-Fi Families & Transport Generations
// =========================================================================
enum class Family : uint8_t {
    kIpw2100 = 0, // PRO/Wireless 2100 (802.11b, Mini-PCI)
    kIpw2200 = 1, // PRO/Wireless 2200BG / 2915ABG (802.11a/b/g, Mini-PCI)
    kIwl3945 = 2, // PRO/Wireless 3945ABG (iwlegacy, Gen 1 FH)
    kIwl4965 = 3, // Wireless WiFi Link 4965AGN (iwlegacy, Gen 1 FH)
    kDvm     = 4, // iwlwifi DVM: 5100/5300/1000/2000/6000 series (Gen 1 FH)
    kMvm     = 5, // iwlwifi MVM: 7000/8000/9000 (Gen 1 FH) & AX200/AX210 (Gen 2/3)
    kMld     = 6, // iwlwifi MLD: BE200/BE201/BE202 Wi-Fi 7 (Gen 4)
};

enum class TransGen : uint8_t {
    kIpw  = 0, // IPW2100/2200 legacy CSR + indirect SRAM
    kGen1 = 1, // Legacy FH DMA + TFD + 1-ring RX (3945, 4965, 1000-9000)
    kGen2 = 2, // Context Info v1 + TFH 64-bit TX + split RX (AX200 / 22000)
    kGen3 = 3, // Context Info v2 + PRPH scratch + PNVM (AX210 / AX211 / AX411)
    kGen4 = 4, // Context Info v2 + Bz/Sc doorbell + MLD (BE200 / BE201 / BE202)
};

struct ChipInfo {
    uint16_t    device_id;
    const char* name;
    Family      family;
    TransGen    trans;
    const char* fw_prefix;   // e.g. "iwlwifi-7260-" or "ipw2200-bss.fw"
    uint8_t     api_min;     // 0 => fw_prefix is exact filename (ipw2x00)
    uint8_t     api_max;
    const char* pnvm_prefix; // optional ".pnvm" file for Gen 3/4 (AX210/BE200)
    uint8_t     has_5ghz : 1;
    uint8_t     has_6ghz : 1;
    uint8_t     is_cnvi  : 1;
    uint8_t     use_tfh  : 1;
    uint8_t     mvm_aggregation : 1;
    uint8_t     pad      : 3;

    bool uses_split_init() const { return is_8265() || (is_7260() && mvm_aggregation); }
    bool is_8265() const { return device_id == 0x24FDu; }
    bool is_6300() const { return device_id == 0x4238u || device_id == 0x422Bu; }
    bool is_7260() const { return device_id == 0x08B1u || device_id == 0x08B2u; }
    bool is_ax200() const { return device_id == 0x2723u; }
};

// Chip lookup & CNVi/RF-ID firmware resolution (implemented in chips.cc)
const ChipInfo* find_chip(uint16_t vendor_id, uint16_t device_id);
bool            claims_pci(uint16_t vendor_id, uint16_t device_id);
bool            resolve_fw_prefix(const ChipInfo& chip, uint32_t hw_rev, uint32_t hw_rf_id,
                                  char* fw_prefix_out, size_t fw_max,
                                  char* pnvm_prefix_out, size_t pnvm_max);

// Shared frequency tables (implemented in chips.cc)
extern const uint16_t kFreqs2Ghz[13];
extern const uint16_t kFreqsDual[37];
extern const uint16_t kFreqsTri[61];
uint8_t  freq_to_channel(uint16_t freq_mhz);
uint16_t channel_to_freq(uint8_t ch, uint8_t band); // band: 0=2.4G, 1=5G, 2=6G

// =========================================================================
// Shared MMIO & Delay Helpers
// =========================================================================
inline uint8_t r8(uintptr_t b, uintptr_t o) {
    return *reinterpret_cast<const volatile uint8_t*>(b + o);
}
inline void w8(uintptr_t b, uintptr_t o, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(b + o) = v;
}
inline uint16_t r16(uintptr_t b, uintptr_t o) {
    return abi::le16_to_cpu(*reinterpret_cast<const volatile uint16_t*>(b + o));
}
inline void w16(uintptr_t b, uintptr_t o, uint16_t v) {
    *reinterpret_cast<volatile uint16_t*>(b + o) = abi::cpu_to_le16(v);
}
inline uint32_t r32(uintptr_t b, uintptr_t o) {
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(b + o));
}
inline void w32(uintptr_t b, uintptr_t o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(b + o) = abi::cpu_to_le32(v);
}
inline void set_bits(uintptr_t b, uintptr_t o, uint32_t mask) {
    w32(b, o, r32(b, o) | mask);
}
inline void clear_bits(uintptr_t b, uintptr_t o, uint32_t mask) {
    w32(b, o, r32(b, o) & ~mask);
}
inline void delay_us(uint32_t us) {
    for (uint32_t i = 0; i < us * 80u; ++i) {
#if defined(__i386__) || defined(__x86_64__)
        asm volatile("pause" ::: "memory");
#else
        asm volatile("" ::: "memory");
#endif
    }
}
inline bool poll_bit(uintptr_t b, uintptr_t o, uint32_t mask, uint32_t val, uint32_t timeout_us) {
    for (uint32_t i = 0; i < timeout_us; i += 10u) {
        if ((r32(b, o) & mask) == val) return true;
        delay_us(10u);
    }
    return (r32(b, o) & mask) == val;
}

// =========================================================================
// Shared IWL CSR / PRPH / FH / Context-Info Registers (Linux iwl-csr.h / iwl-prph.h / iwl-fh.h)
// =========================================================================
constexpr uint32_t kCsrHwIfConfig         = 0x000u;
constexpr uint32_t kCsrIntCoalescing      = 0x004u;
constexpr uint32_t kCsrInt                = 0x008u;
constexpr uint32_t kCsrIntMask            = 0x00Cu;
constexpr uint32_t kCsrFhIntStatus        = 0x010u;
constexpr uint32_t kCsrGpioIn             = 0x018u;
constexpr uint32_t kCsrReset              = 0x020u;
constexpr uint32_t kCsrGpCntrl            = 0x024u;
constexpr uint32_t kCsrHwRev              = 0x028u;
constexpr uint32_t kCsrEepromReg          = 0x02Cu;
constexpr uint32_t kCsrFuncScratch        = 0x02Cu; // Gen 2+
constexpr uint32_t kCsrEepromGp           = 0x030u;
constexpr uint32_t kCsrOtpGpReg           = 0x034u;
constexpr uint32_t kCsrGioReg             = 0x03Cu;
constexpr uint32_t kCsrGpUcodeReg         = 0x048u;
constexpr uint32_t kCsrGpDriverReg        = 0x050u;
constexpr uint32_t kCsrUcodeDrvGp1        = 0x054u;
constexpr uint32_t kCsrUcodeDrvGp1Set     = 0x058u;
constexpr uint32_t kCsrUcodeDrvGp1Clr     = 0x05Cu;
constexpr uint32_t kCsrMboxSetReg         = 0x088u;
constexpr uint32_t kCsrLedReg             = 0x094u;
constexpr uint32_t kCsrHwRfId             = 0x09Cu;
constexpr uint32_t kCsrDramIntTblReg      = 0x0A0u;
constexpr uint32_t kCsrMacShadowRegCtrl   = 0x0A8u;
constexpr uint32_t kCsrMacShadowRegCtl2   = 0x0ACu;
constexpr uint32_t kCsrGioChickenBits     = 0x100u;
constexpr uint32_t kCsrIpcState           = 0x110u;
constexpr uint32_t kCsrDoorbellVector     = 0x130u;
constexpr uint32_t kCsrAnaPllCfg          = 0x20Cu;
constexpr uint32_t kCsrHwRevWaReg         = 0x22Cu;
constexpr uint32_t kCsrDbgLinkPwrMgmt     = 0x250u;

// CSR_INT bits
constexpr uint32_t kCsrIntBitAlive        = 1u << 0;
constexpr uint32_t kCsrIntBitWakeup       = 1u << 1;
constexpr uint32_t kCsrIntBitResetDone    = 1u << 2;
constexpr uint32_t kCsrIntBitSwRx         = 1u << 3;
constexpr uint32_t kCsrIntBitCtKill       = 1u << 6;
constexpr uint32_t kCsrIntBitRfKill       = 1u << 7;
constexpr uint32_t kCsrIntBitSwErr        = 1u << 25;
constexpr uint32_t kCsrIntBitScd          = 1u << 26;
constexpr uint32_t kCsrIntBitFhTx         = 1u << 27;
constexpr uint32_t kCsrIntBitRxPeriodic   = 1u << 28;
constexpr uint32_t kCsrIntBitHwErr        = 1u << 29;
constexpr uint32_t kCsrIntBitFhRx         = 1u << 31;
constexpr uint32_t kCsrIntIniMask         = kCsrIntBitFhRx | kCsrIntBitHwErr | kCsrIntBitFhTx |
                                            kCsrIntBitSwErr | kCsrIntBitRfKill | kCsrIntBitSwRx |
                                            kCsrIntBitWakeup | kCsrIntBitResetDone | kCsrIntBitAlive;

// CSR_RESET bits
constexpr uint32_t kCsrResetNevo          = 0x00000001u;
constexpr uint32_t kCsrResetForceNmi      = 0x00000002u;
constexpr uint32_t kCsrResetSwReset       = 0x00000080u;
constexpr uint32_t kCsrResetMasterDis     = 0x00000100u;
constexpr uint32_t kCsrResetStopMaster    = 0x00000200u;
constexpr uint32_t kCsrResetLinkPwrDis    = 0x80000000u;

// CSR_GP_CNTRL bits
constexpr uint32_t kCsrGpMacClockReady    = 0x00000001u;
constexpr uint32_t kCsrGpInitDone         = 0x00000004u;
constexpr uint32_t kCsrGpMacAccessReq     = 0x00000008u;
constexpr uint32_t kCsrGpGoingToSleep     = 0x00000010u;
constexpr uint32_t kCsrGpHwRfKillSw       = 0x08000000u; // 1 = radio enabled, 0 = RF-killed
constexpr uint32_t kCsrGpMacAccessMask    = 0x00000011u; // going_to_sleep=0 && mac_clock_ready=1
constexpr uint32_t kCsrGpMacAccessVal     = 0x00000001u;

// Direct / Peripheral / Target memory indirect access (shared across 3945..BE200)
constexpr uint32_t kHbusBase              = 0x400u;
constexpr uint32_t kHbusTargMemRaddr      = kHbusBase + 0x00Cu;
constexpr uint32_t kHbusTargMemWaddr      = kHbusBase + 0x010u;
constexpr uint32_t kHbusTargMemWdat       = kHbusBase + 0x018u;
constexpr uint32_t kHbusTargMemRdat       = kHbusBase + 0x01Cu;
constexpr uint32_t kHbusTargPrphWaddr     = kHbusBase + 0x044u;
constexpr uint32_t kHbusTargPrphRaddr     = kHbusBase + 0x048u;
constexpr uint32_t kHbusTargPrphWdat      = kHbusBase + 0x04Cu;
constexpr uint32_t kHbusTargPrphRdat      = kHbusBase + 0x050u;
constexpr uint32_t kHbusTargWptr          = kHbusBase + 0x060u;

// Key PRPH registers
constexpr uint32_t kPrphApmgClkEn         = 0x003004u;
constexpr uint32_t kPrphApmgClkDis        = 0x003008u;
constexpr uint32_t kPrphApmgPsCtrl        = 0x00300Cu;
constexpr uint32_t kPrphApmgPcidevStt     = 0x003010u;
constexpr uint32_t kPrphLmpReset          = 0x003000u;
constexpr uint32_t kPrphUregCtxtInfoAddr  = 0xA05C00u; // Gen 2/3/4 Context Info base
constexpr uint32_t kPrphUregCtxtInfoHi    = 0xA05C04u;
constexpr uint32_t kPrphUregScratchAddr   = 0xA05C40u; // Gen 3/4 PRPH scratch base
constexpr uint32_t kPrphUregScratchHi     = 0xA05C44u;
constexpr uint32_t kPrphUregCtrlAddr      = 0xA05C48u; // Gen 3/4 PRPH scratch ctrl
constexpr uint32_t kPrphUregCtrlHi        = 0xA05C4Cu;
constexpr uint32_t kPrphUregDoorbell      = 0xA05C18u; // Gen 2/3/4 init trigger
constexpr uint32_t kPrphUregMacAddrLo     = 0xA05C58u;
constexpr uint32_t kPrphUregMacAddrHi     = 0xA05C5Cu;

// Gen 1 Flow Handler (FH) DMA registers
constexpr uint32_t kFhMemLowerBound       = 0x1000u;
constexpr uint32_t kFhMemRssrSharedCtrl   = 0x1C40u;
constexpr uint32_t kFhMemRssrRxStatusWptr = 0x1C44u;
constexpr uint32_t kFhMemRssrRxEnableErr  = 0x1C48u;
constexpr uint32_t kFhRscsrChnl0SttsWptr  = 0x1BC0u;
constexpr uint32_t kFhRscsrChnl0RbcbBase  = 0x1BC4u;
constexpr uint32_t kFhRscsrChnl0Wptr      = 0x1BC8u;
constexpr uint32_t kFhMemRcsrChnl0Cfg     = 0x1C00u;
constexpr uint32_t kFhMemCbBCBase         = 0x19D0u;
constexpr uint32_t kFhTcsrChnlTxCfgBase   = 0x1D00u;
constexpr uint32_t kFhTcsrChnlTxBufSts    = 0x1D08u;
constexpr uint32_t kFhTcsrTxStatus        = 0x1D10u;
constexpr uint32_t kFhSramAddrBase        = 0x1F04u;
constexpr uint32_t kFhDramAddrBase        = 0x1F08u;
constexpr uint32_t kFhDramSizeBase        = 0x1F0Cu;

// Gen 2/3/4 RX/TX ring CSRs
constexpr uint32_t kFhRscsrChnl0RbcbBaseGen2 = 0x1BC4u;
constexpr uint32_t kFhRscsrChnl0FreeWptrGen2 = 0x1BC8u;
constexpr uint32_t kFhRscsrChnl0UsedWptrGen2 = 0x1BCCu;
constexpr uint32_t kRfhbFreeBaseLo           = 0x1F80u;
constexpr uint32_t kRfhbFreeBaseHi           = 0x1F84u;
constexpr uint32_t kRfhbUsedBaseLo           = 0x1F88u;
constexpr uint32_t kRfhbUsedBaseHi           = 0x1F8Cu;
constexpr uint32_t kRfhbSttsBaseLo           = 0x1F90u;
constexpr uint32_t kRfhbSttsBaseHi           = 0x1F94u;

// =========================================================================
// Unified Linux Firmware Parser (TLV .ucode + legacy v1/v2 .ucode + PNVM)
// =========================================================================
constexpr uint32_t kIwlTlvMagic   = 0x0A4C5749u; // "IWL\n"
constexpr size_t   kMaxFwSections = 32;

struct FwSection {
    const uint8_t* data = nullptr;
    uint32_t       len = 0;
    uint32_t       offset = 0; // target SRAM/LMAC/UMAC load address
    bool           is_umac = false;
};

enum class FwImgKind : uint8_t {
    kRegular = 0, // Runtime uCode (RT)
    kInit    = 1, // Calibration/Init uCode (INIT)
};

struct FwPaging {
    FwSection css{}, pages{};
    // Gen2 self-load uses one address per paging TLV, including the CSS.
    usr::Vec<FwSection> sections;
    uint32_t flow = 0, event = 0;
};

struct FwImage {
    FwPaging init_paging{}, rt_paging{};
    uint32_t paging_size = 0;
    usr::Vec<char> raw;       // owned file bytes
    usr::Vec<char> pnvm_raw;  // optional PNVM file bytes (Gen 3/4)
    char           filename[96]{};
    char           human_ver[64]{};
    uint32_t       ucode_ver = 0;
    uint32_t       api_ver = 0;
    uint32_t       phy_cfg = 0;
    uint32_t       flags = 0;
    uint32_t       num_cpus = 1;
    bool           is_tlv = false;
    bool           has_init = false;
    bool           is_gen2_fw = false;
    bool           uses_wide_cmd = false;
    uint8_t        phy_context_ver = 0;
    uint8_t        scd_queue_ver = 0;
    bool           dynamic_quota = false;

    FwSection      rt_secs[kMaxFwSections]{};
    size_t         rt_sec_count = 0;
    FwSection      init_secs[kMaxFwSections]{};
    size_t         init_sec_count = 0;
    FwSection      iml_sec{};   // Image loader (Gen 3/4)
    FwSection      boot_sec{};  // Legacy boot section (4965/5000)

    void reset() {
        init_paging = {};
        rt_paging = {};
        paging_size = 0;
        phy_context_ver = scd_queue_ver = 0;
        dynamic_quota = false;
        raw.clear();
        pnvm_raw.clear();
        filename[0] = '\0';
        human_ver[0] = '\0';
        ucode_ver = api_ver = phy_cfg = flags = 0;
        num_cpus = 1;
        is_tlv = has_init = is_gen2_fw = uses_wide_cmd = false;
        rt_sec_count = init_sec_count = 0;
        iml_sec = {};
        boot_sec = {};
    }
};

// Firmware loader & parser (implemented in fw.cc)
bool load_fw_file(abi::IoRing& ring, const char* filename, usr::Vec<char>& out);
bool load_iwl_firmware(abi::IoRing& ring, const ChipInfo& chip, FwImage& out,
                       uint32_t hw_rev = 0u, uint32_t hw_rf_id = 0u);
bool parse_iwl_firmware(FwImage& img);

// =========================================================================
// Unified Host Command & RX Packet Framing (IWL Gen 1..4)
// =========================================================================
constexpr uint32_t kCmdQueueGen1    = 4u;  // Command queue on 3945..9000
constexpr uint32_t kCmdQueueGen2    = 0u;  // Command queue on AX200/AX210/BE200
constexpr uint32_t kDataQueueGen1   = 0u;  // Best-effort data TX queue (Gen 1)
constexpr uint32_t kDataQueueGen2   = 1u;  // Best-effort data TX queue (Gen 2+)
constexpr uint32_t kRxRingCount     = 64u;
constexpr uint32_t kTxRingCount     = 64u;
constexpr uint32_t kRxBufSize       = 4096u;
constexpr uint32_t kTxBufSize       = 2048u;
constexpr uint32_t k8265BufferSize     = 4096u; // PHY DB records exceed 2 KiB, TFD length is 12 bits
constexpr uint32_t kCmdMaxPayload   = 1024u;

constexpr uint32_t kRxStatusCrcOk     = 1u << 0;
constexpr uint32_t kRxStatusOverrunOk = 1u << 1;

// Command ID packing: group in bits 8..15, opcode in bits 0..7
constexpr uint16_t make_cmd_id(uint8_t group, uint8_t cmd) {
    return static_cast<uint16_t>((static_cast<uint16_t>(group) << 8) | cmd);
}

constexpr uint8_t kCmdAddStaKey = 0x17;
constexpr uint8_t kTxSecCcmp = 2;

// Require the AP station, a valid CCMP key, successful decryption and a verified MIC.
constexpr bool ccmp_verified(uint32_t status) {
    constexpr uint32_t required = (1u << 2) | (1u << 3) | (1u << 6) | (1u << 11);
    return (status & (required | (7u << 8) | (31u << 24))) == (required | (2u << 8));
}
static_assert(ccmp_verified(0xa5f) && !ccmp_verified(0xa1f) && !ccmp_verified(0x25f));

struct RxPacket {
    uint8_t        group_id = 0;
    uint8_t        cmd_id = 0;
    uint16_t       seq = 0;
    const uint8_t* payload = nullptr;
    uint32_t       payload_len = 0;
    uint32_t       slot = 0;

    // Legacy FH notifications have a four-byte MPDU header, then the frame
    // without FCS, followed by a little-endian receive status word.
    bool gen1_short_control() const {
        constexpr unsigned header = 4, frame = 10;
        if (!payload || payload_len < header + frame + 4 || abi::rd_le16(payload) != frame) return false;
        const auto fc = payload[header];
        constexpr uint32_t good = kRxStatusCrcOk | kRxStatusOverrunOk;
        return (fc == 0xC4 || fc == 0xD4) && (abi::rd_le32(payload + header + frame) & good) == good;
    }
};

// =========================================================================
// Unified IWL PCIe Transport (Gen 1 FH + Gen 2/3/4 Context-Info/TFH)
// Implemented in trans_pcie.cc
// =========================================================================
struct IwlTrans {
    abi::IoRing*    ring = nullptr;
    NicDev*         nic = nullptr; // used for nic_dma_alloc
    const ChipInfo* chip = nullptr;
    uintptr_t       mmio = 0;
    uint32_t        bdf = 0;
    uint32_t        irq = 0;
    uint32_t        hw_rev = 0;
    uint32_t        hw_rf_id = 0;
    uint8_t         mac[6]{};
    uint8_t         crystal_caps[2]{};
    bool            crystal_valid = false;
    uint32_t        ht40_pairs = 0; // EEPROM bands 6 and 7, in lower-channel order
    bool            rf_killed = false;
    bool            fw_alive = false;
    bool            watch_fw = false; // Stop queue submissions after a fatal firmware interrupt.
    bool            wide_cmd = false;

    // DMA rings (allocated via nic_dma_alloc)
    uint8_t*        rx_bd_va = nullptr;
    uint64_t        rx_bd_pa = 0;
    uint8_t*        rx_used_va = nullptr; // Gen 2+ used BD ring
    uint64_t        rx_used_pa = 0;
    uint8_t*        rx_stts_va = nullptr;
    uint64_t        rx_stts_pa = 0;
    uint8_t*        rx_bufs_va = nullptr;
    uint64_t        rx_bufs_pa = 0;
    uint32_t        rx_count = kRxRingCount;
    uint32_t        rx_read = 0;
    uint32_t        rx_write = 0;

    // Three TX queues: [0] = command queue, [1] = bcast/mgmt TX queue, [2] = 8265 aggregate or Gen 2+ AP data queue
    struct TxQueue {
        uint8_t* tfd_va = nullptr;
        uint64_t tfd_pa = 0;
        uint8_t* bufs_va = nullptr;
        uint64_t bufs_pa = 0;
        uint32_t hw_qid = 0;
        uint32_t stride = kTxBufSize;
        uint32_t write_ptr = 0;
        uint32_t read_ptr = 0;
        uint16_t seq = 0;

        void clear_tx_key(unsigned index) {
            if (!bufs_va) return;
            auto* buf = bufs_va + (index % kTxRingCount) * stride;
            if (buf[4 + 17] == kTxSecCcmp) {
                volatile uint8_t* key = buf + 4 + 20;
                for (unsigned i = 0; i < 16u; ++i) key[i] = 0;
            }
        }
        void clear_all_tx_keys() {
            if (!bufs_va) return;
            for (unsigned i = 0; i < kTxRingCount; ++i) clear_tx_key(i);
        }
    };
    TxQueue         txq[3]{};
    uint8_t*        bc_tbl_va = nullptr;
    uint64_t        bc_tbl_pa = 0;
    uint8_t*        bc_tbl2_va = nullptr; // Gen 2+ per-queue byte-count table for txq[2]
    uint64_t        bc_tbl2_pa = 0;
    uint8_t*        ctxt_va = nullptr;   // Gen 2/3/4 Context Info / PRPH scratch
    uint64_t        ctxt_pa = 0;
    uint8_t*        keep_warm_va = nullptr;
    uint64_t        keep_warm_pa = 0;
    uint32_t        rx_offset = 0; // Next packed packet in the current Gen 1 buffer
    uint32_t        rx_packed_slot = 0xFFFFFFFFu;
    uint64_t        rx_in_use[4]{}; // Tracks popped RX slots awaiting repost_rx()
    uint8_t*        fw_dma_va = nullptr; // Contiguous DMA staging for firmware sections
    uint64_t        fw_dma_pa = 0;
    size_t          fw_dma_bytes = 0;

    // Synchronous command reply capture
    bool            waiting_cmd = false;
    uint16_t        wait_seq = 0;
    bool            cmd_replied = false;
    uint8_t         cmd_resp[kCmdMaxPayload]{};
    uint32_t        cmd_resp_len = 0;

    // Stats & diagnostics
    uint32_t        irq_count = 0;
    uint32_t        rx_pkts = 0;
    uint32_t        tx_pkts = 0;
    uint32_t        cmd_ok = 0;
    uint32_t        cmd_err = 0;
    bool            cmd_stalled = false;

    // Async notification callback invoked during poll_rx / send_cmd wait
    void (*on_notif)(void* ctx, const RxPacket& pkt) = nullptr;
    void*           on_notif_ctx = nullptr;

    // Low-level NIC access (trans_pcie.cc)
    bool     grab_nic_access();
    void     release_nic_access();
    uint32_t read_prph(uint32_t addr);
    void     write_prph(uint32_t addr, uint32_t val);
    bool     read_eeprom_mac(uint8_t out_mac[6]);
    bool     apm_init();
    bool     apm_stop();
    bool     alloc_rings();
    void     free_rings();
    bool     start_fw(const FwImage& fw, FwImgKind kind);
    bool     send_cmd(uint16_t cmd_id, const void* data, uint32_t len,
                      uint8_t* resp_out = nullptr, uint32_t* resp_len_out = nullptr,
                      uint32_t timeout_ms = 500u, bool async = false);
    bool     send_tx_frame(const void* tx_hdr, uint32_t hdr_len,
                           const uint8_t* frame80211, uint32_t frame_len,
                           uint32_t txq_idx = 1u);
    bool     configure_dvm_txq(uint16_t ssn, unsigned window, bool force = false);
    void     reclaim_tx(uint32_t txq_idx, uint16_t seq_or_idx);
    bool     rx_has_pending();
    bool     pop_rx(RxPacket& out);
    void     repost_rx(uint32_t slot);
    void     ack_irq();
    void     tx_poll();
    bool     stop();
};

// =========================================================================
// Family Backend Entry Points (implemented in ipw2x00.cc, legacy_dvm.cc, mvm_mld.cc)
// =========================================================================
NicDev* probe_ipw2x00(abi::IoRing& ring, const abi::PciDevInfo& pinfo, const ChipInfo& chip);
NicDev* probe_legacy_dvm(abi::IoRing& ring, const abi::PciDevInfo& pinfo, const ChipInfo& chip);
NicDev* probe_mvm_mld(abi::IoRing& ring, const abi::PciDevInfo& pinfo, const ChipInfo& chip);

} // namespace net::iwl
