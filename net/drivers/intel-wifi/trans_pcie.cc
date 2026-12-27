// Intel Wi-Fi PCIe transport for Gen 1 FH and Gen 2–4 TFH devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// Supports 3945/4965 (iwlegacy), 1000-6000 (DVM), 7000-9000 & AX200/AX210 (MVM), and BE200 (MLD).

#include "drivers/intel-wifi/common.h"

namespace net::iwl {

namespace {

// =========================================================================
// Additional CSR / PRPH / FH Register Definitions (Linux 7.4 iwlwifi)
// =========================================================================

// Context Info v1/v2 CSR registers
constexpr uint32_t kCsrCtxtInfoBootCtrl        = 0x000u;
constexpr uint32_t kCsrAutoFuncBootEna         = 1u << 1;
constexpr uint32_t kCsrCtxtInfoBa              = 0x040u; // Gen 2 Context Info v1 64-bit BA
constexpr uint32_t kCsrLtrLongValAd            = 0x0D4u;
constexpr uint32_t kCsrCtxtInfoAddr            = 0x118u; // Gen 3/4 Context Info v2 64-bit BA
constexpr uint32_t kCsrImlDataAddr             = 0x120u; // Gen 3/4 IML 64-bit BA
constexpr uint32_t kCsrImlSizeAddr             = 0x128u; // Gen 3/4 IML length in bytes
constexpr uint32_t kCsrDbgHpetMemReg           = 0x240u;

// CSR bit definitions
constexpr uint32_t kCsrHwIfHapWake             = 0x00080000u;
constexpr uint32_t kCsrHwIfEepromOwnSem        = 0x00200000u;
constexpr uint32_t kCsrHwIfPciOwnSet           = 0x00400000u;
constexpr uint32_t kCsrMboxOsAlive             = 1u << 5;
constexpr uint32_t kCsrFuncScratchInitVal      = 0x01010101u;
constexpr uint32_t kCsrGioL0sDisabled          = 0x00000002u;
constexpr uint32_t kCsrGioChickenL1aNoL0sRx    = 0x00800000u;
constexpr uint32_t kCsrGioChickenDisL0sTimer   = 0x20000000u;
constexpr uint32_t kCsrDbgHpetMemVal           = 0xFFFF0000u;
constexpr uint32_t kCsr50AnaPllCfgVal          = 0x00880300u;
constexpr uint32_t kCsrUcodeSwRfKill           = 0x00000002u;
constexpr uint32_t kCsrUcodeCmdBlocked         = 0x00000004u;
constexpr uint32_t kCsrEepromReadValid         = 0x00000001u;
constexpr uint32_t kCsrEepromAddrMask          = 0x0000FFFCu;
constexpr uint32_t kCsrEepromGpValidMask       = 0x00000007u;
constexpr uint32_t kCsrOtpDeviceSelect         = 0x00010000u;
constexpr uint32_t kCsrLtrLongVal250Us         = 0x88FA88FAu;
constexpr uint32_t kCsrIntCoalescingDef        = 0x40u;

// Gen 4 (Bz/Sc) CSR_GP_CNTRL bits
constexpr uint32_t kCsrGpMacInit               = 1u << 6;
constexpr uint32_t kCsrGpRomStart              = 1u << 7;
constexpr uint32_t kCsrGpMacStatus             = 1u << 20;
constexpr uint32_t kCsrGpBzMacAccessReq        = 1u << 21;
constexpr uint32_t kCsrGpBusMasterDisStatus    = 1u << 28;
constexpr uint32_t kCsrGpBusMasterDisReq       = 1u << 29;
constexpr uint32_t kCsrGpSwReset               = 1u << 31;

// CSR MAC address base (OTP at +0/+4, STRAP at +8/+0xC)
constexpr uint32_t kCsrMacAddrBaseGen2         = 0x380u;
constexpr uint32_t kCsrMacAddrBaseGen4         = 0x030u;

// HBUS_TARG_WRPTR shifts (Gen 2+ uses shift 16, RX Q0 = 512)
constexpr uint32_t kHbusTargWrptrQShiftGen2    = 16u;
constexpr uint32_t kHbusTargWrptrRxQ0          = 512u << kHbusTargWrptrQShiftGen2;

// PRPH registers
constexpr uint32_t kPrphApmgClkValDma          = 0x00000200u;
constexpr uint32_t kPrphApmgClkValMrbFunc      = 0x00000001u;
constexpr uint32_t kPrphApmgPsCtrlResetReq     = 0x04000000u;
constexpr uint32_t kPrphApmgPsCtrlPwrSrcMsk    = 0x03000000u;
constexpr uint32_t kPrphApmgPcidevL1ActDis     = 0x00000800u;
constexpr uint32_t kPrphApmgRtcIntStt          = 0x00301Cu;
constexpr uint32_t kPrphApmgRtcIntRfkill       = 0x10000000u;
constexpr uint32_t kPrphReleaseCpuReset        = 0x00300Cu;
constexpr uint32_t kPrphReleaseCpuResetBit     = 1u << 24;
constexpr uint32_t kPrphLmpmChick              = 0xA01FF8u;
constexpr uint32_t kPrphLmpmChickExtAddr       = 1u << 0;
constexpr uint32_t kPrphWfpmMacAddr0           = 0xA03080u;
constexpr uint32_t kPrphWfpmMacAddr1           = 0xA03084u;
constexpr uint32_t kPrphUregChick              = 0xA05C00u;
constexpr uint32_t kPrphUregChickMsiEnable     = 1u << 24;
constexpr uint32_t kPrphUregDoorbellIsr6       = 0xA05C04u;
constexpr uint32_t kPrphUregDoorbellPnvm       = 1u << 20;
constexpr uint32_t kPrphUregCpuInitRun         = 0xA05C44u;
constexpr uint32_t kPrphUmacOffsetGen3         = 0x300000u;

// Gen 1 TX Scheduler (SCD) PRPH registers
constexpr uint32_t kPrphScdDramBase            = 0xA02C08u;
constexpr uint32_t kPrphScdTxfact              = 0xA02C10u;
constexpr uint32_t kPrphScdQueueRdptrBase      = 0xA02C68u;
constexpr uint32_t kPrphScdQueueStatusBase     = 0xA02D0Cu;
constexpr uint32_t kPrphScdGpCtrl              = 0xA02DA8u;
constexpr uint32_t kPrphScdChainextEn          = 0xA02E44u;
constexpr uint32_t kPrphScdEnCtrl              = 0xA02E54u;
constexpr uint32_t kPrphScdGpCtrlAutoActive    = 1u << 18;

// RFH registers (Gen 2 / Gen 3)
constexpr uint32_t kRfhQ0FrbdcbWidxTrg         = 0x1C80u;
constexpr uint32_t kPrphRfhRxfDmaCfg           = 0xA09820u;
constexpr uint32_t kPrphRfhGenStatus           = 0xA09808u;
constexpr uint32_t kPrphRfhRxfDmaCfgAx210      = 0xA07880u;
constexpr uint32_t kPrphRfhGenStatusAx210      = 0xA07824u;
constexpr uint32_t kRfhRxfDmaIdle              = 1u << 31;

// Gen 1 Flow Handler (FH) DMA registers
constexpr uint32_t kFhSrvcChnl                 = 9u;
constexpr uint32_t kFhTfdibCtrl0Ch9            = 0x1900u + 8u * kFhSrvcChnl;
constexpr uint32_t kFhTfdibCtrl1Ch9            = 0x1900u + 8u * kFhSrvcChnl + 4u;
constexpr uint32_t kFhSrvcChnlSramAddrCh9      = 0x19C8u;
constexpr uint32_t kFhUcodeLoadStatus          = 0x1AF0u;
constexpr uint32_t kFhTssrTxStatusReg          = 0x1EB0u;
constexpr uint32_t kFhKeepWarm                = 0x197Cu;
constexpr uint32_t k8265Chunk                 = 32768u;
constexpr uint32_t kFhTbMaxLen                 = 0x20000u;
constexpr uint32_t kFwMemExtStart              = 0x40000u;
constexpr uint32_t kFwMemExtEnd                = 0x57FFFu;
constexpr uint32_t kFhRssrChnl0Idle            = 0x01000000u;
constexpr uint32_t kFhRscsrFrameInvalid        = 0x55550000u;
constexpr uint32_t kFhRscsrFrameSizeMask       = 0x00003FFFu;

// Context Info v1 flags (Linux fw/api/ctxt-info.h)
constexpr uint32_t kCtxtV1TfdFormatLong        = 0x0100u;
constexpr uint32_t kCtxtV1RbSize4K             = 0x4u;

// Context Info v2 / PRPH scratch flags (Linux fw/api/ctxt-info-v2.h)
constexpr uint32_t kPrphScratchRbSize4K        = 1u << 16;
constexpr uint32_t kPrphScratchMtrMode         = 1u << 17;
constexpr uint32_t kPrphScratchMtrFormat256B   = 0xC0000u;

// Gen 1 fixed HW TFD ring size vs Gen 2+ programmable TFD ring size
constexpr uint32_t kGen1HwTfdCount             = 256u;
constexpr uint32_t kGen1BcEntriesPerQueue      = 320u; // 256 + 64 dup
constexpr uint32_t kIwlFirstTbSize             = 20u;  // IWL_FIRST_TB_SIZE (4B cmd_hdr + 16B through dram_info/scratch)
constexpr uint32_t kMaxDramEntries             = 64u;
constexpr uint32_t kCtxtAllocSize              = 16384u;
constexpr uint8_t  kAliveCmdId                 = 0x01u;
constexpr uint8_t  kTxCmdOpcode                = 0x1Cu; // TX_CMD / REPLY_TX

// =========================================================================
// Wire-Format DMA Descriptors & Context Info Structures (Little-Endian)
// =========================================================================

struct [[gnu::packed]] Gen1TfdTb {
    uint8_t lo[4];
    uint8_t hi_n_len[2];
};

struct [[gnu::packed]] Gen1Tfd {
    uint8_t   reserved[3];
    uint8_t   num_tbs;
    Gen1TfdTb tbs[20];
    uint8_t   pad[4];
};
static_assert(sizeof(Gen1Tfd) == 128);

struct [[gnu::packed]] TfhTb {
    uint8_t tb_len[2];
    uint8_t addr[8];
};

struct [[gnu::packed]] TfhTfd {
    uint16_t num_tbs;
    TfhTb    tbs[25];
    uint8_t  pad[4];
};
static_assert(sizeof(TfhTfd) == 256);

struct [[gnu::packed]] RxTransferDesc {
    uint16_t rbid;
    uint16_t reserved[3];
    uint64_t addr;
};
static_assert(sizeof(RxTransferDesc) == 16);

struct [[gnu::packed]] RxCompDescAx210 {
    uint32_t reserved1;
    uint16_t rbid;
    uint8_t  flags;
    uint8_t  reserved2[25];
};
static_assert(sizeof(RxCompDescAx210) == 32);

struct [[gnu::packed]] RxCompDescBz {
    uint16_t rbid;
    uint8_t  flags;
    uint8_t  reserved;
};
static_assert(sizeof(RxCompDescBz) == 4);

struct [[gnu::packed]] CtxtInfoDramNonFseq {
    uint64_t umac_img[kMaxDramEntries];
    uint64_t lmac_img[kMaxDramEntries];
    uint64_t virtual_img[kMaxDramEntries];
};

struct [[gnu::packed]] CtxtInfoV1 {
    struct [[gnu::packed]] {
        uint16_t mac_id;
        uint16_t version;
        uint16_t size;
        uint16_t reserved;
    } version;
    struct [[gnu::packed]] {
        uint32_t control_flags;
        uint32_t reserved;
    } control;
    uint64_t reserved0;
    struct [[gnu::packed]] {
        uint64_t free_rbd_addr;
        uint64_t used_rbd_addr;
        uint64_t status_wr_ptr;
    } rbd_cfg;
    struct [[gnu::packed]] {
        uint64_t cmd_queue_addr;
        uint8_t  cmd_queue_size;
        uint8_t  reserved[7];
    } hcmd_cfg;
    uint32_t reserved1[4];
    struct [[gnu::packed]] {
        uint64_t addr;
        uint32_t size;
        uint32_t reserved;
    } dump_cfg, edbg_cfg, pnvm_cfg;
    uint32_t            reserved2[16];
    CtxtInfoDramNonFseq dram;
    uint32_t            reserved3[16];
};
static_assert(sizeof(CtxtInfoV1) == 1792);

struct [[gnu::packed]] PrphScratchCtrlCfg {
    struct [[gnu::packed]] {
        uint16_t mac_id;
        uint16_t version;
        uint16_t size;
        uint16_t reserved;
    } version;
    struct [[gnu::packed]] {
        uint32_t control_flags;
        uint32_t control_flags_ext;
    } control;
    struct [[gnu::packed]] {
        uint64_t pnvm_base_addr;
        uint32_t pnvm_size;
        uint32_t reserved;
    } pnvm_cfg;
    struct [[gnu::packed]] {
        uint64_t hwm_base_addr;
        uint32_t hwm_size;
        uint32_t debug_token_config;
    } hwm_cfg;
    struct [[gnu::packed]] {
        uint64_t free_rbd_addr;
        uint32_t reserved;
    } rbd_cfg;
    struct [[gnu::packed]] {
        uint64_t base_addr;
        uint32_t size;
        uint32_t reserved;
    } reduce_power_cfg;
    struct [[gnu::packed]] {
        uint32_t mbx_addr_0;
        uint32_t mbx_addr_1;
    } step_cfg;
};

struct [[gnu::packed]] PrphScratch {
    PrphScratchCtrlCfg  ctrl_cfg;
    uint32_t            fseq_override;
    uint32_t            step_analog_params;
    uint32_t            reserved[8];
    CtxtInfoDramNonFseq dram_common;
    uint64_t            fseq_img[8];
};

struct [[gnu::packed]] CtxtInfoV2 {
    uint16_t version;
    uint16_t size;
    uint32_t config;
    uint64_t prph_info_base_addr;
    uint64_t cr_head_idx_arr_base_addr;
    uint64_t tr_tail_idx_arr_base_addr;
    uint64_t cr_tail_idx_arr_base_addr;
    uint64_t tr_head_idx_arr_base_addr;
    uint16_t cr_idx_arr_size;
    uint16_t tr_idx_arr_size;
    uint64_t mtr_base_addr;
    uint64_t mcr_base_addr;
    uint16_t mtr_size;
    uint16_t mcr_size;
    uint16_t mtr_doorbell_vec;
    uint16_t mcr_doorbell_vec;
    uint16_t mtr_msi_vec;
    uint16_t mcr_msi_vec;
    uint8_t  mtr_opt_header_size;
    uint8_t  mtr_opt_footer_size;
    uint8_t  mcr_opt_header_size;
    uint8_t  mcr_opt_footer_size;
    uint16_t msg_rings_ctrl_flags;
    uint16_t prph_info_msi_vec;
    uint64_t prph_scratch_base_addr;
    uint32_t prph_scratch_size;
    uint32_t reserved;
};

// =========================================================================
// Inline Helpers
// =========================================================================

inline bool is_hw_error_val(uint32_t v) {
    return v == 0xFFFFFFFFu || (v & 0xFFFFFFF0u) == 0xA5A5A5A0u || v == 0x5A5A5A5Au;
}

inline bool is_gen2_plus(const ChipInfo* chip) {
    return chip && chip->trans >= TransGen::kGen2;
}

inline bool is_gen3_plus(const ChipInfo* chip) {
    return chip && chip->trans >= TransGen::kGen3;
}

inline bool is_gen4(const ChipInfo* chip) {
    return chip && chip->trans >= TransGen::kGen4;
}

inline bool uses_tfh(const ChipInfo* chip) {
    return chip && (chip->use_tfh != 0u || chip->trans >= TransGen::kGen2);
}

inline void w64(uintptr_t base, uintptr_t ofs, uint64_t val) {
    w32(base, ofs, static_cast<uint32_t>(val & 0xFFFFFFFFULL));
    w32(base, ofs + 4u, static_cast<uint32_t>(val >> 32));
}

inline uint32_t log2_u32(uint32_t v) {
    uint32_t r = 0u;
    while (v > 1u) {
        v >>= 1u;
        ++r;
    }
    return r;
}

inline uint32_t align_up(uint32_t v, uint32_t align) {
    return (v + align - 1u) & ~(align - 1u);
}

inline void flip_hw_address(uint32_t a0, uint32_t a1, uint8_t out[6]) {
    out[0] = static_cast<uint8_t>((a0 >> 24) & 0xFFu);
    out[1] = static_cast<uint8_t>((a0 >> 16) & 0xFFu);
    out[2] = static_cast<uint8_t>((a0 >> 8) & 0xFFu);
    out[3] = static_cast<uint8_t>(a0 & 0xFFu);
    out[4] = static_cast<uint8_t>((a1 >> 8) & 0xFFu);
    out[5] = static_cast<uint8_t>(a1 & 0xFFu);
}

inline void extract_mac_le(uint32_t a0, uint32_t a1, uint8_t out[6]) {
    out[0] = static_cast<uint8_t>(a0 & 0xFFu);
    out[1] = static_cast<uint8_t>((a0 >> 8) & 0xFFu);
    out[2] = static_cast<uint8_t>((a0 >> 16) & 0xFFu);
    out[3] = static_cast<uint8_t>((a0 >> 24) & 0xFFu);
    out[4] = static_cast<uint8_t>(a1 & 0xFFu);
    out[5] = static_cast<uint8_t>((a1 >> 8) & 0xFFu);
}

inline bool try_mac_pair(uint32_t a0, uint32_t a1, uint8_t out[6]) {
    if (is_hw_error_val(a0) || is_hw_error_val(a1) || (a0 == 0u && a1 == 0u)) return false;
    uint8_t cand[6]{};
    flip_hw_address(a0, a1, cand);
    if (nic_mac_valid(cand)) {
        __builtin_memcpy(out, cand, 6);
        return true;
    }
    extract_mac_le(a0, a1, cand);
    if (nic_mac_valid(cand)) {
        __builtin_memcpy(out, cand, 6);
        return true;
    }
    return false;
}

inline bool alloc_or_zero_dma(NicDev* nic, abi::IoRing& ring, uint8_t*& va, uint64_t& pa, uint32_t bytes) {
    if (va != nullptr) {
        __builtin_memset(va, 0, bytes);
        return true;
    }
    uint64_t got_pa = 0;
    const uintptr_t ptr = nic_dma_alloc(nic, ring, bytes, &got_pa, kDma32);
    if (!ptr) return false;
    va = reinterpret_cast<uint8_t*>(ptr);
    pa = got_pa;
    return true;
}

inline void write_rx_wptr_hw(uintptr_t mmio, const ChipInfo* chip, uint32_t wptr_aligned) {
    if (!mmio) return;
    if (is_gen4(chip)) {
        w32(mmio, kHbusTargWptr, wptr_aligned | kHbusTargWrptrRxQ0);
    } else if (is_gen2_plus(chip)) {
        w32(mmio, kRfhQ0FrbdcbWidxTrg, wptr_aligned);
    } else {
        w32(mmio, kFhRscsrChnl0Wptr, wptr_aligned);
    }
}

inline void write_tx_wptr_hw(uintptr_t mmio, const ChipInfo* chip, uint32_t hw_qid, uint32_t wptr) {
    if (!mmio) return;
    if (uses_tfh(chip)) {
        w32(mmio, kHbusTargWptr, (hw_qid << kHbusTargWrptrQShiftGen2) | wptr);
    } else {
        w32(mmio, kHbusTargWptr, (hw_qid << 8) | wptr);
    }
}

inline uint16_t read_closed_rb_idx(const uint8_t* rx_stts_va) {
    if (!rx_stts_va) return 0u;
    nic_dma_rmb();
    const uint16_t raw = abi::le16_to_cpu(*reinterpret_cast<const volatile uint16_t*>(rx_stts_va));
    return static_cast<uint16_t>((raw & 0x0FFFu));
}

bool read_eeprom_word(uintptr_t mmio, uint16_t word_idx, uint16_t& out) {
    w32(mmio, kCsrEepromReg, (static_cast<uint32_t>(word_idx) << 2) & kCsrEepromAddrMask);
    if (!poll_bit(mmio, kCsrEepromReg, kCsrEepromReadValid, kCsrEepromReadValid, 5000u)) {
        return false;
    }
    const uint32_t v = r32(mmio, kCsrEepromReg);
    if (is_hw_error_val(v)) return false;
    out = static_cast<uint16_t>(v >> 16);
    return true;
}

bool read_mac_from_eeprom_words(uintptr_t mmio, uint16_t base_word, bool byte_swap_words, uint8_t out[6]) {
    uint16_t w[3]{};
    for (uint16_t i = 0; i < 3u; ++i) {
        if (!read_eeprom_word(mmio, static_cast<uint16_t>(base_word + i), w[i])) return false;
    }
    uint8_t cand[6]{};
    if (!byte_swap_words) {
        cand[0] = static_cast<uint8_t>(w[0] & 0xFFu);
        cand[1] = static_cast<uint8_t>(w[0] >> 8);
        cand[2] = static_cast<uint8_t>(w[1] & 0xFFu);
        cand[3] = static_cast<uint8_t>(w[1] >> 8);
        cand[4] = static_cast<uint8_t>(w[2] & 0xFFu);
        cand[5] = static_cast<uint8_t>(w[2] >> 8);
    } else {
        cand[0] = static_cast<uint8_t>(w[0] >> 8);
        cand[1] = static_cast<uint8_t>(w[0] & 0xFFu);
        cand[2] = static_cast<uint8_t>(w[1] >> 8);
        cand[3] = static_cast<uint8_t>(w[1] & 0xFFu);
        cand[4] = static_cast<uint8_t>(w[2] >> 8);
        cand[5] = static_cast<uint8_t>(w[2] & 0xFFu);
    }
    if (!nic_mac_valid(cand)) return false;
    __builtin_memcpy(out, cand, 6);
    return true;
}

bool write_targ_mem_direct(IwlTrans& tr, uint32_t dst_addr, const uint8_t* src, uint32_t len) {
    if (!tr.grab_nic_access()) return false;
    w32(tr.mmio, kHbusTargMemWaddr, dst_addr);
    uint32_t off = 0u;
    while (off + 4u <= len) {
        w32(tr.mmio, kHbusTargMemWdat, abi::rd_le32(src + off));
        off += 4u;
    }
    if (off < len) {
        uint8_t tail[4]{};
        for (uint32_t i = 0; i < len - off; ++i) tail[i] = src[off + i];
        w32(tr.mmio, kHbusTargMemWdat, abi::rd_le32(tail));
    }
    tr.release_nic_access();
    return true;
}

bool upload_gen1_section(IwlTrans& tr, const FwSection& sec) {
    if (!sec.data || sec.len == 0u) return true;
    if (sec.len - 1u > 0xFFFFFFFFu - sec.offset) return false;

    const bool ac8265 = tr.chip->is_8265();
    const uint32_t limit = (ac8265 || tr.chip->is_6300()) ? k8265Chunk : kFhTbMaxLen;
    for (uint32_t off = 0u; off < sec.len;) {
        const uint32_t remain = sec.len - off;
        const uint32_t chunk = (remain > limit) ? limit : remain;
        const uint32_t dst_addr = sec.offset + off;
        const bool ext_addr = !ac8265 && (dst_addr >= kFwMemExtStart && dst_addr <= kFwMemExtEnd);

        if (ext_addr) {
            const uint32_t chick = tr.read_prph(kPrphLmpmChick);
            tr.write_prph(kPrphLmpmChick, chick | kPrphLmpmChickExtAddr);
        }

        nic_fast_copy(tr.fw_dma_va, sec.data + off, chunk);
        if ((chunk & 3u) != 0u) {
            __builtin_memset(tr.fw_dma_va + chunk, 0, 4u - (chunk & 3u));
        }
        nic_dma_wmb();

        // Clear any stale FH TX completion status before starting channel 9 DMA
        w32(tr.mmio, kCsrFhIntStatus, 0xFFFFFFFFu);
        w32(tr.mmio, kCsrInt, kCsrIntBitFhTx);

        bool dma_ok = false;
        if (tr.grab_nic_access()) {
            const uint32_t cfg_reg = kFhTcsrChnlTxCfgBase + kFhSrvcChnl * 0x20u;
            const uint32_t sts_reg = kFhTcsrChnlTxBufSts + kFhSrvcChnl * 0x20u;
            const uint32_t pa_lo = static_cast<uint32_t>(tr.fw_dma_pa & 0xFFFFFFFFULL);
            const uint32_t pa_hi = static_cast<uint32_t>((tr.fw_dma_pa >> 32) & 0xFu);

            w32(tr.mmio, cfg_reg, 0u);
            w32(tr.mmio, kFhSrvcChnlSramAddrCh9, dst_addr);
            w32(tr.mmio, kFhTfdibCtrl0Ch9, pa_lo);
            w32(tr.mmio, kFhTfdibCtrl1Ch9, (pa_hi << 28) | chunk);
            w32(tr.mmio, sts_reg, (1u << 20) | (1u << 12) | 0x3u);
            w32(tr.mmio, cfg_reg, 0x80000000u | 0x00100000u);
            tr.release_nic_access();

            // Poll for FH TX DMA completion (up to 200ms)
            for (uint32_t t = 0u; t < 200000u; t += 50u) {
                const uint32_t inta = r32(tr.mmio, kCsrInt);
                const uint32_t fh = r32(tr.mmio, kCsrFhIntStatus);
                if (is_hw_error_val(inta)) break;
                if (ac8265 && (inta & (kCsrIntBitSwErr | kCsrIntBitHwErr))) return false;
                if ((inta & kCsrIntBitFhTx) != 0u || (!ac8265 && (fh & 0x3u) != 0u)) {
                    w32(tr.mmio, kCsrFhIntStatus, fh);
                    w32(tr.mmio, kCsrInt, kCsrIntBitFhTx);
                    dma_ok = true;
                    break;
                }
                delay_us(50u);
            }
        }

        // Fallback to direct SRAM target memory write (3945/legacy or FH ch9 timeout)
        if (!dma_ok && !ac8265) {
            dma_ok = write_targ_mem_direct(tr, dst_addr, sec.data + off, chunk);
        }

        if (ext_addr) {
            const uint32_t chick = tr.read_prph(kPrphLmpmChick);
            tr.write_prph(kPrphLmpmChick, chick & ~kPrphLmpmChickExtAddr);
        }

        if (!dma_ok) return false;
        off += chunk;
    }

    return true;
}

void init_gen1_scd(IwlTrans& tr) {
    if (tr.chip->is_8265()) {
        // Clear SCD contexts, then activate only the DQA command FIFO.
        const uint32_t base = tr.read_prph(0xA02C00u);
        w32(tr.mmio, kHbusTargMemWaddr, base + 0x600u);
        for (unsigned i = 0; i < 0x208; i += 4) w32(tr.mmio, kHbusTargMemWdat, 0u);
        tr.write_prph(kPrphScdDramBase, static_cast<uint32_t>(tr.bc_tbl_pa >> 10));
        tr.write_prph(kPrphScdChainextEn, 0u);
        write_tx_wptr_hw(tr.mmio, tr.chip, 0, 0);
        tr.write_prph(kPrphScdQueueStatusBase, 1u << 19);
        tr.write_prph(0xA02E48u, tr.read_prph(0xA02E48u) & ~1u);
        tr.write_prph(kPrphScdQueueRdptrBase, 0u);
        w32(tr.mmio, kHbusTargMemWaddr, base + 0x604u);
        w32(tr.mmio, kHbusTargMemWdat, 0x400040u);
        tr.write_prph(kPrphScdQueueStatusBase, 0x017F001Fu);
        tr.write_prph(kPrphScdEnCtrl, tr.read_prph(kPrphScdEnCtrl) | 1u);
        tr.write_prph(kPrphScdTxfact, 0xFFu);
        for (unsigned ch = 0; ch < 8; ++ch) w32(tr.mmio, kFhTcsrChnlTxCfgBase + ch * 32u, 0x80000008u);
        set_bits(tr.mmio, 0x1E98u, 2u);
        return;
    }
    if (tr.bc_tbl_pa != 0u) {
        tr.write_prph(kPrphScdDramBase, static_cast<uint32_t>(tr.bc_tbl_pa >> 10));
    }
    tr.write_prph(kPrphScdChainextEn, 0u);
    const uint32_t gp = tr.read_prph(kPrphScdGpCtrl);
    tr.write_prph(kPrphScdGpCtrl, gp | kPrphScdGpCtrlAutoActive | (tr.chip->is_7260() ? 1u : 0u));
    tr.write_prph(kPrphScdTxfact, 0xFFu);

    if (tr.grab_nic_access()) {
        for (uint32_t ch = 0u; ch < 8u; ++ch) {
            w32(tr.mmio, kFhTcsrChnlTxCfgBase + ch * 0x20u, 0x80000000u | 0x00000008u);
        }
        tr.release_nic_access();
    }

    // Activate command queue (FIFO 7) and data queue (FIFO 1) in TX scheduler
    const uint32_t cmd_q = tr.txq[0].hw_qid;
    const uint32_t data_q = tr.txq[1].hw_qid;
    tr.write_prph(kPrphScdQueueRdptrBase + 4u * cmd_q, 0u);
    tr.write_prph(kPrphScdQueueStatusBase + 4u * cmd_q,
                  (1u << 3) | (7u << 0) | (1u << 4) | 0x017F0000u);

    tr.write_prph(kPrphScdQueueRdptrBase + 4u * data_q, 0u);
    tr.write_prph(kPrphScdQueueStatusBase + 4u * data_q,
                  (1u << 3) | (1u << 0) | (1u << 4) | 0x017F0000u);

    tr.write_prph(kPrphScdEnCtrl, (1u << cmd_q) | (1u << data_q));
}

} // namespace

// =========================================================================
// Low-Level NIC Access & Peripheral Registers
// =========================================================================

bool IwlTrans::grab_nic_access() {
    if (!mmio) return false;

    if (is_gen4(chip)) {
        set_bits(mmio, kCsrGpCntrl, kCsrGpBzMacAccessReq);
        delay_us(2u);
        for (uint32_t t = 0u; t < 15000u; t += 10u) {
            const uint32_t v = r32(mmio, kCsrGpCntrl);
            if (v == 0xFFFFFFFFu || v == 0xA5A5A5A5u) return false;
            if ((v & kCsrGpMacStatus) == kCsrGpMacStatus) return true;
            delay_us(10u);
        }
        return false;
    }

    set_bits(mmio, kCsrGpCntrl, kCsrGpMacAccessReq);
    if (is_gen2_plus(chip)) delay_us(2u);
    for (uint32_t t = 0u; t < 15000u; t += 10u) {
        const uint32_t v = r32(mmio, kCsrGpCntrl);
        if (v == 0xFFFFFFFFu || v == 0xA5A5A5A5u) return false;
        if ((v & kCsrGpMacAccessMask) == kCsrGpMacAccessVal) return true;
        delay_us(10u);
    }
    return false;
}

void IwlTrans::release_nic_access() {
    // The 6300 and 8265 need MAC access held across service-channel DMA and command polling.
    // apm_stop() drops the request after stopping the bus master.
    if (!mmio || (chip && (chip->is_8265() || chip->is_6300()))) return;
    if (is_gen4(chip)) {
        clear_bits(mmio, kCsrGpCntrl, kCsrGpBzMacAccessReq);
    } else {
        clear_bits(mmio, kCsrGpCntrl, kCsrGpMacAccessReq);
    }
    nic_mb();
}

uint32_t IwlTrans::read_prph(uint32_t addr) {
    if (!mmio) return 0x5A5A5A5Au;
    if (!grab_nic_access()) return 0x5A5A5A5Au;
    const uint32_t mask = is_gen3_plus(chip) ? 0x00FFFFFFu : 0x000FFFFFu;
    w32(mmio, kHbusTargPrphRaddr, (addr & mask) | (3u << 24));
    const uint32_t val = r32(mmio, kHbusTargPrphRdat);
    release_nic_access();
    return val;
}

void IwlTrans::write_prph(uint32_t addr, uint32_t val) {
    if (!mmio) return;
    if (!grab_nic_access()) return;
    const uint32_t mask = is_gen3_plus(chip) ? 0x00FFFFFFu : 0x000FFFFFu;
    w32(mmio, kHbusTargPrphWaddr, (addr & mask) | (3u << 24));
    w32(mmio, kHbusTargPrphWdat, val);
    release_nic_access();
}

// =========================================================================
// EEPROM / OTP / PRPH MAC Address & RF-Kill Detection
// =========================================================================

bool IwlTrans::read_eeprom_mac(uint8_t out_mac[6]) {
    if (!mmio || !out_mac) return false;

    const uint32_t gp_cntrl = r32(mmio, kCsrGpCntrl);
    rf_killed = (gp_cntrl & kCsrGpHwRfKillSw) == 0u;
    if (hw_rev == 0u) hw_rev = r32(mmio, kCsrHwRev);
    if (hw_rf_id == 0u) hw_rf_id = r32(mmio, kCsrHwRfId);

    if (is_gen2_plus(chip)) {
        // 1. CSR STRAP then OTP registers (Linux mac_addr_from_csr: 0x380 on AX200/AX210, 0x30 on Bz)
        const uint32_t csr_base = is_gen4(chip) ? kCsrMacAddrBaseGen4 : kCsrMacAddrBaseGen2;
        if (try_mac_pair(r32(mmio, csr_base + 0x08u), r32(mmio, csr_base + 0x0Cu), out_mac) ||
            try_mac_pair(r32(mmio, csr_base + 0x00u), r32(mmio, csr_base + 0x04u), out_mac)) {
            __builtin_memcpy(mac, out_mac, 6);
            return true;
        }

        // 2. PRPH UREG MAC address registers (with UMAC offset on Gen 3/4, then direct)
        const uint32_t umac_off = is_gen3_plus(chip) ? kPrphUmacOffsetGen3 : 0u;
        if (umac_off != 0u &&
            try_mac_pair(read_prph(kPrphUregMacAddrLo + umac_off),
                         read_prph(kPrphUregMacAddrHi + umac_off), out_mac)) {
            __builtin_memcpy(mac, out_mac, 6);
            return true;
        }
        if (try_mac_pair(read_prph(kPrphUregMacAddrLo),
                         read_prph(kPrphUregMacAddrHi), out_mac)) {
            __builtin_memcpy(mac, out_mac, 6);
            return true;
        }

        // 3. WFPM MAC address registers
        if (try_mac_pair(read_prph(kPrphWfpmMacAddr0 + umac_off),
                         read_prph(kPrphWfpmMacAddr1 + umac_off), out_mac) ||
            (umac_off != 0u &&
             try_mac_pair(read_prph(kPrphWfpmMacAddr0),
                          read_prph(kPrphWfpmMacAddr1), out_mac))) {
            __builtin_memcpy(mac, out_mac, 6);
            return true;
        }

        return false;
    }

    if (chip->is_8265()) {
        // WFPM is populated by INIT firmware.
        return try_mac_pair(read_prph(kPrphWfpmMacAddr0), read_prph(kPrphWfpmMacAddr1), out_mac);
    }

    // Gen 1 (3945 / 4965 / 1000-6000 DVM / 7000-9000 MVM)
    bool sem_acquired = false;
    for (uint32_t tries = 0u; tries < 5u; ++tries) {
        set_bits(mmio, kCsrHwIfConfig, kCsrHwIfEepromOwnSem);
        if (poll_bit(mmio, kCsrHwIfConfig, kCsrHwIfEepromOwnSem, kCsrHwIfEepromOwnSem, 2000u)) {
            sem_acquired = true;
            break;
        }
    }

    bool found = false;
    const uint32_t eep_gp = r32(mmio, kCsrEepromGp) & kCsrEepromGpValidMask;

    // Try standard EEPROM offset 0x15 (byte offset 0x2A: 3945/4965/5000/6000)
    if (eep_gp == 2u || eep_gp == 4u || eep_gp == 0u) {
        found = read_mac_from_eeprom_words(mmio, 0x15u, false, out_mac);
        if (!found) {
            found = read_mac_from_eeprom_words(mmio, 0x15u, true, out_mac);
        }
    }

    // OTP fallback (1000/2000/6000/7000 OTP devices where eep_gp == 1)
    if (!found) {
        set_bits(mmio, kCsrOtpGpReg, kCsrOtpDeviceSelect);
        delay_us(20u);
        found = read_mac_from_eeprom_words(mmio, 0x15u, false, out_mac);
        if (!found) {
            found = read_mac_from_eeprom_words(mmio, 0x15u, true, out_mac);
        }
    }

    if (chip->is_6300() && sem_acquired) {
        // The calibration link and crystal offsets are in EEPROM words.
        // Fail closed to 20 MHz when the regulatory table is absent or unreadable.
        uint16_t reg = 0;
        ht40_pairs = 0;
        if (read_eeprom_word(mmio, 0x66u, reg) && reg && reg <= (kCsrEepromAddrMask >> 2) - 0x53u) {
            for (unsigned i = 0; i < 18; ++i) {
                const unsigned offset = i < 7 ? 0x40u + i : 0x49u + i - 7;
                uint16_t channel = 0;
                if (read_eeprom_word(mmio, reg + offset, channel) && channel != 0xffffu && (channel & 1u))
                    ht40_pairs |= 1u << i;
            }
        }
        uint16_t base = 0, pin0 = 0, pin1 = 0;
        crystal_valid = read_eeprom_word(mmio, 0x67u, base) &&
                        base &&
                        base <= (kCsrEepromAddrMask >> 2) - 0x129u &&
                        read_eeprom_word(mmio, base + 0x128u, pin0) &&
                        read_eeprom_word(mmio, base + 0x129u, pin1);
        if (crystal_valid) {
            crystal_caps[0] = static_cast<uint8_t>(pin0);
            crystal_caps[1] = static_cast<uint8_t>(pin1);
        }
    }

    if (sem_acquired) {
        clear_bits(mmio, kCsrHwIfConfig, kCsrHwIfEepromOwnSem);
    }

    // 8000/9000-series Gen 1 fallback: CSR 0x380 STRAP/OTP and WFPM MAC registers
    if (!found) {
        found = try_mac_pair(r32(mmio, kCsrMacAddrBaseGen2 + 0x08u),
                             r32(mmio, kCsrMacAddrBaseGen2 + 0x0Cu), out_mac) ||
                try_mac_pair(r32(mmio, kCsrMacAddrBaseGen2 + 0x00u),
                             r32(mmio, kCsrMacAddrBaseGen2 + 0x04u), out_mac) ||
                try_mac_pair(read_prph(kPrphWfpmMacAddr0),
                             read_prph(kPrphWfpmMacAddr1), out_mac);
    }

    if (found) {
        __builtin_memcpy(mac, out_mac, 6);
        return true;
    }
    return false;
}

// =========================================================================
// APM Power-Up & Power-Down
// =========================================================================

bool IwlTrans::apm_init() {
    if (!mmio) return false;

    if (chip && chip->is_8265()) {
        set_bits(mmio, kCsrHwIfConfig, kCsrHwIfPciOwnSet);
        if (!poll_bit(mmio, kCsrHwIfConfig, kCsrHwIfPciOwnSet, kCsrHwIfPciOwnSet, 10000u)) return false;
        set_bits(mmio, kCsrMboxSetReg, kCsrMboxOsAlive);
        w32(mmio, kCsrReset, kCsrResetSwReset);
        usr::sleep_ms(*ring, 5);
        w32(mmio, kCsrIntMask, 0u);
        set_bits(mmio, kCsrGioChickenBits, kCsrGioChickenL1aNoL0sRx);
        set_bits(mmio, kCsrDbgHpetMemReg, kCsrDbgHpetMemVal);
        set_bits(mmio, kCsrHwIfConfig, kCsrHwIfHapWake);
        set_bits(mmio, kCsrGpCntrl, kCsrGpInitDone);
        if (!poll_bit(mmio, kCsrGpCntrl, kCsrGpMacClockReady, kCsrGpMacClockReady, 50000u)) return false;
        set_bits(mmio, kCsrGpCntrl, kCsrGpMacAccessReq);
        usr::sleep_ms(*ring, 1);
        if (!grab_nic_access()) return false;
        hw_rev = r32(mmio, kCsrHwRev);
        rf_killed = !(r32(mmio, kCsrGpCntrl) & kCsrGpHwRfKillSw);
        return true;
    }

    // Request PCI ownership from ME/AMT if supported
    set_bits(mmio, kCsrHwIfConfig, kCsrHwIfPciOwnSet);
    if (poll_bit(mmio, kCsrHwIfConfig, kCsrHwIfPciOwnSet, kCsrHwIfPciOwnSet, 50u)) {
        set_bits(mmio, kCsrMboxSetReg, kCsrMboxOsAlive);
    }

    // Start the 6300 from reset before enabling its DMA clock, including on a warm probe.
    if (chip->is_6300()) {
        w32(mmio, kCsrReset, kCsrResetSwReset);
        usr::sleep_ms(*ring, 5);
    }

    // Disable L0s exit timer (pre-8000 W/A) and L0s without affecting L1
    if (!is_gen2_plus(chip)) {
        set_bits(mmio, kCsrGioChickenBits, kCsrGioChickenDisL0sTimer);
    }
    set_bits(mmio, kCsrGioChickenBits, kCsrGioChickenL1aNoL0sRx);
    set_bits(mmio, kCsrDbgHpetMemReg, kCsrDbgHpetMemVal);
    if (chip->is_6300()) {
        // HAP wake on L1A, MAC and radio serial interfaces.
        set_bits(mmio, kCsrHwIfConfig, (1u << 23) | (1u << 9) | (1u << 8));
    } else {
        set_bits(mmio, kCsrHwIfConfig, kCsrHwIfHapWake);
    }

    // Disable PCIe L0s
    set_bits(mmio, kCsrGioReg, kCsrGioL0sDisabled);

    // Configure analog PLL on Gen 1 DVM/5000+ cards before activating D0A
    if (!is_gen2_plus(chip) && chip && chip->family >= Family::kDvm) {
        set_bits(mmio, kCsrAnaPllCfg, kCsr50AnaPllCfgVal);
    }

    // Move adapter from D0U -> D0A and wait up to 25ms for MAC clock ready
    if (is_gen4(chip)) {
        set_bits(mmio, kCsrGpCntrl, kCsrGpBzMacAccessReq | kCsrGpMacInit);
        delay_us(2u);
        if (!poll_bit(mmio, kCsrGpCntrl, kCsrGpMacStatus, kCsrGpMacStatus, 25000u)) {
            return false;
        }
    } else {
        set_bits(mmio, kCsrGpCntrl, kCsrGpInitDone);
        delay_us(2u);
        if (!poll_bit(mmio, kCsrGpCntrl, kCsrGpMacClockReady, kCsrGpMacClockReady, 25000u)) {
            return false;
        }
    }

    // Configure APMG clocks and power state on Gen 1 hardware
    if (!is_gen2_plus(chip)) {
        write_prph(kPrphApmgClkEn, kPrphApmgClkValDma | (chip->is_6300() ? 0u : kPrphApmgClkValMrbFunc));
        delay_us(20u);

        const uint32_t ps = read_prph(kPrphApmgPsCtrl);
        if (!is_hw_error_val(ps)) {
            write_prph(kPrphApmgPsCtrl, ps & ~(kPrphApmgPsCtrlResetReq | kPrphApmgPsCtrlPwrSrcMsk));
        }

        const uint32_t stt = read_prph(kPrphApmgPcidevStt);
        if (!is_hw_error_val(stt)) {
            write_prph(kPrphApmgPcidevStt, stt | kPrphApmgPcidevL1ActDis);
        }

        write_prph(kPrphApmgRtcIntStt, kPrphApmgRtcIntRfkill);
    } else {
        // Use legacy MSI/INTx interrupt path on Gen 2/3/4 (disable MSI-X IVAR routing)
        const uint32_t umac_off = is_gen3_plus(chip) ? kPrphUmacOffsetGen3 : 0u;
        write_prph(kPrphUregChick + umac_off, kPrphUregChickMsiEnable);
    }

    // Mask and clear all interrupt status registers
    w32(mmio, kCsrIntMask, 0u);
    w32(mmio, kCsrInt, 0xFFFFFFFFu);
    w32(mmio, kCsrFhIntStatus, 0xFFFFFFFFu);

    hw_rev = r32(mmio, kCsrHwRev);
    hw_rf_id = r32(mmio, kCsrHwRfId);
    rf_killed = (r32(mmio, kCsrGpCntrl) & kCsrGpHwRfKillSw) == 0u;

    return true;
}

bool IwlTrans::apm_stop() {
    if (!mmio) return false;
    bool stopped;

    w32(mmio, kCsrIntMask, 0u);
    w32(mmio, kCsrInt, 0xFFFFFFFFu);
    w32(mmio, kCsrFhIntStatus, 0xFFFFFFFFu);

    if (is_gen4(chip)) {
        set_bits(mmio, kCsrGpCntrl, kCsrGpBusMasterDisReq);
        stopped = poll_bit(mmio, kCsrGpCntrl, kCsrGpBusMasterDisStatus, kCsrGpBusMasterDisStatus, 1000u);
        delay_us(10000u);
        set_bits(mmio, kCsrGpCntrl, kCsrGpSwReset);
        delay_us(10000u);
        clear_bits(mmio, kCsrGpCntrl, kCsrGpBzMacAccessReq | kCsrGpMacInit);
    } else {
        set_bits(mmio, kCsrReset, kCsrResetStopMaster);
        stopped = poll_bit(mmio, kCsrReset, kCsrResetMasterDis, kCsrResetMasterDis, 1000u);
        set_bits(mmio, kCsrReset, kCsrResetSwReset);
        delay_us(5000u);
        clear_bits(mmio, kCsrGpCntrl, kCsrGpMacAccessReq | kCsrGpInitDone);
    }

    fw_alive = false;
    return stopped && !is_hw_error_val(r32(mmio, kCsrInt));
}

// =========================================================================
// DMA Ring Allocation & Hardware Ring Setup
// =========================================================================

bool IwlTrans::alloc_rings() {
    if (!nic || !ring || !chip) return false;

    const bool gen2 = is_gen2_plus(chip);
    const bool gen3 = is_gen3_plus(chip);
    const bool tfh = uses_tfh(chip);
    watch_fw = watch_fw || chip->mvm_aggregation;

    for (auto& q : txq) q.stride = chip->uses_split_init() ? k8265BufferSize : kTxBufSize;
    txq[0].hw_qid = gen2 ? kCmdQueueGen2 : kCmdQueueGen1;
    txq[1].hw_qid = gen2 ? kDataQueueGen2 : kDataQueueGen1;
    txq[2].hw_qid = gen2 ? (kDataQueueGen2 + 1u) : 0u;
    if (chip->uses_split_init()) txq[2].hw_qid = 10; // TID 0 aggregation, separate from management
    if (chip->is_8265()) {
        txq[0].hw_qid = 0; // DQA command queue
        txq[1].stride = txq[2].stride = 8192u; // Large VHT A-MSDUs
        txq[1].hw_qid = 5;
        if (!alloc_or_zero_dma(nic, *ring, keep_warm_va, keep_warm_pa, 4096u)) return false;
    }
    if (chip->is_6300()) {
        txq[2].hw_qid = 10; // TID 0 aggregate queue, separate from non-BA traffic
        txq[1].stride = txq[2].stride = 4096u; // 3839-byte A-MSDU plus headers
    }
    rx_count = (chip->is_ax200() || chip->is_6300()) ? 256u : kRxRingCount;
    rx_offset = 0;
    rx_packed_slot = 0xFFFFFFFFu;
    __builtin_memset(rx_in_use, 0, sizeof(rx_in_use));
    wide_cmd = gen2;
    if (chip->is_ax200()) txq[2].stride = 8192u; // Large VHT A-MSDUs

    // RX BD ring (4 KiB covers Gen 1 4B*64, Gen 2 8B*64, Gen 3/4 16B*64)
    if (!alloc_or_zero_dma(nic, *ring, rx_bd_va, rx_bd_pa, 4096u)) return false;

    // RX used BD ring for Gen 2/3/4 (4 KiB covers 32B*64 on AX210 & 4B*64 on AX200/Bz)
    if (gen2) {
        if (!alloc_or_zero_dma(nic, *ring, rx_used_va, rx_used_pa, 4096u)) return false;
    }

    // RX closed-RB status buffer (page-aligned >= 256 bytes)
    if (!alloc_or_zero_dma(nic, *ring, rx_stts_va, rx_stts_pa, 4096u)) return false;

    // RX packet buffers
    if (!alloc_or_zero_dma(nic, *ring, rx_bufs_va, rx_bufs_pa, rx_count * kRxBufSize)) {
        return false;
    }

    // TX queues: [0] command queue, [1] bcast/mgmt TX queue, [2] Gen 2+ AP data TX queue
    // Gen 1 HW expects 256 * 128B = 32 KiB TFD ring; Gen 2+ TFH uses kTxRingCount * 256B = 16 KiB
    const uint32_t tfd_ring_bytes = tfh ? (kTxRingCount * static_cast<uint32_t>(sizeof(TfhTfd)))
                                        : (kGen1HwTfdCount * static_cast<uint32_t>(sizeof(Gen1Tfd)));
    const uint32_t num_txq = (gen2 || chip->uses_split_init() || chip->is_6300()) ? 3u : 2u;
    for (uint32_t q = 0u; q < num_txq; ++q) {
        const auto bytes = chip->is_ax200() && q == 2 ? 256u * sizeof(TfhTfd) : tfd_ring_bytes;
        if (!alloc_or_zero_dma(nic, *ring, txq[q].tfd_va, txq[q].tfd_pa, bytes)) {
            return false;
        }
        const uint32_t stride = txq[q].stride;
        if (!alloc_or_zero_dma(nic, *ring, txq[q].bufs_va, txq[q].bufs_pa, kTxRingCount * stride)) {
            return false;
        }
        txq[q].write_ptr = 0u;
        txq[q].read_ptr = 0u;
        txq[q].seq = 0u;
    }
    if (num_txq < 3) {
        txq[2].tfd_va = nullptr;
        txq[2].tfd_pa = 0u;
        txq[2].bufs_va = nullptr;
        txq[2].bufs_pa = 0u;
        txq[2].write_ptr = 0u;
        txq[2].read_ptr = 0u;
        txq[2].seq = 0u;
    }

    // SCD byte-count table (8 KiB covers Gen 1 queues 0..12 and Gen 2/3/4 txq[1] BC table)
    if (!alloc_or_zero_dma(nic, *ring, bc_tbl_va, bc_tbl_pa, 8192u)) return false;

    // Gen 2/3/4 per-queue byte-count table for txq[2] (AP data TX queue)
    if (gen2) {
        if (!alloc_or_zero_dma(nic, *ring, bc_tbl2_va, bc_tbl2_pa, 4096u)) return false;
    }

    // Gen 2/3/4 Context Info + PRPH scratch + PRPH info page
    if (gen2) {
        if (!alloc_or_zero_dma(nic, *ring, ctxt_va, ctxt_pa, kCtxtAllocSize)) return false;
    }

    // Populate RX free BD ring. Leave an 8-slot gap so write_ptr != read_ptr
    // and HW WPTR is a multiple of 8 (56 of 64 buffers live at start).
    rx_read = 0u;
    rx_write = rx_count - 8u;

    for (uint32_t i = 0u; i < rx_count; ++i) {
        const uint64_t buf_pa = rx_bufs_pa + static_cast<uint64_t>(i) * kRxBufSize;
        abi::wr_le32(rx_bufs_va + i * kRxBufSize, kFhRscsrFrameInvalid);

        if (gen3) {
            if (i < rx_write) {
                auto* desc = reinterpret_cast<RxTransferDesc*>(rx_bd_va + i * sizeof(RxTransferDesc));
                desc->rbid = abi::cpu_to_le16(static_cast<uint16_t>(i + 1u));
                desc->reserved[0] = 0u;
                desc->reserved[1] = 0u;
                desc->reserved[2] = 0u;
                desc->addr = abi::cpu_to_le64(buf_pa);
            }
        } else if (gen2) {
            if (i < rx_write) {
                abi::wr_le64(rx_bd_va + i * 8u, buf_pa | static_cast<uint64_t>(i + 1u));
            }
        } else {
            // Gen 1: all 64 BDs have fixed 1:1 mapping to rx_bufs[0..63]
            abi::wr_le32(rx_bd_va + i * 4u, static_cast<uint32_t>(buf_pa >> 8));
        }
    }
    nic_dma_wmb();

    if (!mmio) return true;

    if (!gen2) {
        if (chip->is_8265()) {
            write_prph(kPrphScdTxfact, 0u);
            w32(mmio, kFhKeepWarm, static_cast<uint32_t>(keep_warm_pa >> 4));
            write_prph(kPrphScdGpCtrl, read_prph(kPrphScdGpCtrl) | kPrphScdGpCtrlAutoActive | 1u);
            set_bits(mmio, kCsrMacShadowRegCtrl, 0x800FFFFFu);
        }
        if (chip->is_6300()) {
            if (!alloc_or_zero_dma(nic, *ring, keep_warm_va, keep_warm_pa, 4096u)) return false;
            w32(mmio, kFhKeepWarm, static_cast<uint32_t>(keep_warm_pa >> 4));
        }
        // Program Gen 1 FH RX & TX ring base pointers
        if (grab_nic_access()) {
            w32(mmio, kFhMemRcsrChnl0Cfg, 0u);
            w32(mmio, kFhMemRcsrChnl0Cfg + 0x08u, 0u); // FH_MEM_RCSR_CHNL0_RBDCB_WPTR
            w32(mmio, kFhMemRcsrChnl0Cfg + 0x10u, 0u); // FH_MEM_RCSR_CHNL0_FLUSH_RB_REQ
            w32(mmio, kFhRscsrChnl0Wptr + 0x04u, 0u);  // FH_RSCSR_CHNL0_RDPTR
            w32(mmio, kFhRscsrChnl0Wptr, 0u);

            w32(mmio, kFhRscsrChnl0RbcbBase, static_cast<uint32_t>(rx_bd_pa >> 8));
            w32(mmio, kFhRscsrChnl0SttsWptr, static_cast<uint32_t>(rx_stts_pa >> 4));

            const uint32_t rfdnlog = log2_u32(rx_count);
            const uint32_t rx_cfg =
                0x80000000u | // FH_RCSR_RX_CONFIG_CHNL_EN_ENABLE_VAL
                0x00000004u | // FH_RCSR_CHNL0_RX_IGNORE_RXF_EMPTY
                0x00001000u | // FH_RCSR_CHNL0_RX_CONFIG_IRQ_DEST_INT_HOST_VAL
                0x00000000u | // FH_RCSR_RX_CONFIG_REG_VAL_RB_SIZE_4K
                (chip->is_6300() ? (1u << 15) : 0u) | // One notification per buffer, including separate PHY and MPDU
                (0x11u << 4) |
                (rfdnlog << 20);
            w32(mmio, kFhMemRcsrChnl0Cfg, rx_cfg);

            // Program TX circular buffer base pointers for cmd and data queues
            for (unsigned q = 0; q < num_txq; ++q)
                w32(mmio, kFhMemCbBCBase + 4u * txq[q].hw_qid, static_cast<uint32_t>(txq[q].tfd_pa >> 8));
            release_nic_access();
        }

        w8(mmio, kCsrIntCoalescing, static_cast<uint8_t>(kCsrIntCoalescingDef));
        write_rx_wptr_hw(mmio, chip, rx_write & ~7u);
    } else {
        // Gen 2/3/4: firmware configures RFH/TFH via Context Info in start_fw()
        w8(mmio, kCsrIntCoalescing, static_cast<uint8_t>(kCsrIntCoalescingDef));
        set_bits(mmio, kCsrMacShadowRegCtrl, 0x800FFFFFu);
    }

    return true;
}

void IwlTrans::free_rings() {
    // DMA buffers allocated via nic_dma_alloc are released with nic_free().
    rx_bd_va = nullptr;
    rx_bd_pa = 0u;
    rx_used_va = nullptr;
    rx_used_pa = 0u;
    rx_stts_va = nullptr;
    rx_stts_pa = 0u;
    rx_bufs_va = nullptr;
    rx_bufs_pa = 0u;
    rx_read = 0u;
    rx_write = 0u;

    for (uint32_t q = 0u; q < 3u; ++q) {
        txq[q].tfd_va = nullptr;
        txq[q].tfd_pa = 0u;
        txq[q].bufs_va = nullptr;
        txq[q].bufs_pa = 0u;
        txq[q].hw_qid = 0u;
        txq[q].write_ptr = 0u;
        txq[q].read_ptr = 0u;
        txq[q].seq = 0u;
    }

    bc_tbl_va = nullptr;
    bc_tbl_pa = 0u;
    bc_tbl2_va = nullptr;
    bc_tbl2_pa = 0u;
    ctxt_va = nullptr;
    ctxt_pa = 0u;
    keep_warm_va = nullptr;
    keep_warm_pa = 0;
    fw_dma_va = nullptr;
    fw_dma_pa = 0u;
    fw_dma_bytes = 0u;
}

// =========================================================================
// Firmware Upload & Boot (Gen 1 FH, Gen 2 Context-Info v1, Gen 3/4 v2)
// =========================================================================

bool IwlTrans::start_fw(const FwImage& fw, FwImgKind kind) {
    if (!mmio || !chip || !nic || !ring) return false;

    const bool use_init = (kind == FwImgKind::kInit && fw.init_sec_count > 0u);
    const FwSection* secs = use_init ? fw.init_secs : fw.rt_secs;
    const size_t sec_count = use_init ? fw.init_sec_count : fw.rt_sec_count;
    if (sec_count == 0u) return false;

    wide_cmd = !chip->uses_split_init() && (fw.uses_wide_cmd || is_gen2_plus(chip));
    fw_alive = false;

    // Clear RF-kill / command-blocked handshake flags & pending interrupts
    w32(mmio, kCsrUcodeDrvGp1Clr, kCsrUcodeSwRfKill);
    w32(mmio, kCsrUcodeDrvGp1Clr, kCsrUcodeCmdBlocked);
    w32(mmio, kCsrIntMask, 0u);
    w32(mmio, kCsrInt, 0xFFFFFFFFu);
    w32(mmio, kCsrFhIntStatus, 0xFFFFFFFFu);

    if (chip->trans == TransGen::kGen1) {
        // After ALIVE the 8265 reuses the staging allocation for CSS + paging.
        if (chip->is_8265() && (!fw.paging_size || fw.paging_size > 32u * k8265Chunk)) return false;
        const uint32_t stage_bytes = chip->is_8265() ? 4096u + align_up(fw.paging_size, k8265Chunk) : kFhTbMaxLen;
        if (chip->is_8265()) {
            w32(mmio, kCsrUcodeDrvGp1Clr, kCsrUcodeSwRfKill);
            w32(mmio, kCsrUcodeDrvGp1Clr, kCsrUcodeSwRfKill);
        }
        if (!fw_dma_va || fw_dma_bytes < stage_bytes) {
            uint64_t pa = 0u;
            const uintptr_t ptr = nic_dma_alloc(nic, *ring, stage_bytes, &pa, kDma32);
            if (!ptr) return false;
            fw_dma_va = reinterpret_cast<uint8_t*>(ptr);
            fw_dma_pa = pa;
            fw_dma_bytes = stage_bytes;
        }

        const bool dual_cpu_8000 = (chip->family == Family::kMvm && fw.num_cpus >= 2u);
        if (dual_cpu_8000) {
            // 8000/9000 family secured dual-CPU load flow
            write_prph(kPrphReleaseCpuReset, kPrphReleaseCpuResetBit);

            uint32_t lmac_mask = 0x1u;
            uint32_t umac_mask = 0x1u;
            uint32_t load_status = 0u;
            for (size_t i = 0u; i < sec_count; ++i) {
                if (!secs[i].data || secs[i].len == 0u) continue;
                if (chip->is_8265() && secs[i].is_umac && umac_mask == 1u) {
                    // Signal LMAC completion before writing any UMAC sections.
                    load_status = 0xFFFFu;
                    w32(mmio, kFhUcodeLoadStatus, load_status);
                }
                if (!upload_gen1_section(*this, secs[i])) return false;

                if (!secs[i].is_umac) {
                    load_status |= lmac_mask;
                    lmac_mask = (lmac_mask << 1) | 0x1u;
                } else {
                    load_status |= (umac_mask << 16);
                    umac_mask = (umac_mask << 1) | 0x1u;
                }
                if (grab_nic_access()) {
                    w32(mmio, kFhUcodeLoadStatus, load_status);
                    release_nic_access();
                }
            }

            // Keep the 8265 masked until both images are up and the IRQ is claimed.
            if (!chip->is_8265()) w32(mmio, kCsrIntMask, kCsrIntIniMask);
            if (grab_nic_access()) {
                w32(mmio, kFhUcodeLoadStatus, 0xFFFFFFFFu);
                release_nic_access();
            }
        } else {
            // 3945 / 4965 / 5000 / 6000 / 7000 FH DMA load flow
            if (fw.boot_sec.data && fw.boot_sec.len > 0u) {
                if (!upload_gen1_section(*this, fw.boot_sec)) return false;
            }
            for (size_t i = 0u; i < sec_count; ++i) {
                if (!secs[i].data || secs[i].len == 0u) continue;
                if (!upload_gen1_section(*this, secs[i])) return false;
            }

            // Poll the 6300 and 7260 during startup.
            if (!chip->is_7260() && !chip->is_6300()) w32(mmio, kCsrIntMask, kCsrIntIniMask);
            w32(mmio, kCsrReset, 0u);
        }
    } else if (chip->trans == TransGen::kGen2) {
        // Gen 2 (AX200 / 22000): Context Info v1 self-load from host DRAM
        if (!ctxt_va) return false;

        const auto& paging = (use_init ? fw.init_paging : fw.rt_paging).sections;
        if (paging.size() > kMaxDramEntries || (fw.paging_size && paging.empty())) return false;
        __builtin_memset(ctxt_va, 0, kCtxtAllocSize);
        auto* ci = reinterpret_cast<CtxtInfoV1*>(ctxt_va);

        ci->version.mac_id = abi::cpu_to_le16(static_cast<uint16_t>(hw_rev));
        ci->version.version = abi::cpu_to_le16(0u);
        ci->version.size = abi::cpu_to_le16(static_cast<uint16_t>(sizeof(CtxtInfoV1) / 4u));

        const uint32_t cb_size = log2_u32(rx_count);
        const uint32_t ctrl_flags = kCtxtV1TfdFormatLong |
                                    ((cb_size & 0xFu) << 4) |
                                    ((kCtxtV1RbSize4K & 0xFu) << 9);
        ci->control.control_flags = abi::cpu_to_le32(ctrl_flags);

        ci->rbd_cfg.free_rbd_addr = abi::cpu_to_le64(rx_bd_pa);
        ci->rbd_cfg.used_rbd_addr = abi::cpu_to_le64(rx_used_pa);
        ci->rbd_cfg.status_wr_ptr = abi::cpu_to_le64(rx_stts_pa);

        ci->hcmd_cfg.cmd_queue_addr = abi::cpu_to_le64(txq[0].tfd_pa);
        ci->hcmd_cfg.cmd_queue_size = static_cast<uint8_t>(log2_u32(kTxRingCount) - 3u);

        uint32_t lmac_idx = 0u;
        uint32_t umac_idx = 0u;
        for (size_t i = 0; i < sec_count + paging.size(); ++i) {
            const bool page = i >= sec_count;
            const auto& sec = page ? paging[i - sec_count] : secs[i];
            // The complete image exceeds kDmaAllocMaxPages. Each section
            // has its own DMA address and remains owned by the NIC until stop.
            if (!sec.data || !sec.len || sec.len > abi::kDmaAllocMaxPages * 4096u) return false;
            uint64_t pa = 0;
            const auto ptr = nic_dma_alloc(nic, *ring, sec.len, &pa, kDma32);
            if (!ptr) {
                usr::KlogLine(*ring).s("iwlwifi: DMA allocation failed for section ").u(i);
                return false;
            }
            nic_fast_copy(reinterpret_cast<uint8_t*>(ptr), sec.data, sec.len);
            const uint64_t addr = abi::cpu_to_le64(pa);
            if (page) ci->dram.virtual_img[i - sec_count] = addr;
            else if (sec.is_umac) ci->dram.umac_img[umac_idx++] = addr;
            else ci->dram.lmac_img[lmac_idx++] = addr;
        }
        static_assert(kMaxFwSections <= kMaxDramEntries);
        usr::KlogLine(*ring).s("iwlwifi: Gen2 LMAC=").u(lmac_idx).s(" UMAC=").u(umac_idx)
                            .s(" paging=").u(paging.size());
        nic_dma_wmb();

        w32(mmio, kCsrIntMask, kCsrIntIniMask);
        if (!chip->is_cnvi) {
            w32(mmio, kCsrLtrLongValAd, kCsrLtrLongVal250Us);
        }

        // Kick Context Info v1 self-load (Linux pcie/ctxt-info.c + trans-gen2.c)
        w64(mmio, kCsrCtxtInfoBa, ctxt_pa);
        write_prph(kPrphUregCpuInitRun, 1u);
    } else {
        // Gen 3 (AX210) & Gen 4 (BE200/Bz): Context Info v2 + PRPH scratch + IML + optional PNVM
        if (!ctxt_va) return false;

        uint32_t total_fw_bytes = 0u;
        for (size_t i = 0u; i < sec_count; ++i) {
            if (!secs[i].data || secs[i].len == 0u) continue;
            total_fw_bytes += align_up(secs[i].len, 64u);
        }
        if (fw.iml_sec.data && fw.iml_sec.len > 0u) {
            total_fw_bytes += align_up(fw.iml_sec.len, 64u);
        }
        if (!fw.pnvm_raw.empty()) {
            total_fw_bytes += align_up(static_cast<uint32_t>(fw.pnvm_raw.size()), 64u);
        }
        if (total_fw_bytes == 0u) return false;

        if (!fw_dma_va || fw_dma_bytes < total_fw_bytes) {
            uint64_t pa = 0u;
            const uintptr_t ptr = nic_dma_alloc(nic, *ring, total_fw_bytes, &pa, kDma32);
            if (!ptr) return false;
            fw_dma_va = reinterpret_cast<uint8_t*>(ptr);
            fw_dma_pa = pa;
            fw_dma_bytes = total_fw_bytes;
        }

        __builtin_memset(ctxt_va, 0, kCtxtAllocSize);

        // Layout inside 16 KiB ctxt_va:
        //   0x0000: CtxtInfoV2
        //   0x1000: PrphInfo + dummy TR/CR tail index arrays (+0x800, +0xC00)
        //   0x2000: PrphScratch (ctrl_cfg + DRAM map)
        auto* ci2 = reinterpret_cast<CtxtInfoV2*>(ctxt_va + 0x0000u);
        auto* scratch = reinterpret_cast<PrphScratch*>(ctxt_va + 0x2000u);
        const uint64_t ci2_pa = ctxt_pa + 0x0000u;
        const uint64_t prph_info_pa = ctxt_pa + 0x1000u;
        const uint64_t scratch_pa = ctxt_pa + 0x2000u;

        auto& sc = scratch->ctrl_cfg;
        sc.version.mac_id = abi::cpu_to_le16(static_cast<uint16_t>(hw_rev));
        sc.version.version = abi::cpu_to_le16(0u);
        sc.version.size = abi::cpu_to_le16(static_cast<uint16_t>(sizeof(PrphScratch) / 4u));

        const uint32_t sc_flags = kPrphScratchRbSize4K |
                                  kPrphScratchMtrMode |
                                  kPrphScratchMtrFormat256B;
        sc.control.control_flags = abi::cpu_to_le32(sc_flags);
        sc.control.control_flags_ext = abi::cpu_to_le32(0u);
        sc.rbd_cfg.free_rbd_addr = abi::cpu_to_le64(rx_bd_pa);

        uint32_t cur_off = 0u;
        uint32_t lmac_idx = 0u;
        uint32_t umac_idx = 0u;
        for (size_t i = 0u; i < sec_count; ++i) {
            if (!secs[i].data || secs[i].len == 0u) continue;
            nic_fast_copy(fw_dma_va + cur_off, secs[i].data, secs[i].len);
            const uint64_t sec_pa = fw_dma_pa + cur_off;
            cur_off += align_up(secs[i].len, 64u);

            if (secs[i].is_umac) {
                if (umac_idx < kMaxDramEntries) {
                    scratch->dram_common.umac_img[umac_idx++] = abi::cpu_to_le64(sec_pa);
                }
            } else {
                if (lmac_idx < kMaxDramEntries) {
                    scratch->dram_common.lmac_img[lmac_idx++] = abi::cpu_to_le64(sec_pa);
                }
            }
        }

        uint64_t iml_pa = 0u;
        uint32_t iml_len = 0u;
        if (fw.iml_sec.data && fw.iml_sec.len > 0u) {
            nic_fast_copy(fw_dma_va + cur_off, fw.iml_sec.data, fw.iml_sec.len);
            iml_pa = fw_dma_pa + cur_off;
            iml_len = fw.iml_sec.len;
            cur_off += align_up(iml_len, 64u);
        }

        if (!fw.pnvm_raw.empty()) {
            const uint32_t pnvm_len = static_cast<uint32_t>(fw.pnvm_raw.size());
            nic_fast_copy(fw_dma_va + cur_off, fw.pnvm_raw.data(), pnvm_len);
            sc.pnvm_cfg.pnvm_base_addr = abi::cpu_to_le64(fw_dma_pa + cur_off);
            sc.pnvm_cfg.pnvm_size = abi::cpu_to_le32(pnvm_len);
            cur_off += align_up(pnvm_len, 64u);
        }

        const uint32_t scratch_size = static_cast<uint32_t>(
            offsetof(PrphScratch, dram_common) + sizeof(CtxtInfoDramNonFseq));

        ci2->prph_info_base_addr = abi::cpu_to_le64(prph_info_pa);
        ci2->prph_scratch_base_addr = abi::cpu_to_le64(scratch_pa);
        ci2->prph_scratch_size = abi::cpu_to_le32(scratch_size);
        ci2->cr_head_idx_arr_base_addr = abi::cpu_to_le64(rx_stts_pa);
        ci2->tr_tail_idx_arr_base_addr = abi::cpu_to_le64(prph_info_pa + 0x800u);
        ci2->cr_tail_idx_arr_base_addr = abi::cpu_to_le64(prph_info_pa + 0xC00u);
        ci2->mtr_base_addr = abi::cpu_to_le64(txq[0].tfd_pa);
        ci2->mcr_base_addr = abi::cpu_to_le64(rx_used_pa);
        ci2->mtr_size = abi::cpu_to_le16(static_cast<uint16_t>(log2_u32(kTxRingCount) - 3u));
        ci2->mcr_size = abi::cpu_to_le16(static_cast<uint16_t>(log2_u32(rx_count)));

        nic_dma_wmb();

        w32(mmio, kCsrIntMask, kCsrIntIniMask);

        // Kick Context Info v2 boot (Linux pcie/ctxt-info-v2.c + trans-gen2.c)
        w64(mmio, kCsrCtxtInfoAddr, ci2_pa);
        if (iml_len > 0u) {
            w64(mmio, kCsrImlDataAddr, iml_pa);
            w32(mmio, kCsrImlSizeAddr, iml_len);
        }
        set_bits(mmio, kCsrCtxtInfoBootCtrl, kCsrAutoFuncBootEna);

        if (chip->trans == TransGen::kGen3 && !chip->is_cnvi) {
            w32(mmio, kCsrLtrLongValAd, kCsrLtrLongVal250Us);
        }

        if (is_gen4(chip)) {
            w32(mmio, kCsrFuncScratch, kCsrFuncScratchInitVal);
            set_bits(mmio, kCsrGpCntrl, kCsrGpRomStart);
        } else {
            write_prph(kPrphUregCpuInitRun + kPrphUmacOffsetGen3, 1u);
        }
    }

    // Wait up to 1000ms for ALIVE interrupt or ALIVE RX notification
    for (uint32_t ms = 0u; ms < 1000u; ++ms) {
        const uint32_t inta = r32(mmio, kCsrInt);
        if (is_hw_error_val(inta)) return false;

        if ((inta & (kCsrIntBitSwErr | kCsrIntBitHwErr)) != 0u) {
            usr::KlogLine(*ring).s("iwlwifi: boot error INT=").x(inta, 8);
            w32(mmio, kCsrInt, inta);
            return false;
        }

        if (!chip->uses_split_init() && (inta & kCsrIntBitAlive) != 0u) {
            w32(mmio, kCsrInt, kCsrIntBitAlive);
            fw_alive = true;
            break;
        }

        while (rx_has_pending()) {
            RxPacket pkt{};
            if (!pop_rx(pkt)) break;
            if (pkt.group_id == 0u && pkt.cmd_id == kAliveCmdId) {
                fw_alive = true;
            }
            if (on_notif) on_notif(on_notif_ctx, pkt);
            repost_rx(pkt.slot);
            if (fw_alive) break;
        }
        if (fw_alive) break;

        if (inta != 0u) {
            w32(mmio, kCsrInt, inta);
        }
        if (chip->uses_split_init()) usr::sleep_ms(*ring, 1);
        else delay_us(1000u);
    }

    if (!fw_alive) {
        usr::KlogLine(*ring).s("iwlwifi: boot timeout INT=").x(r32(mmio, kCsrInt), 8)
                            .s(" GP=").x(r32(mmio, kCsrGpCntrl), 8);
        return false;
    }

    // Post-ALIVE transport activation
    if (!is_gen2_plus(chip)) {
        init_gen1_scd(*this);
    } else {
        // Firmware initialized RFH/TFH; post initial RX free buffers now
        nic_dma_wmb();
        write_rx_wptr_hw(mmio, chip, rx_write & ~7u);

        // Notify firmware if PNVM payload is staged in PRPH scratch
        if (is_gen3_plus(chip) && !fw.pnvm_raw.empty()) {
            if (is_gen4(chip)) {
                w32(mmio, kCsrDoorbellVector, kPrphUregDoorbellPnvm);
            } else {
                write_prph(kPrphUregDoorbellIsr6 + kPrphUmacOffsetGen3, kPrphUregDoorbellPnvm);
            }
        }
    }

    return true;
}

// =========================================================================
// Synchronous Host Command Submission
// =========================================================================

bool IwlTrans::send_cmd(uint16_t cmd_id, const void* data, uint32_t len,
                        uint8_t* resp_out, uint32_t* resp_len_out, uint32_t timeout_ms, bool async) {
    if (!mmio || !txq[0].tfd_va || !txq[0].bufs_va) {
        ++cmd_err;
        return false;
    }
    // A timed-out command still owns its descriptor. Do not keep blocking
    // the shared network service on every remaining channel of a scan.
    if (cmd_stalled) return false;

    if (watch_fw && !fw_alive) {
        ++cmd_err;
        return false;
    }
    const uint8_t group_id = static_cast<uint8_t>((cmd_id >> 8) & 0xFFu);
    const uint8_t opcode = static_cast<uint8_t>(cmd_id & 0xFFu);
    const bool use_wide = wide_cmd || group_id != 0u;
    const uint32_t hdr_size = use_wide ? 8u : 4u;

    if (len > 0u && !data) {
        ++cmd_err;
        return false;
    }
    const uint32_t stride = txq[0].stride;
    if (len > stride - hdr_size || (chip->uses_split_init() && len + hdr_size >= k8265BufferSize)) {
        ++cmd_err;
        return false;
    }

    TxQueue& q = txq[0];
    const bool tfh = uses_tfh(chip);
    // AX200 consumes an 8-bit producer sequence even when the DMA
    // descriptor window is smaller. Only the in-memory index wraps at 64.
    const uint32_t hw_ring_size = chip->is_ax200() ? 256u : (tfh ? kTxRingCount : kGen1HwTfdCount);
    const uint32_t hw_idx = q.write_ptr & (hw_ring_size - 1u);
    const uint32_t buf_idx = hw_idx & (kTxRingCount - 1u);
    const uint16_t seq = static_cast<uint16_t>(((q.hw_qid & 0x1Fu) << 8) | (hw_idx & 0xFFu));
    q.seq = seq;

    uint8_t* buf = q.bufs_va + buf_idx * stride;
    const uint64_t buf_pa = q.bufs_pa + static_cast<uint64_t>(buf_idx) * stride;

    if (use_wide) {
        buf[0] = opcode;
        buf[1] = chip->is_ax200() && !group_id ? 1u : group_id;
        abi::wr_le16(buf + 2, seq);
        abi::wr_le16(buf + 4, static_cast<uint16_t>(len));
        buf[6] = 0u;
        buf[7] = 0u;
    } else {
        buf[0] = opcode;
        buf[1] = 0u;
        abi::wr_le16(buf + 2, seq);
    }
    if (len > 0u) {
        nic_fast_copy(buf + hdr_size, data, len);
    }
    const uint32_t total_len = hdr_size + len;

    if (tfh) {
        auto* tfd = reinterpret_cast<TfhTfd*>(q.tfd_va + buf_idx * sizeof(TfhTfd));
        __builtin_memset(tfd, 0, sizeof(*tfd));
        abi::wr_le16(tfd->tbs[0].tb_len, static_cast<uint16_t>(total_len));
        abi::wr_le64(tfd->tbs[0].addr, buf_pa);
        tfd->num_tbs = abi::cpu_to_le16(1u);
    } else {
        auto* tfd = reinterpret_cast<Gen1Tfd*>(q.tfd_va + hw_idx * sizeof(Gen1Tfd));
        __builtin_memset(tfd, 0, sizeof(*tfd));
        abi::wr_le32(tfd->tbs[0].lo, static_cast<uint32_t>(buf_pa & 0xFFFFFFFFULL));
        const uint16_t hi_n_len = static_cast<uint16_t>(
            ((total_len & 0xFFFu) << 4) | static_cast<uint32_t>((buf_pa >> 32) & 0xFu));
        abi::wr_le16(tfd->tbs[0].hi_n_len, hi_n_len);
        tfd->num_tbs = 1u;
    }

    if (!async) {
        waiting_cmd = true;
        wait_seq = seq;
        cmd_replied = false;
        cmd_resp_len = 0u;
    }

    nic_dma_wmb();
    q.write_ptr = (hw_idx + 1u) & (hw_ring_size - 1u);
    write_tx_wptr_hw(mmio, chip, q.hw_qid, q.write_ptr);

    // Asynchronous replies are reclaimed by the normal notification handler.
    if (async) return true;
    const uint32_t max_iters = (timeout_ms == 0u) ? 1u : (timeout_ms * 10u);
    for (uint32_t iter = 0u; iter < max_iters; ++iter) {
        while (rx_has_pending()) {
            RxPacket pkt{};
            if (!pop_rx(pkt)) break;

            const bool is_reply = ((pkt.seq & 0x8000u) == 0u) && ((pkt.seq & 0x7FFFu) == wait_seq);
            if (is_reply) {
                const uint32_t copy_n = (pkt.payload_len > kCmdMaxPayload)
                                            ? kCmdMaxPayload
                                            : pkt.payload_len;
                if (copy_n > 0u && pkt.payload) {
                    nic_fast_copy(cmd_resp, pkt.payload, copy_n);
                }
                cmd_resp_len = copy_n;
                cmd_replied = true;
                q.read_ptr = q.write_ptr;
            } else if (on_notif) {
                on_notif(on_notif_ctx, pkt);
            }

            repost_rx(pkt.slot);
            if (cmd_replied) break;
        }
        if (cmd_replied) break;

        ack_irq();
        if (watch_fw && !fw_alive) {
            waiting_cmd = false;
            ++cmd_err;
            return false;
        }
        delay_us(100u);
    }

    waiting_cmd = false;
    // DVM embeds the pairwise key in ADD_STA. A timeout leaves DMA ownership
    // with firmware until stop, so clear that slot during teardown instead.
    constexpr uint8_t kDvmAddSta = 0x18;
    if (cmd_id == kCmdAddStaKey || (chip->is_6300() && cmd_id == kDvmAddSta && cmd_replied))
        __builtin_memset(buf + hdr_size, 0, len);

    if (cmd_replied) {
        ++cmd_ok;
        if (resp_out && resp_len_out) {
            const uint32_t cap = *resp_len_out;
            const uint32_t copy_n = (cap > 0u && cmd_resp_len > cap) ? cap : cmd_resp_len;
            if (copy_n > 0u) {
                nic_fast_copy(resp_out, cmd_resp, copy_n);
            }
            *resp_len_out = copy_n;
        } else if (resp_len_out) {
            *resp_len_out = cmd_resp_len;
        }
        return true;
    }

    if (chip->is_8265() || chip->mvm_aggregation) {
        usr::KlogLine(*ring).s("iwlwifi: command timeout ").x(cmd_id, 4);
    }
    if (chip->is_ax200()) cmd_stalled = true;
    ++cmd_err;
    return false;
}

// =========================================================================
// Data / Management TX Frame Submission & Reclaim
// =========================================================================

// Unlike MVM, DVM expects the host to configure the scheduler directly.
// Queue 10 is dedicated to station 0, TID 0, best-effort FIFO 1.
bool IwlTrans::configure_dvm_txq(uint16_t ssn, unsigned window, bool force) {
    auto& q = txq[2];
    if (!chip->is_6300() || !fw_alive || q.hw_qid != 10 || !q.tfd_va ||
        window > kTxRingCount - 4 || (!force && q.read_ptr != q.write_ptr) || !grab_nic_access()) return false;
    constexpr uint32_t kScdBase = 0xA02C00u;
    constexpr uint32_t kChain = kScdBase + 0xe8, kInterrupt = kScdBase + 0x108, kAggregate = kScdBase + 0x248;
    const uint32_t id = q.hw_qid, mask = 1u << id;
    const uint32_t base = read_prph(kScdBase);
    if (is_hw_error_val(base) || !base) return false;
    const uint32_t status = kPrphScdQueueStatusBase + 4u * id;
    write_prph(status, 1u << 19); // Stop scheduling before changing the mapping.
    if (window) {
        // Two packed RA/TID entries per word. Preserve the neighbouring queue.
        const uint32_t entry = base + 0x7e0u + 2u * id;
        w32(mmio, kHbusTargMemRaddr, entry);
        const uint32_t pair = r32(mmio, kHbusTargMemRdat);
        w32(mmio, kHbusTargMemWaddr, entry);
        w32(mmio, kHbusTargMemWdat, pair & 0xffff0000u);
        write_prph(kChain, read_prph(kChain) | mask);
        write_prph(kAggregate, read_prph(kAggregate) | mask);
        w32(mmio, kHbusTargMemWaddr, base + 0x600u + id * 8u);
        w32(mmio, kHbusTargMemWdat, 0);
        w32(mmio, kHbusTargMemWdat, (window << 16) | window);
    } else {
        write_prph(kAggregate, read_prph(kAggregate) & ~mask);
        write_prph(kChain, read_prph(kChain) & ~mask);
        q.clear_all_tx_keys();
    }
    q.write_ptr = q.read_ptr = ssn & 255u;
    write_tx_wptr_hw(mmio, chip, id, q.write_ptr);
    write_prph(kPrphScdQueueRdptrBase + 4u * id, ssn & 4095u);
    set_bits(mmio, 0x1e98u, 2u); // FH scheduler retry
    const uint32_t enabled = read_prph(kPrphScdEnCtrl);
    write_prph(kPrphScdEnCtrl, window ? enabled | mask : enabled & ~mask);
    const uint32_t interrupts = read_prph(kInterrupt);
    write_prph(kInterrupt, window ? interrupts | mask : interrupts & ~mask);
    write_prph(status, window ? 0x00ff0019u : 0x00ff0011u);
    return true;
}

void IwlTrans::reclaim_tx(uint32_t txq_idx, uint16_t seq_or_idx) {
    if (txq_idx == 0xFFFFFFFFu) {
        const uint32_t qid = (static_cast<uint32_t>(seq_or_idx) >> 8) & 0x1Fu;
        if (txq[2].tfd_va && (txq[2].hw_qid & 0x1Fu) == qid) {
            txq_idx = 2u;
        } else if (txq[1].tfd_va && (txq[1].hw_qid & 0x1Fu) == qid) {
            txq_idx = 1u;
        } else {
            return;
        }
    }
    if (txq_idx < 1u || txq_idx >= 3u) return;

    TxQueue& q = txq[txq_idx];
    if (!q.tfd_va) return;

    const uint32_t hw_ring_size = chip->is_ax200() ? 256u : (uses_tfh(chip) ? kTxRingCount : kGen1HwTfdCount);
    const uint32_t ring_mask = hw_ring_size - 1u;
    const uint32_t pending = (q.write_ptr - q.read_ptr) & ring_mask;
    if (pending == 0u) return;

    const uint32_t completed_idx = static_cast<uint32_t>(seq_or_idx & 0xFFu) & ring_mask;
    const uint32_t dist = (completed_idx - q.read_ptr) & ring_mask;
    if (dist < pending) {
        if ((chip->is_6300() || (chip->uses_split_init() && chip->mvm_aggregation)) && txq_idx == 1)
            for (unsigned i = 0; i <= dist; ++i) q.clear_tx_key(q.read_ptr + i);
        q.read_ptr = (completed_idx + 1u) & ring_mask;
    }
}

bool IwlTrans::send_tx_frame(const void* tx_hdr, uint32_t hdr_len,
                             const uint8_t* frame80211, uint32_t frame_len,
                             uint32_t txq_idx) {
    if (!mmio || !tx_hdr || hdr_len == 0u || !frame80211 || frame_len == 0u) return false;
    if (txq_idx != 1u && txq_idx != 2u) {
        txq_idx = 1u;
    }
    if (watch_fw && !fw_alive) return false;
    if (txq_idx == 2u && (!txq[2].tfd_va || !txq[2].bufs_va)) {
        txq_idx = 1u;
    }

    TxQueue& q = txq[txq_idx];
    if (!q.tfd_va || !q.bufs_va) return false;

    const uint32_t stride = q.stride;
    if (hdr_len > stride - 4u || frame_len > stride - 4u - hdr_len) return false;

    const bool tfh = uses_tfh(chip);
    const uint32_t hw_ring_size = chip->is_ax200() ? 256u : (tfh ? kTxRingCount : kGen1HwTfdCount);
    const uint32_t ring_mask = hw_ring_size - 1u;
    constexpr uint32_t kMaxInFlight = kTxRingCount - 4u;

    auto ring_full = [&]() -> bool {
        return ((q.write_ptr - q.read_ptr) & ring_mask) >= kMaxInFlight;
    };

    // DVM RX carries both data and completions. Never drain it from a nested
    // transmit call, where there is no consumer for received data frames.
    if (chip->is_6300() && ring_full()) return false;
    if (ring_full()) {
        // Sync Gen 1 HW read_ptr and drain pending RX notifications (TX_CMD completions)
        // for up to 2ms before dropping cleanly instead of overwriting an in-flight TFD.
        for (uint32_t tries = 0u; tries < 20u && ring_full(); ++tries) {
            tx_poll();
            for (uint32_t drained = 0u; drained < 16u && rx_has_pending(); ++drained) {
                RxPacket pkt{};
                if (!pop_rx(pkt)) break;
                if (on_notif) on_notif(on_notif_ctx, pkt);
                repost_rx(pkt.slot);
            }
            if (!ring_full()) break;
            delay_us(100u);
        }
        if (ring_full()) return false;
    }

    const uint32_t hw_idx = q.write_ptr & ring_mask;
    const uint32_t buf_idx = hw_idx & (kTxRingCount - 1u);

    // AX200 data descriptors and byte counts wrap at 256. The independent
    // payload pool still wraps at 64, protected by the existing in-flight cap.
    const uint32_t desc_idx = chip->is_ax200() && txq_idx == 2 ? hw_idx : buf_idx;
    uint8_t* buf = q.bufs_va + buf_idx * stride;
    const uint64_t buf_pa = q.bufs_pa + static_cast<uint64_t>(buf_idx) * stride;

    // Prepend 4-byte iwl_cmd_header: cmd=TX_CMD (0x1C), flags/group=0, le16 sequence
    // Matches Linux QUEUE_TO_SEQ(txq->id) | INDEX_TO_SEQ(idx) in fw/api/cmdhdr.h
    const uint16_t seq = static_cast<uint16_t>(((q.hw_qid & 0x1Fu) << 8) | (hw_idx & 0xFFu));
    buf[0] = kTxCmdOpcode;
    buf[1] = 0x00u;
    abi::wr_le16(buf + 2, seq);

    nic_fast_copy(buf + 4u, tx_hdr, hdr_len);
    const bool qos = chip->is_ax200() && txq_idx == 2 && hdr_len == 20 && frame_len > 26 &&
                     (abi::rd_le16(buf + 6) & 0x6000);
    const uint32_t pad = qos && (abi::rd_le16(buf + 6) & 0x2000) ? 2 : 0;
    if (frame_len + pad > stride - 4u - hdr_len) return false;
    if (pad) {
        nic_fast_copy(buf + 4u + hdr_len, frame80211, 26);
        abi::wr_le16(buf + 4u + hdr_len + 26, 0);
        nic_fast_copy(buf + 4u + hdr_len + 28, frame80211 + 26, frame_len - 26);
    } else nic_fast_copy(buf + 4u + hdr_len, frame80211, frame_len);
    const uint32_t total_len = 4u + hdr_len + frame_len + pad;

    // On 4965 / DVM / Gen 1 MVM (7000/8000/9000), set tx_cmd dram_lsb_ptr/dram_msb_ptr
    // to point to the 4-byte scratch field at offsetof(tx_cmd, scratch) = 8 inside TB0.
    if (!tfh && chip && chip->family != Family::kIwl3945 && hdr_len == 56u) {
        const uint64_t scratch_pa = buf_pa + 4u + 8u;
        abi::wr_le32(buf + 4u + 44u, static_cast<uint32_t>(scratch_pa & 0xFFFFFFFFULL));
        buf[4u + 48u] = static_cast<uint8_t>((scratch_pa >> 32) & 0x0Fu);
    }

    if (tfh) {
        // Gen 2/3/4 TFH: TB0 = IWL_FIRST_TB_SIZE (20B: 4B cmd_hdr + 16B through dram_info),
        // AX200 QoS splits the payload into TB2. TB1 ends at the padded MAC header.
        auto* tfd = reinterpret_cast<TfhTfd*>(q.tfd_va + desc_idx * sizeof(TfhTfd));
        __builtin_memset(tfd, 0, sizeof(*tfd));
        if (total_len > kIwlFirstTbSize) {
            abi::wr_le16(tfd->tbs[0].tb_len, static_cast<uint16_t>(kIwlFirstTbSize));
            abi::wr_le64(tfd->tbs[0].addr, buf_pa);
            abi::wr_le16(tfd->tbs[1].tb_len, static_cast<uint16_t>(total_len - kIwlFirstTbSize));
            abi::wr_le64(tfd->tbs[1].addr, buf_pa + kIwlFirstTbSize);
            tfd->num_tbs = abi::cpu_to_le16(2u);
            if (qos) {
                const uint32_t off = 4u + hdr_len + 26 + pad;
                abi::wr_le16(tfd->tbs[1].tb_len, off - kIwlFirstTbSize);
                abi::wr_le16(tfd->tbs[2].tb_len, frame_len - 26);
                abi::wr_le64(tfd->tbs[2].addr, buf_pa + off);
                tfd->num_tbs = abi::cpu_to_le16(3u);
            }
        } else {
            abi::wr_le16(tfd->tbs[0].tb_len, static_cast<uint16_t>(total_len));
            abi::wr_le64(tfd->tbs[0].addr, buf_pa);
            tfd->num_tbs = abi::cpu_to_le16(1u);
        }
    } else {
        auto* tfd = reinterpret_cast<Gen1Tfd*>(q.tfd_va + hw_idx * sizeof(Gen1Tfd));
        __builtin_memset(tfd, 0, sizeof(*tfd));

        auto set_gen1_tb = [&](uint8_t tb_idx, uint64_t addr, uint32_t len) {
            abi::wr_le32(tfd->tbs[tb_idx].lo, static_cast<uint32_t>(addr & 0xFFFFFFFFULL));
            const uint16_t hi_n_len = static_cast<uint16_t>(
                ((len & 0x0FFFu) << 4) | static_cast<uint32_t>((addr >> 32) & 0x0Fu));
            abi::wr_le16(tfd->tbs[tb_idx].hi_n_len, hi_n_len);
        };

        if (chip->uses_split_init()) {
            // Gen 1 MVM fetches the scratch area first, then the rest of the
            // command and MAC header, followed by the payload.
            if (frame_len < 2 || hdr_len != 56u) return false;
            const uint32_t mac_len = wifi::ieee80211_hdr_len(abi::rd_le16(frame80211));
            if (mac_len > frame_len) return false;
            const uint32_t padded = align_up(mac_len, 4u);
            if (total_len + padded - mac_len > stride) return false;
            if (padded != mac_len) {
                __builtin_memset(buf + 60 + mac_len, 0, padded - mac_len);
                nic_fast_copy(buf + 60 + padded, frame80211 + mac_len, frame_len - mac_len);
                abi::wr_le16(buf + 6, 1u << 13);
            }
            set_gen1_tb(0, buf_pa, 16);
            set_gen1_tb(1, buf_pa + 16, 44 + padded);
            tfd->num_tbs = 2;
            if (frame_len > mac_len) {
                // Each Gen 1 transfer buffer has a 12-bit byte count. Split
                // large A-MSDUs at a page boundary without splitting the MPDU.
                const uint32_t offset = 60 + padded;
                const uint32_t payload = frame_len - mac_len;
                const uint32_t first = payload > 4095 ? 4096 - offset : payload;
                set_gen1_tb(2, buf_pa + offset, first);
                tfd->num_tbs = 3;
                if (payload > first) {
                    if (payload - first > 4095) return false;
                    set_gen1_tb(3, buf_pa + 4096, payload - first);
                    tfd->num_tbs = 4;
                }
            }
        } else if (chip && chip->family == Family::kIwl3945) {
            // 3945: TB0 = 4B cmd_hdr + il3945_tx_cmd + dword-aligned MAC header, TB1 = payload
            // (Linux iwlegacy/3945-mac.c il3945_tx_skb).
            uint32_t first_len = total_len;
            if (frame_len >= 2u) {
                const uint32_t mac_hdr = static_cast<uint32_t>(
                    wifi::ieee80211_hdr_len(abi::rd_le16(frame80211)));
                const uint32_t aligned_hdr = (mac_hdr + 3u) & ~3u;
                if (4u + hdr_len + aligned_hdr < total_len) {
                    first_len = 4u + hdr_len + aligned_hdr;
                }
            }
            if (first_len < total_len) {
                set_gen1_tb(0u, buf_pa, first_len);
                set_gen1_tb(1u, buf_pa + first_len, total_len - first_len);
                tfd->num_tbs = 2u;
            } else {
                set_gen1_tb(0u, buf_pa, total_len);
                tfd->num_tbs = 1u;
            }
        } else if (total_len > kIwlFirstTbSize) {
            // 4965 / DVM / Gen 1 MVM: TB0 = IWL_FIRST_TB_SIZE (20B), TB1 = rest (Linux pcie/tx.c).
            set_gen1_tb(0u, buf_pa, kIwlFirstTbSize);
            set_gen1_tb(1u, buf_pa + kIwlFirstTbSize, total_len - kIwlFirstTbSize);
            tfd->num_tbs = 2u;
        } else {
            set_gen1_tb(0u, buf_pa, total_len);
            tfd->num_tbs = 1u;
        }
    }

    // Update SCD byte-count table (select bc_tbl2_va for Gen 2+ txq[2], else bc_tbl_va)
    uint8_t* bc_va = (txq_idx == 2u && bc_tbl2_va) ? bc_tbl2_va : bc_tbl_va;
    if (bc_va) {
        const uint32_t bc = chip->is_ax200() ? frame_len : frame_len + 4u;
        if (is_gen3_plus(chip)) {
            const uint16_t ent = static_cast<uint16_t>(bc & 0x3FFFu);
            abi::wr_le16(bc_va + hw_idx * 2u, ent);
        } else if (is_gen2_plus(chip)) {
            const uint16_t dwords = static_cast<uint16_t>(((bc + 3u) >> 2) & 0x0FFFu);
            abi::wr_le16(bc_va + desc_idx * 2u, dwords);
        } else {
            const uint32_t q_base = q.hw_qid * kGen1BcEntriesPerQueue;
            // DVM supplies the unpadded on-air length in its TX command.
            uint32_t gen1_bc = (chip->is_6300() ? abi::rd_le16(buf + 4) : frame_len) + 8u; // 4B FCS + 4B delimiter
            if ((chip->is_6300() || (chip->uses_split_init() && chip->mvm_aggregation && hdr_len == 56u)) &&
                buf[4 + 17] == kTxSecCcmp)
                gen1_bc += 8u; // Firmware appends the MIC.
            if (chip && chip->family == Family::kMvm) {
                gen1_bc = (gen1_bc + 3u) >> 2; // 7000/8000/9000 use dwords
            }
            uint16_t ent = static_cast<uint16_t>(gen1_bc & 0x0FFFu);
            if (chip && (chip->family == Family::kMvm || chip->family == Family::kDvm) &&
                hdr_len == 56u) {
                const uint8_t sta_id = buf[4u + 16u];
                ent = static_cast<uint16_t>(ent | ((static_cast<uint16_t>(sta_id) & 0x0Fu) << 12));
            }
            abi::wr_le16(bc_va + (q_base + hw_idx) * 2u, ent);
            if (hw_idx < 64u) {
                abi::wr_le16(bc_va + (q_base + kGen1HwTfdCount + hw_idx) * 2u, ent);
            }
        }
    }

    nic_dma_wmb();
    q.write_ptr = (hw_idx + 1u) & ring_mask;
    q.seq = seq;
    // Publish a batch of aggregate descriptors together at net-srv's TX kick.
    if (!((chip->uses_split_init() || chip->is_6300()) && txq_idx == 2u)) write_tx_wptr_hw(mmio, chip, q.hw_qid, q.write_ptr);
    ++tx_pkts;
    return true;
}

// =========================================================================
// RX Ring Polling, Packet Decoding, Reposting & IRQ Handling
// =========================================================================

bool IwlTrans::rx_has_pending() {
    if (!rx_stts_va || !rx_bufs_va) return false;
    return (read_closed_rb_idx(rx_stts_va) & (rx_count - 1u)) != (rx_read & (rx_count - 1u));
}

bool IwlTrans::pop_rx(RxPacket& out) {
    if (!rx_has_pending()) return false;

    const uint32_t ring_idx = rx_read & (rx_count - 1u);
    nic_dma_rmb();

    uint32_t slot = ring_idx;
    if (is_gen2_plus(chip) && rx_used_va) {
        uint16_t vid = 0u;
        if (is_gen4(chip)) {
            const auto* cd = reinterpret_cast<const RxCompDescBz*>(
                rx_used_va + ring_idx * sizeof(RxCompDescBz));
            vid = abi::le16_to_cpu(cd->rbid);
        } else if (is_gen3_plus(chip)) {
            const auto* cd = reinterpret_cast<const RxCompDescAx210*>(
                rx_used_va + ring_idx * sizeof(RxCompDescAx210));
            vid = abi::le16_to_cpu(cd->rbid);
        } else {
            vid = static_cast<uint16_t>(abi::rd_le32(rx_used_va + ring_idx * 4u) & 0x0FFFu);
        }
        if (vid >= 1u && vid <= rx_count) {
            slot = static_cast<uint32_t>(vid - 1u);
        }
    }

    const uint8_t* pkt = rx_bufs_va + slot * kRxBufSize + rx_offset;
    const uint32_t available = kRxBufSize - rx_offset;
    const uint32_t len_n_flags = abi::rd_le32(pkt);
    const uint32_t frame_len = len_n_flags & kFhRscsrFrameSizeMask;
    const uint32_t next = rx_offset + align_up(frame_len + 4u, 64u);
    rx_offset = 0;
    rx_packed_slot = 0xFFFFFFFFu;
    // FH can pack several notifications into one RBD. Keep hardware ownership
    // withheld until the consumer has finished with the final payload.
    if ((chip->is_8265() || chip->mvm_aggregation) && frame_len >= 4u && next + 8u <= kRxBufSize) {
        const uint32_t len = abi::rd_le32(rx_bufs_va + slot * kRxBufSize + next) & kFhRscsrFrameSizeMask;
        if (len >= 4u && next + 4u + len <= kRxBufSize) {
            rx_offset = next;
            rx_packed_slot = slot;
        }
    }
    rx_in_use[slot >> 6] |= 1ULL << (slot & 63u);
    if (!rx_offset) rx_read = (ring_idx + 1u) & (rx_count - 1u);
    if (len_n_flags == kFhRscsrFrameInvalid || frame_len < 4u || frame_len + 4u > available) {
        repost_rx(slot);
        return false;
    }

    // All IWL RX packets carry a 4-byte iwl_cmd_header right after len_n_flags:
    //   pkt[4] = cmd_id, pkt[5] = group_id (0 on legacy/non-wide), pkt[6..7] = le16 seq
    out.cmd_id = pkt[4];
    out.group_id = pkt[5];
    out.seq = abi::rd_le16(pkt + 6);
    out.payload = pkt + 8;
    out.payload_len = frame_len - 4u;
    out.slot = slot;
    ++rx_pkts;
    return true;
}

void IwlTrans::repost_rx(uint32_t slot) {
    if (slot >= rx_count || !rx_bd_va || !rx_bufs_va) return;
    if (rx_offset && slot == rx_packed_slot) return;
    const uint64_t bit = 1ULL << (slot & 63u);
    if (!(rx_in_use[slot >> 6] & bit)) return;
    rx_in_use[slot >> 6] &= ~bit;

    const uint64_t buf_pa = rx_bufs_pa + static_cast<uint64_t>(slot) * kRxBufSize;
    if (chip->is_8265() || chip->mvm_aggregation) __builtin_memset(rx_bufs_va + slot * kRxBufSize, 0, kRxBufSize);
    else abi::wr_le32(rx_bufs_va + slot * kRxBufSize, kFhRscsrFrameInvalid);

    const uint32_t bd_idx = rx_write & (rx_count - 1u);
    if (is_gen3_plus(chip)) {
        auto* desc = reinterpret_cast<RxTransferDesc*>(rx_bd_va + bd_idx * sizeof(RxTransferDesc));
        desc->rbid = abi::cpu_to_le16(static_cast<uint16_t>(slot + 1u));
        desc->reserved[0] = 0u;
        desc->reserved[1] = 0u;
        desc->reserved[2] = 0u;
        desc->addr = abi::cpu_to_le64(buf_pa);
    } else if (is_gen2_plus(chip)) {
        abi::wr_le64(rx_bd_va + bd_idx * 8u, buf_pa | static_cast<uint64_t>(slot + 1u));
    } else {
        abi::wr_le32(rx_bd_va + slot * 4u, static_cast<uint32_t>(buf_pa >> 8));
    }

    nic_dma_wmb();

    const uint32_t prev_actual = rx_write & ~7u;
    rx_write = (rx_write + 1u) & (rx_count - 1u);
    const uint32_t new_actual = rx_write & ~7u;
    if (new_actual != prev_actual) {
        write_rx_wptr_hw(mmio, chip, new_actual);
    }
}

void IwlTrans::ack_irq() {
    if (!mmio) return;

    const uint32_t inta = r32(mmio, kCsrInt);
    const uint32_t fh = r32(mmio, kCsrFhIntStatus);
    if (inta != 0u && !is_hw_error_val(inta)) {
        w32(mmio, kCsrInt, inta);
        ++irq_count;
        // Stop queue submissions immediately. The station timer owns restart.
        if (fw_alive && (inta & (kCsrIntBitSwErr | kCsrIntBitHwErr)) && watch_fw) {
            fw_alive = false;
            usr::KlogLine(*ring).s("iwlwifi: ").s(chip->name).s(" firmware error ").x(inta);
        }
    }
    if (fh != 0u && !is_hw_error_val(fh)) {
        w32(mmio, kCsrFhIntStatus, fh);
    }
}

void IwlTrans::tx_poll() {
    if (!mmio || !fw_alive) return;

    if (!is_gen2_plus(chip) && !chip->uses_split_init() && !chip->is_6300() && txq[1].read_ptr != txq[1].write_ptr) {
        const uint32_t rd = read_prph(kPrphScdQueueRdptrBase + 4u * txq[1].hw_qid);
        if (!is_hw_error_val(rd)) {
            txq[1].read_ptr = rd & (kGen1HwTfdCount - 1u);
        }
    }

    const uint32_t inta = r32(mmio, kCsrInt);
    if (!is_hw_error_val(inta)) {
        const uint32_t tx_bits = inta & (kCsrIntBitFhTx | kCsrIntBitScd);
        if (tx_bits != 0u) {
            w32(mmio, kCsrInt, tx_bits);
            ++irq_count;
        }
    }
}

bool IwlTrans::stop() {
    bool stopped = false;
    if (mmio) {
        w32(mmio, kCsrIntMask, 0u);

        if (is_gen3_plus(chip)) {
            write_prph(kPrphRfhRxfDmaCfgAx210 + kPrphUmacOffsetGen3, 0u);
            for (uint32_t t = 0u; t < 1000u; t += 20u) {
                const uint32_t st = read_prph(kPrphRfhGenStatusAx210 + kPrphUmacOffsetGen3);
                if (is_hw_error_val(st) || (st & kRfhRxfDmaIdle) != 0u) break;
                delay_us(20u);
            }
        } else if (is_gen2_plus(chip)) {
            write_prph(kPrphRfhRxfDmaCfg, 0u);
            for (uint32_t t = 0u; t < 1000u; t += 20u) {
                const uint32_t st = read_prph(kPrphRfhGenStatus);
                if (is_hw_error_val(st) || (st & kRfhRxfDmaIdle) != 0u) break;
                delay_us(20u);
            }
        } else if (grab_nic_access()) {
            // Stop Gen 1 RX and TX FH DMA channels
            w32(mmio, kFhMemRcsrChnl0Cfg, 0u);
            poll_bit(mmio, kFhMemRssrRxStatusWptr, kFhRssrChnl0Idle, kFhRssrChnl0Idle, 1000u);
            for (uint32_t ch = 0u; ch < 8u; ++ch) {
                w32(mmio, kFhTcsrChnlTxCfgBase + ch * 0x20u, 0u);
            }
            poll_bit(mmio, kFhTssrTxStatusReg, 0x00FF0000u, 0x00FF0000u, 1000u);
            release_nic_access();
        }

        stopped = apm_stop();
    }

    if (stopped && chip && chip->is_6300()) {
        for (auto& q : txq)
            if (q.bufs_va) __builtin_memset(q.bufs_va, 0, kTxRingCount * q.stride);
    }
    free_rings();
    waiting_cmd = false;
    cmd_replied = false;
    cmd_resp_len = 0u;
    fw_alive = false;
    return stopped;
}

} // namespace net::iwl
