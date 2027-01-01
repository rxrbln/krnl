// IEEE 1394 OHCI 1.1 PCI host controller driver (AT/AR async, Self-ID, Physical DMA)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "ohci/ohci.h"
#include "common/dma_mem.h"

namespace firewire {
namespace {

// OHCI 1.1 Register Offsets (imported from firewire/ohci/ohci.h)
using ohci_reg::kVersion;
using ohci_reg::kAtRetries;
using ohci_reg::kConfigRomHdr;
using ohci_reg::kBusId;
using ohci_reg::kBusOptions;
using ohci_reg::kGuidHi;
using ohci_reg::kGuidLo;
using ohci_reg::kConfigRomMap;
using ohci_reg::kHcControlSet;
using ohci_reg::kHcControlClear;
using ohci_reg::kSelfIdBuffer;
using ohci_reg::kSelfIdCount;
using ohci_reg::kIrMultiChanMaskHiC;
using ohci_reg::kIrMultiChanMaskLoC;
using ohci_reg::kIntEventSet;
using ohci_reg::kIntEventClear;
using ohci_reg::kIntMaskSet;
using ohci_reg::kIntMaskClear;
using ohci_reg::kLinkControlSet;
using ohci_reg::kNodeId;
using ohci_reg::kPhyControl;
using ohci_reg::kAsyncReqFilterHiSet;
using ohci_reg::kAsyncReqFilterLoSet;
using ohci_reg::kPhyReqFilterHiSet;
using ohci_reg::kPhyReqFilterLoSet;
using ohci_reg::kPhyUpperBound;

// Local aliases for concise register access
constexpr uintptr_t kRegVersion             = kVersion;
constexpr uintptr_t kRegAtRetries           = kAtRetries;
constexpr uintptr_t kRegConfigRomHdr        = kConfigRomHdr;
constexpr uintptr_t kRegBusId               = kBusId;
constexpr uintptr_t kRegBusOptions          = kBusOptions;
constexpr uintptr_t kRegGuidHi              = kGuidHi;
constexpr uintptr_t kRegGuidLo              = kGuidLo;
constexpr uintptr_t kRegConfigRomMap        = kConfigRomMap;
constexpr uintptr_t kRegHcControlSet        = kHcControlSet;
constexpr uintptr_t kRegHcControlClear      = kHcControlClear;
constexpr uintptr_t kRegSelfIdBuffer        = kSelfIdBuffer;
constexpr uintptr_t kRegSelfIdCount         = kSelfIdCount;
constexpr uintptr_t kRegIrMultiChanMaskHiC  = kIrMultiChanMaskHiC;
constexpr uintptr_t kRegIrMultiChanMaskLoC  = kIrMultiChanMaskLoC;
constexpr uintptr_t kRegIntEventSet         = kIntEventSet;
constexpr uintptr_t kRegIntEventClear       = kIntEventClear;
constexpr uintptr_t kRegIntMaskSet          = kIntMaskSet;
constexpr uintptr_t kRegIntMaskClear        = kIntMaskClear;
constexpr uintptr_t kRegLinkControlSet      = kLinkControlSet;
constexpr uintptr_t kRegNodeId              = kNodeId;
constexpr uintptr_t kRegPhyControl          = kPhyControl;
constexpr uintptr_t kRegAsyncReqFilterHiSet = kAsyncReqFilterHiSet;
constexpr uintptr_t kRegAsyncReqFilterLoSet = kAsyncReqFilterLoSet;
constexpr uintptr_t kRegPhyReqFilterHiSet   = kPhyReqFilterHiSet;
constexpr uintptr_t kRegPhyReqFilterLoSet   = kPhyReqFilterLoSet;
constexpr uintptr_t kRegPhyUpperBound       = kPhyUpperBound;

// Async Context Register Bases (Set=+0x00, Clear=+0x04, CommandPtr=+0x0C)
constexpr uintptr_t kCtxAtReq               = 0x180u;
constexpr uintptr_t kCtxAtResp              = 0x1A0u;
constexpr uintptr_t kCtxArReq               = 0x1C0u;
constexpr uintptr_t kCtxArResp              = 0x1E0u;
constexpr uintptr_t kCtxOffCtrlSet          = 0x00u;
constexpr uintptr_t kCtxOffCtrlClear        = 0x04u;
constexpr uintptr_t kCtxOffCmdPtr           = 0x0Cu;

// HCControl bits
constexpr uint32_t kHcNoByteSwapData        = 1u << 30;
constexpr uint32_t kHcLps                   = 1u << 19;
constexpr uint32_t kHcPostedWriteEnable     = 1u << 18;
constexpr uint32_t kHcLinkEnable            = 1u << 17;
constexpr uint32_t kHcSoftReset             = 1u << 16;

// LinkControl bits
constexpr uint32_t kLinkCycleTimerEnable    = 1u << 20;
constexpr uint32_t kLinkRcvPhyPkt           = 1u << 10;
constexpr uint32_t kLinkRcvSelfId           = 1u << 9;

// IntEvent / IntMask bits
constexpr uint32_t kIntMasterEnable         = 1u << 31;
constexpr uint32_t kIntBusReset             = 1u << 17;
constexpr uint32_t kIntSelfIdComplete       = 1u << 16;
constexpr uint32_t kIntSelfIdComplete2      = 1u << 15;
constexpr uint32_t kIntRsPkt                = 1u << 5;
constexpr uint32_t kIntRqPkt                = 1u << 4;
constexpr uint32_t kIntRespTxComplete       = 1u << 1;
constexpr uint32_t kIntReqTxComplete        = 1u << 0;

// ContextControl bits
constexpr uint32_t kCtxRun                  = 1u << 15;
constexpr uint32_t kCtxWake                 = 1u << 12;
constexpr uint32_t kCtxDead                 = 1u << 11;
constexpr uint32_t kCtxActive               = 1u << 10;

// Descriptor control field constants (OHCI 1.1 §7.1.1 / §8.2.1)
constexpr uint16_t kDescCmdOutputMore       = 0u << 12;
constexpr uint16_t kDescCmdOutputLast       = 1u << 12;
constexpr uint16_t kDescCmdInputMore        = 2u << 12;
constexpr uint16_t kDescKeyStandard         = 0u << 8;
constexpr uint16_t kDescKeyImmediate        = 2u << 8;
constexpr uint16_t kDescIntAlways           = 3u << 4;
constexpr uint16_t kDescBranchAlways        = 3u << 2;

// Standard 16-byte OHCI DMA descriptor (16-byte aligned, little-endian in memory)
struct alignas(16) OhciDesc {
    uint16_t req_count;
    uint16_t control;
    uint32_t data_address;
    uint32_t branch_address;
    uint16_t res_count;
    uint16_t xfer_status;
};
static_assert(sizeof(OhciDesc) == 16);

// 32-byte IMMEDIATE descriptor (16-byte header + 16-byte inline packet header)
struct alignas(16) OhciImmDesc {
    OhciDesc desc;
    uint32_t hdr[4];
};
static_assert(sizeof(OhciImmDesc) == 32);

constexpr size_t kArBufCount = 4u;
constexpr size_t kArBufSize  = 2048u;
constexpr size_t kAtMaxData  = 2048u;

// 24 KiB contiguous DMA layout (page-aligned => 2 KiB-aligned for ConfigROM & SelfID)
struct OhciDmaMem {
    uint32_t    config_rom[512];                  // 0x0000..0x07FF (2 KiB aligned)
    uint32_t    self_id_buf[512];                 // 0x0800..0x0FFF (2 KiB aligned)
    OhciImmDesc at_req_imm;                       // 0x1000..0x101F
    OhciDesc    at_req_data_desc;                 // 0x1020..0x102F
    uint8_t     pad0[16];                         // 0x1030..0x103F
    OhciImmDesc at_resp_imm;                      // 0x1040..0x105F
    uint8_t     pad1[32];                         // 0x1060..0x107F
    OhciDesc    ar_req_desc[kArBufCount];         // 0x1080..0x10BF
    OhciDesc    ar_resp_desc[kArBufCount];        // 0x10C0..0x10FF
    uint8_t     pad2[1792];                       // 0x1100..0x17FF
    uint8_t     at_req_payload[kAtMaxData];       // 0x1800..0x1FFF
    uint8_t     ar_req_buf[kArBufCount][kArBufSize];  // 0x2000..0x3FFF
    uint8_t     ar_resp_buf[kArBufCount][kArBufSize]; // 0x4000..0x5FFF
};
static_assert(sizeof(OhciDmaMem) == 24576u);
static_assert((offsetof(OhciDmaMem, config_rom) & 2047u) == 0u);
static_assert((offsetof(OhciDmaMem, self_id_buf) & 2047u) == 0u);
static_assert((offsetof(OhciDmaMem, at_req_imm) & 15u) == 0u);
static_assert((offsetof(OhciDmaMem, ar_req_desc) & 15u) == 0u);
static_assert((offsetof(OhciDmaMem, ar_resp_desc) & 15u) == 0u);

struct ArRingState {
    size_t cur_idx = 0u;
    size_t cur_off = 0u;
};

struct OhciController {
    FwHost        base{};
    abi::IoRing*  ring = nullptr;
    uintptr_t     mmio = 0u;
    OhciDmaMem*   dma = nullptr;
    uint32_t      dma_pa = 0u;
    uint32_t      irq_id = 0u;
    bool          irq_wait_broken = false;
    uint8_t       generation = 0u;
    uint16_t      node_id = 0u;
    ArRingState   ar_req{};
    ArRingState   ar_resp{};

    uint64_t      fifo_base = 0u;
    uint32_t      fifo_size = 0u;
    StatusFifoCb  fifo_cb = nullptr;
    void*         fifo_ctx = nullptr;
};

constexpr size_t kMaxOhciControllers = 2u;
OhciController g_ohci[kMaxOhciControllers]{};
size_t g_ohci_count = 0u;

inline uint32_t r32(uintptr_t base, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(base + off));
}

inline void w32(uintptr_t base, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
    fw_mb();
}

inline uint32_t dma_pa_of(const OhciController* c, const void* p) {
    return c->dma_pa + static_cast<uint32_t>(
        reinterpret_cast<uintptr_t>(p) - reinterpret_cast<uintptr_t>(c->dma));
}

// Compute IEEE 1212 CRC-16 (ITU-T polynomial 0x1021) over big-endian quadlets.
uint16_t crc16_quadlets(const uint32_t* q, size_t count) {
    uint16_t crc = 0u;
    for (size_t i = 0u; i < count; ++i) {
        uint32_t data = q[i];
        for (int shift = 28; shift >= 0; shift -= 4) {
            const uint16_t sum = static_cast<uint16_t>(((crc >> 12) ^ (data >> shift)) & 0xFu);
            crc = static_cast<uint16_t>(crc << 4);
            crc ^= static_cast<uint16_t>((sum << 12) ^ (sum << 5) ^ sum);
        }
    }
    return crc;
}

bool phy_write_reg(OhciController* c, uint8_t reg_addr, uint8_t val) {
    w32(c->mmio, kRegPhyControl,
        (1u << 14) | (static_cast<uint32_t>(reg_addr & 0xFu) << 8) | val);
    for (uint32_t spin = 0u; spin < 100000u; ++spin) {
        if ((r32(c->mmio, kRegPhyControl) & (1u << 14)) == 0u) return true;
    }
    return false;
}

bool phy_read_reg(OhciController* c, uint8_t reg_addr, uint8_t* out_val) {
    w32(c->mmio, kRegPhyControl,
        (1u << 15) | (static_cast<uint32_t>(reg_addr & 0xFu) << 8));
    for (uint32_t spin = 0u; spin < 100000u; ++spin) {
        const uint32_t v = r32(c->mmio, kRegPhyControl);
        if ((v & (1u << 31)) != 0u) {
            if (out_val) *out_val = static_cast<uint8_t>((v >> 16) & 0xFFu);
            return true;
        }
    }
    return false;
}

void ohci_wait_event(FwHost* host, uint32_t timeout_ms) {
    auto* c = reinterpret_cast<OhciController*>(host);
    if (!c->ring) return;
    if (c->irq_id != 0u && !c->irq_wait_broken) {
        const uint32_t ms = (timeout_ms > 0u) ? timeout_ms : 1u;
        const abi::Sqe wait = usr::make_sqe(abi::OpCode::kIrqWait, c->irq_id, 0, 0, ms, 230);
        int32_t r;
        while ((r = usr::ring_call(*c->ring, wait)) == abi::kErrAgain) {} // the repeated call tells what ended the wait
        if (r < 0) {
            c->irq_wait_broken = true;
        } else if (r > 0) {
            usr::ring_call(*c->ring, usr::make_sqe(abi::OpCode::kIrqPoll, c->irq_id, 0, 0, 0, 231));
        }
        return;
    }
    usr::ring_call(*c->ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 232));
}

void stop_context(uintptr_t mmio, uintptr_t ctx_base) {
    w32(mmio, ctx_base + kCtxOffCtrlClear, kCtxRun);
    for (uint32_t spin = 0u; spin < 100000u; ++spin) {
        if ((r32(mmio, ctx_base + kCtxOffCtrlSet) & kCtxActive) == 0u) break;
    }
}

void arm_ar_ring(OhciController* c, uintptr_t ctx_base,
                 OhciDesc* descs, uint8_t bufs[kArBufCount][kArBufSize],
                 ArRingState* st) {
    stop_context(c->mmio, ctx_base);
    for (size_t i = 0u; i < kArBufCount; ++i) {
        const size_t next = (i + 1u) % kArBufCount;
        descs[i].req_count      = abi::cpu_to_le16(static_cast<uint16_t>(kArBufSize));
        descs[i].control        = abi::cpu_to_le16(kDescCmdInputMore | kDescKeyStandard |
                                                   kDescIntAlways | kDescBranchAlways);
        descs[i].data_address   = abi::cpu_to_le32(dma_pa_of(c, bufs[i]));
        descs[i].branch_address = abi::cpu_to_le32((dma_pa_of(c, &descs[next]) & ~0xFu) | 1u);
        descs[i].res_count      = abi::cpu_to_le16(static_cast<uint16_t>(kArBufSize));
        descs[i].xfer_status    = 0u;
    }
    st->cur_idx = 0u;
    st->cur_off = 0u;
    fw_mb();
    w32(c->mmio, ctx_base + kCtxOffCmdPtr, (dma_pa_of(c, &descs[0]) & ~0xFu) | 1u);
    w32(c->mmio, ctx_base + kCtxOffCtrlSet, kCtxRun);
}

void refresh_bus_state(OhciController* c) {
    const uint32_t nid = r32(c->mmio, kRegNodeId);
    if ((nid & (1u << 31)) != 0u) {
        c->node_id = static_cast<uint16_t>(nid & 0xFFFFu);
    }
    const uint32_t sid_cnt = r32(c->mmio, kRegSelfIdCount);
    if ((sid_cnt & (1u << 31)) == 0u) {
        c->generation = static_cast<uint8_t>((sid_cnt >> 16) & 0xFFu);
    }
}

void rearm_post_reset_filters(OhciController* c) {
    // OHCI 1.1 §7.2.3.2 / §13.2.5: a bus reset clears the filters. Physical requests are for the nodes of allow_dma() only.
    w32(c->mmio, kRegAsyncReqFilterHiSet, 0xFFFFFFFFu);
    w32(c->mmio, kRegAsyncReqFilterLoSet, 0xFFFFFFFFu);
    w32(c->mmio, kRegPhyUpperBound,       0x00010000u); // 0x0001_0000_0000 (4 GiB)
}

bool handle_bus_reset_if_pending(OhciController* c) {
    const uint32_t ev = r32(c->mmio, kRegIntEventSet);
    if ((ev & kIntBusReset) == 0u) return false;
    if ((ev & kIntSelfIdComplete) != 0u) {
        w32(c->mmio, kRegIntEventClear, kIntBusReset | kIntSelfIdComplete | kIntSelfIdComplete2);
        rearm_post_reset_filters(c);
        refresh_bus_state(c);
    }
    return true;
}

uint16_t ohci_get_node_id(FwHost* host) {
    auto* c = reinterpret_cast<OhciController*>(host);
    const uint32_t nid = r32(c->mmio, kRegNodeId);
    if ((nid & (1u << 31)) != 0u) {
        c->node_id = static_cast<uint16_t>(nid & 0xFFFFu);
    }
    return c->node_id;
}

uint8_t ohci_get_generation(FwHost* host) {
    auto* c = reinterpret_cast<OhciController*>(host);
    (void)handle_bus_reset_if_pending(c);
    const uint32_t sid_cnt = r32(c->mmio, kRegSelfIdCount);
    if ((sid_cnt & (1u << 31)) == 0u) {
        c->generation = static_cast<uint8_t>((sid_cnt >> 16) & 0xFFu);
    }
    return c->generation;
}

void ohci_allow_dma(FwHost* host, uint16_t node_id) {
    const uint32_t node = node_id & 0x3Fu;
    if (node == 0x3Fu) return; // broadcast
    auto* c = reinterpret_cast<OhciController*>(host);
    (void)handle_bus_reset_if_pending(c);
    w32(c->mmio, node < 32u ? kRegPhyReqFilterLoSet : kRegPhyReqFilterHiSet, 1u << (node & 31u));
}

bool ohci_bus_reset(FwHost* host, bool short_reset) {
    auto* c = reinterpret_cast<OhciController*>(host);
    // Clear previous selfIDComplete & busReset events
    w32(c->mmio, kRegIntEventClear, kIntSelfIdComplete | kIntSelfIdComplete2 | kIntBusReset);

    // IEEE 1394a PHY register 1 (IBR = bit 6) for long reset, reg 5 (ISBR = bit 6) for short reset.
    if (short_reset) {
        uint8_t reg5 = 0u;
        if (phy_read_reg(c, 5u, &reg5)) {
            (void)phy_write_reg(c, 5u, static_cast<uint8_t>(reg5 | (1u << 6)));
        } else {
            (void)phy_write_reg(c, 1u, 1u << 6);
        }
    } else {
        uint8_t reg1 = 0u;
        (void)phy_read_reg(c, 1u, &reg1);
        (void)phy_write_reg(c, 1u, static_cast<uint8_t>(reg1 | (1u << 6)));
    }

    // Wait for selfIDComplete
    bool done = false;
    for (uint32_t tries = 0u; tries < 200u; ++tries) {
        const uint32_t ev = r32(c->mmio, kRegIntEventSet);
        if ((ev & kIntSelfIdComplete) != 0u) {
            done = true;
            break;
        }
        ohci_wait_event(host, 2u);
    }

    // OHCI 1.1 §7.2.3.2: clear busReset event after selfIDComplete to re-enable AT contexts.
    w32(c->mmio, kRegIntEventClear, kIntBusReset | kIntSelfIdComplete | kIntSelfIdComplete2);
    rearm_post_reset_filters(c);

    refresh_bus_state(c);
    return done;
}

bool ohci_get_self_ids(FwHost* host, uint32_t* out_quads, size_t max_quads,
                       size_t* out_count, uint8_t* out_gen) {
    auto* c = reinterpret_cast<OhciController*>(host);
    if (!out_quads || !out_count || max_quads == 0u) return false;

    const uint32_t cnt_reg = r32(c->mmio, kRegSelfIdCount);
    if ((cnt_reg & (1u << 31)) != 0u) return false; // selfIDError

    const uint8_t reg_gen = static_cast<uint8_t>((cnt_reg >> 16) & 0xFFu);
    const size_t total_quads = static_cast<size_t>((cnt_reg >> 2) & 0x1FFu);
    if (total_quads < 3u || total_quads > 512u) return false;

    fw_mb();
    const uint32_t hdr = abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(&c->dma->self_id_buf[0]));
    const uint8_t buf_gen = static_cast<uint8_t>((hdr >> 16) & 0xFFu);
    if (buf_gen != reg_gen) return false;

    const size_t n = total_quads - 1u;
    if (n > max_quads || (n & 1u) != 0u) return false;

    for (size_t i = 0u; i < n; ++i) {
        out_quads[i] = abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(&c->dma->self_id_buf[1u + i]));
    }
    // Re-check SelfIDCount generation to ensure no bus reset raced with copy
    const uint32_t cnt_reg2 = r32(c->mmio, kRegSelfIdCount);
    if (((cnt_reg2 >> 16) & 0xFFu) != reg_gen) return false;

    c->generation = reg_gen;
    *out_count = n;
    if (out_gen) *out_gen = reg_gen;
    return true;
}

uint8_t ohci_send_at_req(FwHost* host, const FwAsyncReq& req) {
    auto* c = reinterpret_cast<OhciController*>(host);
    if (req.data_len > kAtMaxData) return abi::kFwEvtTcodeErr;

    // If a bus reset occurred, re-arm filters once Self-ID completes and report cleanly.
    if (handle_bus_reset_if_pending(c)) {
        return abi::kFwEvtBusReset;
    }

    stop_context(c->mmio, kCtxAtReq);
    w32(c->mmio, kRegIntEventClear, kIntReqTxComplete);

    const bool has_payload = (req.tcode == abi::kFwTcodeWriteBlockReq ||
                              req.tcode == abi::kFwTcodeLockReq);
    const uint16_t hdr_bytes = (req.tcode == abi::kFwTcodeReadQuadletReq) ? 12u : 16u;

    // Build OHCI 1.1 ATReq header quadlets (host-endian bitfields, LE in memory)
    const uint32_t q0 = (static_cast<uint32_t>(req.speed & 0x7u) << 16) |
                        (static_cast<uint32_t>(req.tlabel & 0x3Fu) << 10) |
                        (1u << 8) | // retry_X
                        (static_cast<uint32_t>(req.tcode & 0xFu) << 4);
    const uint32_t q1 = (static_cast<uint32_t>(req.dest_id) << 16) |
                        static_cast<uint32_t>((req.dest_offset >> 32) & 0xFFFFu);
    const uint32_t q2 = static_cast<uint32_t>(req.dest_offset & 0xFFFFFFFFu);
    uint32_t q3 = 0u;
    if (req.tcode == abi::kFwTcodeWriteQuadletReq) {
        // With noByteSwapData=1, quadlet payload bytes are stored in wire (big-endian) order.
        q3 = abi::cpu_to_be32(req.quadlet_data);
    } else if (req.tcode == abi::kFwTcodeReadBlockReq ||
               req.tcode == abi::kFwTcodeWriteBlockReq ||
               req.tcode == abi::kFwTcodeLockReq) {
        q3 = (static_cast<uint32_t>(req.data_len & 0xFFFFu) << 16) |
             static_cast<uint32_t>(req.ext_tcode);
    }

    OhciImmDesc& imm = c->dma->at_req_imm;
    imm = OhciImmDesc{};
    imm.hdr[0] = abi::cpu_to_le32(q0);
    imm.hdr[1] = abi::cpu_to_le32(q1);
    imm.hdr[2] = abi::cpu_to_le32(q2);
    imm.hdr[3] = (req.tcode == abi::kFwTcodeWriteQuadletReq) ? q3 : abi::cpu_to_le32(q3);

    uint32_t z_blocks = 2u;
    volatile uint16_t* status_ptr = nullptr;

    if (has_payload && req.data && req.data_len > 0u) {
        __builtin_memcpy(c->dma->at_req_payload, req.data, req.data_len);
        imm.desc.req_count      = abi::cpu_to_le16(hdr_bytes);
        imm.desc.control        = abi::cpu_to_le16(kDescCmdOutputMore | kDescKeyImmediate);
        imm.desc.data_address   = 0u;
        imm.desc.branch_address = 0u;
        imm.desc.res_count      = 0u;
        imm.desc.xfer_status    = 0u;

        OhciDesc& dd = c->dma->at_req_data_desc;
        dd = OhciDesc{};
        dd.req_count      = abi::cpu_to_le16(static_cast<uint16_t>(req.data_len));
        dd.control        = abi::cpu_to_le16(kDescCmdOutputLast | kDescKeyStandard |
                                             kDescIntAlways | kDescBranchAlways);
        dd.data_address   = abi::cpu_to_le32(dma_pa_of(c, c->dma->at_req_payload));
        dd.branch_address = 0u;
        status_ptr = reinterpret_cast<volatile uint16_t*>(&dd.xfer_status);
        z_blocks = 3u;
    } else {
        imm.desc.req_count      = abi::cpu_to_le16(hdr_bytes);
        imm.desc.control        = abi::cpu_to_le16(kDescCmdOutputLast | kDescKeyImmediate |
                                                   kDescIntAlways | kDescBranchAlways);
        imm.desc.data_address   = 0u;
        imm.desc.branch_address = 0u;
        status_ptr = reinterpret_cast<volatile uint16_t*>(&imm.desc.xfer_status);
        z_blocks = 2u;
    }

    fw_mb();
    w32(c->mmio, kCtxAtReq + kCtxOffCmdPtr, (dma_pa_of(c, &imm) & ~0xFu) | z_blocks);
    w32(c->mmio, kCtxAtReq + kCtxOffCtrlSet, kCtxRun);

    // Short active poll spin on cacheable xfer_status before MMIO dead check / IRQ wait.
    for (uint32_t spin = 0u; spin < 200000u; ++spin) {
        const uint16_t xst = abi::le16_to_cpu(*status_ptr);
        if (xst != 0u) {
            return static_cast<uint8_t>(xst & 0x1Fu);
        }
        if ((spin & 0x3Fu) == 0x3Fu) {
            const uint32_t ctrl = r32(c->mmio, kCtxAtReq + kCtxOffCtrlSet);
            if ((ctrl & kCtxDead) != 0u) {
                return static_cast<uint8_t>(ctrl & 0x1Fu);
            }
            if (spin >= 255u && (spin & 0xFFu) == 0xFFu) {
                ohci_wait_event(host, 1u);
            }
        }
    }
    stop_context(c->mmio, kCtxAtReq);
    return abi::kFwEvtTimeout;
}

bool ohci_send_at_resp(FwHost* host, const FwAsyncResp& resp) {
    auto* c = reinterpret_cast<OhciController*>(host);
    stop_context(c->mmio, kCtxAtResp);
    w32(c->mmio, kRegIntEventClear, kIntRespTxComplete);

    const uint32_t q0 = (static_cast<uint32_t>(resp.speed & 0x7u) << 16) |
                        (static_cast<uint32_t>(resp.tlabel & 0x3Fu) << 10) |
                        (1u << 8) |
                        (static_cast<uint32_t>(resp.tcode & 0xFu) << 4);
    const uint32_t q1 = (static_cast<uint32_t>(resp.dest_id) << 16) |
                        (static_cast<uint32_t>(resp.rcode & 0xFu) << 12);

    OhciImmDesc& imm = c->dma->at_resp_imm;
    imm = OhciImmDesc{};
    imm.desc.req_count      = abi::cpu_to_le16(12u);
    imm.desc.control        = abi::cpu_to_le16(kDescCmdOutputLast | kDescKeyImmediate |
                                               kDescIntAlways | kDescBranchAlways);
    imm.hdr[0]              = abi::cpu_to_le32(q0);
    imm.hdr[1]              = abi::cpu_to_le32(q1);
    imm.hdr[2]              = 0u;
    imm.hdr[3]              = 0u;
    fw_mb();

    w32(c->mmio, kCtxAtResp + kCtxOffCmdPtr, (dma_pa_of(c, &imm) & ~0xFu) | 2u);
    w32(c->mmio, kCtxAtResp + kCtxOffCtrlSet, kCtxRun);

    volatile uint16_t* status_ptr = reinterpret_cast<volatile uint16_t*>(&imm.desc.xfer_status);
    for (uint32_t spin = 0u; spin < 100000u; ++spin) {
        if (abi::le16_to_cpu(*status_ptr) != 0u) return true;
    }
    stop_context(c->mmio, kCtxAtResp);
    return false;
}

// Compute total byte length of an OHCI AR packet (including trailing status/timestamp quadlet).
size_t ar_packet_len(const uint8_t* pkt, size_t avail, uint8_t* out_tcode, uint32_t* out_data_len) {
    if (avail < 16u) return 0u;
    const uint32_t q0 = abi::rd_le32(pkt);
    const uint8_t tcode = static_cast<uint8_t>((q0 >> 4) & 0xFu);
    if (out_tcode) *out_tcode = tcode;
    if (out_data_len) *out_data_len = 0u;

    switch (tcode) {
        case abi::kFwTcodeWriteResp:
        case abi::kFwTcodeReadQuadletReq:
        case abi::kFwTcodePhyPacket:
            // 3 header quadlets + 1 trailing status/timestamp quadlet = 16 bytes
            return 16u;
        case abi::kFwTcodeWriteQuadletReq:
        case abi::kFwTcodeReadQuadletResp:
        case abi::kFwTcodeReadBlockReq:
            // 4 header quadlets + 1 trailing status/timestamp quadlet = 20 bytes
            return (avail >= 20u) ? 20u : 0u;
        case abi::kFwTcodeWriteBlockReq:
        case abi::kFwTcodeReadBlockResp:
        case abi::kFwTcodeLockReq:
        case abi::kFwTcodeLockResp: {
            if (avail < 20u) return 0u;
            const uint32_t q3 = abi::rd_le32(pkt + 12u);
            const uint32_t dlen = (q3 >> 16) & 0xFFFFu;
            const size_t padded = (static_cast<size_t>(dlen) + 3u) & ~3u;
            const size_t total = 16u + padded + 4u;
            if (out_data_len) *out_data_len = dlen;
            return (avail >= total) ? total : 0u;
        }
        default:
            return 0u;
    }
}

void recycle_ar_desc_if_done(OhciController* c, uintptr_t ctx_base,
                             OhciDesc* descs, ArRingState* st, size_t filled) {
    OhciDesc& d = descs[st->cur_idx];
    const uint16_t xst = abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(&d.xfer_status));
    if (st->cur_off >= filled && xst != 0u) {
        d.res_count   = abi::cpu_to_le16(static_cast<uint16_t>(kArBufSize));
        d.xfer_status = 0u;
        fw_mb();
        st->cur_idx = (st->cur_idx + 1u) % kArBufCount;
        st->cur_off = 0u;
        w32(c->mmio, ctx_base + kCtxOffCtrlSet, kCtxWake);
    }
}

bool ohci_poll_ar_resp(FwHost* host, FwAsyncResp* out_resp) {
    auto* c = reinterpret_cast<OhciController*>(host);
    if (!out_resp) return false;

    for (size_t step = 0u; step < kArBufCount; ++step) {
        OhciDesc& d = c->dma->ar_resp_desc[c->ar_resp.cur_idx];
        const uint16_t res = abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(&d.res_count));
        const size_t filled = (res <= kArBufSize) ? (kArBufSize - res) : 0u;
        if (c->ar_resp.cur_off >= filled) {
            const uint16_t xst = abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(&d.xfer_status));
            if (xst != 0u) {
                recycle_ar_desc_if_done(c, kCtxArResp, c->dma->ar_resp_desc, &c->ar_resp, filled);
                continue;
            }
            return false;
        }

        const uint8_t* pkt = c->dma->ar_resp_buf[c->ar_resp.cur_idx] + c->ar_resp.cur_off;
        const size_t avail = filled - c->ar_resp.cur_off;
        uint8_t tcode = 0u;
        uint32_t dlen = 0u;
        const size_t plen = ar_packet_len(pkt, avail, &tcode, &dlen);
        if (plen == 0u) {
            c->ar_resp.cur_off = filled;
            recycle_ar_desc_if_done(c, kCtxArResp, c->dma->ar_resp_desc, &c->ar_resp, filled);
            return false;
        }

        const uint32_t q0 = abi::rd_le32(pkt);
        const uint32_t q1 = abi::rd_le32(pkt + 4u);
        out_resp->dest_id = static_cast<uint16_t>((q0 >> 16) & 0xFFFFu);
        out_resp->tlabel  = static_cast<uint8_t>((q0 >> 10) & 0x3Fu);
        out_resp->tcode   = tcode;
        out_resp->src_id  = static_cast<uint16_t>((q1 >> 16) & 0xFFFFu);
        out_resp->rcode   = static_cast<uint8_t>((q1 >> 12) & 0xFu);
        out_resp->data_len = 0u;

        if (tcode == abi::kFwTcodeReadQuadletResp) {
            // Wire big-endian quadlet at offset 12 -> host order
            out_resp->quadlet_data = abi::rd_be32(pkt + 12u);
        } else if (tcode == abi::kFwTcodeReadBlockResp || tcode == abi::kFwTcodeLockResp) {
            const uint32_t copy_n = (out_resp->data && dlen <= out_resp->data_cap)
                                        ? dlen : (out_resp->data ? out_resp->data_cap : 0u);
            if (copy_n > 0u) {
                __builtin_memcpy(out_resp->data, pkt + 16u, copy_n);
            }
            out_resp->data_len = dlen;
        }

        c->ar_resp.cur_off += plen;
        recycle_ar_desc_if_done(c, kCtxArResp, c->dma->ar_resp_desc, &c->ar_resp, filled);
        w32(c->mmio, kRegIntEventClear, kIntRsPkt);
        return true;
    }
    return false;
}

bool ohci_poll_ar_req(FwHost* host) {
    auto* c = reinterpret_cast<OhciController*>(host);
    bool handled_any = false;

    for (size_t step = 0u; step < kArBufCount; ++step) {
        OhciDesc& d = c->dma->ar_req_desc[c->ar_req.cur_idx];
        const uint16_t res = abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(&d.res_count));
        const size_t filled = (res <= kArBufSize) ? (kArBufSize - res) : 0u;
        if (c->ar_req.cur_off >= filled) {
            const uint16_t xst = abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(&d.xfer_status));
            if (xst != 0u) {
                recycle_ar_desc_if_done(c, kCtxArReq, c->dma->ar_req_desc, &c->ar_req, filled);
                continue;
            }
            break;
        }

        const uint8_t* pkt = c->dma->ar_req_buf[c->ar_req.cur_idx] + c->ar_req.cur_off;
        const size_t avail = filled - c->ar_req.cur_off;
        uint8_t tcode = 0u;
        uint32_t dlen = 0u;
        const size_t plen = ar_packet_len(pkt, avail, &tcode, &dlen);
        if (plen == 0u) {
            c->ar_req.cur_off = filled;
            recycle_ar_desc_if_done(c, kCtxArReq, c->dma->ar_req_desc, &c->ar_req, filled);
            break;
        }

        const uint32_t q0 = abi::rd_le32(pkt);
        const uint32_t q1 = abi::rd_le32(pkt + 4u);
        const uint32_t q2 = abi::rd_le32(pkt + 8u);
        const uint32_t trailer = abi::rd_le32(pkt + plen - 4u);
        const uint8_t evt = static_cast<uint8_t>((trailer >> 16) & 0x1Fu);
        const uint8_t spd = static_cast<uint8_t>((trailer >> 21) & 0x7u);

        const uint8_t  tlabel = static_cast<uint8_t>((q0 >> 10) & 0x3Fu);
        const uint16_t src_id = static_cast<uint16_t>((q1 >> 16) & 0xFFFFu);
        const uint64_t dest_off = (static_cast<uint64_t>(q1 & 0xFFFFu) << 32) | q2;

        if (tcode == abi::kFwTcodeWriteBlockReq || tcode == abi::kFwTcodeWriteQuadletReq) {
            const uint8_t* payload = (tcode == abi::kFwTcodeWriteQuadletReq) ? (pkt + 12u) : (pkt + 16u);
            const uint32_t payload_len = (tcode == abi::kFwTcodeWriteQuadletReq) ? 4u : dlen;

            uint8_t rcode = abi::kFwRcodeAddressError;
            if (c->fifo_cb && dest_off >= c->fifo_base &&
                dest_off < c->fifo_base + c->fifo_size) {
                c->fifo_cb(c->fifo_ctx, src_id, dest_off, payload, payload_len);
                rcode = abi::kFwRcodeComplete;
            }

            // If OHCI sent ack_pending (not posted write / ack_complete), send write response.
            if (evt == abi::kFwEvtAckPending) {
                FwAsyncResp resp{};
                resp.dest_id = src_id;
                resp.tlabel  = tlabel;
                resp.tcode   = abi::kFwTcodeWriteResp;
                resp.rcode   = rcode;
                resp.speed   = spd;
                (void)ohci_send_at_resp(host, resp);
            }
            handled_any = true;
        }

        c->ar_req.cur_off += plen;
        recycle_ar_desc_if_done(c, kCtxArReq, c->dma->ar_req_desc, &c->ar_req, filled);
    }
    if (handled_any) {
        w32(c->mmio, kRegIntEventClear, kIntRqPkt);
    }
    return handled_any;
}

void ohci_set_status_fifo(FwHost* host, uint64_t base_offset, uint32_t size,
                          StatusFifoCb cb, void* ctx) {
    auto* c = reinterpret_cast<OhciController*>(host);
    c->fifo_base = base_offset;
    c->fifo_size = size;
    c->fifo_cb   = cb;
    c->fifo_ctx  = ctx;
}

void build_local_config_rom(OhciController* c, uint32_t bus_opt, uint32_t guid_hi, uint32_t guid_lo) {
    uint32_t rom[10]{};
    // Bus Info Block (quadlets 0..4)
    rom[1] = abi::kFwBusInfoMagic; // "1394"
    rom[2] = bus_opt;
    rom[3] = guid_hi;
    rom[4] = guid_lo;
    const uint16_t bib_crc = crc16_quadlets(&rom[1], 4u);
    rom[0] = (0x04u << 24) | (0x04u << 16) | bib_crc;

    // Minimal Root Directory (quadlets 5..8)
    rom[6] = (static_cast<uint32_t>(abi::kFwRomKeyNodeCaps) << 24) | 0x0083C0u;
    rom[7] = (static_cast<uint32_t>(abi::kFwRomKeyVendorId) << 24) | (guid_hi >> 8);
    const uint16_t dir_crc = crc16_quadlets(&rom[6], 2u);
    rom[5] = (2u << 16) | dir_crc;

    // Store in DMA page in big-endian wire order (with noByteSwapData=1)
    for (size_t i = 0u; i < 8u; ++i) {
        c->dma->config_rom[i] = abi::cpu_to_be32(rom[i]);
    }
    fw_mb();

    // Shadow registers (host endian)
    w32(c->mmio, kRegConfigRomHdr, rom[0]);
    w32(c->mmio, kRegBusId,        rom[1]);
    w32(c->mmio, kRegBusOptions,   rom[2]);
    w32(c->mmio, kRegGuidHi,       rom[3]);
    w32(c->mmio, kRegGuidLo,       rom[4]);
}

} // namespace

FwHost* probe_ohci_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (abi::pci_bar_va(pinfo, 0) == 0u || // BAR0 = OHCI 1394 registers
        pinfo.cls != abi::kPciClassSerial ||
        pinfo.sub != abi::kPciSubFirewire ||
        pinfo.prog_if != abi::kPciProgIfFwOhci) {
        return nullptr;
    }
    if (g_ohci_count >= kMaxOhciControllers) return nullptr;

    const size_t idx = g_ohci_count;
    OhciController& c = g_ohci[idx];
    c = OhciController{};
    c.ring = &ring;
    c.mmio = abi::pci_bar_va(pinfo, 0);

    // Verify OHCI Version register (major == 1)
    const uint32_t ver = r32(c.mmio, kRegVersion);
    if (((ver >> 16) & 0xFFu) != 0x01u) return nullptr;

    // Save GUID before soft reset (some controllers preserve GUIDHi/Lo across reset)
    uint32_t guid_hi = r32(c.mmio, kRegGuidHi);
    uint32_t guid_lo = r32(c.mmio, kRegGuidLo);
    if (guid_hi == 0u && guid_lo == 0u) {
        guid_hi = 0x00112200u | static_cast<uint32_t>(pinfo.bus);
        guid_lo = (static_cast<uint32_t>(pinfo.vendor) << 16) | pinfo.device;
    }

    // Allocate 24 KiB contiguous <4 GiB DMA memory (page-aligned => 2 KiB-aligned)
    usr::DmaMem mem;
    if (!mem.alloc(ring, sizeof(OhciDmaMem), usr::kDma32)) return nullptr;
    c.dma    = reinterpret_cast<OhciDmaMem*>(mem.va);
    c.dma_pa = static_cast<uint32_t>(mem.pa);

    // 1. Soft reset OHCI controller
    w32(c.mmio, kRegIntMaskClear, 0xFFFFFFFFu);
    w32(c.mmio, kRegHcControlSet, kHcSoftReset);
    bool reset_ok = false;
    for (uint32_t spin = 0u; spin < 200000u; ++spin) {
        if ((r32(c.mmio, kRegHcControlSet) & kHcSoftReset) == 0u) {
            reset_ok = true;
            break;
        }
    }
    if (!reset_ok) return nullptr;
    usr::pci_dma_on(ring, pinfo);

    // 2. Enable Link Power Status (LPS) and wait for PHY/link interface ready
    w32(c.mmio, kRegHcControlSet, kHcLps);
    for (uint32_t i = 0u; i < 10u; ++i) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 226));
    }

    // 3. Configure endianness (noByteSwapData on LE hosts), posted writes, and AT retries
    if (!abi::is_big_endian()) {
        w32(c.mmio, kRegHcControlSet, kHcNoByteSwapData);
    } else {
        w32(c.mmio, kRegHcControlClear, kHcNoByteSwapData);
    }
    w32(c.mmio, kRegHcControlSet, kHcPostedWriteEnable);
    w32(c.mmio, kRegAtRetries, (2u << 8) | (2u << 4) | 2u); // maxPhys=2, maxATResp=2, maxATReq=2

    // 4. Program local Config ROM (2 KiB aligned) and Self-ID buffer (2 KiB aligned)
    const uint32_t hw_bus_opt = r32(c.mmio, kRegBusOptions);
    const uint32_t max_rec = ((hw_bus_opt >> 12) & 0xFu) ? ((hw_bus_opt >> 12) & 0xFu) : 0xAu;
    const uint32_t link_spd = (hw_bus_opt & 0x7u) ? (hw_bus_opt & 0x7u) : abi::kFwSpeedS400;
    const uint32_t bus_opt = (1u << 31) | (1u << 30) | (1u << 28) | // IRMC | CMC | BMC
                             (max_rec << 12) | (link_spd & 0x7u);
    build_local_config_rom(&c, bus_opt, guid_hi, guid_lo);
    w32(c.mmio, kRegConfigRomMap, dma_pa_of(&c, c.dma->config_rom));
    w32(c.mmio, kRegSelfIdBuffer, dma_pa_of(&c, c.dma->self_id_buf));

    // 5. Clear multicast mask & stop AT contexts, arm ARReq and ARResp rings
    w32(c.mmio, kRegIrMultiChanMaskHiC, 0xFFFFFFFFu);
    w32(c.mmio, kRegIrMultiChanMaskLoC, 0xFFFFFFFFu);
    stop_context(c.mmio, kCtxAtReq);
    stop_context(c.mmio, kCtxAtResp);
    arm_ar_ring(&c, kCtxArReq,  c.dma->ar_req_desc,  c.dma->ar_req_buf,  &c.ar_req);
    arm_ar_ring(&c, kCtxArResp, c.dma->ar_resp_desc, c.dma->ar_resp_buf, &c.ar_resp);

    // 6. Configure Async & Physical DMA request filters and Physical Upper Bound (4 GiB)
    rearm_post_reset_filters(&c);

    // 7. Hook IRQ if available (accepting INTx and MSI/MSI-X: irq < 128)
    if (pinfo.irq > 0u && pinfo.irq < 128u) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 227)) == 0) {
            c.irq_id = pinfo.irq;
        }
    }

    // 8. Enable Self-ID reception, PHY packets, cycle timer, interrupts, and link
    w32(c.mmio, kRegIntEventClear, 0xFFFFFFFFu);
    w32(c.mmio, kRegIntMaskSet, kIntMasterEnable | kIntSelfIdComplete | kIntBusReset |
                                kIntRqPkt | kIntRsPkt | kIntReqTxComplete | kIntRespTxComplete);
    w32(c.mmio, kRegLinkControlSet, kLinkRcvSelfId | kLinkRcvPhyPkt | kLinkCycleTimerEnable);
    w32(c.mmio, kRegHcControlSet,   kHcLinkEnable);

    c.base.name            = "firewire-ohci";
    c.base.get_node_id     = ohci_get_node_id;
    c.base.get_generation  = ohci_get_generation;
    c.base.allow_dma       = ohci_allow_dma;
    c.base.bus_reset       = ohci_bus_reset;
    c.base.get_self_ids    = ohci_get_self_ids;
    c.base.send_at_req     = ohci_send_at_req;
    c.base.send_at_resp    = ohci_send_at_resp;
    c.base.poll_ar_resp    = ohci_poll_ar_resp;
    c.base.poll_ar_req     = ohci_poll_ar_req;
    c.base.set_status_fifo = ohci_set_status_fifo;
    c.base.wait_event      = ohci_wait_event;

    // 9. Trigger an initial bus reset so Self-ID completes cleanly
    (void)ohci_bus_reset(&c.base, false);

    ++g_ohci_count;
    return &c.base;
}

} // namespace firewire
