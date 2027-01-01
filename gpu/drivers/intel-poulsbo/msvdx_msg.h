// The host/firmware message ring on MSVDX, and the messages that go over it.
//
// Ported 1:1 from intel-poulsbo/driver/gma500/msvdx_msg.h (shared between
// the Poulsbo driver and host unit tests).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

// The communication area in VEC local RAM (ends at 0x3000).
#define MSVDX_COMMS_SIGNATURE_VALUE     0xa5a5a5a5u
#define MSVDX_NUM_WORDS_HOST_BUF        100u
#define MSVDX_NUM_WORDS_MTX_BUF         100u

#define MSVDX_COMMS_AREA_ADDR           0x02cc0u

#define MSVDX_COMMS_FW_STATUS           (MSVDX_COMMS_AREA_ADDR - 0x10u)
#define MSVDX_COMMS_SCRATCH             (MSVDX_COMMS_AREA_ADDR - 0x08u)
#define MSVDX_COMMS_MSG_COUNTER         (MSVDX_COMMS_AREA_ADDR - 0x04u)
#define MSVDX_COMMS_SIGNATURE           (MSVDX_COMMS_AREA_ADDR + 0x00u)
#define MSVDX_COMMS_TO_HOST_BUF_SIZE    (MSVDX_COMMS_AREA_ADDR + 0x04u)
#define MSVDX_COMMS_TO_HOST_RD_INDEX    (MSVDX_COMMS_AREA_ADDR + 0x08u)
#define MSVDX_COMMS_TO_HOST_WRT_INDEX   (MSVDX_COMMS_AREA_ADDR + 0x0cu)
#define MSVDX_COMMS_TO_MTX_BUF_SIZE     (MSVDX_COMMS_AREA_ADDR + 0x10u)
#define MSVDX_COMMS_TO_MTX_RD_INDEX     (MSVDX_COMMS_AREA_ADDR + 0x14u)
#define MSVDX_COMMS_OFFSET_FLAGS        (MSVDX_COMMS_AREA_ADDR + 0x18u)
#define MSVDX_COMMS_TO_MTX_WRT_INDEX    (MSVDX_COMMS_AREA_ADDR + 0x1cu)
#define MSVDX_COMMS_TO_HOST_BUF         (MSVDX_COMMS_AREA_ADDR + 0x20u)
#define MSVDX_COMMS_TO_MTX_BUF          (MSVDX_COMMS_TO_HOST_BUF + (MSVDX_NUM_WORDS_HOST_BUF << 2))
#define MSVDX_COMMS_AREA_END            (MSVDX_COMMS_TO_MTX_BUF + (MSVDX_NUM_WORDS_MTX_BUF << 2))

static_assert(MSVDX_COMMS_AREA_END == 0x3000u, "MSVDX comms area must end at 0x3000");

#define MSVDX_FW_STATUS_HW_IDLE         0x00000001u

// Message IDs: 0x80+ host->MTX, 0xc0+ MTX->host
#define MSVDX_MSGID_PADDING             0x00u
#define MSVDX_MSGID_INIT                0x80u
#define MSVDX_MSGID_RENDER              0x81u
#define MSVDX_MSGID_DEBLOCK             0x82u
#define MSVDX_MSGID_OOLD                0x83u
#define MSVDX_MSGID_TEST1               0x84u
#define MSVDX_MSGID_TEST2               0x85u
#define MSVDX_MSGID_RENDER_MC_INTERRUPT 0x86u
#define MSVDX_MSGID_CMD_COMPLETED       0xc0u
#define MSVDX_MSGID_CMD_COMPLETED_BATCH 0xc1u
#define MSVDX_MSGID_DEBLOCK_REQUIRED    0xc2u
#define MSVDX_MSGID_TEST_RESPONCE       0xc3u
#define MSVDX_MSGID_ACK                 0xc4u
#define MSVDX_MSGID_CMD_FAILED          0xc5u
#define MSVDX_MSGID_CMD_UNSUPPORTED     0xc6u
#define MSVDX_MSGID_CMD_HW_PANIC        0xc7u

// Message sizes in bytes
#define MSVDX_PADMSG_SIZE               2u
#define MSVDX_RENDER_MSG_SIZE           32u
#define MSVDX_CMD_COMPLETED_SIZE        12u
#define MSVDX_CMD_FAILED_SIZE           12u
#define MSVDX_DEBLOCK_REQUIRED_SIZE     8u
#define MSVDX_HW_PANIC_SIZE             12u

#define MSVDX_RENDER_HOST_INT           0x00004000u

// Words of FW_VA_RENDER the driver owns or checks
#define MSVDX_RENDER_WORD_MMUPTD        1u
#define MSVDX_RENDER_WORD_LLDMA         2u
#define MSVDX_RENDER_WORD_FENCE         4u

// One linked-list DMA record
#define MSVDX_LLDMA_RECORD_SIZE         32u

// Max batch size
#define MSVDX_DECODE_MSGS_MAX           (MSVDX_RENDER_MSG_SIZE * 1024u)

// Low bit of page-directory address requests MMU TLB invalidation
#define MSVDX_MMUPTD_INVALIDATE         0x00000001u

// BUFFER_SIZE field is 12 bits (bytes of command buffer payload)
#define MSVDX_RENDER_BUFFER_SIZE_MAX    0x0fffu

// Decode completion statuses
#define MSVDX_DECODE_COMPLETED          0u
#define MSVDX_DECODE_FAILED             1u
#define MSVDX_DECODE_PANIC              2u
#define MSVDX_DECODE_TIMEOUT            3u

struct msvdx_render_params {
    uint32_t buffer_size;       // bytes of command buffer payload; 12 bits
    uint32_t mmu_ptd;           // page directory, bit 0 = invalidate
    uint32_t lldma_va;          // device VA of the LLDMA chain
    uint32_t context;           // firmware-side stream context id
    uint32_t fence;             // echoed in the completion
    uint32_t operating_mode;    // VEC/VDMC mode word
    uint32_t first_mb_in_slice; // (first_mb_y << 8) | first_mb_x
    uint32_t last_mb_in_frame;  // ((height_mbs - 1) << 8) | (width_mbs - 1)
    uint32_t flags;
};

static inline uint32_t msvdx_msg_size(const uint32_t* msg) {
    return msg[0] & 0xffu;
}

static inline uint32_t msvdx_msg_id(const uint32_t* msg) {
    return (msg[0] >> 8) & 0xffu;
}

static inline uint32_t msvdx_msg_words(uint32_t bytes) {
    return (bytes + 3u) / 4u;
}

static inline void msvdx_pad_msg_build(uint32_t* msg, uint32_t bytes) {
    msg[0] = (bytes & 0xffu) | (MSVDX_MSGID_PADDING << 8);
    msg[1] = 0u;
}

static inline int msvdx_render_msg_build(uint32_t* msg, const struct msvdx_render_params* p) {
    if (p->buffer_size > MSVDX_RENDER_BUFFER_SIZE_MAX) return -1;
    if (p->first_mb_in_slice > 0xffffu || p->last_mb_in_frame > 0xffffu) return -1;
    if (p->lldma_va & 3u) return -1;

    msg[0] = (MSVDX_RENDER_MSG_SIZE & 0xffu) |
             (MSVDX_MSGID_RENDER << 8) |
             ((p->buffer_size & MSVDX_RENDER_BUFFER_SIZE_MAX) << 16);
    msg[1] = p->mmu_ptd;
    msg[2] = p->lldma_va;
    msg[3] = p->context;
    msg[4] = p->fence;
    msg[5] = p->operating_mode;
    msg[6] = (p->first_mb_in_slice & 0xffffu) |
             ((p->last_mb_in_frame & 0xffffu) << 16);
    msg[7] = p->flags;
    return 0;
}

static inline void msvdx_test_msg_build(uint32_t* msg) {
    msg[0] = (4u & 0xffu) | (MSVDX_MSGID_TEST1 << 8);
}

static inline uint32_t msvdx_completed_fence(const uint32_t* msg) { return msg[1]; }
static inline uint32_t msvdx_completed_flags(const uint32_t* msg) { return msg[2]; }
static inline uint32_t msvdx_failed_fence(const uint32_t* msg) { return msg[1]; }
static inline uint32_t msvdx_failed_irqstatus(const uint32_t* msg) { return msg[2]; }
static inline uint32_t msvdx_deblock_required_context(const uint32_t* msg) { return msg[1]; }

// Ring arithmetic: strict comparison in msvdx_ring_fits() leaves one word unused
// so a full ring never aliases an empty ring (wr == rd).
static inline uint32_t msvdx_ring_words_free(uint32_t rd, uint32_t wr, uint32_t size) {
    return wr >= rd ? size - (wr - rd) : rd - wr;
}

static inline int msvdx_ring_fits(uint32_t rd, uint32_t wr, uint32_t size, uint32_t words) {
    return words < msvdx_ring_words_free(rd, wr, size);
}

static inline uint32_t msvdx_ring_pad_words(uint32_t wr, uint32_t size, uint32_t words) {
    return wr + words > size ? size - wr : 0u;
}

// Firmware image header (msvdx_fw.bin: 4 header words + text_size words + data_size words).
struct msvdx_fw_header {
    uint32_t ver;
    uint32_t text_size;
    uint32_t data_size;
    uint32_t data_location;
};

#define MSVDX_FW_VERSION            0x02u
#define MSVDX_MTX_DATA_BASE_CHECK   0x82880000u

static inline int msvdx_fw_header_bad(const struct msvdx_fw_header* h, size_t size) {
    if (size < sizeof(*h)) return 1;
    if (h->ver != MSVDX_FW_VERSION) return 1;
    if (h->text_size > (1u << 24) || h->data_size > (1u << 24)) return 1;
    const uint64_t want = sizeof(*h) + 4ull * h->text_size + 4ull * h->data_size;
    if (want != static_cast<uint64_t>(size)) return 1;
    if (h->data_location < MSVDX_MTX_DATA_BASE_CHECK) return 1;
    return 0;
}
