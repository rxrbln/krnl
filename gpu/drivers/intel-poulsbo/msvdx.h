// Intel Poulsbo MSVDX/VXD hardware core (reset, clocks, RENDEC, MTX firmware, message ring).
// Bus- and OS-agnostic via MsvdxIo so both the Poulsbo driver and host unit tests run identical code.
//
// Ported 1:1 from intel-poulsbo/driver/gma500/msvdx.c.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "msvdx_msg.h"
#include "msvdx_reg.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::poulsbo {

struct MsvdxIo {
    void* ctx = nullptr;
    uint32_t (*rd)(void* ctx, uint32_t off) = nullptr;
    void (*wr)(void* ctx, uint32_t off, uint32_t val) = nullptr;
    void (*delay_us)(void* ctx, uint32_t us) = nullptr;
    uint64_t (*now_us)(void* ctx) = nullptr;
};

struct MsvdxBatchResult {
    uint32_t status = MSVDX_DECODE_COMPLETED;
    uint32_t fw_msg_id = 0;
    uint32_t irq_status = 0;
    uint32_t mmu_status = 0;
    uint32_t entdec_info = 0;
    uint32_t sr_bytes = 0;
    uint32_t vdmc_err = 0;
    uint32_t vdmc_mb = 0;
    bool mmu_fault = false;
};

enum class MsvdxErr : int32_t {
    kOk = 0,
    kInval = -1,
    kBusy = -2,
    kAgain = -3,
    kTimeout = -4,
    kFault = -5,
    kIo = -6,
    kNoDev = -7,
};

class MsvdxCore {
public:
    static constexpr uint32_t kPollCount = 1000u;
    static constexpr uint32_t kPollDelayUs = 100u;

    void attach(const MsvdxIo& io, uint8_t rev_id) {
        io_ = io;
        rev_ = rev_id;
        hw_up_ = false;
        fw_loaded_ = false;
        needs_reset_ = false;
        fence_next_ = 0;
        fw_data_ = nullptr;
        fw_len_ = 0;
    }

    // Bring up block: reset, clocks on, MMU enabled, RENDEC configured.
    MsvdxErr hw_start();

    // Validate, upload, readback-verify, and boot msvdx_fw.bin.
    // Caller must keep fw_data alive for recovery reloads until stop().
    MsvdxErr load_fw(const uint8_t* fw_data, size_t fw_len);

    // Full bring-up: hw_start() + load_fw() + drop clocks to minimal.
    MsvdxErr init(const MsvdxIo& io, uint8_t rev_id, const uint8_t* fw_data, size_t fw_len);

    // Post one message to the MTX ring (with wrap padding and kick).
    MsvdxErr mtx_send(const uint32_t* msg);

    // Read one reply from the host ring, or kAgain if empty.
    MsvdxErr mtx_recv(uint32_t* msg, uint32_t max_words);

    // Poll interrupt status (checking MMU faults) then read one reply.
    MsvdxErr poll_msg(uint32_t* msg, uint32_t max_words);

    // Send FW_VA_TEST1 and wait for firmware to consume or answer it.
    MsvdxErr ping(uint32_t timeout_ms, uint32_t& reply_id);

    // Execute a batch of FW_VA_RENDER messages with automatic fault/fresh recovery.
    MsvdxErr run_batch(uint32_t* msgs, uint32_t count, uint32_t ptd, bool fresh,
                       uint32_t timeout_ms, MsvdxBatchResult& out);

    // Reset and gate clocks off.
    void stop();

    bool hw_up() const { return hw_up_; }
    bool fw_loaded() const { return fw_loaded_; }
    bool needs_reset() const { return needs_reset_; }
    uint8_t rev() const { return rev_; }
    uint32_t fence_next() const { return fence_next_; }

private:
    uint32_t rd(uint32_t off) const { return io_.rd(io_.ctx, off); }
    void wr(uint32_t off, uint32_t val) const { io_.wr(io_.ctx, off, val); }
    void delay_us(uint32_t us) const { if (io_.delay_us) io_.delay_us(io_.ctx, us); }
    uint64_t now_us() const { return io_.now_us ? io_.now_us(io_.ctx) : 0u; }

    MsvdxErr wait_reg(uint32_t off, uint32_t want, uint32_t mask) const;
    MsvdxErr reset();
    void rendec_program();
    void comms_reset();
    void mtx_write_core_reg(uint32_t reg, uint32_t val);
    MsvdxErr ram_xfer(uint32_t mem, uint32_t bank_size, uint32_t addr,
                      uint32_t words, const uint32_t* data, bool verify);
    MsvdxErr upload_and_boot_fw(const uint8_t* fw_data, size_t fw_len);
    MsvdxErr recover();
    bool batch_reply(const uint32_t* msg, uint32_t last_fence, MsvdxBatchResult& out);

    MsvdxIo io_{};
    uint8_t rev_ = 0;
    bool hw_up_ = false;
    bool fw_loaded_ = false;
    bool needs_reset_ = false;
    uint32_t fence_next_ = 0;
    const uint8_t* fw_data_ = nullptr;
    size_t fw_len_ = 0;
};

} // namespace fb::poulsbo
