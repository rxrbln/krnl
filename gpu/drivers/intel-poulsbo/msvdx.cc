// Intel Poulsbo MSVDX/VXD hardware core implementation.
// Ported 1:1 from intel-poulsbo/driver/gma500/msvdx.c.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "msvdx.h"

namespace fb::poulsbo {

namespace {

inline uint32_t read_le32_unaligned(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

} // namespace

MsvdxErr MsvdxCore::wait_reg(uint32_t off, uint32_t want, uint32_t mask) const {
    for (uint32_t i = 0; i < kPollCount; ++i) {
        if ((rd(off) & mask) == want) return MsvdxErr::kOk;
        delay_us(kPollDelayUs);
    }
    return MsvdxErr::kTimeout;
}

MsvdxErr MsvdxCore::reset() {
    wr(MSVDX_CONTROL, MSVDX_SW_RESET_ALL);
    const MsvdxErr err = wait_reg(MSVDX_CONTROL, 0u, MSVDX_CONTROL_SOFT_RESET);
    if (err != MsvdxErr::kOk) return err;

    // Host IRQ stays masked; MSVDX_INTERRUPT_STATUS still latches for polling.
    wr(MSVDX_HOST_INTERRUPT_ENABLE, 0u);
    wr(MSVDX_INTERRUPT_CLEAR, 0xffffffffu);
    return MsvdxErr::kOk;
}

void MsvdxCore::rendec_program() {
    wr(MSVDX_RENDEC_BASE_ADDR0, MSVDX_VM_RENDEC_A);
    wr(MSVDX_RENDEC_BASE_ADDR1, MSVDX_VM_RENDEC_B);

    const uint32_t sizes = ((MSVDX_RENDEC_A_SIZE / 4096u) << MSVDX_RENDEC_BUF_SIZE0_SHIFT) |
                           ((MSVDX_RENDEC_B_SIZE / 4096u) << MSVDX_RENDEC_BUF_SIZE1_SHIFT);
    wr(MSVDX_RENDEC_BUFFER_SIZE, sizes);

    const uint32_t ctrl1 = (0u << MSVDX_RENDEC_CTRL1_DECODE_START_SHIFT) |
                           (1u << MSVDX_RENDEC_CTRL1_BURST_SIZE_W_SHIFT) |
                           (1u << MSVDX_RENDEC_CTRL1_BURST_SIZE_R_SHIFT) |
                           MSVDX_RENDEC_CTRL1_EXTERNAL_MEMORY;
    wr(MSVDX_RENDEC_CONTROL1, ctrl1);

    wr(MSVDX_RENDEC_CONTEXT0, MSVDX_RENDEC_CONTEXT_INIT);
    wr(MSVDX_RENDEC_CONTEXT1, MSVDX_RENDEC_CONTEXT_INIT);
    wr(MSVDX_RENDEC_CONTEXT2, MSVDX_RENDEC_CONTEXT_INIT);
    wr(MSVDX_RENDEC_CONTEXT3, MSVDX_RENDEC_CONTEXT_INIT);
    wr(MSVDX_RENDEC_CONTEXT4, MSVDX_RENDEC_CONTEXT_INIT);
    wr(MSVDX_RENDEC_CONTEXT5, MSVDX_RENDEC_CONTEXT_INIT);

    wr(MSVDX_RENDEC_CONTROL0, MSVDX_RENDEC_CTRL0_INITIALISE);
}

MsvdxErr MsvdxCore::hw_start() {
    if (!io_.rd || !io_.wr) return MsvdxErr::kInval;
    const MsvdxErr err = reset();
    if (err != MsvdxErr::kOk) return err;

    wr(MSVDX_MAN_CLK_ENABLE, MSVDX_CLK_ENABLE_ALL);
    // MMU_CONTROL0 requestor bits are bypasses: zero enables MMU translation.
    wr(MSVDX_MMU_CONTROL0, 0u);
    rendec_program();
    hw_up_ = true;
    return MsvdxErr::kOk;
}

void MsvdxCore::comms_reset() {
    const uint32_t flags = (rev_ >= MSVDX_POULSBO_D1) ? MSVDX_NODE_FLAGS_D1 : MSVDX_NODE_FLAGS_D0;

    wr(MSVDX_COMMS_OFFSET_FLAGS, flags);
    wr(MSVDX_COMMS_MSG_COUNTER, 0u);
    wr(MSVDX_COMMS_SIGNATURE, 0u);
    wr(MSVDX_COMMS_TO_HOST_RD_INDEX, 0u);
    wr(MSVDX_COMMS_TO_HOST_WRT_INDEX, 0u);
    wr(MSVDX_COMMS_TO_MTX_RD_INDEX, 0u);
    wr(MSVDX_COMMS_TO_MTX_WRT_INDEX, 0u);
    wr(MSVDX_COMMS_FW_STATUS, 0u);
}

void MsvdxCore::mtx_write_core_reg(uint32_t reg, uint32_t val) {
    wr(MSVDX_MTX_REGISTER_READ_WRITE_DATA, val);
    wr(MSVDX_MTX_REGISTER_READ_WRITE_REQUEST,
       reg & ~(MSVDX_MTX_RW_REQ_RNW | MSVDX_MTX_RW_REQ_DREADY));
    (void)wait_reg(MSVDX_MTX_REGISTER_READ_WRITE_REQUEST,
                   MSVDX_MTX_RW_REQ_DREADY, MSVDX_MTX_RW_REQ_DREADY);
}

MsvdxErr MsvdxCore::ram_xfer(uint32_t mem, uint32_t bank_size, uint32_t addr,
                             uint32_t words, const uint32_t* data, bool verify) {
    const uint32_t saved = rd(MSVDX_MTX_RAM_ACCESS_CONTROL);
    uint32_t cur_bank = ~0u;
    MsvdxErr err = MsvdxErr::kOk;

    if (wait_reg(MSVDX_MTX_RAM_ACCESS_STATUS, 1u, ~0u) != MsvdxErr::kOk) {
        return MsvdxErr::kTimeout;
    }

    for (uint32_t i = 0; i < words; ++i) {
        const uint32_t bank = mem + (addr / bank_size);
        if (bank != cur_bank) {
            const uint32_t ctrl = (bank << MSVDX_MTX_RAM_ACC_MCMID_SHIFT) |
                                  ((addr >> 2) << MSVDX_MTX_RAM_ACC_ADDR_SHIFT) |
                                  MSVDX_MTX_RAM_ACC_MCMAI |
                                  (verify ? MSVDX_MTX_RAM_ACC_MCMR : 0u);
            wr(MSVDX_MTX_RAM_ACCESS_CONTROL, ctrl);
            cur_bank = bank;
        }
        addr += 4u;

        if (!verify) wr(MSVDX_MTX_RAM_ACCESS_DATA_TRANSFER, data[i]);
        if (wait_reg(MSVDX_MTX_RAM_ACCESS_STATUS, 1u, ~0u) != MsvdxErr::kOk) {
            err = MsvdxErr::kTimeout;
            break;
        }
        if (verify && rd(MSVDX_MTX_RAM_ACCESS_DATA_TRANSFER) != data[i]) {
            err = MsvdxErr::kIo;
            break;
        }
    }
    wr(MSVDX_MTX_RAM_ACCESS_CONTROL, saved);
    return err;
}

MsvdxErr MsvdxCore::upload_and_boot_fw(const uint8_t* fw_data, size_t fw_len) {
    if (!fw_data || fw_len < sizeof(msvdx_fw_header)) return MsvdxErr::kInval;

    msvdx_fw_header hdr{};
    hdr.ver = read_le32_unaligned(fw_data + 0);
    hdr.text_size = read_le32_unaligned(fw_data + 4);
    hdr.data_size = read_le32_unaligned(fw_data + 8);
    hdr.data_location = read_le32_unaligned(fw_data + 12);
    if (msvdx_fw_header_bad(&hdr, fw_len)) return MsvdxErr::kInval;

    wr(MSVDX_MTX_SOFT_RESET, MSVDX_MTX_SOFT_RESET_BIT);
    comms_reset();

    const uint32_t bank_bits = (rd(MSVDX_MTX_RAM_BANK) & MSVDX_MTX_RAM_BANK_SIZE_MASK) >>
                               MSVDX_MTX_RAM_BANK_SIZE_SHIFT;
    if (bank_bits + 2u >= 31u) return MsvdxErr::kIo;
    const uint32_t bank_size = 1u << (bank_bits + 2u);
    if (!bank_size) return MsvdxErr::kIo;

    const auto* text = reinterpret_cast<const uint32_t*>(fw_data + sizeof(msvdx_fw_header));
    const uint32_t* data = text + hdr.text_size;

    MsvdxErr err = ram_xfer(MSVDX_MTX_CORE_CODE_MEM, bank_size,
                            MSVDX_MTX_PC_START - MSVDX_MTX_CODE_BASE,
                            hdr.text_size, text, false);
    if (err == MsvdxErr::kOk) {
        err = ram_xfer(MSVDX_MTX_CORE_DATA_MEM, bank_size,
                       hdr.data_location - MSVDX_MTX_DATA_BASE,
                       hdr.data_size, data, false);
    }
    if (err == MsvdxErr::kOk) {
        err = ram_xfer(MSVDX_MTX_CORE_CODE_MEM, bank_size,
                       MSVDX_MTX_PC_START - MSVDX_MTX_CODE_BASE,
                       hdr.text_size, text, true);
    }
    if (err == MsvdxErr::kOk) {
        err = ram_xfer(MSVDX_MTX_CORE_DATA_MEM, bank_size,
                       hdr.data_location - MSVDX_MTX_DATA_BASE,
                       hdr.data_size, data, true);
    }
    if (err != MsvdxErr::kOk) return err;

    mtx_write_core_reg(MSVDX_MTX_PC, MSVDX_MTX_PC_START);
    wr(MSVDX_MTX_ENABLE, MSVDX_MTX_ENABLE_BIT);

    return wait_reg(MSVDX_COMMS_SIGNATURE, MSVDX_COMMS_SIGNATURE_VALUE, ~0u);
}

MsvdxErr MsvdxCore::load_fw(const uint8_t* fw_data, size_t fw_len) {
    fw_loaded_ = false;
    fw_data_ = nullptr;
    fw_len_ = 0;
    const MsvdxErr err = upload_and_boot_fw(fw_data, fw_len);
    if (err == MsvdxErr::kOk) {
        fw_data_ = fw_data;
        fw_len_ = fw_len;
        fw_loaded_ = true;
    }
    return err;
}

MsvdxErr MsvdxCore::init(const MsvdxIo& io, uint8_t rev_id, const uint8_t* fw_data, size_t fw_len) {
    attach(io, rev_id);
    MsvdxErr err = hw_start();
    if (err != MsvdxErr::kOk) return err;
    if (fw_data && fw_len) {
        err = load_fw(fw_data, fw_len);
        if (err != MsvdxErr::kOk) {
            wr(MSVDX_MAN_CLK_ENABLE, MSVDX_CLK_ENABLE_MINIMAL);
            return err;
        }
    }
    wr(MSVDX_MAN_CLK_ENABLE, MSVDX_CLK_ENABLE_MINIMAL);
    return MsvdxErr::kOk;
}

MsvdxErr MsvdxCore::mtx_send(const uint32_t* msg) {
    const uint32_t words = msvdx_msg_words(msvdx_msg_size(msg));
    if (!words || words > MSVDX_NUM_WORDS_MTX_BUF) return MsvdxErr::kInval;

    // The ring lives in VEC local RAM, which requires clocks on.
    wr(MSVDX_MAN_CLK_ENABLE, MSVDX_CLK_ENABLE_ALL);

    const uint32_t rd_idx = rd(MSVDX_COMMS_TO_MTX_RD_INDEX);
    uint32_t wr_idx = rd(MSVDX_COMMS_TO_MTX_WRT_INDEX);
    if (rd_idx >= MSVDX_NUM_WORDS_MTX_BUF || wr_idx >= MSVDX_NUM_WORDS_MTX_BUF) {
        return MsvdxErr::kIo;
    }

    const uint32_t pad = msvdx_ring_pad_words(wr_idx, MSVDX_NUM_WORDS_MTX_BUF, words);
    if (pad) {
        // Filling the tail while rd == 0 would leave wr == rd (aliases empty ring).
        if (!rd_idx || !msvdx_ring_fits(rd_idx, wr_idx, MSVDX_NUM_WORDS_MTX_BUF, pad + words)) {
            return MsvdxErr::kBusy;
        }
        uint32_t padmsg[2]{};
        msvdx_pad_msg_build(padmsg, pad << 2);
        for (uint32_t i = 0; i < pad; ++i, ++wr_idx) {
            wr(MSVDX_COMMS_TO_MTX_BUF + (wr_idx << 2), i ? 0u : padmsg[0]);
        }
        wr_idx = 0u;
        wr(MSVDX_COMMS_TO_MTX_WRT_INDEX, wr_idx);
    }

    if (!msvdx_ring_fits(rd_idx, wr_idx, MSVDX_NUM_WORDS_MTX_BUF, words)) {
        return MsvdxErr::kBusy;
    }

    for (uint32_t i = 0; i < words; ++i) {
        wr(MSVDX_COMMS_TO_MTX_BUF + (wr_idx << 2), msg[i]);
        if (++wr_idx == MSVDX_NUM_WORDS_MTX_BUF) wr_idx = 0u;
    }
    wr(MSVDX_COMMS_TO_MTX_WRT_INDEX, wr_idx);

    wr(MSVDX_MAN_CLK_ENABLE, MSVDX_CLK_ENABLE_ALL);
    wr(MSVDX_MTX_KICKI, 1u);
    return MsvdxErr::kOk;
}

MsvdxErr MsvdxCore::mtx_recv(uint32_t* msg, uint32_t max_words) {
    uint32_t rd_idx = rd(MSVDX_COMMS_TO_HOST_RD_INDEX);
    const uint32_t wr_idx = rd(MSVDX_COMMS_TO_HOST_WRT_INDEX);
    if (rd_idx == wr_idx) return MsvdxErr::kAgain;
    if (rd_idx >= MSVDX_NUM_WORDS_HOST_BUF || wr_idx >= MSVDX_NUM_WORDS_HOST_BUF) {
        return MsvdxErr::kIo;
    }

    msg[0] = rd(MSVDX_COMMS_TO_HOST_BUF + (rd_idx << 2));
    const uint32_t words = msvdx_msg_words(msvdx_msg_size(msg));
    if (!words || words > max_words) return MsvdxErr::kIo;
    if (++rd_idx >= MSVDX_NUM_WORDS_HOST_BUF) rd_idx = 0u;

    for (uint32_t i = 1; i < words; ++i) {
        msg[i] = rd(MSVDX_COMMS_TO_HOST_BUF + (rd_idx << 2));
        if (++rd_idx >= MSVDX_NUM_WORDS_HOST_BUF) rd_idx = 0u;
    }
    wr(MSVDX_COMMS_TO_HOST_RD_INDEX, rd_idx);
    return MsvdxErr::kOk;
}

MsvdxErr MsvdxCore::poll_msg(uint32_t* msg, uint32_t max_words) {
    const uint32_t stat = rd(MSVDX_INTERRUPT_STATUS);
    if (stat & MSVDX_INT_MMU_FAULT_MASK) {
        wr(MSVDX_INTERRUPT_CLEAR, stat);
        return MsvdxErr::kFault;
    }
    if (stat & MSVDX_INT_MTX_MASK) {
        wr(MSVDX_INTERRUPT_CLEAR, MSVDX_INT_MTX_MASK);
    }
    return mtx_recv(msg, max_words);
}

MsvdxErr MsvdxCore::ping(uint32_t timeout_ms, uint32_t& reply_id) {
    reply_id = 0u;
    if (!hw_up_ || !fw_loaded_) return MsvdxErr::kNoDev;

    uint32_t out[2] = {0u, 0u};
    msvdx_test_msg_build(out);
    MsvdxErr err = mtx_send(out);
    if (err != MsvdxErr::kOk) return err;

    const uint64_t start = now_us();
    const uint64_t limit_us = uint64_t{timeout_ms ? timeout_ms : 1000u} * 1000ull;
    uint32_t reply[MSVDX_NUM_WORDS_HOST_BUF]{};

    for (uint32_t iter = 0; ; ++iter) {
        err = poll_msg(reply, MSVDX_NUM_WORDS_HOST_BUF);
        if (err == MsvdxErr::kOk) {
            reply_id = msvdx_msg_id(reply);
            return MsvdxErr::kOk;
        }
        if (err != MsvdxErr::kAgain) return err;
        // Firmware v2 consumes TEST1 and does not reply.
        if (rd(MSVDX_COMMS_TO_MTX_RD_INDEX) == rd(MSVDX_COMMS_TO_MTX_WRT_INDEX)) {
            reply_id = 0u;
            return MsvdxErr::kOk;
        }
        if (io_.now_us ? (now_us() - start >= limit_us) : (iter >= limit_us / 100u)) {
            return MsvdxErr::kTimeout;
        }
        delay_us(100u);
    }
}

MsvdxErr MsvdxCore::recover() {
    if (!fw_data_ || !fw_len_) return MsvdxErr::kNoDev;
    MsvdxErr err = hw_start();
    if (err != MsvdxErr::kOk) return err;
    err = upload_and_boot_fw(fw_data_, fw_len_);
    if (err != MsvdxErr::kOk) {
        fw_loaded_ = false;
        return err;
    }
    fw_loaded_ = true;
    return MsvdxErr::kOk;
}

bool MsvdxCore::batch_reply(const uint32_t* msg, uint32_t last_fence, MsvdxBatchResult& out) {
    const uint32_t id = msvdx_msg_id(msg);
    switch (id) {
    case MSVDX_MSGID_CMD_COMPLETED:
    case MSVDX_MSGID_CMD_COMPLETED_BATCH:
        if (msvdx_completed_fence(msg) != last_fence) return false;
        out.status = MSVDX_DECODE_COMPLETED;
        break;
    case MSVDX_MSGID_DEBLOCK_REQUIRED:
        // Back end is held until the end-of-slice word is read from RENDEC.
        (void)rd(MSVDX_RENDEC_READ_DATA);
        return false;
    case MSVDX_MSGID_CMD_HW_PANIC:
        out.status = MSVDX_DECODE_PANIC;
        out.irq_status = msvdx_failed_irqstatus(msg);
        break;
    case MSVDX_MSGID_CMD_FAILED:
    case MSVDX_MSGID_CMD_UNSUPPORTED:
        out.status = MSVDX_DECODE_FAILED;
        out.irq_status = msvdx_failed_irqstatus(msg);
        break;
    default:
        return false;
    }
    out.fw_msg_id = id;
    return true;
}

MsvdxErr MsvdxCore::run_batch(uint32_t* msgs, uint32_t count, uint32_t ptd, bool fresh,
                              uint32_t timeout_ms, MsvdxBatchResult& out) {
    out = {};
    if (!hw_up_ || !fw_loaded_) return MsvdxErr::kNoDev;
    if (!msgs || !count || count > MSVDX_DECODE_MSGS_MAX / MSVDX_RENDER_MSG_SIZE) {
        return MsvdxErr::kInval;
    }

    if (needs_reset_ || fresh) {
        const MsvdxErr rerr = recover();
        if (rerr != MsvdxErr::kOk) {
            needs_reset_ = true;
            return rerr;
        }
        needs_reset_ = false;
    }

    const uint64_t start = now_us();
    const uint64_t limit_us = uint64_t{timeout_ms ? timeout_ms : 1000u} * 1000ull;
    uint32_t reply[MSVDX_NUM_WORDS_HOST_BUF]{};
    uint32_t sent = 0u;
    const uint32_t last_fence = fence_next_ + count;
    MsvdxErr err = MsvdxErr::kOk;

    for (uint32_t iter = 0; ; ++iter) {
        while (sent < count) {
            uint32_t* msg = msgs + sent * (MSVDX_RENDER_MSG_SIZE / 4u);
            msg[MSVDX_RENDER_WORD_MMUPTD] = ptd;
            msg[MSVDX_RENDER_WORD_FENCE] = ++fence_next_;
            err = mtx_send(msg);
            if (err == MsvdxErr::kBusy) {
                --fence_next_;
                err = MsvdxErr::kOk;
                break;
            }
            if (err != MsvdxErr::kOk) goto done;
            ++sent;
        }

        err = poll_msg(reply, MSVDX_NUM_WORDS_HOST_BUF);
        if (err == MsvdxErr::kOk) {
            if (batch_reply(reply, last_fence, out)) break;
            continue;
        }
        if (err == MsvdxErr::kFault) {
            out.mmu_fault = true;
            out.mmu_status = rd(MSVDX_MMU_STATUS);
            goto done;
        }
        if (err != MsvdxErr::kAgain) goto done;

        err = MsvdxErr::kOk;
        if (io_.now_us ? (now_us() - start >= limit_us) : (iter >= limit_us / 100u)) {
            out.status = MSVDX_DECODE_TIMEOUT;
            out.irq_status = rd(MSVDX_INTERRUPT_STATUS);
            break;
        }
        delay_us(100u);
    }

done:
    if (err != MsvdxErr::kOk || out.status != MSVDX_DECODE_COMPLETED) {
        needs_reset_ = true;
        out.entdec_info = rd(MSVDX_VEC_ENTDEC_INFORMATION);
        out.sr_bytes = rd(MSVDX_VEC_SHIFTREG_BYTE_COUNT);
        out.vdmc_err = rd(MSVDX_VDMC_ERROR_STATUS);
        out.vdmc_mb = rd(MSVDX_VDMC_MACROBLOCK_NUMBER);
    } else if ((rd(MSVDX_COMMS_FW_STATUS) & MSVDX_FW_STATUS_HW_IDLE) &&
               rd(MSVDX_COMMS_TO_MTX_RD_INDEX) == rd(MSVDX_COMMS_TO_MTX_WRT_INDEX)) {
        wr(MSVDX_MAN_CLK_ENABLE, MSVDX_CLK_ENABLE_MINIMAL);
    }
    return err;
}

void MsvdxCore::stop() {
    if (!hw_up_) return;
    (void)reset();
    wr(MSVDX_MAN_CLK_ENABLE, 0u);
    hw_up_ = false;
    fw_loaded_ = false;
    needs_reset_ = false;
}

} // namespace fb::poulsbo
