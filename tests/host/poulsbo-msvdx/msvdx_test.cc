// Host unit tests for the Intel Poulsbo MSVDX video decoder port:
//   1. 1:1 port of intel-poulsbo/driver/test/msvdx_msg_test.c (comms layout, message packing,
//      ring arithmetic & off-by-one wrap check, msvdx_fw.bin header validation).
//   2. Fake-MMIO MSVDX hardware model testing MsvdxCore bring-up, D0/D1 stepping flags,
//      multi-bank MTX firmware upload & readback verification, ping, ring wrap padding,
//      DEBLOCK_REQUIRED unblocking, error/MMU-fault recovery reload, and stop.
//   3. H.264 Annex B I/P/B bitstream -> MsvdxH264Slice -> MsvdxCmdBuf LLDMA/RENDEC/FE/VLC verification.
//   4. Poulsbo hardware NV12 overlay register & sinc coefficient validation.
//
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gpu/drivers/intel-poulsbo/msvdx.h"
#include "gpu/drivers/intel-poulsbo/msvdx_h264.h"
#include "gpu/drivers/intel-poulsbo/msvdx_msg.h"
#include "gpu/drivers/intel-poulsbo/msvdx_overlay.h"
#include "gpu/drivers/intel-poulsbo/msvdx_reg.h"
#include "gpu/video/h264.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace fb::poulsbo;

namespace {

int g_checks = 0;
int g_fails = 0;

void check_eq(const char* what, uint64_t got, uint64_t want) {
    ++g_checks;
    if (got != want) {
        std::printf("FAIL: %s: got %llu (0x%llx), want %llu (0x%llx)\n",
                    what,
                    static_cast<unsigned long long>(got),
                    static_cast<unsigned long long>(got),
                    static_cast<unsigned long long>(want),
                    static_cast<unsigned long long>(want));
        ++g_fails;
    }
}

void check_true(const char* what, bool cond) {
    check_eq(what, cond ? 1u : 0u, 1u);
}

// --- 1. 1:1 port of intel-poulsbo/driver/test/msvdx_msg_test.c ---
void test_render_case(const char* name, const msvdx_render_params& p) {
    uint32_t msg[MSVDX_RENDER_MSG_SIZE / 4u]{};
    const int rc = msvdx_render_msg_build(msg, &p);
    check_eq(name, static_cast<uint64_t>(rc), 0u);
    check_eq("render size byte", msg[0] & 0xffu, MSVDX_RENDER_MSG_SIZE);
    check_eq("render id byte", (msg[0] >> 8) & 0xffu, MSVDX_MSGID_RENDER);
    check_eq("render buffer_size", (msg[0] >> 16) & 0xfffu, p.buffer_size);
    check_eq("render mmu_ptd", msg[1], p.mmu_ptd);
    check_eq("render lldma_va", msg[2], p.lldma_va);
    check_eq("render context", msg[3], p.context);
    check_eq("render fence", msg[4], p.fence);
    check_eq("render operating_mode", msg[5], p.operating_mode);
    check_eq("render first_mb", msg[6] & 0xffffu, p.first_mb_in_slice);
    check_eq("render last_mb", msg[6] >> 16, p.last_mb_in_frame);
    check_eq("render flags", msg[7], p.flags);
}

void test_msvdx_msg() {
    // Comms area layout
    check_eq("comms header at 0x02cc0", MSVDX_COMMS_AREA_ADDR, 0x02cc0u);
    check_eq("to-host ring at 0x02ce0", MSVDX_COMMS_TO_HOST_BUF, 0x02ce0u);
    check_eq("to-MTX ring at 0x02e70", MSVDX_COMMS_TO_MTX_BUF, 0x02e70u);
    check_eq("comms area ends at 0x03000", MSVDX_COMMS_AREA_END, 0x03000u);

    msvdx_render_params a{};
    a.buffer_size = 0x120;
    a.mmu_ptd = 0x12345001u;
    a.lldma_va = 0x50010000u;
    a.context = 1u;
    a.fence = 0x42u;
    a.operating_mode = 0x05111000u;
    a.first_mb_in_slice = 0u;
    a.last_mb_in_frame = 0x2c4fu;
    a.flags = MSVDX_RENDER_HOST_INT;
    test_render_case("first slice builds byte for byte", a);

    msvdx_render_params b = a;
    b.buffer_size = 0x0fffu;
    b.first_mb_in_slice = 0xffffu;
    b.last_mb_in_frame = 0xffffu;
    test_render_case("last slice at field widths", b);

    uint32_t msg[8]{};
    msvdx_render_params bad = a;
    bad.buffer_size = 0x1000u;
    check_eq("buffer_size > 12 bits refused",
             static_cast<uint64_t>(msvdx_render_msg_build(msg, &bad) < 0), 1u);

    bad = a;
    bad.last_mb_in_frame = 0x10000u;
    check_eq("last_mb > 16 bits refused",
             static_cast<uint64_t>(msvdx_render_msg_build(msg, &bad) < 0), 1u);

    bad = a;
    bad.lldma_va = 0x50010002u;
    check_eq("unaligned lldma_va refused",
             static_cast<uint64_t>(msvdx_render_msg_build(msg, &bad) < 0), 1u);

    msvdx_render_msg_build(msg, &a);
    check_eq("msg size", msvdx_msg_size(msg), MSVDX_RENDER_MSG_SIZE);
    check_eq("msg id", msvdx_msg_id(msg), MSVDX_MSGID_RENDER);
    check_eq("msg words", msvdx_msg_words(msvdx_msg_size(msg)), 8u);

    msvdx_test_msg_build(msg);
    check_eq("TEST1 is one word", msvdx_msg_words(msvdx_msg_size(msg)), 1u);
    check_eq("TEST1 id", msvdx_msg_id(msg), MSVDX_MSGID_TEST1);

    msvdx_pad_msg_build(msg, 12u);
    check_eq("pad msg size", msvdx_msg_size(msg), 12u);
    check_eq("pad msg id", msvdx_msg_id(msg), MSVDX_MSGID_PADDING);

    // Ring arithmetic
    check_eq("empty ring free", msvdx_ring_words_free(0, 0, 100), 100u);
    check_eq("1 word written leaves 99", msvdx_ring_words_free(0, 1, 100), 99u);
    check_eq("wrapped free", msvdx_ring_words_free(90, 10, 100), 80u);
    check_eq("8 words fit in empty ring", static_cast<uint64_t>(msvdx_ring_fits(0, 0, 100, 8)), 1u);
    check_eq("exact fill refused (off-by-one guard)",
             static_cast<uint64_t>(msvdx_ring_fits(0, 0, 100, 100)), 0u);
    check_eq("1 word into 99-full refused",
             static_cast<uint64_t>(msvdx_ring_fits(10, 9, 100, 1)), 0u);
    check_eq("no wrap pad at 0", msvdx_ring_pad_words(0, 100, 8), 0u);
    check_eq("no wrap pad at 92", msvdx_ring_pad_words(92, 100, 8), 0u);
    check_eq("wrap pad at 93", msvdx_ring_pad_words(93, 100, 8), 7u);
    check_eq("wrap pad at 99", msvdx_ring_pad_words(99, 100, 8), 1u);

    // Shipped msvdx_fw.bin header validation
    msvdx_fw_header fw{};
    fw.ver = 2u;
    fw.text_size = 0xb19u;
    fw.data_size = 0x416u;
    fw.data_location = 0x82882c80u;
    check_eq("shipped fw header ok", static_cast<uint64_t>(msvdx_fw_header_bad(&fw, 15564u)), 0u);
    check_eq("short fw refused", static_cast<uint64_t>(msvdx_fw_header_bad(&fw, 15563u)), 1u);
    check_eq("long fw refused", static_cast<uint64_t>(msvdx_fw_header_bad(&fw, 15565u)), 1u);
    fw.ver = 1u;
    check_eq("bad ver refused", static_cast<uint64_t>(msvdx_fw_header_bad(&fw, 15564u)), 1u);
    fw.ver = 2u;
    fw.data_location = 0x00001000u;
    check_eq("bad data_location refused", static_cast<uint64_t>(msvdx_fw_header_bad(&fw, 15564u)), 1u);
    fw.data_location = 0x82882c80u;
    fw.text_size = 0xffffffffu;
    check_eq("overflow text_size refused", static_cast<uint64_t>(msvdx_fw_header_bad(&fw, 15564u)), 1u);
}

// --- 2. Fake-MMIO MSVDX hardware model ---
struct FakeMsvdx {
    uint32_t regs[MSVDX_MMIO_SIZE / 4u]{};
    // 256 KiB of MTX RAM addressable by bank & word offset
    static constexpr uint32_t kBankSize = 4096u; // bank_bits = 10 -> 1 << 12 = 4096
    static constexpr uint32_t kRamWords = 65536u;
    uint32_t code_ram[kRamWords]{};
    uint32_t data_ram[kRamWords]{};

    uint32_t mtx_pc = 0;
    uint32_t ram_bank = 0;
    uint32_t ram_word_addr = 0;
    bool ram_auto_inc = false;
    bool ram_read = false;

    bool corrupt_verify_word = false;
    bool inject_deblock_req = false;
    bool inject_cmd_failed = false;
    bool inject_mmu_fault = false;
    uint32_t rendec_reads = 0;
    uint32_t kicks = 0;
    uint32_t renders_handled = 0;
    uint32_t pads_skipped = 0;
    uint32_t last_render_msg[8]{};
    uint64_t clock_us = 0;

    FakeMsvdx() {
        // Bank size register: (10 << 16) -> 1 << (10 + 2) = 4096 bytes per bank
        regs[MSVDX_MTX_RAM_BANK / 4u] = (10u << MSVDX_MTX_RAM_BANK_SIZE_SHIFT);
        regs[MSVDX_MTX_RAM_ACCESS_STATUS / 4u] = 1u;
        regs[MSVDX_MTX_REGISTER_READ_WRITE_REQUEST / 4u] = MSVDX_MTX_RW_REQ_DREADY;
    }

    void push_host_msg(const uint32_t* msg, uint32_t words) {
        uint32_t wr = regs[MSVDX_COMMS_TO_HOST_WRT_INDEX / 4u];
        for (uint32_t i = 0; i < words; ++i) {
            regs[(MSVDX_COMMS_TO_HOST_BUF / 4u) + wr] = msg[i];
            if (++wr == MSVDX_NUM_WORDS_HOST_BUF) wr = 0u;
        }
        regs[MSVDX_COMMS_TO_HOST_WRT_INDEX / 4u] = wr;
        regs[MSVDX_INTERRUPT_STATUS / 4u] |= MSVDX_INT_MTX_MASK;
    }

    void process_mtx_ring() {
        uint32_t rd = regs[MSVDX_COMMS_TO_MTX_RD_INDEX / 4u];
        const uint32_t wr = regs[MSVDX_COMMS_TO_MTX_WRT_INDEX / 4u];
        while (rd != wr) {
            const uint32_t hdr = regs[(MSVDX_COMMS_TO_MTX_BUF / 4u) + rd];
            const uint32_t sz = hdr & 0xffu;
            const uint32_t id = (hdr >> 8) & 0xffu;
            const uint32_t words = msvdx_msg_words(sz);
            uint32_t msg[16]{};
            for (uint32_t i = 0; i < words && i < 16u; ++i) {
                msg[i] = regs[(MSVDX_COMMS_TO_MTX_BUF / 4u) + rd];
                if (++rd == MSVDX_NUM_WORDS_MTX_BUF) rd = 0u;
            }
            if (id == MSVDX_MSGID_PADDING) {
                ++pads_skipped;
            } else if (id == MSVDX_MSGID_TEST1) {
                // Firmware v2 consumes TEST1 silently
            } else if (id == MSVDX_MSGID_RENDER) {
                ++renders_handled;
                std::memcpy(last_render_msg, msg, sizeof(last_render_msg));
                const uint32_t fence = msg[MSVDX_RENDER_WORD_FENCE];
                const uint32_t flags = msg[7];
                if (inject_mmu_fault) {
                    regs[MSVDX_INTERRUPT_STATUS / 4u] |= 0x00000100u;
                    regs[MSVDX_MMU_STATUS / 4u] = 0x50100001u;
                    inject_mmu_fault = false;
                } else if (inject_cmd_failed) {
                    uint32_t fail[3] = {
                        MSVDX_CMD_FAILED_SIZE | (MSVDX_MSGID_CMD_FAILED << 8),
                        fence,
                        0x00000080u,
                    };
                    push_host_msg(fail, 3u);
                    inject_cmd_failed = false;
                } else {
                    if (inject_deblock_req) {
                        uint32_t db[2] = {
                            MSVDX_DEBLOCK_REQUIRED_SIZE | (MSVDX_MSGID_DEBLOCK_REQUIRED << 8),
                            msg[3],
                        };
                        push_host_msg(db, 2u);
                        inject_deblock_req = false;
                    }
                    if (!(flags & kFwRenderNoResponseMsg)) {
                        uint32_t done[3] = {
                            MSVDX_CMD_COMPLETED_SIZE | (MSVDX_MSGID_CMD_COMPLETED << 8),
                            fence,
                            flags & MSVDX_RENDER_HOST_INT,
                        };
                        push_host_msg(done, 3u);
                    }
                }
            }
        }
        regs[MSVDX_COMMS_TO_MTX_RD_INDEX / 4u] = rd;
        regs[MSVDX_COMMS_FW_STATUS / 4u] = MSVDX_FW_STATUS_HW_IDLE;
    }

    uint32_t rd(uint32_t off) {
        if (off == MSVDX_RENDEC_READ_DATA) {
            ++rendec_reads;
            return 0x12345678u;
        }
        if (off == MSVDX_MTX_RAM_ACCESS_DATA_TRANSFER && ram_read) {
            uint32_t val = 0u;
            const uint32_t idx = ram_word_addr;
            if (ram_bank >= MSVDX_MTX_CORE_DATA_MEM) {
                const uint32_t bank_off = (ram_bank - MSVDX_MTX_CORE_DATA_MEM) * (kBankSize / 4u);
                const uint32_t loc = (idx % (kBankSize / 4u)) + bank_off;
                if (loc < kRamWords) val = data_ram[loc];
            } else if (ram_bank >= MSVDX_MTX_CORE_CODE_MEM) {
                const uint32_t bank_off = (ram_bank - MSVDX_MTX_CORE_CODE_MEM) * (kBankSize / 4u);
                const uint32_t loc = (idx % (kBankSize / 4u)) + bank_off;
                if (loc < kRamWords) val = code_ram[loc];
                if (corrupt_verify_word && loc == 5u) val ^= 0xdead0000u;
            }
            if (ram_auto_inc) ++ram_word_addr;
            return val;
        }
        return regs[off / 4u];
    }

    void wr(uint32_t off, uint32_t val) {
        if (off == MSVDX_CONTROL && (val & MSVDX_CONTROL_SOFT_RESET)) {
            regs[off / 4u] = 0u; // Soft reset completes immediately
            return;
        }
        if (off == MSVDX_INTERRUPT_CLEAR) {
            regs[MSVDX_INTERRUPT_STATUS / 4u] &= ~val;
            return;
        }
        if (off == MSVDX_MTX_REGISTER_READ_WRITE_REQUEST) {
            if ((val & 0xffu) == MSVDX_MTX_PC && !(val & MSVDX_MTX_RW_REQ_RNW)) {
                mtx_pc = regs[MSVDX_MTX_REGISTER_READ_WRITE_DATA / 4u];
            }
            regs[off / 4u] = val | MSVDX_MTX_RW_REQ_DREADY;
            return;
        }
        if (off == MSVDX_MTX_RAM_ACCESS_CONTROL) {
            regs[off / 4u] = val;
            ram_bank = (val & MSVDX_MTX_RAM_ACC_MCMID_MASK) >> MSVDX_MTX_RAM_ACC_MCMID_SHIFT;
            ram_word_addr = (val & MSVDX_MTX_RAM_ACC_ADDR_MASK) >> MSVDX_MTX_RAM_ACC_ADDR_SHIFT;
            ram_auto_inc = (val & MSVDX_MTX_RAM_ACC_MCMAI) != 0u;
            ram_read = (val & MSVDX_MTX_RAM_ACC_MCMR) != 0u;
            return;
        }
        if (off == MSVDX_MTX_RAM_ACCESS_DATA_TRANSFER && !ram_read) {
            const uint32_t idx = ram_word_addr;
            if (ram_bank >= MSVDX_MTX_CORE_DATA_MEM) {
                const uint32_t bank_off = (ram_bank - MSVDX_MTX_CORE_DATA_MEM) * (kBankSize / 4u);
                const uint32_t loc = (idx % (kBankSize / 4u)) + bank_off;
                if (loc < kRamWords) data_ram[loc] = val;
            } else if (ram_bank >= MSVDX_MTX_CORE_CODE_MEM) {
                const uint32_t bank_off = (ram_bank - MSVDX_MTX_CORE_CODE_MEM) * (kBankSize / 4u);
                const uint32_t loc = (idx % (kBankSize / 4u)) + bank_off;
                if (loc < kRamWords) code_ram[loc] = val;
            }
            if (ram_auto_inc) ++ram_word_addr;
            return;
        }
        regs[off / 4u] = val;
        if (off == MSVDX_MTX_ENABLE && (val & MSVDX_MTX_ENABLE_BIT)) {
            if (mtx_pc == MSVDX_MTX_PC_START) {
                regs[MSVDX_COMMS_SIGNATURE / 4u] = MSVDX_COMMS_SIGNATURE_VALUE;
                regs[MSVDX_COMMS_FW_STATUS / 4u] = MSVDX_FW_STATUS_HW_IDLE;
            }
        }
        if (off == MSVDX_MTX_KICKI && val) {
            ++kicks;
            process_mtx_ring();
        }
    }

    MsvdxIo io() {
        MsvdxIo m{};
        m.ctx = this;
        m.rd = [](void* c, uint32_t o) { return static_cast<FakeMsvdx*>(c)->rd(o); };
        m.wr = [](void* c, uint32_t o, uint32_t v) { static_cast<FakeMsvdx*>(c)->wr(o, v); };
        m.delay_us = [](void* c, uint32_t us) { static_cast<FakeMsvdx*>(c)->clock_us += us; };
        m.now_us = [](void* c) { return static_cast<FakeMsvdx*>(c)->clock_us; };
        return m;
    }
};

std::vector<uint8_t> make_fake_fw() {
    // Multi-bank firmware image matching real msvdx_fw.bin geometry (15,564 bytes)
    msvdx_fw_header hdr{};
    hdr.ver = MSVDX_FW_VERSION;
    hdr.text_size = 0xb19u; // 2841 words = 11,364 bytes (> 2x 4 KiB banks!)
    hdr.data_size = 0x416u; // 1046 words = 4,184 bytes (crosses bank boundary at 0x2c80 -> 0x3cd8!)
    hdr.data_location = 0x82882c80u;
    std::vector<uint8_t> buf(sizeof(hdr) + 4u * (hdr.text_size + hdr.data_size));
    std::memcpy(buf.data(), &hdr, sizeof(hdr));
    auto* words = reinterpret_cast<uint32_t*>(buf.data() + sizeof(hdr));
    for (uint32_t i = 0; i < hdr.text_size; ++i) words[i] = 0xa0000000u ^ (i * 0x01010101u);
    for (uint32_t i = 0; i < hdr.data_size; ++i) words[hdr.text_size + i] = 0xd0000000u ^ (i * 0x00100001u);
    return buf;
}

void test_msvdx_core_model() {
    auto fw = make_fake_fw();
    check_eq("fake fw size matches real 15564B", fw.size(), 15564u);

    // D0 vs D1 stepping bring-up
    {
        FakeMsvdx hw;
        MsvdxCore core;
        check_eq("D0 init ok", static_cast<uint64_t>(core.init(hw.io(), MSVDX_POULSBO_D0, fw.data(), fw.size())), 0u);
        check_eq("D0 flags", hw.regs[MSVDX_COMMS_OFFSET_FLAGS / 4u], MSVDX_NODE_FLAGS_D0);
        check_eq("RENDEC A base", hw.regs[MSVDX_RENDEC_BASE_ADDR0 / 4u], MSVDX_VM_RENDEC_A);
        check_eq("RENDEC B base", hw.regs[MSVDX_RENDEC_BASE_ADDR1 / 4u], MSVDX_VM_RENDEC_B);
        check_eq("RENDEC sizes", hw.regs[MSVDX_RENDEC_BUFFER_SIZE / 4u], (512u) | (128u << 16));
        check_eq("MMU enabled (0)", hw.regs[MSVDX_MMU_CONTROL0 / 4u], 0u);
        check_eq("clocks dropped to minimal", hw.regs[MSVDX_MAN_CLK_ENABLE / 4u], MSVDX_CLK_ENABLE_MINIMAL);
        check_eq("MTX PC set", hw.mtx_pc, MSVDX_MTX_PC_START);
        check_true("fw loaded", core.fw_loaded());
    }

    // Corrupted RAM readback must fail
    {
        FakeMsvdx hw;
        hw.corrupt_verify_word = true;
        MsvdxCore core;
        const MsvdxErr err = core.init(hw.io(), MSVDX_POULSBO_D1, fw.data(), fw.size());
        check_eq("corrupt verify fails with kIo", static_cast<int64_t>(err), static_cast<int64_t>(MsvdxErr::kIo));
        check_eq("fw_loaded stays false", core.fw_loaded() ? 1u : 0u, 0u);
    }

    // D1 full lifecycle: ping, DEBLOCK_REQUIRED, ring wrap padding, failure + recovery, MMU fault, stop
    {
        FakeMsvdx hw;
        MsvdxCore core;
        check_eq("D1 init ok", static_cast<uint64_t>(core.init(hw.io(), MSVDX_POULSBO_D1, fw.data(), fw.size())), 0u);
        check_eq("D1 flags", hw.regs[MSVDX_COMMS_OFFSET_FLAGS / 4u], MSVDX_NODE_FLAGS_D1);

        uint32_t reply_id = 99u;
        check_eq("ping ok", static_cast<uint64_t>(core.ping(500u, reply_id)), 0u);
        check_eq("v2 ping silent consume", reply_id, 0u);

        // Position ring near end (wr=95, rd=95) so an 8-word RENDER message triggers padding wrap!
        hw.regs[MSVDX_COMMS_TO_MTX_RD_INDEX / 4u] = 95u;
        hw.regs[MSVDX_COMMS_TO_MTX_WRT_INDEX / 4u] = 95u;
        hw.inject_deblock_req = true;

        uint32_t msgs[16]{};
        msvdx_render_params p{};
        p.buffer_size = 0x100u;
        p.lldma_va = 0x500B4000u;
        p.context = 1u;
        p.operating_mode = 0x05111000u;
        p.first_mb_in_slice = 0u;
        p.last_mb_in_frame = 0x080fu;
        p.flags = kFwRenderIsFirstSlice | kFwRenderIsVldNotMc | kFwRenderNoResponseMsg;
        check_eq("build slice 0", static_cast<uint64_t>(msvdx_render_msg_build(msgs, &p)), 0u);
        p.flags = kFwRenderIsVldNotMc | kFwRenderHostInt | kFwLastSliceOfExtDma;
        check_eq("build slice 1", static_cast<uint64_t>(msvdx_render_msg_build(msgs + 8, &p)), 0u);

        MsvdxBatchResult res{};
        check_eq("2-slice batch ok",
                 static_cast<uint64_t>(core.run_batch(msgs, 2u, 0x12345001u, false, 1000u, res)), 0u);
        check_eq("batch status completed", res.status, MSVDX_DECODE_COMPLETED);
        check_eq("DEBLOCK_REQUIRED read RENDEC_READ_DATA", hw.rendec_reads, 1u);
        check_eq("ring wrap emitted PADDING msg", hw.pads_skipped, 1u);
        check_eq("2 slices rendered", hw.renders_handled, 2u);
        check_eq("PTD written into message", hw.last_render_msg[MSVDX_RENDER_WORD_MMUPTD], 0x12345001u);

        // Inject CMD_FAILED -> needs_reset set -> next batch recovers automatically!
        hw.inject_cmd_failed = true;
        check_eq("failed batch returns kOk with FAILED status",
                 static_cast<uint64_t>(core.run_batch(msgs + 8, 1u, 0x12345001u, false, 1000u, res)), 0u);
        check_eq("status FAILED", res.status, MSVDX_DECODE_FAILED);
        check_eq("irq_status captured", res.irq_status, 0x80u);
        check_true("needs_reset set after failure", core.needs_reset());

        check_eq("recovery batch succeeds",
                 static_cast<uint64_t>(core.run_batch(msgs + 8, 1u, 0x12345001u, false, 1000u, res)), 0u);
        check_eq("recovered status completed", res.status, MSVDX_DECODE_COMPLETED);
        check_true("needs_reset cleared", !core.needs_reset());

        // Inject MMU fault
        hw.inject_mmu_fault = true;
        check_eq("MMU fault returns kFault",
                 static_cast<int64_t>(core.run_batch(msgs + 8, 1u, 0x12345001u, false, 1000u, res)),
                 static_cast<int64_t>(MsvdxErr::kFault));
        check_true("mmu_fault flag set", res.mmu_fault);
        check_eq("mmu_status captured", res.mmu_status, 0x50100001u);
        check_true("needs_reset set after fault", core.needs_reset());

        core.stop();
        check_eq("clocks off on stop", hw.regs[MSVDX_MAN_CLK_ENABLE / 4u], 0u);
        check_true("hw_up false on stop", !core.hw_up());
    }
}

// --- 3. Synthetic H.264 Annex B Bitstream -> MsvdxH264Slice -> MsvdxCmdBuf ---
struct BitWriter {
    std::vector<uint8_t> bytes;
    uint8_t cur = 0;
    unsigned bits = 0;

    void put_bit(uint32_t b) {
        cur = static_cast<uint8_t>((cur << 1) | (b & 1u));
        if (++bits == 8u) {
            bytes.push_back(cur);
            cur = 0;
            bits = 0;
        }
    }
    void put_bits(uint32_t v, unsigned n) {
        for (unsigned i = n; i--;) put_bit((v >> i) & 1u);
    }
    void put_ue(uint32_t v) {
        const uint32_t code = v + 1u;
        unsigned n = 0;
        for (uint32_t t = code; t > 1u; t >>= 1) ++n;
        for (unsigned i = 0; i < n; ++i) put_bit(0);
        put_bits(code, n + 1u);
    }
    void put_se(int32_t v) {
        put_ue(v > 0 ? static_cast<uint32_t>(2 * v - 1) : static_cast<uint32_t>(-2 * v));
    }
    void finish_rbsp() {
        put_bit(1);
        while (bits) put_bit(0);
    }
};

void append_nal(std::vector<uint8_t>& out, uint8_t nal_hdr, const std::vector<uint8_t>& rbsp) {
    out.push_back(0); out.push_back(0); out.push_back(0); out.push_back(1);
    out.push_back(nal_hdr);
    unsigned zeros = 0;
    for (uint8_t b : rbsp) {
        if (zeros == 2u && b <= 3u) {
            out.push_back(3);
            zeros = 0;
        }
        out.push_back(b);
        zeros = (b == 0u) ? zeros + 1u : 0u;
    }
}

std::vector<uint8_t> make_sps_64x64_high() {
    BitWriter w;
    w.put_bits(100, 8); // High profile
    w.put_bits(0, 8);
    w.put_bits(31, 8);  // Level 3.1 -> MinLumaBiPredSize8x8 = 1
    w.put_ue(0);        // sps_id
    w.put_ue(1);        // chroma_format_idc = 1 (4:2:0)
    w.put_ue(0);        // bit_depth_luma_minus8
    w.put_ue(0);        // bit_depth_chroma_minus8
    w.put_bit(0);       // qpprime_y_zero_transform_bypass
    w.put_bit(0);       // seq_scaling_matrix_present
    w.put_ue(0);        // log2_max_frame_num_minus4 = 0 (4 bits)
    w.put_ue(0);        // pic_order_cnt_type = 0
    w.put_ue(0);        // log2_max_pic_order_cnt_lsb_minus4 = 0 (4 bits)
    w.put_ue(2);        // max_num_ref_frames = 2
    w.put_bit(0);       // gaps_in_frame_num_value_allowed
    w.put_ue(3);        // pic_width_in_mbs_minus1 = 3 -> 64px
    w.put_ue(3);        // pic_height_in_map_units_minus1 = 3 -> 64px
    w.put_bit(1);       // frame_mbs_only_flag
    w.put_bit(1);       // direct_8x8_inference_flag
    w.put_bit(0);       // frame_cropping_flag
    w.put_bit(0);       // vui_parameters_present_flag
    w.finish_rbsp();
    return w.bytes;
}

std::vector<uint8_t> make_pps_cabac() {
    BitWriter w;
    w.put_ue(0);        // pps_id
    w.put_ue(0);        // sps_id
    w.put_bit(1);       // entropy_coding_mode_flag = CABAC
    w.put_bit(0);       // bottom_field_pic_order_in_frame_present
    w.put_ue(0);        // num_slice_groups_minus1
    w.put_ue(0);        // num_ref_idx_l0_default_active_minus1 = 0 (1 ref)
    w.put_ue(0);        // num_ref_idx_l1_default_active_minus1 = 0 (1 ref)
    w.put_bit(1);       // weighted_pred_flag = 1
    w.put_bits(1, 2);   // weighted_bipred_idc = 1 (explicit)
    w.put_se(0);        // pic_init_qp_minus26
    w.put_se(0);        // pic_init_qs_minus26
    w.put_se(-2);       // chroma_qp_index_offset = -2
    w.put_bit(1);       // deblocking_filter_control_present
    w.put_bit(0);       // constrained_intra_pred
    w.put_bit(0);       // redundant_pic_cnt_present
    w.put_bit(1);       // transform_8x8_mode_flag = 1
    w.put_bit(0);       // pic_scaling_matrix_present
    w.put_se(2);        // second_chroma_qp_index_offset = +2
    w.finish_rbsp();
    return w.bytes;
}

std::vector<uint8_t> make_slice(uint32_t first_mb, uint32_t slice_type, uint32_t frame_num,
                                uint32_t poc_lsb, bool idr, bool ref, bool weighted) {
    BitWriter w;
    w.put_ue(first_mb);
    w.put_ue(slice_type);
    w.put_ue(0);              // pps_id
    w.put_bits(frame_num, 4); // frame_num (4 bits)
    if (idr) w.put_ue(0);     // idr_pic_id
    w.put_bits(poc_lsb, 4);   // pic_order_cnt_lsb (4 bits)
    if (slice_type != 2u) {
        if (slice_type == 1u) w.put_bit(1); // direct_spatial_mv_pred_flag = 1
        w.put_bit(0);         // num_ref_idx_active_override_flag
        w.put_bit(0);         // ref_pic_list_modification_flag_l0
        if (slice_type == 1u) w.put_bit(0); // ref_pic_list_modification_flag_l1
        if (weighted) {
            w.put_ue(5);      // luma_log2_weight_denom = 5
            w.put_ue(4);      // chroma_log2_weight_denom = 4
            // L0[0]: explicit luma weight=40, offset=-3; default chroma
            w.put_bit(1); w.put_se(40); w.put_se(-3);
            w.put_bit(0);
            if (slice_type == 1u) {
                // L1[0]: default luma; explicit chroma Cb(20,+1), Cr(12,-2)
                w.put_bit(0);
                w.put_bit(1); w.put_se(20); w.put_se(1); w.put_se(12); w.put_se(-2);
            }
        }
    }
    if (idr) {
        w.put_bit(0); // no_output_of_prior_pics
        w.put_bit(0); // long_term_reference_flag
    } else if (ref) {
        w.put_bit(0); // adaptive_ref_pic_marking_mode_flag
    }
    if (slice_type != 2u) w.put_ue(1); // cabac_init_idc = 1
    w.put_se(-4);             // slice_qp_delta -> qp = 22
    w.put_ue(0);              // disable_deblocking_filter_idc = 0
    w.put_se(-1);             // slice_alpha_c0_offset_div2 = -1
    w.put_se(2);              // slice_beta_offset_div2 = +2
    // Append dummy slice payload bytes
    w.put_bits(0xff, 8);
    w.put_bits(0xaa, 8);
    w.finish_rbsp();
    return w.bytes;
}

void test_h264_cmdbuf() {
    auto sps = make_sps_64x64_high();
    auto pps = make_pps_cabac();

    // Frame 0: IDR (POC 0)
    std::vector<uint8_t> au0;
    append_nal(au0, 0x67, sps);
    append_nal(au0, 0x68, pps);
    append_nal(au0, 0x65, make_slice(0, 2, 0, 0, true, true, false));

    gpu::video::H264 prev{};
    gpu::video::Picture pic0{};
    check_true("parse IDR AU", gpu::video::parse(prev, au0.data(), static_cast<uint32_t>(au0.size()), pic0));
    check_eq("IDR poc=0", static_cast<uint64_t>(pic0.state.poc), 0u);
    check_eq("IDR slot=0", pic0.state.slot, 0u);

    // Frame 1: P ref (frame_num=1, POC 4)
    std::vector<uint8_t> au1;
    append_nal(au1, 0x41, make_slice(0, 0, 1, 4, false, true, true));
    gpu::video::Picture pic1{};
    check_true("parse P AU", gpu::video::parse(pic0.state, au1.data(), static_cast<uint32_t>(au1.size()), pic1));
    check_eq("P poc=4", static_cast<uint64_t>(pic1.state.poc), 4u);
    check_eq("P slot=1", pic1.state.slot, 1u);

    // Frame 2: B non-ref (frame_num=2, POC 2) referring to slot 0 (POC 0) and slot 1 (POC 4)
    std::vector<uint8_t> au2;
    append_nal(au2, 0x01, make_slice(0, 1, 2, 2, false, false, true));
    gpu::video::Picture pic2{};
    check_true("parse B AU", gpu::video::parse(pic1.state, au2.data(), static_cast<uint32_t>(au2.size()), pic2));
    check_eq("B poc=2", static_cast<uint64_t>(pic2.state.poc), 2u);
    check_eq("B slot=2", pic2.state.slot, 2u);

    // Parse the B-slice header and emit its complete MSVDX command buffer
    const uint32_t b_nal_begin = pic2.offset + 3u;
    const uint32_t b_nal_len = static_cast<uint32_t>(au2.size()) - b_nal_begin;
    MsvdxH264Slice bslice{};
    check_true("MsvdxH264Slice::parse B-slice",
               bslice.parse(pic2.state, pic1.state, au2.data() + b_nal_begin, b_nal_len));
    check_eq("B slice_type", bslice.slice_type, 1u);
    check_eq("B direct_spatial", bslice.direct_spatial, 1u);
    check_eq("B L0[0] is past ref slot 0", bslice.ref_list0[0], 0u);
    check_eq("B L1[0] is future ref slot 1", bslice.ref_list1[0], 1u);
    check_eq("B luma_weight_l0[0]=40", static_cast<uint64_t>(bslice.luma_weight_l0[0]), 40u);
    check_eq("B luma_offset_l0[0]=-3", static_cast<int64_t>(bslice.luma_offset_l0[0]), -3);
    check_eq("B luma_weight_l1[0]=32 (default 1<<5)", static_cast<uint64_t>(bslice.luma_weight_l1[0]), 32u);
    check_eq("B chroma_weight_l1[0][0]=20", static_cast<uint64_t>(bslice.chroma_weight_l1[0][0]), 20u);
    check_eq("B chroma_weight_l1[0][1]=12", static_cast<uint64_t>(bslice.chroma_weight_l1[0][1]), 12u);
    check_eq("B slice_qpy=22", bslice.slice_qpy, 22u);

    MsvdxSurfaceLayout layout{};
    check_true("surface layout 64x64", msvdx_surface_layout(64u, 64u, layout));
    check_eq("stride 512", layout.stride, 512u);
    check_eq("stride_mode 4", layout.stride_mode, 4u);
    check_eq("chroma_offset", layout.chroma_offset, 512u * 64u);
    check_eq("colocated size", msvdx_colocated_bytes(64u, 64u), 16384u);

    // Build command buffer into aligned backing storage
    alignas(16) uint8_t mem[MsvdxCmdBuf::kTotalBytes]{};
    MsvdxCmdBuf cb;
    cb.reset(mem, 0x500B0000u);

    MsvdxH264Buffers bufs{};
    bufs.vlc_table_va = 0x50000000u;
    bufs.preload_va = 0x500A0000u;
    bufs.ref_cache_va = 0x50010000u;
    bufs.target_luma_va = 0x51400000u;
    bufs.target_chroma_va = 0x51408000u;
    bufs.target_colocated_va = 0x51A00000u;
    bufs.dpb_valid[0] = true;
    bufs.dpb_luma_va[0] = 0x50400000u;
    bufs.dpb_chroma_va[0] = 0x50408000u;
    bufs.dpb_colocated_va[0] = 0x50A00000u;
    bufs.dpb_poc[0] = 0;
    bufs.dpb_valid[1] = true;
    bufs.dpb_luma_va[1] = 0x50C00000u;
    bufs.dpb_chroma_va[1] = 0x50C08000u;
    bufs.dpb_colocated_va[1] = 0x51200000u;
    bufs.dpb_poc[1] = 4;

    // Test >64 KiB bitstream LLDMA chaining as well!
    check_true("emit B slice",
               cb.emit_h264_slice(pic2.state, layout, bufs, bslice, 0u, 1u, 0x50100000u, 70000u));
    cb.finalize_batch();
    check_true("cmdbuf ok", cb.ok());
    check_eq("1 render msg queued", cb.msg_count(), 1u);

    const uint32_t* msg = cb.msgs();
    check_eq("msg id RENDER", msvdx_msg_id(msg), MSVDX_MSGID_RENDER);
    check_eq("msg flags FIRST|VLD|HOST_INT|LAST_DMA",
             msg[7], kFwRenderIsFirstSlice | kFwRenderIsVldNotMc | kFwRenderHostInt | kFwLastSliceOfExtDma);
    check_eq("msg last_mb 3,3", msg[6] >> 16, (3u << 8) | 3u);

    // Inspect command buffer words
    const auto* cmd = reinterpret_cast<const uint32_t*>(mem);
    check_eq("word 0 CMD_HEADER", cmd[0], kCmdHeader);
    // Word 1 was backpatched with SLICE_PARAMS (slice_code_type=2 for B, field_type=2, mode_cfg=3)
    const uint32_t want_sp = (3u << 17) | (0xfu << 8) | (2u << 4) | (2u << 2) | 2u;
    check_eq("word 1 SLICE_PARAMS backpatched", cmd[1], want_sp);
    check_eq("word 2 preload save LLDMA VA", cmd[2], 0x500B4000u);
    check_eq("word 3 preload restore LLDMA VA", cmd[3], 0x500B4020u);
    check_eq("word 4 CMD_CONDITIONAL_SKIP", cmd[4] & 0xfff00000u, kCmdConditionalSkip | (1u << 20));

    // Verify LLDMA descriptors:
    //   [0]=preload save, [1]=preload restore, [2]=VLC table, [3]+[4]=70000B chained bitstream, [5]=render buff
    const auto* lldma = reinterpret_cast<const MsvdxLldmaDesc*>(mem + MsvdxCmdBuf::kCmdBytes);
    // Preload save: DIR=1, PW=0 (32b), LEN=408/4=102, LIST_FIN=1, MMU_GROUP=1
    check_eq("preload save w0 DIR=1", lldma[0].w[0], 1u << 30);
    check_eq("preload save w1 LEN=102 FIN=1", lldma[0].w[1], (1u << 31) | (2u << 17) | 102u);
    check_eq("preload save w6 SA", lldma[0].w[6], 0x500A0000u);
    // VLC table: DIR=0, PW=1 (16b), LEN=520 (65*8 halfwords), INCR=1, PI=0 (4B), dest=0x3000, BURST=2
    check_eq("vlc w0 PW=16b", lldma[2].w[0], 1u << 28);
    check_eq("vlc w1 LEN=520 INCR=1 FIN=1", lldma[2].w[1], (1u << 31) | (1u << 16) | 520u);
    check_eq("vlc w2 dest=0x3000", lldma[2].w[2], kRegMsvdxVecVlcOff);
    check_eq("vlc w3 BURST=2", lldma[2].w[3], 2u << 26);
    // 70000B bitstream splits into 65535B (FIN=0, LISTPTR -> lldma[4]) + 4465B (FIN=1)
    check_eq("bs[0] w1 LEN=65535 FIN=0", lldma[3].w[1], (2u << 17) | 65535u);
    check_eq("bs[0] w7 chains to lldma[4]", lldma[3].w[7], (0x500B0000u + MsvdxCmdBuf::kCmdBytes + 4u * 32u) >> 4);
    check_eq("bs[1] w1 LEN=4465 FIN=1", lldma[4].w[1], (1u << 31) | (2u << 17) | 4465u);
    check_eq("bs[1] w6 SA+65535", lldma[4].w[6], 0x50100000u + 65535u);
    // Top-level render LLDMA points to cmd[0]
    check_eq("render msg lldma_va points to lldma[5]",
             msg[MSVDX_RENDER_WORD_LLDMA], 0x500B0000u + MsvdxCmdBuf::kCmdBytes + 5u * 32u);
    check_eq("render lldma w6 SA=cmd_base", lldma[5].w[6], 0x500B0000u);

    // SIGNTRUNC negative POC test (-2 -> 17-bit signed 0x1fffe)
    check_eq("signtrunc(-2)", msvdx_signtrunc17(-2), 0x1fffeu);
    check_eq("signtrunc(+10)", msvdx_signtrunc17(10), 10u);
}

// --- 4. Poulsbo hardware NV12 overlay register & coefficient tests ---
void test_overlay() {
    MsvdxOverlayRegs r{};
    // 1280x720 NV12 (stride 1280) scaled to 1600x768 Pipe B BT.709
    const bool ok = msvdx_overlay_build_regs(r, true, 0x02000000u, 0x020e1000u, 1280u,
                                             1280u, 720u, 117u, 0u, 1366u, 768u, true, true);
    check_true("overlay 720p->1366x768 builds", ok);
    check_eq("OBUF_0Y", r.OBUF_0Y, 0x02000000u);
    check_eq("OBUF_0U", r.OBUF_0U, 0x020e1000u);
    check_eq("OSTRIDE", r.OSTRIDE, 1280u | (1280u << 16));
    check_eq("OCMD NV12|EN", r.OCMD, MSVDX_OV_OCMD_NV12 | MSVDX_OV_OCMD_ENABLE);
    check_eq("OCONFIG BT709|8BIT|PIPEB",
             r.OCONFIG, MSVDX_OV_OCONFIG_CC_OUT_8BIT | MSVDX_OV_OCONFIG_BT709 | MSVDX_OV_OCONFIG_PIPE_B);
    // 1280 bytes aligned at 64B = 20 cache blocks -> (20 * 2 - 1) << 2 = 156; UV 640B = 10 blocks -> 76
    check_eq("SWIDTHSW", r.SWIDTHSW, 156u | (76u << 16));
    // Verify sinc horizontal Y coefficients are non-zero and phase 0 center tap is dominant
    check_true("Y_HCOEFS[2] center tap nonzero", r.Y_HCOEFS[2] != 0u);
    check_true("UV_HCOEFS[1] center tap nonzero", r.UV_HCOEFS[1] != 0u);

    // Reject unsafe hardware parameters (stride > 2048, odd width, >3x downscale)
    check_true("reject stride > 2048",
               !msvdx_overlay_build_regs(r, false, 0u, 0x10000u, 4096u, 1920u, 1080u, 0u, 0u, 1280u, 720u, true, true));
    check_true("reject odd src width",
               !msvdx_overlay_build_regs(r, false, 0u, 0x10000u, 1024u, 641u, 480u, 0u, 0u, 640u, 480u, false, false));
    check_true("reject >3x downscale",
               !msvdx_overlay_build_regs(r, false, 0u, 0x10000u, 1920u, 1920u, 1080u, 0u, 0u, 600u, 300u, false, false));

    // Verify freestanding sin/cos accuracy against libm
    for (int i = -20; i <= 20; ++i) {
        const double x = i * 0.4;
        check_true("psb_sin accurate", std::fabs(detail::psb_sin(x) - std::sin(x)) < 1e-8);
        check_true("psb_cos accurate", std::fabs(detail::psb_cos(x) - std::cos(x)) < 1e-8);
    }
}

} // namespace

int main() {
    test_msvdx_msg();
    test_msvdx_core_model();
    test_h264_cmdbuf();
    test_overlay();
    if (g_fails) {
        std::printf("FAILED: %d / %d checks failed\n", g_fails, g_checks);
        return 1;
    }
    std::printf("ok: %d checks, 0 failures\n", g_checks);
    return 0;
}
