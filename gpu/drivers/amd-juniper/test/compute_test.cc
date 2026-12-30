// Host unit test for AMD Evergreen / Juniper compute shader codegen (VLIW5 LS, RAT, VTX, LDS, GROUP_BARRIER)
// and PM4 DISPATCH_DIRECT / SET_CONFIG_REG / SET_CONTEXT_REG / RAT UAV packet emission.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-juniper/compute.h"
#include "core/shader/ir.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace {

using namespace fb::juniper::compute;
using namespace gpu::shader;

int g_pass = 0, g_fail = 0;

void check_eq(const char* name, uint64_t got, uint64_t want, int line) {
    if (got == want) {
        ++g_pass;
        return;
    }
    ++g_fail;
    fprintf(stderr, "FAIL line %d (%s): got 0x%llx, want 0x%llx\n", line, name,
            static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
}

void check_true(const char* name, bool ok, int line) {
    if (ok) {
        ++g_pass;
        return;
    }
    ++g_fail;
    fprintf(stderr, "FAIL line %d (%s)\n", line, name);
}

#define CHECK_EQ(name, got, want) check_eq(name, static_cast<uint64_t>(got), static_cast<uint64_t>(want), __LINE__)
#define CHECK(name, cond) check_true(name, static_cast<bool>(cond), __LINE__)

struct MockCmd {
    struct Write { uint32_t reg, val; bool compute_mode; };
    struct Res { uint32_t slot; uint32_t w[8]; };
    uint32_t words[2048]{};
    uint32_t nwords = 0;
    Write writes[256]{};
    uint32_t nwrites = 0;
    Res res[16]{};
    uint32_t nres = 0;
    uint32_t dispatch_hdr = 0;
    uint32_t dispatch_args[4]{};
    uint32_t sync_count = 0;
    bool in_dispatch = false;
    uint32_t dispatch_arg_i = 0;

    void emit(uint32_t v) {
        if (nwords < 2048) words[nwords++] = v;
        if (in_dispatch) {
            if (dispatch_arg_i < 4) dispatch_args[dispatch_arg_i++] = v;
            if (dispatch_arg_i == 4) in_dispatch = false;
        }
    }
    void packet(uint32_t op, uint32_t n) { emit(fb::pm4_type3(op, n)); }
    void packet_compute(uint32_t op, uint32_t n) {
        const uint32_t hdr = fb::pm4_type3(op, n) | 2u;
        emit(hdr);
        if (op == kPm4DispatchDirect) {
            dispatch_hdr = hdr;
            in_dispatch = true;
            dispatch_arg_i = 0;
        }
    }
    void set_compute(uint32_t reg, uint32_t val) {
        const bool is_ctx = reg >= 0x28000 && reg < 0x29000;
        if (nwrites < 256) writes[nwrites++] = {reg, val, is_ctx};
        if (is_ctx) {
            packet_compute(fb::kPm4SetContextReg, 2);
            emit((reg - fb::kPm4ContextRegBase) / 4);
            emit(val);
        } else if (reg >= 0x8000 && reg < 0xac00) {
            packet(fb::kPm4SetConfigReg, 2);
            emit((reg - fb::kPm4ConfigRegBase) / 4);
            emit(val);
        } else {
            packet_compute(fb::kPm4SetLoopConst, 2);
            emit((reg - 0x3a200u) / 4);
            emit(val);
        }
    }
    void resource_compute(unsigned slot, const uint32_t* w) {
        if (nres < 16) {
            res[nres].slot = slot;
            memcpy(res[nres].w, w, 32);
            ++nres;
        }
        packet_compute(fb::kPm4SetResource, 9);
        emit(slot * 8);
        for (unsigned i = 0; i < 8; ++i) emit(w[i]);
    }
    void sync(uint32_t flags) {
        ++sync_count;
        packet(fb::kPm4SurfaceSync, 4);
        emit(flags), emit(UINT32_MAX), emit(0), emit(10);
    }
    bool find_reg(uint32_t reg, uint32_t& val, bool& cm) const {
        for (uint32_t i = nwrites; i-- > 0;)
            if (writes[i].reg == reg) { val = writes[i].val; cm = writes[i].compute_mode; return true; }
        return false;
    }
};

void test_compute_compile_and_dispatch() {
    // Build a compute shader:
    //   local_size = (64, 2, 1), shared_bytes = 512
    //   read u32 from sbuf 0 at gid.x * 4, store to LDS at lid.x * 4, Barrier,
    //   read back from LDS, add c[0][0].x, store to sbuf 1 at gid.x * 4.
    Module m;
    m.stage = Stage::kCompute;
    m.local_size[0] = 64, m.local_size[1] = 2, m.local_size[2] = 1;
    m.shared_bytes = 512;
    const uint32_t gid = m.input(Sem::kGlobalId, 0, Interp::kFlat, 0x7);
    const uint32_t lid = m.input(Sem::kLocalId, 0, Interp::kFlat, 0x7);
    m.cbuf(0, 1);
    m.sbuf(0, false);
    m.sbuf(1, true);
    const uint32_t t_goff = m.temp(), t_loff = m.temp(), t_val = m.temp(), t_lds = m.temp(), t_out = m.temp();
    const uint32_t k4 = m.imm_u(4, 0, 0, 0);

    m.emit(Op::kIMul, rdst(t_goff, 1), isrc(gid, swz_rep(0)), msrc(k4, swz_rep(0)));
    m.emit(Op::kIMul, rdst(t_loff, 1), isrc(lid, swz_rep(0)), msrc(k4, swz_rep(0)));
    Inst& ld = m.emit(Op::kLdG, rdst(t_val, 1), rsrc(t_goff, swz_rep(0)));
    ld.unit = 0;
    m.emit(Op::kStS, Dst{File::kNone, 1}, rsrc(t_loff, swz_rep(0)), rsrc(t_val, swz_rep(0)));
    m.emit(Op::kBarrier);
    m.emit(Op::kLdS, rdst(t_lds, 1), rsrc(t_loff, swz_rep(0)));
    m.emit(Op::kIAdd, rdst(t_out, 1), rsrc(t_lds, swz_rep(0)), csrc(0, 0, swz_rep(0)));
    Inst& st = m.emit(Op::kStG, Dst{File::kNone, 1}, rsrc(t_goff, swz_rep(0)), rsrc(t_out, swz_rep(0)));
    st.unit = 1;
    m.emit(Op::kRet);

    const char* val_err = nullptr;
    CHECK("CS IR valid", validate(m, &val_err));

    uint32_t cb0_data[4] = {42, 0, 0, 0};
    gpu::pipe::CBuf cbs[gpu::pipe::kMaxCbufs]{};
    cbs[0].cpu = reinterpret_cast<const uint8_t*>(cb0_data);
    cbs[0].bytes = sizeof(cb0_data);
    const uint32_t groups[3] = {8, 4, 2};
    uint32_t code_buf[8192]{};
    ComputeCompiler cc{code_buf, 4096, m, cbs, groups};
    const CompileResult cr = cc.run();
    CHECK("compile ok", cr.error == nullptr);
    CHECK("cf_words >= 4", cr.cf_words >= 4);
    CHECK_EQ("sbuf_read_mask", cr.sbuf_read_mask, 0x1u);
    CHECK_EQ("sbuf_write_mask", cr.sbuf_write_mask, 0x2u);
    CHECK_EQ("shared_bytes", cr.shared_bytes, 512u);

    // Inspect emitted CF stream for VTX, MEM_RAT_NOCACHE, and END_OF_PROGRAM
    bool saw_vtx = false, saw_rat = false, saw_end = false;
    for (uint32_t i = 0; i < cr.cf_words; ++i) {
        const uint32_t w0 = code_buf[2 * i], w1 = code_buf[2 * i + 1];
        if ((w1 & (0xffu << 22)) == kCfVtx) saw_vtx = true;
        if ((w1 & (0xffu << 22)) == kCfMemRatNocache) {
            saw_rat = true;
            CHECK_EQ("RAT id = 1", w0 & 0xfu, 1u);
            CHECK_EQ("RAT inst = STORE_RAW", (w0 >> 4) & 0x3fu, kRatStoreRaw);
            CHECK_EQ("RAT indexed", (w0 >> 13) & 3u, 1u);
        }
        if ((w1 & kCfEnd) != 0) saw_end = true;
    }
    CHECK("CF saw VTX load", saw_vtx);
    CHECK("CF saw MEM_RAT store", saw_rat);
    CHECK("CF saw END_OF_PROGRAM", saw_end);

    // Inspect ALU stream for LDS_WRITE, GROUP_BARRIER, and LDS_READ_RET
    bool saw_lds_wr = false, saw_bar = false, saw_lds_rd = false;
    for (uint32_t q = 256; q < cr.total_qwords; ++q) {
        const uint32_t w1 = code_buf[2 * q + 1];
        if (((w1 >> 13) & 0x1fu) == kOp3LdsIdx && ((w1 >> 21) & 0x3fu) == kLdsWrite) saw_lds_wr = true;
        if (((w1 >> 13) & 0x1fu) == kOp3LdsIdx && ((w1 >> 21) & 0x3fu) == kLdsReadRet) saw_lds_rd = true;
        if (w1 == (kOpGroupBarrier << 7)) saw_bar = true;
    }
    CHECK("ALU saw LDS_WRITE", saw_lds_wr);
    CHECK("ALU saw GROUP_BARRIER", saw_bar);
    CHECK("ALU saw LDS_READ_RET", saw_lds_rd);

    // Emit PM4 DISPATCH_DIRECT sequence and verify every register & packet
    MockCmd cmd;
    const uint64_t sbuf_mc[2] = {0x00100000ull, 0x00200000ull};
    const uint32_t sbuf_bytes[2] = {4096, 4096};
    CHECK("emit_dispatch ok", emit_dispatch(cmd, 0x00080000ull, cr, m.local_size, groups, sbuf_mc, sbuf_bytes, 2));
    CHECK_EQ("DISPATCH_DIRECT header (PKT3C)", cmd.dispatch_hdr, fb::pm4_type3(kPm4DispatchDirect, 4) | 2u);
    CHECK_EQ("DISPATCH grid.x", cmd.dispatch_args[0], 8);
    CHECK_EQ("DISPATCH grid.y", cmd.dispatch_args[1], 4);
    CHECK_EQ("DISPATCH grid.z", cmd.dispatch_args[2], 2);
    CHECK_EQ("DISPATCH initiator", cmd.dispatch_args[3], 1);
    CHECK("SURFACE_SYNC >= 2", cmd.sync_count >= 2);

    uint32_t v = 0;
    bool cm = false;
    CHECK("SQ_PGM_START_LS", cmd.find_reg(kRegSqPgmStartLs, v, cm) && v == (0x00080000u >> 8) && cm);
    CHECK("SPI_COMPUTE_NUM_THREAD_X", cmd.find_reg(kRegSpiComputeNumThreadX, v, cm) && v == 64 && cm);
    CHECK("SPI_COMPUTE_NUM_THREAD_Y", cmd.find_reg(kRegSpiComputeNumThreadY, v, cm) && v == 2 && cm);
    CHECK("SPI_COMPUTE_NUM_THREAD_Z", cmd.find_reg(kRegSpiComputeNumThreadZ, v, cm) && v == 1 && cm);
    // 512 bytes = 128 dwords, group_size = 128 -> num_waves = 2
    CHECK("SQ_LDS_ALLOC", cmd.find_reg(kRegSqLdsAlloc, v, cm) && v == (128u | (2u << 14)) && cm);
    CHECK("VGT_COMPUTE_THREAD_GROUP_SIZE", cmd.find_reg(kRegVgtComputeThreadGroupSize, v, cm) && v == 128 && !cm);
    CHECK("VGT_SHADER_STAGES_EN CS_ON", cmd.find_reg(kRegVgtShaderStagesEn, v, cm) && v == 2 && cm);
    CHECK("CB_TARGET_MASK RAT1", cmd.find_reg(kRegCbTargetMask, v, cm) && v == 0xf0u && cm);
    // RAT1 (CB_COLOR1_INFO) must have RAT=1 (bit 26)
    CHECK("CB_COLOR1_INFO RAT=1",
          cmd.find_reg(kRegCbColor0Base + kRegCbColorStride + 0x10, v, cm) && ((v >> 26) & 1u) == 1u && cm);
    // LS VTX resource for sbuf 0 bound at slot 320
    CHECK_EQ("LS VTX resource count", cmd.nres, 1u);
    CHECK_EQ("LS VTX resource slot", cmd.res[0].slot, kLsResourceBase + 0);
    CHECK_EQ("LS VTX base lo", cmd.res[0].w[0], 0x00100000u);
    CHECK_EQ("LS VTX size-1", cmd.res[0].w[1], 4095u);

    // Reject oversized LDS (> 32 KiB)
    Module bad;
    bad.stage = Stage::kCompute;
    bad.shared_bytes = 64 * 1024;
    bad.emit(Op::kRet);
    ComputeCompiler bad_cc{code_buf, 4096, bad, cbs, groups};
    CHECK("reject >32KiB LDS", bad_cc.run().error != nullptr);
}

} // namespace

int main() {
    test_compute_compile_and_dispatch();
    printf("amd-juniper compute test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
