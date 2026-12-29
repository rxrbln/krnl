// Host unit tests for Intel IA-64 VT-i hardware virtualization core
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/common/ia64_vti_guest.h"

#include <stdio.h>
#include <stdlib.h>

using namespace hal::ia64_vti;
using namespace hw::ia64_vti;

namespace {

int g_pass = 0;
int g_fail = 0;

#define CHECK(cond)                                                                              \
    do {                                                                                         \
        if (cond) {                                                                              \
            ++g_pass;                                                                            \
        } else {                                                                                 \
            ++g_fail;                                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                      \
        }                                                                                        \
    } while (0)

#define CHECK_EQ(a, b)                                                                           \
    do {                                                                                         \
        const auto _a = (a);                                                                     \
        const auto _b = (b);                                                                     \
        if (_a == _b) {                                                                          \
            ++g_pass;                                                                            \
        } else {                                                                                 \
            ++g_fail;                                                                            \
            fprintf(stderr, "FAIL %s:%d: %s (0x%llx) != %s (0x%llx)\n", __FILE__, __LINE__, #a,  \
                    static_cast<unsigned long long>(_a), #b, static_cast<unsigned long long>(_b));\
        }                                                                                        \
    } while (0)

// Real IA-64 bundles assembled by ia64-t2-linux-gnu-as
constexpr uint64_t kB_ld1[2]          = {0x0000100012004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ld2[2]          = {0x0000100816005001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ld4_acq[2]      = {0x000010b01e007001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ld8_inc_imm[2]  = {0x0000141812404001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ld4_inc_neg[2]  = {0x0000161113e04001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ld8_inc_reg[2]  = {0x0000121812284001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ld4_pred_p6[2]  = {0x00001010120040c1ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_st1[2]          = {0x0000118012200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_st2[2]          = {0x0000118816280001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_st4_rel[2]      = {0x000011b01e380001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_st8_inc_imm[2]  = {0x0000159812204001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_st4_pred_p7[2]  = {0x00001190122000e1ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_xchg4[2]        = {0x0000105112284001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_cmpxchg8_acq[2] = {0x0000101912284001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ssm[2]          = {0x0000000603000001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_rsm[2]          = {0x0000000702000001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_sum[2]          = {0x0000000400008001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_rum[2]          = {0x0000000500008001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_psr_l[2]    = {0x0000042d00200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_from_psr[2] = {0x0000042500004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_psr_um[2]   = {0x0000042900200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_from_um[2]  = {0x0000042100004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_cr_iva[2]   = {0x0000042c04200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_from_ivr[2] = {0x0000042482004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_cr_eoi[2]   = {0x0000042c86000001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_cr_tpr[2]   = {0x0000042c84200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_to_rr[2]    = {0x0000040012200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_from_rr[2]  = {0x0000041012004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_to_pkr[2]   = {0x0000040312200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_from_pkr[2] = {0x0000041312004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_cpuid[2]    = {0x0000041712004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_to_itc[2]   = {0x0000042a58200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_mov_from_itc[2] = {0x0000042258004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_itc_d[2]        = {0x0000042e0020000aULL, 0x0004000000000200ULL};
constexpr uint64_t kB_itc_i[2]        = {0x0000042f0020000aULL, 0x0004000000000200ULL};
constexpr uint64_t kB_itr_d[2]        = {0x0000040e12200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_itr_i[2]        = {0x0000040f12200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ptc_e[2]        = {0x0000043410000001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ptc_l[2]        = {0x0000040912200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ptc_g[2]        = {0x0000040a1220000aULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ptc_ga[2]       = {0x0000040b1220000aULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ptr_d[2]        = {0x0000040c12200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ptr_i[2]        = {0x0000040d12200001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_thash[2]        = {0x0000041a12004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_ttag[2]         = {0x0000041b12004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_tpa[2]          = {0x0000041e12004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_tak[2]          = {0x0000041f12004001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_fc[2]           = {0x0000043012000001ULL, 0x0004000000000200ULL};
constexpr uint64_t kB_rfi[2]          = {0x000000010000001dULL, 0x0020000000000200ULL};
constexpr uint64_t kB_bsw0[2]         = {0x000000010000001dULL, 0x0030000000000200ULL};
constexpr uint64_t kB_bsw1[2]         = {0x000000010000001dULL, 0x0034000000000200ULL};
constexpr uint64_t kB_cover[2]        = {0x000000010000001dULL, 0x0008000000000200ULL};
constexpr uint64_t kB_vmsw0[2]        = {0x000000010000001dULL, 0x0060000000000200ULL};
constexpr uint64_t kB_vmsw1[2]        = {0x000000010000001dULL, 0x0064000000000200ULL};
constexpr uint64_t kB_slot1_st4[2]    = {0x4000000100000009ULL, 0x0004000000232024ULL};

// Mock physical page pool & VT-i hardware callbacks
constexpr uint32_t kPoolPages = 256u;
alignas(4096) uint8_t g_pool[kPoolPages][4096];
bool g_pool_used[kPoolPages];
alignas(65536) Vpd g_vpd_pool[4];
alignas(65536) uint8_t g_vhpt_pool[4][kShadowVhptSize];
alignas(65536) uint8_t g_contig64k[65536];

struct MockHwState {
    uint64_t now = 1000000ULL;
    uint64_t last_deadline = 0;
    uint32_t tlb_insert_cnt = 0;
    bool     last_tlb_inst = false;
    uint64_t last_tlb_va = 0;
    uint64_t last_tlb_pte = 0;
    uint64_t last_tlb_ps = 0;
    uint64_t last_tlb_rr = 0;
    uint32_t tlb_purge_page_cnt = 0;
    uint32_t tlb_purge_all_cnt = 0;
    uint32_t icache_sync_cnt = 0;
    uint32_t pal_create_cnt = 0;
    uint32_t pal_save_cnt = 0;
    uint32_t pal_restore_cnt = 0;
    uint32_t host_irq_cnt = 0;
    uint32_t fpu_hi_load_cnt = 0;
    uint32_t fpu_hi_save_cnt = 0;
    uint64_t last_fpu_hi_pa = 0;
    uint32_t vhpt_pin_cnt = 0;
    uint64_t last_vhpt_pin_rr = 0;
    // Scripted vti_enter sequence
    uint64_t script_vecs[8]{};
    uint64_t script_ifa[8]{};
    uint64_t script_isr[8]{};
    uint64_t script_iim[8]{};
    uint32_t script_len = 0;
    uint32_t script_pos = 0;
} g_hw;

void reset_pool() {
    memset(g_pool, 0, sizeof(g_pool));
    memset(g_pool_used, 0, sizeof(g_pool_used));
    memset(g_vpd_pool, 0, sizeof(g_vpd_pool));
    memset(g_vhpt_pool, 0, sizeof(g_vhpt_pool));
    memset(g_contig64k, 0, sizeof(g_contig64k));
    g_hw = MockHwState{};
}

hal::PhysAddr mock_alloc_page() {
    for (uint32_t i = 0; i < kPoolPages; ++i) {
        if (!g_pool_used[i]) {
            g_pool_used[i] = true;
            return reinterpret_cast<uintptr_t>(g_pool[i]);
        }
    }
    return 0;
}

void mock_free_page(hal::PhysAddr pa) {
    const uintptr_t base = reinterpret_cast<uintptr_t>(g_pool[0]);
    if (pa >= base && pa < base + sizeof(g_pool)) {
        const uint32_t idx = static_cast<uint32_t>((pa - base) / 4096u);
        g_pool_used[idx] = false;
    }
}

void* mock_phys_ptr(hal::PhysAddr pa) { return reinterpret_cast<void*>(static_cast<uintptr_t>(pa)); }
uint64_t mock_timer_now() { return g_hw.now; }
void mock_timer_set_next(uint64_t d) { g_hw.last_deadline = d; }
uint32_t mock_cpu_id() { return 0u; }

void mock_tlb_insert(bool is_inst, uint64_t va, uint64_t pte, uint64_t ps, uint64_t rr_val) {
    ++g_hw.tlb_insert_cnt;
    g_hw.last_tlb_inst = is_inst;
    g_hw.last_tlb_va = va;
    g_hw.last_tlb_pte = pte;
    g_hw.last_tlb_ps = ps;
    g_hw.last_tlb_rr = rr_val;
}
void mock_tlb_purge_page(uint64_t, uint64_t, uint64_t) { ++g_hw.tlb_purge_page_cnt; }
void mock_tlb_purge_all() { ++g_hw.tlb_purge_all_cnt; }
void mock_icache_sync(hal::PhysAddr, size_t) { ++g_hw.icache_sync_cnt; }
int64_t mock_pal_create(hal::PhysAddr, uint64_t, uint64_t) { ++g_hw.pal_create_cnt; return 0; }
int64_t mock_pal_save(hal::PhysAddr) { ++g_hw.pal_save_cnt; return 0; }
int64_t mock_pal_restore(hal::PhysAddr) { ++g_hw.pal_restore_cnt; return 0; }
void mock_host_irq() { ++g_hw.host_irq_cnt; }
void mock_fpu_hi_load(uint64_t pa) { ++g_hw.fpu_hi_load_cnt; g_hw.last_fpu_hi_pa = pa; }
void mock_fpu_hi_save(uint64_t pa) { ++g_hw.fpu_hi_save_cnt; g_hw.last_fpu_hi_pa = pa; }
void mock_vhpt_pin(uint64_t, hal::PhysAddr, uint64_t rr_val) { ++g_hw.vhpt_pin_cnt; g_hw.last_vhpt_pin_rr = rr_val; }

uint64_t mock_vti_enter(VtiGuestState* guest, VtiHostState* /*host*/) {
    if (g_hw.script_pos >= g_hw.script_len) return kVecExternalInt;
    const uint32_t idx = g_hw.script_pos++;
    guest->ifa = g_hw.script_ifa[idx];
    guest->isr = g_hw.script_isr[idx];
    guest->iim = g_hw.script_iim[idx];
    guest->exit_vec = g_hw.script_vecs[idx];
    return g_hw.script_vecs[idx];
}

HwOps make_ops() {
    return HwOps{
        .alloc_page = mock_alloc_page,
        .free_page = mock_free_page,
        .phys_ptr = mock_phys_ptr,
        .timer_now = mock_timer_now,
        .timer_set_next = mock_timer_set_next,
        .cpu_id = mock_cpu_id,
        .tlb_insert = mock_tlb_insert,
        .tlb_purge_page = mock_tlb_purge_page,
        .tlb_purge_all = mock_tlb_purge_all,
        .icache_sync = mock_icache_sync,
        .pal_vp_create = mock_pal_create,
        .pal_vp_save = mock_pal_save,
        .pal_vp_restore = mock_pal_restore,
        .vti_enter = mock_vti_enter,
        .service_host_irq = mock_host_irq,
        .fpu_hi_load = mock_fpu_hi_load,
        .fpu_hi_save = mock_fpu_hi_save,
        .vhpt_pin = mock_vhpt_pin,
    };
}

// ----------------------------------------------------------------------------
// 1. VPD Layout & Bundle Decoder Tests (using real binutils IA-64 encodings)
// ----------------------------------------------------------------------------
void test_vpd_and_bundle_decoder() {
    CHECK_EQ(sizeof(Vpd), kVpdSize);
    CHECK_EQ(offsetof(Vpd, vhpi), 0x0000u);
    CHECK_EQ(offsetof(Vpd, vac), 0x0008u);
    CHECK_EQ(offsetof(Vpd, vdc), 0x0010u);
    CHECK_EQ(offsetof(Vpd, vpsr), 0x0200u);
    CHECK_EQ(offsetof(Vpd, vcpuid), 0x0218u);
    CHECK_EQ(offsetof(Vpd, vgr), 0x0240u);
    CHECK_EQ(offsetof(Vpd, vbgr), 0x02C0u);
    CHECK_EQ(offsetof(Vpd, vcr), 0x0340u);
    CHECK_EQ(offsetof(Vpd, vrr), 0x0740u);
    CHECK_EQ(offsetof(Vpd, pal_priv), 0x1000u);

    DecodedMmio m{};
    CHECK(decode_mmio_insn(kB_ld1[0], kB_ld1[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 1 && m.val_reg == 8 && m.base_reg == 9 && !m.has_imm_inc);

    CHECK(decode_mmio_insn(kB_ld2[0], kB_ld2[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 2 && m.val_reg == 10 && m.base_reg == 11);

    CHECK(decode_mmio_insn(kB_ld4_acq[0], kB_ld4_acq[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 4 && m.val_reg == 14 && m.base_reg == 15);

    CHECK(decode_mmio_insn(kB_ld8_inc_imm[0], kB_ld8_inc_imm[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 8 && m.val_reg == 8 && m.base_reg == 9 && m.has_imm_inc && m.imm_inc == 16);

    CHECK(decode_mmio_insn(kB_ld4_inc_neg[0], kB_ld4_inc_neg[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 4 && m.val_reg == 8 && m.base_reg == 9 && m.has_imm_inc && m.imm_inc == -8);

    CHECK(decode_mmio_insn(kB_ld8_inc_reg[0], kB_ld8_inc_reg[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 8 && m.val_reg == 8 && m.base_reg == 9 && m.has_reg_inc && m.post_reg == 10);

    CHECK(decode_mmio_insn(kB_ld4_pred_p6[0], kB_ld4_pred_p6[1], 0, m));
    CHECK(m.kind == MmioKind::kLoad && m.size == 4 && m.qp == 6);

    CHECK(decode_mmio_insn(kB_st1[0], kB_st1[1], 0, m));
    CHECK(m.kind == MmioKind::kStore && m.size == 1 && m.val_reg == 8 && m.base_reg == 9);

    CHECK(decode_mmio_insn(kB_st2[0], kB_st2[1], 0, m));
    CHECK(m.kind == MmioKind::kStore && m.size == 2 && m.val_reg == 10 && m.base_reg == 11);

    CHECK(decode_mmio_insn(kB_st4_rel[0], kB_st4_rel[1], 0, m));
    CHECK(m.kind == MmioKind::kStore && m.size == 4 && m.val_reg == 14 && m.base_reg == 15);

    CHECK(decode_mmio_insn(kB_st8_inc_imm[0], kB_st8_inc_imm[1], 0, m));
    CHECK(m.kind == MmioKind::kStore && m.size == 8 && m.val_reg == 8 && m.base_reg == 9 && m.has_imm_inc && m.imm_inc == 8);

    CHECK(decode_mmio_insn(kB_st4_pred_p7[0], kB_st4_pred_p7[1], 0, m));
    CHECK(m.kind == MmioKind::kStore && m.size == 4 && m.qp == 7);

    CHECK(decode_mmio_insn(kB_xchg4[0], kB_xchg4[1], 0, m));
    CHECK(m.kind == MmioKind::kXchg && m.size == 4 && m.val_reg == 8 && m.base_reg == 9 && m.xchg_reg == 10);

    CHECK(decode_mmio_insn(kB_cmpxchg8_acq[0], kB_cmpxchg8_acq[1], 0, m));
    CHECK(m.kind == MmioKind::kCmpxchg && m.size == 8 && m.val_reg == 8 && m.base_reg == 9 && m.xchg_reg == 10);

    CHECK(decode_mmio_insn(kB_slot1_st4[0], kB_slot1_st4[1], 1, m));
    CHECK(m.kind == MmioKind::kStore && m.size == 4 && m.val_reg == 8 && m.base_reg == 9);

    auto check_priv = [](const uint64_t b[2], uint8_t slot, PrivOp op, uint8_t r1, uint8_t r2, uint8_t r3, uint32_t imm) {
        DecodedPriv p{};
        CHECK(decode_priv_insn(b[0], b[1], slot, p));
        CHECK_EQ(static_cast<uint8_t>(p.op), static_cast<uint8_t>(op));
        if (r1 != 0xFF) CHECK_EQ(p.r1, r1);
        if (r2 != 0xFF) CHECK_EQ(p.r2, r2);
        if (r3 != 0xFF) CHECK_EQ(p.r3, r3);
        if (imm != 0xFFFFFFFFu) CHECK_EQ(p.imm, imm);
    };

    check_priv(kB_ssm, 0, PrivOp::kSsm, 0xFF, 0xFF, 0xFF, 0x6000u);
    check_priv(kB_rsm, 0, PrivOp::kRsm, 0xFF, 0xFF, 0xFF, 0x4000u);
    check_priv(kB_sum, 0, PrivOp::kSum, 0xFF, 0xFF, 0xFF, 0x10u);
    check_priv(kB_rum, 0, PrivOp::kRum, 0xFF, 0xFF, 0xFF, 0x10u);
    check_priv(kB_mov_psr_l, 0, PrivOp::kMovToPsrL, 0xFF, 8, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_mov_from_psr, 0, PrivOp::kMovFromPsr, 8, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_mov_psr_um, 0, PrivOp::kMovToPsrUm, 0xFF, 8, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_mov_from_um, 0, PrivOp::kMovFromPsrUm, 8, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_mov_cr_iva, 0, PrivOp::kMovToCr, 0xFF, 8, kCrIva, 0xFFFFFFFFu);
    check_priv(kB_mov_from_ivr, 0, PrivOp::kMovFromCr, 8, 0xFF, kCrIvr, 0xFFFFFFFFu);
    check_priv(kB_mov_cr_eoi, 0, PrivOp::kMovToCr, 0xFF, 0, kCrEoi, 0xFFFFFFFFu);
    check_priv(kB_mov_cr_tpr, 0, PrivOp::kMovToCr, 0xFF, 8, kCrTpr, 0xFFFFFFFFu);
    check_priv(kB_mov_to_rr, 0, PrivOp::kMovToRr, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_mov_from_rr, 0, PrivOp::kMovFromRr, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_mov_to_pkr, 0, PrivOp::kMovToPkr, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_mov_from_pkr, 0, PrivOp::kMovFromPkr, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_mov_cpuid, 0, PrivOp::kMovFromCpuid, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_mov_to_itc, 0, PrivOp::kMovToAr, 0xFF, 8, kArItc, 0xFFFFFFFFu);
    check_priv(kB_mov_from_itc, 0, PrivOp::kMovFromAr, 8, 0xFF, kArItc, 0xFFFFFFFFu);
    check_priv(kB_itc_d, 0, PrivOp::kItcD, 0xFF, 8, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_itc_i, 0, PrivOp::kItcI, 0xFF, 8, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_itr_d, 0, PrivOp::kItrD, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_itr_i, 0, PrivOp::kItrI, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_ptc_e, 0, PrivOp::kPtcE, 0xFF, 0xFF, 8, 0xFFFFFFFFu);
    check_priv(kB_ptc_l, 0, PrivOp::kPtcL, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_ptc_g, 0, PrivOp::kPtcG, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_ptc_ga, 0, PrivOp::kPtcGa, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_ptr_d, 0, PrivOp::kPtrD, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_ptr_i, 0, PrivOp::kPtrI, 0xFF, 8, 9, 0xFFFFFFFFu);
    check_priv(kB_thash, 0, PrivOp::kThash, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_ttag, 0, PrivOp::kTtag, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_tpa, 0, PrivOp::kTpa, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_tak, 0, PrivOp::kTak, 8, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_fc, 0, PrivOp::kFc, 0xFF, 0xFF, 9, 0xFFFFFFFFu);
    check_priv(kB_rfi, 2, PrivOp::kRfi, 0xFF, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_bsw0, 2, PrivOp::kBsw0, 0xFF, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_bsw1, 2, PrivOp::kBsw1, 0xFF, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_cover, 2, PrivOp::kCover, 0xFF, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_vmsw0, 2, PrivOp::kVmsw0, 0xFF, 0xFF, 0xFF, 0xFFFFFFFFu);
    check_priv(kB_vmsw1, 2, PrivOp::kVmsw1, 0xFF, 0xFF, 0xFF, 0xFFFFFFFFu);
}

// ----------------------------------------------------------------------------
// 2. GuestPhysMap Tests (sparse 44-bit GPA, read/write, cross-page read_phys)
// ----------------------------------------------------------------------------
void test_guest_phys_map() {
    reset_pool();
    HwOps ops = make_ops();
    GuestPhysMap pm;
    CHECK(pm.init(ops));

    const hal::PhysAddr p0 = mock_alloc_page();
    const hal::PhysAddr p1 = mock_alloc_page();
    const hal::PhysAddr p_hi = mock_alloc_page();
    memset(mock_phys_ptr(p0), 0xAA, 4096);
    memset(mock_phys_ptr(p1), 0xBB, 4096);

    CHECK(pm.map(0x100000ULL, p0, 1, true));
    CHECK(pm.map(0x101000ULL, p1, 1, false));
    CHECK(pm.map(0x0000040000000000ULL, p_hi, 1, true)); // 4 TiB GPA

    hal::PhysAddr out = 0;
    bool w = false;
    CHECK(pm.lookup(0x100123ULL, out, w));
    CHECK_EQ(out, p0 + 0x123ULL);
    CHECK(w);

    CHECK(pm.lookup(0x101456ULL, out, w));
    CHECK_EQ(out, p1 + 0x456ULL);
    CHECK(!w);

    CHECK(pm.lookup(0x0000040000000FF0ULL, out, w));
    CHECK_EQ(out, p_hi + 0xFF0ULL);
    CHECK(w);

    // Cross-page read_phys across p0 -> p1 boundary
    uint8_t buf[16]{};
    CHECK(pm.read_phys(0x100FF8ULL, buf, 16));
    for (int i = 0; i < 8; ++i) CHECK_EQ(buf[i], 0xAAu);
    for (int i = 8; i < 16; ++i) CHECK_EQ(buf[i], 0xBBu);

    // Unmap p0 and confirm lookup fails
    CHECK(pm.map(0x100000ULL, 0, 1, false));
    CHECK(!pm.lookup(0x100000ULL, out, w));

    pm.destroy();
    mock_free_page(p0);
    mock_free_page(p1);
    mock_free_page(p_hi);
}

// ----------------------------------------------------------------------------
// 3. Vtlb Tests (ITR/DTR variable page sizes, TC, Short & Long VHPT, Purges)
// ----------------------------------------------------------------------------
void test_vtlb() {
    reset_pool();
    HwOps ops = make_ops();
    GuestPhysMap pm;
    CHECK(pm.init(ops));
    Vtlb vtlb;
    vtlb.reset();

    // Insert 16 MiB DTR0 in Region 7 (RID=7, key=0x123)
    const uint64_t rr7 = (7ULL << kRrRidShift) | (24ULL << kRrPsShift) | kRrVe;
    const uint64_t va_r7 = 0xE000000001000000ULL;
    const uint64_t itir_16m = (24ULL << kItirPsShift) | (0x123ULL << kItirKeyShift);
    const uint64_t pte_16m = 0x0000000002000000ULL | kPtePresent | kPteAccessed | kPteDirty | kPteArRw;
    vtlb.insert_tr(false, 0, va_r7, itir_16m, pte_16m, 7u);

    uint64_t gpa = 0, pte = 0;
    uint8_t ps = 0;
    uint32_t key = 0;
    CHECK(vtlb.lookup(va_r7 + 0x567890ULL, rr7, 0, false, &pm, gpa, pte, ps, &key));
    CHECK_EQ(gpa, 0x02567890ULL);
    CHECK_EQ(ps, 24u);
    CHECK_EQ(key, 0x123u);
    // Instruction lookup must miss DTR0
    CHECK(!vtlb.lookup(va_r7 + 0x567890ULL, rr7, 0, true, &pm, gpa, pte, ps));

    // Insert 4 KiB ITC entry in Region 0 (RID=0x42)
    const uint64_t rr0 = (0x42ULL << kRrRidShift) | (12ULL << kRrPsShift);
    const uint64_t va_u = 0x0000000040002000ULL;
    vtlb.insert_tc(true, va_u, 12ULL << kItirPsShift, 0x0000000000500000ULL | kPtePresent | kPteAccessed | kPteArRx, 0x42u);
    CHECK(vtlb.lookup(va_u + 0x20u, rr0, 0, true, &pm, gpa, pte, ps));
    CHECK_EQ(gpa, 0x00500020ULL);
    CHECK_EQ(ps, 12u);

    // Purge range removes TC but leaves DTR when include_tr == false
    vtlb.purge_range(va_u, 12u, 0x42u, false, true, true);
    CHECK(!vtlb.lookup(va_u, rr0, 0, true, &pm, gpa, pte, ps));
    vtlb.purge_range(va_r7, 24u, 7u, false, true, true);
    CHECK(vtlb.lookup(va_r7 + 0x100u, rr7, 0, false, &pm, gpa, pte, ps));
    vtlb.purge_range(va_r7, 24u, 7u, true, false, true);
    CHECK(!vtlb.lookup(va_r7 + 0x100u, rr7, 0, false, &pm, gpa, pte, ps));

    // Long-format VHPT walk in guest RAM (PTA at Region 7 GPA 0x200000, size = 32 KiB (sz=15), VF=1, VE=1)
    const hal::PhysAddr vhpt_hpa = mock_alloc_page();
    CHECK(pm.map(0x200000ULL, vhpt_hpa, 1, true));
    const uint64_t pta_long = 0xE000000000200000ULL | (15ULL << 2) | kPtaVf | kPtaVe;
    const uint64_t rr_vhpt = (0x5ULL << kRrRidShift) | (12ULL << kRrPsShift) | kRrVe;
    const uint64_t va_vhpt = 0x0000000000003000ULL;
    const uint64_t iha = Vtlb::compute_thash(va_vhpt, pta_long, rr_vhpt);
    const uint64_t tag = Vtlb::compute_ttag(va_vhpt, rr_vhpt);
    const uint64_t vhpt_off = (iha & kPhysAddrMask) - 0x200000ULL;
    CHECK(vhpt_off + 32u <= 4096u);
    uint64_t ent[4] = {0x0000000000999000ULL | kPtePresent | kPteAccessed | kPteDirty | kPteArRw,
                       (12ULL << kItirPsShift) | (0x77ULL << kItirKeyShift), tag, 0ULL};
    memcpy(static_cast<uint8_t*>(mock_phys_ptr(vhpt_hpa)) + vhpt_off, ent, 32);

    CHECK(vtlb.lookup(va_vhpt + 0xABu, rr_vhpt, pta_long, false, &pm, gpa, pte, ps, &key));
    CHECK_EQ(gpa, 0x009990ABULL);
    CHECK_EQ(key, 0x77u);

    pm.destroy();
    mock_free_page(vhpt_hpa);
}

// ----------------------------------------------------------------------------
// 4. Vlsapic & Viosapic Tests
// ----------------------------------------------------------------------------
void test_sapic_and_iosapic() {
    Vpd vpd{};
    Vlsapic sapic;
    sapic.reset(&vpd, 3u);
    CHECK_EQ(vpd.vcr[kCrLid], 3ULL << 24);
    CHECK_EQ(vpd.vhpi, kSpuriousVec);

    // Queue vec 0x45 and vec 0x82: higher priority (0x82) delivered first
    sapic.set_vector(vpd, 0x45u);
    sapic.set_vector(vpd, 0x82u);
    CHECK_EQ(vpd.vhpi, 0x82u);

    // TPR class 8 masks 0x82 (class 8 <= 8)
    vpd.vcr[kCrTpr] = 8ULL << 4;
    sapic.update_vhpi(vpd);
    CHECK_EQ(vpd.vhpi, kSpuriousVec);

    // Unmask TPR -> read_ivr returns 0x82, puts 0x82 in VISR, blocks 0x45 until EOI
    vpd.vcr[kCrTpr] = 0;
    sapic.update_vhpi(vpd);
    CHECK_EQ(sapic.read_ivr(vpd), 0x82u);
    CHECK_EQ(vpd.vhpi, kSpuriousVec); // 0x45 is lower priority than in-service 0x82
    sapic.write_eoi(vpd);
    CHECK_EQ(vpd.vhpi, 0x45u);
    CHECK_EQ(sapic.read_ivr(vpd), 0x45u);
    sapic.write_eoi(vpd);
    CHECK_EQ(vpd.vhpi, kSpuriousVec);

    // Interval timer (cr.itv + cr.itm)
    vpd.vcr[kCrItv] = 0xEFu; // unmasked, vector 0xEF
    vpd.vcr[kCrItm] = 5000ULL;
    CHECK(!sapic.check_timer(vpd, 4999ULL));
    CHECK(sapic.check_timer(vpd, 5000ULL));
    CHECK_EQ(vpd.vhpi, 0xEFu);

    // Virtual IOSAPIC level-triggered pin 4 -> vector 0x34 on vCPU 1
    Viosapic io;
    io.init(0x80110000ULL, 0xFEE00000ULL, 24u);
    // Program RTE[4]: low = 0x34 | level(1<<15), high = dest 1 (1<<24 -> bit 56)
    io.mmio_write(0x80110000ULL, 0x10u + 4u * 2u);
    io.mmio_write(0x80110010ULL, 0x34u | (1u << 15));
    io.mmio_write(0x80110000ULL, 0x10u + 4u * 2u + 1u);
    io.mmio_write(0x80110010ULL, 1u << 24);
    auto d1 = io.set_irq(4u, true);
    CHECK(d1.fire && d1.dest_vcpu == 1u && d1.vector == 0x34u);
    // Duplicate assert while IRR set does not re-fire
    auto d2 = io.set_irq(4u, true);
    CHECK(!d2.fire);
    // EOI while line still high re-fires!
    auto d3 = io.mmio_write(0x80110040ULL, 0x34u);
    CHECK(d3.fire && d3.dest_vcpu == 1u && d3.vector == 0x34u);
    // Deassert + EOI stays quiet
    (void)io.set_irq(4u, false);
    auto d4 = io.mmio_write(0x80110040ULL, 0x34u);
    CHECK(!d4.fire);
}

// ----------------------------------------------------------------------------
// 5. Full Hypervisor Integration Tests (Exits, MMIO, Priv Insns, RSE, SMP, Run)
// ----------------------------------------------------------------------------
void test_hypervisor_full() {
    reset_pool();
    Hypervisor hv;
    hv.init(make_ops(), 0x110000ULL, true, 0x201u, 0xFULL, kVpdSize);
    hv.register_vpd_pool(g_vpd_pool, reinterpret_cast<uintptr_t>(g_vpd_pool), 4u);
    hv.register_vhpt_pool(&g_vhpt_pool[0][0], reinterpret_cast<uintptr_t>(g_vhpt_pool), 4u);

    abi::VmCaps caps{};
    CHECK(hv.query(&caps));
    CHECK_EQ(caps.backend, abi::kVmBackendIntelVti);
    CHECK((caps.caps & (abi::kVmCapNative | abi::kVmCapNestedPaging | abi::kVmCapIrqInject)) ==
          (abi::kVmCapNative | abi::kVmCapNestedPaging | abi::kVmCapIrqInject));

    auto* vm = hv.create_vm();
    CHECK(vm != nullptr);
    auto* v0 = hv.create_vcpu(*vm);
    auto* v1 = hv.create_vcpu(*vm);
    CHECK(v0 != nullptr && v1 != nullptr);
    CHECK_EQ(g_hw.pal_create_cnt, 2u);
    CHECK(hv.create_irqchip(*vm, 0x80110000ULL, 0xFEE00000ULL, 24u));

    // Verify expanded hardware VAC acceleration (including kVacInt) and active 64 KiB long-format shadow VHPT
    CHECK_EQ(v0->vpd->vac, kVacInt | kVacFromIntCr | kVacToIntCr | kVacFromPsr | kVacFromCpuid | kVacCover);
    CHECK((v0->vpd->vac & kVacBsw) == 0);
    CHECK_EQ(v0->guest.shadow_pta, kShadowVhptVa | (16ULL << 2) | kPtaVf | kPtaVe);
    CHECK((v0->guest.shadow_rr[0] & kRrVe) != 0);
    CHECK((v0->guest.shadow_rr[7] & kRrVe) != 0);

    // Map 2 pages of guest RAM at GPA 0x100000 (RW) and 1 page ROM at 0x200000 (RO)
    const hal::PhysAddr ram0 = mock_alloc_page();
    const hal::PhysAddr ram1 = mock_alloc_page();
    const hal::PhysAddr rom0 = mock_alloc_page();
    CHECK(hv.map(*vm, 0x100000ULL, ram0, 1, true));
    CHECK(hv.map(*vm, 0x101000ULL, ram1, 1, true));
    CHECK(hv.map(*vm, 0x200000ULL, rom0, 1, false));

    auto put_bundle = [&](uint64_t gpa, const uint64_t b[2]) {
        hal::PhysAddr hpa = 0;
        bool w = false;
        CHECK(vm->phys.lookup(gpa, hpa, w));
        memcpy(mock_phys_ptr(hpa), b, 16);
    };

    // 5a. get_regs / set_regs round-trip + nested RSE with NaT collection boundary!
    abi::VmRegs regs{};
    CHECK(hv.get_regs(*v0, &regs));
    regs.iip = 0x100000ULL;
    regs.vpsr = kPsrBn | kPsrIc;
    regs.r[8] = 0xCAFEBABEULL;
    regs.bank0[0] = 0x1111222233334444ULL;
    regs.b[0] = 0x100040ULL;
    regs.pr = 0xC1ULL; // p0, p6, p7 set
    regs.kr[3] = 0xDEADBEEF00000003ULL;
    CHECK(hv.set_regs(*v0, regs));
    abi::VmRegs regs2{};
    CHECK(hv.get_regs(*v0, &regs2));
    CHECK_EQ(regs2.r[8], 0xCAFEBABEULL);
    CHECK_EQ(regs2.bank0[0], 0x1111222233334444ULL);
    CHECK_EQ(regs2.b[0], 0x100040ULL);
    CHECK_EQ(regs2.kr[3], 0xDEADBEEF00000003ULL);
    CHECK((v0->guest.ifs & (1ULL << 63)) != 0); // valid bit set for rfi

    // Test read_gr/write_gr across nested RSE frame spanning slot 63 NaT collection!
    // Suppose bspstore starts at slot 60, 2 caller regs at slots 60, 61, then current frame (sof=3) at slots 62, 64, 65 -> end_slot=66!
    v0->guest.bspstore = 0x50000ULL + 60u * 8u;
    v0->guest.ifs = (1ULL << 63) | 3ULL; // sof=3
    v0->guest.k_bsp_end = v0->guest.rse_buf_pa + 66u * 8u;
    hv.write_gr(*v0, 32u, 0xA032ULL);
    hv.write_gr(*v0, 33u, 0xA033ULL);
    hv.write_gr(*v0, 34u, 0xA034ULL);
    CHECK_EQ(hv.read_gr(*v0, 32u), 0xA032ULL);
    CHECK_EQ(hv.read_gr(*v0, 33u), 0xA033ULL);
    CHECK_EQ(hv.read_gr(*v0, 34u), 0xA034ULL);
    uint64_t raw62 = 0, raw63 = 0, raw64 = 0, raw65 = 0;
    memcpy(&raw62, v0->rse_buf + 62u * 8u, 8);
    memcpy(&raw63, v0->rse_buf + 63u * 8u, 8);
    memcpy(&raw64, v0->rse_buf + 64u * 8u, 8);
    memcpy(&raw65, v0->rse_buf + 65u * 8u, 8);
    CHECK_EQ(raw62, 0xA032ULL);
    CHECK_EQ(raw63, 0ULL);      // NaT collection slot untouched!
    CHECK_EQ(raw64, 0xA033ULL);
    CHECK_EQ(raw65, 0xA034ULL);

    // 5b. Metaphysical TLB refill for RAM GPA 0x100000
    abi::VmRun run{};
    v0->guest.ifa = 0x100020ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.tlb_insert_cnt, 1u);
    CHECK(!g_hw.last_tlb_inst);
    CHECK_EQ(g_hw.last_tlb_va, 0x100000ULL);
    CHECK_EQ(g_hw.last_tlb_pte & ~0xFFFULL, ram0);

    // 5c. MMIO load with post-inc (`ld8 r8 = [r9], 16`)
    put_bundle(0x100000ULL, kB_ld8_inc_imm);
    v0->guest.iip = 0x100000ULL;
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.r[8] = 0;
    v0->guest.r[9] = 0x47F0000000ULL;
    v0->guest.ifa = 0x47F0000000ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kExit);
    CHECK_EQ(run.exit.reason, abi::kVmExitMmio);
    CHECK_EQ(run.exit.mmio_gpa, 0x47F0000000ULL);
    CHECK_EQ(run.exit.mmio_size, 8u);
    CHECK_EQ(run.exit.mmio_write, 0u);
    // Complete MMIO load -> r8 gets value, r9 incremented by 16, RI advances 0 -> 1
    run.flags = abi::kVmRunMmio;
    run.load = 0x1122334455667788ULL;
    hv.apply_run_inputs(*v0, run);
    CHECK_EQ(v0->guest.r[8], 0x1122334455667788ULL);
    CHECK_EQ(v0->guest.r[9], 0x47F0000010ULL);
    CHECK_EQ((v0->vpd->vpsr >> kPsrRiShift) & 3ULL, 1ULL);

    // 5d. MMIO load with predicate false (p6 == 0) skips cleanly in-kernel!
    put_bundle(0x100010ULL, kB_ld4_pred_p6);
    v0->guest.iip = 0x100010ULL;
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.pr = 1ULL; // p6 == 0
    v0->guest.ifa = 0x47F0000000ULL;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ((v0->vpd->vpsr >> kPsrRiShift) & 3ULL, 1ULL);

    // 5e. Slot-1 MMIO store (`st4 [r9] = r8`)
    put_bundle(0x100020ULL, kB_slot1_st4);
    v0->guest.iip = 0x100020ULL;
    v0->vpd->vpsr = kPsrBn | kPsrIc | (1ULL << kPsrRiShift);
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.r[8] = 0xDEADBEEFULL;
    v0->guest.r[9] = 0x50000000ULL;
    v0->guest.ifa = 0x50000000ULL;
    v0->guest.isr = kIsrW;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kExit);
    CHECK_EQ(run.exit.reason, abi::kVmExitMmio);
    CHECK_EQ(run.exit.mmio_write, 1u);
    CHECK_EQ(run.exit.mmio_size, 4u);
    CHECK_EQ(run.exit.mmio_data, 0xDEADBEEFULL);
    run.flags = abi::kVmRunMmio;
    hv.apply_run_inputs(*v0, run);
    CHECK_EQ((v0->vpd->vpsr >> kPsrRiShift) & 3ULL, 2ULL);

    // 5f. In-kernel IOSAPIC MMIO & Local SAPIC IPI to vCPU 1!
    put_bundle(0x100030ULL, kB_st4_rel);
    v0->guest.iip = 0x100030ULL;
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.r[14] = 0x65ULL;            // vector 0x65
    v0->guest.r[15] = 0xFEE01000ULL;      // Local SAPIC dest = vCPU 1
    v0->guest.ifa = 0xFEE01000ULL;
    v0->guest.isr = kIsrW;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v1->vpd->vhpi, 0x65u);
    CHECK_EQ(hv.vm_wake(*vm), 2u); // vCPU 1 -> 1-based id 2

    // 5g. Privileged instruction emulation via kVecVirtFault
    auto exec_priv = [&](const uint64_t b[2], uint8_t slot) {
        put_bundle(0x100040ULL, b);
        v0->guest.iip = 0x100040ULL;
        v0->vpd->vpsr = (v0->vpd->vpsr & ~kPsrRiMask) | (static_cast<uint64_t>(slot) << kPsrRiShift);
        v0->guest.host_ipsr = v0->vpd->vpsr;
        return hv.handle_exit(*v0, kVecVirtFault, run);
    };

    // ssm 0x6000 (sets PSR.ic | PSR.i) -> rsm 0x4000 (clears PSR.i)
    v0->vpd->vpsr = kPsrBn;
    CHECK(exec_priv(kB_ssm, 0) == Hypervisor::StepResult::kResume);
    CHECK((v0->vpd->vpsr & (kPsrIc | kPsrI)) == (kPsrIc | kPsrI));
    CHECK(exec_priv(kB_rsm, 0) == Hypervisor::StepResult::kResume);
    CHECK((v0->vpd->vpsr & kPsrI) == 0 && (v0->vpd->vpsr & kPsrIc) != 0);

    // mov cr.iva = r8
    v0->guest.r[8] = 0x180000ULL;
    CHECK(exec_priv(kB_mov_cr_iva, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->vpd->vcr[kCrIva], 0x180000ULL);

    // mov rr[r9] = r8, mov r8 = rr[r9]
    v0->guest.r[9] = 5ULL << 61;
    v0->guest.r[8] = (0x1234ULL << kRrRidShift) | (12ULL << kRrPsShift);
    CHECK(exec_priv(kB_mov_to_rr, 0) == Hypervisor::StepResult::kResume);
    v0->guest.r[8] = 0;
    CHECK(exec_priv(kB_mov_from_rr, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.r[8], (0x1234ULL << kRrRidShift) | (12ULL << kRrPsShift));

    // mov r8 = cpuid[r9] (index 0 -> "Genu")
    v0->guest.r[9] = 0;
    v0->guest.r[8] = 0;
    CHECK(exec_priv(kB_mov_cpuid, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.r[8], 0x756E6547ULL);

    // mov ar.itc = r8 -> mov r8 = ar.itc
    g_hw.now = 500000ULL;
    v0->guest.r[8] = 900000ULL;
    CHECK(exec_priv(kB_mov_to_itc, 0) == Hypervisor::StepResult::kResume);
    g_hw.now = 500123ULL;
    v0->guest.r[8] = 0;
    CHECK(exec_priv(kB_mov_from_itc, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.r[8], 900123ULL);

    // itr.d + tpa + tak + fc + ptc.ga SMP broadcast
    v0->vpd->vpsr |= kPsrDt;
    v0->vpd->vcr[kCrIfa] = (5ULL << 61) | 0x0000000000004000ULL;
    v0->vpd->vcr[kCrItir] = (12ULL << kItirPsShift) | (0x55ULL << kItirKeyShift);
    v0->guest.r[9] = 0; // DTR slot 0
    v0->guest.r[8] = 0x101000ULL | kPtePresent | kPteAccessed | kPteDirty | kPteArRw;
    CHECK(exec_priv(kB_itr_d, 0) == Hypervisor::StepResult::kResume);

    v0->guest.r[9] = (5ULL << 61) | 0x0000000000004123ULL;
    v0->guest.r[8] = 0;
    CHECK(exec_priv(kB_tpa, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.r[8], 0x101123ULL);

    v0->guest.r[8] = 0;
    CHECK(exec_priv(kB_tak, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.r[8], 0x55ULL << kItirKeyShift);

    CHECK(exec_priv(kB_fc, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.icache_sync_cnt, 1u);

    // ptc.ga broadcasts pending_flush to vCPU 1
    v1->pending_flush = 0;
    v0->guest.r[9] = (5ULL << 61) | 0x4000ULL;
    v0->guest.r[8] = 12ULL << 2;
    CHECK(exec_priv(kB_ptc_ga, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v1->pending_flush, 1u);

    // bsw.0 / bsw.1 bank switching
    v0->guest.r[16] = 0xAAAAULL;
    v0->vpd->vbgr[0] = 0xBBBBULL;
    CHECK((v0->vpd->vpsr & kPsrBn) != 0);
    CHECK(exec_priv(kB_bsw0, 2) == Hypervisor::StepResult::kResume);
    CHECK((v0->vpd->vpsr & kPsrBn) == 0);
    CHECK_EQ(v0->guest.r[16], 0xBBBBULL);
    CHECK_EQ(v0->vpd->vbgr[0], 0xAAAAULL);
    CHECK(exec_priv(kB_bsw1, 2) == Hypervisor::StepResult::kResume);
    CHECK((v0->vpd->vpsr & kPsrBn) != 0);
    CHECK_EQ(v0->guest.r[16], 0xAAAAULL);

    // rfi restores ipsr, iip, ifs, and swaps banks without advancing RI
    v0->vpd->vcr[kCrIpsr] = kPsrIc | (2ULL << kPsrRiShift); // bn=0, ri=2
    v0->vpd->vcr[kCrIip] = 0x100800ULL;
    v0->vpd->vcr[kCrIfs] = (1ULL << 63) | 7ULL;
    CHECK(exec_priv(kB_rfi, 2) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x100800ULL);
    CHECK_EQ(v0->guest.ifs, (1ULL << 63) | 7ULL);
    CHECK_EQ((v0->vpd->vpsr >> kPsrRiShift) & 3ULL, 2ULL);
    CHECK((v0->vpd->vpsr & kPsrBn) == 0);
    CHECK_EQ(v0->guest.r[16], 0xBBBBULL);

    // CPL=3 executing privileged ssm reflects kVecGeneralExc (kGePrivOp) to guest IVA+0x5400!
    v0->vpd->vpsr = kPsrBn | kPsrIc | (3ULL << kPsrCplShift);
    CHECK(exec_priv(kB_ssm, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x180000ULL + kVecGeneralExc);
    CHECK_EQ(v0->vpd->vcr[kCrIsr], kGePrivOp);
    CHECK_EQ((v0->vpd->vpsr >> kPsrCplShift) & 3ULL, 0ULL);

    // 5h. Break hypercalls vs guest user-space break reflection
    // PAL break 0x110000 -> kVmExitVmmcall
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.iip = 0x100100ULL;
    v0->guest.iim = abi::kIa64BreakPalCall;
    CHECK(hv.handle_exit(*v0, kVecBreak, run) == Hypervisor::StepResult::kExit);
    CHECK_EQ(run.exit.reason, abi::kVmExitVmmcall);
    CHECK_EQ(run.exit.iim, abi::kIa64BreakPalCall);

    // Raw krnl.elf PAL call: break 0x100000 at CPL=0 with IVA != 0 -> kVmExitVmmcall!
    v0->vpd->vpsr = kPsrBn | kPsrIc; // CPL 0
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.iim = abi::kIa64BreakLinuxSyscall;
    CHECK(hv.handle_exit(*v0, kVecBreak, run) == Hypervisor::StepResult::kExit);
    CHECK_EQ(run.exit.reason, abi::kVmExitVmmcall);

    // Guest user process: break 0x100000 at CPL=3 with IVA != 0 -> reflect to IVA+0x2C00!
    v0->vpd->vpsr = kPsrBn | kPsrIc | (3ULL << kPsrCplShift);
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.iim = abi::kIa64BreakLinuxSyscall;
    CHECK(hv.handle_exit(*v0, kVecBreak, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x180000ULL + kVecBreak);
    CHECK_EQ(v0->vpd->vcr[kCrIim], abi::kIa64BreakLinuxSyscall);

    // 5i. Virtual Dirty-Bit fault reflection when guest PTE has D=0
    v0->vpd->vpsr = kPsrBn | kPsrIc | kPsrDt;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->vpd->vrr[0] = (0x99ULL << kRrRidShift) | (12ULL << kRrPsShift);
    v0->vtlb.insert_tc(false, 0x8000ULL, 12ULL << kItirPsShift, 0x101000ULL | kPtePresent | kPteAccessed | kPteArRw, 0x99u);
    v0->guest.ifa = 0x8010ULL;
    v0->guest.isr = kIsrW;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x180000ULL + kVecDirtyBit);

    // 5j. Full Hypervisor::run() loop with scripted vti_enter sequence
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.iip = 0x100040ULL;
    put_bundle(0x100040ULL, kB_ssm);
    g_hw.script_len = 3;
    g_hw.script_pos = 0;
    // Step 0: metaphysical RAM TLB miss (handled in-kernel -> resume)
    g_hw.script_vecs[0] = kVecAltDtlbMiss;
    g_hw.script_ifa[0] = 0x100000ULL;
    g_hw.script_isr[0] = 0;
    // Step 1: virtualized ssm (handled in-kernel -> resume)
    g_hw.script_vecs[1] = kVecVirtFault;
    // Step 2: host external IRQ (services host IRQ -> exits with kVmExitIntr)
    g_hw.script_vecs[2] = kVecExternalInt;

    abi::VmRun r2{};
    r2.limit_us = 10000u;
    CHECK(hv.run(*v0, &r2));
    CHECK_EQ(r2.exit.reason, abi::kVmExitIntr);
    CHECK_EQ(g_hw.pal_restore_cnt, 1u);
    CHECK_EQ(g_hw.host_irq_cnt, 1u);
    CHECK((v0->vpd->vpsr & kPsrI) != 0); // ssm executed inside run() loop!
    // Lazy High-FPU (f32..f127) must load/save ONCE per run() across all 3 exits!
    CHECK_EQ(g_hw.fpu_hi_load_cnt, 1u);
    CHECK_EQ(g_hw.fpu_hi_save_cnt, 1u);
    CHECK_EQ(g_hw.last_fpu_hi_pa, v0->guest.fpu_pa + 30u * 16u);
    // Hardware shadow VHPT must have pinned DTR7 for shadow_rr[7]!
    CHECK(g_hw.vhpt_pin_cnt >= 1u);
    CHECK_EQ(g_hw.last_vhpt_pin_rr, v0->guest.shadow_rr[7]);

    // 5k. Large-page shadow TLB promotion (64 KiB contiguous span) & shadow VHPT population/invalidation!
    const hal::PhysAddr c64 = reinterpret_cast<uintptr_t>(g_contig64k);
    CHECK(hv.map(*vm, 0x300000ULL, c64, 16, true));
    // Metaphysical access at 0x301234 promotes to 64 KiB (ps=16) shadow TLB entry!
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.ifa = 0x301234ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.last_tlb_ps, 16u);
    CHECK_EQ(g_hw.last_tlb_va, 0x300000ULL);
    CHECK_EQ(g_hw.last_tlb_pte & ~0xFFFFULL, c64);

    // Virtual 64 KiB DTR with rr.ps=16 populates BOTH hardware TLB (ps=16) AND 64 KiB shadow VHPT!
    v0->vpd->vpsr = kPsrBn | kPsrIc | kPsrDt;
    v0->vpd->vrr[4] = (0x44ULL << kRrRidShift) | (16ULL << kRrPsShift);
    v0->vtlb.insert_tr(false, 2, (4ULL << 61) | 0x0000000000400000ULL, 16ULL << kItirPsShift,
                       0x300000ULL | kPtePresent | kPteAccessed | kPteDirty | kPteArRw, 0x44u);
    // Sync shadow_rr[4] via mov rr[r9]=r8 path or apply_run_inputs(kVmRunIp)
    abi::VmRun r_sync{};
    r_sync.flags = abi::kVmRunIp;
    r_sync.iip = v0->guest.iip;
    r_sync.ipsr = v0->vpd->vpsr;
    hv.apply_run_inputs(*v0, r_sync);
    v0->guest.ifa = (4ULL << 61) | 0x0000000000405678ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.last_tlb_ps, 16u);
    CHECK_EQ(g_hw.last_tlb_va, (4ULL << 61) | 0x0000000000400000ULL);
    // Confirm the exact shadow VHPT entry is populated & valid!
    const uint64_t srr4 = v0->guest.shadow_rr[4];
    const uint64_t exp_iha = Vtlb::compute_thash((4ULL << 61) | 0x400000ULL, v0->guest.shadow_pta, srr4);
    const uint64_t exp_tag = Vtlb::compute_ttag((4ULL << 61) | 0x400000ULL, srr4) & ~(1ULL << 63);
    const uint64_t* vent = v0->vhpt + ((exp_iha & (kShadowVhptSize - 32u)) >> 3);
    CHECK_EQ(vent[0] & ~0xFFFFULL, c64);
    CHECK_EQ(vent[1], 16ULL << kItirPsShift);
    CHECK_EQ(vent[2], exp_tag);

    // ptc.l invalidates that shadow VHPT slot!
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.r[9] = (4ULL << 61) | 0x400000ULL;
    v0->guest.r[8] = 16ULL << 2;
    v0->guest.shadow_rr[4] = srr4;
    CHECK(exec_priv(kB_ptc_l, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(vent[2], 1ULL << 63);

    // Mixed permissions inside the 64 KiB block: making page 5 read-only prevents 64 KiB promotion!
    CHECK(hv.map(*vm, 0x305000ULL, c64 + 0x5000ULL, 1, false));
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.ifa = 0x305100ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.last_tlb_ps, 12u); // dropped cleanly to 4 KiB RO!
    CHECK_EQ(g_hw.last_tlb_pte & kPteDirty, 0ULL);

    // kVecVhptTrans re-pins DTR7 automatically!
    const uint32_t prev_pins = g_hw.vhpt_pin_cnt;
    v0->guest.ifa = 0x100000ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecVhptTrans, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.vhpt_pin_cnt, prev_pins + 1u);

    // 5l. Hash-indexed Vtlb (256 4K TC + 16 large-page TC) stress test
    v0->vtlb.purge_all_tc();
    const uint64_t rr_hash = (0x77ULL << kRrRidShift) | (12ULL << kRrPsShift);
    for (uint64_t p = 0; p < 120u; ++p) {
        v0->vtlb.insert_tc(false, 0x1000000ULL + (p << 12), 12ULL << kItirPsShift,
                           (0x2000000ULL + (p << 12)) | kPtePresent | kPteAccessed | kPteDirty | kPteArRw, 0x77u);
    }
    // Plus a 64 KiB large TC entry
    v0->vtlb.insert_tc(false, 0x5000000ULL, 16ULL << kItirPsShift,
                       0x6000000ULL | kPtePresent | kPteAccessed | kPteDirty | kPteArRw, 0x77u);
    {
        uint64_t out_g = 0, out_p = 0;
        uint8_t out_ps = 0;
        for (uint64_t p = 0; p < 120u; ++p) {
            CHECK(v0->vtlb.lookup(0x1000000ULL + (p << 12) + 0x42u, rr_hash, 0, false, &vm->phys, out_g, out_p, out_ps));
            CHECK_EQ(out_g, 0x2000000ULL + (p << 12) + 0x42u);
        }
        CHECK(v0->vtlb.lookup(0x5003456ULL, rr_hash, 0, false, &vm->phys, out_g, out_p, out_ps));
        CHECK_EQ(out_g, 0x6003456ULL);
        CHECK_EQ(out_ps, 16u);
        v0->vtlb.purge_range(0x1005000ULL, 12u, 0x77u, false, false, true);
        CHECK(!v0->vtlb.lookup(0x1005000ULL, rr_hash, 0, false, &vm->phys, out_g, out_p, out_ps));
        CHECK(v0->vtlb.lookup(0x1006000ULL, rr_hash, 0, false, &vm->phys, out_g, out_p, out_ps));
    }

    // 5m. RID-generation versioning: 15 ptc.e flushes avoid hardware ptc.e, 16th wraps and calls tlb_purge_all once!
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->rid_gen = 0;
    const uint32_t purges_before = g_hw.tlb_purge_all_cnt;
    uint64_t prev_srr0 = v0->guest.shadow_rr[0];
    for (uint32_t k = 1; k < Hypervisor::kRidGens; ++k) {
        CHECK(exec_priv(kB_ptc_e, 0) == Hypervisor::StepResult::kResume);
        CHECK_EQ(v0->rid_gen, k);
        CHECK(v0->guest.shadow_rr[0] != prev_srr0);
        prev_srr0 = v0->guest.shadow_rr[0];
    }
    CHECK_EQ(g_hw.tlb_purge_all_cnt, purges_before); // ZERO hardware ptc.e across 15 flushes!
    CHECK(exec_priv(kB_ptc_e, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->rid_gen, 0u);
    CHECK_EQ(g_hw.tlb_purge_all_cnt, purges_before + 1u); // exactly 1 hardware ptc.e on wrap!

    // 5n. Hardware virtual external interrupt (kVecVirtExtInt 0x6200 via kVacInt)
    v0->vpd->vcr[kCrIva] = 0x180000ULL;
    v0->vpd->vcr[kCrTpr] = 0;
    v0->vpd->vpsr = kPsrBn | kPsrIc | kPsrI;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.iip = 0x100200ULL;
    v0->lsapic.set_vector(*v0->vpd, 0x77u);
    CHECK(hv.handle_exit(*v0, kVecVirtExtInt, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x180000ULL + kVecExternalInt);
    CHECK_EQ(v0->lsapic.read_ivr(*v0->vpd), 0x77u);
    v0->lsapic.write_eoi(*v0->vpd);

    // 5o. Protection-Key (pkr[]) enforcement when PSR.pk=1!
    v0->vpd->vpsr = kPsrBn | kPsrIc | kPsrDt | kPsrPk;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->vpd->vrr[0] = (0x88ULL << kRrRidShift) | (12ULL << kRrPsShift);
    v0->vtlb.insert_tc(false, 0x9000ULL, (12ULL << kItirPsShift) | (0x321ULL << kItirKeyShift),
                       0x101000ULL | kPtePresent | kPteAccessed | kPteDirty | kPteArRw, 0x88u);
    for (int k = 0; k < 16; ++k) v0->pkr[k] = 0;
    // Key 0x321 missing -> reflects kVecDataKeyMiss (0x1C00)
    v0->guest.ifa = 0x9010ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x180000ULL + kVecDataKeyMiss);

    // Install PKR[2] with key=0x321 and write-disable (kPkrWd) via mov pkr[r9]=r8
    v0->vpd->vpsr = kPsrBn | kPsrIc | kPsrDt | kPsrPk;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    const uint32_t gen_before_pkr = v0->rid_gen;
    v0->guest.r[9] = 2u;
    v0->guest.r[8] = kPkrValid | kPkrWd | (0x321ULL << kPkrKeyShift);
    CHECK(exec_priv(kB_mov_to_pkr, 0) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->rid_gen, (gen_before_pkr + 1u) & (Hypervisor::kRidGens - 1u));
    // Data read succeeds with shadow PTE forced RO (D=0)
    v0->guest.ifa = 0x9010ULL;
    v0->guest.isr = 0;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(g_hw.last_tlb_pte & kPteDirty, 0ULL);
    // Data write is blocked -> reflects kVecKeyPermission (0x5100)
    v0->guest.ifa = 0x9010ULL;
    v0->guest.isr = kIsrW;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kResume);
    CHECK_EQ(v0->guest.iip, 0x180000ULL + kVecKeyPermission);

    // 5p. In-kernel VirtIO ioeventfd doorbell helper (mmio_write_info)
    put_bundle(0x100020ULL, kB_st4_rel);
    v0->vpd->vpsr = kPsrBn | kPsrIc;
    v0->guest.host_ipsr = v0->vpd->vpsr;
    v0->guest.iip = 0x100020ULL;
    v0->guest.r[14] = 0x0002ULL;          // VirtIO queue notify index 2
    v0->guest.r[15] = 0xE0003000ULL;      // VirtIO doorbell GPA
    v0->guest.ifa = 0xE0003000ULL;
    v0->guest.isr = kIsrW;
    CHECK(hv.handle_exit(*v0, kVecAltDtlbMiss, run) == Hypervisor::StepResult::kExit);
    CHECK_EQ(run.exit.reason, abi::kVmExitMmio);
    uint64_t ioev_val = 0;
    uint8_t ioev_sz = 0;
    CHECK(hv.mmio_write_info(*v0, &ioev_val, &ioev_sz, false));
    CHECK_EQ(ioev_val, 0x0002ULL);
    CHECK_EQ(ioev_sz, 4u);
    CHECK(hv.mmio_write_info(*v0, nullptr, nullptr, true));
    CHECK_EQ((v0->vpd->vpsr >> kPsrRiShift) & 3ULL, 1ULL);
    CHECK(!hv.mmio_write_info(*v0, nullptr, nullptr, false));

    hv.destroy_vm(*vm);
    CHECK_EQ(g_hw.pal_save_cnt, 1u);
    mock_free_page(ram0);
    mock_free_page(ram1);
    mock_free_page(rom0);
}

} // namespace

int main() {
    test_vpd_and_bundle_decoder();
    test_guest_phys_map();
    test_vtlb();
    test_sapic_and_iosapic();
    test_hypervisor_full();
    printf("ia64_vti_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
