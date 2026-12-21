// Intel Xe (DG1) RCS0 bring-up: MCR steering, GT/engine/context workarounds, L3, initial state, PIPE_CONTROL self-test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "regs.h"
#include "xe_tables.h"
#include "core/mem.h"

namespace fb::xe {

namespace {

namespace T = tables::i915;

constexpr uint32_t kRingBytes = 256 * 1024;
// GEN11_LR_CONTEXT_RENDER_SIZE (14 pages incl. the PPHWSP) plus the two WA BB pages (L/gt/intel_lrc.c lrc_alloc).
constexpr uint32_t kLrcPages = 14 + 2;
// PIPELINE_SELECT 3D with MaskBits 0x13 and MediaSamplerDOPClockGateEnable on Gfx12 (M/vulkan genX_cmd_buffer.c).
constexpr uint32_t kPipelineSelect3d = 3u << 29 | 1u << 27 | 1u << 24 | 4u << 16 | 0x13u << 8 | 1u << 4;
// L3ALLOC (M/genxml/gen120.xml): DG1 has no validated partitioning, L3 Full Way Allocation (M/common/intel_l3_config.c).
constexpr uint32_t kL3Alloc = 0xb134, kL3FullWayAllocationEnable = 1u << 9;

uint32_t ffs32(uint32_t v) { return v ? static_cast<uint32_t>(__builtin_ctz(v)) : 0; }

// A register write as i915's wa lists define it: masked registers write `set` directly, others read-modify-write.
struct Wa {
    uint32_t reg, clr, set;
    bool masked;
};

void wa_mmio(Device& d, const Wa& w) {
    if (w.masked) {
        d.wr(w.reg, w.set);
    } else {
        d.rmw(w.reg, w.clr, w.set);
    }
}

// MCR steering: reads go to the lowest enabled DSS of slice 0 (icl_wa_init_mcr, __set_mcr_steering);
// writes to MCR registers multicast on Gfx12.
bool mcr_init(Device& d) {
    const uint32_t s_en = d.rd(T::GEN11_GT_SLICE_ENABLE) & T::GEN11_GT_S_ENA_MASK;
    const uint32_t dss = d.rd(T::GEN12_GT_GEOMETRY_DSS_ENABLE);
    if (s_en != 1) d.log("rcs: unexpected slice enable mask ", s_en);
    if (!dss) return d.fail("rcs: no DSS enabled in GT_GEOMETRY_DSS_ENABLE");
    const uint32_t ss = ffs32(dss);
    const uint32_t slice_shift = ffs32(T::GEN11_MCR_SLICE_MASK), ss_shift = ffs32(T::GEN11_MCR_SUBSLICE_MASK);
    d.rmw(T::GEN8_MCR_SELECTOR, T::GEN11_MCR_SLICE_MASK | T::GEN11_MCR_SUBSLICE_MASK, 0u << slice_shift | ss << ss_shift);
    const uint32_t eu_en = ~d.rd(T::GEN11_EU_DISABLE) & T::GEN11_EU_DIS_MASK;
    d.log("rcs: DSS mask ", dss, " EU pair mask ", eu_en);
    return true;
}

// dg1_gt_workarounds_init() + gen12_gt_workarounds_init() (L/gt/intel_workarounds.c:1508-1544). Wa_14011060649 touches
// the VDBOX IECP clock gating only and needs the media power wells; it is not applied.
void gt_workarounds(Device& d) {
    const Wa kGtWa[] = {
        {T::GEN10_DFR_RATIO_EN_AND_CHICKEN, 0, T::DFR_DISABLE, false},             // Wa_14011059788
        {T::GEN7_MISCCPCTL, T::GEN12_DOP_CLOCK_GATE_RENDER_ENABLE, 0, false},      // Wa_14015795083
        {T::SUBSLICE_UNIT_LEVEL_CLKGATE2, 0, T::CPSSUNIT_CLKGATE_DIS, false},      // Wa_1409420604
        {T::UNSLICE_UNIT_LEVEL_CLKGATE2, 0, T::VSUNIT_CLKGATE_DIS_TGL, false},     // Wa_1408615072
    };
    for (const Wa& w : kGtWa) wa_mmio(d, w);
}

// rcs_engine_wa_init() for DG1 and general_render_compute_wa_init() (L/gt/intel_workarounds.c:2235-2330, 2779-2800).
void engine_workarounds(Device& d) {
    const Wa kRcsWa[] = {
        {T::GEN9_CS_DEBUG_MODE1, 0, reg::masked_en(T::FF_DOP_CLOCK_GATE_DISABLE), true},  // Wa_1606700617 et al.
        {T::GEN8_ROW_CHICKEN2, 0, reg::masked_en(T::GEN12_DISABLE_EARLY_READ), true},    // Wa_1606931601
        {T::GEN7_FF_THREAD_MODE, 0, T::GEN12_FF_TESSELATION_DOP_GATE_DISABLE, false},     // Wa_18011464164 et al.
        {T::GEN10_SAMPLER_MODE, 0, reg::masked_en(T::ENABLE_SMALLPL), true},             // Wa_1406941453
        {T::GEN10_SAMPLER_MODE, 0, reg::masked_en(T::GEN11_INDIRECT_STATE_BASE_ADDR_OVERRIDE), true},
    };
    for (const Wa& w : kRcsWa) wa_mmio(d, w);
}

// dg1_ctx_workarounds_init() + gen12_ctx_workarounds_init() (L/gt/intel_workarounds.c:715-791), emitted as one LRI
// like intel_engine_emit_ctx_wa(); non-masked entries take the current (steered) value.
uint32_t ctx_workarounds(Device& d, Wa* out) {
    uint32_t n = 0;
    // Wa_1409142259 et al. enable, Wa_1409044764 disable.
    out[n++] = {T::GEN11_COMMON_SLICE_CHICKEN3, 0,
                reg::masked_en(T::GEN12_DISABLE_CPS_AWARE_COLOR_PIPE) |
                    reg::masked_dis(T::DG1_FLOAT_POINT_BLEND_OPT_STRICT_MODE_EN),
                true};
    out[n++] = {T::GEN8_CS_CHICKEN1, 0,
                reg::masked_field(T::GEN9_PREEMPT_GPGPU_LEVEL_MASK, T::GEN9_PREEMPT_GPGPU_THREAD_GROUP_LEVEL), true};
    out[n++] = {T::GEN12_FF_MODE2, ~0u, T::FF_MODE2_TDS_TIMER_128 | T::FF_MODE2_GS_TIMER_224, false}; // Wa_16011163337
    out[n++] = {T::GEN8_WM_CHICKEN2, 0, d.rd(T::GEN8_WM_CHICKEN2) | T::WAIT_ON_DEPTH_STALL_DONE_DISABLE, false};
    out[n++] = {T::HIZ_CHICKEN, 0, reg::masked_en(T::DG1_HZ_READ_SUPPRESSION_OPTIMIZATION_DISABLE), true}; // Wa_22010493298
    return n;
}

void emit_barrier(Engine& e) {
    ring_emit(e, T::GFX_OP_PIPE_CONTROL);
    ring_emit(e, T::PIPE_CONTROL_CS_STALL | T::PIPE_CONTROL_RENDER_TARGET_CACHE_FLUSH | T::PIPE_CONTROL_DEPTH_CACHE_FLUSH |
                     T::PIPE_CONTROL_DC_FLUSH_ENABLE | T::PIPE_CONTROL_FLUSH_ENABLE);
    for (uint32_t i = 0; i < 4; ++i) ring_emit(e, 0);
}

// First request: context workarounds, L3 allocation and the 3D pipeline; the context image saves them.
bool first_request(Device& d) {
    Engine& e = *d.rcs;
    engine_workarounds(d);
    if (d.r3d) d.r3d->d16 = -1;
    Wa wa[8];
    const uint32_t n = ctx_workarounds(d, wa);
    if (!ring_begin(e, 2 * 6 + 2 + 2 * n + 1 + 4 + 2 + request_overhead(e))) return false;
    emit_request_start(e);
    emit_barrier(e);
    ring_emit(e, T::MI_LOAD_REGISTER_IMM + 2 * (n - 1));
    for (uint32_t i = 0; i < n; ++i) {
        ring_emit(e, wa[i].reg);
        ring_emit(e, wa[i].set);
    }
    ring_emit(e, kMiNoop);
    emit_barrier(e);
    ring_emit(e, kMiLri1);
    ring_emit(e, kL3Alloc);
    ring_emit(e, kL3FullWayAllocationEnable);
    ring_emit(e, kMiNoop);
    ring_emit(e, kPipelineSelect3d);
    ring_emit(e, kMiNoop);
    return request_end(e) && engine_idle(e);
}

// A PIPE_CONTROL post-sync immediate write into a GGTT scratch page must reach the CPU.
bool self_test(Device& d) {
    Engine& e = *d.rcs;
    Mem m = lmem_alloc(d, kPage, kPage, true);
    if (!m || !ggtt_map(d, m)) return d.fail("rcs: self-test page allocation failed");
    auto* p = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, m.lmem));
    for (uint32_t i = 0; i < 4; ++i) p[i] = 0;
    constexpr uint32_t kMagic = 0x3d5e1f00;
    bool ok = ring_begin(e, 6 + request_overhead(e));
    if (ok) {
        emit_request_start(e);
        ring_emit(e, T::GFX_OP_PIPE_CONTROL);
        ring_emit(e, T::PIPE_CONTROL_CS_STALL | T::PIPE_CONTROL_GLOBAL_GTT_IVB | T::PIPE_CONTROL_QW_WRITE);
        ring_emit(e, static_cast<uint32_t>(m.gtt) + 8);
        ring_emit(e, static_cast<uint32_t>(m.gtt >> 32));
        ring_emit(e, kMagic + e.seqno);
        ring_emit(e, ~(kMagic + e.seqno));
        ok = request_end(e) && engine_idle(e);
    }
    const uint32_t want = kMagic + e.seqno - 1, lo = abi::le32_to_cpu(p[2]), hi = abi::le32_to_cpu(p[3]);
    if (ok && (lo != want || hi != ~want)) {
        d.log("rcs: self-test post-sync write mismatch, got ", lo, " want ", want);
        engine_dump(e);
        ok = false;
    }
    lmem_free(d, m);
    return ok;
}

uint32_t read_reg(Device& d, uint32_t reg) {
    FwGuard fw(d, fw_domains_for(reg));
    return fw.ok() ? d.rd(reg) : 0;
}

} // namespace

// Frequency of the timestamps: the crystal clock divided by the CTC shift, or the display reference
uint32_t clock_hz(Device& d) {
    if (read_reg(d, reg::kCtcMode) & 1) {
        const uint32_t v = read_reg(d, reg::kTimestampOverride);
        return ((v & 0x3ff) + 1) * 1000000 + 1000000 / ((v >> 12 & 0xf) + 1);
    }
    constexpr uint32_t kCrystal[4] = {24000000, 19200000, 38400000, 25000000};
    const uint32_t c = read_reg(d, reg::kRpmConfig0), sel = c >> 3 & 7;
    return sel < 4 ? kCrystal[sel] >> (3 - (c >> 1 & 3)) : 0;
}

bool clock_read(Device& d, uint64_t& ticks) {
    FwGuard fw(d, fw_domains_for(reg::kRcsTimestamp));
    if (!fw.ok()) return false;
    uint32_t hi, lo;
    do hi = d.rd(reg::kRcsTimestamp + 4), lo = d.rd(reg::kRcsTimestamp);
    while (hi != d.rd(reg::kRcsTimestamp + 4));
    ticks = uint64_t{hi} << 32 | lo;
    return true;
}

bool rcs_init(Device& d) {
    if (!mcr_init(d)) return false;
    gt_workarounds(d);
    auto* e = gpu::make<Engine>();
    if (!e) return d.fail("rcs: out of memory");
    e->name = "rcs0", e->kind = EngineKind::kRender, e->base = T::RENDER_RING_BASE, e->tlb_inv = T::GEN12_GFX_TLB_INV_CR;
    e->offsets = d.bmg ? tables::kXe2RcsOffsets : tables::kGen12RcsOffsets;
    e->lrc_pages = d.bmg ? 4 : kLrcPages; // Xe2: PPHWSP + 3 state pages (xe_gt_lrc_size)
    e->ring_bytes = kRingBytes;
    e->setup = first_request;
    d.rcs = e;
    if (!engine_start(d, *e)) return false;
    if (!first_request(d)) {
        e->ok = false;
        return d.fail("rcs: first request did not complete");
    }
    if (!self_test(d)) {
        e->ok = false;
        return d.fail("rcs: PIPE_CONTROL self-test failed");
    }
    d.log("rcs: RCS0 up, self-test ok, seqno ", e->seqno);
    return true;
}

} // namespace fb::xe
