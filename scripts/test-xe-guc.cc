// Host unit tests for Intel Xe SR-IOV VF MMIO mailbox (sriov.cc) and GuC CTB submission (guc.cc)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-xe/gt.h"
#include "drivers/intel-xe/regs.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace fb::xe {

namespace {

using namespace reg;

constexpr uint32_t kLmemBytes = 4u << 20;
uint8_t g_lmem[kLmemBytes];

struct MockGuc {
    uint32_t sw_flag[kVfSwFlags]{};
    bool dead_mmio = false;
    bool inject_busy_retry = false;
    int busy_polls_left = 0;
    bool fail_doorbells_klv = false;
    bool bad_ver_branch = false;
    bool ctb_enabled = false;
    bool hold_h2g_head = false;
    int release_h2g_after_sleeps = 0;
    bool reject_next_h2g = false;
    uint32_t vf_resets = 0;
    uint32_t ctb_disables = 0;
    uint32_t wc_flushes = 0;
    uint32_t h2g_messages_seen = 0;
    uint32_t h2g_wrapped_messages = 0;
    uint32_t sched_submits = 0;
    uint32_t regs_seen = 0;
    uint32_t deregs_seen = 0;

    uint64_t h2g_desc_gtt = 0, h2g_buf_gtt = 0, h2g_size = 0;
    uint64_t g2h_desc_gtt = 0, g2h_buf_gtt = 0, g2h_size = 0;
    uint64_t gtt_bias = 0x10000000ull;

    uint32_t g2h_tail = 0;

    volatile uint32_t* lmem_dw(uint64_t gtt) const {
        return reinterpret_cast<volatile uint32_t*>(g_lmem + (gtt - gtt_bias));
    }

    void push_g2h(const uint32_t* words, uint32_t count) {
        volatile uint32_t* desc = lmem_dw(g2h_desc_gtt);
        volatile uint32_t* ring = lmem_dw(g2h_buf_gtt);
        uint32_t pos = g2h_tail;
        for (uint32_t i = 0; i < count; ++i) {
            ring[pos] = abi::cpu_to_le32(words[i]);
            if (++pos == kCtbG2hDwords) pos = 0;
        }
        g2h_tail = pos;
        desc[1] = abi::cpu_to_le32(g2h_tail);
    }

    void push_g2h_event(uint32_t action, const uint32_t* payload, uint32_t n) {
        uint32_t msg[8]{};
        msg[0] = (1u + n); // format 0 (HXG), len = 1 + n
        msg[1] = (kHxgTypeEvent << kHxgTypeShift) | action;
        for (uint32_t i = 0; i < n; ++i) msg[2 + i] = payload[i];
        push_g2h(msg, 2 + n);
    }

    void push_g2h_failure(uint32_t err) {
        uint32_t msg[2] = {1u, (kHxgTypeFailure << kHxgTypeShift) | err};
        push_g2h(msg, 2);
    }

    void consume_h2g() {
        if (!ctb_enabled || hold_h2g_head) return;
        volatile uint32_t* desc = lmem_dw(h2g_desc_gtt);
        volatile uint32_t* ring = lmem_dw(h2g_buf_gtt);
        uint32_t head = abi::le32_to_cpu(desc[0]);
        const uint32_t tail = abi::le32_to_cpu(desc[1]);
        while (head != tail) {
            const uint32_t start = head;
            const uint32_t hdr = abi::le32_to_cpu(ring[head]);
            const uint32_t fmt = (hdr >> 12) & 0xf;
            const uint32_t hxg_len = hdr & 0xff;
            if (fmt != 0 || hxg_len < 2) {
                std::fprintf(stderr, "FAIL: invalid H2G CT header 0x%x at %u (zero-padding bug!)\n", hdr, head);
                std::exit(1);
            }
            const uint32_t total = hxg_len + 1;
            if (start + total > kCtbH2gDwords) ++h2g_wrapped_messages;
            uint32_t msg[16]{};
            for (uint32_t i = 0; i < total; ++i) {
                const uint32_t dw = abi::le32_to_cpu(ring[head]);
                if (i < 16) msg[i] = dw;
                if (++head == kCtbH2gDwords) head = 0;
            }
            ++h2g_messages_seen;
            const uint32_t action = msg[1] & 0xffff;
            if (reject_next_h2g) {
                reject_next_h2g = false;
                push_g2h_failure(0x42);
                continue;
            }
            if (action == kGucActionTlbInvalidation) {
                const uint32_t seq = msg[2];
                push_g2h_event(kGucActionTlbInvalidationDone, &seq, 1);
            } else if (action == kGucActionRegisterContext) {
                ++regs_seen;
            } else if (action == kGucActionSchedContextModeSet) {
                const uint32_t p[2] = {msg[2], msg[3]};
                push_g2h_event(kGucActionSchedContextModeDone, p, 2);
            } else if (action == kGucActionDeregisterContext) {
                ++deregs_seen;
                const uint32_t id = msg[2];
                push_g2h_event(kGucActionDeregisterContextDone, &id, 1);
            } else if (action == kGucActionSchedContext) {
                ++sched_submits;
            }
        }
        desc[0] = abi::cpu_to_le32(head);
    }

    void handle_mmio_interrupt() {
        if (ctb_enabled && (sw_flag[0] & kHxgOrigin)) {
            consume_h2g();
            return;
        }
        const uint32_t hdr = sw_flag[0];
        const uint32_t type = (hdr >> kHxgTypeShift) & 7;
        const uint32_t action = hdr & 0xffff;
        if (type != kHxgTypeRequest) {
            consume_h2g();
            return;
        }
        if (inject_busy_retry) {
            inject_busy_retry = false;
            busy_polls_left = 2;
            sw_flag[0] = kHxgOrigin | (kHxgTypeBusy << kHxgTypeShift);
            return;
        }
        uint32_t ok = kHxgOrigin | (kHxgTypeSuccess << kHxgTypeShift);
        if (action == kGucActionVfReset) {
            ++vf_resets;
            ctb_enabled = false;
            sw_flag[0] = ok;
        } else if (action == kGucActionVfMatchVersion) {
            sw_flag[0] = ok;
            sw_flag[1] = (bad_ver_branch ? 1u << 24 : 0u) | (1u << 16) | (2u << 8);
        } else if (action == kGucActionVfQuerySingleKlv) {
            const uint32_t key = sw_flag[1] & 0xffff;
            if (key == kKlvGmdId) {
                sw_flag[0] = ok | 1u;
                sw_flag[1] = 0x20010000u;
            } else if (key == kKlvVfLmemSize) {
                sw_flag[0] = ok | 2u;
                sw_flag[1] = 0x10000000u;
                sw_flag[2] = 0u;
            } else if (key == kKlvVfGgttStart) {
                sw_flag[0] = ok | 2u;
                sw_flag[1] = 0x10000000u;
                sw_flag[2] = 0u;
            } else if (key == kKlvVfGgttSize) {
                sw_flag[0] = ok | 2u;
                sw_flag[1] = 0x10000000u;
                sw_flag[2] = 0u;
            } else if (key == kKlvVfNumContexts) {
                sw_flag[0] = ok | 1u;
                sw_flag[1] = 8u;
            } else if (key == kKlvVfNumDoorbells) {
                if (fail_doorbells_klv) {
                    sw_flag[0] = kHxgOrigin | (kHxgTypeFailure << kHxgTypeShift) | 1u;
                } else {
                    sw_flag[0] = ok | 1u;
                    sw_flag[1] = 4u;
                }
            } else if (key == kKlvVfTileMask) {
                sw_flag[0] = ok | 1u;
                sw_flag[1] = 1u;
            } else {
                sw_flag[0] = kHxgOrigin | (kHxgTypeFailure << kHxgTypeShift) | 2u;
            }
        } else if (action == kGucActionSelfCfg) {
            const uint32_t key = sw_flag[1] >> 16;
            const uint64_t val = uint64_t{sw_flag[3]} << 32 | sw_flag[2];
            if (key == kKlvSelfCfgH2gCtbDesc) h2g_desc_gtt = val;
            else if (key == kKlvSelfCfgH2gCtbAddr) h2g_buf_gtt = val;
            else if (key == kKlvSelfCfgH2gCtbSize) h2g_size = val;
            else if (key == kKlvSelfCfgG2hCtbDesc) g2h_desc_gtt = val;
            else if (key == kKlvSelfCfgG2hCtbAddr) g2h_buf_gtt = val;
            else if (key == kKlvSelfCfgG2hCtbSize) g2h_size = val;
            sw_flag[0] = ok | 1u;
        } else if (action == kGucActionControlCtb) {
            ctb_enabled = (sw_flag[1] != 0);
            if (!ctb_enabled) ++ctb_disables;
            sw_flag[0] = ok;
        } else {
            sw_flag[0] = kHxgOrigin | (kHxgTypeFailure << kHxgTypeShift) | 3u;
        }
    }
};

MockGuc g_guc;
uint64_t g_alloc_cur = 0x10000;

} // namespace

uint32_t sim_rd(uint32_t reg) {
    if (g_guc.dead_mmio) return ~0u;
    if (reg >= kVfSwFlag && reg < kVfSwFlag + kVfSwFlags * 4) {
        const uint32_t idx = (reg - kVfSwFlag) / 4;
        if (idx == 0 && g_guc.busy_polls_left > 0) {
            if (--g_guc.busy_polls_left == 0) {
                g_guc.sw_flag[0] = kHxgOrigin | (kHxgTypeRetry << kHxgTypeShift);
            }
        }
        return g_guc.sw_flag[idx];
    }
    return 0;
}

void sim_wr(uint32_t reg, uint32_t v) {
    if (reg >= kVfSwFlag && reg < kVfSwFlag + kVfSwFlags * 4) {
        g_guc.sw_flag[(reg - kVfSwFlag) / 4] = v;
    } else if (reg == kVfGucInterrupt) {
        g_guc.handle_mmio_interrupt();
    } else if (reg == kVfCap) {
        ++g_guc.wc_flushes;
    }
}

void sim_wr64(uint32_t, uint64_t) {}
void sim_sleep(uint32_t) {
    if (g_guc.hold_h2g_head && g_guc.release_h2g_after_sleeps > 0) {
        if (--g_guc.release_h2g_after_sleeps == 0) {
            g_guc.hold_h2g_head = false;
            g_guc.consume_h2g();
        }
    }
}
void sim_log(const char*, size_t) {}
uint8_t* sim_dma_alloc(uint32_t, uint64_t*, uint32_t*) { return nullptr; }
void sim_dma_free(uint32_t) {}

void Device::log(const char*, uint64_t, const char*, uint64_t) const {}
bool Device::fail(const char* why) { status = why; return false; }

Mem lmem_alloc(Device&, uint64_t size, uint64_t, bool) {
    size = (size + kPage - 1) & ~(kPage - 1);
    if (g_alloc_cur + size > kLmemBytes) return Mem{};
    Mem m{};
    m.lmem = g_alloc_cur;
    m.size = size;
    g_alloc_cur += size;
    return m;
}

bool ggtt_map(Device&, Mem& m, uint64_t) {
    if (!m) return false;
    m.gtt = g_guc.gtt_bias + m.lmem;
    return true;
}

} // namespace fb::xe

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

int main() {
    using namespace fb::xe;
    using namespace fb::xe::reg;

    auto init_dev = [](Device& d) {
        std::memset(g_lmem, 0, sizeof(g_lmem));
        g_guc = MockGuc{};
        g_alloc_cur = 0x10000;
        d.vf = true;
        d.bmg = true;
        d.lmem_cpu = g_lmem;
        d.lmem_bar = kLmemBytes;
    };

    // 1. Dead ~0u MMIO must fail cleanly (not decode as ORIGIN=1, TYPE=SUCCESS)
    {
        Device d{};
        init_dev(d);
        g_guc.dead_mmio = true;
        CHECK(!vf_guc_init(d));
    }

    // 2. Non-zero GuC interface branch must fail
    {
        Device d{};
        init_dev(d);
        g_guc.bad_ver_branch = true;
        CHECK(!vf_guc_init(d));
    }

    // 3. BUSY -> RETRY transition & decoupled kKlvVfNumContexts (doorbells KLV fails)
    {
        Device d{};
        init_dev(d);
        g_guc.inject_busy_retry = true;
        g_guc.fail_doorbells_klv = true;
        CHECK(vf_guc_init(d));
        CHECK(d.guc_ids == 8u);
        CHECK(d.vf_lmem_size == 0x10000000ull);
        CHECK(d.vf_ggtt_start == 0x10000000ull);
        CHECK(d.vf_ggtt_size == 0x10000000ull);
    }

    // 4. Full CTB lifecycle: init, H2G modulo wrap (no zero-pad), H2G backpressure, G2H wrap,
    //    fault events, corrupt G2H header recovery, H2G failure fast-fail, context reuse, teardown.
    {
        Device d{};
        init_dev(d);
        CHECK(vf_guc_init(d));
        CHECK(guc_ctb_init(d));
        CHECK(d.guc_ready);
        CHECK(g_guc.h2g_size == kCtbH2gDwords * 4);
        CHECK(g_guc.g2h_size == kCtbG2hDwords * 4);

        Engine rcs{};
        rcs.name = "rcs0";
        rcs.kind = EngineKind::kRender;
        rcs.d = &d;
        rcs.lrc.gtt = 0x10200000ull;
        d.rcs = &rcs;

        CHECK(guc_context_init(d, rcs));
        CHECK(rcs.guc_id == 0u && rcs.guc_enabled && g_guc.regs_seen == 1u);

        // Wrap H2G ring across kCtbH2gDwords (4096) multiple times with 3-dword SCHED_CONTEXT msgs
        for (uint32_t i = 0; i < 5000; ++i) CHECK(guc_submit(d, rcs));
        CHECK(g_guc.sched_submits == 5000u);
        CHECK(g_guc.h2g_wrapped_messages >= 2u); // proved straddling ring end without zero-padding!

        // Backpressure test: freeze GuC H2G head until ring fills, then release after 2 sleeps
        g_guc.hold_h2g_head = true;
        g_guc.release_h2g_after_sleeps = 2;
        for (uint32_t i = 0; i < 1500; ++i) CHECK(guc_submit(d, rcs));
        CHECK(!g_guc.hold_h2g_head);
        g_guc.consume_h2g();

        // G2H WC flush check: polling empty G2H must not write WC flush; polling non-empty must flush
        guc_poll(d);
        const uint32_t flushes_before = g_guc.wc_flushes;
        guc_poll(d);
        CHECK(g_guc.wc_flushes == flushes_before);

        // Wrap G2H ring past kCtbG2hDwords (32768) using TLB invalidations (each pushes 3-dw G2H event)
        for (uint32_t i = 0; i < 12000; ++i) CHECK(guc_tlb_invalidate(d, kGucTlbInvalGuc));
        CHECK(g_guc.wc_flushes > flushes_before);

        // Fault event: NOTIFY_CONTEXT_RESET sets rcs.guc_reset_seen and blocks guc_submit
        const uint32_t id = rcs.guc_id;
        g_guc.push_g2h_event(kGucActionNotifyContextReset, &id, 1);
        guc_poll(d);
        CHECK(rcs.guc_reset_seen);
        CHECK(!guc_submit(d, rcs));

        // Recovery: stop (deregister) and re-init reusing the SAME guc_id
        CHECK(guc_context_stop(d, rcs));
        CHECK(!rcs.guc_enabled && !rcs.guc_reset_seen && g_guc.deregs_seen == 1u);
        CHECK(guc_context_init(d, rcs));
        CHECK(rcs.guc_id == 0u && rcs.guc_enabled && g_guc.regs_seen == 2u);

        // Fault event: NOTIFY_MEMORY_CAT_ERROR also marks guc_reset_seen
        g_guc.push_g2h_event(kGucActionNotifyMemoryCatError, &id, 1);
        guc_poll(d);
        CHECK(rcs.guc_reset_seen);

        // Corrupt G2H header (total > avail) must resync head=tail without infinite looping
        const uint32_t bogus[2] = {0xffu, 0u}; // claims 256 dwords when only 2 are available
        g_guc.push_g2h(bogus, 2);
        guc_poll(d);
        CHECK(d.guc_g2h_head == g_guc.g2h_tail);

        // H2G FAILURE fast-fail on TLB invalidation
        g_guc.reject_next_h2g = true;
        CHECK(!guc_tlb_invalidate(d, kGucTlbInvalFull));
        CHECK(d.guc_h2g_errors == 1u);

        // Clean context stop + CTB stop (CONTROL_CTB(0) + VF_RESET)
        CHECK(guc_context_stop(d, rcs));
        CHECK(guc_ctb_stop(d));
        CHECK(!d.guc_ready && g_guc.ctb_disables == 1u && g_guc.vf_resets == 2u);
    }

    std::printf("test-xe-guc: all checks passed\n");
    return 0;
}
