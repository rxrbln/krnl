// Intel Xe SR-IOV VF: VF2GUC MMIO HXG messaging, GMD_ID and PF-provisioned LMEM/GGTT config
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// A VF cannot read GMD_ID, GSMBASE or its GGTT range from registers: the PF provisions the VF's resources through
// the GuC and the VF queries them over the MMIO HXG mailbox (Linux xe_guc.c xe_guc_mmio_send_recv(),
// xe_gt_sriov_vf.c vf_handshake_with_guc()/guc_action_query_single_klv()).

#include "xe.h"
#include "regs.h"

namespace fb::xe {
namespace {

using namespace reg;

uint32_t hxg_request(uint32_t action) { return (kHxgTypeRequest << kHxgTypeShift) | action; }

} // namespace

// One synchronous VF -> GuC request answered in the VF scratch registers (xe_guc.c xe_guc_mmio_send_recv).
bool vf_guc_mmio_send(Device& d, const uint32_t* req, uint32_t len, uint32_t* resp) {
    using namespace reg;
    if (!len || len > kVfSwFlags) return false;
    uint32_t header = 0, sleep_ms = 1;
    for (uint32_t attempt = 0; attempt < 64; ++attempt) {
        for (uint32_t i = 0; i < len; ++i) d.wr(kVfSwFlag + i * 4, req[i]);
        for (uint32_t i = len; i < kVfSwFlags; ++i) d.wr(kVfSwFlag + i * 4, 0);
        (void)d.rd(kVfSwFlag + (kVfSwFlags - 1) * 4); // read back the last scratch: the request is posted
        d.wr(kVfGucInterrupt, 0);                      // GUC_HOST_INTERRUPT: notify the GuC
        if (!d.wait_for([&] { header = d.rd(kVfSwFlag); return (header & kHxgOrigin) != 0; }, 50000)) {
            if (!header && attempt < 2) { // scratch registers are cleared by FLR: try again (Linux waits 256 ms)
                d.delay_us(256 * 1000);
                continue;
            }
            return d.fail("vf: GuC MMIO reply timeout");
        }
        if (header == ~0u) return d.fail("vf: GuC MMIO dead register");
        uint32_t type = (header >> kHxgTypeShift) & 7;
        if (type == kHxgTypeBusy) { // GuC takes longer: wait until BUSY clears (to SUCCESS, FAILURE, RETRY, or FLR)
            if (!d.wait_for([&] {
                    header = d.rd(kVfSwFlag);
                    return header == ~0u || (header & kHxgOrigin) == 0 ||
                           ((header >> kHxgTypeShift) & 7) != kHxgTypeBusy;
                }, 2000000))
                return d.fail("vf: GuC MMIO busy timeout");
            if (header == ~0u) return d.fail("vf: GuC MMIO dead register");
            if ((header & kHxgOrigin) == 0) {
                if (!header && attempt < 2) {
                    d.delay_us(256 * 1000);
                    continue;
                }
                return d.fail("vf: GuC MMIO reply cleared");
            }
            type = (header >> kHxgTypeShift) & 7;
        }
        if (type == kHxgTypeRetry) { // dropped request: exponential backoff and send it again (xe_sleep_exponential_ms)
            d.delay_us(sleep_ms * 1000);
            sleep_ms = sleep_ms < 256 ? sleep_ms * 2 : 256;
            continue;
        }
        if (type == kHxgTypeFailure) {
            d.log("vf: GuC MMIO failure ", header & kHxgFailureError, " hint ", (header >> kHxgFailureHintShift) & 0xfff);
            return d.fail("vf: GuC MMIO request rejected");
        }
        if (type != kHxgTypeSuccess) return d.fail("vf: GuC MMIO unexpected reply");
        if (resp) {
            resp[0] = header;
            for (uint32_t i = 1; i < kVfSwFlags; ++i) resp[i] = d.rd(kVfSwFlag + i * 4);
        }
        return true;
    }
    return d.fail("vf: GuC MMIO request retries exhausted");
}

namespace {

// Single KLV query (guc_action_query_single_klv): len dwords, 1 or 2.
bool vf_guc_klv(Device& d, uint32_t key, uint32_t len, uint64_t& value) {
    const uint32_t req[kVfSwFlags] = {hxg_request(kGucActionVfQuerySingleKlv), key & 0xffff};
    uint32_t resp[kVfSwFlags]{};
    if (!vf_guc_mmio_send(d, req, 2, resp)) return false;
    if (((resp[0] >> 16) & 0xfff) || (resp[0] & 0xffff) != len) {
        d.log("vf: GuC KLV ", key, " unexpected reply ", resp[0]);
        return false;
    }
    value = len == 2 ? uint64_t{resp[2]} << 32 | resp[1] : resp[1];
    return true;
}

} // namespace

// Ask the PF's GuC which VF we are and what it provisioned (xe_pci.c read_gmdid, xe_gt_sriov_vf.c query_config).
bool vf_guc_init(Device& d) {
    // Clear stale GuC VF state (vf_reset_guc_state)
    const uint32_t reset = hxg_request(kGucActionVfReset);
    uint32_t resp[kVfSwFlags]{};
    if (!vf_guc_mmio_send(d, &reset, 1, resp) || (resp[0] & kHxgData0Mask)) return d.fail("vf: GuC VF reset failed");

    // Interface version 1.2 is the minimum with the GMD_ID KLV (vf_minimum_guc_version)
    const uint32_t want = 1u << 16 | 2u << 8; // branch 0, major 1, minor 2
    const uint32_t ver_req[kVfSwFlags] = {hxg_request(kGucActionVfMatchVersion), want};
    if (!vf_guc_mmio_send(d, ver_req, 2, resp) || (resp[0] & kHxgData0Mask)) return d.fail("vf: GuC version handshake failed");
    d.vf_guc_ver = resp[1];
    d.log("vf: GuC interface version ", d.vf_guc_ver);
    const uint32_t branch = (d.vf_guc_ver >> 24) & 0xff;
    const uint32_t major = (d.vf_guc_ver >> 16) & 0xff, minor = (d.vf_guc_ver >> 8) & 0xff;
    if (branch != 0 || major != 1 || minor < 2) return d.fail("vf: unsupported GuC interface version");

    uint64_t v = 0;
    if (vf_guc_klv(d, kKlvGmdId, 1, v)) d.log("probe: Battlemage GMD_ID ", v, " VF");
    else d.log("vf: GMD_ID KLV query failed");
    if (!vf_guc_klv(d, kKlvVfLmemSize, 2, d.vf_lmem_size)) return d.fail("vf: no LMEM size from GuC");
    if (!vf_guc_klv(d, kKlvVfGgttStart, 2, d.vf_ggtt_start) || !vf_guc_klv(d, kKlvVfGgttSize, 2, d.vf_ggtt_size))
        return d.fail("vf: no GGTT range from GuC");
    d.log("vf: LMEM bytes ", d.vf_lmem_size);
    d.log("vf: GGTT start ", d.vf_ggtt_start, " size ", d.vf_ggtt_size);
    uint64_t ctx = 0, dbs = 0, tiles = 0;
    if (vf_guc_klv(d, kKlvVfNumContexts, 1, ctx)) {
        d.guc_ids = static_cast<uint32_t>(ctx);
        d.log("vf: contexts ", ctx);
    }
    if (vf_guc_klv(d, kKlvVfNumDoorbells, 1, dbs)) d.log("vf: doorbells ", dbs);
    if (vf_guc_klv(d, kKlvVfTileMask, 1, tiles)) d.log("vf: tile mask ", tiles);
    return true;
}

} // namespace fb::xe
