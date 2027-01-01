// SBP-2 (ANSI NCITS 325-1998) SCSI-over-FireWire storage driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/sbp2/sbp2.h"
#include "ohci/ohci.h"
#include "usr/usr.h"

namespace blk::sbp2 {
namespace {

Sbp2Hba g_sbp2_hba{};

inline uint64_t dma_pa_of(const Sbp2Hba* hba, const void* ptr) {
    return hba->dma_pa + static_cast<uint64_t>(
        reinterpret_cast<uintptr_t>(ptr) - reinterpret_cast<uintptr_t>(hba->dma));
}

void clear_status_queue(Sbp2Hba* hba) {
    hba->status_head  = 0u;
    hba->status_tail  = 0u;
    hba->status_count = 0u;
}

bool pop_matching_status(Sbp2Hba* hba, uint64_t orb_pa, StatusBlock* out_sb) {
    const uint64_t want = orb_pa & 0x0000FFFFFFFFFFFFULL;
    for (uint32_t i = 0u; i < hba->status_count; ++i) {
        const uint32_t idx = (hba->status_head + i) % kOrbRingSize;
        const StatusBlock& sb = hba->status_queue[idx];
        if ((sb.orb_offset & 0x0000FFFFFFFFFFFFULL) != want) continue;

        if (out_sb) *out_sb = sb;
        if (i == 0u) {
            hba->status_head = (hba->status_head + 1u) % kOrbRingSize;
        } else {
            for (uint32_t j = i; j + 1u < hba->status_count; ++j) {
                const uint32_t dst = (hba->status_head + j) % kOrbRingSize;
                const uint32_t src = (hba->status_head + j + 1u) % kOrbRingSize;
                hba->status_queue[dst] = hba->status_queue[src];
            }
            hba->status_tail = (hba->status_head + hba->status_count - 1u) % kOrbRingSize;
        }
        --hba->status_count;
        return true;
    }
    return false;
}

void sbp2_status_fifo_cb(void* ctx, uint16_t /*src_node_id*/, uint64_t /*dest_offset*/,
                         const uint8_t* data, uint32_t len) {
    auto* hba = static_cast<Sbp2Hba*>(ctx);
    StatusBlock sb{};
    if (!parse_status_block(data, len, &sb) || sb.src == 2u) return; // 2 = unsolicited, belongs to no ORB

    if (hba->status_count == kOrbRingSize) {
        hba->status_head = (hba->status_head + 1u) % kOrbRingSize;
        --hba->status_count;
    }
    hba->status_queue[hba->status_tail] = sb;
    hba->status_tail = (hba->status_tail + 1u) % kOrbRingSize;
    ++hba->status_count;
}

constexpr uint32_t kMgmtTimeoutMs = 5000;

bool wait_for_status(Sbp2Hba* hba, uint64_t orb_pa, uint32_t ms, StatusBlock* out_sb) {
    if (pop_matching_status(hba, orb_pa, out_sb)) return true;

    // Short active poll spin before sleeping so fast SSDs/bridges complete in microseconds.
    for (uint32_t spin = 0u; spin < 256u; ++spin) {
        if (hba->host->poll_ar_req) (void)hba->host->poll_ar_req(hba->host);
        if (pop_matching_status(hba, orb_pa, out_sb)) return true;
    }

    Deadline limit(*hba->ring, ms);
    do {
        usr::still_working(*hba->ring);
        if (hba->host->wait_event) hba->host->wait_event(hba->host, 2u);
        if (hba->host->poll_ar_req) (void)hba->host->poll_ar_req(hba->host);
        if (pop_matching_status(hba, orb_pa, out_sb)) return true;
    } while (!limit.passed());
    return false;
}

bool write_orb_pointer(Sbp2Hba* hba, const Sbp2Target* tgt, uint64_t csr_addr, uint64_t orb_pa) {
    const uint16_t local_id = hba->host->get_node_id(hba->host);
    const uint64_t ptr = abi::fw_make_addr(local_id, orb_pa);
    uint8_t raw[8]{};
    abi::wr_be64(raw, ptr);
    return firewire::write_block(hba->host, tgt->generation, tgt->node_id, tgt->speed,
                                 csr_addr, raw, sizeof(raw));
}

bool ring_doorbell(Sbp2Hba* hba, const Sbp2Target* tgt) {
    return firewire::write_quadlet(hba->host, tgt->generation, tgt->node_id, tgt->speed,
                                   tgt->cmd_agent_addr + abi::kSbp2RegDoorbell, 0u);
}

bool sbp2_agent_reset(Sbp2Hba* hba, Sbp2Target* tgt) {
    tgt->agent_active = false;
    return firewire::write_quadlet(hba->host, tgt->generation, tgt->node_id, tgt->speed,
                                   tgt->cmd_agent_addr + abi::kSbp2RegAgentReset, 0u);
}

// Ends the commands of a target that does not answer: until it confirms, it may still read or write their buffers.
void sbp2_abort(Sbp2Hba* hba, Sbp2Target* tgt) {
    usr::KlogLine(*hba->ring).s("sbp2: no answer from the disk, aborting its commands");
    static constexpr uint8_t kSteps[] = {abi::kSbp2FuncAbortTaskSet, abi::kSbp2FuncLogicalUnitRst, abi::kSbp2FuncTargetReset};
    for (const uint8_t func : kSteps) {
        if (!sbp2_mgmt_orb(hba, tgt, func)) continue;
        (void)sbp2_agent_reset(hba, tgt);
        return;
    }
    usr::KlogLine(*hba->ring).s("sbp2: the disk confirms nothing, it is off");
    tgt->active = false;
}

bool sbp2_ensure_online(Sbp2Hba* hba, Sbp2Target* tgt) {
    if (!hba || !hba->host || !tgt || !tgt->active) return false;
    const uint8_t cur_gen = hba->host->get_generation(hba->host);
    if (tgt->logged_in && tgt->generation == cur_gen) return true;

    // Bus generation changed: reset fetch-agent chaining state, attempt RECONNECT, else LOGIN.
    tgt->generation   = cur_gen;
    tgt->agent_active = false;
    if (tgt->logged_in) {
        if (sbp2_mgmt_orb(hba, tgt, abi::kSbp2FuncReconnect)) {
            (void)sbp2_agent_reset(hba, tgt);
            return true;
        }
        tgt->logged_in = false;
    }
    return sbp2_mgmt_orb(hba, tgt, abi::kSbp2FuncLogin);
}

uint32_t alloc_orb_slot(Sbp2Hba* hba, const Sbp2Target* tgt, uint8_t target_idx) {
    uint32_t slot = hba->next_orb_idx++ % kOrbRingSize;
    if (tgt->agent_active && slot == tgt->last_orb_idx) {
        slot = hba->next_orb_idx++ % kOrbRingSize;
    }
    hba->orb_owner[slot] = target_idx;
    return slot;
}

bool fill_cmd_orb(Sbp2Hba* hba, const Sbp2Target* tgt, uint16_t local_id, uint32_t slot,
                  const uint8_t* cdb, uint8_t cdb_len, scsi::ScsiDir dir,
                  const SgSeg* segs, size_t seg_count) {
    if (!cdb || cdb_len == 0u || cdb_len > 12u) return false;

    CmdOrb& orb = hba->dma->cmd_orbs[slot];
    orb = CmdOrb{};
    orb.next_orb = abi::cpu_to_be64(abi::kSbp2NullOrbPtr);

    uint32_t data_size_field = 0u;
    bool use_pt = false;
    uint64_t desc_addr = 0u;

    if (dir != scsi::ScsiDir::kNone && segs && seg_count > 0u) {
        // Check if all non-empty segments coalesce into a single contiguous range <= 65535 B.
        uint64_t contig_pa = 0u, contig_len = 0u;
        bool single_contig = true;
        for (size_t i = 0u; i < seg_count; ++i) {
            if (segs[i].byte_len == 0u) continue;
            if (contig_len == 0u) {
                contig_pa  = segs[i].phys_addr;
                contig_len = segs[i].byte_len;
            } else if (segs[i].phys_addr == contig_pa + contig_len) {
                contig_len += segs[i].byte_len;
            } else {
                single_contig = false;
                break;
            }
        }

        if (single_contig && contig_len > 0u && contig_len <= 65535u) {
            // Direct single-buffer DMA transfer (avoids target page-table fetch overhead).
            desc_addr = abi::fw_make_addr(local_id, contig_pa);
            data_size_field = static_cast<uint32_t>(contig_len);
            use_pt = false;
        } else {
            // Unrestricted SBP-2 page table (page_size = 0) with contiguous segment coalescing.
            PageTableEntry* pt = hba->dma->page_tables[slot];
            size_t pt_count = 0u;
            uint64_t run_pa = 0u, run_len = 0u;

            auto flush_run = [&]() -> bool {
                while (run_len > 0u) {
                    if (pt_count >= kMaxPageEntriesPerOrb) return false;
                    const uint32_t chunk = (run_len > kMaxSbp2SegBytes)
                                               ? kMaxSbp2SegBytes
                                               : static_cast<uint32_t>(run_len);
                    PageTableEntry& e = pt[pt_count++];
                    e.segment_length  = abi::cpu_to_be16(static_cast<uint16_t>(chunk));
                    e.segment_base_hi = abi::cpu_to_be16(static_cast<uint16_t>((run_pa >> 32) & 0xFFFFu));
                    e.segment_base_lo = abi::cpu_to_be32(static_cast<uint32_t>(run_pa & 0xFFFFFFFFu));
                    run_pa  += chunk;
                    run_len -= chunk;
                }
                return true;
            };

            for (size_t i = 0u; i < seg_count; ++i) {
                if (segs[i].byte_len == 0u) continue;
                if (run_len == 0u) {
                    run_pa  = segs[i].phys_addr;
                    run_len = segs[i].byte_len;
                } else if (segs[i].phys_addr == run_pa + run_len) {
                    run_len += segs[i].byte_len;
                } else {
                    if (!flush_run()) return false;
                    run_pa  = segs[i].phys_addr;
                    run_len = segs[i].byte_len;
                }
            }
            if (!flush_run() || pt_count == 0u) return false;

            desc_addr = abi::fw_make_addr(local_id, dma_pa_of(hba, pt));
            data_size_field = static_cast<uint32_t>(pt_count);
            use_pt = true;
        }
    }

    // SBP-2 §5.1.1: dir=1 => target writes to host (SCSI READ / kIn),
    //               dir=0 => target reads from host (SCSI WRITE / kOut).
    const uint32_t dir_bit = (dir == scsi::ScsiDir::kIn) ? 1u : 0u;
    const uint32_t ctrl = (1u << 31) |                                      // notify = 1
                          (0u << 29) |                                      // rq_fmt = 0
                          (dir_bit << 27) |                                 // dir
                          (static_cast<uint32_t>(tgt->speed & 0x7u) << 24) |
                          (static_cast<uint32_t>(tgt->max_payload & 0xFu) << 20) |
                          ((use_pt ? 1u : 0u) << 19) |                      // page_table_present
                          (0u << 16) |                                      // page_size = 0 (unrestricted)
                          (data_size_field & 0xFFFFu);

    orb.data_descriptor = abi::cpu_to_be64(desc_addr);
    orb.control         = abi::cpu_to_be32(ctrl);
    __builtin_memcpy(orb.cdb, cdb, cdb_len);
    return true;
}

bool sbp2_exec_cdb_sg(scsi::ScsiHba* scsi_hba, abi::IoRing& /*ring*/,
                      uint8_t target, uint8_t /*lun*/,
                      const uint8_t* cdb, uint8_t cdb_len, scsi::ScsiDir dir,
                      const SgSeg* segs, size_t seg_count, uint8_t* out_status) {
    auto* hba = reinterpret_cast<Sbp2Hba*>(scsi_hba);
    if (out_status) *out_status = 0xFFu;
    if (!hba) return false;

    Sbp2CmdReq req{};
    req.cdb       = cdb;
    req.cdb_len   = cdb_len;
    req.dir       = dir;
    req.segs      = segs;
    req.seg_count = seg_count;

    const bool ok = sbp2_submit_batch(hba, target, &req, 1u);
    if (out_status) *out_status = req.scsi_status;
    return ok && req.ok;
}

bool sbp2_exec_cdb(scsi::ScsiHba* scsi_hba, abi::IoRing& ring,
                   uint8_t target, uint8_t lun,
                   const uint8_t* cdb, uint8_t cdb_len, scsi::ScsiDir dir,
                   void* buf, uint32_t buf_len, uint8_t* out_status) {
    auto* hba = reinterpret_cast<Sbp2Hba*>(scsi_hba);
    if (!hba || !hba->dma || buf_len > sizeof(hba->dma->bounce_buf)) return false;

    if (dir == scsi::ScsiDir::kOut && buf && buf_len > 0u) {
        __builtin_memcpy(hba->dma->bounce_buf, buf, buf_len);
        firewire::fw_mb();
    }

    bool ok = false;
    if (dir == scsi::ScsiDir::kNone || !buf || buf_len == 0u) {
        ok = sbp2_exec_cdb_sg(scsi_hba, ring, target, lun, cdb, cdb_len,
                              scsi::ScsiDir::kNone, nullptr, 0u, out_status);
    } else {
        const SgSeg seg{dma_pa_of(hba, hba->dma->bounce_buf), buf_len};
        ok = sbp2_exec_cdb_sg(scsi_hba, ring, target, lun, cdb, cdb_len, dir, &seg, 1u, out_status);
    }
    if (!ok) return false;

    if (dir == scsi::ScsiDir::kIn && buf && buf_len > 0u) {
        firewire::fw_mb();
        __builtin_memcpy(buf, hba->dma->bounce_buf, buf_len);
    }
    return true;
}

} // namespace

// Compute SBP-2 Command Block ORB max_payload field: 2^(max_payload + 2) bytes.
// Caps: S100=7 (512 B), S200=8 (1024 B), S400=9 (2048 B), S800=10 (4096 B).
uint8_t compute_max_payload(uint8_t speed, uint8_t max_rec) {
    uint8_t spd_cap = static_cast<uint8_t>(speed + 7u);
    if (spd_cap > 10u) spd_cap = 10u;
    if (max_rec >= 2u) {
        const uint8_t rec_cap = static_cast<uint8_t>(max_rec - 1u);
        if (rec_cap < spd_cap) spd_cap = rec_cap;
    }
    return spd_cap;
}

bool parse_status_block(const uint8_t* raw, uint32_t len, StatusBlock* out) {
    if (!raw || !out || len < 8u) return false;
    *out = StatusBlock{};

    const uint32_t q0 = abi::rd_be32(raw);
    const uint32_t q1 = abi::rd_be32(raw + 4u);

    out->valid      = true;
    out->src        = static_cast<uint8_t>((q0 >> 30) & 0x3u);
    out->resp       = static_cast<uint8_t>((q0 >> 28) & 0x3u);
    out->dead       = ((q0 >> 27) & 1u) != 0u;
    out->len        = static_cast<uint8_t>((q0 >> 24) & 0x7u);
    out->sbp_status = static_cast<uint8_t>((q0 >> 16) & 0xFFu);
    out->orb_offset = (static_cast<uint64_t>(q0 & 0xFFFFu) << 32) | static_cast<uint64_t>(q1);

    if (out->len >= 2u && len >= 12u) {
        const uint32_t q2 = abi::rd_be32(raw + 8u);
        out->scsi_status = static_cast<uint8_t>((q2 >> 24) & 0x3Fu);
        out->sense_key   = static_cast<uint8_t>((q2 >> 16) & 0x0Fu);
        out->asc         = static_cast<uint8_t>((q2 >> 8) & 0xFFu);
        out->ascq        = static_cast<uint8_t>(q2 & 0xFFu);
    } else if (out->resp == abi::kSbp2RespRequestComplete && out->sbp_status == abi::kSbp2StatusOk) {
        out->scsi_status = scsi::kScsiStatusGood;
    } else {
        out->scsi_status = 0xFFu;
    }
    return true;
}

bool sbp2_submit_batch(Sbp2Hba* hba, uint8_t target, Sbp2CmdReq* reqs, size_t count) {
    if (!hba || !hba->host || !hba->dma || !reqs || count == 0u) return false;
    if (target >= hba->target_count) return false;

    for (size_t i = 0u; i < count; ++i) {
        reqs[i].scsi_status = 0xFFu;
        reqs[i].ok          = false;
    }

    Sbp2Target* tgt = &hba->targets[target];
    bool all_ok = true;
    constexpr size_t kMaxChunk = kOrbRingSize - 1u;

    for (size_t off = 0u; off < count; ) {
        if (!sbp2_ensure_online(hba, tgt)) return false;

        // If another target reused our previous ORB slot, re-prime via ORB_POINTER.
        if (tgt->agent_active && hba->orb_owner[tgt->last_orb_idx] != target) {
            tgt->agent_active = false;
        }

        const size_t rem = count - off;
        const size_t chunk = (rem > kMaxChunk) ? kMaxChunk : rem;
        const uint16_t local_id = hba->host->get_node_id(hba->host);

        uint32_t slots[kMaxChunk]{};
        uint64_t orb_pas[kMaxChunk]{};

        for (size_t i = 0u; i < chunk; ++i) {
            const Sbp2CmdReq& r = reqs[off + i];
            slots[i]   = alloc_orb_slot(hba, tgt, target);
            orb_pas[i] = dma_pa_of(hba, &hba->dma->cmd_orbs[slots[i]]);
            if (!fill_cmd_orb(hba, tgt, local_id, slots[i],
                              r.cdb, r.cdb_len, r.dir, r.segs, r.seg_count)) {
                return false;
            }
        }

        // Link ORBs within the batch via next_orb (SBP-2 §5.1.1: bit 63 = null=0, bits 47:0 = offset).
        for (size_t i = 0u; i + 1u < chunk; ++i) {
            hba->dma->cmd_orbs[slots[i]].next_orb =
                abi::cpu_to_be64(orb_pas[i + 1u] & 0x0000FFFFFFFFFFFFULL);
        }
        firewire::fw_mb();
        clear_status_queue(hba);

        bool kicked = false;
        if (tgt->agent_active) {
            // Fast path: chain new ORB head onto previous ORB's next_orb and ring DOORBELL.
            hba->dma->cmd_orbs[tgt->last_orb_idx].next_orb =
                abi::cpu_to_be64(orb_pas[0] & 0x0000FFFFFFFFFFFFULL);
            firewire::fw_mb();
            kicked = ring_doorbell(hba, tgt);
        } else {
            // Initial / post-reset path: prime Fetch Agent via 8-byte ORB_POINTER write.
            kicked = write_orb_pointer(hba, tgt, tgt->cmd_agent_addr + abi::kSbp2RegOrbPointer, orb_pas[0]);
        }

        if (!kicked) {
            tgt->agent_active = false;
            return false;
        }

        for (size_t i = 0u; i < chunk; ++i) {
            StatusBlock sb{};
            if (!wait_for_status(hba, orb_pas[i], kIoTimeoutMs, &sb)) {
                sbp2_abort(hba, tgt);
                return false;
            }

            if (sb.dead) {
                (void)sbp2_agent_reset(hba, tgt);
                if (sb.resp == abi::kSbp2RespRequestComplete) {
                    reqs[off + i].scsi_status = sb.scsi_status;
                }
                return false;
            }

            tgt->agent_active = true;
            tgt->last_orb_idx = slots[i];
            tgt->last_orb_pa  = orb_pas[i];

            if (sb.resp != abi::kSbp2RespRequestComplete) {
                reqs[off + i].scsi_status = 0xFFu;
                reqs[off + i].ok          = false;
                all_ok = false;
            } else {
                reqs[off + i].scsi_status = sb.scsi_status;
                reqs[off + i].ok = (sb.sbp_status == abi::kSbp2StatusOk &&
                                    sb.scsi_status == scsi::kScsiStatusGood);
                if (!reqs[off + i].ok) all_ok = false;
            }
        }
        off += chunk;
    }

    return all_ok;
}

bool sbp2_mgmt_orb(Sbp2Hba* hba, Sbp2Target* tgt, uint8_t func) {
    if (!hba || !hba->host || !hba->dma || !tgt) return false;

    const uint16_t local_id = hba->host->get_node_id(hba->host);
    const uint64_t login_resp_pa = dma_pa_of(hba, &hba->dma->login_resp);
    const uint64_t mgmt_orb_pa   = dma_pa_of(hba, &hba->dma->mgmt_orb);

    hba->dma->login_resp = LoginResp{};
    MgmtOrb& orb = hba->dma->mgmt_orb;
    orb = MgmtOrb{};

    uint32_t ctrl = (1u << 31) | (static_cast<uint32_t>(func & 0xFu) << 16);
    if (func == abi::kSbp2FuncLogin) {
        orb.login_response = abi::cpu_to_be64(abi::fw_make_addr(local_id, login_resp_pa));
        ctrl |= (1u << 28) | // exclusive = 1
                (3u << 20) | // reconnect = 3 (16s hold)
                static_cast<uint32_t>(tgt->lun);
        orb.lengths = abi::cpu_to_be32(static_cast<uint32_t>(sizeof(LoginResp)));
    } else {
        ctrl |= static_cast<uint32_t>(tgt->login_id);
    }
    orb.control     = abi::cpu_to_be32(ctrl);
    orb.status_fifo = abi::cpu_to_be64(abi::fw_make_addr(local_id, tgt->status_fifo_addr));
    firewire::fw_mb();

    clear_status_queue(hba);

    if (hba->host->allow_dma) hba->host->allow_dma(hba->host, tgt->node_id); // it fetches ORBs and moves the data
    if (!write_orb_pointer(hba, tgt, tgt->mgmt_agent_addr, mgmt_orb_pa)) {
        return false;
    }

    StatusBlock sb{};
    if (!wait_for_status(hba, mgmt_orb_pa, kMgmtTimeoutMs, &sb)) return false;
    if (sb.resp != abi::kSbp2RespRequestComplete || sb.sbp_status != abi::kSbp2StatusOk) {
        return false;
    }

    if (func == abi::kSbp2FuncLogin) {
        firewire::fw_mb();
        const uint16_t rlen = abi::be16_to_cpu(hba->dma->login_resp.length);
        if (rlen < 12u) return false;
        tgt->login_id       = abi::be16_to_cpu(hba->dma->login_resp.login_id);
        tgt->cmd_agent_addr = abi::be64_to_cpu(hba->dma->login_resp.cmd_block_agent) & 0x0000FFFFFFFFFFFFULL;
        tgt->reconnect_hold = abi::be16_to_cpu(hba->dma->login_resp.reconnect_hold);
        tgt->logged_in      = true;
        tgt->agent_active   = false;
        // Enable unsolicited status & reset fetch agent to clean state
        (void)firewire::write_quadlet(hba->host, tgt->generation, tgt->node_id, tgt->speed,
                                      tgt->cmd_agent_addr + abi::kSbp2RegUnsolStatusEn, 0u);
    } else if (func == abi::kSbp2FuncLogout) {
        tgt->logged_in    = false;
        tgt->agent_active = false;
    } else if (func == abi::kSbp2FuncReconnect || func == abi::kSbp2FuncAbortTaskSet ||
               func == abi::kSbp2FuncLogicalUnitRst || func == abi::kSbp2FuncTargetReset) {
        tgt->agent_active = false;
    }
    return true;
}

bool init_sbp2_hba(Sbp2Hba* hba, abi::IoRing& ring, firewire::FwHost* host, Sbp2DmaMem* dma, uint64_t dma_pa) {
    if (!hba || !host || !dma) return false;
    *hba = Sbp2Hba{};
    hba->host   = host;
    hba->ring   = &ring;
    hba->dma    = dma;
    hba->dma_pa = dma_pa;
    for (size_t i = 0u; i < kOrbRingSize; ++i) hba->orb_owner[i] = 0xFFu;

    if (host->set_status_fifo) {
        host->set_status_fifo(host, kStatusFifoBase, kStatusFifoSize, sbp2_status_fifo_cb, hba);
    }

    if (!firewire::scan_bus(host, &hba->bus)) return false;

    for (uint8_t di = 0u; di < hba->bus.dev_count && hba->target_count < kMaxSbp2Targets; ++di) {
        const firewire::FwDevice& dev = hba->bus.devs[di];
        if (!dev.active || !dev.rom.valid) continue;

        for (uint8_t ui = 0u; ui < dev.rom.unit_count && hba->target_count < kMaxSbp2Targets; ++ui) {
            const firewire::FwUnitInfo& unit = dev.rom.units[ui];
            if (!unit.present) continue;
            if (unit.specifier_id != abi::kSbp2SpecifierId || unit.version != abi::kSbp2Version) {
                continue;
            }
            if (unit.mgmt_agent_addr == 0u) continue;

            const uint8_t nluns = (unit.lun_count > 0u) ? unit.lun_count : 1u;
            for (uint8_t li = 0u; li < nluns && hba->target_count < kMaxSbp2Targets; ++li) {
                Sbp2Target& tgt = hba->targets[hba->target_count];
                tgt = Sbp2Target{};
                tgt.active           = true;
                tgt.node_id          = unit.node_id;
                tgt.phy_id           = unit.phy_id;
                tgt.speed            = unit.speed;
                tgt.max_payload      = compute_max_payload(unit.speed, unit.max_rec);
                tgt.lun              = (unit.lun_count > 0u) ? unit.luns[li] : 0u;
                tgt.generation       = hba->bus.topo.generation;
                tgt.mgmt_agent_addr  = unit.mgmt_agent_addr;
                tgt.status_fifo_addr = kStatusFifoBase + static_cast<uint64_t>(hba->target_count) * 64ULL;

                if (sbp2_mgmt_orb(hba, &tgt, abi::kSbp2FuncLogin)) {
                    ++hba->target_count;
                }
            }
        }
    }

    hba->base.name          = "fw-sbp2";
    hba->base.max_targets   = hba->target_count;
    hba->base.host_id       = 0xFFu; // No target index reserved for initiator
    hba->base.max_dma_bytes = kMaxSbp2DmaBytes;
    hba->base.exec_cdb      = sbp2_exec_cdb;
    hba->base.exec_cdb_sg   = sbp2_exec_cdb_sg;
    return hba->target_count > 0u;
}

BlkDev* probe_sbp2_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    usr::init_heap(&ring); // for the log
    firewire::FwHost* host = firewire::probe_ohci_pci(ring, pinfo);
    if (!host) return nullptr;

    DmaMem mem;
    if (!mem.alloc(ring, sizeof(Sbp2DmaMem), kDma32)) return nullptr;
    if (!init_sbp2_hba(&g_sbp2_hba, ring, host, reinterpret_cast<Sbp2DmaMem*>(mem.va), mem.pa)) {
        return nullptr;
    }
    return scsi::attach_scsi_disk(&g_sbp2_hba.base, ring);
}

} // namespace blk::sbp2
