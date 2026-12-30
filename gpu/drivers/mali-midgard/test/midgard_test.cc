// Host ASan+UBSan unit tests for ARM Mali Midgard (JM v4/v5):
//   - GPU ID classification (T600/T628/T720 v4, T760/T820/T830/T860/T880 v5)
//   - Midgard LPAE (ARM_MALI_LPAE) 4-level MMU & AS0 setup
//   - JM v4/v5 hardware descriptors (cross-checked against genxml/v4.xml & v5.xml when provided)
//   - Midgard 128-bit VLIW ISA encoder & tag-chain validation
//   - VS / FS / CS shader compilation (gpu::shader::Module -> VLIW bundles)
//   - End-to-end 3D draw, clear, and compute dispatch against a mock Midgard JM register model
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fake-kernel.h"
#include "abi/platform.h"
#include "core/shader/ir.h"
#include "drivers/fb_drv.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace sim {

constexpr uint32_t kMmioBytes = 0x4000u;
uint32_t regs[kMmioBytes / 4]{};

struct SubmittedJob {
    uint32_t slot;
    uint64_t va;
    uint8_t  type;
    uint16_t index;
    uint16_t dep1;
    uint64_t next;
    uint64_t fbd_ptr;
};

std::vector<SubmittedJob> submitted;
bool last_expect_v5 = true;
uint32_t as_updates = 0;
uint32_t as_flushes = 0;

uint64_t rd64(uint64_t pa) {
    uint64_t v = 0;
    std::memcpy(&v, reinterpret_cast<const void*>(static_cast<uintptr_t>(pa)), sizeof(v));
    return v;
}

uint32_t rd32(uint64_t pa) {
    uint32_t v = 0;
    std::memcpy(&v, reinterpret_cast<const void*>(static_cast<uintptr_t>(pa)), sizeof(v));
    return v;
}

// Walk 4-level ARM_MALI_LPAE page table from AS0_TRANSTAB:
//   Levels 0..2: table entries (bits[1:0] == 3)
//   Level 3:     leaf entries  (bits[1:0] == 1, kPteBlock)
uint64_t walk_as0_lpae(uint64_t va, uint64_t* out_leaf_pte = nullptr) {
    const uint64_t transtab = (uint64_t(regs[0x2404 / 4]) << 32) | regs[0x2400 / 4];
    if ((transtab & 3ull) != 3ull) return 0; // ADRMODE_TABLE required
    uint64_t table = transtab & 0x0000FFFFFFFFF000ull;
    if (!table) return 0;
    for (int level = 0; level < 4; ++level) {
        const uint64_t e = rd64(table + ((va >> (39 - 9 * level)) & 0x1FFu) * 8u);
        if (level < 3) {
            if ((e & 3ull) != 3ull) return 0;
            table = e & 0x0000FFFFFFFFF000ull;
        } else {
            if ((e & 3ull) != 1ull) return 0; // ARM_MALI_LPAE leaf must be block (1)
            if (out_leaf_pte) *out_leaf_pte = e;
            return (e & 0x0000FFFFFFFFF000ull) | (va & 0xFFFull);
        }
    }
    return 0;
}

bool validate_job(uint32_t slot, uint64_t va) {
    uint32_t guard = 0;
    while (va && guard++ < 16u) {
        const uint64_t pa = walk_as0_lpae(va);
        if (!pa) return false;
        const uint32_t w4 = rd32(pa + 16u);
        const uint32_t w5 = rd32(pa + 20u);
        const uint64_t next = rd64(pa + 24u);
        if ((w4 & 1u) == 0u) return false; // Is 64b required
        const uint8_t jtype = static_cast<uint8_t>((w4 >> 1) & 0x7Fu);
        const uint16_t jidx = static_cast<uint16_t>(w4 >> 16);
        const uint16_t dep1 = static_cast<uint16_t>(w5 & 0xFFFFu);
        uint64_t fbd_ptr = 0;

        if (jtype == 2u) { // WRITE_VALUE
            const uint64_t dst_pa = walk_as0_lpae(rd64(pa + 32u));
            const uint32_t vtype = rd32(pa + 40u);
            if (!dst_pa) return false;
            if (vtype == 3u) {
                uint64_t z = 0;
                std::memcpy(reinterpret_cast<void*>(static_cast<uintptr_t>(dst_pa)), &z, sizeof(z));
            }
        } else if (jtype == 4u || jtype == 5u) { // COMPUTE or VERTEX
            // Draw descriptor starts at offset 64: State @ +56 (120), ThreadStorage @ +112 (176)
            const uint64_t state_va = rd64(pa + 64u + 56u);
            const uint64_t tsd_va = rd64(pa + 64u + 112u);
            const uint64_t state_pa = walk_as0_lpae(state_va);
            if (!state_pa || !walk_as0_lpae(tsd_va)) return false;
            const uint64_t shader_pc = rd64(state_pa);
            const uint64_t shader_va = shader_pc & ~0xFull;
            const uint64_t shader_pa = walk_as0_lpae(shader_va);
            if (!shader_pa) return false;
            // Verify shader first_tag matches low nibble of first byte
            const uint8_t first_byte = *reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(shader_pa));
            if ((first_byte & 0xFu) != (shader_pc & 0xFu)) return false;
        } else if (jtype == 7u) { // TILER
            const uint64_t pos_va   = rd64(pa + 64u + 16u);
            const uint64_t state_va = rd64(pa + 64u + 56u);
            const uint64_t vp_va    = rd64(pa + 64u + 96u);
            const uint64_t fbd_va   = rd64(pa + 64u + 112u);
            const uint64_t state_pa = walk_as0_lpae(state_va);
            if (!walk_as0_lpae(pos_va) || !state_pa || !walk_as0_lpae(vp_va) || !walk_as0_lpae(fbd_va)) return false;
            const uint64_t shader_pc = rd64(state_pa);
            const uint64_t shader_pa = walk_as0_lpae(shader_pc & ~0xFull);
            if (!shader_pa) return false;
            const uint8_t first_byte = *reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(shader_pa));
            if ((first_byte & 0xFu) != (shader_pc & 0xFu)) return false;
        } else if (jtype == 9u) { // FRAGMENT
            fbd_ptr = rd64(pa + 40u);
            const uint64_t fbd_va = fbd_ptr & ~0x3Full;
            const uint64_t fbd_pa = walk_as0_lpae(fbd_va);
            if (!fbd_pa) return false;
            const bool is_mfbd = (fbd_ptr & 1ull) != 0;
            if (is_mfbd != last_expect_v5) return false;
            if (is_mfbd) {
                const bool has_zs = (fbd_ptr & 2ull) != 0;
                const uint64_t rt0_pa = fbd_pa + 128u + (has_zs ? 64u : 0u);
                const uint32_t rt_w1 = rd32(rt0_pa + 4u);
                if (rt_w1 & 1u) { // Write Enable
                    const uint64_t wb_va = rd64(rt0_pa + 32u);
                    if (!walk_as0_lpae(wb_va)) return false;
                }
            } else {
                // v4 SFBD: Parameters start at +32, Color Writeback RT Buffer at p[12..15] (+80)
                const uint32_t p0 = rd32(fbd_pa + 32u);
                if (p0 & (1u << 31)) { // Color Write Enable
                    const uint64_t wb_va = rd64(fbd_pa + 32u + 48u);
                    if (!walk_as0_lpae(wb_va)) return false;
                }
            }
        }
        submitted.push_back({slot, va, jtype, jidx, dep1, next, fbd_ptr});
        va = next;
    }
    return true;
}

void reset_regs(uint32_t gpu_id, uint32_t shader_mask = 0xFu) {
    std::memset(regs, 0, sizeof(regs));
    submitted.clear();
    as_updates = 0;
    as_flushes = 0;
    regs[0x0000 / 4] = gpu_id;
    regs[0x0004 / 4] = (18u << 16) | (6u << 0); // 256 KiB L2, 64B line
    regs[0x000C / 4] = (8u << 8) | 9u;          // 512B bin, 8 levels
    regs[0x0014 / 4] = (40u << 8) | 48u;        // 40b PA, 48b VA
    regs[0x0018 / 4] = 0xFu;                    // AS0..AS3 present
    regs[0x001C / 4] = 0x7u;                    // JS0..JS2 present
    regs[0x00A0 / 4] = 256u;                    // THREAD_MAX_THREADS
    regs[0x00A4 / 4] = 256u;                    // THREAD_MAX_WORKGROUP_SIZE
    regs[0x0100 / 4] = shader_mask;             // SHADER_PRESENT_LO
    regs[0x0110 / 4] = 0x1u;                    // TILER_PRESENT_LO
    regs[0x0120 / 4] = 0x1u;                    // L2_PRESENT_LO
}

} // namespace sim

uint32_t mali_host_rd(const volatile uint32_t*, uint32_t off) {
    return (off < sim::kMmioBytes) ? sim::regs[off / 4] : 0u;
}

void mali_host_wr(volatile uint32_t*, uint32_t off, uint32_t v) {
    if (off >= sim::kMmioBytes) return;
    if (off == 0x0024u) { sim::regs[0x0020 / 4] &= ~v; return; }
    if (off == 0x1004u) { sim::regs[0x1000 / 4] &= ~v; return; }
    if (off == 0x2004u) { sim::regs[0x2000 / 4] &= ~v; return; }
    sim::regs[off / 4] = v;
    if (off == 0x0030u) {
        if (v == 1u || v == 2u) sim::regs[0x0020 / 4] |= (1u << 8);  // RESET_COMPLETED
        if (v == 7u || v == 8u) sim::regs[0x0020 / 4] |= (1u << 17); // CLEAN_CACHES_DONE
    } else if (off == 0x0180u) {
        sim::regs[0x0140 / 4] |= v;
        sim::regs[0x0020 / 4] |= (1u << 9);
    } else if (off == 0x0190u) {
        sim::regs[0x0150 / 4] |= v;
        sim::regs[0x0020 / 4] |= (1u << 9);
    } else if (off == 0x01A0u) {
        sim::regs[0x0160 / 4] |= v;
        sim::regs[0x0020 / 4] |= (1u << 9);
    } else if (off == 0x2418u) { // AS0_COMMAND
        if (v == 1u) ++sim::as_updates;
        if (v == 5u) ++sim::as_flushes;
        sim::regs[0x2428 / 4] = 0u; // AS_STATUS idle
    } else if (off >= 0x1800u && off < 0x1980u && ((off - 0x1800u) & 0x7Fu) == 0x60u && v == 1u) {
        const uint32_t slot = (off - 0x1800u) / 0x80u;
        const uint32_t js = 0x1800u + slot * 0x80u;
        const uint64_t job_va = (uint64_t(sim::regs[(js + 0x44u) / 4]) << 32) | sim::regs[(js + 0x40u) / 4];
        const bool ok = sim::validate_job(slot, job_va);
        sim::regs[0x1000 / 4] |= ok ? (1u << slot) : (1u << (slot + 16u));
    }
}

#include "drivers/mali-midgard/midgard_regs.h"
#include "drivers/mali-midgard/midgard_desc.h"
#include "drivers/mali-midgard/midgard_isa.h"
#include "drivers/mali-midgard/midgard_shader.cc"
#include "drivers/mali-midgard/pipe.cc"
#include "drivers/mali-midgard/driver.cc"

namespace mg = fb::midgard;
namespace desc = fb::midgard::desc;
namespace isa = fb::midgard::isa;
namespace sh = gpu::shader;

namespace {

// ---- XML Field Verification Helpers (genxml/v4.xml & genxml/v5.xml) ----

struct XmlField {
    uint32_t word, bit, size;
};

std::string xml_attr(const std::string& tag, const char* name) {
    const std::string key = std::string(name) + "=\"";
    const size_t a = tag.find(key);
    if (a == std::string::npos) return {};
    const size_t b = tag.find('"', a + key.size());
    return tag.substr(a + key.size(), b - a - key.size());
}

std::map<std::string, std::map<std::string, XmlField>> load_xml_structs(const std::string& path) {
    std::map<std::string, std::map<std::string, XmlField>> out;
    std::ifstream f(path);
    if (!f) return out;
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string x = ss.str();
    for (size_t p = x.find("<struct name=\""); p != std::string::npos; p = x.find("<struct name=\"", p + 1)) {
        const size_t end = x.find("</struct>", p);
        const std::string sname = xml_attr(x.substr(p, x.find('>', p) - p), "name");
        for (size_t q = x.find("<field ", p); q < end && q != std::string::npos; q = x.find("<field ", q + 1)) {
            const std::string tag = x.substr(q, x.find('>', q) - q);
            const std::string fname = xml_attr(tag, "name");
            const std::string st = xml_attr(tag, "start");
            const std::string sz = xml_attr(tag, "size");
            if (fname.empty() || st.empty() || sz.empty()) continue;
            uint32_t w = 0, b = 0;
            const size_t col = st.find(':');
            if (col != std::string::npos) {
                w = static_cast<uint32_t>(std::stoul(st.substr(0, col)));
                b = static_cast<uint32_t>(std::stoul(st.substr(col + 1)));
            } else {
                const uint32_t total = static_cast<uint32_t>(std::stoul(st));
                w = total / 32u;
                b = total % 32u;
            }
            out[sname][fname] = {w, b, static_cast<uint32_t>(std::stoul(sz))};
        }
    }
    return out;
}

uint64_t extract_bits(const uint32_t* words, uint32_t word, uint32_t bit, uint32_t size) {
    uint64_t raw = abi::le32_to_cpu(words[word]);
    if (bit + size > 32u) raw |= uint64_t(abi::le32_to_cpu(words[word + 1u])) << 32;
    const uint64_t shifted = raw >> bit;
    return (size >= 64u) ? shifted : (shifted & ((1ull << size) - 1ull));
}

// Validate Midgard VLIW bundle tag chain & quadword offsets
bool validate_vliw_stream(const gpu::Vec<uint8_t>& code, uint8_t expected_first_tag, uint32_t expected_bundles) {
    if (code.size() == 0 || (code.size() % 16u) != 0) return false;
    uint32_t off = 0;
    uint32_t count = 0;
    uint8_t expected_tag = expected_first_tag;
    while (off < code.size()) {
        const uint8_t b0 = code[off];
        const uint8_t tag = b0 & 0xFu;
        const uint8_t next = (b0 >> 4) & 0xFu;
        if (tag != expected_tag) return false;
        const uint32_t qws = isa::tag_quadwords(tag);
        if (!qws || off + qws * 16u > code.size()) return false;
        off += qws * 16u;
        ++count;
        if (off < code.size()) {
            if (next == isa::kTagBreak || next == isa::kTagInvalid) return false;
            expected_tag = next;
        } else {
            if (next != isa::kTagBreak) return false;
        }
    }
    return count == expected_bundles;
}

// ---- Test 1: Midgard GPU ID Classification ----

void test_gpu_classification() {
    mg::MidgardModelInfo m{};
    CHECK(mg::classify_midgard_gpu(0x06200001u, m) && m.arch == 4 && !m.has_mfbd && m.has_hierarchical_tiling);
    CHECK(mg::classify_midgard_gpu(0x69560000u, m) && m.arch == 4 && !m.has_mfbd);
    CHECK(mg::classify_midgard_gpu(0x07200010u, m) && m.arch == 4 && !m.has_mfbd && !m.has_hierarchical_tiling);
    CHECK(mg::classify_midgard_gpu(0x07500001u, m) && m.arch == 5 && m.has_mfbd && m.has_hierarchical_tiling);
    CHECK(mg::classify_midgard_gpu(0x08200000u, m) && m.arch == 5 && m.has_mfbd && !m.has_hierarchical_tiling);
    CHECK(mg::classify_midgard_gpu(0x08300000u, m) && m.arch == 5 && m.has_mfbd && !m.has_hierarchical_tiling);
    CHECK(mg::classify_midgard_gpu(0x08602000u, m) && m.arch == 5 && m.has_mfbd && m.color_tib_bytes == 8192u);
    CHECK(mg::classify_midgard_gpu(0x08800000u, m) && m.arch == 5 && m.has_mfbd);
    // Reject non-Midgard GPUs
    CHECK(!mg::classify_midgard_gpu(0x70930000u, m)); // Bifrost G31
    CHECK(!mg::classify_midgard_gpu(0xA8670000u, m)); // Valhall G610
    CHECK(!mg::classify_midgard_gpu(0u, m));
    CHECK(!mg::classify_midgard_gpu(0xFFFFFFFFu, m));
}

// ---- Test 2: Midgard LPAE MMU Setup & Page Walk ----

void test_lpae_mmu() {
    abi::IoRing ring{};
    fake::dma_bytes = 0;
    sim::reset_regs(0x08602000u, 0xFu);

    mg::MidgardDevice dev;
    dev.ring = &ring;
    dev.mmio.base = sim::regs;
    CHECK(dev.probe());
    CHECK(dev.soft_reset());
    CHECK(dev.power_on_cores());
    CHECK(dev.shader_cores == 4u && dev.l2_bytes == 256u * 1024u);
    CHECK(dev.init_mmu_as0());
    CHECK(sim::as_updates >= 1u && sim::as_flushes >= 1u);

    // Check Midgard LPAE register configuration
    const uint64_t transtab = (uint64_t(sim::regs[0x2404 / 4]) << 32) | sim::regs[0x2400 / 4];
    const uint64_t memattr  = (uint64_t(sim::regs[0x240C / 4]) << 32) | sim::regs[0x2408 / 4];
    const uint64_t transcfg = (uint64_t(sim::regs[0x2434 / 4]) << 32) | sim::regs[0x2430 / 4];
    CHECK((transtab & 0xFFFull) == (mg::kAsTranstabLpaeReadInner | mg::kAsTranstabLpaeModeTable));
    CHECK(memattr == (0x88ull | (0x8Dull << 8) | (0x88ull << 16)));
    CHECK(transcfg == 0ull); // Legacy Midgard LPAE

    // Allocate BO and verify level 3 leaf PTE is ARM_MALI_LPAE block (1) with HAP RW + SH_OS + AttrIdx 1
    mg::MidgardBo bo;
    CHECK(dev.alloc_bo(8192u, mg::kBoMapRw, bo));
    uint64_t leaf_pte = 0;
    CHECK(sim::walk_as0_lpae(bo.va, &leaf_pte) == bo.pa);
    CHECK((leaf_pte & 3ull) == mg::kPteBlock);
    CHECK((leaf_pte & mg::kPteHapRw) == mg::kPteHapRw);
    CHECK((leaf_pte & mg::kPteShOuter) == mg::kPteShOuter);
    CHECK(((leaf_pte >> 2) & 7ull) == 1ull);
    CHECK((leaf_pte & mg::kPteNoExec) == mg::kPteNoExec);

    // Executable BO must not set NoExec
    mg::MidgardBo xbo;
    CHECK(dev.alloc_bo(4096u, mg::kBoMapExec, xbo));
    uint64_t xpte = 0;
    CHECK(sim::walk_as0_lpae(xbo.va, &xpte) == xbo.pa);
    CHECK((xpte & mg::kPteNoExec) == 0ull);

    CHECK(dev.verify_jm());
    CHECK(sim::submitted.size() == 1u && sim::submitted[0].slot == 1u && sim::submitted[0].type == 2u);

    dev.free_bo(xbo);
    dev.free_bo(bo);
    dev.shutdown();
    CHECK(fake::dma_bytes == 0u);
}

// ---- Test 3: JM v4 & v5 Descriptors (with optional v4.xml / v5.xml field cross-check) ----

void test_descriptors(const std::string& v4_xml_path, const std::string& v5_xml_path) {
    auto v4 = v4_xml_path.empty() ? std::map<std::string, std::map<std::string, XmlField>>{} : load_xml_structs(v4_xml_path);
    auto v5 = v5_xml_path.empty() ? std::map<std::string, std::map<std::string, XmlField>>{} : load_xml_structs(v5_xml_path);

    auto check_xml = [](const std::map<std::string, std::map<std::string, XmlField>>& xml,
                        const char* sname, const char* fname, const uint32_t* words, uint64_t expected) {
        auto sit = xml.find(sname);
        if (sit == xml.end()) return;
        auto fit = sit->second.find(fname);
        if (fit == sit->second.end()) return;
        const XmlField& f = fit->second;
        CHECK(extract_bits(words, f.word, f.bit, f.size) == expected);
    };

    // Job Header + Write Value Job
    desc::WriteValueJob wvj{};
    desc::pack_write_value_job(wvj, 7u, 0x12345000ull, desc::WriteValueType::kZero, 0x99990000ull);
    CHECK(extract_bits(wvj.w, 4, 0, 1) == 1u);
    CHECK(extract_bits(wvj.w, 4, 1, 7) == uint32_t(desc::JobType::kWriteValue));
    CHECK(extract_bits(wvj.w, 4, 16, 16) == 7u);
    CHECK(extract_bits(wvj.w, 6, 0, 64) == 0x99990000ull);
    CHECK(extract_bits(wvj.w + 8, 0, 0, 64) == 0x12345000ull);
    CHECK(extract_bits(wvj.w + 8, 2, 0, 32) == 3u);
    check_xml(v5, "Job Header", "Is 64b", wvj.w, 1u);
    check_xml(v5, "Job Header", "Type", wvj.w, 2u);
    check_xml(v5, "Job Header", "Index", wvj.w, 7u);
    check_xml(v5, "Job Header", "Next", wvj.w, 0x99990000ull);
    check_xml(v5, "Write Value Job Payload", "Address", wvj.w + 8, 0x12345000ull);
    check_xml(v5, "Write Value Job Payload", "Type", wvj.w + 8, 3u);

    // Compute Job & Invocation
    desc::ComputeJob cj{};
    desc::ComputeJobCfg ccfg{};
    ccfg.hdr.index = 3u;
    ccfg.num_x = 16u; ccfg.num_y = 4u; ccfg.num_z = 2u;
    ccfg.size_x = 8u; ccfg.size_y = 4u; ccfg.size_z = 1u;
    ccfg.draw.state = 0x20001000ull;
    ccfg.draw.uniform_buffers = 0x20002000ull;
    ccfg.draw.thread_storage_or_fbd = 0x20003000ull;
    desc::pack_compute_job(cj, ccfg, false);
    CHECK(extract_bits(cj.w, 4, 1, 7) == uint32_t(desc::JobType::kCompute));
    // Verify invocation shifts: size_x=8 (3b), size_y=4 (2b), size_z=1 (0b), num_x=16 (4b), num_y=4 (2b), num_z=2 (1b)
    CHECK(extract_bits(cj.w + 8, 1, 0, 5) == 3u);  // Size Y shift = 3
    CHECK(extract_bits(cj.w + 8, 1, 5, 5) == 5u);  // Size Z shift = 5
    CHECK(extract_bits(cj.w + 8, 1, 10, 6) == 5u); // WG X shift = 5
    CHECK(extract_bits(cj.w + 8, 1, 16, 6) == 9u); // WG Y shift = 9
    CHECK(extract_bits(cj.w + 8, 1, 22, 6) == 11u);// WG Z shift = 11
    check_xml(v5, "Invocation", "Size Y shift", cj.w + 8, 3u);
    check_xml(v5, "Invocation", "Workgroups X shift", cj.w + 8, 5u);
    check_xml(v5, "Draw", "State", cj.w + 16, 0x20001000ull);
    check_xml(v5, "Draw", "Uniform buffers", cj.w + 16, 0x20002000ull);
    check_xml(v5, "Draw", "Thread Storage", cj.w + 16, 0x20003000ull);

    // Tiler Job
    desc::TilerJob tj{};
    desc::TilerJobCfg tcfg{};
    tcfg.hdr.index = 2u; tcfg.hdr.dep1 = 1u;
    tcfg.prim.draw_mode = desc::DrawMode::kTriangles;
    tcfg.prim.index_type = desc::IndexType::kUint16;
    tcfg.prim.index_count = 36u;
    tcfg.prim.indices = 0x30004000ull;
    tcfg.draw.position = 0x30005000ull;
    tcfg.draw.viewport = 0x30006000ull;
    desc::pack_tiler_job(tj, tcfg);
    check_xml(v5, "Job Header", "Dependency 1", tj.w, 1u);
    check_xml(v5, "Primitive", "Draw mode", tj.w + 10, uint32_t(desc::DrawMode::kTriangles));
    check_xml(v5, "Primitive", "Index type", tj.w + 10, uint32_t(desc::IndexType::kUint16));
    check_xml(v5, "Primitive", "Index count", tj.w + 10, 35u);
    check_xml(v5, "Primitive", "Indices", tj.w + 10, 0x30004000ull);
    check_xml(v5, "Draw", "Position", tj.w + 16, 0x30005000ull);
    check_xml(v5, "Draw", "Viewport", tj.w + 16, 0x30006000ull);

    // v4 SFBD
    desc::SfbdDescriptor sfbd{};
    desc::SfbdCfg sfc{};
    sfc.bound_max_x = 639u; sfc.bound_max_y = 479u;
    sfc.color_write_en = true; sfc.clean_pixel_write = true;
    sfc.color_base = 0x40000000ull; sfc.color_row_stride = 2560u;
    sfc.clear_color[0] = 0xFF112233u;
    sfc.tiler.polygon_list = 0x41000000ull;
    desc::pack_sfbd(sfbd, sfc);
    check_xml(v4, "Framebuffer Parameters", "Color Write Enable", sfbd.w + 8, 1u);
    check_xml(v4, "Framebuffer Parameters", "Clean Pixel Write Enable", sfbd.w + 8, 1u);
    check_xml(v4, "Framebuffer Parameters", "Bound Max X", sfbd.w + 8, 639u);
    check_xml(v4, "Framebuffer Parameters", "Bound Max Y", sfbd.w + 8, 479u);
    check_xml(v4, "Framebuffer Parameters", "Clear Color 0", sfbd.w + 8, 0xFF112233u);
    check_xml(v4, "Tiler Context", "Polygon List", sfbd.w + 48, 0x41000000ull);

    // v5 MFBD + ZS CRC Ext + RenderTarget + FBD ptr
    desc::MfbdDescriptor mfbd{};
    desc::MfbdCfg mfc{};
    mfc.width = 800u; mfc.height = 600u;
    mfc.bound_max_x = 799u; mfc.bound_max_y = 599u;
    mfc.rt_count = 2u; mfc.color_buf_alloc = 2048u;
    mfc.has_zs_crc_ext = true; mfc.z_write_en = true;
    mfc.tiler.polygon_list = 0x51000000ull;
    desc::pack_mfbd(mfbd, mfc);
    check_xml(v5, "Framebuffer Parameters", "Width", mfbd.w + 8, 799u);
    check_xml(v5, "Framebuffer Parameters", "Height", mfbd.w + 8, 599u);
    check_xml(v5, "Framebuffer Parameters", "Render Target Count", mfbd.w + 8, 1u);
    check_xml(v5, "Framebuffer Parameters", "Color Buffer Allocation", mfbd.w + 8, 2u);
    check_xml(v5, "Framebuffer Parameters", "Has ZS CRC Extension", mfbd.w + 8, 1u);
    check_xml(v5, "Tiler Context", "Polygon List", mfbd.w + 14, 0x51000000ull);

    desc::RenderTargetDesc rtd{};
    desc::RtCfg rtc{};
    rtc.internal_buf_offset = 1024u;
    rtc.internal_fmt = desc::ColorInternalFmt::kR8G8B8A8;
    rtc.write_enable = true;
    rtc.writeback_fmt = desc::ColorWriteFmt::kR8G8B8A8;
    rtc.block_fmt = desc::BlockFmt::kLinear;
    rtc.swizzle = desc::kSwzBgra;
    rtc.clean_pixel_write = true;
    rtc.base = 0x60000000ull;
    rtc.row_stride = 3200u;
    rtc.clear[0] = 0xFF445566u;
    desc::pack_render_target(rtd, rtc);
    check_xml(v5, "RGB Render Target", "Internal Buffer Offset", rtd.w, 1024u >> 4);
    check_xml(v5, "RGB Render Target", "Internal Format", rtd.w, 1u);
    check_xml(v5, "RGB Render Target", "Write Enable", rtd.w, 1u);
    check_xml(v5, "RGB Render Target", "Writeback Format", rtd.w, 19u);
    check_xml(v5, "RGB Render Target", "Writeback Block Format", rtd.w, 2u);
    check_xml(v5, "RGB Render Target", "Swizzle", rtd.w, desc::kSwzBgra);
    check_xml(v5, "RGB Render Target", "Clean Pixel Write Enable", rtd.w, 1u);

    const uint64_t fbd_p5 = desc::pack_fbd_ptr_v5(0x50000040ull, 2u, true);
    CHECK((fbd_p5 & 1ull) == 1ull && ((fbd_p5 >> 1) & 1ull) == 1ull && ((fbd_p5 >> 2) & 0xFull) == 1ull);
    CHECK((fbd_p5 & ~0x3Full) == 0x50000040ull);

    // RSD (v4 & v5), Blend (v5), Viewport, AttributeBuffer, Attribute, UniformBuffer, Texture, Sampler
    desc::RendererStateDesc rsd4{}, rsd5{};
    desc::RsdCfg rcfg{};
    rcfg.shader_pc = 0x70001000ull | isa::kTagAlu8;
    rcfg.sampler_count = 2u; rcfg.texture_count = 2u;
    rcfg.attribute_count = 3u; rcfg.varying_count = 4u;
    rcfg.ubo_count = 1u; rcfg.work_reg_count = 8u;
    rcfg.depth_func = desc::Func::kLess; rcfg.depth_write_mask = true;
    rcfg.v4_load_dst = true; rcfg.v4_write_en = true;
    desc::pack_rsd(rsd4, rcfg, false);
    desc::pack_rsd(rsd5, rcfg, true);
    check_xml(v4, "Shader", "Shader", rsd4.w, rcfg.shader_pc);
    check_xml(v4, "Renderer Properties", "Work register count", rsd4.w + 4, 8u);
    check_xml(v4, "Multisample, Misc", "Load destination", rsd4.w + 8, 1u);
    check_xml(v4, "Stencil Mask, Misc", "Write enable", rsd4.w + 9, 1u);
    check_xml(v5, "Multisample, Misc", "Depth function", rsd5.w + 8, uint32_t(desc::Func::kLess));
    check_xml(v5, "Multisample, Misc", "Depth write mask", rsd5.w + 8, 1u);

    desc::BlendDesc b5{};
    desc::BlendCfg bcfg{};
    bcfg.load_dst = true; bcfg.enable = true; bcfg.srgb = true;
    desc::pack_blend_v5(b5, bcfg);
    check_xml(v5, "Blend", "Load Destination", b5.w, 1u);
    check_xml(v5, "Blend", "Enable", b5.w, 1u);
    check_xml(v5, "Blend", "sRGB", b5.w, 1u);

    desc::ViewportDesc vpd{};
    desc::pack_viewport(vpd, 0.0f, 0.0f, 640.0f, 480.0f, 0.0f, 1.0f, 10u, 20u, 629u, 459u);
    check_xml(v5, "Viewport", "Scissor Minimum X", vpd.w, 10u);
    check_xml(v5, "Viewport", "Scissor Minimum Y", vpd.w, 20u);
    check_xml(v5, "Viewport", "Scissor Maximum X", vpd.w, 629u);
    check_xml(v5, "Viewport", "Scissor Maximum Y", vpd.w, 459u);

    desc::AttributeBufferDesc ab{};
    desc::pack_attribute_buffer(ab, 0x80000040ull, 32u, 4096u);
    check_xml(v5, "Attribute Buffer", "Type", ab.w, uint32_t(desc::AttrType::k1D));
    check_xml(v5, "Attribute Buffer", "Pointer", ab.w, 0x80000040ull >> 6);
    check_xml(v5, "Attribute Buffer", "Stride", ab.w, 32u);
    check_xml(v5, "Attribute Buffer", "Size", ab.w, 4096u);

    desc::AttributeDesc ad{};
    const uint32_t pfmt = desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F);
    desc::pack_attribute(ad, 2u, pfmt, 16);
    check_xml(v5, "Attribute", "Buffer index", ad.w, 2u);
    check_xml(v5, "Attribute", "Offset enable", ad.w, 1u);
    check_xml(v5, "Attribute", "Format", ad.w, pfmt);
    check_xml(v5, "Attribute", "Offset", ad.w, 16u);

    desc::UniformBufferDesc ubo{};
    desc::pack_uniform_buffer(ubo, 0x90000100ull, 16u);
    check_xml(v5, "Uniform Buffer", "Entries", ubo.w, 15u);
    check_xml(v5, "Uniform Buffer", "Pointer", ubo.w, 0x90000100ull >> 4);

    desc::TextureDesc td{};
    desc::TextureCfg txc{};
    txc.width = 256u; txc.height = 128u; txc.levels = 4u;
    txc.dim = desc::TexDim::k2D; txc.layout = desc::TexLayout::kLinear;
    desc::pack_texture(td.w, txc);
    check_xml(v5, "Texture", "Width", td.w, 255u);
    check_xml(v5, "Texture", "Height", td.w, 127u);
    check_xml(v5, "Texture", "Dimension", td.w, 2u);
    check_xml(v5, "Texture", "Texel ordering", td.w, 2u);
    check_xml(v5, "Texture", "Levels", td.w, 3u);

    desc::SamplerDesc sd{};
    desc::SamplerCfg scfg{};
    scfg.mag_nearest = true; scfg.min_nearest = false;
    scfg.wrap_s = desc::WrapMode::kRepeat; scfg.wrap_t = desc::WrapMode::kMirroredRepeat;
    desc::pack_sampler(sd, scfg);
    check_xml(v5, "Sampler", "Magnify Nearest", sd.w, 1u);
    check_xml(v5, "Sampler", "Minify Nearest", sd.w, 0u);
    check_xml(v5, "Sampler", "Wrap Mode S", sd.w, uint32_t(desc::WrapMode::kRepeat));
    check_xml(v5, "Sampler", "Wrap Mode T", sd.w, uint32_t(desc::WrapMode::kMirroredRepeat));
}

// ---- Test 4: Midgard 128-bit VLIW ISA Encoding ----

void test_midgard_isa() {
    // 1. Multi-unit VLIW ALU bundle (VMUL + VADD + embedded constant -> 32B + 16B = 48B -> TAG_ALU_12)
    isa::AluBundle b{};
    b.has_vmul = true;
    b.vmul.op = isa::AluOp::kFMul;
    b.vmul.src1_reg = 0u; b.vmul.src2_reg = 1u; b.vmul.dst_reg = isa::kRegUnused;
    b.has_vadd = true;
    b.vadd.op = isa::AluOp::kFAdd;
    b.vadd.src1_reg = isa::kRegUnused; b.vadd.src2_reg = isa::kRegConstant; b.vadd.dst_reg = 2u;
    b.has_const = true;
    b.consts[0] = 0x3F800000u;
    uint8_t buf[64]{};
    uint8_t tag = 0;
    const uint32_t sz = b.encode(buf, tag, isa::kTagLdSt4);
    // 4B ctrl + 2*2B regs + 2*6B bodies = 20B -> padded to 32B + 16B const = 48B (3 qws -> TAG_ALU_12 = 0xA)
    CHECK(sz == 48u && tag == isa::kTagAlu12);
    CHECK((buf[0] & 0xFu) == isa::kTagAlu12 && ((buf[0] >> 4) & 0xFu) == isa::kTagLdSt4);
    const uint32_t ctrl = uint32_t(buf[0]) | (uint32_t(buf[1]) << 8) | (uint32_t(buf[2]) << 16) | (uint32_t(buf[3]) << 24);
    CHECK((ctrl & isa::kAluEnabVmul) != 0u && (ctrl & isa::kAluEnabVadd) != 0u);
    CHECK((ctrl & isa::kAluEnabVlut) == 0u);
    uint32_t c0 = 0;
    std::memcpy(&c0, buf + 32u, 4u);
    CHECK(c0 == 0x3F800000u);

    // 2. Writeout ALU bundle (VMUL + compact writeout branch -> 16B -> TAG_ALU_4_WRITEOUT = 0xC)
    isa::AluBundle wb{};
    wb.is_writeout = true;
    wb.has_vmul = true;
    wb.vmul.op = isa::AluOp::kFMov; wb.vmul.src2_reg = 0u; wb.vmul.dst_reg = 0u;
    wb.has_br_compact = true;
    wb.br_compact = isa::pack_branch_cond_compact(isa::BranchOp::kWriteout, isa::kTagBreak, 0, isa::Cond::kAlways);
    const uint32_t wsz = wb.encode(buf, tag, isa::kTagBreak);
    CHECK(wsz == 16u && tag == isa::kTagAlu4Writeout);
    CHECK(buf[0] == ((isa::kTagBreak << 4) | isa::kTagAlu4Writeout));

    // 3. Load/Store pair bundle (16B -> TAG_LOAD_STORE_4)
    uint8_t ls[16]{};
    const isa::LdStWord w0 = isa::make_ld_attr(0u, 1u);
    const isa::LdStWord w1 = isa::make_ld_ubo128_imm(2u, 3u, 5u);
    isa::pack_ldst_bundle(ls, w0, w1, isa::kTagAlu4);
    CHECK((ls[0] & 0xFu) == isa::kTagLdSt4 && ((ls[0] >> 4) & 0xFu) == isa::kTagAlu4);
    CHECK(ls[1] == uint8_t(isa::LdStOp::kLdAttr32));

    // 4. Texture & Barrier bundles
    uint8_t tx[16]{};
    isa::TexWord tw{};
    tw.tag = isa::kTagTex4; tw.op = isa::TexOp::kNormal; tw.texture_handle = 2u; tw.sampler_handle = 2u;
    tw.encode(tx, isa::kTagAlu4);
    CHECK((tx[0] & 0xFu) == isa::kTagTex4 && ((tx[0] >> 4) & 0xFu) == isa::kTagAlu4);
    CHECK((tx[1] & 0xFu) == uint8_t(isa::TexOp::kNormal));

    uint8_t br[16]{};
    isa::pack_barrier_bundle(br, isa::kTagLdSt4);
    CHECK((br[0] & 0xFu) == isa::kTagTex4Barrier && ((br[0] >> 4) & 0xFu) == isa::kTagLdSt4);
    CHECK((br[1] & 0x3Fu) == uint8_t(isa::TexOp::kBarrier));
}

// ---- Test 5: VS / FS / CS Shader Compilation ----

void test_shader_compilation() {
    // 5a. Vertex shader: position = MVP * pos, out_color = in_color, out_uv = in_uv
    {
        sh::Module vs{};
        vs.stage = sh::Stage::kVertex;
        const uint32_t in_pos = vs.input(sh::Sem::kGeneric, 0);
        const uint32_t in_col = vs.input(sh::Sem::kGeneric, 1);
        const uint32_t out_pos = vs.output(sh::Sem::kPosition, 0);
        const uint32_t out_col = vs.output(sh::Sem::kColor, 0);
        vs.cbuf(0, 4);
        const uint32_t t0 = vs.temp();
        auto mk_src = [](sh::File f, uint32_t idx, uint16_t buf = 0) {
            sh::Src s{}; s.file = f; s.index = idx; s.buf = buf; return s;
        };
        auto mk_dst = [](sh::File f, uint32_t idx, uint8_t mask = sh::kMaskAll) {
            sh::Dst d{}; d.file = f; d.index = idx; d.mask = mask; return d;
        };
        for (uint32_t row = 0; row < 4u; ++row) {
            sh::Inst dp{};
            dp.op = sh::Op::kDp4;
            dp.dst = mk_dst(sh::File::kTemp, t0, static_cast<uint8_t>(1u << row));
            dp.src[0] = mk_src(sh::File::kInput, in_pos);
            dp.src[1] = mk_src(sh::File::kConst, row, 0);
            (void)vs.code.push(dp);
        }
        sh::Inst mv0{}; mv0.op = sh::Op::kMov; mv0.dst = mk_dst(sh::File::kOutput, out_pos); mv0.src[0] = mk_src(sh::File::kTemp, t0);
        sh::Inst mv1{}; mv1.op = sh::Op::kMov; mv1.dst = mk_dst(sh::File::kOutput, out_col); mv1.src[0] = mk_src(sh::File::kInput, in_col);
        (void)vs.code.push(mv0);
        (void)vs.code.push(mv1);

        mg::CompiledMidgardShader out{};
        CHECK(mg::compile_midgard_shader(vs, out));
        CHECK(out.attrib_count == 2u && out.varying_count == 2u && out.ubo_count == 1u);
        CHECK(out.bundle_count >= 6u && out.work_reg_count >= 3u);
        CHECK(validate_vliw_stream(out.code, out.first_tag, out.bundle_count));
    }

    // 5b. Fragment shader: texture sample + Mad + conditional Kill + If/Else + Loop/Break + Color & Depth writeout
    {
        sh::Module fs{};
        fs.stage = sh::Stage::kFragment;
        const uint32_t in_col = fs.input(sh::Sem::kColor, 0);
        const uint32_t in_uv  = fs.input(sh::Sem::kTexCoord, 0);
        const uint32_t out_c0 = fs.output(sh::Sem::kColor, 0);
        const uint32_t out_z  = fs.output(sh::Sem::kDepth, 0);
        fs.sampler(0, sh::TexTarget::k2D);
        const uint32_t im_half = fs.imm_f(0.5f, 0.5f, 0.5f, 1.0f);
        const uint32_t t_tex = fs.temp();
        const uint32_t t_cond = fs.temp();

        auto mk_src = [](sh::File f, uint32_t idx) { sh::Src s{}; s.file = f; s.index = idx; return s; };
        auto mk_dst = [](sh::File f, uint32_t idx, uint8_t mask = sh::kMaskAll) { sh::Dst d{}; d.file = f; d.index = idx; d.mask = mask; return d; };

        sh::Inst tx{}; tx.op = sh::Op::kTex; tx.unit = 0; tx.dst = mk_dst(sh::File::kTemp, t_tex); tx.src[0] = mk_src(sh::File::kInput, in_uv);
        sh::Inst slt{}; slt.op = sh::Op::kSlt; slt.dst = mk_dst(sh::File::kTemp, t_cond, 1u); slt.src[0] = mk_src(sh::File::kTemp, t_tex); slt.src[1] = mk_src(sh::File::kImm, im_half);
        sh::Inst kil{}; kil.op = sh::Op::kKill; kil.src[0] = mk_src(sh::File::kTemp, t_cond);
        sh::Inst ifi{}; ifi.op = sh::Op::kIf; ifi.src[0] = mk_src(sh::File::kTemp, t_cond);
        sh::Inst mad{}; mad.op = sh::Op::kMad; mad.dst = mk_dst(sh::File::kOutput, out_c0); mad.dst.sat = true;
        mad.src[0] = mk_src(sh::File::kTemp, t_tex); mad.src[1] = mk_src(sh::File::kInput, in_col); mad.src[2] = mk_src(sh::File::kImm, im_half);
        sh::Inst els{}; els.op = sh::Op::kElse;
        sh::Inst mv0{}; mv0.op = sh::Op::kMov; mv0.dst = mk_dst(sh::File::kOutput, out_c0); mv0.src[0] = mk_src(sh::File::kTemp, t_tex);
        sh::Inst eif{}; eif.op = sh::Op::kEndIf;
        sh::Inst lp{}; lp.op = sh::Op::kLoop;
        sh::Inst brk{}; brk.op = sh::Op::kBreak;
        sh::Inst elp{}; elp.op = sh::Op::kEndLoop;
        sh::Inst mvz{}; mvz.op = sh::Op::kMov; mvz.dst = mk_dst(sh::File::kOutput, out_z, 1u); mvz.src[0] = mk_src(sh::File::kImm, im_half);

        (void)fs.code.push(tx); (void)fs.code.push(slt); (void)fs.code.push(kil);
        (void)fs.code.push(ifi); (void)fs.code.push(mad); (void)fs.code.push(els);
        (void)fs.code.push(mv0); (void)fs.code.push(eif); (void)fs.code.push(lp);
        (void)fs.code.push(brk); (void)fs.code.push(elp); (void)fs.code.push(mvz);

        mg::CompiledMidgardShader out{};
        CHECK(mg::compile_midgard_shader(fs, out));
        CHECK(out.uses_tex && out.uses_discard && out.writes_depth && !out.early_depth);
        CHECK(out.texture_count == 1u && out.sampler_count == 1u && out.varying_count == 2u);
        CHECK(validate_vliw_stream(out.code, out.first_tag, out.bundle_count));
    }

    // 5c. Compute shader: global_id * 16 -> LdG(sbuf 0) + StS + Barrier + LdS + IAdd + StG(sbuf 1)
    {
        sh::Module cs{};
        cs.stage = sh::Stage::kCompute;
        cs.local_size[0] = 8u; cs.local_size[1] = 4u; cs.local_size[2] = 1u;
        cs.shared_bytes = 512u;
        const uint32_t in_gid = cs.input(sh::Sem::kGlobalId, 0);
        const uint32_t in_lid = cs.input(sh::Sem::kLocalId, 0);
        (void)cs.sbufs.push(sh::StorageBuf{0u, false});
        (void)cs.sbufs.push(sh::StorageBuf{1u, true});
        const uint32_t im4 = cs.imm_u(4u, 0u, 0u, 0u);
        const uint32_t t_off = cs.temp();
        const uint32_t t_val = cs.temp();
        const uint32_t t_sh  = cs.temp();

        auto mk_src = [](sh::File f, uint32_t idx) { sh::Src s{}; s.file = f; s.index = idx; return s; };
        auto mk_dst = [](sh::File f, uint32_t idx, uint8_t mask = sh::kMaskAll) { sh::Dst d{}; d.file = f; d.index = idx; d.mask = mask; return d; };

        sh::Inst shl{}; shl.op = sh::Op::kShl; shl.dst = mk_dst(sh::File::kTemp, t_off, 1u); shl.src[0] = mk_src(sh::File::kInput, in_gid); shl.src[1] = mk_src(sh::File::kImm, im4);
        sh::Inst ldg{}; ldg.op = sh::Op::kLdG; ldg.unit = 0; ldg.dst = mk_dst(sh::File::kTemp, t_val); ldg.src[0] = mk_src(sh::File::kTemp, t_off);
        sh::Inst sts{}; sts.op = sh::Op::kStS; sts.dst.mask = 0xFu; sts.src[0] = mk_src(sh::File::kInput, in_lid); sts.src[1] = mk_src(sh::File::kTemp, t_val);
        sh::Inst bar{}; bar.op = sh::Op::kBarrier;
        sh::Inst lds{}; lds.op = sh::Op::kLdS; lds.dst = mk_dst(sh::File::kTemp, t_sh); lds.src[0] = mk_src(sh::File::kInput, in_lid);
        sh::Inst add{}; add.op = sh::Op::kIAdd; add.dst = mk_dst(sh::File::kTemp, t_val); add.src[0] = mk_src(sh::File::kTemp, t_val); add.src[1] = mk_src(sh::File::kTemp, t_sh);
        sh::Inst stg{}; stg.op = sh::Op::kStG; stg.unit = 1; stg.dst.mask = 0xFu; stg.src[0] = mk_src(sh::File::kTemp, t_off); stg.src[1] = mk_src(sh::File::kTemp, t_val);

        (void)cs.code.push(shl); (void)cs.code.push(ldg); (void)cs.code.push(sts);
        (void)cs.code.push(bar); (void)cs.code.push(lds); (void)cs.code.push(add);
        (void)cs.code.push(stg);

        mg::CompiledMidgardShader out{};
        CHECK(mg::compile_midgard_shader(cs, out));
        CHECK(out.uses_sys_ubo && out.uses_barrier && out.has_side_effects);
        CHECK(out.ubo_count == mg::kSysUboSlot + 1u);
        CHECK(out.local_size[0] == 8u && out.local_size[1] == 4u && out.shared_bytes == 512u);
        CHECK(validate_vliw_stream(out.code, out.first_tag, out.bundle_count));
    }
}

// ---- Test 6: End-to-End 3D Draw, Clear, and Compute Dispatch (both v5 T860 and v4 T628) ----

void test_pipe_e2e(uint32_t gpu_id, bool expect_v5) {
    abi::IoRing ring{};
    fake::dma_bytes = 0;
    sim::reset_regs(gpu_id, 0xFu);
    sim::last_expect_v5 = expect_v5;

    // Allocate mock VRAM framebuffer
    std::vector<uint8_t> fb_mem(512u * 1024u, 0u);
    fb::FbDev disp{};
    disp.name = "mock-fb";
    disp.width = 256u;
    disp.height = 256u;
    disp.pitch = 256u * 4u;
    disp.bpp = 32u;
    disp.pixels = reinterpret_cast<volatile uint32_t*>(fb_mem.data());
    disp.fb_bytes = 256u * 256u * 4u;
    disp.vram_bytes = fb_mem.size();
    // Use a 4K-aligned DMA address for VRAM
    uint64_t fb_pa = 0, fb_va = 0;
    abi::Sqe alloc_fb = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, 512u * 1024u, 0, 99);
    alloc_fb.aux[0] = reinterpret_cast<uintptr_t>(&fb_pa);
    alloc_fb.aux[1] = reinterpret_cast<uintptr_t>(&fb_va);
    CHECK(usr::ring_call(ring, alloc_fb) == 0 && fb_pa != 0);
    disp.fb_dma = fb_pa;
    disp.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(fb_va));
    disp.sys_limit = 16u << 20;

    mg::MidgardDevice dev;
    dev.ring = &ring;
    dev.mmio.base = sim::regs;
    CHECK(dev.probe() && dev.model.has_mfbd == expect_v5);
    CHECK(dev.soft_reset());
    CHECK(dev.power_on_cores());
    CHECK(dev.init_mmu_as0());
    CHECK(dev.verify_jm());
    dev.ready = true;

    mg::MidgardPipe pipe;
    CHECK(pipe.init(dev, disp));
    pipe.attach(disp);

    // Check capabilities & 2D-via-3D pitch
    CHECK(disp.hw_3d_accel && disp.pipe_2d_pitch == 64u && disp.pipe_tex_linear);
    abi::PipeCaps caps{};
    disp.pipe_caps(&disp, caps);
    CHECK((caps.features & abi::kPipeFeatHw) != 0u);
    CHECK((caps.features & abi::kPipeFeatCompute) != 0u);
    CHECK(caps.max_targets == (expect_v5 ? 8u : 1u));
    CHECK((disp.pipe_fmt_caps(&disp, abi::PipeFmt::kB8G8R8A8Unorm) & (abi::kFmtCapRender | abi::kFmtCapBlend)) != 0u);
    CHECK((disp.pipe_fmt_caps(&disp, abi::PipeFmt::kZ24UnormS8Uint) & abi::kFmtCapRender) != 0u);

    // Build trivial VS, FS, CS modules
    sh::Module vs_mod{};
    vs_mod.stage = sh::Stage::kVertex;
    const uint32_t vin = vs_mod.input(sh::Sem::kGeneric, 0);
    const uint32_t vout = vs_mod.output(sh::Sem::kPosition, 0);
    { sh::Inst mv{}; mv.op = sh::Op::kMov; mv.dst.file = sh::File::kOutput; mv.dst.index = vout; mv.src[0].file = sh::File::kInput; mv.src[0].index = vin; (void)vs_mod.code.push(mv); }

    sh::Module fs_mod{};
    fs_mod.stage = sh::Stage::kFragment;
    const uint32_t fc = fs_mod.output(sh::Sem::kColor, 0);
    const uint32_t fim = fs_mod.imm_f(1.0f, 0.25f, 0.0f, 1.0f);
    { sh::Inst mv{}; mv.op = sh::Op::kMov; mv.dst.file = sh::File::kOutput; mv.dst.index = fc; mv.src[0].file = sh::File::kImm; mv.src[0].index = fim; (void)fs_mod.code.push(mv); }

    sh::Module cs_mod{};
    cs_mod.stage = sh::Stage::kCompute;
    cs_mod.local_size[0] = 4u; cs_mod.local_size[1] = 1u; cs_mod.local_size[2] = 1u;
    cs_mod.shared_bytes = 256u;
    const uint32_t cid = cs_mod.input(sh::Sem::kGlobalId, 0);
    (void)cs_mod.sbufs.push(sh::StorageBuf{0u, true});
    const uint32_t ct = cs_mod.temp();
    {
        sh::Inst mv{}; mv.op = sh::Op::kMov; mv.dst.file = sh::File::kTemp; mv.dst.index = ct; mv.src[0].file = sh::File::kInput; mv.src[0].index = cid;
        sh::Inst st{}; st.op = sh::Op::kStG; st.unit = 0; st.dst.mask = 0xFu; st.src[0].file = sh::File::kTemp; st.src[0].index = ct; st.src[1].file = sh::File::kTemp; st.src[1].index = ct;
        (void)cs_mod.code.push(mv); (void)cs_mod.code.push(st);
    }

    gpu::pipe::Shader* vs = disp.pipe_shader_create(&disp, vs_mod);
    gpu::pipe::Shader* fs = disp.pipe_shader_create(&disp, fs_mod);
    gpu::pipe::Shader* cs = disp.pipe_shader_create(&disp, cs_mod);
    CHECK(vs && fs && cs && pipe.shaders_live == 3u);

    // System BO allocation via hw_sys_take (for VB & SSBO)
    uint64_t vb_off = 0, ssbo_off = 0;
    uint8_t* vb_cpu = nullptr;
    uint8_t* ssbo_cpu = nullptr;
    CHECK(disp.hw_sys_take(&disp, 4096u, vb_off, vb_cpu) && vb_cpu != nullptr);
    CHECK(disp.hw_sys_take(&disp, 4096u, ssbo_off, ssbo_cpu) && ssbo_cpu != nullptr);
    CHECK(disp.hw_sys_cpu(&disp, vb_off, 64u) == vb_cpu);

    // Configure state: 256x256 BGRA8 color target + Z24S8 depth target
    gpu::pipe::State st{};
    st.ncolor = 1u;
    st.color[0].mem = {0u, 256u * 256u * 4u};
    st.color[0].width = 256u; st.color[0].height = 256u; st.color[0].pitch = 256u * 4u;
    st.color[0].fmt = abi::PipeFmt::kB8G8R8A8Unorm;
    st.zs.mem = {256u * 256u * 4u, 256u * 256u * 4u};
    st.zs.width = 256u; st.zs.height = 256u; st.zs.pitch = 256u * 4u;
    st.zs.fmt = abi::PipeFmt::kZ24UnormS8Uint;
    st.vp = {0.0f, 0.0f, 256.0f, 256.0f, 0.0f, 1.0f};
    st.vs = vs; st.fs = fs; st.cs = cs;
    st.vb[0].mem = {vb_off, 4096u}; st.vb[0].stride = 16u;
    st.nattrib = 1u; st.attrib[0] = {0u, 0u, abi::PipeFmt::kR32G32B32A32Float, 0u};
    st.sbuf[0] = {ssbo_off, 4096u};

    // 1. Hardware clear (JS0 FragmentJob)
    sim::submitted.clear();
    gpu::pipe::Clear cl{};
    cl.mask = abi::kPipeClearColor | abi::kPipeClearDepth;
    cl.color[0] = 0.2f; cl.color[1] = 0.4f; cl.color[2] = 0.8f; cl.color[3] = 1.0f;
    cl.depth = 1.0f;
    CHECK(disp.pipe_clear(&disp, st, cl));
    CHECK(sim::submitted.size() == 1u && sim::submitted[0].slot == 0u && sim::submitted[0].type == 9u);
    CHECK(((sim::submitted[0].fbd_ptr & 1ull) != 0) == expect_v5);

    // 2. Hardware 3D draw (JS1 VertexJob -> TilerJob chain, then JS0 FragmentJob)
    sim::submitted.clear();
    gpu::pipe::Draw dr{};
    dr.prim = abi::PipePrim::kTriangles;
    dr.count = 3u; dr.instances = 1u;
    CHECK(disp.pipe_draw_supported(&disp, st, dr));
    CHECK(disp.pipe_draw(&disp, st, dr));
    CHECK(sim::submitted.size() == 3u);
    CHECK(sim::submitted[0].slot == 1u && sim::submitted[0].type == 5u && sim::submitted[0].next != 0); // Vertex
    CHECK(sim::submitted[1].slot == 1u && sim::submitted[1].type == 7u && sim::submitted[1].dep1 == 1u); // Tiler
    CHECK(sim::submitted[2].slot == 0u && sim::submitted[2].type == 9u); // Fragment

    // 3. Hardware Compute dispatch (JS2 ComputeJob)
    sim::submitted.clear();
    gpu::pipe::Dispatch dp{};
    dp.groups[0] = 8u; dp.groups[1] = 2u; dp.groups[2] = 1u;
    CHECK(disp.pipe_dispatch_supported(&disp, st, dp));
    CHECK(disp.pipe_dispatch(&disp, st, dp));
    CHECK(sim::submitted.size() == 1u && sim::submitted[0].slot == 2u && sim::submitted[0].type == 4u);

    CHECK(pipe.clears == 1u && pipe.draws == 1u && pipe.dispatches == 1u);

    // Clean up
    disp.hw_sys_give(&disp, vb_off);
    disp.hw_sys_give(&disp, ssbo_off);
    disp.pipe_shader_destroy(&disp, vs);
    disp.pipe_shader_destroy(&disp, fs);
    disp.pipe_shader_destroy(&disp, cs);
    CHECK(pipe.shaders_live == 0u);
    pipe.shutdown();
    dev.shutdown();
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, static_cast<uintptr_t>(fb_va), 512u * 1024u, 0, 100));
    CHECK(fake::dma_bytes == 0u);
}

void test_attach_mali_midgard() {
    abi::IoRing ring{};
    fake::dma_bytes = 0;
    sim::reset_regs(0x08602000u, 0xFu);
    sim::last_expect_v5 = true;
    fake::handler = [](const abi::Sqe& q, int32_t& rc) -> bool {
        if (static_cast<abi::OpCode>(q.opcode) == abi::OpCode::kDevMap &&
            q.op_flags == abi::kDevMapPlatform && q.aux[1] == abi::kPlatformMaliMidgard) {
            if (q.aux[0] != 0u) { rc = abi::kErrNoEnt; return true; }
            auto* info = reinterpret_cast<abi::PlatformDevInfo*>(static_cast<uintptr_t>(q.addr));
            *info = {};
            info->kind = abi::kPlatformMaliMidgard;
            info->mmio_va = reinterpret_cast<uintptr_t>(sim::regs);
            info->mmio_size = sim::kMmioBytes;
            rc = 0;
            return true;
        }
        return false;
    };
    fb::FbDev disp{};
    disp.name = "rk-vop";
    disp.width = 640u; disp.height = 480u; disp.pitch = 640u * 4u; disp.bpp = 32u;
    fb::attach_mali_midgard(ring, disp);
    fake::handler = nullptr;
    CHECK(disp.hw_3d_accel && disp.pipe_2d_pitch == 64u);
    CHECK(disp.pipe_caps && disp.pipe_fmt_caps && disp.pipe_shader_create && disp.pipe_shader_destroy);
    CHECK(disp.pipe_draw && disp.pipe_clear && disp.pipe_dispatch && disp.hw_wait_idle && disp.hw_status);
    CHECK(disp.hw_info && std::strcmp(disp.hw_info, "mali-midgard-v5-3d") == 0);
    gpu::Vec<char> st_str;
    disp.hw_status(&disp, st_str);
    CHECK(st_str.size() > 10u);
    disp.hw_wait_idle(&disp);
    mg::g_midgard_pipe.shutdown();
    mg::g_dev.shutdown();
    CHECK(fake::dma_bytes == 0u);
}

} // namespace

int main(int argc, char** argv) {
    const std::string v4_xml = (argc >= 2 && argv[1] && argv[1][0]) ? argv[1] : "";
    const std::string v5_xml = (argc >= 3 && argv[2] && argv[2][0]) ? argv[2] : "";

    test_gpu_classification();
    test_lpae_mmu();
    test_descriptors(v4_xml, v5_xml);
    test_midgard_isa();
    test_shader_compilation();
    test_pipe_e2e(0x08602000u, true);  // RK3399 Mali-T860 (v5 MFBD)
    test_pipe_e2e(0x06200001u, false); // Exynos Mali-T628 (v4 SFBD)
    test_attach_mali_midgard();

    return fake::result("mali-midgard");
}
