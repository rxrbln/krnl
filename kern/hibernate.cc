// Microkernel ACPI S4 suspend-to-disk (hibernation) image snapshot, disk I/O, and overlap-free restore
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "crypto/siphash.h"

namespace kern_int {

namespace {

constexpr uint8_t  kS4IpcOp        = 0xFDu;
constexpr uint32_t kS4MaxHooks     = 32u;
constexpr uint32_t kS4IoPages      = 16u;  // 64 KiB zero-copy SHM window to blk-srv
constexpr uint64_t kS4IoTimeoutMs  = 15000u;
constexpr uint64_t kS4HookTimeoutMs = 3000u;
constexpr uint64_t kS4ScratchPa    = 0x9000u; // <1 MiB reserved scratch page for cycle breaking
constexpr uint32_t kS4MaxPages     = 1u << 20; // up to 4 GiB of saved RAM

constexpr uint32_t kS4MaxBootMods  = 128u;

struct S4BootModExtent {
    uint64_t base_pa;
    uint32_t pages;
    uint32_t reserved;
};
static_assert(sizeof(S4BootModExtent) == 16u);

struct S4DiskHeader {
    char     magic[8];        // "KRNLS4v1"
    uint32_t version;         // 1
    uint32_t page_size;       // 4096
    uint64_t kernel_id;       // arch + image base + build fingerprint
    uint64_t resume_cr3;      // Boot #1 kernel CR3
    uint64_t resume_entry;    // hal_s4_resume_entry
    uint64_t resume_ctx;      // &g_s3_ctx
    uint32_t page_count;      // total S4PageDesc entries
    uint32_t zero_page_count; // subset with comp_len == 0
    uint64_t payload_bytes;   // compressed payload byte count
    uint64_t header_hash;     // SipHash-2-4 over header core + descriptors + payload
    uint64_t hash_key[2];     // per-image random SipHash key
    uint32_t boot_mod_count;  // unique unpacked boot modules to relocate if UEFI shifted them
    uint32_t reserved0;
    S4BootModExtent boot_mods[kS4MaxBootMods];
};
static_assert(sizeof(S4DiskHeader) <= 4096u);

struct S4PageDesc {
    uint64_t dst_pa;
    uint32_t comp_len; // 0 = all-zero page, 4096 = raw page, 1..4095 = qword zero-run RLE
    uint32_t flags;
};
static_assert(sizeof(S4PageDesc) == 16u);

// Qword zero-run RLE compressor for a 4 KiB page (512 qwords).
// Returns 0 for an all-zero page, 1..4095 for compressed, or 4096 when raw is smaller/equal.
uint32_t rle_compress_page(const uint64_t* src, uint8_t* dst, uint32_t page_sz) {
    const uint32_t nq = page_sz / 8u;
    bool all_zero = true;
    for (uint32_t i = 0; i < nq; ++i) {
        if (src[i] != 0ULL) { all_zero = false; break; }
    }
    if (all_zero) return 0u;

    uint32_t out = 0u;
    uint32_t i = 0u;
    while (i < nq) {
        if (src[i] == 0ULL) {
            uint32_t run = 1u;
            while (i + run < nq && run < 128u && src[i + run] == 0ULL) ++run;
            if (out + 1u >= page_sz) return page_sz;
            dst[out++] = static_cast<uint8_t>(0x80u | (run - 1u));
            i += run;
        } else {
            uint32_t run = 1u;
            while (i + run < nq && run < 128u && src[i + run] != 0ULL) ++run;
            if (out + 1u + run * 8u >= page_sz) return page_sz;
            dst[out++] = static_cast<uint8_t>(run - 1u);
            memcpy(dst + out, src + i, run * 8u);
            out += run * 8u;
            i += run;
        }
    }
    return out;
}

bool rle_decompress_page(const uint8_t* src, uint32_t comp_len, uint64_t* dst, uint32_t page_sz) {
    const uint32_t nq = page_sz / 8u;
    if (comp_len == 0u) {
        memset(dst, 0, page_sz);
        return true;
    }
    if (comp_len == page_sz) {
        memcpy(dst, src, page_sz);
        return true;
    }
    if (comp_len > page_sz) return false;
    uint32_t pos = 0u, out = 0u;
    while (pos < comp_len && out < nq) {
        const uint8_t tag = src[pos++];
        const uint32_t run = static_cast<uint32_t>(tag & 0x7Fu) + 1u;
        if (out + run > nq) return false;
        if ((tag & 0x80u) != 0u) {
            for (uint32_t k = 0; k < run; ++k) dst[out++] = 0ULL;
        } else {
            if (pos + run * 8u > comp_len) return false;
            memcpy(dst + out, src + pos, run * 8u);
            pos += run * 8u;
            out += run;
        }
    }
    return pos == comp_len && out == nq;
}

uint64_t hash_mix(uint64_t acc, uint64_t v) {
    acc ^= v + 0x9E3779B97F4A7C15ULL + (acc << 6) + (acc >> 2);
    return acc;
}

uint64_t hash_bytes(const uint64_t key[2], const uint8_t* data, size_t len) {
    uint64_t h = 0;
    uint64_t block[64];
    size_t off = 0;
    while (off < len) {
        const size_t chunk = (len - off < sizeof(block)) ? (len - off) : sizeof(block);
        memset(block, 0, sizeof(block));
        memcpy(block, data + off, chunk);
        const size_t nw = (chunk + 7u) / 8u;
        h = hash_mix(h, crypto::siphash<2, 4>(key, block, nw));
        off += chunk;
    }
    return h;
}

uint64_t hash_header_core(const S4DiskHeader& hdr) {
    const uint64_t words[7] = {
        hdr.kernel_id,
        hdr.resume_cr3,
        hdr.resume_entry,
        hdr.resume_ctx,
        (static_cast<uint64_t>(hdr.page_count) << 32) | hdr.zero_page_count,
        hdr.payload_bytes,
        hdr.boot_mod_count,
    };
    uint64_t h = crypto::siphash<2, 4>(hdr.hash_key, words, 7u);
    if (hdr.boot_mod_count > 0u && hdr.boot_mod_count <= kS4MaxBootMods) {
        h = hash_mix(h, hash_bytes(hdr.hash_key, reinterpret_cast<const uint8_t*>(hdr.boot_mods),
                                   hdr.boot_mod_count * sizeof(S4BootModExtent)));
    }
    return h;
}

void sort_u64(uint64_t* a, size_t n) {
    // Iterative heapsort: O(N log N) worst case, O(1) stack.
    auto sift = [&](size_t start, size_t end) {
        size_t root = start;
        while (root * 2u + 1u < end) {
            size_t child = root * 2u + 1u;
            if (child + 1u < end && a[child] < a[child + 1u]) ++child;
            if (a[root] >= a[child]) break;
            const uint64_t tmp = a[root]; a[root] = a[child]; a[child] = tmp;
            root = child;
        }
    };
    for (size_t i = n / 2u; i-- > 0;) sift(i, n);
    for (size_t end = n; end > 1u; --end) {
        const uint64_t tmp = a[0]; a[0] = a[end - 1u]; a[end - 1u] = tmp;
        sift(0, end - 1u);
    }
}

bool bsearch_u64(const uint64_t* a, size_t n, uint64_t v) {
    size_t lo = 0, hi = n;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2u;
        if (a[mid] < v) lo = mid + 1u;
        else if (a[mid] > v) hi = mid;
        else return true;
    }
    return false;
}

struct PaIdx {
    uint64_t pa;
    uint32_t idx;
};

void sort_pa_idx(PaIdx* a, size_t n) {
    auto sift = [&](size_t start, size_t end) {
        size_t root = start;
        while (root * 2u + 1u < end) {
            size_t child = root * 2u + 1u;
            if (child + 1u < end && a[child].pa < a[child + 1u].pa) ++child;
            if (a[root].pa >= a[child].pa) break;
            const PaIdx tmp = a[root]; a[root] = a[child]; a[child] = tmp;
            root = child;
        }
    };
    for (size_t i = n / 2u; i-- > 0;) sift(i, n);
    for (size_t end = n; end > 1u; --end) {
        const PaIdx tmp = a[0]; a[0] = a[end - 1u]; a[end - 1u] = tmp;
        sift(0, end - 1u);
    }
}

int32_t bsearch_pa_idx(const PaIdx* a, size_t n, uint64_t pa) {
    size_t lo = 0, hi = n;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2u;
        if (a[mid].pa < pa) lo = mid + 1u;
        else if (a[mid].pa > pa) hi = mid;
        else return static_cast<int32_t>(a[mid].idx);
    }
    return -1;
}

int32_t find_exact_service(const char* path, size_t len) {
    for (size_t i = 0; i < g_services.size(); ++i) {
        const ServiceEndpoint& svc = g_services[i];
        if (svc.active && !svc.is_prefix &&
            svc.path.size() == len && memcmp(svc.path.data(), path, len) == 0) {
            return static_cast<int32_t>(i);
        }
    }
    return -1;
}

bool is_late_pm_hook(const ServiceEndpoint& svc) {
    // Hooks >= "60-" (60-blk, 90-acpi) suspend after disk snapshot write so blk-srv stays alive during I/O.
    return svc.path.size() >= 10u && svc.path.data()[8] >= '6';
}

struct S4State {
    enum class Mode : uint8_t { kIdle, kHibernate, kResume };
    enum class HibPhase : uint8_t {
        kOpenDev, kPreSuspendHooks, kSnapshot, kWriteDesc, kWritePayload, kWriteHeader,
        kPostSuspendHooks, kPowerOff, kResumeHooks
    };
    enum class ResPhase : uint8_t {
        kOpenDev, kReadHeader, kReadDesc, kReadPayload, kInvalidateHeader, kExecuteRestore
    };

    Mode     mode = Mode::kIdle;
    HibPhase hphase = HibPhase::kOpenDev;
    ResPhase rphase = ResPhase::kOpenDev;
    uint32_t owner_slot = kNoTask;
    bool     waiting_reply = false;
    int32_t  err = abi::kErrOk;

    // Target block service
    uint32_t dev_svc = 0;
    uint32_t dev_epoch = 0;
    uint32_t dev_fid = 0;
    bool     dev_opened = false;
    uint32_t io_shm = 0;

    // PM hooks snapshot
    uint32_t hooks[kS4MaxHooks]{};
    uint32_t epochs[kS4MaxHooks]{};
    uint32_t hook_count = 0;
    uint32_t hook_cursor = 0;
    uint32_t resume_count = 0; // number of hooks [0..resume_count) to resume in reverse order
    uint32_t stat_suspended = 0;
    uint32_t stat_resumed = 0;
    uint32_t stat_timeouts = 0;

    // Pre-allocated image buffers (physical pages)
    hal::PhysAddr           hdr_pa = 0;
    kern::Vec<hal::PhysAddr> desc_pages;
    kern::Vec<hal::PhysAddr> data_pages;
    kern::Vec<uint64_t>     skip_pas;

    // Streaming write / read cursor
    uint64_t disk_off = 0;
    uint32_t page_cursor = 0;
    uint32_t desc_page_count = 0;
    uint32_t data_page_count = 0;
    uint64_t payload_written = 0;
    uint64_t payload_total = 0;
    S4DiskHeader hdr{};
    bool     resumed_ok = false;

    void free_buffers() {
        if (io_shm != 0) {
            shm_unref(io_shm, 1u);
            io_shm = 0;
        }
        if (hdr_pa != 0) {
            g_pmm.free_page(hdr_pa);
            hdr_pa = 0;
        }
        for (size_t i = 0; i < desc_pages.size(); ++i) g_pmm.free_page(desc_pages[i]);
        desc_pages.release();
        for (size_t i = 0; i < data_pages.size(); ++i) g_pmm.free_page(data_pages[i]);
        data_pages.release();
        skip_pas.release();
    }

    void close_dev() {
        if (dev_opened && dev_svc < g_services.size()) {
            const ServiceEndpoint& svc = g_services[dev_svc];
            if (svc.active && svc.epoch == dev_epoch) {
                (void)send_note(dev_svc, ServiceNote{abi::OpCode::kClose, 0, dev_fid, 0, 0, 0});
            }
        }
        dev_opened = false;
        dev_fid = 0;
    }

    void reset() {
        close_dev();
        free_buffers();
        mode = Mode::kIdle;
        owner_slot = kNoTask;
        waiting_reply = false;
        err = abi::kErrOk;
        hook_count = hook_cursor = 0;
        resumed_ok = false;
    }
} g_s4;

int32_t s4_send_ipc(Task* t, uint32_t svc_idx, abi::IpcMsg& msg, uint64_t timeout_ms, bool* should_resched) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.room()) return wait_service_space(t, svc_idx, static_cast<abi::OpCode>(msg.op), should_resched);
    msg.req_id = new_req_id();
    svc.at(svc.tail) = msg;
    ++svc.tail;
    const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, svc_idx, msg.op);
    wake_service_waiters(svc_idx, submitted);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    t->blocked_deadline = time_after_ms(timeout_ms);
    t->give_up_at = t->blocked_deadline;
    note_task_deadline(*t, t->blocked_deadline);
    t->pending_ipc_done = false;
    t->pending_ipc_op = kS4IpcOp;
    g_s4.waiting_reply = true;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t s4_take_reply(Task* t) {
    g_s4.waiting_reply = false;
    if (t->pending_ipc_done && t->pending_ipc_op == kS4IpcOp) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0u;
        return t->pending_ipc_status;
    }
    return abi::kErrReset;
}

int32_t s4_send_pm_hook(Task* t, uint32_t svc_idx, uint64_t action, bool* should_resched) {
    abi::IpcMsg msg{};
    msg.client_id = 0u;
    msg.op = static_cast<uint32_t>(abi::OpCode::kWrite);
    msg.file_offset = action;
    return s4_send_ipc(t, svc_idx, msg, kS4HookTimeoutMs, should_resched);
}

int32_t s4_send_blk_io(Task* t, abi::OpCode op, uint64_t file_off, uint32_t bytes, bool write_through, bool* should_resched) {
    if (g_s4.dev_svc >= g_services.size() || !g_services[g_s4.dev_svc].active ||
        g_services[g_s4.dev_svc].epoch != g_s4.dev_epoch) {
        return abi::kErrReset;
    }
    abi::IpcMsg msg{};
    stamp_client(msg, t);
    msg.op = static_cast<uint32_t>(op);
    msg.len = bytes;
    msg.shm_id = g_s4.io_shm;
    msg.shm_offset = 0u;
    msg.file_offset = file_off;
    msg.fid = g_s4.dev_fid;
    msg.reserved = write_through ? abi::kIpcFlagWriteThrough : 0u;
    return s4_send_ipc(t, g_s4.dev_svc, msg, kS4IoTimeoutMs, should_resched);
}

// Helper to read/write bytes into our pre-allocated multi-page data_pages[] vector.
bool s4_append_payload(const uint8_t* src, uint32_t len, uint64_t& payload_pos) {
    const uint32_t psz = g_boot->page_size;
    const uint64_t cap = static_cast<uint64_t>(g_s4.data_pages.size()) * psz;
    if (payload_pos + len > cap) return false;
    uint32_t copied = 0;
    while (copied < len) {
        const size_t pg = static_cast<size_t>((payload_pos + copied) / psz);
        const uint32_t off = static_cast<uint32_t>((payload_pos + copied) % psz);
        const uint32_t chunk = (len - copied < psz - off) ? (len - copied) : (psz - off);
        memcpy(static_cast<uint8_t*>(kern::PageHeap::ptr(g_s4.data_pages[pg])) + off, src + copied, chunk);
        copied += chunk;
    }
    payload_pos += len;
    return true;
}

bool s4_read_payload(uint64_t& payload_pos, uint8_t* dst, uint32_t len) {
    const uint32_t psz = g_boot->page_size;
    const uint64_t cap = static_cast<uint64_t>(g_s4.data_pages.size()) * psz;
    if (payload_pos + len > cap) return false;
    uint32_t copied = 0;
    while (copied < len) {
        const size_t pg = static_cast<size_t>((payload_pos + copied) / psz);
        const uint32_t off = static_cast<uint32_t>((payload_pos + copied) % psz);
        const uint32_t chunk = (len - copied < psz - off) ? (len - copied) : (psz - off);
        memcpy(dst + copied, static_cast<const uint8_t*>(kern::PageHeap::ptr(g_s4.data_pages[pg])) + off, chunk);
        copied += chunk;
    }
    payload_pos += len;
    return true;
}

// Static 4 KiB scratch buffers used ONLY with g_kern_lock held and interrupts disabled inside snapshot/restore.
alignas(8) uint64_t g_s4_page_tmp[512];
alignas(8) uint8_t  g_s4_comp_tmp[4096];

// Callback executed inside g_hal->hibernate_snapshot with IRQs disabled and APs parked.
// Must perform ZERO PMM allocations!
bool s4_take_snapshot_cb(void*, const hal::S4SnapshotSpec& spec) {
    const uint32_t psz = g_boot->page_size;
    if (psz != 4096u) return false;

    g_pmm.drain_per_cpu_caches();

    const size_t descs_per_page = psz / sizeof(S4PageDesc);
    const size_t max_descs = g_s4.desc_pages.size() * descs_per_page;
    uint32_t count = 0u;
    uint32_t zero_count = 0u;
    uint64_t payload_pos = 0ULL;
    bool overflow = false;

    auto in_extra = [&](uint64_t pa) -> bool {
        for (uint32_t i = 0; i < spec.extra_range_count; ++i) {
            const hal::MemRegion& r = spec.extra_ranges[i];
            if (pa >= r.base && pa < r.base + r.size) return true;
        }
        return false;
    };

    auto capture_page = [&](hal::PhysAddr pa) {
        if (overflow) return;
        const uint64_t p = static_cast<uint64_t>(pa);
        if (p == 0ULL || p == 0x8000ULL || p == kS4ScratchPa) return;
        if (bsearch_u64(g_s4.skip_pas.begin(), g_s4.skip_pas.size(), p)) return;
        if (count >= max_descs) { overflow = true; return; }

        memcpy(g_s4_page_tmp, kern::PageHeap::ptr(pa), psz);
        const uint32_t clen = rle_compress_page(g_s4_page_tmp, g_s4_comp_tmp, psz);
        if (clen == 0u) {
            ++zero_count;
        } else if (clen == psz) {
            if (!s4_append_payload(reinterpret_cast<const uint8_t*>(g_s4_page_tmp), psz, payload_pos)) {
                overflow = true;
                return;
            }
        } else {
            if (!s4_append_payload(g_s4_comp_tmp, clen, payload_pos)) {
                overflow = true;
                return;
            }
        }
        auto* dpage = static_cast<S4PageDesc*>(kern::PageHeap::ptr(g_s4.desc_pages[count / descs_per_page]));
        dpage[count % descs_per_page] = S4PageDesc{p, clen, 0u};
        ++count;
    };

    // 1. Capture writable kernel sections and early HAL allocations.
    for (uint32_t i = 0; i < spec.extra_range_count && !overflow; ++i) {
        const hal::MemRegion& r = spec.extra_ranges[i];
        for (uint64_t pa = r.base; pa < r.base + r.size && !overflow; pa += psz) {
            // Avoid duplicates if two extra ranges overlap.
            bool dup = false;
            for (uint32_t j = 0; j < i; ++j) {
                const hal::MemRegion& prev = spec.extra_ranges[j];
                if (pa >= prev.base && pa < prev.base + prev.size) { dup = true; break; }
            }
            if (!dup) capture_page(static_cast<hal::PhysAddr>(pa));
        }
    }

    // 2. Capture all allocated PMM pages (including PMM metadata).
    g_pmm.for_each_used_page([&](hal::PhysAddr pa) {
        if (!overflow && !in_extra(static_cast<uint64_t>(pa))) capture_page(pa);
    });

    if (overflow || count == 0u) return false;

    // Build header & compute SipHash-2-4 integrity tag over header core + descriptors + payload.
    auto* hdr = static_cast<S4DiskHeader*>(kern::PageHeap::ptr(g_s4.hdr_pa));
    memset(hdr, 0, psz);
    memcpy(hdr->magic, "KRNLS4v1", 8u);
    hdr->version = 1u;
    hdr->page_size = psz;
    hdr->kernel_id = spec.kernel_id;
    hdr->resume_cr3 = spec.resume_cr3;
    hdr->resume_entry = spec.resume_entry;
    hdr->resume_ctx = spec.resume_ctx;
    hdr->page_count = count;
    hdr->zero_page_count = zero_count;
    hdr->payload_bytes = payload_pos;
    // Key was pre-seeded before hibernate_snapshot via random_bytes().
    hdr->hash_key[0] = g_s4.hdr.hash_key[0];
    hdr->hash_key[1] = g_s4.hdr.hash_key[1];
    hdr->boot_mod_count = 0u;
    if (g_hal && g_hal->hibernate_boot_mods) {
        hal::MemRegion mods[kS4MaxBootMods]{};
        const uint32_t nm = g_hal->hibernate_boot_mods(mods, kS4MaxBootMods);
        hdr->boot_mod_count = nm;
        for (uint32_t i = 0; i < nm; ++i) {
            hdr->boot_mods[i] = S4BootModExtent{mods[i].base, static_cast<uint32_t>(mods[i].size / psz), 0u};
        }
    }

    uint64_t h = hash_header_core(*hdr);
    const uint32_t dpages = static_cast<uint32_t>((static_cast<uint64_t>(count) * sizeof(S4PageDesc) + psz - 1u) / psz);
    for (uint32_t p = 0; p < dpages; ++p) {
        const size_t rem = static_cast<size_t>(count) * sizeof(S4PageDesc) - static_cast<size_t>(p) * psz;
        const size_t n = rem < psz ? rem : psz;
        h = hash_mix(h, hash_bytes(hdr->hash_key, static_cast<const uint8_t*>(kern::PageHeap::ptr(g_s4.desc_pages[p])), n));
    }
    const uint32_t ppages = static_cast<uint32_t>((payload_pos + psz - 1u) / psz);
    for (uint32_t p = 0; p < ppages; ++p) {
        const uint64_t rem = payload_pos - static_cast<uint64_t>(p) * psz;
        const size_t n = rem < psz ? static_cast<size_t>(rem) : psz;
        h = hash_mix(h, hash_bytes(hdr->hash_key, static_cast<const uint8_t*>(kern::PageHeap::ptr(g_s4.data_pages[p])), n));
    }
    hdr->header_hash = h;
    g_s4.hdr = *hdr;
    g_s4.desc_page_count = dpages;
    g_s4.data_page_count = ppages;
    g_s4.payload_total = payload_pos;
    return true;
}

bool s4_prealloc_hibernate_buffers() {
    const uint32_t psz = g_boot->page_size;
    g_pmm.drain_per_cpu_caches();
    const size_t free_pgs = g_pmm.free_pages();
    const size_t used_pgs = g_pmm.managed_pages() > free_pgs ? (g_pmm.managed_pages() - free_pgs) : 0u;
    const size_t est_descs = used_pgs + 2048u;
    const size_t desc_pgs = (est_descs * sizeof(S4PageDesc) + psz - 1u) / psz;
    // Reserve up to 3/4 of remaining free RAM for compressed payload (typically 3-5x smaller than used_pgs).
    const size_t max_data_pgs = (free_pgs > desc_pgs + 128u) ? ((free_pgs - desc_pgs - 64u) * 3u / 4u) : 0u;
    const size_t want_data_pgs = (used_pgs + 512u < max_data_pgs) ? (used_pgs + 512u) : max_data_pgs;
    if (desc_pgs == 0u || want_data_pgs < 64u) return false;

    g_s4.hdr_pa = g_pmm.alloc_page(kern::PageUse::kKernel);
    if (g_s4.hdr_pa == 0) return false;
    if (!g_s4.desc_pages.reserve(desc_pgs) || !g_s4.data_pages.reserve(want_data_pgs) ||
        !g_s4.skip_pas.reserve(desc_pgs + want_data_pgs + kS4IoPages + 2u)) {
        return false;
    }
    (void)g_s4.skip_pas.push_back(static_cast<uint64_t>(g_s4.hdr_pa));
    for (uint32_t i = 0; i < kS4IoPages; ++i) {
        (void)g_s4.skip_pas.push_back(static_cast<uint64_t>(shm_page_pa(g_s4.io_shm, i)));
    }
    for (size_t i = 0; i < desc_pgs; ++i) {
        const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kKernel);
        if (pa == 0) return false;
        memset(kern::PageHeap::ptr(pa), 0, psz);
        (void)g_s4.desc_pages.push_back(pa);
        (void)g_s4.skip_pas.push_back(static_cast<uint64_t>(pa));
    }
    for (size_t i = 0; i < want_data_pgs && g_pmm.kernel_can_spare(1); ++i) {
        const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kKernel);
        if (pa == 0) break; // use as many as available
        (void)g_s4.data_pages.push_back(pa);
        (void)g_s4.skip_pas.push_back(static_cast<uint64_t>(pa));
    }
    if (g_s4.data_pages.size() < 64u) return false;
    sort_u64(g_s4.skip_pas.begin(), g_s4.skip_pas.size());
    random_bytes(reinterpret_cast<uint8_t*>(g_s4.hdr.hash_key), sizeof(g_s4.hdr.hash_key));
    return true;
}

// Decompresses the verified S4 image, builds a cycle-free S4CopyOp schedule in safe pages
// (disjoint from all destination PAs), and enters g_hal->hibernate_restore() (never returns on success).
int32_t s4_execute_restore() {
    const uint32_t psz = g_boot->page_size;
    const uint32_t total = g_s4.hdr.page_count;
    const size_t descs_per_page = psz / sizeof(S4PageDesc);

    // 1. Collect Boot #2 boot modules that shifted vs Boot #1 (UEFI EfiLoaderData relocation),
    // and collect + sort all destination PAs so safe pages never collide with any dst_pa.
    hal::MemRegion cur_mods[kS4MaxBootMods]{};
    uint32_t cur_mod_count = 0;
    uint32_t reloc_mod_pages = 0;
    if (g_s4.hdr.boot_mod_count > 0u) {
        if (g_s4.hdr.boot_mod_count > kS4MaxBootMods || !g_hal || !g_hal->hibernate_boot_mods) return abi::kErrInval;
        cur_mod_count = g_hal->hibernate_boot_mods(cur_mods, kS4MaxBootMods);
        if (cur_mod_count != g_s4.hdr.boot_mod_count) return abi::kErrInval;
        for (uint32_t i = 0; i < cur_mod_count; ++i) {
            if (cur_mods[i].size != static_cast<uint64_t>(g_s4.hdr.boot_mods[i].pages) * psz) return abi::kErrInval;
            if (cur_mods[i].base != g_s4.hdr.boot_mods[i].base_pa) reloc_mod_pages += g_s4.hdr.boot_mods[i].pages;
        }
    }

    kern::Vec<uint64_t> dst_sorted;
    if (!dst_sorted.reserve(total + reloc_mod_pages)) return abi::kErrNoMem;
    for (uint32_t i = 0; i < total; ++i) {
        const auto* dp = static_cast<const S4PageDesc*>(kern::PageHeap::ptr(g_s4.desc_pages[i / descs_per_page]));
        const uint64_t pa = dp[i % descs_per_page].dst_pa;
        if (pa == 0ULL || pa == 0x8000ULL || pa == kS4ScratchPa || (pa & (psz - 1u)) != 0ULL) {
            dst_sorted.release();
            return abi::kErrInval;
        }
        if (!dst_sorted.push_back(pa)) {
            dst_sorted.release();
            return abi::kErrNoMem;
        }
    }
    for (uint32_t i = 0; i < cur_mod_count; ++i) {
        if (cur_mods[i].base == g_s4.hdr.boot_mods[i].base_pa) continue;
        for (uint32_t p = 0; p < g_s4.hdr.boot_mods[i].pages; ++p) {
            const uint64_t pa = g_s4.hdr.boot_mods[i].base_pa + static_cast<uint64_t>(p) * psz;
            if (pa == 0ULL || pa == 0x8000ULL || pa == kS4ScratchPa || (pa & (psz - 1u)) != 0ULL) {
                dst_sorted.release();
                return abi::kErrInval;
            }
            if (!dst_sorted.push_back(pa)) {
                dst_sorted.release();
                return abi::kErrNoMem;
            }
        }
    }
    sort_u64(dst_sorted.begin(), dst_sorted.size());
    for (size_t i = 1; i < dst_sorted.size(); ++i) {
        if (dst_sorted[i] == dst_sorted[i - 1u]) {
            dst_sorted.release();
            return abi::kErrInval;
        }
    }

    auto is_unsafe_pa = [&](uint64_t pa) -> bool {
        return pa == 0ULL || pa == 0x8000ULL || pa == kS4ScratchPa ||
               bsearch_u64(dst_sorted.begin(), dst_sorted.size(), pa);
    };

    // 2. Decompress all non-zero pages into staging pages and record zero-page destinations.
    kern::Vec<uint64_t> nz_src;
    kern::Vec<uint64_t> nz_dst;
    kern::Vec<uint64_t> zero_dst;
    const uint32_t nz_est = (total >= g_s4.hdr.zero_page_count ? (total - g_s4.hdr.zero_page_count) : total) + reloc_mod_pages;
    if (!nz_src.reserve(nz_est) || !nz_dst.reserve(nz_est) || !zero_dst.reserve(g_s4.hdr.zero_page_count + 1u)) {
        dst_sorted.release();
        return abi::kErrNoMem;
    }

    uint64_t payload_pos = 0ULL;
    bool ok = true;
    for (uint32_t i = 0; i < total && ok; ++i) {
        const auto* dp = static_cast<const S4PageDesc*>(kern::PageHeap::ptr(g_s4.desc_pages[i / descs_per_page]));
        const S4PageDesc d = dp[i % descs_per_page];
        if (d.comp_len == 0u) {
            if (!zero_dst.push_back(d.dst_pa)) { ok = false; break; }
            continue;
        }
        if (d.comp_len > psz || !s4_read_payload(payload_pos, g_s4_comp_tmp, d.comp_len) ||
            !rle_decompress_page(g_s4_comp_tmp, d.comp_len, g_s4_page_tmp, psz)) {
            ok = false;
            break;
        }
        const hal::PhysAddr st_pa = g_pmm.alloc_page(kern::PageUse::kUser);
        if (st_pa == 0) { ok = false; break; }
        g_hal->phys_write(st_pa, g_s4_page_tmp, psz);
        if (!nz_src.push_back(static_cast<uint64_t>(st_pa))) {
            g_pmm.free_page(st_pa);
            ok = false;
            break;
        }
        if (!nz_dst.push_back(d.dst_pa)) {
            ok = false;
            break;
        }
    }
    const size_t staging_count = nz_src.size(); // only these were allocated from g_pmm
    for (uint32_t i = 0; i < cur_mod_count && ok; ++i) {
        if (cur_mods[i].base == g_s4.hdr.boot_mods[i].base_pa) continue;
        for (uint32_t p = 0; p < g_s4.hdr.boot_mods[i].pages; ++p) {
            if (!nz_src.push_back(cur_mods[i].base + static_cast<uint64_t>(p) * psz) ||
                !nz_dst.push_back(g_s4.hdr.boot_mods[i].base_pa + static_cast<uint64_t>(p) * psz)) {
                ok = false;
                break;
            }
        }
    }

    // Free compressed payload & descriptor pages now that all pages are decompressed into staging frames.
    for (size_t i = 0; i < g_s4.data_pages.size(); ++i) g_pmm.free_page(g_s4.data_pages[i]);
    g_s4.data_pages.release();
    for (size_t i = 0; i < g_s4.desc_pages.size(); ++i) g_pmm.free_page(g_s4.desc_pages[i]);
    g_s4.desc_pages.release();

    if (!ok) {
        for (size_t i = 0; i < staging_count; ++i) g_pmm.free_page(static_cast<hal::PhysAddr>(nz_src[i]));
        nz_src.release(); nz_dst.release(); zero_dst.release(); dst_sorted.release();
        return abi::kErrNoMem;
    }

    // Helper to allocate a safe 4 KiB page below 4 GiB that is NOT in dst_sorted (so trampoline never overwrites it).
    kern::Vec<hal::PhysAddr> safe_allocs;
    kern::Vec<hal::PhysAddr> rejected_allocs;
    size_t safe_hint = 0;
    auto alloc_safe_page = [&]() -> hal::PhysAddr {
        for (;;) {
            const hal::PhysAddr pa = g_pmm.alloc_page_below(0x100000000ULL, safe_hint, kern::PageUse::kKernel);
            if (pa == 0) return 0;
            if (!is_unsafe_pa(static_cast<uint64_t>(pa))) {
                (void)safe_allocs.push_back(pa);
                return pa;
            }
            (void)rejected_allocs.push_back(pa);
        }
    };

    // 3. Allocate 2 + need_gb safe pages for x86_64 identity PML4 (works even without 1 GiB giant pages).
    uint64_t safe_pt_pas[66]{}; // 1 PML4 + 1 PDPT + up to 64 PDs (64 GiB with 2 MiB pages)
    uint32_t safe_pt_count = 0;
    if constexpr (sizeof(uintptr_t) == 8) {
        uint64_t max_pa = g_s4.hdr.resume_cr3;
        for (size_t i = 0; i < nz_src.size(); ++i) if (nz_src[i] > max_pa) max_pa = nz_src[i];
        for (size_t i = 0; i < nz_dst.size(); ++i) if (nz_dst[i] > max_pa) max_pa = nz_dst[i];
        for (size_t i = 0; i < zero_dst.size(); ++i) if (zero_dst[i] > max_pa) max_pa = zero_dst[i];
        uint32_t need_gb = static_cast<uint32_t>((max_pa + (1ULL << 30)) >> 30);
        if (need_gb < 4u) need_gb = 4u;
        if (need_gb > 64u) { ok = false; }
        safe_pt_count = ok ? (2u + need_gb) : 0u;
        for (uint32_t k = 0; ok && k < safe_pt_count; ++k) {
            const hal::PhysAddr pa = alloc_safe_page();
            if (pa == 0) { ok = false; break; }
            safe_pt_pas[k] = static_cast<uint64_t>(pa);
        }
    }

    // 4. Build overlap-free copy schedule into page-chained safe 4 KiB pages (255 ops + 1 chain entry per page).
    constexpr uint32_t kOpsPerPage = 255u;
    hal::PhysAddr ops_head_pa = 0;
    hal::PhysAddr ops_cur_pa = 0;
    uint32_t ops_cur_idx = 0;
    uint32_t total_ops = 0;

    auto emit_op = [&](uint64_t src_pa, uint64_t dst_pa) -> bool {
        if (ops_head_pa == 0) {
            ops_head_pa = alloc_safe_page();
            if (ops_head_pa == 0) return false;
            ops_cur_pa = ops_head_pa;
            ops_cur_idx = 0;
        } else if (ops_cur_idx == kOpsPerPage) {
            const hal::PhysAddr next_pa = alloc_safe_page();
            if (next_pa == 0) return false;
            auto* cur = static_cast<hal::S4CopyOp*>(kern::PageHeap::ptr(ops_cur_pa));
            cur[kOpsPerPage] = hal::S4CopyOp{static_cast<uint64_t>(next_pa), ~0ULL};
            ops_cur_pa = next_pa;
            ops_cur_idx = 0;
        }
        auto* cur = static_cast<hal::S4CopyOp*>(kern::PageHeap::ptr(ops_cur_pa));
        cur[ops_cur_idx++] = hal::S4CopyOp{src_pa, dst_pa};
        ++total_ops;
        return true;
    };

    // Build dependency graph among non-zero entries where src != dst.
    const size_t m = nz_src.size();
    kern::Vec<PaIdx> src_map;
    kern::Vec<int32_t> next_node;
    kern::Vec<int32_t> prev_node;
    kern::Vec<uint8_t> done;
    if (!ok || !src_map.reserve(m) || !next_node.reserve(m) || !prev_node.reserve(m) || !done.reserve(m)) {
        ok = false;
    }
    if (ok) {
        for (size_t i = 0; i < m; ++i) {
            (void)next_node.push_back(-1);
            (void)prev_node.push_back(-1);
            const bool self_copy = (nz_src[i] == nz_dst[i]);
            (void)done.push_back(self_copy ? 1u : 0u);
            if (!self_copy) (void)src_map.push_back(PaIdx{nz_src[i], static_cast<uint32_t>(i)});
        }
        sort_pa_idx(src_map.begin(), src_map.size());
        for (size_t i = 0; i < m; ++i) {
            if (done[i]) continue;
            const int32_t j = bsearch_pa_idx(src_map.begin(), src_map.size(), nz_dst[i]);
            if (j >= 0) {
                next_node[i] = j;
                prev_node[static_cast<size_t>(j)] = static_cast<int32_t>(i);
            }
        }
        // Pass 1: paths ending at safe sinks (next_node == -1).
        for (size_t i = 0; i < m && ok; ++i) {
            if (done[i] || next_node[i] != -1) continue;
            int32_t p = static_cast<int32_t>(i);
            while (p >= 0 && !done[static_cast<size_t>(p)]) {
                const size_t u = static_cast<size_t>(p);
                if (!emit_op(nz_src[u], nz_dst[u])) { ok = false; break; }
                done[u] = 1u;
                p = prev_node[u];
            }
        }
        // Pass 2: disjoint cycles broken via kS4ScratchPa (0x9000).
        for (size_t i = 0; i < m && ok; ++i) {
            if (done[i]) continue;
            if (!emit_op(nz_src[i], kS4ScratchPa)) { ok = false; break; }
            int32_t p = prev_node[i];
            while (p >= 0 && static_cast<size_t>(p) != i) {
                const size_t u = static_cast<size_t>(p);
                if (!emit_op(nz_src[u], nz_dst[u])) { ok = false; break; }
                done[u] = 1u;
                p = prev_node[u];
            }
            if (ok && !emit_op(kS4ScratchPa, nz_dst[i])) ok = false;
            done[i] = 1u;
        }
        // Pass 3: zero-fill pages emitted LAST so no non-zero src_pa is zeroed before being read.
        for (size_t i = 0; i < zero_dst.size() && ok; ++i) {
            if (!emit_op(0ULL, zero_dst[i])) ok = false;
        }
    }

    if (!ok || ops_head_pa == 0) {
        for (size_t i = 0; i < staging_count; ++i) g_pmm.free_page(static_cast<hal::PhysAddr>(nz_src[i]));
        for (size_t i = 0; i < safe_allocs.size(); ++i) g_pmm.free_page(safe_allocs[i]);
        for (size_t i = 0; i < rejected_allocs.size(); ++i) g_pmm.free_page(rejected_allocs[i]);
        nz_src.release(); nz_dst.release(); zero_dst.release(); dst_sorted.release();
        src_map.release(); next_node.release(); prev_node.release(); done.release();
        safe_allocs.release(); rejected_allocs.release();
        return abi::kErrNoMem;
    }

    const uint64_t r_cr3 = g_s4.hdr.resume_cr3;
    const uint64_t r_entry = g_s4.hdr.resume_entry;
    const uint64_t r_ctx = g_s4.hdr.resume_ctx;
    const uint32_t aps = park_aps_for_sleep();
    klog_fmt_unlocked_kern("[kern] acpi s4: restoring %u pages (%u zero, %u ops, aps=%u)\n",
                           total, g_s4.hdr.zero_page_count, total_ops, aps);
    g_hal->hibernate_restore(static_cast<uint64_t>(ops_head_pa), total_ops, r_cr3, r_entry, r_ctx,
                             safe_pt_pas, safe_pt_count);
    return abi::kErrIo; // unreachable
}

} // namespace

bool pm_s4_active() {
    return kHasSuspend && g_s4.mode != S4State::Mode::kIdle;
}

bool pm_s4_is_owner(uint32_t slot) {
    return g_s4.mode != S4State::Mode::kIdle && g_s4.owner_slot == slot;
}

void pm_s4_on_task_exit(uint32_t slot) {
    if (kHasSuspend && g_s4.owner_slot == slot) g_s4.reset();
}

int32_t pm_s4_hibernate_step(Task* t, const char* dev_path, size_t dev_len, size_t write_len, bool* should_resched) {
    if (!kHasSuspend || !g_hal || !g_hal->hibernate_snapshot || !g_hal->poweroff_s4) return abi::kErrNotImpl;
    if (pm_s3_active()) return abi::kErrBusy;
    if (g_s4.mode != S4State::Mode::kIdle && (g_s4.mode != S4State::Mode::kHibernate || g_s4.owner_slot != t->slot)) {
        return abi::kErrBusy;
    }
    const uint32_t psz = g_boot->page_size;

    if (g_s4.mode == S4State::Mode::kIdle) {
        const int32_t svc_idx = find_exact_service(dev_path, dev_len);
        if (svc_idx < 0) return abi::kErrNoEnt;
        const ServiceEndpoint& svc = g_services[static_cast<uint32_t>(svc_idx)];
        SlotList allow;
        (void)allow.add(svc.owner_task_idx);
        const uint32_t io_shm = shm_alloc(kS4IoPages, 0, allow);
        if (io_shm == 0) return abi::kErrNoMem;

        g_s4.mode = S4State::Mode::kHibernate;
        g_s4.owner_slot = t->slot;
        g_s4.dev_svc = static_cast<uint32_t>(svc_idx);
        g_s4.dev_epoch = svc.epoch;
        g_s4.dev_fid = 0;
        g_s4.dev_opened = false;
        g_s4.io_shm = io_shm;
        g_s4.hook_count = collect_pm_hooks(g_s4.hooks, g_s4.epochs, true);
        g_s4.hook_cursor = 0;
        g_s4.resume_count = 0;
        g_s4.stat_suspended = g_s4.stat_resumed = g_s4.stat_timeouts = 0;
        g_s4.waiting_reply = false;
        g_s4.err = abi::kErrOk;
        g_s4.resumed_ok = false;
        g_s4.hphase = svc.open_notify ? S4State::HibPhase::kOpenDev : S4State::HibPhase::kPreSuspendHooks;
    }

    if (g_s4.hphase == S4State::HibPhase::kOpenDev) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st < 0) { g_s4.reset(); return st; }
            g_s4.dev_fid = static_cast<uint32_t>(st);
            g_s4.dev_opened = true;
            g_s4.hphase = S4State::HibPhase::kPreSuspendHooks;
        } else {
            abi::IpcMsg msg{};
            stamp_client(msg, t);
            msg.op = static_cast<uint32_t>(abi::OpCode::kOpen);
            msg.file_offset = abi::kOpenRead | abi::kOpenWrite | abi::kOpenExclusive;
            return s4_send_ipc(t, g_s4.dev_svc, msg, kS4IoTimeoutMs, should_resched);
        }
    }

    if (g_s4.hphase == S4State::HibPhase::kPreSuspendHooks) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st == abi::kErrTimedOut) ++g_s4.stat_timeouts;
            else ++g_s4.stat_suspended;
            ++g_s4.hook_cursor;
        }
        while (g_s4.hook_cursor < g_s4.hook_count) {
            const uint32_t svc_idx = g_s4.hooks[g_s4.hook_cursor];
            const ServiceEndpoint& svc = g_services[svc_idx];
            if (is_late_pm_hook(svc)) break;
            if (!svc.active || svc.epoch != g_s4.epochs[g_s4.hook_cursor] || svc.owner_task_idx == process_idx()) {
                ++g_s4.hook_cursor;
                continue;
            }
            return s4_send_pm_hook(t, svc_idx, abi::kPmActionHibernate, should_resched);
        }
        g_s4.resume_count = g_s4.hook_cursor;
        g_s4.hphase = S4State::HibPhase::kSnapshot;
    }

    if (g_s4.hphase == S4State::HibPhase::kSnapshot) {
        if (!ensure_bsp_for_sleep(t, should_resched)) return abi::kErrAgain;
        if (!s4_prealloc_hibernate_buffers()) {
            klog_fmt_unlocked_kern("[kern] acpi s4: insufficient free RAM for snapshot\n");
            g_s4.err = abi::kErrNoMem;
            g_s4.hook_cursor = 0;
            g_s4.hphase = S4State::HibPhase::kResumeHooks;
        } else {
            const uint32_t aps = park_aps_for_sleep();
            klog_fmt_unlocked_kern("[kern] acpi s4: capturing RAM snapshot (aps=%u)\n", aps);
            const int32_t rc = g_hal->hibernate_snapshot(s4_take_snapshot_cb, nullptr);
            if (rc == 1) {
                // RESUMED FROM DISK! All hooks (including 60-blk and 90-acpi) suspended before S4 power-off.
                unpark_aps_after_sleep(true);
                ++g_s4_count;
                g_s4.resumed_ok = true;
                g_s4.free_buffers();
                klog_fmt_unlocked_kern("[kern] acpi s4: resumed from disk (count=%u)\n", g_s4_count);
                g_s4.resume_count = g_s4.hook_count;
                g_s4.hook_cursor = 0;
                g_s4.hphase = S4State::HibPhase::kResumeHooks;
            } else if (rc == 0) {
                // Snapshot captured atomically; unpark APs so blk-srv can stream image to disk.
                unpark_aps_after_sleep(false);
                klog_fmt_unlocked_kern("[kern] acpi s4: snapshot ready (%u pages, %u zero, %llu KiB compressed)\n",
                                       g_s4.hdr.page_count, g_s4.hdr.zero_page_count,
                                       static_cast<unsigned long long>((g_s4.payload_total + 1023u) / 1024u));
                g_s4.disk_off = psz; // page 0 (header) written LAST
                g_s4.page_cursor = 0;
                g_s4.hphase = S4State::HibPhase::kWriteDesc;
            } else {
                unpark_aps_after_sleep(false);
                klog_fmt_unlocked_kern("[kern] acpi s4: snapshot failed (rc=%d)\n", rc);
                g_s4.err = abi::kErrNoMem;
                g_s4.free_buffers();
                g_s4.hook_cursor = 0;
                g_s4.hphase = S4State::HibPhase::kResumeHooks;
            }
        }
    }

    if (g_s4.hphase == S4State::HibPhase::kWriteDesc) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            const uint32_t rem = g_s4.desc_page_count - g_s4.page_cursor;
            const uint32_t max_pgs = rem < kS4IoPages ? rem : kS4IoPages;
            const uint32_t got_pages = st > 0 ? (static_cast<uint32_t>(st) / psz) : 0u;
            if (st <= 0 || got_pages == 0u || got_pages > max_pgs) {
                klog_fmt_unlocked_kern("[kern] acpi s4: descriptor write failed (%d)\n", st);
                g_s4.err = st < 0 ? st : abi::kErrIo;
                g_s4.free_buffers();
                g_s4.hook_cursor = 0;
                g_s4.hphase = S4State::HibPhase::kResumeHooks;
            } else {
                g_s4.page_cursor += got_pages;
            }
        }
        if (g_s4.hphase == S4State::HibPhase::kWriteDesc) {
            if (g_s4.page_cursor < g_s4.desc_page_count) {
                const uint32_t n = (g_s4.desc_page_count - g_s4.page_cursor < kS4IoPages)
                                       ? (g_s4.desc_page_count - g_s4.page_cursor) : kS4IoPages;
                for (uint32_t i = 0; i < n; ++i) {
                    memcpy(kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, i)),
                           kern::PageHeap::ptr(g_s4.desc_pages[g_s4.page_cursor + i]), psz);
                }
                const uint64_t off = static_cast<uint64_t>(1u + g_s4.page_cursor) * psz;
                return s4_send_blk_io(t, abi::OpCode::kWrite, off, n * psz, true, should_resched);
            }
            g_s4.page_cursor = 0;
            g_s4.hphase = S4State::HibPhase::kWritePayload;
        }
    }

    if (g_s4.hphase == S4State::HibPhase::kWritePayload) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            const uint32_t rem = g_s4.data_page_count - g_s4.page_cursor;
            const uint32_t max_pgs = rem < kS4IoPages ? rem : kS4IoPages;
            const uint32_t got_pages = st > 0 ? (static_cast<uint32_t>(st) / psz) : 0u;
            if (st <= 0 || got_pages == 0u || got_pages > max_pgs) {
                klog_fmt_unlocked_kern("[kern] acpi s4: payload write failed (%d)\n", st);
                g_s4.err = st < 0 ? st : abi::kErrIo;
                g_s4.free_buffers();
                g_s4.hook_cursor = 0;
                g_s4.hphase = S4State::HibPhase::kResumeHooks;
            } else {
                g_s4.page_cursor += got_pages;
            }
        }
        if (g_s4.hphase == S4State::HibPhase::kWritePayload) {
            if (g_s4.page_cursor < g_s4.data_page_count) {
                const uint32_t n = (g_s4.data_page_count - g_s4.page_cursor < kS4IoPages)
                                       ? (g_s4.data_page_count - g_s4.page_cursor) : kS4IoPages;
                for (uint32_t i = 0; i < n; ++i) {
                    memcpy(kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, i)),
                           kern::PageHeap::ptr(g_s4.data_pages[g_s4.page_cursor + i]), psz);
                }
                const uint64_t off = static_cast<uint64_t>(1u + g_s4.desc_page_count + g_s4.page_cursor) * psz;
                return s4_send_blk_io(t, abi::OpCode::kWrite, off, n * psz, true, should_resched);
            }
            g_s4.hphase = S4State::HibPhase::kWriteHeader;
        }
    }

    if (g_s4.hphase == S4State::HibPhase::kWriteHeader) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st < 0) {
                klog_fmt_unlocked_kern("[kern] acpi s4: header write failed (%d)\n", st);
                g_s4.err = st;
                g_s4.free_buffers();
                g_s4.hook_cursor = 0;
                g_s4.hphase = S4State::HibPhase::kResumeHooks;
            } else {
                g_s4.close_dev();
                g_s4.free_buffers();
                g_s4.hphase = S4State::HibPhase::kPostSuspendHooks;
            }
        } else {
            memcpy(kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, 0)), kern::PageHeap::ptr(g_s4.hdr_pa), psz);
            return s4_send_blk_io(t, abi::OpCode::kWrite, 0ULL, psz, true, should_resched);
        }
    }

    if (g_s4.hphase == S4State::HibPhase::kPostSuspendHooks) {
        if (g_s4.waiting_reply) {
            (void)s4_take_reply(t);
            ++g_s4.hook_cursor;
        }
        while (g_s4.hook_cursor < g_s4.hook_count) {
            const uint32_t svc_idx = g_s4.hooks[g_s4.hook_cursor];
            const ServiceEndpoint& svc = g_services[svc_idx];
            if (!svc.active || svc.epoch != g_s4.epochs[g_s4.hook_cursor] || svc.owner_task_idx == process_idx()) {
                ++g_s4.hook_cursor;
                continue;
            }
            return s4_send_pm_hook(t, svc_idx, abi::kPmActionHibernate, should_resched);
        }
        g_s4.hphase = S4State::HibPhase::kPowerOff;
    }

    if (g_s4.hphase == S4State::HibPhase::kPowerOff) {
        if (!ensure_bsp_for_sleep(t, should_resched)) return abi::kErrAgain;
        klog_fmt_unlocked_kern("[kern] acpi s4: image flushed to disk, entering S4 power-off\n");
        (void)park_aps_for_sleep();
        g_hal->poweroff_s4();
        return abi::kErrOk; // unreachable
    }

    if (g_s4.hphase == S4State::HibPhase::kResumeHooks) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st == abi::kErrTimedOut) ++g_s4.stat_timeouts;
            else ++g_s4.stat_resumed;
            ++g_s4.hook_cursor;
        }
        while (g_s4.hook_cursor < g_s4.resume_count) {
            const uint32_t rev_idx = g_s4.resume_count - 1u - g_s4.hook_cursor;
            const uint32_t svc_idx = g_s4.hooks[rev_idx];
            const ServiceEndpoint& svc = g_services[svc_idx];
            if (!svc.active || svc.epoch != g_s4.epochs[rev_idx] || svc.owner_task_idx == process_idx()) {
                ++g_s4.hook_cursor;
                continue;
            }
            return s4_send_pm_hook(t, svc_idx, abi::kPmActionResumeS4, should_resched);
        }
        const int32_t rc = g_s4.err;
        const bool ok = g_s4.resumed_ok;
        pm_record_last_stats(g_s4.stat_suspended, g_s4.stat_resumed, g_s4.stat_timeouts);
        g_s4.reset();
        if (ok) klog_fmt_unlocked_kern("[kern] pm: s4 resume cycle complete\n");
        return rc == abi::kErrOk ? static_cast<int32_t>(write_len) : rc;
    }

    return abi::kErrInval;
}

int32_t pm_s4_resume_step(Task* t, const char* dev_path, size_t dev_len, size_t write_len, bool* should_resched) {
    if (!kHasSuspend || !g_hal || !g_hal->hibernate_restore || !g_hal->hibernate_id) return abi::kErrNotImpl;
    if (pm_s3_active()) return abi::kErrBusy;
    if (g_s4.mode != S4State::Mode::kIdle && (g_s4.mode != S4State::Mode::kResume || g_s4.owner_slot != t->slot)) {
        return abi::kErrBusy;
    }
    const uint32_t psz = g_boot->page_size;

    if (g_s4.mode == S4State::Mode::kIdle) {
        const int32_t svc_idx = find_exact_service(dev_path, dev_len);
        if (svc_idx < 0) return abi::kErrNoEnt;
        const ServiceEndpoint& svc = g_services[static_cast<uint32_t>(svc_idx)];
        SlotList allow;
        (void)allow.add(svc.owner_task_idx);
        const uint32_t io_shm = shm_alloc(kS4IoPages, 0, allow);
        if (io_shm == 0) return abi::kErrNoMem;

        g_s4.mode = S4State::Mode::kResume;
        g_s4.owner_slot = t->slot;
        g_s4.dev_svc = static_cast<uint32_t>(svc_idx);
        g_s4.dev_epoch = svc.epoch;
        g_s4.dev_fid = 0;
        g_s4.dev_opened = false;
        g_s4.io_shm = io_shm;
        g_s4.waiting_reply = false;
        g_s4.rphase = svc.open_notify ? S4State::ResPhase::kOpenDev : S4State::ResPhase::kReadHeader;
    }

    if (g_s4.rphase == S4State::ResPhase::kOpenDev) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st < 0) { g_s4.reset(); return st; }
            g_s4.dev_fid = static_cast<uint32_t>(st);
            g_s4.dev_opened = true;
            g_s4.rphase = S4State::ResPhase::kReadHeader;
        } else {
            abi::IpcMsg msg{};
            stamp_client(msg, t);
            msg.op = static_cast<uint32_t>(abi::OpCode::kOpen);
            msg.file_offset = abi::kOpenRead | abi::kOpenWrite | abi::kOpenExclusive;
            return s4_send_ipc(t, g_s4.dev_svc, msg, kS4IoTimeoutMs, should_resched);
        }
    }

    if (g_s4.rphase == S4State::ResPhase::kReadHeader) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st < static_cast<int32_t>(sizeof(S4DiskHeader))) { g_s4.reset(); return st < 0 ? st : abi::kErrNoEnt; }
            memcpy(&g_s4.hdr, kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, 0)), sizeof(S4DiskHeader));
            if (memcmp(g_s4.hdr.magic, "KRNLS4v1", 8u) != 0 || g_s4.hdr.version != 1u || g_s4.hdr.page_size != psz) {
                g_s4.reset();
                return abi::kErrNoEnt;
            }
            if (g_s4.hdr.kernel_id != g_hal->hibernate_id()) {
                klog_fmt_unlocked_kern("[kern] acpi s4: image kernel_id mismatch (got 0x%llx, expected 0x%llx)\n",
                                       static_cast<unsigned long long>(g_s4.hdr.kernel_id),
                                       static_cast<unsigned long long>(g_hal->hibernate_id()));
                g_s4.reset();
                return abi::kErrInval;
            }
            if (g_s4.hdr.page_count == 0u || g_s4.hdr.page_count > kS4MaxPages ||
                g_s4.hdr.payload_bytes > static_cast<uint64_t>(kS4MaxPages) * psz) {
                g_s4.reset();
                return abi::kErrInval;
            }
            g_s4.desc_page_count = static_cast<uint32_t>((static_cast<uint64_t>(g_s4.hdr.page_count) * sizeof(S4PageDesc) + psz - 1u) / psz);
            g_s4.data_page_count = static_cast<uint32_t>((g_s4.hdr.payload_bytes + psz - 1u) / psz);
            if (!g_s4.desc_pages.reserve(g_s4.desc_page_count) || !g_s4.data_pages.reserve(g_s4.data_page_count)) {
                g_s4.reset();
                return abi::kErrNoMem;
            }
            for (uint32_t i = 0; i < g_s4.desc_page_count; ++i) {
                const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kKernel);
                if (pa == 0) { g_s4.reset(); return abi::kErrNoMem; }
                (void)g_s4.desc_pages.push_back(pa);
            }
            for (uint32_t i = 0; i < g_s4.data_page_count; ++i) {
                const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kKernel);
                if (pa == 0) { g_s4.reset(); return abi::kErrNoMem; }
                (void)g_s4.data_pages.push_back(pa);
            }
            g_s4.disk_off = psz;
            g_s4.page_cursor = 0;
            g_s4.rphase = S4State::ResPhase::kReadDesc;
        } else {
            return s4_send_blk_io(t, abi::OpCode::kRead, 0ULL, psz, false, should_resched);
        }
    }

    if (g_s4.rphase == S4State::ResPhase::kReadDesc) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st <= 0) { g_s4.reset(); return st < 0 ? st : abi::kErrIo; }
            const uint32_t rem = g_s4.desc_page_count - g_s4.page_cursor;
            const uint32_t max_pgs = rem < kS4IoPages ? rem : kS4IoPages;
            const uint32_t got_pages = static_cast<uint32_t>(st) / psz;
            if (got_pages == 0u || got_pages > max_pgs) { g_s4.reset(); return abi::kErrIo; }
            for (uint32_t i = 0; i < got_pages; ++i) {
                memcpy(kern::PageHeap::ptr(g_s4.desc_pages[g_s4.page_cursor + i]),
                       kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, i)), psz);
            }
            g_s4.page_cursor += got_pages;
        }
        if (g_s4.page_cursor < g_s4.desc_page_count) {
            const uint32_t n = (g_s4.desc_page_count - g_s4.page_cursor < kS4IoPages)
                                   ? (g_s4.desc_page_count - g_s4.page_cursor) : kS4IoPages;
            const uint64_t off = static_cast<uint64_t>(1u + g_s4.page_cursor) * psz;
            return s4_send_blk_io(t, abi::OpCode::kRead, off, n * psz, false, should_resched);
        }
        g_s4.page_cursor = 0;
        g_s4.rphase = S4State::ResPhase::kReadPayload;
    }

    if (g_s4.rphase == S4State::ResPhase::kReadPayload) {
        if (g_s4.waiting_reply) {
            const int32_t st = s4_take_reply(t);
            if (st <= 0) { g_s4.reset(); return st < 0 ? st : abi::kErrIo; }
            const uint32_t rem = g_s4.data_page_count - g_s4.page_cursor;
            const uint32_t max_pgs = rem < kS4IoPages ? rem : kS4IoPages;
            const uint32_t got_pages = static_cast<uint32_t>(st) / psz;
            if (got_pages == 0u || got_pages > max_pgs) { g_s4.reset(); return abi::kErrIo; }
            for (uint32_t i = 0; i < got_pages; ++i) {
                memcpy(kern::PageHeap::ptr(g_s4.data_pages[g_s4.page_cursor + i]),
                       kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, i)), psz);
            }
            g_s4.page_cursor += got_pages;
        }
        if (g_s4.page_cursor < g_s4.data_page_count) {
            const uint32_t n = (g_s4.data_page_count - g_s4.page_cursor < kS4IoPages)
                                   ? (g_s4.data_page_count - g_s4.page_cursor) : kS4IoPages;
            const uint64_t off = static_cast<uint64_t>(1u + g_s4.desc_page_count + g_s4.page_cursor) * psz;
            return s4_send_blk_io(t, abi::OpCode::kRead, off, n * psz, false, should_resched);
        }

        // Verify SipHash-2-4 integrity checksum before invalidating or touching RAM.
        uint64_t h = hash_header_core(g_s4.hdr);
        for (uint32_t p = 0; p < g_s4.desc_page_count; ++p) {
            const size_t rem = static_cast<size_t>(g_s4.hdr.page_count) * sizeof(S4PageDesc) - static_cast<size_t>(p) * psz;
            const size_t n = rem < psz ? rem : psz;
            h = hash_mix(h, hash_bytes(g_s4.hdr.hash_key, static_cast<const uint8_t*>(kern::PageHeap::ptr(g_s4.desc_pages[p])), n));
        }
        for (uint32_t p = 0; p < g_s4.data_page_count; ++p) {
            const uint64_t rem = g_s4.hdr.payload_bytes - static_cast<uint64_t>(p) * psz;
            const size_t n = rem < psz ? static_cast<size_t>(rem) : psz;
            h = hash_mix(h, hash_bytes(g_s4.hdr.hash_key, static_cast<const uint8_t*>(kern::PageHeap::ptr(g_s4.data_pages[p])), n));
        }
        if (h != g_s4.hdr.header_hash) {
            klog_fmt_unlocked_kern("[kern] acpi s4: image checksum mismatch\n");
            g_s4.reset();
            return abi::kErrIo;
        }
        // Check free RAM headroom before clearing the disk header so a small-RAM rescue boot
        // does not destroy a valid hibernation image.
        g_pmm.drain_per_cpu_caches();
        const uint32_t nz_pages = g_s4.hdr.page_count >= g_s4.hdr.zero_page_count
                                      ? (g_s4.hdr.page_count - g_s4.hdr.zero_page_count) : g_s4.hdr.page_count;
        // The image stays until all of it is decompressed, with some 53 bytes of lists for each page.
        const uint32_t need = nz_pages + g_s4.hdr.page_count / 64u + 64u;
        if (g_pmm.free_for_programs() < need) {
            klog_fmt_unlocked_kern("[kern] acpi s4: insufficient RAM to restore (%u pages needed, %zu free)\n",
                                   need, g_pmm.free_for_programs());
            g_s4.reset();
            return abi::kErrNoMem;
        }
        klog_fmt_unlocked_kern("[kern] acpi s4: verified image (%u pages, %llu KiB), clearing header\n",
                               g_s4.hdr.page_count, static_cast<unsigned long long>((g_s4.hdr.payload_bytes + 1023u) / 1024u));
        g_s4.rphase = S4State::ResPhase::kInvalidateHeader;
    }

    if (g_s4.rphase == S4State::ResPhase::kInvalidateHeader) {
        if (g_s4.waiting_reply) {
            (void)s4_take_reply(t);
            g_s4.close_dev();
            if (g_s4.io_shm != 0) {
                shm_unref(g_s4.io_shm, 1u);
                g_s4.io_shm = 0;
            }
            g_s4.rphase = S4State::ResPhase::kExecuteRestore;
        } else {
            memset(kern::PageHeap::ptr(shm_page_pa(g_s4.io_shm, 0)), 0, psz);
            return s4_send_blk_io(t, abi::OpCode::kWrite, 0ULL, psz, true, should_resched);
        }
    }

    if (g_s4.rphase == S4State::ResPhase::kExecuteRestore) {
        if (!ensure_bsp_for_sleep(t, should_resched)) return abi::kErrAgain;
        const int32_t rc = s4_execute_restore();
        klog_fmt_unlocked_kern("[kern] acpi s4: restore failed (rc=%d), disk header cleared\n", static_cast<int>(rc));
        g_s4.reset();
        return rc == abi::kErrOk ? static_cast<int32_t>(write_len) : rc;
    }
    return abi::kErrInval;
}

} // namespace kern_int
