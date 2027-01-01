// Anonymous page swap subsystem backed by any writable service fd (e.g. /dev/blk*, swapfile)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "crypto/siphash.h"
#include "fs/volume.h"

namespace kern_int {

namespace {

constexpr uint64_t kSwapWaitFault   = 1u;
constexpr uint64_t kSwapWaitOff     = 2u;
constexpr uint64_t kSwapWaitReclaim = 3u;
constexpr uint64_t kSwapWaitOn      = 4u;
constexpr uint64_t kSwapWaitMem     = 5u;
constexpr size_t   kSwapEmergencyReserve = 32u;
constexpr uint32_t kMaxCopy = 1u << 18; // of one read or write while there is swap space
constexpr uint32_t kMaxSwapSlots  = 1u << 20; // up to 4 GiB (4 KiB pages) or 8 GiB (8 KiB pages)
constexpr uint32_t kLostSlot = ~0u; // of a page whose area went away: its owner faults on it
uint32_t g_swap_wait_ms = 30000;   // of a page-in from a detached area (kSwapWait)
uint32_t g_swap_gen = 0;           // of the last swapon: entries of another area never resolve

struct SwapArea {
    bool active = false;
    bool stopping = false;
    uint32_t svc_idx = 0;
    uint32_t svc_epoch = 0;
    uint32_t server_fid = 0;
    uint32_t owner_task_idx = kNoTask;
    FdEntry backed_fd{};
    bool backed_block = false; // by a block device (kServeBlock), which writes kIpcFlagWriteThrough past its cache
    uint32_t gen = 0;
    kern::ByteBuf label;

    uint32_t total_slots = 0;
    uint32_t used_slots = 0;
    uint32_t alloc_hint = 1u; // 1-based slot index
    kern::Vec<uint16_t> slot_refs; // index 0 unused; 1..total_slots
    // A keyed hash of each slot as it went out, checked when it comes in: what else wrote there is not loaded.
    kern::Vec<uint64_t> slot_hash;
    uint64_t hash_key[2] = {};
    uint64_t hash_errors = 0;

    // Dedicated kernel-owned 1-page SHM buffers granted to the backing server at swapon.
    uint32_t in_shm_id = 0;
    hal::PhysAddr in_shm_pa = 0;
    uint32_t out_shm_id = 0;
    hal::PhysAddr out_shm_pa = 0;

    // In-flight swap-in request.
    bool in_busy = false;
    bool in_for_swapoff = false;
    uint32_t in_req_id = 0;
    uint32_t in_vm_slot = kNoTask;
    hal::VirtAddr in_va = 0;
    uint32_t in_slot = 0;
    bool in_after_out = false; // a swap-in found no free page: ask again once the swap-out that runs has freed one

    // In-flight swap-out request.
    bool out_busy = false;
    uint32_t out_req_id = 0;
    uint32_t out_slot = 0;

    // Clock-hand scan state for page reclaim.
    uint32_t scan_task = 0;
    size_t scan_vma = 0;
    hal::VirtAddr scan_va = 0;

    // The call that runs: its process, ring and operands stay in memory.
    uint32_t call_slot = kNoTask;
    hal::VirtAddr call_ring = 0;
    abi::Sqe call{};

    // An area of a block device with a swap header outlives its server: detached, its slots stay until a successor
    // serves the same area (kSwapReattach). It is the same if the header has the same UUID and last page.
    bool has_identity = false;
    uint8_t identity[20] = {}; // swap header bytes 1028..1031 (last page) and 1036..1051 (UUID)
    bool detached = false;
    bool reattaching = false;
    uint64_t detached_at = 0;

    // Before swapon: the start of the area is read, it must not hold a file system without a swap header.
    bool probing = false;
    uint32_t probe_step = 0;
    uint32_t probe_slots = 0;
    uint64_t probe_bytes = 0;
    kern::ByteBuf probe_buf;
    bool search_skipped = false; // the last search for a page to write out left out a busy process, or had no room
    uint32_t probe_waiter_slot = kNoTask;
    bool probe_done = false;
    int32_t probe_err = abi::kErrOk;

    // swapoff waiter completion state.
    uint32_t swapoff_waiter_slot = kNoTask;
    bool swapoff_done = false;
    int32_t swapoff_err = abi::kErrOk;

    // Accounting.
    uint64_t pages_in = 0;
    uint64_t pages_out = 0;
    uint64_t io_errors = 0;
};

SwapArea g_swap;

bool swap_on() { return kHasSwap && g_swap.active; }

// The slot of the area that an entry has, kLostSlot if it is of another area or lost with one
uint32_t live_slot(const kern::SwapEntry& e) {
    return swap_on() && e.gen == g_swap.gen && e.slot >= 1u && e.slot <= g_swap.total_slots ? e.slot : kLostSlot;
}

// 0 without an entry at va
uint32_t slot_at(const kern::VmMap& vm, hal::VirtAddr va) {
    const size_t i = vm.swap_index(va);
    return i < vm.swaps.size() && vm.swaps[i].va == va ? live_slot(vm.swaps[i]) : 0u;
}

} // namespace

void phys_copy_page(hal::PhysAddr dst_pa, hal::PhysAddr src_pa, uint32_t page_sz) {
    g_hal->phys_write(dst_pa, kern::PageHeap::ptr(src_pa), page_sz);
}

namespace {

uint64_t page_hash(hal::PhysAddr pa) {
    return crypto::siphash<2, 4>(g_swap.hash_key, static_cast<const uint64_t*>(kern::PageHeap::ptr(pa)), g_boot->page_size / 8u);
}

// Calls fn(start, end, exact) for the memory a call may copy from or to, until it returns true. What an operand means
// depends on the call: any may be the address of a structure or a path (not exact), or a number, which does no harm.
template <typename Fn>
bool any_operand(const abi::Sqe& sqe, Fn fn) {
    const uint64_t page_sz = g_boot->page_size;
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    const auto range = [&](uint64_t at, uint64_t len, bool exact) {
        const uint64_t most = g_pmm.managed_pages() / 4u * page_sz;
        const uint64_t start = at & ~(page_sz - 1u), end = at + (len < most ? len : most);
        return at != 0 && end > at && end <= ~hal::VirtAddr{0} && fn(static_cast<hal::VirtAddr>(start), static_cast<hal::VirtAddr>(end), exact);
    };
    if ((sqe.flags & abi::kSqeFlagShm) == 0 && range(sqe.addr, op == abi::OpCode::kPoll ? sqe.len * uint64_t{sizeof(abi::PollFd)} : sqe.len, true)) return true;
    if ((op == abi::OpCode::kSpawn || op == abi::OpCode::kExec) && range(sqe.aux[0], sqe.aux[1], true)) return true;
    return range(sqe.addr, page_sz, false) || range(sqe.offset, page_sz, false) || range(sqe.aux[0], page_sz, false) ||
           range(sqe.aux[1], page_sz, false) || range(sqe.aux[2], page_sz, false);
}

bool page_of_call(const Task& p, hal::VirtAddr va, uint32_t page_sz) {
    if (p.slot != g_swap.call_slot) return false;
    if (va < g_swap.call_ring + sizeof(abi::IoRing) && g_swap.call_ring < va + page_sz) return true;
    return any_operand(g_swap.call, [&](hal::VirtAddr start, hal::VirtAddr end, bool) { return va >= start && va < end; });
}

ServiceEndpoint* swap_service() {
    if (!swap_on() || g_swap.svc_idx >= g_services.size()) return nullptr;
    ServiceEndpoint& svc = g_services[g_swap.svc_idx];
    if (!svc.active || svc.epoch != g_swap.svc_epoch) return nullptr;
    return &svc;
}

uint32_t swap_alloc_slot() {
    if (!swap_on() || g_swap.used_slots >= g_swap.total_slots) return 0;
    const uint32_t n = g_swap.total_slots;
    uint32_t idx = g_swap.alloc_hint;
    if (idx < 1u || idx > n) idx = 1u;
    for (uint32_t probed = 0; probed < n; ++probed) {
        if (g_swap.slot_refs[idx] == 0) {
            g_swap.slot_refs[idx] = 1u;
            ++g_swap.used_slots;
            g_swap.alloc_hint = (idx < n) ? (idx + 1u) : 1u;
            return idx;
        }
        idx = (idx < n) ? (idx + 1u) : 1u;
    }
    return 0;
}

bool enqueue_swap_io_at(abi::OpCode op, uint64_t offset, uint32_t shm_id, uint32_t& out_req_id) {
    ServiceEndpoint* svc = swap_service();
    if (!svc || !svc->room()) return false;
    const uint32_t page_sz = g_boot->page_size;
    abi::IpcMsg& msg = svc->at(svc->tail); // stamped: the kernel's own, client 0 without caps
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.op = static_cast<uint32_t>(op);
    msg.fid = g_swap.server_fid;
    msg.file_offset = offset;
    msg.len = page_sz;
    msg.shm_id = shm_id;
    msg.shm_offset = 0;
    if (op == abi::OpCode::kWrite) msg.reserved = abi::kIpcFlagWriteThrough; // acknowledged is on the device then
    ++svc->tail;
    trace(TraceEvent::SwapSubmit, UINT32_MAX, msg.req_id, g_swap.svc_idx, msg.op);
    wake_service_waiters(g_swap.svc_idx);
    out_req_id = msg.req_id;
    return true;
}

bool enqueue_swap_io(abi::OpCode op, uint32_t slot, uint32_t shm_id, uint32_t& out_req_id) {
    return enqueue_swap_io_at(op, static_cast<uint64_t>(slot) * g_boot->page_size, shm_id, out_req_id); // page 0 stays
}

bool task_is_swappable(const Task& p) {
    if (p.state == TaskState::kUnused || p.state == TaskState::kExited) return false;
    if (p.is_thread || p.exiting || p.ending) return false;
    if (p.aspace == hal::kInvalidAspace) return false;
    // The rule: nothing that swapping itself, or its reattach, depends on waits for a swapped-out page. So never init,
    // servers and drivers (no_swap, set at spawn), the backing server, or what holds kCapServer, which serving needs.
    return !p.no_swap && !p.is_server && (p.caps & kCapServer) == 0 && p.slot != g_swap.owner_task_idx;
}

bool page_is_ring_pinned(const Task& p, hal::VirtAddr page_va, uint32_t page_sz) {
    const hal::VirtAddr mask = ~static_cast<hal::VirtAddr>(page_sz - 1u);
    const auto entered = [&](const Task& th) {
        return (th.entered_ring_va != 0 && th.entered_ring_va < page_va + page_sz && page_va < th.entered_ring_va + sizeof(abi::IoRing)) ||
               (th.call_pin_va != 0 && th.call_pin_va < page_va + page_sz && page_va < th.call_pin_va + th.call_pin_len);
    };
    if ((p.pinned_ring_va != 0 && (p.pinned_ring_va & mask) == page_va) || entered(p)) return true;
    for (uint32_t at = p.thread_first; at != 0;) {
        const Task& th = g_tasks[at - 1u];
        at = th.thread_next;
        if ((th.pinned_ring_va != 0 && (th.pinned_ring_va & mask) == page_va) || entered(th)) return true;
    }
    return false;
}

void wake_fault_waiters(uint32_t vm_slot, hal::VirtAddr page_va, bool err, bool nomem = false) {
    for_waiters(WaitOn::kSwap, kSwapWaitFault, [&](Task& t) {
        if (process_of(&t).slot == vm_slot && t.swap_wait_va == page_va) {
            t.swap_wait_va = 0;
            t.swap_wait_err = err;
            t.swap_wait_nomem = nomem;
            if (!err && !nomem) t.swap_nomem_since = 0;
            t.set_state(TaskState::kRunnable);
            kick_idle_cpu_for(t.slot);
        }
        return true;
    });
}

void wake_swapoff_waiter(int32_t err) {
    g_swap.swapoff_err = err;
    g_swap.swapoff_done = true;
    for_waiters(WaitOn::kSwap, kSwapWaitOff, [&](Task& t) {
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

void wake_reclaim_waiters() {
    const auto wake = [](Task& t) {
        t.blocked_deadline = 0;
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    };
    for_waiters(WaitOn::kSwap, kSwapWaitReclaim, wake);
    for_waiters(WaitOn::kSwap, kSwapWaitMem, wake);
}

void swap_pump();

uint64_t wait_deadline() { return g_hal->timer_now() + uint64_t{g_swap_wait_ms} * g_boot->timer_freq_hz / 1000u; }

const char* swap_label() { return g_swap.label.size() ? g_swap.label.data() : "<swap>"; }

// The area goes away with pages in it: they are lost, and their owners fault on them.
// Returns the count of lost pages; callers log only after state teardown so g_kern_lock
// is never dropped mid-teardown.
size_t mark_swapped_lost() {
    size_t lost = 0;
    for (size_t i = 0; i < g_task_count; ++i) {
        Task& p = g_tasks[i];
        if (p.state == TaskState::kUnused || p.is_thread) continue;
        for (kern::SwapEntry& e : p.vm.swaps) {
            if (live_slot(e) == kLostSlot) continue;
            e.slot = kLostSlot;
            ++lost;
        }
    }
    return lost;
}

void swap_finish_teardown() {
    if (!swap_on()) return;
    char lbl[64]{};
    const char* src_lbl = swap_label();
    size_t li = 0;
    while (src_lbl[li] && li + 1u < sizeof(lbl)) {
        lbl[li] = src_lbl[li];
        ++li;
    }
    lbl[li] = '\0';

    // Before the area is off: then it has no server and no slots
    const bool had_svc = swap_service() != nullptr;
    const size_t lost = mark_swapped_lost();
    g_swap.active = false;
    g_swap.stopping = false;
    const FdEntry backed = g_swap.backed_fd;
    const uint32_t svc_idx = g_swap.svc_idx;
    const uint32_t server_fid = g_swap.server_fid;

    if (g_swap.in_shm_id != 0) {
        shm_unref(g_swap.in_shm_id, 1u);
        g_swap.in_shm_id = 0;
        g_swap.in_shm_pa = 0;
    }
    if (g_swap.out_shm_id != 0) {
        shm_unref(g_swap.out_shm_id, 1u);
        g_swap.out_shm_id = 0;
        g_swap.out_shm_pa = 0;
    }
    g_swap.slot_refs.release();
    g_swap.slot_hash.release();
    g_swap.label.release();
    g_swap.probe_buf.release();
    g_swap.probing = false;
    g_swap.has_identity = false;
    g_swap.detached = false;
    g_swap.reattaching = false;
    g_swap.svc_idx = 0;
    g_swap.svc_epoch = 0;
    g_swap.server_fid = 0;
    g_swap.owner_task_idx = kNoTask;
    g_swap.backed_fd = FdEntry{};
    g_swap.total_slots = 0;
    g_swap.used_slots = 0;
    g_swap.alloc_hint = 1u;
    g_swap.in_busy = false;
    g_swap.in_for_swapoff = false;
    g_swap.in_req_id = 0;
    g_swap.in_vm_slot = kNoTask;
    g_swap.in_va = 0;
    g_swap.in_slot = 0;
    g_swap.in_after_out = false;
    g_swap.out_busy = false;
    g_swap.out_req_id = 0;
    g_swap.out_slot = 0;

    if (backed.kind == FdKind::kService) {
        const bool last = release_open(backed);
        if (last && server_fid != 0 && had_svc) {
            (void)send_note(svc_idx, ServiceNote{abi::OpCode::kClose, 0, server_fid, 0, 0, 0});
        }
    }
    if (lost) {
        klog_fmt_unlocked_kern("[kern] swap: %s is gone, %u swapped-out pages are lost\n",
                               lbl, static_cast<unsigned>(lost));
    }
}

// The pages the check before swapon reads: the first one, and the one with the btrfs superblock
uint64_t probe_offset(uint32_t step) {
    const uint64_t page_sz = g_boot->page_size;
    return step == 0 ? 0 : btrfs::kSuperblockOffset / page_sz * page_sz;
}

void wake_on_waiters(int32_t err) {
    g_swap.probe_err = err;
    g_swap.probe_done = true;
    for_waiters(WaitOn::kSwap, kSwapWaitOn, [&](Task& t) {
        t.blocked_deadline = 0;
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

// Lets the server go, or the successor that was not the same area: the area stays (or is again) detached
void unbind_server(bool close) {
    if (g_swap.backed_fd.kind == FdKind::kService && release_open(g_swap.backed_fd) && close && g_swap.server_fid != 0 && swap_service())
        (void)send_note(g_swap.svc_idx, ServiceNote{abi::OpCode::kClose, 0, g_swap.server_fid, 0, 0, 0});
    if (g_swap.owner_task_idx != kNoTask) {
        shm_revoke(g_swap.owner_task_idx, g_swap.in_shm_id);
        shm_revoke(g_swap.owner_task_idx, g_swap.out_shm_id);
    }
    g_swap.backed_fd = FdEntry{};
    g_swap.svc_idx = ~0u;
    g_swap.server_fid = 0;
    g_swap.owner_task_idx = kNoTask;
}

unsigned detached_ms() { return static_cast<unsigned>((g_hal->timer_now() - g_swap.detached_at) * 1000u / g_boot->timer_freq_hz); }

void reattach_finish(int32_t err) {
    g_swap.probing = false;
    g_swap.reattaching = false;
    g_swap.in_busy = false; // a late reply of the check is not taken
    g_swap.in_req_id = 0;
    if (err != abi::kErrOk) {
        unbind_server(err == abi::kErrExists || err == abi::kErrTimedOut);
        if (err == abi::kErrExists)
            klog_fmt_unlocked_kern("[kern] swap: refused to reattach %s: its swap header has another UUID or size\n", swap_label());
        else
            klog_fmt_unlocked_kern("[kern] swap: reattach of %s failed (%d), it stays detached\n", swap_label(), static_cast<int>(err));
        wake_on_waiters(err);
        return;
    }
    g_swap.detached = false;
    for_waiters(WaitOn::kSwap, kSwapWaitFault, [&](Task& t) {
        t.blocked_deadline = 0;
        return true;
    });
    // The swap-out that was not confirmed goes first, its page is still in out_shm; reads of its slot wait for it
    const bool replay = g_swap.out_busy && g_swap.out_req_id == 0;
    if (replay && !enqueue_swap_io(abi::OpCode::kWrite, g_swap.out_slot, g_swap.out_shm_id, g_swap.out_req_id)) g_swap.out_req_id = 0;
    klog_fmt_unlocked_kern("[kern] swap: %s reattached after %u ms, %u pages in it, %u written again\n", swap_label(), detached_ms(),
                           static_cast<unsigned>(g_swap.used_slots), replay ? 1u : 0u);
    wake_on_waiters(abi::kErrOk);
    swap_pump();
}

void probe_finish(int32_t err) {
    if (g_swap.reattaching) {
        reattach_finish(err);
        return;
    }
    g_swap.probe_buf.release();
    g_swap.probing = false;
    if (err == abi::kErrOk) {
        g_swap.total_slots = g_swap.probe_slots;
        klog_fmt_unlocked_kern("[kern] swap: enabled %u KiB (%u pages) on %s\n",
                               static_cast<unsigned>((static_cast<uint64_t>(g_swap.total_slots) * g_boot->page_size) >> 10),
                               static_cast<unsigned>(g_swap.total_slots), g_swap.label.size() ? g_swap.label.data() : "<swap>");
    } else {
        swap_finish_teardown();
    }
    wake_on_waiters(err);
}

// The next read of the check, or its verdict once all are done. False if the service has no room for the read.
bool probe_next() {
    const uint64_t at = probe_offset(g_swap.probe_step);
    if (g_swap.probe_step == 0 || (g_swap.probe_step == 1 && !g_swap.reattaching && at != 0 && at < g_swap.probe_bytes)) {
        uint32_t req_id = 0;
        if (!enqueue_swap_io_at(abi::OpCode::kRead, at, g_swap.in_shm_id, req_id)) return false;
        g_swap.in_busy = true;
        g_swap.in_req_id = req_id;
        return true;
    }
    if (g_swap.reattaching) { // one page, compared where it is: memory may be what the area is missing for
        const auto* b = static_cast<const uint8_t*>(kern::PageHeap::ptr(g_swap.in_shm_pa));
        const bool same = volume::has_swap_header(b) &&
                          __builtin_memcmp(b + volume::kSwapLastPageOff, g_swap.identity, 4) == 0 &&
                          __builtin_memcmp(b + volume::kSwapUuidOff, g_swap.identity + 4, 16) == 0;
        probe_finish(same ? abi::kErrOk : abi::kErrExists);
        return true;
    }
    const auto* b = reinterpret_cast<const uint8_t*>(g_swap.probe_buf.data());
    const char* there = volume::swap_refusal(b);
    g_swap.has_identity = !there && volume::has_swap_header(b) && g_swap.backed_block; // swapfiles end with their server
    if (g_swap.has_identity) {
        __builtin_memcpy(g_swap.identity, b + volume::kSwapLastPageOff, 4);
        __builtin_memcpy(g_swap.identity + 4, b + volume::kSwapUuidOff, 16);
    }
    if (there) {
        klog_fmt_unlocked_kern("[kern] swap: %s has %s and no swap header, not swapping on it\n",
                               g_swap.label.size() ? g_swap.label.data() : "<swap>", there);
    }
    probe_finish(there ? abi::kErrExists : abi::kErrOk);
    return true;
}

void probe_reply(int32_t status) {
    g_swap.in_busy = false;
    g_swap.in_req_id = 0;
    if (status < 0) {
        probe_finish(status);
        return;
    }
    const uint64_t at = probe_offset(g_swap.probe_step);
    const uint64_t got = static_cast<uint64_t>(status) < g_boot->page_size ? static_cast<uint64_t>(status) : g_boot->page_size;
    const uint8_t* src = static_cast<const uint8_t*>(kern::PageHeap::ptr(g_swap.in_shm_pa));
    if (g_swap.reattaching && got < g_boot->page_size) {
        probe_finish(abi::kErrIo);
        return;
    }
    for (uint64_t i = 0; !g_swap.reattaching && i < got && at + i < volume::kProbeBytes; ++i) g_swap.probe_buf.data()[at + i] = static_cast<char>(src[i]);
    ++g_swap.probe_step;
    if (!probe_next()) probe_finish(abi::kErrBusy);
}

void swap_pump() {
    if (!swap_on() || g_swap.probing || g_swap.detached) return;

    // 1. Service any pending demand fault-ins first.
    if (g_swap.in_after_out && !g_swap.out_busy) g_swap.in_after_out = false;
    if (!g_swap.in_busy && !g_swap.in_after_out) {
        uint32_t target_vm = kNoTask;
        hal::VirtAddr target_va = 0;
        uint32_t target_slot = 0;
        for_waiters(WaitOn::kSwap, kSwapWaitFault, [&](Task& t) {
            Task& vt = process_of(&t);
            const uint32_t slot = slot_at(vt.vm, t.swap_wait_va);
            if (slot == 0 || slot == kLostSlot) {
                // Already paged in (or unmapped) by another thread, or of an area that went away
                t.swap_wait_va = 0;
                t.swap_wait_err = slot == kLostSlot;
                t.blocked_deadline = 0;
                t.set_state(TaskState::kRunnable);
                kick_idle_cpu_for(t.slot);
                return true;
            }
            // Wait if this slot is still being written out to disk.
            if (g_swap.out_busy && g_swap.out_slot == slot) return true;
            target_vm = vt.slot;
            target_va = t.swap_wait_va;
            target_slot = slot;
            return false;
        });
        if (target_slot != 0) {
            uint32_t req_id = 0;
            if (enqueue_swap_io(abi::OpCode::kRead, target_slot, g_swap.in_shm_id, req_id)) {
                g_swap.in_busy = true;
                g_swap.in_for_swapoff = false;
                g_swap.in_req_id = req_id;
                g_swap.in_vm_slot = target_vm;
                g_swap.in_va = target_va;
                g_swap.in_slot = target_slot;
                return;
            }
        }
    }

    // 2. If swapoff is in progress, proactively pull all remaining swapped pages back into RAM.
    if (g_swap.stopping && !g_swap.in_busy) {
        for (size_t i = 0; i < g_task_count; ++i) {
            Task& p = g_tasks[i];
            if (p.state == TaskState::kUnused || p.is_thread || p.vm.swaps.empty()) continue;
            for (size_t k = 0; k < p.vm.swaps.size(); ++k) {
                const kern::SwapEntry e = p.vm.swaps[k];
                if (live_slot(e) == kLostSlot || (g_swap.out_busy && g_swap.out_slot == e.slot)) continue;
                uint32_t req_id = 0;
                if (enqueue_swap_io(abi::OpCode::kRead, e.slot, g_swap.in_shm_id, req_id)) {
                    g_swap.in_busy = true;
                    g_swap.in_for_swapoff = true;
                    g_swap.in_req_id = req_id;
                    g_swap.in_vm_slot = p.slot;
                    g_swap.in_va = e.va;
                    g_swap.in_slot = e.slot;
                    return;
                }
                return; // service queue full; will retry when replies arrive
            }
        }
        if (g_swap.used_slots == 0 && !g_swap.in_busy && !g_swap.out_busy) {
            swap_finish_teardown();
            wake_swapoff_waiter(abi::kErrOk);
        }
    }
}

size_t swap_low_watermark() {
    const size_t total = g_pmm.managed_pages();
    size_t low = total / 16u;
    if (low < 64u) low = 64u;
    if (low > 512u) low = 512u;
    return low;
}

} // namespace

void swap_slot_retain(uint32_t slot) {
    if (!swap_on() || slot == 0 || slot > g_swap.total_slots) return;
    if (g_swap.slot_refs[slot] < 0xFFFFu) ++g_swap.slot_refs[slot];
}

void swap_slot_release(uint32_t slot) {
    if (!swap_on() || slot == 0 || slot > g_swap.total_slots) return;
    if (g_swap.slot_refs[slot] == 0 || g_swap.slot_refs[slot] == 0xFFFFu) return;
    if (--g_swap.slot_refs[slot] == 0) {
        if (g_swap.used_slots > 0) --g_swap.used_slots;
        if (slot < g_swap.alloc_hint) g_swap.alloc_hint = slot;
        // Fire-and-forget inline TRIM/discard so zram-srv (and SSD swap) immediately reclaim freed slots.
        if (g_swap.backed_block && !g_swap.detached && !g_swap.probing) {
            ServiceEndpoint* svc = swap_service();
            if (svc && svc->cap > svc->used() + 2u) {
                abi::IpcMsg& msg = svc->at(svc->tail); // stamped: the kernel's own
                msg = abi::IpcMsg{};
                msg.req_id = 0; // no waiter; server reply is ignored by wake_req_waiters
                msg.op = static_cast<uint32_t>(abi::OpCode::kWrite);
                msg.fid = g_swap.server_fid;
                msg.file_offset = abi::kBlkDiscard;
                msg.len = sizeof(abi::BlkDiscardRange);
                static_assert(sizeof(abi::BlkDiscardRange) <= sizeof(msg.data));
                const abi::BlkDiscardRange range{static_cast<uint64_t>(slot) * g_boot->page_size, g_boot->page_size};
                __builtin_memcpy(msg.data, &range, sizeof(range));
                ++svc->tail;
                wake_service_waiters(g_swap.svc_idx);
            }
        }
    }
}

void swap_drop_range(Task& p, hal::VirtAddr start_va, hal::VirtAddr end_va) {
    if (p.vm.swaps.empty() || start_va >= end_va) return;
    size_t i = p.vm.swap_index(start_va);
    while (i < p.vm.swaps.size() && p.vm.swaps[i].va < end_va) {
        if (live_slot(p.vm.swaps[i]) != kLostSlot) swap_slot_release(p.vm.swaps[i].slot);
        p.vm.swaps.erase(i);
    }
}

void swap_drop_all(Task& p) {
    for (const kern::SwapEntry& e : p.vm.swaps) {
        if (live_slot(e) != kLostSlot) swap_slot_release(e.slot);
    }
    p.vm.swaps.clear();
}

void swap_remap_range(Task& p, hal::VirtAddr old_va, hal::VirtAddr new_va, size_t old_bytes, size_t new_bytes) {
    auto& swaps = p.vm.swaps;
    if (swaps.empty()) return;
    const hal::VirtAddr old_end = old_va + old_bytes;
    const size_t keep_bytes = new_bytes < old_bytes ? new_bytes : old_bytes;
    const hal::VirtAddr keep_end = old_va + keep_bytes;

    // Drop any swapped pages in the truncated tail.
    if (keep_end < old_end) swap_drop_range(p, keep_end, old_end);
    if (old_va == new_va) return;

    // The entries are one run in the sorted list; three reversals move it past the entries between.
    const size_t first = p.vm.swap_index(old_va), last = p.vm.swap_index(keep_end), to = p.vm.swap_index(new_va);
    if (first == last) return;
    for (size_t i = first; i < last; ++i) swaps[i].va = new_va + (swaps[i].va - old_va);
    auto reverse = [&](size_t from, size_t end) {
        for (; from + 1u < end; ++from) {
            const kern::SwapEntry e = swaps[from];
            swaps[from] = swaps[--end], swaps[end] = e;
        }
    };
    const size_t lo = to < first ? to : first, mid = to < first ? first : last, hi = to < first ? last : to;
    if (mid >= hi) return;
    reverse(lo, mid);
    reverse(mid, hi);
    reverse(lo, hi);
}

bool swap_clone_vmas(Task& parent, Task& child) {
    if (parent.vm.swaps.empty()) return true;
    if (!child.vm.swaps.reserve(parent.vm.swaps.size())) return false;
    for (const kern::SwapEntry& e : parent.vm.swaps) {
        if (!child.vm.swaps.push_back(e)) {
            swap_drop_all(child);
            return false;
        }
        if (live_slot(e) != kLostSlot) swap_slot_retain(e.slot);
    }
    return true;
}

bool swap_try_reclaim_one(Task* locked_mm) {
    if (!swap_on() || g_swap.stopping || g_swap.out_busy || g_swap.detached) return false;
    if (g_swap.used_slots >= g_swap.total_slots) return false;
    if (!g_hal || !g_hal->aspace_query_page) return false;
    ServiceEndpoint* svc = swap_service();
    if (svc && !svc->room()) g_swap.search_skipped = true;
    if (!svc || !svc->room()) return false;
    if (g_task_count == 0) return false;

    const uint32_t page_sz = g_boot->page_size;
    for (size_t tstep = 0; tstep <= g_task_count; ++tstep) { // at last the first task again, for its pages before the hand
        const uint32_t tidx = static_cast<uint32_t>((g_swap.scan_task + tstep) % g_task_count);
        Task& p = g_tasks[tidx];
        if (!task_is_swappable(p) || p.debug != 0) continue;

        const bool own_lock = (&p != locked_mm);
        if (own_lock && !p.mm_lock.try_lock()) {
            g_swap.search_skipped = true;
            continue;
        }
        struct UnlockGuard {
            Task& task;
            bool held;
            ~UnlockGuard() {
                if (held) task.mm_lock.unlock();
            }
        } mm_guard{p, own_lock};

        if (p.vm.vmas.empty()) continue;

        const size_t vma_start = (tstep == 0 && g_swap.scan_vma < p.vm.vmas.size()) ? g_swap.scan_vma : 0u;
        for (size_t vi = vma_start; vi < p.vm.vmas.size(); ++vi) {
            const Vma& v = p.vm.vmas[vi];
            if (v.kind != VmaKind::kAnon || !v.has_mapped()) continue;
            if ((v.flags & (kPageFlagShared | hal::kMapExec)) != 0) continue;

            const hal::VirtAddr scan_lo = v.mapped_lo > v.start ? v.mapped_lo : v.start;
            const hal::VirtAddr scan_hi = v.mapped_hi < v.end ? v.mapped_hi : v.end;
            hal::VirtAddr va = (tstep == 0 && vi == vma_start && g_swap.scan_va >= scan_lo && g_swap.scan_va < scan_hi)
                                   ? g_swap.scan_va
                                   : scan_lo;
            for (; va < scan_hi; va += page_sz) {
                if (g_swap.in_busy && g_swap.in_vm_slot == p.slot && g_swap.in_va == va) continue;
                if (page_is_ring_pinned(p, va, page_sz) || page_of_call(p, va, page_sz)) continue;

                hal::PhysAddr pa = 0;
                uint32_t hw_flags = 0;
                if (!g_hal->aspace_query_page(p.aspace, va, &pa, &hw_flags) || pa == 0 ||
                    (hw_flags & hal::kMapProtNone) != 0) continue;
                if (g_pmm.ref_count(pa) != 1u) continue;

                // Reserve metadata before unmapping so we never lose a page on OOM.
                if (!p.vm.swaps.reserve(p.vm.swaps.size() + 1u)) return false;
                const uint32_t slot = swap_alloc_slot();
                if (slot == 0) return false;

                // Detach page from address space before copying so the task cannot dirty it.
                const bool unmapped = g_hal->aspace_map_page(p.aspace, va, 0, 0);
                if (unmapped) {
                    tlb_shootdown_broadcast(p.aspace);
                    phys_copy_page(g_swap.out_shm_pa, pa, page_sz);
                    g_swap.slot_hash[slot] = page_hash(g_swap.out_shm_pa);
                    (void)p.vm.swap_set(va, slot, g_swap.gen);
                    __atomic_fetch_add(&p.page_changes, 1u, __ATOMIC_RELAXED);
                }
                if (!unmapped) {
                    swap_slot_release(slot);
                    if ((hw_flags & hal::kMapHuge) != 0) {
                        const hal::VirtAddr huge_end = (va & ~static_cast<hal::VirtAddr>(kHugePageSize - 1u)) + kHugePageSize;
                        if (huge_end > va) va = huge_end - page_sz;
                    }
                    continue;
                }
                if (mm_guard.held) {
                    p.mm_lock.unlock();
                    mm_guard.held = false;
                }
                g_pmm.free_page(pa);

                uint32_t req_id = 0;
                if (!enqueue_swap_io(abi::OpCode::kWrite, slot, g_swap.out_shm_id, req_id)) {
                    // Should not happen because we checked svc->room() above.
                    ++g_swap.io_errors;
                    return true;
                }
                g_swap.out_busy = true;
                g_swap.out_req_id = req_id;
                g_swap.out_slot = slot;
                ++g_swap.pages_out;

                // Advance clock hand past this page.
                g_swap.scan_task = tidx;
                g_swap.scan_vma = vi;
                g_swap.scan_va = va + page_sz;
                return true;
            }
        }
        g_swap.scan_vma = 0;
        g_swap.scan_va = 0;
    }
    g_swap.scan_task = (g_swap.scan_task + 1u) % static_cast<uint32_t>(g_task_count);
    g_swap.scan_vma = 0;
    g_swap.scan_va = 0;
    return false;
}

void swap_maybe_reclaim(Task* locked_mm) {
    if (!swap_on() || g_swap.stopping || g_swap.out_busy || g_swap.detached) return;
    if (g_pmm.free_for_programs() >= swap_low_watermark()) return;
    (void)swap_try_reclaim_one(locked_mm);
}

bool swap_begin_fault_in(Task* t, hal::VirtAddr page_va) {
    if (!t || !swap_on() || slot_at(process_of(t).vm, page_va) == kLostSlot) return false;
    t->swap_wait_va = page_va;
    t->swap_wait_err = false;
    t->wait_on(WaitOn::kSwap, kSwapWaitFault);
    if (g_swap.detached) { // until a successor serves the area, or the deadline
        t->blocked_deadline = wait_deadline();
        note_task_deadline(*t, t->blocked_deadline);
    }
    swap_pump();
    return true;
}

// Servers never wait for memory, as others wait for them, nor does a process without swap.
bool swap_may_wait(const Task& process) {
    return !process.no_swap && !process.is_server && (process.caps & kCapServer) == 0 && process.slot != g_swap.owner_task_idx;
}

// no_page: an allocation for it failed already, also above the emergency reserve (the allocator keeps reserves of its own)
bool swap_should_throttle(const Task* t, bool no_page) {
    if (!t || !swap_on() || g_swap.stopping || g_swap.detached) return false;
    if (g_swap.used_slots >= g_swap.total_slots && !g_swap.out_busy) return false;
    if (!swap_may_wait(process_of(t))) return false;
    return no_page || g_pmm.free_for_programs() < kSwapEmergencyReserve;
}

// Pages freed by an exit wake nobody: looks again in 10 ms.
static void wait_for_memory(Task* t) {
    t->wait_on(WaitOn::kSwap, kSwapWaitMem);
    t->blocked_deadline = g_hal->timer_now() + g_boot->timer_freq_hz / 100u;
    note_task_deadline(*t, t->blocked_deadline);
}

// Waits hold g_kern_lock only (fault entry, or ring dispatch between two calls), which schedule_next() gives up: the
// reply of the swap-out from the backing server takes that lock. No wait while a copy runs (swap_copy_missed()).
bool swap_wait_reclaim(Task* t) {
    if (!t || !swap_on() || g_swap.stopping || g_swap.detached) return false;
    g_swap.search_skipped = false;
    if (!g_swap.out_busy && swap_try_reclaim_one()) return false; // reclaimed synchronously; retry immediately
    if (!g_swap.out_busy) {
        if (g_swap.search_skipped) wait_for_memory(t);
        return g_swap.search_skipped; // else nothing swappable is left
    }
    t->wait_on(WaitOn::kSwap, kSwapWaitReclaim);
    wake_service_waiters(g_swap.svc_idx);
    return true;
}

void swap_leave_call() { g_swap.call_slot = kNoTask; }

// Before a call: brings in the pages it copies from or to, as the kernel cannot wait for them in a copy. True if the
// task waits for one, the call is made again then.
bool swap_await_operands(Task* t, hal::VirtAddr ring, abi::Sqe& sqe) {
    t->copy_miss = t->swap_wait_err ? CopyMiss::kLost : CopyMiss::kNone;
    t->swap_wait_err = false;
    if (t->swap_wait_nomem && static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kSigReturn) {
        t->swap_wait_nomem = false;
        // As a fault: no errno, which several calls give another meaning (EMFILE, ENOSPC)
        if (!swap_wait_page_memory(t) && begin_exit(process_of(t), kExitNoMemory, abi::kSigKill))
            log_process("no free page: killing task #", 0, *t);
        return true;
    }
    t->swap_wait_nomem = false;
    if (process_of(t).vm.program != 0 && (sqe.flags & abi::kSqeFlagShm) == 0 && static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kSigReturn &&
        t->copy_miss != CopyMiss::kLost && program_await_operand(t, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) return true;
    if (!swap_on() || !g_hal->aspace_query_page) return false;
    swap_leave_call();
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    if ((op == abi::OpCode::kRead || op == abi::OpCode::kWrite) && (sqe.flags & abi::kSqeFlagShm) == 0 && sqe.len > kMaxCopy) sqe.len = kMaxCopy;
    const kern::VmMap& vm = process_of(t).vm;
    const uint32_t page_sz = g_boot->page_size;
    // Nobody makes a kSigReturn again.
    const bool waits = op != abi::OpCode::kSigReturn && t->copy_miss != CopyMiss::kLost;
    if (waits && g_pmm.free_for_programs() < swap_low_watermark() && any_operand(sqe, [&](hal::VirtAddr start, hal::VirtAddr end, bool exact) {
            for (hal::VirtAddr va = start; exact && va < end; va += page_sz) {
                hal::PhysAddr pa = 0;
                uint32_t flags = 0;
                const bool there = g_hal->aspace_query_page(t->aspace, va, &pa, &flags) && pa != 0;
                if (slot_at(vm, va) != 0 || (there && (op != abi::OpCode::kRead || (flags & hal::kMapWrite) != 0))) continue;
                const PageFault res = fault_user_page(t, va, op == abi::OpCode::kRead);
                if (res == PageFault::kResolved) __atomic_fetch_add(&process_of(t).page_changes, 1u, __ATOMIC_RELAXED);
                if (res == PageFault::kSwapReclaim && swap_wait_reclaim(t)) return true;
            }
            return false;
        })) return true;
    if (waits && !vm.swaps.empty() && any_operand(sqe, [&](hal::VirtAddr start, hal::VirtAddr end, bool exact) {
            // The page after an address of unknown length is worth a read, but no wait for a successor of the area:
            // a copy that needs it makes the call again
            if (!exact && g_swap.detached) end = start + page_sz;
            const size_t i = vm.swap_index(start);
            return i < vm.swaps.size() && vm.swaps[i].va < end && swap_begin_fault_in(t, vm.swaps[i].va);
        })) return true;
    g_swap.call_slot = process_of(t).slot;
    g_swap.call_ring = ring;
    g_swap.call = sqe;
    return false;
}

// A copy found a page missing that swap_await_operands() does not know of, or no memory. True if the call can wait:
// it fails now, and swap_repeat_call() waits after it, with no lock but g_kern_lock.
bool swap_copy_missed(Task* t, hal::VirtAddr page_va, PageFault why) {
    if (why == PageFault::kFileIn && t->copy_miss != CopyMiss::kLost) { // fault_user_page() has set file_wait
        t->copy_miss = CopyMiss::kFilePage;
        return true;
    }
    if (t->copy_miss == CopyMiss::kLost || (why != PageFault::kSwapIn && !(why == PageFault::kNoPage && swap_should_throttle(t, true)))) return false;
    t->copy_miss = why == PageFault::kSwapIn ? CopyMiss::kSwappedOut : CopyMiss::kNoPage;
    t->swap_wait_va = page_va;
    return true;
}

// After a call that failed: true if it has to be made again, once its page is there.
bool swap_repeat_call(Task* t, int32_t& result) {
    const CopyMiss miss = t->copy_miss;
    t->copy_miss = CopyMiss::kNone;
    if (miss == CopyMiss::kNone || result >= 0 || result == abi::kErrAgain) return false;
    if (miss == CopyMiss::kLost) {
        if (result == abi::kErrPerm) result = abi::kErrIo;
        return false;
    }
    swap_leave_call();
    if (miss == CopyMiss::kFilePage) {
        if (program_wait(t)) return true;
        result = abi::kErrIo;
        program_end_start(t);
        end_hold(*t);
        return false;
    }
    const bool again = miss == CopyMiss::kSwappedOut ? swap_begin_fault_in(t, t->swap_wait_va) : swap_wait_reclaim(t) || g_pmm.free_for_programs() != 0;
    if (!again) end_hold(*t); // a kFilePosition set kept it for the repeat
    return again;
}

// For a call that failed for want of free pages: true if swapping frees one, now or once the task has waited.
bool swap_wait_for_memory(Task* t) {
    const uint64_t before = g_swap.pages_out;
    swap_leave_call();
    return swap_wait_reclaim(t) || g_swap.pages_out != before;
}

// A page-in found no free page: the task waits for a swap-out, or a while, and pages in again. False once it waited
// g_swap_wait_ms since the first such page-in; the slot stays until the task ends.
bool swap_wait_page_memory(Task* t) {
    const uint64_t now = g_hal->timer_now(), hz = g_boot->timer_freq_hz;
    if (t->swap_nomem_since == 0) {
        t->swap_nomem_since = now;
        klog_fmt_unlocked_kern("[kern] swap: no free page for a page-in of task #%u, it waits up to %u ms\n",
                               static_cast<unsigned>(t->id), static_cast<unsigned>(g_swap_wait_ms));
    } else if (now - t->swap_nomem_since >= uint64_t{g_swap_wait_ms} * hz / 1000u) {
        t->swap_nomem_since = 0;
        return false;
    }
    swap_leave_call();
    if (swap_wait_reclaim(t)) return true;
    wait_for_memory(t);
    return true;
}

bool swap_handle_reply(uint32_t req_id, int32_t status, uint32_t caller_owner) {
    if (!swap_on() || req_id == 0) return false;
    if (caller_owner != kReqOwnerAny && caller_owner != g_swap.owner_task_idx) return false;
    if (g_swap.probing) {
        if (!g_swap.in_busy || req_id != g_swap.in_req_id) return false;
        trace(TraceEvent::SwapComplete, UINT32_MAX, req_id, status);
        probe_reply(status);
        return true;
    }

    const uint32_t page_sz = g_boot->page_size;

    if (g_swap.out_busy && req_id == g_swap.out_req_id) {
        trace(TraceEvent::SwapComplete, UINT32_MAX, req_id, status);
        if (status != static_cast<int32_t>(page_sz)) ++g_swap.io_errors;
        g_swap.out_busy = false;
        g_swap.out_req_id = 0;
        g_swap.out_slot = 0;
        swap_pump();
        if (!g_swap.stopping && g_pmm.free_for_programs() < swap_low_watermark()) {
            (void)swap_try_reclaim_one();
        }
        wake_reclaim_waiters();
        return true;
    }

    if (g_swap.in_busy && req_id == g_swap.in_req_id) {
        trace(TraceEvent::SwapComplete, UINT32_MAX, req_id, status);
        const uint32_t vm_slot = g_swap.in_vm_slot;
        const hal::VirtAddr va = g_swap.in_va;
        const uint32_t slot = g_swap.in_slot;
        const bool for_swapoff = g_swap.in_for_swapoff;

        g_swap.in_busy = false;
        g_swap.in_for_swapoff = false;
        g_swap.in_req_id = 0;
        g_swap.in_vm_slot = kNoTask;
        g_swap.in_va = 0;
        g_swap.in_slot = 0;

        bool ok = (status == static_cast<int32_t>(page_sz)), nomem = false;
        int32_t err_code = ok ? abi::kErrOk : abi::kErrIo;
        if (!ok) ++g_swap.io_errors;
        if (ok && page_hash(g_swap.in_shm_pa) != g_swap.slot_hash[slot]) { // the page is lost, its owner faults
            ok = false;
            err_code = abi::kErrIo;
            ++g_swap.io_errors;
            ++g_swap.hash_errors;
            klog_fmt_unlocked_kern("[kern] swap: slot %u of %s is not what went out, the page of task #%u at 0x%llx is lost\n",
                                   static_cast<unsigned>(slot), g_swap.label.size() ? g_swap.label.data() : "<swap>",
                                   vm_slot < g_task_count ? static_cast<unsigned>(g_tasks[vm_slot].id) : 0u,
                                   static_cast<unsigned long long>(va));
        }

        if (ok && vm_slot < g_task_count) {
            Task& vt = g_tasks[vm_slot];
            if (vt.state != TaskState::kUnused && !vt.ending && !vt.exiting &&
                vt.aspace != hal::kInvalidAspace && slot_at(vt.vm, va) == slot) {
                const Vma* v = vt.vm.find(va);
                if (v != nullptr) {
                    hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kUser);
                    if (pa == 0 && !g_swap.stopping) {
                        (void)swap_try_reclaim_one();
                        pa = g_pmm.alloc_page(kern::PageUse::kUser);
                    }
                    if (pa == 0 && g_swap.out_busy && !for_swapoff) {
                        g_swap.in_after_out = true; // the task waits on
                        return true;
                    }
                    if (pa == 0) {
                        ok = false;
                        nomem = true;
                        err_code = abi::kErrNoMem;
                    } else {
                        phys_copy_page(pa, g_swap.in_shm_pa, page_sz);
                        kern::SpinLockGuard mm_guard(vt.mm_lock);
                        Vma* vm_entry = vt.vm.find(va);
                        const uint32_t orig_flags = vm_entry
                            ? static_cast<uint32_t>(vm_entry->flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec))
                            : 0u;
                        const uint32_t eff_flags = orig_flags
                            ? orig_flags
                            : (g_hal->prot_none_supported ? hal::kMapProtNone : 0u);
                        if (vm_entry && eff_flags != 0u && map_filled_page(vt.aspace, va, pa, eff_flags)) {
                            vm_entry->note_mapped(va, va + page_sz);
                            (void)vt.vm.swap_erase(va);
                            swap_slot_release(slot);
                            __atomic_fetch_add(&vt.page_changes, 1u, __ATOMIC_RELAXED);
                            ++g_swap.pages_in;
                        } else {
                            g_pmm.free_page(pa);
                            ok = false;
                            nomem = true;
                            err_code = abi::kErrNoMem;
                        }
                    }
                }
            }
        }

        wake_fault_waiters(vm_slot, va, !ok && !nomem, nomem); // no free page is no loss: the slot stays

        if (for_swapoff && !ok) {
            // Cannot pull all pages back in (e.g. out of RAM or I/O error): abort swapoff.
            g_swap.stopping = false;
            wake_swapoff_waiter(err_code);
        } else {
            swap_pump();
        }
        return true;
    }

    return false;
}

void swap_on_service_close(uint32_t svc_idx) {
    if (!swap_on() || g_swap.svc_idx != svc_idx) return;
    if (g_swap.probing) { // a successor that ends during the check leaves the area detached
        probe_finish(g_swap.reattaching ? abi::kErrReset : abi::kErrIo);
        return;
    }
    if (g_swap.has_identity) {
        // Detached: the slots stay for a successor. The read in flight is asked again then; the write in flight
        // (out_req_id 0) too, its page is still in out_shm. What was confirmed is on the device (kIpcFlagWriteThrough).
        unbind_server(false);
        g_swap.detached = true;
        g_swap.detached_at = g_hal->timer_now();
        g_swap.in_busy = g_swap.in_after_out = false;
        g_swap.in_req_id = 0;
        g_swap.out_req_id = 0;
        if (g_swap.stopping) {
            g_swap.stopping = false;
            wake_swapoff_waiter(abi::kErrIo);
        }
        const uint64_t at = wait_deadline();
        for_waiters(WaitOn::kSwap, kSwapWaitFault, [&](Task& t) {
            t.blocked_deadline = at;
            note_task_deadline(t, at);
            return true;
        });
        wake_reclaim_waiters();
        klog_fmt_unlocked_kern("[kern] swap: %s detached, its server ended; %u pages wait for a successor, page-ins up to %u ms\n",
                               swap_label(), static_cast<unsigned>(g_swap.used_slots), static_cast<unsigned>(g_swap_wait_ms));
        return;
    }
    // Backing service died unexpectedly: fail all waiting tasks and tear down swap state.
    for_waiters(WaitOn::kSwap, kSwapWaitFault, [&](Task& t) {
        t.swap_wait_va = 0;
        t.swap_wait_err = true;
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
    const bool was_stopping = g_swap.stopping;
    wake_reclaim_waiters();
    swap_finish_teardown();
    if (was_stopping) wake_swapoff_waiter(abi::kErrIo);
}

// From expire_deadlines(): a page-in from the detached area waited too long, the task faults (a copy: kErrIo)
bool swap_deadline_over(Task& t) {
    if (t.wait_kind == WaitOn::kSwap && t.wait_id == kSwapWaitOn && g_swap.reattaching && g_swap.probe_waiter_slot == t.slot) {
        klog_fmt_unlocked_kern("[kern] swap: the new server of %s did not answer in %u ms\n", swap_label(),
                               static_cast<unsigned>(g_swap_wait_ms));
        t.blocked_deadline = 0;
        reattach_finish(abi::kErrTimedOut); // wakes the caller with it
        return true;
    }
    if (t.wait_kind == WaitOn::kSwap && t.wait_id == kSwapWaitMem) {
        t.blocked_deadline = 0;
        t.set_state(TaskState::kRunnable);
        return true;
    }
    if (t.wait_kind != WaitOn::kSwap || t.wait_id != kSwapWaitFault) return false;
    klog_fmt_unlocked_kern("[kern] swap: task #%u waited %u ms for a page of the detached %s, it faults\n", static_cast<unsigned>(t.id),
                           static_cast<unsigned>(g_swap_wait_ms), swap_label());
    t.swap_wait_va = 0;
    t.swap_wait_err = true;
    t.blocked_deadline = 0;
    t.set_state(TaskState::kRunnable);
    return true;
}

bool swap_out_running() { return swap_on() && g_swap.out_busy; }

bool swap_has_pending_io() {
    return swap_on() && (g_swap.in_busy || g_swap.out_busy);
}

size_t swap_free_slots() {
    if (!swap_on() || g_swap.stopping || g_swap.detached || g_swap.total_slots <= g_swap.used_slots) return 0u;
    return static_cast<size_t>(g_swap.total_slots - g_swap.used_slots);
}

int32_t handle_swap(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if constexpr (!kHasSwap) return abi::kErrNotImpl;
    if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;

    if (sqe.op_flags == abi::kSwapOn) {
        if (g_hal->flat_memory) return abi::kErrNotImpl; // a page has to come back to its frame
        if (g_swap.probe_done && g_swap.probe_waiter_slot == t->slot) {
            const int32_t rc = g_swap.probe_err;
            g_swap.probe_done = false;
            g_swap.probe_waiter_slot = kNoTask;
            g_swap.probe_err = abi::kErrOk;
            return rc;
        }
        if (swap_on()) return abi::kErrBusy;
        if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
        FdEntry& fd = process_of(t).fds[sqe.handle];
        if (fd.kind != FdKind::kService || (fd.flags & abi::kOpenWrite) == 0) return abi::kErrInval;
        ServiceEndpoint* svc = service_of(fd);
        if (!svc || !svc->active) return abi::kErrInval;
        if (svc->block && (fd.flags & abi::kOpenExclusive) == 0) return abi::kErrBusy; // no mount or mkfs beside it

        const uint32_t page_sz = g_boot->page_size;
        const uint64_t bytes = sqe.offset;
        const uint64_t pages = bytes / page_sz;
        const uint64_t slots64 = pages > 0 ? pages - 1u : 0u; // the first page stays as it is
        if (slots64 < 2u || slots64 > kMaxSwapSlots) return abi::kErrInval;
        const uint32_t total_slots = static_cast<uint32_t>(slots64);

        kern::ByteBuf label{};
        if (sqe.addr != 0 && sqe.len != 0) {
            const int32_t rc = copy_path_arg(label, sqe.addr, sqe.len);
            if (rc != abi::kErrOk) return rc;
        } else {
            (void)label.assign(svc->path.data(), svc->path.size());
        }

        if (!g_swap.slot_refs.reserve(total_slots + 1u)) {
            label.release();
            return abi::kErrNoMem;
        }
        g_swap.slot_refs.clear();
        for (uint32_t i = 0; i <= total_slots; ++i) g_swap.slot_refs.push_back(0u);
        if (!g_swap.slot_hash.reserve(total_slots + 1u)) {
            g_swap.slot_refs.release();
            label.release();
            return abi::kErrNoMem;
        }
        g_swap.slot_hash.clear();
        for (uint32_t i = 0; i <= total_slots; ++i) g_swap.slot_hash.push_back(0u);
        random_bytes(reinterpret_cast<uint8_t*>(g_swap.hash_key), sizeof(g_swap.hash_key));

        SlotList allow;
        (void)allow.add(svc->owner_task_idx);
        const uint32_t in_shm = shm_alloc(1u, 0, allow);
        const uint32_t out_shm = in_shm ? shm_alloc(1u, 0, allow) : 0u;
        if (in_shm == 0 || out_shm == 0) {
            if (in_shm != 0) shm_unref(in_shm, 1u);
            if (out_shm != 0) shm_unref(out_shm, 1u);
            g_swap.slot_refs.release();
            g_swap.slot_hash.release();
            label.release();
            return abi::kErrNoMem;
        }

        if (!retain_open(fd)) {
            shm_unref(in_shm, 1u);
            shm_unref(out_shm, 1u);
            g_swap.slot_refs.release();
            g_swap.slot_hash.release();
            label.release();
            return abi::kErrNoMem;
        }

        g_swap.active = true;
        g_swap.stopping = false;
        g_swap.svc_idx = fd.service_idx;
        g_swap.svc_epoch = svc->epoch;
        g_swap.server_fid = fd.server_fid;
        g_swap.owner_task_idx = svc->owner_task_idx;
        g_swap.backed_fd = fd;
        g_swap.backed_block = svc->block;
        g_swap.gen = ++g_swap_gen;
        g_swap.detached = g_swap.reattaching = g_swap.has_identity = false;
        g_swap.label.release();
        (void)g_swap.label.assign(label.data(), label.size());
        label.release();

        g_swap.total_slots = 0; // until the check has read the start of the area
        g_swap.probe_slots = total_slots;
        g_swap.probe_bytes = bytes;
        g_swap.probe_step = 0;
        g_swap.used_slots = 0;
        g_swap.alloc_hint = 1u;
        g_swap.in_shm_id = in_shm;
        g_swap.in_shm_pa = shm_page_pa(in_shm, 0);
        g_swap.out_shm_id = out_shm;
        g_swap.out_shm_pa = shm_page_pa(out_shm, 0);
        g_swap.in_busy = false;
        g_swap.in_for_swapoff = false;
        g_swap.out_busy = false;
        g_swap.scan_task = 0;
        g_swap.scan_vma = 0;
        g_swap.scan_va = 0;
        g_swap.swapoff_waiter_slot = kNoTask;
        g_swap.swapoff_done = false;
        g_swap.swapoff_err = abi::kErrOk;

        if (!g_swap.probe_buf.reserve(volume::kProbeBytes)) {
            swap_finish_teardown();
            return abi::kErrNoMem;
        }
        g_swap.probe_buf.set_size(volume::kProbeBytes);
        for (size_t i = 0; i < volume::kProbeBytes; ++i) g_swap.probe_buf.data()[i] = 0;
        g_swap.probing = true;
        g_swap.probe_waiter_slot = t->slot;
        g_swap.probe_done = false;
        g_swap.probe_err = abi::kErrOk;
        if (!probe_next()) {
            swap_finish_teardown();
            return abi::kErrBusy;
        }
        t->wait_on(WaitOn::kSwap, kSwapWaitOn);
        *should_resched = true;
        return abi::kErrAgain;
    }

    if (sqe.op_flags == abi::kSwapWait) {
        if (sqe.handle < 100u || sqe.handle > 3600000u) return abi::kErrInval;
        g_swap_wait_ms = sqe.handle;
        klog_fmt_unlocked_kern("[kern] swap: page-ins of a detached area wait up to %u ms\n", static_cast<unsigned>(g_swap_wait_ms));
        return abi::kErrOk;
    }

    if (sqe.op_flags == abi::kSwapReattach) {
        if (g_swap.probe_done && g_swap.probe_waiter_slot == t->slot) {
            const int32_t rc = g_swap.probe_err;
            g_swap.probe_done = false;
            g_swap.probe_waiter_slot = kNoTask;
            g_swap.probe_err = abi::kErrOk;
            return rc;
        }
        if (!swap_on() || !g_swap.detached) return abi::kErrInval;
        if (g_swap.reattaching) return abi::kErrBusy;
        if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
        FdEntry& fd = process_of(t).fds[sqe.handle];
        if (fd.kind != FdKind::kService || (fd.flags & abi::kOpenWrite) == 0 || (fd.flags & abi::kOpenExclusive) == 0) return abi::kErrInval;
        ServiceEndpoint* svc = service_of(fd);
        if (!svc || !svc->active || !svc->block) return abi::kErrInval;
        if (sqe.offset != 0 && sqe.offset < g_swap.probe_bytes) {
            klog_fmt_unlocked_kern("[kern] swap: refused to reattach %s: the device is smaller than the area\n", swap_label());
            return abi::kErrExists;
        }
        if (!retain_open(fd)) return abi::kErrNoMem;
        g_swap.svc_idx = fd.service_idx;
        g_swap.svc_epoch = svc->epoch;
        g_swap.server_fid = fd.server_fid;
        g_swap.owner_task_idx = svc->owner_task_idx;
        g_swap.backed_fd = fd;
        shm_grant(g_swap.owner_task_idx, g_swap.in_shm_id);
        shm_grant(g_swap.owner_task_idx, g_swap.out_shm_id);
        g_swap.probe_step = 0;
        g_swap.probing = g_swap.reattaching = true;
        g_swap.probe_waiter_slot = t->slot;
        g_swap.probe_done = false;
        g_swap.probe_err = abi::kErrOk;
        if (!probe_next()) {
            g_swap.probing = g_swap.reattaching = false;
            unbind_server(true);
            return abi::kErrBusy;
        }
        t->wait_on(WaitOn::kSwap, kSwapWaitOn);
        t->blocked_deadline = wait_deadline(); // a successor that does not answer does not hold the caller (init)
        note_task_deadline(*t, t->blocked_deadline);
        *should_resched = true;
        return abi::kErrAgain;
    }

    if (sqe.op_flags == abi::kSwapOff) {
        if (g_swap.swapoff_done && g_swap.swapoff_waiter_slot == t->slot) {
            const int32_t rc = g_swap.swapoff_err;
            g_swap.swapoff_done = false;
            g_swap.swapoff_waiter_slot = kNoTask;
            g_swap.swapoff_err = abi::kErrOk;
            return rc;
        }
        if (!swap_on()) return abi::kErrNoEnt;
        if (g_swap.probing || (g_swap.stopping && g_swap.swapoff_waiter_slot != t->slot)) return abi::kErrBusy;
        if (g_swap.detached) { // no server to bring the pages in: they are lost
            if (g_swap.reattaching) return abi::kErrBusy;
            klog_fmt_unlocked_kern("[kern] swap: %s dropped while detached\n", swap_label());
            for_waiters(WaitOn::kSwap, kSwapWaitFault, [&](Task& w) {
                w.swap_wait_va = 0;
                w.swap_wait_err = true;
                w.blocked_deadline = 0;
                w.set_state(TaskState::kRunnable);
                kick_idle_cpu_for(w.slot);
                return true;
            });
            swap_finish_teardown();
            return abi::kErrOk;
        }

        g_swap.stopping = true;
        g_swap.swapoff_waiter_slot = t->slot;
        g_swap.swapoff_done = false;
        g_swap.swapoff_err = abi::kErrOk;
        swap_pump();
        if (!swap_on()) {
            const int32_t rc = g_swap.swapoff_err;
            g_swap.swapoff_done = false;
            g_swap.swapoff_waiter_slot = kNoTask;
            g_swap.swapoff_err = abi::kErrOk;
            return rc;
        }
        t->wait_on(WaitOn::kSwap, kSwapWaitOff);
        *should_resched = true;
        return abi::kErrAgain;
    }

    return abi::kErrInval;
}

void swap_format_swaps(kern::String& out) {
    out += "Device\tSizeKiB\tUsedKiB\tPagesIn\tPagesOut\tErrors\tState\n";
    if (!swap_on() || g_swap.probing) return;
    const uint64_t psz = g_boot->page_size;
    const uint64_t size_kib = (static_cast<uint64_t>(g_swap.total_slots) * psz) >> 10;
    const uint64_t used_kib = (static_cast<uint64_t>(g_swap.used_slots) * psz) >> 10;
    out.fmt("%s\t%llu\t%llu\t%llu\t%llu\t%llu\t%s\n",
            g_swap.label.size() ? g_swap.label.data() : "<swap>",
            static_cast<unsigned long long>(size_kib),
            static_cast<unsigned long long>(used_kib),
            static_cast<unsigned long long>(g_swap.pages_in),
            static_cast<unsigned long long>(g_swap.pages_out),
            static_cast<unsigned long long>(g_swap.io_errors), g_swap.reattaching ? "reattaching" : g_swap.detached ? "detached" : "active");
}

void swap_format_meminfo(kern::String& out) {
    const uint32_t total = swap_on() ? g_swap.total_slots : 0u;
    const uint32_t free_slots = (swap_on() && g_swap.total_slots >= g_swap.used_slots)
                                    ? (g_swap.total_slots - g_swap.used_slots)
                                    : 0u;
    const uint32_t units = g_boot->page_size / 4096u; // as the other pages of that file
    out.fmt(" swap_total=%u swap_free=%u swap_in=%llu swap_out=%llu",
            total * units, free_slots * units,
            static_cast<unsigned long long>(g_swap.pages_in),
            static_cast<unsigned long long>(g_swap.pages_out));
}

} // namespace kern_int
