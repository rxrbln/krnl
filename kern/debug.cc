// Microkernel: User-space debugging and fault reporting
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

namespace kern_int {


hal::VirtAddr task_pc(const Task& t) {
    hal::CtxReg r{};
    for (uint32_t i = 0; g_hal->ctx_reg(&t.ctx, i, r); ++i)
        if (r.role == hal::RegRole::kPc) return r.value;
    return 0;
}

bool off_all_cpus(Task& p) {
    bool off = p.running_on_cpu == -1;
    for_threads(p, [&](const Task& th) { off = off && th.running_on_cpu == -1; });
    return off;
}

// The thread of a debugged process with something to report, the leader for a stop.
Task* debug_pending(Task& p) {
    Task* found = p.debug_event.kind != 0 ? &p : nullptr;
    for_threads(p, [&](Task& th) { if (!found && th.debug_event.kind != 0) found = &th; });
    return !found && g_debug_targets[p.debug - 1u].stopping ? &p : found;
}

void wake_debugger(uint32_t pid) {
    for_waiters(WaitOn::kDebug, pid, [](Task& t) {
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

// Once the last thread has left its CPU the debugger gets to know, see task_left_cpu().
void debug_stop(Task& p) {
    auto stop = [](Task& th) {
        th.set_stop(kStopDebug, true);
        interrupt_task(th);
    };
    stop(p);
    for_threads(p, stop);
    if (off_all_cpus(p)) wake_debugger(g_debug_targets[p.debug - 1u].debugger);
}

// Stops the process of t and leaves the event for its debugger; false without one.
bool debug_report(Task& t, abi::DebugEventKind kind, uint32_t code, hal::VirtAddr addr) {
    Task& p = process_of(&t);
    if (p.debug == 0 || p.exiting) return false;
    t.debug_event = {p.pid, t.id, kind, code, task_pc(t), addr};
    debug_stop(p);
    return true;
}

void set_step(Task& t, bool on) {
    if (!g_hal->ctx_set_step) return;
    if (t.ctx.step != on) g_hal->ctx_set_step(&t.ctx, on);
    if (t.in_signal && t.saved_sig_ctx.step) g_hal->ctx_set_step(&t.saved_sig_ctx, false);
}

// Signals that came during the stop are delivered now.
void debug_resume(Task& t, bool step) {
    set_step(t, step);
    t.set_stop(kStopDebug, false);
    deliver_pending_signal(t);
    kick_idle_cpu_for(t.slot);
}

bool debug_add(uint32_t debugger, Task& p) {
    size_t i = 0;
    while (i < g_debug_targets.size() && g_debug_targets[i].active) ++i;
    if (!g_debug_targets.reserve(i + 1u)) return false;
    DebugTarget nt{};
    nt.debugger = debugger;
    nt.pid = p.pid;
    nt.active = true;
    g_debug_targets[i] = nt;
    p.debug = static_cast<uint32_t>(i + 1u);
    return true;
}

void debug_restore_watch(Task& p, DebugWatchSlot& w) {
    if (!w.active) return;
    const hal::VirtAddr page_va = w.page_va;
    const uint8_t saved_prot = w.saved_prot;
    w = DebugWatchSlot{};
    // Keep the page trapped if another active watchpoint covers the same page.
    uint32_t strongest = 0;
    if (p.debug != 0) {
        const DebugTarget& d = g_debug_targets[p.debug - 1u];
        for (const auto& o : d.watches) {
            if (o.active && o.page_va == page_va) {
                if (o.kind == abi::kDebugWatchReadWrite) strongest = abi::kDebugWatchReadWrite;
                else if (strongest == 0) strongest = abi::kDebugWatchWrite;
            }
        }
    }
    kern::SpinLockGuard mm_guard(p.mm_lock);
    hal::PhysAddr pa = 0;
    if (!g_hal->aspace_query_page(p.aspace, page_va, &pa, nullptr) || pa == 0) return;
    uint32_t allowed = 0;
    if (const Vma* v = p.vm.find(page_va)) {
        allowed = v->flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec);
    } else {
        for (size_t i = 0; i < p.owned.size(); ++i) {
            if (p.owned[i].va == page_va && p.owned[i].pa == pa) {
                allowed = p.owned[i].flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec);
                break;
            }
        }
    }
    if (strongest != 0) {
        uint32_t trap_prot = (strongest == abi::kDebugWatchWrite)
            ? (static_cast<uint32_t>(saved_prot) & allowed & ~hal::kMapWrite)
            : hal::kMapProtNone;
        if (trap_prot == 0) {
            if (!g_hal->prot_none_supported) return;
            trap_prot = hal::kMapProtNone;
        }
        (void)g_hal->aspace_map_page(p.aspace, page_va, pa, trap_prot);
        tlb_shootdown_broadcast(p.aspace);
        return;
    }
    uint32_t prot = static_cast<uint32_t>(saved_prot) & allowed;
    if ((prot & hal::kMapWrite) != 0 && ((prot & hal::kMapExec) != 0 || g_pmm.ref_count(pa) > 1u)) {
        prot &= ~hal::kMapWrite;
    }
    if (prot != 0) {
        (void)g_hal->aspace_map_page(p.aspace, page_va, pa, prot);
        tlb_shootdown_broadcast(p.aspace);
    }
}

void debug_drop(DebugTarget& d) {
    Task* p = d.exited ? nullptr : find_task_by_id(d.pid);
    if (p) {
        for (auto& w : d.watches) debug_restore_watch(*p, w);
    }
    d = DebugTarget{};
    if (!p) return;
    p->debug = 0;
    auto resume = [](Task& th) {
        th.debug_event.kind = 0;
        debug_resume(th, false);
    };
    resume(*p);
    for_threads(*p, resume);
}

void debug_drop_all(uint32_t debugger) {
    for (size_t i = 0; i < g_debug_targets.size(); ++i)
        if (g_debug_targets[i].active && g_debug_targets[i].debugger == debugger) debug_drop(g_debug_targets[i]);
}

void debug_exited(Task& p) {
    if (p.debug == 0) return;
    DebugTarget& d = g_debug_targets[p.debug - 1u];
    p.debug = 0;
    d.exited = true;
    d.exit_code = p.exit_code;
    wake_debugger(d.debugger);
}

bool waits_for_debugged(const Task& t) {
    return any_awaited(t, [](const Task& server) { return (server.stopped & kStopDebug) != 0; });
}

// The new end of the wait when a service behind it has said lately that it works, 0 if none has or it took too long
uint64_t working_deadline(const Task& t, uint64_t now) {
    uint64_t at = 0;
    (void)any_awaited(t, [&](const Task& server) {
        if (server.working_at > at) at = server.working_at;
        return false;
    });
    if (at) at += kIpcReplyTimeoutTicks * g_tick_interval;
    if (at > t.give_up_at) at = t.give_up_at;
    return at > now ? at : 0;
}

// Resident page of a debugged process. A page to be written that others share after a fork is replaced by a copy,
// whatever its protection. Shared memory can only be read; device mappings are not touched.
bool debug_page(Task& p, hal::VirtAddr va, bool write, hal::PhysAddr* pa) {
    const uint32_t page_sz = g_boot->page_size;
    kern::PageEntry* own = nullptr;
    uint8_t flags = 0;
    if (const Vma* v = p.vm.find(va)) {
        flags = v->flags;
    } else {
        for (size_t i = 0; i < p.owned.size() && !own; ++i)
            if (p.owned[i].va == va && (p.owned[i].pa != 0 || (p.owned[i].flags & kPageFlagLazy) != 0)) own = &p.owned[i];
        if (own) flags = own->flags;
        for (const kern::ShmRef& r : p.vm.shms)
            if (!own && r.va != 0 && va >= r.va && (va - r.va) / page_sz < r.pages) flags = kPageFlagShared;
        if (!own && flags == 0) return false;
    }
    if (write && (flags & kPageFlagShared) != 0) return false;
    {
        kern::SpinLockGuard mm_guard(p.mm_lock);
        if (!g_hal->aspace_query_page(p.aspace, va, pa, nullptr) || *pa == 0) *pa = 0;
    }
    if (*pa == 0) {
        const PageFault res = fault_user_page(&p, va, false);
        if (Task* const me = current_task(); res == PageFault::kFileIn && me) { // the debugger waits for it, and asks again
            me->file_wait = p.file_wait, me->file_wait_page = p.file_wait_page;
            me->copy_miss = CopyMiss::kFilePage;
        }
        if (res != PageFault::kResolved) return false;
        kern::SpinLockGuard mm_guard(p.mm_lock);
        if (!g_hal->aspace_query_page(p.aspace, va, pa, nullptr) || *pa == 0) return false;
        __atomic_fetch_add(&p.page_changes, 1u, __ATOMIC_RELAXED);
    }
    if (!write || !shared_page(*pa)) return true;
    const hal::PhysAddr copy = g_pmm.alloc_page(kern::PageUse::kUser);
    if (copy == 0) return false;
    const auto prot = static_cast<uint8_t>(flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
    invalidate_pinned_rings(p, va, va + page_sz);
    bool replaced = read_aspace(p.aspace, va, page_sz);
    if (replaced) {
        g_hal->phys_write(copy, g_debug_buf, page_sz);
        kern::SpinLockGuard mm_guard(p.mm_lock);
        replaced = replace_page(p.aspace, va, *pa, copy, prot);
    }
    if (!replaced) {
        g_pmm.free_page(copy);
        return false;
    }
    if (own) own->pa = copy, own->flags = prot;
    __atomic_fetch_add(&p.page_changes, 1u, __ATOMIC_RELAXED);
    *pa = copy;
    return true;
}

int32_t debug_copy(Task& p, const abi::Sqe& sqe, bool write) {
    constexpr uint32_t kMaxLen = 1u << 18; // the kernel lock is held
    const uint32_t page_sz = g_boot->page_size, len = sqe.len < kMaxLen ? sqe.len : kMaxLen;
    if (sqe.offset + len < sqe.offset || sqe.offset + len > ~hal::VirtAddr{0}) return abi::kErrInval;
    uint32_t done = 0;
    while (done < len) {
        const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.offset) + done, buf = static_cast<hal::VirtAddr>(sqe.addr) + done;
        const uint32_t off = static_cast<uint32_t>(va & (page_sz - 1u));
        const uint32_t n = page_sz - off < len - done ? page_sz - off : len - done;
        hal::PhysAddr pa = 0;
        if (!debug_page(p, va - off, write, &pa)) break;
        if (write) {
            if (!copy_from_user(g_debug_buf, buf, n)) return abi::kErrPerm;
            g_hal->phys_write(pa + off, g_debug_buf, n);
            if (g_hal->icache_sync) {
                g_hal->icache_sync(pa, page_sz);
                icache_sync_other_cpus();
            }
        } else if (!read_aspace(p.aspace, va, n)) {
            break;
        } else if (!copy_to_user(buf, g_debug_buf, n)) {
            return abi::kErrPerm;
        }
        done += n;
    }
    return done != 0 || len == 0 ? static_cast<int32_t>(done) : abi::kErrPerm;
}

bool may_inspect(const Task* t, const Task& p) {
    const Task& me = process_of(t);
    if (&p == &me || (t->caps & kCapSuper) != 0) return true;
    return p.parent_tid == me.pid && p.uid == me.uid && (p.caps & ~t->caps) == 0;
}

int32_t debug_attach(Task* t, Task& p) {
    const Task& me = process_of(t);
    if (p.pid == 0 || &p == &me) return abi::kErrInval;
    if (!may_inspect(t, p)) return abi::kErrPerm;
    if (p.exiting || p.state == TaskState::kExited) return abi::kErrNoEnt;
    if (p.debug != 0) return abi::kErrBusy;
    for (const Task* at = &me; at && at->debug != 0;) {
        const uint32_t debugger = g_debug_targets[at->debug - 1u].debugger;
        if (debugger == p.pid) return abi::kErrInval; // neither would ever continue
        at = find_task_by_id(debugger);
    }
    if (!debug_add(me.pid, p)) return abi::kErrNoMem;
    g_debug_targets[p.debug - 1u].stopping = true;
    debug_stop(p);
    return abi::kErrOk;
}

int32_t debug_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const bool waiting = t->sleep_until != 0;
    const bool expired = waiting && has_passed(t->sleep_until);
    bool any = false;
    for (size_t i = 0; i < g_debug_targets.size(); ++i) {
        DebugTarget& d = g_debug_targets[i];
        if (!d.active || d.debugger != t->pid || (sqe.handle != 0 && sqe.handle != d.pid)) continue;
        any = true;
        Task* p = d.exited ? nullptr : find_task_by_id(d.pid);
        Task* from = p && off_all_cpus(*p) ? debug_pending(*p) : nullptr;
        if (!from && !d.exited) continue;
        abi::DebugEvent ev{d.pid, d.pid, abi::kDebugExit, d.exit_code, 0, 0};
        if (from && from->debug_event.kind != 0) ev = from->debug_event, ev.pc = task_pc(*from);
        else if (from) ev = {d.pid, d.pid, abi::kDebugStopped, 0, task_pc(*p), 0};
        t->sleep_until = 0;
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ev, sizeof(ev))) return abi::kErrPerm;
        if (from) from->debug_event.kind = 0, d.stopping = false;
        else d = {};
        return abi::kErrOk;
    }
    if (!any || expired || (sqe.len & abi::kDebugNoWait) != 0) {
        t->sleep_until = 0;
        return any ? abi::kErrTimedOut : abi::kErrNoEnt;
    }
    if (!waiting) {
        t->sleep_until = 0;
        if (sqe.aux[0] != 0) arm_sleep(*t, sqe, static_cast<uint32_t>(sqe.aux[0]));
    }
    if (t->sleep_until != 0) note_sleep(*t);
    t->wait_on(WaitOn::kDebug, t->pid);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t debug_info(Task& p, const abi::Sqe& sqe) {
    abi::DebugInfo info{p.pid, p.parent_tid, p.caps, p.threads + 1u, p.code_lo, p.code_hi, {}};
    for (size_t i = 0; i < sizeof(p.name); ++i) info.name[i] = p.name[i];
    if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &info, sizeof(info))) return abi::kErrPerm;
    uint64_t n = 0;
    bool ok = true;
    auto put = [&](const Task& th) {
        const uint64_t i = n++;
        if (!ok || i >= sqe.aux[1]) return;
        const abi::DebugThread entry{th.id, th.state == TaskState::kBlocked ? 'B' : th.status_char(), {}};
        ok = copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0] + i * sizeof(entry)), &entry, sizeof(entry));
    };
    put(p);
    for_threads(p, put);
    return ok ? static_cast<int32_t>(n) : abi::kErrPerm;
}

int32_t debug_regs(const Task& th, const abi::Sqe& sqe) {
    hal::CtxReg r{};
    uint32_t n = 0;
    for (; g_hal->ctx_reg(&th.ctx, n, r); ++n) {
        if (n >= sqe.len) continue;
        abi::DebugReg out{{}, static_cast<uint32_t>(r.role), 0, r.value};
        for (size_t i = 0; i + 1u < sizeof(out.name) && r.name[i] != '\0'; ++i) out.name[i] = r.name[i];
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr) + n * sizeof(out), &out, sizeof(out))) return abi::kErrPerm;
    }
    return static_cast<int32_t>(n);
}

int32_t debug_set_reg(Task& th, uint32_t idx, uint64_t value) {
    const auto word = static_cast<hal::Word>(value);
    hal::CtxReg r{};
    if (word != value || !g_hal->ctx_reg(&th.ctx, idx, r)) return abi::kErrInval;
    if (r.role == hal::RegRole::kPc && word - g_boot->user_vbase >= g_boot->user_vsize) return abi::kErrInval;
    return g_hal->ctx_set_reg(&th.ctx, idx, word) ? abi::kErrOk : abi::kErrPerm;
}

// The thread behind t gets a head start: so all get their turn, also when each one runs into a breakpoint at once.
void debug_resume_others(Task& p, const Task& t) {
    Task* turn = nullptr;
    bool behind = false, found = false;
    auto resume = [&](Task& o) {
        if (&o == &t) {
            behind = true;
            return;
        }
        debug_resume(o, false);
        if (!o.runnable() || found || (turn && !behind)) return;
        turn = &o;
        found = behind;
    };
    resume(p);
    for_threads(p, resume);
    if (turn && turn->running_on_cpu == -1) mark_woken(turn->slot);
}

int32_t debug_maps(Task& p, const abi::Sqe& sqe) {
    const uint32_t page_sz = g_boot->page_size;
    kern::Vec<abi::DebugMap> list;
    struct ListCleanup {
        kern::Vec<abi::DebugMap>& v;
        ~ListCleanup() { v.release(); }
    } cleanup{list};
    auto push_seg = [&](uint64_t start, uint64_t end, uint32_t flags) -> bool {
        if (end <= start) return true;
        if (!list.empty() && list[list.size() - 1u].end == start && list[list.size() - 1u].flags == flags) {
            list[list.size() - 1u].end = end;
            return true;
        }
        return list.push_back(abi::DebugMap{start, end, flags, 0});
    };
    auto to_dbg_flags = [](uint8_t f) -> uint32_t {
        uint32_t out = 0;
        if (f & hal::kMapRead) out |= abi::kDebugMapRead;
        if (f & hal::kMapWrite) out |= abi::kDebugMapWrite;
        if (f & hal::kMapExec) out |= abi::kDebugMapExec;
        if (f & kPageFlagShared) out |= abi::kDebugMapShared;
        return out;
    };
    for (size_t i = 0; i < p.owned.size(); ++i) {
        const auto& e = p.owned[i];
        if (e.va == 0) continue;
        if (!push_seg(e.va, e.va + page_sz, to_dbg_flags(e.flags))) return abi::kErrNoMem;
    }
    for (const Vma& v : p.vm.vmas) {
        if (!push_seg(v.start, v.end, to_dbg_flags(v.flags))) return abi::kErrNoMem;
    }
    for (const kern::ShmRef& r : p.vm.shms) {
        if (r.va == 0 || r.pages == 0) continue;
        if (!push_seg(r.va, r.va + static_cast<uint64_t>(r.pages) * page_sz,
                      abi::kDebugMapRead | abi::kDebugMapWrite | abi::kDebugMapShared)) return abi::kErrNoMem;
    }
    if (sqe.addr != 0 && sqe.len != 0) {
        const size_t n = list.size() < sqe.len ? list.size() : static_cast<size_t>(sqe.len);
        if (n > 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &list[0], n * sizeof(abi::DebugMap))) {
            return abi::kErrPerm;
        }
    }
    return static_cast<int32_t>(list.size());
}

int32_t debug_watch(Task& p, DebugTarget& d, const abi::Sqe& sqe) {
    const uint32_t slot = static_cast<uint32_t>(sqe.aux[0]);
    if (slot >= DebugTarget::kMaxWatches) return abi::kErrInval;
    DebugWatchSlot& w = d.watches[slot];
    const uint32_t kind = static_cast<uint32_t>(sqe.aux[1]);
    if (sqe.len == 0 || kind == abi::kDebugWatchOff) {
        debug_restore_watch(p, w);
        return abi::kErrOk;
    }
    if (kind != abi::kDebugWatchWrite && kind != abi::kDebugWatchReadWrite) return abi::kErrInval;
    if (sqe.offset + sqe.len < sqe.offset) return abi::kErrInval;
    if (kind == abi::kDebugWatchReadWrite && !g_hal->prot_none_supported) return abi::kErrNotImpl;
    debug_restore_watch(p, w);
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = static_cast<hal::VirtAddr>(sqe.offset) & ~static_cast<hal::VirtAddr>(page_sz - 1u);
    if (p.vm.shm_overlap(page_va, page_va + page_sz, page_sz) != nullptr) return abi::kErrPerm;
    hal::PhysAddr pa = 0;
    if (!debug_page(p, page_va, false, &pa) || pa == 0) return abi::kErrPerm;
    uint32_t base_prot = 0;
    bool have_rw_watch = (kind == abi::kDebugWatchReadWrite);
    for (const auto& o : d.watches) {
        if (o.active && o.page_va == page_va) {
            base_prot = o.saved_prot;
            if (o.kind == abi::kDebugWatchReadWrite) have_rw_watch = true;
        }
    }
    if (base_prot == 0) {
        uint32_t cur_prot = hal::kMapRead | hal::kMapWrite;
        {
            kern::SpinLockGuard mm_guard(p.mm_lock);
            (void)g_hal->aspace_query_page(p.aspace, page_va, &pa, &cur_prot);
        }
        base_prot = cur_prot & (hal::kMapRead | hal::kMapWrite | hal::kMapExec);
    }
    if (base_prot == 0) return abi::kErrPerm;
    uint32_t trap_prot = have_rw_watch
        ? hal::kMapProtNone // Resident PROT_NONE traps both reads and writes without unmapping PA
        : (base_prot & ~hal::kMapWrite);
    if (trap_prot == 0) {
        if (!g_hal->prot_none_supported) return abi::kErrPerm;
        trap_prot = hal::kMapProtNone;
    }
    invalidate_pinned_rings(p, page_va, page_va + page_sz);
    {
        kern::SpinLockGuard mm_guard(p.mm_lock);
        if (!g_hal->aspace_map_page(p.aspace, page_va, pa, trap_prot)) return abi::kErrNotImpl;
        tlb_shootdown_broadcast(p.aspace);
    }
    w.addr = sqe.offset;
    w.len = sqe.len;
    w.kind = kind;
    w.page_va = page_va;
    w.saved_prot = static_cast<uint8_t>(base_prot);
    w.active = true;
    return abi::kErrOk;
}

bool debug_check_watchpoint(Task& t, hal::VirtAddr fault_addr) {
    Task& p = process_of(&t);
    if (p.debug == 0) return false;
    DebugTarget& d = g_debug_targets[p.debug - 1u];
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = fault_addr & ~static_cast<hal::VirtAddr>(page_sz - 1u);
    DebugWatchSlot* match = nullptr;
    DebugWatchSlot* fallback = nullptr;
    for (auto& w : d.watches) {
        if (!w.active || w.page_va != page_va) continue;
        if (fault_addr >= w.addr && fault_addr < w.addr + w.len) {
            match = &w;
            break;
        }
        if (!fallback) fallback = &w;
    }
    if (match) {
        const uint32_t wkind = match->kind;
        debug_restore_watch(p, *match);
        (void)debug_report(t, abi::kDebugWatch, wkind, fault_addr);
        return true;
    }
    if (fallback) {
        debug_restore_watch(p, *fallback);
        return true;
    }
    return false;
}

int32_t handle_debug(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const auto op = static_cast<abi::DebugOp>(sqe.op_flags);
    if (op == abi::DebugOp::kWait) return debug_wait(t, sqe, should_resched);
    Task* th = find_task_by_id(sqe.handle);
    if (!th) return abi::kErrNoEnt;
    Task& p = process_of(th);
    if (op == abi::DebugOp::kAttach) return debug_attach(t, p);
    if (p.debug == 0 || g_debug_targets[p.debug - 1u].debugger != t->pid) return abi::kErrPerm;
    DebugTarget& d = g_debug_targets[p.debug - 1u];
    switch (op) {
        case abi::DebugOp::kDetach:
            debug_drop(d);
            return abi::kErrOk;
        case abi::DebugOp::kStop:
            d.stopping = true;
            debug_stop(p);
            return abi::kErrOk;
        case abi::DebugOp::kCont:
            if (debug_pending(p)) return abi::kErrBusy;
            if ((sqe.len & abi::kDebugStep) != 0 && !g_hal->ctx_set_step) return abi::kErrNotImpl;
            debug_resume(*th, (sqe.len & abi::kDebugStep) != 0);
            if ((sqe.len & abi::kDebugAll) != 0) debug_resume_others(p, *th);
            return abi::kErrOk;
        case abi::DebugOp::kInfo:
            return debug_info(p, sqe);
        case abi::DebugOp::kRead:
        case abi::DebugOp::kWrite:
            return debug_copy(p, sqe, op == abi::DebugOp::kWrite);
        case abi::DebugOp::kRegs:
        case abi::DebugOp::kSetReg:
            if ((th->stopped & kStopDebug) == 0 || th->running_on_cpu != -1) return abi::kErrBusy;
            return op == abi::DebugOp::kRegs ? debug_regs(*th, sqe) : debug_set_reg(*th, sqe.len, sqe.offset);
        case abi::DebugOp::kMaps:
            return debug_maps(p, sqe);
        case abi::DebugOp::kWatch:
            return debug_watch(p, d, sqe);
        default:
            return abi::kErrNotImpl;
    }
}

// Resolve one directory in the caller's namespace, keeping the path before binds.
static int32_t lookup_directory(Task* t, const abi::Sqe& sqe, uint32_t which, kern::String& path, bool* should_resched) {
    const int32_t not_dir = which ? abi::kErrNotDir : abi::kErrInval;
    bool checked = false;
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        t->links.asking = false;
        const int32_t st = t->pending_ipc_status;
        if (st == abi::kErrLink) {
            // The server sees one kStat path, even for the second argument of kRoot.
            t->links.which = which;
            const int32_t rc = follow_link(t, sqe);
            if (rc != abi::kErrOk) return rc;
        } else {
            if (st < 0) return st;
            if ((static_cast<uint32_t>(st) >> 28 & 0xFu) != 2u) return not_dir;
            checked = true;
        }
    }
    const int32_t rc = call_path(t, which ? sqe.aux[0] : sqe.addr, which ? sqe.aux[1] : sqe.len, path, which);
    if (rc != abi::kErrOk || checked) return rc;
    kern::String physical = path;
    if (physical.size() != path.size()) return abi::kErrNoMem;
    if (!apply_binds(t, physical)) return abi::kErrNoEnt;
    const char* cand = physical.c_str();
    const size_t cand_len = physical.size();
    if (exact_service(cand, cand_len) >= 0) return not_dir;
    const int32_t best_svc = prefix_service(cand, cand_len);
    if (best_svc >= 0 && !(g_services[best_svc].path.size() == 1u && is_kernel_mount_path(cand, cand_len))) {
        const size_t best_len = g_services[best_svc].path.size();
        if (cand_len == best_len) return abi::kErrOk;
        const char* sub = nullptr;
        size_t sub_len = 0;
        prefix_subpath(cand, cand_len, best_len, sub, sub_len);
        const int32_t status = send_meta_op(t, static_cast<uint32_t>(best_svc), abi::OpCode::kStat, 0, sub, sub_len, 0, should_resched);
        if (status == abi::kErrAgain && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kStat)) {
            t->pending_ipc_op = sqe.opcode;
            t->links.asking = which != 0;
        }
        return status;
    }
    if (g_namespaces.size() != 0 && (g_namespaces[process_of(t).ns].find(cand, cand_len) ||
                                     (!g_namespaces[process_of(t).ns].isolated && g_namespaces[0].find(cand, cand_len))))
        return abi::kErrOk;
    BuiltinEntry entry;
    const int32_t br = find_kernel_path(cand, cand_len, entry);
    if (br < 0) return br;
    return entry.is_dir() ? abi::kErrOk : not_dir;
}

int32_t handle_chdir(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const bool root = sqe.opcode == static_cast<uint8_t>(abi::OpCode::kRoot);
    if (root && t->uid != 0 && !(t->caps & kCapSuper)) return abi::kErrPerm;
    Task& proc = process_of(t);
    PathLinks& links = t->links;
    kern::String path, old;
    const bool pivot = root && sqe.aux[1];
    if (!pivot || !links.asked) {
        const int32_t rc = lookup_directory(t, sqe, 0, path, should_resched);
        if (rc != abi::kErrOk) return rc;
        if (!root) return proc.cwd.assign(path.data(), path.size()) ? abi::kErrOk : abi::kErrNoMem;
        if (path.size() == 1) return pivot ? abi::kErrInval : proc.cwd.assign("/", 1) ? abi::kErrOk : abi::kErrNoMem;
        // Retain the resolved new root across retries while looking up put_old.
        if (pivot) {
            if (!links.to[0].assign(path.data(), path.size())) return abi::kErrNoMem;
            links.asked = 1;
        }
    }
    const char* target = pivot ? links.to[0].data() : path.data();
    const size_t n = pivot ? links.to[0].size() : path.size();
    if (pivot) {
        const int32_t rc = lookup_directory(t, sqe, 1, old, should_resched);
        if (rc != abi::kErrOk) return rc;
        if (!prefix_matches(old.data(), old.size(), target, n)) return abi::kErrInval;
    }
    Namespace* ns = own_ns(proc);
    if (!ns || ns->roots.size() >= g_bind_limit || !proc.cwd.reserve(1)) return abi::kErrNoMem;
    PathBind layer{};
    if (!layer.target.assign(target, n) || (pivot && !layer.alias.assign(old.data() + n, old.size() - n)) ||
        !ns->roots.push_back(layer)) {
        free_bind(layer);
        return abi::kErrNoMem;
    }
    proc.cwd.assign("/", 1);
    return abi::kErrOk;
}

bool on_debug_trap(hal::DebugTrap kind) {
    KernLockGuard guard;
    Task* t = current_task();
    if (!t) return false;
    if (t->stopped && kind == hal::DebugTrap::kBreakpoint) { // stopped meanwhile: it comes back here later
        schedule_next();
        return true;
    }
    const bool step = kind == hal::DebugTrap::kStep;
    if (step) {
        if (!t->ctx.step) return false;
        set_step(*t, false);
    }
    if (!debug_report(*t, step ? abi::kDebugStepped : abi::kDebugBreak, 0, 0) && !step && !t->ending) return false;
    if (!t->runnable()) schedule_next();
    return true;
}

bool deliver_fault_signal(Task& t, hal::Word cause, hal::VirtAddr fault_addr, bool accerr);

void on_user_fault(hal::Word cause, hal::VirtAddr pc, hal::VirtAddr fault_addr) {
    // Fast path: resolve demand-zero anonymous faults under per-process mm_lock without g_kern_lock.
    if (g_boot) {
        const hal::VirtAddr fast_page_va = fault_addr & ~static_cast<hal::VirtAddr>(g_boot->page_size - 1u);
        if (try_fast_anon_fault(current_cpu(), fast_page_va)) return;
    }
    HugeReadyGuard huge;
    KernLockGuard guard;
    Task* t = current_task();
    if (!t || !t->runnable()) {
        schedule_next();
        return;
    }
    if (debug_check_watchpoint(*t, fault_addr)) {
        if (!t->runnable()) schedule_next();
        return;
    }
    swap_leave_call();
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = fault_addr & ~static_cast<hal::VirtAddr>(page_sz - 1);
    const bool prev_swap_err = t->swap_wait_err, prev_nomem = t->swap_wait_nomem;
    t->swap_wait_err = t->swap_wait_nomem = false;
    PageFault res = prev_swap_err ? PageFault::kNoPage : fault_user_page(t, page_va, false);
    trace(TraceEvent::PageFault, t->id, 0, static_cast<uint32_t>(cause), static_cast<uint8_t>(res));
    if (res == PageFault::kResolved) {
        __atomic_fetch_add(&process_of(t).page_changes, 1u, __ATOMIC_RELAXED);
        t->swap_nomem_since = 0;
        return;
    }
    if (res == PageFault::kSwapIn && prev_nomem) { // its page-in found no free page
        if (swap_wait_page_memory(t)) {
            schedule_next();
            return;
        }
        res = PageFault::kNoPage;
    } else if (res == PageFault::kSwapIn && swap_begin_fault_in(t, page_va)) {
        schedule_next();
        return;
    }
    if (res == PageFault::kFileIn && program_wait(t)) {
        schedule_next();
        return;
    }
    if (res == PageFault::kSwapReclaim) { // waits with g_kern_lock only, given up by schedule_next()
        if (swap_wait_reclaim(t)) {
            schedule_next();
            return;
        }
        // Reclaimed synchronously or nothing left: retry faulting instruction if memory is now free.
        const PageFault again = fault_user_page(t, page_va, false);
        if (again == PageFault::kResolved) {
            __atomic_fetch_add(&process_of(t).page_changes, 1u, __ATOMIC_RELAXED);
            return;
        }
        if (again == PageFault::kSwapReclaim && swap_wait_reclaim(t)) {
            schedule_next();
            return;
        }
        res = again == PageFault::kSwapReclaim ? PageFault::kNoPage : again; // nothing to wait for: the program ends
    }
    if (fault_was_raced(t, page_va)) return;
    if (debug_report(*t, abi::kDebugFault, static_cast<uint32_t>(cause), fault_addr)) {
        schedule_next();
        return;
    }
    if (res == PageFault::kRefused) {
        Task& p = process_of(t);
        if (p.sig_handlers[abi::kSigSegv] != abi::kSigDfl && p.sig_handlers[abi::kSigSegv] != abi::kSigIgn) {
            bool accerr = false;
            if (g_hal->ctx_to_sigmcontext) {
                abi::SigMContext mc{};
                g_hal->ctx_to_sigmcontext(&t->ctx, &mc);
                if (cause == 14u && (mc.gregs[abi::kSigRegErr] & 1u) != 0) accerr = true;
            }
            if (!accerr) {
                kern::SpinLockGuard mm_guard(p.mm_lock);
                if (p.vm.find(page_va) != nullptr) {
                    accerr = true;
                } else if (const kern::ShmRef* r = p.vm.shm_overlap(page_va, page_va + 1u, page_sz);
                           r && page_va - r->va < static_cast<hal::VirtAddr>(r->pages) * page_sz) {
                    accerr = true;
                }
            }
            if (deliver_fault_signal(*t, cause, fault_addr, accerr)) {
                return;
            }
        }
    }
    trace(TraceEvent::FatalFault, t->id, 0, static_cast<uint32_t>(cause), static_cast<uint8_t>(res));
    {
        KlogBuf log;
        log.fmt("%s%u (%s) cause=0x%llx pc=0x%llx addr=0x%llx\n",
                prev_swap_err || res == PageFault::kSwapIn ? "[kern] swapped-out page lost: killing task #"
                : res == PageFault::kFileIn ? "[kern] page of the program file lost: killing task #"
                : res == PageFault::kNoPage ? "[kern] no free page: killing task #"
                                            : "[kern] user fault isolated! killing task #",
                static_cast<unsigned>(t->id), t->name,
                static_cast<unsigned long long>(cause),
                static_cast<unsigned long long>(pc),
                static_cast<unsigned long long>(fault_addr));
        FaultDetail& detail = g_fault_detail[current_cpu()];
        detail.reset();
        detail.collect(*t);
        Task& p = process_of(t);
        if (res == PageFault::kNoPage) (void)begin_exit(p, kExitNoMemory, abi::kSigKill);
        else (void)begin_exit(p, 128u + static_cast<uint32_t>(cause & 0x7Fu), abi::kSigSegv);
        klog_emit_unlocked_kern(log);
        for (uint32_t i = 0; i < detail.n; ++i) klog_emit_unlocked_kern(detail.line[i]);
        finish_exit(p);
    }
    schedule_next();
}

void on_ipi(hal::CpuId cpu_id) {
    if (cpu_id >= g_cpu_limit) return;
    __atomic_fetch_add(&g_per_cpu[cpu_id].ipi_count, 1u, __ATOMIC_RELAXED);
    // 1. Lock-free TLB shootdown + IPI mailbox (ping/pong, remote-read).
    //    MUST NOT acquire g_kern_lock here to avoid deadlock with a sender holding g_kern_lock.
    service_pending_tlb_shootdown(cpu_id);
    service_cpu_reg_request(cpu_id);
    service_mailbox(cpu_id);
    // 2. If this CPU is idle in wait_for_interrupt(), returning wakes the idle loop cleanly.
    if (__atomic_load_n(&g_per_cpu[cpu_id].idle, __ATOMIC_ACQUIRE) != 0u) return;
    // 3. If running a user task and a reschedule/signal/kill was requested, handle under g_kern_lock.
    if (__atomic_exchange_n(&g_per_cpu[cpu_id].need_resched, 0u, __ATOMIC_ACQ_REL) != 0u) {
        KernLockGuard guard;
        if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u && cpu_id != g_boot->boot_cpu_id) {
            schedule_next();
            return;
        }
        const size_t cur_idx = g_per_cpu[cpu_id].current_idx;
        if (cur_idx < g_task_count) {
            Task& cur = g_tasks[cur_idx];
            deliver_pending_signal(cur);
            if (!cur.runnable() || !allowed_cpus(cur).test(cpu_id)) {
                schedule_next();
                return;
            }
        }
        if (__atomic_load_n(&g_per_cpu[cpu_id].rq_count, __ATOMIC_RELAXED) != 0u) {
            schedule_next();
            return;
        }
        if (__atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) != 0u) {
            for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
                uint64_t levels = g_per_cpu[c].rq_levels;
                for (; levels != 0; levels &= levels - 1u) {
                    const uint32_t level = static_cast<uint32_t>(__builtin_ctzll(levels));
                    for (uint32_t idx1 = g_per_cpu[c].rq_lists[level].head; idx1 != 0; idx1 = g_tasks[idx1 - 1u].rq_next) {
                        if (idx1 - 1u != cur_idx && task_eligible_for_cpu(idx1 - 1u, cpu_id)) {
                            schedule_next();
                            return;
                        }
                    }
                }
            }
        }
    }
}

} // namespace kern_int
