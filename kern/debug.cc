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
    g_debug_targets[i] = {debugger, p.pid, 0, true, false, false};
    p.debug = static_cast<uint32_t>(i + 1u);
    return true;
}

void debug_drop(DebugTarget& d) {
    Task* p = d.exited ? nullptr : find_task_by_id(d.pid);
    d = {};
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
    if (!g_hal->aspace_query_page(p.aspace, va, pa, nullptr) || *pa == 0) {
        if (fault_user_page(&p, va, false) != PageFault::kResolved || !g_hal->aspace_query_page(p.aspace, va, pa, nullptr)) return false;
        ++p.page_changes;
    }
    if (!write || g_pmm.ref_count(*pa) <= 1) return true;
    const hal::PhysAddr copy = g_pmm.alloc_page(kern::PageUse::kUser);
    if (copy == 0) return false;
    const auto prot = static_cast<uint8_t>(flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
    if (!read_aspace(p.aspace, va, page_sz) || !g_hal->aspace_map_page(p.aspace, va, copy, prot)) {
        g_pmm.free_page(copy);
        return false;
    }
    g_hal->phys_write(copy, g_debug_buf, page_sz);
    if (own) own->pa = copy, own->flags = prot;
    invalidate_pinned_rings(p, va, va + page_sz);
    ++p.page_changes;
    tlb_shootdown_broadcast(p.aspace);
    g_pmm.free_page(*pa);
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
            if (g_hal->icache_sync) g_hal->icache_sync(pa, page_sz);
        } else if (!read_aspace(p.aspace, va, n)) {
            break;
        } else if (!copy_to_user(buf, g_debug_buf, n)) {
            return abi::kErrPerm;
        }
        done += n;
    }
    return done != 0 || len == 0 ? static_cast<int32_t>(done) : abi::kErrPerm;
}

int32_t debug_attach(Task* t, Task& p) {
    const Task& me = process_of(t);
    if (p.pid == 0 || &p == &me) return abi::kErrInval;
    const bool child = p.parent_tid == me.pid && (p.caps & ~t->caps) == 0;
    if (!child && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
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
    if (turn && turn->running_on_cpu == -1) g_woken.set(turn->slot);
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
        default:
            return abi::kErrNotImpl;
    }
}

int32_t handle_chdir(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    kern::String raw;
    const int32_t cerr = copy_user_path(static_cast<hal::VirtAddr>(sqe.addr), sqe.len, raw);
    if (cerr != abi::kErrOk) {
        if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
            release_pending_path_shm(t);
            t->pending_ipc_done = false;
            t->pending_ipc_op = 0;
        }
        return cerr;
    }
    kern::String cand_str;
    if (!resolve_cwd_path(t, raw.c_str(), raw.size(), cand_str)) {
        if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
            release_pending_path_shm(t);
            t->pending_ipc_done = false;
            t->pending_ipc_op = 0;
        }
        return abi::kErrInval;
    }
    if (cand_str.size() > 1 && cand_str[cand_str.size() - 1] == '/') {
        cand_str.set_size(cand_str.size() - 1);
    }
    const char* cand = cand_str.c_str();
    const size_t cand_len = cand_str.size();

    auto commit_cwd = [&]() -> int32_t {
        return process_of(t).cwd.assign(cand, cand_len) ? abi::kErrOk : abi::kErrNoMem;
    };

    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kChdir)) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        const int32_t st = t->pending_ipc_status;
        if (st < 0) return st;
        const uint32_t kind = (static_cast<uint32_t>(st) >> 28) & 0xFu;
        if (kind != 2u) return abi::kErrInval;
        return commit_cwd();
    }

    // 1. Built-in kernel virtual directories.
    if (str_eq(cand, cand_len, "/")     || str_eq(cand, cand_len, "/proc") ||
        str_eq(cand, cand_len, "/dev")  || str_eq(cand, cand_len, "/net")  ||
        str_eq(cand, cand_len, "/tmp")  || str_eq(cand, cand_len, "/etc")  ||
        str_eq(cand, cand_len, "/boot") || str_eq(cand, cand_len, "/bin")  ||
        str_eq(cand, cand_len, "/srv")) {
        return commit_cwd();
    }
    // 2. /proc/<pid> for an active task.
    if (cand_len > 6 && prefix_matches(cand, cand_len, "/proc", 5)) {
        bool all_digits = true;
        uint32_t pid = 0;
        for (size_t i = 6; i < cand_len; ++i) {
            if (cand[i] < '0' || cand[i] > '9') { all_digits = false; break; }
            pid = pid * 10u + static_cast<uint32_t>(cand[i] - '0');
        }
        if (all_digits && find_task_by_id(pid) != nullptr) {
            return commit_cwd();
        }
    }
    // 3. Exact prefix service mountpoints (e.g. /ext2, /fat, /dev/pts, /net/tcp) or namespace binds.
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            str_eq(cand, cand_len, g_services[i].path.data())) {
            return commit_cwd();
        }
    }
    if (g_namespaces.size() != 0 && (g_namespaces[process_of(t).ns].find(cand, cand_len) ||
                                     (!g_namespaces[process_of(t).ns].isolated && g_namespaces[0].find(cand, cand_len)))) {
        return commit_cwd();
    }
    // 4. Subdirectory inside a prefix-mounted server (e.g. /ext2/bin): validate via kStat IPC.
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path.size() > best_len &&
            prefix_matches(cand, cand_len, g_services[i].path.data(), g_services[i].path.size())) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path.size();
        }
    }
    if (best_svc >= 0) {
        ServiceEndpoint& svc = g_services[best_svc];
        if (!svc.room()) {
            return wait_service_space(t, static_cast<uint32_t>(best_svc), abi::OpCode::kChdir, should_resched);
        }
        const char* sub = cand + best_len + 1;
        const size_t sub_len = cand_len - best_len - 1;
        abi::IpcMsg& msg = svc.at(svc.tail);
        msg = abi::IpcMsg{};
        msg.req_id = new_req_id();
        msg.client_id = t->pid;
        msg.client_uid = t->uid;
        msg.client_gid = t->gid;
        msg.op = static_cast<uint32_t>(abi::OpCode::kStat);
        msg.file_offset = 0;
        msg.fid = 0;
        if (!fill_ipc_path(t, svc, msg, sub, sub_len)) {
            return abi::kErrNoMem;
        }
        ++svc.tail;
        wake_service_waiters(static_cast<uint32_t>(best_svc));
        t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = (svc.remote_cpu != 0) ? kReqOwnerCore1 : svc.owner_task_idx;
        t->blocked_needs_reply = true;
        await_reply(*t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kChdir);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return abi::kErrNoEnt;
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

void on_user_fault(hal::Word cause, hal::VirtAddr pc, hal::VirtAddr fault_addr) {
    KernLockGuard guard;
    Task* t = current_task();
    if (!t || !t->runnable()) {
        schedule_next();
        return;
    }
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = fault_addr & ~static_cast<hal::VirtAddr>(page_sz - 1);
    const PageFault res = fault_user_page(t, page_va, false);
    if (res == PageFault::kResolved) {
        ++process_of(t).page_changes;
        return;
    }
    if (fault_was_raced(t, page_va)) return;
    if (debug_report(*t, abi::kDebugFault, static_cast<uint32_t>(cause), fault_addr)) {
        schedule_next();
        return;
    }
    {
        KlogBuf log;
        log.puts(res == PageFault::kNoPage ? "[kern] no free page: killing task #" : "[kern] user fault isolated! killing task #");
        log.put_uint(t->id);
        log.puts(" (");
        log.puts(t->name);
        log.puts(") cause=");
        log.put_hex(cause);
        log.puts(" pc=");
        log.put_hex(pc);
        log.puts(" addr=");
        log.put_hex(fault_addr);
        log.putc('\n');
        FaultDetail& detail = g_fault_detail[current_cpu()];
        detail.reset();
        detail.collect(*t);
        Task& p = process_of(t);
        (void)begin_exit(p, 128u + static_cast<uint32_t>(cause & 0x7Fu), abi::kSigSegv);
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
        const size_t cur_idx = g_per_cpu[cpu_id].current_idx;
        if (cur_idx < g_task_count) {
            Task& cur = g_tasks[cur_idx];
            deliver_pending_signal(cur);
            if (!cur.runnable() || !affinity(cur).test(cpu_id)) {
                schedule_next();
                return;
            }
        }
        for (uint32_t i : tasks_in(TaskState::kRunnable)) {
            if (i != cur_idx && task_eligible_for_cpu(i, cpu_id)) {
                schedule_next();
                return;
            }
        }
    }
}

} // namespace kern_int
