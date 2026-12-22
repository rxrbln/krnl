// Microkernel: IPC, services, pipes, poll, futexes, capabilities, and VM dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

namespace kern_int {


uint32_t cap_mint_obj(uint32_t issuer_pid, uint64_t tag, uint32_t rights) {
    size_t idx = 1;
    while (idx < g_cap_objs.size() && g_cap_objs[idx].refs != 0) ++idx;
    if (!g_cap_objs.reserve(idx + 1u)) return 0;
    g_cap_objs[idx] = CapObj{1u, issuer_pid, rights, tag};
    return static_cast<uint32_t>(idx);
}

void cap_retain(uint32_t cap_id) {
    if (cap_id > 0 && cap_id < g_cap_objs.size() && g_cap_objs[cap_id].refs > 0) {
        ++g_cap_objs[cap_id].refs;
    }
}

void cap_release(uint32_t cap_id) {
    if (cap_id > 0 && cap_id < g_cap_objs.size() && g_cap_objs[cap_id].refs > 0) {
        --g_cap_objs[cap_id].refs;
    }
}

bool is_pipe(const FdEntry& fd) {
    return fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kPipeWrite || fd.kind == FdKind::kSocket;
}

bool service_is_streaming(const ServiceEndpoint& svc) {
    return svc.streaming || str_eq(svc.path.data(), svc.path.size(), "/dev/cons") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/tty") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/hid") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/pty") ||
           str_eq(svc.path.data(), svc.path.size(), "/dev/net") ||
           str_starts_with(svc.path.data(), svc.path.size(), "/dev/net/");
}

WaitList& wait_list(WaitOn kind, uint64_t id) {
    const uint64_t h = (id ^ (id >> 32)) * 0x9E3779B97F4A7C15ULL + static_cast<uint64_t>(kind) * 0xC2B2AE3D27D4EB4FULL;
    return g_waits[static_cast<uint32_t>(h >> 32) & g_wait_mask];
}

// Has to be undone by end_poll_waits() unless the task blocks.
bool add_poll_wait(Task& t, uint32_t& head, uint16_t events) {
    if (g_poll_waits_free == 0) {
        const size_t first = g_poll_waits.size();
        if (!g_poll_waits.reserve(first + 1u)) return false;
        for (size_t i = g_poll_waits.size(); i > first; --i) {
            g_poll_waits[i - 1u].next_of_task = g_poll_waits_free;
            g_poll_waits_free = static_cast<uint32_t>(i);
        }
    }
    const uint32_t at = g_poll_waits_free;
    PollWait& w = g_poll_waits[at - 1u];
    g_poll_waits_free = w.next_of_task;
    w = PollWait{&head, t.slot, events, head, 0, t.poll_waits};
    if (head) g_poll_waits[head - 1u].prev = at;
    head = t.poll_waits = at;
    return true;
}

void end_poll_waits(Task& t) {
    while (const uint32_t at = t.poll_waits) {
        PollWait& w = g_poll_waits[at - 1u];
        (w.prev ? g_poll_waits[w.prev - 1u].next : *w.head) = w.next;
        if (w.next) g_poll_waits[w.next - 1u].prev = w.prev;
        t.poll_waits = w.next_of_task;
        w = PollWait{nullptr, 0, 0, 0, 0, g_poll_waits_free};
        g_poll_waits_free = at;
    }
}

// Wakes the tasks that poll for one of the events; they look again.
void wake_pollers(uint32_t& head, uint16_t events) {
    for (uint32_t at = head; at != 0;) {
        const PollWait& w = g_poll_waits[at - 1u];
        const uint32_t slot = w.task;
        const bool wanted = (w.events & events) != 0;
        at = w.next;
        if (!wanted) continue;
        while (at != 0 && g_poll_waits[at - 1u].task == slot) at = g_poll_waits[at - 1u].next;
        g_tasks[slot].set_state(TaskState::kRunnable);
        kick_idle_cpu_for(slot);
    }
}

void Task::set_state(TaskState s) {
    if (ending && (s == TaskState::kRunnable || s == TaskState::kBlocked)) return;
    if (poll_waits != 0 && s != TaskState::kBlocked) end_poll_waits(*this);
    if (wait_kind != WaitOn::kNothing) {
        WaitList& l = wait_list(wait_kind, wait_id);
        (wait_prev ? g_tasks[wait_prev - 1u].wait_next : l.first) = wait_next;
        (wait_next ? g_tasks[wait_next - 1u].wait_prev : l.last) = wait_prev;
        wait_kind = WaitOn::kNothing;
    }
    if (s == state) return;
    // A wait that ended before the CPU was given up is no wakeup.
    if (s == TaskState::kRunnable && state == TaskState::kBlocked && running_on_cpu == -1 && !stopped) g_woken.set(slot);
    else g_woken.clear(slot);
    g_in_state[static_cast<size_t>(state)].clear(slot);
    __atomic_store_n(reinterpret_cast<uint8_t*>(&state), static_cast<uint8_t>(s), __ATOMIC_RELEASE);
    g_in_state[static_cast<size_t>(s)].set(slot);
    if (s == TaskState::kExited) g_unreclaimed.set(slot);
    if (ready_level != 0) g_ready[ready_level - 1u].clear(slot);
    ready_level = 0;
    if (s == TaskState::kRunnable) enqueue_ready();
}

void Task::set_stop(uint8_t why, bool on) {
    __atomic_store_n(&stopped, static_cast<uint8_t>(on ? stopped | why : stopped & ~why), __ATOMIC_RELEASE);
    if (stopped) g_woken.clear(slot);
}

void Task::enqueue_ready() {
    const auto level = static_cast<uint32_t>(
        rt_prio != 0 ? (kRtPriLevels - rt_prio) : (kRtPriLevels + nice - kNiceMin));
    ready_level = static_cast<uint8_t>(level + 1u);
    g_ready[level].set(slot);
    g_ready_levels |= 1ULL << level;
}

void Task::set_nice(int8_t value) {
    nice = value;
    if (ready_level == 0) return;
    g_ready[ready_level - 1u].clear(slot);
    enqueue_ready();
}

void Task::set_rt_prio(uint8_t value) {
    rt_prio = value;
    if (ready_level == 0) return;
    g_ready[ready_level - 1u].clear(slot);
    enqueue_ready();
}

void Task::wait_on(WaitOn kind, uint64_t id) {
    set_state(TaskState::kBlocked);
    if (ending) return;
    WaitList& l = wait_list(kind, id);
    wait_kind = kind;
    wait_id = id;
    wait_next = 0;
    wait_prev = l.last;
    (l.last ? g_tasks[l.last - 1u].wait_next : l.first) = slot + 1u;
    l.last = slot + 1u;
}

// The task holding the state of t's process: t itself, or the leader of a thread.
Task& process_of(Task* t) { return t->is_thread ? g_tasks[t->vm_slot] : *t; }

// An operation on a descriptor without a server: kErrReset when another one took the endpoint
int32_t no_service(const FdEntry& fd) {
    return fd.kind == FdKind::kService && fd.service_idx < g_services.size() && g_services[fd.service_idx].epoch != fd.epoch
               ? abi::kErrReset : abi::kErrInval;
}

void service_drained(size_t idx) {
    for (size_t i = idx % 64; i < g_services.size(); i += 64) {
        if (g_services[i].active && g_services[i].head != g_services[i].tail) return;
    }
    g_ready_services &= ~(1ULL << (idx % 64));
}

Pipe* active_pipe(uint32_t idx) { return idx < g_pipes.size() && g_pipes[idx].active ? &g_pipes[idx] : nullptr; }

// Slot for a new task, kNoTask at the limit or without memory. It stays free until set_state().
size_t free_task_slot() {
    size_t slot = tasks_in(TaskState::kUnused).next(0);
    if (slot == kern::TaskSet::kNone && g_tasks.grow()) slot = tasks_in(TaskState::kUnused).next(0);
    if (slot == kern::TaskSet::kNone) return kNoTask;
    if (slot >= g_task_count) __atomic_store_n(&g_task_count, slot + 1u, __ATOMIC_RELEASE);
    return slot;
}

bool any_pending_service_msgs() {
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].head != g_services[i].tail) {
            return true;
        }
    }
    return false;
}

void wake_service_waiters(uint32_t svc_idx) {
    g_ready_services |= 1ULL << (svc_idx % 64);
    const uint32_t owner = g_services[svc_idx].owner_task_idx;
    if (owner < g_task_count) {
        bool woken = false;
        auto wake = [&](Task& t) {
            if (woken || t.state != TaskState::kBlocked ||
                (t.blocked_svc_idx != static_cast<int32_t>(svc_idx) && t.blocked_svc_idx != -2)) return;
            t.set_state(TaskState::kRunnable);
            t.blocked_svc_idx = -1;
            t.blocked_irq = -1;
            t.sleep_until = 0;
            g_handoff_target = t.slot;
            kick_idle_cpu_for(t.slot);
            woken = true;
        };
        wake(g_tasks[owner]);
        if (!woken) for_threads(g_tasks[owner], wake);
        if (woken) return;
    }
    for_waiters(WaitOn::kService, svc_idx, [&](Task& t) {
        t.set_state(TaskState::kRunnable);
        t.blocked_svc_idx = -1;
        t.blocked_irq = -1;
        t.sleep_until = 0;
        g_handoff_target = t.slot;
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

uint32_t new_req_id() {
    uint32_t id = g_next_req_id++;
    if (id == 0) id = g_next_req_id++; // 0 is no request
    g_req_senders[id & g_req_sender_mask] = ReqSender{id, static_cast<uint32_t>(current_idx_ref())};
    return id;
}

bool finish_request(size_t i, uint32_t req_id, int32_t reply_status, uint32_t caller_owner, uint32_t pass_cap, uint32_t stat_high, const abi::Sqe* reply) {
    if (i >= g_task_count) return false;
    Task& t = g_tasks[i];
    if (t.state != TaskState::kBlocked || (caller_owner != kReqOwnerAny && t.blocked_req_owner != caller_owner)) return false;
    for (uint8_t k = 0; k < t.batch_count; ++k) {
        if (t.batch_req_ids[k] != req_id) continue;
        t.batch_results[k] = reply_status;
        t.batch_req_ids[k] = 0;
        if (++t.batch_done != t.batch_count) return true;
        t.set_state(TaskState::kRunnable);
        t.blocked_req_owner = 0;
        t.blocked_deadline = 0;
        t.batch_ready = true;
        g_handoff_target = i;
        kick_idle_cpu_for(i);
        return true;
    }
    if (t.blocked_req_id != req_id) return false;
    if (t.pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kMap) && reply_status >= 0)
        reply_status = reply ? install_file_pages(t, *reply) : abi::kErrIo;
    t.set_state(TaskState::kRunnable);
    t.blocked_req_id = 0;
    t.blocked_req_owner = 0;
    t.blocked_deadline = 0;
    t.blocked_xcore = false;
    g_handoff_target = i;
    if (t.blocked_needs_reply) {
        t.blocked_needs_reply = false;
        t.pending_ipc_done = true;
        t.pending_ipc_status = reply_status;
        if (t.pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kOpen))
            t.pending_tty_generation = reply && reply->aux[0] == abi::kReplyTerminal
                ? static_cast<uint32_t>(reply->aux[1]) : 0;
        t.pending_stat_high = stat_high;
        t.pending_ipc_flags = 0;
        if (pass_cap != 0) {
            const int32_t nfd = alloc_fd(&t, FdKind::kCap, pass_cap, abi::kOpenCloseOnExec, 0, 0);
            if (nfd >= 0) {
                cap_retain(pass_cap);
                t.pending_ipc_flags = static_cast<uint32_t>(nfd) + 1u;
            }
        }
    }
    kick_idle_cpu_for(i);
    return true;
}

// Whether a client still waits for the answer of server `owner` to this request.
bool request_waits(uint32_t req_id, uint32_t owner) {
    const auto waits = [&](const Task& t) {
        if (t.state != TaskState::kBlocked || t.blocked_req_owner != owner) return false;
        for (uint8_t k = 0; k < t.batch_count; ++k) if (t.batch_req_ids[k] == req_id) return true;
        return t.blocked_req_id == req_id;
    };
    const ReqSender& sender = g_req_senders[req_id & g_req_sender_mask];
    if (sender.req_id == req_id) return sender.slot < g_task_count && waits(g_tasks[sender.slot]);
    for (uint32_t i : tasks_in(TaskState::kBlocked)) {
        if (waits(g_tasks[i])) return true;
    }
    return false;
}

// The task will not take the file that it asked a server to open or map.
void give_up_open(Task& t) {
    if (t.pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kMap)) {
        if (!t.pending_ipc_done && t.blocked_needs_reply && t.blocked_req_id != 0 &&
            t.pending_map.svc_fd < g_services.size()) {
            (void)g_lost_opens.push_back(LostOpen{
                t.blocked_req_id, t.pending_map.svc_fd, ServiceNote{abi::OpCode::kUnmap, 0, 0, 0, 0, 0}});
        }
        return;
    }
    if (t.pending_ipc_op != static_cast<uint8_t>(abi::OpCode::kOpen)) return;
    ServiceNote close{abi::OpCode::kClose, t.pid, 0, 0, t.uid, t.gid};
    if (t.pending_ipc_done) {
        close.fid = static_cast<uint32_t>(t.pending_ipc_status);
        if (t.pending_ipc_status > 0 && g_services[t.pending_ipc_svc].active) (void)send_note(t.pending_ipc_svc, close);
        t.pending_ipc_done = false;
    } else if (t.blocked_needs_reply && t.blocked_req_id != 0) {
        (void)g_lost_opens.push_back(LostOpen{t.blocked_req_id, t.pending_ipc_svc, close});
    }
}

void close_lost_open(uint32_t req_id, int32_t reply_status, uint32_t caller_owner) {
    for (size_t i = 0; i < g_lost_opens.size(); ++i) {
        LostOpen lost = g_lost_opens[i];
        const ServiceEndpoint& svc = g_services[lost.svc_idx];
        const uint32_t owner = svc.remote_cpu != 0 ? kReqOwnerCore1 : svc.owner_task_idx;
        if (lost.req_id != req_id || (caller_owner != kReqOwnerAny && caller_owner != owner)) continue;
        g_lost_opens.erase(i);
        if (lost.close.op == abi::OpCode::kUnmap) {
            if (reply_status >= 0) (void)send_note(lost.svc_idx, lost.close);
            return;
        }
        lost.close.fid = static_cast<uint32_t>(reply_status);
        if (reply_status > 0) (void)send_note(lost.svc_idx, lost.close);
        return;
    }
}

void wake_req_waiters(uint32_t req_id, int32_t reply_status, uint32_t caller_owner, uint32_t pass_cap, uint32_t stat_high, const abi::Sqe* reply) {
    if (req_id == 0) return;
    const ReqSender& sender = g_req_senders[req_id & g_req_sender_mask];
    if (sender.req_id == req_id) {
        if (finish_request(sender.slot, req_id, reply_status, caller_owner, pass_cap, stat_high, reply)) return;
    } else {
        for (uint32_t i : tasks_in(TaskState::kBlocked)) {
            if (finish_request(i, req_id, reply_status, caller_owner, pass_cap, stat_high, reply)) return;
        }
    }
    close_lost_open(req_id, reply_status, caller_owner);
}

// Wakes as many tasks as the queue has room for, all of them when the service is gone.
void wake_space_waiters(uint32_t svc_idx) {
    const ServiceEndpoint& svc = g_services[svc_idx];
    uint32_t room = svc.active ? svc.cap - svc.used() : 0xFFFFFFFFu;
    for_waiters(WaitOn::kSpace, svc_idx, [&](Task& t) {
        if (room-- == 0) return false;
        t.blocked_space_svc1 = 0;
        t.blocked_needs_reply = false;
        t.blocked_deadline = 0;
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

// A request to a service whose queue is full waits until the server takes a message and is then dispatched
// again. Console output waits as long as it takes, other requests time out like a missing reply. Servers get
// kErrAgain instead: two of them waiting for each other would never continue.
int32_t wait_service_space(Task* t, uint32_t svc_idx, abi::OpCode op, bool* should_resched) {
    const ServiceEndpoint& svc = g_services[svc_idx];
    *should_resched = true;
    if (svc.owner_task_idx == process_idx() || (t->is_server && !svc.terminal)) return abi::kErrAgain;
    t->blocked_space_svc1 = svc_idx + 1u;
    t->blocked_svc_idx = -1;
    t->blocked_req_id = 0;
    if (!svc.terminal) {
        t->blocked_needs_reply = true;
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(op);
        await_reply(*t);
    }
    t->wait_on(WaitOn::kSpace, svc_idx);
    return abi::kErrAgain;
}

void wake_pipe_waiters(uint32_t pipe_idx, uint8_t dir) {
    for_waiters(WaitOn::kPipe, pipe_idx, [&](Task& t) {
        if (dir != 0 && t.blocked_pipe_dir != dir) return true;
        t.set_state(TaskState::kRunnable);
        t.blocked_pipe_idx = -1;
        t.blocked_pipe_dir = 0;
        kick_idle_cpu_for(t.slot);
        return true;
    });
}
uint32_t pipe_create() {
    size_t pages = g_pipe_pages + kPipePages <= g_pipe_page_limit / 2u ? kPipePages : 1u;
    if (g_pipe_pages + pages > g_pipe_page_limit) return kNoPipe;
    while (g_pipe_free_from < g_pipes.size() && g_pipes[g_pipe_free_from].active) ++g_pipe_free_from;
    const size_t idx = g_pipe_free_from;
    if (!g_pipes.reserve(idx + 1u)) return kNoPipe;
    Pipe p{};
    while (!(p.pa = g_pmm.alloc_contiguous(pages))) {
        if (pages == 1) return kNoPipe;
        pages /= 2;
    }
    p.buf = reinterpret_cast<uint8_t*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(p.pa));
    p.cap = static_cast<uint32_t>(pages * kern::Pmm::kPageSize);
    p.read_open = p.write_open = 1;
    p.active = true;
    g_pipes[idx] = p;
    g_pipe_pages += pages;
    return static_cast<uint32_t>(idx);
}

void pipe_free(uint32_t idx) {
    Pipe& p = g_pipes[idx];
    const size_t pages = p.cap / kern::Pmm::kPageSize;
    g_pmm.free_contiguous(p.pa, pages);
    g_pipe_pages -= pages;
    p = Pipe{};
    if (idx < g_pipe_free_from) g_pipe_free_from = idx;
}

void close_pipe_end(uint32_t idx, bool writer) {
    Pipe* p = active_pipe(idx);
    if (!p) return;
    uint32_t& open = writer ? p->write_open : p->read_open;
    if (open > 0) --open;
    wake_pipe_waiters(idx, 0);
    wake_pollers(p->pollers, kPollAny); // one of them may have had the descriptor that was closed
    if (p->read_open == 0 && p->write_open == 0) pipe_free(idx);
}

// Counts a copied pipe, socket pair, capability, or VM descriptor.
void retain_pipe_fd(const FdEntry& fd) {
    if (fd.kind == FdKind::kCap) { cap_retain(fd.service_idx); return; }
    if (fd.kind == FdKind::kVm) {
        if (fd.service_idx > 0 && fd.service_idx < 16u) ++g_vm_refs[fd.service_idx];
        return;
    }
    Pipe* p = active_pipe(fd.service_idx);
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) { if (p) ++p->read_open; }
    if (fd.kind == FdKind::kPipeWrite) { if (p) ++p->write_open; }
    if (fd.kind == FdKind::kSocket) { if (Pipe* out = active_pipe(fd.server_fid)) ++out->write_open; }
}

// Closes the pipe ends, capability, or VM behind a descriptor.
void close_pipe_fd(const FdEntry& fd) {
    if (fd.kind == FdKind::kCap) { cap_release(fd.service_idx); return; }
    if (fd.kind == FdKind::kVm) {
        if (fd.service_idx > 0 && fd.service_idx < 16u && g_vm_refs[fd.service_idx] > 0) {
            if (--g_vm_refs[fd.service_idx] == 0 && g_hal && g_hal->vm_destroy) {
                g_hal->vm_destroy(static_cast<int32_t>(fd.service_idx));
            }
        }
        return;
    }
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) close_pipe_end(fd.service_idx, false);
    if (fd.kind == FdKind::kPipeWrite) close_pipe_end(fd.service_idx, true);
    if (fd.kind == FdKind::kSocket) close_pipe_end(fd.server_fid, true);
}

void wake_task_waiters(Task& exited) {
    auto wake = [](Task& t) {
        t.set_state(TaskState::kRunnable);
        t.blocked_wait_tid = -1;
        kick_idle_cpu_for(t.slot);
        return true;
    };
    for_waiters(WaitOn::kTask, exited.id, wake);
    for_waiters(WaitOn::kTask, 0, wake); // any task
    for_waiters(WaitOn::kChild, exited.parent_tid, wake);
    wake_pollers(exited.pollers, abi::kPollHup);
}

// The task whose status file this is, not a later one with the same id.
Task* status_task(const FdEntry& fd) {
    Task* t = find_task_by_id(fd.server_fid);
    return t && t->id_round == fd.service_idx ? t : nullptr;
}

// Has exited and left its CPU, so that kWait can collect it.
bool is_over(const Task& t) { return t.state == TaskState::kExited && t.running_on_cpu == -1; }

// Tells the tasks that poll a pipe what its state allows now.
void wake_pipe_pollers(Pipe& p) {
    if (p.pollers == 0) return;
    uint16_t events = 0;
    if (p.used() > 0) events |= abi::kPollIn;
    if (p.space() >= kPipeBuf) events |= abi::kPollOut;
    if (p.read_open == 0 || p.write_open == 0) events |= abi::kPollHup;
    wake_pollers(p.pollers, events);
}

bool* pipe_nonblock(const FdEntry& fd) {
    Pipe* p = active_pipe(fd.service_idx);
    return p ? &p->nonblock[fd.kind == FdKind::kPipeWrite] : nullptr;
}

bool nonblocking(const FdEntry& fd, const abi::Sqe& sqe) {
    if ((sqe.flags & abi::kSqeFlagNonBlock) != 0) return true;
    if (!is_pipe(fd)) return fd.file != 0 && g_open_files[fd.file].nonblock;
    const bool* set = pipe_nonblock(fd);
    return set && *set;
}

// Reads and writes of a kServePoll server's file tell it when they must not wait.
uint32_t nonblock_flag(const ServiceEndpoint& svc, const FdEntry& fd, const abi::Sqe& sqe) {
    return svc.polls && nonblocking(fd, sqe) ? uint32_t{abi::kIpcFlagNonBlock} : 0u;
}

uint32_t append_flag(uint32_t open_flags) { return (open_flags & abi::kOpenAppend) != 0 ? uint32_t{abi::kIpcFlagAppend} : 0u; }

bool any_client_alive() {
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (!g_tasks[i].is_server) return true;
    for (uint32_t i : tasks_in(TaskState::kBlocked)) if (!g_tasks[i].is_server) return true;
    return false;
}

int32_t handle_serve(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapServer) == 0) {
        return abi::kErrPerm;
    }
    kern::ByteBuf path{};
    ByteBufGuard path_guard{path};
    const int32_t rc = copy_path_arg(path, sqe.addr, sqe.len);
    if (rc != abi::kErrOk) return rc;
    // H8: prevent service squatting on an already-active path owned by another task.
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && str_eq(path.data(), path.size(), g_services[i].path.data()) &&
            (g_services[i].remote_cpu != 0 || g_services[i].owner_task_idx != process_idx())) {
            return abi::kErrPerm;
        }
    }
    // The endpoint that had the path, else an unused one, else that of another path whose server ended for good
    const bool prefix = (sqe.op_flags & abi::kServePrefix) != 0;
    size_t i = g_services.size(), ended = i;
    bool same = false;
    for (size_t k = 0; k < g_services.size() && !same; ++k) {
        const ServiceEndpoint& s = g_services[k];
        if (s.active) continue;
        same = s.path.size() != 0 && s.is_prefix == prefix && str_eq(path.data(), path.size(), s.path.data());
        if (same || (i == g_services.size() && s.path.size() == 0)) i = k;
        else if (i == g_services.size() && ended == i && !awaits_server(s, k)) ended = k;
    }
    if (i == g_services.size()) i = ended;
    if (i == g_services.size() && !g_services.grow()) return abi::kErrNoMem;
    ServiceEndpoint& svc = g_services[i];
    // Descriptors without a fid go on with the next server of the path, all others end with theirs.
    const bool notify = !prefix && (sqe.op_flags & abi::kServeOpenNotify) != 0;
    if (!same || prefix || notify || svc.open_notify) svc.epoch = ++g_service_epoch;
    if (!same && !svc.path.assign(path)) return abi::kErrNoMem;
    svc.owner_task_idx = static_cast<uint32_t>(process_idx());
    svc.last_client_slot = kNoTask;
    svc.head = 0;
    svc.tail = 0;
    svc.is_prefix = prefix;
    svc.supports_batch = (sqe.op_flags & abi::kServeBatch) != 0;
    svc.terminal = (sqe.op_flags & abi::kServeTerminal) != 0;
    svc.streaming = (sqe.op_flags & abi::kServeStreaming) != 0;
    svc.open_notify = notify;
    svc.polls = (sqe.op_flags & abi::kServePoll) != 0;
    svc.file_control = (sqe.op_flags & abi::kServeFileControl) != 0;
    svc.maps = (sqe.op_flags & abi::kServeMap) != 0;
    svc.files = (sqe.op_flags & abi::kServeFiles) != 0;
    svc.fs_space = (sqe.op_flags & abi::kServeFsSpace) != 0;
    svc.read_only = (sqe.op_flags & abi::kServeReadOnly) != 0;
    svc.fs_type = svc.fs_space ? static_cast<abi::FsType>(sqe.aux[0]) : abi::FsType::kUnknown;
    svc.active = true;
    return static_cast<int32_t>(i);
}

int32_t handle_bind(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    kern::ByteBuf alias{}, target{};
    ByteBufGuard alias_guard{alias}, target_guard{target};
    int32_t rc = copy_path_arg(alias, sqe.addr, sqe.len);
    if (rc == abi::kErrOk) rc = copy_path_arg(target, sqe.aux[0], sqe.aux[1]);
    if (rc != abi::kErrOk) return rc;
    Namespace* ns = (t->caps & kCapSuper) == 0 ? own_ns(process_of(t)) : g_namespaces.reserve(1) ? &g_namespaces[0] : nullptr;
    return ns && add_bind(*ns, alias.data(), alias.size(), target.data(), target.size()) ? abi::kErrOk : abi::kErrNoMem;
}

void queue_note(ServiceEndpoint& svc, const ServiceNote& n) {
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = n.client_id;
    msg.client_uid = n.uid;
    msg.client_gid = n.gid;
    msg.op = static_cast<uint32_t>(n.op);
    msg.fid = n.fid;
    msg.file_offset = n.token;
    ++svc.tail;
}

bool send_note(uint32_t svc_idx, const ServiceNote& n) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.late_notes.empty() || !svc.room()) return svc.late_notes.push_back(n) != nullptr;
    queue_note(svc, n);
    wake_service_waiters(svc_idx);
    return true;
}

// Tells a server one of its opens went away. Prefix servers hold per-open fids shared
// across tasks; exact-path servers share fid 0 and track each client by task id.
void notify_service_close(Task& t, size_t fd_idx) {
    const FdEntry& fd = t.fds[fd_idx];
    const bool last = release_open(fd);
    const ServiceEndpoint* const server = service_of(fd);
    if (!server) return;
    const ServiceEndpoint& svc = *server;
    if (svc.is_prefix || svc.open_notify) { // the fid belongs to one open, also across tasks
        if (!last && svc.file_control && fd.server_fid)
            (void)send_note(fd.service_idx, ServiceNote{abi::OpCode::kDropLocks, t.pid, fd.server_fid, 0, t.uid, t.gid});
        if (!last || fd.server_fid == 0) return;
    } else {
        for (size_t fi = 0; fi < t.fds.size(); ++fi) {
            const FdEntry& e = t.fds[fi];
            if (fi != fd_idx && service_of(e) == server && e.server_fid == fd.server_fid) return;
        }
    }
    // Different opens of the same PTY end share a fid but have separate poll tokens.
    (void)send_note(fd.service_idx, ServiceNote{abi::OpCode::kClose, svc.file_control ? t.pid : t.id,
                                               fd.server_fid, svc.polls ? fd.file : 0, t.uid, t.gid});
}

// Closes what a descriptor names; tasks that poll it look again.
void close_entry(Task& t, size_t fd_idx) {
    const FdEntry& fd = t.fds[fd_idx];
    if (fd.file != 0) wake_pollers(g_open_files[fd.file].ready.pollers, kPollAny);
    if (is_pipe(fd)) {
        close_pipe_fd(fd);
    } else if (fd.kind == FdKind::kService) {
        if (ServiceEndpoint* svc = service_of(fd)) wake_pollers(svc->ready.pollers, kPollAny);
        notify_service_close(t, fd_idx);
    } else {
        (void)release_open(fd);
        if (fd.kind == FdKind::kDevKcons) kcons_release(static_cast<int32_t>(t.pid));
        if (fd.kind == FdKind::kCap || fd.kind == FdKind::kVm) close_pipe_fd(fd);
    }
}

uint16_t pipe_events(const FdEntry& fd) {
    uint16_t rev = 0;
    auto readable = [&](const Pipe& p) {
        if (p.used() > 0) rev |= abi::kPollIn;
        if (p.write_open == 0) rev |= abi::kPollHup;
    };
    auto writable = [&](const Pipe& p, bool room_needs_reader) {
        if (p.space() >= kPipeBuf && (!room_needs_reader || p.read_open > 0)) rev |= abi::kPollOut;
        if (p.read_open == 0) rev |= abi::kPollHup;
    };
    const Pipe* p = active_pipe(fd.service_idx);
    if (p && fd.kind == FdKind::kPipeWrite) writable(*p, false);
    else if (p) readable(*p);
    if (fd.kind == FdKind::kSocket) {
        if (const Pipe* out = active_pipe(fd.server_fid)) writable(*out, true);
    }
    return p || fd.kind == FdKind::kSocket ? rev : uint16_t{abi::kPollIn};
}

// Where the readiness of a descriptor is kept, nullptr when its server does not tell it.
Readiness* file_readiness(const Task* t, FdEntry& fd, bool* no_memory) {
    ServiceEndpoint* const server = service_of(fd);
    if (!server) return nullptr;
    ServiceEndpoint& svc = *server;
    if (!svc.polls || svc.remote_cpu != 0 || svc.owner_task_idx == process_of(t).slot) return nullptr;
    const bool own = svc.is_prefix || svc.open_notify;
    OpenFile* f = own ? open_file(fd) : nullptr;
    *no_memory = own && !f;
    if (*no_memory) return nullptr;
    Readiness& r = f ? f->ready : svc.ready;
    if (r.answer_by == 0) {
        *no_memory = !send_note(fd.service_idx, ServiceNote{abi::OpCode::kPoll, t->pid, fd.server_fid, fd.file, t->uid, t->gid});
        if (*no_memory) return nullptr;
        r.answer_by = reply_deadline();
    }
    return &r;
}

// Looks at every descriptor and prepares the wait for them unless one is ready. *answer_by is when to stop waiting
// for servers that have not told anything yet. Any number up to the limit of a task; negative ones are skipped.
int32_t look_at_fds(Task* t, const abi::Sqe& sqe, uint64_t* answer_by) {
    FdTable& fds = process_of(t).fds;
    abi::PollFd pfds[16];
    int32_t ready = 0;
    for (size_t at = 0; at < sqe.len;) {
        const size_t n = sqe.len - at < 16u ? sqe.len - at : 16u;
        const hal::VirtAddr va = static_cast<hal::VirtAddr>(sqe.addr + at * sizeof(abi::PollFd));
        if (!copy_from_user(pfds, va, n * sizeof(abi::PollFd))) return abi::kErrPerm;
        for (size_t i = 0; i < n; ++i) {
            abi::PollFd& p = pfds[i];
            p.revents = 0;
            if (p.fd < 0) continue;
            const uint16_t wanted = static_cast<uint16_t>(p.events | abi::kPollHup | abi::kPollNval);
            uint16_t rev = abi::kPollIn;
            uint32_t *list = nullptr, *out_list = nullptr;
            if (!fds.open(static_cast<uint32_t>(p.fd))) {
                rev = abi::kPollNval;
            } else if (FdEntry& fd = fds[static_cast<size_t>(p.fd)]; is_pipe(fd)) {
                rev = pipe_events(fd);
                if (Pipe* in = active_pipe(fd.service_idx)) list = &in->pollers;
                Pipe* out = fd.kind == FdKind::kSocket ? active_pipe(fd.server_fid) : nullptr;
                if (out) out_list = &out->pollers;
            } else if (fd.kind == FdKind::kProcStatus) {
                if (Task* of = status_task(fd); of && !is_over(*of)) list = &of->pollers;
                else rev |= abi::kPollHup;
            } else {
                bool no_memory = false;
                if (Readiness* r = file_readiness(t, fd, &no_memory)) {
                    rev = r->events;
                    list = &r->pollers;
                    if (!r->known && !has_passed(r->answer_by) && r->answer_by > *answer_by) *answer_by = r->answer_by;
                } else if (no_memory) {
                    return abi::kErrNoMem;
                } else if (ServiceEndpoint* svc = service_of(fd); svc && svc->room()) {
                    rev |= abi::kPollOut;
                }
            }
            p.revents = static_cast<uint16_t>(rev & wanted);
            if (p.revents != 0) ++ready;
            // A pipe has one list for both ends, and a socket pair reads from one and writes to the other.
            const uint16_t in_events = out_list ? static_cast<uint16_t>(wanted & ~abi::kPollOut) : wanted;
            const uint16_t out_events = static_cast<uint16_t>(wanted & ~abi::kPollIn);
            if ((list && !add_poll_wait(*t, *list, in_events)) || (out_list && !add_poll_wait(*t, *out_list, out_events))) return abi::kErrNoMem;
        }
        if (!copy_to_user(va, pfds, n * sizeof(abi::PollFd))) return abi::kErrPerm;
        at += n;
    }
    return ready;
}

int32_t handle_poll(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const auto ended = [t](int32_t status) {
        end_poll_waits(*t);
        t->poll_until = t->sleep_until = 0;
        return status;
    };
    if (sqe.len > g_fd_limit) return ended(abi::kErrInval);
    if (t->poll_interrupted && !t->in_signal) {
        t->poll_interrupted = false;
        return ended(abi::kErrIntr);
    }
    constexpr uint64_t kPassed = 1, kNever = ~uint64_t{0};
    if (t->poll_until == 0) {
        t->poll_until = sqe.op_flags == 0 ? kPassed : sqe.op_flags == abi::kPollForever ? kNever : time_after_ms(sqe.op_flags);
    }
    uint64_t wake_at = 0;
    const int32_t ready = look_at_fds(t, sqe, &wake_at);
    const bool over = ready != 0 || has_passed(t->poll_until);
    if (ready < 0 || (over && wake_at == 0)) return ended(ready);
    if (!over) wake_at = t->poll_until == kNever ? 0 : t->poll_until;
    t->sleep_until = wake_at;
    t->sleep_call = TimedCall::of(sqe);
    t->sleep_lazy = false;
    note_task_deadline(*t, wake_at);
    t->set_state(TaskState::kBlocked);
    if (t->ending) end_poll_waits(*t);
    *should_resched = true;
    return abi::kErrAgain;
}

// A server tells which events of a file are true now.
int32_t handle_ready(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) return abi::kErrBadFd;
    ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.owner_task_idx != process_of(t).slot || !svc.polls) return abi::kErrPerm;
    Readiness* r = &svc.ready;
    if (svc.is_prefix || svc.open_notify) {
        if (sqe.addr == 0 || sqe.addr >= g_open_files.size()) return abi::kErrNoEnt;
        OpenFile& f = g_open_files[static_cast<size_t>(sqe.addr)];
        if (f.refs == 0 || f.service_idx != sqe.handle || f.epoch != svc.epoch || f.server_fid != sqe.len) return abi::kErrNoEnt;
        r = &f.ready;
    }
    const bool first = !r->known;
    r->known = true;
    r->events = static_cast<uint16_t>(sqe.op_flags & (abi::kPollIn | abi::kPollOut | abi::kPollHup));
    if (first || r->events != 0) wake_pollers(r->pollers, first ? kPollAny : r->events);
    return abi::kErrOk;
}

bool is_terminal(const FdEntry& fd) {
    const ServiceEndpoint* svc = service_of(fd);
    return svc && svc->terminal;
}

int32_t handle_pipe(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(int32_t) * 2) return abi::kErrInval;
    const uint32_t p = pipe_create();
    if (p == kNoPipe) return abi::kErrNoMem;
    const int32_t res = open_fd_pair(t, sqe, FdEntry{FdKind::kPipeRead, p, abi::kOpenRead, 0, 0, 0},
                                     FdEntry{FdKind::kPipeWrite, p, abi::kOpenWrite, 0, 0, 0});
    if (res < 0) pipe_free(p);
    return res;
}

int32_t handle_socketpair(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(int32_t) * 2) return abi::kErrInval;
    const uint32_t a = pipe_create();
    const uint32_t b = a == kNoPipe ? kNoPipe : pipe_create();
    int32_t res = abi::kErrNoMem;
    if (b != kNoPipe) {
        constexpr uint32_t rw = abi::kOpenRead | abi::kOpenWrite;
        res = open_fd_pair(t, sqe, FdEntry{FdKind::kSocket, b, rw, a, 0, 0},
                           FdEntry{FdKind::kSocket, a, rw, b, 0, 0});
    }
    if (res < 0) {
        if (b != kNoPipe) pipe_free(b);
        if (a != kNoPipe) pipe_free(a);
    }
    return res;
}

int32_t dequeue_ipc_msg(uint32_t endpoint, hal::VirtAddr dst) {
    ServiceEndpoint& svc = g_services[endpoint];
    abi::IpcMsg msg = svc.at(svc.head);
    msg.reserved = (msg.reserved & 0xFFFF0000u) | endpoint;
    int32_t installed_fd = -1;
    uint32_t passed_cap = 0;
    if ((msg.reserved & abi::kIpcFlagPassFd) != 0) {
        passed_cap = static_cast<uint32_t>(msg.file_offset);
        installed_fd = alloc_fd(current_task(), FdKind::kCap, passed_cap, abi::kOpenCloseOnExec);
        msg.file_offset = (installed_fd >= 0) ? static_cast<uint64_t>(installed_fd) : 0xFFFFFFFFull;
    }
    if (!copy_to_user(dst, &msg, sizeof(msg))) {
        if (installed_fd >= 0) {
            process_of(current_task()).fds[static_cast<uint32_t>(installed_fd)] = FdEntry{};
        }
        return abi::kErrPerm;
    }
    if ((msg.reserved & abi::kIpcFlagPassFd) != 0 && installed_fd < 0) {
        cap_release(passed_cap);
    }
    ++svc.head;
    if (!svc.late_notes.empty()) {
        queue_note(svc, svc.late_notes[0]);
        svc.late_notes.erase(0);
    }
    if (svc.head == svc.tail) service_drained(endpoint);
    wake_space_waiters(endpoint);
    return static_cast<int32_t>(sizeof(msg));
}

// Opens a line for its claimants: a masked MSI source too, whose interrupts were lost if it had no mask bits
bool irq_open(uint32_t irq) {
    if (irq < g_irq_lines.size()) {
        IrqLine& line = g_irq_lines[irq];
        if (line.msi_masked && !line.claims.empty()) {
            msi_set_masked(line, false);
            if (line.msi_storm && line.msi == kMsiEnableOnly) (void)irq_wake_claims(irq, current_cpu());
            line.msi_storm = false;
        }
    }
    return g_hal->irq_enable(static_cast<hal::IrqId>(irq));
}

bool futex_key(Task* t, uint64_t addr, FutexKey* key) {
    const hal::VirtAddr va = static_cast<hal::VirtAddr>(addr);
    if ((va & 3u) != 0 || va < g_boot->user_vbase || va + 4 > g_boot->user_vbase + g_boot->user_vsize) return false;
    const kern::ShmRef* r = process_of(t).vm.shm_overlap(va, va + 4, g_boot->page_size);
    *key = r ? FutexKey{(va - r->va) | 1u, r->id} : FutexKey{va, 0u};
    return true;
}

// Wait list entry of a futex; different ones may share it.
uint64_t futex_id(const Task& t, const FutexKey& key) {
    return key.shm ? (static_cast<uint64_t>(key.shm) << 32) ^ key.va : (static_cast<uint64_t>(t.aspace) << 48) ^ key.va;
}

int32_t handle_ipc_recv(Task* t, const abi::Sqe& sqe) {
    if (sqe.len < sizeof(abi::IpcMsg)) {
        return abi::kErrInval;
    }
    if (sqe.handle == abi::kIpcRecvAny) {
        t->blocked_futex_va = 0;
        // A wait that ends for another reason than its timeout must not leave the deadline to the next one.
        const auto ended = [t](int32_t status) {
            t->sleep_until = 0;
            return status;
        };
        // The oldest message of all endpoints: a read of one file must not overtake the write to another before it.
        size_t oldest = g_services.size();
        uint32_t oldest_id = 0;
        for (uint64_t mask = g_ready_services; mask; mask &= mask - 1) {
            for (size_t i = static_cast<size_t>(__builtin_ctzll(mask)); i < g_services.size(); i += 64) {
                ServiceEndpoint& svc = g_services[i];
                if (!svc.active || svc.owner_task_idx != process_idx() || svc.head == svc.tail) continue;
                const uint32_t id = svc.at(svc.head).req_id;
                if (oldest == g_services.size() || static_cast<int32_t>(id - oldest_id) < 0) oldest = i, oldest_id = id;
            }
        }
        if (oldest != g_services.size()) {
            return ended(dequeue_ipc_msg(static_cast<uint32_t>(oldest), static_cast<hal::VirtAddr>(sqe.addr)));
        }
        const bool kcons_owner = __atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE) == static_cast<int32_t>(t->pid);
        if (kcons_owner) g_kcons_waiting = false;
        const bool wake_klog = kcons_owner && (sqe.op_flags & abi::kIpcRecvWakeKlog) != 0;
        if (wake_klog && __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u) return ended(0);
        if ((sqe.op_flags & abi::kIpcRecvNoWait) != 0) {
            return ended(abi::kErrAgain); // Non-blocking poll for batched server drain
        }
        // The re-run after the timer ended the wait reports the timeout instead of blocking anew
        const bool timed = (sqe.op_flags & abi::kIpcRecvTimeout) != 0 && sqe.aux[1] != 0;
        if (timed && has_passed(t->sleep_until)) {
            t->blocked_svc_idx = -1;
            return ended(abi::kErrAgain);
        }
        FutexKey futex{};
        if ((sqe.op_flags & abi::kIpcRecvWakeFutex) != 0) {
            uint32_t cur = 0;
            if (!futex_key(t, sqe.aux[2], &futex) || !copy_from_user(&cur, static_cast<hal::VirtAddr>(sqe.aux[2]), sizeof(cur))) {
                return abi::kErrInval;
            }
            if (cur != static_cast<uint32_t>(sqe.offset)) return ended(0);
        }
        int32_t wake_irq = -1;
        if ((sqe.op_flags & abi::kIpcRecvWakeIrq) != 0) {
            const uint64_t irq = sqe.aux[0];
            const bool any = irq == abi::kIrqAny;
            if (!any && (irq == 0 || !irq_claim(irq, t->slot))) {
                return abi::kErrPerm;
            }
            wake_irq = any ? kBlockedAnyIrq : static_cast<int32_t>(irq);
            // A pending IRQ ends the wait at once; the line stays masked until the device was serviced.
            if (any ? irq_consume_any(t->slot) : irq_consume(static_cast<uint32_t>(irq), t->slot)) return ended(0);
        }
        if (futex.va) t->wait_on(WaitOn::kFutex, futex_id(*t, futex));
        else t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -2;
        t->blocked_req_id = 0;
        t->blocked_deadline = 0;
        t->blocked_irq = wake_irq;
        t->blocked_futex_va = futex.va;
        t->blocked_futex_shm = futex.shm;
        if (kcons_owner) g_kcons_waiting = wake_klog; // other servers' waits must not clear the console's
        if (!timed) {
            t->sleep_until = 0;
        } else if (t->sleep_until == 0) {
            arm_sleep(*t, sqe, sqe.aux[1], (sqe.op_flags & abi::kIpcRecvLazy) != 0);
        }
        note_sleep(*t); // also when it blocks again: the last wakeup may have dropped it
        if (wake_irq != -1) {
            const bool any = wake_irq == kBlockedAnyIrq;
            if (any) irq_unmask_owned(t->slot);
            else irq_unmask_if_serviced(static_cast<uint32_t>(wake_irq));
            if (any ? irq_consume_any(t->slot) : irq_consume(static_cast<uint32_t>(wake_irq), t->slot)) {
                t->set_state(TaskState::kRunnable);
                t->blocked_svc_idx = -1;
                t->blocked_irq = -1;
                t->blocked_futex_va = 0;
                t->sleep_until = 0;
                return 0;
            }
        }
        return abi::kErrAgain;
    }
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) {
        return abi::kErrBadFd;
    }
    ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.owner_task_idx != process_idx()) {
        return abi::kErrPerm;
    }
    if (svc.head == svc.tail) {
        t->wait_on(WaitOn::kService, sqe.handle);
        t->blocked_svc_idx = static_cast<int32_t>(sqe.handle);
        t->blocked_req_id = 0;
        t->blocked_deadline = 0;
        return abi::kErrAgain;
    }
    return dequeue_ipc_msg(sqe.handle, static_cast<hal::VirtAddr>(sqe.addr));
}

int32_t handle_ipc_reply(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapServer) == 0) {
        return abi::kErrPerm;
    }
    if (sqe.aux[0] == abi::kReplyWorking) {
        g_tasks[process_idx()].working_at = g_hal->timer_now();
        return abi::kErrOk;
    }
    if (sqe.handle == 0) {
        return abi::kErrInval;
    }
    if (sqe.aux[0] == abi::kReplyQuery) return request_waits(sqe.handle, static_cast<uint32_t>(process_idx())) ? 1 : 0;
    uint32_t pass_cap = 0;
    if (sqe.aux[0] == abi::kReplyPassFd) {
        const uint32_t cfd = static_cast<uint32_t>(sqe.aux[1]);
        if (!process_of(t).fds.open(cfd)) return abi::kErrBadFd;
        const FdEntry& cfe = process_of(t).fds[cfd];
        if (cfe.kind != FdKind::kCap || cfe.service_idx == 0) return abi::kErrInval;
        pass_cap = cfe.service_idx;
    }
    ++g_ipc_replies;
    wake_req_waiters(sqe.handle, static_cast<int32_t>(sqe.op_flags), static_cast<uint32_t>(process_idx()), pass_cap,
                     sqe.aux[0] == abi::kReplyStat ? static_cast<uint32_t>(sqe.aux[1]) << 28 : 0, &sqe);
    return abi::kErrOk;
}

int32_t handle_cap(Task* t, const abi::Sqe& sqe) {
    if (sqe.op_flags == abi::kCapMint) {
        const uint32_t cap_id = cap_mint_obj(process_of(t).pid, sqe.aux[0], static_cast<uint32_t>(sqe.aux[1]));
        if (cap_id == 0) return abi::kErrNoMem;
        const int32_t fd = alloc_fd(t, FdKind::kCap, cap_id, abi::kOpenCloseOnExec);
        if (fd < 0) {
            cap_release(cap_id);
            return fd;
        }
        return fd;
    }
    if (sqe.op_flags == abi::kCapInspect) {
        if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
        const FdEntry& fe = process_of(t).fds[sqe.handle];
        if (fe.kind != FdKind::kCap || fe.service_idx == 0 || fe.service_idx >= g_cap_objs.size()) return abi::kErrInval;
        const CapObj& cap = g_cap_objs[fe.service_idx];
        if (cap.refs == 0 || cap.issuer_pid != process_of(t).pid) return abi::kErrPerm;
        if (sqe.addr != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &cap.tag, sizeof(cap.tag))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(cap.rights);
    }
    return abi::kErrInval;
}

int32_t handle_vm(Task* t, const abi::Sqe& sqe) {
    if (sqe.op_flags == abi::kVmQuery) {
        abi::VmCaps caps{};
        if (g_hal->vm_query) (void)g_hal->vm_query(&caps);
        if (sqe.addr == 0 || !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &caps, sizeof(caps))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if ((t->caps & kCapSuper) == 0 && t->uid != 0) return abi::kErrPerm;
    if (sqe.op_flags == abi::kVmCreate) {
        if (!g_hal->vm_create) return abi::kErrNotImpl;
        const int32_t vm_id = g_hal->vm_create();
        if (vm_id <= 0 || vm_id >= 16) return abi::kErrNoMem;
        const int32_t fd = alloc_fd(t, FdKind::kVm, static_cast<uint32_t>(vm_id), abi::kOpenCloseOnExec);
        if (fd < 0) {
            if (g_hal->vm_destroy) g_hal->vm_destroy(vm_id);
            return fd;
        }
        g_vm_refs[vm_id] = 1u;
        return fd;
    }
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& fe = process_of(t).fds[sqe.handle];
    if (fe.kind != FdKind::kVm || fe.service_idx == 0 || fe.service_idx >= 16u) return abi::kErrInval;
    const int32_t vm_id = static_cast<int32_t>(fe.service_idx);

    if (sqe.op_flags == abi::kVmMapMem) {
        if (!g_hal->vm_map_page) return abi::kErrNotImpl;
        abi::VmMapReq req{};
        if (sqe.addr == 0 || !copy_from_user(&req, static_cast<hal::VirtAddr>(sqe.addr), sizeof(req))) {
            return abi::kErrPerm;
        }
        if ((req.gpa & 0xFFFu) != 0) return abi::kErrInval;
        const bool writable = (req.flags & 1u) != 0;
        kern::SpinLockGuard sg(g_shm_lock);
        ShmObject* o = shm_obj_locked(req.shm_id);
        if (!o) return abi::kErrNoEnt;
        if (o->owner != process_of(t).pid && !o->allowed.has(t->slot) && (t->caps & kCapSuper) == 0) {
            return abi::kErrPerm;
        }
        const uint32_t npages = (req.size > 0)
            ? static_cast<uint32_t>((req.size + 4095u) / 4096u)
            : o->npages;
        if (npages == 0 || npages > o->npages) return abi::kErrInval;
        for (uint32_t p = 0; p < npages; ++p) {
            if (!g_hal->vm_map_page(vm_id, req.gpa + static_cast<uint64_t>(p) * 4096u, o->page(p), writable)) {
                return abi::kErrNoMem;
            }
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kVmGetRegs) {
        if (!g_hal->vm_get_regs) return abi::kErrNotImpl;
        abi::VmRegs regs{};
        if (!g_hal->vm_get_regs(vm_id, &regs)) return abi::kErrInval;
        if (sqe.addr == 0 || !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &regs, sizeof(regs))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kVmSetRegs) {
        if (!g_hal->vm_set_regs) return abi::kErrNotImpl;
        abi::VmRegs regs{};
        if (sqe.addr == 0 || !copy_from_user(&regs, static_cast<hal::VirtAddr>(sqe.addr), sizeof(regs))) {
            return abi::kErrPerm;
        }
        return g_hal->vm_set_regs(vm_id, regs) ? abi::kErrOk : abi::kErrInval;
    }
    if (sqe.op_flags == abi::kVmRun) {
        if (!g_hal->vm_run) return abi::kErrNotImpl;
        abi::VmExit ex{};
        if (!g_hal->vm_run(vm_id, &ex)) return abi::kErrInval;
        if (sqe.addr != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ex, sizeof(ex))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if (sqe.op_flags == abi::kVmAttachPci) {
        if (!g_hal->vm_attach_pci) return abi::kErrNotImpl;
        return g_hal->vm_attach_pci(vm_id, static_cast<uint16_t>(sqe.aux[0])) ? abi::kErrOk : abi::kErrNoEnt;
    }
    return abi::kErrInval;
}

int32_t dev_map_mmio_range(Task* t, hal::VirtAddr va, hal::PhysAddr pa,
                           size_t num_pages, bool* out_newly_mapped) {
    if (out_newly_mapped) *out_newly_mapped = false;
    if (num_pages == 0) return abi::kErrOk;
    const size_t page = g_boot->page_size;
    if (task_va_range_busy(t, va, num_pages)) {
        bool same = (g_hal->aspace_query_page != nullptr);
        if (same) {
            for (size_t p = 0; p < num_pages; ++p) {
                hal::PhysAddr cur_pa = 0;
                if (!g_hal->aspace_query_page(t->aspace, va + static_cast<hal::VirtAddr>(p) * page, &cur_pa, nullptr) ||
                    cur_pa != pa + static_cast<hal::PhysAddr>(p) * page) {
                    same = false;
                    break;
                }
            }
        }
        return same ? abi::kErrOk : abi::kErrExists;
    }
    for (size_t p = 0; p < num_pages; ++p) {
        if (!g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(p) * page,
                                    pa + static_cast<hal::PhysAddr>(p) * page,
                                    hal::kMapRead | hal::kMapWrite | hal::kMapDevice)) {
            for (size_t u = 0; u < p; ++u) {
                g_hal->aspace_map_page(t->aspace, va + static_cast<hal::VirtAddr>(u) * page, 0, 0);
            }
            return abi::kErrNoMem;
        }
    }
    if (out_newly_mapped) *out_newly_mapped = true;
    return abi::kErrOk;
}

int32_t handle_unserve(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) return abi::kErrBadFd;
    const ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.remote_cpu != 0 || svc.owner_task_idx != process_of(t).slot) return abi::kErrPerm;
    end_service(sqe.handle);
    return abi::kErrOk;
}

void cleanup_task_services(uint32_t owner_idx, bool remote_only) {
    bool served = remote_only;
    for (size_t i = 0; i < g_services.size(); ++i) {
        const ServiceEndpoint& svc = g_services[i];
        if (!svc.active) continue;
        const bool match = remote_only ? (svc.remote_cpu != 0) : (svc.remote_cpu == 0 && svc.owner_task_idx == owner_idx);
        if (!match) continue;
        served = true;
        end_service(i);
    }
    // Wake any client blocked on an already-popped in-flight single or batch request to this server.
    const uint32_t match_owner = remote_only ? kReqOwnerCore1 : owner_idx;
    for (uint32_t ti = served ? tasks_in(TaskState::kBlocked).next(0) : kern::TaskSet::kNone; ti != kern::TaskSet::kNone;
         ti = tasks_in(TaskState::kBlocked).next(ti + 1u)) {
        Task& ct = g_tasks[ti];
        if (ct.blocked_req_owner != match_owner) continue;
        if (ct.batch_count > 0) {
            for (uint8_t k = 0; k < ct.batch_count; ++k) {
                if (ct.batch_req_ids[k] != 0) {
                    ct.batch_results[k] = abi::kErrReset;
                    ct.batch_req_ids[k] = 0;
                }
            }
            ct.batch_done = ct.batch_count;
            ct.batch_ready = true;
            ct.blocked_req_owner = 0;
            ct.blocked_deadline = 0;
            ct.set_state(TaskState::kRunnable);
            kick_idle_cpu_for(ti);
        } else if (ct.blocked_req_id != 0) {
            ct.set_state(TaskState::kRunnable);
            ct.blocked_req_id = 0;
            ct.blocked_req_owner = 0;
            ct.blocked_deadline = 0;
            ct.blocked_xcore = false;
            if (ct.blocked_needs_reply) {
                ct.blocked_needs_reply = false;
                ct.pending_ipc_done = true;
                ct.pending_ipc_status = abi::kErrReset;
            }
            kick_idle_cpu_for(ti);
        }
    }
    if (!remote_only && owner_idx < g_task_count) {
        release_pci_bindings(g_tasks[owner_idx].id);
    }
}

void log_process(const char* what, uint32_t number, const Task& p) {
    KlogBuf log;
    log.puts("[kern] ");
    log.puts(what);
    if (number) log.put_uint(number), log.puts(" -> task #");
    log.put_uint(p.id);
    log.puts(" (");
    log.puts(p.name);
    log.puts(")\n");
    klog_emit_unlocked_kern(log);
}

int32_t handle_futex_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    FutexKey key{};
    if (!futex_key(t, sqe.addr, &key)) {
        return abi::kErrInval;
    }
    uint32_t cur = 0;
    if (!copy_from_user(&cur, static_cast<hal::VirtAddr>(sqe.addr), sizeof(cur))) {
        return abi::kErrPerm;
    }
    const uint32_t ms = static_cast<uint32_t>(sqe.aux[0]);
    t->sleep_until = 0; // callers look at the word again and do not repeat the call for its result
    if (cur != sqe.op_flags) {
        t->blocked_futex_va = 0;
        return abi::kErrOk;
    }
    if (ms != 0) arm_sleep(*t, sqe, ms);
    note_sleep(*t);
    t->wait_on(WaitOn::kFutex, futex_id(*t, key));
    t->blocked_futex_va = key.va;
    t->blocked_futex_shm = key.shm;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_futex_wake(Task* t, const abi::Sqe& sqe) {
    FutexKey key{};
    if (!futex_key(t, sqe.addr, &key)) {
        return abi::kErrInval;
    }
    const uint32_t max_wake = sqe.op_flags;
    int32_t woken = 0;
    for_waiters(WaitOn::kFutex, futex_id(*t, key), [&](Task& w) {
        if (w.blocked_futex_va != key.va || w.blocked_futex_shm != key.shm || (key.shm == 0 && w.aspace != t->aspace)) return true;
        w.blocked_futex_va = 0;
        w.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(w.slot);
        ++woken;
        return max_wake == 0 || static_cast<uint32_t>(woken) < max_wake;
    });
    return woken;
}

// Ends the calling thread. Clears and wakes the futex at addr: whoever waits there may then free its stack.
int32_t handle_thread_exit(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (!t->is_thread) return abi::kErrInval;
    const uint32_t zero = 0;
    if (sqe.addr != 0) {
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &zero, sizeof(zero))) return abi::kErrPerm;
        abi::Sqe wake{};
        wake.addr = sqe.addr;
        (void)handle_futex_wake(t, wake);
    }
    stop_thread(*t);
    *should_resched = true;
    return abi::kErrOk;
}

} // namespace kern_int
