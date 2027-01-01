// Microkernel: IPC, services, pipes, poll, futexes, capabilities, and VM dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "trace_writer.h"
#include "ipc_stamp.h"

namespace kern_int {


static size_t g_cap_free_hint = 1;

uint32_t cap_mint_obj(uint32_t issuer_pid, uint32_t issuer_round, uint64_t tag, uint32_t rights) {
    size_t idx = (g_cap_free_hint >= 1 && g_cap_free_hint < g_cap_objs.size()) ? g_cap_free_hint : 1;
    while (idx < g_cap_objs.size() && g_cap_objs[idx].refs != 0) ++idx;
    if (idx >= g_cap_objs.size() && g_cap_free_hint > 1) {
        idx = 1;
        while (idx < g_cap_free_hint && idx < g_cap_objs.size() && g_cap_objs[idx].refs != 0) ++idx;
        if (idx == g_cap_free_hint) idx = g_cap_objs.size();
    }
    if (!g_cap_objs.reserve(idx + 1u)) return 0;
    g_cap_objs[idx] = CapObj{1u, issuer_pid, issuer_round, rights, tag};
    g_cap_free_hint = idx + 1u;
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

uint32_t named_pipe(const FdEntry& fd) {
    return fd.file ? g_open_files[fd.file].fifo : 0;
}

void leave_fifo(uint32_t fifo, uint32_t flags) {
    if (flags & abi::kOpenRead) close_pipe_end(fifo - 1, false);
    if (flags & abi::kOpenWrite) close_pipe_end(fifo - 1, true);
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

static uint32_t alloc_poll_wait(uint32_t& head, uint32_t task_or_watch, uint16_t events, uint32_t next_of_task) {
    if (g_poll_waits_free == 0) {
        const size_t first = g_poll_waits.size();
        if (!g_poll_waits.reserve(first + 1u)) return 0;
        for (size_t i = g_poll_waits.size(); i > first; --i) {
            g_poll_waits[i - 1u].next_of_task = g_poll_waits_free;
            g_poll_waits_free = static_cast<uint32_t>(i);
        }
    }
    const uint32_t at = g_poll_waits_free;
    PollWait& w = g_poll_waits[at - 1u];
    g_poll_waits_free = w.next_of_task;
    w = PollWait{&head, task_or_watch, events, head, 0, next_of_task};
    if (head) g_poll_waits[head - 1u].prev = at;
    head = at;
    return at;
}

static void unlink_poll_wait(uint32_t at) {
    if (at == 0) return;
    PollWait& w = g_poll_waits[at - 1u];
    (w.prev ? g_poll_waits[w.prev - 1u].next : *w.head) = w.next;
    if (w.next) g_poll_waits[w.next - 1u].prev = w.prev;
    w = PollWait{nullptr, 0, 0, 0, 0, g_poll_waits_free};
    g_poll_waits_free = at;
}

// Has to be undone by end_poll_waits() unless the task blocks.
bool add_poll_wait(Task& t, uint32_t& head, uint16_t events) {
    const uint32_t at = alloc_poll_wait(head, t.slot, events, t.poll_waits);
    if (at == 0) return false;
    t.poll_waits = at;
    return true;
}

void end_poll_waits(Task& t) {
    while (const uint32_t at = t.poll_waits) {
        t.poll_waits = g_poll_waits[at - 1u].next_of_task;
        unlink_poll_wait(at);
    }
}

static void event_watch_mark_ready(uint32_t wid, uint32_t depth);

// Wakes the tasks that poll for one of the events (and queues persistent EventWatches in O(1)).
void wake_pollers_depth(uint32_t& head, uint16_t events, uint32_t depth) {
    for (uint32_t at = head; at != 0;) {
        const PollWait& w = g_poll_waits[at - 1u];
        const uint32_t tag = w.task;
        const bool wanted = (w.events & events) != 0;
        at = w.next;
        if (!wanted) continue;
        if ((tag & kPollWaitEventWatch) != 0u) {
            event_watch_mark_ready(tag & ~kPollWaitEventWatch, depth);
            continue;
        }
        while (at != 0 && g_poll_waits[at - 1u].task == tag) at = g_poll_waits[at - 1u].next;
        g_tasks[tag].set_state(TaskState::kRunnable);
        kick_idle_cpu_for(tag);
    }
}

void wake_pollers(uint32_t& head, uint16_t events) {
    wake_pollers_depth(head, events, 0);
}

// Wakes all pollers and detaches any persistent EventWatch nodes pointing at `head`
// before the owning object (Readiness, Pipe, Task, EventSet) is reset or recycled.
void detach_all_poll_waits(uint32_t& head) {
    wake_pollers(head, kPollAny);
    while (const uint32_t at = head) {
        const uint32_t tag = g_poll_waits[at - 1u].task;
        if ((tag & kPollWaitEventWatch) != 0u) {
            const uint32_t wid = tag & ~kPollWaitEventWatch;
            if (wid > 0 && wid <= g_event_watches.size()) {
                EventWatch& ew = g_event_watches[wid - 1u];
                if (ew.wait_in == at) ew.wait_in = 0;
                if (ew.wait_out == at) ew.wait_out = 0;
            }
            unlink_poll_wait(at);
        } else {
            // Task poll waits are unlinked by end_poll_waits() when the task runs,
            // but if this object is being destroyed right now we must unlink `at`
            // from both `head` and `t.poll_waits` so `w.head` never dangles.
            if (tag < g_task_count) {
                uint32_t* cur = &g_tasks[tag].poll_waits;
                while (*cur != 0) {
                    if (*cur == at) {
                        *cur = g_poll_waits[at - 1u].next_of_task;
                        break;
                    }
                    cur = &g_poll_waits[*cur - 1u].next_of_task;
                }
            }
            unlink_poll_wait(at);
        }
    }
}

static void event_watch_ready_unlink(EventSet& set, uint32_t wid) {
    EventWatch& ew = g_event_watches[wid - 1u];
    if (!ew.in_ready) return;
    if (ew.ready_prev) g_event_watches[ew.ready_prev - 1u].ready_next = ew.ready_next;
    else set.ready_head = ew.ready_next;
    if (ew.ready_next) g_event_watches[ew.ready_next - 1u].ready_prev = ew.ready_prev;
    else set.ready_tail = ew.ready_prev;
    ew.ready_prev = ew.ready_next = 0;
    ew.in_ready = 0;
}

static void event_watch_ready_push(EventSet& set, uint32_t wid) {
    EventWatch& ew = g_event_watches[wid - 1u];
    if (ew.in_ready) return;
    ew.ready_prev = set.ready_tail;
    ew.ready_next = 0;
    if (set.ready_tail) g_event_watches[set.ready_tail - 1u].ready_next = wid;
    else set.ready_head = wid;
    set.ready_tail = wid;
    ew.in_ready = 1;
}

static void event_watch_mark_ready(uint32_t wid, uint32_t depth) {
    if (wid == 0 || wid > g_event_watches.size()) return;
    EventWatch& ew = g_event_watches[wid - 1u];
    if (ew.set_id == 0 || !ew.armed || ew.set_id > g_event_sets.size()) return;
    EventSet& set = g_event_sets[ew.set_id - 1u];
    if (set.refs == 0) return;
    event_watch_ready_push(set, wid);
    for_waiters(WaitOn::kEventSet, ew.set_id, [](Task& wt) {
        wt.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(wt.slot);
        return true;
    });
    if (set.pollers != 0 && depth < 4u) wake_pollers_depth(set.pollers, abi::kPollIn, depth + 1u);
}

static void event_watch_unlink_waits(EventWatch& ew) {
    unlink_poll_wait(ew.wait_in);
    unlink_poll_wait(ew.wait_out);
    ew.wait_in = ew.wait_out = 0;
}

static void event_watch_free(EventSet& set, uint32_t wid) {
    EventWatch& ew = g_event_watches[wid - 1u];
    event_watch_unlink_waits(ew);
    event_watch_ready_unlink(set, wid);
    ew = EventWatch{};
    ew.ready_next = g_event_watches_free;
    g_event_watches_free = wid;
}

static void event_set_retain(uint32_t set_id) {
    if (set_id > 0 && set_id <= g_event_sets.size() && g_event_sets[set_id - 1u].refs > 0) {
        ++g_event_sets[set_id - 1u].refs;
    }
}

static void event_set_release(uint32_t set_id) {
    if (set_id == 0 || set_id > g_event_sets.size()) return;
    EventSet& set = g_event_sets[set_id - 1u];
    if (set.refs == 0 || --set.refs != 0) return;
    if (set.owner_slot < g_task_count && g_tasks[set.owner_slot].pid == set.owner_pid &&
        g_tasks[set.owner_slot].event_sets_owned > 0) {
        --g_tasks[set.owner_slot].event_sets_owned;
    }
    detach_all_poll_waits(set.pollers);
    for_waiters(WaitOn::kEventSet, set_id, [](Task& wt) {
        wt.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(wt.slot);
        return true;
    });
    for (uint32_t wid : set.watches) event_watch_free(set, wid);
    set.watches.release();
    set.ready_head = set.ready_tail = 0;
    set.owner_slot = 0;
    set.owner_pid = 0;
}

static size_t event_set_find_watch(const EventSet& set, int32_t fd) {
    size_t lo = 0, hi = set.watches.size();
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2u;
        if (g_event_watches[set.watches[mid] - 1u].fd < fd) lo = mid + 1u;
        else hi = mid;
    }
    return lo;
}

// Auto-detaches a closed descriptor from all EventSets owned by process `p`.
static void event_sets_detach_fd(const Task& p, int32_t fd) {
    if (p.event_sets_owned == 0) return;
    for (size_t i = 0; i < g_event_sets.size(); ++i) {
        EventSet& set = g_event_sets[i];
        if (set.refs == 0 || set.owner_slot != p.slot || set.owner_pid != p.pid || set.watches.empty()) continue;
        const size_t pos = event_set_find_watch(set, fd);
        if (pos < set.watches.size() && g_event_watches[set.watches[pos] - 1u].fd == fd) {
            const uint32_t wid = set.watches[pos];
            set.watches.erase(pos);
            event_watch_free(set, wid);
        }
    }
}

void Task::set_state(TaskState s, uint64_t submitted) {
    if (ending && (s == TaskState::kRunnable || s == TaskState::kBlocked)) return;
    if (poll_waits != 0 && s != TaskState::kBlocked) end_poll_waits(*this);
    if (wait_kind != WaitOn::kNothing) {
        WaitList& l = wait_list(wait_kind, wait_id);
        if (wait_kind == WaitOn::kFutex) {
            __atomic_fetch_sub(&l.probes, 1u, __ATOMIC_RELEASE);
            __atomic_fetch_sub(&g_futex_waiter_count, 1u, __ATOMIC_RELEASE);
        }
        (wait_prev ? g_tasks[wait_prev - 1u].wait_next : l.first) = wait_next;
        (wait_next ? g_tasks[wait_next - 1u].wait_prev : l.last) = wait_prev;
        wait_kind = WaitOn::kNothing;
    }
    if (s == state) return;
    // A wait that ended before the CPU was given up is no wakeup.
    const bool was_blocked = (state == TaskState::kBlocked);
    if (s == TaskState::kRunnable && was_blocked && running_on_cpu == -1 && !stopped) {
        if (tracing() && trace_mode == TraceMode::Full) trace_wake(*this, submitted);
        mark_woken(slot);
    } else clear_woken(slot);
    g_in_state[static_cast<size_t>(state)].clear(slot);
    __atomic_store_n(reinterpret_cast<uint8_t*>(&state), static_cast<uint8_t>(s), __ATOMIC_RELEASE);
    g_in_state[static_cast<size_t>(s)].set(slot);
    if (s == TaskState::kExited) {
        trace(TraceEvent::Exit, id);
        g_unreclaimed.set(slot);
    }
    dequeue_ready();
    update_rt_reservation(*this);
    if (s == TaskState::kRunnable && running_on_cpu == -1 && !stopped) enqueue_ready(was_blocked);
}

void Task::set_stop(uint8_t why, bool on) {
    const uint8_t next = static_cast<uint8_t>(on ? stopped | why : stopped & ~why);
    __atomic_store_n(&stopped, next, __ATOMIC_RELEASE);
    if (next) {
        clear_woken(slot);
        dequeue_ready();
        trace_generation = 0;
    } else if (state == TaskState::kRunnable && running_on_cpu == -1 && rq_cpu1 == 0) {
        enqueue_ready(false);
    }
}

static uint32_t choose_home_cpu(const Task& t) {
    const kern::CpuSet& allowed = allowed_cpus(t);
    const bool avoid_reserved = kRtReserve && t.rt_prio == 0 && has_unreserved_cpu(t);
    const uint32_t last = t.last_cpu;
    if (last < g_cpu_limit && g_online_cpus.test(last) && allowed.test(last) &&
        (!avoid_reserved || !cpu_rt_reserved(last))) {
        const PerCpu& lpc = g_per_cpu[last];
        if (lpc.rq_count == 0u || lpc.idle != 0u) return last;
    }
    uint32_t best = kern::CpuSet::kNone;
    uint32_t best_load = ~0u;
    for (uint32_t c = allowed.next(0); c != kern::CpuSet::kNone; c = allowed.next(c + 1u)) {
        if (c >= g_cpu_limit || !g_online_cpus.test(c)) continue;
        if (avoid_reserved && cpu_rt_reserved(c)) continue;
        const PerCpu& pc = g_per_cpu[c];
        uint32_t load = pc.rq_count * 2u + (pc.current_idx < g_task_count ? 2u : 0u);
        if (c == last && load > 0u) --load; // cache-warm tie-breaker
        if (load < best_load) {
            best_load = load;
            best = c;
            if (load == 0u) break;
        }
    }
    if (best != kern::CpuSet::kNone) return best;
    const uint32_t any = allowed.next(0);
    return (any != kern::CpuSet::kNone && any < g_cpu_limit) ? any : 0u;
}

void Task::enqueue_ready(bool front) {
    if (rq_cpu1 != 0) dequeue_ready();
    if (state != TaskState::kRunnable || running_on_cpu != -1 || stopped != 0) return;
    const uint32_t level = sched_level_of(*this);
    const uint32_t cpu = choose_home_cpu(*this);
    PerCpu& pc = g_per_cpu[cpu];
    ReadyQueue& q = pc.rq_lists[level];
    const uint32_t idx1 = slot + 1u;
    if (front) {
        rq_prev = 0;
        rq_next = q.head;
        if (q.head) g_tasks[q.head - 1u].rq_prev = idx1;
        else q.tail = idx1;
        q.head = idx1;
    } else {
        rq_prev = q.tail;
        rq_next = 0;
        if (q.tail) g_tasks[q.tail - 1u].rq_next = idx1;
        else q.head = idx1;
        q.tail = idx1;
    }
    ready_level = static_cast<uint8_t>(level + 1u);
    rq_cpu1 = cpu + 1u;
    pc.rq_levels |= 1ULL << level;
    __atomic_store_n(&pc.rq_count, pc.rq_count + 1u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&g_rq_total, 1u, __ATOMIC_RELEASE);
}

void Task::dequeue_ready() {
    if (rq_cpu1 == 0) return;
    const uint32_t cpu = rq_cpu1 - 1u;
    const uint32_t level = ready_level - 1u;
    PerCpu& pc = g_per_cpu[cpu];
    ReadyQueue& q = pc.rq_lists[level];
    if (rq_prev) g_tasks[rq_prev - 1u].rq_next = rq_next;
    else q.head = rq_next;
    if (rq_next) g_tasks[rq_next - 1u].rq_prev = rq_prev;
    else q.tail = rq_prev;
    rq_prev = rq_next = 0;
    rq_cpu1 = 0;
    ready_level = 0;
    if (q.head == 0) pc.rq_levels &= ~(1ULL << level);
    __atomic_store_n(&pc.rq_count, pc.rq_count - 1u, __ATOMIC_RELEASE);
    __atomic_fetch_sub(&g_rq_total, 1u, __ATOMIC_RELEASE);
}

void Task::requeue_ready() {
    if (rq_cpu1 == 0) return;
    dequeue_ready();
    enqueue_ready(false);
}

void Task::set_nice(int8_t value) {
    nice = value;
    requeue_ready();
}

void Task::set_rt_prio(uint8_t value) {
    if constexpr (!kRtClass) {
        (void)value;
        rt_prio = 0;
        return;
    } else {
        rt_prio = value;
        update_rt_reservation(*this);
        requeue_ready();
    }
}

void Task::wait_on(WaitOn kind, uint64_t id) {
    set_state(TaskState::kBlocked);
    if (ending) return;
    WaitList& l = wait_list(kind, id);
    if (kind == WaitOn::kFutex) {
        __atomic_fetch_add(&g_futex_waiter_count, 1u, __ATOMIC_SEQ_CST);
        __atomic_fetch_add(&l.probes, 1u, __ATOMIC_SEQ_CST);
    }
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
    const uint32_t tag = static_cast<uint32_t>(slot) + 1u;
    for (size_t i = 1; i < g_vms.size(); ++i) {
        VmObject& vm = g_vms[i];
        if (vm.refs == 0 || !vm.hal) continue;
        for (uint32_t vi = 0; vi < vm.vcpu_count; ++vi) {
            if (vm.vcpus[vi].resumer == tag) {
                vm.vcpus[vi].resumer = 0;
                vm.vcpus[vi].limit_at = 0;
                vm.vcpus[vi].limit_tick = 0;
            }
        }
    }
    if (slot >= g_task_count) __atomic_store_n(&g_task_count, slot + 1u, __ATOMIC_RELEASE);
    return slot;
}

bool any_pending_service_msgs() {
    return any_ready_service([](const ServiceEndpoint&) { return true; });
}

void wake_service_waiters(uint32_t svc_idx, uint64_t submitted) {
    g_ready_services |= 1ULL << (svc_idx % 64);
    const uint32_t owner = g_services[svc_idx].owner_task_idx;
    if (owner < g_task_count) {
        bool woken = false;
        auto wake = [&](Task& t) {
            if (woken || t.state != TaskState::kBlocked ||
                (t.blocked_svc_idx != static_cast<int32_t>(svc_idx) && t.blocked_svc_idx != -2)) return;
            t.set_state(TaskState::kRunnable, submitted);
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
        t.set_state(TaskState::kRunnable, submitted);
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
        t.batch_results[k] = reply_status != abi::kErrLink || (k == 0 && take_link(t, static_cast<uint8_t>(abi::OpCode::kOpen), reply))
            ? reply_status : static_cast<int32_t>(abi::kErrIo);
        const uint64_t replied = tracing() ? trace_reply(t, req_id, t.batch_results[k]) : 0;
        t.batch_req_ids[k] = 0;
        if (++t.batch_done != t.batch_count) return true;
        t.set_state(TaskState::kRunnable, replied);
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
    const uint64_t replied = tracing() ? trace_reply(t, req_id, reply_status) : 0;
    t.set_state(TaskState::kRunnable, replied);
    t.blocked_req_id = 0;
    t.blocked_req_owner = 0;
    t.blocked_deadline = 0;
    g_handoff_target = i;
    if (t.blocked_needs_reply) {
        t.blocked_needs_reply = false;
        t.pending_ipc_done = true;
        t.pending_ipc_status = reply_status != abi::kErrLink || take_link(t, t.pending_ipc_op, reply)
            ? reply_status : static_cast<int32_t>(abi::kErrIo);
        if (t.pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kOpen)) {
            t.pending_open_inode = reply && reply->aux[0] == abi::kReplyRegular ? static_cast<uint32_t>(reply->aux[1]) : 0;
            t.fifo_ino = reply && reply->aux[0] == abi::kReplyFifo ? static_cast<uint32_t>(reply->aux[1]) : 0;
            t.pending_tty_generation = reply && reply->aux[0] == abi::kReplyTerminal
                ? static_cast<uint32_t>(reply->aux[1]) : 0;
        }
        if (t.pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kStat)) {
            t.pending_mtime = {};
            if (reply && reply->aux[0] == abi::kReplyStat && (reply->aux[1] & abi::kReplyStatMtime) && reply->len < 1000000000u)
                t.pending_mtime = {reply->offset, static_cast<uint32_t>(reply->len), 0};
        }
        t.pending_stat_high = stat_high;
        t.pending_stat_mode = reply && reply->aux[0] == abi::kReplyStat
            ? static_cast<uint16_t>(reply->aux[2] & (abi::kStatModeValid | 07777u)) : 0;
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

// The client that waits for the answer of server `owner` to this request, or null
Task* waiting_client(uint32_t req_id, uint32_t owner) {
    const auto waits = [&](const Task& t) {
        if (t.state != TaskState::kBlocked || t.blocked_req_owner != owner) return false;
        for (uint8_t k = 0; k < t.batch_count; ++k) if (t.batch_req_ids[k] == req_id) return true;
        return t.blocked_req_id == req_id;
    };
    const ReqSender& sender = g_req_senders[req_id & g_req_sender_mask];
    if (sender.req_id == req_id) return sender.slot < g_task_count && waits(g_tasks[sender.slot]) ? &g_tasks[sender.slot] : nullptr;
    for (uint32_t i : tasks_in(TaskState::kBlocked)) {
        if (waits(g_tasks[i])) return &g_tasks[i];
    }
    return nullptr;
}

// The task will not take the file that it asked a server to open or map.
void give_up_open(Task& t) {
    t.open_path.release();
    if (t.opening_fifo) {
        leave_fifo(t.opening_fifo, t.pending_open_flags);
        t.opening_fifo = 0;
    }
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
        if (lost.req_id != req_id || (caller_owner != kReqOwnerAny && caller_owner != svc.owner_task_idx)) continue;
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
    if (swap_handle_reply(req_id, reply_status, caller_owner) || program_handle_reply(req_id, reply_status, caller_owner)) return;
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

bool pipe_room(size_t pipes) { return g_pipe_pages + pipes <= g_pipe_page_limit; }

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
    detach_all_poll_waits(p.pollers);
    if (p.passed_shm != 0) {
        const uint32_t pshm = p.passed_shm;
        p.passed_shm = 0;
        shm_unref(pshm, 1u);
    }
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

uint64_t vcpu_wait_id(uint32_t vm_id, uint32_t vcpu) { return static_cast<uint64_t>(vm_id) << 32 | vcpu; }

// The thread that the kernel holds in kVmRun for the vCPU goes on.
void vcpu_resume(uint32_t vm_id, uint32_t vcpu) {
    for_waiters(WaitOn::kVcpu, vcpu_wait_id(vm_id, vcpu), [](Task& w) {
        w.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(w.slot);
        return true;
    });
}

constexpr uint32_t kMaxVmIoEvents = 64u;

struct VmIoEventEntry {
    uint64_t addr;
    uint32_t size;
    uint32_t flags;
    uint64_t datamatch;
    uint64_t futex_va;
    FutexKey futex_key;
    uint64_t futex_wait_id;
    hal::AspaceId aspace;
    hal::PhysAddr futex_page_pa;
    uint32_t* futex_kptr;
};

struct VmExt {
    kern::SpinLock vm_lock;
    volatile uint32_t ioevent_count;
    volatile uintptr_t ioevent_bloom;
    VmIoEventEntry ioevents[kMaxVmIoEvents];
};

static inline uintptr_t ioevent_bloom_bit(uint64_t addr, bool is_mmio) {
    const uint64_t h = (addr ^ (is_mmio ? 0x9E3779B97F4A7C15ULL : 0ULL)) * 0xBF58476D1CE4E5B9ULL;
    constexpr uint32_t kMask = static_cast<uint32_t>(sizeof(uintptr_t) * 8u - 1u);
    return uintptr_t{1} << (static_cast<uint32_t>(h >> 58) & kMask);
}

static inline void vm_ext_rebuild_bloom(VmExt& ext, uint32_t n) {
    uintptr_t b = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const VmIoEventEntry& e = ext.ioevents[i];
        b |= ioevent_bloom_bit(e.addr, (e.flags & abi::kIoEventMmio) != 0u);
    }
    __atomic_store_n(&ext.ioevent_bloom, b, __ATOMIC_RELEASE);
}

static kern::Table<VmExt> g_vm_ext;
uint32_t g_vm_ioevent_total = 0;

static inline void vm_ext_lock(VmExt& ext) {
    const hal::CpuId cpu = current_cpu();
    ext.vm_lock.lock_polling([cpu]() {
        service_pending_tlb_shootdown(cpu);
        service_cpu_reg_request(cpu);
        service_mailbox(cpu);
    });
}

bool vm_pa_has_ioevent(hal::PhysAddr pa) {
    if (pa == 0 || __atomic_load_n(&g_vm_ioevent_total, __ATOMIC_ACQUIRE) == 0u) return false;
    for (size_t i = 1; i < g_vm_ext.size(); ++i) {
        VmExt& ext = g_vm_ext[i];
        const uint32_t n = __atomic_load_n(&ext.ioevent_count, __ATOMIC_ACQUIRE);
        if (n == 0u) continue;
        vm_ext_lock(ext);
        const uint32_t cur_n = __atomic_load_n(&ext.ioevent_count, __ATOMIC_RELAXED);
        bool hit = false;
        for (uint32_t j = 0; j < cur_n && j < kMaxVmIoEvents; ++j) {
            if (ext.ioevents[j].futex_page_pa == pa) {
                hit = true;
                break;
            }
        }
        ext.vm_lock.unlock();
        if (hit) return true;
    }
    return false;
}

static void vm_ext_release(uint32_t vm_id) {
    if (vm_id == 0 || vm_id >= g_vm_ext.size()) return;
    VmExt& ext = g_vm_ext[vm_id];
    __atomic_store_n(&ext.ioevent_bloom, uintptr_t{0}, __ATOMIC_RELEASE);
    const uint32_t n = __atomic_exchange_n(&ext.ioevent_count, 0u, __ATOMIC_ACQ_REL);
    uint32_t freed_ev = 0;
    for (uint32_t i = 0; i < n && i < kMaxVmIoEvents; ++i) {
        if (ext.ioevents[i].futex_page_pa != 0) {
            g_pmm.free_page(ext.ioevents[i].futex_page_pa);
            ext.ioevents[i].futex_page_pa = 0;
            ext.ioevents[i].futex_kptr = nullptr;
            ++freed_ev;
        }
    }
    if (freed_ev > 0) __atomic_fetch_sub(&g_vm_ioevent_total, freed_ev, __ATOMIC_RELEASE);
    ext.vm_lock.reset();
}

static uint32_t g_next_vm_gen = 1u;

// Drops a reference of a VM (g_kern_lock held); the last one destroys it and lets go of its memory.
void vm_release(uint32_t vm_id) {
    if (vm_id == 0 || vm_id >= g_vms.size()) return;
    VmObject& vm = g_vms[vm_id];
    uint32_t cur = __atomic_load_n(&vm.refs, __ATOMIC_ACQUIRE);
    for (;;) {
        if (cur == 0u) return;
        if (__atomic_compare_exchange_n(&vm.refs, &cur, cur - 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            if (cur != 1u) return;
            break;
        }
    }
    __atomic_store_n(&vm.gen, 0u, __ATOMIC_RELEASE);
    VmObject dead = vm;
    vm = VmObject{};
    vm_ext_release(vm_id);
    for (uint32_t i = 0; i < dead.vcpu_count; ++i) vcpu_resume(vm_id, i);
    for (uint8_t i = 0; i < dead.pci_bdf_count; ++i) {
        const uint16_t bdf = dead.pci_bdfs[i];
        for (PciDevice& d : g_pci_devs) {
            const uint16_t dev_bdf = static_cast<uint16_t>((static_cast<uint16_t>(d.bus) << 8) |
                                                           (static_cast<uint16_t>(d.slot) << 3) | d.func);
            if (dev_bdf != bdf) continue;
            pci_stop_dma(d);
            agp_gart_unbound(d);
            pci_io_bars(d, d.owner_pid, false);
            d.owner_pid = 0;
            d.dma_pid = 0;
            d.driver[0] = '\0';
            break;
        }
    }
    g_hal->vm_destroy(*dead.hal);
    for (const uint32_t id : dead.shms) shm_unref(id, 1);
    dead.shms.release();
    dead.lazy.release();
    dead.vcpus.release();
}

static void vm_release_fast(uint32_t vm_id, VmObject* vm) {
    uint32_t cur = __atomic_load_n(&vm->refs, __ATOMIC_ACQUIRE);
    while (cur > 1u) {
        if (__atomic_compare_exchange_n(&vm->refs, &cur, cur - 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return;
        }
    }
    KernLockGuard guard;
    vm_release(vm_id);
}

// Counts a copied pipe, socket pair, capability, event set, or VM descriptor.
void retain_pipe_fd(const FdEntry& fd) {
    if (fd.kind == FdKind::kCap) { cap_retain(fd.service_idx); return; }
    if (fd.kind == FdKind::kEventSet) { event_set_retain(fd.service_idx); return; }
    if (fd.kind == FdKind::kVm) {
        if (fd.service_idx > 0 && fd.service_idx < g_vms.size())
            __atomic_fetch_add(&g_vms[fd.service_idx].refs, 1u, __ATOMIC_ACQ_REL);
        return;
    }
    Pipe* p = active_pipe(fd.service_idx);
    if (fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) { if (p) ++p->read_open; }
    if (fd.kind == FdKind::kPipeWrite) { if (p) ++p->write_open; }
    if (fd.kind == FdKind::kSocket) { if (Pipe* out = active_pipe(fd.server_fid)) ++out->write_open; }
}

// Closes the pipe ends, capability, event set, or VM behind a descriptor.
void close_pipe_fd(const FdEntry& fd) {
    if (fd.kind == FdKind::kCap) { cap_release(fd.service_idx); return; }
    if (fd.kind == FdKind::kEventSet) { event_set_release(fd.service_idx); return; }
    if (fd.kind == FdKind::kVm) {
        vm_release(fd.service_idx);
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
            g_services[i].owner_task_idx != process_idx()) {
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
    svc.trace_device = trace_device(svc);
    svc.owner_task_idx = static_cast<uint32_t>(process_idx());
    svc.last_client_slot = kNoTask;
    svc.head = 0;
    svc.tail = 0;
    svc.is_prefix = prefix;
    svc.supports_batch = (sqe.op_flags & abi::kServeBatch) != 0;
    svc.terminal = (sqe.op_flags & abi::kServeTerminal) != 0;
    svc.streaming = (sqe.op_flags & abi::kServeStreaming) != 0;
    svc.write_mode = (sqe.op_flags & abi::kServeWriteMode) != 0;
    svc.open_notify = notify;
    svc.polls = (sqe.op_flags & abi::kServePoll) != 0;
    svc.file_control = (sqe.op_flags & abi::kServeFileControl) != 0;
    svc.maps = (sqe.op_flags & abi::kServeMap) != 0;
    svc.files = (sqe.op_flags & abi::kServeFiles) != 0;
    svc.fs_space = (sqe.op_flags & abi::kServeFsSpace) != 0;
    svc.exec = (sqe.op_flags & abi::kServeExec) != 0;
    svc.open_at = (sqe.op_flags & abi::kServeOpenAt) != 0;
    svc.read_only = (sqe.op_flags & abi::kServeReadOnly) != 0;
    svc.mode = (sqe.offset & abi::kServeMode) != 0 ? static_cast<uint16_t>(sqe.offset & 0777u)
             : str_starts_with(path.data(), path.size(), "/dev/") ? uint16_t{0600} : uint16_t{0666};
    svc.uid = 0, svc.gid = static_cast<uint16_t>(sqe.offset >> 16);
    svc.block = (sqe.op_flags & abi::kServeBlock) != 0;
    svc.since = realtime().sec;
    svc.fs_type[0] = '\0';
    if (sqe.aux[0] != 0 && sqe.aux[1] > 0) {
        size_t flen = static_cast<size_t>(sqe.aux[1]);
        if (flen >= sizeof(svc.fs_type)) flen = sizeof(svc.fs_type) - 1;
        if (copy_from_user(svc.fs_type, static_cast<hal::VirtAddr>(sqe.aux[0]), flen)) {
            svc.fs_type[flen] = '\0';
        } else {
            svc.fs_type[0] = '\0';
        }
    }
    svc.active = true;
    return static_cast<int32_t>(i);
}

int32_t handle_bind(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    const Task& proc = process_of(t);
    if (proc.ns != 0 && !g_namespaces[proc.ns].roots.empty()) return abi::kErrPerm;
    kern::ByteBuf alias{}, target{};
    ByteBufGuard alias_guard{alias}, target_guard{target};
    int32_t rc = copy_path_arg(alias, sqe.addr, sqe.len);
    if (rc == abi::kErrOk) rc = copy_path_arg(target, sqe.aux[0], sqe.aux[1]);
    if (rc != abi::kErrOk) return rc;
    if (alias.data()[0] != '/' || target.data()[0] != '/') return abi::kErrInval;
    kern::String norm_alias, norm_target;
    if (!resolve_cwd_path(t, alias.data(), alias.size(), norm_alias) ||
        !resolve_cwd_path(t, target.data(), target.size(), norm_target)) {
        return abi::kErrInval;
    }
    Namespace* ns = (t->caps & kCapSuper) == 0 ? own_ns(process_of(t)) : g_namespaces.reserve(1) ? &g_namespaces[0] : nullptr;
    return ns && add_bind(*ns, norm_alias.c_str(), norm_alias.size(), norm_target.c_str(), norm_target.size())
               ? abi::kErrOk : abi::kErrNoMem;
}

void stamp_client(abi::IpcMsg& msg, const Task* t) { stamp_sender(msg, *t); }

void queue_note(uint32_t endpoint, ServiceEndpoint& svc, const ServiceNote& n) {
    abi::IpcMsg& msg = svc.at(svc.tail); // stamped: the credentials of the note
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = n.client_id;
    msg.client_uid = n.uid;
    msg.client_gid = n.gid;
    msg.client_caps = n.caps;
    msg.op = static_cast<uint32_t>(n.op);
    msg.fid = n.fid;
    msg.file_offset = n.token;
    ++svc.tail;
    trace(TraceEvent::Async, n.client_id, msg.req_id, endpoint, msg.op);
}

bool send_note(uint32_t svc_idx, const ServiceNote& n) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.late_notes.empty() || !svc.room()) return svc.late_notes.push_back(n) != nullptr;
    queue_note(svc_idx, svc, n);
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
            (void)send_note(fd.service_idx, ServiceNote{abi::OpCode::kDropLocks, t.pid, fd.server_fid, 0, t.uid, t.gid, t.caps});
        if (!last || fd.server_fid == 0) return;
    } else {
        for (size_t fi = 0; fi < t.fds.size(); ++fi) {
            const FdEntry& e = t.fds[fi];
            if (fi != fd_idx && service_of(e) == server && e.server_fid == fd.server_fid) return;
        }
    }
    // Different opens of the same PTY end share a fid but have separate poll tokens.
    (void)send_note(fd.service_idx, ServiceNote{abi::OpCode::kClose, svc.file_control ? t.pid : t.id,
                                               fd.server_fid, svc.polls ? fd.file : 0, t.uid, t.gid, t.caps});
}

// Closes what a descriptor names; tasks that poll it look again.
void close_entry(Task& t, size_t fd_idx) {
    event_sets_detach_fd(process_of(&t), static_cast<int32_t>(fd_idx));
    const FdEntry& fd = t.fds[fd_idx];
    if (fd.file != 0) wake_pollers(g_open_files[fd.file].ready.pollers, kPollAny);
    if (is_pipe(fd)) {
        close_pipe_fd(fd);
    } else if (fd.kind == FdKind::kService) {
        if (ServiceEndpoint* svc = service_of(fd)) wake_pollers(svc->ready.pollers, kPollAny);
        notify_service_close(t, fd_idx);
    } else {
        const bool last = release_open(fd);
        if (last && fd.kind == FdKind::kDevKcons) kcons_release(static_cast<int32_t>(t.pid));
        if (fd.kind == FdKind::kVm) {
            Task& leader = process_of(&t);
            if (__atomic_load_n(&leader.fast_vm_fd, __ATOMIC_RELAXED) == fd_idx) {
                __atomic_store_n(&leader.fast_vm_fd, UINT32_MAX, __ATOMIC_SEQ_CST);
                __atomic_store_n(&leader.fast_vm_gen, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&leader.fast_vm_id, 0u, __ATOMIC_RELEASE);
                __atomic_store_n(&leader.fast_vm_ptr, static_cast<VmObject*>(nullptr), __ATOMIC_RELEASE);
            }
        }
        if (fd.kind == FdKind::kCap || fd.kind == FdKind::kVm || fd.kind == FdKind::kEventSet) close_pipe_fd(fd);
    }
}

uint16_t pipe_events(const FdEntry& fd) {
    uint16_t rev = 0;
    auto readable = [&](const Pipe& p, bool connected = true) {
        if (p.used() > 0) rev |= abi::kPollIn;
        if (connected && p.write_open == 0) rev |= abi::kPollHup;
    };
    auto writable = [&](const Pipe& p, bool room_needs_reader) {
        if (p.space() >= kPipeBuf && (!room_needs_reader || p.read_open > 0)) rev |= abi::kPollOut;
        if (p.read_open == 0) rev |= abi::kPollHup;
    };
    if (const uint32_t fifo = named_pipe(fd)) {
        const Pipe& pipe = g_pipes[fifo - 1];
        if (fd.flags & abi::kOpenRead) readable(pipe, pipe.rendezvous != g_open_files[fd.file].fifo_seen);
        if (fd.flags & abi::kOpenWrite) writable(pipe, false);
        return rev;
    }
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
    if (!svc.polls || svc.owner_task_idx == process_of(t).slot) return nullptr;
    const bool own = svc.is_prefix || svc.open_notify;
    OpenFile* f = own ? open_file(fd) : nullptr;
    *no_memory = own && !f;
    if (*no_memory) return nullptr;
    Readiness& r = f ? f->ready : svc.ready;
    if (r.answer_by == 0) {
        *no_memory = !send_note(fd.service_idx, ServiceNote{abi::OpCode::kPoll, t->pid, fd.server_fid, fd.file, t->uid, t->gid, t->caps});
        if (*no_memory) return nullptr;
        r.answer_by = reply_deadline();
    }
    return &r;
}

static uint16_t eval_fd_readiness(Task* t, FdTable& fds, int32_t fd_num, uint32_t*& list, uint32_t*& out_list,
                                  uint64_t* answer_by, bool* no_memory) {
    list = out_list = nullptr;
    *no_memory = false;
    if (fd_num < 0 || !fds.open(static_cast<uint32_t>(fd_num))) return abi::kPollNval;
    FdEntry& fd = fds[static_cast<size_t>(fd_num)];
    if (const uint32_t fifo = named_pipe(fd)) {
        const uint16_t rev = pipe_events(fd);
        list = &g_pipes[fifo - 1u].pollers;
        return rev;
    }
    if (is_pipe(fd)) {
        const uint16_t rev = pipe_events(fd);
        if (Pipe* in = active_pipe(fd.service_idx)) list = &in->pollers;
        if (fd.kind == FdKind::kSocket) {
            if (Pipe* out = active_pipe(fd.server_fid)) out_list = &out->pollers;
        }
        return rev;
    }
    if (fd.kind == FdKind::kProcStatus) {
        if (Task* of = status_task(fd); of && !is_over(*of)) {
            list = &of->pollers;
            return 0;
        }
        return abi::kPollIn | abi::kPollHup;
    }
    if (fd.kind == FdKind::kEventSet) {
        if (fd.service_idx > 0 && fd.service_idx <= g_event_sets.size()) {
            EventSet& es = g_event_sets[fd.service_idx - 1u];
            if (es.refs > 0) {
                list = &es.pollers;
                return es.ready_head != 0 ? abi::kPollIn : 0u;
            }
        }
        return abi::kPollNval;
    }
    if (Readiness* r = file_readiness(t, fd, no_memory)) {
        list = &r->pollers;
        if (!r->known && answer_by && !has_passed(r->answer_by) && r->answer_by > *answer_by) *answer_by = r->answer_by;
        return r->events;
    }
    if (*no_memory) return 0;
    uint16_t rev = abi::kPollIn;
    if (ServiceEndpoint* svc = service_of(fd); svc && svc->room()) rev |= abi::kPollOut;
    return rev;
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
            uint32_t *list = nullptr, *out_list = nullptr;
            bool no_memory = false;
            const uint16_t rev = eval_fd_readiness(t, fds, p.fd, list, out_list, answer_by, &no_memory);
            if (no_memory) return abi::kErrNoMem;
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

static bool event_watch_attach(Task* t, EventSet& set, uint32_t wid, uint64_t* answer_by) {
    EventWatch& ew = g_event_watches[wid - 1u];
    event_watch_unlink_waits(ew);
    uint32_t *list = nullptr, *out_list = nullptr;
    bool no_memory = false;
    const uint16_t rev = eval_fd_readiness(t, process_of(t).fds, ew.fd, list, out_list, answer_by, &no_memory);
    if (no_memory) return false;
    const uint16_t wanted = static_cast<uint16_t>((ew.events & (abi::kPollIn | abi::kPollOut)) | abi::kPollHup | abi::kPollNval);
    const uint16_t in_events = out_list ? static_cast<uint16_t>(wanted & ~abi::kPollOut) : wanted;
    const uint16_t out_events = static_cast<uint16_t>(wanted & ~abi::kPollIn);
    if (list) {
        ew.wait_in = alloc_poll_wait(*list, kPollWaitEventWatch | wid, in_events, 0);
        if (ew.wait_in == 0) return false;
    }
    if (out_list) {
        ew.wait_out = alloc_poll_wait(*out_list, kPollWaitEventWatch | wid, out_events, 0);
        if (ew.wait_out == 0) {
            event_watch_unlink_waits(ew);
            return false;
        }
    }
    if (ew.armed && (rev & wanted) != 0) event_watch_ready_push(set, wid);
    return true;
}

int32_t handle_event_set(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const uint32_t op = sqe.op_flags;
    if (op == abi::kEventSetCreate) {
        if ((sqe.aux[0] & ~static_cast<uint64_t>(abi::kOpenCloseOnExec)) != 0) return abi::kErrInval;
        size_t idx = 0;
        while (idx < g_event_sets.size() && g_event_sets[idx].refs != 0) ++idx;
        if (!g_event_sets.reserve(idx + 1u)) return abi::kErrNoMem;
        EventSet& set = g_event_sets[idx];
        set.refs = 1u;
        set.owner_slot = static_cast<uint32_t>(process_idx());
        set.owner_pid = process_of(t).pid;
        ++process_of(t).event_sets_owned;
        set.ready_head = set.ready_tail = set.pollers = 0;
        set.watches.clear();
        const uint32_t set_id = static_cast<uint32_t>(idx + 1u);
        const int32_t fd = alloc_fd(t, FdKind::kEventSet, set_id, static_cast<uint32_t>(sqe.aux[0]));
        if (fd < 0) {
            event_set_release(set_id);
            return fd;
        }
        return fd;
    }

    FdTable& fds = process_of(t).fds;
    if (!fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& sfd = fds[sqe.handle];
    if (sfd.kind != FdKind::kEventSet || sfd.service_idx == 0 || sfd.service_idx > g_event_sets.size()) return abi::kErrInval;
    const uint32_t set_id = sfd.service_idx;
    EventSet& set = g_event_sets[set_id - 1u];
    if (set.refs == 0 || set.owner_slot != process_idx() || set.owner_pid != process_of(t).pid) return abi::kErrPerm;

    if (op == abi::kEventSetAdd || op == abi::kEventSetMod || op == abi::kEventSetDel) {
        const int32_t target_fd = static_cast<int32_t>(sqe.aux[0]);
        if (target_fd < 0 || static_cast<uint32_t>(target_fd) == sqe.handle) return abi::kErrInval;
        if (op != abi::kEventSetDel && !fds.open(static_cast<uint32_t>(target_fd))) return abi::kErrBadFd;
        const size_t pos = event_set_find_watch(set, target_fd);
        const bool exists = pos < set.watches.size() && g_event_watches[set.watches[pos] - 1u].fd == target_fd;
        if (op == abi::kEventSetDel) {
            if (!exists) return abi::kErrNoEnt;
            const uint32_t wid = set.watches[pos];
            set.watches.erase(pos);
            event_watch_free(set, wid);
            return abi::kErrOk;
        }
        const uint16_t ev_mask = static_cast<uint16_t>(sqe.aux[1] & (abi::kPollIn | abi::kPollOut | abi::kPollHup | abi::kPollEdge | abi::kPollOneShot));
        if (op == abi::kEventSetMod) {
            if (!exists) return abi::kErrNoEnt;
            const uint32_t wid = set.watches[pos];
            EventWatch& ew = g_event_watches[wid - 1u];
            ew.events = ev_mask;
            ew.user_data = sqe.offset;
            ew.armed = 1;
            event_watch_ready_unlink(set, wid);
            if (!event_watch_attach(t, set, wid, nullptr)) return abi::kErrNoMem;
            if (set.ready_head != 0) {
                for_waiters(WaitOn::kEventSet, set_id, [](Task& wt) {
                    wt.set_state(TaskState::kRunnable);
                    kick_idle_cpu_for(wt.slot);
                    return true;
                });
                if (set.pollers != 0) wake_pollers(set.pollers, abi::kPollIn);
            }
            return abi::kErrOk;
        }
        // kEventSetAdd
        if (exists) return abi::kErrExists;
        if (set.watches.size() >= g_fd_limit) return abi::kErrNoMem;
        if (g_event_watches_free == 0) {
            const size_t first = g_event_watches.size();
            if (!g_event_watches.reserve(first + 1u)) return abi::kErrNoMem;
            for (size_t i = g_event_watches.size(); i > first; --i) {
                g_event_watches[i - 1u].ready_next = g_event_watches_free;
                g_event_watches_free = static_cast<uint32_t>(i);
            }
        }
        const uint32_t wid = g_event_watches_free;
        g_event_watches_free = g_event_watches[wid - 1u].ready_next;
        g_event_watches[wid - 1u] = EventWatch{set_id, target_fd, ev_mask, 1, 0, sqe.offset, 0, 0, 0, 0};
        if (!set.watches.insert(pos, wid)) {
            g_event_watches[wid - 1u] = EventWatch{};
            g_event_watches[wid - 1u].ready_next = g_event_watches_free;
            g_event_watches_free = wid;
            return abi::kErrNoMem;
        }
        if (!event_watch_attach(t, set, wid, nullptr)) {
            set.watches.erase(pos);
            event_watch_free(set, wid);
            return abi::kErrNoMem;
        }
        if (set.ready_head != 0) {
            for_waiters(WaitOn::kEventSet, set_id, [](Task& wt) {
                wt.set_state(TaskState::kRunnable);
                kick_idle_cpu_for(wt.slot);
                return true;
            });
            if (set.pollers != 0) wake_pollers(set.pollers, abi::kPollIn);
        }
        return abi::kErrOk;
    }

    if (op == abi::kEventSetWait) {
        const auto ended = [t](int32_t status) {
            t->poll_until = t->sleep_until = 0;
            return status;
        };
        if (sqe.len == 0 || sqe.len > g_fd_limit || sqe.addr == 0) return ended(abi::kErrInval);
        if (t->poll_interrupted && !t->in_signal) {
            t->poll_interrupted = false;
            return ended(abi::kErrIntr);
        }
        constexpr uint64_t kPassed = 1, kNever = ~uint64_t{0};
        const uint32_t timeout_ms = static_cast<uint32_t>(sqe.aux[0]);
        if (t->poll_until == 0) {
            t->poll_until = timeout_ms == 0 ? kPassed : timeout_ms == abi::kPollForever ? kNever : time_after_ms(timeout_ms);
        }
        // Snapshot the current ready queue so level-triggered re-queues happen after this pass (O(ready)).
        uint32_t cur = set.ready_head;
        set.ready_head = set.ready_tail = 0;
        uint32_t requeue_head = 0, requeue_tail = 0;
        auto push_requeue = [&](uint32_t wid) {
            EventWatch& ew = g_event_watches[wid - 1u];
            ew.ready_prev = requeue_tail;
            ew.ready_next = 0;
            if (requeue_tail) g_event_watches[requeue_tail - 1u].ready_next = wid;
            else requeue_head = wid;
            requeue_tail = wid;
            ew.in_ready = 1;
        };
        abi::EventItem batch[16];
        uint32_t batch_wids[16]{};
        size_t batch_n = 0, emitted = 0;
        uint64_t wake_at = 0;
        auto flush_batch = [&]() -> bool {
            if (batch_n == 0) return true;
            const hal::VirtAddr dst = static_cast<hal::VirtAddr>(sqe.addr + (emitted - batch_n) * sizeof(abi::EventItem));
            const bool ok = copy_to_user(dst, batch, batch_n * sizeof(abi::EventItem));
            batch_n = 0;
            return ok;
        };
        bool copy_err = false;
        while (cur != 0) {
            const uint32_t wid = cur;
            EventWatch& ew = g_event_watches[wid - 1u];
            cur = ew.ready_next;
            ew.ready_prev = ew.ready_next = 0;
            ew.in_ready = 0;
            if (emitted >= sqe.len || copy_err) {
                push_requeue(wid);
                continue;
            }
            if (!ew.armed) continue;
            uint32_t *l1 = nullptr, *l2 = nullptr;
            bool no_mem = false;
            const uint16_t live = eval_fd_readiness(t, fds, ew.fd, l1, l2, &wake_at, &no_mem);
            const uint16_t wanted = static_cast<uint16_t>((ew.events & (abi::kPollIn | abi::kPollOut)) | abi::kPollHup | abi::kPollNval);
            const uint16_t got = static_cast<uint16_t>(live & wanted);
            if (got == 0) continue;
            batch[batch_n] = abi::EventItem{ew.user_data, ew.fd, got, 0};
            batch_wids[batch_n] = wid;
            ++batch_n;
            ++emitted;
            if (batch_n == 16u) {
                const size_t pending_n = batch_n;
                if (!flush_batch()) {
                    copy_err = true;
                    for (size_t bi = 0; bi < pending_n; ++bi) push_requeue(batch_wids[bi]);
                } else {
                    for (size_t bi = 0; bi < pending_n; ++bi) {
                        EventWatch& bew = g_event_watches[batch_wids[bi] - 1u];
                        if ((bew.events & abi::kPollOneShot) != 0) bew.armed = 0;
                        else if ((bew.events & abi::kPollEdge) == 0) push_requeue(batch_wids[bi]);
                    }
                }
            }
        }
        if (batch_n > 0) {
            const uint32_t pending_n = batch_n;
            if (copy_err || !flush_batch()) {
                copy_err = true;
                for (uint32_t bi = 0; bi < pending_n; ++bi) push_requeue(batch_wids[bi]);
            } else {
                for (uint32_t bi = 0; bi < pending_n; ++bi) {
                    EventWatch& bew = g_event_watches[batch_wids[bi] - 1u];
                    if ((bew.events & abi::kPollOneShot) != 0) bew.armed = 0;
                    else if ((bew.events & abi::kPollEdge) == 0) push_requeue(batch_wids[bi]);
                }
            }
        }
        // Re-append deferred/level-triggered items to the tail of set.ready_head (preserving any new arrivals).
        if (requeue_head != 0) {
            if (set.ready_tail != 0) {
                g_event_watches[set.ready_tail - 1u].ready_next = requeue_head;
                g_event_watches[requeue_head - 1u].ready_prev = set.ready_tail;
                set.ready_tail = requeue_tail;
            } else {
                set.ready_head = requeue_head;
                set.ready_tail = requeue_tail;
            }
        }
        if (copy_err) return ended(abi::kErrPerm);
        const bool over = emitted != 0 || has_passed(t->poll_until);
        if (over && (emitted != 0 || wake_at == 0)) return ended(static_cast<int32_t>(emitted));
        if (!over) wake_at = t->poll_until == kNever ? 0 : t->poll_until;
        t->sleep_until = wake_at;
        t->sleep_call = TimedCall::of(sqe);
        t->sleep_lazy = false;
        note_task_deadline(*t, wake_at);
        t->wait_on(WaitOn::kEventSet, set_id);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return abi::kErrInval;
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
            process_of(current_task()).fds.drop(static_cast<uint32_t>(installed_fd));
        }
        return abi::kErrPerm;
    }
    if ((msg.reserved & abi::kIpcFlagPassFd) != 0 && installed_fd < 0) {
        cap_release(passed_cap);
    }
    if (tracing()) trace_service(svc, msg, endpoint);
    ++svc.head;
    if (!svc.late_notes.empty()) {
        queue_note(endpoint, svc, svc.late_notes[0]);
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
    if (va % alignof(uint32_t) != 0 || va < g_boot->user_vbase || va + 4 > g_boot->user_vbase + g_boot->user_vsize) return false;
    const kern::ShmRef* r = process_of(t).vm.shm_overlap(va, va + 4, g_boot->page_size);
    *key = r ? FutexKey{(va - r->va) | 1u, r->id} : FutexKey{va, 0u};
    return true;
}

// Wait list entry of a futex; different ones may share it.
uint64_t futex_id(const Task& t, const FutexKey& key) {
    return key.shm ? (static_cast<uint64_t>(key.shm) << 32) ^ key.va : (static_cast<uint64_t>(t.aspace) << 48) ^ key.va;
}

bool task_has_more_ipc(uint32_t owner_slot) {
    return any_ready_service([&](const ServiceEndpoint& svc) { return svc.owner_task_idx == owner_slot; });
}

// Counts a waiter before it reads the word: who changes the word later and looks without the lock sees the count. The fence is for
// machines where an atomic addition does not order the next load.
struct FutexProbe {
    WaitList* bucket = nullptr;
    void enter(WaitList& b) {
        bucket = &b;
        __atomic_fetch_add(&g_futex_waiter_count, 1u, __ATOMIC_SEQ_CST);
        __atomic_fetch_add(&b.probes, 1u, __ATOMIC_SEQ_CST);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }
    ~FutexProbe() {
        if (!bucket) return;
        __atomic_fetch_sub(&bucket->probes, 1u, __ATOMIC_RELEASE);
        __atomic_fetch_sub(&g_futex_waiter_count, 1u, __ATOMIC_RELEASE);
    }
};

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
            const int32_t res = dequeue_ipc_msg(static_cast<uint32_t>(oldest), static_cast<hal::VirtAddr>(sqe.addr));
            if (res > 0 && task_has_more_ipc(process_idx())) t->cqe_flags |= abi::kCqeFlagMore;
            return ended(res);
        }
        const bool kcons_owner = __atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE) == static_cast<int32_t>(t->pid);
        if (kcons_owner) g_kcons_waiting = false;
        const bool wake_klog = kcons_owner && (sqe.op_flags & abi::kIpcRecvWakeKlog) != 0;
        if (wake_klog && __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u) return ended(0);
        const bool wake_clock = (sqe.op_flags & abi::kIpcRecvWakeClock) != 0;
        t->blocked_clock = false;
        if (wake_clock && t->clock_seen != g_clock_sets) {
            t->clock_seen = g_clock_sets;
            return ended(0);
        }
        if ((sqe.op_flags & abi::kIpcRecvNoWait) != 0) {
            return ended(abi::kErrAgain); // Non-blocking poll for batched server drain
        }
        // The re-run after the timer ended the wait reports the timeout instead of blocking anew
        const bool timed = (sqe.op_flags & abi::kIpcRecvTimeout) != 0 && sqe.aux[1] != 0;
        if (timed && has_passed(t->sleep_until)) {
            t->blocked_svc_idx = -1;
            return ended(abi::kErrAgain);
        }
        FutexProbe probe;
        FutexKey futex{};
        if ((sqe.op_flags & abi::kIpcRecvWakeFutex) != 0) {
            uint32_t cur = 0;
            if (!futex_key(t, sqe.aux[2], &futex)) return abi::kErrInval;
            probe.enter(wait_list(WaitOn::kFutex, futex_id(*t, futex)));
            if (!copy_from_user(&cur, static_cast<hal::VirtAddr>(sqe.aux[2]), sizeof(cur))) return abi::kErrInval;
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
        t->blocked_clock = wake_clock;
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
    if (sqe.aux[0] == abi::kReplyQuery) return waiting_client(sqe.handle, static_cast<uint32_t>(process_idx())) ? 1 : 0;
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
    const Task& proc = process_of(t);
    if (sqe.op_flags == abi::kCapMint) {
        const uint32_t cap_id = cap_mint_obj(proc.pid, proc.id_round, sqe.aux[0], static_cast<uint32_t>(sqe.aux[1]));
        if (cap_id == 0) return abi::kErrNoMem;
        const int32_t fd = alloc_fd(t, FdKind::kCap, cap_id, abi::kOpenCloseOnExec);
        if (fd < 0) {
            cap_release(cap_id);
            return fd;
        }
        return fd;
    }
    if (sqe.op_flags == abi::kCapInspect) {
        if (!proc.fds.open(sqe.handle)) return abi::kErrBadFd;
        const FdEntry& fe = proc.fds[sqe.handle];
        if (fe.kind != FdKind::kCap || fe.service_idx == 0 || fe.service_idx >= g_cap_objs.size()) return abi::kErrInval;
        const CapObj& cap = g_cap_objs[fe.service_idx];
        if (cap.refs == 0 || cap.issuer_pid != proc.pid || cap.issuer_round != proc.id_round) return abi::kErrPerm;
        if (sqe.addr != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &cap.tag, sizeof(cap.tag))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(cap.rights & 0x7FFFFFFFu);
    }
    if (sqe.op_flags == abi::kCapDerive) {
        if (!proc.fds.open(sqe.handle)) return abi::kErrBadFd;
        const FdEntry& fe = proc.fds[sqe.handle];
        if (fe.kind != FdKind::kCap || fe.service_idx == 0 || fe.service_idx >= g_cap_objs.size()) return abi::kErrInval;
        const CapObj src = g_cap_objs[fe.service_idx];
        if (src.refs == 0) return abi::kErrInval;
        const uint32_t attenuated = src.rights & static_cast<uint32_t>(sqe.aux[1]);
        const uint32_t cap_id = cap_mint_obj(src.issuer_pid, src.issuer_round, src.tag, attenuated);
        if (cap_id == 0) return abi::kErrNoMem;
        const int32_t fd = alloc_fd(t, FdKind::kCap, cap_id, abi::kOpenCloseOnExec);
        if (fd < 0) {
            cap_release(cap_id);
            return fd;
        }
        return fd;
    }
    return abi::kErrInval;
}

// VM limits and helpers (kMaxVmVcpus defined in internal.h)

static uint64_t vm_max_gpa() {
    abi::VmCaps caps{};
    if (g_hal->vm_query && g_hal->vm_query(&caps) && caps.max_gpa != 0) return caps.max_gpa;
    return sizeof(uintptr_t) == 8 ? (1ULL << 48) : (1ULL << 32);
}

static void vcpu_prune_resumer(VcpuObject& v) {
    if (v.resumer == 0u) return;
    const uint32_t rslot = v.resumer - 1u;
    if (rslot >= g_task_count) {
        v.resumer = 0;
        v.limit_at = 0;
        v.limit_tick = 0;
        return;
    }
    const Task& owner = g_tasks[rslot];
    if (owner.state == TaskState::kUnused || owner.state == TaskState::kExited || owner.ending) {
        v.resumer = 0;
        v.limit_at = 0;
        v.limit_tick = 0;
    }
}

static bool vm_claim_all_vcpus(VmObject& vm, uint32_t& claimed) {
    claimed = 0;
    for (uint32_t i = 0; i < vm.vcpu_count; ++i) {
        vcpu_prune_resumer(vm.vcpus[i]);
        if (__atomic_load_n(&vm.vcpus[i].resumer, __ATOMIC_ACQUIRE) != 0u) {
            for (uint32_t j = 0; j < claimed; ++j) __atomic_store_n(&vm.vcpus[j].running, false, __ATOMIC_RELEASE);
            claimed = 0;
            return false;
        }
        bool exp = false;
        if (!__atomic_compare_exchange_n(&vm.vcpus[i].running, &exp, true, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            for (uint32_t j = 0; j < claimed; ++j) __atomic_store_n(&vm.vcpus[j].running, false, __ATOMIC_RELEASE);
            claimed = 0;
            return false;
        }
        ++claimed;
    }
    return true;
}

static void vm_release_all_vcpus(VmObject& vm, uint32_t claimed) {
    for (uint32_t j = 0; j < claimed; ++j) __atomic_store_n(&vm.vcpus[j].running, false, __ATOMIC_RELEASE);
}

// Adds a vCPU to the VM and returns its number.
int32_t vm_add_vcpu(VmObject& vm) {
    if (!g_hal->vcpu_create) return abi::kErrNotImpl;
    if (vm.vcpu_count >= kMaxVmVcpus) return abi::kErrNoMem;
    if (!vm.vcpus.reserve(vm.vcpu_count + 1u)) return abi::kErrNoMem;
    hal::Vcpu* v = g_hal->vcpu_create(*vm.hal);
    if (!v) return abi::kErrNoMem;
    VcpuObject o{};
    o.hal = v;
    const uint32_t idx = vm.vcpu_count;
    vm.vcpus[idx] = o;
    vm.fast_vcpus[idx] = &vm.vcpus[idx];
    __atomic_store_n(&vm.vcpu_count, idx + 1u, __ATOMIC_RELEASE);
    return static_cast<int32_t>(idx);
}

// Makes the vCPUs that are in the guest leave it, so that none uses an old mapping of its memory.
void vm_sync(VmObject& vm) {
    const hal::CpuId me = current_cpu();
    for (uint32_t i = 0; i < vm.vcpu_count; ++i) {
        VcpuObject& v = vm.vcpus[i];
        const uint32_t entry = __atomic_load_n(&v.entries, __ATOMIC_SEQ_CST), cpu = __atomic_load_n(&v.cpu, __ATOMIC_SEQ_CST);
        if (cpu == 0) continue;
        if (g_hal->ipi_send) g_hal->ipi_send(cpu - 1u);
        while (__atomic_load_n(&v.cpu, __ATOMIC_ACQUIRE) != 0 && __atomic_load_n(&v.entries, __ATOMIC_ACQUIRE) == entry) {
            service_pending_tlb_shootdown(me);
            service_cpu_reg_request(me);
            service_mailbox(me);
            kern::cpu_relax();
        }
    }
}

uint32_t vm_shm_refs(uint32_t shm_id) {
    uint32_t n = 0;
    for (size_t i = 0; i < g_vms.size(); ++i)
        for (const uint32_t id : g_vms[i].shms) n += id == shm_id;
    return n;
}

static void vm_update_lazy_snap(VmObject& vm);

// Takes pages of a lazy object away from all guests; they may come back.
bool vm_unmap_shm(uint32_t shm_id, size_t first, size_t pages) {
    bool all_ok = true;
    for (size_t i = 0; i < g_vms.size(); ++i) {
        if (g_vms[i].refs == 0 || !g_vms[i].hal) continue;
        bool any = false;
        for (const VmLazyRange& m : g_vms[i].lazy) {
            const size_t lo = first > m.first ? first : m.first, end = first + pages, m_end = m.first + m.pages, hi = end < m_end ? end : m_end;
            if (m.shm_id != shm_id || lo >= hi) continue;
            any = true;
            // hpa == 0, writable == true permits zapping a 2 MiB PDE on split OOM for lazy-only memory.
            if (!g_hal->vm_map(*g_vms[i].hal, m.gpa + static_cast<uint64_t>(lo - m.first) * 4096u, 0, hi - lo, true)) all_ok = false;
        }
        if (any) {
            vm_update_lazy_snap(g_vms[i]);
            vm_sync(g_vms[i]);
        }
    }
    return all_ok;
}

bool vm_has_dma_shm(uint32_t shm_id) {
    for (size_t i = 0; i < g_vms.size(); ++i) {
        if (g_vms[i].refs == 0 || !g_vms[i].has_pci) continue;
        for (uint32_t sid : g_vms[i].shms) {
            if (sid == shm_id) return true;
        }
    }
    return false;
}

// Forces all live VMs mapping shm_id to drop writable translations so writes re-fault through CoW vm_fill().
void vm_cow_protect_shm(uint32_t shm_id) {
    for (size_t i = 0; i < g_vms.size(); ++i) {
        if (g_vms[i].refs == 0 || !g_vms[i].hal) continue;
        bool any = false;
        for (const VmLazyRange& m : g_vms[i].lazy) {
            if (m.shm_id != shm_id || !m.writable) continue;
            (void)g_hal->vm_map(*g_vms[i].hal, m.gpa, 0, m.pages, true);
            any = true;
        }
        if (any) {
            vm_update_lazy_snap(g_vms[i]);
            vm_sync(g_vms[i]);
        }
    }
}

// Something else is at these addresses now.
static bool vm_cut_lazy(VmObject& vm, uint64_t gpa, uint64_t pages) {
    if (pages == 0) return true;
    if (pages > (~uint64_t{0} - gpa) / 4096u) return false;
    const uint64_t end = gpa + pages * 4096u;
    for (size_t i = 0; i < vm.lazy.size();) {
        const VmLazyRange m = vm.lazy[i];
        const uint64_t m_end = m.gpa + static_cast<uint64_t>(m.pages) * 4096u;
        if (end <= m.gpa || gpa >= m_end) {
            ++i;
            continue;
        }
        VmLazyRange below = m, above = m;
        below.pages = gpa > m.gpa ? static_cast<size_t>((gpa - m.gpa) / 4096u) : 0;
        above.pages = m_end > end ? static_cast<size_t>((m_end - end) / 4096u) : 0;
        above.gpa = end, above.first += m.pages - above.pages;
        if (below.pages && above.pages && !vm.lazy.reserve(vm.lazy.size() + 1u)) return false;
        if (below.pages) vm.lazy[i++] = below;
        if (above.pages && !below.pages) vm.lazy[i++] = above;
        else if (above.pages) vm.lazy.insert(i++, above);
        else if (!below.pages) vm.lazy.erase(i);
    }
    return true;
}

void* call_pin_kptr(Task* t);

// After an access of the guest to memory that is not mapped (or a write to a CoW read-only page): 1 if mapped, 0 if none belongs there
static int32_t vm_fill(VmObject& vm, uint64_t gpa, bool write) {
    for (const VmLazyRange& m : vm.lazy) {
        if (gpa < m.gpa || gpa - m.gpa >= static_cast<uint64_t>(m.pages) * 4096u) continue;
        if (write && !m.writable) return 0;
        const size_t page = m.first + static_cast<size_t>((gpa - m.gpa) / 4096u), block = page & ~(kShmBlock - 1u);
        hal::PhysAddr pa = shm_page_pa(m.shm_id, page);
        if (pa == 0) return abi::kErrNoMem;
        bool is_cow = false;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            const ShmObject* o = shm_obj_locked(m.shm_id);
            if (!o) return abi::kErrNoMem;
            is_cow = o->cow;
        }
        if (is_cow) {
            if (write && g_pmm.ref_count(pa) > 1u) {
                const int32_t rc = shm_cow_break(m.shm_id, page, &pa);
                if (rc < 0) return rc;
                if (rc == 0 || pa == 0) return abi::kErrNoMem;
            }
            const bool map_writable = m.writable && g_pmm.ref_count(pa) <= 1u;
            const uint64_t page_gpa = m.gpa + static_cast<uint64_t>(page - m.first) * 4096u;
            if (!g_hal->vm_map(*vm.hal, page_gpa, pa, 1u, map_writable)) return abi::kErrNoMem;
            if (write) vm_sync(vm);
            return 1;
        }
        size_t first = page;
        size_t count = 1u;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            const ShmObject* o = shm_obj_locked(m.shm_id);
            if (!o) return abi::kErrNoMem;
            bool whole = block >= m.first && block + kShmBlock <= m.first + m.pages && block + kShmBlock <= o->npages;
            for (size_t i = 0; whole && i < kShmBlock; ++i) {
                const hal::PhysAddr bpa = o->page(block + i);
                whole = bpa != 0 && bpa + static_cast<hal::PhysAddr>(page - block) * 4096u ==
                                        pa + static_cast<hal::PhysAddr>(i) * 4096u;
            }
            if (whole) {
                first = block;
                count = kShmBlock;
            } else {
                const size_t lo = block > m.first ? block : m.first;
                size_t hi = block + kShmBlock;
                if (m.first + m.pages < hi) hi = m.first + m.pages;
                if (o->npages < hi) hi = o->npages;
                size_t run_lo = page;
                while (run_lo > lo) {
                    const size_t prev = run_lo - 1u;
                    const hal::PhysAddr prev_pa = o->page(prev);
                    if (prev_pa == 0 || prev_pa + static_cast<hal::PhysAddr>(page - prev) * 4096u != pa) break;
                    run_lo = prev;
                }
                size_t run_hi = page + 1u;
                while (run_hi < hi) {
                    const hal::PhysAddr next_pa = o->page(run_hi);
                    if (next_pa == 0 || next_pa != pa + static_cast<hal::PhysAddr>(run_hi - page) * 4096u) break;
                    ++run_hi;
                }
                first = run_lo;
                count = run_hi - run_lo;
            }
        }
        pa -= static_cast<hal::PhysAddr>(page - first) * 4096u;
        return g_hal->vm_map(*vm.hal, m.gpa + static_cast<uint64_t>(first - m.first) * 4096u, pa, count, m.writable) ? 1 : abi::kErrNoMem;
    }
    return 0;
}

static void vm_update_lazy_snap(VmObject& vm) {
    __atomic_store_n(&vm.lazy_seq, vm.lazy_seq + 1u, __ATOMIC_RELEASE);
    uint32_t out_n = 0;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        for (size_t i = 0; i < vm.lazy.size(); ++i) {
            const ShmObject* o = shm_obj_locked(vm.lazy[i].shm_id);
            if (!o || (!o->lazy && !o->cow)) continue;
            if (out_n < kMaxVmLazySnap) {
                vm.lazy_snap[out_n] = VmLazyBounds{vm.lazy[i].gpa, vm.lazy[i].gpa + static_cast<uint64_t>(vm.lazy[i].pages) * 4096u};
            }
            ++out_n;
        }
    }
    vm.lazy_snap_count = out_n;
    __atomic_store_n(&vm.lazy_seq, vm.lazy_seq + 1u, __ATOMIC_RELEASE);
}

static bool vm_gpa_maybe_lazy(const VmObject& vm, uint64_t gpa) {
    const uint32_t seq1 = __atomic_load_n(&vm.lazy_seq, __ATOMIC_ACQUIRE);
    if ((seq1 & 1u) != 0u) return true;
    const uint32_t n = vm.lazy_snap_count;
    if (n > kMaxVmLazySnap) return true;
    bool hit = false;
    for (uint32_t i = 0; i < n; ++i) {
        if (gpa >= vm.lazy_snap[i].lo && gpa < vm.lazy_snap[i].hi) {
            hit = true;
            break;
        }
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (__atomic_load_n(&vm.lazy_seq, __ATOMIC_RELAXED) != seq1) return true;
    return hit;
}

int32_t vm_map_shm(Task* t, VmObject& vm, const abi::VmMapReq& req) {
    if (!g_hal->vm_map) return abi::kErrNotImpl;
    if ((req.flags & ~(abi::kVmMapWritable | abi::kVmMapNone)) != 0u) return abi::kErrInval;
    if (((req.gpa | req.offset) & 0xFFFu) != 0) return abi::kErrInval;
    const uint64_t max_gpa = vm_max_gpa();
    if (req.gpa >= max_gpa) return abi::kErrInval;
    if (req.flags & abi::kVmMapNone) {
        const uint64_t pages = req.size / 4096u + ((req.size & 0xFFFu) != 0);
        if (pages == 0u) return abi::kErrOk;
        if (pages > (max_gpa - req.gpa) / 4096u || pages > (~size_t{0}) / 4096u) return abi::kErrInval;
        if (!vm.lazy.reserve(vm.lazy.size() + 1u)) return abi::kErrNoMem;
        const bool ok = g_hal->vm_map(*vm.hal, req.gpa, 0, static_cast<size_t>(pages), false);
        if (ok) {
            (void)vm_cut_lazy(vm, req.gpa, pages);
            vm_update_lazy_snap(vm);
        }
        vm_sync(vm);
        return ok ? abi::kErrOk : abi::kErrInval;
    }
    bool ok = false;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        ShmObject* o = shm_obj_locked(req.shm_id);
        if (!o) return abi::kErrNoEnt;
        if (o->owner != process_of(t).pid && !shm_can_access_locked(process_of(t).slot, req.shm_id) &&
            (t->caps & kCapSuper) == 0) return abi::kErrPerm;
        if ((req.flags & abi::kVmMapWritable) && o->sealed) return abi::kErrPerm;
        if ((o->lazy || o->cow) && vm.has_pci) return abi::kErrInval;
        const uint64_t first = req.offset / 4096u;
        if (first >= o->npages) return abi::kErrInval;
        const uint64_t npages = req.size > 0 ? req.size / 4096u + ((req.size & 0xFFFu) != 0) : o->npages - first;
        if (npages == 0u || npages > o->npages - first || npages > (max_gpa - req.gpa) / 4096u ||
            npages > (~size_t{0}) / 4096u) return abi::kErrInval;
        if (!vm.lazy.reserve(vm.lazy.size() + 2u)) return abi::kErrNoMem;
        bool held = false;
        for (const uint32_t id : vm.shms) held |= id == req.shm_id;
        if (!held) {
            if (!vm.shms.push_back(req.shm_id)) return abi::kErrNoMem;
            ++o->refs;
        }
        const bool req_writable = (req.flags & abi::kVmMapWritable) != 0;
        if (o->lazy) {
            ok = g_hal->vm_map(*vm.hal, req.gpa, 0, static_cast<size_t>(npages), false);
            if (ok) {
                (void)vm_cut_lazy(vm, req.gpa, npages);
                ok = vm.lazy.push_back({req.gpa, static_cast<size_t>(first), static_cast<size_t>(npages), req.shm_id, req_writable});
            }
        } else if (o->cow) {
            ok = true;
            uint64_t mapped = 0;
            for (uint64_t p = 0; ok && p < npages; ++p) {
                const hal::PhysAddr pa = o->page(static_cast<size_t>(first + p));
                const bool page_writable = req_writable && g_pmm.ref_count(pa) <= 1u;
                ok = g_hal->vm_map(*vm.hal, req.gpa + p * 4096u, pa, 1u, page_writable);
                if (ok) mapped = p + 1u;
            }
            if (ok) {
                (void)vm_cut_lazy(vm, req.gpa, npages);
                ok = vm.lazy.push_back({req.gpa, static_cast<size_t>(first), static_cast<size_t>(npages), req.shm_id, req_writable});
            } else if (mapped > 0) {
                (void)g_hal->vm_map(*vm.hal, req.gpa, 0, static_cast<size_t>(mapped), false);
            }
        } else {
            ok = true;
            uint64_t mapped = 0;
            for (uint64_t p = 0, run = 1; ok && p < npages; p += run, run = 1) {
                const hal::PhysAddr pa = o->page(static_cast<size_t>(first + p));
                while (p + run < npages && o->page(static_cast<size_t>(first + p + run)) == pa + run * 4096u) ++run;
                ok = g_hal->vm_map(*vm.hal, req.gpa + p * 4096u, pa, static_cast<size_t>(run), req_writable);
                if (ok) mapped = p + run;
            }
            if (ok) {
                (void)vm_cut_lazy(vm, req.gpa, npages);
                // Track ALL eager SHM ranges (both writable and read-only) in vm.lazy so a later
                // kShmClone + CoW break unmaps stale physical pages before freeing them to g_pmm.
                ok = vm.lazy.push_back({req.gpa, static_cast<size_t>(first), static_cast<size_t>(npages), req.shm_id, req_writable});
                if (!ok) (void)g_hal->vm_map(*vm.hal, req.gpa, 0, static_cast<size_t>(npages), false);
            } else if (mapped > 0) {
                (void)g_hal->vm_map(*vm.hal, req.gpa, 0, static_cast<size_t>(mapped), false);
            }
        }
        if (!ok && !held) {
            vm.shms.erase(vm.shms.size() - 1u);
            --o->refs;
        }
    }
    if (ok) vm_update_lazy_snap(vm);
    vm_sync(vm);
    return ok ? abi::kErrOk : abi::kErrNoMem;
}

// The vCPUs that have an interrupt to take now
void vm_wake(uint32_t vm_id) {
    if (!g_hal->vm_wake) return;
    for (uint32_t n; (n = g_hal->vm_wake(*g_vms[vm_id].hal)) != 0;) vcpu_resume(vm_id, n - 1u);
}

static void vm_wake_futex_locked(const FutexKey& key, uint64_t wait_id, hal::AspaceId aspace) {
    for_waiters(WaitOn::kFutex, wait_id, [&](Task& w) {
        if (w.blocked_futex_va != key.va || w.blocked_futex_shm != key.shm || (key.shm == 0 && w.aspace != aspace)) return true;
        w.blocked_futex_va = 0;
        w.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(w.slot);
        return true;
    });
}

// Checks registered ioevent doorbells under per-VM vm_lock. Atomically increments the pinned
// futex word while holding vm_lock so concurrent unregister cannot free the backing page.
static bool vm_ioevent_try(VmExt& ext, VcpuObject& v, const abi::VmRun& run,
                           FutexKey& wake_key, uint64_t& wake_id, hal::AspaceId& wake_aspace) {
    if (__atomic_load_n(&ext.ioevent_count, __ATOMIC_ACQUIRE) == 0u) return false;
    const uint32_t reason = run.exit.reason;
#if defined(__x86_64__) || defined(__i386__)
    const bool is_io_write = (reason == abi::kVmExitIo && run.exit.io_is_in == 0 && run.exit.io_size != 0);
#else
    const bool is_io_write = false;
#endif
    const bool is_mmio_write = (reason == abi::kVmExitMmio && abi::vm_exit_writes(run.exit));
    if (!is_io_write && !is_mmio_write) return false;
#if defined(__x86_64__) || defined(__i386__)
    const uint64_t check_addr = is_io_write ? static_cast<uint64_t>(run.exit.io_port) : run.exit.mmio_gpa;
#else
    const uint64_t check_addr = run.exit.mmio_gpa;
#endif
    if ((__atomic_load_n(&ext.ioevent_bloom, __ATOMIC_ACQUIRE) & ioevent_bloom_bit(check_addr, is_mmio_write)) == 0u) {
        return false;
    }

    bool matched = false;
    vm_ext_lock(ext);
    const uint32_t n = __atomic_load_n(&ext.ioevent_count, __ATOMIC_RELAXED);
    if (is_io_write) {
#if defined(__x86_64__) || defined(__i386__)
        const uint64_t port = run.exit.io_port;
        const uint32_t sz = run.exit.io_size;
        const uint64_t mask = (sz == 1u) ? 0xFFULL : (sz == 2u) ? 0xFFFFULL : 0xFFFFFFFFULL;
        const uint64_t data = static_cast<uint64_t>(run.exit.io_data) & mask;
        for (uint32_t i = 0; i < n; ++i) {
            const VmIoEventEntry& e = ext.ioevents[i];
            if ((e.flags & abi::kIoEventMmio) != 0u || e.addr != port) continue;
            if (e.size != 0u && e.size != sz) continue;
            if ((e.flags & abi::kIoEventDataMatch) != 0u && (e.datamatch & mask) != data) continue;
            __atomic_fetch_add(e.futex_kptr, 1u, __ATOMIC_SEQ_CST);
            wake_key = e.futex_key;
            wake_id = e.futex_wait_id;
            wake_aspace = e.aspace;
            matched = true;
            break;
        }
#endif
    } else if (is_mmio_write && g_hal->vcpu_mmio_write_info) {
#if defined(__x86_64__) || defined(__i386__)
        // Reject EPT/NPT page-table walk faults (non-final data access) from matching MMIO doorbells.
        if (run.exit.io_size == 0u && run.exit.vendor_info1 != 0u &&
            (run.exit.vendor_info1 & ((1ULL << 8) | (1ULL << 32))) == 0u) {
            ext.vm_lock.unlock();
            return false;
        }
#endif
        const uint64_t gpa = run.exit.mmio_gpa;
        uint32_t first_idx = n;
        for (uint32_t i = 0; i < n; ++i) {
            const VmIoEventEntry& e = ext.ioevents[i];
            if ((e.flags & abi::kIoEventMmio) != 0u && e.addr == gpa) {
                first_idx = i;
                break;
            }
        }
        if (first_idx < n) {
            const VmIoEventEntry& first = ext.ioevents[first_idx];
            if (first.size == 0u && (first.flags & abi::kIoEventDataMatch) == 0u) {
                if (g_hal->vcpu_mmio_write_info(*v.hal, nullptr, nullptr, true)) {
                    __atomic_fetch_add(first.futex_kptr, 1u, __ATOMIC_SEQ_CST);
                    wake_key = first.futex_key;
                    wake_id = first.futex_wait_id;
                    wake_aspace = first.aspace;
                    matched = true;
                }
            } else {
                uint64_t val = 0;
                uint8_t sz = 0;
#if defined(__x86_64__) || defined(__i386__)
                const bool have_info = (run.exit.io_size != 0u)
                    ? (val = run.mmio_data, sz = run.exit.io_size, true)
                    : g_hal->vcpu_mmio_write_info(*v.hal, &val, &sz, false);
#else
                const bool have_info = g_hal->vcpu_mmio_write_info(*v.hal, &val, &sz, false);
#endif
                if (have_info) {
                    const uint64_t mask = (sz == 1u) ? 0xFFULL : (sz == 2u) ? 0xFFFFULL : (sz == 4u) ? 0xFFFFFFFFULL : ~0ULL;
                    for (uint32_t i = first_idx; i < n; ++i) {
                        const VmIoEventEntry& e = ext.ioevents[i];
                        if ((e.flags & abi::kIoEventMmio) == 0u || e.addr != gpa) continue;
                        if (e.size != 0u && e.size != sz) continue;
                        if ((e.flags & abi::kIoEventDataMatch) != 0u && (e.datamatch & mask) != (val & mask)) continue;
                        if (g_hal->vcpu_mmio_write_info(*v.hal, nullptr, nullptr, true)) {
                            __atomic_fetch_add(e.futex_kptr, 1u, __ATOMIC_SEQ_CST);
                            wake_key = e.futex_key;
                            wake_id = e.futex_wait_id;
                            wake_aspace = e.aspace;
                            matched = true;
                        }
                        break;
                    }
                }
            }
        }
    }
    ext.vm_lock.unlock();
    return matched;
}

static int32_t vm_register_ioevent(Task* t, uint32_t vm_id, const abi::VmIoEvent& req) {
    if ((req.flags & ~(abi::kIoEventMmio | abi::kIoEventDataMatch | abi::kIoEventUnregister)) != 0u) return abi::kErrInval;
    if (req.size != 0u && req.size != 1u && req.size != 2u && req.size != 4u && req.size != 8u) return abi::kErrInval;
    const bool is_mmio = (req.flags & abi::kIoEventMmio) != 0u;
    if (!is_mmio && (req.addr > 0xFFFFu || req.size == 8u)) return abi::kErrInval;
    if (vm_id == 0 || vm_id >= g_vm_ext.size()) return abi::kErrInval;
    VmExt& ext = g_vm_ext[vm_id];
    const uint32_t match_flags = req.flags & (abi::kIoEventMmio | abi::kIoEventDataMatch);

    if (req.flags & abi::kIoEventUnregister) {
        hal::PhysAddr old_pa = 0;
        bool found = false;
        vm_ext_lock(ext);
        const uint32_t n = __atomic_load_n(&ext.ioevent_count, __ATOMIC_RELAXED);
        for (uint32_t i = 0; i < n; ++i) {
            const VmIoEventEntry& e = ext.ioevents[i];
            if (e.addr != req.addr || e.size != req.size || e.flags != match_flags) continue;
            if ((match_flags & abi::kIoEventDataMatch) != 0u && e.datamatch != req.datamatch) continue;
            if (req.futex_va != 0u && e.futex_va != req.futex_va) continue;
            old_pa = e.futex_page_pa;
            if (i + 1u < n) ext.ioevents[i] = ext.ioevents[n - 1u];
            ext.ioevents[n - 1u] = VmIoEventEntry{};
            vm_ext_rebuild_bloom(ext, n - 1u);
            __atomic_store_n(&ext.ioevent_count, n - 1u, __ATOMIC_RELEASE);
            __atomic_fetch_sub(&g_vm_ioevent_total, 1u, __ATOMIC_RELEASE);
            found = true;
            break;
        }
        ext.vm_lock.unlock();
        if (!found) return abi::kErrNoEnt;
        if (old_pa != 0) g_pmm.free_page(old_pa);
        return abi::kErrOk;
    }

    if (!g_hal->aspace_query_page) return abi::kErrNotImpl;
    FutexKey key{};
    if (!futex_key(t, req.futex_va, &key)) return abi::kErrInval;
    const hal::VirtAddr va = static_cast<hal::VirtAddr>(req.futex_va);
    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_va = va & ~static_cast<hal::VirtAddr>(page_sz - 1u);
    const uint32_t page_off = static_cast<uint32_t>(va - page_va);
    if (page_off + sizeof(uint32_t) > page_sz ||
        (g_vdso_va != 0 && page_va == g_vdso_va) ||
        page_va >= g_boot->user_vbase + g_boot->user_vsize) return abi::kErrInval;
    if (process_of(t).vm.shm_overlap(page_va, page_va + page_sz, page_sz) != nullptr) return abi::kErrPerm;

    hal::PhysAddr pa = 0;
    uint32_t hw_flags = 0;
    {
        const CallPin pin(t, va, sizeof(uint32_t));
        if (!pin.ok()) return pin.err();
        kern::SpinLockGuard mm_guard(process_of(t).mm_lock);
        if (!g_hal->aspace_query_page(t->aspace, page_va, &pa, &hw_flags)) return abi::kErrPerm;
        if (pa == 0 || pa == g_vdso_pa || (hw_flags & (hal::kMapWrite | hal::kMapProtNone | hal::kMapDevice)) != hal::kMapWrite) return abi::kErrPerm;
        if (g_pmm.ref_count(pa) > 1u) return abi::kErrPerm;
        if (!kern::PageHeap::direct(pa)) return abi::kErrInval;
        if (!g_pmm.retain_page(pa)) return abi::kErrPerm;
    }
    auto* kptr = reinterpret_cast<uint32_t*>(static_cast<uint8_t*>(kern::PageHeap::ptr(pa)) + page_off);

    int32_t err = abi::kErrOk;
    vm_ext_lock(ext);
    const uint32_t n = __atomic_load_n(&ext.ioevent_count, __ATOMIC_RELAXED);
    for (uint32_t i = 0; i < n; ++i) {
        const VmIoEventEntry& e = ext.ioevents[i];
        if (e.addr == req.addr && e.size == req.size && e.flags == match_flags &&
            ((match_flags & abi::kIoEventDataMatch) == 0u || e.datamatch == req.datamatch)) {
            err = abi::kErrExists;
            break;
        }
    }
    if (err == abi::kErrOk) {
        if (n >= kMaxVmIoEvents) {
            err = abi::kErrNoMem;
        } else {
            ext.ioevents[n] = VmIoEventEntry{
                req.addr, req.size, match_flags, req.datamatch, req.futex_va,
                key, futex_id(*t, key), t->aspace, pa, kptr
            };
            vm_ext_rebuild_bloom(ext, n + 1u);
            __atomic_store_n(&ext.ioevent_count, n + 1u, __ATOMIC_RELEASE);
            __atomic_fetch_add(&g_vm_ioevent_total, 1u, __ATOMIC_RELEASE);
        }
    }
    ext.vm_lock.unlock();
    if (err != abi::kErrOk) g_pmm.free_page(pa);
    return err;
}

static void vm_run_copy_in(abi::VmRun& run, const void* kp) {
#if defined(__x86_64__) || defined(__i386__)
    const auto* src = static_cast<const uint8_t*>(kp);
    constexpr size_t kExitOff = offsetof(abi::VmRun, exit);
    constexpr size_t kAfterExit = kExitOff + sizeof(abi::VmExit);
    constexpr size_t kOutBufOff = offsetof(abi::VmRun, out_buf);
    memcpy(&run, src, kExitOff);
    if constexpr (kOutBufOff > kAfterExit) {
        memcpy(reinterpret_cast<uint8_t*>(&run) + kAfterExit, src + kAfterExit, kOutBufOff - kAfterExit);
    }
    run.out_count = 0;
#else
    memcpy(&run, kp, offsetof(abi::VmRun, exit));
#endif
}

static bool vm_run_copy_in_user(abi::VmRun& run, hal::VirtAddr addr) {
#if defined(__x86_64__) || defined(__i386__)
    constexpr size_t kOutBufOff = offsetof(abi::VmRun, out_buf);
    if (!copy_from_user(&run, addr, kOutBufOff)) return false;
    run.out_count = 0;
    return true;
#else
    return copy_from_user(&run, addr, offsetof(abi::VmRun, exit));
#endif
}

static size_t vm_run_out_bytes(abi::VmRun& run) {
#if defined(__x86_64__) || defined(__i386__)
    if (run.out_count > abi::kVmOutBufMax) run.out_count = static_cast<uint8_t>(abi::kVmOutBufMax);
    return offsetof(abi::VmRun, out_buf) + static_cast<size_t>(run.out_count) * sizeof(abi::VmOutEntry);
#else
    (void)run;
    return sizeof(run);
#endif
}

static void vm_run_prep_limits(VcpuObject& v, const abi::VmRun& run, bool resumed, uint64_t& start, bool& have_start) {
    start = 0;
    have_start = false;
    if (resumed) return;
    const uint64_t freq = g_boot->timer_freq_hz;
    if (run.limit_us == 0 || freq == 0) {
        v.limit_at = 0;
        v.limit_tick = 0;
    } else if (run.limit_us >= 10000u) {
        // 100 Hz tick bounds wakeup to <= 10 ms; skip timer_now() and LAPIC timer reprogramming.
        v.limit_at = 0;
        v.limit_tick = timer_ticks_unlocked() + (run.limit_us / 10000u);
    } else {
        v.limit_tick = 0;
        start = g_hal->timer_now();
        have_start = true;
        uint64_t delta = 0;
        constexpr uint64_t kMaxFastFreq = 1ULL << 34; // ~17 GHz: (freq << 24) and (999999 * scale_q24) stay < 2^64
        if (freq < kMaxFastFreq) {
            static uint64_t cached_freq = 0;
            static uint64_t cached_scale_q24 = 0;
            if (cached_freq != freq) {
                cached_freq = freq;
                cached_scale_q24 = (freq << 24) / 1'000'000ULL;
            }
            delta = (static_cast<uint64_t>(run.limit_us) * cached_scale_q24) >> 24;
        } else {
            delta = (static_cast<uint64_t>(run.limit_us) * freq) / 1'000'000u;
        }
        v.limit_at = (~uint64_t{0} - start > delta) ? (start + delta) : ~uint64_t{0};
    }
}

struct VmRunOutcome {
    bool ok = true;
    bool again = false;
    bool wait_hlt = false;
    bool kern_held = false;
    int32_t filled = 1;
    uint64_t wake_at = 0;
};

// Lock-free vCPU execution loop shared by slow vm_run() and fast try_fast_vm_sqe().
// Entered with g_kern_lock NOT held; returns with outcome.kern_held indicating whether g_kern_lock is held.
static VmRunOutcome vm_run_loop(Task* t, uint32_t vm_id, VmObject& vm, VcpuObject& v, abi::VmRun& run,
                                bool resumed, uint64_t start, bool have_start, bool* should_resched) {
    const bool irqchip = vm.irqchip;
    const uint64_t limit_at = v.limit_at;
    const uint64_t limit_tick = v.limit_tick;
    auto limit_passed = [&]() -> bool {
        if (limit_tick != 0 && timer_ticks_unlocked() >= limit_tick) return true;
        return has_passed(limit_at);
    };
    auto has_buffered_out = [&]() -> bool {
#if defined(__x86_64__) || defined(__i386__)
        return run.out_count != 0u;
#else
        return false;
#endif
    };
    auto clear_reenter_flags = [&]() {
        abi::vm_run_again(run);
#if defined(__x86_64__) || defined(__i386__)
        run.flags &= ~(abi::kVmRunGprs | abi::kVmRunMmioComplete);
#endif
    };
    VmExt& ext = *vm.ext;
    VmRunOutcome out{};
    uint64_t prev_gpa = ~0ULL;
    bool prev_write = false;
    constexpr uint32_t kMaxVmRunIters = 64u;
    for (uint32_t iters = resumed; out.ok && out.filled > 0; ++iters) {
        if (__atomic_load_n(&t->ending, __ATOMIC_ACQUIRE)) {
            run.exit = abi::VmExit{};
            run.exit.reason = abi::kVmExitIntr;
            *should_resched = true;
            break;
        }
        if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) {
            if (irqchip && !has_buffered_out()) {
                if (iters > 0) clear_reenter_flags();
                out.again = true;
            } else {
                run.exit = abi::VmExit{};
                run.exit.reason = abi::kVmExitIntr;
            }
            *should_resched = true;
            break;
        }
        const bool kicked_now = __atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE);
        if (iters > 0 && limit_tick != 0 && timer_ticks_unlocked() >= limit_tick) {
            run.exit = abi::VmExit{};
            run.exit.reason = abi::kVmExitIntr;
            break;
        }
        if (limit_at != 0 || kicked_now) {
            if (iters > 0) {
                if (kicked_now || (limit_at != 0 && g_hal->timer_now() >= limit_at)) {
                    run.exit = abi::VmExit{};
                    run.exit.reason = abi::kVmExitIntr;
                    break;
                }
                limit_timer(limit_at < ~uint64_t{0} ? limit_at + 1u : limit_at);
            } else {
                const uint64_t target = kicked_now ? (have_start ? start : g_hal->timer_now()) : limit_at;
                limit_timer(target < ~uint64_t{0} ? target + 1u : target);
            }
        }
        const hal::CpuId run_cpu = current_cpu();
        if (iters > 0) {
            service_pending_tlb_shootdown(run_cpu);
            service_cpu_reg_request(run_cpu);
            service_mailbox(run_cpu);
        }
        __atomic_store_n(&v.entries, v.entries + 1u, __ATOMIC_RELEASE);
        PerCpu& pc = g_per_cpu[run_cpu];
        ++pc.vm_entries;
        __atomic_store_n(&v.cpu, run_cpu + 1u, __ATOMIC_SEQ_CST);
        __atomic_store_n(&pc.in_guest, 1u, __ATOMIC_RELEASE);
        out.ok = g_hal->vcpu_run(*v.hal, &run);
        __atomic_store_n(&pc.in_guest, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&v.cpu, 0u, __ATOMIC_RELEASE);
        if (out.ok) {
            const uint32_t reason = run.exit.reason;
            if (reason < kPerfVmExits) ++pc.vm_exits[reason];
#if defined(__x86_64__) || defined(__i386__)
            if (reason == abi::kVmExitIo) {
                static_assert((kPerfVmIoSlots & (kPerfVmIoSlots - 1u)) == 0u);
                const uint16_t port = static_cast<uint16_t>(run.exit.io_port);
                const uint8_t dir = run.exit.io_is_in ? 1u : 0u;
                const size_t h = (static_cast<size_t>(port) ^ (static_cast<size_t>(port) >> 4) ^ (static_cast<size_t>(dir) << 4)) &
                                 (kPerfVmIoSlots - 1u);
                bool recorded = false;
                for (size_t probe = 0; probe < kPerfVmIoSlots; ++probe) {
                    const size_t i = (h + probe) & (kPerfVmIoSlots - 1u);
                    if (pc.vm_io[i].used == 0u) {
                        pc.vm_io[i].port = port;
                        pc.vm_io[i].is_in = dir;
                        pc.vm_io[i].count = 1u;
                        __atomic_store_n(&pc.vm_io[i].used, 1u, __ATOMIC_RELEASE);
                        recorded = true;
                        break;
                    }
                    if (pc.vm_io[i].port == port && pc.vm_io[i].is_in == dir) {
                        ++pc.vm_io[i].count;
                        recorded = true;
                        break;
                    }
                }
                if (!recorded) ++pc.vm_io_overflow;
            } else
#endif
            if (reason == abi::kVmExitMmio) {
                static_assert((kPerfVmMmioSlots & (kPerfVmMmioSlots - 1u)) == 0u);
                const uint64_t page = run.exit.mmio_gpa & ~0xFFFULL;
                const size_t h = static_cast<size_t>((page >> 12) ^ (page >> 16)) & (kPerfVmMmioSlots - 1u);
                bool recorded = false;
                for (size_t probe = 0; probe < kPerfVmMmioSlots; ++probe) {
                    const size_t i = (h + probe) & (kPerfVmMmioSlots - 1u);
                    if (pc.vm_mmio[i].used == 0u) {
                        pc.vm_mmio[i].page = page;
                        pc.vm_mmio[i].count = 1u;
                        __atomic_store_n(&pc.vm_mmio[i].used, 1u, __ATOMIC_RELEASE);
                        recorded = true;
                        break;
                    }
                    if (pc.vm_mmio[i].page == page) {
                        ++pc.vm_mmio[i].count;
                        recorded = true;
                        break;
                    }
                }
                if (!recorded) ++pc.vm_mmio_overflow;
            }
        }
#if defined(__x86_64__) || defined(__i386__)
        const bool is_pause_exit = (out.ok && run.exit.reason == abi::kVmExitIntr &&
                                    (run.exit_flags & abi::kVmExitFlagPause) != 0u);
#else
        const bool is_pause_exit = false;
#endif
        if (out.ok && irqchip) {
            const uint32_t reason = run.exit.reason;
            if (g_hal->vm_wake) {
                if (uint32_t n = g_hal->vm_wake(*vm.hal); n != 0u) {
                    kern_lock_acquire();
                    do {
                        vcpu_resume(vm_id, n - 1u);
                    } while ((n = g_hal->vm_wake(*vm.hal)) != 0u);
                    kern_lock_release();
                }
            }
            if (__atomic_load_n(&t->ending, __ATOMIC_ACQUIRE)) {
                run.exit = abi::VmExit{};
                run.exit.reason = abi::kVmExitIntr;
                *should_resched = true;
                break;
            }
            if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) {
                if (!has_buffered_out()) {
                    clear_reenter_flags();
                    out.again = true;
                } else {
                    run.exit = abi::VmExit{};
                    run.exit.reason = abi::kVmExitIntr;
                }
                *should_resched = true;
                break;
            }
            if (reason == abi::kVmExitNone) {
                clear_reenter_flags();
                if (iters + 1u >= kMaxVmRunIters) {
                    if (!has_buffered_out()) out.again = true;
                    else run.exit.reason = abi::kVmExitIntr;
                    *should_resched = true;
                    break;
                }
                continue;
            }
            if (reason == abi::kVmExitHlt || reason == abi::kVmExitIntr) {
                if (has_buffered_out()) {
                    run.exit.reason = abi::kVmExitIntr;
                    break;
                }
#if defined(__x86_64__) || defined(__i386__)
                if ((run.flags & abi::kVmRunIrqWindow) != 0u && run.exit.irq_ready != 0u) {
                    run.exit.reason = abi::kVmExitIntr;
                    break;
                }
#endif
                clear_reenter_flags();
                if (__atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE) || limit_passed()) continue; // ends above
                if (is_pause_exit) {
                    const bool other_ready = __atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) != 0u ||
                                             __atomic_load_n(&g_woken_count, __ATOMIC_RELAXED) != 0u ||
                                             __atomic_load_n(&pc.need_resched, __ATOMIC_RELAXED) != 0u;
                    if (!other_ready && iters + 1u < kMaxVmRunIters) continue;
                    out.again = true;
                    *should_resched = true;
                    break;
                }
                if (reason == abi::kVmExitHlt && g_hal->vcpu_wait) {
                    if (g_hal->vcpu_wait(*v.hal, &out.wake_at)) {
                        // Brief halt-polling (~20 us) when no peer task is runnable avoids
                        // g_kern_lock + scheduler park/unpark latency on rapid IPI/timer/IO wakeups.
                        const uint64_t poll_span = g_tick_interval / 500u;
                        const bool idle_peer = __atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) == 0u &&
                                               __atomic_load_n(&g_woken_count, __ATOMIC_RELAXED) == 0u &&
                                               __atomic_load_n(&pc.need_resched, __ATOMIC_RELAXED) == 0u;
                        bool woke = false;
                        if (idle_peer && poll_span != 0u && g_hal->timer_now && !__atomic_load_n(&t->ending, __ATOMIC_ACQUIRE)) {
                            const uint64_t now = g_hal->timer_now();
                            uint64_t deadline = (~uint64_t{0} - now > poll_span) ? (now + poll_span) : ~uint64_t{0};
                            if (out.wake_at != 0u && out.wake_at < deadline) deadline = out.wake_at;
                            while (g_hal->timer_now() < deadline) {
                                if (__atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE) ||
                                    __atomic_load_n(&t->ending, __ATOMIC_ACQUIRE) ||
                                    __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u ||
                                    __atomic_load_n(&pc.need_resched, __ATOMIC_RELAXED) != 0u ||
                                    __atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) != 0u ||
                                    __atomic_load_n(&g_woken_count, __ATOMIC_RELAXED) != 0u) {
                                    woke = __atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE);
                                    break;
                                }
                                if (!g_hal->vcpu_wait(*v.hal, &out.wake_at)) {
                                    woke = true;
                                    break;
                                }
                                kern::cpu_relax();
                            }
                        }
                        if (!woke) {
                            out.again = true;
                            out.wait_hlt = true;
                            break;
                        }
                    }
                    if (iters + 1u >= kMaxVmRunIters) {
                        out.again = true;
                        *should_resched = true;
                        break;
                    }
                    continue;
                }
                if (reason == abi::kVmExitHlt) {
                    if (iters + 1u >= kMaxVmRunIters) {
                        out.again = true;
                        *should_resched = true;
                        break;
                    }
                    continue;
                }
                out.again = true;
                break;
            }
        } else if (out.ok && run.exit.reason == abi::kVmExitIntr) {
            if (__atomic_load_n(&t->ending, __ATOMIC_ACQUIRE) || __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) {
                *should_resched = true;
                break;
            }
            if (has_buffered_out()) break;
#if defined(__x86_64__) || defined(__i386__)
            const bool irq_window_ready = (run.flags & abi::kVmRunIrqWindow) != 0u && run.exit.irq_ready != 0u;
#else
            const bool irq_window_ready = false;
#endif
            if (!__atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE) && !irq_window_ready && !limit_passed()) {
                clear_reenter_flags();
                if (is_pause_exit) {
                    const bool other_ready = __atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) != 0u ||
                                             __atomic_load_n(&g_woken_count, __ATOMIC_RELAXED) != 0u ||
                                             __atomic_load_n(&pc.need_resched, __ATOMIC_RELAXED) != 0u;
                    if (!other_ready && iters + 1u < kMaxVmRunIters) continue;
                    *should_resched = true;
                }
                out.again = true;
            }
            break;
        }
        // In-kernel ioeventfd doorbell match: wake target futex and re-enter guest without userspace round-trip.
        if (out.ok) {
            FutexKey wake_key{};
            uint64_t wake_id = 0;
            hal::AspaceId wake_aspace = hal::kInvalidAspace;
            if (vm_ioevent_try(ext, v, run, wake_key, wake_id, wake_aspace)) {
                if (__atomic_load_n(&wait_list(WaitOn::kFutex, wake_id).probes, __ATOMIC_SEQ_CST) != 0u) {
                    kern_lock_acquire();
                    vm_wake_futex_locked(wake_key, wake_id, wake_aspace);
                    kern_lock_release();
                }
                clear_reenter_flags();
                if (__atomic_load_n(&t->ending, __ATOMIC_ACQUIRE) || __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u ||
                    iters + 1u >= kMaxVmRunIters) {
                    if (!has_buffered_out()) out.again = true;
                    else {
                        run.exit = abi::VmExit{};
                        run.exit.reason = abi::kVmExitIntr;
                    }
                    *should_resched = true;
                    break;
                }
                continue;
            }
        }
        if (out.ok && run.exit.reason == abi::kVmExitMmio) {
            const bool is_write = abi::vm_exit_writes(run.exit);
            if (vm_gpa_maybe_lazy(vm, run.exit.mmio_gpa)) {
                kern_lock_acquire();
                out.kern_held = true;
                out.filled = vm_fill(vm, run.exit.mmio_gpa, is_write);
                if (out.filled > 0) {
                    ++g_perf_vm_fills;
                    if (run.exit.mmio_gpa == prev_gpa && is_write == prev_write) break;
                    prev_gpa = run.exit.mmio_gpa;
                    prev_write = is_write;
                    clear_reenter_flags(); // the vCPU has the event, also if the access interrupted its delivery
                    if (t->ending || __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u || iters + 1u >= kMaxVmRunIters) {
                        run.exit = abi::VmExit{};
                        run.exit.reason = abi::kVmExitIntr;
                        if (t->ending || __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) *should_resched = true;
                        break;
                    }
                    kern_lock_release();
                    out.kern_held = false;
                    continue;
                }
            } else {
                out.filled = 0;
            }
#if defined(__x86_64__) || defined(__i386__)
            if (out.filled == 0 && is_write && run.exit.io_size != 0u) {
                if (g_hal->vcpu_mmio_write_info && g_hal->vcpu_mmio_write_info(*v.hal, nullptr, nullptr, true)) {
                    run.rip += run.exit.insn_len;
                    run.rflags &= ~(1ULL << 16); // EFLAGS.RF cleared on instruction retirement
                } else {
                    run.exit.io_size = 0u;
                }
            }
#endif
            break;
        }
        out.filled = 0;
    }
    return out;
}

static bool try_fast_vm_lookup(Task& leader, uint32_t handle, uint32_t& out_vm_id, VmObject*& out_vm) {
    if (__atomic_load_n(&leader.fast_vm_fd, __ATOMIC_ACQUIRE) != handle) return false;
    VmObject* vm = __atomic_load_n(&leader.fast_vm_ptr, __ATOMIC_ACQUIRE);
    const uint32_t vm_id = __atomic_load_n(&leader.fast_vm_id, __ATOMIC_ACQUIRE);
    const uint32_t vm_gen = __atomic_load_n(&leader.fast_vm_gen, __ATOMIC_ACQUIRE);
    if (!vm || vm_id == 0u || vm_gen == 0u) return false;
    uint32_t refs = __atomic_load_n(&vm->refs, __ATOMIC_ACQUIRE);
    while (refs != 0u) {
        if (__atomic_compare_exchange_n(&vm->refs, &refs, refs + 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            if (__atomic_load_n(&vm->gen, __ATOMIC_ACQUIRE) == vm_gen &&
                __atomic_load_n(&leader.fast_vm_fd, __ATOMIC_ACQUIRE) == handle &&
                __atomic_load_n(&leader.fast_vm_gen, __ATOMIC_ACQUIRE) == vm_gen) {
                out_vm_id = vm_id;
                out_vm = vm;
                return true;
            }
            vm_release_fast(vm_id, vm);
            return false;
        }
    }
    return false;
}

int try_fast_vm_sqe(hal::CpuId cpu, Task* caller, const abi::Sqe& sqe, int32_t& out_res, bool& out_need_sched) {
    if constexpr (!kHasVm) return 0;
    if ((caller->caps & kCapSuper) == 0u && caller->uid != 0u) return 0;
    const uint32_t op = sqe.op_flags;
    if (op != abi::kVmRun && op != abi::kVmMsi && op != abi::kVmSetIrq &&
        op != abi::kVmKick && op != abi::kVmGetRegs && op != abi::kVmSetRegs) return 0;

    Task& leader = process_of(caller);
    uint32_t vm_id = 0;
    VmObject* vm = nullptr;
    if (!try_fast_vm_lookup(leader, sqe.handle, vm_id, vm)) return 0;

    if (op == abi::kVmKick) {
        if (sqe.aux[0] >= __atomic_load_n(&vm->vcpu_count, __ATOMIC_ACQUIRE)) {
            vm_release_fast(vm_id, vm);
            return 0;
        }
        const uint32_t vcpu = static_cast<uint32_t>(sqe.aux[0]);
        VcpuObject& v = *vm->fast_vcpus[vcpu];
        ++g_per_cpu[cpu].vm_ops[op];
        __atomic_store_n(&v.kicked, true, __ATOMIC_SEQ_CST);
        if (const uint32_t on_cpu = __atomic_load_n(&v.cpu, __ATOMIC_SEQ_CST); on_cpu != 0u && g_hal->ipi_send)
            g_hal->ipi_send(on_cpu - 1u);
        if (__atomic_load_n(&v.resumer, __ATOMIC_ACQUIRE) != 0u) {
            KernLockGuard guard;
            vcpu_resume(vm_id, vcpu);
        }
        vm_release_fast(vm_id, vm);
        out_res = abi::kErrOk;
        return 1;
    }

    if (op == abi::kVmGetRegs || op == abi::kVmSetRegs) {
        const bool is_get = op == abi::kVmGetRegs;
        if ((is_get ? !g_hal->vcpu_get_regs : !g_hal->vcpu_set_regs) || sqe.addr == 0u ||
            sqe.aux[0] >= __atomic_load_n(&vm->vcpu_count, __ATOMIC_ACQUIRE)) {
            vm_release_fast(vm_id, vm);
            return 0;
        }
        const uint32_t vcpu = static_cast<uint32_t>(sqe.aux[0]);
        VcpuObject& v = *vm->fast_vcpus[vcpu];
        abi::VmRegs regs{};
        if (!is_get && !copy_from_user(&regs, static_cast<hal::VirtAddr>(sqe.addr), sizeof(regs))) {
            vm_release_fast(vm_id, vm);
            out_res = abi::kErrPerm;
            return 1;
        }
        bool exp = false;
        if (!__atomic_compare_exchange_n(&v.running, &exp, true, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            vm_release_fast(vm_id, vm);
            return 0;
        }
        const uint32_t resumer = __atomic_load_n(&v.resumer, __ATOMIC_ACQUIRE);
        if (resumer != 0u && resumer != caller->slot + 1u) {
            __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
            vm_release_fast(vm_id, vm);
            return 0; // slow path prunes or returns kErrBusy
        }
        ++g_per_cpu[cpu].vm_ops[op];
        const bool ok = is_get ? g_hal->vcpu_get_regs(*v.hal, &regs) : g_hal->vcpu_set_regs(*v.hal, regs);
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        vm_release_fast(vm_id, vm);
        if (!ok) {
            out_res = abi::kErrInval;
        } else if (is_get && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &regs, sizeof(regs))) {
            out_res = abi::kErrPerm;
        } else {
            out_res = abi::kErrOk;
        }
        return 1;
    }

    if (op == abi::kVmMsi) {
        if (!__atomic_load_n(&vm->irqchip, __ATOMIC_ACQUIRE) || !g_hal->vm_msi || sqe.aux[1] > UINT32_MAX) {
            vm_release_fast(vm_id, vm);
            return 0;
        }
        ++g_per_cpu[cpu].vm_ops[op];
        const bool ok = g_hal->vm_msi(*vm->hal, sqe.aux[0], static_cast<uint32_t>(sqe.aux[1]));
        if (ok && g_hal->vm_wake) {
            if (uint32_t n = g_hal->vm_wake(*vm->hal); n != 0u) {
                KernLockGuard guard;
                do {
                    vcpu_resume(vm_id, n - 1u);
                } while ((n = g_hal->vm_wake(*vm->hal)) != 0u);
            }
        }
        vm_release_fast(vm_id, vm);
        out_res = ok ? abi::kErrOk : abi::kErrInval;
        return 1;
    }

    if (op == abi::kVmSetIrq) {
        if (!__atomic_load_n(&vm->irqchip, __ATOMIC_ACQUIRE) || !g_hal->vm_set_irq || sqe.aux[0] > UINT32_MAX || sqe.aux[2] > UINT32_MAX) {
            vm_release_fast(vm_id, vm);
            return 0;
        }
        ++g_per_cpu[cpu].vm_ops[op];
        const bool ok = g_hal->vm_set_irq(*vm->hal, static_cast<uint32_t>(sqe.aux[2]),
                                          static_cast<uint32_t>(sqe.aux[0]), sqe.aux[1] != 0u);
        if (ok && g_hal->vm_wake) {
            if (uint32_t n = g_hal->vm_wake(*vm->hal); n != 0u) {
                KernLockGuard guard;
                do {
                    vcpu_resume(vm_id, n - 1u);
                } while ((n = g_hal->vm_wake(*vm->hal)) != 0u);
            }
        }
        vm_release_fast(vm_id, vm);
        out_res = ok ? abi::kErrOk : abi::kErrInval;
        return 1;
    }

    // Steady-state lock-free kVmRun
    if (!g_hal->vcpu_run || sqe.addr == 0u ||
        sqe.aux[0] >= __atomic_load_n(&vm->vcpu_count, __ATOMIC_ACQUIRE)) {
        vm_release_fast(vm_id, vm);
        return 0;
    }
    const uint32_t vcpu = static_cast<uint32_t>(sqe.aux[0]);
    VcpuObject& v = *vm->fast_vcpus[vcpu];
    bool expected_running = false;
    if (!__atomic_compare_exchange_n(&v.running, &expected_running, true, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        vm_release_fast(vm_id, vm);
        return 0; // busy -> slow path returns kErrBusy
    }
    const uint32_t resumer = __atomic_load_n(&v.resumer, __ATOMIC_ACQUIRE);
    if (resumer != 0u && resumer != caller->slot + 1u) {
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        vm_release_fast(vm_id, vm);
        return 0; // another resumer -> slow path prunes or returns kErrBusy
    }
    void* kp = nullptr;
    if (!acquire_call_pin_fast(caller, static_cast<hal::VirtAddr>(sqe.addr), sizeof(abi::VmRun), kp)) {
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        vm_release_fast(vm_id, vm);
        return 0; // first call or page changed -> slow path pins & caches
    }

    ++g_per_cpu[cpu].vm_ops[op];
    const bool resumed = (resumer == caller->slot + 1u);
    abi::VmRun run{};
    vm_run_copy_in(run, kp);
    __atomic_store_n(&v.resumer, 0u, __ATOMIC_RELEASE);
    caller->sleep_until = 0;
    uint64_t start = 0;
    bool have_start = false;
    vm_run_prep_limits(v, run, resumed, start, have_start);
    const uint64_t limit_at = v.limit_at;
    const uint64_t limit_tick = v.limit_tick;

    bool should_resched = false;
    VmRunOutcome outcome = vm_run_loop(caller, vm_id, *vm, v, run, resumed, start, have_start, &should_resched);

    if (outcome.filled < 0 || !outcome.ok) {
        release_call_pin_fast(caller);
        __atomic_store_n(&v.kicked, false, __ATOMIC_RELEASE);
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        if (outcome.kern_held) {
            vm_release(vm_id);
            kern_lock_release();
        } else {
            vm_release_fast(vm_id, vm);
        }
        out_need_sched |= should_resched;
        out_res = outcome.filled < 0 ? outcome.filled : abi::kErrInval;
        return 1;
    }

    const size_t out_bytes = vm_run_out_bytes(run);
    bool fast_copied = false;
    {
        kern::SpinLockGuard cpg(caller->call_pin_lock);
        if (void* cur_kp = call_pin_kptr(caller); cur_kp == kp) {
            memcpy(cur_kp, &run, out_bytes);
            fast_copied = true;
        }
    }
    release_call_pin_fast(caller);
    if (!fast_copied) {
        if (!outcome.kern_held) {
            kern_lock_acquire();
            outcome.kern_held = true;
        }
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &run, out_bytes)) {
            __atomic_store_n(&v.kicked, false, __ATOMIC_RELEASE);
            __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
            vm_release(vm_id);
            kern_lock_release();
            out_need_sched |= should_resched;
            out_res = abi::kErrPerm;
            return 1;
        }
    }

    const bool vm_alive = __atomic_load_n(&vm->refs, __ATOMIC_ACQUIRE) > 1u;
    const bool ending = __atomic_load_n(&caller->ending, __ATOMIC_ACQUIRE);
    if (outcome.again && !ending && vm_alive) {
        if (outcome.wait_hlt) {
            if (!outcome.kern_held) {
                kern_lock_acquire();
                outcome.kern_held = true;
            }
            __atomic_store_n(&v.resumer, caller->slot + 1u, __ATOMIC_RELEASE);
            // Re-check kick and LAPIC wake state while still holding v.running=true under g_kern_lock
            // so a concurrent try_fast_vm_sqe() cannot race with vcpu_wait(*v.hal) or wait_on().
            if (!__atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE) &&
                (!g_hal->vcpu_wait || g_hal->vcpu_wait(*v.hal, &outcome.wake_at))) {
                caller->wait_on(WaitOn::kVcpu, vcpu_wait_id(vm_id, vcpu));
                uint64_t hlt_limit = limit_at;
                if (hlt_limit == 0 && limit_tick != 0) {
                    const uint64_t now_t = timer_ticks_unlocked();
                    const uint64_t rem = limit_tick > now_t ? limit_tick - now_t : 1u;
                    const uint64_t now = g_hal->timer_now();
                    const uint64_t delta = rem * g_tick_interval;
                    hlt_limit = (~uint64_t{0} - now > delta) ? (now + delta) : ~uint64_t{0};
                }
                caller->sleep_until = outcome.wake_at != 0 && (hlt_limit == 0 || outcome.wake_at < hlt_limit)
                                    ? outcome.wake_at : hlt_limit;
                caller->sleep_call = TimedCall::of(sqe);
                caller->sleep_lazy = false;
                note_sleep(*caller);
                should_resched = true;
            }
            __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
            vm_release(vm_id);
            kern_lock_release();
        } else {
            __atomic_store_n(&v.resumer, caller->slot + 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
            if (outcome.kern_held) {
                vm_release(vm_id);
                kern_lock_release();
            } else {
                vm_release_fast(vm_id, vm);
            }
        }
        out_need_sched |= should_resched;
        out_res = abi::kErrAgain;
        return 2; // retry-in-place
    }

    __atomic_store_n(&v.kicked, false, __ATOMIC_RELEASE);
    __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
    if (outcome.kern_held) {
        vm_release(vm_id);
        kern_lock_release();
    } else {
        vm_release_fast(vm_id, vm);
    }
    out_need_sched |= should_resched;
    out_res = abi::kErrOk;
    return 1;
}

// With an interrupt controller in the kernel the caller sees neither WFI nor the host's interrupts: the call is held
// (the task waits) or repeated (the host takes its interrupt), and comes here again with its vCPU as it left it.
int32_t vm_run(Task* t, const abi::Sqe& sqe, uint32_t vm_id, VcpuObject& v, bool* should_resched) {
    if (!g_hal->vcpu_run) return abi::kErrNotImpl;
    if (t->ending) {
        *should_resched = true;
        return abi::kErrAgain;
    }
    if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) {
        *should_resched = true;
        return abi::kErrAgain;
    }
    const hal::VirtAddr addr = static_cast<hal::VirtAddr>(sqe.addr);
    const uint32_t vcpu = static_cast<uint32_t>(sqe.aux[0]);
    VmObject& vm = g_vms[vm_id];
    const bool resumed = __atomic_load_n(&v.resumer, __ATOMIC_ACQUIRE) == t->slot + 1u;
    abi::VmRun run{};
    const CallPin out(t, addr, sizeof(run)); // the exit goes there after the guest ran, without g_kern_lock
    if (!out.ok()) return out.err();
    if (addr == 0) return abi::kErrPerm;
    if (const void* kp = call_pin_kptr(t)) {
        vm_run_copy_in(run, kp);
    } else if (!vm_run_copy_in_user(run, addr)) {
        return abi::kErrPerm;
    }
    bool expected_running = false;
    if (!__atomic_compare_exchange_n(&v.running, &expected_running, true, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return abi::kErrBusy;
    }
    __atomic_fetch_add(&vm.refs, 1u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&v.resumer, 0u, __ATOMIC_RELEASE);
    t->sleep_until = 0;
    uint64_t start = 0;
    bool have_start = false;
    vm_run_prep_limits(v, run, resumed, start, have_start);
    const uint64_t limit_at = v.limit_at;
    const uint64_t limit_tick = v.limit_tick;
    kern_lock_release(); // fast exit/re-entry loop runs without global g_kern_lock
    VmRunOutcome outcome = vm_run_loop(t, vm_id, vm, v, run, resumed, start, have_start, should_resched);
    if (!outcome.kern_held) kern_lock_acquire();
    if (outcome.filled < 0 || !outcome.ok) {
        __atomic_store_n(&v.kicked, false, __ATOMIC_RELEASE);
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        vm_release(vm_id);
        return outcome.filled < 0 ? outcome.filled : abi::kErrInval;
    }
    // Copy run state out to userspace BEFORE blocking in WaitOn::kVcpu or arming v.resumer
    // while still holding v.running=true so concurrent lock-free try_fast_vm_sqe cannot race.
    const size_t out_bytes = vm_run_out_bytes(run);
    if (void* kp = call_pin_kptr(t)) {
        memcpy(kp, &run, out_bytes);
    } else if (!copy_to_user(addr, &run, out_bytes)) {
        __atomic_store_n(&v.kicked, false, __ATOMIC_RELEASE);
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        vm_release(vm_id);
        return abi::kErrPerm;
    }
    const bool vm_alive = __atomic_load_n(&vm.refs, __ATOMIC_ACQUIRE) > 1u;
    bool again = outcome.again;
    if (again && !t->ending && vm_alive) {
        __atomic_store_n(&v.resumer, t->slot + 1u, __ATOMIC_RELEASE);
        if (outcome.wait_hlt && !__atomic_load_n(&v.kicked, __ATOMIC_ACQUIRE) &&
            (!g_hal->vcpu_wait || g_hal->vcpu_wait(*v.hal, &outcome.wake_at))) {
            t->wait_on(WaitOn::kVcpu, vcpu_wait_id(vm_id, vcpu));
            uint64_t hlt_limit = limit_at;
            if (hlt_limit == 0 && limit_tick != 0) {
                const uint64_t now_t = timer_ticks_unlocked();
                const uint64_t rem = limit_tick > now_t ? limit_tick - now_t : 1u;
                const uint64_t now = g_hal->timer_now();
                const uint64_t delta = rem * g_tick_interval;
                hlt_limit = (~uint64_t{0} - now > delta) ? (now + delta) : ~uint64_t{0};
            }
            t->sleep_until = outcome.wake_at != 0 && (hlt_limit == 0 || outcome.wake_at < hlt_limit) ? outcome.wake_at : hlt_limit;
            t->sleep_call = TimedCall::of(sqe);
            t->sleep_lazy = false;
            note_sleep(*t);
            *should_resched = true;
        }
    } else {
        __atomic_store_n(&v.kicked, false, __ATOMIC_RELEASE);
        again = false;
    }
    __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
    vm_release(vm_id);
    return again ? abi::kErrAgain : abi::kErrOk;
}

int32_t handle_vm(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if constexpr (!kHasVm) return abi::kErrNotImpl;
    if (sqe.op_flags < kPerfVmOps) ++g_per_cpu[current_cpu()].vm_ops[sqe.op_flags];
    if (sqe.op_flags == abi::kVmQuery) {
        abi::VmCaps caps{};
        if (g_hal->vm_query) (void)g_hal->vm_query(&caps);
        if (caps.backend != abi::kVmBackendNone) caps.caps |= abi::kVmCapIoEvent;
        if (caps.max_vcpus > kMaxVmVcpus) caps.max_vcpus = kMaxVmVcpus;
        if (sqe.addr == 0 || !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &caps, sizeof(caps))) {
            return abi::kErrPerm;
        }
        return abi::kErrOk;
    }
    if ((t->caps & kCapSuper) == 0 && t->uid != 0) return abi::kErrPerm;
    const hal::VirtAddr addr = static_cast<hal::VirtAddr>(sqe.addr);
    if (sqe.op_flags == abi::kVmCreate) {
        if (!g_hal->vm_create || !g_hal->vcpu_create) return abi::kErrNotImpl;
        if ((sqe.addr & ~static_cast<uint64_t>(abi::kVmCreateUser32)) != 0u) return abi::kErrInval;
        uint32_t id = 1;
        while (id < g_vms.size() && g_vms[id].refs != 0) ++id;
        if (!g_vms.reserve(id + 1u) || !g_vm_ext.reserve(id + 1u)) return abi::kErrNoMem;
        hal::Vm* made = g_hal->vm_create(static_cast<uint32_t>(sqe.addr));
        if (!made) return abi::kErrNoMem;
        g_vms[id] = VmObject{};
        g_vms[id].hal = made;
        g_vms[id].ext = &g_vm_ext[id];
        g_vm_ext[id].vm_lock.reset();
        __atomic_store_n(&g_vm_ext[id].ioevent_count, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_vm_ext[id].ioevent_bloom, uintptr_t{0}, __ATOMIC_RELEASE);
        uint32_t gen = g_next_vm_gen++;
        if (gen == 0u) gen = g_next_vm_gen++;
        __atomic_store_n(&g_vms[id].gen, gen, __ATOMIC_RELEASE);
        __atomic_store_n(&g_vms[id].refs, 1u, __ATOMIC_RELEASE);
        int32_t fd = vm_add_vcpu(g_vms[id]);
        if (fd >= 0) fd = alloc_fd(t, FdKind::kVm, id, abi::kOpenCloseOnExec);
        if (fd < 0) {
            vm_release(id);
        } else {
            Task& leader = process_of(t);
            if (__atomic_load_n(&leader.fast_vm_fd, __ATOMIC_RELAXED) == UINT32_MAX) {
                __atomic_store_n(&leader.fast_vm_id, id, __ATOMIC_RELEASE);
                __atomic_store_n(&leader.fast_vm_ptr, &g_vms[id], __ATOMIC_RELEASE);
                __atomic_store_n(&leader.fast_vm_gen, gen, __ATOMIC_RELEASE);
                __atomic_store_n(&leader.fast_vm_fd, static_cast<uint32_t>(fd), __ATOMIC_RELEASE);
            }
        }
        return fd;
    }
    Task& leader = process_of(t);
    if (!leader.fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& fe = leader.fds[sqe.handle];
    if (fe.kind != FdKind::kVm || fe.service_idx == 0 || fe.service_idx >= g_vms.size()) return abi::kErrInval;
    VmObject& vm = g_vms[fe.service_idx];
    if (__atomic_load_n(&leader.fast_vm_fd, __ATOMIC_RELAXED) == UINT32_MAX) {
        __atomic_store_n(&leader.fast_vm_id, fe.service_idx, __ATOMIC_RELEASE);
        __atomic_store_n(&leader.fast_vm_ptr, &vm, __ATOMIC_RELEASE);
        __atomic_store_n(&leader.fast_vm_gen, __atomic_load_n(&vm.gen, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
        __atomic_store_n(&leader.fast_vm_fd, sqe.handle, __ATOMIC_RELEASE);
    }

    switch (sqe.op_flags) {
    case abi::kVmCreateVcpu:
        return vm_add_vcpu(vm);
    case abi::kVmMapMem: {
        abi::VmMapReq req{};
        if (addr == 0 || !copy_from_user(&req, addr, sizeof(req))) return abi::kErrPerm;
        return vm_map_shm(t, vm, req);
    }
    case abi::kVmSetLdt: {
        if (!g_hal->vm_set_descriptor) return abi::kErrNotImpl;
        uint32_t claimed = 0;
        if (!vm_claim_all_vcpus(vm, claimed)) return abi::kErrBusy;
        abi::VmLdtReq req{};
        if (addr == 0 || !copy_from_user(&req, addr, sizeof(req))) {
            vm_release_all_vcpus(vm, claimed);
            return abi::kErrPerm;
        }
        constexpr uint32_t kEntries = 8192;
        if (req.first >= kEntries || req.count > kEntries - req.first) {
            vm_release_all_vcpus(vm, claimed);
            return abi::kErrInval;
        }
        if (req.descriptors != 0 && req.count > 0) {
            const uint64_t bytes = static_cast<uint64_t>(req.count) * sizeof(uint64_t);
            if (bytes > (~uint64_t{0}) - req.descriptors) {
                vm_release_all_vcpus(vm, claimed);
                return abi::kErrPerm;
            }
            if constexpr (sizeof(hal::VirtAddr) < sizeof(uint64_t)) {
                if (req.descriptors + bytes > ~hal::VirtAddr{0}) {
                    vm_release_all_vcpus(vm, claimed);
                    return abi::kErrPerm;
                }
            }
        }
        uint64_t batch[64];
        int32_t rc = abi::kErrOk;
        for (uint32_t i = 0; i < req.count && rc == abi::kErrOk;) {
            const uint32_t chunk = (req.count - i < 64u) ? (req.count - i) : 64u;
            if (req.descriptors != 0) {
                const hal::VirtAddr src = static_cast<hal::VirtAddr>(req.descriptors + static_cast<uint64_t>(i) * sizeof(uint64_t));
                if (!copy_from_user(batch, src, chunk * sizeof(uint64_t))) {
                    rc = abi::kErrPerm;
                    break;
                }
            }
            for (uint32_t j = 0; j < chunk; ++j) {
                const uint64_t d = req.descriptors != 0 ? batch[j] : 0u;
                if (!g_hal->vm_set_descriptor(*vm.hal, req.first + i + j, d)) {
                    rc = abi::kErrInval;
                    break;
                }
            }
            i += chunk;
        }
        vm_release_all_vcpus(vm, claimed);
        return rc;
    }
    case abi::kVmCreateIrqChip: {
        if (!g_hal->vm_irqchip) return abi::kErrNotImpl;
        if (vm.irqchip) return abi::kErrExists;
        uint32_t claimed = 0;
        if (!vm_claim_all_vcpus(vm, claimed)) return abi::kErrBusy;
        const bool ok = g_hal->vm_irqchip(*vm.hal, sqe.aux[0], sqe.aux[1], sqe.aux[2]);
        if (ok) __atomic_store_n(&vm.irqchip, true, __ATOMIC_RELEASE);
        vm_release_all_vcpus(vm, claimed);
        return ok ? abi::kErrOk : abi::kErrInval;
    }
    case abi::kVmSetIrq:
        if (!vm.irqchip) return abi::kErrInval;
        if (!g_hal->vm_set_irq) return abi::kErrNotImpl;
        if (sqe.aux[0] > UINT32_MAX || sqe.aux[2] > UINT32_MAX) return abi::kErrInval;
        if (!g_hal->vm_set_irq(*vm.hal, static_cast<uint32_t>(sqe.aux[2]), static_cast<uint32_t>(sqe.aux[0]), sqe.aux[1] != 0)) return abi::kErrInval;
        vm_wake(fe.service_idx);
        return abi::kErrOk;
    case abi::kVmMsi:
        if (!vm.irqchip) return abi::kErrInval;
        if (!g_hal->vm_msi) return abi::kErrNotImpl;
        if (sqe.aux[1] > UINT32_MAX) return abi::kErrInval;
        if (!g_hal->vm_msi(*vm.hal, sqe.aux[0], static_cast<uint32_t>(sqe.aux[1]))) return abi::kErrInval;
        vm_wake(fe.service_idx);
        return abi::kErrOk;
    case abi::kVmRegisterIoEvent: {
        abi::VmIoEvent req{};
        if (addr == 0 || !copy_from_user(&req, addr, sizeof(req))) return abi::kErrPerm;
        return vm_register_ioevent(t, fe.service_idx, req);
    }
    case abi::kVmAttachPci: {
        if (!g_hal->vm_attach_pci) return abi::kErrNotImpl;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (uint32_t sid : vm.shms) {
                const ShmObject* o = shm_obj_locked(sid);
                if (o && (o->lazy || o->cow)) return abi::kErrInval; // the device would find pages missing or CoW
            }
        }
        if (vm.pci_bdf_count >= kMaxVmPciBdfs) return abi::kErrNoMem;
        if (sqe.aux[0] > 0xFFFFu) return abi::kErrInval;
        const uint16_t bdf = static_cast<uint16_t>(sqe.aux[0]);
        PciDevice* dev = nullptr;
        for (PciDevice& d : g_pci_devs) {
            const uint16_t dev_bdf = static_cast<uint16_t>((static_cast<uint16_t>(d.bus) << 8) |
                                                           (static_cast<uint16_t>(d.slot) << 3) | d.func);
            if (dev_bdf == bdf) {
                dev = &d;
                break;
            }
        }
        if (!dev || dev->removed) return abi::kErrNoEnt;
        if (pci_is_bridge(*dev) || (dev->cls == 0x08u && dev->sub == 0x06u)) return abi::kErrPerm;
        const uint32_t pid = process_of(t).pid;
        if ((dev->owner_pid != 0 && dev->owner_pid != pid) || (dev->dma_pid != 0 && dev->dma_pid != pid)) return abi::kErrBusy;
        for (size_t vi = 1; vi < g_vms.size(); ++vi) {
            if (g_vms[vi].refs == 0) continue;
            for (uint8_t i = 0; i < g_vms[vi].pci_bdf_count; ++i)
                if (g_vms[vi].pci_bdfs[i] == bdf) return abi::kErrBusy;
        }
        pci_stop_dma(*dev);
        if (!g_hal->vm_attach_pci(*vm.hal, bdf)) return abi::kErrNoEnt;
        dev->owner_pid = pid;
        vm.pci_bdfs[vm.pci_bdf_count++] = bdf;
        vm.has_pci = true;
        return abi::kErrOk;
    }
    default:
        break;
    }

    if (sqe.aux[0] >= vm.vcpu_count) return abi::kErrInval;
    VcpuObject& v = vm.vcpus[static_cast<size_t>(sqe.aux[0])];
    vcpu_prune_resumer(v);
    if (sqe.op_flags == abi::kVmKick) {
        __atomic_store_n(&v.kicked, true, __ATOMIC_RELEASE);
        if (const uint32_t cpu = __atomic_load_n(&v.cpu, __ATOMIC_SEQ_CST); cpu != 0 && g_hal->ipi_send) g_hal->ipi_send(cpu - 1u);
        vcpu_resume(fe.service_idx, static_cast<uint32_t>(sqe.aux[0]));
        return abi::kErrOk;
    }
    if (__atomic_load_n(&v.running, __ATOMIC_ACQUIRE) || (v.resumer != 0u && v.resumer != t->slot + 1u)) return abi::kErrBusy;
    switch (sqe.op_flags) {
    case abi::kVmGetRegs: {
        if (!g_hal->vcpu_get_regs) return abi::kErrNotImpl;
        bool exp = false;
        if (!__atomic_compare_exchange_n(&v.running, &exp, true, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return abi::kErrBusy;
        abi::VmRegs regs{};
        const bool ok = g_hal->vcpu_get_regs(*v.hal, &regs);
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        if (!ok) return abi::kErrInval;
        return addr != 0 && copy_to_user(addr, &regs, sizeof(regs)) ? abi::kErrOk : abi::kErrPerm;
    }
    case abi::kVmSetRegs: {
        if (!g_hal->vcpu_set_regs) return abi::kErrNotImpl;
        abi::VmRegs regs{};
        if (addr == 0 || !copy_from_user(&regs, addr, sizeof(regs))) return abi::kErrPerm;
        bool exp = false;
        if (!__atomic_compare_exchange_n(&v.running, &exp, true, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return abi::kErrBusy;
        const bool ok = g_hal->vcpu_set_regs(*v.hal, regs);
        __atomic_store_n(&v.running, false, __ATOMIC_RELEASE);
        return ok ? abi::kErrOk : abi::kErrInval;
    }
    case abi::kVmRun:
        return vm_run(t, sqe, fe.service_idx, v, should_resched);
    default:
        return abi::kErrInval;
    }
}

int32_t handle_unserve(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle >= g_services.size() || !g_services[sqe.handle].active) return abi::kErrBadFd;
    const ServiceEndpoint& svc = g_services[sqe.handle];
    if (svc.owner_task_idx != process_of(t).slot) return abi::kErrPerm;
    end_service(sqe.handle);
    return abi::kErrOk;
}

void cleanup_task_services(uint32_t owner_idx) {
    bool served = false;
    for (size_t i = 0; i < g_services.size(); ++i) {
        const ServiceEndpoint& svc = g_services[i];
        if (!svc.active || svc.owner_task_idx != owner_idx) continue;
        served = true;
        end_service(i);
    }
    // Wake any client blocked on an already-popped in-flight single or batch request to this server.
    for (uint32_t ti = served ? tasks_in(TaskState::kBlocked).next(0) : kern::TaskSet::kNone; ti != kern::TaskSet::kNone;
         ti = tasks_in(TaskState::kBlocked).next(ti + 1u)) {
        Task& ct = g_tasks[ti];
        if (ct.blocked_req_owner != owner_idx) continue;
        if (ct.batch_count > 0) {
            for (uint8_t k = 0; k < ct.batch_count; ++k) {
                if (ct.batch_req_ids[k] != 0) {
                    ct.batch_results[k] = abi::kErrReset;
                    trace(TraceEvent::Cancel, ct.id, ct.batch_req_ids[k]);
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
            trace(TraceEvent::Cancel, ct.id, ct.blocked_req_id);
            ct.set_state(TaskState::kRunnable);
            ct.blocked_req_id = 0;
            ct.blocked_req_owner = 0;
            ct.blocked_deadline = 0;
            if (ct.blocked_needs_reply) {
                ct.blocked_needs_reply = false;
                ct.pending_ipc_done = true;
                ct.pending_ipc_status = abi::kErrReset;
            }
            kick_idle_cpu_for(ti);
        }
    }
    if (owner_idx < g_task_count) {
        release_pci_bindings(g_tasks[owner_idx].id);
    }
}

void log_process(const char* what, uint32_t number, const Task& p) {
    if (number) {
        klog_fmt_unlocked_kern("[kern] %s%u -> task #%u (%s)\n",
                               what, static_cast<unsigned>(number),
                               static_cast<unsigned>(p.id), p.name);
    } else {
        klog_fmt_unlocked_kern("[kern] %s%u (%s)\n",
                               what, static_cast<unsigned>(p.id), p.name);
    }
}

int32_t handle_futex_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    FutexKey key{};
    if (!futex_key(t, sqe.addr, &key)) {
        return abi::kErrInval;
    }
    FutexProbe probe;
    probe.enter(wait_list(WaitOn::kFutex, futex_id(*t, key)));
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
    if (const uint64_t us = sqe.aux[1]; us != 0) {
        if (ms == 0) arm_sleep(*t, sqe, 0);
        const uint64_t khz = g_boot->timer_freq_hz / 1000u;
        if (khz != 0) {
            const uint64_t delta = (us > (~uint64_t{0} / khz)) ? ~uint64_t{0} : (us * khz / 1000u);
            t->sleep_until = (delta > ~uint64_t{0} - t->sleep_until) ? ~uint64_t{0} : (t->sleep_until + delta);
        }
    }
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
