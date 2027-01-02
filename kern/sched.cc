// Microkernel: SMP scheduler, clocks, timers, idle, task lifecycle, and signals
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "trace_writer.h"

namespace kern_int {

static volatile uint32_t g_s3_soft_parked_aps = 0u;


void vdso_update_fixed() {
    if (!g_vdso_fixed_counter || g_vdso_pa == 0 || !g_hal || !g_hal->timer_now || !g_boot) return;
    const uint64_t now = g_hal->timer_now();
    const uint64_t elapsed = now >= g_clock_start ? (now - g_clock_start) : 0ULL;
    const uint32_t freq_hz = static_cast<uint32_t>(g_boot->timer_freq_hz);
    if (freq_hz == 0u) return;
    const uint64_t sec = elapsed / freq_hz;
    const uint64_t rem = elapsed % freq_hz;
    const uint64_t bus = (rem * 1000000ULL) / freq_hz;
    const uint64_t rem_us = (rem * 1000000ULL) % freq_hz;
    const uint32_t nsec = static_cast<uint32_t>(bus * 1000ULL + (rem_us * 1000ULL) / freq_hz);

    const uint32_t s_odd = g_vdso_seq + 1u;
    const uint32_t s_even = g_vdso_seq + 2u;
    g_vdso_seq = s_even;

    abi::VdsoClockData d{};
    d.magic = abi::kVdsoClockMagic;
    d.seq = s_odd;
#if defined(__powerpc__) && !defined(__powerpc64__)
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    d.tsc_mode = static_cast<uint32_t>((pvr >> 16) == 1u ? abi::VdsoTscMode::kPpc601Rtc : abi::VdsoTscMode::kArchCounter);
#else
    d.tsc_mode = static_cast<uint32_t>(abi::VdsoTscMode::kArchCounter);
#endif
    d.counter_retry_mask = g_boot->counter_retry_mask;
    d.ns_mult = g_vdso_ns_mult;
    d.ns_shift = g_vdso_ns_shift;
    d.base_nsec = nsec;
    d.base_cycles = now;
    d.base_sec = sec;

    // Seqlock write through phys_write: publish odd seq, body, then even seq.
    g_hal->phys_write(g_vdso_pa + __builtin_offsetof(abi::VdsoClockData, seq), &s_odd, sizeof(s_odd));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    g_hal->phys_write(g_vdso_pa, &d, sizeof(d));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    g_hal->phys_write(g_vdso_pa + __builtin_offsetof(abi::VdsoClockData, seq), &s_even, sizeof(s_even));
}

void init_vdso_clock(const hal::BootInfo& boot) {
#if !defined(__i386__)
    if (abi::kVdsoClockAddr == 0u) return;
    const hal::VirtAddr top_page = boot.user_vbase + boot.user_vsize - boot.page_size;
    if (top_page != static_cast<hal::VirtAddr>(abi::kVdsoClockAddr)) return;
    if (boot.vdso_pa != 0) {
        g_vdso_pa = boot.vdso_pa;
        g_vdso_va = top_page;
        return;
    }
    const uint64_t freq64 = boot.timer_freq_hz;
    if (freq64 == 0u || freq64 > 0xFFFFFFFFULL) return;
    const uint32_t freq_hz = static_cast<uint32_t>(freq64);
    const hal::PhysAddr pa = g_pmm.alloc_page(kern::PageUse::kKernel);
    if (pa == 0) return;
    g_hal->phys_zero(pa, boot.page_size);

    // Compute (ns_mult, ns_shift) such that (cycles * ns_mult) >> ns_shift == cycles * 1e9 / freq_hz.
    uint32_t shift = 20u;
    uint64_t q = (1000000000ULL << shift) / freq_hz;
    while (q >= (1ULL << 32) && shift > 0u) {
        q >>= 1;
        --shift;
    }
    while (q != 0ULL && q < (1ULL << 31) && shift < 63u) {
        q <<= 1;
        ++shift;
    }
    if (q == 0ULL || q >= (1ULL << 32)) {
        g_pmm.free_page(pa);
        return;
    }
    g_vdso_pa = pa;
    (void)g_pmm.retain_page(pa); // Permanent extra ref so CoW can never treat g_vdso_pa as exclusively owned.
    g_vdso_va = top_page;
    g_vdso_ns_mult = static_cast<uint32_t>(q);
    g_vdso_ns_shift = shift;
    g_vdso_fixed_counter = true;
    vdso_update_fixed();
#else
    (void)boot;
#endif
}

bool map_vdso_page(hal::AspaceId aspace) {
    if (g_vdso_va == 0 || g_vdso_pa == 0) return true;
    return g_hal->aspace_map_page(aspace, g_vdso_va, g_vdso_pa, hal::kMapRead);
}

const kern::CpuSet& allowed_cpus(const Task& t) {
    const Task& p = process_of(&t);
    return g_hal->one_cpu_programs && p.threads != 0 ? g_per_cpu[p.last_cpu].self : t.cpus;
}
kern::CpuSet& affinity(Task& t) { return t.cpus; }

void inherit_affinity(Task& t, const Task* parent) { affinity(t).assign(parent ? parent->cpus : g_online_cpus); }

// Return address of the frame at fp: one word above the frame pointer, one below it on RISC-V; 0 where the
// frame layout is not a fixed fp chain. The HAL copy walks the page tables and never faults.
hal::Word pc_caller(hal::Word fp) {
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
    const hal::Word at = fp + sizeof(hal::Word);
#elif defined(__riscv)
    const hal::Word at = fp - sizeof(hal::Word);
#else
    const hal::Word at = 0;
#endif
    hal::Word ra = 0;
    if (!fp || !at || !g_hal->copy_from_user(&ra, static_cast<hal::VirtAddr>(at), sizeof(ra))) return 0;
    return ra;
}

void set_task_id(Task& t, uint32_t id) {
    if (t.id_linked) {
        uint32_t* at = &g_id_heads[t.id & g_id_mask];
        while (*at != t.slot + 1u) at = &g_tasks[*at - 1u].id_next;
        *at = t.id_next;
    }
    t.id = t.pid = id;
    t.id_round = g_id_round;
    t.trace_generation = 0;
    t.exiting = t.ending = false;
    t.swap_nomem_since = 0;
    t.file_wait = t.file_wait_page = t.program_start = t.start_part = t.start_page = 0;
    t.ring_result_due = false;
    t.entered_ring_va = 0;
    t.call_pin_va = 0, t.call_pin_len = 0;
    t.call_pin_cache_va = 0, t.call_pin_cache_len = 0, t.call_pin_cache_gen = 0, t.call_pin_cache_kptr = nullptr;
    t.call_pin_cache_pa = 0;
    t.call_pin_active = 0;
    t.call_pin_lock.reset();
    t.fast_vm_fd = UINT32_MAX, t.fast_vm_id = 0, t.fast_vm_gen = 0, t.fast_vm_ptr = nullptr;
    t.id_next = g_id_heads[id & g_id_mask];
    g_id_heads[id & g_id_mask] = t.slot + 1u;
    t.id_linked = true;
}

uint32_t new_task_id() {
    for (;;) {
        if (g_next_task_id > kTaskIdMax) g_next_task_id = kTaskIdRestart, ++g_id_round;
        const uint32_t id = g_next_task_id++;
        if (!find_task_by_id(id)) return id;
    }
}

// True when no thread of c's core runs anything.
bool core_idle(uint32_t c) {
    uint32_t s = c;
    do {
        if (!g_idle_cpus.test(s)) return false;
        s = g_per_cpu[s].smt_next;
    } while (s != c);
    return true;
}

// CPU of a task pinned to one online CPU with RT priority; kNone if it is not such a task.
uint32_t pinned_rt_cpu(const Task& t) {
    if constexpr (!kRtClass) {
        (void)t;
        return kern::CpuSet::kNone;
    } else {
        if (t.rt_prio == 0) return kern::CpuSet::kNone;
        const kern::CpuSet& a = allowed_cpus(t);
        const uint32_t c = a.next(0);
        if (c == kern::CpuSet::kNone || a.next(c + 1u) != kern::CpuSet::kNone ||
            c >= g_cpu_limit || !g_online_cpus.test(c)) {
            return kern::CpuSet::kNone;
        }
        return c;
    }
}

// A single-CPU RT task reserves that CPU from nice scheduling. This keeps servers and
// background work off the CPU an RT loop is pinned to while that loop sleeps.
void update_rt_reservation(Task& t) {
    if constexpr (!kRtReserve) {
        (void)t;
        return;
    } else {
        const bool active = t.state == TaskState::kRunnable || t.state == TaskState::kBlocked;
        const uint32_t want = active ? pinned_rt_cpu(t) : kern::CpuSet::kNone;
        const uint32_t had = t.rt_cpu1 != 0 ? t.rt_cpu1 - 1u : kern::CpuSet::kNone;
        if (had == want) return;
        if (had != kern::CpuSet::kNone && had < g_cpu_limit && g_per_cpu[had].rt_pinned > 0u) {
            --g_per_cpu[had].rt_pinned;
        }
        if (want != kern::CpuSet::kNone && want < g_cpu_limit) {
            ++g_per_cpu[want].rt_pinned;
        }
        t.rt_cpu1 = want == kern::CpuSet::kNone ? 0u : want + 1u;
    }
}

bool cpu_rt_reserved(uint32_t cpu) {
    if constexpr (!kRtReserve) {
        (void)cpu;
        return false;
    } else {
        return cpu < g_cpu_limit && g_per_cpu[cpu].rt_pinned != 0u;
    }
}

// Whether a nice task has an allowed online CPU that no pinned RT task reserves.
bool has_unreserved_cpu(const Task& t) {
    const kern::CpuSet& allowed = allowed_cpus(t);
    for (uint32_t c = allowed.next(0); c != kern::CpuSet::kNone; c = allowed.next(c + 1u)) {
        if (g_online_cpus.test(c) && !cpu_rt_reserved(c)) return true;
    }
    return false;
}

// Idle CPU for a task: an idle core before the idle sibling of a busy thread, and the CPU it last ran on, then
// its package, before others of the same kind. kNone when all allowed CPUs are busy.
uint32_t pick_idle_cpu(const Task& t, bool whole_core_only) {
    const kern::CpuSet& allowed = allowed_cpus(t);
    const uint32_t last = t.last_cpu;
    const bool avoid_reserved = kRtReserve && t.rt_prio == 0 && has_unreserved_cpu(t);
    const bool last_ok = g_idle_cpus.test(last) && allowed.test(last) &&
                         (!avoid_reserved || !cpu_rt_reserved(last));
    if (last_ok && core_idle(last)) return last;
    uint32_t core = kern::CpuSet::kNone, near_thread = core, thread = core;
    kern::CpuSet::for_each_common(g_idle_cpus, allowed, [&](uint32_t c) {
        if (avoid_reserved && cpu_rt_reserved(c)) return false;
        const bool near = same_package(c, last);
        if (core_idle(c)) {
            if (near || core == kern::CpuSet::kNone) core = c;
            return near;
        }
        uint32_t& slot = near ? near_thread : thread;
        if (slot == kern::CpuSet::kNone) slot = c;
        return false;
    });
    if (core != kern::CpuSet::kNone || whole_core_only) return core;
    if (last_ok) return last;
    return near_thread != kern::CpuSet::kNone ? near_thread : thread;
}

// Makes CPU c look for work.
void kick_cpu(uint32_t c) {
    __atomic_store_n(&g_per_cpu[c].need_resched, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&g_per_cpu[c].watching, __ATOMIC_SEQ_CST) == 0u) g_hal->ipi_send(c);
}

// A caller often blocks next and gives its own CPU to the task, so the choice waits until the lock is released.
void kick_idle_cpu_for(size_t task_idx) {
    if (g_online_cpu_count <= 1u || !g_hal || !g_hal->ipi_send || task_idx >= g_task_count) return;
    g_to_place.set(static_cast<uint32_t>(task_idx));
    g_place_due = true;
}

void wake_cpu_for(const Task& t) {
    if (!t.runnable() || t.running_on_cpu >= 0) return;
    const uint32_t c = pick_idle_cpu(t);
    if (c != kern::CpuSet::kNone) {
        g_idle_cpus.clear(c); // claimed: the next wakeup looks elsewhere
        kick_cpu(c);
        return;
    }
    if (t.rt_prio != 0) {
        // An RT task ready on a busy CPU preempts a lower-priority task there.
        for (uint32_t at = allowed_cpus(t).next(0); at != kern::CpuSet::kNone; at = allowed_cpus(t).next(at + 1u)) {
            if (!g_online_cpus.test(at)) continue;
            const size_t cur = __atomic_load_n(&g_per_cpu[at].current_idx, __ATOMIC_ACQUIRE);
            if (cur < g_task_count && outranks(t, g_tasks[cur])) {
                kick_cpu(at);
                return;
            }
        }
        return;
    }
    // If the task cannot or should not run on our CPU (affinity or RT reservation),
    // nudge an allowed online CPU even if it is currently busy.
    const uint32_t here = current_cpu();
    const bool here_ok = allowed_cpus(t).test(here) &&
                         (t.rt_prio != 0 || !cpu_rt_reserved(here) || !has_unreserved_cpu(t));
    if (!here_ok) {
        const bool avoid_reserved = kRtReserve && t.rt_prio == 0 && has_unreserved_cpu(t);
        for (uint32_t c = allowed_cpus(t).next(0); c != kern::CpuSet::kNone; c = allowed_cpus(t).next(c + 1u)) {
            if (!g_online_cpus.test(c)) continue;
            if (avoid_reserved && cpu_rt_reserved(c)) continue;
            kick_cpu(c);
            break;
        }
    }
}

void place_ready_tasks() {
    g_place_due = false;
    for (uint32_t i = g_to_place.next(0); i != kern::TaskSet::kNone; i = g_to_place.next(i + 1u)) {
        g_to_place.clear(i);
        if (i < g_task_count) wake_cpu_for(g_tasks[i]);
    }
}

// True when a running task should leave cpu: a sibling thread is busy while a whole core it may use is idle.
bool smt_should_move(const Task& t, uint32_t cpu) {
    bool shared = false;
    for (uint32_t s = g_per_cpu[cpu].smt_next; s != cpu; s = g_per_cpu[s].smt_next) shared |= !g_idle_cpus.test(s);
    return shared && pick_idle_cpu(t, true) != kern::CpuSet::kNone;
}

// Ends a wait of the task in kIpcRecvAny.
static void end_receive(size_t i) {
    Task& t = g_tasks[i];
    if (t.state != TaskState::kBlocked || t.blocked_svc_idx != -2) return;
    t.set_state(TaskState::kRunnable);
    t.blocked_irq = -1;
    t.blocked_svc_idx = -1;
    t.sleep_until = 0;
    kick_idle_cpu_for(i);
}

// Wakes the console server for new log text (kern lock held).
void kcons_kick_locked() {
    if (!g_kcons_waiting || __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) == 0u) return;
    g_kcons_waiting = false; // an owner that is awake or waits for something else looks before its next wait
    const int32_t id = __atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE);
    for (size_t i = 0; id >= 0 && i < g_task_count; ++i) {
        Task& t = g_tasks[i];
        if (t.id != static_cast<uint32_t>(id) || t.state == TaskState::kUnused) continue;
        end_receive(i);
        break;
    }
}

// Takes the time of the machine's clock, if it has one that is valid.
void read_machine_clock() {
    const uint64_t secs = g_hal->rtc_unix_secs ? g_hal->rtc_unix_secs() : 0;
    const int64_t base = static_cast<int64_t>(secs) + g_rtc_offset - static_cast<int64_t>(g_timer_ticks / 100u);
    if (secs != 0 && base > 0) store_rtc_base(static_cast<uint64_t>(base));
}

// Sets the time, also that of the machine's clock, and tells the servers that keep another one (kern lock held).
void set_clock(uint64_t secs) {
    const uint64_t elapsed = g_timer_ticks / 100u;
    const int64_t base = static_cast<int64_t>(secs) - static_cast<int64_t>(elapsed);
    store_rtc_base(static_cast<uint64_t>(base));
    const int64_t machine = static_cast<int64_t>(secs) - g_rtc_offset;
    if (g_hal->rtc_set_unix_secs && machine > 0) g_hal->rtc_set_unix_secs(static_cast<uint64_t>(machine));
    ++g_clock_sets;
    for (size_t i = 0; i < g_task_count; ++i) if (g_tasks[i].blocked_clock) end_receive(i);
}

uint64_t load_deadline(const uint64_t& from) {
    if constexpr (sizeof(uintptr_t) == 8) return __atomic_load_n(&from, __ATOMIC_ACQUIRE);
    kern::SpinLockGuard guard(g_clock_lock);
    return from;
}

// With g_clock_lock held.
void store_deadline(uint64_t& to, uint64_t at) {
    if constexpr (sizeof(uintptr_t) == 8) __atomic_store_n(&to, at, __ATOMIC_RELEASE);
    else to = at;
}

bool has_passed(uint64_t at) { return at != 0 && g_hal->timer_now() >= at; }
bool deadline_due(const uint64_t& next) { return has_passed(load_deadline(next)); }
uint64_t reply_deadline() { return g_hal->timer_now() + static_cast<uint64_t>(kIpcReplyTimeoutTicks) * g_tick_interval; }

void await_reply(Task& t, bool limited) {
    t.blocked_deadline = limited ? reply_deadline() : 0;
    t.give_up_at = g_hal->timer_now() + kIpcWorkTimeoutTicks * g_tick_interval;
    note_task_deadline(t, t.blocked_deadline);
}

// A ready task that no CPU runs or keeps for itself.
bool waits_for_cpu(const Task& t) {
    return !__atomic_load_n(&t.stopped, __ATOMIC_RELAXED) && __atomic_load_n(&t.held_by, __ATOMIC_RELAXED) == 0 && __atomic_load_n(&t.running_on_cpu, __ATOMIC_ACQUIRE) == -1;
}

// One for which a CPU is idle that may run it. A busy CPU was told when the task woke, another time would cut a slice short.
bool waits_beside_idle(const Task& t) {
    return waits_for_cpu(t) && (t.rt_prio != 0 || pick_idle_cpu(t) != kern::CpuSet::kNone);
}

// Lock-free hint for an idle CPU: something to run here, a deadline, or another CPU asked for a look. May be
// stale, so the caller decides again under the kern lock.
bool idle_cpu_has_work(hal::CpuId cpu) {
    if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) return true;
    if (__atomic_load_n(&g_per_cpu[cpu].need_resched, __ATOMIC_ACQUIRE) != 0u || deadline_due()) return true;
    if (__atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u && __atomic_load_n(&g_kcons_waiting, __ATOMIC_ACQUIRE)) return true;
    if (__atomic_load_n(&g_rq_total, __ATOMIC_ACQUIRE) == 0u) return false;
    // Also its own queue may hold tasks that it cannot take, as those held for another CPU.
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (task_eligible_for_cpu(i, cpu)) return true;
    return false;
}

bool any_server_runnable() {
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (g_tasks[i].is_server && !g_tasks[i].stopped) return true;
    return false;
}


// Counts the ticks since the last call, on any CPU.
void advance_clock() {
    const uint64_t now = g_hal->timer_now();
    if constexpr (sizeof(uintptr_t) == 8) {
        if (now < __atomic_load_n(&g_clock_due, __ATOMIC_ACQUIRE)) return;
    }
    kern::SpinLockGuard guard(g_clock_lock);
    if (now < g_clock_due) return;
    const uint64_t passed = (now - g_clock_due) / g_tick_interval + 1u;
    g_timer_ticks = g_timer_ticks + passed;
    const uint64_t due = g_clock_due + passed * g_tick_interval;
    if constexpr (sizeof(uintptr_t) == 8) __atomic_store_n(&g_clock_due, due, __ATOMIC_RELEASE);
    else g_clock_due = due;
}

uint64_t time_after_ms(uint64_t ms) {
    const uint64_t now = g_hal->timer_now();
    if (g_tick_interval == 0) return now + 1u;
    uint64_t delta = 0;
    if (g_ms_interval && ((ms | g_ms_interval) >> 32) == 0) {
        delta = ms * g_ms_interval + 1u; // the usual case, without a division
    } else {
        const uint64_t max_ms = (~uint64_t{0} - 9u) / g_tick_interval;
        if (ms >= max_ms) return ~uint64_t{0};
        delta = (ms * g_tick_interval + 9u) / 10u + 1u;
    }
    return (delta > ~uint64_t{0} - now) ? ~uint64_t{0} : (now + delta);
}

uint64_t time_of_tick(uint64_t tick) {
    kern::SpinLockGuard guard(g_clock_lock);
    return g_clock_due + (tick - g_timer_ticks - 1u) * g_tick_interval;
}

uint64_t timer_to_us(uint64_t t) {
    const uint64_t khz = g_boot->timer_freq_hz / 1000u;
    if (khz == 0) return g_timer_ticks * 10000u;
    const uint64_t ms = t / khz;
    const uint64_t rest = t % khz;
    return ms * 1000u + (rest * 1000u) / khz;
}

void timer_to_timespec(uint64_t t, uint64_t* out_sec, uint32_t* out_nsec) {
    uint64_t freq = g_boot->timer_freq_hz;
    if (freq == 0u) {
        const uint64_t ms = g_timer_ticks * 10ULL;
        *out_sec = ms / 1000u;
        *out_nsec = static_cast<uint32_t>(ms % 1000u) * 1000000u;
        return;
    }
    while (freq > 0xFFFFFFFFULL) {
        t >>= 1;
        freq >>= 1;
    }
    *out_sec = t / freq;
    const uint64_t rem = t % freq;
    const uint64_t us = (rem * 1000000ULL) / freq;
    const uint64_t rem_us = (rem * 1000000ULL) % freq;
    *out_nsec = static_cast<uint32_t>(us * 1000ULL + (rem_us * 1000ULL) / freq);
}

// Time a CPU had no work until `now`, with the sleep it is in (kern lock held).
uint64_t idle_time(const PerCpu& pc, uint64_t now) {
    const uint64_t since = load_deadline(pc.idle_since);
    return pc.idle_time + (since != 0 && now > since ? now - since : 0);
}

void note_idle_since(PerCpu& pc, uint64_t at) {
    if constexpr (sizeof(uintptr_t) == 8) return store_deadline(pc.idle_since, at);
    kern::SpinLockGuard guard(g_clock_lock);
    store_deadline(pc.idle_since, at);
}

void set_timer(PerCpu& pc, uint64_t at) {
    pc.timer_at = at;
    g_hal->timer_set_next(at);
}

void note_local_deadline(PerCpu& pc, uint64_t at) {
    if constexpr (sizeof(uintptr_t) == 8) {
        uint64_t cur = __atomic_load_n(&pc.local_deadline, __ATOMIC_RELAXED);
        while (cur == 0 || at < cur) {
            if (__atomic_compare_exchange_n(&pc.local_deadline, &cur, at, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) break;
        }
    } else {
        kern::SpinLockGuard guard(g_clock_lock);
        if (pc.local_deadline == 0 || at < pc.local_deadline) pc.local_deadline = at;
    }
}

// Takes the alarm for the next deadline unless another CPU wakes early enough for it. g_clock_lock held.
bool take_alarm(uint32_t cpu) {
    const uint64_t at = g_next_deadline;
    if (g_alarm_cpu == cpu) g_alarm_cpu = kern::CpuSet::kNone;
    if (at == 0 || (g_alarm_cpu != kern::CpuSet::kNone && g_alarm_at <= at)) return false;
    g_alarm_cpu = cpu;
    g_alarm_at = at;
    return true;
}

// Sets the timer of this CPU for at, or for the next deadline if that is earlier. One that has passed is for the
// caller to handle.
void arm_timer(uint32_t cpu, uint64_t at) {
    const uint64_t now = g_hal->timer_now();
    {
        kern::SpinLockGuard guard(g_clock_lock);
        if (take_alarm(cpu)) {
            if (g_alarm_at <= now) g_alarm_cpu = kern::CpuSet::kNone;
            else if (g_alarm_at < at) at = g_alarm_at;
        }
    }
    if constexpr (kRtLocalTimer) {
        const uint64_t local = load_deadline(g_per_cpu[cpu].local_deadline);
        if (local != 0 && local > now && local < at) at = local;
    }
    if (const uint64_t look = g_per_cpu[cpu].hold_at; look != 0 && look < at) at = look;
    // More interrupts in the first 10 s after boot, for a seed within a second or two.
    if (!random_seeded() && cpu == g_boot->boot_cpu_id && g_timer_ticks < 1000u) {
        const uint64_t soon = now + g_boot->timer_freq_hz / 1000u;
        if (soon < at) at = soon;
    }
    set_timer(g_per_cpu[cpu], at);
}

void note_timer_deadline(uint64_t at) {
    if (at == 0) return;
    const uint32_t cpu = current_cpu();
    PerCpu& pc = g_per_cpu[cpu];
    // Each CPU also tracks its own next deadline, so a task pinned there is woken by
    // its local timer instead of waiting for another CPU's alarm and an IPI.
    if constexpr (kRtLocalTimer) note_local_deadline(pc, at);
    {
        kern::SpinLockGuard guard(g_clock_lock);
        if constexpr (kRtLocalTimer) {
            if (g_next_deadline == 0 || at < g_next_deadline) {
                store_deadline(g_next_deadline, at);
                (void)take_alarm(cpu);
            }
        } else {
            if (g_next_deadline != 0 && g_next_deadline <= at) return;
            store_deadline(g_next_deadline, at);
            if (!take_alarm(cpu)) return;
        }
    }
    if (at < pc.timer_at) set_timer(pc, at);
}

// Interrupts this CPU at the given time at the latest, whatever it runs.
void limit_timer(uint64_t at) {
    PerCpu& pc = g_per_cpu[current_cpu()];
    if (at < pc.timer_at) {
        static uint64_t cached_freq = 0;
        static uint64_t cached_slop = 0;
        const uint64_t freq = g_boot->timer_freq_hz;
        if (freq != cached_freq) {
            cached_freq = freq;
            cached_slop = freq / 31250ULL; // ~32 us slop to avoid timer-reprogramming jitter
        }
        if (pc.timer_at - at > cached_slop) set_timer(pc, at);
    }
}

void arm_sleep(Task& t, const abi::Sqe& sqe, uint64_t ms, bool lazy) {
    t.sleep_until = time_after_ms(ms);
    t.sleep_call = TimedCall::of(sqe);
    t.sleep_lazy = lazy;
}

// Each time the task blocks for the sleep.
void note_sleep(Task& t) {
    if (!t.sleep_lazy || t.sleep_until == 0) return note_task_deadline(t, t.sleep_until);
    g_timed.set(t.slot);
    kern::SpinLockGuard guard(g_clock_lock);
    if (g_next_lazy == 0 || t.sleep_until < g_next_lazy) store_deadline(g_next_lazy, t.sleep_until);
}

// Sets the timer of this CPU for the next tick and returns how many have passed since the last one.
uint32_t arm_next_tick(uint32_t cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    const uint64_t now = g_hal->timer_now();
    uint32_t passed = 1;
    pc.tick_deadline += g_tick_interval;
    if (now >= pc.tick_deadline) {
        const uint64_t missed = (now - pc.tick_deadline) / g_tick_interval + 1u;
        pc.tick_deadline += missed * g_tick_interval;
        passed += static_cast<uint32_t>(missed);
    }
    arm_timer(cpu, pc.tick_deadline);
    return passed;
}

void start_ticks(uint32_t cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    advance_clock();
    {
        kern::SpinLockGuard guard(g_clock_lock);
        // Right after the clock and not on all CPUs at the same time.
        pc.tick_deadline = g_clock_due + (g_tick_interval >> 6) + (cpu % 32u) * (g_tick_interval >> 10);
    }
    pc.ticking = true;
    arm_timer(cpu, pc.tick_deadline);
}

// Stops the tick of this idle CPU. Its timer is set for the next deadline unless another CPU has it.
void arm_idle_timer(uint32_t cpu) {
    constexpr uint32_t kLongestSleep = 20u * 100u; // ticks; 32-bit counters need a look at times
    advance_clock();
    g_per_cpu[cpu].ticking = false;
    arm_timer(cpu, g_hal->timer_now() + kLongestSleep * g_tick_interval);
}

// Whether the timer of some CPU is set for the next deadline.
bool deadline_covered() {
    kern::SpinLockGuard guard(g_clock_lock);
    return g_next_deadline == 0 || (g_alarm_cpu != kern::CpuSet::kNone && g_alarm_at <= g_next_deadline);
}

uint64_t us_to_timer(uint32_t us) { return (g_boot->timer_freq_hz * us) / 1000000u; }

// Takes the states the HAL knows about that are not in the list yet.
void update_idle_states() {
    hal::IdleState info{};
    while (g_hal->idle_state && g_idle_count < g_idle_limit && g_hal->idle_state(g_idle_count, &info)) {
        g_idle_choices[g_idle_count].info = info;
        g_idle_choices[g_idle_count].residency = us_to_timer(info.residency_us);
        __atomic_store_n(&g_idle_count, g_idle_count + 1u, __ATOMIC_RELEASE);
    }
}

// The deepest state that pays off before the timer, unless most recent sleeps of this CPU were shorter.
uint32_t choose_idle_state(const IdleUse* use, uint32_t states, uint64_t until_timer, uint32_t* deepest) {
    uint32_t best = 0, total = 0, shorter = 0;
    for (uint32_t i = 0; i < states; ++i) {
        if (g_idle_choices[i].residency <= until_timer) best = i;
        total += use[i].seen;
    }
    *deepest = best;
    for (uint32_t i = 0; i < best; ++i) {
        shorter += use[i].seen;
        if (shorter * 2u > total) return i;
    }
    return best;
}

void count_idle(IdleUse* use, uint32_t states, uint32_t state, uint64_t slept) {
    ++use[state].entries;
    use[state].time += slept;
    uint32_t suited = 0;
    for (uint32_t i = 0; i < states; ++i) {
        use[i].seen -= use[i].seen >> 3;
        if (g_idle_choices[i].residency <= slept) suited = i;
    }
    use[suited].seen += 1024u;
}

void sleep_once(hal::CpuId cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    const uint32_t states = __atomic_load_n(&g_idle_count, __ATOMIC_ACQUIRE);
    const uint64_t from = g_hal->timer_now();
    if (pc.idle_since == 0) note_idle_since(pc, from);
    if (states == 0) {
        g_hal->wait_for_interrupt();
        pc.idle_until = g_hal->timer_now();
        return;
    }
    IdleUse* use = g_idle_use + static_cast<size_t>(cpu) * g_idle_limit;
    uint32_t deepest = 0;
    const uint32_t state = choose_idle_state(use, states, pc.timer_at > from ? pc.timer_at - from : 0, &deepest);
    // Without a tick, a sleep that turns out long would stay in the shallow state: look again once it is.
    if (const uint64_t look = from + 2u * g_idle_choices[deepest].residency; state < deepest && !pc.ticking && look < pc.timer_at) {
        g_hal->timer_set_next(look);
    }
    if (g_idle_choices[state].info.watches) __atomic_store_n(&pc.watching, 1u, __ATOMIC_SEQ_CST);
    if (!idle_cpu_has_work(cpu)) g_hal->idle_enter(state, &pc.need_resched);
    __atomic_store_n(&pc.watching, 0u, __ATOMIC_SEQ_CST);
    pc.idle_until = g_hal->timer_now();
    count_idle(use, states, state, pc.idle_until - from);
}

// Sleeps until there may be work. Enters and returns without the kern lock and with interrupts masked.
void wait_for_work(hal::CpuId cpu) {
    PerCpu& pc = g_per_cpu[cpu];
    if (g_hal->one_cpu_programs) kern::cpu_relax(); // what this CPU cannot do may be the turn of another one
    if (!pc.ticking) arm_idle_timer(cpu);
    while (!idle_cpu_has_work(cpu)) {
        sleep_once(cpu);
        ++pc.wakeups;
        advance_clock();
        if (!pc.ticking && !deadline_covered()) arm_idle_timer(cpu);
    }
}

void shutdown_if_finished() {
    if (g_seen_client_task && !any_client_alive() && !any_pending_service_msgs() && !any_server_runnable() && !swap_has_pending_io()) {
        static bool started = false;
        if (started) { // another CPU is already shutting down
            kern_lock_release();
            g_hal->cpu_idle();
        }
        started = true;
        KlogBuf log;
        log.fmt("[kern] all client tasks exited (switches=%llu, ipc_replies=%llu, zero_copy=%llu, timer_ticks=%llu",
                static_cast<unsigned long long>(g_context_switches),
                static_cast<unsigned long long>(g_ipc_replies),
                static_cast<unsigned long long>(g_zero_copy_writes),
                static_cast<unsigned long long>(g_timer_ticks));
        log.puts("). Shutting down.\n");
        kern_lock_release();
        kcons_reclaim();
        kwrite_buf(log.data, log.len);
        g_hal->shutdown();
        for (;;) {
        }
    }
}

// Exited processes that no CPU runs give back their memory and devices before the parent reaps them, also when
// it never does. Processes with threads left wait for the reap, which stops the threads first.
void reclaim_exited_tasks() {
    for (uint32_t i : g_unreclaimed) {
        Task& t = g_tasks[i];
        const bool exited = t.state == TaskState::kExited && !t.is_thread;
        if (exited && __atomic_load_n(&t.running_on_cpu, __ATOMIC_ACQUIRE) != -1) continue;
        g_unreclaimed.clear(i);
        if (exited && t.session == UINT32_MAX) reap_task(t);
        else if (exited && t.aspace != hal::kInvalidAspace) release_task_resources(t);
    }
}

// A server has told nothing about its files any more.
void forget_readiness(uint32_t svc_idx) {
    const auto forget = [](Readiness& r) {
        detach_all_poll_waits(r.pollers);
        r = Readiness{};
    };
    forget(g_services[svc_idx].ready);
    for (size_t i = 1; i < g_open_files.size(); ++i)
        if (g_open_files[i].refs != 0 && g_open_files[i].service_idx == svc_idx) forget(g_open_files[i].ready);
}

void deliver_pending_signal(Task& t) {
    if (t.pending_sig_mask == 0 || !takes_signals(t)) return;
    const auto sig = static_cast<uint32_t>(__builtin_ctz(t.pending_sig_mask));
    t.pending_sig_mask &= ~(1u << sig);
    deliver_signal(t.slot, sig);
}

// Last step of an exit: frees the names and descriptors of the process and tells its parent.
void finish_exit(Task& p) {
    if (!p.exiting || p.state != TaskState::kTransition || p.threads != 0) return;
    if (p.running_on_cpu != -1 && p.running_on_cpu != static_cast<int32_t>(current_cpu())) return;
    pm_s3_on_task_exit(p.slot);
    pm_s4_on_task_exit(p.slot);
    if (g_s3_saved_aff_slot == p.slot) g_s3_saved_aff_slot = kNoTask;
    cleanup_task_services(p.slot);
    end_hold(p);
    close_task_fds(p);
    // Only detached sessions opt in. Keep ordinary child wait semantics until
    // the leader exits, then collect even jobs whose shell has already gone.
    if (p.session && p.session == p.pid) {
        p.session = UINT32_MAX;
        for (size_t i = 0; i < g_task_count; ++i) {
            Task& member = g_tasks[i];
            if (member.is_thread || member.state == TaskState::kUnused || member.session != p.pid) continue;
            member.session = UINT32_MAX;
            if (member.state == TaskState::kExited) g_unreclaimed.set(member.slot);
            else if (begin_exit(member, 137, abi::kSigKill)) finish_exit(member);
        }
    }
    p.set_state(TaskState::kExited);
    debug_exited(p);
    wake_task_waiters(p);
}

// Frees an ended thread that no CPU runs.
void end_thread(Task& t) {
    Task& p = process_of(&t);
    reap_task(t);
    finish_exit(p);
}

// Ends one thread; one that runs is freed when it leaves its CPU.
void stop_thread(Task& t) {
    t.ending = true;
    forget_waits(t);
    t.set_state(TaskState::kExited);
    if (t.running_on_cpu == -1) end_thread(t);
    else interrupt_task(t);
}

// Stops all threads of a process; finish_exit() completes the exit, at the latest when the last one left its CPU.
bool begin_exit(Task& p, uint32_t code, uint32_t sig) {
    if (p.exiting) return false;
    p.exiting = p.ending = true;
    p.exit_code = code;
    p.exit_signal = sig;
    debug_drop_all(p.pid);
    p.alarm_at = 0;
    forget_waits(p);
    p.set_state(TaskState::kTransition);
    interrupt_task(p);
    for_threads(p, stop_thread);
    return true;
}

void task_left_cpu(Task& t) {
    Task& p = process_of(&t);
    if (t.is_thread) {
        if (t.state == TaskState::kExited) end_thread(t);
    } else if (t.exiting) {
        finish_exit(t);
        wake_task_waiters(t);
    }
    if (p.debug != 0 && off_all_cpus(p) && debug_pending(p)) wake_debugger(g_debug_targets[p.debug - 1u].debugger);
}

// Programs make way for woken services at once. Other services finish what they are doing, unless it takes long.
bool makes_way(const Task& t) { return !t.is_server || t.computes; }

// Next task for the CPU: best priority first, preferring this CPU's O(1) local runqueue, then work-stealing
// from the busiest eligible peer CPU (same package before remote). old_idx only runs again if no equal/higher
// priority peer task is waiting.
size_t pick_ready(hal::CpuId cpu, size_t old_idx, bool expired, bool leave) {
    PerCpu& me = g_per_cpu[cpu];
    const size_t last = me.robin_idx;
    const bool old_ok = old_idx < g_task_count && task_eligible_for_cpu(old_idx, cpu);
    const uint32_t old_level = old_ok ? sched_level_of(g_tasks[old_idx]) : static_cast<uint32_t>(kSchedLevels);
    // A task that a service has interrupted goes on with the rest of its slice.
    const bool resume = last != old_idx && last < g_task_count && g_tasks[last].rq_cpu1 != 0 &&
                        task_eligible_for_cpu(last, cpu) && g_tasks[last].time_slice != 0;
    // A real-time task only leaves the CPU to its equals when it waits or yields.
    const bool keep = !expired && !leave && old_ok && g_tasks[old_idx].rt_prio != 0;

    uint64_t avail_levels = me.rq_levels;
    if (__atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) > me.rq_count) {
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            if (c != cpu) avail_levels |= g_per_cpu[c].rq_levels;
        }
    }
    if (!leave && old_ok) avail_levels |= 1ULL << old_level;

    for (uint64_t levels = avail_levels; levels != 0; levels &= levels - 1u) {
        const uint32_t level = static_cast<uint32_t>(__builtin_ctzll(levels));
        if (keep && old_level == level) return old_idx;
        if (level < static_cast<uint32_t>(kRtPriLevels) && resume && sched_level_of(g_tasks[last]) == level) return last;
        if (!expired && __atomic_load_n(&g_woken_count, __ATOMIC_RELAXED) != 0u) {
            const size_t woken = pick_woken(cpu, old_idx, [level](const Task& t) { return sched_level_of(t) == level; });
            if (woken != kNoTask) return woken;
        }
        if (resume && sched_level_of(g_tasks[last]) == level) return last;

        // 1. O(1) pop from this CPU's local runqueue at this priority level.
        for (uint32_t idx1 = me.rq_lists[level].head; idx1 != 0; idx1 = g_tasks[idx1 - 1u].rq_next) {
            const size_t cand = idx1 - 1u;
            if (task_eligible_for_cpu(cand, cpu)) return cand;
        }

        // 2. Cache-aware work-stealing: prefer busiest same-package peer first, then busiest remote peer.
        uint32_t best_peer = kern::CpuSet::kNone, best_load = 0;
        bool best_same_pkg = false;
        size_t best_cand = kNoTask;
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            if (c == cpu || (g_per_cpu[c].rq_levels & (1ULL << level)) == 0) continue;
            const uint32_t load = g_per_cpu[c].rq_count;
            const bool same_pkg = same_package(c, cpu);
            if (best_peer != kern::CpuSet::kNone) {
                if (best_same_pkg && !same_pkg) continue;
                if (best_same_pkg == same_pkg && load <= best_load) continue;
            }
            for (uint32_t idx1 = g_per_cpu[c].rq_lists[level].head; idx1 != 0; idx1 = g_tasks[idx1 - 1u].rq_next) {
                const size_t cand = idx1 - 1u;
                if (task_eligible_for_cpu(cand, cpu)) {
                    best_peer = c;
                    best_load = load;
                    best_same_pkg = same_pkg;
                    best_cand = cand;
                    break;
                }
            }
        }
        if (best_cand != kNoTask) {
            ++me.steals;
            return best_cand;
        }
        if (!leave && old_ok && old_level == level) return old_idx;
    }
    return kNoTask;
}

void note_wait(Task& t) {
    if (t.woke && t.hands_over < kHandsOver) ++t.hands_over;
    t.woke = false;
    t.time_slice = 0; // waiting ends a slice
    t.computes = false;
}

// A program that answers or asks another one mostly waits next. Then the other one best goes on right here: an idle
// CPU would be woken for nothing, or both would wake each other in turns. The timer limits the guess.
void hold_ready_task(Task& waker, PerCpu& pc, hal::CpuId cpu) {
    waker.woke = true;
    if (waker.hands_over < kHandsOver || pc.held != kNoTask) return;
    const uint32_t i = g_to_place.next(0);
    if (i == kern::TaskSet::kNone || g_to_place.next(i + 1u) != kern::TaskSet::kNone) return;
    if (!task_eligible_for_cpu(i, cpu) || g_tasks[i].running_on_cpu != -1) return;
    g_to_place.clear(i);
    g_place_due = false;
    pc.held = i;
    g_tasks[i].held_by = cpu + 1u;
    pc.held_seen = false;
    if (pc.hold_at != 0) return;
    pc.hold_at = g_hal->timer_now() + g_hold_time;
    if (pc.hold_at < pc.timer_at) set_timer(pc, pc.hold_at);
}

// The CPU runs another task now: if that is not the held one, an idle CPU may take it.
void release_held(PerCpu& pc) {
    if (pc.held == kNoTask) return;
    g_to_place.set(static_cast<uint32_t>(pc.held));
    g_place_due = true;
    __atomic_store_n(&g_tasks[pc.held].held_by, 0u, __ATOMIC_RELAXED);
    pc.held = kNoTask;
}

// Timer interrupt: true when the held task has waited too long.
bool held_too_long(PerCpu& pc) {
    if (pc.hold_at == 0) return false;
    const uint64_t now = g_hal->timer_now();
    if (now < pc.hold_at) return false;
    pc.hold_at = 0;
    if (pc.held == kNoTask) return false;
    if (!pc.held_seen) {
        pc.held_seen = true;
        pc.hold_at = now + g_hold_time;
        return false;
    }
    __atomic_store_n(&g_tasks[pc.held].held_by, 0u, __ATOMIC_RELAXED);
    pc.held = kNoTask;
    if (pc.current_idx < g_task_count) { // each wrong guess doubles the waits until the next one
        Task& t = g_tasks[pc.current_idx];
        if (t.ran_on < kMaxRanOn) ++t.ran_on;
        t.hands_over = static_cast<int8_t>(-(1 << t.ran_on));
        t.woke = false;
    }
    return true;
}

// True when an RT task that may run on cpu is ready.
bool any_rt_ready_for(hal::CpuId cpu) {
    if constexpr (!kRtClass) {
        (void)cpu;
        return false;
    } else {
        constexpr uint64_t kRtMask = (1ULL << kRtPriLevels) - 1u;
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            uint64_t levels = g_per_cpu[c].rq_levels & kRtMask;
            for (; levels != 0; levels &= levels - 1u) {
                const uint32_t level = static_cast<uint32_t>(__builtin_ctzll(levels));
                for (uint32_t idx1 = g_per_cpu[c].rq_lists[level].head; idx1 != 0; idx1 = g_tasks[idx1 - 1u].rq_next) {
                    if (task_eligible_for_cpu(idx1 - 1u, cpu)) return true;
                }
            }
        }
        return false;
    }
}

void schedule_next() {
    const hal::CpuId cpu = current_cpu();
    if (const size_t cur = g_per_cpu[cpu].current_idx; cur < g_task_count && g_tasks[cur].ring_result_due) {
        static bool told = false; // a ring_enter path that switches away itself: its result would be lost
        if (!told) klog_fmt_unlocked_kern("[kern] BUG: task #%u switched away inside ring_enter\n", g_tasks[cur].id);
        told = true;
    }
    uint64_t brief = 0; // a short idle period that just ended
    bool woke = false;
    reclaim_exited_tasks();
    // IPC handoffs donate the remaining slice, so a client/server pair cannot outrun round robin.
    auto switch_to = [&](size_t next_idx, bool donate = false) {
        const size_t old_idx = g_per_cpu[cpu].current_idx;
        clear_woken(static_cast<uint32_t>(next_idx));
        g_tasks[next_idx].dequeue_ready();
        g_per_cpu[cpu].idle_brief += brief;
        if (next_idx != old_idx) {
            bool left = false;
            uint8_t slice_left = g_tasks[next_idx].time_slice;
            if (donate) {
                // RT tasks neither donate nor receive a nice slice; they keep their own FIFO budget.
                slice_left = old_idx < g_task_count && !g_tasks[old_idx].rt_prio && !g_tasks[next_idx].rt_prio
                                 ? g_tasks[old_idx].time_slice
                                 : 0;
            }
            release_held(g_per_cpu[cpu]);
            if (old_idx < g_task_count && !g_tasks[old_idx].runnable()) note_wait(g_tasks[old_idx]);
            if (old_idx < g_task_count && g_tasks[old_idx].running_on_cpu == static_cast<int32_t>(cpu)) {
                g_tasks[old_idx].running_on_cpu = -1;
                if (g_tasks[old_idx].runnable()) g_tasks[old_idx].enqueue_ready(false);
                left = true;
            }
            g_per_cpu[cpu].current_idx = next_idx;
            if (!g_per_cpu[cpu].ticking) start_ticks(cpu);
            g_tasks[next_idx].running_on_cpu = static_cast<int32_t>(cpu);
            g_tasks[next_idx].last_cpu = cpu;
            g_tasks[next_idx].time_slice =
                slice_left ? slice_left : slice_for(g_tasks[next_idx]);
            if (tracing()) trace_switch(cpu, &g_tasks[next_idx], old_idx < g_task_count ? &g_tasks[old_idx] : nullptr);
            ++g_context_switches;
            ++g_per_cpu[cpu].switches;
            ++g_tasks[next_idx].switches;
            g_hal->task_set_current(&g_tasks[next_idx].ctx, g_tasks[next_idx].aspace);
            if (left) task_left_cpu(g_tasks[old_idx]);
            if (old_idx < g_task_count && g_tasks[old_idx].state == TaskState::kRunnable) {
                kick_idle_cpu_for(old_idx);
            }
        } else {
            g_tasks[next_idx].running_on_cpu = static_cast<int32_t>(cpu);
            g_tasks[next_idx].last_cpu = cpu;
            g_tasks[next_idx].time_slice = slice_for(g_tasks[next_idx]);
        }
        __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
    };

    for (;;) {
        const uint32_t quiesce = __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE);
        if (quiesce != 0u && cpu != g_boot->boot_cpu_id) {
            const size_t cur_i = g_per_cpu[cpu].current_idx;
            if (cur_i < g_task_count && g_tasks[cur_i].running_on_cpu == static_cast<int32_t>(cpu)) {
                g_tasks[cur_i].running_on_cpu = -1;
                if (g_tasks[cur_i].runnable()) g_tasks[cur_i].enqueue_ready(false);
            }
            release_held(g_per_cpu[cpu]);
            g_per_cpu[cpu].hold_at = 0;
            g_per_cpu[cpu].current_idx = kNoTask;
            g_hal->task_set_current(nullptr, hal::kInvalidAspace);
            if (cur_i < g_task_count) task_left_cpu(g_tasks[cur_i]);
            g_idle_cpus.clear(cpu);
            __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&g_per_cpu[cpu].idle, 0u, __ATOMIC_RELEASE);
            if (quiesce == 1u) {
                kern_lock_release();
                __atomic_fetch_add(&g_s3_soft_parked_aps, 1u, __ATOMIC_ACQ_REL);
                while (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) == 1u) {
                    service_pending_tlb_shootdown(cpu);
                    service_cpu_reg_request(cpu);
                    service_mailbox(cpu);
                    kern::cpu_relax();
                }
                if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) >= 2u) {
                    __atomic_store_n(&g_per_cpu[cpu].online, 0u, __ATOMIC_RELEASE);
                    if (g_hal->reboot_poll) g_hal->reboot_poll();
                    __atomic_fetch_add(&g_s3_parked_aps, 1u, __ATOMIC_ACQ_REL);
                    g_hal->halt();
                }
                __atomic_fetch_sub(&g_s3_soft_parked_aps, 1u, __ATOMIC_ACQ_REL);
                kern_lock_acquire();
                continue;
            }
            __atomic_store_n(&g_per_cpu[cpu].online, 0u, __ATOMIC_RELEASE);
            kern_lock_release();
            if (g_hal->reboot_poll) g_hal->reboot_poll();
            __atomic_fetch_add(&g_s3_parked_aps, 1u, __ATOMIC_ACQ_REL);
            g_hal->halt();
        }
        shutdown_if_finished();
        const size_t old_idx = g_per_cpu[cpu].current_idx;
        // An expired slice goes to round robin; IPC preferences would hand the CPU straight back.
        const bool expired = old_idx < g_task_count && g_tasks[old_idx].runnable() && g_tasks[old_idx].time_slice == 0;
        // A ready RT task is never bypassed by the service and IPC preferences below.
        const bool rt_pending = any_rt_ready_for(cpu);
        // 0. Woken services, such as drivers with an interrupt. They use up the slice, so programs get their turn.
        const size_t woken = (expired || rt_pending) ? kNoTask : pick_woken(cpu, old_idx, [](const Task& t) { return t.is_server; });
        if (woken != kNoTask) {
            switch_to(woken, true);
            return;
        }
        // 1. Direct IPC handoff (L4-style fast path) if eligible on this CPU.
        if (!rt_pending && !expired && g_handoff_target < g_task_count) {
            const size_t target = g_handoff_target;
            const bool queue_pressure = any_ready_service([](const ServiceEndpoint& svc) { return svc.used() >= kServiceQueueMin / 2; });
            if (!queue_pressure && target != old_idx && task_eligible_for_cpu(target, cpu)) {
                g_handoff_target = kNoTask;
                switch_to(target, true);
                return;
            }
            if (g_tasks[target].state != TaskState::kRunnable || g_tasks[target].running_on_cpu != -1) {
                g_handoff_target = kNoTask;
            }
        }
        // 2. Low-latency microkernel priority: prefer runnable servers with pending IPC messages.
        size_t server = kNoTask;
        if (!rt_pending && !expired && any_ready_service([&](const ServiceEndpoint& svc) {
                server = svc.owner_task_idx;
                return server < g_task_count && server != old_idx && task_eligible_for_cpu(server, cpu);
            })) {
            switch_to(server, true);
            return;
        }
        // 3. Priority + cache-warm affinity + round-robin load balancing across all online CPUs.
        const bool leave = expired && smt_should_move(g_tasks[old_idx], cpu);
        const size_t best_idx = pick_ready(cpu, old_idx, expired, leave);
        if (best_idx != kNoTask) {
            const bool head_start = !expired && g_woken.test(static_cast<uint32_t>(best_idx));
            if (!head_start) g_per_cpu[cpu].robin_idx = best_idx;
            switch_to(best_idx, head_start);
            return;
        }
        // No runnable task eligible for this CPU: release current task, drop g_kern_lock, and sleep.
        if (woke) ++g_per_cpu[cpu].empty_wakeups;
        const bool left = old_idx < g_task_count && g_tasks[old_idx].running_on_cpu == static_cast<int32_t>(cpu);
        if (left) {
            g_tasks[old_idx].running_on_cpu = -1;
            if (g_tasks[old_idx].runnable()) g_tasks[old_idx].enqueue_ready(false);
        }
        if (left && !g_tasks[old_idx].runnable()) note_wait(g_tasks[old_idx]);
        release_held(g_per_cpu[cpu]);
        g_per_cpu[cpu].hold_at = 0;
        if (left && tracing()) trace_switch(cpu, nullptr, &g_tasks[old_idx]);
        g_per_cpu[cpu].current_idx = kNoTask;
        g_hal->task_set_current(nullptr, hal::kInvalidAspace);
        if (left && (g_tasks[old_idx].ending || g_tasks[old_idx].stopped)) {
            task_left_cpu(g_tasks[old_idx]);
            if (pick_ready(cpu, kNoTask, false, false) != kNoTask) continue; // its end or stop may have made another task ready
        }
        if (old_idx < g_task_count && g_tasks[old_idx].runnable()) kick_idle_cpu_for(old_idx);
        shutdown_if_finished();
        // Whoever made other tasks ready may have left them to CPUs that sleep now.
        for (uint32_t i : tasks_in(TaskState::kRunnable)) if (waits_beside_idle(g_tasks[i])) kick_idle_cpu_for(i);
        if (g_place_due) place_ready_tasks(); // before this CPU counts as idle: nothing of it can run here
        __atomic_store_n(&g_per_cpu[cpu].need_resched, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_per_cpu[cpu].idle, 1u, __ATOMIC_RELEASE);
        if (g_online_cpus.test(cpu)) g_idle_cpus.set(cpu);
        trace(TraceEvent::IdleEnter, UINT32_MAX);
        kern_lock_release();
        wait_for_work(cpu);
        kern_lock_acquire();
        trace(TraceEvent::IdleLeave, UINT32_MAX);
        g_idle_cpus.clear(cpu);
        if (PerCpu& pc = g_per_cpu[cpu]; pc.idle_since != 0) {
            const uint64_t slept = pc.idle_until - pc.idle_since;
            pc.idle_time += slept;
            brief = slept < g_brief_idle ? slept : 0;
            note_idle_since(pc, 0);
        }
        woke = true;
        __atomic_store_n(&g_per_cpu[cpu].idle, 0u, __ATOMIC_RELEASE);
        kcons_kick_locked();
        clock_work();
    }
}

int32_t hw_reg_status(int32_t rc) {
    switch (rc) {
    case hal::kHwRegOk:     return abi::kErrOk;
    case hal::kHwRegBusy:   return abi::kErrBusy;
    case hal::kHwRegDenied: return abi::kErrPerm;
    case hal::kHwRegFault:  return abi::kErrIo;
    default:                return abi::kErrNotImpl;
    }
}

// Runs a HAL register operation locally or by IPI into the CPU's mailbox.
int32_t cpu_reg_on(hal::CpuId cpu, uint32_t reg, uint64_t* val, bool write, hal::PmuOp pmu, bool kernel) {
    const bool monitor = pmu != hal::PmuOp::kNone;
    if (kernel && (monitor || !g_hal->cpu_reg_kernel)) return abi::kErrNotImpl;
    if (!kernel && (monitor ? !g_hal->pmu : (write ? !g_hal->cpu_reg_write : !g_hal->cpu_reg_read))) return abi::kErrNotImpl;
    if (!g_online_cpus.test(cpu)) {
        return abi::kErrNoEnt;
    }
    const hal::CpuId me = current_cpu();
    if (cpu == me && monitor) return hw_reg_status(pmu_local(g_per_cpu[cpu], pmu));
    if (cpu == me && kernel) return hw_reg_status(g_hal->cpu_reg_kernel(reg, val, write));
    if (cpu == me) return hw_reg_status(write ? g_hal->cpu_reg_write(reg, *val) : g_hal->cpu_reg_read(reg, val));
    if (!g_hal->ipi_send) return abi::kErrNotImpl;
    auto poll = [me]() {
        service_pending_tlb_shootdown(me);
        service_cpu_reg_request(me);
        service_mailbox(me);
    };
    g_cpu_reg_lock.lock_polling(poll);
    PerCpu& pc = g_per_cpu[cpu];
    if (__atomic_load_n(&pc.reg_ack_seq, __ATOMIC_ACQUIRE) != pc.reg_req_seq) {
        g_cpu_reg_lock.unlock();
        return abi::kErrBusy; // the last request timed out and still owns the mailbox
    }
    pc.pmu_op = pmu;
    pc.reg_num = reg, pc.reg_write = write, pc.reg_kernel = kernel, pc.reg_val = *val;
    const uint32_t seq = pc.reg_req_seq + 1u;
    __atomic_store_n(&pc.reg_req_seq, seq, __ATOMIC_RELEASE);
    g_hal->ipi_send(cpu);
    bool done = false;
    for (uint32_t spin = 0; spin < 50000000u && !done; ++spin) {
        done = __atomic_load_n(&pc.reg_ack_seq, __ATOMIC_ACQUIRE) == seq;
        if (!done) {
            poll();
            kern::cpu_relax();
        }
    }
    const int32_t rc = done ? hw_reg_status(pc.reg_rc) : abi::kErrTimedOut;
    if (done) *val = pc.reg_val;
    g_cpu_reg_lock.unlock();
    return rc;
}

int32_t handle_affinity(Task* t, Task& target, const abi::Sqe& sqe, bool* should_resched) {
    kern::CpuSet& set = affinity(target);
    const size_t words = (g_cpu_limit + 31u) / 32u;
    const bool buffer = sqe.addr != 0;
    const bool write = buffer ? sqe.op_flags == abi::kAffinitySet : sqe.op_flags != 0;
    if (!write) {
        if (!buffer) { // the result must stay positive
            if (set.next(31) != kern::CpuSet::kNone) return abi::kErrTooBig;
            return static_cast<int32_t>(set.bits32(0));
        }
        if (sqe.op_flags != abi::kAffinityGet) return abi::kErrInval;
        for (size_t i = 0; i < words && (i + 1u) * 4u <= sqe.len; ++i) {
            const uint32_t w = set.bits32(i);
            if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + i * 4u), &w, sizeof(w))) return abi::kErrPerm;
        }
        return static_cast<int32_t>(words * 4u);
    }
    if (&target != t && t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
    if (buffer && sqe.len > g_boot->page_size) return abi::kErrInval; // read under the kernel lock
    const size_t n = buffer ? sqe.len / 4u : 1u;
    auto word = [&](size_t i, uint32_t& w) {
        w = sqe.op_flags;
        return !buffer || copy_from_user(&w, static_cast<hal::VirtAddr>(sqe.addr + i * 4u), sizeof(w));
    };
    // Build the new set first: a CPU that is not online refuses the whole request.
    kern::CpuSet& next = g_scratch_cpus;
    next.reset();
    bool any = false;
    for (size_t i = 0; i < n; ++i) {
        uint32_t w = 0;
        if (!word(i, w)) return abi::kErrPerm;
        if (w != 0 && i >= words) return abi::kErrInval;
        if ((w & ~(i < words ? g_online_cpus.bits32(i) : 0u)) != 0) return abi::kErrInval;
        for (; w != 0; w &= w - 1u) next.set(static_cast<uint32_t>(i * 32u) + static_cast<uint32_t>(__builtin_ctz(w)));
        any |= next.bits32(i) != 0;
    }
    if (!any) return abi::kErrInval;
    if (&allowed_cpus(target) != &set && !next.test(process_of(&target).last_cpu)) return abi::kErrBusy; // its other threads are there
    set.assign(next);
    update_rt_reservation(target);
    if (target.rq_cpu1 != 0 && !set.test(target.rq_cpu1 - 1u)) target.requeue_ready();
    const int32_t on = target.running_on_cpu;
    if (on >= 0 && !set.test(static_cast<uint32_t>(on))) {
        if (static_cast<uint32_t>(on) == current_cpu()) *should_resched = true;
        else if (g_hal->ipi_send) kick_cpu(static_cast<uint32_t>(on));
    }
    return abi::kErrOk;
}

// Unmaps and frees the pages of all VMAs; the (empty) list keeps its storage.
void free_task_vmas(Task& t, hal::AspaceId aspace) {
    swap_drop_all(t);
    if (t.vm.program != 0) program_release(t.vm.program - 1u);
    t.vm.program = 0;
    kern::SpinLockGuard mm_guard(t.mm_lock);
    if (!g_hal || !g_hal->aspace_query_page || aspace == hal::kInvalidAspace) {
        t.vm.vmas.clear();
        return;
    }
    UnmappedPages gone{aspace, true, t.threads == 0};
    for (const Vma& v : t.vm.vmas) {
        if (!v.has_mapped()) continue;
        const hal::VirtAddr lo = v.mapped_lo > v.start ? v.mapped_lo : v.start;
        const hal::VirtAddr hi = v.mapped_hi < v.end ? v.mapped_hi : v.end;
        gone.take(lo, hi);
    }
    gone.flush();
    for (const Vma& v : t.vm.vmas) file_pages_released(v);
    t.vm.vmas.clear();
}

void reap_task(Task& child) {
    const uint32_t slot = child.slot;
    end_hold(child);
    release_task_resources(child);
    child.event_sets_owned = 0;
    child.debug = 0;
    child.debug_event.kind = 0;
    child.cpu_probe_restore = false;
    child.blocked_futex_va = 0;
    child.chain_fd_plus1 = 0;
    child.chain_err = 0;
    child.chain_failed = false;
    child.batch_count = 0;
    child.batch_done = 0;
    child.batch_ready = false;
    unpin_ring(child);
    drop_call_pin_cache(child);
    child.call_pin_cache_gen = 0;
    child.fast_vm_fd = UINT32_MAX;
    child.fast_vm_id = 0;
    child.fast_vm_gen = 0;
    child.fast_vm_ptr = nullptr;
    child.opening_fifo = 0;
    child.fifo_ino = 0;
    child.pending_open_inode = 0;
    child.open_path.release();
    for (size_t s = 0; s < g_services.size(); ++s) {
        if (g_services[s].last_client_slot == slot) g_services[s].last_client_slot = kNoTask;
    }
    const uint32_t tag = slot + 1u;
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
    shm_revoke_slot(slot);
    release_task_strings(child);
    detach_all_poll_waits(child.pollers);
    child.set_state(TaskState::kUnused);
}

// Bytes the startup frame needs for argv and envp, the figure checked against
// arg_max_bytes(): strings plus argc, both pointer arrays and their NULLs.
size_t startup_frame_bytes(const StrBlock& argv, const StrBlock& envp) {
    return argv.bytes() + envp.bytes() + (argv.count() + envp.count() + 3u) * sizeof(hal::Word);
}

// Stores a StrBlock into `dst` as packed NUL-terminated strings (empty if no tokens).
bool pack_args(kern::ByteBuf& dst, const StrBlock& blk) {
    if (blk.len == 0) {
        dst.clear();
        return true;
    }
    if (blk.packed) return dst.assign(blk.s, blk.len);
    size_t out_len = 0;
    size_t i = 0;
    while (i < blk.len) {
        while (i < blk.len && StrBlock::space(blk.s[i])) ++i;
        if (i >= blk.len) break;
        while (i < blk.len && !StrBlock::space(blk.s[i])) { ++out_len; ++i; }
        ++out_len;
    }
    if (out_len == 0) {
        dst.clear();
        return true;
    }
    if (!dst.reserve(out_len)) return false;
    char* d = dst.data();
    size_t pos = 0;
    i = 0;
    while (i < blk.len) {
        while (i < blk.len && StrBlock::space(blk.s[i])) ++i;
        if (i >= blk.len) break;
        while (i < blk.len && !StrBlock::space(blk.s[i])) d[pos++] = blk.s[i++];
        d[pos++] = '\0';
    }
    dst.set_size(pos);
    return true;
}

// Copies the user-supplied argument block of a kSpawn/kExec (aux[0]=addr, aux[1]=len)
// into `out`, bounded only by the ARG_MAX budget together with `env`.
int32_t copy_spawn_args(const abi::Sqe& sqe, bool packed, const kern::ByteBuf* env, kern::ByteBuf& out) {
    out.clear();
    if (sqe.aux[0] == 0 || sqe.aux[1] == 0) return packed ? abi::kErrInval : abi::kErrOk;
    const size_t budget = arg_max_bytes();
    if (sqe.aux[1] > budget) return abi::kErrTooBig;
    const size_t n = static_cast<size_t>(sqe.aux[1]);
    if (!out.reserve(n)) return abi::kErrNoMem;
    if (!copy_from_user(out.data(), static_cast<hal::VirtAddr>(sqe.aux[0]), n)) return abi::kErrPerm;
    // A text command line ends at its first NUL, as it did with the old fixed buffer.
    size_t len = n;
    if (!packed) {
        for (size_t i = 0; i < n; ++i) {
            if (out.data()[i] == '\0') { len = i; break; }
        }
    } else if (out.data()[n - 1] != '\0') {
        return abi::kErrInval;
    }
    out.set_size(len);
    const StrBlock argv{out.data(), len, packed};
    const StrBlock envp{env ? env->data() : "", env ? env->size() : 0u, true};
    return startup_frame_bytes(argv, envp) > budget ? abi::kErrTooBig : abi::kErrOk;
}

// Lays out the SysV startup stack (argc, argv[], NULL, envp[], NULL, strings) at
// the top of the stack reservation of `aspace`. An empty argv gets argv0 alone.
// Only the pages holding the frame (plus a little headroom for the HAL's entry
// frame) are mapped now; they are pushed to `pages`, so the caller's error path
// frees them. *lazy_end receives the low end of that mapping: the caller makes
// [user_stack_low(), *lazy_end) the demand-paged stack VMA.
uint64_t aslr_rand64() {
    if (!g_aslr_enabled) return 0;
    uint64_t v = 0;
    random_bytes(reinterpret_cast<uint8_t*>(&v), sizeof(v));
    return v;
}

hal::VirtAddr aslr_pie_bias(const hal::BootInfo& boot, uint32_t fallback_id) {
    const size_t page = boot.page_size ? boot.page_size : 4096u;
    if (!g_aslr_enabled || boot.user_vsize < 8u * 1024u * 1024u) {
        return boot.user_vbase + 0x40000 + ((fallback_id & 7u) * 0x10000);
    }
    const hal::VirtAddr floor = boot.user_vbase + 0x200000u;
    uint64_t span = 0;
    if (sizeof(hal::VirtAddr) >= 8u && boot.user_vsize >= (1ULL << 30)) {
        span = boot.user_vsize / 8u;
        if (span > (16ULL << 30)) span = 16ULL << 30;
    } else {
        span = boot.user_vsize / 16u;
        if (span > (16ULL << 20)) span = 16ULL << 20;
    }
    const uint64_t slots = span / page;
    if (slots <= 1u) return floor;
    const uint64_t off = (aslr_rand64() % slots) * page;
    return floor + static_cast<hal::VirtAddr>(off);
}

hal::VirtAddr aslr_interp_bias(const hal::BootInfo& boot, hal::VirtAddr min_va) {
    const size_t page = boot.page_size ? boot.page_size : 4096u;
    if (!g_aslr_enabled || boot.user_vsize < 16u * 1024u * 1024u) return min_va;
    const hal::VirtAddr limit = user_mmap_limit();
    if (limit <= min_va + 0x400000u) return min_va;
    uint64_t span = (limit - min_va - 0x400000u) / 4u;
    const uint64_t cap = (sizeof(hal::VirtAddr) >= 8u && boot.user_vsize >= (1ULL << 30))
        ? (4ULL << 30) : (2ULL << 20);
    if (span > cap) span = cap;
    const uint64_t slots = span / page;
    if (slots <= 1u) return min_va;
    return min_va + static_cast<hal::VirtAddr>((aslr_rand64() % slots) * page);
}

hal::VirtAddr aslr_mmap_base(hal::VirtAddr base) {
    if (!g_aslr_enabled || !g_boot || g_boot->user_vsize < 16u * 1024u * 1024u) return base;
    const size_t page = g_boot->page_size ? g_boot->page_size : 4096u;
    const hal::VirtAddr limit = user_mmap_limit();
    if (limit <= base + 0x800000u) return base;
    // Leave at least half of remaining user VA space for large contiguous mappings.
    uint64_t span = (limit - base) / 4u;
    const uint64_t cap = (sizeof(hal::VirtAddr) >= 8u && g_boot->user_vsize >= (1ULL << 30))
        ? (32ULL << 30) : (8ULL << 20);
    if (span > cap) span = cap;
    const uint64_t slots = span / page;
    if (slots <= 1u) return base;
    return base + static_cast<hal::VirtAddr>((aslr_rand64() % slots) * page);
}

size_t aslr_stack_jitter(size_t reserve, size_t frame) {
    if (!g_aslr_enabled || reserve <= frame * 2u + 4096u) return 0;
    size_t max_jitter = reserve / 8u;
    const size_t cap = (sizeof(hal::VirtAddr) >= 8u) ? (16u * 1024u * 1024u) : (64u * 1024u);
    if (max_jitter > cap) max_jitter = cap;
    if (frame + max_jitter > reserve / 2u) max_jitter = reserve / 2u - frame;
    max_jitter &= ~static_cast<size_t>(15u);
    if (max_jitter < 16u) return 0;
    const uint64_t slots = max_jitter / 16u;
    return static_cast<size_t>((aslr_rand64() % slots) * 16u);
}

int32_t build_user_stack(hal::AspaceId aspace, kern::PageArray& pages, const StrBlock& args,
                         const char* argv0, const StrBlock& envp,
                         hal::VirtAddr* sp_out, hal::VirtAddr* lazy_end,
                         const abi::DynStartInfo* dyn_info,
                         hal::VirtAddr* dyn_info_va_out) {
    size_t a0len = 0;
    while (argv0[a0len] != '\0') ++a0len;
    const StrBlock argv = args.len > 0 ? args : StrBlock{argv0, a0len + 1u, true};
    const size_t page = g_boot->page_size;
    const size_t reserve = user_stack_reserve();
    const size_t dyn_bytes = dyn_info ? ((sizeof(abi::DynStartInfo) + 15u) & ~static_cast<size_t>(15u)) : 0u;
    const size_t frame = startup_frame_bytes(argv, envp) + dyn_bytes;
    if (frame > reserve / 2u) return abi::kErrTooBig;
    const size_t argc = argv.count();
    const size_t words = argc + envp.count() + 3u;
    hal::PhysAddr flat = 0; // the whole stack
    if (g_hal->flat_memory) {
        if (!pages.reserve(g_pmm, pages.size() + reserve / page) ||
            (flat = g_pmm.alloc_contiguous(reserve / page, kern::PageUse::kUser)) == 0) return abi::kErrNoMem;
    }
    const hal::VirtAddr top = flat ? static_cast<hal::VirtAddr>(flat + reserve)
                                   : g_boot->user_vbase + g_boot->user_vsize - (g_vdso_va != 0 ? page : 0u);
#ifdef __hppa__
    // PA-RISC stacks grow upward: place startup frame at the bottom of the stack reservation
    // and set initial sp 64-byte aligned right above it, with [sp-8]=argc, [sp-4]=argv.
    const hal::VirtAddr low = user_stack_low();
    const hal::VirtAddr arr_va = low;
    const hal::VirtAddr dyn_va = (arr_va + words * sizeof(hal::Word) + 15u) & ~static_cast<hal::VirtAddr>(15u);
    const hal::VirtAddr str_va = dyn_va + dyn_bytes;
    const hal::VirtAddr env_va = str_va + argv.bytes();
    const hal::VirtAddr sp = (env_va + envp.bytes() + 16u + 63u) & ~static_cast<hal::VirtAddr>(63u);
    const hal::VirtAddr mapped_end = (sp + 4u * page + page - 1u) & ~static_cast<hal::VirtAddr>(page - 1u);
    const size_t npages = static_cast<size_t>(mapped_end - low) / page;
#else
    const size_t jitter = flat ? 0 : aslr_stack_jitter(reserve, frame);
    const hal::VirtAddr frame_top = top - static_cast<hal::VirtAddr>(jitter);
    const hal::VirtAddr str_va =
        (frame_top - argv.bytes() - envp.bytes()) & ~static_cast<hal::VirtAddr>(sizeof(hal::Word) - 1u);
    const hal::VirtAddr env_va = str_va + argv.bytes();
    const hal::VirtAddr dyn_va = dyn_info
        ? ((str_va - dyn_bytes) & ~static_cast<hal::VirtAddr>(15u))
        : str_va;
    const hal::VirtAddr sp = (dyn_va - words * sizeof(hal::Word)) & ~static_cast<hal::VirtAddr>(15);
#ifdef __sparc__
    // SPARCv9 register-window spills at TL=1 write to the stack and cannot demand-fault.
    const size_t headroom = 4u * page;
#else
    const size_t headroom = 512; // HAL entry frame below sp (e.g. the i386 cdecl argument)
#endif
    const hal::VirtAddr low = flat ? static_cast<hal::VirtAddr>(flat) : (sp - headroom) & ~static_cast<hal::VirtAddr>(page - 1u);
    const hal::VirtAddr high = (frame_top + page - 1u) & ~static_cast<hal::VirtAddr>(page - 1u);
    const size_t npages = static_cast<size_t>(high - low) / page;
#endif
    if (!pages.reserve(g_pmm, pages.size() + npages)) return abi::kErrNoMem;
    const size_t first = pages.size();
    for (size_t i = 0; i < npages; ++i) {
        const hal::PhysAddr pa = flat ? flat + i * page : g_pmm.alloc_page(kern::PageUse::kUser);
        if (pa == 0) return abi::kErrNoMem;
        g_hal->phys_zero(pa, page);
        const hal::VirtAddr va = low + static_cast<hal::VirtAddr>(i * page);
        if (!g_hal->aspace_map_page(aspace, va, pa, hal::kMapRead | hal::kMapWrite)) {
            for (size_t k = i; k < (flat ? npages : i + 1u); ++k) g_pmm.free_page(pa + (k - i) * page);
            return abi::kErrNoMem;
        }
        pages.push(g_pmm, pa, va, static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite));
    }
    // The frame lives in pages this function mapped; write it through their physical addresses.
    auto put = [&](hal::VirtAddr va, const void* src, size_t n) {
        const auto* b = static_cast<const uint8_t*>(src);
        while (n > 0) {
            const size_t off = static_cast<size_t>(va - low);
            const size_t pg_off = off % page;
            size_t chunk = page - pg_off;
            if (chunk > n) chunk = n;
            g_hal->phys_write(pages[first + off / page].pa + pg_off, b, chunk);
            va += chunk;
            b += chunk;
            n -= chunk;
        }
    };
    // Strings and pointer arrays go through small bounce buffers to keep kernel stack use flat.
    char cbuf[128];
    auto put_strings = [&](const StrBlock& blk, hal::VirtAddr va) {
        const size_t total = blk.bytes();
        for (size_t done = 0; done < total;) {
            size_t n = total - done < sizeof(cbuf) ? total - done : sizeof(cbuf);
            for (size_t i = 0; i < n; ++i) cbuf[i] = blk.at(done + i);
            put(va + done, cbuf, n);
            done += n;
        }
    };
    put_strings(argv, str_va);
    put_strings(envp, env_va);
    hal::Word wbuf[32];
    size_t wn = 0;
#ifdef __hppa__
    hal::VirtAddr wva = arr_va;
#else
    hal::VirtAddr wva = sp;
#endif
    auto push_word = [&](hal::Word w) {
        wbuf[wn++] = w;
        if (wn == sizeof(wbuf) / sizeof(wbuf[0])) {
            put(wva, wbuf, sizeof(wbuf));
            wva += sizeof(wbuf);
            wn = 0;
        }
    };
    push_word(static_cast<hal::Word>(argc));
    for (size_t i = 0; i < argv.len; ++i) {
        if (argv.starts_at(i)) push_word(static_cast<hal::Word>(str_va + i));
    }
    push_word(0);
    for (size_t i = 0; i < envp.len; ++i) {
        if (envp.starts_at(i)) push_word(static_cast<hal::Word>(env_va + i));
    }
    push_word(0);
    if (wn > 0) put(wva, wbuf, wn * sizeof(hal::Word));
#ifdef __hppa__
    {
        const hal::Word hp_args[2] = {static_cast<hal::Word>(argc),
                                      static_cast<hal::Word>(arr_va + sizeof(hal::Word))};
        put(sp - 2u * sizeof(hal::Word), hp_args, sizeof(hp_args));
    }
#endif
    if (dyn_info != nullptr) {
        abi::DynStartInfo copy = *dyn_info;
        copy.user_sp = static_cast<uint64_t>(sp);
        put(dyn_va, &copy, sizeof(copy));
        if (dyn_info_va_out) *dyn_info_va_out = dyn_va;
    } else if (dyn_info_va_out) {
        *dyn_info_va_out = 0;
    }
    *sp_out = sp;
#ifdef __hppa__
    *lazy_end = mapped_end;
#else
    *lazy_end = low;
#endif
    return abi::kErrOk;
}

bool load_elf_with_interp(const hal::BootInfo& boot, hal::AspaceId aspace,
                          const kern::ElfFile& file, hal::VirtAddr pie_bias, kern::ElfLoadResult* out,
                          abi::DynStartInfo* dyn_out, bool* has_dyn_out) {
    *has_dyn_out = false;
    const hal::VirtAddr load_limit = user_mmap_limit();
    const size_t max_elf_vsize = (load_limit > boot.user_vbase) ? static_cast<size_t>(load_limit - boot.user_vbase) : 0u;
    kern::ElfLoadResult elf = kern::load_elf(*g_hal, g_pmm, aspace, file, pie_bias,
                                             boot.user_vbase, max_elf_vsize);
    out->no_mem = elf.no_mem;
    if (!elf.ok) return false;
    if (!elf.has_interp) {
        icache_sync_other_cpus();
        *out = elf;
        return true;
    }
    // Resolve interpreter from embedded boot modules by basename (e.g. "/boot/ld.so" -> "ld.so").
    const char* base_name = elf.interp;
    for (const char* p = elf.interp; *p != '\0'; ++p) {
        if (*p == '/') base_name = p + 1;
    }
    const hal::BootModule* interp_mod = find_module(boot, base_name);
    if (!interp_mod) {
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }
    hal::VirtAddr interp_bias = (elf.max_vaddr + 0xFFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    const hal::VirtAddr min_interp = boot.user_vbase + 0x200000u;
    if (interp_bias < min_interp) interp_bias = min_interp;
    interp_bias = aslr_interp_bias(boot, interp_bias);
    kern::ElfLoadResult interp = kern::load_elf(*g_hal, g_pmm, aspace, kern::ElfFile(interp_mod->data, interp_mod->size),
                                                interp_bias, boot.user_vbase, max_elf_vsize);
    icache_sync_other_cpus();
    if (!interp.ok || interp.has_interp) {
        interp.pages.free_all_and_clear(g_pmm);
        elf.pages.free_all_and_clear(g_pmm);
        out->no_mem = interp.no_mem;
        return false;
    }
    if (!elf.pages.reserve(g_pmm, elf.pages.size() + interp.pages.size())) {
        out->no_mem = true;
        interp.pages.free_all_and_clear(g_pmm);
        elf.pages.free_all_and_clear(g_pmm);
        return false;
    }
    for (size_t i = 0; i < interp.pages.size(); ++i) {
        elf.pages.push(g_pmm, interp.pages[i].pa, interp.pages[i].va, interp.pages[i].flags);
    }
    interp.pages.clear(g_pmm);
    if (interp.max_vaddr > elf.max_vaddr) elf.max_vaddr = interp.max_vaddr;
    abi::DynStartInfo di{};
    di.magic = abi::kDynStartMagic;
    di.pagesz = boot.page_size;
    di.phdr = static_cast<uint64_t>(elf.phdr_va);
    di.phent = elf.phent;
    di.phnum = elf.phnum;
    di.entry = static_cast<uint64_t>(elf.entry);
    di.main_bias = static_cast<uint64_t>(elf.load_bias);
    di.interp_base = static_cast<uint64_t>(interp.load_bias);
    di.interp_dyn = static_cast<uint64_t>(interp.dynamic_va);
    elf.entry = interp.entry;
    *dyn_out = di;
    *has_dyn_out = true;
    *out = elf;
    return true;
}

// Demand-zero anonymous VMA over [start, end).
Vma lazy_anon_vma(hal::VirtAddr start, hal::VirtAddr end) {
    return Vma{VmaKind::kAnon, static_cast<uint8_t>(hal::kMapRead | hal::kMapWrite | kPageFlagLazy),
               0, kern::Vma::kNoFd, 0, 0xFFFFFFFFu, start, end};
}

// How many areas a freshly loaded image has at most: BSS, stack, and the segments whose pages come later
static size_t vma_count(const kern::ElfFile& file, const kern::ElfLoadResult& elf) {
    return 2u + (file.program() != 0 && elf.phnum <= kern::kMaxProgramSegments ? elf.phnum : 0u);
}

// Resets t's VM map to a freshly loaded image: lazy BSS, lazy stack, and the mmap base above the image.
bool init_task_vm(Task& t, const kern::ElfFile& file, const kern::ElfLoadResult& elf, hal::VirtAddr stack_lazy_end) {
    kern::SpinLockGuard mm_guard(t.mm_lock);
    const uint32_t page_sz = g_boot->page_size;
    t.vm.clear();
    t.vm.mmap_base = default_mmap_base();
    const hal::VirtAddr min_mmap = (elf.max_vaddr + 0x1FFFFFu) & ~static_cast<hal::VirtAddr>(0xFFFFFu);
    if (min_mmap > t.vm.mmap_base) t.vm.mmap_base = min_mmap;
    t.vm.mmap_base = aslr_mmap_base(t.vm.mmap_base);
    if (g_hal->flat_memory) return true;
    if (!t.vm.vmas.reserve(vma_count(file, elf))) return false;
    if (elf.bss_end > elf.bss_start && !t.vm.insert(lazy_anon_vma(elf.bss_start, elf.bss_end), page_sz)) return false;
    Vma v;
    for (uint32_t i = 0; file.program() != 0 && i < elf.phnum && i < kern::kMaxProgramSegments; ++i) {
        if (!kern::elf_program_area(file, i, elf.load_bias, &v)) continue;
        if (!t.vm.insert(v, page_sz)) return false;
        if (t.vm.program == 0) program_retain(file.program() - 1u);
        t.vm.program = file.program();
    }
#ifdef __hppa__
    const hal::VirtAddr top = g_boot->user_vbase + g_boot->user_vsize - (g_vdso_va != 0 ? page_sz : 0u);
    return stack_lazy_end >= top || t.vm.insert(lazy_anon_vma(stack_lazy_end, top), page_sz);
#else
    const hal::VirtAddr low = user_stack_low();
    return stack_lazy_end <= low || t.vm.insert(lazy_anon_vma(low, stack_lazy_end), page_sz);
#endif
}

// copy_from_user() of the calling process without g_kern_lock. Its pages stay until they are copied: who unmaps one
// waits for this CPU, or takes the lock of the address space.
static bool copy_from_own(void* dst, hal::VirtAddr src, size_t len) {
    if constexpr (!kTlbBroadcast) return g_hal->copy_from_user(dst, src, len);
    kern::SpinLock& mm_lock = process_of(current_task()).mm_lock;
    for (size_t at = 0, n; at < len; at += n) {
        n = kern::Pmm::kPageSize - (src + at) % kern::Pmm::kPageSize;
        if (n > len - at) n = len - at;
        kern::SpinLockGuard guard(mm_lock);
        if (!g_hal->copy_from_user(static_cast<uint8_t*>(dst) + at, src + at, n)) return false;
    }
    return true;
}

struct DynamicElfStage {
    kern::PageArray pages;

    DynamicElfStage() { pages.init(); }

    // kErrPerm: the program's memory cannot be read
    int32_t alloc_and_copy(hal::VirtAddr user_va, size_t len) {
        if (len < 52) return abi::kErrInval;
        const size_t count = (len - 1u) / kern::Pmm::kPageSize + 1u;
        if (!g_pmm.can_spare(count) || !pages.reserve(g_pmm, count)) return abi::kErrNoMem;
        for (size_t at = 0; at < len; at += kern::Pmm::kPageSize) {
            // In flat memory the kernel reaches all pages, and has few of its own
            const hal::PhysAddr pa = g_pmm.alloc_page(g_hal->flat_memory ? kern::PageUse::kUser : kern::PageUse::kKernel);
            if (pa == 0) return abi::kErrNoMem;
            pages.push(g_pmm, pa, 0, 0);
            void* const to = reinterpret_cast<void*>(kern::PageHeap::direct_base + static_cast<uintptr_t>(pa));
            const size_t n = len - at < kern::Pmm::kPageSize ? len - at : kern::Pmm::kPageSize;
            if (copy_from_own(to, user_va + at, n)) continue;
            {
                KernLockGuard guard;
                Task* t = current_task();
                if (!t || !fault_user_range(t, user_va + at, len - at, false)) return abi::kErrPerm;
            }
            if (!copy_from_own(to, user_va + at, n)) return abi::kErrPerm;
        }
        return abi::kErrOk;
    }

    void release() { pages.free_all_and_clear(g_pmm); }

    ~DynamicElfStage() { release(); }
};

// A program loaded from memory has no module name: ps, pkill and status show the file name of argv[0].
void name_from_argv0(char (&name)[32], const StrBlock& args) {
    static constexpr char kDyn[] = "elf-exec";
    for (size_t i = 0; i < sizeof(kDyn); ++i) name[i] = kDyn[i];
    size_t i = 0;
    while (!args.packed && i < args.len && StrBlock::space(args.s[i])) ++i;
    size_t base = i;
    for (; i < args.len && args.at(i) != '\0'; ++i)
        if (args.s[i] == '/' && i + 1 < args.len && args.at(i + 1) != '\0') base = i + 1;
    if (i == base) return;
    size_t n = 0;
    while (base + n < i && n + 1 < sizeof(name)) name[n] = args.s[base + n], ++n;
    name[n] = '\0';
}

[[gnu::noinline]] static bool set_sig_uctx_va(uint32_t slot, hal::VirtAddr va);

int32_t spawn_elf_bytes(const hal::BootInfo& boot, uint32_t task_id, const char* name,
                        const kern::ElfFile& file, uint32_t caps,
                        bool is_server, hal::Word entry_arg, const Task* parent,
                        const StrBlock& args, bool reserve_stdio) {
    if (file.size() < 52 || !file.is_elf()) return abi::kErrInval;
    const bool release_lock = (__atomic_load_n(&g_smp_sched_ready, __ATOMIC_ACQUIRE) != 0u);
    const hal::VirtAddr pie_bias = aslr_pie_bias(boot, task_id);

    if (release_lock) kern_lock_release();
    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) {
        if (release_lock) kern_lock_acquire();
        return abi::kErrNoMem;
    }
    kern::ElfLoadResult elf{};
    abi::DynStartInfo dyn_info{};
    bool has_dyn = false;
    const bool loaded = load_elf_with_interp(boot, aspace, file, pie_bias, &elf, &dyn_info, &has_dyn);
    if (!loaded || !map_vdso_page(aspace)) {
        const bool damaged = !loaded && !elf.no_mem;
        elf.pages.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        if (release_lock) kern_lock_acquire();
        klog_fmt_unlocked_kern("[kern] spawn of %s failed: %s\n", name, damaged ? "ELF image not loadable" : "out of memory");
        return damaged ? abi::kErrInval : abi::kErrNoMem;
    }
    if (release_lock) kern_lock_acquire();
    // Build the startup stack under the kernel lock: it reads the parent's environment.
    hal::VirtAddr init_sp = 0, stack_lazy_end = 0, dyn_info_va = 0;
    const hal::Word raw_arg = (entry_arg != 0) ? entry_arg : static_cast<hal::Word>(task_id);
    if (has_dyn) dyn_info.task_id = static_cast<uint64_t>(raw_arg);
    const StrBlock envp{parent ? process_of(parent).env.data() : "", parent ? process_of(parent).env.size() : 0u, true};
    if (build_user_stack(aspace, elf.pages, args, name, envp, &init_sp, &stack_lazy_end,
                         has_dyn ? &dyn_info : nullptr, &dyn_info_va) != abi::kErrOk) {
        g_hal->aspace_destroy(aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return abi::kErrNoMem;
    }

    const size_t slot = free_task_slot();
    if (slot == kNoTask) {
        g_hal->aspace_destroy(aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return abi::kErrNoMem;
    }

    Task& t = g_tasks[slot];
    t.set_state(TaskState::kTransition); // Reserved until fully initialized
    t.aspace = aspace;
    set_task_id(t, task_id);
    t.reserve_stdio = reserve_stdio;
    t.caps = caps;
    t.uid = parent ? parent->uid : 0u;
    t.gid = parent ? parent->gid : 0u;
    t.exit_code = 0;
    t.event_sets_owned = 0;
    t.stopped = 0;
    t.blocked_svc_idx = -1;
    t.blocked_req_id = 0;
    t.blocked_wait_tid = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline = 0;
    t.pending_ipc_done = false;
    t.pending_ipc_status = 0;
    t.pending_ipc_svc = 0;
    t.owned.transfer_from(g_pmm, elf.pages);
    t.code_lo = elf.code_lo, t.code_hi = elf.code_hi;
    t.pinned_ring_va = 0;
    t.pinned_ring_ptr = nullptr;
    t.pinned_ring_pa = 0;
    t.ring_pin_busy = 0;
    release_task_strings(t);
    bool str_ok = pack_args(t.args, args);
    str_ok = str_ok && inherit_settings(t, parent);
    if (!str_ok) {
        release_task_strings(t);
        t.owned.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        t.aspace = hal::kInvalidAspace;
        t.set_state(TaskState::kUnused);
        return abi::kErrNoMem;
    }
    t.vm.clear();
    t.blocked_req_owner = 0;
    t.cpu_ticks = 0;
    t.user_ticks = 0;
    t.kern_ticks = 0;
    t.guest_ticks = 0;
    t.child_cpu_ticks = 0;
    t.syscalls = 0;
    t.switches = 0;
    t.parent_tid = parent ? parent->pid : 0;
    t.session = parent ? process_of(parent).session : 0;
    t.nice = parent ? parent->nice : 0;
    t.rt_prio = 0;
    t.rt_cpu1 = 0;
    t.time_slice = slice_for(t);
    inherit_affinity(t, parent);
    t.running_on_cpu = -1;
    t.iommu_dom = -1;
    t.mm_lock.reset();
    t.last_cpu = current_cpu();
    t.sleep_until = 0;
    t.alarm_at = 0;
    t.poll_until = 0;
    t.poll_interrupted = false;
    for (size_t s = 0; s < 32; ++s) t.sig_handlers[s] = 0;
    t.sig_stack_top = 0;
    t.pending_sig_mask = 0;
    t.in_signal = false;
    (void)set_sig_uctx_va(t.slot, 0);
    t.blocked_futex_va = 0;
    t.is_thread = false;
    t.blocked_pipe_idx = -1;
    t.blocked_space_svc1 = 0;
    t.blocked_pipe_dir = 0;
    t.pending_path_shm = 0;
    t.is_server = is_server;
    t.no_swap = is_server;
    t.working_at = 0;
    if (!init_task_vm(t, file, elf, stack_lazy_end)) {
        release_task_strings(t);
        if (t.vm.program != 0) program_release(t.vm.program - 1u);
        t.vm.program = 0;
        t.vm.release();
        t.owned.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(aspace);
        t.aspace = hal::kInvalidAspace;
        t.set_state(TaskState::kUnused);
        return abi::kErrNoMem;
    }
    if (!is_server) g_seen_client_task = true;

    size_t nlen = 0;
    while (nlen < sizeof(t.name) - 1 && name[nlen] != '\0') {
        t.name[nlen] = name[nlen];
        ++nlen;
    }
    t.name[nlen] = '\0';
    t.fds.release();
    share_ns(t, parent);

    g_hal->aspace_switch(aspace);
    const hal::Word arg = has_dyn ? static_cast<hal::Word>(dyn_info_va) : raw_arg;
    g_hal->task_init_context(&t.ctx, elf.entry, init_sp, arg);
    if (task_id >= g_next_task_id) g_next_task_id = task_id + 1;

    klog_fmt_unlocked_kern("[kern] spawned task #%u (%s) aspace=%u entry=0x%llx\n",
                           static_cast<unsigned>(task_id), name, static_cast<unsigned>(aspace),
                           static_cast<unsigned long long>(elf.entry));
    t.set_state(TaskState::kRunnable);
    return abi::kErrOk;
}

// Lets go of the program of a kSpawn or kExec, unless the call waits for a page of it and is made again.
struct ProgramStart {
    Task* t;
    ~ProgramStart() { if (t->copy_miss != CopyMiss::kFilePage) program_end_start(t); }
};

int32_t handle_spawn(Task* caller, const abi::Sqe& sqe) {
    if ((caller->caps & kCapSpawn) == 0) {
        return abi::kErrPerm;
    }
    const bool from_elf_buf = (sqe.op_flags & abi::kSpawnElfBuf) != 0;
    ControllingTty tty = process_of(caller).ctty;
    if (sqe.op_flags & abi::kSpawnTty) {
        if (sqe.op_flags & abi::kSpawnDetach) return abi::kErrInval;
        const int32_t rc = controlling_tty(process_of(caller), sqe.offset, tty);
        if (rc < 0) return rc;
    } else if (sqe.op_flags & abi::kSpawnDetach) {
        tty = {};
    }
    const bool from_elf_file = (sqe.op_flags & abi::kSpawnElfFile) != 0;
    if (from_elf_buf && from_elf_file) return abi::kErrInval;
    DynamicElfStage elf_stage;
    char name[32];
    if (from_elf_file) {
        name[0] = '\0';
    } else if (from_elf_buf) {
        kern_lock_release();
        const int32_t stage_rc = elf_stage.alloc_and_copy(static_cast<hal::VirtAddr>(sqe.addr), sqe.len);
        kern_lock_acquire();
        if (caller->ending) return abi::kErrReset;
        if (stage_rc != abi::kErrOk) return stage_rc;
    } else {
        if (sqe.len == 0 || sqe.len >= 32) {
            return abi::kErrInval;
        }
        if (!copy_from_user(name, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) {
            return abi::kErrPerm;
        }
        name[sqe.len] = '\0';
    }
    kern::ByteBuf args_buf{};
    ByteBufGuard args_guard{args_buf};
    const bool packed_args = (sqe.op_flags & abi::kSpawnArgv) != 0;
    const int32_t copy_rc = copy_spawn_args(sqe, packed_args, &process_of(caller).env, args_buf);
    if (copy_rc != abi::kErrOk) return copy_rc;
    const StrBlock args_blk{args_buf.data(), args_buf.size(), packed_args};
    if (from_elf_buf || from_elf_file) name_from_argv0(name, args_blk);
    const bool spawn_srv = (sqe.op_flags & abi::kSpawnServer) != 0;
    if (spawn_srv && (caller->caps & (kCapSuper | kCapServer)) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t child_caps = (sqe.handle != 0)
        ? (caller->caps & sqe.handle)
        : (spawn_srv ? kCapServer
                     : (((sqe.op_flags & abi::kSpawnNoCaps) != 0) ? 0u : (caller->caps & ~kCapSuper)));
    // Nothing that reading the file may depend on waits for a page of it.
    const bool pages_later = !spawn_srv && (child_caps & kCapServer) == 0 && (sqe.op_flags & abi::kSpawnNoSwap) == 0;
    kern::ElfFile file(elf_stage.pages, sqe.len);
    ProgramStart start{caller};
    if (from_elf_file) {
        const int32_t read_rc = program_begin(caller, sqe, pages_later, &file);
        if (read_rc != abi::kErrOk) return read_rc;
    }
    const uint32_t new_id = new_task_id();
    const hal::Word entry_arg = static_cast<hal::Word>(new_id | ((sqe.op_flags & 0xFFu) << 24));

    const int32_t rc = from_elf_buf || from_elf_file
        ? spawn_elf_bytes(*g_boot, new_id, name, file, child_caps, spawn_srv, entry_arg, caller, args_blk, true)
        : spawn_elf_task(*g_boot, new_id, name, child_caps, spawn_srv, entry_arg, caller, &args_blk);
    elf_stage.release();
    // Restore caller's address space after spawn_elf_task switched aspaces!
    g_hal->aspace_switch(caller->aspace);
    if (rc != abi::kErrOk) return rc;

    Task* child = find_task_by_id(new_id);
    if (child && !child->ending) { // it may have been killed while the kernel lock was released for the log
        child->ctty = tty;
        if ((sqe.op_flags & abi::kSpawnNoSwap) != 0 && (caller->caps & kCapSuper) != 0) child->no_swap = true;
        // Optional stdio inheritance: bit 32 enables fd 0 (bits 16-31) and fd 1 (bits 0-15),
        // bit 33 enables fd 2 (bits 48-63). Pipe/socket ends take a reference per inherited fd.
        auto inherit_fd = [&](size_t child_fd, uint32_t parent_fd) {
            if (!process_of(caller).fds.open(parent_fd) || !retain_open(process_of(caller).fds[parent_fd])) return;
            FdEntry copy = process_of(caller).fds[parent_fd];
            set_close_on_exec(copy, 0);
            (void)child->fds.put(child_fd, copy); // one of the first three needs no memory
            retain_pipe_fd(process_of(caller).fds[parent_fd]);
        };
        if ((sqe.aux[2] & abi::kSpawnStdio) != 0) {
            inherit_fd(0, static_cast<uint32_t>((sqe.aux[2] >> 16) & 0xFFFFu));
            inherit_fd(1, static_cast<uint32_t>(sqe.aux[2] & 0xFFFFu));
        }
        if ((sqe.aux[2] & abi::kSpawnStderr) != 0) {
            inherit_fd(2, static_cast<uint32_t>((sqe.aux[2] >> 48) & 0xFFFFu));
        }
        if ((sqe.op_flags & abi::kSpawnCore1) != 0 && g_online_cpu_count > 1u) {
            affinity(*child).reset();
            affinity(*child).set(g_sec_cpu_id);
            child->last_cpu = g_sec_cpu_id;
            child->requeue_ready();
        }
        if ((sqe.op_flags & abi::kSpawnStopped) != 0) child->set_stop(kStopJob, true);
        kick_idle_cpu_for(child->slot);
    }
    return static_cast<int32_t>(new_id);
}

// Requests that the server has not taken yet fail.
void end_service(size_t i) {
    ServiceEndpoint& svc = g_services[i];
    while (svc.head != svc.tail) {
        const abi::IpcMsg& m = svc.at(svc.head);
        if ((m.reserved & abi::kIpcFlagPassFd) != 0) cap_release(static_cast<uint32_t>(m.file_offset));
        wake_req_waiters(m.req_id, abi::kErrReset, kReqOwnerAny);
        ++svc.head;
    }
    service_drained(i);
    for (size_t k = g_lost_opens.size(); k-- > 0;)
        if (g_lost_opens[k].svc_idx == i) g_lost_opens.erase(k);
    svc.active = false;
    swap_on_service_close(static_cast<uint32_t>(i));
    program_on_service_close(static_cast<uint32_t>(i));
    svc.free_queue();
    svc.late_notes.release();
    if (svc.polls) forget_readiness(static_cast<uint32_t>(i));
    wake_space_waiters(static_cast<uint32_t>(i));
}

int32_t handle_kill(Task* caller, const abi::Sqe& sqe) {
    const uint32_t target_id = sqe.handle;
    const bool super = (caller->caps & kCapSuper) != 0;
    if (!super && (caller->caps & kCapSpawn) == 0) return abi::kErrPerm;
    Task* found = target_id ? find_task_by_id(target_id) : nullptr;
    if (target_id == 0 || (found && found->pid == caller->pid)) return abi::kErrInval;
    if (!found) return abi::kErrNoEnt;
    Task& p = process_of(found);
    if (!super && (p.parent_tid != caller->pid || p.uid != caller->uid || (p.caps & ~caller->caps) != 0)) {
        return abi::kErrPerm; // kCapSpawn covers own non-elevated children
    }
    if (!begin_exit(p, 137, abi::kSigKill)) return abi::kErrOk;
    finish_exit(p);
    log_process("killed task #", 0, p);
    return abi::kErrOk;
}

// Per-task user VA of the active signal ucontext_t (0 when none / arch without SA_SIGINFO).
static kern::Vec<hal::VirtAddr> g_sig_uctx_va;

static bool set_sig_uctx_va(uint32_t slot, hal::VirtAddr va) {
    if (va == 0 && slot >= g_sig_uctx_va.size()) return true;
    while (g_sig_uctx_va.size() <= slot) {
        if (!g_sig_uctx_va.push_back(0)) return false;
    }
    g_sig_uctx_va[slot] = va;
    return true;
}

static hal::VirtAddr get_sig_uctx_va(uint32_t slot) {
    return slot < g_sig_uctx_va.size() ? g_sig_uctx_va[slot] : 0;
}

struct SigFrame {
    abi::SigInfo     info;
    abi::SigUContext uctx;
};
static_assert(sizeof(SigFrame) % 16 == 0, "SigFrame must be 16-byte aligned");

// Stack pointer for a function that starts on the stack below top.
hal::VirtAddr call_sp(hal::VirtAddr top) {
#ifdef __hppa__
    return (top - g_boot->call_frame) & ~static_cast<hal::VirtAddr>(63);
#else
    return (top - g_boot->call_frame) & ~static_cast<hal::VirtAddr>(15);
#endif
}

// Some ports write the arguments of that function below it: the page may be missing yet, or shared since a fork.
bool ready_call_sp(Task& t, hal::VirtAddr sp) { return fault_user_range(&t, sp - 16u, 16u, true); }

// The port reads the descriptor of a function that a task starts with: its page may be swapped out.
void ready_function([[maybe_unused]] Task& t, [[maybe_unused]] hal::VirtAddr function) {
#if defined(__hppa__) && defined(__LP64__)
    (void)fault_user_range(&t, function & ~hal::VirtAddr{sizeof(hal::Word) - 1u}, 4u * sizeof(hal::Word), false);
#elif defined(__hppa__) || defined(__ia64__)
    (void)fault_user_range(&t, function & ~hal::VirtAddr{sizeof(hal::Word) - 1u}, 2u * sizeof(hal::Word), false);
#endif
}

// Below what a thread without a signal stack uses of its own stack (the largest red zone has 288 bytes).
hal::VirtAddr own_signal_stack(const Task& t) {
    hal::CtxReg r{};
    for (uint32_t i = 0; g_hal->ctx_reg(&t.ctx, i, r); ++i) {
        if (r.role != hal::RegRole::kSp) continue;
        hal::VirtAddr sp = static_cast<hal::VirtAddr>(r.value);
        if (sp & 1u) sp += 2047u; // SPARC V9 stack bias
        const hal::VirtAddr hi = g_boot->user_vbase + g_boot->user_vsize;
#ifdef __hppa__ // stacks grow upward, a frame begins with the 64 bytes below its sp
        return (sp >= g_boot->user_vbase && sp < hi - 4096u) ? (sp + 512u) & ~hal::VirtAddr{63} : 0;
#else
        return (sp > g_boot->user_vbase + 4096u && sp <= hi) ? (sp - 512u) & ~hal::VirtAddr{15} : 0;
#endif
    }
    return 0;
}

static bool write_sig_user(Task& t, hal::VirtAddr dst, const void* src, size_t len) {
    if (g_hal->copy_to_user(dst, src, len)) return true;
    return fault_user_range(&t, dst, len, true) && g_hal->copy_to_user(dst, src, len);
}

// Writes SigFrame onto t's signal stack (in t's already-active address space) and initializes t.ctx.
// Returns false without mutating t.ctx or g_sig_uctx_va if the stack is unusable.
static bool init_siginfo_frame(Task& t, hal::VirtAddr handler, hal::VirtAddr stack,
                               uint32_t sig, const abi::SigInfo& info,
                               const hal::TaskContext& saved_ctx, hal::VirtAddr fault_addr) {
    const hal::VirtAddr lo = g_boot->user_vbase;
    const hal::VirtAddr hi = lo + g_boot->user_vsize;
#ifdef __hppa__
    if (stack < lo || stack >= hi) return false;
    const hal::VirtAddr frame_va = (stack + 15u) & ~hal::VirtAddr{15};
    if (frame_va < stack || frame_va > hi || sizeof(SigFrame) + 128u > hi - frame_va) return false;
    const hal::VirtAddr handler_sp_top = (frame_va + sizeof(SigFrame) + 127u) & ~hal::VirtAddr{63};
    if (handler_sp_top > hi) return false;
#else
    if (stack <= lo + sizeof(SigFrame) + g_boot->call_frame + 64u || stack > hi) return false;
    const hal::VirtAddr frame_va = (stack - sizeof(SigFrame)) & ~static_cast<hal::VirtAddr>(15u);
    const hal::VirtAddr handler_sp_top = call_sp(frame_va);
    if (handler_sp_top < lo + 64u) return false;
#endif
    const hal::VirtAddr info_va = frame_va + offsetof(SigFrame, info);
    const hal::VirtAddr uctx_va = frame_va + offsetof(SigFrame, uctx);

    SigFrame frame{};
    frame.info = info;
    if (g_hal->ctx_to_sigmcontext) {
        g_hal->ctx_to_sigmcontext(&saved_ctx, &frame.uctx.uc_mcontext);
        if (fault_addr != 0) frame.uctx.uc_mcontext.gregs[abi::kSigRegCr2] = static_cast<uint64_t>(fault_addr);
        if (frame.info.si_error == 0) {
            frame.info.si_error = static_cast<uint32_t>(frame.uctx.uc_mcontext.gregs[abi::kSigRegErr]);
        }
    }

    static constexpr uint8_t kZeroSlot[16]{};
    if (!write_sig_user(t, frame_va, &frame, sizeof(frame)) ||
        !write_sig_user(t, handler_sp_top - sizeof(kZeroSlot), kZeroSlot, sizeof(kZeroSlot))) {
        return false;
    }
    if (g_hal->ctx_from_sigmcontext) {
        if (!set_sig_uctx_va(t.slot, uctx_va)) return false;
    } else {
        (void)set_sig_uctx_va(t.slot, 0);
    }
    ready_function(t, handler);
    if (g_hal->task_init_signal_context) {
        g_hal->task_init_signal_context(&t.ctx, handler, handler_sp_top,
                                        static_cast<hal::Word>(sig),
                                        static_cast<hal::Word>(info_va),
                                        static_cast<hal::Word>(uctx_va));
    } else {
        g_hal->task_init_context(&t.ctx, handler, handler_sp_top, static_cast<hal::Word>(sig));
    }
    return true;
}

// Synchronous fault delivery (SIGSEGV) for unresolved user faults. Returns true iff delivered to a custom handler.
bool deliver_fault_signal(Task& t, hal::Word cause, hal::VirtAddr fault_addr, bool accerr) {
    if (t.state == TaskState::kUnused || t.state == TaskState::kExited) return false;
    if (!takes_signals(t)) return false; // refuses recursive fault while already in_signal
    Task& p = process_of(&t);
    const hal::VirtAddr handler = p.sig_handlers[abi::kSigSegv];
    if (handler == abi::kSigDfl || handler == abi::kSigIgn) return false;
    const hal::VirtAddr stack = t.sig_stack_top ? t.sig_stack_top : own_signal_stack(t);
    if (stack == 0) return false;

    if (g_hal->ctx_store) g_hal->ctx_store(&t.ctx);
    const hal::TaskContext saved = t.ctx;
    abi::SigInfo info{};
    info.si_signo = static_cast<int32_t>(abi::kSigSegv);
    info.si_errno = 0;
    info.si_code = static_cast<int32_t>(accerr ? abi::kSegvAccErr : abi::kSegvMapErr);
    info.si_addr = static_cast<uint64_t>(fault_addr);
    info.si_trapno = static_cast<uint64_t>(cause);

    Task* cur = current_task();
    const hal::AspaceId prev_as = cur ? cur->aspace : hal::kInvalidAspace;
    if (t.aspace != prev_as) g_hal->aspace_switch(t.aspace);
    const bool ok = init_siginfo_frame(t, handler, stack, abi::kSigSegv, info, saved, fault_addr);
    if (ok) {
        t.saved_sig_ctx = saved;
        t.saved_sleep_until = t.sleep_until;
        t.saved_sleep_call = t.sleep_call;
        t.saved_sleep_lazy = t.sleep_lazy;
        t.sleep_until = 0;
        t.in_signal = true;
        g_hal->ctx_set_tls(&t.ctx, g_hal->ctx_get_tls(&t.saved_sig_ctx));
        if (&t == cur && g_hal->ctx_load) g_hal->ctx_load(&t.ctx);
    }
    if (t.aspace != prev_as) g_hal->aspace_switch(prev_as != hal::kInvalidAspace ? prev_as : 0);
    return ok;
}

void deliver_signal(size_t task_idx, uint32_t sig) {
    Task& t = g_tasks[task_idx];
    if (t.state == TaskState::kUnused || t.state == TaskState::kExited) return;
    if (sig == 0 || sig > 31) return;
    Task& p = process_of(&t);
    if (sig == abi::kSigTstp || sig == abi::kSigCont) {
        const bool stop = sig == abi::kSigTstp;
        auto apply = [&](Task& th) {
            if (!stop) th.pending_sig_mask &= ~(1u << abi::kSigTstp);
            if (((th.stopped & kStopJob) != 0) == stop) return;
            if (stop && th.held_file != 0) {
                th.pending_sig_mask |= 1u << abi::kSigTstp;
                return;
            }
            th.set_stop(kStopJob, stop);
            if (stop) interrupt_task(th);
            else kick_idle_cpu_for(th.slot);
        };
        apply(p);
        for_threads(p, apply);
        return;
    }
    const hal::VirtAddr handler = (sig == abi::kSigKill) ? abi::kSigDfl : p.sig_handlers[sig];
    if (handler == abi::kSigIgn || (handler == abi::kSigDfl && sig == abi::kSigWinch)) return;
    const hal::VirtAddr stack = t.sig_stack_top ? t.sig_stack_top : own_signal_stack(t);
    if (handler != abi::kSigDfl && stack != 0) {
        if (!takes_signals(t) || (t.stopped & kStopDebug) != 0 || (t.running_on_cpu >= 0 && t.running_on_cpu != static_cast<int32_t>(current_cpu()))) {
            t.pending_sig_mask |= (1u << sig);
            interrupt_task(t);
            return;
        }
        if (g_hal->ctx_store) g_hal->ctx_store(&t.ctx);
        t.saved_sig_ctx = t.ctx;
        t.saved_sleep_until = t.sleep_until;
        t.saved_sleep_call = t.sleep_call;
        t.saved_sleep_lazy = t.sleep_lazy;
        t.sleep_until = 0; // the handler may wait, too
        t.in_signal = true;
        restart_links(t);
        if (t.poll_until != 0) t.poll_interrupted = true;
        t.poll_until = 0;
        Task* cur = current_task();
        const hal::AspaceId prev_as = cur ? cur->aspace : hal::kInvalidAspace;
        if (t.aspace != prev_as) g_hal->aspace_switch(t.aspace);
        abi::SigInfo info{};
        info.si_signo = static_cast<int32_t>(sig);
        bool frame_ok = false;
        if (g_hal->task_init_signal_context && g_hal->ctx_to_sigmcontext) {
            frame_ok = init_siginfo_frame(t, handler, stack, sig, info, t.saved_sig_ctx, 0);
        }
        if (!frame_ok) {
            (void)set_sig_uctx_va(t.slot, 0);
            (void)ready_call_sp(t, call_sp(stack));
            ready_function(t, handler);
            if (g_hal->task_init_signal_context) {
                g_hal->task_init_signal_context(&t.ctx, handler, call_sp(stack), static_cast<hal::Word>(sig), 0, 0);
            } else {
                g_hal->task_init_context(&t.ctx, handler, call_sp(stack), static_cast<hal::Word>(sig));
            }
        }
        g_hal->ctx_set_tls(&t.ctx, g_hal->ctx_get_tls(&t.saved_sig_ctx));
        if (&t == cur && g_hal->ctx_load) g_hal->ctx_load(&t.ctx);
        if (t.aspace != prev_as) g_hal->aspace_switch(prev_as != hal::kInvalidAspace ? prev_as : 0);
        if (t.state == TaskState::kBlocked) {
            t.blocked_pipe_idx = -1;
            t.blocked_space_svc1 = 0;
            t.blocked_wait_tid = -1;
            t.blocked_futex_va = 0;
            t.blocked_svc_idx = -1;
            if (t.opening_fifo) {
                give_up_open(t);
                t.pending_ipc_done = false;
                t.pending_ipc_op = 0;
                t.fifo_ino = 0;
            }
            if (t.blocked_needs_reply) {
                give_up_open(t);
                t.blocked_needs_reply = false;
                t.blocked_deadline = 0;
                if (t.blocked_req_id) trace(TraceEvent::Cancel, t.id, t.blocked_req_id);
                t.blocked_req_id = 0;
                t.blocked_req_owner = 0;
                t.pending_ipc_done = true;
                t.pending_ipc_status = abi::kErrIntr;
            } else if (t.batch_count > 0) {
                for (uint8_t k = 0; k < t.batch_count; ++k) {
                    if (t.batch_req_ids[k] != 0) {
                        t.batch_results[k] = abi::kErrIntr;
                        trace(TraceEvent::Cancel, t.id, t.batch_req_ids[k]);
                        t.batch_req_ids[k] = 0;
                    }
                }
                t.batch_done = t.batch_count;
                t.batch_ready = true;
                t.blocked_deadline = 0;
                t.blocked_req_owner = 0;
            } else {
                t.blocked_deadline = 0;
                t.blocked_req_id = 0;
                t.blocked_req_owner = 0;
            }
            t.set_state(TaskState::kRunnable);
            kick_idle_cpu_for(task_idx);
        }
        return;
    }
    if (!begin_exit(p, 128u + sig, sig)) return;
    finish_exit(p);
    log_process("signal ", sig, p);
}

// The interrupted program goes on, with the rest of its timeout if it was in a wait.
void leave_signal(Task& t) {
    const hal::VirtAddr uctx_va = get_sig_uctx_va(t.slot);
    (void)set_sig_uctx_va(t.slot, 0);
    t.ctx = t.saved_sig_ctx;
    if (uctx_va != 0 && g_hal->ctx_from_sigmcontext) {
        abi::SigUContext uctx{};
        if (copy_from_user(&uctx, uctx_va, sizeof(uctx))) {
            (void)g_hal->ctx_from_sigmcontext(&t.ctx, uctx.uc_mcontext);
        }
    }
    if (g_hal->ctx_load) g_hal->ctx_load(&t.ctx);
    t.sleep_until = t.saved_sleep_until;
    t.sleep_call = t.saved_sleep_call;
    t.sleep_lazy = t.saved_sleep_lazy;
    t.in_signal = false;
}

int32_t handle_signal(Task* caller, const abi::Sqe& sqe, bool* should_resched) {
    const uint32_t target_id = sqe.handle, sig = sqe.op_flags;
    if (target_id == 0 || sig > 31) return abi::kErrInval;
    Task* found = find_task_by_id(target_id);
    if (sig == 0 && sqe.aux[0] != 0) { // the console's server asks for its client
        if ((caller->caps & (kCapConsole | kCapSuper)) == 0) return abi::kErrPerm;
        Task* client = find_task_by_id(static_cast<uint32_t>(sqe.aux[0]));
        if (!client || !found) return abi::kErrNoEnt;
        caller = &process_of(client);
    }
    // Signal 0 only checks for the process and the permission.
    if (sig == 0 && found && found->pid == caller->pid) return abi::kErrOk;
    if (found == caller) { // a handler runs when the system call returns
        const hal::VirtAddr handler = sig == abi::kSigKill ? abi::kSigDfl : process_of(caller).sig_handlers[sig];
        if (handler == abi::kSigDfl) deliver_signal(caller->slot, sig), *should_resched = !caller->runnable();
        else if (handler != abi::kSigIgn) caller->pending_sig_mask |= 1u << sig;
        return abi::kErrOk;
    }
    if (found && found->pid == caller->pid) { // another thread of the same process
        if (!found->ending) deliver_signal(found->slot, sig);
        return abi::kErrOk;
    }
    if ((caller->caps & (kCapConsole | kCapSuper | kCapSpawn)) == 0) {
        return abi::kErrPerm;
    }
    if (!found) return abi::kErrNoEnt;
    Task& t = process_of(found);
    // A parent may continue a server it spawned stopped.
    const bool resume = sig == abi::kSigCont && t.parent_tid == caller->pid;
    if (t.is_server && !resume && (caller->caps & kCapSuper) == 0) {
        return abi::kErrPerm;
    }
    if ((caller->caps & kCapSuper) == 0 &&
        !((caller->caps & kCapConsole) != 0 && (sig == abi::kSigInt || sig == abi::kSigHup || sig == abi::kSigWinch))) {
        const bool same_priv = t.uid == caller->uid && (t.caps & ~caller->caps) == 0;
        if (!same_priv && !resume) return abi::kErrPerm;
        if (t.parent_tid != caller->pid && t.uid != caller->uid) return abi::kErrPerm;
    }
    if (sig == 0 || t.state == TaskState::kExited) return abi::kErrOk;
    deliver_signal(t.slot, sig);
    return abi::kErrOk;
}

// Fills g_debug_buf from another address space.
bool read_aspace(hal::AspaceId aspace, hal::VirtAddr va, size_t len) {
    g_hal->aspace_switch(aspace);
    const bool ok = g_hal->copy_from_user(g_debug_buf, va, len);
    g_hal->aspace_switch(current_task()->aspace);
    return ok;
}

int32_t handle_sleep_abs(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const uint64_t deadline = sqe.aux[0];
    if (deadline == 0) return abi::kErrOk;
    if (t->sleep_until == 0) {
        if (has_passed(deadline)) return abi::kErrOk;
        t->sleep_until = deadline;
        t->sleep_call = TimedCall::of(sqe);
        t->sleep_lazy = false;
    }
    if (has_passed(t->sleep_until)) {
        t->sleep_until = 0;
        return abi::kErrOk;
    }
    note_sleep(*t);
    t->set_state(TaskState::kBlocked);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const uint32_t target_id = sqe.handle;
    const auto tell_signal = [&](const Task& c) {
        return sqe.aux[1] == 0 || copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &c.exit_signal, sizeof(c.exit_signal));
    };
    auto can_wait = [&](const Task& c) -> bool {
        return ((t->caps & kCapSuper) != 0) || (c.parent_tid == t->pid);
    };
    if ((sqe.op_flags & abi::kWaitPeek) && (!target_id || !(sqe.op_flags & abi::kWaitNoHang))) return abi::kErrInval;
    if (target_id == 0) {
        // Any exited child or authorized task: returns its id, the exit code goes to aux[0].
        const bool children = (sqe.op_flags & abi::kWaitChildren) != 0;
        auto wanted = [&](const Task& c) { return !c.is_thread && c.pid != t->pid && (children ? c.parent_tid == t->pid : can_wait(c)); };
        for (uint32_t i : tasks_in(TaskState::kExited)) {
            Task& c = g_tasks[i];
            if (c.running_on_cpu != -1 || !wanted(c)) continue;
            const uint32_t tid = c.id, code = c.exit_code;
            if (sqe.aux[0] != 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &code, sizeof(code))) return abi::kErrPerm;
            if (!tell_signal(c)) return abi::kErrPerm;
            process_of(t).child_cpu_ticks += c.cpu_ticks + c.child_cpu_ticks;
            reap_task(c);
            return static_cast<int32_t>(tid);
        }
        if (children) {
            bool any = false;
            for (size_t i = 0; i < g_task_count && !any; ++i) any = g_tasks[i].state != TaskState::kUnused && wanted(g_tasks[i]);
            if (!any) return abi::kErrNoEnt;
        }
        if ((sqe.op_flags & abi::kWaitNoHang) != 0u) return abi::kErrAgain;
        t->wait_on(children ? WaitOn::kChild : WaitOn::kTask, children ? t->pid : 0u);
        t->blocked_wait_tid = 0;
        *should_resched = true;
        return abi::kErrAgain;
    }
    Task* child = find_task_by_id(target_id);
    if (!child || child->is_thread || child->pid == t->pid) { // threads are joined with a futex
        return abi::kErrInval;
    }
    if (!can_wait(*child)) {
        return abi::kErrPerm;
    }
    if (sqe.op_flags & abi::kWaitPeek) {
        if (is_over(*child)) return static_cast<int32_t>(child->exit_code & 0xFFu);
        kern::ByteBuf path{};
        ByteBufGuard guard{path};
        if (sqe.len) {
            const int32_t rc = copy_path_arg(path, sqe.addr, sqe.len);
            if (rc < 0) return rc;
        }
        for (size_t i = 0; i < g_services.size(); ++i) {
            const auto& ep = g_services[i];
            if (ep.active && ep.owner_task_idx == child->slot &&
                (!sqe.len || str_eq(path.data(), path.size(), ep.path.data()))) {
                t->cqe_flags |= abi::kCqeFlagServing;
                break;
            }
        }
        return abi::kErrAgain;
    }
    if (is_over(*child)) {
        const int32_t code = static_cast<int32_t>(child->exit_code);
        const uint32_t ticks = child->cpu_ticks + child->child_cpu_ticks;
        if ((sqe.op_flags & abi::kWaitCpuTicks) &&
            !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ticks, sizeof(ticks))) {
            return abi::kErrPerm;
        }
        if (!tell_signal(*child)) return abi::kErrPerm;
        process_of(t).child_cpu_ticks += ticks;
        reap_task(*child);
        return code;
    }
    if ((sqe.op_flags & abi::kWaitNoHang) != 0u) {
        return abi::kErrAgain; // Non-blocking WNOHANG poll
    }
    t->wait_on(WaitOn::kTask, target_id);
    t->blocked_wait_tid = static_cast<int32_t>(target_id);
    *should_resched = true;
    return abi::kErrAgain;
}

// The child has one thread, a copy of the caller.
int32_t fork_failed(const char* what, const Task& p) {
    klog_fmt_unlocked_kern("[kern] fork of task #%u (%s) failed at: %s, pages=%u free=%u\n",
                           static_cast<unsigned>(p.id), p.name, what,
                           static_cast<unsigned>(p.owned.size()),
                           static_cast<unsigned>(g_pmm.free_pages()));
    return abi::kErrNoMem;
}

int32_t handle_fork(Task* caller, hal::VirtAddr ring_user_addr, Task** forked_child_out, uint32_t flags) {
    *forked_child_out = nullptr;
    if (flags & ~abi::kForkSession) return abi::kErrInval;
    if (g_hal->flat_memory) return abi::kErrNotImpl;
    Task* const parent = &process_of(caller);

    const size_t slot = free_task_slot();
    if (slot == kNoTask) return fork_failed("task", *parent);

    const hal::AspaceId aspace = g_hal->aspace_create();
    if (aspace != hal::kInvalidAspace) dev_maps_forget(aspace);
    if (aspace == hal::kInvalidAspace) return fork_failed("address space", *parent);

    const uint32_t page_sz = g_boot->page_size;
    const hal::VirtAddr page_mask = static_cast<hal::VirtAddr>(page_sz - 1);
    const hal::VirtAddr ring_pg0 = ring_user_addr & ~page_mask;
    const hal::VirtAddr ring_pg1 = (ring_user_addr + sizeof(abi::IoRing) - 1) & ~page_mask;
    Task& child = g_tasks[slot];
    invalidate_pinned_rings(*parent, 0, ~hal::VirtAddr{0}); // their pages become copy-on-write
    child.pinned_ring_ptr = nullptr;
    child.pinned_ring_va = 0;
    child.pinned_ring_pa = 0;
    child.ring_pin_busy = 0;
    child.call_pin_cache_kptr = nullptr;
    child.call_pin_cache_va = 0;
    child.call_pin_cache_len = 0;
    child.call_pin_cache_gen = 0;
    child.call_pin_cache_pa = 0;
    child.call_pin_active = 0;
    child.call_pin_lock.reset();
    child.fast_vm_fd = UINT32_MAX;
    child.fast_vm_id = 0;
    child.fast_vm_gen = 0;
    child.fast_vm_ptr = nullptr;
    child.aspace = aspace;
    set_task_id(child, new_task_id());
    child.parent_tid = parent->pid;
    child.session = flags & abi::kForkSession ? child.pid : parent->session;
    child.caps = parent->caps & ~kCapSuper;
    child.uid = parent->uid;
    child.gid = parent->gid;
    child.fds.release();
    child.event_sets_owned = 0;
    child.exit_code = 0;
    child.stopped = 0;
    child.blocked_svc_idx = -1;
    child.blocked_req_id = 0;
    child.blocked_wait_tid = -1;
    child.blocked_irq = -1;
    child.blocked_pipe_idx = -1;
    child.blocked_space_svc1 = 0;
    child.blocked_pipe_dir = 0;
    child.blocked_needs_reply = false;
    child.blocked_deadline = 0;
    child.pending_ipc_done = false;
    child.pending_ipc_status = 0;
    child.pending_ipc_svc = 0;
    child.owned.clear(g_pmm);
    child.vm.clear();
    child.blocked_req_owner = 0;
    for (const kern::ShmRef& r : parent->vm.shms) shm_grant(static_cast<uint32_t>(slot), r.id);
    child.cpu_ticks = 0;
    child.user_ticks = 0;
    child.kern_ticks = 0;
    child.guest_ticks = 0;
    child.child_cpu_ticks = 0;
    child.switches = 0;
    child.nice = caller->nice;
    child.rt_prio = 0;
    child.rt_cpu1 = 0;
    child.time_slice = slice_for(child);
    child.code_lo = parent->code_lo, child.code_hi = parent->code_hi;
    inherit_affinity(child, parent);
    child.running_on_cpu = -1;
    child.iommu_dom = -1;
    child.mm_lock.reset();
    child.last_cpu = current_cpu();
    child.sleep_until = 0;
    child.alarm_at = 0;
    child.poll_until = 0;
    child.poll_interrupted = false;
    for (size_t s = 0; s < 32; ++s) child.sig_handlers[s] = parent->sig_handlers[s];
    child.sig_stack_top = caller->sig_stack_top;
    child.pending_sig_mask = 0;
    child.blocked_futex_va = 0;
    child.vm.mmap_base = parent->vm.mmap_base;
    child.is_server = false;
    child.no_swap = parent->no_swap;
    child.working_at = 0;
    child.is_thread = false;
    child.set_state(TaskState::kUnused);

    if (!child.owned.reserve(g_pmm, parent->owned.size())) {
        reap_task(child);
        return fork_failed("page list", *parent);
    }
    for (size_t i = 0; i < parent->owned.size(); ++i) {
        if (parent->owned[i].dma != 0) continue; // Never CoW-share or write-protect active DMA frames
        if (parent->owned[i].pa == 0) {
            if ((parent->owned[i].flags & kPageFlagLazy) != 0) {
                child.owned.push(g_pmm, 0, parent->owned[i].va, parent->owned[i].flags);
            }
            continue;
        }
        const hal::VirtAddr va = parent->owned[i].va;
        const hal::PhysAddr pa = parent->owned[i].pa;
        const bool is_shared = (parent->owned[i].flags & kPageFlagShared) != 0;
        const uint8_t base_flags = static_cast<uint8_t>(parent->owned[i].flags & ~(kPageFlagCow | kPageFlagShared));
        const uint32_t mflags = base_flags != 0
                                    ? static_cast<uint32_t>(base_flags)
                                    : static_cast<uint32_t>(hal::kMapRead | hal::kMapWrite);
        const bool is_ioevent = !is_shared && (mflags & hal::kMapWrite) != 0 && vm_pa_has_ioevent(pa);
#ifdef __sparc__
        // SPARCv9 hardware register-window spills write directly to the user stack at TL=1;
        // eagerly copy stack pages on fork() while keeping all data/heap/BSS pages zero-copy CoW.
        const bool is_ring_page = (va == ring_pg0 || va == ring_pg1 || is_ioevent ||
                                   va >= g_boot->user_vbase + g_boot->user_vsize - 4u * page_sz);
#else
        const bool is_ring_page = (va == ring_pg0 || va == ring_pg1 || is_ioevent);
#endif
        if (is_ring_page) {
            // Eagerly copy IoRing and ioevent-pinned page(s) so kernel/guest writes stay isolated.
            const hal::PhysAddr cpa = g_pmm.alloc_page(kern::PageUse::kUser);
            if (cpa == 0) {
                reap_task(child);
                return fork_failed("ring page", *parent);
            }
            if (!copy_from_user(g_fork_page_buf, va, page_sz)) {
                g_pmm.free_page(cpa);
                reap_task(child);
                return abi::kErrPerm;
            }
            g_hal->phys_write(cpa, g_fork_page_buf, page_sz);
            if (!g_hal->aspace_map_page(aspace, va, cpa, mflags)) {
                g_pmm.free_page(cpa);
                reap_task(child);
                return fork_failed("map ring page", *parent);
            }
            // If parent's ring page was CoW from an earlier fork, break CoW for parent now.
            if (!is_ioevent && (parent->owned[i].flags & kPageFlagCow) != 0) {
                if (g_pmm.ref_count(pa) <= 1) {
                    {
                        kern::SpinLockGuard mm_guard(parent->mm_lock);
                        g_hal->aspace_map_page(parent->aspace, va, pa, mflags);
                    }
                    parent->owned[i].flags = static_cast<uint8_t>(mflags);
                } else {
                    const hal::PhysAddr ppa = g_pmm.alloc_page(kern::PageUse::kUser);
                    if (ppa == 0) {
                        g_pmm.free_page(cpa);
                        reap_task(child);
                        return fork_failed("copy of ring page", *parent);
                    }
                    g_hal->phys_write(ppa, g_fork_page_buf, page_sz);
                    bool replaced;
                    {
                        kern::SpinLockGuard mm_guard(parent->mm_lock);
                        replaced = replace_page(parent->aspace, va, pa, ppa, mflags);
                    }
                    if (!replaced) {
                        g_pmm.free_page(ppa);
                        g_pmm.free_page(cpa);
                        reap_task(child);
                        return fork_failed("map ring page", *parent);
                    }
                    parent->owned[i].pa = ppa;
                    parent->owned[i].flags = static_cast<uint8_t>(mflags);
                }
            }
            child.owned.push(g_pmm, cpa, va, static_cast<uint8_t>(mflags));
        } else if (is_shared || (mflags & hal::kMapWrite) == 0) {
            // MAP_SHARED or Read-only/executable page: share zero-copy with refcount bump (no CoW).
            if (!g_pmm.retain_page(pa)) {
                reap_task(child);
                return fork_failed("shared page", *parent);
            }
            if (!g_hal->aspace_map_page(aspace, va, pa, mflags)) {
                g_pmm.free_page(pa);
                reap_task(child);
                return fork_failed("map shared page", *parent);
            }
            child.owned.push(g_pmm, pa, va, static_cast<uint8_t>(mflags | (is_shared ? kPageFlagShared : 0u)));
        } else {
            // Writable page: mark RO + CoW in both parent and child; copy lazily on write fault.
            const uint32_t ro_flags = mflags & ~hal::kMapWrite;
            if (!g_pmm.retain_page(pa)) {
                reap_task(child);
                return fork_failed("page", *parent);
            }
            if (!g_hal->aspace_map_page(aspace, va, pa, ro_flags)) {
                g_pmm.free_page(pa);
                reap_task(child);
                return fork_failed("map page", *parent);
            }
            {
                kern::SpinLockGuard mm_guard(parent->mm_lock);
                g_hal->aspace_map_page(parent->aspace, va, pa, ro_flags);
            }
            parent->owned[i].flags = static_cast<uint8_t>(mflags | kPageFlagCow);
            child.owned.push(g_pmm, pa, va, static_cast<uint8_t>(mflags | kPageFlagCow));
        }
    }

    if (!map_vdso_page(aspace)) {
        reap_task(child);
        return fork_failed("vdso", *parent);
    }

    // Clone sealed immutable SHM mappings (shared .so text/rodata segments) into child.
    for (const kern::ShmRef& r : parent->vm.shms) {
        if (r.va == 0 || r.flags == 0) continue;
        kern::ShmRef* cr = child.vm.shm_add(r.id);
        if (!cr) {
            reap_task(child);
            return fork_failed("shm ref", *parent);
        }
        for (size_t p = 0; p < r.pages; ++p) {
            const hal::PhysAddr pa = shm_page_pa(r.id, p);
            if (pa == 0 || !g_hal->aspace_map_page(aspace, r.va + p * page_sz, pa, r.flags)) {
                reap_task(child);
                return fork_failed("shm map", *parent);
            }
        }
        cr->va = r.va;
        cr->pages = r.pages;
        cr->guard = r.guard;
        cr->flags = r.flags;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            if (ShmObject* o = shm_obj_locked(r.id)) ++o->refs;
        }
    }

    if (parent->vm.program != 0) program_retain(parent->vm.program - 1u);
    child.vm.program = parent->vm.program;
    // Clone VMA table (zero-copy MAP_SHARED / RO, CoW for writable private resident pages).
    if (g_hal->aspace_query_page != nullptr) {
        const char* clone_err = nullptr;
        {
            kern::SpinLockGuard mm_guard(parent->mm_lock);
            if (!child.vm.vmas.reserve(parent->vm.vmas.size())) {
                clone_err = "list of mappings";
            }
            // Quiesce any lock-free direct-map writes (try_fast_vm_sqe) before marking pages CoW.
            __atomic_fetch_add(&parent->page_changes, 1u, __ATOMIC_SEQ_CST);
            for (size_t ti = 0; ti < g_task_count; ++ti) {
                Task& mt = g_tasks[ti];
                if (mt.state != TaskState::kUnused && mt.aspace == parent->aspace) {
                    drop_call_pin_cache(mt);
                }
            }
            for (size_t pvi = 0; !clone_err && pvi < parent->vm.vmas.size(); ++pvi) {
                Vma& pv = parent->vm.vmas[pvi];
                Vma* cv = child.vm.vmas.push_back(pv);
                const bool is_shared = (pv.flags & kPageFlagShared) != 0;
                const uint32_t mflags = static_cast<uint32_t>(pv.flags & (hal::kMapRead | hal::kMapWrite | hal::kMapExec));
                const bool make_cow = !is_shared && ((mflags & hal::kMapWrite) != 0);
                if (make_cow) {
                    pv.flags |= kPageFlagCow;
                    cv->flags |= kPageFlagCow;
                }
                const uint32_t hw_flags = mflags == 0
                    ? (g_hal->prot_none_supported ? hal::kMapProtNone : 0u)
                    : (make_cow ? (mflags & ~hal::kMapWrite) : mflags);
                if (!pv.has_mapped()) continue;
                const hal::VirtAddr scan_lo = pv.mapped_lo > pv.start ? pv.mapped_lo : pv.start;
                const hal::VirtAddr scan_hi = pv.mapped_hi < pv.end ? pv.mapped_hi : pv.end;
                for (hal::VirtAddr va = scan_lo; va < scan_hi;) {
                    hal::PhysAddr pa = 0;
                    uint32_t pflags = 0;
                    if (g_hal->aspace_map_huge && (va & (kHugePageSize - 1u)) == 0 && scan_hi - va >= kHugePageSize &&
                        g_hal->aspace_query_page(parent->aspace, va, &pa, &pflags) && (pflags & hal::kMapHuge) != 0 && pa != 0) {
                        bool huge_has_ioevent = false;
                        if (make_cow && __atomic_load_n(&g_vm_ioevent_total, __ATOMIC_ACQUIRE) != 0u) {
                            for (size_t sp = 0; sp < kHugePages; ++sp) {
                                if (vm_pa_has_ioevent(pa + static_cast<hal::PhysAddr>(sp) * page_sz)) {
                                    huge_has_ioevent = true;
                                    break;
                                }
                            }
                        }
                        if (!huge_has_ioevent) {
                            size_t retained = 0;
                            for (; retained < kHugePages; ++retained) {
                                if (!g_pmm.retain_page(pa + static_cast<hal::PhysAddr>(retained) * page_sz)) break;
                            }
                            if (retained < kHugePages) {
                                for (size_t u = 0; u < retained; ++u) g_pmm.free_page(pa + static_cast<hal::PhysAddr>(u) * page_sz);
                                clone_err = "mapped huge page";
                                break;
                            }
                            if (!g_hal->aspace_map_huge(aspace, va, pa, hw_flags)) {
                                for (size_t u = 0; u < kHugePages; ++u) g_pmm.free_page(pa + static_cast<hal::PhysAddr>(u) * page_sz);
                                clone_err = "map mapped huge page";
                                break;
                            }
                            if (make_cow) g_hal->aspace_map_huge(parent->aspace, va, pa, hw_flags);
                            va += kHugePageSize;
                            continue;
                        }
                    }
                    if (g_hal->aspace_query_page(parent->aspace, va, &pa, nullptr) && pa != 0) {
                        if (make_cow && vm_pa_has_ioevent(pa)) {
                            // Eagerly copy ioevent-pinned pages so guest doorbells cannot mutate child memory.
                            const hal::PhysAddr copy_pa = g_pmm.alloc_page();
                            if (copy_pa == 0 || !g_hal->copy_from_user(g_fork_page_buf, va, page_sz)) {
                                if (copy_pa != 0) g_pmm.free_page(copy_pa);
                                clone_err = "ioevent copy page";
                                break;
                            }
                            g_hal->phys_write(copy_pa, g_fork_page_buf, page_sz);
                            if (!g_hal->aspace_map_page(aspace, va, copy_pa, mflags)) {
                                g_pmm.free_page(copy_pa);
                                clone_err = "map ioevent copy page";
                                break;
                            }
                        } else {
                            if (!g_pmm.retain_page(pa)) {
                                clone_err = "mapped page";
                                break;
                            }
                            if (!g_hal->aspace_map_page(aspace, va, pa, hw_flags)) {
                                g_pmm.free_page(pa);
                                clone_err = "map mapped page";
                                break;
                            }
                            if (make_cow && !g_hal->aspace_map_page(parent->aspace, va, pa, hw_flags)) {
                                clone_err = "cow mapped page";
                                break;
                            }
                        }
                    }
                    va += page_sz;
                }
            }
            if (!clone_err && !swap_clone_vmas(*parent, child)) clone_err = "swapped pages";
        }
        if (clone_err) {
            reap_task(child);
            return fork_failed(clone_err, *parent);
        }
    }
    // The result is written to the child's ring; that of a thread is in anonymous memory.
    for (hal::VirtAddr va = ring_pg0; va <= ring_pg1; va += page_sz) {
        const Vma* v = child.vm.find(va);
        hal::PhysAddr pa = 0;
        uint32_t hw = 0;
        if (v && (v->flags & kPageFlagCow) != 0 && g_hal->aspace_query_page(aspace, va, &pa, &hw) &&
            (hw & hal::kMapWrite) == 0 && fault_user_page(&child, va, true) != PageFault::kResolved) {
            reap_task(child);
            return fork_failed("page of child ring", *parent);
        }
    }
    __atomic_fetch_add(&parent->page_changes, 1u, __ATOMIC_RELAXED);
    tlb_shootdown_broadcast(parent->aspace);

    if (g_hal->ctx_store) g_hal->ctx_store(&caller->ctx);
    child.ctx = caller->ctx;
    // Forked in a signal handler, the child returns from it as well.
    child.in_signal = caller->in_signal;
    child.saved_sig_ctx = caller->saved_sig_ctx;
    (void)set_sig_uctx_va(child.slot, get_sig_uctx_va(caller->slot)); // without it from saved_sig_ctx
    child.saved_sleep_until = caller->saved_sleep_until;
    child.saved_sleep_call = caller->saved_sleep_call;
    child.saved_sleep_lazy = caller->saved_sleep_lazy;
    for (size_t i = 0; i < sizeof(child.name); ++i) child.name[i] = parent->name[i];
    release_task_strings(child);
    child.umask = parent->umask;
    if (!child.args.assign(parent->args) || !child.env.assign(parent->env) || !child.groups.assign(parent->groups) ||
        !child.cwd.assign(parent->cwd) || !child.fds.reserve(parent->fds.size())) {
        reap_task(child);
        return fork_failed("strings or files", *parent);
    }
    child.reserve_stdio = parent->reserve_stdio;
    child.ctty = parent->ctty;
    child.pending_path_shm = 0;
    share_ns(child, parent);
    for (size_t i = 0; i < parent->fds.size(); ++i) {
        if (!parent->fds.open(i)) continue;
        if (!retain_open(parent->fds[i])) {
            reap_task(child);
            return fork_failed("open file", *parent);
        }
        (void)child.fds.put(i, parent->fds[i]); // reserved above
        retain_pipe_fd(parent->fds[i]);
    }
    // The debugger gets the child before it runs: its program text has the same changes.
    if (parent->debug != 0 && !debug_add(g_debug_targets[parent->debug - 1u].debugger, child)) {
        reap_task(child);
        return fork_failed("debugger", *parent);
    }
    child.set_state(TaskState::kRunnable);
    (void)debug_report(child, abi::kDebugFork, parent->pid, 0);
    *forked_child_out = &child;
    kick_idle_cpu_for(slot);
    return static_cast<int32_t>(child.id);
}

int32_t handle_exec(Task* t, const abi::Sqe& sqe, hal::Word* entry_arg_out) {
    Task& p = process_of(t);
    unpin_ring(*t);
    drop_call_pin_cache(*t);
    drop_call_pin_cache(p);
    __atomic_store_n(&p.fast_vm_fd, UINT32_MAX, __ATOMIC_SEQ_CST);
    __atomic_store_n(&p.fast_vm_gen, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&p.fast_vm_id, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&p.fast_vm_ptr, static_cast<VmObject*>(nullptr), __ATOMIC_RELEASE);
    __atomic_fetch_add(&p.page_changes, 1u, __ATOMIC_SEQ_CST);
    const bool from_elf_buf = (sqe.op_flags & abi::kSpawnElfBuf) != 0;
    const bool from_elf_file = (sqe.op_flags & abi::kSpawnElfFile) != 0;
    if (from_elf_buf && from_elf_file) return abi::kErrInval;
    ProgramStart start{t};
    DynamicElfStage elf_stage;
    kern::ElfFile file(nullptr, 0);
    char name[32]{};
    if (from_elf_file) {
        const int32_t read_rc = program_begin(t, sqe, !p.is_server && !p.no_swap && (p.caps & kCapServer) == 0, &file);
        if (read_rc != abi::kErrOk) return read_rc;
    } else if (from_elf_buf) {
        kern_lock_release();
        const int32_t stage_rc = elf_stage.alloc_and_copy(static_cast<hal::VirtAddr>(sqe.addr), sqe.len);
        kern_lock_acquire();
        if (t->ending) return abi::kErrReset;
        if (stage_rc != abi::kErrOk) return stage_rc;
        file = kern::ElfFile(elf_stage.pages, sqe.len);
    } else {
        if (sqe.len == 0 || sqe.len >= sizeof(name)) return abi::kErrInval;
        if (!copy_from_user(name, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) return abi::kErrPerm;
        name[sqe.len] = '\0';
        const hal::BootModule* mod = find_module(*g_boot, name);
        if (!mod) return abi::kErrNoEnt;
        file = kern::ElfFile(mod->data, mod->size);
    }
    kern::ByteBuf args_buf{};
    ByteBufGuard args_guard{args_buf};
    const bool packed_args = (sqe.op_flags & abi::kSpawnArgv) != 0;
    const int32_t copy_rc = copy_spawn_args(sqe, packed_args, &process_of(t).env, args_buf);
    if (copy_rc != abi::kErrOk) return copy_rc;
    const StrBlock args_blk{args_buf.data(), args_buf.size(), packed_args};
    if (from_elf_buf || from_elf_file) name_from_argv0(name, args_blk);

    const hal::VirtAddr pie_bias = aslr_pie_bias(*g_boot, t->id + 1u);
    kern_lock_release();
    const hal::AspaceId new_aspace = g_hal->aspace_create();
    if (new_aspace != hal::kInvalidAspace) dev_maps_forget(new_aspace);
    if (new_aspace == hal::kInvalidAspace) {
        kern_lock_acquire();
        return abi::kErrNoMem;
    }
    kern::ElfLoadResult elf{};
    abi::DynStartInfo dyn_info{};
    bool has_dyn = false;
    const bool loaded = load_elf_with_interp(*g_boot, new_aspace, file, pie_bias, &elf, &dyn_info, &has_dyn);
    if (!loaded || !map_vdso_page(new_aspace)) {
        elf.pages.free_all_and_clear(g_pmm);
        g_hal->aspace_destroy(new_aspace);
        kern_lock_acquire();
        return (!loaded && !elf.no_mem) ? abi::kErrInval : abi::kErrNoMem;
    }
    kern_lock_acquire();
    hal::VirtAddr init_sp = 0, stack_lazy_end = 0, dyn_info_va = 0;
    const hal::Word raw_entry_arg = static_cast<hal::Word>(p.id | ((sqe.op_flags & 0xFFu) << 24));
    if (has_dyn) dyn_info.task_id = static_cast<uint64_t>(raw_entry_arg);
    const StrBlock envp{process_of(t).env.data(), process_of(t).env.size(), true};
    const int32_t stack_rc = build_user_stack(new_aspace, elf.pages, args_blk, name, envp,
                                              &init_sp, &stack_lazy_end,
                                              has_dyn ? &dyn_info : nullptr, &dyn_info_va);
    if (stack_rc != abi::kErrOk) {
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return stack_rc;
    }
    kern::ByteBuf new_args{};
    // The VMA list keeps its storage across free_task_vmas(), so init_task_vm() cannot fail later.
    if (!pack_args(new_args, args_blk) || !p.vm.vmas.reserve(vma_count(file, elf))) {
        new_args.release();
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return abi::kErrNoMem;
    }

    if (!stop_other_threads(p, *t)) { // the process ends
        new_args.release();
        g_hal->aspace_destroy(new_aspace);
        elf.pages.free_all_and_clear(g_pmm);
        return abi::kErrReset;
    }

    close_marked(p);
    // Tear down the old address space while preserving PID, FDs, CWD, env, binds, and credentials!
    // Stop bus-master DMA and release PCI bindings before freeing DMA buffers on exec().
    release_pci_bindings(p.pid);
    dma_ring_close_process(p.pid);
    const hal::AspaceId old_aspace = p.aspace;
    release_task_shm(p);
    free_task_vmas(p, old_aspace);
    if (old_aspace != hal::kInvalidAspace) tlb_shootdown_broadcast(old_aspace);
    g_hal->aspace_switch(new_aspace);
    if (old_aspace != hal::kInvalidAspace) g_hal->aspace_destroy(old_aspace);
    p.owned.free_all_and_clear(g_pmm);

    p.aspace = new_aspace;
    p.owned.transfer_from(g_pmm, elf.pages);
    p.code_lo = elf.code_lo, p.code_hi = elf.code_hi;
    init_task_vm(p, file, elf, stack_lazy_end);
    for (auto& handler : p.sig_handlers)
        if (handler != abi::kSigIgn) handler = abi::kSigDfl;
    p.sig_stack_top = 0;
    p.pending_sig_mask = 0;
    p.in_signal = false;
    (void)set_sig_uctx_va(p.slot, 0);
    p.no_swap = p.is_server; // kSpawnNoSwap holds for the program it started, not for what that one runs
    end_hold(p);
    size_t nlen = 0;
    while (nlen + 1 < sizeof(p.name) && name[nlen] != '\0') { p.name[nlen] = name[nlen]; ++nlen; }
    p.name[nlen] = '\0';
    p.args.release();
    p.args = new_args;

    const hal::Word entry_arg = has_dyn ? static_cast<hal::Word>(dyn_info_va) : raw_entry_arg;
    g_hal->task_init_context(&p.ctx, elf.entry, init_sp, entry_arg);
    *entry_arg_out = entry_arg;
    if (&p == t) {
        g_hal->task_set_current(&p.ctx, p.aspace);
        if (g_hal->ctx_load) g_hal->ctx_load(&p.ctx);
        (void)debug_report(p, abi::kDebugExec, 0, 0);
        return abi::kErrOk;
    }
    // The caller was another thread: the leader runs the program, the caller ends.
    t->aspace = new_aspace;
    unpin_ring(p);
    drop_call_pin_cache(p);
    __atomic_fetch_add(&p.page_changes, 1u, __ATOMIC_SEQ_CST);
    p.ending = false;
    stop_thread(*t);
    p.set_state(TaskState::kRunnable);
    (void)debug_report(p, abi::kDebugExec, 0, 0);
    kick_idle_cpu_for(p.slot);
    return abi::kErrOk;
}

// Drivers claim the interrupt when their device is set up: one without DMA by then is a mistake of the driver.
void log_driver_without_dma(uint32_t pid, hal::IrqId irq) {
    for (const PciDevice& d : g_pci_devs) {
        const bool usual = d.cls == abi::kPciClassStorage || d.cls == abi::kPciClassNetwork || d.cls == abi::kPciClassMultimedia ||
                           d.vendor == abi::kPciVendVirtio || (d.cls == abi::kPciClassSerial && (d.sub == 0x00u || d.sub == 0x03u)); // FireWire, USB
        if (d.irq != irq || d.dma_on || !usual || d.cls == abi::kPciClassDisplay || (d.owner_pid != pid && d.dma_pid != pid)) continue;
        kwrite("[kern] pci %02x:%02x.%u: driver #%u waits for interrupts but has not asked for DMA\n", d.bus, d.slot, d.func, pid);
    }
}

// Adds the load samples that are due. Without any CPU awake to take them, nothing was running.
// Says what the clock is, at boot and when the HAL had to change it.
void log_clock_source() {
    static const char* logged = nullptr;
    const char* const source = g_hal->clock_source ? g_hal->clock_source() : nullptr;
    if (!source || source == logged) return;
    logged = source;
    klog_fmt_unlocked_kern("[kern] clock: %s\n", source);
}

void sample_load() {
    constexpr uint32_t kPeriod = 500;
    const uint32_t samples = (static_cast<uint32_t>(g_timer_ticks) - g_load_due) / kPeriod + 1u;
    g_load_due += samples * kPeriod;
    uint32_t active = 0;
    for (uint32_t i : tasks_in(TaskState::kRunnable)) {
        if (!g_tasks[i].stopped) ++active;
    }
    // exp(-5 / period_seconds) in Q11 fixed point.
    constexpr uint32_t decay[] = {1884, 2014, 2037};
    for (unsigned i = 0; i < 3; ++i) {
        for (uint32_t n = 1; n < samples && g_load_avg[i] >= 2048u / (2048u - decay[i]); ++n) g_load_avg[i] = g_load_avg[i] * decay[i] / 2048;
        g_load_avg[i] = (g_load_avg[i] * decay[i] + 1024) / 2048 + active * (2048 - decay[i]);
    }
    if (g_vdso_fixed_counter) vdso_update_fixed();
    log_clock_source(); // last: it lets go of the kernel lock
}

bool load_sample_due() { return static_cast<int32_t>(static_cast<uint32_t>(g_timer_ticks) - __atomic_load_n(&g_load_due, __ATOMIC_RELAXED)) >= 0; }

// What the time brings, on any CPU that is awake (kern lock held).
void clock_work(bool busy) {
    if (deadline_due() || (busy && deadline_due(g_next_lazy))) expire_deadlines(busy);
    if (load_sample_due()) sample_load();
}

void on_timer_tick() {
    const hal::CpuId cpu = current_cpu();
    random_event(0x10000u + cpu);
    const bool is_boot_cpu = cpu == g_boot->boot_cpu_id;
    const bool idle = __atomic_load_n(&g_per_cpu[cpu].idle, __ATOMIC_ACQUIRE) != 0u;
    if (idle && !(is_boot_cpu && g_boot->idle_ticks)) {
        arm_idle_timer(cpu);
        service_pending_tlb_shootdown(cpu);
        return;
    }
    // A deadline between two ticks costs the running task nothing of its time slice.
    PerCpu& pc = g_per_cpu[cpu];
    const bool looked = pc.hold_at != 0, release = held_too_long(pc);
    const bool tick = g_hal->timer_now() + (g_tick_interval >> 6) >= pc.tick_deadline;
    // The per-CPU timer path also handles lazy deadlines; without local timers keep
    // the original global-alarm behaviour.
    const bool deadline_now = kRtLocalTimer
        ? (deadline_due() || (!idle && deadline_due(g_next_lazy)))
        : deadline_due();
    if (tick) {
        __atomic_fetch_add(&pc.ticks, 1u, __ATOMIC_RELAXED);
        (void)arm_next_tick(cpu);
    } else if (!kRtLocalTimer || !deadline_now) {
        arm_timer(cpu, pc.tick_deadline);
    }
    advance_clock();
    service_pending_tlb_shootdown(cpu);
    if (looked && !release && !tick && !deadline_now) return;

    const size_t cur_idx = __atomic_load_n(&g_per_cpu[cpu].current_idx, __ATOMIC_ACQUIRE);
    constexpr bool ready_mask_lock_free = __atomic_always_lock_free(sizeof(g_ready_services), nullptr);
    const bool kcons_due = __atomic_load_n(&g_kcons_pending, __ATOMIC_ACQUIRE) != 0u &&
                           __atomic_load_n(&g_kcons_waiting, __ATOMIC_ACQUIRE);
    bool fast_ok = ready_mask_lock_free && !deadline_due() && (idle || !deadline_due(g_next_lazy)) &&
                   !load_sample_due() && !kcons_due && !release &&
                   __atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) == 0u;
    if (g_idle_cpus.next(0) != kern::CpuSet::kNone) {
        for (uint32_t i : tasks_in(TaskState::kRunnable)) if (waits_beside_idle(g_tasks[i])) fast_ok = false;
    }
    if (!tick) {
        fast_ok = fast_ok && !idle;
    } else if (!idle && cur_idx < kNoTask) {
        __atomic_fetch_add(&g_tasks[cur_idx].cpu_ticks, 1u, __ATOMIC_RELAXED);
        hal::Word s_pc = 0, s_aux = 0;
        uint8_t s_mode = 0;
        const bool have_irq = g_hal->irq_sample && g_hal->irq_sample(s_pc, s_aux, s_mode);
        const bool in_guest = __atomic_load_n(&g_per_cpu[cpu].in_guest, __ATOMIC_ACQUIRE) != 0u;
        if (in_guest && s_mode != 3u) s_mode = 3u;
        if (s_mode == 3u) {
            __atomic_fetch_add(&g_tasks[cur_idx].guest_ticks, 1u, __ATOMIC_RELAXED);
        } else if (s_mode == 2u) {
            __atomic_fetch_add(&g_tasks[cur_idx].kern_ticks, 1u, __ATOMIC_RELAXED);
        } else {
            __atomic_fetch_add(&g_tasks[cur_idx].user_ticks, 1u, __ATOMIC_RELAXED);
        }
        __atomic_fetch_add(&g_pc_users, 1u, __ATOMIC_ACQ_REL);
        if (__atomic_load_n(&g_pc_on, __ATOMIC_ACQUIRE)) {
            hal::Word pc = 0, caller = 0;
            uint8_t mode = s_mode ? s_mode : 1u;
            if (have_irq) {
                pc = s_pc;
                caller = (s_mode == 1u) ? pc_caller(s_aux) : s_aux;
            } else {
                hal::CtxReg r;
                hal::Word fp = 0;
                for (uint32_t i = 0; g_hal->ctx_reg(&g_tasks[cur_idx].ctx, i, r); ++i) {
                    if (r.role == hal::RegRole::kPc) pc = r.value;
                    else if (r.role == hal::RegRole::kFp) fp = r.value;
                }
                caller = pc_caller(fp);
            }
            const uint32_t at = __atomic_fetch_add(&g_pc_pos, 1u, __ATOMIC_RELAXED);
            g_pc_ring[at % g_pc_ring.size()] = PcSample{g_tasks[cur_idx].id, pc, caller, mode};
        }
        __atomic_fetch_sub(&g_pc_users, 1u, __ATOMIC_ACQ_REL);
        uint8_t slice = __atomic_load_n(&g_tasks[cur_idx].time_slice, __ATOMIC_RELAXED);
        if (slice > 0 && __atomic_load_n(&g_tasks[cur_idx].rt_prio, __ATOMIC_RELAXED) == 0) {
            --slice;
            __atomic_store_n(&g_tasks[cur_idx].time_slice, slice, __ATOMIC_RELAXED);
        }
        if (fast_ok) {
            if (slice == 0 ||
                __atomic_load_n(&g_per_cpu[cpu].need_resched, __ATOMIC_ACQUIRE) != 0u ||
                __atomic_load_n(&g_tasks[cur_idx].pending_sig_mask, __ATOMIC_ACQUIRE) != 0u ||
                static_cast<TaskState>(__atomic_load_n(
                    reinterpret_cast<const uint8_t*>(&g_tasks[cur_idx].state), __ATOMIC_ACQUIRE)) != TaskState::kRunnable ||
                __atomic_load_n(&g_tasks[cur_idx].stopped, __ATOMIC_ACQUIRE)) {
                fast_ok = false;
            }
            if constexpr (ready_mask_lock_free) {
                if (__atomic_load_n(&g_ready_services, __ATOMIC_ACQUIRE) != 0u) fast_ok = false;
            }
            if (__atomic_load_n(&g_woken_count, __ATOMIC_ACQUIRE) != 0u || !g_tasks[cur_idx].computes) fast_ok = false;
        }
    } else if (!idle) {
        fast_ok = false;
    }
    if (fast_ok) {
        return; // Lock-free timer tick fast path: no g_kern_lock contention!
    }

    KernLockGuard guard;
    kcons_kick_locked();
    clock_work(!idle);
    for (uint32_t i : tasks_in(TaskState::kRunnable)) if (waits_beside_idle(g_tasks[i])) kick_idle_cpu_for(i);
    if (idle) return; // the idle loop looks at the run queue
    const size_t locked_cur = g_per_cpu[cpu].current_idx;
    if (locked_cur < g_task_count) deliver_pending_signal(g_tasks[locked_cur]);
    const auto goes_first = [&](const Task& t) {
        const Task& cur = g_tasks[locked_cur];
        if (cur.rt_prio != 0) return t.rt_prio != 0 && outranks(t, cur);
        return t.is_server || t.nice <= cur.nice || t.rt_prio != 0;
    };
    bool need_preempt = (locked_cur >= g_task_count ||
                         (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u && cpu != g_boot->boot_cpu_id) ||
                         !g_tasks[locked_cur].runnable() ||
                         g_tasks[locked_cur].time_slice == 0 ||
                         (makes_way(g_tasks[locked_cur]) && pick_woken(cpu, locked_cur, goes_first) != kNoTask));
    if (tick && locked_cur < g_task_count) g_tasks[locked_cur].computes = true;
    if (!need_preempt && __atomic_load_n(&g_rq_total, __ATOMIC_RELAXED) != 0u) {
        const uint32_t cur_level = sched_level_of(g_tasks[locked_cur]);
        const uint64_t higher_mask = cur_level > 0u ? ((1ULL << cur_level) - 1u) : 0ULL;
        for (uint32_t c = g_online_cpus.next(0); higher_mask != 0 && !need_preempt && c != kern::CpuSet::kNone;
             c = g_online_cpus.next(c + 1u)) {
            uint64_t levels = g_per_cpu[c].rq_levels & higher_mask;
            for (; levels != 0 && !need_preempt; levels &= levels - 1u) {
                const uint32_t level = static_cast<uint32_t>(__builtin_ctzll(levels));
                for (uint32_t idx1 = g_per_cpu[c].rq_lists[level].head; idx1 != 0; idx1 = g_tasks[idx1 - 1u].rq_next) {
                    if (task_eligible_for_cpu(idx1 - 1u, cpu)) {
                        need_preempt = true;
                        break;
                    }
                }
            }
        }
    }
    if (!need_preempt && g_tasks[locked_cur].rt_prio == 0) {
        need_preempt = any_ready_service([&](const ServiceEndpoint& svc) {
            return svc.owner_task_idx != locked_cur && task_eligible_for_cpu(svc.owner_task_idx, cpu);
        });
    }
    if (need_preempt) {
        schedule_next();
    }
}

// The copies of the fast path look up their page themselves. Where whoever unmaps it does not wait for this CPU
// (kTlbBroadcast), only the lock of the address space keeps the page. Taken without g_kern_lock, so never held while taking that.
class FastCopyLock {
public:
    explicit FastCopyLock(kern::SpinLock& mm_lock) : lock_(mm_lock) {}
    ~FastCopyLock() { drop(); }
    bool try_take() { return !kTlbBroadcast || (held_ = lock_.try_lock()); }
    void take() { if (kTlbBroadcast) lock_.lock(), held_ = true; }
    void drop() { if (held_) held_ = false, lock_.unlock(); }

private:
    kern::SpinLock& lock_;
    bool held_ = false;
};

// Lock-free fast path for pure/uncontended syscalls (supports multi-SQE fast batches without g_kern_lock):
// kNop, kGetId, kClockRead, kClockRealtime, kSetTls, uncontended kYield, uncontended kFutexWake,
// and non-blocking kFutexWait (value already changed).
// Falls back to g_kern_lock on any edge case (fault, pending signal, stepping, resched, slow opcode, or contended futex).
static bool try_fast_ring_enter(hal::CpuId cpu, hal::VirtAddr ring_va, intptr_t& out_ret) {
    if (!g_hal || !g_boot || !g_hal->copy_from_user || !g_hal->copy_to_user) return false;
    if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u) return false;
    PerCpu& pc = g_per_cpu[cpu];
    if (__atomic_load_n(&pc.need_resched, __ATOMIC_ACQUIRE) != 0u) return false;
    const size_t idx = __atomic_load_n(&pc.current_idx, __ATOMIC_ACQUIRE);
    if (idx >= kNoTask) return false;
    Task* caller = &g_tasks[idx];
    if (__atomic_load_n(&caller->ending, __ATOMIC_ACQUIRE) || caller->ctx.step || caller->in_signal ||
        __atomic_load_n(&caller->pending_sig_mask, __ATOMIC_ACQUIRE) != 0u ||
        caller->chain_failed || caller->chain_fd_plus1 != 0 || caller->batch_ready) {
        return false;
    }
    if (ring_va < g_boot->user_vbase || ring_va + sizeof(abi::IoRing) < ring_va ||
        ring_va + sizeof(abi::IoRing) > g_boot->user_vbase + g_boot->user_vsize) {
        return false;
    }
    Task& leader = process_of(caller);
    struct RingPinGuard {
        Task* t;
        bool active;
        void release() {
            if (active) {
                __atomic_store_n(&t->ring_pin_busy, 0u, __ATOMIC_RELEASE);
                active = false;
            }
        }
        ~RingPinGuard() { release(); }
    } pin_guard{caller, true};
    __atomic_store_n(&caller->ring_pin_busy, 1u, __ATOMIC_SEQ_CST);
    FastCopyLock copies(leader.mm_lock);
    if (!copies.try_take()) return false;
    const uint32_t ring_gen = __atomic_load_n(&leader.page_changes, __ATOMIC_ACQUIRE);
    abi::IoRing* k_ring = __atomic_load_n(&caller->pinned_ring_ptr, __ATOMIC_ACQUIRE);
    if (k_ring != nullptr) {
        if (__atomic_load_n(&caller->pinned_ring_va, __ATOMIC_ACQUIRE) != ring_va ||
            __atomic_load_n(&leader.page_changes, __ATOMIC_ACQUIRE) != ring_gen) {
            k_ring = nullptr;
        }
    }
    if (k_ring == nullptr) pin_guard.release();
    struct RingHdr {
        uint32_t sq_head, sq_tail, cq_head, cq_tail;
    } hdr{};
    if (k_ring != nullptr) {
        if (k_ring->capacity != abi::kRingCapacity || k_ring->mask != abi::kRingMask) return false;
        hdr.sq_head = k_ring->sq_head;
        hdr.sq_tail = k_ring->sq_tail;
        hdr.cq_head = k_ring->cq_head;
        hdr.cq_tail = k_ring->cq_tail;
    } else if (!g_hal->copy_from_user(&hdr, ring_va, sizeof(hdr))) {
        return false;
    }
    const uint32_t avail = hdr.sq_tail - hdr.sq_head;
    if (avail == 0u || avail > abi::kRingCapacity) return false;

    uint32_t sq_h = hdr.sq_head;
    uint32_t cq_t = hdr.cq_tail;
    uint32_t done = 0;
    bool retry_in_place = false;
    bool need_sched = false;

    while (done < avail && (cq_t - hdr.cq_head) < abi::kRingCapacity) {
        abi::Sqe sqe{};
        if (k_ring != nullptr) {
            sqe = k_ring->sq[sq_h & abi::kRingMask];
        } else {
            const hal::VirtAddr sqe_va = ring_va + offsetof(abi::IoRing, sq) +
                                         static_cast<hal::VirtAddr>((sq_h & abi::kRingMask) * sizeof(abi::Sqe));
            if (!g_hal->copy_from_user(&sqe, sqe_va, sizeof(sqe))) break;
        }
        if (sqe.flags != 0) break;

        int32_t res = 0;
        const auto op = static_cast<abi::OpCode>(sqe.opcode);
        if (op == abi::OpCode::kNop) {
            res = abi::kErrOk;
        } else if (op == abi::OpCode::kGetId) {
            res = static_cast<int32_t>(sqe.op_flags == 0 ? caller->pid : caller->id);
        } else if (op == abi::OpCode::kClock &&
                   (sqe.op_flags == abi::kClockRead || sqe.op_flags == abi::kClockRealtime) &&
                   sqe.addr != 0u && g_hal->timer_now && g_boot->timer_freq_hz != 0) {
            abi::ClockTime ct{};
            if (sqe.op_flags == abi::kClockRealtime) {
                uint64_t rtc = 0; // two words on 32-bit machines, read under the kernel lock
                if constexpr (sizeof(uintptr_t) == 8) rtc = load_rtc_base();
                if (static_cast<int64_t>(rtc) <= 0) break;
                timer_to_timespec(g_hal->timer_now() - g_clock_start, &ct.sec, &ct.nsec);
                ct.sec += rtc;
            } else {
                timer_to_timespec(g_hal->timer_now(), &ct.sec, &ct.nsec);
            }
            if (!g_hal->copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ct, sizeof(ct))) break;
            res = abi::kErrOk;
        } else if (op == abi::OpCode::kSetTls && g_hal->ctx_set_tls) {
            if constexpr (sizeof(hal::Word) == 8) {
                if ((sqe.addr >> 47) != 0u) {
                    res = abi::kErrInval;
                } else {
                    g_hal->ctx_set_tls(&caller->ctx, static_cast<hal::Word>(sqe.addr));
                    res = abi::kErrOk;
                }
            } else {
                g_hal->ctx_set_tls(&caller->ctx, static_cast<hal::Word>(sqe.addr));
                res = abi::kErrOk;
            }
        } else if (op == abi::OpCode::kYield) {
            if (__atomic_load_n(&g_rq_total, __ATOMIC_ACQUIRE) != 0u ||
                __atomic_load_n(&g_woken_count, __ATOMIC_ACQUIRE) != 0u) {
                break;
            }
            res = abi::kErrOk;
        } else if (op == abi::OpCode::kFutexWake) {
            if ((sqe.addr & 3u) != 0u || sqe.addr < g_boot->user_vbase ||
                sqe.addr + sizeof(uint32_t) < sqe.addr ||
                sqe.addr + sizeof(uint32_t) > g_boot->user_vbase + g_boot->user_vsize) {
                break;
            }
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            if (__atomic_load_n(&g_futex_waiter_count, __ATOMIC_SEQ_CST) != 0u) break;
            res = 0;
        } else if (op == abi::OpCode::kFutexWait) {
            if ((sqe.addr & 3u) != 0u || sqe.addr < g_boot->user_vbase ||
                sqe.addr + sizeof(uint32_t) < sqe.addr ||
                sqe.addr + sizeof(uint32_t) > g_boot->user_vbase + g_boot->user_vsize) {
                break;
            }
            uint32_t cur_val = 0;
            if (!g_hal->copy_from_user(&cur_val, static_cast<hal::VirtAddr>(sqe.addr), sizeof(cur_val))) break;
            if (cur_val == sqe.op_flags) break; // must block -> fall back to g_kern_lock
            res = abi::kErrOk;
        } else if (op == abi::OpCode::kVm) {
            // Running the guest may take g_kern_lock, and siblings that unmap wait for the pin.
            pin_guard.release();
            k_ring = nullptr;
            copies.drop();
            const int vrc = try_fast_vm_sqe(cpu, caller, sqe, res, need_sched);
            copies.take();
            if (vrc == 0) break;
            if (vrc == 2) {
                if (sqe.opcode < kPerfOpMax) __atomic_fetch_add(&g_perf_opcodes[sqe.opcode], 1u, __ATOMIC_RELAXED);
                retry_in_place = true;
                break;
            }
        } else {
            break;
        }

        const abi::Cqe cqe{.user_data = sqe.user_data, .result = res, .flags = 0};
        if (k_ring != nullptr) {
            k_ring->cq[cq_t & abi::kRingMask] = cqe;
        } else {
            const hal::VirtAddr cqe_va = ring_va + offsetof(abi::IoRing, cq) +
                                         static_cast<hal::VirtAddr>((cq_t & abi::kRingMask) * sizeof(abi::Cqe));
            if (!g_hal->copy_to_user(cqe_va, &cqe, sizeof(cqe))) {
                if (op != abi::OpCode::kVm) break;
                // It has run already: the kernel's copy brings the page in.
                copies.drop();
                {
                    KernLockGuard guard;
                    (void)copy_to_user(cqe_va, &cqe, sizeof(cqe));
                }
                copies.take();
            }
        }
        ++sq_h;
        ++cq_t;
        ++done;
        if (sqe.opcode < kPerfOpMax) __atomic_fetch_add(&g_perf_opcodes[sqe.opcode], 1u, __ATOMIC_RELAXED);
        if (need_sched) break;
    }

    if (done == 0u && !retry_in_place) return false;
    if (done > 0u) {
        if (k_ring != nullptr) {
            k_ring->sq_head = sq_h;
            k_ring->cq_tail = cq_t;
        } else if (!g_hal->copy_to_user(ring_va + offsetof(abi::IoRing, sq_head), &sq_h, sizeof(sq_h)) ||
                   !g_hal->copy_to_user(ring_va + offsetof(abi::IoRing, cq_tail), &cq_t, sizeof(cq_t))) {
            // The entries have run: the slow path must not run them again.
            copies.drop();
            KernLockGuard guard;
            (void)copy_to_user(ring_va + offsetof(abi::IoRing, sq_head), &sq_h, sizeof(sq_h));
            (void)copy_to_user(ring_va + offsetof(abi::IoRing, cq_tail), &cq_t, sizeof(cq_t));
        }
    }
    pin_guard.release();
    copies.drop();
    ++pc.syscalls;
    ++caller->syscalls;
    __atomic_fetch_add(&g_perf_syscalls, 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&g_fast_syscalls, done + (retry_in_place ? 1u : 0u), __ATOMIC_RELAXED);
    if (g_hal->ctx_set_retval) g_hal->ctx_set_retval(&caller->ctx, static_cast<intptr_t>(done));
    if (need_sched || __atomic_load_n(&pc.need_resched, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&caller->pending_sig_mask, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&caller->ending, __ATOMIC_ACQUIRE)) {
        KernLockGuard guard;
        const size_t caller_idx = pc.current_idx;
        const uint32_t switches = pc.switches;
        if (need_sched || !caller->runnable() || __atomic_load_n(&pc.need_resched, __ATOMIC_ACQUIRE) != 0u ||
            caller->ending || (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u && cpu != g_boot->boot_cpu_id)) {
            if (caller->pending_sig_mask != 0u && takes_signals(*caller)) deliver_pending_signal(*caller);
            schedule_next();
        } else if (caller->pending_sig_mask != 0u && takes_signals(*caller)) {
            deliver_pending_signal(*caller);
            if (!caller->runnable()) schedule_next();
        }
        if (pc.switches != switches && pc.current_idx == caller_idx && g_hal->ctx_get_retval) {
            out_ret = static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            return true;
        }
        if (caller->in_signal && g_hal->ctx_get_retval) {
            out_ret = static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            return true;
        }
    }
    out_ret = static_cast<intptr_t>(done);
    return true;
}

intptr_t on_syscall(hal::Word num, hal::Word arg0, hal::Word /*arg1*/, hal::Word /*arg2*/) {
    if (num == static_cast<hal::Word>(abi::Syscall::kRingEnter)) {
        intptr_t fast_ret = 0;
        if (try_fast_ring_enter(current_cpu(), static_cast<hal::VirtAddr>(arg0), fast_ret)) return fast_ret;
        KernLockGuard guard;
        const hal::CpuId cpu = current_cpu();
        ++g_per_cpu[cpu].syscalls;
        Task* caller = current_task();
        if (!caller) return abi::kErrInval;
        const size_t caller_idx = g_per_cpu[cpu].current_idx;
        const auto switches = g_per_cpu[cpu].switches;
        // The idle scheduler drops the lock. Another CPU may reap the
        // caller and reuse its slot, or run it through a different syscall.
        // HALs compare frame pointers, so preserve the new frame's return
        // register even if the slot address happens to match.
        auto resume_result = [&](intptr_t result) {
            if (g_per_cpu[cpu].switches != switches && g_per_cpu[cpu].current_idx == caller_idx)
                return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            return result;
        };
        // A remote signal may have terminated the caller while this CPU
        // was entering the kernel, before the reschedule IPI arrived.
        if (caller->ending) {
            schedule_next();
            return resume_result(0);
        }
        if (caller->ctx.step) { // the call is the stepped instruction: the task stops once it is done or waits
            set_step(*caller, false);
            (void)debug_report(*caller, abi::kDebugStepped, 0, 0);
        }
        const bool in_signal = caller->in_signal;
        RingResched resched = RingResched::kNone;
        caller->ring_result_due = true;
        const intptr_t result = handle_ring_enter(static_cast<hal::VirtAddr>(arg0), resched);
        caller->ring_result_due = false;
        // The one place for the result, before anything switches away; a signal handler entered by the call saved its context.
        if (g_hal->ctx_set_retval) {
            const bool entered_sig = !in_signal && caller->in_signal;
            g_hal->ctx_set_retval(entered_sig ? &caller->saved_sig_ctx : &caller->ctx, result);
            if (entered_sig && g_hal->ctx_to_sigmcontext) {
                const hal::VirtAddr uctx_va = get_sig_uctx_va(caller->slot);
                if (uctx_va != 0) {
                    abi::SigMContext mctx{};
                    g_hal->ctx_to_sigmcontext(&caller->saved_sig_ctx, &mctx);
                    (void)copy_to_user(uctx_va + offsetof(abi::SigUContext, uc_mcontext), &mctx, sizeof(mctx));
                }
            }
        }
        if (resched != RingResched::kNone) {
            if (resched == RingResched::kSignalThenSwitch) deliver_pending_signal(*caller); // it ends the wait of the call
            schedule_next();
        }
        if (g_per_cpu[cpu].switches == switches && g_per_cpu[cpu].current_idx == caller_idx) {
            if (__atomic_load_n(&g_s3_quiesce, __ATOMIC_ACQUIRE) != 0u && cpu != g_boot->boot_cpu_id) {
                schedule_next();
                return resume_result(result);
            }
            if (g_place_due && caller->runnable()) hold_ready_task(*caller, g_per_cpu[cpu], cpu);
            if (!caller->runnable()) {
                // A signal that came while the call was entered ends the wait like a later one.
                deliver_pending_signal(*caller);
                if (!caller->runnable()) {
                    schedule_next();
                    return resume_result(result);
                }
                if (caller->in_signal && g_hal->ctx_get_retval) return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
                return resume_result(result);
            }
            if (!in_signal && caller->in_signal && g_hal->ctx_get_retval) return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
            if (caller->pending_sig_mask != 0 && takes_signals(*caller)) {
                deliver_pending_signal(*caller);
                // SIGTSTP only sets the stopped flag, so test runnable() rather than the state.
                if (!caller->runnable()) {
                    schedule_next();
                } else if (caller->in_signal && g_hal->ctx_get_retval) {
                    return static_cast<intptr_t>(g_hal->ctx_get_retval(&caller->ctx));
                }
            }
        }
        return resume_result(result);
    }
    return abi::kErrNotImpl;
}

bool ensure_bsp_for_sleep(Task* caller, bool* should_resched) {
    const hal::CpuId bsp = g_boot->boot_cpu_id;
    const hal::CpuId here = current_cpu();
    if (here != bsp) {
        if (g_s3_saved_aff_slot == kNoTask) {
            g_s3_saved_aff_slot = caller->slot;
            g_s3_saved_aff.assign(affinity(*caller));
            affinity(*caller).reset();
            affinity(*caller).set(bsp);
        }
        kick_cpu(bsp);
        *should_resched = true;
        return false;
    }
    if (g_s3_saved_aff_slot == caller->slot) {
        affinity(*caller).assign(g_s3_saved_aff);
        g_s3_saved_aff_slot = kNoTask;
    }
    return true;
}

uint32_t park_aps_for_sleep() {
    const hal::CpuId bsp = g_boot->boot_cpu_id;
    uint32_t expected_aps = 0;
    for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
        if (c != bsp && __atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) != 0u) ++expected_aps;
    }
    auto kick_active_vcpus = []() -> bool {
        bool any = false;
        for (size_t i = 1; i < g_vms.size(); ++i) {
            VmObject& vm = g_vms[i];
            if (vm.refs == 0 || !vm.hal) continue;
            for (uint32_t vi = 0; vi < vm.vcpu_count; ++vi) {
                VcpuObject& v = vm.vcpus[vi];
                const uint32_t vcpu_cpu = __atomic_load_n(&v.cpu, __ATOMIC_SEQ_CST);
                if (!__atomic_load_n(&v.running, __ATOMIC_ACQUIRE) && vcpu_cpu == 0u) continue;
                any = true;
                __atomic_store_n(&v.kicked, true, __ATOMIC_RELEASE);
                if (vcpu_cpu != 0u && g_hal->ipi_send) g_hal->ipi_send(vcpu_cpu - 1u);
            }
        }
        return any;
    };

    // Phase 1: Soft-park all APs while keeping them alive to answer TLB shootdowns,
    // CPU register requests, and mailbox messages until every active vm_run() vCPU
    // and in-flight syscall has drained cleanly.
    __atomic_store_n(&g_s3_soft_parked_aps, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_s3_parked_aps, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_s3_quiesce, 1u, __ATOMIC_RELEASE);
    bool vcpus_busy = kick_active_vcpus();
    if (expected_aps > 0u || vcpus_busy) {
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            if (c != bsp && __atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) != 0u) kick_cpu(c);
        }
        uint32_t spins = 0;
        for (;;) {
            const bool aps_done = __atomic_load_n(&g_s3_soft_parked_aps, __ATOMIC_ACQUIRE) >= expected_aps;
            if (aps_done) {
                vcpus_busy = kick_active_vcpus();
                if (!vcpus_busy) break;
            }
            kern_lock_release();
            for (uint32_t inner = 0; inner < 1024u; ++inner) {
                service_pending_tlb_shootdown(bsp);
                service_cpu_reg_request(bsp);
                service_mailbox(bsp);
                kern::cpu_relax();
                if (__atomic_load_n(&g_s3_soft_parked_aps, __ATOMIC_ACQUIRE) >= expected_aps && !vcpus_busy) break;
            }
            kern_lock_acquire();
            if (++spins >= 2000u) {
                spins = 0;
                vcpus_busy = kick_active_vcpus();
                for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
                    if (c != bsp && __atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) != 0u) kick_cpu(c);
                }
            }
        }
    }

    // Phase 2: All APs are softly parked and no vCPUs are active; transition APs to halt.
    if (expected_aps > 0u) {
        __atomic_store_n(&g_s3_parked_aps, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&g_s3_quiesce, 2u, __ATOMIC_RELEASE);
        kern_lock_release();
        while (__atomic_load_n(&g_s3_parked_aps, __ATOMIC_ACQUIRE) < expected_aps) {
            service_pending_tlb_shootdown(bsp);
            service_cpu_reg_request(bsp);
            service_mailbox(bsp);
            kern::cpu_relax();
        }
        kern_lock_acquire();
    }
    return expected_aps;
}

void unpark_aps_after_sleep(bool resumed) {
    const hal::CpuId bsp = g_boot->boot_cpu_id;
    __atomic_store_n(&g_s3_quiesce, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_s3_soft_parked_aps, 0u, __ATOMIC_RELEASE);

    // Wait briefly for HAL-restarted APs to reach secondary_kernel_main and mark themselves online.
    // Any AP that remained halted (e.g. early suspend_s3 failure or failed bringup) must be removed
    // from g_online_cpus so subsequent TLB shootdowns and scheduling never deadlock on it.
    auto all_online = [&]() -> bool {
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            if (c != bsp && __atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) == 0u) return false;
        }
        return true;
    };
    if (!all_online()) {
        const bool has_timer = g_hal && g_hal->timer_now && g_boot && g_boot->timer_freq_hz != 0;
        const uint64_t deadline = has_timer ? (g_hal->timer_now() + g_boot->timer_freq_hz / 20u) : 0u;
        for (uint32_t spin = 0; spin < 5000000u && !all_online(); ++spin) {
            if (has_timer && g_hal->timer_now() >= deadline) break;
            kern::cpu_relax();
        }
    }

    uint32_t offlined_count = 0;
    for (uint32_t c = 0; c < g_cpu_limit; ++c) {
        if (c == bsp || !g_online_cpus.test(c)) continue;
        if (__atomic_load_n(&g_per_cpu[c].online, __ATOMIC_ACQUIRE) != 0u) continue;
        ++offlined_count;
        g_online_cpus.clear(c);
        g_idle_cpus.clear(c);
        if (g_online_cpu_count > 1u) --g_online_cpu_count;
        release_held(g_per_cpu[c]);
        for (size_t i = 0; i < g_task_count; ++i) {
            Task& tk = g_tasks[i];
            if (tk.state == TaskState::kUnused) continue;
            if (affinity(tk).test(c)) {
                affinity(tk).clear(c);
                if (affinity(tk).next(0) == kern::CpuSet::kNone) affinity(tk).set(bsp);
                update_rt_reservation(tk);
            }
            if (tk.rq_cpu1 == c + 1u) {
                tk.dequeue_ready();
                if (tk.runnable() && tk.running_on_cpu == -1) tk.enqueue_ready(false);
            }
        }
        if (c == g_sec_cpu_id) {
            uint32_t replacement = bsp;
            for (uint32_t o = g_online_cpus.next(0); o != kern::CpuSet::kNone; o = g_online_cpus.next(o + 1u)) {
                if (o != bsp) { replacement = o; break; }
            }
            g_sec_cpu_id = replacement;
            if (replacement == bsp) abi::atomic_store_rel(&g_core1_online, 0u);
        }
    }
    if (offlined_count > 0u) {
        link_smt_siblings();
        klog_fmt_unlocked_kern("[kern] pm: %u AP(s) remained halted after sleep; offlined\n",
                               static_cast<unsigned>(offlined_count));
    }

    start_ticks(bsp);
    if (resumed) {
        pci_refresh_pm_states();
        read_machine_clock();
    }
}

int32_t suspend_system_s3(Task* caller, uint32_t wake_secs, bool* should_resched) {
    if (!kHasSuspend || !g_hal || !g_hal->suspend_s3 || !g_boot) return abi::kErrNotImpl;
    if (g_boot->boot_cpu_id != 0u) return abi::kErrNotImpl;
#if defined(__i386__) || defined(__x86_64__)
    if (g_boot->acpi_pm1a_cnt == 0 || g_boot->acpi_rsdp == 0) return abi::kErrNotImpl;
#endif
    if (!ensure_bsp_for_sleep(caller, should_resched)) return abi::kErrAgain;
    if (current_cpu() != 0u) return abi::kErrNotImpl;

    const uint32_t expected_aps = park_aps_for_sleep();
    klog_fmt_unlocked_kern("[kern] acpi s3: suspending (wake_secs=%u, aps=%u)\n", wake_secs, expected_aps);
    const int32_t rc = g_hal->suspend_s3(wake_secs);
    unpark_aps_after_sleep(rc == 0);
    if (rc == 0) {
        ++g_s3_count;
        klog_fmt_unlocked_kern("[kern] acpi s3: resumed (count=%u)\n", g_s3_count);
    } else {
        klog_fmt_unlocked_kern("[kern] acpi s3: failed (rc=%d)\n", rc);
    }
    return rc == 0 ? abi::kErrOk : abi::kErrNotImpl;
}

} // namespace kern_int
