// Microkernel: Interrupt delegation, masking, and stray/storm detection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

namespace kern_int {


IrqClaim* irq_claim(uint64_t irq, uint32_t slot) {
    if (irq >= g_irq_lines.size()) return nullptr;
    for (IrqClaim& c : g_irq_lines[static_cast<size_t>(irq)].claims) if (c.slot == slot) return &c;
    return nullptr;
}

// Shared lines unmask once every owner serviced its device since the last interrupt, at least those it woke. One
// that did not wait may have nothing to service: lines open without it, but seldom enough to bound an interrupt storm.
void irq_unmask_if_serviced(uint32_t irq) {
    bool outstanding = false, woken = false;
    IrqLine& line = g_irq_lines[irq];
    for (const IrqClaim& c : line.claims) {
        outstanding |= c.pending;
        woken |= c.pending && c.woken;
    }
    const uint64_t grace_end = line.fire_tick + kIrqShareGraceTicks;
    if ((outstanding || line.limited) && g_timer_ticks < grace_end) {
        if (line.early_tick != g_timer_ticks) {
            line.early_tick = g_timer_ticks;
            line.early = 0;
        }
        if ((woken || line.limited || line.early >= kIrqEarlyPerTick) && (line.held || g_held_irqs.push_back(irq))) {
            line.held = true;
            note_timer_deadline(time_of_tick(grace_end));
            return;
        }
        ++line.early;
    }
    (void)irq_open(irq);
}

// Opens the held lines whose grace period is over and returns the end of the next one, 0 without any.
uint64_t irq_release_held() {
    uint64_t next = 0;
    for (size_t i = 0; i < g_held_irqs.size();) {
        const uint32_t irq = g_held_irqs[i];
        const uint64_t grace_end = g_irq_lines[irq].fire_tick + kIrqShareGraceTicks;
        if (g_timer_ticks >= grace_end) {
            g_held_irqs.erase(i);
            g_irq_lines[irq].held = false;
            msi_log_storm(irq, g_irq_lines[irq]);
            irq_unmask_if_serviced(irq);
            continue;
        }
        if (next == 0 || grace_end < next) next = grace_end;
        ++i;
    }
    return next;
}

// Consumes the caller's pending interrupt; true when one was pending.
bool irq_consume(uint32_t irq, uint32_t slot) {
    IrqClaim* c = irq_claim(irq, slot);
    if (!c || !c->pending) return false;
    trace(TraceEvent::IrqConsume, g_tasks[slot].id, 0, irq);
    c->pending = c->woken = false;
    irq_unmask_if_serviced(irq);
    return true;
}

// Consumes what is pending on every line the caller claimed, or only opens the lines it has serviced.
bool irq_consume_any(uint32_t slot) {
    bool any = false;
    for (const uint32_t irq : g_tasks[slot].irqs) any |= irq_consume(irq, slot);
    return any;
}

void irq_unmask_owned(uint32_t slot) {
    for (const uint32_t irq : g_tasks[slot].irqs) irq_unmask_if_serviced(irq);
}

// The first CPU has the devices: where a program does not run on all CPUs, a driver runs there.
static void near_devices(Task* t, bool* should_resched) {
    if (!g_hal->one_cpu_programs || process_of(t).threads != 0) return;
    affinity(*t).assign(g_per_cpu[g_boot->boot_cpu_id].self);
    update_rt_reservation(*t);
    *should_resched |= current_cpu() != g_boot->boot_cpu_id;
}

int32_t handle_irq_claim(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const hal::IrqId irq = sqe.handle;
    if (irq == 0) return abi::kErrInval;
    bool irq_allowed = ((t->caps & abi::kCapSuper) != 0) || task_owns_pci_dev(t->pid, irq);
    if (!irq_allowed && (t->caps & kCapConsole) != 0 &&
        (irq == g_boot->console_irq || irq == 1u || irq == 12u ||
         (g_boot->console_kind == abi::kConsoleBfinUart && irq == g_boot->console_irq + 1u))) { // its transmitter
        irq_allowed = true;
    }
    if (!irq_allowed && (t->caps & kCapBlk) != 0 && irq == g_boot->blk_irq) {
        irq_allowed = true;
    }
    if (!irq_allowed && (t->caps & kCapNet) != 0 && irq == g_boot->net_irq) {
        irq_allowed = true;
    }
    for (uint32_t i = 0; !irq_allowed && i < g_boot->platform_device_count; ++i) {
        const hal::PlatformDevice& dev = g_boot->platform_devices[i];
        const uint32_t cap = platform_cap(dev.kind);
        const uint32_t lines = dev.kind == abi::kPlatformBfinSport ? 2u : 1u; // receive and transmit
        irq_allowed = dev.irq && irq - dev.irq < lines && (t->caps & cap);
    }
    for (uint32_t i = 0; !irq_allowed && i < g_isa_dev_count; ++i) { // floppy controller, serial ports
        const abi::IsaDevice& d = g_isa_devs[i];
        irq_allowed = d.irq == irq && (((t->caps & kCapBlk) != 0 && __builtin_memcmp(d.pnp_id, "PNP0700", 8) == 0) ||
                                       ((t->caps & kCapConsole) != 0 && __builtin_memcmp(d.pnp_id, "PNP050", 6) == 0));
    }
    if (!irq_allowed) {
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            const PciDevice& d = g_pci_devs[i];
            if (d.removed || d.irq != irq) continue;
            if (pci_allowed(d, *t)) {
                irq_allowed = true;
                break;
            }
        }
    }
    if (!irq_allowed) {
        return abi::kErrPerm;
    }
    constexpr hal::IrqId kMaxClaimableIrq = 65535u;
    if (irq > kMaxClaimableIrq) {
        return abi::kErrInval;
    }
    near_devices(t, should_resched);
    if (IrqClaim* c = irq_claim(irq, t->slot)) {
        c->pending = false;
    } else {
        if (!g_irq_lines.reserve(static_cast<size_t>(irq) + 1u) || !t->irqs.reserve(t->irqs.size() + 1u) ||
            !g_irq_lines[irq].claims.push_back(IrqClaim{t->slot, false, false})) return abi::kErrNoMem;
        t->irqs.push_back(irq);
        g_irq_lines[irq].limited = false;
        g_irq_lines[irq].retry_tick = 0;
        g_irq_lines[irq].retry_backoff = 0;
        g_irq_lines[irq].stray = 0;
        g_irq_lines[irq].fires = 0;
        log_driver_without_dma(t->pid, irq);
    }
    return irq_open(irq) ? abi::kErrOk : abi::kErrInval;
}

int32_t handle_irq_poll(Task* t, const abi::Sqe& sqe) {
    const hal::IrqId irq = sqe.handle;
    if (!irq_claim(irq, t->slot)) return abi::kErrPerm;
    return irq_consume(irq, t->slot) ? 1 : 0;
}

int32_t handle_irq_wait(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const hal::IrqId irq = sqe.handle;
    const uint32_t slot = t->slot;
    const bool any = irq == abi::kIrqAny;
    if (!any && !irq_claim(irq, slot)) return abi::kErrPerm;
    ++g_perf_irq_waits;
    if (any ? irq_consume_any(slot) : irq_consume(irq, slot)) {
        ++g_perf_irq_hits;
        t->sleep_until = 0;
        return 1;
    }
    if (sqe.op_flags > 0) {
        if (t->sleep_until != 0 && has_passed(t->sleep_until)) {
            ++g_perf_irq_timeouts;
            t->sleep_until = 0;
            t->blocked_irq = -1;
            return 0;
        }
        if (t->sleep_until == 0) {
            arm_sleep(*t, sqe, sqe.op_flags);
        }
        note_sleep(*t);
    }
    t->set_state(TaskState::kBlocked);
    t->blocked_irq = any ? kBlockedAnyIrq : static_cast<int32_t>(irq);
    if (any) irq_unmask_owned(slot);
    else irq_unmask_if_serviced(irq);
    if (any ? irq_consume_any(slot) : irq_consume(irq, slot)) {
        t->set_state(TaskState::kRunnable);
        t->blocked_irq = -1;
        t->sleep_until = 0;
        return 1;
    }
    *should_resched = true;
    return abi::kErrAgain;
}

void normalize_sqe_state(Task* t, const abi::Sqe& sqe) {
    // A deadline left by a sleep or timed wait the caller did not repeat must not end a later one. A yield may come before the repetition.
    if (t && t->sleep_until != 0 && t->sleep_call != TimedCall::of(sqe) && static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kYield) t->sleep_until = 0;
    if (t && static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kPoll &&
        static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kEventSet) {
        t->poll_until = 0;
        if (!t->in_signal) t->poll_interrupted = false;
    }
    if (t && t->cpu_probe_restore && static_cast<abi::OpCode>(sqe.opcode) != abi::OpCode::kRead) {
        affinity(*t).assign(t->cpu_probe_saved_cpus);
        t->cpu_probe_restore = false;
        update_rt_reservation(*t);
    }
}

int32_t dispatch_sqe(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    ++g_perf_syscalls;
    if (sqe.opcode < kPerfOpMax) __atomic_fetch_add(&g_perf_opcodes[sqe.opcode], 1u, __ATOMIC_RELAXED);
    if (t) ++t->syscalls;
    if (sqe.len > (abi::long_length(static_cast<abi::OpCode>(sqe.opcode)) ? SIZE_MAX : UINT32_MAX)) return abi::kErrInval;
    switch (static_cast<abi::OpCode>(sqe.opcode)) {
        case abi::OpCode::kNop:
            return abi::kErrOk;
        case abi::OpCode::kOpen: {
            int32_t res = handle_open(t, sqe, should_resched);
            if (res == abi::kErrNoEnt && g_ready_services != 0) {
                *should_resched = true;
            }
            return res;
        }
        case abi::OpCode::kOpenAt:
            return handle_open_at(t, sqe, should_resched);
        case abi::OpCode::kUnlink:
            return handle_unlink(t, sqe, should_resched);
        case abi::OpCode::kRename:
        case abi::OpCode::kLink:
            return handle_rename(t, sqe, should_resched);
        case abi::OpCode::kRead:
            return handle_read(t, sqe, should_resched);
        case abi::OpCode::kIsatty:
        case abi::OpCode::kTtyControl:
            return handle_terminal(t, sqe, should_resched);
        case abi::OpCode::kFtruncate:
        case abi::OpCode::kWrite:
            return handle_write(t, sqe, should_resched);
        case abi::OpCode::kClose:
            return handle_close(t, sqe);
        case abi::OpCode::kServe:
            return handle_serve(t, sqe);
        case abi::OpCode::kUnserve:
            return handle_unserve(t, sqe);
        case abi::OpCode::kIpcRecv: {
            int32_t res = handle_ipc_recv(t, sqe);
            if (res == abi::kErrAgain && (sqe.op_flags & abi::kIpcRecvNoWait) == 0) {
                *should_resched = true;
            }
            return res;
        }
        case abi::OpCode::kIpcReply:
            return handle_ipc_reply(t, sqe);
        case abi::OpCode::kDevMap:
            if (const int32_t rc = handle_dev_map(t, sqe); rc != abi::kErrOk || sqe.op_flags != abi::kDevMapPlatform) return rc;
            near_devices(t, should_resched);
            return abi::kErrOk;
        case abi::OpCode::kShmCreate:
            return handle_shm_create(t, sqe);
        case abi::OpCode::kShmMap:
            return handle_shm_map(t, sqe);
        case abi::OpCode::kShmUnmap:
            return handle_shm_unmap(t, sqe);
        case abi::OpCode::kShmCache:
            return handle_shm_cache(t, sqe);
        case abi::OpCode::kShmClone:
            return handle_shm_clone(t, sqe);
        case abi::OpCode::kBind:
            return handle_bind(t, sqe);
        case abi::OpCode::kDmaAlloc:
            return handle_dma_alloc(t, sqe);
        case abi::OpCode::kSpawn:
            return handle_spawn(t, sqe);
        case abi::OpCode::kIrqClaim:
            return handle_irq_claim(t, sqe, should_resched);
        case abi::OpCode::kIrqPoll:
            return handle_irq_poll(t, sqe);
        case abi::OpCode::kIrqWait:
            return handle_irq_wait(t, sqe, should_resched);
        case abi::OpCode::kDropLocks:
            return abi::kErrInval;
        case abi::OpCode::kSwap:
            return handle_swap(t, sqe, should_resched);
        case abi::OpCode::kDmaRing:
            return handle_dma_ring(t, sqe);
        case abi::OpCode::kFileControl:
            return handle_prefix_meta_op(t, sqe, abi::OpCode::kFileControl, should_resched);
        case abi::OpCode::kStat:
            return handle_prefix_meta_op(t, sqe, abi::OpCode::kStat, should_resched);
        case abi::OpCode::kMkdir:
            return handle_prefix_meta_op(t, sqe, abi::OpCode::kMkdir, should_resched);
        case abi::OpCode::kKill:
            return handle_kill(t, sqe);
        case abi::OpCode::kSleep:
            return handle_sleep(t, sqe, should_resched);
        case abi::OpCode::kSleepAbs:
            return handle_sleep_abs(t, sqe, should_resched);
        case abi::OpCode::kRoot:
        case abi::OpCode::kChdir:
            return handle_chdir(t, sqe, should_resched);
        case abi::OpCode::kWait:
            return handle_wait(t, sqe, should_resched);
        case abi::OpCode::kMap:
            return handle_map(t, sqe, should_resched);
        case abi::OpCode::kUnmap:
            return handle_unmap(t, sqe);
        case abi::OpCode::kRemap:
            return handle_remap(t, sqe);
        case abi::OpCode::kAdvise:
            return handle_advise(t, sqe, should_resched);
        case abi::OpCode::kPipe:
            return handle_pipe(t, sqe);
        case abi::OpCode::kSocketPair:
            return handle_socketpair(t, sqe);
        case abi::OpCode::kSetPrio: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            if (sqe.op_flags == 0x7FFFFFFFu) {
                return static_cast<int32_t>(target->nice);
            }
            const int32_t new_nice = static_cast<int32_t>(sqe.op_flags);
            if (new_nice < -20 || new_nice > 19) return abi::kErrInval;
            if (target != t && t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
            if (new_nice < static_cast<int32_t>(target->nice) && t->uid != 0 && (t->caps & kCapSuper) == 0) {
                return abi::kErrPerm;
            }
            target->set_nice(static_cast<int8_t>(new_nice));
            target->time_slice = slice_for(*target);
            return abi::kErrOk;
        }
        case abi::OpCode::kSetSched: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            if constexpr (!kRtClass) {
                if (sqe.op_flags == 0x7FFFFFFFu) return static_cast<int32_t>(target->rt_prio);
                if (sqe.op_flags == 0) return abi::kErrOk;
                return abi::kErrNotImpl;
            } else {
                if (sqe.op_flags == 0x7FFFFFFFu) {
                    return static_cast<int32_t>(target->rt_prio);
                }
                if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
                if (sqe.op_flags > static_cast<uint32_t>(kRtPriLevels)) return abi::kErrInval;
                target->set_rt_prio(static_cast<uint8_t>(sqe.op_flags));
                target->time_slice = slice_for(*target);
                if (target->runnable() && target->running_on_cpu < 0) {
                    g_to_place.set(target->slot);
                    g_place_due = true;
                }
                return abi::kErrOk;
            }
        }
        case abi::OpCode::kUnshare:
            return handle_unshare(t);
        case abi::OpCode::kDup2:
            return handle_dup2(t, sqe);
        case abi::OpCode::kSetAffinity: {
            Task* target = (sqe.handle == 0 || sqe.handle == 0xFFFFFFFFu) ? t : find_task_by_id(sqe.handle);
            if (!target) return abi::kErrNoEnt;
            return handle_affinity(t, *target, sqe, should_resched);
        }
        case abi::OpCode::kPoll:
            return handle_poll(t, sqe, should_resched);
        case abi::OpCode::kEventSet:
            return handle_event_set(t, sqe, should_resched);
        case abi::OpCode::kReady:
            return handle_ready(t, sqe);
        case abi::OpCode::kFileStatus:
            return handle_file_status(t, sqe);
        case abi::OpCode::kFilePosition:
            return handle_file_position(t, sqe, should_resched);
        case abi::OpCode::kYield:
            if (t->rt_prio != 0) t->time_slice = 0;
            *should_resched = true;
            return abi::kErrOk;
        case abi::OpCode::kSignal:
            return handle_signal(t, sqe, should_resched);
        case abi::OpCode::kProtect:
            return handle_protect(t, sqe);
        case abi::OpCode::kThreadSpawn:
            return handle_thread_spawn(t, sqe);
        case abi::OpCode::kThreadExit:
            return handle_thread_exit(t, sqe, should_resched);
        case abi::OpCode::kGetId:
            return static_cast<int32_t>(sqe.op_flags == 0 ? t->pid : t->id);
        case abi::OpCode::kKexec:
#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__)
            return handle_kexec(t, sqe);
#else
            return abi::kErrNotImpl;
#endif
        case abi::OpCode::kCap:
            return handle_cap(t, sqe);
        case abi::OpCode::kVm:
            return handle_vm(t, sqe, should_resched);
        case abi::OpCode::kClock: {
            if (sqe.op_flags == abi::kClockScaleBegin) {
                if ((t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
                trace(TraceEvent::ClockBegin, t->id);
                if (g_hal->clock_rescale) g_hal->clock_rescale(0u, 0u);
                return abi::kErrOk;
            }
            if (sqe.op_flags == abi::kClockScaleEnd) {
                if ((t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
                const uint32_t new_mhz = static_cast<uint32_t>(sqe.aux[0]);
                const uint32_t nom_mhz = static_cast<uint32_t>(sqe.aux[1]);
                if (new_mhz == 0u || nom_mhz == 0u) return abi::kErrInval;
                if (g_hal->clock_rescale) g_hal->clock_rescale(new_mhz, nom_mhz);
                trace(TraceEvent::ClockEnd, t->id, nom_mhz, new_mhz);
                return abi::kErrOk;
            }
            if (sqe.op_flags == abi::kClockRealtime) {
                const abi::ClockTime ct = realtime();
                return sqe.addr && copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ct, sizeof(ct)) ? abi::kErrOk : abi::kErrInval;
            }
            if (sqe.op_flags != abi::kClockRead || sqe.addr == 0u) return abi::kErrInval;
            abi::ClockTime ct{};
            timer_to_timespec(g_hal->timer_now(), &ct.sec, &ct.nsec);
            return copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ct, sizeof(ct)) ? abi::kErrOk : abi::kErrInval;
        }
        case abi::OpCode::kSetTls:
            if constexpr (sizeof(hal::Word) == 8) {
                if ((sqe.addr >> 47) != 0u) return abi::kErrInval;
            }
            if (g_hal->ctx_set_tls) g_hal->ctx_set_tls(&t->ctx, static_cast<hal::Word>(sqe.addr));
            return abi::kErrOk;
        case abi::OpCode::kFutexWait:
            return handle_futex_wait(t, sqe, should_resched);
        case abi::OpCode::kFutexWake:
            return handle_futex_wake(t, sqe);
        case abi::OpCode::kMount:
            return handle_mount(t, sqe);
        case abi::OpCode::kBindMount:
            return handle_bind_mount(t, sqe);
        case abi::OpCode::kUnmount:
            return handle_unmount(t, sqe);
        case abi::OpCode::kUname: {
            static abi::SystemName name{"krnl", "krnl", KRNL_VERSION, KRNL_GIT_REV, {}, "(none)"};
            const auto addr = static_cast<hal::VirtAddr>(sqe.addr);
            if (sqe.op_flags == 0) {
                if (sqe.len != sizeof(name)) return abi::kErrInval;
                for (size_t i = 0; i + 1 < sizeof(name.machine) && g_boot->arch_name[i]; ++i)
                    name.machine[i] = g_boot->arch_name[i];
                return copy_to_user(addr, &name, sizeof(name)) ? abi::kErrOk : abi::kErrInval;
            }
            if (sqe.op_flags != 1 || !sqe.len || sqe.len >= sizeof(name.nodename)) return abi::kErrInval;
            if (t->uid != 0) return abi::kErrPerm;
            char node[sizeof(name.nodename)]{};
            if (!copy_from_user(node, addr, sqe.len)) return abi::kErrInval;
            for (size_t i = 0; i < sqe.len; ++i)
                if (static_cast<unsigned char>(node[i]) <= ' ' || node[i] == 127) return abi::kErrInval;
            __builtin_memcpy(name.nodename, node, sizeof(node));
            return abi::kErrOk;
        }
        case abi::OpCode::kSetUid:
            return handle_set_uid(t, sqe);
        case abi::OpCode::kGroups:
            return handle_groups(t, sqe);
        case abi::OpCode::kUmask: {
            Task& p = process_of(t);
            const uint16_t old = p.umask;
            if (sqe.handle != 0xFFFFFFFFu) p.umask = static_cast<uint16_t>(sqe.handle & 0777u);
            return old;
        }
        case abi::OpCode::kAlarm: {
            if (sqe.op_flags == 0) {
                process_of(t).alarm_at = 0;
            } else {
                process_of(t).alarm_at = time_after_ms(sqe.op_flags);
                note_task_deadline(process_of(t), process_of(t).alarm_at);
            }
            return abi::kErrOk;
        }
        case abi::OpCode::kSigAction: {
            const uint32_t sig = sqe.handle;
            if (sig == 0 || sig > 31 || sig == abi::kSigKill) return abi::kErrInval;
            const hal::VirtAddr h = static_cast<hal::VirtAddr>(sqe.addr);
            if (h > 1 && (h < g_boot->user_vbase || h >= g_boot->user_vbase + g_boot->user_vsize)) {
                return abi::kErrPerm;
            }
            if (sqe.aux[0] != 0) {
                const hal::VirtAddr st = static_cast<hal::VirtAddr>(sqe.aux[0]);
                if (st < g_boot->user_vbase || st > g_boot->user_vbase + g_boot->user_vsize) {
                    return abi::kErrPerm;
                }
                t->sig_stack_top = st;
            }
            if (sqe.aux[1] != 0) {
                const auto slot = static_cast<hal::VirtAddr>(sqe.aux[1]);
                const auto previous = static_cast<hal::VirtAddr>(sqe.aux[2]);
                const auto callback = static_cast<hal::VirtAddr>(sqe.offset);
                hal::VirtAddr old = 0;
                if ((slot & (alignof(hal::VirtAddr) - 1u)) ||
                    !copy_from_user(&old, slot, sizeof(old)) ||
                    (previous != 0 && !copy_to_user(previous, &old, sizeof(old))) ||
                    !copy_to_user(slot, &callback, sizeof(callback))) return abi::kErrPerm;
            }
            process_of(t).sig_handlers[sig] = h;
            return abi::kErrOk;
        }
        case abi::OpCode::kDebug:
            return handle_debug(t, sqe, should_resched);
        case abi::OpCode::kFork:
        case abi::OpCode::kExec:
        case abi::OpCode::kSigReturn:
            return abi::kErrNotImpl;
        case abi::OpCode::kExit:
            *should_resched = true;
            if (!begin_exit(process_of(t), sqe.op_flags)) return abi::kErrOk;
            {
                const Task& p = process_of(t);
                // Many exits at once must not push everything else out of the log.
                constexpr uint32_t kExitLinesPerSecond = 50;
                static uint64_t second = 0;
                static uint32_t exits = 0;
                KlogBuf log;
                if (g_timer_ticks / 100u != second) {
                    if (exits > kExitLinesPerSecond) {
                        log.fmt("[kern] %u more tasks exited\n",
                                static_cast<unsigned>(exits - kExitLinesPerSecond));
                    }
                    second = g_timer_ticks / 100u;
                    exits = 0;
                }
                if (++exits <= kExitLinesPerSecond) {
                    log.fmt("[kern] task #%u exited (code=%u)\n",
                            static_cast<unsigned>(p.id), static_cast<unsigned>(p.exit_code));
                }
                klog_emit_unlocked_kern(log);
            }
            finish_exit(process_of(t));
            return abi::kErrOk;
    }
    return abi::kErrNotImpl;
}

// Finds an interrupt that returns at once although every driver has seen it, as with a wrong route or polarity.
void irq_look_for_stray(uint32_t irq, IrqLine& line) {
    if (line.retry_tick && g_timer_ticks >= line.retry_tick) {
        line.retry_tick = 0;
        line.limited = false;
        line.stray = line.fires = 0;
    }
    if (!line.routed || line.limited || ++line.fires % kIrqLookEvery != 0) return;
    bool unknown;
    const bool quiet = irq_without_source(irq, unknown);
    // On a shared ISA-range INTx line, some functions predate PCI 2.3.
    // Never disable those devices. If no reporting function was active
    // for 1024 interrupts in 60 ms, try the normal rate again after 1 s.
    const bool legacy = unknown && irq < 16 && line.claims.size() > 1 && line.msi == kMsiNone;
    if (!quiet && !legacy) {
        line.stray = 0;
        line.retry_backoff = 0;
        return;
    }
    if (line.stray++ == 0) line.stray_tick = g_timer_ticks;
    if (line.stray < kIrqStrayLooks) return;
    line.stray = 0;
    if (legacy) {
        if (g_timer_ticks - line.stray_tick > 6) {
            line.retry_backoff = 0;
            return;
        }
        line.limited = true;
        const uint32_t delay = line.retry_backoff ? (line.retry_backoff < 800u ? line.retry_backoff * 2u : 800u) : 100u;
        line.retry_backoff = delay;
        line.retry_tick = g_timer_ticks + delay;
        if (!line.legacy_logged)
            kwrite("[kern] irq %u: shared INTx storm, no visible source, %u interrupts sampled in %u ticks, retry in 1 s\n",
                   irq, kIrqLookEvery * kIrqStrayLooks, static_cast<uint32_t>(g_timer_ticks - line.stray_tick));
        line.legacy_logged = true;
        return;
    }
    if (g_timer_ticks - line.stray_tick > kIrqStrayTicks) return;
    line.limited = true;
    kwrite("[kern] irq %u: never ends, now opened every %u ms only\n", irq, static_cast<uint32_t>(kIrqShareGraceTicks * 10u));
}

// An MSI source that keeps firing while no claimant looks is masked and held like a shared line (kern lock held)
void msi_check_storm(uint32_t irq, IrqLine& line) {
    if (line.msi == kMsiNone) return;
    for (const IrqClaim& c : line.claims) {
        if (!c.pending) {
            line.unserviced = 0; // a claimant has looked since the last
            return;
        }
    }
    if (line.msi_tick != g_timer_ticks) {
        line.msi_tick = g_timer_ticks;
        line.unserviced = 0;
    }
    if (++line.unserviced < kIrqMsiStorm) return;
    msi_set_masked(line, true);
    if (line.claims.empty()) return;
    if (!line.held && !g_held_irqs.push_back(irq)) return msi_set_masked(line, false);
    line.msi_storm = line.held = true;
    note_timer_deadline(time_of_tick(line.fire_tick + kIrqShareGraceTicks));
}

// Reports once that a stormy MSI source is still unserviced when its grace period ends
void msi_log_storm(uint32_t irq, IrqLine& line) {
    if (!line.msi_storm || line.msi_logged) return;
    for (const IrqClaim& c : line.claims) if (!c.pending) return;
    line.msi_logged = true;
    kwrite("[kern] irq %u (%02x:%02x.%u): MSI fires without its driver looking, now opened every %u ms only\n", irq,
           line.msi_bus, line.msi_slot, line.msi_func, static_cast<uint32_t>(kIrqShareGraceTicks * 10u));
}

// Marks the interrupt pending for every claimant and wakes those waiting for it; true when one should preempt
bool irq_wake_claims(uint32_t irq, hal::CpuId cpu) {
    const size_t cur = g_per_cpu[cpu].current_idx;
    const bool has_cur = cur < g_task_count;
    bool preempt = false;
    for (IrqClaim& c : g_irq_lines[irq].claims) {
        Task& t = g_tasks[c.slot];
        trace(TraceEvent::IrqPending, t.id, 0, irq, c.pending);
        c.pending = true;
        if (t.state != TaskState::kBlocked || (t.blocked_irq != static_cast<int32_t>(irq) && t.blocked_irq != kBlockedAnyIrq)) continue;
        t.set_state(TaskState::kRunnable);
        c.woken = true;
        t.blocked_irq = -1;
        t.blocked_svc_idx = -1;
        t.sleep_until = 0;
        if (has_cur && task_eligible_for_cpu(c.slot, cpu) && pick_idle_cpu(t) == kern::CpuSet::kNone) {
            if (g_tasks[cur].rt_prio != 0) {
                if (t.rt_prio != 0 && outranks(t, g_tasks[cur])) preempt = true;
            } else if (makes_way(g_tasks[cur]) || t.rt_prio != 0) {
                preempt = true;
            }
        }
        kick_idle_cpu_for(c.slot);
    }
    return preempt;
}

void on_irq(hal::IrqId irq) {
    random_event(irq);
    KernLockGuard guard;
    if (irq >= g_irq_lines.size()) return;
    IrqLine& line = g_irq_lines[irq];
    line.fire_tick = g_timer_ticks;
    const bool ring = dma_ring_irq(irq);
    if (!ring) {
        irq_look_for_stray(irq, line);
        msi_check_storm(irq, line);
    }
    const hal::CpuId cpu = current_cpu();
    const bool preempt = irq_wake_claims(irq, cpu);
    if (ring) (void)irq_open(irq); // the kernel has serviced it
    const bool idle = __atomic_load_n(&g_per_cpu[cpu].idle, __ATOMIC_ACQUIRE) != 0u;
    if (preempt && !idle) schedule_next();
}

} // namespace kern_int
