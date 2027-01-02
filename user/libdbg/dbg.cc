// Debugger's side of kDebug: controls, reads and changes another process
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libdbg/dbg.h"
#include "common/ring_client.h"
#include "libdbg/insn.h"

namespace dbg {

int32_t Process::call(abi::DebugOp op, uint32_t id, const void* buf, size_t len, uint64_t offset, uint64_t aux0, uint64_t aux1) {
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDebug, id, reinterpret_cast<uintptr_t>(buf), static_cast<uint32_t>(len),
                                 static_cast<uint32_t>(op), 0);
    sqe.offset = offset;
    sqe.aux[0] = aux0;
    sqe.aux[1] = aux1;
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(ring_, sqe);
    return r;
}

int32_t Process::wait(abi::DebugEvent& ev, uint32_t ms) { return call(abi::DebugOp::kWait, pid_, &ev, 0, 0, ms); }

int32_t Process::info(abi::DebugInfo& out, usr::Vec<abi::DebugThread>* threads) {
    int32_t n = call(abi::DebugOp::kInfo, pid_, &out);
    while (threads && n >= 0) {
        const auto room = static_cast<size_t>(n);
        if (!threads->resize(room)) return abi::kErrNoMem;
        n = call(abi::DebugOp::kInfo, pid_, &out, 0, 0, reinterpret_cast<uintptr_t>(threads->data()), room);
        if (n < 0 || static_cast<size_t>(n) > room) continue; // more threads by now
        threads->resize(static_cast<size_t>(n));
        break;
    }
    return n;
}

int32_t Process::regs(uint32_t tid, usr::Vec<abi::DebugReg>& out) {
    const int32_t n = call(abi::DebugOp::kRegs, tid);
    if (n < 0) return n;
    if (!out.resize(static_cast<size_t>(n))) return abi::kErrNoMem;
    return call(abi::DebugOp::kRegs, tid, out.data(), out.size());
}

int32_t Process::set_reg(uint32_t tid, uint32_t index, uint64_t value) {
    return call(abi::DebugOp::kSetReg, tid, nullptr, index, value);
}

int32_t Process::set_pc(uint32_t tid, uint64_t value) {
    usr::Vec<abi::DebugReg> r;
    int32_t rc = regs(tid, r);
    if (rc < 0) return rc;
    const int32_t pc = find_reg(r, abi::kDebugRegPc), npc = find_reg(r, "npc"); // SPARC
    if (pc < 0) return abi::kErrNotImpl;
    rc = set_reg(tid, static_cast<uint32_t>(pc), value);
    if (rc == 0 && npc >= 0) rc = set_reg(tid, static_cast<uint32_t>(npc), value + 4u);
    return rc;
}

int32_t Process::enter(uint32_t tid, uint64_t function) {
#if defined(__hppa__) && defined(__LP64__)
    // PA-RISC 2.0 ELF64 function pointers address a 32-byte OPD {0, 0, code, gp}.
    uint64_t opd[4]{};
    if (read(function, opd, sizeof(opd)) == sizeof(opd) && opd[2] != 0) {
        usr::Vec<abi::DebugReg> r;
        if (const int32_t rc = regs(tid, r); rc < 0) return rc;
        if (const int32_t dp = find_reg(r, "dp"); dp >= 0) {
            if (const int32_t rc = set_reg(tid, static_cast<uint32_t>(dp), opd[3]); rc < 0) return rc;
        }
        function = opd[2];
    }
#elif defined(__powerpc64__) || defined(__alpha__)
#if defined(__alpha__)
    constexpr const char* kEntry = "pv"; // a function finds its GP with it
#else
    constexpr const char* kEntry = "r12"; // a function finds its TOC with it
#endif
    usr::Vec<abi::DebugReg> r;
    if (const int32_t rc = regs(tid, r); rc < 0) return rc;
    if (const int32_t rc = set_reg(tid, static_cast<uint32_t>(find_reg(r, kEntry)), function); rc < 0) return rc;
#endif
    return set_pc(tid, function);
}

size_t Process::read(uint64_t addr, void* buf, size_t len) {
    size_t done = 0;
    while (done < len) {
        const int32_t n = call(abi::DebugOp::kRead, pid_, static_cast<uint8_t*>(buf) + done, len - done, addr + done);
        if (n <= 0) break;
        done += static_cast<size_t>(n);
    }
    return done;
}

size_t Process::write(uint64_t addr, const void* buf, size_t len) {
    size_t done = 0;
    while (done < len) {
        const int32_t n = call(abi::DebugOp::kWrite, pid_, static_cast<const uint8_t*>(buf) + done, len - done, addr + done);
        if (n <= 0) break;
        done += static_cast<size_t>(n);
    }
    return done;
}

int32_t Process::maps(usr::Vec<abi::DebugMap>& out) {
    const int32_t n = call(abi::DebugOp::kMaps, pid_);
    if (n < 0) return n;
    if (!out.resize(static_cast<size_t>(n))) return abi::kErrNoMem;
    if (n == 0) return 0;
    return call(abi::DebugOp::kMaps, pid_, out.data(), out.size());
}

int32_t Process::set_watch(uint32_t slot, uint64_t addr, uint32_t len, uint32_t kind) {
    return call(abi::DebugOp::kWatch, pid_, nullptr, len, addr, slot, kind);
}

size_t Session::index_of(uint64_t addr) const {
    size_t i = 0;
    while (i < breaks_.size() && breaks_[i].addr != addr) ++i;
    return i;
}

bool Session::insert(uint64_t addr) {
    Break b{addr, {}};
    if (memory(addr, b.old, sizeof(kBreak)) != sizeof(kBreak) || !breaks_.push(b)) return false;
    if (Process::write(addr, kBreak, sizeof(kBreak)) == sizeof(kBreak)) return true;
    breaks_.pop();
    return false;
}

void Session::remove_at(size_t i) {
    (void)Process::write(breaks_[i].addr, breaks_[i].old, sizeof(kBreak));
    breaks_[i] = breaks_.back();
    breaks_.pop();
}

void Session::restore(Process& in) {
    for (const Break& b : breaks_) (void)in.write(b.addr, b.old, sizeof(kBreak));
}

int32_t Session::set_break(uint64_t addr) {
    if (has_break(addr)) return abi::kErrExists;
    if (addr % kInsnAlign != 0) return abi::kErrInval;
#if defined(__mips__) || defined(__i860__)
    // In a delay slot the CPU reports the branch, and cannot continue in between.
    uint8_t before[4];
    constexpr uint64_t kNoRegs[32]{};
    if (memory(addr - 4u, before, sizeof(before)) == sizeof(before) && decode(addr - 4u, before, kNoRegs).next != addr) return abi::kErrInval;
#endif
    return insert(addr) ? abi::kErrOk : abi::kErrPerm;
}

int32_t Session::clear_break(uint64_t addr) {
    const size_t i = index_of(addr);
    if (i == breaks_.size()) return abi::kErrNoEnt;
    remove_at(i);
    return abi::kErrOk;
}

size_t Session::memory(uint64_t addr, void* buf, size_t len) {
    const size_t n = Process::read(addr, buf, len);
    for (const Break& b : breaks_)
        for (size_t i = 0; i < sizeof(kBreak); ++i)
            if (b.addr + i >= addr && b.addr + i - addr < n) static_cast<uint8_t*>(buf)[b.addr + i - addr] = b.old[i];
    return n;
}

size_t Session::set_memory(uint64_t addr, const void* buf, size_t len) {
    const size_t n = Process::write(addr, buf, len);
    for (Break& b : breaks_) {
        bool hit = false;
        for (size_t i = 0; i < sizeof(kBreak); ++i) {
            if (b.addr + i < addr || b.addr + i - addr >= n) continue;
            b.old[i] = static_cast<const uint8_t*>(buf)[b.addr + i - addr];
            hit = true;
        }
        if (hit) (void)Process::write(b.addr, kBreak, sizeof(kBreak));
    }
    return n;
}

// Remembers where a thread stands for the user, so that resume() does not report the place again.
void Session::reported(const abi::DebugEvent& ev) {
    if (ev.kind == abi::kDebugExit || ev.kind == abi::kDebugExec) {
        breaks_.clear(); // with the memory they were in
        at_.clear();
        last_ = 0;
        return;
    }
    last_ = ev.tid;
    for (At& a : at_) {
        if (a.tid != ev.tid) continue;
        a.pc = ev.pc;
        return;
    }
    at_.push({ev.tid, ev.pc});
}

// All events there are, after waiting for the first one.
bool Session::take_events(uint32_t ms, int32_t& rc) {
    abi::DebugEvent ev{};
    rc = call(abi::DebugOp::kWait, 0, &ev, 0, 0, ms);
    while (rc == 0) {
        if (!events_.push(ev)) return !(rc = abi::kErrNoMem);
        if (call(abi::DebugOp::kWait, 0, &ev, abi::kDebugNoWait) != 0) return true;
    }
    return false;
}

int32_t Session::next(abi::DebugEvent& ev, uint32_t ms) {
    int32_t rc = 0;
    for (;;) {
        if (events_.empty() && !take_events(ms, rc)) return rc;
        ev = events_[0];
        for (size_t i = 1; i < events_.size(); ++i) events_[i - 1] = events_[i];
        events_.pop();
        if (ev.pid == pid()) {
            reported(ev);
            return 0;
        }
        if (ev.kind != abi::kDebugFork || ev.code != pid()) return 0;
        Process child(ring_, ev.pid);
        restore(child);
        child.detach();
    }
}

bool Session::program_break(uint64_t pc) {
    uint8_t code[4]{};
    return !has_break(pc) && memory(pc, code, sizeof(code)) >= sizeof(kBreak) && break_length(code) != 0;
}

// Where the thread can be after its next instruction, if the CPU cannot tell. The steps between a load-reserved and
// its store-conditional would cancel the reservation again and again, so these count as one.
bool Session::plan(uint32_t tid, uint64_t pc, usr::Vec<uint64_t>& stops) {
    uint64_t numbers[33]{};
#if defined(__riscv) || defined(__mips__) || defined(__sparc__) || defined(__arm__) || defined(__i860__) || defined(__alpha__) || \
    defined(__hppa__)
    usr::Vec<abi::DebugReg> r;
    if (regs(tid, r) < 0) return false;
#if defined(__riscv)
    static constexpr const char* kNames[] = {"", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1", "a0", "a1", "a2", "a3", "a4", "a5",
                                             "a6", "a7", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11", "t3", "t4", "t5", "t6"};
#elif defined(__mips__) && !defined(__mips64)
    static constexpr const char* kNames[] = {"", "at", "v0", "v1", "a0", "a1", "a2", "a3", "t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7",
                                             "s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7", "t8", "t9", "k0", "k1", "gp", "sp", "s8", "ra"};
#elif defined(__mips__)
    static constexpr const char* kNames[] = {"", "at", "v0", "v1", "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "t0", "t1", "t2", "t3",
                                             "s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7", "t8", "t9", "k0", "k1", "gp", "sp", "s8", "ra"};
#elif defined(__alpha__)
    static constexpr const char* kNames[] = {"v0", "t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7", "s0", "s1", "s2", "s3", "s4", "s5", "fp",
                                             "a0", "a1", "a2", "a3", "a4", "a5", "t8", "t9", "t10", "t11", "ra", "pv", "at", "gp", "sp"};
#elif defined(__i860__)
    static constexpr const char* kNames[] = {"", "r1", "sp", "fp", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "r13", "r14", "r15",
                                             "r16", "r17", "r18", "r19", "r20", "r21", "r22", "r23", "r24", "r25", "r26", "r27", "r28", "r29", "r30", "r31"};
#elif defined(__hppa__)
    static constexpr const char* kNames[] = {"npc", "r1", "rp", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "r13", "r14", "r15",
                                             "r16", "r17", "r18", "r19", "r20", "r21", "r22", "r23", "r24", "r25", "r26", "dp", "r28", "r29", "sp", "r31", "ipsw"};
#elif defined(__arm__)
    static constexpr const char* kNames[] = {"r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "fp", "r12", "sp", "lr", "pc", "cpsr"};
#else
    static constexpr const char* kNames[] = {"npc"};
#endif
    for (size_t i = 0; i < sizeof(kNames) / sizeof(kNames[0]); ++i)
        if (const int32_t at = find_reg(r, kNames[i]); at >= 0) numbers[i] = r[static_cast<size_t>(at)].value;
#else
    (void)tid;
#endif
    auto flow = [&](uint64_t at) {
        uint8_t code[4]{};
        (void)memory(at, code, sizeof(code));
        Flow f = decode(at, code, numbers);
        uint32_t word = 0;
        if (f.target_at && memory(f.target_at, &word, sizeof(word)) == sizeof(word)) f.target = word & ~1u;
        return f;
    };
    const Flow f = flow(pc);
#if defined(__i860__)
    // A trap inside a lock sequence restarts it: stop behind every unlock that the paths from here reach.
    if (f.locks) {
        constexpr int kLockLimit = 32;
        usr::Vec<uint64_t> paths;
        if (!paths.push(f.next)) return false;
        for (size_t p = 0; p < paths.size() && p < kLockLimit; ++p) {
            uint64_t at = paths[p];
            for (int i = 0; i < kLockLimit && at != 0; ++i) {
                const Flow g = flow(at);
                if (g.stores) {
                    if (!stops.push(g.next)) return false;
                    break;
                }
                if (g.target != 0 && !paths.push(g.target)) return false;
                at = g.next;
            }
        }
        return !stops.empty();
    }
#endif
    if (f.locks) {
        uint64_t end = f.next;
        Flow g{};
        for (int i = 0; i < 64 && !g.stores && end != 0; ++i) {
            g = flow(end);
            if (g.target != 0 && !stops.push(g.target)) return false;
            end = g.next;
        }
        for (size_t i = 0; i < stops.size();) {
            if (stops[i] < pc || stops[i] >= end) {
                ++i;
                continue;
            }
            stops[i] = stops.back();
            stops.pop();
        }
        if (g.stores) return stops.push(end);
        stops.clear();
    }
    if (kStepsInHardware) return false;
    if (f.next != 0) stops.push(f.next);
    if (f.target != 0 && f.target != pc) stops.push(f.target); // a jump to itself never gets there
    return true;
}

int32_t Session::step(uint32_t tid, abi::DebugEvent& ev, uint32_t ms) {
    if (!events_.empty()) return abi::kErrBusy;
    usr::Vec<abi::DebugReg> r;
    int32_t rc = regs(tid, r);
    if (rc < 0) return rc;
    const int32_t pc_at = find_reg(r, abi::kDebugRegPc);
    if (pc_at < 0) return abi::kErrNotImpl;
    const uint64_t pc = r[static_cast<size_t>(pc_at)].value;
    uint8_t code[4]{};
    (void)memory(pc, code, sizeof(code));
    if (program_break(pc)) {
        rc = set_pc(tid, pc + break_length(code));
        ev = {pid(), tid, abi::kDebugStepped, 0, pc + break_length(code), 0};
        if (rc == 0) reported(ev);
        return rc;
    }
    usr::Vec<uint64_t> stops;
    const bool placed = plan(tid, pc, stops);
    const size_t own = breaks_.size();
    for (const uint64_t at : stops)
        if (!has_break(at)) (void)insert(at);
    const size_t here = index_of(pc);
    if (here < own) (void)Process::write(pc, breaks_[here].old, sizeof(kBreak));
    rc = cont_thread(tid, !placed);
    if (rc == 0) {
        rc = wait(ev, ms);
        if (rc == abi::kErrTimedOut && stop() == 0) rc = wait(ev);
    }
    if (rc == 0 && (ev.kind == abi::kDebugExit || ev.kind == abi::kDebugExec)) {
        reported(ev);
        return 0;
    }
    if (here < own) (void)Process::write(pc, kBreak, sizeof(kBreak));
    if (rc == 0 && ev.kind == abi::kDebugBreak && has_break(ev.pc)) ev.kind = abi::kDebugStepped;
    abi::DebugEvent other{};
    while (call(abi::DebugOp::kWait, 0, &other, abi::kDebugNoWait) == 0) events_.push(other); // a child, with the same breakpoints
    for (size_t i = 0; i < events_.size();) {
        if (events_[i].kind != abi::kDebugFork || events_[i].code != pid()) {
            ++i;
            continue;
        }
        Process child(ring_, events_[i].pid);
        restore(child);
        child.detach();
        events_[i] = events_.back();
        events_.pop();
    }
    while (breaks_.size() > own) remove_at(breaks_.size() - 1u);
#if defined(__x86_64__) || defined(__i386__)
    // PUSHF has put the trap flag of the step on the stack.
    const size_t prefix = code[0] == 0x66 || code[0] == 0x48 ? 1u : 0u;
    if (rc == 0 && ev.kind == abi::kDebugStepped && code[prefix] == 0x9C && regs(tid, r) > 0) {
        const uint64_t at = r[static_cast<size_t>(find_reg(r, abi::kDebugRegSp))].value + 1u;
        uint8_t flags = 0;
        if (memory(at, &flags, 1) == 1 && (flags &= 0xFEu, set_memory(at, &flags, 1) != 1)) rc = abi::kErrPerm;
    }
#endif
    if (rc == 0) reported(ev);
    return rc;
}

int32_t Session::resume() {
    if (!events_.empty()) return 0;
    usr::Vec<At> at = static_cast<usr::Vec<At>&&>(at_);
    usr::Vec<abi::DebugReg> r;
    for (const At& a : at) {
        if (!has_break(a.pc) && !program_break(a.pc)) continue;
        if (regs(a.tid, r) < 0 || r[static_cast<size_t>(find_reg(r, abi::kDebugRegPc))].value != a.pc) continue;
        abi::DebugEvent ev{};
        const int32_t rc = step(a.tid, ev);
        if (rc < 0) return rc;
        if (ev.kind == abi::kDebugStepped || ev.kind == abi::kDebugStopped) continue;
        events_.push(ev);
        return 0;
    }
    at_.clear();
    int32_t rc = last_ != 0 ? cont_behind(last_) : cont();
    if (rc == abi::kErrNoEnt) rc = cont(); // the thread has ended
    return rc == abi::kErrBusy ? 0 : rc;
}

int32_t Session::release() {
    if (stop() == 0) {
        abi::DebugEvent ev{};
        (void)wait(ev, 1000);
        restore(*this);
    }
    breaks_.clear();
    at_.clear();
    events_.clear();
    return detach();
}

int32_t find_reg(const usr::Vec<abi::DebugReg>& regs, abi::DebugRegRole role) {
    for (size_t i = 0; i < regs.size(); ++i)
        if (regs[i].role == role) return static_cast<int32_t>(i);
    return -1;
}

int32_t find_reg(const usr::Vec<abi::DebugReg>& regs, const char* name) {
    for (size_t i = 0; i < regs.size(); ++i)
        if (usr::str_eq(regs[i].name, name)) return static_cast<int32_t>(i);
    return -1;
}

} // namespace dbg
