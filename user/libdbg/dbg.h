// Debugger's side of kDebug: controls, reads and changes another process
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/vec.h"
#include "usr/usr.h"

namespace dbg {

// Results are those of kDebug: 0 or more, or a negative abi error.
class Process {
public:
    Process(abi::IoRing& ring, uint32_t pid) : ring_(ring), pid_(pid) {}
    uint32_t pid() const { return pid_; }

    int32_t attach() { return call(abi::DebugOp::kAttach, pid_); }
    int32_t detach() { return call(abi::DebugOp::kDetach, pid_); }
    int32_t stop() { return call(abi::DebugOp::kStop, pid_); }
    int32_t cont() { return cont_behind(pid_); }
    int32_t cont_behind(uint32_t tid) { return call(abi::DebugOp::kCont, tid, nullptr, abi::kDebugAll); } // the thread after tid runs first
    int32_t cont_thread(uint32_t tid, bool step = false) {
        return call(abi::DebugOp::kCont, tid, nullptr, step ? abi::kDebugStep : 0u);
    }
    int32_t wait(abi::DebugEvent& ev, uint32_t ms = 0); // pid 0: of any debugged process
    int32_t info(abi::DebugInfo& out, usr::Vec<abi::DebugThread>* threads = nullptr);
    int32_t regs(uint32_t tid, usr::Vec<abi::DebugReg>& out);
    int32_t set_reg(uint32_t tid, uint32_t index, uint64_t value);
    int32_t set_pc(uint32_t tid, uint64_t value);
    // Lets a thread continue at the entry of a function.
    int32_t enter(uint32_t tid, uint64_t function);
    // Number of bytes up to the first address that cannot be accessed.
    size_t read(uint64_t addr, void* buf, size_t len);
    size_t write(uint64_t addr, const void* buf, size_t len);
    int32_t maps(usr::Vec<abi::DebugMap>& out);
    int32_t set_watch(uint32_t slot, uint64_t addr, uint32_t len, uint32_t kind);

protected:
    int32_t call(abi::DebugOp op, uint32_t id, const void* buf = nullptr, size_t len = 0, uint64_t offset = 0, uint64_t aux0 = 0,
                 uint64_t aux1 = 0);

    abi::IoRing& ring_;
    uint32_t pid_;
};

// A debugged process with breakpoints. Breakpoints stay in its memory while it is stopped; memory() hides them.
class Session : public Process {
public:
    using Process::Process;

    int32_t set_break(uint64_t addr); // kErrExists, kErrPerm, or kErrInval where a breakpoint cannot be
    int32_t clear_break(uint64_t addr);
    bool has_break(uint64_t addr) const { return index_of(addr) < breaks_.size(); }
    size_t break_count() const { return breaks_.size(); }
    uint64_t break_at(size_t i) const { return breaks_[i].addr; }

    // Continues all threads; those that reported a breakpoint execute the instruction below it first.
    int32_t resume();
    // The next event. Children made by fork are released without breakpoints.
    int32_t next(abi::DebugEvent& ev, uint32_t ms = 0);
    // Executes one instruction of a thread while the others stand. Usually reports kDebugStepped;
    // kDebugStopped when it takes longer than ms, for example because it waits for another thread.
    int32_t step(uint32_t tid, abi::DebugEvent& ev, uint32_t ms = 1000);
    // Removes the breakpoints of the stopped process and detaches from it.
    int32_t release();

    size_t memory(uint64_t addr, void* buf, size_t len);
    size_t set_memory(uint64_t addr, const void* buf, size_t len);

private:
    struct Break {
        uint64_t addr;
        uint8_t old[4];
    };
    struct At {
        uint32_t tid;
        uint64_t pc; // reported to the user there
    };

    size_t index_of(uint64_t addr) const;
    bool insert(uint64_t addr);
    void restore(Process& in);
    void remove_at(size_t i);
    void reported(const abi::DebugEvent& ev);
    bool take_events(uint32_t ms, int32_t& rc);
    bool program_break(uint64_t pc);
    bool plan(uint32_t tid, uint64_t pc, usr::Vec<uint64_t>& stops);

    usr::Vec<Break> breaks_;
    usr::Vec<At> at_;
    uint32_t last_ = 0; // thread of the last event
    usr::Vec<abi::DebugEvent> events_;
};

int32_t find_reg(const usr::Vec<abi::DebugReg>& regs, abi::DebugRegRole role); // index or -1
int32_t find_reg(const usr::Vec<abi::DebugReg>& regs, const char* name);

} // namespace dbg
