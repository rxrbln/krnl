// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Lightweight userspace driver suspend/resume hook over /dev/pm/<NN>-<name>.
#pragma once

#include "abi/pci.h"
#include "ring_client.h"

namespace usr {

class PmHook {
public:
    // Registers /dev/pm/<name> (e.g. "10-gpu0", "60-blk", "90-acpi") with 0600 permissions.
    // Lower NN suspends first and resumes last; higher NN suspends last and resumes first.
    bool init(abi::IoRing& ring, const char* name) {
        if (!name || name[0] == '\0') return false;
        char path[48]{};
        size_t len = append_str(path, 0, "/dev/pm/");
        const size_t nlen = cstr_len(name);
        if (len + nlen >= sizeof(path)) return false;
        len = append_str(path, len, name);
        const abi::Sqe sqe = with_mode(
            make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(len), 0, 770),
            0600u);
        ep_ = ring_call(ring, sqe);
        return ep_ >= 0;
    }

    int32_t endpoint() const { return ep_; }

    // Handles a message from kIpcRecvAny if it targets this PM endpoint.
    // Returns true if consumed (including sending the kIpcReply), false otherwise.
    template <class SuspendFn, class ResumeFn>
    bool handle(abi::IoRing& ring, const abi::IpcMsg& msg, SuspendFn&& on_suspend, ResumeFn&& on_resume) const {
        if (ep_ < 0 || (msg.reserved & 0xFFFFu) != static_cast<uint32_t>(ep_)) return false;
        int32_t rc = abi::kErrOk;
        const auto op = static_cast<abi::OpCode>(msg.op);
        if (op == abi::OpCode::kWrite && msg.client_id == 0u) {
            if (msg.file_offset == abi::kPmActionSuspend || msg.file_offset == abi::kPmActionHibernate) {
                rc = on_suspend();
            } else if (msg.file_offset == abi::kPmActionResume || msg.file_offset == abi::kPmActionResumeS4) {
                rc = on_resume();
            } else {
                rc = abi::kErrInval;
            }
        } else if (op == abi::OpCode::kOpen) {
            rc = abi::client_root(msg) ? 1 : abi::kErrPerm;
        } else if (op == abi::OpCode::kClose) {
            rc = abi::kErrOk;
        } else {
            rc = abi::kErrPerm;
        }
        ring_call(ring, make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(rc), 771));
        return true;
    }

private:
    int32_t ep_ = -1;
};

} // namespace usr
