// The answer of a file server to kStat
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "ring_client.h"

namespace usr {

// The status holds the kind and 28 bits of the size, the reply the upper four, the mode and the time of the last change.
struct StatReply {
    uint32_t info = 0, mode = 0, nsec = 0;
    uint64_t sec = 0;

    int32_t status(uint32_t kind, uint64_t size) {
        const uint32_t n = size < UINT32_MAX ? static_cast<uint32_t>(size) : UINT32_MAX;
        info |= n >> 28;
        return static_cast<int32_t>(kind << 28 | (n & 0x0FFFFFFFu));
    }
    void permissions(uint32_t m) { mode = abi::kStatModeValid | (m & 07777u); }
    void modified(uint64_t s, uint32_t ns) {
        info |= abi::kReplyStatMtime;
        sec = s;
        nsec = ns;
    }
    void put(abi::Sqe& reply) const {
        if (!info && !mode) return;
        reply.aux[0] = abi::kReplyStat;
        reply.aux[1] = info;
        reply.aux[2] = mode;
        if (info & abi::kReplyStatMtime) {
            reply.offset = sec;
            reply.len = nsec;
        }
    }
};

} // namespace usr
