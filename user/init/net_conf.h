// /etc/network: settings for network interfaces at boot, "<interface> <command of its ctl file>" in each line
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../common/klog.h"
#include "../common/read_all.h"

namespace init {

constexpr char kNetConf[] = "/etc/network";
constexpr uint64_t kNetConfWaitUs = 60000000; // looks for a missing interface each second this long, then when a CPU is awake

class NetConf {
public:
    void load(abi::IoRing& ring) {
        if (!usr::read_all(ring, kNetConf, text_)) return;
        for (size_t at = 0, no = 1; at < text_.size() && text_[at]; ++no) {
            size_t end = at;
            while (end < text_.size() && text_[end] && text_[end] != '\n') ++end;
            Line l{at, end, 0, static_cast<uint32_t>(no)};
            while (l.at < end && blank(text_[l.at])) ++l.at;
            while (l.end > l.at && blank(text_[l.end - 1])) --l.end;
            l.command = l.at;
            while (l.command < l.end && !blank(text_[l.command])) ++l.command;
            if (l.at < l.end && text_[l.at] != '#') (void)lines_.push(l);
            at = end + 1;
        }
        started_us_ = usr::clock_us(ring);
        left_ = lines_.size();
    }
    // Lines whose interface did not exist yet
    bool waiting(abi::IoRing& ring) const { return left_ && usr::clock_us(ring) - started_us_ < kNetConfWaitUs; }
    // A new net-srv knows nothing of them
    void again(abi::IoRing& ring) {
        for (Line& l : lines_) l.done = false;
        left_ = lines_.size();
        started_us_ = usr::clock_us(ring);
    }
    void apply(abi::IoRing& ring) {
        if (!left_) return;
        for (Line& l : lines_) {
            if (l.done) continue;
            usr::Vec<char> path;
            if (!path.fmt("/dev/net/%.*s/ctl", static_cast<int>(l.command - l.at), text_.data() + l.at) || !path.push('\0')) return;
            const int32_t fd = usr::p9_open(ring, path.data(), abi::kOpenWrite);
            if (fd < 0) continue;
            size_t from = l.command;
            while (from < l.end && blank(text_[from])) ++from;
            abi::Sqe write = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                reinterpret_cast<uintptr_t>(text_.data() + from), static_cast<uint32_t>(l.end - from), 0, 2);
            write.flags = abi::kSqeFlagWaitReply;
            const int32_t r = usr::ring_call(ring, write);
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 3));
            l.done = true;
            --left_;
            // The command can hold a key: only its place goes to the log.
            usr::KlogLine log(ring);
            log.s("[init] ").s(kNetConf).s(" line ").u(l.no).s(r < 0 ? " refused (-" : " applied");
            if (r < 0) log.u(static_cast<uint32_t>(-r)).s(")");
        }
    }

private:
    struct Line {
        size_t at, end, command;
        uint32_t no;
        bool done = false;
    };
    static bool blank(char c) { return c == ' ' || c == '\t' || c == '\r'; }

    usr::Vec<char> text_;
    usr::Vec<Line> lines_;
    size_t left_ = 0;
    uint64_t started_us_ = 0;
};

} // namespace init
