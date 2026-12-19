// Network server: any number of interfaces, IPv4/IPv6 routing, TCP and UDP behind /net
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/stop.h"
#include "net.h"

namespace net {

abi::IoRing g_ring;
uint32_t g_now = 0;
uint32_t g_pid = 0;

namespace {

constexpr uint32_t kIdleMs = 1000;
uint32_t g_timers_at = 0;
int32_t g_random_fd = -1;

// Milliseconds since boot via lock-free vDSO TSC (with kClock fallback).
inline void read_clock() {
    const uint64_t us = usr::clock_us(g_ring);
    if (us) g_now = static_cast<uint32_t>(abi::divmod_u64_u32(us, 1000u));
}

void run_timers() {
    if (!due(g_timers_at)) return;
    g_timers_at = g_now + kIdleMs;
    ifaces_timers();
    routes_timers();
    ip_timers();
    tcp_timers();
    queries_timers();
    files_timers();
}

[[noreturn]] void serve() {
    (void)usr::take_stop_requests(g_ring);
    bool more = true;
    for (;;) {
        if (usr::stop_requested()) {
            for (size_t i = g_ifaces.size(); i-- > 0;)
                if (g_ifaces[i]->nic) (void)iface_remove(g_ifaces[i]);
            usr::exit(g_ring, 0);
        }
        read_clock();
        more = poll_all();
        run_timers();
        tcp_flush();
        files_retry();
        tcp_flush();
        abi::IpcMsg msg;
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 0);
        const uint32_t wait = due(g_timers_at) ? 0 : g_timers_at - g_now;
        bool blocking = false;
        if (more || !wait) recv.op_flags = abi::kIpcRecvNoWait;
        else blocking = arm_wait(recv, wait);
        if (blocking && !(recv.op_flags & abi::kIpcRecvWakeFutex)) usr::stop_ends_wait(recv);
        const int32_t r = usr::ipc_recv(g_ring, recv);
        if (r > 0) {
            files_message(msg);
        } else if (blocking) {
            note_wakeup(r == abi::kErrAgain, static_cast<uint32_t>(recv.aux[1]));
        }
    }
}

}

void wake_at(uint32_t t) {
    if (static_cast<int32_t>(t - g_timers_at) < 0) g_timers_at = t;
}

uint32_t random32() {
    uint32_t v = 0;
    if (g_random_fd < 0) g_random_fd = usr::p9_open(g_ring, "/dev/urandom", abi::kOpenRead);
    (void)usr::p9_read(g_ring, g_random_fd, &v, sizeof(v));
    return v;
}

} // namespace net

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    using namespace net;
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);
    g_pid = static_cast<uint32_t>(task_id);
    read_clock();
    if (ifaces_init() && files_init()) {
        scan_nics();
        serve();
    }
    usr::exit(g_ring, 1);
}
