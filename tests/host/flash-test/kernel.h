// The kernel of the flash tests: device tree files, the clock and the log; with the checks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "common/fdt_prop.h"
#include "common/klog.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void  free(void* p) { std::free(p); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void  init_heap(abi::IoRing*) {}
abi::IoRing* heap_ring() { return nullptr; }
bool  str_eq(const char* a, const char* b) { return !std::strcmp(a, b); }
} // namespace usr

namespace {

unsigned g_checks = 0, g_failed = 0;
void expect(bool ok, const char* what, int line) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    printf("FAILED line %d: %s\n", line, what);
}
#define EXPECT(x) expect((x), #x, __LINE__)

std::mt19937 g_random(20261230);
inline uint32_t below(uint32_t n) { return g_random() % n; }

abi::IoRing g_ring{};
std::string g_node;                         // of platform device 0
std::map<std::string, std::string> g_files; // of the kernel, by path; those of a directory end with a '/'
std::map<int32_t, std::string> g_open;
int32_t g_next_fd = 3;
uint64_t g_now = 1'000'000'000; // ns; every look at the clock takes a microsecond
std::string g_log;

// A server under test has the paths below g_served
std::string g_served = "/dev/none/";
int32_t (*g_server)(const abi::IpcMsg& msg, char* page) = nullptr;
int32_t (*g_platform)(const abi::Sqe& q) = nullptr; // kDevMapPlatform and kDevMapPlatformCall
std::map<int32_t, int32_t> g_fids;
std::vector<std::unique_ptr<char[]>> g_shm; // id n is entry n - 1
uint32_t g_caps = 0;

inline std::string cells(std::initializer_list<uint32_t> v) {
    std::string s;
    for (const uint32_t c : v) for (int shift = 24; shift >= 0; shift -= 8) s.push_back(static_cast<char>(c >> shift));
    return s;
}
inline std::string text(const char* s) { return std::string(s, strlen(s) + 1u); }

// Properties and nodes below `dir`, as the kernel lists them
std::string listing(const std::string& dir) {
    std::string out, last;
    for (const auto& [path, value] : g_files) {
        if (path.compare(0, dir.size(), dir) || path.size() == dir.size()) continue;
        const size_t end = path.find('/', dir.size());
        const std::string name = path.substr(dir.size(), end == std::string::npos ? end : end + 1u - dir.size());
        if (name == last) continue;
        if (!out.empty()) out.push_back('\0');
        out += last = name;
    }
    return out;
}

} // namespace

// The kernel side of the ring: /dev/dt and the path of a device's node
intptr_t abi::sys_ring_enter(IoRing* ring, uintptr_t) {
    for (; ring->sq_head != ring->sq_tail; ++ring->sq_head) {
        const Sqe& q = ring->sq[ring->sq_head & ring->mask];
        const auto op = static_cast<OpCode>(q.opcode);
        int32_t r = kErrOk;
        const auto give = [&](const std::string& from, uint64_t at) {
            const size_t n = std::min<size_t>(q.len, at < from.size() ? from.size() - at : 0u);
            if (n) std::memcpy(reinterpret_cast<void*>(q.addr), from.data() + at, n);
            return static_cast<int32_t>(n);
        };
        const auto fid = g_fids.find(static_cast<int32_t>(q.handle));
        const std::string_view name(reinterpret_cast<const char*>(q.addr), op == OpCode::kOpen ? q.len : 0u);
        IpcMsg m{};
        m.op = q.opcode, m.len = static_cast<uint32_t>(q.len), m.client_caps = g_caps, m.file_offset = q.aux[1];
        if (op == OpCode::kShmCreate) {
            g_shm.push_back(std::make_unique<char[]>(q.len));
            r = static_cast<int32_t>(g_shm.size());
        } else if (op == OpCode::kShmMap) {
            *reinterpret_cast<uint64_t*>(q.aux[0]) = reinterpret_cast<uintptr_t>(g_shm.at(q.handle - 1u).get());
        } else if (op == OpCode::kShmUnmap) {
            g_shm.at(q.handle - 1u).reset();
        } else if (name.starts_with(g_served)) {
            m.len = static_cast<uint32_t>(name.size() - g_served.size());
            std::memcpy(m.data, name.data() + g_served.size(), m.len);
            if ((r = g_server(m, nullptr)) > 0) g_fids[g_next_fd] = r, r = g_next_fd++;
        } else if (fid != g_fids.end()) {
            m.fid = static_cast<uint32_t>(fid->second);
            if (q.flags & kSqeFlagShm) m.shm_id = static_cast<uint32_t>(q.aux[0]);
            else if (op == OpCode::kWrite) std::memcpy(m.data, reinterpret_cast<const void*>(q.addr), std::min<size_t>(q.len, sizeof(m.data)));
            r = g_server(m, m.shm_id ? g_shm.at(m.shm_id - 1u).get() + q.offset : nullptr);
            if (op == OpCode::kClose) g_fids.erase(fid);
        } else if (op == OpCode::kDevMap && (q.op_flags == kDevMapPlatform || q.op_flags == kDevMapPlatformCall)) {
            r = g_platform ? g_platform(q) : static_cast<int32_t>(kErrNoEnt);
        } else if (op == OpCode::kOpen) {
            std::string path;
            for (const char c : std::string(reinterpret_cast<const char*>(q.addr), q.len)) if (c != '/' || path.empty() || path.back() != '/') path.push_back(c);
            if (path.back() == '/') path.pop_back();
            r = kErrNoEnt;
            if (g_files.count(path) || !listing(path + "/").empty()) r = g_next_fd++, g_open[r] = path;
        } else if (op == OpCode::kRead) {
            const std::string& path = g_open.at(static_cast<int32_t>(q.handle));
            r = give(g_files.count(path) ? g_files[path] : listing(path + "/"), q.aux[1]);
        } else if (op == OpCode::kClose) {
            g_open.erase(static_cast<int32_t>(q.handle));
        } else if (op == OpCode::kDevMap && q.op_flags == kDevMapDtProp && !q.aux[0]) {
            const std::string name(reinterpret_cast<const char*>(q.aux[1]), q.aux[2]);
            const auto prop = g_files.find("/dev/dt" + g_node + "/" + name);
            const std::string value = name == "/" ? g_node : prop != g_files.end() ? prop->second : "";
            r = name != "/" && prop == g_files.end() ? static_cast<int32_t>(kErrNoEnt) : q.len ? give(value, 0) : static_cast<int32_t>(value.size());
        } else if (op == OpCode::kClock) {
            g_now += 1000;
            const ClockTime t{g_now / 1'000'000'000u, static_cast<uint32_t>(g_now % 1'000'000'000u), 0};
            std::memcpy(reinterpret_cast<void*>(q.addr), &t, sizeof(t));
        } else if (op == OpCode::kSleep) {
            g_now += uint64_t{q.op_flags} * 1'000'000u;
        } else if (op == OpCode::kYield) {
            g_now += 10'000;
        } else if (op != OpCode::kIpcReply) {
            r = kErrNotImpl;
        }
        Cqe& c = ring->cq[ring->cq_tail & ring->mask];
        c = Cqe{};
        c.user_data = q.user_data;
        c.result = r;
        ++ring->cq_tail;
    }
    return 0;
}
