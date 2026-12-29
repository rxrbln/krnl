// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Destructive only inside the disposable export created by bench-nfs.py.
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"

namespace {
constexpr uint32_t size = 4u << 20;
constexpr char path[] = "/nfs/bench.data";
abi::IoRing ring;
uint32_t shm;
uint8_t* data;

uint64_t now() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000 + ts.tv_nsec / 1000;
}

bool transfer(bool write, uint32_t block, uint32_t depth, uint32_t bytes, unsigned seed) {
    const uint32_t flags = write ? abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc : abi::kOpenRead;
    const int32_t fd = usr::p9_open(ring, path, flags);
    if (fd < 0) { printf("open %d\n", fd); return false; }
    for (uint32_t off = 0; off < bytes; off += block * depth) {
        auto pattern = [&](uint32_t i) { return static_cast<uint8_t>(seed + i * 37 + (i >> 8) + ((off + i) >> 12)); };
        for (uint32_t i = 0; i < block * depth; ++i) data[i] = write ? pattern(i) : 0;
        usr::BlkBatchReq requests[8];
        for (uint32_t i = 0; i < depth; ++i) requests[i] = {write, block * i, off + i * block, block};
        int32_t error = 0;
        if (!usr::blk_batch_io(ring, fd, shm, requests, depth, &error)) {
            printf("I/O failed at %u: %d\n", off, error);
            return false;
        }
        if (!write) for (uint32_t i = 0; i < block * depth; ++i) if (data[i] != pattern(i)) return false;
    }
    return usr::call_service(ring, usr::make_sqe(abi::OpCode::kClose, fd, 0, 0, 0, 0)) >= 0;
}

// Leave two reads outstanding, overwrite their range through another
// descriptor and check that neither cached nor late data can be reused.
bool check_invalidation() {
    const int32_t reader = usr::p9_open(ring, path, abi::kOpenRead);
    const int32_t writer = usr::p9_open(ring, path, abi::kOpenWrite);
    if (reader < 0 || writer < 0) return false;
    usr::BlkBatchReq req{false, 0, 0, 65536};
    auto io = [&]() { return usr::blk_batch_io(ring, reader, shm, &req, 1); };
    if (!io()) return false;
    req.file_offset = 65536;
    if (!io()) return false;
    req.file_offset = 131072;
    req.is_write = true;
    memset(data, 0x53, req.len);
    if (!usr::blk_batch_io(ring, writer, shm, &req, 1)) return false;
    req.is_write = false;
    memset(data, 0, req.len);
    if (!io()) return false;
    for (uint32_t i = 0; i < req.len; ++i) if (data[i] != 0x53) return false;
    // Gathering sees the next write but cannot merge across the gap.
    // Both requests must complete and the intervening page must survive.
    const usr::BlkBatchReq split[] = {{true, 0, 131072, 4096}, {true, 4096, 139264, 4096}};
    memset(data, 0x17, 4096);
    memset(data + 4096, 0x92, 4096);
    if (!usr::blk_batch_io(ring, writer, shm, split, 2)) return false;
    memset(data, 0, req.len);
    if (!io()) return false;
    for (uint32_t i = 0; i < req.len; ++i) {
        const uint8_t expected = i < 4096 ? 0x17 : (i >= 8192 && i < 12288 ? 0x92 : 0x53);
        if (data[i] != expected) return false;
    }
    return usr::call_service(ring, usr::make_sqe(abi::OpCode::kClose, writer, 0, 0, 0, 0)) >= 0 &&
           usr::call_service(ring, usr::make_sqe(abi::OpCode::kClose, reader, 0, 0, 0, 0)) >= 0;
}
}

extern "C" int main(int argc, char** argv) {
    if (argc != 2 || strcmp(argv[1], "--overwrite-disposable-file")) return 1;
    usr::ring_init(ring);
    const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 65536, 0, 0));
    if (id <= 0) return 1;
    shm = id;
    data = reinterpret_cast<uint8_t*>(usr::shm_map(ring, shm));
    if (!data) return 1;
    struct Test { uint32_t block, depth; };
    constexpr Test tests[] = {{4096, 1}, {4096, 8}, {65536, 1}};
    for (auto t : tests) {
        for (unsigned pass = 0; pass < 4; ++pass) {
            const uint64_t start = now();
            if (!transfer(true, t.block, t.depth, size, pass)) return 2;
            const uint64_t mid = now();
            if (!transfer(false, t.block, t.depth, size, pass)) return 3;
            const uint64_t end = now();
            printf("sample %u %u %u %u %u\n", t.block, t.depth, pass, static_cast<unsigned>(mid-start), static_cast<unsigned>(end-mid));
        }
    }
    const uint64_t start = now();
    for (unsigned i = 0; i < 100; ++i) if (!transfer(false, 0, 1, 0, 0)) return 4;
    printf("opens %u\n", static_cast<unsigned>(now()-start));
    return check_invalidation() ? 0 : 5;
}
