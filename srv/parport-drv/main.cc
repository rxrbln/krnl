// Optional IEEE 1284 SPP parallel port driver (/dev/lp0 and /dev/lp0ctl)
// Spawned by devmgr only when an ISA PNP0400/PNP0401 parallel port is present.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "abi/ring.h"
#include "abi/syscall.h"
#include "common/ready_files.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "usr/usr.h"
#include "parport.h"

KRNL_MOD_NAME("parport-drv");
KRNL_MOD_ROLE("parport");
KRNL_MOD_CAPS("server,super");
KRNL_MOD_AUTO(1);
KRNL_MATCH_ISA("PNP0400");
KRNL_MATCH_ISA("PNP0401");

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    auto quit = [&](uint32_t code) {
        usr::queue_exit(ring, code);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    };

    // Request x86 I/O port privileges and verify parallel port hardware is present.
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 100)) != abi::kErrOk) {
        quit(1);
    }

    parport::ParPort lp0{};
    if (!parport::probe(lp0)) {
        quit(0);
    }

    static constexpr char kLpPath[]    = "/dev/lp0";
    static constexpr char kLpCtlPath[] = "/dev/lp0ctl";
    const int32_t ep_lp = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                             reinterpret_cast<uintptr_t>(kLpPath),
                                                             sizeof(kLpPath) - 1, 0, 101));
    const int32_t ep_lpctl = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                                reinterpret_cast<uintptr_t>(kLpCtlPath),
                                                                sizeof(kLpCtlPath) - 1, 0, 102));
    if (ep_lp < 0 || ep_lpctl < 0) {
        quit(1);
    }

    usr::ShmVaMap shm_cache{};
    abi::IpcMsg msg{};
    bool has_reply = false;
    uint32_t reply_req_id = 0;
    uint32_t reply_status = 0;
    for (;;) {
        const int32_t r = usr::ipc_reply_and_recv(ring, abi::kIpcRecvAny, &msg,
                                                  has_reply, reply_req_id, reply_status);
        has_reply = false;
        if (r <= 0) continue;

        const bool is_ctl = (static_cast<int32_t>(usr::msg_endpoint(msg)) == ep_lpctl);
        char* shm_buf = (msg.shm_id != 0) ? shm_cache.slice(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
        uint32_t status = 0;

        if (msg.shm_id != 0 && !shm_buf) {
            status = static_cast<uint32_t>(abi::kErrInval);
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg.file_offset > 0) {
                status = 0u;
            } else if (msg.shm_id == 0 || !shm_buf) {
                status = static_cast<uint32_t>(abi::kErrInval);
            } else {
                char st[128];
                const uint8_t sr = parport::status(lp0);
                const size_t pos = usr::fmt_buf(
                    st, "port=0x%03x present=1 status=0x%02x busy=%u paperout=%u select=%u tx=%llu\n",
                    static_cast<unsigned>(lp0.io_base), static_cast<unsigned>(sr),
                    (sr & parport::kStatNotBusy) ? 0u : 1u,
                    (sr & parport::kStatPaperOut) ? 1u : 0u,
                    (sr & parport::kStatSelect) ? 1u : 0u,
                    static_cast<unsigned long long>(lp0.tx_bytes));
                const size_t n = pos < msg.len ? pos : msg.len;
                for (size_t i = 0; i < n; ++i) shm_buf[i] = st[i];
                if (n < msg.len) shm_buf[n] = '\0';
                status = static_cast<uint32_t>(n);
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const char* src = shm_buf ? shm_buf : msg.data;
            size_t n = msg.len;
            if (!shm_buf && n > sizeof(msg.data)) n = sizeof(msg.data);
            if (is_ctl) {
                if (!abi::client_root(msg)) {
                    status = static_cast<uint32_t>(abi::kErrPerm);
                } else {
                    if (usr::starts_with(src, n, "reset") || usr::starts_with(src, n, "init")) {
                        parport::reset(lp0);
                    } else if (usr::starts_with(src, n, "raw ")) {
                        uint8_t v = 0;
                        for (size_t i = 4; i < n; ++i) {
                            const char c = src[i];
                            if (c >= '0' && c <= '9') v = static_cast<uint8_t>((v << 4) | (c - '0'));
                            else if (c >= 'a' && c <= 'f') v = static_cast<uint8_t>((v << 4) | (10 + c - 'a'));
                            else if (c >= 'A' && c <= 'F') v = static_cast<uint8_t>((v << 4) | (10 + c - 'A'));
                            else break;
                        }
                        parport::write_raw(lp0, v);
                    }
                    status = static_cast<uint32_t>(n);
                }
            } else if (n > 0) {
                status = static_cast<uint32_t>(parport::write_spp(lp0, reinterpret_cast<const uint8_t*>(src), n));
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            if (shm_buf && msg.len >= sizeof(abi::StatInfo)) {
                const abi::StatInfo st{2, is_ctl ? 0600u : 0666u, 0, 0};
                __builtin_memcpy(shm_buf, &st, sizeof(st));
                status = static_cast<uint32_t>(abi::kErrOk);
            } else {
                status = static_cast<uint32_t>(abi::kErrInval);
            }
        } else {
            status = static_cast<uint32_t>(abi::kErrNotImpl);
        }

        has_reply = true;
        reply_req_id = msg.req_id;
        reply_status = status;
    }
}
