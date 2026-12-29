// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Shared entrypoint helper for standalone isolated PCI GPU driver servers.
#pragma once

#include "abi/pci.h"
#include "abi/ring.h"
#include "common/pci_client.h"
#include "common/ring_client.h"

namespace fb {

[[noreturn]] inline void pci_drv_exit(abi::IoRing& ring, uint32_t code) {
    usr::queue_exit(ring, code);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}

inline bool pci_drv_parse_bdf_from_args(abi::IoRing& ring, uint32_t& out_bdf) {
    const int32_t afd = usr::p9_open(ring, "/proc/args", abi::kOpenRead);
    if (afd < 0) return false;
    char buf[128]{};
    const int32_t n = usr::p9_read(ring, afd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(afd), 0, 0, 0, 2));
    if (n <= 0) return false;
    buf[n] = '\0';
    for (int32_t i = 0; i + 6 < n; ++i) {
        if (buf[i + 2] == ':' && buf[i + 5] == '.') {
            const uint32_t bus  = usr::pci_parse_hex(buf + i, 2);
            const uint32_t dev  = usr::pci_parse_hex(buf + i + 3, 2);
            const uint32_t func = usr::pci_parse_hex(buf + i + 6, 1);
            if ((bus | dev | func) != ~0u && func <= 7u) {
                out_bdf = abi::pci_encode_bdf(static_cast<uint8_t>(bus), static_cast<uint8_t>(dev), static_cast<uint8_t>(func));
                return true;
            }
        }
    }
    return false;
}

inline bool pci_drv_wait_map(abi::IoRing& ring, uint32_t bdf, abi::PciDevInfo& pinfo, uint32_t wc_mask = 0u) {
    for (int tries = 0; tries < 80; ++tries) {
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&pinfo), sizeof(pinfo), 3, 10);
        q.aux[0] = bdf;
        q.aux[1] = wc_mask;
        if (usr::ring_call(ring, q) == 0 && pinfo.present) return true;
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 11));
    }
    return false;
}

[[noreturn]] inline void pci_drv_serve_info(abi::IoRing& ring, const char* dev_path, size_t path_len,
                                            const char* info, size_t info_len) {
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(dev_path),
                                                          static_cast<uint32_t>(path_len), 0, 11));
    if (ep < 0) pci_drv_exit(ring, 4);

    usr::ShmVaMap shm_cache{};
    abi::IpcMsg msg{};
    bool has_reply = false;
    uint32_t reply_req_id = 0, reply_status = 0, reply_len = 0;
    uintptr_t reply_addr = 0;
    for (;;) {
        const int32_t r = usr::ipc_reply_and_recv(ring, abi::kIpcRecvAny, &msg,
                                                  has_reply, reply_req_id, reply_status,
                                                  reply_addr, reply_len);
        has_reply = false;
        reply_addr = 0;
        reply_len = 0;
        if (r <= 0) continue;

        int32_t status = abi::kErrOk;
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            status = 1;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            size_t start = 0;
            const size_t n = usr::read_window(info_len, msg.file_offset, msg.len, &start);
            if (msg.shm_id != 0) {
                char* dst = shm_cache.slice(ring, msg.shm_id, msg.shm_offset, msg.len);
                if (dst) {
                    for (size_t i = 0; i < n; ++i) dst[i] = info[start + i];
                    if (n < msg.len) dst[n] = '\0';
                    status = static_cast<int32_t>(n);
                } else {
                    status = abi::kErrNoMem;
                }
            } else {
                reply_addr = reinterpret_cast<uintptr_t>(info + start);
                reply_len = static_cast<uint32_t>(n);
                status = static_cast<int32_t>(n);
            }
        }
        has_reply = true;
        reply_req_id = msg.req_id;
        reply_status = static_cast<uint32_t>(status);
    }
}

} // namespace fb
