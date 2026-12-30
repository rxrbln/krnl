// Standalone isolated VirtIO-Input driver server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/modinfo.h"
#include "abi/pci.h"
#include "abi/ring.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "drivers/hid_drv.h"

KRNL_MOD_NAME("virtio-input-drv");
KRNL_MOD_ROLE("hid");
KRNL_MATCH_PCI("1af4:1052");

namespace {

[[noreturn]] void drv_exit(abi::IoRing& ring, uint32_t code) {
    usr::queue_exit(ring, code);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    alignas(4096) static abi::IoRing ring;
    usr::ring_init(ring);

    uint32_t bdf = 0;
    if (!usr::pci_parse_arg(ring, bdf)) drv_exit(ring, 1);

    abi::PciDevInfo pinfo{};
    if (!usr::pci_map_retry(ring, bdf, pinfo)) drv_exit(ring, 2);

    hid::HidDev* hdev = hid::probe_virtio_input_pci(ring, pinfo);
    if (!hdev) drv_exit(ring, 3);

    static constexpr char kDevPath[] = "/dev/vinput0";
    static constexpr char kEvPath[]  = "/dev/vinput0/ev";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kDevPath),
                                                          sizeof(kDevPath) - 1, 0, 11));
    const int32_t ep_ev = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                             reinterpret_cast<uintptr_t>(kEvPath),
                                                             sizeof(kEvPath) - 1, 0, 12));
    if (ep < 0 || ep_ev < 0) drv_exit(ring, 4);

    static constexpr char kInfo[] = "drv=virtio-input-drv hw=1\n";

    struct EvQueue {
        abi::InputEvent buf[32]{};
        size_t count = 0;
    } evq{};
    auto push_ev = [](void* ctx, const abi::InputEvent& ev) {
        auto* q = static_cast<EvQueue*>(ctx);
        if (q->count < 32) q->buf[q->count++] = ev;
    };
    const hid::EventSink sink{push_ev, push_ev, &evq};

    usr::ShmVaMap shm_cache{};

    abi::IpcMsg msg{};
    bool has_reply = false;
    uint32_t reply_req_id = 0;
    uint32_t reply_status = 0;
    uintptr_t reply_addr = 0;
    uint32_t reply_len = 0;
    for (;;) {
        const int32_t r = usr::ipc_reply_and_recv(ring, abi::kIpcRecvAny, &msg,
                                                  has_reply, reply_req_id, reply_status,
                                                  reply_addr, reply_len);
        has_reply = false;
        reply_addr = 0;
        reply_len = 0;
        if (r <= 0) continue;

        const int32_t msg_ep = static_cast<int32_t>(msg.reserved);
        int32_t status = abi::kErrOk;
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            status = 1;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg_ep == ep_ev) {
                if (hdev->poll_hw) hdev->poll_hw(hdev, ring, sink);
                const size_t avail_bytes = evq.count * sizeof(abi::InputEvent);
                const size_t n = (msg.len < avail_bytes) ? (msg.len - (msg.len % sizeof(abi::InputEvent))) : avail_bytes;
                if (n > 0 && msg.shm_id != 0) {
                    char* dst = shm_cache.slice(ring, msg.shm_id, msg.shm_offset, static_cast<uint32_t>(n));
                    if (dst) {
                        const auto* src = reinterpret_cast<const char*>(evq.buf);
                        for (size_t i = 0; i < n; ++i) dst[i] = src[i];
                        const size_t popped = n / sizeof(abi::InputEvent);
                        for (size_t i = popped; i < evq.count; ++i) evq.buf[i - popped] = evq.buf[i];
                        evq.count -= popped;
                        status = static_cast<int32_t>(n);
                    } else {
                        status = abi::kErrInval;
                    }
                } else {
                    status = 0;
                }
            } else {
                const size_t ilen = sizeof(kInfo) - 1;
                const size_t n = (msg.len < ilen) ? msg.len : ilen;
                if (msg.shm_id != 0) {
                    char* dst = shm_cache.slice(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (dst) {
                        for (size_t i = 0; i < n; ++i) dst[i] = kInfo[i];
                        if (n < msg.len) dst[n] = '\0';
                        status = static_cast<int32_t>(n);
                    } else {
                        status = abi::kErrInval;
                    }
                } else {
                    reply_addr = reinterpret_cast<uintptr_t>(kInfo);
                    reply_len = static_cast<uint32_t>(n);
                    status = static_cast<int32_t>(n);
                }
            }
        }
        has_reply = true;
        reply_req_id = msg.req_id;
        reply_status = static_cast<uint32_t>(status);
    }
}
