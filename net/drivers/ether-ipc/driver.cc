// IPC proxy NIC driver delegating packets to standalone NIC driver servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nic.h"

namespace net {
namespace {

// Waits until the driver has copied a frame, and tells an empty read from a full one.
constexpr uint8_t kSyncShm = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;

struct EtherIpcDev {
    NicDev base;
    abi::IoRing* ring = nullptr;
    int32_t data_fd = -1;
    int32_t ctl_fd = -1;
    uint32_t shm_id = 0;
    uintptr_t shm_va = 0;
    bool gone = false; // the driver process no longer answers
};

uint8_t hex_val(char c) {
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + c - 'a');
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + c - 'A');
    return 0;
}

bool parse_mac_str(const char* s, int32_t n, uint8_t out[6]) {
    if (n < 17) return false;
    for (int i = 0; i < 6; ++i) {
        if (i > 0 && s[i * 3 - 1] != ':') return false;
        out[i] = static_cast<uint8_t>((hex_val(s[i * 3]) << 4) | hex_val(s[i * 3 + 1]));
    }
    return true;
}

void ipc_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t len) {
    auto* d = reinterpret_cast<EtherIpcDev*>(self);
    if (d->data_fd < 0 || d->shm_id == 0 || len == 0 || len > 1514) return;
    auto* dst = reinterpret_cast<uint8_t*>(d->shm_va);
    for (size_t i = 0; i < len; ++i) dst[i] = frame[i];
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(d->data_fd),
                                0, static_cast<uint32_t>(len), 0, 140);
    wr.flags = kSyncShm;
    wr.aux[0] = d->shm_id;
    wr.offset = 0;
    usr::call_service(ring, wr);
}

bool ipc_tx_frame_direct(NicDev* self, abi::IoRing& ring, uint32_t shm_id, uint32_t shm_off, size_t len) {
    auto* d = reinterpret_cast<EtherIpcDev*>(self);
    if (d->data_fd < 0 || shm_id == 0 || len == 0 || len > 1514) return false;
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(d->data_fd),
                                0, static_cast<uint32_t>(len), 0, 141);
    wr.flags = kSyncShm;
    wr.aux[0] = shm_id;
    wr.offset = shm_off;
    return usr::call_service(ring, wr) > 0;
}

bool ipc_rx_has_pending(const NicDev* /*self*/) {
    return false;
}

bool ipc_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<EtherIpcDev*>(self);
    if (d->data_fd < 0 || !d->ring || d->shm_id == 0) return false;
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(d->data_fd),
                                0, 1536, 0, 142);
    rd.flags = kSyncShm;
    rd.aux[0] = d->shm_id;
    rd.offset = 2048;
    const int32_t n = usr::call_service(*d->ring, rd);
    d->gone = n < 0;
    if (n <= 0) return false;
    *frame_out = reinterpret_cast<const volatile uint8_t*>(d->shm_va + 2048);
    *len_out = static_cast<uint32_t>(n);
    *token_out = 0;
    return true;
}

void ipc_rx_repost(NicDev* self, uint32_t /*token*/) {
    ++self->rx_reposted;
}

bool ipc_link_up(NicDev* self) { return !reinterpret_cast<EtherIpcDev*>(self)->gone; }

int32_t ipc_set_promisc(NicDev* self, abi::IoRing& ring, bool on) {
    auto* d = reinterpret_cast<EtherIpcDev*>(self);
    const uint32_t len = on ? 10u : 11u;
    __builtin_memcpy(reinterpret_cast<void*>(d->shm_va), on ? "promisc on" : "promisc off", len);
    auto wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(d->ctl_fd), 0, len, 0, 143);
    wr.flags = kSyncShm;
    wr.aux[0] = d->shm_id;
    const int32_t rc = usr::call_service(ring, wr);
    if (rc < 0) return rc;
    return static_cast<uint32_t>(rc) == len ? abi::kErrOk : abi::kErrIo;
}

void ipc_stop(NicDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<EtherIpcDev*>(self);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(d->data_fd), 0, 0, 0, 138));
    if (d->ctl_fd >= 0)
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(d->ctl_fd), 0, 0, 0, 139));
    usr::shm_unmap(ring, d->shm_id);
}

} // namespace

NicDev* probe_ether_ipc(abi::IoRing& ring, uint32_t unit) {
    char path[32];
    const size_t dir = usr::append_uint(path, usr::append_str(path, 0, "/dev/ether"), unit);
    auto open_file = [&](const char* name, uint32_t flags) {
        path[usr::append_str(path, dir, name)] = '\0';
        return usr::p9_open(ring, path, flags);
    };
    auto close_file = [&](int32_t fd) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 138));
    };
    const int32_t afd = open_file("/addr", abi::kOpenRead);
    if (afd < 0) return nullptr;
    NicProbe<EtherIpcDev> probe(ring);
    const int32_t sid = probe.dev ? usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 137)) : 0;
    const uintptr_t va = sid > 0 ? usr::shm_map(ring, static_cast<uint32_t>(sid), 4096) : 0;
    uint8_t mac[6]{};
    int32_t dfd = -1;
    if (va) {
        // Files of a service are read through shared memory only.
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(afd), 0, 32, 0, 139);
        rd.flags = kSyncShm;
        rd.aux[0] = static_cast<uint32_t>(sid);
        const int32_t n = usr::call_service(ring, rd);
        if (parse_mac_str(reinterpret_cast<const char*>(va), n, mac)) dfd = open_file("/data", abi::kOpenRead | abi::kOpenWrite);
    }
    close_file(afd);
    if (dfd < 0) {
        if (sid > 0) usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        return nullptr;
    }

    EtherIpcDev& d = *probe.dev;
    d.ring = &ring;
    d.data_fd = dfd;
    // Keep the control descriptor tied to this driver instance. Older
    // servers without a control endpoint still support ordinary capture.
    d.ctl_fd = open_file("/ctl", abi::kOpenWrite);
    if (d.ctl_fd >= 0) d.base.set_promisc = ipc_set_promisc;
    d.shm_id = static_cast<uint32_t>(sid);
    d.shm_va = va;
    d.base.name = "ether-ipc";
    d.base.bus = NicBus::kIsolated;
    d.base.unit = unit;
    d.base.stop = ipc_stop;
    d.base.link_up = ipc_link_up;
    for (size_t i = 0; i < 6; ++i) d.base.mac[i] = mac[i];
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame = ipc_tx_frame;
    d.base.tx_frame_direct = ipc_tx_frame_direct;
    d.base.rx_has_pending = ipc_rx_has_pending;
    d.base.rx_pop = ipc_rx_pop;
    d.base.rx_repost = ipc_rx_repost;
    return probe.done();
}

} // namespace net
