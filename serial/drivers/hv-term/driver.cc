// Terminal of a hypervisor, which only the kernel reaches (/dev/hvterm)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "drivers/serial_drv.h"

namespace serial {
namespace {

struct HvTerm : SerialDev {
    abi::IoRing* ring = nullptr;
    int32_t fd = -1, at = 0, end = 0;
    char in[64];

    int32_t transfer(abi::OpCode op, const char* text, size_t n) const {
        return usr::ring_call(*ring, usr::make_sqe(op, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(text), n, 0, 121));
    }
};

Tx hv_tx(SerialDev* self, uint8_t c) {
    const char text = static_cast<char>(c);
    return static_cast<HvTerm*>(self)->transfer(abi::OpCode::kWrite, &text, 1) == 1 ? Tx::kSent : Tx::kGone;
}

bool hv_rx(SerialDev* self, uint8_t* out) {
    auto* d = static_cast<HvTerm*>(self);
    if (d->at >= d->end) d->at = 0, d->end = d->transfer(abi::OpCode::kRead, d->in, sizeof(d->in));
    if (d->at >= d->end) return false;
    *out = static_cast<uint8_t>(d->in[d->at++]);
    return true;
}

} // namespace

SerialDev* probe_hv_term(abi::IoRing& ring) {
    const int32_t fd = usr::p9_open(ring, "/dev/hvterm", abi::kOpenRead | abi::kOpenWrite);
    auto* d = fd >= 0 ? usr::make<HvTerm>() : nullptr;
    if (!d) return nullptr;
    d->name = "hv-term";
    d->ring = &ring;
    d->fd = fd;
    d->tx = hv_tx;
    d->rx = hv_rx;
    return d;
}

} // namespace serial
