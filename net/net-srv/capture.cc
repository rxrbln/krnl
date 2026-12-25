// Passive, per-open packet capture at the interface boundary
// SPDX-License-Identifier: GPL-2.0-only

#include "byte_ring.h"

namespace net {

namespace {

constexpr size_t kBuffer = 128 * 1024;
constexpr uint32_t kMaxSnaplen = 65535;
constexpr size_t kMaxReaders = 8; // bound both memory and work per frame across all interfaces
size_t g_readers = 0;

}

// Only net-srv touches the queue. Commit whole records but allow arbitrary read sizes.
struct Capture {
    Iface* ifc = nullptr;
    Capture* next = nullptr;
    bool promisc = false;
    uint32_t snaplen = kMaxSnaplen, dropped = 0;
    ByteRing<kBuffer> ring;
};

int32_t capture_open(Iface* ifc, Capture** out) {
    if (g_readers >= kMaxReaders) return abi::kErrBusy;
    Capture* c = make<Capture>();
    if (!c) return abi::kErrNoMem;
    c->ifc = ifc;
    c->next = ifc->captures;
    ifc->captures = c;
    ++g_readers;
    *out = c;
    return abi::kErrOk;
}

static int32_t set_promisc(Capture* c, bool on) {
    if (c->promisc == on) return abi::kErrOk;
    const int32_t rc = iface_promisc(c->ifc, on);
    if (rc == abi::kErrOk || !on) c->promisc = on;
    return rc;
}

void capture_close(Capture* c) {
    if (c->ifc) {
        (void)set_promisc(c, false);
        Capture** link = &c->ifc->captures;
        while (*link != c) link = &(*link)->next;
        *link = c->next;
    }
    --g_readers;
    destroy(c);
}

// Keep queued bytes readable until EOF. Reusing the interface name must not reconnect old readers.
void capture_detach(Iface* ifc) {
    while (Capture* c = ifc->captures) {
        (void)set_promisc(c, false);
        ifc->captures = c->next;
        c->next = nullptr;
        c->ifc = nullptr;
    }
}

void capture_packet(Iface* ifc, const uint8_t* data, size_t len, abi::CaptureDirection direction) {
    const auto link = ifc->ether() ? abi::CaptureLink::kEthernet : abi::CaptureLink::kRawIp;
    // The device filter is shared and can be approximate. Apply the reader's
    // own destination check before charging its queue or drop counter.
    const bool other = ifc->ether() && direction == abi::CaptureDirection::kRx && len >= 6 &&
                       !(data[0] & 1u) && __builtin_memcmp(data, ifc->bond_master ? ifc->bond_master->mac : ifc->mac, 6) != 0;
    if (other && !ifc->promisc_readers) return;
    const uint64_t us = usr::clock_us(g_ring);
    for (Capture* c = ifc->captures; c; c = c->next) {
        if (other && !c->promisc) continue;
        const uint32_t n = len < c->snaplen ? static_cast<uint32_t>(len) : c->snaplen;
        if (sizeof(abi::CaptureHeader) + n > c->ring.room()) {
            ++c->dropped;
            continue;
        }
        const abi::CaptureHeader h{us, static_cast<uint32_t>(len), n, c->dropped, 1, link, direction, 0};
        c->ring.append(&h, sizeof(h));
        c->ring.append(data, n);
    }
}

uint32_t capture_events(const Capture* c) {
    return (c->ring.used() ? abi::kPollIn : 0u) | (c->ifc ? abi::kPollOut : abi::kPollHup);
}

int32_t capture_configure(Capture* c, const char* cmd, size_t n) {
    if (!c->ifc) return abi::kErrReset;
    Words words(cmd, n);
    const char* s;
    size_t len;
    uint32_t value;
    if (words.next_is("promisc")) {
        const bool on = words.next_is("on");
        if ((!on && !words.next_is("off")) || words.next(&s, &len)) return abi::kErrInval;
        const int32_t rc = set_promisc(c, on);
        return rc == abi::kErrOk ? static_cast<int32_t>(n) : rc;
    }
    if (!words.next_is("snaplen") || !words.next(&s, &len) || !parse_num(s, len, kMaxSnaplen, &value) ||
        !value || words.next(&s, &len)) return abi::kErrInval;
    c->snaplen = value;
    return static_cast<int32_t>(n);
}

int32_t capture_read(Capture* c, uint8_t* dst, size_t n) {
    if (n > c->ring.used()) n = c->ring.used();
    c->ring.peek(0, dst, n);
    c->ring.consume(n);
    return static_cast<int32_t>(n);
}

} // namespace net
