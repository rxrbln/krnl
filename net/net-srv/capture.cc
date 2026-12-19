// Passive, per-open packet capture at the interface boundary
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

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
    size_t head = 0, used = 0;
    uint8_t data[kBuffer];

    void append(const void* src, size_t n) {
        const size_t at = (head + used) % kBuffer;
        const size_t first = n < kBuffer - at ? n : kBuffer - at;
        copy_bytes(data + at, src, first);
        if (first < n) copy_bytes(data, static_cast<const uint8_t*>(src) + first, n - first);
        used += n;
    }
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

// Only the first and last requests change the device. A failed reset must
// never extend the lifetime of a reader or expose extra frames to its peers.
static int32_t set_promisc(Capture* c, bool on) {
    Iface* i = c->ifc;
    if (c->promisc == on) return abi::kErrOk;
    if (!i->nic || !i->nic->set_promisc) return abi::kErrNotImpl;
    if (on) {
        if (!i->promisc_readers) {
            const int32_t rc = i->nic->set_promisc(i->nic, g_ring, true);
            // Unsupported devices did not change their receive filter.
            if (rc == abi::kErrNotImpl) return rc;
            i->restore_filter = rc != abi::kErrOk;
            if (rc != abi::kErrOk) return rc;
        }
        ++i->promisc_readers;
        c->promisc = true;
    } else {
        c->promisc = false;
        if (!--i->promisc_readers) {
            const int32_t rc = i->nic->set_promisc(i->nic, g_ring, false);
            i->restore_filter = rc != abi::kErrOk;
            return rc;
        }
    }
    return abi::kErrOk;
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
    const auto link = ifc->kind == IfKind::kLoopback ? abi::CaptureLink::kRawIp : abi::CaptureLink::kEthernet;
    // The device filter is shared and can be approximate. Apply the reader's
    // own destination check before charging its queue or drop counter.
    const bool other = direction == abi::CaptureDirection::kRx && len >= 6 &&
                       !(data[0] & 1u) && __builtin_memcmp(data, ifc->mac, 6) != 0;
    if (other && !ifc->promisc_readers) return;
    const uint64_t us = usr::clock_us(g_ring);
    for (Capture* c = ifc->captures; c; c = c->next) {
        if (other && !c->promisc) continue;
        const uint32_t n = len < c->snaplen ? static_cast<uint32_t>(len) : c->snaplen;
        if (sizeof(abi::CaptureHeader) + n > kBuffer - c->used) {
            ++c->dropped;
            continue;
        }
        const abi::CaptureHeader h{us, static_cast<uint32_t>(len), n, c->dropped, 1, link, direction, 0};
        c->append(&h, sizeof(h));
        c->append(data, n);
    }
}

uint32_t capture_events(const Capture* c) {
    return (c->used ? abi::kPollIn : 0u) | (c->ifc ? abi::kPollOut : abi::kPollHup);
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
    if (n > c->used) n = c->used;
    const size_t first = n < kBuffer - c->head ? n : kBuffer - c->head;
    copy_bytes(dst, c->data + c->head, first);
    if (first < n) copy_bytes(dst + first, c->data, n - first);
    c->head = (c->head + n) % kBuffer;
    c->used -= n;
    return static_cast<int32_t>(n);
}

} // namespace net
