// USB service client: devices of the service behind the host controller interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb_client.h"
#include "common/mem.h"
#include "common/read_all.h"

namespace usb {
namespace {

struct Remote {
    UsbHcd    base{};
    UsbDevice dev{};
    uint32_t  id = 0;
};

abi::IoRing* g_ring = nullptr;
int32_t g_fd = -1;
uint32_t g_shm = 0;
abi::UsbRequest* g_req = nullptr; // its data follows at kUsbReqData
abi::UsbEvents* g_events = nullptr;

inline Remote* self(UsbHcd* h) { return reinterpret_cast<Remote*>(h); }
inline abi::UsbRing* ring_of(const UsbPipe* p) { return reinterpret_cast<abi::UsbRing*>(p->hc_va); }
inline uint8_t* data() { return reinterpret_cast<uint8_t*>(g_req) + abi::kUsbReqData; }

int32_t request(abi::UsbOp op, uint32_t device, uint32_t arg = 0) {
    g_req->op = op;
    g_req->device = device;
    g_req->arg = arg;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_fd), 0, abi::kUsbReqBytes, 0, 220);
    q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    q.aux[0] = g_shm;
    return usr::call_service(*g_ring, q);
}

int32_t remote_control(UsbHcd* hcd, uint8_t /*addr*/, UsbSpeed /*speed*/, uint16_t /*max_pkt*/, const SetupPacket& setup, void* buf, uint16_t len) {
    if (len > abi::kUsbCtrlMax || (len && !buf)) return -1;
    const bool in = (setup.bmRequestType & 0x80u) != 0u;
    __builtin_memcpy(g_req->setup, &setup, sizeof(g_req->setup));
    if (len && !in) __builtin_memcpy(data(), buf, len);
    const int32_t n = request(abi::UsbOp::kControl, self(hcd)->id);
    if (n > 0 && in) __builtin_memcpy(buf, data(), static_cast<uint32_t>(n) < len ? static_cast<uint32_t>(n) : len);
    return n < 0 ? -1 : n;
}

bool remote_pipe_open(UsbHcd* hcd, UsbPipe* p) {
    abi::UsbPipeInfo& i = g_req->pipe;
    i = abi::UsbPipeInfo{};
    i.ep        = static_cast<uint8_t>(p->ep_num | (p->is_in ? 0x80u : 0u));
    i.type      = p->is_isoc ? abi::kUsbIsoc : p->is_intr ? abi::kUsbIntr : abi::kUsbBulk;
    i.max_pkt   = p->max_pkt;
    i.max_burst = p->max_burst;
    i.interval  = p->interval;
    i.streams   = static_cast<uint16_t>(p->streams);
    i.slots     = p->slots;
    i.bufs      = p->bufs;
    i.buf_size  = p->buf_size;
    if (request(abi::UsbOp::kPipeOpen, self(hcd)->id) != abi::kErrOk) return false;
    const uint32_t id = i.id, shm = i.shm_id, first = i.data;
    const uintptr_t va = usr::shm_map(*g_ring, shm);
    if (!va) {
        (void)request(abi::UsbOp::kPipeClose, self(hcd)->id, id);
        return false;
    }
    p->hc_va  = va;
    p->hc_pa  = shm;
    p->hc_id  = id;
    p->buf_va = va + first;
    return true;
}

void remote_pipe_queue(UsbHcd* /*hcd*/, UsbPipe* p, uint32_t n) {
    abi::UsbRing* r = ring_of(p);
    const UsbXfer& x = p->slot(n);
    abi::UsbRing::Entry& e = r->xfer[n & (p->slots - 1u)];
    e.buf = x.buf;
    e.len = x.len;
    e.stream = x.stream;
    e.status = abi::kUsbPending;
    __atomic_store_n(&r->tail, n + 1u, __ATOMIC_SEQ_CST);
    if (!__atomic_load_n(&g_events->idle, __ATOMIC_SEQ_CST) || !__atomic_exchange_n(&g_events->idle, 0u, __ATOMIC_SEQ_CST)) return;
    static const char kNew = 0;
    (void)usr::ring_call(*g_ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_fd), reinterpret_cast<uintptr_t>(&kNew), 1, 0, 221));
}

void remote_pipe_poll(UsbHcd* /*hcd*/, UsbPipe* p) {
    const abi::UsbRing* r = ring_of(p);
    const bool gone = __atomic_load_n(&r->gone, __ATOMIC_ACQUIRE) != 0u;
    const uint32_t done = __atomic_load_n(&r->done, __ATOMIC_ACQUIRE);
    while (p->done != done && p->done != p->tail) {
        const abi::UsbRing::Entry& e = r->xfer[p->done & (p->slots - 1u)];
        UsbXfer& x = p->slot(p->done);
        x.len = e.len < x.len ? e.len : x.len;
        x.state = e.status == abi::kUsbDone ? XferState::kDone : XferState::kError;
        ++p->done;
    }
    for (; gone && p->done != p->tail; ++p->done) {
        p->slot(p->done).len = 0u;
        p->slot(p->done).state = XferState::kError;
    }
}

// Other pipes wake the caller, too.
bool remote_pipe_wait(UsbHcd* /*hcd*/, UsbPipe* p, uint32_t ms) {
    const uint32_t seen = client_arm();
    const abi::UsbRing* r = ring_of(p);
    if (__atomic_load_n(&r->gone, __ATOMIC_SEQ_CST) || __atomic_load_n(&r->done, __ATOMIC_SEQ_CST) != p->done) return false;
    return client_wait(seen, ms);
}

bool remote_pipe_reset(UsbHcd* hcd, UsbPipe* p) { return request(abi::UsbOp::kPipeReset, self(hcd)->id, p->hc_id) == abi::kErrOk; }

void remote_pipe_close(UsbHcd* hcd, UsbPipe* p) {
    (void)request(abi::UsbOp::kPipeClose, self(hcd)->id, p->hc_id);
    usr::shm_unmap(*g_ring, static_cast<uint32_t>(p->hc_pa));
}

bool has_controller(abi::IoRing& ring) {
    auto contains = [&](const char* path, const char* tag, size_t len) {
        usr::Vec<char> text;
        if (!usr::read_all(ring, path, text)) return false;
        for (size_t i = 0; i + len <= text.size(); ++i) {
            if (__builtin_memcmp(text.data() + i, tag, len) == 0) return true;
        }
        return false;
    };
    constexpr char kPciUsb[] = "cls=0c:03";
    constexpr char kA64Ohci[] = "compat=allwinner,sun50i-a64-ohci";
    return contains("/dev/pci", kPciUsb, sizeof(kPciUsb) - 1u) ||
           contains("/dev/dt", kA64Ohci, sizeof(kA64Ohci) - 1u);
}

} // namespace

bool client_attach(abi::IoRing& ring, uint32_t wait_ms) {
    if (g_events) return true;
    usr::init_heap(&ring);
    if (g_fd < 0) {
        static bool present = false, looked = false;
        if (!looked) present = has_controller(ring);
        looked = true;
        if (!present) return false;
        for (uint32_t t = 0;; t += 20u) {
            g_fd = usr::p9_open(ring, "/dev/usb/ctl", abi::kOpenRead | abi::kOpenWrite);
            if (g_fd >= 0) break;
            if (t >= wait_ms) return false;
            usb_sleep_ms(ring, 20u);
        }
    }
    g_ring = &ring;
    if (!g_req) {
        const int32_t shm = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, abi::kUsbReqBytes, 0, 224));
        const uintptr_t va = shm > 0 ? usr::shm_map(ring, static_cast<uint32_t>(shm)) : 0;
        if (!va) return false;
        g_shm = static_cast<uint32_t>(shm);
        g_req = reinterpret_cast<abi::UsbRequest*>(va);
    }
    if (request(abi::UsbOp::kAttach, 0) != abi::kErrOk) return false;
    g_events = reinterpret_cast<abi::UsbEvents*>(usr::shm_map(ring, g_req->shm_id));
    return g_events != nullptr;
}

abi::IoRing& client_ring() { return *g_ring; }

uint32_t client_generation() { return g_events ? __atomic_load_n(&g_events->devices, __ATOMIC_ACQUIRE) : 0u; }

bool client_next(uint32_t after, abi::UsbDevInfo* info) {
    if (!g_events || request(abi::UsbOp::kNext, after) != abi::kErrOk) return false;
    *info = g_req->info;
    return true;
}

UsbHcd* client_open(const abi::UsbDevInfo& info) {
    auto* r = g_events ? usr::make<Remote>() : nullptr;
    if (!r) return nullptr;
    r->id = info.id;
    r->dev = UsbDevice{info.addr, static_cast<UsbSpeed>(info.speed), info.ep0_max_pkt, info.vendor, info.product, info.dev_class,
                       info.configs, info.config};
    UsbHcd& b = r->base;
    b.name         = "usb-srv";
    b.remote       = true;
    b.ring         = g_ring;
    b.max_buf      = info.max_buf;
    b.max_streams  = info.max_streams;
    b.control_xfer = remote_control;
    b.pipe_open    = remote_pipe_open;
    b.pipe_queue   = remote_pipe_queue;
    b.pipe_poll    = remote_pipe_poll;
    b.pipe_reset   = remote_pipe_reset;
    b.pipe_close   = remote_pipe_close;
    b.pipe_wait    = remote_pipe_wait;
    return &b;
}

void client_close(UsbHcd* hcd) {
    if (!hcd) return;
    while (hcd->pipes) usb_pipe_close(hcd, hcd->pipes);
    (void)request(abi::UsbOp::kRelease, self(hcd)->id);
    usr::destroy(self(hcd));
}

const UsbDevice& client_device(const UsbHcd* hcd) { return reinterpret_cast<const Remote*>(hcd)->dev; }

bool client_read_config(UsbHcd* hcd, uint8_t index, usr::Vec<uint8_t>* out) {
    const uint16_t value = static_cast<uint16_t>((kDescConfig << 8) | index);
    uint8_t hdr[9]{};
    auto get = [&](void* buf, uint16_t len) {
        return hcd->control_xfer(hcd, 0, UsbSpeed::kFull, 0, make_setup(0x80u, kReqGetDescriptor, value, 0u, len), buf, len);
    };
    if (get(hdr, 9u) < 9) return false;
    uint16_t total = abi::rd_le16(hdr + 2);
    if (total > hcd->max_ctrl) total = hcd->max_ctrl;
    if (total < 9u || !out->resize(total)) return false;
    const int32_t n = get(out->data(), total);
    return n >= 9 && out->resize(static_cast<size_t>(n));
}

bool client_selected_config(const abi::UsbDevInfo& info, usr::Vec<uint8_t>* out) {
    UsbHcd* hcd = client_open(info);
    bool found = false;
    for (uint8_t i = 0; hcd && i < info.configs && !found; ++i) found = client_read_config(hcd, i, out) && (*out)[5] == info.config;
    if (hcd) usr::destroy(self(hcd)); // nothing to give up
    return found;
}

bool client_configure(UsbHcd* hcd, uint8_t value) {
    if (self(hcd)->dev.config_val == value) return true;
    if (request(abi::UsbOp::kConfigure, self(hcd)->id, value) != abi::kErrOk) return false;
    self(hcd)->dev.config_val = value;
    return true;
}

bool client_claim(UsbHcd* hcd, uint8_t iface, const char* driver) {
    size_t i = 0;
    for (; i + 1u < sizeof(g_req->name) && driver[i]; ++i) g_req->name[i] = driver[i];
    g_req->name[i] = '\0';
    return request(abi::UsbOp::kClaim, self(hcd)->id, iface) == abi::kErrOk;
}

bool client_reset(UsbHcd* hcd) {
    while (hcd->pipes) usb_pipe_close(hcd, hcd->pipes);
    return request(abi::UsbOp::kReset, self(hcd)->id) == abi::kErrOk;
}

bool client_present(uint32_t id) {
    abi::UsbDevInfo info{};
    return id && client_next(id - 1u, &info) && info.id == id;
}

const uint32_t* client_event() { return g_events ? &g_events->event : nullptr; }

bool client_wait(uint32_t seen, uint32_t ms) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kFutexWait, 0, reinterpret_cast<uintptr_t>(client_event()), sizeof(uint32_t), seen, 225);
    q.aux[0] = ms ? ms : 1u;
    (void)usr::ring_call(*g_ring, q);
    return __atomic_load_n(client_event(), __ATOMIC_ACQUIRE) == seen;
}

uint32_t client_arm() {
    const uint32_t seen = __atomic_load_n(&g_events->event, __ATOMIC_SEQ_CST);
    __atomic_store_n(&g_events->waiting, seen, __ATOMIC_SEQ_CST);
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // before the caller looks at its pipes
    return seen;
}

} // namespace usb
