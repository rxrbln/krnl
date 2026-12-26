// USB transfer pipes and DMA memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb.h"

namespace usb {

void (*usb_wait_hook)(abi::IoRing& ring, uint32_t ms) = nullptr;

namespace {

struct DmaBlock {
    uintptr_t va;
    uint64_t  pa;
    uint32_t  len;
    bool      used, uncached;
    DmaBlock* next;
};
DmaBlock* g_dma = nullptr;

#if defined(__x86_64__) || defined(__aarch64__) || defined(__riscv) || defined(__powerpc64__)
constexpr uintptr_t kDmaWindow = static_cast<uintptr_t>(0x0000001008000000ULL);
#elif defined(__mips64)
constexpr uintptr_t kDmaWindow = static_cast<uintptr_t>(0x00000010002A0000ULL);
#elif defined(__i386__)
constexpr uintptr_t kDmaWindow = 0x18000000u;
#else
constexpr uintptr_t kDmaWindow = 0x102A0000u; // 4 MiB user window
#endif
constexpr uintptr_t kDmaStep = 0x2000u; // multiple of every page size

UsbPipe* find_pipe(UsbHcd* hcd, uint8_t addr, uint8_t ep, bool is_in) {
    for (UsbPipe* p = hcd->pipes; p; p = p->next) {
        if (p->dev_addr == addr && p->ep_num == ep && p->is_in == is_in) return p;
    }
    return nullptr;
}

// Single-buffer pipe behind the synchronous calls, opened on first use.
UsbPipe* sync_pipe(UsbHcd* hcd, const UsbDevice& dev, uint8_t ep, bool is_in, uint16_t max_pkt) {
    if (UsbPipe* p = find_pipe(hcd, dev.addr, ep, is_in)) return p;
    auto* p = static_cast<UsbPipe*>(usr::malloc(sizeof(UsbPipe)));
    if (!p) return nullptr;
    *p = UsbPipe{};
    p->on_heap  = true;
    usb_pipe_endpoint(p, dev, ep, is_in, max_pkt);
    p->slots    = 2;
    p->bufs     = 1;
    // Keep large bulk data stages in as few descriptors as the controller
    // allows. A smaller DMA allocation can still work under memory pressure.
    for (uint32_t size = hcd->max_buf; size >= 4096; size /= 2) {
        p->buf_size = size;
        if (usb_pipe_open(hcd, p)) return p;
    }
    usr::free(p);
    return nullptr;
}

} // namespace

uintptr_t usb_dma_alloc(abi::IoRing& ring, uint32_t len, uint64_t* pa, uint64_t limit, bool uncached) {
    usr::init_heap(&ring);
    len = (len + static_cast<uint32_t>(kDmaStep) - 1u) & ~(static_cast<uint32_t>(kDmaStep) - 1u);
    for (DmaBlock* b = g_dma; b; b = b->next) {
        if (b->used || b->uncached != uncached || b->len < len || b->pa + b->len > limit) continue;
        __builtin_memset(reinterpret_cast<void*>(b->va), 0, b->len);
        b->used = true;
        *pa = b->pa;
        return b->va;
    }
    auto* b = static_cast<DmaBlock*>(usr::malloc(sizeof(DmaBlock)));
    if (!b) return 0;
    static uintptr_t next_va = kDmaWindow;
    uint64_t got = 0;
    for (;;) {
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, next_va, len, uncached ? abi::kDmaUncached : 0u, 203);
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&got);
        const int32_t rc = usr::ring_call(ring, sqe);
        if (rc == abi::kErrOk) break;
        if (rc != abi::kErrExists) {
            usr::free(b);
            return 0;
        }
        next_va += kDmaStep;
    }
    *b = DmaBlock{next_va, got, len, got + len <= limit, uncached, g_dma};
    g_dma = b;
    next_va += len;
    if (!b->used) return 0; // out of the controller's reach; kept for one without the limit
    *pa = got;
    return b->va;
}

void usb_dma_free(uintptr_t va) {
    for (DmaBlock* b = g_dma; b; b = b->next) {
        if (va >= b->va && va - b->va < b->len) b->used = false; // aligned buffers may start inside their block
    }
}

void usb_dma_sync(const UsbHcd* hcd, uintptr_t va, uint32_t len) {
    if (hcd->dma_syncs && len) (void)usr::ring_call(*hcd->ring, usr::make_sqe(abi::OpCode::kAdvise, 0, va, len, abi::kAdvCacheFlush, 204));
}

bool usb_dma_can_sync(abi::IoRing& ring) {
    uint64_t pa = 0;
    const uintptr_t va = usb_dma_alloc(ring, 64u, &pa);
    if (!va) return false;
    const bool can = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kAdvise, 0, va, 64u, abi::kAdvCacheFlush, 204)) == abi::kErrOk;
    usb_dma_free(va);
    return can;
}

void usb_pipe_endpoint(UsbPipe* p, const UsbDevice& dev, uint8_t ep, bool is_in, uint16_t max_pkt) {
    p->dev_addr    = dev.addr;
    p->speed       = dev.speed;
    p->ep0_max_pkt = dev.ep0_max_pkt;
    p->ep_num      = ep;
    p->is_in       = is_in;
    p->max_pkt     = max_pkt;
}

bool usb_pipe_open(UsbHcd* hcd, UsbPipe* p) {
    if (!hcd->pipe_open || !p->slots || (p->slots & (p->slots - 1u)) || !p->bufs || !p->buf_size || p->buf_size > hcd->max_buf ||
        (p->buf_size & (p->buf_size - 1u)) || p->streams > hcd->max_streams || (p->streams && (p->is_intr || p->is_isoc))) return false;
    p->tail = p->done = p->head = 0;
    p->xfer = static_cast<UsbXfer*>(usr::malloc(p->slots * sizeof(UsbXfer)));
    p->own_buf = !p->buf_va && !hcd->remote;
    if (p->own_buf) {
        const uint32_t align = p->buf_size > 4096u ? p->buf_size : 0u;
        p->buf_va = usb_dma_alloc(*hcd->ring, p->bufs * p->buf_size + align, &p->buf_pa, hcd->dma_limit);
        if (p->buf_va && align) {
            const uint32_t skip = static_cast<uint32_t>(-p->buf_pa) & (align - 1u);
            p->buf_va += skip;
            p->buf_pa += skip;
        }
    }
    if (!p->xfer || (!p->buf_va && !hcd->remote) || !hcd->pipe_open(hcd, p)) {
        usr::free(p->xfer);
        usr::free(p->hc_streams);
        if (p->own_buf) usb_dma_free(p->buf_va);
        p->xfer = nullptr;
        p->hc_streams = nullptr;
        p->buf_va = 0;
        return false;
    }
    p->next = hcd->pipes;
    hcd->pipes = p;
    return true;
}

void usb_pipe_close(UsbHcd* hcd, UsbPipe* p) {
    if (!p->xfer) return;
    hcd->pipe_close(hcd, p);
    for (UsbPipe** at = &hcd->pipes; *at; at = &(*at)->next) {
        if (*at != p) continue;
        *at = p->next;
        break;
    }
    if (!hcd->remote) usb_dma_free(p->hc_va);
    if (p->own_buf) usb_dma_free(p->buf_va);
    usr::free(p->xfer);
    usr::free(p->hc_streams);
    if (p->on_heap) usr::free(p); else *p = UsbPipe{};
}

bool usb_pipe_submit(UsbHcd* hcd, UsbPipe* p, uint32_t buf, uint32_t len, uint32_t stream) {
    if (p->tail - p->head >= p->slots || (buf != kNoBuf && (buf >= p->bufs || len > p->buf_size)) || stream > p->streams ||
        (p->streams && !stream)) return false;
    p->slot(p->tail) = UsbXfer{buf, buf == kNoBuf ? 0u : len, 0u, XferState::kPending, static_cast<uint16_t>(stream)};
    if (hcd->dma_syncs && buf != kNoBuf) usb_dma_sync(hcd, reinterpret_cast<uintptr_t>(p->data(buf)), len);
    hcd->pipe_queue(hcd, p, p->tail++);
    return true;
}

bool usb_pipe_next(UsbHcd* hcd, UsbPipe* p, UsbXfer* out) {
    if (p->head == p->done) hcd->pipe_poll(hcd, p);
    if (p->head == p->done) return false;
    *out = p->slot(p->head++);
    if (hcd->dma_syncs && p->is_in && out->buf != kNoBuf) usb_dma_sync(hcd, reinterpret_cast<uintptr_t>(p->data(out->buf)), out->len);
    return true;
}

bool usb_pipe_wait(UsbHcd* hcd, UsbPipe* p, uint32_t ms) {
    if (hcd->pipe_wait) return hcd->pipe_wait(hcd, p, ms);
    usb_sleep_ms(*hcd->ring, ms);
    return true;
}

bool usb_pipe_recover(UsbHcd* hcd, UsbPipe* p) {
    if (!hcd->pipe_reset(hcd, p)) return false;
    p->tail = p->done = p->head = 0;
    const uint16_t ep = static_cast<uint16_t>(p->ep_num | (p->is_in ? 0x80u : 0u));
    return hcd->control_xfer(hcd, p->dev_addr, p->speed, p->ep0_max_pkt,
                             make_setup(0x02u, kReqClearFeature, 0u, ep, 0u), nullptr, 0u) >= 0;
}

bool usb_clear_halt(UsbHcd* hcd, const UsbDevice& dev, uint8_t ep, bool is_in, uint16_t max_pkt) {
    UsbPipe* p = sync_pipe(hcd, dev, ep, is_in, max_pkt);
    return p && usb_pipe_recover(hcd, p);
}

constexpr uint32_t kBulkTimeoutMs = 20000; // a drive may take 10 to 15 s to spin up

int32_t usb_bulk_xfer(UsbHcd* hcd, const UsbDevice& dev, uint8_t ep, bool is_in, uint16_t max_pkt, void* buf, uint32_t len) {
    if (len && !buf) return -1;
    UsbPipe* p = sync_pipe(hcd, dev, ep, is_in, max_pkt);
    if (!p) return -1;
    auto* bytes = static_cast<uint8_t*>(buf);
    uint32_t done = 0;
    while (done < len) {
        const uint32_t chunk = len - done < p->buf_size ? len - done : p->buf_size;
        if (!is_in) __builtin_memcpy(p->data(0), bytes + done, chunk);
        UsbXfer x{};
        bool got = usb_pipe_submit(hcd, p, 0, chunk) && usb_pipe_next(hcd, p, &x);
        for (uint32_t ms = 0; !got && ms < kBulkTimeoutMs;) {
            usr::still_working(*hcd->ring);
            if (usb_pipe_wait(hcd, p, 10u)) ms += 10u;
            got = usb_pipe_next(hcd, p, &x);
        }
        if (!got || x.state != XferState::kDone) {
            (void)usb_pipe_recover(hcd, p);
            return -1;
        }
        if (is_in) __builtin_memcpy(bytes + done, p->data(0), x.len);
        done += x.len;
        if (x.len < chunk) break;
    }
    return static_cast<int32_t>(done);
}

} // namespace usb
