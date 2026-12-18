// USB 1.1 OHCI host controller driver (control, queued bulk/interrupt/isochronous pipes)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb.h"

// Native OHCI 1.0a USB 1.1 Host Controller Driver (PCI cls=0C:03 prog_if=0x10).
// Supports Apple PowerMac Mac99 KeyLargo (106b:0019/003f), QEMU pci-ohci, and NVIDIA nForce3 (10de:00e7).
// Endian-clean (little-endian MMIO & descriptors on both LE x86/ARM/RISC-V and BE PowerPC).

namespace usb {
namespace {

constexpr uintptr_t kOhciRevision     = 0x00;
constexpr uintptr_t kOhciControl      = 0x04;
constexpr uintptr_t kOhciCmdStatus    = 0x08;
constexpr uintptr_t kOhciIntrStatus   = 0x0C;
constexpr uintptr_t kOhciIntrEnable   = 0x10;
constexpr uintptr_t kOhciIntrDisable  = 0x14;
constexpr uintptr_t kOhciHcca         = 0x18;
constexpr uintptr_t kOhciCtrlHeadEd   = 0x20;
constexpr uintptr_t kOhciCtrlCurEd    = 0x24;
constexpr uintptr_t kOhciBulkHeadEd   = 0x28;
constexpr uintptr_t kOhciBulkCurEd    = 0x2C;
constexpr uintptr_t kOhciFmInterval   = 0x34;
constexpr uintptr_t kOhciPeriodicSt   = 0x40;
constexpr uint32_t  kOhciCtrlRwc      = 1u << 9; // remote wakeup connected, set by the firmware
constexpr uintptr_t kOhciRhDescA      = 0x48;
constexpr uintptr_t kOhciRhStatus     = 0x50;
constexpr uintptr_t kOhciRhPortStatus = 0x54;

constexpr uint32_t kOhciCtrlPle  = 1u << 2;
constexpr uint32_t kOhciCtrlIe   = 1u << 3;
constexpr uint32_t kOhciCtrlCle  = 1u << 4;
constexpr uint32_t kOhciCtrlBle  = 1u << 5;
constexpr uint32_t kOhciCtrlOper = 2u << 6;
constexpr uint32_t kOhciCtrlIr   = 1u << 8;

constexpr uint32_t kOhciCmdHcr   = 1u << 0;
constexpr uint32_t kOhciCmdClf   = 1u << 1;
constexpr uint32_t kOhciCmdBlf   = 1u << 2;
constexpr uint32_t kOhciCmdOcr   = 1u << 3;

constexpr uint32_t kOhciIntrWdh  = 1u << 1;
constexpr uint32_t kOhciIntrMie  = 1u << 31;

struct [[gnu::packed]] OhciHcca {
    uint32_t int_table[32];
    uint16_t frame_num;
    uint16_t pad1;
    uint32_t done_head;
    uint8_t  reserved[120];
};
static_assert(sizeof(OhciHcca) == 256);

struct [[gnu::packed]] OhciEd {
    uint32_t flags;
    uint32_t tail_p;
    uint32_t head_p;
    uint32_t next_ed;
};
static_assert(sizeof(OhciEd) == 16);

struct [[gnu::packed]] OhciTd {
    uint32_t flags;
    uint32_t cbp;
    uint32_t next_td;
    uint32_t be;
};
static_assert(sizeof(OhciTd) == 16);

struct [[gnu::packed]] OhciIsoTd {
    uint32_t flags;
    uint32_t bp0;
    uint32_t next_td;
    uint32_t be;
    uint16_t offset_psw[8];
};
static_assert(sizeof(OhciIsoTd) == 32);

constexpr size_t kOhciCtrlTds = 3; // setup, data, status
constexpr uint32_t kSkip = 1u << 14, kHalt = 1u;
constexpr uint32_t kPage = 4096;

struct OhciDmaMem {
    OhciHcca  hcca;                     // 0x000..0x0FF (256-byte aligned)
    OhciEd    ctrl_ed;
    OhciEd    isoc_head;                // every frame: start of the isochronous endpoints, end of the interrupt list
    OhciTd    dummy_td;
    OhciTd    ctrl_tds[kOhciCtrlTds];
    uint8_t   setup_buf[8];
    alignas(kPage) uint8_t data_buf[kPage];
};
static_assert(sizeof(OhciDmaMem) == 2 * kPage);

// Page of a pipe: the endpoint descriptor, then a ring of transfer descriptors whose last one stays empty.
constexpr uint32_t kTdStart = 32;

struct OhciDev {
    UsbHcd       base;
    uintptr_t    mmio = 0;
    OhciDmaMem*  dma = nullptr;
    uint32_t     dma_pa = 0;
};

inline uint32_t r32(uintptr_t base, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(base + off));
}
inline void w32(uintptr_t base, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
    usb_mb();
}

inline uint32_t dma_off(const OhciDev* d, const void* ptr) {
    return d->dma_pa + static_cast<uint32_t>(
        reinterpret_cast<uintptr_t>(ptr) - reinterpret_cast<uintptr_t>(d->dma));
}

bool ohci_port_connected(UsbHcd* hcd, uint8_t port) {
    const auto* d = reinterpret_cast<const OhciDev*>(hcd);
    return port < hcd->num_ports && (r32(d->mmio, kOhciRhPortStatus + static_cast<uintptr_t>(port) * 4u) & 1u) != 0u;
}

bool ohci_port_changed(UsbHcd* hcd, uint8_t port) {
    const uintptr_t reg = kOhciRhPortStatus + static_cast<uintptr_t>(port) * 4u;
    const auto* d = reinterpret_cast<const OhciDev*>(hcd);
    if (!(r32(d->mmio, reg) & (1u << 16))) return false;
    w32(d->mmio, reg, 1u << 16);
    return true;
}

bool ohci_port_reset(UsbHcd* hcd, uint8_t port, UsbSpeed* out_speed) {
    auto* d = reinterpret_cast<OhciDev*>(hcd);
    if (port >= d->base.num_ports) return false;
    const uintptr_t reg = kOhciRhPortStatus + static_cast<uintptr_t>(port) * 4u;

    // Power port and check CCS (bit 0)
    w32(d->mmio, reg, 1u << 8); // SetPortPower
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((r32(d->mmio, reg) & 1u) != 0u) break;
    }
    if ((r32(d->mmio, reg) & 1u) == 0u) return false;

    // Clear CSC, issue Port Reset (PRS = bit 4)
    w32(d->mmio, reg, 1u << 16);
    w32(d->mmio, reg, 1u << 4);
    for (uint32_t spin = 0; spin < 500000u; ++spin) {
        const uint32_t st = r32(d->mmio, reg);
        if ((st & (1u << 20)) != 0u || (st & (1u << 4)) == 0u) break;
    }
    w32(d->mmio, reg, (1u << 20) | (1u << 16)); // Clear PRSC & CSC
    w32(d->mmio, reg, 1u << 1);                 // SetPortEnable

    const uint32_t st = r32(d->mmio, reg);
    if ((st & 1u) == 0u || (st & 2u) == 0u) return false;
    if (out_speed) *out_speed = ((st & (1u << 9)) != 0u) ? UsbSpeed::kLow : UsbSpeed::kFull;
    return true;
}

int32_t ohci_control_xfer(UsbHcd* hcd, uint8_t addr, UsbSpeed speed, uint16_t max_pkt,
                          const SetupPacket& setup, void* data, uint16_t len) {
    auto* d = reinterpret_cast<OhciDev*>(hcd);
    if (len > sizeof(d->dma->data_buf) || max_pkt == 0u) return -1;
    const bool dir_in = (setup.bmRequestType & 0x80u) != 0u;

    // Copy SETUP packet and optional OUT data into DMA page
    const auto* sp = reinterpret_cast<const uint8_t*>(&setup);
    for (size_t i = 0; i < 8u; ++i) d->dma->setup_buf[i] = sp[i];
    if (!dir_in && data && len > 0u) {
        const auto* src = static_cast<const uint8_t*>(data);
        for (uint16_t i = 0; i < len; ++i) d->dma->data_buf[i] = src[i];
    }

    auto set_td = [&](size_t idx, uint32_t dp, uint32_t toggle, uint32_t cbp, uint32_t be, uint32_t next_pa) {
        OhciTd& td = d->dma->ctrl_tds[idx];
        const uint32_t flags = (0xFu << 28) | ((2u | (toggle & 1u)) << 24) |
                               (7u << 21) | (dp << 19) | (1u << 18); // R=1, DI=7, CC=NotAccessed
        td.flags   = abi::cpu_to_le32(flags);
        td.cbp     = abi::cpu_to_le32(cbp);
        td.next_td = abi::cpu_to_le32(next_pa);
        td.be      = abi::cpu_to_le32(be);
    };

    const uint32_t dummy_pa = dma_off(d, &d->dma->dummy_td);
    const uint32_t setup_pa = dma_off(d, d->dma->setup_buf);
    const uint32_t data_pa  = dma_off(d, d->dma->data_buf);
    size_t n = 0;

    // 1. SETUP TD (DATA0, DP=0)
    set_td(n, 0u, 0u, setup_pa, setup_pa + 7u, dma_off(d, &d->dma->ctrl_tds[n + 1u]));
    ++n;

    // 2. DATA TD, as many packets as it takes: the controller toggles DATA1, DATA0, ... and a short one ends it
    const size_t data_idx = n;
    if (len > 0u) {
        set_td(n, dir_in ? 2u : 1u, 1u, data_pa, data_pa + len - 1u, dma_off(d, &d->dma->ctrl_tds[n + 1u]));
        ++n;
    }

    // 3. STATUS TD (DATA1, opposite direction, 0 bytes)
    const uint32_t status_dp = (len > 0u && dir_in) ? 1u : 2u;
    set_td(n, status_dp, 1u, 0u, 0u, dummy_pa);
    const size_t last_idx = n++;

    // Configure Control ED
    const uint32_t ed_flags = (static_cast<uint32_t>(addr) & 0x7Fu) |
                              (0u << 7) |
                              (0u << 11) |
                              ((speed == UsbSpeed::kLow ? 1u : 0u) << 13) |
                              ((static_cast<uint32_t>(max_pkt) & 0x7FFu) << 16);
    d->dma->ctrl_ed.flags   = abi::cpu_to_le32(ed_flags | (1u << 14)); // sKip=1 while linking
    d->dma->ctrl_ed.tail_p  = abi::cpu_to_le32(dummy_pa);
    d->dma->ctrl_ed.head_p  = abi::cpu_to_le32(dma_off(d, &d->dma->ctrl_tds[0]));
    d->dma->ctrl_ed.next_ed = 0u;
    usb_mb();
    d->dma->ctrl_ed.flags   = abi::cpu_to_le32(ed_flags); // Clear sKip
    usb_mb();

    w32(d->mmio, kOhciCtrlHeadEd, dma_off(d, &d->dma->ctrl_ed));
    w32(d->mmio, kOhciCtrlCurEd,  0u);
    w32(d->mmio, kOhciCmdStatus,  kOhciCmdClf);

    bool ok = false;
    for (uint32_t t = 0; t < 4096u + 500u; ++t) {
        const uint32_t hp = abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(&d->dma->ctrl_ed.head_p));
        ok = (hp & ~0xFu) == dummy_pa && !(hp & kHalt);
        if (ok || (hp & kHalt)) break;
        if (t < 4096u) usb_delay(*hcd->ring, 1u); else usb_sleep_ms(*hcd->ring, 10u);
    }

    // Stop ED
    d->dma->ctrl_ed.flags = abi::cpu_to_le32(ed_flags | kSkip);
    usb_mb();
    if (!ok) {
        usb_sleep_ms(*hcd->ring, 2u); // takes effect with the next frame
        return -1;
    }
    const uint32_t st_cc = (abi::le32_to_cpu(d->dma->ctrl_tds[last_idx].flags) >> 28) & 0xFu;
    if (st_cc != 0u) return -1;

    const uint32_t end = len ? abi::le32_to_cpu(d->dma->ctrl_tds[data_idx].cbp) : 0u; // 0 = all of it
    const uint32_t got = end ? end - data_pa : len;
    if (dir_in && data) __builtin_memcpy(data, d->dma->data_buf, got);
    return static_cast<int32_t>(got);
}

inline OhciEd* ed_of(const UsbPipe* p) { return reinterpret_cast<OhciEd*>(p->hc_va); }
inline uint32_t td_size(const UsbPipe* p) { return p->is_isoc ? sizeof(OhciIsoTd) : sizeof(OhciTd); }
inline uint32_t td_pa(const UsbPipe* p, uint32_t i) { return static_cast<uint32_t>(p->hc_pa) + kTdStart + i * td_size(p); }
template <class T> T* td_of(const UsbPipe* p, uint32_t i) { return reinterpret_cast<T*>(p->hc_va + kTdStart + i * sizeof(T)); }
inline uint32_t peek(const uint32_t& v) { return abi::le32_to_cpu(*const_cast<const volatile uint32_t*>(&v)); }
inline void poke(uint32_t& v, uint32_t x) {
    usb_mb();
    *const_cast<volatile uint32_t*>(&v) = abi::cpu_to_le32(x);
    usb_mb();
}

void start_pipe(UsbPipe* p) {
    __builtin_memset(reinterpret_cast<void*>(p->hc_va), 0, kPage);
    OhciEd* ed = ed_of(p);
    p->hc_enq = 0;
    ed->tail_p = ed->head_p = abi::cpu_to_le32(td_pa(p, 0));
    ed->flags = abi::cpu_to_le32(p->dev_addr | (static_cast<uint32_t>(p->ep_num) << 7) | ((p->is_in ? 2u : 1u) << 11) |
                                 (p->speed == UsbSpeed::kLow ? 1u << 13 : 0u) | (p->is_isoc ? 1u << 15 : 0u) |
                                 (static_cast<uint32_t>(p->max_pkt) << 16));
}

void link_pipe(OhciDev* d, UsbPipe* p) {
    const uint32_t pa = static_cast<uint32_t>(p->hc_pa);
    OhciEd* ed = ed_of(p);
    if (p->is_isoc) {
        ed->next_ed = d->dma->isoc_head.next_ed;
        poke(d->dma->isoc_head.next_ed, pa);
    } else if (p->is_intr) { // visited every eight frames
        ed->next_ed = d->dma->hcca.int_table[0];
        for (uint32_t i = 0; i < 32u; i += 8u) poke(d->dma->hcca.int_table[i], pa);
    } else {
        ed->next_ed = abi::cpu_to_le32(r32(d->mmio, kOhciBulkHeadEd));
        w32(d->mmio, kOhciBulkHeadEd, pa);
    }
}

// Afterwards the controller holds no reference to the pipe.
void unlink_pipe(OhciDev* d, UsbPipe* p) {
    OhciEd* ed = ed_of(p);
    const uint32_t pa = static_cast<uint32_t>(p->hc_pa), next = peek(ed->next_ed);
    auto relink = [&](uint32_t& at) { if (peek(at) == pa) poke(at, next); };
    poke(ed->flags, peek(ed->flags) | kSkip);
    const bool bulk = !p->is_isoc && !p->is_intr;
    const uint32_t ctl = r32(d->mmio, kOhciControl);
    if (bulk) w32(d->mmio, kOhciControl, ctl & ~kOhciCtrlBle);
    usb_sleep_ms(*d->base.ring, 2u); // both take effect with the next frame
    for (UsbPipe* o = d->base.pipes; o; o = o->next) if (o != p && o->hc_va) relink(ed_of(o)->next_ed);
    if (bulk) {
        if (r32(d->mmio, kOhciBulkHeadEd) == pa) w32(d->mmio, kOhciBulkHeadEd, next);
        if (r32(d->mmio, kOhciBulkCurEd) == pa) w32(d->mmio, kOhciBulkCurEd, next);
        w32(d->mmio, kOhciControl, ctl);
        return;
    }
    relink(d->dma->isoc_head.next_ed);
    for (uint32_t i = 0; i < 32u; i += 8u) relink(d->dma->hcca.int_table[i]);
    usb_sleep_ms(*d->base.ring, 2u);
}

bool ohci_pipe_open(UsbHcd* hcd, UsbPipe* p) {
    if (!p->ep_num || p->ep_num > 15u || p->dev_addr > 127u || p->speed > UsbSpeed::kFull || !p->max_pkt || p->max_pkt > 1023u ||
        (p->slots + 1u) * td_size(p) > kPage - kTdStart) return false;
    p->hc_va = usb_dma_alloc(*hcd->ring, kPage, &p->hc_pa, hcd->dma_limit);
    if (!p->hc_va) return false;
    start_pipe(p);
    link_pipe(reinterpret_cast<OhciDev*>(hcd), p);
    return true;
}

void ohci_pipe_queue(UsbHcd* hcd, UsbPipe* p, uint32_t n) {
    auto* d = reinterpret_cast<OhciDev*>(hcd);
    UsbXfer& t = p->slot(n);
    const uint32_t at = p->hc_enq, next = at == p->slots ? 0u : at + 1u;
    const uint32_t pa = t.len ? static_cast<uint32_t>(p->data_pa(t.buf)) : 0u;
    p->hc_enq = next;
    t.hw = at;
    if (p->is_isoc) {
        // One packet per frame; after a pause the next frames that can still be reached
        const uint16_t now = abi::le16_to_cpu(*const_cast<volatile uint16_t*>(&d->dma->hcca.frame_num));
        if (p->done == n || static_cast<int16_t>(p->hc_cycle - now) < 2) p->hc_cycle = static_cast<uint16_t>(now + 2u);
        auto* td = td_of<OhciIsoTd>(p, at);
        td->flags = abi::cpu_to_le32((0xFu << 28) | (p->hc_cycle & 0xFFFFu));
        td->bp0 = abi::cpu_to_le32(pa & ~(kPage - 1u));
        td->next_td = abi::cpu_to_le32(td_pa(p, next));
        td->be = abi::cpu_to_le32(pa + t.len - 1u);
        td->offset_psw[0] = abi::cpu_to_le16(static_cast<uint16_t>(0xE000u | (pa & (kPage - 1u))));
        p->hc_cycle = static_cast<uint16_t>(p->hc_cycle + 1u);
    } else {
        auto* td = td_of<OhciTd>(p, at);
        td->flags = abi::cpu_to_le32((0xFu << 28) | ((p->is_in ? 2u : 1u) << 19) | (1u << 18)); // data toggle of the endpoint
        td->cbp = abi::cpu_to_le32(pa);
        td->next_td = abi::cpu_to_le32(td_pa(p, next));
        td->be = abi::cpu_to_le32(t.len ? pa + t.len - 1u : 0u);
    }
    poke(ed_of(p)->tail_p, td_pa(p, next));
    if (!p->is_isoc && !p->is_intr) w32(d->mmio, kOhciCmdStatus, kOhciCmdBlf);
}

// The head pointer passes a descriptor once its transfer is over; the condition code alone changes with every packet.
void ohci_pipe_poll(UsbHcd* /*hcd*/, UsbPipe* p) {
    const uint32_t head = ((peek(ed_of(p)->head_p) & ~0xFu) - td_pa(p, 0)) / td_size(p);
    usb_mb();
    while (p->done != p->tail && p->slot(p->done).hw != head) {
        UsbXfer& x = p->slot(p->done);
        bool ok = true;
        if (p->is_isoc) {
            const uint16_t psw = abi::le16_to_cpu(td_of<OhciIsoTd>(p, x.hw)->offset_psw[0]);
            ok = (psw >> 12) == 0u || (p->is_in && (psw >> 12) == 9u);
            if (p->is_in) x.len = psw & 0x7FFu;
        } else {
            const OhciTd* td = td_of<OhciTd>(p, x.hw);
            const uint32_t cbp = peek(td->cbp); // 0 = all of it
            ok = (peek(td->flags) >> 28) == 0u;
            if (cbp && x.len) x.len = cbp - static_cast<uint32_t>(p->data_pa(x.buf));
        }
        if (!ok) x.len = 0u;
        x.state = ok ? XferState::kDone : XferState::kError;
        ++p->done;
    }
}

bool ohci_pipe_reset(UsbHcd* hcd, UsbPipe* p) {
    unlink_pipe(reinterpret_cast<OhciDev*>(hcd), p);
    start_pipe(p);
    link_pipe(reinterpret_cast<OhciDev*>(hcd), p);
    return true;
}

void ohci_pipe_close(UsbHcd* hcd, UsbPipe* p) { unlink_pipe(reinterpret_cast<OhciDev*>(hcd), p); }

bool ohci_irq_enable(UsbHcd* hcd, uint32_t irq) {
    auto* d = reinterpret_cast<OhciDev*>(hcd);
    if (!irq || usr::ring_call(*hcd->ring, usr::make_sqe(abi::OpCode::kIrqClaim, irq, 0, 0, 0, 216)) != 0) return false;
    hcd->irq_id = irq;
    w32(d->mmio, kOhciIntrStatus, kOhciIntrWdh);
    w32(d->mmio, kOhciIntrEnable, kOhciIntrWdh | kOhciIntrMie);
    return true;
}

bool ohci_irq_ack(UsbHcd* hcd) {
    const uintptr_t mmio = reinterpret_cast<OhciDev*>(hcd)->mmio;
    const bool raised = (r32(mmio, kOhciIntrStatus) & kOhciIntrWdh) != 0u;
    w32(mmio, kOhciIntrStatus, kOhciIntrWdh);
    return raised;
}

void ohci_stop(UsbHcd* hcd) {
    auto* d = reinterpret_cast<OhciDev*>(hcd);
    w32(d->mmio, kOhciControl, 0u); // UsbReset: no list processing
    w32(d->mmio, kOhciCmdStatus, kOhciCmdHcr);
    usb_sleep_ms(*hcd->ring, 10u);
    usb_dma_free(reinterpret_cast<uintptr_t>(d->dma));
    usr::free(d);
}

} // namespace

UsbHcd* probe_ohci_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (abi::pci_bar_va(pinfo, 0) == 0 || pinfo.prog_if != kProgIfOhci) return nullptr;
    return probe_ohci_mmio(ring, abi::pci_bar_va(pinfo, 0), &pinfo);
}

UsbHcd* probe_ohci_mmio(abi::IoRing& ring, uintptr_t mmio, const abi::PciDevInfo* pci) {
    if (!mmio) return nullptr;
    usr::init_heap(&ring);
    auto* dev = static_cast<OhciDev*>(usr::malloc(sizeof(OhciDev)));
    if (!dev) return nullptr;
    OhciDev& d = *dev;
    d = OhciDev{};
    d.base.ring = &ring;
    d.mmio = mmio;

    // Check OHCI revision (low byte should be 0x10)
    const uint32_t rev = r32(d.mmio, kOhciRevision);
    if ((rev & 0xFFu) != 0x10u) {
        usr::free(&d);
        return nullptr;
    }

    // Contiguous DMA memory below 4 GiB for HCCA + EDs + TDs + buffers
    uint64_t pa = 0;
    const uintptr_t va = usb_dma_alloc(ring, sizeof(OhciDmaMem), &pa, d.base.dma_limit);
    if (!va) {
        usr::free(&d);
        return nullptr;
    }

    d.dma    = reinterpret_cast<OhciDmaMem*>(va);
    d.dma_pa = static_cast<uint32_t>(pa);

    // Request ownership from SMM if IR bit is set
    if ((r32(d.mmio, kOhciControl) & kOhciCtrlIr) != 0u) {
        w32(d.mmio, kOhciCmdStatus, kOhciCmdOcr);
        for (uint32_t spin = 0; spin < 200000u; ++spin) {
            if ((r32(d.mmio, kOhciControl) & kOhciCtrlIr) == 0u) break;
        }
    }

    // USB reset returns the root hub to its initial state: the firmware may have turned ports off.
    w32(d.mmio, kOhciIntrDisable, 0xFFFFFFFFu);
    w32(d.mmio, kOhciControl,     r32(d.mmio, kOhciControl) & kOhciCtrlRwc);
    (void)r32(d.mmio, kOhciControl);
    usb_sleep_ms(ring, 50u);

    if (pci) usr::pci_dma_on(ring, *pci);
    // Software reset, after which the controller has to be started within 2 ms
    w32(d.mmio, kOhciCmdStatus,   kOhciCmdHcr);
    for (uint32_t spin = 0; spin < 200000u; ++spin) {
        if ((r32(d.mmio, kOhciCmdStatus) & kOhciCmdHcr) == 0u) break;
    }

    d.dma->isoc_head.flags = abi::cpu_to_le32(kSkip);
    for (size_t i = 0; i < 32u; ++i) d.dma->hcca.int_table[i] = abi::cpu_to_le32(dma_off(&d, &d.dma->isoc_head));
    usb_mb();

    w32(d.mmio, kOhciHcca,       d.dma_pa);
    w32(d.mmio, kOhciCtrlHeadEd, 0u);
    w32(d.mmio, kOhciBulkHeadEd, 0u);
    w32(d.mmio, kOhciBulkCurEd,  0u);
    w32(d.mmio, kOhciFmInterval, (0x2778u << 16) | 0x2EDFu);
    w32(d.mmio, kOhciPeriodicSt, 0x2A2Fu);
    w32(d.mmio, kOhciControl,    kOhciCtrlOper | kOhciCtrlCle | kOhciCtrlBle | kOhciCtrlPle | kOhciCtrlIe);

    // Global power on root hub ports
    const uint8_t ndp = static_cast<uint8_t>(r32(d.mmio, kOhciRhDescA) & 0xFFu);
    w32(d.mmio, kOhciRhStatus, 1u << 16); // LPSC = SetGlobalPower
    usb_delay(ring, 4u);

    d.base.name         = "ohci-usb";
    d.base.max_ctrl     = sizeof(d.dma->data_buf);
    d.base.num_ports    = (ndp > 0u && ndp <= 15u) ? ndp : 2u;
    d.base.port_connected = ohci_port_connected;
    d.base.port_changed = ohci_port_changed;
    d.base.port_reset   = ohci_port_reset;
    d.base.control_xfer = ohci_control_xfer;
    d.base.max_buf      = 2u * kPage; // a descriptor covers two pages
    d.base.pipe_open    = ohci_pipe_open;
    d.base.pipe_queue   = ohci_pipe_queue;
    d.base.pipe_poll    = ohci_pipe_poll;
    d.base.pipe_reset   = ohci_pipe_reset;
    d.base.pipe_close   = ohci_pipe_close;
    d.base.irq_enable   = ohci_irq_enable;
    d.base.irq_ack      = ohci_irq_ack;
    d.base.stop         = ohci_stop;
    return &d.base;
}

} // namespace usb
