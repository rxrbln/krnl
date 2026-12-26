// USB 2.0 EHCI host controller driver (control, queued bulk/interrupt/isochronous pipes, split transactions)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb.h"

// Native EHCI 1.0 USB 2.0 Host Controller Driver (PCI cls=0C:03 prog_if=0x20, BAR0 MMIO).
// Supports QEMU usb-ehci / ich9-usb-ehci1 and bare-metal NVIDIA nForce3 (10de:00e8).
// Endian-clean (little-endian MMIO & descriptors).

namespace usb {
namespace {

constexpr uintptr_t kOpCmd       = 0x00;
constexpr uintptr_t kOpSts       = 0x04;
constexpr uintptr_t kOpIntr      = 0x08;
constexpr uintptr_t kOpFrIndex   = 0x0C;
constexpr uintptr_t kOpCtrlDsSeg = 0x10;
constexpr uintptr_t kOpPeriodic  = 0x14;
constexpr uintptr_t kOpAsyncAddr = 0x18;
constexpr uintptr_t kOpCfgFlag   = 0x40;
constexpr uintptr_t kOpPortSc    = 0x44;
// Bit of the 16 bit UTMI+ in a vendor register, lost with each reset: MIPS/CI20_linux v3.0.8 drivers/usb/host/ehci-jz.c:167
constexpr uintptr_t kIngenicUtmi = 0xB0;
constexpr uint32_t kIngenicUtmi16 = 1u << 6;

constexpr uint32_t kCmdRs = 1u << 0, kCmdReset = 1u << 1, kCmdPse = 1u << 4, kCmdAse = 1u << 5, kCmdIaad = 1u << 6;
constexpr uint32_t kStsInt = 3u << 0, kStsIaa = 1u << 5, kStsHch = 1u << 12, kStsPss = 1u << 14, kStsAss = 1u << 15;

constexpr uint32_t kPortConnect = 1u << 0, kPortChange = 1u << 1, kPortEnable = 1u << 2, kPortReset = 1u << 8, kPortPower = 1u << 12;
constexpr uint32_t kPortOwner = 1u << 13;
constexpr uint32_t kPortW1c = 0x2Au;

constexpr uint32_t kTerminate = 1u;
constexpr uint32_t kTypeQh = 2u;
constexpr uint32_t kActive = 0x80u, kHalted = 0x40u, kIoc = 1u << 15;
constexpr uint32_t kPidOut = 0u, kPidIn = 1u, kPidSetup = 2u;

// Both structures end with the upper buffer addresses that 64-bit capable controllers fetch.
struct alignas(64) EhciQtd {
    uint32_t next, alt_next, token, buf[5], buf_hi[5], pad[3];
};
static_assert(sizeof(EhciQtd) == 64);

struct alignas(64) EhciQh {
    uint32_t horiz, chars, caps, cur, next, alt_next, token, buf[5], buf_hi[5], pad[15];
};
static_assert(sizeof(EhciQh) == 128);

// High-Speed Isochronous Transfer Descriptor (EHCI 1.0 §3.3 + 64-bit extension).
struct alignas(64) EhciItd {
    uint32_t next;
    uint32_t trans[8];
    uint32_t buf[7];
    uint32_t buf_hi[7];
    uint32_t pad[9];
};
static_assert(sizeof(EhciItd) == 128);

constexpr uint32_t kItdActive = 1u << 31, kItdErr = 0x70000000u;

constexpr uint32_t kPage = 4096;
constexpr uint32_t kPipeMem = 2 * kPage;
constexpr uint32_t kMaxPipeTds = (kPipeMem - sizeof(EhciQh)) / sizeof(EhciQtd);

// Controller memory: the periodic frame list page, this page, and the control data page.
struct EhciShared {
    EhciQh  head; // permanent start of the asynchronous list
    EhciQh  ctrl;
    EhciQtd qtds[3];
    uint8_t setup[8];
};
static_assert(sizeof(EhciShared) <= kPage);

struct PipeMem {
    EhciQh  qh;
    EhciQtd td[kMaxPipeTds];
};
static_assert(sizeof(PipeMem) <= kPipeMem);

struct EhciHcd {
    UsbHcd      base{};
    uintptr_t   op = 0;
    uint32_t    companions = 0;
    uintptr_t   va = 0;
    uint64_t    pa = 0;
    EhciShared* sh = nullptr;
    // Transaction translator (hub address and port) of each device address; entry 0 is the device being enumerated.
    uint8_t     tt_hub[128]{}, tt_port[128]{};

    uint32_t reg(uintptr_t off) const { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(op + off)); }
    void     set(uintptr_t off, uint32_t v) const {
        usb_mb();
        *reinterpret_cast<volatile uint32_t*>(op + off) = abi::cpu_to_le32(v);
        usb_mb();
    }
    volatile uint32_t* frames() const { return reinterpret_cast<volatile uint32_t*>(va); }
    uint8_t*  data() const { return reinterpret_cast<uint8_t*>(va + 2 * kPage); }
    uint32_t  phys(const void* p) const { return static_cast<uint32_t>(pa + (reinterpret_cast<uintptr_t>(p) - va)); }

    void fill_qh(EhciQh& q, uint8_t addr, UsbSpeed speed, uint8_t ep, uint32_t max_pkt, bool control, bool intr) const {
        const uint32_t eps = speed == UsbSpeed::kHigh ? 2u : speed == UsbSpeed::kLow ? 1u : 0u;
        const bool split = speed != UsbSpeed::kHigh;
        q.chars = abi::cpu_to_le32((addr & 0x7Fu) | (static_cast<uint32_t>(ep) << 8) | (eps << 12) | (control ? 1u << 14 : 0u) |
                                   ((max_pkt & 0x7FFu) << 16) | (split && control ? 1u << 27 : 0u) |
                                   (split || intr ? 0u : 4u << 28));
        // Interrupt endpoints start in microframe 0; their split completions follow in 2 to 4.
        const uint32_t masks = intr ? 0x01u | (split ? 0x1C00u : 0u) : 0u;
        const uint32_t tt = split ? (static_cast<uint32_t>(tt_hub[addr]) << 16) | (static_cast<uint32_t>(tt_port[addr]) << 23) : 0u;
        q.caps = abi::cpu_to_le32((1u << 30) | tt | masks);
        q.cur = 0u;
        q.alt_next = abi::cpu_to_le32(kTerminate);
        q.token = 0u;
        for (uint32_t i = 0; i < 5u; ++i) q.buf[i] = q.buf_hi[i] = 0u;
    }

    // Everything but the token, which hands the descriptor to the controller.
    static void fill_qtd(EhciQtd& t, uint32_t next, uint32_t buf) {
        t.next = abi::cpu_to_le32(next);
        t.alt_next = abi::cpu_to_le32(kTerminate);
        t.buf[0] = abi::cpu_to_le32(buf);
        for (uint32_t i = 1; i < 5u; ++i) t.buf[i] = abi::cpu_to_le32((buf & ~(kPage - 1u)) + i * kPage);
        for (uint32_t i = 0; i < 5u; ++i) t.buf_hi[i] = 0u;
    }

    // Turns a schedule on or off and waits until the controller has followed. One that runs reads memory all the time.
    void schedule(uint32_t cmd, uint32_t sts, bool on) const {
        const uint32_t now = reg(kOpCmd);
        if (((now & cmd) != 0u) == on) return;
        set(kOpCmd, on ? now | cmd : now & ~cmd);
        for (uint32_t t = 0; t < 4096u + 10u && ((reg(kOpSts) & sts) != 0u) != on; ++t) {
            if (t < 4096u) usb_delay(*base.ring, 1u); else usb_sleep_ms(*base.ring, 10u);
        }
    }

    void link_async(EhciQh& q, uint32_t qh_pa) const {
        q.horiz = sh->head.horiz;
        usb_mb();
        *const_cast<volatile uint32_t*>(&sh->head.horiz) = abi::cpu_to_le32(qh_pa | kTypeQh);
        schedule(kCmdAse, kStsAss, true);
    }

    // Waits until the controller holds no reference to queue heads already taken off the asynchronous list.
    void async_advance() const {
        if (sh->head.horiz == abi::cpu_to_le32(phys(&sh->head) | kTypeQh)) return schedule(kCmdAse, kStsAss, false);
        set(kOpSts, kStsIaa);
        set(kOpCmd, reg(kOpCmd) | kCmdIaad);
        for (uint32_t t = 0; t < 4096u + 10u && !(reg(kOpSts) & kStsIaa); ++t) {
            if (t < 4096u) usb_delay(*base.ring, 1u); else usb_sleep_ms(*base.ring, 10u);
        }
        set(kOpSts, kStsIaa);
    }
};

inline EhciHcd* self(UsbHcd* h) { return reinterpret_cast<EhciHcd*>(h); }
inline PipeMem* mem(const UsbPipe* p) { return reinterpret_cast<PipeMem*>(p->hc_va); }
inline uint32_t td_pa(const UsbPipe* p, uint32_t i) {
    return static_cast<uint32_t>(p->hc_pa + sizeof(EhciQh) + i * sizeof(EhciQtd));
}
inline EhciItd* itd_of(const UsbPipe* p, uint32_t i) { return reinterpret_cast<EhciItd*>(p->hc_va) + i; }
inline uint32_t itd_pa(const UsbPipe* p, uint32_t i) { return static_cast<uint32_t>(p->hc_pa + i * sizeof(EhciItd)); }
inline uint16_t& itd_uf(const UsbPipe* p, uint32_t i) { return reinterpret_cast<uint16_t*>(itd_of(p, p->slots))[i]; }
inline uint32_t peek(const uint32_t& v) { return abi::le32_to_cpu(*const_cast<const volatile uint32_t*>(&v)); }

EhciItd* find_itd(EhciHcd* d, uint32_t pa) {
    for (UsbPipe* p = d->base.pipes; p; p = p->next) {
        if (!p->is_isoc || !p->hc_va) continue;
        const uint64_t off = pa - p->hc_pa;
        if (off < static_cast<uint64_t>(p->slots) * sizeof(EhciItd)) return itd_of(p, static_cast<uint32_t>(off / sizeof(EhciItd)));
    }
    return nullptr;
}

void unlink_itd(EhciHcd* d, UsbPipe* p, uint32_t slot_idx) {
    const uint32_t fr = (itd_uf(p, slot_idx) >> 3) & 0x3FFu;
    const uint32_t target = itd_pa(p, slot_idx);
    volatile uint32_t* at = &d->frames()[fr];
    for (uint32_t guard = 0; guard < 512u; ++guard) {
        const uint32_t cur = abi::le32_to_cpu(*at);
        if ((cur & kTerminate) || (cur & 6u) != 0u) return; // reached end or QH
        const uint32_t cur_pa = cur & ~0x1Fu;
        if (cur_pa == target) {
            *at = itd_of(p, slot_idx)->next;
            usb_mb();
            return;
        }
        EhciItd* it = find_itd(d, cur_pa);
        if (!it) return;
        at = &it->next;
    }
}

bool any_periodic(const EhciHcd* d, const UsbPipe* skip) {
    for (const UsbPipe* o = d->base.pipes; o; o = o->next) {
        if (o != skip && o->hc_va && (o->is_intr || o->is_isoc)) return true;
    }
    return false;
}

bool ehci_port_connected(UsbHcd* hcd, uint8_t port) {
    return port < hcd->num_ports && (self(hcd)->reg(kOpPortSc + port * 4u) & (kPortConnect | kPortOwner)) == kPortConnect;
}

bool ehci_port_changed(UsbHcd* hcd, uint8_t port) {
    const uint32_t st = self(hcd)->reg(kOpPortSc + port * 4u);
    if (!(st & kPortChange)) return false;
    self(hcd)->set(kOpPortSc + port * 4u, (st & ~kPortW1c) | kPortChange);
    return true;
}

bool ehci_port_reset(UsbHcd* hcd, uint8_t port, UsbSpeed* out_speed) {
    auto* d = self(hcd);
    if (!ehci_port_connected(hcd, port)) return false;
    const uintptr_t psc = kOpPortSc + port * 4u;
    d->tt_hub[0] = d->tt_port[0] = 0u;

    uint32_t st = d->reg(psc) & ~kPortW1c;
    if (((st >> 10) & 3u) != 1u) { // line state K before the reset: low speed
        d->set(psc, (st & ~kPortEnable) | kPortReset);
        usb_sleep_ms(*hcd->ring, 50u);
        d->set(psc, d->reg(psc) & ~(kPortReset | kPortW1c));
        for (uint32_t t = 0; t < 5u; ++t) {
            usb_sleep_ms(*hcd->ring, 10u);
            st = d->reg(psc);
            if (!(st & kPortReset)) break;
        }
        if ((st & (kPortConnect | kPortEnable)) == (kPortConnect | kPortEnable)) {
            if (out_speed) *out_speed = UsbSpeed::kHigh;
            return true;
        }
    }
    // Full and low speed devices belong to the companion controller.
    if (d->companions && (st & kPortConnect)) d->set(psc, (d->reg(psc) & ~kPortW1c) | kPortOwner);
    return false;
}

bool ehci_hub_child_attach(UsbHcd* hcd, uint8_t hub_addr, uint8_t hub_port, uint8_t /*ports*/, UsbSpeed speed) {
    auto* d = self(hcd);
    const bool split = speed != UsbSpeed::kHigh;
    // Below a full speed hub the translator is the one the hub itself is behind.
    const bool inherit = split && d->tt_hub[hub_addr & 0x7Fu];
    d->tt_hub[0]  = !split ? 0u : inherit ? d->tt_hub[hub_addr & 0x7Fu] : hub_addr;
    d->tt_port[0] = !split ? 0u : inherit ? d->tt_port[hub_addr & 0x7Fu] : hub_port;
    return true;
}

int32_t ehci_control_xfer(UsbHcd* hcd, uint8_t addr, UsbSpeed speed, uint16_t max_pkt,
                          const SetupPacket& setup, void* data, uint16_t len) {
    auto* d = self(hcd);
    if (len > hcd->max_ctrl || max_pkt == 0u || addr > 127u || (len && !data)) return -1;
    EhciShared& m = *d->sh;
    const bool is_in = (setup.bmRequestType & 0x80u) != 0u;
    __builtin_memcpy(m.setup, &setup, sizeof(m.setup));
    if (len && !is_in) __builtin_memcpy(d->data(), data, len);

    constexpr uint32_t kTok = (3u << 10) | kActive; // three error retries
    auto token = [](uint32_t pid, uint32_t toggle, uint32_t bytes) {
        return abi::cpu_to_le32((toggle << 31) | (bytes << 16) | (pid << 8) | kTok);
    };
    EhciQtd& status = m.qtds[2];
    EhciHcd::fill_qtd(m.qtds[0], d->phys(len ? &m.qtds[1] : &status), d->phys(m.setup));
    m.qtds[0].token = token(kPidSetup, 0u, 8u);
    if (len) {
        EhciHcd::fill_qtd(m.qtds[1], d->phys(&status), d->phys(d->data()));
        // A short answer goes on with the status stage.
        m.qtds[1].alt_next = abi::cpu_to_le32(d->phys(&status));
        m.qtds[1].token = token(is_in ? kPidIn : kPidOut, 1u, len);
    }
    EhciHcd::fill_qtd(status, kTerminate, 0u);
    status.token = token(len && is_in ? kPidOut : kPidIn, 1u, 0u) | abi::cpu_to_le32(kIoc);

    d->fill_qh(m.ctrl, addr, speed, 0u, max_pkt, true, false);
    m.ctrl.next = abi::cpu_to_le32(d->phys(&m.qtds[0]));
    d->link_async(m.ctrl, d->phys(&m.ctrl));

    bool done = false;
    for (uint32_t t = 0; t < 4096u + 500u; ++t) {
        usb_mb();
        done = !(peek(status.token) & kActive);
        if (done || (peek(m.ctrl.token) & kHalted)) break;
        if (t < 4096u) usb_delay(*hcd->ring, 1u); else usb_sleep_ms(*hcd->ring, 10u);
    }
    // The control queue head is the first one after the list head.
    m.head.horiz = m.ctrl.horiz;
    d->async_advance();
    if (!done || (peek(status.token) & kHalted)) return -1;

    if (setup.bmRequestType == 0x00u && setup.bRequest == kReqSetAddress) {
        const uint32_t a = abi::le16_to_cpu(setup.wValue) & 0x7Fu;
        d->tt_hub[a] = d->tt_hub[0];
        d->tt_port[a] = d->tt_port[0];
    }
    const uint32_t left = len ? (peek(m.qtds[1].token) >> 16) & 0x7FFFu : 0u;
    const uint32_t got = left <= len ? len - left : 0u;
    if (is_in && got) __builtin_memcpy(data, d->data(), got);
    return static_cast<int32_t>(got);
}

// The queue ends in an inactive descriptor, which the next transfer fills and follows with a new one.
void start_pipe(EhciHcd* d, UsbPipe* p) {
    if (p->is_isoc) {
        __builtin_memset(reinterpret_cast<void*>(p->hc_va), 0, p->slots * sizeof(EhciItd) + p->slots * sizeof(uint16_t));
        p->hc_enq = (d->reg(kOpFrIndex) + 16u) & 0x1FFFu;
        d->schedule(kCmdPse, kStsPss, true);
        return;
    }
    __builtin_memset(reinterpret_cast<void*>(p->hc_va), 0, kPipeMem);
    PipeMem* m = mem(p);
    p->hc_enq = 0;
    EhciHcd::fill_qtd(m->td[0], kTerminate, 0u);
    d->fill_qh(m->qh, p->dev_addr, p->speed, p->ep_num, p->max_pkt, false, p->is_intr);
    m->qh.next = abi::cpu_to_le32(td_pa(p, 0));
    const uint32_t pa = static_cast<uint32_t>(p->hc_pa);
    if (!p->is_intr) {
        d->link_async(m->qh, pa);
        return;
    }
    // Interrupt queue heads form one list that the controller visits every eight frames.
    // Link after any active iTDs at the head of each frame slot.
    auto find_qh_head = [&](uint32_t fr) -> volatile uint32_t* {
        volatile uint32_t* at = &d->frames()[fr];
        for (uint32_t g = 0; g < 512u; ++g) {
            const uint32_t cur = abi::le32_to_cpu(*at);
            if ((cur & kTerminate) || (cur & 6u) != 0u) break;
            EhciItd* it = find_itd(d, cur & ~0x1Fu);
            if (!it) break;
            at = &it->next;
        }
        return at;
    };
    m->qh.horiz = *find_qh_head(0u);
    usb_mb();
    for (uint32_t i = 0; i < 1024u; i += 8u) *find_qh_head(i) = abi::cpu_to_le32(pa | kTypeQh);
    d->schedule(kCmdPse, kStsPss, true);
}

void unlink_pipe(EhciHcd* d, UsbPipe* p) {
    if (p->is_isoc) {
        while (p->done != p->tail) unlink_itd(d, p, p->done++ & (p->slots - 1u));
        usb_mb();
        if (!any_periodic(d, p)) d->schedule(kCmdPse, kStsPss, false);
        else usb_sleep_ms(*d->base.ring, 2u);
        return;
    }
    PipeMem* m = mem(p);
    const uint32_t link = abi::cpu_to_le32(static_cast<uint32_t>(p->hc_pa) | kTypeQh);
    auto relink = [&](volatile uint32_t* at) { if (*at == link) *at = m->qh.horiz; };
    if (p->is_intr) {
        for (uint32_t i = 0; i < 1024u; i += 8u) {
            volatile uint32_t* at = &d->frames()[i];
            for (uint32_t g = 0; g < 512u; ++g) {
                const uint32_t cur = abi::le32_to_cpu(*at);
                if (cur == static_cast<uint32_t>(p->hc_pa | kTypeQh)) { *at = m->qh.horiz; break; }
                if ((cur & kTerminate) || (cur & 6u) != 0u) break;
                EhciItd* it = find_itd(d, cur & ~0x1Fu);
                if (!it) break;
                at = &it->next;
            }
        }
    } else {
        relink(&d->sh->head.horiz);
    }
    for (UsbPipe* o = d->base.pipes; o; o = o->next) if (o != p && o->hc_va && !o->is_isoc) relink(&mem(o)->qh.horiz);
    usb_mb();
    if (!p->is_intr) return d->async_advance();
    if (!any_periodic(d, p)) d->schedule(kCmdPse, kStsPss, false);
    else usb_sleep_ms(*d->base.ring, 10u);
}

bool ehci_pipe_open(UsbHcd* hcd, UsbPipe* p) {
    if (!p->ep_num || p->ep_num > 15u || p->dev_addr > 127u) return false;
    if (p->is_isoc) {
        const uint32_t mps = p->max_pkt & 0x7FFu;
        const uint32_t mult = 1u + ((p->max_pkt >> 11) & 3u);
        if (p->speed != UsbSpeed::kHigh || !mps || mps > 1024u || mult > 3u || !p->slots || p->slots > 256u) return false;
        p->hc_va = usb_dma_alloc(*hcd->ring, p->slots * sizeof(EhciItd) + p->slots * sizeof(uint16_t), &p->hc_pa, hcd->dma_limit, hcd->dma_syncs);
    } else {
        if (p->slots + 1u > kMaxPipeTds) return false;
        p->hc_va = usb_dma_alloc(*hcd->ring, kPipeMem, &p->hc_pa, hcd->dma_limit, hcd->dma_syncs);
    }
    if (!p->hc_va) return false;
    start_pipe(self(hcd), p);
    return true;
}

void ehci_pipe_queue(UsbHcd* hcd, UsbPipe* p, uint32_t n) {
    if (p->is_isoc) {
        EhciHcd* d = self(hcd);
        UsbXfer& t = p->slot(n);
        const uint32_t slot_idx = n & (p->slots - 1u);
        const uint32_t ustep = (p->interval >= 1u && p->interval <= 4u) ? (1u << (p->interval - 1u)) : 1u;
        const uint32_t cur_uf = d->reg(kOpFrIndex) & 0x1FFFu;
        const uint32_t ahead = (p->hc_enq - cur_uf) & 0x1FFFu;
        if (n == p->done || ahead < 8u || ahead > 4096u) {
            p->hc_enq = (cur_uf + 16u) & 0x1FFFu;
        }
        const uint32_t uf = p->hc_enq;
        p->hc_enq = (p->hc_enq + ustep) & 0x1FFFu;
        const uint32_t fr = (uf >> 3) & 0x3FFu;
        const uint32_t u = uf & 7u;

        EhciItd* it = itd_of(p, slot_idx);
        __builtin_memset(it, 0, sizeof(*it));
        const uint32_t pa_buf = t.buf == kNoBuf ? 0u : static_cast<uint32_t>(p->data_pa(t.buf));
        const uint32_t page0 = pa_buf & ~(kPage - 1u);
        const uint32_t off = pa_buf & (kPage - 1u);
        const uint32_t mps = p->max_pkt & 0x7FFu;
        const uint32_t mult = 1u + ((p->max_pkt >> 11) & 3u);
        const uint32_t max_len = mps * (mult <= 3u ? mult : 3u);
        const uint32_t len = t.len <= max_len ? t.len : max_len;

        it->buf[0] = abi::cpu_to_le32(page0 | (static_cast<uint32_t>(p->ep_num) << 8) | (p->dev_addr & 0x7Fu));
        it->buf[1] = abi::cpu_to_le32((page0 + kPage) | (p->is_in ? (1u << 11) : 0u) | mps);
        it->buf[2] = abi::cpu_to_le32(mult <= 3u ? mult : 3u);
        it->trans[u] = abi::cpu_to_le32(kItdActive | (len << 16) | ((u & 3u) == 3u ? kIoc : 0u) | off);
        itd_uf(p, slot_idx) = static_cast<uint16_t>(uf);
        t.hw = slot_idx;

        it->next = d->frames()[fr];
        usb_mb();
        d->frames()[fr] = abi::cpu_to_le32(itd_pa(p, slot_idx));
        usb_mb();
        return;
    }
    PipeMem* m = mem(p);
    UsbXfer& t = p->slot(n);
    const uint32_t at = p->hc_enq, next = at + 1u == p->slots + 1u ? 0u : at + 1u;
    p->hc_enq = next;
    t.hw = at;
    m->td[next].token = 0u;
    EhciHcd::fill_qtd(m->td[at], td_pa(p, next), t.buf == kNoBuf ? 0u : static_cast<uint32_t>(p->data_pa(t.buf)));
    usb_mb();
    // The queue head keeps the data toggle.
    *const_cast<volatile uint32_t*>(&m->td[at].token) =
        abi::cpu_to_le32((t.len << 16) | kIoc | (3u << 10) | ((p->is_in ? kPidIn : kPidOut) << 8) | kActive);
    usb_mb();
}

void ehci_pipe_poll(UsbHcd* hcd, UsbPipe* p) {
    if (p->is_isoc) {
        EhciHcd* d = self(hcd);
        const uint32_t cur_fr = (d->reg(kOpFrIndex) >> 3) & 0x3FFu;
        while (p->done != p->tail) {
            UsbXfer& x = p->slot(p->done);
            const uint32_t slot_idx = x.hw;
            const uint32_t uf = itd_uf(p, slot_idx);
            const uint32_t fr = (uf >> 3) & 0x3FFu;
            const uint32_t u = uf & 7u;
            const uint32_t tr = peek(itd_of(p, slot_idx)->trans[u]);
            const uint32_t passed = (cur_fr - fr) & 0x3FFu;
            if ((tr & kItdActive) && (passed < 2u || passed >= 512u)) return;
            usb_mb();
            unlink_itd(d, p, slot_idx);
            const uint32_t act = (tr >> 16) & 0xFFFu;
            const bool ok = !(tr & kItdActive) && !(tr & kItdErr);
            x.len = ok && act <= x.len ? act : 0u;
            x.state = XferState::kDone;
            ++p->done;
        }
        return;
    }
    while (p->done != p->tail) {
        UsbXfer& x = p->slot(p->done);
        const uint32_t tok = peek(mem(p)->td[x.hw].token);
        if (tok & kActive) return;
        usb_mb();
        const uint32_t left = (tok >> 16) & 0x7FFFu;
        const bool ok = !(tok & kHalted);
        x.len = ok && left <= x.len ? x.len - left : 0u;
        x.state = ok ? XferState::kDone : XferState::kError;
        ++p->done;
        if (!ok) return; // the endpoint stays halted until it is reset
    }
}

bool ehci_pipe_reset(UsbHcd* hcd, UsbPipe* p) {
    unlink_pipe(self(hcd), p);
    start_pipe(self(hcd), p);
    return true;
}

void ehci_pipe_close(UsbHcd* hcd, UsbPipe* p) { unlink_pipe(self(hcd), p); }

bool ehci_irq_enable(UsbHcd* hcd, uint32_t irq) {
    if (!usb_claim_irq(hcd, irq)) return false;
    self(hcd)->set(kOpSts, kStsInt);
    self(hcd)->set(kOpIntr, kStsInt);
    return true;
}

bool ehci_irq_ack(UsbHcd* hcd) {
    const uint32_t raised = self(hcd)->reg(kOpSts) & kStsInt;
    self(hcd)->set(kOpSts, raised);
    return raised != 0u;
}

void halt(EhciHcd* d) {
    d->set(kOpIntr, 0u);
    d->set(kOpCmd, d->reg(kOpCmd) & ~kCmdRs);
    for (uint32_t t = 0; t < 10u && !(d->reg(kOpSts) & kStsHch); ++t) usb_sleep_ms(*d->base.ring, 10u);
    d->set(kOpCmd, kCmdReset);
    for (uint32_t t = 0; t < 25u && (d->reg(kOpCmd) & kCmdReset); ++t) usb_sleep_ms(*d->base.ring, 10u);
}

void ehci_stop(UsbHcd* hcd) {
    auto* d = self(hcd);
    halt(d);
    d->set(kOpCfgFlag, 0u); // ports go back to the companion controllers
    usb_dma_free(d->va);
    usr::free(d);
}

} // namespace

UsbHcd* probe_ehci_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (pinfo.prog_if != kProgIfEhci) return nullptr;
    return probe_ehci_mmio(ring, abi::pci_bar_va(pinfo, 0), pinfo.bar[0].map_size, &pinfo);
}

UsbHcd* probe_ehci_mmio(abi::IoRing& ring, uintptr_t mmio, uint64_t size, const abi::PciDevInfo* pci, bool ingenic) {
    if (!mmio || size < 0x0c) return nullptr;
    auto cap32 = [&](uintptr_t off) { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(mmio + off)); };
    const uint32_t cap0 = cap32(0);
    const uint8_t caplen = static_cast<uint8_t>(cap0);
    const uint32_t hcsparams = cap32(0x04u), hccparams = cap32(0x08u);
    const uint8_t ports = hcsparams & 0x0Fu;
    if (cap0 == 0xFFFFFFFFu || hcsparams == 0xFFFFFFFFu || caplen < 0x0Cu || ports == 0u ||
        caplen + kOpPortSc + ports * 4u > size) return nullptr;

    auto* d = static_cast<EhciHcd*>(usr::malloc(sizeof(EhciHcd)));
    if (!d) return nullptr;
    *d = EhciHcd{};
    d->base.ring = &ring;
    d->base.dma_syncs = ingenic;
    d->op = mmio + caplen;
    d->companions = (hcsparams >> 12) & 0x0Fu;
    d->va = usb_dma_alloc(ring, 3u * kPage, &d->pa, d->base.dma_limit, d->base.dma_syncs);
    if (!d->va) {
        usr::free(d);
        return nullptr;
    }
    d->sh = reinterpret_cast<EhciShared*>(d->va + kPage);

    // Perform EHCI USBLEGSUP BIOS-to-OS handoff via PCI config space before HCRESET.
    const uint8_t eecp = static_cast<uint8_t>(hccparams >> 8);
    if (pci && eecp >= 0x40u) {
        abi::Sqe hsq = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapEhciHandoff, 213);
        hsq.aux[0] = abi::pci_encode_bdf(pci->bus, pci->slot, pci->func);
        hsq.aux[1] = eecp;
        (void)usr::ring_call(ring, hsq);
    }
    halt(d);
    if (ingenic) *reinterpret_cast<volatile uint32_t*>(mmio + kIngenicUtmi) = abi::cpu_to_le32(cap32(kIngenicUtmi) | kIngenicUtmi16);
    if (pci) usr::pci_dma_on(ring, *pci);

    for (uint32_t i = 0; i < 1024u; ++i) d->frames()[i] = abi::cpu_to_le32(kTerminate);
    EhciQh& head = d->sh->head;
    head.horiz    = abi::cpu_to_le32(d->phys(&head) | kTypeQh);
    head.chars    = abi::cpu_to_le32((1u << 15) | (2u << 12) | (64u << 16)); // head of the reclamation list
    head.caps     = abi::cpu_to_le32(1u << 30);
    head.next     = abi::cpu_to_le32(kTerminate);
    head.alt_next = abi::cpu_to_le32(kTerminate);
    head.token    = abi::cpu_to_le32(kHalted);

    d->set(kOpCtrlDsSeg, 0u);
    d->set(kOpSts,       0x3Fu);
    d->set(kOpPeriodic,  static_cast<uint32_t>(d->pa));
    d->set(kOpAsyncAddr, d->phys(&head));
    d->set(kOpCmd,       (1u << 16) | kCmdRs); // interrupt after at most one microframe
    d->set(kOpCfgFlag,   1u);
    for (uint32_t p = 0; p < ports; ++p) {
        const uint32_t st = d->reg(kOpPortSc + p * 4u);
        if (!(st & kPortPower)) d->set(kOpPortSc + p * 4u, (st & ~kPortW1c) | kPortPower);
    }

    UsbHcd& b = d->base;
    b.name             = "ehci-usb";
    b.num_ports        = ports;
    b.port_connected   = ehci_port_connected;
    b.port_changed     = ehci_port_changed;
    b.port_reset       = ehci_port_reset;
    b.control_xfer     = ehci_control_xfer;
    b.hub_child_attach = ehci_hub_child_attach;
    b.pipe_open        = ehci_pipe_open;
    b.pipe_queue       = ehci_pipe_queue;
    b.pipe_poll        = ehci_pipe_poll;
    b.pipe_reset       = ehci_pipe_reset;
    b.pipe_close       = ehci_pipe_close;
    b.irq_enable       = ehci_irq_enable;
    b.irq_ack          = ehci_irq_ack;
    b.stop             = ehci_stop;
    return &b;
}

} // namespace usb
