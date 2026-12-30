// USB HID class driver: keyboards, mice, tablets, touch screens and pens
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb_hid.h"
#include "common/mem.h"
#include "core/usb_client.h"
#include "core/hid_input.h"

namespace usb {
namespace {

struct HidIface {
    UsbHidEndpoint ep{};
    hid::Input input{};
    UsbPipe pipe{};
    usr::Vec<uint8_t> report{}; // packets of the report being received
    HidIface* next = nullptr;
};

struct HidDevice {
    UsbHcd*    hcd = nullptr;
    uint32_t   id = 0;
    HidIface*  ifaces = nullptr;
    HidDevice* next = nullptr;
};

struct UsbHidDev {
    hid::HidDev  base;
    HidDevice*   devices = nullptr;
    hid::HidDev* ps2_fb = nullptr;
    uint32_t     generation = 0; // of the device list that was searched last
    uint32_t     last_id = 0;
};

UsbHidDev g_usb_hid{};

constexpr uint32_t kReportBufs = 4;

// Boot protocol reports (HID 1.11 appendix B), for devices without a usable descriptor of their own
constexpr uint8_t kBootKeyboard[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08,
    0x81, 0x02, 0x75, 0x08, 0x95, 0x01, 0x81, 0x01, 0x95, 0x06, 0x26, 0xFF, 0x00, 0x19, 0x00, 0x2A, 0xFF, 0x00, 0x81, 0x00, 0xC0,
};
constexpr uint8_t kBootMouse[] = {
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03,
    0x81, 0x02, 0x75, 0x05, 0x95, 0x01, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08,
    0x95, 0x02, 0x81, 0x06, 0xC0,
};

int32_t request(UsbHcd* hcd, const UsbHidEndpoint& ep, uint8_t type, uint8_t req, uint16_t value, void* data = nullptr, uint16_t len = 0) {
    const UsbDevice& d = client_device(hcd);
    return hcd->control_xfer(hcd, d.addr, d.speed, d.ep0_max_pkt, make_setup(type, req, value, ep.iface_num, len), data, len);
}

bool read_descriptor(UsbHcd* hcd, HidIface* h) {
    const uint16_t len = h->ep.report_desc;
    usr::Vec<uint8_t> desc;
    if (!len || !desc.resize(len)) return false;
    const int32_t n = request(hcd, h->ep, 0x81u, kReqGetDescriptor, kDescHidReport << 8, desc.data(), len);
    return n == len && h->input.init(desc.data(), len);
}

bool start_iface(UsbHcd* hcd, HidIface* h) {
    const uint8_t boot = h->ep.boot;
    const bool own = read_descriptor(hcd, h);
    if (!own && !(boot == kProtoKeyboard && h->input.init(kBootKeyboard, sizeof(kBootKeyboard))) &&
        !(boot == kProtoMouse && h->input.init(kBootMouse, sizeof(kBootMouse)))) return false;
    if (!client_claim(hcd, h->ep.iface_num, "hid-srv")) return false;
    // Only boot interfaces have two protocols; reports on changes alone may be refused.
    if (boot) (void)request(hcd, h->ep, 0x21u, kReqHidSetProtocol, own ? 1u : 0u);
    (void)request(hcd, h->ep, 0x21u, kReqHidSetIdle, 0u);

    // Switch Precision Touchpads from legacy mouse emulation into full multitouch mode.
    if (h->input.touchpad()) {
        auto send_feature = [&](uint8_t rid, const uint8_t* pay, size_t pay_len) -> bool {
            uint8_t pkt[65]{};
            size_t total = pay_len;
            if (h->input.map().numbered && rid != 0u) {
                if (1u + pay_len > sizeof(pkt)) return false;
                pkt[0] = rid;
                __builtin_memcpy(pkt + 1, pay, pay_len);
                total = 1u + pay_len;
            } else {
                if (pay_len > sizeof(pkt)) return false;
                __builtin_memcpy(pkt, pay, pay_len);
            }
            const uint16_t val = static_cast<uint16_t>((3u << 8) | rid); // 3 = Feature report
            return request(hcd, h->ep, 0x21u, kReqHidSetReport, val, pkt, static_cast<uint16_t>(total)) >= 0;
        };
        uint8_t rid = 0;
        uint8_t pay[64]{};
        size_t pay_len = 0;
        if (h->input.ptp_mode_report(&rid, pay, sizeof(pay), &pay_len) && send_feature(rid, pay, pay_len)) {
            h->input.set_touchpad_active(true);
            if (h->input.ptp_selective_report(&rid, pay, sizeof(pay), &pay_len)) {
                (void)send_feature(rid, pay, pay_len);
            }
        }
    }

    if (h->ep.max_pkt == 0 || h->ep.max_pkt > 4096u) return false;
    UsbPipe& p = h->pipe;
    usb_pipe_endpoint(&p, client_device(hcd), h->ep.ep_num, true, h->ep.max_pkt);
    p.is_intr  = true;
    p.interval = h->ep.interval;
    p.slots = p.bufs = kReportBufs;
    uint32_t buf_size = 1024u;
    while (buf_size < h->ep.max_pkt && buf_size < 4096u) buf_size <<= 1;
    p.buf_size = buf_size;
    if (!usb_pipe_open(hcd, &p)) return false;
    for (uint32_t i = 0; i < kReportBufs; ++i) (void)usb_pipe_submit(hcd, &p, i, p.max_pkt);
    return true;
}

void drop_device(HidDevice* d) {
    client_close(d->hcd); // closes the pipes inside the interfaces
    while (HidIface* h = d->ifaces) {
        d->ifaces = h->next;
        usr::destroy(h);
    }
    usr::destroy(d);
}

HidDevice* open_device(const abi::UsbDevInfo& info) {
    UsbHcd* hcd = client_open(info);
    if (!hcd) return nullptr;
    usr::Vec<uint8_t> cfg;
    UsbFunctions f;
    if (client_selected_config(info, &cfg)) parse_functions(cfg.data(), static_cast<uint16_t>(cfg.size()), &f);
    HidDevice* d = f.hid.empty() ? nullptr : usr::make<HidDevice>();
    if (!d) {
        client_close(hcd);
        return nullptr;
    }
    d->hcd = hcd;
    d->id = info.id;
    HidIface** tail = &d->ifaces;
    for (const UsbHidEndpoint& ep : f.hid) {
        auto* h = usr::make<HidIface>();
        if (!h) break;
        h->ep = ep;
        if (!start_iface(hcd, h)) {
            usr::destroy(h);
            continue;
        }
        *tail = h;
        tail = &h->next;
    }
    if (d->ifaces) return d;
    drop_device(d);
    return nullptr;
}

// Takes up devices that were plugged in since the last look.
void find_devices(UsbHidDev* u) {
    const uint32_t now = client_generation();
    if (now == u->generation) return;
    u->generation = now;
    HidDevice** tail = &u->devices;
    while (*tail) tail = &(*tail)->next;
    for (abi::UsbDevInfo info; client_next(u->last_id, &info);) {
        u->last_id = info.id;
        if (HidDevice* d = open_device(info)) {
            *tail = d;
            tail = &d->next;
        }
    }
}

// Takes the packets that have arrived; false once the device is gone.
bool poll_iface(UsbHcd* hcd, HidIface* h, const hid::EventSink& sink) {
    UsbXfer x{};
    while (usb_pipe_next(hcd, &h->pipe, &x)) {
        if (x.state != XferState::kDone) {
            h->report.clear();
            if (!usb_pipe_recover(hcd, &h->pipe)) return false;
            for (uint32_t i = 0; i < kReportBufs; ++i) (void)usb_pipe_submit(hcd, &h->pipe, i, h->pipe.max_pkt);
            return true;
        }
        const bool have = h->report.append(h->pipe.data(x.buf), x.len);
        (void)usb_pipe_submit(hcd, &h->pipe, x.buf, h->pipe.max_pkt);
        // A long report comes in several packets. A short packet ends it, too.
        if (!have || h->report.empty()) continue;
        if (x.len == h->pipe.max_pkt && h->report.size() < h->input.map().report_bytes(h->report[0])) continue;
        h->input.report(h->report.data(), h->report.size(), sink);
        h->report.clear();
    }
    return true;
}

void usb_hid_poll_hw(hid::HidDev* self, abi::IoRing& ring, const hid::EventSink& sink) {
    auto* d = reinterpret_cast<UsbHidDev*>(self);
    // Always poll PS/2 i8042 alongside USB HID so both PS/2 and USB keyboards/mice work.
    if (d->ps2_fb && d->ps2_fb->poll_hw) {
        d->ps2_fb->poll_hw(d->ps2_fb, ring, sink);
    }
    find_devices(d);
    for (HidDevice** at = &d->devices; *at;) {
        HidDevice* v = *at;
        bool here = true;
        for (HidIface* h = v->ifaces; h && here; h = h->next) here = poll_iface(v->hcd, h, sink);
        if (here) {
            at = &v->next;
            continue;
        }
        *at = v->next;
        for (HidIface* h = v->ifaces; h; h = h->next) h->input.release(sink);
        drop_device(v);
    }
}

void usb_hid_feed_scancode(hid::HidDev* self, uint8_t sc, const hid::EventSink& sink) {
    auto* d = reinterpret_cast<UsbHidDev*>(self);
    if (d->ps2_fb && d->ps2_fb->feed_scancode) {
        d->ps2_fb->feed_scancode(d->ps2_fb, sc, sink);
    }
}

void usb_hid_feed_mouse_byte(hid::HidDev* self, uint8_t b, const hid::EventSink& sink) {
    auto* d = reinterpret_cast<UsbHidDev*>(self);
    if (d->ps2_fb && d->ps2_fb->feed_mouse_byte) {
        d->ps2_fb->feed_mouse_byte(d->ps2_fb, b, sink);
    }
}

} // namespace

hid::HidDev* probe_usb_hid(abi::IoRing& ring) {
    constexpr uint32_t kServiceMs = 10000;
    if (!client_attach(ring, kServiceMs)) return nullptr;
    UsbHidDev& d = g_usb_hid;
    d = UsbHidDev{};
    find_devices(&d);
    d.ps2_fb               = hid::probe_ps2(ring);
    d.base.ps2_aux         = d.ps2_fb->ps2_aux;
    // The i8042 belongs to the fallback, even when USB is the primary
    // event source. Its controller and scan set can be lost across S3.
    d.base.suspend = [](hid::HidDev* self, abi::IoRing& ring) {
        auto* ps2 = reinterpret_cast<UsbHidDev*>(self)->ps2_fb;
        if (ps2 && ps2->suspend) ps2->suspend(ps2, ring);
    };
    d.base.resume = [](hid::HidDev* self, abi::IoRing& ring) {
        auto* ps2 = reinterpret_cast<UsbHidDev*>(self)->ps2_fb;
        if (ps2 && ps2->resume) ps2->resume(ps2, ring);
        self->ps2_aux = ps2 ? ps2->ps2_aux : nullptr;
        if (ps2) self->poll_ms = ps2->poll_ms;
    };
    d.base.name            = "usb-hid";
    d.base.hw_present      = true;
    d.base.poll_ms         = d.ps2_fb->poll_ms;
    d.base.event           = client_event();
    d.base.arm             = [](hid::HidDev*) { return client_arm(); };
    d.base.poll_hw         = usb_hid_poll_hw;
    d.base.feed_scancode   = usb_hid_feed_scancode;
    d.base.feed_mouse_byte = usb_hid_feed_mouse_byte;
    return &d.base;
}

} // namespace usb
