// HID input device discovery and driver probe dispatcher
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb_hid.h"
#include "drivers/hid_drv.h"
#include "common/pci_client.h"
#include "common/read_all.h"

namespace hid {
namespace {

struct CompositeHidDev {
    HidDev  base{};
    HidDev* primary = nullptr;
    HidDev* secondary = nullptr;
};

CompositeHidDev g_composites[3]{};
size_t g_composite_count = 0;

uint32_t composite_arm(HidDev* self) {
    auto* c = reinterpret_cast<CompositeHidDev*>(self);
    return (c->primary && c->primary->arm) ? c->primary->arm(c->primary) : 0u;
}

void composite_poll_hw(HidDev* self, abi::IoRing& ring, const EventSink& sink) {
    auto* c = reinterpret_cast<CompositeHidDev*>(self);
    if (c->primary && c->primary->poll_hw) c->primary->poll_hw(c->primary, ring, sink);
    if (c->secondary && c->secondary->poll_hw) c->secondary->poll_hw(c->secondary, ring, sink);
}

void composite_feed_scancode(HidDev* self, uint8_t sc, const EventSink& sink) {
    auto* c = reinterpret_cast<CompositeHidDev*>(self);
    if (c->primary && c->primary->feed_scancode) c->primary->feed_scancode(c->primary, sc, sink);
}

void composite_feed_mouse_byte(HidDev* self, uint8_t b, const EventSink& sink) {
    auto* c = reinterpret_cast<CompositeHidDev*>(self);
    if (c->primary && c->primary->feed_mouse_byte) c->primary->feed_mouse_byte(c->primary, b, sink);
}

HidDev* wrap_with_secondary(HidDev* primary, HidDev* secondary) {
    if (!secondary) return primary;
    if (!primary) return secondary;
    if (g_composite_count >= sizeof(g_composites) / sizeof(g_composites[0])) return primary;
    CompositeHidDev& comp = g_composites[g_composite_count++];
    comp = CompositeHidDev{};
    comp.primary = primary;
    comp.secondary = secondary;
    comp.base.ps2_aux         = primary->ps2_aux;
    comp.base.name            = primary->name;
    comp.base.hw_present      = primary->hw_present || secondary->hw_present;
    comp.base.kbd_irq         = primary->kbd_irq ? primary->kbd_irq : secondary->kbd_irq;
    comp.base.mouse_irq       = primary->mouse_irq ? primary->mouse_irq : secondary->mouse_irq;
    if (primary->poll_ms && secondary->poll_ms) {
        comp.base.poll_ms = primary->poll_ms < secondary->poll_ms ? primary->poll_ms : secondary->poll_ms;
    } else {
        comp.base.poll_ms = primary->poll_ms ? primary->poll_ms : secondary->poll_ms;
    }
    comp.base.suspend = [](HidDev* self, abi::IoRing& ring) {
        auto* c = reinterpret_cast<CompositeHidDev*>(self);
        if (c->secondary->suspend) c->secondary->suspend(c->secondary, ring);
        if (c->primary->suspend) c->primary->suspend(c->primary, ring);
    };
    comp.base.resume = [](HidDev* self, abi::IoRing& ring) {
        auto* c = reinterpret_cast<CompositeHidDev*>(self);
        if (c->primary->resume) c->primary->resume(c->primary, ring);
        if (c->secondary->resume) c->secondary->resume(c->secondary, ring);
        self->ps2_aux = c->primary->ps2_aux;
    };
    comp.base.event           = primary->event;
    comp.base.arm             = primary->arm ? composite_arm : nullptr;
    comp.base.poll_hw         = composite_poll_hw;
    comp.base.feed_scancode   = composite_feed_scancode;
    comp.base.feed_mouse_byte = composite_feed_mouse_byte;
    return &comp.base;
}

} // namespace

HidDev* probe_hid(abi::IoRing& ring) {
    // 0. Prefer an input driver that runs in a process of its own (/ext2/drv/virtio-input-drv).
    if (HidDev* ipc = probe_hid_ipc(ring)) return ipc;

    HidDev* primary = nullptr;
    // 1. Scan /dev/pci for VirtIO-Input (1af4:1052) or SGI Octane IOC3 PS/2 (10a9:0003).
    {
        usr::Vec<char> pbuf;
        if (usr::read_all(ring, "/dev/pci", pbuf)) {
            usr::for_each_pci_row(pbuf.data(), [&](const usr::PciRow& r) {
                const bool is_virtio = (r.vendor == abi::kPciVendVirtio && r.device == abi::kPciDevVirtioInpModern);
                const bool is_ioc3   = (r.vendor == abi::kPciVendSgi && r.device == abi::kPciDevSgiIoc3);
                if (!is_virtio && !is_ioc3) return true;
                abi::PciDevInfo pinfo{};
                if (usr::pci_map(ring, r.bdf, &pinfo) == 0) {
                    if (HidDev* d = is_virtio ? probe_virtio_input_pci(ring, pinfo) : probe_ioc3_ps2_pci(ring, pinfo)) {
                        primary = d;
                        return false;
                    }
                }
                return true;
            });
        }
    }
    // 2. Platform handheld gamepad (RK3326 / R36S) or USB / PS/2.
    if (!primary) primary = probe_rk_gamepad(ring);
    if (!primary) primary = usb::probe_usb_hid(ring);
    if (!primary) primary = probe_ps2(ring);

    g_composite_count = 0;

    // 3. Also attach HID-over-I2C (Precision Touchpads), Apple SPI HID (M1), and Apple DockChannel HID (M2-M5).
    primary = wrap_with_secondary(primary, probe_i2c_hid(ring));
    primary = wrap_with_secondary(primary, probe_apple_spi_hid(ring));
    primary = wrap_with_secondary(primary, probe_apple_dockchannel_hid(ring));
    return primary;
}

} // namespace hid
