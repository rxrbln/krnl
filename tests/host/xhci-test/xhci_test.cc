// xHCI slot-context lifetime after Disable Slot completion or failure
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include "../../../usb/hcd/xhci.cc"

namespace usb {

uintptr_t freed_dma = 0;
void usb_dma_free(uintptr_t va) { freed_dma = va; }

namespace {

XhciSlot* make_slot(XhciHcd& x, uint64_t* dcbaa) {
    auto* s = static_cast<XhciSlot*>(usr::malloc(sizeof(XhciSlot)));
    *s = {};
    s->slot_id = 1;
    s->port = 2;
    s->usb_addr = 7;
    s->va = 0x12340000u;
    x.slots = x.fresh = s;
    x.va = reinterpret_cast<uintptr_t>(dcbaa);
    dcbaa[1] = 0x56780000u;
    freed_dma = 0;
    return s;
}

void test_failed_disable() {
    XhciHcd x{};
    uint64_t dcbaa[2]{};
    XhciSlot* s = make_slot(x, dcbaa);
    x.finish_drop(s, false);
    CHECK(x.slots == s && s->usb_addr == 0);
    CHECK(x.fresh == nullptr && x.retry_port == 2);
    CHECK(dcbaa[1] == 0x56780000u && freed_dma == 0);
    usr::free(s);
}

void test_confirmed_disable() {
    XhciHcd x{};
    uint64_t dcbaa[2]{};
    XhciSlot* s = make_slot(x, dcbaa);
    x.finish_drop(s, true);
    CHECK(x.slots == nullptr && x.fresh == nullptr);
    CHECK(dcbaa[1] == 0 && freed_dma == 0x12340000u);
}

} // namespace
} // namespace usb

int main() {
    usb::test_failed_disable();
    usb::test_confirmed_disable();
    return fake::result("xhci slot lifetime");
}
