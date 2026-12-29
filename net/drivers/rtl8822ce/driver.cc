// Realtek RTL8822CE PCIe Wi-Fi
// SPDX-License-Identifier: GPL-2.0-only
// Power transitions adapted from Linux rtw88/rtw8822c.c
// Copyright(c) 2018-2019 Realtek Corporation

#include "abi/endian.h"
#include "common/klog.h"
#include "drivers/nic.h"
#include "efuse.h"
#include "wifi/wifi.h"

namespace net::rtl8822ce {

#include "rtl8822ce_firmware.h"

#ifdef KRNL_RTL8822CE_FIRMWARE
struct Device {
    abi::IoRing& ring;
    uintptr_t base;

    struct Reg16 {
        volatile uint16_t* p;
        operator uint16_t() const { return abi::le16_to_cpu(*p); }
        Reg16& operator=(uint16_t v) { *p = abi::cpu_to_le16(v); return *this; }
    };
    struct Reg32 {
        volatile uint32_t* p;
        operator uint32_t() const { return abi::le32_to_cpu(*p); }
        Reg32& operator=(uint32_t v) { *p = abi::cpu_to_le32(v); return *this; }
    };

    volatile uint8_t& byte(unsigned reg) const { return *reinterpret_cast<volatile uint8_t*>(base + reg); }
    Reg32 dword(unsigned reg) const { return Reg32{reinterpret_cast<volatile uint32_t*>(base + reg)}; }
    void modify(unsigned reg, unsigned clear, unsigned set) const {
        byte(reg) = (byte(reg) & ~clear) | set;
    }
    bool wait(unsigned reg, unsigned mask, unsigned want) const {
        for (unsigned i = 0; i < 100; ++i) {
            if ((byte(reg) & mask) == want) return true;
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 1, 114));
        }
        usr::KlogLine(ring).s("rtl8822ce: timeout at ").x(reg, 4).s(" value ").x(byte(reg), 2);
        return false;
    }

    Reg16 half(unsigned reg) const { return Reg16{reinterpret_cast<volatile uint16_t*>(base + reg)}; }

    // Use the packet-buffer aperture as staging memory. DDMA copies
    // each page to the MCU and accumulates the section checksum.
    bool section(unsigned offset, unsigned size, uint32_t dst) const {
        dword(0x1208) = 1u << 25;
        for (unsigned pos = 0; pos < size; pos += 4096) {
            unsigned count = size - pos > 4096 ? 4096 : size - pos;
            for (unsigned i = 0; i < count; i += 4) {
                dword(0x8000 + i) = abi::rd_le32(firmware + offset + pos + i);
            }
            dword(0x1200) = 0x18780000;
            dword(0x1204) = dst + pos;
            dword(0x1208) = 0xa0000000 | (pos ? 1u << 24 : 0) | count;
            if (!wait(0x120b, 0x80, 0)) return false;
        }
        if (dword(0x1208) & (1u << 27)) {
            usr::KlogLine(ring).s("rtl8822ce: bad firmware checksum at ").x(dst).s(" data ").x(dword(0x8000));
            return false;
        }
        return true;
    }

    bool start_firmware() const {
        dword(0x1080) = dword(0x1080) | 0x10100;
        modify(3, 4, 0xd8);
        modify(0x1103, 15, 12);
        if (byte(0x82) & 0x10) {
            modify(0x82, 0x10, 0);
            modify(0x42, 8, 0);
        }
        modify(0x1d, 1, 0);
        const auto cr = byte(0x100);
        byte(0x100) = 5;
        modify(0x1082, 1, 0);
        modify(9, 0x40, 0);
        modify(0x1082, 0, 1);
        modify(9, 0, 0x40);
        half(0x80) = (half(0x80) & 0x3800) | 1;
        const auto page = half(0x140);
        const auto gate = byte(0x60a);
        modify(0x60a, 0, 8);
        half(0x140) = (page & 0xf000) | 0x780;
        // Verified 9.9.15 header, including eight checksum bytes per region.
        constexpr unsigned dmem = 0x4b88, imem = 0xd338, emem = 0x1f868;
        static_assert(64 + dmem + imem + emem == sizeof(firmware));
        bool ok = section(64, dmem, 0x200000) && section(64 + dmem, imem, 0x30000)
                  && section(64 + dmem + imem, emem, 0x100000);
        half(0x140) = page;
        byte(0x60a) = gate;
        byte(0x100) = cr;
        if (!ok) return false;
        half(0x80) = 0x4078;
        modify(0x1d, 0, 1);
        modify(3, 0, 4);
        return wait(0x81, 0xff, 0xc0) && half(0x80) == 0xc078;
    }

    bool power_on() const {
        // Unlock the system registers, route the RF controls and hold
        // both baseband and RF paths in reset during MAC power-up.
        byte(0x1c) = 0;
        modify(0x75, 0, 1);
        modify(0x67, 0, 0x30);
        modify(0x4f, 6, 0);
        modify(0x40, 0, 4);
        modify(2, 3, 0);
        modify(0x1f, 7, 0);
        modify(0xef, 7, 0);

        modify(0x2e, 0, 4);
        modify(0x2d, 1, 0);
        modify(0x7f, 0x80, 0);
        modify(5, 0x9c, 0);
        modify(0x75, 0, 1);
        bool ready = wait(6, 2, 2);
        modify(0x75, 1, 0);
        if (!ready) return false;
        modify(0x2e, 8, 0);
        modify(6, 0, 1);
        modify(5, 0x18, 0);
        modify(0x1018, 0, 4);
        modify(5, 0, 1);
        if (!wait(5, 1, 0)) return false;
        modify(0x74, 0, 0x20);
        modify(0x71, 0x10, 0);
        modify(0x62, 0, 0xe0);
        modify(0x61, 0xe0, 0);
        modify(0x1f, 0xc0, 0x80);
        modify(0xef, 0xc0, 0x80);
        modify(0x1045, 0, 0x10);
        modify(0x10, 0, 4);
        modify(0x1064, 0, 2);
        return true;
    }

    void power_off() const {
        modify(0x93, 8, 0);
        byte(0x1f) = 0;
        byte(0xef) = 0;
        modify(0x1045, 0x10, 0);
        modify(0x49, 2, 0);
        modify(6, 0, 1);
        modify(2, 2, 0);
        modify(5, 0, 2);
        if (!wait(5, 2, 0)) return;
        modify(0x67, 0x20, 0);
        modify(0x81, 0xc0, 0);
        modify(0x90, 2, 0);
        byte(0x92) = 0x20;
        byte(0x93) = 4;
        modify(5, 0, 4);
    }

    bool read_efuse(Efuse& efuse) const {
        modify(0x35, 3, 0); // Wi-Fi bank
        modify(0x29, 1, 0); // disable programming voltage
        uint8_t raw[Efuse::kUsable];
        const uint32_t ctrl = dword(0x30) & 0x7ffc0000u;
        for (unsigned i = 0; i < sizeof(raw); ++i) {
            dword(0x30) = ctrl | (i << 8);
            unsigned retry = 0;
            uint32_t data;
            do {
                data = dword(0x30);
                if (++retry == 10000 || data == 0xffffffffu) return false;
            } while (!(data & 0x80000000u));
            raw[i] = data;
        }
        return efuse.decode(raw, sizeof(raw)) && efuse.valid();
    }
};

#include "radio.h"

#endif
} // namespace net::rtl8822ce

namespace net {
NicDev* probe_rtl8822ce_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
#ifndef KRNL_RTL8822CE_FIRMWARE
    (void)p;
    usr::KlogLine(ring).s("rtl8822ce: build with RTL8822CE_FIRMWARE=path/to/rtw8822c_fw.bin");
    return nullptr;
#else
    rtl8822ce::Device d{ring, abi::pci_bar_va(p, 2)};
    if (!d.base || p.bar[2].size < 0x9000) {
        usr::KlogLine(ring).s("rtl8822ce: missing BAR2");
        return nullptr;
    }
    const auto cfg = d.dword(0xf0);
    if (((cfg >> 12) & 15) != 3) {
        usr::KlogLine(ring).s("rtl8822ce: unsupported chip revision ").x(cfg);
        return nullptr;
    }
    if (d.byte(0x100) != 0xea) d.power_off();
    rtl8822ce::Efuse efuse{};
    if (!d.power_on() || !d.read_efuse(efuse)) {
        usr::KlogLine(ring).s("rtl8822ce: cannot read factory settings");
    } else if (efuse.map[0xca] != 1) {
        usr::KlogLine(ring).s("rtl8822ce: unsupported RF front end ").u(efuse.map[0xca]);
    } else if (!d.start_firmware()) {
        usr::KlogLine(ring).s("rtl8822ce: firmware startup failed ").x(d.half(0x80), 4);
    } else if (auto* nic = rtl8822ce::attach(d, p, efuse)) {
        usr::KlogLine(ring).s("rtl8822ce: cut D, RFE 1, firmware 9.9.15, IRQ ").u(nic->irq_id);
        return nic;
    }
    d.power_off();
    return nullptr;
#endif
}
} // namespace net
