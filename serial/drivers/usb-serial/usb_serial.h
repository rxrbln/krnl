// Shared USB-to-serial driver framework (CDC-ACM, FTDI, CP210x, CH340/CH341, PL2303)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "core/usb_client.h"
#include "drivers/serial_drv.h"

namespace serial {

// Modem input status bits reported via interrupt notifications or in-band headers.
constexpr uint8_t kModemCts = 1u << 0;
constexpr uint8_t kModemDsr = 1u << 1;
constexpr uint8_t kModemRi  = 1u << 2;
constexpr uint8_t kModemDcd = 1u << 3;

struct UsbSerial;

// Protocol operations for a USB serial chip family (all USB pipe/FIFO mechanics are shared in UsbSerial).
struct UsbSerialOps {
    const char* name;
    usb::UsbSerialKind kind;
    // Optional: chip-specific initialization / variant detection (runs after interfaces are claimed).
    bool (*setup)(UsbSerial* d);
    // Applies baud rate, data bits, parity, stop bits, and DTR/RTS modem lines.
    bool (*configure)(UsbSerial* d, const LineConfig& line);
    // Optional: fast modem-line-only update (falls back to configure() when null).
    bool (*set_modem)(UsbSerial* d, bool dtr, bool rts);
    // Optional: assert/deassert TX break condition.
    bool (*set_break)(UsbSerial* d, bool on);
    // Optional: decodes a raw Bulk-IN packet into payload bytes (null = raw passthrough).
    uint32_t (*rx_decode)(UsbSerial* d, const uint8_t* pkt, uint32_t len, uint8_t* out, uint32_t out_cap);
    // Optional: decodes an Interrupt-IN notification packet (updates modem_status).
    void (*notify)(UsbSerial* d, const uint8_t* pkt, uint32_t len);
    // Optional: chip shutdown on close/detach.
    void (*close)(UsbSerial* d);
};

// Reference-counted device handle shared across ports of a multi-port adapter (FT2232/4232, CP2105/2108, dual CDC-ACM).
struct UsbSerialDevice {
    usb::UsbHcd* hcd = nullptr;
    uint32_t dev_id = 0;
    uint32_t refs = 0;
};

struct UsbSerial {
    SerialDev base{}; // first member so SerialDev* casts cleanly to UsbSerial*
    UsbSerialDevice* shared = nullptr;
    usb::UsbHcd* hcd = nullptr;
    abi::IoRing* ring = nullptr;
    const UsbSerialOps* ops = nullptr;
    usb::UsbSerialFunction fn{};
    usb::UsbPipe rx{}, tx{}, notify{};

    uint32_t dev_id = 0;
    uint16_t vendor = 0, product = 0;
    uint16_t bcd_device = 0;
    LineConfig line{};
    uint8_t  modem_status = 0;
    bool     break_on = false;
    bool     gone = false;

    uint32_t rx_buf_size = 512;
    uint32_t tx_buf_size = 512;
    uint32_t tx_next = 0, tx_busy = 0;

    // Decoded RX byte ring buffer.
    static constexpr uint32_t kRxRingSize = 8192u;
    uint8_t  rx_ring[kRxRingSize]{};
    uint32_t rx_head = 0, rx_tail = 0;

    // Compact chip-specific variant flags (avoid heap allocations per port).
    uint8_t  chip_variant = 0; // FTDI: 0=AM, 1=BM/R/X, 2=H; PL2303: 0=classic, 1=HX, 2=HXN; CH34x: version
    uint8_t  chip_flags = 0;   // FTDI: bit0=multi_iface; CP210x: bit0=legacy_bauddiv
    uint8_t  rx_errors = 0;
    uint8_t  tx_errors = 0;
};

// Control transfer helper on the port's USB device. Returns bytes transferred or negative on error.
int32_t usb_serial_ctrl(UsbSerial* d, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx,
                        void* data = nullptr, uint16_t len = 0);

// Reads the 18-byte USB Device Descriptor to populate d->bcd_device (returns false if request stalls).
bool usb_serial_read_bcd_device(UsbSerial* d);

// Shared CDC-ACM control & notification helpers (reused by both CDC-ACM and Prolific PL2303).
bool usb_serial_cdc_line_coding(UsbSerial* d, const LineConfig& line);
bool usb_serial_cdc_control_line_state(UsbSerial* d, bool dtr, bool rts);
bool usb_serial_cdc_send_break(UsbSerial* d, bool on);
void usb_serial_cdc_notify(UsbSerial* d, const uint8_t* pkt, uint32_t len);

// Chip protocol descriptors (defined in chips.cc).
extern const UsbSerialOps kUsbSerialCdcAcm;
extern const UsbSerialOps kUsbSerialFtdi;
extern const UsbSerialOps kUsbSerialCp210x;
extern const UsbSerialOps kUsbSerialCh34x;
extern const UsbSerialOps kUsbSerialPl2303;

const UsbSerialOps* usb_serial_ops_for(usb::UsbSerialKind kind);

// Probes a USB device and appends all attached serial ports (1..N for multi-port bridges) to `out`.
bool probe_usb_serial(abi::IoRing& ring, const abi::UsbDevInfo& info, usr::Vec<UsbSerial*>& out);

// Block I/O, polling, line configuration, and clean teardown.
void   usb_serial_poll(UsbSerial* d);
size_t usb_serial_rx_avail(const UsbSerial* d);
size_t usb_serial_read(UsbSerial* d, uint8_t* dst, size_t len);
size_t usb_serial_write(UsbSerial* d, const uint8_t* src, size_t len);
bool   usb_serial_configure(UsbSerial* d, const LineConfig& line);
bool   usb_serial_set_modem(UsbSerial* d, bool dtr, bool rts);
bool   usb_serial_set_break(UsbSerial* d, bool on);
void   usb_serial_close(UsbSerial* d);

} // namespace serial
