// Hot-pluggable USB serial port server (/dev/ttyUSB0.., /dev/ttyUSB0ctl.., /dev/ttyUSBctl)
// Supports USB CDC-ACM, FTDI, Silicon Labs CP210x, WCH CH340/CH341, and Prolific PL2303.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stddef.h>
#include <stdint.h>

#include "abi/ring.h"
#include "abi/tty.h"
#include "abi/usb.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/memops.h"
#include "common/ready_files.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "common/vec.h"
#include "core/usb.h"
#include "core/usb_client.h"
#include "drivers/usb-serial/usb_serial.h"
#include "usr/usr.h"

namespace {

constexpr size_t kMaxPorts = 16u;

struct ParkedRead {
    abi::IpcMsg msg;
};

struct PortSlot {
    bool used = false;
    uint32_t index = 0;
    serial::UsbSerial* dev = nullptr;
    int32_t ep_data = -1;
    int32_t ep_ctl = -1;
    bool raw = true;
    bool min_byte = true;
    bool echo = false;
    bool signals = false;
    uint32_t fg_pid = 0;
    abi::TtyWindow win{24, 80, 0, 0};
    usr::Vec<ParkedRead> parked;
};

PortSlot g_ports[kMaxPorts];
usr::Vec<uint32_t> g_seen_devs;

int32_t serve_path(abi::IoRing& ring, const char* path, uint32_t flags, uint32_t mode) {
    return usr::ring_call(ring, usr::with_mode(
        usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path),
                      usr::cstr_len(path), flags, 300),
        mode));
}

void unserve_ep(abi::IoRing& ring, int32_t& ep) {
    if (ep >= 0) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnserve, static_cast<uint32_t>(ep), 0, 0, 0, 301));
        ep = -1;
    }
}

void reply_ipc(abi::IoRing& ring, uint32_t req_id, uint32_t status) {
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, req_id, 0, 0, status, 302));
}

bool seen_dev(uint32_t id) {
    for (uint32_t v : g_seen_devs) if (v == id) return true;
    return false;
}

void forget_gone_seen_devs() {
    for (size_t i = g_seen_devs.size(); i > 0; --i) {
        if (!usb::client_present(g_seen_devs[i - 1u])) {
            g_seen_devs[i - 1u] = g_seen_devs.back();
            g_seen_devs.pop();
        }
    }
}

int32_t alloc_port_slot() {
    for (size_t i = 0; i < kMaxPorts; ++i) {
        if (!g_ports[i].used) return static_cast<int32_t>(i);
    }
    return -1;
}

void attach_port(abi::IoRing& ring, serial::UsbSerial* dev) {
    const int32_t idx = alloc_port_slot();
    if (idx < 0) {
        serial::usb_serial_close(dev);
        return;
    }
    PortSlot& s = g_ports[idx];
    s.used = true;
    s.index = static_cast<uint32_t>(idx);
    s.dev = dev;
    s.raw = true;
    s.min_byte = true;
    s.echo = false;
    s.signals = false;
    s.fg_pid = 0;
    s.parked.clear();

    char pdata[32], pctl[32];
    (void)usr::fmt_buf(pdata, "/dev/ttyUSB%u", s.index);
    (void)usr::fmt_buf(pctl, "/dev/ttyUSB%uctl", s.index);
    s.ep_data = serve_path(ring, pdata, abi::kServeTerminal | abi::kServePoll, 0660);
    s.ep_ctl  = serve_path(ring, pctl, 0, 0666);

    usr::KlogLine(ring).s("usb-serial: ttyUSB").u(s.index).s(" (")
        .s(dev->ops ? dev->ops->name : "usb").s(" ")
        .x(dev->vendor, 4).s(":").x(dev->product, 4)
        .s(" if").u(dev->fn.ctrl_iface).s(")");
}

void detach_port(abi::IoRing& ring, PortSlot& s) {
    if (!s.used) return;
    while (!s.parked.empty()) {
        const uint32_t req_id = s.parked[0].msg.req_id;
        for (size_t i = 1; i < s.parked.size(); ++i) s.parked[i - 1u] = s.parked[i];
        s.parked.pop();
        reply_ipc(ring, req_id, 0u); // EOF on unplug
    }
    unserve_ep(ring, s.ep_data);
    unserve_ep(ring, s.ep_ctl);
    usr::KlogLine(ring).s("usb-serial: detached ttyUSB").u(s.index);
    serial::usb_serial_close(s.dev);
    s.dev = nullptr;
    s.used = false;
}

void scan_usb(abi::IoRing& ring) {
    forget_gone_seen_devs();
    abi::UsbDevInfo info{};
    uint32_t after = 0;
    while (usb::client_next(after, &info)) {
        after = info.id;
        if (seen_dev(info.id)) continue;
        (void)g_seen_devs.push(info.id);
        usr::Vec<serial::UsbSerial*> attached;
        if (serial::probe_usb_serial(ring, info, attached)) {
            for (serial::UsbSerial* port : attached) attach_port(ring, port);
        }
    }
}

void answer_parked(abi::IoRing& ring, PortSlot& s) {
    while (!s.parked.empty() && s.dev && serial::usb_serial_rx_avail(s.dev) > 0) {
        abi::IpcMsg m = s.parked[0].msg;
        for (size_t i = 1; i < s.parked.size(); ++i) s.parked[i - 1u] = s.parked[i];
        s.parked.pop();
        char* page = usr::map_client_shm(ring, m.shm_id, m.shm_offset, m.len);
        if (!page) {
            reply_ipc(ring, m.req_id, static_cast<uint32_t>(abi::kErrInval));
            continue;
        }
        const size_t got = serial::usb_serial_read(
            s.dev, reinterpret_cast<uint8_t*>(page + m.shm_offset), m.len);
        if (got < m.len) page[m.shm_offset + got] = '\0';
        reply_ipc(ring, m.req_id, static_cast<uint32_t>(got));
    }
}

size_t format_port_status(const PortSlot& s, char* dst, size_t cap) {
    const serial::UsbSerial* d = s.dev;
    if (!d) return 0;
    size_t pos = usr::fmt_buf(
        dst, cap, "driver=%s vid=0x%04x pid=0x%04x iface=%u baud=%u fmt=%u%c%u dtr=%u rts=%u break=%u mode=%s lines=",
        d->ops ? d->ops->name : "usb",
        static_cast<unsigned>(d->vendor), static_cast<unsigned>(d->product),
        static_cast<unsigned>(d->fn.ctrl_iface), static_cast<unsigned>(d->line.baud),
        static_cast<unsigned>(d->line.data_bits), d->line.parity, static_cast<unsigned>(d->line.stop_bits),
        d->line.dtr ? 1u : 0u, d->line.rts ? 1u : 0u, d->break_on ? 1u : 0u,
        s.raw ? "raw" : "cooked");
    bool any = false;
    auto add_line = [&](uint8_t bit, const char* name) {
        if (!(d->modem_status & bit)) return;
        if (any) pos = usr::fmt_append(dst, cap, pos, ",");
        pos = usr::fmt_append(dst, cap, pos, "%s", name);
        any = true;
    };
    add_line(serial::kModemCts, "cts");
    add_line(serial::kModemDsr, "dsr");
    add_line(serial::kModemDcd, "dcd");
    add_line(serial::kModemRi,  "ri");
    if (!any) pos = usr::fmt_append(dst, cap, pos, "none");
    pos = usr::fmt_append(dst, cap, pos, "\n");
    return pos;
}

uint32_t handle_port_ctl_write(PortSlot& s, const char* src, size_t n) {
    if (!s.dev || s.dev->gone) return static_cast<uint32_t>(abi::kErrReset);
    if (usr::starts_with(src, n, "rawon")) {
        s.raw = true;
        return static_cast<uint32_t>(n);
    }
    if (usr::starts_with(src, n, "rawoff")) {
        s.raw = false;
        return static_cast<uint32_t>(n);
    }
    if (usr::starts_with(src, n, "baud ")) {
        uint32_t b = 0;
        for (size_t i = 5; i < n && src[i] >= '0' && src[i] <= '9'; ++i) {
            b = b * 10u + static_cast<uint32_t>(src[i] - '0');
        }
        if (b < 50u || b > 3000000u) return static_cast<uint32_t>(abi::kErrInval);
        serial::LineConfig lc = s.dev->line;
        lc.baud = b;
        return serial::usb_serial_configure(s.dev, lc) ? static_cast<uint32_t>(n) : static_cast<uint32_t>(abi::kErrIo);
    }
    if (usr::starts_with(src, n, "fmt ") && n >= 7u) {
        const char db = src[4], pa = src[5], sb = src[6];
        if (db < '5' || db > '8' ||
            !(pa == 'n' || pa == 'e' || pa == 'o' || pa == 'N' || pa == 'E' || pa == 'O') ||
            (sb != '1' && sb != '2')) {
            return static_cast<uint32_t>(abi::kErrInval);
        }
        serial::LineConfig lc = s.dev->line;
        lc.data_bits = static_cast<uint8_t>(db - '0');
        lc.parity = (pa >= 'A' && pa <= 'Z') ? static_cast<char>(pa - 'A' + 'a') : pa;
        lc.stop_bits = static_cast<uint8_t>(sb - '0');
        return serial::usb_serial_configure(s.dev, lc) ? static_cast<uint32_t>(n) : static_cast<uint32_t>(abi::kErrIo);
    }
    if (usr::starts_with(src, n, "dtr ") && n >= 5u) {
        return serial::usb_serial_set_modem(s.dev, src[4] != '0', s.dev->line.rts)
            ? static_cast<uint32_t>(n) : static_cast<uint32_t>(abi::kErrIo);
    }
    if (usr::starts_with(src, n, "rts ") && n >= 5u) {
        return serial::usb_serial_set_modem(s.dev, s.dev->line.dtr, src[4] != '0')
            ? static_cast<uint32_t>(n) : static_cast<uint32_t>(abi::kErrIo);
    }
    if (usr::starts_with(src, n, "break ") && n >= 7u) {
        return serial::usb_serial_set_break(s.dev, src[6] != '0')
            ? static_cast<uint32_t>(n) : static_cast<uint32_t>(abi::kErrIo);
    }
    return static_cast<uint32_t>(abi::kErrInval);
}

uint32_t handle_tty_control(PortSlot& s, const abi::IpcMsg& msg, char* client_page) {
    const auto ctrl = static_cast<abi::TtyControl>(msg.file_offset);
    if (ctrl == abi::TtyControl::kGetAttributes) {
        if (!client_page || msg.len < sizeof(abi::TtyAttributes)) return static_cast<uint32_t>(abi::kErrInval);
        abi::TtyAttributes a{};
        a.local_flags = (s.signals ? abi::kTtySignals : 0u) |
                        (!s.raw ? abi::kTtyCanonical : 0u) |
                        (s.echo ? abi::kTtyEcho : 0u);
        a.min_bytes = s.min_byte ? 1u : 0u;
        usr::memops::copy_up(client_page + msg.shm_offset, &a, sizeof(a));
        return static_cast<uint32_t>(sizeof(a));
    }
    if (ctrl == abi::TtyControl::kSetAttributes || ctrl == abi::TtyControl::kSetAttributesFlush) {
        if (!client_page || msg.len < sizeof(abi::TtyAttributes)) return static_cast<uint32_t>(abi::kErrInval);
        abi::TtyAttributes a{};
        usr::memops::copy_up(&a, client_page + msg.shm_offset, sizeof(a));
        s.signals = (a.local_flags & abi::kTtySignals) != 0u;
        s.raw     = (a.local_flags & abi::kTtyCanonical) == 0u;
        s.echo    = (a.local_flags & abi::kTtyEcho) != 0u;
        s.min_byte = a.min_bytes != 0u;
        if (ctrl == abi::TtyControl::kSetAttributesFlush && s.dev) {
            s.dev->rx_head = s.dev->rx_tail;
        }
        return abi::kErrOk;
    }
    if (ctrl == abi::TtyControl::kGetWindow) {
        if (!client_page || msg.len < sizeof(s.win)) return static_cast<uint32_t>(abi::kErrInval);
        usr::memops::copy_up(client_page + msg.shm_offset, &s.win, sizeof(s.win));
        return static_cast<uint32_t>(sizeof(s.win));
    }
    if (ctrl == abi::TtyControl::kSetWindow) {
        if (!client_page || msg.len < sizeof(s.win)) return static_cast<uint32_t>(abi::kErrInval);
        usr::memops::copy_up(&s.win, client_page + msg.shm_offset, sizeof(s.win));
        return abi::kErrOk;
    }
    if (ctrl == abi::TtyControl::kSetForeground) {
        s.fg_pid = static_cast<uint32_t>(msg.len);
        return abi::kErrOk;
    }
    if (ctrl == abi::TtyControl::kSetControlling || ctrl == abi::TtyControl::kDetachControlling) {
        return abi::kErrOk;
    }
    return static_cast<uint32_t>(abi::kErrNotImpl);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    bool usb_attached = usb::client_attach(ring, 0);
    static constexpr char kRootCtl[] = "/dev/ttyUSBctl";
    const int32_t ep_root_ctl = serve_path(ring, kRootCtl, 0, 0666);

    usr::ReadyFiles polled;
    auto port_for_data = [](uint32_t ep) -> PortSlot* {
        for (size_t i = 0; i < kMaxPorts; ++i) {
            if (g_ports[i].used && static_cast<uint32_t>(g_ports[i].ep_data) == ep) return &g_ports[i];
        }
        return nullptr;
    };
    auto port_for_ctl = [](uint32_t ep) -> PortSlot* {
        for (size_t i = 0; i < kMaxPorts; ++i) {
            if (g_ports[i].used && static_cast<uint32_t>(g_ports[i].ep_ctl) == ep) return &g_ports[i];
        }
        return nullptr;
    };
    auto events_of = [&](uint32_t ep, uint32_t /*fid*/) -> uint32_t {
        PortSlot* s = port_for_data(ep);
        if (!s || !s->dev || s->dev->gone) return abi::kPollHup;
        return abi::kPollOut | (serial::usb_serial_rx_avail(s->dev) ? uint32_t{abi::kPollIn} : 0u);
    };

    uint32_t last_gen = 0;
    abi::IpcMsg msg{};
    for (;;) {
        if (!usb_attached) usb_attached = usb::client_attach(ring, 0);
        if (usb_attached) {
            const uint32_t gen = usb::client_generation();
            if (gen != last_gen || last_gen == 0u) {
                last_gen = gen;
                scan_usb(ring);
            }
        }

        bool any_active = false;
        for (size_t i = 0; i < kMaxPorts; ++i) {
            if (!g_ports[i].used) continue;
            serial::usb_serial_poll(g_ports[i].dev);
            if (g_ports[i].dev->gone) {
                detach_port(ring, g_ports[i]);
                continue;
            }
            answer_parked(ring, g_ports[i]);
            any_active = true;
        }
        polled.update(ring, events_of);

        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                      reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 310);
        recv.op_flags |= abi::kIpcRecvTimeout;
        recv.aux[1] = any_active ? 50u : 500u;

        if (usb_attached) {
            if (const uint32_t* ev = usb::client_event()) {
                recv.op_flags |= abi::kIpcRecvWakeFutex;
                recv.aux[2] = reinterpret_cast<uintptr_t>(ev);
                recv.offset = usb::client_arm();
                for (size_t i = 0; i < kMaxPorts; ++i) {
                    if (!g_ports[i].used) continue;
                    serial::usb_serial_poll(g_ports[i].dev);
                    if (g_ports[i].dev->gone) detach_port(ring, g_ports[i]);
                    else answer_parked(ring, g_ports[i]);
                }
                polled.update(ring, events_of);
            }
        }

        const int32_t r = usr::ipc_recv(ring, recv);
        if (r <= 0) continue;

        const uint32_t ep = usr::msg_endpoint(msg);
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kPoll)) {
            polled.add(ring, msg, events_of(ep, msg.fid));
            continue;
        }
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            if (msg.fid != 0) polled.closed(msg);
            reply_ipc(ring, msg.req_id, abi::kErrOk);
            continue;
        }

        char* client_page = usr::map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
        if (msg.shm_id && !client_page) {
            reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrInval));
            continue;
        }

        // Global /dev/ttyUSBctl summary listing.
        if (static_cast<int32_t>(ep) == ep_root_ctl) {
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                if (!msg.shm_id || !client_page) {
                    reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrInval));
                } else {
                    char list[1536];
                    size_t pos = 0;
                    for (size_t i = 0; i < kMaxPorts && pos + 160u < sizeof(list); ++i) {
                        if (!g_ports[i].used || !g_ports[i].dev) continue;
                        pos = usr::fmt_append(list, sizeof(list), pos, "ttyUSB%u ", g_ports[i].index);
                        pos += format_port_status(g_ports[i], list + pos, sizeof(list) - pos);
                    }
                    const size_t n = usr::read_slice(list, pos, msg.file_offset, client_page + msg.shm_offset, msg.len);
                    reply_ipc(ring, msg.req_id, static_cast<uint32_t>(n));
                }
            } else {
                reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrNotImpl));
            }
            continue;
        }

        // Per-port /dev/ttyUSB<N>ctl.
        if (PortSlot* cs = port_for_ctl(ep)) {
            uint32_t st = static_cast<uint32_t>(abi::kErrNotImpl);
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                if (!msg.shm_id || !client_page) {
                    st = static_cast<uint32_t>(abi::kErrInval);
                } else {
                    char buf[256];
                    const size_t pos = format_port_status(*cs, buf, sizeof(buf));
                    st = static_cast<uint32_t>(usr::read_slice(buf, pos, msg.file_offset, client_page + msg.shm_offset, msg.len));
                }
            } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                size_t n = msg.len;
                if (!client_page && n > sizeof(msg.data)) n = sizeof(msg.data);
                st = handle_port_ctl_write(*cs, src, n);
            }
            reply_ipc(ring, msg.req_id, st);
            continue;
        }

        // Per-port /dev/ttyUSB<N> data stream.
        PortSlot* ds = port_for_data(ep);
        if (!ds || !ds->dev || ds->dev->gone) {
            reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrNoEnt));
            continue;
        }

        const bool nonblock = usr::msg_nonblock(msg);
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kIsatty)) {
            reply_ipc(ring, msg.req_id, 1u);
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kTtyControl)) {
            const uint32_t st = handle_tty_control(*ds, msg, client_page);
            polled.update(ring, events_of);
            reply_ipc(ring, msg.req_id, st);
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (!msg.shm_id || !client_page || msg.shm_offset > 4096u || msg.len > 4096u - msg.shm_offset) {
                reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrInval));
            } else {
                serial::usb_serial_poll(ds->dev);
                const bool have = serial::usb_serial_rx_avail(ds->dev) > 0;
                const bool immediate = ds->raw && !ds->min_byte;
                if (!have && !immediate) {
                    if (nonblock) {
                        reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrWouldBlock));
                    } else if (ds->parked.push(ParkedRead{msg})) {
                        // Parked until USB RX arrives or device unplugs.
                    } else {
                        reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrNoMem));
                    }
                } else {
                    const size_t got = serial::usb_serial_read(
                        ds->dev, reinterpret_cast<uint8_t*>(client_page + msg.shm_offset), msg.len);
                    if (got < msg.len) client_page[msg.shm_offset + got] = '\0';
                    polled.update(ring, events_of);
                    reply_ipc(ring, msg.req_id, static_cast<uint32_t>(got));
                }
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const char* src = client_page ? client_page + msg.shm_offset : msg.data;
            size_t n = msg.len;
            if (!client_page && n > sizeof(msg.data)) n = sizeof(msg.data);
            const size_t sent = serial::usb_serial_write(ds->dev, reinterpret_cast<const uint8_t*>(src), n);
            if (sent == 0 && n > 0 && ds->dev->gone) {
                reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrIo));
            } else {
                reply_ipc(ring, msg.req_id, static_cast<uint32_t>(sent));
            }
        } else {
            reply_ipc(ring, msg.req_id, static_cast<uint32_t>(abi::kErrNotImpl));
        }
    }
}
