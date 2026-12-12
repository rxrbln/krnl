#include "common/ring_client.h"

namespace {

// Direct user-space hardware UART driver (no kernel console syscalls!).
void hw_putc_raw(const abi::ConsoleDevInfo& dev, char c) {
    if (dev.kind == abi::kConsole16550Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        while ((*reinterpret_cast<volatile uint8_t*>(base + 5) & (1u << 5)) == 0) {}
        *reinterpret_cast<volatile uint8_t*>(base + 0) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsolePl011Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        while ((*reinterpret_cast<volatile uint32_t*>(base + 0x18) & (1u << 5)) != 0) {}
        *reinterpret_cast<volatile uint32_t*>(base + 0x00) = static_cast<uint32_t>(static_cast<uint8_t>(c));
    } else if (dev.kind == abi::kConsoleEsccMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        while ((*reinterpret_cast<volatile uint8_t*>(base + 0x20) & 0x04u) == 0) {}
        *reinterpret_cast<volatile uint8_t*>(base + 0x30) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsole16550Stride256) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        while ((*reinterpret_cast<volatile uint8_t*>(base + 0x500) & (1u << 5)) == 0) {}
        *reinterpret_cast<volatile uint8_t*>(base + 0x000) = static_cast<uint8_t>(c);
    }
#if defined(__i386__) || defined(__x86_64__)
    else if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        uint8_t lsr = 0;
        do {
            asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(port + 5)));
        } while ((lsr & 0x20) == 0);
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(c)), "Nd"(port));
    }
#endif
}

void hw_write(const abi::ConsoleDevInfo& dev, const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') hw_putc_raw(dev, '\r');
        hw_putc_raw(dev, s[i]);
    }
}

bool hw_getc_nonblock(const abi::ConsoleDevInfo& dev, char* out) {
    if (dev.kind == abi::kConsole16550Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if ((*reinterpret_cast<volatile uint8_t*>(base + 5) & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 0));
            return true;
        }
    } else if (dev.kind == abi::kConsolePl011Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if ((*reinterpret_cast<volatile uint32_t*>(base + 0x18) & (1u << 4)) == 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint32_t*>(base + 0x00) & 0xFFu);
            return true;
        }
    } else if (dev.kind == abi::kConsoleEsccMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if ((*reinterpret_cast<volatile uint8_t*>(base + 0x20) & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 0x30));
            return true;
        }
    } else if (dev.kind == abi::kConsole16550Stride256) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if ((*reinterpret_cast<volatile uint8_t*>(base + 0x500) & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 0x000));
            return true;
        }
    }
#if defined(__i386__) || defined(__x86_64__)
    else if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        uint8_t lsr = 0;
        asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(port + 5)));
        if ((lsr & 0x01u) != 0) {
            uint8_t ch = 0;
            asm volatile("inb %1, %0" : "=a"(ch) : "Nd"(port));
            *out = static_cast<char>(ch);
            return true;
        }
    }
#endif
    return false;
}

void hw_enable_rx_irq(const abi::ConsoleDevInfo& dev) {
    if (dev.kind == abi::kConsole16550Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        *reinterpret_cast<volatile uint8_t*>(base + 1) = 0x01u; // IER: ERBFI
    } else if (dev.kind == abi::kConsolePl011Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        *reinterpret_cast<volatile uint32_t*>(base + 0x38) = (1u << 4); // IMSC: RXIM
    }
#if defined(__i386__) || defined(__x86_64__)
    else if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x01)), "Nd"(static_cast<uint16_t>(port + 1)));
    }
#endif
}

void hw_configure_uart(const abi::ConsoleDevInfo& dev, uint32_t baud) {
    if (baud == 0) baud = 115200u;
    uint32_t div = 115200u / baud;
    if (div == 0) div = 1;
    if (div > 65535u) div = 65535u;
#if defined(__i386__) || defined(__x86_64__)
    if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x00)), "Nd"(static_cast<uint16_t>(port + 1)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x80)), "Nd"(static_cast<uint16_t>(port + 3)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(div & 0xFFu)), "Nd"(static_cast<uint16_t>(port + 0)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>((div >> 8) & 0xFFu)), "Nd"(static_cast<uint16_t>(port + 1)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x03)), "Nd"(static_cast<uint16_t>(port + 3)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0xC7)), "Nd"(static_cast<uint16_t>(port + 2)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x0B)), "Nd"(static_cast<uint16_t>(port + 4)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x01)), "Nd"(static_cast<uint16_t>(port + 1)));
    }
#else
    (void)dev;
    (void)div;
#endif
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    // Claim direct hardware UART capability + console IRQ delegation.
    abi::ConsoleDevInfo dev{};
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                       reinterpret_cast<uintptr_t>(&dev),
                                       sizeof(dev), 0, 100));
    const int32_t irq_ok = (dev.irq != 0)
        ? usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, dev.irq, 0, 0, 0, 106))
        : -1;

    static constexpr char kCtlPath[] = "/dev/consctl";
    static constexpr char kPtsPath[] = "/dev/pts";
    static constexpr char kPath[]    = "/dev/cons";
    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kCtlPath),
                                                              sizeof(kCtlPath) - 1, 0, 107));
    const int32_t ep_pts = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kPtsPath),
                                                              sizeof(kPtsPath) - 1, 1, 108));
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, 0, 101));

    if (irq_ok == 0) {
        hw_enable_rx_irq(dev);
        static constexpr char kReady[] = "[cons-srv] driving UART directly from U-mode (zero-copy SHM + IRQ delegated)\n";
        hw_write(dev, kReady, sizeof(kReady) - 1);
    } else {
        static constexpr char kReady[] = "[cons-srv] driving UART directly from U-mode (zero-copy SHM ready)\n";
        hw_write(dev, kReady, sizeof(kReady) - 1);
    }

    // Circular RX line buffer for /dev/cons input (UART RX + /dev/consctl inject).
    constexpr size_t kRxCap = 256;
    static char rx_ring[kRxCap];
    uint32_t rx_head = 0;
    uint32_t rx_tail = 0;
    bool raw_mode = false;
    uint32_t fg_pid = 0;
    uint32_t baud_rate = 115200u;

    // Pseudo-terminal (PTY) pairs served at /dev/pts/{0,1}/{master,slave,ctl}.
    constexpr size_t kMaxPtys = 2;
    struct Pty {
        char     m2s[kRxCap];
        uint32_t m2s_h;
        uint32_t m2s_t;
        char     s2m[kRxCap];
        uint32_t s2m_h;
        uint32_t s2m_t;
        uint32_t fg_pid;
        bool     raw;
    };
    static Pty ptys[kMaxPtys]{};
    auto pty_eq = [](const char* a, const char* b) -> bool {
        while (*a && *b) { if (*a++ != *b++) return false; }
        return *a == '\0' && *b == '\0';
    };

    auto send_sigint = [&]() {
        rx_head = rx_tail;
        if (fg_pid != 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, fg_pid, 0, 0, abi::kSigInt, 110));
        }
    };

    auto push_rx_char = [&](char c) {
        if (!raw_mode) {
            if (c == 0x03) { // Ctrl-C -> SIGINT to foreground task
                send_sigint();
                return;
            }
            if (c == '\r') c = '\n';
            if ((c == '\b' || c == 0x7F) && rx_tail > rx_head) {
                --rx_tail;
                return;
            }
        }
        if (rx_tail - rx_head < kRxCap) {
            rx_ring[rx_tail % kRxCap] = c;
            ++rx_tail;
        }
    };

    auto drain_uart_rx = [&]() {
        char ch = 0;
        while (hw_getc_nonblock(dev, &ch)) {
            if (raw_mode) {
                push_rx_char(ch);
            } else if (ch == 0x03) {
                hw_write(dev, "^C\n", 3);
                send_sigint();
            } else if (ch == '\r' || ch == '\n') {
                hw_write(dev, "\n", 1);
                push_rx_char('\n');
            } else if (ch == '\b' || ch == 0x7F) {
                if (rx_tail > rx_head) {
                    hw_write(dev, "\b \b", 3);
                    push_rx_char('\b');
                }
            } else if (ch >= 0x20 && ch < 0x7F) {
                hw_putc_raw(dev, ch);
                push_rx_char(ch);
            }
        }
    };

    auto rx_has_line = [&]() -> bool {
        if (raw_mode) return rx_tail != rx_head;
        if (rx_tail - rx_head >= kRxCap) return true;
        for (uint32_t i = rx_head; i != rx_tail; ++i) {
            if (rx_ring[i % kRxCap] == '\n') return true;
        }
        return false;
    };

    abi::IpcMsg msg;
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             abi::kIpcRecvAny,
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 102));
        if (r > 0) {
            char* client_page = usr::map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
            if (msg.shm_id && !client_page) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, abi::kErrInval, 104));
                continue;
            }
            uint32_t reply_status = abi::kErrOk;
            if (static_cast<int32_t>(msg.reserved) == ep_pts) {
                if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
                    int32_t fid = abi::kErrNoEnt;
                    if (pty_eq(msg.data, "0/master")) fid = 1;
                    else if (pty_eq(msg.data, "0/slave")) fid = 2;
                    else if (pty_eq(msg.data, "0/ctl")) fid = 3;
                    else if (pty_eq(msg.data, "1/master")) fid = 4;
                    else if (pty_eq(msg.data, "1/slave")) fid = 5;
                    else if (pty_eq(msg.data, "1/ctl")) fid = 6;
                    reply_status = static_cast<uint32_t>(fid);
                } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
                    reply_status = abi::kErrOk;
                } else if (msg.fid >= 1 && msg.fid <= 6) {
                    const uint32_t idx = (msg.fid - 1u) / 3u;
                    const uint32_t role = (msg.fid - 1u) % 3u; // 0=master, 1=slave, 2=ctl
                    Pty& pty = ptys[idx];
                    if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                        const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                        size_t n = msg.len;
                        if (role == 0) { // master write -> slave RX through line discipline
                            for (size_t i = 0; i < n; ++i) {
                                char c = src[i];
                                if (!pty.raw) {
                                    if (c == 0x03) {
                                        pty.m2s_h = pty.m2s_t;
                                        if (pty.fg_pid != 0) {
                                            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, pty.fg_pid,
                                                                               0, 0, abi::kSigInt, 111));
                                        }
                                        continue;
                                    }
                                    if (c == '\r') c = '\n';
                                    if (c == '\b' || c == 0x7F) {
                                        if (pty.m2s_t > pty.m2s_h) --pty.m2s_t;
                                        continue;
                                    }
                                }
                                if (pty.m2s_t - pty.m2s_h < kRxCap) {
                                    pty.m2s[pty.m2s_t % kRxCap] = c;
                                    ++pty.m2s_t;
                                }
                            }
                        } else if (role == 1) { // slave write -> master RX
                            for (size_t i = 0; i < n; ++i) {
                                if (pty.s2m_t - pty.s2m_h < kRxCap) {
                                    pty.s2m[pty.s2m_t % kRxCap] = src[i];
                                    ++pty.s2m_t;
                                }
                            }
                        } else { // ctl write: "reset", "rawon", "rawoff", or "fg <pid>"
                            if (n >= 5 && src[0] == 'r' && src[1] == 'e' && src[2] == 's' && src[3] == 'e' && src[4] == 't') {
                                pty.m2s_h = pty.m2s_t = 0;
                                pty.s2m_h = pty.s2m_t = 0;
                                pty.fg_pid = 0;
                                pty.raw = false;
                            } else if (n >= 5 && src[0] == 'r' && src[1] == 'a' && src[2] == 'w' && src[3] == 'o' && src[4] == 'n') {
                                pty.raw = true;
                            } else if (n >= 6 && src[0] == 'r' && src[1] == 'a' && src[2] == 'w' && src[3] == 'o' && src[4] == 'f' && src[5] == 'f') {
                                pty.raw = false;
                            } else if (n > 3 && src[0] == 'f' && src[1] == 'g' && src[2] == ' ') {
                                uint32_t pid = 0;
                                for (size_t i = 3; i < n && src[i] >= '0' && src[i] <= '9'; ++i) {
                                    pid = pid * 10u + static_cast<uint32_t>(src[i] - '0');
                                }
                                pty.fg_pid = pid;
                            }
                        }
                        reply_status = static_cast<uint32_t>(n);
                    } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && msg.shm_id != 0) {
                        char* dst = client_page;
                        size_t got = 0;
                        if (dst) {
                            if (role == 0) { // master read <- slave TX (s2m)
                                while (got < msg.len && pty.s2m_h != pty.s2m_t) {
                                    dst[msg.shm_offset + got] = pty.s2m[pty.s2m_h % kRxCap];
                                    ++pty.s2m_h;
                                    ++got;
                                }
                            } else if (role == 1) { // slave read <- master TX (m2s)
                                if (pty.raw) {
                                    while (got < msg.len && pty.m2s_h != pty.m2s_t) {
                                        dst[msg.shm_offset + got] = pty.m2s[pty.m2s_h % kRxCap];
                                        ++pty.m2s_h;
                                        ++got;
                                    }
                                } else {
                                    bool has_nl = (pty.m2s_t - pty.m2s_h >= kRxCap);
                                    for (uint32_t i = pty.m2s_h; i != pty.m2s_t && !has_nl; ++i) {
                                        if (pty.m2s[i % kRxCap] == '\n') has_nl = true;
                                    }
                                    if (has_nl) {
                                        while (got < msg.len && pty.m2s_h != pty.m2s_t) {
                                            const char c = pty.m2s[pty.m2s_h % kRxCap];
                                            ++pty.m2s_h;
                                            dst[msg.shm_offset + got] = c;
                                            ++got;
                                            if (c == '\n') break;
                                        }
                                    }
                                }
                            } else { // ctl read
                                char st[32];
                                size_t p = 0;
                                p = usr::append_str(st, p, "pty=");
                                p = usr::append_uint(st, p, idx);
                                p = usr::append_str(st, p, " fg=");
                                p = usr::append_uint(st, p, pty.fg_pid);
                                got = (p < msg.len) ? p : msg.len;
                                for (size_t i = 0; i < got; ++i) dst[msg.shm_offset + i] = st[i];
                            }
                            if (got < msg.len) dst[msg.shm_offset + got] = '\0';
                        }
                        reply_status = static_cast<uint32_t>(got);
                    }
                }
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                                   0, 0, reply_status, 103));
                continue;
            } else if (static_cast<int32_t>(msg.reserved) == ep_ctl) {
                if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                    const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                    size_t n = msg.len;
                    // "inject <text>" feeds characters into the console RX line discipline.
                    if (n > 7 && src[0] == 'i' && src[1] == 'n' && src[2] == 'j' &&
                        src[3] == 'e' && src[4] == 'c' && src[5] == 't' && src[6] == ' ') {
                        for (size_t i = 7; i < n; ++i) push_rx_char(src[i]);
                    } else if (n >= 5 && src[0] == 'r' && src[1] == 'a' && src[2] == 'w' &&
                               src[3] == 'o' && src[4] == 'n') {
                        raw_mode = true;
                        reply_status = static_cast<uint32_t>(n);
                    } else if (n >= 6 && src[0] == 'r' && src[1] == 'a' && src[2] == 'w' &&
                               src[3] == 'o' && src[4] == 'f' && src[5] == 'f') {
                        raw_mode = false;
                        reply_status = static_cast<uint32_t>(n);
                    } else if (n >= 5 && src[0] == 'c' && src[1] == 't' && src[2] == 'r' &&
                               src[3] == 'l' && src[4] == 'c') {
                        send_sigint();
                    } else if (n > 3 && src[0] == 'f' && src[1] == 'g' && src[2] == ' ') {
                        uint32_t pid = 0;
                        for (size_t i = 3; i < n && src[i] >= '0' && src[i] <= '9'; ++i) {
                            pid = pid * 10u + static_cast<uint32_t>(src[i] - '0');
                        }
                        fg_pid = pid;
                    } else if (n > 5 && src[0] == 'b' && src[1] == 'a' && src[2] == 'u' &&
                               src[3] == 'd' && src[4] == ' ') {
                        uint32_t b = 0;
                        for (size_t i = 5; i < n && src[i] >= '0' && src[i] <= '9'; ++i) {
                            b = b * 10u + static_cast<uint32_t>(src[i] - '0');
                        }
                        if (b >= 300u && b <= 115200u) {
                            baud_rate = b;
                            hw_configure_uart(dev, baud_rate);
                        }
                    } else if (n >= 5 && src[0] == 'c' && src[1] == 'o' && src[2] == 'm' &&
                               src[3] == ' ' && src[4] >= '1' && src[4] <= '4') {
                        static constexpr uint16_t kComPorts[4] = {0x3F8u, 0x2F8u, 0x3E8u, 0x2E8u};
                        static constexpr uint32_t kComIrqs[4]  = {4u, 3u, 4u, 3u};
                        const uint32_t cidx = static_cast<uint32_t>(src[4] - '1');
                        if (dev.kind == abi::kConsoleCom1Io) {
                            dev.io_port = kComPorts[cidx];
                            dev.irq = kComIrqs[cidx];
                            hw_configure_uart(dev, baud_rate);
                        }
                    }
                } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && msg.shm_id != 0) {
                    char* base = client_page;
                    if (base) {
                        char st[64];
                        size_t pos = 0;
                        pos = usr::append_str(st, pos, raw_mode ? "mode=raw fg=" : "mode=cooked fg=");
                        pos = usr::append_uint(st, pos, fg_pid);
                        pos = usr::append_str(st, pos, " baud=");
                        pos = usr::append_uint(st, pos, baud_rate);
                        const size_t n = pos < msg.len ? pos : msg.len;
                        for (size_t i = 0; i < n; ++i) base[msg.shm_offset + i] = st[i];
                        if (n < msg.len) base[msg.shm_offset + n] = '\0';
                        reply_status = static_cast<uint32_t>(n);
                    }
                }
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                                   0, 0, reply_status, 103));
                continue;
            }
            (void)ep;
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                drain_uart_rx();
                if (msg.file_offset == 1 && irq_ok == 0) {
                    // Blocking interactive read: sleep on UART RX hardware IRQ until a full line arrives.
                    while (!rx_has_line()) {
                        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqWait, dev.irq, 0, 0, 0, 108));
                        drain_uart_rx();
                        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, dev.irq, 0, 0, 0, 109));
                    }
                }
                size_t got = 0;
                if (msg.shm_id != 0 && rx_has_line()) {
                    char* base = client_page;
                    if (base) {
                        while (got < msg.len && rx_head != rx_tail) {
                            const char c = rx_ring[rx_head % kRxCap];
                            ++rx_head;
                            base[msg.shm_offset + got] = c;
                            ++got;
                            if (c == '\n') break;
                        }
                        if (got < msg.len) {
                            base[msg.shm_offset + got] = '\0';
                        }
                    }
                } else if (msg.shm_id != 0) {
                    char* base = client_page;
                    if (base && msg.len > 0) base[msg.shm_offset] = '\0';
                }
                reply_status = static_cast<uint32_t>(got);
            } else {
                if (msg.shm_id != 0) {
                    const char* base = client_page;
                    if (base) {
                        hw_write(dev, base + msg.shm_offset, msg.len);
                        reply_status = msg.len;
                    } else {
                        reply_status = abi::kErrInval;
                    }
                } else {
                    hw_write(dev, msg.data, msg.len);
                    reply_status = msg.len;
                }
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                               0, 0, reply_status, 104));
        }
    }
}
