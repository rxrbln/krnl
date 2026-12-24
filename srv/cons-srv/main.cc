// Console multiplexer server (/dev/cons) bridging serial, HID, and fbterm
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/input.h"
#include "common/ready_files.h"
#include "abi/tty.h"
#include "abi/utf8.h"
#include "common/memops.h"
#include "common/ring_client.h"
#include "common/open_files.h"
#include "common/terminal_input.h"
#include "usr/usr.h"
#include "hw/uart16550.h"
#include "../../gpu/core/mem.h"
#include "../../gpu/core/vec.h"

namespace {

constexpr char kCtrlD = 0x04;

// Growable byte FIFO bounded by a per-direction limit; large storage is released once drained.
class ByteQueue {
public:
    explicit ByteQueue(uint32_t limit) : limit_(limit) {}
    ~ByteQueue() { usr::free(buf_); }
    ByteQueue(const ByteQueue&) = delete;
    ByteQueue& operator=(const ByteQueue&) = delete;

    uint32_t size() const { return len_; }
    bool empty() const { return len_ == 0; }
    bool full() const { return len_ >= limit_; }
    uint32_t available() const { return limit_ - len_; }
    char at(uint32_t i) const { return buf_[(head_ + i) & (cap_ - 1u)]; }
    char back() const { return at(len_ - 1u); }

    size_t push(const char* s, size_t n) {
        if (n > limit_ - len_) n = limit_ - len_;
        if (n == 0 || !reserve(len_ + static_cast<uint32_t>(n))) return 0;
        for (size_t i = 0; i < n; ++i) buf_[(head_ + len_ + i) & (cap_ - 1u)] = s[i];
        len_ += static_cast<uint32_t>(n);
        return n;
    }
    bool push(char c) { return push(&c, 1) == 1; }
    void pop_back() { if (len_) --len_; }

    size_t pop(char* dst, size_t n) {
        if (n > len_) n = len_;
        for (size_t i = 0; i < n; ++i) dst[i] = at(static_cast<uint32_t>(i));
        head_ = (head_ + static_cast<uint32_t>(n)) & (cap_ ? cap_ - 1u : 0u);
        len_ -= static_cast<uint32_t>(n);
        if (len_ == 0 && cap_ > kKeepBytes) clear();
        return n;
    }
    void clear() {
        usr::free(buf_);
        buf_ = nullptr;
        cap_ = head_ = len_ = 0;
    }

private:
    static constexpr uint32_t kKeepBytes = 4096;

    bool reserve(uint32_t need) {
        if (need <= cap_) return true;
        uint32_t c = cap_ ? cap_ : 256u;
        while (c < need) c *= 2u;
        auto* nb = static_cast<char*>(usr::malloc(c));
        if (!nb) return false;
        for (uint32_t i = 0; i < len_; ++i) nb[i] = at(i);
        usr::free(buf_);
        buf_ = nb;
        cap_ = c;
        head_ = 0;
        return true;
    }

    char* buf_ = nullptr;
    uint32_t cap_ = 0, head_ = 0, len_ = 0, limit_;
};

// Input of a terminal: one line for each read, or in raw mode all bytes as they come.
class LineQueue {
public:
    explicit LineQueue(uint32_t limit) : bytes_(limit) {}

    bool raw() const { return raw_; }
    void set_raw(bool on) {
        raw_ = on;
        ends_.clear();
    }
    bool full() const { return bytes_.full(); }
    bool empty() const { return bytes_.empty() && ends_.empty(); }
    bool ready() const {
        if (raw_) return !bytes_.empty();
        if (bytes_.full() || !ends_.empty()) return true;
        for (uint32_t i = 0; i < bytes_.size(); ++i) if (bytes_.at(i) == '\n') return true;
        return false;
    }
    size_t push(const char* s, size_t n) { return bytes_.push(s, n); }
    bool push(char c) { return bytes_.push(c); }
    void push_key_sequence(const char* s, size_t n) {
        if (raw_ && n <= bytes_.available()) (void)bytes_.push(s, n);
    }
    // Ctrl-D: what was typed of the line can be read. If that is nothing, a read gets end-of-file.
    void end_input() {
        if (ends_.size() < kMostEnds) (void)ends_.push(taken_ + bytes_.size());
    }
    // Removes the last character of the line, with the marks on it. Returns its columns on the screen, -1 if there is none.
    int32_t erase() {
        const uint32_t size = bytes_.size();
        uint32_t line = size;
        while (line > 0 && bytes_.at(line - 1u) != '\n' && (ends_.empty() || ends_.back() != taken_ + line)) --line;
        for (uint32_t at = size; at > line;) {
            char text[utf8::kMostBytes];
            uint32_t n = 0;
            do text[sizeof(text) - ++n] = bytes_.at(--at); while (at > line && n < sizeof(text) && utf8::is_tail(text[sizeof(text) - n]));
            for (uint32_t i = 0; i < n; ++i) bytes_.pop_back();
            const size_t columns = utf8::columns(text + sizeof(text) - n, n);
            if (columns != 0 || at == line) return static_cast<int32_t>(columns);
        }
        return -1;
    }
    // A read of a queue that is ready
    uint32_t take(char* dst, uint32_t len) {
        if (raw_) return pop(dst, len);
        const uint32_t end = ends_.empty() ? bytes_.size() : ends_[0] - taken_;
        uint32_t n = 0;
        while (n < len && n < end && bytes_.at(n) != '\n') ++n;
        const bool line = n < len && n < end;
        n = pop(dst, n + line);
        if (len != 0 && !line && n == end && !ends_.empty()) {
            for (size_t i = 1; i < ends_.size(); ++i) ends_[i - 1u] = ends_[i];
            ends_.pop();
        }
        return n;
    }
    void clear() {
        bytes_.clear();
        ends_.clear();
    }

private:
    static constexpr size_t kMostEnds = 4096;

    uint32_t pop(char* dst, uint32_t n) {
        n = static_cast<uint32_t>(bytes_.pop(dst, n));
        taken_ += n;
        return n;
    }

    ByteQueue bytes_;
    gpu::Vec<uint32_t> ends_; // of the input, as counted by taken_
    uint32_t taken_ = 0;      // bytes read so far, modulo 2^32
    bool raw_ = false;
};

bool hw_getc_nonblock(const abi::ConsoleDevInfo& dev, char* out);

// Direct user-space hardware UART driver (no kernel console syscalls!).
// While the transmitter is busy, received bytes move to rx_stage so the receive FIFO cannot overrun.
void hw_putc_raw(const abi::ConsoleDevInfo& dev, char c, ByteQueue* rx_stage = nullptr) {
    constexpr uint32_t kTxSpinLimit = 100000u;
    auto pull = [&]() {
        char ch = 0;
        if (rx_stage && hw_getc_nonblock(dev, &ch)) (void)rx_stage->push(ch);
    };
    if (dev.kind == abi::kConsole16550Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t lsr = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            lsr = *reinterpret_cast<volatile uint8_t*>(base + hw::kUartLsr);
            if ((lsr & hw::kUartLsrThre) != 0 || lsr == 0xFFu) break;
            pull();
        }
        if (lsr != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base + 0) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsolePl011Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint32_t fr = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            fr = *reinterpret_cast<volatile uint32_t*>(base + 0x18);
            if ((fr & (1u << 5)) == 0 || fr == 0xFFFFFFFFu) break;
            pull();
        }
        if (fr != 0xFFFFFFFFu) *reinterpret_cast<volatile uint32_t*>(base + 0x00) = static_cast<uint32_t>(static_cast<uint8_t>(c));
    } else if (dev.kind == abi::kConsoleEsccMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t rr0 = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            rr0 = *reinterpret_cast<volatile uint8_t*>(base + 0x20);
            if ((rr0 & 0x04u) != 0 || rr0 == 0xFFu) break;
            pull();
        }
        if (rr0 != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base + 0x30) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsoleZ8530Sun4m) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t rr0 = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            rr0 = *reinterpret_cast<volatile uint8_t*>(base + 4);
            if ((rr0 & 0x04u) != 0 || rr0 == 0xFFu) break;
            pull();
        }
        if (rr0 != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base + 6) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsoleZ8530Stride2) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t rr0 = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            rr0 = *reinterpret_cast<volatile uint8_t*>(base + 0);
            if ((rr0 & 0x04u) != 0 || rr0 == 0xFFu) break;
            pull();
        }
        if (rr0 != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base + 2) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsoleZ8530Stride4) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t rr0 = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            rr0 = *reinterpret_cast<volatile uint8_t*>(base + 0);
            if ((rr0 & 0x04u) != 0 || rr0 == 0xFFu) break;
            pull();
        }
        if (rr0 != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base + 4) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsole16550Stride256) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t lsr = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            lsr = *reinterpret_cast<volatile uint8_t*>(base + (hw::kUartLsr << 8));
            if ((lsr & hw::kUartLsrThre) != 0 || lsr == 0xFFu) break;
            pull();
        }
        if (lsr != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base + 0x000) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsole16550Stride8) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint8_t lsr = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            lsr = *reinterpret_cast<volatile uint8_t*>(base + (hw::kUartLsr << 3));
            if ((lsr & hw::kUartLsrThre) != 0 || lsr == 0xFFu) break;
            pull();
        }
        if (lsr != 0xFFu) *reinterpret_cast<volatile uint8_t*>(base) = static_cast<uint8_t>(c);
    } else if (dev.kind == abi::kConsoleDwApbMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint32_t lsr = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            lsr = *reinterpret_cast<volatile uint32_t*>(base + (hw::kUartLsr << 2));
            if ((lsr & hw::kUartLsrThre) != 0 || lsr == 0xFFFFFFFFu) break;
            pull();
        }
        if (lsr != 0xFFFFFFFFu) *reinterpret_cast<volatile uint32_t*>(base + 0x00) = static_cast<uint32_t>(static_cast<uint8_t>(c));
    } else if (dev.kind == abi::kConsoleAppleS5lMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        uint32_t ufstat = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            ufstat = *reinterpret_cast<volatile uint32_t*>(base + 0x18);
            if ((ufstat & (1u << 9)) == 0 || ufstat == 0xFFFFFFFFu) break; // TX FIFO not full
            pull();
        }
        if (ufstat != 0xFFFFFFFFu) *reinterpret_cast<volatile uint32_t*>(base + 0x20) = static_cast<uint32_t>(static_cast<uint8_t>(c));
    }
#if defined(__i386__) || defined(__x86_64__)
    else if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        if (port == 0) return;
        uint8_t lsr = 0;
        for (uint32_t s = 0; s < kTxSpinLimit; ++s) {
            asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(port + hw::kUartLsr)));
            if ((lsr & hw::kUartLsrThre) != 0 || lsr == 0xFFu) break;
            pull();
        }
        if (lsr != 0xFFu) asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(c)), "Nd"(port));
    }
#endif
}

[[maybe_unused]] abi::IoRing* g_cons_ring = nullptr;
[[maybe_unused]] int32_t g_klog_fd = -1;
bool g_com1_absent = false;

void hw_write(const abi::ConsoleDevInfo& dev, const char* s, size_t len, ByteQueue* rx_stage = nullptr) {
    if ((dev.kind == 0 || g_com1_absent) && g_klog_fd >= 0 && g_cons_ring && len > 0) {
        // /dev/klog accepts only a bufferful at a time, even for a single TTY write.
        while (len) {
            const auto sqe = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_klog_fd),
                                           reinterpret_cast<uintptr_t>(s), len, 0, 29);
            const int32_t n = usr::ring_call(*g_cons_ring, sqe);
            if (n <= 0 || static_cast<size_t>(n) > len) break;
            s += n;
            len -= static_cast<size_t>(n);
        }
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') hw_putc_raw(dev, '\r', rx_stage);
        hw_putc_raw(dev, s[i], rx_stage);
    }
}

bool hw_getc_nonblock(const abi::ConsoleDevInfo& dev, char* out) {
    if (dev.kind == abi::kConsole16550Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t lsr = *reinterpret_cast<volatile uint8_t*>(base + hw::kUartLsr);
        if (lsr != 0xFFu && (lsr & hw::kUartLsrDr) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 0));
            return true;
        }
    } else if (dev.kind == abi::kConsolePl011Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint32_t fr = *reinterpret_cast<volatile uint32_t*>(base + 0x18);
        if (fr != 0xFFFFFFFFu && (fr & (1u << 4)) == 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint32_t*>(base + 0x00) & 0xFFu);
            return true;
        }
    } else if (dev.kind == abi::kConsoleEsccMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t rr0 = *reinterpret_cast<volatile uint8_t*>(base + 0x20);
        if (rr0 != 0xFFu && (rr0 & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 0x30));
            return true;
        }
    } else if (dev.kind == abi::kConsoleZ8530Sun4m) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t rr0 = *reinterpret_cast<volatile uint8_t*>(base + 4);
        if (rr0 != 0xFFu && (rr0 & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 6));
            return true;
        }
    } else if (dev.kind == abi::kConsoleZ8530Stride2) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t rr0 = *reinterpret_cast<volatile uint8_t*>(base + 0);
        if (rr0 != 0xFFu && (rr0 & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 2));
            return true;
        }
    } else if (dev.kind == abi::kConsoleZ8530Stride4) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t rr0 = *reinterpret_cast<volatile uint8_t*>(base + 0);
        if (rr0 != 0xFFu && (rr0 & 0x01u) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 4));
            return true;
        }
    } else if (dev.kind == abi::kConsole16550Stride256) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t lsr = *reinterpret_cast<volatile uint8_t*>(base + (hw::kUartLsr << 8));
        if (lsr != 0xFFu && (lsr & hw::kUartLsrDr) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base + 0x000));
            return true;
        }
    } else if (dev.kind == abi::kConsole16550Stride8) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint8_t lsr = *reinterpret_cast<volatile uint8_t*>(base + (hw::kUartLsr << 3));
        if (lsr != 0xFFu && (lsr & hw::kUartLsrDr) != 0) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint8_t*>(base));
            return true;
        }
    } else if (dev.kind == abi::kConsoleDwApbMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint32_t lsr = *reinterpret_cast<volatile uint32_t*>(base + (hw::kUartLsr << 2));
        if (lsr != 0xFFFFFFFFu && (lsr & hw::kUartLsrDr) != 0) {
            const uint32_t rbr = *reinterpret_cast<volatile uint32_t*>(base + 0x00);
            *out = static_cast<char>(rbr & 0xFFu);
            return true;
        }
    } else if (dev.kind == abi::kConsoleAppleS5lMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return false;
        const uint32_t utr = *reinterpret_cast<volatile uint32_t*>(base + 0x10);
        const uint32_t ufs = *reinterpret_cast<volatile uint32_t*>(base + 0x18);
        if (utr != 0xFFFFFFFFu && ((utr & 1u) != 0 || (ufs & 0x10Fu) != 0)) {
            *out = static_cast<char>(*reinterpret_cast<volatile uint32_t*>(base + 0x24) & 0xFFu);
            *reinterpret_cast<volatile uint32_t*>(base + 0x10) = (1u << 4) | (1u << 9); // ack RX / RX timeout
            return true;
        }
    }
#if defined(__i386__) || defined(__x86_64__)
    else if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        if (port == 0) return false;
        uint8_t lsr = 0;
        asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(port + hw::kUartLsr)));
        if (lsr != 0xFFu && (lsr & hw::kUartLsrDr) != 0) {
            uint8_t ch = 0;
            asm volatile("inb %1, %0" : "=a"(ch) : "Nd"(port));
            *out = static_cast<char>(ch);
            return true;
        }
    }
#endif
    return false;
}

// False for an I/O port without a UART, as on machines without a serial port.
bool hw_present(const abi::ConsoleDevInfo& dev) {
#if defined(__i386__) || defined(__x86_64__)
    if (dev.kind == abi::kConsoleCom1Io) {
        uint8_t lsr = 0xFFu;
        if (dev.io_port) asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(dev.io_port + hw::kUartLsr)));
        return lsr != 0xFFu;
    }
#endif
    return dev.mmio_va != 0;
}

// FIFO trigger at 8 of 16 bytes leaves 8 byte times (0.7 ms at 115200) to service the IRQ.
void hw_enable_rx_irq(const abi::ConsoleDevInfo& dev) {
    if (dev.kind == abi::kConsole16550Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        *reinterpret_cast<volatile uint8_t*>(base + 2) = 0x81u; // FCR: FIFO on, trigger 8
        *reinterpret_cast<volatile uint8_t*>(base + 1) = 0x01u; // IER: ERBFI
    } else if (dev.kind == abi::kConsolePl011Mmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        *reinterpret_cast<volatile uint32_t*>(base + 0x38) = (1u << 4); // IMSC: RXIM
    } else if (dev.kind == abi::kConsole16550Stride8) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        *reinterpret_cast<volatile uint8_t*>(base + (hw::kUartIer << 3)) = hw::kUartIerRx; // a 16450 has no FIFO
    } else if (dev.kind == abi::kConsoleDwApbMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        *reinterpret_cast<volatile uint32_t*>(base + 0x08) = 0x81u; // FCR: FIFO on, trigger 8
        *reinterpret_cast<volatile uint32_t*>(base + 0x04) = 0x01u; // IER: ERBFI
    } else if (dev.kind == abi::kConsoleAppleS5lMmio) {
        const auto base = static_cast<uintptr_t>(dev.mmio_va);
        if (base == 0) return;
        const uint32_t ucon = *reinterpret_cast<volatile uint32_t*>(base + 0x04);
        *reinterpret_cast<volatile uint32_t*>(base + 0x04) = ucon | (1u << 9) | (1u << 12) | (1u << 13);
        *reinterpret_cast<volatile uint32_t*>(base + 0x10) = (1u << 4) | (1u << 9);
    }
#if defined(__i386__) || defined(__x86_64__)
    else if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(hw::kUartFcrEnable | hw::kUartFcrTrigger8)), "Nd"(static_cast<uint16_t>(port + hw::kUartFcr)));
        asm volatile("outb %0, %1" : : "a"(hw::kUartIerRx), "Nd"(static_cast<uint16_t>(port + hw::kUartIer)));
    }
#endif
}

void hw_configure_uart(const abi::ConsoleDevInfo& dev, uint32_t baud,
                       uint8_t data_bits = 8, uint8_t stop_bits = 1, char parity = 'n',
                       bool dtr = true, bool rts = true) {
    if (baud == 0) baud = hw::kUartBaseBaud;
    uint32_t div = hw::kUartBaseBaud / baud;
    if (div == 0) div = 1;
    if (div > 65535u) div = 65535u;
    uint8_t lcr = static_cast<uint8_t>((data_bits >= 5 && data_bits <= 8) ? (data_bits - 5u) : 3u);
    if (stop_bits == 2u) lcr |= hw::kUartLcrStop2;
    if (parity == 'o' || parity == 'O') lcr |= hw::kUartLcrParity;
    else if (parity == 'e' || parity == 'E') lcr |= hw::kUartLcrParity | hw::kUartLcrEven;
    const uint8_t mcr = static_cast<uint8_t>(hw::kUartMcrOut2 | (dtr ? hw::kUartMcrDtr : 0u) | (rts ? hw::kUartMcrRts : 0u));
#if defined(__i386__) || defined(__x86_64__)
    if (dev.kind == abi::kConsoleCom1Io) {
        const uint16_t port = static_cast<uint16_t>(dev.io_port);
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x00)), "Nd"(static_cast<uint16_t>(port + hw::kUartIer)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(hw::kUartLcrDlab | lcr)), "Nd"(static_cast<uint16_t>(port + hw::kUartLcr)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(div & 0xFFu)), "Nd"(static_cast<uint16_t>(port + hw::kUartDll)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>((div >> 8) & 0xFFu)), "Nd"(static_cast<uint16_t>(port + hw::kUartDlm)));
        asm volatile("outb %0, %1" : : "a"(lcr), "Nd"(static_cast<uint16_t>(port + hw::kUartLcr)));
        asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(hw::kUartFcrEnable | hw::kUartFcrClearRx | hw::kUartFcrClearTx | hw::kUartFcrTrigger8)), "Nd"(static_cast<uint16_t>(port + hw::kUartFcr)));
        asm volatile("outb %0, %1" : : "a"(mcr), "Nd"(static_cast<uint16_t>(port + hw::kUartMcr)));
        asm volatile("outb %0, %1" : : "a"(hw::kUartIerRx), "Nd"(static_cast<uint16_t>(port + hw::kUartIer)));
    }
#else
    (void)dev;
    (void)div;
    (void)lcr;
    (void)mcr;
#endif
}

bool hw_probe_com_io(uint16_t port) {
#if defined(__i386__) || defined(__x86_64__)
    uint8_t lsr = 0;
    asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(port + hw::kUartLsr)));
    if (lsr == 0xFFu) return false;
    uint8_t saved = 0, r1 = 0, r2 = 0;
    asm volatile("inb %1, %0" : "=a"(saved) : "Nd"(static_cast<uint16_t>(port + hw::kUartScr)));
    asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0x5Au)), "Nd"(static_cast<uint16_t>(port + hw::kUartScr)));
    asm volatile("inb %1, %0" : "=a"(r1) : "Nd"(static_cast<uint16_t>(port + hw::kUartScr)));
    asm volatile("outb %0, %1" : : "a"(static_cast<uint8_t>(0xA5u)), "Nd"(static_cast<uint16_t>(port + hw::kUartScr)));
    asm volatile("inb %1, %0" : "=a"(r2) : "Nd"(static_cast<uint16_t>(port + hw::kUartScr)));
    asm volatile("outb %0, %1" : : "a"(saved), "Nd"(static_cast<uint16_t>(port + hw::kUartScr)));
    return (r1 == 0x5Au && r2 == 0xA5u);
#else
    (void)port;
    return false;
#endif
}

// Interactive reads waiting for input, answered in order.
class ParkedReads {
public:
    bool empty() const { return reads_.empty(); }
    bool add(const abi::IpcMsg& m) { return reads_.push({m.req_id, m.shm_id, m.shm_offset, m.len}); }

    // Runs between requests only: it maps the client's page in place of the last one. take(dst, len) returns the
    // status. A client that ended while it waited takes no input.
    template <typename Take> void answer_first(abi::IoRing& ring, Take take) {
        const Read r = reads_[0];
        for (size_t i = 1; i < reads_.size(); ++i) reads_[i - 1] = reads_[i];
        reads_.pop();
        char* page = usr::map_client_shm(ring, r.shm_id, r.shm_offset, r.len);
        abi::Sqe reply = usr::make_sqe(abi::OpCode::kIpcReply, r.req_id, 0, 0, 0, 116);
        reply.aux[0] = abi::kReplyQuery;
        if (usr::ring_call(ring, reply) != 1) return;
        reply.aux[0] = 0;
        reply.op_flags = static_cast<uint32_t>(page ? take(page + r.shm_offset, r.len) : static_cast<int32_t>(abi::kErrInval));
        usr::ring_call(ring, reply);
    }

private:
    struct Read {
        uint32_t req_id, shm_id, shm_offset, len;
    };
    gpu::Vec<Read> reads_;
};

struct Terminal {
    abi::TtyWindow window{24, 80, 0, 0};
    bool echo = false;
    bool echo_raw = false; // Legacy rawon leaves echo to the shell.
    bool signals = true;
    bool min_byte = true;

    bool echoes(const LineQueue& input) const { return echo && (!input.raw() || echo_raw); }
};

int32_t tty_control(Terminal& tty, LineQueue& input, const abi::IpcMsg& msg, char* page,
                    bool& resized, uint32_t& fg_pid) {
    if (msg.file_offset == static_cast<uint32_t>(abi::TtyControl::kSetForeground)) {
        __builtin_memcpy(&fg_pid, msg.data, sizeof(fg_pid));
        return abi::kErrOk;
    }
    if (!page) return abi::kErrInval;
    char* payload = page + msg.shm_offset;
    switch (static_cast<abi::TtyControl>(msg.file_offset)) {
        case abi::TtyControl::kGetAttributes: {
            abi::TtyAttributes attrs{0u, tty.min_byte ? 1u : 0u};
            if (!input.raw()) attrs.local_flags |= abi::kTtyCanonical;
            if (tty.echoes(input)) attrs.local_flags |= abi::kTtyEcho;
            if (tty.signals) attrs.local_flags |= abi::kTtySignals;
            usr::memops::copy_up(payload, &attrs, sizeof(attrs));
            return abi::kErrOk;
        }
        case abi::TtyControl::kSetAttributes:
        case abi::TtyControl::kSetAttributesFlush: {
            abi::TtyAttributes attrs{};
            usr::memops::copy_up(&attrs, payload, sizeof(attrs));
            if (attrs.min_bytes > 1 || attrs.local_flags & ~(abi::kTtyCanonical | abi::kTtyEcho | abi::kTtySignals))
                return abi::kErrInval;
            if (msg.file_offset == static_cast<uint32_t>(abi::TtyControl::kSetAttributesFlush)) input.clear();
            const bool raw = !(attrs.local_flags & abi::kTtyCanonical);
            if (input.raw() != raw) input.set_raw(raw);
            tty.echo = (attrs.local_flags & abi::kTtyEcho) != 0;
            tty.echo_raw = true;
            tty.signals = (attrs.local_flags & abi::kTtySignals) != 0;
            tty.min_byte = attrs.min_bytes != 0;
            return abi::kErrOk;
        }
        case abi::TtyControl::kGetWindow:
            usr::memops::copy_up(payload, &tty.window, sizeof(tty.window));
            return abi::kErrOk;
        case abi::TtyControl::kSetWindow: {
            abi::TtyWindow window{};
            usr::memops::copy_up(&window, payload, sizeof(window));
            resized = window.rows != tty.window.rows || window.cols != tty.window.cols ||
                      window.xpixel != tty.window.xpixel || window.ypixel != tty.window.ypixel;
            tty.window = window;
            return abi::kErrOk;
        }
        default:
            return abi::kErrNotTty;
    }
}

// Pseudo-terminals at /dev/pts/N/{master,slave,ctl}; "ptmx" allocates one and returns its ctl. Fids above kDirFid
// are open directories.
class PtyTable {
public:
    void init(abi::IoRing& ring) {
        ring_ = &ring;
        for (uint32_t i = 0; i < kReserved; ++i) (void)add(true);
    }

    // The events of an open file that are true now
    uint32_t events(uint32_t fid) const {
        const uint32_t idx = (fid - 1u) / 3u, role = (fid - 1u) % 3u;
        if (fid == 0 || idx >= ptys_.size() || !ptys_[idx]->used) return abi::kPollHup;
        const Pty& p = *ptys_[idx];
        if (role == kCtl) return abi::kPollIn | abi::kPollOut;
        if (p.hup) return abi::kPollHup | (role == kSlave || !p.s2m.empty() ? uint32_t{abi::kPollIn} : 0u);
        const bool in = role == kMaster ? !p.s2m.empty() : p.m2s.ready();
        const bool out = role == kMaster ? !p.m2s.full() : !p.s2m.full();
        return (in ? uint32_t{abi::kPollIn} : 0u) | (out ? uint32_t{abi::kPollOut} : 0u);
    }

    // Answers the request, and before it the parked reads that it gave input. report() tells what is ready then.
    template <typename Report> void serve(const abi::IpcMsg& msg, char* client_page, Report report) {
        bool parked = false;
        uint32_t resize_pid = 0;
        const uint32_t status = handle(msg, client_page, parked, resize_pid), idx = (msg.fid - 1u) / 3u;
        if (msg.fid != 0 && idx < ptys_.size()) {
            Pty& p = *ptys_[idx];
            while (!p.readers.empty() && p.readable())
                p.readers.answer_first(*ring_, [&](char* dst, uint32_t len) {
                    const int32_t n = read_to(p, kSlave, dst, len);
                    report();
                    return n;
                });
        }
        report();
        if (!parked) {
            auto reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, status, 103);
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen) && static_cast<int32_t>(status) > 0 && status <= kDirFid &&
                (status - 1u) % 3u == kSlave) {
                reply.aux[0] = abi::kReplyTerminal;
                reply.aux[1] = ptys_[(status - 1u) / 3u]->generation;
            }
            usr::ring_call(*ring_, reply);
        }
        signal(resize_pid, abi::kSigWinch);
    }

private:
    struct Pty;

    uint32_t handle(const abi::IpcMsg& msg, char* client_page, bool& parked, uint32_t& resize_pid) {
        const uint32_t status = answer(msg, client_page, parked, resize_pid);
        if (!usr::msg_nonblock(msg) || msg.len == 0 || msg.fid > kDirFid) return status;
        const bool nothing = status == 0 && msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && (msg.fid - 1u) % 3u == kMaster;
        return nothing || status == static_cast<uint32_t>(abi::kErrAgain) ? static_cast<uint32_t>(abi::kErrWouldBlock) : status;
    }

    uint32_t answer(const abi::IpcMsg& msg, char* client_page, bool& parked, uint32_t& resize_pid) {
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) return open(msg);
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kStat)) return stat(msg);
        if (msg.fid > kDirFid) return directory(msg, client_page);
        if (msg.fid == 0) return static_cast<uint32_t>(abi::kErrBadFd);
        const uint32_t idx = (msg.fid - 1u) / 3u, role = (msg.fid - 1u) % 3u;
        if (idx >= ptys_.size() || !ptys_[idx]->used) return static_cast<uint32_t>(abi::kErrBadFd);
        Pty& p = *ptys_[idx];
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kIsatty)) {
            return role == kSlave || (role == kMaster && (msg.file_offset & abi::kIsattyPosix)) ? 1u : 0u;
        }
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kTtyControl)) {
            if (role == kCtl) return abi::kErrNotTty;
            if (msg.file_offset == static_cast<uint32_t>(abi::TtyControl::kSetOwner)) {
                if (!client_page || msg.client_uid != 0) return static_cast<uint32_t>(abi::kErrPerm);
                usr::memops::copy_up(&p.uid, client_page + msg.shm_offset, sizeof(p.uid));
                return abi::kErrOk;
            }
            bool resized = false;
            const int32_t status = tty_control(p.tty, p.m2s, msg, client_page, resized, p.fg_pid);
            if (resized) resize_pid = p.fg_pid;
            return status;
        }
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            closed(idx, role);
            return abi::kErrOk;
        }
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const char* src = client_page ? client_page + msg.shm_offset : msg.data;
            size_t n = msg.len;
            if (!client_page && n > sizeof(msg.data)) n = sizeof(msg.data);
            if (role == kCtl) return ctl_write(idx, src, n);
            if (n == 0) return 0;
            if (p.hup) return static_cast<uint32_t>(abi::kErrReset);
            const size_t done = (role == kMaster) ? master_write(p, src, n) : p.s2m.push(src, n);
            return done ? static_cast<uint32_t>(done) : static_cast<uint32_t>(abi::kErrAgain);
        }
        if (msg.op != static_cast<uint32_t>(abi::OpCode::kRead)) return static_cast<uint32_t>(abi::kErrNotImpl);
        if (msg.shm_id == 0 || !client_page) return static_cast<uint32_t>(abi::kErrInval);
        if (role == kSlave && p.m2s.raw() && !p.tty.min_byte && !p.readable()) return 0;
        if (role == kSlave && msg.file_offset == 1 && !usr::msg_nonblock(msg) &&
            (!p.readable() || !p.readers.empty()) && p.readers.add(msg)) {
            parked = true;
            return 0;
        }
        return static_cast<uint32_t>(read_to(p, role, client_page + msg.shm_offset, msg.len, msg.file_offset));
    }

    int32_t read_to(Pty& p, uint32_t role, char* dst, uint32_t len, uint64_t offset = 0) {
        const int32_t got = (role == kMaster) ? master_read(p, dst, len)
                          : (role == kSlave)  ? slave_read(p, dst, len)
                                              : ctl_read(p, dst, len, offset);
        if (got >= 0 && static_cast<uint32_t>(got) < len) dst[got] = '\0';
        return got;
    }

    static constexpr uint32_t kDirFid = 0x40000000u;
    static constexpr uint32_t kReserved = 2; // pts 0 and 1 are fixed for the self-tests
    static constexpr uint32_t kMaster = 0, kSlave = 1, kCtl = 2;
    static constexpr uint32_t kInputLimit = 64u * 1024u, kOutputLimit = 1024u * 1024u;

    static constexpr uint32_t kAll = UINT32_MAX;
    struct OpenDir {
        bool used = false;
        uint32_t idx = kAll;
        uint32_t at = 0; // read up to here
    };
    usr::OpenFiles<OpenDir> dirs_;

    struct Pty {
        LineQueue m2s{kInputLimit};
        ByteQueue s2m{kOutputLimit};
        ParkedReads readers; // of the slave
        uint32_t idx = 0, fg_pid = 0, owner = 0, uid = 0; // uid may open it besides root
        uint32_t opens[3]{};
        uint32_t generation = 1;
        Terminal tty{};
        bool hup = false, used = false, fixed = false;

        void reset() {
            if (++generation == 0) ++generation;
            m2s.clear();
            m2s.set_raw(false);
            s2m.clear();
            fg_pid = 0;
            tty = {};
            hup = false;
        }
        bool readable() const { return hup || m2s.ready(); }
        void echo_str(const char* s) { if (tty.echoes(m2s)) (void)s2m.push(s, usr::cstr_len(s)); }
    };

    static uint32_t fid(uint32_t idx, uint32_t role) { return idx * 3u + role + 1u; }

    Pty* add(bool fixed) {
        Pty* p = gpu::make<Pty>();
        if (!p || !ptys_.push(p)) {
            gpu::destroy(p);
            return nullptr;
        }
        p->used = p->fixed = fixed;
        p->idx = static_cast<uint32_t>(ptys_.size() - 1u);
        return p;
    }

    void signal(uint32_t pid, uint32_t sig) {
        if (pid != 0) usr::ring_call(*ring_, usr::make_sqe(abi::OpCode::kSignal, pid, 0, 0, sig, 111));
    }

    void hangup(Pty& p) {
        if (p.hup) return;
        p.hup = true;
        p.m2s.clear();
        signal(p.fg_pid, abi::kSigHup);
    }

    // Whether a request names /dev/pts (idx is kAll) or the directory of a terminal
    bool find_directory(const abi::IpcMsg& msg, uint32_t& idx) const {
        const char* const path = msg.data;
        size_t len = msg.len < sizeof(msg.data) ? msg.len : sizeof(msg.data), pos = 0;
        while (len > 0 && (path[len - 1] == '/' || path[len - 1] == '\0')) --len;
        idx = kAll;
        if (len == 0 || (len == 1 && path[0] == '.')) return true;
        idx = 0;
        while (pos < len && path[pos] >= '0' && path[pos] <= '9' && idx < 0x1000000u) idx = idx * 10u + static_cast<uint32_t>(path[pos++] - '0');
        return pos == len && idx < ptys_.size() && ptys_[idx]->used;
    }

    // Reads and closes an open directory. As with a terminal, the kernel passes no position.
    uint32_t directory(const abi::IpcMsg& msg, char* client_page) {
        const uint32_t fid = msg.fid - kDirFid;
        if (!dirs_.open(fid)) return static_cast<uint32_t>(abi::kErrBadFd);
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            dirs_.close(fid);
            return abi::kErrOk;
        }
        if (msg.op != static_cast<uint32_t>(abi::OpCode::kRead)) return static_cast<uint32_t>(abi::kErrNotImpl);
        if (!client_page) return static_cast<uint32_t>(abi::kErrInval);
        OpenDir& dir = dirs_[fid - 1u];
        const int32_t n = dirs_.read_dir(fid, dir.at, client_page + msg.shm_offset, msg.len, [&](usr::DirText& out) {
            if (dir.idx != kAll) {
                static constexpr const char* kNames[] = {"master", "slave", "ctl"};
                for (const char* name : kNames) out.add(name, usr::cstr_len(name), false);
                return abi::kErrOk;
            }
            out.add("ptmx", 4, false);
            for (size_t i = 0; i < ptys_.size(); ++i) {
                char name[12];
                if (ptys_[i]->used) out.add(name, usr::fmt_buf(name, "%u", static_cast<unsigned>(i)), true);
            }
            return abi::kErrOk;
        });
        if (n > 0) dir.at += static_cast<uint32_t>(n);
        return static_cast<uint32_t>(n);
    }

    uint32_t stat(const abi::IpcMsg& msg) const {
        uint32_t idx, role;
        if (msg.fid > kDirFid || (msg.fid == 0 && find_directory(msg, idx))) return 2u << 28;
        if (msg.fid) return (msg.fid - 1u) / 3u < ptys_.size() ? 4u << 28 : static_cast<uint32_t>(abi::kErrBadFd);
        return is_name(msg, 0, "ptmx") || find(msg, idx, role) ? 4u << 28 : static_cast<uint32_t>(abi::kErrNoEnt);
    }

    static bool is_name(const abi::IpcMsg& msg, size_t off, const char* w) {
        const size_t len = msg.len < sizeof(msg.data) ? msg.len : sizeof(msg.data);
        size_t i = 0;
        while (w[i] && off + i < len && msg.data[off + i] == w[i]) ++i;
        return !w[i] && off + i == len;
    }

    // The terminal and side that the path N/{master,slave,ctl} names
    bool find(const abi::IpcMsg& msg, uint32_t& idx, uint32_t& role) const {
        const size_t len = msg.len < sizeof(msg.data) ? msg.len : sizeof(msg.data);
        size_t pos = 0;
        idx = 0;
        while (pos < len && msg.data[pos] >= '0' && msg.data[pos] <= '9' && idx < 0x1000000u) idx = idx * 10u + static_cast<uint32_t>(msg.data[pos++] - '0');
        if (pos == 0 || pos >= len || msg.data[pos] != '/' || idx >= ptys_.size() || !ptys_[idx]->used) return false;
        ++pos;
        role = is_name(msg, pos, "master") ? kMaster : is_name(msg, pos, "slave") ? kSlave : kCtl;
        return role != kCtl || is_name(msg, pos, "ctl");
    }

    uint32_t open(const abi::IpcMsg& msg) {
        // A controlling terminal is a weak reference. Validate and acquire
        // the slave in one operation, before its slot can be reused.
        if (msg.fid) {
            const uint32_t idx = (msg.fid - 1u) / 3u;
            if (idx >= ptys_.size() || msg.fid != fid(idx, kSlave)) return abi::kErrNoXio;
            Pty& p = *ptys_[idx];
            if (!p.used || p.hup || p.generation != (msg.file_offset >> 32)) return abi::kErrNoXio;
            ++p.opens[kSlave];
            return msg.fid;
        }
        if (is_name(msg, 0, "ptmx")) {
            uint32_t idx = kReserved;
            while (idx < ptys_.size() && ptys_[idx]->used) ++idx;
            Pty* p = (idx < ptys_.size()) ? ptys_[idx] : add(false);
            if (!p) return static_cast<uint32_t>(abi::kErrNoMem);
            p->reset();
            p->used = true;
            p->owner = msg.client_id;
            p->uid = msg.client_uid;
            p->opens[kCtl] = 1;
            return fid(idx, kCtl);
        }
        uint32_t idx, role;
        if (find_directory(msg, idx)) {
            const int32_t slot = dirs_.free_slot();
            if (slot < 0) return static_cast<uint32_t>(abi::kErrNoMem);
            dirs_[static_cast<size_t>(slot)] = OpenDir{true, idx, 0};
            return kDirFid + 1u + static_cast<uint32_t>(slot);
        }
        if (!find(msg, idx, role)) return static_cast<uint32_t>(abi::kErrNoEnt);
        Pty& p = *ptys_[idx];
        if (msg.client_uid != 0 && msg.client_uid != p.uid) return static_cast<uint32_t>(abi::kErrPerm);
        // Only the allocating task may drive an allocated PTY's master side.
        if (role == kMaster && !p.fixed && p.owner != msg.client_id) return static_cast<uint32_t>(abi::kErrPerm);
        ++p.opens[role];
        return fid(idx, role);
    }

    // Each open gets one close notification, even if its descriptor was duplicated.
    void closed(uint32_t idx, uint32_t role) {
        Pty& p = *ptys_[idx];
        if (p.opens[role] == 0) return;
        --p.opens[role];
        if (p.fixed) return;
        if (role == kMaster && p.opens[kMaster] == 0) hangup(p);
        if (p.opens[kMaster] == 0 && p.opens[kSlave] == 0 && p.opens[kCtl] == 0) {
            while (!p.readers.empty()) p.readers.answer_first(*ring_, [](char*, uint32_t) { return static_cast<int32_t>(abi::kErrReset); });
            p.reset();
            p.used = false;
            p.owner = p.uid = 0;
        }
    }

    size_t master_write(Pty& p, const char* src, size_t n) {
        size_t i = 0;
        for (; i < n; ++i) {
            char c = src[i];
            if (p.tty.signals && c == 0x03) { // Ctrl-C: flush the line and interrupt the foreground task
                p.m2s.clear();
                p.echo_str("^C\r\n");
                signal(p.fg_pid, abi::kSigInt);
                continue;
            }
            if (p.m2s.raw()) {
                if (!p.m2s.push(c)) break;
                if (p.tty.echoes(p.m2s)) (void)p.s2m.push(c);
                continue;
            }
            if (c == kCtrlD) {
                p.m2s.end_input();
                continue;
            }
            if (c == '\b' || c == 0x7F || c == 0x15) { // erase a character or (Ctrl-U) the line
                for (int32_t columns; (columns = p.m2s.erase()) >= 0;) {
                    while (columns-- > 0) p.echo_str("\b \b");
                    if (c != 0x15) break;
                }
                continue;
            }
            if (c == '\r') c = '\n';
            if (!p.m2s.push(c)) break;
            if (!p.tty.echoes(p.m2s)) continue;
            if (c == '\n') {
                p.echo_str("\r\n");
            } else if (static_cast<uint8_t>(c) < 0x20 && c != '\t') {
                const char ctl[3] = {'^', static_cast<char>(c + 0x40), '\0'};
                p.echo_str(ctl);
            } else {
                (void)p.s2m.push(c);
            }
        }
        return i;
    }

    static int32_t master_read(Pty& p, char* dst, uint32_t len) {
        if (p.s2m.empty()) return p.hup ? abi::kErrReset : 0;
        return static_cast<int32_t>(p.s2m.pop(dst, len));
    }

    static int32_t slave_read(Pty& p, char* dst, uint32_t len) {
        if (p.hup) return abi::kErrReset;
        return p.m2s.ready() ? static_cast<int32_t>(p.m2s.take(dst, len)) : abi::kErrAgain;
    }

    static int32_t ctl_read(const Pty& p, char* dst, uint32_t len, uint64_t offset) {
        char st[96];
        size_t n = usr::fmt_buf(st, "pty=%u fg=%u raw=%u echo=%u hup=%u\n",
                                p.idx, p.fg_pid, p.m2s.raw() ? 1u : 0u,
                                p.tty.echo ? 1u : 0u, p.hup ? 1u : 0u);
        const size_t at = offset < n ? static_cast<size_t>(offset) : n;
        n = n - at < len ? n - at : len;
        for (size_t i = 0; i < n; ++i) dst[i] = st[at + i];
        return static_cast<int32_t>(n);
    }

    // Commands: reset, rawon, rawoff, echoon, echooff, fg <pid>, hangup, free, inject <bytes>.
    uint32_t ctl_write(uint32_t idx, const char* src, size_t n) {
        Pty& p = *ptys_[idx];
        static constexpr char kInject[] = "inject ";
        constexpr size_t kInjectLen = sizeof(kInject) - 1;
        size_t m = 0;
        while (m < kInjectLen && m < n && src[m] == kInject[m]) ++m;
        if (m == kInjectLen && n > m) {
            const size_t done = p.m2s.push(src + m, n - m);
            return done ? static_cast<uint32_t>(n) : static_cast<uint32_t>(abi::kErrAgain);
        }
        size_t len = n;
        while (len > 0 && (src[len - 1] == '\n' || src[len - 1] == ' ' || src[len - 1] == '\0')) --len;
        auto is = [&](const char* w) {
            size_t i = 0;
            while (w[i] && i < len && src[i] == w[i]) ++i;
            return !w[i] && i == len;
        };
        if (is("reset")) {
            const abi::TtyWindow window = p.tty.window;
            p.reset();
            p.tty.window = window;
        } else if (is("rawon")) {
            p.m2s.set_raw(true);
            p.tty.echo_raw = false;
            p.tty.signals = false;
            p.tty.min_byte = true;
        } else if (is("rawoff")) {
            p.m2s.set_raw(false);
            p.tty.signals = true;
        } else if (is("echoon")) {
            p.tty.echo = true;
        } else if (is("echooff")) {
            p.tty.echo = false;
        } else if (is("hangup")) {
            hangup(p);
        } else if (is("free")) {
            if (p.fixed) return static_cast<uint32_t>(abi::kErrInval);
            hangup(p);
            p.s2m.clear();
        } else if (usr::starts_with(src, len, "fg ")) {
            uint32_t pid = 0;
            for (size_t i = 3; i < len && src[i] >= '0' && src[i] <= '9'; ++i)
                pid = pid * 10u + static_cast<uint32_t>(src[i] - '0');
            p.fg_pid = pid;
        } else {
            return static_cast<uint32_t>(abi::kErrInval);
        }
        return static_cast<uint32_t>(n);
    }

    abi::IoRing* ring_ = nullptr;
    gpu::Vec<Pty*> ptys_;
};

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

    static constexpr char kCtlPath[]   = "/dev/consctl";
    static constexpr char kPtsPath[]   = "/dev/pts";
    static constexpr char kTtyPath[]   = "/dev/tty";
    static constexpr char kPath[]      = "/dev/cons";
    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kCtlPath),
                                                              sizeof(kCtlPath) - 1, 0, 107));
    const int32_t ep_pts = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kPtsPath),
                                                              sizeof(kPtsPath) - 1,
                                                              abi::kServePrefix | abi::kServeTerminal | abi::kServeStreaming | abi::kServePoll, 108), 0666));
    const int32_t ep_tty = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kTtyPath),
                                                              sizeof(kTtyPath) - 1, abi::kServeTerminal | abi::kServePoll, 114), 0666));

    // Per-port UART driver instances (/dev/ttyS0..3 and /dev/ttyS0ctl..3ctl).
    // uarts[0] is backed by the primary console UART (/dev/cons; the VFS resolves /dev/tty per process).
    constexpr uint32_t kRxLimit = 4096;    // one client SHM page: the longest line a read can return
    constexpr uint32_t kStageLimit = 4096; // received during transmit, before the line discipline ran
    constexpr size_t kMaxUarts = 4;
    struct UartPort {
        Terminal tty{};
        abi::ConsoleDevInfo dev{};
        bool     present = false;
        bool     dtr = true;
        bool     rts = true;
        uint32_t baud = 115200u;
        uint8_t  data_bits = 8u;
        uint8_t  stop_bits = 1u;
        char     parity = 'n';
        uint32_t fg_pid = 0;
        int32_t  ep_data = -1;
        int32_t  ep_ctl = -1;
        LineQueue rx{kRxLimit};
        ByteQueue stage{kStageLimit};
        ParkedReads parked;
        bool     flush_parked = false;   // Ctrl-C: answer parked reads empty
    };
    UartPort uarts[kMaxUarts]{};
    uarts[0].dev = dev;
    uarts[0].present = true;
    uarts[0].tty.echo = true;
    g_cons_ring = &ring;
    if (dev.kind == 0) {
        g_klog_fd = usr::p9_open(ring, "/dev/klog", abi::kOpenWrite);
    }
#if defined(__i386__) || defined(__x86_64__)
    if (dev.kind == abi::kConsoleCom1Io && dev.io_port != 0) {
        uint8_t lsr = 0;
        asm volatile("inb %1, %0" : "=a"(lsr) : "Nd"(static_cast<uint16_t>(dev.io_port + hw::kUartLsr)));
        if (lsr == 0xFFu) {
            g_com1_absent = true;
            g_klog_fd = usr::p9_open(ring, "/dev/klog", abi::kOpenWrite);
        }
    }
#endif

    static constexpr uint16_t kComPorts[kMaxUarts] = {hw::kCom1, hw::kCom2, hw::kCom3, hw::kCom4};
    static constexpr uint32_t kComIrqs[kMaxUarts]  = {4u, 3u, 4u, 3u};
    if (dev.kind == abi::kConsoleCom1Io) {
        for (size_t i = 1; i < kMaxUarts; ++i) {
            if (kComPorts[i] == dev.io_port) continue;
            if (hw_probe_com_io(kComPorts[i])) {
                uarts[i].dev = dev;
                uarts[i].dev.io_port = kComPorts[i];
                uarts[i].dev.irq = kComIrqs[i];
                uarts[i].present = true;
                uarts[i].rx.set_raw(true); // Secondary serial ports default to raw mode
                hw_configure_uart(uarts[i].dev, uarts[i].baud, uarts[i].data_bits,
                                  uarts[i].stop_bits, uarts[i].parity, uarts[i].dtr, uarts[i].rts);
            }
        }
    }

    static constexpr const char* kTtySPaths[kMaxUarts] = {
        "/dev/ttyS0", "/dev/ttyS1", "/dev/ttyS2", "/dev/ttyS3"
    };
    static constexpr const char* kTtySCtlPaths[kMaxUarts] = {
        "/dev/ttyS0ctl", "/dev/ttyS1ctl", "/dev/ttyS2ctl", "/dev/ttyS3ctl"
    };
    for (size_t i = 0; i < kMaxUarts; ++i) {
        if (!uarts[i].present) continue;
        uarts[i].ep_data = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kTtySPaths[i]),
                                                              10, abi::kServeTerminal | abi::kServePoll, static_cast<uint32_t>(120 + i * 2)));
        uarts[i].ep_ctl = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                             reinterpret_cast<uintptr_t>(kTtySCtlPaths[i]),
                                                             13, 0, static_cast<uint32_t>(121 + i * 2)));
    }

    if (irq_ok == 0) {
        hw_enable_rx_irq(uarts[0].dev);
        static constexpr char kReady[] = "[cons-srv] driving UART directly from U-mode (zero-copy SHM + IRQ delegated, /dev/ttyS0..)\n";
        hw_write(uarts[0].dev, kReady, sizeof(kReady) - 1);
    } else {
        static constexpr char kReady[] = "[cons-srv] driving UART directly from U-mode (zero-copy SHM ready, /dev/ttyS0..)\n";
        hw_write(uarts[0].dev, kReady, sizeof(kReady) - 1);
    }

    // init uses /dev/cons as the signal that the UART banner is complete.
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, abi::kServeTerminal | abi::kServePoll, 101));
    usr::init_heap(&ring);
    PtyTable ptys;
    ptys.init(ring);

    // From here the kernel hands its log lines to us instead of writing the UART itself.
    // When output mirrors to /dev/klog (absent COM1 or HAL console), leave /dev/kcons unopened to avoid a loop.
    const bool screen_keyboard = dev.flags & abi::kConsoleScreenKeyboard;
    const int32_t kcons_fd = (g_klog_fd >= 0) ? -1 : usr::p9_open(ring, "/dev/kcons",
        abi::kOpenRead | (screen_keyboard ? abi::kOpenWrite : 0u));
    auto write_screen = [&](const char* text, size_t n) {
        if (!screen_keyboard || kcons_fd < 0) return;
        while (n) {
            const int32_t written = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, kcons_fd,
                reinterpret_cast<uintptr_t>(text), static_cast<uint32_t>(n), 0, 118));
            if (written <= 0) return;
            n -= static_cast<size_t>(written);
            text += written;
        }
    };
    auto drain_klog = [&]() {
        if (kcons_fd < 0) return;
        char kbuf[512];
        for (;;) {
            const int32_t n = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(kcons_fd),
                                                                 reinterpret_cast<uintptr_t>(kbuf), sizeof(kbuf), 0, 117));
            if (n <= 0) break;
            hw_write(uarts[0].dev, kbuf, static_cast<uint32_t>(n), &uarts[0].stage);
            if (static_cast<size_t>(n) < sizeof(kbuf)) break;
        }
    };

    auto send_sigint = [&](UartPort& u) {
        u.rx.clear();
        u.flush_parked = true;
        if (u.fg_pid != 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, u.fg_pid, 0, 0, abi::kSigInt, 110));
        }
    };

    auto push_rx_char = [&](UartPort& u, char c) {
        if (!u.rx.raw()) {
            if (u.tty.signals && c == 0x03) { // Ctrl-C -> SIGINT to foreground task
                send_sigint(u);
                return;
            }
            if (c == '\r') c = '\n';
            if (c == '\b' || c == 0x7F) {
                (void)u.rx.erase();
                return;
            }
            if (c == kCtrlD) {
                u.rx.end_input();
                return;
            }
        }
        (void)u.rx.push(c);
    };

    auto tty_write = [&](UartPort& u, const char* text, size_t n) {
        hw_write(u.dev, text, n, &u.stage);
        if (&u == &uarts[0]) write_screen(text, n);
    };
    auto rx_input = [&](UartPort& u, char ch) {
        const bool echo = u.tty.echoes(u.rx);
        if (u.tty.signals && ch == 0x03 && (!u.rx.raw() || u.fg_pid != 0)) {
            if (echo || u.rx.raw()) tty_write(u, "^C\n", 3);
            send_sigint(u);
        } else if (u.rx.raw()) {
            if (echo) hw_putc_raw(u.dev, ch, &u.stage);
            push_rx_char(u, ch);
        } else if (ch == kCtrlD) {
            push_rx_char(u, ch);
        } else if (ch == '\r' || ch == '\n') {
            if (echo) tty_write(u, "\n", 1);
            push_rx_char(u, '\n');
        } else if (ch == '\b' || ch == 0x7F) {
            for (int32_t columns = u.rx.erase(); echo && columns > 0; --columns) tty_write(u, "\b \b", 3);
        } else if (ch == 0x03 || static_cast<uint8_t>(ch) >= 0x20) {
            if (echo && ch != 0x03) tty_write(u, &ch, 1);
            push_rx_char(u, ch);
        }
    };

    constexpr size_t kKeyBytes = 16u * sizeof(abi::InputEvent);
    const int32_t key_shm = screen_keyboard ? usr::ring_call(ring,
        usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kKeyBytes, 0, 130)) : -1;
    const auto* keys = key_shm > 0
        ? reinterpret_cast<const abi::InputEvent*>(usr::shm_map(ring, static_cast<uint32_t>(key_shm))) : nullptr;
    int32_t kbd_fd = -1;
    auto drain_keyboard = [&]() {
        if (!keys) return;
        if (kbd_fd < 0) kbd_fd = usr::p9_open(ring, "/dev/kbd", abi::kOpenRead);
        if (kbd_fd < 0) return;
        abi::Sqe read = usr::make_sqe(abi::OpCode::kRead, kbd_fd, 0, kKeyBytes, 0, 131);
        read.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        read.aux[0] = static_cast<uint32_t>(key_shm);
        const int32_t n = usr::ring_call(ring, read);
        if (n < 0 && n != abi::kErrAgain) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, kbd_fd, 0, 0, 0, 132));
            kbd_fd = -1;
        }
        for (int32_t i = 0; n > 0 && i < n / static_cast<int32_t>(sizeof(*keys)); ++i) {
            const auto& key = keys[i];
            if (key.type != static_cast<uint16_t>(abi::InputEvType::kKey) || key.value != 1) continue;
            if (!key.ascii) {
                const char* sequence = usr::terminal_key_sequence(key.code);
                if (sequence) uarts[0].rx.push_key_sequence(sequence, usr::cstr_len(sequence));
                continue;
            }
            rx_input(uarts[0], usr::terminal_ascii(key));
        }
    };

    // Bytes staged during transmit were received before those still in the FIFO.
    auto drain_uart_rx = [&](UartPort& u) {
        uint32_t n = 0;
        if (!u.present) return n;
        char ch = 0;
        for (; n < kRxLimit; ++n) {
            if (!u.stage.empty()) (void)u.stage.pop(&ch, 1);
            else if (!hw_getc_nonblock(u.dev, &ch)) break;
            rx_input(u, ch);
        }
        return n;
    };

    // NUL-terminated when it fits.
    auto rx_take = [&](UartPort& u, char* dst, uint32_t len) -> uint32_t {
        const uint32_t got = u.rx.ready() ? u.rx.take(dst, len) : 0;
        if (got < len) dst[got] = '\0';
        return got;
    };

    auto reply_parked = [&](UartPort& u) {
        const bool flush = u.flush_parked;
        u.flush_parked = false;
        while (!u.parked.empty() && (flush || u.rx.ready()))
            u.parked.answer_first(ring, [&](char* dst, uint32_t len) {
                if (flush && len) dst[0] = '\0';
                return flush ? 0 : static_cast<int32_t>(rx_take(u, dst, len));
            });
    };

    // How long a parked read waits before the UART is looked at without an interrupt. Input found that way shows that
    // there is none, input beside a few interrupts that there is.
    constexpr uint32_t kRxPollMs = 10, kRxCheckMs = 1000, kRxProof = 3;
    uint32_t rx_irqs = 0;
    uint32_t rx_wait_ms = !hw_present(uarts[0].dev) ? 0 : irq_ok == 0 ? kRxCheckMs : kRxPollMs;

    auto uart_of = [&](uint32_t endpoint) -> UartPort& {
        for (size_t i = 1; i < kMaxUarts; ++i)
            if (uarts[i].present && static_cast<int32_t>(endpoint) == uarts[i].ep_data) return uarts[i];
        return uarts[0];
    };
    usr::ReadyFiles polled;
    auto events_of = [&](uint32_t endpoint, uint32_t fid) -> uint32_t {
        if (static_cast<int32_t>(endpoint) == ep_pts) return ptys.events(fid);
        return abi::kPollOut | (uart_of(endpoint).rx.ready() ? uint32_t{abi::kPollIn} : 0u);
    };
    auto input_polled = [&](const UartPort& u) {
        return (u.ep_data >= 0 && polled.waiting_for(static_cast<uint32_t>(u.ep_data), abi::kPollIn)) ||
               (&u == &uarts[0] && (polled.waiting_for(static_cast<uint32_t>(ep), abi::kPollIn) ||
                                    polled.waiting_for(static_cast<uint32_t>(ep_tty), abi::kPollIn)));
    };

    abi::IpcMsg msg;
    int32_t r = 1;
    for (;;) {
        drain_klog();
        // Leave HID events for the graphical terminal when nobody is reading the console.
        if (!uarts[0].parked.empty() || input_polled(uarts[0]) || uarts[0].fg_pid != 0) drain_keyboard();
        // Poll UART RX on all present ports even while no task is reading so Ctrl-C
        // terminates the running foreground process immediately and secondary ports don't overrun.
        bool parked = false;
        for (size_t i = 0; i < kMaxUarts; ++i) {
            if (!uarts[i].present) continue;
            if (drain_uart_rx(uarts[i]) && i == 0 && rx_wait_ms == kRxCheckMs && r <= 0) {
                if (r != 0) rx_wait_ms = kRxPollMs;
                else if (++rx_irqs == kRxProof) rx_wait_ms = 0;
            }
            reply_parked(uarts[i]);
            parked = parked || !uarts[i].parked.empty() || input_polled(uarts[i]);
        }
        polled.update(ring, events_of);
        // The console IRQ ends the wait so the 16-byte receive FIFO is drained in time.
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                      reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 102);
        if (irq_ok == 0) {
            recv.op_flags = abi::kIpcRecvWakeIrq;
            recv.aux[0] = uarts[0].dev.irq;
        }
        if (kcons_fd >= 0) recv.op_flags |= abi::kIpcRecvWakeKlog;
        if (keys || (parked && rx_wait_ms)) {
            recv.op_flags |= abi::kIpcRecvTimeout;
            recv.aux[1] = keys ? kRxPollMs : rx_wait_ms;
        }
        r = usr::ipc_recv(ring, recv);
        // Kernel lines logged before this request was sent print before its text.
        drain_klog();
        if (r > 0) {
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kPoll)) {
                polled.add(ring, msg, events_of(usr::msg_endpoint(msg), msg.fid));
                continue;
            }
            const bool nonblock = usr::msg_nonblock(msg);
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose) && msg.fid != 0) polled.closed(msg);
            char* client_page = usr::map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
            if (msg.shm_id && !client_page) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, abi::kErrInval, 104));
                continue;
            }
            uint32_t reply_status = abi::kErrOk;
            // Close needs no work here; anything else (e.g. ftruncate) is not supported on a device.
            auto other_op = [](uint32_t op) {
                return op == static_cast<uint32_t>(abi::OpCode::kClose) ? static_cast<uint32_t>(abi::kErrOk)
                                                                         : static_cast<uint32_t>(abi::kErrNotImpl);
            };
            if (static_cast<int32_t>(usr::msg_endpoint(msg)) == ep_pts) {
                ptys.serve(msg, client_page, [&] { polled.update(ring, events_of); });
                continue;
            } else {
                // Match /dev/consctl or /dev/ttyS<0..3>ctl
                int32_t ctl_u = -1;
                if (static_cast<int32_t>(usr::msg_endpoint(msg)) == ep_ctl) ctl_u = 0;
                else {
                    for (size_t i = 0; i < kMaxUarts; ++i) {
                        if (uarts[i].present && static_cast<int32_t>(usr::msg_endpoint(msg)) == uarts[i].ep_ctl) {
                            ctl_u = static_cast<int32_t>(i);
                            break;
                        }
                    }
                }
                if (ctl_u >= 0) {
                    UartPort& u = uarts[ctl_u];
                    if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                        const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                        size_t n = msg.len;
                        if (!client_page && n > sizeof(msg.data)) {
                            n = sizeof(msg.data);
                        }
                        if (usr::starts_with(src, n, "inject ")) {
                            for (size_t i = 7; i < n; ++i) push_rx_char(u, src[i]);
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "rawon")) {
                            u.rx.set_raw(true);
                            u.tty.echo_raw = false;
                            u.tty.signals = true;
                            u.tty.min_byte = true;
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "rawoff")) {
                            u.rx.set_raw(false);
                            u.tty.signals = true;
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "ctrlc")) {
                            send_sigint(u);
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "fg ")) {
                            uint32_t pid = 0;
                            for (size_t i = 3; i < n && src[i] >= '0' && src[i] <= '9'; ++i) {
                                pid = pid * 10u + static_cast<uint32_t>(src[i] - '0');
                            }
                            u.fg_pid = pid;
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "baud ")) {
                            uint32_t b = 0;
                            for (size_t i = 5; i < n && src[i] >= '0' && src[i] <= '9'; ++i) {
                                b = b * 10u + static_cast<uint32_t>(src[i] - '0');
                            }
                            if (b >= 300u && b <= 115200u) {
                                u.baud = b;
                                hw_configure_uart(u.dev, u.baud, u.data_bits, u.stop_bits, u.parity, u.dtr, u.rts);
                            }
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "fmt ") && n >= 7) {
                            // e.g. "fmt 8n1", "fmt 7e1", "fmt 8o2"
                            const char db = src[4], pa = src[5], sb = src[6];
                            if (db >= '5' && db <= '8' &&
                                (pa == 'n' || pa == 'e' || pa == 'o' || pa == 'N' || pa == 'E' || pa == 'O') &&
                                (sb == '1' || sb == '2')) {
                                u.data_bits = static_cast<uint8_t>(db - '0');
                                u.parity = (pa >= 'A' && pa <= 'Z') ? static_cast<char>(pa - 'A' + 'a') : pa;
                                u.stop_bits = static_cast<uint8_t>(sb - '0');
                                hw_configure_uart(u.dev, u.baud, u.data_bits, u.stop_bits, u.parity, u.dtr, u.rts);
                            }
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "dtr ") && n >= 5) {
                            u.dtr = (src[4] != '0');
                            hw_configure_uart(u.dev, u.baud, u.data_bits, u.stop_bits, u.parity, u.dtr, u.rts);
                            reply_status = static_cast<uint32_t>(n);
                        } else if (usr::starts_with(src, n, "rts ") && n >= 5) {
                            u.rts = (src[4] != '0');
                            hw_configure_uart(u.dev, u.baud, u.data_bits, u.stop_bits, u.parity, u.dtr, u.rts);
                            reply_status = static_cast<uint32_t>(n);
                        } else if (ctl_u == 0 && usr::starts_with(src, n, "com ") && n >= 5 &&
                                   src[4] >= '1' && src[4] <= '4') {
                            const uint32_t cidx = static_cast<uint32_t>(src[4] - '1');
                            if (u.dev.kind == abi::kConsoleCom1Io) {
                                u.dev.io_port = kComPorts[cidx];
                                u.dev.irq = kComIrqs[cidx];
                                hw_configure_uart(u.dev, u.baud, u.data_bits, u.stop_bits, u.parity, u.dtr, u.rts);
                            }
                            reply_status = static_cast<uint32_t>(n);
                        }
                    } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                        char* base = client_page;
                        if (msg.shm_id == 0 || !base) {
                            reply_status = static_cast<uint32_t>(abi::kErrInval);
                        } else {
                            char st[96];
                            size_t pos = usr::fmt_buf(st, "mode=%s fg=%u baud=%u fmt=%u%c%u",
                                                      u.rx.raw() ? "raw" : "cooked", u.fg_pid, u.baud,
                                                      static_cast<unsigned>(u.data_bits), u.parity,
                                                      static_cast<unsigned>(u.stop_bits));
                            if (u.dev.kind == abi::kConsoleCom1Io) {
                                pos = usr::fmt_append(st, pos, " port=0x%03x", static_cast<unsigned>(static_cast<uint16_t>(u.dev.io_port)));
                            }
                            const size_t off = msg.file_offset < pos ? static_cast<size_t>(msg.file_offset) : pos;
                            const size_t n = pos - off < msg.len ? pos - off : msg.len;
                            for (size_t i = 0; i < n; ++i) base[msg.shm_offset + i] = st[off + i];
                            if (n < msg.len) base[msg.shm_offset + n] = '\0';
                            reply_status = static_cast<uint32_t>(n);
                        }
                    } else {
                        reply_status = other_op(msg.op);
                    }
                    polled.update(ring, events_of);
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                                       0, 0, reply_status, 103));
                    continue;
                }
            }
            UartPort& u = uart_of(usr::msg_endpoint(msg));
            const bool console = &u == &uarts[0];
            bool resized = false;
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kIsatty)) {
                reply_status = 1u;
            } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kTtyControl)) {
                drain_uart_rx(u);
                reply_status = tty_control(u.tty, u.rx, msg, client_page, resized, u.fg_pid);
                polled.update(ring, events_of);
            } else if (msg.op != static_cast<uint32_t>(abi::OpCode::kRead) &&
                       msg.op != static_cast<uint32_t>(abi::OpCode::kWrite)) {
                reply_status = other_op(msg.op);
            } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                if (msg.shm_id == 0 || !client_page || msg.shm_offset > 4096u || msg.len > 4096u - msg.shm_offset) {
                    reply_status = static_cast<uint32_t>(abi::kErrInval);
                } else {
                    if (&u == &uarts[0]) drain_keyboard();
                    drain_uart_rx(u);
                    // Interactive reads wait for input in order, without holding up other clients.
                    const bool waits = !u.rx.ready() || !u.parked.empty();
                    const bool immediate = u.rx.raw() && !u.tty.min_byte;
                    if (console && msg.file_offset == 1 && waits && !immediate && !nonblock &&
                        u.parked.add(msg)) {
                        continue;
                    }
                    reply_status = waits && nonblock && !immediate ? static_cast<uint32_t>(abi::kErrWouldBlock)
                                                     : rx_take(u, client_page + msg.shm_offset, msg.len);
                    polled.update(ring, events_of);
                }
            } else {
                const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                size_t n = msg.len;
                if (!client_page && n > sizeof(msg.data)) {
                    n = sizeof(msg.data);
                }
                if (u.rx.raw() && !console) {
                    for (size_t i = 0; i < n; ++i) hw_putc_raw(u.dev, src[i], &u.stage);
                } else {
                    tty_write(u, src, n);
                }
                reply_status = static_cast<uint32_t>(n);
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                               0, 0, reply_status, 104));
            if (resized && u.fg_pid != 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, u.fg_pid, 0, 0, abi::kSigWinch, 110));
            }
        } else if (r < 0 && r != abi::kErrAgain) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 115));
        }
    }
}
