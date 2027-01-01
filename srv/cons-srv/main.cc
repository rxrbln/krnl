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
#include "drivers/serial_drv.h"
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
        return bytes_.full() || !ends_.empty() || lines_ != 0;
    }
    size_t push(const char* s, size_t n) {
        n = bytes_.push(s, n);
        lines_ += lines(bytes_.size() - static_cast<uint32_t>(n), bytes_.size());
        return n;
    }
    bool push(char c) { return push(&c, 1) == 1; }
    void push_key_sequence(const char* s, size_t n) {
        if (raw_ && n <= bytes_.available()) (void)push(s, n);
    }
    // Ctrl-D: what was typed of the line can be read. If that is nothing, a read gets end-of-file.
    void end_input() {
        if (ends_.size() < kMostEnds) (void)ends_.push(taken_ + bytes_.size());
    }
    // Removes the last character of the line as people see it. Returns its columns on the screen, -1 if there is none.
    int32_t erase() {
        const uint32_t size = bytes_.size();
        uint32_t line = size;
        while (line > 0 && bytes_.at(line - 1u) != '\n' && (ends_.empty() || ends_.back() != taken_ + line)) --line;
        if (line == size) return -1;
        const size_t from = line + utf8::previous_grapheme(size - line, [&](size_t& at) {
            char text[utf8::kMostBytes];
            const size_t n = at < sizeof(text) ? at : sizeof(text);
            for (size_t i = 0; i < n; ++i) text[i] = bytes_.at(static_cast<uint32_t>(line + at - n + i));
            const size_t start = utf8::last_start(text, n);
            at -= n - start;
            return utf8::sequence(text + start, n - start).c;
        });
        utf8::Decoder decoder;
        utf8::Columns columns;
        uint32_t sum = 0;
        const auto add = [&](uint32_t c) { sum += columns.feed(c); };
        for (size_t at = from; at < size; ++at) decoder.feed(bytes_.at(static_cast<uint32_t>(at)), add);
        decoder.flush(add);
        for (size_t at = from; at < size; ++at) bytes_.pop_back();
        return static_cast<int32_t>(sum);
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
        lines_ = 0;
    }

private:
    static constexpr size_t kMostEnds = 4096;

    // Counted here, not in the page of the client, which can change it
    uint32_t lines(uint32_t at, uint32_t end) const {
        uint32_t n = 0;
        for (; at < end; ++at) n += bytes_.at(at) == '\n';
        return n;
    }
    uint32_t pop(char* dst, uint32_t n) {
        if (n > bytes_.size()) n = bytes_.size();
        lines_ -= lines(0, n);
        (void)bytes_.pop(dst, n);
        taken_ += n;
        return n;
    }

    ByteQueue bytes_;
    gpu::Vec<uint32_t> ends_; // of the input, as counted by taken_
    uint32_t taken_ = 0;      // bytes read so far, modulo 2^32
    uint32_t lines_ = 0;      // whole lines in bytes_
    bool raw_ = false;
};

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

// A serial port with its terminal. The ports come from the drivers in serial/drivers; no hardware is known here.
struct UartPort {
    static constexpr uint32_t kRxLimit = 64u * 1024u; // without flow control: until a busy program reads
    static constexpr uint32_t kRxTurn = 4096;         // at once from one port, then the others
    static constexpr uint32_t kTxLimit = 64u * 1024u; // of short texts that many clients posted
    static constexpr uint32_t kTxTurn = 8192;         // of pages: one, with '\r' before each '\n'
    static constexpr uint32_t kPollMs = 10, kCheckMs = 1000, kProof = 3;
    struct Answer {
        uint32_t req_id, status;
    };

    explicit UartPort(serial::SerialDev* d) : dev(d) {}

    serial::SerialDev* dev;
    serial::LineConfig line{};
    Terminal tty{};
    LineQueue rx{kRxLimit};
    uint32_t dropped = 0;      // received bytes for which rx had no room
    ByteQueue stage{kRxTurn};  // received while the server waited for a transmitter, before the line discipline ran
    ByteQueue tx{kTxLimit};    // waits for the transmit interrupt
    ParkedReads parked;
    gpu::Vec<Answer> writers;  // answered when tx has room
    uint32_t fg_pid = 0, uid = 0; // uid may control it besides root
    int32_t ep_data = -1, ep_ctl = -1;
    bool flush_parked = false; // Ctrl-C: answer parked reads empty
    bool irq = false, queues = false, tx_irq = false;
    uint32_t check_ms = 0;     // how long a read waits before the port is looked at without an interrupt, 0: for ever
    uint32_t rx_irqs = 0, tx_late = 0;
    bool in = false, out = false; // whether bytes came and went in this round

    bool absent() const { return !dev || dev->absent; }

    // Ports may share an interrupt.
    void claim(abi::IoRing& ring) {
        auto line = [&](uint32_t n) {
            return n != 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, n, 0, 0, 0, 106)) == abi::kErrOk;
        };
        irq = dev && line(dev->irq);
        queues = irq && dev->tx_irq && (dev->irq_tx == 0 || line(dev->irq_tx));
        check_ms = absent() ? 0 : irq ? kCheckMs : kPollMs;
        rx_irqs = tx_late = 0;
        if (irq && dev->rx_irq_enable) dev->rx_irq_enable(dev);
    }

    int32_t configure(const serial::LineConfig& next) {
        if (!dev || !dev->configure) return abi::kErrNotImpl;
        flush();
        if (!dev->configure(dev, next)) return abi::kErrInval;
        line = next;
        return abi::kErrOk;
    }

    bool asks() const { return irq && dev->pending && dev->pending(dev); }
    bool sent(char c) { return dev->tx(dev, static_cast<uint8_t>(c)) != serial::Tx::kBusy; }

    // Moves what the transmitter takes; its interrupt stays on for the rest.
    bool pump() {
        bool moved = false;
        for (char c; !tx.empty() && sent(tx.at(0)); moved = true) (void)tx.pop(&c, 1);
        if (dev && dev->tx_irq && tx_irq == tx.empty()) dev->tx_irq(dev, tx_irq = !tx.empty());
        return moved;
    }

    bool receive(char* out) {
        uint8_t c = 0;
        if (!dev || !dev->rx(dev, &c)) return false;
        *out = static_cast<char>(c);
        return true;
    }

    // Waits until done() while all ports go on. A transmitter that stands still ends it.
    template <typename Done> static void wait(Done done);
    void flush() { wait([&] { return tx.empty(); }); }

    // How much of a client's page is taken at once, each byte perhaps with a '\r'
    size_t room() const { return tx.size() < kTxTurn ? (kTxTurn - tx.size()) / 2u : 0; }

    // queue: the byte may wait in tx. Without a transmit interrupt or with tx full the server waits.
    void put(char c, bool queue = true) {
        if (dev) wait([&] { return (tx.empty() && sent(c)) || (queue && queues && tx.push(c)); });
    }
    void write(const char* s, size_t n, bool queue = true) {
        for (size_t i = 0; i < n; ++i) {
            if (s[i] == '\n') put('\r', queue);
            put(s[i], queue);
        }
    }

    // Bytes that a timeout found show that there is no interrupt, received ones beside a few interrupts that there is.
    void timed_out(bool received, bool sent) {
        if (received && check_ms) check_ms = kPollMs;
        if (sent && ++tx_late == kProof) queues = false;
    }
    void interrupted() {
        if (irq && check_ms == kCheckMs && ++rx_irqs == kProof) check_ms = 0;
    }
};

usr::Vec<UartPort*> g_uarts; // [0]: the console, also without a port; an entry may be null

template <typename Done> void UartPort::wait(Done done) {
    constexpr uint32_t kSpinLimit = 100000u;
    for (uint32_t s = 0; !done() && s < kSpinLimit; ++s) {
        for (UartPort* u : g_uarts) {
            if (!u) continue;
            char c = 0;
            if (!u->stage.full() && u->receive(&c)) (void)u->stage.push(c);
            if (u->pump()) s = 0;
        }
    }
}

int32_t g_klog_fd = -1; // for a console without a port

// queue: see UartPort::put(); the kernel's lines do not wait, nothing of them is missing when the machine stops.
void console_write(abi::IoRing& ring, const char* s, size_t len, bool queue = true) {
    if (!g_uarts[0]->absent()) {
        g_uarts[0]->write(s, len, queue);
        return;
    }
    // /dev/klog accepts only a bufferful at a time, even for a single TTY write.
    while (g_klog_fd >= 0 && len) {
        const auto sqe = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_klog_fd),
                                       reinterpret_cast<uintptr_t>(s), len, 0, 29);
        const int32_t n = usr::ring_call(ring, sqe);
        if (n <= 0 || static_cast<size_t>(n) > len) break;
        s += n;
        len -= static_cast<size_t>(n);
    }
}

uint32_t decimal(const char* s, size_t n) {
    uint32_t v = 0;
    for (size_t i = 0; i < n && s[i] >= '0' && s[i] <= '9'; ++i) v = v * 10u + static_cast<uint32_t>(s[i] - '0');
    return v;
}

// The keys' signals go to process `next`, 0: to none. The client may signal both `next` and any live `now` it replaces.
bool may_foreground(abi::IoRing& ring, const abi::IpcMsg& msg, uint32_t next, uint32_t now) {
    if ((next | now) == 0 || abi::client_root(msg)) return true;
    auto check = [&](uint32_t pid) {
        abi::Sqe ask = usr::make_sqe(abi::OpCode::kSignal, pid, 0, 0, 0, 112);
        ask.aux[0] = msg.client_id;
        return usr::ring_call(ring, ask);
    };
    if (next != 0 && check(next) != abi::kErrOk) return false;
    if (now != 0 && now != next) {
        const int32_t r = check(now);
        if (r != abi::kErrOk && r != abi::kErrNoEnt) return false;
    }
    return true;
}

int32_t tty_control(Terminal& tty, LineQueue& input, const abi::IpcMsg& msg, char* page,
                    bool& resized, uint32_t& fg_pid) {
    if (msg.file_offset == static_cast<uint32_t>(abi::TtyControl::kSetForeground)) {
        if (msg.len != 0) return abi::kErrInval;
        uint32_t new_fg = 0;
        __builtin_memcpy(&new_fg, msg.data, sizeof(new_fg));
        // kern/vfs.cc already verifies this fd is the caller's controlling TTY and new_fg is a live direct child.
        fg_pid = new_fg;
        return abi::kErrOk;
    }
    if (!page) return abi::kErrInval;
    char* payload = page + msg.shm_offset;
    switch (static_cast<abi::TtyControl>(msg.file_offset)) {
        case abi::TtyControl::kGetAttributes: {
            if (msg.len < sizeof(abi::TtyAttributes)) return abi::kErrInval;
            abi::TtyAttributes attrs{0u, tty.min_byte ? 1u : 0u};
            if (!input.raw()) attrs.local_flags |= abi::kTtyCanonical;
            if (tty.echoes(input)) attrs.local_flags |= abi::kTtyEcho;
            if (tty.signals) attrs.local_flags |= abi::kTtySignals;
            usr::memops::copy_up(payload, &attrs, sizeof(attrs));
            return abi::kErrOk;
        }
        case abi::TtyControl::kSetAttributes:
        case abi::TtyControl::kSetAttributesFlush: {
            if (msg.len < sizeof(abi::TtyAttributes)) return abi::kErrInval;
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
            if (msg.len < sizeof(abi::TtyWindow)) return abi::kErrInval;
            usr::memops::copy_up(payload, &tty.window, sizeof(tty.window));
            return abi::kErrOk;
        case abi::TtyControl::kSetWindow: {
            if (msg.len < sizeof(abi::TtyWindow)) return abi::kErrInval;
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
        if (p.hup || (role == kSlave && p.detaching)) return abi::kPollHup | (role == kSlave || !p.s2m.empty() ? uint32_t{abi::kPollIn} : 0u);
        const bool in = role == kMaster ? !p.s2m.empty() : p.m2s.ready();
        const bool out = role == kMaster
                             ? (!p.m2s.full() && (!p.name[0] || (p.opens[kSlave] && !p.detaching)))
                             : !p.s2m.full();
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
                (status - 1u) % 3u == kSlave && !ptys_[(status - 1u) / 3u]->name[0]) {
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
            if (p.name[0] && msg.file_offset != static_cast<uint32_t>(abi::TtyControl::kGetWindow) &&
                msg.file_offset != static_cast<uint32_t>(abi::TtyControl::kSetWindow)) return abi::kErrNotTty;
            if (msg.file_offset == static_cast<uint32_t>(abi::TtyControl::kSetOwner)) {
                if (!client_page || msg.len < sizeof(p.uid) || !abi::client_root(msg)) return static_cast<uint32_t>(abi::kErrPerm);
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
            if (role == kCtl) return ctl_write(idx, src, n, msg);
            if (n == 0) return 0;
            if (p.hup || (p.name[0] && (p.detaching || !p.opens[kSlave]))) return static_cast<uint32_t>(abi::kErrReset);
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

    static constexpr uint32_t kAll = UINT32_MAX, kSessions = kAll - 1u;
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
        // A named PTY keeps its master across exclusive, raw slave connections.
        char name[64]{};
        bool detaching = false;
        bool hup = false, used = false, fixed = false;

        void reset() {
            if (++generation == 0) ++generation;
            m2s.clear();
            m2s.set_raw(false);
            s2m.clear();
            name[0] = 0;
            detaching = false;
            fg_pid = 0;
            tty = {};
            hup = false;
        }
        bool readable() const { return hup || detaching || m2s.ready(); }
        void echo_str(const char* s) { if (tty.echoes(m2s)) (void)s2m.push(s, usr::cstr_len(s)); }
    };

    static uint32_t fid(uint32_t idx, uint32_t role) { return idx * 3u + role + 1u; }

    Pty* add(bool fixed) {
        if (!fixed && ptys_.size() >= 256u) return nullptr;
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
        if (is_name(msg, 0, "sessions")) {
            idx = kSessions;
            return true;
        }
        idx = kAll;
        if (len == 0 || (len == 1 && path[0] == '.')) return true;
        idx = 0;
        while (pos < len && path[pos] >= '0' && path[pos] <= '9' && idx < 0x1000000u) idx = idx * 10u + static_cast<uint32_t>(path[pos++] - '0');
        return pos == len && idx < ptys_.size() && ptys_[idx]->used && !ptys_[idx]->name[0];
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
            if (dir.idx == kSessions) {
                for (size_t i = 0; i < ptys_.size(); ++i) {
                    const Pty& p = *ptys_[i];
                    if (p.name[0] && p.uid == msg.client_uid && !p.hup) out.add(p.name, usr::cstr_len(p.name), false);
                }
                return abi::kErrOk;
            }
            if (dir.idx != kAll) {
                static constexpr const char* kNames[] = {"master", "slave", "ctl"};
                for (const char* name : kNames) out.add(name, usr::cstr_len(name), false);
                return abi::kErrOk;
            }
            out.add("ptmx", 4, false);
            out.add("sessions", 8, true);
            for (size_t i = 0; i < ptys_.size(); ++i) {
                char name[12];
                if (ptys_[i]->used && !ptys_[i]->name[0]) out.add(name, usr::fmt_buf(name, "%u", static_cast<unsigned>(i)), true);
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
        if (pos == 0 || pos >= len || msg.data[pos] != '/' || idx >= ptys_.size() || !ptys_[idx]->used || ptys_[idx]->name[0]) return false;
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
            if (!p.used || p.name[0] || p.hup || p.generation != (msg.file_offset >> 32)) return abi::kErrNoXio;
            ++p.opens[kSlave];
            return msg.fid;
        }
        // Resolve names and reserve the endpoint in the same request. Numeric paths
        // never reach a named endpoint, even when a slot is reused.
        const bool host = usr::starts_with(msg.data, msg.len, "host/");
        const bool join = usr::starts_with(msg.data, msg.len, "join/");
        const bool control = usr::starts_with(msg.data, msg.len, "ctrl/");
        constexpr size_t prefix = 5;
        if (host || join || control) {
            if (msg.len <= prefix || msg.len >= prefix + sizeof(Pty::name))
                return abi::kErrInval;
            if (is_name(msg, prefix, ".") || is_name(msg, prefix, "..")) return abi::kErrInval;
            const char* at = msg.data + prefix;
            while (at < msg.data + msg.len) {
                const uint32_t c = utf8::take(at, msg.data + msg.len);
                if (c == utf8::kInvalid || utf8::is_control(c) || c == ' ' || c == '/') return abi::kErrInval;
            }
            for (size_t i = kReserved; i < ptys_.size(); ++i) {
                Pty& p = *ptys_[i];
                if (!p.name[0] || p.uid != msg.client_uid || !is_name(msg, prefix, p.name)) continue;
                if (!p.opens[kMaster]) continue;
                if (host) return abi::kErrExists;
                if (p.hup) return abi::kErrNoEnt;
                if (join) {
                    if (p.opens[kSlave]) return abi::kErrBusy;
                    if (++p.generation < 2) p.generation = 2;
                    ++p.opens[kSlave];
                    return fid(p.idx, kSlave);
                }
                ++p.opens[kCtl];
                return fid(p.idx, kCtl);
            }
            if (!host) return abi::kErrNoEnt;
        }
        if (host || is_name(msg, 0, "ptmx")) {
            uint32_t idx = kReserved;
            while (idx < ptys_.size() && ptys_[idx]->used) ++idx;
            Pty* p = (idx < ptys_.size()) ? ptys_[idx] : add(false);
            if (!p) return static_cast<uint32_t>(abi::kErrNoMem);
            p->reset();
            p->used = true;
            p->owner = msg.client_id;
            p->uid = msg.client_uid;
            if (host) {
                usr::memops::copy_up(p->name, msg.data + prefix, msg.len - prefix);
                p->name[msg.len - prefix] = 0;
                p->m2s.set_raw(true);
                p->tty.signals = false;
                p->tty.min_byte = true;
                p->opens[kMaster] = 1;
                return fid(idx, kMaster);
            }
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
        if (p.name[0] && role == kSlave && !p.opens[kSlave]) {
            p.m2s.clear();
            p.s2m.clear();
            p.detaching = false;
        }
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
        if (p.hup || p.detaching) return abi::kErrReset;
        return p.m2s.ready() ? static_cast<int32_t>(p.m2s.take(dst, len)) : abi::kErrAgain;
    }

    static int32_t ctl_read(const Pty& p, char* dst, uint32_t len, uint64_t offset) {
        char st[96];
        if (p.name[0]) {
            // A control read returns the connection generation, 1 while idle,
            // 0 while stopping, and EOF once the server has released the master.
            if (!p.opens[kMaster]) return 0;
            const uint32_t state = p.hup ? 0u : p.opens[kSlave] && !p.detaching ? p.generation : 1u;
            return static_cast<int32_t>(usr::read_slice(reinterpret_cast<const char*>(&state), sizeof(state), 0, dst, len));
        }
        size_t n = usr::fmt_buf(st, "pty=%u fg=%u raw=%u echo=%u hup=%u\n",
                                p.idx, p.fg_pid, p.m2s.raw() ? 1u : 0u,
                                p.tty.echo ? 1u : 0u, p.hup ? 1u : 0u);
        const size_t at = offset < n ? static_cast<size_t>(offset) : n;
        n = n - at < len ? n - at : len;
        for (size_t i = 0; i < n; ++i) dst[i] = st[at + i];
        return static_cast<int32_t>(n);
    }

    // Commands: reset, rawon, rawoff, echoon, echooff, fg <pid>, hangup, free, inject <bytes>.
    uint32_t ctl_write(uint32_t idx, const char* src, size_t n, const abi::IpcMsg& msg) {
        Pty& p = *ptys_[idx];
        if (!abi::client_root(msg) && p.uid != msg.client_uid) return static_cast<uint32_t>(abi::kErrPerm);
        static constexpr char kInject[] = "inject ";
        constexpr size_t kInjectLen = sizeof(kInject) - 1;
        size_t m = 0;
        while (m < kInjectLen && m < n && src[m] == kInject[m]) ++m;
        if (!p.name[0] && m == kInjectLen && n > m) {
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
        if (p.name[0]) {
            if (is("detach")) p.detaching = p.opens[kSlave] != 0;
            else if (is("hangup")) hangup(p);
            else return static_cast<uint32_t>(abi::kErrInval);
            return static_cast<uint32_t>(n);
        }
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
            if (!may_foreground(*ring_, msg, pid, p.fg_pid)) return static_cast<uint32_t>(abi::kErrPerm);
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
    usr::init_heap(&ring);
    usr::Vec<serial::SerialDev*> ports;
    (void)serial::probe_ports(ring, dev, ports);
    static constexpr char kCtlPath[]   = "/dev/consctl";
    static constexpr char kPtsPath[]   = "/dev/pts";
    static constexpr char kTtyPath[]   = "/dev/tty";
    static constexpr char kPath[]      = "/dev/cons";
    const int32_t ep_ctl = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kCtlPath),
                                                              sizeof(kCtlPath) - 1, 0, 107), 0666));
    const int32_t ep_pts = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kPtsPath),
                                                              sizeof(kPtsPath) - 1,
                                                              abi::kServePrefix | abi::kServeTerminal | abi::kServeStreaming | abi::kServePoll, 108), 0666));
    const int32_t ep_tty = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                              reinterpret_cast<uintptr_t>(kTtyPath),
                                                              sizeof(kTtyPath) - 1, abi::kServeTerminal | abi::kServePoll, 114), 0666));

    // Port n is /dev/ttyS<n> with its control file /dev/ttyS<n>ctl, the first one also /dev/cons.
    // The VFS resolves /dev/tty per process.
    auto serve = [&](const char* suffix, size_t n, uint32_t flags) {
        char path[32];
        const size_t len = usr::fmt_buf(path, "/dev/ttyS%u%s", static_cast<unsigned>(n), suffix);
        const abi::Sqe sqe = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path), len, flags, 120);
        return usr::ring_call(ring, flags ? sqe : usr::with_mode(sqe, 0666));
    };
    for (size_t i = 0; i == 0 || i < ports.size(); ++i) {
        serial::SerialDev* const d = i < ports.size() ? ports[i] : nullptr;
        UartPort* const u = d || i == 0 ? usr::make<UartPort>(d) : nullptr;
        if (!g_uarts.push(u)) usr::exit(ring, 1);
        if (!u) continue;
        u->ep_data = serve("", i, abi::kServeTerminal | abi::kServePoll);
        u->ep_ctl = serve("ctl", i, 0);
        if (i == 0) {
            u->tty.echo = true;
        } else {
            u->rx.set_raw(true); // Secondary serial ports default to raw mode
            (void)u->configure(u->line);
        }
        u->claim(ring);
    }
    if (!g_uarts[0]) usr::exit(ring, 1);
    UartPort& console = *g_uarts[0];
    if (console.absent()) g_klog_fd = usr::p9_open(ring, "/dev/klog", abi::kOpenWrite);
    static constexpr char kReady[] = "[cons-srv] driving UART directly from U-mode (zero-copy SHM + IRQ delegated, /dev/ttyS0..)\n";
    static constexpr char kReadyPolled[] = "[cons-srv] driving UART directly from U-mode (zero-copy SHM ready, /dev/ttyS0..)\n";
    if (console.irq) console_write(ring, kReady, sizeof(kReady) - 1, false);
    else console_write(ring, kReadyPolled, sizeof(kReadyPolled) - 1, false);

    // init uses /dev/cons as the signal that the UART banner is complete.
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, abi::kServeTerminal | abi::kServePoll, 101));
    PtyTable ptys;
    ptys.init(ring);

    // From here the kernel hands its log lines to us instead of writing the UART itself.
    // A screen console can display terminal output without adding it to the log.
    const bool screen_keyboard = dev.flags & abi::kConsoleScreenKeyboard;
    const int32_t kcons_fd = (g_klog_fd >= 0 && !screen_keyboard) ? -1 : usr::p9_open(ring, "/dev/kcons",
        abi::kOpenRead | (screen_keyboard ? abi::kOpenWrite : 0u));
    if (kcons_fd >= 0 && g_klog_fd >= 0) {
        (void)usr::close(ring, g_klog_fd);
        g_klog_fd = -1;
    }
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
    auto drain_klog = [&] { // whether there was something
        bool any = false;
        char kbuf[512];
        while (kcons_fd >= 0) {
            const int32_t n = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(kcons_fd),
                                                                 reinterpret_cast<uintptr_t>(kbuf), sizeof(kbuf), 0, 117));
            if (n <= 0) break;
            any = true;
            console_write(ring, kbuf, static_cast<uint32_t>(n), false);
            if (static_cast<size_t>(n) < sizeof(kbuf)) break;
        }
        return any;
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
        if (!u.rx.push(c)) ++u.dropped;
    };

    auto tty_write = [&](UartPort& u, const char* text, size_t n) {
        if (&u != &console) {
            u.write(text, n);
            return;
        }
        console_write(ring, text, n);
        write_screen(text, n);
    };
    auto rx_input = [&](UartPort& u, char ch) {
        const bool echo = u.tty.echoes(u.rx);
        if (u.tty.signals && ch == 0x03 && (!u.rx.raw() || u.fg_pid != 0)) {
            if (echo || u.rx.raw()) tty_write(u, "^C\n", 3);
            send_sigint(u);
        } else if (u.rx.raw()) {
            if (echo) u.put(ch);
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
            if (const char* sequence = usr::terminal_key_sequence(key))
                console.rx.push_key_sequence(sequence, usr::cstr_len(sequence));
            else if (key.ascii)
                rx_input(console, usr::terminal_ascii(key));
        }
    };

    // Bytes staged during transmit were received before those still in the FIFO.
    auto drain_uart_rx = [&](UartPort& u) {
        uint32_t n = 0;
        char ch = 0;
        for (; n < UartPort::kRxTurn; ++n) {
            if (!u.stage.empty()) (void)u.stage.pop(&ch, 1);
            else if (!u.receive(&ch)) break;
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

    auto uart_of = [&](uint32_t endpoint) -> UartPort& {
        for (UartPort* u : g_uarts)
            if (u && static_cast<int32_t>(endpoint) == u->ep_data) return *u;
        return console;
    };
    usr::ReadyFiles polled;
    auto events_of = [&](uint32_t endpoint, uint32_t fid) -> uint32_t {
        if (static_cast<int32_t>(endpoint) == ep_pts) return ptys.events(fid);
        const UartPort& u = uart_of(endpoint);
        return (u.tx.empty() ? uint32_t{abi::kPollOut} : 0u) | (u.rx.ready() ? uint32_t{abi::kPollIn} : 0u);
    };
    auto input_polled = [&](const UartPort& u) {
        return (u.ep_data >= 0 && polled.waiting_for(static_cast<uint32_t>(u.ep_data), abi::kPollIn)) ||
               (&u == &console && (polled.waiting_for(static_cast<uint32_t>(ep), abi::kPollIn) ||
                                    polled.waiting_for(static_cast<uint32_t>(ep_tty), abi::kPollIn)));
    };

    abi::IpcMsg msg;
    int32_t r = 1;
    constexpr uint32_t kTurns = 4; // then the clients
    bool logged = drain_klog(); // later the wait below reports new lines, too
    for (;;) {
        // Leave HID events for the graphical terminal when nobody is reading the console.
        const bool kbd_wanted = keys && (!console.parked.empty() || input_polled(console) || console.fg_pid != 0);
        if (kbd_wanted) drain_keyboard();
        // All ports, also those no task reads: Ctrl-C ends the running foreground process, and no receive FIFO overruns.
        uint32_t wait_ms = kbd_wanted ? UartPort::kPollMs : 0, moved = 0, irqs = 0;
        // Ports that share a line which reports edges raise it again only after all of them were idle at once: serve them
        // until none asks for an interrupt.
        bool asks = true, again = false;
        for (uint32_t turn = 0; asks && turn < kTurns; ++turn) {
            asks = false;
            for (UartPort* u : g_uarts) {
                if (!u) continue;
                const bool ask = u->asks();
                if (turn != 0 && !ask) continue;
                const bool in = drain_uart_rx(*u) != 0, out = u->pump();
                asks |= ask;
                again |= u->irq && !u->dev->pending && (in || out);
                u->in |= in;
                u->out |= out;
            }
        }
        again |= asks;
        UartPort* received = nullptr;
        for (UartPort* u : g_uarts) {
            if (!u) continue;
            const bool in = u->in, out = u->out;
            u->in = u->out = false;
            moved += in || out;
            irqs += u->irq;
            if (in) received = u;
            if (r < 0) u->timed_out(in, out);
            else if (out) u->tx_late = 0;
            reply_parked(*u);
            for (; u->room() > 0 && !u->writers.empty(); u->writers.pop()) {
                const UartPort::Answer& a = u->writers.back();
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, a.req_id, 0, 0, a.status, 104));
            }
            again |= !u->stage.empty(); // received while another port waited for its transmitter
            uint32_t ms = u->fg_pid != 0 || !u->parked.empty() || input_polled(*u) ? u->check_ms : 0;
            if (!u->tx.empty()) ms = UartPort::kPollMs;
            if (ms && (!wait_ms || ms < wait_ms)) wait_ms = ms;
        }
        if (r == 0 && !logged && moved == 1 && received) received->interrupted();
        polled.update(ring, events_of);
        // An interrupt ends the wait, so that the receive FIFOs are drained in time.
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                      reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 102);
        if (again) recv.op_flags = abi::kIpcRecvNoWait;
        else if (irqs) recv.op_flags = abi::kIpcRecvWakeIrq;
        recv.aux[0] = abi::kIrqAny;
        if (kcons_fd >= 0) recv.op_flags |= abi::kIpcRecvWakeKlog;
        if (wait_ms) {
            recv.op_flags |= abi::kIpcRecvTimeout;
            recv.aux[1] = wait_ms;
        }
        const int32_t got = usr::ipc_recv(ring, recv);
        r = again && got == abi::kErrAgain ? 1 : got; // without a wait there was no timeout
        // Kernel lines logged before this request was sent print before its text. They end a wait, too.
        logged = got != abi::kErrAgain && drain_klog();
        if (got > 0) {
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
                const int32_t to = static_cast<int32_t>(usr::msg_endpoint(msg));
                UartPort* ctl = to == ep_ctl ? &console : nullptr; // /dev/consctl or a /dev/ttyS<n>ctl
                for (UartPort* p : g_uarts)
                    if (p && to == p->ep_ctl) ctl = p;
                if (ctl) {
                    UartPort& u = *ctl;
                    if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                        const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                        size_t n = msg.len;
                        if (!client_page && n > sizeof(msg.data)) {
                            n = sizeof(msg.data);
                        }
                        reply_status = static_cast<uint32_t>(n);
                        serial::LineConfig line = u.line;
                        bool set = false;
                        if (!abi::client_root(msg) && msg.client_uid != u.uid) {
                            reply_status = static_cast<uint32_t>(abi::kErrPerm);
                        } else if (usr::starts_with(src, n, "fg ")) {
                            const uint32_t pid = decimal(src + 3, n - 3);
                            if (may_foreground(ring, msg, pid, u.fg_pid)) u.fg_pid = pid;
                            else reply_status = static_cast<uint32_t>(abi::kErrPerm);
                        } else if (usr::starts_with(src, n, "rawon")) {
                            u.rx.set_raw(true);
                            u.tty.echo_raw = false;
                            u.tty.signals = true;
                            u.tty.min_byte = true;
                        } else if (usr::starts_with(src, n, "rawoff")) {
                            u.rx.set_raw(false);
                            u.tty.signals = true;
                        } else if (!abi::client_root(msg)) {
                            reply_status = static_cast<uint32_t>(abi::kErrPerm);
                        } else if (usr::starts_with(src, n, "inject ")) {
                            for (size_t i = 7; i < n; ++i) push_rx_char(u, src[i]);
                        } else if (usr::starts_with(src, n, "ctrlc")) {
                            send_sigint(u);
                        } else if (usr::starts_with(src, n, "baud ")) {
                            line.baud = decimal(src + 5, n - 5);
                            set = true;
                        } else if (usr::starts_with(src, n, "fmt ") && n >= 7) {
                            // e.g. "fmt 8n1", "fmt 7e1", "fmt 8o2"
                            const char db = src[4], pa = static_cast<char>(src[5] | 0x20), sb = src[6];
                            set = db >= '5' && db <= '8' && (pa == 'n' || pa == 'e' || pa == 'o') && (sb == '1' || sb == '2');
                            if (!set) reply_status = static_cast<uint32_t>(abi::kErrInval);
                            line.data_bits = static_cast<uint8_t>(db - '0');
                            line.parity = pa;
                            line.stop_bits = static_cast<uint8_t>(sb - '0');
                        } else if (usr::starts_with(src, n, "dtr ") && n >= 5) {
                            line.dtr = src[4] != '0';
                            set = true;
                        } else if (usr::starts_with(src, n, "rts ") && n >= 5) {
                            line.rts = src[4] != '0';
                            set = true;
                        } else if (&u == &console && usr::starts_with(src, n, "com ")) {
                            // The console and the terminal that had port <n> change places.
                            const uint32_t port = decimal(src + 4, n - 4) - 1u;
                            UartPort* other = nullptr;
                            for (UartPort* p : g_uarts)
                                if (p && p->dev && port < ports.size() && p->dev == ports[port]) other = p;
                            if (other && other != &u) {
                                UartPort* const both[] = {&u, other};
                                u.flush();
                                other->flush();
                                for (UartPort* p : both) {
                                    if (p->dev && p->dev->tx_irq) p->dev->tx_irq(p->dev, false);
                                    p->tx_irq = false;
                                }
                                if (!u.tx.empty() || !other->tx.empty()) {
                                    for (UartPort* p : both) {
                                        if (!p->tx.empty() && p->dev && p->dev->tx_irq) {
                                            p->tx_irq = true;
                                            p->dev->tx_irq(p->dev, true);
                                        }
                                    }
                                    reply_status = static_cast<uint32_t>(abi::kErrBusy);
                                } else {
                                    serial::SerialDev* const d = u.dev;
                                    u.dev = other->dev;
                                    other->dev = d;
                                    for (UartPort* p : both) {
                                        (void)p->configure(p->line);
                                        p->claim(ring);
                                    }
                                }
                            }
                            if (!other) reply_status = static_cast<uint32_t>(abi::kErrNoEnt);
                        } else {
                            reply_status = static_cast<uint32_t>(abi::kErrInval);
                        }
                        if (const int32_t rc = set ? u.configure(line) : abi::kErrOk; rc != abi::kErrOk)
                            reply_status = static_cast<uint32_t>(rc);
                    } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                        char* base = client_page;
                        if (!abi::client_root(msg) && msg.client_uid != u.uid) {
                            reply_status = static_cast<uint32_t>(abi::kErrPerm);
                        } else if (msg.shm_id == 0 || !base) {
                            reply_status = static_cast<uint32_t>(abi::kErrInval);
                        } else {
                            char st[128];
                            size_t pos = usr::fmt_buf(st, "mode=%s fg=%u baud=%u fmt=%u%c%u",
                                                      u.rx.raw() ? "raw" : "cooked", u.fg_pid, u.line.baud,
                                                      static_cast<unsigned>(u.line.data_bits), u.line.parity,
                                                      static_cast<unsigned>(u.line.stop_bits));
                            if (u.dev && u.dev->io_port) {
                                pos = usr::fmt_append(st, pos, " port=0x%03x", static_cast<unsigned>(static_cast<uint16_t>(u.dev->io_port)));
                            }
                            if (u.dev && u.dev->overruns) pos = usr::fmt_append(st, pos, " overruns=%u", u.dev->overruns);
                            if (u.dropped) pos = usr::fmt_append(st, pos, " dropped=%u", u.dropped);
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
            bool resized = false;
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kIsatty)) {
                reply_status = 1u;
            } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kTtyControl)) {
                drain_uart_rx(u);
                if (msg.file_offset == static_cast<uint32_t>(abi::TtyControl::kSetOwner)) {
                    if (!client_page || msg.len < sizeof(u.uid) || !abi::client_root(msg)) {
                        reply_status = static_cast<uint32_t>(abi::kErrPerm);
                    } else {
                        usr::memops::copy_up(&u.uid, client_page + msg.shm_offset, sizeof(u.uid));
                        reply_status = abi::kErrOk;
                    }
                } else {
                    reply_status = tty_control(u.tty, u.rx, msg, client_page, resized, u.fg_pid);
                }
                polled.update(ring, events_of);
            } else if (msg.op != static_cast<uint32_t>(abi::OpCode::kRead) &&
                       msg.op != static_cast<uint32_t>(abi::OpCode::kWrite)) {
                reply_status = other_op(msg.op);
            } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                if (msg.shm_id == 0 || !client_page || msg.shm_offset > 4096u || msg.len > 4096u - msg.shm_offset) {
                    reply_status = static_cast<uint32_t>(abi::kErrInval);
                } else {
                    if (&u == &console) drain_keyboard();
                    drain_uart_rx(u);
                    // Interactive reads wait for input in order, without holding up other clients.
                    const bool waits = !u.rx.ready() || !u.parked.empty();
                    const bool immediate = u.rx.raw() && !u.tty.min_byte;
                    if (msg.file_offset == 1 && waits && !immediate && !nonblock &&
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
                if (nonblock && !u.tx.empty()) {
                    reply_status = static_cast<uint32_t>(abi::kErrWouldBlock);
                } else {
                    // Who sends a page waits for the answer and sends the rest then. Text in the message may be posted: all of it.
                    if (client_page && n > u.room()) n = u.room();
                    if (u.rx.raw() && &u != &console) {
                        for (size_t i = 0; i < n; ++i) u.put(src[i]);
                    } else {
                        tty_write(u, src, n);
                    }
                    reply_status = static_cast<uint32_t>(n || !msg.len ? static_cast<int32_t>(n) : abi::kErrAgain);
                    if (!nonblock && !u.tx.empty() && u.writers.push({msg.req_id, reply_status})) continue;
                }
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                               0, 0, reply_status, 104));
            if (resized && u.fg_pid != 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, u.fg_pid, 0, 0, abi::kSigWinch, 110));
            }
        } else if (got < 0 && got != abi::kErrAgain) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 115));
        }
    }
}
