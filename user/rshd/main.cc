// Remote login daemon: password-authenticated telnet or raw TCP sessions running sh on dynamic PTYs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/cmdline.h"
#include "../common/ring_client.h"
#include "abi/utf8.h"
#include "crypto/wipe.h"
#include "usr/usr.h"
#include "../../gpu/core/mem.h"
#include "../../gpu/core/vec.h"

namespace {

constexpr uint16_t kDefaultPort = 2323;
constexpr uint64_t kTickMs = 10; // kernel timer runs at 100 Hz
constexpr uint64_t kLoginTimeout = 60000 / kTickMs;
constexpr uint64_t kFailDelay = 2000 / kTickMs;
constexpr uint64_t kHupGrace = 2000 / kTickMs;
constexpr uint64_t kFlushTimeout = 5000 / kTickMs;
constexpr uint32_t kMaxTries = 3;
constexpr uint32_t kChunk = 1024;        // relay read size per call
constexpr size_t kBacklog = 64u * 1024u; // stop reading a source while its sink lags this far behind
constexpr uint32_t kShmRead = 0, kShmWrite = 2048;

constexpr uint8_t kIac = 255, kDont = 254, kDo = 253, kWont = 252, kWill = 251, kSb = 250, kSe = 240;
constexpr uint8_t kIp = 244, kEc = 247, kEl = 248, kAyt = 246;
constexpr uint8_t kOptEcho = 1, kOptSga = 3;

size_t cstr_ncopy(char* dst, size_t cap, const char* src, size_t n) {
    size_t i = 0;
    for (; i + 1 < cap && i < n && src[i]; ++i) dst[i] = src[i];
    dst[i] = '\0';
    return i;
}

bool prefix(const char* s, const char* p) {
    while (*p) if (*s++ != *p++) return false;
    return true;
}

uint32_t parse_u32(const char* s) {
    uint32_t v = 0;
    while (*s >= '0' && *s <= '9') v = v * 10u + static_cast<uint32_t>(*s++ - '0');
    return v;
}

uint16_t parse_port(const char* s, uint16_t fallback) {
    uint32_t v = 0;
    size_t n = 0;
    for (; s[n] >= '0' && s[n] <= '9' && v <= 65535u; ++n) v = v * 10u + static_cast<uint32_t>(s[n] - '0');
    return (n > 0 && v > 0 && v <= 65535u) ? static_cast<uint16_t>(v) : fallback;
}

template <size_t N>
void make_path(char (&out)[N], const char* dir, uint32_t id, const char* leaf) {
    (void)usr::fmt_buf(out, "%s%u/%s", dir, id, leaf);
}

// FIFO byte buffer that grows on demand and compacts its consumed head.
class Bytes {
public:
    size_t size() const { return data_.size() - head_; }
    bool empty() const { return size() == 0; }
    const char* data() const { return data_.data() + head_; }
    bool append(const char* s, size_t n) { return data_.append(s, n); }
    bool append(const char* s) { return append(s, usr::cstr_len(s)); }
    [[gnu::format(printf, 2, 3)]] bool fmt(const char* pattern, ...) {
        va_list ap;
        va_start(ap, pattern);
        abi::vformat([this](const char* s, size_t n) { (void)data_.append(s, n); }, pattern, ap);
        va_end(ap);
        return !data_.failed();
    }
    bool push(char c) { return data_.push(c); }
    void consume(size_t n) {
        head_ += n;
        if (head_ >= data_.size()) {
            if (data_.size() > 16384u) data_.reset();
            else data_.clear();
            head_ = 0;
        } else if (head_ >= 4096u && head_ * 2u >= data_.size()) {
            const size_t rest = data_.size() - head_;
            for (size_t i = 0; i < rest; ++i) data_[i] = data_[head_ + i];
            (void)data_.resize(rest);
            head_ = 0;
        }
    }
    void reset() {
        data_.reset();
        head_ = 0;
    }

private:
    gpu::Vec<char> data_;
    size_t head_ = 0;
};

struct Session {
    // Login -> Shell -> Drain (sh exited) -> Flush -> Done; a lost peer goes through Reap.
    enum class State : uint8_t { kLogin, kHold, kShell, kDrain, kFlush, kReap, kDone };
    enum class Tn : uint8_t { kData, kIac, kOpt, kSb, kSbIac };

    State state = State::kLogin;
    Tn tn = Tn::kData;
    uint8_t tn_cmd = 0;
    bool in_cr = false, out_cr = false, pty_idle = false, pty_gone = false, echo_refused = false, sga_refused = false;
    uint32_t conn = 0, tries = 0, pty = 0;
    int32_t data_fd = -1, master_fd = -1, sh_pid = -1, exit_code = -1;
    int32_t sh_status_fd = -1;
    uint64_t deadline = 0;
    char peer[48]{};
    char line[128]{};
    size_t line_len = 0;
    Bytes to_net, to_pty;

    bool reads_net() const {
        return data_fd >= 0 && (state == State::kLogin || state == State::kHold || state == State::kShell) &&
               to_pty.size() < kBacklog && to_net.size() < kBacklog * 4u;
    }
    bool has_shell() const { return state == State::kShell || state == State::kDrain; }
    bool has_deadline() const { return state != State::kShell && state != State::kDone; }
};

// A request that must not wait has nothing to do now.
bool is_idle(int32_t status) { return status == abi::kErrWouldBlock || status == abi::kErrAgain; }

class Rshd {
public:
    explicit Rshd(abi::IoRing& ring) : ring_(ring) {}

    int run() {
        usr::init_heap(&ring_);
        log_fd_ = open("/dev/cons", abi::kOpenWrite);
        ticks_fd_ = open("/dev/ticks", abi::kOpenRead);
        if (!configure()) {
            log("rshd: remote login disabled (no rshd.password= on kernel command line)\n");
            return 0;
        }
        shm_id_ = usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 1));
        shm_ = shm_id_ > 0 ? reinterpret_cast<char*>(usr::shm_map(ring_, static_cast<uint32_t>(shm_id_), 4096)) : nullptr;
        if (!shm_) {
            log("[rshd] no shared memory\n");
            return 2;
        }
        if (!announce()) return 3;

        for (;;) {
            // A net-srv restart invalidates the listener. Reconnect here so
            // routine restarts do not consume init's daemon crash budget.
            if (listen_fd_ < 0 && sessions_.empty()) {
                if (once_) return 0;
                sleep_ms(250u);
                while (!announce()) {
                    stop_listening();
                    sleep_ms(1000u);
                }
            }
            bool busy = listen_fd_ >= 0 && accept_one();
            for (size_t i = 0; i < sessions_.size();) {
                Session* s = sessions_[i];
                busy |= step(*s);
                if (s->state != Session::State::kDone) {
                    ++i;
                    continue;
                }
                gpu::destroy(s);
                sessions_[i] = sessions_[sessions_.size() - 1];
                sessions_.pop();
            }
            if (!busy) wait();
        }
    }

private:
    // Default password is "test"; /proc/cmdline and command-line flags override it.
    bool configure() {
        set_password("test", 4);
        usr::Vec<char> cmdline;
        if (usr::read_cmdline(ring_, cmdline) && !cmdline.empty()) {
            bool disabled = false;
            usr::for_each_cmdline_token(cmdline.data(), [&](const char* tok, size_t len) {
                if (len == 12 && __builtin_memcmp(tok, "rshd.disable", 12) == 0) {
                    disabled = true;
                } else if (len == 10 && __builtin_memcmp(tok, "rshd.login", 10) == 0) {
                    login_ = true;
                } else if (len >= 14 && __builtin_memcmp(tok, "rshd.password=", 14) == 0) {
                    set_password(tok + 14, len - 14);
                } else if (len > 10 && __builtin_memcmp(tok, "rshd.port=", 10) == 0) {
                    char pbuf[16]{};
                    cstr_ncopy(pbuf, sizeof(pbuf), tok + 10, len - 10);
                    port_ = parse_port(pbuf, port_);
                }
            });
            volatile char* vp = cmdline.data();
            for (size_t i = 0; i < cmdline.size(); ++i) vp[i] = '\0';
            if (disabled) return false;
        }
        char args[128], word[96];
        if (read_kernel_file("/proc/args", args, sizeof(args)) > 0) {
            const char* p = args;
            auto next = [&]() -> bool {
                while (*p == ' ') ++p;
                if (!*p) return false;
                size_t n = 0;
                for (; *p && *p != ' '; ++p) if (n + 1 < sizeof(word)) word[n++] = *p;
                word[n] = '\0';
                return true;
            };
            while (next()) {
                if (usr::str_eq(word, "--once")) once_ = true;
                else if (usr::str_eq(word, "--port") && next()) port_ = parse_port(word, port_);
                else if (usr::str_eq(word, "--password") && next()) set_password(word, usr::cstr_len(word));
            }
            volatile char* va = args;
            for (size_t i = 0; i < sizeof(args); ++i) va[i] = '\0';
            volatile char* vw = word;
            for (size_t i = 0; i < sizeof(word); ++i) vw[i] = '\0';
        }
        return password_.size() > 0 && password_.size() < sizeof(Session::line);
    }

    void set_password(const char* s, size_t n) {
        password_.clear();
        (void)password_.append(s, n);
    }

    // Built per connection until the host name was read: early in boot the root file system may not be mounted.
    void load_banner() {
        if (banner_ok_) return;
        banner_.reset();
        char version[96], host[64];
        if (read_kernel_file("/proc/version", version, sizeof(version)) <= 0) cstr_ncopy(version, sizeof(version), "krnl", 4);
        banner_ok_ = read_file("/etc/hostname", host, sizeof(host)) > 0 ||
                     read_file("/ext2/etc/hostname", host, sizeof(host)) > 0;
        if (!banner_ok_) cstr_ncopy(host, sizeof(host), "krnl", 4);
        (void)banner_.fmt("\r\n%s - %s\r\n\r\n", host, version);
    }

    bool announce() {
        for (int attempt = 0; attempt < 400; ++attempt) {
            clone_fd_ = open("/dev/net/tcp/clone", abi::kOpenRead);
            if (clone_fd_ >= 0) break;
            sleep_ms(50u);
        }
        char id[16], cmd[24];
        if (clone_fd_ < 0 || shm_read(clone_fd_, id, sizeof(id) - 1) <= 0) {
            log("[rshd] /net/tcp unavailable\n");
            return false;
        }
        const uint32_t cid = parse_u32(id);
        const size_t n = usr::fmt_buf(cmd, "announce %u", static_cast<unsigned>(port_));
        if (const int32_t r = ctl(cid, cmd, n); r < 0) {
            log_fmt("[rshd] cannot announce tcp port %u (error %u)\n", static_cast<unsigned>(port_), static_cast<unsigned>(-r));
            return false;
        }
        char path[48];
        make_path(path, "/dev/net/tcp/", cid, "listen");
        listen_fd_ = open(path, abi::kOpenRead);
        if (listen_fd_ < 0) return false;
        log_fmt("[rshd] remote login on tcp port %u%s", static_cast<unsigned>(port_), once_ ? " (single session)\n" : "\n");
        return true;
    }

    // Waits until a file that step() or accept_one() would use is ready, or for the next deadline.
    void wait() {
        polled_.clear();
        auto add = [&](int32_t fd, uint32_t events) {
            if (fd >= 0 && events != 0) (void)polled_.push({fd, static_cast<uint16_t>(events), 0});
        };
        auto when = [](bool on, uint32_t event) { return on ? event : 0u; };
        constexpr uint64_t kNever = ~uint64_t{0};
        uint64_t end = kNever;
        bool missing_status = false;
        add(listen_fd_, abi::kPollIn);
        for (const Session* s : sessions_) {
            add(s->data_fd, when(s->reads_net(), abi::kPollIn) | when(!s->to_net.empty(), abi::kPollOut));
            if (s->has_shell() && !s->pty_gone)
                add(s->master_fd, when(s->to_net.size() < kBacklog, abi::kPollIn) | when(!s->to_pty.empty() && s->sh_pid >= 0, abi::kPollOut));
            // Process status is always readable; wait only for its hangup on exit.
            if (s->sh_status_fd >= 0) (void)polled_.push({s->sh_status_fd, 0, 0});
            else if (s->sh_pid >= 0) missing_status = true;
            if (s->has_deadline() && s->deadline < end) end = s->deadline;
        }
        uint32_t ms = abi::kPollForever;
        if (end != kNever) {
            const uint64_t t = now();
            ms = end > t ? static_cast<uint32_t>((end - t) * kTickMs) : 0;
        }
        if (missing_status && ms > 500) ms = 500;
        if (polled_.failed()) ms = kTickMs; // without memory for all of them
        (void)usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(polled_.data()),
                                                  static_cast<uint32_t>(polled_.size()), ms, 10));
        if (polled_.failed()) polled_.reset();
    }

    void stop_listening() {
        close_fd(listen_fd_);
        close_fd(clone_fd_);
    }

    bool accept_one() {
        char id[16], path[48];
        const int32_t got = shm_read(listen_fd_, id, sizeof(id) - 1, abi::kSqeFlagNonBlock);
        if (is_idle(got)) return false;
        if (got <= 0 || id[0] < '0' || id[0] > '9') {
            log("[rshd] the port is not open any more\n");
            stop_listening();
            // Connection numbers can already belong to a new net-srv.
            // Drop stale descriptors without sending "close" by number.
            for (Session* s : sessions_) {
                if (s->data_fd < 0) continue;
                close_fd(s->data_fd);
                s->to_net.reset();
                if (s->sh_pid >= 0) hangup(*s);
                else release_pty(*s);
            }
            return true;
        }
        const uint32_t cid = parse_u32(id);
        constexpr size_t kMaxSessions = 16u;
        if (sessions_.size() >= kMaxSessions) {
            log("[rshd] session limit reached, connection refused\n");
            (void)ctl(cid, "close", 5);
            return true;
        }
        make_path(path, "/dev/net/tcp/", cid, "data");
        const int32_t fd = open(path, abi::kOpenRead | abi::kOpenWrite);
        Session* s = (fd >= 0) ? gpu::make<Session>() : nullptr;
        if (!s || !sessions_.push(s)) {
            log("[rshd] out of resources, connection refused\n");
            gpu::destroy(s);
            (void)ctl(cid, "close", 5);
            if (fd >= 0) usr::close(ring_, fd);
            return true;
        }
        s->conn = cid;
        s->data_fd = fd;
        s->deadline = now() + kLoginTimeout;
        make_path(path, "/dev/net/tcp/", cid, "remote");
        const int32_t rfd = open(path, abi::kOpenRead);
        if (rfd < 0 || shm_read(rfd, s->peer, sizeof(s->peer) - 1) <= 0) cstr_ncopy(s->peer, sizeof(s->peer), "?", 1);
        if (rfd >= 0) usr::close(ring_, rfd);
        for (size_t i = 0; s->peer[i]; ++i) if (s->peer[i] == '\n') s->peer[i] = '\0';
        static constexpr uint8_t kNegotiate[] = {kIac, kWill, kOptEcho, kIac, kWill, kOptSga};
        (void)s->to_net.append(reinterpret_cast<const char*>(kNegotiate), sizeof(kNegotiate));
        load_banner();
        (void)s->to_net.append(banner_.data(), banner_.size());
        if (!login_) (void)s->to_net.append("Password: ");
        log_fmt("[rshd] connection from %s\n", s->peer);
        if (login_) start_shell(*s);
        if (once_) stop_listening();
        return true;
    }

    // One non-blocking relay pass; returns whether anything moved or another pass has to follow.
    bool step(Session& s) {
        using St = Session::State;
        const St before = s.state;
        bool busy = false;
        if (const int32_t e = s.data_fd >= 0 ? flush_net(s, busy) : 0; e < 0) client_gone(s, " (write error ", e);
        if (s.reads_net()) {
            const int32_t r = io(abi::OpCode::kRead, s.data_fd, kShmRead, kChunk, abi::kSqeFlagNonBlock);
            if (r > 0) {
                busy = true;
                // Login handling reuses the SHM page, so parse from a private copy.
                char in[kChunk];
                const size_t n = (static_cast<uint32_t>(r) < kChunk) ? static_cast<size_t>(r) : kChunk;
                for (size_t i = 0; i < n; ++i) in[i] = shm_[kShmRead + i];
                telnet_input(s, in, n);
            } else if (r == 0) {
                client_gone(s, " (eof ", 0);
            } else if (r < 0 && !is_idle(r)) {
                client_gone(s, " (read error ", r);
            }
        }
        const uint64_t t = now();
        switch (s.state) {
        case St::kLogin:
            if (t < s.deadline) break;
            (void)s.to_net.append("\r\nLogin timed out\r\n");
            log_fmt("[rshd] login timeout from %s\n", s.peer);
            finish(s);
            break;
        case St::kHold:
            if (t < s.deadline) break;
            s.state = St::kLogin;
            s.deadline = t + kLoginTimeout;
            s.line_len = 0;
            (void)s.to_net.append("Password: ");
            break;
        case St::kShell:
        case St::kDrain:
            busy |= relay_pty(s);
            reap(s);
            if (s.state == St::kDrain && ((s.pty_idle && s.to_net.empty()) || t >= s.deadline)) {
                log_fmt("[rshd] session from %s ended, sh exit=%u\n", s.peer, static_cast<unsigned>(s.exit_code));
                finish(s);
            }
            break;
        case St::kFlush:
            if (!s.to_net.empty() && t < s.deadline && s.data_fd >= 0) break;
            close_conn(s);
            if (s.sh_pid >= 0) hangup(s);
            else release_pty(s);
            break;
        case St::kReap:
            reap(s);
            if (s.sh_pid >= 0 && t >= s.deadline) {
                usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(s.sh_pid), 0, 0, 0, 3));
                s.deadline = t + kHupGrace;
            }
            if (s.sh_pid < 0) release_pty(s);
            break;
        case St::kDone:
            break;
        }
        return busy || s.state != before;
    }

    // Telnet (RFC 854) receive side: strips negotiation, refuses unknown options, maps Enter to CR.
    void telnet_input(Session& s, const char* p, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            const uint8_t c = static_cast<uint8_t>(p[i]);
            switch (s.tn) {
            case Session::Tn::kData:
                if (c == kIac) {
                    s.tn = Session::Tn::kIac;
                } else if (s.in_cr && (c == '\n' || c == '\0')) {
                    s.in_cr = false;
                } else {
                    s.in_cr = c == '\r';
                    user_byte(s, c == '\n' ? '\r' : static_cast<char>(c));
                }
                break;
            case Session::Tn::kIac:
                s.tn = Session::Tn::kData;
                s.in_cr = false;
                if (c == kIac) user_byte(s, static_cast<char>(kIac));
                else if (c >= kWill) { s.tn_cmd = c; s.tn = Session::Tn::kOpt; }
                else if (c == kSb) s.tn = Session::Tn::kSb;
                else if (c == kIp) user_byte(s, 0x03);
                else if (c == kEc) user_byte(s, 0x7F);
                else if (c == kEl) user_byte(s, 0x15);
                else if (c == kAyt) (void)s.to_net.append("\r\n[yes]\r\n");
                break;
            case Session::Tn::kOpt:
                s.tn = Session::Tn::kData;
                negotiate(s, s.tn_cmd, c);
                break;
            case Session::Tn::kSb:
                if (c == kIac) s.tn = Session::Tn::kSbIac;
                break;
            case Session::Tn::kSbIac:
                s.tn = (c == kSe) ? Session::Tn::kData : Session::Tn::kSb;
                break;
            }
        }
    }

    // We offer WILL ECHO and WILL SGA; other options are refused, and replies are only sent on change.
    static void negotiate(Session& s, uint8_t cmd, uint8_t opt) {
        const bool ours = opt == kOptEcho || opt == kOptSga;
        bool& refused = (opt == kOptEcho) ? s.echo_refused : s.sga_refused;
        uint8_t reply = 0;
        if (cmd == kDo && !ours) reply = kWont;
        else if (cmd == kDo && refused) { refused = false; reply = kWill; }
        else if (cmd == kDont && ours && !refused) { refused = true; reply = kWont; }
        else if (cmd == kWill) reply = kDont;
        if (!reply) return;
        const char r[3] = {static_cast<char>(kIac), static_cast<char>(reply), static_cast<char>(opt)};
        (void)s.to_net.append(r, 3);
    }

    void user_byte(Session& s, char c) {
        if (s.state == Session::State::kShell) {
            (void)s.to_pty.push(c);
            return;
        }
        if (s.state != Session::State::kLogin) return;
        if (c == '\r') {
            check_password(s);
        } else if (c == 0x7F || c == '\b') {
            s.line_len -= utf8::last(s.line, s.line_len);
        } else if (c == 0x15) {
            s.line_len = 0;
        } else if (c == 0x03 || c == 0x04) {
            (void)s.to_net.append("\r\n");
            finish(s);
        } else if (static_cast<uint8_t>(c) >= 0x20 && s.line_len + 1 < sizeof(s.line)) {
            s.line[s.line_len++] = c;
        }
    }

    // Compare without an early exit so the reply time does not reveal a matching prefix.
    bool password_ok(const char* in, size_t n) const {
        const size_t m = password_.size();
        uint32_t diff = static_cast<uint32_t>(n ^ m);
        for (size_t i = 0; i < sizeof(Session::line); ++i) {
            const uint8_t a = (i < n) ? static_cast<uint8_t>(in[i]) : 0u;
            const uint8_t b = (i < m) ? static_cast<uint8_t>(password_[i]) : 0u;
            diff |= static_cast<uint32_t>(a ^ b);
        }
        return diff == 0;
    }

    void check_password(Session& s) {
        const bool ok = password_ok(s.line, s.line_len);
        crypto::wipe(s.line, sizeof(s.line));
        s.line_len = 0;
        (void)s.to_net.append("\r\n");
        if (ok) {
            start_shell(s);
            return;
        }
        ++s.tries;
        log_fmt("[rshd] login failed from %s\n", s.peer);
        (void)s.to_net.append("Login incorrect\r\n");
        if (s.tries >= kMaxTries) {
            finish(s);
            return;
        }
        s.state = Session::State::kHold;
        s.deadline = now() + kFailDelay;
    }

    void start_shell(Session& s) {
        const int32_t cfd = open("/dev/pts/ptmx", abi::kOpenRead | abi::kOpenWrite);
        char st[64], path[48];
        if (cfd < 0 || shm_read(cfd, st, sizeof(st) - 1) <= 0 || !prefix(st, "pty=")) {
            if (cfd >= 0) usr::close(ring_, cfd);
            fail_session(s, "no pseudo-terminal available");
            return;
        }
        s.pty = parse_u32(st + 4);
        (void)io_write(cfd, "echoon", 6);
        make_path(path, "/dev/pts/", s.pty, "master");
        s.master_fd = open(path, abi::kOpenRead | abi::kOpenWrite);
        usr::close(ring_, cfd);
        if (s.master_fd < 0) {
            fail_session(s, "cannot open pseudo-terminal");
            return;
        }
        const char* const program = login_ ? "login" : "sh"; // login asks who it is
        // A requested mask of ~0 hands the login shell exactly rshd's own capabilities.
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, ~0u, reinterpret_cast<uintptr_t>(program), usr::cstr_len(program), 2u, 4);
        make_path(path, "/dev/pts/", s.pty, "slave");
        const int32_t slave = open(path, abi::kOpenRead | abi::kOpenWrite);
        if (slave < 0) {
            fail_session(s, "cannot open pseudo-terminal slave");
            return;
        }
        sp.op_flags |= abi::kSpawnTty;
        sp.offset = slave;
#ifdef KRNL_POSIX_SHELL
        sp.aux[2] = abi::spawn_stdio(slave, slave, slave);
#else
        char args[64];
        const size_t n = usr::fmt_buf(args, "sh --pty /dev/pts/%u/slave", s.pty);
        sp.aux[0] = reinterpret_cast<uintptr_t>(args);
        sp.aux[1] = login_ ? 0 : n;
#endif
        const int32_t pid = usr::ring_call(ring_, sp);
        usr::close(ring_, slave);
        if (pid < 0) {
            fail_session(s, "cannot start sh");
            return;
        }
        s.sh_pid = pid;
        make_path(path, "/proc/", static_cast<uint32_t>(pid), "status");
        s.sh_status_fd = open(path, abi::kOpenRead);
        s.state = Session::State::kShell;
        log_fmt("[rshd] login from %s pty=%u sh=#%u\n", s.peer, s.pty, static_cast<unsigned>(pid));
    }

    void fail_session(Session& s, const char* why) {
        (void)s.to_net.fmt("rshd: %s\r\n", why);
        log_fmt("[rshd] %s\n", why);
        release_pty(s);
        finish(s);
    }

    bool relay_pty(Session& s) {
        bool busy = false;
        while (!s.to_pty.empty() && s.state == Session::State::kShell) {
            const uint32_t n = static_cast<uint32_t>(s.to_pty.size() < kChunk ? s.to_pty.size() : kChunk);
            for (uint32_t i = 0; i < n; ++i) shm_[kShmWrite + i] = s.to_pty.data()[i];
            const int32_t r = io(abi::OpCode::kWrite, s.master_fd, kShmWrite, n, abi::kSqeFlagNonBlock);
            if (r <= 0) break; // input queue full, or hung up and about to be reaped
            s.to_pty.consume(static_cast<size_t>(r));
            busy = true;
        }
        if (s.to_net.size() >= kBacklog) return busy;
        const int32_t r = io(abi::OpCode::kRead, s.master_fd, kShmRead, kChunk, abi::kSqeFlagNonBlock);
        s.pty_idle = r <= 0;
        s.pty_gone = r < 0 && !is_idle(r);
        if (r <= 0) return busy;
        // Network virtual terminal output: bare LF becomes CR LF and IAC is doubled.
        const char* p = shm_ + kShmRead;
        for (int32_t i = 0; i < r; ++i) {
            const char c = p[i];
            if (c == '\n' && !s.out_cr) (void)s.to_net.push('\r');
            if (static_cast<uint8_t>(c) == kIac) (void)s.to_net.push(static_cast<char>(kIac));
            (void)s.to_net.push(c);
            s.out_cr = c == '\r';
        }
        return true;
    }

    // Negative error once the peer is gone; a full send window just leaves data queued.
    int32_t flush_net(Session& s, bool& busy) {
        while (!s.to_net.empty()) {
            const uint32_t n = static_cast<uint32_t>(s.to_net.size() < 2048u ? s.to_net.size() : 2048u);
            for (uint32_t i = 0; i < n; ++i) shm_[kShmWrite + i] = s.to_net.data()[i];
            const int32_t r = io(abi::OpCode::kWrite, s.data_fd, kShmWrite, n, abi::kSqeFlagNonBlock);
            if (r == 0 || is_idle(r)) return 0;
            if (r < 0) return r;
            s.to_net.consume(static_cast<size_t>(r));
            busy = true;
        }
        return 0;
    }

    void reap(Session& s) {
        if (s.sh_pid < 0) return;
        const int32_t w = usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(s.sh_pid),
                                                              0, 0, 1u, 5));
        if (w == abi::kErrAgain) return;
        s.exit_code = w;
        s.sh_pid = -1;
        close_fd(s.sh_status_fd);
        if (s.state == Session::State::kShell) {
            s.state = Session::State::kDrain;
            s.deadline = now() + kFlushTimeout;
        }
    }

    // TCP peer vanished: hang up the PTY and let the shell collect its foreground job.
    void client_gone(Session& s, const char* what, int32_t err) {
        if (s.data_fd < 0) return;
        crypto::wipe(s.line, sizeof(s.line));
        s.line_len = 0;
        log_fmt("[rshd] connection closed by %s%s%u)\n", s.peer, what, static_cast<unsigned>(-err));
        s.to_net.reset();
        close_conn(s);
        if (s.sh_pid >= 0) hangup(s);
        else release_pty(s);
    }

    void hangup(Session& s) {
        pty_ctl(s, "hangup");
        // The PTY signals the foreground job. Let the shell reap it and read EOF
        // before the kReap deadline, even when the peer disappears mid-command.
        s.state = Session::State::kReap;
        s.deadline = now() + kHupGrace;
    }

    // Orderly end: the pending output is flushed by step() before the connection closes.
    void finish(Session& s) {
        s.state = Session::State::kFlush;
        s.deadline = now() + kFlushTimeout;
    }

    void close_fd(int32_t& fd) {
        if (fd >= 0) usr::close(ring_, fd);
        fd = -1;
    }

    void release_pty(Session& s) {
        if (s.master_fd >= 0) pty_ctl(s, "free");
        close_fd(s.master_fd);
        if (s.sh_pid < 0 && s.data_fd < 0) s.state = Session::State::kDone;
    }

    void close_conn(Session& s) {
        if (s.data_fd < 0) return;
        // The open data file keeps the conn slot from being reused before "close" reaches it.
        (void)ctl(s.conn, "close", 5);
        close_fd(s.data_fd);
    }

    void pty_ctl(const Session& s, const char* cmd) {
        if (s.master_fd < 0) return;
        char path[48];
        make_path(path, "/dev/pts/", s.pty, "ctl");
        const int32_t fd = open(path, abi::kOpenWrite);
        if (fd < 0) return;
        (void)io_write(fd, cmd, usr::cstr_len(cmd));
        usr::close(ring_, fd);
    }

    int32_t ctl(uint32_t cid, const char* cmd, size_t n) {
        char path[48];
        make_path(path, "/dev/net/tcp/", cid, "ctl");
        const int32_t fd = open(path, abi::kOpenWrite);
        if (fd < 0) return fd;
        const int32_t r = io_write(fd, cmd, n);
        usr::close(ring_, fd);
        return r;
    }

    int32_t io_write(int32_t fd, const char* src, size_t n) {
        if (n > 4096u - kShmWrite) n = 4096u - kShmWrite;
        for (size_t i = 0; i < n; ++i) shm_[kShmWrite + i] = src[i];
        return io(abi::OpCode::kWrite, fd, kShmWrite, static_cast<uint32_t>(n));
    }

    // A service open answers kErrAgain while its server is busy with the request.
    int32_t open(const char* path, uint32_t flags) {
        int32_t r = abi::kErrAgain;
        for (int i = 0; i < 2000 && r == abi::kErrAgain; ++i) {
            r = usr::p9_open(ring_, path, flags);
            if (r == abi::kErrAgain) usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 9));
        }
        return r;
    }

    // Synchronous SHM read or write that reports the server's exact status.
    int32_t io(abi::OpCode op, int32_t fd, uint32_t off, uint32_t len, uint8_t flags = 0) {
        abi::Sqe sq = usr::make_sqe(op, static_cast<uint32_t>(fd), 0, len, 0, 7);
        sq.flags = static_cast<uint8_t>(abi::kSqeFlagShm | abi::kSqeFlagWaitReply | flags);
        sq.aux[0] = static_cast<uint32_t>(shm_id_);
        sq.offset = off;
        return usr::ring_call(ring_, sq);
    }

    int32_t shm_read(int32_t fd, char* out, size_t cap, uint8_t flags = 0) {
        const int32_t r = io(abi::OpCode::kRead, fd, kShmRead, static_cast<uint32_t>(cap), flags);
        cstr_ncopy(out, cap + 1, shm_ + kShmRead, (r > 0) ? static_cast<size_t>(r) : 0u);
        return r;
    }

    int32_t read_file(const char* path, char* out, size_t cap) {
        out[0] = '\0';
        const int32_t fd = open(path, abi::kOpenRead);
        if (fd < 0) return fd;
        int32_t r = shm_read(fd, out, cap - 1);
        for (int i = 0; i < 200 && r == abi::kErrAgain; ++i) {
            sleep_ms(10);
            r = shm_read(fd, out, cap - 1);
        }
        usr::close(ring_, fd);
        return (r > 0) ? sanitize(out) : r;
    }

    // Kernel-served /proc files accept a plain buffer read.
    int32_t read_kernel_file(const char* path, char* out, size_t cap) {
        out[0] = '\0';
        const int32_t fd = open(path, abi::kOpenRead);
        if (fd < 0) return fd;
        const int32_t r = usr::p9_read(ring_, fd, out, cap - 1);
        usr::close(ring_, fd);
        out[(r > 0) ? static_cast<size_t>(r) : 0u] = '\0';
        return sanitize(out);
    }

    // Single line: trailing whitespace dropped, control characters become spaces.
    static int32_t sanitize(char* s) {
        size_t n = usr::cstr_len(s);
        while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' || s[n - 1] == ' ')) s[--n] = '\0';
        for (size_t i = 0; i < n; ++i) if (static_cast<uint8_t>(s[i]) < 0x20) s[i] = ' ';
        return static_cast<int32_t>(n);
    }

    uint64_t now() {
        uint64_t t = 0;
        if (ticks_fd_ >= 0) (void)usr::p9_read(ring_, ticks_fd_, &t, sizeof(t));
        return t;
    }

    void sleep_ms(uint32_t ms) {
        for (int i = 0; i < 64; ++i) {
            if (usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 8)) != abi::kErrAgain) return;
        }
    }

    void log(const char* msg) {
        if (log_fd_ >= 0) (void)usr::write(ring_, log_fd_, msg, usr::cstr_len(msg));
    }

    [[gnu::format(printf, 2, 3)]] void log_fmt(const char* pattern, ...) {
        char line[128];
        va_list ap;
        va_start(ap, pattern);
        const size_t n = abi::vfmt_append(line, sizeof(line), 0, pattern, ap);
        va_end(ap);
        if (log_fd_ >= 0) (void)usr::write(ring_, log_fd_, line, n);
    }

    abi::IoRing& ring_;
    int32_t log_fd_ = -1, ticks_fd_ = -1, clone_fd_ = -1, listen_fd_ = -1, shm_id_ = -1;
    gpu::Vec<abi::PollFd> polled_;
    char* shm_ = nullptr;
    uint16_t port_ = kDefaultPort;
    bool once_ = false;
    bool login_ = false; // users of /etc/passwd instead of the one password
    gpu::Vec<char> password_;
    Bytes banner_;
    bool banner_ok_ = false;
    gpu::Vec<Session*> sessions_;
};

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    static abi::IoRing ring;
    usr::ring_init(ring);
    Rshd rshd(ring);
    const int rc = rshd.run();
    usr::queue_exit(ring, static_cast<uint32_t>(rc));
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}
