// vrtl: the program of a container: its start, input, output and end, over vsock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "session.h"
#include "machine.h"
#include "vsock.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/sys/ioctl.h"
#include "libc/unistd.h"

namespace vrtl {

static Waker* g_waker;
static uint32_t g_signals;
static constexpr int kSignals[] = {SIGHUP, SIGINT, SIGQUIT, SIGTERM, SIGWINCH}; // with Linux's numbers

static void note_signal(int number) {
    __atomic_or_fetch(&g_signals, 1u << number, __ATOMIC_SEQ_CST);
    if (Waker* const w = __atomic_load_n(&g_waker, __ATOMIC_ACQUIRE)) w->wake();
}

Session::~Session() {
    if (__atomic_load_n(&g_waker, __ATOMIC_ACQUIRE) == &_waker) {
        for (const int s : kSignals) signal(s, SIG_DFL);
        __atomic_store_n(&g_waker, static_cast<Waker*>(nullptr), __ATOMIC_RELEASE);
    }
    if (_from >= 0) close(_from);
    if (_to >= 0) close(_to);
}

void Session::send(uint32_t type, const void* data, size_t n) {
    if (_to < 0) return;
    const AgentHeader h{type, static_cast<uint32_t>(n)};
    _output.append(reinterpret_cast<const uint8_t*>(&h), sizeof(h));
    _output.append(static_cast<const uint8_t*>(data), n);
}

static AgentWindow window_size() {
    winsize w{};
    (void)ioctl(0, TIOCGWINSZ, &w);
    return {w.ws_row, w.ws_col, w.ws_xpixel, w.ws_ypixel};
}

bool Session::open(Vsock& sockets, const Program& program) {
    int in[2], out[2];
    if (!_waker.open() || pipe(in) != 0) return perror("vrtl"), false;
    if (pipe(out) != 0) return perror("vrtl"), close(in[0]), close(in[1]), false;
    auto has_nul = [](const std::string& s) { return s.find('\0') != std::string::npos; };
    if (has_nul(program.host_name) || has_nul(program.directory) || has_nul(program.user)) return close(in[0]), close(in[1]), close(out[0]), close(out[1]), false;
    for (const Program::Mount& m : program.mounts)
        if (has_nul(m.share) || has_nul(m.path)) return close(in[0]), close(in[1]), close(out[0]), close(out[1]), false;
    for (const std::string& s : program.arguments)
        if (has_nul(s)) return close(in[0]), close(in[1]), close(out[0]), close(out[1]), false;
    for (const std::string& s : program.variables)
        if (has_nul(s)) return close(in[0]), close(in[1]), close(out[0]), close(out[1]), false;
    _from = in[0], _to = out[1];
    fcntl(_from, F_SETFL, O_NONBLOCK), fcntl(_to, F_SETFL, O_NONBLOCK);
    sockets.serve(AGENT_PORT, out[0], in[1]);

    _terminal = program.flags & AGENT_TTY;
    _window = window_size();
    const AgentStart start{program.flags, static_cast<uint32_t>(program.mounts.size()), static_cast<uint32_t>(program.arguments.size()), static_cast<uint32_t>(program.variables.size()), _window};
    std::string message(reinterpret_cast<const char*>(&start), sizeof(start));
    auto put = [&message](const std::string& s) { message.append(s.c_str(), s.size() + 1u); };
    put(program.host_name), put(program.directory), put(program.user);
    for (const Program::Mount& m : program.mounts) put(m.share), put(m.path), put(m.read_only ? "ro" : "");
    for (const std::string& s : program.arguments) put(s);
    for (const std::string& s : program.variables) put(s);
    send(AGENT_START, message.data(), message.size());
    return true;
}

bool Session::start(Machine& machine) {
    _machine = &machine;
    __atomic_store_n(&g_waker, &_waker, __ATOMIC_RELEASE);
    for (const int s : kSignals) signal(s, note_signal);
    return _thread.start<Session, &Session::work>(*this);
}

void Session::tell_window() {
    const AgentWindow now = window_size();
    if (!_terminal || !__builtin_memcmp(&now, &_window, sizeof(now))) return;
    _window = now;
    send(AGENT_WINDOW, &now, sizeof(now));
}

void Session::read_input() {
    uint8_t bytes[4096];
    const ssize_t n = read(0, bytes, sizeof(bytes));
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) return;
    _input = n > 0;
    send(AGENT_INPUT, bytes, n > 0 ? static_cast<size_t>(n) : 0);
}

bool Session::receive() {
    constexpr size_t kMaxReads = 16;
    uint8_t bytes[16384];
    for (size_t reads = 0; reads < kMaxReads; ++reads) {
        const ssize_t n = read(_from, bytes, sizeof(bytes));
        if (n == 0) return false;
        if (n < 0) return errno == EAGAIN || errno == EINTR;
        if (!_messages.append(bytes, static_cast<size_t>(n))) return false;
        for (AgentHeader h; _messages.size() >= sizeof(h);) {
            __builtin_memcpy(&h, _messages.data(), sizeof(h));
            if (h.size > kMaxMessage) return false;
            if (_messages.size() - sizeof(h) < h.size) break;
            const uint8_t* data = _messages.data() + sizeof(h);
            if (h.type == AGENT_EXIT && h.size == sizeof(uint32_t)) {
                uint32_t code = 0;
                __builtin_memcpy(&code, data, sizeof(code));
                _code = static_cast<int>(code & 0xFFu);
                return false;
            }
            const int fd = h.type == AGENT_OUTPUT ? 1 : 2;
            size_t left = h.type == AGENT_OUTPUT || h.type == AGENT_ERRORS ? h.size : 0;
            while (left) {
                const ssize_t w = write(fd, data, left);
                if (w > 0) data += w, left -= static_cast<size_t>(w);
                else if (w < 0 && errno == EINTR) continue;
                else break;
            }
            _messages.consume(sizeof(h) + h.size);
        }
    }
    return true;
}

void Session::work() {
    constexpr size_t kEnough = 65536; // for the guest, until more input is read
    constexpr uint32_t kPatience = 3; // signals until the machine ends
    tell_window();
    for (uint32_t signals = 0; !_machine->stopped();) {
        pollfd fds[] = {
            {_waker.fd(), POLLIN, 0},
            {_from, POLLIN, 0},
            {_to >= 0 && _output.size() ? _to : -1, POLLOUT, 0},
            {_input && _output.size() < kEnough ? 0 : -1, POLLIN, 0},
        };
        const int r = poll(fds, sizeof(fds) / sizeof(fds[0]), -1);
        _waker.clear(r > 0 && (fds[0].revents & POLLIN) != 0);
        const uint32_t noted = __atomic_exchange_n(&g_signals, 0u, __ATOMIC_SEQ_CST);
        if (noted >> SIGWINCH & 1u) tell_window();
        for (const int s : kSignals) {
            if (s == SIGWINCH) continue;
            const uint32_t number = static_cast<uint32_t>(s);
            if (!(noted >> number & 1u)) continue;
            send(AGENT_SIGNAL, &number, sizeof(number));
            if (++signals == kPatience) return _machine->stop(Machine::kQuit);
        }
        if (r > 0 && fds[3].revents) read_input();
        if (r > 0 && fds[1].revents && !receive()) return _machine->stop(Machine::kPowerOff);
        while (_to >= 0 && _output.size()) {
            const ssize_t n = write(_to, _output.data(), _output.size());
            if (n > 0) {
                _output.consume(static_cast<size_t>(n));
            } else if (n < 0 && errno == EINTR) {
                continue;
            } else {
                if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                    _output.clear();
                    close(_to);
                    _to = -1;
                }
                break;
            }
        }
    }
}

} // namespace vrtl
