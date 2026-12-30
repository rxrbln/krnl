// Audio server: /dev/snd/pcmC*D0p and D0c, controlC*, seq, opl3 and midi
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "common/klog.h"
#include "common/pm_hook.h"
#include "common/shm_map.h"
#include "snd-srv/card.h"
#include "snd-srv/fm.h"
#include "snd-srv/midi.h"

KRNL_MOD_NAME("snd-srv");
KRNL_MOD_ROLE("snd");
KRNL_MATCH_PCI_CLASS("04:01");
KRNL_MATCH_PCI_CLASS("04:03");
KRNL_MATCH_ISA("CTL0043");
KRNL_MATCH_ISA("PNPb002");
KRNL_MATCH_ISA("PNPb003");
KRNL_MATCH_ISA("PNPb02f");
KRNL_MATCH_DT("bcm-pwm-audio");
KRNL_MATCH_DT("bcm-pwm-audio-swapped");
KRNL_MATCH_DT("bcm-hdmi-audio");
KRNL_MATCH_DT("rk817-audio");
KRNL_MATCH_DT("ingenic-aic");

namespace {

enum class Node : uint8_t { kPcm, kCapture, kControl, kCtl, kSeq, kOpl3, kMidi };

struct Endpoint {
    int32_t handle;
    Node node;
    uint8_t card;
};

uint64_t now_us(abi::IoRing& ring) { return usr::clock_us(ring); }

class Server {
public:
    explicit Server(abi::IoRing& ring) : _ring(ring) {}
    bool init(); // false: nothing plays
    [[noreturn]] void run();

private:
    void serve(Node node, uint32_t card = 0);
    int32_t answer(const Endpoint& e, const abi::IpcMsg& msg);
    int32_t pcm(snd::Card& card, const abi::IpcMsg& msg, char* buf);
    int32_t ctl(const char* p, size_t n, bool root, uint32_t client_pid);
    int32_t seq(const char* p, size_t n);
    int32_t read_text(const Endpoint& e, const abi::IpcMsg& msg, char* buf);

    abi::IoRing& _ring;
    usr::ShmVaMap _shm;
    snd::Card _cards[snd::kMaxSndCards]{};
    size_t _card_count = 0;
    snd::Fm _fm{};
    snd::Midi _midi{};
    usr::Vec<Endpoint> _endpoints{};
    usr::PmHook _pm{};
    uint32_t _seq_card = 0, _seq_events = 0, _ctl_card = 0;
};

void Server::serve(Node node, uint32_t card) {
    char path[32];
    size_t n = 0;
    uint32_t flags = 0;
    switch (node) {
    case Node::kPcm: n = usr::fmt_buf(path, "/dev/snd/pcmC%uD0p", card), flags = abi::kServeOpenNotify | abi::kServeStreaming; break;
    case Node::kCapture: n = usr::fmt_buf(path, "/dev/snd/pcmC%uD0c", card), flags = abi::kServeStreaming | (_cards[card].drv->stop_capture ? abi::kServeOpenNotify : 0u); break;
    case Node::kControl: n = usr::fmt_buf(path, "/dev/snd/controlC%u", card); break;
    case Node::kCtl: n = usr::fmt_buf(path, "/dev/snd/ctl"); break;
    case Node::kSeq: n = usr::fmt_buf(path, "/dev/snd/seq"); break;
    case Node::kOpl3: n = usr::fmt_buf(path, "/dev/snd/opl3"), flags = abi::kServeOpenNotify; break;
    case Node::kMidi: n = usr::fmt_buf(path, "/dev/snd/midi"), flags = abi::kServeOpenNotify; break;
    }
    const int32_t handle = usr::ring_call(_ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(n), flags, 240), 0660, abi::kGidAudio));
    if (handle >= 0) (void)_endpoints.push({handle, node, static_cast<uint8_t>(card)});
}

bool Server::init() {
    snd::SndDev* probed[snd::kMaxSndCards]{};
    const size_t found = snd::probe_all_snd(_ring, probed, snd::kMaxSndCards);
    for (size_t i = 0; i < found; ++i)
        if (_cards[_card_count].init(probed[i], static_cast<uint32_t>(_card_count))) ++_card_count;
    usr::init_heap(&_ring);
    _fm.init(snd::probe_opl3_isa(_ring));
    _midi.init(snd::probe_mpu401_isa(_ring));
    for (uint32_t i = 0; i < _card_count; ++i) {
        serve(Node::kPcm, i);
        if (_cards[i].drv->read_pcm) serve(Node::kCapture, i);
        serve(Node::kControl, i);
    }
    if (_fm.available()) serve(Node::kOpl3);
    if (_midi.available()) serve(Node::kMidi);
    if (_endpoints.empty()) return false;
    if (_card_count) serve(Node::kCtl);
    serve(Node::kSeq);
    (void)_pm.init(_ring, "20-snd");
    return true;
}

int32_t Server::pcm(snd::Card& card, const abi::IpcMsg& msg, char* buf) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    if (op == abi::OpCode::kOpen) {
        const snd::Stream* const s = card.open(msg.client_id);
        return s ? static_cast<int32_t>(s->id()) : abi::kErrNoMem;
    }
    snd::Stream* const s = card.find(msg.fid);
    if (!s) return abi::kErrInval;
    if (op == abi::OpCode::kClose) return card.close(*s), 0;
    if (op == abi::OpCode::kRead) {
        abi::PcmInfo info{};
        if (msg.file_offset != abi::kPcmParams || msg.len < sizeof(info) || !buf) return abi::kErrInval;
        const int32_t r = s->info(_ring, *card.drv, info);
        if (r > 0) __builtin_memcpy(buf, &info, sizeof(info));
        return r;
    }
    if (op != abi::OpCode::kWrite || !buf || !msg.len) return abi::kErrInval;
    if (msg.file_offset == abi::kPcmStart) {
        const int32_t r = s->shared() ? card.start(_ring, *s) : abi::kErrInval;
        return r < 0 ? r : static_cast<int32_t>(msg.len);
    }
    if (msg.file_offset == abi::kPcmParams) {
        abi::PcmParams p{};
        if (msg.len != sizeof(p)) return abi::kErrInval;
        __builtin_memcpy(&p, buf, sizeof(p));
        return s->set_params(p);
    }
    return msg.shm_id ? s->write(_ring, *card.drv, _shm, msg) : abi::kErrInval;
}

int32_t Server::ctl(const char* p, size_t n, bool root, uint32_t client_pid) {
    if (!_card_count) return abi::kErrNoEnt;
    if (n > 5u && !__builtin_memcmp(p, "card ", 5)) {
        size_t at = 5;
        uint32_t idx = 0;
        while (at < n && p[at] >= '0' && p[at] <= '9') idx = idx * 10u + static_cast<uint32_t>(p[at++] - '0');
        if (at == 5 || idx >= _card_count) return abi::kErrInval;
        _ctl_card = idx;
        if (at < n && p[at] == ' ') {
            ++at;
            if (at < n) {
                _cards[_ctl_card].wake(_ring);
                const int32_t r = _cards[_ctl_card].control(_ring, p + at, n - at, root, client_pid);
                return r < 0 ? r : static_cast<int32_t>(n);
            }
        }
        return static_cast<int32_t>(n);
    }
    _cards[_ctl_card].wake(_ring);
    return _cards[_ctl_card].control(_ring, p, n, root, client_pid);
}

int32_t Server::seq(const char* p, size_t n) {
    uint32_t v[2]{};
    size_t at = 5, found = 0;
    for (; found < 2u && at < n && p[at] >= '0' && p[at] <= '9'; ++found) {
        for (; at < n && p[at] >= '0' && p[at] <= '9'; ++at) v[found] = v[found] * 10u + static_cast<uint32_t>(p[at] - '0');
        while (at < n && p[at] == ' ') ++at;
    }
    if (n > 5u && !__builtin_memcmp(p, "card ", 5) && found && v[0] < _card_count) return _seq_card = v[0], static_cast<int32_t>(n);
    if (n <= 5u || __builtin_memcmp(p, "note ", 5) || !found || !_card_count) return abi::kErrInval;
    constexpr uint32_t kMinHz = 20, kMaxHz = 24000, kMaxMs = 2000;
    const uint32_t hz = v[0] < kMinHz ? 440u : v[0] > kMaxHz ? kMaxHz : v[0], ms = v[1] > kMaxMs ? kMaxMs : v[1];
    if (!_cards[_seq_card].beep(_ring, hz, ms ? ms : 20u)) return abi::kErrIo;
    ++_seq_events;
    return static_cast<int32_t>(n);
}

int32_t Server::read_text(const Endpoint& e, const abi::IpcMsg& msg, char* buf) {
    char out[2048];
    size_t n = 0;
    switch (e.node) {
    case Node::kControl:
        n = _cards[e.card].status(out, sizeof(out));
        if (n < sizeof(out)) n += _cards[e.card].dsp_status(out + n, sizeof(out) - n);
        break;
    case Node::kCtl:
        if (_ctl_card < _card_count) {
            n = _cards[_ctl_card].status(out, sizeof(out));
            if (n < sizeof(out)) n += _cards[_ctl_card].dsp_status(out + n, sizeof(out) - n);
        }
        break;
    case Node::kOpl3: n = _fm.status(msg.fid, out, sizeof(out)); break;
    case Node::kSeq: n = usr::fmt_buf(out, "cards=%u active_card=%u events=%u\n", static_cast<unsigned>(_card_count), _seq_card, _seq_events); break;
    default: return abi::kErrInval;
    }
    return static_cast<int32_t>(usr::read_slice(out, n, msg.file_offset, buf, msg.len));
}

int32_t Server::answer(const Endpoint& e, const abi::IpcMsg& msg) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    char* buf = nullptr;
    if (!msg.shm_id) buf = const_cast<char*>(msg.data);
    else buf = _shm.slice(_ring, msg.shm_id, msg.shm_offset, msg.len);
    if (!msg.shm_id && msg.len > sizeof(msg.data)) buf = nullptr;
    snd::Card& card = _cards[e.card];
    if (e.node == Node::kPcm) {
        if (op != abi::OpCode::kClose) card.wake(_ring);
        return pcm(card, msg, buf);
    }
    if (e.node == Node::kCapture) {
        if (op != abi::OpCode::kClose) card.wake(_ring);
        return card.capture(_ring, msg, buf);
    }
    if (e.node == Node::kOpl3 && op == abi::OpCode::kOpen) return _fm.open();
    if (e.node == Node::kOpl3 && op == abi::OpCode::kClose) return _fm.close(msg.fid), 0;
    if (e.node == Node::kMidi && op == abi::OpCode::kOpen) return _midi.open();
    if (e.node == Node::kMidi && op == abi::OpCode::kClose) return _midi.close(msg.fid), 0;
    if (!buf || !msg.len) return abi::kErrInval;
    if (op == abi::OpCode::kRead) {
        if (e.node != Node::kMidi) return read_text(e, msg, buf);
        return _midi.read(msg.fid, reinterpret_cast<uint8_t*>(buf), msg.len);
    }
    if (op != abi::OpCode::kWrite) return abi::kErrInval;
    switch (e.node) {
    case Node::kControl: card.wake(_ring); return card.control(_ring, buf, msg.len, abi::client_root(msg), msg.client_id);
    case Node::kCtl: return ctl(buf, msg.len, abi::client_root(msg), msg.client_id);
    case Node::kSeq:
        if (_seq_card < _card_count) _cards[_seq_card].wake(_ring);
        return seq(buf, msg.len);
    case Node::kOpl3: return _fm.write(msg.fid, buf, msg.len);
    case Node::kMidi: return _midi.write(msg.fid, reinterpret_cast<const uint8_t*>(buf), msg.len);
    default: return abi::kErrInval;
    }
}

void Server::run() {
    abi::IpcMsg msg{};
    for (;;) {
        const uint64_t now = now_us(_ring);
        uint32_t wait = 0;
        for (size_t i = 0; i < _card_count; ++i) {
            const uint32_t ms = _cards[i].tick(_ring, _shm, now);
            if (ms && (!wait || ms < wait)) wait = ms;
        }
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 256);
        if (wait) recv.op_flags = abi::kIpcRecvTimeout, recv.aux[1] = wait;
        if (usr::ipc_recv(_ring, recv) <= 0) continue;
        if (_pm.handle_checked(
                _ring, msg,
                [this]() -> int32_t {
                    for (size_t i = 0; i < _card_count; ++i) _cards[i].suspend(_ring, false);
                    usr::KlogLine(_ring).s("snd-srv: pm suspended");
                    return abi::kErrOk;
                },
                [this]() -> int32_t {
                    for (size_t i = 0; i < _card_count; ++i) _cards[i].resume(_ring);
                    usr::KlogLine(_ring).s("snd-srv: pm resumed");
                    return abi::kErrOk;
                },
                [this]() -> int32_t {
                    if (!_card_count) return abi::kErrNotImpl;
                    int32_t result = abi::kErrOk;
                    for (size_t i = 0; i < _card_count; ++i) {
                        const auto rc = _cards[i].check_resume(_ring);
                        if (rc == abi::kErrIo) return rc;
                        if (rc < 0 && (rc != abi::kErrNotImpl || result == abi::kErrOk)) result = rc;
                    }
                    return result;
                },
                [this] {
                    for (size_t i = 0; i < _card_count; ++i)
                        if (_cards[i].check_resume(_ring) == abi::kErrIo) _cards[i].resume(_ring);
                    return abi::kErrOk;
                })) {
            continue;
        }
        for (const Endpoint& e : _endpoints) {
            if (e.handle != static_cast<int32_t>(msg.reserved & 0xFFFFu)) continue;
            const int32_t status = answer(e, msg);
            if (status != snd::Stream::kLater && msg.op != static_cast<uint32_t>(abi::OpCode::kClose))
                (void)usr::ring_call(_ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(status), 257));
            break;
        }
    }
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    Server server(ring);
    if (server.init()) server.run();
    usr::queue_exit(ring, 0);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}
