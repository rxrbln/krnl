// HID input multiplexer server exposing /dev/kbd and /dev/mouse
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/input.h"
#include "common/open_files.h"
#include "common/ready_files.h"
#include "common/ring_client.h"
#include "drivers/hid_drv.h"

namespace {

usr::ShmVaMap g_shm;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off, uint32_t len) {
    if (off > 4096u || len > 4096u - off) return nullptr;
    return g_shm.map(ring, shm_id);
}

template <size_t N>
struct EventQueue {
    abi::InputEvent buf[N]{};
    // Only the exclusive open may consume events until its last close.
    uint32_t owner = 0;
    bool readable(uint32_t fid) const { return !owner || owner == fid; }

    size_t head = 0;
    size_t tail = 0;

    void push(const abi::InputEvent& ev) {
        const size_t next = (tail + 1) % N;
        if (next == head) return; // Drop on overflow
        buf[tail] = ev;
        tail = next;
    }

    size_t pop_bytes(char* dst, size_t max_bytes) {
        size_t written = 0;
        while (head != tail && written + sizeof(abi::InputEvent) <= max_bytes) {
            const auto* src = reinterpret_cast<const char*>(&buf[head]);
            for (size_t i = 0; i < sizeof(abi::InputEvent); ++i) dst[written + i] = src[i];
            written += sizeof(abi::InputEvent);
            head = (head + 1) % N;
        }
        return written;
    }

    size_t count() const { return (tail + N - head) % N; }
};

struct HidState {
    EventQueue<64> kbd;
    EventQueue<64> mouse;
    abi::InputEvent held_key{};
};

void sink_push_kbd(void* ctx, const abi::InputEvent& ev) {
    auto& state = *static_cast<HidState*>(ctx);
    if (ev.value == 1) state.held_key = ev;
    else if (ev.value == 0 && (ev.code == state.held_key.code || ev.mods != state.held_key.mods)) state.held_key = {};
    state.kbd.push(ev);
}

void sink_push_mouse(void* ctx, const abi::InputEvent& ev) {
    static_cast<HidState*>(ctx)->mouse.push(ev);
}

bool parse_hex_byte(const char* s, size_t len, size_t* pos, uint8_t* out) {
    while (*pos < len && s[*pos] == ' ') ++(*pos);
    uint32_t v = 0;
    int digs = 0;
    while (*pos < len && digs < 2) {
        const char c = s[*pos];
        uint32_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(10 + c - 'A');
        else break;
        v = (v << 4) | d;
        ++(*pos);
        ++digs;
    }
    if (digs == 0) return false;
    *out = static_cast<uint8_t>(v);
    return true;
}

size_t append_hex(char* out, size_t p, uint32_t v) {
    static constexpr char kHex[] = "0123456789abcdef";
    char tmp[8];
    unsigned n = 0;
    do { tmp[n++] = kHex[v & 0xFu]; v >>= 4; } while (v);
    while (n) out[p++] = tmp[--n];
    return p;
}

bool starts_with(const char* s, size_t len, const char* pre) {
    size_t i = 0;
    while (pre[i] != '\0') {
        if (i >= len || s[i] != pre[i]) return false;
        ++i;
    }
    return true;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    hid::HidDev* drv = hid::probe_hid(ring);
    hid::GameportDev* gp = hid::probe_gameport_isa(ring);
    HidState state{};
    const hid::EventSink sink{sink_push_kbd, sink_push_mouse, &state};

    static constexpr char kKbdPath[]   = "/dev/kbd";
    static constexpr char kMousePath[] = "/dev/mouse";
    static constexpr char kCtlPath[]   = "/dev/hidctl";

    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kCtlPath), sizeof(kCtlPath) - 1, 0, 100));
    const int32_t ep_kbd = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kKbdPath), sizeof(kKbdPath) - 1, abi::kServePoll | abi::kServeOpenNotify, 101));
    const int32_t ep_mouse = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kMousePath), sizeof(kMousePath) - 1, abi::kServePoll | abi::kServeOpenNotify, 102));
    int32_t ep_js = -1;
    if (gp) {
        static constexpr char kJsPath[] = "/dev/js0";
        ep_js = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kJsPath), sizeof(kJsPath) - 1, 0, 103));
    }

    usr::ReadyFiles polled;
    struct Reader { bool used = false; };
    usr::OpenFiles<Reader> readers;
    const auto events_of = [&](uint32_t endpoint, uint32_t fid) -> uint32_t {
        const auto& queue = static_cast<int32_t>(endpoint) == ep_kbd ? state.kbd : state.mouse;
        return queue.readable(fid) && queue.count() ? abi::kPollIn : 0u;
    };
    abi::IpcMsg msg{};
    const bool hw_poll = (drv && drv->hw_present && drv->poll_hw);
    uint32_t kbd_clients = 0;
    int32_t consctl_fd = -1;
    const auto forward_to_cons = [&]() {
        if (kbd_clients != 0 || state.kbd.count() == 0) return;
        if (consctl_fd < 0) consctl_fd = usr::p9_open(ring, "/dev/consctl", abi::kOpenWrite);
        char buf[7 + 64] = {'i', 'n', 'j', 'e', 'c', 't', ' '};
        size_t n = 0;
        auto emit = [&](const char* seq, size_t slen) {
            if (n + slen > 64u) return;
            for (size_t i = 0; i < slen; ++i) buf[7u + n++] = seq[i];
        };
        abi::InputEvent ev{};
        while (n + 4u <= 64u && state.kbd.pop_bytes(reinterpret_cast<char*>(&ev), sizeof(ev)) == sizeof(ev)) {
            if (ev.value != 1) continue;
            char ch = static_cast<char>(ev.ascii);
            if ((ev.mods & abi::kModCtrl) && ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 1);
            else if ((ev.mods & abi::kModCtrl) && ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 1);
            if (ch != 0) {
                buf[7u + n++] = ch;
            } else {
                switch (ev.code) {
                    case 0x48u: emit("\x1b[A", 3); break; // Up
                    case 0x50u: emit("\x1b[B", 3); break; // Down
                    case 0x4Du: emit("\x1b[C", 3); break; // Right
                    case 0x4Bu: emit("\x1b[D", 3); break; // Left
                    case 0x47u: emit("\x1b[H", 3); break; // Home
                    case 0x4Fu: emit("\x1b[F", 3); break; // End
                    case 0x53u: emit("\x1b[3~", 4); break; // Delete
                    default: break;
                }
            }
        }
        if (n > 0 && consctl_fd >= 0) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(consctl_fd),
                                                     reinterpret_cast<uintptr_t>(buf), 7u + n, 0, 106));
        }
    };
    for (;;) {
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 104);
        if (hw_poll) {
            if (drv->event) {
                recv.op_flags |= abi::kIpcRecvWakeFutex;
                recv.aux[2] = reinterpret_cast<uintptr_t>(drv->event);
                recv.offset = drv->arm(drv);
            }
            drv->poll_hw(drv, ring, sink);
            forward_to_cons();
            if (drv->poll_ms) { // the driver sees by itself which interrupts arrive
                recv.op_flags |= abi::kIpcRecvTimeout;
                recv.aux[1] = drv->poll_ms;
            } else {
                recv.op_flags |= abi::kIpcRecvWakeIrq;
                recv.aux[0] = abi::kIrqAny;
            }
        }
        if (gp && gp->poll) {
            gp->poll(gp, sink);
            if (!(recv.op_flags & abi::kIpcRecvTimeout) || recv.aux[1] > 20u) {
                recv.op_flags |= abi::kIpcRecvTimeout;
                recv.aux[1] = 20u;
            }
        }
        polled.update(ring, events_of);
        const int32_t r = usr::ipc_recv(ring, recv);
        if (r <= 0) continue;
        if (hw_poll) {
            drv->poll_hw(drv, ring, sink);
            forward_to_cons();
        }

        const int32_t ep = static_cast<int32_t>(usr::msg_endpoint(msg));
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kPoll)) {
            polled.add(ring, msg, events_of(usr::msg_endpoint(msg), msg.fid));
            continue;
        }
        const bool input = ep == ep_kbd || ep == ep_mouse;
        auto& queue = ep == ep_kbd ? state.kbd : state.mouse;
        if (input && msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            // The kernel sends this notification on the last reference, also on exit.
            polled.closed(msg);
            readers.close(msg.fid);
            if (ep == ep_kbd && kbd_clients > 0) --kbd_clients;
            if (queue.owner == msg.fid) {
                queue.owner = 0;
                queue.head = queue.tail; // Do not deliver leftover input to the terminal.
            }
            continue;
        }
        int32_t reply_code = 0;
        if (input && msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            const bool exclusive = (msg.file_offset & abi::kOpenExclusive) != 0;
            if (exclusive && queue.owner) {
                reply_code = abi::kErrBusy;
            } else if (const int32_t slot = readers.free_slot(); slot >= 0) {
                readers[slot].used = true;
                reply_code = slot + 1;
                if (exclusive) queue.owner = static_cast<uint32_t>(reply_code);
                if (ep == ep_kbd) ++kbd_clients;
            } else {
                reply_code = abi::kErrNoMem;
            }
            polled.update(ring, events_of);
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0,
                                               static_cast<uint32_t>(reply_code), 105));
            continue;
        }
        char* shm = nullptr;
        char* buf = nullptr;
        if (msg.shm_id != 0) {
            shm = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
            if (!shm) {
                usr::ring_call(ring, usr::make_sqe(
                    abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(abi::kErrInval), 105));
                continue;
            }
            buf = shm + msg.shm_offset;
        } else {
            if (msg.len > sizeof(msg.data)) msg.len = sizeof(msg.data);
            buf = msg.data;
        }

        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg.shm_id == 0 || !shm) {
                reply_code = abi::kErrInval;
            } else if (ep == ep_kbd && msg.file_offset == abi::kKbdHeldKeyOffset) {
                if (state.kbd.readable(msg.fid) && state.held_key.type && msg.len >= sizeof(state.held_key)) {
                    __builtin_memcpy(buf, &state.held_key, sizeof(state.held_key));
                    reply_code = sizeof(state.held_key);
                }
            } else if (input && buf) {
                const size_t n = queue.readable(msg.fid) ? queue.pop_bytes(buf, msg.len) : 0;
                if (n == 0) {
                    for (size_t i = 0; i < msg.len; ++i) buf[i] = 0;
                }
                reply_code = static_cast<int32_t>(n);
            } else if (ep == ep_js && gp && buf) {
                if (gp->poll) gp->poll(gp, sink);
                char out[128]{};
                size_t p = usr::append_str(out, 0, "drv=");
                p = usr::append_str(out, p, gp->name ? gp->name : "gameport");
                p = usr::append_str(out, p, " io=0x");
                p = append_hex(out, p, gp->io_port);
                p = usr::append_str(out, p, " btn=0x");
                p = append_hex(out, p, gp->buttons);
                p = usr::append_str(out, p, " x1=");
                p = usr::append_uint(out, p, gp->axes[0]);
                p = usr::append_str(out, p, " y1=");
                p = usr::append_uint(out, p, gp->axes[1]);
                p = usr::append_str(out, p, " x2=");
                p = usr::append_uint(out, p, gp->axes[2]);
                p = usr::append_str(out, p, " y2=");
                p = usr::append_uint(out, p, gp->axes[3]);
                p = usr::append_str(out, p, "\n");
                reply_code = static_cast<int32_t>(usr::read_slice(out, p, msg.file_offset, buf, msg.len));
            } else if (ep == ep_ctl && buf) {
                char out[640]{};
                size_t p = usr::append_str(out, 0, "drv=");
                p = usr::append_str(out, p, (drv && drv->name) ? drv->name : "none");
                p = usr::append_str(out, p, " hw=");
                p = usr::append_uint(out, p, (drv && drv->hw_present) ? 1u : 0u);
                p = usr::append_str(out, p, " kbd_q=");
                p = usr::append_uint(out, p, static_cast<uint32_t>(state.kbd.count()));
                p = usr::append_str(out, p, " mouse_q=");
                p = usr::append_uint(out, p, static_cast<uint32_t>(state.mouse.count()));
                if (drv && drv->ps2_aux) {
                    p = usr::append_str(out, p, " aux_ack=");
                    p = usr::append_uint(out, p, drv->ps2_aux->ack);
                    p = usr::append_str(out, p, " aux_packets=");
                    p = usr::append_uint(out, p, drv->ps2_aux->packets);
                    p = usr::append_str(out, p, " aux_stream_ack=");
                    p = usr::append_uint(out, p, drv->ps2_aux->stream_ack);
                    p = usr::append_str(out, p, " aux_bytes=");
                    p = usr::append_uint(out, p, drv->ps2_aux->bytes);
                    p = usr::append_str(out, p, " aux_errors=");
                    p = usr::append_uint(out, p, drv->ps2_aux->errors);
                    p = usr::append_str(out, p, " aux_unsynced=");
                    p = usr::append_uint(out, p, drv->ps2_aux->unsynced);
                    p = usr::append_str(out, p, " aux_moves=");
                    p = usr::append_uint(out, p, drv->ps2_aux->moves);
                    const auto& syn = drv->ps2_aux->syn;
                    if (syn.state) {
                        auto hex = [&](const char* key, uint32_t value) {
                            p = usr::append_str(out, p, key);
                            for (int i = 20; i >= 0; i -= 4) out[p++] = "0123456789abcdef"[(value >> i) & 15u];
                        };
                        p = usr::append_str(out, p, "\nsyn=");
                        p = usr::append_str(out, p, syn.state);
                        p = usr::append_str(out, p, syn.restored ? " restored=1" : " restored=0");
                        hex(" id=", syn.id);
                        if (syn.valid) {
                            hex(" caps=", syn.caps);
                            p = usr::append_str(out, p, syn.multifinger() ? " multifinger=1" : " multifinger=0");
                        }
                        if (syn.has_ext) {
                            hex(" ext0c=", syn.ext);
                            p = usr::append_str(out, p, syn.advanced() ? " agm=1" : " agm=0");
                            p = usr::append_str(out, p, syn.image_sensor() ? " image_sensor=1" : " image_sensor=0");
                        }
                    }
                    const auto& t = drv->ps2_aux->trial;
                    if (t.started || t.pending || t.saved_valid) {
                        p = usr::append_str(out, p, "\nsyntest=");
                        p = usr::append_str(out, p, t.active ? "active" : t.pending ? "restore_failed" :
                                                    t.started ? "done" : "setup_failed");
                        auto count = [&](const char* name, uint32_t value) {
                            p = usr::append_str(out, p, name);
                            p = usr::append_uint(out, p, value);
                        };
                        count(" single=", t.single);
                        count(" two=", t.two);
                        count(" three_plus=", t.three_plus);
                        count(" agm_secondary=", t.secondary);
                        count(" agm_two=", t.contact2);
                        count(" agm_three=", t.contact3);
                        count(" bad=", t.bad);
                    }
                }
                reply_code = static_cast<int32_t>(usr::read_slice(out, p, msg.file_offset, buf, msg.len));
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            if (ep == ep_ctl && buf && msg.len > 0) {
                // Commands: "sc <hex> ..." (inject PS/2 Set-1 scancodes)
                //           "ms <b0> <b1> <b2>" (inject 3-byte PS/2 mouse packet)
                //           "synprobe" (query capabilities once, cache in hidctl)
                //           "syntest" (15 seconds of counts), "synstop" (restore now)
                auto cmd = [&](const char* name) {
                    const size_t len = usr::cstr_len(name);
                    return (msg.len == len || (msg.len == len + 1 && buf[len] == '\n')) &&
                           starts_with(buf, msg.len, name);
                };
                if (drv && drv->ps2_aux && (cmd("synprobe") || cmd("syntest") || cmd("synstop"))) {
                    const int32_t rc = cmd("synprobe") ? hid::probe_synaptics(sink) :
                                       hid::syn_trial(ring, sink, cmd("synstop"));
                    reply_code = rc < 0 ? rc : static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "sc ") && drv && drv->feed_scancode) {
                    size_t pos = 3;
                    while (pos < msg.len) {
                        while (pos < msg.len && buf[pos] == ' ') ++pos;
                        if (pos >= msg.len || buf[pos] == '\n') break;
                        uint8_t sc = 0;
                        if (!parse_hex_byte(buf, msg.len, &pos, &sc)) break;
                        drv->feed_scancode(drv, sc, sink);
                    }
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "ms ") && drv && drv->feed_mouse_byte) {
                    size_t pos = 3;
                    for (int k = 0; k < 3 && pos < msg.len; ++k) {
                        uint8_t b = 0;
                        if (!parse_hex_byte(buf, msg.len, &pos, &b)) break;
                        drv->feed_mouse_byte(drv, b, sink);
                    }
                    reply_code = static_cast<int32_t>(msg.len);
                } else {
                    reply_code = abi::kErrInval;
                }
            } else {
                reply_code = abi::kErrInval;
            }
        }

        if (gp && gp->poll) {
            gp->poll(gp, sink);
            if (!(recv.op_flags & abi::kIpcRecvTimeout) || recv.aux[1] > 20u) {
                recv.op_flags |= abi::kIpcRecvTimeout;
                recv.aux[1] = 20u;
            }
        }
        polled.update(ring, events_of);
        usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_code), 105));
    }
}
