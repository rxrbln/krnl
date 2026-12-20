// ALSA-style multi-card audio server (/dev/snd/pcmC*D0p, controlC*, seq)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/audio.h"
#include "common/ring_client.h"
#include "drivers/snd_drv.h"
#include "snd-srv/convert.h"

namespace {

usr::ShmVaMap g_shm;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off = 0, uint32_t len = 0) {
    if (off > 4096u || len > 4096u - off) return nullptr;
    return g_shm.map(ring, shm_id);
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

uint32_t parse_dec(const char* s, size_t len, size_t& pos) {
    while (pos < len && s[pos] == ' ') ++pos;
    uint32_t v = 0;
    while (pos < len && s[pos] >= '0' && s[pos] <= '9') {
        v = v * 10u + static_cast<uint32_t>(s[pos] - '0');
        ++pos;
    }
    return v;
}

struct CardState {
    snd::SndDev* drv = nullptr;
    int32_t      ep_pcm = -1;
    int32_t      ep_cap = -1;
    bool         capture_open = false;
    int32_t      ep_ctl = -1;
    uint8_t      volume = 80;
    uint8_t      mute = 0;
    snd::PcmFormat format{}; // what programs write
    snd::PcmConvert convert{};
    usr::Vec<uint8_t> converted{};
    uint64_t     frames_played = 0;
    uint64_t     frames_recorded = 0;

    snd::PcmFormat hw_format() const { return {drv->sample_rate, drv->channels, drv->bits}; }
    void apply_format(abi::IoRing& ring) {
        if (drv->set_rate) (void)drv->set_rate(drv, ring, format.rate);
        convert.set(format, hw_format());
    }
};

// Some drivers wait for room, others take what fits
bool write_hw(snd::SndDev* drv, abi::IoRing& ring, const uint8_t* p, size_t n) {
    for (uint32_t waits = 0; n;) {
        const int32_t r = drv->write_pcm(drv, ring, p, n);
        if (r < 0 || (r == 0 && ++waits > 500u)) return false;
        if (r == 0) usr::sleep_ms(ring, 2);
        else p += r, n -= static_cast<size_t>(r), waits = 0;
    }
    return true;
}

int32_t write_pcm(CardState& c, abi::IoRing& ring, const uint8_t* data, uint32_t bytes) {
    const uint32_t gain = c.mute ? 0u : c.drv->set_volume ? 100u : c.volume;
    bool ok = false;
    if (gain == 100u && c.convert.same() && bytes % c.format.frame() == 0) {
        ok = write_hw(c.drv, ring, data, bytes);
    } else {
        c.converted.clear();
        ok = c.convert.run(data, bytes, gain, c.converted) && write_hw(c.drv, ring, c.converted.data(), c.converted.size());
    }
    if (!ok) return abi::kErrIo;
    c.frames_played += bytes / c.format.frame();
    return static_cast<int32_t>(bytes);
}

void play_synth_tone(CardState& c, abi::IoRing& ring, uint32_t freq_hz, uint32_t dur_ms) {
    if (freq_hz < 20u) freq_hz = 440u;
    if (freq_hz > 24000u) freq_hz = 24000u;
    if (dur_ms == 0u) dur_ms = 20u;
    if (dur_ms > 2000u) dur_ms = 2000u;
    const snd::PcmFormat hw = c.hw_format(), tone{hw.rate, 1, 16};
    const uint32_t total = tone.rate * dur_ms / 1000u, half = tone.rate / (freq_hz * 2u) ? tone.rate / (freq_hz * 2u) : 1u;
    snd::PcmConvert convert;
    convert.set(tone, hw);
    usr::Vec<uint8_t> out;
    for (uint32_t i = 0; i < total; ++i) {
        const uint16_t s = static_cast<uint16_t>(i / half & 1u ? 10000 : -10000);
        const uint8_t le[2] = {static_cast<uint8_t>(s), static_cast<uint8_t>(s >> 8)};
        if (!convert.run(le, 2, c.mute ? 0u : c.drv->set_volume ? 100u : c.volume, out)) return;
    }
    if (write_hw(c.drv, ring, out.data(), out.size())) c.frames_played += total;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    snd::SndDev* probed[snd::kMaxSndCards]{};
    const size_t card_count = snd::probe_all_snd(ring, probed, snd::kMaxSndCards);
    snd::Opl3Dev* opl3 = snd::probe_opl3_isa(ring);
    snd::MidiDev* midi = snd::probe_mpu401_isa(ring);
    if (card_count == 0 && !opl3 && !midi) {
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    CardState cards[snd::kMaxSndCards]{};
    // Register /dev/snd/pcmC<N>D0p endpoints first so queued PCM writes drain before control/seq reads.
    for (size_t i = 0; i < card_count; ++i) {
        cards[i].drv = probed[i];
        cards[i].volume = probed[i]->volume;
        cards[i].apply_format(ring);
        char pcm_path[32] = "/dev/snd/pcmC0D0p";
        pcm_path[13] = static_cast<char>('0' + i);
        cards[i].ep_pcm = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(pcm_path), 17, 0,
            static_cast<uint64_t>(240 + i)));
        if (probed[i]->read_pcm) {
            char cap_path[32] = "/dev/snd/pcmC0D0c";
            cap_path[13] = static_cast<char>('0' + i);
            cards[i].ep_cap = usr::ring_call(ring, usr::make_sqe(
                abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(cap_path), 17, probed[i]->stop_capture ? abi::kServeOpenNotify : 0u,
                static_cast<uint64_t>(260 + i)));
        }
    }
    for (size_t i = 0; i < card_count; ++i) {
        char ctl_path[32] = "/dev/snd/controlC0";
        ctl_path[17] = static_cast<char>('0' + i);
        cards[i].ep_ctl = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(ctl_path), 18, 0,
            static_cast<uint64_t>(248 + i)));
    }
    static constexpr char kSeqPath[] = "/dev/snd/seq";
    const int32_t ep_seq = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kSeqPath), sizeof(kSeqPath) - 1, 0, 255));
    int32_t ep_opl3 = -1;
    if (opl3) {
        static constexpr char kOpl3Path[] = "/dev/snd/opl3";
        ep_opl3 = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kOpl3Path), sizeof(kOpl3Path) - 1, 0, 258));
    }
    int32_t ep_midi = -1;
    if (midi) {
        static constexpr char kMidiPath[] = "/dev/snd/midi";
        ep_midi = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kMidiPath), sizeof(kMidiPath) - 1, 0, 259));
    }

    size_t seq_card = 0;
    uint32_t seq_events = 0;

    abi::IpcMsg msg{};
    for (;;) {
        uint32_t wait_ms = 0;
        for (size_t i = 0; i < card_count; ++i) {
            const uint32_t ms = cards[i].drv->poll ? cards[i].drv->poll(cards[i].drv, ring) : 0u;
            if (ms && (!wait_ms || ms < wait_ms)) wait_ms = ms;
        }
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 256);
        if (wait_ms) recv.op_flags = abi::kIpcRecvTimeout, recv.aux[1] = wait_ms;
        const int32_t r = usr::ipc_recv(ring, recv);
        if (r <= 0) continue;

        const int32_t ep = static_cast<int32_t>(msg.reserved);
        int32_t reply_code = 0;
        char* shm = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
        char* buf = shm ? (shm + msg.shm_offset) : nullptr;

        int32_t pcm_idx = -1;
        int32_t cap_idx = -1;
        int32_t ctl_idx = -1;
        for (size_t i = 0; i < card_count; ++i) {
            if (ep == cards[i].ep_pcm) { pcm_idx = static_cast<int32_t>(i); break; }
            if (ep == cards[i].ep_cap) { cap_idx = static_cast<int32_t>(i); break; }
            if (ep == cards[i].ep_ctl) { ctl_idx = static_cast<int32_t>(i); break; }
        }

        if (cap_idx >= 0 && cards[cap_idx].drv->stop_capture) {
            auto* capture = &cards[cap_idx];
            auto* drv = capture->drv;
            const auto op = static_cast<abi::OpCode>(msg.op);
            if (op == abi::OpCode::kClose) {
                drv->stop_capture(drv, ring);
                capture->capture_open = false;
                continue;
            }
            if (msg.client_uid != 0) reply_code = abi::kErrPerm;
            else if (op == abi::OpCode::kOpen) {
                if (msg.file_offset & abi::kOpenWrite) reply_code = abi::kErrInval;
                else if (capture->capture_open) reply_code = abi::kErrBusy;
                else capture->capture_open = true, reply_code = 1;
            } else if (op == abi::OpCode::kRead && buf && capture->capture_open && msg.fid == 1) {
                reply_code = drv->read_pcm(drv, ring, buf, msg.len);
                if (reply_code > 0) capture->frames_recorded += reply_code / 4;
            } else reply_code = abi::kErrInval;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (cap_idx >= 0 && buf && msg.len > 0) {
                CardState& c = cards[cap_idx];
                int32_t got = 0;
                for (uint32_t tries = 0; tries < 25u; ++tries) {
                    got = c.drv->read_pcm(c.drv, ring, buf, msg.len);
                    if (got != 0) break;
                    usr::sleep_ms(ring, 2);
                }
                if (got > 0) {
                    const uint32_t frame = c.hw_format().frame();
                    if (frame) c.frames_recorded += static_cast<uint32_t>(got) / frame;
                }
                reply_code = got;
            } else if (ctl_idx >= 0 && buf) {
                const CardState& c = cards[ctl_idx];
                char out[512]{};
                size_t p = 0;
                p = usr::append_str(out, p, "card=");
                p = usr::append_uint(out, p, static_cast<uint32_t>(ctl_idx));
                p = usr::append_str(out, p, " drv=");
                p = usr::append_str(out, p, (c.drv && c.drv->name) ? c.drv->name : "unknown");
                p = usr::append_str(out, p, " hw=");
                p = usr::append_uint(out, p, (c.drv && c.drv->hw_present) ? 1u : 0u);
                p = usr::append_str(out, p, " rate=");
                p = usr::append_uint(out, p, c.format.rate);
                p = usr::append_str(out, p, " ch=");
                p = usr::append_uint(out, p, c.format.channels);
                p = usr::append_str(out, p, " bits=");
                p = usr::append_uint(out, p, c.format.bits);
                p = usr::append_str(out, p, " vol=");
                p = usr::append_uint(out, p, c.volume);
                p = usr::append_str(out, p, " mute=");
                p = usr::append_uint(out, p, c.mute);
                p = usr::append_str(out, p, " hw_rate=");
                p = usr::append_uint(out, p, c.drv->sample_rate);
                p = usr::append_str(out, p, " underruns=");
                p = usr::append_uint(out, p, c.drv->underruns);
                p = usr::append_str(out, p, " frames=");
                p = usr::append_uint(out, p, static_cast<uint32_t>(c.frames_played));
                p = usr::append_str(out, p, " cap=");
                p = usr::append_uint(out, p, (c.drv && c.drv->read_pcm) ? 1u : 0u);
                if (c.drv && c.drv->read_pcm) {
                    p = usr::append_str(out, p, " rec_frames=");
                    p = usr::append_uint(out, p, static_cast<uint32_t>(c.frames_recorded));
                }
                p = usr::append_str(out, p, "\n");
                if (!c.drv->inputs.empty()) {
                    p = usr::append_str(out, p, "capture=48000/2/16 input=");
                    p = usr::append_uint(out, p, c.drv->input);
                    p = usr::append_str(out, p, " boost_db=");
                    p = usr::append_uint(out, p, c.drv->boost_db);
                    for (size_t i = 0; i < c.drv->inputs.size() && p + 32 < sizeof(out); ++i) {
                        const auto& src = c.drv->inputs[i];
                        p = usr::append_str(out, p, "\n");
                        p = usr::append_uint(out, p, i);
                        p = usr::append_str(out, p, src.mic ? " mic" : " line");
                        if (src.location == 1 || src.location == 2)
                            p = usr::append_str(out, p, src.location == 1 ? " rear" : " front");
                        p = usr::append_str(out, p, " pin=");
                        p = usr::append_uint(out, p, src.pin);
                    }
                    p = usr::append_str(out, p, "\n");
                }
                reply_code = static_cast<int32_t>(usr::read_slice(out, p, msg.file_offset, buf, msg.len));
            } else if (ep == ep_opl3 && opl3 && buf) {
                char out[128]{};
                size_t p = 0;
                p = usr::append_str(out, p, "chip=");
                p = usr::append_str(out, p, opl3->name);
                p = usr::append_str(out, p, " io=0x");
                p = append_hex(out, p, opl3->io_base);
                p = usr::append_str(out, p, " ch=");
                p = usr::append_uint(out, p, opl3->channels);
                p = usr::append_str(out, p, "\n");
                reply_code = static_cast<int32_t>(usr::read_slice(out, p, msg.file_offset, buf, msg.len));
            } else if (ep == ep_midi && midi && midi->read && buf) {
                reply_code = midi->read(midi, reinterpret_cast<uint8_t*>(buf), msg.len);
            } else if (ep == ep_seq && buf) {
                char out[128]{};
                size_t p = 0;
                p = usr::append_str(out, p, "cards=");
                p = usr::append_uint(out, p, static_cast<uint32_t>(card_count));
                p = usr::append_str(out, p, " active_card=");
                p = usr::append_uint(out, p, static_cast<uint32_t>(seq_card));
                p = usr::append_str(out, p, " events=");
                p = usr::append_uint(out, p, seq_events);
                p = usr::append_str(out, p, "\n");
                reply_code = static_cast<int32_t>(usr::read_slice(out, p, msg.file_offset, buf, msg.len));
            } else {
                reply_code = abi::kErrInval;
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            if (ctl_idx >= 0 && !msg.shm_id && msg.len <= sizeof(msg.data)) buf = msg.data;
            if (pcm_idx >= 0 && buf && msg.len > 0) {
                reply_code = write_pcm(cards[pcm_idx], ring, reinterpret_cast<const uint8_t*>(buf), msg.len);
            } else if (ctl_idx >= 0 && buf && msg.len > 0) {
                CardState& c = cards[ctl_idx];
                if (starts_with(buf, msg.len, "input ") || starts_with(buf, msg.len, "boost ")) {
                    const bool boost = buf[0] == 'b';
                    size_t pos = 6;
                    const uint32_t value = parse_dec(buf, msg.len, pos);
                    if (msg.client_uid) reply_code = abi::kErrPerm;
                    else if (c.capture_open) reply_code = abi::kErrBusy;
                    else if (c.drv->inputs.empty() || pos == 6 || pos > 9 || buf[6] == ' ' ||
                             (pos != msg.len && !(pos + 1 == msg.len && buf[pos] == '\n')) ||
                             (boost ? value > 30 : value >= c.drv->inputs.size())) reply_code = abi::kErrInval;
                    else {
                        (boost ? c.drv->boost_db : c.drv->input) = static_cast<uint8_t>(value);
                        reply_code = static_cast<int32_t>(msg.len);
                    }
                } else if (starts_with(buf, msg.len, "beep")) {
                    play_synth_tone(c, ring, 440u, 40u);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "vol ")) {
                    size_t pos = 4;
                    const uint32_t v = parse_dec(buf, msg.len, pos);
                    c.volume = static_cast<uint8_t>(v > 100u ? 100u : v);
                    if (c.drv && c.drv->set_volume) c.drv->set_volume(c.drv, c.volume);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "mute ")) {
                    size_t pos = 5;
                    c.mute = parse_dec(buf, msg.len, pos) ? 1u : 0u;
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "rate ")) {
                    size_t pos = 5;
                    const uint32_t rate = parse_dec(buf, msg.len, pos);
                    if (rate >= 4000u && rate <= 192000u) {
                        c.format.rate = rate, c.apply_format(ring);
                        reply_code = static_cast<int32_t>(msg.len);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else if (starts_with(buf, msg.len, "channels ")) {
                    size_t pos = 9;
                    const uint32_t n = parse_dec(buf, msg.len, pos);
                    if (n >= 1u && n <= 32u) {
                        c.format.channels = n, c.apply_format(ring);
                        reply_code = static_cast<int32_t>(msg.len);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else if (starts_with(buf, msg.len, "bits ")) {
                    size_t pos = 5;
                    const uint32_t n = parse_dec(buf, msg.len, pos);
                    if (n == 8u || n == 16u || n == 24u || n == 32u) {
                        c.format.bits = n, c.apply_format(ring);
                        reply_code = static_cast<int32_t>(msg.len);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else {
                    reply_code = abi::kErrInval;
                }
            } else if (ep == ep_opl3 && opl3 && buf && msg.len > 0) {
                if (starts_with(buf, msg.len, "reset")) {
                    if (opl3->reset) opl3->reset(opl3);
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "reg ") && opl3->write_reg) {
                    size_t pos = 4;
                    const uint32_t bank = parse_dec(buf, msg.len, pos);
                    const uint32_t reg  = parse_dec(buf, msg.len, pos);
                    const uint32_t val  = parse_dec(buf, msg.len, pos);
                    opl3->write_reg(opl3, static_cast<uint8_t>(bank & 1u),
                                    static_cast<uint8_t>(reg & 0xFFu),
                                    static_cast<uint8_t>(val & 0xFFu));
                    reply_code = static_cast<int32_t>(msg.len);
                } else if (starts_with(buf, msg.len, "note ") && opl3->note) {
                    size_t pos = 5;
                    const uint32_t ch   = parse_dec(buf, msg.len, pos);
                    const uint32_t freq = parse_dec(buf, msg.len, pos);
                    const uint32_t on   = parse_dec(buf, msg.len, pos);
                    opl3->note(opl3, static_cast<uint8_t>(ch), freq, on != 0u);
                    reply_code = static_cast<int32_t>(msg.len);
                } else {
                    reply_code = abi::kErrInval;
                }
            } else if (ep == ep_midi && midi && midi->write && buf && msg.len > 0) {
                reply_code = midi->write(midi, reinterpret_cast<const uint8_t*>(buf), msg.len);
            } else if (ep == ep_seq && buf && msg.len > 0) {
                if (starts_with(buf, msg.len, "card ")) {
                    size_t pos = 5;
                    const uint32_t cid = parse_dec(buf, msg.len, pos);
                    if (cid < card_count) {
                        seq_card = cid;
                        reply_code = static_cast<int32_t>(msg.len);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else if (starts_with(buf, msg.len, "note ")) {
                    size_t pos = 5;
                    const uint32_t freq = parse_dec(buf, msg.len, pos);
                    const uint32_t ms = parse_dec(buf, msg.len, pos);
                    play_synth_tone(cards[seq_card], ring, freq, ms ? ms : 20u);
                    ++seq_events;
                    reply_code = static_cast<int32_t>(msg.len);
                } else {
                    reply_code = abi::kErrInval;
                }
            } else {
                reply_code = abi::kErrInval;
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            reply_code = abi::kErrInval;
        }

        usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_code), 257));
    }
}
