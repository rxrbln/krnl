// A sound card: its hardware streams, and the streams of programs that play on them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/mem.h"
#include "snd-srv/output.h"
#include "snd-srv/stream.h"

namespace snd {

// Notes of /dev/snd/seq and the beep, one after the other
class Tones final : public Source {
public:
    bool add(uint32_t hz, uint32_t ms) { return _notes.push({hz, ms}); }

    bool begin(uint32_t rate, uint32_t channels) override { return _rate = rate, _channels = channels, playing = true; }
    bool mix(int32_t* sum, size_t frames, uint32_t gain) override;

private:
    struct Note {
        uint32_t hz, ms;
    };
    usr::Vec<Note> _notes{};
    uint32_t _rate = 0, _channels = 0;
    uint64_t _at = 0; // frames of the first note
};

class Card {
public:
    bool init(SndDev* drv, uint32_t index);

    // Playback. A stream has a hardware stream for itself as long as there are enough; only then the last one is shared by mixing.
    Stream* open(uint32_t client);
    Stream* find(uint32_t id) const;
    void close(Stream& s);
    int32_t start(abi::IoRing& ring, Stream& s);
    bool mix_in(abi::IoRing& ring, Source& s);
    void leave(const Source& s);
    bool beep(abi::IoRing& ring, uint32_t hz, uint32_t ms);
    uint32_t tick(abi::IoRing& ring, usr::ShmVaMap& shm, uint64_t now); // returns the ms until it wants to be called again, 0: at the next request

    size_t status(char* out, size_t room) const;
    size_t dsp_status(char* out, size_t room) const;
    int32_t control(abi::IoRing& ring, const char* p, size_t n, bool root, uint32_t client_pid);
    int32_t capture(abi::IoRing& ring, const abi::IpcMsg& msg, char* buf); // a read without samples is answered by tick()
    void suspend(abi::IoRing& ring, bool runtime = false);
    void resume(abi::IoRing& ring);
    void wake(abi::IoRing& ring);
    int32_t check_resume(abi::IoRing& ring) const;
    bool suspended() const { return _suspended; }
    MasterDsp& dsp() { return _dsp; }
    const MasterDsp& dsp() const { return _dsp; }

    SndDev* drv = nullptr;

private:
    uint32_t gain() const { return _mute ? 0u : drv->set_volume ? 100u : _volume; }
    bool needs_mixer(const Stream& s) const;
    Output* free_output() const;
    Output* mixer(abi::IoRing& ring, uint32_t rate); // the output that mixes, which another one may have to become
    void fail(abi::IoRing& ring, Output& o);
    void unshare_volume(abi::IoRing& ring);
    void set_volume(uint32_t v);

    uint32_t _index = 0, _last_id = 0;
    usr::Vec<Output*> _outputs{};
    usr::Vec<Stream*> _streams{};
    Tones _tones{};
    MasterDsp _dsp{};
    uint32_t _volume = 80;
    bool _mute = false, _capture_open = false;
    struct Reading { // a read that waits for samples
        bool pending = false;
        uint32_t request = 0, shm_id = 0, offset = 0, bytes = 0;
        uint64_t since_us = 0;
    } _reading;
    void answer_reading(abi::IoRing& ring, int32_t status);
    uint64_t _frames = 0, _recorded = 0, _poll_due_us = 0;
    uint32_t _poll_ms = 0;
    bool _resume_ok = false;
    bool _suspended = false, _pm_unsupported = false;
    uint64_t _idle_since_us = 0;
};

} // namespace snd
