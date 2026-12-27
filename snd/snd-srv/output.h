// A playback stream of the hardware: it reads the ring of a program, or that of the mixer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/pcm_position.h"
#include "snd-srv/dsp.h"
#include "snd-srv/pushed.h"
#include "snd-srv/ring_mem.h"
#include "snd-srv/source.h"

namespace snd {

class Stream;

class Output {
public:
    void init(SndDev* drv, uint32_t index, MasterDsp* dsp = nullptr) { _drv = drv, _index = index, _dsp = dsp; }

    bool free() const { return !_running; }
    Stream* direct() const { return _direct; }
    bool mixes() const { return _running && !_direct; }
    bool mixes(const Source& s) const;

    bool play(abi::IoRing& ring, Stream& s);                     // from the program's own ring, if the hardware can
    bool start_mix(abi::IoRing& ring, uint32_t rate);            // at that rate, or another one it has
    bool join(Source& s);                                        // the mix, which starts with the next follow()
    void leave(const Source& s);
    Stream* stop(abi::IoRing& ring);                             // returns whose ring it was
    void follow(abi::IoRing& ring, uint64_t now, uint32_t gain); // to be called every kTickMs
    bool failed() const { return _failed; }
    uint32_t underruns = 0;

    static constexpr uint32_t kTickMs = 10, kLeadMs = 2 * kTickMs; // kLeadMs: from a position to where it is safe to write

private:
    static constexpr uint32_t kAheadMs = 40, kTailMs = 30, kStalledMs = 1000;

    bool open(abi::IoRing& ring, const PcmFormat& f, const RingMem& mem, const RingSize& size, uint32_t at);
    uint32_t advance(abi::IoRing& ring, uint64_t now, int32_t ready); // returns the bytes read since the last call
    bool is_dry(uint64_t now, int32_t queued) const; // nothing is left to play, in the driver, too
    void fill(uint32_t gain);
    void follow_mix(abi::IoRing& ring, uint64_t now, uint32_t gain);

    SndDev* _drv = nullptr;
    MasterDsp* _dsp = nullptr;
    uint32_t _index = 0;
    Pushed _pushed{};
    Stream* _direct = nullptr;
    bool _running = false, _started = false, _failed = false;
    bool _idle = true; // nothing that a source had has been taken yet
    PcmFormat _format{};
    uint8_t* _data = nullptr;
    RingSize _size{};
    uint32_t _offset = 0, _skip = 0; // _skip: silence before the first sample
    uint64_t _moved_us = 0, _dry_us = 0;

    RingMem _mem{}; // of the mixer
    uint32_t _played = 0, _written = 0;
    usr::Vec<Source*> _sources{};
    usr::Vec<int32_t> _sum{};
};

} // namespace snd
