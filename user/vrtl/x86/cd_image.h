// vrtl: shared DOS and Windows ISO-9660 and Red Book media
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "sync.h"

#include <stddef.h>
#include <string>
#include <vector>

namespace vrtl {

struct CueTrack {
    uint8_t number = 1;
    bool audio = false;
    uint32_t start_lba = 0, length_lba = 0;
    uint64_t byte_offset = 0;
    int fd = -1;
    uint32_t sector_size = 2048; // 2048 (ISO) or 2352 (raw BIN/CD-DA)
    uint32_t data_offset = 0;    // 0 (ISO) or 16 (MODE1/2352)
};

struct CdImage {
    CdImage() = default;
    ~CdImage() { reset(); }
    CdImage(const CdImage&) = delete;
    CdImage& operator=(const CdImage&) = delete;

    int iso_fd = -1;
    uint32_t iso_root_lba = 0, iso_root_size = 0, iso_sector_size = 2048;
    uint64_t iso_data_offset = 0;
    std::vector<CueTrack> tracks;

    struct Entry {
        std::string name;
        uint32_t lba = 0, size = 0;
        bool dir = false;
    };
    void reset();
    bool mount(const char* path);
    bool read_sector(uint32_t lba, uint8_t* out2048) const;
    bool lookup(const std::string& canon, Entry& out) const;
    bool list(const Entry& directory, std::vector<Entry>& result) const;
    int open_file(const Entry& file) const;
    bool read_file(const Entry& file, std::vector<uint8_t>& data) const;

private:
    std::vector<int> extra_fds;
    bool parse_cue(const char* path);
    template<class Consumer> bool read_extent(const Entry& file, Consumer consume) const;
};

class CdAudio {
public:
    void play(const CdImage& disc, uint32_t start_lba, uint32_t end_lba);
    void pause();
    bool resume();
    void stop();
    bool playing() const { return __atomic_load_n(&_state, __ATOMIC_ACQUIRE) == kPlaying; }
    bool paused() const { return __atomic_load_n(&_state, __ATOMIC_ACQUIRE) == kPaused; }
    uint32_t position() const { Guard g(_mutex); return static_cast<uint32_t>(_pos / 588u); }
    uint32_t end_lba() const { Guard g(_mutex); return static_cast<uint32_t>(_end / 588u); }
    void mix(int32_t* stereo_accum, size_t frames, uint32_t rate);

private:
    enum : int { kStopped, kPlaying, kPaused };
    mutable Mutex _mutex;
    int _state = kStopped;
    const CdImage* _disc = nullptr;
    uint64_t _pos = 0, _end = 0, _frac = 0;
    uint32_t _cache_lba = ~0u;
    int16_t _pcm[588 * 2]{};
};

} // namespace vrtl
