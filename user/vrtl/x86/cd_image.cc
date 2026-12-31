// vrtl: ISO-9660 data and CD audio for DOS MSCDEX and Windows MCI
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "cd_image.h"
#include "abi/endian.h"

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/strings.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

void CdImage::reset() {
    if (iso_fd >= 0) close(iso_fd);
    for (int fd : extra_fds) close(fd);
    extra_fds.clear();
    tracks.clear();
    iso_fd = -1;
    iso_root_lba = iso_root_size = 0;
    iso_sector_size = 2048;
    iso_data_offset = 0;
}

bool CdImage::read_sector(uint32_t lba, uint8_t* out2048) const {
    if (iso_fd < 0) return false;
    const off_t off = static_cast<off_t>(lba) * iso_sector_size + iso_data_offset;
    return pread(iso_fd, out2048, 2048, off) == 2048;
}

bool CdImage::mount(const char* path) {
    reset();
    const size_t plen = strlen(path);
    if (plen > 4 && !strcasecmp(path + plen - 4, ".cue")) {
        if (parse_cue(path)) return true;
        reset();
        return false;
    }
    iso_fd = ::open(path, O_RDONLY | O_CLOEXEC);
    struct stat st{};
    uint8_t pvd[2048]{};
    if (iso_fd < 0 || fstat(iso_fd, &st) != 0 || !read_sector(16, pvd) || pvd[0] != 1 || memcmp(pvd + 1, "CD001", 5)) {
        reset();
        return false;
    }
    iso_root_lba = abi::rd_le32(pvd + 158);
    iso_root_size = abi::rd_le32(pvd + 166);
    tracks.push_back({1, false, 0, static_cast<uint32_t>(st.st_size / 2048), 0, iso_fd, 2048, 0});
    return true;
}

bool CdImage::parse_cue(const char* cue_path) {
    FILE* const fp = fopen(cue_path, "r");
    if (!fp) return false;
    std::string dir(cue_path);
    const size_t sl = dir.find_last_of('/');
    const std::string dir_path = sl == std::string::npos ? std::string(".") : (sl == 0 ? std::string("/") : dir.substr(0, sl));
    const int cue_dir_fd = ::open(dir_path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (cue_dir_fd < 0) {
        fclose(fp);
        return false;
    }
#ifdef O_NOFOLLOW
    constexpr int kNoFollow = O_NOFOLLOW;
#else
    constexpr int kNoFollow = 0;
#endif
    auto open_cue_target = [&](const std::string& target) -> int {
        if (target.empty() || target[0] == '/' || target.find('\0') != std::string::npos) return -1;
        int dirfd = cue_dir_fd;
        size_t pos = 0;
        while (pos < target.size()) {
            const size_t slash = target.find('/', pos);
            const std::string comp = slash == std::string::npos ? target.substr(pos) : target.substr(pos, slash - pos);
            if (comp.empty() || comp == "..") {
                if (dirfd != cue_dir_fd) close(dirfd);
                return -1;
            }
            if (slash == std::string::npos) {
                if (comp == ".") {
                    if (dirfd != cue_dir_fd) close(dirfd);
                    return -1;
                }
                const int fd = openat(dirfd, comp.c_str(), O_RDONLY | O_CLOEXEC | kNoFollow);
                if (dirfd != cue_dir_fd) close(dirfd);
                if (fd < 0) return -1;
                struct stat st{};
                if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
                    close(fd);
                    return -1;
                }
                return fd;
            }
            if (comp != ".") {
                const int next = openat(dirfd, comp.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | kNoFollow);
                if (dirfd != cue_dir_fd) close(dirfd);
                if (next < 0) return -1;
                dirfd = next;
            }
            pos = slash + 1u;
        }
        if (dirfd != cue_dir_fd) close(dirfd);
        return -1;
    };

    int cur_fd = -1;
    uint64_t cur_file_size = 0;
    uint32_t cur_lba_base = 0;
    CueTrack cur{};
    bool have_track = false;
    auto flush_track = [&](uint32_t next_lba, bool same_file) {
        if (!have_track) return;
        if (same_file) cur.length_lba = next_lba > cur.start_lba ? next_lba - cur.start_lba : 0u;
        else cur.length_lba = cur_file_size > cur.byte_offset ? static_cast<uint32_t>((cur_file_size - cur.byte_offset) / cur.sector_size) : 0u;
        tracks.push_back(cur);
        have_track = false;
    };

    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        char* p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (!strncasecmp(p, "FILE ", 5)) {
            if (have_track) {
                flush_track(0, false);
                cur_lba_base = tracks.back().start_lba + tracks.back().length_lba;
            } else if (!tracks.empty() && tracks.back().length_lba == 0 && cur_fd >= 0) {
                CueTrack& prev = tracks.back();
                prev.length_lba = cur_file_size > prev.byte_offset ? static_cast<uint32_t>((cur_file_size - prev.byte_offset) / prev.sector_size) : 0u;
                cur_lba_base = prev.start_lba + prev.length_lba;
            }
            p += 5;
            while (*p == ' ' || *p == '\t') ++p;
            std::string fname;
            if (*p == '"') {
                ++p;
                const char* q = strchr(p, '"');
                if (q) fname.assign(p, static_cast<size_t>(q - p));
            } else {
                const char* q = p;
                while (*q && *q != ' ' && *q != '\t' && *q != '\r' && *q != '\n') ++q;
                fname.assign(p, static_cast<size_t>(q - p));
            }
            cur_fd = open_cue_target(fname);
            cur_file_size = 0;
            if (cur_fd >= 0) {
                extra_fds.push_back(cur_fd);
                struct stat st{};
                if (fstat(cur_fd, &st) == 0 && st.st_size > 0) cur_file_size = static_cast<uint64_t>(st.st_size);
            }
        } else if (!strncasecmp(p, "TRACK ", 6)) {
            int tnum = 0;
            char mode[32]{};
            if (sscanf(p + 6, "%d %31s", &tnum, mode) == 2 && cur_fd >= 0) {
                const bool is_audio = !strcasecmp(mode, "AUDIO");
                const uint32_t sec_sz = (!strcasecmp(mode, "MODE1/2048")) ? 2048u : 2352u;
                const uint32_t dat_off = (!strcasecmp(mode, "MODE1/2352")) ? 16u : (!strcasecmp(mode, "MODE2/2352")) ? 24u : 0u;
                CueTrack nt{};
                nt.number = static_cast<uint8_t>(tnum);
                nt.audio = is_audio;
                nt.fd = cur_fd;
                nt.sector_size = sec_sz;
                nt.data_offset = dat_off;
                nt.start_lba = cur_lba_base;
                if (have_track) cur.length_lba = 0; // updated on INDEX 01
                cur = nt;
                have_track = true;
            }
        } else if (!strncasecmp(p, "INDEX 01 ", 9) && have_track) {
            unsigned m = 0, s = 0, f = 0;
            if (sscanf(p + 9, "%u:%u:%u", &m, &s, &f) == 3) {
                const uint32_t rel_lba = (m * 60u + s) * 75u + f;
                const uint32_t abs_lba = cur_lba_base + rel_lba;
                if (!tracks.empty() && tracks.back().fd == cur.fd && tracks.back().length_lba == 0)
                    tracks.back().length_lba = abs_lba > tracks.back().start_lba ? abs_lba - tracks.back().start_lba : 0u;
                cur.start_lba = abs_lba;
                cur.byte_offset = uint64_t{rel_lba} * cur.sector_size;
                tracks.push_back(cur);
                have_track = false;
            }
        }
    }
    fclose(fp);
    close(cue_dir_fd);
    if (have_track) flush_track(0, false);
    if (!tracks.empty() && tracks.back().length_lba == 0) {
        CueTrack& last = tracks.back();
        struct stat st{};
        if (last.fd >= 0 && fstat(last.fd, &st) == 0 && static_cast<uint64_t>(st.st_size) > last.byte_offset)
            last.length_lba = static_cast<uint32_t>((static_cast<uint64_t>(st.st_size) - last.byte_offset) / last.sector_size);
    }
    // Check track 1 for ISO-9660 data
    for (const CueTrack& t : tracks) {
        if (!t.audio && t.fd >= 0) {
            iso_fd = dup(t.fd);
            iso_sector_size = t.sector_size;
            iso_data_offset = t.byte_offset + t.data_offset;
            uint8_t pvd[2048]{};
            if (read_sector(16, pvd) && pvd[0] == 1 && !memcmp(pvd + 1, "CD001", 5)) {
                iso_root_lba = abi::rd_le32(pvd + 158);
                iso_root_size = abi::rd_le32(pvd + 166);
            }
            break;
        }
    }
    return !tracks.empty();
}

bool CdImage::lookup(const std::string& canon, Entry& out) const {
    if (iso_fd < 0 || canon.empty() || canon.front() != '\\') return false;
    out = {"", iso_root_lba, iso_root_size, true};
    std::vector<Entry> entries;
    for (size_t at = 1; at < canon.size();) {
        size_t end = canon.find('\\', at);
        if (end == std::string::npos) end = canon.size();
        const std::string want = canon.substr(at, end - at);
        at = end + 1;
        if (!list(out, entries)) return false;
        bool found = false;
        for (const Entry& e : entries) {
            if (strcasecmp(e.name.c_str(), want.c_str())) continue;
            out = e;
            found = true;
            break;
        }
        if (!found) return false;
    }
    return true;
}

bool CdImage::list(const Entry& directory, std::vector<Entry>& result) const {
    result.clear();
    if (!directory.dir || directory.size > (4u << 20)) return false;
    for (uint32_t s = 0; s * 2048u < directory.size; ++s) {
        uint8_t sec[2048];
        if (!read_sector(directory.lba + s, sec)) return false;
        const size_t remaining = directory.size - s * 2048u;
        const size_t n = remaining < sizeof(sec) ? remaining : sizeof(sec);
        for (size_t off = 0; off < n && sec[off]; off += sec[off]) {
            const uint8_t* rec = sec + off;
            if (rec[0] < 34 || off + rec[0] > n || 33u + rec[32] > rec[0]) return false;
            Entry e;
            if (rec[32] == 1 && rec[33] <= 1) e.name = rec[33] ? ".." : ".";
            else {
                e.name.assign(reinterpret_cast<const char*>(rec + 33), rec[32]);
                if (const size_t semi = e.name.find(';'); semi != std::string::npos) e.name.resize(semi);
                if (!e.name.empty() && e.name.back() == '.') e.name.pop_back();
            }
            e.lba = abi::rd_le32(rec + 2);
            e.size = abi::rd_le32(rec + 10);
            e.dir = (rec[25] & 2u) != 0;
            result.push_back(std::move(e));
        }
    }
    return true;
}

// Strip raw sector headers in batches. The host may return partial reads over NFS.
template<class Consumer>
bool CdImage::read_extent(const Entry& file, Consumer consume) const {
    if (file.dir || iso_fd < 0) return false;
    constexpr size_t kBatch = 32;
    std::vector<uint8_t> buf(kBatch * iso_sector_size);
    uint32_t remaining = file.size;
    off_t off = static_cast<off_t>(file.lba) * iso_sector_size + iso_data_offset;
    while (remaining) {
        const uint32_t bytes = remaining < kBatch * 2048u ? remaining : kBatch * 2048u;
        const uint32_t sectors = (bytes + 2047u) / 2048u;
        const size_t span = bytes + (sectors - 1u) * (iso_sector_size - 2048u);
        for (size_t pos = 0; pos < span;) {
            const ssize_t n = pread(iso_fd, buf.data() + pos, span - pos, off + pos);
            if (n <= 0) return false;
            pos += n;
        }
        if (iso_sector_size != 2048u) {
            for (uint32_t s = 1; s < sectors; ++s) {
                const uint32_t n = bytes - s * 2048u;
                memmove(buf.data() + s * 2048u, buf.data() + s * iso_sector_size, n < 2048u ? n : 2048u);
            }
        }
        if (!consume(buf.data(), bytes)) return false;
        remaining -= bytes;
        off += sectors * iso_sector_size;
    }
    return true;
}

bool CdImage::read_file(const Entry& file, std::vector<uint8_t>& data) const {
    data.clear();
    return read_extent(file, [&](const uint8_t* buf, size_t bytes) {
        data.insert(data.end(), buf, buf + bytes);
        return true;
    });
}

// Only ordinary guest file handles need a seekable fd. Media loaders read directly.
int CdImage::open_file(const Entry& file) const {
    if (file.dir || iso_fd < 0) return -1;
    char name[] = "/tmp/vrtl-cd-XXXXXX";
    const int fd = mkstemp(name);
    if (fd < 0) return -1;
    if (unlink(name) != 0) { close(fd); return -1; }
    (void)fcntl(fd, F_SETFD, FD_CLOEXEC);
    const bool copied = read_extent(file, [&](const uint8_t* buf, size_t bytes) {
        for (size_t pos = 0; pos < bytes;) {
            const ssize_t n = write(fd, buf + pos, bytes - pos);
            if (n <= 0) return false;
            pos += n;
        }
        return true;
    });
    if (!copied || lseek(fd, 0, SEEK_SET) < 0) { close(fd); return -1; }
    return fd;
}

void CdAudio::play(const CdImage& disc, uint32_t start_lba, uint32_t end_lba) {
    Guard g(_mutex);
    _disc = &disc;
    _pos = uint64_t{start_lba} * 588u;
    _end = uint64_t{end_lba} * 588u;
    _frac = 0;
    _cache_lba = ~0u;
    __atomic_store_n(&_state, _pos < _end ? kPlaying : kStopped, __ATOMIC_RELEASE);
}

void CdAudio::pause() {
    Guard g(_mutex);
    if (playing()) __atomic_store_n(&_state, kPaused, __ATOMIC_RELEASE);
}

bool CdAudio::resume() {
    Guard g(_mutex);
    if (paused()) __atomic_store_n(&_state, kPlaying, __ATOMIC_RELEASE);
    return playing();
}

void CdAudio::stop() {
    Guard g(_mutex);
    __atomic_store_n(&_state, kStopped, __ATOMIC_RELEASE);
    _disc = nullptr;
}

void CdAudio::mix(int32_t* stereo_accum, size_t frames, uint32_t rate) {
    Guard g(_mutex);
    if (!playing() || !_disc || !frames || !rate) return;
    const uint64_t step = (44100ull << 16) / rate;
    for (size_t i = 0; i < frames && _pos < _end; ++i) {
        if (stereo_accum) {
            const uint32_t lba = static_cast<uint32_t>(_pos / 588u);
            const uint32_t sample = static_cast<uint32_t>(_pos % 588u);
            if (lba != _cache_lba) {
                memset(_pcm, 0, sizeof(_pcm));
                for (const CueTrack& t : _disc->tracks) {
                    if (!t.audio || t.fd < 0 || lba < t.start_lba || lba - t.start_lba >= t.length_lba) continue;
                    const off_t off = static_cast<off_t>(t.byte_offset + uint64_t{lba - t.start_lba} * 2352u);
                    (void)pread(t.fd, _pcm, sizeof(_pcm), off);
                    break;
                }
                _cache_lba = lba;
            }
            stereo_accum[i * 2] += static_cast<int16_t>(abi::le16_to_cpu(static_cast<uint16_t>(_pcm[sample * 2])));
            stereo_accum[i * 2 + 1] += static_cast<int16_t>(abi::le16_to_cpu(static_cast<uint16_t>(_pcm[sample * 2 + 1])));
        }
        _frac += step;
        _pos += _frac >> 16;
        _frac &= 0xFFFFu;
    }
    if (_pos >= _end) {
        _pos = _end;
        __atomic_store_n(&_state, kStopped, __ATOMIC_RELEASE);
    }
}

} // namespace vrtl
