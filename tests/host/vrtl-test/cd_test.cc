// vrtl: exercise ISO-9660 and CD audio using a synthetic mixed-mode disc.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "x86/cd_image.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

using namespace vrtl;

namespace {

constexpr unsigned kData = 36 * 2048 + 15;
constexpr unsigned kDataSectors = 60;

void save(const char* path, const void* data, size_t n) {
    auto* f = fopen(path, "wb");
    assert(f && fwrite(data, 1, n, f) == n && !fclose(f));
}

void record(uint8_t* p, const char* name, uint32_t lba, uint32_t size, bool dir) {
    p[0] = 34 + strlen(name);
    memcpy(p + 2, &lba, 4);
    memcpy(p + 10, &size, 4);
    p[25] = dir ? 2 : 0;
    p[32] = strlen(name);
    memcpy(p + 33, name, p[32]);
}

void check_data(CdImage& cd) {
    CdImage::Entry e;
    assert(cd.lookup("\\", e) && e.dir);
    assert(!cd.lookup("\\absent", e));
    assert(cd.lookup("\\video\\Opening.avi", e) && !e.dir && e.size == kData);
    int fd = cd.open_file(e);
    assert(fd >= 0);
    std::vector<uint8_t> data(kData);
    assert(read(fd, data.data(), kData) == kData);
    for (unsigned i = 0; i < kData; ++i) assert(data[i] == uint8_t(i / 2048 + i));
    std::vector<uint8_t> direct;
    assert(cd.read_file(e, direct) && direct == data);
    assert(lseek(fd, 0, SEEK_END) == kData);
    close(fd);
}

} // namespace

int main() {
    char tmp[] = "/tmp/vrtl-cd-test-XXXXXX";
    assert(mkdtemp(tmp) && !chdir(tmp));

    std::vector<uint8_t> iso(kDataSectors * 2048);
    auto* pvd = iso.data() + 16 * 2048;
    memcpy(pvd, "\1CD001", 6);
    record(pvd + 156, ".", 17, 2048, true);
    record(iso.data() + 17 * 2048, "VIDEO", 18, 2048, true);
    record(iso.data() + 18 * 2048, "OPENING.AVI;1", 19, kData, false);
    for (unsigned i = 0; i < kData; ++i) iso[19 * 2048 + i] = uint8_t(i / 2048 + i);
    save("test.iso", iso.data(), iso.size());

    CdImage cd;
    assert(cd.mount("test.iso"));
    check_data(cd);

    std::vector<uint8_t> bin((kDataSectors + 2) * 2352);
    for (unsigned i = 0; i < kDataSectors; ++i)
        memcpy(bin.data() + i * 2352 + 16, iso.data() + i * 2048, 2048);
    const int16_t stereo[2] = {1234, -2345};
    memcpy(bin.data() + kDataSectors * 2352, stereo, sizeof(stereo));
    save("disc 1.bin", bin.data(), bin.size());
    const char cue[] = "FILE \"disc 1.bin\" BINARY\n"
                       " TRACK 01 MODE1/2352\n INDEX 01 00:00:00\n"
                       " TRACK 02 AUDIO\n INDEX 01 00:00:60\n";
    save("test.cue", cue, sizeof(cue) - 1);
    assert(cd.mount("test.cue"));
    check_data(cd);
    assert(cd.tracks.size() == 2 && !cd.tracks[0].audio && cd.tracks[0].length_lba == kDataSectors);
    assert(cd.tracks[1].audio && cd.tracks[1].start_lba == kDataSectors && cd.tracks[1].length_lba == 2);

    CdAudio player;
    player.play(cd, kDataSectors, kDataSectors + 2);
    assert(player.playing() && player.position() == kDataSectors);
    int32_t mix[] = {100, 100};
    player.mix(mix, 1, 44100);
    assert(mix[0] == 1334 && mix[1] == -2245);
    player.pause();
    player.mix(nullptr, 588, 44100);
    assert(player.paused() && !player.playing() && player.position() == kDataSectors);
    assert(player.resume());
    player.mix(nullptr, 587, 44100);
    assert(player.position() == kDataSectors + 1 && player.playing());
    player.mix(nullptr, 588, 44100);
    assert(!player.playing() && !player.paused() && player.position() == kDataSectors + 2);
    player.play(cd, kDataSectors, kDataSectors + 1);
    player.stop();
    assert(!player.resume() && !player.playing());

    cd.reset();
    assert(!unlink("test.iso") && !unlink("disc 1.bin") && !unlink("test.cue"));
    assert(!chdir("/") && !rmdir(tmp));
    puts("vrtl CD data and audio OK");
}
