// play: system-wide audio player (via libaudiocodec), tone generator, card control & sequencer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/audio.h"
#include "abi/endian.h"
#include "common/pcm_stream.h"
#include "libc/fcntl.h"
#include "libc/internal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "snd/audio_codec.h"

namespace {

void make_pcm_path(char* dst, size_t cap, uint32_t card) {
    snprintf(dst, cap, "/dev/snd/pcmC%uD0p", card & 3u);
}

void make_ctl_path(char* dst, size_t cap, uint32_t card) {
    snprintf(dst, cap, "/dev/snd/controlC%u", card & 3u);
}

bool pcm_push_s16(abi::IoRing& ring, usr::PcmStream& pcm, const int16_t* samples, size_t frames, uint32_t channels) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    size_t sample_idx = 0;
    const size_t total_samples = frames * channels;
    int stalls = 0;
    while (sample_idx < total_samples) {
        const size_t rem_bytes = (total_samples - sample_idx) * 2u;
        uint32_t n = rem_bytes > 16384u ? 16384u : static_cast<uint32_t>(rem_bytes);
        uint8_t* dst = pcm.room(n);
        if (!dst) return false;
        n &= ~1u;
        if (!n) {
            if (++stalls > 80) return false;
            pcm.wait(ring, 50);
            continue;
        }
        stalls = 0;
        const size_t count = n / 2u;
        for (size_t i = 0; i < count; ++i)
            abi::wr_le16(dst + i * 2u, static_cast<uint16_t>(samples[sample_idx + i]));
        if (!pcm.commit(ring, n)) return false;
        sample_idx += count;
    }
    return true;
#else
    const size_t total_bytes = frames * channels * sizeof(int16_t);
    const uint8_t* src = reinterpret_cast<const uint8_t*>(samples);
    size_t left = total_bytes;
    int stalls = 0;
    while (left) {
        uint32_t n = left > 16384u ? 16384u : static_cast<uint32_t>(left);
        uint8_t* dst = pcm.room(n);
        if (!dst) return false;
        if (!n) {
            if (++stalls > 80) return false;
            pcm.wait(ring, 50);
            continue;
        }
        stalls = 0;
        memcpy(dst, src, n);
        if (!pcm.commit(ring, n)) return false;
        src += n;
        left -= n;
    }
    return true;
#endif
}

void pcm_drain(abi::IoRing& ring, usr::PcmStream& pcm) {
    for (int i = 0; i < 20 && pcm.queued() > 0; ++i)
        pcm.wait(ring, 20);
}

int play_tone(uint32_t card, uint32_t freq, uint32_t ms) {
    if (freq < 20u) freq = 440u;
    if (ms == 0u) ms = 100u;
    char ppath[32];
    make_pcm_path(ppath, sizeof(ppath), card);

    constexpr uint32_t kRate = 48000u;
    abi::IoRing& ring = krnl_libc::ring();
    usr::PcmStream pcm{};
    if (const int32_t err = pcm.open(ring, ppath, {kRate, 2, 16}); err < 0) {
        fprintf(stderr, "play: cannot open %s (%d)\n", ppath, err);
        return 1;
    }

    const uint32_t total_frames = static_cast<uint32_t>((uint64_t{kRate} * ms) / 1000u);
    uint32_t half_period = kRate / (freq * 2u);
    if (half_period == 0u) half_period = 1u;

    int16_t buf[256 * 2];
    uint32_t sent = 0;
    while (sent < total_frames) {
        const uint32_t chunk = (total_frames - sent > 256u) ? 256u : (total_frames - sent);
        for (uint32_t i = 0; i < chunk; ++i) {
            const uint32_t f = sent + i;
            const int16_t samp = (((f / half_period) & 1u) == 0u) ? 6000 : -6000;
            buf[i * 2u] = samp;
            buf[i * 2u + 1u] = samp;
        }
        if (!pcm_push_s16(ring, pcm, buf, chunk, 2u)) break;
        sent += chunk;
    }
    pcm_drain(ring, pcm);
    pcm.close(ring);
    printf("play: card%u tone %uHz %ums (%u frames)\n", card, freq, ms, sent);
    return 0;
}

int play_file(uint32_t card, const char* path, uint32_t force_rate, const char* sf2_path,
              uint64_t* out_frames, bool quiet) {
    const KrnlAudioCodecOps* ops = krnl_load_audio_codec_ops();
    if (!ops) {
        fprintf(stderr, "play: libaudiocodec unavailable\n");
        return 1;
    }

    KrnlAudioInfo info{};
    void* stream = ops->open_file(path, sf2_path, &info);
    if (!stream) {
        fprintf(stderr, "play: cannot open or decode %s\n", path);
        return 1;
    }

    char ppath[32];
    make_pcm_path(ppath, sizeof(ppath), card);

    uint32_t out_rate = force_rate ? force_rate : info.sample_rate;
    uint32_t out_ch = info.channels;
    if (out_rate < abi::kPcmMinRate || out_rate > abi::kPcmMaxRate) out_rate = 48000u;
    if (out_ch == 0u || out_ch > abi::kPcmMaxChannels) out_ch = 2u;

    abi::IoRing& ring = krnl_libc::ring();
    usr::PcmStream pcm{};
    int32_t err = pcm.open(ring, ppath, {out_rate, static_cast<uint16_t>(out_ch), 16});
    if (err < 0 && (out_rate != 48000u || out_ch != 2u)) {
        out_rate = 48000u;
        out_ch = 2u;
        err = pcm.open(ring, ppath, {out_rate, static_cast<uint16_t>(out_ch), 16});
    }
    if (err < 0 && (out_rate != 44100u || out_ch != 2u)) {
        out_rate = 44100u;
        out_ch = 2u;
        err = pcm.open(ring, ppath, {out_rate, static_cast<uint16_t>(out_ch), 16});
    }
    if (err < 0) {
        ops->close(stream);
        fprintf(stderr, "play: cannot open %s (%d)\n", ppath, err);
        return 1;
    }

    constexpr size_t kChunkFrames = 1024;
    int16_t* buf = static_cast<int16_t*>(malloc(kChunkFrames * out_ch * sizeof(int16_t)));
    if (!buf) {
        pcm.close(ring);
        ops->close(stream);
        fprintf(stderr, "play: out of memory\n");
        return 1;
    }

    uint64_t played = 0;
    bool ok = true;
    for (;;) {
        const size_t got = ops->read_s16le(stream, buf, kChunkFrames, out_rate, out_ch);
        if (got == 0) break;
        if (!pcm_push_s16(ring, pcm, buf, got, out_ch)) {
            fprintf(stderr, "play: audio write failed on %s\n", ppath);
            ok = false;
            break;
        }
        played += got;
    }

    free(buf);
    pcm_drain(ring, pcm);
    pcm.close(ring);
    ops->close(stream);

    if (out_frames) *out_frames = played;
    if (ok && !quiet) {
        printf("play: card%u played %s (%s/%s %uHz %uch, %llu frames)\n",
               card, path, info.container, info.codec, out_rate, out_ch,
               static_cast<unsigned long long>(played));
    }
    return ok ? 0 : 1;
}

int cmd_ctl(uint32_t card, const char* vol_arg) {
    char cpath[32];
    make_ctl_path(cpath, sizeof(cpath), card);
    if (vol_arg) {
        const int cfd = open(cpath, O_WRONLY);
        if (cfd < 0) {
            fprintf(stderr, "play: cannot open %s\n", cpath);
            return 1;
        }
        char cmd[32];
        const int len = snprintf(cmd, sizeof(cmd), "vol %s\n", vol_arg);
        if (len > 0) (void)write(cfd, cmd, static_cast<size_t>(len));
        close(cfd);
    }
    char cbuf[256];
    const int rfd = open(cpath, O_RDONLY);
    if (rfd >= 0) {
        const ssize_t n = read(rfd, cbuf, sizeof(cbuf) - 1);
        close(rfd);
        if (n > 0) {
            cbuf[n] = '\0';
            printf("%s: %s", cpath, cbuf);
        }
    }
    return 0;
}

int cmd_seq(const char* freq_s, const char* ms_s) {
    const int sfd = open("/dev/snd/seq", O_WRONLY);
    if (sfd < 0) {
        fprintf(stderr, "play: cannot open /dev/snd/seq\n");
        return 1;
    }
    char cmd[64];
    const int len = snprintf(cmd, sizeof(cmd), "note %s %s\n", freq_s, ms_s);
    if (len > 0) (void)write(sfd, cmd, static_cast<size_t>(len));
    close(sfd);

    char sbuf[128];
    const int rfd = open("/dev/snd/seq", O_RDONLY);
    if (rfd >= 0) {
        const ssize_t n = read(rfd, sbuf, sizeof(sbuf) - 1);
        close(rfd);
        if (n > 0) {
            sbuf[n] = '\0';
            printf("/dev/snd/seq: %s", sbuf);
        }
    }
    return 0;
}

int cmd_codecs() {
    const KrnlAudioCodecOps* ops = krnl_load_audio_codec_ops();
    if (!ops) {
        fprintf(stderr, "play: libaudiocodec unavailable\n");
        return 1;
    }
    char buf[1024];
    ops->list_codecs(buf, sizeof(buf));
    printf("%s\n", buf);
    return 0;
}

int run_selftest() {
    // 1. Test /dev/snd/controlC0 set & query
    bool vol_ok = false;
    const int mfd = open("/dev/snd/controlC0", O_WRONLY);
    if (mfd >= 0) {
        (void)write(mfd, "vol 75\n", 7);
        close(mfd);
        const int mr = open("/dev/snd/controlC0", O_RDONLY);
        if (mr >= 0) {
            char mb[256];
            const ssize_t mn = read(mr, mb, sizeof(mb) - 1);
            close(mr);
            if (mn > 0) {
                mb[mn] = '\0';
                if (strstr(mb, "vol=75") != nullptr) vol_ok = true;
            }
        }
    }

    // 2. Write a valid 48kHz 16-bit stereo RIFF/WAVE file (480 frames = 1920 bytes) to /ext2/tmp/test.wav
    constexpr char kWavPath[] = "/ext2/tmp/test.wav";
    constexpr uint32_t kFrames = 480u;
    constexpr uint32_t kDataSz = kFrames * 4u;
    bool wav_written = false;
    const int wfd = open(kWavPath, O_RDWR | O_CREAT | O_TRUNC, 0644);
    if (wfd >= 0) {
        uint8_t wav[44 + kDataSz];
        memcpy(wav, "RIFF", 4);
        abi::wr_le32(wav + 4, 36u + kDataSz);
        memcpy(wav + 8, "WAVEfmt ", 8);
        abi::wr_le32(wav + 16, 16u);
        abi::wr_le16(wav + 20, 1u);
        abi::wr_le16(wav + 22, 2u);
        abi::wr_le32(wav + 24, 48000u);
        abi::wr_le32(wav + 28, 48000u * 4u);
        abi::wr_le16(wav + 32, 4u);
        abi::wr_le16(wav + 34, 16u);
        memcpy(wav + 36, "data", 4);
        abi::wr_le32(wav + 40, kDataSz);
        for (uint32_t i = 0; i < kFrames; ++i) {
            const uint16_t samp = (((i / 54u) & 1u) == 0u) ? 5000u : static_cast<uint16_t>(-5000);
            abi::wr_le16(wav + 44 + i * 4u, samp);
            abi::wr_le16(wav + 44 + i * 4u + 2u, samp);
        }
        const ssize_t wn = write(wfd, wav, sizeof(wav));
        close(wfd);
        if (wn == static_cast<ssize_t>(sizeof(wav))) wav_written = true;
    }

    // 3. Play /ext2/tmp/test.wav via central libaudiocodec -> /dev/snd/pcmC0D0p
    uint64_t played_frames = 0;
    bool wav_ok = false;
    if (wav_written) {
        if (play_file(0, kWavPath, 0, nullptr, &played_frames, true) == 0 && played_frames == kFrames)
            wav_ok = true;
    }

    // 4. Verify in-memory AU codec multiplexing via libaudiocodec
    bool mux_ok = false;
    if (const KrnlAudioCodecOps* ops = krnl_load_audio_codec_ops()) {
        uint8_t au[24 + 32];
        memcpy(au, ".snd", 4);
        abi::wr_be32(au + 4, 24u);
        abi::wr_be32(au + 8, 32u);
        abi::wr_be32(au + 12, 3u); // 16-bit big-endian linear PCM
        abi::wr_be32(au + 16, 48000u);
        abi::wr_be32(au + 20, 1u);
        for (int i = 0; i < 16; ++i) abi::wr_be16(au + 24 + i * 2, static_cast<uint16_t>(1000 * (i & 1 ? 1 : -1)));
        KrnlAudioInfo ainfo{};
        if (void* s = ops->open_mem(au, sizeof(au), "au", nullptr, &ainfo)) {
            int16_t tmp[32];
            const size_t got = ops->read_s16le(s, tmp, 32, 48000, 1);
            ops->close(s);
            if (got == 16 && strcmp(ainfo.container, "au") == 0) mux_ok = true;
        }
    }

    // 5. Verify /dev/snd/controlC0 reports frames > 0
    bool ctl_ok = false;
    const int cfd = open("/dev/snd/controlC0", O_RDONLY);
    if (cfd >= 0) {
        char cbuf[256];
        const ssize_t cn = read(cfd, cbuf, sizeof(cbuf) - 1);
        close(cfd);
        if (cn > 0) {
            cbuf[cn] = '\0';
            if (strstr(cbuf, " frames=") != nullptr && strstr(cbuf, " frames=0 ") == nullptr)
                ctl_ok = true;
        }
    }

    // 6. Verify /dev/snd/seq note synthesis & event counter
    bool seq_ok = false;
    const int sfd = open("/dev/snd/seq", O_WRONLY);
    if (sfd >= 0) {
        (void)write(sfd, "note 440 10\n", 12);
        close(sfd);
        const int sr = open("/dev/snd/seq", O_RDONLY);
        if (sr >= 0) {
            char sb[128];
            const ssize_t sn = read(sr, sb, sizeof(sb) - 1);
            close(sr);
            if (sn > 0) {
                sb[sn] = '\0';
                if (strstr(sb, "events=") != nullptr && strstr(sb, "events=0\n") == nullptr)
                    seq_ok = true;
            }
        }
    }

    if (vol_ok && wav_ok && mux_ok && ctl_ok && seq_ok) {
        printf("play OK (controlC0_vol75=PASS pcmC0D0p_frames=%llu mux=PASS seq=PASS)\n",
               static_cast<unsigned long long>(played_frames));
        return 0;
    }
    printf("play FAIL (vol=%d wav_wr=%d wav_play=%d frames=%llu mux=%d ctl=%d seq=%d)\n",
           vol_ok, wav_written, wav_ok, static_cast<unsigned long long>(played_frames), mux_ok, ctl_ok, seq_ok);
    return 1;
}

void usage() {
    fprintf(stderr,
            "usage: play [-c CARD] [-r RATE] [--sf2 FILE] [-q] FILE...\n"
            "       play [-c CARD] --tone [FREQ] [MS]\n"
            "       play [-c CARD] --ctl [VOL]\n"
            "       play --seq [FREQ] [MS]\n"
            "       play --codecs\n"
            "       play --selftest\n");
}

} // namespace

extern "C" int main(int argc, char** argv) {
    uint32_t card = 0;
    uint32_t force_rate = 0;
    const char* sf2_path = nullptr;
    bool quiet = false;
    int argi = 1;

    while (argi < argc && argv[argi][0] == '-') {
        if (strcmp(argv[argi], "-c") == 0 && argi + 1 < argc) {
            card = static_cast<uint32_t>(strtoul(argv[argi + 1], nullptr, 10));
            argi += 2;
        } else if ((strcmp(argv[argi], "-r") == 0 || strcmp(argv[argi], "--rate") == 0) && argi + 1 < argc) {
            force_rate = static_cast<uint32_t>(strtoul(argv[argi + 1], nullptr, 10));
            argi += 2;
        } else if (strcmp(argv[argi], "--sf2") == 0 && argi + 1 < argc) {
            sf2_path = argv[argi + 1];
            argi += 2;
        } else if (strcmp(argv[argi], "-q") == 0) {
            quiet = true;
            ++argi;
        } else if (strcmp(argv[argi], "--selftest") == 0) {
            return run_selftest();
        } else if (strcmp(argv[argi], "--codecs") == 0) {
            return cmd_codecs();
        } else if (strcmp(argv[argi], "--tone") == 0) {
            const uint32_t freq = (argi + 1 < argc) ? static_cast<uint32_t>(strtoul(argv[argi + 1], nullptr, 10)) : 440u;
            const uint32_t ms = (argi + 2 < argc) ? static_cast<uint32_t>(strtoul(argv[argi + 2], nullptr, 10)) : 100u;
            return play_tone(card, freq, ms);
        } else if (strcmp(argv[argi], "--ctl") == 0) {
            const char* v = (argi + 1 < argc) ? argv[argi + 1] : nullptr;
            return cmd_ctl(card, v);
        } else if (strcmp(argv[argi], "--seq") == 0) {
            const char* f = (argi + 1 < argc) ? argv[argi + 1] : "440";
            const char* m = (argi + 2 < argc) ? argv[argi + 2] : "20";
            return cmd_seq(f, m);
        } else if (strcmp(argv[argi], "-h") == 0 || strcmp(argv[argi], "--help") == 0) {
            usage();
            return 0;
        } else {
            fprintf(stderr, "play: unknown option %s\n", argv[argi]);
            usage();
            return 2;
        }
    }

    if (argi >= argc) {
        usage();
        return 2;
    }

    int rc = 0;
    for (; argi < argc; ++argi) {
        if (play_file(card, argv[argi], force_rate, sf2_path, nullptr, quiet) != 0)
            rc = 1;
    }
    return rc;
}
