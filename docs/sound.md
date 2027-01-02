# Sound

`snd-srv` drives the sound cards and serves `/dev/snd`:

| File | Use |
|---|---|
| `pcmC<N>D0p` | samples to play on card N; every open is a stream of its own |
| `pcmC<N>D0c` | samples recorded by card N ([hda-capture.md](hda-capture.md)) |
| `controlC<N>` | state of the card; commands `vol 0..100`, `mute 0/1`, `toggle`, `louder`, `quieter`, `beep` |
| `seq` | simple tones: `note HZ MS` |
| `opl3` | exclusive access to an ISA OPL2 or OPL3 chip when present |
| `midi` | the MIDI port, or a General MIDI synthesizer for each open |

The interface is in `include/abi/audio.h`, a client for C++ in `user/common/pcm_stream.h`.

For silent output, dropouts and jack switching, see [Audio bring-up and troubleshooting](audio-bringup.md).

## Streams

A stream has 48 kHz 16-bit stereo samples until its program writes a `PcmParams` at the file offset `kPcmParams`: 8 to 32
bits, any number of channels up to `kPcmMaxChannels` and any rate from `kPcmMinRate` to `kPcmMaxRate`. After that it can
`write` samples, which waits while the ring of the stream is full, or read a `PcmInfo` at that offset and map the ring to
put the samples there by itself.

The server gives a stream the first of these that is possible:

1. A free hardware stream that reads the ring of the program by DMA. Nobody copies the samples, and with the mapped ring
   the program itself has put them there. Cards with several hardware streams, as VirtIO sound, play as many programs
   this way, and the hardware or the host mixes them.
2. The mixer. The server plays a ring of its own on one hardware stream and adds all streams to it that have none. This
   happens when all hardware streams are taken: the program that has the last one joins the mixer. It also happens when
   the card cannot play the format of the stream or has no volume control and the volume is not 100.

The mixer sums 24-bit samples, resamples linearly, and runs at 44.1 kHz or more. It works in steps of 10 ms and stays
40 ms ahead. A card returns to playing directly when its next stream starts after the mixer has ended.

`cat /dev/snd/controlC0` shows it: `streams=` hardware streams of the card, `open=` streams of programs, `direct=` and
`mixed=` how many of them play each way, `underruns=` how often samples came too late.

## Drivers

A driver in `snd/drivers` has `streams` hardware streams with `play_open`, `play_run` and `play_position` when the
hardware reads a ring by itself: HDA, AC'97 and VirtIO. The others have one `write_pcm`, which the server feeds from the
same rings.

## Recording

`pcmC<N>D0c` has the samples in the format that `controlC<N>` tells (`capture=RATE/CHANNELS/BITS`), for one program at a
time. A read is answered when there are samples, with those that are there.

## FM synthesis

On machines with an ISA OPL2 or OPL3, `/dev/snd/opl3` accepts `OplWrite` records
or text commands (`reg BANK REGISTER VALUE`, `note CHANNEL HZ 0/1`, `reset`).
The hardware driver writes the registers immediately.

For software synthesis, `midplay --opl` reads binary `OplWrite` records from
standard input. It uses their timestamps to render the intervals between
writes with `libsndsynth` and plays the resulting PCM on card 0. The QEMU
sound test uses this path so it can measure the FM tone in the card's output.

## MIDI

`/dev/snd/midi` takes the bytes of a MIDI cable. The first program has the MPU-401 of the machine, if there is one; it does
not tell whether something is connected to it. All others have a synthesizer (`snd/snd-srv/midi_synth.cc`) of 18 voices with
two operators each on an emulated OPL3: the 128 instruments and the drums of General MIDI, volume, expression, pan, pitch
bend and its range, vibrato and the pedal. Bytes play in the distances in which they came. The instruments
(`gm_bank.h`) have been made for it; `tests/host/snd-test/build.sh --instruments` measures their loudness and pitch.

## Central Media Codec Multiplexer (`libmedia`) & `play`

`libmedia` (`/lib/libmedia.so`, `include/media/codec.h`, `lib/media/codec_mux.h`) provides a unified system-wide codec multiplexing library for audio, video, and images (also exporting the `KrnlAudioCodecOps` audio subset in `include/snd/audio_codec.h`). Any application (`play`, browsers, media players) can open files/buffers or instantiate codecs automatically without wiring individual decoders:

- **Containers**: WAV, AIFF/AIFF-C, Sun/NeXT AU, native FLAC, raw ADTS AAC, MP3 (ID3v2/ID3v1/Xing/VBRI), MP4/M4A/MOV/fMP4, WebM/MKV/MKA, Ogg, AVI, MPEG-TS (`.ts`/`.m2ts`), IVF, Annex-B H.264/HEVC, MJPEG, Standard MIDI (`.mid`), and raw OPL3 register streams (`.opl`).
- **Audio codecs**: PCM (U8/S8/S16/S24/S32/F32/F64), µ-law, A-law, IMA-ADPCM, FLAC, MP3 (MPEG-1/2/2.5 Layer III), Ogg Vorbis (Vorbis I), AAC-LC, Opus (RFC 6716 CELT), and synthesized MIDI (SoundFont 2 or OPL3 fallback) / OPL3 via `libsndsynth`, with seamless windowed-sinc resampling (`media::AudioResampler`).
- **Video codecs**: Automatic GPU/DRM hardware decode probing (`H.264`, `HEVC`, `AV1`, `JPEG`, `MPEG-2`, `MPEG-4`, `VC-1` via `/dev/drm` when supported by the active GPU driver) with transparent fallback to built-in software decoders (`H.264`, `VP9`, `AV1`, `VP8`, `Indeo 4`, `MJPEG`, raw RGB/YUV).
- **Image codecs**: Auto-probing decode for PNG, JPEG, JXL, GIF, WebP, BMP, PNM, and QOI to RGBA8.
- **Drop-in plugins**: Shared libraries in `/lib/media/*.so` (exporting `krnl_media_plugin()` for audio/video/image decoders) and `/lib/audio/*.so` (exporting `krnl_audio_codec_plugin()`), or runtime registration via `KrnlMediaOps`.

`play` (`user/ext2bin/play.cc`) uses `libmedia` to play any supported audio file on `/dev/snd/pcmC<N>D0p` (negotiating native sample rate/channels first and falling back to resampled output if needed), and also supports `--codecs`, `--tone [FREQ] [MS]`, `--ctl [VOL]`, `--seq [FREQ] [MS]`, and `--selftest`.

## Tests

`tests/host/snd-test/build.sh` tests conversion, mixing and the synthesizers on the host. `scripts/test-snd.py` plays
several programs at a time on HDA, AC'97, USB, Sound Blaster 16 and VirtIO cards of QEMU and measures their tones in what
the card has played. Its `record` starts recordings while the mixer plays two programs, which must not run dry by it.
