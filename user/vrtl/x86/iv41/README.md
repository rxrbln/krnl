# Indeo Video Interactive 4 decoder

These sources are adapted from [FFmpeg n7.1.4](https://github.com/FFmpeg/FFmpeg/tree/n7.1.4/libavcodec)
under LGPL-2.1-or-later. Each file retains its upstream notice. The original
license text is in `COPYING.LGPLv2.1`.

The `.inc` files correspond to `indeo4.c`, `ivi.c` and `ivi_dsp.c`.
They are included by `../indeo4.cc` in a private namespace. That translation
unit provides a bounded little-endian bit reader, Huffman tables, picture
storage, allocation and YUV410-to-RGB conversion. The port removes codec
registration and Indeo 5 paths, limits dimensions to those in the enclosing
bitmap header, and rejects protected streams. No system FFmpeg installation
is needed.

Run the host test `objs/host/bin/vrtl_avi_test` after building with
`tests/host/vrtl-test/build.sh`. It generates a small AVI with interleaved
PCM, checks decoding and seeking, and accepts optional local IV41 AVI paths
to exercise full movies. The repository contains no game clips.
