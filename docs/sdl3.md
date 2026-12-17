# SDL3 on krnl

The optional port builds upstream SDL 3.4.22 as a static library. It leaves
the existing libSDL.a and normal boot image alone. The backend uses private
SDL interfaces, so use release-3.4.22 (4efb4a0d95e8187a77f2574d197e6843e483c5bf).
The build generates adapted copies of four source files under build/ to register
both drivers, use krnl's UTC clock and report unsupported thread priorities.
It does not write to the SDL checkout.

## Build and test on x86-64

From the krnl root, with Clang and LLVM tools on PATH, GNU make, QEMU,
OVMF and Python 3 installed, run

```sh
git submodule update --init rivr
make -C rivr -j8 CXX=g++ build/rivr
git clone --depth 1 --branch release-3.4.22 https://github.com/libsdl-org/SDL.git ../SDL-3.4.22
make -j8 ARCH=x86_64 SDL3_SRC=../SDL-3.4.22 test-sdl3
```

For Clang 19 builds where krnl headers require the missing predefined wide
character minimum, append `'CXX=clang++ -D__WCHAR_MIN__=-2147483648'` to
the last command. Set OVMF to the firmware code file if it is outside the
usual locations.

The test boots an interactive EFI image with two vCPUs and 256 MiB of RAM,
starts gpu-srv, hid-srv and snd-srv, then runs /boot/sdl3smoke. The test
reads an ELF header, resizes a software window, injects PS/2 keyboard and
mouse packets through /dev/hidctl, checks OpenGL pixel readback and submits a
mono tone for conversion to the card format. The host checks for a signal
in QEMU's captured HDA output. It also runs SDL's unmodified renderer
example /boot/sdl3clear and samples the QEMU framebuffer for changing colours.
The example runs continuously, so the harness stops QEMU after sampling.

## Building applications

Use the `sdl3` target in place of `test-sdl3` for just the archive. Include
`<SDL3/SDL.h>` with the upstream include directory, user/libsdl3 (for the
minimal wchar.h) and krnl libc on the include path. Use the usual krnl user
target flags and linker script. Link libSDL3.a, libGL.a, libc.a and libusr.a
in that order. See user/libsdl3/sdl3.mk for the example build. Start the
same three services before launching clients from an interactive shell.

The video driver has one display, one window and one process-wide OpenGL
context. Software windows default to the scanout origin, can move and resize,
and clip to the display. Moving a window clears its old area to black. GL
drawables stay at the origin with size fixed at context creation. SDL's 2D renderer uses software. The SDL GPU
API, gamepads, recording, dynamic loading, application and user directory
discovery, and thread priority changes are unavailable. Text input uses
printable ASCII. PS/2 navigation and keypad codes overlap in krnl, so the
driver prefers navigation. Playback uses the default mono or stereo S16LE
device. Only x86-64 QEMU has been tested.

## Current support across the three SDL APIs

The [SDL2](sdl2.md) and [SDL 1.2](sdl12.md) compatibility libraries share
this backend. Verified entries cover the x86-64 QEMU tests listed below.
Other architectures and physical devices remain untested.

| Area | Support | Scope |
| --- | --- | --- |
| SDL 3.4.22 | Verified | Native driver, software rendering, move, clipping, resize and upstream clear example |
| SDL 2.32.76 | Verified | sdl2-compat, streaming texture readback and upstream chessboard example |
| SDL 1.2.78 | Verified | sdl12-compat, surface blits, flipping and upstream graywin palette example |
| File I/O | Partial | File reads verified through all three APIs and exclusive creation through SDL3. Base, preference and user folder queries are unavailable. |
| Display and OpenGL | Partial | One display, window and context. GL pixel readback and swaps tested. Fixed GL drawable size, no GLES, multisampling, stereo or shared contexts. |
| Keyboard and mouse | Partial | Shifted ASCII, relative motion and buttons verified. PS/2 keypad codes overlap navigation. |
| Audio | Partial | Playback and conversion verified with HDA capture, including SDL2 queues and SDL 1.2 callbacks. No recording. |
| Threads and timers | Partial | Pthreads and clocks used by the tests. Thread priority changes are unavailable. |
| Loading and devices | Unavailable | Dynamic loading, SDL GPU API, gamepads, haptics, sensors and power management |
| Clipboard | Partial | SDL3 clipboard API tests pass within one process. Cross-application interoperability remains untested. |

See [SDL automation](sdl-automation.md) for full suite results, failures
and instructions for rerunning individual cases.
