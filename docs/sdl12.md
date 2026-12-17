# SDL 1.2 compatibility on krnl

The optional sdl12-compat build runs SDL 1.2 programs through
[sdl2-compat](sdl2.md) and the [native SDL3 backend](sdl3.md). Applications
are recompiled for krnl. The archive contains all three layers, with private
names for SDL2 and SDL3 so calls with identical names and different signatures
resolve to the right implementation. The build applies the static binding
patch to a generated copy and leaves all upstream sources untouched.

## Build and test

Use the krnl toolchain, GNU patch, LLVM tools, Python 3, QEMU and OVMF.
From the krnl checkout with Clang and LLVM on PATH, run the following.
Existing checkouts of the same releases can be reused.

```sh
git submodule update --init rivr
make -C rivr -j8 CXX=g++ build/rivr
git clone --depth 1 --branch release-3.4.22 https://github.com/libsdl-org/SDL.git ../SDL-3.4.22
git clone --depth 1 --branch release-2.32.76 https://github.com/libsdl-org/sdl2-compat.git ../sdl2-compat-2.32.76
git clone --depth 1 --branch release-1.2.78 https://github.com/libsdl-org/sdl12-compat.git ../sdl12-compat-1.2.78
export SDL3_SRC="$PWD/../SDL-3.4.22"
export SDL2_SRC="$PWD/../sdl2-compat-2.32.76"
export SDL12_SRC="$PWD/../sdl12-compat-1.2.78"
make -j8 ARCH=x86_64 test-sdl12
```

On Clang 19, if the krnl headers require the missing wide character minimum,
append `'CXX=clang++ -D__WCHAR_MIN__=-2147483648'` to the last command.
Set OVMF to the firmware code file if it is outside the usual locations.

The separate EFI image includes /boot/sdl12smoke and the upstream graywin
example. The smoke test checks the linked version, file reads, software blits,
keyboard and mouse events, GL pixel readback and audio callbacks. The host
checks 48 points on the displayed 8-bit gradient and verifies a non-silent
HDA recording. The test stops QEMU after sampling the display. Run
`test-sdl2` and `test-sdl3` separately for the newer APIs.

## Compile an application

Use `make -j8 ARCH=x86_64 sdl12` with the same source variables for just the
archive. Put these options **before** krnl's regular include paths so
`<SDL/SDL.h>` and `<SDL.h>` resolve to the upstream SDL 1.2 headers.

```sh
-I"$SDL12_SRC/include" -I"$SDL12_SRC/include/SDL" -DNO_SDL_GLU -DNO_SDL_GLEXT
```

The defines select krnl's GL extension declarations and omit GLU. Use the
krnl user linker script and link `build/x86_64/sdl12/libSDL.a`, libGL.a,
libc.a and libusr.a in that order. The normal `build/x86_64/libSDL.a` is
krnl's original bridge. Keep it and the standalone SDL2 and SDL3 archives
out of the SDL 1.2 link.

Start gpu-srv, hid-srv and snd-srv for interactive clients. The SDL3
backend's limits still apply, including a single window, fixed GL drawable
size and ASCII input. Only x86-64 QEMU has been tested.
