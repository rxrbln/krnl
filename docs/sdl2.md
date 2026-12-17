# SDL2 on krnl

The optional sdl2-compat port uses the [native SDL3 backend](sdl3.md).
Applications use the upstream SDL2 API and recompile for krnl. The archive
contains sdl2-compat and a private copy of SDL3. The build renames the
SDL3 symbols and references together with llvm-objcopy, then binds the
compatibility layer's function table at link time. This keeps the public
SDL2 names intact without needing a shared object loader.

## Build and test

Use the krnl toolchain plus GNU patch, LLVM tools, Python 3, QEMU and OVMF.
From the krnl root, with Clang and LLVM on PATH, run

```sh
git submodule update --init rivr
make -C rivr -j8 CXX=g++ build/rivr
git clone --depth 1 --branch release-3.4.22 https://github.com/libsdl-org/SDL.git ../SDL-3.4.22
git clone --depth 1 --branch release-2.32.76 https://github.com/libsdl-org/sdl2-compat.git ../sdl2-compat-2.32.76
export SDL3_SRC="$PWD/../SDL-3.4.22"
export SDL2_SRC="$PWD/../sdl2-compat-2.32.76"
make -j8 ARCH=x86_64 test-sdl2
```

For Clang 19 builds where krnl headers require the missing wide character
minimum, append `'CXX=clang++ -D__WCHAR_MIN__=-2147483648'` to the last
command. Set OVMF to the firmware code file if necessary. Use the pinned
source versions because the build adapts internal interfaces. Both source
trees stay read-only. The patch applies to a generated copy under build/.

The test boots a separate EFI image. The smoke test exercises SDL2 RWops,
streaming textures, renderer pixel readback, resizing, keyboard and text
events, relative mouse input, OpenGL and queued audio. The host samples
all 64 squares drawn by the unmodified upstream testdrawchessboard program
and checks the emulated HDA output for a non-silent waveform. Use
`make -j8 ARCH=x86_64 test-sdl3` to run the native regression suite.

## Use in a port

Run `make -j8 ARCH=x86_64 sdl2` with the same source variables to build
the archive and stage the SDL2 headers. Use krnl's user compiler flags
with `-Ibuild/x86_64/sdl2/include` for `<SDL2/SDL.h>` or add
`-Ibuild/x86_64/sdl2/include/SDL2` for `<SDL.h>`. Link libSDL2.a,
libGL.a, libc.a and libusr.a in that order with the usual user linker
script. Linking the separate libSDL3.a or legacy libSDL.a into this
executable would introduce conflicting public API names.

Start gpu-srv, hid-srv and snd-srv before launching the client. The
SDL3 backend's single-window, fixed GL drawable, input and playback
limitations also apply here. SDL2 add-on libraries such as SDL_image and
SDL_mixer are separate dependencies. Only x86-64 QEMU has been tested.
