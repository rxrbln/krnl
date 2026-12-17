# SDL automation in QEMU

Follow the [toolchain and source setup](sdl12.md#build-and-test) through
the three SDL source exports. Use Python 3.9 or newer. From the repository
root, run the following command.

```sh
make -j8 ARCH=x86_64 test-sdl
```

For Clang 19, append `'CXX=clang++ -D__WCHAR_MIN__=-2147483648'` if needed.
Set `OVMF` to the x86-64 firmware code file to override automatic discovery.
Use `make -j8 ARCH=x86_64 sdl-automation-images` to build only.

Each API gets a separate EFI image with its own `/boot/sdlauto`. The
runner boots three headless QEMU guests concurrently with two CPUs,
256 MiB RAM and emulated HDA each. It starts the GPU, HID and sound
services and runs from the guest's writable `/fs`. The existing smoke
tests remain useful for injected input, audio capture and pixel checks.

SDL3 and sdl2-compat run their complete upstream testautomation registries
with seed `KRNL`. The SDL2 launcher adds listing and serial logging.
The runner checks the inventory, per-case outcomes, SDL totals and exit
status. It keeps upstream skips and failures visible. SDL 1.2 has no
equivalent registry. Each of ten noninteractive programs runs in its own
process. A pass means the program returned zero. Interactive and
device-dependent demos are outside this set.

## Rerun and inspect

`build/sdl-results/sdl{3,2,12}.log` contains raw serial output. Each
matching JSON file records the API, seed, filter and individual results
or a harness error. Use a separate output directory for focused runs
to preserve the full reports.

```sh
python3 scripts/test-sdl.py --api 3 --filter iostrm_testFileWrite --output build/sdl-io
python3 scripts/test-sdl.py --api 2 --filter RWops --output build/sdl-rw
python3 scripts/test-sdl.py --api 12 --filter testfile --output build/sdl-file
```

Use `--seed` to change the SDL3 or SDL2 run seed and `--timeout` to
override the 600 second limit per test invocation. The script exits
0 for success, 1 for test failures and 2 for incomplete runs or harness
errors. GNU Make reports a failed target for either nonzero status.

## Observed x86-64 results

| Release | Suites | Cases | Passed | Failed | Skipped |
| --- | ---: | ---: | ---: | ---: | ---: |
| SDL 3.4.22 | 26 | 377 | 359 | 9 | 9 |
| sdl2-compat 2.32.76 | 23 | 318 | 304 | 6 | 8 |
| sdl12-compat 1.2.78 | standalone | 10 | 10 | 0 | 0 |

Both modern suites fail three Main initialization tests and two Subsystems
reference-count tests that require disabled joystick, controller or haptic
support. SDL3 also fails three joystick cases and SDL2 fails
`TestVirtualJoystick`. SDL3's `main_testSetError` sees the previous
joystick error because SDL ignores a null format string. It passes in
isolation with the same seed.

Window size, SDL2 window position and SDL3 exclusive file creation now
pass. The SDL3 smoke test also checks actual scanout pixels after moving
a software window partly off screen. The libc file tests check exclusive
creation and preservation of the existing file on failure.

SDL3 disables one audio test and skips eight cases at runtime for CPU
instructions, render colorspaces and window state. SDL2 disables eight
audio, render and surface cases. These counts describe the pinned
versions and guest configuration. No expected failures are suppressed.
