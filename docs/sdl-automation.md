# SDL in QEMU

The SDL ports `sdl3`, `sdl2-compat` and `sdl12-compat` of the `ports` submodule are tested here, on x86_64 in QEMU. Their libraries,
patches and test programs are in the ports, see `ports/README.md`. This side has the harness, `scripts/test-sdl.py`:

```sh
git submodule update --init rivr ports
make -C rivr -j8 CXX=g++ build/rivr
make -j8 test-sdl          # the upstream test suites of the three APIs
make -j8 test-sdl-smoke    # the smoke tests and an upstream example of each API
```

Both build the interactive x86_64 image, `build/x86_64/disk.img` and the three ports (`make -C ports ARCH=x86_64 sdl12-compat`), then
boot one QEMU guest per API at the same time, each with two CPUs, 512 MiB, an HDA card and a USB tablet. The guest gets a copy of the
ext2 root of disk.img with the test programs of the port in `/sdl`, as `root=/dev/blk0p2`. The harness starts gpu-srv, hid-srv and
snd-srv and runs the tests in `/ext2/tmp/sdl`, as they create and remove files in the current directory. `OVMF` names the firmware if it
is not in one of the usual places.

## The upstream test suites

SDL3 and sdl2-compat run their whole `testautomation` with the seed `KRNL`. The harness compares the list of suites and cases with the
pinned releases, then the result of every case with SDL's summary and exit status. SDL 1.2 has no such suite: ten programs of
sdl12-compat that run without a person, `testver testplatform testvidinfo testkeys testerror testfile testiconv testblitspeed testsem
testtimer`, run one process each. `testfile` and the others that need files work in a directory of their own below the current one.
A program passes when it returns 0.

`build/sdl-results/auto-sdl{3,2,12}.log` has the serial output, the JSON file next to it the results. A single suite or case:

```sh
python3 scripts/test-sdl.py auto --api 3 --filter iostrm_testFileWrite --output build/sdl-io
python3 scripts/test-sdl.py auto --api 2 --filter RWops --output build/sdl-rw
python3 scripts/test-sdl.py auto --api 12 --filter testfile --output build/sdl-file
```

`--seed` changes the seed, `--timeout` the limit of 600 s per program. The script exits with 0 when all passed, 1 for failed tests and 2
for an incomplete run or an error of the harness.

| Release | Suites | Cases | Passed | Failed | Skipped |
| --- | ---: | ---: | ---: | ---: | ---: |
| SDL 3.4.22 | 26 | 377 | 359 | 9 | 9 |
| sdl2-compat 2.32.76 | 23 | 318 | 304 | 6 | 8 |
| sdl12-compat 1.2.78 | – | 10 | 10 | 0 | 0 |

Both fail three cases of Main and two of Subsystems that need the joystick, gamepad or haptic support the backend does not have. SDL3 also
fails three joystick cases, sdl2-compat `TestVirtualJoystick`. `main_testSetError` of SDL3 sees the error of the joystick case before it,
as SDL keeps the old error for a null format; alone with the same seed it passes. SDL3 disables one audio case and skips eight for
CPU instructions, render color spaces and window states; sdl2-compat disables eight audio, render and surface cases.

## The smoke tests

`sdl3smoke`, `sdl2smoke` and `sdl12smoke` check the version, a file read, software drawing with read-back, keyboard and mouse input
through `/dev/hidctl`, OpenGL with read-back and playback of a tone. The harness then runs an unchanged example of upstream and samples
the scanout: `sdl3clear` (renderer/01-clear), `sdl2chess` (testdrawchessboard), `sdl12gray` (graywin). `build/sdl-results/smoke-*` has
the logs and results.

The SDL3 test has more:

- It sets relative mouse mode, and the harness moves the tablet from 0x1000 to 0x5000 of 0x7fff with QMP: the movement has to be half the
  width of the screen, not of the window.
- It leaves a window on the scanout that moved to (-80, 40) and then shrank to 200x150: the area it left has to be black.

The tone of SDL3 and SDL2 is 4096 samples at 22050 Hz. The harness measures the signal in QEMU's capture of the HDA output, from the
first to the last sample over 500, and it has to be as long as the tone within 5 ms. The tests keep the device open for 300 ms after
the tone: when it closes at once, the last 6 ms are missing in the capture. That happens without SDL too (`play --tone 441 500` in the
guest leaves 480 ms), between the HDA driver and QEMU, and is not solved yet.
