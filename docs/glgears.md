# Running glgears

`glgears` draws three lit, interlocking gears with krnl's native OpenGL library.
It exercises display lists, transforms, depth testing, command submission and
presentation through `gpu-srv`. It runs directly from `/boot` without X11, GLX
or a desktop session.

## Automated check on Linux

From the repository root, use GNU Make, Clang/LLVM and LLD (including
`clang++`, `llvm-ar`, `ld.lld` and `lld-link`), a host C++20 toolchain,
Python 3, `qemu-system-x86_64` and OVMF. LLVM 19 works. If the binaries
have version suffixes, put the LLVM bin directory first on PATH, for example
`export PATH=/usr/lib/llvm-19/bin:$PATH`.

```sh
git submodule update --init rivr
make test-gl-lists test-glgears
make -j8 ARCH=x86_64 INTERACTIVE=1 GUI=0 build/x86_64-efi/esp/EFI/BOOT/BOOTX64.EFI
python3 scripts/test-glgears.py
```

The host tests need no guest or graphics device. They check display list
replay beyond 256 operations, failed replacement, compile-and-execute and
block reuse. They also exercise the reference checker with synthetic blank,
inverted, frozen, partially unread and missing-gear frames.
The Python test copies the EFI image into a temporary boot directory and
starts QEMU with 512 MiB RAM. It needs no disk image, display or render node.
Set `OVMF` to your firmware code file if auto-detection fails, for example
`export OVMF=/usr/share/OVMF/OVMF_CODE_4M.fd`.

The runner waits up to 60 seconds for each shell prompt. It starts the GPU
service once and runs `gldemo 2` first. This checks that the fragment shader
compiles and links with the fixed-function vertex stage. Expect
`ver=2.1 krnl-gl` and `err=0`. The runner then checks `glgears` with `--info`,
`--verify`, `--once`, two frames at maximum stress with vsync requested,
and 600 normal frames in the same guest. Check the exit
status and look for `PASS glgears (boot-fb)`. A missing driver, incomplete
frame count, missing submissions or timeout fails the run. Keep the serial
output when reporting a failure.

For the optional VirGL path, install QEMU's SDL and OpenGL display modules,
virglrenderer, SDL with offscreen support and Mesa software rendering. Reuse
the same EFI image.

```sh
python3 scripts/test-glgears.py --virgl
```

Expect `PASS glgears (virtio-virgl)`. The guest should report `hw3d=1`.
The runner sets `SDL_VIDEODRIVER=offscreen` and `LIBGL_ALWAYS_SOFTWARE=1`,
so this checks the virtual 3D driver even on a host without a physical GPU.
Both runners require the guest pixel checks to pass.

## Checking hardware pipe draws

On a running krnl machine with `gpu-srv` active, stop other 3D clients so
the counters cover just the test. Configure `HW_HOST` and `RSHD_PASSWORD`
or `HW_TTY` as described in [hardware testing](hardware-testing.md), then run

```sh
python3 scripts/test-glgears.py --hardware
```

This checks the three poses, exit status and service PID. It requires
`pipe_hw` to increase while `pipe_sw` stays unchanged. These count draw
calls. The CPU may still process vertices, clear surfaces or present the image.
The [Pine A64+ checks](pine-a64-plus.md#mali-400-bring-up) cover vertex
execution and color and depth readbacks separately during animation.

## Checking reference frames

With `gpu-srv` running, use `glgears --verify` on its own. This uses the
same geometry, display lists, lighting and depth test as the demo. It renders
at 0°, 9° and 0° again in a centred 120×120 viewport. The 9° step advances
the large gear by half a tooth. There is no clock or keyboard dependency.
Normal animation and FPS runs skip all readback and comparison work.

Example output from the software framebuffer follows. Hashes can differ
across builds and drivers.

```text
[glgears] frame=0 angle=0 hash=4aef0aea red=3132 green=841 blue=739 mismatches=0 unread=0
[glgears] frame=1 angle=9 hash=2d1c47f7 red=3151 green=816 blue=741 mismatches=0 unread=0
[glgears] frame=2 angle=0 hash=4aef0aea red=3132 green=841 blue=739 mismatches=0 unread=0
[glgears] verify=PASS frames=3
```

Require exit status zero and the final PASS line. Save the driver line and
frame records on failure. A failed comparison prints `verify=FAIL` with the
frame index and a reason, then exits with status 1.

- `readback` means at least one RGBA pixel was missing. `gl` reports a GL error.
- `red`, `green` and `blue` identify a gear whose pixel coverage was outside its expected range.
- `pose` means more than 20 of 576 sampled colours differed from the checked-in
  [reference maps](../user/glgears/reference.h). These maps were sampled from
  the software framebuffer. The tolerance accommodates edge rasterization
  differences. The two maps differ at 42 positions, so a frozen image cannot
  satisfy both.
- `repeat` means the full RGB FNV-1a hash changed when the initial pose was
  redrawn. Compare hashes within a run. Do not require equal hashes across drivers.

The check reads the GL colour surface after each swap in single-buffer mode.
VirGL transfers the rendered front surface from the host. This checks
rendering and readback. Use the visual check below for display output,
page flipping and interaction.

## Double-buffer presentation

Run `glsuite --present` with exclusive access to a 32-bit display and
read access to `/dev/fb0/data`. The test samples the displayed pixel at
(0, 0) after a white frame. Clearing the back buffer to black must leave
that pixel white until the next swap. Drawing white to `GL_FRONT` and
flushing must then update the display without another swap.

On accelerated drivers with `kDrmCapHwScanout`, libGL can use the initial
scanout as one of the two buffers. On a fixed framebuffer such as Sandy
Bridge's firmware display, both buffers stay private and presentation
copies the completed frame to the display.

On the [Pine A64+](pine-a64-plus.md#mali-400-bring-up) with DE2 enabled,
the default fullscreen run measures rendered frames. Mailbox presentation
can replace a waiting frame when rendering outruns refresh. Use
`glgears 600 --vsync` to wait for each display latch, or
`glgears 600 --size 1024 768` to measure windowed copies. Compare counter differences
around the timed run separately from the explicit reads in `--verify`.

## Visual check

After the same build, run QEMU from a graphical session. Adjust the firmware
path for your distribution. Use the terminal for the krnl shell and the QEMU
window for graphics.

```sh
qemu-system-x86_64 -machine pc -smp 2 -m 512M -no-reboot \
  -drive "if=pflash,format=raw,readonly=on,file=${OVMF:-/usr/share/OVMF/OVMF_CODE_4M.fd}" \
  -drive format=raw,file=fat:rw:build/x86_64-efi/esp,if=ide \
  -display gtk -serial stdio -monitor none
```

At the `krnl$ ` prompt, run each command separately. Wait for the service
to appear before starting the demo.

```sh
echo start gpu-srv > /proc/svc
cat /dev/fb0/ctl
glgears --info
glgears --verify
glgears --once
glgears 600
glgears 600 --size 1024 768
glgears 2 --stress 4 --vsync
```

Expect one large red gear and two smaller green and blue gears. The smaller
gears turn twice as fast in the opposite direction. A single frame uses the
primary scanout so the image remains visible after exit. For interactive
view controls, start the keyboard service before launching without a count.

```sh
echo start hid-srv > /proc/svc
glgears
```

Use the arrow keys in the QEMU window to rotate the view and Q or Esc to
quit. Without `/dev/kbd`, type `q` and Enter in the serial console to quit.
Use a positive frame count for automation. Type `exit` in the shell to shut down.

## Interpreting the output

- `--info` prints the driver, dimensions, capabilities, GL version and extensions, then exits.
- `--size width height` selects a window in pixels. By default the window
  covers the display. A smaller window leaves the rest of the display intact.
  The dimensions in the startup line describe the window. HDMI timing stays
  the same.
- `--once` is equivalent to `1`. `--stress 1` uses 20, 10 and 10 teeth.
  Values 2 through 4 multiply all three tooth counts.
- `--vsync` requests synchronized presentation. Driver support varies.
  `double=1` means libGL alternates between two buffers. The driver can
  switch scanout or copy each frame. Software rendering can use a RAM
  buffer even with `double=0`.
- Every five seconds and on completion the demo prints frame count, elapsed
  milliseconds, FPS, milliseconds per frame and successful DRM command stream
  submissions per frame. Look for `[glgears] done rendered=600` on a full run.
  Compare runs with the same driver, resolution, stress, vsync and host settings.
  Timing includes emulation and presentation. There is no FPS pass threshold.

The GL recorder supports 64 list names sharing 64 blocks of 128 operations.
A replacement needs space alongside the previous list until `glEndList`.
Pool exhaustion reports `GL_OUT_OF_MEMORY` and preserves the previous list.
