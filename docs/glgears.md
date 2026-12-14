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
make test-gl-lists
make -j8 ARCH=x86_64 INTERACTIVE=1 GUI=0 build/x86_64-efi/esp/EFI/BOOT/BOOTX64.EFI
python3 scripts/test-glgears.py
```

The host test checks replay beyond 256 operations, failed replacement,
compile-and-execute and block reuse. It needs no guest or graphics device.
The Python test copies the EFI image into a temporary boot directory and
starts QEMU with 512 MiB RAM. It needs no disk image, display or render node.
Set `OVMF` to your firmware code file if auto-detection fails, for example
`export OVMF=/usr/share/OVMF/OVMF_CODE_4M.fd`.

The runner waits up to 60 seconds for each shell prompt. It starts the GPU
service once and runs `--info`, `--once`, two frames at maximum stress with
vsync requested, and 600 normal frames in the same guest. Check the exit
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
The serial checks do not verify pixel output.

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
glgears --once
glgears 600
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
- `--once` is equivalent to `1`. `--stress 1` uses 20, 10 and 10 teeth.
  Values 2 through 4 multiply all three tooth counts.
- `--vsync` requests synchronized presentation. Driver support varies.
  `double` describes page flipping. Software rendering can use a RAM buffer even with `double=0`.
- Every five seconds and on completion the demo prints frame count, elapsed
  milliseconds, FPS, milliseconds per frame and successful DRM command stream
  submissions per frame. Look for `[glgears] done rendered=600` on a full run.
  Compare runs with the same driver, resolution, stress, vsync and host settings.
  Timing includes emulation and presentation. There is no FPS pass threshold.

The GL recorder supports 64 list names sharing 64 blocks of 128 operations.
A replacement needs space alongside the previous list until `glEndList`.
Pool exhaustion reports `GL_OUT_OF_MEMORY` and preserves the previous list.
