# Building and Running Piglit on krnl

Copyright (C) 2026 René Rebe <rene@exactco.de>

How to cross-compile upstream Mesa Piglit (`libpiglitutil_gl.a`, `shader_runner`, and GL 1.0–2.1 C
tests) against krnl's freestanding `libGL.a`, `libc.a`, `libcxx.a`, and `libusr.a`, and run tests
under headless QEMU VirGL or on bare-metal hardware over NFS.

## 1. Prerequisites

1. **krnl userspace libraries** built for the target architecture (`x86_64` or `x86`):
   ```bash
   make -j$(nproc) ARCH=x86_64 all
   ```
   This produces `build/<arch>/{libGL.a,libc.a,libcxx.a,libusr.a}` (and for QEMU runs, the base
   ext2 root tree in `build/<arch>/image/ext2root`).
2. **Upstream Piglit source checkout** (default: `PIGLIT_SRC=/home/ai/src/krnl/piglit.git`):
   ```bash
   git clone --depth 1 https://gitlab.freedesktop.org/mesa/piglit.git piglit.git
   ```
3. **Dispatch table generator** (`piglit-dispatch-gen.c` / `piglit-util-gl-enum-gen.c`):
   `scripts/build-piglit.sh` reuses pre-generated files in `PIGLIT_GEN` (default `objs/piglit-gen`)
   if present, or runs `tests/util/gen_dispatch.py` using `PIGLIT_VENV` (a Python venv with `mako`
   and `numpy` installed, default `objs/piglit-venv`).

## 2. Building Piglit for krnl

Run [scripts/build-piglit.sh](../scripts/build-piglit.sh):

```bash
ARCH=x86_64 ./scripts/build-piglit.sh
```

Environment overrides:

| Variable | Default | Purpose |
|---|---|---|
| `ARCH` | `x86_64` | Target architecture (`x86_64` or `x86`) |
| `KRNL_ROOT` | repo root | Path to krnl build tree (`build/<arch>/lib*.a`) |
| `PIGLIT_SRC` | `<repo>/piglit.git` | Upstream Piglit checkout |
| `PIGLIT_GEN` | `<repo>/objs/piglit-gen` | Generated GL dispatch/enum C sources |
| `PIGLIT_VENV` | `<repo>/objs/piglit-venv` | Python venv for `gen_dispatch.py` |
| `OUT_DIR` | `build/<arch>/piglit` | Output directory (`libpiglitutil_gl.a`, `bin/*`) |
| `PIGLIT_SUITE` | `all` | C test set: `all` (`gl-1.*`, `gl-2.*`, `general`, `texturing`, `fbo`, and the `tests/spec` directories of the extensions libGL advertises), `gl1` (`gl-1.*`, `general`), or `quick` (16 starter tests) |
| `JOBS` | `$(nproc)` | Parallel compile/link jobs |

Built ELF binaries are written to `build/<arch>/piglit/bin/`, including `shader_runner` and the
selected GL 1.0–2.0 C tests (`gl-1.0-scissor-clear`, `gl-1.0-scissor-offscreen`,
`gl-1.0-simple-readbuffer`, `gl-1.0-blend-func`, `gl-2.0-vertex-program-two-side`, etc.).

> **Note:** After modifying `gpu/gl/` (`libGL.a`), rebuild krnl (`make ARCH=x86_64 all`) and re-run
> `scripts/build-piglit.sh` so Piglit binaries link against the updated `libGL.a`.

## 3. Running in Headless QEMU (VirGL)

[scripts/run-piglit-qemu.py](../scripts/run-piglit-qemu.py) packages `build/x86_64/piglit/bin/*`
and the requested `.shader_test` files into an ext2 disk image, boots krnl under headless QEMU with
`virtio-vga-gl` (EGL headless), and parses `PIGLIT: {"result": ...}` output over serial:

```bash
# Build the base ext2 root first if not already present:
make -j$(nproc) ARCH=x86_64 DISK_IMG=build/test-disk.img build/test-disk.img

# Run the default GLSL 1.10 shader_runner set + GL C tests:
python3 scripts/run-piglit-qemu.py
```

Common flags:
- `--shader-test <relpath>` (repeatable): run specific `.shader_test` files relative to `PIGLIT_SRC`
- `--bin <name>` (repeatable): restrict which GL C test binaries are included/run
- `--keep-disk <path>`: keep the generated ext2 disk image for manual inspection

## 4. Running on Bare-Metal Hardware (NFS)

Stage the built Piglit binaries and any `.shader_test` trees onto the NFS export (`/mnt` on the
dev host, mounted at `/nfs` on the target):

```bash
mkdir -p /mnt/x86_64/bin/piglit /mnt/x86_64/piglit
cp build/x86_64/piglit/bin/* /mnt/x86_64/bin/piglit/
cp -r piglit.git/tests/spec/glsl-1.10/execution /mnt/x86_64/piglit/glsl-1.10
sync
```

On the target (via `rshd` or serial console), ensure `nfs-srv` and `gpu-srv` are running, then run
individual GL C tests or `shader_runner` with `-auto`:

```sh
/nfs/x86_64/bin/piglit/gl-1.0-scissor-clear -auto
cd /nfs/x86_64/piglit/glsl-1.10/algebraic
/nfs/x86_64/bin/piglit/shader_runner glsl-algebraic-add-add-1.shader_test -auto
```

Each test prints a machine-readable `PIGLIT: {"result": "pass"|"fail"|"skip"}` line and exits.

### Whole lists over telnet

`scripts/piglit-rshd.cc` runs a list of tests on a machine with `rshd` enabled and records each result:

```bash
g++ -std=c++20 -O2 -Wall -Wextra -o tmp/piglit-rshd scripts/piglit-rshd.cc
tmp/piglit-rshd <host> <list> <outdir> 30 'svc start gpu-srv' 'svc start nfs-srv' \
    'echo mount <server> 2049 <export> > /nfs/ctl'
```

- The list has one test per line: a label, a tab, and the command line on the target.
- The arguments after the timeout in seconds are setup commands, run at the start and after
  a reboot.
- C tests that take arguments get them from piglit's `tests/opengl.py`; a test without its arguments has no result.
- `<outdir>/results.tsv` has one line per test: label, result, seconds, GPU draws and software draws (from
  `pipe_hw` / `pipe_sw` in `/dev/fb0/ctl`). Output of tests that did not pass is in `<outdir>/<n>.log`.
- Results beside piglit's own: `timeout`, `noexec` (the program did not start) and `noresult`.

## 5. Expected Failures

- `arb_separate_shader_objects/execution/vs-gs-linking`: the geometry shader reads `color1`, which the vertex
  shader does not write. The test expects the inputs to match the outputs by declaration order (Mesa's behaviour).
  Without location qualifiers, GL 4.6 core section 7.4.1 matches separable stage interfaces by name, and inputs
  without a matching output are undefined. The compiler keeps matching by name.
- `arb_gpu_shader5/interpolateAtOffset` and `interpolateAtSample`, also with `-nonconst`, on the software pipe only:
  (40, 215, 0) instead of (0, 255, 0). The tests compare with a plain input and expect that one at the pixel centre.
  The software pipe evaluates it at each sample, which GLSL 4.60 section 4.5 allows: an input with neither `centroid`
  nor `sample` "may be interpolated anywhere within the pixel and a single value may be assigned to each sample".
