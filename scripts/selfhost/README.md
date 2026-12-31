# Native x86-64 builds

The development disk contains an interactive krnl system, its full Rivr toolset,
sources under `/src`, and native makefiles. Once booted it needs
no host filesystem, network, Python, GNU make, GCC, Clang or LLVM.
The compiler uses krnl's own headers, C and C++ libraries and math routines.

## Prepare the seed on Linux

Run the host commands from the krnl repository root. Install the usual krnl
image build dependencies, GNU make, Git, Python 3, e2fsprogs and QEMU.

### Select the full Rivr toolchain

The default submodule pin predates the native build tools. Use a full Rivr
checkout in `rivr/` containing the [PE linker](https://github.com/rxrbln/rivr/pull/90),
[ELF linker](https://github.com/rxrbln/rivr/pull/91),
[assembler](https://github.com/rxrbln/rivr/pull/92),
[binary utilities](https://github.com/rxrbln/rivr/pull/93),
[freestanding compiler](https://github.com/rxrbln/rivr/pull/94) and
[Linux runtime](https://github.com/rxrbln/rivr/pull/95).
Apply [the integration changes](https://github.com/rxrbln/rivr/pull/96)
last. The integration branch alone lacks the six components.

Also use the Rivr make changes in `tests/tools/make.rv` and its matching
`lib/*/std/proc.rv` and `lib/std/proc.rv` modules. The seed needs pattern
rules, parallel builds, wildcard expansion and `--check-content`. Check
that `rivr/tests/tools/make.rv` contains this option before building.

If your checkout already contains these changes, skip to the seed build.
To assemble the toolchain and native make in a fresh checkout, run the following
with a Git identity configured for local merges. The commands stop if a PR
head has changed. They leave the submodule on a detached HEAD.

```sh
(
    set -e
    git submodule update --init rivr
    cd rivr
    git fetch origin main
    git switch --detach ff55aaed75de6bdcc5724e412cc54a97caaf8126
    while read -r number revision; do
        git fetch origin "refs/pull/$number/head"
        test "$(git rev-parse FETCH_HEAD)" = "$revision"
        git merge --no-edit "$revision"
    done <<'REVISIONS'
90 acb553235078069ba64c04ae43e1de93fd4d1883
91 b17a8a88281805e448b78bb8a71be81c1606df90
92 d8b528e73bc220d3264eb9284c372e2bfeb853f1
93 1d00e2fb27e80e812ec13cdd5d4f01c1951892e8
94 0d742abf32ae585e252c396fdaa62fad95aa5cbb
95 ae309eedd33c2bf6421209a99fddbcdab4aaf004
96 d7a00cecdfd5812fdb7460f4a4c600c02e74cd7c
REVISIONS
    # Native make is independent of the seven toolchain changes.
    git fetch https://github.com/snuffy22/rivr.git refs/heads/feature/native-make
    test "$(git rev-parse FETCH_HEAD)" = 11fc66bea1f4b772d3247a98b657c2adbd55cd74
    git merge --no-edit FETCH_HEAD
)
```

### Build and boot the development disk

Start with a host compiler built from that checkout at `rivr/build/rivr`.
For a fresh checkout, `make -C rivr -j8` builds it with the host C++ compiler.
To use an existing Rivr seed instead, follow the Linux bootstrap instructions
in Rivr's README. The krnl build script reuses an existing compiler, so
rebuild it after switching revisions.

```sh
rivr/scripts/krnl-x86-64.sh -j8 INTERACTIVE=1 \
    DISK_IMG=build/x86_64/test-disk.img all build/x86_64/test-disk.img
python3 scripts/selfhost/prepare.py build/selfhost/dev.img
scripts/selfhost/run.sh build/selfhost/dev.img build/x86_64-efi/krnl.bzImage
```

The launcher uses KVM when accessible and TCG otherwise. It attaches the
writable 1 GiB raw ext2 volume as `/dev/blk0` and gives the VM 3 GiB of
RAM. Use only one VM per disk.
The seed copies tracked krnl files from the working tree, the selfhost scripts
and the Rivr compiler, library and tool sources. It starts without compiler
objects, archives or boot payloads in the source build directory.

## Build in krnl

```sh
export PATH=/bin:/boot TMPDIR=/tmp
cd /src/krnl
make -j2 all
make -j2 dev
sync
```

* `make bootstrap` builds separate libraries and objects under `build/s1`
  and `build/s2`. The seed produces `build/stage1`, which produces
  `build/stage2`. Make compares both compilers and prints the target.
  Run `make selfhost` from `/src/rivr` for the same check.
* `make userspace` builds the full interactive system with stage 2,
  including a third copy of the compiler, and checks it against stage 2.
* `make kernel` builds the embedded boot programs, x86-64 kernel, 32-bit
  setup stub and EFI application. The boot outputs are
  `build/x86_64-efi/krnl.bzImage`, `krnl64.elf` and
  `esp/EFI/BOOT/BOOTX64.EFI` under that directory.
* `make all` (also `make rootfs`) builds the system and packages the
  64 MiB runtime filesystem at `build/x86_64/root.img`.
* `make dev` builds the system and packages `build/x86_64/dev.img`.
  Boot this disk with its matching bzImage to repeat the build. It contains
  rebuilt binaries and the current source tree, including new files and
  edits. The top-level `.git` and `build` directories are excluded.
  The installed Rivr modules point to the editable library in the source tree.
* `make clean` removes the entire build directory, including packaged images.

Run one packaging target at a time. Each uses a temporary loop device on
tmpfs and publishes the image after detaching it. Keep large temporary
files under `build/` or outside the source tree.

The guest uses `scripts/selfhost/Native.mk` installed as `/src/krnl/Makefile`
and reads `scripts/selfhost/system.mk` directly. Edit the latter to change
object lists and flags. Rivr tool and compiler source lists use wildcards.
The rules target the default interactive x86-64 configuration with no extra
firmware. The Linux makefile is retained as `Makefile.host`. Changes to
its source lists and flags need corresponding native rule updates.

The three builds keep separate state files under `build/`. Rivr make
checks recipe text, source contents and compiler-generated header dependencies
even when modification times are unreliable. Packaging runs on each request.
Use `make clean` after removing or renaming installed tools to clear stale
outputs.

## Verify from Linux

With the VM stopped, use a disposable development disk and a new output path.

```sh
(cd rivr && mkdir -p build/tools && build/rivr -Os tests/tools/make.rv -o build/tools/make)
python3 scripts/selfhost/test-rules.py
scripts/selfhost/test-mkbz.sh
python3 scripts/selfhost/test.py build/selfhost/dev.img build/selfhost/result
```

The rule test compares source and product lists with the host build.
The guest test checks the bootstrap, extracts both disks, adds and edits a
Rivr tool in the disposable input disk, runs `make clean`,
checks ext2 and boots the new kernel with each filesystem. The runtime test
runs hello, dynamic linking and a Rivr compilation. The development test
builds another development disk from a clean source tree and compares the
compiler, bzImage, ELF and EFI outputs byte for byte. Filesystem metadata
can differ. Allow extra time for software emulation with `--timeout SECONDS`.

To boot the extracted development system, run
`scripts/selfhost/run.sh build/selfhost/result/dev.img build/selfhost/result/krnl.bzImage`.
