# Rivr utilities on krnl

The disk image includes `less`, `more` and `reset` in `/ext2/bin`.

## Build and run

Use krnl's LLVM toolchain, a host C++17 compiler, GNU Make, Python 3, e2fsprogs and the QEMU system emulator for the target. From the krnl checkout, run

```sh
git submodule update --init rivr
make -j8 ARCH=x86 run-sh
```

The interactive shell starts with ext2 mounted and `/ext2/bin` on its search path. Select the disk program explicitly when a shell built-in has the same name, such as `date`, `pwd` or `test`. Try these at the guest prompt.

```sh
awk 'BEGIN {print 42}'
printf 'banana\napple\nbanana\n' | sort -u
seq 1 4 | xargs -n 2 echo
/ext2/bin/date +%F
vi /ext2/notes.txt
```

At the end of a line, press Tab repeatedly to cycle through matching commands or paths. For example, type `ls /` and press Tab twice to select `/dev/` after `/boot/`. Type another character to start a new search inside the displayed directory. If only one directory matches, another Tab completes its first entry.

In the serial editor, press `i` to insert text, then Esc and `:wq` followed by Enter to save and quit.

A final `more` or `less` reads the pipeline on standard input and keys from `/dev/cons`. The shell lets the pager draw directly on the console. Redirected pagers and pagers in the middle of a pipeline pass the data through without waiting for keys. Try `mount |more` or `seq 1 60 | less`. Press Space to advance and `q` to quit.

### Scratch files

Use `$TMPDIR` (`/ext2/tmp`) for scratch files. It lives on the disk image, so files can survive a reboot. Remove them when you're done.

```sh
echo "blah blah" > "$TMPDIR/afile"
cat "$TMPDIR/afile"
rm "$TMPDIR/afile"
```

The RAM-backed `tmpfs-srv` exposes only `/tmp/note` for mount, cross-core I/O and recovery tests. Creating other files under `/tmp` fails. The shell prints the destination and an error if output redirection fails. Run `echo $?` immediately afterwards to see the exit status.

## The 47 additions

| Group | Commands |
| --- | --- |
| Text and comparisons | `awk`, `cmp`, `column`, `comm`, `diff`, `diffstat`, `expand`, `fmt`, `fold`, `join`, `paste`, `patch`, `rev`, `sed`, `split`, `tac`, `tsort`, `unexpand` |
| Data, archives and binaries | `base64`, `cksum`, `cpio`, `dd`, `file`, `gzip`, `readelf`, `shasum`, `strings`, `xxd` |
| Paths and files | `basename`, `dirname`, `install`, `mktemp`, `pwd`, `readlink`, `realpath` |
| Calculation, time and shell tools | `bc`, `cal`, `clear`, `date`, `expr`, `printenv`, `printf`, `seq`, `test`, `vi`, `xargs`, `yes` |

## What needed extra krnl support

The [Makefile](../Makefile) builds every command from the pinned Rivr submodule's `tests/tools` using the same `--target <isa>-krnl -Os` rule. The applications use Rivr's krnl standard library and its native SQE/CQE ring calls.

| Commands or use case | Support added in krnl |
| --- | --- |
| `awk`, `printf`, `sed`, `expr`, `xargs` and other quoted commands | The shell and `kSpawnArgv` pass separate arguments, including empty strings. Disk ELFs receive an initial argument and environment vector. Text arguments still work for boot modules and `/proc/args`. |
| `printenv`, `xargs`, `mktemp` | Disk programs inherit the shell environment, including `PATH` and `TMPDIR`. |
| `yes` and commands used in pipelines | The kernel reserves standard descriptors for disk ELFs and reports a closed pipe reader. The shell supports binary pipelines, input redirection and output redirection. |
| `cksum`, `cmp`, `cpio`, `dd`, `gzip`, `install`, `patch`, `split`, `vi` and other file I/O | The optional `kSqeFlagWaitReply` returns the server's byte count, EOF or error before Rivr reuses a shared page. The ext2, KPFS and console servers release the previous client mapping when switching buffers. |
| `mktemp`, `install` | Exclusive creation and file/directory creation modes on ext2 and KPFS. |
| `readlink`, `realpath`, `test` and symbolic links in archives | No-follow stat, link-target queries and relative link resolution on ext2. KPFS also provides a link-target query. |

The Rivr submodule supplies the runtime changes. The i386 entry point skips krnl's startup words to reach `argc`. The runtime reads existing clock, working directory and console endpoints for `date`, `cal`, `pwd` and `vi`. It uses `kSpawnElfBuf` and `kWait` for `xargs`, which splits batches to fit the argument limits. Smaller buffers keep `base64`, `seq`, `tac`, `gzip` and buffered streams within the guest's memory limits.

## Remaining limits

- **Ownership and timestamps** — `install` rejects `-o`, `-g` and `-p`. The filesystem API needs ownership changes and arbitrary timestamp updates for these options. Do not rely on archive extraction to restore all host metadata.
- **Console** — `vi` uses the serial console and an 80 × 24 fallback. Terminal resizing and full PTY control are outside this port. For filters, supply a file, a pipe or `<` redirection.
- **Arguments and paths** — The interactive line holds 127 bytes. Each disk process gets up to 15 arguments including the program name, totaling at most 128 bytes with NUL terminators. Pipelines support four stages. The kernel resolves paths in a 64-byte buffer. Directory listings and the inherited environment are whitespace-delimited.
- **Resources** — The ELF loader accepts at most 160 KiB per executable. A single heap mapping is limited to 256 KiB. Commands that buffer an entire input, including `xargs` and `vi`, can run out of memory on large files.
- **MIPS64** — The binaries cross-build. The GXemul target needs a disk attachment or another way to load the populated ext2 image before it can run the pack.

## Guest checks

Run `make -j8 ARCH=x86 test-rivr`. The [serial test](../scripts/test-rivr.py) runs all 47 additions, checks exit codes and output, saves a file in `vi`, and repeats a checksum beyond the kernel's 64 shared-memory slots. It uses a QEMU snapshot of a dedicated test image. It covers representative operations for each command, not every option.

The same target supports `x86_64`, `aarch64`, `riscv64` and `ppc`. For x86_64, set `OVMF` to the local firmware path if needed, for example `make -j8 ARCH=x86_64 OVMF=/usr/share/OVMF/OVMF_CODE_4M.fd test-rivr`.
