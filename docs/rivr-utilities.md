# Rivr utilities on krnl

On targets with Rivr support, the [Makefile](../Makefile) builds every
top-level command under the pinned `rivr/tests/tools` directory. At this
revision the image contains 162 shared commands. The shared versions of
`env`, `ping` and `nslookup` are the defaults. Native versions of `chgrp`,
`chown`, `df`, `id`, `ifconfig`, `swapon` and `top` remain available under
their existing names. Run the shared versions as `chgrp-rivr`,
`chown-rivr`, `df-rivr`, `id-rivr`, `ifconfig-rivr`, `swapon-rivr` and
`top-rivr`. For example, the native `ifconfig` handles IPv6 and the native
`swapon` accepts an explicit size. The ext2 partition grows from 32 to
48 MiB on these targets to leave room for the commands and test data.

## Build and run

Use krnl's LLVM toolchain, a host C++17 compiler, GNU Make, Python 3, e2fsprogs and the QEMU system emulator for the target. From the krnl checkout, run

```sh
git submodule update --init rivr
make -j8 ARCH=x86 run-sh
```

The disk root provides `/bin`. With a tmpfs root, mount the disk at `/ext2` and use `/ext2/bin`. The Rivr shell binds missing `/bin`, `/usr` and `/lib/rivr` paths to the corresponding disk directories. Both layouts support executable scripts starting with `#!/bin/sh` or `#!/usr/bin/env sh` and native compilation with `import std;`. Select the disk program explicitly when a shell built-in has the same name, such as `date`, `pwd` or `test`. Try these at the guest prompt.

```sh
awk 'BEGIN {print 42}'
printf 'banana\napple\nbanana\n' | sort -u
seq 1 4 | xargs -n 2 echo
/ext2/bin/date +%F
vi /ext2/notes.txt
```

At the end of a line, press Tab repeatedly to cycle through matching commands or paths. For example, type `ls /` and press Tab twice to select `/dev/` after `/boot/`. Type another character to start a new search inside the displayed directory. If only one directory matches, another Tab completes its first entry.

In the serial editor, press `i` to insert text, then Esc and `:wq` followed by Enter to save and quit.

### Scratch files

Use `$TMPDIR` (`/ext2/tmp`) for scratch files. It lives on the disk image, so files can survive a reboot. Remove them when you're done.

```sh
echo "blah blah" > "$TMPDIR/afile"
cat "$TMPDIR/afile"
rm "$TMPDIR/afile"
```

`/tmp` is in memory, takes at most half of it, and is empty after a reboot. The shell prints the destination and an error if output redirection fails. Run `echo $?` immediately afterwards to see the exit status.

## Additional utilities

| Commands | Supported use and limits |
| --- | --- |
| `less`, `more`, `reset` | Page through a named file or piped output on the serial console with Space and quit with `q`. Use `reset` to restore terminal settings. |
| `hostname`, `killall`, `pgrep`, `pkill` | Read the fixed host name and match or signal processes by their names and UIDs in `/proc/taskstats`. Changing the host name needs a setter. Names are cut after 31 bytes, start times give the order only, and the runtime lacks full command lines. |
| `jq`, `shuf`, `make` | Filter JSON, shuffle input and run makefile recipes through the krnl shell. |
| `rsync` | Synchronize files locally, through a remote shell (`rsync -e ssh SRC host:DEST`, also as its server) and with an rsync daemon (`rsync://host/module/path`), protocols 30 and 31. The runtime cannot preserve arbitrary timestamps with `-t`, so add `-c` to skip unchanged files on a later run. |
| `shred`, `strip`, `zip` | Overwrite file contents, strip ELF files and create ZIP archives. |
| `mkswap` | Write a swap header to a file. Activating swap requires VM support. |
| `truncate` | Resize regular files on ext2. Growth reads as zeros. The stat format limits sizes to 268,435,455 bytes and filesystem limits can be lower. |
| `ntpdate` | Query an IPv4 NTP server or set the guest clock. Use `-q` or `-d` for read-only queries, `-p` for a custom UDP port and `-t` for the timeout in seconds. The guest real-time clock has whole-second resolution. |
| `uptime` | Read uptime and one-, five- and fifteen-minute runnable task averages. The kernel samples every five seconds. |
| `time`, `timeout` | Measure elapsed time and combined child CPU time, or signal a command after a deadline. The scheduler counts 10 ms ticks and has no user/system split. |
| `watch` | Run a command repeatedly using the krnl shell. Its output is buffered per iteration. |

A final `more` or `less` reads the pipeline on standard input and keys from `/dev/cons`. The shell lets the pager draw directly on the console. Redirected pagers and pagers in the middle of a pipeline pass the data through without waiting for keys.

```sh
ls -lh /ext2/bin | less
mount |more
seq 1 100 | more | wc -l
truncate -s 17K /ext2/tmp/sample
time -p sleep 1
timeout 1 sleep 5
watch -c 3 uptime
```

### UDP and time synchronization

With networking configured, use `ntpdate -q pool.ntp.org` to query a server. Omit `-q` to step the guest clock. An IPv4 address also works. The client checks the replying address, port and echoed timestamp before accepting the time.

Each open of `/net/udp/datagram` allocates a socket from the UDP connection table, sized at start-up from available memory and shared with the existing `/net/udp/clone` interface. Closing the last descriptor releases the slot. Reads and writes use shared memory. A data record contains four IPv4 address bytes, a two-byte port, a two-byte payload length and up to 1,472 payload bytes, all integers in network byte order. The address is the destination on write and the sender on read. A one-byte read probes readiness without consuming data. A read shorter than the record returns the truncated datagram, with the length field set to the bytes delivered, and discards the rest. A one-byte write toggles limited broadcast. Six-byte reads and writes query and bind the local address and port. Rivr polls the receive queue at 10 ms intervals. Fragmented datagrams and IPv6 are outside this adapter.

## Runtime limits

Compilation and installation do not establish every operating-system
feature a tool needs. The shared `mknod` supports FIFOs only. Check the
guest report for tested behavior. The root-changing
utilities require the kernel's private root operation and `mkfifo`
requires kernel and filesystem FIFO support.

## The original 47 additions

| Group | Commands |
| --- | --- |
| Text and comparisons | `awk`, `cmp`, `column`, `comm`, `diff`, `diffstat`, `expand`, `fmt`, `fold`, `join`, `paste`, `patch`, `rev`, `sed`, `split`, `tac`, `tsort`, `unexpand` |
| Data, archives and binaries | `base64`, `cksum`, `cpio`, `dd`, `file`, `gzip`, `readelf`, `shasum`, `strings`, `xxd` |
| Paths and files | `basename`, `dirname`, `install`, `mktemp`, `pwd`, `readlink`, `realpath` |
| Calculation, time and shell tools | `bc`, `cal`, `clear`, `date`, `expr`, `printenv`, `printf`, `seq`, `test`, `vi`, `xargs`, `yes` |

## What needed extra krnl support

The shared commands use the same `--target <isa>-krnl -Os` rule. The applications use Rivr's krnl standard library and its native SQE/CQE ring calls.

| Commands or use case | Support added in krnl |
| --- | --- |
| `awk`, `printf`, `sed`, `expr`, `xargs` and other quoted commands | The shell and `kSpawnArgv` pass separate arguments, including empty strings. Disk ELFs receive an initial argument and environment vector. Text arguments still work for boot modules and `/proc/args`. |
| `printenv`, `xargs`, `mktemp` | Disk programs inherit the shell environment, including `PATH` and `TMPDIR`. `/proc/env` holds it as `NAME=value` strings that end in NUL each, so values keep their spaces. |
| `yes` and commands used in pipelines | The kernel reserves standard descriptors for disk ELFs and reports a closed pipe reader. The shell supports binary pipelines, input redirection and output redirection. |
| `cksum`, `cmp`, `cpio`, `dd`, `gzip`, `install`, `patch`, `split`, `vi` and other file I/O | The optional `kSqeFlagWaitReply` returns the server's byte count, EOF or error before Rivr reuses a shared page. The ext2 and console servers release the previous client mapping when switching buffers. |
| `mktemp`, `install` | Exclusive creation and file/directory creation modes on ext2. |
| `readlink`, `realpath`, `test` and symbolic links in archives | No-follow stat, link-target queries and link resolution on ext2 and tmpfs. Links lead into other mounts as well ([mounting.md](mounting.md#symbolic-links)). |

The Rivr submodule supplies the runtime changes. The i386 entry point skips krnl's startup words to reach `argc`. The runtime reads existing clock, working directory and console endpoints for `date`, `cal`, `pwd` and `vi`. It uses `kSpawnElfBuf` and `kWait` for `xargs`, which splits batches to fit the argument limits. Smaller buffers keep `base64`, `seq`, `tac`, `gzip` and buffered streams within the guest's memory limits.

## System settings and diagnostics

`hostname` and `uname` read the running kernel through `kUname`. Only UID 0
can change the hostname. Names are 1–64 bytes without spaces or control
characters. The setting lasts until reboot. The command does not edit
`/etc/hostname`. A timed `nc` connection polls the data descriptor for
a completed handshake. The guest checks include a 150 ms timeout on an
unanswered address in QEMU user networking.

`groups` and `id-rivr` use the same group database. `renice` supports
process IDs, and `tty` identifies the terminal on standard input.
`logger` needs write permission on `/dev/klog`. `vmstat` shows memory
and task counters. `iostat` shows cumulative block cache counters.
Both accept a sample interval and count. `flock [-snx] FILE COMMAND...`
holds a process record lock on tmpfs or ext2 until the command exits.
Use `-s` for shared access or `-n` to fail immediately on contention.

## Checksums and compression

The installed `sha224sum`, `sha256sum`, `sha384sum` and `sha512sum` names
select algorithms in `shasum`. The native `zstd` filter uses krnl's
existing filesystem codecs. Compression emits independent frames of up
to 128 KiB. Decompression buffers a frame and does not load external
dictionaries. Use `zstd -c FILE >FILE.zst` and `zstd -dc FILE.zst`.

For x86-64, add `EXTRA_CODECS=1` to the image or test build for `xz`
and `bzip2`. These filters also accept `-c`, `-d`, a file or standard
input, and always write to standard output. They leave the input intact.
The optional build requires CMake, curl, tar and sha256sum. It downloads
the pinned Debian source archives for XZ Utils 5.8.1 and bzip2 1.0.8,
verifies their SHA-256 digests and builds liblzma and libbz2 code against
krnl's libc. To build offline place the archives named in
[build-codecs.sh](../scripts/build-codecs.sh) under `build/x86_64/codecs/`.
The default build needs neither archive.

## Tested behavior and remaining limits

- **Ownership and timestamps** — On ext2 as root, `install -p -o 41 -g 42 -m 640` preserves the source modification time and sets the requested numeric owner, group and mode.
- **Console** — `vi` uses the serial console and an 80 × 24 fallback. Resizing and sustained PTY workloads need further testing.
- **Arguments and paths** — The guest tests pass 20 data arguments to `printf`, create a relative path longer than 64 bytes and run a seven-stage pipeline. The kernel's `kPathMax` is 4096 bytes including the terminator. Individual services can impose shorter limits.
- **Resources** — A 2 MiB gzip round trip is tested. These cases establish working examples only. Tools that buffer an entire input can still exhaust memory.

- **MIPS64** — The binaries cross-build. The GXemul target needs a disk attachment or another way to load the populated ext2 image before it can run the pack.

## Filesystem space and loop devices

`df-rivr` uses `kStatMount` to resolve the filesystem for an existing
path, following symbolic links across mounts. The target mount's
`.fsinfo` record identifies tmpfs as `0x01021994` and ext2 as `0xef53`.
Without arguments it reports
the current root. This works with ext2 at either `/` or `/ext2`.

The userspace `loop-srv` server exposes `/dev/loop.ctl`, `/dev/loop.ino` and `/dev/loop.ids`
so root can find, attach and detach file-backed devices. For example, in a
guest with a writable current directory and no active mappings, run

```sh
truncate -s 4M image
losetup -f
losetup /dev/loop0 image
losetup -a
losetup -d /dev/loop0
```

`loop-srv` retains the open backing file descriptor across renames and
process exit. `/dev/loop.ctl` lists active mappings and `/dev/loop.ids`
reports each backing filesystem and inode so `fsck.ext2 -y` can check whether a
regular image is currently attached. The exposed range extends from the
byte offset (`-o`, default zero) to the file size at attachment. `-r`
prevents writes. An open device cannot be detached. Multiple read-only
attachments may share an image. A writable attachment requires sole use of its byte range.

For an ext2 image, run `mount -o loop -t ext2 image DIR` or use
`mount -r image DIR` for automatic detection with read-only access.
Init reserves a specific slot and releases its mapping on `umount DIR`.
If another process still has the device open, close it and retry unmount.
Manually attached devices remain available after unmount until detached
with `losetup -d`. Paths sent through init must fit its command buffer
and cannot contain whitespace.

`lsblk` lists disks, partitions and attached loop devices. `blkid` can
read ext, FAT, exFAT, XFS and Btrfs signatures. `findmnt -T PATH`
selects the enclosing mount.

`fsck.ext2 DEVICE` and `fsck.ext2 -n DEVICE` check classic ext2 without
writing. The checker follows direct and single, double and triple indirect
pointers, including sparse files. It checks the directory graph separately
so that hard links count as references to the same inode.

On an offline volume, `fsck.ext2 -y DEVICE` rebuilds the block bitmap and
sector counts from surviving pointers. It restores missing inode bits for
named files, reserved bits, bitmap padding, free counts and per-group
directory counts. It corrects entry types, removes dangling references,
repairs the standard `.` and `..` slots and recomputes link counts.

An allocated file or disconnected directory tree with no surviving parent
entry is linked under `/lost+found/#<inode>`. For example, check
`/lost+found/#12` after remounting to inspect a recovered inode 12.
The checker can create a missing recovery directory if free space permits.
It preserves names inside recovered trees. It cannot restore an original
name that was lost, infer missing block pointers or undelete files.

Shared blocks, invalid pointers, ambiguous directory records, multiple
directory parents, cycles, name collisions or insufficient directory space
stop repair before writes. Indexed directories, external attribute blocks
and journals are unsupported. All groups are checked before changes are
written, flushed and verified by a second scan.

Back up first. Unmount the device and stop other writers. For a regular
image, detach its loop device before repairing the file directly.
`fsck.ext2 -y` checks `/dev/loop.ids` and requires a definite negative
match before modifying a regular image file.
The checker holds an exclusive file lock across the query and repair.
The loop service checks for a conflicting lock before accepting an image.
An unavailable or incompatible identity listing stops repair. The snapshot
starts with `loop-ino 1`, contains one decimal filesystem ID and inode
pair per attachment separated by a space, and ends with `end`. Each
record, including the last, ends with a newline. Older tools can still
read the inode-only listing at `/dev/loop.ino`.
Rollback on write or verification failure is best effort. Power loss
can leave a partial repair. Exit status is 0 for consistent metadata,
1 for a successful repair, 4 for uncorrected errors, 8 for unsupported
formats or operational failure and 16 for invalid arguments.

To inspect a file containing an existing filesystem, `mount` can attach
a regular image automatically (or with `-o loop`, optionally with
`offset=BYTES` for a partitioned image) and auto-detect the filesystem
type; `umount` detaches the loop device automatically:

```sh
mkdir /mnt/demo
mount -r image /mnt/demo                 # auto-loop + auto-fs
mount -o loop,ro,offset=1M disk.img /mnt/demo
umount /mnt/demo                         # detaches loop device
```

Or attach manually with `losetup` to inspect or repair first:

```sh
losetup /dev/loop0 image
blkid /dev/loop0
fsck.ext2 -n /dev/loop0
mkdir /mnt/demo
mount -r -t ext2 /dev/loop0 /mnt/demo
findmnt -T /mnt/demo
umount /mnt/demo
losetup -d /dev/loop0
```

Device mounts go through init and are visible system-wide. The caller
must have UID 0 and either `kCapSuper` or both `kCapSpawn` and `kCapBind`.
Use `-r` for read-only access. The volume service accepts mount points
of up to 63 bytes without whitespace. Unmount waits for the writable
filesystem service to flush and release its claim before returning.

## Bind mounts

Use the matching rivr shell and utilities with a kernel supporting
`kBindMount` (opcode 78) and `kRoot` (opcode 77). The shell establishes a namespace that its
children inherit. A root process with `kCapBind` can add or remove
session mounts. Ordinary Plan 9 binds still copy on write. Separate
login sessions do not share these changes.

```sh
mount --bind /etc /settings
mount
cat /settings/hostname
umount /settings
```

A bind redirects a path prefix. Binding `/` to `/rootview` makes
`/rootview/proc/version` resolve to `/proc/version`, including the kernel's
virtual filesystem. The source must exist. The destination
can be a new alias or cover an existing path, which reappears on detach.
The kernel resolves relative paths against the caller's working directory.
Duplicate or overlapping mountpoints fail. Only active session bindings
can be detached through this interface. The guest lists them in
`/proc/mounts` with the `bind` option.

These bindings do not mount block devices. They do not support changing
mount flags, forced or lazy detach, or changes inside a private root.
The NFS service still handles its own `/nfs` control requests.

## Guest checks

Run `make -j8 ARCH=x86_64 test-rivr-tools` to build a disposable disk
and boot two QEMU snapshots. With split OVMF firmware, provide both
`OVMF=/usr/share/OVMF/OVMF_CODE_4M.fd` and
`OVMF_VARS=/usr/share/OVMF/OVMF_VARS_4M.fd`. The variables drive also
uses a snapshot. The test uses two virtual CPUs and QEMU user networking.
The guest checks include successive HTTP requests to a local `webling`
listener, filesystem space queries on files and directories, and
read-only and writable loop devices. Host fixtures listen on loopback.
The guest reaches them via QEMU's host address. DHCP uses a private
port and dry-run mode. SSH, SCP and
sshd checks stop at protocol identification, and the SFTP server check
negotiates a version. These checks do not test login or file transfer.

The [runner](../scripts/test-rivr-tools.py) compares staged executables
against build outputs, checks the executable inventory in both guests
and runs the pinned `krnl-*.sh` scripts. Test-only hard links in
`/etc/rivr-tests` select the shared commands during these checks without
changing the normal PATH. The scripts declare 26 commands with `# checks:`.
The [additional cases](../scripts/rivr_cases.py) exercise the remaining
136 by installed path, including names with a `-rivr` suffix. They check
exit status, output or effects on the disposable disk. Both layouts
check the exact bytes of `printf` fields containing escapes and NULs
and GNU seven-column count padding from `uniq -c`. Additional cases cover interpreter
arguments, nesting limits, interrupted waits, ignored signals across
exec and native compilation. The metadata checks restore numeric owners
and modes as root, and verify modification times for `cp -a`, `tar -x`
and `cpio -im`. Symlink metadata changes are skipped on krnl to avoid
changing the target. A standalone `%` in a command
template selects the installed executable. Format strings such as
`%.3b` pass through unchanged. Add a check in either place for each
new tool.

`build/x86_64/rivr-tools.md` records each tool's build, installed name
and results for both layouts. Missing coverage and unexpected failures
fail the run. A failed shell suite marks its group as failed. Known
failures matching the recorded status and output appear as XFAIL.
Use `RIVR_STRICT=1 make ARCH=x86_64 test-rivr-tools` to fail on these
too. On x86-64, `test-rivr` runs these checks first.

Run `make -j8 ARCH=x86 test-rivr`. The [serial test](../scripts/test-rivr.py) exercises the original 47 additions and the 20 additional utilities. It checks exit codes and output, advances and quits both pagers, saves a file in `vi`, and repeats a checksum beyond the kernel's 64 shared-memory slots. It uses a QEMU snapshot of a dedicated test image. That image includes `udptest` for loopback checks of datagram boundaries, sender addresses, binding and polling. With QEMU user networking the suite also runs a local NTP responder on the host loopback interface to check queries, timeouts, mismatched replies, socket reuse and guest clock updates.

The same target supports `x86_64`, `aarch64`, `riscv64` and `ppc`. For x86_64, set `OVMF` to the local firmware path if needed, for example `make -j8 ARCH=x86_64 OVMF=/usr/share/OVMF/OVMF_CODE_4M.fd test-rivr`.

## Socket, descriptor and FIFO interfaces

Rivr builds that include `ss`, `lsof` and `mkfifo` can use these interfaces.

- Reading `/dev/net/sockets` takes a snapshot of TCP and UDP endpoints without opening conversation files or consuming data. Each line gives protocol and IP version, state, local address and port, then peer address and port, as in `tcp4 LISTEN 127.0.0.1 32109 0.0.0.0 0`.
- `/proc/PID/fdinfo` returns NUL-terminated records containing a decimal descriptor, a space and its name. `lsof` checks both literal names and resolved file operands. Paths reflect the open operation and can become stale after a rename or unlink. Anonymous descriptors have labels such as `pipe-r`. The existing `/proc/PID/fds` format is unchanged.
- `FileControl::kMkfifo` creates a named pipe using the permissions in `FileAttributes::mode`. Opens of the same inode on a mount share a pipe until the last endpoint closes. A blocking open waits for the opposite endpoint. With `kOpenNonBlock`, a reader opens immediately and a writer without readers gets `kErrNoXio`. Opening for both reading and writing succeeds immediately.
  A reader reports `kPollHup` only after it has had a writer and the last writer closes. A new reader starts with its own connection history.

## Private roots

The shared Rivr commands `chroot`, `switch_root` and `pivot_root` use
`kRoot`. The caller must have UID 0 or `kCapSuper`. The kernel checks
the directory in `addr/len`, changes the process's view of the root and
sets its working directory to `/`. Existing descriptors remain open.
Children inherit this view. Changing it leaves the parent unchanged.

For a pivot, `aux[0]/aux[1]` names the place for the old root, relative
to the original working directory or absolute in the original tree.
The kernel follows symbolic links in both paths before checking that
both are directories and the old root's location is strictly below the
new root. For example, with `/mnt/new/old` prepared,
`pivot_root /mnt/new /mnt/new/old -- /bin/sh` runs the new shell with
the original tree visible at `/old`. Without a command, the change
ends with the utility. Root mappings use paths in the namespace, so
renaming their backing directories can change what they resolve to.
They do not provide a security sandbox.
