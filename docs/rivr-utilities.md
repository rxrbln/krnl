# Rivr utilities on krnl

The standard disk image builds 114 commands from the pinned Rivr `tests/tools` directory. A krnl-specific Rivr implementation supplies `nslookup`, bringing coverage to 115 of 128 command names in `/ext2/bin`. The [Makefile](../Makefile) lists the shared commands in `RIVR_TOOLS` and the krnl-specific programs in `KRNL_RIVR_TOOLS`.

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

## Commands awaiting support

| Commands | Work needed |
| --- | --- |
| `mknod` | Support special inode types and device numbers in the filesystem and route opens to the correct service. Implement the runtime call. |
| `chroot`, `pivot_root`, `switch_root` | Add per-namespace root changes, root-relative path resolution and mount moves. Expose those operations and executable replacement to Rivr. |
| `losetup`, `swapon` | Provide file-backed loop devices with attach, status and detach operations. For swap, add VM backing-store management, paging and an activation interface. |
| `host` | Expose typed DNS queries and decoded records in the krnl network adapter, including reverse lookups and custom resolvers. |
| `dhclient` | Adapt interface MAC lookup to krnl and verify lease negotiation with the new UDP bind and broadcast support. |
| `gatling` | Support nonblocking TCP listeners, accept and data I/O, readiness polling and local endpoint queries in the network adapter and server. |
| `nice`, `nohup` | Wire PATH-based exec to `kExec`. Map priority changes to `kSetPrio` and hangup handling to `kSigAction`. |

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

## Remaining limits

- **Ownership and timestamps** — `install` rejects `-o`, `-g` and `-p`. The filesystem API needs ownership changes and arbitrary timestamp updates for these options. Do not rely on archive extraction to restore all host metadata.
- **Console** — `vi` uses the serial console and an 80 × 24 fallback. Terminal resizing and full PTY control are outside this port. For filters, supply a file, a pipe or `<` redirection.
- **Arguments and paths** — The interactive line holds 127 bytes. Each disk process gets up to 15 arguments including the program name, totaling at most 128 bytes with NUL terminators. Pipelines support four stages. The kernel resolves paths in a 64-byte buffer. Directory listings are NUL-delimited (directory entries end in `/`); the inherited environment is NUL-delimited NAME=value strings, so names and values keep their spaces.
- **Resources** — The ELF loader accepts at most 160 KiB per executable. A single heap mapping is limited to 256 KiB. Commands that buffer an entire input, including `xargs` and `vi`, can run out of memory on large files.
- **MIPS64** — The binaries cross-build. The GXemul target needs a disk attachment or another way to load the populated ext2 image before it can run the pack.

## Guest checks

Run `make -j8 ARCH=x86 test-rivr`. The [serial test](../scripts/test-rivr.py) exercises the original 47 additions and the 20 additional utilities. It checks exit codes and output, advances and quits both pagers, saves a file in `vi`, and repeats a checksum beyond the kernel's 64 shared-memory slots. It uses a QEMU snapshot of a dedicated test image. That image includes `udptest` for loopback checks of datagram boundaries, sender addresses, binding and polling. With QEMU user networking the suite also runs a local NTP responder on the host loopback interface to check queries, timeouts, mismatched replies, socket reuse and guest clock updates.

The same target supports `x86_64`, `aarch64`, `riscv64` and `ppc`. For x86_64, set `OVMF` to the local firmware path if needed, for example `make -j8 ARCH=x86_64 OVMF=/usr/share/OVMF/OVMF_CODE_4M.fd test-rivr`.
