#!/usr/bin/env python3
"""Exercise the installed Rivr programs through krnl's serial shell."""

import os
import re
import shutil
import signal
import socket
import struct
import tempfile
import threading
import subprocess
import sys
import time

from rivr_console import RivrConsole


def check_ntp(check):
    # QEMU user networking maps 10.0.2.2 to the host loopback interface.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind(("127.0.0.1", 0))
        port = server.getsockname()[1]
        server.settimeout(0.2)
        done = threading.Event()

        def respond():
            stamp = struct.pack("!II", 1767323045 + 2208988800, 0x80000000)
            index = 0
            while not done.is_set():
                try:
                    packet, peer = server.recvfrom(1500)
                except socket.timeout:
                    continue
                if len(packet) != 48 or packet[0] != 0x23:
                    continue
                index += 1
                if index == 2:
                    continue  # Deliberately miss the deadline.
                origin = bytes(8) if index == 3 else packet[40:48]
                reply = b"\x24\x02" + bytes(22) + origin + stamp + stamp
                server.sendto(reply, peer)

        worker = threading.Thread(target=respond)
        worker.start()
        try:
            check(f"ntpdate -d -p {port} gateway", b"version 4", rb"2026-01-02 03:04:0[56] UTC")  # T1/T4 have one-second resolution
            check(f"ntpdate -q -t 1 -p {port} 10.0.2.2", b"timed out", status=1)
            check(f"ntpdate -p {port} 10.0.2.2", b"reply does not match request", status=1)
            # More than eight queries require net-srv to recycle closed sockets.
            for _ in range(9):
                check(f"ntpdate -q -p {port} 10.0.2.2", rb"server 10\.0\.2\.2, stratum 2")
            # The pinned Rivr clock setter still targets the retired /proc/rtc.
            # Querying covers NTP independently of the RTC write path.
            check(f"ntpdate -q -p {port} 10.0.2.2", rb"server 10\.0\.2\.2, stratum 2")
        finally:
            done.set()
            worker.join()


def check_rsync(check):
    # A second rsync in the guest, started as by a remote shell.
    check(r"""printf 'shift\nexec sh -c "$*"\n' > /ext2/tmp/rsh""")
    check("seq 1 20000 > /ext2/tmp/seq")
    check("mkdir -p /ext2/tmp/rs/d")
    check("cp /ext2/tmp/seq /ext2/tmp/rs/d/seq")
    remote = "-e 'sh /ext2/tmp/rsh' --rsync-path=/ext2/bin/rsync"
    for flags in ("-r", "-rz", "-rc"):
        check(f"rsync {flags} {remote} /ext2/tmp/rs/ host:/ext2/tmp/up")
        check(f"rsync {flags} {remote} host:/ext2/tmp/up/ /ext2/tmp/down")
        check("cmp /ext2/tmp/seq /ext2/tmp/down/d/seq")
        check("rm -r /ext2/tmp/up /ext2/tmp/down")

    # Both directions with the host's rsync, if there is one.
    if not (rsync := shutil.which("rsync")):
        print("no rsync on the host: the daemon test is skipped")
        return
    with tempfile.TemporaryDirectory(dir="build") as root, socket.socket() as probe:
        root = os.path.abspath(root)
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
        probe.close()
        data = os.urandom(200000) + b"text\n" * 50000
        os.mkdir(f"{root}/files")
        with open(f"{root}/files/data", "wb") as file:
            file.write(data)
        with open(f"{root}/conf", "w") as file:
            file.write(f"use chroot = no\nlog file = {root}/log\n[files]\npath = {root}/files\nread only = no\n")
        daemon = subprocess.Popen([rsync, "--daemon", "--no-detach", "--address=127.0.0.1",
                                   f"--port={port}", f"--config={root}/conf"])
        try:
            url = f"rsync://10.0.2.2:{port}/files"
            check(f"rsync {url}/data /ext2/tmp/data")
            check(f"rsync -z --stats /ext2/tmp/data {url}/back", rb"files transferred: 1\n")
            with open(f"{root}/files/back", "rb") as file:
                if file.read() != data:
                    raise RuntimeError("rsync: the file sent back differs")
            with open(f"{root}/files/data", "ab") as file:
                file.write(b"more\n")
            check(f"rsync --stats {url}/data /ext2/tmp/data", rb"literal bytes: \d{1,4}\n")
            check("tail -n 1 /ext2/tmp/data", rb"\nmore\n")
        finally:
            daemon.terminate()
            daemon.wait()


def test_guest(command):
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, start_new_session=True) as guest:

        def check(line, *expected, status=0):
            # Run utility commands in a subshell so redirections are local
            # to the command and the interactive shell keeps its terminal.
            body, raw = console.command(f"({line})")
            if (actual := console.status()) != status:
                raise RuntimeError(f"{line}: expected status {status}, got {actual}: {raw[-1200:]!r}")
            for pattern in expected:
                if not re.search(pattern, body) and not re.search(pattern, console.signal_log(raw)):
                    raise RuntimeError(f"{line}: missing {pattern!r}\n{raw[-1200:]!r}")
            return body

        def check_df(args, path, header):
            body = check("/ext2/bin/df" + args, header)
            name = re.escape(path)
            row = re.search(rb"\n[^\s]+ +(\d+) +(\d+) +(\d+) +\d+% " + name + rb"\n", body)
            if not row:
                raise RuntimeError(f"missing df row for {path!r}: {body!r}")
            total, used, available = map(int, row.groups())
            if not total or used + available != total:
                raise RuntimeError(f"inconsistent df counters: {row.group()!r}")

        def check_tab(prefix, *lines, legacy=None):
            console.send(prefix)
            cycling = True
            for index, expected in enumerate(lines):
                console.send(b"\t")
                redraw = console.receive(5, b"\x1b[K")
                # The pinned shell expands the common prefix, then lists choices.
                if index == 0 and legacy and redraw.endswith(console.prompt + legacy[0]):
                    common, choices = legacy
                    console.send(b"\t")
                    listing = console.receive(5, b"\x1b[K")
                    if choices not in listing.splitlines() or not listing.endswith(console.prompt + common):
                        raise RuntimeError(f"Tab after {common!r}: unexpected choices {listing!r}")
                    cycling = False
                    break
                if not redraw.endswith(console.prompt + expected):
                    raise RuntimeError(f"Tab after {prefix!r}: expected {expected!r}, got {redraw!r}")
            console.send(b"\x03")
            console.receive(5)
            return cycling

        fixture = b"hello from real Linux ext2!"
        try:
            console = RivrConsole(guest)
            send, receive = console.send, console.receive
            console.mount_disk("/dev/blk0p2")
            check("capturetest", b"Packet capture passed")
            check("seq 1 3", rb"1\n2\n3\n")
            if os.path.isfile("rivr/tests/posix/cases.sh"):
                results = check("/boot/sh /ext2/etc/posix.sh /ext2/bin /boot/sh /ext2/tmp", b"POSIX checks complete")
                print(results.decode().strip(), flush=True)
            else:
                print("SKIP POSIX checks (Rivr checkout lacks tests/posix/cases.sh)", flush=True)
            # Exercise the boot filter even when PATH prefers the disk utilities.
            check("cat /ext2/etc/seq.txt | /boot/grep 100000", rb"\n100000\n")
            check("seq 1 1000 | /boot/grep 9 | wc -l", rb"\n *271\n")
            check(r"seq 1 1000 | tr '\n' x | /boot/grep 999x1000 | wc -c", rb"\n *3893\n")
            listing = check("ls /ext2/bin", rb"\bawk\b", rb"\byes\b")
            if any(len(row) > 80 for row in listing.splitlines()):
                raise RuntimeError(f"ls exceeded the console width: {listing!r}")
            count = len(listing.split())
            check("ls -l /dev", rb"(?m)^crw-rw-rw- .* null$", rb"(?m)^drwxrwxrwx .* pts$")
            check("ls -l /", rb"(?m)^dr-xr-xr-x .* dev$")
            check("ls -ld /ext2", rb"(?m)^drwxr-xr-x .* /ext2$")
            check("ls -l /proc/0", rb"(?m)^-r-------- .* status$")
            check("ls -lh /ext2/bin/time", rb"-rwxr-xr-x .*\d+K .* /ext2/bin/time\n")
            check("ls /ext2/bin | wc -l", rb"(?m)^ *%d$" % count)
            check("true && ls /ext2/missing || echo failed", rb"\nfailed\n")
            check("false || ls / && echo listed", rb"\nlisted\n")
            check("mkdir /ext2/tmp/tab")
            check("echo x > /ext2/tmp/tab/one")
            check_tab(b"ls /ext2/tmp/ta", b"ls /ext2/tmp/tab/")
            check_tab(b"ls /ext2/tmp/tab/o", b"ls /ext2/tmp/tab/one ")
            check("echo x > /ext2/tmp/tab/alpine")
            check("echo x > /ext2/tmp/tab/alpha")
            if check_tab(b"ls /ext2/tmp/tab/a", b"ls /ext2/tmp/tab/alpha", b"ls /ext2/tmp/tab/alpine",
                         b"ls /ext2/tmp/tab/alpha", legacy=(b"ls /ext2/tmp/tab/alp", b"alpha  alpine")):
                check_tab(b"cat /dev/net/", b"cat /dev/net/arp", b"cat /dev/net/connections", b"cat /dev/net/ctl")
                check_tab(b"cat /dev/net/ip", b"cat /dev/net/ip", b"cat /dev/net/ip6", b"cat /dev/net/ip")
            check_tab(b"lspc", b"lspci ")
            check('echo "blah blah" > "$TMPDIR/afile"')
            check('echo " > more" >> "$TMPDIR/afile"')
            check("cat /ext2/tmp/afile", rb"\nblah blah\n > more\n")
            check("echo new < /ext2/missing > /ext2/tmp/afile", status=1)
            check("cat /ext2/tmp/afile", rb"\nblah blah\n > more\n")
            check("echo ok < /ext2/etc/hostname", rb"\nok\n")
            check("awk 'BEGIN {print 42}'", rb"\n42\n")
            check("echo hello | base64", b"aGVsbG8K")  # echo ends with a newline
            check("basename /ext2/etc/hello.txt .txt", rb"\nhello\n")
            check("echo 6*7 | bc", rb"\b42\n")
            check("cal 2 2024", b"February 2024", b"28 29")
            check("cksum /ext2/etc/hello.txt", b"1474044972 27 ")
            check("clear", rb"\x1b\[2J")
            check(r"printf 'a b\nc d\n' | column -t", rb"a +b\nc +d")
            check("comm /ext2/etc/hostname /ext2/etc/hostname", rb"\t\tkrnl\n")
            check("echo /ext2/etc/hello.txt | cpio -o -F /ext2/b.cpio")
            check("cpio -t -F /ext2/b.cpio", rb"/ext2/etc/hello\.txt\n")
            # CPU topology lives outside the bus hierarchy. Read the PCI listing
            # as NUL-delimited names so every device's attributes are checked.
            check("cd /dev/cpu/cpu0 && pwd && cat info && cat topology",
                  rb"\n/dev/cpu/cpu0\n", rb"(?m)^arch +: \S+", rb"(?m)^cpu=0 .* core=\d+")
            check("ls -1 /dev", rb"(?m)^bus$", rb"(?m)^net$")
            net_status = check("cat /dev/net/eth0/status", rb"(?m)^eth0 .* driver virtio-net\b")
            check("cat /dev/blk0.ctl", rb"\bdrv=virtio-blk\b")
            buses = check("ls /dev/bus").split()
            if b"acpi" in buses:
                check("cat /dev/acpi/devices", rb"(?m)^\S+")
            else:
                check("test ! -e /dev/acpi")
            if b"pci" in buses:
                listing = check("cat /dev/bus/pci")
                devices = listing.strip(b"\n").split(b"\0")
                drivers = set()
                for device in devices:
                    if not re.fullmatch(rb"[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]/", device):
                        raise RuntimeError(f"invalid PCI entry: {device!r}")
                    driver = check(f"cat /dev/bus/pci/{device.decode()}driver",
                                   rb"(?m)^[-a-zA-Z0-9_]+$")
                    drivers.add(driver.strip())
                if b" pci " in net_status and not {b"blk-srv", b"net-srv"} <= drivers:
                    raise RuntimeError(f"VirtIO drivers missing from the PCI bus: {drivers!r}")
                check("lspci > /ext2/tmp/pci.txt")
                check("cmp /dev/pci /ext2/tmp/pci.txt")
                check("lspci | cmp /dev/pci -")
            else:
                check("test ! -e /dev/pci")
            check("/ext2/bin/date -d @86400 +%F", b"1970-01-02")
            check("/ext2/bin/date +%s", rb"\n[1-9]\d{9}\n")
            # Cross the runtime's SHM chunk boundary and preserve embedded NULs.
            check("dd if=/ext2/bin/true of=/ext2/block bs=4096", b"bytes copied")
            check("cmp /ext2/bin/true /ext2/block")
            check("dd if=/ext2/bin/awk of=/ext2/block bs=8192 count=1", b"8192 bytes copied")
            check("/ext2/bin/stat /ext2/block", rb"Size: 8192\b")
            # 64 KiB ext2 reads with a short tail, from the start and from 512 KiB on.
            check("dd if=/ext2/etc/seq.txt of=/ext2/tmp/seq bs=65536", rb"\n8\+1 records in\n",
                  b"588895 bytes copied")
            check("cksum /ext2/tmp/seq", b"2052179976 588895 ")
            check("cmp /ext2/etc/seq.txt /ext2/tmp/seq")
            check("dd if=/ext2/etc/seq.txt of=/ext2/tmp/seq bs=65536 skip=8", rb"\n0\+1 records in\n",
                  b"64607 bytes copied")
            check("cksum /ext2/tmp/seq", b"3750822068 64607 ")
            check("rm /ext2/tmp/seq")
            check_df("", b"/ext2", b"1K-blocks")
            check_df(" /ext2", b"/ext2", b"1K-blocks")
            check_df(" -i /ext2/etc/hostname", b"/ext2", b"Inodes")
            check("/ext2/bin/ln -s /ext2/etc/hostname /tmp/df-link")
            check_df(" /tmp/df-link", b"/ext2", b"1K-blocks")
            check("rm /tmp/df-link")
            check("/ext2/bin/btrfs scrub status /ext2/etc", b"/ext2: not a btrfs volume", status=1)
            check("/ext2/bin/df /ext2/missing", status=1)
            check("/ext2/bin/df /missing-other", status=1)
            check("/ext2/bin/ping invalid", b"ping unknown host", status=1)
            check("/ext2/bin/ping 10.0.2.2", b"icmp_echo_reply")
            check("/ext2/bin/ps -p 0 -o comm --no-headers", rb"\ninit\n")
            top = check("top -b -n 2 -d .05", rb"top - up", rb"Tasks: [1-9]\d* total",
                        rb"KiB Mem: [1-9]\d* total", rb"(?m)^ +0 +0 [RBTZ].* init$")
            if top.count(b"Tasks: ") != 2:
                raise RuntimeError(f"top did not refresh twice: {top!r}")
            check("diff /ext2/etc/hello.txt /ext2/etc/hostname", b"1c1", status=1)
            check("diff -u /ext2/etc/hostname /ext2/etc/hello.txt | diffstat",
                  b"1 file changed")
            check("dirname /ext2/etc/hello.txt", rb"\n/ext2/etc\n")
            check(r"printf 'a\tb\n' | expand", b"a       b")
            check(r"printf '123\000456\n' | /ext2/bin/wc -c", rb"\b8\n")
            check("rev < /ext2/etc/hostname", rb"\blnrk\n")
            check("expr 6 '*' 7", rb"\n42\n")
            check("file /ext2/etc/hello.txt", b"ASCII text")
            check("echo one two three | fmt -w 8", rb"one two\nthree")
            check("echo abcdef | fold -w 3", rb"abc\ndef")
            check("gzip -c /ext2/etc/hello.txt | gzip -dc", fixture)
            check("install -m 700 /ext2/etc/hello.txt /ext2/ins")
            check("/ext2/bin/stat /ext2/ins", rb"Access: \(0700", rb"Size: 27\b")
            check("install -p /ext2/etc/hostname /ext2/preserved")
            check("cmp /ext2/etc/hostname /ext2/preserved")
            check("install -o 0 /ext2/etc/hostname /ext2/owned")
            check("/ext2/bin/stat -c %u /ext2/owned", rb"(?m)^0$")
            check("join /ext2/etc/hostname /ext2/etc/hostname", rb"\nkrnl\n")
            check("mktemp -p /ext2/tmp", rb"/ext2/tmp/tmp\.[A-Za-z0-9]{10}\n")
            check("mktemp -d -p /ext2/tmp | /ext2/bin/xargs /ext2/bin/stat -c %a", rb"\b700\n")
            check("paste /ext2/etc/hostname /ext2/etc/hostname", rb"krnl\tkrnl")
            check(r"printf 'krnl\n' > /ext2/msg")
            check(r"printf '%s\n' '--- a' '+++ b' '@@ -1 +1 @@' '-krnl' '+rivr' | patch /ext2/msg",
                  b"patching file")
            check("/ext2/bin/cat /ext2/msg", rb"\nrivr\n")
            check('printf "%s\\n" "$PATH" "$TMPDIR"', rb"/ext2/bin:/boot\n/ext2/tmp\n")
            check(r"printf '%s|%s\n' 'two words' ''", rb"\ntwo words\|\n")
            check("cd /ext2/etc && /ext2/bin/pwd", rb"\n/ext2/etc\n")

            # Read the same boot module via direct and shared-memory I/O.
            check("ls -1 /proc", rb"(?m)^mounts$")
            check("cat /dev/rtc", rb"\bepoch=\d+")
            check("ls /dev", rb"\burandom\b", rb"\bpower\b")
            check("cp /boot/hello /ext2/direct")
            check("dd if=/boot/hello of=/ext2/chunks bs=4096", b"bytes copied")
            check("cmp /ext2/direct /ext2/chunks")
            check("dd if=/dev/klog of=/ext2/log bs=64 count=3", b"192 bytes copied")
            check("dd if=/dev/urandom of=/ext2/random bs=32 count=3", b"96 bytes copied")

            # Preserve operand boundaries and the status of each builtin.
            check('test -n "" || echo empty', rb"empty\n")
            check('[ "a b" = "a b" ] && echo equal', rb"equal\n")
            check("[ -n yes", status=2)
            for op in ("stat", "cat", "rm"):
                check(f"true; {op} /ext2/missing || echo failed", rb"failed\n")
            check("echo keep > /ext2/dst")
            check("echo fresh > /ext2/src")
            check("true; mv /ext2/src /ext2/dst extra || echo failed", rb"failed\n")
            check("cat /ext2/dst", rb"keep\n")
            check('false; mv /ext2/src "/ext2/two words" && echo moved', rb"moved\n")
            check('cat "/ext2/two words"', rb"fresh\n")

            root = "/ext2/tmp"
            check(f"false; mkdir {root}/tree && echo made", rb"\nmade\n")
            check(f"mkdir {root}/tree || echo exists", rb"\nexists\n")
            check(f"echo keep > {root}/file")
            check(f"mv {root}/file {root}/tree")
            check(f"cat {root}/tree/file", rb"\nkeep\n")
            check(f"mkdir {root}/tree/sub")
            check(f"echo data > {root}/tree/sub/note")
            check(f"rm {root}/tree || echo nonempty", rb"\nnonempty\n")
            check(f"mv {root}/tree {root}/new")
            check(f"stat {root}/tree/sub/note", status=1)
            check(f"cat {root}/new/sub/note", rb"\ndata\n")

            check("/ext2/bin/ln -s etc/hostname /ext2/link")
            check("mv /ext2/link /ext2/renamed")
            check("readlink /ext2/renamed", rb"\netc/hostname\n")

            check("readelf -h /ext2/bin/true", b"ELF Header", b"EXEC")
            check("/ext2/bin/ln -s hello.txt /ext2/etc/l")
            check("/ext2/bin/test -L /ext2/etc/l")
            check("readlink /ext2/etc/l", rb"\nhello\.txt\n")
            check("realpath /ext2/etc/l", rb"\n/ext2/etc/hello\.txt\n")
            # A create through a dangling link belongs at its resolved target.
            check("/ext2/bin/ln -s target /ext2/tmp/alias")
            check("echo value > /ext2/tmp/alias")
            check("cat /ext2/tmp/target", rb"value\n")
            check("readlink /ext2/tmp/alias", rb"\ntarget\n")
            check("/ext2/bin/ln -s absent/child /ext2/tmp/broken")
            check("echo x > /ext2/tmp/broken", b"cannot open", status=1)
            entries = check("ls /ext2/tmp").split()
            if entries.count(b"alias") != 1 or entries.count(b"broken") != 1:
                raise RuntimeError(f"unexpected symlink entries: {entries!r}")
            check("echo abc | rev", b"cba")
            check("echo hello | sed 's/hello/rivr/'", rb"\brivr\n")
            check("shasum /ext2/etc/hello.txt", b"64e78521aaf93efdab58e838bf8b88a0d2af73ca")
            check("seq 1 4 | split -l 2 - /ext2/s")
            check("/ext2/bin/cat /ext2/sab", rb"\n3\n4\n")
            check("strings /ext2/etc/hello.txt", fixture)
            check("seq 1 3 | tac", rb"3\n2\n1\n")
            check("/ext2/bin/test -f /ext2/etc/hello.txt")
            check("/ext2/bin/test -f /ext2/missing", status=1)
            check("echo 'a b' | tsort", rb"\ba\nb\n")
            check(r"printf '        b\n' | unexpand", rb"\tb\n")
            check("echo 3 | xargs /ext2/bin/seq 1", rb"1\n2\n3\n")
            # Fixed-size argv splits after 14 operands. Dynamic argv fits all 16.
            check("seq 1 16 | xargs /ext2/bin/echo", rb"\n1 2 3 4 5 6 7 8 9 10 11 12 13 14[ \n]15 16\n")
            check("xxd -p /ext2/etc/hostname", b"6b726e6c0a")
            check("yes ok | head -n 2", rb"ok\nok\n")

            check("/boot/sh -c 'echo boot-shell'", rb"\nboot-shell\n")
            # Save the successful job's PID before a command lookup fails.
            job = check('sleep 1 & pid=$!; nosuch; rc=$?; wait "$pid" && '
                        r'test "$rc" -eq 127 && printf "waited=%s\n" "$pid"; cat /proc/ps',
                        rb"(?m)^sh: nosuch: not found$", rb"(?m)^#0 init ",
                        rb"(?m)^waited=[1-9]\d*$")
            pid = re.search(rb"(?m)^waited=(\d+)$", job)[1]
            if re.search(rb"(?m)^#" + pid + rb" ", job):
                raise RuntimeError(f"reaped task {pid!r} still in /proc/ps")
            check("wait 99999", status=127)

            # Overwrite a file that has data blocks.
            check("cp /ext2/block /ext2/tmp/rew")
            check("cmp /ext2/block /ext2/tmp/rew")
            check("echo x > /ext2/tmp/rew")
            check("echo y >> /ext2/tmp/rew")
            check("cat /ext2/tmp/rew", rb"\nx\ny\n")
            check("printf '' > /ext2/tmp/rew")
            check("stat /ext2/tmp/rew", rb"Size: 0\b")

            check('X=keep; read X < /ext2/missing || echo failed; echo "value=$X"',
                  rb"failed\nvalue=keep\n")
            check('read X < /ext2/tmp/rew || echo empty', rb"\nempty\n")
            check('read X < /ext2/etc/hostname && echo "value=$X"', rb"\nvalue=krnl\n")

            check("cp /ext2/missing /ext2/ghost", status=1)
            check("/ext2/bin/test -f /ext2/ghost", status=1)
            check("cp /ext2/etc/hostname /ext2/block")
            check("cmp /ext2/etc/hostname /ext2/block")
            check("cp /ext2/block /ext2/block")
            check("cmp /ext2/etc/hostname /ext2/block")
            check("cp /ext2/tmp/rew /ext2/block")
            check("stat /ext2/block", rb"Size: 0\b")
            check("echo persist > /ext2/synccheck")
            check("sync")
            check("cat /dev/blk0.ctl", rb"\bdirty=0\b")
            # Directory listings end at EOF instead of repeating.
            check("head -c 4096 /ext2/etc | wc -c", rb"\n *\d{1,3}\n")

            check("hostname", rb"\nkrnl\n")
            check("echo '{\"n\":42}' | jq .n", rb"\n42\n")
            check("pgrep -lx sh", rb"\n\d+ sh\n")
            check("pkill -c -CONT -x sh", rb"\n[1-9]\d*\n")
            check("sleep 60 & sleep 60 & sleep 1; killall -v -w sleep", rb"(Killed sleep\(\d+\) with signal 15\s+){2}")
            check("killall sleep", rb"sleep: no process found", status=1)
            check("reset", rb"\x1bc")
            check("shuf -i 1-3 | sort", rb"1\n2\n3\n")
            check("rsync /ext2/etc/hello.txt /ext2/tmp/copy")
            check("cmp /ext2/etc/hello.txt /ext2/tmp/copy")
            check_rsync(check)
            check("shred -n 1 -z /ext2/tmp/copy")
            check("xxd -p /ext2/tmp/copy", rb"\n0{54}\n")
            check("strip -o /ext2/tmp/bin /ext2/bin/true")
            check("/ext2/tmp/bin")
            check("zip -j /ext2/tmp/test.zip /ext2/etc/hello.txt")
            check("unzip -p /ext2/tmp/test.zip", fixture)
            check(r"printf 'all:\n\t/ext2/bin/true\n' > /ext2/tmp/mk")
            check("make -f /ext2/tmp/mk", rb"/ext2/bin/true\n")
            check(r"printf 'all:\n\t/ext2/bin/false\n' > /ext2/tmp/mk")
            check("make -f /ext2/tmp/mk", b"Error 1", status=2)
            check("dd if=/ext2/bin/awk of=/ext2/tmp/swap bs=4096 count=10", b"40960 bytes")
            check("mkswap /ext2/tmp/swap", b"36 KiB")
            check("xxd -p -s 4086 -l 10 /ext2/tmp/swap", b"SWAPSPACE2".hex().encode())

            for path in ("/ext2/tmp/resize",):
                check(f"truncate -c -s 5 {path}")
                check(f"/ext2/bin/test -e {path}", status=1)
                check(f"dd if=/ext2/bin/awk of={path} bs=4096 count=5", b"20480 bytes")
                check(f"truncate -s 3 {path}")
                check(f"truncate -s +4 {path}")
                check(f"xxd -p {path}", rb"\n7f454c00000000\n")
                check(f"truncate -r /ext2/etc/hostname {path}")
                check(f"truncate -s -1 {path}")
                check(f"xxd -p {path}", rb"\n7f454c00\n")
                check(f"truncate -s 17K {path}")
                check(f"xxd -p -s 16384 -l 8 {path}", rb"\n0{16}\n")
                check(f"truncate -s 0 {path}")
                check(f"/ext2/bin/test -s {path}", status=1)
            check("truncate -s 2 /ext2/tmp", status=1)
            check("truncate -s 18446744073709551616 /ext2/tmp/resize", b"Invalid number", status=1)
            check("uptime", rb"up .*load average: \d+\.\d\d, \d+\.\d\d, \d+\.\d\d")
            check("uptime -p", rb"up \d+ minute")
            check("uptime -s", rb"\d{4}-\d\d-\d\d \d\d:\d\d:\d\d")
            check("time -p /boot/sh -c 'exit 13'", rb"real \d+\.\d\d", rb"cpu \d+\.\d\d", status=13)
            check("timeout 2 /ext2/bin/false", status=1)
            check("timeout 0.05 /ext2/bin/sleep 3", rb"signal 15 -> task", status=124)
            check("timeout --preserve-status -s KILL 0.05 /ext2/bin/sleep 3", rb"signal 9 -> task", status=137)
            check("watch -t -c 1 /ext2/bin/hostname", rb"krnl\n")
            check("watch -t -e -c 1 /ext2/bin/false", status=1)
            watched = check("watch -t -c 2 -n 0.05 /ext2/bin/hostname", rb"krnl")
            if watched.count(b"krnl\n") != 2:
                raise RuntimeError(f"watch lost an iteration: {watched!r}")

            check("seq 1 60 > /ext2/tmp/page")
            for command, marker in ((b"less /ext2/tmp/page", b"/60 ("),
                                    (b"more /ext2/tmp/page", b"--More--")):
                send(command + b"\r")
                receive(15, marker)
                send(b" ")
                page = receive(5, marker)
                send(b"q")
                receive(5)
                if not re.search(rb"(?:\n|\x1b\[2K)40\n", page) or console.status() != 0:
                    raise RuntimeError(f"{command!r} failed to advance or quit: {page[-500:]!r}")
            check("seq 1 60 | more | wc -l", rb"(?m)^ *60$")
            check("seq 1 60 | less > /ext2/tmp/view")
            check("cmp /ext2/tmp/page /ext2/tmp/view")

            # Synchronize each keystroke with the serial terminal's screen redraw.
            send(b"vi /ext2/note\n")
            receive(15, b"[New File]")
            receive(5, b"\x1b[?25h")
            for key in b"irivr\x1b:wq":
                # Leave one guest timer tick between the redraw and the next UART byte.
                time.sleep(0.02)
                send(bytes([key]))
                receive(5, b"\x1b[?25h")
            time.sleep(0.02)
            send(b"\r")
            editor = receive(15)
            if b"\x1b[2J" not in editor or console.status() != 0:
                raise RuntimeError(f"vi failed to exit cleanly: {editor[-1200:]!r}")
            check("/ext2/bin/cat /ext2/note", rb"\nrivr\n")
            # Exhaust the 64 SHM slots if servers keep pages from exited clients.
            for _ in range(65):
                check("cksum /ext2/etc/hello.txt", b"1474044972 27 ")
            check("udptest", b"UDP loopback passed")
            if any("user,id=net0" in arg for arg in guest.args):
                check_ntp(check)
            print("Rivr utility checks passed in the guest")
        finally:
            if guest.poll() is None:
                os.killpg(guest.pid, signal.SIGTERM)


if __name__ == "__main__":
    test_guest(sys.argv[1:])
