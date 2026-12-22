#!/usr/bin/env python3
"""Exercise the installed Rivr programs through krnl's serial shell."""

import os
import re
import selectors
import signal
import socket
import struct
import threading
import subprocess
import sys
import time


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
            check(f"ntpdate -q -t 1 -p {port} 10.0.2.2", b"timed out", codes=(1,))
            check(f"ntpdate -p {port} 10.0.2.2", b"reply does not match request", codes=(1,))
            # More than eight queries require net-srv to recycle closed sockets.
            for _ in range(9):
                check(f"ntpdate -q -p {port} 10.0.2.2", rb"server 10\.0\.2\.2, stratum 2")
            check(f"ntpdate -p {port} 10.0.2.2", b"step time server")
            check("/ext2/bin/date +%F", b"2026-01-02")
        finally:
            done.set()
            worker.join()


def test_guest(command):
    prompt = b"krnl$ "
    pending = bytearray()
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, start_new_session=True) as guest, \
            selectors.DefaultSelector() as selector:
        selector.register(guest.stdout, selectors.EVENT_READ)

        def receive(timeout, marker=prompt):
            deadline = time.monotonic() + timeout
            while (end := pending.find(marker)) < 0:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or not selector.select(remaining):
                    raise RuntimeError(f"guest timed out waiting for {marker!r}: {pending[-1200:]!r}")
                chunk = os.read(guest.stdout.fileno(), 8192)
                if not chunk:
                    raise RuntimeError(f"guest exited: {pending[-1200:]!r}")
                pending.extend(chunk)
            output = bytes(pending[:end]).replace(b"\r", b"")
            del pending[:end + len(marker)]
            return output

        def send(keys):
            guest.stdin.write(keys)
            guest.stdin.flush()

        recent = []

        def check(line, *expected, codes=(0,)):
            # The kernel logs at most 50 exits a second.
            while len(recent) + len(codes) > 25 and recent:
                time.sleep(max(0, recent[0] + 1 - time.monotonic()))
                del recent[0]
            send(line.encode() + b"\n")
            output = receive(15)
            # The shell echoes both the command and its arguments.
            _, sep, body = output.partition(b"[sh] $ " + line.encode() + b"\n")
            if not sep or b"user fault isolated!" in body or b"no free page: killing task" in body or b"unknown command:" in body:
                raise RuntimeError(f"{line}: {output[-1200:]!r}")
            # A boot-time hello task may finish after the first prompt.
            tasks = set(re.findall(rb"spawned task #(\d+) \(elf-exec\)", body))
            exits = re.findall(rb"task #(\d+) exited \(code=(\d+)\)", body)
            status = [int(n) for task, n in exits if task in tasks]
            recent.extend([time.monotonic()] * len(exits))
            # A task ended by a signal reports 128 + signal, as a POSIX shell does.
            killed = re.findall(rb"signal (\d+) -> task #(\d+) ", body)
            status += [128 + int(sig) for sig, task in killed if task in tasks]
            if sorted(status) != sorted(codes):
                raise RuntimeError(f"{line}: expected exits {codes}, got {body[-1200:]!r}")
            # Kernel exit logs can interrupt a command between console writes.
            body = re.sub(rb"\[kern\] task #\d+ exited \(code=\d+\)\n", b"", body)
            # Spawn logs too; patterns anchor on a preceding newline, so keep one at the start.
            body = b"\n" + re.sub(rb"\[kern\] spawned task #\d+ \([^)]*\) aspace=\d+ entry=0x[0-9a-f]+\n", b"", body)
            for pattern in expected:
                if not re.search(pattern, body):
                    raise RuntimeError(f"{line}: missing {pattern!r}\n{body[-1200:]!r}")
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

        def check_tabs(prefix, *lines):
            send(prefix)
            for line in lines:
                send(b"\t")
                redraw = receive(5, b"\x1b[K")
                if not redraw.endswith(prompt + line):
                    raise RuntimeError(f"Tab after {prefix!r}: expected {line!r}, got {redraw!r}")
            send(b"\x03")  # Cancel the displayed line.
            receive(5)

        fixture = b"hello from real Linux ext2!"
        try:
            receive(45)
            # devmgr may still start drivers, whose logs look like those of a command: wait until the console is quiet.
            quiet_by = time.monotonic() + 15
            while time.monotonic() < quiet_by and selector.select(1):
                if not os.read(guest.stdout.fileno(), 8192):
                    raise RuntimeError("guest exited after its first prompt")
            check("capturetest", b"Packet capture passed")
            check("seq 1 3", rb"1\n2\n3\n")
            if os.path.isfile("rivr/tests/posix/cases.sh"):
                results = check("/boot/sh /ext2/etc/posix.sh /ext2/bin /boot/sh /ext2/tmp", b"POSIX checks complete")
                print(results.decode().strip(), flush=True)
            else:
                print("SKIP POSIX checks (Rivr checkout lacks tests/posix/cases.sh)", flush=True)
            # Exercise the boot filter even when PATH prefers the disk utilities.
            check("cat /ext2/etc/seq.txt | /boot/grep 100000", rb"\n100000\n", codes=(0, 0))
            check("seq 1 1000 | /boot/grep 9 | wc -l", rb"\n *271\n", codes=(0, 0, 0))
            check(r"seq 1 1000 | tr '\n' x | /boot/grep 999x1000 | wc -c", rb"\n *3893\n", codes=(0, 0, 0, 0))
            root_dirs = check("ls /", rb"\bext2/", codes=()).partition(b"[sh] ")[2].split()
            listing = check("ls /ext2/bin", rb"\[sh\] .*\bawk\b", rb"\byes\b", codes=())
            if any(len(row) > 79 for row in listing.splitlines()):
                raise RuntimeError(f"ls exceeded the console width: {listing!r}")
            count = len(listing.partition(b"[sh] ")[2].split())
            check("ls -l /dev", rb"(?m)^-rw-r--r-- .* null$", rb"(?m)^drwxr-xr-x .* pts$")
            check("ls -l /", rb"(?m)^drwxr-xr-x .* dev$", rb"(?m)^drwxr-xr-x .* ext2$")
            check("ls -l /proc/0", rb"(?m)^-rw-r--r-- .* status$")
            check("ls -lh /ext2/bin/time", rb"-rwxr-xr-x .*\d+K .* /ext2/bin/time\n")
            check("ls /ext2/bin | wc -l", rb"(?m)^ *%d$" % count, codes=(0, 0))
            check("true && ls /ext2/missing || echo failed", b"ENOENT", rb"\[sh\] failed\n", codes=())
            check("false || ls / && echo listed", rb"\[sh\] listed\n", codes=())
            check_tabs(b"ls /", *(b"ls /" + name for name in sorted(root_dirs)[:4]))
            # Create entries out of order, then cycle through the directory and wrap.
            check("mkdir /ext2/tmp/tab", codes=())
            for name in ("zulu", "2two", "alpha.txt", "1one"):
                check(f"echo x > /ext2/tmp/tab/{name}", codes=())
            check("mkdir /ext2/tmp/tab/alpha", codes=())
            check_tabs(b"ls /ext2/tmp/ta", b"ls /ext2/tmp/tab/", b"ls /ext2/tmp/tab/1one",
                       b"ls /ext2/tmp/tab/2two", b"ls /ext2/tmp/tab/alpha/", b"ls /ext2/tmp/tab/alpha.txt",
                       b"ls /ext2/tmp/tab/zulu", b"ls /ext2/tmp/tab/1one")
            check_tabs(b"ls /ext2/bin/x", b"ls /ext2/bin/xargs", b"ls /ext2/bin/xxd", b"ls /ext2/bin/xargs")
            check_tabs(b"ls", b"ls", b"lspci", b"ls")
            # Typing into a selected directory starts a fresh completion.
            send(b"ls /b\t")
            receive(5, b"\x1b[K")
            check_tabs(b"ini", b"ls /boot/init")
            # /tmp only serves /tmp/note. The shell provides a writable TMPDIR on ext2.
            check('echo "blah blah" > /tmp/afile', b"/tmp/afile: no such file or directory", codes=())
            check("echo $?", rb"\[sh\] 1\n", codes=())
            check("printf x > /tmp/afile", b"/tmp/afile: no such file or directory", codes=())
            check("echo x > /proc/cwd", b"/proc/cwd: cannot write output", codes=())
            check("echo $?", rb"\[sh\] 1\n", codes=())
            check('echo "blah blah" > "$TMPDIR/afile"', codes=())
            check("echo $?", rb"\[sh\] 0\n", codes=())
            check('echo " > more" >> "$TMPDIR/afile"', codes=())
            check("cat /ext2/tmp/afile", rb"\[sh\] blah blah > more\n", codes=())
            check("echo new < /ext2/missing > /ext2/tmp/afile",
                  b"/ext2/missing: no such file or directory", codes=())
            check("echo $?", rb"\[sh\] 1\n", codes=())
            check("cat /ext2/tmp/afile", rb"\[sh\] blah blah > more\n", codes=())
            check("echo ok < /ext2/etc/hostname", rb"\[sh\] ok\n", codes=())
            check("awk 'BEGIN {print 42}'", rb"\n42\n")
            check("echo hello | base64", b"aGVsbG8K")  # echo ends with a newline
            check("basename /ext2/etc/hello.txt .txt", rb"\nhello\n")
            check("echo 6*7 | bc", rb"\b42\n")
            check("cal 2 2024", b"February 2024", b"28 29")
            check("cksum /ext2/etc/hello.txt", b"1474044972 27 ")
            check("clear", rb"\x1b\[2J")
            check(r"printf 'a b\nc d\n' | column -t", rb"a +b\nc +d", codes=(0, 0))
            check("comm /ext2/etc/hostname /ext2/etc/hostname", rb"\t\tkrnl\n")
            check("echo /ext2/etc/hello.txt | cpio -o -F /ext2/b.cpio")
            check("cpio -t -F /ext2/b.cpio", rb"/ext2/etc/hello\.txt\n")
            check("/ext2/bin/lspci > /ext2/pci.txt")
            check("/ext2/bin/cmp /dev/pci /ext2/pci.txt")
            check("/ext2/bin/lspci | /ext2/bin/cmp /dev/pci -", codes=(0, 0))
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
            check("rm /ext2/tmp/seq", codes=())
            check_df("", b"/ext2", b"1K-blocks")
            check_df(" /ext2", b"/ext2", b"1K-blocks")
            check_df(" -i /ext2/etc/hostname", b"/ext2", b"Inodes")
            check("/ext2/bin/df /ext2/missing", codes=(1,))
            check("/ext2/bin/df /ext2other", codes=(1,))
            check("/ext2/bin/ping invalid", b"ping unknown host", codes=(1,))
            check("/ext2/bin/ping 10.0.2.2", b"icmp_echo_reply", codes=(0,))
            check("/ext2/bin/ps -p 0 -o comm --no-headers", rb"\ninit\n")
            top = check("top -b -n 2 -d .05", rb"top - up", rb"Tasks: [1-9]\d* total",
                        rb"KiB Mem: [1-9]\d* total", rb"(?m)^ +0 +0 [RBTZ].* init$")
            if top.count(b"Tasks: ") != 2:
                raise RuntimeError(f"top did not refresh twice: {top!r}")
            check("diff /ext2/etc/hello.txt /ext2/etc/hostname", b"1c1", codes=(1,))
            check("diff -u /ext2/etc/hostname /ext2/etc/hello.txt | diffstat",
                  b"1 file changed", codes=(1, 0))
            check("dirname /ext2/etc/hello.txt", rb"\n/ext2/etc\n")
            check(r"printf 'a\tb\n' | expand", b"a       b", codes=(0, 0))
            check(r"printf '123\000456\n' | /ext2/bin/wc -c", rb"\b8\n", codes=(0, 0))
            check("rev < /ext2/etc/hostname", rb"\blnrk\n")
            check("expr 6 '*' 7", rb"\n42\n")
            check("file /ext2/etc/hello.txt", b"ASCII text")
            check("echo one two three | fmt -w 8", rb"one two\nthree")
            check("echo abcdef | fold -w 3", rb"abc\ndef")
            check("gzip -c /ext2/etc/hello.txt | gzip -dc", fixture, codes=(0, 0))
            check("install -m 700 /ext2/etc/hello.txt /ext2/ins")
            check("/ext2/bin/stat /ext2/ins", rb"Access: \(0700", rb"Size: 27\b")
            check("install -p /ext2/etc/hostname /ext2/unsupported", b"preserving timestamps is unsupported", codes=(1,))
            check("install -o 0 /ext2/etc/hostname /ext2/unsupported", b"setting ownership is unsupported", codes=(1,))
            check("join /ext2/etc/hostname /ext2/etc/hostname", rb"\nkrnl\n")
            check("mktemp", rb"/ext2/tmp/tmp\.[A-Za-z0-9]{10}\n")
            check("mktemp -d | /ext2/bin/xargs stat -c %a", rb"\b700\n", codes=(0, 0, 0))
            check("paste /ext2/etc/hostname /ext2/etc/hostname", rb"krnl\tkrnl")
            check(r"printf 'krnl\n' > /ext2/msg")
            check(r"printf '%s\n' '--- a' '+++ b' '@@ -1 +1 @@' '-krnl' '+rivr' | patch /ext2/msg",
                  b"patching file", codes=(0, 0))
            check("/ext2/bin/cat /ext2/msg", rb"\nrivr\n")
            check("printenv PATH TMPDIR", rb"/ext2/bin:/boot:/nfs/\w+/bin:/nfs/bin\n/ext2/tmp\n")
            check(r"printf '%s|%s\n' 'two words' ''", rb"\ntwo words\|\n")
            check("cd /ext2/etc", codes=())
            check("/ext2/bin/pwd", rb"\n/ext2/etc\n")
            check("cd /", codes=())

            # Read the same boot module via direct and shared-memory I/O.
            check("ls /proc", rb"\brtc\b", codes=())
            check("ls /dev", rb"\burandom\b", rb"\bpower\b", codes=())
            check("cp /boot/hello /ext2/direct", b"cp OK", codes=())
            check("dd if=/boot/hello of=/ext2/chunks bs=4096", b"bytes copied")
            check("cmp /ext2/direct /ext2/chunks")
            check("dd if=/dev/klog of=/ext2/log bs=64 count=3", b"192 bytes copied")
            check("dd if=/dev/urandom of=/ext2/random bs=32 count=3", b"96 bytes copied")

            # Preserve operand boundaries and the status of each builtin.
            check('test -n "" || echo empty', rb"\[sh\] empty\n", codes=())
            check('[ "a b" = "a b" ] && echo equal', rb"\[sh\] equal\n", codes=())
            check("[ -n yes", codes=())
            check("echo $?", rb"\[sh\] 2\n", codes=())
            for op in ("stat", "cat", "rm"):
                check(f"true; {op} /ext2/missing || echo failed", rb"\[sh\] failed\n", codes=())
            check("echo keep > /ext2/dst", codes=())
            check("echo fresh > /ext2/src", codes=())
            check("true; mv /ext2/src /ext2/dst extra || echo failed", rb"\[sh\] failed\n", codes=())
            check("cat /ext2/dst", rb"\[sh\] keep\n", codes=())
            check('false; mv /ext2/src "/ext2/two words" && echo moved', rb"\[sh\] moved\n", codes=())
            check('cat "/ext2/two words"', rb"\[sh\] fresh\n", codes=())

            root = "/ext2"
            check(f"false; mkdir {root}/tree && echo made", rb"\[sh\] made\n", codes=())
            check(f"mkdir {root}/tree || echo exists", rb"\[sh\] exists\n", codes=())
            check(f"echo keep > {root}/file", codes=())
            check(f"mv {root}/file {root}/tree", b"mv FAIL", codes=())
            check(f"mv {root}/tree {root}/file", b"mv FAIL", codes=())
            check(f"cat {root}/file", rb"\[sh\] keep\n", codes=())
            check(f"mkdir {root}/tree/sub", codes=())
            check(f"echo data > {root}/tree/sub/note", codes=())
            check(f"true; rm {root}/tree || echo nonempty", rb"\[sh\] nonempty\n", codes=())
            check(f"mkdir {root}/new", codes=())
            check(f"mv {root}/new {root}/tree", b"mv FAIL", codes=())
            check(f"mv {root}/tree {root}/new", b"mv OK", codes=())
            check(f"stat {root}/tree/sub/note", b"ENOENT", codes=())
            check(f"cat {root}/new/sub/note", rb"\[sh\] data\n", codes=())

            check("/ext2/bin/ln -s etc/hostname /ext2/link")
            check("mv /ext2/link /ext2/renamed", b"mv OK", codes=())
            check("readlink /ext2/renamed", rb"\netc/hostname\n")

            check("readelf -h /ext2/bin/true", b"ELF Header", b"EXEC")
            check("/ext2/bin/ln -s hello.txt /ext2/etc/l")
            check("/ext2/bin/test -L /ext2/etc/l")
            check("readlink /ext2/etc/l", rb"\nhello\.txt\n")
            check("realpath /ext2/etc/l", rb"\n/ext2/etc/hello\.txt\n")
            # A create through a dangling link belongs at its resolved target.
            check("/ext2/bin/ln -s target /ext2/tmp/alias")
            check("echo value > /ext2/tmp/alias", codes=())
            check("cat /ext2/tmp/target", rb"\[sh\] value\n", codes=())
            check("readlink /ext2/tmp/alias", rb"\ntarget\n")
            check("/ext2/bin/ln -s absent/child /ext2/tmp/broken")
            check("echo x > /ext2/tmp/broken", b"no such file or directory", codes=())
            entries = check("ls /ext2/tmp", codes=()).split()
            if entries.count(b"alias") != 1 or entries.count(b"broken") != 1:
                raise RuntimeError(f"unexpected symlink entries: {entries!r}")
            check("echo abc | rev", b"cba")
            check("echo hello | sed 's/hello/rivr/'", rb"\brivr\n")
            check("shasum /ext2/etc/hello.txt", b"64e78521aaf93efdab58e838bf8b88a0d2af73ca")
            check("seq 1 4 | split -l 2 - /ext2/s", codes=(0, 0))
            check("/ext2/bin/cat /ext2/sab", rb"\n3\n4\n")
            check("strings /ext2/etc/hello.txt", fixture)
            check("seq 1 3 | tac", rb"3\n2\n1\n", codes=(0, 0))
            check("/ext2/bin/test -f /ext2/etc/hello.txt")
            check("/ext2/bin/test -f /ext2/missing", codes=(1,))
            check("echo 'a b' | tsort", rb"\ba\nb\n")
            check(r"printf '        b\n' | unexpand", rb"\tb\n", codes=(0, 0))
            check("echo 3 | xargs seq 1", rb"1\n2\n3\n", codes=(0, 0))
            check("seq 1 16 | xargs echo", rb"13 14\n15 16\n", codes=(0, 0, 0, 0))
            check("xxd -p /ext2/etc/hostname", b"6b726e6c0a")
            check("yes ok | head -n 2", rb"ok\nok\n", codes=(0, 141))  # yes ends on SIGPIPE

            # A failed launch must leave the last successful job waitable.
            # Capture the shell's output before printing it. On SMP the child's
            # exit log can interleave with individual bytes of the PID or prompt.
            check("/boot/sh -c 'sleep 4 &; nosuch &; echo $?; wait; cat /proc/ps' | cat > /ext2/tmp/jobs")
            job = check("/ext2/bin/cat /ext2/tmp/jobs", rb"\[sh\] #0 init ")
            waited = re.search(rb"\[sh\] bg pid=([1-9]\d*)\n\[sh\] bg FAIL pid=0\n"
                               rb"\[sh\] 127\n\[sh\] wait pid=\1 exit=0\n", job)
            if not waited:
                raise RuntimeError(f"failed launch lost the previous job: {job!r}")
            pid = waited.group(1)
            if b"#" + pid + b" " in job:
                raise RuntimeError(f"reaped task {pid!r} still in /proc/ps")
            check("true; wait 99999 || echo failed", rb"\[sh\] failed\n", codes=())

            # Overwrite a file that has data blocks.
            check("cp /ext2/block /ext2/tmp/rew", rb"cp OK \(bytes=8192\)", codes=())
            check("cmp /ext2/block /ext2/tmp/rew")
            check("echo x > /ext2/tmp/rew", codes=())
            check("echo y >> /ext2/tmp/rew", codes=())
            check("cat /ext2/tmp/rew", rb"\[sh\] xy\n", codes=())
            check("printf '' > /ext2/tmp/rew")
            check("stat /ext2/tmp/rew", rb"size=0\b", codes=())

            check("export X=keep", codes=())
            check("read X < /ext2/missing || echo failed", rb"\[sh\] failed\n", codes=())
            check("read X < /ext2/tmp/rew || echo empty", rb"\[sh\] empty\n", codes=())
            check("echo value=$X", rb"\[sh\] value=keep\n", codes=())
            check("read X < /ext2/etc/hostname", codes=())
            check("echo value=$X", rb"\[sh\] value=krnl\n", codes=())

            check("cp /ext2/missing /ext2/ghost", b"cp FAIL", codes=())
            check("echo $?", rb"\[sh\] 1\n", codes=())
            check("/ext2/bin/test -f /ext2/ghost", codes=(1,))
            check("cp /ext2/etc/hostname /ext2/block", rb"cp OK \(bytes=5\)", codes=())
            check("cmp /ext2/etc/hostname /ext2/block")
            check("cp /ext2/block /ext2/block", b"cp FAIL", codes=())
            check("cmp /ext2/etc/hostname /ext2/block")
            check("cp /ext2/tmp/rew /ext2/block", rb"cp OK \(bytes=0\)", codes=())
            check("stat /ext2/block", rb"size=0\b", codes=())
            check("echo persist > /ext2/synccheck", codes=())
            check("sync", b"sync OK", codes=())
            check("cat /dev/blk0.ctl", rb"\bdirty=0\b", codes=())
            # Directory listings end at EOF instead of repeating.
            check("head -c 4096 /ext2/etc | wc -c", rb"\n *\d{1,3}\n", codes=(0, 0))

            check("hostname", rb"\nkrnl\n")
            check("echo '{\"n\":42}' | jq .n", rb"\n42\n")
            check("pgrep -lx sh", rb"\n\d+ sh\n")
            check("pkill -c -CONT -x sh", rb"\n1\n")
            check("reset", rb"\x1bc")
            check("shuf -i 1-3 | sort", rb"1\n2\n3\n", codes=(0, 0))
            check("rsync /ext2/etc/hello.txt /ext2/tmp/copy")
            check("cmp /ext2/etc/hello.txt /ext2/tmp/copy")
            check("shred -n 1 -z /ext2/tmp/copy")
            check("xxd -p /ext2/tmp/copy", rb"\n0{54}\n")
            check("strip -o /ext2/tmp/bin /ext2/bin/true")
            check("/ext2/tmp/bin")
            check("zip -j /ext2/tmp/test.zip /ext2/etc/hello.txt")
            check("unzip -p /ext2/tmp/test.zip", fixture)
            check(r"printf 'all:\n\techo made > /ext2/tmp/made\n' > /ext2/tmp/mk")
            check("make -f /ext2/tmp/mk")
            check("cat /ext2/tmp/made", rb"\[sh\] made\n", codes=())
            check("dd if=/ext2/bin/awk of=/ext2/tmp/swap bs=4096 count=10", b"40960 bytes")
            check("mkswap /ext2/tmp/swap", b"36 KiB")
            check("xxd -p -s 4086 -l 10 /ext2/tmp/swap", b"SWAPSPACE2".hex().encode())

            for path in ("/ext2/tmp/resize",):
                check(f"truncate -c -s 5 {path}")
                check(f"/ext2/bin/test -e {path}", codes=(1,))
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
                check(f"/ext2/bin/test -s {path}", codes=(1,))
            check("truncate -s 2 /ext2/tmp", codes=(1,))
            check("truncate -s 18446744073709551616 /ext2/tmp/resize", b"Invalid number", codes=(1,))
            check("uptime", rb"up .*load average: \d+\.\d\d, \d+\.\d\d, \d+\.\d\d")
            check("uptime -p", rb"up \d+ minute")
            check("uptime -s", rb"\d{4}-\d\d-\d\d \d\d:\d\d:\d\d")
            check("time -p sh -c 'exit 13'", rb"real \d+\.\d\d", rb"cpu \d+\.\d\d", codes=(13, 13))
            check("timeout 2 false", codes=(1, 1))
            check("timeout 0.05 sleep 3", rb"signal 15 -> task", codes=(124, 143))
            check("timeout --preserve-status -s KILL 0.05 sleep 3", rb"signal 9 -> task", codes=(137, 137))
            check("watch -t -c 1 seq 1 100", rb"98\n99\n100\n", codes=(0, 0))
            check("watch -t -e -c 1 false", codes=(1,))
            watched = check("watch -t -c 2 -n 0.05 echo tick", rb"\[sh\] tick")
            if watched.count(b"[sh] tick") != 2:
                raise RuntimeError(f"watch lost an iteration: {watched!r}")

            check("seq 1 60 > /ext2/tmp/page")
            for command, marker in ((b"less /ext2/tmp/page", b"/60 ("),
                                    (b"more /ext2/tmp/page", b"--More--"),
                                    (b"seq 1 60|less", b"/60 ("),
                                    (b"seq 1 60 |more", b"--More--")):
                send(command + b"\n")
                receive(15, marker)
                send(b" ")
                page = receive(5, marker)
                send(b"q")
                if b"40\n" not in page or b"exited (code=0)" not in receive(5):
                    raise RuntimeError(f"{command!r} failed to advance or quit: {page[-500:]!r}")
            send(b"mount |more\n")
            receive(15, b"--More--")
            send(b"q")
            receive(5)
            check("echo $?", rb"\[sh\] 0\n", codes=())
            check("seq 1 60 | more | wc -l", rb"(?m)^ *60$", codes=(0, 0, 0))
            check("seq 1 60 | less > /ext2/tmp/view", codes=(0, 0))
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
            if b"exited (code=0)" not in editor or b"\x1b[2J" not in editor:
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
