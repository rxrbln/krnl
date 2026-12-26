# SPDX-License-Identifier: GPL-2.0-only
"""Drive the interactive Rivr shell on a guest's serial port."""

import os
import re
import select
import time


class RivrConsole:
    prompt = b"krnl-test$ "
    # Start of a log line of a server or block device; the echo can land anywhere, even inside one
    log_start = re.compile(rb"\[[^\]\n]{1,40}\] |blk\d+: ")

    def __init__(self, guest, login=None):
        """login: name and password, if the console asks who it is"""
        self.guest = guest
        self.pending = bytearray()
        if login:
            self.receive(45, b"login: ")
            self.log_in(*login)
        # An empty raw-mode prompt starts with CR and ends with erase-to-EOL.
        self.boot = self.receive(45, b"\r$ \x1b[K")
        self.send(b"PS1='krnl-test$ '; export PATH=/ext2/bin:/boot; export TMPDIR=/ext2/tmp\r")
        self.receive()

    def log_in(self, user, password):
        self.send(user.encode() + b"\r")
        self.receive(15, b"Password: ")
        self.send(password.encode() + b"\r")

    def mount_disk(self, device):
        # With a tmpfs root, replace the empty boot-time ext2 instance with
        # the disposable test volume. Rivr's filesystem tools use /ext2.
        deadline = time.monotonic() + 15
        while True:
            self.command(f"test -e {device}")
            if self.status() == 0:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f"test disk {device} did not appear")
            time.sleep(0.1)
        self.command("echo stop ext2-srv > /proc/svc")
        self.command(f"echo mount {device} /ext2 rw > /proc/svc")
        while True:
            self.command("test -d /ext2/bin")
            if self.status() == 0:
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(f"could not mount {device} at /ext2")
            time.sleep(0.1)

    def send(self, keys):
        self.guest.stdin.write(keys)
        self.guest.stdin.flush()

    def receive(self, timeout=15, marker=None):
        marker = marker or b"\r" + self.prompt + b"\x1b[K"
        deadline = time.monotonic() + timeout
        while (end := self.pending.find(marker)) < 0:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.guest.stdout], [], [], remaining)[0]:
                raise TimeoutError(f"waiting for {marker!r}: {self.pending[-1200:]!r}")
            data = os.read(self.guest.stdout.fileno(), 8192)
            if not data:
                raise RuntimeError(f"guest exited: {self.pending[-1200:]!r}")
            self.pending.extend(data)
        body = bytes(self.pending[:end])
        del self.pending[:end + len(marker)]
        if b"[kern] BUG:" in body: # the kernel found a broken invariant: every test that reads the console fails
            raise RuntimeError(f"kernel bug: {body[-1200:]!r}")
        return body.replace(b"\r", b"")

    def command(self, line, timeout=15):
        self.send(line.encode() + b"\r")
        body = self.receive(timeout)
        end = self.echo_end(body, line.encode())
        if end < 0:
            raise RuntimeError(f"missing echo for {line!r}: {body[-1200:]!r}")
        # Boot messages in the output. Block-device announcements have a device prefix instead of a server tag.
        output = re.sub(rb"(?:\[(?:kern|user #\d+|rshd|i2c)\] |blk\d+: )[^\n]*\n", b"", body[end:])
        if b"user fault isolated!" in body or b"no free page: killing task" in body:
            raise RuntimeError(f"{line}: {body[-1200:]!r}")
        return b"\n" + output, body

    @classmethod
    def echo_end(cls, body, line):
        """Where the echo of line ends in body, or -1. Log lines interleave with it byte by byte: the body is the
        echo and its newline woven into whole log lines, which may carry echo bytes before their own newline.
        Runs the states (echoed bytes, inside a log line) over the body and takes the earliest end. Before the echo,
        other bytes are skipped, but a log line that starts is followed to its newline."""
        states = {(0, False)}
        for i, c in enumerate(body):
            starts = cls.log_start.match(body, i)
            nxt = set()
            for j, inside in states:
                if j < len(line) and c == line[j]:
                    nxt.add((j + 1, inside))
                if inside:
                    nxt.add((j, c != 0x0A))
                elif c == 0x0A and j == len(line):
                    return i + 1
                elif starts:
                    nxt.add((j, True))
                elif j == 0:
                    nxt.add((0, False))
            states = nxt
            if not states:
                return -1
        return -1

    @staticmethod
    def signal_log(body):
        return b"\n".join(re.findall(rb"\[kern\] signal [^\n]*", body))

    def status(self):
        output, _ = self.command(r"printf '\n__krnl_status=%s\n' $?")
        match = re.search(rb"\n__krnl_status=(\d+)\n", output)
        if not match:
            raise RuntimeError(f"missing shell exit status: {output[-1200:]!r}")
        return int(match[1])
