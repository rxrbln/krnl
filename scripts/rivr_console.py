# SPDX-License-Identifier: GPL-2.0-only
"""Drive the interactive Rivr shell on a guest's serial port."""

import os
import re
import select
import time


class RivrConsole:
    prompt = b"krnl-test$ "

    def __init__(self, guest):
        self.guest = guest
        self.pending = bytearray()
        # An empty raw-mode prompt starts with CR and ends with erase-to-EOL.
        self.receive(45, b"\r$ \x1b[K")
        self.send(b"PS1='krnl-test$ '; export PATH=/ext2/bin:/boot; export TMPDIR=/ext2/tmp\r")
        self.receive()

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
        self.command("/boot/sh -c 'echo stop ext2-srv > /proc/svc'")
        self.command(f"/boot/sh -c 'echo mount {device} /ext2 rw > /proc/svc'")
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
        return body.replace(b"\r", b"")

    def command(self, line, timeout=15):
        self.send(line.encode() + b"\r")
        body = self.receive(timeout)
        # Boot messages can land anywhere in the echoed line. Block-device
        # announcements have a device prefix instead of a server tag.
        output = re.sub(rb"(?:\[(?:kern|user #\d+|rshd)\] |blk\d+: )[^\n]*\n", b"", body)
        _, echo, output = output.partition(line.encode() + b"\n")
        if not echo:
            raise RuntimeError(f"missing echo for {line!r}: {body[-1200:]!r}")
        if b"user fault isolated!" in body or b"no free page: killing task" in body:
            raise RuntimeError(f"{line}: {body[-1200:]!r}")
        return b"\n" + output, body

    @staticmethod
    def signal_log(body):
        return b"\n".join(re.findall(rb"\[kern\] signal [^\n]*", body))

    def status(self):
        output, _ = self.command(r"printf '\n__krnl_status=%s\n' $?")
        match = re.search(rb"\n__krnl_status=(\d+)\n", output)
        if not match:
            raise RuntimeError(f"missing shell exit status: {output[-1200:]!r}")
        return int(match[1])
