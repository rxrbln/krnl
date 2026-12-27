#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise named tmux sessions across serial and network terminals in a disposable x86_64 guest."""
import importlib
import re
import subprocess
import tempfile
import time
from pathlib import Path

users = importlib.import_module("test-users")
PREFIX = b"\x02"
SHOW = b"\x1b[?25h"


def test(g, port):
    console = g.console

    def run(cmd, success=True):
        out, code = g.run(cmd)
        assert (code == 0) == success, (cmd, out, code)
        return out.strip()

    def wait_for(cmd, check):
        deadline = time.monotonic() + 8
        while True:
            out = run(cmd)
            if check(out):
                return
            assert time.monotonic() < deadline, (cmd, out)
            time.sleep(0.1)

    def frame(keys, *need):
        console.send(keys)
        deadline = time.monotonic() + 10
        while True:
            data = console.receive(deadline - time.monotonic(), SHOW)
            if all(pattern in data for pattern in need):
                return data
            assert time.monotonic() < deadline, (need, data[-500:])

    def detach():
        console.send(PREFIX + b"d")
        assert b"\x1b[?1049l" in console.receive()

    def clean():
        wait_for("cat /proc/ps", lambda out: not re.search(r" (tmux|sleep) [A-Z]", out))
        assert not run("tmux ls")

    assert run(r"""tmux -x 32 -y 5 -s dev -n run -- /bin/sh -c 'printf "line1\nline2\nline3\nline4\nline5\n"' < /dev/null""") == (
        "line3\nline4\nline5\n\n[dev] 0:run*")
    assert run(r"""tmux -x 12 -y 6 -s ä -n Köln -- /bin/sh -c 'printf "Grüße 日本語\ne\314\201tude\n\377a\303(\n日本\rx"' < /dev/null""") == (
        "Grüße 日本語\nétude\n�a�(\nx 本\n\n[ä] 0:Köln*")

    # Five live rows. Overflow the ring while detached and inspect exact rows.
    frame(b"tmux new -s hist -x 60 -y 6\r", b"[hist]", b"$ ")
    console.send(b"sleep 1; seq 1 2020; echo ok > /tmp/seqdone\r")
    detach()
    wait_for("if test -f /tmp/seqdone; then cat /tmp/seqdone; fi", lambda out: out == "ok")
    frame(b"tmux a -t hist\r", b"2020 ", b"[hist]")
    frame(PREFIX + b"[g", b"[scroll 2000/2000]", b"\x1b[0m17 ", b"\x1b[5;1H21 ")
    frame(b"\x1b[6~", b"[scroll 1996/2000]", b"\x1b[0m21 ")
    frame(b"\x1b[B", b"[scroll 1995/2000]", b"\x1b[0m22 ")
    frame(b"\x1b[A\x1b[5~", b"[scroll 2000/2000]", b"\x1b[0m17 ")
    detach()
    frame(b"tmux a -t hist\r", b"[scroll 2000/2000]", b"\x1b[0m17 ")
    frame(PREFIX + b"%", b"|", b"17 ", b"$ ")
    frame(b"seq 501 520\r", b"520 ", b"17 ")
    frame(PREFIX + b"[g", b"[scroll 17/17]", b"501 ", b"17 ")
    frame(b"q", b"520 ")
    frame(b"sleep 1; seq 601 620\r", b"sleep 1")
    frame(PREFIX + b"[g", b"[scroll 18/18]", b"501 ")
    # Output continues to arrive, but the pane stays anchored at the oldest row.
    frame(b"", b"[scroll 38/38]", b"501 ")
    frame(b"G", b"[scroll 0/38]", b"620 ")
    frame(b"q" + PREFIX + b"o", b"[scroll 2000/2000]", b"620 ")
    frame(b"q", b"2020 ", b"620 ")
    frame(b"echo BACK-$((4+5))\r", b"BACK-9")
    detach()
    run("tmux kill-session -t hist")
    clean()

    # A row that has left the grid keeps both its style and Unicode cells.
    frame(b"tmux new -s style -x 60 -y 6\r", b"[style]", b"$ ")
    frame("printf '\\033[31m日本 é\\033[0m\\n'; seq 11 30\r".encode(), b"30 ")
    frame(PREFIX + b"[g", "\x1b[0;31m日本 é".encode())
    detach()
    run("tmux kill-session -t style")
    clean()

    frame(b"tmux new -s work\r", b"[work]", b"$ ")
    frame(b"v=alive; sleep 1; echo JOB-$v; echo done > /tmp/finished\r", b"sleep 1")
    detach()
    assert run("tmux ls") == "work: detached"
    assert "sleep " in run("cat /proc/ps")
    wait_for("if test -f /tmp/finished; then cat /tmp/finished; fi", lambda out: out == "done")
    run("tmux new -d -s work", False)
    assert not run("su ann -c 'tmux ls'")
    run("su ann -c 'tmux attach -t work'", False)
    run("su ann -c 'tmux kill-session -t work'", False)
    run("su ann -c 'tmux new -d -s work'")
    run("su ann -c 'tmux kill-session -t work'")

    remote = users.Telnet(port)
    try:
        remote.login("root", "secret-root")
        remote.until(b"$ ")
        remote.sock.sendall(b"/bin/tmux attach-session -t work\r")
        remote.until(b"JOB-alive")
        assert run("tmux list-sessions") == "work: attached"
        run("tmux a -t work", False)
        remote.sock.sendall(b"echo REMOTE-$v\r")
        remote.until(b"REMOTE-alive")
    finally:
        remote.sock.close()
    wait_for("tmux ls", lambda out: out == "work: detached")

    frame(b"tmux a -t work\r", b"REMOTE-alive")
    frame(PREFIX + b"%", b"|")
    frame(b"echo RIGHT-$((3+4))\r", b"RIGHT-7", b"JOB-alive")
    frame(PREFIX + b"c", b"1:sh*")
    frame(b"echo WINDOW-$((3+4))\r", b"WINDOW-7")
    detach()
    for _ in range(3):
        frame(b"tmux attach -t work\r", b"WINDOW-7", b"1:sh*")
        frame(PREFIX + b"0", b"|", b"RIGHT-7", b"JOB-alive")
        frame(PREFIX + b"1", b"WINDOW-7")
        detach()

    # Attach inside another PTY. Splitting it moves the inner status bar up.
    frame(b"tmux new -s outer -x 60 -y 17\r", b"[outer]", b"$ ")
    frame(b"/bin/tmux a -t work\r", b"[work]", b"[outer]", b"\x1b[16;1H\x1b[0;7m[work]")
    frame(PREFIX + b'"', b"\x1b[7;1H\x1b[0;7m[work]")
    detach()
    run("tmux kill-session -t outer")
    wait_for("tmux ls", lambda out: out == "work: detached")
    frame(b"tmux a -t work\r", b"\x1b[24;1H\x1b[0;7m[work]", b"WINDOW-7")
    frame(b"sleep 90\r", b"sleep 90")
    detach()
    wait_for("cat /proc/ps", lambda out: " sleep B" in out)
    run("tmux kill-session -t work")
    clean()
    run("tmux new -d -s work")
    remote = users.Telnet(port)
    try:
        remote.login("root", "secret-root")
        remote.until(b"$ ")
        remote.sock.sendall(b"/bin/tmux a -t work\r")
        remote.until(b"[work]")
        run("tmux kill-session -t work")
        run("tmux new-session -d -s work")
        remote.until(b"\x1b[?1049l")
    finally:
        remote.sock.close()
    frame(b"tmux attach -t work\r", b"[work]", b"$ ")
    console.send(b"exit\r")
    console.receive()
    clean()
    run("tmux attach -t work", False)


def main():
    users.TOOLS += ["tmux", "printf", "sleep", "echo", "test", "seq"]
    subprocess.run(["make", "-j6", "ARCH=x86_64", "INTERACTIVE=1", "build/x86_64-efi/krnl.bzImage",
                    "build/x86_64/user/e1000-drv.elf",
                    *(f"build/x86_64/user/ext2_{tool}.elf" for tool in users.TOOLS)], check=True, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory(dir="build") as work:
        disk = users.make_disk(Path(work).resolve(), {"root": "secret-root", "ann": "secret-ann"})
        port = users.free_port()
        g = users.Guest(disk, port)
        try:
            g.ready()
            test(g, port)
        finally:
            g.vm.terminate()
            g.vm.wait(timeout=10)
    print("tmux guest tests passed")


if __name__ == "__main__":
    main()
