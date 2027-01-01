#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Raw-socket security and I/O tests for the production static HTTP server."""

import hashlib
import importlib
import socket
import subprocess
import tempfile
import time
from pathlib import Path

users = importlib.import_module("test-users")
passed = failed = 0


def check(ok, what):
    global passed, failed
    if ok:
        passed += 1
    else:
        failed += 1
        print(f"FAIL: {what}")


def response(sock, head_only=False, pending=None):
    data = pending if pending is not None else bytearray()
    while b"\r\n\r\n" not in data:
        block = sock.recv(4096)
        if not block:
            raise RuntimeError("connection closed before response headers")
        data += block
    sep = data.index(b"\r\n\r\n")
    header = bytes(data[:sep])
    del data[:sep + 4]
    lines = header.decode("latin1").split("\r\n")
    length = None
    for line in lines[1:]:
        if line.lower().startswith("content-length:"):
            length = int(line.split(":", 1)[1].strip())
    if length is None:
        raise RuntimeError("response has no Content-Length")
    if head_only:
        return int(lines[0].split()[1]), b"", lines[1:]
    while len(data) < length:
        block = sock.recv(min(65536, length - len(data)))
        if not block:
            raise RuntimeError("truncated response body")
        data += block
    body = bytes(data[:length])
    del data[:length]
    return int(lines[0].split()[1]), body, lines[1:]


def request(port, raw, small=False):
    with socket.socket() as s:
        if small:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
        s.settimeout(25)
        s.connect(("127.0.0.1", port))
        s.sendall(raw)
        return response(s, raw.startswith(b"HEAD "))


def closed_after(sock):
    try:
        return sock.recv(1) == b""
    except (TimeoutError, socket.timeout):
        return False


def main():
    users.TOOLS += ["dd", "httpd"]
    subprocess.run(["make", "--no-print-directory", "-j4", "ARCH=x86_64", "INTERACTIVE=1", "all"] +
                   [f"build/x86_64/user/ext2_{name}.elf" for name in users.TOOLS], check=True, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory(dir=Path("tmp").resolve() if Path("tmp").is_dir() else Path("build").resolve()) as work:
        http_port = users.free_port()
        g = users.Guest(users.make_disk(Path(work) / "users", {"root": "secret-root"}), users.free_port(),
                        extra_hostfwd=((http_port, 8082),))
        try:
            g.ready()
            g.run("rm -rf /tmp/www; mkdir /tmp/www; mkdir /tmp/www/dir")
            g.run("cp /etc/motd /tmp/www/dir/data")
            g.run("ln -s /etc /tmp/www/escape")
            g.run("dd if=/dev/zero of=/tmp/www/big bs=4096 count=512", 60)
            g.run("httpd 8082 /tmp/www > /tmp/httpd.log &")
            for _ in range(100):
                try:
                    with socket.create_connection(("127.0.0.1", http_port), timeout=0.2):
                        break
                except OSError:
                    time.sleep(0.1)
            else:
                raise RuntimeError("httpd did not start")

            for _ in range(100):
                try:
                    status, body, _ = request(http_port, b"GET /dir/data HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n")
                    break
                except (ConnectionResetError, TimeoutError):
                    time.sleep(0.1)
            else:
                raise RuntimeError("httpd did not answer a valid request")
            check(status == 200 and len(body) > 0, "ordinary GET")
            status, body, _ = request(http_port, b"HEAD /dir/data HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n")
            check(status == 200 and body == b"", "HEAD has no body")

            attacks = [
                b"Content-Length: 1",
                b"Content-Length: 0\r\nContent-Length: 0",
                b"Transfer-Encoding: chunked",
                b"Content-Length : 0",
            ]
            status, _, lines = request(http_port, b"POST /dir/data HTTP/1.1\r\nHost: x\r\nContent-Length: 1\r\n\r\nx")
            check(status == 405 and "Allow: GET, HEAD" in lines, "another method")
            for header in attacks:
                raw = b"GET /dir/data HTTP/1.1\r\nHost: x\r\n" + header + b"\r\n\r\n"
                with socket.socket() as s:
                    s.settimeout(5)
                    s.connect(("127.0.0.1", http_port))
                    s.sendall(raw)
                    status, _, _ = response(s)
                    check(status == 400 and closed_after(s), f"framing rejected and closed: {header!r}")

            with socket.socket() as s:
                s.settimeout(5)
                s.connect(("127.0.0.1", http_port))
                s.sendall(b"GET /dir/data HTTP/1.1\r\nHost: x\r\n\r\nGET /dir/data HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n")
                pending = bytearray()
                first = response(s, pending=pending)
                second = response(s, pending=pending)
                check(first[0] == 200 and second[0] == 200, "two valid pipelined requests")

            status, _, _ = request(http_port, b"GET /escape/motd HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n")
            check(status == 404, "intermediate symlink cannot escape docroot")
            status, _, _ = request(http_port, b"GET /dir%2fdata HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n")
            check(status == 400, "encoded path separators rejected")

            status, body, _ = request(http_port, b"GET /big HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n", small=True)
            check(status == 200 and len(body) == 2 * 1024 * 1024 and hashlib.sha256(body).hexdigest() ==
                  hashlib.sha256(bytes(2 * 1024 * 1024)).hexdigest(), "short writes preserve the whole body")

            with socket.socket() as s:
                s.settimeout(25)
                s.connect(("127.0.0.1", http_port))
                s.sendall(b"GET /dir/data HTTP/1.1\r\nHost: x\r\n")
                started = time.monotonic()
                check(closed_after(s), "incomplete request times out")
                check(time.monotonic() - started >= 13, "timeout waits for the request window")

            with socket.socket() as s:
                s.settimeout(40)
                s.connect(("127.0.0.1", http_port))
                s.sendall(b"GET /dir/data HTTP/1.1\r\nHost: x\r\n\r\n")
                status, _, _ = response(s)
                check(status == 200, "keep-alive starts with a valid response")
                started = time.monotonic()
                check(closed_after(s), "idle keep-alive connection times out")
                check(time.monotonic() - started >= 25, "idle timeout waits for the configured window")
        except Exception:
            out, _ = g.run("cat /tmp/httpd.log; ps")
            print(out)
            raise
        finally:
            g.vm.terminate()
            g.vm.wait(timeout=10)
    print(f"test-httpd: {passed} passed, {failed} failed")
    return failed != 0


if __name__ == "__main__":
    raise SystemExit(main())
