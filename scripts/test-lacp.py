#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise two independent LACP links using QEMU socket backends."""

from contextlib import ExitStack
from pathlib import Path
import select
import shutil
import socket
import struct
import subprocess
import tempfile
import time

from rivr_console import RivrConsole

SLOW = bytes.fromhex("0180c2000002")
SYSTEM = bytes.fromhex("020000001234")
HEADER = SLOW + SYSTEM + bytes.fromhex("8809")


def send(wire, frame):
    wire.sendall(struct.pack("!I", len(frame)) + frame)


def pdu(index, partner, key=37, state=0x3f):
    actor = struct.pack("!H6sHHHB", 32768, SYSTEM, key, 32768, index + 1, state)
    return (HEADER + bytes([1, 1, 1, 20]) + actor + bytes(3) +
            bytes([2, 20]) + partner + bytes(3) + bytes([3, 16])).ljust(124, b"\0")


def exercise(console, wires):
    def ctl(cmd, path="bond0/"):
        console.command(f"(echo {cmd} > /dev/net/{path}ctl)")

    def status():
        return console.command("cat /dev/net/bond0/status")[0]

    ctl("bond create bond0 802.3ad", "")
    ctl("addport eth0")
    ctl("addport eth1")
    ctl("static")
    ctl("add 192.0.2.1/24")
    ctl("up")
    actors = [None, None]
    keys = [37, 37]
    answers = [False, False]
    frames = []
    streams = [s.makefile("rb", buffering=0) for s in wires]

    def read(stream, n):
        data = bytearray()
        while len(data) < n:
            chunk = stream.read(n - len(data))
            if not chunk:
                raise RuntimeError("QEMU closed network socket")
            data.extend(chunk)
        return bytes(data)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for wire in select.select(wires, [], [], max(0, end - time.monotonic()))[0]:
                i = wires.index(wire)
                size, = struct.unpack("!I", read(streams[i], 4))
                f = read(streams[i], size)
                if f[:6] != SLOW or f[12:16] != bytes.fromhex("88090101"):
                    frames.append((i, f))
                    continue
                assert len(f) == 124 and f[16:18] == bytes([1, 20]) and f[36:38] == bytes([2, 20])
                assert f[56:58] == bytes([3, 16]) and f[72:] == bytes(52)
                actors[i] = f[18:33]
                if answers[i]:
                    send(wire, pdu(i, actors[i], keys[i]))

    pump(1.4)
    assert all(actors), status()
    assert actors[0][:10] == actors[1][:10] and actors[0][12:14] != actors[1][12:14]
    assert all(a[-1] & 0x3f == 7 for a in actors), actors
    malformed = bytearray(pdu(0, actors[0]))
    malformed[17] = 19
    send(wires[0], malformed)
    send(wires[1], pdu(1, actors[1])[:60])
    pump(0.3)
    assert b"partner " not in status(), status()
    answers[:] = [True, True]
    pump(4)
    assert status().count(b" distributing") == 2, status()
    assert all(a[-1] == 0x3f for a in actors), actors
    marker = (HEADER + bytes([2, 1, 1, 16, 0, 2]) + SYSTEM + bytes.fromhex("12345678")).ljust(124, b"\0")
    send(wires[1], marker)
    pump(0.3)
    assert any(i == 1 and f[12:16] == marker[12:16] and f[16] == 2 and f[17:] == marker[17:]
               for i, f in frames), "missing Marker response"

    def arp(index, expected, host=2):
        frames.clear()
        req = (bytes([255]) * 6 + SYSTEM + bytes.fromhex("08060001080006040001") + SYSTEM +
               bytes([192, 0, 2, host]) + bytes(6) + bytes.fromhex("c0000201")).ljust(60, b"\0")
        send(wires[index], req)
        pump(0.4)
        replies = [i for i, f in frames if f[12:14] == b"\x08\x06" and f[20:22] == b"\x00\x02"]
        if expected is None:
            assert len(replies) == 1, (replies, status())
        else:
            assert replies == expected, (replies, status())

    def checksum(data):
        total = sum(struct.unpack(f"!{len(data)//2}H", data))
        while total >> 16:
            total = (total & 65535) + (total >> 16)
        return struct.pack("!H", total ^ 65535)

    def flows(vary_ports=False):
        # A SYN to a closed port generates a TCP reset on the guest's chosen link.
        # Repeat each tuple with different sequence numbers to check affinity.
        result = []
        for seq in (10, 20):
            frames.clear()
            for n in range(12):
                host = 2 if vary_ports else n + 2
                addresses = bytes([192, 0, 2, host, 192, 0, 2, 1])
                ip = bytes.fromhex("450000280001400040060000") + addresses
                ip = ip[:10] + checksum(ip) + addresses
                tcp = struct.pack("!HHIIHHHH", 4000 + n if vary_ports else 4000, 9000, seq, 0, 0x5002, 1024, 0, 0)
                tcp = tcp[:16] + checksum(addresses + bytes.fromhex("00060014") + tcp) + bytes(2)
                send(wires[1], (actors[1][2:8] + SYSTEM + b"\x08\x00" + ip + tcp).ljust(60, b"\0"))
            pump(0.5)
            replies = [(f[33], f[36:38], i) for i, f in frames if f[12:14] == b"\x08\x00"
                       and f[23] == 6 and f[47] & 4]
            assert len(replies) == 12, (replies, status())
            result.append(sorted(replies))
        assert result[0] == result[1], result
        return {i for _, _, i in result[0]}

    assert b"hash layer2+3 minlinks 1 tx eth0 eth1" in status(), status()
    for host in range(2, 14):
        arp(1, None, host)
    assert flows() == {0, 1}
    assert len(flows(True)) == 1
    answers[1] = False
    send(wires[1], pdu(1, actors[0]))  # incorrect partner port
    arp(1, [])
    send(wires[1], pdu(0, actors[1]))  # duplicate actor port
    pump(2.3)
    assert status().count(b" distributing") == 1, status()
    arp(1, [])
    answers[1] = True
    keys[1] = 38
    send(wires[1], pdu(1, actors[1], 38))
    pump(2.5)
    assert status().count(b" distributing") == 1, status()
    arp(1, [])
    keys[1] = 37
    send(wires[1], pdu(1, actors[1]))
    pump(3)
    assert status().count(b" distributing") == 2, status()
    answers[0] = False
    pump(3.4)
    assert b"tx eth1" in status() and b"eth0 expired" in status(), status()
    arp(1, [1])
    assert flows() == {1}
    answers[1] = False
    pump(3.5)
    assert b"up no link" in status() and b"eth0 defaulted" in status(), status()
    ctl("down")
    ctl("lacp passive")
    ctl("lacprate slow")
    pump(0.3)
    actors[:] = [None, None]
    ctl("up")
    pump(1.3)
    assert not any(actors), actors
    answers[0] = True
    send(wires[0], pdu(0, bytes(15)))
    pump(3.5)
    assert actors[0][-1] == 0x3c and b"tx eth0" in status(), status()
    answers[0] = False
    pump(3.5)
    assert b"tx eth0" in status(), status()  # slow timeout exceeds three seconds
    send(wires[0], pdu(0, actors[0], state=0x3e))
    pump(0.3)
    assert b"up no link" in status(), status()
    ctl("down")
    ctl("lacp active")
    ctl("lacprate fast")
    ctl("hash layer3+4")
    ctl("minlinks 2")
    ctl("minlinks 0")
    ctl("hash invalid")
    answers[1] = True
    ctl("up")
    pump(4)
    assert b"hash layer3+4 minlinks 2 tx none" in status() and b"up no link" in status(), status()
    answers[0] = True
    pump(4)
    assert b"tx eth0 eth1" in status(), status()
    # Queue a mix of small and fragmented datagrams before resolving the
    # neighbour. Each UDP conversation must use one wire across both sizes.
    frames.clear()
    console.send(b"bondsend mixed\r")
    pump(0.1)
    reply = (actors[1][2:8] + SYSTEM + bytes.fromhex("08060001080006040002") + SYSTEM +
             bytes.fromhex("c0000202") + actors[1][2:8] + bytes.fromhex("c0000201")).ljust(60, b"\0")
    send(wires[1], reply)
    pump(1.5)
    assert b"sent" in console.receive()
    datagrams = {}
    paths = {}
    for index, f in frames:
        if f[12:14] != b"\x08\x00" or f[23] != 17:
            continue
        ident, field = struct.unpack_from("!HH", f, 18)
        datagrams.setdefault(ident, []).append((field & 8191, index))
        if not field & 8191:
            port = struct.unpack_from("!H", f, 36)[0]
            paths.setdefault(port, []).append((index, bool(field & 8192)))
    assert len(datagrams) == 128 and len(paths) == 16, (len(datagrams), paths)
    for parts in datagrams.values():
        assert len({i for _, i in parts}) == 1 and [off for off, _ in parts] in ([0], [0, 185, 370]), parts
    for path in paths.values():
        assert len(set(path)) == 2 and len({i for i, _ in path}) == 1 and len(path) == 8, path
    assert {path[0][0] for path in paths.values()} == {0, 1}
    assert flows(True) == {0, 1}
    assert status().count(b"data tx ") == 2
    # The last LACPDU must retain the same actor ID, key and port, but
    # clear synchronization, collecting and distributing on this wire.
    before = actors.copy()
    answers[:] = [False, False]
    ctl("delport eth0")
    pump(0.4)
    assert actors[0] == before[0][:14] + bytes([7]), actors
    assert actors[1] == before[1], actors
    assert b"up no link" in status(), status()
    ctl("bond destroy bond0", "")
    pump(0.4)
    assert actors[1] == before[1][:14] + bytes([7]), actors
    print("LACP, withdrawal, Marker, flow distribution, affinity, failover and minlinks checks passed")


def test(directory):
    root = directory / "root"
    (root / "bin").mkdir(parents=True)
    for tool in ("cat", "bondsend"):
        shutil.copy(f"build/x86_64/user/ext2_{tool}.elf", root / "bin" / tool)
    disk = directory / "disk.img"
    subprocess.run([shutil.which("mke2fs") or "/sbin/mke2fs", "-q", "-t", "ext2", "-F",
                    "-d", root, disk, "16M"], check=True)
    args = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M", "-display", "none",
            "-serial", "stdio", "-monitor", "none", "-no-reboot",
            "-drive", f"file={disk},format=raw,if=none,id=hd0", "-device", "virtio-blk-pci,drive=hd0,disable-modern=on",
            "-kernel", "build/x86_64-efi/krnl.bzImage", "-append", ""]
    with ExitStack() as stack:
        wires, fds = [], []
        for i in range(2):
            wire, peer = socket.socketpair()
            wires.append(stack.enter_context(wire))
            fds.append(stack.enter_context(peer).fileno())
            args += ["-netdev", f"socket,id=net{i},fd={peer.fileno()}",
                     "-device", f"e1000,netdev=net{i},mac=52:54:00:12:34:5{i}"]
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, pass_fds=fds) as vm:
            try:
                console = RivrConsole(vm)
                console.mount_disk("/dev/blk0")
                exercise(console, wires)
            finally:
                vm.terminate()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test(Path(tmp))
