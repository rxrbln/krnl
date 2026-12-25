#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Run inside a disposable Linux network namespace with two TAP members of bond0."""
from contextlib import ExitStack
from pathlib import Path
import json
import statistics
import select
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import time

from rivr_console import RivrConsole


def run(console, link):
    console.mount_disk("/dev/blk0")

    def ctl(cmd, path="bond0/"):
        console.command(f"(echo {cmd} > /dev/net/{path}ctl)")

    def wait_ports(count):
        deadline = time.monotonic() + 20
        while True:
            status = console.command("cat /dev/net/bond0/status")[0]
            peer = subprocess.check_output(["ip", "-d", "link", "show", "bond0"], text=True)
            if status.count(b" distributing") == count and f"ad_num_ports {count} " in peer:
                print(status.decode())
                return
            if time.monotonic() > deadline:
                raise RuntimeError((status, peer))
            time.sleep(0.25)

    ctl("bond create bond0 802.3ad", "")
    ctl("addport eth0")
    ctl("addport eth1")
    ctl("hash layer3+4")
    ctl("static")
    ctl("add 192.0.2.1/24")
    ctl("add 2001:db8:1::1/64")
    ctl("up")
    wait_ports(2)
    assert b"icmp_echo_reply" in console.command("ping 192.0.2.2")[0]

    def ipv6():
        subprocess.run(["ping", "-6", "-c", "2", "-W", "2", "2001:db8:1::1"], check=True)

    ipv6()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(("192.0.2.2", 9101))
        peer.settimeout(5)
        console.send(b"bondsend udp\r")
        data, addr = peer.recvfrom(128)
        assert data == b"udp probe\0"
        peer.sendto(data, addr)
        assert b"datagram complete" in console.receive()
        console.send(b"echo from-guest | /ext2/bin/nc -u -w 1 192.0.2.2 9101\r")
        data, addr = peer.recvfrom(128)
        assert data == b"from-guest\n", data
        peer.sendto(b"from-linux\n", addr)
        assert b"from-linux" in console.receive()
        console.send(b"/ext2/bin/nc -u -l -w 1 9102 < /dev/null\r")
        time.sleep(0.3)
        peer.sendto(b"listener-test\n", ("192.0.2.1", 9102))
        assert b"listener-test" in console.receive()
        print("POSIX UDP, Rivr UDP and nc send/listen passed")

    # Keep one connection throughout. No reconnect can hide a transport reset.
    with socket.socket() as listener:
        listener.bind(("192.0.2.2", 9100))
        listener.listen()
        listener.settimeout(10)
        console.send(b"bondsend tcp\r")
        stream, _ = listener.accept()
        with stream:
            stream.settimeout(20)
            def exchange(duration):
                end = time.monotonic() + duration
                longest = 0
                blocks = 0
                while time.monotonic() < end:
                    start = time.monotonic()
                    payload = struct.pack("!d", start) * 128
                    stream.sendall(payload)
                    assert stream.recv(len(payload), socket.MSG_WAITALL) == payload
                    longest = max(longest, time.monotonic() - start)
                    blocks += 1
                    time.sleep(0.01)
                print("TCP blocks", blocks, "longest round trip ms", round(longest * 1000, 1))

            exchange(0.5)
            for i in (0, 1):
                link(i, False)
                exchange(7)
                assert "ad_num_ports 1 " in subprocess.check_output(["ip", "-d", "link", "show", "bond0"], text=True)
                link(i, True)
                exchange(6)
                assert "ad_num_ports 2 " in subprocess.check_output(["ip", "-d", "link", "show", "bond0"], text=True)
            stream.shutdown(socket.SHUT_WR)
        assert b"echo complete" in console.receive()
    wait_ports(2)
    link(0, False)
    link(1, False)
    time.sleep(1)
    assert b"up no link" in console.command("cat /dev/net/bond0/status")[0]
    link(1, True)
    link(0, True)
    wait_ports(2)
    ipv6()
    print("TCP failover and full outage recovery passed")

    def echo_rate():
        # Each TAP's Linux-to-guest direction is shaped to 10 Mbit/s.
        # Keep one request outstanding per source, so a slow link cannot
        # throttle the faster one. Count only confirmed payload.
        with ExitStack() as stack:
            hosts = []
            packet = bytes.fromhex("0800000000000001") + bytes(1400)
            for i in range(16):
                s = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_ICMP))
                s.bind((f"192.0.2.{2+i}", 0))
                s.connect(("192.0.2.1", 0))
                s.settimeout(2)
                s.send(packet)
                assert len(s.recv(2048)) == len(packet)
                hosts.append(s)
            start = time.monotonic()
            sent = len(hosts)
            for s in hosts:
                s.send(packet)
            received = 0
            while received < sent:
                ready = select.select(hosts, [], [], 2)[0]
                if not ready:
                    raise RuntimeError((sent, received))
                for s in ready:
                    data = s.recv(2048)
                    assert len(data) == len(packet) and data[0] == 0
                    received += 1
                    if time.monotonic() - start < 4:
                        s.send(packet)
                        sent += 1
            rate = received * 1400 * 8 / (time.monotonic() - start) / 1e6
            print("Confirmed ICMP payload Mbit/s", round(rate, 2), "replies", received)
            return rate

    def measure(mixed=False):
        received = [list() for _ in range(16)]
        times = []
        stop = threading.Event()

        def consume():
            while True:
                ready = select.select(sockets, [], [], 0.2)[0]
                if not ready and stop.is_set():
                    return
                for s in ready:
                    data, _ = s.recvfrom(4096)
                    times.append(time.monotonic())
                    received[sockets.index(s)].append((struct.unpack_from("!I", data)[0], len(data)))

        thread = threading.Thread(target=consume, daemon=True)
        thread.start()
        try:
            output = console.command("bondsend mixed" if mixed else "bondsend", timeout=90)[0]
            if b"sent" not in output:
                raise RuntimeError(output)
        finally:
            stop.set()
            thread.join(5)
        count = 128 if mixed else 12000
        print("received", len(times), "of", count)
        if not mixed and len(times) > 1:
            print("UDP payload Mbit/s", round(1400 * 8 * (len(times) - 1) / (times[-1] - times[0]) / 1e6, 2))
        for i, packets in enumerate(received):
            expected = [(n, 3000 if mixed and (n // 16) % 2 else 1400) for n in range(i, count, 16)]
            if packets != expected:
                raise RuntimeError((i, len(packets), packets[:10]))

        if not mixed:
            return 1400 * 8 * (len(times) - 1) / (times[-1] - times[0]) / 1e6

    def benchmark(count):
        echoes = [echo_rate() for _ in range(3)]
        udp = [measure() for _ in range(3)]
        print(count, "links median Mbit/s ICMP", round(statistics.median(echoes), 2),
              "UDP", round(statistics.median(udp), 2))

    with ExitStack() as stack:
        sockets = []
        for i in range(16):
            s = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            s.bind(("192.0.2.2", 9000 + i))
            sockets.append(s)
        measure(True)
        ctl("delport eth1")
        wait_ports(1)
        benchmark(1)
        ctl("addport eth1")
        wait_ports(2)
        benchmark(2)
        wait_ports(2)


def test(directory):
    root = directory / "root"
    (root / "bin").mkdir(parents=True)
    for utility in ("cat", "ping", "bondsend", "nc"):
        shutil.copy(f"build/x86_64/user/ext2_{utility}.elf", root / "bin" / utility)
    disk = directory / "disk.img"
    subprocess.run([shutil.which("mke2fs") or "/sbin/mke2fs", "-q", "-t", "ext2", "-F",
                    "-d", root, disk, "16M"], check=True)
    args = ["qemu-system-x86_64", "-machine", "pc", "-accel", "kvm", "-smp", "2", "-m", "256M",
            "-display", "none", "-serial", "stdio", "-monitor", "none", "-no-reboot",
            "-drive", f"file={disk},format=raw,if=none,id=hd0", "-device", "virtio-blk-pci,drive=hd0,disable-modern=on",
            "-kernel", "build/x86_64-efi/krnl.bzImage", "-append", ""]
    for i in range(2):
        args += ["-netdev", f"tap,id=net{i},ifname=tap{i},script=no,downscript=no",
                 "-device", f"e1000,id=port{i},netdev=net{i},mac=52:54:00:12:34:5{i}"]
    control, peer = socket.socketpair()
    args += ["-chardev", f"socket,id=qmp,fd={peer.fileno()}", "-mon", "chardev=qmp,mode=control"]
    with control, peer, subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, pass_fds=(peer.fileno(),)) as vm:
        try:
            control.settimeout(5)
            stream = control.makefile("rb")

            def qmp(command, **arguments):
                control.sendall(json.dumps(dict(execute=command, arguments=arguments)).encode() + b"\n")
                while True:
                    reply = json.loads(stream.readline())
                    if "error" in reply:
                        raise RuntimeError(reply)
                    if "return" in reply:
                        return

            qmp("qmp_capabilities")
            run(RivrConsole(vm), lambda i, up: qmp("set_link", name=f"port{i}", up=up))
        finally:
            vm.terminate()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test(Path(tmp))
