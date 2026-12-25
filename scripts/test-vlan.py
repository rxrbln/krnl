#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Guest side of test-vlan.sh. The optional bond modes require the bonding patch."""
from pathlib import Path
import json
import select
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import threading

from rivr_console import RivrConsole


def run(console, link):
    console.mount_disk("/dev/blk0")
    mode = sys.argv[1]
    parent = "eth0" if mode == "wired" else "bond0"
    one, two = parent + ".100", parent + ".200"

    def ctl(cmd, dev=""):
        path = dev + "/" if dev else ""
        console.command(f"(echo {cmd} > /dev/net/{path}ctl)")

    def wait(dev, marker, count=1):
        deadline = time.monotonic() + 25
        while True:
            status = console.command(f"cat /dev/net/{dev}/status")[0]
            peer_ready = True
            if marker == b" distributing":
                peer = subprocess.check_output(["ip", "-d", "link", "show", "bond0"], text=True)
                peer_ready = f"ad_num_ports {count} " in peer
            if peer_ready and status.count(marker) == count:
                print(status.decode())
                return status
            if time.monotonic() > deadline:
                raise RuntimeError((dev, status, marker))
            time.sleep(.25)

    if mode != "wired":
        ctl(f"bond create bond0 {mode}")
        ctl("addport eth0", parent)
        ctl("addport eth1", parent)
        if mode == "802.3ad":
            ctl("hash layer3+4", parent)
        ctl("up", parent)
    ctl("static", parent)
    if mode == "802.3ad":
        wait(parent, b" distributing", 2)
    else:
        wait(parent, b" up link")
    for vid in (0, 4095, 100, 200):
        ctl(f"vlan create {parent}.{vid} {parent} {vid}")
    listing = console.command("cat /dev/net/interfaces")[0]
    assert b".4095 vlan" not in listing and b".0 vlan" not in listing, listing
    ctl("add 192.0.2.1/24", one)
    ctl("add 198.51.100.1/32", one)
    ctl("add 2001:db8:1::1/64", one)
    ctl("up", one)
    ctl("dhcp", two)
    ctl("up", two)
    wait(one, b"vlan 100 parent")

    def datagrams():
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as v4, socket.socket(socket.AF_INET6, socket.SOCK_DGRAM) as v6:
            v4.bind(("192.0.2.2", 9101))
            v6.bind(("2001:db8:1::2", 9101))
            done = threading.Event()

            def echo():
                while not done.is_set():
                    for sock in select.select([v4, v6], [], [], .1)[0]:
                        data, peer = sock.recvfrom(4096)
                        sock.sendto(data, peer)

            worker = threading.Thread(target=echo)
            worker.start()
            try:
                assert b"VLAN datagrams passed" in console.command("vlanprobe")[0]
            finally:
                done.set()
                worker.join()

    def probe():
        assert b"icmp_echo_reply" in console.command("ping 192.0.2.2")[0]
        for dst, size in [("192.0.2.1", 1472), ("2001:db8:1::1", 1452)]:
            subprocess.run(["ping", "-c", "2", "-W", "2", "-M", "do", "-s", str(size), dst], check=True)

        datagrams()

    probe()
    wait(two, b"inet 198.51.100.")
    wait(two, b"inet6 2001:db8:2:")
    assert b"icmp_echo_reply" in console.command("ping 198.51.100.2")[0]
    assert subprocess.run(["ping", "-c", "1", "-W", "1", "198.51.100.1"]).returncode == 1
    console.command(f"(echo in drop iif {one} > /dev/net/firewall)")
    rules = console.command("cat /dev/net/firewall")[0]
    assert f"in drop iif {one}".encode() in rules, rules
    assert subprocess.run(["ping", "-c", "1", "-W", "1", "192.0.2.1"]).returncode == 1
    console.command("(echo policy in accept > /dev/net/firewall)")
    subprocess.run(["ping", "-c", "1", "-W", "2", "192.0.2.1"], check=True)
    if mode != "wired":
        link(0, False)
        wait(parent, b" distributing" if mode == "802.3ad" else b"active eth1")
        probe()
        link(0, True)
        if mode == "802.3ad":
            wait(parent, b" distributing", 2)
            probe()
    ctl("down", parent)
    wait(one, b"up no link")
    ctl("up", parent)
    wait(one, b"up link")
    ctl(f"vlan destroy {one}")
    listing = console.command("cat /dev/net/interfaces")[0]
    assert one.encode() not in listing and two.encode() in listing, listing
    ctl(f"vlan create {parent}.4094 {parent} 4094")
    wait(parent + ".4094", b"vlan 4094 parent")
    ctl("detach " + parent if mode == "wired" else "bond destroy bond0")
    listing = console.command("cat /dev/net/interfaces")[0]
    assert two.encode() not in listing and b".4094 vlan" not in listing, listing
    print(mode, "VLAN tests passed")


def test(directory):
    root = directory / "root"
    (root / "bin").mkdir(parents=True)
    for utility in ("cat", "ping", "vlanprobe"):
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
