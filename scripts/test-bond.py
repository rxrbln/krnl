#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise active-backup failover with two NICs on a shared QEMU Ethernet hub."""

import json
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import time

from rivr_console import RivrConsole


def test(directory):
    root = directory / "root"
    (root / "bin").mkdir(parents=True)
    for utility in ("cat", "ping"):
        shutil.copy(f"build/x86_64/user/ext2_{utility}.elf", root / "bin" / utility)
    disk = directory / "disk.img"
    subprocess.run([shutil.which("mke2fs") or "/sbin/mke2fs", "-q", "-t", "ext2", "-F",
                    "-d", root, disk, "16M"], check=True)
    control, peer = socket.socketpair()
    args = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M", "-display", "none",
            "-serial", "stdio", "-monitor", "none", "-no-reboot",
            "-chardev", f"socket,id=qmp,fd={peer.fileno()}", "-mon", "chardev=qmp,mode=control",
            "-drive", f"file={disk},format=raw,if=none,id=hd0", "-device", "virtio-blk-pci,drive=hd0,disable-modern=on",
            "-netdev", "user,id=user0", "-netdev", "hubport,id=slirp,hubid=0,netdev=user0",
            "-kernel", "build/x86_64-efi/krnl.bzImage", "-append", ""]
    for index, model in enumerate(("e1000", "rtl8139")):
        args += ["-netdev", f"hubport,id=net{index},hubid=0",
                 "-device", f"{model},id=port{index},netdev=net{index},mac=52:54:00:12:34:5{index}"]

    with control, peer, subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, pass_fds=(peer.fileno(),)) as vm:
        try:
            console = RivrConsole(vm)
            console.mount_disk("/dev/blk0")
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

            def check(line, token):
                deadline = time.monotonic() + 10
                while token not in (output := console.command(line)[0]):
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"{line}: missing {token!r} in {output!r}")
                    time.sleep(0.15)
                return output

            def ctl(command, path="bond0/"):
                console.command(f"(echo {command} > /dev/net/{path}ctl)")

            qmp("qmp_capabilities")
            check("cat /dev/net/eth1/status", b" link\n")
            ctl("bond create bond0 active-backup", "")
            ctl("bridge add br0", "")
            ctl("master br0", "eth1/")
            check("cat /dev/net/eth1/status", b"master br0")
            ctl("addport eth1")
            check("cat /dev/net/bond0/status", b"active none ports\n")
            ctl("master none", "eth1/")
            ctl("dhcp", "eth1/")
            ctl("addport eth0")
            ctl("master br0", "eth0/")
            check("cat /dev/net/eth0/status", b"member of bond0")
            assert b"master br0" not in console.command("cat /dev/net/eth0/status")[0]
            ctl("bridge del br0", "")
            ctl("addport eth1")
            ctl("addport eth0")  # duplicate membership must leave the list unchanged
            ctl("addport bond0")
            ctl("up")
            status = "cat /dev/net/bond0/status"
            check(status, b"active eth0 ports eth0 eth1\n")
            first = check(status, b"inet 10.0.2.")
            lease = first.split(b"inet ")[1].split()[0]
            mac = first.split(b" mac ")[1].split()[0]
            check("ping 10.0.2.2", b"icmp_echo_reply")
            qmp("set_link", name="port0", up=False)
            second = check(status, b"active eth1")
            if lease not in second or mac not in second:
                raise RuntimeError(f"identity changed on failover: {second!r}")
            check("ping 10.0.2.2", b"icmp_echo_reply")
            qmp("set_link", name="port0", up=True)
            check("cat /dev/net/eth0/status", b" link\n")
            check(status, b"active eth1")
            ctl("down")
            check(status, b" down link")
            ctl("up")
            check(status, lease)
            ctl("delport eth1")
            check(status, b"active eth0 ports eth0\n")
            check("ping 10.0.2.2", b"icmp_echo_reply")
            qmp("set_link", name="port0", up=False)
            check(status, b"active none ports eth0")
            check(status, b" up no link")
            qmp("set_link", name="port0", up=True)
            check(status, b"active eth0")
            check(status, lease)
            ctl("addport eth1")
            ctl("detach eth0", "")
            check(status, b"active eth1 ports eth1\n")
            check("ping 10.0.2.2", b"icmp_echo_reply")
            ctl("bond destroy bond0", "")
            check("cat /dev/net/eth1/status", b"inet 10.0.2.")
            if b"bond0" in console.command("cat /dev/net/interfaces")[0]:
                raise RuntimeError("bond still present after destroy")
            print("active-backup checks passed")
        finally:
            vm.terminate()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        test(Path(tmp))
