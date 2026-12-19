#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Test native or upstream tcpdump in an interactive x86_64 guest with a disposable ext2 disk."""

import argparse
from contextlib import ExitStack
import os
from pathlib import Path
import re
import select
import socket
import shutil
import struct
import subprocess
import tempfile
import time


def fixtures(root):
    # Big-endian nanosecond PCAP containing Ethernet, VLAN, IPv4 and IPv6.
    def frame(kind, payload):
        return bytes.fromhex("00112233445566778899aabb") + struct.pack("!H", kind) + payload

    def ip(proto, payload, frag=0):
        return struct.pack("!BBHHHBBHII", 0x45, 0, 20 + len(payload), 0, frag,
                           64, proto, 0, 0xc0000201, 0xc0000202) + payload

    arp = bytes.fromhex("0001 0800 06 04 0001 66778899aabb c0000201 000000000000 c0000202")
    dns = bytes.fromhex("1234 0100 0001 0000 0000 0000") + b"\x04test\x07example\0\0\x01\0\x01"
    udp = struct.pack("!HHHH", 4567, 53, 8 + len(dns), 0) + dns
    tcp = struct.pack("!HHIIHHHH", 80, 1234, 42, 43, 0x5012, 8192, 0, 0)
    ip6 = struct.pack("!IHBB", 6 << 28, 16, 60, 64) + (bytes(15) + b"\x01") * 2
    packets = [
        frame(0x806, arp),
        frame(0x8100, bytes.fromhex("0001 0800") + ip(17, udp)),
        frame(0x800, ip(6, tcp)),
        frame(0x800, ip(17, udp, frag=1)),  # must not match a port
        frame(0x86dd, ip6 + bytes.fromhex("3a00000000000000 8000000000010002")),
        frame(0x800, b"\x45"),
        frame(0x800, ip(6, tcp + bytes(5000))),  # crosses several device reads
    ]
    pcap = struct.pack(">IHHIIII", 0xa1b23c4d, 2, 4, 0, 0, 262144, 1)
    for data in packets:
        pcap += struct.pack(">IIII", 1, 123456789, len(data), len(data)) + data
    (root / "test.pcap").write_bytes(pcap)
    (root / "short").write_bytes(pcap[:-1])
    (root / "bad").write_bytes(pcap[:24] + struct.pack(">IIII", 0, 0, 0xffffffff, 1))

    # A section header, Ethernet interface and one enhanced packet block.
    def block(kind, body):
        body += bytes(-len(body) % 4)
        return struct.pack("<II", kind, len(body) + 12) + body + struct.pack("<I", len(body) + 12)

    arp_frame = packets[0]
    (root / "test.pcapng").write_bytes(
        block(0x0a0d0d0a, struct.pack("<IHHq", 0x1a2b3c4d, 1, 0, -1)) +
        block(1, struct.pack("<HHI", 1, 0, 65535)) +
        block(6, struct.pack("<IIIII", 0, 0, 1, len(arp_frame), len(arp_frame)) + arp_frame))


def isolated_driver(nic):
    if nic.startswith("virtio-net-pci"):
        return "virtio-net-drv"
    if nic == "e1000" or nic.startswith("usb-"):
        return nic + "-drv"
    raise ValueError(f"no isolated driver for {nic}")


def guest(vm, upstream, wire, nic, isolated):
    def command(line, *expected, wait_for=None, prompt=True):
        if line:
            vm.stdin.write(line.encode() + b"\r")
            vm.stdin.flush()
        body = bytearray()
        deadline = time.monotonic() + 25
        while (prompt and b"krnl$ " not in body) or (wait_for and wait_for not in body):
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([vm.stdout], [], [], left)[0]:
                raise TimeoutError(f"{line}: {body[-800:]!r}")
            data = os.read(vm.stdout.fileno(), 8192)
            if not data:
                raise RuntimeError(f"guest exited: {body[-800:]!r}")
            body.extend(data)
        for token in expected:
            if token not in body:
                raise RuntimeError(f"{line}: missing {token!r} in {body!r}")
        return body

    def wait_until(line, token):
        deadline = time.monotonic() + 8
        while token not in (body := command(line)):
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{line}: {body!r}")
            time.sleep(0.1)

    command("")
    if nic.startswith("usb-"):
        command("cat /net/eth0/status", b"driver " + nic.encode())
    if isolated:
        bus = "usb"
        if not nic.startswith("usb-"):
            info = command("cat /net/eth0/status", b" pci ")
            bus = re.search(rb" pci (\S+)", info)[1].decode()
        caps = "" if bus == "usb" else " srv"
        command("echo detach eth0 > /net/ctl")
        command(f"echo spawn {bus} {isolated_driver(nic)}{caps} > /dev/drivers")
        wait_until("cat /dev/ether0/addr", b"52:54:00:12:34:56")
        command("capturetest --isolated", b"Isolated control passed")
        command("echo scan > /net/ctl")
        wait_until("cat /net/eth0/status", b"inet 10.0.2.15/")
        command("cat /net/eth0/status", b"driver ether-ipc")
    # A local socket on the QEMU hub supplies fixed test frames. No host
    # interface, bridge or elevated host privileges are involved.
    def send_frame(mac, seq):
        udp = struct.pack("!HHHH", 7000 + seq, 45678, 26, 0) + bytes(18)
        ip = struct.pack("!BBHHHBBHII", 0x45, 0, 46, seq, 0, 64, 17, 0, 0xc0000201, 0xc0000202)
        frame = bytes.fromhex(mac + "0200000000010800") + ip + udp
        wire.sendall(struct.pack("!I", len(frame)) + frame)

    def status(readers):
        deadline = time.monotonic() + 3
        while True:
            body = command("cat /net/eth0/status", b" frames ")
            count = re.search(rb"promisc readers (\d+)", body)
            if (int(count[1]) if count else 0) == readers and b"reset pending" not in body:
                return int(re.search(rb"rx (\d+) frames", body)[1])
            if time.monotonic() >= deadline:
                raise RuntimeError(f"expected {readers} promiscuous readers: {body!r}")
            time.sleep(0.05)

    other = "020000000002"
    if isolated:
        before = status(0)
        for _ in range(8):
            send_frame(other, 3)
        command("ping 10.0.2.2", b"icmp_echo_reply")
        if status(0) - before >= 8:
            raise RuntimeError("receive filter was not restored on controller exit")

    if upstream:
        command("tcpdump --version", b"tcpdump version 4.99.7", b"libpcap version 1.11.1", b"krnl /net")
        command("tcpdump -D", b".eth0 ", b".lo ")
        command("tcpdump -p -i missing", b"No such device", b"code=1")
        command("tcpdump -Z nobody -D", b"-Z is not supported", b"code=1")
        command("tcpdump -nn -r /ext2/test.pcapng arp", b"ARP, Request who-has 192.0.2.2")
        command('tcpdump -nn -r /ext2/test.pcap "ip6 and host ::1"', b"ICMP6, echo request")
        command('tcpdump -nn -r /ext2/test.pcap "vlan and udp dst port domain"', b"test.example.")
        filtered = command('tcpdump -nn -r /ext2/test.pcap "tcp and (src port http or dst port 443)"',
                           b"Flags [S.]", b"length 5000")
        if filtered.count(b"00:00:01.") != 2:
            raise RuntimeError(f"unexpected BPF result: {filtered!r}")
        for path in ("bad", "short"):
            command("tcpdump -nn -r /ext2/" + path, b"pcap_loop:", b"code=1")
        command('tcpdump -p -i eth0 -Q in -nn -c 1 "icmp and host 10.0.2.2" &', wait_for=b"snapshot length")
        command("ping 10.0.2.2", b"ICMP echo reply", wait_for=b"1 packet captured")
        command("wait")
    else:
        command("tcpdump -enn -r /ext2/test.pcap", b"00:00:01.123456", b"ARP, Request who-has 192.0.2.2",
                b"TCP Flags [S.], seq 42, ack 43", b"IP6 ::1 > ::1: ICMP6 echo request", b"fragment", b"[|ip]")
        filtered = command('tcpdump -r /ext2/test.pcap "ip and udp and dst port 53"',
                           b"192.0.2.1.4567 > 192.0.2.2.53", b"DNS 4660 query test.example. A")
        if filtered.count(b"00:00:01.") != 1:
            raise RuntimeError(f"unexpected filter result: {filtered!r}")
        command("tcpdump -r /ext2/test.pcap tcp src port 80", b"TCP Flags", b"length 5000")
        first = command("tcpdump -c 1 -r /ext2/test.pcap tcp", b"TCP Flags")
        if first.count(b"TCP Flags") != 1:
            raise RuntimeError(f"count ignored: {first!r}")
        command("tcpdump -r /ext2/test.pcap port 65536", b"usage:", b"code=1")
        for path in ("bad", "short"):
            command("tcpdump -r /ext2/" + path, b"invalid, truncated", b"code=1")

    command("tcpdump -i lo -nn -c 2 icmp &", b"bg pid=", wait_for=b"snapshot length 65535")
    command("ping 127.0.0.1", b"ICMP echo request", b"ICMP echo reply", wait_for=b"2 packets captured")
    command("wait")
    for interface, target in (("lo", "127.0.0.1"), ("eth0", "10.0.2.2")):
        path = f"/ext2/{interface}.pcap"
        command(f"tcpdump -i {interface} -s 48 -c 2 -w {path} icmp &", b"bg pid=", wait_for=b"snapshot length 48")
        command("ping " + target, b"icmp_echo_reply", wait_for=b"2 packets captured")
        command("wait")
        replay = command(f"tcpdump -nn -X -r {path}", b"ICMP echo request", b"ICMP echo reply", b"0x0000")
        if not upstream and b"[captured 48 of" not in replay:
            raise RuntimeError(f"missing snapshot length: {replay!r}")

    for name, flag, count in (("normal", "-p", 1), ("both", "", 2), ("one", "", 1)):
        command(f"tcpdump {flag} -i eth0 -nn -c {count} -w /ext2/{name}.pcap udp dst port 45678 &",
                b"bg pid=", wait_for=b"snapshot length")
    status(2)
    send_frame(other, 1)
    status(1)
    send_frame(other, 2)
    before = status(0)
    # The driver should reject the whole burst after the last request
    # closes. Allow incidental ARP and router advertisements from QEMU.
    for _ in range(8):
        send_frame(other, 3)
    send_frame("525400123456", 4)
    command("wait")
    if status(0) - before >= 8:
        raise RuntimeError("receive filter was not restored")
    command("tcpdump -i eth0 -nn udp dst port 45678", wait_for=b"snapshot length", prompt=False)
    # The child can print before the shell has handed it the foreground terminal.
    time.sleep(0.3)
    vm.stdin.write(b"\x03")
    vm.stdin.flush()
    command("", b"0 packets captured", b"code=0")
    status(0)
    command("sync", b"sync OK")


def test(directory, nic, upstream, isolated):
    root = directory / "root"
    (root / "bin").mkdir(parents=True)
    binary = "ports/build/x86_64/tcpdump/tcpdump" if upstream else "build/x86_64/user/ext2_tcpdump.elf"
    shutil.copy(binary, root / "bin/tcpdump")
    if isolated:
        driver = isolated_driver(nic)
        shutil.copy("build/x86_64/user/ext2_capturetest.elf", root / "bin/capturetest")
        (root / "drv").mkdir()
        shutil.copy(f"build/x86_64/user/{driver}.elf", root / "drv" / driver)
    fixtures(root)
    disk = directory / "disk.img"
    subprocess.run([shutil.which("mke2fs") or "/sbin/mke2fs", "-q", "-t", "ext2", "-F",
                    "-d", root, disk, "16M"], check=True)
    args = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M", "-display", "none",
            "-serial", "stdio", "-monitor", "none", "-no-reboot",
            "-drive", f"file={disk},format=raw,if=none,id=hd0", "-device", "virtio-blk-pci,drive=hd0,disable-modern=on",
            "-netdev", "user,id=user0", "-netdev", "hubport,id=slirp,hubid=0,netdev=user0",
            "-kernel", "build/x86_64-efi/krnl.bzImage", "-append", "root=/dev/blk0"]
    wire, peer = socket.socketpair()
    with wire, peer, ExitStack() as stack:
        adapter = None
        if nic.startswith("usb-"):
            # Use the project's usbredir emulator for all three USB protocols.
            # It enforces packet filters even when QEMU's usb-net ignores them.
            emulator = directory / "usb-net-device"
            subprocess.run(["g++", "-std=c++20", "-O2", "scripts/usb-net-device.cc",
                            "-o", emulator, "-lusbredirparser"], check=True)
            usb, net = directory / "usb", directory / "net"
            args += ["-netdev", f"stream,id=net0,server=on,addr.type=unix,addr.path={net}",
                     "-netdev", "hubport,id=adapter,hubid=0,netdev=net0",
                     "-chardev", f"socket,id=redir,path={usb},server=on,wait=off",
                     "-device", "qemu-xhci,id=usb", "-device", "usb-redir,chardev=redir,bus=usb.0"]
            adapter = stack.enter_context(subprocess.Popen([emulator, usb, net, nic[4:]]))
        else:
            args += ["-netdev", "hubport,id=net0,hubid=0",
                     "-device", nic + ",netdev=net0,mac=52:54:00:12:34:56"]
        args += ["-netdev", f"socket,id=test,fd={peer.fileno()}", "-netdev", "hubport,id=feed,hubid=0,netdev=test"]
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              pass_fds=(peer.fileno(),)) as vm:
            try:
                guest(vm, upstream, wire, nic, isolated)
            finally:
                vm.terminate()
        if adapter and adapter.wait(timeout=5):
            raise RuntimeError("USB adapter reported a protocol violation")

    for name, ports in (("normal", [7004]), ("one", [7001]), ("both", [7001, 7002])):
        trace = directory / (name + ".pcap")
        subprocess.run([shutil.which("debugfs") or "/sbin/debugfs", "-R", f"dump /{trace.name} {trace}", disk],
                       check=True)
        data = trace.read_bytes()
        # Each test packet has a 16-byte record header and a 60-byte frame.
        actual = [struct.unpack_from("!H", data, off + 16 + 34)[0] for off in range(24, len(data), 76)]
        if actual != ports:
            raise RuntimeError(f"{name} saw unexpected UDP source ports {actual}")

    for name, link in (("lo", 101), ("eth0", 1)):
        capture = directory / (name + ".pcap")
        subprocess.run([shutil.which("debugfs") or "/sbin/debugfs", "-R", f"dump /{capture.name} {capture}", disk],
                       check=True)
        data = capture.read_bytes()
        if struct.unpack_from("<IHHIIII", data) != (0xa1b2c3d4, 2, 4, 0, 0, 48, link) or len(data) != 152:
            raise RuntimeError(f"unexpected PCAP header or length for {name}")
        if shutil.which("tcpdump"):
            decoded = subprocess.check_output(["tcpdump", "-nn", "-r", capture])
            if b"echo request" not in decoded or b"echo reply" not in decoded:
                raise RuntimeError(f"host tcpdump could not decode {name}: {decoded!r}")
    print(f"tcpdump checks passed ({nic})")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    nics = ["virtio-net-pci,disable-modern=on", "e1000", "e1000e", "rtl8139", "ne2k_pci", "pcnet",
            "i82559er", "usb-ecm", "usb-ncm", "usb-rndis"]
    parser.add_argument("--nic", choices=nics, default=nics[0])
    parser.add_argument("--upstream", action="store_true", help="exercise the krnl-ports build and BPF")
    parser.add_argument("--isolated", action="store_true", help="run the NIC in a separate driver process")
    options = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        test(Path(tmp), options.nic, options.upstream, options.isolated)
