#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check short TCP ACKs and UDP datagrams on an interactive x86_64 disk image."""

import argparse
import hashlib
import socket
import subprocess
import time

from rivr_console import RivrConsole


def test(vm):
    shell = RivrConsole(vm)
    shell.command("export PATH=/bin:/boot")
    for _ in range(30):
        if b"dhcp bound" in shell.command("ifconfig eth0")[0]:
            break
        time.sleep(0.2)
    else:
        raise RuntimeError("no DHCP lease")

    # With a bad checksum on the first padded ACK, QEMU's user network
    # retransmits the first segment and the guest never gets the rest.
    payload = bytes(range(256)) * 8192
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        listener.settimeout(10)
        port = listener.getsockname()[1]
        shell.send(f"nc -w 3 10.0.2.2 {port} > /tmp/check.bin\r".encode())
        with listener.accept()[0] as peer:
            peer.settimeout(10)
            peer.sendall(payload)
        shell.receive()
    output, _ = shell.command("shasum -a 256 /tmp/check.bin")
    if hashlib.sha256(payload).hexdigest().encode() not in output:
        raise RuntimeError(f"TCP payload mismatch: {output!r}")

    # 18 bytes of UDP payload fill a minimum Ethernet frame over IPv4.
    with socket.socket(type=socket.SOCK_DGRAM) as udp:
        udp.bind(("127.0.0.1", 0))
        udp.settimeout(4)
        port = udp.getsockname()[1]
        for size in (1, 17, 18, 19):
            msg = "x" * size
            shell.command(f"printf {msg} | nc -u 10.0.2.2 {port}")
            if udp.recv(128) != msg.encode():
                raise RuntimeError(f"UDP payload mismatch at {size} bytes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nic", default="e1000e")
    nic = parser.parse_args().nic
    args = ["qemu-system-x86_64", "-machine", "q35", "-m", "1024", "-smp", "2",
            "-display", "none", "-serial", "stdio", "-monitor", "none", "-no-reboot",
            "-kernel", "build/x86_64-efi/krnl.bzImage", "-append", "root=/dev/blk0p2 rshd.disable",
            "-drive", "file=build/x86_64/disk.img,format=raw,if=virtio,snapshot=on",
            "-netdev", "user,id=n", "-device", f"{nic},netdev=n"]
    with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as guest:
        try:
            test(guest)
        finally:
            guest.terminate()
    print(f"PASS: {nic} TCP and UDP transmit checksums")
