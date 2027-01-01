#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Files and a large directory on NFS 4: an x86_64 guest mounts what a Linux guest exports.

Needs make INTERACTIVE=1, the ext2_* programs of test-users.py and those in PROGRAMS below, a static C library, nfs-utils and
the kernel of the host with its modules. usage: test-nfs.py
"""
import importlib
import lzma
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

users = importlib.import_module("test-users")
links = importlib.import_module("test-readonly-links")
PROGRAMS = ["find", "test", "wc", "sleep", "rmdir"]


def start_server(work, port):
    root = work / "server"
    root.mkdir()
    subprocess.run(["cc", "-O1", "-static", "-o", root / "init", "scripts/linux-nfsd.c"], check=True)
    for i, module in enumerate(links.modules_in_order(["virtio_pci", "virtio_net", "nfsd"])):
        if module.suffix == ".xz":
            (root / f"{i}.ko").write_bytes(lzma.decompress(module.read_bytes()))
        else:
            shutil.copy(module, root / f"{i}.ko")
    for name in ("rpc.nfsd", "rpc.mountd", "exportfs"):
        program = users.tool(name)
        libs = re.findall(r"(/\S+) \(0x", subprocess.run(["ldd", program], check=True, capture_output=True, text=True).stdout)
        for path in [program, *libs]:
            to = root / ("usr/sbin/" + name if path == program else path[1:])
            to.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(path, to)
    (root / "etc").mkdir()
    for name in ("services", "protocols", "netconfig", "nsswitch.conf"):
        if Path("/etc", name).exists():
            shutil.copy(Path("/etc", name), root / "etc" / name)
    names = "\n".join(str(p.relative_to(root)) for p in sorted(root.rglob("*")))
    with open(work / "server.cpio", "wb") as out:
        subprocess.run(["cpio", "-o", "-H", "newc", "--quiet"], input=names.encode(), stdout=out, cwd=root, check=True)
    vm = subprocess.Popen(["qemu-system-x86_64", "-nodefaults", "-display", "none", "-serial", "stdio", "-no-reboot", "-m", "512M",
                           "-accel", "kvm", "-cpu", "host", "-kernel", f"/boot/vmlinuz-{platform.release()}", "-initrd", work / "server.cpio",
                           "-append", "console=ttyS0 quiet panic=-1 net.ifnames=0",
                           "-netdev", f"user,id=n,hostfwd=tcp:127.0.0.1:{port}-:2049", "-device", "virtio-net-pci,netdev=n"],
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    log = []
    timer = threading.Timer(40, vm.kill)
    timer.start()
    for line in vm.stdout:
        log.append(line)
        if "nfsd: ready" in line:
            break
    timer.cancel()
    if not log or "nfsd: ready" not in log[-1]:
        sys.exit("The NFS server did not start:\n" + "".join(log)[-3000:])
    print("".join(line for line in log if re.match("nfsd: |exportfs|rpc", line) and "ready" not in line), end="")
    threading.Thread(target=lambda: [None for _ in vm.stdout], daemon=True).start()
    return vm


def main():
    users.TOOLS += PROGRAMS
    with tempfile.TemporaryDirectory(dir="build") as work:
        work = Path(work)
        port = users.free_port()
        server = start_server(work, port)
        g = None
        try:
            g = users.Guest(users.make_disk(work / "users", {"root": "secret-root"}), users.free_port())
            g.ready()
            g.check(f"echo start nfs-srv > /proc/svc; sleep 2; echo mount 10.0.2.2 {port} /export > /nfs/ctl && sleep 1; cat /nfs/ctl", True, "mounted=1")
            # the server has just started: it opens no files yet
            g.check("cat /nfs/file", True, "from Linux")
            g.check_many("/nfs/many")
            g.check("find /nfs -maxdepth 1 -type d | wc -l", True, "2")
            g.check_removal("/nfs")
            g.check("mkdir /nfs/new && echo text > /nfs/new/file && ls /nfs/new", True, "file")
            g.check("usertest fsync /nfs/new/sync", True, "fsync: OK")
            g.check("cat /nfs/new/file && rm -r /nfs/new && ls /nfs", True, "text")
            g.check("ls /nfs/new", False)
        finally:
            for vm in (server, g and g.vm):
                if vm:
                    vm.kill()
                    vm.wait()
    print(f"test-nfs: {g.passed} passed, {g.failed} failed")
    return g.failed != 0


if __name__ == "__main__":
    sys.exit(main())
