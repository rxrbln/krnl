#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Test users, file permissions and login of an interactive x86_64 guest with an ext4 disk."""

import argparse
import os
from pathlib import Path
import re
import select
import shutil
import socket
import subprocess
import tempfile
import time

from rivr_console import RivrConsole

TOOLS = "sh cat ls tail chmod id rm mv mkdir ln touch cp stat login su passwd whoami sync readlink env usertest chown chgrp swapon sleep".split()
# "secret-ann" and "secret-root" by `openssl passwd -6`
PASSWD = "root:x:0:0:root:/root:/boot/sh\nann:x:1000:100:Ann:/home/ann:/bin/bash\nbob:x:1001:100::/home/bob:/boot/sh\n"
GROUP = "root:x:0:\nusers:x:100:\naudio:x:17:bob\nproject:x:500:ann,bob\n"


def tool(name):
    return shutil.which(name) or shutil.which(name, path="/sbin:/usr/sbin") or name


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def make_disk(work, passwords, size="32M"):
    root = work / "root"
    for name in ("bin", "etc", "var/tmp", "home/ann", "home/bob", "project", "root"):
        (root / name).mkdir(parents=True)
    # A bus driver that is no boot module, for the devmgr checks
    (root / "drv").mkdir()
    shutil.copy("build/x86_64/user/e1000-drv.elf", root / "drv" / "e1000-drv")
    for name in TOOLS:
        shutil.copy(f"build/x86_64/user/ext2_{name}.elf", root / "bin" / name)
        (root / "bin" / name).chmod(0o755)
    files = {"etc/passwd": (PASSWD, 0o644), "etc/group": (GROUP, 0o644), "etc/motd": ("hello\n", 0o644),
             "home/ann/private": ("of ann\n", 0o600), "home/ann/public": ("for all\n", 0o644), "project/plan": ("of the project\n", 0o660), "var/tmp/drop": ("not to be read\n", 0o622)}
    hashes = {user: subprocess.run(["openssl", "passwd", "-6", word], check=True, capture_output=True, text=True).stdout.strip()
              for user, word in passwords.items()}
    files["etc/shadow"] = ("".join(f"{user}:{hashes.get(user, '!')}:20000:0:99999:7:::\n" for user in ("root", "ann", "bob")), 0o600)
    for name, (text, mode) in files.items():
        (root / name).write_text(text)
        (root / name).chmod(mode)
    disk = work / "disk.img"
    subprocess.run([tool("mke2fs"), "-q", "-t", "ext4", "-F", "-E", "root_owner=0:0", "-d", root, disk, size], check=True)
    owners = {"/home/ann": (1000, 100, 0o040755), "/home/ann/private": (1000, 100, 0), "/home/ann/public": (1000, 100, 0),
              "/home/bob": (1001, 100, 0o040700), "/project": (0, 500, 0o042770), "/project/plan": (70000, 500, 0), "/var/tmp": (0, 0, 0o041777)}
    commands = []
    for path in [Path("/")] + [Path("/") / p.relative_to(root) for p in root.rglob("*")]:
        uid, gid, mode = owners.get(str(path), (0, 0, 0))
        commands += [f"sif {path} uid {uid}", f"sif {path} gid {gid}"]
        if mode:
            commands.append(f"sif {path} mode 0{mode:o}")
    (work / "owners").write_text("\n".join(commands) + "\n")
    subprocess.run([tool("debugfs"), "-w", "-f", work / "owners", disk], check=True, capture_output=True)
    return disk


MANY = 700
MANY_NAME = "a-long-file-name-that-fills-the-listing-%03d"


def make_many(path):
    """A directory whose listing is much larger than a page"""
    path.mkdir()
    for i in range(MANY):
        (path / (MANY_NAME % i)).touch()
    (path / "zz-directory").mkdir()


class Guest:
    def __init__(self, disk, port, more_disks=(), more_args=(), *, stderr=subprocess.STDOUT, extra_hostfwd=()):
        forwards = f"hostfwd=tcp:127.0.0.1:{port}-:2323"
        for host, guest in extra_hostfwd:
            forwards += f",hostfwd=tcp:127.0.0.1:{host}-:{guest}"
        args = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "256M", "-display", "none", "-serial", "stdio",
                "-monitor", "none", "-no-reboot", "-netdev", f"user,id=net0,{forwards}",
                "-device", "virtio-net-pci,netdev=net0", "-kernel", "build/x86_64-efi/krnl.bzImage",
                "-append", "root=/dev/blk0 rshd.login"]
        if more_disks:
            args += ["-device", "ich9-ahci,id=ahci"]
        for i, image in enumerate([disk, *more_disks]):
            args += ["-drive", f"file={image},format=raw,if=none,id=hd{i}",
                     "-device", f"ide-hd,drive=hd{i},bus=ahci.{i}" if more_disks else f"virtio-blk-pci,drive=hd{i},disable-modern=on"]
        if os.access("/dev/kvm", os.W_OK):
            args += ["-accel", "kvm", "-cpu", "host"]
        self.vm = subprocess.Popen(args + list(more_args), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr)
        self.failed = self.passed = 0

    def ready(self, login=("root", "secret-root")):
        self.console = RivrConsole(self.vm, login)
        for left in reversed(range(3)):  # a driver that starts late may write into the echo
            try:
                self.console.command("export PATH=/bin:/boot")
                return
            except RuntimeError:
                if left == 0:
                    raise

    def run(self, line, timeout=20):
        out, _ = self.console.command(line, timeout)
        return out.decode(errors="replace"), self.console.status()

    def check(self, line, ok, expected=""):
        out, status = self.run(line)
        good = (status == 0) == ok and expected in out
        self.passed += good
        self.failed += not good
        if not good:
            print(f"FAIL: {line}\n  expected {'success' if ok else 'failure'} {expected!r}, got status {status}: {out.strip()[-400:]!r}")
        return out

    def check_many(self, path, last=MANY_NAME % (MANY - 1)):
        """A directory by make_many()"""
        self.check_many_count(path)
        self.check(f"test -f {path}/{last} && test -d {path}/zz-directory && echo both", True, "both")

    def check_many_count(self, path):
        self.check(f'test "$(ls {path} | wc -l)" -eq {MANY + 1} && echo all', True, "all")
        self.check(f"find {path} -type f | wc -l", True, str(MANY))

    def check_removal(self, at):
        """What rmdir, mkdir and mv refuse on a writable file system, and that nothing is lost by it"""
        self.check(f"mkdir {at}/box {at}/box/full {at}/box/empty {at}/from {at}/from/full && echo text > {at}/box/full/file && echo made", True, "made")
        self.check(f"rmdir {at}/box/full", False, "Directory not empty")
        self.check(f"mv {at}/from/full {at}/box", False, "Directory not empty")
        self.check(f"rmdir {at}/box/full/file", False, "Not a directory")
        self.check(f"mv {at}/box {at}/box/full/below", False, "Invalid argument")
        self.check(f"mkdir {at}/box", False, "File exists")
        self.check(f"mkdir {at}/none/new", False, "No such file")
        self.check(f"rmdir {at}/none", False, "No such file")
        self.check(f"cat {at}/box/full/file", True, "text")
        self.check(f"mkdir {at}/from/empty && mv {at}/from/empty {at}/box && ls {at}/from", True, "full")
        self.check(f"rmdir {at}/box/empty {at}/from/full {at}/from && rm -r {at}/box && test ! -e {at}/box && echo gone", True, "gone")

    def user(self, name, command, ok, expected=""):
        return self.check(f"su {name} -c '{command}'", ok, expected)


class Telnet:
    def __init__(self, port):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=10)
        self.data = b""

    def until(self, text, timeout=15):
        end = time.monotonic() + timeout
        while text not in self.data:
            left = end - time.monotonic()
            if left <= 0 or not select.select([self.sock], [], [], left)[0]:
                raise TimeoutError(f"telnet: waiting for {text!r}: {self.data[-600:]!r}")
            got = self.sock.recv(4096)
            if not got:
                raise RuntimeError(f"telnet: closed, waiting for {text!r}: {self.data[-600:]!r}")
            self.data += re.sub(rb"\xff[\xfb-\xfe].", b"", got)
        out, _, self.data = self.data.partition(text)
        return out

    def login(self, user, password):
        self.until(b"login: ")
        self.sock.sendall(user.encode() + b"\r")
        self.until(b"Password: ")
        self.sock.sendall(password.encode() + b"\r")


def test_programs(g):
    """A running program and its file, on ext4 and on tmpfs, and the permission to execute"""
    for at in ("/var/tmp", "/tmp"):
        g.check(f"usertest program {at}/copy", True, "program: OK")
        g.user("ann", f"usertest program {at}/of-ann", True, "program: OK")
    # loaded whole at the start, also from pages that the running one has read
    g.check("echo x | usertest noswap /bin/usertest program-copy hold", True, "r")
    g.user("ann", "cp /bin/id /var/tmp/id && chmod 600 /var/tmp/id && /var/tmp/id", False)
    g.user("ann", "chmod 700 /var/tmp/id && /var/tmp/id", True, "uid=1000")
    g.user("bob", "/var/tmp/id", False)
    g.check("rm /var/tmp/id", True)


def test_errors(g):
    """The errors of libc, and those of rivr's library as its tools print them"""
    for at in ("/var/tmp", "/tmp"):
        g.check(f"mkdir {at}/shut && chmod 700 {at}/shut && touch {at}/shut/f", True)
        g.user("ann", f"echo x > {at}/file", True)
        g.user("ann", f"usertest errno {at}/file {at}/shut/f", True, "errno: OK")
        for command, text in (("cat {}/none", "No such file or directory"), ("cat {}/file/x", "Not a directory"),
                              ("cat {}/shut/f", "Permission denied"), ("mkdir {}/file", "File exists")):
            g.user("ann", command.format(at) + " 2>&1", False, text)
        g.check(f"rm -r {at}/file {at}/shut", True)


def test_files(g):
    g.check("id", True, "uid=0")
    g.user("ann", "id", True, "uid=1000")
    g.user("ann", "whoami", True, "ann")
    g.user("nobody", "id", False)
    # Reading and writing
    g.user("ann", "cat /home/ann/private", True, "of ann")
    g.user("bob", "cat /home/ann/private", False)
    g.user("bob", "cat /home/ann/public", True, "for all")
    g.user("bob", "echo x >> /home/ann/public", False)
    g.user("bob", "cat /etc/shadow", False)
    g.check("cat /etc/shadow", True, "$6$")
    g.user("ann", "echo mine > /home/ann/new && cat /home/ann/new", True, "mine")
    g.user("bob", "echo x > /home/ann/bobs", False)
    g.user("ann", "ls /home/bob", False)
    g.user("ann", "cat /home/bob/none", False)
    g.user("ann", "mkdir /etc/d", False)
    # The owner changes permissions, others do not.
    g.user("bob", "usertest chmod 666 /home/ann/public", False)
    g.user("ann", "usertest chmod 600 /home/ann/public", True)
    g.user("bob", "cat /home/ann/public", False)
    g.user("ann", "usertest chmod 644 /etc/passwd", False)
    # A supplementary group and a directory that passes it on
    g.user("bob", "cat /project/plan", True, "of the project")
    g.user("bob", "echo more > /project/bobs", True)
    g.user("ann", "cat /project/bobs", True, "more")
    # Links do not lead around the check; the sticky bit
    g.user("bob", "usertest symlink /home/ann/private /var/tmp/way", True)
    g.user("bob", "cat /var/tmp/way", False)
    g.user("ann", "cat /var/tmp/way", False) # made by somebody else in a shared directory
    g.user("ann", "readlink /var/tmp/way", True, "/home/ann/private")
    g.user("ann", "rm /var/tmp/way", False)
    g.user("ann", "echo a > /var/tmp/a", True)
    g.user("bob", "mv /var/tmp/a /var/tmp/b", False)
    g.user("bob", "rm -f /var/tmp/way", True)
    g.user("ann", "mv /var/tmp/a /var/tmp/b", True)
    # /tmp in memory
    g.user("ann", "echo a > /tmp/a && usertest chmod 600 /tmp/a", True)
    g.user("bob", "cat /tmp/a", False)
    g.user("bob", "rm -f /tmp/a; cat /tmp/a", False)
    g.check("cat /tmp/a", True, "a")
    # chown, also of a whole directory
    g.check("mkdir -p /var/tmp/tree/sub && touch /var/tmp/tree/sub/f && chown -R ann:project /var/tmp/tree", True)
    g.user("ann", "echo x > /var/tmp/tree/sub/f", True)
    g.user("ann", "chown bob /var/tmp/tree/sub/f", False)
    g.user("ann", "chgrp audio /var/tmp/tree/sub/f", False)
    g.user("ann", "chgrp users /var/tmp/tree/sub/f", True)
    g.user("ann", "usertest umask 077 /var/tmp/closed", True)
    # The commands of rivr, on disk and in memory
    for d in ("/var/tmp", "/tmp"):
        g.user("ann", f"echo a > {d}/m && chmod 640 {d}/m && stat {d}/m", True, "0640")
        g.user("bob", f"chmod 666 {d}/m", False)
        g.user("ann", f"umask 077; echo a > {d}/u; stat {d}/u", True, "0600")
        g.check(f"chown bob:audio {d}/m && stat {d}/m", True, "1001")
        g.user("ann", f"cat {d}/m", False)
        g.user("bob", f"cat {d}/m", True, "a")
    # Symbolic links, on disk and in memory
    for d in ("/var/tmp", "/tmp"):
        g.user("ann", f"mkdir {d}/links && echo text > {d}/links/f", True)
        g.user("ann", f"chmod 700 {d}/links && ln -s links/f {d}/in && ln -s {d}/links {d}/all", True)
        g.user("ann", f"cat {d}/in && readlink {d}/all", True, f"{d}/links")
        g.user("ann", f"cat {d}/all/f", True, "text")
        g.user("ann", f"echo more >> {d}/in && cat {d}/links/f", True, "more")
        g.user("ann", f"stat {d}/in", True, "ymbolic link")
        g.user("ann", f"stat -L {d}/in", True, "egular file")
        g.user("bob", f"cat {d}/in", False)
        g.user("bob", f"rm {d}/in", False)
        g.user("bob", f"readlink {d}/links", False)
        g.user("bob", f"ln -s x {d}/in", False)
        g.user("bob", f"ln -s loop {d}/loop; cat {d}/loop", False)
        g.user("bob", f"mv {d}/loop {d}/round && readlink {d}/round && rm {d}/round", True, "loop")
        g.user("ann", f"ln -s made {d}/gone; echo x > {d}/gone && cat {d}/made", True, "x")
        g.user("ann", f"rm -r {d}/all && cat {d}/links/f", True, "text")
        g.user("ann", f"rm {d}/in && cat {d}/links/f", True, "text")
    test_links(g)
    test_hard_links(g, "/var/tmp/hard")
    test_hard_links(g, "/tmp/hard")
    # Devices and the system
    g.user("ann", "usertest /var/tmp/drop /etc/motd", True, "usertest: OK")
    g.user("ann", "cat /dev/blk0", False)
    g.user("ann", "echo x > /dev/blk0", False)
    g.user("ann", "cat /proc/cmdline", False)
    # What a blocked task waits for: only for who may debug it (kCapSuper, or its parent of the same user), also
    # through a descriptor kept across setuid. cat, started by the login shell of root, has no kCapSuper.
    def no_wait(line):
        out = g.check(line, True, "name=init")
        if " wait=" in out:
            g.failed += 1
            print(f"FAIL: wait fields of init for {line!r}: {out.strip()[-300:]!r}")
    no_wait("cat /proc/0/status")
    g.user("ann", "cat /proc/0/status", False)
    no_wait("usertest status 0 1000")
    g.user("ann", "usertest family", True, "family: parent=OK sibling=OK")
    # completions that cannot be written: the calls of the ring do not run, not twice
    g.check("usertest ringro /tmp/ringro", True, "the write ran 0 times")
    # results that cannot be written: kMap, kRemap and a socket read fail before their effect
    g.check("usertest outro", True, "outro: map -4 0, remap -4 0, read -4 1 x")
    # ring_enter returns the completions it posted, also after a wait, a signal handler, or a reply of a server
    g.check("usertest ringwait block", True, "0 wrong, read 1")
    g.check("usertest ringwait signal", True, "0 wrong, read 1")
    g.check("usertest ringwait ipc /tmp/ringwait", True, "0 wrong, read 1")
    g.user("ann", "dbg -c c /bin/env", True, "ended, code 0")
    g.user("ann", "cat /dev/drivers > /dev/null", True)
    g.user("ann", "echo stop ext2-srv > /proc/svc", False)
    g.user("ann", "swapon -w 3600000", False, "failed (err=-4)")  # how long tasks wait for swap: kErrPerm as kSwapOn
    # Ending a server needs kCapSuper, which uid 0 alone does not give: cat, started by the shell, has none
    svc = lambda: re.search(r"tmpfs-srv:#(\d+)", g.run("cat /proc/svc")[0])
    before = svc()
    g.check("echo kill tmpfs-srv | cat > /proc/svc", False)
    # The echo builtin of a subshell (no kCapSuper) reports the refusal: status 1 and EPERM, not EINTR of the raw code
    g.check("(echo kill tmpfs-srv > /proc/svc)", False, "sh: echo: write error: Operation not permitted")
    g.check("echo kill tmpfs-srv | cat > /proc/svc", False, "Operation not permitted")
    time.sleep(1)
    after = svc()
    good = bool(before and after and before.group(1) == after.group(1))
    g.passed += good
    g.failed += not good
    if not good:
        print(f"FAIL: kill by uid 0 without kCapSuper: tmpfs-srv {before and before.group(1)} -> {after and after.group(1)}")
    for command in ("kexec /none", "restart nosuch", "start httpd", "stop nosuch", "kill nosuch", "load nosuch /none", "anything"):
        g.check(f"usertest svc '{command}'", False, f"svc: {-4}")  # kErrPerm before the command
    g.check("echo kexec /none | cat > /proc/svc; dmesg | grep -F '\"kexec /none\" of'", True, "refused, it has no kCapSuper")
    # Even for kCapSuper init starts only what its tables list, with their caps
    # devmgr starts a driver of a privilege cap (parport-drv: kCapSuper) only for a writer that holds it, none for another user
    g.check("usertest mask 0x1b0 write /dev/drivers 'spawn usb parport-drv'", False, f"write: {-4}")
    g.check("usertest write /dev/drivers 'spawn usb ../bin/sh'", False, f"write: {-4}")
    g.check("su ann -c 'usertest write /dev/drivers acpi'", False, f"write: {-4}")
    g.check("su ann -c 'usertest write /dev/drivers \"spawn usb bt-srv\"'", False, f"write: {-4}")
    g.check("usertest write /dev/drivers 'spawn usb acpi-battery-drv'", False, f"write: {-4}")
    g.check("usertest write /dev/drivers 'spawn usb bt-srv'", True, "write: 16")  # uid 0, role caps only
    # Privileged drivers (privilege caps or a bound device) come from the boot modules; only a writer with kCapSuper
    # (the builtin echo of the root shell) takes a binary of /drv instead, and devmgr logs it
    g.check("usertest write /dev/drivers 'spawn 00:00.0 e1000-drv srv'", False,
            "[devmgr] e1000-drv is privileged: the boot module, not /drv/e1000-drv")
    g.check("cp /bin/usertest /drv/parport-drv; echo spawn usb parport-drv > /dev/drivers; sleep 1", True,  # it prints and ends
            "[devmgr] override: parport-drv from /drv/parport-drv for #")
    # The override is for that one request: devmgr's own starts afterwards do not take the planted binary
    out = g.run("usertest write /dev/drivers scan; usertest write /dev/drivers acpi")[0]
    good = "override:" not in out and "write: 4" in out
    g.passed += good
    g.failed += not good
    if not good:
        print(f"FAIL: devmgr took an override again: {out!r}")
    g.run("rm /drv/parport-drv")
    # kCapHwCtl (0x100): the root session and its programs, not a program started with fewer caps, nor another user
    for line, want in (("usertest caps", True), ("usertest mask 0x90 caps", False), ("su ann -c 'usertest caps'", False)):
        found = re.search(r"caps=0x([0-9a-f]+)", g.run(line)[0])
        good = bool(found) and bool(int(found.group(1), 16) & 0x100) == want
        g.passed += good
        g.failed += not good
        if not good:
            print(f"FAIL: kCapHwCtl {'expected' if want else 'unexpected'} for {line!r}: {found and found.group(0)}")
    g.run("echo start nosuch > /proc/svc; echo load nosuch /bin/cat > /proc/svc")
    ps = g.run("cat /proc/ps")[0]
    good = "nosuch" not in ps and "rshd" in ps
    g.passed += good
    g.failed += not good
    if not good:
        print(f"FAIL: start or load of a service that init does not know: {ps.strip()[-300:]!r}")
    g.user("ann", "passwd ann", False)


def test_hard_links(g, at):
    """Names of one file, on the disk or in memory"""
    other, there = ("/tmp", "/var/tmp") if at.startswith("/var") else ("/var/tmp", "/tmp")
    g.user("ann", f"mkdir {at} && echo one > {at}/a\\ file && ln {at}/a\\ file {at}/Größe && stat -c %h {at}/Größe", True, "2")
    g.user("ann", f"echo two > {at}/Größe && cat {at}/a\\ file", True, "two")
    g.user("ann", f"ln {at}/a\\ file {at}/Größe", False, "File exists")
    g.user("ann", f"ln {at}/none {at}/x", False, "No such file")
    g.user("ann", f"ln {at} {there}/dir", False, "not permitted")
    g.user("ann", f"ln {at}/a\\ file {other}/x", False, "ross-device")
    g.user("ann", f"ln -s {at} {other}/way && ln {other}/way/Größe {other}/way/third && stat -c %h {at}/third && rm {other}/way", True, "3")
    g.user("bob", f"ln {at}/third {at}/his", False) # not his directory
    g.user("bob", f"ln {at}/third {there}/his", False) # and not his file
    g.user("ann", f"usertest rename {at}/third {at}/Größe && ls {at} | wc -l", True, "3") # one file: nothing happens
    g.user("ann", f"echo other > {at}/o && usertest rename {at}/o {at}/third && cat {at}/third && cat {at}/Größe", True, "two")
    g.user("ann", f"rm {at}/a\\ file && cat {at}/Größe && stat -c %h {at}/Größe", True, "1")
    g.user("ann", f"ln {at}/Größe {at}/open && exec 3< {at}/open && rm {at}/Größe {at}/open && cat <&3", True, "two")
    g.user("ann", f"ln -s none {at}/sym && ln {at}/sym {at}/sym2 && readlink {at}/sym2", True, "none")
    g.user("ann", f"chmod 666 {at}/third && ls {at}", True, "third")
    g.user("bob", f"ln {at}/third {there}/his && stat -c %h {at}/third", True, "2")
    g.user("bob", f"rm {there}/his", False) # the file is not his, and the directory is sticky


def test_links(g):
    """Symbolic links between the disk at / and the memory at /tmp"""
    g.user("ann", "mkdir /home/ann/d && echo disk > /home/ann/d/f && mkdir /tmp/mem && echo memory > /tmp/mem/f", True)
    g.user("ann", "ln -s /home/ann/d/f /tmp/abs && ln -s ../home/ann/d /tmp/rel && ln -s /tmp/mem /home/ann/abs && ln -s ../../tmp/mem/f /home/ann/rel", True)
    g.user("ann", "cat /tmp/abs && cat /tmp/rel/f", True, "disk")
    g.user("ann", "cat /home/ann/abs/f", True, "memory")
    g.user("ann", "cat /home/ann/rel", True, "memory")
    g.user("ann", "stat -L /tmp/abs", True, "egular file")
    g.user("ann", "stat /tmp/abs", True, "ymbolic link")
    g.user("ann", "ls /tmp/rel/", True, "f")
    # Changes behind a link: at the place it leads to
    g.user("ann", "echo new > /tmp/rel/new && cat /home/ann/d/new", True, "new")
    g.user("ann", "ln -s /home/ann/d/made /tmp/dangling; echo made > /tmp/dangling && cat /home/ann/d/made", True, "made")
    g.user("ann", "mkdir /tmp/rel/sub && touch /tmp/rel/sub/x && ls /home/ann/d/sub", True, "x")
    g.user("ann", "chmod 640 /tmp/abs && stat /home/ann/d/f", True, "0640")
    g.user("ann", "mv /tmp/rel/new /home/ann/d/renamed && cat /home/ann/d/renamed", True, "new")
    g.user("ann", "mv /home/ann/d/renamed /tmp/rel/again && cat /home/ann/d/again", True, "new")
    g.user("ann", "mv /tmp/rel/again /home/ann/abs/moved && cat /tmp/mem/moved && ls /home/ann/d", True, "new")
    g.user("ann", "cat /home/ann/d/again", False)
    g.user("ann", "echo r > /home/ann/r && usertest rename /home/ann/r /tmp/rel/r && usertest rename /tmp/rel/r /home/ann/r", True) # no copy
    g.user("ann", "usertest rename /home/ann/r /home/ann/abs/r", False)
    g.user("ann", "rm /tmp/rel/made && ls /home/ann/d/made", False)
    g.user("ann", "rm /tmp/abs && cat /home/ann/d/f", True, "disk")
    g.check("mv /tmp /elsewhere", False)
    g.check("cd /home/ann/abs && cat f && cat ../../tmp/mem/f; cd /", True, "memory")
    # The kernel's own files, a loop over both, and a long way
    g.user("ann", "ln -s /dev/null /tmp/null && echo x > /tmp/null && ln -s /proc/version /home/ann/version && cat /home/ann/version", True, "rnl")
    g.user("ann", "ln -s /home/ann/b /tmp/a2; ln -s /tmp/a2 /home/ann/b; cat /tmp/a2", False)
    g.user("ann", "cd /home/ann; ln -s d/f l0; for i in 1 2 3 4 5 6 7 8 9; do ln -s l$((i-1)) l$i; done; cat l9", True, "disk")
    # No way around the permissions
    g.user("bob", "ln -s /home/ann/private /home/bob/p; cat /home/bob/p", False, "Permission denied")
    g.user("bob", "mkdir /home/ann/no", False, "not permitted")
    g.user("bob", "ln -s /etc/shadow /tmp/trap", True)
    g.user("ann", "echo x > /tmp/trap", False)
    g.check("echo x > /tmp/trap", False)
    g.check("cat /etc/shadow", True, "$6$")
    # Open, read and close in one call; binds keep the view of the process
    g.user("ann", "usertest batch /home/ann/rel 1 && usertest batch /home/ann/l9 1 && usertest batch /home/ann/d/f 1", True)
    g.user("ann", "usertest batch /tmp/a2 1", False)
    g.check("usertest bind /jail /home/ann /jail/l1", True, "disk")
    g.check("usertest bind /jail /home/ann /jail/abs/f", True, "memory")
    g.check("usertest bind /one /home/ann/l1 /one", True, "disk")
    g.check("ln -s ../etc/motd /home/ann/view; usertest bind /jail /home/ann /jail/view", True, "hello")
    g.check("usertest bind /q /etc /home/ann/l9", True, "disk") # so many replies that the client sleeps in between


def test_login(g, port):
    t = Telnet(port)
    t.login("ann", "wrong")
    t.until(b"Login incorrect")
    t.login("nobody", "secret-ann")
    t.until(b"Login incorrect")
    t.login("bob", "")  # has no password
    t.until(b"Login incorrect")
    t.login("ann", "secret-ann")
    time.sleep(0.5)
    t.sock.sendall(b"id; echo at $HOME; cat /etc/shadow; echo done.$((1+1))\r")
    out = t.until(b"done.2")
    good = b"uid=1000" in out and b"at /home/ann" in out and b"$6$" not in out and b"secret" not in out
    g.passed += good
    g.failed += not good
    if not good:
        print(f"FAIL: telnet login: {out!r}")
    # Another user must not open the terminal, its own user must.
    pts = re.findall(r"\b(\d+)\n", g.run("ls /dev/pts | cat")[0])
    g.passed += bool(pts)
    g.failed += not pts
    if pts:
        g.user("bob", f"echo x > /dev/pts/{pts[-1]}/slave", False)
    else:
        print("FAIL: /dev/pts does not list the terminal")
    t.sock.close()


def test_su(g):
    """su of users with the password of the other account; the service at /dev/auth changes the user"""
    def su(user, line, *answers, ok=True, expected=""):
        g.console.send(f"su {user} -c '{line}'\r".encode())
        for password in answers:
            g.console.receive(15, b"Password: ")
            g.console.send(password.encode() + b"\r")
        out = g.console.receive(20).decode(errors="replace")
        status = g.console.status()
        good = (status == 0) == ok and expected in out and not any(p and p in out for p in answers)
        g.passed += good
        g.failed += not good
        if not good:
            print(f"FAIL: su {user} -c {line!r} with {answers}: status {status}, {out[-400:]!r}")
        return out

    su("ann", "su -c id", "secret-root", expected="uid=0")
    su("ann", "su -c \"usertest caps\"", "secret-root", expected="caps=0x1")  # root by the service gets kCapHwCtl
    su("ann", "su -c \"cat /etc/shadow\"", "secret-root", expected="$6$")
    su("ann", "su -c \"echo changed > /etc/motd && cat /etc/motd\"", "secret-root", expected="changed")
    su("bob", "su ann -c \"id; whoami; cat /home/ann/private; id\"", "secret-ann", expected="project")
    su("bob", "cd /project; su ann -c \"cat plan\"; su - ann -c \"cat private\"", "secret-ann", "secret-ann", expected="of ann")
    su("ann", "su bob -c id", "secret-ann", ok=False, expected="wrong password")  # has none
    su("ann", "su -c id", "secret-ann", ok=False, expected="wrong password")
    su("ann", "su -c id", "", ok=False, expected="wrong password")
    su("ann", "su -c id", "secret-root" + "x" * 300, ok=False, expected="wrong password")
    g.user("ann", "su nobody -c id", False, "no user")
    # The service takes nothing from a file or from others, and one wrong password at a time
    g.user("ann", "cat /dev/auth", False)
    g.user("ann", "echo root > /dev/auth; id", True, "uid=1000")
    g.user("ann", "for i in 1 2 3; do echo wrong | su -c id & done; wait; id", True, "another try")


def test_console(g):
    """The console asks again after the end of a session, and after an interrupt"""
    def log_in(user, password):
        g.console.receive(20, b"login: ")
        g.console.log_in(user, password)

    g.console.send(b"exit\r")
    log_in("ann", "wrong")
    g.console.receive(15, b"Login incorrect")
    log_in("bob", "")
    g.console.receive(15, b"Login incorrect")
    g.console.receive(20, b"login: ")
    g.console.send(b"half a na\x03") # drops the line
    g.console.log_in("ann", "secret-ann")
    g.console.receive(20, b"\r$ \x1b[K")
    g.console.send(b"PS1='krnl-test$ '\r")
    g.console.receive()
    g.check("id", True, "uid=1000")
    g.check("pwd", True, "/home/ann")
    g.check("cat /etc/shadow", False)
    g.check("echo x > /etc/new", False)
    g.check("poweroff", False)
    g.check("echo to the terminal > /dev/tty", True, "to the terminal")
    g.check("echo fg 1 > /dev/consctl", False) # Ctrl-C would signal a process of root
    g.console.send(b"sleep 30\r")
    time.sleep(1)
    g.console.send(b"\x03")
    g.console.receive(10)
    g.console.send(b"exit\r")
    log_in("root", "secret-root")
    g.console.receive(20, b"\r$ \x1b[K")
    g.console.send(b"PS1='krnl-test$ '; export PATH=/bin:/boot\r")
    g.console.receive()
    g.check("id", True, "uid=0")


def test_passwd(g):
    g.console.send(b"passwd bob\r")
    g.console.receive(15, b"New password: ")
    g.console.send(b"for-bob\r")
    g.console.receive(15, b"Again: ")
    g.console.send(b"for-bob\r")
    g.console.receive()
    out = g.check("cat /etc/shadow", True, "bob:$6$")
    salt, digest = re.search(r"bob:\$6\$([^$]+)\$([^:]+):20000", out).groups()
    want = subprocess.run(["openssl", "passwd", "-6", "-salt", salt, "for-bob"], check=True, capture_output=True, text=True).stdout.strip()
    good = want == f"$6${salt}${digest}"
    g.passed += good
    g.failed += not good
    if not good:
        print("FAIL: passwd wrote another hash than openssl")


def test_disk(g, disk):
    """What is on the disk afterwards, by e2fsprogs"""
    subprocess.run([tool("e2fsck"), "-y", "-E", "journal_only", disk], capture_output=True) # the guest ends without umount
    def stat(path):
        out = subprocess.run([tool("debugfs"), "-R", f"stat {path}", disk], capture_output=True, text=True).stdout
        found = re.search(r"Mode:\s+0*(\d+).*\n(?:Generation.*\n)?User:\s*(\d+)\s+Group:\s*(\d+)", out)
        return tuple(int(x) for x in found.groups()) if found else out[-300:]
    for path, want in {"/home/ann/new": (644, 1000, 100), "/home/ann/public": (600, 1000, 100), "/project/bobs": (644, 1001, 500),
                       "/project/plan": (660, 70000, 500), "/etc/shadow": (600, 0, 0), "/var/tmp/tree/sub": (755, 1000, 500), "/var/tmp/tree/sub/f": (644, 1000, 100), "/var/tmp/b": (644, 1000, 100), "/var/tmp/closed": (700, 1000, 100)}.items():
        got = stat(path)
        g.passed += got == want
        g.failed += got != want
        if got != want:
            print(f"FAIL: {path} on the disk: expected {want}, got {got}")
    check = subprocess.run([tool("e2fsck"), "-fn", disk], capture_output=True, text=True)
    g.passed += check.returncode == 0
    g.failed += check.returncode != 0
    if check.returncode:
        print(f"FAIL: e2fsck: {check.stdout}")


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    begin = time.monotonic()
    # The kernel and the programs copied to the disk, some of them outside `all` (usertest belongs to the test image)
    subprocess.run(["make", "--no-print-directory", "-j4", "ARCH=x86_64", "INTERACTIVE=1", "all"] +
                   [f"build/x86_64/user/ext2_{name}.elf" for name in TOOLS], check=True, stdout=subprocess.DEVNULL)
    with tempfile.TemporaryDirectory(dir=Path("tmp").resolve() if Path("tmp").is_dir() else Path("build").resolve()) as work:
        disk = make_disk(Path(work), {"root": "secret-root", "ann": "secret-ann"})
        port = free_port()
        g = Guest(disk, port)
        try:
            g.ready()
            test_files(g)
            test_programs(g)
            test_errors(g)
            test_login(g, port)
            test_su(g)
            test_console(g)
            test_passwd(g)
            g.run("sync")
        finally:
            g.vm.terminate()
            g.vm.wait(timeout=10)
        test_disk(g, disk)
    print(f"test-users: {g.passed} passed, {g.failed} failed in {time.monotonic() - begin:.0f} s")
    return g.failed != 0


if __name__ == "__main__":
    raise SystemExit(main())
