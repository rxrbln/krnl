#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""FAT12, FAT16, FAT32 and exFAT volumes of mkfs in an x86_64 guest: read what mtools stored, change them, and let fsck and mtools judge on the host.

Needs make ARCH=x86_64 INTERACTIVE=1, mkfs.fat, fsck.fat, mkfs.exfat, fsck.exfat, mtools and mke2fs. One FAT12 volume is in the floppy drive."""

import datetime
import hashlib
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile
import time

from rivr_console import RivrConsole

TOOLS = ("cat", "cp", "sync", "cmp", "id", "ls", "mkdir", "rm", "mv", "rmdir", "shasum", "df", "dd", "truncate")
LONG_DIR, LONG_FILE = "Long Directory Name", "A rather long file name.dat"
os.environ["PATH"] += ":/sbin:/usr/sbin"


def host(*args, **options):
    return subprocess.run([str(a) for a in args], check=True, stdout=subprocess.PIPE, **options).stdout.decode(errors="replace")


def passed(text):
    print(f"ok: {text}", flush=True)


def fat_type(image):
    """The type by the count of clusters, as the specification of Microsoft says."""
    b = image.read_bytes()[:512]
    sector, cluster, reserved, fats, root, total16, _, fat16 = struct.unpack_from("<HBHBHHBH", b, 11)
    total = total16 or struct.unpack_from("<I", b, 32)[0]
    fat = fat16 or struct.unpack_from("<I", b, 36)[0]
    clusters = (total - reserved - fats * fat - (root * 32 + sector - 1) // sector) // cluster
    return (12 if clusters < 4085 else 16 if clusters < 65525 else 32), clusters, cluster * sector


def bad_clusters(image, bits):
    """How many entries of the first FAT have the bad cluster mark."""
    b = image.read_bytes()
    fat = b[struct.unpack_from("<H", b, 14)[0] * 512:]
    _, clusters, _ = fat_type(image)
    if bits == 12:
        entries = [(fat[n * 3 // 2] | fat[n * 3 // 2 + 1] << 8) >> (4 * (n & 1)) & 0xFFF for n in range(2, clusters + 2)]
    else:
        entries = [e & 0x0FFFFFFF for e, in struct.iter_unpack("<H" if bits == 16 else "<I", fat[:(clusters + 2) * bits // 8])][2:]
    return entries.count(0x0FFFFFF7 & ((1 << bits) - 1) if bits < 32 else 0x0FFFFFF7)


class Volume:
    def __init__(self, directory, name, kib, bits, *options, big=0, floppy=False, bad=(), label=None):
        self.name, self.bits, self.image, self.floppy, self.directory = name, bits, directory / f"{name}.img", floppy, directory
        with open(self.image, "wb") as f:
            f.truncate(kib * 1024)
        self.files = {}
        if not bits:
            host("mkfs.exfat", self.image)
            return
        if bad:
            (directory / "bad").write_text("".join(f"{n}\n" for n in bad))
            options = ("-l", directory / "bad", *options)
        host("mkfs.fat", *options, self.image)
        if label: # the type is not in this field
            with open(self.image, "r+b") as f:
                f.seek(54)
                f.write(label)
        self.bad = bad_clusters(self.image, bits)
        if bool(self.bad) != bool(bad):
            raise RuntimeError(f"{name}: {self.bad} bad clusters")
        actual, self.clusters, self.cluster = fat_type(self.image)
        if actual != bits or f"{bits} bit entries" not in host("fsck.fat", "-n", "-v", self.image):
            raise RuntimeError(f"{name}: FAT{actual} with {self.clusters} clusters, not FAT{bits}")
        if big:
            self.put("hello.txt", f"Hello from the host on {name}\n".encode())
            self.put("big.bin", os.urandom(big))
            host("mmd", "-i", self.image, f"::{LONG_DIR}")
            self.put(f"{LONG_DIR}/{LONG_FILE}", os.urandom(5000))

    def put(self, name, data):
        (self.directory / "in").write_bytes(data)
        host("mcopy", "-i", self.image, self.directory / "in", f"::{name}")
        self.files[name] = data

    def get(self, name):
        out = self.directory / "out"
        out.unlink(missing_ok=True)
        host("mcopy", "-i", self.image, f"::{name}", out)
        return out.read_bytes()

    def check(self, free_kib=None):
        """No damage, the files that are expected and no others, and the free space that the guest told."""
        r = subprocess.run(["fsck.fat" if self.bits else "fsck.exfat", "-n", str(self.image)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        out = r.stdout.decode(errors="replace")
        if r.returncode:
            raise RuntimeError(f"{self.name}: fsck: {out}")
        if not self.bits:
            return " ".join(out.strip().splitlines()[-2:])
        for name, data in self.files.items():
            if self.get(name) != data:
                raise RuntimeError(f"{self.name}: {name} differs")
        listed = [n for n in host("mdir", "-i", self.image, "-s", "-b", "::").splitlines() if not n.endswith("/")]
        if sorted(n.removeprefix("::/") for n in listed) != sorted(self.files):
            raise RuntimeError(f"{self.name}: files {listed}")
        if bad_clusters(self.image, self.bits) != self.bad:
            raise RuntimeError(f"{self.name}: the bad cluster marks changed")
        used, total = map(int, re.search(r"(\d+)/(\d+) clusters", out).groups())
        if free_kib is not None and free_kib != (total - used) * self.cluster // 1024:
            raise RuntimeError(f"{self.name}: {free_kib} KiB free in the guest, {total - used} clusters of {self.cluster} on the host")
        return out.strip().splitlines()[-1].rpartition(": ")[2]


class Guest:
    def __init__(self, system, volumes):
        args = ["qemu-system-x86_64", "-machine", "pc", "-smp", "2", "-m", "512M", "-display", "none", "-serial", "stdio", "-no-reboot",
                "-kernel", "build/x86_64-efi/krnl.bzImage", "-append", "", "-net", "none", "-device", "ich9-ahci,id=ahci,addr=8"]
        port = 0
        for v in [system] + volumes:
            image = getattr(v, "image", v)
            if getattr(v, "floppy", False):
                args += ["-drive", f"file={image},format=raw,if=floppy"]
                continue
            args += ["-drive", f"file={image},format=raw,if=none,id=hd{port},cache=unsafe", "-device", f"ide-hd,drive=hd{port},bus=ahci.{port}"]
            if port:
                v.device = f"/dev/blk{port}"
            port += 1
        for v in volumes:
            if v.floppy:
                v.device = f"/dev/blk{port}" # the floppy drive is found after the AHCI ports
        if os.access("/dev/kvm", os.W_OK):
            args += ["-accel", "kvm", "-cpu", "host"]
        self.vm = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.console = RivrConsole(self.vm)
        self.console.mount_disk("/dev/blk0")
        for v in volumes:
            for _ in range(100):
                self.console.command(f"test -e {v.device}")
                if self.console.status() == 0:
                    break
                time.sleep(0.2)
            else:
                raise RuntimeError(f"{v.name}: no {v.device}: {self.console.command('ls /dev')[0].decode()}")

    def run(self, line, *expected, status=0, timeout=60):
        out = self.console.command(line, timeout)[0].decode(errors="replace")
        actual = self.console.status()
        if (actual != 0) != (status != 0):
            raise RuntimeError(f"{line}: status {actual}: {out}")
        for token in expected:
            if token not in out:
                raise RuntimeError(f"{line}: missing {token!r} in {out}")
        return out

    def works(self, line):
        self.console.command(line, 60)
        return self.console.status() == 0

    def stop(self):
        self.vm.terminate()
        self.vm.wait(timeout=10)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read(guest, v, at):
    guest.run(f"ls {at}", "HELLO.TXT", "BIG.BIN", LONG_DIR)
    guest.run(f"cat {at}/hello.txt", f"Hello from the host on {v.name}")
    guest.run(f"shasum -a 256 {at}/big.bin", sha(v.files["big.bin"]), timeout=120)
    guest.run(f"shasum -a 256 '{at}/{LONG_DIR}/{LONG_FILE}'", sha(v.files[f"{LONG_DIR}/{LONG_FILE}"]))


def change(guest, v, new, small):
    """The same steps on every type. Returns the free space in KiB that df shows at the end."""
    at = f"/{v.name}"
    guest.run(f"echo mount {v.device} {at} rw > /proc/svc")
    if "hello.txt" in v.files:
        read(guest, v, at)
        guest.run(f"mv {at}/hello.txt '{at}/{LONG_DIR}/Hello moved.txt'")
        v.files[f"{LONG_DIR}/Hello moved.txt"] = v.files.pop("hello.txt")
        guest.run(f"rmdir '{at}/{LONG_DIR}'", status=1)
        guest.run(f"rm {at}/big.bin")
        guest.run(f"test -e {at}/big.bin", status=1)
        del v.files["big.bin"]
    guest.run(f"cp /ext2/new {at}/new.bin", timeout=120)
    guest.run(f"cmp /ext2/new {at}/new.bin", timeout=120)
    guest.run(f"cp /ext2/bin/id {at}/id", timeout=120)
    guest.run(f"{at}/id", "uid=0")
    guest.run(f"rm {at}/id")
    guest.run(f"mkdir '{at}/Made in krnl' {at}/gone")
    guest.run(f"cp /ext2/small '{at}/Made in krnl/A file with a long name.txt'")
    guest.run(f"mv '{at}/Made in krnl/A file with a long name.txt' {at}/renamed.txt")
    guest.run(f"cp /ext2/small '{at}/Made in krnl/Second.TXT'")
    guest.run(f"ls '{at}/Made in krnl'", "Second.TXT")
    guest.run(f"rmdir {at}/gone")
    many = " ".join(map(str, range(40))) # more entries than a cluster has
    guest.run(f"for i in {many}; do echo $i > '{at}/Made in krnl/Entry number '$i.txt || exit 1; done", timeout=120)
    guest.run(f"rm '{at}/Made in krnl/Entry number 7.txt'")
    v.files.update({f"Made in krnl/Entry number {i}.txt": f"{i}\n".encode() for i in range(40) if i != 7})
    guest.run(f"dd if=/ext2/new of={at}/grow.bin bs=1000 count=5")
    guest.run(f"truncate -s 70000 {at}/grow.bin")
    guest.run(f"dd if={at}/grow.bin of=/ext2/back bs=1000")
    guest.run(f"truncate -s 1500 {at}/grow.bin")
    guest.run(f"(cat /ext2/small >> {at}/grow.bin)")
    guest.run(f"ls {at}", "new.bin", "renamed.txt", "grow.bin", "Made in krnl")
    v.files.update({"new.bin": new, "renamed.txt": small, "Made in krnl/Second.TXT": small, "grow.bin": new[:1500] + small})
    free = int(guest.run(f"df {at}", v.device).split()[-3])
    guest.run(f"echo umount {at} > /proc/svc", timeout=120)
    guest.run(f"echo mount {v.device} {at} > /proc/svc")
    guest.run(f"shasum -a 256 {at}/new.bin /ext2/back", sha(new), sha(new[:5000] + bytes(65000)), timeout=120)
    guest.run(f"(echo -n > {at}/denied)", status=1)
    guest.run(f"echo umount {at} > /proc/svc")
    return free


def fill_root(guest, v):
    """A root of 16 entries cannot grow: a name that does not fit fails, and fits after others are gone."""
    at = f"/{v.name}"
    guest.run(f"echo mount {v.device} {at} rw > /proc/svc")
    made = 0
    while made < 16 and guest.works(f"(echo -n > {at}/F{made})"): # one entry each
        made += 1
    if not 2 <= made < 16:
        raise RuntimeError(f"{v.name}: {made} more files fit into the root")
    for full in (f"(echo -n > '{at}/Two entries are needed')", f"mkdir {at}/DIR", f"mv {at}/F0 '{at}/A longer name'", f"cp /ext2/small {at}/MORE"):
        guest.run(full, status=1)
    guest.run(f"test -e {at}/F0 -a ! -e '{at}/A longer name'")
    guest.run(f"mv {at}/F0 {at}/OTHER")
    guest.run(f"rm {at}/OTHER " + " ".join(f"{at}/F{i}" for i in range(2, made)))
    guest.run(f"cp /ext2/small '{at}/Two entries are needed'")
    guest.run(f"mkdir '{at}/{LONG_DIR}/Grows in a chain'")
    v.files.update({"Two entries are needed": v.files["renamed.txt"], "F1": b""})
    free = int(guest.run(f"df {at}", v.device).split()[-3])
    guest.run(f"echo umount {at} > /proc/svc")
    return free


def test(directory):
    volumes = [Volume(directory, "floppy", 1440, 12, big=300000, floppy=True),
               Volume(directory, "hd", 1440, 12, big=300000),
               Volume(directory, "dd", 720, 12, big=150000, bad=(40, 41, 300)),
               Volume(directory, "small", 1440, 12, "-f", 1, "-s", 2, "-r", 16, big=150000, label=b"FAT16   "),
               Volume(directory, "f16", 32 << 10, 16, "-F", 16, big=(3 << 20) + 123, bad=(100, 5000)),
               Volume(directory, "f32", 64 << 10, 32, "-F", 32, "-s", 1, big=(3 << 20) + 123),
               Volume(directory, "ex", 64 << 10, 0)]
    root = directory / "root"
    for d in ("bin", "tmp"):
        (root / d).mkdir(parents=True)
    for tool in TOOLS:
        shutil.copy(f"build/x86_64/user/ext2_{tool}.elf", root / "bin" / tool)
    new, small = os.urandom(200077), b"written by krnl\n"
    (root / "new").write_bytes(new)
    (root / "small").write_bytes(small)
    system = directory / "system.img"
    host("mke2fs", "-q", "-t", "ext2", "-F", "-d", root, system, "48M")

    free = {}
    for group in (volumes[:5], volumes[5:]): # blk-srv has two controllers: AHCI with six ports and the floppy
        guest = Guest(system, group)
        try:
            for v in group:
                free[v.name] = change(guest, v, new, small)
                if v.name == "small":
                    free[v.name] = fill_root(guest, v)
                passed(f"{v.name}: {f'FAT{v.bits}' if v.bits else 'exFAT'} read, changed and mounted again in the guest")
        finally:
            guest.stop()

    today = datetime.datetime.now(datetime.timezone.utc)
    for v in volumes:
        print(f"ok: {v.name}: {v.check(free[v.name])}", flush=True)
        if v.bits:
            if "1980-00-00" in host("mdir", "-i", v.image, "-s", "::"):
                raise RuntimeError(f"{v.name}: an entry without a date")
            stamp = re.search(r"^\S+ +bin +200077 (\S+)", host("mdir", "-i", v.image, "::"), re.M | re.I)[1]
            if stamp not in [(today - datetime.timedelta(days=d)).strftime("%Y-%m-%d") for d in (0, 1)]:
                raise RuntimeError(f"{v.name}: new.bin is dated {stamp}")
    passed("fsck finds no damage, mtools reads the files of the guest, they are dated today, df agrees with fsck")


if __name__ == "__main__":
    os.chdir(Path(__file__).resolve().parent.parent)
    Path("tmp").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir="tmp") as where:
        test(Path(where))
