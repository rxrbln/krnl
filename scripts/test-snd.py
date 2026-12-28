#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Programs that play at the same time: what the sound card plays has all their tones, mixed only without a free hardware stream.

Needs make INTERACTIVE=1, the ext2_* programs of test-users.py and those in PROGRAMS below. usage: test-snd.py [hda|ac97|usb|sb16|virtio|dos|record|guest]...
"""
import array
import importlib
import math
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import wave
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

users = importlib.import_module("test-users")
# QEMU audio diagnostics can interrupt a serial command echo.
# Keep them on the host's stderr, separate from the guest console.
SoundGuest = partial(users.Guest, stderr=None)
PROGRAMS = ["aplay", "midplay", "sleep", "vrtl", "dd", "wc"]
CARDS = {"hda": (["-device", "intel-hda", "-device", "hda-output,audiodev=a"], 1), "ac97": (["-device", "AC97,audiodev=a"], 1),
         "usb": (["-device", "qemu-xhci", "-device", "usb-audio,audiodev=a"], 1),
         "sb16": (["-device", "sb16,audiodev=a"], 0),  # not at 48 kHz: all is mixed
         "virtio": (["-device", "virtio-sound-pci,audiodev=a,streams=4"], 2)}  # half of the streams record
# name: rate, channels, frequency, seconds
TONES = {"low": (48000, 2, 500, 4), "mid": (48000, 2, 1300, 4), "odd": (22050, 1, 2900, 3)}
LOUD = 0.2
RECORDINGS = 4  # that start while the tones play
# Of tests/vrtl/sndtest.asm: Hz (as the time constants give them), seconds, level on the left side
DOS_TONES = {694: (1.86, 0.5), 1378: (0.6, 0.5), 440: (1.0, 0.125), 347: (0.74, 0.2), 174: (0.74, 0.5), 2093: (1.0, 0.077), 880: (1.0, 0.0625)}


def make_tone(path, rate, channels, hz, seconds):
    with wave.open(str(path), "wb") as w:
        w.setnchannels(channels), w.setsampwidth(2), w.setframerate(rate)
        w.writeframes(array.array("h", [int(LOUD * 32767 * math.sin(2 * math.pi * hz * i / rate)) for i in range(rate * seconds) for _ in range(channels)]).tobytes())


def make_fm_note(path):
    # midplay --opl reads little-endian abi::OplWrite records. Use the
    # single carrier from the host OPL test at block 5 (F-number 580, ~880 Hz).
    with path.open("wb") as out:
        def write(reg, value, at_us=0):
            out.write(struct.pack("<BBBxI", 0, reg, value, at_us))

        write(0xC0, 1)
        for slot, level in ((0, 0x3F), (3, 0)):
            write(0x20 + slot, 0x21)
            write(0x40 + slot, level)
            write(0x60 + slot, 0xF0)
            write(0x80 + slot, 0x0F)
        write(0xA0, 580 & 0xFF)
        pitch = (5 << 2) | (580 >> 8)
        write(0xB0, pitch | 0x20)
        write(0xB0, pitch, 1_000_000)


def loudest(path, hz):
    """The level of a tone in each 100 ms of a recording"""
    raw = Path(path).read_bytes()
    channels, rate = int.from_bytes(raw[22:24], "little"), int.from_bytes(raw[24:28], "little")
    s = array.array("h", raw[44:44 + (len(raw) - 44) // 4 * 4])[::channels]
    n, levels = rate // 10, []
    for at in range(0, len(s) - n, n):
        w = 2 * math.cos(2 * math.pi * hz / rate)
        a = b = 0.0
        for v in s[at:at + n]:
            a, b = v + w * a - b, a
        levels.append(2 * math.sqrt(max(0.0, a * a + b * b - w * a * b)) / n / 32767)
    return levels


def seconds_of(levels):
    """How long a tone is heard at its level, and how often it breaks off"""
    on = [abs(v - LOUD) < LOUD * 0.15 for v in levels]
    first, last = (on.index(True), len(on) - on[::-1].index(True)) if any(on) else (0, 0)
    return sum(on) / 10, sum(not v for v in on[first:last])


def status(g):
    out = g.run("cat /dev/snd/controlC0")[0]
    # Each stream has its own rate and format, independent of the card.
    card = next((line for line in out.splitlines() if line.startswith("card=0 ")), None)
    if card is None:
        raise RuntimeError(f"missing card 0 status: {out!r}")
    return {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", card)}, out


def wait_for_card(g, start=False):
    g.ready(None) # no passwords, no login
    if start:
        g.run("echo start snd-srv > /proc/svc")  # started at boot for PCI cards only
    for _ in range(10):  # the drivers start in the background
        try:
            if "pcmC0D0p" in g.run("sleep 1; ls /dev/snd")[0]:
                break
        except RuntimeError:
            pass


def test(card):
    args, streams = CARDS[card]
    with tempfile.TemporaryDirectory(dir="build") as work:
        work = Path(work)
        (work / "root/snd").mkdir(parents=True)
        for name, tone in TONES.items():
            make_tone(work / f"root/snd/{name}.wav", *tone)
        make_fm_note(work / "root/snd/note.opl")
        record = work / "out.wav"
        g = SoundGuest(users.make_disk(work, {}), users.free_port(), [],
                        ["-audiodev", f"wav,id=a,path={record},out.frequency=48000,out.channels=2,out.format=s16", *args])
        report = []

        def expect(ok, what):
            g.passed, g.failed = g.passed + bool(ok), g.failed + (not ok)
            if not ok:
                report.append(f"FAIL {card}: {what}")

        try:
            wait_for_card(g, card in ("usb", "sb16"))
            g.run("echo -n 'vol 100' > /dev/snd/controlC0")
            g.run("aplay /snd/low.wav > /tmp/1 &")
            time.sleep(1.5)
            one, text = status(g)
            expect(one.get("direct") == (streams > 0) and one.get("mixed") == (streams == 0), f"one program plays directly: {text.strip()}")
            time.sleep(4)
            g.run("aplay /snd/mid.wav > /tmp/1 & aplay /snd/low.wav > /tmp/2 & aplay /snd/odd.wav > /tmp/3 &")
            time.sleep(1.5)
            all_three, text = status(g)
            expect(all_three.get("direct", 0) + all_three.get("mixed", 0) == 3, f"three programs play: {text.strip()}")
            expect(all_three.get("direct") == (streams - 1 if streams > 1 else 0), f"mixed only without a free stream: {text.strip()}")
            expect(all_three.get("rate", 0) >= 44100, f"mixed at a rate for all of them: {text.strip()}")
            time.sleep(4)
            # /dev/snd/opl3 is hardware-only. Exercise the guest software synth over PCM.
            g.check("midplay --opl < /snd/note.opl", True, "chip=libsndsynth-opl3")
            time.sleep(1)
            idle, text = status(g)
            g.check("mkdir -p /ext2/tmp && aplay --selftest", True, "aplay OK")
            expect(idle.get("underruns") == 0, f"underruns: {text.strip()}")
            report.append(f"{card}: {text.strip()}")
        finally:
            g.vm.terminate()
            g.vm.wait()
        for name, seconds in (("low", 8), ("mid", 4), ("odd", 3)):
            heard, gaps = seconds_of(loudest(record, TONES[name][2]))
            expect(abs(heard - seconds) <= 0.5, f"{name} is heard for {heard} s of {seconds}")
            if gaps:
                report.append(f"{card}: {name} in tenths of its level: " + " ".join(f"{v / LOUD * 10:.0f}" for v in loudest(record, TONES[name][2])))
        note = sum(v > 0.03 for v in loudest(record, 880)) / 10
        expect(0.8 <= note <= 1.5, f"the FM note is heard for {note} s")
        report.append(f"test-snd {card}: {g.passed} passed, {g.failed} failed")
        return report, g.failed


def test_dos(name):
    """The Sound Blaster that vrtl has for DOS programs; as "record" on a card whose input has frames, which are silent, where
    the start of a recording must not make what plays drop out"""
    audio = "none,id=a" if name == "record" else None
    with tempfile.TemporaryDirectory(dir="build") as work:
        work = Path(work)
        (work / "root/dos").mkdir(parents=True)
        subprocess.run(["nasm", "-f", "bin", "-o", work / "root/dos/SNDTEST.COM", "tests/vrtl/sndtest.asm"], check=True)
        for tone in ("low", "mid") if audio else ():
            make_tone(work / f"root/dos/{tone}.wav", *TONES[tone])
        record = work / "out.wav"
        g = SoundGuest(users.make_disk(work, {}), users.free_port(), [],
                        ["-m", "512M", "-audiodev", audio or f"wav,id=a,path={record},out.frequency=48000,out.channels=2,out.format=s16", "-device", "intel-hda", "-device", "hda-duplex,audiodev=a" if audio else "hda-output,audiodev=a"])
        report, mixed = [], 0
        try:
            wait_for_card(g)
            g.run("echo -n 'vol 100' > /dev/snd/controlC0")
            out, step = g.run("cd /dos && vrtl SNDTEST.COM", 30)
            g.passed, g.failed = g.passed + (step == 0), g.failed + (step != 0)
            if step:
                report.append(f"FAIL {name}: step {step}: {out.strip()[-300:]}")
            if audio:  # programs of the host record, too, while the mixer plays two others
                g.run("aplay /dos/low.wav > /tmp/1 & aplay /dos/mid.wav > /tmp/2 &")
                time.sleep(1)
                mixed = status(g)[0].get("mixed")
            for _ in range(RECORDINGS if audio else 0):
                recorded = re.search(r"(\d+) /tmp/recorded", g.run("dd if=/dev/snd/pcmC0D0c of=/tmp/recorded bs=4096 count=6; wc -c /tmp/recorded")[0])
                ok = recorded and 1000 < int(recorded[1]) <= 6 * 4096 and int(recorded[1]) % 4 == 0  # reads have what is there
                g.passed, g.failed = g.passed + bool(ok), g.failed + (not ok)
                if not ok:
                    report.append(f"FAIL {name}: the host records {recorded and recorded[1]} bytes")
            time.sleep(0.5)
            counted, text = status(g)
            if counted.get("underruns") != 0 or (audio and (not counted.get("rec_frames") or mixed != 2 or counted.get("mixed") != 2)):
                g.failed += 1
                report.append(f"FAIL {name}: {text.strip()}")
            report.append(f"{name}: {text.strip().splitlines()[0]}")
        finally:
            g.vm.terminate()
            g.vm.wait()
        for hz, (seconds, level) in ({} if audio else DOS_TONES).items():
            levels = loudest(record, hz)
            most = max(levels, default=0)
            heard = sum(v > most * 0.85 for v in levels) / 10
            ok = abs(most / level - 1) < 0.2 and abs(heard - seconds) <= 0.25
            g.passed, g.failed = g.passed + ok, g.failed + (not ok)
            report.append(f"{'dos:' if ok else 'FAIL dos:'} {hz} Hz heard {heard} s of {seconds} at {most:.3f} of {level}")
        report.append(f"test-snd {name}: {g.passed} passed, {g.failed} failed")
        return report, g.failed


def test_guest(_name):
    """krnl in vrtl with a VirtIO sound card: two programs of the guest, on a card with one stream"""
    with tempfile.TemporaryDirectory(dir="build") as work:
        work = Path(work)
        (work / "root/bin").mkdir(parents=True)
        for name in ("low", "mid"):
            make_tone(work / f"root/{name}.wav", *TONES[name])
        for name in ("aplay", "sleep"):
            shutil.copy(f"build/x86_64/user/ext2_{name}.elf", work / "root/bin" / name)
        guest = work / "guest.img"
        subprocess.run([users.tool("mke2fs"), "-q", "-t", "ext4", "-F", "-E", "root_owner=0:0", "-d", work / "root", guest, "16M"], check=True)
        host = work / "host"
        (host / "root").mkdir(parents=True)
        shutil.copy(guest, host / "root/guest.img")
        shutil.copy("build/x86_64-efi/krnl.bzImage", host / "root/krnl")
        record = work / "out.wav"
        g = SoundGuest(users.make_disk(host, {}, "80M"), users.free_port(), [],
                        ["-m", "512M", "-audiodev", f"wav,id=a,path={record},out.frequency=48000,out.channels=2,out.format=s16", *CARDS["hda"][0]])
        report = []
        try:
            wait_for_card(g)
            g.run("echo -n 'vol 100' > /dev/snd/controlC0")
            # init mounts root read-write. This disk is a disposable copy inside the test image.
            g.console.send(b"vrtl -m 128 --smp 2 --kernel /krnl --disk /guest.img --append 'root=/dev/blk0'\r")
            prompt = b"\r$ \x1b[K"
            g.console.receive(40, prompt)
            time.sleep(1)
            g.console.send(b"sh -c 'cd /; cat /dev/snd/controlC0; /bin/aplay low.wav & /bin/aplay mid.wav; /bin/sleep 1; echo ended'\r")
            out = g.console.receive(20, b"\nended")
            g.console.send(b"\x01x")
            g.console.receive()
            counted, text = status(g)
            report.append(f"guest's host: {text.strip()}")
            report.append("guest: " + " ".join(re.findall(r"card=0.*", out.decode(errors="replace")))[:200])
        finally:
            g.vm.terminate()
            g.vm.wait()
        for name in ("low", "mid"):
            heard, gaps = seconds_of(loudest(record, TONES[name][2]))
            ok = abs(heard - TONES[name][3]) <= 0.5
            g.passed, g.failed = g.passed + ok, g.failed + (not ok)
            report.append(f"{'guest:' if ok else 'FAIL guest:'} {name} heard {heard} s of {TONES[name][3]}, {gaps} tenths without it")
            if not ok:
                report.append("guest: in tenths of its level: " + " ".join(f"{v / LOUD * 10:.0f}" for v in loudest(record, TONES[name][2])))
        report.append(f"test-snd guest: {g.passed} passed, {g.failed} failed")
        return report, g.failed


def main():
    users.TOOLS += PROGRAMS
    cards = sys.argv[1:] or [*CARDS, "dos", "record", "guest"]
    with ThreadPoolExecutor(len(cards)) as pool:
        results = list(pool.map(lambda card: {"dos": test_dos, "record": test_dos, "guest": test_guest}.get(card, test)(card), cards))
    for report, _ in results:
        print("\n".join(report))
    return any(failed for _, failed in results)


if __name__ == "__main__":
    sys.exit(main())
