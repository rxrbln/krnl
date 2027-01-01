#!/usr/bin/env python3
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""End-to-end test of rivr sshd and sftp-server on x86_64 krnl in QEMU using OpenSSH and rivr ssh."""

import filecmp
import hashlib
import os
from pathlib import Path
import select
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

TOOLS = "sshd sftp-server scp ssh sh cat ls id env sleep sync shasum stat wc".split()
PASSWD = "root:x:0:0:root:/root:/bin/sh\nann:x:1000:100:Ann:/home/ann:/bin/sh\n"
GROUP = "root:x:0:\nusers:x:100:\nproject:x:500:ann\n"


def tool(name):
    return shutil.which(name) or f"/sbin/{name}"


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def make_disk(work: Path):
    root = work / "root"
    for name in ("bin", "etc/ssh", "home/ann/.ssh", "root", "tmp"):
        (root / name).mkdir(parents=True)
    for name in TOOLS:
        src = Path(f"build/x86_64/user/ext2_{name}.elf")
        shutil.copy(src, root / "bin" / name)
        (root / "bin" / name).chmod(0o755)

    # Generate test client keys: ECDSA-P256, RSA-2048, and an unauthorized key.
    subprocess.run(["ssh-keygen", "-q", "-t", "ecdsa", "-b", "256", "-N", "", "-f", str(work / "id_ecdsa")], check=True)
    subprocess.run(["ssh-keygen", "-q", "-t", "rsa", "-b", "2048", "-N", "", "-f", str(work / "id_rsa")], check=True)
    subprocess.run(["ssh-keygen", "-q", "-t", "ecdsa", "-b", "256", "-N", "", "-f", str(work / "id_bad")], check=True)
    auth_keys = (work / "id_ecdsa.pub").read_text() + (work / "id_rsa.pub").read_text()
    (root / "home/ann/.ssh/authorized_keys").write_text(auth_keys)
    (root / "home/ann/.ssh/authorized_keys").chmod(0o600)

    root_hash = subprocess.run(["openssl", "passwd", "-6", "root-secret"], check=True, capture_output=True, text=True).stdout.strip()
    ann_hash = subprocess.run(["openssl", "passwd", "-6", "ann-secret"], check=True, capture_output=True, text=True).stdout.strip()
    shadow = f"root:{root_hash}:20000:0:99999:7:::\nann:{ann_hash}:20000:0:99999:7:::\n"

    (root / "etc/passwd").write_text(PASSWD)
    (root / "etc/passwd").chmod(0o644)
    (root / "etc/group").write_text(GROUP)
    (root / "etc/group").chmod(0o644)
    (root / "etc/shadow").write_text(shadow)
    (root / "etc/shadow").chmod(0o600)

    disk = work / "disk.img"
    subprocess.run([tool("mke2fs"), "-q", "-t", "ext4", "-F", "-E", "root_owner=0:0", "-d", str(root), str(disk), "96M"], check=True)
    owners = {
        "/home/ann": (1000, 100, 0o040755),
        "/home/ann/.ssh": (1000, 100, 0o040700),
        "/home/ann/.ssh/authorized_keys": (1000, 100, 0),
        "/etc/ssh": (0, 0, 0o040700),
        "/etc/shadow": (0, 0, 0),
    }
    cmds = []
    for path in [Path("/")] + [Path("/") / p.relative_to(root) for p in root.rglob("*")]:
        uid, gid, mode = owners.get(str(path), (0, 0, 0))
        cmds += [f"sif {path} uid {uid}", f"sif {path} gid {gid}"]
        if mode:
            cmds.append(f"sif {path} mode 0{mode:o}")
    (work / "owners").write_text("\n".join(cmds) + "\n")
    subprocess.run([tool("debugfs"), "-w", "-f", str(work / "owners"), str(disk)], check=True, capture_output=True)
    return disk


def start_qemu(disk: Path, port: int, log_path: Path):
    args = [
        "qemu-system-x86_64", "-machine", "pc", "-accel", "kvm", "-accel", "tcg", "-smp", "2", "-m", "256M",
        "-display", "none", "-serial", f"file:{log_path}", "-monitor", "none", "-no-reboot",
        "-netdev", f"user,id=net0,hostfwd=tcp:127.0.0.1:{port}-:22",
        "-device", "virtio-net-pci,netdev=net0,disable-modern=on",
        "-drive", f"file={disk},format=raw,if=none,id=hd0",
        "-device", "virtio-blk-pci,drive=hd0,disable-modern=on",
        "-kernel", "build/x86_64-efi/krnl.bzImage",
        "-append", "root=/dev/blk0 rshd.disable",
    ]
    return subprocess.Popen(args, stdin=subprocess.DEVNULL)


def wait_ssh_banner(port: int, timeout_s: float = 25.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=1.0) as s:
                s.settimeout(1.5)
                banner = s.recv(64)
                if banner.startswith(b"SSH-2.0-rivr_sshd"):
                    return banner.decode(errors="replace").strip()
        except OSError:
            pass
        time.sleep(0.25)
    raise RuntimeError("timed out waiting for krnl sshd banner")


def run_ssh(port: int, known_hosts: Path, key: Path, user: str, cmd: str,
            strict: str = "yes", extra_args=(), env=None, stdin_data=None):
    args = [
        "ssh", "-F", "/dev/null", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
        "-o", f"StrictHostKeyChecking={strict}", "-o", f"UserKnownHostsFile={known_hosts}",
        "-o", "IdentitiesOnly=yes", "-p", str(port), "-i", str(key),
        *extra_args, f"{user}@127.0.0.1",
    ]
    if cmd is not None:
        args.append(cmd)
    return subprocess.run(args, input=stdin_data, capture_output=True, text=True, timeout=20, env=env)


class Files:
    """OpenSSH's scp and sftp as one user of the guest."""

    def __init__(self, port, known_hosts, key, user="ann"):
        self.options = ["-F", "/dev/null", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "IdentitiesOnly=yes",
                        "-o", "StrictHostKeyChecking=yes", "-o", f"UserKnownHostsFile={known_hosts}", "-i", str(key)]
        self.port, self.host = str(port), f"{user}@127.0.0.1"

    def run(self, args, text=None, ok=True):
        r = subprocess.run([str(a) for a in args], input=text, capture_output=True, text=True, timeout=120)
        assert (r.returncode == 0) == ok, f"{args}: rc={r.returncode} out={r.stdout!r} err={r.stderr!r}"
        return r.stdout if ok else r.stdout + r.stderr

    def remote(self, path):
        return f"{self.host}:{path}"

    def scp(self, *args, ok=True):
        return self.run(["scp", *self.options, "-P", self.port, *args], ok=ok)

    def sftp(self, commands, ok=True):
        return self.run(["sftp", *self.options, "-P", self.port, "-b", "-", self.host], commands + "\n", ok)

    def sh(self, command):
        return self.run(["ssh", *self.options, "-T", "-p", self.port, self.host, command])


class RawSftp:
    """Single messages to the subsystem, for what clients never send."""

    def __init__(self, files):
        self.p = subprocess.Popen(["ssh", *files.options, "-p", files.port, "-s", files.host, "sftp"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.send(struct.pack(">BI", 1, 3))
        kind, body = self.answer()
        assert kind == 2 and body[:4] == struct.pack(">I", 3), (kind, body)

    def send(self, message):
        self.p.stdin.write(struct.pack(">I", len(message)) + message)
        self.p.stdin.flush()

    def answer(self):
        head = self.p.stdout.read(5)
        length, kind = struct.unpack(">IB", head)
        return kind, self.p.stdout.read(length - 1)

    @staticmethod
    def string(b):
        return struct.pack(">I", len(b)) + b

    def ask(self, kind, body, request=7):
        self.send(struct.pack(">BI", kind, request) + body)
        kind, answer = self.answer()
        assert answer[:4] == struct.pack(">I", request), answer
        return kind, answer[4:]

    def status(self, kind, body):
        answer, body = self.ask(kind, body)
        assert answer == 101, (answer, body)
        return struct.unpack(">I", body[:4])[0]

    def open(self, name, flags):
        kind, body = self.ask(3, self.string(name) + struct.pack(">II", flags, 0))
        assert kind == 102, (kind, body)
        return body

    def close(self):
        self.p.stdin.close()
        return self.p.wait(timeout=10)


def test_files(work: Path, port: int, known_hosts: Path):
    f = Files(port, known_hosts, work / "id_ecdsa")
    guest = f.sh("shasum -a 256 /bin/sshd /bin/sftp-server").split()
    for name, digest in (("sshd", guest[0]), ("sftp-server", guest[2])):
        assert digest == hashlib.sha256(Path(f"build/x86_64/user/ext2_{name}.elf").read_bytes()).hexdigest(), f"{name} is stale"

    local, back = work / "local", work / "back"
    tree = local / "tree"
    (tree / "sub/empty").mkdir(parents=True)
    back.mkdir()
    big = local / "big.bin"
    big.write_bytes(os.urandom(12 * 1024 * 1024 + 12345))
    digest = hashlib.sha256(big.read_bytes()).hexdigest()
    (tree / "text").write_text("hello\n")
    (tree / "sub/Größe €").write_bytes(bytes(range(256)) * 300)
    (tree / "sub/none").write_bytes(b"")
    (tree / "text").chmod(0o640)
    (tree / "sub").chmod(0o750)
    for p in (tree / "text", tree / "sub/Größe €", tree / "sub/none", tree / "sub/empty", tree / "sub", tree):
        os.utime(p, (1500000000, 1400000000))

    def same_tree(got: Path, times: bool):
        for p in [tree, *tree.rglob("*")]:
            q = got / p.relative_to(tree)
            assert p.is_dir() == q.is_dir() and (p.is_dir() or filecmp.cmp(p, q, shallow=False)), q
            assert not times or (int(q.stat().st_mtime), q.stat().st_mode) == (1400000000, p.stat().st_mode), (q, q.stat())
        assert len(list(got.rglob("*"))) == len(list(tree.rglob("*")))

    start = time.monotonic()
    f.sftp(f"put {big} up.bin")
    up = time.monotonic() - start
    assert f.sh("shasum -a 256 up.bin").split()[0] == digest
    start = time.monotonic()
    f.sftp(f"get up.bin {back}/big.bin")
    down = time.monotonic() - start
    assert filecmp.cmp(big, back / "big.bin", shallow=False)
    print(f"7. sftp put and get of {big.stat().st_size} bytes, SHA-256 in the guest: PASS ({up:.2f} s, {down:.2f} s)")

    f.scp(big, f.remote("scp.bin"))
    assert f.sh("shasum -a 256 scp.bin").split()[0] == digest
    f.scp(f.remote("scp.bin"), back / "scp.bin")
    assert filecmp.cmp(big, back / "scp.bin", shallow=False)
    f.scp("-r", tree, f.remote("plain"))
    f.scp("-r", f.remote("plain"), back / "plain")
    same_tree(back / "plain", False)
    os.utime(tree / "text", (1500000000, 1400000000))  # comparing has read it
    f.scp("-r", "-p", tree, f.remote("kept"))
    f.scp("-r", "-p", f.remote("kept"), back / "kept")
    same_tree(back / "kept", True)
    assert f.sh("stat -c '%u %g %a %X %Y' kept/text").split() == ["1000", "100", "640", "1500000000", "1400000000"]
    print("8. scp both ways, -r and -r -p with modes and times: PASS")

    f.scp("-O", "-r", "-p", tree, f.remote("legacy"))
    f.scp("-O", "-r", "-p", f.remote("legacy"), back / "legacy")
    same_tree(back / "legacy", True)
    f.scp("-O", big, f.remote("legacy.bin"))
    f.scp("-O", f.remote("legacy.bin"), back / "legacy.bin")
    assert filecmp.cmp(big, back / "legacy.bin", shallow=False)
    print("9. scp -O both ways: PASS")

    out = f.sftp("pwd\nls -l kept\nls -1 kept/sub\nrename kept/text kept/moved\nsymlink moved kept/link\nls -l kept\n"
                 "chmod 600 kept/moved\nrm legacy.bin\nrename up.bin scp.bin\nmkdir new\nrmdir new\nls -1")
    for part in ("/home/ann", "-rw-r-----", "kept/moved", "kept/sub/Größe €", "lrwxrwxrwx"):
        assert part in out, (part, out)
    names = out[out.rindex("sftp> ls -1"):].split("\n")
    assert "scp.bin" in names and not {"up.bin", "legacy.bin", "new"} & set(names), names
    assert f.sh("cat kept/link; stat -c %a kept/moved") == "hello\n600\n"
    f.sftp(f"get /proc/version {back}/version")
    assert (back / "version").read_text() == f.sh("cat /proc/version")
    print("10. listing, rename, symlink, chmod, mkdir, rmdir, remove: PASS")

    for command, text in (("get missing", "not found"), ("rm missing", "No such file"), ("rm kept", "Failure"),
                          ("rmdir kept", "Failure"), ("cd missing", "No such file"), ("rename -l scp.bin kept/moved", "Failure"),
                          ("get /etc/shadow", "Permission denied"), (f"put {tree}/text /etc/passwd", "Permission denied"),
                          ("mkdir /etc/new", "Permission denied")):
        out = f.sftp(command, ok=False)
        assert text in out, (command, out)
    assert "No such file" in f.scp(f.remote("missing"), back, ok=False)
    assert "ermission denied" in f.scp(f.remote("/etc/shadow"), back, ok=False)
    print("11. errors, and the rights of the user: PASS")

    raw = RawSftp(f)
    handles = [raw.open(b"many%d" % i, 1 | 2 | 8) for i in range(100)]
    for i, h in enumerate(handles):
        assert raw.status(6, h + struct.pack(">Q", 0) + raw.string(b"%d" % i)) == 0
    for i, h in enumerate(handles):
        kind, body = raw.ask(5, h + struct.pack(">QI", 0, 100))
        assert kind == 103 and body[4:] == b"%d" % i, (i, kind, body)
    # beyond 4 GiB nothing wraps around: reads are at the end, writes make the file longer or fail
    far = struct.pack(">Q", 1 << 32)
    assert raw.status(5, handles[0] + far + struct.pack(">I", 10)) == 1
    assert raw.status(6, handles[0] + far + raw.string(b"wrapped")) in (0, 4)
    kind, body = raw.ask(5, handles[0] + struct.pack(">QI", 0, 100))
    assert body[4:].rstrip(b"\0") == b"0", body
    high = struct.pack(">Q", 3 << 30)
    assert raw.status(6, handles[1] + high + raw.string(b"sparse")) == 0
    assert raw.ask(5, handles[1] + high + struct.pack(">I", 100))[1][4:] == b"sparse"
    for h in handles:
        assert raw.status(4, h) == 0
    assert raw.status(4, handles[0]) == 4  # closed
    assert raw.status(5, raw.string(b"") + struct.pack(">QI", 0, 1)) == 4
    assert raw.status(17, struct.pack(">I", 0xFFFFFFFF)) == 5
    assert raw.status(99, b"") == 8
    # requests in one write, many more than the pipes hold
    data = raw.open(b"scp.bin", 1)
    body = big.read_bytes()
    count = 2000
    raw.p.stdin.write(b"".join(raw.string(struct.pack(">BI", 5, i) + data + struct.pack(">QI", i * 4096, 4096)) for i in range(count)))
    raw.p.stdin.flush()
    for i in range(count):
        kind, answer = raw.answer()
        assert kind == 103 and answer == struct.pack(">II", i, 4096) + body[i * 4096:][:4096], i
    assert raw.close() == 0
    raw = RawSftp(f)
    raw.p.stdin.write(b"\xff\xff\xff\xff")
    assert raw.close() != 0
    print("12. 100 handles, offsets beyond 32 bits, bad messages, 2000 requests at once: PASS")

    # sshd exchanges keys after 256 MiB, while the client still sends
    total = 300 << 20
    p = subprocess.Popen(["ssh", *f.options, "-T", "-p", f.port, f.host, "wc -c"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    start = time.monotonic()
    block = os.urandom(1 << 20)
    for _ in range(total >> 20):
        p.stdin.write(block)
    out = p.communicate(timeout=120)[0]
    assert p.returncode == 0 and int(out) == total, (p.returncode, out)
    print(f"13. new keys during an upload of {total >> 20} MiB: PASS ({time.monotonic() - start:.1f} s)")


def test_interrupt(port: int, known_hosts: Path, key: Path):
    ssh = ["ssh", *Files(port, known_hosts, key).options, "-tt", "-p", str(port), "ann@127.0.0.1"]

    def until(p, text: bytes, timeout_s: float):
        out, end = b"", time.monotonic() + timeout_s
        while text not in out:
            assert select.select([p.stdout], [], [], max(0, end - time.monotonic()))[0], (text, out)
            data = os.read(p.stdout.fileno(), 4096)
            assert data, (text, out)
            out += data

    for command in ([], ["echo ready; sleep 20"]):
        p = subprocess.Popen([*ssh, *command], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        try:
            if not command:
                p.stdin.write(b"echo rea''dy; sleep 20\r")
            until(p, b"ready\r\n", 10)
            time.sleep(0.5)
            p.stdin.write(b"\x03")
            if command:
                assert p.wait(timeout=2) != 0
            else:
                p.stdin.write(b"echo rc=$?\r")
                until(p, b"rc=130", 2)
                p.stdin.write(b"exit\r")
                p.wait(timeout=5)
        finally:
            p.kill()
            p.wait()
    print("14. Ctrl-C ends the program of a shell (rc=130) and a single command: PASS")


def main():
    work = Path(tempfile.mkdtemp(prefix="krnl-sshd-"))
    q = None
    try:
        disk = make_disk(work)
        rivr_ssh = work / "rivr-ssh"
        subprocess.run(["rivr/build/rivr", "-O2", "rivr/tests/tools/ssh.rv", "-o", str(rivr_ssh)], check=True)
        known_hosts = work / "known_hosts"
        port = free_port()

        # --- Boot 1 ---
        q = start_qemu(disk, port, work / "boot1.log")
        banner = wait_ssh_banner(port)
        print(f"Boot 1 banner: {banner}")

        # 1. ECDSA-P256 publickey + privilege drop + supplementary group + env
        r = run_ssh(port, known_hosts, work / "id_ecdsa", "ann",
                    "id; echo HOME=$HOME USER=$USER", strict="accept-new", extra_args=["-T"])
        assert r.returncode == 0, f"Test 1 failed: rc={r.returncode} out={r.stdout!r} err={r.stderr!r}"
        assert "uid=1000" in r.stdout and "gid=100" in r.stdout, f"Unexpected id: {r.stdout!r}"
        assert "HOME=/home/ann USER=ann" in r.stdout, f"Unexpected env: {r.stdout!r}"
        print(f"1. ECDSA publickey + privilege drop + env: PASS ({r.stdout.strip().replace(chr(10), ' | ')})")

        # 2. RSA-SHA2 publickey + /etc/shadow permission isolation
        r = run_ssh(port, known_hosts, work / "id_rsa", "ann", "cat /etc/shadow", extra_args=["-T"])
        assert r.returncode != 0 and "$6$" not in r.stdout, f"Test 2 failed: rc={r.returncode} out={r.stdout!r}"
        print("2. RSA-SHA2 publickey + /etc/shadow isolation: PASS")

        # 3. Unauthorized key rejected
        r = run_ssh(port, known_hosts, work / "id_bad", "ann", "echo nope", extra_args=["-T"])
        assert r.returncode != 0 and "nope" not in r.stdout, f"Test 3 failed: rc={r.returncode}"
        print("3. Unauthorized key rejected: PASS")

        # 4. Interactive PTY + TERM forwarding
        env = dict(os.environ, TERM="xterm-256color")
        r = run_ssh(port, known_hosts, work / "id_ecdsa", "ann", None,
                    extra_args=["-tt"], env=env, stdin_data="echo TERM=$TERM\nexit 0\n")
        assert r.returncode == 0 and "TERM=xterm-256color" in r.stdout, \
            f"Test 4 failed: rc={r.returncode} out={r.stdout!r} err={r.stderr!r}"
        print("4. Interactive PTY + TERM=xterm-256color: PASS")

        # 5. Concurrent multi-session SSH on krnl
        p_a = subprocess.Popen(
            ["ssh", "-F", "/dev/null", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
             "-o", "StrictHostKeyChecking=yes", "-o", f"UserKnownHostsFile={known_hosts}",
             "-o", "IdentitiesOnly=yes", "-p", str(port), "-i", str(work / "id_ecdsa"),
             "ann@127.0.0.1", "sleep 1; echo sessA"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        time.sleep(0.25)
        r_b = run_ssh(port, known_hosts, work / "id_rsa", "ann", "echo sessB", extra_args=["-T"])
        out_a, err_a = p_a.communicate(timeout=20)
        assert p_a.returncode == 0 and "sessA" in out_a and r_b.returncode == 0 and "sessB" in r_b.stdout, \
            f"Test 5 failed: A=({p_a.returncode},{out_a!r},{err_a!r}) B=({r_b.returncode},{r_b.stdout!r})"
        print("5. Concurrent multi-session SSH on krnl: PASS")

        # 6. /etc/shadow ($6$ SHA-512) password auth + wrong password rejection via rivr ssh
        r_ok = subprocess.run(
            [str(rivr_ssh), "-p", str(port), "-l", "ann", "127.0.0.1", "echo shadow-pw-ok"],
            env=dict(os.environ, SSHPASS="ann-secret"), capture_output=True, text=True, timeout=20,
        )
        assert r_ok.returncode == 0 and "shadow-pw-ok" in r_ok.stdout, \
            f"Test 6a failed: rc={r_ok.returncode} out={r_ok.stdout!r} err={r_ok.stderr!r}"
        r_bad = subprocess.run(
            [str(rivr_ssh), "-p", str(port), "-l", "ann", "127.0.0.1", "echo nope"],
            env=dict(os.environ, SSHPASS="wrong-secret"), capture_output=True, text=True, timeout=20,
        )
        assert r_bad.returncode != 0 and "nope" not in r_bad.stdout, "Test 6b failed: wrong password accepted"
        print("6. /etc/shadow ($6$ SHA-512) password auth + rejection: PASS")

        test_files(work, port, known_hosts)
        test_interrupt(port, known_hosts, work / "id_ecdsa")

        # 15. Sync disk, reboot krnl, verify persistent host key with StrictHostKeyChecking=yes!
        r_sync = run_ssh(port, known_hosts, work / "id_ecdsa", "ann", "sync; echo synced", extra_args=["-T"])
        assert r_sync.returncode == 0 and "synced" in r_sync.stdout
        q.terminate()
        q.wait(timeout=10)
        q = None

        port2 = free_port()
        q = start_qemu(disk, port2, work / "boot2.log")
        wait_ssh_banner(port2)
        # Update known_hosts port entry to port2 so StrictHostKeyChecking=yes checks the exact same host key!
        kh = known_hosts.read_text().replace(f"]:{port} ", f"]:{port2} ")
        known_hosts.write_text(kh)
        r_persist = run_ssh(port2, known_hosts, work / "id_ecdsa", "ann", "echo persist-reboot-ok",
                            strict="yes", extra_args=["-T"])
        assert r_persist.returncode == 0 and "persist-reboot-ok" in r_persist.stdout, \
            f"Test 15 failed: rc={r_persist.returncode} out={r_persist.stdout!r} err={r_persist.stderr!r}"
        print("15. Persistent host key across krnl reboot (StrictHostKeyChecking=yes): PASS")
        print("ALL 15 END-TO-END KRNL SSHD TESTS PASSED!")
    finally:
        if q is not None:
            q.terminate()
            try:
                q.wait(timeout=5)
            except subprocess.TimeoutExpired:
                q.kill()
        if os.environ.get("KEEP_TMP"):
            print(f"Kept work dir: {work}")
        else:
            shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
