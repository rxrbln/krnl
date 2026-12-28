# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""Functional checks of installed commands. A standalone % substitutes the executable under test."""

import hashlib
import re
import socket
import struct
import threading
import time
from contextlib import contextmanager


def cases():
    # Files and metadata, in a fresh directory on each disposable disk.
    yield "basename", "% /one/two.txt .txt", "two"
    yield "dirname", "% /one/two", "/one"
    yield "cat", "% a", "krnl"
    yield "echo", "% hello", "hello"
    yield "printf", "% '%s-%d' answer 42", "answer-42"
    yield "printf", r"% '%.3b' 'a\011bZ' | xxd -p", "^610962$"
    yield "printf", r"% '[%4.3b]' 'a\0000bZ' | xxd -p", "^5b206100625d$"
    yield "printenv", "% TMPDIR", "/tmp"
    yield "true", "%"
    yield "false", "%", "", 1
    yield "test", "% -f a && ! % -e absent"
    yield "sh", "% -c 'echo $((6*7))'", "42"
    yield "sh", r"""% -c 'printf "%.3b" "a\011bZ"' | xxd -p""", "^610962$"
    yield "sh", r"""printf '[%*.*s]' 5 2 abc && printf '%2$s %1$s' one two""", r"^\[   ab\]two one$"
    yield "sh", """% -c 'trap "echo caught" TERM; kill -TERM $$; echo alive'""", "^caught\nalive$"
    yield "sh", """% -c 'trap "" TERM; kill -TERM $$; echo ignored'""", "^ignored$"
    yield "sh", """% -c 'trap "echo bad" TERM; trap - TERM; kill -TERM $$; echo bad'""", "^(?!.*bad)", 143
    yield "sh", r"""printf '#!/bin/sh\necho "$#:$1:$2"\n' > runme && chmod 755 runme && ./runme "a b" "" """, "^2:a b:$"
    yield "sh", r"""printf '#!/usr/bin/env sh\n# test interpreter argument and long header\necho env-ok\n' > envsh && chmod 755 envsh && ./envsh""", "^env-ok$"
    yield "sh", r"""printf '#!./loopme\n' > loopme && chmod 755 loopme && ./loopme""", "", 126
    yield "xargs", "echo ok | % ./runme arg", "^2:arg:ok$"
    yield "make", r"""printf 'all:\n\t./runme made ok\n' > script.mk && % -f script.mk""", "^2:made:ok$"
    yield "sh", """echo 'import std; fn isize main() { printf("native-ok"); 0 }' > demo.rv && $B/rivr -Os demo.rv -o demo && ./demo""", "^native-ok$"
    attrs = "41 42 640 1000000000"
    yield "cp", "install -o 41 -g 42 -m 640 a base && touch -d @1000000000 base && % -a base cloned && stat -c '%u %g %a %Y' cloned", attrs
    yield "tar", "% -cf meta.tar base && mkdir untar && cd untar && % -xf ../meta.tar && stat -c '%u %g %a %Y' base", attrs
    yield "cpio", "echo base | % -o -F meta.cpio && mkdir uncpio && cd uncpio && % -im -F ../meta.cpio && stat -c '%u %g %a %Y' base", attrs
    yield "sh", """% -c 'p=$$; trap "echo caught" TERM; (sleep 0.1; kill -TERM $p) & sleep 0.6 & wait $!; echo wait:$?; wait'""", "^caught\nwait:143$"
    yield "sh", r"""% -c 'trap "" TERM; exec sh -c "kill -TERM \$\$; echo inherited"'""", "^inherited$"
    yield "sh", r"""% -c 'trap "echo bad" TERM; exec sh -c "kill -TERM \$\$; echo bad"'""", "", 143
    yield "env", "% X=env ./runme via env", "^2:via:env$"
    yield "sh", "chmod 644 runme && ./runme", "", 126
    yield "tar", "mkdir tree && cp a tree/file && ln -s file tree/link && touch -d @1000000000 tree && % -cf dirs.tar tree && cd untar && % -xf ../dirs.tar && test -L tree/link && stat -c %Y tree", "^1000000000$"
    yield "cpio", r"""printf 'tree\ntree/file\ntree/link\n' | % -o -F dirs.cpio && cd uncpio && % -idm -F ../dirs.cpio && test -L tree/link && stat -c %Y tree""", "^1000000000$"
    yield "pwd", "%", "/coverage"
    yield "ls", "% -1 .", "^a$"
    yield "mkdir", "% -p sub/dir && test -d sub/dir"
    yield "rmdir", "mkdir empty && % empty && test ! -e empty"
    yield "touch", "% fresh && test -f fresh"
    yield "cp", "% a copy && cmp a copy"
    yield "mv", "cp a before && % before after && test ! -e before && cmp a after"
    yield "rm", "cp a remove && % remove && test ! -e remove"
    yield "chmod", "cp a mode && % 640 mode && stat -c %a mode", "640"
    yield "chown", "cp a owner && % 42 owner && stat -c %u owner", "^42$"
    yield "chgrp", "cp a group && % 43 group && stat -c %g group", "^43$"
    yield "stat", "% -c %s a", "^5$"
    yield "ln", "% a alias && cmp a alias && stat -c %h alias", "^2$"
    yield "readlink", "ln -s a sym && % sym", "^a$"
    yield "realpath", "% ./a", "/coverage/a"
    yield "find", "% . -name a", r"\./a"
    yield "tree", "mkdir branch && cp a branch/leaf && % branch", "leaf"
    yield "du", "% -k a", r"[0-9]+\s+a"
    yield "df", "%", r"[0-9]+% +/$"
    yield "df", "% $V", r"[0-9]+% +/"
    yield "df", "$B/krnl_io --ext2 $V"
    yield "df", "$B/krnl_io --tmpfs /tmp/note"
    yield "df", "ln -s $B/cat disk-link && $B/krnl_io --ext2 disk-link"
    yield "df", "ln -s /tmp/note mem-link && $B/krnl_io --tmpfs mem-link"
    yield "df", "ln -s absent dangling && % dangling", "No such file or directory", 1
    yield "df", "% -i .", r"[0-9]+% +\.$"
    yield "df", "% a", r"[0-9]+% +a$"
    yield "df", "% . a | awk 'NR == 2 {n=$2} NR == 3 {if ($2 == n && n > 0) print \"same\"}'", "^same$"
    yield "df", "% missing", "No such file or directory", 1
    yield "file", "% a", "ASCII"
    yield "mktemp", "% -d", r"tmp\.[A-Za-z0-9]+"
    yield "mknod", "% named p && test -p named"
    yield "install", "% -m 600 a installed && cmp a installed && stat -c %a installed", "600"
    yield "dd", "% if=a of=part bs=1 count=2 && cat part", "^kr$"
    yield "truncate", "% -s 12 trunc && stat -c %s trunc", "^12$"
    yield "shred", "cp a wipe && % -n 1 -z wipe && xxd -p wipe", "0000000000"
    yield "sync", "%"
    yield "fdisk", "truncate -s 4M disk && % disk new mbr add 1M show", "partition 1"
    yield "mount", "%", "ext2|tmpfs|proc"
    yield "mount", "mkdir saved && echo original > saved/a && % --bind . ./saved"
    yield "mount", "%", r"/coverage on .*/coverage/saved type none \(rw,bind\)"
    yield "mount", "cat saved/a", "^krnl$"
    yield "mount", "% --bind . saved", "busy|Busy", 1
    yield "umount", "% saved/ && cat saved/a", "^original$"
    yield "mount", "% > mounts && ! grep /coverage/saved mounts"
    yield "umount", "% ./saved", "No such file or directory", 1
    yield "umount", "% /missing-mount", "No such file or directory", 1
    yield "mount", "% --bind missing-source saved", "No such file or directory", 1
    yield "mount", "% --bind $TMPDIR/coverage /test-bind && cat /test-bind/a", "^krnl$"
    yield "umount", "% /test-bind && test ! -e /test-bind/a"
    yield "mount", "% --bind / /rootview && cat /rootview/proc/version", "^krnl "
    yield "mount", "cmp a /rootview$TMPDIR/coverage/a"
    yield "umount", "% /rootview && test ! -e /rootview/proc/version"
    yield "losetup", "% -f", "^/dev/loop0$"
    yield "losetup", "printf ABCDEFGH > backing && % -o 2 /dev/loop0 backing"
    yield "cat", "% /dev/loop.ino", "^[1-9][0-9]*$"
    yield "cat", "% /dev/loop.ids", "^loop-ino 1\n[1-9][0-9]* [1-9][0-9]*\nend$"
    yield "lsblk", "% -bnp /dev/loop0", "^/dev/loop0 6 loop$"
    yield "lsblk", "% -bnp /dev/loop0.parts", "", 1
    yield "losetup", "% -a", r"/dev/loop0: .*/coverage/backing"
    yield "losetup", "% -f", "^/dev/loop1$"
    yield "losetup", "% /dev/loop0 backing", "busy", 1
    yield "losetup", "% -d /dev/loop0 < /dev/loop0", "busy", 1
    yield "losetup", "mv backing moved && cat /dev/loop0 && mv moved backing", "^CDEFGH$"
    yield "losetup", "printf xyz > /dev/loop0 && cat backing", "^ABxyzFGH$"
    yield "losetup", "% -d /dev/loop0 && test ! -e /dev/loop0"
    yield "losetup", "% -d /dev/loop0", "No such", 1
    yield "losetup", "% -r /dev/loop0 backing && cat /dev/loop0", "^ABxyzFGH$"
    yield "losetup", "% -o 2 /dev/loop1 backing", "busy", 1
    yield "losetup", "if echo bad > /dev/loop0; then exit 1; fi; cat backing", "^ABxyzFGH$"
    yield "losetup", "% -r /dev/loop7 backing && % -d /dev/loop0 && % -f", "^/dev/loop0$"
    yield "losetup", "cat /dev/loop7", "^ABxyzFGH$"
    yield "losetup", "% -d /dev/loop7"
    yield "losetup", "flock backing % /dev/loop0 backing", "busy", 1
    yield "losetup", "% -f", "^/dev/loop0$"
    # Concurrent writable claims through two names must leave exactly one mapping.
    yield "losetup", "ln backing alias-image && ( % /dev/loop3 backing & % /dev/loop4 alias-image; wait; test -e /dev/loop3 || test -e /dev/loop4 )", "busy"
    yield "losetup", "% -a | wc -l", "^ *1$"
    yield "losetup", "if test -e /dev/loop3; then % -d /dev/loop3; else % -d /dev/loop4; fi"
    for scheme in ("mbr", "gpt"):
        yield "fdisk", f"truncate -s 8M disk && % disk new {scheme} add 4M show", "partition 1"
        yield "losetup", "% /dev/loop2 disk"
        yield "lsblk", "% -bnp /dev/loop2p1", "^/dev/loop2p1 4194304 part$"
        yield "lsblk", "% -bdnp | grep /dev/loop", "^/dev/loop2 8388608 loop$"
        yield "blkid", 'mkfs.ext2 -F -q -b 1024 -I 256 -N 128 /dev/loop2p1 4M && % -s TYPE', '^/dev/loop2p1: TYPE="ext2"$'
        yield "losetup", "% -d /dev/loop2 < /dev/loop2p1", "busy", 1
        yield "losetup", "% -d /dev/loop2 && rm disk"
    yield "tty", "%", "^/dev/"
    yield "tty", "% </dev/null", "^not a tty$", 1
    yield "groups", '% > group-list && $B/id-rivr -Gn > ids && cmp group-list ids'
    yield "renice", "% 19 -p 0", "new priority 19"
    yield "logger", "% -s -t probe hello", "probe: hello"
    yield "vmstat", "%", "free_pages="
    yield "iostat", "%", "dirty_flushes="
    yield "flock", "% -n lock echo locked", "^locked$"
    yield "flock", "% lock $B/flock -n lock echo bad", "", 1
    yield "flock", "% -s lock $B/flock -ns lock echo shared", "^shared$"
    yield "lsblk", "% -bnp /dev/blk0", r"^/dev/blk0 [1-9][0-9]* disk$"
    yield "findmnt", "% -n -o FSTYPE -T $V", "^ext2$"
    yield "losetup", "truncate -s 4194304 volume && % /dev/loop0 volume && mkfs.ext2 -F -q -b 1024 -I 256 -N 128 /dev/loop0 4M"
    yield "blkid", "% -s TYPE -o value /dev/loop0", "^ext2$"
    yield "fsck.ext2", "% -n /dev/loop0", "allocation counts consistent"
    yield "fsck.ext2", "% -y volume", "loop backing", 8
    # The old name can disappear or refer to a different file of the same size.
    yield "fsck.ext2", "mv volume active && cp active clean && % -y clean", "allocation counts consistent"
    yield "fsck.ext2", "ln clean volume && % -y volume", "allocation counts consistent"
    yield "losetup", "% -r /dev/loop1 active", "busy", 1
    yield "fsck.ext2", "% -y active", "loop backing", 8
    yield "fsck.ext2", "ln active othername && % -y othername", "loop backing", 8
    yield "losetup", "% /dev/loop1 othername", "busy", 1
    yield "losetup", "% -d /dev/loop0 && rm volume othername && mv active volume"
    yield "fsck.ext2", "% -y volume", "allocation counts consistent"
    yield "dd", r"printf '\0\0\0\0' | % of=volume bs=1036 seek=1 conv=notrunc"
    yield "fsck.ext2", "% -n volume", "mismatch", 4
    yield "fsck.ext2", "% -y volume", "repaired allocation metadata", 1
    yield "fsck.ext2", "cmp volume clean && % -y volume", "allocation counts consistent"
    yield "dd", r"printf '\0\0\0\0' | % of=volume bs=1036 seek=1 conv=notrunc && losetup /dev/loop0 volume"
    yield "fsck.ext2", "% -y /dev/loop0", "repaired allocation metadata", 1
    yield "fsck.ext2", "cmp volume clean && rm clean && % -n /dev/loop0", "allocation counts consistent"
    yield "mount", "mkdir mpoint && % -t ext2 /dev/loop0 mpoint && echo disk > mpoint/item"
    yield "fsck.ext2", "% -y /dev/loop0", "busy", 8
    yield "losetup", "% -d /dev/loop0", "busy", 1
    yield "umount", "% mpoint && mount -r -t ext2 /dev/loop0 mpoint && cat mpoint/item", "^disk$"
    yield "mount", "if echo bad > mpoint/item; then exit 1; fi; cat mpoint/item", "^disk$"
    yield "umount", "% mpoint && losetup -d /dev/loop0"
    # Keep slot zero occupied while init selects and later releases its own slot.
    yield "losetup", "% -r /dev/loop0 backing"
    yield "mount", "% -o loop -t unknown volume mpoint", "", 1
    yield "losetup", "% -f", "^/dev/loop1$"
    yield "mount", "% -o loop -t ext2 ./volume mpoint && cat mpoint/item", "^disk$"
    yield "losetup", "% -d /dev/loop1", "busy", 1
    yield "umount", "% mpoint < /dev/loop1", "busy", 1
    yield "umount", "% mpoint && test ! -e /dev/loop1 && test -e /dev/loop0"
    yield "mount", "% -r volume mpoint && cat mpoint/item", "^disk$"
    yield "mount", "if echo bad > mpoint/item; then exit 1; fi; cat mpoint/item", "^disk$"
    yield "umount", "% mpoint && test ! -e /dev/loop1 && losetup -d /dev/loop0"
    yield "mount", "dd if=volume of=padded bs=512 seek=1 && % -r -o loop,offset=512 -t ext2 padded mpoint && cat mpoint/item", "disk$"
    yield "umount", "% mpoint && test ! -e /dev/loop0 && rm padded"
    # One group, with the inode table after the superblock, descriptor and two maps.
    table = 5 * 1024
    root = table + 128 * 256
    lost = root + 1024
    # Orphan item after ., .. and lost+found, corrupt its link count and make .. point to itself.
    yield "dd", rf"printf '\0\0\0\0' | % of=volume bs={root + 12 + 12 + 20} seek=1 conv=notrunc"
    yield "dd", rf"printf 'X' | % of=volume bs={table + 11 * 256 + 26} seek=1 conv=notrunc"
    yield "dd", rf"printf '\013' | % of=volume bs={lost + 12} seek=1 conv=notrunc"
    yield "fsck.ext2", "% -n volume", "", 4
    yield "fsck.ext2", "% -y volume", "", 1
    yield "fsck.ext2", "% -n volume"
    yield "xxd", f"% -p -s {lost + 12} -l 4 volume", "^02000000$"
    yield "mount", "losetup /dev/loop0 volume && % -r -t ext2 /dev/loop0 mpoint"
    yield "cat", "test ! -e mpoint/item && % 'mpoint/lost+found/#12'", "^disk$"
    yield "stat", "% -c %h 'mpoint/lost+found/#12'", "^1$"
    yield "umount", "% mpoint && losetup -d /dev/loop0 && rm volume"
    yield "hostname", "% test-node && uname -n && % krnl", "^test-node$"
    yield "hostname", "% 'bad name'", "Invalid argument", 1
    yield "hostname", """echo 'import sys; import std.sys; fn isize main() { if (krnl_setuid(42,42) < 0) return 2; if (sethostname("bad",3) == -1) 0 else 1 }' > deny.rv && $B/rivr -Os deny.rv -o deny && ./deny && %""", "^krnl$"
    yield "uname", "set -- $(cat /proc/version); test \"$(uname -r)\" = \"$2\""
    yield "cp", "% --reflink=always a clone-test", "Function not implemented", 1
    yield "mknod", "% char-test c 1 3", "Function not implemented", 1
    yield "install", "touch -d @1000000000 a && % -p -o 41 -g 42 -m 640 a preserved && stat -c '%u %g %a %Y' preserved", "^41 42 640 1000000000$"
    yield "printf", "% '%s' a b c d e f g h i j k l m n o p q r s t", "^abcdefghijklmnopqrst$"
    component = "abcdefghijklmnopqrstuvwxyz0123456789"
    yield "touch", f"mkdir {component} && % {component}/{component} && test -f {component}/{component}"
    yield "cat", "echo pipeline | % | cat | cat | cat | cat | cat", "^pipeline$"
    yield "gzip", "dd if=/dev/zero of=large bs=4096 count=512 && % -c large > large.gz && % -dc large.gz | cmp large -"
    yield "gzip", "rm large large.gz"
    for bits in (224, 256, 384, 512):
        yield "shasum", f"printf abc | sha{bits}sum", "^" + hashlib.new(f"sha{bits}", b"abc").hexdigest()

    # Text processing, archives and build tools.
    yield "awk", "echo 6 7 | % '{print $1*$2}'", "^42$"
    yield "bc", "echo '6*7' | %", "^42$"
    yield "base64", "% a", "a3JubAo="
    yield "cksum", "% a", "3699253627 5"
    yield "cmp", "% a a && % a b", "differ", 1
    yield "column", "echo 'a:b' | % -t -s :", r"a +b"
    yield "comm", "% a a", r"\t\tkrnl"
    yield "cut", "echo a:b | % -d: -f2", "^b$"
    yield "diff", "% a b", "1c1", 1
    yield "diffstat", "diff -u a b | %", "1 file changed"
    yield "ed", r"printf '1p\nq\n' | % -s a", "^krnl$"
    yield "expand", r"printf 'a\tb\n' | %", "a       b"
    yield "unexpand", r"printf '        b\n' | %", r"\tb"
    yield "expr", "% 6 '*' 7", "^42$"
    yield "fmt", "echo one two three | % -w 8", "one two\nthree"
    yield "fold", "echo abcdef | % -w 3", "abc\ndef"
    yield "grep", "% -n krnl a", "1:krnl"
    yield "head", "seq 1 4 | % -n 2", "1\n2"
    yield "hexdump", "% -C a", "6b 72 6e 6c"
    yield "join", "% a a", "^krnl$"
    yield "jq", """echo '{"a":42}' | % .a""", "^42$"
    yield "less", "% a > less.out && cmp a less.out"
    yield "more", "% a > more.out && cmp a more.out"
    yield "paste", "% a a", r"krnl\tkrnl"
    yield "patch", r"cp a change && printf '%s\n' '--- change' '+++ change' '@@ -1 +1 @@' '-krnl' '+ok' | % && cat change", "^ok$"
    yield "re2rv", r"printf 'number\t[0-9]+\n' > pats && % -r pats", "Pattern number"
    yield "rev", "% a", "lnrk"
    yield "sed", "% s/krnl/rivr/ a", "rivr"
    yield "seq", "% 2 4", "2\n3\n4"
    yield "shasum", "printf abc | %", "a9993e364706816aba3e25717850c26c9cd0d89d"
    yield "shuf", "% -i 7-7", "^7$"
    yield "sort", r"printf 'b\na\n' | %", "a\nb"
    yield "split", "seq 1 4 | % -l 2 - sp && cat spab", "3\n4"
    yield "strings", "% a", "^krnl$"
    yield "tac", "seq 1 3 | %", "3\n2\n1"
    yield "tail", "seq 1 4 | % -n 2", "3\n4"
    yield "tee", "% tee.out < a && cmp a tee.out", "krnl"
    yield "tr", "% a-z A-Z < a", "KRNL"
    yield "tsort", "echo 'a b' | %", "a\nb"
    yield "uniq", r"printf 'a\na\nb\n' | %", "a\nb"
    yield "uniq", r"printf 'b\na\na\n' | % -c", "^      1 b\n      2 a$"
    yield "wc", "% -c a", r"5\s+a"
    yield "xargs", "echo 3 | % seq 1", "1\n2\n3"
    yield "xxd", "% -p a", "6b726e6c0a"
    yield "yes", "% ok | head -n 2", "ok\nok"
    yield "cpio", "echo a | % -o -F c.arc && % -t -F c.arc", "^a$"
    yield "gzip", "% -c a > a.gz && % -dc a.gz", "^krnl$"
    yield "tar", "% -cf t.tar a && % -tf t.tar", "^a$"
    yield "zip", "% save.zip a && unzip -p save.zip", "krnl"
    yield "unzip", "zip data.zip a && % -p data.zip", "krnl"
    yield "readelf", "% -h $B/true", "ELF Header"
    yield "strip", "% -o stripped $B/true && ./stripped"
    yield "make", r"printf 'all:\n\techo made\n' > mk && % -f mk", "^made$"
    yield "rsync", "% a rs-copy && cmp a rs-copy"

    # Processes, time and terminal state.
    yield "cal", "% 2 2024", "28 29"
    yield "date", "% -d @86400 +%F", "1970-01-02"
    yield "clear", "%", r"\x1b\[2J"
    yield "reset", "TERM=xterm %", r"\x1bc"
    yield "stty", "% size", r"\d+ \d+"
    yield "free", "%", "Mem:"
    yield "hostname", "%", "^krnl$"
    yield "kill", "% -0 $$"
    yield "killall", "% -0 sh"
    yield "pgrep", "% -x sh", r"^\d+$"
    yield "pkill", "% -0 -x sh"
    yield "ps", "% -p 0 -o comm --no-headers", "^init$"
    yield "sleep", "% 0.01"
    yield "time", "% -p true", "real "
    yield "timeout", "% 0.1 sleep 3", "", 124
    yield "tmux", "% -x 32 -y 5 -- $B/sh -c 'echo pane; sleep 0.2' < /dev/null", "pane"
    yield "top", "% -b -n 1", "Tasks:"
    yield "uname", "% -s", "(?i:krnl)"
    yield "uptime", "% -p", "up "
    yield "watch", "% -t -c 1 hostname", "krnl"

    # Local fixtures, no external services.
    yield "rurl", "% -L $URL/redir", "hello world"
    yield "nc", r"printf 'GET /chunked HTTP/1.0\r\n\r\n' | % -w 2 10.0.2.2 $PORT", "200 OK"
    yield "telnet", r"printf 'GET /chunked HTTP/1.0\r\n\r\n' | % 10.0.2.2 $PORT", "200 OK"
    yield "sftp-server", r"printf '\0\0\0\5\1\0\0\0\3' | % | xxd -p", "0200000003"
    yield "webling", "timeout 6 % -i 127.0.0.1 -p 38180 -f 0 -c . & sleep 1; wget -qO - http://127.0.0.1:38180/a && wget -qO - http://127.0.0.1:38180/b", "krnl\nother"
    yield "sshd", "timeout 5 % -1 -h test-host -i 127.0.0.1 -p 38122 & sleep 1; nc -w 2 127.0.0.1 38122 </dev/null", "SSH-2.0-"


# Match specific observed limitations, not arbitrary errors from these commands.
KNOWN = {}


def check_commands(console, prefix, binaries, results, http):
    directory = prefix + "/bin"

    def check(name, line, expected="", status=0):
        target = directory + "/" + binaries[name]
        command = re.sub(r"(?<!\S)%(?!\S)", target, line)
        output, _ = console.command("(" + command + ")", 20)
        actual = console.status()
        text = output.decode(errors="replace").strip("\n")
        passed = actual == status and re.search(expected, text, re.MULTILINE) is not None
        if passed:
            results.setdefault(name, "pass")
        elif name in KNOWN and actual == KNOWN[name][0] and re.search(KNOWN[name][1], text, re.MULTILINE):
            if results.get(name) != "FAIL":
                results[name] = "XFAIL"
            print(directory, name, "XFAIL", KNOWN[name][2], flush=True)
        else:
            results[name] = "FAIL"
            print(directory, name, "FAIL", command, actual, repr(text[:240]), flush=True)

    console.command(f"export B={directory} V={prefix or '/'} PORT={http} URL=http://10.0.2.2:{http}")
    console.command("mkdir $TMPDIR/coverage && cd $TMPDIR/coverage && echo krnl > a && echo other > b")
    if console.status():
        raise RuntimeError("cannot set up guest fixtures")
    for codec, magic in [("zstd", "28b52ffd"), ("xz", "fd377a585a00"), ("bzip2", "425a68")]:
        console.command(f"test -x $B/{codec}")
        if console.status() and codec != "zstd":
            continue
        output, _ = console.command(
            f"dd if=/dev/zero of=plain bs=4096 count=512 && echo mixed >> plain && "
            f"$B/{codec} -c plain > packed && head -c {len(magic) // 2} packed | xxd -p && "
            f"$B/{codec} -dc packed | cmp plain - && rm plain packed", 30)
        if console.status() or magic.encode() not in output.splitlines():
            raise RuntimeError(f"{codec} round trip failed: {output[-500:]!r}")
        print(directory, codec, "frame and round trip pass", flush=True)
    for case in cases():
        check(*case)
    # QEMU user networking leaves this private address unanswered. A normal TCP retry
    # takes seconds, so allow for guest scheduling while checking the short deadline.
    start = time.monotonic()
    check("nc", "% -w 0.15 10.0.2.99 4321 </dev/null", "Connection timed out", 1)
    elapsed = time.monotonic() - start
    print(directory, "nc 150 ms timeout, wall time", round(elapsed, 3), flush=True)
    if elapsed > 3:
        results["nc"] = "FAIL"
    with responder(socket.SOCK_DGRAM, ntp) as port:
        check("ntpdate", f"% -q -p {port} 10.0.2.2", "stratum 2")
    with responder(socket.SOCK_DGRAM, dhcp) as port:
        check("dhclient", f"% -n -1 -t 2 -s 10.0.2.2 -p {port} -m 52:54:00:12:34:56 eth0", "ip 192.0.2.42")
    for name, args, status in [("ssh", "-p {} 10.0.2.2", 255), ("scp", "-P {} a 10.0.2.2:/a", 1)]:
        seen = []
        with responder(socket.SOCK_STREAM, lambda sock: banner(sock, seen)) as port:
            check(name, "% " + args.format(port) + " </dev/null", "", status)
        if not seen or not seen[0].startswith(b"SSH-2.0-"):
            results[name] = "FAIL"
            print(directory, name, "FAIL: missing client identification", flush=True)
    console.send(f"{directory}/vi note\r".encode())
    console.receive(15, b"[New File]")
    console.receive(5, b"\x1b[?25h")
    for key in b"irivr\x1b:wq":
        time.sleep(.02)
        console.send(bytes([key]))
        console.receive(5, b"\x1b[?25h")
    time.sleep(.02)
    console.send(b"\r")
    console.receive()
    output, _ = console.command("cat note")
    results["vi"] = "pass" if console.status() == 0 and b"rivr" in output.splitlines() else "FAIL"
    print(directory, {key: list(results.values()).count(key) for key in ("pass", "XFAIL", "FAIL")}, flush=True)


@contextmanager
def responder(kind, reply):
    with socket.socket(socket.AF_INET, kind) as sock:
        sock.bind(("127.0.0.1", 0))
        if kind == socket.SOCK_STREAM:
            sock.listen(1)
        sock.settimeout(.2)
        stop = threading.Event()

        def serve():
            while not stop.is_set():
                try:
                    reply(sock)
                except TimeoutError:
                    continue

        worker = threading.Thread(target=serve)
        worker.start()
        try:
            yield sock.getsockname()[1]
        finally:
            stop.set()
            worker.join()


def banner(sock, seen):
    # Check the protocol identification only, before key exchange or authentication.
    client, _ = sock.accept()
    with client:
        client.settimeout(3)
        client.sendall(b"SSH-2.0-fixture\r\n")
        seen.append(client.makefile("rb").readline(256))


def ntp(sock):
    packet, peer = sock.recvfrom(1500)
    if len(packet) == 48 and packet[0] == 0x23:
        stamp = struct.pack("!II", 1767323045 + 2208988800, 0x80000000)
        sock.sendto(b"\x24\x02" + bytes(22) + packet[40:48] + stamp + stamp, peer)


def dhcp(sock):
    packet, peer = sock.recvfrom(1500)
    if len(packet) < 243 or packet[240:242] != b"\x35\x01" or packet[242] not in (1, 3):
        return
    # Reply to DISCOVER and REQUEST on a private, unprivileged UDP port.
    reply = bytearray(packet[:240])
    reply[0] = 2
    reply[16:20] = socket.inet_aton("192.0.2.42")
    reply += bytes([53, 1, 2 if packet[242] == 1 else 5, 54, 4]) + socket.inet_aton("10.0.2.2")
    reply += bytes([51, 4]) + struct.pack("!I", 3600) + bytes([255])
    sock.sendto(reply, peer)
