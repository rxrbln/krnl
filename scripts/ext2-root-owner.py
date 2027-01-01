#!/usr/bin/env python3
# Gives all files of an ext2 image to root: mke2fs -d keeps the user who built them.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: scripts/ext2-root-owner.py IMAGE DIRECTORY MKE2FS, which made the image from the directory

import os
import shutil
import subprocess
import sys

if len(sys.argv) != 4:
    sys.exit(f"usage: {sys.argv[0]} IMAGE DIRECTORY MKE2FS")
image, root, mke2fs = sys.argv[1:]
paths = ["/"]
for base, dirs, files in os.walk(root):
    for name in dirs + files:
        full = os.path.join(base, name)
        if os.path.islink(full):
            continue
        paths.append("/" + os.path.relpath(full, root))
bad = [p for p in paths if any(c in p for c in '\n\r"\\')]
if bad:
    sys.exit(f"{image}: debugfs takes no name as {bad[0]!r}")
commands = "".join(f'sif "{p}" uid 0\nsif "{p}" gid 0\n' for p in sorted(paths))
beside = os.path.join(os.path.dirname(mke2fs), "debugfs")
debugfs = (
    beside if "/" in mke2fs and os.access(beside, os.X_OK)
    else shutil.which("debugfs")
    or next((p for p in ("/sbin/debugfs", "/usr/sbin/debugfs") if os.access(p, os.X_OK)), "/sbin/debugfs")
)
r = subprocess.run([debugfs, "-w", "-f", "-", image], input=commands, text=True, capture_output=True)
errors = [line for line in r.stderr.splitlines() if not line.startswith("debugfs ")] # its exit status is 0 after errors
if r.returncode or errors:
    sys.exit(f"{image}: " + (errors[0] if errors else f"debugfs: {r.returncode}"))
