# SPDX-License-Identifier: GPL-2.0-only
"""Generate private net-srv data from an optional local linux-firmware directory."""
import hashlib
from pathlib import Path
import sys

images = {
    "mips": ("bnx2-mips-09-6.2.1b.fw", "88a0da6d4b22bc3011e9e08e35f1746e44a0fff910f33f371477983b3a115b47"),
    "rv": ("bnx2-rv2p-09-6.0.17.fw", "af6d824a6cb017e6b642844b0345f1ae01a6190587bcca6a8f4018f513effb74"),
    "rv_ax": ("bnx2-rv2p-09ax-6.0.17.fw", "755180090f86fdb761de10d28e5fc8e9f4cb7a06e26746881d72b4581dcee6d7"),
}

if sys.argv[1]:
    print("#define KRNL_BNX2_EMBEDDED 1")
    for name, (filename, digest) in images.items():
        path = Path(sys.argv[1]) / filename
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != digest:
            sys.exit(f"Unexpected firmware contents in {path}")
        print(f"static constexpr uint8_t {name}[] = {{")
        for i in range(0, len(data), 32):
            print(",".join(map(str, data[i:i + 32])) + ",")
        print("};")
