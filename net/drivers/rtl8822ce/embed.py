# SPDX-License-Identifier: GPL-2.0-only
"""Optionally embed the verified rtw88/rtw8822c_fw.bin 9.9.15 image."""
import hashlib
from pathlib import Path
import sys

if sys.argv[1]:
    path = Path(sys.argv[1])
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != "3deecb31210986d98cdbfb000391e08d602a6eee4ffc883969faa2b907ab03ba":
        sys.exit(f"Unexpected RTL8822C firmware in {path}")
    print("#define KRNL_RTL8822CE_FIRMWARE 1")
    print("alignas(4) static constexpr uint8_t firmware[] = {")
    for i in range(0, len(data), 32):
        print(",".join(map(str, data[i:i + 32])) + ",")
    print("};")
