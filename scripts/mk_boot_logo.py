#!/usr/bin/env python3
# Convert a PNG boot logo into the kernel's RLE format:
#   u32 magic 'LOGO' (0x4f474f4c), u32 width, u32 height,
#   then (u32 XRGB8888, u32 pixel_count) runs covering width*height pixels.
# The image is cropped to its non-transparent bounding box and alpha-composited
# onto white, matching how the logo was placed in the project.
import struct
import sys
import zlib


def read_png_rgba(path):
    data = open(path, "rb").read()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG file")
    pos = 8
    idat = bytearray()
    width = height = bitdepth = colortype = interlace = None
    while pos + 8 <= len(data):
        n, typ = struct.unpack(">I4s", data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        pos += 12 + n
        if typ == b"IHDR":
            width, height, bitdepth, colortype, comp, filt, interlace = struct.unpack(">IIBBBBB", body)
            if bitdepth != 8 or comp != 0 or filt != 0 or interlace != 0:
                raise ValueError("only 8-bit non-interlaced PNG is supported")
            if colortype not in (2, 6):
                raise ValueError("only RGB/RGBA PNG is supported")
        elif typ == b"IDAT":
            idat.extend(body)
        elif typ == b"IEND":
            break
    if width is None:
        raise ValueError("missing IHDR")
    bpp = 4 if colortype == 6 else 3
    raw = zlib.decompress(bytes(idat))
    stride = width * bpp
    rows = []
    prev = bytes(stride)
    off = 0
    for _ in range(height):
        ftype = raw[off]
        off += 1
        row = bytearray(raw[off:off + stride])
        off += stride
        if ftype == 1:  # Sub
            for i in range(bpp, stride):
                row[i] = (row[i] + row[i - bpp]) & 0xFF
        elif ftype == 2:  # Up
            for i in range(stride):
                row[i] = (row[i] + prev[i]) & 0xFF
        elif ftype == 3:  # Average
            for i in range(stride):
                left = row[i - bpp] if i >= bpp else 0
                row[i] = (row[i] + ((left + prev[i]) >> 1)) & 0xFF
        elif ftype == 4:  # Paeth
            for i in range(stride):
                a = row[i - bpp] if i >= bpp else 0
                b = prev[i]
                c = prev[i - bpp] if i >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
                row[i] = (row[i] + pr) & 0xFF
        elif ftype != 0:
            raise ValueError("bad PNG filter %d" % ftype)
        rows.append(bytes(row))
        prev = rows[-1]
    return width, height, bpp, rows


def main():
    if len(sys.argv) != 3:
        print("usage: mk_boot_logo.py <logo.png> <out.bin>", file=sys.stderr)
        return 2
    src, dst = sys.argv[1], sys.argv[2]
    width, height, bpp, rows = read_png_rgba(src)
    x0, y0, x1, y1 = width, height, 0, 0
    for y, row in enumerate(rows):
        if bpp == 4:
            alpha = row[3::4]
            if any(alpha):
                x0 = min(x0, next(i for i, a in enumerate(alpha) if a))
                x1 = max(x1, width - next(i for i, a in enumerate(reversed(alpha)) if a))
                y0 = min(y0, y)
                y1 = max(y1, y + 1)
        else:
            x0, y0, x1, y1 = 0, 0, width, height
            break
    if x0 >= x1 or y0 >= y1:
        raise ValueError("logo is fully transparent")
    cw, ch = x1 - x0, y1 - y0
    runs = []
    cur = None
    count = 0
    for y in range(y0, y1):
        row = rows[y]
        for x in range(x0, x1):
            if bpp == 4:
                r, g, b, a = row[x * 4:x * 4 + 4]
                # composite onto white
                r = (r * a + 255 * (255 - a) + 127) // 255
                g = (g * a + 255 * (255 - a) + 127) // 255
                b = (b * a + 255 * (255 - a) + 127) // 255
            else:
                r, g, b = row[x * 3:x * 3 + 3]
            px = (r << 16) | (g << 8) | b
            if px == cur:
                count += 1
            else:
                if cur is not None:
                    runs.append((cur, count))
                cur, count = px, 1
    if cur is not None:
        runs.append((cur, count))
    with open(dst, "wb") as f:
        f.write(struct.pack("<III", 0x4F474F4C, cw, ch))
        for px, n in runs:
            f.write(struct.pack("<II", px, n))
    print("boot logo: %dx%d (%dx%d crop), %d runs, %d bytes" %
          (cw, ch, width, height, len(runs), 12 + len(runs) * 8))
    return 0


if __name__ == "__main__":
    sys.exit(main())
