#!/usr/bin/env python3
"""Pack an x86_64 PE image + Linux bzImage real-mode setup stub into krnl.bzImage."""
import struct
import sys
import zlib


def main() -> None:
    if len(sys.argv) not in (4, 5):
        sys.exit(f"usage: {sys.argv[0]} <bzimage_setup.bin> <krnl_bz.pe> <out.bzImage> [out_mb.elf]")
    setup_path, pe_path, out_path = sys.argv[1:4]
    mb_elf_path = sys.argv[4] if len(sys.argv) == 5 else None

    setup = bytearray(open(setup_path, "rb").read())
    pe = open(pe_path, "rb").read()

    pe_off = struct.unpack_from("<I", pe, 0x3C)[0]
    if pe[pe_off : pe_off + 4] != b"PE\x00\x00":
        sys.exit("not a valid PE file")

    num_secs = struct.unpack_from("<H", pe, pe_off + 6)[0]
    opt_sz = struct.unpack_from("<H", pe, pe_off + 20)[0]
    opt_off = pe_off + 24
    entry_rva = struct.unpack_from("<I", pe, opt_off + 16)[0]
    image_base = struct.unpack_from("<Q", pe, opt_off + 24)[0]
    if image_base != 0x100000:
        sys.exit(f"expected ImageBase 0x100000, got {hex(image_base)}")

    # PE32+ data directory 5. Keep these fixups for booting in place from staged RAM.
    reloc, reloc_size = struct.unpack_from("<II", pe, opt_off + 112 + 5 * 8)
    if not reloc or not reloc_size:
        sys.exit("missing PE base relocations")
    sec_off = opt_off + opt_sz
    secs = []
    max_raw_end = 0
    max_virt_end = 0
    for i in range(num_secs):
        so = sec_off + i * 40
        vsize, vaddr, rsize, rptr = struct.unpack_from("<IIII", pe, so + 8)
        secs.append((vsize, vaddr, rsize, rptr))
        if rsize > 0:
            end = vaddr + min(rsize, vsize if vsize > 0 else rsize)
            if end > max_raw_end:
                max_raw_end = end
        vend = vaddr + max(vsize, rsize)
        if vend > max_virt_end:
            max_virt_end = vend

    flat = bytearray(max_raw_end)
    # The HAL sets page rights by the section table: the PE headers from "PE\0\0" on at 0x100 of the unused first
    # page, its offset at 0x3C as in a DOS header. 0..4, 0x40..0x4B and 0x80..0x9B are taken below.
    pe_copy = pe[pe_off : sec_off + num_secs * 40]
    if 0x100 + len(pe_copy) > min(vaddr for _, vaddr, _, _ in secs):
        sys.exit("PE section table does not fit the first page")
    flat[0x100 : 0x100 + len(pe_copy)] = pe_copy
    struct.pack_into("<I", flat, 0x3C, 0x100)
    for vsize, vaddr, rsize, rptr in secs:
        if rsize > 0:
            n = min(rsize, vsize if vsize > 0 else rsize)
            flat[vaddr : vaddr + n] = pe[rptr : rptr + n]

    # Patch g_bz_meta: [0]=magic, [1]=bss_start, [2]=bss_end, [3]=image_end
    placeholder = struct.pack("<QQQQ", 0x4B524E4C425A3634, 0, 0, 0)
    idx = flat.find(placeholder)
    if idx < 0 or flat.find(placeholder, idx + 1) >= 0:
        sys.exit("expected exactly one g_bz_meta placeholder in PE image")
    bss_start = (image_base + max_raw_end + 3) & ~3
    image_end = (image_base + max_virt_end + 4095) & ~4095
    struct.pack_into("<QQQ", flat, idx + 8, bss_start, image_end, image_end)

    # bzimage_entry.S applies only fixups that fit the low word.
    pos = reloc
    while pos < reloc + reloc_size:
        block = struct.unpack_from("<I", flat, pos + 4)[0]
        if block < 8 or any(item >> 12 not in (0, 3, 10) for item in
                            struct.unpack_from(f"<{(block - 8) // 2}H", flat, pos + 8)):
            sys.exit("unexpected PE base relocation")
        pos += block

    # Patch Linux bzImage setup header: syssize (0x1F4) and code32_start (0x214)
    struct.pack_into("<I", setup, 0x1F4, (len(flat) + 15) // 16)
    struct.pack_into("<I", setup, 0x214, image_base + entry_rva)
    # Protocol 2.10: relocatable, with the preferred address and the size including .bss
    struct.pack_into("<H", setup, 0x206, 0x020A)
    struct.pack_into("<BB", setup, 0x234, 1, 12)
    struct.pack_into("<QI", setup, 0x258, image_base, image_end - image_base)
    # kexec-tools takes leading zeros for an empty LZMA file
    setup[0:2] = b"\xeb\xfe"
    # and enters the payload at its start instead of code32_start.
    if any(flat[0:5]):
        sys.exit("unexpected bzImage payload start")
    struct.pack_into("<Bi", flat, 0, 0xE9, entry_rva - 5)

    # The unused first page carries the warm-boot manifest. Cover both the setup
    # header and payload with Adler-32, treating the checksum field as zero.
    if len(setup) != 0x600 or any(flat[0x80:0x9c]):
        sys.exit("unexpected bzImage setup or payload layout")
    struct.pack_into("<8sIIIII", flat, 0x80, b"KRNLFB01", image_end, idx, 0, reloc, reloc_size)
    struct.pack_into("<I", flat, 0x90, zlib.adler32(flat, zlib.adler32(setup)))

    with open(out_path, "wb") as f:
        f.write(setup)
        f.write(flat)

    if mb_elf_path:
        # Place 12-byte Multiboot 1 header in unused header space at flat[0x40:0x4C]
        # (file offset 0x1040, 4-byte aligned, within first 8 KiB of ELF).
        mb_magic = 0x1BADB002
        mb_flags = 0x00000003  # page-align + meminfo
        mb_csum = (-(mb_magic + mb_flags)) & 0xFFFFFFFF
        struct.pack_into("<III", flat, 0x40, mb_magic, mb_flags, mb_csum)

        # Wrap flattened 0x100000 image in a single-PT_LOAD ELF32 (EM_386) so GRUB,
        # SYSLINUX mboot.c32, iPXE multiboot, and QEMU -kernel all boot it directly
        # in 32-bit protected mode -> bzimage_entry_32 -> 64-bit long mode.
        entry_va = image_base + entry_rva
        memsz = image_end - image_base
        # Append a minimal 2-entry section header table (SHT_NULL + SHT_PROGBITS)
        # so GRUB2's Multiboot ELF loader validates e_shoff / e_shentsize cleanly.
        pad_len = (-len(flat)) & 3
        shoff = 0x1000 + len(flat) + pad_len
        ehdr = struct.pack(
            "<16sHHIIIIIHHHHHH",
            b"\x7fELF\x01\x01\x01" + b"\x00" * 9,
            2,          # ET_EXEC
            3,          # EM_386
            1,          # EV_CURRENT
            entry_va,   # e_entry
            52,         # e_phoff
            shoff,      # e_shoff
            0,          # e_flags
            52,         # e_ehsize
            32,         # e_phentsize
            1,          # e_phnum
            40,         # e_shentsize
            2,          # e_shnum
            0,          # e_shstrndx (SHN_UNDEF)
        )
        phdr = struct.pack(
            "<IIIIIIII",
            1,          # PT_LOAD
            0x1000,     # p_offset
            image_base, # p_vaddr
            image_base, # p_paddr
            len(flat),  # p_filesz
            memsz,      # p_memsz
            7,          # PF_R | PF_W | PF_X
            0x1000,     # p_align
        )
        sh_null = struct.pack("<IIIIIIIIII", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        sh_load = struct.pack(
            "<IIIIIIIIII",
            0,          # sh_name
            1,          # SHT_PROGBITS
            7,          # SHF_WRITE | SHF_ALLOC | SHF_EXECINSTR
            image_base, # sh_addr
            0x1000,     # sh_offset
            len(flat),  # sh_size
            0,          # sh_link
            0,          # sh_info
            0x1000,     # sh_addralign
            0,          # sh_entsize
        )
        hdr = bytearray(0x1000)
        hdr[0:52] = ehdr
        hdr[52:84] = phdr
        with open(mb_elf_path, "wb") as f:
            f.write(hdr)
            f.write(flat)
            if pad_len:
                f.write(b"\x00" * pad_len)
            f.write(sh_null)
            f.write(sh_load)


if __name__ == "__main__":
    main()
