/* x86 32-bit Linux bzImage (Boot Protocol 2.06) real-mode setup stub */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * Wraps the Multiboot 1 krnl.elf binary (loaded at 0x00100000) in a standard
 * Linux x86 bzImage header so PXELINUX, SYSLINUX, iPXE, GRUB, and QEMU can
 * boot it directly with `KERNEL krnl.bzImage`.
 *
 * When entered in 16-bit real mode at cs:0 (= file offset 0x200):
 *   1. Enables A20.
 *   2. Queries BIOS INT 15h E820 and builds a Multiboot 1 info + mmap table
 *      at physical 0x00005000 (cmdline at 0x00005080, mmap at 0x00005100,
 *      optional VBE mode info at 0x00005800).
 *   3. Copies Linux boot_params cmd_line_ptr (if present) and selects a 32-bit VBE
 *      linear framebuffer for vbe=WIDTHxHEIGHT or vbe=1 (1024x768).
 *   4. Switches to 32-bit flat protected mode and jumps to code32_start
 *      (_start) with eax = 0x2BADB002, ebx = 0x00005000.
 */

.section .text, "ax"
.code16

bootsect_base:
    .org 0x01F1
hdr_setup_sects:
    .byte 2                     /* 2 setup sectors (1024 B) after 512 B bootsect */
hdr_root_flags:
    .word 0
hdr_syssize:
    .long 0                     /* patched by Makefile: (len(krnl.bin) + 15) >> 4 */
hdr_ram_size:
    .word 0
hdr_vid_mode:
    .word 0xFFFF                /* normal VGA */
hdr_root_dev:
    .word 0
hdr_boot_flag:
    .word 0xAA55

/* Offset 0x0200: Linux setup header & 16-bit real-mode entry (cs:0) */
setup_base:
    .byte 0xEB                  /* jmp short setup_start */
    .byte (setup_start - setup_base - 2)
hdr_magic:
    .ascii "HdrS"               /* 0x202 */
hdr_version:
    .word 0x0206                /* 0x206: Boot protocol 2.06 */
hdr_realmode_swtch:
    .long 0                     /* 0x208 */
hdr_start_sys_seg:
    .word 0x1000                /* 0x20C */
hdr_kernel_version:
    .word (krnl_ver_str - setup_base) /* 0x20E */
hdr_type_of_loader:
    .byte 0                     /* 0x210 */
hdr_loadflags:
    .byte 0x01                  /* 0x211: LOADED_HIGH (0x00100000) */
hdr_setup_move_size:
    .word 0x8000                /* 0x212 */
hdr_code32_start:
    .long 0x00100030            /* 0x214: patched from krnl.elf e_entry */
hdr_ramdisk_image:
    .long 0                     /* 0x218 */
hdr_ramdisk_size:
    .long 0                     /* 0x21C */
hdr_bootsect_kludge:
    .long 0                     /* 0x220 */
hdr_heap_end_ptr:
    .word 0                     /* 0x224 */
hdr_ext_loader_ver:
    .byte 0                     /* 0x226 */
hdr_ext_loader_type:
    .byte 0                     /* 0x227 */
hdr_cmd_line_ptr:
    .long 0                     /* 0x228 */
hdr_initrd_addr_max:
    .long 0x37FFFFFF            /* 0x22C */
hdr_kernel_alignment:
    .long 0x00100000            /* 0x230 */
hdr_relocatable_kernel:
    .byte 0                     /* 0x234 */
hdr_min_alignment:
    .byte 0                     /* 0x235 */
hdr_xloadflags:
    .word 0                     /* 0x236 */
hdr_cmdline_size:
    .long 255                   /* 0x238 */
hdr_hardware_subarch:
    .long 0                     /* 0x23C */
hdr_hardware_subarch_data:
    .quad 0                     /* 0x240 */
hdr_payload:
    .long 0, 0                  /* 0x248: offset, length */
hdr_setup_data:
    .quad 0                     /* 0x250 */
hdr_pref_address:
    .quad 0                     /* 0x258: protocol 2.10, set by mk_bzimage64.py */
hdr_init_size:
    .long 0                     /* 0x260 */
hdr_handover_offset:
    .long 0                     /* 0x264 */

setup_start:
    cli
    cld
    movw %cs, %ax
    movw %ax, %ds
    xorw %ax, %ax
    movw %ax, %ss
    movw $0x7C00, %sp

    /* Enable fast A20 gate (port 0x92) */
    inb $0x92, %al
    orb $0x02, %al
    andb $0xFE, %al
    outb %al, $0x92

    /* Zero 256 bytes for synthetic Multiboot 1 info at physical 0x00005000 */
    movw $0x0500, %ax
    movw %ax, %es
    xorw %di, %di
    xorw %ax, %ax
    movw $128, %cx
    rep stosw

    /* Query BIOS INT 15h E820 into MultibootMmapEntry[] at physical 0x00005100 */
    movw $0x0100, %di           /* es:di = 0x0500:0x0100 = phys 0x5100 */
    xorl %ebx, %ebx             /* continuation = 0 */
    xorw %bp, %bp               /* total mmap bytes written */
e820_loop:
    cmpw $(64 * 24), %bp
    jae e820_done
    movl $20, %es:(%di)         /* MultibootMmapEntry::size = 20 */
    addw $4, %di
    movl $0x0000E820, %eax
    movl $0x534D4150, %edx      /* "SMAP" */
    movl $20, %ecx
    int $0x15
    jc e820_err
    cmpl $0x534D4150, %eax
    jne e820_err
    addw $20, %di               /* advance past 20-byte E820 payload (24 B total) */
    addw $24, %bp
    testl %ebx, %ebx
    jnz e820_loop
    jmp e820_done
e820_err:
    subw $4, %di
e820_done:
    testw %bp, %bp
    jz no_e820
    movl $(1 << 6), %es:(0x00)  /* flags: MULTIBOOT_INFO_MEM_MAP */
    movzwl %bp, %eax
    movl %eax, %es:(0x2C)       /* mmap_length */
    movl $0x00005100, %es:(0x30)/* mmap_addr */
no_e820:

    /* Forward Linux boot_params cmd_line_ptr (if in conventional RAM) to phys 0x5080 */
    movl (hdr_cmd_line_ptr - setup_base), %eax
    testl %eax, %eax
    jz vbe_done
    cmpl $0x00100000, %eax
    jae vbe_done
    movw %ax, %si
    andw $0x000F, %si
    shrl $4, %eax
    pushw %ds
    movw %ax, %ds               /* ds:si = cmd_line_ptr */
    movw $0x0080, %di           /* es:di = 0x0500:0x0080 = phys 0x5080 */
    movw $127, %cx
    cld
cmdline_copy:
    lodsb
    testb %al, %al
    jz cmdline_nul
    stosb
    loop cmdline_copy
cmdline_nul:
    xorb %al, %al
    stosb
    popw %ds                    /* restore ds = cs */
    movl $0x00005080, %es:(0x10)/* MultibootInfo::cmdline */
    orl $(1 << 2), %es:(0x00)   /* flags |= MULTIBOOT_INFO_CMDLINE */

    /* Match a whole command-line option. Keep vbe=1 as the legacy default. */
    movw $0x0080, %si
vbe_scan:
    cmpb $0, %es:(%si)
    je vbe_done
    cmpl $0x3D656276, %es:(%si) /* "vbe=" */
    je vbe_option
vbe_scan_next:
    movb %es:(%si), %al
    incw %si
    testb %al, %al
    jz vbe_done
    cmpb $' ', %al
    jne vbe_scan_next
    jmp vbe_scan

vbe_option:
    addw $4, %si
    call vbe_number
    cmpw $1, %ax
    jne vbe_size
    cmpb $' ', %es:(%si)
    je vbe_legacy
    cmpb $0, %es:(%si)
    je vbe_legacy
    jmp vbe_done

/* Read a decimal dimension into AX. Stop before a fifth significant digit. */
vbe_number:
    xorw %ax, %ax
1:
    movzbw %es:(%si), %dx
    subw $'0', %dx
    cmpw $9, %dx
    ja 2f
    cmpw $1000, %ax
    jae 2f
    imulw $10, %ax
    addw %dx, %ax
    incw %si
    jmp 1b
2:
    ret

vbe_size:
    testw %ax, %ax
    jz vbe_done
    movw %ax, %bp
    cmpb $'x', %es:(%si)
    jne vbe_done
    incw %si
    call vbe_number
    testw %ax, %ax
    jz vbe_done
    cmpb $0, %es:(%si)
    je 1f
    cmpb $' ', %es:(%si)
    jne vbe_done
1:
    movw %ax, %dx
    jmp vbe_lookup
vbe_legacy:
    movw $1024, %bp
    movw $768, %dx
vbe_lookup:
    /* VBE2 controller block at 0x5a00, separate from mode info at 0x5800. */
    movw $0x0a00, %di
    movl $0, %es:0x0a0e
    movl $0x32454256, %es:(%di)
    movw $0x4f00, %ax
    call vbe_bios
    jne vbe_default
    cmpl $0x41534556, %es:0x0a00  /* "VESA" */
    jne vbe_default
    cmpl $0, %es:0x0a0e
    je vbe_default
    /* BP:DX = width:height, FS:SI = mode list, BX bounds the walk. */
    movw %es:0x0a0e, %si
    movw %es:0x0a10, %fs
    movw $256, %bx
vbe_next_mode:
    movw %fs:(%si), %cx
    cmpw $-1, %cx
    je vbe_missing
    addw $2, %si
    call vbe_info
    jne 2f
    cmpw %bp, %es:0x0812
    jne 2f
    cmpw %dx, %es:0x0814
    je vbe_set
2:
    decw %bx
    jnz vbe_next_mode
vbe_missing:
    cmpw $1024, %bp
    jne vbe_legacy
    cmpw $768, %dx
    jne vbe_legacy
vbe_default:
    /* Old firmware may support the original mode without a usable list. */
    movw $0x0118, %cx
    call vbe_info
    jne vbe_done
vbe_set:
    movw %cx, %bx
    orw $0x4000, %bx           /* linear framebuffer */
    movw $0x4f02, %ax
    call vbe_bios
    je vbe_ready
    cmpw $0x0118, %cx
    jne vbe_missing
    jmp vbe_done

/* Return ZF set for a usable 32-bit linear graphics mode. */
vbe_info:
    movw $0x0800, %di
    pushw %cx
    xorw %ax, %ax
    movw $128, %cx
    rep stosw
    popw %cx
    movw $0x0800, %di
    movw $0x4f01, %ax
    call vbe_bios
    jne 1f
    movb %es:0x0800, %al
    andb $0x91, %al
    cmpb $0x91, %al            /* supported graphics mode with linear framebuffer */
    jne 1f
    cmpl $1, %es:0x0828        /* physical base must be nonzero */
    jb 1f
    movw %es:0x0812, %ax
    shlw $2, %ax
    cmpw %ax, %es:0x0810
    jb 1f
    cmpb $32, %es:0x0819
1:
    ret

/* Preserve the mode-list cursor, requested dimensions and loop counter. */
vbe_bios:
    pushw %ds
    pushw %es
    pushw %fs
    pushaw
    int $0x10
    cmpw $0x004f, %ax
    popaw
    popw %fs
    popw %es
    popw %ds
    cld
    ret

vbe_ready:
    movl $0x00005800, %es:(0x4C)/* MultibootInfo::vbe_mode_info */
    orl $(1 << 11), %es:(0x00)  /* flags |= MULTIBOOT_INFO_VBE */
vbe_done:
    cli

    /* Load protected-mode entry address from header (code32_start) into esi */
    movl (hdr_code32_start - setup_base), %esi

    /* Patch GDT base and 32-bit far-jump target with runtime linear base (cs << 4) */
    xorl %eax, %eax
    movw %cs, %ax
    shll $4, %eax
    addl %eax, (gdt_desc - setup_base + 2)
    addl %eax, (pm_ljmp_off - setup_base)

    /* Load flat 32-bit GDT and enable Protected Mode (CR0.PE = 1) */
    lgdt (gdt_desc - setup_base)
    movl %cr0, %eax
    orl $1, %eax
    movl %eax, %cr0

    /* 32-bit far jump: 66 EA <off32> <0x0008> */
    .byte 0x66, 0xEA
pm_ljmp_off:
    .long (pm32_entry - setup_base)
    .word 0x0008

.code32
pm32_entry:
    movw $0x10, %ax
    movw %ax, %ds
    movw %ax, %es
    movw %ax, %fs
    movw %ax, %gs
    movw %ax, %ss
    movl $0x2BADB002, %eax      /* Multiboot 1 bootloader magic */
    movl $0x00005000, %ebx      /* Multiboot 1 info physical address */
    jmpl *%esi                  /* Jump to krnl _start */

.align 8
gdt_start:
    .quad 0x0000000000000000    /* 0x00: null */
    .quad 0x00CF9A000000FFFF    /* 0x08: 32-bit flat code (0..4 GiB) */
    .quad 0x00CF92000000FFFF    /* 0x10: 32-bit flat data (0..4 GiB) */
gdt_end:

gdt_desc:
    .word (gdt_end - gdt_start - 1)
    .long (gdt_start - setup_base)

krnl_ver_str:
    .asciz "krnl 0.16 (x86 bzImage)"

    .org 0x0600
