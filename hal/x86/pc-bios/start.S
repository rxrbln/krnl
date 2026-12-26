/* x86 32-bit Multiboot entry and higher-half (0xC0000000) paging bootstrap */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

.section .multiboot, "a"
.align 4
.long 0x1BADB002              /* Multiboot 1 magic */
.long 0x00000007              /* Flags: page align + memory map + video mode */
.long -(0x1BADB002 + 7)       /* Checksum */
.long 0                       /* header_addr (unused) */
.long 0                       /* load_addr (unused) */
.long 0                       /* load_end_addr (unused) */
.long 0                       /* bss_end_addr (unused) */
.long 0                       /* entry_addr (unused) */
.long 0                       /* mode_type: 0 = linear graphics */
.long 1024                    /* preferred width */
.long 768                     /* preferred height */
.long 32                      /* preferred bpp */

/* What kexec checks (kern/bzimage.h); scripts/mk_bzimage32.py fills in size and checksum */
.org 0x80
.ascii "KRNLFB32"
.long _kernel_phys_end
.long 0, 0

.section .text.boot, "ax"
.code32
.global _start

/*
 * Entry from Multiboot 1 / bzImage loader in unpaged 32-bit Protected Mode:
 *   eax = 0x2BADB002 (Multiboot magic)
 *   ebx = physical address of multiboot_info_t
 */
_start:
    cli
    mov %eax, %esi            /* preserve multiboot magic */
    mov %ebx, %edi            /* preserve multiboot info PA */

    /* Build early 4 MiB PSE page directory mapping [0..128 MiB) at both 0x0 and 0xC0000000 */
    mov $boot_pd, %edx
    xor %ecx, %ecx
.Lfill_pd:
    mov %ecx, %eax
    shl $22, %eax
    or $0x83, %eax            /* Present | RW | PS (4 MiB) */
    mov %eax, (%edx, %ecx, 4)
    mov %eax, 3072(%edx, %ecx, 4) /* PD[768 + i] = 0xC0000000 + i*4M */
    inc %ecx
    cmp $32, %ecx
    jb .Lfill_pd

    mov %edx, %cr3
    mov %cr4, %eax
    or $0x10, %eax            /* CR4.PSE */
    mov %eax, %cr4
    mov %cr0, %eax
    or $0x80000000, %eax      /* CR0.PG */
    mov %eax, %cr0

    mov $_start_hi, %ecx
    jmp *%ecx

.section .data.boot, "aw"
.align 4096
boot_pd:
    .space 4096

.section .text, "ax"
.code32
_start_hi:
    mov $_stack_top, %esp

    /* Zero higher-half kernel .bss while preserving esi (magic) and edi (mb_info PA) */
    push %edi
    push %esi
    mov $_bss_start, %edi
    mov $_bss_end, %ecx
    sub %edi, %ecx
    xor %eax, %eax
    cld
    rep stosb
    pop %eax                  /* multiboot magic */
    pop %ebx                  /* multiboot info PA */

    /* Call hal_main(multiboot_magic, multiboot_info) */
    push %ebx
    push %eax
    call hal_main

1:
    cli
    hlt
    jmp 1b
