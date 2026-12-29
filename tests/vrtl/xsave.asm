; Multiboot guest for the hardware vrtl backends.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only

; nasm -f elf32 xsave.asm -o xsave.o && ld -m elf_i386 -Ttext 0x101000 -o xsave xsave.o
; Define SECOND for a different live YMM value when testing concurrent VMs.
%ifdef SECOND
%define INPUT 3.0
%define EXPECTED 0x40c00000
%else
%define INPUT 1.0
%define EXPECTED 0x40000000
%endif
bits 32
section .text
align 4
dd 0x1badb002, 0, -0x1badb002
global _start
_start:
    mov esp, stack_top
    mov edi, idt + 6*8
    mov eax, ud
    call gate
    mov edi, idt + 13*8
    mov eax, gp
    call gate
    lidt [idtr]
    mov eax, 1
    cpuid
    test ecx, 1 << 26
    jnz .enabled
    test ecx, (1 << 12) | (7 << 27)
    jnz fail
    mov eax, 7
    xor ecx, ecx
    cpuid
    test ebx, 1 << 5
    jnz fail
    mov eax, 13
    xor ecx, ecx
    cpuid
    or eax, ebx
    or eax, ecx
    or eax, edx
    jnz fail
    mov esi, hidden
    jmp report
.enabled:
    and ecx, 0x1c000000
    cmp ecx, 0x14000000       ; XSAVE and AVX, OSXSAVE clear
    jne fail
    xor ecx, ecx
    xsetbv                    ; #UD before OSXSAVE
    cmp byte [fault], 6
    jne fail
    mov eax, 0x40600
    mov cr4, eax
    mov eax, 1
    cpuid
    test ecx, 1 << 27
    jz fail
    mov eax, 0x600             ; clear OSXSAVE and query again on the same vCPU
    mov cr4, eax
    mov eax, 1
    cpuid
    test ecx, 1 << 27
    jnz fail
    mov eax, 0x40600
    mov cr4, eax
    mov eax, 1
    cpuid
    test ecx, 1 << 27
    jz fail
    xor ecx, ecx
    xgetbv
    cmp eax, 1
    jne fail
    mov eax, 13
    cpuid
    cmp eax, 7
    jne fail
    cmp ebx, 576
    jne fail
%macro invalid 3
    mov byte [fault], 0
    mov ecx, %1
    mov eax, %2
    mov edx, %3
    xsetbv
    cmp byte [fault], 13
    jne fail
%endmacro
    invalid 0, 0, 0
    invalid 0, 5, 0
    invalid 0, 15, 0
    invalid 1, 7, 0
    invalid 0, 7, 1
    xor ecx, ecx
    xor edx, edx
    mov eax, 7
    xsetbv
    mov eax, 13
    cpuid
    cmp ebx, 832
    jne fail
    ; A new vCPU must not inherit a previous user's YMM contents.
    vptest ymm1, ymm1
    jnz fail
    mov eax, 7
    xor ecx, ecx
    cpuid
    test ebx, 1 << 5
    jz .avx
    vpcmpeqd ymm0, ymm0, ymm0
    vpmovmskb eax, ymm0
    cmp eax, -1
    jne fail
    mov esi, avx2
    call print
.avx:
    mov esi, 10000
    vbroadcastss ymm1, [input]
    vaddps ymm1, ymm1, ymm1
    mov eax, 7
    xor edx, edx
    xor ecx, ecx
    xsave [area]
    vzeroall
    xrstor [area]
    ; Drop YMM, exit to the host, then re-enable it.
    mov eax, 3
    xsetbv
    mov eax, 13
    cpuid
    cmp ebx, 576
    jne fail
    mov eax, 7
    xor ecx, ecx
    xor edx, edx
    xsetbv
.loop:
    xor eax, eax
    cpuid                     ; exit to userspace
    xor ecx, ecx
    xgetbv
    cmp eax, 7
    jne fail
    vmovd eax, xmm1
    cmp eax, EXPECTED
    jne fail
    vextractf128 xmm2, ymm1, 1
    vmovd eax, xmm2
    cmp eax, EXPECTED
    jne fail
    dec esi
    jnz .loop
    mov esi, success
    jmp report
gate:
    stosw
    mov word [edi], 0x10
    mov word [edi+2], 0x8e00
    shr eax, 16
    mov [edi+4], ax
    ret
ud:
    mov byte [fault], 6
    jmp resume
gp:
    add esp, 4
    mov byte [fault], 13
resume:
    add dword [esp], 3        ; skip XSETBV
    iretd
fail:
    mov esi, failure
report:
    call print
    mov dx, 0x604
    mov ax, 0x2000
    out dx, ax
    hlt
print:
    mov dx, 0x3f8
    lodsb
    test al, al
    jz done
    out dx, al
    jmp print
done:
    ret
input: dd INPUT
avx2: db 'AVX2 OK', 13, 10, 0
hidden: db 'XSAVE hidden OK', 13, 10, 0
success: db 'XSAVE AVX OK', 13, 10, 0
failure: db 'XSAVE AVX FAIL', 13, 10, 0
idtr: dw 14*8-1
      dd idt
section .bss
alignb 64
area: resb 832
idt: resb 14*8
fault: resb 1
resb 4096
stack_top:
