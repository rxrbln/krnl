; Times writes to the SVGA memory of VBE in vrtl: prints the timer ticks (55 ms) of 16 million bytes each: ordinary memory by bytes, the window
; by bytes and by 4, the linear memory by bytes, by 4 and by the 8 of the FPU's integers
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o SVGABEN.COM svgabench.asm

cpu 386
org 0x100
PASSES equ 1000
%macro timed 2
        call ticks
        mov [since], ax
        mov word [pass], PASSES
%%p:    call %1
        dec word [pass]
        jnz %%p
        call ticks
        sub ax, [since]
        mov [results + %2 * 2], ax
%endmacro
        mov ax, 0x4F01
        mov cx, 0x101
        mov di, info
        int 0x10
        mov ax, 0x4F02
        mov bx, 0x4101
        int 0x10
        cli                     ; segments of 4 GiB by protected mode
        xor eax, eax
        mov ax, cs
        shl eax, 4
        add eax, gdt
        mov [gdtr + 2], eax
        lgdt [gdtr]
        mov eax, cr0
        or al, 1
        mov cr0, eax
        jmp short $+2
        mov bx, 8
        mov fs, bx
        and al, 0xFE
        mov cr0, eax
        jmp short $+2
        xor bx, bx
        mov fs, bx
        sti
        mov ax, cs
        add ax, 0x2000
        mov es, ax
        timed bytes_loop, 0
        mov ebx, [info + 0x28]
        timed lfb_bytes, 3
        timed lfb_dwords, 4
        timed lfb_fpu, 5
        mov ax, 0x4F02
        mov bx, 0x101
        int 0x10
        mov ax, 0xA000
        mov es, ax
        timed bytes_loop, 1
        timed dwords_loop, 2
        mov ax, 3
        int 0x10
        mov si, results
        mov cx, 6
.print: lodsw
        call number
        mov dl, ' '
        mov ah, 2
        int 0x21
        loop .print
        mov ax, 0x4C00
        int 0x21
bytes_loop:
        xor di, di
        mov cx, 16000
.n:     mov [es:di], al
        inc di
        dec cx
        jnz .n
        ret
dwords_loop:
        xor di, di
        mov cx, 4000
.n:     mov [es:di], eax
        add di, 4
        dec cx
        jnz .n
        ret
lfb_bytes:
        mov edi, ebx
        mov cx, 16000
.n:     mov [fs:edi], al
        inc edi
        dec cx
        jnz .n
        ret
lfb_dwords:
        mov edi, ebx
        mov cx, 4000
.n:     mov [fs:edi], eax
        add edi, 4
        dec cx
        jnz .n
        ret
lfb_fpu:
        mov edi, ebx
        mov si, 0x100
        mov cx, 2000
.n:     fild qword [si]
        fistp qword [fs:edi]
        add edi, 8
        dec cx
        jnz .n
        ret
ticks:  push es
        xor ax, ax
        mov es, ax
        mov ax, [es:0x46C]
        pop es
        ret
number: push cx
        xor cx, cx
        mov bx, 10
.d:     xor dx, dx
        div bx
        push dx
        inc cx
        test ax, ax
        jnz .d
.o:     pop dx
        add dl, '0'
        mov ah, 2
        int 0x21
        loop .o
        pop cx
        ret
        align 8
gdt:    dq 0, 0x008F92000000FFFF
gdtr:   dw 15
        dd 0
since:  dw 0
pass:   dw 0
results: times 6 dw 0
info:   times 256 db 0
