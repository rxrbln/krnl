; Test of the delay loop of Turbo Pascal's CRT unit, which counts how often it runs in a tick of the clock: the exit status is the step
; that failed or 0.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o CRTTEST.COM crttest.asm

cpu 186
org 0x100

%macro step 1
        mov byte [current], %1
%endmacro

        step 1 ; the count fits, however fast the CPU is
        mov ax, 0x2500
        mov dx, fail
        int 0x21
        mov ax, 0x40
        mov es, ax
        mov di, 0x6C
        mov bl, [es:di]
.tick:  cmp bl, [es:di]
        je .tick
        mov bl, [es:di]
        mov ax, -28
        cwd
        call count
        not ax
        not dx
        mov cx, 55
        div cx
        mov [loops], ax
        test ax, ax
        jz fail

        step 2 ; other divisions are not touched
        mov ax, 5499
        xor dx, dx
        mov cx, 55
        div cx
        cmp ax, 99
        jne fail
        cmp dx, 54
        jne fail

        step 3 ; waits 500 ms, 9 ticks, on a busy host longer
        mov bl, [es:di]
.next:  cmp bl, [es:di]
        je .next
        mov si, [es:di]
        mov cx, 500
        mov bh, [cs:0]
        mov di, 0
        push es
        push cs
        pop es
.ms:    mov ax, [loops]
        xor dx, dx
        mov bl, bh
        call count
        loop .ms
        pop es
        mov ax, [es:0x6C]
        sub ax, si
        mov [ticks], ax
        cmp ax, 8
        jb fail
        cmp ax, 40
        ja fail
        step 0
        cmp byte [0x80], 0 ; with an argument: the ticks
        je fail
        mov al, [ticks]
        mov [current], al
fail:   mov al, [cs:current]
        mov ah, 0x4C
        int 0x21

count:  sub ax, 1
        sbb dx, 0
        jc .end
        cmp bl, [es:di]
        je count
.end:   ret

loops   dw 0
ticks   dw 0
current db 0
