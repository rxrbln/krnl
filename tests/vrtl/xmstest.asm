; Test of vrtl's extended memory: the exit status is the step that failed or 0.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o XMSTEST.COM xmstest.asm

cpu 386
org 0x100

%macro step 1
        mov byte [current], %1
%endmacro
%macro xms 1 ; AH; fails unless AX is 1
        mov ah, %1
        call far [entry]
        cmp ax, 1
        jne fail
%endmacro
%macro xms_error 2 ; AH, the error
        mov ah, %1
        call far [entry]
        test ax, ax
        jnz fail
        cmp bl, %2
        jne fail
%endmacro

        step 1 ; the driver, which keeps INT 15h from giving the memory away
        mov ax, 0x4300
        int 0x2F
        cmp al, 0x80
        jne fail
        mov ax, 0x4310
        int 0x2F
        mov [entry], bx
        mov [entry + 2], es
        cmp byte [es:bx], 0xEB
        jne fail
        push cs
        pop es
        mov ah, 0x88
        int 0x15
        test ax, ax
        jnz fail

        step 2 ; version 3, with a high memory area that one program can have
        mov ah, 0
        call far [entry]
        cmp ah, 3
        jne fail
        cmp dx, 1
        jne fail
        mov dx, 0xFFFF
        xms 1
        mov dx, 0xFFFF
        xms_error 1, 0x91
        xms 2
        xms_error 2, 0x93
        mov ah, 7
        call far [entry]
        cmp ax, 1
        jne fail

        step 3 ; free memory, and a block of 1 MiB
        mov ah, 8
        call far [entry]
        cmp ax, 2048
        jb fail
        cmp dx, ax
        jb fail
        mov ah, 0x88
        call far [entry]
        mov [free], edx
        mov dx, 1024
        xms 9
        mov [handle], dx
        mov ah, 0x88
        call far [entry]
        mov ebx, [free]
        sub ebx, edx
        cmp ebx, 1024
        jne fail
        mov dx, [handle]
        xms 0x0E
        cmp dx, 1024
        jne fail
        test bh, bh
        jnz fail

        step 4 ; data to its end and back
        mov ax, [handle]
        mov [to_block.handle], ax
        mov [from_block.handle], ax
        mov [to_block.segment], cs
        mov [from_block.segment], cs
        mov si, to_block
        xms 0x0B
        mov si, from_block
        xms 0x0B
        mov si, text
        mov di, copy
        mov cx, 8
        repe cmpsb
        jne fail

        step 5 ; it grows with its contents, and a second block does not get in its way
        mov dx, 64
        xms 9
        mov [second], dx
        mov dx, [handle]
        mov bx, 4096
        xms 0x0F
        mov word [copy], 0
        mov si, from_block
        xms 0x0B
        cmp word [copy], "ex"
        jne fail
        mov dx, [handle]
        xms 0x8E
        cmp edx, 4096
        jne fail

        step 6 ; locked it has an address above the high memory area and cannot go
        mov dx, [handle]
        xms 0x0C
        cmp dx, 0x0011
        jb fail
        mov dx, [handle]
        xms_error 0x0A, 0xAB
        mov dx, [handle]
        mov bx, 8
        xms_error 0x0F, 0xAB
        mov dx, [handle]
        xms 0x0D
        mov dx, [handle]
        xms_error 0x0D, 0xAA

        step 7 ; errors
        mov dword [from_block.offset], 4096 * 1024 - 4
        mov si, from_block
        xms_error 0x0B, 0xA7
        mov word [from_block.handle], 0x7777
        mov si, from_block
        xms_error 0x0B, 0xA3
        mov dx, 0x7777
        xms_error 0x0A, 0xA2
        mov edx, 0x7FFFFFFF
        xms_error 0x89, 0xA0
        xms_error 0x77, 0x80

        step 8 ; all is given back
        mov dx, [handle]
        xms 0x0A
        mov dx, [second]
        xms 0x0A
        mov ah, 0x88
        call far [entry]
        cmp edx, [free]
        jne fail
        step 9 ; allocate the entire 64 KiB upper memory block
        mov dx, 0x1000
        xms 0x10
        cmp dx, 0x1000
        jne fail
        mov si, bx
        mov dx, 16
        xms_error 0x10, 0xB1 ; no space left
        mov dx, si
        xms 0x11
        step 0
fail:   mov ah, 0x4C
        mov al, [current]
        int 0x21

text    db "extended"
copy    times 8 db 0
to_block:
        dd 8
        dw 0, text
.segment dw 0
.handle dw 0
        dd 1024 * 1024 - 8
from_block:
        dd 8
.handle dw 0
.offset dd 1024 * 1024 - 8
        dw 0, copy
.segment dw 0
entry   dd 0
free    dd 0
handle  dw 0
second  dw 0
current db 0
