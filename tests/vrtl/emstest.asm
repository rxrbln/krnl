; Test of vrtl's expanded memory: the exit status is the step that failed or 0.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o EMSTEST.COM emstest.asm

cpu 186
org 0x100

%macro step 1
        mov byte [current], %1
%endmacro
%macro ems 1 ; AX
        mov ax, %1
        int 0x67
        test ah, ah
        jnz fail
%endmacro

        step 1 ; both ways to find it
        mov ax, 0x3D00
        mov dx, name
        int 0x21
        jc fail
        mov bx, ax
        mov ax, 0x4400
        int 0x21
        jc fail
        test dl, 0x80
        jz fail
        mov ax, 0x4407
        int 0x21
        jc fail
        cmp al, 0xFF
        jne fail
        mov ah, 0x3E
        int 0x21
        mov ax, 0x3567
        int 0x21
        mov di, 10
        mov si, name
        mov cx, 8
        repe cmpsb
        jne fail
        push cs
        pop es

        step 2 ; version, frame, free pages
        ems 0x4600
        cmp al, 0x40
        jne fail
        ems 0x4100
        mov [frame], bx
        ems 0x4200
        mov [free], bx
        cmp bx, 64
        jb fail

        step 3 ; 64 pages, each with its number at both ends
        mov bx, 64
        ems 0x4300
        mov [handle], dx
        mov es, [frame]
        xor bx, bx
.write: mov dx, [handle]
        mov ax, bx
        and al, 3
        push ax
        mov ah, 0x44
        int 0x67
        test ah, ah
        pop ax
        jnz fail
        xor ah, ah
        ror ax, 2 ; the window
        mov di, ax
        mov [es:di], bx
        mov [es:di + 0x3FFE], bx
        inc bx
        cmp bx, 64
        jne .write

        step 4 ; all are there again, in the first window
        xor bx, bx
.read:  mov dx, [handle]
        ems 0x4400
        cmp [es:0], bx
        jne fail
        cmp [es:0x3FFE], bx
        jne fail
        inc bx
        cmp bx, 64
        jne .read

        step 5 ; the map is saved and restored
        mov bx, 5
        mov dx, [handle]
        ems 0x4400
        mov dx, [handle]
        ems 0x4700
        mov bx, 9
        ems 0x4400
        cmp word [es:0], 9
        jne fail
        mov dx, [handle]
        ems 0x4800
        cmp word [es:0], 5
        jne fail
        push es
        push cs
        pop es
        mov di, map
        ems 0x4E00
        pop es
        mov dx, [handle]
        mov cx, 2
        mov si, several
        ems 0x5000
        cmp word [es:0], 11
        jne fail
        cmp word [es:0x8000], 12
        jne fail
        mov si, map
        ems 0x4E01
        cmp word [es:0], 5
        jne fail

        step 6 ; a copy over the end of a page
        mov ax, [handle]
        mov [region.handle], ax
        mov [region.segment], cs
        mov si, region
        ems 0x5700
        mov dx, [handle]
        mov bx, 20
        ems 0x4400
        cmp word [es:0x3FFE], "ab"
        jne fail
        mov bx, 21
        ems 0x4400
        cmp word [es:0], "cd"
        jne fail

        step 10 ; a copy into one plane of the video memory
        mov ax, 0x000D
        int 0x10
        mov dx, 0x3C4
        mov ax, 0x0202
        out dx, ax
        mov ax, [handle]
        mov [planes.handle], ax
        mov si, planes
        ems 0x5700
        push es
        mov ax, 0xA000
        mov es, ax
        mov dx, 0x3CE
        mov ax, 0x0004 ; reads plane 0
        out dx, ax
        cmp word [es:2], 0
        jne fail
        mov ah, 1
        out dx, ax
        cmp word [es:2], "cd"
        jne fail
        pop es
        mov ax, 3
        int 0x10

        step 7 ; errors
        mov dx, [handle]
        mov bx, 64
        mov ax, 0x4400
        int 0x67
        cmp ah, 0x8A
        jne fail
        mov bx, 0
        mov ax, 0x4404
        int 0x67
        cmp ah, 0x8B
        jne fail
        mov ax, 0xDE00 ; VCPI 1.0 present
        int 0x67
        test ah, ah
        jnz fail
        cmp bx, 0x0100
        jne fail
        mov ax, 0xDF00 ; unsupported EMS function
        int 0x67
        cmp ah, 0x84
        jne fail

        step 8 ; a routine in page 30, called and jumped to
        mov dx, [handle]
        mov bx, 30
        ems 0x4401
        mov si, routine
        mov di, 0x4000
        mov cx, routine.end - routine
        rep movsb
        mov bx, 6
        mov dx, [handle]
        ems 0x4401
        cmp word [es:0x4000], 6
        jne fail
        mov ax, es
        mov [request.segment], ax
        mov [request.list], cs
        mov [request.after], cs
        ems 0x5602
        mov cx, sp
        mov bx, 3
        mov dx, [handle]
        mov si, request
        ems 0x5600
        cmp sp, cx
        jne fail
        cmp bx, 4
        jne fail
        cmp word [es:0x4000], 7 ; the page for after it
        jne fail
        mov dx, [handle]
        push cs
        push word .back
        mov ax, 0x5500
        int 0x67
.back:  test ah, ah
        jnz fail
        cmp sp, cx
        jne fail
        cmp bx, 5
        jne fail
        cmp byte [es:0x4000], 0x43
        jne fail
        mov cx, 1000 ; changes itself
.again: xor byte [es:0x4000], 0x43 ^ 0x4B
        call far [request]
        loop .again
        cmp bx, 5
        jne fail
        mov byte [request.count], 5
        mov dx, [handle]
        mov ax, 0x5600
        int 0x67
        cmp ah, 0x9C
        jne fail

        step 9 ; all is given back
        mov dx, [handle]
        ems 0x4500
        ems 0x4200
        cmp bx, [free]
        jne fail
        mov dx, [handle]
        mov ax, 0x4C00
        int 0x67
        cmp ah, 0x83
        jne fail
        step 0
fail:   mov ah, 0x4C
        mov al, [current]
        int 0x21

name    db "EMMXXXX0", 0
several dw 11, 0, 12, 2
region: dd 4
        db 0
        dw 0, text
.segment dw 0
        db 1
.handle dw 0, 0x3FFE, 20
planes: dd 4
        db 1
.handle dw 0, 0x3FFE, 20
        db 0
        dw 0, 0, 0xA000
text    db "abcd"
request dw 0x4000
.segment dw 0
.count  db 1
        dw .page
.list   dw 0
        db 1
        dw .then
.after  dw 0
        times 4 dw 0
.page   dw 30, 1
.then   dw 7, 1
routine:
        inc bx
        retf
.end:
frame   dw 0
free    dw 0
handle  dw 0
map     times 32 db 0
current db 0
