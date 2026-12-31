; Real-mode segment bases after returning from a hardware VM to the JIT.
; Copyright (C) 2027 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o SEG.COM tests/vrtl/segcache.asm
; vrtl --jit --screen term SEG.COM   (on hardware, expect exit code 0)

cpu 386
bits 16
org 0x100

        mov ax, 0x13
        int 0x10
        mov bx, cs
        mov si, bx
        add si, 32                  ; alternate segment, 512 bytes higher
        mov dx, 0x3DA
        mov bp, 1200                ; warm up the translated path
.again:
        mov ds, bx                  ; restore the original DS on hardware
        in al, dx                   ; VGA status read resumes translated execution
        cmp word [marker], 0x1234
        jne .bad
        mov ds, si                  ; change the live base in translated code
        mov cx, 4096                ; exceed the hardware interpreter/JIT budget
.delay:
        loop .delay
        dec bp
        jnz .again
        mov ax, 0x4C00
        jmp .finish
.bad:
        mov ax, 0x4C01
.finish:
        push cs
        pop ds
        push ax
        mov ax, 3
        int 0x10
        pop ax
        int 0x21

marker: dw 0x1234
        times 510 db 0
        dw 0x5678
