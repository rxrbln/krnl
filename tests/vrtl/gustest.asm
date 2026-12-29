; A GF1 volume ramp must finish even when every waveform is stopped.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o GUSTEST.COM gustest.asm

cpu 386
org 0x100

%macro gf1 2
        mov dx, 0x343
        mov al, %1
        out dx, al
        mov dx, 0x345
        mov al, %2
        out dx, al
%endmacro

        gf1 0x4C, 0
        gf1 0x4C, 3
        gf1 0x06, 1         ; rate
        gf1 0x08, 4         ; upper limit
        gf1 0x0D, 0         ; start ramp up
        mov bl, 4
        call check_ramp

        gf1 0x06, 0         ; program the rate last on the way down
        gf1 0x07, 1         ; lower limit
        gf1 0x0D, 0x40      ; start ramp down
        gf1 0x06, 1
        mov bl, 1
        call check_ramp
        mov ax, 0x4C00
        int 0x21

check_ramp:
        mov dx, 0x343
        mov al, 0x8D
        out dx, al
        mov dx, 0x345
        mov cx, 64
.wait:  in al, dx
        test al, 1
        jnz .check
        hlt
        loop .wait
        mov ax, 0x4C01
        int 0x21
.check: mov dx, 0x343
        mov al, 0x89
        out dx, al
        mov dx, 0x345
        in al, dx
        cmp al, bl
        je .done
        mov ax, 0x4C02
        int 0x21
.done:  ret
