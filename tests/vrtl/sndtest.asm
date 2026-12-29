; Test of vrtl's Sound Blaster 16: plays some tones, the exit status is the step that failed or 0.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o SNDTEST.COM sndtest.asm

cpu 386
org 0x100

SB equ 0x220
BUFFER equ 4096 ; bytes, of 8- and 16-bit samples

%macro step 1
        mov byte [current], %1
%endmacro
%macro dsp 1
        mov al, %1
        call dsp_write
%endmacro

start:
        step 1 ; the environment
        mov es, [0x2C]
        xor di, di
.next:
        mov si, blaster
        mov bx, di
        mov cx, 13
        repe cmpsb
        je .found
        lea di, [bx + 1]
        cmp word [es:di - 1], 0
        jne .next
        jmp fail
.found:
        ; Sierra audio drivers test the critical error flag immediately before InDOS.
        mov ah, 0x34
        int 0x21
        test bx, bx
        jz fail
        cmp word [es:bx - 1], 0
        jne fail
        push cs
        pop es

        step 2 ; reset
        mov dx, SB + 6
        mov al, 1
        out dx, al
        mov cx, 100
.wait:  in al, 0x80
        loop .wait
        xor al, al
        out dx, al
        call dsp_read
        cmp al, 0xAA
        jne fail

        step 3 ; version
        dsp 0xE1
        call dsp_read
        cmp al, 4
        jb fail
        call dsp_read

        step 4 ; the timer of the FM chip
        mov bx, 0x6004
        call opl
        mov bx, 0x8004
        call opl
        mov dx, 0x388
        in al, dx
        test al, 0xE0
        jnz fail
        mov bx, 0xFF02
        call opl
        mov bx, 0x2104
        call opl
        mov cx, 1
        call ticks
        mov dx, 0x388
        in al, dx
        and al, 0xE0
        cmp al, 0xC0
        jne fail
        mov bx, 0x6004
        call opl

        step 5 ; an interrupt
        mov ax, 0x2508 + 5
        mov dx, handler
        int 0x21
        in al, 0x21
        and al, ~0x20
        out 0x21, al
        dsp 0xF2
        mov cx, 2
        call ticks
        cmp word [interrupts], 1
        jne fail

        ; a buffer that does not cross 64 KiB
        mov ax, cs
        movzx eax, ax
        shl eax, 4
        movzx ebx, word [buffer_at]
        add eax, ebx
        mov ecx, eax
        and ecx, 0xFFFF
        cmp ecx, 0x10000 - BUFFER
        jbe .fits
        add eax, BUFFER
        add word [buffer_at], BUFFER
.fits:  mov [physical], eax

        ; A one-byte IRQ probe clears its flag just after starting playback.
        call dma8
        dsp 0x40
        dsp 100
        dsp 0x14
        dsp 0
        dsp 0
        mov word [interrupts], 0
        mov cx, 2048
.probe: cmp word [interrupts], 1
        je .detected
        loop .probe
        jmp fail
.detected:

        step 6 ; 8 bits, mono, 11025 Hz: 689 Hz by auto-init DMA, 20 blocks of 1024 bytes in 1.86 s
        mov di, [buffer_at]
        xor bx, bx
.fill8: mov al, [sine + bx]
        add al, 0x80
        stosb
        inc bx
        and bx, 15
        lea ax, [di - BUFFER]
        cmp ax, [buffer_at]
        jne .fill8
        call dma8
        mov word [interrupts], 0
        call now
        mov [since], ax
        dsp 0xD1
        dsp 0x40
        dsp 256 - 1000000 / 11025
        dsp 0x48
        dsp 1023 & 0xFF
        dsp 1023 >> 8
        dsp 0x1C
        mov cx, 60
.play8: call one_tick
        cmp word [interrupts], 20
        jae .done8
        loop .play8
        jmp fail
.done8: dsp 0xDA
        call now
        sub ax, [since]
        cmp ax, 31 ; 34 ticks of 55 ms
        jb fail
        cmp ax, 38
        ja fail
        mov cx, 4
        call ticks

        step 7 ; 16 bits, stereo, 44100 Hz: 1378 Hz on the left for 0.6 s, one block over an auto-init DMA buffer
        mov di, [buffer_at]
        xor bx, bx
.fill16:
        mov ah, [sine_fine + bx]
        xor al, al
        stosw
        xor ax, ax
        stosw
        inc bx
        and bx, 31
        lea ax, [di - BUFFER]
        cmp ax, [buffer_at]
        jne .fill16
        mov al, 5
        out 0xD4, al
        out 0xD8, al
        mov al, 0x59
        out 0xD6, al
        mov eax, [physical]
        shr eax, 1
        out 0xC4, al
        mov al, ah
        out 0xC4, al
        mov eax, [physical]
        shr eax, 16
        out 0x8B, al
        mov al, (BUFFER / 2 - 1) & 0xFF
        out 0xC6, al
        mov al, (BUFFER / 2 - 1) >> 8
        out 0xC6, al
        mov al, 1
        out 0xD4, al
        mov word [interrupts], 0
        dsp 0x41
        dsp 44100 >> 8
        dsp 44100 & 0xFF
        dsp 0xB2
        dsp 0x30
        dsp (26460 * 2 - 1) & 0xFF
        dsp (26460 * 2 - 1) >> 8
        mov cx, 20
.play16:
        call one_tick
        cmp word [interrupts], 1
        je .done16
        loop .play16
        jmp fail
.done16:
        mov cx, 6
        call ticks

        step 8 ; FM: 440 Hz for 1 s
        mov si, patch
.tone:  lodsw
        mov bx, ax
        call opl
        cmp si, patch_end
        jne .tone
        mov cx, 18
        call ticks
        mov bx, 0x12B0
        call opl
        mov cx, 6
        call ticks

        step 9 ; ADPCM of 4 bits: a triangle of 347 Hz, 4096 bytes with 8191 samples in 0.74 s
        mov di, [buffer_at]
        mov al, 0x60
        stosb
        mov dx, BUFFER / 16
.fill4: mov al, 0x44
        mov cx, 8
        rep stosb
        mov al, 0xCC
        mov cx, 8
        rep stosb
        dec dx
        jnz .fill4
        call dma8
        mov word [interrupts], 0
        dsp 0x40
        dsp 256 - 1000000 / 11025
        dsp 0x75
        dsp (BUFFER - 1) & 0xFF
        dsp (BUFFER - 1) >> 8
        mov cx, 20
        call wait_block
        mov cx, 4
        call ticks

        step 10 ; stereo of the Sound Blaster Pro: 174 Hz on the left, by two blocks with an odd number of samples in 0.74 s
        mov di, [buffer_at]
        xor bx, bx
.fills: push bx
        shr bx, 1
        mov al, [sine_fine + bx]
        pop bx
        add al, 0x80
        mov ah, 0x80
        stosw
        inc bx
        and bx, 63
        lea ax, [di - BUFFER]
        cmp ax, [buffer_at]
        jne .fills
        mov ax, 0x020E
        call mixer
        mov word [interrupts], 0
        call dma8 ; a single byte begins it
        dsp 0x14
        dsp 0
        dsp 0
        mov cx, 4
        call wait_block
        dsp 0x40
        dsp 256 - 1000000 / 22050
        call dma8
        mov si, 2
.odd:   dsp 0x14
        dsp 8192 & 0xFF
        dsp 8192 >> 8
        mov cx, 12
        call wait_block
        dec si
        jnz .odd
        mov ax, 0x000E
        call mixer
        mov cx, 6
        call ticks

        step 11 ; MIDI by the MPU-401: an organ of 2093 Hz for 1 s
        mov al, 0xFF
        call mpu_command
        mov al, 0x3F
        call mpu_command
        mov si, organ
        mov cx, organ_end - organ
        call midi
        mov cx, 18
        call ticks
        mov si, organ_off
        mov cx, 3
        call midi
        mov cx, 6
        call ticks

        step 12 ; the FM chip at half its volume: 880 Hz for 1 s
        mov ax, 21 << 11 | 0x34
        call mixer
        mov ax, 21 << 11 | 0x35
        call mixer
        mov bx, 0x36B0
        call opl
        mov cx, 18
        call ticks
        mov bx, 0x16B0
        call opl
        mov cx, 6
        call ticks

        step 13 ; a recording of 4096 bytes at 11025 Hz takes 0.37 s and leaves none of them as it was
        mov di, [buffer_at]
        mov cx, BUFFER
        mov al, 0x55
        rep stosb
        mov al, 5
        out 0x0A, al
        out 0x0C, al
        mov al, 0x45 ; to memory, once
        out 0x0B, al
        mov eax, [physical]
        out 0x02, al
        mov al, ah
        out 0x02, al
        shr eax, 16
        out 0x83, al
        mov al, (BUFFER - 1) & 0xFF
        out 0x03, al
        mov al, (BUFFER - 1) >> 8
        out 0x03, al
        mov al, 1
        out 0x0A, al
        mov word [interrupts], 0
        call now
        mov [since], ax
        dsp 0x40
        dsp 256 - 1000000 / 11025
        dsp 0x24
        dsp (BUFFER - 1) & 0xFF
        dsp (BUFFER - 1) >> 8
        mov cx, 20
        call wait_block
        step 14 ; in its time
        call now
        sub ax, [since]
        cmp ax, 5
        jb fail
        cmp ax, 9
        ja fail
        step 15 ; all of it
        mov di, [buffer_at]
        mov cx, BUFFER
        mov al, 0x55
        repne scasb
        je fail

        step 16 ; nothing comes in by MIDI
        mov dx, 0x331
        in al, dx
        test al, 0x80
        jz fail
        mov byte [current], 0
fail:
        mov dx, SB + 6 ; stop
        mov al, 1
        out dx, al
        xor al, al
        out dx, al
        mov ah, 0x4C
        mov al, [current]
        int 0x21

wait_block: ; up to cx ticks
        cmp word [interrupts], 0
        jne .ended
        call one_tick
        loop wait_block
        jmp fail
.ended: mov word [interrupts], 0
        ret

dma8:   ; the buffer to channel 1, again and again
        mov al, 5
        out 0x0A, al
        out 0x0C, al
        mov al, 0x59
        out 0x0B, al
        mov eax, [physical]
        out 0x02, al
        mov al, ah
        out 0x02, al
        shr eax, 16
        out 0x83, al
        mov al, (BUFFER - 1) & 0xFF
        out 0x03, al
        mov al, (BUFFER - 1) >> 8
        out 0x03, al
        mov al, 1
        out 0x0A, al
        ret

mixer:  ; ah to register al
        mov dx, SB + 4
        out dx, al
        inc dx
        mov al, ah
        out dx, al
        ret

mpu_command: ; al, which it acknowledges
        mov dx, 0x331
        out dx, al
        in al, dx
        test al, 0x80
        jnz fail
        dec dx
        in al, dx
        cmp al, 0xFE
        jne fail
        ret

midi:   ; cx bytes at si
        mov dx, 0x331
.busy:  in al, dx
        test al, 0x40
        jnz .busy
        dec dx
        outsb
        loop midi
        ret

handler:
        push ax
        push dx
        inc word [cs:interrupts]
        mov dx, SB + 0xE
        in al, dx
        inc dx
        in al, dx
        mov al, 0x20
        out 0x20, al
        pop dx
        pop ax
        iret

dsp_write:
        push dx
        push ax
        mov dx, SB + 0xC
.busy:  in al, dx
        test al, al
        js .busy
        pop ax
        out dx, al
        pop dx
        ret

dsp_read:
        push cx
        xor cx, cx
        mov dx, SB + 0xE
.empty: in al, dx
        test al, al
        js .ready
        loop .empty
        pop cx
        jmp fail
.ready: mov dx, SB + 0xA
        in al, dx
        pop cx
        ret

opl: ; bh to register bl
        mov dx, 0x388
        mov al, bl
        out dx, al
        inc dx
        mov al, bh
        out dx, al
        ret

now:
        push es
        xor ax, ax
        mov es, ax
        mov ax, [es:0x46C]
        pop es
        ret
one_tick:
        push bx
        call now
        mov bx, ax
.wait:  hlt
        call now
        cmp ax, bx
        je .wait
        pop bx
        ret
ticks: ; cx
        call one_tick
        loop ticks
        ret

blaster db "BLASTER=A220 "
sine    db 0, 24, 45, 59, 64, 59, 45, 24, 0, -24, -45, -59, -64, -59, -45, -24
sine_fine:
        db 0, 12, 24, 36, 45, 53, 59, 63, 64, 63, 59, 53, 45, 36, 24, 12, 0, -12, -24, -36, -45, -53, -59, -63, -64, -63, -59, -53, -45, -36, -24, -12
patch   db 0x20, 0x21, 0x40, 0x3F, 0x60, 0xF0, 0x80, 0x0F ; a quiet modulator, then a sine
        db 0x23, 0x21, 0x43, 0x00, 0x63, 0xF0, 0x83, 0x0F
        db 0xC0, 0x30, 0xA0, 0x44, 0xB0, 0x32
patch_end:
organ   db 0xC0, 16, 0x90, 96, 127
organ_end:
organ_off db 0x80, 96, 0
interrupts dw 0
since   dw 0
physical dd 0
current db 0
        align 2
buffer_at dw buffer
        align 16
buffer: ; twice its size
