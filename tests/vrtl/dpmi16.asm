; 16-bit DPMI client + MS-DOS DPMI Extensions (INT 2Fh/168Ah, PM INT 21h, P=0 LDT #NP) + DOS root PSP/SDA.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o dpmi16.com dpmi16.asm
; vrtl --dpmi on dpmi16.com

cpu 386
org 0x100
bits 16

start:
        ; Step 1: Standard DOS root shell PSP chain (parent != self && parent->parent == parent)
        mov ax, ds
        mov bx, [0x16]
        cmp bx, ax
        je fail_1
        mov es, bx
        cmp [es:0x16], bx
        jne fail_1

        ; Step 2: Real-mode INT 21h / AX=5D06h (Get Swappable Data Area)
        push ds
        mov ax, 0x5d06
        int 0x21
        pop ds
        jc fail_2
        cmp cx, 2
        jb fail_2

        ; Shrink .COM memory block so DOS 48h can allocate the DPMI host private area
        push ds
        pop es
        mov sp, 0x0ff0
        mov bx, 0x0100
        mov ah, 0x4a
        int 0x21
        jc fail_3

        ; Step 3: Query DPMI (INT 2Fh/1687h) and enter 16-bit protected mode
        mov ax, 0x1687
        int 0x2f
        test ax, ax
        jnz fail_3
        mov [dpmi_off], di
        mov [dpmi_seg], es
        test si, si
        jz .no_priv
        mov bx, si
        mov ah, 0x48
        int 0x21
        jc fail_3
        mov es, ax
.no_priv:
        xor ax, ax                  ; 16-bit DPMI client
        call far [dpmi_off]
        jc fail_3
        mov [psp_sel], es

        ; Step 4: Query MS-DOS DPMI Extensions (INT 2Fh / AX=168Ah, DS:SI="MS-DOS")
        push es
        mov ax, 0x168a
        mov si, msdos_str
        int 0x2f
        pop es
        test al, al
        jnz fail_4

        ; Step 5: PM INT 21h / AH=51h & AH=62h return PM PSP selector
        mov ah, 0x51
        int 0x21
        cmp bx, [psp_sel]
        jne fail_5
        mov ah, 0x62
        int 0x21
        cmp bx, [psp_sel]
        jne fail_5

        ; Step 6: PM INT 21h / AH=1Ah (Set DTA) & AH=2Fh (Get DTA)
        mov dx, pm_dta
        mov ah, 0x1a
        int 0x21
        mov ah, 0x2f
        int 0x21
        cmp bx, pm_dta
        jne fail_6
        mov ax, es
        mov dx, ds
        cmp ax, dx
        jne fail_6

        ; Step 7: PM INT 21h / AX=5D06h returns valid PM selector in DS
        push ds
        mov ax, 0x5d06
        int 0x21
        mov bx, ds
        pop ds
        jc fail_7
        cmp cx, 2
        jb fail_7
        verr bx
        jnz fail_7

        ; Step 8: PM INT 21h / AH=48h, 4Ah, 49h (DOS memory via DPMI)
        mov bx, 16
        mov ah, 0x48
        int 0x21
        jc fail_8
        mov es, ax
        mov bx, 8
        mov ah, 0x4a
        int 0x21
        jc fail_8
        mov ah, 0x49
        int 0x21
        jc fail_8

        ; Step 9: PM INT 21h file I/O (3Ch create, 40h write, 42h seek, 3Fh read, 3Eh close, 4Eh FindFirst, 41h delete)
        mov dx, fname
        xor cx, cx
        mov ah, 0x3c
        int 0x21
        jc fail_9
        mov [fhandle], ax
        mov bx, ax
        mov dx, payload
        mov cx, payload_len
        mov ah, 0x40
        int 0x21
        jc fail_9
        cmp ax, payload_len
        jne fail_9
        mov ax, 0x4200
        xor cx, cx
        xor dx, dx
        int 0x21
        jc fail_9
        mov dx, readbuf
        mov cx, payload_len
        mov ah, 0x3f
        int 0x21
        jc fail_9
        cmp ax, payload_len
        jne fail_9
        mov ah, 0x3e
        int 0x21
        jc fail_9
        push ds
        pop es
        mov si, payload
        mov di, readbuf
        mov cx, payload_len
        cld
        repe cmpsb
        jne fail_9
        mov dx, fname
        xor cx, cx
        mov ah, 0x4e
        int 0x21
        jc fail_9
        cmp dword [pm_dta + 26], payload_len
        jne fail_9
        mov dx, fname
        mov ah, 0x41
        int 0x21
        jc fail_9

        ; Step 10: Allocate LDT selector, mark non-present (P=0, 0x0072), check LAR/LSL/VERR succeed (ZF=1)
        xor ax, ax
        mov cx, 1
        int 0x31
        jc fail_10
        mov [np_sel], ax
        mov bx, ax
        mov ax, 0x0007
        xor cx, cx
        mov dx, 0x1000
        int 0x31
        jc fail_10
        mov ax, 0x0008
        xor cx, cx
        mov dx, 0x0123
        int 0x31
        jc fail_10
        mov ax, 0x0009
        mov cx, 0x0072              ; P=0, DPL=3, S=1, Data R/W
        int 0x31
        jc fail_10
        lar dx, bx
        jnz fail_10
        cmp dx, 0x7200
        jne fail_10
        lsl dx, bx
        jnz fail_10
        cmp dx, 0x0123
        jne fail_10
        verr bx
        jnz fail_10

        ; Step 11: Demand-load P=0 LDT selector via DPMI #NP (exception 0x0B) handler
        mov ax, 0x0202
        mov bl, 0x0b
        int 0x31
        jc fail_11
        mov [old_np_cs], cx
        mov [old_np_ip], dx
        mov ax, 0x0203
        mov bl, 0x0b
        mov cx, cs
        mov dx, np_handler
        int 0x31
        jc fail_11
        mov word [np_hits], 0
        mov bx, [np_sel]
        mov gs, bx                  ; faults #NP -> np_handler marks P=1 -> retries & succeeds
        cmp word [np_hits], 1
        jne fail_11
        mov ax, gs
        cmp ax, [np_sel]
        jne fail_11
        xor ax, ax
        mov gs, ax
        mov ax, 0x0203
        mov bl, 0x0b
        mov cx, [old_np_cs]
        mov dx, [old_np_ip]
        int 0x31
        mov ax, 0x0001
        mov bx, [np_sel]
        int 0x31

        ; Step 12: PM INT 10h AX=1012h/1017h (VGA DAC palette block translation via ES:DX)
        push ds
        pop es
        mov ax, 0x1012
        mov bx, 0x0040              ; DAC entries 64..67
        mov cx, 4
        mov dx, dac_write_buf
        int 0x10
        mov ax, 0x1017
        mov bx, 0x0040
        mov cx, 4
        mov dx, dac_read_buf
        int 0x10
        mov si, dac_write_buf
        mov di, dac_read_buf
        mov cx, 12
        cld
        repe cmpsb
        jne fail_12
        ; Also verify direct VGA DAC port readback + DAC state register (0x3C7 read = 0 after 0x3C7 write)
        mov dx, 0x03c7
        mov al, 0x40
        out dx, al
        in al, dx
        cmp al, 0
        jne fail_12
        mov dx, 0x03c9
        in al, dx
        cmp al, 0x11
        jne fail_12
        in al, dx
        cmp al, 0x22
        jne fail_12
        in al, dx
        cmp al, 0x33
        jne fail_12

        ; Step 13: PM INT 15h AH=C0h (Get System Configuration Parameters returns valid PM ES:BX)
        mov ah, 0xc0
        int 0x15
        jc fail_13
        test ah, ah
        jnz fail_13
        mov ax, es
        verr ax
        jnz fail_13
        cmp word [es:bx], 8
        jb fail_13

        ; Step 14: PM INT 21h AH=52h, AX=6300h, AX=6501h, AX=6521h, AX=6900h
        mov ah, 0x52
        int 0x21
        mov ax, es
        verr ax
        jnz fail_14
        push ds
        mov ax, 0x6300
        int 0x21
        mov ax, ds
        pop ds
        verr ax
        jnz fail_14
        push ds
        pop es
        mov ax, 0x6501
        mov bx, 0xffff
        mov dx, 0xffff
        mov cx, 32
        mov di, country_buf
        int 0x21
        jc fail_14
        cmp byte [country_buf], 1
        jne fail_14
        mov ax, 0x6521
        mov dx, upcase_buf
        mov cx, 5
        int 0x21
        jc fail_14
        cmp byte [upcase_buf], 'H'
        jne fail_14
        cmp byte [upcase_buf + 4], 'O'
        jne fail_14
        mov ax, 0x6900
        xor bx, bx
        mov dx, serial_buf
        int 0x21
        jc fail_14
        cmp byte [serial_buf + 17], 'F'
        jne fail_14

        ; Step 15: PM INT 33h AX=0009h (Set Graphics Mouse Cursor from PM ES:DX)
        push ds
        pop es
        mov ax, 0x0009
        mov bx, 1
        mov cx, 2
        mov dx, cursor_buf
        int 0x33

        ; Step 16: Mode X planar VGA direct DOS read/write (INT 21h AH=3Fh/40h to/from A000:8000)
        mov ax, 0x0013
        int 0x10
        mov dx, 0x03c4
        mov ax, 0x0604              ; Seq reg 4: disable Chain-4 -> planar Mode X
        out dx, ax
        mov ax, 0x0002              ; DPMI Segment to Descriptor for 0xA000
        mov bx, 0xa000
        int 0x31
        jc fail_16
        mov [vga_sel], ax
        ; Create temp file with 4-byte pattern
        mov ah, 0x3c
        xor cx, cx
        mov dx, vga_fname
        int 0x21
        jc fail_16
        mov [fhandle], ax
        mov ah, 0x40
        mov bx, [fhandle]
        mov cx, 4
        mov dx, vga_pat
        int 0x21
        jc fail_16
        cmp ax, 4
        jne fail_16
        ; Seek to 0 and read directly into VGA planar memory plane 1 at A000:8000
        mov ax, 0x4200
        mov bx, [fhandle]
        xor cx, cx
        xor dx, dx
        int 0x21
        jc fail_16
        mov dx, 0x03c4
        mov ax, 0x0202              ; Seq reg 2 (Map Mask) = plane 1 only
        out dx, ax
        push ds
        mov ds, [vga_sel]
        mov ah, 0x3f
        mov cx, 4
        mov dx, 0x8000
        int 0x21
        pop ds
        jc fail_16
        cmp ax, 4
        jne fail_16
        ; Read back from plane 1 via GC Read Map Select = 1
        mov dx, 0x03ce
        mov ax, 0x0104
        out dx, ax
        mov es, [vga_sel]
        cmp byte [es:0x8000], 0x5a
        jne fail_16
        cmp byte [es:0x8001], 0xa5
        jne fail_16
        cmp byte [es:0x8002], 0x3c
        jne fail_16
        cmp byte [es:0x8003], 0xc3
        jne fail_16
        ; Plane 2 must still be 0 (untouched)
        mov dx, 0x03ce
        mov ax, 0x0204
        out dx, ax
        cmp byte [es:0x8000], 0x00
        jne fail_16
        ; Write directly from VGA planar plane 1 to file (INT 21h AH=40h) and read back to RAM
        mov dx, 0x03ce
        mov ax, 0x0104
        out dx, ax
        mov ax, 0x4200
        mov bx, [fhandle]
        xor cx, cx
        xor dx, dx
        int 0x21
        jc fail_16
        push ds
        mov ds, [vga_sel]
        mov ah, 0x40
        mov cx, 4
        mov dx, 0x8000
        int 0x21
        pop ds
        jc fail_16
        cmp ax, 4
        jne fail_16
        mov ax, 0x4200
        mov bx, [fhandle]
        xor cx, cx
        xor dx, dx
        int 0x21
        jc fail_16
        mov ah, 0x3f
        mov cx, 4
        mov dx, vga_chk
        int 0x21
        jc fail_16
        cmp byte [vga_chk + 0], 0x5a
        jne fail_16
        cmp byte [vga_chk + 3], 0xc3
        jne fail_16
        mov ah, 0x3e
        mov bx, [fhandle]
        int 0x21
        mov ah, 0x41
        mov dx, vga_fname
        int 0x21
        mov ax, 0x0003
        int 0x10

        mov ax, 0x4c00
        int 0x21

fail_1:  mov al, 1
         jmp exit_fail
fail_2:  mov al, 2
         jmp exit_fail
fail_3:  mov al, 3
         jmp exit_fail
fail_4:  mov al, 4
         jmp exit_fail
fail_5:  mov al, 5
         jmp exit_fail
fail_6:  mov al, 6
         jmp exit_fail
fail_7:  mov al, 7
         jmp exit_fail
fail_8:  mov al, 8
         jmp exit_fail
fail_9:  mov al, 9
         jmp exit_fail
fail_10: mov al, 10
         jmp exit_fail
fail_11: mov al, 11
         jmp exit_fail
fail_12: mov al, 12
         jmp exit_fail
fail_13: mov al, 13
         jmp exit_fail
fail_14: mov al, 14
         jmp exit_fail
fail_16: mov al, 16
exit_fail:
        mov ah, 0x4c
        int 0x21

; 16-bit DPMI exception 0x0B (#NP) handler:
; Stack on entry: [bp+0]=bp, [bp+2]=host_ip, [bp+4]=host_cs, [bp+6]=err, [bp+8]=ip, [bp+10]=cs
np_handler:
        push bp
        mov bp, sp
        push ax
        push bx
        push cx
        mov ax, [np_sel]
        and ax, 0xfffc
        cmp [bp + 6], ax
        jne .bad
        mov bx, [np_sel]
        mov ax, 0x0009
        mov cx, 0x00f2              ; P=1, DPL=3, S=1, Data R/W
        int 0x31
        jc .bad
        inc word [np_hits]
.bad:
        pop cx
        pop bx
        pop ax
        pop bp
        retf

msdos_str:  db "MS-DOS", 0
fname:      db "DPMI16T.TMP", 0
payload:    db "DPMI16-MSDOS-OK!"
payload_len equ $ - payload
readbuf:    times payload_len db 0
pm_dta:     times 44 db 0
dpmi_off:   dw 0
dpmi_seg:   dw 0
psp_sel:    dw 0
fhandle:    dw 0
np_sel:     dw 0
old_np_cs:  dw 0
old_np_ip:  dw 0
np_hits:    dw 0
dac_write_buf: db 0x11, 0x22, 0x33, 0x3f, 0x00, 0x15, 0x05, 0x2a, 0x3f, 0x01, 0x02, 0x03
dac_read_buf:  times 12 db 0
country_buf:   times 40 db 0
upcase_buf:    db "hello"
serial_buf:    times 28 db 0
cursor_buf:    times 64 db 0xaa
vga_sel:       dw 0
vga_fname:     db "DPMI16V.TMP", 0
vga_pat:       db 0x5a, 0xa5, 0x3c, 0xc3
vga_chk:       times 4 db 0
