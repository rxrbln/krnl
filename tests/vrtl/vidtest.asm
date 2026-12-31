; DOS test program: VGA planes, text rows, VBE's window, its code for protected mode, and the linear memory
; nasm -f bin -o VIDTEST.COM vidtest.asm; its exit code is the step that failed, or 0
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only

bits 16
cpu 386
org 0x100

%macro step 1
        mov byte [failed], %1
%endmacro
%macro expect 2
        cmp %1, %2
        jne near fail
%endmacro

FILLED  equ 16000
PASSES  equ 32

start:
        mov sp, stack_end
        mov ax, 0xA000
        mov fs, ax

        step 1                          ; 13h: memory in a row
        mov ax, 0x13
        int 0x10
        mov word [fs:0], 0x1234
        mov word [fs:319], 0x5678
        expect word [fs:0], 0x1234
        mov ah, 0x0D
        mov cx, 319
        xor dx, dx
        int 0x10
        expect al, 0x78

        step 2                          ; planes: what plane 2 gets is in no other
        mov dx, 0x3C4
        mov ax, 0x0604
        out dx, ax
        mov ax, 0x0402
        out dx, ax
        push fs
        pop es
        xor di, di
        mov cx, 256
        mov al, 0xAB
        rep stosb
        mov dx, 0x3CE
        mov ax, 0x0204
        out dx, ax
        expect byte [fs:255], 0xAB
        mov ax, 0x0104
        out dx, ax
        cmp byte [fs:255], 0xAB
        je near fail

        step 15                         ; words over the end of a page, and a copy of all planes by the latches
        mov dx, 0x3C4
        mov ax, 0x0302                  ; planes 0 and 1
        out dx, ax
        mov di, 0x0FF1
        mov cx, 16
        mov ax, 0x5AC3
        rep stosw
        mov dx, 0x3CE
        mov ax, 0x0105                  ; write mode 1
        out dx, ax
        mov dx, 0x3C4
        mov ax, 0x0F02
        out dx, ax
        push ds
        push fs
        pop ds
        mov si, 0x0FF0
        mov di, 0x2FF9
        mov cx, 34
        rep movsb
        pop ds
        mov dx, 0x3CE
        mov ax, 0x0005
        out dx, ax
        mov ax, 0x0104                  ; reads plane 1
        out dx, ax
        expect byte [fs:0x2FF9], 0      ; from before the words
        expect word [fs:0x2FFA], 0x5AC3
        expect word [fs:0x3018], 0x5AC3 ; the last one
        expect byte [fs:0x301A], 0
        expect word [fs:0x2FFF], 0xC35A ; over the end of the page
        mov ax, 0x0204                  ; plane 2 has what the first 256 bytes got, and nothing of the words
        out dx, ax
        expect byte [fs:0x2FFA], 0
        expect word [fs:0x100F], 0

        mov dx, 0x3C8                   ; two colors by OUTS, one back by INS
        xor al, al
        out dx, al
        inc dx
        mov si, colors
        mov cx, 6
        cld
        rep outsb
        mov dx, 0x3C7
        mov al, 1
        out dx, al
        mov dx, 0x3C9
        push ds
        pop es
        mov di, buffer
        mov cx, 3
        rep insb
        expect word [buffer], 0x0504
        expect byte [buffer + 2], 6

        step 3                          ; 12h: write mode 2 and a pixel by the BIOS
        mov ax, 0x12
        int 0x10
        mov dx, 0x3CE
        mov ax, 0x0205
        out dx, ax
        mov al, [fs:80]
        mov byte [fs:80], 9
        mov ah, 0x0D
        mov bh, 0
        mov cx, 5
        mov dx, 1
        int 0x10
        expect al, 9

        step 4                          ; 50 rows of text
        mov ax, 3
        int 0x10
        mov ax, 0x1112
        mov bl, 0
        int 0x10
        mov ax, 0x40
        mov es, ax
        expect byte [es:0x84], 49

        step 16                         ; loops that are translated, over all that the window shows
        mov ax, 0x13
        int 0x10
        mov al, 0x11
        call fill
        call check
        expect byte [fs:FILLED], 0
        mov dx, 0x3C4
        mov ax, 0x0604
        out dx, ax
        mov ax, 0x0202                  ; plane 1
        out dx, ax
        mov dx, 0x3CE
        mov ax, 0x0104
        out dx, ax
        mov al, 0x22
        call fill
        call check
        mov ax, 0x0004                  ; plane 0
        out dx, ax
        cmp byte [fs:0], 0x22
        je near fail
        mov ax, 0x4F02
        mov bx, 0x101
        int 0x10
        mov dx, 1
        call window
        mov al, 0x33
        call fill
        mov dx, 2
        call window
        mov al, 0x44
        call fill
        call check
        mov dx, 1
        call window
        mov al, 0x33
        call check
        expect byte [fs:FILLED], 0
        mov ax, 0x13
        int 0x10
        mov al, 0x55
        call fill
        call check

        step 5                          ; VBE: each window shows its part of the memory
        push ds
        pop es
        mov ax, 0x4F00
        mov di, buffer
        int 0x10
        expect ax, 0x4F
        expect dword [buffer], 'VESA'
        mov ax, 0x4F01
        mov cx, 0x101
        mov di, buffer
        int 0x10
        expect ax, 0x4F
        mov eax, [buffer + 0x28]
        mov [address], eax
        mov ax, 0x4F02
        mov bx, 0x101
        int 0x10
        expect ax, 0x4F
        mov cx, 4
.write: mov dx, cx
        call window
        mov [fs:0], cl
        mov [fs:0xFFFF], cl
        dec cx
        jns .write
        mov cx, 4
.read:  mov dx, cx
        call window
        expect [fs:0], cl
        expect [fs:0xFFFF], cl
        dec cx
        jns .read

        step 6                          ; the code for protected mode is the same with 16 bits
        mov ax, 0x4F0A
        xor bx, bx
        int 0x10
        expect ax, 0x4F
        mov si, di
        add si, [es:di]
        mov eax, [es:si]
        mov [buffer], eax
        mov eax, [es:si + 4]
        mov [buffer + 4], eax
        xor bx, bx
        mov dx, 3
        call buffer
        expect byte [fs:0], 3

        step 14                         ; from there to planes and back
        mov ax, 0x12
        int 0x10
        mov dx, 0x3C4
        mov ax, 0x0202
        out dx, ax
        mov byte [fs:0], 0xFF
        expect byte [fs:0], 0           ; reads plane 0
        mov ax, 0x4F02
        mov bx, 0x8101
        int 0x10
        expect ax, 0x4F
        mov dx, 3
        call window
        expect byte [fs:0], 3

        step 7                          ; the same memory at its address
        cmp dword [address], 0
        je near fail
        push ds
        pop es
        mov ah, 0x4A
        mov bx, (end - start + 0x100 + 15) / 16
        int 0x21
        mov ax, 0x1687
        int 0x2F
        or ax, ax
        jnz near direct                 ; only VM86 comes with a DPMI host
        mov [entry], di
        mov [entry + 2], es
        mov bx, si
        mov ah, 0x48
        int 0x21
        jc near fail
        mov es, ax
        xor ax, ax
        call far [entry]
        jc near fail
        step 8                          ; a descriptor
        xor ax, ax
        mov cx, 1
        int 0x31
        jc near fail
        mov [selector], ax
        step 9
        mov ax, 0x0800
        mov cx, [address]
        mov bx, [address + 2]
        mov si, 5
        xor di, di
        int 0x31
        jc near fail
        step 10
        mov dx, cx
        mov cx, bx
        mov bx, [selector]
        mov ax, 7
        int 0x31
        jc near fail
        mov ax, 8
        mov cx, 4
        mov dx, 0xFFFF
        int 0x31
        jc near fail
        step 11                         ; what the window has at A000:0
        mov es, bx
        mov ebx, 0x30000
        expect byte [es:ebx], 3
        mov byte [es:ebx + 1], 0x77
        step 12
        mov ax, 2
        mov bx, 0xA000
        int 0x31
        jc near fail
        mov fs, ax
        expect byte [fs:1], 0x77
        step 0
        jmp near fail

direct: step 13                         ; a segment of 4 GiB, by protected mode
        xor eax, eax
        mov ax, ds
        shl eax, 4
        add eax, gdt
        mov [gdt + 2], eax
        cli
        lgdt [gdt]
        mov eax, cr0
        or al, 1
        mov cr0, eax
        jmp short $ + 2
        mov bx, 8
        mov es, bx
        and al, 0xFE
        mov cr0, eax
        jmp short $ + 2
        sti
        mov ebx, [address]
        expect byte [es:ebx + 0x30000], 3
        mov byte [es:ebx + 0x30001], 0x77
        expect byte [fs:1], 0x77
        step 17                         ; the linear memory by a loop that is translated
        mov dx, 2
        call window
        mov ax, 0x6666
        mov bx, PASSES
.pass:  mov edi, [address]
        add edi, 0x20000
        mov cx, FILLED / 2
.next:  mov [es:edi], ax
        add edi, 2
        dec cx
        jnz .next
        dec bx
        jnz .pass
        call check
        step 0
fail:
        mov ax, 3
        int 0x10
        mov dx, message
        mov ah, 9
        int 0x21
        mov al, [failed]
        mov ah, 0x4C
        int 0x21

fill:   mov bx, PASSES
.pass:  xor di, di
        mov cx, FILLED
.next:  mov [fs:di], al
        inc di
        dec cx
        jnz .next
        dec bx
        jnz .pass
        ret

check:  mov bx, PASSES
.pass:  xor di, di
        mov cx, FILLED
.next:  cmp [fs:di], al
        jne near fail
        inc di
        dec cx
        jnz .next
        dec bx
        jnz .pass
        ret

window:
        mov ax, 0x4F05
        xor bx, bx
        int 0x10
        ret

colors  db 1, 2, 3, 4, 5, 6
message db 'vid: done', 13, 10, '$'
failed  db 0
align 4
gdt     dw 15, 0, 0, 0                 ; its own address in the unused first descriptor
        dw 0xFFFF, 0, 0x9200, 0x00CF
address dd 0
entry   dw 0, 0
selector dw 0
buffer  times 256 db 0
        times 512 db 0
stack_end:
end:
