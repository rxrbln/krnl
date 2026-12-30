; Real-mode segment faults must restart at the faulting instruction without an error word.
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o realgp.com realgp.asm
; vrtl --software --dpmi off realgp.com

cpu 386
org 0x100
bits 16
        cli
        mov sp, 0xf000
        xor ax, ax
        mov es, ax
        push dword [es:12*4]
        push dword [es:13*4]
        mov word [es:13*4], gp
        mov [es:13*4+2], cs
        mov word [es:12*4], ss_fault
        mov [es:12*4+2], cs
        push ds
        pop es
        cld
        mov dword [0xfffc], 1234
        mov esi, 0xfffc
        mov edi, buf
        mov ecx, 2
copy:   a32 rep movsd
        cmp dword [buf], 1234
        jne failed
        cmp dword [buf+4], 5678
        jne failed
        mov esi, 0x10000
read:   mov eax, [ss:esi]
        cmp eax, 5678
        jne failed
        mov ax, 0x4c00
        jmp done
failed: mov ax, 0x4c01
done:   xor dx, dx
        mov es, dx
        mov sp, 0xf000-8
        pop dword [es:13*4]
        pop dword [es:12*4]
        sti
        int 0x21

gp:     mov bp, sp
        cmp word [bp], copy
        jne failed
        cmp ecx, 1
        jne failed
        cmp esi, 0x10000
        jne failed
        cmp edi, buf+4
        jne failed
        mov esi, value
        iret
ss_fault:
        mov bp, sp
        cmp word [bp], read
        jne failed
        mov esi, value
        iret

value:  dd 5678
buf:    dd 0, 0
