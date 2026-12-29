; Protected-mode DOS extender stack transitions through 386 call gates.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o gatetest.com gatetest.asm
; vrtl --software --dpmi off gatetest.com

cpu 386
org 0x100
bits 16
        cli
        mov [resume + 3], cs
        mov [saved_sp], sp
        xor eax, eax
        mov ax, cs
        shl eax, 4
        mov ebx, eax
        mov di, gdt + 8
        mov cx, 5
.base:
        mov [di + 2], ax
        ror eax, 16
        mov [di + 4], al
        rol eax, 16
        add di, 8
        loop .base
        add eax, tss
        mov [tss_desc + 2], ax
        shr eax, 16
        mov [tss_desc + 4], al
        add [gdtr + 2], ebx
        add [idtr + 2], ebx
        sidt [old_idtr]
        lgdt [gdtr]
        lidt [idtr]
        mov eax, cr0
        or al, 1
        mov cr0, eax
        jmp 8:kernel

bits 32
kernel:
        mov ax, 0x10
        mov ss, ax
        mov esp, 0xf000
        mov ax, 0x30
        ltr ax
        mov ax, 0x23
        mov ds, ax
        push dword 0x23
        push dword 0xe000
        push dword 2
        push dword 0x1b
        push dword client
        iretd

client:
        cmp esp, 0xe000
        jne failed
        mov ax, ss
        cmp ax, 0x23
        jne failed
        ; A ring 0 gate rejects a ring 3 caller. A non-present gate faults
        ; separately. Neither may consume arguments or switch the caller's stack.
        xor esi, esi
.gp:    call 0x4b:0
        cmp esi, 1
        jne failed
.np:    call 0x53:0
        cmp esi, 2
        jne failed
        cmp esp, 0xe000
        jne failed
        mov ebx, 1
        push dword 42
        push dword 17
        call 0x3b:0
        cmp esp, 0xe000
        jne failed
        cmp ebx, 2
        jne failed
        push dword 42
        push dword 17
        call far [gate_ptr]
        cmp esp, 0xe000
        jne failed
        cmp ebx, 3
        jne failed
        ; No privilege change. Do not switch stacks or copy parameters.
        call 0x5b:0
        cmp ebx, 4
        jne failed
        cmp esp, 0xe000
        jne failed
        mov byte [result], 0
failed:
        call 0x43:0
        ud2

gp:
        cmp dword [esp], 0x48
        jne done
        cmp dword [esp + 4], client.gp
        jne done
        jmp skip
np:
        cmp dword [esp], 0x50
        jne done
        cmp dword [esp + 4], client.np
        jne done
skip:
        inc esi
        add esp, 4
        add dword [esp], 7
        iretd

same_ring:
        cmp esp, 0xe000 - 8
        jne failed
        inc ebx
        retf

service:
        cmp esp, 0xf000 - 24
        jne done
        cmp dword [esp + 8], 17
        jne done
        cmp dword [esp + 12], 42
        jne done
        cmp dword [esp + 16], 0xe000 - 8
        jne done
        cmp word [esp + 20], 0x23
        jne done
        inc ebx
        retf 8

done:
        jmp 0x28:leave_pm
bits 16
leave_pm:
        mov eax, cr0
        and al, 0xfe
        mov cr0, eax
resume: jmp 0:real
real:
        mov ax, cs
        mov ds, ax
        mov ss, ax
        lidt [old_idtr]
        mov sp, [saved_sp]
        sti
        mov al, [result]
        mov ah, 0x4c
        int 0x21

saved_sp dw 0
result db 1
gate_ptr dd 0
         dw 0x3b
old_idtr times 6 db 0
gdtr dw gdt_end - gdt - 1
     dd gdt
idtr dw idt_end - idt - 1
     dd idt
align 8
idt:
        times 11 dq 0
        dw np, 8, 0x8e00, 0
        dq 0
        dw gp, 8, 0x8e00, 0
idt_end:
align 8
gdt:
        dq 0
        dq 0x00409a000000ffff, 0x004092000000ffff
        dq 0x0040fa000000ffff, 0x0040f2000000ffff
        dq 0x00009a000000ffff
tss_desc dq 0x0000890000000067
        dw service, 8, 0xec02, 0
        dw done, 8, 0xec00, 0
        dw done, 8, 0x8c00, 0
        dw done, 8, 0x6c00, 0
        dw same_ring, 0x18, 0xec02, 0
gdt_end:
tss:    dd 0, 0xf000, 0x10
        times 104-($-tss) db 0
