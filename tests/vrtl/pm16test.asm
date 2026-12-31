; 16-bit protected-mode conformance: 286 TSS ring switches, 16-bit call gate,
; LTR busy bit, present-independent LAR/LSL/VERR, and Ring-3 HLT #GP(0) IP.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin -o pm16test.com pm16test.asm
; vrtl --software --dpmi off pm16test.com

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

        ; Patch segment bases (code0, data0, code3, data3, np_data) to CS<<4
        mov di, gdt + 8
        mov cx, 4
.base:
        mov [di + 2], ax
        ror eax, 16
        mov [di + 4], al
        rol eax, 16
        add di, 8
        loop .base
        ; np_desc (0x30) also uses CS<<4
        mov [np_desc + 2], ax
        ror eax, 16
        mov [np_desc + 4], al
        rol eax, 16
        ; 286 TSS base = (CS<<4) + tss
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
        jmp 0x0008:kernel

kernel:
        mov ax, 0x0010
        mov ss, ax
        mov ds, ax
        mov sp, 0xe800
        mov ax, 0x0028
        ltr ax
        ; Step 1: LTR must mark 286 TSS descriptor busy (0x81 -> 0x83)
        cmp byte [tss_desc + 5], 0x83
        jne fail_k1

        ; Enter Ring 3 via 16-bit IRET (SS=0x23, SP=0xD000, FLAGS=0x3002, CS=0x1B, IP=ring3)
        mov ax, 0x0023
        mov ds, ax
        mov es, ax
        push word 0x0023
        push word 0xd000
        push word 0x3002
        push word 0x001b
        push word ring3
        iret

fail_k1:
        mov byte [result], 1
        jmp done

ring3:
        ; Step 2: LAR / LSL / VERR on non-present (P=0) DPL=3 descriptor 0x33
        mov cx, 0x0033
        lar dx, cx
        jnz fail_r2
        cmp dx, 0x7200
        jne fail_r2
        lsl dx, cx
        jnz fail_r2
        cmp dx, 0x0123
        jne fail_r2
        verr cx
        jnz fail_r2

        ; Step 3: 16-bit call gate (0x3B) with 2 word parameters via 286 TSS
        push word 0x1111
        push word 0x2222
        call 0x003b:0
        cmp sp, 0xd000
        jne fail_r3
        cmp word [cg_ok], 1
        jne fail_r3

        ; Step 4: Ring-3 INT 31h via 16-bit trap gate + 286 TSS SP0/SS0
        mov ax, 0x5aa5
        int 0x31
        cmp word [int31_ok], 1
        jne fail_r4

        ; Step 5: Ring-3 HLT must raise #GP(0) at r3_hlt (NOT r3_hlt + 1)
r3_hlt:
        hlt
        ; Must never reach here
        mov al, 6
        int 0x31

fail_r2:
        mov byte [result], 2
        jmp ring3_abort
fail_r3:
        mov byte [result], 3
        jmp ring3_abort
fail_r4:
        mov byte [result], 4
ring3_abort:
        hlt

; 16-bit Call Gate target at Ring 0 (SS=0x10, SP0=0xE000 -> pushed SS, SP, arg1, arg0, CS, IP)
; Stack: [bp+0]=bp, [bp+2]=ret_ip, [bp+4]=ret_cs, [bp+6]=arg0(0x2222), [bp+8]=arg1(0x1111), [bp+10]=old_sp, [bp+12]=old_ss
cg_target:
        push bp
        mov bp, sp
        push ds
        mov ax, 0x0010
        mov ds, ax
        mov ax, ss
        cmp ax, 0x0010
        jne .bad
        cmp word [bp + 6], 0x2222
        jne .bad
        cmp word [bp + 8], 0x1111
        jne .bad
        mov word [cg_ok], 1
.bad:
        pop ds
        pop bp
        retf 4

int31_handler:
        push ds
        push bx
        mov bx, 0x0010
        mov ds, bx
        mov bx, ss
        cmp bx, 0x0010
        jne .bad
        cmp ax, 0x5aa5
        jne .bad
        mov word [int31_ok], 1
.bad:
        pop bx
        pop ds
        iret

; Ring-0 #GP handler: [sp+0]=err, [sp+2]=ip, [sp+4]=cs
gp_handler:
        mov bx, 0x0010
        mov ds, bx
        cmp byte [result], 0xff
        jne done                    ; already set by fail_r2..4
        pop ax                      ; err
        pop bx                      ; ip
        pop cx                      ; cs
        test ax, ax
        jnz .bad_gp
        cmp bx, r3_hlt
        jne .bad_gp
        cmp cx, 0x001b
        jne .bad_gp
        mov byte [result], 0
        jmp done
.bad_gp:
        mov byte [result], 5

done:
        mov ax, 0x0010
        mov ds, ax
        mov es, ax
        mov ss, ax
        mov sp, 0xe800
        mov eax, cr0
        and al, 0xfe
        mov cr0, eax
resume:
        jmp 0:real
real:
        mov ax, cs
        mov ds, ax
        mov es, ax
        mov ss, ax
        mov sp, [saved_sp]
        lidt [old_idtr]
        sti
        mov ah, 0x4c
        mov al, [result]
        int 0x21

align 8
gdt:
        dq 0
        ; 0x08: ring0 code16
        dw 0xffff, 0, 0x9a00, 0x0000
        ; 0x10: ring0 data16
        dw 0xffff, 0, 0x9200, 0x0000
        ; 0x18 (0x1B): ring3 code16
        dw 0xffff, 0, 0xfa00, 0x0000
        ; 0x20 (0x23): ring3 data16
        dw 0xffff, 0, 0xf200, 0x0000
tss_desc:
        ; 0x28: 286 available TSS (type 0x81)
        dw 0x002b, 0, 0x8100, 0x0000
np_desc:
        ; 0x30 (0x33): non-present DPL=3 data16 (limit 0x0123, access 0x72)
        dw 0x0123, 0, 0x7200, 0x0000
        ; 0x38 (0x3B): 16-bit call gate -> 0x0008:cg_target, 2 word params, DPL=3 (0xE4)
        dw cg_target, 0x0008
        db 2, 0xe4
        dw 0
gdt_end:

align 8
idt:
        times 13 dq 0
        ; 0x0D (#GP): 16-bit trap gate (0x87) -> 0x0008:gp_handler
        dw gp_handler, 0x0008
        db 0, 0x87
        dw 0
        times (0x31 - 14) dq 0
        ; 0x31 (INT 31h): 16-bit trap gate DPL=3 (0xE7) -> 0x0008:int31_handler
        dw int31_handler, 0x0008
        db 0, 0xe7
        dw 0
idt_end:

gdtr:       dw gdt_end - gdt - 1
            dd gdt
idtr:       dw idt_end - idt - 1
            dd idt
old_idtr:   dw 0
            dd 0
saved_sp:   dw 0
cg_ok:      dw 0
int31_ok:   dw 0
result:     db 0xff

align 8
tss:        dw 0                    ; back link
            dw 0xe000               ; SP0 (+2)
            dw 0x0010               ; SS0 (+4)
            times 38 db 0
