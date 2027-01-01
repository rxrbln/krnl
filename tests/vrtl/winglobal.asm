; vrtl: Win16 wrapped offsets in global memory
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
;
; nasm -f bin winglobal.asm -o winglobal.exe
; vrtl --screen none winglobal.exe
; Exit 0 on success, 1 on allocation failure, 2 on a size mismatch,
; 3 on an unexpected byte, 4 on failure to free the block.

bits 16
org 0
db 'MZ'
times 24-($-$$) db 0
dw 0x40
times 60-($-$$) db 0
dd ne
ne: db 'NE',5,0
dw entries-ne,1
dd 0
dw 2,2,0,4096
dw 0,1,0xff00,2
dw 2,1,0,segments-ne,resources-ne,names-ne,modules-ne,imports-ne
dd 0
dw 0,4,0
db 2,0
times 62-($-ne) db 0
dw 0x30a
segments:
dw (code-$$)/16,code_end-code,0x100,code_end-code
dw (data-$$)/16,16,1,16
resources: dw 0,0
names: db 0
modules: dw 0
imports: db 6,'KERNEL'
entries: db 0

align 16
code:
    mov cx,2
again:
    push cx
    push word 0x40
    push dword 24000
    call far [cs:alloc-code]
    mov si,ax
    mov di,1
    test ax,ax
    jz fail
    push si
    call far [cs:size-code]
    inc di
    test dx,dx
    jnz fail
    cmp ax,24000
    jne fail
    mov es,si
    inc di
    ; Negative map indices wrap within the 16-bit selector.
    mov bx,-606
    cmp byte [es:bx],0
    jne fail
    cmp byte [es:0xffe6],0
    jne fail
    mov byte [es:bx],0xaa
    push ds
    pop es
    push si
    call far [cs:free-code]
    inc di
    test ax,ax
    jnz fail
    pop cx
    loop again
    xor di,di
fail:
    mov ax,di
    mov ah,0x4c
    int 0x21
alloc: dd -1
size: dd -1
free: dd -1
code_end:
dw 3
dw 0x103,alloc-code,1,15
dw 0x103,size-code,1,20
dw 0x103,free-code,1,17
align 16
data: times 16 db 0
