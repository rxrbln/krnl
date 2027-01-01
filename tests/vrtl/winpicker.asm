; vrtl: headless Win16 common-dialog hooks and packed dialog templates
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
;
; nasm -f bin winpicker.asm -o WPICKER.EXE
; vrtl --screen none WPICKER.EXE
; The hook checks a custom template control, then calls EndDialog during
; WM_INITDIALOG, so the test needs no screen, user input or filesystem writes.

bits 16
org 0
db 'MZ'
times 24-($-$$) db 0
dw 0x40
times 60-($-$$) db 0
dd ne-$$
ne: db 'NE',5,0
dw entries-ne,1
dd 0
dw 2,2,0,4096
dw 0,1,0xff00,2
dw 2,2,0,segments-ne,resources-ne,names-ne,modules-ne,imports-ne
dd 0
dw 0,4,0
db 2,0
times 62-($-ne) db 0
dw 0x30a
segments:
dw (code-$$)/16,code_end-code,0x100,code_end-code
dw (data-$$)/16,data_end-data,1,data_end-data
resources:
dw 0,0x8005,1
dd 0
dw template-$$,template_end-template,0,0x8001,0,0
dw 0
names: db 0
modules: dw 0,8
imports: db 7,'COMMDLG',4,'USER'
entries: db 0

align 16
code:
    mov [initial_sp],sp
    mov [ofn+26],ds
    mov [ofn+66],cs
    mov [ofn+6],ds
    push ds
    push word ofn
    call far [cs:openfile-code]
    mov bx,1
    cmp sp,[initial_sp]
    jne fail
    test ax,ax
    jz fail
    inc bx
    cmp word [seen],3
    jne fail
    mov word [seen],0
    push ds
    push word ofn
    call far [cs:savefile-code]
    mov bx,3
    test ax,ax
    jz fail
    inc bx
    cmp word [seen],3
    jne fail
    mov dword [ofn+64],0
    push ds
    push word ofn
    call far [cs:openfile-code]
    mov bx,5
    test ax,ax
    jnz fail
    call far [cs:extended-code]
    mov bx,6
    cmp ax,11                   ; CDERR_NOHOOK
    jne fail
    xor bx,bx
fail:
    mov ax,bx
    mov ah,0x4c
    int 0x21

hook:
    push bp
    mov bp,sp
    cmp word [bp+12],2
    jne .init
    or word [seen],2
    jmp .done
.init:
    cmp word [bp+12],0x110
    jne .done
    cmp word [bp+6],ofn
    jne .close
    push word [bp+14]
    push word 123
    push ds
    push word buf
    push word 16
    call far [cs:gettext-code]
    cmp ax,3
    jne .close
    cmp dword [buf],0x00636261
    jne .close
    push word [bp+14]
    push word 123
    push ds
    push word newtext
    call far [cs:settext-code]
    test ax,ax
    jz .close
    push word [bp+14]
    push word 123
    push ds
    push word buf
    push word 16
    call far [cs:gettext-code]
    cmp dword [buf],0x00666564
    jne .close
    or word [seen],1
.close:
    push word [bp+14]
    push word 1
    call far [cs:enddlg-code]
.done:
    xor ax,ax
    pop bp
    retf 10

openfile: dd -1
savefile: dd -1
extended: dd -1
enddlg: dd -1
gettext: dd -1
settext: dd -1
code_end:
dw 6
dw 0x103,openfile-code,1,1
dw 0x103,savefile-code,1,2
dw 0x103,extended-code,1,26
dw 0x103,enddlg-code,2,88
dw 0x103,gettext-code,2,93
dw 0x103,settext-code,2,92

align 16
data:
times 16 db 0
initial_sp equ $-data
dw 0
seen equ $-data
dw 0
ofn equ $-data
dd 72
times 20 db 0
dd filename,128
times 16 db 0
dd 0x60                       ; OFN_ENABLEHOOK | OFN_ENABLETEMPLATE
times 12 db 0
dd hook-code,1
filename equ $-data
times 128 db 0
buf equ $-data
times 16 db 0
newtext equ $-data
db 'def',0
data_end:
template:
dd 0
db 1
dw 0,0,160,100
db 0,0,'Custom',0
dw 4,5,40,10,123
dd 0x50000000
db 0x82,'abc',0,0
template_end:
