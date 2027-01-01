; vrtl: Win16 heap, ABI, TOOLHELP and x87 regression checks
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
; nasm -f bin winkernel.asm -o WKERNEL.EXE
; vrtl --screen none WKERNEL.EXE. Exit code is the first failing check.

bits 16
org 0
db 'MZ'
times 24-($-$$) db 0
dw 0x40
times 60-($-$$) db 0
dd ne-$$
ne: db 'NE',5,0
dw entries-ne,entries_end-entries
dd 0
dw 2,2,0,4096
dw 0,1,0xff00,2
dw 2,6,0,segments-ne,resources-ne,names-ne,modules-ne,imports-ne
dd 0
dw 0,4,0
db 2,0
times 62-($-ne) db 0
dw 0x30a
segments:
dw (code-$$)/16,code_end-code,0x100,code_end-code
dw (data-$$)/16,data_end-data,1,data_end-data
resources: dw 0,0
names: db 0
modules: dw 0,7,12,21,30,39
imports: db 6,'KERNEL',4,'USER',8,'TOOLHELP',8,'KEYBOARD',8,'MMSYSTEM',7,'WIN87EM'
; One test export so this file can also be mapped as a library.
entries: db 1,1,1
dw handler-code
db 0
entries_end:

%macro addr 1
    push ds
    push word %1-data
%endmacro
%macro invoke 2-3
    mov bx,%1
    call far [cs:%2-code]
    cmp sp,[initial_sp]
    jne fail
%if %0 = 3
    cmp ax,%3
    jne fail
%else
    test ax,ax
    jz fail
%endif
%endmacro

align 16
code:
    mov [initial_sp],sp
    push ds
    push word 0x800
    push word 0x1fff
    invoke 1,LocalInit
    push word 0x42
    push word 250
    invoke 2,LocalAlloc
    mov si,ax
    push si
    invoke 3,LocalLock
    mov di,ax
    cmp word [di],0
    jne fail
    mov word [di],123
    push si
    invoke 4,LocalUnlock,0
    push si
    invoke 5,LocalFree,0
    push word 2
    push dword 256
    invoke 6,GlobalAlloc
    mov si,ax
    mov es,ax
    mov word [es:0],123
    push ds
    pop es
    push si
    invoke 7,PageLock,1
    push si
    invoke 8,PageUnlock,0
    push si
    invoke 9,LockSegment
    push si
    invoke 10,UnlockSegment
    push si
    push dword 70000
    push word 0x42
    invoke 11,ReAlloc
    mov si,ax
    mov es,ax
    cmp word [es:0],123
    jne fail
    push ds
    pop es
    push si
    push word 0
    push dword 70000
    invoke 12,IsBad,0
    push si
    invoke 13,GlobalFree,0
    push si
    push word 0
    push dword 1
    invoke 14,IsBad,1
    addr upper
    addr lower
    invoke 15,Compare,0
    addr oem
    addr result
    invoke 16,Convert
    cmp word [result-data],0xe941
    jne fail
    addr modinfo
    push ds
    invoke 17,Module
    addr meminfo
    invoke 18,Memory
    cmp word [meminfo-data+40],4096
    jne fail
    addr frame
    push ss
    push cs
    push word 0
    push word 0
    invoke 19,First
    addr frame
    invoke 20,Next,0
    push word 1
    invoke 21,BeginPeriod,0
    push word 1
    invoke 22,EndPeriod,0
    push word 1
    invoke 23,EndPeriod,97
    mov bx,1
    call far [cs:fp-code]
    mov di,24
    fld1
    fld1
    faddp
    xor ax,ax
    mov bx,7
    call far [cs:fp-code]
    mov bx,di
    cmp sp,[initial_sp]
    jne fail
    cmp ax,2
    jne fail
    test dx,dx
    jnz fail
    mov bx,3
    mov dx,cs
    mov ax,handler-code
    call far [cs:fp-code]
    int 0x3e
    mov bx,25
    cmp byte [handled-data],1
    jne fail
    mov bx,2
    call far [cs:fp-code]
    push word 0
    invoke 26,WaitEvent,0
    push word 0
    invoke 27,PostEvent,0
    push word 0
    invoke 28,WaitEvent,0
    addr modinfo
    invoke 29,ModuleFirst
    addr frame
    push word 0
    invoke 30,StackFirst
    mov di,130
.reload:
    addr self
    invoke 31,LoadLibrary
    cmp ax,32
    jb fail
    mov si,ax
    addr self
    invoke 32,LoadLibrary
    cmp ax,si
    jne fail
    push si
    invoke 33,Usage,2
    push si
    invoke 34,FreeLibrary,0
    push si
    invoke 35,Usage,1
    push si
    push dword 1
    invoke 36,GetProc
    push si
    invoke 37,FreeLibrary,0
    push si
    invoke 38,Usage,0
    push si
    push dword 1
    invoke 39,GetProc,0
    dec di
    jnz .reload
    xor bx,bx
fail:
    mov ax,bx
    mov ah,0x4c
    int 0x21
handler:
    inc byte [handled-data]
    iret
%macro apis 0
    entry WaitEvent,1,30
    entry PostEvent,1,31
    entry ModuleFirst,3,59
    entry StackFirst,3,66
    entry LoadLibrary,1,95
    entry Usage,1,48
    entry FreeLibrary,1,96
    entry GetProc,1,50
    entry LocalInit,1,4
    entry LocalAlloc,1,5
    entry LocalFree,1,7
    entry LocalLock,1,8
    entry LocalUnlock,1,9
    entry GlobalAlloc,1,15
    entry ReAlloc,1,16
    entry GlobalFree,1,17
    entry LockSegment,1,23
    entry UnlockSegment,1,24
    entry PageLock,1,191
    entry PageUnlock,1,192
    entry IsBad,1,346
    entry Compare,2,471
    entry Module,3,62
    entry First,3,67
    entry Next,3,68
    entry Memory,3,72
    entry Convert,4,6
    entry BeginPeriod,5,605
    entry EndPeriod,5,606
    entry fp,6,1
%endmacro
%macro entry 3
    %1: dd -1
%endmacro
pointers:
apis
code_end:
dw (code_end-pointers)/4
%unmacro entry 3
%macro entry 3
    dw 0x103,%1-code,%2,%3
%endmacro
apis

align 16
data:
times 16 db 0
initial_sp equ $-data
dw 0
upper: db 'TEST',0
lower: db 'test',0
oem: db 'A',0x82,0
result: dd 0
meminfo: dd 42
times 38 db 0
frame: dd 20
times 16 db 0
modinfo: dd 276
times 272 db 0
handled: db 0
self: db 'WKERNEL.EXE',0
data_end:
