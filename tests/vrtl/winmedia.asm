; vrtl: Win16 MMSYSTEM integration smoke test.
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
;
; nasm -f bin winmedia.asm -o winmedia.exe
; vrtl --sound none --cdrom disc.cue -D E=movies,ro winmedia.exe
; The CUE must have data on track 1, audio on track 2. Place a short
; IV41 AVI with unsigned 8-bit PCM at E:\TEST.AVI or pass -DMOVIE="'E:\other.avi'" to nasm.
; Exit codes 1-3: WAV, 4-12: CD, 13-17: AVI, 18-23: drive list,
; 24-25: AVI audio stream and short Win16 WAVEFORMAT read,
; 26-28: MMIO full 64 KiB memory buffer.

bits 16
org 0
%ifndef MOVIE
%define MOVIE 'E:\TEST.AVI'
%endif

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
dw 2,4,0,segments-ne,resources-ne,names-ne,modules-ne,imports-ne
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
modules: dw 0,9,14,21
imports: db 8,'MMSYSTEM',4,'USER',6,'KERNEL',7,'AVIFILE'
entries: db 0

%macro mci 3
    inc bx
    push word [dev]
    push word %1
    push dword %2
    push ds
    push word %3
    call far [cs:send-code]
    or ax,dx
    jnz fail
%endmacro

%macro create 4
    inc bx
    push ds
    push word %1-data
    push dword 0
    push dword %2
    push dword 0
    push dword 0x100010
    push word %3
    push word %4
    push word 0
    push dword 0
    call far [cs:createwnd-code]
    test ax,ax
    jz fail
%endmacro

align 16
code:
    xor bx,bx
    inc bx
    call far [cs:devices-code]
    test ax,ax
    jz fail
    inc bx
    push ds
    push word wav-data
    push word 4
    call far [cs:sound-code]
    test ax,ax
    jz fail
    inc bx
    push dword 0
    push word 1
    call far [cs:sound-code]
    test ax,ax
    jz fail
    mov [op+10],ds
    mci 0x803,0x2000,op
    cmp word [dev],0
    je fail
    mci 0x80d,0x400,fmt
    mci 0x814,0x100,status
    cmp dword [status+4],2
    jb fail
    mci 0x806,12,play
    mci 0x809,0,op
    mov dword [status+8],4
    mci 0x814,0x100,status
    cmp dword [status+4],529
    jne fail
    mci 0x855,0,op
    mci 0x808,0,op
    mci 0x804,0,op
    mov word [dev],0
    mov word [op+8],avi-data
    mov [op+14],ds
    mci 0x803,0x2200,op
    mov dword [status+8],1
    mci 0x814,0x100,status
    cmp dword [status+4],2
    jb fail
    mov dword [play+4],0
    mov dword [play+8],2
    mci 0x806,14,play
    mov dword [status+8],4
    mci 0x814,0x100,status
    cmp dword [status+4],525
    jne fail
    mci 0x804,0,op
    create parentname,0,0,0
    mov [parent],ax
    create listname,0x40000000,[parent],100
    mov [list],ax
    inc bx
    push word [parent]
    push ds
    push word spec-data
    push word 100
    push word 0
    push word 0x4000
    call far [cs:dlgdir-code]
    test ax,ax
    jz fail
    inc bx
    push word [list]
    push word 0x40c
    push word 0
    push dword 0
    call far [cs:message-code]
    test ax,ax
    jle fail
    mov di,ax
    xor si,si
    inc bx
.next:
    push word [list]
    push word 0x40a
    push si
    push ds
    push word item-data
    call far [cs:message-code]
    cmp ax,5
    jne fail
    cmp byte [item-data+2],'d'
    je .found
    inc si
    cmp si,di
    jb .next
    jmp fail
.found:
    inc bx
    push word 3
    call far [cs:drive-code]
    cmp ax,4
    jne fail
    inc bx
    push ds
    push word stream
    push ds
    push word filename-data
    push dword 'auds'
    push dword 0
    push word 0
    push dword 0
    call far [cs:streamopen-code]
    or ax,dx
    jnz fail
    inc bx
    push dword [stream]
    push dword 0
    push ds
    push word waveformat
    push ds
    push word formatsize
    call far [cs:readformat-code]
    or ax,dx
    jnz fail
    cmp dword [formatsize],14
    jne fail
    cmp word [waveformat],1
    jne fail
    mov ax,[waveformat+2]
    test ax,ax
    jz fail
    cmp ax,[waveformat+12]
    jne fail
    cmp word [waveformat+14],0xa55a
    jne fail
    push dword [stream]
    call far [cs:release-code]
    inc bx
    push dword 0
    push ds
    push word info
    push dword 0x11002
    call far [cs:mmioopen-code]
    test ax,ax
    jz fail
    mov si,ax
    inc bx
    push si
    push ds
    push word info
    push word 0
    call far [cs:getinfo-code]
    test ax,ax
    jnz fail
    cmp dword [info+16],65536
    jne fail
    mov eax,[info+20]
    test eax,eax
    jz fail
    cmp eax,[info+24]
    jne fail
    add eax,8 << 16
    cmp eax,[info+32]
    jne fail
    inc bx
    push si
    push word 0
    call far [cs:mmioclose-code]
    test ax,ax
    jnz fail
    xor bx,bx
fail:
    mov ax,bx
    mov ah,0x4c
    int 0x21
send: dd -1
sound: dd -1
devices: dd -1
createwnd: dd -1
dlgdir: dd -1
message: dd -1
drive: dd -1
streamopen: dd -1
readformat: dd -1
release: dd -1
mmioopen: dd -1
getinfo: dd -1
mmioclose: dd -1
code_end:
dw 13
dw 0x103,send-code,1,701
dw 0x103,sound-code,1,2
dw 0x103,devices-code,1,401
dw 0x103,createwnd-code,2,41
dw 0x103,dlgdir-code,2,100
dw 0x103,message-code,2,111
dw 0x103,drive-code,3,136
dw 0x103,streamopen-code,4,103
dw 0x103,readformat-code,4,164
dw 0x103,release-code,4,161
dw 0x103,mmioopen-code,1,1210
dw 0x103,getinfo-code,1,1215
dw 0x103,mmioclose-code,1,1211

align 16
data:
times 16 db 0
op equ $-data
dd 0
dev equ $-data
dd 0,cdname-data,filename-data,0
fmt equ $-data
dd 0,10,0
status equ $-data
dd 0,0,3,0
play equ $-data
dd 0,2,0x00010002
cdname: db 'cdaudio',0
avi: db 'AVIVideo',0
filename: db MOVIE,0
wav: db 'RIFF'
dd 36+80
db 'WAVEfmt '
dd 16
dw 1,1
dd 8000,8000
dw 1,8
db 'data'
dd 80
times 80 db 128
parentname: db 'STATIC',0
listname: db 'LISTBOX',0
spec: db '*.*',0
item: times 128 db 0
parent equ $-data
dw 0
list equ $-data
dw 0
stream equ $-data
dd 0
formatsize equ $-data
dd 14
waveformat equ $-data
times 14 db 0
dw 0xa55a
info equ $-data
dd 0,'MEM ',0,0,65536
times 46 db 0
data_end:
