; vrtl: noninteractive Win16 file, profile, menu, window and palette tests
; Copyright (C) 2026 René Rebe <rene@exactco.de>
; SPDX-License-Identifier: GPL-2.0-only
;
; nasm -f bin winapi.asm -o WINAPI.EXE
; vrtl --screen none WINAPI.EXE
; Run in a writable scratch directory. Creates or replaces W16TEST.BIN
; and updates section [Win16] of W16TEST.INI. Exit code identifies the
; failing call (0 on success). Each call also checks Pascal stack cleanup.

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
dw 2,3,0,segments-ne,resources-ne,names-ne,modules-ne,imports-ne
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
modules: dw 0,7,12
imports: db 6,'KERNEL',4,'USER',3,'GDI'
entries: db 0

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
%macro menu_change 5
    push word [menu]
    push word %3
    push word %4
    invoke %1,%2,%5
%endmacro

align 16
code:
    mov [initial_sp],sp
    addr filename
    addr ofstruct
    push word 0x1002             ; OF_CREATE | OF_READWRITE
    invoke 1,OpenFile
    cmp ax,-1
    je fail
    mov [fd],ax
    push ax
    addr abc
    push word 3
    invoke 2,LWrite,3
    push word [fd]
    addr def
    push dword 3
    invoke 3,HWrite,3
    test dx,dx
    jnz fail
    push word [fd]
    push dword 5
    push word 0
    invoke 4,LSeek,5
    push word [fd]
    push dword 0
    push word 0
    invoke 5,LWrite,0           ; truncate at current file position
    push word [fd]
    push dword 0
    push word 0
    invoke 6,LSeek,0
    push word [fd]
    addr result
    push word 8
    invoke 7,LRead,5
    cmp dword [result-data],'abcd'
    jne fail
    cmp byte [result-data+4],'e'
    jne fail
    push word [fd]
    invoke 8,LClose,0

    addr app
    addr key
    addr val
    addr ini
    invoke 9,WriteProfile
    addr app
    addr key_lower
    push word 99
    addr ini
    invoke 10,ProfileInt,314
    addr app
    addr key
    push dword 0
    addr result
    push word 8
    addr ini
    invoke 11,ProfileString,3
    cmp dword [result-data],0x00343133
    jne fail
    addr app
    addr key
    push dword 0
    addr ini
    invoke 12,WriteProfile
    addr app
    addr key
    push word 99
    addr ini
    invoke 13,ProfileInt,99

    invoke 14,CreateMenu
    mov [menu],ax
    push ax
    push word 0
    push word 42
    addr abc
    invoke 15,AppendMenu
    push word [menu]
    push word 0
    push word 0x400             ; MF_BYPOSITION
    push word 43
    addr def
    invoke 16,InsertMenu
    push word [menu]
    invoke 17,ItemCount,2
    push word [menu]
    push word 0
    invoke 18,ItemID,43
    menu_change 19,CheckItem,42,8,0
    menu_change 20,CheckItem,42,0,8
    menu_change 21,EnableItem,42,2,0
    menu_change 22,EnableItem,42,0,2
    menu_change 23,RemoveMenu,0,0x400,1
    push word [menu]
    invoke 24,ItemCount,1
    push word [menu]
    push word 0
    invoke 25,ItemID,42
    menu_change 26,DeleteMenu,42,0,1
    push word [menu]
    invoke 27,ItemCount,0
    push word [menu]
    invoke 28,DestroyMenu

    addr classname
    addr abc
    push dword 0
    push dword 0
    push dword 0x00400060       ; w=64 h=96
    push dword 0
    push word 0
    push dword 0
    invoke 29,CreateWindow
    mov [hwnd],ax
    push ax
    addr def
    invoke 30,SetText
    push word [hwnd]
    addr result
    push word 8
    invoke 31,GetText,3
    cmp dword [result-data],0x00666564
    jne fail
    push word [hwnd]
    push word 1                 ; SB_VERT
    push word -7
    push word 55
    push word 0
    invoke 32,SetRange
    push word [hwnd]
    push word 1
    addr result
    addr result_hi
    invoke 33,GetRange
    cmp word [result-data],-7
    jne fail
    cmp word [result_hi-data],55
    jne fail
    push word [hwnd]
    push word 1
    push word 27
    push word 0
    invoke 34,SetPos,0
    push word [hwnd]
    push word 1
    invoke 35,GetPos,27

    addr colors
    invoke 36,CreatePalette
    mov [palette],ax
    push ax
    push word 1
    push word 1
    addr color
    invoke 37,SetEntries,1
    push word [palette]
    push word 0
    push word 2
    addr result
    invoke 38,GetEntries,2
    cmp dword [result-data],0x01112233
    jne fail
    cmp dword [result-data+4],0x00445566
    jne fail
    push word [hwnd]
    invoke 39,GetDC
    mov [hdc],ax
    push ax
    push word [palette]
    push word 0
    invoke 40,SelectPalette
    mov [stock],ax
    push word [hdc]
    invoke 41,RealizePalette,2
    push word [hdc]
    push word 1
    push word 1
    addr result
    invoke 42,SystemEntries,1
    cmp dword [result-data],0x00445566
    jne fail
    ; PC_RESERVED index zero should change a previously displayed pixel.
    push word [hdc]
    push dword 0
    push word 1
    push word 1
    push dword 0
    push word 0
    push word 1
    addr sample
    addr bmi
    push word 1
    invoke 62,PutDIB,1
    push word [hdc]
    push dword 0
    invoke 63,GetPixel,0x2233
    push word [palette]
    push word 0
    push word 1
    addr color
    invoke 64,Animate,1
    push word [hdc]
    push dword 0
    invoke 65,GetPixel,0x5566
    cmp dx,0x44
    jne fail
    push word [hdc]
    push word [stock]
    push word 0
    invoke 43,SelectPalette
    cmp ax,[palette]
    jne fail
    push word 0
    push cs
    push word on_window-code
    push dword 0x12345678
    invoke 47,EnumTaskWindows,1
    cmp word [visited],1
    jne fail
    push word [hdc]
    push dword 0
    push cs
    push word on_font-code
    push dword 0x12345678
    invoke 48,EnumFonts,1
    cmp word [families],2
    jb fail
    push word [hwnd]
    push word [hdc]
    invoke 44,ReleaseDC
    push word [palette]
    invoke 45,DeleteObject
    ; Reserve the menu bar outside the client and run guest menu callbacks.
    invoke 49,CreateMenu
    mov [menu],ax
    push word [hwnd]
    push ax
    invoke 50,SetMenu
    push word [hwnd]
    addr result
    invoke 51,GetClientRect
    cmp word [result-data+6],74
    jne fail
    push word [hwnd]
    push word -4
    push cs
    push word on_menu-code
    call far [cs:SetWindowLong-code]
    invoke 52,CreatePopupMenu
    mov [popup],ax
    push ax
    push word 0x100
    push word 55
    push dword 0x76543210
    invoke 53,AppendMenu
    push word [popup]
    push word 0
    push dword 0
    push word 0
    push word [hwnd]
    push dword 0
    invoke 54,TrackPopupMenu,0  ; no selection in headless mode
    cmp word [callbacks],31
    jne fail
    push word [popup]
    invoke 55,DestroyMenu
    push word [hwnd]
    invoke 46,DestroyWindow
    addr printer
    push dword 0
    push dword 0
    push dword 0
    invoke 56,CreateDC
    mov [hdc],ax
    push ax
    push word 2
    invoke 57,GetCaps,1
    push word [hdc]
    push word 8
    invoke 58,GetCaps,816
    push word [hdc]
    invoke 59,DeleteDC
    push word 450
    invoke 60,SetBlink
    invoke 61,GetBlink,450
    xor bx,bx
fail:
    mov ax,bx
    mov ah,0x4c
    int 0x21

on_window:
    push bp
    mov bp,sp
    xor ax,ax
    cmp dword [bp+6],0x12345678
    jne .done
    mov ax,[hwnd]
    cmp ax,[bp+10]
    sete al
    xor ah,ah
    add [visited],ax
.done:
    pop bp
    retf 6
on_font:
    push bp
    mov bp,sp
    xor ax,ax
    cmp dword [bp+6],0x12345678
    jne .done
    cmp word [bp+10],4
    jne .done
    inc word [families]
    inc ax
.done:
    pop bp
    retf 14
on_menu:
    push bp
    mov bp,sp
    push es
    push di
    mov ax,[bp+12]
    cmp ax,0x116
    jne .popup
    or word [callbacks],1
    jmp .done
.popup:
    cmp ax,0x117
    jne .measure
    or word [callbacks],2
    jmp .done
.measure:
    cmp ax,0x2c
    jne .draw
    les di,[bp+6]
    cmp dword [es:di+10],0x76543210
    jne .done
    mov word [es:di+6],80
    mov word [es:di+8],24
    or word [callbacks],4
    jmp .done
.draw:
    cmp ax,0x2b
    jne .done
    les di,[bp+6]
    cmp dword [es:di+22],0x76543210
    jne .done
    cmp word [es:di+12],0
    je .done
    cmp dword [es:di+18],0x00180050
    jne .done
    mov ax,8
    test word [es:di+8],1
    jz .record
    mov ax,16
.record:
    or [callbacks],ax
.done:
    pop di
    pop es
    pop bp
    mov ax,1
    xor dx,dx
    retf 10

%macro apis 0
    entry PutDIB,3,443
    entry GetPixel,3,83
    entry Animate,3,367
    entry CreateDC,3,53
    entry GetCaps,3,80
    entry DeleteDC,3,68
    entry SetBlink,2,168
    entry GetBlink,2,169
    entry SetMenu,2,158
    entry GetClientRect,2,33
    entry SetWindowLong,2,136
    entry CreatePopupMenu,2,415
    entry TrackPopupMenu,2,416
    entry EnumTaskWindows,2,225
    entry EnumFonts,3,330
    entry OpenFile,1,74
    entry LWrite,1,86
    entry HWrite,1,350
    entry LRead,1,82
    entry LSeek,1,84
    entry LClose,1,81
    entry WriteProfile,1,129
    entry ProfileInt,1,127
    entry ProfileString,1,128
    entry CreateMenu,2,151
    entry AppendMenu,2,411
    entry InsertMenu,2,410
    entry ItemCount,2,263
    entry ItemID,2,264
    entry CheckItem,2,154
    entry EnableItem,2,155
    entry RemoveMenu,2,412
    entry DeleteMenu,2,413
    entry DestroyMenu,2,152
    entry CreateWindow,2,41
    entry SetText,2,37
    entry GetText,2,36
    entry SetRange,2,64
    entry GetRange,2,65
    entry SetPos,2,62
    entry GetPos,2,63
    entry GetDC,2,66
    entry ReleaseDC,2,68
    entry SelectPalette,2,282
    entry RealizePalette,2,283
    entry DestroyWindow,2,53
    entry CreatePalette,3,360
    entry SetEntries,3,364
    entry GetEntries,3,363
    entry SystemEntries,3,375
    entry DeleteObject,3,69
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
fd equ $-data
dw 0
popup equ $-data
dw 0
callbacks equ $-data
dw 0
menu equ $-data
dw 0
hwnd equ $-data
dw 0
hdc equ $-data
dw 0
palette equ $-data
dw 0
stock equ $-data
dw 0
visited equ $-data
dw 0
families equ $-data
dw 0
filename: db 'W16TEST.BIN',0
ofstruct: times 136 db 0
abc: db 'abc',0
def: db 'def',0
ini: db 'W16TEST.INI',0
app: db 'Win16',0
key: db 'Value',0
key_lower: db 'value',0
val: db '314',0
classname: db 'STATIC',0
colors: dw 0x300,2
dd 0x01112233,0x00aabbcc
color: dd 0x00445566
result: dw 0
result_hi: times 14 db 0
sample: dd 0
bmi: dd 40,1,1
dw 1,8
dd 0,4,0,0,1,0
dw 0
printer: db 'PRINTER',0
data_end:
