/* Embedded RLE boot logo for the VisionFive 2 framebuffer */
.section .rodata, "a"
.balign 16
.global g_boot_logo_start
.global g_boot_logo_end
g_boot_logo_start:
    .incbin "boot_logo.bin"
g_boot_logo_end:
