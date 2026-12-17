// SPDX-License-Identifier: GPL-2.0-only
.section .rodata
.global sample_bmp, sample_bmp_end, utf8_txt, utf8_txt_end
sample_bmp:
.incbin "sample.bmp"
sample_bmp_end:
utf8_txt:
.incbin "utf8.txt"
utf8_txt_end:
