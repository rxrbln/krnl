/* Embedded boot module ELF and asset binary table */
/* Copyright (C) 2026 René Rebe <rene@exactco.de> */
/* SPDX-License-Identifier: GPL-2.0-only */

#if defined(_WIN32)
.section .rdata, "dr"
#else
.section .rodata, "a"
#endif

.balign 16
.global g_mod_cons_srv_start
.global g_mod_cons_srv_end
g_mod_cons_srv_start:
    .incbin "cons-srv.elf"
g_mod_cons_srv_end:

.balign 16
.global g_mod_blk_srv_start
.global g_mod_blk_srv_end
g_mod_blk_srv_start:
    .incbin "blk-srv.elf"
g_mod_blk_srv_end:

.balign 16
.global g_mod_fs_srv_start
.global g_mod_fs_srv_end
g_mod_fs_srv_start:
    .incbin "fs-srv.elf"
g_mod_fs_srv_end:

.balign 16
.global g_mod_net_srv_start
.global g_mod_net_srv_end
g_mod_net_srv_start:
    .incbin "net-srv.elf"
g_mod_net_srv_end:

.balign 16
.global g_mod_hello_start
.global g_mod_hello_end
g_mod_hello_start:
    .incbin "hello.elf"
g_mod_hello_end:

.balign 16
.global g_mod_sh_start
.global g_mod_sh_end
g_mod_sh_start:
    .incbin "sh.elf"
g_mod_sh_end:

.balign 16
.global g_mod_tmpfs_srv_start
.global g_mod_tmpfs_srv_end
g_mod_tmpfs_srv_start:
    .incbin "tmpfs-srv.elf"
g_mod_tmpfs_srv_end:

.balign 16
.global g_mod_wc_start
.global g_mod_wc_end
g_mod_wc_start:
    .incbin "wc.elf"
g_mod_wc_end:

.balign 16
.global g_mod_init_start
.global g_mod_init_end
g_mod_init_start:
    .incbin "init.elf"
g_mod_init_end:

.balign 16
.global g_mod_grep_start
.global g_mod_grep_end
g_mod_grep_start:
    .incbin "grep.elf"
g_mod_grep_end:

.balign 16
.global g_mod_head_start
.global g_mod_head_end
g_mod_head_start:
    .incbin "head.elf"
g_mod_head_end:

.balign 16
.global g_mod_hexdump_start
.global g_mod_hexdump_end
g_mod_hexdump_start:
    .incbin "hexdump.elf"
g_mod_hexdump_end:

.balign 16
.global g_mod_hello_rivr_start
.global g_mod_hello_rivr_end
g_mod_hello_rivr_start:
    .incbin "hello_rivr.elf"
g_mod_hello_rivr_end:

.balign 16
.global g_mod_httpd_start
.global g_mod_httpd_end
g_mod_httpd_start:
    .incbin "httpd.elf"
g_mod_httpd_end:

.balign 8
.global g_mod_rshd_start
.global g_mod_rshd_end
g_mod_rshd_start:
    .incbin "rshd.elf"
g_mod_rshd_end:

.balign 8
.global g_mod_tail_start
.global g_mod_tail_end
g_mod_tail_start:
    .incbin "tail.elf"
g_mod_tail_end:

.balign 8
.global g_mod_syslogd_start
.global g_mod_syslogd_end
g_mod_syslogd_start:
    .incbin "syslogd.elf"
g_mod_syslogd_end:

.balign 16
.global g_mod_nc_start
.global g_mod_nc_end
g_mod_nc_start:
    .incbin "nc.elf"
g_mod_nc_end:

.balign 16
.global g_mod_pietest_start
.global g_mod_pietest_end
g_mod_pietest_start:
    .incbin "pietest.elf"
g_mod_pietest_end:

.balign 16
.global g_mod_libctest_start
.global g_mod_libctest_end
g_mod_libctest_start:
    .incbin "libctest.elf"
g_mod_libctest_end:

.balign 16
.global g_mod_ext2_srv_start
.global g_mod_ext2_srv_end
g_mod_ext2_srv_start:
    .incbin "ext2-srv.elf"
g_mod_ext2_srv_end:

.balign 16
.global g_mod_fat_srv_start
.global g_mod_fat_srv_end
g_mod_fat_srv_start:
    .incbin "fat-srv.elf"
g_mod_fat_srv_end:

.balign 16
.global g_mod_iso9660_srv_start
.global g_mod_iso9660_srv_end
g_mod_iso9660_srv_start:
    .incbin "iso9660-srv.elf"
g_mod_iso9660_srv_end:

.balign 16
.global g_mod_p9_srv_start
.global g_mod_p9_srv_end
g_mod_p9_srv_start:
    .incbin "p9-srv.elf"
g_mod_p9_srv_end:

.balign 16
.global g_mod_nfs_srv_start
.global g_mod_nfs_srv_end
g_mod_nfs_srv_start:
    .incbin "nfs-srv.elf"
g_mod_nfs_srv_end:

.balign 16
.global g_mod_wm_srv_start
.global g_mod_wm_srv_end
g_mod_wm_srv_start:
    .incbin "wm-srv.elf"
g_mod_wm_srv_end:

.balign 16
.global g_mod_hfs_srv_start
.global g_mod_hfs_srv_end
g_mod_hfs_srv_start:
    .incbin "hfs-srv.elf"
g_mod_hfs_srv_end:

.balign 16
.global g_mod_devmgr_start
.global g_mod_devmgr_end
g_mod_devmgr_start:
    .incbin "devmgr.elf"
g_mod_devmgr_end:

.balign 16
.global g_mod_hid_srv_start
.global g_mod_hid_srv_end
g_mod_hid_srv_start:
    .incbin "hid-srv.elf"
g_mod_hid_srv_end:

.balign 16
.global g_mod_snd_srv_start
.global g_mod_snd_srv_end
g_mod_snd_srv_start:
    .incbin "snd-srv.elf"
g_mod_snd_srv_end:

.balign 16
.global g_mod_i2c_srv_start
.global g_mod_i2c_srv_end
g_mod_i2c_srv_start:
    .incbin "i2c-srv.elf"
g_mod_i2c_srv_end:

.balign 16
.global g_mod_gpu_srv_start
.global g_mod_gpu_srv_end
g_mod_gpu_srv_start:
    .incbin "gpu-srv.elf"
g_mod_gpu_srv_end:

.balign 16
.global g_mod_term_start
.global g_mod_term_end
g_mod_term_start:
    .incbin "term.elf"
g_mod_term_end:

.balign 16
.global g_mod_font8x16_start
.global g_mod_font8x16_end
g_mod_font8x16_start:
    .incbin "font8x16.psf"
g_mod_font8x16_end:

.balign 16
.global g_mod_font8x8_start
.global g_mod_font8x8_end
g_mod_font8x8_start:
    .incbin "font8x8.psf"
g_mod_font8x8_end:

.balign 16
.global g_mod_cursor_cur_start
.global g_mod_cursor_cur_end
g_mod_cursor_cur_start:
    .incbin "cursor.cur"
g_mod_cursor_cur_end:

.balign 16
.global g_mod_tri3d_start
.global g_mod_tri3d_end
g_mod_tri3d_start:
    .incbin "tri3d.elf"
g_mod_tri3d_end:

.balign 16
.global g_mod_gldemo_start
.global g_mod_gldemo_end
g_mod_gldemo_start:
    .incbin "gldemo.elf"
g_mod_gldemo_end:

.balign 16
.global g_mod_vkdemo_start
.global g_mod_vkdemo_end
g_mod_vkdemo_start:
    .incbin "vkdemo.elf"
g_mod_vkdemo_end:

.balign 16
.global g_mod_glgears_start
.global g_mod_glgears_end
g_mod_glgears_start:
    .incbin "glgears.elf"
g_mod_glgears_end:
