#!/bin/sh
# Builds and runs the GPU host tests from the repository root; usage: tests/host/run_tests.sh [name...]
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../.." || exit 1
B=objs/host/bin
mkdir -p $B objs/host/spirv-test/work objs/host/swpipe-test/out
F="-std=c++20 -ffp-contract=off -O1 -g -Wall -Wextra -Iinclude -Iuser -Igpu -isystem rivr -isystem rivr/comp"
LIBS="-no-pie rivr/build/librivr.a -lpthread" # the JIT of the software pipe
UB="-fsanitize=undefined,bounds -fno-sanitize=function -fsanitize-trap=all" # JIT code has no function type signature
GLSL="gpu/core/shader/glsl/*.cc gpu/core/shader/spirv.cc"
CORE="gpu/core/shader/ir.cc gpu/core/shader/interp.cc gpu/core/shader/jit.cc tests/host/shader-test/host_usr.cc" # interp sizes its registers by the JIT
GL=$(ls gpu/gl/*.cc | grep -v -e /gl_drm.cc -e /gl_glut.cc) # libGL without its transport and GLUT
SW="gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_blit.cc gpu/core/util/sw_pipe_fixed.cc gpu/core/util/sw_pipe_geom.cc gpu/core/util/sw_pipe_rast.cc gpu/core/util/sw_pipe_rast_jit.cc gpu/core/util/sw_2d.cc gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_compute.cc gpu/core/pipe.cc"
rc=0

bounded() { timeout --foreground "${TEST_TIMEOUT:-1800}s" "$@"; } # a test that hangs fails
[ "${1-}" = "--self-test" ] || bounded sh -c '. scripts/host-rivr.sh' > $B/librivr.build.log 2>&1 || # up to date with the rivr pin
    { echo "librivr: BUILD FAILED"; tail -20 $B/librivr.build.log; rc=1; }

run() {
    name=$1; shift
    RUNARGS=""
    case "$name" in spirv_test) RUNARGS="-f objs/host/spirv-test/spv/*.spv";; swpipe_test_x87) RUNARGS=noperf;; esac
    sel $name || return
    rm -f $B/$name
    if ! bounded clang++ $F "$@" $LIBS -o $B/$name 2> $B/$name.build.log; then
        echo "$name: BUILD FAILED"; head -20 $B/$name.build.log; rc=1; return
    fi
    # stderr apart: Mesa's tgsi_sanity reports there without line ends
    if bounded $B/$name $RUNARGS > $B/$name.log 2> $B/$name.err; then echo "$name: $(tail -1 $B/$name.log)"
    else echo "$name: FAILED ($?), stderr in $B/$name.err"; tail -8 $B/$name.log; rc=1; fi
}

SEL="$*"
sel() { [ -z "$SEL" ] || echo " $SEL " | grep -q " $1 "; }
# name script: builds a harness with its own build script
built() {
    sel $1 || return 1
    bounded sh $2 > $B/$1.build.log 2>&1 && return 0
    echo "$1: BUILD FAILED"; tail -20 $B/$1.build.log; rc=1; return 1
}
# label command...: runs a test and prints its last line
check() {
    l=$1; shift; log=$B/$(echo "$l" | tr ' /' '__').log
    if bounded "$@" > $log 2>&1; then echo "$l: $(tail -1 $log)"; else echo "$l: FAILED ($?)"; tail -8 $log; rc=1; fi
}
if [ "${1-}" = "--self-test" ]; then
    SEL="" TEST_TIMEOUT=1 bad=0
    check selftest-pass true; [ $rc = 0 ] || bad=1
    rc=0; check selftest-fail false; [ $rc = 1 ] || bad=1
    rc=0; check selftest-hang sleep 5; [ $rc = 1 ] || bad=1
    [ $bad = 0 ] && echo "runner selftest: OK" || echo "runner selftest: FAILED"
    exit $bad
fi
run pmm_test $UB -I. -Ikern tests/host/pmm-test/pmm_test.cc kern/pmm.cc
run ipc_stamp_test $UB -I. tests/host/ipc-stamp-test/ipc_stamp_test.cc
sel cluster_governor && check cluster_governor sh tests/host/cluster-governor/run.sh
built ring tests/host/ring-test/build.sh && check ring objs/host/ring-test/ring_test
run ir_test tests/host/shader-test/ir_test.cc gpu/core/shader/ir.cc tests/host/shader-test/host_usr.cc
# Doubles in the interpreter and in both lowerings against the host
run fp64_test -O2 $UB tests/host/fp64-test/fp64_test.cc gpu/core/shader/doubles.cc $CORE -lm
run interp_test -O2 -ftrapv tests/host/swpipe-test/interp_test.cc $CORE
run swpipe_test -O2 -ftrapv tests/host/swpipe-test/swpipe_test.cc gpu/core/util/fallback_geom.cc $CORE $SW
# The same on i386 with the x87: JIT of 32-bit words without FMin and FMax, against a librivr of its own
if sel swpipe_test_x87; then
    R32=objs/host/rivr-m32
    if bounded make -s -C rivr -j4 CXX=clang++ "CXXFLAGS=-O2 -m32 -march=i686 -mno-sse -mno-sse2" BACKENDS=x86 BUILD="$PWD/$R32" \
        "$PWD/$R32/librivr.a" > $B/librivr-m32.build.log 2>&1; then
        L64=$LIBS LIBS="-no-pie $R32/librivr.a -lpthread"
        run swpipe_test_x87 -O2 -m32 -march=i686 -mno-sse -mno-sse2 tests/host/swpipe-test/swpipe_test.cc gpu/core/util/fallback_geom.cc $CORE $SW
        LIBS=$L64
    else echo "librivr-m32: BUILD FAILED"; rc=1; fi
fi
# Smooth and stippled lines as instances without a geometry stage (core/util/line_vs) against the lines of the software pipe
run line_vs_test -O2 tests/host/line-vs-test/line_vs_test.cc gpu/core/util/line_vs.cc gpu/core/util/prim_aa.cc $CORE $SW
run glsl_test $UB tests/host/glsl-test/glsl_test.cc $GLSL $CORE
# Constant folder math as built for i686 userland (x87 extended precision)
run x87_eval -O2 -m32 -march=i686 -mno-sse -mno-sse2 tests/host/x87/x87_eval.cc gpu/core/shader/ir.cc tests/host/shader-test/host_usr.cc
run gl_glsl_test $UB -DGL_STATE_VERIFY -ffunction-sections -Wl,--gc-sections tests/host/gl-glsl-test/gl_glsl_test.cc $GL \
    gpu/core/util/bc.cc gpu/core/shader/arb.cc \
    gpu/core/util/sw_tnl.cc $GLSL $CORE $SW \
    gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/drivers/common/tnl.cc
run sm20_test tests/host/sm20-test/sm20_test.cc gpu/drivers/nv-fermi/cg/*.cc $GLSL $CORE $SW
run g80_test tests/host/g80-test/g80_test.cc gpu/drivers/nv-tesla/cg/*.cc gpu/core/util/prim_aa.cc gpu/core/pipe.cc $GLSL $CORE
# Generated large programs (deep loops, many live temps, big temp/uniform arrays) through both NVIDIA backends
run bigshader_test tests/host/bigshader-test/bigshader_test.cc gpu/drivers/nv-tesla/cg/*.cc gpu/drivers/nv-fermi/cg/*.cc $GLSL $CORE
run nvf_pipe_test -ftrapv tests/host/nvf-pipe-test/pipe_test.cc gpu/drivers/nv-fermi/prog.cc gpu/drivers/nv-fermi/compute.cc \
    gpu/drivers/nv-fermi/cg/*.cc gpu/core/pipe.cc $GLSL $CORE
# The compute shaders of cs-test as SPIR-V arrays, for cs_test and gcn_pipe_test
if sel cs_test || sel gcn_pipe_test; then mkdir -p objs/host/cs-test && bounded sh tests/host/cs-test/gen.sh objs/host/cs-test/cs_blobs.inc || rc=1; fi
# amd-gcn pipe hooks with the ring and DMA entry points stubbed
run gcn_pipe_test -Iobjs/host/cs-test tests/host/gcn-test/gcn_pipe_test.cc gpu/drivers/amd-gcn/gcn_cg.cc gpu/drivers/amd-gcn/gcn_cg_isel.cc gpu/drivers/amd-gcn/gcn_cg_ra_enc.cc gpu/core/util/prim_aa.cc gpu/core/shader/doubles.cc gpu/core/shader/spirv.cc $SW $CORE
run_args() {
    t=$1; n=$2; shift
    if bounded $B/$t "$@" > $B/$t.$n.log 2>&1; then echo "$t $*: $(tail -n 1 $B/$t.$n.log)"
    else echo "$t $*: FAILED ($?)"; tail -8 $B/$t.$n.log; rc=1; fi
}
if [ -x $B/gl_glsl_test ] && sel gl_glsl_test; then for m in wide hw sw fixed spirv "scenes 1 100"; do run_args gl_glsl_test $m; done; fi
# libGL on screens of every depth: the window in the screen's format, drawn by the software pipe and as on a GPU
if [ -x $B/gl_glsl_test ] && sel gl_glsl_test; then for d in 32 24 16 15 8 xbgr rgbx stencil4; do for m in "" hw; do run_args gl_glsl_test depth $d $m; done; done; fi
# libGL on nv-fermi's caps: the GL version step reached, GL images, storage buffers, compute and the 3.x features stay on
if [ -x $B/gl_glsl_test ] && [ -x $B/nvf_pipe_test ] && { [ -z "$SEL" ] || echo " $SEL " | grep -qE ' (gl_glsl_test|nvf_pipe_test) '; }; then
    if bounded env NVF_CAPS_OUT=$B/nvf.caps $B/nvf_pipe_test && bounded $B/gl_glsl_test caps $B/nvf.caps -v31 GL_ARB_texture_buffer_object GL_ARB_shader_storage_buffer_object \
        GL_ARB_shader_image_load_store GL_ARB_compute_shader GL_EXT_framebuffer_multisample GL_ARB_texture_multisample \
        GL_EXT_transform_feedback GL_ARB_texture_compression_rgtc GL_ARB_depth_buffer_float GL_ARB_seamless_cube_map \
        > $B/gl_glsl_test.nvf_caps.log 2>&1
    then echo "gl_glsl_test nv-fermi caps: $(head -1 $B/gl_glsl_test.nvf_caps.log | cut -c 12-), $(tail -1 $B/gl_glsl_test.nvf_caps.log)"
    else echo "gl_glsl_test nv-fermi caps: FAILED"; grep -E "missing|below|cannot|short" $B/gl_glsl_test.nvf_caps.log | head -8; rc=1; fi
fi
# libGL on apple-agx's caps from its encoder test: GL 3.3 with geometry shaders
if [ -x $B/gl_glsl_test ] && { [ -z "$SEL" ] || echo " $SEL " | grep -qE ' (gl_glsl_test|agx_caps) '; }; then
    if bounded env AGX_CAPS_OUT=$PWD/$B/agx.caps sh gpu/drivers/apple-agx/test/run_encode.sh > $B/agx_encode.log 2>&1 && \
        bounded $B/gl_glsl_test caps $B/agx.caps -v33 GL_ARB_texture_buffer_object GL_ARB_timer_query GL_EXT_transform_feedback GL_EXT_texture_integer GL_ARB_texture_float GL_EXT_packed_float \
        GL_EXT_texture_shared_exponent GL_ARB_depth_buffer_float GL_ARB_texture_compression_rgtc GL_EXT_framebuffer_multisample \
        GL_ARB_framebuffer_sRGB GL_NV_conditional_render GL_ARB_texture_gather > $B/gl_glsl_test.agx_caps.log 2>&1
    then echo "gl_glsl_test apple-agx caps: $(head -1 $B/gl_glsl_test.agx_caps.log | cut -c 12-), $(tail -1 $B/gl_glsl_test.agx_caps.log)"
    else echo "gl_glsl_test apple-agx caps: FAILED"; tail -3 $B/agx_encode.log; grep -E "missing|below|cannot|short" $B/gl_glsl_test.agx_caps.log | head -8; rc=1; fi
fi
# libGL on vmware-svga's SM4.1 caps from its host test: the GL version step reached and the 3.x features it has
if [ -x $B/gl_glsl_test ] && { [ -z "$SEL" ] || echo " $SEL " | grep -qE ' (gl_glsl_test|svga_caps) '; }; then
    if bounded env SVGA_CAPS_OUT=$PWD/$B/svga.caps sh gpu/drivers/vmware-svga/test/run_svga.sh 64 1 > $B/svga_caps_test.log 2>&1 && \
        bounded $B/gl_glsl_test caps $B/svga.caps -v33 -c8 GL_EXT_transform_feedback GL_NV_conditional_render GL_ARB_occlusion_query2 GL_ARB_timer_query \
        GL_EXT_texture_integer GL_EXT_packed_float GL_EXT_texture_shared_exponent GL_EXT_gpu_shader4 \
        GL_ARB_texture_buffer_object GL_EXT_texture_snorm GL_ARB_seamless_cube_map > $B/gl_glsl_test.svga_caps.log 2>&1
    then echo "gl_glsl_test vmware-svga caps: $(head -1 $B/gl_glsl_test.svga_caps.log | cut -c 12-), $(tail -1 $B/gl_glsl_test.svga_caps.log)"
    else echo "gl_glsl_test vmware-svga caps: FAILED"; tail -3 $B/svga_caps_test.log; grep -E "missing|below|cannot|short" $B/gl_glsl_test.svga_caps.log | head -8; rc=1; fi
fi
if [ -z "$SEL" ] || echo " $SEL " | grep -qE ' (spirv_test|f64_test|sem_test|tgsi_diff) '; then
    [ -d objs/host/spirv-test/spv ] || bounded sh tests/host/spirv-test/gen_spv.sh objs/host/spirv-test/spv || rc=1
    [ -f objs/host/tgsi-test/libtgsirun.a ] || bounded sh tests/host/tgsi-test/build.sh > $B/tgsirun.build.log 2>&1 || { echo "libtgsirun: BUILD FAILED"; rc=1; }
fi
run spirv_test tests/host/spirv-test/spirv_test.cc gpu/core/shader/spirv.cc \
    gpu/core/shader/tgsi.cc $CORE
run f64_test $UB tests/host/spirv-test/f64_test.cc gpu/core/shader/spirv.cc $CORE
run sem_test -no-pie -Wno-implicit-fallthrough tests/host/spirv-test/sem_test.cc gpu/core/shader/spirv.cc gpu/core/shader/tgsi.cc \
    $CORE objs/host/tgsi-test/libtgsirun.a -lm
run tgsi_diff -no-pie tests/host/tgsi-test/tgsi_diff.cc gpu/core/shader/tgsi.cc $CORE objs/host/tgsi-test/libtgsirun.a -lm
sel vkdemo_test && sed -n '/^constexpr uint32_t spv_op/,/^}/p;/^constexpr uint32_t kSpirv/,/^};/p' tests/vkdemo/main.cc > $B/vkdemo_blobs.inc
run cs_test $UB -Iobjs/host/cs-test tests/host/cs-test/cs_test.cc gpu/core/shader/spirv.cc $CORE $SW
run vkdemo_test -I$B tests/host/spirv-test/vkdemo_test.cc gpu/core/shader/spirv.cc $CORE
run vk_test $UB -Wno-missing-field-initializers -Itests/vksuite tests/host/vk-test/vk_host.cc tests/vksuite/*.cc \
    gpu/vk/vk_cmd.cc gpu/vk/vk_device.cc gpu/vk/vk_exec.cc gpu/vk/vk_format.cc gpu/vk/vk_object.cc gpu/vk/vk_phys2.cc gpu/vk/vk_proc.cc \
    gpu/vk/vk_wsi.cc gpu/core/shader/spirv.cc $CORE $SW gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/drivers/common/tnl.cc
run vk_lost_test $UB -Wno-missing-field-initializers tests/host/vk-test/vk_host.cc tests/host/vk-test/lost_test.cc \
    gpu/vk/vk_cmd.cc gpu/vk/vk_device.cc gpu/vk/vk_exec.cc gpu/vk/vk_format.cc gpu/vk/vk_object.cc gpu/vk/vk_phys2.cc gpu/vk/vk_proc.cc \
    gpu/vk/vk_wsi.cc gpu/core/shader/spirv.cc $CORE $SW gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/drivers/common/tnl.cc
VKFMT="$UB -Wno-missing-field-initializers tests/host/vk-test/vk_host.cc tests/host/vk-test/fmt_test.cc \
    gpu/vk/vk_cmd.cc gpu/vk/vk_device.cc gpu/vk/vk_exec.cc gpu/vk/vk_format.cc gpu/vk/vk_object.cc gpu/vk/vk_phys2.cc gpu/vk/vk_proc.cc \
    gpu/vk/vk_wsi.cc gpu/core/shader/spirv.cc $CORE $SW gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/drivers/common/tnl.cc"
run vk_fmt_test $VKFMT
run vk_caps $(echo "$VKFMT" | sed s,tests/host/vk-test/fmt_test.cc,tests/host/vk-test/vk_caps.cc,)
# The whole suite on a device that cannot sample stencil views (kS8Uint without kFmtCapTexture)
if sel vk_test; then
    if bounded env VK_HOST_SHARED=1 $B/vk_test > $B/vk_test_shared.log 2>&1; then echo "vk_test with shared buffers: $(tail -1 $B/vk_test_shared.log)"
    else echo "vk_test with shared buffers: FAILED"; tail -8 $B/vk_test_shared.log; rc=1; fi
    # vk_fmt_test gives the caps to drop; built here when it was not selected
    if [ -n "$SEL" ] && ! echo " $SEL " | grep -q " vk_fmt_test "; then
        rm -f $B/vk_fmt_test
        bounded clang++ $F $VKFMT $LIBS -o $B/vk_fmt_test 2> $B/vk_fmt_test.build.log || { echo "vk_fmt_test: BUILD FAILED"; head -20 $B/vk_fmt_test.build.log; rc=1; }
    fi
    if bounded env VK_HOST_DROP_CAPS="$(bounded $B/vk_fmt_test s8):64" $B/vk_test > $B/vk_test_nostencil.log 2>&1; then echo "vk_test without stencil views: $(tail -1 $B/vk_test_nostencil.log)"
    else echo "vk_test without stencil views: FAILED"; tail -8 $B/vk_test_nostencil.log; rc=1; fi
fi
run sqrt_test -O2 -D__powerpc__ tests/host/fmath-test/sqrt_test.cc
run ulp_test -O2 tests/host/fmath-test/ulp_test.cc
# Display/driver tests with their own build scripts (mock MMIO, reference sources).
for t in nvdisp nvt rsx; do built ${t}_test tests/host/$t-test/build.sh && check ${t}_test objs/host/$t-test/${t}_test; done
# Ingenic JZ4780: display driver, DesignWare HDMI and the pixel clock of the CI20 HAL against a register model
built poulsbo_panel tests/host/poulsbo-panel/build.sh && check poulsbo_panel objs/host/poulsbo-panel/panel_test
built poulsbo_msvdx tests/host/poulsbo-msvdx/build.sh && check poulsbo_msvdx objs/host/poulsbo-msvdx/msvdx_test
built ingenic_lcdc tests/host/ingenic-lcdc/build.sh && check ingenic_lcdc objs/host/ingenic-lcdc/lcdc_test
# and its sound: audio PLL and pins of the CI20 HAL, AIC, codec, DMA and the choice between jack and HDMI
built ingenic_aic tests/host/ingenic-aic/build.sh && check ingenic_aic objs/host/ingenic-aic/aic_test
# JIT barriers in loops and branches, run per group and in sw_compute; a hang shows as HANG
built jit_barrier_test tests/host/jit-barrier-test/build.sh && check jit_barrier_test $B/jit_barrier_test
built vote_jit_test tests/host/vote-jit-test/build.sh && check vote_jit_test $B/vote_jit_test
if built vrtl_test tests/host/vrtl-test/build.sh; then check vrtl_jit_test $B/vrtl_jit_test 3000; check vrtl_video_test $B/vrtl_video_test; fi
# Intel: device IDs, EU encoder and instruction layer against Mesa, shader compilers, the DG1 and Gen6/7.5 batch tests
built intel_ids tests/host/intel-ids/build.sh && check intel_ids objs/host/intel-ids/ids_test
# pvr-sgx: register writes and command memory on a register model of the SGX535 and SGX540
built pvr_sgx tests/host/pvr-sgx/build.sh && check pvr_sgx objs/host/pvr-sgx/sgx_test
# gpu-srv instances: arguments, the PCI probe of one device
built probe_scope tests/host/probe-scope/build.sh && check probe_scope objs/host/probe-scope/scope_test
built devmgr tests/host/devmgr-test/build.sh && check devmgr objs/host/devmgr-test/devmgr_test
built fat tests/host/fat-test/build.sh && check fat objs/host/fat-test/fat_test
built nfs tests/host/nfs-test/build.sh && check nfs objs/host/nfs-test/nfs_test
# init: card 0 and the gpu-srv instances
built init_gpu_plan tests/host/init-gpu-plan/build.sh && check init_gpu_plan objs/host/init-gpu-plan/plan_test
sel apple_cpufreq && check apple_cpufreq sh tests/host/apple-cpufreq/run.sh
# I2C and SMBus: completion contracts and the SB800/FCH PM registers
built i2c_spi tests/host/i2c-spi-test/build.sh && check i2c_spi objs/host/i2c-spi-test/i2c_spi_test
built fch_pm tests/host/fch-pm/build.sh && check fch_pm objs/host/fch-pm/fch_pm_test
# Raw flash: partitions of the device tree and permission, the SPI server, SPI NOR, NAND with its ECC
if built flash tests/host/flash-test/build.sh; then for t in flash spi nor; do check $t objs/host/flash-test/${t}_test; done; fi
built nand tests/host/nand-test/build.sh && check nand objs/host/nand-test/nand_test
# SDIO Wi-Fi: BCM4330 on the Ingenic MSC and BCM43455 on SDHCI, card and firmware models
built brcm_sdio tests/host/brcm-sdio-test/build.sh && check brcm_sdio objs/host/brcm-sdio-test/brcm_sdio_test
# SD cards at the SDHCI: clock, bus width and high speed against a model with a card
built sdhci tests/host/sdhci-test/build.sh && check sdhci objs/host/sdhci-test/sdhci_test
# Bluetooth core signaling and the Raspberry Pi UART/controller models
built bt_core tests/host/bt-core-test/build.sh && check bt_core objs/host/bt-core-test/bt_core_test
run test_bt -O1 -I. scripts/test-bt.cc bt/core/*.cc bt/profiles/*.cc bt/drivers/btmtk.cc
built bt_uart tests/host/bt-uart-test/build.sh && check bt_uart objs/host/bt-uart-test/bt_uart_test
# Raspberry Pi 5: the RP1 behind PCI Express and its Ethernet against register models
built rp1 tests/host/rp1-test/build.sh && check rp1 objs/host/rp1-test/rp1_test
built cadence_gem tests/host/gem-test/build.sh && check cadence_gem objs/host/gem-test/gem_test
# Wi-Fi of the AR9280: registers against those of Linux, rings on a model of the DMA engines
if built ath9k tests/host/ath9k-test/build.sh; then
    check ath9k objs/host/ath9k-test/ath9k_test
    check ath9k_dma objs/host/ath9k-test/dma_test
fi
# USB Ethernet of the LAN95xx and LAN78xx against models of the chips
built usb_lan tests/host/usb-lan/build.sh && check usb_lan objs/host/usb-lan/usb_lan_test
# USB serial bridges (CDC-ACM, FTDI, CP210x, CH340/CH341, PL2303) against simulated devices
built usb_serial tests/host/usb-serial/build.sh && check usb_serial objs/host/usb-serial/usb_serial_test
# Shared LZ4 codec and userspace compressed RAM swap store (zram-srv)
built zram tests/host/zram-test/build.sh && check zram objs/host/zram-test/zram_test
# 3D of the Raspberry Pi 0 to 3: compiler, packets, jobs and pictures on models of the V3D and its QPUs
for t in qpu cg cl job; do
    sel vc4_$t && check vc4_$t sh gpu/drivers/bcm-vc4/test/run_$t.sh
done
rm -f $B/vc4.caps
sel vc4_draw && VC4_CAPS_OUT=$PWD/$B/vc4.caps check vc4_draw sh gpu/drivers/bcm-vc4/test/run_draw.sh
[ -x $B/gl_glsl_test ] && [ -s $B/vc4.caps ] && sel vc4_draw && check "gl_glsl_test bcm-vc4 caps" $B/gl_glsl_test caps $B/vc4.caps -v21
# Headphone jack and random numbers of the Raspberry Pi against register models
sel bcm_clock && check bcm_clock sh tests/host/bcm-clock/run.sh
sel pine_power && check pine_power sh tests/host/pine-power-test/run.sh
built bcm_pwm tests/host/bcm-pwm/build.sh && check bcm_pwm objs/host/bcm-pwm/bcm_pwm_test
built bcm_hdmi tests/host/bcm-hdmi/build.sh && check bcm_hdmi objs/host/bcm-hdmi/bcm_hdmi_test
# CI20: clock, supplies and reset of the Wi-Fi chip against register models
built ci20_wifi_power tests/host/ci20-wifi-power/build.sh && check ci20_wifi_power objs/host/ci20-wifi-power/ci20_wifi_power_test
# CI20: clocks, PHY, resets and VBUS of the USB ports against register models
built ci20_usb tests/host/ci20-usb/build.sh && check ci20_usb objs/host/ci20-usb/ci20_usb_test
# DWC2 USB host: all transfer types, split transactions, errors and unplugging against a register model
built dwc2 tests/host/dwc2-test/build.sh && check dwc2 objs/host/dwc2-test/dwc2_test
# EHCI and OHCI: schedules and data with a cache that DMA bypasses
built usb_dma_cache tests/host/usb-dma-cache/build.sh && check usb_dma_cache objs/host/usb-dma-cache/usb_dma_cache_test
built xhci tests/host/xhci-test/build.sh && check xhci objs/host/xhci-test/xhci_test
built uvc tests/host/uvc-test/build.sh && check uvc objs/host/uvc-test/uvc_test
# Removable media of the block server: inserted, changed and pulled
run blk_media_test -O2 -ffunction-sections -Wl,--gc-sections -Iblk scripts/test-blk-media.cc blk/blk-srv/lvm2.cc blk/blk-srv/crypt.cc blk/blk-srv/raid.cc
# AGP: the GART chipset entries of the kernel against register models
built agp_gart tests/host/agp-gart/build.sh && check agp_gart objs/host/agp-gart/agp_gart_test
built gpu_validation tests/host/gpu-validation-test/build.sh && check gpu_validation objs/host/gpu-validation-test/gpu_validation_test
# Open Firmware: the device tree flattener against synthetic trees
built ofw_fdt tests/host/ofw-fdt/build.sh && check ofw_fdt objs/host/ofw-fdt/ofw_fdt_test
built topology tests/host/topology-test/build.sh && check topology objs/host/topology-test/topology_test
# Sound: sample formats, mixer, ring positions and instruments
built snd tests/host/snd-test/build.sh && check snd objs/host/snd-test/snd_test
built net tests/host/net-test/build.sh && check net objs/host/net-test/net_test
built http_framing tests/host/http-framing-test/build.sh && check http_framing objs/host/http-framing-test/http_framing_test
# Shared media library: image/audio/video codecs, container demuxers, and pipeline
built media_test tests/host/media-test/build.sh && check media_test objs/host/media-test/media_test
# Opus: streams against the range coder and samples of libopus, damaged packets
built opus_test tests/host/opus-test/build.sh && check opus_test objs/host/opus-test/opus_test
built audio_test tests/host/audio-test/build.sh && check audio_test objs/host/audio-test/audio_test
# AV1: random pictures against the checksum of what dav1d made of them
built av1_test tests/host/av1-test/build.sh && check av1_test tests/host/av1-test/known.sh objs/host/av1-test
# Boot modules packed in BOOTX64.EFI: aliases unpacked and given back once
built boot_frames tests/host/boot-frames/build.sh && check boot_frames objs/host/boot-frames/boot_frames_test
built eu_test tests/host/eu-test/build.sh && check eu_test objs/host/eu-test/eu_test
if built eu_isa tests/host/eu-isa/build.sh; then
    for t in isa msg elk swsb mtl_cg flow msg_old; do check "eu_isa ${t}_test" objs/host/eu-isa/${t}_test; done
fi
if built xe_cg_test tests/host/xe-cg-test/build.sh; then
    for t in cg opt cs; do check "xe_cg_test $t" objs/host/xe-cg-test/${t}_test; done
fi
if built xe_cg_test75 tests/host/xe-cg-test75/build.sh; then
    for g in 75 60 70; do check "xe_cg_test75 cg$g" objs/host/xe-cg-test75/cg_test $g; done
    check "xe_cg_test75 opt" objs/host/xe-cg-test75/opt_test
    for g in 75 60 70; do check "xe_cg_test75 cs$g" objs/host/xe-cg-test75/cs_test $g; done
fi
built xe_test tests/host/xe-test/build.sh && check xe_test objs/host/xe-test/xe_test
if built gen6_test tests/host/gen6-test/build.sh; then
    for t in test hsw_test; do check "gen6_test $t" objs/host/gen6-test/$t; done
fi
exit $rc
