#!/bin/sh
# Builds the host vrtl tests and DOS JIT benchmark in objs/host/bin/
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
#
# M32=1: for the i386 code generator, with 32 at the end of the names
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/bin
CXX="${CXX:-$(command -v clang++ || command -v g++)}"
if [ -n "$M32" ]; then
    LIB=objs/host/rivr32/librivr.a FLAGS=-m32 BITS=32
    make -s -C rivr -j"$(nproc 2>/dev/null || echo 4)" BUILD=../objs/host/rivr32 CXX="$CXX -m32" ../objs/host/rivr32/librivr.a || exit 1
else
    if [ -n "${BACKENDS:-}" ]; then
        make -s -C rivr -j"$(nproc 2>/dev/null || echo 4)" CXX="$CXX" BACKENDS="$BACKENDS" build/librivr.a || exit 1
    else
        . scripts/host-rivr.sh
    fi
    LIB=rivr/build/librivr.a FLAGS= BITS=
fi
# The C library's headers are the host's here.
INC=objs/host/vrtl-include
mkdir -p $INC/abi $INC/libc/sys $INC/libc/arpa $INC/libc/netinet
for h in $(sed -n 's,^#include "libc/\(.*\)"$,\1,p' user/vrtl/*.cc user/vrtl/*.h user/vrtl/x86/*.cc user/vrtl/x86/*.h | sort -u); do echo "#include <$h>" > $INC/libc/$h; done
# A call of krnl fails: its number is another one of the host's kernel (exit on PowerPC)
cat > $INC/abi/syscall.h << 'EOF'
#pragma once
#define sys_ring_enter sys_ring_enter_krnl
#include_next "abi/syscall.h"
#undef sys_ring_enter
namespace abi {
inline intptr_t sys_ring_enter(IoRing*, uintptr_t) { return -9; }
} // namespace abi
EOF
for f in sync clock console pci uart sound_out sound_in image linux_abi; do
    SRC="$SRC user/vrtl/$f.cc"
done
for f in interp interp_memory interp_x87 interp_sse x87 f80 jit jit_calls jit_flags jit_insns jit_lower jit_memory jit_x87_host jit_x87_soft x86_decode load linux_user machine machine_run acpi cpu cpuid lapic ioapic kvm_clock tsc pic pit ps2 rtc \
         dma sb16 opl midi gus ide pflash fw_cfg snapshot mouse \
         vbe vga vga_modes vga_planes vga_render vga_text bios bios_disk bios_fonts bios_graphics bios_keyboard bios_vbe bios_video \
         cd_image dos dos_console dos_country dos_dir dos_fcb dos_files dos_long dos_memory dos_process dpmi dpmi_calls dpmi_descriptors dpmi_int31 dpmi_memory ems high_memory xms; do
    SRC="$SRC user/vrtl/x86/$f.cc"
done
$CXX $FLAGS -std=c++20 -O2 -Wall -Wextra -I$INC -Iinclude -Iuser/vrtl tests/host/vrtl-test/cd_test.cc user/vrtl/x86/cd_image.cc -lpthread -o objs/host/bin/vrtl_cd_test$BITS || exit 1
$CXX $FLAGS -std=c++20 -O2 -Wall -Wextra -I$INC -Iinclude -Ilib -Iuser/vrtl tests/host/vrtl-test/avi_test.cc user/vrtl/x86/avi.cc user/vrtl/x86/indeo4.cc -o objs/host/bin/vrtl_avi_test$BITS || exit 1
for f in opl3 midi_synth sf2_synth plugin; do
    SRC="$SRC snd/synth/$f.cc"
done
$CXX $FLAGS -std=c++20 -O2 -Wall -Wextra -Iuser/vrtl tests/host/vrtl-test/fnt_test.cc -o objs/host/bin/vrtl_fnt_test$BITS || exit 1
PIDS=
for t in jit_test video_test dos_bench f80_test x87_test; do
    OUT=objs/host/bin/vrtl_${t}$BITS
    rm -f $OUT
    $CXX $FLAGS -std=c++20 -O2 -g -Wall -Wextra -DGPU_HAVE_RIVR_JIT=1 -I$INC -Iinclude -Iuser -Iuser/vrtl -Isnd -Igpu -isystem rivr -isystem rivr/comp tests/host/vrtl-test/${t}.cc \
        tests/host/vrtl-test/host_vm.cc tests/host/shader-test/host_usr.cc $SRC -Wl,--gc-sections -ffunction-sections -rdynamic -no-pie $LIB -lpthread -lm -ldl -o $OUT &
    PIDS="$PIDS $!"
done
for job in $PIDS; do wait "$job" || exit 1; done
