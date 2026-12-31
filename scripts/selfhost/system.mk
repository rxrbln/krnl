# Native x86-64 interactive configuration. B and CC are supplied by Native.mk.
# SPDX-License-Identifier: GPL-2.0-only
U = $(B)/user
COMPILER = $(U)/rivr_native.elf
.PHONY: compiler userspace kernel world
compiler: $(COMPILER)
world: userspace kernel

$(U)/krnl-sh.rv: rivr/tests/tools/sh.rv user/rivr/svc_builtin.rv scripts/krnl-sh.sh
	sh scripts/krnl-sh.sh $< user/rivr/svc_builtin.rv $@

$(U)/bnx2_firmware.h:
	touch $@
$(U)/rtl8822ce_firmware.h:
	touch $@

# Objects are namespaced by compile flags. Some sources are compiled for
# multiple drivers, for both static and shared libraries, or for JIT and CLI.

CXX = krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=large -ffreestanding -fno-pic \
    -fno-pie -ftls-model=local-exec -Iinclude -Iuser -Ilib -Wall -Wextra -Werror -std=c++20 -O2 \
    -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors \
    -nostdinc++ -ffunction-sections -fdata-sections -MMD -MP -DKRNL_INTERACTIVE=1
PIC = krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=small -ffreestanding -fPIC \
    -ftls-model=initial-exec -Iinclude -Iuser -Ilib -Wall -Wextra -Werror -std=c++20 -O2 -fno-exceptions \
    -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ \
    -ffunction-sections -fdata-sections -MMD -MP
KERN = krnl-cc --target=x86_64-unknown-windows -mno-red-zone -mno-stack-arg-probe -mno-mmx -mno-sse \
    -mno-sse2 -msoft-float -ffreestanding -Iinclude -Wall -Wextra -Werror -std=c++20 -O2 -fno-exceptions \
    -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ \
    -ffunction-sections -fdata-sections '-DKRNL_VERSION="0.16"' '-DKRNL_GIT_REV="native"' -MMD -MP \
    -DKRNL_RT_CLASS=0 -DKRNL_RT_RESERVE=0 -DKRNL_RT_LOCAL_TIMER=0 -DKRNL_PCI=1 -DKRNL_SUSPEND=1 \
    -DKRNL_SWAP=1 -DKRNL_VM=1 -DKRNL_TRACE=1 '-DKRNL_CONFIG=""'
HEADERS = -nostdinc -Irivr/lib/c

$(B)/obj/usr/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) $(HEADERS) -c $< -o $@

$(B)/obj/asm/%.o: %.S $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=large -c $< -o $@

$(B)/obj/init/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DKRNL_POSIX_SHELL=1 '-DKRNL_USER_ARCH="x86_64"' $(HEADERS) -c $< -o $@

$(B)/obj/serial/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iserial $(HEADERS) -c $< -o $@

$(B)/obj/blk/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iblk $(HEADERS) -c $< -o $@

$(B)/obj/blk_usb/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iblk -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/usb/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/firewire/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ifirewire $(HEADERS) -c $< -o $@

$(B)/obj/sbp2/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iblk -Ifirewire $(HEADERS) -c $< -o $@

$(B)/obj/zram/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iblk/zram-srv $(HEADERS) -c $< -o $@

$(B)/obj/net/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Inet $(HEADERS) -c $< -o $@

$(B)/obj/net_usb/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Inet -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/net_fw/%.o: %.cc $(CC) $(U)/bnx2_firmware.h $(U)/rtl8822ce_firmware.h
	@mkdir -p $(@D)
	@$(CC) $(CXX) -I$(U) -Inet -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/libc/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iinclude/libc $(HEADERS) -c $< -o $@

$(B)/obj/shell/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DKRNL_POSIX_SHELL=1 $(HEADERS) -c $< -o $@

$(B)/obj/pie/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=small -ffreestanding -fPIE -Iinclude -Iuser -Ilib -Wall -Wextra -Werror -std=c++20 -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ -ffunction-sections -fdata-sections -MMD -MP $(HEADERS) -c $< -o $@

$(B)/obj/cxx/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iinclude/c++ -Iinclude/libc $(HEADERS) -c $< -o $@

$(B)/obj/cxxtest/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iinclude/c++ -Iinclude/libc -fthreadsafe-statics $(HEADERS) -c $< -o $@

$(B)/obj/hid_probe/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ihid -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/hid/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ihid $(HEADERS) -c $< -o $@

$(B)/obj/hid_i2c/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ihid -I. $(HEADERS) -c $< -o $@

$(B)/obj/spi/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ispi $(HEADERS) -c $< -o $@

$(B)/obj/common/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -I. $(HEADERS) -c $< -o $@

$(B)/obj/usb_hid/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iusb -Ihid $(HEADERS) -c $< -o $@

$(B)/obj/sound/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Isnd $(HEADERS) -c $< -o $@

$(B)/obj/sound_usb/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Isnd -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/bt/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -I. -Inet $(HEADERS) -c $< -o $@

$(B)/obj/bt_smp/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Wno-unused-function -I. $(HEADERS) -c $< -o $@

$(B)/obj/bt_usb/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -I. -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/serial_usb/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iserial -Iusb $(HEADERS) -c $< -o $@

$(B)/obj/i2c/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/i2c_host/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DKRNL_VF2_I2C=0 -Ii2c -I. $(HEADERS) -c $< -o $@

$(B)/obj/hwmon/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Ihwmon $(HEADERS) -c $< -o $@

$(B)/obj/i2c_srv/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DKRNL_VF2_I2C=0 -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/gpu_probe/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) '-DFB_PLATFORM_DRIVERS(X)=' '-DFB_PLATFORM_RENDER(X)=' -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/gpu/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/gpu_i2c/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Igpu -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/tnl/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DGPU_HAVE_RIVR_JIT=1 -Iinclude/c++ -Iinclude/libc -isystem rivr -isystem rivr/comp -ffp-contract=off -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/gen6_i2c/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DINTEL_GEN6 -Igpu -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/gen6/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DINTEL_GEN6 -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/gen8_i2c/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DINTEL_GEN8 -Igpu -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/shader/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -ffp-contract=off -DGPU_HAVE_RIVR_JIT=1 -Iinclude/c++ -Iinclude/libc -isystem rivr -isystem rivr/comp -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/pipe/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -ffp-contract=off -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/pipe_i2c/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -ffp-contract=off -Igpu -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/jit/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=large -ffreestanding -fno-pic -fno-pie -ftls-model=local-exec -Iinclude -Iuser -Ilib -Wall -Wextra -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ -ffunction-sections -fdata-sections -MMD -MP -DKRNL_INTERACTIVE=1 -std=c++17 -Iinclude/c++ -Iinclude/libc -Irivr -Irivr/comp -DRIVR_BACKEND_X86 -DRIVR_NO_FRONT -DRIVR_NO_DLOPEN -Wno-unused-parameter -Wno-error $(HEADERS) -c $< -o $@

$(B)/obj/gpu_main/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -DGPU_LIBC_ENTRY -Igpu -Ii2c $(HEADERS) -c $< -o $@

$(B)/obj/interp/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -ffp-contract=off -Os -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/vkdemo/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Wno-missing-field-initializers -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/vrtl/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iinclude/c++ -Iinclude/libc -DGPU_HAVE_RIVR_JIT=1 -Iinclude/c++ -Iinclude/libc -isystem rivr -isystem rivr/comp -Iuser/vrtl -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/vrtl_alt/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iinclude/c++ -Iinclude/libc -mno-sse -mno-sse2 -mno-mmx -DGPU_HAVE_RIVR_JIT=1 -Iinclude/c++ -Iinclude/libc -isystem rivr -isystem rivr/comp -Iuser/vrtl -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/suite/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Iinclude/libc -Iinclude $(HEADERS) -c $< -o $@

$(B)/obj/vksuite/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Wno-missing-field-initializers -Iinclude/libc -Igpu -Itests/vksuite $(HEADERS) -c $< -o $@

$(B)/obj/vklost/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Wno-missing-field-initializers -Iinclude/libc -Igpu -Itests/vklost $(HEADERS) -c $< -o $@

$(B)/obj/shmbuf/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) -Wno-missing-field-initializers -Iinclude/libc -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/pic_libc/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(PIC) -Iinclude/libc $(HEADERS) -c $< -o $@

$(B)/obj/pic_usr/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(PIC) $(HEADERS) -c $< -o $@

$(B)/obj/pic_asm/%.o: %.S $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=small -fPIC -c $< -o $@

$(B)/obj/pic_gl/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(PIC) -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/pic_core/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(PIC) -ffp-contract=off -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/pic_interp/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(PIC) -ffp-contract=off -Os -Igpu $(HEADERS) -c $< -o $@

$(B)/obj/pic_synth/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(PIC) -Isnd $(HEADERS) -c $< -o $@

$(B)/obj/dltest/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=small -ffreestanding -fPIE -Iinclude -Iuser -Ilib -Wall -Wextra -Werror -std=c++20 -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ -ffunction-sections -fdata-sections -MMD -MP -Iinclude/libc $(HEADERS) -c $< -o $@

$(B)/obj/native/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-none-elf -mno-red-zone -mcmodel=large -ffreestanding -fno-pic -fno-pie -ftls-model=local-exec -Iinclude -Iuser -Ilib -Wall -Wextra -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ -ffunction-sections -fdata-sections -MMD -MP -DKRNL_INTERACTIVE=1 -std=c++17 -Iinclude/c++ -Iinclude/libc -Irivr -Irivr/comp -DRIVR_BACKEND_X86 -DRIVR_NO_DLOPEN -Wno-unused-parameter -Wno-error '-DRIVR_HOST_TARGET="x86-64-krnl"' $(HEADERS) -c $< -o $@

$(B)/obj/trap/%.o: %.S $(CC)
	@mkdir -p $(@D)
	@$(CC) as --target=x86_64-unknown-windows -mno-red-zone -mno-stack-arg-probe -mno-mmx -mno-sse -mno-sse2 -msoft-float -ffreestanding -Iinclude -Wall -Wextra -Werror -MMD -MP -c $< -o $@

$(B)/obj/hal/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) krnl-cc --target=x86_64-unknown-windows -mno-red-zone -mno-stack-arg-probe -mno-mmx -mno-sse -mno-sse2 -msoft-float -ffreestanding -Iinclude -Wall -Wextra -Werror -std=c++20 -O2 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit -fno-c++-static-destructors -nostdinc++ -ffunction-sections -fdata-sections '-DKRNL_VERSION="0.16"' '-DKRNL_GIT_REV="native"' -MMD -MP '-DKRNL_BOOT_TOOLS(X)=X(ps) X(top) X(uptime) X(dmesg) X(reboot) X(poweroff) X(login) X(clear) X(intelwm)' '-DKRNL_SYSINFO_TOOLS(X)=X(mounts) X(svc) X(lsdrv) X(ticks) X(id) X(whoami)' -DKRNL_POSIX_SHELL=1 $(HEADERS) -c $< -o $@

$(B)/obj/kern/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(KERN) $(HEADERS) -c $< -o $@

$(B)/obj/kernfs/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(KERN) -DKRNL_BUILD_EPOCH=0ULL $(HEADERS) -c $< -o $@

$(B)/obj/setup/%.o: %.S $(CC)
	@mkdir -p $(@D)
	@$(CC) as --target=i686-unknown-none-elf -march=i686 -ffreestanding -c $< -o $@

$(B)/obj/entry/%.o: %.S $(CC)
	@mkdir -p $(@D)
	@$(CC) as --target=x86_64-unknown-windows -mno-red-zone -mno-stack-arg-probe -mno-mmx -mno-sse -mno-sse2 -msoft-float -ffreestanding -Iinclude -Wall -Wextra -Werror -c $< -o $@

$(B)/obj/utility/%.o: %.cc $(CC)
	@mkdir -p $(@D)
	@$(CC) $(CXX) $(HEADERS) -Iinclude/libc -c $< -o $@

# Rivr shares the optimizer and backend with the JIT library. Its driver,
# frontend and JIT entry point require the native configuration.
CORE = $(filter-out rivr/comp/main.cc rivr/comp/compile.cc rivr/comp/prelude.cc,$(wildcard rivr/comp/*.cc rivr/codegen/*.cc rivr/codegen/x86/*.cc))
FRONT = rivr/comp/main.cc rivr/comp/compile.cc rivr/comp/prelude.cc rivr/codegen/jit.cc $(wildcard rivr/front/*.cc rivr/front/c/*.cc)
LINK = ld -T user/user64.ld -z max-page-size=4096 --gc-sections -nostdlib
# Rivr resolves imports at compile time. Fingerprint the shared modules once
# per invocation and propagate changes through this common prerequisite.
$(B)/runtime.inputs: $(CC) $(wildcard rivr/lib/*.rv rivr/lib/std/*.rv rivr/lib/std/crypto/*.rv \
    rivr/lib/sys/*.rv rivr/lib/arch/*.rv rivr/lib/arch/x86-64-krnl/*.rv rivr/lib/krnl/std/*.rv rivr/tests/tools/lib/*.rv)
	touch $@

RV = --target x86-64-krnl -Os
$(U)/ext2_%.elf: rivr/tests/tools/%.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(B)/libusr.a: $(patsubst %.cc,$(B)/obj/usr/%.o, user/libusr/mem.cc user/libusr/alloc.cc) \
    $(B)/obj/asm/user/libusr/context.o
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/init.elf: $(B)/obj/init/user/init/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/cons-srv.elf: $(patsubst %.cc,$(B)/obj/serial/%.o, srv/cons-srv/main.cc serial/drivers/probe.cc \
    serial/drivers/ns-16550/driver.cc serial/drivers/arm-pl011/driver.cc \
    serial/drivers/zilog-z8530/driver.cc serial/drivers/apple-s5l/driver.cc \
    serial/drivers/bfin-uart/driver.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/blk-srv.elf: $(patsubst %.cc,$(B)/obj/blk/%.o, blk/blk-srv/main.cc blk/blk-srv/partitions.cc \
    blk/blk-srv/lvm2.cc blk/blk-srv/raid.cc blk/blk-srv/crypt.cc blk/drivers/flash_parts.cc \
    blk/drivers/bus-nand/driver.cc blk/nand/nand.cc blk/nand/nand_id.cc blk/nand/nand_disk.cc \
    blk/drivers/spi-nor/driver.cc blk/nor/nor.cc blk/nor/nor_id.cc blk/drivers/probe.cc \
    blk/drivers/blk-ipc/driver.cc blk/drivers/virtio-blk/driver.cc blk/drivers/ahci/driver.cc \
    blk/drivers/nvme/driver.cc blk/drivers/apple-ans/driver.cc blk/drivers/sunxi-mmc/driver.cc \
    blk/drivers/sdhci/driver.cc blk/drivers/dw-mmc/driver.cc blk/drivers/ingenic-mmc/driver.cc \
    blk/drivers/bcm-sdhost/driver.cc blk/drivers/ingenic-nand/driver.cc blk/drivers/ciss/driver.cc \
    blk/drivers/pata/driver.cc blk/drivers/f108-ata/driver.cc $(wildcard blk/drivers/floppy/*.cc) \
    blk/scsi/scsi_core.cc blk/scsi/virtio_scsi.cc blk/scsi/esp.cc blk/scsi/nubus_esp.cc \
    blk/scsi/ncr5380.cc blk/scsi/x68k_spc.cc blk/scsi/magicst2_wd33c93.cc blk/scsi/lsi53c8xx.cc \
    blk/scsi/mptsas.cc blk/scsi/aic7xxx.cc blk/scsi/qla1040.cc blk/scsi/qla2xxx.cc) \
    $(patsubst %.cc,$(B)/obj/blk_usb/%.o, blk/drivers/usb-msc/driver.cc blk/drivers/usb-uas/driver.cc) \
    $(patsubst %.cc,$(B)/obj/usb/%.o, usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) \
    $(patsubst %.cc,$(B)/obj/firewire/%.o, firewire/core/firewire_core.cc firewire/ohci/ohci.cc) \
    $(B)/obj/sbp2/blk/drivers/sbp2/sbp2.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/loop-srv.elf: $(patsubst %.cc,$(B)/obj/blk/%.o, blk/loop-srv/main.cc blk/blk-srv/partitions.cc) \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/zram-srv.elf: $(B)/obj/zram/blk/zram-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/net-srv.elf: $(patsubst %.cc,$(B)/obj/net/%.o, $(wildcard net/net-srv/*.cc)) \
    $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/nic.cc net/drivers/probe.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc) $(patsubst %.cc,$(B)/obj/net/%.o, net/wifi/crypto.cc net/wifi/wifi.cc \
    net/drivers/ath9k/hw.cc net/drivers/ath9k/eeprom.cc net/drivers/intel-wifi/driver.cc \
    net/drivers/intel-wifi/chips.cc net/drivers/intel-wifi/fw.cc net/drivers/intel-wifi/trans_pcie.cc \
    net/drivers/intel-wifi/ipw2x00.cc net/drivers/intel-wifi/legacy_dvm.cc \
    net/drivers/intel-wifi/mvm_mld.cc net/drivers/brcmfmac/sdio.cc net/drivers/brcmfmac/sdio_chip.cc \
    net/drivers/brcmfmac/sdio_bus.cc net/drivers/brcmfmac/fullmac.cc) \
    $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/ether-ipc/driver.cc net/drivers/virtio-net/driver.cc \
    net/drivers/e1000/driver.cc net/drivers/e100/driver.cc net/drivers/pcnet32/driver.cc \
    net/drivers/rtl8111/driver.cc net/drivers/rtl8139/driver.cc net/drivers/ne2k/driver.cc \
    net/drivers/3c90x/driver.cc net/drivers/via-rhine/driver.cc net/drivers/sungem/driver.cc \
    net/drivers/sunhme/driver.cc net/drivers/tulip/driver.cc net/drivers/amic-mace/driver.cc \
    net/drivers/next-mb8795/driver.cc net/drivers/x68k-neptune/driver.cc net/drivers/intel-82596/driver.cc \
    net/drivers/davicom-dm9000/driver.cc net/drivers/ioc3-eth/driver.cc net/drivers/tg3/driver.cc) \
    $(B)/obj/net_fw/net/drivers/bnx2/driver.o $(patsubst %.cc,$(B)/obj/net_usb/%.o, \
    net/drivers/sky2/driver.cc net/drivers/atl1c/driver.cc net/drivers/ath9k/driver.cc) \
    $(B)/obj/net_fw/net/drivers/rtl8822ce/driver.o $(patsubst %.cc,$(B)/obj/net_usb/%.o, \
    net/drivers/orinoco/driver.cc net/drivers/sun8i-emac/driver.cc net/drivers/bcmgenet/driver.cc \
    net/drivers/cadence-gem/driver.cc net/drivers/brcmfmac/driver.cc net/drivers/dwmac-starfive/driver.cc \
    net/drivers/usb-ncm/driver.cc net/drivers/usb-ecm/driver.cc net/drivers/usb-rndis/driver.cc \
    net/drivers/usb-ax88179/driver.cc net/drivers/usb-smsc95xx/driver.cc net/drivers/usb-lan78xx/driver.cc \
    net/drivers/usb-mbim/driver.cc net/drivers/usb-hso/driver.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/tmpfs-srv.elf: $(B)/obj/usr/fs/tmpfs-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-srv.elf: $(patsubst %.cc,$(B)/obj/usb/%.o, usb/usb-srv/main.cc usb/usb-srv/bus.cc \
    usb/core/usb_pipe.cc usb/hcd/ohci.cc usb/hcd/uhci.cc usb/hcd/ehci.cc usb/hcd/xhci.cc usb/hcd/dwc2.cc \
    usb/hcd/dwc3.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/hello.elf: $(B)/obj/usr/tests/hello/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/sh.elf: $(U)/krnl-sh.rv $(B)/runtime.inputs
	@$(CC) -I rivr/tests/tools $(RV) $< -o $@

$(B)/libc.a: $(patsubst %.cc,$(B)/obj/libc/%.o, user/libc/crt1.cc user/libc/libc.cc user/libc/fltconv.cc \
    user/libc/stdlib_ext.cc user/libc/wchar.cc user/libc/math.cc user/libc/math_c99.cc user/libc/fenv.cc \
    user/libc/softquad.cc user/libc/scanf.cc user/libc/posix_ext.cc user/libc/calendar.cc \
    user/libc/socket.cc user/libc/posix_std.cc user/libc/pthread.cc) $(B)/obj/asm/user/libusr/context.o
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/wc.elf: $(B)/obj/usr/user/wc/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/grep.elf: $(B)/obj/usr/user/grep/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/head.elf: $(B)/obj/usr/user/head/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/hexdump.elf: $(B)/obj/usr/user/hexdump/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/hello_rivr.elf: tests/rivr/hello.rv $(B)/runtime.inputs
	@$(CC) --target x86-64-krnl -O2 $< -o $@

$(U)/httpd.elf: $(B)/obj/usr/tests/httpd/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/rshd.elf: $(B)/obj/shell/user/rshd/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/syslogd.elf: $(B)/obj/usr/user/syslogd/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/nc.elf: $(B)/obj/usr/user/nc/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/pietest.elf: $(B)/obj/pie/tests/pietest/main.o user/user_pie.ld
	@$(CC) ld -pie -T user/user_pie.ld -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter-out %.ld,$^)

$(U)/ld.so.elf: $(B)/obj/pie/user/ldso/main.o user/user_pie.ld
	@$(CC) ld -pie -T user/user_pie.ld -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter-out %.ld,$^)

$(U)/libctest.elf: $(patsubst %.cc,$(B)/obj/usr/%.o, tests/libctest/main.cc tests/libctest/jump.cc \
    tests/libctest/serve.cc tests/libctest/wide.cc) $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libcxx.a: $(patsubst %.cc,$(B)/obj/cxx/%.o, user/libcxx/new.cc user/libcxx/cxa_abi.cc \
    user/libcxx/stdexcept.cc user/libcxx/iostream.cc)
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/cxxtest.elf: $(B)/obj/cxxtest/tests/cxxtest/main.o $(B)/libcxx.a $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/smttest.elf: $(B)/obj/usr/tests/smttest/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/tasktest.elf: $(B)/obj/usr/tests/tasktest/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/filetest.elf: $(B)/obj/usr/tests/filetest/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/threadtest.elf: $(B)/obj/libc/tests/threadtest/main.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libdbg.a: $(patsubst %.cc,$(B)/obj/usr/%.o, user/libdbg/dbg.cc user/libdbg/symbols.cc)
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/debugtest.elf: $(B)/obj/usr/tests/debugtest/main.o $(B)/libdbg.a $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/polltest.elf: $(B)/obj/libc/tests/polltest/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/vmtest.elf: $(B)/obj/usr/tests/vmtest/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/dbg.elf: $(B)/obj/usr/user/dbg/main.o $(B)/libdbg.a $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2-srv.elf: $(B)/obj/usr/fs/ext2-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/fat-srv.elf: $(B)/obj/usr/fs/fat-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/iso9660-srv.elf: $(B)/obj/usr/fs/iso9660-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/udf-srv.elf: $(B)/obj/usr/fs/udf-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/squashfs-srv.elf: $(B)/obj/usr/fs/squashfs-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/btrfs-srv.elf: $(B)/obj/usr/fs/btrfs-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/reiserfs-srv.elf: $(B)/obj/usr/fs/reiserfs-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/smb-srv.elf: $(B)/obj/usr/fs/smb-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/cdda-srv.elf: $(B)/obj/usr/fs/cdda-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/p9-srv.elf: $(B)/obj/usr/fs/p9-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/nfs-srv.elf: $(B)/obj/usr/fs/nfs-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/wm-srv.elf: $(B)/obj/usr/gpu/wm-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/hfs-srv.elf: $(B)/obj/usr/fs/hfs-srv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/devmgr.elf: $(B)/obj/usr/srv/devmgr/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/hid-srv.elf: $(B)/obj/hid/hid/hid-srv/main.o $(B)/obj/hid_probe/hid/drivers/probe.o \
    $(patsubst %.cc,$(B)/obj/hid/%.o, hid/drivers/hid-ipc/driver.cc hid/drivers/ps2/driver.cc) \
    $(B)/obj/hid_i2c/hid/drivers/i2c-hid/driver.o $(B)/obj/spi/spi/apple_spi.o \
    $(patsubst %.cc,$(B)/obj/hid_i2c/%.o, hid/drivers/apple-spi-hid/driver.cc \
    hid/drivers/apple-dockchannel-hid/driver.cc) $(B)/obj/common/acpi/client/client.o \
    $(patsubst %.cc,$(B)/obj/hid/%.o, hid/drivers/ioc3-ps2/driver.cc hid/drivers/rk-gamepad/driver.cc \
    hid/drivers/gameport/driver.cc hid/drivers/virtio-input/driver.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/obj/usb_hid/usb/core/usb_hid.o \
    $(patsubst %.cc,$(B)/obj/hid/%.o, hid/core/hid_report.cc hid/core/hid_input.cc) $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/snd-srv.elf: $(patsubst %.cc,$(B)/obj/sound/%.o, snd/snd-srv/main.cc snd/snd-srv/card.cc \
    snd/snd-srv/fm.cc snd/snd-srv/midi.cc snd/snd-srv/output.cc snd/snd-srv/stream.cc snd/drivers/probe.cc \
    snd/drivers/sun50i-a64/driver.cc snd/drivers/bcm-pwm/driver.cc snd/drivers/bcm-pwm/player.cc \
    snd/drivers/bcm-hdmi/driver.cc snd/drivers/bcm-hdmi/player.cc snd/drivers/rk817/driver.cc \
    snd/drivers/apple-mca/driver.cc snd/drivers/ingenic-aic/driver.cc snd/drivers/ingenic-aic/player.cc \
    snd/drivers/ingenic-aic/codec.cc snd/drivers/ingenic-aic/aic.cc snd/drivers/hda/driver.cc \
    snd/drivers/ac97/driver.cc snd/drivers/virtio-snd/driver.cc snd/drivers/sgi-rad1/driver.cc) \
    $(B)/obj/sound_usb/snd/drivers/usb-audio/driver.o $(patsubst %.cc,$(B)/obj/sound/%.o, \
    snd/drivers/sb16/driver.cc snd/drivers/gus/driver.cc snd/drivers/opl3/driver.cc \
    snd/drivers/mpu401/driver.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, usb/core/usb_client.cc \
    usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bt-srv.elf: $(B)/obj/bt_usb/bt/bt-srv/main.o $(patsubst %.cc,$(B)/obj/bt/%.o, bt/core/hci.cc \
    bt/core/l2cap.cc) $(B)/obj/bt_smp/bt/core/smp.o $(patsubst %.cc,$(B)/obj/bt/%.o, bt/core/sdp.cc \
    bt/core/gatt.cc) $(patsubst %.cc,$(B)/obj/common/%.o, bt/profiles/hid.cc bt/profiles/sbc.cc \
    bt/profiles/aptx.cc bt/profiles/a2dp.cc bt/drivers/btmtk.cc) $(B)/obj/bt_usb/bt/drivers/usb_hci.o \
    $(B)/obj/common/bt/drivers/uart_hci.o $(patsubst %.cc,$(B)/obj/usb/%.o, usb/core/usb_client.cc \
    usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/uvc-srv.elf: $(B)/obj/bt_usb/usb/uvc-srv/main.o $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-serial-srv.elf: $(patsubst %.cc,$(B)/obj/serial_usb/%.o, serial/usb-serial-srv/main.cc \
    serial/drivers/usb-serial/usb_serial.cc serial/drivers/usb-serial/chips.cc) \
    $(patsubst %.cc,$(B)/obj/usb/%.o, usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/i2c-srv.elf: $(B)/obj/i2c_srv/i2c/i2c-srv/main.o $(patsubst %.cc,$(B)/obj/i2c_host/%.o, \
    i2c/busses/smbus_host.cc i2c/busses/i801.cc i2c/busses/piix4.cc i2c/busses/ali15x3.cc \
    i2c/busses/probe.cc i2c/busses/bcm_bsc.cc i2c/busses/sunxi_twi.cc i2c/busses/apple_i2c.cc \
    i2c/busses/bfin_twi.cc i2c/busses/ec_smbus.cc i2c/busses/acpi_ec.cc) \
    $(B)/obj/common/acpi/client/client.o $(patsubst %.cc,$(B)/obj/i2c/%.o, i2c/sensors/chips.cc \
    i2c/sensors/spd.cc i2c/clocks/clocks.cc) $(B)/obj/i2c_host/i2c/busses/dw_i2c.o \
    $(patsubst %.cc,$(B)/obj/i2c/%.o, i2c/core/core.cc i2c/core/algo_bit.cc i2c/core/clock.cc) \
    $(B)/obj/hwmon/hwmon/core/hwmon.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/librivr.a: $(patsubst %.cc,$(B)/obj/jit/%.o, $(CORE) rivr/comp/compile.cc)
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/gpu-srv.elf: $(B)/obj/gpu_main/gpu/gpu-srv/main.o $(patsubst %.cc,$(B)/obj/pipe/%.o, \
    gpu/gpu-srv/pipe_srv.cc gpu/gpu-srv/sw_backend.cc gpu/gpu-srv/draw2d.cc gpu/gpu-srv/draw2d_fs.cc) \
    $(patsubst %.cc,$(B)/obj/pipe_i2c/%.o, gpu/gpu-srv/drm_cs.cc gpu/gpu-srv/drm_ctl.cc) \
    $(patsubst %.cc,$(B)/obj/pipe/%.o, $(wildcard gpu/video/*.cc)) $(B)/obj/gpu_probe/gpu/drivers/probe.o \
    $(B)/obj/gpu/gpu/drivers/boot-fb/driver.o $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, \
    gpu/drivers/hp-visfx/driver.cc gpu/drivers/hp-visfx/visfx_mem.cc gpu/drivers/hp-visfx/visfx_2d.cc \
    gpu/drivers/hp-visfx/visfx_3d.cc gpu/drivers/hp-visfx/visfx_display.cc \
    gpu/drivers/matrox-mga/driver.cc gpu/drivers/matrox-mga/mga_display.cc \
    gpu/drivers/matrox-mga/mga_pll.cc gpu/drivers/matrox-mga/mga_server.cc \
    gpu/drivers/matrox-mga/mga_2d.cc gpu/drivers/matrox-mga/mga_3d.cc \
    gpu/drivers/matrox-mga/mga_tvp3026.cc gpu/drivers/3dfx-voodoo/driver.cc \
    gpu/drivers/3dfx-voodoo/voodoo_display.cc gpu/drivers/3dfx-voodoo/voodoo_2d.cc \
    gpu/drivers/3dfx-voodoo/voodoo_3d.cc gpu/drivers/3dfx-voodoo/voodoo_tiles.cc \
    gpu/drivers/3dfx-voodoo/sst_init.cc gpu/drivers/3dfx-voodoo/sst_display.cc \
    gpu/drivers/3dfx-voodoo/sst_2d.cc gpu/drivers/3dfx-voodoo/sst_3d.cc gpu/drivers/s3-savage/driver.cc \
    gpu/drivers/s3-savage/savage_display.cc gpu/drivers/s3-savage/savage_2d.cc \
    gpu/drivers/s3-savage/savage_3d.cc gpu/drivers/matrox-parhelia/driver.cc \
    gpu/drivers/matrox-parhelia/parhelia_display.cc gpu/drivers/matrox-parhelia/parhelia_2d.cc \
    gpu/drivers/matrox-parhelia/parhelia_3d.cc gpu/drivers/matrox-parhelia/parhelia_shader.cc \
    gpu/drivers/matrox-m9x/driver.cc gpu/drivers/matrox-m9x/m9x_display.cc \
    gpu/drivers/matrox-m9x/m9x_2d.cc gpu/drivers/matrox-m9x/m9x_3d.cc gpu/drivers/matrox-m9x/m9x_shader.cc \
    gpu/drivers/via-chrome9/driver.cc gpu/drivers/via-chrome9/chrome9_display.cc \
    gpu/drivers/via-chrome9/chrome9_2d.cc gpu/drivers/via-chrome9/chrome9_3d.cc \
    gpu/drivers/via-chrome9/chrome9_shader.cc gpu/drivers/number9-i128/driver.cc \
    gpu/drivers/number9-i128/i128_display.cc gpu/drivers/number9-i128/i128_2d.cc \
    gpu/drivers/number9-i128/i128_3d.cc gpu/drivers/powervr-kyro/driver.cc \
    gpu/drivers/powervr-kyro/kyro_display.cc gpu/drivers/powervr-kyro/kyro_3d.cc \
    gpu/drivers/powervr-kyro/kyro_render.cc gpu/drivers/powervr-kyro/kyro_ucode.cc \
    gpu/drivers/3dlabs-wildcat/driver.cc gpu/drivers/3dlabs-wildcat/wildcat_hw.cc \
    gpu/drivers/3dlabs-wildcat/wildcat_engine.cc gpu/drivers/3dlabs-wildcat/wildcat_os.cc \
    gpu/drivers/3dlabs-wildcat/wildcat_3d.cc gpu/drivers/nv-riva/driver.cc \
    gpu/drivers/nv-riva/riva_display.cc gpu/drivers/nv-riva/riva_3d.cc gpu/drivers/nv-riva/riva_celsius.cc \
    gpu/drivers/nv-riva/riva_kelvin.cc gpu/drivers/nv-riva/riva_tile.cc gpu/drivers/nv-riva/riva_nv3.cc \
    gpu/drivers/nv-riva/riva_nv3_3d.cc gpu/drivers/nv-curie/driver.cc gpu/drivers/nv-curie/display.cc \
    gpu/drivers/nv-curie/grctx.cc gpu/drivers/nv-curie/pipe.cc) \
    $(B)/obj/gpu/gpu/drivers/3dlabs-common/glint.o $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, \
    gpu/drivers/3dlabs-permedia/driver.cc gpu/drivers/3dlabs-permedia/pm_display.cc \
    gpu/drivers/3dlabs-permedia/pm_2d.cc gpu/drivers/3dlabs-permedia/pm_3d.cc \
    gpu/drivers/3dlabs-glint/driver.cc gpu/drivers/3dlabs-glint/gl_display.cc \
    gpu/drivers/3dlabs-glint/gl_2d.cc gpu/drivers/3dlabs-glint/gl_3d.cc gpu/drivers/s3-virge/driver.cc \
    gpu/drivers/s3-virge/virge_display.cc gpu/drivers/s3-virge/virge_2d.cc \
    gpu/drivers/s3-virge/virge_3d.cc gpu/drivers/s3-trio64/driver.cc \
    gpu/drivers/s3-trio64/trio64_display.cc gpu/drivers/s3-trio64/trio64_2d.cc \
    gpu/drivers/ati-mach32/driver.cc gpu/drivers/ati-mach32/mach32_display.cc \
    gpu/drivers/ati-mach32/mach32_2d.cc gpu/drivers/xgi-volari/driver.cc \
    gpu/drivers/xgi-volari/volari_3d.cc gpu/drivers/ati-mach64/driver.cc \
    gpu/drivers/ati-mach64/mach64_display.cc gpu/drivers/ati-mach64/mach64_2d.cc \
    gpu/drivers/ati-mach64/mach64_3d.cc gpu/drivers/via-unichrome/driver.cc \
    gpu/drivers/via-unichrome/unichrome_display.cc gpu/drivers/via-unichrome/unichrome_2d.cc \
    gpu/drivers/via-unichrome/unichrome_3d.cc gpu/drivers/ati-rage128/driver.cc \
    gpu/drivers/ati-rage128/r128_display.cc gpu/drivers/ati-rage128/r128_2d.cc \
    gpu/drivers/ati-rage128/r128_3d.cc gpu/drivers/intel-i810/driver.cc \
    gpu/drivers/intel-i810/i810_display.cc gpu/drivers/intel-i810/i810_2d.cc \
    gpu/drivers/intel-i810/i810_3d.cc gpu/drivers/intel-i810/i810_tiles.cc \
    gpu/drivers/intel-i740/driver.cc gpu/drivers/intel-i740/i740_display.cc \
    gpu/drivers/intel-i740/i740_2d.cc gpu/drivers/intel-i740/i740_3d.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, \
    gpu/drivers/dec-tga/driver.cc gpu/drivers/dec-tga/tga_display.cc gpu/drivers/dec-tga/tga_2d.cc \
    gpu/drivers/dec-tga/tga_3d.cc) $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/ati-radeon/driver.cc \
    gpu/drivers/ati-radeon/radeon_display.cc gpu/drivers/ati-radeon/radeon_2d.cc \
    gpu/drivers/ati-radeon/radeon_3d.cc gpu/drivers/ati-radeon/r200_3d.cc \
    gpu/drivers/rendition-verite/driver.cc gpu/drivers/rendition-verite/verite_display.cc \
    gpu/drivers/rendition-verite/verite_2d.cc gpu/drivers/rendition-verite/verite_3d.cc \
    gpu/drivers/nv-nv1/driver.cc gpu/drivers/nv-nv1/nv1_display.cc gpu/drivers/nv-nv1/nv1_2d.cc \
    gpu/drivers/nv-nv1/nv1_3d.cc gpu/drivers/amd-r300/driver.cc gpu/drivers/amd-r300/r300_display.cc \
    gpu/drivers/amd-r300/r300_2d.cc gpu/drivers/amd-r300/r300_3d.cc gpu/drivers/amd-r300/r300_us.cc \
    gpu/drivers/amd-r300/r300_pvs.cc gpu/drivers/amd-r300/r300_fs.cc gpu/drivers/amd-r300/r300_draw.cc \
    gpu/drivers/amd-r300/r300_tcl.cc gpu/drivers/amd-juniper/driver.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, \
    gpu/drivers/amd-r600/driver.cc gpu/drivers/amd-r600/r600_display.cc gpu/drivers/amd-r600/r600_2d.cc \
    gpu/drivers/amd-r600/cp.cc gpu/drivers/amd-r600/engine.cc gpu/drivers/amd-r600/fixed.cc \
    gpu/drivers/amd-r600/pipe.cc gpu/drivers/amd-r600/compile.cc gpu/drivers/amd-r600/prog.cc \
    gpu/drivers/amd-r600/query.cc gpu/drivers/amd-r600/msaa.cc) $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, \
    gpu/drivers/amd-rdna/driver.cc gpu/drivers/amd-rdna/rdna_vcn.cc \
    gpu/drivers/amd-rdna/rdna_vcn_packets.cc gpu/drivers/amd-rdna/rdna_enc_packets.cc \
    gpu/drivers/amd-rdna/rdna_av1.cc gpu/drivers/amd-rdna/rdna_av1_cdf.cc \
    gpu/drivers/amd-rdna/rdna_hevc.cc gpu/drivers/amd-rdna/rdna_jpeg.cc \
    gpu/drivers/amd-rdna/rdna_device.cc gpu/drivers/amd-rdna/rdna_gart.cc gpu/drivers/amd-rdna/rdna_cg.cc \
    gpu/drivers/amd-rdna/rdna_queue.cc gpu/drivers/amd-rdna/rdna_fw.cc gpu/drivers/amd-rdna/rdna_pipe.cc \
    gpu/drivers/amd-rdna/rdna_pipe3d.cc gpu/drivers/amd-rdna/rdna_pipe3d_draw.cc \
    gpu/drivers/amd-rdna/rdna_gfx_ring.cc gpu/drivers/amd-rdna/rdna_graphics_cg.cc \
    gpu/drivers/amd-rdna/rdna_format.cc gpu/drivers/amd-rdna/rdna_draw.cc \
    gpu/drivers/amd-rdna/rdna_raster.cc gpu/drivers/amd-rdna/rdna_discovery.cc \
    gpu/drivers/amd-rdna/rdna_gfx11.cc gpu/drivers/amd-rdna/rdna_smu.cc gpu/drivers/amd-rdna/rdna_dcn.cc \
    gpu/drivers/amd-rdna/renoir_sdma.cc gpu/drivers/amd-rdna/renoir_cp.cc gpu/drivers/amd-gcn/driver.cc \
    gpu/drivers/amd-gcn/renoir_draw.cc gpu/drivers/amd-gcn/gcn_display.cc gpu/drivers/amd-gcn/gcn_2d.cc \
    gpu/drivers/amd-gcn/gcn_3d.cc gpu/drivers/amd-gcn/gcn_cg.cc gpu/drivers/amd-gcn/gcn_cg_isel.cc \
    gpu/drivers/amd-gcn/gcn_cg_ra_enc.cc gpu/drivers/amd-gcn/gcn_pipe.cc \
    gpu/drivers/amd-gcn/gcn_pipe_state.cc gpu/drivers/amd-gcn/gcn_pipe_draw.cc \
    gpu/drivers/amd-gcn/gcn_pipe_blit.cc gpu/drivers/amd-gcn/gcn_gart.cc gpu/drivers/amd-gcn/gcn_tiling.cc \
    gpu/drivers/amd-gcn/gcn_ring.cc gpu/drivers/amd-gcn/gcn_video.cc) \
    $(B)/obj/gpu/gpu/drivers/common/mode.o $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, \
    gpu/drivers/sis-common/sis.cc gpu/drivers/sis-300/driver.cc gpu/drivers/sis-300/sis300_state.cc \
    gpu/drivers/sis-300/sis300_display.cc gpu/drivers/sis-300/sis300_2d.cc \
    gpu/drivers/sis-300/sis300_3d.cc gpu/drivers/sis-300/sis6326_3d.cc gpu/drivers/sis-315/driver.cc \
    gpu/drivers/sis-315/sis315_3d.cc gpu/drivers/trident-3dimage/driver.cc \
    gpu/drivers/trident-3dimage/trident_display.cc gpu/drivers/trident-3dimage/trident_2d.cc \
    gpu/drivers/trident-3dimage/trident_setup.cc gpu/drivers/trident-3dimage/trident_3d.cc \
    gpu/drivers/cirrus-laguna/driver.cc gpu/drivers/cirrus-laguna/laguna_display.cc \
    gpu/drivers/cirrus-laguna/laguna_2d.cc gpu/drivers/cirrus-laguna/laguna_tex.cc \
    gpu/drivers/cirrus-laguna/laguna_3d.cc gpu/drivers/smi-lynx3d/driver.cc \
    gpu/drivers/smi-lynx3d/lynx3d_display.cc gpu/drivers/smi-lynx3d/lynx3d_2d.cc \
    gpu/drivers/smi-lynx3d/lynx3d_3d.cc gpu/drivers/powervr-pcx/driver.cc \
    gpu/drivers/powervr-pcx/pcx_hw.cc gpu/drivers/powervr-pcx/pcx_render.cc \
    gpu/drivers/powervr-pcx/pcx_scene.cc gpu/drivers/powervr-pcx/pcx_tsp.cc \
    gpu/drivers/powervr-pcx/pcx_tex.cc gpu/drivers/powervr-pcx/pcx_texfmt.cc \
    gpu/drivers/powervr-pcx/pcx_tables.cc gpu/drivers/powervr-pcx/pcx_3d.cc) \
    $(B)/obj/gpu/gpu/drivers/common/agp.o $(B)/obj/tnl/gpu/drivers/common/tnl.o \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/nv-common/bios.cc gpu/drivers/nv-common/init.cc \
    gpu/drivers/nv-common/pll.cc gpu/drivers/nv-common/ddc.cc gpu/drivers/nv-common/disp.cc \
    gpu/drivers/nv-common/vm_gf100.cc gpu/drivers/nv-common/gr_gf100.cc gpu/drivers/nv-common/dpaux.cc \
    gpu/drivers/nv-common/disp_gf119.cc gpu/drivers/nv-common/disp_gf119_dp.cc \
    gpu/drivers/nv-common/nvdec.cc $(wildcard gpu/drivers/nv-common/vp/*.cc) \
    gpu/drivers/nv-common/fp/compile.cc gpu/drivers/nv-fermi/driver.cc gpu/drivers/nv-fermi/vm.cc \
    gpu/drivers/nv-fermi/fifo.cc gpu/drivers/nv-fermi/gr.cc gpu/drivers/nv-fermi/accel.cc \
    gpu/drivers/nv-fermi/lost.cc gpu/drivers/nv-fermi/pipe.cc gpu/drivers/nv-fermi/compute.cc \
    gpu/drivers/nv-fermi/prog.cc gpu/drivers/nv-fermi/sm20.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, \
    gpu/drivers/nv-fermi/cg/isel.cc gpu/drivers/nv-fermi/cg/ra.cc gpu/drivers/nv-fermi/cg/emit.cc) \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/nv-kepler/driver.cc gpu/drivers/nv-kepler/vm.cc \
    gpu/drivers/nv-kepler/fifo.cc gpu/drivers/nv-kepler/ce.cc gpu/drivers/nv-kepler/gr.cc \
    gpu/drivers/nv-kepler/grfw.cc gpu/drivers/nv-kepler/grload.cc gpu/drivers/nv-kepler/prog.cc \
    gpu/drivers/nv-kepler/pipe.cc gpu/drivers/nv-kepler/compute.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, \
    gpu/drivers/nv-kepler/cg/kep_cg.cc gpu/drivers/nv-kepler/cg/sm35.cc) \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/nv-maxwell/driver.cc gpu/drivers/nv-maxwell/vm.cc \
    gpu/drivers/nv-maxwell/fifo.cc gpu/drivers/nv-maxwell/ce.cc gpu/drivers/nv-maxwell/gr.cc \
    gpu/drivers/nv-maxwell/grfw.cc gpu/drivers/nv-maxwell/grload.cc gpu/drivers/nv-maxwell/prog.cc \
    gpu/drivers/nv-maxwell/pipe.cc gpu/drivers/nv-maxwell/compute.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, \
    gpu/drivers/nv-maxwell/cg/max_cg.cc gpu/drivers/nv-maxwell/cg/sm50.cc) \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/nv-turing/driver.cc gpu/drivers/nv-turing/vm.cc \
    gpu/drivers/nv-turing/fifo.cc gpu/drivers/nv-turing/ce.cc gpu/drivers/nv-turing/gr.cc \
    gpu/drivers/nv-turing/grfw.cc gpu/drivers/nv-turing/grload.cc gpu/drivers/nv-turing/gsp.cc \
    gpu/drivers/nv-turing/prog.cc gpu/drivers/nv-turing/pipe.cc gpu/drivers/nv-turing/compute.cc) \
    $(patsubst %.cc,$(B)/obj/gpu/%.o, gpu/drivers/nv-turing/cg/tur_cg.cc gpu/drivers/nv-turing/cg/sm75.cc) \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/nv-tesla/driver.cc gpu/drivers/nv-tesla/vm.cc \
    gpu/drivers/nv-tesla/fifo.cc gpu/drivers/nv-tesla/gr.cc gpu/drivers/nv-tesla/grctx.cc \
    gpu/drivers/nv-tesla/grctx_gene.cc gpu/drivers/nv-tesla/accel.cc gpu/drivers/nv-tesla/accel3d.cc \
    gpu/drivers/nv-tesla/pipe.cc gpu/drivers/nv-tesla/pipe_state.cc gpu/drivers/nv-tesla/pipe_blit.cc \
    gpu/drivers/nv-tesla/compute.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, \
    $(wildcard gpu/drivers/nv-tesla/cg/*.cc) gpu/drivers/intel-xe/driver.cc gpu/drivers/intel-xe/uncore.cc \
    gpu/drivers/intel-xe/mem.cc gpu/drivers/intel-xe/sriov.cc gpu/drivers/intel-xe/guc.cc \
    gpu/drivers/intel-xe/mtl.cc gpu/drivers/intel-xe/disp_core.cc gpu/drivers/intel-xe/disp14.cc \
    gpu/drivers/intel-xe/cx0.cc gpu/drivers/intel-xe/tc14.cc gpu/drivers/intel-xe/dpll.cc \
    gpu/drivers/intel-xe/ddi.cc gpu/drivers/intel-xe/modeset.cc gpu/drivers/intel-xe/display.cc \
    gpu/drivers/intel-xe/display_fw.cc gpu/drivers/intel-xe/platform.cc gpu/drivers/intel-xe/engine.cc \
    gpu/drivers/intel-xe/blt.cc gpu/drivers/intel-xe/tiles.cc gpu/drivers/intel-xe/rcs.cc \
    gpu/drivers/intel-xe/video_decode.cc gpu/drivers/intel-xe/render_gen.cc \
    gpu/drivers/intel-xe/render_state.cc gpu/drivers/intel-xe/render_depth.cc \
    gpu/drivers/intel-xe/render_compute.cc gpu/drivers/intel-xe/render_state125.cc \
    gpu/drivers/intel-xe/render_depth125.cc gpu/drivers/intel-xe/render_compute125.cc \
    gpu/drivers/intel-xe/render_state200.cc gpu/drivers/intel-xe/render_depth200.cc \
    gpu/drivers/intel-xe/render_compute200.cc gpu/drivers/intel-xe/layout.cc \
    gpu/drivers/intel-common/render.cc gpu/drivers/intel-common/render_rect.cc \
    gpu/drivers/intel-common/render_shadow.cc gpu/drivers/intel-common/render_native.cc \
    gpu/drivers/intel-common/render_hiz.cc gpu/drivers/intel-common/render_ms.cc \
    gpu/drivers/intel-common/render_pipe.cc gpu/drivers/intel-common/render_index.cc \
    gpu/drivers/intel-common/render_query.cc gpu/drivers/intel-common/render_fmt.cc \
    gpu/drivers/intel-xe/eu/gen.cc gpu/drivers/intel-xe/eu/encode.cc gpu/drivers/intel-xe/eu/flow.cc \
    gpu/drivers/intel-xe/eu/msg.cc gpu/drivers/intel-xe/eu/swsb.cc gpu/drivers/intel-xe/eu/isel.cc \
    gpu/drivers/intel-xe/eu/fp64.cc gpu/drivers/intel-xe/eu/stage.cc gpu/drivers/intel-xe/eu/geom.cc \
    gpu/drivers/intel-xe/eu/geom60.cc gpu/drivers/intel-xe/eu/tess.cc gpu/drivers/intel-xe/eu/tess75.cc \
    gpu/drivers/intel-xe/eu/compute.cc gpu/drivers/intel-xe/eu/compute60.cc gpu/drivers/intel-xe/eu/opt.cc \
    gpu/drivers/intel-xe/eu/sched.cc gpu/drivers/intel-xe/eu/ra.cc gpu/drivers/intel-xe/eu/spill.cc \
    gpu/drivers/intel-xe/eu/legalize.cc gpu/drivers/intel-xe/eu/cg.cc) \
    $(patsubst %.cc,$(B)/obj/gen6_i2c/%.o, gpu/drivers/intel-gen6/driver.cc \
    gpu/drivers/intel-gen6/avc_packets.cc gpu/drivers/intel-gen6/avc_pak.cc \
    gpu/drivers/intel-gen6/video_decode.cc gpu/drivers/intel-gen6/video_encode.cc) \
    $(B)/obj/gen6/gpu/drivers/intel-common/video_present.o $(patsubst %.cc,$(B)/obj/gen6_i2c/%.o, \
    gpu/drivers/intel-gen6/gt.cc gpu/drivers/intel-gen6/irq.cc gpu/drivers/intel-gen6/gtt.cc \
    gpu/drivers/intel-gen6/ring.cc gpu/drivers/intel-gen6/blt.cc gpu/drivers/intel-gen6/rcs.cc \
    gpu/drivers/intel-gen6/display.cc gpu/drivers/intel-gen6/outputs.cc gpu/drivers/intel-gen6/modeset.cc \
    gpu/drivers/intel-gen6/modeset_hsw.cc gpu/drivers/intel-gen6/iclk.cc gpu/drivers/intel-gen6/tiles.cc \
    gpu/drivers/intel-gen6/crc.cc gpu/drivers/intel-gen6/render_gen.cc \
    gpu/drivers/intel-gen6/render_state.cc gpu/drivers/intel-gen6/render_state60.cc \
    gpu/drivers/intel-gen6/render_state70.cc gpu/drivers/intel-gen6/render_compute.cc \
    gpu/drivers/intel-gen6/render_compute60.cc gpu/drivers/intel-gen6/render_compute70.cc \
    gpu/drivers/intel-gen6/layout.cc gpu/drivers/intel-gen6/watermark.cc) \
    $(patsubst %.cc,$(B)/obj/gen6/%.o, gpu/drivers/intel-common/render.cc \
    gpu/drivers/intel-common/render_rect.cc gpu/drivers/intel-common/render_shadow.cc \
    gpu/drivers/intel-common/render_native.cc gpu/drivers/intel-common/render_hiz.cc \
    gpu/drivers/intel-common/render_ms.cc gpu/drivers/intel-common/render_pipe.cc \
    gpu/drivers/intel-common/render_index.cc gpu/drivers/intel-common/render_query.cc \
    gpu/drivers/intel-common/render_fmt.cc) $(B)/obj/gpu/gpu/drivers/intel-common/io.o \
    $(patsubst %.cc,$(B)/obj/gen8_i2c/%.o, gpu/drivers/intel-gen8/driver.cc gpu/drivers/intel-gen8/vcs.cc \
    gpu/drivers/intel-gen8/avc_packets.cc gpu/drivers/intel-gen8/avc_pak.cc \
    gpu/drivers/intel-gen8/video_decode.cc gpu/drivers/intel-gen8/video_encode.cc \
    gpu/drivers/intel-common/video_present.cc gpu/drivers/intel-gen8/uncore.cc \
    gpu/drivers/intel-gen8/topology.cc gpu/drivers/intel-gen8/gtt.cc gpu/drivers/intel-gen8/ppgtt.cc \
    gpu/drivers/intel-gen8/lrc.cc gpu/drivers/intel-gen8/engine.cc gpu/drivers/intel-gen8/blt.cc \
    gpu/drivers/intel-gen8/display.cc gpu/drivers/intel-gen8/display_ddi.cc \
    gpu/drivers/intel-gen8/display_skl.cc gpu/drivers/intel-gen8/display_icl.cc \
    gpu/drivers/intel-gen8/display_chv.cc gpu/drivers/intel-gen8/dpio_chv.cc gpu/drivers/intel-gen8/pll.cc \
    gpu/drivers/intel-gen8/layout.cc gpu/drivers/intel-gen8/rcs.cc gpu/drivers/intel-gen8/render_state.cc \
    gpu/drivers/intel-gen8/render_depth.cc gpu/drivers/intel-gen8/render_compute.cc \
    gpu/drivers/intel-common/render.cc gpu/drivers/intel-common/render_rect.cc \
    gpu/drivers/intel-common/render_shadow.cc gpu/drivers/intel-common/render_native.cc \
    gpu/drivers/intel-common/render_hiz.cc gpu/drivers/intel-common/render_ms.cc \
    gpu/drivers/intel-common/render_pipe.cc gpu/drivers/intel-common/render_index.cc \
    gpu/drivers/intel-common/render_query.cc gpu/drivers/intel-common/render_fmt.cc) \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/intel-i915/driver.cc \
    gpu/drivers/intel-i915/i915_display.cc gpu/drivers/intel-i915/i915_2d.cc \
    gpu/drivers/intel-i915/i915_3d.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, gpu/drivers/pvr-sgx/sgx.cc \
    gpu/drivers/pvr-sgx/core.cc gpu/drivers/pvr-sgx/usse.cc gpu/drivers/pvr-sgx/usse_frag.cc \
    gpu/drivers/pvr-sgx/frame.cc gpu/drivers/pvr-sgx/pipe.cc gpu/drivers/pvr-sgx/pipe_geom.cc \
    gpu/drivers/pvr-sgx/pipe_ops.cc gpu/drivers/pvr-sgx/ring_host.cc) \
    $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, gpu/drivers/intel-poulsbo/driver.cc \
    gpu/drivers/intel-poulsbo/poulsbo_display.cc gpu/drivers/intel-poulsbo/poulsbo_2d.cc \
    gpu/drivers/intel-i965/driver.cc gpu/drivers/intel-i965/i965_display.cc \
    gpu/drivers/intel-i965/i965_2d.cc gpu/drivers/intel-i965/i965_eu.cc gpu/drivers/intel-i965/i965_3d.cc) \
    $(patsubst %.cc,$(B)/obj/gpu/%.o, gpu/drivers/virtio-gpu/driver.cc \
    gpu/drivers/virtio-gpu/virgl_hooks.cc gpu/drivers/virtio-gpu/scanout_2d.cc \
    gpu/drivers/virtio-gpu/virgl_tgsi.cc gpu/drivers/virtio-gpu/virgl_pipe.cc \
    gpu/drivers/virtio-gpu/venus.cc gpu/drivers/vmware-svga/driver.cc gpu/drivers/vmware-svga/gb.cc \
    gpu/drivers/vmware-svga/cmdbuf.cc gpu/drivers/vmware-svga/mem.cc gpu/drivers/vmware-svga/display.cc \
    gpu/drivers/vmware-svga/sm4.cc gpu/drivers/vmware-svga/expand.cc gpu/drivers/vmware-svga/pipe.cc \
    gpu/drivers/vmware-svga/query.cc) $(patsubst %.cc,$(B)/obj/gpu_i2c/%.o, \
    gpu/drivers/aspeed-ast/driver.cc gpu/drivers/aspeed-ast/ast_display.cc \
    gpu/drivers/aspeed-ast/ast_2d.cc) $(patsubst %.cc,$(B)/obj/gpu/%.o, gpu/drivers/qemu-qxl/driver.cc \
    gpu/drivers/qemu-qxl/qxl_display.cc gpu/drivers/qemu-qxl/qxl_2d.cc gpu/drivers/cirrus-gd5446/driver.cc \
    gpu/drivers/cirrus-gd5446/cirrus_display.cc gpu/drivers/cirrus-gd5446/cirrus_2d.cc \
    gpu/drivers/bochs-vbe/driver.cc) $(patsubst %.cc,$(B)/obj/shader/%.o, gpu/core/shader/arb.cc \
    gpu/core/shader/ir.cc gpu/core/shader/webs.cc gpu/core/shader/fragtest.cc gpu/core/shader/doubles.cc \
    gpu/core/shader/interp.cc gpu/core/shader/jit.cc) $(B)/obj/pipe/gpu/core/pipe.o \
    $(patsubst %.cc,$(B)/obj/shader/%.o, gpu/core/util/sw_pipe.cc gpu/core/util/sw_pipe_geom.cc \
    gpu/core/util/sw_pipe_rast.cc gpu/core/util/sw_pipe_rast_jit.cc gpu/core/util/sw_pipe_blit.cc \
    gpu/core/util/sw_pipe_fixed.cc gpu/core/util/sw_tess.cc gpu/core/util/sw_tex.cc gpu/core/util/sw_2d.cc \
    gpu/core/util/sw_2d_jit.cc gpu/core/util/sw_compute.cc) $(patsubst %.cc,$(B)/obj/pipe/%.o, \
    gpu/core/ir/opt.cc gpu/core/ir/lower_ff.cc gpu/core/ir/parse_spirv.cc gpu/core/ir/emit_tgsi.cc \
    gpu/core/util/sw_tnl.cc gpu/core/util/prim_aa.cc gpu/core/util/line_vs.cc \
    gpu/core/util/fallback_geom.cc) $(patsubst %.cc,$(B)/obj/i2c/%.o, i2c/core/core.cc \
    i2c/core/algo_bit.cc i2c/core/clock.cc) $(B)/librivr.a $(B)/libcxx.a $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/term.elf: $(B)/obj/shell/user/term/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libGL.a: $(patsubst %.cc,$(B)/obj/gpu/%.o, gpu/gl/gl_ctx.cc gpu/gl/gl_state.cc gpu/gl/gl_tex.cc \
    gpu/gl/gl_draw.cc gpu/gl/gl_drm.cc gpu/gl/gl_fbo.cc gpu/gl/gl_glsl.cc gpu/gl/gl_glsl_pipe.cc \
    gpu/gl/gl_ff_src.cc gpu/gl/gl_glsl_draw.cc gpu/gl/gl_glsl_api.cc gpu/gl/gl_variants.cc \
    gpu/gl/gl_pixels.cc gpu/gl/gl_eval.cc gpu/gl/gl_select.cc gpu/gl/gl_compress.cc gpu/gl/gl_vao.cc \
    gpu/gl/gl_ext.cc gpu/gl/gl_sampler.cc gpu/gl/gl_multisample.cc gpu/gl/gl_integer.cc gpu/gl/gl_xfb.cc \
    gpu/gl/gl_ubo.cc gpu/gl/gl_storage.cc gpu/gl/gl_tess.cc gpu/gl/gl_subroutine.cc gpu/gl/gl_debug.cc \
    gpu/gl/gl_robust.cc gpu/gl/gl_texbuf.cc gpu/gl/gl_core.cc gpu/gl/gl_sync.cc gpu/gl/gl_blend.cc \
    gpu/gl/gl_arb.cc gpu/gl/gl_ifmt.cc gpu/gl/gl_sso.cc gpu/gl/gl_bind.cc gpu/gl/gl_dsa.cc \
    gpu/gl/gl_viewport.cc gpu/gl/gl_resource.cc gpu/gl/gl_image.cc gpu/gl/gl_fixed.cc) \
    $(patsubst %.cc,$(B)/obj/pipe/%.o, gpu/core/util/bc.cc gpu/core/pipe.cc) $(B)/obj/gpu/gpu/gl/gl_glut.o \
    $(patsubst %.cc,$(B)/obj/pipe/%.o, gpu/core/util/sw_tnl.cc gpu/core/shader/glsl/binary.cc \
    gpu/core/shader/glsl/builtins.cc gpu/core/shader/glsl/decimal.cc gpu/core/shader/glsl/eval.cc \
    gpu/core/shader/glsl/join.cc gpu/core/shader/glsl/link.cc gpu/core/shader/glsl/lower.cc \
    gpu/core/shader/glsl/lower_ops.cc gpu/core/shader/glsl/lower_expr.cc gpu/core/shader/glsl/opt.cc \
    gpu/core/shader/glsl/parse.cc gpu/core/shader/glsl/parse_expr.cc gpu/core/shader/glsl/parse_type.cc \
    gpu/core/shader/glsl/pp.cc gpu/core/shader/glsl/spirv.cc gpu/core/shader/glsl/util.cc) \
    $(patsubst %.cc,$(B)/obj/shader/%.o, gpu/core/shader/spirv.cc gpu/core/shader/ir.cc) \
    $(B)/obj/interp/gpu/core/shader/interp.o $(patsubst %.cc,$(B)/obj/shader/%.o, gpu/core/shader/jit.cc \
    gpu/core/shader/arb.cc) $(B)/obj/gpu/gpu/gl/gl_krnl_vp.o
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/tri3d.elf: $(B)/obj/libc/tests/tri3d/main.o $(B)/libGL.a $(B)/librivr.a $(B)/libcxx.a $(B)/libc.a \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/gldemo.elf: $(B)/obj/gpu/tests/gldemo/main.o $(B)/libGL.a $(B)/librivr.a $(B)/libcxx.a $(B)/libc.a \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/glgears.elf: $(B)/obj/libc/user/glgears/main.o $(B)/libGL.a $(B)/librivr.a $(B)/libcxx.a $(B)/libc.a \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libvk.a: $(patsubst %.cc,$(B)/obj/gpu/%.o, $(wildcard gpu/vk/*.cc)) \
    $(patsubst %.cc,$(B)/obj/shader/%.o, gpu/core/shader/spirv.cc gpu/core/shader/ir.cc) \
    $(B)/obj/pipe/gpu/core/util/sw_tnl.o
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/vkdemo.elf: $(B)/obj/vkdemo/tests/vkdemo/main.o $(B)/libvk.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/intel-temp-drv.elf: $(patsubst %.cc,$(B)/obj/hwmon/%.o, hwmon/drivers/intel-temp/main.cc \
    hwmon/cpu/intel_temp.cc hwmon/cpu/provider.cc hwmon/core/hwmon.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/amd-temp-drv.elf: $(patsubst %.cc,$(B)/obj/hwmon/%.o, hwmon/drivers/amd-temp/main.cc \
    hwmon/cpu/amd_temp.cc hwmon/cpu/provider.cc hwmon/core/hwmon.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/intel-power-drv.elf: $(patsubst %.cc,$(B)/obj/hwmon/%.o, hwmon/drivers/intel-power/main.cc \
    hwmon/cpu/intel_power.cc hwmon/cpu/provider.cc hwmon/core/hwmon.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/acpi-srv.elf: $(patsubst %.cc,$(B)/obj/common/%.o, acpi/acpi-srv/main.cc acpi/acpi-srv/hardware.cc \
    $(wildcard acpi/core/*.cc)) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/acpi-button-drv.elf: $(patsubst %.cc,$(B)/obj/common/%.o, acpi/drivers/button/main.cc \
    acpi/client/client.cc acpi/core/device.cc acpi/core/aml.cc acpi/core/aml_data.cc) $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/acpi-battery-drv.elf: $(patsubst %.cc,$(B)/obj/common/%.o, acpi/drivers/battery/main.cc \
    acpi/drivers/battery/battery.cc acpi/client/client.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/cpu-power-drv.elf: $(patsubst %.cc,$(B)/obj/common/%.o, power/drivers/cpu-power/main.cc \
    $(wildcard power/cpu/*.cc) acpi/acpi-srv/hardware.cc acpi/core/ec.cc acpi/core/fadt.cc \
    acpi/client/client.cc acpi/core/device.cc acpi/core/aml.cc acpi/core/aml_data.cc) $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/parport-drv.elf: $(B)/obj/usr/srv/parport-drv/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_top.elf: $(B)/obj/usr/user/ext2bin/top.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_dmesg.elf: $(B)/obj/usr/user/ext2bin/dmesg.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_reboot.elf: user/rivr/reboot.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_poweroff.elf: user/rivr/poweroff.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_login.elf: $(B)/obj/libc/user/ext2bin/login.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_intelwm.elf: $(B)/obj/gpu/user/ext2bin/intelwm.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_sysinfo.elf: $(B)/obj/usr/user/ext2bin/sysinfo.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_awk.elf: rivr/tests/tools/awk.rv rivr/lib/math.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< rivr/lib/math.rv -o $@

$(U)/ext2_bc.elf: rivr/tests/tools/bc.rv rivr/lib/math.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< rivr/lib/math.rv -o $@

$(U)/ext2_sh.elf: $(U)/krnl-sh.rv $(B)/runtime.inputs
	@$(CC) -I rivr/tests/tools $(RV) $< -o $@

$(U)/ext2_chgrp-rivr.elf: rivr/tests/tools/chgrp.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_chown-rivr.elf: rivr/tests/tools/chown.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_df-rivr.elf: rivr/tests/tools/df.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_id-rivr.elf: rivr/tests/tools/id.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_ifconfig-rivr.elf: rivr/tests/tools/ifconfig.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_swapon-rivr.elf: rivr/tests/tools/swapon.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_top-rivr.elf: rivr/tests/tools/top.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_httpget.elf: user/rivr/httpget.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_tftp.elf: user/rivr/tftp.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_httpsget.elf: user/rivr/httpsget.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_aplay.elf: user/rivr/aplay.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_radplay.elf: user/rivr/radplay.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_lsusb.elf: user/rivr/lsusb.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_kexec.elf: user/rivr/kexec.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_cryptotest.elf: tests/rivr/cryptotest.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_vmmtest.elf: tests/rivr/vmmtest.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_udptest.elf: tests/rivr/udptest.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_krnl_io.elf: rivr/tests/tools/lib/krnl_io.rv $(B)/runtime.inputs
	@$(CC) $(RV) $< -o $@

$(U)/ext2_zstd.elf: $(B)/obj/usr/user/ext2bin/zstd.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_h264enc.elf: $(patsubst %.cc,$(B)/obj/usr/%.o, user/ext2bin/h264enc.cc user/common/video.cc) \
    $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mounts.elf: $(U)/ext2_sysinfo.elf
	@cp $< $@

$(U)/ext2_svc.elf: $(U)/ext2_sysinfo.elf
	@cp $< $@

$(U)/ext2_lsdrv.elf: $(U)/ext2_sysinfo.elf
	@cp $< $@

$(U)/ext2_ticks.elf: $(U)/ext2_sysinfo.elf
	@cp $< $@

$(U)/ext2_id.elf: $(U)/ext2_sysinfo.elf
	@cp $< $@

$(U)/ext2_whoami.elf: $(U)/ext2_sysinfo.elf
	@cp $< $@

$(U)/ext2_su.elf: $(U)/ext2_login.elf
	@cp $< $@

$(U)/ext2_passwd.elf: $(U)/ext2_login.elf
	@cp $< $@

$(U)/ext2_chown.elf: $(B)/obj/libc/user/ext2bin/chown.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_chgrp.elf: $(U)/ext2_chown.elf
	@cp $< $@

$(U)/ext2_arecord.elf: $(B)/obj/usr/user/ext2bin/arecord.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_df.elf: $(B)/obj/usr/user/ext2bin/df.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_fetch.elf: $(B)/obj/usr/user/ext2bin/fetch.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_httpd.elf: $(B)/obj/usr/user/ext2bin/httpd.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_fw.elf: $(B)/obj/usr/user/ext2bin/fw.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_ifconfig.elf: $(B)/obj/usr/user/ext2bin/ifconfig.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_wg.elf: $(B)/obj/libc/user/ext2bin/wg.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_luks.elf: $(B)/obj/libc/user/ext2bin/luks.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_tcpdump.elf: $(B)/obj/usr/user/ext2bin/tcpdump.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_lspci.elf: $(B)/obj/usr/user/ext2bin/lspci.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_sensors.elf: $(patsubst %.cc,$(B)/obj/hwmon/%.o, user/ext2bin/sensors.cc hwmon/core/hwmon.cc) \
    $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_i2cdetect.elf: $(B)/obj/usr/user/ext2bin/i2cdetect.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_i2cget.elf: $(B)/obj/usr/user/ext2bin/i2cget.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_i2cset.elf: $(B)/obj/usr/user/ext2bin/i2cset.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_i2cdump.elf: $(B)/obj/usr/user/ext2bin/i2cdump.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mkfs.ext2.elf: $(B)/obj/usr/user/ext2bin/mkfs.ext2.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mkfs.fat.elf: $(B)/obj/usr/user/ext2bin/mkfs.fat.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mkfs.exfat.elf: $(B)/obj/usr/user/ext2bin/mkfs.exfat.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mkfs.btrfs.elf: $(B)/obj/common/user/ext2bin/mkfs.btrfs.o $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mkfs.reiserfs.elf: $(B)/obj/common/user/ext2bin/mkfs.reiserfs.o $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_fsck.fat.elf: $(B)/obj/usr/user/ext2bin/fsck.fat.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_fsck.exfat.elf: $(B)/obj/usr/user/ext2bin/fsck.exfat.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_fsck.btrfs.elf: $(B)/obj/common/user/ext2bin/fsck.btrfs.o $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_fsck.reiserfs.elf: $(B)/obj/common/user/ext2bin/fsck.reiserfs.o $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_wipefs.elf: $(B)/obj/usr/user/ext2bin/wipefs.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_btrfs.elf: $(B)/obj/usr/user/ext2bin/btrfs.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_swapon.elf: $(B)/obj/usr/user/ext2bin/swapon.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_swapoff.elf: $(B)/obj/usr/user/ext2bin/swapoff.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_mt.elf: $(B)/obj/usr/user/ext2bin/mt.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_flash.elf: $(B)/obj/usr/user/ext2bin/flash.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_kpkg.elf: $(B)/obj/usr/user/pkg/main.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_capturetest.elf: $(B)/obj/usr/tests/capturetest.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_swaptest.elf: $(B)/obj/usr/tests/swaptest.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_oomtest.elf: $(B)/obj/usr/tests/oomtest.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_nettest.elf: $(B)/obj/usr/tests/nettest.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_usertest.elf: $(B)/obj/usr/tests/usertest.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_blkload.elf: $(B)/obj/usr/tests/blkload.o $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_pmcstat.elf: $(B)/obj/usr/user/ext2bin/pmcstat.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_pmusnap.elf: $(B)/obj/usr/user/ext2bin/pmusnap.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_acpi.elf: $(patsubst %.cc,$(B)/obj/common/%.o, user/ext2bin/acpi.cc acpi/client/client.cc \
    acpi/core/device.cc acpi/core/aml.cc acpi/core/aml_data.cc) $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_cpupower.elf: $(patsubst %.cc,$(B)/obj/common/%.o, user/ext2bin/cpupower.cc power/cpu/perf.cc) \
    $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_powerstat.elf: $(B)/obj/usr/user/ext2bin/powerstat.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libsndsynth.a: $(patsubst %.cc,$(B)/obj/sound/%.o, snd/synth/opl3.cc snd/synth/midi_synth.cc \
    snd/synth/sf2_synth.cc snd/synth/plugin.cc)
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/ext2_vrtl.elf: $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/board.cc user/vrtl/bridge.cc) \
    $(B)/obj/vrtl_alt/user/vrtl/clock.o $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/console.cc \
    user/vrtl/devices.cc user/vrtl/image.cc user/vrtl/linux_abi.cc user/vrtl/nat.cc user/vrtl/nat_tcp.cc \
    user/vrtl/nat_udp.cc user/vrtl/options.cc user/vrtl/pci.cc user/vrtl/publish.cc user/vrtl/share.cc \
    user/vrtl/sound_in.cc user/vrtl/sound_out.cc user/vrtl/sync.cc) $(B)/obj/vrtl_alt/user/vrtl/uart.o \
    $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/virtio.cc user/vrtl/virtio_9p.cc \
    user/vrtl/virtio_balloon.cc user/vrtl/virtio_blk.cc user/vrtl/virtio_console.cc user/vrtl/virtio_fs.cc \
    user/vrtl/virtio_input.cc user/vrtl/virtio_mem.cc user/vrtl/virtio_net.cc user/vrtl/virtio_rng.cc \
    user/vrtl/virtio_snd.cc user/vrtl/virtio_vsock.cc user/vrtl/virtio_workers.cc) \
    $(B)/obj/vrtl_alt/user/vrtl/vm.o $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/vsock.cc \
    user/vrtl/x86/acpi.cc user/vrtl/x86/android.cc user/vrtl/x86/android_pkg.cc user/vrtl/x86/bios.cc \
    user/vrtl/x86/bios_disk.cc user/vrtl/x86/bios_fonts.cc user/vrtl/x86/bios_graphics.cc \
    user/vrtl/x86/bios_keyboard.cc user/vrtl/x86/bios_vbe.cc user/vrtl/x86/bios_video.cc \
    user/vrtl/x86/container.cc) $(patsubst %.cc,$(B)/obj/vrtl_alt/%.o, user/vrtl/x86/cpu.cc \
    user/vrtl/x86/cpuid.cc) $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/x86/dma.cc user/vrtl/x86/dos.cc \
    user/vrtl/x86/dos_console.cc user/vrtl/x86/dos_country.cc user/vrtl/x86/dos_dir.cc \
    user/vrtl/x86/dos_fcb.cc user/vrtl/x86/dos_files.cc user/vrtl/x86/dos_long.cc \
    user/vrtl/x86/dos_memory.cc user/vrtl/x86/dos_process.cc user/vrtl/x86/dpmi.cc \
    user/vrtl/x86/dpmi_calls.cc user/vrtl/x86/dpmi_descriptors.cc user/vrtl/x86/dpmi_int31.cc \
    user/vrtl/x86/dpmi_memory.cc user/vrtl/x86/ems.cc user/vrtl/x86/fw_cfg.cc user/vrtl/x86/gus.cc \
    user/vrtl/x86/high_memory.cc user/vrtl/x86/ide.cc user/vrtl/x86/interp.cc \
    user/vrtl/x86/interp_memory.cc user/vrtl/x86/interp_sse.cc user/vrtl/x86/interp_x87.cc) \
    $(B)/obj/vrtl_alt/user/vrtl/x86/ioapic.o $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/x86/jit.cc \
    user/vrtl/x86/jit_calls.cc user/vrtl/x86/jit_flags.cc user/vrtl/x86/jit_insns.cc \
    user/vrtl/x86/jit_lower.cc user/vrtl/x86/jit_memory.cc user/vrtl/x86/kvm_clock.cc) \
    $(B)/obj/vrtl_alt/user/vrtl/x86/lapic.o $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/x86/linux_user.cc \
    user/vrtl/x86/load.cc) $(patsubst %.cc,$(B)/obj/vrtl_alt/%.o, user/vrtl/x86/machine.cc \
    user/vrtl/x86/machine_run.cc) $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/x86/main.cc \
    user/vrtl/x86/midi.cc user/vrtl/x86/mouse.cc user/vrtl/x86/opl.cc user/vrtl/x86/pflash.cc) \
    $(patsubst %.cc,$(B)/obj/vrtl_alt/%.o, user/vrtl/x86/pic.cc user/vrtl/x86/pit.cc) \
    $(patsubst %.cc,$(B)/obj/vrtl/%.o, user/vrtl/x86/ps2.cc user/vrtl/x86/rtc.cc user/vrtl/x86/sb16.cc \
    user/vrtl/x86/session.cc user/vrtl/x86/snapshot.cc user/vrtl/x86/term_screen.cc user/vrtl/x86/tsc.cc \
    user/vrtl/x86/vbe.cc) $(B)/obj/vrtl_alt/user/vrtl/x86/vga.o $(patsubst %.cc,$(B)/obj/vrtl/%.o, \
    user/vrtl/x86/vga_modes.cc user/vrtl/x86/vga_planes.cc user/vrtl/x86/vga_render.cc \
    user/vrtl/x86/vga_screen.cc user/vrtl/x86/vga_text.cc user/vrtl/x86/virtio_gpu.cc user/vrtl/x86/win.cc \
    user/vrtl/x86/win_compat.cc user/vrtl/x86/win_d3d.cc user/vrtl/x86/win_dialog.cc \
    user/vrtl/x86/win_dx.cc user/vrtl/x86/win_gl.cc user/vrtl/x86/win_kernel32.cc user/vrtl/x86/win_ne.cc \
    user/vrtl/x86/win_pe.cc user/vrtl/x86/win_user32.cc user/vrtl/x86/window.cc \
    user/vrtl/x86/x86_decode.cc user/vrtl/x86/xms.cc) $(B)/libsndsynth.a $(B)/libGL.a $(B)/librivr.a \
    $(B)/libcxx.a $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_trace.elf: $(B)/obj/usr/user/ext2bin/trace.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_perf.elf: $(B)/obj/usr/user/ext2bin/perf.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ext2_midplay.elf: $(B)/obj/usr/user/ext2bin/midplay.o $(B)/libsndsynth.a $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/e1000-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/e1000/main.cc \
    net/drivers/e1000/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/virtio-net-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/virtio-net/main.cc \
    net/drivers/virtio-net/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc) $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-ncm-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/usb-ncm/main.cc \
    net/drivers/usb-ncm/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc net/drivers/usb-net-server.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-ecm-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/usb-ecm/main.cc \
    net/drivers/usb-ecm/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc net/drivers/usb-net-server.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-rndis-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/usb-rndis/main.cc \
    net/drivers/usb-rndis/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc net/drivers/usb-net-server.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-ax88179-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/usb-ax88179/main.cc \
    net/drivers/usb-ax88179/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc net/drivers/usb-net-server.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-smsc95xx-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/usb-smsc95xx/main.cc \
    net/drivers/usb-smsc95xx/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc net/drivers/usb-net-server.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/usb-lan78xx-drv.elf: $(patsubst %.cc,$(B)/obj/net_usb/%.o, net/drivers/usb-lan78xx/main.cc \
    net/drivers/usb-lan78xx/driver.cc net/drivers/nic.cc net/drivers/nic_server.cc net/drivers/usb-net.cc \
    net/drivers/usb-lan.cc net/drivers/usb-net-server.cc) $(patsubst %.cc,$(B)/obj/usb/%.o, \
    usb/core/usb_client.cc usb/core/usb_desc.cc usb/core/usb_pipe.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/virtio-blk-drv.elf: $(patsubst %.cc,$(B)/obj/blk/%.o, blk/drivers/virtio-blk/main.cc \
    blk/drivers/virtio-blk/driver.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/ahci-drv.elf: $(patsubst %.cc,$(B)/obj/blk/%.o, blk/drivers/ahci/main.cc blk/drivers/ahci/driver.cc \
    blk/scsi/scsi_core.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/nvme-drv.elf: $(patsubst %.cc,$(B)/obj/blk/%.o, blk/drivers/nvme/main.cc blk/drivers/nvme/driver.cc) \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/virtio-input-drv.elf: $(patsubst %.cc,$(B)/obj/hid/%.o, hid/drivers/virtio-input/main.cc \
    hid/drivers/virtio-input/driver.cc hid/drivers/ps2/driver.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bochs-vbe-drv.elf: $(patsubst %.cc,$(B)/obj/gpu/%.o, gpu/drivers/bochs-vbe/main.cc \
    gpu/drivers/bochs-vbe/driver.cc) $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/virtio-gpu-drv.elf: $(B)/obj/usr/gpu/drivers/virtio-gpu/main.o $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libSDL.a: $(patsubst %.cc,$(B)/obj/libc/%.o, user/libsdl/sdl.cc user/libsdl/sdl_render.cc)
	@rm -f $@ && $(CC) ar rcs $@ $^

$(U)/2dsuite.elf: $(B)/obj/suite/tests/2dsuite/main.o $(B)/libSDL.a $(B)/libc.a $(B)/libusr.a \
    user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/fbsuite.elf: $(B)/obj/libc/tests/fbsuite/main.o $(B)/libGL.a $(B)/librivr.a $(B)/libcxx.a $(B)/libc.a \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/glbench.elf: $(patsubst %.cc,$(B)/obj/libc/%.o, user/glbench/main.cc user/glbench/raster.cc \
    user/glbench/read.cc user/glbench/glsl.cc) $(B)/libGL.a $(B)/librivr.a $(B)/libcxx.a $(B)/libc.a \
    $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/vksuite.elf: $(patsubst %.cc,$(B)/obj/vksuite/%.o, tests/vksuite/main.cc tests/vksuite/test_core.cc \
    tests/vksuite/test_pipeline.cc tests/vksuite/test_stages.cc tests/vksuite/test_compute.cc) \
    $(B)/libvk.a $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/vklost.elf: $(B)/obj/vklost/tests/vklost/main.o $(B)/libvk.a $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/shmbuf.elf: $(B)/obj/shmbuf/tests/shmbuf/main.o $(B)/libvk.a $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_ipc.elf: $(B)/obj/usr/user/bench/bench_ipc.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_timer.elf: $(B)/obj/usr/user/bench/bench_timer.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_vm.elf: $(B)/obj/usr/user/bench/bench_vm.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_smp.elf: $(B)/obj/usr/user/bench/bench_smp.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_stress.elf: $(B)/obj/usr/user/bench/bench_stress.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_fs.elf: $(B)/obj/usr/user/bench/bench_fs.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/bench_disk.elf: $(B)/obj/usr/user/bench/bench_disk.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libc.so: $(patsubst %.cc,$(B)/obj/pic_libc/%.o, user/libc/libc.cc user/libc/fltconv.cc \
    user/libc/stdlib_ext.cc user/libc/math.cc user/libc/math_c99.cc user/libc/fenv.cc \
    user/libc/softquad.cc user/libc/scanf.cc user/libc/posix_ext.cc user/libc/calendar.cc \
    user/libc/socket.cc user/libc/posix_std.cc user/libc/pthread.cc) $(B)/obj/pic_usr/user/libusr/alloc.o \
    $(B)/obj/pic_asm/user/libusr/context.o
	@$(CC) ld -shared -z now -z max-page-size=4096 --soname=libc.so -nostdlib -o $@ $^

$(B)/libGL.so: $(patsubst %.cc,$(B)/obj/pic_gl/%.o, gpu/gl/gl_ctx.cc gpu/gl/gl_state.cc gpu/gl/gl_tex.cc \
    gpu/gl/gl_draw.cc gpu/gl/gl_drm.cc gpu/gl/gl_fbo.cc gpu/gl/gl_glsl.cc gpu/gl/gl_glsl_pipe.cc \
    gpu/gl/gl_glsl_draw.cc gpu/gl/gl_glsl_api.cc gpu/gl/gl_variants.cc gpu/gl/gl_pixels.cc \
    gpu/gl/gl_eval.cc gpu/gl/gl_select.cc gpu/gl/gl_compress.cc gpu/gl/gl_vao.cc gpu/gl/gl_ext.cc \
    gpu/gl/gl_sampler.cc gpu/gl/gl_multisample.cc gpu/gl/gl_integer.cc gpu/gl/gl_xfb.cc gpu/gl/gl_ubo.cc \
    gpu/gl/gl_storage.cc gpu/gl/gl_tess.cc gpu/gl/gl_subroutine.cc gpu/gl/gl_debug.cc gpu/gl/gl_robust.cc \
    gpu/gl/gl_texbuf.cc gpu/gl/gl_core.cc gpu/gl/gl_sync.cc gpu/gl/gl_blend.cc gpu/gl/gl_arb.cc \
    gpu/gl/gl_ifmt.cc gpu/gl/gl_sso.cc gpu/gl/gl_bind.cc gpu/gl/gl_dsa.cc gpu/gl/gl_viewport.cc \
    gpu/gl/gl_resource.cc gpu/gl/gl_image.cc gpu/gl/gl_fixed.cc gpu/gl/gl_glut.cc gpu/gl/gl_krnl_vp.cc) \
    $(patsubst %.cc,$(B)/obj/pic_core/%.o, gpu/core/util/bc.cc gpu/core/pipe.cc gpu/core/util/sw_tnl.cc \
    gpu/core/shader/spirv.cc gpu/core/shader/ir.cc) $(B)/obj/pic_interp/gpu/core/shader/interp.o \
    $(patsubst %.cc,$(B)/obj/pic_core/%.o, gpu/core/shader/arb.cc gpu/core/shader/glsl/binary.cc \
    gpu/core/shader/glsl/builtins.cc gpu/core/shader/glsl/decimal.cc gpu/core/shader/glsl/eval.cc \
    gpu/core/shader/glsl/join.cc gpu/core/shader/glsl/link.cc gpu/core/shader/glsl/lower.cc \
    gpu/core/shader/glsl/lower_ops.cc gpu/core/shader/glsl/lower_expr.cc gpu/core/shader/glsl/opt.cc \
    gpu/core/shader/glsl/parse.cc gpu/core/shader/glsl/parse_expr.cc gpu/core/shader/glsl/parse_type.cc \
    gpu/core/shader/glsl/pp.cc gpu/core/shader/glsl/spirv.cc gpu/core/shader/glsl/util.cc) $(B)/libc.so
	@$(CC) ld -shared -z now -z max-page-size=4096 --soname=libGL.so -nostdlib -o $@ $^

$(B)/libSDL.so: $(patsubst %.cc,$(B)/obj/pic_libc/%.o, user/libsdl/sdl.cc user/libsdl/sdl_render.cc) \
    $(B)/libGL.so $(B)/libc.so
	@$(CC) ld -shared -z now -z max-page-size=4096 --soname=libSDL.so -nostdlib -o $@ $^

$(B)/libsndsynth.so: $(patsubst %.cc,$(B)/obj/pic_synth/%.o, snd/synth/opl3.cc snd/synth/midi_synth.cc \
    snd/synth/sf2_synth.cc snd/synth/plugin.cc) $(B)/libc.so
	@$(CC) ld -shared -z now -z max-page-size=4096 --soname=libsndsynth.so -nostdlib -o $@ $^

$(B)/libfoo.so: $(B)/obj/pic_usr/tests/dltest/libfoo.o
	@$(CC) ld -shared -z now -z max-page-size=4096 --soname=libfoo.so -nostdlib -o $@ $^

$(B)/libbar.so: $(B)/obj/pic_usr/tests/dltest/libbar.o
	@$(CC) ld -shared -z now -z max-page-size=4096 --soname=libbar.so -nostdlib -o $@ $^

$(U)/dltest.elf: $(B)/obj/pic_libc/user/libc/crt1.o $(B)/obj/dltest/tests/dltest/main.o $(B)/libfoo.so \
    $(B)/libc.so
	@$(CC) ld -pie -z now -z max-page-size=4096 --dynamic-linker=/boot/ld.so -nostdlib -o $@ $^

$(COMPILER): $(patsubst %.cc,$(B)/obj/native/%.o, $(FRONT)) $(patsubst %.cc,$(B)/obj/jit/%.o, \
    $(filter-out rivr/codegen/jit.cc,$(CORE))) $(B)/libcxx.a $(B)/libc.a $(B)/libusr.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(B)/libkern.a: $(patsubst %.cc,$(B)/obj/kern/%.o, kern/mem.cc kern/pmm.cc kern/elf.cc kern/pci.cc \
    kern/agp.cc kern/gart.cc kern/bus.cc kern/irq.cc kern/debug.cc kern/random.cc kern/reboot.cc \
    kern/hibernate.cc kern/mm.cc kern/swap.cc kern/dma.cc kern/ipc.cc kern/trace.cc kern/vfs.cc) \
    $(B)/obj/kernfs/kern/kernfs.o $(patsubst %.cc,$(B)/obj/kern/%.o, kern/sched.cc kern/main.cc \
    kern/agp/intel.cc kern/agp/sis.cc kern/agp/via.cc kern/agp/amd64.cc)
	@rm -f $@ && $(CC) ar rcs $@ $^

$(B)-efi/esp/EFI/BOOT/BOOTX64.EFI: $(B)/obj/trap/hal/x86_64/efi/trap.o $(B)/obj/hal/hal/x86_64/efi/hal.o \
    $(B)/obj/mods/hal/common/boot_mods.o $(B)/libkern.a
	@$(CC) ld /subsystem:efi_application /entry:efi_main /nodefaultlib /opt:ref /out:$@ $^

$(B)-efi/hal/bzimage_setup.bin: $(B)/obj/setup/hal/x86/pc-bios/bzimage_setup.o
	@$(CC) ld -m elf_i386 --image-base=0x0 --oformat binary -Ttext 0x0 -o $@ $^

$(B)-efi/krnl_bz.pe: $(B)/obj/entry/hal/x86_64/efi/bzimage_entry.o $(B)/obj/trap/hal/x86_64/efi/trap.o \
    $(B)/obj/mods/hal/common/boot_mods.o $(B)/obj/hal/hal/x86_64/efi/hal.o $(B)/libkern.a
	@$(CC) ld /subsystem:native /entry:bzimage_entry_32 /base:0x100000 /fixed:no /nodefaultlib /opt:ref /out:$@ $^

$(U)/mkbz.elf: $(B)/obj/utility/scripts/selfhost/mkbz.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

$(U)/sparse.elf: $(B)/obj/utility/scripts/selfhost/sparse.o $(B)/libc.a user/user64.ld
	@$(CC) $(LINK) -o $@ $(filter-out %.ld,$^)

# Stock tools are discovered here, including new tools added in the guest.
# The shell, math clients and aliases have dedicated rules above.
TOOLS = $(filter-out sh awk bc chgrp chown df id ifconfig swapon top,$(patsubst rivr/tests/tools/%.rv,%,$(wildcard rivr/tests/tools/*.rv)))

userspace: $(U)/init.elf $(U)/cons-srv.elf $(U)/blk-srv.elf $(U)/loop-srv.elf $(U)/zram-srv.elf \
    $(U)/net-srv.elf $(U)/tmpfs-srv.elf $(U)/usb-srv.elf $(U)/hello.elf $(U)/sh.elf $(U)/wc.elf \
    $(U)/grep.elf $(U)/head.elf $(U)/hexdump.elf $(U)/hello_rivr.elf $(U)/httpd.elf $(U)/rshd.elf \
    $(U)/syslogd.elf $(U)/nc.elf $(U)/pietest.elf $(U)/ld.so.elf $(U)/libctest.elf $(U)/cxxtest.elf \
    $(U)/smttest.elf $(U)/tasktest.elf $(U)/filetest.elf $(U)/threadtest.elf $(U)/debugtest.elf \
    $(U)/polltest.elf $(U)/vmtest.elf $(U)/dbg.elf $(U)/ext2-srv.elf $(U)/fat-srv.elf $(U)/iso9660-srv.elf \
    $(U)/udf-srv.elf $(U)/squashfs-srv.elf $(U)/btrfs-srv.elf $(U)/reiserfs-srv.elf $(U)/smb-srv.elf \
    $(U)/cdda-srv.elf $(U)/p9-srv.elf $(U)/nfs-srv.elf $(U)/wm-srv.elf $(U)/hfs-srv.elf $(U)/devmgr.elf \
    $(U)/hid-srv.elf $(U)/snd-srv.elf $(U)/bt-srv.elf $(U)/uvc-srv.elf $(U)/usb-serial-srv.elf \
    $(U)/i2c-srv.elf $(U)/gpu-srv.elf $(U)/term.elf $(U)/tri3d.elf $(U)/gldemo.elf $(U)/glgears.elf \
    $(U)/vkdemo.elf $(U)/intel-temp-drv.elf $(U)/amd-temp-drv.elf $(U)/intel-power-drv.elf \
    $(U)/acpi-srv.elf $(U)/acpi-button-drv.elf $(U)/acpi-battery-drv.elf $(U)/cpu-power-drv.elf \
    $(U)/parport-drv.elf $(U)/ext2_top.elf $(U)/ext2_dmesg.elf $(U)/ext2_reboot.elf $(U)/ext2_poweroff.elf \
    $(U)/ext2_login.elf $(U)/ext2_intelwm.elf $(U)/ext2_sysinfo.elf $(U)/ext2_awk.elf $(U)/ext2_bc.elf \
    $(U)/ext2_sh.elf $(U)/ext2_chgrp-rivr.elf $(U)/ext2_chown-rivr.elf $(U)/ext2_df-rivr.elf \
    $(U)/ext2_id-rivr.elf $(U)/ext2_ifconfig-rivr.elf $(U)/ext2_swapon-rivr.elf $(U)/ext2_top-rivr.elf \
    $(U)/ext2_httpget.elf $(U)/ext2_tftp.elf $(U)/ext2_httpsget.elf $(U)/ext2_aplay.elf \
    $(U)/ext2_radplay.elf $(U)/ext2_lsusb.elf $(U)/ext2_kexec.elf $(U)/ext2_cryptotest.elf \
    $(U)/ext2_vmmtest.elf $(U)/ext2_udptest.elf $(U)/ext2_krnl_io.elf $(U)/ext2_zstd.elf \
    $(U)/ext2_h264enc.elf $(U)/ext2_mounts.elf $(U)/ext2_svc.elf $(U)/ext2_lsdrv.elf $(U)/ext2_ticks.elf \
    $(U)/ext2_id.elf $(U)/ext2_whoami.elf $(U)/ext2_su.elf $(U)/ext2_passwd.elf $(U)/ext2_chown.elf \
    $(U)/ext2_chgrp.elf $(U)/ext2_arecord.elf $(U)/ext2_df.elf $(U)/ext2_fetch.elf $(U)/ext2_httpd.elf \
    $(U)/ext2_fw.elf $(U)/ext2_ifconfig.elf $(U)/ext2_wg.elf $(U)/ext2_luks.elf $(U)/ext2_tcpdump.elf \
    $(U)/ext2_lspci.elf $(U)/ext2_sensors.elf $(U)/ext2_i2cdetect.elf $(U)/ext2_i2cget.elf \
    $(U)/ext2_i2cset.elf $(U)/ext2_i2cdump.elf $(U)/ext2_mkfs.ext2.elf $(U)/ext2_mkfs.fat.elf \
    $(U)/ext2_mkfs.exfat.elf $(U)/ext2_mkfs.btrfs.elf $(U)/ext2_mkfs.reiserfs.elf $(U)/ext2_fsck.fat.elf \
    $(U)/ext2_fsck.exfat.elf $(U)/ext2_fsck.btrfs.elf $(U)/ext2_fsck.reiserfs.elf $(U)/ext2_wipefs.elf \
    $(U)/ext2_btrfs.elf $(U)/ext2_swapon.elf $(U)/ext2_swapoff.elf $(U)/ext2_mt.elf $(U)/ext2_flash.elf \
    $(U)/ext2_kpkg.elf $(U)/ext2_capturetest.elf $(U)/ext2_swaptest.elf $(U)/ext2_oomtest.elf \
    $(U)/ext2_nettest.elf $(U)/ext2_usertest.elf $(U)/ext2_blkload.elf $(U)/ext2_pmcstat.elf \
    $(U)/ext2_pmusnap.elf $(U)/ext2_acpi.elf $(U)/ext2_cpupower.elf $(U)/ext2_powerstat.elf \
    $(U)/ext2_vrtl.elf $(U)/ext2_trace.elf $(U)/ext2_perf.elf $(U)/ext2_midplay.elf $(U)/e1000-drv.elf \
    $(U)/virtio-net-drv.elf $(U)/usb-ncm-drv.elf $(U)/usb-ecm-drv.elf $(U)/usb-rndis-drv.elf \
    $(U)/usb-ax88179-drv.elf $(U)/usb-smsc95xx-drv.elf $(U)/usb-lan78xx-drv.elf $(U)/virtio-blk-drv.elf \
    $(U)/ahci-drv.elf $(U)/nvme-drv.elf $(U)/virtio-input-drv.elf $(U)/bochs-vbe-drv.elf \
    $(U)/virtio-gpu-drv.elf $(U)/2dsuite.elf $(U)/fbsuite.elf $(U)/glbench.elf $(U)/vksuite.elf \
    $(U)/vklost.elf $(U)/shmbuf.elf $(U)/bench_ipc.elf $(U)/bench_timer.elf $(U)/bench_vm.elf \
    $(U)/bench_smp.elf $(U)/bench_stress.elf $(U)/bench_fs.elf $(U)/bench_disk.elf $(B)/libc.so \
    $(B)/libGL.so $(B)/libSDL.so $(B)/libsndsynth.so $(B)/libfoo.so $(B)/libbar.so $(U)/dltest.elf \
    $(COMPILER) $(U)/mkbz.elf $(U)/sparse.elf $(patsubst %,$(U)/ext2_%.elf,$(TOOLS))
BOOT = $(U)/boot/init.elf $(U)/boot/cons-srv.elf $(U)/boot/blk-srv.elf $(U)/boot/loop-srv.elf \
    $(U)/boot/zram-srv.elf $(U)/boot/net-srv.elf $(U)/boot/tmpfs-srv.elf $(U)/boot/usb-srv.elf \
    $(U)/boot/hello.elf $(U)/boot/sh.elf $(U)/boot/wc.elf $(U)/boot/grep.elf $(U)/boot/head.elf \
    $(U)/boot/hexdump.elf $(U)/boot/hello_rivr.elf $(U)/boot/httpd.elf $(U)/boot/rshd.elf \
    $(U)/boot/ext2_tail.elf $(U)/boot/syslogd.elf $(U)/boot/nc.elf $(U)/boot/pietest.elf \
    $(U)/boot/ld.so.elf $(U)/boot/libctest.elf $(U)/boot/cxxtest.elf $(U)/boot/smttest.elf \
    $(U)/boot/tasktest.elf $(U)/boot/filetest.elf $(U)/boot/threadtest.elf $(U)/boot/debugtest.elf \
    $(U)/boot/polltest.elf $(U)/boot/vmtest.elf $(U)/boot/dbg.elf $(U)/boot/ext2-srv.elf \
    $(U)/boot/fat-srv.elf $(U)/boot/iso9660-srv.elf $(U)/boot/udf-srv.elf $(U)/boot/squashfs-srv.elf \
    $(U)/boot/btrfs-srv.elf $(U)/boot/reiserfs-srv.elf $(U)/boot/smb-srv.elf $(U)/boot/cdda-srv.elf \
    $(U)/boot/p9-srv.elf $(U)/boot/nfs-srv.elf $(U)/boot/wm-srv.elf $(U)/boot/hfs-srv.elf \
    $(U)/boot/devmgr.elf $(U)/boot/hid-srv.elf $(U)/boot/snd-srv.elf $(U)/boot/bt-srv.elf \
    $(U)/boot/uvc-srv.elf $(U)/boot/usb-serial-srv.elf $(U)/boot/i2c-srv.elf $(U)/boot/gpu-srv.elf \
    $(U)/boot/term.elf $(U)/boot/tri3d.elf $(U)/boot/gldemo.elf $(U)/boot/glgears.elf $(U)/boot/vkdemo.elf \
    $(U)/boot/ext2_ls.elf $(U)/boot/ext2_cat.elf $(U)/boot/intel-temp-drv.elf $(U)/boot/amd-temp-drv.elf \
    $(U)/boot/intel-power-drv.elf $(U)/boot/acpi-srv.elf $(U)/boot/acpi-button-drv.elf \
    $(U)/boot/acpi-battery-drv.elf $(U)/boot/cpu-power-drv.elf $(U)/boot/parport-drv.elf \
    $(U)/boot/ext2_ps.elf $(U)/boot/ext2_top.elf $(U)/boot/ext2_uptime.elf $(U)/boot/ext2_dmesg.elf \
    $(U)/boot/ext2_reboot.elf $(U)/boot/ext2_poweroff.elf $(U)/boot/ext2_login.elf \
    $(U)/boot/ext2_clear.elf $(U)/boot/ext2_intelwm.elf $(U)/boot/ext2_sysinfo.elf $(U)/boot/ext2_stat.elf

$(U)/boot/%.elf: $(U)/%.elf
	@$(CC) strip -o $@ $<

$(B)/obj/mods/%.o: %.S $(CC) $(BOOT) assets/console8x16.psf assets/font8x8.psf assets/cursor.cur
	@mkdir -p $(@D)
	@$(CC) as --target=x86_64-unknown-windows -mno-red-zone -mno-stack-arg-probe -mno-mmx -mno-sse -mno-sse2 -msoft-float -ffreestanding -Iinclude -Wall -Wextra -Werror '-DKRNL_BOOT_TOOLS(X)=X(ps) X(top) X(uptime) X(dmesg) X(reboot) X(poweroff) X(login) X(clear) X(intelwm)' '-DKRNL_SYSINFO_TOOLS(X)=X(mounts) X(svc) X(lsdrv) X(ticks) X(id) X(whoami)' -DKRNL_POSIX_SHELL=1 -I$(U)/boot -I$(U) -Iassets -Wa,-I$(U)/boot -Wa,-I$(U) -Wa,-Iassets -c $< -o $@

# mkbz writes both formats from the same linked kernel.
kernel: $(B)-efi/esp/EFI/BOOT/BOOTX64.EFI $(B)-efi/krnl_bz.pe $(B)-efi/hal/bzimage_setup.bin $(U)/mkbz.elf
	$(U)/mkbz.elf $(B)-efi/hal/bzimage_setup.bin $(B)-efi/krnl_bz.pe $(B)-efi/krnl.bzImage $(B)-efi/krnl64.elf
