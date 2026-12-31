# Native x86-64 build. The seed installs this as /src/krnl/Makefile.
# SPDX-License-Identifier: GPL-2.0-only
all: rootfs

.PHONY: all bootstrap userspace kernel rootfs dev clean
RULES = -f scripts/selfhost/system.mk
WORLD = make $(MAKEFLAGS) $(RULES) --check-content=build/.world B=build/x86_64 CC=build/stage2

# Separate object trees keep the bootstrap stages independent. Each compiler
# builds its own runtime libraries from the same source as the final system.
bootstrap:
	mkdir -p build/s1/user build/s2/user build/x86_64/user/boot build/x86_64-efi/esp/EFI/BOOT build/x86_64-efi/hal
	make $(MAKEFLAGS) $(RULES) --check-content=build/.s1 B=build/s1 CC=/bin/rivr COMPILER=build/stage1 compiler
	make $(MAKEFLAGS) $(RULES) --check-content=build/.s2 B=build/s2 CC=build/stage1 COMPILER=build/stage2 compiler
	cmp build/stage1 build/stage2
	build/stage2 --host-target

userspace: bootstrap
	$(WORLD) userspace
	cmp build/stage2 build/x86_64/user/rivr_native.elf

kernel: bootstrap
	$(WORLD) kernel

rootfs: bootstrap
	$(WORLD) world
	cmp build/stage2 build/x86_64/user/rivr_native.elf
	sh scripts/selfhost/rootfs.sh

dev: bootstrap
	$(WORLD) world
	cmp build/stage2 build/x86_64/user/rivr_native.elf
	sh scripts/selfhost/rootfs.sh dev

clean:
	rm -rf build
