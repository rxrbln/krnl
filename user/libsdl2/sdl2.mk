# Static sdl2-compat 2.32.76 over the native SDL3 backend.
ifeq ($(wildcard $(SDL2_SRC)/src/sdl2_compat.c),)
$(error SDL2_SRC must point at a sdl2-compat 2.32.76 source tree)
endif
SDL2_DIR := build/$(ARCH)/sdl2
SDL2_LIB := build/$(ARCH)/libSDL2.a
SDL2_INCLUDE := $(SDL2_DIR)/include
SDL2_FLAGS := $(filter-out -I$(SDL3_SRC)/% -Iuser/libsdl3,$(SDL3_CFLAGS)) -I$(SDL2_INCLUDE) -I$(SDL2_INCLUDE)/SDL2
SDL2_HEADERS := $(wildcard $(SDL2_SRC)/include/SDL2/*.h)

$(SDL2_INCLUDE)/SDL2/SDL_config.h: user/libsdl2/SDL_config.h $(SDL2_HEADERS)
	@mkdir -p $(dir $@)
	cp $(SDL2_HEADERS) $(dir $@)
	cp $< $@

$(SDL2_DIR)/sdl2_compat.c: $(SDL2_SRC)/src/sdl2_compat.c user/libsdl2/static.patch
	@mkdir -p $(dir $@)
	patch --batch --fuzz=0 -o $@.tmp $< < user/libsdl2/static.patch
	mv $@.tmp $@

$(SDL2_DIR)/sdl2_compat.o: $(SDL2_DIR)/sdl2_compat.c user/libsdl2/sdl2.mk
	$(SDL3_CC) $(SDL3_CFLAGS) -I$(SDL2_SRC)/src -D__krnl__ -DDYNAPI_NEEDS_DLOPEN -c $< -o $@

# Rename definitions and references together, including calls within SDL3.
$(SDL2_DIR)/private.a: $(SDL3_LIB) user/libsdl2/sdl2.mk
	@mkdir -p $(dir $@)
	llvm-nm --defined-only -g -j $< | awk '/^SDL_/ {print $$1, "KRNL_" $$1}' | sort -u > $(SDL2_DIR)/symbols
	llvm-objcopy --redefine-syms=$(SDL2_DIR)/symbols $< $@

$(SDL2_LIB): $(SDL2_DIR)/sdl2_compat.o $(SDL2_DIR)/private.a
	rm -f $@
	$(AR) qcsL $@ $^

$(SDL2_DIR)/chess.o: $(SDL2_SRC)/test/testdrawchessboard.c $(SDL2_INCLUDE)/SDL2/SDL_config.h user/libsdl2/sdl2.mk
	$(SDL3_CC) $(SDL2_FLAGS) -c $< -o $@
$(SDL2_DIR)/smoke.o: user/libsdl2/smoke.c $(SDL2_INCLUDE)/SDL2/SDL_config.h user/libsdl2/sdl2.mk
	$(SDL3_CC) $(SDL2_FLAGS) -Wall -Wextra -Werror -c $< -o $@
$(USER_DIR)/sdl2smoke.elf $(USER_DIR)/sdl2chess.elf: $(USER_DIR)/sdl2%.elf: $(SDL2_DIR)/%.o $(SDL2_LIB) $(USER_GL_LIB) $(LIBC_LIB) $(USER_LIB) $(USER_LD)
	$(LD) -T $(USER_LD) -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter %.o %.a,$^)

-include $(SDL2_DIR)/sdl2_compat.d $(SDL2_DIR)/chess.d $(SDL2_DIR)/smoke.d
.PHONY: sdl2
sdl2: $(SDL2_LIB) $(SDL2_INCLUDE)/SDL2/SDL_config.h

ifeq ($(SDL2_TEST),1)
USER_ELFS += $(USER_DIR)/sdl2smoke.elf $(USER_DIR)/sdl2chess.elf
$(BUILD_DIR)/hal/boot_mods.o: private ASFLAGS += -DKRNL_SDL2_TEST
$(BUILD_DIR)/hal/hal.o: private CXXFLAGS += -DKRNL_SDL2_TEST
endif
.PHONY: test-sdl2
test-sdl2:
	$(MAKE) ARCH=x86_64 INTERACTIVE=1 SDL2_TEST=1 build/x86_64-efi-sdl2/esp/EFI/BOOT/BOOTX64.EFI
	python3 scripts/test-sdl3.py --api sdl2
