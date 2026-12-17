# Static sdl12-compat 1.2.78 over sdl2-compat. Keep krnl's libSDL.a intact.
ifeq ($(wildcard $(SDL12_SRC)/src/SDL12_compat.c),)
$(error SDL12_SRC must point at an sdl12-compat 1.2.78 source tree)
endif
SDL12_DIR := build/$(ARCH)/sdl12
SDL12_LIB := $(SDL12_DIR)/libSDL.a
SDL12_INCLUDE := $(SDL12_SRC)/include
SDL12_FLAGS := -I$(SDL12_INCLUDE) -I$(SDL12_INCLUDE)/SDL -DNO_SDL_GLU -DNO_SDL_GLEXT \
 $(filter-out -I$(SDL3_SRC)/% -Iuser/libsdl3,$(SDL3_CFLAGS))

$(SDL12_DIR)/SDL12_compat.c: $(SDL12_SRC)/src/SDL12_compat.c user/libsdl12/static.patch
	@mkdir -p $(dir $@)
	patch --batch --fuzz=0 -o $@.tmp $< < user/libsdl12/static.patch
	mv $@.tmp $@

$(SDL12_DIR)/SDL12_compat.o: $(SDL12_DIR)/SDL12_compat.c $(SDL2_INCLUDE)/SDL2/SDL_config.h user/libsdl12/sdl12.mk
	$(SDL3_CC) $(SDL2_FLAGS) -I$(SDL12_SRC)/src -D__krnl__ -c $< -o $@

# Preserve KRNL_SDL_* (SDL3) and give SDL2 its own namespace.
$(SDL12_DIR)/private.a: $(SDL2_LIB) user/libsdl12/sdl12.mk
	@mkdir -p $(dir $@)
	llvm-nm --defined-only -g -j $< | awk '/^SDL_/ {print $$1, "KRNL2_" $$1}' | sort -u > $(SDL12_DIR)/symbols
	llvm-objcopy --redefine-syms=$(SDL12_DIR)/symbols $< $@

$(SDL12_LIB): $(SDL12_DIR)/SDL12_compat.o $(SDL12_DIR)/private.a
	rm -f $@
	$(AR) qcsL $@ $^

$(SDL12_DIR)/gray.o: $(SDL12_SRC)/test/graywin.c user/libsdl12/sdl12.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL12_FLAGS) -c $< -o $@
$(SDL12_DIR)/smoke.o: user/libsdl12/smoke.c user/libsdl12/sdl12.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL12_FLAGS) -Wall -Wextra -Werror -c $< -o $@
$(USER_DIR)/sdl12smoke.elf $(USER_DIR)/sdl12gray.elf: $(USER_DIR)/sdl12%.elf: $(SDL12_DIR)/%.o $(SDL12_LIB) $(USER_GL_LIB) $(LIBC_LIB) $(USER_LIB) $(USER_LD)
	$(LD) -T $(USER_LD) -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter %.o %.a,$^)

-include $(SDL12_DIR)/SDL12_compat.d $(SDL12_DIR)/gray.d $(SDL12_DIR)/smoke.d
.PHONY: sdl12 test-sdl12
sdl12: $(SDL12_LIB)

ifeq ($(SDL12_TEST),1)
USER_ELFS += $(USER_DIR)/sdl12smoke.elf $(USER_DIR)/sdl12gray.elf
$(BUILD_DIR)/hal/boot_mods.o: private ASFLAGS += -DKRNL_SDL12_TEST
$(BUILD_DIR)/hal/hal.o: private CXXFLAGS += -DKRNL_SDL12_TEST
endif
test-sdl12:
	$(MAKE) ARCH=x86_64 INTERACTIVE=1 SDL12_TEST=1 build/x86_64-efi-sdl12/esp/EFI/BOOT/BOOTX64.EFI
	python3 scripts/test-sdl3.py --api sdl12
