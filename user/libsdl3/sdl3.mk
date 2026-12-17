# Optional static port of upstream SDL 3.4.22. Keep SDL's source tree read-only.
ifeq ($(wildcard $(SDL3_SRC)/src/SDL_internal.h),)
$(error SDL3_SRC must point at an SDL 3.4.22 source tree)
endif
SDL3_DIR := build/$(ARCH)/sdl3
SDL3_LIB := build/$(ARCH)/libSDL3.a
SDL3_SUBDIRS := atomic audio camera camera/dummy cpuinfo dialog dialog/dummy events \
 filesystem filesystem/posix gpu haptic haptic/dummy hidapi io io/generic \
 joystick joystick/dummy libm loadso/dummy locale locale/dummy main main/generic misc misc/dummy \
 power process process/dummy render render/software sensor sensor/dummy stdlib storage storage/generic \
 thread thread/pthread time time/unix timer timer/unix tray tray/dummy video video/yuv2rgb
SDL3_FILES := $(wildcard $(SDL3_SRC)/src/*.c) $(foreach d,$(SDL3_SUBDIRS),$(wildcard $(SDL3_SRC)/src/$(d)/*.c))
SDL3_OBJS := $(patsubst $(SDL3_SRC)/src/%.c,$(SDL3_DIR)/%.o,$(SDL3_FILES))
SDL3_FLAGS := -nostdlibinc -Iuser/libsdl3 -I$(SDL3_SRC)/include -I$(SDL3_SRC)/src -Iinclude/libc -MMD -MP
SDL3_CC ?= clang
SDL3_CFLAGS := --target=$(USER_TRIPLE) $(USER_AFLAGS) -ffreestanding -fno-pic -fno-pie \
 -ftls-model=local-exec -ffunction-sections -fdata-sections -std=gnu11 -Os -Iinclude -Iuser $(SDL3_FLAGS)

$(SDL3_DIR)/%.o: $(SDL3_SRC)/src/%.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL3_CFLAGS) -c $< -o $@

# Generate only the four adapted sources, leaving the SDL checkout untouched.
# Register the native backends ahead of SDL's optional fallback drivers.
$(SDL3_DIR)/video/SDL_video.c: $(SDL3_SRC)/src/video/SDL_video.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	sed '/^static VideoBootStrap \*bootstrap\[\] = {/i extern VideoBootStrap KRNL_bootstrap;' $< | sed '/^static VideoBootStrap \*bootstrap\[\] = {/a\    \&KRNL_bootstrap,' > $@
$(SDL3_DIR)/audio/SDL_audio.c: $(SDL3_SRC)/src/audio/SDL_audio.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	sed '/^static const AudioBootStrap \*const bootstrap\[\] = {/i extern AudioBootStrap KRNL_AUDIO_bootstrap;' $< | sed '/^static const AudioBootStrap \*const bootstrap\[\] = {/a\    \&KRNL_AUDIO_bootstrap,' > $@
# krnl uses UTC and has no langinfo.h or tm_gmtoff.
$(SDL3_DIR)/time/unix/SDL_systime.c: $(SDL3_SRC)/src/time/unix/SDL_systime.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	sed '/^#include <langinfo.h>/d; s/(int)tm->tm_gmtoff/0/' $< > $@
# krnl has pthreads but no scheduling policy controls.
$(SDL3_DIR)/thread/pthread/SDL_systhread.c: $(SDL3_SRC)/src/thread/pthread/SDL_systhread.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	sed '/^bool SDL_SYS_SetThreadPriority(/,/^}/c\bool SDL_SYS_SetThreadPriority(SDL_ThreadPriority priority) { (void)priority; return SDL_Unsupported(); }' $< > $@
$(addprefix $(SDL3_DIR)/,thread/pthread/SDL_systhread.o video/SDL_video.o audio/SDL_audio.o time/unix/SDL_systime.o): $(SDL3_DIR)/%.o: $(SDL3_DIR)/%.c
	$(SDL3_CC) $(SDL3_CFLAGS) -I$(SDL3_SRC)/src/$(dir $*) -c $< -o $@

SDL3_NATIVE := $(patsubst user/libsdl3/%.c,$(SDL3_DIR)/%.o,$(wildcard user/libsdl3/krnl_*.c)) \
 $(patsubst user/libsdl3/%.cc,$(SDL3_DIR)/%.o,$(wildcard user/libsdl3/krnl_*.cc))
$(SDL3_DIR)/krnl_%.o: user/libsdl3/krnl_%.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL3_CFLAGS) -Wall -Wextra -c $< -o $@
$(SDL3_DIR)/krnl_%.o: user/libsdl3/krnl_%.cc user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	$(CXX) $(USER_CXXFLAGS) $(SDL3_FLAGS) -c $< -o $@
$(SDL3_LIB): $(SDL3_OBJS) $(SDL3_NATIVE)
	rm -f $@ && $(AR) rcs $@ $^
-include $(SDL3_OBJS:.o=.d) $(SDL3_NATIVE:.o=.d)

$(SDL3_DIR)/smoke.o: user/libsdl3/smoke.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL3_CFLAGS) -Wall -Wextra -Werror -c $< -o $@
$(SDL3_DIR)/clear.o: $(SDL3_SRC)/examples/renderer/01-clear/clear.c user/libsdl3/sdl3.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL3_CFLAGS) -c $< -o $@
$(USER_DIR)/sdl3smoke.elf $(USER_DIR)/sdl3clear.elf: $(USER_DIR)/sdl3%.elf: $(SDL3_DIR)/%.o $(SDL3_LIB) $(USER_GL_LIB) $(LIBC_LIB) $(USER_LIB) $(USER_LD)
	$(LD) -T $(USER_LD) -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter %.o %.a,$^)
-include $(SDL3_DIR)/smoke.d $(SDL3_DIR)/clear.d
ifeq ($(SDL3_TEST),1)
USER_ELFS += $(USER_DIR)/sdl3smoke.elf $(USER_DIR)/sdl3clear.elf
$(BUILD_DIR)/hal/boot_mods.o: private ASFLAGS += -DKRNL_SDL3_TEST
$(BUILD_DIR)/hal/hal.o: private CXXFLAGS += -DKRNL_SDL3_TEST
endif

.PHONY: sdl3 test-sdl3
sdl3: $(SDL3_LIB)
test-sdl3:
	$(MAKE) ARCH=x86_64 INTERACTIVE=1 SDL3_TEST=1 build/x86_64-efi-sdl3/esp/EFI/BOOT/BOOTX64.EFI
	python3 scripts/test-sdl3.py
