# Build sdl2-compat's full SDL_test library and testautomation suite.
SDL2_AUTO_DIR := $(SDL2_DIR)/automation
SDL2_AUTO_SRC := $(wildcard $(SDL2_SRC)/src/test/SDL_test_*.c $(SDL2_SRC)/test/testautomation*.c)
SDL2_AUTO_TESTS := $(patsubst $(SDL2_SRC)/%.c,$(SDL2_AUTO_DIR)/%.o,$(SDL2_AUTO_SRC))
SDL2_AUTO_OBJS := $(SDL2_AUTO_TESTS) $(SDL2_AUTO_DIR)/launcher.o

$(SDL2_AUTO_DIR)/test/testautomation.o: private SDL2_FLAGS += -Dmain=SDL2_AutomationMain
$(SDL2_AUTO_DIR)/launcher.o: user/libsdl2/automation.c
$(SDL2_AUTO_TESTS): $(SDL2_AUTO_DIR)/%.o: $(SDL2_SRC)/%.c
$(SDL2_AUTO_OBJS): $(SDL2_INCLUDE)/SDL2/SDL_config.h user/libsdl2/automation.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL2_FLAGS) -DHAVE_LIBC=1 -DSIZEOF_VOIDP=__SIZEOF_POINTER__ -c $(filter %.c,$^) -o $@

$(USER_DIR)/sdl2auto.elf: $(SDL2_AUTO_OBJS) $(SDL2_LIB) $(USER_GL_LIB) $(LIBC_LIB) $(USER_LIB) $(USER_LD)
	$(LD) -T $(USER_LD) -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter %.o %.a,$^)

-include $(SDL2_AUTO_OBJS:.o=.d)
