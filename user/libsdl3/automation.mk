# Build the complete SDL3 testautomation runner and SDL_test support library.
SDL3_AUTO := $(SDL3_DIR)/automation
SDL3_TEST_OBJS := $(patsubst $(SDL3_SRC)/src/test/%.c,$(SDL3_AUTO)/%.o,$(wildcard $(SDL3_SRC)/src/test/*.c))
SDL3_AUTO_OBJS := $(patsubst $(SDL3_SRC)/test/%.c,$(SDL3_AUTO)/%.o,$(wildcard $(SDL3_SRC)/test/testautomation*.c))
$(SDL3_AUTO)/SDL_test_%.o: $(SDL3_SRC)/src/test/SDL_test_%.c user/libsdl3/automation.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL3_CFLAGS) -c $< -o $@
$(SDL3_AUTO)/%.o: $(SDL3_SRC)/test/%.c user/libsdl3/automation.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL3_CFLAGS) -DHAVE_BUILD_CONFIG -c $< -o $@
$(USER_DIR)/sdl3auto.elf: $(SDL3_AUTO_OBJS) $(SDL3_TEST_OBJS) $(SDL3_LIB) $(USER_GL_LIB) $(LIBC_LIB) $(USER_LIB) $(USER_LD)
	$(LD) -T $(USER_LD) -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter %.o %.a,$^)
-include $(SDL3_TEST_OBJS:.o=.d) $(SDL3_AUTO_OBJS:.o=.d)
