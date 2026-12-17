# SDL 1.2 ships standalone probes instead of a testautomation executable.
# Give main and the shared ThreadFunc symbol private names in each translation unit.
SDL12_AUTO := $(SDL12_DIR)/automation
SDL12_PROBES := testver testplatform testvidinfo testkeys testerror testfile testiconv testblitspeed testsem testtimer
SDL12_AUTO_OBJS := $(addprefix $(SDL12_AUTO)/,$(addsuffix .o,runner fixtures $(SDL12_PROBES)))

$(SDL12_AUTO)/test%.o: $(SDL12_SRC)/test/test%.c user/libsdl12/automation.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL12_FLAGS) -Dmain=test$*_main -DThreadFunc=test$*_thread -c $< -o $@

$(SDL12_AUTO)/runner.o: user/libsdl12/automation.c user/libsdl12/automation.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) $(SDL12_FLAGS) -DSDL12_PROBES='$(foreach name,$(SDL12_PROBES),PROBE($(name)))' -Wall -Wextra -Werror -c $< -o $@

$(SDL12_AUTO)/fixtures.o: user/libsdl12/fixtures.S $(SDL12_SRC)/test/sample.bmp $(SDL12_SRC)/test/utf8.txt user/libsdl12/automation.mk
	@mkdir -p $(dir $@)
	$(SDL3_CC) --target=$(USER_TRIPLE) $(USER_AFLAGS) -I$(SDL12_SRC)/test -c $< -o $@

$(USER_DIR)/sdl12auto.elf: $(SDL12_AUTO_OBJS) $(SDL12_LIB) $(USER_GL_LIB) $(LIBC_LIB) $(USER_LIB) $(USER_LD)
	$(LD) -T $(USER_LD) -z max-page-size=4096 --gc-sections -nostdlib -o $@ $(filter %.o %.a,$^)

-include $(SDL12_AUTO_OBJS:.o=.d)
