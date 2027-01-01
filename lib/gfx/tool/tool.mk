# The tool that writes spans, with the GLSL front end of gpu/core, for the machine that builds: make -f lib/gfx/tool/tool.mk O=<dir>
# Copyright (C) 2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
O     ?= objs/host/gfx-tool
HOSTCXX ?= c++
SRC := lib/gfx/tool/glsl2span.cc gpu/core/shader/ir.cc gpu/core/shader/webs.cc gpu/core/shader/doubles.cc $(wildcard gpu/core/shader/glsl/*.cc) gpu/core/shader/spirv.cc
OBJ := $(SRC:%.cc=$(O)/%.o)
GLSL := $(sort $(wildcard lib/gfx/glsl/*.glsl))
$(O)/pixel_gen.h: $(O)/glsl2span $(GLSL)
	$(O)/glsl2span $@.new $(GLSL) && mv $@.new $@
$(O)/glsl2span: $(OBJ)
	$(HOSTCXX) -o $@ $(OBJ)
# Objects of another compiler do not stay
$(shell mkdir -p $(O); echo '$(HOSTCXX) $(HOSTOPT)' | cmp -s - $(O)/.hostcxx || echo '$(HOSTCXX) $(HOSTOPT)' > $(O)/.hostcxx)
$(O)/%.o: %.cc $(O)/.hostcxx
	@mkdir -p $(@D)
	$(HOSTCXX) -std=c++20 $(HOSTOPT) -ffp-contract=off -fno-rtti -Iinclude -Iuser -Igpu -MMD -MP -c $< -o $@
-include $(OBJ:.o=.d)
