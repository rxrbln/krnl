# Run from the checkout root after make ARCH=x86_64 sdk.
# make -f scripts/vram-probe.mk
include build/x86_64/sdk.mk

build/x86_64/vram-probe: scripts/vram-probe.cc $(KRNL_HEADERS) $(KRNL_LIBS) build/x86_64/sdk.mk
	$(KRNL_CXX) $(KRNL_CXXFLAGS) -O2 -Wall -Wextra -Werror -c $< -o $@.o
	$(KRNL_LD) $(KRNL_LDFLAGS) -o $@ $@.o $(KRNL_LIBS)
