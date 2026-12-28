# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
include build/x86_64/sdk.mk
build/x86_64/renoir_metadata: gpu/drivers/amd-gcn/test/renoir_metadata.c $(KRNL_LIBS)
	$(KRNL_CC) $(KRNL_CFLAGS) -O2 -c $< -o $@.o
	$(KRNL_LD) $(KRNL_LDFLAGS) -o $@ $@.o $(KRNL_LIBS)
