#!/bin/sh
# build.sh: sdhci against a model of the controller with an SD card -> objs/host/sdhci-test/sdhci_test
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
cd "$(dirname "$0")/../../.." || exit 1
mkdir -p objs/host/sdhci-test
rm -f objs/host/sdhci-test/sdhci_test
clang++ -std=c++20 -O1 -g -Wall -Wextra -Werror -DKRNL_HOST_MMIO -fsanitize=undefined -fsanitize-trap=all \
    -I. -Iinclude -Iblk -Iuser tests/host/sdhci-test/sdhci_test.cc -o objs/host/sdhci-test/sdhci_test
