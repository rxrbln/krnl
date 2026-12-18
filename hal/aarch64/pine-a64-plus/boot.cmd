# U-Boot startup script for the PINE A64+
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

echo "krnl for PINE A64+"
setenv fdt_high 0x47f00000
setenv bootargs rshd.disable
if test "${pine_gui}" = 1; then
    setenv bootargs "${bootargs} pine.gui=1"
fi
if test "${pine_audio}" = 1; then
    setenv bootargs "${bootargs} pine.audio=1"
fi
if test "${pine_mali}" = 1; then
    setenv bootargs "${bootargs} pine.mali=1"
fi
if test "${pine_de2}" = 1; then
    setenv bootargs "${bootargs} pine.de2=1"
fi
if test -n "${pine_nfs}"; then
    setenv bootargs "${bootargs} nfs=${pine_nfs}"
fi
if fatload mmc 0:1 0x49000000 pine-a64-plus.itb; then
    echo "Starting krnl. Look for the krnl on PINE A64+ banner."
    bootm 0x49000000
    echo "krnl bootm returned. Photograph the U-Boot output."
else
    echo "Could not load pine-a64-plus.itb from the SD card."
fi
