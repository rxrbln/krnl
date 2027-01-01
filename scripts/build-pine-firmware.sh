#!/bin/sh
# Build the firmware for the PINE A64+
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

set -eu

repo_dir=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
firmware_dir=${1:-"$repo_dir/build/pine-firmware"}
mkdir -p "$firmware_dir"
firmware_dir=$(CDPATH='' cd -- "$firmware_dir" && pwd)
uboot="$firmware_dir/u-boot"
tfa="$firmware_dir/tf-a"
cross=${CROSS_COMPILE:-aarch64-linux-gnu-}
jobs=${JOBS:-4}

if [ ! -d "$tfa/.git" ]; then
    git clone --branch v2.12.0 --depth 1 https://github.com/ARM-software/arm-trusted-firmware.git "$tfa"
fi
if [ ! -d "$uboot/.git" ]; then
    git clone --branch v2025.10 --depth 1 https://github.com/u-boot/u-boot.git "$uboot"
fi

make -C "$tfa" -j"$jobs" CROSS_COMPILE="$cross" PLAT=sun50i_a64 bl31
cp "$repo_dir/hal/aarch64/pine-a64-plus/sun50i-a64-pine64-plus-u-boot.dtsi" "$uboot/arch/arm/dts/"
make -C "$uboot" CROSS_COMPILE="$cross" pine64_plus_defconfig
(
    cd "$uboot"
    scripts/config --enable USB_KEYBOARD --enable VIDEO_DT_SIMPLEFB --enable OF_BOARD_SETUP \
        --enable DM_PMIC --enable PMIC_AXP --enable REGULATOR_AXP --enable SYS_I2C_SUN8I_RSB \
        --disable PINE64_DT_SELECTION --set-str OF_LIST sun50i-a64-pine64-plus \
        --disable ENV_IS_IN_FAT --disable ENV_IS_IN_MMC --enable ENV_IS_NOWHERE --set-val BOOTDELAY "${PINE_BOOTDELAY:-3}" \
        --set-str PREBOOT 'if env exists mmc_bootdev; then usb start; fi' \
        --set-str BOOTCOMMAND 'if env exists fel_scriptaddr; then source ${fel_scriptaddr}; elif fatload mmc 0:1 ${scriptaddr} boot.scr; then source ${scriptaddr}; fi'
)
make -C "$uboot" CROSS_COMPILE="$cross" olddefconfig
make -C "$uboot" -j"$jobs" CROSS_COMPILE="$cross" \
    BL31="$tfa/build/sun50i_a64/release/bl31.bin" SCP=/dev/null
