#!/bin/sh
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
#
# make ARCH=bfin CXX=scripts/rivr-cxx.sh: the kernel and its programs compiled by rivr
# GCC writes the dependencies, and gets what is no compilation of C++.

gcc=${BFIN_PREFIX:-bfin-elf-}g++
rivr=${RIVR:-rivr/build/rivr}
src= out= compile= deps= last=
for arg; do
	case $arg in
	-c) compile=1 ;;
	-MMD) deps=1 ;;
	*.cc) src=$arg ;;
	esac
	[ "$last" = -o ] && out=$arg
	last=$arg
done
if [ ! "$compile" ] || [ ! "$src" ]; then exec "$gcc" "$@"; fi
fail() { rm -f "$out"; exit 1; }
if [ "$deps" ]; then "$gcc" "$@" -E || fail; fi # the text in the place of the object

n=$#
while [ $n -gt 0 ]; do
	arg=$1; shift; n=$((n - 1))
	case $arg in
	-I | -D | -U | -include | -isystem) set -- "$@" "$arg" "$1"; shift; n=$((n - 1)) ;;
	-fPIC | -fPIE) set -- "$@" --pic ;;
	-I* | -D* | -U* | -O* | -std=* | -fno-exceptions | -fno-rtti | -f*threadsafe-statics | -ffreestanding | -f*-sections)
		set -- "$@" "$arg" ;;
	esac
done
"$rivr" --target bfin-krnl -c "$@" "$src" -o "$out" || fail
