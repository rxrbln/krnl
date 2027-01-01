// Two copies of this library in one source file have to be the same one. Each header includes this before its guard
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Made by scripts/make-unicode.py --copy: the number is the SHA-256 of all other headers, its first 64 bits

#if defined(LIB_UNICODE_COPY) && LIB_UNICODE_COPY != 0x7b1f178d576413c5u
#error "two versions of lib/unicode"
#endif
#define LIB_UNICODE_COPY 0x7b1f178d576413c5u
