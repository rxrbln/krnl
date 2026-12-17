// Tests of the OpenGL 4 extensions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// check() is called with the name and the result of every test that is run, which skip() is asked for before; why: what the
// context lacks for it, or null
void gl4_tests(void (*check)(const char* name, bool ok), bool (*skip)(const char* name, const char* why));
// The same for OpenGL 4.3; skip() gets what the context lacks for a test, only (or null) is a part of the names to run
void gl43_tests(void (*check)(const char* name, bool ok), void (*skip)(const char* name, const char* why), const char* only);
