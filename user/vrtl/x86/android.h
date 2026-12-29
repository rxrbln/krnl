// vrtl: "vrtl android", modern Android app virtualization in a Linux MicroVM
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

namespace vrtl {

// Entry point for "vrtl android [OPTIONS] IMAGE [APK_OR_PACKAGE]" and "vrtl android inspect FILE.apk".
int run_android(int argc, char** argv);

} // namespace vrtl
