// Extended dynamic linker interface (dladdr, RTLD_NOLOAD, RTLD_NODELETE, ld.so ext ABI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef RTLD_NOLOAD
#define RTLD_NOLOAD   0x0004
#endif
#ifndef RTLD_NODELETE
#define RTLD_NODELETE 0x1000
#endif

#ifndef _KRNL_DL_INFO_DEFINED
#define _KRNL_DL_INFO_DEFINED
typedef struct {
    const char* dli_fname;
    void*       dli_fbase;
    const char* dli_sname;
    void*       dli_saddr;
} Dl_info;
#endif

int dladdr(const void* addr, Dl_info* info);

#ifdef __cplusplus
} // extern "C"

namespace krnl_dl {

constexpr uint32_t kDlExtOpsMagic = 0x444C4558u; // "DLEX"

// Extended callbacks published by ld.so into libc.so via __krnl_dl_ext_ops.
struct DlExtOps {
    uint32_t magic;
    int   (*dladdr)(const void* addr, Dl_info* info);
    void* (*dlsym_at)(void* handle, const char* symbol, const void* caller_pc);
};

} // namespace krnl_dl
#endif
