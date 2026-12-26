// Kernel functions that the ath9k objects need outside of the kernel, for linux_ref.sh
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
unsigned long jiffies; void *kmalloc_caches[4][64];
void __const_udelay(unsigned long x) {} void __udelay(unsigned long x) {}
void *__kmalloc_noprof(size_t n, unsigned f) { return calloc(1, n); } void *__kmalloc_cache_noprof(void *c, unsigned f, size_t n) { return calloc(1, n); }
void *devm_kmalloc(void *d, size_t n, unsigned f) { return calloc(1, n); } void *devm_kmemdup(void *d, const void *s, size_t n, unsigned f) { return memcpy(malloc(n), s, n); }
void kfree(const void *p) {} void *__netdev_alloc_skb(void *d, unsigned n, unsigned f) { return 0; }
void _dev_err(void *d, const char *f, ...) { printf("dev_err %s\n", f); } int _printk(const char *f, ...) { printf("printk %s\n", f); return 0; }
void *freq_reg_info(void *w, unsigned f) { return 0; } void get_random_bytes(void *p, size_t n) { memset(p, 0x42, n); } void *ieee80211_get_channel_khz(void *w, unsigned f) { return 0; }
long ktime_get_raw(void) { return 0; } const char *reg_initiator_name(int i) { return ""; } int scnprintf(char *b, size_t n, const char *f, ...) { return 0; }
void sort(void *b, size_t n, size_t s, int (*c)(const void *, const void *), void *sw) { qsort(b, n, s, c); } void wiphy_apply_custom_regulatory(void *w, const void *r) {}
