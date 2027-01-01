// Standard C/POSIX time types and clock/calendar declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef _KRNL_TIME_T_DEFINED
#define _KRNL_TIME_T_DEFINED
typedef int64_t time_t;
#endif
typedef int64_t clock_t;
typedef int32_t clockid_t;

#define CLOCKS_PER_SEC  1000000L
#define CLOCK_REALTIME  0
#define CLOCK_MONOTONIC 1

struct timespec {
    time_t tv_sec;
    long   tv_nsec;
};

struct tm {
    int         tm_sec;
    int         tm_min;
    int         tm_hour;
    int         tm_mday;
    int         tm_mon;
    int         tm_year;
    int         tm_wday;
    int         tm_yday;
    int         tm_isdst;
    long        tm_gmtoff;
    const char* tm_zone;
};

time_t     time(time_t* tloc);
clock_t    clock(void);
double     difftime(time_t time1, time_t time0);
time_t     mktime(struct tm* tm);
struct tm* gmtime(const time_t* timep);
struct tm* gmtime_r(const time_t* timep, struct tm* result);
struct tm* localtime(const time_t* timep);
struct tm* localtime_r(const time_t* timep, struct tm* result);
size_t     strftime(char* s, size_t max, const char* format, const struct tm* tm);
int        clock_gettime(clockid_t clk_id, struct timespec* tp);
int        nanosleep(const struct timespec* req, struct timespec* rem);

#ifdef __cplusplus
}
#endif
