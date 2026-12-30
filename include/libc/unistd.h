// Minimal POSIX system call wrapper declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef _KRNL_SSIZE_T_DEFINED
#define _KRNL_SSIZE_T_DEFINED
typedef intptr_t ssize_t;
#endif
#ifndef _KRNL_PID_T_DEFINED
#define _KRNL_PID_T_DEFINED
typedef int32_t pid_t;
#endif
#ifndef _KRNL_OFF_T_DEFINED
#define _KRNL_OFF_T_DEFINED
typedef int64_t off_t;
#endif
#ifndef _KRNL_UID_T_DEFINED
#define _KRNL_UID_T_DEFINED
typedef uint32_t uid_t;
typedef uint32_t gid_t;
#endif

#define STDIN_FILENO  0
#define STDOUT_FILENO 1
#define STDERR_FILENO 2

#define F_OK 0
#define X_OK 1
#define W_OK 2
#define R_OK 4

#ifndef SEEK_SET
#define SEEK_SET 0
#define SEEK_CUR 1
#define SEEK_END 2
#endif

ssize_t read(int fd, void* buf, size_t count);
ssize_t write(int fd, const void* buf, size_t count);
ssize_t pread(int fd, void* buf, size_t count, off_t offset);
ssize_t pwrite(int fd, const void* buf, size_t count, off_t offset);
off_t   lseek(int fd, off_t offset, int whence);
extern char** environ;

int     ftruncate(int fd, off_t length);
int     truncate(const char* path, off_t length);
ssize_t readfile(int dirfd, const char* pathname, void* buf, size_t count, int flags);
ssize_t writefile(int dirfd, const char* pathname, const void* buf, size_t count, int flags);
int     close(int fd);
int     dup(int oldfd);
int     dup2(int oldfd, int newfd);
int     dup3(int oldfd, int newfd, int flags); // O_CLOEXEC
int     isatty(int fd);
int     access(const char* path, int mode);
int     chdir(const char* path);
char*   getcwd(char* buf, size_t size);
int     fchown(int fd, uid_t uid, gid_t gid);
ssize_t readlink(const char* path, char* buf, size_t size);
int     link(const char* oldpath, const char* newpath);
int     unlink(const char* path);
int     rmdir(const char* path);
int     rename(const char* oldpath, const char* newpath);
int     symlink(const char* target, const char* linkpath);
int     fsync(int fd);
void    sync(void);
int     pipe(int fds[2]);
int     pipe2(int fds[2], int flags); // O_CLOEXEC, O_NONBLOCK
pid_t   fork(void);
#define _SC_PAGESIZE          30
#define _SC_PAGE_SIZE         _SC_PAGESIZE
#define _SC_NPROCESSORS_CONF  83
#define _SC_NPROCESSORS_ONLN  84
#define _SC_CHILD_MAX         1
#define _SC_CLK_TCK           2
#define _SC_OPEN_MAX          4

int     execv(const char* path, char* const argv[]);
int     execvp(const char* file, char* const argv[]);
int     execve(const char* path, char* const argv[], char* const envp[]);
long    sysconf(int name);
int     getopt(int argc, char* const argv[], const char* optstring);
extern char* optarg;
extern int   optind;
extern int   opterr;
extern int   optopt;
pid_t   getpid(void);
uid_t   getuid(void);
uid_t   geteuid(void);
gid_t   getgid(void);
gid_t   getegid(void);
int     setuid(uid_t uid);
int     setgid(gid_t gid);
int     getgroups(int size, gid_t* list);
int     setgroups(size_t size, const gid_t* list);
int     chown(const char* path, uid_t uid, gid_t gid);
int     gethostname(char* name, size_t len);
int     kill(pid_t pid, int sig);
unsigned int sleep(unsigned int seconds);
int     usleep(uint32_t usec);
void    _exit(int status) __attribute__((noreturn));

#ifdef __cplusplus
}
#endif
