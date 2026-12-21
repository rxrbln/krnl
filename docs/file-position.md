# File positions: kFilePosition, O_APPEND

`include/abi/ring.h` has the exact fields of the operations below.

## Programs

- The kernel keeps one position for each open file. Descriptors made by `kDup2`, `kFork` and `kSpawn` share it, and it
  survives `kExec`. Pipes, sockets and terminals have none: `kErrInval`.
- `kRead` and `kWrite` do not use it, they name their offset in `aux[1]`. A program gets the position, reads or writes
  there and sets the new one. With `kPositionHold` others wait in between, so a transfer of several requests is not
  mixed with one of another thread or process.
- `kPositionSet` ends the hold, as do closing the last descriptor, `kExec` and the end of the thread. Files of
  `kServeFiles` servers and of `/boot` can be held. Other files may make a reader wait for ever, so they are not held.
- A thread that holds a position gets its signals when it has set it: a handler may write to the same file. Signals
  that end the process act at once.
- `usr::FilePosition`, `usr::write_all` and `usr::FileReader` in `user/common/file_position.h` do this for programs
  without libc.
- `kStat` with `addr` = 0 asks for the open file, also after it was renamed.

## libc

- `read`, `write` and `lseek` use the position of the kernel, streams use these. A stream reads ahead; `fflush`,
  `fclose` and `exit` set the position back to where the program stopped reading. In the child of a fork, input that the
  parent had read ahead does not count.
- `system()` passes on descriptors 0 to 2 whatever they are. Call `fflush(stdin)` before it if the command shall go
  on reading where the stream is.
- The shell opens the files of `<`, `>` and `>>` and passes them on without a process in between.

## Services

A file system registers with `kServeFiles`. It then gets

- `kStat` with a `fid` instead of a path. The reply is the same.
- `kIpcFlagAppend` in `reserved` of writes to files opened with `kOpenAppend`: the data goes to the end of the file,
  whatever `file_offset` is. Appends of several open files do not overwrite each other. A `write()` of more than
  2 KiB is several requests, between which others can append.

- `kFtruncate` for files opened for writing (`/ext2`, `/fat`, `/host`, `/nfs`).

`filetest` checks all this on `/ext2/tmp`, `filetest --directory DIR` on any other file system. A FAT volume
has to be mounted first ([mounting.md](mounting.md)), `/host` needs `echo start p9-srv > /proc/svc`.

A file that is deleted or replaced stays for those who have it open and is free after the last close. `/ext2` puts it
into the orphan list of the super block, so that the next mount releases it if the machine
stopped before. On `/fat` its clusters stay allocated in that case. If a process ends while a server still opens a file
for it, the kernel closes that file when the answer comes. `filetest --hold FILE...` deletes files it has open and
waits, to test this.

## File mappings

For a shared file mapping, ext2-srv returns one private SHM id per page in
the reply to `kMap`. The kernel checks ownership and pins the frames directly
in the caller's VMAs. Aliases and forked processes share the same frames.
A mapping follows the inode across close and rename. Reads and writes to
the file also see mapped data. The last unmap or process exit lets the
server write back and discard unused pages. `msync` and `fsync` flush the volume.
Both `MS_SYNC` and `MS_ASYNC` currently wait for the flush.

Mapping is eager. Private mappings copy the initial file contents with
`pread`. Shared mappings require a server advertising `kServeMap`. Each
page must start before EOF. Truncation clears discarded bytes in existing
mappings without raising SIGBUS. Executable and fixed file mappings are
unsupported. `filetest` and `vmmtest` exercise these paths.

Run `/boot/filetest` to check mapped file truncation and regrowth, unlink
and replacement, concurrent writers, and cleanup after process exit.
For a larger run, `/boot/filetest --mmap-stress` maps 4096 pages in each
of four successive children (16 MiB per child on a 4 KiB page system).
The test checks writeback and samples `shm_pages` in `/proc/meminfo` before,
during and after mapping. Run on a quiet guest because this counter is
system-wide.
