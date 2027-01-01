# Mounting File Systems

krnl mounts no disk on its own. At boot only the volume that `root=` names on the kernel command line is mounted, on `/`;
`/tmp` is then a volume in memory. Without `root=`, `/` is in memory as well, and `/ext2` is an empty ext2 volume in memory: the contents
of both are gone at power-off. All other volumes are mounted on request.

## Naming a volume

| Name | Volume |
|------|--------|
| `/dev/blk0p2` | this partition (or a whole disk without a partition table, `/dev/blk1`) |
| `PARTUUID=...` | partition with this ID: the GUID of GPT, or disk signature and number of MBR (`1234abcd-02`), as in `/dev/blk0.parts` |
| `UUID=...`, `LABEL=...` | volume with this ID or label (ext2/3/4, btrfs, ReiserFS v3.6, FAT, exFAT, XFS, swap, ISO 9660), as `blkid` shows them |
| `tftp` | `root=` only: the image `ext2-net.img` of the TFTP server, loaded into memory |

All `mkfs.*` tools and `fdisk` warn on existing filesystem, swap, LUKS, and partition-table signatures via the shared `blkid` prober and offer interactively to wipe them (`-w auto|always|never` in `fdisk`, force flag or prompt in `mkfs.*`). Use `wipefs` to inspect (`wipefs /dev/blk0p1`) or erase (`wipefs -a /dev/blk0p1`, `-o <offset>`, `-i`, `-n`, `-t <types>`) stale signatures directly.

The order of the disks may change between boots, so prefer an ID to `/dev/blkN`. A name that fits several volumes is refused.

## root=

    root=/dev/blk0p2
    root=UUID=11111111-2222-3333-4444-555555555555

- krnl waits up to 15 s for the volume, since a USB disk appears late. After that it logs `[mount] ...: not found, or not unique`, and
  `/` is an empty ext2 volume in memory.
- The volume is mounted for writing under the rules below. Mounting alone writes nothing to it.
- The command line comes from the boot loader (see [remote-login.md](remote-login.md) for x86), and from `bootargs` in `/chosen` of the device
  tree or Open Firmware on aarch64, riscv64, ppc, ppc64 and sparc64. mips64 passes none.
- GRUB, EFI: `chainloader /BOOTX64.EFI root=UUID=...`
- `make run` passes `CMDLINE`, by default `root=/dev/blk0p2`: the partition of `build/<arch>/disk.img`.

## nfs= and smb=

    nfs=10.0.2.2:/export
    smb=10.0.2.2:/share user=guest pass=secret

init starts the clients of network volumes that the command line names, on `/nfs` and `/smb`. Without `user=` and `pass=` the SMB client logs in
as a guest. Only root reads `/proc/cmdline`, since it may hold a password. `/dev/smb` tells the state, without the password.

## mount and umount

    mount LABEL=data /data
    mount /dev/blk1p1 /usb rw
    umount /usb

- Only a writer with kCapSuper can do this: the shell of root, not the programs it starts. A volume is read only unless `rw` is given.
- init starts a server for the volume: `ext2-srv`, `fat-srv`, `iso9660-srv` or `hfs-srv`, the first one that knows the format. ISO 9660 and HFS+
  are always read only. ext2, ext3 and ext4 stay read only if writing is not safe; the kernel log has the reason
  (see [device-model.md](device-model.md)). The journal of ext3 and ext4 is replayed after a power cut, no `fsck` is needed.
- `umount` stores all changes and ends the server. It fails while files of the volume are open or programs from it run. The root volume cannot be unmounted.
- A mount has a 25 s work budget. Init keeps answering status reads and supervising other services while the mount runs.
  Concurrent service changes return `kErrBusy`. The worker checks the deadline between requests, so a device call already
  in progress can delay cleanup. A busy or failed unmount leaves the volume registered.
- With a disk root, `stop ext2-srv` and `load ext2-srv` are refused. Only the coordinated kexec handoff can unmount it.
  With a memory root, init refuses `kill`, `restart` and `load` of the root tmpfs server. The separate in-memory
  `/ext2` instance may still be stopped to make room for a test volume.
- The server opens the volume exclusively, so it cannot be mounted twice.
- The shell passes the command to init through `/proc/svc`: `echo "mount LABEL=data /data" > /proc/svc` does the same.

`mount <service> <directory>` with any other first argument binds the path of a service, as before.

## Directories

Reading a directory gives the names, each separated from the next by a NUL byte, since a name can hold a line feed. The name of a directory ends in `/`.
The listing can have any size: read until the end. A server collects it when offset 0 is read and serves the rest from that copy, so names neither repeat nor
get lost while the directory changes (`usr::OpenFiles::read_dir()` in `user/common/open_files.h`). `scripts/test-listings.py` and `scripts/test-nfs.py` check
directories with 700 long names.

## Symbolic links

A link leads wherever its target points, also into another mount, `/dev` or `/proc`. An absolute target starts at `/` of the whole system, not at the root of
the volume that holds the link: `/etc/x` on a disk mounted at `/sd` means `/etc/x` and not `/sd/etc/x`. `ext2-srv`, `btrfs-srv`, `tmpfs-srv`,
`squashfs-srv`, `udf-srv`, `hfs-srv` and `iso9660-srv` (Rock Ridge) have links.

The server does not follow a link, since only the kernel knows the mounts. It replies `kErrLink` with the target and the length of the path behind the link
(`usr::walk()` and `usr::reply_link()` in `user/common/path_walk.h`). The kernel puts the new path together as the process sees it, with its binds, and asks the
server that is responsible for it (`follow_link()` in `kern/vfs.cc`). Each server checks the permissions of its part. A link costs one more message, a path without
links nothing. After 40 links the path counts as missing. As in every path, `..` removes the name before it, also if that is a link.

A volume that is mounted read only refuses changes, but looks up their paths first: a link on it may lead to a place that can be written.

In a shared directory with the sticky bit, as `/tmp`, only links of the user or of the owner of the directory are followed; `readlink` shows the others.

`rmdir` passes `kUnlinkDir` with `kUnlink`: the server refuses a file with `kErrNotDir`. A directory with entries is neither removed nor replaced
(`kErrNotEmpty`). `rename` between two mounts fails with `kErrXDev`, and `mv` copies then. A mount point cannot be renamed (`kErrBusy`). Hard links
(`kLink`, `ln`, `link()`) work as `rename` does. `ext2-srv`, `btrfs-srv` and `tmpfs-srv` have them, others refuse with `kErrNotImpl`, which programs see as `EPERM`.
Only the owner links a file that others may not both read and write (`Client::may_link()`).
The paths of the `.ctl` commands of `ext2-srv` follow links within the volume only.

`scripts/test-readonly-links.py` lets Linux fill UDF and HFS+ volumes in QEMU, and follows the links on these, ISO 9660, squashfs and btrfs in a guest.

## Encrypted volumes (LUKS)

    luks dump /dev/blk1p2                      # what the header says; nothing secret
    luks open /dev/blk1p2 secret               # asks for the passphrase
    luks open -k /etc/disk.key /dev/blk1p2 secret
    mount /dev/mapper/secret /secret rw
    umount /secret
    luks close secret                          # stores all changes and erases the key

- LUKS1 and LUKS2 with `aes-xts-plain64` and keys of 256 or 512 bits, as `cryptsetup luksFormat` makes them; key slots with PBKDF2 (SHA-1,
  SHA-256, SHA-512), Argon2i or Argon2id; sectors of 512 to 4096 bytes. `luks` refuses other ciphers, integrity protection, detached headers and
  volumes whose re-encryption has not ended, and tells why. If one of the two headers of LUKS2 is damaged, the other one is used.
- The volume is a disk like any other: `/dev/mapper/<name>`, which is also the next free `/dev/blkN`. Partitions and LVM volumes on it are found.
  `mount` takes device paths of up to 31 characters.
- Only uid 0 can open and close volumes. The disk or partition below is held exclusively while the volume is open, and a volume in use cannot be
  closed. If the disk is unplugged, the volume and its key go with it.
- A key file is used as it is, with a newline at its end if it has one; `-k -` reads it from the standard input.
- `luks` derives the key in its own process, on up to as many CPUs as the key slot has lanes, and hands only the key of the volume to `blk-srv`.
  The memory that Argon2 needs (up to 1 GiB with the defaults of `cryptsetup`) has to be free. Programs have 1 GiB of addresses on
  ppc64 and sparc64, and less on 32-bit machines: a slot of 1 GiB cannot be opened there. Use `--pbkdf-memory` with `cryptsetup`.
- The passphrase and derived keys are erased after use, but there is no way yet to keep the memory of `luks` out of the swap area.
- Discards go to the disk only if the header has the flag `allow-discards`, as they show which blocks are unused.

`luks format /dev/blk1p2` makes a LUKS2 volume (AES-256-XTS, Argon2id) and erases what was in its first 16 MiB. `-s` sets the sector size (4096),
`-m` the memory in MiB (256) and `-t` the passes (4) for Argon2id. Key slots are added, changed and removed with `cryptsetup` on Linux.

`root=` cannot name an encrypted volume. That needs `luks` in the boot image, and a step in init before it mounts the root that asks for the
passphrase on the console and then mounts `/dev/mapper/<name>`; `blk-srv` needs no change for it.

Tests: `scripts/test-luks.sh` (headers and keys on the host, against `cryptsetup`), `scripts/test-luks-guest.py` (volumes in a QEMU guest) and
`scripts/test-crypto.cc`.

## Logical volumes (LVM)

`blk-srv` finds the volume groups of LVM2 on all disks, partitions and opened LUKS volumes, and serves their volumes as `/dev/mapper/<group>-<volume>`
and as the next free `/dev/blkN`: the types `linear`, `striped`, `raid0`, `raid1`, `mirror` and `raid5` (all four layouts). Groups are made and changed
with Linux. `echo lvm scan > /dev/blk0.ctl` looks for volumes again; disks that are plugged in are looked at on their own.

### Volumes without one of their disks

| Type | A disk is missing at the start, or is pulled |
|------|----------------------------------------------|
| `raid1`, `mirror` | goes on as long as one leg has all the data |
| `raid5` | goes on without one leg |
| `linear`, `striped`, `raid0` | not there if it has a part on this disk; a mounted one ends with I/O errors |

A volume that goes on keeps its name, number and open files. The others of the group are not touched by it. `cat /dev/blkN.parts` tells the state:

    raid=raid5 state=degraded leg0=blk1:in-sync leg1=blk4:stale leg2=blk3:in-sync sync=37%

- `missing`: the disk is not there. `failed`: it is, but it did not take a write, or what was written to it after a read error.
- `stale`: it gets what is written and is brought up to date, but nothing is read from it. `sync` is the part that is done.
- `doubtful=<n>K`: so much of each leg may have a wrong parity from a power cut, and a leg is missing. What was on it there cannot be read, and nothing
  can be written to the volume until the leg is back.
- `state=read-only`: there is no superblock, bitmap or log in which a missing leg could be recorded.

Before the first write that a leg does not get, all other legs record that it is missing: in the superblocks of dm-raid, as Linux does, or for
`mirror` with the mark `MISSING` in the metadata of the group. If this cannot be written, the write fails. So the leg does not count as good later on,
neither here nor in Linux. A volume that is only found or read is not written to, with two exceptions: a block that one leg cannot read is written again
with the data of the others, and a raid5 volume that lost power without a leg replays its log (see below) when it is found.

A leg that comes back gets the regions that the write-intent bitmap names, or everything if the bitmap does not cover the time it was away. This
starts with the first write to the volume, or with `echo lvm resync > /dev/blk0.ctl`. That command also tries failed legs again, and compares all
copies and the parity of complete volumes: a copy that differs is replaced by that of the leg that is read, a parity is computed from the data.
Resynchronization runs while there are no requests, and at 64 KiB every 100 ms under continuous load.

### What is guaranteed

- Data that was written before a successful `sync` or `fsync()` survives a power cut together with one missing or failing leg, and is never replaced
  by older data of a leg that was away. After a power cut, a block that was written later has its old or its new content.
- *raid5 without a leg* has a write hole: if the power fails between the writes of data and parity, the block of the missing leg in this row cannot be
  computed any more, though nobody wrote to it. `blk-srv` therefore writes such rows to a log first, in the free part of the metadata behind the bitmap,
  and replays it at the next start. Each such write waits for a flush of the disk with the log, so it is slow. Meanwhile the superblocks say that the array
  is not clean, and Linux refuses it after a power cut ("cannot start dirty degraded array") instead of using a wrong parity. The array is clean again after
  about two seconds without writes, and after the replay at the next start in krnl.
- *raid5, power cut while complete, and a leg missing at the next start*: the parity may be wrong and the volume is refused, as in Linux. With all disks
  it starts, and the parity is corrected.

### Limits

- If the leg with the newest data is missing at the start and only an older one is there, the volume starts with the old data if that leg was pulled
  before it could be told: no other disk is there to know better. If it is written to like that, both legs are found to have been used without the other
  once they meet, and every volume with a leg on both is refused until Linux has decided. The same holds for a leg whose superblock cannot be read.
- `mirror` has no superblocks. A disk that is marked `MISSING` stays out of all volumes with redundancy in the group until Linux has repaired it
  (`lvconvert --repair`, or `vgextend --restoremissing`). A write is refused if another volume of the group has its only good leg there. With a log in
  memory (`--mirrorlog core`) everything is copied after each start.
- Not supported: `raid4`, `raid6`, `raid10`, snapshots, thin and cached volumes, and RAID volumes that are being reshaped. More than 64 legs are refused.
- raid5 with one missing leg needs room for the log in the metadata volumes: with less than 24 KiB behind the bitmap it is not written to.
- Disks have to tell their size. A write that several legs did not take at once can leave blocks unreadable until the next start.

### Tests

`tests/host/lvm-test/build.sh` checks where each type puts its data. `scripts/test-lvm.py` needs KVM and static builds of LVM2 (`LVM=`, `DMSETUP=`); a
Linux guest makes the volumes. `host` runs random reads and writes with pulled disks, write and read errors and power cuts, in which the caches of the disks
are lost in part, against a model of what each sector may contain; then Linux compares the data, brings the last pulled disk up to date and checks all copies
and parities. `krnl` pulls USB disks under mounted ext4 volumes. A seed that fails is repeated with `V=1 objs/lvm-test/raid_test <seed> ...`.

## btrfs

`mount /dev/blk0p1 /btrfs rw` changes files and directories of a volume on one device. Reading and writing support zlib, lzo and zstd
compression and all four btrfs checksum types (`crc32c`, `xxhash`, `sha256`, `blake2`). Regular data reads verify sector checksums against
the checksum tree (unless the inode has `NODATASUM`), falling back to mirrored (`dup`) copies on mismatch and failing with an I/O error if no
good copy remains.
A volume is mounted read only, with the reason in the kernel log, if it has

- a log tree that cannot be replayed,
- a feature newer than `no-holes`, `free-space-tree` and `block-group-tree`, or a free space tree that is marked as not valid,
- an extent tree without the blocks of the trees. Versions until 2026-12-23 left it so after any change: `fsck.btrfs -y` makes it again.

Operations are collected in a transaction, which is committed 5 s after its first change at the latest, as the journal of ext4. `sync`, `fsync`,
`umount`, `poweroff` and `reboot` commit at once, and so does a volume that runs out of space, as freed blocks can only be used after a commit.
A power cut leaves the volume as of the last commit, and so does an error in a transaction, which also makes the mount read only. When a block group is full, the service adds another one with the same profile, of up to 1 GiB for data and 256 MiB for
metadata (1 GiB on more than 50 GiB), but not more than a tenth of the device. It does not remove empty ones; Linux does. Some metadata stays
reserved, so that files can be removed from a full volume.

By default, the volume's default subvolume (top level 5 unless changed with `set-default`) is mounted. Another subvolume can be chosen by
path or ID with mount options:

```
mount -t btrfs -o subvol=work /dev/blk0p1 /btrfs
mount -t btrfs -o subvolid=5 /dev/blk0p1 /btrfs
```

Mounting a read-only snapshot mounts read only. Subvolumes and snapshots appear as directories under their parent subvolume. Files cannot be
moved or have hard links from one to another, only copied, and `rmdir` removes an empty one. The rest is up to a tool:

```
btrfs subvolume create /btrfs/work
btrfs subvolume snapshot [-r] /btrfs/work /btrfs/before
btrfs subvolume delete /btrfs/before
btrfs subvolume list /btrfs
btrfs subvolume get-default /btrfs
btrfs subvolume set-default 256 /btrfs
```

A snapshot can be made by the owner of its source, `-r` makes it read only. Only root can delete one that is not empty, or change the default
subvolume, and nobody can delete one that has other subvolumes, open files, is the mounted subvolume, or is the default one. The service frees
the blocks in the background, and goes on after a crash, or with what Linux had begun to remove. The tool writes commands to `/btrfs/.ctl`, as
`snapshot`, `snapshot-ro`, `subvolume`, `delete`, or `set-default` and the arguments, with a NUL between them. Quotas are not counted: Linux
notices that by the generation in their tree, and `btrfs quota rescan` counts them again. Simple quotas make a volume read only.

New data is compressed with `zlib`, `lzo`, or `zstd` in files that ask for it, by default in none, as in Linux:

```
btrfs property set /btrfs/work compression zstd     # or zlib, lzo, none, or "" to remove the property
btrfs property get /btrfs/work
```

The property is that of Linux, the attribute `btrfs.compression`, which krnl stores together with the flags of the inode. Files and directories
get it from their directory when they are made. What a file has already stays as it is, until it is written again. Files with only the flag of
`chattr +c` and no `btrfs.compression` attribute get zstd. Each write is compressed on its own, in pieces of 128 KiB, and only if that saves at
least a sector of 4 KiB: programs that write small pieces gain nothing. The shared freestanding codecs in `user/common/compress.h` and
`user/common/decompress.h` (used across btrfs, squashfs, zstd, and the EFI loader) implement zlib/DEFLATE, LZO1X, and zstd.

Scrub reads all metadata and data in use, in each of their copies, and compares them with their checksums. A damaged copy is written again from a
good one, where the profile has two (`dup`, by default only for metadata), and so are superblocks:

```
btrfs scrub start [-B] [-r] /btrfs    # -B waits for the end, -r only checks
btrfs scrub status /btrfs
btrfs scrub cancel /btrfs
```

Only root can start and cancel it. It runs in the service while no request waits, and for 4 ms in every 50 ms if there always is one. A node with
an older generation than the extent tree tells, as after a lost write, counts as damaged, too. The kernel log has the places of the first 20
damaged copies. "Correctable" are those that `-r` left, or a volume that is mounted read only. The numbers are in the second line of
`/btrfs/.ctl`, and are gone after `umount`; a scrub that was canceled starts from the beginning. All four checksum types (`crc32c`, `xxhash`,
`sha256`, `blake2`) are supported.

If Linux crashed after an `fsync`, the changes since the last commit are in the log tree. A mount with `rw` replays it in one transaction. A mount
that is read only leaves it alone, and shows the files as of the last commit.

`mkfs.btrfs /dev/blk0p2` makes a volume on one device: `-L` sets the label, `-m` and `-d` take `single` or `dup` for metadata and data, `-n` and
`-s` the size of nodes and sectors, `-c` `crc32c`, `xxhash`, `sha256` or `blake2`, `-O ^free-space-tree` and `-O ^block-group-tree` leave these out. `-b` gives the
size of a device that does not tell it, as those in `/dev/mapper`. `-f` is needed where there is a file system.

`fsck.btrfs /dev/blk0p2` checks a volume that is not mounted, with `-d` also the data against its checksums. `-y` repairs what follows from the
other contents: damaged superblocks and nodes from their other copy, the extent, free space and block group trees from all other trees, and
inodes, names, link counts and sizes from each other. Files without a name get into `lost+found`. Nodes without a good copy are reported, and
then only the superblocks and nodes with a good copy are written. When the space trees are made again, a log tree is replayed as well.

`scripts/test-btrfs.sh` changes volumes of several formats at random, with snapshots and with power cuts that lose any of the blocks written
since the last flush, for `btrfs check` and `btrfs restore` to judge. `scripts/test-btrfs-log.py` lets Linux crash while it changes files, and
compares what its replay of the log makes of them with that of the service and of `fsck.btrfs`. `scripts/test-btrfs-tools.sh` makes volumes with
`mkfs.btrfs`, damages volumes at random, and has `btrfs check` judge the repair, and scrub find and repair damaged copies. `tests/zstd_test.cc`
and `tests/compress_test.cc` cross-check the shared codecs against `zlib`, `liblzo2`, and `libzstd`.

## ReiserFS

`reiserfs-srv` reads and writes ReiserFS v3.6 (`ReIsEr2Fs` / `ReIsEr3Fs`, 64 KiB superblock) and legacy v3.5 (`ReIsErFs`, 64 KiB or 8 KiB
superblock) volumes: `mount /dev/blk0p1 /reiserfs rw` (or `-t reiserfs`, `UUID=`, `LABEL=`, `PARTUUID=`). All three directory hash functions
(`r5`, `tea`, `rupasov`/`yura`), inline tail packing (`DIRECT` items for small files, symlinks, large-file tails on close, and shrink
repacking), `INDIRECT` block runs with sparse holes, hard links, symlinks, named FIFOs, device nodes, POSIX advisory record locks, extended
attributes (Linux `.reiserfs_priv/xattrs/<dir_id>.<oid>/<name>`, hidden from root listings and accessed via `.ctl` `xattr-set`/`xattr-get`/`xattr-del`/`xattr-list`),
multi-item directory splitting and coalescing, and full S+ tree balancing (leaf/internal splits, underfull leaf merging, internal borrow/merge,
and root collapse) are supported.

Changes are buffered in the block cache and committed atomically through the internal ReiserFS journal at most 5 s after the first change, or
immediately on `sync`, `fsync`, `umount`, suspend, `poweroff`, and `reboot`. On a write I/O error during commit, dirty state is discarded and
the mount falls back read only to the last committed generation. Unlinked-while-open files record Linux-compatible unlink safe-links
(`0xFFFFFFFF`) and are reclaimed automatically on the next read-write mount after a crash. On a read-write mount after an unclean shutdown,
committed transactions in the journal ring are replayed before serving requests; read-only mounts leave the journal untouched. External journal
devices and volumes marked with filesystem errors mount read only.

`mkfs.reiserfs /dev/blk0p2` formats a ReiserFS v3.6 (or `-v 3.5`) volume: `-l` sets the label, `-b` the block size (1024–8192, default 4096),
`-s` the journal length in blocks, `-h` the directory hash (`r5`, `tea`, `rupasov`), `-B` the size when the device does not report it, and `-f`
overwrites an existing filesystem. `fsck.reiserfs /dev/blk0p2` verifies the S+ tree, item ordering, separators, directories, safe-links, and
block bitmaps; `-y` replays any pending journal transactions, cleans orphans, repairs bitmaps and counters, and automatically rebuilds damaged
S+ trees from intact leaf blocks (or force with `-r` / `--rebuild-tree`, reattaching unreferenced inodes into `/lost+found`).
`tests/reiserfs_test.cc` tests v3.5/v3.6 R/W, tail packing/repacking, 1 KiB B+ tree splits/merging/collapse, safe-link orphan recovery, xattrs,
FIFOs, device nodes, abort rollback, record locks, `UUID=`/`LABEL=`, journal crash recovery, `fsck.reiserfs --rebuild-tree`, and a randomized
fuzz workload. `scripts/test-reiserfs.sh` cross-checks `mkfs.reiserfs`, `reiserfs-srv`, and `fsck.reiserfs --rebuild-tree` (including dirty
journal replay across `r5`, `tea`, and `rupasov` hashes and v3.5/v3.6 formats) against host `mkreiserfs` and `reiserfsck --check`.

## FAT12, FAT16 and FAT32

`fat-srv` mounts all three, with long names (VFAT), on a partition or on a disk without a partition table, as a floppy disk is:
`mount /dev/blk1 /a rw`. The count of clusters decides the type, as the FAT specification of Microsoft says: below 4085 it is FAT12, below
65525 FAT16, else FAT32; the type name in the boot sector is not looked at. Only a volume without a 16-bit FAT size and without a fixed
root is taken as FAT32 with any count, as nothing else can read it.

- Sectors have 512 bytes, clusters up to 32 KiB, and the boot sector ends in 55 AA. A FAT12 or FAT16 volume needs a media byte of F0 or
  F8 to FF and a FAT that covers all its clusters. One to four FATs are kept equal; FAT32 with mirroring off is not treated differently.
- The root of FAT12 and FAT16 is a fixed region: with all its entries in use, creating a name in it fails, as it does on a full disk
  (`kErrNoMem`: the ABI has no code of its own for it). A rename inside a full directory reuses the entries of the old name. Other
  directories grow by one cluster.
- A long name is stored for every name that is not upper case 8.3. Names are UTF-8 for programs and UTF-16 on the volume, and compare
  without case as the up-case table of exFAT folds it. Short names without a long one are read in code page 437. A name that is not UTF-8,
  that has more than 255 units or one of `" * : < > ? \ |` or a control character cannot be created: EINVAL.
- Bad cluster marks stay and their clusters are not used. Free space is counted from the FAT; the FSInfo sector of FAT32 is marked as
  unknown at the first change.
- The service neither reads nor writes the flags for a clean shutdown (in FAT[1] of FAT16 and FAT32, FAT12 has none; and the state
  byte of the boot sector): a volume that was not unmounted elsewhere is mounted without a check, and a volume that krnl did not unmount
  is not marked. `sync` and `umount` store all changes.

`mkfs.fat /dev/blk1p1` makes a volume, of the type that is usual for the size: `-F` sets 12, 16 or 32, `-s` the sectors of a cluster, `-n` the
label, `-i` the volume ID, `-f`, `-r` and `-R` the FATs, root entries and reserved sectors. A size can follow the device, in KiB or with a suffix.
`-I` is needed where there is a file system. `fsck.fat /dev/blk1p1` checks a volume that is not mounted: boot sector, FATs, chains, directories
and long names. `-y` repairs it, and with `-f` lost clusters become files `FSCKnnnn.REC` instead of free space.

Both `fsck` programs only check without an option, and end with 0 for a clean volume, 1 for a repaired one, 4 for a damaged one and 8 if they
cannot run. They and the `mkfs` programs refuse a mounted volume. They share the format with the services by `include/fs/fat.h`,
`include/fs/exfat.h` and `include/fs/btrfs.h`; those for btrfs also use the trees and transactions of `btrfs-srv`. `scripts/test-volume-tools.py` runs them in a QEMU
guest, `scripts/test-fat-tools.sh` damages FAT volumes at random and has dosfstools and mtools judge the repair.

`scripts/test-fat.py` changes volumes of `mkfs.fat` and `mkfs.exfat` in a QEMU guest (1.44 MB and 720 KB disks, one FAT, a root of 16
entries, bad clusters, FAT16, FAT32, exFAT) and checks them with `fsck.fat`, `fsck.exfat` and mtools on the host. One of the FAT12
volumes is in the floppy drive, which the driver runs with the 8237 and IRQ 6 (`floppy: drive 0, DMA`).

Without memory for the 8237 the floppy driver passes the data through the FIFO (`FIFO transfers`). Reads work that way in QEMU, writes
do not: QEMU up to at least 11.1 does not end a write without DMA whose last sector is the last of the command or of the track, the
controller stays in the execution phase and the driver resets it after 5 s. `scripts/qemu-fdc-nondma-write-end.patch` fixes QEMU.

## exFAT

The FAT service recognizes exFAT 1.x on a partition or a whole disk. Use
`mount /dev/blk0p1 /sd` and `umount /sd` with the actual volume name.
The default mount is read only. The service does not repair damaged volumes, `fsck.exfat` does.
It checks the main boot region and file entry checksums. It follows FAT
chains and contiguous streams and returns zeros for uninitialized file data.

For regular file writes, use `mount /dev/blk0p1 /sd rw` on a clean
single-FAT volume with a contiguous allocation bitmap. The service supports
overwrite, append and truncation, and creation, removal and rename of files
and directories. Names are UTF-8 with up to 255 UTF-16 units; upper and lower
case are the same as in the upper case table of the volume. If that table is
damaged, new names can have ASCII characters only. The clusters of a removed
file that is still open are free after its last close. A full directory grows
by one cluster. A rename over an existing file reuses the entries of that file
and needs no free space. Use
`umount /sd` before disconnecting the device. The service sets the dirty
flag before the first change and clears it after flushing on unmount.

Volumes are limited to 32-bit counts of 512-byte blocks. The 32-bit file size
in StatInfo saturates at 4 GiB minus one byte. The read path uses 64-bit
offsets. The generic service listing in `/proc/mounts` does not describe
a volume's effective write permissions.

`mkfs.exfat /dev/blk1p1` makes a volume: `-L` sets the label, `-c` the size of clusters (4 KiB up to 256 MiB, 32 KiB up to 32 GiB, else 128 KiB),
`-s` that of sectors, `-b` the boundary of the FAT and the clusters on the disk, `-i` the volume ID. A size can follow the device, and `-I` is needed
where there is a file system, as with `mkfs.fat`. The upper case table is the one that the specification recommends.

`fsck.exfat /dev/blk1p1` checks a volume that is not mounted, `-y` repairs it: boot regions from each other, allocation bitmap, upper case
table, FAT chains, sizes, names, their hashes, and checksums. A file with damaged entries gets only clusters that no intact file has. With `-f`
lost clusters become files `FSCKnnnn.REC`, one for each row of them, as exFAT keeps no chain of files without gaps. Volumes with two FATs
(TexFAT) are refused. The options and results are those of `fsck.fat`.

`scripts/test-exfat-tools.sh` makes volumes of many sizes, damages volumes at random, and has the `fsck.exfat` of the host judge them.
`JUDGE=/path/fsck.exfat` asks another one as well: exfat-utils and exfatprogs find different errors.

To run the host tests for fragmented and contiguous files, partial reads,
UTF-16 names and their case, allocation, truncation, failed flushes, checksums and random
changes of a directory tree, build and run the test from the repository root.

```sh
c++ -std=c++20 -Iinclude fs/fat-srv/test/exfat.cc -o build/test-exfat
build/test-exfat
```
