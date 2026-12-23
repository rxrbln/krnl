# HP Smart Array G6 (103c:323a)

The driver uses the CISS simple transport with polled completions.
Each block request can post up to four independent 16 KiB DMA commands
before waiting. The commands cover adjacent, non-overlapping sectors.
The driver matches replies by tag and drains the batch before returning,
including on short transfers and command errors. Flush commands run alone.
Queue depth is limited by the controller and available DMA32 memory.
If a 16 KiB payload cannot be allocated, the driver tries 4 KiB payloads.

It reports up to 64 logical volumes with 512-byte or 4096-byte
sectors. All volumes are read-only by default. There is no discard,
passthrough, array management or physical disk interface. A timeout or
mismatched completion stops controller I/O and reserves the DMA pages
until reboot.

## Selecting a disposable volume for write tests

Boot from an independent RAM root first. Use `dmesg | grep ciss` to find
the PCI address, subsystem ID and eight-digit logical address. Verify the
target against the controller configuration. Disk numbers can change, and
CISS addresses can be reused after array reconfiguration.

To enable writes on one logical volume, supply one kernel command-line
token of the form `ciss.rw=BB:SS.F/LLLLLLLL`, using the exact lowercase
hexadecimal address and LUN printed by the driver. Missing, duplicate or
unmatched selectors leave all volumes read-only. Remove the option after
testing. The x86-64 kexec handoff inherits the command line.

**This enables writes to the whole RAID logical disk**, including its
partition table, partitions and LVM volumes. It cannot select an individual
filesystem or LVM logical volume. Only use a spare logical disk without
valuable data. Confirm the selected mode in the kernel log. The global
`/dev/blk0.ctl` reports `ro=1` for a read-only first disk.

The driver requires a successful controller-wide BMIC cache flush before
enabling writes. It sends aligned WRITE(10) or WRITE(16) requests of up
to 16 KiB. The block server handles partial-sector updates and calls
the controller flush operation on sync. Short transfers and controller
errors fail the request. A successful write alone does not imply durability.

## Validation

Run from the repository root with

```sh
g++ -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -fsanitize=address,undefined blk/drivers/ciss/test.cc -o /tmp/ciss-test
/tmp/ciss-test
g++ -std=c++20 -O2 -Wall -Werror -DKRNL_HOST_TEST -ffunction-sections -fdata-sections -Wl,--gc-sections -Iinclude -Iuser -Iblk -fsanitize=address,undefined blk/drivers/ciss/io_test.cc -o /tmp/ciss-io-test
/tmp/ciss-io-test
```

The second test exercises the driver callbacks with simulated DMA, completion
registers and a volatile disk cache. It returns replies in reverse order,
including across tag wrap, and tests duplicate replies and partial failures.
On disposable hardware, verify checksums after sync and a fresh boot in
read-only mode, including sectors adjacent to the test range.
