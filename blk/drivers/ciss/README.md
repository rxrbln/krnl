# HP Smart Array G6 (103c:323a)

This initial driver uses the CISS simple transport with a single polled
request per controller. It reports up to 64 logical volumes with 512-byte
or 4096-byte sectors. It has no write, discard, passthrough, RAID management
or physical disk interface. A lost or mismatched completion stops I/O on
the controller and leaves its DMA buffer reserved until reboot.

Run the protocol tests from the repository root with

```sh
g++ -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -fsanitize=address,undefined blk/drivers/ciss/test.cc -o /tmp/ciss-test
/tmp/ciss-test
```

For hardware validation boot from an independent RAM root. Check
`dmesg | grep ciss` for the subsystem ID and number of logical volumes.
Match each `blkN` by driver name in `/dev/blkN.ctl` and confirm `ro=1`.
Compare `/dev/blkN.parts` and a read of the first sector against known
values for the corresponding logical volume. Do not rely on disk numbering
from a boot without the controller driver.
