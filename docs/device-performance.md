# Diagnosing slow Ethernet, graphics and CPU scaling

A gigabit link can deliver almost no payload. A hardware renderer can run at
its boot clock. A fast GPU can wait on a CPU stuck at minimum speed. Start
with one repeatable workload and measure **completed work and actual clocks
at the same time**. The examples below are observations from individual
machines, not performance targets.

## First capture

Record the kernel and rivr revisions, boot options, firmware, PCI IDs and
revision, power source and display mode. Use the same peer or scene for each
comparison. Note whether this is a cold boot, warm boot or return from S3.

Run the relevant commands on krnl. Substitute the interface and framebuffer
that actually own the workload. Some images lack the optional tools.

```sh
cat /proc/cmdline
cat /dev/drivers
cat /dev/pci
cat /dev/iommu
cat /dev/net/interfaces
cat /dev/net/route
cat /dev/net/eth0/status
cat /dev/fb0/ctl
cpupower
dmesg
```

Save samples at idle, under sustained load from a second shell, and after
load stops. For a slowdown over minutes, also capture a late sample with
temperature and power where available. Keep the raw status lines. Record
which readings are absent. Frequent sampling can wake idle CPUs or contend
with the service under test, so compare with an uninstrumented run.

| Symptom | First comparison |
|---|---|
| Low throughput in one direction | Receiver-confirmed bytes in each direction, queue progress and errors on both hosts |
| Small packets work, bulk transfers stall | Frame size, MTU, RX reposts and USB aggregate boundaries |
| Graphics fast offscreen, slow on screen | Render completion, presentation mode, refresh and displayed frames |
| Graphics clock rises but performance stays flat | Memory and fabric clocks, CPU submission time, copies and waits |
| Several unrelated workloads slow | Per-core awake frequency under load, governor selection and thermal limits |
| Only slow after wake | Repeat the same capture on a cold boot and check [S3 results](power-management.md#checking-drivers-after-s3) |

## Ethernet

### Establish the path

1. Match the interface MAC and driver to the intended adapter. Verify the
   route and the peer's return route. Check that byte counters increase on
   the expected interface, especially with Wi-Fi or two NICs connected.
2. Check negotiated speed and duplex at both ends. krnl prints a line such
   as `speed 1000 Mbps full` only when the driver supplies link mode. If
   absent, check the switch or peer. For USB, also check the bus speed and
   hub path in `/dev/usb`. A gigabit PHY can sit behind a slower USB link.
3. Use a known-good peer on the same subnet. Keep MTU, transfer size,
   application, direction and stream count fixed. Start with one TCP stream.
   Source and sink data in memory to remove disk and terminal output from
   the timed path. Verify the payload separately with a byte comparison.
4. Send a known size, for example 128 MiB, in each direction. Time until
   the receiver has all bytes. Report partial transfers and timeouts.
   Compute decimal Mbit/s as `received_bytes * 8 / seconds / 1000000`.
   For 128 MiB in 1.15 seconds this is about 934 Mbit/s. Repeat each
   direction three times and keep individual results and the median.

Read `/dev/net/eth0/status` and `/dev/net/stats` before and after each
direction. Compare deltas over the same interval. The interface counts
include protocol traffic. The sender's TX counter can advance before the
driver completes transmission. Use the receiver's payload count for goodput.

### Follow a stalled transfer

| Evidence | Where to look next |
|---|---|
| No link even before traffic | Compare cold and warm boots. Check PHY power, reset completion, negotiation and cable or switch port. |
| Link up, no RX progress | Check MAC filter, PCI decoding and bus mastering, DMA mappings, ring bases and posted RX buffers. Look for new IOMMU faults. |
| Hardware consumed descriptors but software stalls | Trace completion handling, IRQ masks, polling and buffer reposts. Compare `wakeups`, `missed` and `polled` with actual ring progress. |
| RX overflows under load | Measure time from completion to repost and how many buffers remain available. Check CPU speed and service scheduling before increasing ring sizes. |
| TX alone is slow | Compare outstanding requests, descriptor waits, batching, tail updates and completion reclamation. Check whether each packet waits for the last one. |
| Both directions slow with quiet hardware counters | Check the peer, TCP window and retransmissions, application buffer size, CPU cost and copies. Compare a second adapter on the same host. |

Start at [status formatting](../net/net-srv/files.cc) and
[the service data path](../net/net-srv/iface.cc). Follow the bound
driver's callbacks. A `missed` count records IRQ wait timeouts. It does
not count dropped packets. See [networking](networking.md) and
[PCI and DMA ownership](device-model.md).

**Intel 82579V.** In one test, enabling multiple outstanding transmit
requests raised send throughput from 652 to 938 Mbit/s with the original
queue and buffer sizes. The final retest measured 937 Mbit/s TX and
949 Mbit/s RX. See `TCTL.MULR`, its `TARC1` interaction and
`e1000_tx_kick` in [the e1000 driver](../net/drivers/e1000/driver.cc).
Check both initial setup and resume. Other MACs have different requirements.

**ASIX AX88179.** The same host could send above 900 Mbit/s over USB
while two 128 MiB receive attempts timed out with zero payload. The fix
addressed framing and aggregation timing. Inspect the footer, aligned frame
offsets and flush threshold in [the AX88179 driver](../net/drivers/usb-ax88179/driver.cc).
The final run delivered 908 Mbit/s TX and 948 Mbit/s RX and passed a
byte-for-byte receive check. A send-only benchmark would have missed this.

## GPU clocks and rendering

**Check core and memory scaling separately.** Firmware can leave one clock
at its boot value while another scales. The driver may initialize display
and 3D without enabling every dynamic power management (DPM) domain.
Support depends on the ASIC, board revision, firmware tables and driver
policy. A reported maximum says what might be possible.

1. Confirm the renderer and that the expected hardware submission and
   completion counters advance. Check for software fallback, faults and
   timeouts. When available, `glbench` prints the renderer and measures
   individual operations. `glbench raster` and `glbench read` check pictures.
   See [glbench](../user/glbench/main.cc) and [the 3D path](gpu-3d-interface.md).
2. Fix resolution, scene, quality, frame cap and presentation mode.
   Separate CPU submission, GPU completion and visible presentation.
   Mailbox presentation can replace queued frames. A high submitted FPS
   does not tell you how many frames reached the panel.
3. Sample `cat /dev/fb0/ctl` during the workload. Compare idle, busy and
   cooldown values for the same fields. Keep current, average, requested
   floor, boot and maximum clocks in separate columns.
4. Change one pressure point. Reduce resolution with the same draw count,
   then compare a smaller texture working set or fewer readbacks. Compare
   a shader-heavy scene with a copy-heavy one. A speedup narrows the search.
   Confirm with timings before assigning the cause to a clock domain.

| Domain | What it can explain |
|---|---|
| Graphics core, GFXCLK, SCLK or GT | Shader and raster work. Low frequency may be a consequence of an empty queue. |
| VRAM, MCLK or UCLK | Texture, framebuffer and copy bandwidth. Keep controller MHz distinct from the advertised effective memory data rate. |
| Fabric and SoC | Traffic between engines, display, memory and the CPU. On integrated GPUs, check shared system memory and package power too. |
| Display pixel or link clock | Scanout and link timing. It cannot establish the rendering frequency. |

### Decode the driver that produced the sample

- **Renoir** reports `gfxclk_mhz`, `gfxmin_mhz`, `gfxmax_mhz` and
  `fclk_mhz` in **decimal** when the firmware queries succeed. FCLK is
  the fabric clock. Do not label it as a VRAM reading.
- **Navi 23** reports `gfx_mhz`, `mem_mhz`, `avg_mem_mhz`,
  `avg_fabric_mhz`, `soc_mhz` and `gfx_busy` in **hexadecimal** when
  metrics are valid. Compare the averages with current fields over a
  sustained run. Keep `boot_*`, `*_floor` and `mem_target` separate.
  Inspect [the status callback](../gpu/drivers/amd-rdna/driver.cc),
  [clock policy](../gpu/drivers/amd-rdna/rdna_smu.h) and
  [SMU metrics and workload transitions](../gpu/drivers/amd-rdna/rdna_smu.cc).
  Check `smu_clock_policy`, board-table validation and `smu_draw` before
  assuming that the driver requests a boost on this revision.

  On the tested RX 6600 XT revision C1, the current policy can request
  memory scaling by default after ROM, firmware and display checks pass.
  Other Navi 23 revisions require opt-in for that policy. In the
  [documented test](amd-rdna.md#dynamic-fabric-and-memory-clocks),
  `mem_target=0000021d` meant a 541 MHz ceiling. The live `mem_mhz`
  rose from `00000060` (96 MHz) to `0000021d` under load and fell back
  at idle. Check again after two idle seconds. The average can lag.
  A single draw can also miss the temporary fabric and SoC boost, which
  needs three qualifying submissions within 40 ms.
- **Juniper** mixes bases on one line. For example,
  `gfx_mhz=00000352 mem_mhz=000004b0` means 850 and 1200 MHz, while
  `mclk_mhz=1200` is already decimal. See [Juniper metrics](amd-juniper.md#reading-gpu-metrics).
- **Intel** has generation-specific requests and readbacks. Compare the
  requested level with actual GT frequency when awake. See
  [Gen6 GT control](../gpu/drivers/intel-gen6/gt.cc) and
  [Xe clock requests](../gpu/drivers/intel-xe/engine.cc).

A missing, zero or stale sample needs a telemetry check. Confirm units,
firmware response, table layout and sampling interval before treating it as
a real frequency. If the driver has no readback, record the clock as unknown.

**Two experiments that changed the diagnosis**

- On Renoir, a 1100 MHz graphics floor moved one timedemo from 51.0 to
  51.2 FPS. Stock firmware also reached 1500 MHz. This gave little reason
  to retain the floor. A CPU-only test exposed a much larger problem below.
- In an earlier RX 6600 XT video test, 1080p RGB conversion plus H.264 encoding
  rose from 185 to 245 FPS. The reported memory clock stayed at 96 MHz
  while fabric went from 500 to 1678 MHz and SoC from 417 to 1200 MHz.
  Several settings changed together. This result cannot isolate either
  clock's contribution. A separate memory transition hung the machine.

To check the Navi 23 policy and telemetry parser on the build host, run
the existing SMU test from the source root. It uses simulated hardware.
Actual transitions still need measurements on the board.

```sh
mkdir -p build
d=gpu/drivers/amd-rdna
g++ -std=c++20 -O2 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -Wl,--gc-sections -Iinclude -Iuser -Igpu "$d/test/smu_test.cc" \
    "$d/rdna_smu.cc" "$d/rdna_gfx11.cc" "$d/rdna_discovery.cc" \
    -o build/test-device-smu
build/test-device-smu
```

Start with read-only telemetry. A stock frequency alone does not establish
a safe transition sequence. Avoid copying PLL values, voltage requests,
firmware commands or boot overrides from another board. Keep thermal limits
in force and confirm the device returns to idle after the workload.

## CPU scaling

Run `cpupower` with no arguments at idle and during the same sustained
workload. Record the method, preference and per-core readings. Check
`dmesg` for firmware fallback and `cat /proc/cpuidle` for where time is
spent. A busy network service or render thread can saturate one core while
the machine-wide average looks low.

- Where available, `clock=...MHz` uses APERF/MPERF over a short sample
  while the CPU was awake. Read `awake=...%` alongside it. Low awake time
  makes an idle sample poor evidence of a frequency cap.
- HWP and CPPC can select speeds autonomously. A missing `/dev/cpupower`
  alone does not establish a failure. Check the selected method and actual
  busy clocks. Firmware performance levels need not be MHz.
- Compare a CPU-only workload with the original test. Look for a slow
  ramp on short bursts, a sustained ceiling, or a drop as the machine
  warms up. Keep power source, cooling and GPU load comparable.
- For a controlled preference comparison, record the original setting
  first. Where supported, use `cpupower performance`, verify the readback,
  repeat the same workload and restore the original preference. For
  example, use `cpupower balanced` only if that was the starting policy.
  Skip a global change if you cannot restore per-core settings.

**Ryzen 5 4500U.** A CPU-only test repeatedly measured 397–398 MHz under
load. The processor advertised CPPC, but a capability read returned zero
and the driver requested a zero maximum. Rejecting unusable ranges and
falling back to firmware `_PSS` states allowed clocks near 4 GHz under
load. Check every probed CPU before enabling a control method. Start with
[capability validation](../power/cpu/perf.cc), [the governor](../power/cpu/governor.cc),
[the utility](../user/ext2bin/cpupower.cc) and [CPU speed](power-management.md#cpu-speed).

## Record the result

```text
Hardware IDs, revision, firmware, build, boot path and power source
Workload, direction or scene, size, duration, completion and correctness check
Idle / sustained / late / cooldown samples with units and numeric base
CPU method, preference, awake fraction and busiest core frequency
GPU renderer, core, memory, fabric, SoC, temperature and presentation mode
NIC negotiated mode, receiver bytes, elapsed time, errors and queue progress
Single change, individual results, median, remaining unknowns and restored policy
```
