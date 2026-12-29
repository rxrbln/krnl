# Bringing up a device after suspend to RAM

Start with one timed S3 cycle. Find the first point where the device
differs from a working boot **before restarting a service**. A restart
runs probe again and can erase the evidence you need.

This guide covers krnl's S3 path, with x86-64 EFI as the platform example.
For S4 see [the hibernation code](../kern/hibernate.cc). CPU idle states
and runtime device power management can be tested separately.

## First five minutes

1. Record the kernel and rivr commits, boot image, firmware versions, boot
   options, power source, attached devices and any live-loaded services.
   Identify the failing device by PCI address and IDs or USB port path and
   IDs. Record the driver, its PID and one operation that works now.
2. Save work and sync writable filesystems. Arrange a known-good boot
   image and local recovery if wake fails. Capture serial output on another
   machine when possible. A USB console behind the controller under test
   can disappear too. See [hardware testing](hardware-testing.md).
3. Save the following output **off the target** before sleep and again after
   wake. Use the same commands both times. A missing optional file is useful
   to record. Save a separate copy of the log before any recovery attempt.

```sh
cat /dev/power
cat /dev/rtc
cat /proc/services
cat /proc/ps
cat /dev/drivers
cat /dev/pci
cat /dev/iommu
cat /dev/net/interfaces
dmesg
```

4. On a machine with RTC wake support, run this from a privileged target
   shell. Keep the lid open. Time the cycle on a second machine. If the
   remote connection breaks, reconnect and collect the second snapshot.

```sh
echo s3-test-1 > /tmp/s3-marker
cat /dev/rtc
echo suspend 15 > /dev/power
cat /dev/rtc
cat /tmp/s3-marker
cat /dev/power
dmesg
```

5. Check that the marker on tmpfs survived, the `suspends` counter advanced
   once and the service PIDs stayed the same. Compare the first sample with
   another after link negotiation or device enumeration has had time to
   finish. Repeat the original operation. Record time to first working I/O
   separately from time to kernel wake.

A timed request includes entry and exit overhead. A peer's first successful
ping includes network recovery too. Use a quiet timed run without probes
when investigating unexpected network wake. Save the first failure before
changing anything else.

## Choose the next probe

| Observation | Next discriminating check |
|---|---|
| No new suspend request in the log | Try the timed command directly. If that works, inspect the lid or button notification and the policy driver. |
| Hook failure or timeout before entry | Find the first failing service in `dmesg`. Check for waits on a provider already asleep, an unbounded hardware poll or IPC to the same service. |
| Last message is `acpi s3: suspending` | Use independent serial output or early resume markers. Trace firmware entry, the waking vector, CPU return and secondary CPU startup before debugging a device. Check whether the console itself stopped. |
| `acpi s3: failed` | Inspect the HAL return path and firmware prerequisites. A listed `suspend(s3)` operation alone does not establish firmware support. |
| Returns much earlier than requested | Capture enabled wake sources and pending status before they are cleared. Repeat with one suspect source changed. |
| `acpi s3: resumed` appears but the cycle stalls | Compare resume hook order and deadlines. Look for a provider waiting on a consumer, then check the validation pass. |
| Screen black, shell responds | Collect display state remotely while the failure is present. Separate scanout, link, panel power and backlight. |
| Remote shell lost, local shell responds | Read link and packet counters locally. Try another interface. Check routes and return traffic before attributing loss to suspend. |
| Multiple unrelated PCI devices fail | Compare their upstream bridges, decoding, interrupts and IOMMU faults. Look for a common dependency before changing individual drivers. |
| First cycle works, second fails | Compare snapshots from both cycles. Look for stale saved flags, leaked allocations, duplicate IRQ claims, old descriptors or firmware that only boots once. |

## Follow one request through the tree

Use these symbols as search terms. Check the implementation in the revision
being tested, especially when comparing machines running different images.

| Stage | Where to look | What to establish |
|---|---|---|
| Lid or sleep button | [button driver](../acpi/drivers/button/main.cc), [EC and GPE handling](../acpi/core/events.cc) | Does the device appear in `/dev/acpi/devices`? Does a notification reach the driver? What does `_LID` return? |
| Request and ordering | [kern/vfs.cc](../kern/vfs.cc), `pm_s3_step`, `collect_pm_hooks`, `send_pm_hook` | Which endpoints were collected? Did a service exit or change generation? Which callback finished last? |
| Firmware methods | [ACPI service](../acpi/acpi-srv/main.cc), `pm_suspend` and `pm_resume` | Check `_PTS` and `_GTS` before entry, `_BFS` and `_WAK` after return, then event enables. |
| CPU handoff | [kern/sched.cc](../kern/sched.cc), `suspend_system_s3` | The boot CPU parks the other CPUs, calls the HAL and brings them back. The suspend counter advances on HAL success. |
| Platform sleep | [EFI HAL](../hal/x86_64/efi/hal.cc), `suspend_s3`, [assembly](../hal/x86_64/efi/trap.S), `hal_s3_resume_entry` | Check S3 sleep types, FACS waking vector, RTC programming, PM1 control and the earliest return from firmware. |
| Device callbacks | [PmHook](../user/common/pm_hook.h), [validation](../user/common/pm_validation.h) | Follow the service's callback into the bound driver. Compare the hardware setup with initial probe. |

Run these searches from the source root on the build host.

```sh
git grep -nE 'PmHook|handle_checked\(|pm\.init\(' -- '*.cc'
git grep -nE 'pm_s3_step|collect_pm_hooks|kPmHookTimeoutMs|suspend_system_s3' -- kern
git grep -nE 'hw_resume|pm_suspended|pci_set_power_state|pci_dma_on' -- gpu net snd usb blk
```

Hooks normally suspend in ascending endpoint path order and resume in
reverse. S3 moves `60-blk` ahead of `40-usb` so block devices can be
snapshotted before USB disconnects. Check the actual order in `/dev/power`.
Keep the S4 image writer's ordering separate.

**A successful write to /dev/power only reports the platform result.**
The kernel can log a failed suspend hook and continue into S3. Resume may
run after a partial suspend or failed platform entry. Guard restoration
with valid saved state. The validation pass runs after resume callbacks
for eligible hooks. Compare `last_pm`, each `resume_check` and the log
from the same cycle. A hook can cover several devices.

- `verified` means the driver's check passed. Test real I/O next.
- `recovered` means one repair and recheck succeeded. Record which state
  needed repair, especially if this happens every cycle.
- `unverified` means the check supplied no conclusive evidence.
- `failed` needs the error and the first failing stage. Check the log for
  earlier suspend errors even when resume succeeded.

See [per-service checks](power-management.md#checking-drivers-after-s3)
for what each test actually covers.

## Capture what probe knows

Log a short, consistent row at working probe, immediately before quiescing,
on return to D0 **before reset**, after restoration and after the first
operation. Include the device ID, stage, expected value, observed value and
elapsed time. Keep records in memory if the early path cannot safely print.
Avoid registers that clear on read. Never dump keys, packet payloads or
credentials. Redact serial numbers and network identifiers before sharing.

For a PCI device, check each layer in order.

1. Read vendor/device and Command from live config space. Check power state,
   bridge windows, BARs and the relevant decode bit before touching MMIO.
   An all-ones read is a reason to check access first. A cached binding in
   `/dev/drivers` cannot prove the function is reachable.
2. Compare DMA mappings and fault counters with the baseline. Check the
   requester ID and fault address against the expected ring. A missing
   `/dev/iommu` file leaves translation coverage unknown. Keep translation
   enabled when reproducing a fault.
3. Follow the driver's normal reset and DMA ownership sequence. Confirm
   that buffers are still mapped and stale descriptors cannot run. Use
   [the PCI client](../user/common/pci_client.h) and read back Command
   after requesting DMA. D0 alone does not imply bus mastering.
4. Compare queue addresses, producer and consumer indices, engine enables,
   IRQ masks and completions. Submit one known operation. If the hardware
   advances but the handler does not, trace interrupt delivery. If neither
   advances, check the engine, firmware and DMA setup first.

For example, an RTL8168GU returned with PCI Command `0x0403`. Re-enabling
bus mastering produced `0x0407`. The useful follow-up was to verify the
station address, RX/TX ring bases and traffic. Those numbers describe one
device. Preserve unrelated bits on other hardware. See the
[device model](device-model.md) for DMA ownership and teardown.

## When the wake source is wrong

Capture PM1 status and enables and each GPE status and enable block at
three points. Take the first sample before preparing sleep, the second
after arming wake and the third immediately on return **before clearing
status**. The EFI HAL clears PM1 on return and ACPI event initialization
can discard GPE evidence. A later service log may already be too late.
Use the FADT block addresses and lengths for this machine. Save raw
values and compare pending bits with the enables actually armed for sleep.

Inspect the DSDT and relevant SSDTs from `/dev/acpi/tables`. On the host,
disassemble the saved AML with `iasl -d`. Trace the EC's `_GPE`, device
`_PRW` packages and any `_PSW` or `_DSW` methods. Check for shared lines
and the deepest supported wake state. See [ACPI](acpi.md) for the
namespace and event interfaces. Reads from `/dev/acpi/event` wait for
notifications, so use a separate session.

On one Renoir laptop, a 15-second request returned in 3.3 seconds. GPE
status was `0x2a`, but the armed enable mask was `0x08`. Only bit 3 was
both pending and armed. Masking that EC event for sleep alone gave 16.9
seconds including resume. This isolated the line. The specific EC query
remained unknown. Keep an independent wake source, change one bit at a time and
restore runtime delivery including queued EC queries. Never copy this
mask to another machine.

Test lid policy separately after timed wake works. Check close notification
and `_LID == 0`, wait until the machine stays asleep, then open the lid.
Record any manual power tap. Confirm `wake_secs=0`, a single new S3 cycle
and a usable screen. This rules out a requested RTC alarm. Identifying
the exact hardware wake line still requires the early status capture.

## Prove the device works

| Device and starting point | What to test |
|---|---|
| Display — [GPU service](../gpu/gpu-srv/main.cc), [Intel console](../user/ext2bin/intelwm.cc), [AMD driver](../gpu/drivers/amd-rdna/driver.cc) | Capture `/dev/fb0/ctl` and register state while lit. Check frame progress, plane address and flips, transmitter clock, AUX replies, lane training, panel power and backlight in turn. Confirm visible changing text. A Renoir panel stayed black with working GPU engines until both eDP lanes trained. |
| Ethernet and Wi-Fi — [network service](../net/net-srv/main.cc), [station](../net/wifi/wifi.cc) | Compare `/dev/net/interfaces` and `/dev/net/<name>/status`. Separate carrier, firmware boot, association, authentication, DHCP and routing. Test each interface independently with a peer on its subnet. Confirm RX and TX progress and a fresh connection. A retained lease can coexist with no link. |
| USB storage — [USB](../usb/usb-srv/main.cc), [block](../blk/blk-srv/main.cc), [ext2](../fs/ext2-srv/main.cc) | Follow enumeration, port path, disk and partition identity, filesystem UUID and the live mount. A USB stick reappeared while ext2 still held a stale descriptor. Read a known file from that filesystem and run a tool stored there. Avoid writes until identity and clean state are established. |
| Input — [HID](../hid/hid-srv/main.cc), [PS/2](../hid/drivers/ps2/driver.cc) | Check actual key presses and pointer motion separately. Compare valid and malformed packet counts. A Synaptics driver retained its absolute-mode flag across a controller reset while the device emitted the wrong packet format. Verify the mode on hardware. |
| Sound — [sound service](../snd/snd-srv/main.cc) | Check PCI state, codec responses, stream position, completions and underruns. A silent stream tests progress. Confirm audible output separately at a safe volume. |
| EC and battery — [EC](../acpi/core/ec.cc), [battery](../acpi/drivers/battery/main.cc) | Compare `/dev/battery` with baseline and check a fresh notification. Reloading the ACPI service can disconnect event readers. Check client PIDs and subscriptions before diagnosing firmware. |

## Use a restart as a controlled experiment

After saving the failure, compare three states on the same machine. If a
normal service restart restores operation, trace which probe steps the
resume callback skipped. If only a cold boot works, investigate power
rails, reset sequencing and firmware ownership. A warm reboot or kexec
can inherit a powered-down PHY or other device state. Record how each
run started.

Only restart a service when you have an independent way back in. Check
[service management](device-model.md) for the available controls. Compare
the new PID, hook registration, client connections and hardware readbacks
with the failed state. Repeat the original test without the restart to
prove the fix.

## Implement and retest

- Use the existing service hook when it owns the device. Quiesce submissions,
  drain or account for outstanding work, save volatile state before losing
  access, then stop DMA and interrupts in the device's required order.
- Reuse the relevant probe helpers. Preserve live client handles and
  allocations. Recreate lost hardware state without registering the same IRQ
  twice or replaying old work. Respect devices administratively disabled
  before sleep.
- With `handle_checked`, return `kErrOk` for a passing check, `kErrNotImpl`
  when evidence is insufficient and `kErrIo` for a failed device check.
  Only `kErrIo` permits one driver-owned repair followed by the same check.
  Return `kErrNotImpl` from repair if no safe action exists. The validation
  IPC has a 3-second deadline shared by check, repair and recheck. A timeout
  stops the kernel waiting while driver code may still run. Bound all polls.
- Exercise the generic validation logic on the host from the repository root.

```sh
mkdir -p build
c++ -std=c++20 -Iinclude -Iuser scripts/test-pm-validation.cc -o build/test-pm-validation
build/test-pm-validation
```

Run the relevant driver tests and a VM cycle for ordering and error paths.
Repeat at least two consecutive cycles on the same physical boot without
restarting services. Include the original workload, a quiet timed run and
the intended user wake source. A live reload is useful for isolation.
Retest the boot image for initialization and subscription differences.

### Handoff template

```text
Machine, firmware, device IDs and driver
Kernel and rivr revisions, image hash, boot options, live replacements
Working operation and pre-sleep state
Sleep trigger, requested duration, observed wake action, elapsed time
Last known good stage and first differing value
Hook names, PIDs before/after, last_pm, resume_check, new IOMMU faults
First successful I/O and time to recovery, visible or physical confirmation
One change tested, control result, repeated cycles, remaining unknowns
Paths to sanitized before/after captures and patch
```
