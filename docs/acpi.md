# ACPI

`acpi-srv` owns the ACPI tables and the namespace. Drivers and tools reach them through files below
`/acpi`, so there is one AML interpreter and one owner of the event hardware.

| Directory | Contents |
|---|---|
| `acpi/core` | AML interpreter (`aml.*`), devices and resource templates (`device.*`), FADT, embedded controller (`ec.*`), events (`events.*`), interrupt routes of the PCI buses (`pci_routes.*`). Free of system calls: hardware is reached through `acpi::Machine`, so it also runs on the host. |
| `acpi/acpi-srv` | The service: table loading, hardware access (`hardware.*`), the files |
| `acpi/client` | `acpi::Client` for drivers and tools: run methods, find devices |
| `acpi/drivers/*` | Drivers of ACPI devices |

## Start

1. The HAL passes the address of the RSDP in `BootInfo::acpi_rsdp`. `/dev/acpi` shows it as `rsdp=`.
2. init starts `devmgr` and `acpi-srv` on machines with ACPI and waits until `/acpi` answers. `usb-srv` comes after
   that, because start methods may switch devices off: a MacBook Air turns five UHCI controllers off in `\_SB._INI`.
3. `acpi-srv` loads the DSDT and all SSDTs, runs `_INI`, `_REG` and `_PIC` (I/O APIC mode), takes the
   hardware over from the firmware and claims the SCI. Then it hands the interrupt routes of the PCI buses to the kernel.
4. It writes `acpi` to `/dev/drivers`. devmgr then reads `/acpi/devices` and starts the drivers of
   `kAcpiTable` (`srv/devmgr/main.cc`), which match a `_HID` or `_CID`. An entry without an id is started on
   every machine with ACPI.

The boot option `acpi=tables` leaves out the steps 3 and 4. The tables and `/acpi/eval` work then, which helps to find a
method that does harm.

The PCI scan of devmgr happens when `/dev/drivers` is first read. Interactive and GUI images do that at the end of init's
start, so SMBus, CPU temperature and power counters have their drivers without a program that asks.

## Thermal zones

On machines with a present thermal zone that defines `_TMP`, `sensors` reads
`/dev/hwmon/acpi`. Each open samples the zones once and labels each reading
with its ACPI path. The service converts tenths of kelvin to millidegrees
Celsius. Failed evaluations and readings outside −100 to 200 °C appear as
`FAULT`. Fan speed and cooling policy remain under firmware control.

## Interrupt routes

`pci_routes()` reads `_PRT` of every host bridge in segment 0 and of the bridges below it. This has to wait for `_PIC`,
since `_PRT` is usually a method that returns other lines for the I/O APIC. An entry gives a line, or names an interrupt
link (`PNP0C0F`). A link keeps the line of its `_CRS` when `_PRS` offers it; otherwise it gets the least used one
through `_SRS`.
The kernel itself does not touch the router: functions have the lines of the firmware until then, and without ACPI.

The kernel takes the list with `kDevMapPciRoutes`. It knows no ACPI: an entry is bus, device, pin, line, trigger and
polarity. Functions behind a bridge without entries use those of the bridge, with the pin rotated by the slot. Drivers
that started earlier keep their interrupt, so their function only gets the new line for `kDevMapPciIntx`. A line stays
masked until a driver claims it, and the MADT has priority for the lines it describes.

When an interrupt comes back all the time, the kernel reads the interrupt status of the functions on the line (PCI 2.3):
- A function that has no driver for its interrupt is switched off: `[kern] irq 16: switched off in 00:19.0, which has no driver for it`.
- If no function wants one, the route or the polarity is wrong. The same goes for a function whose driver has kept
  another line. The line is then opened only every 20 ms, which is enough for the devices on it:
  `[kern] irq 19: never ends, now opened every 20 ms only`.

## Files

| File | Contents |
|---|---|
| `/acpi/devices` | One line per present device: path, `hid=`, `cid=`, `uid=`, `adr=`, `sta=` |
| `/acpi/namespace` | Every object with its type |
| `/acpi/tables/` | The raw tables |
| `/acpi/event` | Reads wait for the next `path value` of a `Notify`, or `button/power 0x80` |
| `/acpi/eval` | Superuser only: runs a method or reads an object |
| `/acpi/ec` | Superuser only: registers of the embedded controller at their offset. A write holds pairs of register and value, which no other access interrupts. Absent without a controller |

`include/abi/acpi.h` describes the encoding of requests and values, `acpi/client/value.h` writes and reads it.

```sh
acpi                                   # the devices
acpi resources '\_SB.PCI0'             # decoded _CRS
acpi eval '\_SB.PCI0._STA'
acpi eval '\_SB.PCI0.ABCD' 3 text @00ff   # integer, string and buffer arguments
acpi event
```

## Laptop hotkeys

For a PS/2 keyboard sending extended Set-1 codes, E0 2E and E0 30
adjust the first sound card by five percentage points. E0 20 toggles
mute once per press. Check `vol` and `mute` in `cat /dev/snd/controlC0`.
The ordinary D, C and B codes have no E0 prefix and stay keyboard input.

Use `acpi event` to check for brightness notifications. The button
driver handles 0x86 (up) and 0x87 (down) from a device providing
`_BCL` levels. It steps the brightness reported by `/dev/fb0/ctl` by
five percentage points within 5–100%. This needs a graphics driver
that exposes the brightness control. A keyboard that produces neither
notification needs a separate source of key direction.

## Intel HD Graphics 620 panel brightness

On the HP EliteBook 1040 G4 (8086:5916), start `gpu-srv` if it is not
already running. Read `brightness=` from `cat /dev/fb0/ctl` and record
the original value. Use `echo set brightness 60 > /dev/fb0/ctl` to set
60%, then repeat with the original value to restore it. The driver
accepts 1–100% when the eDP panel and its firmware-configured PWM are
active. It changes only the duty cycle. On this laptop ACPI `_BQC`
echoed the level requested through `_BCM` even when the screen stayed
at full brightness.

On the 1040 G4 with DSDT OEM ID `HPQOEM` and table ID `8417`, the
keyboard sends extended Set-1 codes E0 12 (down) and E0 17 (up).
The HID service steps the backlight by five percentage points per
press within 5–100%. Plain E and I stay keyboard input. From 100%, four
down presses and one up press should give 85%. For a more visible test,
start at 30% and press up ten times to reach 80%. Restore the original
level after testing.

## Eee PC panel brightness

Run `acpi brightness` as root to read `\_SB.PCI0.VGA.LCDD` and record the current level.
Use `acpi brightness up`, `acpi brightness down` or `acpi brightness LEVEL`.
Each change uses `_BCM` and checks `_BQC`. Normally the first two entries of
`_BCL` give the power defaults and the remaining entries list the choices.

The tested 1001P firmware uses indices 0 through 15 for both commands despite
advertising percentages. From level 5, verify that one step up gives 6 and
restore the original level with `acpi brightness 5`. On this DSDT, an out-of-range
index in `BLCS` can abort `_Q0B` and `_Q0D` before the firmware sends a notification.
The ACPI service handles that specific failure and publishes the LCD event.
Use the watcher alone to verify this automatic path.

Run one foreground listener at a time. Start with `acpi brightness watch` and press
brightness up and down separately. This reads notifications without setting brightness.
If the firmware changes the level, leave it in control. Otherwise, if both presses
produce events, stop the watcher and run `acpi brightness hotkeys`. Check for one
step per press. Stop with Ctrl-C and restore the recorded level.

The listener follows the first brightness source, LCDD or the Eee PC WMI event GUID
on `\AMW0`. It waits 50 ms before reading the panel and switches to watching if
the level already changed. It leaves firmware event routing untouched. If no events
arrive, use `acpi event` to inspect raw notifications and the manual commands above.

## Batteries and AC adapters

`acpi-battery-drv` (`acpi/drivers/battery`) serves `/dev/battery`, one line for each adapter and battery:

```
ac0 online=1 path=\_SB.PCI0.AC0
battery0 state=discharging percent=75 minutes=100 rate=1500mA remain=4100mAh full=5468mAh design=5547mAh volt=7900mV ..
battery1 state=absent path=\_SB.PCI0.BAT1
```

`state` is `charging`, `discharging`, `full`, `idle`, `absent` or `unknown` (it did not answer). Values that the battery
does not know are left out. Rates and capacities are in mA and mAh or in mW and mWh, as the battery counts them;
`minutes` is the time until it is empty or full. A read that finds values older than a second asks the hardware, so
there is no polling, and changes of the adapter, removed and nearly empty batteries are logged when the firmware
announces them.

- AC adapters (`ACPI0003`): `_PSR`.
- Control method batteries (`PNP0C0A`): `_STA`, `_BIX` or the older `_BIF`, `_BST`.
- Smart Batteries (`ACPI0002`): registers of the battery at SMBus address 0x0B, through `/dev/i2c/<n>`. With a manager
  (0x0A), it tells which of up to four batteries are present and selects one.

The SMBus of a Smart Battery is a set of registers in the embedded controller (`ACPI0001`, `ACPI0005`). `i2c-srv`
drives it as the bus `acpi-ec` (`i2c/busses/ec_smbus.cc`) through `/acpi/ec`. It does not look for sensors there, and only
the superuser with force may write to the charger, manager or battery (0x09 to 0x0B). Firmware that uses the same
SMBus from its methods is not locked out: both sides wait until no transfer runs, but a method could start one
before the result of the other is read.

A MacBook Air of 2011 has both kinds, and hides the control method battery from Darwin. Its methods report ten times the mAh as mWh.

## Writing a driver

```cpp
acpi::Client acpi(ring);
acpi.each("PNP0C0C", [&](const char* path) {
    uint64_t state;
    if (acpi.eval_int(path, "_STA", &state)) { /* .. */ }
    if (acpi.eval(path, "_CRS") == 0) { /* acpi::each_resource() over the buffer in acpi.reply() */ }
});
```

Add the driver to `kAcpiTable` in devmgr and to `ACPI_DRVS` in the `Makefile`.

## What the interpreter covers

- The operators of ACPI 6. `LoadTable` returns 0, because every SSDT is loaded at the start, and one method
  runs at a time, so mutexes and events never wait.
- Regions in memory, I/O ports, PCI configuration space and the embedded controller. Others (SMBus, GPIO,
  IPMI, CMOS, PCC) fail with an error in the method that uses them.
- `_OSI` answers yes for the Windows versions that firmware checks. On a Mac (table vendor `APPLE`) it answers
  yes for `Darwin` only: for any other system the firmware turns Thunderbolt off, with every device behind it.
- A method that loops forever ends with an error after a fixed number of steps.
- Memory that the kernel manages cannot be mapped (`kDevMapPhys`), whatever a table says.

Events:
- `_Lxx` and `_Exx` methods, `_Qxx` queries of the embedded controller, the fixed power and sleep button.
- Events that only wake the machine from sleep stay off.
- The embedded controller is found through the ECDT or `PNP0C09`.

## Limits

- x86 and x86_64 only. ACPI on ARM needs a HAL that starts from UEFI.
- The kernel still looks up `_S5` on its own when it boots, and a `_PRT` that is a package, for the drivers that start
  before `acpi-srv`.
- PCI segments other than 0 are not supported.
- Of the platform communication channels (PCCT), types 0 to 2 are supported, for `_CPC` only. AML cannot access them.
- Speed control of the CPUs: see [power-management.md](power-management.md) for what `_CPC` and `_PSS` support.
- `_PTS` is not called before power-off. There is no driver for thermal zones yet.
- The battery driver sets no trip point (`_BTP`) and does not turn the machine off when a battery is nearly empty.

## Tests

- The interpreter matches ACPICA's `acpiexec` on 22 test methods. All device objects of the 62 DSDTs in QEMU's
  test data (9183 objects) evaluate without an error.
- `scripts/test-acpi.cc` (part of `scripts/test.sh`, needs `iasl`): methods, resources, and the embedded controller
  and events against a modelled controller.
- The interrupt routes of 48 x86 DSDTs in QEMU's test data and of a MacBook Air (Sandy Bridge)
  evaluate without an error. On q35, EHCI and UHCI work on lines 16 to 19. A PCI serial card without a driver and one
  that the chipset sends to a wrong line tested the two cases of endless interrupts.
- QEMU: an extra SSDT (`-acpitable file=`) with `_PDC` and `_CST`, the power button (`system_powerdown`), and PCI
  hotplug on the `pc` machine, which arrives as `\_SB.PCI0.SE0 0x1` in `/acpi/event`.
- `scripts/test-battery.cc`: the battery values of a Surface Pro 3 and a MacBook Air, and SMBus transfers through a modelled
  embedded controller. In QEMU, an extra SSDT with a battery and an adapter tested the driver and its events.
- On a Surface Pro 3 (Haswell, control method battery) and a MacBook Air (Sandy Bridge, Smart Battery through `acpi-ec`)
  the battery driver reports what the firmware and the battery return. The MacBook Air also noticed the unplugged adapter
  and the discharge. Open: charging, unplugging the Surface, sleep.

### Eee PC 1001P volume keys

For the matching ASUS DSDT and embedded controller, the ACPI service
publishes one button event after each volume query. The button driver
sends the corresponding command to /dev/snd/controlC0 when available.

| EC method | Event | Mixer command | Effect |
| --- | --- | --- | --- |
| _Q15 | button/mute | toggle | Invert mute |
| _Q17 | button/voldown | quieter | Lower volume by 5, down to 0 |
| _Q19 | button/volup | louder | Raise volume by 5, up to 100 |

The mixer applies each change to the current value in one write. Adjusting
the volume preserves mute. The button driver sends the exact command bytes
without a trailing newline.
