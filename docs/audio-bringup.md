# Audio bring-up and troubleshooting

Follow one sound from the application to the intended speaker, then test
the microphone independently. A successful write, a moving DMA position
and an audible speaker answer three different questions. Preserve the
first failure before changing the mixer or restarting `snd-srv`.

## First capture

Record the kernel and rivr revisions, boot path, controller PCI ID, codec
and subsystem IDs, attached jacks and intended input and output. A laptop
can expose separate HDMI, analog and USB devices. Card numbers can change
across boots. Match the driver and probe log before assuming card 0.

Run on krnl. Skip absent buses and replace `0` throughout with the card
under test. Read each available control file on a multi-card system.

```sh
cat /proc/services
cat /dev/drivers
cat /dev/pci
cat /dev/usb
cat /dev/iommu
ls /dev/snd
cat /dev/snd/controlC0
dmesg
```

Save `vol`, `mute`, `input`, `boost_db` and any DSP settings before
changing them. Stop unrelated audio applications. Begin with headphones
off your ears and a low output level. For capture, get permission from
people nearby. The level checks below discard samples without writing a
recording.

| First symptom | Next discriminating check |
|---|---|
| No PCM device | Check service startup and [card probing](../snd/drivers/probe.cc). A sequencer or MIDI endpoint alone does not establish PCM support. |
| Card present, playback open fails | Check the card number, `pcmC0D0p`, application error and format. Try the native tone below before investigating a file decoder. |
| Writes stall or position freezes | Compare the software ring with the hardware position. Check controller reset, DMA mappings, descriptor ownership and new IOMMU faults. |
| Playback advances in silence | Check mute and volume, the selected converter, pin route, jack sense, external amplifier and the physical speaker. |
| One program works, two break up | Compare `direct`, `mixed` and underrun deltas under the same load. Check mixer scheduling, conversion and buffer replenishment. |
| No capture endpoint | Check `cap`, input enumeration and whether this board uses a separate DSP for its internal array. |
| Capture advances, level stays low | Compare each input with a known local sound. Check bias, gain, jack wiring and source selection. |
| First sound after idle or S3 fails | Compare the same test immediately after boot, after runtime idle and after system sleep. Collect power state before writing any controls. |

## Establish a playback baseline

These are krnl's [aplay](../user/rivr/aplay.rv) and
[arecord](../user/ext2bin/arecord.cc) options. A host with Linux utilities
of the same names uses different arguments.

With permission to play a test tone, set a low level before unmuting.
The volume is an example, not a calibrated loudness. Run one command at
a time and stop if the level is uncomfortable.

```sh
echo vol 10 > /dev/snd/controlC0
echo mute 0 > /dev/snd/controlC0
aplay -c 0 --tone 800 1000
cat /dev/snd/controlC0
```

The one-second tone requests 48,000 stereo frames at 48 kHz, signed
16-bit. That is 192,000 bytes of PCM. Check the count printed by
`aplay` even if the process exits successfully. Ask which physical
output was audible. A second shell can sample the control file during a
longer test. After closing, the stream may already have disappeared.

- `open` counts application streams. `direct` and `mixed` show how active
  streams are played. `streams` describes output capacity. A single card
  can mix more clients than it has hardware streams.
- `frames` is server accounting. Compare the change over a quiet interval
  with the client's count. To establish actual device progress, sample
  `play_position` or the transport's completion counter repeatedly.
  Allow for ring wrap and avoid sampling at exactly one ring period.
- Compare `underruns` before and after each run. A rising count points
  to late data. Zero underruns cannot establish that a codec pin is
  powered or a speaker is audible.

If a tone works but an application fails, play a known local PCM WAV
through the same card. Compare rate, channels, sample width and duration.
Then add one other client, keeping the format fixed. Finally change just
one client's sample rate. Check whether the failure follows a switch from
direct playback to mixing, conversion, or the original application's pacing.

The [sound interface](sound.md#streams) explains stream selection.
Trace [client writes](../snd/snd-srv/stream.cc), [card scheduling](../snd/snd-srv/card.cc)
and [output progress](../snd/snd-srv/output.cc). For periodic clicks,
log queued bytes, the time between refills and position advances around
the first underrun. Keep logging out of the per-sample path.

## Trace the hardware path

### HDA playback and jack switching

In the [HDA driver](../snd/drivers/hda/driver.cc), trace the controller
and codec separately. Save a short row of expected and observed values at
probe, before playback, during playback and at the first failure.

1. Check controller reset, codec presence and command responses through
   `hda_verb`. Separate solicited replies from unsolicited jack events.
   If commands already time out, resolve that before tuning stream timing.
2. Follow `hda_setup_codec` from the intended output pin through selectors,
   mixers and amplifiers to a DAC. Check the selected connection index,
   mute state and converter stream tag. A codec ID alone cannot identify
   the laptop's wiring.
3. Trace `hda_open`, `hda_run` and `hda_position`. Check the buffer
   descriptor list, cyclic length, format, stream tag and RUN state.
   Compare the link position in bytes with the ring size and starting
   offset. A moving position with a silent output shifts attention to
   the converter and analog path.
4. Test speakers with the jack empty, plug in headphones, then unplug.
   Check both the desired output and whether the other output muted.
   Repeat with a plug present at boot. Compare sensed presence with
   `hda_check_jack` and `hda_update_jack`. Read back pin controls and
   external amplifier enable (EAPD) where supported.

**ASUS Eee PC 1001P.** On the ALC269 board with subsystem `1043:83ce`,
the speaker and headphone pins shared amplifier power. Switching off one
EAPD control silenced the intended path. Keeping both powered and using
pin controls to select the output restored audible speakers and headphone
switching. Check the board topology before applying that sequence elsewhere.

### Other transports

| Driver | First useful measurement |
|---|---|
| [AC'97](../snd/drivers/ac97/driver.cc) | Check codec ready, master and PCM output levels, accepted DAC rate, current descriptor and remaining samples. Inspect `ac97_position` for unit conversion. |
| [USB Audio](../snd/drivers/usb-audio/driver.cc) | Confirm the streaming alternate setting, endpoint and packet cadence. Compare bytes submitted and completed. At 44.1 kHz and 1,000 packets/s, expect 44.1 frames per packet on average. Check fractional carry before rounding every packet to 44. |
| [VirtIO sound](../snd/drivers/virtio-snd/driver.cc) | Compare advertised streams, buffer submissions and completions with the host sink. Test one client before exhausting free hardware streams. |

For a new driver, start with [the driver contract](../snd/drivers/snd_drv.h).
Identify whether hardware consumes a shared playback ring or the server
pushes samples through `write_pcm`. Record whether each position is in
bytes, samples or frames. For stereo S16, one frame contains two samples
and occupies four bytes.

## Microphone capture

On HDA, look for `pcmC0D0c`, `cap=1`, the capture format and the list
below `input=`. The number at the start of a row is the **input index**.
The decimal `pin=` value is the codec node used for boot selection.
For example, a row reading `1 mic internal pin=18` takes `input 1` at
runtime and `hda.pin=18` at boot. Use your own listing.

Use a privileged shell. Close other readers before changing the input
or gain. The next example assumes row 1 is the intended microphone.

```sh
echo input 1 > /dev/snd/controlC0
echo boost 0 > /dev/snd/controlC0
arecord -c 0 -w 2 -d 3
cat /dev/snd/controlC0
```

The first read starts capture. The recorder drains two seconds of samples
before measuring three seconds and prints the largest magnitude on either
channel. The peak excludes warmup. The service's `rec_frames` includes
frames read during warmup. Compare a quiet run with the same test while
speaking after warmup. A single peak cannot establish channel balance or
sound quality.

- **Wrong source.** On an HP laptop the boot default selected the external
  jack at index 0. Index 1 picked up all eight alternating speaker tones in
  order. Check both the selected input and actual response before adding gain.
- **Bias and gain.** On a Realtek ALC892, waiting for bias to settle kept
  the startup transient out of the measurement. With the correct microphone
  selected, increase boost in small steps only if necessary. A peak near
  32768 can mean clipping. More digital gain amplifies noise too.
- **No analog route.** On the EliteBook x360 1040 G6, check the NHLT
  description and signed SOF firmware for the internal digital array.
  Inspect [Cannon Lake detection](../snd/drivers/hda/cnl.h) and
  [DSP setup](../snd/drivers/hda/dmic.h). A working headset jack does
  not test the array. See [HDA capture](hda-capture.md) for build options.
- **Read fails after a pause.** Trace `capture_start`, `capture_read` and
  `capture_stop`. Handle short reads in whole frames. A stalled reader can
  overrun the buffer. Close and reopen, then compare with a reader that
  continuously drains samples.

### Check playback and recording together

Use two shells. Keep mic input, gain and position fixed. Measure a muted
baseline with the peak-only command. Repeat with a quiet test tone from
the other shell during the measurement window, then mute and repeat.
Compare peak levels, frame counts and underruns. Check audibility separately
and move the source or change the physical route to rule out internal
loopback. Keep microphone monitoring off to avoid feedback.

An EliteBook 1040 G4 produced peaks of 36 muted, 380 and 818 at two
increasing speaker levels, then 53 muted again. Playback recorded zero
underruns. On a desktop ALC892, moving the headphones away from the
microphone reduced the measured signal. These are useful controls, not
target levels for another board.

## Idle, suspend and cleanup

An idle PCI card can show `pm=D3`. This is the service's tracked state.
A control write can wake the card, so read status **before** adjusting
volume. Test the first playback after idle with unchanged settings. Check
the runtime resume message, position progress and physical output. Then
test the next playback and compare.

For system sleep, follow [the S3 checks](power-management.md#checking-drivers-after-s3).
Inspect `20-snd`, `Card::resume` and `Card::check_resume`. The check
uses driver results and PCI power state where supported. On one Intel
laptop the first cycle reported verified and the second recovered.
Playing 96,000 silent frames without underruns checked stream progress.
Audibility, capture and jack switching still require their own tests.

Restore the saved input and boost with the recorder closed. Mute before
restoring volume, then restore the original mute state. Verify the
control file and remove any temporary recordings. Record the first
failing stage, the one change that affected it, the control run, the
physical observations and any paths still untested.

### Handoff template

```text
Machine, controller, codec, subsystem, firmware and boot path
Card number and driver, jack state, selected input index and pin
Sample format, expected and observed frames, DMA position and underrun changes
Direct or mixed playback, physical output heard and muted path checked
Quiet and stimulated capture peaks, warmup, boost and simultaneous playback
Cold boot, idle and S3 results, first failure, control run and restored settings
```

## Regression tests

From the source root on the build host, run the conversion, mixing and
synthesis tests under the sanitizers configured by the project.

```sh
OUT=build/snd-test tests/host/snd-test/build.sh
```

For QEMU, build the interactive x86-64 image and guest utilities. The
test disk needs the tools listed in [test-users.py](../scripts/test-users.py)
including `usertest`, plus the programs in [test-snd.py](../scripts/test-snd.py).
Run one card at a time so a failure identifies the backend.

```sh
set -e
tools=$(PYTHONPATH=scripts python3 -c '
import runpy
names = runpy.run_path("scripts/test-users.py")["TOOLS"]
names += ["aplay", "arecord", "sleep", "vrtl", "dd", "wc"]
print(*["build/x86_64/user/ext2_" + name + ".elf" for name in names])')
make ARCH=x86_64 INTERACTIVE=1 all $tools
result=0
for card in hda ac97 usb virtio
do
    python3 scripts/test-snd.py "$card" || result=1
done
test "$result" -eq 0
```

The harness measures tones in QEMU's output and checks simultaneous
streams. Keep the failure report and compare it with the raw status.

- If a rate check fails, read the first `card=` line separately from
  each `stream=` line. A 48,000 Hz mixer can serve a 22,050 Hz client.
  A parser that keeps the last `rate=` in the entire file will report
  the client's rate for the card.
- If only the FM tone is missing from the recording, check whether
  `/dev/snd/opl3` exists. The [FM endpoint](../snd/snd-srv/fm.h)
  requires an OPL chip. PCM playback can work without it.

For a separate [HDA microphone smoke test](hda-capture.md#qemu-smoke-test),
use QEMU's silent backend and `hda-micro`. On a fresh card with no other
clients, the playback example above produced 48,000 frames and zero
underruns. Using the listed mic at index 0, the capture example returned
a zero peak and 240,000 frames including warmup. Silence is expected
from this backend. Physical jack wiring, bias and amplifier operation
still need [hardware testing](hardware-testing.md).
