# Recording with Intel HDA

On cards with a usable analog input, the sound server exposes
`/dev/snd/pcmC0D0c` for capture. Replace the card number after `C` for other
cards. Capture is fixed at 48 kHz, stereo, signed 16-bit little-endian PCM.
Playback settings are independent. Only root can record or change capture
settings. One reader can open a card at a time.

Read the control file to see the inputs reported by the codec.

```sh
cat /dev/snd/controlC0
```

The driver prefers a mic that reports a plug during discovery, then the first mic, then line-in. The number
before `mic` or `line` selects the input. The pin number is the codec node
ID in decimal. Front and rear labels come from the firmware configuration
and do not indicate whether a plug is present.

## Intel Cannon Lake-LP internal array

For the HP EliteBook x360 1040 G6 with controller `8086:9dc8`, supply Intel's
signed SOF IPC3 file when building the x86_64 image. For example, with
Debian's `firmware-sof-signed` package installed, run

```sh
make ARCH=x86_64 INTERACTIVE=1 GUI=1 SOF_CNL_FW=/lib/firmware/intel/sof/sof-cnl.ri build/x86_64-efi/krnl.bzImage
```

Keep the option on subsequent builds. Omitting it removes the firmware
from the image. The firmware is a separate boot module. The driver checks
the ACPI NHLT for a four-channel 48 kHz array of type 0x0d and configures
the DSP directly. It uses the first microphone pair for stereo recording.
A successful probe selects `mic internal pin=0` by default. Select the
headset jack with its input number as shown in the control file.

## Boot settings

Add `hda.pin=24 hda.boost=20 hda.volume=35` to the kernel command line
to select codec input pin 24, apply 20 dB of capture gain and set playback
volume to 35 percent. Use the decimal pin from the control file. Each setting
is optional. The driver ignores unavailable pins and out-of-range values.

## Testing a microphone

For a level-only full-duplex check, see [Testing playback and recording together](audio-bringup.md#check-playback-and-recording-together).

Use the input number for the connected jack. Omit the filename to measure
the peak without saving samples. With the ALC892, use `-w 2` to let the mic
bias settle for two seconds before recording or measuring the level.

```sh
arecord -c 0 -w 2 -d 3
```

Start with no boost and speak at a steady volume. Record again with boost if the first peak is low.

```sh
echo input 0 > /dev/snd/controlC0
echo boost 0 > /dev/snd/controlC0
/ext2/bin/arecord -c 0 -w 2 -d 3 /ext2/tmp/plain.wav
echo boost 10 > /dev/snd/controlC0
/ext2/bin/arecord -c 0 -w 2 -d 3 /ext2/tmp/boost.wav
echo boost 0 > /dev/snd/controlC0
/ext2/bin/aplay /ext2/tmp/plain.wav
/ext2/bin/aplay /ext2/tmp/boost.wav
```

When saving a WAV, the recorder requires a new filename and reports the highest magnitude on
either channel. A peak near 32768 may indicate clipping. Reduce boost if
the sound distorts. Boost accepts whole dB from 0 through 30. The driver
uses available mic pin gain first, then applies any remainder digitally
with saturation. Line-in uses digital gain only. Settings persist until
changed or the sound server restarts. Close the recorder before changing
inputs or gain.

Raw readers should request multiples of four bytes and handle short reads.
The first read starts DMA and enables the input. Closing the device or
leaving it idle past the capture buffer timeout stops recording. Reopen
after an overrun. A three-second recording uses 576,044 bytes including
the WAV header.

## QEMU smoke test

Attach `-audiodev none,id=snd -device intel-hda -device hda-micro,audiodev=snd`
to an interactive guest with the ext2 tools installed. The commands above
should produce two silent files and play 144,000 frames each. Switch to
`hda-duplex` to check line-in or `hda-output` to check that the capture
device is absent. Testing analog bias, jack wiring and hardware gain
requires a real codec and microphone.

## ASUS Eee PC 1001P

On the ALC269 with subsystem 1043:83ce, the headphone and speaker pins
share amplifier power. Both EAPD controls stay enabled while pin control
selects the audible output. At probe time the driver prefers the built-in
microphone (node 0x12) unless it detects an external microphone.
