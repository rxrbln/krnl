# Synaptics touchpad and pointing stick on the HP EliteBook

The SYN3027 presents two devices on the i8042 active multiplexer. In
legacy mode a Synaptics identification query reaches the pointing stick
(`004612`). The driver checks the ACPI ID, controller revision 1.1, stick
on port 1 and touchpad on port 2 before enabling absolute reports.
The stick keeps its three-byte relative packets. The touchpad sends
six-byte packets with finger count and independent left and right buttons.

One finger moves the pointer. Two fingers scroll along the first dominant
axis until the finger count changes. Short taps with one, two or three
fingers send a left, right or middle click respectively. The pointing
stick and pad share button state so releasing one device cannot end a drag
that is still held on the other.

## Verification

Run `cat /dev/hidctl` before and after each gesture. Expect `mux=1`,
`id=014718`, `synpad=active` and no increase in `bad` or `aux_errors`.
The `stick` counter counts complete relative packets. The `scroll` and
`horizontal` counters count emitted wheel events. The three `taps`
counters are in left, right, middle order. Check that a swipe or a
physical click does not increment the tap counters.

As root, `echo synstop > /dev/hidctl` restores relative touchpad mode
while keeping the two input streams separate. With both devices idle,
`echo synpad > /dev/hidctl` re-enables gestures. The `restored` field
is zero while absolute mode is active and one after successful restoration.

The host test in `scripts/test-usb-ps2.cc` covers interleaved packets,
overlapping button presses, taps, scroll direction, mode restoration and
a driver restart with absolute mode already enabled.
