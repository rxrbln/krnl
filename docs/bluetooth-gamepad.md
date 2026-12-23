# Xbox controller over Bluetooth Classic

This profile reads Xbox HID report 1 on a Classic Bluetooth link. It was
developed with an Intel 8265 and a controller that sends 17-byte HIDP
packets. Controllers using Bluetooth LE have a different connection path.

When the adapter shows `state=ready` in `/dev/bt/hci0/status`, put the
controller in pairing mode and run

```sh
bt=/dev/bt/hci0
echo scan classic > "$bt/ctl"
cat "$bt/scan"
```

Identify the controller by its address. Replace the example address below.
Wait for a connection entry in `devices` before sending `pair`.

```sh
addr=00:11:22:33:44:55
echo scan stop > "$bt/ctl"
echo connect "$addr" > "$bt/ctl"
cat "$bt/devices"
```

```sh
echo pair "$addr" > "$bt/ctl"
echo xbox "$addr" > "$bt/ctl"
cat "$bt/devices"
cat "$bt/gamepad"
```

Check for `enc=1` and a bond in `devices`. The service keeps bonds in
memory, so pairing may be needed after a restart. Use the `xbox` command
for this controller to keep it in report mode. The ordinary `hid` command
requests keyboard or mouse boot mode.

Each read of `gamepad` returns the latest state. Reopen the file or read
from offset zero to sample again. A short press between reads can be missed.
The file shows `idle` without an active Xbox profile and `waiting` until
the first supported report arrives.

- `reports` counts accepted input reports for this attachment.
- `btn` is the hexadecimal button mask in wire order. On the tested
  controller A, B, X, Y, LB and RB correspond to bits 0 through 5.
- `x1 y1` and `x2 y2` are the left and right stick values, from 0 to
  65535 with centre near 32768. Apply a dead zone in the application.
- `lt rt` are the analogue triggers from 0 to 1023.
- `hat` is the D-pad value, zero when released and 1 for up.

Use `echo disconnect "$addr" > "$bt/ctl"` to release the connection.
