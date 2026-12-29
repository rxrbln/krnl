# Testing a USB camera

Interactive and graphical boots start the camera service when the USB
device list contains a VideoControl interface. The camera stays idle
until a client requests a capture or starts streaming. For a camera
connected later, start the service if needed and check its modes.

```sh
echo start uvc-srv > /proc/svc
cat /dev/video/0/info
```

On the HP EliteBook 1040 G4 the Chicony 04f2:b5e7 uses a high-speed
isochronous endpoint. Alternate setting 6 allows three 938-byte
transactions per microframe. The endpoint context should therefore have
Max Packet Size 938, Max Burst Size 2 and Max ESIT Payload 2814.

```sh
echo format yuy2 320 240 30 > /dev/video/0/ctl
echo capture > /dev/video/0/ctl
cat /dev/video/0/info
```

Expect the frame count to increase and `last_bytes=153600`. The old
failure mode was a maximum packet length of 938 and all frames dropped.
Repeat at 640 by 480 for 614400 bytes. The raw frame is available from
`/dev/video/0/frame` and the converted image from `/dev/video/0/ppm`.

For a streaming test, select a listed MJPEG mode, read the counters
several seconds apart and stop the camera when finished.

```sh
echo format mjpeg 1280 720 30 > /dev/video/0/ctl
echo start > /dev/video/0/ctl
cat /dev/video/0/info
cat /dev/video/0/info
echo stop > /dev/video/0/ctl
```

The counters are cumulative. Check that `frames` increases while `drop`
and `err` stay unchanged. The mode line shows the requested frame rate.
Measure the delivered rate from the frame count and elapsed time.
