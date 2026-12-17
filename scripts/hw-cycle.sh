#!/bin/bash
# Reset the test machine, wait for the krnl shell on its serial console or rshd, then run commands
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
#
# usage: hw-cycle.sh <tag> [command...]   logs: $HW_LOG/boot-<tag>.log and run-<tag>.log (default tmp/hw)
# HW_RESET is the reset command and HW_TTY or HW_HOST the console, all required: none of them has a default
# that could reach another test machine. WAIT is the maximum seconds per command (30);
# each command returns as soon as the shell prompt is back (hw-serial.sh).
# With HW_HOST (see hw-serial.sh) it waits for the rshd login instead; the boot log is then /dev/klog.
# Such targets need an INTERACTIVE=1 image: in a plain one the console shell runs the self-tests and exits,
# and the kernel powers off when the last rshd session ends, as no client is left. A plain image is refused.
set -u
[ -n "${HW_RESET:-}" ] && [ -n "${HW_HOST:-}${HW_TTY:-}" ] || { echo "hw-cycle: set HW_RESET and HW_HOST or HW_TTY" >&2; exit 2; }
d=$(dirname "$0"); tty=${HW_TTY:-}; logs=${HW_LOG:-tmp/hw}; tag=$1; shift
mkdir -p "$logs"
if [ -n "${HW_HOST:-}" ]; then
    $HW_RESET > /dev/null
    start=$SECONDS
    sleep 10 # the old system may still answer right after the reset
    until HW_LOG=$logs HW_RETRY=0 "$d/hw-serial.sh" 10 "cat /dev/klog" > "$logs/boot-$tag.log" 2> /dev/null; do
        [ $((SECONDS - start)) -lt 225 ] || { echo "no rshd after $((SECONDS - start)) s"; exit 1; }
        sleep 3
    done
    echo "shell after $((SECONDS - start)) s"
    # init starts ext2-srv at boot only in INTERACTIVE=1 and GUI images
    grep -a -q 'spawned task #[0-9]* (ext2-srv)' "$logs/boot-$tag.log" ||
        { echo "hw-cycle: plain image, deploy with INTERACTIVE=1 (it powers off after the last session)"; exit 1; }
    for c in "$@"; do HW_LOG=$logs "$d/hw-serial.sh" "${WAIT:-30}" "$c"; done | tee "$logs/run-$tag.log"
    exit 0
fi
stty -F "$tty" 115200 cs8 -cstopb -parenb raw -echo -crtscts clocal
timeout 240 cat "$tty" > "$logs/boot-$tag.log" & cp=$!
sleep 0.5
$HW_RESET > /dev/null
start=$SECONDS
while [ $((SECONDS - start)) -lt 225 ]; do
    sleep 1
    grep -a -q 'krnl\$' "$logs/boot-$tag.log" && break
done
sleep 2 # services started by init still print after the first prompt
kill $cp 2>/dev/null; wait $cp 2>/dev/null
grep -a -q 'krnl\$' "$logs/boot-$tag.log" || { echo "no shell after $((SECONDS - start)) s"; exit 1; }
echo "shell after $((SECONDS - start)) s"
for c in "$@"; do HW_LOG=$logs "$d/hw-serial.sh" "${WAIT:-30}" "$c"; done | tee "$logs/run-$tag.log"
