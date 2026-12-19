#!/bin/bash
# Type one line into the krnl shell on a serial console or an rshd (telnet) login and print what comes back
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
#
# usage: hw-serial.sh <seconds> <command...>   (HW_TTY, the serial device, 115200 8N1)
# Returns when the shell prompt is back (HW_UNTIL, an ERE, overrides it), at the latest after <seconds>;
# the exit status is 1 on a timeout. HW_RETRY=<n> resends the line up to n times when the shell answers
# "unknown command" (default 2: the first run of a binary just copied to NFS often does).
# The line is written in one burst; HW_PACE=<ms> spaces the characters instead.
# HW_HOST=<host>[:port] logs in to rshd instead (port 2323, password RSHD_PASSWORD or "test", prompt "$ ").
# Each call is one session; the target has to run an INTERACTIVE=1 image (see hw-cycle.sh), whose console
# shell stays a client: otherwise the end of the last session powers it off.
# HW_MAX_TEMP=<C> refuses the command (exit 3) while the GPU driver reports gpu_temp= at or above it in /dev/fb0/ctl.
# There is no default device: the serial console moves between test machines, and a line typed
# into the wrong one starts services there.
set -u
[ -n "${HW_HOST:-}${HW_TTY:-}" ] || { echo "hw-serial: set HW_HOST or HW_TTY" >&2; exit 2; }
tty=${HW_TTY:-}
w=$1; shift
if [ -n "${HW_MAX_TEMP:-}" ]; then
	t=$(HW_MAX_TEMP= "$0" 10 "cat /dev/fb0/ctl" 2> /dev/null | grep -a -o 'gpu_temp=[0-9]*' | head -1)
	t=${t#gpu_temp=}
	[ -z "$t" ] || [ "$t" -lt "$HW_MAX_TEMP" ] || { echo "hw-serial: GPU at $t C, HW_MAX_TEMP $HW_MAX_TEMP: refused" >&2; exit 3; }
fi
tries=${HW_RETRY:-2}
mkdir -p "${HW_LOG:-tmp/hw}"
log=$(mktemp "${HW_LOG:-tmp/hw}/serial.XXXXXX")
line="$*"$'\n'
if [ -n "${HW_HOST:-}" ]; then
	until_re=${HW_UNTIL:-'^\$ ?$'}
	host=${HW_HOST%:*}; port=2323; [ "$host" = "$HW_HOST" ] || port=${HW_HOST##*:}
	exec 3<>"/dev/tcp/$host/$port" || { rm -f "$log"; echo "hw-serial: no rshd on $HW_HOST" >&2; exit 1; }
else
	until_re=${HW_UNTIL:-'^krnl\$ ?$'}
	stty -F "$tty" 115200 cs8 -cstopb -parenb raw -echo -crtscts clocal
fi

send() {
	if [ -n "${HW_HOST:-}" ]; then
		printf '%s' "$line" >&3
	elif [ "${HW_PACE:-0}" -gt 0 ]; then
		for ((i = 0; i < ${#line}; i++)); do printf '%s' "${line:i:1}" > "$tty"; sleep "0.$(printf '%03d' "$HW_PACE")"; done
	else
		printf '%s' "$line" > "$tty"
	fi
}

# Output since byte offset $1 of the log, without CR and telnet negotiation bytes.
since() { tail -c +$(($1 + 1)) "$log" | LC_ALL=C tr -d '\r\000\001\003\373\374\375\376\377'; }

# Waits up to $1 s for the ERE $2 in the output since byte offset $3.
wait_for() {
	local end=$((SECONDS + $1))
	while [ $SECONDS -lt $end ] && kill -0 $p 2>/dev/null; do
		since "$3" | grep -a -q -E "$2" && return 0
		sleep 0.2
	done
	# the reader ends when the remote session closes right after its last output
	since "$3" | grep -a -q -E "$2"
}

if [ -n "${HW_HOST:-}" ]; then
	timeout $((w * (tries + 1) + 20)) cat <&3 > "$log" & p=$!
else
	timeout $((w * (tries + 1) + 20)) cat "$tty" > "$log" & p=$!
fi
sleep 0.3
if [ -n "${HW_HOST:-}" ]; then
	wait_for 8 'assword:' 0 && printf '%s\n' "${RSHD_PASSWORD:-test}" >&3 && wait_for 8 '^\$ ?$' 0 ||
		{ kill $p 2>/dev/null; rm -f "$log"; echo "hw-serial: rshd login on $HW_HOST failed" >&2; exit 1; }
	skip=$(stat -c %s "$log")
fi
rc=1
while :; do
	from=$(stat -c %s "$log")
	send
	rc=1
	wait_for "$w" "$until_re" "$from" && rc=0
	if [ $tries -gt 0 ] && since "$from" | grep -a -q 'unknown command:'; then
		tries=$((tries - 1))
		continue
	fi
	break
done
sleep 0.2
kill $p 2>/dev/null; wait $p 2>/dev/null
if [ -n "${HW_HOST:-}" ]; then
	# Keep the socket open until rshd finishes the shell and closes its end.
	# Drain the logout echo separately so it stays out of the command output.
	if (printf 'exit\n' >&3) 2>/dev/null && [ "$rc" -eq 0 ]; then
		timeout 2 cat <&3 >/dev/null 2>&1
	fi
	exec 3>&-
fi
since "${skip:-0}"
rm -f "$log"
[ $rc -eq 0 ] || echo "hw-serial: no end pattern within ${w} s" >&2
exit $rc
