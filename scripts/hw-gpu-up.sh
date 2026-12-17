#!/bin/bash
# Reset the test machine, mount the NFS export and start gpu-srv; returns once gpu-srv serves
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
#
# usage: hw-gpu-up.sh <tag>   NFS_SERVER (192.168.0.1), NFS_EXPORT (/srv/nfsroot/krnl);
# HW_RESET, HW_HOST or HW_TTY and the logs as hw-cycle.sh
set -u
d=$(dirname "$0"); logs=${HW_LOG:-tmp/hw}; tag=$1
WAIT=${WAIT:-30} "$d/hw-cycle.sh" "$tag" "svc start nfs-srv" \
    "echo mount ${NFS_SERVER:-192.168.0.1} 2049 ${NFS_EXPORT:-/srv/nfsroot/krnl} > /nfs/ctl" > /dev/null || exit 1
if [ -n "${HW_HOST:-}" ]; then
    # Driver messages stay on the console: wait for /dev/fb0 instead.
    HW_LOG=$logs "$d/hw-serial.sh" 10 "svc start gpu-srv" > "$logs/gpu-$tag.log"
    rc=1
    for _ in $(seq 30); do
        HW_LOG=$logs "$d/hw-serial.sh" 10 "cat /dev/fb0/ctl" > "$logs/fb-$tag.log"
        grep -a -q 'drv=' "$logs/fb-$tag.log" && { rc=0; break; }
        sleep 2
    done
    cat "$logs/fb-$tag.log" >> "$logs/gpu-$tag.log"
    grep -a -o 'drv=[^ ]* .*info=[^ ]*' "$logs/fb-$tag.log"
else
    HW_LOG=$logs HW_UNTIL='gpu-srv\] serving' "$d/hw-serial.sh" 60 "svc start gpu-srv" > "$logs/gpu-$tag.log"
    rc=$?
    grep -a -h 'gpu-srv\] serving\|\] ok ' "$logs/gpu-$tag.log"
fi
[ $rc -eq 0 ] || echo "hw-gpu-up: gpu-srv did not come up, see $logs/gpu-$tag.log" >&2
exit $rc
