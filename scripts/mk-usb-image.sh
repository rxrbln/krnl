#!/bin/sh
# mk-usb-image.sh KERNEL ROOT_DIR OUT [SIZE_MIB] [NETWORK_FILE] [DOS_DIR...]: disk image that a PC BIOS boots from a USB stick
#
# MBR and GRUB in the gap before the only partition, ext2 with the kernel and the programs of ROOT_DIR.
# NETWORK_FILE (or "") becomes /etc/network, only readable by root. Each DOS_DIR goes to /dos, in small letters.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
[ $# -ge 3 ] || { sed -n '2s/^# //p' "$0" >&2; exit 2; }
kernel=$1 root=$2 out=$3 mib=${4:-256} network=${5:-}
shift $(($# < 5 ? $# : 5)) # the rest are DOS directories
export PATH="$PATH:/sbin:/usr/sbin"
for g in /usr/lib64/grub/i386-pc /usr/lib/grub/i386-pc; do [ -f "$g/boot.img" ] && break; done
[ -f "$g/boot.img" ] || { echo "GRUB for i386-pc is missing" >&2; exit 1; }
work=$out.tmp
rm -rf "$work" "$out"
mkdir -p "$work"
trap 'rm -rf "$work"' EXIT
start=2048 # sector of the partition
uuid=${KRNL_DISK_UUID:-$(cat /proc/sys/kernel/random/uuid)} # with SOURCE_DATE_EPOCH also the same image again

cp -a "$root" "$work/root"
rm -f "$work/root/etc/seq.txt" "$work/root/etc/hello.txt" "$work/root/etc/posix.sh" # of the tests
mkdir -p "$work/root/boot/grub"
cp "$kernel" "$work/root/boot/krnl.elf"
cat > "$work/root/boot/grub/grub.cfg" <<EOF
set timeout=3
set default=0
insmod all_video
# multiboot sets gfxpayload to the mode of the kernel header, so the mode is chosen after it.
menuentry "krnl" {
	echo "Loading krnl"
	multiboot /boot/krnl.elf root=UUID=$uuid
	set gfxpayload=1280x720x32,1366x768x32,1024x768x32,800x600x32,text
	echo "Starting krnl"
	boot
}
menuentry "krnl, without graphics driver" {
	echo "Loading krnl"
	multiboot /boot/krnl.elf root=UUID=$uuid gpu=boot
	set gfxpayload=1280x720x32,1366x768x32,1024x768x32,800x600x32,text
	echo "Starting krnl"
	boot
}
menuentry "krnl, 1024x768" {
	echo "Loading krnl"
	multiboot /boot/krnl.elf root=UUID=$uuid
	set gfxpayload=1024x768x32,800x600x32,text
	echo "Starting krnl"
	boot
}
menuentry "krnl, VGA text" {
	echo "Loading krnl"
	multiboot /boot/krnl.elf root=UUID=$uuid console=vga
	set gfxpayload=text
	echo "Starting krnl"
	boot
}
EOF
[ -z "$network" ] || cp "$network" "$work/root/etc/network"
for dir; do
    name=$(basename "$dir" | tr 'A-Z' 'a-z')
    mkdir -p "$work/root/dos"
    [ ! -e "$work/root/dos/$name" ] || { echo "/dos/$name is there twice" >&2; exit 1; }
    cp -r "$dir" "$work/root/dos/$name"
done

mke2fs -q -t ext2 -b 4096 -O none,filetype -L krnl -U "$uuid" -E hash_seed="$uuid",root_owner=0:0 -F -d "$work/root" "$work/ext2.img" $((mib - 1))M
python3 "$(dirname "$0")/ext2-root-owner.py" "$work/ext2.img" "$work/root" mke2fs
if [ -n "$network" ]; then
    printf 'sif /etc/network mode 0100600\n' | debugfs -w -f - "$work/ext2.img" > /dev/null 2>&1
    debugfs -R 'stat /etc/network' "$work/ext2.img" 2>/dev/null | grep -q 'Mode: *0600.*' || { echo "/etc/network is not protected" >&2; exit 1; }
fi

grub-mkimage -O i386-pc -d "$g" -p '(,msdos1)/boot/grub' -o "$work/core.img" \
    biosdisk part_msdos ext2 normal configfile multiboot all_video vbe vga boot echo test ls reboot halt
[ "$(stat -c %s "$work/core.img")" -le $(((start - 1) * 512)) ] || { echo "GRUB does not fit before the partition" >&2; exit 1; }
truncate -s "${mib}M" "$work/disk.img"
printf '%s,,L,*\n' $start | sfdisk -q --label dos "$work/disk.img"
sfdisk -q --disk-id "$work/disk.img" "0x${uuid%%-*}"
# Boot code without the partition table; it loads the core image from sector 1 and does not trust a wrong drive number.
dd if="$g/boot.img" of="$work/disk.img" bs=1 count=440 conv=notrunc status=none
printf '\220\220' | dd of="$work/disk.img" bs=1 seek=102 conv=notrunc status=none
dd if="$work/core.img" of="$work/disk.img" bs=512 seek=1 conv=notrunc status=none
dd if="$work/ext2.img" of="$work/disk.img" bs=1M seek=$((start / 2048)) conv=notrunc,sparse status=none
mv "$work/disk.img" "$out"
echo "$out: $mib MiB, root=UUID=$uuid"
