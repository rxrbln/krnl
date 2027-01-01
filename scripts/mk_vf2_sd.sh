#!/bin/sh
# Make a VisionFive 2 SD card that boots krnl directly:
#   p1 spl   (GPT type 2E54B353-...), p2 uboot (GPT type 5B193300-...),
#   p3 FAT (GPT type EBD0A0A2-...) with vf2_uEnv.txt + kernel/dtb/vf2go.
# Usage: scripts/mk_vf2_sd.sh DEVICE [BUILD_DIR] [FIRMWARE_DIR]
# WARNING: destroys the partition table and data on DEVICE.
set -eu

dev=${1:-}
if [ -z "$dev" ]; then
    echo "usage: $0 DEVICE [BUILD_DIR] [FIRMWARE_DIR]" >&2
    exit 2
fi
build=${2:-build/riscv64-visionfive2}
fw=${3:-$build/firmware}
for f in krnl.bin visionfive2.dtb vf2go.bin; do
    [ -f "$build/$f" ] || { echo "missing $build/$f; build the VF2 target first" >&2; exit 1; }
done
spl=$fw/u-boot-spl.bin.normal.out
payload=$fw/visionfive2_fw_payload.img
mkdir -p "$fw"
base=https://github.com/starfive-tech/VisionFive2/releases/download/JH7110_VF2_6.12_v6.0.0
# What is not there is downloaded and has to have the digest of the release; a file of one's own is taken as it is.
get() {
    [ -f "$1" ] && return
    curl -fL -o "$1.part" "$base/${1##*/}"
    echo "$2  $1.part" | sha256sum -c --quiet || { rm -f "$1.part"; exit 1; }
    mv -f "$1.part" "$1"
}
get "$spl" 219cd0860f16ffb775b51bdba8bb46543396288ac574a48f23125df7f67392cd
get "$payload" 089d190bff4d8edcc55eaf42faa7af2fa7dda36080068490f31bd2544ea918c4

echo "Writing GPT boot firmware and FAT kernel partition to $dev ..."
sgdisk --zap-all "$dev" >/dev/null
sgdisk \
    -n 1:4096:+2M -t 1:2E54B353-1271-4842-806F-E436D6AF6985 -c 1:spl \
    -n 2:8192:+4M -t 2:5B193300-FC78-40CD-8002-E86C45580B47 -c 2:uboot \
    -n 3:16384:0 -t 3:EBD0A0A2-B9E5-4433-87C0-68B6B72699C7 -c 3:boot \
    "$dev" >/dev/null
dd if="$spl" of="$dev" bs=512 seek=4096 conv=notrunc status=none
dd if="$payload" of="$dev" bs=512 seek=8192 conv=notrunc status=none
mkfs.vfat -F 32 -n BOOT -I --offset=16384 "$dev" >/dev/null
off=$((16384 * 512))
mcopy -i "$dev@@$off" "$build/krnl.bin" ::krnl.bin
mcopy -i "$dev@@$off" "$build/visionfive2.dtb" ::visionfive2.dtb
mcopy -i "$dev@@$off" "$build/vf2go.bin" ::vf2go.bin
mcopy -i "$dev@@$off" scripts/vf2_uEnv.txt ::vf2_uEnv.txt
[ -f "$build/vf2.itb" ] && mcopy -i "$dev@@$off" "$build/vf2.itb" ::vf2.itb
sync
echo "Done. Partitions:"
sgdisk -p "$dev" | tail -6
