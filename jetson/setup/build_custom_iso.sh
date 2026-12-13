#!/usr/bin/env bash
# Build a copy of NVIDIA's Jetson ISO (JetPack 7.2.1, r39.2.1) whose microSD install stops the system (APP)
# partition at a fixed size, leaving the rest of the card free for our own partitions (models / logs / video),
# which are created over SSH after the first boot.
#
# Why root: NVIDIA's installer layer (a squashfs) contains overlay whiteouts (character devices), root-owned
# files and trusted.* xattrs. Only root can unpack and repack it exactly.
#
# What it changes: ONE line, /opt/nvidia/ptable.orin.mmc.dynamic, partition 1 ("APP") gets a size= field.
# Everything else in the layer is repacked unchanged (checked below: same file list, owners, modes, xattr count).
# The layer is repacked with xz (the installer kernel has CONFIG_SQUASHFS_XZ=y; the ISO's ubuntu-server-minimal
# layer is already xz) so it is smaller than the original and is written back over the original's place in a
# COPY of the ISO, zero-padded to the original length. md5sum.txt is updated in place (same line length).
#
# Usage (WSL, from anywhere):
#   sudo bash ~/humanoid/jetson/setup/build_custom_iso.sh [APP_GiB]      (default 80)
# Input : F:\jetsoninstaller-r39.2.1-2026-08-07-18-30-47-arm64.iso  (untouched)
# Output: F:\jetsoninstaller-r39.2.1-sd-app<APP_GiB>g.iso
set -euo pipefail

APP_GIB="${1:-80}"
ISO_IN=/mnt/f/jetsoninstaller-r39.2.1-2026-08-07-18-30-47-arm64.iso
ISO_OUT=/mnt/f/jetsoninstaller-r39.2.1-sd-app${APP_GIB}g.iso
SQ_NAME=ubuntu-server-minimal.ubuntu-server.installer.kernel.nvidia.squashfs
SQ_ORIG="${SQ_ORIG:?set SQ_ORIG to the original $SQ_NAME extracted from ISO_IN}"
WORK=/var/tmp/jetiso-build
# Byte offsets inside ISO_IN (r39.2.1 ISO), found 2026-12-04 by jetson/setup/locate_in_iso.py; checked again below:
SQ_OFFSET="${SQ_OFFSET:-519223296}"
MD5_OFFSET="${MD5_OFFSET:-1666427696}"

[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
ORIG_LEN=$(stat -c %s "$SQ_ORIG")
APP_SECTORS=$(( APP_GIB * 1024 * 1024 * 1024 / 512 ))

echo "== 1/6 unpack NVIDIA's installer layer (as root, exact)"
rm -rf "$WORK"; mkdir -p "$WORK"
unsquashfs -q -d "$WORK/root" "$SQ_ORIG"

echo "== 2/6 cap the microSD system partition at ${APP_GIB} GiB (${APP_SECTORS} sectors)"
PT="$WORK/root/opt/nvidia/ptable.orin.mmc.dynamic"
grep -q 'p1 : start=     3131968, type=' "$PT" || { echo "unexpected APP line in $PT"; exit 1; }
sed -i "s|p1 : start=     3131968, type=|p1 : start=     3131968, size=   ${APP_SECTORS}, type=|" "$PT"
grep 'name="APP"' "$PT"

echo "== 3/6 repack with xz"
mksquashfs "$WORK/root" "$WORK/new.squashfs" -noappend -comp xz -b 1048576 -no-progress -quiet
NEW_LEN=$(stat -c %s "$WORK/new.squashfs")
echo "original $ORIG_LEN bytes, new $NEW_LEN bytes"
[ "$NEW_LEN" -le "$ORIG_LEN" ] || { echo "new layer is bigger than the original: stopping"; exit 1; }

echo "== 4/6 check nothing else changed"
unsquashfs -lln "$SQ_ORIG"        | awk '{print $1,$2,$NF}' | sort > "$WORK/list.orig"
unsquashfs -lln "$WORK/new.squashfs" | awk '{print $1,$2,$NF}' | sort > "$WORK/list.new"
diff "$WORK/list.orig" "$WORK/list.new" && echo "same files, modes and owners"
X0=$(unsquashfs -s "$SQ_ORIG" | grep -i "number of xattr ids" || true)
X1=$(unsquashfs -s "$WORK/new.squashfs" | grep -i "number of xattr ids" || true)
echo "xattrs: original [$X0]  new [$X1]"
[ "$X0" = "$X1" ] || { echo "xattr count differs: stopping"; exit 1; }

echo "== 5/6 write the copy: $ISO_OUT"
cp --sparse=never "$ISO_IN" "$ISO_OUT.part"
# padded layer over the original's extent
truncate -s "$ORIG_LEN" "$WORK/new.squashfs"
cmp -s <(dd if="$ISO_IN" bs=1M iflag=skip_bytes,count_bytes skip="$SQ_OFFSET" count="$ORIG_LEN" status=none) "$SQ_ORIG" \
  || { echo "SQ_OFFSET does not point at the original layer: stopping"; rm -f "$ISO_OUT.part"; exit 1; }
dd if="$WORK/new.squashfs" of="$ISO_OUT.part" bs=1M seek="$SQ_OFFSET" oflag=seek_bytes conv=notrunc status=none
# md5sum.txt entry (32 hex chars, same length)
OLD_MD5=$(md5sum "$SQ_ORIG" | cut -c1-32)
NEW_MD5=$(md5sum "$WORK/new.squashfs" | cut -c1-32)
[ "$(dd if="$ISO_IN" bs=1 skip="$MD5_OFFSET" count=32 status=none)" = "$OLD_MD5" ] \
  || { echo "MD5_OFFSET does not point at the old checksum: stopping"; rm -f "$ISO_OUT.part"; exit 1; }
printf '%s' "$NEW_MD5" | dd of="$ISO_OUT.part" bs=1 seek="$MD5_OFFSET" conv=notrunc status=none

echo "== 6/6 verify the copy"
cmp -s <(dd if="$ISO_OUT.part" bs=1M iflag=skip_bytes,count_bytes skip="$SQ_OFFSET" count="$ORIG_LEN" status=none) "$WORK/new.squashfs" \
  && echo "layer in the new ISO matches"
unsquashfs -cat "$WORK/new.squashfs" opt/nvidia/ptable.orin.mmc.dynamic | grep 'name="APP"'
mv "$ISO_OUT.part" "$ISO_OUT"
chown 1000:1000 "$ISO_OUT" 2>/dev/null || true
rm -rf "$WORK"
echo "DONE: $ISO_OUT"
