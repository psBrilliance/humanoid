#!/usr/bin/env bash
# After cloning the Jetson's card onto a BIGGER card: grow the system partition (APP, p1, physically last) to a fixed
# size and add three data partitions behind it, all while running from that card.
#
#   scp ~/humanoid/jetson/setup/partition_sd.sh jetson:~/jetson/
#   ssh jetson 'sudo bash ~/jetson/partition_sd.sh'          # dry run: prints the plan, changes nothing
#   ssh jetson 'sudo bash ~/jetson/partition_sd.sh --go'     # do it
#
# Layout (GiB, override with env vars): APP_GIB=80, MODELS_GIB=40, LOGS_GIB=16, video = the rest.
# Mounts: /data/models, /data/logs, /data/video (ext4, noatime, nofail so a bad data partition never stops boot).
#
# How: dump the GPT with sfdisk, change ONLY p1's size, append the new partitions with explicit starts, drop last-lba
# so the table is rewritten for the whole card (this also moves the backup GPT header to the real end), write it in
# one go, then tell the kernel (partx; resizing a mounted partition is allowed) and grow ext4 online (resize2fs).
# Every other partition keeps its start, size, type, name, UUID and attributes; the script checks that.
# Safe to re-run: it skips what is already done.
set -euo pipefail

GO=0; [ "${1:-}" = "--go" ] && GO=1
APP_GIB="${APP_GIB:-80}"; MODELS_GIB="${MODELS_GIB:-40}"; LOGS_GIB="${LOGS_GIB:-16}"
U="${SUDO_USER:-$(id -un)}"
LINUX_FS=0FC63DAF-8483-4772-8E79-3D69D8477DE4
GIB=2097152   # sectors
die() { echo "STOP: $*"; exit 1; }

[ "$(id -u)" = 0 ] || die "run with sudo"
ROOT=$(findmnt -no SOURCE /)
[[ "$ROOT" =~ ^(/dev/mmcblk[0-9]+)p1$ ]] || die "root is $ROOT, expected an SD card partition 1"
DISK=${BASH_REMATCH[1]}
DISK_SECTORS=$(blockdev --getsz "$DISK")
echo "card $DISK: $((DISK_SECTORS / GIB)) GiB; root $ROOT"

WORK=$(mktemp -d); trap 'rm -rf "$WORK"' EXIT
sfdisk -d "$DISK" > "$WORK/before" 2>/dev/null
grep -q '^label: gpt' "$WORK/before" || die "not a GPT card"

have_part() { grep -q "name=\"$1\"" "$WORK/before"; }
if have_part models && have_part logs && have_part video; then
  echo "partitions already there: skipping the partition step"
  PART_DONE=1
else
  PART_DONE=0
  if have_part models || have_part logs || have_part video; then die "some data partitions exist but not all: look by hand"; fi
  P1=$(grep "^${DISK}p1 :" "$WORK/before")
  P1_START=$(sed -E 's/.*start= *([0-9]+).*/\1/' <<<"$P1")
  P1_SIZE=$(sed -E 's/.*size= *([0-9]+).*/\1/' <<<"$P1")
  LAST_END=$(awk -F'[=,]' '/start=/{s=$2+0; z=$4+0; if (s+z>m) m=s+z} END{print m}' "$WORK/before")
  [ $((P1_START + P1_SIZE)) = "$LAST_END" ] || die "APP (p1) is not the last partition on the card"
  APP_SECTORS=$((APP_GIB * GIB))
  [ "$APP_SECTORS" -ge "$P1_SIZE" ] || die "APP is already bigger than ${APP_GIB} GiB"
  align() { echo $(( ($1 + 2047) / 2048 * 2048 )); }
  S_MODELS=$(align $((P1_START + APP_SECTORS)))
  S_LOGS=$((S_MODELS + MODELS_GIB * GIB))
  S_VIDEO=$((S_LOGS + LOGS_GIB * GIB))
  VIDEO_SECTORS=$((DISK_SECTORS - 34 - S_VIDEO))
  [ "$VIDEO_SECTORS" -gt $((8 * GIB)) ] || die "card too small for this layout (video would be $((VIDEO_SECTORS / GIB)) GiB)"
  N=$(grep -oE "^${DISK}p[0-9]+" "$WORK/before" | sed "s|${DISK}p||" | sort -n | tail -1)
  N_MODELS=$((N + 1)); N_LOGS=$((N + 2)); N_VIDEO=$((N + 3))

  { grep -v '^last-lba:' "$WORK/before" \
      | sed -E "\%^${DISK}p1 :% s/size= *[0-9]+/size=${APP_SECTORS}/"
    echo "${DISK}p${N_MODELS} : start=${S_MODELS}, size=$((MODELS_GIB * GIB)), type=${LINUX_FS}, name=\"models\""
    echo "${DISK}p${N_LOGS} : start=${S_LOGS}, size=$((LOGS_GIB * GIB)), type=${LINUX_FS}, name=\"logs\""
    echo "${DISK}p${N_VIDEO} : start=${S_VIDEO}, size=${VIDEO_SECTORS}, type=${LINUX_FS}, name=\"video\""
  } > "$WORK/after"

  echo
  echo "plan:"
  echo "  APP    p1          $((P1_SIZE / GIB)) GiB -> ${APP_GIB} GiB"
  echo "  models p${N_MODELS}  ${MODELS_GIB} GiB at sector ${S_MODELS}"
  echo "  logs   p${N_LOGS}  ${LOGS_GIB} GiB at sector ${S_LOGS}"
  echo "  video  p${N_VIDEO}  $((VIDEO_SECTORS / GIB)) GiB at sector ${S_VIDEO}"
  echo "table change (diff of sfdisk dumps):"
  diff "$WORK/before" "$WORK/after" || true
  # nothing but last-lba, p1's size and the three new lines may differ
  CHANGED=$(diff <(grep -v '^last-lba:' "$WORK/before" | grep -v "^${DISK}p1 :") \
                 <(grep -v "^${DISK}p\(1\|${N_MODELS}\|${N_LOGS}\|${N_VIDEO}\) :" "$WORK/after") || true)
  [ -z "$CHANGED" ] || die "unexpected change to other partitions: $CHANGED"
fi

if [ "$GO" = 0 ]; then echo; echo "dry run: nothing changed. Re-run with --go."; exit 0; fi

if [ "$PART_DONE" = 0 ]; then
  echo "== writing the partition table"
  sfdisk -d "$DISK" > "/root/gpt-before-$(date +%F-%H%M%S).sfdisk"   # undo copy
  sfdisk --no-reread --no-tell-kernel --wipe never --wipe-partitions never -q "$DISK" < "$WORK/after"
  sfdisk --verify "$DISK"
  echo "== telling the kernel"
  partx -u -n 1 "$DISK"
  partx -a -n "${N_MODELS}:${N_VIDEO}" "$DISK"
  udevadm settle
  echo "== growing the system filesystem online"
  resize2fs "$ROOT"
fi

echo "== filesystems and mounts"
for name in models logs video; do
  [ -e "/dev/disk/by-partlabel/$name" ] || die "no partition labelled $name"
  dev=$(readlink -f "/dev/disk/by-partlabel/$name")
  if [ -z "$(blkid -p -s TYPE -o value "$dev")" ]; then mkfs.ext4 -q -F -m 0 -L "$name" "$dev"; fi
  uuid=$(blkid -p -s UUID -o value "$dev")
  mkdir -p "/data/$name"
  grep -q "$uuid" /etc/fstab || echo "UUID=$uuid /data/$name ext4 defaults,noatime,nofail,x-systemd.device-timeout=10s 0 2" >> /etc/fstab
done
systemctl daemon-reload
mount -a
chown "$U:$U" /data/models /data/logs /data/video
echo
df -h / /data/models /data/logs /data/video
lsblk -o NAME,SIZE,FSTYPE,LABEL,PARTLABEL,MOUNTPOINT "$DISK"
