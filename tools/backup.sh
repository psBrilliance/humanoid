#!/usr/bin/env bash
# Back up the humanoid project so no single disk holds the only copy.
#
#   1. git: "backup", a bare repo on the E: drive (a separate physical SSD from F:, where the Linux disk lives),
#      gets every branch, the private history included. Any other remote (GitHub, public) gets only main, and the
#      pre-push hook (tools/git-hooks) checks it for personal info first.
#   2. files git doesn't hold, copied to E:
#      - the Robot Lab database (a consistent snapshot, safe while the server runs)
#      - private/ (personal notes, network details), bench run CSVs (robot-lab/media), the print files (prints/), the builder's slicer plates (slicer/plates),
#        training checkpoints + logs, sim data and videos (sim/logs, sim/data, sim/videos), downloaded models (cad/vendor)
#
# Safe to rerun: copies only what changed and never deletes anything from the backup.
# Usage: tools/backup.sh          (HUMANOID_BACKUP=/other/dir to change where)
set -uo pipefail
cd "$(dirname "$0")/.."
DEST="${HUMANOID_BACKUP:-/mnt/e/Backups/humanoid}"
failed=()

if [ ! -d "$(dirname "$DEST")" ]; then
  echo "backup drive not found: $(dirname "$DEST")" >&2
  exit 1
fi
mkdir -p "$DEST/files" "$DEST/db"

# 1. git: everything to the backup disk, only main anywhere else
for r in $(git remote); do
  echo "== git push $r"
  if [ "$r" = backup ]; then
    git push --all "$r" && git push --tags "$r" || failed+=("git push $r")
  else
    git push "$r" main || failed+=("git push $r main")
  fi
done

# 2a. Robot Lab database: snapshot locally with sqlite's backup API, then copy.
#     (sqlite shouldn't write straight onto the Windows drive.)
tmp=$(mktemp --suffix=.sqlite3)
if python3 - "$tmp" <<'PY'
import sqlite3, sys
src = sqlite3.connect("file:robot-lab/db.sqlite3?mode=ro", uri=True)
dst = sqlite3.connect(sys.argv[1])
src.backup(dst)
dst.close(); src.close()
PY
then
  cp "$tmp" "$DEST/db/robotlab-$(date +%F).sqlite3" && echo "== database -> $DEST/db/robotlab-$(date +%F).sqlite3" \
    || failed+=("database copy")
else
  failed+=("database snapshot")
fi
rm -f "$tmp"

# 2b. everything else git doesn't hold
for d in private robot-lab/media prints slicer/plates sim/logs sim/data sim/videos sim/build cad/vendor vision/out; do
  [ -d "$d" ] || continue
  echo "== $d"
  mkdir -p "$DEST/files/$d"
  rsync -rt --info=stats0 "$d/" "$DEST/files/$d/" || failed+=("copy $d")
done

if [ ${#failed[@]} -gt 0 ]; then
  printf 'FAILED: %s\n' "${failed[@]}" >&2
  exit 1
fi
echo "backup OK -> $DEST"
