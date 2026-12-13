#!/bin/bash
# Compare the trained leg-length candidates (Humanoid-V3-RS01-Gait-{A,B,C}).
# For each: gait quality at 0.4 m/s, motor load (RMS vs the RS01's 6 N*m rating,
# peak vs 17 N*m), the joint ranges it uses, and a side-view video.
# Usage: scripts/compare_legs.sh [A B C]
cd "$(dirname "$0")/.."
for k in "${@:-A B C}"; do
  for kk in $k; do
    OUT=logs/console/compare_legs_$kk.txt
    : > "$OUT"
    dir=$(ls -td logs/rsl_rl/v3_rs01_gait_$kk/*rs01_v3_gait_$kk 2>/dev/null | head -1)
    ckpt=$(ls -t "$dir"/model_*.pt 2>/dev/null | head -1)
    [ -z "$ckpt" ] && { echo "== $kk: no checkpoint" | tee -a "$OUT"; continue; }
    task=Humanoid-V3-RS01-Gait-$kk
    echo "== candidate $kk  ($ckpt)" | tee -a "$OUT"
    ./run python scripts/gait_metrics.py $task "$ckpt" 0.4 2>&1 | sed -n '/^task/,$p' | tee -a "$OUT"
    ./run python scripts/torque_check.py $task "$ckpt" 0.4 17.0 6.0 2>&1 | grep -v "^\s*(" | tail -20 | tee -a "$OUT"
    ./run python scripts/joint_envelope.py $task "$ckpt" 2>&1 | sed -n '/^task/,$p' | tee -a "$OUT"
    ./run python scripts/render.py $task "$ckpt" videos/v3_legs_${kk}_side.mp4 400 0.4 > /dev/null 2>&1 \
      && echo "video: videos/v3_legs_${kk}_side.mp4" | tee -a "$OUT"
  done
done
