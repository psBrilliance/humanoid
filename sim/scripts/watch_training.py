"""Tail an rsl_rl console log and print one summary line per milestone.

Usage:
  python3 -u scripts/watch_training.py <train_console_output_file> [start_after_rel_iter]

Milestones are counted from the first iteration seen, so fresh runs and resumed
fine-tunes (which continue numbering, e.g. from 4498) both work. Prints:
  RUN STARTED num_envs=...   (read from the run's params/env.yaml -- catches the
                              1-env mistake that cost two runs on 2026-11-20)
  CHECKPOINT iter ... ep_len reward falls rhythm track ... sym_loss ... ETA
  ALERT when episodes shorten (ep_len < 500 after 200 iterations)
  CRASH? on a traceback, and exits when the final iteration is reached.
Meant to be run under Claude Code's Monitor tool, one event per printed line.
"""

import os
import re
import sys
import time

path = sys.argv[1]
start_after = int(sys.argv[2]) if len(sys.argv) > 2 else -1
REL_MILESTONES = {50, 100, 200, 300, 500, 750, 1000, 1500, 2000, 2500}
KEYS = {
  "Mean episode length": "ep_len",
  "Mean reward": "reward",
  "Episode_Termination/fell_over": "falls",
  "Metrics/gait_contact_match": "rhythm",
  "Episode_Reward/track_linear_velocity": "track",
  "Episode_Reward/gait_swing_height": "swing_pen",
  "Metrics/bounce_share_of_landings": "bounce",
  "Mean symmetry loss": "sym_loss",
  "Episode_Reward/joint_torques": "torque_pen",
  "Episode_Reward/action_rate_l2": "smooth_pen",
  "Curriculum/command_vel/lin_vel_x_max": "vmax",
}
HDR = re.compile(r"Learning iteration\s+(\d+)/(\d+)")
FAIL = re.compile(r"Traceback|Error|Killed|CUDA out of memory|nan detected", re.I)
IDLE_LIMIT = 600  # s without new output -> assume the run died

it = total = first_it = None
cur: dict[str, float] = {}
last_growth = time.time()

while not os.path.exists(path):
  time.sleep(2)

with open(path, errors="replace") as f:
  while True:
    line = f.readline()
    if not line:
      if time.time() - last_growth > IDLE_LIMIT:
        print(f"WATCH: no log output for {IDLE_LIMIT}s at iter {it} -- run may have died", flush=True)
        sys.exit(1)
      time.sleep(2)
      continue
    last_growth = time.time()

    if "Logging experiment in directory:" in line and start_after < 0:
      run_dir = line.split("directory:", 1)[1].strip()
      env_yaml = os.path.join(run_dir, "params", "env.yaml")
      for _ in range(60):
        if os.path.exists(env_yaml):
          break
        time.sleep(1)
      n = "?"
      if os.path.exists(env_yaml):
        for l in open(env_yaml):
          if l.strip().startswith("num_envs:"):
            n = l.split(":", 1)[1].strip()
            break
      print(f"RUN STARTED num_envs={n}  dir={run_dir}", flush=True)
      continue

    if FAIL.search(line) and "Episode_" not in line and "error_vel" not in line:
      print(f"CRASH? iter {it}: {line.strip()[:200]}", flush=True)
      if "Traceback" in line:
        time.sleep(3)
        print("\n".join(f.read().strip().splitlines()[-8:]), flush=True)
        sys.exit(2)

    m = HDR.search(line)
    if m:
      it, total, cur = int(m.group(1)), int(m.group(2)), {}
      if first_it is None:
        first_it = it
      continue

    s = line.strip()
    for k, short in KEYS.items():
      if s.startswith(k + ":"):
        try:
          cur[short] = float(s.split(":", 1)[1])
        except ValueError:
          pass

    if s.startswith("ETA:") and it is not None:
      rel = it - first_it
      if (rel in REL_MILESTONES or it >= total - 1) and rel > start_after:
        eta = s.split(":", 1)[1].strip()
        parts = [f"iter {it}/{total} (+{rel})"] + [f"{v}={cur[v]:.3f}" for v in KEYS.values() if v in cur]
        alert = ""
        if rel >= 200 and cur.get("ep_len", 1000) < 500:
          alert = "  <<< ALERT: episodes shortening (falling / collapse signature)"
        print("CHECKPOINT " + "  ".join(parts) + f"  ETA {eta}" + alert, flush=True)
      if total is not None and it >= total - 1:
        print("WATCH: final iteration reached", flush=True)
        sys.exit(0)
