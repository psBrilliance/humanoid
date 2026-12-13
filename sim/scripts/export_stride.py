"""One average stride of the left hip pitch + knee (+ ankle pitch and roll) from a trained policy, for the bench rig's
"walk in the air" tests (pi/robstride_move.py leg-walk; leg-walk4 adds the ankle, 2026-12-07).

Usage:
  ./sim/run python scripts/export_stride.py <TASK> <checkpoint.pt> [vx=0.4]

Walks 64 robots straight ahead at vx, cuts the left leg's motion into strides at each left-foot
touchdown, resamples every stride to N points and takes the median. Signs: hip as FLEXION
(+ = thigh forward: larger at touchdown than at lift-off, checked from the data), knee as BEND
(+ = bent: the spec's knee range is checked to be mostly positive). Ankle pitch and roll as the sim has them
(left leg: pitch + = toe down, roll + = outer edge up: the CAD's pushrod.Rods signs). Prints the table as a Python
constant to paste into robstride_move.py (the Pi has no numpy and no sim).
"""

import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch

import mjlab.tasks  # noqa: F401  (populate registry)
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

task, ckpt = sys.argv[1], Path(sys.argv[2])
VX = float(sys.argv[3]) if len(sys.argv) > 3 else 0.4
N, WARMUP, STEPS, B = 50, 150, 400, 64
device = "cuda:0" if torch.cuda.is_available() else "cpu"

env_cfg = load_env_cfg(task, play=True)
env_cfg.scene.num_envs = B
_tw = env_cfg.commands["twist"]
_tw.rel_heading_envs = 0.0
_tw.rel_standing_envs = 0.0
agent_cfg = load_rl_cfg(task)
env = ManagerBasedRlEnv(cfg=env_cfg, device=device, render_mode=None)
env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device=device)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
policy = runner.get_inference_policy(device=device)

u = env.unwrapped
dt = float(u.step_dt)
cmd = u.command_manager.get_term("twist")
robot = u.scene["robot"]
contact = u.scene["feet_ground_contact"]
names = list(robot.joint_names)
ih, ik = names.index("left_hip_pitch_joint"), names.index("left_knee_joint")
EXTRA = [n for n in ("left_ankle_pitch_joint", "left_ankle_roll_joint", "left_hip_roll_joint", "left_hip_yaw_joint")
         if n in names]  # hip roll / yaw added 2026-12-09 for the 6-motor leg on the bench hip
JOINTS = [ih, ik] + [names.index(n) for n in EXTRA]
klo, khi = (float(robot.data.joint_pos_limits[0, ik, k]) for k in (0, 1))

obs, _ = env.reset()
Q, C = [], []
for step in range(WARMUP + STEPS):
  cmd.command[:, 0], cmd.command[:, 1], cmd.command[:, 2] = VX, 0.0, 0.0
  with torch.inference_mode():
    obs, _, _, _ = env.step(policy(obs))
  if step >= WARMUP:
    Q.append(robot.data.joint_pos[:, JOINTS].clone().cpu())
    C.append((contact.data.found[:, 0] > 0).clone().cpu())  # left foot (sensor order: left, right)
env.close()
Q = torch.stack(Q).numpy()  # [T, B, joints]
C = torch.stack(C).numpy()  # [T, B]

knee_sign = 1.0 if abs(khi) >= abs(klo) else -1.0
strides, periods, hip_td, hip_lo = [], [], [], []
for b in range(B):
  c = C[:, b]
  td = np.flatnonzero(~c[:-1] & c[1:]) + 1  # touchdowns
  lo = np.flatnonzero(c[:-1] & ~c[1:]) + 1  # lift-offs
  hip_td += list(Q[td, b, 0])
  hip_lo += list(Q[lo, b, 0])
  for a, z in zip(td[:-1], td[1:]):
    n = z - a
    if not 0.6 / dt <= n <= 1.6 / dt:  # not a steady stride (a stumble, a stop)
      continue
    x = np.linspace(0, n, N, endpoint=False)
    strides.append(np.stack([np.interp(x, np.arange(n + 1), Q[a:z + 1, b, j]) for j in range(len(JOINTS))], axis=1))
    periods.append(n * dt)
hip_sign = 1.0 if np.mean(hip_td) > np.mean(hip_lo) else -1.0  # flexion: the thigh is forward at touchdown
S = np.array(strides)  # [strides, N, 2]
med = np.median(S, axis=0)
hip, knee = hip_sign * med[:, 0], knee_sign * med[:, 1]
period = float(np.median(periods))
spread = np.degrees(np.percentile(np.abs(S - med), 90, axis=(0, 1)))
w = np.gradient(np.stack([hip, knee], 1), period / N, axis=0)
print(f"task {task}, vx {VX} m/s: {len(S)} strides from {B} robots, period median {period:.3f} s "
      f"(10-90%: {np.percentile(periods, 10):.3f}-{np.percentile(periods, 90):.3f})")
print(f"signs: hip flexion = {hip_sign:+.0f} x left_hip_pitch, knee bend = {knee_sign:+.0f} x left_knee "
      f"(knee limits {np.degrees(klo):.0f}..{np.degrees(khi):.0f} deg)")
print(f"hip flexion {np.degrees(hip.min()):.1f}..{np.degrees(hip.max()):.1f} deg, knee {np.degrees(knee.min()):.1f}.."
      f"{np.degrees(knee.max()):.1f} deg; peak speeds hip {np.abs(w[:, 0]).max():.2f}, knee {np.abs(w[:, 1]).max():.2f} rad/s; "
      f"90% of strides within {spread[0]:.1f} / {spread[1]:.1f} deg of the median")
print("\n# paste into pi/robstride_move.py:")
print(f"WALK_D = {{  # scripts/export_stride.py {task} {ckpt.parent.name}/{ckpt.name} {VX}: one stride from left touchdown, {N} samples")
print(f"  \"period\": {period:.4f},  # s at full speed")
print(f"  \"hip\": ({', '.join(f'{v:.4f}' for v in hip)}),  # flexion, rad")
print(f"  \"knee\": ({', '.join(f'{v:.4f}' for v in knee)}),  # bend, rad")
col = {n: 2 + i for i, n in enumerate(EXTRA)}
if "left_ankle_roll_joint" in col:
  ap, ar = med[:, col["left_ankle_pitch_joint"]], med[:, col["left_ankle_roll_joint"]]
  wa = np.gradient(np.stack([ap, ar], 1), period / N, axis=0)
  print(f"#  ankle pitch {np.degrees(ap.min()):.1f}..{np.degrees(ap.max()):.1f} deg, roll {np.degrees(ar.min()):.1f}.."
        f"{np.degrees(ar.max()):.1f} deg; peak speeds {np.abs(wa[:, 0]).max():.2f} / {np.abs(wa[:, 1]).max():.2f} rad/s; "
        f"90% of strides within {spread[2]:.1f} / {spread[3]:.1f} deg of the median")
  print(f"  \"ankle_pitch\": ({', '.join(f'{v:.4f}' for v in ap)}),  # + = toe down, rad")
  print(f"  \"ankle_roll\": ({', '.join(f'{v:.4f}' for v in ar)}),  # + = outer edge up, rad")
if "left_hip_yaw_joint" in col:
  # left leg: roll about +x, yaw about +z, so + = leg out / toe out (LEG_DESIGN: roll +30 out / -25 in, yaw -30 in / +42 out)
  hr, hy = med[:, col["left_hip_roll_joint"]], med[:, col["left_hip_yaw_joint"]]
  wh = np.gradient(np.stack([hr, hy], 1), period / N, axis=0)
  print(f"#  hip roll {np.degrees(hr.min()):.1f}..{np.degrees(hr.max()):.1f} deg, yaw {np.degrees(hy.min()):.1f}.."
        f"{np.degrees(hy.max()):.1f} deg; peak speeds {np.abs(wh[:, 0]).max():.2f} / {np.abs(wh[:, 1]).max():.2f} rad/s; "
        f"90% of strides within {spread[col['left_hip_roll_joint']]:.1f} / {spread[col['left_hip_yaw_joint']]:.1f} deg of the median")
  print(f"  \"hip_roll\": ({', '.join(f'{v:.4f}' for v in hr)}),  # + = leg out, rad")
  print(f"  \"hip_yaw\": ({', '.join(f'{v:.4f}' for v in hy)}),  # + = toe out, rad")
print("}")
