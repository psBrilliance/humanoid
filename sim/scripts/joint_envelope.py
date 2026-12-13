"""Joint ranges and speeds a trained policy actually uses (input for leg design).

Usage:
  ./sim/run python scripts/joint_envelope.py <TASK> <checkpoint.pt> [--push] [--save out.npz]

Drives 128 robots through a gamepad-like mix of commands (stand, walk forward
and back, sidestep, turn, walk-and-turn), and, with --push, through the
training environment's random shoves. Reports per joint (left leg, roll and yaw
mirrored onto the left side so both legs pool together): min / 1% / 99% / max
angle, the 99th-percentile speed, and the spec's joint limits. The mechanical
range a printed joint needs = what is used + a safety margin; range nobody uses
can be given up to make the leg more compact.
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
PUSH = "--push" in sys.argv
SAVE = Path(sys.argv[sys.argv.index("--save") + 1]) if "--save" in sys.argv else None
device = "cuda:0" if torch.cuda.is_available() else "cpu"

# (vx, vy, wz, steps): what a gamepad driver would ask for, capped at 0.45 m/s.
SCENARIOS = [
  (0.0, 0.0, 0.0, 150),
  (0.2, 0.0, 0.0, 250),
  (0.45, 0.0, 0.0, 250),
  (-0.2, 0.0, 0.0, 250),
  (0.0, 0.15, 0.0, 250),
  (0.0, -0.15, 0.0, 250),
  (0.0, 0.0, 1.0, 250),
  (0.0, 0.0, -1.0, 250),
  (0.3, 0.0, 0.8, 250),
  (0.3, 0.0, -0.8, 250),
  (0.45, 0.0, 0.0, 150),
  (0.0, 0.0, 0.0, 150),  # sudden stop from full speed
]
WARMUP = 50  # ignore the first steps after reset

env_cfg = load_env_cfg(task, play=not PUSH)  # the training env keeps its random shoves
env_cfg.scene.num_envs = 128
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
cmd = u.command_manager.get_term("twist")
robot = u.scene["robot"]
names = list(robot.joint_names)
lo_lim, hi_lim = (robot.data.joint_pos_limits[0, :, k].cpu().numpy() for k in (0, 1))

obs, _ = env.reset()
Q, W = [], []
step = 0
for vx, vy, wz, n in SCENARIOS:
  for _ in range(n):
    cmd.command[:, 0], cmd.command[:, 1], cmd.command[:, 2] = vx, vy, wz
    with torch.inference_mode():
      obs, _, _, _ = env.step(policy(obs))
    step += 1
    if step > WARMUP:
      Q.append(robot.data.joint_pos.clone().cpu())
      W.append(robot.data.joint_vel.clone().cpu())
env.close()

Q = torch.cat(Q).numpy()  # [samples, joints]
W = torch.cat(W).numpy()

JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
MIRROR = {"hip_yaw", "hip_roll", "ankle_roll"}  # right-leg sign flips onto the left
print(f"task {task}  ({'training env, random shoves' if PUSH else 'play env, no shoves'})")
print(f"{len(Q) // 128} steps x 128 robots; angles in degrees, left-leg convention")
print(f"{'joint':12s} {'min':>7s} {'1%':>7s} {'99%':>7s} {'max':>7s}   {'spec limits':>15s}  {'speed99 deg/s':>13s}")
for j in JOINTS:
  il, ir = names.index(f"left_{j}_joint"), names.index(f"right_{j}_joint")
  s = -1.0 if j in MIRROR else 1.0
  q = np.degrees(np.concatenate([Q[:, il], s * Q[:, ir]]))
  w = np.degrees(np.concatenate([np.abs(W[:, il]), np.abs(W[:, ir])]))
  lims = np.degrees([lo_lim[il], hi_lim[il]])
  print(f"{j:12s} {q.min():7.1f} {np.percentile(q, 1):7.1f} {np.percentile(q, 99):7.1f} {q.max():7.1f}"
        f"   [{lims[0]:6.1f},{lims[1]:6.1f}]  {np.percentile(w, 99):13.0f}")

if SAVE:
  # Both legs together, every 5th step, in degrees, sim sign convention, for the
  # CAD layout's left-vs-right check (cad leg/layout.py).
  cols = [names.index(f"{side}_{j}_joint") for side in ("left", "right") for j in JOINTS]
  np.savez_compressed(SAVE, q=np.degrees(Q[::5][:, cols]).astype(np.float32), joints=np.array(JOINTS))
  print(f"saved {len(Q[::5])} poses to {SAVE}")
