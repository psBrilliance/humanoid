"""Record what the ankles actually do in a trained walk: angle, speed and motor torque for
ankle pitch and ankle roll, both legs, every control step. Input for sizing the push-rod
ankle (cad/src/humanoid_cad/leg/pushrod.py): with two motors sharing the ankle
through rods, each motor's torque is a mix of these two, so we need them together in time.

Usage:
  ./sim/run python scripts/ankle_loads.py <TASK> <checkpoint.pt> [--push] --save out.npz

Same gamepad-like command mix as scripts/joint_envelope.py (stand, forward to 0.45 m/s,
back, sidestep, turns, sudden stop); --push uses the training env's random shoves.
Saved arrays (float32, left-leg sign convention, right leg mirrored): pitch, roll [rad],
pitch_vel, roll_vel [rad/s], pitch_tau, roll_tau [N*m], each [steps, robots, 2 legs]; dt [s].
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
SAVE = Path(sys.argv[sys.argv.index("--save") + 1])
device = "cuda:0" if torch.cuda.is_available() else "cpu"

SCENARIOS = [  # (vx, vy, wz, steps), as joint_envelope.py
  (0.0, 0.0, 0.0, 150), (0.2, 0.0, 0.0, 250), (0.45, 0.0, 0.0, 250), (-0.2, 0.0, 0.0, 250),
  (0.0, 0.15, 0.0, 250), (0.0, -0.15, 0.0, 250), (0.0, 0.0, 1.0, 250), (0.0, 0.0, -1.0, 250),
  (0.3, 0.0, 0.8, 250), (0.3, 0.0, -0.8, 250), (0.45, 0.0, 0.0, 150), (0.0, 0.0, 0.0, 150),
]
WARMUP = 50

env_cfg = load_env_cfg(task, play=not PUSH)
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
cols = {(side, j): names.index(f"{side}_ankle_{j}_joint") for side in ("left", "right") for j in ("pitch", "roll")}
# actuator_force is in ACTUATOR order, which is not joint order when the joints use several actuator groups
# (leg D: hips + knees first, then the ankles). Map each joint to its own actuator (2026-11-30 fix: the leg D
# files recorded before this held the right hip yaw / roll and the left ankle roll in place of the ankles).
_act = list(robot.actuator_names)
act_cols = {k: _act.index(names[c]) for k, c in cols.items()}
assert robot.data.actuator_force.shape[1] == len(names), "actuators don't map 1:1 onto joints"

rec = {k: [] for k in ("pitch", "roll", "pitch_vel", "roll_vel", "pitch_tau", "roll_tau")}
obs, _ = env.reset()
step = 0
for vx, vy, wz, n in SCENARIOS:
  for _ in range(n):
    cmd.command[:, 0], cmd.command[:, 1], cmd.command[:, 2] = vx, vy, wz
    with torch.inference_mode():
      obs, _, _, _ = env.step(policy(obs))
    step += 1
    if step <= WARMUP:
      continue
    q, w, t = (x.clone().cpu().numpy() for x in (robot.data.joint_pos, robot.data.joint_vel, robot.data.actuator_force))
    for j in ("pitch", "roll"):
      s = -1.0 if j == "roll" else 1.0  # right-leg roll mirrors onto the left
      L, R = cols[("left", j)], cols[("right", j)]
      rec[j].append(np.stack([q[:, L], s * q[:, R]], axis=-1))
      rec[f"{j}_vel"].append(np.stack([w[:, L], s * w[:, R]], axis=-1))
      aL, aR = act_cols[("left", j)], act_cols[("right", j)]
      rec[f"{j}_tau"].append(np.stack([t[:, aL], s * t[:, aR]], axis=-1))
env.close()

out = {k: np.stack(v).astype(np.float32) for k, v in rec.items()}
out["dt"] = np.float32(u.step_dt)
SAVE.parent.mkdir(parents=True, exist_ok=True)
np.savez_compressed(SAVE, **out)
T = np.abs(out["pitch_tau"]), np.abs(out["roll_tau"])
print(f"task {task} ({'shoves' if PUSH else 'no shoves'}): {out['pitch'].shape[0]} steps x 128 robots x 2 legs, dt {out['dt']:.3f} s")
for name, a in zip(("ankle pitch", "ankle roll"), T):
  print(f"  {name}: peak {a.max():.2f} N*m, 99.9% {np.percentile(a, 99.9):.2f}, RMS {np.sqrt((a ** 2).mean()):.2f}")
print(f"saved {SAVE}")
