"""Measure step quality of a trained policy: foot lift, cadence, step length.

Usage:
  ./sim/run python scripts/gait_metrics.py <TASK> <checkpoint.pt> [cmd_x=0.4]

Drives 64 robots straight ahead at cmd_x and reports, per completed swing:
peak foot height and swing duration, plus cadence (steps/s for both feet),
step length (speed / cadence), and the share of time with both feet down
(double support) or both up (flight -- ~0 for a walk).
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
CMD_X = float(sys.argv[3]) if len(sys.argv) > 3 else 0.4
N_STEPS, WARMUP = 600, 100
device = "cuda:0" if torch.cuda.is_available() else "cpu"

env_cfg = load_env_cfg(task, play=True)
env_cfg.scene.num_envs = 64
# Drive every robot straight at the commanded speed: play mode otherwise parks
# 10% of robots on "stand" and steers 30% toward random headings every step.
_tw = env_cfg.commands["twist"]
_tw.rel_heading_envs = 0.0; _tw.rel_standing_envs = 0.0
agent_cfg = load_rl_cfg(task)
env = ManagerBasedRlEnv(cfg=env_cfg, device=device, render_mode=None)
env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
runner = (load_runner_cls(task) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device=device)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
policy = runner.get_inference_policy(device=device)

u = env.unwrapped
if "leash" in u.event_manager.active_terms.get("step", []):  # a leash task (a walk that reads the leash sensor needs
  u.event_manager.get_term_cfg("leash").func.set_scripted(True)  # its own task): hold the dog still, no pull
cmd = u.command_manager.get_term("twist")
contact = u.scene["feet_ground_contact"]
height = u.scene["foot_height_scan"]
robot = u.scene["robot"]
foot_ids, _ = robot.find_sites(("left_foot", "right_foot"), preserve_order=True)
dt = u.step_dt

obs, _ = env.reset()
H, C, V, P, G = [], [], [], [], []
for i in range(N_STEPS):
  cmd.command[:, 0] = CMD_X
  cmd.command[:, 1] = 0.0
  cmd.command[:, 2] = 0.0
  with torch.inference_mode():
    a = policy(obs)
  obs, _, _, _ = env.step(a)
  if i >= WARMUP:
    H.append(height.data.heights.clone().cpu())
    C.append((contact.data.found > 0).clone().cpu())
    V.append(robot.data.root_link_lin_vel_b[:, 0].clone().cpu())
    P.append(robot.data.site_pos_w[:, foot_ids, :2].clone().cpu())
    G.append(robot.data.projected_gravity_b[:, :2].clone().cpu())
env.close()

H = torch.stack(H).numpy()  # [T, B, 2] foot height above ground, m
C = torch.stack(C).numpy()  # [T, B, 2] foot in contact
V = torch.stack(V).numpy()  # [T, B] forward speed, m/s
P = torch.stack(P).numpy()  # [T, B, 2, 2] foot xy position, world, m
G = torch.stack(G).numpy()  # [T, B, 2] gravity in torso frame (x: + = leaning forward)
T, B, F = H.shape

peaks, durations, travels, feet = [], [], [], []
for b in range(B):
  for f in range(F):
    c, h = C[:, b, f], H[:, b, f]
    t = 0
    while t < T:
      if c[t]:
        t += 1
        continue
      s = t
      while t < T and not c[t]:
        t += 1
      if s > 0 and t < T:  # only swings that both start and end in the window
        peaks.append(h[s:t].max())
        durations.append((t - s) * dt)
        # horizontal foot travel from last ground contact to touchdown
        travels.append(float(np.linalg.norm(P[t, b, f] - P[s - 1, b, f])))
        feet.append(f)

peaks, durations, travels, feet = map(np.array, (peaks, durations, travels, feet))
real = travels >= 0.01  # a swing that moved the foot >= 1 cm is a step; less is a bounce

touchdowns = int(np.sum(~C[:-1] & C[1:]))
cadence = touchdowns / (B * T * dt)  # steps per second, both feet
speed = float(V.mean())
peaks_mm = peaks * 1000 if peaks.size else np.array([0.0])

print(f"task {task}  @ {CMD_X} m/s commanded")
print(f"  achieved speed:   {speed:.3f} m/s")
print(f"  cadence:          {cadence:.2f} steps/s")
print(f"  step length:      {speed / cadence * 100 if cadence else float('nan'):.1f} cm")
print(f"  foot lift (peak): median {np.median(peaks_mm):.1f} mm, mean {peaks_mm.mean():.1f} mm, "
      f"10-90% {np.percentile(peaks_mm, 10):.1f}-{np.percentile(peaks_mm, 90):.1f} mm  (n={len(peaks)})")
print(f"  swing duration:   median {np.median(durations) * 1000 if durations.size else 0:.0f} ms")
print(f"  both feet down:   {C.all(axis=2).mean() * 100:.0f}% of time")
print(f"  both feet up:     {(~C).all(axis=2).mean() * 100:.0f}% of time")
pitch = np.degrees(np.arcsin(np.clip(G[..., 0], -1, 1)))
roll = np.degrees(np.arcsin(np.clip(G[..., 1], -1, 1)))
print(f"  torso pitch:      mean {pitch.mean():+.1f} deg (+ = leaning forward), sway +/-{pitch.std():.1f}")
print(f"  torso roll:       mean {roll.mean():+.1f} deg, sway +/-{roll.std():.1f}")
print(f"  -- by foot travel (real step = foot moved >= 1 cm; else bounce) --")
print(f"  bounces:          {(~real).mean() * 100:.0f}% of air phases")
if real.any():
  r_cad = real.sum() / (B * T * dt)
  stride = np.median(travels[real])
  print(f"  real cadence:     {r_cad:.2f} steps/s")
  print(f"  stride (foot travel per real swing): median {stride * 100:.1f} cm, "
        f"10-90% {np.percentile(travels[real], 10) * 100:.1f}-{np.percentile(travels[real], 90) * 100:.1f} cm"
        f"  -> step length ~{stride * 50:.1f} cm")
  print(f"  real-step lift:   median {np.median(peaks[real]) * 1000:.1f} mm, "
        f"10-90% {np.percentile(peaks[real], 10) * 1000:.1f}-{np.percentile(peaks[real], 90) * 1000:.1f} mm")
  print(f"  real-step swing:  median {np.median(durations[real]) * 1000:.0f} ms")
  print("  -- left vs right (real steps) --")
  per = {}
  for f, side in ((0, "left "), (1, "right")):
    sel = real & (feet == f)
    if sel.any():
      per[f] = (np.median(travels[sel]), np.median(peaks[sel]), np.median(durations[sel]))
      print(f"  {side}: stride {per[f][0] * 100:.1f} cm  lift {per[f][1] * 1000:.1f} mm  swing {per[f][2] * 1000:.0f} ms  (n={sel.sum()})")
  if len(per) == 2:
    ratio = lambda i: min(per[0][i], per[1][i]) / max(per[0][i], per[1][i]) * 100
    print(f"  evenness (shorter/longer): stride {ratio(0):.0f}%  lift {ratio(1):.0f}%  swing {ratio(2):.0f}%")
