"""Quick-hit test: how hard a shove can the walk take, and what do the ankle rods see?

  ./sim/run python scripts/hit_test.py <TASK> <checkpoint.pt> --save-dir data/hits_<name> [--forces 200,400,...] [--durs 0.02,0.1]

For each (force, duration): 128 robots walk forward at 0.4 m/s for 2 s, then each gets ONE horizontal push of that
force (newtons, at the torso's centre of mass, a random direction per robot) held for that long: 0.02 s is a
punch-like hit, 0.1 s a shove. Then 1.5 s to recover. Reports the share of robots that fell (the env's fall
termination) and saves the ankle angles / speeds / torques from the hit until each robot fell or the window ended,
in ankle_loads.py's format, for the push-rod analysis (logs/console/pushrod_motors.py, CAD env).

Made 2026-12-03 (the builder: "update the sim for 1000 N shoves"): the training shoves are velocity kicks (+-0.25 m/s, about
a 15-20 N one-hand push for 0.1 s); this measures real forces before any retraining.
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

import humanoid.tasks  # noqa: F401

task, ckpt = sys.argv[1], Path(sys.argv[2])
SAVE = Path(sys.argv[sys.argv.index("--save-dir") + 1])
FORCES = [float(f) for f in (sys.argv[sys.argv.index("--forces") + 1] if "--forces" in sys.argv else "25,50,100,150,200,300,500,1000").split(",")]
DURS = [float(d) for d in (sys.argv[sys.argv.index("--durs") + 1] if "--durs" in sys.argv else "0.02,0.1").split(",")]
N, WALK_S, AFTER_S = 128, 2.0, 1.5
device = "cuda:0" if torch.cuda.is_available() else "cpu"

env_cfg = load_env_cfg(task, play=True)  # no random velocity kicks
env_cfg.scene.num_envs = N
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
torso = robot.find_bodies("torso")[0]
names = list(robot.joint_names)
cols = {(side, j): names.index(f"{side}_ankle_{j}_joint") for side in ("left", "right") for j in ("pitch", "roll")}
_act = list(robot.actuator_names)
act_cols = {k: _act.index(names[c]) for k, c in cols.items()}
dt = u.step_dt
SAVE.mkdir(parents=True, exist_ok=True)
print(f"task {task}, {N} robots, policy step {dt * 1000:.0f} ms; forces {FORCES} N, durations {DURS} s")
print(f"{'force N':>8} {'dur ms':>7} {'impulse N*s':>12} {'fell %':>7}")
gen = torch.Generator(device=device).manual_seed(0)
_inf = torch.inference_mode()  # everything (resets included) in inference mode: the env's buffers become inference tensors
_inf.__enter__()
for dur in DURS:
  for F in FORCES:
    obs, _ = env.reset()
    zero = torch.zeros(N, 1, 3, device=device)
    rec = {k: [] for k in ("pitch", "roll", "pitch_vel", "roll_vel", "pitch_tau", "roll_tau")}
    alive = torch.ones(N, dtype=torch.bool, device=device)
    fell = torch.zeros(N, dtype=torch.bool, device=device)
    ang = torch.rand(N, generator=gen, device=device) * 2 * torch.pi
    force = torch.stack([F * torch.cos(ang), F * torch.sin(ang), torch.zeros_like(ang)], dim=-1).unsqueeze(1)
    hit_steps = max(1, round(dur / dt))
    total = int(WALK_S / dt) + int(AFTER_S / dt)
    for i in range(total):
      cmd.command[:, 0], cmd.command[:, 1], cmd.command[:, 2] = 0.4, 0.0, 0.0
      k = i - int(WALK_S / dt)
      if k == 0:
        robot.write_external_wrench_to_sim(force, zero, body_ids=torso)
      elif k == hit_steps:
        robot.write_external_wrench_to_sim(torch.zeros_like(force), zero, body_ids=torso)
      obs, _, dones, _ = env.step(policy(obs))
      if k < 0:
        if dones.any():  # fell (or reset) before the hit: leave it out of this level
          alive &= ~dones.bool()
        continue
      q, w, t = (x.clone() for x in (robot.data.joint_pos, robot.data.joint_vel, robot.data.actuator_force))
      a = alive.float()
      for j in ("pitch", "roll"):
        s = -1.0 if j == "roll" else 1.0
        L, R = cols[("left", j)], cols[("right", j)]
        aL, aR = act_cols[("left", j)], act_cols[("right", j)]
        rec[j].append((torch.stack([q[:, L], s * q[:, R]], -1) * a[:, None]).cpu().numpy())
        rec[f"{j}_vel"].append((torch.stack([w[:, L], s * w[:, R]], -1) * a[:, None]).cpu().numpy())
        rec[f"{j}_tau"].append((torch.stack([t[:, aL], s * t[:, aR]], -1) * a[:, None]).cpu().numpy())
      d = dones.bool() & alive
      fell |= d
      alive &= ~dones.bool()
    counted = int((fell | alive).sum())
    pct = 100.0 * float(fell.sum()) / max(counted, 1)
    print(f"{F:8.0f} {dur * 1000:7.0f} {F * hit_steps * dt:12.2f} {pct:7.1f}")
    out = {k: np.stack(v).astype(np.float32) for k, v in rec.items()}
    out["dt"] = np.float32(dt)
    out["fell_pct"] = np.float32(pct)
    np.savez_compressed(SAVE / f"hit_{int(F)}N_{int(round(dur * 1000))}ms.npz", **out)
env.close()
print(f"saved {SAVE}")
