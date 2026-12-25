"""How hard a leash can pull the walking robot before it falls: walks compared under the same pulls.

The leash in one hand (tasks/leash.py: the left hand here; the right mirrors it), on the weighed robot (Dw), grippy
soles (foot friction 0.8, rubber or soft TPU), no other pushes. Two tests, each robot pulled from one direction
relative to where it faces (0 = from ahead, +90 = from the hand's side, -90 = from the other side, 180 = from
behind), standing still or walking forward at 0.4 m/s:

  steady: the pull rises 5 N/s from zero (after 2 s of walking) until the robot falls, or 100 N. The pull it fell at.
  lunge:  the dog lunges: from slack to F at once, for 0.3 s. Share of robots still up 2 s later, for each F.

  ./sim/run python scripts/leash_test.py NAME=CHECKPOINT.pt [NAME=CHECKPOINT.pt ...]
      -> data/leash/leash_test.{json,md} (adds to / replaces the named walks already there)
"""

import argparse
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch

from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
import mjlab.tasks  # noqa: F401

TASK = "Humanoid-V3-RS01-Leash-Dw"
SIM = Path(__file__).resolve().parents[1]
OUT = SIM / "data" / "leash"
DIRS = (0, 45, 90, 135, 180, -90, -45)  # deg, relative to the robot's heading; + = toward the hand's side
CMDS = {"standing": 0.0, "walking 0.4 m/s": 0.4}
RAMP, F_TOP, WARM = 5.0, 100.0, 2.0  # N/s, N, s
LUNGES = (15, 20, 30, 40, 60, 80)  # N
LUNGE_S, AFTER_S = 0.3, 2.0
ELEV = math.radians(5.0)
FOOT_MU = 0.8
REPS_STEADY, REPS_LUNGE = 12, 8


def make(n: int):
  cfg = load_env_cfg(TASK, play=True)
  cfg.scene.num_envs = n
  tw = cfg.commands["twist"]
  tw.rel_heading_envs = 0.0
  tw.rel_standing_envs = 0.0
  cfg.events["foot_friction"].params["ranges"] = (FOOT_MU, FOOT_MU)
  agent = load_rl_cfg(TASK)
  env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=DEVICE), clip_actions=agent.clip_actions)
  return env, agent


def policy_for(env, agent, ckpt: Path):
  runner = (load_runner_cls(TASK) or MjlabOnPolicyRunner)(env, asdict(agent), device=DEVICE)
  runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=DEVICE)
  return runner.get_inference_policy(device=DEVICE)


def run(env, policy, cond: list[tuple], force_at, seconds: float) -> dict:
  """cond[i] = (command speed, direction deg) per robot; force_at(t, i_tensor) -> pull magnitude (N). Returns per
  robot: fell (bool), the pull when it fell, its displacement along the pull (m) by the end."""
  u = env.unwrapped
  term = u.event_manager.get_term_cfg("leash").func
  term.set_scripted(True)
  term.side[:] = 1.0  # the left hand
  robot = u.scene["robot"]
  cmd = u.command_manager.get_term("twist")
  n = u.num_envs
  speed = torch.tensor([c[0] for c in cond], device=DEVICE)
  rel = torch.deg2rad(torch.tensor([float(c[1]) for c in cond], device=DEVICE))
  obs, _ = env.reset()
  yaw = robot.data.heading_w + rel
  d = torch.stack([math.cos(ELEV) * torch.cos(yaw), math.cos(ELEV) * torch.sin(yaw),
                   torch.full_like(yaw, math.sin(ELEV))], dim=-1)
  p0 = robot.data.root_link_pos_w.clone()
  fell = torch.zeros(n, dtype=torch.bool, device=DEVICE)
  f_fell = torch.full((n,), float("nan"), device=DEVICE)
  moved = torch.zeros(n, device=DEVICE)
  v_free, n_free = torch.zeros(n, device=DEVICE), 0  # forward speed before any pull (0.5 s on, to the warm-up's end)
  dt = u.step_dt
  for k in range(int(round(seconds / dt))):
    t = k * dt
    f = force_at(t)
    term.force_w = torch.where(fell[:, None], 0.0, f[:, None] * d)
    cmd.command[:, 0] = speed
    cmd.command[:, 1:] = 0.0
    with torch.inference_mode():
      a = policy(obs)
    obs, _, dones, extras = env.step(a)
    timeouts = extras.get("time_outs", torch.zeros_like(dones)).bool()
    new = dones.bool() & ~timeouts & ~fell
    f_fell = torch.where(new, f, f_fell)
    moved = torch.where(fell, moved, ((robot.data.root_link_pos_w - p0)[:, :2] * d[:, :2]).sum(-1))
    fell |= new
    if 0.5 <= t < WARM:
      v_free += robot.data.root_link_lin_vel_b[:, 0]
      n_free += 1
  return {"fell": fell.cpu().numpy(), "f_fell": f_fell.cpu().numpy(), "moved": moved.cpu().numpy(),
          "v_free": (v_free / max(n_free, 1)).cpu().numpy()}


def test_policy(name: str, ckpt: Path) -> dict:
  conds = [(v, a) for v in CMDS.values() for a in DIRS]
  # Steady pull.
  cond = [c for c in conds for _ in range(REPS_STEADY)]
  env, agent = make(len(cond))
  policy = policy_for(env, agent, ckpt)
  ramp = lambda t: torch.full((len(cond),), max(0.0, min(F_TOP, RAMP * (t - WARM))), device=DEVICE)  # noqa: E731
  r = run(env, policy, cond, ramp, WARM + F_TOP / RAMP + 1.0)
  env.close()
  walking = [j for j, cc in enumerate(cond) if cc[0] > 0]
  free_walk = float(np.mean(r["v_free"][walking]))
  steady = {}
  for c in conds:
    i = [j for j, cc in enumerate(cond) if cc == c]
    f = np.where(r["fell"][i], r["f_fell"][i], F_TOP)
    steady[f"{_cmd_name(c[0])}|{c[1]}"] = {"median_N": float(np.median(f)), "worst_N": float(np.min(f)),
                                            "never_fell": int((~r["fell"][i]).sum()), "of": len(i)}
  # Lunges.
  cond = [(v, a, F) for v in CMDS.values() for a in DIRS for F in LUNGES for _ in range(REPS_LUNGE)]
  env, agent = make(len(cond))
  policy = policy_for(env, agent, ckpt)
  F = torch.tensor([c[2] for c in cond], dtype=torch.float32, device=DEVICE)
  lunge = lambda t: torch.where(torch.tensor(WARM <= t < WARM + LUNGE_S, device=DEVICE), F, 0.0)  # noqa: E731
  r = run(env, policy, [c[:2] for c in cond], lunge, WARM + LUNGE_S + AFTER_S)
  env.close()
  lunges = {}
  for v in CMDS.values():
    for a in DIRS:
      row = {}
      for Fv in LUNGES:
        i = [j for j, cc in enumerate(cond) if cc == (v, a, Fv)]
        row[str(Fv)] = float((~r["fell"][i]).mean())
      lunges[f"{_cmd_name(v)}|{a}"] = row
  return {"name": name, "checkpoint": str(ckpt), "free_walk_mps": free_walk, "steady": steady, "lunge": lunges}


def _cmd_name(v: float) -> str:
  return next(k for k, x in CMDS.items() if x == v)


def write_md(results: dict) -> None:
  names = list(results)
  L = ["# Leash pulls: how hard before the robot falls", "",
       "Generated by `./sim/run python scripts/leash_test.py` (never edit by hand). The weighed robot (8.6 kg, "
       f"Humanoid-V3-RS01-Leash-Dw's play setup), foot friction {FOOT_MU} (rubber or soft TPU soles), the leash in "
       "the left hand at ~0.44 m, 5 deg above horizontal. Directions are relative to where the robot faces: 0 = the "
       "dog ahead, +90 = to the hand's side, -90 = to the other side, 180 = behind. No arms yet: the pull acts on the "
       "torso where the hand would be.", "",
       "**Still a walk?** Speed with no pull yet, asked to walk at 0.4 m/s (a walk that has learned to stamp on the "
       "spot can't fall far, so check this first):", "",
       "| Walk | Walks at |", "|---|---|"]
  L += [f"| {nm} | {results[nm]['free_walk_mps']:.2f} m/s |" if "free_walk_mps" in results[nm]
        else f"| {nm} | (not measured) |" for nm in names]
  L += ["",
       f"**Steady pull** rising {RAMP:.0f} N/s until the robot falls (median of {REPS_STEADY} robots; worst in "
       f"brackets; {F_TOP:.0f} = never fell).", ""]
  for cmd in CMDS:
    L += [f"### {cmd}", "", "| Walk | " + " | ".join(f"{a} deg" for a in DIRS) + " |",
          "|---|" + "---|" * len(DIRS)]
    for nm in names:
      st = results[nm]["steady"]
      L.append(f"| {nm} | " + " | ".join(
        f"{st[f'{cmd}|{a}']['median_N']:.0f} ({st[f'{cmd}|{a}']['worst_N']:.0f})" for a in DIRS) + " |")
    L.append("")
  L += [f"**Lunge**: slack to F at once for {LUNGE_S} s; share of {REPS_LUNGE} robots still up {AFTER_S:.0f} s "
        "later, worst direction (and the direction).", ""]
  for cmd in CMDS:
    L += [f"### {cmd}", "", "| Walk | " + " | ".join(f"{F} N" for F in LUNGES) + " |", "|---|" + "---|" * len(LUNGES)]
    for nm in names:
      lu = results[nm]["lunge"]
      cells = []
      for F in LUNGES:
        worst = min(DIRS, key=lambda a: lu[f"{cmd}|{a}"][str(F)])
        cells.append(f"{100 * lu[f'{cmd}|{worst}'][str(F)]:.0f}% ({worst})")
      L.append(f"| {nm} | " + " | ".join(cells) + " |")
    L.append("")
  (OUT / "leash_test.md").write_text("\n".join(L) + "\n")


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("walks", nargs="+", help="NAME=checkpoint.pt")
  args = ap.parse_args()
  OUT.mkdir(parents=True, exist_ok=True)
  jp = OUT / "leash_test.json"
  results = json.loads(jp.read_text()) if jp.exists() else {}
  for w in args.walks:
    name, path = w.split("=", 1)
    print(f"testing {name} ({path})", flush=True)
    results[name] = test_policy(name, Path(path))
    jp.write_text(json.dumps(results, indent=1))
    write_md(results)
  print(f"wrote {OUT}/leash_test.md, .json")
  return 0


DEVICE = "cuda:0" if torch.cuda.is_available() else "cpu"

if __name__ == "__main__":
  sys.exit(main())
