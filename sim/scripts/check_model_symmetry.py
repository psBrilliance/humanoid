"""Check that the robot model is left/right mirror-symmetric.

Usage:
  ./sim/run python scripts/check_model_symmetry.py [TASK=Humanoid-V2-ROBSTRIDE01-Gait3]

Compares every left_* joint (range, armature, damping, friction), body (mass,
position and centre of mass mirrored in y) and site with its right_* twin, and
reports centre bodies that are off y=0. Run it after any change to the spec or
the model generator: a lopsided model makes symmetry training pointless.
Roll and yaw ranges are expected to be mirrored (right = [-hi, -lo]) because
both legs use the same joint axes. Foot collision pads are not paired by name
(pad 1 on the left mirrors pad 2 on the right), so geoms are not compared.
"""

import sys

import mujoco
import numpy as np

import mjlab.tasks  # noqa: F401  (populate registry)
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

task = sys.argv[1] if len(sys.argv) > 1 else "Humanoid-V2-ROBSTRIDE01-Gait3"
cfg = load_env_cfg(task, play=True)
cfg.scene.num_envs = 1
for ev in ("base_com", "foot_friction"):  # inspect the nominal, unrandomized model
  cfg.events.pop(ev, None)
env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
m = env.sim.mj_model
J, B, S = mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_SITE
SIGN = {"hip_yaw": -1, "hip_roll": -1, "hip_pitch": 1, "knee": 1, "ankle_pitch": 1, "ankle_roll": -1}
bad = 0

print("joints")
for j in range(m.njnt):
  n = mujoco.mj_id2name(m, J, j) or ""
  if "left_" not in n:
    continue
  r = mujoco.mj_name2id(m, J, n.replace("left_", "right_"))
  key = next(k for k in SIGN if k in n)
  lo, hi = m.jnt_range[j]
  exp = (lo, hi) if SIGN[key] > 0 else (-hi, -lo)
  ok = np.allclose(m.jnt_range[r], exp, atol=1e-6)
  dl, dr = m.jnt_dofadr[j], m.jnt_dofadr[r]
  for field in ("dof_armature", "dof_damping", "dof_frictionloss"):
    ok &= bool(np.isclose(getattr(m, field)[dl], getattr(m, field)[dr]))
  bad += not ok
  print(f"  {key:12s} left [{lo:+.2f},{hi:+.2f}]  right {np.round(m.jnt_range[r], 2)}  {'OK' if ok else '<<< MISMATCH'}")

print("bodies")
flip = np.array([1.0, -1.0, 1.0])
for b in range(m.nbody):
  n = mujoco.mj_id2name(m, B, b) or ""
  if "left_" not in n:
    continue
  r = mujoco.mj_name2id(m, B, n.replace("left_", "right_"))
  ok = (
    np.isclose(m.body_mass[b], m.body_mass[r])
    and np.allclose(m.body_pos[b] * flip, m.body_pos[r], atol=1e-6)
    and np.allclose(m.body_ipos[b] * flip, m.body_ipos[r], atol=1e-6)
  )
  bad += not ok
  print(f"  {n:28s} mass {m.body_mass[b]:.3f}/{m.body_mass[r]:.3f}  {'OK' if ok else '<<< MISMATCH'}")
for b in range(1, m.nbody):
  n = mujoco.mj_id2name(m, B, b) or ""
  if "left_" in n or "right_" in n:
    continue
  off = abs(m.body_pos[b][1]) > 1e-6 or abs(m.body_ipos[b][1]) > 1e-6
  bad += off
  print(f"  {n:28s} centre body, y {m.body_pos[b][1]:+.4f}  com y {m.body_ipos[b][1]:+.4f}  {'<<< OFF-CENTRE' if off else 'OK'}")

print("sites")
for s in range(m.nsite):
  n = mujoco.mj_id2name(m, S, s) or ""
  if "left_" not in n:
    continue
  r = mujoco.mj_name2id(m, S, n.replace("left_", "right_"))
  ok = np.allclose(m.site_pos[s] * flip, m.site_pos[r], atol=1e-6)
  bad += not ok
  print(f"  {n:28s} {'OK' if ok else '<<< MISMATCH'}")

env.close()
print(f"\n{'SYMMETRIC' if bad == 0 else f'{bad} MISMATCH(ES)'}")
sys.exit(1 if bad else 0)
