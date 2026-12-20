"""Leg D in the sim against the bench's weighings (2026-12-15). Nothing moves; MuJoCo only.

  ./sim/run python scripts/leg_weight_check.py [--check]   (--check: fail if the weighed leg drifts from the bench:
                                                          knee or roll beyond 5%, the hip beyond 10%; ./check sim)

Each "level" number is the torque a joint needs to hold its load out level, what the bench tools fit from a slow sweep:
  knee   the shin + foot about the knee                runs 236 / 238: 2.12 / 2.19 N*m (M03)
  hip    the whole leg, straight, about the hip pitch    runs 230 / 238: 6.08 / 6.00 (M02)
  roll   the whole leg sideways about the roll axis      runs 229 / 238: 7.42 / 7.37 (M06)
  scale  the hip + leg D, fully wired, without the vise arm: 4.39 kg (the builder, 2026-12-12); that includes the
         bench stand (H8, H9, H10, the 6808: ~0.2 kg) and the leads' free ends, which the sim's leg doesn't carry
Inertia: the bench has no direct number; the hip ladder's fits (runs 198, 240) put the swinging leg (knee bent) at
~0.12-0.14 kg m^2 without the rotor.
"""

import sys

import mujoco
import numpy as np

from humanoid.v1.layout import VARIANTS
from humanoid.v1.mjcf import build_spec
from humanoid.v1.spec import ROBSTRIDE_01_MEASURED, v3_spec

G = 9.81
BENCH = {"knee": (2.12 + 2.19) / 2, "hip": (6.08 + 6.00) / 2, "roll": (7.42 + 7.37) / 2}
AXES = {"knee": ("left_shin", (0, 1, 0)), "hip": ("left_thigh", (0, 1, 0)), "roll": ("left_hip_roll_link", (1, 0, 0))}


def weigh(spec) -> dict:
  m = build_spec(spec).compile()
  d = mujoco.MjData(m)
  mujoco.mj_forward(m, d)
  out = {}
  for k, (body, axis) in AXES.items():
    i = m.body(body).id
    c = d.subtree_com[i] - d.xpos[i]
    a = np.array(axis, float)
    out[k] = m.body_subtreemass[i] * G * np.linalg.norm(c - a * (c @ a))
  out["leg_kg"] = m.body_subtreemass[m.body("left_hip_yaw_link").id] + spec.servo.mass  # + the yaw motor
  out["robot_kg"] = m.body_subtreemass[m.body("torso").id]
  d.qpos[m.joint("left_knee_joint").qposadr[0]] = 0.6  # the walk's knee, ~34 deg
  mujoco.mj_forward(m, d)
  full = np.zeros((m.nv, m.nv))
  mujoco.mj_fullM(m, d, full)
  for j in ("hip_pitch", "knee"):
    i = m.joint(f"left_{j}_joint").dofadr[0]
    out[f"J_{j}"] = full[i, i] - m.dof_armature[i]
  return out


LIMITS = {"knee": 0.05, "hip": 0.10, "roll": 0.05}  # the hip: the bench reads 8% under the CAD's sum (M02, see leg_mass.py)


def main() -> int:
  dh = v3_spec(VARIANTS["Dh"], servo=ROBSTRIDE_01_MEASURED)
  rows = [("Gait4-Dh (before)", weigh(dh)), ("Gait4-Dw (weighed)", weigh(v3_spec(VARIANTS["Dh"], servo=ROBSTRIDE_01_MEASURED, weighed=True)))]
  print(f"{'':20s} {'knee':>13s} {'hip':>13s} {'roll':>13s} {'leg+yaw motor':>14s} {'robot':>7s} {'J hip':>6s} {'J knee':>6s}")
  print(f"{'bench':20s} {BENCH['knee']:13.2f} {BENCH['hip']:13.2f} {BENCH['roll']:13.2f} {'4.39 - ~0.2':>14s} {'':>7s} {'~0.13':>6s}")
  for name, r in rows:
    cells = " ".join(f"{r[k]:6.2f} ({(r[k] / BENCH[k] - 1) * 100:+3.0f}%)" for k in ("knee", "hip", "roll"))
    print(f"{name:20s} {cells} {r['leg_kg']:11.2f} kg {r['robot_kg']:7.2f} {r['J_hip_pitch']:6.3f} {r['J_knee']:6.3f}")
  off = [k for k, lim in LIMITS.items() if abs(rows[1][1][k] / BENCH[k] - 1) > lim]
  print("weighed leg vs the bench:", "OFF (" + ", ".join(off) + ")" if off else "OK")
  return 1 if off and "--check" in sys.argv else 0


if __name__ == "__main__":
  sys.exit(main())
