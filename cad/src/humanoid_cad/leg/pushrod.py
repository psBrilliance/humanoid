"""Push-rod ankle sizing (the builder, 2026-11-29: motor health first). Both ankle motors sit on the shin
and drive the foot through two rods around a cross (U) joint at the ankle centre A. Numpy only.

Geometry (leg frame at A: x forward, y outboard (left leg), z up; the foot turns R_y(pitch) then
R_x(roll), the simulator's chain, so pitch < 0 = toe up):
  - foot attachment points P_i = (-r_f, +-d, z_f) in the foot frame: behind the ankle, either side
    (the rods work like Achilles tendons);
  - motor i: axis along y, centre C_i = (-r_f + r_c*cos(a0), +-d, h - r_c*sin(a0)) in the shin, so at
    the pose `mid` its crank tip sits straight above P_i (rods vertical) with the crank at angle a0
    from horizontal, pointing back; crank radius r_c; rod length h.
Pitch: both rods move together, lever r_f against r_c (leverage k = r_f / r_c); roll: opposite,
lever d. Each motor's torque comes from virtual work: tau_joints = J^T tau_motors, J = d(alpha)/d(q).

  ./cad/run python -m humanoid_cad.leg.pushrod [../sim/data/ankle_loads_gait4C.npz ...]
"""

from __future__ import annotations

import itertools
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

RS01_PEAK, RS01_CONT, RS01_NOLOAD = 17.0, 6.0, 33.0  # N*m, N*m, rad/s
STOPS = ((-35.0, 20.0), (-15.0, 15.0))  # pitch, roll hard stops (deg): the CAD range (roll +-15 since 2026-11-30: at +-20 the
# heel posts swung into the shin with the roll axis 22 below A); the walks use pitch -29..+4, roll -10..+14 at most
from humanoid_cad.paths import SIM_DATA


@dataclass(frozen=True)
class Rods:
  # Chosen 2026-11-29 from the sweep on the Gait4-C walk (with shoves): busiest motor's peak 8.5 N*m instead of 17
  # (direct drive saturates), RMS 1.42 instead of 2.31 (~60% less heat), rod force <= ~250 N, lever arm >= 0.61
  # of the crank over the whole stop box. More leverage (1.4+) cuts heat a bit more but the levers near toggle.
  r_c: float = 35.0  # crank radius (mm)
  r_f: float = 43.75  # foot lever behind the ankle (mm): leverage 1.25
  d: float = 30.0  # half spacing of the rods (mm)
  z_f: float = 0.0  # attachment height on the foot vs the ankle centre (mm)
  h: float = 110.0  # rod length (mm): crank tips this far above the foot points at `mid`
  mid: tuple = (math.radians(-7.5), 0.0)  # pose where the rods hang vertical and the cranks point back level
  a0: float = 0.0  # crank angle from horizontal at `mid` (rad)
  roll_drop: float = 0.0  # the roll axis this far below the pitch axis (mm; 0 = a cross, axes meeting at A)

  def foot_points(self, pitch, roll):
    """P_i in the shin frame for arrays of pitch, roll; shape [..., 2 rods, 3]."""
    p = np.stack([np.array([-self.r_f, s * self.d, self.z_f]) for s in (1, -1)])  # [2, 3]
    cp, sp, cr, sr = np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    x, y, z = p[:, 0], p[:, 1], p[:, 2] + self.roll_drop
    # R_y(pitch) @ (R_x(roll) @ (p - o) + o), o = (0, 0, -roll_drop): roll about the (lower) roll axis first
    y1 = cr[..., None] * y - sr[..., None] * z
    z1 = sr[..., None] * y + cr[..., None] * z - self.roll_drop
    x2 = cp[..., None] * x + sp[..., None] * z1
    z2 = -sp[..., None] * x + cp[..., None] * z1
    return np.stack([x2, y1, z2], axis=-1)

  def centres(self) -> np.ndarray:
    P = self.foot_points(np.array(self.mid[0]), np.array(self.mid[1]))  # [2, 3]
    tip = P + np.array([0.0, 0.0, self.h])
    return tip - self.r_c * np.array([-math.cos(self.a0), 0.0, math.sin(self.a0)])  # crank points back (-x)

  def crank(self, pitch, roll):
    """(alpha [..., 2] crank angles, arm [..., 2] lever arm of each rod about its motor axis / r_c).
    alpha is measured like a0 (0 = pointing back, + = tip up). NaN where the rod can't reach."""
    P = self.foot_points(pitch, roll)
    C = self.centres()
    dx, dy, dz = C[:, 0] - P[..., 0], C[:, 1] - P[..., 1], C[:, 2] - P[..., 2]
    # tip = C + r_c * (-cos a, 0, sin a); |tip - P| = h  ->  -dx cos a + dz sin a = c
    c = (self.h ** 2 - dx ** 2 - dy ** 2 - dz ** 2 - self.r_c ** 2) / (2 * self.r_c)
    R = np.hypot(dx, dz)
    phi = np.arctan2(dz, -dx)
    with np.errstate(invalid="ignore"):
      a = phi - np.arccos(c / R)  # the branch with the rod below the crank tip
    tip = C + self.r_c * np.stack([-np.cos(a), np.zeros_like(a), np.sin(a)], axis=-1)
    u = (tip - P) / self.h  # rod direction (unit)
    t = np.stack([np.sin(a), np.zeros_like(a), np.cos(a)], axis=-1)  # crank tip's direction of motion per +alpha
    arm = np.abs(np.sum(t * u, axis=-1))  # fraction of the rod force that turns the crank
    return a, arm

  def jacobian(self, pitch, roll, e=1e-5):
    """J [..., 2 motors, 2 joints] = d(alpha)/d(pitch, roll)."""
    ap, _ = self.crank(pitch + e, roll)
    am, _ = self.crank(pitch - e, roll)
    rp, _ = self.crank(pitch, roll + e)
    rm, _ = self.crank(pitch, roll - e)
    return np.stack([(ap - am) / (2 * e), (rp - rm) / (2 * e)], axis=-1)


def rod_end_tilt(rods: Rods, pitch, roll):
  """How far each rod end must tilt (deg; angle between the rod and the plane square to its bolt), as
  (crank end, foot end) [..., 2]. Crank end: bolt along the motor axis (y). Foot end: bolt along the foot's
  y axis, which turns with the foot. Standard rod ends allow ~12-18 deg, DIN 71802 angle joints 15 (18
  without the clip). Result 2026-11-29: crank end <= 1 deg; foot end ~9 deg walking, 19 with shoves, 21 at
  the stop corners -> each foot end gets a printed yoke pivoting about the foot's x axis (through the
  ball's centre), which takes the roll tilt off the rod end."""
  Pf = rods.foot_points(pitch, roll)
  a, _ = rods.crank(pitch, roll)
  tip = rods.centres() + rods.r_c * np.stack([-np.cos(a), np.zeros_like(a), np.sin(a)], axis=-1)
  u = (tip - Pf) / np.linalg.norm(tip - Pf, axis=-1, keepdims=True)
  crank = np.degrees(np.arcsin(np.abs(u[..., 1])))
  cp, sp, cr, sr = np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
  axis = np.stack([sp * sr, cr, cp * sr], axis=-1)[..., None, :]  # R_y(pitch) R_x(roll) (0, 1, 0)
  foot = np.degrees(np.arcsin(np.abs(np.sum(u * axis, axis=-1))))
  return crank, foot


def motor_loads(rods: Rods, d: dict) -> dict:
  """Per motor torque [N*m] and speed [rad/s], rod force [N], for every recorded sample."""
  q = np.stack([d["pitch"], d["roll"]], axis=-1).reshape(-1, 2).astype(float)
  tau = np.stack([d["pitch_tau"], d["roll_tau"]], axis=-1).reshape(-1, 2).astype(float)
  w = np.stack([d["pitch_vel"], d["roll_vel"]], axis=-1).reshape(-1, 2).astype(float)
  J = rods.jacobian(q[:, 0], q[:, 1])
  tm = np.linalg.solve(np.transpose(J, (0, 2, 1)), tau[..., None])[..., 0]  # J^T tau_m = tau_q
  wm = (J @ w[..., None])[..., 0]
  _, arm = rods.crank(q[:, 0], q[:, 1])
  force = np.abs(tm) / (rods.r_c / 1000.0 * arm)
  return {"tau": tm, "w": wm, "force": force, "arm": arm}


def range_check(rods: Rods, n: int = 41) -> dict:
  """Over the whole stop box: reachable everywhere, worst lever arm, crank swing."""
  P, Rr = np.meshgrid(np.radians(np.linspace(*STOPS[0], n)), np.radians(np.linspace(*STOPS[1], n)))
  a, arm = rods.crank(P, Rr)
  return {"reachable": bool(np.isfinite(a).all()), "worst_arm": float(np.nanmin(arm)),
          "swing_deg": (float(np.degrees(np.nanmin(a))), float(np.degrees(np.nanmax(a))))}


def summary(rods: Rods, d: dict) -> dict:
  L = motor_loads(rods, d)
  t = np.abs(L["tau"])
  return {"peak": float(t.max()), "p999": float(np.percentile(t, 99.9)), "rms": [float(x) for x in np.sqrt((L["tau"] ** 2).mean(axis=0))],
          "speed": float(np.percentile(np.abs(L["w"]), 99.9)), "force_peak": float(L["force"].max()),
          "force_p999": float(np.percentile(L["force"], 99.9)), "walk_arm": float(L["arm"].min()), **range_check(rods)}


def direct(d: dict) -> dict:
  tp, tr = np.abs(d["pitch_tau"]), np.abs(d["roll_tau"])
  return {"pitch": (float(tp.max()), float(np.percentile(tp, 99.9)), float(np.sqrt((tp ** 2).mean()))),
          "roll": (float(tr.max()), float(np.percentile(tr, 99.9)), float(np.sqrt((tr ** 2).mean())))}


def sweep(d: dict):
  rows = []
  for r_c, k, dd in itertools.product((25.0, 30.0, 35.0), (1.0, 1.25, 1.5, 1.75), (25.0, 30.0, 35.0)):
    rods = Rods(r_c=r_c, r_f=k * r_c, d=dd)
    s = summary(rods, d)
    rows.append((rods, k, s))
  return rows


if __name__ == "__main__":
  files = sys.argv[1:] or [str(SIM_DATA / "ankle_loads_gait4C.npz"), str(SIM_DATA / "ankle_loads_gait4C_push.npz")]
  for f in files:
    d = dict(np.load(f))
    dr = direct(d)
    print(f"\n{Path(f).name}: today's direct drive")
    print(f"  pitch motor: peak {dr['pitch'][0]:.1f}  99.9% {dr['pitch'][1]:.1f}  RMS {dr['pitch'][2]:.2f} N*m   "
          f"roll motor: peak {dr['roll'][0]:.1f}  99.9% {dr['roll'][1]:.1f}  RMS {dr['roll'][2]:.2f} N*m")
    print(f"  {'r_c':>4} {'r_f':>5} {'k':>5} {'d':>4} | {'peak':>5} {'99.9%':>6} {'RMS m1':>7} {'RMS m2':>7} | {'speed':>6} | "
          f"{'rod N pk':>8} {'99.9%':>6} | {'arm walk':>8} {'arm stops':>9} | crank swing")
    for rods, k, s in sweep(d):
      if not s["reachable"]:
        continue
      print(f"  {rods.r_c:4.0f} {rods.r_f:5.1f} {k:5.2f} {rods.d:4.0f} | {s['peak']:5.1f} {s['p999']:6.1f} {s['rms'][0]:7.2f} {s['rms'][1]:7.2f} | "
            f"{s['speed']:6.2f} | {s['force_peak']:8.0f} {s['force_p999']:6.0f} | {s['walk_arm']:8.2f} {s['worst_arm']:9.2f} | "
            f"{s['swing_deg'][0]:+.0f}..{s['swing_deg'][1]:+.0f}")
