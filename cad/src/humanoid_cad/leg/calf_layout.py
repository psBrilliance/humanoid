"""Where do the two push-rod ankle motors go? A side-view (x-z) layout study with real RS01 sizes,
before any CAD (2026-11-30). Numpy only, plus a matplotlib picture.

Shin frame: origin at the ankle centre A, x forward, z up, knee K at (0, S). Each ankle motor's
axis is along y (parallel to the ankle pitch axis); its crank swings in x-z with radius r_c and its
rod drops to the foot point behind the ankle (pushrod.Rods: r_f 43.75, rods at y = +-30). A crank
can point back (motor axis in front of the rod) or forward (motor axis behind the rod = a calf).

What it checks, per candidate:
  - the two motors don't overlap (housing R 39.25, mounting ring R 46 + 1.5 mm);
  - the knee: the thigh (a 40 mm wide bar + its knee end, R 47.5) swinging back as the knee bends:
    how far the knee can bend before it reaches a calf motor;
  - the foot (plate + heel, rotating about A over the ankle range) vs the motors;
  - the ground with the foot flat and the shin tilted over the ankle range;
  - the shorter rod is long enough for two rod ends (centre to centre >= 70 mm);
  - leg width (y) and calf depth (x).
y: a crank right on its motor's output (no second bearing) puts the fork's centre 16.5 mm past the
front face, so with rods at +-30 each motor body spans -23..+13.5 (or mirrored): the legs stay
82 mm wide. A second bearing per crank adds ~18 mm on each side (wider hips).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

R_HOUSING, R_RING = 39.25, 46.0
GAP = 1.5
THIGH_HALF_W, THIGH_LEN, KNEE_R = 20.0, 160.0, 47.5
R_C, R_F = 35.0, 43.75
FOOT = dict(heel=90.0, toe=70.0, sole=-65.0, plate_top=-55.0)
HEEL_BOX = (-60.0, -28.0, -12.0, 18.0)  # x0, x1, z0, z1: yokes + rod-end forks behind the ankle (foot frame)
PITCH = (-35.0, 20.0)


@dataclass
class Calf:
  name: str
  S: float  # shin length (knee -> ankle)
  z_lo: float  # lower motor centre above A
  z_hi: float  # upper motor centre above A
  lo_behind: bool  # the lower motor sits behind (crank forward); the upper one is in the shin line, or vice versa

  def motors(self):
    x_line, x_back = -R_F + R_C, -R_F - R_C  # crank back / crank forward
    lo = (x_back if self.lo_behind else x_line, self.z_lo)
    hi = (x_line if self.lo_behind else x_back, self.z_hi)
    return np.array(lo), np.array(hi)


def _rot(p, deg):
  c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
  return np.array([c * p[0] - s * p[1], s * p[0] + c * p[1]])


def seg_point_dist(a, b, p):
  ab, ap = b - a, p - a
  t = np.clip(np.dot(ap, ab) / np.dot(ab, ab), 0, 1)
  return float(np.linalg.norm(a + t * ab - p))


def _cross(a, b) -> float:
  return float(a[0] * b[1] - a[1] * b[0])


def rect_circle_gap(corners, c, r):
  """Gap from a convex polygon (corners in order) to a circle; negative if overlapping (approx)."""
  inside = all(_cross(corners[(i + 1) % 4] - corners[i], c - corners[i]) >= 0 for i in range(4)) or \
           all(_cross(corners[(i + 1) % 4] - corners[i], c - corners[i]) <= 0 for i in range(4))
  d = min(seg_point_dist(corners[i], corners[(i + 1) % 4], c) for i in range(4))
  return -d - r if inside else d - r


def foot_pitch(deg):
  """Rotation of the foot about A for an ankle pitch (sim: pitch < 0 = toe up). In x-z (z up), toe up
  is a counter-clockwise turn by -pitch."""
  return -deg


def check(c: Calf) -> dict:
  lo, hi = c.motors()
  K = np.array([0.0, c.S])
  out = {"name": c.name}
  out["motor_gap"] = float(np.linalg.norm(lo - hi) - R_RING - R_HOUSING)
  out["knee_end_gap"] = float(min(np.linalg.norm(m - K) for m in (lo, hi)) - KNEE_R - R_RING)
  out["rod_lo"] = float(lo[1])
  if out["motor_gap"] < GAP or out["knee_end_gap"] < 0 or out["rod_lo"] < 70.0:
    out.update(ok=False, knee_bend_max=0.0, foot_gap=-1.0, ground_gap=-1.0, calf_depth=0.0)
    return out
  # knee: thigh bar from K at angle q back from vertical
  qmax = None
  for q in np.arange(0.0, 150.0, 1.0):
    d = np.array([-math.sin(math.radians(q)), math.cos(math.radians(q))])
    n = np.array([d[1], -d[0]])
    corners = [K + n * THIGH_HALF_W, K + n * THIGH_HALF_W + d * THIGH_LEN, K - n * THIGH_HALF_W + d * THIGH_LEN, K - n * THIGH_HALF_W]
    g = min(rect_circle_gap(np.array(corners), m, R_RING) for m in (lo, hi))
    if g < GAP:
      qmax = q
      break
  out["knee_bend_max"] = qmax if qmax is not None else 150.0
  # foot vs motors over the ankle range (motors fixed, foot turns about A)
  worst = math.inf
  for p in np.linspace(*PITCH, 23):
    a = foot_pitch(p)
    plate = [np.array(v) for v in ((-FOOT["heel"], FOOT["sole"]), (FOOT["toe"], FOOT["sole"]), (FOOT["toe"], FOOT["plate_top"]), (-FOOT["heel"], FOOT["plate_top"]))]
    x0, x1, z0, z1 = HEEL_BOX
    heel = [np.array(v) for v in ((x0, z0), (x1, z0), (x1, z1), (x0, z1))]
    for poly in (plate, heel):
      P = np.array([_rot(v, a) for v in poly])
      worst = min(worst, min(rect_circle_gap(P, m, R_RING) for m in (lo, hi)))
  out["foot_gap"] = float(worst)
  # ground: foot flat, the shin tilted by -pitch about A; lowest motor point above the sole
  out["ground_gap"] = float(min(_rot(m, -foot_pitch(p))[1] - R_RING - FOOT["sole"] for p in np.linspace(*PITCH, 23) for m in (lo, hi)))
  xs = [m[0] for m in (lo, hi)]
  out["calf_depth"] = float(max(xs) + R_RING - (min(xs) - R_RING))
  out["ok"] = (out["motor_gap"] >= GAP and out["knee_end_gap"] >= 0 and out["foot_gap"] >= GAP and out["ground_gap"] >= 5.0
               and out["rod_lo"] >= 70.0 and out["knee_bend_max"] >= 95.0)
  return out


def search():
  rows = []
  for S in range(155, 260, 5):
    for lo_behind in (True, False):
      best = None
      for z_lo in range(70, 150, 4):
        for z_hi in range(z_lo + 20, S, 4):
          r = check(Calf(f"S{S}", S, z_lo, z_hi, lo_behind))
          if r["ok"] and (best is None or r["knee_bend_max"] > best[1]["knee_bend_max"]):
            best = ((z_lo, z_hi), r)
      rows.append((S, lo_behind, best))
  return rows


def render(c: Calf, out_png, knee_poses=(0.0, 60.0), ankle_poses=(-35.0, 20.0)) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  from matplotlib.patches import Circle, Polygon

  lo, hi = c.motors()
  K = np.array([0.0, c.S])
  fig, axs = plt.subplots(1, 3, figsize=(15, 7.5))
  for ax, (title, q, p) in zip(axs, ((f"straight (shin {c.S:.0f} mm)", 0.0, 0.0), (f"knee bent {knee_poses[1]:.0f} deg", knee_poses[1], 0.0),
                                     ("ankle range: toe up 35 / toe down 20", None, None))):
    for m, lab in ((lo, "lower motor"), (hi, "upper motor")):
      ax.add_patch(Circle(m, R_RING, fc="none", ec="grey", ls="--", lw=0.8))
      ax.add_patch(Circle(m, R_HOUSING, fc="#bbbbbb", ec="k", lw=0.8, alpha=0.8))
      tip = np.array([-R_F, m[1]])
      ax.plot([m[0], tip[0]], [m[1], tip[1]], color="tab:red", lw=3)
      ax.plot([tip[0], -R_F], [tip[1], 0.0], color="tab:red", lw=1.5)
      ax.text(*m, lab, ha="center", va="center", fontsize=7)
    ax.add_patch(Circle(K, KNEE_R, fc="none", ec="tab:blue", lw=1))
    angles = [q] if q is not None else [0.0]
    for qq in angles:
      d = np.array([-math.sin(math.radians(qq)), math.cos(math.radians(qq))]); n = np.array([d[1], -d[0]])
      ax.add_patch(Polygon([K + n * THIGH_HALF_W, K + n * THIGH_HALF_W + d * THIGH_LEN, K - n * THIGH_HALF_W + d * THIGH_LEN, K - n * THIGH_HALF_W],
                           fc="tab:blue", alpha=0.25))
    ax.plot([0, 0], [0, c.S], color="tab:orange", lw=6, alpha=0.5)
    poses = [0.0] if p is not None else list(ankle_poses)
    for pp, col in zip(poses, ("tab:green", "tab:olive")):
      a = foot_pitch(pp)
      plate = np.array([_rot(np.array(v), a) for v in ((-FOOT["heel"], FOOT["sole"]), (FOOT["toe"], FOOT["sole"]), (FOOT["toe"], FOOT["plate_top"]), (-FOOT["heel"], FOOT["plate_top"]))])
      ax.add_patch(Polygon(plate, fc=col, alpha=0.4))
      x0, x1, z0, z1 = HEEL_BOX
      ax.add_patch(Polygon(np.array([_rot(np.array(v), a) for v in ((x0, z0), (x1, z0), (x1, z1), (x0, z1))]), fc=col, alpha=0.4))
    ax.add_patch(Circle((0, 0), 22, fc="tab:purple", alpha=0.4))
    ax.set_xlim(-200, 130); ax.set_ylim(-90, c.S + 120); ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_title(title, fontsize=10); ax.set_xlabel("x forward (mm)")
  axs[0].set_ylabel("z up from the ankle (mm)")
  fig.suptitle("Push-rod ankle, side view (left leg): two ankle motors (grey; dashed = mounting ring), cranks + rods (red), "
               "knee + thigh (blue), shin line (orange), foot (green), cross joint (purple)", fontsize=10)
  fig.tight_layout()
  fig.savefig(out_png, dpi=90)
  plt.close(fig)


if __name__ == "__main__":
  for S, lo_behind, best in search():
    if best:
      (zl, zh), r = best
      print(f"shin {S}: lower motor {'behind' if lo_behind else 'in line'} at {zl}, upper at {zh}: knee bends to {r['knee_bend_max']:.0f}, "
            f"foot gap {r['foot_gap']:.0f}, ground {r['ground_gap']:.0f}, calf depth {r['calf_depth']:.0f}")
