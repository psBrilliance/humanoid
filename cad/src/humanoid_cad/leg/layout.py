"""Leg layout study (L1): real-size RS01 motors on the simulator's joint chain.

Not printable parts: a skeleton of motor envelopes and simple link slabs, used
to answer "does it fit?" before any bracket is designed:
- every motor vs every other motor and link, over the joint ranges the walk
  uses plus a margin (random poses + the corners of each joint range);
- left leg vs right leg;
- nothing but the sole touches the ground when the foot is flat.

Frames follow the simulator: x forward, y left, z up, millimetres. The chain is
the trained one: hip yaw -> hip roll -> hip pitch -> knee -> ankle pitch ->
ankle roll, with the roll/pitch axes intersecting at the hip (H) and ankle (A).
Joint angles use the simulator's sign conventions (left leg; the right leg is
mirrored).

  ./cad/run python -m humanoid_cad.leg.layout [variant ...]
"""

from __future__ import annotations

import itertools
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import fcl
import numpy as np

from humanoid_cad import rs01

R_HOUSING = rs01.HOUSING_D / 2  # 39.25
GAP = 3.0  # minimum clearance between parts that move relative to each other


# --- variants: shared with the simulator (sim/src/humanoid/v1/layout.py) -------------
from humanoid.v1.layout import VARIANTS, LegLayout as Variant  # noqa: E402

JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


# --- geometry helpers --------------------------------------------------------------
def rot(axis: str, deg: float) -> np.ndarray:
  c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
  m = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]], "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
  T = np.eye(4)
  T[:3, :3] = m
  return T


def trans(x: float, y: float, z: float) -> np.ndarray:
  T = np.eye(4)
  T[:3, 3] = (x, y, z)
  return T


def axis_to(direction: str) -> np.ndarray:
  """Rotation taking the motor's +Z (out of the output) to a body axis."""
  return {
    "+x": rot("y", 90), "-x": rot("y", -90),
    "+y": rot("x", -90), "-y": rot("x", 90),
    "+z": np.eye(4), "-z": rot("x", 180),
  }[direction]


@dataclass
class Shape:
  """A primitive in its body's frame: kind 'cyl' (r, length along local z) or 'box' (half extents)."""
  name: str
  kind: str
  size: tuple
  T: np.ndarray  # body <- shape
  motor: str = ""  # which motor this shape belongs to (for skip rules)

  def fcl_geom(self):
    if self.kind == "cyl":
      return fcl.Cylinder(self.size[0], self.size[1])
    return fcl.Box(*(2 * h for h in self.size))


def motor_shapes(name: str, origin: np.ndarray) -> list[Shape]:
  """RS01 static envelope: spigot dia 43 (z 0..3.5), housing dia 78.5 (z -28..0),
  rear cap dia 64 (z -36.5..-28). `origin` places the motor frame (z = 0 at the
  front housing face, +Z out of the output) in its body."""
  segs = [("spigot", rs01.SPIGOT_D / 2, 0.0, rs01.Z_SPIGOT), ("housing", R_HOUSING, rs01.Z_REAR, 0.0), ("cap", 32.0, rs01.Z_BACK, rs01.Z_REAR)]
  return [Shape(f"{name}.{s}", "cyl", (r, z1 - z0), origin @ trans(0, 0, (z0 + z1) / 2), motor=name) for s, r, z0, z1 in segs]


def box(name: str, x0, x1, y0, y1, z0, z1) -> Shape:
  return Shape(name, "box", ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2), trans((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


# --- the leg -----------------------------------------------------------------------
def bodies(v: Variant) -> dict[str, list[Shape]]:
  """Shapes per body, left leg, in each body's own frame. Body frames sit on
  their joint (torso frame: H at the origin; the leg is placed by `pose`)."""
  py = v.plate_y
  # Motor placements. The motor whose OUTPUT drives a body sits on that body's parent.
  m1 = motor_shapes("M1_hip_yaw", trans(0, 0, v.yaw_out_z) @ axis_to("-z") @ trans(0, 0, -rs01.Z_OUTPUT))
  rise = getattr(v, "hip_roll_rise", 0.0)  # roll axis above H (leg/hip.py: 40 for "Dh")
  m2 = motor_shapes("M2_hip_roll", trans(-v.roll_out_x, 0, rise) @ axis_to("+x") @ trans(0, 0, -rs01.Z_OUTPUT))
  m3 = motor_shapes("M3_hip_pitch", trans(0, py, 0) @ axis_to("-y") @ trans(0, 0, -rs01.Z_OUTPUT))
  m4 = motor_shapes("M4_knee", trans(0, py, -v.thigh) @ axis_to("-y") @ trans(0, 0, -rs01.Z_OUTPUT))
  m5 = motor_shapes("M5_ankle_pitch", trans(0, py, -v.shin) @ axis_to("-y") @ trans(0, 0, -rs01.Z_OUTPUT))
  m6 = motor_shapes("M6_ankle_roll", trans(-v.ankle_roll_x, 0, 0) @ axis_to("+x") @ trans(0, 0, -rs01.Z_OUTPUT))
  lx = v.link_half_x
  return {
    "pelvis": m1,
    "yaw_link": m2,
    "roll_link": m3,
    "thigh": [box("thigh_plates", -lx, lx, -py, py, -v.thigh, 0)] + m4,
    "shin": [box("shin_plates", -lx, lx, -py, py, -v.shin, 0)] + m5,
    "ankle_link": m6,
    "foot": [box("sole", -v.foot_heel, v.foot_toe, -v.foot_w / 2, v.foot_w / 2, -v.ankle_h, -v.ankle_h + v.sole_t)],
  }


CHAIN = ("pelvis", "yaw_link", "roll_link", "thigh", "shin", "ankle_link", "foot")
def pose(v: Variant, q: dict[str, float]) -> dict[str, np.ndarray]:
  """World <- body transforms for a LEFT leg (the right leg is this, mirrored in y)."""
  T = {}
  T["pelvis"] = trans(0, v.hip_spacing / 2, 0)
  T["yaw_link"] = T["pelvis"] @ rot("z", q["hip_yaw"])
  rise = getattr(v, "hip_roll_rise", 0.0)  # the roll turns about x at H + rise; the roll link's frame stays at H
  T["roll_link"] = T["yaw_link"] @ trans(0, 0, rise) @ rot("x", q["hip_roll"]) @ trans(0, 0, -rise)
  T["thigh"] = T["roll_link"] @ rot("y", q["hip_pitch"])
  T["shin"] = T["thigh"] @ trans(0, 0, -v.thigh) @ rot("y", q["knee"])
  T["ankle_link"] = T["shin"] @ trans(0, 0, -v.shin) @ rot("y", q["ankle_pitch"])
  T["foot"] = T["ankle_link"] @ rot("x", q["ankle_roll"])
  return T


# --- collision sweep ---------------------------------------------------------------
@dataclass
class Placed:
  body: str
  shape: Shape
  obj: fcl.CollisionObject
  side: int


def build_objects(v: Variant, sides=(1,)) -> list[Placed]:
  out = []
  for side in sides:
    for b, shapes in bodies(v).items():
      for s in shapes:
        out.append(Placed(b, s, fcl.CollisionObject(s.fcl_geom(), fcl.Transform()), side))
  return out


def place(objs: list[Placed], v: Variant, qL: dict[str, float], qR: dict[str, float] | None = None) -> None:
  Ts = {1: pose(v, qL)}
  if qR is not None:
    # The right leg is a left leg posed with qR (left-leg sign convention), then
    # mirrored in y. Mirroring flips handedness; every primitive is symmetric in
    # its own local y, so flipping that axis back gives the same solid with a
    # proper rotation (below).
    M = np.diag([1.0, -1.0, 1.0, 1.0])
    Ts[-1] = {k: M @ t for k, t in pose(v, qR).items()}
  for p in objs:
    if p.side not in Ts:
      continue
    W = Ts[p.side][p.body] @ p.shape.T
    if p.side < 0:
      R = W[:3, :3].copy()
      R[:, 1] *= -1  # restore a right-handed frame; cylinders/boxes are symmetric in local y
      W = W.copy()
      W[:3, :3] = R
    p.obj.setTransform(fcl.Transform(W[:3, :3], W[:3, 3]))


JOINING = {"yaw_link": "M1_hip_yaw", "roll_link": "M2_hip_roll", "thigh": "M3_hip_pitch",
           "shin": "M4_knee", "ankle_link": "M5_ankle_pitch", "foot": "M6_ankle_roll"}


def _relevant(a: Placed, b: Placed) -> bool:
  """Which shape pairs to check. Skipped: shapes on the same body; on
  neighbouring bodies, the joining motor vs the plates bolted to its output
  (designed contact) and plate vs plate (they overlap at the shared joint)."""
  if a.side != b.side:
    return True
  if a.body == b.body:
    return False
  i, j = sorted((CHAIN.index(a.body), CHAIN.index(b.body)))
  if j - i != 1:
    return True
  joining = JOINING[CHAIN[j]]
  plate = lambda s: s.name.endswith("_plates")
  if (a.shape.motor == joining and plate(b.shape)) or (b.shape.motor == joining and plate(a.shape)):
    return False
  if not a.shape.motor and not b.shape.motor:
    return False
  return True


def distance(a: Placed, b: Placed) -> float:
  r = fcl.DistanceResult()
  return fcl.distance(a.obj, b.obj, fcl.DistanceRequest(), r)


def sample_poses(v: Variant, n: int, rng: np.random.Generator) -> list[dict[str, float]]:
  """Every corner of the joint box (64) plus n random poses inside it."""
  rs = [v.ranges[j] for j in JOINTS]
  out = [dict(zip(JOINTS, c)) for c in itertools.product(*rs)]
  for _ in range(n):
    out.append({j: float(rng.uniform(*v.ranges[j])) for j in JOINTS})
  return out


def sweep_one_leg(v: Variant, n: int = 3000, seed: int = 0) -> dict[tuple[str, str], tuple[float, dict]]:
  """Worst (smallest) clearance per shape pair within one leg."""
  objs = build_objects(v, sides=(1,))
  pairs = [(a, b) for a, b in itertools.combinations(objs, 2) if _relevant(a, b)]
  worst: dict[tuple[str, str], tuple[float, dict]] = {}
  for q in sample_poses(v, n, np.random.default_rng(seed)):
    place(objs, v, q)
    for a, b in pairs:
      d = distance(a, b)
      key = (a.shape.name, b.shape.name)
      if key not in worst or d < worst[key][0]:
        worst[key] = (d, q)
  return worst


def sweep_two_legs(v: Variant, n: int = 3000, seed: int = 1) -> dict[tuple[str, str], tuple[float, dict, dict]]:
  """Worst clearance between left and right legs, legs moving independently."""
  objs = build_objects(v, sides=(1, -1))
  L = [o for o in objs if o.side == 1 and o.body != "pelvis"]
  R = [o for o in objs if o.side == -1 and o.body != "pelvis"]
  rng = np.random.default_rng(seed)
  worst: dict = {}
  for _ in range(n):
    qL = {j: float(rng.uniform(*v.ranges[j])) for j in JOINTS}
    qR = {j: float(rng.uniform(*v.ranges[j])) for j in JOINTS}
    place(objs, v, qL, qR)
    for a in L:
      for b in R:
        d = distance(a, b)
        key = (a.shape.name, b.shape.name)
        if key not in worst or d < worst[key][0]:
          worst[key] = (d, qL, qR)
  return worst


WALK_POSES = Path(__file__).resolve().parents[3] / "data" / "walk_poses_gait3.npz"
MIRRORED = ("hip_yaw", "hip_roll", "ankle_roll")


def walk_poses() -> tuple[list[dict], list[dict]]:
  """Both legs' poses from the trained walk (sim/scripts/joint_envelope.py --save),
  right leg converted to the left-leg sign convention."""
  d = np.load(WALK_POSES)
  q, names = d["q"], [str(n) for n in d["joints"]]
  L = [dict(zip(names, map(float, r[:6]))) for r in q]
  R = [{j: (-a if j in MIRRORED else a) for j, a in zip(names, map(float, r[6:]))} for r in q]
  return L, R


def sweep_walk(v: Variant, n: int = 4000, jitter: float = 5.0, seed: int = 2):
  """Both legs at once, at real walking poses (+/- `jitter` deg per joint):
  worst clearance within each leg and between the legs."""
  L, R = walk_poses()
  rng = np.random.default_rng(seed)
  idx = rng.choice(len(L), size=min(n, len(L)), replace=False)
  objs = build_objects(v, sides=(1, -1))
  same = [(a, b) for a, b in itertools.combinations([o for o in objs if o.side == 1], 2) if _relevant(a, b)]
  cross = [(a, b) for a in objs if a.side == 1 and a.body != "pelvis" for b in objs if b.side == -1 and b.body != "pelvis"]
  worst: dict = {}
  for i in idx:
    qL = {j: L[i][j] + rng.uniform(-jitter, jitter) for j in JOINTS}
    qR = {j: R[i][j] + rng.uniform(-jitter, jitter) for j in JOINTS}
    place(objs, v, qL, qR)
    for kind, pairs in (("same", same), ("cross", cross)):
      for a, b in pairs:
        d = distance(a, b)
        key = (kind, a.shape.name, b.shape.name)
        if key not in worst or d < worst[key][0]:
          worst[key] = (d, qL, qR)
  return worst


def ground_clearance(v: Variant, steps: int = 9) -> tuple[float, str, dict]:
  """Foot flat on the ground: lowest point of every non-foot part above the sole
  plane, over the ankle range (the rest of the leg moves with the shin)."""
  ground = fcl.CollisionObject(fcl.Box(2000, 2000, 10), fcl.Transform())
  objs = [o for o in build_objects(v) if o.body in ("shin", "ankle_link")]
  best = (math.inf, "", {})
  for ap in np.linspace(*v.ranges["ankle_pitch"], steps):
    for ar in np.linspace(*v.ranges["ankle_roll"], steps):
      # Foot frame fixed, sole bottom at z = 0; express the shin/ankle link in it.
      q = {j: 0.0 for j in JOINTS} | {"ankle_pitch": float(ap), "ankle_roll": float(ar)}
      T = pose(v, q)
      F_inv = np.linalg.inv(T["foot"] @ trans(0, 0, -v.ankle_h))
      ground.setTransform(fcl.Transform(np.eye(3), np.array([0.0, 0.0, -5.0])))
      for o in objs:
        W = F_inv @ T[o.body] @ o.shape.T
        o.obj.setTransform(fcl.Transform(W[:3, :3], W[:3, 3]))
        d = distance(o, Placed("ground", Shape("ground", "box", (1000, 1000, 5), np.eye(4)), ground, 1))
        if d < best[0]:
          best = (d, o.shape.name, {"ankle_pitch": float(ap), "ankle_roll": float(ar)})
  return best


def hip_width(v: Variant) -> float:
  """Overall width across both hip-pitch motors (standing)."""
  return v.hip_spacing + 2 * (v.plate_y + rs01.Z_OUTPUT - rs01.Z_BACK)


def report(v: Variant, n: int = 3000) -> str:
  lines = [f"## Variant {v.name}: thigh {v.thigh:.0f}, shin {v.shin:.0f}, hip spacing {v.hip_spacing:.0f}, ankle height {v.ankle_h:.0f} mm"]
  lines.append(f"- width across the hip-pitch motors: {hip_width(v):.0f} mm; foot {v.foot_heel + v.foot_toe:.0f} x {v.foot_w:.0f} mm")
  lines.append(f"- leg length hip-to-sole (straight): {v.thigh + v.shin + v.ankle_h:.0f} mm")
  w = sweep_walk(v, n)
  for kind, label in (("same", "within a leg"), ("cross", "left vs right")):
    bad = sorted(((d, a, b, qL, qR) for (k, a, b), (d, qL, qR) in w.items() if k == kind and d < GAP), key=lambda t: t[0])
    lines.append(f"- WALK poses (+/-5 deg), {label}: {len(bad)} problem pairs")
    for d, a, b, qL, qR in bad[:6]:
      qs = ", ".join(f"{j} {qL[j]:+.0f}" for j in JOINTS)
      lines.append(f"  - {a} vs {b}: {d:+.1f} mm (left leg: {qs})")
  one = sweep_one_leg(v, n)
  bad = sorted(((d, k, q) for k, (d, q) in one.items() if d < GAP), key=lambda t: t[0])
  lines.append(f"- full joint ranges (incl. stairs bends), within a leg: {len(bad)} problem pairs")
  for d, (a, b), q in bad[:8]:
    qs = ", ".join(f"{j} {q[j]:+.0f}" for j in JOINTS)
    lines.append(f"  - {a} vs {b}: {d:+.1f} mm at {qs}")
  g, who, q = ground_clearance(v)
  lines.append(f"- lowest non-foot part above the ground (foot flat, full ankle range): {g:.1f} mm ({who} at ankle pitch {q['ankle_pitch']:+.0f}, roll {q['ankle_roll']:+.0f})")
  return "\n".join(lines)


if __name__ == "__main__":
  names = sys.argv[1:] or list(VARIANTS)
  for nm in names:
    print(report(VARIANTS[nm]))
    print()


# --- picture -----------------------------------------------------------------------
def _mesh(shape: Shape, W: np.ndarray, n: int = 28) -> list[np.ndarray]:
  """Faces (world coordinates) of a primitive placed by W (world <- shape)."""
  if shape.kind == "cyl":
    r, L = shape.size
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = lambda z: np.c_[r * np.cos(t), r * np.sin(t), np.full(n, z)]
    bot, top = ring(-L / 2), ring(L / 2)
    faces = [np.array([bot[i], bot[(i + 1) % n], top[(i + 1) % n], top[i]]) for i in range(n)] + [bot, top]
  else:
    hx, hy, hz = shape.size
    c = np.array([[sx * hx, sy * hy, sz * hz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    idx = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    faces = [c[list(f)] for f in idx]
  return [(W[:3, :3] @ f.T).T + W[:3, 3] for f in faces]


COLORS = {"M": "#2b2b30", "plates": "#c9ccd6", "sole": "#e08a3c"}


def render(v: Variant, out: Path, qL: dict | None = None, qR: dict | None = None, title: str = "") -> Path:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  from mpl_toolkits.mplot3d.art3d import Poly3DCollection

  qL = qL or {j: 0.0 for j in JOINTS}
  qR = qR or qL
  objs = build_objects(v, sides=(1, -1))
  views = (("front", 0, 0), ("side", 0, -90), ("3/4 view", 18, -55))
  fig = plt.figure(figsize=(15, 6.5))
  for k, (label, elev, azim) in enumerate(views):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    Ts = {1: pose(v, qL), -1: {b: np.diag([1.0, -1, 1, 1]) @ t for b, t in pose(v, qR).items()}}
    for o in objs:
      W = Ts[o.side][o.body] @ o.shape.T
      col = COLORS["M"] if o.shape.motor else COLORS["sole"] if o.shape.name == "sole" else COLORS["plates"]
      pc = Poly3DCollection(_mesh(o.shape, W), facecolor=col, edgecolor="none", alpha=0.95 if o.shape.motor else 0.8)
      ax.add_collection3d(pc)
    # pelvis plate and ground for scale
    span = v.hip_spacing / 2 + 90
    zlo = -(v.thigh + v.shin + v.ankle_h)
    ax.set_xlim(-170, 170); ax.set_ylim(-170, 170); ax.set_zlim(zlo - 10, zlo + 330)
    ax.set_box_aspect((1, 1, 1))
    ax.set_proj_type("ortho")
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(label)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
    xx, yy = np.meshgrid([-170, 170], [-170, 170])
    ax.plot_surface(xx, yy, np.full_like(xx, zlo, dtype=float), color="#9bb59b", alpha=0.25)
  fig.suptitle(title or f"Leg layout {v.name}: thigh {v.thigh:.0f}, shin {v.shin:.0f}, hips {v.hip_spacing:.0f} apart, ankle {v.ankle_h:.0f} mm (dark = RS01 motors)")
  fig.tight_layout()
  out.parent.mkdir(parents=True, exist_ok=True)
  fig.savefig(out, dpi=90)
  plt.close(fig)
  return out
