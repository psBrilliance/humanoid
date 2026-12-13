"""L2 push-rod shin, step 1 (2026-11-30): the calf in 3D -- both ankle motors, their cranks, the rods --
placed where calf_layout.py put them, checked before the shin's structure is built around them.

Frame: the knee's frame F (knee_test.py): X forward, Y up the leg (ankle at y = -SHIN), Z along the knee
axis (leg y = 26 - z: outboard at small z, inboard at large z). Both ankle motors' axes are along Z.

  LO motor: in the shin line, 74 mm above the ankle, crank pointing back, output facing inboard (+z):
            drives the inboard rod (leg y -30)
  HI motor: behind it (the calf), 126 mm up, crank pointing forward, output facing outboard (-z):
            drives the outboard rod (leg y +30)

Each crank is a hub on the motor's output (the standard joint's child hub: 6 x M4 + washers, centring boss)
with an arm out to r_c = 35 mm ending in a fork: cheek 1 (8 mm, next to the hub, a hex pocket traps an M5
nut on its inner face), a 10 mm gap (washer + 8 mm rod-end ball + washer), cheek 2 (6 mm); an M5 x 20 from
cheek 2's outer face threads into the trapped nut (the nut can't go under cheek 1: the motor's mounting
ring is 1.5 mm below it). The cheeks are joined near the hub, where the rod end never swings.
"""

from __future__ import annotations

import math

import cadquery as cq
import numpy as np

from humanoid_cad import rs01
from humanoid_cad.features import ORIGIN, X, Z, disc
from humanoid_cad.leg import joint as J
from humanoid_cad.leg import pushrod as PR
from humanoid_cad.leg import thigh
from humanoid_cad.leg.joint import SI_Z, SO_Z, _box
from humanoid_cad.tolerances import CLEAR

from humanoid.v1.layout import VARIANTS

L = VARIANTS["D"]
SHIN = L.shin  # 205
KNEE = thigh.KNEE
R_C = L.crank  # 35
ROD_X = L.rod_x  # -43.75 (foot points behind the ankle)

# --- crank / fork (motor frame: +Z out of the output, z = 0 front face) -----------------------------------
# Revised 2026-11-30 (printing the stand-ins): checked against the real rod end's neck (9 mm round out to ~27 mm from
# the ball, then the 5 mm rod), the first fork failed: both rods lean 3-8 deg toward their motor and the neck had 0.5 mm
# over the lower cheek, so it rubbed at every pose; toe-down + roll swung the rod back into the cheeks' bridge. Now a
# C-fork: everything on the side the rod never visits (the rod always leaves on one side of the arm, 37..143 deg from
# it), small discs round the pin on the rod's side, the lower cheek 2 mm thinner with a cone spacer under the ball
# instead of a washer (the neck has 2.5 mm over the cheek), the ball centre where it was (the rods didn't move).
FORK_Z = 18.5  # the rod end's centre past the motor's front face (unchanged: the rods and foot were checked with it)
BALL_HALF = 4.0  # the rod end's ball: 8 wide
CHEEK1 = (SO_Z[0], SO_Z[0] + 6.0)  # 5.5..11.5: the arm (the motor's mounting ring is 1.5 below)
CONE = (CHEEK1[1], FORK_Z - BALL_HALF)  # 11.5..14.5: spacer under the ball, d 16 at the cheek -> 8.5 at the ball
CONE_D = (16.0, 8.5)  # the ball's inner ring face is ~8.9 across; the housing (18 OD) tilts over it
BOSS2 = (FORK_Z + BALL_HALF, FORK_Z + BALL_HALF + 1.0)  # 22.5..23.5: a 1 mm boss on cheek 2 (no washer)
CHEEK2 = (BOSS2[1], BOSS2[1] + 6.0)  # 23.5..29.5
GAP = (CONE[0], CHEEK2[0])  # the space between the cheeks
ARM_W = 20.0  # the arm's full width before 2026-12-03 (half of it, the side away from the rod, is solid)
# 2026-12-03, for 1000 N through the rod (the builder): the top cheek hangs off the C's back, and that wall is bent across its
# print layers when the rod pulls sideways on the pin (the bed is the top cheek's face). 5 mm deep it would see ~75 MPa
# across the layers at 1000 N (if the top cheek takes half), 2-3x what PA6-CF's layer bond holds. On the side the rod
# never visits the arm, wall and top cheek now reach 15 from the pin line: the wall is 10 deep, ~4x the strength.
# 2026-12-07 (the builder, assembling: the rod end wouldn't reach the pin): the head is a RING round the ball (18.2 across,
# measured), so it needs room on every side of the pin, not just the rod's. The C's back stood 5 from the pin and a block
# filled the gap past the pin (tip_far): the head stopped ~9 short. Nothing checked the crank-end head against its own
# crank (the sweep modelled only the foot-end heads). Now the gap keeps a free circle R_FREE round the pin (head + 1.5),
# the wall starts there and stays 10 deep (the 12-03 strength), and the block past the pin is gone.
ROD_END_R, ROD_END_W, ROD_R = 9.1, 8.0, 2.5  # head radius (the builder's uxcell PHSA5: 18.2 across, 2026-12-07), ball width; M5 rod
ROD_END_HOUSING = 6.0  # the head's ring, thinner than the ball (8): the ball stands 1 proud each side
R_FREE = ROD_END_R + 1.5  # 10.6: nothing of the crank inside this round the pin, between the cheeks
FAR = R_FREE + 10.0  # 20.6
PIN_R = 8.5  # cheek discs round the pin on the rod's side (the head is 9.1; its neck leaves past ~9.5)
WALL = (R_FREE, FAR)  # the C's back: |y| from 10.6 to 20.6 on the side away from the rod, joining the cheeks
TIP_R = 11.0  # the cheeks' far-side end past the pin
TIP_PILLAR, RELIEF = 1.0, 1.5  # room for the housing to tilt (2026-12-07; see crank_body)
BRIDGE_R = (J.HUB_R, J.HUB_R + 4.0)  # kept for reference: the old bridge's radial span
NUT_AF, NUT_T = 8.0, 4.0  # M5 nut
NUT_Z = (CHEEK1[0] + 1.0, CHEEK1[0] + 1.0 + NUT_T)  # 6.5..10.5: slid in from the far side through a slot
PIN_SCREW = 25.0  # M5 x 25 from cheek 2 with an extra washer under the head: its tip ends flush with the cheek's underside
HUB_TRIM_R, HUB_TRIM_Z = 18.5, CHEEK1[0] + 2.5  # the hub's rim on the rod's side comes in to r 18.5 from z 8 up (the rod dips to ~z 11 at r 22 at toe-down + roll)


def fz(y_leg: float) -> float:
  return 26.0 - y_leg


# motor placements: centre (x, y) in F, front-face z, output direction along F z, spin (XT30 + front M3s).
# Front faces (2026-11-30): set so each motor's mounting ring is flush with a shin piece's flat printing face
# (HI's ring outboard face at z 0, LO's ring inboard face at z 46.5 = the knee hubs' faces), so each side of
# the shin is ONE flat-printing piece. The forks then sit a little off the foot points' y (rods lean
# ~4-5 deg sideways, inside the rod ends' 13 deg).
LO = dict(x=L.calf_lo[0], y=-SHIN + L.calf_lo[1], face=42.5, out=+1, arm=-1, spin=80.0, foot_z=fz(-L.rod_y))  # crank back (-x); XT30 forward (18 deg)
HI = dict(x=L.calf_hi[0], y=-SHIN + L.calf_hi[1], face=4.0, out=-1, arm=+1, spin=240.0, foot_z=fz(+L.rod_y))  # crank forward (+x); XT30 backward (~182 deg), clear of the thigh at deep knee bends


def place(shape: cq.Shape, m: dict, crank_deg: float = 0.0) -> cq.Shape:
  """Motor frame -> F. crank_deg turns the shape about the motor axis first (the crank's swing)."""
  s = shape.rotate(ORIGIN, Z, crank_deg) if crank_deg else shape
  if m["out"] < 0:
    s = s.rotate(ORIGIN, X, 180.0)  # motor +Z -> F -z (motor y flips too; the crank lies along x, unchanged)
  return s.translate(cq.Vector(m["x"], m["y"], m["face"]))


def rod_side(m: dict) -> int:
  """Which side of its arm (crank frame y sign) this crank's rod leaves on: the same at every pose (the rod always
  heads for the foot, 37..143 deg from the arm)."""
  top, bot = rod_line(m, 0.0)
  d = np.array([bot.x - top.x, bot.y - top.y, bot.z - top.z])
  if m["out"] < 0:  # undo place()'s flip about x
    d = np.array([d[0], -d[1], -d[2]])
  return 1 if d[1] > 0 else -1


def crank_body(arm: int, side: int = -1) -> cq.Shape:
  """The crank in its motor's frame: the standard child hub on the output, an arm along +x (arm = +1) or -x, a C-fork
  round the rod end's ball at r 35 open toward `side` (crank-frame y sign: where the rod goes)."""
  hub = J.Joint("crank", -60.0, 60.0, spin=0.0).child_outer()
  tip_x = arm * R_C
  far = -side  # the solid side
  ylo, yhi = sorted((0.0, far * FAR))
  xa, xb = sorted((0.0, arm * (R_C + TIP_R)))
  arm_strip = _box(xa, xb, ylo, yhi, *CHEEK1)  # the arm: the far half, hub to past the pin
  wlo, whi = sorted((far * WALL[0], far * WALL[1]))
  xw0, xw1 = sorted((arm * BRIDGE_R[0], arm * (R_C + TIP_R)))
  wall = _box(xw0, xw1, wlo, whi, CHEEK1[1] - 0.01, CHEEK2[0] + 0.01)  # the C's back
  cheek2_strip = _box(xw0, xw1, ylo, yhi, *CHEEK2)
  discs = [disc(2 * PIN_R, CHEEK1[0], CHEEK1[1], tip_x, 0.0), disc(2 * PIN_R, CHEEK2[0], CHEEK2[1], tip_x, 0.0)]
  # 2026-12-07: the housing tilts with the rod's lean (~9-12 deg at the range's corners): the cone keeps its tip
  # diameter for its last TIP_PILLAR mm (the flank sits lower under the housing's inner edge), and the top cheek's face
  # slopes up RELIEF mm from the boss out to R_FREE (full thickness at the pin, room for the housing's rim)
  cone = cq.Solid.makeCone(CONE_D[0] / 2, CONE_D[1] / 2, CONE[1] - TIP_PILLAR - CONE[0], cq.Vector(tip_x, 0, CONE[0] - 0.01)).fuse(
    disc(CONE_D[1], CONE[1] - TIP_PILLAR - 0.02, CONE[1], tip_x, 0.0))
  relief = disc(2 * R_FREE, CHEEK2[0] - 0.01, CHEEK2[0] + RELIEF, tip_x, 0.0).cut(
    cq.Solid.makeCone(CONE_D[1] / 2, R_FREE, RELIEF + 0.01, cq.Vector(tip_x, 0, CHEEK2[0] - 0.01)))
  boss2 = disc(CONE_D[1], BOSS2[0], BOSS2[1] + 0.01, tip_x, 0.0)
  pin = disc(CLEAR["M5"], CHEEK1[0] - 1, CHEEK2[1] + 1, tip_x, 0.0)
  hexd = (NUT_AF + 0.3) / math.cos(math.pi / 6)
  nut = cq.Workplane("XY").workplane(offset=NUT_Z[0]).center(tip_x, 0).polygon(6, hexd).extrude(NUT_T).val()
  slot = _box(*sorted((tip_x - (NUT_AF + 0.3) / 2, tip_x + (NUT_AF + 0.3) / 2)), *sorted((0.0, far * (FAR + 1))), *NUT_Z)
  # at toe-down + roll the rod swings back past the hub's rim on its side: trim that half of the rim above the arm
  # (the screw pockets reach r 16.75, so 1.75 mm of wall stays round them)
  rim = disc(2 * (J.HUB_R + 1), HUB_TRIM_Z, J.SO_Z[1] + 1).cut(disc(2 * HUB_TRIM_R, HUB_TRIM_Z - 1, J.SO_Z[1] + 2))
  half = _box(-J.HUB_R - 2, J.HUB_R + 2, *sorted((0.0, side * (J.HUB_R + 2))), HUB_TRIM_Z - 1, J.SO_Z[1] + 2)
  return J.solid(hub, arm_strip, wall, cheek2_strip, *discs, cone, boss2,
                 J.Feature(cut=[pin, nut, slot, rim.intersect(half), relief]))


def crank_angle(pitch_deg: float, roll_deg: float) -> tuple[float, float]:
  """Crank turns (deg, about each motor's own +Z, as place() applies them) for an ankle pose, from pushrod.Rods
  (0 at its 'mid' pose, crank level). pushrod's angle a lifts the tip for a > 0; LO (crank back, output +z)
  and HI (crank forward, output -z, flipped) both lift their tip for a turn of -a about their own +Z."""
  r = PR.Rods(roll_drop=L.roll_drop)
  a, _ = r.crank(math.radians(pitch_deg), math.radians(roll_deg))
  a0, _ = r.crank(*r.mid)
  return tuple(-math.degrees(float(v)) for v in (a - a0))  # rod 0 = +d (outboard, HI), rod 1 = -d (inboard, LO)


def rod_line(m: dict, crank_deg: float) -> tuple[cq.Vector, cq.Vector]:
  """Pin centre at the crank (F) and the foot point straight below it at the ankle's height (neutral)."""
  pin = place(cq.Vertex.makeVertex(m["arm"] * R_C, 0, FORK_Z), m, crank_deg).Center()
  return pin, cq.Vector(ROD_X, -SHIN, m["foot_z"])


def rod_solid(m: dict, crank_deg: float = 0.0) -> cq.Shape:
  """Rod ends + rod as one envelope: heads (R 9, 8 wide) at both pins, the rod between (R 6, the rod ends' stems)."""
  top, bot = rod_line(m, crank_deg)
  axis = cq.Vector(0, 0, 1)
  heads = [cq.Solid.makeCylinder(ROD_END_R, ROD_END_W, p - axis * (ROD_END_W / 2), axis) for p in (top, bot)]
  d = bot - top
  stem = cq.Solid.makeCylinder(6.0, d.Length, top, d.normalized())
  return heads[0].fuse(heads[1]).fuse(stem)


def motor(m: dict) -> cq.Shape:
  return place(rs01.static_body().rotate(ORIGIN, Z, m["spin"]), m)


def knee_hubs() -> dict[str, cq.Shape]:
  """The shin's knee end, as on S1/S2 (hubs + 60 mm of bar), for the knee sweep."""
  return {"shin outer": J.solid(KNEE.child_outer(), _box(-16, 16, -60, 0, *SO_Z)),
          "shin inner": J.solid(KNEE.child_inner(), _box(-16, 16, -60, 0, *SI_Z))}


def calf_parts(crank_lo: float = 0.0, crank_hi: float = 0.0) -> dict[str, cq.Shape]:
  return {"LO motor": motor(LO), "HI motor": motor(HI),
          "LO crank": place(crank_body(LO["arm"], rod_side(LO)), LO, crank_lo),
          "HI crank": place(crank_body(HI["arm"], rod_side(HI)), HI, crank_hi),
          "LO rod": rod_solid(LO, crank_lo), "HI rod": rod_solid(HI, crank_hi)}


def report(step: float = 2.0) -> tuple[list[str], list[str]]:
  out, lines = [], []
  # 1. the calf at the ankle's extremes: nothing overlaps (each crank sits on its own motor: skip that pair)
  own = {("LO motor", "LO crank"), ("HI motor", "HI crank"), ("LO crank", "LO rod"), ("HI crank", "HI rod")}
  worst = {}
  for p in (PR.STOPS[0][0], 0.0, PR.STOPS[0][1]):
    for r in (PR.STOPS[1][0], 0.0, PR.STOPS[1][1]):
      hi, lo = crank_angle(p, r)
      parts = {**calf_parts(lo, hi), **knee_hubs()}
      names = list(parts)
      for i, a in enumerate(names):
        for b in names[i + 1:]:
          if (a, b) in own or (b, a) in own or {a, b} <= {"shin outer", "shin inner"}:
            continue
          v = parts[a].intersect(parts[b]).Volume()
          key = (a, b)
          if v > 0.5 and (key not in worst or v > worst[key][0]):
            worst[key] = (v, p, r)
  for (a, b), (v, p, r) in worst.items():
    out.append(f"{a} overlaps {b} by {v:.0f} mm^3 at pitch {p:+.0f}, roll {r:+.0f}")
  lines.append(f"calf at the 9 corners of the ankle range: {len(worst)} overlapping pairs")
  # 2. the knee: the whole calf (neutral) swings against the thigh's knee end
  moving = {**knee_hubs(), **{k: v for k, v in calf_parts().items()}}
  p, l, _ = J.sweep(KNEE, thigh.knee_end(), moving, step, child="shin")
  out += [f"knee: {x}" for x in p]
  lines += ["knee (the push-rod calf vs the L2 thigh's knee end):"] + l
  return out, lines


def render(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  import numpy as np

  from humanoid_cad import preview
  from humanoid_cad.leg import knee_test as kt

  rgb = lambda c: np.array(matplotlib.colors.to_rgb(c))  # noqa: E731
  colour = {"motor": "#888888", "crank": "tab:red", "rod": "tab:orange", "shin": "tab:green", "thigh": "tab:blue"}
  fig = plt.figure(figsize=(16, 7.5))
  fig.suptitle("Push-rod calf (left leg), 3D layout check: ankle motors grey, cranks red, rods + rod ends orange, "
               "the shin's knee hubs green, the thigh's knee end blue", fontsize=10)
  views = (("from the outside", 8, -90, (0.0, 0.0)), ("3/4 from behind", 20, -140, (0.0, 0.0)),
           ("toe up 35 deg (cranks turned)", 8, -90, (-35.0, 0.0)))
  thigh_end = thigh.knee_end()
  for k, (title, elev, azim, (p, r)) in enumerate(views):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    hi, lo = crank_angle(p, r)
    parts = {**calf_parts(lo, hi), **knee_hubs(), **{f"thigh {n}": v for n, v in thigh_end.items() if "outer" in n or "inner" in n}}
    for n, s in parts.items():
      c = next(v for key, v in colour.items() if key in n)
      preview._draw(ax, preview.mesh(kt.to_world(s), 0.4), rgb(c), alpha=0.35 if "motor" in n else 0.9, elev=elev, azim=azim)
    preview._equal(ax, np.array([-140.0, -40.0, -240.0]), np.array([80.0, 90.0, 60.0]))
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title)
    ax.set_xlabel("x forward"); ax.set_ylabel("y outboard"); ax.set_zlabel("z up")
  fig.tight_layout()
  fig.savefig(out_png, dpi=90)
  plt.close(fig)


if __name__ == "__main__":
  probs, lines = report()
  print("\n".join(lines))
  print("\n".join(probs) or "no problems")
