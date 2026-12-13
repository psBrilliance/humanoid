"""L2 push-rod shin structure (leg D), the pieces round the calf (calf.py) -- see LEG_DESIGN.md
"Push-rod shin structure, plan". Frame F (the knee's frame).

  SK  knee outer piece, z 5.5..18, printed z 18 face down (as S1): the knee child hub and a bar; its lower
      end is a lap (z 8..18) that SH bolts to.
  SH  calf-motor mount, printed with its ring face (z 0) down: the HI motor's ring + cup and a web forward
      to the lap under SK (z 0..8 there). (One outer piece would print its ring over the cup's hollow.)
      Neither goes to the ankle: the foot's rod ends own the space behind it.
  SI  inner piece, printed with its z 46.5 face down: the knee 608 hub (as S2), a bar, the LO motor's ring +
      cup, down a neck to the inner ankle cheek (608 pocket), a crown above the ankle between the cheeks
      (z 18..36, under the LO motor), and a tie column under the knee that SK bolts to.
  SA  outer ankle cheek (z 4..18, printed z 4 face down): the outboard pitch 608 and a neck up the outside of
      the crown, 2 x M4 into inserts in the crown.
  (2026-11-30: the first SI had a bridge in front of the ankle out to z 18; the foot's roll-bearing cheeks swing
  through there, so the cheeks join above the ankle instead: ankle.py.)
"""

from __future__ import annotations

import math

import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, Z, chamfer_cone, disc
from humanoid_cad.leg import calf as C
from humanoid_cad.leg import joint as J
from humanoid_cad.leg.link import MOUTH_C, mouth_chamfer
from humanoid_cad.leg.joint import BEARING_LIP_D, BEARING_W, HUB_R, POCKET_D, SI_Z, SO_Z, _box
from humanoid_cad.tolerances import BEARING_BORE_PETG, CLEAR, COUNTERBORE, INSERT_HOLE, INSERT_LEN

KNEE = C.KNEE
# Leg D's knee: the calf motor (and its mount) meet the back of the thigh at ~103-107 deg, so the bent stop
# moves from the knee test's +110 to +100 (thigh piece T4's stop block; the 2-joint rig keeps 110).
KNEE_D = J.Joint("knee", q_min=KNEE.q_min, q_max=100.0, spin=KNEE.spin, m3_theta=KNEE.m3_theta)
SHIN = C.SHIN
A = (0.0, -SHIN)
SO_FACE, SI_FACE = 18.0, SI_Z[1]  # the two pieces' flat (printing) faces
SO_BAR_Z = (SO_Z[0], SO_FACE)  # within the knee's sweep the outer piece stays inboard of the thigh's ring (z >= 5.5)
SI_ANKLE_Z = (36.0, SI_FACE)  # inner ankle cheek
SA_IN = SO_FACE  # 18: the outer ankle cheek's inner face (its 608 flush with it); the knuckle sits in z 18..36
SA_Z = (4.0, SA_IN)
CHEEK_R = 14.0  # ankle cheeks round the 608 (22 + 2 x 3)
NECK_HW = 10.0  # the cheeks' necks above the ankle: the foot's bearing cheeks swing past at |x| >= 11.5
NECK_Y = A[1] + 36.0  # SI's down slab narrows to the neck below here (the heel posts / yokes rise to ~A + 26 behind it)
CROWN_Y = (A[1] + 12.5, A[1] + 33.0)  # above the knuckle (R 11 + 1.5), below the LO motor (A + 34.75)
CROWN_BOLTS = ((0.0, A[1] + 18.5), (0.0, A[1] + 28.0))  # SA -> crown: M4 x 16, inserts in the crown
SA_CBORE = 4.0
SA_BACK = -8.5  # SA's neck: its back edge (the outboard heel post passes behind it at toe down + roll)
RIM_CHAMFER = (205.0, 255.0, 4.5)  # SI: the LO ring's inboard rim chamfered over these angles (deg round the LO axis,
                                    # 0 = forward, 90 = up): the inboard rod passes it at toe down + roll in
COL = dict(x=(-16.0, 16.0), y=(-64.0, -49.0))  # SI's tie column under the knee (> 47.5 from the knee axis); full width
COL_BOLTS = ((-10.5, -56.5), (10.5, -56.5))  # since 2026-12-12 (was +-6 in a +-12 column): room for the lead slot
# The lead channel (2026-12-12, the builder OK'd the route: assembly/pictures/thigh_shin_lead_route.png): both ankle motors'
# spade joints sit in the BAY inside the shin, under the column (x -39..16, y -92..-64, z 18..38: SK/SH outboard, SI's
# web inboard); their leads go up through the column's slot, cross the knee at its centre (free loop) and run up the
# thigh (link.LEAD_SLOT). M05's tail comes up into the bay from below its plug, M04's over the calf motor's inner face.
COL_SLOT = (-5.5, 5.5)  # x: the column becomes two posts, each with its insert (2 mm walls round the insert holes)
FENCE_T = 3.0  # SI: a wall along the web's front edge closes the bay's front (z 19 .. the web)
FENCE_Y = (-63.0, -86.0)  # y where it starts (overlapping the column) and ends (clear of the LO cup's rim)
LAP = (-80.0, -65.0)  # y span where SH's web lies under SK's bar
LAP_Z = 8.0  # SH below (z 0..8), SK above (z 8..18)
LAP_BOLTS = ((-8.0, -72.5), (8.0, -72.5))  # 2 x M4 x 16 from SH's outboard face into inserts in SK
HALF_W = 16.0

HI_J = J.Joint("calf_hi", -60.0, 60.0, spin=C.HI["spin"], m3_theta=(80.0, 120.0, 160.0, 200.0, 240.0))
LO_J = J.Joint("calf_lo", -60.0, 60.0, spin=C.LO["spin"], m3_theta=(0.0, 40.0, 80.0, 280.0, 320.0))


def slab(p0, p1, half_w, z0, z1) -> cq.Shape:
  d = (p1[0] - p0[0], p1[1] - p0[1])
  length = math.hypot(*d)
  ang = math.degrees(math.atan2(d[1], d[0]))
  return _box(0, length, -half_w, half_w, z0, z1).rotate(ORIGIN, Z, ang).translate(cq.Vector(p0[0], p0[1], 0))


def placed(f: J.Feature, m: dict) -> J.Feature:
  """A joint feature built in the motor's joint frame, placed in F (calf.place)."""
  return J.Feature(add=[C.place(s, m) for s in f.add], cut=[C.place(s, m) for s in f.cut])


def col_bolts() -> tuple[J.Feature, J.Feature]:
  """M4 x 16 from SO's outboard face (counterbored, 8 mm of plastic under the head) into inserts in SI's column."""
  so = J.Feature(cut=[h for x, y in COL_BOLTS for h in (disc(CLEAR["M4"], -1.0, SO_FACE + 1, x, y),
                                                        disc(COUNTERBORE["M4"], -1.0, SO_FACE - 8.0, x, y))])
  si = J.Feature(cut=[disc(INSERT_HOLE["M4"], SO_FACE - 0.01, SO_FACE + 9.0, x, y) for x, y in COL_BOLTS])
  return so, si


def sk() -> cq.Shape:
  hub_ext = disc(2 * HUB_R, SO_Z[1] - 0.01, SO_FACE)  # the hub's inboard face out to the flat face
  bar = _box(-HALF_W, HALF_W, LAP[1], 0.0, *SO_BAR_Z)
  lap = _box(-HALF_W, HALF_W, LAP[0], LAP[1] + 0.01, LAP_Z, SO_FACE)
  ins = J.Feature(cut=[disc(INSERT_HOLE["M4"], LAP_Z - 0.01, LAP_Z + 9.0, x, y) for x, y in LAP_BOLTS])
  return J.solid(KNEE.child_outer(), hub_ext, bar, lap, col_bolts()[0], ins)


def sh() -> cq.Shape:
  hi = (C.HI["x"], C.HI["y"])
  web = slab(hi, (-HALF_W, (LAP[0] + LAP[1]) / 2), HALF_W, 0.0, SO_FACE)
  lap = _box(-HALF_W, HALF_W, *LAP, 0.0, LAP_Z)
  holes = J.Feature(cut=[disc(CLEAR["M4"], -1.0, LAP_Z + 1, x, y) for x, y in LAP_BOLTS],
                    add=[])
  sk_room = J.Feature(cut=[_box(-HALF_W, 200.0, -200.0, 0.0, LAP_Z, SO_FACE + 1)])  # where SK sits, above the lap
  return J.solid(web, lap, placed(HI_J.parent_outer(), C.HI), holes, sk_room)


def si() -> cq.Shape:
  lo = (C.LO["x"], C.LO["y"])
  bar = _box(-HALF_W, HALF_W, -64.0, 0.0, *SI_Z)
  col = _box(*COL["x"], *COL["y"], SO_FACE, SI_Z[0] + 0.01)
  web = slab((0.0, -56.0), lo, HALF_W, SI_Z[0], SI_FACE)
  down = slab(lo, (0.0, NECK_Y), HALF_W, SI_ANKLE_Z[0], SI_FACE)
  neck = slab((0.0, NECK_Y + 6.0), A, NECK_HW, SI_ANKLE_Z[0], SI_FACE)
  cheek = disc(2 * CHEEK_R, *SI_ANKLE_Z, *A)
  crown = _box(-NECK_HW, NECK_HW, *CROWN_Y, SA_IN, SI_ANKLE_Z[0] + 0.01)
  crown_ins = J.Feature(cut=[disc(INSERT_HOLE["M4"], SA_IN - 0.01, SA_IN + INSERT_LEN["M4"] + 1.0, x, y) for x, y in CROWN_BOLTS])
  pocket = J.Feature(cut=[disc(POCKET_D, SI_ANKLE_Z[0] - 1, SI_ANKLE_Z[0] + BEARING_W, *A),  # 608 opens toward the cross
                          disc(BEARING_LIP_D, SI_ANKLE_Z[0] - 1, SI_FACE + 1, *A),
                          chamfer_cone(POCKET_D / 2, 0.6, SI_ANKLE_Z[0], into=+1).translate(cq.Vector(*A, 0))])
  slot = _box(*COL_SLOT, COL["y"][0] - 1, COL["y"][1] + 1, SO_FACE - 1, SI_Z[0])  # up to the bar's underside
  (x0, x1), (z0, z1), c = COL_SLOT, (SO_FACE - 1, SI_Z[0]), MOUTH_C + 0.02  # x edges only: the bar is the slot's roof
  inner, outer = [(x0, z0), (x1, z0), (x1, z1), (x0, z1)], [(x0 - c, z0), (x1 + c, z0), (x1 + c, z1), (x0 - c, z1)]
  mouths = [mouth_chamfer(inner, outer, y, into) for y, into in ((COL["y"][1], -1), (COL["y"][0], +1))]
  return J.solid(KNEE.child_inner(), bar, col, web, down, neck, cheek, crown, bay_fence(), placed(LO_J.parent_outer(), C.LO),
                 pocket, col_bolts()[1], crown_ins, J.Feature(cut=[_rim_chamfer(), slot, *mouths]))


def bay_fence() -> cq.Shape:
  """The wall along the front edge of SI's web (slab (0, -56) -> the LO motor), from z 19 up to the web: the bay's front."""
  lo = (C.LO["x"], C.LO["y"])
  p0 = (0.0, -56.0)
  L = math.hypot(lo[0] - p0[0], lo[1] - p0[1])
  d = ((lo[0] - p0[0]) / L, (lo[1] - p0[1]) / L)
  n = (-d[1], d[0]) if -d[1] > 0 else (d[1], -d[0])  # the web's normal toward the front (+x)
  off = HALF_W - FENCE_T / 2
  ends = [tuple(p0[i] + n[i] * off + d[i] * (y - p0[1]) / d[1] for i in (0, 1)) for y in FENCE_Y]
  return slab(ends[0], ends[1], FENCE_T / 2, SO_FACE + 1.0, SI_Z[0] + 0.01)


def _rim_chamfer() -> cq.Shape:
  """A 45-degree chamfer on the LO ring's outer rim at SI's flat face, over RIM_CHAMFER's sector only."""
  a0, a1, c = RIM_CHAMFER
  r = J.RING_R
  outside = cq.Solid.makeCylinder(r + 10.0, c + 0.01, cq.Vector(0, 0, SI_FACE - c)).cut(
    cq.Solid.makeCone(r, r - c, c + 0.01, cq.Vector(0, 0, SI_FACE - c)))
  wedge = cq.Workplane("XY").polyline([(0, 0)] + [((r + 12) * math.cos(math.radians(a)), (r + 12) * math.sin(math.radians(a)))
                                                  for a in np.linspace(a0, a1, 7)]).close().extrude(30).val().translate(cq.Vector(0, 0, SI_FACE - 15))
  return outside.intersect(wedge).translate(cq.Vector(C.LO["x"], C.LO["y"], 0))


def sa(pocket_d: float = BEARING_BORE_PETG["608"]) -> cq.Shape:
  """Outer ankle cheek: the outboard pitch 608 (pocket open toward the knuckle at z 18, retained by the step at
  z 11; the axle's head sits on its inner race inside the 19 mm hole) and a neck up the crown's outboard face."""
  cheek = disc(2 * CHEEK_R, *SA_Z, *A)
  plate = _box(SA_BACK, NECK_HW, A[1], CROWN_Y[1], *SA_Z)
  pocket = J.Feature(cut=[disc(pocket_d, SA_IN - BEARING_W, SA_IN + 1.0, *A),  # printed in PETG (ankle.py)
                          disc(BEARING_LIP_D, SA_Z[0] - 1.0, SA_IN, *A),
                          chamfer_cone(pocket_d / 2, 0.6, SA_IN, into=-1).translate(cq.Vector(*A, 0))])
  bolts = J.Feature(cut=[h for x, y in CROWN_BOLTS for h in (disc(CLEAR["M4"], SA_Z[0] - 1.0, SA_IN + 1.0, x, y),
                                                             disc(COUNTERBORE["M4"], SA_Z[0] - 1.0, SA_Z[0] + SA_CBORE, x, y))])
  return J.solid(cheek, plate, pocket, bolts)


def xt30(m: dict, jnt: J.Joint) -> cq.Shape:
  return C.place(jnt.xt30(), m)


def pieces() -> dict[str, cq.Shape]:
  return {"shin outer": sk(), "shin mount": sh(), "shin inner": si(), "shin ankle cheek": sa()}


def report(step: float = 2.0) -> tuple[list[str], list[str]]:
  """The pieces fit each other and the calf at the ankle's extremes; the whole shin (pieces, motors, cranks,
  rods, both XT30 plugs) swings against the thigh's knee end with the knee's stop blocks hit first."""
  from humanoid_cad.leg import thigh

  out, lines = [], []
  ps = pieces()
  names = list(ps)
  for i, a in enumerate(names):
    for b in names[i + 1:]:
      v = ps[a].intersect(ps[b]).Volume()
      if v > 0.05:
        out.append(f"{a} overlaps {b} ({v:.2f} mm^3)")
  xts = {"HI xt30": xt30(C.HI, HI_J), "LO xt30": xt30(C.LO, LO_J)}
  for p in (-35.0, 0.0, 20.0):
    for r in (-20.0, 0.0, 20.0):
      hi, lo = C.crank_angle(p, r)
      for a, sa in ps.items():
        for b, sb in {**C.calf_parts(lo, hi), **xts}.items():
          v = sa.intersect(sb).Volume()
          if v > 0.5:
            out.append(f"{a} hits {b} ({v:.0f} mm^3) at ankle pitch {p:+.0f}, roll {r:+.0f}")
  moving = {**ps, **C.calf_parts(), **xts}
  parent = {k: v for k, v in thigh.knee_end().items() if not k.startswith("stop")}
  parent.update(KNEE_D.stops())
  p, l, _ = J.sweep(KNEE_D, parent, moving, step, child="shin")
  return out + [f"knee: {x}" for x in p], lines + ["knee (the push-rod shin vs the thigh's knee end):"] + l
