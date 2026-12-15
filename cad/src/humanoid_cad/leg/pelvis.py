"""The pelvis: both hips (130 mm apart) on one body, 2026-12-14 (the builder: "GO ahead with the pelvis"; concept OK'd).

Robot frame R (mm): x forward, y left, z up; the same heights as the hip's frame L, the left hip's yaw axis at y +65 and
the right one at y -65 (the simulator's LegLayout spacing; the two-hip clearance check of 2026-12-13 says 130 is safe for
the trained walk). The right side is the left one mirrored through y = 0, like the legs (leg/right.py: the RS01 is
mirror-symmetric, so mirrored seats fit real motors).

Pieces (P = pelvis; R = the right-hand twin):
  P1 / P1R  pelvis half (ABS, touches the yaw motor): the yaw motor's ring + cup (H8's, no vise post), the three pads
            P2 bolts up into, a floor, four walls up to the deck, bosses for the deck and the stand. Split down the middle
            (the builder, 2026-12-14: the bigger robot's pelvis will need two pieces, so prove the joint now; two 120 mm
            halves also warp less in ABS than one 240 mm box). The halves meet flat at y = 0: two upright ribs on P1 slide
            into grooves in P1R, and 4 x M4 x 16 go across, from inside P1 into inserts in P1R's seam bosses.
            Prints ring face down (z 102.5 on the bed), no supports: nothing of P1 hangs below the ring.
  P2 / P2R  6808 bearing block (PETG): H9's plate made solid up to the ring (no separate columns) with the yaw stops
            built in underneath (the builder, 2026-12-12: no separate H10 blocks). The inside is a 45 deg cone round the
            yaw link's journal, with pockets for the yaw motor's M3 heads. Prints top face down, stops up, no supports.
            3 x M4 x 16 up into P1's pad inserts (from below, the same places as H9's columns). Two notches at the
            front clear the bench vise arm H12's rails, so P2 also swaps for H9 + H10 on leg D's bench rig (fit check).
  P3        deck (PETG, one piece across both halves: the second tie between them): the battery cage (the 24 V 10 Ah brick,
            134 x 81 x 67, lying along x in the middle, leads out the back), the Pi on the left, both CAN adapters on the
            right, room for the fuses / switch / 5 V converter, lead holes down into the box. 12 x M4 into P1's bosses.

Under the pelvis only two things move above P2's top (yaw sweep -30..+42, cad check 2026-12-14): the yaw link's journal
(r 20.1) and the roll motor's plug + lead going up behind (r 77-88, up to z 106.5). P1's floor has a slot round each roll
lead's arc (the lead comes up into the box there) and one in front for the four leads that leave H7's nose.
The yaw motor is turned so its plug points forward into the box (spin 80; H8 had it outboard).
"""

from __future__ import annotations

import math
from dataclasses import replace
from functools import lru_cache

import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, Z, chamfer_cone, disc, to_print
from humanoid_cad.leg import hip
from humanoid_cad.leg import joint as J
from humanoid_cad.leg.joint import CUP_IR, RING_R, _box
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, COUNTERBORE, INSERT_HOLE, INSERT_LEN

HY = 65.0  # each hip's yaw axis from the middle (130 apart)
PYAW = replace(hip.YAW, spin=80.0)  # plug forward (22 deg inboard of straight ahead) into the box
Z0 = hip.YAW_FACE_Z  # 102.5: P1's bed face (the ring's underside) = P2's top
FLOOR_T = 4.0
TOP = 147.0  # P1's rim (the yaw motor's back is at 143)
DECK_T = 5.0
WALL = 4.0
SEAM_T = 6.0
X0, X1, YO = -96.0, 80.0, 120.0  # the box: back, front, outboard (each half y 0..120)
ROLL_ARC = (72.0, 90.5, 118.0, 248.0)  # slot round the roll plug's sweep (r 77-88.2, z <= 106.5): r from, to, angle from, to (L)
ROLL_TOP = 108.5  # ... cut up to here through everything (floor, the outboard and seam walls' bottoms, the ribs): 2 mm over it
FRONT_ARC = (62.0, 74.0, -50.0, 48.0)  # floor slot where the four leads from H7's nose come up (outside P2's r 60)
RIB = (50.0, -58.0)  # x of the two seam ribs
RIB_W, RIB_D = (8.0, 5.0), 3.0  # rib width at the root / tip, depth; the groove gets +0.3 all round
SEAM_BOLTS = tuple((x, z) for x in (62.0, -42.0) for z in (117.0, 137.0))  # M4 x 16 across the seam (x, z)
DECK_BOSSES = ((-89.0, 11.0), (-89.0, 113.0), (73.0, 11.0), (73.0, 113.0), (-30.0, 113.0), (25.0, 113.0))  # none under the
# battery; each overlaps its walls by 1+ mm (a boss just touching a wall's outer face left the STL open)
STAND = tuple((30.0, z) for z in (119.0, 139.0))  # M4 inserts in the back wall for the stand (y, z), mirrored right
BOSS_D = 12.0

# the battery (the builder, 2026-12-14: 24 V 10 Ah, 5.28 x 3.19 x 2.64 in) lying along x, leads out the FRONT end (to the
# fuses / switch / 5 V converter in the front corners)
BATT = (134.0, 81.0, 67.0)
BATT_X = (-66.0, 68.0)  # its ends (the front deck bolts' heads stand just in front of it)
CAGE_GAP, CAGE_T, CAGE_H = 1.0, 3.0, 30.0
STRAP_X, STRAP_W, STRAP_T = (-35.0, 35.0), 27.0, 2.5  # two velcro straps (25 mm) round the battery, under it in a groove
PI = ((-70.0, 15.0), (48.0, 104.0))  # Pi 3B board (85 x 56): x from, to; y from, to (left side); USB end forward
PI_HOLES = (3.5, 61.5), (3.5, 52.5)  # from the board's corner (x, y), M2.5 (the Pi 5 has the same pattern)
CAN = ((-68.0, 22.0), (-106.0, -48.0))  # both USB-CAN adapters (90 x 28 x 13) side by side, 2 apart (right side)


def L(s: cq.Shape) -> cq.Shape:
  """Left hip's frame L -> R."""
  return s.translate(cq.Vector(0, HY, 0))


def mirror(s: cq.Shape) -> cq.Shape:
  return s.mirror("XZ")


def sector(r0: float, r1: float, a0: float, a1: float, z0: float, z1: float) -> cq.Shape:
  """Annular sector about L's z axis, angles in degrees (a0 < a1)."""
  ring = disc(2 * r1, z0, z1).cut(disc(2 * r0, z0 - 1, z1 + 1))
  n = max(2, int((a1 - a0) / 5) + 1)
  pts = [(0.0, 0.0)] + [(2 * r1 * math.cos(math.radians(a)), 2 * r1 * math.sin(math.radians(a)))
                        for a in np.linspace(a0, a1, n)]
  wedge = cq.Workplane("XY", origin=(0, 0, z0 - 1)).polyline(pts).close().extrude(z1 - z0 + 2).val()
  return ring.intersect(wedge)


def _rbox(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, r: float) -> cq.Shape:
  """A box with rounded upright edges."""
  return cq.Workplane("XY", origin=(0, 0, z0)).center((x0 + x1) / 2, (y0 + y1) / 2).rect(x1 - x0, y1 - y0) \
    .extrude(z1 - z0).edges("|Z").fillet(r).val()


def _boss_up(x: float, y: float, z_from: float, d: float = BOSS_D) -> cq.Shape:
  return disc(d, z_from, TOP, x, y)


def _insert_down(x: float, y: float) -> cq.Shape:
  """M4 insert from the rim down."""
  return disc(INSERT_HOLE["M4"], TOP - INSERT_LEN["M4"] - 0.9, TOP + 1, x, y)


def floor_slots() -> cq.Shape:
  """Both hips' lead slots. The roll plug's arc (r 77-88, up to z 106.5) reaches the outboard wall (yaw -30) and crosses the
  seam (yaw +42, into the other half): that slot goes through everything up to ROLL_TOP, so the walls bridge over it.
  The front one (the four nose leads) is in the floor only."""
  r0, r1, a0, a1 = ROLL_ARC
  f0, f1, b0, b1 = FRONT_ARC
  roll = L(sector(r0, r1, a0, a1, Z0 - 1, ROLL_TOP))
  front = L(sector(f0, f1, b0, b1, Z0 - 1, Z0 + FLOOR_T + 1)).intersect(
    _box(X0 + WALL + 0.5, X1 - WALL - 0.5, -YO + WALL + 0.5, YO - WALL - 0.5, Z0 - 2, Z0 + FLOOR_T + 2))
  s = roll.fuse(front)
  return s.fuse(mirror(s))


@lru_cache(maxsize=None)
def _p1_base() -> cq.Shape:
  """P1 without the seam features (the right half is this mirrored, then gets its own seam features)."""
  z = Z0
  seat = L(hip.from_yaw(J.solid(PYAW.parent_outer())))
  body = _box(X0, X1, 0.0, YO, z, z + FLOOR_T).cut(L(disc(2 * RING_R, z - 1, z + FLOOR_T + 1)))
  for wall in (_box(X0, X1, YO - WALL, YO, z, TOP), _box(X1 - WALL, X1, 0.0, YO, z, TOP), _box(X0, X0 + WALL, 0.0, YO, z, TOP),
               _box(X0, X1, 0.0, SEAM_T, z, TOP)):
    body = body.fuse(wall)
  body = body.fuse(seat)
  for a in hip.COLUMNS:  # H8's pads over P2's three bolts
    body = body.fuse(L(_box(CUP_IR - 0.5, hip.COL_R + 8.0, -7.5, 7.5, z, z + 14.0).rotate(ORIGIN, Z, a)))
  for x, y in DECK_BOSSES:
    body = body.fuse(_boss_up(x, y, z))
  for y, zs in STAND:  # ribs inside the back wall: start above z 108 (the roll lead's arc is below), 45 deg underneath
    rib = _box(X0 + WALL - 0.5, X0 + WALL + 7.0, y - 6.0, y + 6.0, 110.0, TOP)
    wedge = hip.prism_xz([(X0 + WALL - 0.5, 102.5), (X0 + WALL + 7.0, 110.0), (X0 + WALL - 0.5, 110.0)], y - 6.0, y + 6.0)
    body = body.fuse(rib).fuse(wedge)
  body = body.cut(L(disc(2 * CUP_IR, z + 4.0, TOP + 1)))  # housing clearance (the pads and bosses reach in)
  body = body.cut(floor_slots())
  for a in hip.COLUMNS:
    x, y = hip.rs01.polar(hip.COL_R, a)
    body = body.cut(L(disc(INSERT_HOLE["M4"], z - 1, z + 9.0, x, y)))
  for x, y in DECK_BOSSES:
    body = body.cut(_insert_down(x, y))
  for y, zs in STAND:
    body = body.cut(hip.cyl(INSERT_HOLE["M4"], (X0 - 1, y, zs), (X0 + INSERT_LEN["M4"] + 0.9, y, zs)))
  return body


def _rib(grow: float = 0.0) -> cq.Shape:
  """The two upright seam keys (trapezoids) standing out of y = 0 toward -y; grow > 0 for the grooves."""
  (w0, w1), d = RIB_W, RIB_D + grow
  out = None
  for x in RIB:
    pts = [(x - w0 / 2 - grow, 0.5), (x + w0 / 2 + grow, 0.5), (x + w1 / 2 + grow, -d), (x - w1 / 2 - grow, -d)]
    r = cq.Workplane("XY", origin=(0, 0, Z0 - (1 if grow else 0))).polyline(pts).close().extrude(
      TOP - Z0 + (2 if grow else 0)).val()
    out = r if out is None else out.fuse(r)
  return out


@lru_cache(maxsize=None)
def p1_l() -> cq.Shape:
  """P1 (left half, R frame): ribs out of the seam face, M4 clearance holes across it (heads inside)."""
  body = _p1_base().fuse(_rib()).cut(floor_slots())
  for x, z in SEAM_BOLTS:
    body = body.cut(hip.cyl(CLEAR["M4"], (x, -RIB_D - 1, z), (x, SEAM_T + 1, z)))
  return body


@lru_cache(maxsize=None)
def p1_r() -> cq.Shape:
  """P1R: P1 mirrored, then grooves for P1's ribs and bosses with M4 inserts for the seam bolts."""
  body = mirror(_p1_base())
  for x, z in SEAM_BOLTS:  # upright bosses inside the seam wall, from the floor to the rim
    body = body.fuse(_box(x - 6.0, x + 6.0, -SEAM_T - 10.0, -SEAM_T + 0.5, Z0, TOP))
  body = body.cut(_rib(grow=0.3)).cut(floor_slots())
  for x, z in SEAM_BOLTS:
    body = body.cut(hip.cyl(INSERT_HOLE["M4"], (x, 1.0, z), (x, -(INSERT_LEN["M4"] + 0.9), z)))
  return body


def _stop_solids() -> list[cq.Shape]:
  """H10's two blocks without their bolt holes (they become part of P2)."""
  r0, r1, t = hip.STOP_BLOCK
  zb = hip.Y1_Z[0] + 1.0
  out = []
  for q, s in ((hip.YAW.q_max, 1), (hip.YAW.q_min, -1)):
    y0, y1 = sorted((s * hip.TAB[2], s * (hip.TAB[2] + t)))
    out.append(_box(r0, r1, y0, y1, zb, hip.P2_Z[0] + 0.5).rotate(ORIGIN, Z, q))
  return out


@lru_cache(maxsize=None)
def p2_l_frame(stops: bool = True) -> cq.Shape:
  """P2 in the left hip's frame L."""
  z0, z1 = hip.P2_Z
  body = disc(95.0, z0, Z0).fuse(disc(120.0, z0, Z0).intersect(_box(10.0, 70.0, -70.0, 70.0, z0, Z0)))  # H9's outline
  for blk in (_stop_solids() if stops else []):
    body = body.fuse(blk)
  body = body.cut(disc(hip.POCKET_6808, z0 - 1, hip.BEARING_Z[1])).cut(disc(hip.LIP_6808, z0, z1 + 0.01))
  body = body.cut(chamfer_cone(hip.POCKET_6808 / 2, 0.6, z0, into=+1))
  r_lo = hip.LIP_6808 / 2 + 0.5  # the cone starts just outside the lip's hole (overhangs 0.5 mm, printed top down)
  h = Z0 + 1 - z1
  body = body.cut(cq.Solid.makeCone(r_lo, r_lo + h, h, cq.Vector(0, 0, z1)))
  for k, v in PYAW.hardware().items():  # the yaw motor's M3 heads + washers under the ring: a pocket each
    if k.startswith("M3"):
      bb = hip.from_yaw(v).BoundingBox()
      body = body.cut(disc(9.0, bb.zmin - 1.0, Z0 + 1, (bb.xmin + bb.xmax) / 2, (bb.ymin + bb.ymax) / 2))
  for a in hip.COLUMNS:
    x, y = hip.rs01.polar(hip.COL_R, a)
    body = body.cut(disc(CLEAR["M4"], z0 - 1, Z0 + 1, x, y)).cut(disc(COUNTERBORE["M4"], z0 - 1, Z0 - 8.0, x, y))
  d = hip.arm_dims()  # leg D's bench rig: H12's two rails run under H8's post here, either side of the front column
  for s in (1, -1):   # (H9 left room between its columns): notches let P2 replace H9 + H10 on the bench as well
    y0, y1 = sorted((s * (hip.ARM_RAIL[0] - 0.5), s * (d["yo"] + 0.5)))
    body = body.cut(_box(hip.ARM_X0 - 0.5, 80.0, y0, y1, d["z0"] - 0.5, Z0 + 1))
  return body


def p2_l() -> cq.Shape:
  return L(p2_l_frame())


def p2_r() -> cq.Shape:
  return mirror(p2_l())


# --- P3: the deck --------------------------------------------------------------------------------------------------
def cage_inner() -> tuple[float, float, float, float]:
  _, ly, _ = BATT
  return (BATT_X[0] - CAGE_GAP, BATT_X[1] + CAGE_GAP, -ly / 2 - CAGE_GAP, ly / 2 + CAGE_GAP)


def deck_bolts() -> list[tuple[float, float]]:
  return [(x, s * y) for x, y in DECK_BOSSES for s in (1, -1)]


LEAD_HOLES = tuple((x0, x1, s * y0, s * y1) for x0, x1, y0, y1 in ((52.0, 70.0, 50.0, 68.0), (-88.0, -74.0, 60.0, 90.0))
                   for s in (1, -1))  # front: the 4 nose leads + the yaw lead; back: the roll lead


@lru_cache(maxsize=None)
def p3() -> cq.Shape:
  z0, z1 = TOP, TOP + DECK_T
  deck = cq.Workplane("XY", origin=(0, 0, z0)).center((X0 + X1) / 2, 0).rect(X1 - X0, 2 * YO).extrude(DECK_T) \
    .edges("|Z").fillet(8.0).val()
  cx0, cx1, cy0, cy1 = cage_inner()
  cage = _box(cx0 - CAGE_T, cx1 + CAGE_T, cy0 - CAGE_T, cy1 + CAGE_T, z1 - 0.01, z1 + CAGE_H).cut(
    _box(cx0, cx1, cy0, cy1, z1 - 1, z1 + CAGE_H + 1))
  cage = cage.cut(_box(cx1 - 0.01, cx1 + CAGE_T + 1, cy0 + 8.0, cy1 - 8.0, z1 + 0.01, z1 + CAGE_H + 1))  # front end: the leads
  deck = deck.fuse(cage)
  for x in STRAP_X:  # a groove under the battery + a slot through each side wall at the bottom: the strap can't lift
    deck = deck.cut(_box(x - STRAP_W / 2, x + STRAP_W / 2, cy0 - CAGE_T - 1, cy1 + CAGE_T + 1, z1 - 1.5, z1 + STRAP_T))
  # Pi 3B / Pi 5: four 6 mm posts, M2.5 inserts, the board 6 mm up
  (px0, px1), (py0, py1) = PI
  for hx in PI_HOLES[0]:
    for hy in PI_HOLES[1]:
      x, y = px0 + hx, py0 + hy
      deck = deck.fuse(disc(6.5, z1 - 0.01, z1 + 6.0, x, y)).cut(disc(INSERT_HOLE["M2.5"], z1 + 6.0 - INSERT_LEN["M2.5"] - 0.6, z1 + 7.0, x, y))
  # USB-CAN adapters: low rails either side of the pair locate them; a velcro patch under each holds it
  (ax0, ax1), (ay0, ay1) = CAN
  for y0, y1 in ((ay0 - 3.0, ay0 - 0.5), (ay1 + 0.5, ay1 + 3.0)):
    deck = deck.fuse(_box(ax0 + 10.0, ax1 - 10.0, y0, y1, z1 - 0.01, z1 + 6.0))
  for x, y in deck_bolts():
    deck = deck.cut(disc(CLEAR["M4"], z0 - 1, z1 + 1, x, y))
  for x0, x1, y0, y1 in LEAD_HOLES:  # lead holes down into the box
    deck = deck.cut(_rbox(x0, x1, min(y0, y1), max(y0, y1), z0 - 1, z1 + 1, 3.0))
  return deck


# --- checks --------------------------------------------------------------------------------------------------------
def report(step: float = 3.0) -> tuple[list[str], list[str]]:
  """Every pelvis piece against what moves under it (both hips, yaw -30..+42 each; roll and pitch don't reach P1/P2),
  the static hardware (yaw motor, its plug keep-out, M3 heads, 6808), and each other."""
  out, lines = [], []
  asm = hip.assembly()
  moving = {k: s for k, (s, b) in asm.items() if b != "pelvis"}
  static = {k: s for k, (s, b) in asm.items() if b == "pelvis" and k not in ("H8", "H9", "H10+", "H10-", "H12", "yaw motor",
                                                                             "yaw xt30")}
  static["yaw motor"] = hip.from_yaw(PYAW.motor())
  static["yaw xt30"] = hip.from_yaw(PYAW.xt30())
  for k, v in PYAW.hardware().items():
    if k.startswith("M3"):
      static[f"yaw {k}"] = hip.from_yaw(v)
  pieces = {"P1": p1_l(), "P1R": p1_r(), "P2": p2_l(), "P2R": p2_r()}
  sweep = {"P1": pieces["P1"], "P1R": pieces["P1R"], "P2 (no stops)": L(p2_l_frame(stops=False)), "P2R": pieces["P2R"]}
  stops = [L(b) for b in _stop_solids()]
  objs = {k: J._bvh(s) for k, s in sweep.items()}
  stop_objs = [J._bvh(b) for b in stops]
  # moving parts of the left hip (R frame) against all four pieces; the right hip is the mirror image (same gaps)
  worst, stop_gap = {}, {}
  mov = {k: J._bvh(L(s)) for k, s in moving.items()}
  import fcl
  qs = list(np.arange(hip.YAW.q_min, hip.YAW.q_max + 0.01, step)) + [hip.YAW.q_max]
  for q in qs:
    T = hip._rot4((0.0, 0.0, 1.0), q, (0.0, HY, 0.0))
    for k, o in mov.items():
      o.setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
      for pk, po in objs.items():
        g = J._gap(o, po)
        if (pk, k) not in worst or g < worst[(pk, k)][0]:
          worst[(pk, k)] = (g, q)
      for i, so in enumerate(stop_objs):
        g = J._gap(o, so)
        stop_gap.setdefault((i, k), []).append((q, g))
  for pk in sweep:
    close = sorted(((g, k, q) for (p, k), (g, q) in worst.items() if p == pk))[:3]
    lines.append(f"  {pk} vs the left hip turning (closest): " + ", ".join(f"{k} {g:.1f} mm @ yaw {q:+.0f}" for g, k, q in close))
    for g, k, q in sorted(((g, k, q) for (p, k), (g, q) in worst.items() if p == pk)):
      need = 0.0 if "xt30" in k else J.GAP_MOVING - J.MESH_TOL
      if g < need:
        out.append(f"{pk}: {k} comes within {g:.2f} mm at yaw {q:+.0f}")
  # the stops: only H5 (its tab) reaches them, and only at -30 / +42
  for i, q_stop in enumerate((hip.YAW.q_max, hip.YAW.q_min)):
    for (j, k), seq in stop_gap.items():
      if j != i:
        continue
      for q, g in seq:
        at_stop = abs(q - q_stop) < 0.01
        if k == "H5" and at_stop:
          if g > 0.3:
            out.append(f"yaw stop {q_stop:+.0f}: H5's tab doesn't reach it ({g:.2f} mm)")
        elif g <= 0.0 or (k != "H5" and g < J.GAP_MOVING - J.MESH_TOL):
          out.append(f"yaw stop {q_stop:+.0f}: {k} hits it at yaw {q:+.0f} ({g:.2f} mm)")
    lines.append(f"  yaw stop {q_stop:+.0f}: H5 at the stop {min(g for (j, k), seq in stop_gap.items() if j == i and k == 'H5' for q, g in seq if abs(q - q_stop) < 0.01):.2f} mm")
  # static: the seated motor, its plug, the M3 heads, the 6808 (left side; the right is the mirror)
  for pk in ("P1", "P2"):
    for k, s in static.items():
      v = pieces[pk].intersect(L(s)).Volume()
      if v > 1e-2 and not (pk == "P1" and k == "yaw motor" and v < 1e-1):
        out.append(f"{pk} overlaps the {k} by {v:.2f} mm^3")
  for a, b in (("P1", "P2"), ("P1", "P1R"), ("P2", "P2R"), ("P1R", "P2R")):
    v = pieces[a].intersect(pieces[b]).Volume()
    if v > 1e-2:
      out.append(f"{a} and {b} overlap by {v:.2f} mm^3")
  deck = p3()
  for pk in ("P1", "P1R"):
    v = deck.intersect(pieces[pk]).Volume()
    if v > 1e-2:
      out.append(f"P3 overlaps {pk} by {v:.2f} mm^3")
  xt = L(hip.from_yaw(PYAW.xt30())).BoundingBox()
  lines.append(f"  yaw plug keep-out (spin {PYAW.spin:.0f}): x {xt.xmin:.0f}..{xt.xmax:.0f}, y {xt.ymin:.0f}..{xt.ymax:.0f}, "
               f"z {xt.zmin:.0f}..{xt.zmax:.0f}")
  return out, lines


# --- parts ---------------------------------------------------------------------------------------------------------
P2_NOTES = ("Press a 6808-2RS (40 x 52 x 7) in from below onto the lip (the C6a pocket, 52.2). The yaw stops are the two "
            "blocks underneath: H5's tab lands on them at -30 / +42. 3 x M4 x 16 from below up into the pelvis half's pad "
            "inserts (as H9's columns). On leg D's bench rig it replaces H9 + both H10s, bolted into H8's pads the same way; "
            "the two notches at the front take H12's rails. Print the top face down (stops up), no supports, 4 walls, "
            "40% gyroid.")


def build() -> list[Part]:
  def part(name, title, body, mat, notes, flip):
    return Part(name, title, mat, 1, to_print(body, flip=flip, material=mat), notes=notes, extra={"r": body})
  sb = ", ".join(f"x {x:.0f} z {z:.0f}" for x, z in SEAM_BOLTS)
  p1_notes = ("Yaw motor front face (output down) into the ring: 6 x M3 x 12 + washers from below (as H8), XT30 pointing "
              "FORWARD (into the box). 3 M4 inserts from below in the pads (P2), 6 M4 inserts from the top in the deck "
              "bosses, 2 M4 inserts in the back wall from outside (the stand). ABS (touches the motor). Print the ring "
              "face down (as exported), no supports, 4 walls, 30% gyroid.")
  return [
    part("P1_pelvis_half_left", "Pelvis half, left (yaw motor seat + box)", p1_l(), "ABS",
         p1_notes + f" Seam: the two ribs go into P1R's grooves; 4 x M4 x 16 from inside this half ({sb}) into P1R's inserts.",
         False),
    part("P1R_pelvis_half_right", "Pelvis half, right (mirror of P1, grooves + seam inserts)", p1_r(), "ABS",
         p1_notes + " Seam: 4 M4 inserts pressed in from the seam face (horizontal).", False),
    part("P2_pelvis_6808_block_left", "Pelvis 6808 block + yaw stops, left", p2_l_frame(), "PETG", P2_NOTES, True),
    part("P2R_pelvis_6808_block_right", "Pelvis 6808 block + yaw stops, right (mirror)", mirror(p2_l_frame()), "PETG",
         P2_NOTES, True),
    part("P3_pelvis_deck", "Pelvis deck (battery cage, Pi, CAN adapters, lead holes)", p3(), "PETG",
         "12 x M4 x 12 + washers down into the halves' boss inserts (it ties the halves together). 4 M2.5 inserts in the "
         "Pi posts. The CAN adapters sit between the two low rails on velcro patches. The battery lies in the cage, leads out the open front end; two 25 mm velcro straps round it, through "
         "the slots at the bottom of the side walls. Print the bottom face down.", False),
  ]


if __name__ == "__main__":
  import sys
  from pathlib import Path

  from humanoid_cad import checks
  from humanoid_cad.paths import PRINTS

  out_dir = PRINTS / "pelvis"
  out_dir.mkdir(parents=True, exist_ok=True)
  problems, lines = report()
  print("\n".join(lines))
  print("pelvis assembly:", "OK" if not problems else "FAIL: " + "; ".join(problems))
  if "--parts" in sys.argv:
    from humanoid_cad import features
    from humanoid_cad.tolerances import DENSITY
    for p in build():
      code = p.name.split("_")[0]
      p.print_solid, where = features.label_part(p.print_solid, code)
      probs = checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid) + checks.island_problems(p)
      stl = out_dir / f"{p.name}.stl"
      cq.exporters.export(p.print_solid, str(stl))
      if checks.stl_problems(stl, p.print_solid):  # the halves' slots and cones mesh with tiny gaps: the build's repair
        checks.repair_stl(stl)
      probs += checks.stl_problems(stl, p.print_solid)
      bb = p.print_solid.BoundingBox()
      g = p.print_solid.Volume() / 1000 * DENSITY[p.material]
      print(f"{p.name:30s} {p.material:5s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f}  {g:6.1f} g  label: {where or '-'}  "
            + ("OK" if not probs else "FAIL: " + "; ".join(probs)))
