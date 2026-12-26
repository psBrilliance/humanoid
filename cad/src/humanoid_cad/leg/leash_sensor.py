"""The leash sensor on the pelvis, 2026-12-25 (the builder: "give the leash a sensor ... sim and CAD any new parts").

The robot has no arms yet, so the leash clips to the side of the pelvis, as high as the hip-yaw motors, the nearest
the robot has to a hand at its side. The sensor tells the walk how hard the dog pulls and which way: an S-type load
cell is the arm of a swivel, free to turn round (yaw, on two 608s) and up and down (pitch, on a pin), so it always
lines up with the leash and reads the pull along it; a magnet in the yaw axle's head under an AS5600 gives the
direction. The sim trains the walk with exactly this (sim/src/humanoid/tasks/leash.py, LEASH_MOUNT = PIVOT_TORSO):
the pull acts at the swivel's centre, the sensor reads the tension and the yaw, both clipped at the stops.

Robot frame R (pelvis.py, mm): x forward, y left, z up, the left hip's yaw axis at y +65; the pelvis's outboard wall's
outer face is y 120, z 102.5..147. The left sensor is drawn; the right one is the same parts (every part is symmetric
about its own middle), turned round.

Pieces (P4-P9, in prints/pelvis/leash-sensor):
  P4  bracket (x2, the same part: one above, one turned upside down below): a flange on the wall + a tongue with a 608
      pocket, the yaw axle's two supports; each has one yaw stop (an ear beside the swivel). 2 x M4 x 16 each through
      the wall (drilled 4.5, the bracket is the drill guide) into P7's nuts.
  P5  yaw carrier: turns on the axle between the tongues; its fork holds the pitch pin (M5 x 30), and the pin's head / nylock
      meet the ears at +-YAW_STOP.
  P6  arm root: on the pitch pin; two lobes meet P5's web at the pitch stops; the load cell screws onto its neck
      (M6 stud, the hole is tapped M6 or the stud cuts its own thread).
  P7  nut plate inside the wall (four captured M4 nuts; lift the deck to fit it).
  P8  encoder cap over the axle's head: holds the AS5600 board 2 mm over the magnet.
  P9  axle spacer (x3): touches only the 608s' inner races (under the head, under the carrier, over the nut).
Bought: S-type load cell 50 kg (M6 threads) + HX711, AS5600 board + 6 x 2.5 diametric magnet, 2 x 608-2RS,
  M8 x 50 stainless socket head + M8 nylock, M5 x 30 + nylock, M6 x 16 set screw, M6 eye bolt + nut, 4 x M4 x 16
  + nuts, 2 x M3 x 8 + M3 inserts.
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, Z, disc, to_print
from humanoid_cad.leg import pelvis
from humanoid_cad.leg.hip import cyl, prism_xz
from humanoid_cad.leg.joint import _box
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import BEARING_BORE_PETG, CLEAR, INSERT_HOLE, INSERT_LEN

MAT = "PETG"
# --- where it sits (R) ---
AX = (50.0, 150.0)  # the yaw axle (x, y): 50 forward of the hip-yaw axes, 30 out from the wall
WALL_Y = pelvis.YO  # 120: the wall's outer face
FL_T = 6.0  # flange thickness (y 120..126)
FL_X = (26.0, 74.0)  # flange (and ears) along x: clear of P1's P2 pads, which poke 2.5 out of the wall at x 18..25, z < 117
Z_LO, Z_HI = 110.5, 147.0  # lower tongue's underside .. upper tongue's top (both above the hip's plugs, z <= 106.5)
Z_MEET = (Z_LO + Z_HI) / 2  # the two brackets' flanges meet here
TONGUE_T = 8.0
TONGUE_X = (34.0, 66.0)  # tongue width; its end is a half-disc round the axle
TONGUE_R = 16.0
BOLT_X = (38.0, 62.0)
BOLT_DZ = 4.75  # bolt rows this far from Z_MEET (upper bracket above, lower below)
# --- the yaw axle: 608s with their lips on the OUTER faces (so each tongue prints lip-down, the pocket open upward) ---
B608 = (22.0, 8.0, 7.0)  # OD, ID, width
LIP_T, LIP_HOLE = 1.0, 15.0  # the lip holds the outer race (r 7.5..11), clear of the inner race (r <= 6)
SPACER = (11.5, 8.4, 2.0)  # P9: OD (on the inner race only), ID, thickness
AXLE_HOLE = 8.4
# --- the carrier (P5) and the pitch pin ---
CAR_Z = (Z_LO + TONGUE_T + SPACER[2], Z_HI - TONGUE_T - 1.0)  # 120.5..138: P9 under it, its own boss on top
TOP_BOSS = (11.5, 1.0)  # d, height: up to the upper inner race (z 139)
HUB_D = 26.0
CHEEK = (7.0, 13.0)  # |v| of each cheek's inner / outer face (the slot between them is 14 wide)
PIN_U = 18.0  # pitch pin, out from the yaw axle
PIN_Z = (CAR_Z[0] + CAR_Z[1]) / 2  # 129.25
WEB_U = 11.0  # the slot's end, the pitch stops' face
# --- the arm root (P6): a prism 13 thick (v) round the pin ---
ROOT_T = 13.0
ROOT_R = 6.5  # hub radius round the pin
LOBE_R = 8.5
NECK = (20.0, 6.5)  # the load cell's face (u' from the pin), half height
PITCH_STOP = (-8.0, 35.0)  # arm down / up (deg): the leash's elevation in the sim is -5..20
YAW_STOP = 85.0  # either way from straight out
# The yaw stops: the pitch pin's head (and on the other side its nylock), |v| 13..18 outside the cheeks, meets an ear on
# each bracket: the lower bracket's ear is x 26..30.5, out to y 133.64, its corner reached by the head's outer face
# (|v| 18) at yaw 85: (x - 50) cos q + (y - 150) sin q = -18, at u ~18 (the pin). Steel on the ear's end grain.
EAR = (26.0, 30.5, 133.64)

PIVOT = (AX[0], AX[1], PIN_Z)  # the swivel's centre (R): the leash's pull acts through here


def pivot_in_torso() -> tuple[float, float, float]:
  """The pivot in the sim's torso frame (m): torso origin = centre of the hip-yaw motors (x 0, y 0, z = their output
  face + half a motor length), sim/src/humanoid/v1/mjcf.py."""
  from humanoid.v1.layout import MOTOR_CENTRE  # stdlib only (cad/README.md: Connects to)

  zt = pelvis.Z0 + MOTOR_CENTRE
  return (PIVOT[0] / 1000, PIVOT[1] / 1000, (PIVOT[2] - zt) / 1000)


# --- bought parts (envelopes for the clearance checks) ---
def cell_dims() -> tuple[float, float, float]:
  return value("leash_cell.length"), value("leash_cell.width"), value("leash_cell.thickness")


# ----------------------------------------------------------------------------------------------------------------
# Local frames. C (carrier): origin on the yaw axle at z 0, x_C = u out along the arm, y_C = v, z_C = z (R heights).
# At yaw q the carrier is C turned (90 + q) deg about z and moved to AX: yaw 0 = straight out (+y), + = toward -x.
# A (arm): C turned about the pitch pin (the y_C line at u PIN_U, z PIN_Z) by the pitch (+ = the arm's end up).
def c_to_r(s: cq.Shape, yaw: float = 0.0) -> cq.Shape:
  return s.rotate(ORIGIN, Z, 90.0 + yaw).translate(cq.Vector(AX[0], AX[1], 0))


def a_to_c(s: cq.Shape, pitch: float = 0.0) -> cq.Shape:
  return s.rotate(cq.Vector(PIN_U, 0, PIN_Z), cq.Vector(PIN_U, 1, PIN_Z), -pitch)


def _t4(yaw: float, pitch: float = 0.0, arm: bool = False) -> np.ndarray:
  """4x4 transform of the same moves (for the sweeps)."""
  from humanoid_cad.leg.hip import _rot4

  T = np.eye(4)
  if arm:
    T = _rot4((0.0, 1.0, 0.0), -pitch, (PIN_U, 0.0, PIN_Z)) @ T
  T = _rot4((0.0, 0.0, 1.0), 90.0 + yaw) @ T
  T[:3, 3] += (AX[0], AX[1], 0.0)
  return T


# --- P4: bracket ------------------------------------------------------------------------------------------------
@lru_cache(maxsize=None)
def p4_upper() -> cq.Shape:
  """The upper bracket in R: flange z Z_MEET..Z_HI on the wall, tongue on top, the +x ear under the tongue."""
  z0, z1 = Z_MEET + 0.125, Z_HI
  zt = Z_HI - TONGUE_T
  body = _box(FL_X[0], FL_X[1], WALL_Y, WALL_Y + FL_T, z0, z1)
  tongue = _box(TONGUE_X[0], TONGUE_X[1], WALL_Y + FL_T - 0.01, AX[1], zt, z1).fuse(disc(2 * TONGUE_R, zt, z1, *AX))
  body = body.fuse(tongue)
  x0, x1 = 100.0 - EAR[1], 100.0 - EAR[0]  # the upper ear is the lower one's mirror: x 74..80
  body = body.fuse(_box(x0, x1, WALL_Y + FL_T - 0.01, EAR[2], z0, z1))  # full height: it prints standing on the bed
  # the 608: pocket from the carrier's side, the lip on the outer (top) face
  body = body.cut(disc(BEARING_BORE_PETG["608"], zt - 1, z1 - LIP_T, *AX)).cut(disc(LIP_HOLE, zt - 1, z1 + 1, *AX))
  for x in BOLT_X:
    body = body.cut(cyl(CLEAR["M4"], (x, WALL_Y - 1, Z_MEET + BOLT_DZ), (x, WALL_Y + FL_T + 1, Z_MEET + BOLT_DZ)))
  for x, y in CAP_SCREWS:  # P8's two M3 inserts, from the top
    body = body.cut(disc(INSERT_HOLE["M3"], z1 - INSERT_LEN["M3"] - 0.6, z1 + 1, x, y))
  return body


def p4_lower() -> cq.Shape:
  """The same part turned upside down (180 deg about the wall's normal through the axle's x)."""
  return p4_upper().rotate(cq.Vector(AX[0], 0, Z_MEET), cq.Vector(AX[0], 1, Z_MEET), 180)


# --- P5: yaw carrier (C frame) ------------------------------------------------------------------------------------
@lru_cache(maxsize=None)
def p5_c() -> cq.Shape:
  z0, z1 = CAR_Z
  body = disc(HUB_D, z0, z1)
  r_end = (z1 - z0) / 2
  for s in (1, -1):  # cheeks: from the axle out round the pin; the end's top rounded, its bottom a 45 deg chamfer
    v0, v1 = sorted((s * CHEEK[0], s * CHEEK[1]))
    prof = [(0.0, z0), (PIN_U, z0), (PIN_U + r_end, PIN_Z)]
    prof += [(PIN_U + r_end * math.cos(math.radians(a)), PIN_Z + r_end * math.sin(math.radians(a))) for a in range(10, 91, 10)]
    prof += [(0.0, z1)]
    body = body.fuse(prism_xz(prof, v0, v1))
  body = body.fuse(disc(TOP_BOSS[0], z1 - 0.01, z1 + TOP_BOSS[1]))
  body = body.cut(_box(WEB_U, PIN_U + 20, -CHEEK[0], CHEEK[0], z0 - 1, z1 + 1))  # the slot for P6
  body = body.cut(disc(AXLE_HOLE, z0 - 1, z1 + TOP_BOSS[1] + 1))
  body = body.cut(cyl(CLEAR["M5"], (PIN_U, -CHEEK[1] - 1, PIN_Z), (PIN_U, CHEEK[1] + 1, PIN_Z)))
  return body


# --- P6: arm root (A frame = C at pitch 0) -------------------------------------------------------------------------
def _lobe_angles() -> tuple[tuple[float, float], tuple[float, float]]:
  """Each lobe's span (deg from +u toward +z): a point at LOBE_R reaches the web (u' = WEB_U - PIN_U) once it's
  within `reach` of straight back; the up lobe's leading edge gets there at the up stop, the down lobe's at the down
  stop."""
  reach = math.degrees(math.acos((PIN_U - WEB_U) / LOBE_R))
  up_lead = 180.0 - reach - PITCH_STOP[1]
  dn_lead = 180.0 + reach - PITCH_STOP[0]
  return (up_lead - 20.0, up_lead), (dn_lead, dn_lead + 20.0)


@lru_cache(maxsize=None)
def p6_a() -> cq.Shape:
  v0, v1 = -ROOT_T / 2, ROOT_T / 2
  body = cyl(2 * ROOT_R, (PIN_U, v0, PIN_Z), (PIN_U, v1, PIN_Z))
  for a0, a1 in _lobe_angles():
    pts = [(PIN_U, PIN_Z)] + [(PIN_U + LOBE_R * math.cos(math.radians(a)), PIN_Z + LOBE_R * math.sin(math.radians(a)))
                              for a in np.linspace(a0, a1, 6)]
    body = body.fuse(prism_xz(pts, v0, v1))
  nu, nh = NECK
  body = body.fuse(_box(PIN_U, PIN_U + nu, v0, v1, PIN_Z - nh, PIN_Z + nh))
  body = body.cut(cyl(CLEAR["M5"] - 0.2, (PIN_U, v0 - 1, PIN_Z), (PIN_U, v1 + 1, PIN_Z)))  # 5.3: turns on the pin
  body = body.cut(cyl(5.0, (PIN_U + nu - 13.0, 0, PIN_Z), (PIN_U + nu + 1, 0, PIN_Z)))  # M6 tap drill, 13 deep
  return body


# --- P7: nut plate (R), inside the wall ------------------------------------------------------------------------------
NUT_AF, NUT_T = 7.3, 3.5
P7_BOX = (33.0, 66.0, WALL_Y - pelvis.WALL - 6.0, WALL_Y - pelvis.WALL, 118.0, 140.0)


def bolt_points() -> list[tuple[float, float]]:
  return [(x, Z_MEET + s * BOLT_DZ) for x in BOLT_X for s in (1, -1)]


@lru_cache(maxsize=None)
def p7() -> cq.Shape:
  x0, x1, y0, y1, z0, z1 = P7_BOX
  body = _box(x0, x1, y0, y1, z0, z1)
  for x, z in bolt_points():
    body = body.cut(cyl(CLEAR["M4"], (x, y0 - 1, z), (x, y1 + 1, z)))
    nut = cq.Workplane("XZ", origin=(0, y0 + NUT_T, 0)).center(x, z).polygon(6, NUT_AF / math.cos(math.pi / 6)) \
      .extrude(NUT_T + 1).val()
    body = body.cut(nut)
  return body


# --- P8: encoder cap (R), on the upper tongue ------------------------------------------------------------------------
CAP_SCREWS = ((AX[0] - 9.0, AX[1] - 14.0), (AX[0] + 9.0, AX[1] - 14.0))
HEAD = (13.0, 8.0)  # M8 socket head: d, height
CAP_ID, CAP_R, ROOF = 17.0, 14.0, 1.5


def head_z() -> tuple[float, float]:
  z = Z_HI - LIP_T + SPACER[2]  # on P9 (on the upper inner race)
  return z, z + HEAD[1]


@lru_cache(maxsize=None)
def p8() -> cq.Shape:
  z0 = Z_HI
  ztop = head_z()[1] + 1.0  # 1 mm over the head (the magnet is flush with it)
  foot = disc(2 * CAP_R, z0, ztop + ROOF, *AX).fuse(
    _box(AX[0] - 12.0, AX[0] + 12.0, AX[1] - 19.0, AX[1], z0, ztop + ROOF))
  body = foot.cut(disc(CAP_ID, z0 - 1, ztop, *AX))
  body = body.cut(_box(AX[0] - 3.0, AX[0] + 3.0, AX[1], AX[1] + CAP_R + 1, z0 - 1, z0 + 4.0))  # the leads' way out
  for x, y in CAP_SCREWS:
    body = body.cut(disc(CLEAR["M3"], z0 - 1, ztop + ROOF + 1, x, y))
  return body


# --- P9: spacer --------------------------------------------------------------------------------------------------
def p9() -> cq.Shape:
  od, id_, t = SPACER
  return disc(od, 0.0, t).cut(disc(id_, -1, t + 1))


# --- bought parts in place (R or C / A frames) ------------------------------------------------------------------------
def bearing(z0: float) -> cq.Shape:
  od, id_, w = B608
  return disc(od, z0, z0 + w, *AX).cut(disc(id_, z0 - 1, z0 + w + 1, *AX))


B608_RACES = (12.6, 12.0)  # outer race + seals from this diameter out (fixed); inner race up to this one (turns)


def bearings() -> dict[str, cq.Shape]:
  """The 608s' outer races + seals (fixed)."""
  out = {}
  for k, z0 in (("608 upper", Z_HI - LIP_T - B608[2]), ("608 lower", Z_LO + LIP_T)):
    out[k] = bearing(z0).cut(disc(B608_RACES[0], z0 - 1, z0 + B608[2] + 1, *AX))
  return out


def inner_races_c() -> dict[str, cq.Shape]:
  """Their inner races (C frame: they turn with the axle)."""
  w = B608[2]
  return {f"608 {k} inner": disc(B608_RACES[1], z0, z0 + w).cut(disc(B608[1], z0 - 1, z0 + w + 1))
          for k, z0 in (("upper", Z_HI - LIP_T - w), ("lower", Z_LO + LIP_T))}


def axle_c() -> dict[str, cq.Shape]:
  """What turns with the carrier (C frame): the bolt + head + nut, the spacers."""
  h0, h1 = head_z()
  zb = Z_LO + LIP_T - SPACER[2]  # the lower spacer's underside = the nut's top
  out = {"M8 head": disc(HEAD[0], h0, h1), "M8 shank": disc(8.0, zb - 10.0, h0 + 0.01),
         "M8 nylock": disc(14.5, zb - 8.0, zb), "P9 head": p9().translate(cq.Vector(0, 0, h0 - SPACER[2])),
         "P9 carrier": p9().translate(cq.Vector(0, 0, CAR_Z[0] - SPACER[2])),
         "P9 nut": p9().translate(cq.Vector(0, 0, zb))}
  out.update(inner_races_c())
  return out


def pin_c() -> cq.Shape:
  """M5 x 30 (head and nylock outside the cheeks), C frame."""
  v = CHEEK[1]
  return cyl(5.0, (PIN_U, -v - 0.01, PIN_Z), (PIN_U, v + 5.0, PIN_Z)).fuse(
    cyl(8.5, (PIN_U, -v - 5.0, PIN_Z), (PIN_U, -v, PIN_Z))).fuse(cyl(9.0, (PIN_U, v, PIN_Z), (PIN_U, v + 5.0, PIN_Z)))


def cell_a() -> cq.Shape:
  L, W, T = cell_dims()
  u0 = PIN_U + NECK[0]
  return _box(u0, u0 + L, -W / 2, W / 2, PIN_Z - T / 2, PIN_Z + T / 2)


def eye_a() -> cq.Shape:
  """M6 eye bolt + nut on the cell's outer end: an envelope (shank 12 + an eye 25 across, 7 thick, upright)."""
  u0 = PIN_U + NECK[0] + cell_dims()[0]
  return cyl(10.0, (u0, 0, PIN_Z), (u0 + 12.0, 0, PIN_Z)).fuse(
    cyl(25.0, (u0 + 12.0 + 12.5, -3.5, PIN_Z), (u0 + 12.0 + 12.5, 3.5, PIN_Z)))


def tip_u() -> float:
  """Where the leash's snap hook hangs (u from the axle): the eye's middle."""
  return PIN_U + NECK[0] + cell_dims()[0] + 24.5


# ----------------------------------------------------------------------------------------------------------------
def fixed() -> dict[str, cq.Shape]:
  """Everything that doesn't turn (R): both brackets, the nut plate, the cap, the 608s' outer races (as whole
  bearings: the inner races turn with the axle, a 1 mm sweep error at most), the M4 bolts."""
  out = {"P4 upper": p4_upper(), "P4 lower": p4_lower(), "P7": p7(), "P8": p8()}
  out.update(bearings())
  for i, (x, z) in enumerate(bolt_points()):
    out[f"M4 #{i + 1}"] = cyl(4.0, (x, P7_BOX[2] - 0.5, z), (x, WALL_Y + FL_T + 4.0, z))
  return out


def yawing() -> dict[str, cq.Shape]:
  """C frame: the carrier + axle + pin."""
  out = {"P5": p5_c(), "M5 pin": pin_c()}
  out.update(axle_c())
  return out


def pitching() -> dict[str, cq.Shape]:
  """A frame: the arm root, the load cell, the eye bolt."""
  return {"P6": p6_a(), "load cell": cell_a(), "eye bolt": eye_a()}


def _bvhs(d: dict[str, cq.Shape]) -> dict:
  from humanoid_cad.leg import joint as J

  return {k: J._bvh(v) for k, v in d.items()}


def _set(objs: dict, T: np.ndarray) -> None:
  import fcl

  for o in objs.values():
    o.setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))


def _min_gap(a: dict, b: dict, skip=()) -> tuple[float, str, str]:
  from humanoid_cad.leg import joint as J

  best = (1e9, "", "")
  for ka, oa in a.items():
    for kb, ob in b.items():
      if (ka, kb) in skip:
        continue
      g = J._gap(oa, ob)
      if g < best[0]:
        best = (g, ka, kb)
  return best


def first_contact(objs_moving: dict, objs_still: dict, angles, place, skip=()) -> tuple[float | None, str]:
  """Sweep `place(angle)` over angles; the first angle where anything touches (gap < 0.05), and what."""
  for q in angles:
    place(q)
    g, a, b = _min_gap(objs_moving, objs_still, skip)
    if g < 0.05:
      return q, f"{a} -> {b}"
  return None, ""


GAP_MOVING = 1.0  # what the swivel keeps from anything it doesn't stop on
# inside a 608 the parts turning with the axle sit close to the fixed outer race by design: its own inner race (0.3), the
# spacers and the carrier's boss (on the inner race only, 0.55 inside the outer race's seal)
_AXLE_IN_608 = tuple((k, f) for k in ("608 upper inner", "608 lower inner", "P9 head", "P9 carrier", "P9 nut", "P5", "M8 shank")
                     for f in ("608 upper", "608 lower"))


def report() -> tuple[list[str], list[str]]:
  """(problems, lines): the pieces fit together and on the pelvis; the swivel turns between its stops with the stops hit
  first (yaw: P5's cheek on an ear; pitch: a P6 lobe on P5's web) and nothing else closer than GAP_MOVING; and nothing of
  it comes near the hip as the hip turns (yaw -30..+42, every pose of the swivel at its stops and in the middle)."""
  problems, lines = [], []
  F = fixed()
  # static: the pieces against each other and the pelvis
  pel = {"P1": pelvis.p1_l(), "P3": pelvis.p3()}
  for a, sa in F.items():
    for b, sb in list(F.items()) + list(pel.items()):
      if a >= b and b not in pel:
        continue
      if a.startswith("M4") and b in ("P1", "P4 upper", "P4 lower", "P7"):
        continue  # the bolts go through them (P1: drilled)
      v = sa.intersect(sb).Volume()
      if v > 1e-2:
        problems.append(f"{a} overlaps {b} by {v:.2f} mm^3")
  # the yaw sweep (arm level), both ways from straight out
  fixed_o = _bvhs({**F, **pel})
  yaw_o, arm_o = _bvhs(yawing()), _bvhs(pitching())
  moving = {**{f"{k}": o for k, o in yaw_o.items()}, **{f"{k}": o for k, o in arm_o.items()}}

  def place(yaw: float, pitch: float = 0.0) -> None:
    _set(yaw_o, _t4(yaw))
    _set(arm_o, _t4(yaw, pitch, arm=True))

  for sign in (1, -1):
    qs = [sign * q for q in np.arange(0.0, YAW_STOP + 10.01, 0.25)]
    q, what = first_contact(moving, fixed_o, qs, place)
    lines.append(f"  yaw {'+' if sign > 0 else '-'}: first contact at {q} deg ({what})")
    if q is None or abs(abs(q) - YAW_STOP) > 1.5 or not what.startswith(("P5 -> P4", "M5 pin -> P4")):
      problems.append(f"yaw stop {'+' if sign > 0 else '-'}{YAW_STOP:.0f}: first contact {q} deg, {what or 'none'}")
  # the pitch stops (yaw 0 and at both yaw stops): only a lobe on P5's web
  for yaw in (0.0, YAW_STOP - 0.5, -(YAW_STOP - 0.5)):
    _set(yaw_o, _t4(yaw))
    for sign, stop in ((1, PITCH_STOP[1]), (-1, PITCH_STOP[0])):
      qs = list(np.arange(0.0, abs(stop) + 8.01, 0.25) * sign)
      q, what = first_contact(arm_o, {**fixed_o, **yaw_o}, qs, lambda p: _set(arm_o, _t4(yaw, p, arm=True)),
                              skip=(("P6", "M5 pin"),))
      lines.append(f"  pitch {'up' if sign > 0 else 'down'} at yaw {yaw:+.1f}: first contact at {q} deg ({what})")
      if q is None or abs(q - stop) > 1.5 or what != "P6 -> P5":
        problems.append(f"pitch stop {stop:+.0f} at yaw {yaw:+.0f}: first contact {q} deg, {what or 'none'}")
  # clearances inside the range (everything but the stops' own pair, and the pin in P6's bore)
  worst = (1e9, "", "", 0.0, 0.0)
  for yaw in np.linspace(-(YAW_STOP - 5.0), YAW_STOP - 5.0, 17):  # the last 5 deg to each stop: the first-contact sweep
    for pitch in (PITCH_STOP[0] + 1.0, 0.0, 10.0, 20.0, PITCH_STOP[1] - 1.0):
      place(yaw, pitch)
      g, a, b = _min_gap(arm_o, {**fixed_o, **yaw_o}, skip=(("P6", "M5 pin"), ("P6", "P5")))
      if g < worst[0]:
        worst = (g, a, b, yaw, pitch)
      g, a, b = _min_gap(yaw_o, fixed_o, skip=_AXLE_IN_608)
      if g < worst[0]:
        worst = (g, a, b, yaw, pitch)
  lines.append(f"  inside the range, closest: {worst[1]} - {worst[2]} {worst[0]:.2f} mm (yaw {worst[3]:+.0f}, "
               f"pitch {worst[4]:+.0f})")
  if worst[0] < GAP_MOVING:
    problems.append(f"{worst[1]} comes within {worst[0]:.2f} mm of {worst[2]} (yaw {worst[3]:+.0f}, pitch {worst[4]:+.0f})")
  problems += _hip_check(lines, {k: o for k, o in fixed_o.items() if k not in pel}, place, moving)
  bb_low = min(s.BoundingBox().zmin for s in list(F.values()) + list(yawing().values()))
  lines.append(f"  lowest point (the axle's nut) z {bb_low:.1f}; pivot in the sim's torso frame "
               f"{tuple(round(v, 4) for v in pivot_in_torso())} m; the leash's eye {tip_u():.0f} mm out from the axle")
  return problems, lines


def _hip_check(lines: list[str], fixed_o: dict, place, moving: dict) -> list[str]:
  """The left hip turning in yaw (-30..+42, everything below the pelvis) and the roll link rolling (yaw 0) against the
  sensor: the fixed pieces, and the swivel at its stops and straight out (arm level, down and up)."""
  import fcl

  from humanoid_cad.leg import hip
  from humanoid_cad.leg import joint as J

  asm = hip.assembly()
  yaw_moving = {k: J._bvh(pelvis.L(s)) for k, (s, b) in asm.items() if b != "pelvis"}
  roll_moving = {k: J._bvh(pelvis.L(s)) for k, (s, b) in asm.items() if b in ("roll", "thigh")}
  poses = [(y, p) for y in (-YAW_STOP + 0.5, 0.0, YAW_STOP - 0.5) for p in (PITCH_STOP[0] + 0.5, 0.0, PITCH_STOP[1] - 0.5)]
  worst = (1e9, "", "", "")
  sensor = {**fixed_o, **moving}

  def check(objs, T, label):
    nonlocal worst
    for o in objs.values():
      o.setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
    for y, p in poses:
      place(y, p)
      g, a, b = _min_gap(objs, sensor)
      if g < worst[0]:
        worst = (g, a, b, f"{label}, swivel yaw {y:+.0f} pitch {p:+.0f}")

  for q in list(np.arange(hip.YAW.q_min, hip.YAW.q_max + 0.01, 6.0)) + [hip.YAW.q_max]:
    check(yaw_moving, hip._rot4((0.0, 0.0, 1.0), q, (0.0, pelvis.HY, 0.0)), f"hip yaw {q:+.0f}")
  ax, pt = hip.AX_ROLL
  for q in np.arange(hip.ROLL.q_min, hip.ROLL.q_max + 0.01, 5.0):
    check(roll_moving, hip._rot4(ax, q, (pt[0], pt[1] + pelvis.HY, pt[2])), f"hip roll {q:+.0f}")
  lines.append(f"  the hip vs the sensor, closest: {worst[1]} - {worst[2]} {worst[0]:.1f} mm ({worst[3]})")
  return [f"the hip's {worst[1]} comes within {worst[0]:.2f} mm of the sensor's {worst[2]} ({worst[3]})"] \
    if worst[0] < 3.0 else []


# --- parts ---------------------------------------------------------------------------------------------------------
def _r_to_print_p4() -> cq.Shape:
  """P4 lying on its tongue's outer face (the lip on the bed, the pocket open upward, the flange standing up)."""
  return to_print(p4_upper(), flip=True, material=MAT)


def _c_to_print_p5() -> cq.Shape:
  return to_print(p5_c(), flip=False, material=MAT)


def _a_to_print_p6() -> cq.Shape:
  """P6 on its side (the profile flat on the bed, the pin hole upright)."""
  return to_print(p6_a().rotate(ORIGIN, cq.Vector(1, 0, 0), 90), flip=False, material=MAT)


def _p7_print() -> cq.Shape:
  """Nut pockets up."""
  return to_print(p7().rotate(ORIGIN, cq.Vector(1, 0, 0), -90), flip=False, material=MAT)


def build() -> list[Part]:
  L, W, T = cell_dims()
  common = " PETG, 4 walls, 40% gyroid."
  return [
    Part("P4_leash_bracket", "Leash sensor bracket (x2: one on top, one upside down below)", MAT, 2, _r_to_print_p4(),
         notes=("Press a 608-2RS into each from the open side, onto the lip. On the pelvis's outboard wall, flanges "
                f"meeting at z {Z_MEET:.2f} (the robot frame): with the two clamped on, drill the wall 4.5 through their "
                "four holes (lift the deck first, fit P7 inside), then 4 x M4 x 16 from outside into P7's nuts. The "
                "upper one takes P8's two M3 inserts (the lower one's go unused). Prints on the tongue's outer face "
                "(as exported), no supports." + common)),
    Part("P5_leash_yaw_carrier", "Leash sensor yaw carrier (the swivel between the brackets)", MAT, 1, _c_to_print_p5(),
         notes=("Between the two 608s on the M8 x 50 axle (stainless, head on top, a 6 x 2.5 diametric magnet pressed "
                "into its hex socket flush): head, P9, upper 608, P5 (its boss up), P9, lower 608, P9, nylock: snug, "
                "don't crank. Its fork takes P6 on an M5 x 30 + nylock. Prints bottom down, no supports." + common)),
    Part("P6_leash_arm_root", "Leash sensor arm root (the load cell's mount on the pitch pin)", MAT, 1, _a_to_print_p6(),
         notes=("Turns on the M5 pin between P5's cheeks. Tap its neck M6 (or let an M6 x 16 set screw cut the "
                f"thread), screw the stud half into the load cell ({L:.0f} x {W:.0f} x {T:.0f} mm envelope, 50 kg, M6), "
                "then the cell onto P6 flat (the S lying flat), leads toward the wall; the M6 eye bolt + nut on the "
                "cell's outer end take the leash's snap hook. Prints on its side, no supports." + common)),
    Part("P7_leash_nut_plate", "Leash sensor nut plate (inside the pelvis wall)", MAT, 1, _p7_print(),
         notes="Four M4 nuts into the hex pockets, pockets facing into the box. Prints pockets up." + common),
    Part("P8_leash_encoder_cap", "Leash sensor encoder cap (AS5600 over the axle)", MAT, 1, to_print(p8(), flip=True,
         material=MAT),
         notes=("2 x M3 x 8 into the upper P4's inserts. The AS5600 board sits chip-down on the roof, its chip "
                "centred over the axle (inside the ring's circle; a dot of hot glue), 4 leads out the notch (3.3 V, GND, SDA, SCL to the Pi). "
                "Prints roof down." + common)),
    Part("P9_leash_axle_spacer", "Leash sensor axle spacer (x3, the 608s' inner races only)", MAT, 3, to_print(p9(),
         flip=False, material=MAT), notes="Prints flat." + common),
  ]


# --- the picture ---------------------------------------------------------------------------------------------------
COLOURS = {"P1": "#cfcfcf", "P3": "#e2e2e2", "P4 upper": "#4a7fc1", "P4 lower": "#4a7fc1", "P5": "#6fa0d8",
           "P6": "#93bde6", "P7": "#4a7fc1", "P8": "#6fa0d8", "load cell": "#b8b8b8", "eye bolt": "#6b6b6b"}
LABELS = {"P1": "pelvis (P1)", "P4 upper": "P4 bracket", "P4 lower": "P4 bracket", "P5": "P5 yaw carrier",
          "P6": "P6 arm root", "P8": "P8 encoder cap", "load cell": "load cell", "eye bolt": "leash eye"}


def placed(yaw: float = 0.0, pitch: float = 0.0, pelvis_too: bool = True) -> dict[str, cq.Shape]:
  """Everything in R with the swivel at (yaw, pitch); the pelvis cut down to the corner round the sensor."""
  out: dict[str, cq.Shape] = {}
  if pelvis_too:
    keep = _box(-30.0, 100.0, 40.0, 121.0, 100.0, 153.0)
    out["P1"], out["P3"] = pelvis.p1_l().intersect(keep), pelvis.p3().intersect(keep)
  out.update(fixed())
  out.update({k: c_to_r(s, yaw) for k, s in yawing().items()})
  out.update({k: c_to_r(a_to_c(s, pitch), yaw) for k, s in pitching().items()})
  return out


def render(out_png) -> None:
  """P4_leash_sensor_views.png: the sensor on the pelvis from the front left, from above turned 60 deg, from the
  front with the arm up at its stop."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad.leg import overview as ov

  views = [(placed(0.0, 10.0), ov.view_dir(25, 55), "from the front left (the swivel straight out, the arm 10 deg up)"),
           (placed(60.0, 0.0), (-1e-4, 0.0, 1.0), "from above (front UP): turned 60 deg back; it stops at +-85"),
           (placed(0.0, PITCH_STOP[1]), (1.0, 0.0, 0.0), f"from the front: the arm at its up stop ({PITCH_STOP[1]:.0f} deg; "
                                                       f"down stop {PITCH_STOP[0]:.0f})")]
  fig, axes = plt.subplots(1, 3, figsize=(27, 10), gridspec_kw=dict(wspace=0.03))
  fig.suptitle("Leash sensor P4-P9 (PETG) on the pelvis's left side: an S-type load cell on a swivel (yaw on 2 x 608, "
               "pitch on an M5 pin), an AS5600 over the yaw axle. Blue = printed, grey = bought / the pelvis.",
               fontsize=16)
  grey = "#9a9a9a"
  for ax, (parts, d, title) in zip(axes.flat, views):
    cols = {k: COLOURS.get(k, grey) for k in parts}
    rgb, idn, keys, ext, px = ov.raster(parts, cols, d, 0.25, shaded=True)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)
    right, up, _ = ov._basis(np.asarray(d, float))
    seen = set()
    for k, s in parts.items():
      if k not in LABELS or LABELS[k] in seen:
        continue
      seen.add(LABELS[k])
      c = s.Center()
      u, w = float(np.dot([c.x, c.y, c.z], right)), float(np.dot([c.x, c.y, c.z], up))
      ax.annotate(LABELS[k], (u, w), fontsize=11, ha="center", va="center",
                  bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=COLOURS.get(k, grey), alpha=0.85))
  fig.savefig(out_png, dpi=70, bbox_inches="tight")
  plt.close(fig)


if __name__ == "__main__":  # the check alone; the parts are built by `./cad/run build leash-sensor`
  problems, lines = report()
  print("\n".join(lines))
  print("leash sensor:", "OK" if not problems else "FAIL: " + "; ".join(problems))
