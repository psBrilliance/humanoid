"""The first finger and its bench stand, 2026-12-25 (the builder picked "First finger + test stand" to design while the
leash walks trained; docs/HAND_OPTIONS.md, Next steps 3: the sims' winner as parts to print, then bench it).

The finger is the sim's (sim/src/humanoid/hand/finger.py, a test checks the numbers match): a human-size index finger,
phalanges 45 / 26 / 22 mm, one cord curling it with moment arms 8 / 6.5 / 4.5 mm at the knuckle (MCP), middle (PIP)
and end (DIP) joints, bending 90 / 100 / 80 deg, opened by an elastic over the back of each joint; the cord comes off
our spiral spool (15 -> 5 mm over the servo's 180 deg) on one of the MG996Rs on hand.

Finger frame (mm), the sim's: the finger lies along +x from the MCP pin at the origin and curls toward -z (the palm
side); the pins run along y. On the stand y is up, so the finger curls flat over the bench and gravity doesn't bend it
(the sim has none). Each link's own frame has the pin of its base joint at the origin.

How the joints work (and why they print without supports):
- Every joint is a 3 x 16 mm steel dowel through a tongue (the middle 10.6 mm of the stack, |y| <= 5.3) on one link and
  two outer cheeks (5.6 <= |y| <= 8.5) on the other. Which link has the tongue alternates (MCP and PIP: the proximal
  phalanx; DIP: the distal), so each phalanx has the same kind at both ends and prints in two halves split at y = 0:
  tongue-ends mid-face down, cheek-ends outer-face down; every layer then sits on the one below.
- The two links are wedges round the pin: they meet on the back at 0 (the joint's straight stop) and on the palm side
  along a V through the pin at full bend (the flexion stop), face to face both times.
- The cord rides a V-groove round the tongue's rim, its centre at the sim's moment arm, so the arm stays the same at any
  angle; between the joints it runs straight in channels. The return elastic rides the same groove on the back, so it
  opens each joint with the same arm. A cord only slides where it bends, at the tongues (bare PETG here, or lined with
  PTFE tape, a bench comparison) and in the palm's 90 deg bend, the wrist's stand-in, which is lined with PTFE tube (the
  sim's friction: 90 deg of routing + each joint).
- The elastic (1 mm round elastic) is knotted on the back of one link and pinched by an M2 screw in the other: pull it
  through to set the preload, so the knuckle swings first and the outer joints wrap after it (the sim's springs, the
  closing order that matters, HAND_OPTIONS.md).
- The fingertip has a pocket on the palm side for a small 3-axis magnetic sensor board under a cast silicone pad with a
  magnet in it (G5 is the casting dam); its wires leave through the side.

Pieces (prints/hand/index-finger, prints/test-rigs/finger-stand):
  G1a/b proximal phalanx (top / bottom half), G2a/b middle, G3a/b distal; G4a/b TPU pads; G5 casting dam (finger)
  G6a/b palm block top / bottom (the MCP's cheeks, the PTFE bend, the MCP elastic's pinch), G6c TPU palm pad, G7 spiral
  spool on the MG996R's round horn, G8 base (servo pillars), G9a thumb post + G9b TPU sleeve, G10 bar (stand)
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, X, to_print
from humanoid_cad.leg.hip import cyl, prism_xz
from humanoid_cad.leg.joint import _box
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, INSERT_HOLE, INSERT_LEN

# --- the sim's finger (sim/src/humanoid/hand/finger.py; tests/test_finger.py checks these match) ----------------------
LENGTHS = (45.0, 26.0, 22.0)  # MCP -> PIP, PIP -> DIP, DIP -> tip
ARMS = (8.0, 6.5, 4.5)  # the cord's moment arm at the MCP, PIP, DIP (the elastics' too)
RANGES = (90.0, 100.0, 80.0)  # how far each joint bends
SPOOL = (15.0, 5.0)  # the spiral spool's radius, finger open -> full servo travel
TRAVEL = 180.0
PALM_Z = -12.0  # the palm's face (here the TPU pad's surface)
BAR_D, THUMB_R = 30.0, 10.0
# the sim's springs (Design.springs, .preload): N m/rad opening each joint, N m it already pushes with straight
SPRINGS = ((0.010, 0.0), (0.015, 0.020), (0.010, 0.012))

JOINTS = ("MCP", "PIP", "DIP")
TONGUE = ("proximal", "proximal", "distal")  # which link has each joint's tongue (the other has the cheeks)
LEN = {"palm": 0.0, "proximal": LENGTHS[0], "middle": LENGTHS[1], "distal": LENGTHS[2]}
BASE = {"proximal": 0, "middle": 1, "distal": 2}  # the joint at each phalanx's base
NEXT = {"palm": 0, "proximal": 1, "middle": 2}  # the joint at its far end

HALF_W = 8.5  # the finger is 17 wide
LANE_T, LANE_O, GAP = 5.3, 5.6, 0.3  # tongue |y| <= 5.3, cheeks |y| >= 5.6, 0.3 between moving faces
R_T = tuple(a + 1.5 for a in ARMS)  # tongue radius: the cord's groove bottom 0.5 inside the arm, 1 mm of rim outside
R_O = 5.5  # the outer cheeks' boss round the pin
SLOT = 0.7  # half-width of the cords' lane (cord and elastic 1.0)
H = (9.6, 8.1, 6.1)  # palm-side half-thickness at the MCP, PIP, DIP: the cord's channel at the arm + 0.8 walls
T = (10.4, 8.9, 6.9)  # back side: the tongue + 0.9
PIN_PRESS, PIN_RUN, PIN_END = 2.9, 3.3, 8.0  # 3 x 16 mm dowels: pressed into the cheeks, turning in the tongue
CORD_R, ELASTIC_R = 0.8, 0.7  # channel radii
PAD_T = 1.5  # TPU pads

# the palm block (the MCP's cheeks) and the stand
PALM_FACE, PALM_TOP, PALM_BACK = PALM_Z + PAD_T, 18.0, -62.0
CAP_Y = 8.8  # the palm block's lanes reach here; its cap (top half) and pedestal (bottom) go on beyond the finger
CAP_TOP = 20.0
TUBE_R = 1.6  # PTFE tube 2 x 3 mm
BEND = ((-20.0, 12.0), 20.0)  # the palm's 90 deg bend (centre, radius): the cord turns from -x to +z
G_XZ = (-40.0, 15.5)  # where the cord leaves the PTFE tube for the spool
O_XZ = (-50.0, 66.0)  # the servo's axis
SPOOL_LAYERS = (1.5, 2.0, 1.2, 2.0, 3.5)  # lower lip, V wall, groove bottom, V wall, upper lip (mm, from its bottom)
CORD_PLANE = SPOOL_LAYERS[0] + SPOOL_LAYERS[1] + SPOOL_LAYERS[2] / 2  # 4.1: the spool's groove above its bottom
BAR_XZ = (4.0 - BAR_D / 2, PALM_Z - BAR_D / 2)  # the sim's bar: against the palm, its front just ahead of the knuckle
THUMB_XZ = (BAR_XZ[0] - BAR_D / 2 - THUMB_R - 0.5, BAR_XZ[1])
THUMB_CORE_R = THUMB_R - PAD_T
PLATE_T = 6.0
PLATE_X, PLATE_Z = (-98.0, 100.0), (-50.0, 85.0)

# Cord runs (centre lines, xz, each link's frame): straight between the tongues' grooves, tangent to both
def _run(r0: float, r1: float, L: float, side: float = -1.0) -> tuple[tuple[float, float], tuple[float, float]]:
  nx = (r0 - r1) / L
  nz = side * math.sqrt(1 - nx * nx)
  return (r0 * nx, r0 * nz), (L + r1 * nx, r1 * nz)


def _ext(a, b, d0: float, d1: float):
  """The segment a-b lengthened by d0 before a and d1 past b."""
  a, b = np.array(a), np.array(b)
  u = (b - a) / np.linalg.norm(b - a)
  return tuple(a - d0 * u), tuple(b + d1 * u)


CORD = {
  "proximal": [_ext(*_run(ARMS[0], ARMS[1], LENGTHS[0]), 1.5, 1.5)],
  "middle": [_ext(*_run(ARMS[1], ARMS[2], LENGTHS[1]), 1.5, 1.5)],
  "distal": [((-1.5, -ARMS[2]), (4.5, -ARMS[2]), (6.0, 1.0))],  # up into the knot's pocket
}
CORD_KNOT = ((5.8, 9.3), 1.0, 1.5)  # the distal's knot pocket: x range, z, radius

# The elastics (one per joint): link, channel x0..x1, z (= the arm), exit x (up through the back), pinch screw x (the
# end that sets the preload) or None (the knotted end, on the link that carries the groove it wraps)
ELASTICS = [
  ("palm", -25.0, 0.5, ARMS[0], -25.0, -21.0),
  ("proximal", -0.5, 12.0, ARMS[0], 12.0, None),
  ("proximal", 33.0, LENGTHS[0] + 0.5, ARMS[1], 33.0, None),
  ("middle", -0.5, 11.5, ARMS[1], 11.5, 8.5),
  ("middle", 14.5, LENGTHS[1] + 0.5, ARMS[2], 14.5, 17.5),
  ("distal", -0.5, 8.0, ARMS[2], 8.0, None),
]
SCREWS = {"proximal": [(18.0, 0.5), (31.0, 0.5)], "middle": [(13.0, 0.0)], "distal": [(12.5, 1.8)]}  # M2 x 10, halves
PALM_BOLTS = [(-30.0, 5.0), (-55.0, 4.0)]  # M3 x 25 top -> bottom half (inserts)
PLATE_BOLTS = [(-25.0, 4.0), (-52.0, 4.0)]  # M3 x 12 countersunk, base -> bottom half (inserts)
SENSOR_X = 13.5  # the fingertip board's centre
SKIN = 0.8  # plastic between the board's chip and the silicone (a Hall sensor reads the magnet through it)
RECESS = (8.0, 19.0, 5.5, 1.0)  # the silicone's recess in the tip's palm face: x0, x1, half-width, depth


def _ends(link: str) -> list[tuple[int, float, bool]]:
  """(joint, its x in the link's frame, True if the link is the joint's proximal side)."""
  out = []
  if link in BASE:
    out.append((BASE[link], 0.0, False))
  if link in NEXT:
    out.append((NEXT[link], LEN[link], True))
  return out


def _ycyl(r: float, x: float, y0: float, y1: float, z: float = 0.0) -> cq.Shape:
  return cyl(2 * r, (x, y0, z), (x, y1, z))


def _zcyl(r: float, x: float, z0: float, z1: float, y: float = 0.0) -> cq.Shape:
  return cyl(2 * r, (x, y, z0), (x, y, z1))


def _sphere(r: float, x: float, y: float, z: float) -> cq.Shape:
  return cq.Solid.makeSphere(r, cq.Vector(x, y, z), angleDegrees1=-90)


def _tube(pts, r: float, y: float = 0.0) -> cq.Shape:
  """Round channel along a polyline in the xz plane."""
  s = None
  for a, b in zip(pts, pts[1:]):
    c = cyl(2 * r, (a[0], y, a[1]), (b[0], y, b[1]))
    s = c if s is None else s.fuse(c)
  for p in pts[1:-1]:
    s = s.fuse(_sphere(r, p[0], y, p[1]))
  return s


def _wedge(prox: bool, a: float, x0: float, B: float = 150.0) -> cq.Shape:
  """Where a link may be round a joint (pin at x0): the proximal side behind x = 0 on the back and behind the palm-side
  V's near face; the distal side in front of both. They touch at 0 (the backs) and at a (the V's faces)."""
  h = math.radians(a / 2)
  s, c = math.sin(h), math.cos(h)
  if prox:
    pts = [(0, 0), (0, B), (-2 * B, B), (-2 * B, -B * c), (-B * s, -B * c)]
  else:
    pts = [(0, 0), (B * s, -B * c), (2 * B, -B * c), (2 * B, B), (0, B)]
  return prism_xz([(x + x0, z) for x, z in pts], -60, 60)


def _taper(j0: int, j1: int, L: float, xa: float, xb: float) -> list[tuple[float, float]]:
  def h(x):
    return H[j0] + (H[j1] - H[j0]) * x / L

  def t(x):
    return T[j0] + (T[j1] - T[j0]) * x / L

  return [(xa, -h(xa)), (xb, -h(xb)), (xb, t(xb)), (xa, t(xa))]


def top_z(link: str, x: float) -> float:
  """The back's height at x (each link's frame)."""
  if link == "proximal":
    return T[0] + (T[1] - T[0]) * x / LENGTHS[0]
  if link == "middle":
    return T[1] + (T[2] - T[1]) * x / LENGTHS[1]
  if link == "distal":
    return T[2] + (4.9 - T[2]) * min(x, 17.0) / 17.0
  return PALM_TOP


def palm_z(link: str, x: float) -> float:
  """The palm-side face's height at x (negative)."""
  if link == "proximal":
    return -(H[0] + (H[1] - H[0]) * x / LENGTHS[0])
  if link == "middle":
    return -(H[1] + (H[2] - H[1]) * x / LENGTHS[1])
  if link == "distal":
    return -H[2]
  return PALM_FACE


def _profile(link: str) -> list[tuple[float, float]]:
  if link == "proximal":
    return _taper(0, 1, LENGTHS[0], -14.0, LENGTHS[0] + 15.0)
  if link == "middle":
    return _taper(1, 2, LENGTHS[1], -12.0, LENGTHS[1] + 12.0)
  if link == "distal":  # flat palm side, the back falling to a round tip
    pts = [(-10.0, -H[2]), (17.0, -H[2])]
    pts += [(17.0 + 5.0 * math.cos(a), -0.6 + 5.5 * math.sin(a)) for a in np.radians(np.linspace(-80, 90, 18))]
    pts += [(-10.0, T[2] + (T[2] - 4.9) * 10.0 / 17.0)]
    return pts
  return [(PALM_BACK, PALM_FACE), (8.0, PALM_FACE), (8.0, PALM_TOP), (PALM_BACK, PALM_TOP)]


def _vgroove(j: int, x0: float) -> cq.Shape:
  """The cords' groove round a tongue's rim: 1.4 wide at the bottom (the arm - 0.5), its sides at 45 deg."""
  r0, r1 = ARMS[j] - 0.5, R_T[j] + 0.5
  w1 = SLOT + (r1 - r0)
  prof = [(r0, -SLOT), (r1, -w1), (r1, w1), (r0, SLOT)]
  return cq.Workplane("XY").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)).val().translate(cq.Vector(x0, 0, 0))


def _sweep(j: int, x0: float, prox: bool) -> cq.Shape:
  """The lane the other link's straight cord run sweeps through this link as the joint bends (the run leaves the
  tongue's groove tangentially, and near the pin it passes where this link's palm side is). Two tangents to the groove
  a few degrees apart pass within a fraction of a mm of each other near it: 15 deg spare at each end keeps the cord
  ~1 mm off the slot's edges."""
  r, sp = ARMS[j], math.radians(15)
  ths = np.linspace(-sp, math.radians(RANGES[j]) + sp, 60)
  if prox:
    def tp(t):
      return np.array([-r * math.sin(t), -r * math.cos(t)])

    def dr(t):
      return np.array([math.cos(t), -math.sin(t)])
  else:
    def tp(t):
      return np.array([r * math.sin(t), -r * math.cos(t)])

    def dr(t):
      return np.array([-math.cos(t), -math.sin(t)])
  pts = [tp(t) for t in ths] + [tp(ths[-1]) + 40 * dr(ths[-1]), tp(ths[0]) + 40 * dr(ths[0])]
  return prism_xz([(p[0] + x0, p[1]) for p in pts], -SLOT, SLOT).cut(_ycyl(r - 0.5, x0, -2, 2))


@lru_cache(maxsize=None)
def link(name: str) -> cq.Shape:
  """A whole link (both halves), in its own frame."""
  half = CAP_Y if name == "palm" else HALF_W
  s = prism_xz(_profile(name), -half, half)
  for j, x0, prox in _ends(name):
    s = s.intersect(_wedge(prox, RANGES[j], x0))
  for j, x0, prox in _ends(name):
    if TONGUE[j] == name:
      s = s.cut(_ycyl(R_O + GAP, x0, LANE_T, 12)).cut(_ycyl(R_O + GAP, x0, -12, -LANE_T))
      s = s.fuse(_ycyl(R_T[j], x0, -LANE_T, LANE_T))
    else:
      s = s.cut(_ycyl(R_T[j] + GAP, x0, -LANE_O, LANE_O))
      s = s.fuse(_ycyl(R_O, x0, LANE_O, half)).fuse(_ycyl(R_O, x0, -half, -LANE_O))
  if name == "palm":
    y0 = plate_top()
    cap = prism_xz([(PALM_BACK, PALM_FACE), (6.0, PALM_FACE), (6.0, PALM_TOP), (PALM_BACK, PALM_TOP)], CAP_Y, CAP_TOP)
    ped = prism_xz([(PALM_BACK, PALM_FACE), (6.0, PALM_FACE), (6.0, PALM_TOP), (PALM_BACK, PALM_TOP)], y0, -CAP_Y)
    s = s.fuse(cap).fuse(ped)
  # pins
  for j, x0, prox in _ends(name):
    if TONGUE[j] == name:
      s = s.cut(_ycyl(PIN_RUN / 2, x0, -LANE_T - 1, LANE_T + 1))
    else:
      s = s.cut(_ycyl(PIN_PRESS / 2, x0, -PIN_END - 0.1, PIN_END + 0.1))
  # the cords: groove round each tongue, the flexor's straight runs, the elastics
  for j, x0, prox in _ends(name):
    s = s.cut(_sweep(j, x0, prox))  # both links: each one's straight run swings through the other's palm side
    if TONGUE[j] == name:
      s = s.cut(_vgroove(j, x0))
  for line in CORD.get(name, []):
    s = s.cut(_tube(list(line), CORD_R))
  if name == "distal":
    (xa, xb), z, r = CORD_KNOT
    s = s.cut(cyl(2 * r, (xa, 0, z), (xb, 0, z)))
  for lk, x0, x1, z, xe, xp in ELASTICS:
    if lk != name:
      continue
    s = s.cut(_tube([(x0, z), (x1, z)], ELASTIC_R)).cut(_zcyl(0.9, xe, z - 0.5, top_z(name, xe) + 2))
    if xp is not None:  # M2 pinch screw, self-tapping from the back
      s = s.cut(_zcyl(0.8, xp, z - 2.5, top_z(name, xp) + 2))
  if name == "palm":
    s = _palm_features(s)
  if name in SCREWS:  # M2 x 10 holding the halves: head in the top half
    for x, z in SCREWS[name]:
      s = s.cut(_ycyl(1.1, x, 0, HALF_W + 1, z)).cut(_ycyl(2.0, x, HALF_W - 1.6, HALF_W + 1, z))
      s = s.cut(_ycyl(0.8, x, -6.0, 0.01, z))
  if name == "distal":
    s = s.cut(_sensor_pocket())
  return s


def pocket_z() -> tuple[float, float]:
  """The board's pocket, z: chip side down (toward the palm), SKIN of plastic under it, the silicone's recess below."""
  z0 = -H[2] + RECESS[3] + SKIN
  return z0, z0 + value("fingertip_board.thickness")


def _sensor_pocket() -> cq.Shape:
  """The fingertip board, shut inside the tip (half its pocket in each half: lay it in, close the halves): chip down,
  SKIN of plastic under it, then the silicone pad with its magnet, cast into a recess on the palm face (G5 holds the
  silicone while it cures). The pocket's roof in each half comes to a 45 deg ridge, so it prints without a flat
  ceiling. Wires out of the bottom half's side."""
  L, W = value("fingertip_board.length") + 0.4, value("fingertip_board.width") + 0.4
  z0, z1 = pocket_z()
  x0, x1 = SENSOR_X - L / 2, SENSOR_X + L / 2
  zm, ridge = (z0 + z1) / 2, W / 2 + (z1 - z0) / 2
  p = _box(x0, x1, -W / 2, W / 2, z0, z1)
  for sgn in (1, -1):
    tent = [(x0, sgn * (W / 2 - 0.01), z0), (x0, sgn * ridge, zm), (x0, sgn * (W / 2 - 0.01), z1)]
    w = cq.Wire.makePolygon([cq.Vector(*v) for v in tent + tent[:1]])
    p = p.fuse(cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), cq.Vector(x1 - x0, 0, 0)))
  rx0, rx1, rw, rd = RECESS
  p = p.fuse(_box(rx0, rx1, -rw, rw, -H[2] - 2, -H[2] + rd))
  return p.fuse(_ycyl(1.2, SENSOR_X - 3.5, -HALF_W - 1, 0, zm))


def _palm_features(s: cq.Shape) -> cq.Shape:
  # the PTFE tube's channel: straight in from the knuckle, a quarter turn up, straight on to the exit (one smooth
  # bend, not short cylinders strung together: those leave hairline gaps in the STL)
  (cx, cz), r = BEND
  s = s.cut(cyl(2 * TUBE_R, (-7.5, 0, -ARMS[0]), (cx, 0, cz - r)))
  ring = cq.Face.makeFromWires(cq.Wire.makeCircle(TUBE_R, cq.Vector(cx, 0, cz - r), cq.Vector(1, 0, 0)))
  s = s.cut(cq.Solid.revolve(ring, 90.0, cq.Vector(cx, 0, cz), cq.Vector(cx, 1, cz)))
  s = s.cut(cyl(2 * TUBE_R, (cx - r, 0, cz), (G_XZ[0], 0, G_XZ[1])))
  s = s.cut(_zcyl(CORD_R, G_XZ[0], G_XZ[1] - 0.5, G_XZ[1] + 1.2))
  s = s.cut(cq.Solid.makeCone(CORD_R, 3.0, PALM_TOP + 0.2 - (G_XZ[1] + 0.8), cq.Vector(G_XZ[0], 0, G_XZ[1] + 0.8),
                              cq.Vector(0, 0, 1)))
  for x, z in PALM_BOLTS:  # M3 x 25 from the top (head on the top face): through the top half, into an insert below
    s = s.cut(_ycyl(CLEAR["M3"] / 2, x, 0, CAP_TOP + 1, z))
    s = s.cut(_ycyl(INSERT_HOLE["M3"] / 2, x, -INSERT_LEN["M3"] - 1.0, 0.01, z))
  y0 = plate_top()
  for x, z in PLATE_BOLTS:  # M3 x 12 countersunk up through the base
    s = s.cut(_ycyl(INSERT_HOLE["M3"] / 2, x, y0 - 0.01, y0 + INSERT_LEN["M3"] + 1.0, z))
  return s


# --- halves ---------------------------------------------------------------------------------------------------------
def half(name: str, top: bool) -> cq.Shape:
  """The top (y >= 0) or bottom half of a link, in the link's frame."""
  y0, y1 = (0.0, 200.0) if top else (-200.0, 0.0)
  return link(name).intersect(_box(-300, 300, y0, y1, -300, 300))


# --- the stand ------------------------------------------------------------------------------------------------------
def servo() -> dict[str, float]:
  keys = ("case_length", "case_width", "tab_holes_long", "tab_holes_across", "shaft_from_end", "tab_under", "horn_top")
  return {k: value(f"mg996r.{k}") for k in keys}


def servo_y() -> tuple[float, float, float]:
  """(the servo's bottom, its tabs' underside, the horn's top), y: the spool's groove is the cord's plane, y = 0."""
  sv = servo()
  horn = -CORD_PLANE
  bottom = horn - sv["horn_top"]
  return bottom, bottom + sv["tab_under"], horn


def plate_top() -> float:
  return servo_y()[0] - 1.0  # the servo hangs on its tabs 1 mm over the base


def servo_x() -> tuple[float, float, list[float]]:
  """The case's rear and front x and its tab holes' x (the shaft at the front end, under the spool)."""
  sv = servo()
  front = O_XZ[0] + sv["shaft_from_end"]
  rear = front - sv["case_length"]
  mid = (front + rear) / 2
  return rear, front, [mid - sv["tab_holes_long"] / 2, mid + sv["tab_holes_long"] / 2]


@lru_cache(maxsize=None)
def base() -> cq.Shape:
  """G8: the base plate, the servo's two pillars (M4 inserts under its tabs), holes for the palm block and thumb post."""
  y0 = plate_top()
  s = _box(PLATE_X[0], PLATE_X[1], y0 - PLATE_T, y0, PLATE_Z[0], PLATE_Z[1])
  sv = servo()
  rear, front, holes = servo_x()
  tab_y = servo_y()[1]
  for x, (xa, xb) in zip(holes, ((holes[0] - 4.5, rear - 0.6), (front + 0.6, holes[1] + 4.5))):
    s = s.fuse(_box(xa, xb, y0 - 0.1, tab_y, O_XZ[1] - 10, O_XZ[1] + 10))
    for dz in (-sv["tab_holes_across"] / 2, sv["tab_holes_across"] / 2):
      s = s.cut(_ycyl(INSERT_HOLE["M4"] / 2, x, tab_y - INSERT_LEN["M4"] - 1, tab_y + 0.1, O_XZ[1] + dz))
  for (x, z), m, head in [(p, "M3", 6.3) for p in PLATE_BOLTS] + [(THUMB_XZ, "M4", 8.4)]:  # countersunk from below
    s = s.cut(_ycyl(CLEAR[m] / 2, x, y0 - PLATE_T - 1, y0 + 1, z)).cut(_csink(x, z, y0 - PLATE_T, head, CLEAR[m]))
  return s


def _csink(x: float, z: float, y: float, head: float, hole: float) -> cq.Shape:
  """A 90 deg countersink opening downward at height y (it prints as a 45 deg cone, no ceiling)."""
  h = (head - hole) / 2
  return cq.Solid.makeCone(head / 2 + 0.2, hole / 2, h + 0.2, cq.Vector(x, y - 0.2, z), cq.Vector(0, 1, 0))


@lru_cache(maxsize=None)
def thumb_post() -> cq.Shape:
  """G9a: the sim's thumb (fixed, behind the bar), under a TPU sleeve; screws down with an M4 (insert in its foot)."""
  x, z = THUMB_XZ
  y0 = plate_top()
  s = cyl(2 * THUMB_CORE_R, (x, y0, z), (x, 15.0, z))
  return s.cut(_ycyl(INSERT_HOLE["M4"] / 2, x, y0 - 0.01, y0 + INSERT_LEN["M4"] + 0.5, z))


@lru_cache(maxsize=None)
def thumb_sleeve() -> cq.Shape:
  x, z = THUMB_XZ
  return cyl(2 * THUMB_R, (x, -22.0, z), (x, 15.0, z)).cut(cyl(2 * THUMB_CORE_R + 0.3, (x, -23, z), (x, 16, z)))


@lru_cache(maxsize=None)
def bar() -> cq.Shape:
  """G10: the 30 mm bar (a leash handle) the finger closes on, free on the base; a cord through two holes above and
  below the finger makes a bridle for the luggage scale (turn the bar to pull another way)."""
  x, z = BAR_XZ
  y0 = plate_top()
  s = cyl(BAR_D, (x, y0, z), (x, CAP_TOP, z)).cut(cyl(BAR_D - 5, (x, y0 - 1, z), (x, CAP_TOP + 1, z)))
  for y in (-22.0, 14.0):
    s = s.cut(cyl(4.0, (x, y, z - BAR_D), (x, y, z + BAR_D)))
  return s


@lru_cache(maxsize=None)
def palm_pad() -> cq.Shape:
  """G6c: TPU on the palm's face (the sim's grip friction, 0.7), round the finger's base."""
  y0 = plate_top()
  s = _box(-48.0, -5.0, y0 + 6, CAP_TOP - 2, PALM_Z, PALM_FACE)
  return s.cut(_box(-11.5, 0, -CAP_Y - 0.4, CAP_Y + 0.4, PALM_Z - 1, PALM_FACE + 1))


def pad_span(name: str) -> tuple[float, float]:
  """Where the pad on a phalanx's palm face starts and ends (x, its frame): 2 mm short of each crease (the V)."""
  j0, j1 = BASE[name], NEXT[name]
  xa = H[j0] * math.tan(math.radians(RANGES[j0] / 2)) + 2.0
  xb = LEN[name] - H[j1] * math.tan(math.radians(RANGES[j1] / 2)) - 2.0
  return xa, xb


def pad(name: str) -> cq.Shape:
  """G4a/b: a TPU strip for the proximal or middle phalanx's palm face (flat, as it prints)."""
  xa, xb = pad_span(name)
  L = math.hypot(xb - xa, palm_z(name, xb) - palm_z(name, xa))
  return _box(0, L, -HALF_W + 0.5, HALF_W - 0.5, 0, PAD_T)


def pad_on(name: str) -> np.ndarray:
  """Placement of pad(name) on its phalanx (link frame): its top face on the palm face."""
  xa, xb = pad_span(name)
  za, zb = palm_z(name, xa), palm_z(name, xb)
  a = math.atan2(zb - za, xb - xa)
  c, s_ = math.cos(a), math.sin(a)
  M = np.eye(4)
  M[:3, :3] = np.array([[c, 0, -s_], [0, 1, 0], [s_, 0, c]])
  M[:3, 3] = np.array([xa, 0, za]) - M[:3, :3] @ np.array([0, 0, PAD_T])
  return M


def dam() -> cq.Shape:
  """G5: the casting dam: a frame round the tip's recess (tip frame), taped on while the silicone cures: the pad
  fills the recess and stands PAD_T proud. Its inner edge is the recess's."""
  rx0, rx1, rw, _ = RECESS
  z0 = -H[2]
  outer = _box(rx0 - 2, rx1 + 2, -rw - 2, rw + 2, z0 - PAD_T, z0)
  return outer.cut(_box(rx0, rx1, -rw, rw, z0 - PAD_T - 1, z0 + 1))


# --- the spiral spool -----------------------------------------------------------------------------------------------
def spool_p(th: float) -> float:
  """The cord's moment arm on the spool at servo angle th (rad): the sim's Spool(15, 5) over 180 deg, 15 before, 5 after."""
  t = min(max(th, 0.0), math.pi)
  return SPOOL[0] + (SPOOL[1] - SPOOL[0]) * t / math.pi


def cord_line(th: float) -> tuple[np.ndarray, float]:
  """The cord's centre line in the spool's frame (u = x - O_x, v = z - O_z at servo angle 0; the spool turns +th) at
  servo angle th: unit normal n and offset c (n . q = c), from G to its tangent point, at the arm from the axis."""
  g = np.array(G_XZ) - np.array(O_XZ)
  c, s = math.cos(-th), math.sin(-th)
  gs = np.array([c * g[0] - s * g[1], s * g[0] + c * g[1]])
  D, psi = float(np.hypot(*gs)), math.atan2(gs[1], gs[0])
  al = psi + math.acos(spool_p(th) / D)
  return np.array([math.cos(al), math.sin(al)]), spool_p(th)


def _clip(poly: list[np.ndarray], n: np.ndarray, c: float) -> list[np.ndarray]:
  """Keep the part of a convex polygon with n . q <= c."""
  out = []
  for i, a in enumerate(poly):
    b = poly[(i + 1) % len(poly)]
    da, db = float(n @ a) - c, float(n @ b) - c
    if da <= 0:
      out.append(a)
    if da * db < 0:
      out.append(a + (b - a) * (da / (da - db)))
  return out


def _meet(t0: float, t1: float, off: float) -> np.ndarray:
  n1, c1 = cord_line(t0)
  n2, c2 = cord_line(t1)
  return np.linalg.solve(np.array([n1, n2]), np.array([c1 + off, c2 + off]))


def spool_curve(off: float, n: int = 260, m: int = 360) -> list[np.ndarray]:
  """The spool's outline in its frame: inside every line the cord takes from G (each moved `off` outward), so the cord
  leaving it for G has exactly the sim's arm at every servo angle (-20 .. 240 deg; a chord closes the side the cord
  never touches). Sampled every 360/m deg round the axis, so outlines at different offsets match point for point."""
  poly = [np.array(p, float) for p in ((-60, -60), (60, -60), (60, 60), (-60, 60))]
  for th in np.linspace(math.radians(-20), math.radians(240), n):
    nn, c = cord_line(th)
    poly = _clip(poly, nn, c + off)
  qa, qb = _meet(math.radians(-20), math.radians(-19), off), _meet(math.radians(239), math.radians(240), off)
  nc = np.array([qb[1] - qa[1], qa[0] - qb[0]])
  nc = nc / np.linalg.norm(nc) * (1 if nc @ qa > 0 else -1)
  poly = _clip(poly, nc, float(nc @ qa))
  out = []
  for phi in np.linspace(0, 2 * math.pi, m, endpoint=False):
    d = np.array([math.cos(phi), math.sin(phi)])
    best = None
    for i, a in enumerate(poly):  # the ray from the axis meets the convex outline once
      b = poly[(i + 1) % len(poly)]
      M = np.array([d, a - b]).T
      if abs(np.linalg.det(M)) < 1e-12:
        continue
      t, s = np.linalg.solve(M, a)
      if t > 0 and -1e-9 <= s <= 1 + 1e-9:
        best = t if best is None else min(best, t)
    out.append(d * best)
  return out


def _wire(pts2: list[np.ndarray], y: float) -> cq.Wire:
  vs = [cq.Vector(O_XZ[0] + p[0], y, O_XZ[1] + p[1]) for p in pts2]
  return cq.Wire.makePolygon(vs + [vs[0]])


@lru_cache(maxsize=None)
def spool() -> cq.Shape:
  """G7 at servo angle 0, finger frame (its bottom on the horn's top, y = -CORD_PLANE)."""
  lip, bot = spool_curve(1.5), spool_curve(-0.5)
  y = -CORD_PLANE
  ys = np.cumsum((y,) + SPOOL_LAYERS)
  solids = [cq.Solid.makeLoft([_wire(lip, ys[0]), _wire(lip, ys[1])], True),
            cq.Solid.makeLoft([_wire(lip, ys[1]), _wire(bot, ys[2])], True),
            cq.Solid.makeLoft([_wire(bot, ys[2]), _wire(bot, ys[3])], True),
            cq.Solid.makeLoft([_wire(bot, ys[3]), _wire(lip, ys[4])], True),
            cq.Solid.makeLoft([_wire(lip, ys[4]), _wire(lip, ys[5])], True)]
  s = solids[0]
  for o in solids[1:]:
    s = s.fuse(o)
  s = s.clean()
  ox, oz = O_XZ
  s = s.cut(_ycyl(CLEAR["M3"] / 2, ox, ys[0] - 1, ys[-1] + 1, oz)).cut(_ycyl(3.15, ox, ys[-1] - 3.0, ys[-1] + 1, oz))
  # the cord's anchor: from the groove (where it leaves at -12 deg) in to a well the knot sits in, open on top
  n, c = cord_line(math.radians(-12))
  q = np.linalg.solve(np.array([n, cord_line(math.radians(-11))[0]]), np.array([c - 0.5, cord_line(math.radians(-11))[1] - 0.5]))
  u = q / np.linalg.norm(q)
  well = u * 9.0
  s = s.cut(cyl(1.4, (ox + q[0] * 1.05, 0, oz + q[1] * 1.05), (ox + well[0], 0, oz + well[1])))
  s = s.cut(_ycyl(1.75, ox + well[0], -1.5, ys[-1] + 1, oz + well[1]))
  return s


# --- poses ----------------------------------------------------------------------------------------------------------
def _ry(deg: float, x0: float = 0.0) -> np.ndarray:
  """Bending about the y axis through (x0, 0, 0): + curls (+x toward -z)."""
  a = math.radians(deg)
  c, s = math.cos(a), math.sin(a)
  R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
  M = np.eye(4)
  M[:3, :3] = R
  M[:3, 3] = np.array([x0, 0, 0]) - R @ np.array([x0, 0, 0])
  return M


def _tx(x: float) -> np.ndarray:
  M = np.eye(4)
  M[0, 3] = x
  return M


def poses(q: tuple[float, float, float]) -> dict[str, np.ndarray]:
  """Each link's placement (link frame -> finger frame) with the joints bent q (deg)."""
  p = _ry(q[0])
  m = p @ _tx(LENGTHS[0]) @ _ry(q[1])
  d = m @ _tx(LENGTHS[1]) @ _ry(q[2])
  return {"palm": np.eye(4), "proximal": p, "middle": m, "distal": d}


def place(s: cq.Shape, M: np.ndarray) -> cq.Shape:
  """s moved by the rigid placement M (4 x 4)."""
  from OCP.gp import gp_Trsf

  t = gp_Trsf()
  t.SetValues(*[float(v) for v in M[:3].ravel()])
  return s.moved(cq.Location(t))


# --- the check ------------------------------------------------------------------------------------------------------
PARENT = ("palm", "proximal", "middle")
CHILD = ("proximal", "middle", "distal")
STAND = ("bar", "thumb", "base", "spool")


def stand() -> dict[str, cq.Shape]:
  """The stand's pieces (finger frame) the finger must keep clear of, apart from the palm it hangs on."""
  return {"bar": bar(), "thumb": thumb_post().fuse(thumb_sleeve()), "base": base(), "spool": spool()}


def _bvhs(d: dict[str, cq.Shape]) -> dict:
  from humanoid_cad.leg import joint as J

  return {k: J._bvh(v) for k, v in d.items()}


def _set(o, M: np.ndarray) -> None:
  import fcl

  o.setTransform(fcl.Transform(M[:3, :3], M[:3, 3]))


def _pose_all(objs: dict, q) -> None:
  P = poses(q)
  for k, o in objs.items():
    _set(o, P[k])


def _gap(a, b) -> float:
  from humanoid_cad.leg import joint as J

  return J._gap(a, b)


def cord_path(q, elastic: int | None = None) -> list[np.ndarray]:
  """The flexor's centre line (or elastic `elastic`'s, 0..2), finger frame, with the joints at q (deg): the palm's run,
  a wrap round each tongue's groove at the arm, the straight runs between."""
  P = poses(q)

  def tf(link, p):
    v = P[link] @ np.array([p[0], 0.0, p[1], 1.0])
    return v[:3]

  def arc(link_parent, x0, r, a0, a1, n=12):  # a point on the circle round a pin, angles in the parent's frame
    return [tf(link_parent, (x0 + r * math.cos(a), r * math.sin(a))) for a in np.linspace(a0, a1, n)]

  pts: list[np.ndarray] = []
  if elastic is None:
    pts.append(tf("palm", (-12.0, -ARMS[0])))
    runs = {"proximal": _run(ARMS[0], ARMS[1], LENGTHS[0]), "middle": _run(ARMS[1], ARMS[2], LENGTHS[1])}
    for j in range(3):
      par, ch = PARENT[j], CHILD[j]
      x0, r = LEN[par], ARMS[j]
      a_in = -math.pi / 2 if par == "palm" else math.atan2(runs[par][1][1], runs[par][1][0] - LEN[par])
      # the child's run starts on the circle; in the parent's frame it sits q[j] further round (curling = -angle)
      start = runs[ch][0] if ch in runs else (0.0, -ARMS[2])
      a_out = math.atan2(start[1], start[0]) - math.radians(q[j])
      pts += arc(par, x0, r, a_in, a_out)
    pts += [tf("distal", (4.5, -ARMS[2])), tf("distal", (6.0, 1.0))]
    return pts
  j = elastic
  par, ch = PARENT[j], CHILD[j]
  x0, r = LEN[par], ARMS[j]
  far_par = {"palm": -21.0, "proximal": 33.0, "middle": 14.5}[par]
  far_ch = {"proximal": 12.0, "middle": 11.5, "distal": 8.0}[ch]
  pts.append(tf(par, (far_par, r)))
  pts += arc(par, x0, r, math.pi / 2, math.pi / 2 - math.radians(q[j]))
  pts.append(tf(ch, (far_ch, r)))
  return pts


def _capsules(pts: list[np.ndarray], r: float) -> list:
  import fcl

  out = []
  for a, b in zip(pts, pts[1:]):
    d = b - a
    L = float(np.linalg.norm(d))
    if L < 1e-6:
      continue
    z = d / L
    x = np.cross(z, [0, 1, 0]) if abs(z[1]) < 0.9 else np.cross(z, [1, 0, 0])
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(z, x), z]).T
    out.append(fcl.CollisionObject(fcl.Capsule(r, L), fcl.Transform(R, (a + b) / 2)))
  return out


def _first(objs, a: str, b: str, j: int, qs) -> tuple[float | None, float]:
  """Sweep joint j over qs (the others straight): the first angle where links a and b touch (gap < 0.05)."""
  for t in qs:
    q = [0.0, 0.0, 0.0]
    q[j] = t
    _pose_all(objs, q)
    g = _gap(objs[a], objs[b])
    if g < 0.05:
      return float(t), g
  return None, 0.0


def wrap_pose(objs: dict, bar_o) -> tuple[list[float], list[str]]:
  """Close the joints in the sim's order (the knuckle first, then the middle, then the end joint), each until a link
  of the finger touches the bar (or its stop)."""
  q, hit = [0.0, 0.0, 0.0], []
  for j in range(3):
    for t in np.arange(0.0, RANGES[j] + 0.01, 0.5):
      q[j] = float(t)
      _pose_all(objs, q)
      touch = [k for k in CHILD[j:] if _gap(objs[k], bar_o) < 0.05]  # the links this joint moves
      if touch:
        hit.append(touch[0])
        break
    else:
      hit.append("its stop")
  return q, hit


MIN_RUNNING = 0.25  # what the joints keep between their moving faces (the lane gap is 0.3)


def report() -> tuple[list[str], list[str]]:
  """(problems, lines): the pieces fit; each joint bends from straight to its stop with the stops (the wedge faces)
  the first contact and nothing closer than MIN_RUNNING in between; the cord and the elastics clear of the plastic at
  every pose; the open finger clear of the stand; the spool's arm the sim's; where the finger closes on the bar."""
  problems, lines = [], []
  L = {k: link(k) for k in ("palm", *CHILD)}
  # static: the pieces at q = 0 against each other (the stand's own pieces: base vs the palm, thumb, bar)
  placed0 = {**{k: place(v, poses((0, 0, 0))[k]) for k, v in L.items()}, **stand(), "palm pad": palm_pad()}
  keys = list(placed0)
  for i, a in enumerate(keys):
    for b in keys[i + 1:]:
      v = placed0[a].intersect(placed0[b]).Volume()
      if v > 1e-2:
        problems.append(f"{a} overlaps {b} by {v:.2f} mm^3 (finger straight)")
  objs = _bvhs(L)
  # each joint between its stops
  for j in range(3):
    a, b = PARENT[j], CHILD[j]
    up = np.arange(RANGES[j] / 2, RANGES[j] + 5.01, 0.25)
    down = np.arange(RANGES[j] / 2, -5.01, -0.25)
    qb, _ = _first(objs, a, b, j, up)
    qs, _ = _first(objs, a, b, j, down)
    worst = 1e9
    for t in np.linspace(3.0, RANGES[j] - 3.0, 25):
      q = [0.0, 0.0, 0.0]
      q[j] = t
      _pose_all(objs, q)
      worst = min(worst, _gap(objs[a], objs[b]))
    lines.append(f"  {JOINTS[j]}: straight stop at {qs} deg, bent stop at {qb} deg (sim {RANGES[j]:.0f}); in between "
                 f"the closest {worst:.2f} mm")
    if qs is None or abs(qs) > 1.0:
      problems.append(f"{JOINTS[j]}: the straight stop is at {qs} deg, not 0")
    if qb is None or abs(qb - RANGES[j]) > 1.0:
      problems.append(f"{JOINTS[j]}: the bent stop is at {qb} deg, not {RANGES[j]:.0f}")
    if worst < MIN_RUNNING:
      problems.append(f"{JOINTS[j]}: the links come within {worst:.2f} mm between the stops")
  # the cord and the elastics (0.35 mm radius: 1.0 mm cord squashed a little in its groove) at a grid of poses
  grid = [(a, b, c) for a in (0, RANGES[0] / 2, RANGES[0]) for b in (0, RANGES[1] / 2, RANGES[1])
          for c in (0, RANGES[2] / 2, RANGES[2])]
  for name, el in (("cord", None), ("MCP elastic", 0), ("PIP elastic", 1), ("DIP elastic", 2)):
    worst = (1e9, "", None)
    for q in grid:
      _pose_all(objs, q)
      caps = _capsules(cord_path(q, el), 0.35)
      for k, o in objs.items():
        g = min(_gap(c, o) for c in caps)
        if g < worst[0]:
          worst = (g, k, q)
    lines.append(f"  the {name} (as a 0.7 mm line): closest {worst[0]:.2f} mm to the {worst[1]} (q {worst[2]})")
    if worst[0] < 0.05:
      problems.append(f"the {name} runs into the {worst[1]} at q {worst[2]}")
  # the finger and the stand
  st = _bvhs(stand())
  _pose_all(objs, (0, 0, 0))
  g = min((_gap(objs[k], o), k, s) for k in CHILD for s, o in st.items())
  lines.append(f"  the open finger vs the stand, closest: the {g[1]} - the {g[2]} {g[0]:.1f} mm")
  if g[0] < 1.0:
    problems.append(f"the open finger's {g[1]} comes within {g[0]:.2f} mm of the {g[2]}")
  q, hit = wrap_pose(objs, st["bar"])
  lines.append(f"  closing on the bar (the knuckle first): MCP {q[0]:.1f}, PIP {q[1]:.1f}, DIP {q[2]:.1f} deg "
               f"(stopped by: {', '.join(hit)})")
  _pose_all(objs, q)
  g = _gap(objs["distal"], st["thumb"])
  lines.append(f"    the fingertip to the thumb then: {g:.1f} mm")
  self_gap = []
  for qq in grid:
    _pose_all(objs, qq)
    for a, b in (("palm", "middle"), ("palm", "distal"), ("proximal", "distal")):
      self_gap.append((_gap(objs[a], objs[b]), a, b, qq))
  g = min(self_gap)
  lines.append(f"  links two apart, closest: {g[1]} - {g[2]} {g[0]:.1f} mm (q {g[3]}): "
               f"{'they touch: the finger closes on itself there' if g[0] < 0.05 else 'never touch'}")
  problems += _spool_check(lines)
  mass = {k: half(k, True).Volume() + half(k, False).Volume() for k in ("palm", *CHILD)}
  finger_g = sum(mass[k] for k in CHILD) * 1.27e-3
  lines.append(f"  PETG solid volume: finger {sum(mass[k] for k in CHILD) / 1000:.1f} cm^3 (~{finger_g:.0f} g solid, "
               f"less with infill), palm block {mass['palm'] / 1000:.0f} cm^3; base {base().Volume() / 1000:.0f} cm^3")
  return problems, lines


def _spool_check(lines: list[str]) -> list[str]:
  """The spool gives the sim's arm (15 -> 5 over 180 deg) to the cord from G; how far the cord swings at G."""
  out = []
  bot = np.array(spool_curve(-0.5))
  g = np.array(G_XZ) - np.array(O_XZ)
  errs, angles = [], []
  for deg in np.arange(0.0, TRAVEL + 0.1, 5.0):
    th = math.radians(deg)
    c, s = math.cos(-th), math.sin(-th)
    gs = np.array([c * g[0] - s * g[1], s * g[0] + c * g[1]])
    best, bq = -1e9, None
    for qp in bot:
      u = (qp - gs) / np.linalg.norm(qp - gs)
      d = u[0] * -gs[1] - u[1] * -gs[0]
      if d > best:
        best, bq = d, qp
    errs.append(abs(best + 0.5 - spool_p(th)))
    v = np.array([math.cos(th) * bq[0] - math.sin(th) * bq[1], math.sin(th) * bq[0] + math.cos(th) * bq[1]]) - g
    angles.append(math.degrees(math.atan2(v[0], v[1])))
  lines.append(f"  spool: the cord's arm within {max(errs):.2f} mm of the sim's (15 -> 5 over {TRAVEL:.0f} deg); at the "
               f"palm's exit the cord swings {min(angles):+.1f} .. {max(angles):+.1f} deg from straight up")
  if max(errs) > 0.2:
    out.append(f"the spool's arm is up to {max(errs):.2f} mm off the sim's")
  if max(abs(a) for a in angles) > 30:
    out.append("the cord swings more than 30 deg at the palm's exit")
  return out


# --- parts ----------------------------------------------------------------------------------------------------------
MAT, SOFT = "PETG", "TPU"
_RX = {+1: 90.0, -1: -90.0}


def _half_print(name: str, top: bool) -> cq.Shape:
  """Tongue-ends (the proximal, the distal) mid-face down; cheek-ends (the middle, the palm) outer face down."""
  mid_down = name in ("proximal", "distal")
  sign = (1 if top else -1) * (1 if mid_down else -1)
  return to_print(half(name, top).rotate(ORIGIN, X, _RX[sign]), flip=False, material=MAT)


def _spool_print() -> cq.Shape:
  """Bottom (the horn's side) down."""
  return to_print(spool().translate(cq.Vector(-O_XZ[0], 0, -O_XZ[1])).rotate(ORIGIN, X, 90), flip=False, material=MAT)


def _y_up(s: cq.Shape) -> cq.Shape:
  """A stand piece as it stands (y up) onto the bed."""
  return s.rotate(ORIGIN, X, 90)


def build() -> list[Part]:
  common = " PETG, 4 walls, 30% gyroid."
  tpu = " TPU 95A, 100% infill."
  bl, bw = value("fingertip_board.length"), value("fingertip_board.width")
  halves = ("Two halves split down the middle (a = the top on the stand, b = the bottom): lay the cord and elastics in "
            "their half-channels, press the pins, close, screw. ")
  parts = [
    Part("G1a_finger_proximal_top", "Index finger: proximal phalanx, top half", MAT, 1, _half_print("proximal", True),
         notes=(halves + "Carries the knuckle's (MCP) and the middle joint's (PIP) tongues: 2 x M2 x 10 (pan head, "
                "self-tapping) from this side. Prints mid-face down." + common)),
    Part("G1b_finger_proximal_bottom", "Index finger: proximal phalanx, bottom half", MAT, 1,
         _half_print("proximal", False), notes="The screws' pilots. Prints mid-face down." + common),
    Part("G2a_finger_middle_top", "Index finger: middle phalanx, top half", MAT, 1, _half_print("middle", True),
         notes=("The PIP's and DIP's outer cheeks: press a 3 x 16 mm steel dowel into each blind hole of one half, put "
                "the proximal and distal's tongues on them, close with the other half (M2 x 10). The two M2 pinch "
                "screws on the back set the PIP and DIP elastics' preload. Prints outer face down." + common)),
    Part("G2b_finger_middle_bottom", "Index finger: middle phalanx, bottom half", MAT, 1, _half_print("middle", False),
         notes="Prints outer face down." + common),
    Part("G3a_finger_distal_top", "Index finger: distal phalanx (fingertip), top half", MAT, 1,
         _half_print("distal", True),
         notes=(f"The fingertip sensor board ({bl:.0f} x {bw:.0f} mm, e.g. a small 3-axis Hall board) lies chip down in "
                "the pocket shared by the halves, its wires out of the bottom half's side hole; the cord's knot sits in "
                "its own pocket. Then G5 on the palm face and silicone (Shore 20A) cast into the recess with a 2 x 1 "
                "mm magnet in the middle. Prints mid-face down." + common)),
    Part("G3b_finger_distal_bottom", "Index finger: distal phalanx (fingertip), bottom half", MAT, 1,
         _half_print("distal", False), notes="The sensor's wires leave from this half. Prints mid-face down." + common),
    Part("G4a_finger_proximal_pad", "Index finger: proximal pad (TPU)", SOFT, 1, to_print(pad("proximal"), False, SOFT),
         notes="Glue (CA) on the proximal's palm face, 2 mm short of each crease." + tpu),
    Part("G4b_finger_middle_pad", "Index finger: middle pad (TPU)", SOFT, 1, to_print(pad("middle"), False, SOFT),
         notes="Glue on the middle's palm face." + tpu),
    Part("G5_finger_tip_dam", "Index finger: casting dam for the fingertip's silicone", MAT, 1,
         to_print(dam(), False, MAT),
         notes="Tape it round the recess on the tip's palm face, pour, lay the magnet in, top up, peel off when cured."
         + common),
    Part("G6a_finger_palm_top", "Finger stand: palm block, top half", MAT, 1, _half_print("palm", True),
         notes=("The knuckle's cheeks, the PTFE tube's 90 deg bend (the wrist's stand-in) and the MCP elastic's pinch "
                "screw. 2 x M3 x 25 from the top into the bottom half's inserts. Prints top down." + common)),
    Part("G6b_finger_palm_bottom", "Finger stand: palm block, bottom half (pedestal)", MAT, 1,
         _half_print("palm", False),
         notes=("4 x M3 inserts: 2 in the top face (for G6a), 2 in the foot (2 x M3 x 12 countersunk up through G8). "
                "Lay a 2 x 3 mm PTFE tube, 60 mm, in the bend's half-channel before closing. Prints foot down."
                + common)),
    Part("G6c_finger_palm_pad", "Finger stand: palm pad (TPU)", SOFT, 1, to_print(palm_pad(), False, SOFT),
         notes="Glue on the palm block's palm face round the finger's base." + tpu),
    Part("G7_finger_spool", "Finger stand: spiral spool for the MG996R (15 -> 5 mm over 180 deg)", MAT, 1,
         _spool_print(),
         notes=("On the servo's round horn: the horn's centre screw through the middle, then drill 1.5 through two of "
                "the horn's holes into the spool and add 2 small self-tappers. Start with the servo at the end that "
                "has the finger open, the cord's knot in the well. Prints bottom down." + common)),
    Part("G8_finger_base", "Finger stand: base plate with the servo pillars", MAT, 1, to_print(_y_up(base()), False, MAT),
         notes=("4 x M4 inserts in the pillars (the MG996R's tabs: 4 x M4 x 10); countersunk holes from below for the "
                "palm block (M3 x 12) and the thumb post (M4 x 12). Prints flat." + common)),
    Part("G9a_finger_thumb_post", "Finger stand: thumb post (removable)", MAT, 1,
         to_print(_y_up(thumb_post()), True, MAT),
         notes=("M4 insert in its foot. Off for a full curl without the bar. Prints standing on its top (the insert's "
                "hole opening upward)." + common)),
    Part("G9b_finger_thumb_sleeve", "Finger stand: thumb sleeve (TPU)", SOFT, 1,
         to_print(_y_up(thumb_sleeve()), False, SOFT), notes="Slides over G9a." + tpu),
    Part("G10_finger_bar", "Finger stand: the 30 mm bar (a leash handle) to grip", MAT, 1,
         to_print(_y_up(bar()), False, MAT),
         notes=("Free on the base: tie a cord bridle through the holes above and below the finger to a luggage scale "
                "and pull until the grip slips. Prints standing." + common)),
  ]
  return parts


# --- the picture ----------------------------------------------------------------------------------------------------
COLOURS = {"palm": "#4a7fc1", "proximal": "#6fa0d8", "middle": "#93bde6", "distal": "#6fa0d8", "bar": "#e0b060",
           "thumb": "#3a3a3a", "base": "#cfcfcf", "spool": "#4a7fc1", "servo": "#2b2b2b", "palm pad": "#3a3a3a",
           "pads": "#3a3a3a"}
LABELS = {"palm": "G6 palm block", "proximal": "G1", "middle": "G2", "distal": "G3 (sensor tip)", "bar": "G10 bar",
          "thumb": "G9 thumb", "spool": "G7 spool", "servo": "MG996R"}


def servo_box() -> cq.Shape:
  rear, front, _ = servo_x()
  sv = servo()
  y0, tab, horn = servo_y()
  w = sv["case_width"]
  body = _box(rear, front, y0, tab + 13.0, O_XZ[1] - w / 2, O_XZ[1] + w / 2)
  tabs = _box(rear - 7.5, front + 7.5, tab, tab + 2.5, O_XZ[1] - w / 2, O_XZ[1] + w / 2)
  return body.fuse(tabs).fuse(_ycyl(10.0, O_XZ[0], tab + 13.0, horn, O_XZ[1]))


def assembled(q=(0.0, 0.0, 0.0), explode: float = 0.0) -> dict[str, cq.Shape]:
  """Everything in the finger frame with the joints at q; explode > 0 pulls each link's halves apart (y)."""
  P = poses(q)
  out = {}
  for k in ("palm", *CHILD):
    if explode:
      out[k + " a"] = place(half(k, True).translate(cq.Vector(0, explode, 0)), P[k])
      out[k + " b"] = place(half(k, False).translate(cq.Vector(0, -explode, 0)), P[k])
    else:
      out[k] = place(link(k), P[k])
  out.update(stand())
  out["servo"] = servo_box()
  out["palm pad"] = palm_pad()
  for k in ("proximal", "middle"):
    out[k + " pad"] = place(place(pad(k), pad_on(k)), P[k])
  return out


def render(out_png) -> None:
  """G_finger_stand_views.png: the stand from the front left with the finger straight; from above with the finger
  closed on the bar; the finger's halves pulled apart."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad.leg import overview as ov

  objs = _bvhs({k: link(k) for k in ("palm", *CHILD)})
  qw, _ = wrap_pose(objs, _bvhs({"bar": bar()})["bar"])

  def world(d: dict[str, cq.Shape], tag: str) -> dict[str, cq.Shape]:  # y up on the bench -> z up for the renderer
    return {f"{tag}:{k}": s.rotate(ORIGIN, X, 90) for k, s in d.items()}

  finger_only = {k: v for k, v in assembled((20.0, 30.0, 20.0), explode=9.0).items() if k.split()[0] in ("proximal", "middle", "distal")}
  views = [(world(assembled(), "a"), ov.view_dir(30, -60), "the stand, the finger straight (servo at 0)"),
           (world(assembled(tuple(qw)), "b"), (0.0, -1e-3, 1.0),
            f"from above: closed on the bar, the knuckle first (MCP {qw[0]:.0f}, PIP {qw[1]:.0f}, DIP {qw[2]:.0f} deg)"),
           (world(finger_only, "c"), ov.view_dir(35, -50), "the finger's halves apart: tongues, cheeks, the cord's channel")]
  fig, axes = plt.subplots(1, 3, figsize=(27, 10), gridspec_kw=dict(wspace=0.03))
  fig.suptitle("First finger G1-G5 on its bench stand G6-G10: human index size (45 / 26 / 22 mm), one cord off a "
               "spiral spool on an MG996R, elastics to open it. Blue = PETG, black = TPU / silicone, grey = bought.",
               fontsize=16)
  grey = "#9a9a9a"
  for ax, (parts, d, title) in zip(axes.flat, views):
    cols = {k: COLOURS.get(k.split(":")[1].split()[0] if " pad" not in k else "pads", grey) for k in parts}
    rgb, idn, keys, ext, px = ov.raster(parts, cols, d, 0.12 if "halves" in title else 0.25, shaded=True)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)
    right, up, _ = ov._basis(np.asarray(d, float))
    seen = set()
    for k, s in parts.items():
      base_k = k.split(":")[1].split()[0]
      if base_k not in LABELS or LABELS[base_k] in seen or " pad" in k:
        continue
      seen.add(LABELS[base_k])
      c = s.Center()
      u, w = float(np.dot([c.x, c.y, c.z], right)), float(np.dot([c.x, c.y, c.z], up))
      ax.annotate(LABELS[base_k], (u, w), fontsize=11, ha="center", va="center",
                  bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=COLOURS.get(base_k, grey), alpha=0.85))
  fig.savefig(out_png, dpi=70, bbox_inches="tight")
  plt.close(fig)


if __name__ == "__main__":  # the check alone; the parts are built by `./cad/run build finger`
  problems, lines = report()
  print("\n".join(lines))
  print("finger:", "OK" if not problems else "FAIL: " + "; ".join(problems))
