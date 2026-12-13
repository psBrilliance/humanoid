"""L2 hip for leg D (left leg), 2026-12-06 (the builder: "That's fine. I'm okay with that" to the offset roll axis).

Three RS01s, the same chain the simulator trains: yaw -> roll -> pitch -> (thigh).

Leg frame L (mm): x forward, y outboard (left), z up; origin H = the hip PITCH axis on the leg's centre plane
(the thigh's frame F has its z = 26 here). Every joint is the standard joint of leg/joint.py, placed by its own
frame F (X front, Y toward the parent, Z out of the output; the child turns about -Z by q):

  pitch  axis along y through H.     F -> L: (Fx, 26 - Fz, Fy). Motor outboard (y 26..62.5), XT30 forward
         (spin 80 since 2026-12-07, so its lead reaches H11's groove in front of the motor).
         Parent = the ROLL LINK (H1 + H2 + H3 + H4); child = the thigh T1/T2 (already printed, unchanged).
  roll   axis along x, D = 40 above H. F -> L: (Fz - 49, Fx, Fy + 40). Motor BEHIND (x -85.5..-49), output
         facing forward. Parent = the YAW LINK (H5 + H6 + H7); child = the roll link.
         Why 40 up instead of through H (crossing axes): the roll link's front 608 hub has to clear the thigh's
         hubs (r 22 round H). LEG_DESIGN.md: walking cost of the offset in the sim check-retrain.
  yaw    axis along z through H.     F -> L: (Fx, -Fy, 106.5 - Fz). Motor above, output face DOWN at z 102.5.
         Parent = the pelvis (bench stub: H8 + H9); child = the yaw link. A 6808-2RS (40 x 52 x 7) in H9
         carries the leg's thrust into the pelvis 24 mm below the motor's own bearing, so ground loads bypass
         the RS01 (LEG_DESIGN: hip yaw cartridge).

Pieces (ABS where they touch a motor: H1, H3, H5, H6, H8; the rest PETG; all print flat with no supports; H = hip):
  H1 roll link outer   pitch motor ring + cup (cut off at x -40) + side plate up to z' 10 (z' = z - D)
  H2 roll link inner   pitch axle plate + pitch stops (-80 / +40) + side plate (one 8 mm slab)
  H3 roll hub          on the roll motor's output, 6 x M4 x 16 (no washers) + lugs below the axis
  H4 roll 608 hub      608-2RS on the roll axle + lugs; H1/H2 bolt into the lugs' sides (M4 inserts)
  H5 yaw link top      on the yaw motor's output + the 6808 journal + plate over the whole hip + yaw stop tab
  H6 roll motor ring   ring + cup on the roll motor (cut flat at z' 27 under H5) + lugs bolted up to H5
  H7 roll axle plate   roll axle (ISO 7379 8 x 16) + the two roll stop wedges (-30 outward / +25 inward)
  H8 pelvis stub top   yaw motor ring + cup + column pads + the VISE POST (bench only)
  H9 pelvis stub plate 6808 pocket + 3 columns up to H8
  H10 yaw stop x 2     blocks screwed under H9: the H5 tab lands on them at -30 / +42
  H11 cable bridge     bar across the front of the roll link (H1 <-> H2) + the trough the thigh's leads run up
  C6a / C6b            6808 fit coupons (pocket ring + journal stub): print first

Roll stops: the roll link's flat top (H1/H2 side plates, z' 10) lands flat on H7's wedges.
Yaw stops: H5's front tab against the H10 blocks. Pitch stops: the standard blocks on H2.

Cables (the builder 2026-12-07: every motor keeps its own lead, 2 x 14 AWG power + 2 x 22 AWG CAN, all the way to the pelvis;
leads running the same way share one channel). The knee and both ankle leads come up the thigh between its plates, cross
the pitch joint just in front of the pitch axle (free loop), run up H11's trough, are joined by the pitch motor's lead
(from its plug, now pointing forward, through the groove under H11's bar), cross the roll axis together in front of
the roll axle (free loop, its length barely changes), and run forward through H7's nose to the yaw loop at the front.
The roll motor's lead leaves its plug straight up at the back. Each free loop is swept over its joint's range in report().
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq
import numpy as np

from humanoid_cad import rs01
from humanoid_cad.features import ORIGIN, X, Z, chamfer_cone, disc, to_print
from humanoid_cad.leg import joint as J
from humanoid_cad.leg.joint import (AXLE_D, BEARING_LIP_D, BEARING_W, BOSS_D, BOSS_Z, CUP_IR, CUP_Z, HUB_R, LIP_T,
                                    RING_R, RING_Z, SI_Z, SO_Z, TI_Z, _box)
from humanoid_cad.part import Part
from humanoid_cad.tolerances import BEARING_BORE_PETG, CLEAR, COUNTERBORE, INSERT_HOLE, INSERT_LEN, PIN_LOCATE

MATERIAL = "PETG"
# Pieces that touch a motor are ABS (heat; LEG_DESIGN.md "Materials", the builder 2026-12-07: "anything near a motor should be
# abs"), like the thigh (link.py) and the knee test, whose ABS motor fits these joint features copy. C6b checks H5's journal
# so it's ABS too. The rest stay PETG (H4's 608 pocket and H9's 6808 pocket are PETG fits).
ABS_PARTS = {"H1_hip_roll_link_outer", "H3_hip_roll_hub", "H5_hip_yaw_link_top", "H6_hip_roll_motor_ring",
             "H8_hip_pelvis_stub_top", "C6b_6808_journal_coupon"}
D = 40.0  # roll axis above the pitch axis
ROLL_FACE_X = -45.0  # roll motor output face (L x)
YAW_FACE_Z = 102.5  # yaw motor output face (L z)
TOP = D + 10.0  # flat top of the roll link (H1, H2, H4): the roll stops land here
TRIM_X = -40.0  # H1/H2 end here: the roll motor's M3 heads stand to x -41.5
Y1_Z = (YAW_FACE_Z - 35.5, YAW_FACE_Z - 25.5)  # 67..77: H5's plate
B6808 = dict(d=40.0, D=52.0, B=7.0)
JOURNAL_D = 40.1  # in the 6808's inner race (sliding fit, no play). Was 39.9: C6b (ABS, 2026-12-08) printed 39.6 / 39.7 / 39.8
#                  (file 40.10 after the +0.5% ABS scale, so round outsides print ~0.2 under): loose. 40.1 -> ~39.8..40.0
POCKET_6808 = 52.2  # the outer race's pocket in PETG (608: 22.15 snug for 22.0; C6a checks it)
BEARING_Z = (Y1_Z[1] + 1.5, Y1_Z[1] + 1.5 + B6808["B"])  # 78.5..85.5
P2_Z = (BEARING_Z[0], BEARING_Z[1] + 1.2)  # 78.5..86.7: H9's plate (1.2 lip over the outer race)
LIP_6808 = 47.0  # the lip covers the outer race (r 23.5..26) and clears the inner one (<= 44)

PITCH = J.Joint("hip_pitch", -80.0, 40.0, spin=80.0, m3_theta=(40.0, 80.0, 120.0, 160.0))  # XT30 forward (was 280: back/down)
ROLL = J.Joint("hip_roll", -30.0, 25.0, spin=160.0, m3_theta=(0.0, 160.0, 200.0, 240.0, 280.0, 320.0))
YAW = J.Joint("hip_yaw", -30.0, 42.0, spin=320.0, m3_theta=(0.0, 40.0, 120.0, 160.0, 240.0, 280.0))
# sim convention for the roll (q_sim = -q_F): +30 outward, -25 inward; yaw q_sim = q_F (+ = toe out)

# M4 x 16 bolts H1/H2 -> H3/H4 (x, z in L): heads on H1's / H2's outer faces, inserts in H3's / H4's sides
R3_BOLTS = ((-36.0, D - 8.0), (-36.0, D - 16.0))
R4_BOLT = (-7.75, D + 5.0)
R3_HOLES = tuple(range(0, 360, 60))  # H3's output screws (F angles): clear of the side inserts
R3_X1 = -28.0  # H3's front face (L x)
R4_X0 = -13.0
R4_BOTTOM = -16.0  # H4 ends 16 below the roll axis (z' -16 = H + 24): the thigh's hubs top out at H + 22  # H4's lugs start here (the pitch motor's M3 head at 120 deg ends at x -14.8)
Y3_X1 = 25.0  # H7's top block reaches forward to here
Y3_BOLTS = ((20.0, 8.0), (20.0, -8.0))  # H7 -> H5 (x, y), M4 from below into H5's inserts
Y2_BOLTS = tuple((x, s * 42.0) for x in (-59.0, -50.0) for s in (1, -1))  # H5 -> H6, M4 from above
COLUMNS = (0.0, 65.0, -65.0)  # H9 -> H8 columns (angle, at r 52)
COL_R, COL_D = 52.0, 13.0
TAB = (28.0, 44.0, 6.0)  # H5's yaw stop tab: x from, x to, half width
POST = (42.0, 86.0, -20.0, 20.0, YAW_FACE_Z, YAW_FACE_Z + 48.0)  # H8's vise post: x, y, z ranges (L)
# H12, the bench vise arm (2026-12-10). Clamped by H8's post, the leg FACES the vise (the post is at the hip's front), so
# the pitch test's 80 deg forward swing runs into the vise and the bench edge (assembly/pictures/hip_in_vise.png). H12
# slides onto the post from the front and carries an arm out the INBOARD side: the vise grips the arm's front and back
# faces at its far end, the vise and bench sit inboard, and the leg swings forward and back freely.
ARM_GAP = (0.3, 0.2)  # sliding fit over the post: each side (y), top / bottom (z); the set screws take up the rest
ARM_WALL = 6.0
ARM_RAIL = (10.0, 12.0)  # the two rails under the post's bottom edges: inner |y| (H9's front column passes between), z thick
ARM_X0 = 44.0  # H12's back end (H8's ring is at r 46: at |y| 20 it's at x 41.4)
ARM_END_Y = -170.0  # the arm's inboard end
ARM_GRIP = 60.0  # the vise grips the last 60 mm: from y -110, past the yaw sweep's widest point (the roll motor, y -86)
ARM_Z0 = 125.0  # the arm's underside (32 tall: stiff enough, lighter)
ARM_SET = ((75.0, 15.0), (75.0, -15.0))  # 2 x M4 set screws up through the rails into the post's underside (x, y)
STOP_BLOCK = (34.0, 47.0, 10.0)  # H10: radial from, to, thickness
# The builder 2026-12-12: the separate H10 blocks are a pain to work with (tiny, 2 screws each from below): the pelvis gets
# these stops as part of its own plate (same -30 / +42, the H5 tab's faces landing flat), no separate pieces.

# --- cable route (L, mm) ---
CAB_Y = -1.5  # the shared channels' centre plane: between the thigh plates (free from y -12 to 8.5 near the hip)
TROUGH_E = (10.0, -13.0)  # (x, z): the thigh's leads enter H11's trough here: below the pitch axis between the thigh
# plates, in the middle of the thigh's swing, so the pitch loop's length changes little (it runs up in front of the axle)
TROUGH_X = (32.0, 30.0)  # ... and leave it here, going straight up across the roll axis (in front of the roll axle)
TROUGH_W, TROUGH_WALL = 11.0, 2.0  # channel 11 x 11 (4 leads ~ 12 mm round squash in), 2 mm walls
TROUGH_MOUTH, TROUGH_LIP = 3.5, 3.75  # its back-up side: 45 deg lips down to a 3.5 mm slot (the leads press in one at a
# time and can't pull out toward the pitch axle when the thigh is back); full width for the last few mm at each end
BAR = (41.0, 53.0, 22.0, 42.0)  # H11's cross bar: x from, x to, z from, z to (y -22..22, between H1 and H2)
BAR_BOLTS = ((46.5, 36.5), (47.5, 27.5))  # M4 x 16 from H1's / H2's outer faces into H11's end inserts (r > 50: past the cup)
EAR = (10.0, BAR[1], BAR[2], BAR[3])  # H1 / H2 side plates reach forward to H11 (x from, x to, z from, z to)
LEAD_IN = (60.0, 8.0, 24.5)  # the pitch motor's lead enters the groove under H11's bar here (from the front)
LEAD_D = 6.5  # one lead's channel (4 wires ~ 6 mm); its mouth is narrower (the wires press in)
NOSE_X = (24.5, 56.0)  # H7's nose: the four leads run forward under H5's tab, out of its front end
NOSE_Z = (50.0, 67.0)
NOSE_LIP_X = 41.0  # in front of this the nose's slot narrows to 4 mm (the leads press in); behind it they come up into it
THIGH_LEAD = (0.0, CAB_Y, -30.0)  # where the thigh's lead channel (link.LEAD_SLOT, 2026-12-12) lets go of the three leads
CABLE_GAP = 1.0  # a free loop's (straight) line keeps this far from every part over its joint's range


def bundle_d(n: int) -> float:
  """Round bundle of n leads (each 2 x 3.0 + 2 x 1.5 mm), packed ~60 %."""
  return 2.0 * math.sqrt(n * (2 * math.pi * 1.5 ** 2 + 2 * math.pi * 0.75 ** 2) / 0.6 / math.pi)


# --- frames ------------------------------------------------------------------------------------------------------
def from_pitch(s: cq.Shape) -> cq.Shape:
  return s.rotate(ORIGIN, X, 90).translate(cq.Vector(0, 26, 0))


def to_pitch(s: cq.Shape) -> cq.Shape:
  return s.translate(cq.Vector(0, -26, 0)).rotate(ORIGIN, X, -90)


_DIAG = cq.Vector(1, 1, 1)


def from_roll(s: cq.Shape) -> cq.Shape:
  return s.rotate(ORIGIN, _DIAG, 120).translate(cq.Vector(ROLL_FACE_X - 4.0, 0, D))


def to_roll(s: cq.Shape) -> cq.Shape:
  return s.translate(cq.Vector(-(ROLL_FACE_X - 4.0), 0, -D)).rotate(ORIGIN, _DIAG, -120)


def from_yaw(s: cq.Shape) -> cq.Shape:
  return s.rotate(ORIGIN, X, 180).translate(cq.Vector(0, 0, YAW_FACE_Z + 4.0))


def to_yaw(s: cq.Shape) -> cq.Shape:
  return s.translate(cq.Vector(0, 0, -(YAW_FACE_Z + 4.0))).rotate(ORIGIN, X, 180)


def rx(x: float) -> float:
  """L x -> the roll frame's z."""
  return x - (ROLL_FACE_X - 4.0)


def cyl(d: float, p0, p1) -> cq.Solid:
  a, b = np.array(p0, float), np.array(p1, float)
  v = b - a
  return cq.Solid.makeCylinder(d / 2, float(np.linalg.norm(v)), cq.Vector(*a), cq.Vector(*(v / np.linalg.norm(v))))


def prism_yz(pts, x0: float, x1: float) -> cq.Solid:
  """Polygon in the (y, z) plane extruded along x from x0 to x1."""
  w = cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)
  return w.val()


def roll_rot(y: float, zp: float, q: float) -> tuple[float, float]:
  """Where the roll link's point (y, z') is when the roll is at q (F convention: about -x)."""
  a = math.radians(-q)
  return y * math.cos(a) - zp * math.sin(a), y * math.sin(a) + zp * math.cos(a)


# --- the roll link (pitch parent + roll child) --------------------------------------------------------------------
def _trim() -> cq.Solid:
  return _box(-300, TRIM_X, -300, 300, -300, 300)


@lru_cache(maxsize=None)
def h1_f() -> cq.Shape:
  """H1 in the pitch frame: ring + cup on the pitch motor's front face, side plate up to the roll link's top."""
  ext = _box(TRIM_X, 15.0, 0.0, TOP, -4.0, RING_Z[1])
  ear = _box(EAR[0], EAR[1], EAR[2], EAR[3], -4.0, RING_Z[1])  # forward to H11's bar
  cuts = [_trim()]
  for x, z in (*R3_BOLTS, R4_BOLT, *BAR_BOLTS):
    cuts += [disc(CLEAR["M4"], -5.0, RING_Z[1] + 1, x, z), disc(COUNTERBORE["M4"], -30.0, -4.0, x, z)]
  return J.solid(PITCH.parent_outer(), ext, ear, J.Feature(cut=cuts))


@lru_cache(maxsize=None)
def h2_f(stops: bool = True) -> cq.Shape:
  """H2 in the pitch frame: the pitch axle plate + stops, one 8 mm slab up to the roll link's top."""
  ext = _box(TRIM_X, 15.0, 0.0, TOP, *TI_Z)
  ear = _box(EAR[0], EAR[1], EAR[2], EAR[3], *TI_Z)  # forward to H11's bar
  cuts = [_trim()] + [disc(CLEAR["M4"], TI_Z[0] - 1, TI_Z[1] + 1, x, z) for x, z in (*R3_BOLTS, R4_BOLT, *BAR_BOLTS)]
  return J.solid(PITCH.parent_inner(stops=stops), ext, ear, J.Feature(cut=cuts))


def _side_inserts(points_xz, y_face: float = 22.0) -> list:
  """M4 insert holes into both side faces (L y = +-y_face), 9 deep, at (x, z) in L, in the roll frame."""
  out = []
  for x, z in points_xz:
    for s in (1, -1):
      out.append(cyl(INSERT_HOLE["M4"], (s * (y_face + 1), z - D, rx(x)), (s * (y_face - 9.0), z - D, rx(x))))
  return out


@lru_cache(maxsize=None)
def h3_f() -> cq.Shape:
  """H3 in the roll frame: hub on the roll motor's output (contact + centring bosses as every child hub), lugs
  below the axis for H1/H2's bolts. Output screws M4 x 16 WITHOUT washers (heads 10.5 above the output face):
  that keeps their counterbores clear of the side inserts."""
  z1 = rx(R3_X1)
  adds = ROLL.child_outer().add[1:]  # contact boss, centring boss (+ its cone); the hub is drawn here
  hub = disc(2 * HUB_R, SO_Z[0], z1).fuse(_box(-HUB_R, HUB_R, -20.5, 0.0, SO_Z[0], z1))
  head_z = rs01.Z_OUTPUT + J.OUT_SCREW - 5.5
  cuts = [J.holes_on_circle(rs01.OUTPUT_BOLT_D, R3_HOLES, CLEAR["M4"], rs01.Z_OUTPUT - 1, z1 + 1),
          J.holes_on_circle(rs01.OUTPUT_BOLT_D, R3_HOLES, COUNTERBORE["M4"], head_z, z1 + 1)]
  return J.solid(hub, *adds, J.Feature(cut=cuts + _side_inserts(R3_BOLTS)))


@lru_cache(maxsize=None)
def h4_f() -> cq.Shape:
  """H4 in the roll frame: 608-2RS hub on the roll axle + side lugs (the axle nut stays reachable between them)."""
  pocket = BEARING_BORE_PETG["608"]
  z0 = rx(R4_X0)
  hub = disc(2 * HUB_R, *SI_Z)
  lugs = [_box(*sorted((s * 12.0, s * HUB_R)), R4_BOTTOM, TOP - D, z0, SI_Z[1]) for s in (1, -1)]
  cuts = [disc(pocket, SI_Z[1] - BEARING_W, SI_Z[1] + 1), disc(BEARING_LIP_D, z0 - 1, SI_Z[1]),
          chamfer_cone(pocket / 2, 0.6, SI_Z[1], into=-1)]
  cuts.append(_box(-50, 50, -50, R4_BOTTOM, z0 - 1, SI_Z[1] + 1))  # flat bottom: clears the thigh's hubs (r 22 round H)
  return J.solid(hub, *lugs, J.Feature(cut=cuts + _side_inserts([R4_BOLT])))


# --- the yaw link (roll parent + yaw child) ----------------------------------------------------------------------
@lru_cache(maxsize=None)
def h6_f() -> cq.Shape:
  """H6 in the roll frame: ring + cup on the roll motor, cut flat at z' 27 (H5 sits on it), side lugs whose tops
  take H5's four bolts (M4 inserts going down)."""
  zp_top = Y1_Z[0] - D
  lugs = [_box(*sorted((s * 31.0, s * 47.0)), 10.0, zp_top, CUP_Z[0], RING_Z[1]) for s in (1, -1)]
  trim = _box(-300, 300, zp_top, 300, -300, 300)
  ins = [cyl(INSERT_HOLE["M4"], (y, zp_top + 1, rx(x)), (y, zp_top - 13.0, rx(x))) for x, y in Y2_BOLTS]
  return J.solid(ROLL.parent_outer(), *lugs, J.Feature(cut=[trim] + ins))


def wedge_line(side: int) -> tuple[tuple[float, float], tuple[float, float]]:
  """The roll link's top face (z' = TOP - D, |y| 22..30) at its stop, as two (y, z') points: side +1 = the
  outboard plate H1 at the outward stop q_min, -1 = H2 at the inward stop q_max."""
  q = ROLL.q_min if side > 0 else ROLL.q_max
  zp = TOP - D
  return roll_rot(side * 22.0, zp, q), roll_rot(side * 30.0, zp, q)


@lru_cache(maxsize=None)
def h7_l() -> cq.Shape:
  """H7 in L: the roll axle plate (x -1..7, narrow between H1 and H2) + a top block reaching forward to x 25,
  bolted up into H5, whose underside is the two roll stop wedges."""
  lx0, lx1 = TI_Z[0] + ROLL_FACE_X - 4.0, TI_Z[1] + ROLL_FACE_X - 4.0  # -1..7
  zt = Y1_Z[0]  # 67: top face, under H5
  plate = _box(lx0, lx1, -12.5, 12.5, D - 13.0, zt)
  block = _box(lx0, Y3_X1, -26.0, 26.0, D + 16.0, zt).intersect(disc(62.0, D, zt + 1))
  body = plate.fuse(block)
  for side in (1, -1):
    (ya, za), (yb, zb) = wedge_line(side)
    k = (zb - za) / (yb - ya)
    ye = side * 34.0
    pts = [(side * 12.5, D + za + k * (side * 12.5 - ya)), (ye, D + za + k * (ye - ya)), (ye, D - 20.0), (side * 12.5, D - 20.0)]
    body = body.cut(prism_yz(pts, lx0 - 1, Y3_X1 + 1))
  body = body.fuse(_nose())
  boss = cyl(BOSS_D, (BOSS_Z[0] + ROLL_FACE_X - 4.0, 0, D), (lx0, 0, D))
  body = body.fuse(boss)
  body = body.cut(cyl(AXLE_D, (lx0 - 2.0, 0, D), (lx1 + 1, 0, D)))
  body = body.cut(cq.Solid.makeCone(AXLE_D / 2, AXLE_D / 2 + 0.6, 0.6, cq.Vector(lx1 - 0.6, 0, D), cq.Vector(1, 0, 0)))
  for x, y in Y3_BOLTS:
    body = body.cut(disc(CLEAR["M4"], D + 15.0, zt + 1, x, y)).cut(disc(COUNTERBORE["M4"], D + 15.0, zt - 8.0, x, y))
  return body


def _nose() -> cq.Shape:
  """H7's nose: a channel under H5's tab that carries the four leads forward from the roll crossing (they come up into
  its open underside behind NOSE_LIP_X) and out of its front end. Its top touches H5 only where the tab is (|y| <= 4.5),
  then 45 deg down to the walls, so the H10 yaw stops pass over it with 2.5 mm to spare; prints top face down."""
  x0, x1 = NOSE_X
  z0, z1 = NOSE_Z
  outer = [(-4.5, z1), (4.5, z1), (6.5, z1 - 2.0), (6.5, z0), (-6.5, z0), (-6.5, z1 - 2.0)]
  top = z1 - 3.5  # channel 9 wide, z 51.5..63.5 (~65 % full with 4 leads)
  lipped = [(-4.5, top), (4.5, top), (4.5, z0 + 4.0), (2.0, z0 + 1.5), (2.0, z0 - 1.0), (-2.0, z0 - 1.0), (-2.0, z0 + 1.5),
            (-4.5, z0 + 4.0)]  # 45 deg lips down to a 4 mm slot
  open_ = [(-4.5, top), (4.5, top), (4.5, z0 - 1.0), (-4.5, z0 - 1.0)]
  body = prism_yz(outer, x0, x1)
  return body.cut(prism_yz(open_, x0 + 0.5, NOSE_LIP_X)).cut(prism_yz(lipped, NOSE_LIP_X - 0.01, x1 + 1.0))


@lru_cache(maxsize=None)
def h5_l() -> cq.Shape:
  """H5 in L: plate (z 67..77) over the hip + the yaw stop tab, shoulder + 6808 journal + contact/centring bosses
  on the yaw motor's output. Output screws M4 x 16 + washers from below, through counterbores in the journal."""
  z0, z1 = Y1_Z
  plate = _box(-63.0, -10.0, -44.0, 44.0, z0, z1)  # its front corners stay behind the yaw stop blocks over the range
  plate = plate.cut(_box(-70.0, -47.0, -31.5, 31.5, z0 - 1, z1 + 1))  # notch: the roll motor's top passes up through
  for s in (1, -1):
    plate = plate.fuse(_box(-63.0, -45.0, *sorted((s * 31.5, s * 47.5)), z0, z1))
  plate = plate.fuse(disc(64.0, z0, z1)).fuse(_box(TAB[0], TAB[1], -TAB[2], TAB[2], z0, z1))
  shoulder = disc(43.0, z1, BEARING_Z[0])
  journal = disc(JOURNAL_D, BEARING_Z[0], YAW_FACE_Z - J.CONTACT_H)
  body = plate.fuse(shoulder).fuse(journal)
  for s in YAW.child_outer().add[1:]:  # contact boss, centring boss, its cone (yaw frame)
    body = body.fuse(from_yaw(s))
  head_z = YAW_FACE_Z - (J.OUT_SCREW - J.WASHER_T - 5.5)
  out_m4 = [a + YAW.spin for a in rs01.OUTPUT_M4_ANGLES]
  holes = J.holes_on_circle(rs01.OUTPUT_BOLT_D, out_m4, CLEAR["M4"], 0.0, 10.0)
  cbore = J.holes_on_circle(rs01.OUTPUT_BOLT_D, out_m4, J.WASHER_OD + 0.5, 0.0, 10.0)
  # yaw frame F z: holes from the output face (4) to the head; counterbores from the head to H5's underside
  body = body.cut(from_yaw(_scaled_z(holes, rs01.Z_OUTPUT - 1, rs01.Z_OUTPUT + J.OUT_SCREW - J.WASHER_T - 5.5)))
  body = body.cut(from_yaw(_scaled_z(cbore, rs01.Z_OUTPUT + J.OUT_SCREW - J.WASHER_T - 5.5, YAW_FACE_Z + 4.0 - z0 + 1)))
  for x, y in Y3_BOLTS:
    body = body.cut(disc(INSERT_HOLE["M4"], z0 - 1, z0 + 9.0, x, y))
  for x, y in Y2_BOLTS:
    body = body.cut(disc(CLEAR["M4"], z0 - 1, z1 + 1, x, y))
  assert head_z > BEARING_Z[1]
  return body


def _scaled_z(holes: cq.Shape, z0: float, z1: float) -> cq.Shape:
  """Re-make a holes_on_circle compound between z0 and z1 (same axes and diameters)."""
  out = []
  for s in holes.Solids():
    bb = s.BoundingBox()
    out.append(disc(bb.xlen, z0, z1, bb.center.x, bb.center.y))
  return cq.Compound.makeCompound(out)


# --- H11: the cable bridge (roll link) ----------------------------------------------------------------------------
def _trough_frame():
  """(angle from vertical (deg), length, u, n): u runs up the trough from TROUGH_E to TROUGH_X, n points back-up
  (out of its open side)."""
  (ex, ez), (xx, xz) = TROUGH_E, TROUGH_X
  a = math.atan2(xx - ex, xz - ez)
  return math.degrees(a), math.hypot(xx - ex, xz - ez), np.array([math.sin(a), 0, math.cos(a)]), np.array([-math.cos(a), 0, math.sin(a)])


def _to_trough(shape: cq.Shape) -> cq.Shape:
  """The trough's own frame (z up the trough from TROUGH_E, x toward its floor = front-down, y = L y) -> L."""
  a, _, _, _ = _trough_frame()
  return shape.rotate(ORIGIN, cq.Vector(0, 1, 0), a).translate(cq.Vector(TROUGH_E[0], 0, TROUGH_E[1]))


def _trough_box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Shape:
  return _to_trough(_box(x0, x1, y0, y1, z0, z1))


def _trough() -> tuple[cq.Shape, cq.Shape]:
  """(body, channel) of the trough, in L. Its lower end is round (the thigh's leads bend round it as the thigh swings);
  the channel has 45 deg lips on its open side, full width over the last few mm at each end."""
  _, L, _, _ = _trough_frame()
  h, t, m, lip = TROUGH_W / 2, TROUGH_WALL, TROUGH_MOUTH / 2, TROUGH_LIP
  x0, x1 = -h - lip, h + t
  y0, y1 = CAB_Y - h - t, CAB_Y + h + t
  rr = (x1 - x0) / 2
  end = cq.Solid.makeCylinder(rr, y1 - y0, cq.Vector((x0 + x1) / 2, y0, rr), cq.Vector(0, 1, 0))
  body = _box(x0, x1, y0, y1, rr, L).fuse(end)
  yc = CAB_Y
  sec = [(h, yc - h), (h, yc + h), (-h, yc + h), (-h - lip, yc + m), (x0 - 1.0, yc + m), (x0 - 1.0, yc - m), (-h - lip, yc - m),
         (-h, yc - h)]
  lipped = cq.Workplane("XY", origin=(0, 0, 6.0)).polyline(sec).close().extrude(L - 14.0).val()
  full = _box(x0 - 1.0, h, yc - h, yc + h, -1.0, 6.01).fuse(_box(x0 - 1.0, h, yc - h, yc + h, L - 8.01, L + 1.0))
  return _to_trough(body), _to_trough(lipped.fuse(full))


def _slot(p0, p1, d: float, mouth: float, z_open: float) -> cq.Shape:
  """A round channel (diameter d) from p0 to p1 (same z), opened downward through a slot `mouth` wide to z_open."""
  p0, p1 = np.array(p0, float), np.array(p1, float)
  v = p1 - p0
  ang = math.degrees(math.atan2(v[1], v[0]))
  slot = _box(0.0, float(np.linalg.norm(v)), -mouth / 2, mouth / 2, z_open, p0[2]).rotate(ORIGIN, Z, ang)
  return cyl(d, p0, p1).fuse(slot.translate(cq.Vector(p0[0], p0[1], 0)))


def lead_slot_mouth() -> float:
  z_axis = LEAD_IN[2] - BAR[2]
  return 2.0 * math.sqrt((LEAD_D / 2) ** 2 - z_axis ** 2)


@lru_cache(maxsize=None)
def h11_l() -> cq.Shape:
  """H11 in L: a bar across the front of the roll link between H1 and H2 (it stiffens the open front), and below and
  behind it the trough: the thigh's three leads come up between the thigh plates into its lower end, just in front of
  the pitch axle, and leave its upper end straight up across the roll axis. The pitch motor's lead comes in from the
  front through a groove under the bar (its mouth is narrower than the lead: the wires press in) and joins them in the
  trough. The trough is open on its back-up side (lay the leads in); they rest on its floor."""
  x0, x1, z0, z1 = BAR
  bar = _box(x0, x1, -22.0, 22.0, z0, z1)
  _, L, u, n = _trough_frame()
  h, t = TROUGH_W / 2, TROUGH_WALL
  ylo, yhi = CAB_Y - h - t, CAB_Y + h + t
  trough, channel = _trough()
  e = np.array([TROUGH_E[0], 0, TROUGH_E[1]])
  fl = lambda s: e + s * u - (h + t) * n  # noqa: E731  the floor's underside, s up the trough
  a, b = fl(L - 10.0), fl(L)
  web = prism_xz([(a[0], a[2]), (x0 + 0.5, a[2]), (x0 + 0.5, TROUGH_X[1]), (b[0], b[2])], ylo, yhi)
  body = bar.fuse(trough).fuse(web)
  body = body.cut(channel)
  lead_end = (TROUGH_X[0] - 4.0, CAB_Y, LEAD_IN[2])
  body = body.cut(_slot(LEAD_IN, lead_end, LEAD_D, lead_slot_mouth(), a[2] - 1.0))
  for x, z in BAR_BOLTS:
    for sg in (1, -1):
      body = body.cut(cyl(INSERT_HOLE["M4"], (x, sg * 23.0, z), (x, sg * 13.0, z)))
  return body


def prism_xz(pts, y0: float, y1: float) -> cq.Solid:
  """Polygon in the (x, z) plane extruded along y from y0 to y1."""
  w = cq.Workplane("XZ", origin=(0, y1, 0)).polyline(pts).close().extrude(y1 - y0)
  return w.val()


# --- the pelvis stub (bench) ---------------------------------------------------------------------------------------
@lru_cache(maxsize=None)
def h8_l() -> cq.Shape:
  """H8 in L: ring + cup on the yaw motor (output face down), pads over the three columns (M4 inserts going up),
  and the vise post at the front (the bench vise grips its two side faces)."""
  z = YAW_FACE_Z
  base = from_yaw(J.solid(YAW.parent_outer()))
  for a in COLUMNS:
    pad = _box(CUP_IR - 0.5, COL_R + 8.0, -7.5, 7.5, z, z + 14.0).rotate(ORIGIN, Z, a)
    base = base.fuse(pad)
  post = _box(*POST)  # overlaps the ring (a face tangent to it at x 46 broke the mesh)
  base = base.fuse(post)
  base = base.cut(disc(2 * CUP_IR, z + RING_Z[1] - RING_Z[0], z + 30.0))  # housing clearance (the pads reach in)
  for a in COLUMNS:
    x, y = rs01.polar(COL_R, a)
    base = base.cut(disc(INSERT_HOLE["M4"], z - 1, z + 9.0, x, y))
  return base


@lru_cache(maxsize=None)
def h9_l() -> cq.Shape:
  """H9 in L: plate with the 6808's pocket (pressed in from below onto a 1.2 lip), three columns up to H8, pads on
  top over the yaw stop blocks (their inserts)."""
  z0, z1 = P2_Z
  plate = disc(95.0, z0, z1).fuse(disc(120.0, z0, z1).intersect(_box(10.0, 70.0, -70.0, 70.0, z0, z1)))
  for a in COLUMNS:
    x, y = rs01.polar(COL_R, a)
    plate = plate.fuse(disc(COL_D, z1, YAW_FACE_Z, x, y))
  for blk in stop_blocks().values():
    plate = plate.fuse(_footprint(blk, z1 - 0.5, z1 + 6.0))
  plate = plate.cut(disc(POCKET_6808, z0 - 1, BEARING_Z[1])).cut(disc(LIP_6808, z0, z1 + 7.0))
  plate = plate.cut(chamfer_cone(POCKET_6808 / 2, 0.6, z0, into=+1))
  for a in COLUMNS:
    x, y = rs01.polar(COL_R, a)
    plate = plate.cut(disc(CLEAR["M4"], z0 - 1, YAW_FACE_Z + 1, x, y)).cut(disc(COUNTERBORE["M4"], z0 - 1, YAW_FACE_Z - 8.0, x, y))
  for name, (pts, ang) in _stop_holes().items():
    for x, y in pts:
      plate = plate.cut(disc(INSERT_HOLE["M4"], z0 - 1, z0 + 9.0, x, y))
  return plate


def _footprint(blk: cq.Shape, z0: float, z1: float) -> cq.Shape:
  """The block's plan outline, extruded from z0 to z1."""
  faces = [f for f in blk.Faces() if f.geomType() == "PLANE" and f.normalAt().z > 0.99]
  top = max(faces, key=lambda f: f.Center().z)
  wire = top.outerWire()
  face = cq.Face.makeFromWires(wire.translate(cq.Vector(0, 0, z0 - top.Center().z)))
  return cq.Solid.extrudeLinear(face, cq.Vector(0, 0, z1 - z0))


def _stop_holes() -> dict[str, tuple[list, float]]:
  r0, r1, t = STOP_BLOCK
  out = {}
  for name, q, s in (("+", YAW.q_max, 1), ("-", YAW.q_min, -1)):
    ym = s * (TAB[2] + t / 2)
    pts = []
    for xr in (r0 + 3.5, r1 - 3.5):
      a = math.radians(q)
      pts.append((xr * math.cos(a) - ym * math.sin(a), xr * math.sin(a) + ym * math.cos(a)))
    out[name] = (pts, q)
  return out


@lru_cache(maxsize=None)
def stop_blocks() -> dict[str, cq.Shape]:
  """H10 x 2 in L, hanging under H9: the tab's leading face lands flat on each at the stop."""
  r0, r1, t = STOP_BLOCK
  zb = Y1_Z[0] + 1.0
  out = {}
  for name, q, s in (("yaw stop (+)", YAW.q_max, 1), ("yaw stop (-)", YAW.q_min, -1)):
    y0, y1 = sorted((s * TAB[2], s * (TAB[2] + t)))  # noqa: E501
    blk = _box(r0, r1, y0, y1, zb, P2_Z[0])
    ym = s * (TAB[2] + t / 2)
    for xr in (r0 + 3.5, r1 - 3.5):
      blk = blk.cut(disc(CLEAR["M4"], zb - 1, P2_Z[0] + 1, xr, ym)).cut(disc(COUNTERBORE["M4"], zb - 1, P2_Z[0] - 8.0, xr, ym))
    out[name] = blk.rotate(ORIGIN, Z, q)
  return out


# --- H12: the bench vise arm -------------------------------------------------------------------------------------------
def arm_dims() -> dict[str, float]:
  py = POST[3] + ARM_GAP[0]  # pocket half width
  pz0, pz1 = POST[4] - ARM_GAP[1], POST[5] + ARM_GAP[1]
  px1 = POST[1] + ARM_GAP[0]  # pocket front
  return dict(py=py, pz0=pz0, pz1=pz1, px1=px1, x1=px1 + ARM_WALL, yo=py + ARM_WALL, z0=pz0 - ARM_RAIL[1], z1=pz1 + ARM_WALL)


@lru_cache(maxsize=None)
def h12_l() -> cq.Shape:
  """H12 in L: a cap that slides over H8's post from the front (open end first) until the post touches its front wall,
  two rails under the post's bottom edges (they carry the hip), and an arm out the inboard side for the vise."""
  d = arm_dims()
  py, pz0, pz1, px1, x1, yo, z0, z1 = (d[k] for k in ("py", "pz0", "pz1", "px1", "x1", "yo", "z0", "z1"))
  body = _box(ARM_X0, x1, -yo, yo, z0, z1).fuse(_box(ARM_X0, x1, ARM_END_Y, -yo + 1.0, ARM_Z0, z1))
  body = body.cut(_box(ARM_X0 - 1, px1, -py, py, pz0, pz1))  # the post's pocket, open at the back
  body = body.cut(_box(ARM_X0 - 1, px1, -ARM_RAIL[0], ARM_RAIL[0], z0 - 1, pz0 + 0.5))  # between the rails
  # H8 prints the post's bottom face on the bed: room for its elephant's foot along the bottom edges
  for s in (1, -1):
    body = body.cut(_box(ARM_X0 - 1, px1, *sorted((s * (py - 0.01), s * (py + 1.0))), pz0 - 1.0, pz0 + 0.01))
  body = body.cut(_box(px1 - 0.01, px1 + 1.0, -py, py, pz0 - 1.0, pz0 + 0.01))
  for x, y in ARM_SET:  # inserts from below, the screws press the post up into the cap
    body = body.cut(disc(INSERT_HOLE["M4"], z0 - 1, z0 + INSERT_LEN["M4"] + 0.9, x, y))
    body = body.cut(disc(CLEAR["M4"], z0 - 1, pz0 + 1, x, y))
  return body


def arm_grip_zone() -> cq.Shape:
  """The part of the arm the vise jaws grip (L): keep the part number off it."""
  d = arm_dims()
  return _box(ARM_X0 - 1, d["x1"] + 1, ARM_END_Y - 1, ARM_END_Y + ARM_GRIP, ARM_Z0 - 1, d["z1"] + 1)


def _arm_print(s: cq.Shape) -> cq.Shape:
  """H12's print frame before to_print: the front face down (x -> -z), every wall upright, no overhangs."""
  return s.rotate(ORIGIN, cq.Vector(0, 1, 0), 90)


# --- the whole hip at a pose ---------------------------------------------------------------------------------------
NAMES = {  # key -> (label on the pictures, colour)
  "H1": ("H1 roll link outer", "tab:orange"), "H2": ("H2 roll link inner", "darkorange"), "H3": ("H3 roll hub", "tab:red"),
  "H4": ("H4 roll 608 hub", "firebrick"), "H5": ("H5 yaw link top", "tab:blue"), "H6": ("H6 roll motor ring", "royalblue"),
  "H7": ("H7 roll axle plate + stops", "navy"), "H8": ("H8 pelvis stub + vise post", "#6a51a3"),
  "H9": ("H9 6808 plate", "mediumpurple"), "H10+": ("H10 yaw stop", "deeppink"), "H10-": ("H10 yaw stop", "deeppink"),
  "H11": ("H11 cable bridge", "#1b9e9e"), "H12": ("H12 vise arm (bench)", "#bcbddc"),
}


def bearing_6808() -> cq.Shape:
  return disc(B6808["D"], *BEARING_Z).cut(disc(B6808["d"], BEARING_Z[0] - 1, BEARING_Z[1] + 1))


@lru_cache(maxsize=None)
def assembly() -> dict[str, tuple[cq.Shape, str]]:
  """key -> (shape in L at the neutral pose, body). Bodies, parent first: pelvis, yaw, roll, thigh."""
  from humanoid_cad.leg import thigh as TH

  out: dict[str, tuple[cq.Shape, str]] = {}
  out["H8"] = (h8_l(), "pelvis")
  out["H12"] = (h12_l(), "pelvis")
  out["H9"] = (h9_l(), "pelvis")
  sb = stop_blocks()
  out["H10+"], out["H10-"] = (sb["yaw stop (+)"], "pelvis"), (sb["yaw stop (-)"], "pelvis")
  out["yaw motor"] = (from_yaw(YAW.motor()), "pelvis")
  out["yaw xt30"] = (from_yaw(YAW.xt30()), "pelvis")
  for k, v in YAW.hardware().items():
    if k.startswith("M3"):
      out[f"yaw {k}"] = (from_yaw(v), "pelvis")
  out["6808"] = (bearing_6808(), "pelvis")
  out["H5"] = (h5_l(), "yaw")
  out["H6"] = (from_roll(h6_f()), "yaw")
  out["H7"] = (h7_l(), "yaw")
  out["roll motor"] = (from_roll(ROLL.motor()), "yaw")
  out["roll xt30"] = (from_roll(ROLL.xt30()), "yaw")
  for k, v in ROLL.hardware().items():
    out[f"roll {k}"] = (from_roll(v), "yaw")
  out["H1"] = (from_pitch(h1_f()), "roll")
  out["H2"] = (from_pitch(h2_f()), "roll")
  out["H3"] = (from_roll(h3_f()), "roll")
  out["H4"] = (from_roll(h4_f()), "roll")
  out["H11"] = (h11_l(), "roll")
  out["pitch motor"] = (from_pitch(PITCH.motor()), "roll")
  out["pitch xt30"] = (from_pitch(PITCH.xt30()), "roll")
  for k, v in PITCH.hardware().items():
    out[f"pitch {k}"] = (from_pitch(v), "roll")
  for k, v in TH.LINK.moving().items():
    out[k] = (from_pitch(v), "thigh")
  out["knee motor"] = (from_pitch(TH.LINK.bottom_motor()), "thigh")
  return out


def _rot4(axis, deg: float, point=(0.0, 0.0, 0.0)) -> np.ndarray:
  a = np.array(axis, float) / np.linalg.norm(axis)
  t = math.radians(deg)
  K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
  R = np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K
  T = np.eye(4)
  T[:3, :3] = R
  p = np.array(point, float)
  T[:3, 3] = p - R @ p
  return T


AX_PITCH = ((0.0, 1.0, 0.0), (0.0, 0.0, 0.0))  # the child turns about -Fz: +y for the pitch
AX_ROLL = ((-1.0, 0.0, 0.0), (0.0, 0.0, D))  # -x through the roll axis
AX_YAW = ((0.0, 0.0, 1.0), (0.0, 0.0, 0.0))


def body_T(yaw: float = 0.0, roll: float = 0.0, pitch: float = 0.0) -> dict[str, np.ndarray]:
  Ty = _rot4(AX_YAW[0], yaw, AX_YAW[1])
  Tr = Ty @ _rot4(AX_ROLL[0], roll, AX_ROLL[1])
  return {"pelvis": np.eye(4), "yaw": Ty, "roll": Tr, "thigh": Tr @ _rot4(AX_PITCH[0], pitch, AX_PITCH[1])}


def place(shape: cq.Shape, T: np.ndarray) -> cq.Shape:
  from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
  from OCP.gp import gp_Trsf

  t = gp_Trsf()
  t.SetValues(*[float(T[i][j]) for i in range(3) for j in range(4)])
  return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def posed(yaw: float = 0.0, roll: float = 0.0, pitch: float = 0.0) -> dict[str, cq.Shape]:
  T = body_T(yaw, roll, pitch)
  return {k: place(s, T[b]) for k, (s, b) in assembly().items()}


# --- checks -----------------------------------------------------------------------------------------------------------
_SEATED = {frozenset(p) for p in [("H3", "roll motor"), ("H5", "yaw motor"), ("thigh outer", "pitch motor"), ("6808", "H5"),
                                  ("6808", "H9")]}


def _is_xt30(k: str) -> bool:
  return "xt30" in k


def _sweep_axis(static: dict, moving: dict, axis, deg_list, base_T=None, stop_pairs=None) -> dict:
  """(moving key, static key) -> (worst gap, q) over the angles; moving turns about axis = (dir, point).
  stop_pairs {(moving, static): q_stop}: that pair's gap isn't counted within 5 deg of its stop (it closes there; the first-contact check proves the stop face is what meets)."""
  stop_pairs = stop_pairs or {}
  import fcl

  sobj = {k: J._bvh(v) for k, v in static.items()}
  mobj = {k: J._bvh(v) for k, v in moving.items()}
  worst = {}
  for q in deg_list:
    T = _rot4(axis[0], q, axis[1]) if base_T is None else base_T @ _rot4(axis[0], q, axis[1])
    tf = fcl.Transform(T[:3, :3], T[:3, 3])
    for mk, mo in mobj.items():
      mo.setTransform(tf)
      for sk, so in sobj.items():
        if frozenset((mk, sk)) in _SEATED:
          continue
        if (mk, sk) in stop_pairs and abs(q - stop_pairs[(mk, sk)]) < 5.0:
          continue
        g = J._gap(mo, so)
        if (mk, sk) not in worst or g < worst[(mk, sk)][0]:
          worst[(mk, sk)] = (g, float(q))
  return worst


def _first_contact(static: dict, moving: dict, axis, q_stop: float, sign: int):
  import fcl

  sobj = {k: J._bvh(v) for k, v in static.items()}
  mobj = {k: J._bvh(v) for k, v in moving.items()}
  for d in np.arange(-3.0, 6.01, 0.25):
    q = q_stop + sign * d
    T = _rot4(axis[0], q, axis[1])
    tf = fcl.Transform(T[:3, :3], T[:3, 3])
    hit = []
    for mk, mo in mobj.items():
      mo.setTransform(tf)
      for sk, so in sobj.items():
        if frozenset((mk, sk)) in _SEATED or _is_xt30(mk) or _is_xt30(sk):
          continue
        if J._gap(mo, so) < 0.05:
          hit.append(f"{mk} -> {sk}")
    if hit:
      return float(q), sorted(hit)
  return None


def _gap_problems(worst: dict, label: str, lines: list) -> list[str]:
  out = []
  closest = sorted(worst.items(), key=lambda kv: kv[1][0])
  for (mk, sk), (g, q) in closest[:6]:
    lines.append(f"  {mk} vs {sk}: closest {g:.2f} mm at {label} {q:+.0f} deg")
  for (mk, sk), (g, q) in closest:
    need = 0.0 if (_is_xt30(mk) or _is_xt30(sk)) else J.GAP_MOVING - J.MESH_TOL
    if g < need:
      out.append(f"{mk} comes within {g:.2f} mm of {sk} at {label} {q:+.0f} deg (needs {need + (0 if need == 0 else J.MESH_TOL):.1f})")
  return out


def _stops(static, moving, axis, joint, expect: dict, label: str, lines: list) -> list[str]:
  out = []
  for name, q_stop, sign in (("min", joint.q_min, -1), ("max", joint.q_max, +1)):
    first = _first_contact(static, moving, axis, q_stop, sign)
    want = expect[name]
    if first is None:
      out.append(f"{label}: nothing stops it at {q_stop:+.0f}")
      lines.append(f"  {label} stop {q_stop:+.0f}: no contact")
      continue
    q, hit = first
    lines.append(f"  {label} stop {q_stop:+.0f}: first contact at {q:+.2f} deg: {', '.join(hit)}")
    if abs(q - q_stop) > 0.75 or any(h not in want for h in hit):
      out.append(f"{label} stop {q_stop:+.0f}: first contact {hit} at {q:+.2f} (wanted {want} at {q_stop:+.0f})")
  return out


def _bb_meet(a: cq.Shape, b: cq.Shape, tol: float = 0.01) -> bool:
  p, q = a.BoundingBox(), b.BoundingBox()
  return not (p.xmax < q.xmin - tol or q.xmax < p.xmin - tol or p.ymax < q.ymin - tol or q.ymax < p.ymin - tol
              or p.zmax < q.zmin - tol or q.zmax < p.zmin - tol)


def report(step: float = 2.0) -> tuple[list[str], list[str]]:
  """(problems, lines): pieces don't overlap at neutral; the XT30s are free; the thigh swings in pitch, the roll
  link in roll (thigh at 3 pitch angles), everything below the yaw in yaw, each between its stops with the stops
  hit first."""
  from humanoid_cad.leg import thigh as TH

  out, lines = [], []
  asm = assembly()
  # 1. static overlaps at neutral
  keys = list(asm)
  shapes = {k: v[0] for k, v in asm.items()}
  for i, a in enumerate(keys):
    for b in keys[i + 1:]:
      if frozenset((a, b)) in _SEATED or (a.startswith(("pitch ", "roll ", "yaw ")) and b.startswith(("pitch ", "roll ", "yaw "))):
        continue
      if _is_xt30(a) or _is_xt30(b):
        continue
      if not _bb_meet(shapes[a], shapes[b]):
        continue
      v = shapes[a].intersect(shapes[b]).Volume()
      if v > 0.05:
        out.append(f"{a} overlaps {b} ({v:.2f} mm^3)")
  for xt, mine in (("pitch xt30", "pitch motor"), ("roll xt30", "roll motor"), ("yaw xt30", "yaw motor")):
    for k in keys:
      if k in (xt, mine) or _is_xt30(k) or not _bb_meet(shapes[k], shapes[xt]):
        continue
      v = shapes[k].intersect(shapes[xt]).Volume()
      if v > 1e-3:
        out.append(f"{k} blocks the {xt.split()[0]} motor's XT30 ({v:.1f} mm^3)")
  # 2. pitch: the thigh against the roll link (the standard joint sweep, in the pitch frame)
  static = {"H1": to_pitch(shapes["H1"]), "H2 plate": h2_f(stops=False), "H3": to_pitch(shapes["H3"]),
            "H4": to_pitch(shapes["H4"]), "H7": to_pitch(shapes["H7"]), "H11": to_pitch(shapes["H11"]), **PITCH.stops(),
            **{k: v for k, v in PITCH.hardware().items()}}
  moving = {**TH.LINK.moving(), "knee motor": TH.LINK.bottom_motor()}
  p, l, _ = J.sweep(PITCH, static, moving, step, child="thigh")
  out += [f"pitch: {x}" for x in p]
  lines += ["hip pitch (thigh T1-T4 + knee motor vs the roll link, the roll axle plate, the stops):"] + l
  # 3. roll: the roll link (+ the thigh at 3 pitch angles) against the yaw link
  ystatic = {k: s for k, (s, b) in asm.items() if b == "yaw"}
  rmoving = {k: s for k, (s, b) in asm.items() if b == "roll"}
  for qp in (PITCH.q_min, 0.0, PITCH.q_max):
    T = _rot4(AX_PITCH[0], qp, AX_PITCH[1])
    for k, (s, b) in asm.items():
      if b == "thigh":
        rmoving[f"{k} @pitch {qp:+.0f}"] = place(s, T)
  qs = np.arange(ROLL.q_min + step / 2, ROLL.q_max, step / 2)
  worst = _sweep_axis(ystatic, rmoving, AX_ROLL, qs, stop_pairs={("H1", "H7"): ROLL.q_min, ("H2", "H7"): ROLL.q_max})
  lines.append("hip roll (roll link + pitch motor + thigh at pitch -80 / 0 / +40 vs the yaw link):")
  out += [f"roll: {x}" for x in _gap_problems(worst, "roll", lines)]
  stop_moving = {k: v for k, v in rmoving.items() if "@pitch" not in k}
  out += _stops(ystatic, stop_moving, AX_ROLL, ROLL, {"min": ["H1 -> H7"], "max": ["H2 -> H7"]}, "roll", lines)
  # 4. yaw: everything below against the pelvis stub
  pstatic = {k: s for k, (s, b) in asm.items() if b == "pelvis" and k != "6808"}
  ymoving = {k: s for k, (s, b) in asm.items() if b in ("yaw", "roll", "thigh") and not k.startswith(("thigh", "knee"))}
  qs = np.arange(YAW.q_min + step / 2, YAW.q_max, step / 2)
  worst = _sweep_axis(pstatic, ymoving, AX_YAW, qs, stop_pairs={("H5", "H10-"): YAW.q_min, ("H5", "H10+"): YAW.q_max})
  lines.append("hip yaw (yaw link + roll link + motors vs the pelvis stub):")
  out += [f"yaw: {x}" for x in _gap_problems(worst, "yaw", lines)]
  out += _stops(pstatic, ymoving, AX_YAW, YAW, {"min": ["H5 -> H10-"], "max": ["H5 -> H10+"]}, "yaw", lines)
  # 5. the leads' free loops at the pitch and roll joints
  p, l = cable_report()
  return out + p, lines + l


# --- cables -----------------------------------------------------------------------------------------------------------
def lead_out() -> np.ndarray:
  """Where the pitch motor's lead leaves its XT30 plug's keep-out (front-inboard-middle of the box)."""
  b = from_pitch(PITCH.xt30()).BoundingBox()
  return np.array([b.xmax - 3.0, b.ymin + 3.0, (b.zmin + b.zmax) / 2])


def cable_runs() -> list[tuple]:
  """(label, (body, point), (body, point), leads, trim at each end, joint swept, parts not checked). A straight line
  between two anchors: when the bodies differ it's a free loop (the real lead has slack and bows; the line is its
  tightest path). The trims keep the line's round ends out of the channel each end sits in."""
  e = (TROUGH_E[0], CAB_Y, TROUGH_E[1])
  x = (TROUGH_X[0], CAB_Y, TROUGH_X[1])
  top = (TROUGH_X[0], 0.0, NOSE_Z[0])
  return [
    ("pitch loop: knee + 2 ankle leads, thigh -> H11's trough", ("thigh", THIGH_LEAD), ("roll", e), 3, (3.0, 0.0), "pitch",
     ("H11",)),  # with the thigh well forward the leads wrap round the trough's round lower end: that's its job
    ("roll loop: all 4 leads, H11's trough -> H7's nose", ("roll", x), ("yaw", top), 4, (11.0, 8.0), "roll", ()),
    ("pitch motor lead, plug -> H11's groove (one body)", ("roll", tuple(lead_out())), ("roll", LEAD_IN), 1, (0.0, 0.0), "pitch",
     ("pitch xt30",)),
  ]


def cable_report(step: float = 5.0) -> tuple[list[str], list[str]]:
  """Each free loop's line (a round bundle of its leads) against every part, over its joint's range (the roll loop
  also with the thigh at -80 / 0 / +40), plus how much its length changes (the slack it needs)."""
  import fcl

  asm = assembly()
  objs = {k: (J._bvh(s), b) for k, (s, b) in asm.items()}
  out, lines = [], ["cables (free loops as straight lines, round bundles; need %.1f mm):" % CABLE_GAP]
  for label, (ba, pa), (bb, pb), n, (ta, tb), joint, ignore in cable_runs():
    r = bundle_d(n) / 2
    if joint == "pitch":
      poses = [(0.0, 0.0, q) for q in np.arange(PITCH.q_min, PITCH.q_max + 0.01, step)]
    else:
      poses = [(0.0, q, p) for q in np.arange(ROLL.q_min, ROLL.q_max + 0.01, step) for p in (PITCH.q_min, 0.0, PITCH.q_max)]
    worst, lens = {}, []
    for pose in poses:
      T = body_T(*pose)
      for k, (o, b) in objs.items():
        o.setTransform(fcl.Transform(T[b][:3, :3], T[b][:3, 3]))
      a = (T[ba] @ np.append(pa, 1.0))[:3]
      c = (T[bb] @ np.append(pb, 1.0))[:3]
      lens.append(float(np.linalg.norm(c - a)))
      cap = _capsule(a, c, r, ta, tb)
      for k, (o, b) in objs.items():
        if k in ignore:
          continue
        g = J._gap(cap, o)
        if k not in worst or g < worst[k][0]:
          worst[k] = (g, pose)
    close = sorted(worst.items(), key=lambda kv: kv[1][0])
    span = f"length {min(lens):.0f}..{max(lens):.0f} mm" if ba != bb else f"length {lens[0]:.0f} mm"
    lines.append(f"  {label}: {n} lead(s), ~{2 * r:.1f} mm round; {span}; closest: "
                 + ", ".join(f"{k} {g:.1f} mm @ (yaw, roll, pitch) {tuple(round(float(v)) for v in p)}" for k, (g, p) in close[:3]))
    for k, (g, p) in close:
      if g < CABLE_GAP:
        out.append(f"cable: {label} comes within {g:.2f} mm of {k} at (yaw, roll, pitch) {tuple(round(float(v)) for v in p)}")
  return out, lines


def _capsule(a, b, r: float, trim_a: float, trim_b: float):
  import fcl

  v = b - a
  L = float(np.linalg.norm(v))
  d = v / L
  a2, b2 = a + d * trim_a, b - d * trim_b
  Lc = max(float(np.linalg.norm(b2 - a2)), 0.1)
  z = np.array([0.0, 0.0, 1.0])
  ax = np.cross(z, d)
  s, c = float(np.linalg.norm(ax)), float(z @ d)
  if s < 1e-9:
    R = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
  else:
    k = ax / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + s * K + (1 - c) * K @ K
  return fcl.CollisionObject(fcl.Capsule(r, Lc), fcl.Transform(R, (a2 + b2) / 2))


# --- parts --------------------------------------------------------------------------------------------------------------
def coupon_pocket() -> cq.Shape:
  """C6a: H9's 6808 pocket + lip in a ring (print pocket entry down, like H9)."""
  h = P2_Z[1] - P2_Z[0]
  body = disc(66.0, 0.0, h).cut(disc(POCKET_6808, -1.0, B6808["B"])).cut(disc(LIP_6808, -1.0, h + 1))
  return body.cut(chamfer_cone(POCKET_6808 / 2, 0.6, 0.0, into=+1))


def coupon_journal() -> cq.Shape:
  """C6b: H5's shoulder + journal (bearing seat length + 2), hollow (print the shoulder down)."""
  body = disc(43.0, 0.0, 1.5).fuse(disc(JOURNAL_D, 1.5, 1.5 + B6808["B"] + 2.0))
  return body.cut(disc(28.0, -1.0, 20.0))


def build() -> list[Part]:
  for j in (PITCH, ROLL, YAW):
    j.check_stack()
  ring_fit = lambda j: dict(lift=(0.0, 0.0, 1.0), min_gap=(J.BORE - rs01.SPIGOT_D) / 2 - 0.01, uses=("front_m3",),  # noqa: E731
                            hole_claims={"front_m3": j.motor_angles(j.m3_theta)}, keepouts=(("XT30 plug + cable", j.xt30()),))
  hub_fit = dict(lift=(0.0, 0.0, 1.0), min_gap=PIN_LOCATE - 0.01, uses=("output_m4",), rotating_gap=J.GAP_MOVING)
  delta = (rs01.OUTPUT_M4_ANGLES[0] - (R3_HOLES[0] - ROLL.spin)) % 60  # H3's own hole pattern lined up with the output's
  m3 = lambda j: ", ".join(f"{t:.0f}" for t in j.m3_theta)  # noqa: E731
  specs = [
    ("H1_hip_roll_link_outer", "Hip: roll link, outer (pitch motor ring + cup + side plate)", h1_f(), True,
     PITCH.to_motor(h1_f()), ring_fit(PITCH), 1,
     f"Pitch motor (M02's place) front face: 4 x M3 x 12 + washers at F angles {m3(PITCH)}, XT30 pointing FORWARD "
     "(its lead runs inboard in front of the motor to H11's groove). 5 x M4 x 16 from this part's outer face (heads in the "
     "counterbores): 2 into H3's inserts, 1 into H4's, 2 (the front ear) into H11's. "
     "Print the ring's flat face down, 5 walls, 40% gyroid."),
    ("H2_hip_roll_link_inner", "Hip: roll link, inner (pitch axle plate + pitch stops -80 / +40)", h2_f(), True, None, {}, 1,
     f"Pitch shoulder bolt (ISO 7379 8 x 16, M6 nylock) from outside through the {AXLE_D} hole into T2's 608, as L4b. "
     f"Stops at {PITCH.q_min:+.0f} (thigh forward) / {PITCH.q_max:+.0f} (back). 5 x M4 x 16 from the outer face into H3 (2), "
     "H4 (1) and H11 (2, the front ear). Print the outer face down, stops up."),
    ("H3_hip_roll_hub", "Hip: roll hub (on the roll motor's output)", h3_f(), True,
     ROLL.to_motor(h3_f()).rotate(ORIGIN, Z, delta), hub_fit, 1,
     "6 x M4 x 16 WITHOUT washers into the roll motor's output (5.5 mm of thread; washers would push the counterbores "
     "into the side inserts). 4 M4 inserts in the two side faces (2 each, below the axis). Print the screw face down, bosses up."),
    ("H4_hip_roll_608_hub", "Hip: roll 608 hub (inner end of the roll link)", h4_f(), True, None, {}, 1,
     "Press a 608-2RS in from the chamfered side (pocket 22.15, the PETG fit from D20). 2 M4 inserts (one in each side lug). "
     "The roll axle's nut sits between the lugs: hold it with a 10 mm wrench from below. Print the pocket entry down."),
    ("H5_hip_yaw_link_top", "Hip: yaw link top (yaw output hub + 6808 journal + plate + yaw stop tab)", to_yaw(h5_l()), True,
     YAW.to_motor(to_yaw(h5_l())), hub_fit, 1,
     "FIRST: 6 x M4 x 16 + washers up into the yaw motor's output through the counterbores (long hex key). The 6808 slides "
     "over the journal onto the shoulder (inside H9). 2 M4 inserts underneath for H7; 4 x M4 x 16 down through the rear "
     "lugs into H6. Print the plate's underside down."),
    ("H6_hip_roll_motor_ring", "Hip: roll motor ring + cup (bolted up to H5)", h6_f(), True,
     ROLL.to_motor(h6_f()), ring_fit(ROLL), 1,
     f"Roll motor front face: 6 x M3 x 12 + washers at F angles {m3(ROLL)}, XT30 pointing up. 4 M4 inserts in the lug "
     "tops (holes 13 deep: the M4 x 16s from H5 pass through the inserts). Print the ring's flat face down."),
    ("H7_hip_roll_axle_plate", "Hip: roll axle plate + roll stops (-30 out / +25 in)", h7_l(), True, None, {}, 1,
     "Roll shoulder bolt (ISO 7379 8 x 16) from the front through the plate into H4's 608, M6 nylock on the race "
     "inside. 2 x M4 x 16 from below (heads under the top block) up into H5's inserts. The two sloped faces under the top "
     "block are the roll stops: H1 / H2's flat tops land on them. The nose in front carries the four leads forward under "
     "H5's tab: they come up into its open underside behind the narrow part, then press up through the 4 mm slot. "
     "Print the top face down."),
    ("H8_hip_pelvis_stub_top", "Hip (bench): pelvis stub top: yaw motor ring + cup + vise post", to_yaw(h8_l()), True,
     YAW.to_motor(to_yaw(h8_l())), ring_fit(YAW), 1,
     f"Yaw motor front face (output down): 6 x M3 x 12 + washers at F angles {m3(YAW)}, XT30 pointing outboard. 3 M4 inserts "
     "in the column pads. The bench vise grips the post's two side faces (40 mm apart). Print the ring face down; 30% infill."),
    ("H9_hip_6808_plate", "Hip (bench): 6808 plate + columns", h9_l(), False, None, {}, 1,
     "Press a 6808-2RS (40 x 52 x 7) in from below onto the lip (pocket 52.2: check with C6a first). 3 x M4 x 16 from "
     "below up through the columns into H8. 4 M4 inserts underneath for the yaw stops. Print the bottom face down."),
    ("H10_hip_yaw_stop", "Hip (bench): yaw stop block", stop_blocks()["yaw stop (+)"].rotate(ORIGIN, Z, -YAW.q_max), False,
     None, {}, 2, "2 x M4 x 16 from below into H9's inserts each. The H5 tab lands on one at -30 and the other at +42."),
    ("H11_hip_cable_bridge", "Hip: cable bridge (front of the roll link: the leads' trough + the pitch lead's groove)",
     h11_l(), True, None, {}, 1,
     "4 M4 inserts, 2 in each end face. Sits between H1's and H2's front ears: 4 x M4 x 16 from their outer faces. "
     "Lay the knee + 2 ankle leads up into the trough from its open back (they come up between the thigh plates, in front "
     "of the pitch axle, with a loose loop there); press the pitch motor's lead up into the groove under the bar from "
     "below, front to back, so it joins them in the trough; all four leave the trough's top together. "
     "PETG (no motor contact). Print the top face down; supports ON, build plate only, under the trough's top end "
     "(as printed: the arm's low end beside the bar, whose two walls start 8 mm off the bed; found 2026-12-10 when the builder "
     "sliced it). Sand those edges smooth after: the four leads leave the trough there."),
    ("H12_hip_vise_arm", "Hip (bench): vise arm (slides onto H8's post; the vise grips its inboard end)",
     _arm_print(h12_l()), False, None, {}, 1,
     "Slide it onto H8's post from the front, open end first, until the post touches the front wall; the post's bottom "
     "edges sit on the two rails (H9's front column passes between them). 2 M4 inserts from below into the rails, then "
     "2 x M4 x 16 from below as set screws: snug, so the post presses up into the cap (they only stop it sliding). "
     f"The vise grips the arm's front and back faces over its last {ARM_GRIP:.0f} mm (the inboard end), jaws "
     "upright, the hip hanging off the jaws' end over the bench edge: the vise and bench are then INBOARD of the leg and "
     "the thigh swings forward and back freely; rolled inward the foot goes ~22 cm in under the bench. "
     "PETG (no motor contact), 0.2 mm, 4 walls, 40% gyroid, 6 top + 6 bottom layers, no supports (final, 2026-12-10). The jaws squeeze the faces that print as the top and bottom skins: the vise only needs ~1 kN (the hanging hip and the roll test turn the arm about the clamp axis, held by friction alone), ~1 MPa on the 60 x 32 grip, well inside 40% gyroid. Snug the vise, don't crank it; rubber or card in the jaws doubles the grip for the same squeeze. Print the front face down (as exported)."),
    ("C6a_6808_pocket_coupon", "Coupon: 6808 pocket (H9's)", coupon_pocket(), False, None, {}, 1,
     "Print first: the 6808 should press in with a firm thumb press and stay (like the 608 at 22.15)."),
    ("C6b_6808_journal_coupon", "Coupon: 6808 journal (H5's)", coupon_journal(), False, None, {}, 1,
     "Print first: the 6808's inner race should slide on by hand without wobble."),
  ]
  # Part numbers are engraved by the build (features.label_part); keep them off faces that carry load or contact.
  keepout = {"H10_hip_yaw_stop": _box(30.0, 50.0, -1.0, TAB[2] + 1.0, -1.0, 12.0)}  # the face the H5 tab lands on (y 6)
  keepout["H12_hip_vise_arm"] = _arm_print(arm_grip_zone()).translate(  # where the jaws grip, in the print frame
    cq.Vector(0, 0, -_arm_print(h12_l()).BoundingBox().zmin))
  for ring_part in ("H1_hip_roll_link_outer", "H6_hip_roll_motor_ring", "H8_hip_pelvis_stub_top"):
    keepout[ring_part] = disc(2 * 41.0, 3.5, 4.5)  # the ring face against the motor's front face (print z 4): hidden, clamped
  SUPPORTED = {"H11_hip_cable_bridge"}  # pieces that start in mid-air as printed (checks.island_problems)
  out = []
  for name, title, body, flip, assembled, fit, qty, notes in specs:
    mat = "ABS" if name in ABS_PARTS else MATERIAL
    p = Part(name, title, mat, qty, to_print(body, flip=flip, material=mat), notes=notes,
             extra={"f": body, **({"label_keepout": keepout[name]} if name in keepout else {}),
                    **({"supports": "build plate only, under the arm's low end (the trough's top)"} if name in SUPPORTED else {})})
    if assembled is not None:
      p.assembled = assembled
      for k, v in fit.items():
        setattr(p, k, v)
    out.append(p)
  return out


# --- pictures ----------------------------------------------------------------------------------------------------------
OLD = "#9ec5e8"  # already printed (the thigh)
MOTOR = "#7a7a7a"


def _colour(k: str) -> str:
  if k in NAMES:
    return NAMES[k][1]
  if "motor" in k:
    return MOTOR
  if k.startswith("thigh"):
    return OLD
  if k == "6808":
    return "#c9b037"
  return "#3a3a3a"


def _scene(parts: dict[str, cq.Shape], tol: float = 0.6):
  from humanoid_cad import preview

  tris, cols = [], []
  for k, s in parts.items():
    m = preview.mesh(s, tol)
    tris.append(m.vertices[m.faces])
    cols.append(np.tile(np.array(__import__("matplotlib").colors.to_rgb(_colour(k))), (len(m.faces), 1)))
  return np.concatenate(tris), np.concatenate(cols)


def _draw(ax, parts: dict[str, cq.Shape], elev: float, azim: float, lo, hi, labels: dict | None = None) -> None:
  from mpl_toolkits.mplot3d.art3d import Poly3DCollection

  tris, cols = _scene(parts)
  n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
  n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
  e, a = math.radians(elev), math.radians(azim)
  view = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
  keep = n @ view > 0
  light = np.array([0.3, -0.5, 0.8]) / np.linalg.norm([0.3, -0.5, 0.8])
  light = 0.5 * light + 0.5 * view
  light /= np.linalg.norm(light)
  shade = 0.35 + 0.65 * np.clip(n[keep] @ light, 0, 1)
  pc = Poly3DCollection(tris[keep], facecolors=np.clip(cols[keep] * shade[:, None], 0, 1), edgecolors="none")
  ax.add_collection3d(pc)
  lo, hi = np.array(lo, float), np.array(hi, float)
  ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
  ax.set_box_aspect(tuple(hi - lo))
  ax.view_init(elev=elev, azim=azim)
  ax.set_axis_off()
  for k, (txt, p) in (labels or {}).items():
    c = _colour(k)
    ax.text(*p, txt, color="#333333" if c in (MOTOR, OLD) else c, fontsize=9, fontweight="bold", ha="center", zorder=100,
            bbox=dict(fc="white", ec=c, lw=0.6, alpha=0.85))


def _visible(parts: dict[str, cq.Shape], thigh_full: bool = False) -> dict[str, cq.Shape]:
  keep = {}
  for k, s in parts.items():
    if "xt30" in k or (k.startswith(("thigh knee", "knee motor")) and not thigh_full):
      continue
    keep[k] = s
  return keep


def _label_points(parts: dict[str, cq.Shape], keys, off=(0, 0, 8)) -> dict:
  out = {}
  for k in keys:
    if k not in parts:
      continue
    bb = parts[k].BoundingBox()
    txt = NAMES[k][0] if k in NAMES else k
    out[k] = (txt, (bb.center.x + off[0], bb.center.y + off[1], bb.zmax + off[2]))
  return out


def _legend(fig, keys, loc=(0.5, 0.015)) -> None:
  from matplotlib.patches import Patch

  seen, handles = set(), []
  for k in keys:
    lab = NAMES[k][0] if k in NAMES else k
    if lab in seen:
      continue
    seen.add(lab)
    handles.append(Patch(color=_colour(k), label=lab))
  fig.legend(handles=handles, loc="lower center", bbox_to_anchor=loc, ncol=min(len(handles), 6), fontsize=11, frameon=False)


def _bounds(parts: dict[str, cq.Shape], pad: float = 6.0):
  lo = np.array([1e9] * 3)
  hi = -lo
  for s in parts.values():
    bb = s.BoundingBox()
    lo = np.minimum(lo, (bb.xmin, bb.ymin, bb.zmin))
    hi = np.maximum(hi, (bb.xmax, bb.ymax, bb.zmax))
  return lo - pad, hi + pad


def _exploded(base: dict[str, cq.Shape]) -> dict[str, cq.Shape]:
  T = {"H12": (110, 0, 190), "H8": (0, 0, 150), "yaw motor": (0, 0, 150), "H9": (0, 0, 95), "6808": (0, 0, 70), "H10+": (0, 0, 48),
       "H10-": (0, 0, 48), "H5": (0, 0, 22), "H6": (-60, 0, 0), "roll motor": (-60, 0, 0), "H7": (60, 0, -15),
       "H3": (-20, 0, -45), "H4": (15, 0, -65), "H11": (70, 0, -55), "H1": (0, 85, -75), "pitch motor": (0, 85, -75), "H2": (0, -85, -75),
       "thigh outer": (0, 25, -150), "thigh inner": (0, -25, -150)}
  follow = {"yaw M3": "H8", "roll M3": "H6", "pitch M3": "H1", "roll axle": "H7", "pitch axle": "H2"}
  out = {}
  for k, sh in base.items():
    off = T.get(k)
    if off is None:
      off = next((T[v] for p, v in follow.items() if k.startswith(p)), (0, 0, 0))
    out[k] = sh.translate(cq.Vector(*off))
  return out


PIECES = ["H1", "H2", "H3", "H4", "H5", "H6", "H7", "H8", "H9", "H10+", "H11", "6808", "thigh outer", "pitch motor"]


def render(out_dir) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  out_dir = __import__("pathlib").Path(out_dir)
  base = _visible(posed())
  lo, hi = _bounds(base)

  # 1. the hip put together, two sides
  fig = plt.figure(figsize=(20, 12.5))
  fig.suptitle("Leg D hip (left leg) on the bench stub. Yaw motor on top (output down), roll motor behind (output "
               "forward), pitch motor outboard.\nPALE BLUE = thigh T1/T2 (already printed, unchanged). GREY = motors.",
               fontsize=14)
  for i, (el, az, title) in enumerate(((16, 35, "from the front, outboard side"), (16, -145, "from behind, inboard side"))):
    ax = fig.add_axes((0.0 + 0.5 * i, 0.08, 0.5, 0.8), projection="3d")
    _draw(ax, base, el, az, lo, hi)
    ax.set_box_aspect(tuple(hi - lo), zoom=1.15)
    fig.text(0.25 + 0.5 * i, 0.89, title, fontsize=13, ha="center")
  _legend(fig, PIECES + ["yaw motor"])
  fig.savefig(out_dir / "H_hip_assembly.png", dpi=80)
  plt.close(fig)

  # 2. pulled apart, every piece labelled
  ex = _exploded(base)
  lo2, hi2 = _bounds(ex)
  fig = plt.figure(figsize=(16, 19))
  ax = fig.add_axes((0.0, 0.0, 1.0, 0.95), projection="3d")
  _draw(ax, ex, 12, 35, lo2, hi2, _label_points(ex, ["H1", "H2", "H3", "H4", "H5", "H6", "H7", "H8", "H9", "H10+", "H10-", "H11",
                                                    "pitch motor", "roll motor", "yaw motor", "thigh outer", "6808"], off=(0, 0, 6)))
  ax.set_box_aspect(tuple(hi2 - lo2), zoom=1.2)
  fig.suptitle("The hip pulled apart: each piece moved straight out from where it sits (yaw link blue, roll link orange/red, "
               "bench pelvis stub purple)", fontsize=13)
  fig.savefig(out_dir / "H_hip_exploded.png", dpi=75)
  plt.close(fig)

  # 3. the three joints at their stops
  fig = plt.figure(figsize=(21, 14.5))
  fig.suptitle("Each joint at its hard stops (left leg). Pitch: from outboard, front to the LEFT. Roll: from the front, "
               "outboard to the RIGHT. Yaw: from above with the pelvis stub hidden, front UP, outboard LEFT.", fontsize=13)
  hide_top = ("H8", "H9", "yaw motor", "yaw M3", "6808")
  poses = [(dict(pitch=PITCH.q_min), "pitch -80: thigh forward", 0, 90, False),
           (dict(pitch=PITCH.q_max), "pitch +40: thigh back", 0, 90, False),
           (dict(roll=ROLL.q_min), "roll 30 out: H1 on H7's outer slope", 0, 0, False),
           (dict(roll=ROLL.q_max), "roll 25 in: H2 on H7's inner slope", 0, 0, False),
           (dict(yaw=YAW.q_min), "yaw 30 toe-in: H5's tab on one H10", 90, 180, True),
           (dict(yaw=YAW.q_max), "yaw 42 toe-out: H5's tab on the other H10", 90, 180, True)]
  for i, (kw, title, el, az, top) in enumerate(poses):
    r, c = divmod(i, 3)
    ax = fig.add_axes((c / 3, 0.49 - 0.48 * r, 1 / 3, 0.41), projection="3d")
    fig.text(c / 3 + 1 / 6, 0.91 - 0.48 * r, title, fontsize=12, ha="center")
    parts = _visible(posed(**kw), thigh_full=not top)
    if top:
      parts = {k: v for k, v in parts.items() if not k.startswith(hide_top) and not k.startswith(("thigh", "knee"))}
      lo3, hi3 = np.array([-110.0, -110.0, -60.0]), np.array([110.0, 110.0, 110.0])
    else:
      lo3, hi3 = (np.array([-270.0, -60.0, -290.0]), np.array([250.0, 70.0, 160.0])) if az == 90 else \
                 (np.array([-60.0, -170.0, -290.0]), np.array([70.0, 170.0, 160.0]))
    _draw(ax, parts, el, az, lo3, hi3)
    ax.set_box_aspect(tuple(hi3 - lo3), zoom=1.3 if not top else 1.15)
  fig.savefig(out_dir / "H_hip_stops.png", dpi=80)
  plt.close(fig)

  # 4. the roll stops as a cut through H7 (from the front)
  from humanoid_cad import preview
  import trimesh

  fig, axes = plt.subplots(1, 3, figsize=(21, 8))
  fig.suptitle("Cut through the roll axle plate H7 (3 mm in front of its back face), seen from the front, outboard to the "
               "RIGHT. + = the roll axis. The roll link's flat top lands flat on H7's sloped face at each stop.", fontsize=12)
  for ax, q, title in zip(axes, (0.0, ROLL.q_min, ROLL.q_max), ("neutral", "30 out: H1 on the outer slope", "25 in: H2 on the inner slope")):
    parts = posed(roll=q)
    for k in ("H1", "H2", "H4", "H5", "H7", "pitch motor", "thigh outer", "thigh inner"):
      m = preview.mesh(parts[k], 0.3)
      segs = trimesh.intersections.mesh_plane(m, plane_normal=[1, 0, 0], plane_origin=[3.0, 0, 0])
      for sgm in segs:
        ax.plot(sgm[:, 1], sgm[:, 2], color=_colour(k), lw=1.6)
      ax.plot([], [], color=_colour(k), lw=3, label=NAMES[k][0] if k in NAMES else k)
    ax.plot([0], [D], "k+", ms=14)
    ax.set_aspect("equal")
    ax.set_xlim(-70, 70); ax.set_ylim(-40, 90)
    ax.set_title(title, fontsize=12)
    ax.set_xlabel("y (mm, + = outboard)"); ax.set_ylabel("z (mm above the pitch axis)")
    ax.grid(alpha=0.3)
  axes[0].legend(loc="lower left", fontsize=9)
  fig.tight_layout(rect=(0, 0, 1, 0.92))
  fig.savefig(out_dir / "H_hip_roll_stops_cut.png", dpi=80)
  plt.close(fig)
  render_cables(out_dir)


CABLE_COLOURS = {"lead run": "#00a651", "lead loop": "#9be59b", "lead pitch": "#ff7f0e", "lead roll": "#d62728",
                 "lead thigh": "#b8e6b8"}


def cable_paths() -> dict[str, tuple[list, float]]:
  """The leads as polylines (L, neutral pose) for the pictures: key -> (points, bundle diameter)."""
  _, L, u, _ = _trough_frame()
  e = np.array([TROUGH_E[0], CAB_Y, TROUGH_E[1]])
  x = np.array([TROUGH_X[0], CAB_Y, TROUGH_X[1]])
  ro = from_roll(ROLL.xt30()).BoundingBox()
  r_top = ((ro.xmin + ro.xmax) / 2, (ro.ymin + ro.ymax) / 2, ro.zmax)
  return {
    "lead thigh: knee + ankles (the thigh's next revision)": ([(0, CAB_Y, -150), THIGH_LEAD], bundle_d(3)),
    "lead loop pitch": ([THIGH_LEAD, tuple(e - 4 * u)], bundle_d(3)),
    "lead run trough": ([tuple(e - 4 * u), tuple(e), tuple(x)], bundle_d(3)),
    "lead loop roll": ([tuple(x), (TROUGH_X[0], 0.0, 55.0)], bundle_d(4)),
    "lead run nose": ([(TROUGH_X[0], 0.0, 55.0), (TROUGH_X[0] + 8, 0.0, 58.0), (NOSE_X[1] + 3, 0.0, 58.0)], bundle_d(4)),
    "lead loop yaw (bench: hangs free)": ([(NOSE_X[1] + 3, 0.0, 58.0), (75.0, 0.0, 66.0), (88.0, 0.0, 85.0)], bundle_d(4)),
    "lead pitch motor": ([tuple(lead_out()), LEAD_IN, (TROUGH_X[0] - 4.0, CAB_Y, LEAD_IN[2])], bundle_d(1)),
    "lead roll motor": ([r_top, (r_top[0], r_top[1], r_top[2] + 25.0)], bundle_d(1)),
  }


def _tube(pts, d: float) -> cq.Shape:
  out = None
  for a, b in zip(pts[:-1], pts[1:]):
    a, b = np.array(a, float), np.array(b, float)
    v = b - a
    c = cq.Solid.makeCylinder(d / 2, float(np.linalg.norm(v)), cq.Vector(*a), cq.Vector(*(v / np.linalg.norm(v))))
    c = c.fuse(cq.Solid.makeSphere(d / 2, cq.Vector(*b)))
    out = c if out is None else out.fuse(c)
  return out


def render_cables(out_dir) -> None:
  import matplotlib
  import matplotlib.pyplot as plt

  matplotlib.use("Agg")
  out_dir = __import__("pathlib").Path(out_dir)
  base = {k: v for k, v in _visible(posed()).items() if not k.startswith(("H8", "H9", "H10", "yaw motor", "yaw M3", "6808"))}
  tubes = {k: _tube(pts, d) for k, (pts, d) in cable_paths().items()}
  colour = lambda k: next((c for p, c in CABLE_COLOURS.items() if k.startswith(p)), None)  # noqa: E731
  old = globals()["_colour"]
  globals()["_colour"] = lambda k: colour(k) or old(k)
  try:
    fig = plt.figure(figsize=(21, 12))
    fig.suptitle("Where the motor leads run (left hip). DARK GREEN = in a channel: H11's trough, H7's nose. PALE GREEN = "
                 "free loops at the pitch, roll and yaw joints.\nORANGE = the pitch motor's lead (its plug now faces "
                 "forward) in the groove under H11's bar. RED = the roll motor's lead, straight up at the back. "
                 "H11 = the new cable bridge (teal).", fontsize=13)
    hidden = ("H2", "thigh inner", "H4", "pitch axle head", "pitch axle nut")
    views = [((15, 30), "from the front, outboard side", {}),
             ((6, -90), "from the inboard side (H2, H4 and the inner thigh hidden), front to the RIGHT", hidden)]
    lo, hi = np.array([-95.0, -60.0, -75.0]), np.array([95.0, 70.0, 135.0])
    for i, ((el, az), title, hide) in enumerate(views):
      parts = {k: v for k, v in base.items() if not k.startswith(hide or ("@",))}
      parts.update(tubes)
      ax = fig.add_axes((0.5 * i, 0.03, 0.5, 0.85), projection="3d")
      _draw(ax, parts, el, az, lo, hi)
      ax.set_box_aspect(tuple(hi - lo), zoom=1.45)
      fig.text(0.25 + 0.5 * i, 0.87, title, fontsize=13, ha="center")
    fig.savefig(out_dir / "H_hip_cables.png", dpi=75)
    plt.close(fig)
  finally:
    globals()["_colour"] = old
