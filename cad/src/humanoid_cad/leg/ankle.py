"""L2 leg D: the ankle joint and the foot (2026-11-30, the builder: "go ahead with the rest of the design").

Frame F (the knee's frame, as calf.py / shin_pr.py): X forward, Y up the leg (ankle centre A at y = -SHIN),
Z along the knee axis (leg y = 26 - z: outboard at small z). The left leg.

Two hinges, like a human ankle (the subtalar joint sits below the ankle joint):
  pitch  axis along Z through A, in the shin's two cheeks (SA outboard z 4..18, SI inboard z 36..46.5): a 608
         in each, the KNUCKLE clamped between their inner races by an ISO 7379 8 x 30 (M6 nut on SI's side).
  roll   axis along X, E = 22 mm below A at the leg's centre plane (z 26): the knuckle's lower end between the
         FOOT CHEEKS (front + back), a 608 in each, clamped by an ISO 7379 8 x 40 (M6 nut at the back).
  (Both axes through one point doesn't fit: the shin cheeks are 18 mm apart and the LO motor sits 35 mm above
  A, so a cross's roll bearings would hit the cheeks. 22 mm down, the foot cheeks pass under the shin cheeks.
  pushrod.py with roll_drop 22: walking loads +3% RMS on the busier ankle motor.)

Hard stops (power-up zeroing drives into them gently, like the knee's):
  pitch  horns on the knuckle meet the front / back faces of SI's crown at -35 (toe up) / +20 (toe down)
  roll   a roof-shaped saddle on the foot cheeks under the knuckle: its two slopes meet the knuckle's flat
         bottom at +-20

Foot: SOLE (160 x 80, 8 thick) + TPU PAD (3) + the two FOOT CHEEKS (each with half the saddle) + two HEEL POSTS
at the rods' foot points (43.75 behind A, +-30 to the sides, at A's height), each holding a swivel YOKE: the
rod end's M5 pin runs through the yoke along Z, and the yoke turns on two M5 pivots along X through the rod
end's ball centre, so the pin follows the rod's sideways lean (up to ~26 deg; the rod end allows 13). The rod
tips 18 deg back .. 36 deg forward relative to the foot: the yoke's front bar stays low (7.5 above the pin).
"""

from __future__ import annotations

import math

import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, X, Y, Z, disc, to_print
from humanoid_cad.leg import calf as C
from humanoid_cad.leg import joint as J
from humanoid_cad.leg import shin_pr as SP
from humanoid_cad.leg.joint import BEARING_LIP_D, BEARING_OD, BEARING_W, BOSS_D, AXLE_D, HEAD_D, HEAD_H, LIP_T, NUT_AF, NUT_H, POCKET_D, THREAD_L, _box
from humanoid_cad.part import Part
from humanoid_cad.tolerances import BEARING_BORE_PETG, CLEAR, COUNTERBORE, INSERT_HOLE, INSERT_LEN

L = C.L
AY = -C.SHIN
A3 = cq.Vector(0.0, AY, 0.0)
AZ = 26.0  # the leg's centre plane: the roll axle, the foot's centre
E = L.roll_drop  # 22
RY = AY - E
RX = C.ROD_X  # -43.75: the rods' foot points
MATERIAL = "PETG"
# The rod's load path (heel posts, swivel yokes, cranks) in carbon-fibre nylon, sized for 1000 N (the builder, 2026-12-03: he
# has PA6-CF20 and hardened nozzles; once the steel rods arrive these printed parts are the weak link).
ROD_MATERIAL = "PA6-CF"
CRANK_MATERIAL = "ABS"  # the cranks (2026-12-07, the builder: no more CF prints for now; they touch a motor -> ABS, not PLA+/PETG)
PA_CF = ("PA6-CF (20% carbon nylon): hardened nozzle, ~280-300 C, glue on the bed, enclosure closed, part fan low; "
         "if it strings or crackles the spool is wet: dry it first. ")

# --- knuckle ---------------------------------------------------------------------------------------
KN_Z = (SP.SA_IN + 1.5, SP.SI_ANKLE_Z[0] - 1.5)  # 19.5..34.5; bosses on the pitch 608s' inner races out to 18 / 36
KN_TOP_R = 11.0  # round the pitch axle (the crown is 1.5 above)
KN_X = 12.0  # lower end: x +-12, bosses on the roll 608s' inner races out to +-13.5
KN_BOT = RY - 9.0  # its flat bottom: the roll stops' contact face
PITCH_STOPS = (-35.0, 20.0)  # toe up / toe down (pushrod.STOPS)
BACK_HORN_T = 8.0  # the toe-down stop horn, measured square off its stop face (2026-12-07: the 1.6 mm finger broke; the builder:
#                    "it needs to be a lot stronger, the one side is way too thin"). 10 still clears; 8 leaves room.
# The inboard heel post swings in beside the knuckle when the foot rolls 15 deg (its top comes to z 34.9 at 10 above A,
# behind x -15.7): the knuckle's inboard face steps down to this there, keeping 1.7 mm (ankle.report checks it)
KN_POST_TRIM = (-14.1, 12.6, 33.2)  # x behind, y above A below, z from
ROLL_STOP = 15.0  # pushrod.STOPS

# --- foot -----------------------------------------------------------------------------------------
FC_X = (KN_X + 1.5, KN_X + 1.5 + BEARING_W + LIP_T)  # 13.5..21.7: the foot cheeks (608 pocket open toward the knuckle)
FC_R = SP.CHEEK_R  # 14
PAD_T, SOLE_T = 2.0, 6.0  # light: the foot is the leg's far end (first cut was 3 + 8 and ~320 g a foot)
SOLE_BOT = AY - L.ankle_h + PAD_T  # 65 below A to the ground with the first (2 mm, full-length) pad
SOLE_TOP = SOLE_BOT + SOLE_T
# Option 2 foot (the builder, 2026-12-03): two TPU pads under the same sole, at the heel and the ball of the foot, with an
# arch (no contact) between them; the pads cushion each step. 5 mm thick, so the foot stands 3 mm taller than the
# layout's ankle_h (65 -> 68): the sim's foot variant has to follow (its four corner contacts already sit on these pads).
PAD_H = 5.0
HEEL_PAD_X = (-L.foot_heel, -50.0)  # heel end to just ahead of the heel posts' rear bolts
BALL_PAD_X = (20.0, L.foot_toe)  # ball of the foot to the toe
# Pads are wear parts, so screwed, not glued (the builder, 2026-12-03): M3 x 10 from the sole's top, through D8, threading
# into a blind 2.6 pilot in the TPU (4 mm of thread, 1 mm of TPU left under the tip). On the sole's top the heads sit
# clear of the heel posts (z edges, x -71.8..-15.7) and the foot cheeks (x +-21.7, z 12..40).
PAD_SCREWS = {"heel": ((-82.0, AZ - 24.0), (-82.0, AZ + 24.0), (-60.0, AZ - 8.0), (-60.0, AZ + 8.0)),
              "ball": ((34.0, AZ - 20.0), (34.0, AZ + 20.0), (60.0, AZ - 20.0), (60.0, AZ + 20.0))}
PAD_PILOT, PAD_THREAD = 2.6, 4.0
SADDLE_T = 8.0  # the saddle's base above the sole
FOOT_X = (-L.foot_heel, L.foot_toe)  # -90..70
FOOT_Z = (AZ - L.foot_w / 2, AZ + L.foot_w / 2)  # -14..66
CHEEK_INSERTS = ((7.0, AZ - 3.0), (7.0, AZ + 4.0))  # |x|, z: M4 from below through the sole into each foot cheek
SOLE_CBORE = 3.0  # M4 x 10: 3 mm of sole under the head + 7 into the insert

# --- heel posts + swivel yokes (relative to the foot point; s = +1 the inboard one) ----------------------------
BALL_W, WASHER = 8.0, 1.0
YK_IN, YK_OUT = 14.0, 20.0  # yoke bars (x, from the ball centre): clear of the rod end's head (R 9)
YK_Y = (-9.0, 7.5)  # bars: the rod passes over the front bar when it tips 36 deg forward
YK_CHEEK_TOP = 5.5  # cheeks just round the pin (the rod end's neck starts 9 from the ball)
YK_HEAD_T, YK_NUT_T = 5.0, 8.0  # cheek on the outer side (pin head) / toward the leg's middle (trapped nut)
PIN_L = 25.0  # M5 x 25 through the rod end
PV_X = (YK_OUT + 1.0, YK_OUT + 8.0)  # post prongs 21..28 from the foot point
PIVOT_L = 16.0  # M5 x 16 + washer from outside each prong, through the yoke bar into a trapped M5 nut (threadlocker):
                # it turns in the prong's 5.5 hole; its tip stops 1 short of the frame's inside... 13 from the ball
M5_NUT_AF, M5_NUT_T = 8.0, 4.0
POST_BLOCK_TOP = AY - 17.0  # the prongs start here (the yoke's corners swing down to ~A - 14)
POST_COL, POST_BASE_T = 14.0, 10.0  # a waist (x +-14) between a base flange (2 M4 inserts) and the prongs, 45-degree both ways
POST_TOP = AY + 7.0


AS_IS = ("ORIENTATION: the STL is already the right way up; import it as is, don't rotate, lay-on-face or "
         "auto-orient (2026-12-05: a pair of cranks printed upside down came out with the motor face on supports). ")

# ------------------------------------------------------------------------------------------------------
def cyl(d: float, a, b) -> cq.Shape:
  a, b = cq.Vector(*a), cq.Vector(*b)
  v = b - a
  return cq.Solid.makeCylinder(d / 2, v.Length, a, v.normalized())


def teardrop(d: float, a, b, up) -> cq.Shape:
  """A hole that prints sideways: the circle plus a 45-degree roof toward `up` (the print's +z)."""
  a, b, up = cq.Vector(*a), cq.Vector(*b), cq.Vector(*up).normalized()
  axis = (b - a).normalized()
  side = axis.cross(up).normalized()
  r = d / 2
  pts = [a + side * r * math.cos(math.radians(45)) + up * r * math.sin(math.radians(45)),
         a + up * r * math.sqrt(2),
         a - side * r * math.cos(math.radians(45)) + up * r * math.sin(math.radians(45))]
  roof = cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(pts + [a], close=True)), b - a)
  return cyl(d, a, b).fuse(roof)


def prism_xy(pts, z0: float, z1: float) -> cq.Shape:
  return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).val().translate(cq.Vector(0, 0, z0))


def prism_yz(pts_zy, x0: float, x1: float) -> cq.Shape:
  """A polygon given as (z, y) points, extruded along x from x0 to x1."""
  face = cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(x0, y, z) for z, y in pts_zy], close=True))
  return cq.Solid.extrudeLinear(face, cq.Vector(x1 - x0, 0, 0))


def _rot2(p, deg):
  c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
  return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)


# --- poses (4 x 4, F) ----------------------------------------------------------------------------------
def _rot(axis: str, deg: float, centre) -> np.ndarray:
  c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
  R = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
  T = np.eye(4)
  T[:3, :3] = R
  p = np.asarray(centre, float)
  T[:3, 3] = p - np.asarray(R) @ p
  return T


def T_knuckle(pitch: float) -> np.ndarray:
  """pitch > 0 = toe down (the simulator's sign): the foot turns about -Z."""
  return _rot("z", -pitch, (0.0, AY, 0.0))


def T_foot(pitch: float, roll: float) -> np.ndarray:
  """roll > 0 lifts the outboard edge (small z) -- R_x(roll) in the leg frame is +X here."""
  return T_knuckle(pitch) @ _rot("x", roll, (0.0, RY, AZ))


def posed(shape: cq.Shape, T: np.ndarray) -> cq.Shape:
  """A rigid move by a 4 x 4 (rotation + translation)."""
  from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
  from OCP.gp import gp_Trsf

  t = gp_Trsf()
  t.SetValues(*[float(T[i, j]) for i in range(3) for j in range(4)])
  return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def apply(T: np.ndarray, p) -> np.ndarray:
  return (T @ np.r_[np.asarray(p, float), 1.0])[:3]


# --- knuckle ---------------------------------------------------------------------------------------
def _horn(sign: int, q: float):
  """Stop horn on the knuckle (x-y relative to A): its face lands flat on the crown's front (sign +1) / back
  (-1) face when the knuckle has turned q (deg, +ccw = toe up) about A."""
  cy = SP.CROWN_Y[0] - AY
  f0, f1 = _rot2((sign * SP.NECK_HW, cy), -q), _rot2((sign * SP.NECK_HW, cy + 6.5), -q)
  n = _rot2((sign * 1.0, 0.0), -q)
  p3 = (f1[0] + 4.0 * n[0], f1[1] + 4.0 * n[1])
  if sign > 0:
    return [(10.0, -10.0), (10.0, 4.0), f0, f1, p3, (21.0, 1.0)]  # underside 45 deg (prints upright)
  # The back (toe-down) horn: a solid wedge BACK_HORN_T thick behind its stop face, its outer side parallel to the face
  # down to 2 above A, then in to the body's back flank; the notch between the horn and the round top is filled (it
  # stays under the crown, which it only nears at the stop itself). Was a 1.6 mm finger (it broke at the bench).
  u = ((f0[0] - f1[0]) / 6.5, (f0[1] - f1[1]) / 6.5)  # down the stop face
  o1 = (f1[0] + BACK_HORN_T * n[0], f1[1] + BACK_HORN_T * n[1])
  o2 = (o1[0] + (o1[1] - 2.0) / -u[1] * u[0], 2.0)
  return [(-11.0, -10.0), (-10.0, 0.0), (-9.0, 6.2), (-13.0, 6.9), f0, f1, o1, o2, (-12.5, -7.0)]


def knuckle() -> cq.Shape:
  body = disc(2 * KN_TOP_R, *KN_Z, 0.0, AY).fuse(_box(-11.0, 11.0, AY - 13.0, AY, *KN_Z))
  low = _box(-KN_X, KN_X, KN_BOT, AY - 13.0 + 0.01, *KN_Z)
  # The outboard roll stop's foot (2026-12-07, the builder found it: the knuckle rolled outboard until it hit the outboard heel
  # post's pivot screw). The flat bottom's outboard corner (6.5 from the centre, 11.1 from the roll axle) fell inside
  # the 22.6 bearing channel cut through the saddle on 2026-12-03, so that side had no stop. This strip carries the
  # bottom 1.5 mm further out (flush with the pitch boss, so it prints on the bed too): the corner at 12.0 lands on the
  # slope outside the channel at 15 deg. The inboard corner (8.5) already does.
  low = low.fuse(_box(-KN_X, KN_X, KN_BOT, RY, SP.SA_IN, KN_Z[0] + 0.01))
  horns =[prism_xy([(x, y + AY) for x, y in _horn(+1, -PITCH_STOPS[0])], *KN_Z),
           prism_xy([(x, y + AY) for x, y in _horn(-1, -PITCH_STOPS[1])], *KN_Z)]
  bosses = [disc(BOSS_D, SP.SA_IN, KN_Z[0] + 0.01, 0.0, AY), disc(BOSS_D, KN_Z[1] - 0.01, SP.SI_ANKLE_Z[0], 0.0, AY),
            cyl(BOSS_D, (KN_X - 0.01, RY, AZ), (FC_X[0], RY, AZ)), cyl(BOSS_D, (-FC_X[0], RY, AZ), (-KN_X + 0.01, RY, AZ))]
  # Prints lying flat on its outboard face (2026-12-03): upright, the back stop horn (a 1.7 mm finger) had its layers
  # running across it and snapped off on the bed. Flat, each horn is whole in every layer. The pitch hole is then
  # vertical (round); the roll hole is sideways, with its teardrop roof toward the print's +z (= F z).
  up = (0, 0, 1)
  holes = J.Feature(cut=[cyl(AXLE_D, (0, AY, SP.SA_IN - 1), (0, AY, SP.SI_ANKLE_Z[0] + 1)),
                         teardrop(AXLE_D, (-FC_X[0] - 1, RY, AZ), (FC_X[0] + 1, RY, AZ), up)])
  trim = J.Feature(cut=[_box(-40.0, KN_POST_TRIM[0], AY - 12.0, AY + KN_POST_TRIM[1], KN_POST_TRIM[2], 40.0)])
  return J.solid(body, low, *horns, *bosses, holes, trim)


# --- foot cheeks (front sign +1, back -1) with their half of the roll-stop saddle --------------------------
def _saddle_zy() -> list[list[tuple[float, float]]]:
  """The saddle's two blocks as (z, y) polygons: each slope is the knuckle's bottom turned to a roll stop, kept
  0.5 below the bottom at roll 0 (so the roof's ridge clears it at every angle)."""
  out = []
  dy = KN_BOT - RY
  floor = SOLE_TOP + SADDLE_T - 1.0
  for stop, (zc, zo) in ((+ROLL_STOP, (-3.05, KN_Z[0] - AZ - 2.0)), (-ROLL_STOP, (3.05, KN_Z[1] - AZ + 2.0))):
    phi = math.radians(-stop)  # the knuckle relative to the foot
    rot = lambda dz: (dy * math.sin(phi) + dz * math.cos(phi), dy * math.cos(phi) - dz * math.sin(phi))  # noqa: E731
    (zi, yi), (zq, yq) = rot(zc), rot(zo)
    out.append([(zq + AZ, floor), (zq + AZ, yq + RY), (zi + AZ, yi + RY), (zi + AZ, floor)])
  return out


def foot_cheek(sign: int, pocket_d: float = BEARING_BORE_PETG["608"]) -> cq.Shape:
  x0, x1 = FC_X
  xs = (x0, x1) if sign > 0 else (-x1, -x0)
  xin = sign * x0  # the face toward the knuckle
  plate = cyl(2 * FC_R, (xs[0], RY, AZ), (xs[1], RY, AZ)).fuse(_box(*xs, SOLE_TOP, RY, AZ - FC_R, AZ + FC_R))
  sx = (0.25, x0 + 0.01) if sign > 0 else (-x0 - 0.01, -0.25)
  base = _box(*sx, SOLE_TOP, SOLE_TOP + SADDLE_T, AZ - FC_R, AZ + FC_R)
  blocks = [prism_yz(p, *sx) for p in _saddle_zy()]
  # The 608 goes in from the knuckle side, past the saddle: the slopes' ridge stood 1.5 mm into its path (the builder
  # couldn't fit D7's bearing, 2026-12-03). A 22.6 channel shaves the ridge; the slopes stay planar further out,
  # so the roll stop angle is unchanged (test_ankle's stop check).
  path = cyl(BEARING_OD + 0.6, (0.0, RY, AZ), (xin, RY, AZ))
  pocket = J.Feature(cut=[cyl(pocket_d, (xin - sign * 1.0, RY, AZ), (xin + sign * BEARING_W, RY, AZ)),  # PETG
                          cyl(BEARING_LIP_D, (xin, RY, AZ), (sign * (x1 + 1.0), RY, AZ)), path])
  ins = J.Feature(cut=[cyl(INSERT_HOLE["M4"], (sign * x, SOLE_TOP - 0.01, z), (sign * x, SOLE_TOP + INSERT_LEN["M4"] + 1.0, z))
                       for x, z in CHEEK_INSERTS])
  return J.solid(plate, base, *blocks, pocket, ins)


# --- sole + pad ----------------------------------------------------------------------------------------------
def _outline(y0: float, y1: float, r: float = 12.0) -> cq.Shape:
  b = cq.Workplane("XY").add(_box(*FOOT_X, y0, y1, *FOOT_Z)).edges("|Y").fillet(r).val()
  return b


def _post_bolts(s: int):
  zp = C.LO["foot_z"] if s > 0 else C.HI["foot_z"]
  zc = sum(_yoke_z(s)) / 2
  return [(RX - 24.5, zc), (RX + 24.5, zc)], zp


def sole() -> cq.Shape:
  holes = [(sg * x, z) for sg in (1, -1) for x, z in CHEEK_INSERTS] + [p for s in (1, -1) for p in _post_bolts(s)[0]]
  cut = J.Feature(cut=[h for x, z in holes for h in (cyl(CLEAR["M4"], (x, SOLE_BOT - 1, z), (x, SOLE_TOP + 1, z)),
                                                      cyl(COUNTERBORE["M4"], (x, SOLE_BOT - 1, z), (x, SOLE_BOT + SOLE_CBORE, z)))]
                  + [cyl(CLEAR["M3"], (x, SOLE_BOT - 1, z), (x, SOLE_TOP + 1, z)) for xz in PAD_SCREWS.values() for x, z in xz])
  return J.solid(_outline(SOLE_BOT, SOLE_TOP), cut)


def _pad(xr: tuple[float, float], screws) -> cq.Shape:
  """One TPU pad under the sole between xr (the foot's outline, so the heel / toe corners stay rounded): clearance
  holes over any of the sole's M4 heads it covers, and blind pilots for its own M3 screws from above."""
  holes = [(sg * x, z) for sg in (1, -1) for x, z in CHEEK_INSERTS] + [p for s in (1, -1) for p in _post_bolts(s)[0]]
  body = _outline(SOLE_BOT - PAD_H, SOLE_BOT).intersect(_box(*xr, SOLE_BOT - PAD_H - 1, SOLE_BOT + 1, FOOT_Z[0] - 1, FOOT_Z[1] + 1))
  cut = [cyl(COUNTERBORE["M4"] + 1.0, (x, SOLE_BOT - PAD_H - 1, z), (x, SOLE_BOT + 1, z)) for x, z in holes if xr[0] - 5 < x < xr[1] + 5]
  cut += [cyl(PAD_PILOT, (x, SOLE_BOT - PAD_THREAD, z), (x, SOLE_BOT + 1, z)) for x, z in screws]
  return J.solid(body, J.Feature(cut=cut))


def heel_pad() -> cq.Shape:
  return _pad(HEEL_PAD_X, PAD_SCREWS["heel"])


def ball_pad() -> cq.Shape:
  return _pad(BALL_PAD_X, PAD_SCREWS["ball"])


def pad() -> cq.Shape:
  """Both pads (for the assembly scenes and checks)."""
  return heel_pad().fuse(ball_pad())


# --- heel posts + yokes ----------------------------------------------------------------------------------
def _yoke_z(s: int) -> tuple[float, float]:
  """z span of the yoke (and its post) for the outboard (s = -1, HI's rod) / inboard (s = +1, LO's) foot point:
  the trapped-nut cheek toward the leg's middle, the pin's head outside."""
  zp = C.LO["foot_z"] if s > 0 else C.HI["foot_z"]
  inner = zp - s * (BALL_W / 2 + WASHER + YK_NUT_T)
  outer = zp + s * (BALL_W / 2 + WASHER + YK_HEAD_T)
  return (min(inner, outer), max(inner, outer))


def post(s: int) -> cq.Shape:
  z0, z1 = _yoke_z(s)
  w, c, b = PV_X[1], POST_COL, SOLE_TOP + POST_BASE_T
  block = prism_xy([(RX - w, SOLE_TOP), (RX + w, SOLE_TOP), (RX + w, b), (RX + c, b + (w - c)), (RX + c, POST_BLOCK_TOP - (w - c)),
                    (RX + w, POST_BLOCK_TOP), (RX - w, POST_BLOCK_TOP), (RX - c, POST_BLOCK_TOP - (w - c)), (RX - c, b + (w - c)),
                    (RX - w, b)], z0, z1)  # 45-degree gussets and flare: prints on its side without supports
  prongs = [_box(RX + sg * PV_X[0] if sg > 0 else RX - PV_X[1], RX + PV_X[1] if sg > 0 else RX - PV_X[0],
                 POST_BLOCK_TOP - 0.01, POST_TOP, z0, z1) for sg in (1, -1)]
  # the front prong's top-front corner chamfered: it passes close behind the shin's cheeks at toe down + roll
  c = POST_TOP - AY - 3.5
  chamfer = prism_xy([(RX + PV_X[1] + 1, POST_TOP - c - 1), (RX + PV_X[1] + 1, POST_TOP + 1), (RX + PV_X[1] - c - 1, POST_TOP + 1)], z0 - 1, z1 + 1)
  zp = C.LO["foot_z"] if s > 0 else C.HI["foot_z"]
  up = (0, 0, 1)  # prints on its z face
  cut = J.Feature(cut=[teardrop(CLEAR["M5"], (RX - PV_X[1] - 1, AY, zp), (RX + PV_X[1] + 1, AY, zp), up)]
                  + [cyl(INSERT_HOLE["M4"], (x, SOLE_TOP - 0.01, z), (x, SOLE_TOP + INSERT_LEN["M4"] + 1.0, z)) for x, z in _post_bolts(s)[0]])
  return J.solid(block, *prongs, J.Feature(cut=[chamfer]), cut)


def yoke(s: int) -> cq.Shape:
  """The swivel yoke at neutral (in F): ball centre at (RX, AY, zp)."""
  zp = C.LO["foot_z"] if s > 0 else C.HI["foot_z"]
  z0, z1 = _yoke_z(s)
  bars = [_box(RX + sg * YK_IN if sg > 0 else RX - YK_OUT, RX + YK_OUT if sg > 0 else RX - YK_IN, AY + YK_Y[0], AY + YK_Y[1], z0, z1)
          for sg in (1, -1)]
  zb = zp + s * -1 * (BALL_W / 2 + WASHER)  # nut cheek's ball-side face
  nut_cheek = _box(RX - YK_OUT, RX + YK_OUT, AY + YK_Y[0], AY + YK_CHEEK_TOP, *sorted((zb, zb - s * YK_NUT_T)))
  zh = zp + s * (BALL_W / 2 + WASHER)
  head_cheek = _box(RX - YK_OUT, RX + YK_OUT, AY + YK_Y[0], AY + YK_CHEEK_TOP, *sorted((zh, zh + s * YK_HEAD_T)))
  up = (0, 1, 0)  # prints standing on its open bottom
  znut = zb - s * YK_NUT_T  # the nut cheek's face toward the leg's middle; the M5 nut sits in a hex pocket there
  nz = sorted((znut + s * 0.01, znut - s * -1 * (M5_NUT_T + 0.5)))
  nut = cq.Workplane("XY").polygon(6, (M5_NUT_AF + 0.3) / math.cos(math.radians(30))).extrude(nz[1] - nz[0]).val()
  nut = nut.translate(cq.Vector(RX, AY, nz[0]))
  # pivots (2026-12-05, was a 4.2 pilot for a cut thread; a hand-run M5 wouldn't start straight in PA6-CF): a 5.5 hole
  # through each 6 mm bar and a hex pocket (8.3 AF, the C5 winner) 4.3 deep from the bar's inside face, flats top and
  # bottom (prints with a short bridge, 60-degree sides); the M5 nut presses in from inside before the rod end goes in,
  # leaving 1.7 mm of bar under it. The M5 x 16 pivot screw runs through the nut; its tip ends 1 mm inside the bar.
  hexd = (M5_NUT_AF + 0.3) / math.cos(math.radians(30))
  depth = M5_NUT_T + 0.3
  pnut = cq.Workplane("XY").polygon(6, hexd).extrude(depth + 0.01).val().rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90)
  pivots = [teardrop(CLEAR["M5"], (RX + sg * (YK_IN - 1.0), AY, zp), (RX + sg * (YK_OUT + 1.0), AY, zp), up) for sg in (1, -1)]
  pivots += [pnut.translate(cq.Vector(RX + YK_IN - 0.01, AY, zp)), pnut.translate(cq.Vector(RX - YK_IN - depth, AY, zp))]
  cut = J.Feature(cut=[teardrop(CLEAR["M5"], (RX, AY, z0 - 1), (RX, AY, z1 + 1), up), nut] + pivots)
  return J.solid(*bars, nut_cheek, head_cheek, cut)


def swivel(s: int, pitch: float, roll: float, crank: float) -> float:
  """The yoke's turn (deg, about the foot's x through the ball) that keeps the rod square to its pin."""
  m = C.LO if s > 0 else C.HI
  top, _ = C.rod_line(m, crank)
  Tf = T_foot(pitch, roll)
  ball = apply(Tf, (RX, AY, m["foot_z"]))
  u = np.linalg.inv(Tf[:3, :3]) @ (np.array([top.x, top.y, top.z]) - ball)
  return math.degrees(math.atan2(u[2], u[1]))  # turn about +X taking +Y toward the rod's sideways lean


def T_yoke(s: int, pitch: float, roll: float, crank: float) -> np.ndarray:
  zp = C.LO["foot_z"] if s > 0 else C.HI["foot_z"]
  return T_foot(pitch, roll) @ _rot("x", swivel(s, pitch, roll, crank), (0.0, AY, zp))


# --- hardware (for the checks and the picture) ----------------------------------------------------------------
def pitch_axle() -> cq.Shape:
  """ISO 7379 8 x 30 M6: head on SA's race (z 11), shoulder to z 41, nut on SI's race (z 43)."""
  z_race = SP.SA_IN - BEARING_W
  head = disc(HEAD_D, z_race - HEAD_H, z_race, 0.0, AY)
  shaft = disc(8.0, z_race, z_race + 30.0, 0.0, AY).fuse(disc(6.0, z_race + 30.0, z_race + 30.0 + THREAD_L, 0.0, AY))
  z_nut = SP.SI_ANKLE_Z[0] + BEARING_W
  nut = cq.Workplane("XY").polygon(6, NUT_AF / math.cos(math.radians(30))).extrude(NUT_H).val().translate(cq.Vector(0, AY, z_nut))
  return head.fuse(shaft).fuse(nut)


def roll_axle() -> cq.Shape:
  """ISO 7379 8 x 40 M6 from the front: head on the front race (x 20.5), nut on the back race (x -20.5)."""
  xr = FC_X[0] + BEARING_W
  head = cyl(HEAD_D, (xr, RY, AZ), (xr + HEAD_H, RY, AZ))
  shaft = cyl(8.0, (xr, RY, AZ), (xr - 40.0, RY, AZ)).fuse(cyl(6.0, (xr - 40.0, RY, AZ), (xr - 40.0 - THREAD_L, RY, AZ)))
  nut = cyl(NUT_AF / math.cos(math.radians(30)), (-xr, RY, AZ), (-xr - NUT_H, RY, AZ))
  return head.fuse(shaft).fuse(nut)


def _b608(a, b) -> cq.Shape:
  return cyl(22.0, a, b).cut(cyl(8.0, a, b))


def pitch_bearings() -> dict[str, cq.Shape]:
  return {"pitch 608 (SA)": _b608((0, AY, SP.SA_IN - BEARING_W), (0, AY, SP.SA_IN)),
          "pitch 608 (SI)": _b608((0, AY, SP.SI_ANKLE_Z[0]), (0, AY, SP.SI_ANKLE_Z[0] + BEARING_W))}


def roll_bearings() -> dict[str, cq.Shape]:
  return {"roll 608 (front)": _b608((FC_X[0], RY, AZ), (FC_X[0] + BEARING_W, RY, AZ)),
          "roll 608 (back)": _b608((-FC_X[0], RY, AZ), (-FC_X[0] - BEARING_W, RY, AZ))}


def rod(top: np.ndarray, bot: np.ndarray, r: float = 4.5, trim: float = 12.0) -> cq.Shape:
  """The rod between its two rod ends' heads (the stems and the M5 rod), trimmed off both heads."""
  d = bot - top
  n = d / np.linalg.norm(d)
  return cyl(2 * r, top + n * trim, bot - n * trim)


def head(p: np.ndarray, axis: np.ndarray) -> cq.Shape:
  """A rod end's head (R 9, 8 wide along its pin)."""
  a = axis / np.linalg.norm(axis)
  return cyl(2 * C.ROD_END_R, p - a * C.ROD_END_W / 2, p + a * C.ROD_END_W / 2)


# --- the assembly at a pose -------------------------------------------------------------------------------------
def foot_parts() -> dict[str, cq.Shape]:
  return {"foot cheek (front)": foot_cheek(+1), "foot cheek (back)": foot_cheek(-1), "sole": sole(), "pad": pad(),
          "heel post (outboard)": post(-1), "heel post (inboard)": post(+1), "roll axle": roll_axle(), **roll_bearings()}


def rigid_parts() -> dict[str, tuple[cq.Shape, str]]:
  """name -> (shape at neutral, body). Bodies: shin (fixed), knuckle (pitch), foot (pitch + roll), yoke
  outboard / inboard (foot + swivel), crank HI / LO (about its motor)."""
  out = {k: (v, "shin") for k, v in SP.pieces().items()}
  out.update({"LO motor": (C.motor(C.LO), "shin"), "HI motor": (C.motor(C.HI), "shin"),
              "LO xt30": (SP.xt30(C.LO, SP.LO_J), "shin"), "HI xt30": (SP.xt30(C.HI, SP.HI_J), "shin")})
  out.update({k: (v, "shin") for k, v in pitch_bearings().items()})
  out["knuckle"] = (knuckle(), "knuckle")
  out["pitch axle"] = (pitch_axle(), "knuckle")
  out.update({k: (v, "foot") for k, v in foot_parts().items()})
  out["yoke (outboard)"] = (yoke(-1), "yoke outboard")
  out["yoke (inboard)"] = (yoke(+1), "yoke inboard")
  out["crank HI"] = (C.place(C.crank_body(C.HI["arm"], C.rod_side(C.HI)), C.HI), "crank HI")
  out["crank LO"] = (C.place(C.crank_body(C.LO["arm"], C.rod_side(C.LO)), C.LO), "crank LO")
  return out


def body_transforms(pitch: float, roll: float) -> dict[str, np.ndarray] | None:
  """4x4 per body at this ankle pose; None where the rods can't reach it."""
  hi_c, lo_c = C.crank_angle(pitch, roll)
  if not (math.isfinite(hi_c) and math.isfinite(lo_c)):
    return None
  return {"shin": np.eye(4), "knuckle": T_knuckle(pitch), "foot": T_foot(pitch, roll),
          "yoke outboard": T_yoke(-1, pitch, roll, hi_c), "yoke inboard": T_yoke(+1, pitch, roll, lo_c),
          "crank HI": _rot("z", hi_c * C.HI["out"], (C.HI["x"], C.HI["y"], 0.0)),
          "crank LO": _rot("z", lo_c * C.LO["out"], (C.LO["x"], C.LO["y"], 0.0)),
          "_cranks": (hi_c, lo_c)}


def rods_at(pitch: float, roll: float, cranks) -> dict[str, tuple[cq.Shape, str]]:
  """The two rods (stems) and the foot-end rod-end heads, built at this pose."""
  out = {}
  for s, m, c in ((-1, C.HI, cranks[0]), (+1, C.LO, cranks[1])):
    side = "outboard" if s < 0 else "inboard"
    top, _ = C.rod_line(m, c)
    top = np.array([top.x, top.y, top.z])
    bot = apply(T_foot(pitch, roll), (RX, AY, m["foot_z"]))
    Ty = T_yoke(s, pitch, roll, c)
    out[f"rod ({side})"] = (rod(top, bot), f"rod {side}")
    out[f"rod end at the foot ({side})"] = (head(bot, Ty[:3, :3] @ np.array([0.0, 0.0, 1.0])), f"head {side}")
    out[f"rod end at the crank ({side})"] = (crank_head(m, c, bot), f"head {side}")
  return out


ROD_END_TILT_MAX = 11.0  # deg: the rod ends are rated ~13 (housing past clamp faces no wider than the ball's flat)


def _crank_pin(m: dict, crank_deg: float, bot: np.ndarray):
  top, _ = C.rod_line(m, crank_deg)
  t = np.array([top.x, top.y, top.z])
  q = C.place(cq.Vertex.makeVertex(m["arm"] * C.R_C, 0, C.FORK_Z + 1.0), m, crank_deg).Center()
  zax = np.array([q.x, q.y, q.z]) - t
  zax /= np.linalg.norm(zax)
  u = (bot - t) / np.linalg.norm(bot - t)
  return t, zax, u


def crank_tilt(m: dict, crank_deg: float, bot: np.ndarray) -> float:
  """How far (deg) the rod leans out of its crank's plane = the crank-end rod end's misalignment."""
  _, zax, u = _crank_pin(m, crank_deg, bot)
  return 90.0 - math.degrees(math.acos(min(1.0, abs(float(zax @ u)))))


def crank_head(m: dict, crank_deg: float, bot: np.ndarray) -> cq.Shape:
  """The crank-end rod end's housing (2026-12-07: never checked before, and the fork's back wall stopped it short of
  the pin), square to the rod and as near square to the pin as the rod's lean allows (the ball swivels; the housing
  tilts with the rod). Modelled from R 6.5 out to the measured 9.1, 6 thick: that's what can reach the cheeks and the
  wall. Inside 6.5 the housing only meets the cone's tip / the boss (8.5 across, no wider than the ball's flat face),
  which the rod end clears up to its rated tilt: checked as an angle (ROD_END_TILT_MAX), not a gap."""
  t, zax, u = _crank_pin(m, crank_deg, bot)
  n = zax - (zax @ u) * u
  n /= np.linalg.norm(n)
  h = C.ROD_END_HOUSING / 2
  return cyl(2 * C.ROD_END_R, t - n * h, t + n * h).cut(cyl(13.0, t - n * (h + 1), t + n * (h + 1)))


def rod_length(pitch: float, roll: float, cranks, s: int) -> float:
  m = C.HI if s < 0 else C.LO
  top, _ = C.rod_line(m, cranks[0] if s < 0 else cranks[1])
  return float(np.linalg.norm(np.array([top.x, top.y, top.z]) - apply(T_foot(pitch, roll), (RX, AY, m["foot_z"]))))


# pairs that touch by design (bearings on their axles / inner races, an axle through its hole, a rod end in its
# yoke or fork, a crank on its motor's output)
_TOUCH = {frozenset(p) for p in [("knuckle", "pitch 608 (SA)"), ("knuckle", "pitch 608 (SI)"), ("pitch axle", "pitch 608 (SA)"),
                                  ("pitch axle", "pitch 608 (SI)"), ("knuckle", "roll 608 (front)"), ("knuckle", "roll 608 (back)"),
                                  ("knuckle", "roll axle"), ("pitch axle", "knuckle")]}
_STOPS = {frozenset(("knuckle", "shin inner")): "pitch", frozenset(("knuckle", "foot cheek (front)")): "roll",
          frozenset(("knuckle", "foot cheek (back)")): "roll"}


def _need(a: str, ba: str, b: str, bb: str) -> float | None:
  """Required gap between two parts on different bodies (None = not checked)."""
  if frozenset((a, b)) in _TOUCH:
    return None
  sides = {ba.split()[-1], bb.split()[-1]}
  if {ba, bb} in ({"yoke outboard", "head outboard"}, {"yoke inboard", "head inboard"},
                  {"rod outboard", "head outboard"}, {"rod inboard", "head inboard"}):
    return None
  if {ba, bb} in ({"rod outboard", "crank HI"}, {"rod inboard", "crank LO"}):
    return 0.8  # the rod past its head vs its own crank (2026-11-30: the first fork rubbed here; the C-fork keeps >= 0.88)
  if ("crank" in ba and "motor" in b) or ("crank" in bb and "motor" in a):
    return 0.3 if (ba.split()[-1] in b or bb.split()[-1] in a) else J.GAP_MOVING
  if {ba, bb} in ({"yoke outboard", "foot"}, {"yoke inboard", "foot"}) and ("post" in a or "post" in b):
    return 0.5  # the pivot pair: 1 mm by design
  if {ba, bb} in ({"rod outboard", "yoke outboard"}, {"rod inboard", "yoke inboard"}):
    return 1.0
  if "head" in ba or "head" in bb:
    return 1.0
  del sides
  return J.GAP_MOVING


def report(step_p: float = 5.0, step_r: float = 5.0) -> tuple[list[str], list[str]]:
  """Every part keeps its clearance over the ankle's whole range (pitch -35..+20 x roll -20..+20), the stops are
  what touch first at the ends, the rods reach everywhere and keep their length."""
  import fcl

  out, lines = [], []
  rig = rigid_parts()
  objs = {k: J._bvh(v) for k, (v, _) in rig.items()}
  bodies = {k: b for k, (_, b) in rig.items()}
  worst: dict = {}
  stops: dict = {}
  L0 = {s: rod_length(*C.PR.Rods().mid if False else (0.0, 0.0), C.crank_angle(0.0, 0.0), s) for s in (-1, 1)}
  dl = 0.0
  tilt: dict = {}
  pitches = np.arange(PITCH_STOPS[0], PITCH_STOPS[1] + 1e-6, step_p)
  rolls = np.arange(-ROLL_STOP, ROLL_STOP + 1e-6, step_r)
  for p in pitches:
    for r in rolls:
      T = body_transforms(float(p), float(r))
      if T is None:
        out.append(f"the rods can't reach pitch {p:+.0f}, roll {r:+.0f}")
        continue
      for k, o in objs.items():
        Tk = T[bodies[k]]
        o.setTransform(fcl.Transform(Tk[:3, :3], Tk[:3, 3]))
      dyn = rods_at(float(p), float(r), T["_cranks"])
      dobj = {k: J._bvh(v) for k, (v, _) in dyn.items()}
      allb = {**bodies, **{k: b for k, (_, b) in dyn.items()}}
      allo = {**objs, **dobj}
      for s in (-1, 1):
        dl = max(dl, abs(rod_length(float(p), float(r), T["_cranks"], s) - L0[s]))
        m_ = C.HI if s < 0 else C.LO
        tl = crank_tilt(m_, T["_cranks"][0 if s < 0 else 1], apply(T_foot(float(p), float(r)), (RX, AY, m_["foot_z"])))
        if tl > tilt.get(s, (0.0, None))[0]:
          tilt[s] = (tl, (float(p), float(r)))
      names = list(allo)
      for i, a in enumerate(names):
        for b in names[i + 1:]:
          if allb[a] == allb[b]:
            continue
          key = frozenset((a, b))
          need = _need(a, allb[a], b, allb[b])
          if need is None:
            continue
          g = J._gap(allo[a], allo[b])
          at_stop = (key in _STOPS and ((_STOPS[key] == "pitch" and p in PITCH_STOPS) or (_STOPS[key] == "roll" and abs(r) == ROLL_STOP)))
          if key in _STOPS:
            st = stops.setdefault(key, {"interior": (9e9, None), "at": []})
            if at_stop:
              st["at"].append((g, p, r))
            elif g < st["interior"][0]:
              st["interior"] = (g, (p, r))
            continue
          if key not in worst or g < worst[key][0]:
            worst[key] = (g, (float(p), float(r)), need)
  for key, (g, (p, r), need) in sorted(worst.items(), key=lambda kv: kv[1][0] - kv[1][2]):
    a, b = sorted(key)
    if g < need - J.MESH_TOL:
      out.append(f"{a} vs {b}: {g:.2f} mm at pitch {p:+.0f}, roll {r:+.0f} (needs {need})")
  close = sorted(worst.items(), key=lambda kv: kv[1][0] - kv[1][2])[:8]
  lines.append("closest pairs over the ankle's range:")
  for key, (g, (p, r), need) in close:
    a, b = sorted(key)
    lines.append(f"  {a} vs {b}: {g:.2f} mm (needs {need}) at pitch {p:+.0f}, roll {r:+.0f}")
  for key, st in stops.items():
    a, b = sorted(key)
    g, pr = st["interior"]
    # each END separately (2026-12-07: the min over both ends let a missing outboard roll stop pass)
    ends = PITCH_STOPS if _STOPS[key] == "pitch" else (-ROLL_STOP, ROLL_STOP)
    at = {e: min((t for t, p, r in st["at"] if (p if _STOPS[key] == "pitch" else r) == e), default=None) for e in ends}
    lines.append(f"  stop {a} / {b}: closest inside the range {g:.2f} mm at {pr}; at the stops "
                 + ", ".join(f"{e:+.0f}: {t:.2f} mm" if t is not None else f"{e:+.0f}: -" for e, t in at.items()))
    if g < 0.05:  # a stop closes gradually: it may come close just before its end, but not touch
      out.append(f"{a} touches {b} before its stop ({g:.2f} mm at {pr})")
    for e, touch in at.items():
      if touch is None or touch > 0.3 + J.MESH_TOL:
        out.append(f"the {_STOPS[key]} stop {a} / {b} doesn't touch at its {e:+.0f} end ({touch})")
      # and it really blocks: 1 deg past the end the two overlap (a near miss elsewhere, like the knuckle's 0.2 mm side
      # gap to the cheeks, also reads as "touching")
      e1 = e + (1.0 if e > 0 else -1.0)
      if _STOPS[key] == "pitch":
        ov = posed(rig[a][0], T_knuckle(e1)).intersect(rig[b][0]).Volume() if a == "knuckle" else \
          posed(rig[b][0], T_knuckle(e1)).intersect(rig[a][0]).Volume()
      else:
        kn, ch = (a, b) if a == "knuckle" else (b, a)
        ov = posed(rig[kn][0], T_knuckle(0.0)).intersect(posed(rig[ch][0], T_foot(0.0, e1))).Volume()
      lines.append(f"    1 deg past {e:+.0f}: overlap {ov:.1f} mm3")
      if ov < 0.5:
        out.append(f"the {_STOPS[key]} stop {a} / {b} doesn't block past its {e:+.0f} end")
  for s_, (tl, pr) in sorted(tilt.items()):
    lines.append(f"  rod end tilt at the crank ({'outboard' if s_ < 0 else 'inboard'}): max {tl:.1f} deg at {pr} "
                 f"(limit {ROD_END_TILT_MAX:.0f}, rated ~13)")
    if tl > ROD_END_TILT_MAX:
      out.append(f"the {'outboard' if s_ < 0 else 'inboard'} rod end tilts {tl:.1f} deg at its crank (limit {ROD_END_TILT_MAX:.0f})")
  lines.append(f"  rod length change over the range: {dl:.2f} mm (the CAD forks sit ~5 mm off the rods' plane)")
  return out, lines


def scene(pitch: float = 0.0, roll: float = 0.0) -> dict[str, tuple[cq.Shape, str]]:
  """Every part placed at an ankle pose (for pictures): name -> (shape in F, body)."""
  T = body_transforms(pitch, roll)
  out = {k: (posed(v, T[b]), b) for k, (v, b) in rigid_parts().items()}
  out.update(rods_at(pitch, roll, T["_cranks"]))
  return out


# --- build ----------------------------------------------------------------------------------------------------------
def _up_y(s: cq.Shape) -> cq.Shape:
  return s.rotate(ORIGIN, X, 90)  # F +y -> the print's +z


def _outer_x_down(sign: int):
  return lambda s: s.rotate(ORIGIN, Y, 90 * sign)  # the foot cheek's outer face (x = +-21.7) on the bed


def build() -> list[Part]:
  """Leg D below the knee: the push-rod shin's four pieces, the ankle knuckle and the foot, plus printed
  stand-ins for the two long ankle axles (fit checks only)."""
  from humanoid_cad.leg import printed_bolt as pb

  m3_hi, m3_lo = SP.HI_J.check_stack(), SP.LO_J.check_stack()
  shin = "Leg D shin"
  rows = [
    ("D1_shinD_knee_outer", f"{shin}: knee hub, outer (on the knee motor's output)", SP.sk(), True, "ABS",
     "6 x M4 x 16 + washers into the knee motor's output (as L4c). 2 M4 inserts in the lap (the flat step at its lower end) for D2. "
     "2 x M4 x 16 from its outboard face into D3's column (the holes moved out to +-10.5 on 2026-12-12 for the lead slot: an "
     "older D1 doesn't fit a new D3). Print the z 18 face (the big flat one) down."),
    ("D2_shinD_calf_mount", f"{shin}: calf motor mount (upper ankle motor ring + cup)", SP.sh(), False, "ABS",
     f"The calf (upper) ankle motor's front face: 5 x M3 x 12 + washers ({m3_hi:.1f} mm of thread) at the F angles "
     f"{', '.join(f'{t:.0f}' for t in SP.HI_J.m3_theta)}; its XT30 points back. 2 x M4 x 16 from this part's outboard face into D1's "
     "lap inserts. Print the ring's flat face down."),
    ("D3_shinD_inner", f"{shin}: inner piece (knee 608, lower ankle motor ring + cup, inner ankle cheek, crown)", SP.si(), True, "ABS",
     f"Press a 608-2RS into the knee hub (as L4d) and one into the ankle cheek, both from the chamfered side. The lower ankle motor's "
     f"front face: 5 x M3 x 12 + washers ({m3_lo:.1f} mm) at the F angles {', '.join(f'{t:.0f}' for t in SP.LO_J.m3_theta)}; its XT30 "
     "points forward. M4 inserts: 2 in the column (for D1), 2 in the crown above the ankle (for D4). Lead channel (2026-12-12): "
     "the column is two posts with an 11 mm slot between them for the two ankle leads; under it is the bay where both ankle "
     "spade joints sit, closed at the front by the wall along the web. Print the z 46.5 face down."),
    ("D4_ankle_outer_cheek", "Ankle: outer cheek (outboard pitch 608)", SP.sa(), False, MATERIAL,
     "Press a 608-2RS in from the chamfered (inner) side. 2 x M4 x 16 from its outer face (counterbored) into D3's crown. "
     "Print the outer face down, 5 walls, 40% gyroid. Its 608 pocket is 22.25 for PETG: print D20 first to check it."),
    ("D5_ankle_knuckle", "Ankle: knuckle (pitch + roll hubs, pitch stop horns)", knuckle(), "flat", MATERIAL,
     "Sits between D3 and D4 on the pitch axle (ISO 7379 8 x 30 M6 from the outboard side, head on D4's bearing, M6 nut on D3's), "
     "and between the foot cheeks on the roll axle (ISO 7379 8 x 40 M6 from the front, M6 nut at the back): tighten each nut "
     "until the stack is snug and the joint still turns freely. Print lying flat as the file comes (outboard face down) with "
     "supports ON, build plate only: the 1.5 mm boss under the pitch hole and the 1.5 mm strip along the bottom (the outboard roll stop, 2026-12-07) stand on the bed and lift the body, the supports fill that step. Not "
     "upright: the stop horns' layers would run across them. The back (toe-down) horn is now an 8 mm wedge (2026-12-07: the old "
     "1.6 mm finger broke on the bench); the shallow 1.3 mm step on its top face is room for the inboard heel post. The roll "
     "hole prints sideways (teardrop roof): ream both 8.2 holes with an 8 mm drill if tight. 6 walls, 100% infill (the horns "
     "take the stop knocks; it's ~20 g)."),
    ("D6_foot_cheek_front", "Foot: bearing cheek, front (roll 608 + half the roll-stop saddle)", foot_cheek(+1), "front", MATERIAL,
     "Press a 608-2RS in from the knuckle side. 2 M4 inserts in its underside (from the sole). Print the outer face down, 5 walls, 40% gyroid. Its 608 pocket is 22.25 for PETG: print D20 first to check it."),
    ("D7_foot_cheek_back", "Foot: bearing cheek, back (roll 608 + half the roll-stop saddle)", foot_cheek(-1), "back", MATERIAL,
     "Mirror of D6. Press a 608-2RS in from the knuckle side. 2 M4 inserts in its underside. Print the outer face down, 5 walls, 40% gyroid. Its 608 pocket is 22.25 for PETG: print D20 first to check it."),
    ("D8_foot_sole", "Foot: sole plate (160 x 80)", sole(), "sole", MATERIAL,
     "8 x M4 x 10 from below (counterbored) into the cheeks' and heel posts' inserts. 8 x 3.4 holes for the TPU pads' "
     "M3 x 10 (from this part's top, heads clear of the posts and cheeks; added 2026-12-03, so a sole printed before needs "
     "these drilled or a reprint). Print flat, 3 walls, 15% gyroid: the foot is the leg's far end, every gram here costs "
     "the knee and hip."),
    ("D9a_heel_pad", "Foot: heel pad (TPU, 5 mm)", heel_pad(), "sole", "TPU",
     "Under the sole's heel (the heel posts' rear screw heads sit in its two big holes). 4 x M3 x 10 from the sole's top, "
     "through D8, threading into its 2.6 pilots: snug, don't crank (it's rubber). No glue: it's a wear part. With D9b it "
     "leaves an arch under the midfoot: the foot lands on soft pads at the heel and the ball, like a person's. Print flat, "
     "TPU 95A, 3 walls, 25% gyroid (soft). Not needed for the air tests."),
    ("D9b_ball_pad", "Foot: ball pad (TPU, 5 mm)", ball_pad(), "sole", "TPU",
     "Under the sole's front, from the ball of the foot to the toe. 4 x M3 x 10 from the sole's top, through D8, threading "
     "into its 2.6 pilots (snug, don't crank). Print flat, TPU 95A, 3 walls, 25% gyroid. Not needed for the air tests."),
    ("D10_heel_post", "Foot: heel post (holds a swivel yoke) x 2", post(-1), "post", ROD_MATERIAL,
     AS_IS + "Two per foot, the same part. 2 M4 inserts in its base. The yoke sits between its prongs on 2 x M5 x 16 + washers "
     "from outside, through the yoke into its two trapped M5 nuts (blue threadlocker); the yoke must swing freely. Print on its side (z face down), "
     "6 walls, 60% gyroid: it takes the rod's push (sized for 1000 N). Print 3: the third is for the break test. " + PA_CF),
    ("D11_swivel_yoke", "Foot: swivel yoke (the rod end's pin) x 2", yoke(-1), "yoke", ROD_MATERIAL,
     AS_IS + "Two per foot, the same part (turn it over for the other side). The rod end on an M5 x 25 through the cheeks with a washer "
     "each side of the ball; the nut sits in the hex pocket. Pivots: press an M5 nut into the hex pocket on the INSIDE face of "
     "each side bar first (light press, it stays put; before the rod end goes in): the post's M5 x 16 pivot screws thread into "
     "them. 3 M5 nuts per yoke. Print standing on its open bottom; "
     "100% infill. Print 3: the third is for the break test. " + PA_CF),
  ]
  out = []
  for name, title, body, orient, mat, notes in rows:
    if orient is True or orient is False:
      ps = to_print(body, flip=orient, material=mat)
    elif orient in ("front", "back"):
      ps = to_print(_outer_x_down(1 if orient == "front" else -1)(body), flip=False, material=mat)
    elif orient in (None, "sole", "yoke"):
      ps = to_print(_up_y(body), flip=False, material=mat)
    else:  # post, flat (D5): on its z face
      ps = to_print(body, flip=False, material=mat)
    qty = 3 if name.startswith(("D10", "D11")) else 1  # 2 per foot + 1 spare to break-test (2026-12-03)
    extra = {"f": body}
    if name.startswith("D5"):
      extra["supports"] = True  # flat on its 1.5 mm pitch boss: the body's underside needs supports (said in its notes)
    out.append(Part(name, title, mat, qty, ps, notes=notes, extra=extra))
  from humanoid_cad.leg import rod_standin
  from humanoid_cad.leg import thigh as TH
  from humanoid_cad.leg.link import Link
  from humanoid_cad.tolerances import PIN_LOCATE

  for code, m, which in (("D15_crank_calf", C.HI, "calf (upper)"), ("D16_crank_lower", C.LO, "lower")):
    body = C.crank_body(m["arm"], C.rod_side(m))
    p = Part(code, f"Ankle crank on the {which} ankle motor's output (C-fork for the rod end)", CRANK_MATERIAL,
             2 if code.startswith("D15") else 1,  # D15 = D16's shape: its second copy is the break-test spare
             to_print(body, flip=True, material=CRANK_MATERIAL),
             extra={"f": body, "supports": "tree supports under the hub (it stands 12 mm off the bed) and under the arm "
                                           "where it spans the fork"},
             notes=(AS_IS + "The fork's flat outer face (the top cheek) goes on the bed and the round centring bump points UP: the motor side must be the clean top layer. " + f"6 x M4 x 16 + washers into the {which} ankle motor's output (as L4c; the pockets are 12 mm deep past the "
                    "fork, use a long hex key). The rod end: an M5 nut slid into the slot in the arm first, then the ball on the "
                    "cone, an M5 x 25 with TWO washers under its head down through the top cheek, the ball and into the nut "
                    "(its tip ends flush with the arm's underside, 1.5 mm above the motor's mounting ring; blue threadlocker). "
                    "Print the top cheek's flat face down, 5 walls, 100% infill (it carries up to ~12 N*m); supports "
                    "(tree) under the hub and under the arm where it spans the fork. Since 2026-12-03 the C's back is 10 deep (was 5). "
                    "ABS since 2026-12-07 (the builder: no more PA6-CF for now; it bolts to a motor, so not PLA / PETG): the file is "
                    "scaled +0.5% for ABS shrink, turn the slicer's shrink compensation OFF; enclosure closed, brim. Across its "
                    "layers ABS holds roughly half what PA6-CF does: plenty for the bench and air tests and about 2x the motor's "
                    "peak (17 N*m = ~490 N on the rod), but not the 1000 N it was sized for in PA6-CF. Reprint in PA6-CF "
                    "before hard walking or the break test, or if one cracks. Since 2026-12-07 the fork keeps a free circle 21.2 across round the pin between the cheeks (the rod end's head is 18.2): the C's back starts 10.6 from the pin, 10 deep, and the block past the pin is gone (a crank printed before then stops the head ~9 mm short of the pin: reprint). D15 x 2: the second (same shape as D16) is the break-test spare (print it later, in PA6-CF)."))
    p.assembled = body
    p.lift, p.min_gap, p.uses, p.rotating_gap = (0.0, 0.0, 1.0), PIN_LOCATE - 0.01, ("output_m4",), J.GAP_MOVING
    out.append(p)
  out += rod_standin.parts()
  link_d = Link("thigh", "T", TH.THIGH, TH.HIP_RIG, SP.KNEE_D, top_label="hip", bottom_label="knee", leads=True)
  t4 = link_d.piece4()
  out.append(Part("T4D_thigh_knee_inner_100", "Thigh: knee end, inner, leg D (knee bent stop at 100 deg)", "ABS", 1,
                  to_print(t4, flip=True, material="ABS"), extra={"f": t4},
                  notes=("T4 with the knee's bent stop at 100 deg instead of 110: with leg D's shin on, the calf motor meets "
                         "the thigh at ~107 deg. Same hardware and inserts as T4; swap it in when D1-D3 go on the knee. "
                         "Lead channel (2026-12-12): the two ankle leads go up through the 14 x 14 slot in the column. "
                         "Print the inboard face down.")))
  b30, nut = pb.long_bolt_parts(30.0, "D12")
  b40, _ = pb.long_bolt_parts(40.0, "D13")
  b30.notes = b30.notes + " The ankle's pitch axle."
  b40.notes = b40.notes + " The ankle's roll axle."
  nut.name = "D14_printed_M6_nut"
  nut.qty = 2
  nut.notes = nut.notes + " Print TWO: one for each ankle axle (pitch D12, roll D13)."
  return out + [b30, b40, nut, petg_608_test()]


def petg_608_test() -> Part:
  """D20: three 608 pockets in PETG (22.15 / 22.25 / 22.35), each over a lip like D6/D7's, dimples 1-2-3 beside them."""
  sizes = (BEARING_BORE_PETG["608"] - 0.1, BEARING_BORE_PETG["608"], BEARING_BORE_PETG["608"] + 0.1)
  t, pitch = LIP_T + BEARING_W, 28.0
  body = _box(-15.0, 2 * pitch + 15.0, -15.0, 18.0, 0.0, t)
  cuts = []
  for i, d in enumerate(sizes):
    x = i * pitch
    cuts += [disc(d, LIP_T, t + 1.0, x, 0.0), disc(BEARING_LIP_D, -1.0, LIP_T + 0.01, x, 0.0)]
    cuts += [disc(2.0, t - 1.0, t + 1.0, x + (k - i / 2) * 4.0, 14.5) for k in range(i + 1)]  # 1, 2, 3 dimples
  body = J.solid(body, J.Feature(cut=cuts))
  return Part("D20_petg_608_test", "PETG 608 pocket test strip (22.15 / 22.25 / 22.35): print before D4, D6, D7", "PETG", 1,
              to_print(body, flip=False, material="PETG"), extra={"f": body},
              notes=(f"Print it first, flat as it comes, with the same PETG settings as D4/D6/D7. Press a 608 into each pocket "
                     f"(dimples: 1 = {sizes[0]:.2f}, 2 = {sizes[1]:.2f}, 3 = {sizes[2]:.2f} mm). The right one takes it with "
                     "a firm two-thumb press and holds it, no wobble (like the knee's L4d). D4, D6 and D7 are drawn at "
                     f"{sizes[1]:.2f}: if another one wins, tell Claude and they get regenerated before you print them."))


def render(out_png) -> None:
  """The ankle and foot close up at four poses (shin cut off above the crown)."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad import preview
  from humanoid_cad.leg import knee_test as kt

  col = {"shin": "tab:green", "knuckle": "tab:purple", "foot": "#9467bd", "yoke outboard": "tab:pink", "yoke inboard": "tab:pink",
         "crank HI": "tab:red", "crank LO": "tab:red", "rod outboard": "tab:orange", "rod inboard": "tab:orange",
         "head outboard": "tab:orange", "head inboard": "tab:orange"}
  clip = _box(-110, 90, AY - 75, AY + 55, -40, 90)
  poses = (("standing", 0, 0, 12, -125), ("toe up 25", -25, 0, 5, -90), ("toe down 20, rolled 15 out", 20, 15, 15, -150),
           ("rolled 15 in, from behind", 0, -15, 10, 180))
  fig = plt.figure(figsize=(13, 13))
  fig.suptitle("Leg D ankle + foot (left leg): shin green, knuckle purple, foot violet, yokes pink, cranks red, rods orange", fontsize=10)
  rgb = lambda c: np.array(matplotlib.colors.to_rgb(c))  # noqa: E731
  for k, (title, p, r, elev, azim) in enumerate(poses):
    ax = fig.add_subplot(2, 2, k + 1, projection="3d")
    for n, (s, b) in scene(p, r).items():
      if "motor" in n or "xt30" in n or n in ("shin outer", "shin mount"):
        continue
      s = s.intersect(clip)
      if s.Volume() < 1:
        continue
      c = "#9a9a9a" if ("608" in n or "axle" in n) else ("#333333" if n == "pad" else col.get(b, "tab:gray"))
      preview._draw(ax, preview.mesh(kt.to_world(s), 0.4), rgb(c), alpha=0.95, elev=elev, azim=azim)
    preview._equal(ax, np.array([-105.0, 26.0 - 75.0, AY - 72.0]), np.array([85.0, 26.0 + 55.0, AY + 55.0]))  # world = (x, 26 - z, y)
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title, fontsize=9)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
  fig.tight_layout()
  fig.savefig(out_png, dpi=95)
  plt.close(fig)
