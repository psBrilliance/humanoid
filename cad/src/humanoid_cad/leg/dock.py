"""The dock: where the robot hangs when it's powered off, and where it hangs to walk in the air (2026-12-26).

The builder (2026-12-26): a two-leg stand that holds the robot when it's powered off, "Ideally IT would be nice if it
could do this on it's own"; picked a dock it backs into; "Go ahead and design both" (on a wall, and free-standing);
"3d printing is preferred" (metal only for strength, and then pre-cut, "plug and play").

Robot frame R (mm), the pelvis's: x forward, y left, z up, H (the hip pitch axes) at z 0. Floor frame F (the free stand,
the wall plate's height): the same x and y, z up from the floor.

How it docks. Two steel pins stick out of the pelvis's back (P10, on the four M4 inserts the back wall already has for
"the stand"). The robot backs up until P10 touches the cradle (B1), each pin's washer passing through a window, then
bends its knees DROP (36.5 mm): each pin's sleeve slides down a V into a slot, and a ramp behind the slot pushes the
washer back, drawing the robot the last few mm onto the cradle. Seated, the pins carry it, and P10's lower half pressing
on the cradle stops it tipping forward. Powered off, its feet stay on the floor carrying only the legs (a leg with its
hip held and its foot planted can't fold). To leave it stands up DROP and walks away.

Walking in the air: the arm (B3) bolts AIR_UP (125 mm) higher, the robot is lifted on by hand, and a keeper pin (B2) per
side, pushed in over each sleeve, locks it down.

Pieces (B = dock; P10 goes on the robot, in prints/pelvis/):
  P10  dock bracket on the pelvis's back: 4 x M4 x 20 countersunk into the back wall's inserts; two M8 pins
  B7   pin sleeve x 2: over each M8 bolt, what sits in the cradle's slot
  B1   cradle: the two windows, Vs, slots and ramps; 3 x M5 countersunk into the arm's post
  B2   keeper pin x 2 (walking in the air only)
  B3   arm: a truss from the cradle back to the wall plate (or the free stand's crossbars), all of it above the hips,
       so the legs swing under it; only the wall (or the uprights) is behind the legs, out of their reach
  B4   wall plate: 4 wood screws into a stud; M5 inserts for the arm at both heights
  B5   gusset x 4 and B6 corner bracket x 10: the free stand's joints
The free stand's frame is pre-cut aluminium extrusion (2040 x 800 uprights and rails, 2040 x 500 crossbars and rear
bar): its members are long and carry the robot ~45 cm out in front, the one place in the dock where printed parts
are a poor fit (`printed_frame_estimate`: ~3 kg of filament for the same frame, and it would still creep).
"""

from __future__ import annotations

import itertools
import math
from functools import lru_cache

import cadquery as cq
import numpy as np

from humanoid.v1.layout import VARIANTS
from humanoid_cad.features import ORIGIN, X, Y, Z, to_print
from humanoid_cad.leg import pelvis
from humanoid_cad.leg.hip import cyl, prism_xz, prism_yz
from humanoid_cad.leg.joint import _box
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, INSERT_HOLE, INSERT_LEN

MAT = "PETG"
G = 9.81

# --- the robot ---------------------------------------------------------------------------------------------------
LEG = VARIANTS["Dh"]  # leg D with the real hip (the roll axis 40 above H): thigh 210, shin 205, ankle 68
STRAIGHT = LEG.thigh + LEG.shin + LEG.ankle_h  # 483: H to the sole, legs straight
STANCE_Q = (-0.25, 0.50)  # the sim's standing pose (spec.py stand_pose): hip pitch, knee (rad); ankle -0.25 keeps it flat
WALK_KNEE_MAX = 59.0  # the walk's knee, most bent (LEG_DESIGN.md, the joint envelope)
ENTRY_H = 475.0  # H above the floor while backing in: 5 mm taller than the walk's stance
MASS_NOW = 8.64  # kg, the robot today (LEG_DESIGN.md 2026-12-15)
MASS_DESIGN = 15.0  # kg, with arms, hands and a torso (a guess with room to spare)
DYN = 2.0  # walking in the air, and setting it down: peaks twice the static load
X_COM = 20.0  # the robot's centre of mass, x: about over the hips (20 mm forward, to be safe)
STOPS = {"hip_yaw": (-42.0, 42.0), "hip_roll": (-30.0, 30.0), "hip_pitch": (-80.0, 40.0), "knee": (0.0, 110.0),
         "ankle_pitch": (-40.0, 30.0), "ankle_roll": (-25.0, 25.0)}  # each joint to its stops (and a little past)
WALK = {"hip_yaw": (-18.0, 22.0), "hip_roll": (-17.0, 14.0), "hip_pitch": (-32.0, 16.0), "knee": (6.0, 59.0),
        "ankle_pitch": (-29.0, 4.0), "ankle_roll": (-10.0, 14.0)}  # what the walk uses (LEG_DESIGN.md)
WALK_TYPICAL = {"hip_yaw": (-9.0, 13.0), "hip_roll": (-10.0, 3.0), "hip_pitch": (-22.0, 11.0), "knee": (10.0, 53.0),
                "ankle_pitch": (-25.0, -3.0), "ankle_roll": (-1.0, 10.0)}  # its 1-99% band: backing slowly, straight
LEG_GAP = 20.0  # legs to the dock, at least (the layout's legs are slabs and motor cans: room for what they leave out)

# --- P10 and the pins ------------------------------------------------------------------------------------------
X_BACK = pelvis.X0  # -96: the pelvis's back wall
BR_T = 16.0  # P10's thickness
XF = X_BACK - BR_T  # -112: P10's back = the cradle's front
BR_Y, BR_Z = 80.0, (104.0, 198.0)
PIN_Y, PIN_Z = 50.0, 178.0  # the pins, seated (R)
M8_HOLE = 8.4
NUT_POCKET = (13.4, 8.5)  # M8 nyloc (13 across flats, 8 thick): across flats, depth; the M8 x 45 pokes 4 mm out above the deck
HEAD = (13.0, 8.0)  # M8 socket head: d, height
SLEEVE_OD = 16.0
CSK = {"M4": (4.5, 9.2), "M5": (5.5, 11.6)}  # countersunk screws (ISO 10642, 90 deg): hole, head dia at the face

# --- B1 the cradle -------------------------------------------------------------------------------------------
TOL_Y, TOL_Z = 8.0, 5.0  # how far off the robot may back in (sideways, height) and still pass the windows
T_W, T_SEAT = 10.0, 22.0  # the cradle's thickness round the windows, and at the seats (the ramp between)
SLEEVE_L = T_SEAT + 1.0  # 23: so seated, the washer is 1 mm off the cradle's back
SLOT_W = SLEEVE_OD + 1.0
SLOT_STRAIGHT = 6.0  # the slot's straight walls above the seated sleeve's middle
CR_Y, CR_Z0, TOP_BAND = 90.0, BR_Z[0], 16.0
CENTRE_Y = 25.0  # the cradle's middle: full thickness, on the arm's post
CHAMFER = 4.0  # round each window's front edge: a lead-in
POST_BOLTS_Z = (116.0, 176.0, 236.0)  # M5 x 30 countersunk, through the cradle's middle into the arm's post
KEEP_Z, KEEP_D, KEEP_IN = PIN_Z + SLEEVE_OD / 2 + 4.0, 6.4, 30.0  # the keeper pin: height, hole, blind end at |y| 30

# --- B3 the arm, B4 the wall plate ---------------------------------------------------------------------------------
POST_T = 24.0
POST_X = (XF - T_SEAT - POST_T, XF - T_SEAT)  # (-158, -134)
PLATE_T, FL_T, ARM_T = 20.0, 12.0, 30.0
XP = -422.0  # the wall plate's front = the arm flange's back (the free stand: the crossbars' front): the arm 288 long
X_WALL = XP - PLATE_T  # -442: the wall (a leg mixing joints within its CAD-checked ranges reaches x -422)
FL_X = (XP, XP + FL_T)
CHORD = 24.0
FL_Z = (48.0, 272.0)
FL_BOLTS_Z, FL_BOLT_Y = (60.0, 135.0, 185.0, 260.0), 9.0  # M5 x 20 into the plate's inserts (or T-nuts)
STRUT_Z = ((112.0, 136.0), (78.0, 102.0))  # the bottom strut at the post, at the flange (kept up off a folded leg)
WEB_Z = ((128.0, 152.0), (200.0, 224.5))  # the web (in tension) at the post, at the flange
AIR_UP = 125.0  # the arm this much higher for walking in the air: its top two bolts land on the bottom two's inserts
PLATE_Y = 25.0
SCREWS = 4  # wood screws (5 mm, countersunk) up the plate's middle

# --- the free stand (F) ---------------------------------------------------------------------------------------
UP_Y = (250.0, 270.0)  # 2040 uprights (40 along x, front flush with the crossbars), each side: 500 crossbars between
UP_X = (XP - 40.0, XP)
UP_Z = (40.0, 840.0)  # standing on the rails: 800 long
CB_X = (XP - 40.0, XP)  # 2040 crossbars, 40 along x (the arm's pull bends them about their strong axis)
CB_H = 20.0
RAIL_X = (-710.0, 90.0)  # 2040 rails, 40 tall, under the uprights: 800 long, the front ends past the robot's middle
RAIL_H = 40.0
REAR_X = (RAIL_X[0], RAIL_X[0] + 40.0)  # 2040 rear bar between the rails' back ends, lying flat (20 tall)
GUSSET = [(XP - 240.0, 0.0), (XP + 25.0, 0.0), (XP + 25.0, 40.0), (XP, 190.0), (XP - 40.0, 190.0), (XP - 240.0, 40.0)]
GUSSET_T = 8.0  # (x, z) above; below, lightening (20+ mm of rim left round it)
GUSSET_CUT = [(XP - 185.0, 55.0), (XP - 52.0, 55.0), (XP - 52.0, 155.0)]
BR_POCKET = (18.0, (108.0, 190.0), 10.0)  # P10's front, between the screws: half-width, z, depth (6 mm left)
GUSSET_HOLES = [(XP - 30.0, 90.0), (XP - 10.0, 90.0), (XP - 30.0, 150.0), (XP - 10.0, 150.0),
                (XP - 215.0, 30.0), (XP - 150.0, 30.0), (XP - 85.0, 30.0), (XP + 13.0, 30.0)]  # into T-nuts: upright, rail
CORNER = (40.0, 25.0, 5.0, 10.0)  # B6: width, leg length, thickness, the upright leg's holes this high (the rail's slot)
AL = {"E": 69000.0, "2040": 4.0e4, "2020": 6.7e3, "kg/m 2040": 0.85, "kg/m 2020": 0.5}  # typical datasheet values
PETG = {"E": 1800.0, "E_long": 900.0, "sustained": 5.0, "peak": 12.0, "density": 1.27}  # MPa (printed, along layers)


def _fillet_x(s: cq.Shape, r: float) -> cq.Shape:
  """Round the edges that run along x."""
  return cq.Workplane().add(s).edges("|X").fillet(r).val()


def washer() -> tuple[float, float]:
  return value("m8_fender_washer.outer_d"), value("m8_fender_washer.thickness")


@lru_cache(maxsize=None)
def dims() -> dict[str, float]:
  """The cradle's windows from the washer they pass."""
  w, _ = washer()
  win_w, win_h = w + 2 * TOL_Y + 2.0, w + 2 * TOL_Z + 2.0
  v_h = (win_w - SLOT_W) / 2  # 45 deg sides
  drop = win_h / 2 + v_h + SLOT_STRAIGHT
  z_e = PIN_Z + drop
  return dict(win_w=win_w, win_h=win_h, v_h=v_h, drop=drop, z_entry=z_e, win_bot=z_e - win_h / 2, win_top=z_e + win_h / 2,
              v_bot=z_e - win_h / 2 - v_h, ramp_top=z_e - win_h / 2, ramp_bot=PIN_Z - w / 2,
              top=z_e + win_h / 2 + TOP_BAND)


def h_seat() -> float:
  """H above the floor, docked."""
  return ENTRY_H - dims()["drop"]


def floor_z(setting: str) -> float:
  """The floor's z in R, the robot seated: 'dock' (on its feet) or 'air' (hanging AIR_UP higher)."""
  return -(h_seat() + (AIR_UP if setting == "air" else 0.0))


def knee_for(h: float) -> float:
  """Knee angle (deg) with H at h above the floor, the feet flat under the hips."""
  c = (h - LEG.ankle_h) / (LEG.thigh + LEG.shin)
  return 2 * math.degrees(math.acos(min(1.0, c)))


def stance_h() -> float:
  hp, kn = STANCE_Q
  return LEG.thigh * math.cos(hp) + LEG.shin * math.cos(hp + kn) + LEG.ankle_h


# --- P10 -----------------------------------------------------------------------------------------------------------
def _csk(size: str, x_face: float, depth: float, y: float, z: float, into: int) -> cq.Shape:
  """A countersunk hole along x from the face at x_face, `into` the part (+1 toward +x, -1 toward -x), depth long."""
  hole, d = CSK[size]
  h = (d - hole) / 2
  p0 = cq.Vector(x_face - into * 0.01, y, z)
  cone = cq.Solid.makeCone(d / 2 + 0.01, hole / 2, h + 0.01, p0, cq.Vector(into, 0, 0))
  return cone.fuse(cyl(hole, (x_face - into, y, z), (x_face + into * (depth + 1), y, z)))


@lru_cache(maxsize=None)
def bracket() -> cq.Shape:
  """P10 (R): a 16 mm plate on the pelvis's back wall and up past the deck's edge; the pins' nuts in pockets on its
  front, above the deck."""
  z0, z1 = BR_Z
  s = _fillet_x(_box(XF, X_BACK, -BR_Y, BR_Y, z0, z1), 6.0)
  for y, z in pelvis.STAND:
    for sy in (1, -1):
      s = s.cut(_csk("M4", XF, BR_T, sy * y, z, +1))
  hy, (pz0, pz1), pd = BR_POCKET  # lighter: it rides on the robot
  s = s.cut(_fillet_x(_box(X_BACK - pd, X_BACK + 1, -hy, hy, pz0, pz1), 5.0))
  af, depth = NUT_POCKET
  for sy in (1, -1):
    s = s.cut(cyl(M8_HOLE, (XF - 1, sy * PIN_Y, PIN_Z), (X_BACK + 1, sy * PIN_Y, PIN_Z)))
    nut = cq.Workplane("YZ", origin=(X_BACK - depth, 0, 0)).center(sy * PIN_Y, PIN_Z).polygon(6, af / math.cos(math.pi / 6)) \
      .extrude(depth + 1).val()
    s = s.cut(nut)
  return s


def sleeve() -> cq.Shape:
  """B7 along x behind P10 (R, the +y pin)."""
  return cyl(SLEEVE_OD, (XF, PIN_Y, PIN_Z), (XF - SLEEVE_L, PIN_Y, PIN_Z)).cut(
    cyl(M8_HOLE, (XF + 1, PIN_Y, PIN_Z), (XF - SLEEVE_L - 1, PIN_Y, PIN_Z)))


def pin_hardware(sy: int, lift: float = 0.0) -> dict[str, cq.Shape]:
  """The bought pieces of one pin (R), for pictures and the checks: washer, head."""
  w, t = washer()
  x0 = XF - SLEEVE_L
  z = PIN_Z + lift
  return {"washer": cyl(w, (x0, sy * PIN_Y, z), (x0 - t, sy * PIN_Y, z)),
          "head": cyl(HEAD[0], (x0 - t, sy * PIN_Y, z), (x0 - t - HEAD[1], sy * PIN_Y, z))}


# --- B1 -------------------------------------------------------------------------------------------------------------
def _window_cut(y0: float) -> cq.Shape:
  """One window + V + slot, through the cradle (x), with the lead-in round the window's front."""
  d = dims()
  x0, x1 = XF - T_SEAT - 1, XF + 1
  win = _fillet_x(_box(x0, x1, y0 - d["win_w"] / 2, y0 + d["win_w"] / 2, d["win_bot"], d["win_top"]), 6.0)
  hw = d["win_w"] / 2
  v = prism_yz([(y0 - hw, d["win_bot"] + 0.5), (y0 + hw, d["win_bot"] + 0.5), (y0 + SLOT_W / 2, d["v_bot"]),
                (y0 - SLOT_W / 2, d["v_bot"])], x0, x1)
  slot = _box(x0, x1, y0 - SLOT_W / 2, y0 + SLOT_W / 2, PIN_Z, d["v_bot"] + 0.5)
  bottom = cyl(SLOT_W, (x0, y0, PIN_Z), (x1, y0, PIN_Z))
  c = CHAMFER
  lead = cq.Solid.makeLoft([
    cq.Wire.makePolygon([cq.Vector(XF + 0.01, y0 + sy * (hw + c), d["z_entry"] + sz * (d["win_h"] / 2 + c))
                         for sy, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))], close=True),
    cq.Wire.makePolygon([cq.Vector(XF - c, y0 + sy * hw, d["z_entry"] + sz * d["win_h"] / 2)
                         for sy, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))], close=True)], ruled=True)
  return win.fuse(v).fuse(slot).fuse(bottom).fuse(lead)


@lru_cache(maxsize=None)
def cradle() -> cq.Shape:
  """B1 (R, seated). Its back, round the windows: T_W thick above each window's bottom, a ramp down to T_SEAT where the
  seated washer bears (1 mm off), T_SEAT below; the middle full thickness for the arm's post."""
  d = dims()
  z0, z1 = CR_Z0, d["top"]
  prof = [(XF, z0), (XF, z1), (XF - T_W, z1), (XF - T_W, d["ramp_top"]), (XF - T_SEAT, d["ramp_bot"]), (XF - T_SEAT, z0)]
  s = prism_xz(prof, -CR_Y, CR_Y).fuse(_box(XF - T_SEAT, XF, -CENTRE_Y, CENTRE_Y, z0, z1)).clean()
  for sy in (1, -1):
    s = s.cut(_window_cut(sy * PIN_Y))
    s = s.cut(cyl(KEEP_D, (XF - 6.0, sy * (CR_Y + 1), KEEP_Z), (XF - 6.0, sy * KEEP_IN, KEEP_Z)))  # the keeper pin's hole
  for z in POST_BOLTS_Z:
    s = s.cut(_csk("M5", XF, T_SEAT, 0.0, z, -1))
  return s


def keeper(sy: int = 1) -> cq.Shape:
  """B2 (R, in place on the +y side): a 6 mm D-pin (flat underneath, to print) from the cradle's edge in over the
  sleeve, with a tab to pull it by."""
  x = XF - 6.0
  r = (KEEP_D - 0.4) / 2
  y0, y1 = KEEP_IN + 1.0, CR_Y + 1.0
  rod = cyl(2 * r, (x, y0, KEEP_Z), (x, y1, KEEP_Z)).cut(_box(x - 5, x + 5, y0 - 1, y1 + 1, KEEP_Z - 5, KEEP_Z - r + 0.6))
  tab = _box(x - 12.0, x + 12.0, y1, y1 + 6.0, KEEP_Z - r + 0.6, KEEP_Z + 16.0)
  s = rod.fuse(tab)
  return s if sy > 0 else s.mirror("XZ")


# --- B3 the arm ----------------------------------------------------------------------------------------------------
def _band(p0, p1, w: float, y0: float, y1: float) -> cq.Shape:
  """A straight member of width w (in x-z) from p0 to p1 (centreline)."""
  a, b = np.array(p0, float), np.array(p1, float)
  t = (b - a) / np.linalg.norm(b - a)
  n = np.array([-t[1], t[0]]) * w / 2
  return prism_xz([tuple(a + n), tuple(b + n), tuple(b - n), tuple(a - n)], y0, y1)


@lru_cache(maxsize=None)
def arm() -> cq.Shape:
  """B3 (R): the post the cradle bolts to, the flange on the wall plate, a top chord (tension), a bottom strut
  (compression) and a web (tension) between. All above z 48: the legs swing under it."""
  y0, y1 = -ARM_T / 2, ARM_T / 2
  ztop = dims()["top"]
  px0, px1 = POST_X
  fx0, fx1 = FL_X
  post = _box(px0, px1, y0, y1, CR_Z0, ztop)
  flange = _box(fx0, fx1, y0, y1, *FL_Z)
  top = _box(fx1 - 1, px0 + 1, y0, y1, ztop - CHORD, ztop)
  (sp0, sp1), (sf0, sf1) = STRUT_Z
  strut = prism_xz([(px0 + 1, sp0), (px0 + 1, sp1), (fx1 - 1, sf1), (fx1 - 1, sf0)], y0, y1)
  (wp0, wp1), (wf0, wf1) = WEB_Z
  web = prism_xz([(px0 + 1, wp0), (px0 + 1, wp1), (fx1 - 1, wf1), (fx1 - 1, wf0)], y0, y1)
  s = post.fuse(flange).fuse(top).fuse(strut).fuse(web).clean()
  for z in POST_BOLTS_Z:  # inserts for the cradle's M5s
    s = s.cut(cyl(INSERT_HOLE["M5"], (px1 + 1, 0, z), (px1 - INSERT_LEN["M5"] - 1.0, 0, z)))
  for z in FL_BOLTS_Z:
    for y in (FL_BOLT_Y, -FL_BOLT_Y):
      s = s.cut(cyl(CLEAR["M5"], (fx0 - 1, y, z), (fx1 + 1, y, z)))
  return s


def arm_bolt_heads() -> list[cq.Shape]:
  """The flange bolts' heads (M5 socket, 8.5 x 5) on its front: they must clear the chords."""
  return [cyl(8.5, (FL_X[1], y, z), (FL_X[1] + 5.0, y, z)) for z in FL_BOLTS_Z for y in (FL_BOLT_Y, -FL_BOLT_Y)]


# --- B4 the wall plate (F) ----------------------------------------------------------------------------------------
def plate_inserts_f() -> list[float]:
  """The plate's insert heights above the floor: the arm's bolts at 'dock' and at 'air'."""
  hs = h_seat()
  return sorted({round(z + hs + up, 2) for z in FL_BOLTS_Z for up in (0.0, AIR_UP)})


def plate_span_f() -> tuple[float, float]:
  zs = plate_inserts_f()
  return zs[0] - 12.0, zs[-1] + 12.0


def wall_screws_f() -> list[float]:
  z0, z1 = plate_span_f()
  return [float(z) for z in np.linspace(z0 + 20.0, z1 - 20.0, SCREWS)]


@lru_cache(maxsize=None)
def wall_plate() -> cq.Shape:
  """B4 (F): on the wall, its back on x = X_WALL."""
  z0, z1 = plate_span_f()
  s = _fillet_x(_box(X_WALL, XP, -PLATE_Y, PLATE_Y, z0, z1), 6.0)
  for z in plate_inserts_f():
    for y in (FL_BOLT_Y, -FL_BOLT_Y):
      s = s.cut(cyl(INSERT_HOLE["M5"], (XP + 1, y, z), (XP - INSERT_LEN["M5"] - 1.0, y, z)))
  for z in wall_screws_f():  # 5 mm wood screws, countersunk flush: the arm's flange covers them
    s = s.cut(_csk("M5", XP, PLATE_T, 0.0, z, -1))
  return s


# --- the free stand (F) ------------------------------------------------------------------------------------------
def crossbars_f(setting: str = "dock") -> list[tuple[float, float]]:
  """(z0, z1) of the two 2040 crossbars: at the arm flange's top and bottom bolts."""
  up = AIR_UP if setting == "air" else 0.0
  return [(z + h_seat() + up - CB_H / 2, z + h_seat() + up + CB_H / 2) for z in (FL_BOLTS_Z[0], FL_BOLTS_Z[-1])]


VSLOT = (9.16, 6.2, 1.8, 6.0, 4.2)  # 20-series V-slot, drawn: mouth at the face, throat, V depth, slot depth, centre bore


@lru_cache(maxsize=None)
def _profile_2040(a: float, b: float, length: float) -> cq.Shape:
  """A 2040 V-slot section, a (x) by b (y), run along z from 0 to `length`: the bars as bought, for the pictures (the
  checks use their boxes)."""
  mouth, throat, vd, sd, bore = VSLOT
  s = cq.Workplane("XY").rect(a, b, centered=False).extrude(length).val()
  dw = [(-0.5, mouth / 2 + 0.5), (0.0, mouth / 2), (vd, throat / 2), (sd, throat / 2)]
  half = [(d, w) for d, w in dw]
  groove = [(d, -w) for d, w in half] + [(d, w) for d, w in reversed(half)]  # (depth in, across)
  faces = [(lambda d, w, c: (d, c + w), b), (lambda d, w, c: (a - d, c + w), b),
           (lambda d, w, c: (c + w, d), a), (lambda d, w, c: (c + w, b - d), a)]
  for to_xy, side in faces:
    for c in np.arange(10.0, side, 20.0):
      pts = [to_xy(d, w, float(c)) for d, w in groove]
      s = s.cut(cq.Workplane("XY", origin=(0, 0, -1)).polyline(pts).close().extrude(length + 2).val())
  for i in np.arange(10.0, a, 20.0):
    for j in np.arange(10.0, b, 20.0):
      s = s.cut(cq.Solid.makeCylinder(bore / 2, length + 2, cq.Vector(float(i), float(j), -1)))
  return s


def extrusion(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Shape:
  """A 2040 bar filling the box x0..x1, y0..y1, z0..z1, its slots along its length."""
  lx, ly, lz = x1 - x0, y1 - y0, z1 - z0
  long = int(np.argmax([lx, ly, lz]))
  if long == 2:
    s = _profile_2040(lx, ly, lz)
  elif long == 0:
    s = _profile_2040(lz, ly, lx).rotate(ORIGIN, Y, 90)  # its z along x, its x along z
  else:
    s = _profile_2040(lx, lz, ly).rotate(ORIGIN, X, -90)  # its z along y, its y along z
  bb = s.BoundingBox()
  return s.translate(cq.Vector(x0 - bb.xmin, y0 - bb.ymin, z0 - bb.zmin))


def frame_bars_f(setting: str = "dock", drawn: bool = False) -> dict[str, cq.Shape]:
  """The extrusion (bought), F: boxes for the checks, or (drawn) the slotted bars for the pictures."""
  bar = extrusion if drawn else _box
  out = {}
  for sy in (1, -1):
    ya, yb = sorted((sy * UP_Y[0], sy * UP_Y[1]))
    out[f"upright {sy:+d}"] = bar(*UP_X, ya, yb, *UP_Z)
    out[f"rail {sy:+d}"] = bar(*RAIL_X, ya, yb, 0.0, RAIL_H)
  for i, (z0, z1) in enumerate(crossbars_f(setting)):
    out[f"crossbar {i}"] = bar(*CB_X, -UP_Y[0], UP_Y[0], z0, z1)
  out["rear bar"] = bar(*REAR_X, -UP_Y[0], UP_Y[0], 0.0, CB_H)
  return out


def gusset() -> cq.Shape:
  """B5 as on the left upright's outer face (F)."""
  y0 = UP_Y[1]
  s = prism_xz(GUSSET, y0, y0 + GUSSET_T).cut(prism_xz(GUSSET_CUT, y0 - 1, y0 + GUSSET_T + 1))
  for x, z in GUSSET_HOLES:
    s = s.cut(cyl(CLEAR["M5"], (x, y0 - 1, z), (x, y0 + GUSSET_T + 1, z)))
  return s


def gussets_f() -> list[cq.Shape]:
  g = gusset()
  inner = g.translate(cq.Vector(0, -(UP_Y[1] - UP_Y[0]) - GUSSET_T, 0))
  return [g, inner, g.mirror("XZ"), inner.mirror("XZ")]


def corner() -> cq.Shape:
  """B6: an L bracket for 2040, 40 wide, one M5 per slot in each leg. The flat leg on the crossbar's (or rear bar's) top,
  the upright one on the upright's (or rail's) face, its holes 10 up: the rail's top slot is 10 above the rear bar."""
  w, a, t, hz = CORNER
  s = _box(0, a, 0, w, 0, t).fuse(_box(0, t, 0, w, 0, a)).clean()
  s = s.fuse(prism_xz([(t - 0.01, t - 0.01), (t + 2.5, t - 0.01), (t - 0.01, t + 2.5)], 0, w))  # a small fillet in the bend
  for y in (10.0, 30.0):
    s = s.cut(cyl(CLEAR["M5"], ((a + t) / 2, y, -1), ((a + t) / 2, y, t + 1)))
    s = s.cut(cyl(CLEAR["M5"], (-1, y, hz), (t + 1, y, hz)))
  return s


def corners_f(setting: str = "dock") -> list[cq.Shape]:
  """The 10 corner brackets B6 in place (F): on top of and under each crossbar's ends, on top of the rear bar's ends;
  the upright leg on the upright's (rail's) inner face."""
  top = corner().rotate(ORIGIN, Z, -90)  # its flat leg toward -y, its upright leg on a +y face, its width along x
  under = top.mirror("XY")
  spots = [(top, UP_X[0], z1, "zmin") for _, z1 in crossbars_f(setting)]
  spots += [(under, UP_X[0], z0, "zmax") for z0, _ in crossbars_f(setting)]
  spots += [(top, REAR_X[0], CB_H, "zmin")]
  out = []
  for sh, x0, z, end in spots:
    bb = sh.BoundingBox()
    placed = sh.translate(cq.Vector(x0 - bb.xmin, UP_Y[0] - bb.ymax, z - getattr(bb, end)))
    out += [placed, placed.mirror("XZ")]
  return out


# --- placing it all in R ---------------------------------------------------------------------------------------
def f_to_r(s: cq.Shape, setting: str) -> cq.Shape:
  return s.translate(cq.Vector(0, 0, floor_z(setting)))


def arm_r() -> dict[str, cq.Shape]:
  """The cradle and arm with the robot seated (R): the same at both settings."""
  return {"cradle": cradle(), "arm": arm()}


def dock_r(version: str, setting: str, drawn: bool = False) -> dict[str, cq.Shape]:
  """Everything that isn't the robot, in R with the robot seated: version 'wall' or 'stand' (drawn: the extrusion with
  its slots, for the pictures)."""
  out = dict(arm_r())
  if version == "wall":
    out["wall plate"] = f_to_r(wall_plate(), setting)  # on the wall: relative to the robot it's AIR_UP lower at 'air'
  else:
    for k, s in frame_bars_f(setting, drawn).items():
      out[k] = f_to_r(s, setting)
    for i, s in enumerate(gussets_f()):
      out[f"gusset {i}"] = f_to_r(s, setting)
    for i, s in enumerate(corners_f(setting)):
      out[f"corner {i}"] = f_to_r(s, setting)
  return out


# --- the checks ----------------------------------------------------------------------------------------------------
def _fcl_box(x0, x1, y0, y1, z0, z1):
  import fcl

  return fcl.CollisionObject(fcl.Box(x1 - x0, y1 - y0, z1 - z0),
                             fcl.Transform(np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])))


def obstacles(version: str, setting: str, floor: bool = True, dz: float = 0.0) -> list[tuple[str, object]]:
  """The dock as boxes round each piece (R, the robot seated; dz shifts them: the robot backing in stands DROP higher),
  plus the wall behind the plate and the floor."""
  from humanoid_cad.leg.joint import _bvh

  out = []
  for k, sh in dock_r(version, setting).items():
    if k.split()[0] in ("cradle", "arm", "gusset", "wall"):  # printed: the real shape
      out.append((k, _bvh(sh.translate(cq.Vector(0, 0, dz)))))
    else:  # extrusion: boxes already
      bb = sh.BoundingBox()
      out.append((k, _fcl_box(bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin + dz, bb.zmax + dz)))
  fz = floor_z(setting) + dz
  if version == "wall":
    out.append(("the wall", _fcl_box(X_WALL - 100, X_WALL, -1500, 1500, fz, fz + 2500)))
  if floor:
    out.append(("the floor", _fcl_box(-2000, 2000, -2000, 2000, fz - 100, fz)))
  return out


def _poses(ranges: dict[str, tuple[float, float]], n: int, seed: int) -> list[dict[str, float]]:
  from humanoid_cad.leg import layout as LY

  rng = np.random.default_rng(seed)
  out = [dict(zip(LY.JOINTS, c)) for c in itertools.product(*[ranges[j] for j in LY.JOINTS])]
  return out + [{j: float(rng.uniform(*ranges[j])) for j in LY.JOINTS} for _ in range(n)]


def single_stops() -> list[dict[str, float]]:
  """Each joint alone to each of its stops and halfway, the others at 0 (hanging straight)."""
  from humanoid_cad.leg import layout as LY

  zero = {j: 0.0 for j in LY.JOINTS}
  return [dict(zero, **{j: v}) for j in LY.JOINTS for lo, hi in [STOPS[j]] for v in (lo, lo / 2, hi / 2, hi)]


def docked_q() -> dict[str, float]:
  """Seated: the feet flat under the hips (sim signs, deg)."""
  t = knee_for(h_seat()) / 2
  return {"hip_yaw": 0.0, "hip_roll": 0.0, "hip_pitch": -t, "knee": 2 * t, "ankle_pitch": -t, "ankle_roll": 0.0}


def leg_gaps(version: str, setting: str, poses: list[dict[str, float]], floor: bool = True,
             dz: float = 0.0) -> dict[str, tuple[float, str, dict]]:
  """Smallest gap from the left leg (the dock is symmetric) to each obstacle over the poses: (gap, leg part, pose)."""
  import fcl

  from humanoid_cad.leg import layout as LY

  objs = [o for o in LY.build_objects(LEG, sides=(1,)) if o.body != "pelvis"]
  obs = obstacles(version, setting, floor, dz)
  best = {k: (1e9, "", {}) for k, _ in obs}
  for q in poses:
    LY.place(objs, LEG, q)
    for k, ob in obs:
      for o in objs:
        r = fcl.DistanceResult()
        dist = fcl.distance(o.obj, ob, fcl.DistanceRequest(), r)
        if dist < best[k][0]:
          best[k] = (dist, o.shape.name, q)
  return best


def loads() -> tuple[list[str], list[str]]:
  """Hand calculations (MASS_DESIGN, peaks DYN x static; PETG creep as E_long): (problems, lines)."""
  w_s = MASS_DESIGN * G
  w_p = w_s * DYN
  d = dims()
  probs, lines = [], []

  def chk(name: str, val: float, lim: float, unit: str, peak: bool = True, low_ok: bool = True) -> None:
    ok = val <= lim if low_ok else val >= lim
    lines.append(f"- {name}: {val:.1f} {unit} ({'peak' if peak else 'static'}; {'limit' if low_ok else 'needs'} {lim:g}) "
                 f"{'OK' if ok else 'FAIL'}")
    if not ok:
      probs.append(f"{name} {val:.1f} {unit}")

  lines.append(f"Loads: a {MASS_DESIGN:.0f} kg robot (today {MASS_NOW} kg), peaks {DYN:g} x static, centre of mass "
               f"{X_COM:.0f} mm ahead of the hips. PETG limits {PETG['sustained']:g} MPa held, {PETG['peak']:g} MPa peak.")
  chk("each sleeve on its seat (bearing)", w_p / 2 / (SLEEVE_OD * T_SEAT), PETG["peak"], "MPa")
  lever = X_COM - (XF - T_SEAT / 2)
  arm_z = PIN_Z - (BR_Z[0] + 10.0)
  f_couple = w_s * lever / arm_z  # pins pulled back by the washers, P10's foot pushed on the cradle
  lines.append(f"- tipping forward on the pins: {w_s * lever / 1000:.1f} N m held by the washers (top) and P10's foot "
               f"({arm_z:.0f} mm below): {f_couple:.0f} N each, {f_couple * DYN:.0f} N peak")
  chk("P10 bending at the pins", f_couple * DYN / 2 * (PIN_Z - pelvis.STAND[1][1]) / (60.0 * BR_T ** 2 / 6), PETG["peak"],
      "MPa")
  chk("each of P10's top M4 screws (pull-out, into the pelvis's inserts)", f_couple * DYN / 2, 800.0, "N")
  chk("the cradle bending out to its middle", f_couple * DYN / 2 * (PIN_Y - CENTRE_Y) / ((d["top"] - CR_Z0) * T_W ** 2 / 6),
      PETG["peak"], "MPa")
  m_post = w_p * (X_COM - POST_X[1])
  chk("the cradle's top M5 (pull-out, its insert in the post)", m_post / (POST_BOLTS_Z[-1] - CR_Z0), 1200.0, "N")
  m_wall = w_s * (X_COM - XP)
  h = (d["top"] - CHORD / 2) - sum(STRUT_Z[1]) / 2
  f_ch = m_wall / h
  chk("the arm's top chord and strut (held)", f_ch / (CHORD * ARM_T), PETG["sustained"], "MPa", peak=False)
  ls = math.hypot(POST_X[0] - FL_X[1], sum(STRUT_Z[0]) / 2 - sum(STRUT_Z[1]) / 2)
  i_min = min(ARM_T * CHORD ** 3, CHORD * ARM_T ** 3) / 12
  chk("the arm's strut, buckling margin (crept)", math.pi ** 2 * PETG["E_long"] * i_min / ls ** 2 / (f_ch * DYN), 3.0, "x",
      low_ok=False)
  strain = f_ch / (PETG["E_long"] * CHORD * ARM_T)
  sag_arm = strain * ((POST_X[0] - FL_X[1]) + ls) / h * (X_COM - XP)
  lines.append(f"- the arm's sag at the robot, crept: {sag_arm:.1f} mm (held {MASS_DESIGN:.0f} kg)")
  z0p, _ = plate_span_f()
  chk("the wall plate's top wood screw (pull-out)", m_wall * DYN / (wall_screws_f()[-1] - z0p), 600.0, "N")

  # the free stand
  cross = 2 * UP_Y[0] / 1000
  m_al = AL["kg/m 2040"] * (4 * 0.8 + 3 * cross)
  m_printed = PETG["density"] * 0.45 * sum(f().Volume() for f in (cradle, arm)) / 1000 / 1000 + \
    PETG["density"] * 0.45 * 4 * gusset().Volume() / 1e6
  m_frame = m_al + m_printed
  x_frame = (AL["kg/m 2040"] * (2 * 0.8 * sum(UP_X) / 2 + 2 * cross * sum(CB_X) / 2 + cross * sum(REAR_X) / 2
                                + 2 * 0.8 * sum(RAIL_X) / 2) + m_printed * -300.0) / m_frame
  push_h = h_seat() + PIN_Z
  f_push = m_frame * G * (x_frame - RAIL_X[0]) / push_h
  lines.append(f"- free stand: {m_frame:.1f} kg ({m_al:.1f} kg of extrusion), its centre of mass at x {x_frame:.0f}")
  chk("free stand: push it takes to tip it backward (the robot backing in, at the pins' height)", f_push, 15.0, "N",
      peak=False, low_ok=False)
  x_tip = RAIL_X[1] + m_frame * (RAIL_X[1] - x_frame) / MASS_DESIGN
  chk("free stand: how far forward the robot's centre of mass may be before it tips (x, mm)", x_tip, 150.0, "mm",
      peak=False, low_ok=False)
  m_up = m_wall / 2
  chk("free stand: each upright's bending stress (aluminium)", m_up * 20.0 / AL["2040"], 60.0, "MPa", peak=False)
  ei = AL["E"] * AL["2040"]
  cb = crossbars_f()
  th_up = m_up * (cb[0][0] - RAIL_H) / ei
  th_rail = m_up * (RAIL_X[1] - UP_X[1]) / (2 * ei)
  f_cb = m_wall / (cb[1][0] - cb[0][0])
  th_cb = 2 * (f_cb * (2 * UP_Y[0]) ** 3 / (48 * ei)) / (cb[1][0] - cb[0][0])
  sag = (th_up + th_rail + th_cb) * (X_COM - sum(UP_X) / 2)
  chk("free stand: its sag at the robot (held, no creep)", sag, 6.0, "mm", peak=False)
  return probs, lines


def printed_frame_estimate() -> str:
  """What the free stand's frame would weigh printed: PETG boxes 100 mm square as stiff as the 2040s (crept)."""
  ei = AL["E"] * AL["2040"]
  i_need = ei / PETG["E_long"]
  t = 1.0
  while (100.0 ** 4 - (100.0 - 2 * t) ** 4) / 12 < i_need:
    t += 0.1
  area = 100.0 ** 2 - (100.0 - 2 * t) ** 2
  metres = 4 * 0.8 + 3 * 2 * UP_Y[0] / 1000
  return (f"printed as stiff as the 2040s (PETG creeps to ~{PETG['E_long']:.0f} MPa): 100 mm square boxes with "
          f"{t:.1f} mm walls, {area * metres * PETG['density'] / 1000:.1f} kg of filament for the {metres:.1f} m of frame")


def report() -> tuple[list[str], list[str]]:
  """Everything the build checks about the dock: (problems, lines)."""
  d = dims()
  w, wt = washer()
  probs, lines = [], ["## The dock"]
  lines.append(f"- backing in: H {ENTRY_H:.0f} above the floor (the walk stands at {stance_h():.0f}), knees {knee_for(ENTRY_H):.0f} "
               f"deg; seated H {h_seat():.1f} (knees {knee_for(h_seat()):.1f}; the walk bends them to {WALK_KNEE_MAX:.0f})")
  if knee_for(h_seat()) > WALK_KNEE_MAX:
    probs.append(f"docking bends the knees to {knee_for(h_seat()):.1f} deg, more than the walk does")
  lines.append(f"- windows {d['win_w']:.0f} x {d['win_h']:.0f} for a {w:.0f} mm washer: it may back in {TOL_Y:.0f} mm off "
               f"sideways and {TOL_Z:.0f} mm off in height (+{CHAMFER:.0f} mm of lead-in), up to {SLEEVE_L - T_W:.0f} mm short "
               f"of touching (the ramps draw it in); it bends its knees {d['drop']:.1f} mm to seat")
  ramp = math.degrees(math.atan((T_SEAT - T_W) / (d["ramp_top"] - d["ramp_bot"])))
  lines.append(f"- ramp {ramp:.0f} deg off upright; seated the washers sit {SLEEVE_L - T_SEAT:.0f} mm off the cradle")
  t_keep = T_SEAT - (T_SEAT - T_W) * (KEEP_Z - d["ramp_bot"]) / (d["ramp_top"] - d["ramp_bot"])
  keep_gap = KEEP_Z - KEEP_D / 2 - (PIN_Z + SLEEVE_OD / 2)
  lines.append(f"- keeper pin's hole: {keep_gap:.1f} mm over the seated sleeve, {6.0 - KEEP_D / 2:.1f} / "
               f"{t_keep - 6.0 - KEEP_D / 2:.1f} mm of wall in front / behind")
  if keep_gap < 0.3 or t_keep - 6.0 - KEEP_D / 2 < 2.0:
    probs.append("keeper pin's hole")
  members = arm().cut(_box(FL_X[0] - 1, FL_X[1] + 0.01, -ARM_T, ARM_T, FL_Z[0] - 1, FL_Z[1] + 1))  # all but the flange
  gap_h = min(hd.distance(members) for hd in arm_bolt_heads())
  lines.append(f"- the arm flange's bolt heads clear its members by {gap_h:.1f} mm")
  if gap_h < 1.0:
    probs.append(f"arm bolt heads {gap_h:.1f} mm from the members")
  lines.append(f"- wall plate: {plate_span_f()[1] - plate_span_f()[0]:.0f} tall, its bottom {plate_span_f()[0]:.1f} mm off "
               f"the floor; inserts at {', '.join(f'{z:.0f}' for z in plate_inserts_f())}")

  mixes = _poses(dict(LEG.ranges), 1500, 1)
  sweeps = [(v, "air", single_stops(), True, 0.0, "hanging, each joint alone to its stops", True) for v in ("wall", "stand")]
  sweeps += [(v, "air", mixes, True, 0.0, "hanging, any mix in the ranges the leg's CAD is checked over", True)
             for v in ("wall", "stand")]
  sweeps += [(v, "dock", [docked_q()], True, 0.0, "docked", True) for v in ("wall", "stand")]
  sweeps += [("stand", "dock", _poses(WALK_TYPICAL, 800, 2), False, -d["drop"], "backing in, the walk's typical joint "
               "ranges (1-99%)", True)]
  sweeps += [(v, "air", _poses(STOPS, 1500, 3), True, 0.0, "for information: every joint at a stop at once", False)
             for v in ("wall", "stand")]
  for version, setting, poses, floor, dz, what, counts in sweeps:
    g = leg_gaps(version, setting, poses, floor, dz)
    worst = sorted(g.items(), key=lambda kv: kv[1][0])[:3]
    lines.append(f"- legs, {version} ({what}, {len(poses)} poses): "
                 + "; ".join(f"{k} {'touching' if v[0] < 0 else f'{v[0]:.0f} mm'} ({v[1]})" for k, v in worst))
    for k, (gap, part, q) in g.items():
      if counts and gap < LEG_GAP and not (k == "the floor" and setting == "dock"):
        probs.append(f"{version}/{setting}: the leg's {part} {gap:.0f} mm from {k}")
  lp, ll = loads()
  lines += ll
  lines.append(f"- {printed_frame_estimate()} (the reason the free stand's frame is extrusion)")
  return probs + lp, lines


# --- the parts -----------------------------------------------------------------------------------------------------
def _placed(s: cq.Shape, rots: list[tuple[cq.Vector, float]], keepout: cq.Shape | None = None):
  """s rotated in turn, then onto the bed (PETG: no scaling); the keepout moved the same way."""
  for ax, a in rots:
    s = s.rotate(ORIGIN, ax, a)
    keepout = keepout.rotate(ORIGIN, ax, a) if keepout is not None else None
  dz = -s.BoundingBox().zmin
  return to_print(s, flip=False, material=MAT), (keepout.translate(cq.Vector(0, 0, dz)) if keepout is not None else None)


def build() -> list[Part]:
  d = dims()
  w, wt = washer()
  common = " PETG, 4 walls, 30% gyroid."
  zs = plate_inserts_f()
  p10, _ = _placed(bracket(), [(Y, -90.0)])
  washer_zone = None
  for sy in (1, -1):  # B1's back where the washers bear: no part number there
    b = _box(XF - T_SEAT - 2, XF - T_W + 2, sy * PIN_Y - 26, sy * PIN_Y + 26, CR_Z0 - 1, d["top"] + 1)
    washer_zone = b if washer_zone is None else washer_zone.fuse(b)
  b1, k1 = _placed(cradle(), [(Y, 90.0)], washer_zone)
  z0p, z1p = plate_span_f()
  b4, k4 = _placed(wall_plate(), [(Y, -90.0), (Z, 45.0)],
                   _box(XP - 2, XP + 2, -ARM_T / 2 - 1, ARM_T / 2 + 1, z0p - 1, z1p + 1))  # the arm's flange bears there
  parts = [
    Part("P10_pelvis_dock_bracket", "Pelvis: dock bracket (the robot's half of the dock)", MAT, 1, p10,
         notes=("On the pelvis's back wall: 4 x M4 x 20 countersunk (ISO 10642) into the 4 inserts already there (both "
                "halves: it ties them too). The pins: an M8 x 45 socket head through a fender washer (DIN 9021, "
                f"{w:.0f} x {wt:.0f}) and a sleeve B7, from behind, into an M8 nyloc in the pocket on the front (above "
                "the deck). Prints back face down (the countersinks on the bed)." + common)),
    Part("B7_dock_pin_sleeve", "Dock: pin sleeve (on each M8 pin, what sits in the cradle's slot)", MAT, 2,
         _placed(sleeve(), [(Y, 90.0)])[0],
         notes=f"{SLEEVE_OD:.0f} OD x {SLEEVE_L:.0f} long over the M8, between P10 and the washer. Prints standing. PETG, 100%."),
    Part("B1_dock_cradle", "Dock: cradle (two windows, a V and a slot each, the ramps behind)", MAT, 1, b1,
         notes=("3 x M5 x 30 countersunk from the front into the arm's post (inserts in B3): heads flush, P10 slides on "
                f"this face. The keeper pins B2 go in from the side edges. Prints front face down." + common),
         extra={"label_keepout": k1}),
    Part("B2_dock_keeper_pin", "Dock: keeper pin (walking in the air: locks the pins down)", MAT, 2,
         _placed(keeper(), [])[0],
         notes=("With the robot seated, push one in from each side edge of the cradle, over the sleeve; pull them before "
                "it leaves. Prints flat side down. PETG, 100%.")),
    Part("B3_dock_arm", "Dock: arm (cradle to the wall plate, or to the free stand's crossbars)", MAT, 1,
         _placed(arm(), [(X, 90.0)])[0],
         notes=("3 M5 inserts in the post's front for the cradle. 4 x M5 x 20 socket through the flange into the wall "
                f"plate's inserts: the lower four for docking, the upper four for walking in the air ({AIR_UP:.0f} mm "
                "higher). On the free stand: the top and bottom pairs only, M5 x 16 into T-nuts in the crossbars' "
                "front slots. Prints on its side." + common)),
    Part("B4_dock_wall_plate", "Dock: wall plate (the wall version)", MAT, 1, b4,
         notes=(f"{len(zs)} M5 inserts in the front. Screw it to a stud (or a plywood panel screwed to two) with "
                f"{SCREWS} x 5 mm (#10) x 75 mm countersunk wood screws, upright, its back on the wall and its bottom "
                f"{z0p:.1f} mm off the floor (a level, and the floor where the robot will stand). Prints back face down, "
                "corner to corner on the bed." + common),
         extra={"label_keepout": k4}),
    Part("B5_dock_gusset", "Dock, free stand: gusset (an upright onto its rail)", MAT, 4, _placed(gusset(), [(X, 90.0)])[0],
         notes=("One each side of each upright's foot: 8 x M5 x 12 button head into T-nuts (4 in the upright's two slots, "
                "4 in the rail's upper side slot). Prints flat." + common)),
    Part("B6_dock_corner", "Dock, free stand: corner bracket (crossbars to the uprights, the rear bar to the rails)", MAT, 10,
         _placed(corner(), [(X, 90.0)])[0],
         notes=("Each crossbar end: one on top, one underneath; the rear bar's ends: one on top. 4 x M5 x 10 + T-nuts "
                "each. Prints with the L on the bed." + common)),
  ]
  return parts


# --- the picture ---------------------------------------------------------------------------------------------------
COLOURS = {"P10": "#1f77b4", "pins": "#9a9a9a", "cradle": "#2ca02c", "arm": "#2ca02c", "plate": "#2ca02c",
           "keeper": "#d62728", "bracket": "#2ca02c", "extrusion": "#b0b7bf", "pelvis": "#ff7f0e", "leg": "#8c8c8c",
           "motor": "#444444", "wall": "#e8e4dc", "floor": "#f2f2f2", "battery": "#555555"}


def _layout_solid(s, W: np.ndarray) -> cq.Shape:
  from humanoid_cad.hand.finger import place

  if s.kind == "box":
    hx, hy, hz = s.size
    sol = cq.Solid.makeBox(2 * hx, 2 * hy, 2 * hz, cq.Vector(-hx, -hy, -hz))
  else:
    r, ln = s.size
    sol = cq.Solid.makeCylinder(r, ln, cq.Vector(0, 0, -ln / 2), cq.Vector(0, 0, 1))
  return place(sol, W)


def legs_r(q_l: dict[str, float], q_r: dict[str, float]) -> dict[str, cq.Shape]:
  """The layout's legs (slabs + motor cans) posed (R): left with q_l, right with q_r (left-leg signs, mirrored)."""
  from humanoid_cad.leg import layout as LY

  out = {}
  for side, q in ((1, q_l), (-1, q_r)):
    T = LY.pose(LEG, q)
    for b, shapes in LY.bodies(LEG).items():
      if b == "pelvis":
        continue
      for i, s in enumerate(shapes):
        sol = _layout_solid(s, T[b] @ s.T)
        out[f"{'motor' if s.motor else 'leg'} {side:+d} {b} {i}"] = sol if side > 0 else sol.mirror("XZ")
  return out


def robot_r(q_l, q_r, lift: float = 0.0) -> dict[str, cq.Shape]:
  """The pelvis, its battery, P10 and the pins, and the legs (R), raised by `lift`."""
  bx, by, bz = pelvis.BATT
  out = {"pelvis P1": pelvis.p1_l(), "pelvis P1R": pelvis.p1_r(), "pelvis P3": pelvis.p3(),
         "battery": _box(*pelvis.BATT_X, -by / 2, by / 2, pelvis.TOP + pelvis.DECK_T, pelvis.TOP + pelvis.DECK_T + bz),
         "P10": bracket()}
  for sy in (1, -1):
    out[f"pins sleeve {sy}"] = sleeve() if sy > 0 else sleeve().mirror("XZ")
    for k, s in pin_hardware(sy).items():
      out[f"pins {k} {sy}"] = s
  out.update(legs_r(q_l, q_r))
  return {k: s.translate(cq.Vector(0, 0, lift)) for k, s in out.items()}


def _colour(k: str) -> str:
  if k in ("wall", "floor"):
    return COLOURS[k]
  first = k.split()[0]
  if first in ("upright", "rail", "crossbar", "rear"):
    return COLOURS["extrusion"]
  if first.startswith("gusset") or first == "corner":
    return COLOURS["bracket"]
  return COLOURS.get({"wall": "plate"}.get(first, first), "#9a9a9a")


def render(out_png) -> None:
  """B_dock_views.png: on the wall, docked and powered off; the free stand, walking in the air; the cradle and the
  robot's pins close up, backing in."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad.leg import overview as ov

  qd = docked_q()
  walk_l = {"hip_yaw": 0.0, "hip_roll": 0.0, "hip_pitch": -25.0, "knee": 45.0, "ankle_pitch": -15.0, "ankle_roll": 0.0}
  walk_r = {"hip_yaw": 0.0, "hip_roll": 0.0, "hip_pitch": 12.0, "knee": 10.0, "ankle_pitch": -5.0, "ankle_roll": 0.0}
  fz = floor_z("dock")
  wall = {"wall": _box(X_WALL - 30, X_WALL, -420, 420, fz, fz + 1000), "floor": _box(X_WALL - 30, 260, -420, 420, fz - 15, fz)}
  a = {**robot_r(qd, qd), **dock_r("wall", "dock"), **wall}
  fa = floor_z("air")
  b = {**robot_r(walk_l, walk_r), **dock_r("stand", "air", drawn=True), "keeper +": keeper(1), "keeper -": keeper(-1),
       "floor": _box(RAIL_X[0] - 20, RAIL_X[1] + 20, -420, 420, fa - 15, fa)}
  near = {k: v for k, v in robot_r(qd, qd, lift=dims()["drop"]).items() if k.split()[0] in ("P10", "pins")}
  c = {**near, **arm_r(), "keeper +": keeper(1).translate(cq.Vector(0, 60, 0))}
  views = [(a, ov.view_dir(20, -50), 2.2, f"On the wall, docked and powered off (its feet on the floor, H {h_seat():.0f} up)"),
           (b, ov.view_dir(20, -50), 2.2, f"Free-standing, walking in the air: the arm {AIR_UP:.0f} mm higher, keeper pins in"),
           (c, ov.view_dir(28, 140), 0.45, f"Backing in: the pins pass the windows, then down {dims()['drop']:.1f} mm "
            "into the slots (a keeper pin shown pulled out)")]
  fig, axes = plt.subplots(1, 3, figsize=(30, 11), gridspec_kw=dict(wspace=0.03))
  fig.suptitle("The dock: P10 on the pelvis's back carries two M8 pins; the cradle B1 on the arm B3 holds them. Wall "
               "plate B4, or a free stand of pre-cut 2040 extrusion. Green = printed dock parts, blue = P10 (on the "
               "robot), grey = bought.", fontsize=16)
  for ax, (parts, dv, px, title) in zip(axes.flat, views):
    cols = {k: _colour(k) for k in parts}
    rgb, idn, keys, ext, _ = ov.raster(parts, cols, dv, px, shaded=True, tol=0.8)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)
    right, up, _ = ov._basis(np.asarray(dv, float))
    labels = {"P10": "P10", "cradle": "B1 cradle", "arm": "B3 arm", "wall plate": "B4 wall plate", "upright +1": "2040",
              "keeper +": "B2"}
    for k, lab in labels.items():
      if k in parts:
        cc = parts[k].Center()
        u, w_ = float(np.dot([cc.x, cc.y, cc.z], right)), float(np.dot([cc.x, cc.y, cc.z], up))
        ax.annotate(lab, (u, w_), fontsize=12, ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#333333", alpha=0.85))
  fig.savefig(out_png, dpi=65, bbox_inches="tight")
  plt.close(fig)


def render_free_stand(out_png) -> None:
  """B_dock_free_stand.png: the free stand as it's built (the extrusion with its slots, the printed gussets and corner
  brackets), from the front and from behind, and with the robot docked in it."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad.leg import overview as ov

  fz = floor_z("dock")
  stand = dock_r("stand", "dock", drawn=True)
  floor = {"floor": _box(RAIL_X[0] - 60, RAIL_X[1] + 60, -380, 380, fz - 15, fz)}
  qd = docked_q()
  docked = {**robot_r(qd, qd), **stand, **floor}
  n_up, n_cb = 2 * 2, 3
  views = [({**stand, **floor}, ov.view_dir(22, -40), 1.3, "From the front (the robot backs in between the rails)"),
           ({**stand, **floor}, ov.view_dir(22, 140), 1.3, "From behind: the rear bar, the corner brackets"),
           (docked, ov.view_dir(18, -60), 1.8, f"Docked: the robot on the pins, its feet on the floor (hips {h_seat():.0f} up)")]
  labels = [("upright", f"upright: 2040 x {UP_Z[1] - UP_Z[0]:.0f}", (-60, 40)),
            ("rail", f"floor rail: 2040 x {RAIL_X[1] - RAIL_X[0]:.0f}", (40, -40)),
            ("crossbar 1", f"crossbar: 2040 x {2 * UP_Y[0]:.0f}", (90, 50)),
            ("crossbar 0", f"crossbar: 2040 x {2 * UP_Y[0]:.0f}", (40, -75)),
            ("rear bar", f"rear bar: 2040 x {2 * UP_Y[0]:.0f}", (-40, -45)),
            ("gusset", "B5 gusset (printed)", (60, 45)), ("corner", "B6 corner bracket (printed)", (-90, 45)),
            ("arm", "B3 arm (printed)", (70, 50)), ("cradle", "B1 cradle (printed)", (120, 0))]
  fig, axes = plt.subplots(1, 3, figsize=(30, 12), gridspec_kw=dict(wspace=0.04))
  fig.suptitle(f"The free stand: 2040 V-slot aluminium, bought pre-cut: {n_up} x {UP_Z[1] - UP_Z[0]:.0f} mm (2 uprights, "
               f"2 floor rails), {n_cb} x {2 * UP_Y[0]:.0f} mm (2 crossbars, the rear bar). Printed (green): gussets B5 "
               "(4), corner brackets B6 (10), the arm B3, the cradle B1. M5 screws into drop-in T-nuts in the slots.",
               fontsize=15)
  for ax, (parts, dv, px, title) in zip(axes.flat, views):
    cols = {k: _colour(k) for k in parts}
    rgb, idn, keys, ext, _ = ov.raster(parts, cols, dv, px, shaded=True, tol=0.6)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=15)
    right, up, d = ov._basis(np.asarray(dv, float))
    shown = set(keys[i] for i in np.unique(idn) if i >= 0)
    for prefix, lab, off in labels:
      cands = [k for k in parts if (k == prefix or k.startswith(prefix + " ")) and k in shown]
      if not cands:
        continue
      k = max(cands, key=lambda k: float(np.dot(np.array(parts[k].Center().toTuple()), d)))  # the one nearest us
      c = np.array(parts[k].Center().toTuple())
      ax.annotate(lab, (float(c @ right), float(c @ up)), xytext=off, textcoords="offset points", fontsize=12,
                  ha="center", va="center", arrowprops=dict(arrowstyle="-", color="#333333", lw=1.0),
                  bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#333333", alpha=0.9))
  fig.savefig(out_png, dpi=70, bbox_inches="tight")
  plt.close(fig)


if __name__ == "__main__":  # the check alone; the parts are built by `./cad/run build dock`
  problems, lines = report()
  print("\n".join(lines))
  print("dock:", "OK" if not problems else "FAIL: " + "; ".join(problems))
