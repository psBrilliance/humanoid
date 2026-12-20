"""The rover's printed chassis (rover/DESIGN.md, phase R4): three stacked round decks, 260 mm across, PETG.

  V1 drive deck    14 mm off the floor. Both gear motors lie on it (a face plate and a cradle built in), the wheels
                   turn in wells inside the round outline, the two BTS7960 drivers sit on a built-in shelf over the
                   motors, the speaker (an Anker Soundcore 2 bar, grille forward) stands across the front, inside the
                   outline and strapped down, the battery
                   bay is behind the motors and the 1" ball caster at the back. The deck's underside IS the caster's
                   mounting height (its ball reaches 14.0 below its flange), so the caster needs no riser. Four
                   pillars carry V2; a trough between the motors takes their cables.
  V2 compute deck  the Jetson in its case on top (ports to the rear), the Arduino Mega hanging underneath, upside
                   down over the battery, the Yahboom USB IMU under its middle (over the axle midpoint, the point
                   the rover turns about), slots for the cables and a hole for the STOP button (A0). Its height is
                   set by the drivers on their shelf.
  V3 lidar mast    the RPLIDAR C1 above everything (a clear 360 deg view at about 205 mm), a little forward of
                   the middle, and behind it the reSpeaker XVF3800 mic array in a shallow cup (its top 20 mm under
                   the laser); four legs stand around the Jetson case, 18 mm of air over the case's fan. A tab under
                   its front bar, angled 15 deg, carries V4.
  V4 camera bracket the stereo camera pitched 15 deg down, in front of the Jetson: the board on 4 standoffs (2 M2
                   self-tapping screws through its top holes, 2 pins in its bottom holes, which the lenses cover).

The robot is round with the wheels on a diameter, so it turns in place inside its own outline (the simplest shape
for the navigation stack). If it nods forward on a hard stop, the front rim (14 mm up) is the skid; the 4-pack's
second ball can go there later.

Frame (mm): origin on the floor under the midpoint between the wheels, x forward, y left, z up. robot.toml's
base_link is the same point at axle height (AXIS_Z), so its sensor poses are these numbers minus AXIS_Z, in metres.

Numbers of bought parts that aren't measured yet come from measured.py (`rover.*`): the build report lists them and
the decks follow when they're filled in. Published drawings are constants here: Slamtec's C1 datasheet (fig. 4-1),
the XiKe 1" ball transfer drawing, Arduino's Mega 2560 hole pattern, and the Jetson case's STEP (jetson_case.py).
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import cadquery as cq

from humanoid_cad.features import disc, to_print
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, COUNTERBORE, INSERT_HOLE

MATERIAL = "PETG"
R_DECK = 130.0  # both decks: 260 across (the bed is 290)

# --- XiKe 1" ball transfer (its drawing): flange 72 long x 3, 2 x 5.5 holes 56 apart, cup 38 x 15 deep above the
# flange, the ball 11 below it. So the ball touches the floor 14.0 below the flange's top (mounting) face.
CASTER_FLANGE_L, CASTER_FLANGE_W, CASTER_FLANGE_T = 72.0, 40.0, 3.0  # width not on the drawing (stand-in only)
CASTER_HOLES, CASTER_CUP_D, CASTER_CUP_H, CASTER_BALL_D = 56.0, 38.0, 15.0, 25.4
CASTER_DROP = 14.0  # mounting face to floor
X_CASTER = -100.0
Z_UNDER = CASTER_DROP  # V1's underside sits on the caster's flange: the caster needs no riser

# --- Slamtec RPLIDAR C1 (datasheet v1.1, fig. 4-1): base 55.6 square x 23.1, 41.3 overall, 4 x M2.5 on a 43
# square (screws no deeper than 4 mm into it), the laser 29.8 above its base, the cable out of the back.
LIDAR_BASE, LIDAR_BASE_H, LIDAR_H, LIDAR_HOLES, LIDAR_LASER = 55.6, 23.1, 41.3, 43.0, 29.8
LIDAR_DOME_D = 50.0  # read off the drawing (stand-in only)

# --- Arduino Mega 2560 (Arduino's board file, in mils from the corner by the USB jack): 101.6 x 53.34.
MEGA_L, MEGA_W, MEGA_T = 101.6, 53.34, 1.6
MEGA_HOLES_MIL = ((550, 100), (600, 2000), (2600, 300), (2600, 1400), (3550, 2000), (3800, 100))
MEGA_SCREWED = (0, 1, 4, 5)  # the 4 corner holes get screws; the middle 2 standoffs only hold the board up
MEGA_STANDOFF = 6.0  # its solder side to V2's underside

# --- the Jetson case (jetson_case.py, measured from its STEP): x -59.5..59.5, y -45.3..68.3, z -35.4..37.9, the
# ports on its -y side, the fan opening in the roof at (0, 15). On the rover its ports face the rear.
CASE_X, CASE_Y, CASE_Z = (-59.5, 59.5), (-45.3, 68.3), (-35.4, 37.9)
CASE_SCREWS = ((55.6, -36.0), (55.6, 59.0), (-55.6, -36.0), (-55.6, 59.0))
CASE_SPLIT = -2.4  # its two halves meet here
CASE_FAN = (0.0, 15.0)
FAN_GAP = 18.0  # air over the case's fan opening, under V3

# --- the layout's own sizes
CENTRE_GAP = 38.8  # between the two encoder boards: the plugs (about 3.5 each) and the cables' bends. The motors came
# 7.4 shorter than the listing: the gap took it up (was 24), so the gearbox faces stay 156 apart as on the first V1
PLATE_T, PLATE_W, PLATE_ABOVE = 4.0, 34.0, 14.0  # motor face plate: thickness, width, top above the axle
CRADLE_W, CRADLE_LEN = 34.0, 48.0  # cradle under the gearbox + motor can (the encoder end stays free)
WELL_CLEAR = 3.0
PILLAR_XY = ((55.0, 96.0), (55.0, -96.0), (-76.0, 76.0), (-76.0, -76.0))  # the front two stand clear of the speaker
PILLAR_D = 14.0
DRIVER_XY = ((0.0, 45.0), (0.0, -45.0))  # BTS7960 centres (left, right): on a shelf over each motor
DRIVER_OVER_MOTOR = 2.0  # the boards' undersides over the motors' tops
SHELF_POST, SHELF_RAIL = 7.0, 3.0  # the shelf: a post at each board hole, a rail joining each pair along y
BATTERY = (-66.0, -32.0, -53.0, 53.0, 25.0)  # bay x0, x1, y0, y1, height: a 3S 2200 LiPo-sized brick (not chosen)
STRAP_X, STRAP_Y, STRAP_SLOT = (-28.5, -69.5), (30.0, -30.0), (3.0, 22.0)
T2 = 5.0  # V2 thickness
T3 = 5.0  # V3 thickness
LEG_D = 14.0
LEG_CLEAR = 9.0  # V3's legs stand this far out from the case's sides (centre)
ARM_W = 18.0
STOP_XY, STOP_D = (-60.0, -90.0), 16.2  # a 16 mm panel push button
USB_SLOT = (-50.0, -28.0, -80.0, -62.0)  # x0, x1, y0, y1: the Mega's USB cable up to the Jetson
POWER_SLOT = (-100.0, -82.0, -22.0, 22.0)  # the Jetson's power lead up from the battery
LIDAR_X = 35.0  # the lidar sits forward of the middle, the mic array behind it
MIC_X, MIC_WALL, MIC_CUP, MIC_NOTCH = -62.0, 2.4, 5.0, 50.0  # cup: wall, wall height, the opening for its ports (rear)
VIEW_MARGIN = 10.0  # nothing but the lidar comes within this of its laser plane
# Stereo camera (vision/README.md: lenses 60 apart). Its own frame: u along the lenses' axis (forward), y to the
# left, v up the board; origin at the middle of the board's front face. The board is 1.6 thick.
CAM_PITCH, CAM_X, CAM_BASELINE, CAM_LENS_D, CAM_PCB = 15.0, 75.0, 60.0, 17.0, 1.6
CAM_STANDOFF, V4_T, V4_W, V4_V = 3.0, 4.0, 86.0, (-12.0, 30.0)  # V4: standoffs, plate thickness, width, v range
# The IMU hangs under V2 on 4 standoffs, components up (facing V2), between the two drivers, its USB-C to the front
# (clear of the drivers). 8 mm of standoff leaves room for the USB-C plug between the board and V2.
IMU_STANDOFF, IMU_PCB = 8.0, 1.6
# The speaker (Anker Soundcore 2, its own battery, charged over USB, fed by a 3.5 mm cable from the mic array's headphone
# jack) stands on V1 across the front, grille forward, between the drivers and the front edge; V2 sits just over it.
# Its ends stick out past the round outline at the front corners. A lip in front, 2 posts behind, foam tape under it.
SPEAKER_X0 = 36.0  # its back face: just clear of the wheel wells; its corners then sit inside the outline
SPEAKER_STRAP_Y, SPEAKER_STRAP_SLOT = 40.0, (3.0, 22.0)  # 2 hook-and-loop straps over it, through slots in V1
V4_SCREWS = ((22.0, 21.0), (-22.0, 21.0))  # (y, v) of V4's 2 x M3 into the tab's inserts, above the board


def layout() -> SimpleNamespace:
  """Every derived height and position, from the measured (or nominal) numbers. Not cached: each build records
  which measurements it used."""
  L = SimpleNamespace(
    wheel_d=value("rover.wheel_d"), wheel_w=value("rover.wheel_w"), wheel_offset=value("rover.wheel_offset"),
    motor_d=value("rover.motor_d"), motor_len=value("rover.motor_len"), face_holes=value("rover.motor_face_holes"),
    boss_d=value("rover.motor_boss_d"), bts_board=value("rover.bts7960_board"),
    bts_holes=value("rover.bts7960_holes"), bts_h=value("rover.bts7960_height"))
  L.axis_z = L.wheel_d / 2
  L.deck1_top = L.axis_z - L.motor_d / 2  # the motors rest on the deck
  L.t1 = L.deck1_top - Z_UNDER
  L.y_face = CENTRE_GAP / 2 + L.motor_len  # gearbox face = inner side of the face plate
  L.track = 2 * (L.y_face + L.wheel_offset)
  L.well_x = L.axis_z + WELL_CLEAR
  L.well_y0, L.well_y1 = L.y_face + PLATE_T, L.track / 2 + L.wheel_w / 2 + WELL_CLEAR
  L.spk_l, L.spk_d, L.spk_h = value("rover.speaker_l"), value("rover.speaker_d"), value("rover.speaker_h")
  L.drv_z = L.axis_z + L.motor_d / 2 + DRIVER_OVER_MOTOR  # the drivers' boards (underside), on their shelf
  L.z2_under = max(L.drv_z + L.bts_h + 6.0,  # 6 mm over the drivers' heatsinks
                   L.deck1_top + BATTERY[4] + 6.0 + MEGA_STANDOFF + MEGA_T + 11.0,  # the Mega's jacks over the battery
                   L.deck1_top + L.spk_h + 1.5)  # the speaker between the decks
  L.z2_top = L.z2_under + T2
  L.case_dz = L.z2_top - CASE_Z[0]  # case frame -> rover frame (z)
  L.case_dx = -(CASE_Y[0] + CASE_Y[1]) / 2  # case centred on the axle line
  L.case_top = L.z2_top + CASE_Z[1] - CASE_Z[0]
  L.z3_under = L.case_top + FAN_GAP
  L.z3_top = L.z3_under + T3
  L.laser_z = L.z3_top + LIDAR_LASER
  half_x, half_y = (CASE_Y[1] - CASE_Y[0]) / 2, (CASE_X[1] - CASE_X[0]) / 2  # case footprint on the rover
  L.case_half = (half_x, half_y)
  L.leg_xy = tuple((sx * (half_x + LEG_CLEAR), sy * (half_y + LEG_CLEAR)) for sx in (1, -1) for sy in (1, -1))
  # Jetson case screws: M3 x 16 from under V2 into the inserts in the case's underside, the heads 2 mm up in a
  # counterbore (V2 was printed for M3 x 40 through the old case, 2026-12-14: the same holes).
  L.case_screw_cb = 2.0
  L.cam_w, L.cam_h, L.cam_depth = value("rover.camera_w"), value("rover.camera_h"), value("rover.camera_depth")
  L.cam_hx, L.cam_hy, L.cam_hole_d = value("rover.camera_holes_x"), value("rover.camera_holes_y"), value("rover.camera_hole_d")
  L.mic_d, L.mic_h = value("rover.mic_d"), value("rover.mic_h")
  L.imu_l, L.imu_w = value("rover.imu_l"), value("rover.imu_w")  # on the rover: imu_l along x, imu_w along y
  L.imu_holes = [(sx * value("rover.imu_holes_l") / 2, sy * value("rover.imu_holes_w") / 2) for sx in (1, -1) for sy in (1, -1)]
  L.imu_top = L.z2_under - IMU_STANDOFF  # the board's component side
  # the camera frame: V4's back face (u = -back) meets the tab; its top back corner sits 1 mm under V3
  p = math.radians(CAM_PITCH)
  L.cam_back = CAM_PCB + CAM_STANDOFF + V4_T
  L.cam_o = (CAM_X, 0.0, L.z3_under - 1.0 - (L.cam_back * math.sin(p) + V4_V[1] * math.cos(p)))
  return L


def cam_to_rover(L, shape: cq.Shape) -> cq.Shape:
  """A shape drawn in the camera's frame (u, y, v as x, y, z), put where it sits on the rover."""
  return shape.rotate(cq.Vector(), cq.Vector(0, 1, 0), CAM_PITCH).translate(cq.Vector(*L.cam_o))


def cam_point(L, u: float, y: float, v: float) -> tuple[float, float, float]:
  p = math.radians(CAM_PITCH)
  ox, oy, oz = L.cam_o
  return (ox + u * math.cos(p) + v * math.sin(p), oy + y, oz - u * math.sin(p) + v * math.cos(p))


def case_to_rover(L, x: float, y: float) -> tuple[float, float]:
  """A point of the Jetson case (its own frame) on the rover: turned -90 deg about z (its ports to the rear)."""
  return (y + L.case_dx, -x)


def mega_xy(bx: float, by: float) -> tuple[float, float]:
  """A point of the Mega (board frame, mm from the USB corner) on the rover. The board hangs under V2 component side
  down, its USB end on the right (-y), its USB jack toward the front."""
  return (-77.34 + by, bx - 50.8)


def _box(x0, x1, y0, y1, z0, z1) -> cq.Solid:
  return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def _ycyl(d, y0, y1, x=0.0, z=0.0) -> cq.Solid:
  lo, hi = min(y0, y1), max(y0, y1)
  return cq.Solid.makeCylinder(d / 2, hi - lo, cq.Vector(x, lo, z), cq.Vector(0, 1, 0))


def _xcyl(d, x0, x1, y=0.0, z=0.0) -> cq.Solid:
  lo, hi = min(x0, x1), max(x0, x1)
  return cq.Solid.makeCylinder(d / 2, hi - lo, cq.Vector(lo, y, z), cq.Vector(1, 0, 0))


def _union(first: cq.Shape, *rest: cq.Shape) -> cq.Shape:
  return first.fuse(*rest).clean() if rest else first


def _cut(body: cq.Shape, *tools: cq.Shape) -> cq.Shape:
  return body.cut(*tools).clean() if tools else body


def _round_plate(z0: float, z1: float, chamfer_bottom: float = 0.0, chamfer_top: float = 0.0) -> cq.Shape:
  wp = cq.Workplane().workplane(offset=z0).circle(R_DECK).extrude(z1 - z0)
  if chamfer_bottom:
    wp = wp.faces("<Z").edges().chamfer(chamfer_bottom)
  if chamfer_top:
    wp = wp.faces(">Z").edges().chamfer(chamfer_top)
  return wp.val()


# ----------------------------------------------------------------------------------------------- V1 drive deck

def drive_deck(L) -> cq.Shape:
  """V1 where it sits on the rover."""
  body = _round_plate(Z_UNDER, L.deck1_top, chamfer_bottom=1.5)
  adds, cuts = [], []
  for s in (1, -1):  # left motor (+y), right motor (-y)
    yf = s * L.y_face
    adds.append(_box(-PLATE_W / 2, PLATE_W / 2, *sorted((yf, yf + s * PLATE_T)), L.deck1_top - 0.01, L.axis_z + PLATE_ABOVE))
    adds.append(_box(-CRADLE_W / 2, CRADLE_W / 2, *sorted((yf, yf - s * CRADLE_LEN)), L.deck1_top - 0.01, L.axis_z))
    cuts.append(_ycyl(L.motor_d + 0.6, yf - s * (CRADLE_LEN + 1), yf, z=L.axis_z))  # the cradle's bore
    cuts.append(_ycyl(L.boss_d + 0.6, yf - s, yf + s * (PLATE_T + 1), z=L.axis_z))  # boss + shaft through the plate
    for hx in (L.face_holes / 2, -L.face_holes / 2):
      cuts.append(_ycyl(CLEAR["M3"], yf - s, yf + s * (PLATE_T + 1), x=hx, z=L.axis_z))
    cuts.append(_box(-L.well_x, L.well_x, *sorted((s * L.well_y0, s * L.well_y1)), Z_UNDER - 1, L.deck1_top + 1))
  top = L.z2_under
  for x, y in PILLAR_XY:  # pillars up to V2, a flared foot, an M3 insert at the top
    adds.append(disc(PILLAR_D, L.deck1_top - 0.01, top, x, y))
    adds.append(cq.Solid.makeCone(12.0, PILLAR_D / 2, 5.0, cq.Vector(x, y, L.deck1_top - 0.01)))
    cuts.append(disc(INSERT_HOLE["M3"], top - 7.0, top + 1, x, y))
  ring_top = Z_UNDER + CASTER_CUP_H + 1.0  # caster: a ring round its cup, M5 insert bosses for its flange
  adds.append(disc(48.0, L.deck1_top - 0.01, ring_top, X_CASTER, 0.0))
  cuts.append(disc(CASTER_CUP_D + 0.6, Z_UNDER - 1, ring_top + 1, X_CASTER, 0.0))
  for sy in (1, -1):
    adds.append(disc(13.0, L.deck1_top - 0.01, ring_top, X_CASTER, sy * CASTER_HOLES / 2))
    cuts.append(disc(INSERT_HOLE["M5"], Z_UNDER - 1, Z_UNDER + 13.0, X_CASTER, sy * CASTER_HOLES / 2))
  for cx, cy in DRIVER_XY:  # the drivers' shelf: a post at each board hole (M3 insert on top), rails joining them
    h = L.bts_holes / 2
    for dx in (h, -h):
      adds.append(_box(cx + dx - SHELF_RAIL / 2, cx + dx + SHELF_RAIL / 2, cy - h, cy + h, L.deck1_top - 0.01, L.drv_z - 4.0))
      for dy in (h, -h):
        adds.append(disc(SHELF_POST, L.deck1_top - 0.01, L.drv_z, cx + dx, cy + dy))
        adds.append(cq.Solid.makeCone(SHELF_POST / 2 + 2.0, SHELF_POST / 2, 4.0, cq.Vector(cx + dx, cy + dy, L.deck1_top - 0.01)))
        cuts.append(disc(INSERT_HOLE["M3"], L.drv_z - 7.0, L.drv_z + 1, cx + dx, cy + dy))
  x1 = SPEAKER_X0 + L.spk_d  # the speaker: a lip in front of it, 2 posts behind its ends, 2 straps over it
  adds.append(_box(x1 + 0.3, x1 + 3.3, -25.0, 25.0, L.deck1_top - 0.01, L.deck1_top + 5.0))
  for sy in (1, -1):
    adds.append(_box(SPEAKER_X0 - 4.0, SPEAKER_X0 - 0.3, *sorted((sy * 58.0, sy * 76.0)), L.deck1_top - 0.01, L.deck1_top + 10.0))
    for sx in (SPEAKER_X0 - 3.5, x1 + 3.5):
      cuts.append(_box(sx - SPEAKER_STRAP_SLOT[0] / 2, sx + SPEAKER_STRAP_SLOT[0] / 2,
                       sy * SPEAKER_STRAP_Y - SPEAKER_STRAP_SLOT[1] / 2, sy * SPEAKER_STRAP_Y + SPEAKER_STRAP_SLOT[1] / 2,
                       Z_UNDER - 1, L.deck1_top + 1))
  for wy in (8.0, -8.0):  # cable trough between the motors' back ends (front-to-back, open top and ends)
    adds.append(_box(-20.0, 20.0, wy - 0.8, wy + 0.8, L.deck1_top - 0.01, L.deck1_top + 6.0))
  for sx in STRAP_X:  # battery strap slots (a 20 mm hook-and-loop strap, twice)
    for sy in STRAP_Y:
      cuts.append(_box(sx - STRAP_SLOT[0] / 2, sx + STRAP_SLOT[0] / 2, sy - STRAP_SLOT[1] / 2, sy + STRAP_SLOT[1] / 2,
                       Z_UNDER - 1, L.deck1_top + 1))
  return _cut(_union(body, *adds), *cuts)


# --------------------------------------------------------------------------------------------- V2 compute deck

def compute_deck(L) -> cq.Shape:
  """V2 where it sits on the rover."""
  body = _round_plate(L.z2_under, L.z2_top, chamfer_top=0.4)  # the top prints on the bed
  adds, cuts = [], []
  board = L.z2_under - MEGA_STANDOFF
  for i, (mx, my) in enumerate(MEGA_HOLES_MIL):
    x, y = mega_xy(mx * 0.0254, my * 0.0254)
    adds.append(disc(7.0, board, L.z2_under + 0.01, x, y))
    if i in MEGA_SCREWED:
      cuts.append(disc(INSERT_HOLE["M3"], board - 1, board + 6.5, x, y))
  for cx, cy in CASE_SCREWS:  # Jetson case: M3 x 16 up from below, the head in a counterbore
    x, y = case_to_rover(L, cx, cy)
    cuts.append(disc(CLEAR["M3"], L.z2_under - 1, L.z2_top + 1, x, y))
    cuts.append(disc(COUNTERBORE["M3"], L.z2_under - 1, L.z2_under + L.case_screw_cb, x, y))
  for x, y in PILLAR_XY + L.leg_xy:  # onto V1's pillars (heads on top); V3's legs (heads underneath)
    cuts.append(disc(CLEAR["M3"], L.z2_under - 1, L.z2_top + 1, x, y))
  for x, y in L.imu_holes:  # IMU standoffs, M2.5 inserts from below
    adds.append(disc(6.0, L.imu_top, L.z2_under + 0.01, x, y))
    cuts.append(disc(INSERT_HOLE["M2.5"], L.imu_top - 1, L.imu_top + 5.0, x, y))
  cuts.append(_box(*USB_SLOT, L.z2_under - 1, L.z2_top + 1))
  cuts.append(_box(*POWER_SLOT, L.z2_under - 1, L.z2_top + 1))
  cuts.append(disc(STOP_D, L.z2_under - 1, L.z2_top + 1, *STOP_XY))
  return _cut(_union(body, *adds), *cuts)


# ----------------------------------------------------------------------------------------------- V3 lidar mast

def lidar_mast(L) -> cq.Shape:
  """V3 where it sits on the rover."""
  z0, z1 = L.z3_under, L.z3_top
  cup_r = L.mic_d / 2 + 0.4 + MIC_WALL
  adds = [_box(LIDAR_X - 35.0, LIDAR_X + 35.0, -35.0, 35.0, z0, z1),  # the lidar's pad
          disc(2 * cup_r, z0, z1, MIC_X, 0.0),  # the mic array's floor
          _box(MIC_X, LIDAR_X, -20.0, 20.0, z0, z1)]  # spine between them
  for x, y in L.leg_xy:
    ang = math.degrees(math.atan2(y, x))
    adds.append(_box(0.0, math.hypot(x, y), -ARM_W / 2, ARM_W / 2, z0, z1).rotate(cq.Vector(), cq.Vector(0, 0, 1), ang))
    adds.append(disc(22.0, z0, z1, x, y))
    adds.append(disc(LEG_D, L.z2_top, z0 + 0.01, x, y))
    adds.append(cq.Solid.makeCone(LEG_D / 2, 11.0, 6.0, cq.Vector(x, y, z0 - 6.0)))
  lx, ly = L.leg_xy[0]
  for sx in (1, -1):  # crossbars between the front legs and between the rear legs
    adds.append(_box(sx * lx - ARM_W / 2, sx * lx + ARM_W / 2, -ly, ly, z0, z1))
  # the mic array's cup wall, open at the back for its USB-C and 3.5 mm plugs
  wall = _cut(disc(2 * cup_r, z1 - 0.01, z1 + MIC_CUP, MIC_X, 0.0), disc(2 * cup_r - 2 * MIC_WALL, z1 - 1, z1 + MIC_CUP + 1, MIC_X, 0.0),
              _box(MIC_X - cup_r - 1, MIC_X - cup_r * 0.5, -MIC_NOTCH / 2, MIC_NOTCH / 2, z1 - 1, z1 + MIC_CUP + 1))
  adds.append(wall)
  # V4's tab: a block under the front bar whose front face is V4's back face (pitched with the camera)
  tab = cam_to_rover(L, _box(-L.cam_back - 30.0, -L.cam_back, -32.0, 32.0, 15.0, 45.0))
  adds.append(tab.intersect(_box(lx - ARM_W / 2 + 1.0, 200.0, -100.0, 100.0, 0.0, z0 + 0.5)))
  cuts = []
  for sx in (1, -1):
    for sy in (1, -1):
      x, y = LIDAR_X + sx * LIDAR_HOLES / 2, sy * LIDAR_HOLES / 2  # M2.5 x 6 up into the lidar: 3.5 mm in (4 at most)
      cuts.append(disc(CLEAR["M2.5"], z0 - 1, z1 + 1, x, y))
      cuts.append(disc(COUNTERBORE["M2.5"], z0 - 1, z0 + 2.5, x, y))
  for x, y in L.leg_xy:
    cuts.append(disc(INSERT_HOLE["M3"], L.z2_top - 1, L.z2_top + 7.0, x, y))
  for y, v in V4_SCREWS:  # M3 inserts in the tab's face for V4
    cuts.append(cam_to_rover(L, _xcyl(INSERT_HOLE["M3"], -L.cam_back - 7.0, -L.cam_back + 0.5, y, v)))
  return _cut(_union(*adds), *cuts)


# ---------------------------------------------------------------------------------------------- V4 camera bracket

def camera_bracket_local(L) -> cq.Shape:
  """V4 in the camera's frame: a plate behind the board, 4 standoffs at the board's corner holes; the top two take
  M2 self-tapping screws from the front, the bottom two have pins (the lenses cover those holes from the front)."""
  hy, hv = L.cam_hx / 2, L.cam_hy / 2
  back, front = -L.cam_back, -L.cam_back + V4_T
  adds = [_box(back, front, -V4_W / 2, V4_W / 2, *V4_V)]
  cuts = []
  for sy in (1, -1):
    for sv in (1, -1):
      adds.append(_xcyl(4.5, front - 0.01, -CAM_PCB, sy * hy, sv * hv))
      if sv > 0:
        cuts.append(_xcyl(1.6, back - 1, -CAM_PCB + 1, sy * hy, sv * hv))  # M2 self-tapping pilot
      else:
        adds.append(_xcyl(L.cam_hole_d - 0.3, -CAM_PCB - 0.01, -0.3, sy * hy, sv * hv))  # locating pin
  for y, v in V4_SCREWS:
    cuts.append(_xcyl(CLEAR["M3"], back - 1, front + 1, y, v))
  return _cut(_union(*adds), *cuts)


# ------------------------------------------------------------------------------------------------- stand-ins

def standins(L) -> dict[str, cq.Shape]:
  """The bought parts where they sit (for the clash check and the pictures). Simple blocks except the Jetson case,
  which is its real STEP."""
  out: dict[str, cq.Shape] = {}
  for s, side in ((1, "left"), (-1, "right")):
    yf = s * L.y_face
    out[f"{side} motor"] = _union(_ycyl(L.motor_d, yf - s * L.motor_len, yf, z=L.axis_z),
                                  _ycyl(L.boss_d, yf, yf + s * 2.5, z=L.axis_z),
                                  _ycyl(4.0, yf, yf + s * 12.1, z=L.axis_z))
    wy = s * L.track / 2
    out[f"{side} wheel"] = _cut(_union(_ycyl(L.wheel_d, wy - L.wheel_w / 2, wy + L.wheel_w / 2, z=L.axis_z),
                                       _ycyl(10.0, yf + s * (PLATE_T + 0.5), wy, z=L.axis_z)),  # + the coupling
                                _ycyl(4.2, yf, yf + s * 13.0, z=L.axis_z))  # bored for the shaft
  flange = (cq.Workplane().workplane(offset=Z_UNDER - CASTER_FLANGE_T).center(X_CASTER, 0)
            .slot2D(CASTER_FLANGE_L, CASTER_FLANGE_W, 90).extrude(CASTER_FLANGE_T).val())
  out["caster"] = _union(flange, disc(CASTER_CUP_D, Z_UNDER, Z_UNDER + CASTER_CUP_H, X_CASTER, 0.0),
                         cq.Solid.makeSphere(CASTER_BALL_D / 2, cq.Vector(X_CASTER, 0, CASTER_BALL_D / 2),
                                             angleDegrees1=-90))  # a whole ball (the default is the top half)
  for (cx, cy), side in zip(DRIVER_XY, ("left", "right")):
    b, z = L.bts_board, L.drv_z
    out[f"{side} driver"] = _union(_box(cx - b / 2, cx + b / 2, cy - b / 2, cy + b / 2, z, z + 1.6),
                                   _box(cx - 20, cx + 20, cy - 20, cy + 20, z + 1.6, z + L.bts_h))
  x0, x1, y0, y1, h = BATTERY
  out["battery"] = _box(x0, x1, y0, y1, L.deck1_top, L.deck1_top + h)
  zb = L.z2_under - MEGA_STANDOFF  # the board's solder side (up)
  mega = [_box(-77.34, -24.0, -50.8, 50.8, zb - MEGA_T, zb)]
  for bx0, bx1, by0, by1, h in ((-6.4, 9.5, 31.7, 43.8, 11.0), (-1.8, 12.0, 3.3, 12.2, 11.0),  # USB, power jacks
                                (27.0, 99.0, 49.5, 52.1, 8.5), (34.0, 99.0, 1.3, 3.9, 8.5), (93.9, 99.0, 5.0, 48.0, 8.5)):
    (ax, ay), (bx, by) = mega_xy(bx0, by0), mega_xy(bx1, by1)
    mega.append(_box(min(ax, bx), max(ax, bx), min(ay, by), max(ay, by), zb - MEGA_T - h, zb - MEGA_T))
  out["Mega"] = _union(*mega)
  zi, hw, hl = L.imu_top, L.imu_w / 2, L.imu_l / 2
  out["IMU"] = _cut(_union(_box(-hl, hl, -hw, hw, zi - IMU_PCB, zi),
                           _box(-hl + 4, hl - 4, -6.0, 6.0, zi, zi + 2.0),  # its parts, facing up (between the standoffs)
                           _box(hl + 0.5, hl + 22.0, -6.2, 6.2, zi - 2.0, zi + 5.2)),  # + the USB-C plug, to the front
                    *[disc(2.8, zi - 3, zi + 3, x, y) for x, y in L.imu_holes])
  from humanoid_cad.bench import jetson_case

  for half, shape in zip(("top", "bottom"), jetson_case.halves()):
    out[f"Jetson case {half}"] = (shape.rotate(cq.Vector(), cq.Vector(0, 0, 1), -90)
                                  .translate(cq.Vector(L.case_dx, 0, L.case_dz)))
  z = L.z3_top
  b = LIDAR_BASE / 2
  out["lidar"] = _union(_box(LIDAR_X - b, LIDAR_X + b, -b, b, z, z + LIDAR_BASE_H),
                        disc(LIDAR_DOME_D, z + LIDAR_BASE_H, z + LIDAR_H, LIDAR_X, 0.0))
  out["mic array"] = disc(L.mic_d, z, z + L.mic_h, MIC_X, 0.0)
  out["speaker"] = _box(SPEAKER_X0, SPEAKER_X0 + L.spk_d, -L.spk_l / 2, L.spk_l / 2, L.deck1_top, L.deck1_top + L.spk_h)
  hy, hv = L.cam_hx / 2, L.cam_hy / 2
  board = _cut(_box(-CAM_PCB, 0.0, -L.cam_w / 2, L.cam_w / 2, -L.cam_h / 2, L.cam_h / 2),
               *[_xcyl(L.cam_hole_d, -CAM_PCB - 1, 1, sy * hy, sv * hv) for sy in (1, -1) for sv in (1, -1)])
  lenses = [_xcyl(CAM_LENS_D, 0.0, L.cam_depth - CAM_PCB, sy * CAM_BASELINE / 2, 0.0) for sy in (1, -1)]
  out["stereo camera"] = cam_to_rover(L, _union(board, *lenses, _box(0.0, 3.2, -4.5, 4.5, -1.75, 1.75)))  # + USB-C
  return out


def sensor_poses(L) -> dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]]:
  """robot.toml's sensor poses (metres, radians from base_link = the axle midpoint)."""
  lens = cam_point(L, L.cam_depth - CAM_PCB, CAM_BASELINE / 2, 0.0)  # the left lens, its front
  m = lambda v: round(v / 1000, 4)  # noqa: E731
  return {"lidar": ((m(LIDAR_X), 0.0, m(L.laser_z - L.axis_z)), (0.0, 0.0, 0.0)),
          "stereo": ((m(lens[0]), m(lens[1]), m(lens[2] - L.axis_z)), (0.0, round(math.radians(CAM_PITCH), 3), 0.0)),
          "mic_array": ((m(MIC_X), 0.0, m(L.z3_top + L.mic_h - L.axis_z)), (0.0, 0.0, 0.0)),
          # components up; its x (printed on the board, pointing away from the USB-C) points to the rear: turned 180 deg
          "imu": ((0.0, 0.0, m(L.imu_top + 1.0 - L.axis_z)), (0.0, 0.0, round(math.pi, 4)))}


# ------------------------------------------------------------------------------------------------ the parts

def placed(L) -> dict[str, cq.Shape]:
  return {"V1": drive_deck(L), "V2": compute_deck(L), "V3": lidar_mast(L), "V4": cam_to_rover(L, camera_bracket_local(L))}


FINE = {"stl_tolerance": 0.02}  # the 260 mm circles: a finer STL (see build.py)


def build() -> list[Part]:
  L = layout()
  v = placed(L)
  return [
    Part("V1_rover_drive_deck", "Rover drive deck (motors, wheels, drivers, battery, caster, pillars)", MATERIAL, 1,
         to_print(v["V1"], flip=False, material=MATERIAL),
         notes=("Prints as it sits (underside on the bed), no supports; 4 walls, 20% gyroid. Heat-set inserts: M3 in the "
                "4 pillar tops and the 8 driver standoffs, M5 (10 or 12 mm) x 2 from underneath for the caster. Screws: "
                "M3 x 8 x 4 (the gearbox faces, from the wheel side: button heads leave the coupling more room), "
                "M3 x 8 x 8 (the drivers, on the shelf posts over the motors), M5 x 10 x 2 (caster). The motors lie in the "
                "cradles, 2 face holes level. The speaker stands across the front, grille forward, between the lip and "
                "the 2 posts; 2 hook-and-loop straps (20 mm) go down through the slots behind it, under V1, up through "
                "the slots in front and over it."),
         extra=dict(FINE)),
    Part("V2_rover_compute_deck", "Rover compute deck (Jetson on top, Arduino Mega underneath)", MATERIAL, 1,
         to_print(v["V2"], flip=True, material=MATERIAL),
         notes=("Prints upside down (the Jetson's face on the bed, the Mega standoffs up), no supports; 4 walls, 20% "
                "gyroid. Inserts: M3 in the 4 corner Mega standoffs. Screws: M3 x 16 x 4 up into the inserts in the "
                "underside of the Jetson case (X1 + X2 of 2026-12-15 or later; the heads sit in counterbores), "
                "M3 x 6 x 4 (Mega, component side down, USB end to the right), M3 x 10 x 4 down into V1's pillars, "
                "M3 x 10 x 4 up into V3's legs, M2.5 x 6 x 4 up through the IMU into its 4 standoffs (M2.5 inserts; "
                "its parts face V2, its USB-C to the front, the cable looped back between the drivers to the slot "
                "at the rear right). The 16 mm hole at the rear right is for the STOP button (A0)."),
         extra=dict(FINE)),
    Part("V3_rover_lidar_mast", "Rover lidar mast (RPLIDAR C1 and the mic array on four legs over the Jetson)",
         MATERIAL, 1, to_print(v["V3"], flip=True, material=MATERIAL),
         notes=("Prints upside down (the legs and the camera tab up) WITH SUPPORTS: the mic cup's rim is what touches the bed, "
                "so the plate is 5 mm up and needs supports under it (the builder 2026-12-14 kept the rim: normal supports, "
                "on the build plate only, top Z distance ~0.25 mm so the PETG supports come off); 4 walls, 20% gyroid. Inserts: M3 in the 4 leg ends and 2 in the camera tab's angled face. Screws: M2.5 x 6 x 4 up "
                "into the lidar (its limit is 4 mm of thread; these go 3.5), its cable to the rear. The mic array sits "
                "in the cup behind it, its plugs to the rear (a few dots of double-sided tape keep it put)."),
         extra=dict(FINE)),
    Part("V4_rover_camera_bracket", "Rover stereo camera bracket (pitched 15 deg down)", MATERIAL, 1,
         to_print(camera_bracket_local(L).rotate(cq.Vector(), cq.Vector(0, 1, 0), -90), flip=False, material=MATERIAL),
         notes=("Prints on its back (the face that meets V3's tab), standoffs and pins up, no supports; 4 walls. The "
                "camera's top 2 holes take M2 x 8 self-tapping screws from the front; its bottom 2 holes go over the pins. "
                "2 x M3 x 8 into V3's tab. The camera's USB-C is on its front between the lenses: a right-angle plug "
                "keeps the cable out of the pictures.")),
  ]


# ------------------------------------------------------------------------------------------ assembly checks

ALLOWED_TOUCH = 0.5  # mm^3: coincident faces give zero-ish boolean overlaps; real clashes don't vanish


def report() -> tuple[list[str], list[str]]:
  """The whole rover: nothing overlaps, the wheels and the caster meet the floor, the lidar sees over everything.
  Returns (problems, lines)."""
  L = layout()
  problems, lines = [], []
  if not 4.0 <= L.t1 <= 9.0:
    problems.append(f"V1 would be {L.t1:.1f} mm thick (wheel and motor sizes): keep 4..9")
  if math.hypot(L.well_x, L.well_y1) > R_DECK - 6.0:
    problems.append(f"wheel well corner at {math.hypot(L.well_x, L.well_y1):.1f} mm: leaves less than 6 mm of rim")
  spk = math.hypot(SPEAKER_X0 + L.spk_d, L.spk_l / 2)
  if spk > R_DECK - 5.0:
    problems.append(f"the speaker's corners reach {spk:.0f} mm from the middle: keep them 5 mm inside the decks ({R_DECK:.0f})")
  shapes = {**placed(L), **standins(L)}
  keys = list(shapes)
  boxes = {k: shapes[k].BoundingBox() for k in keys}
  for i, a in enumerate(keys):
    for b in keys[i + 1:]:
      A, B = boxes[a], boxes[b]
      if A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin:
        continue
      vol = shapes[a].intersect(shapes[b]).Volume()
      if vol > ALLOWED_TOUCH:
        problems.append(f"{a} and {b} overlap ({vol:.0f} mm^3)")
  ball = boxes["caster"].zmin
  wheels = min(boxes["left wheel"].zmin, boxes["right wheel"].zmin)
  if abs(ball) > 0.05 or abs(wheels) > 0.05:
    problems.append(f"floor contact: caster ball at z {ball:.2f}, wheels at z {wheels:.2f} (both should be 0)")
  others = [boxes[k].zmax for k in keys if k != "lidar"]
  if max(others) > L.laser_z - VIEW_MARGIN:
    problems.append(f"something comes within {VIEW_MARGIN:.0f} mm of the lidar's laser plane ({max(others):.1f} vs {L.laser_z:.1f})")
  low = min(boxes[k].zmin for k in ("V1", "V2", "V3", "battery", "left driver", "right driver", "Mega"))
  lines += [
    f"wheels {L.wheel_d:.1f} x {L.wheel_w:.1f}, axle {L.axis_z:.2f} up; track (wheel centre to centre) {L.track:.1f} mm",
    f"V1 drive deck z {Z_UNDER:.1f}..{L.deck1_top:.2f} ({L.t1:.2f} thick: ground clearance {low:.1f}); "
    f"V2 z {L.z2_under:.1f}..{L.z2_top:.1f}; Jetson case top {L.case_top:.1f}; V3 z {L.z3_under:.1f}..{L.z3_top:.1f}",
    f"lidar laser plane z {L.laser_z:.1f} (clear all round: the highest other point is {max(others):.1f}); "
    f"overall height {L.z3_top + LIDAR_H:.1f}, {2 * R_DECK:.0f} across",
    f"caster ball at z {ball:.2f}, wheels at z {wheels:.2f}; {len(keys)} parts and bought parts checked pairwise for overlaps",
    f"speaker {L.spk_l:.0f} x {L.spk_d:.0f} x {L.spk_h:.0f} across the front of V1: its corners reach "
    f"{math.hypot(SPEAKER_X0 + L.spk_d, L.spk_l / 2):.0f} mm from the middle (the decks {R_DECK:.0f})",
  ]
  poses = sensor_poses(L)
  lines.append("robot.toml (placeholders until measured): drive.track_width_m = %.4f; " % (L.track / 1000)
               + "; ".join(f"sensors.{k} xyz = {list(xyz)} rpy = {list(rpy)}" for k, (xyz, rpy) in poses.items()))
  return problems, lines


# --------------------------------------------------------------------------------------------------- pictures

COLOURS = {"V1": "#4a7fc1", "V2": "#6fa0d8", "V3": "#93bde6", "left motor": "#6b6b6b", "right motor": "#6b6b6b",
           "left wheel": "#2b2b2b", "right wheel": "#2b2b2b", "caster": "#b0b0b0", "left driver": "#c0392b",
           "right driver": "#c0392b", "battery": "#e6b800", "Mega": "#1f8a70", "Jetson case top": "#8fb98f",
           "Jetson case bottom": "#7aa77a", "lidar": "#444444", "stereo camera": "#8e44ad", "V4": "#93bde6",
           "mic array": "#2c3e50", "speaker": "#d35400", "IMU": "#6c3483"}
LABELS = {"V1": "V1 drive deck", "V2": "V2 compute deck", "V3": "V3 lidar mast", "left motor": "motor",
          "right motor": "motor", "left wheel": "wheel", "right wheel": "wheel", "caster": '1" ball caster',
          "left driver": "BTS7960", "right driver": "BTS7960", "battery": "battery bay", "Mega": "Mega (under V2)",
          "Jetson case top": "Jetson", "lidar": "RPLIDAR C1", "stereo camera": "stereo camera", "V4": "V4 camera bracket",
          "mic array": "mic array", "speaker": "speaker", "IMU": "IMU"}


def render(out_png) -> None:
  """V_rover_assembly.png: the rover from the front-left and the left side, V1 from above and V2 from below."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  import numpy as np

  from humanoid_cad.leg import overview as ov

  L = layout()
  shapes = {**placed(L), **standins(L)}
  deck1 = {k: shapes[k] for k in ("V1", "left motor", "right motor", "left wheel", "right wheel", "caster",
                                  "left driver", "right driver", "battery", "speaker")}
  deck2 = {k: shapes[k] for k in ("V2", "Mega", "IMU")}
  views = [(shapes, ov.view_dir(22, 40), "the rover from the front left", None),
           (shapes, ov.view_dir(0, 90), "from the left side (front to the LEFT)", None),
           (deck1, (-1e-4, 0.0, 1.0), "V1 drive deck from above (front UP)", deck1),
           (deck2, (-1e-4, 0.0, -1.0), "V2 from below: the Mega and the IMU hang under it (front DOWN)", deck2)]
  fig, axes = plt.subplots(2, 2, figsize=(20, 19), gridspec_kw=dict(wspace=0.03, hspace=0.08))
  fig.suptitle(f"Rover chassis (V1-V4, PETG): {2 * R_DECK:.0f} mm across, {L.z3_top + LIDAR_H:.0f} mm tall, "
               f"track {L.track:.0f} mm. Blue = printed; the rest are the bought parts.", fontsize=16)
  for ax, (parts, d, title, labelled) in zip(axes.flat, views):
    rgb, idn, keys, ext, px = ov.raster(parts, {k: COLOURS[k] for k in parts}, d, 0.4, shaded=True, max_edge=8.0)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)
    if labelled:
      right, up, _ = ov._basis(np.asarray(d, float))
      seen = set()
      for k, s in labelled.items():
        if k == "V1" or k == "V2" or LABELS[k] in seen:
          continue
        seen.add(LABELS[k])
        c = s.Center()
        u, w = float(np.dot([c.x, c.y, c.z], right)), float(np.dot([c.x, c.y, c.z], up))
        ax.annotate(LABELS[k], (u, w), fontsize=12, ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=COLOURS[k], alpha=0.9))
  fig.savefig(out_png, dpi=70, bbox_inches="tight")
  plt.close(fig)
