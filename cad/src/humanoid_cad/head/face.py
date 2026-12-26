"""The face (2026-12-26; the builder picked option 2, "a quick and easy win for now"): a visor with LED eyes.

A printed head holds a 64 x 32 RGB LED panel (2.5 mm pixels, 160 x 80 mm) behind a printed visor. An Adafruit
MatrixPortal S3 plugs onto the panel's back and draws the eyes (the firmware: face/code.py and face/eyes.py, in
CircuitPython). For now the head stands on a camera tripod: a 1/4-20 nut in its bottom. Four M3 inserts beside the
nut are for a neck, later. No camera or lidar yet: the forehead and chin have room for them (ARCHITECTURE.md:
the lidar on top, the stereo camera angled down).

Head frame H: x forward (the face at x = X_FRONT), y the robot's left, z up from the head's bottom.

  N1   front shell: the window; the pocket the visor and the panel sit in; the retainer's 4 bosses; under it the
       tripod nut and the neck's 4 inserts; 4 tabs with inserts where the back cap meets it, and a lip that goes on
       into a step in the back cap's rim
  N2   visor: a 1.2 mm plate, and a 4 mm rim behind it holding the LEDs off it (the gap softens the pixels).
       Print it in translucent PETG: smoke or translucent black looks like a dark visor; natural works too
  N3   panel retainer: presses the panel's 4 corners into the pocket; 4 x M3 x 8 into N1's bosses
  N4   back cap: vents, a slot for the USB-C cable; 4 x M3 x 10 through its tabs into N1, put in through the 4
       holes in its back
"""

from __future__ import annotations

import importlib.util
import itertools
import math
import sys
from functools import lru_cache

import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, Y, Z, to_print
from humanoid_cad.leg.hip import cyl, prism_xz, prism_yz
from humanoid_cad.leg.joint import _box
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.paths import REPO
from humanoid_cad.tolerances import CLEAR, INSERT_HOLE, INSERT_LEN

MAT = "PETG"
PITCH = 2.5  # the panel's pixels (mm)
W_HEAD, H_HEAD = 190.0, 140.0  # outside: width (y), height (z)
X_BACK, X_SPLIT, X_FRONT = -50.0, 0.0, 60.0  # the back, where N1 and N4 meet, the face
R_TOP, R_BOT = 34.0, 14.0  # the head's corners seen from the front: top, bottom
WALL, FRONT_T, EDGE = 2.0, 2.0, 1.2  # the shell, the front wall, the chamfer round the face and the back
ZC = 80.0  # the panel's middle: 24 mm of forehead above the window, 44 of chin below (room for a camera later)
CLR = 0.3  # round the panel in its pocket
WINDOW, WINDOW_R = (152.0, 72.0), 4.0  # the visor's opening: one pixel of the panel's edge stays hidden all round
VISOR_T, GAP, TRAY_CLR = 1.2, 4.0, 0.2  # the visor plate; LEDs to the visor; the visor in the pocket
COLLAR_T = 2.0  # the pocket's walls
BOSS_Y, BOSS_Z, BOSS_D = 60.0, 45.8, 7.6  # the retainer's bosses: y, z from ZC, diameter (along the top / bottom)
RET_T, RET_RIM, RET_R, PAD = 3.0, 4.0, 6.0, 10.0  # retainer: thickness, frame width, corners, corner pads' legs
TAB_W, TAB_IN, TAB_T1, TAB_T4 = 10.0, 9.0, 6.0, 5.0  # the split's tabs: wide, in from the wall, thick (N1, N4)
TAB_AT = ((1, 0), (-1, 0), (0, 1), (0, -1))  # on the left / right walls (at z TAB_Z), the top / bottom (at y 0)
TAB_Z = 70.0
LIP_H, LIP_T, LIP_CLR = 4.0, 1.0, 0.2  # N1's lip: its wall's inner half, on into a step in N4's rim (lines them up)
MOUNT_X, MOUNT_PAD, MOUNT_H = 30.0, 36.0, 9.0  # under N1: the tripod nut and the neck's inserts, on a pad
NUT_FLOOR = 1.2  # plastic under the nut: a tripod's screw (~5.5 mm) gets ~4 mm of thread
TRIPOD_SCREW = 5.5
NECK_PITCH = 24.0  # the neck's 4 M3 inserts, a square
CABLE = (-34.0, 45.0, 10.0, 14.0)  # the USB-C cable's slot in N4's bottom: x0, y middle, along x, across (y)
VENTS = (62.0, 3.5, (54.0, 62.0, 70.0, 78.0, 86.0, 94.0))  # N4's back: slot length, width, heights
ACCESS_D, CB_D = 7.0, 6.0  # the holes in N4's back to reach its tabs' screws; their seats (an M3 head is 5.5)
PORTAL = (63.6, 44.3)  # MatrixPortal S3 (its listing: 63.6 x 44.3 x 20.0)
PANEL_G, PORTAL_G = 176.0, 25.0  # g: the panel with its cables (Adafruit), the MatrixPortal with the USB-C plug
PETG_DENSITY, FILL = 1.27, 0.85  # thin walls print nearly solid with 4 perimeters
EYE_RGB = "#00c8ff"


def panel_size() -> tuple[float, float, float]:
  return value("led_panel.width"), value("led_panel.height"), value("led_panel.thickness")


def x_panel_back() -> float:
  return X_FRONT - FRONT_T - VISOR_T - GAP - panel_size()[2]


def _prism_xy(pts, z0: float, z1: float) -> cq.Solid:
  """Polygon in the (x, y) plane extruded along z from z0 to z1."""
  return cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0).val()


def _section(w: float, h: float, rt: float, rb: float, x0: float, x1: float, z0: float = 0.0) -> cq.Shape:
  """The head's outline seen from the front, w x h with corners rt (top) and rb (bottom), run from x0 to x1."""
  s = cq.Workplane("XY").box(x1 - x0, w, h, centered=(False, True, False)).translate((x0, 0, z0))
  return s.edges("|X and >Z").fillet(rt).edges("|X and <Z").fillet(rb).val()


def _inside(x0: float, x1: float, off: float = WALL) -> cq.Shape:
  return _section(W_HEAD - 2 * off, H_HEAD - 2 * off, R_TOP - off, R_BOT - off, x0, x1, off)


@lru_cache(maxsize=None)
def outer() -> cq.Shape:
  o = cq.Workplane().add(_section(W_HEAD, H_HEAD, R_TOP, R_BOT, X_BACK, X_FRONT))
  return o.faces(">X").chamfer(EDGE).faces("<X").chamfer(EDGE).val()


@lru_cache(maxsize=None)
def shell() -> cq.Shape:
  """The closed head: its walls only."""
  return outer().cut(_inside(X_BACK + WALL, X_FRONT - FRONT_T))


def skin() -> cq.Shape:
  """The outer 1.2 mm of the walls: no part number engraved there (it shows)."""
  return outer().cut(_inside(X_BACK + 1.2, X_FRONT - 1.2, 1.2))


def tab_axes() -> list[tuple[float, float]]:
  """(y, z) of the 4 screws joining N4 to N1."""
  out = []
  for sy, sz in TAB_AT:
    if sy:
      out.append((sy * (W_HEAD / 2 - WALL - TAB_IN / 2), TAB_Z))
    else:
      out.append((0.0, H_HEAD - WALL - TAB_IN / 2 if sz > 0 else WALL + TAB_IN / 2))
  return out


def _tab(sy: int, sz: int, pts_xn) -> cq.Shape:
  """A tab on a wall: pts_xn are (x, n) with n the distance in from the wall's inside (n < 0 runs into the wall)."""
  if sy:
    wall = sy * (W_HEAD / 2 - WALL)
    return _prism_xy([(x, wall - sy * n) for x, n in pts_xn], TAB_Z - TAB_W / 2, TAB_Z + TAB_W / 2)
  wall = H_HEAD - WALL if sz > 0 else WALL
  return prism_xz([(x, wall - sz * n) for x, n in pts_xn], -TAB_W / 2, TAB_W / 2)


def _tab_box(sy: int, sz: int, x0: float, x1: float, grow: float) -> cq.Shape:
  """The room round a tab (to cut N4's lip there)."""
  if sy:
    wall = sy * (W_HEAD / 2 - WALL)
    ya, yb = sorted((wall + sy * 1.0, wall - sy * (TAB_IN + grow)))
    return _box(x0, x1, ya, yb, TAB_Z - TAB_W / 2 - grow, TAB_Z + TAB_W / 2 + grow)
  wall = H_HEAD - WALL if sz > 0 else WALL
  za, zb = sorted((wall + sz * 1.0, wall - sz * (TAB_IN + grow)))
  return _box(x0, x1, -TAB_W / 2 - grow, TAB_W / 2 + grow, za, zb)


def bosses() -> list[tuple[float, float]]:
  return [(sy * BOSS_Y, ZC + sz * BOSS_Z) for sy, sz in itertools.product((1, -1), (1, -1))]


# --- the parts -----------------------------------------------------------------------------------------------------
@lru_cache(maxsize=None)
def front() -> cq.Shape:
  """N1."""
  pw, ph, _ = panel_size()
  xb, xf = x_panel_back(), X_FRONT - FRONT_T
  s = shell().intersect(_box(X_SPLIT, X_FRONT + 1, -W_HEAD, W_HEAD, -1, H_HEAD + 1))
  lip = _inside(X_SPLIT - LIP_H, X_SPLIT + 0.01, WALL - LIP_T).cut(_inside(X_SPLIT - LIP_H - 1, X_SPLIT + 1, WALL))
  for sy, sz in TAB_AT:  # the lip stops either side of the tabs
    lip = lip.cut(_tab_box(sy, sz, X_SPLIT - LIP_H - 1, X_SPLIT + 0.5, 1.0))
  s = s.fuse(lip)
  win = (cq.Workplane("YZ", origin=(xf - 1, 0, 0)).center(0, ZC).rect(*WINDOW).extrude(FRONT_T + 2)
         .edges("|X").fillet(WINDOW_R).val())
  s = s.cut(win)
  hy, hz = pw / 2 + CLR, ph / 2 + CLR
  collar = _box(xb, xf + 0.01, -hy - COLLAR_T, hy + COLLAR_T, ZC - hz - COLLAR_T, ZC + hz + COLLAR_T)
  s = s.fuse(collar.cut(_box(xb - 1, xf + 1, -hy, hy, ZC - hz, ZC + hz)))
  for y, z in bosses():
    s = s.fuse(cyl(BOSS_D, (xb, y, z), (xf + 0.01, y, z)))
  for y, z in bosses():
    s = s.cut(cyl(INSERT_HOLE["M3"], (xb - 1, y, z), (xb + INSERT_LEN["M3"] + 0.9, y, z)))
  for (sy, sz), (y, z) in zip(TAB_AT, tab_axes()):  # the split's tabs: a 45 deg gusset under each (it prints face down)
    s = s.fuse(_tab(sy, sz, [(X_SPLIT, -0.5), (X_SPLIT, TAB_IN), (X_SPLIT + TAB_T1, TAB_IN),
                             (X_SPLIT + TAB_T1 + TAB_IN + 0.5, -0.5)]))
    s = s.cut(cyl(INSERT_HOLE["M3"], (X_SPLIT - 1, y, z), (X_SPLIT + INSERT_LEN["M3"] + 0.9, y, z)))
  x0, x1, z0 = MOUNT_X - MOUNT_PAD / 2, MOUNT_X + MOUNT_PAD / 2 + 4.0, WALL - 0.5  # its face toward the front at 45 deg
  s = s.fuse(prism_xz([(x0, z0), (x1, z0), (x1 - (MOUNT_H - z0), MOUNT_H), (x0, MOUNT_H)], -MOUNT_PAD / 2,
                      MOUNT_PAD / 2))  # (it prints face down: a flat face there would be a roof)
  nut_d = (value("quarter20_nut.af") + 0.3) / math.cos(math.radians(30))  # a corner up as it prints (no flat roof)
  s = s.cut(cq.Workplane("XY", origin=(MOUNT_X, 0, NUT_FLOOR)).polygon(6, nut_d).extrude(MOUNT_H).val())
  s = s.cut(cyl(6.6, (MOUNT_X, 0, -1), (MOUNT_X, 0, NUT_FLOOR + 0.01)))
  for sx, sy in itertools.product((1, -1), (1, -1)):
    x, y = MOUNT_X + sx * NECK_PITCH / 2, sy * NECK_PITCH / 2
    s = s.cut(cyl(INSERT_HOLE["M3"], (x, y, -1), (x, y, INSERT_LEN["M3"] + 0.9)))
  return s.clean()


@lru_cache(maxsize=None)
def visor() -> cq.Shape:
  """N2."""
  pw, ph, _ = panel_size()
  hy, hz = pw / 2 + CLR - TRAY_CLR, ph / 2 + CLR - TRAY_CLR
  x1 = X_FRONT - FRONT_T
  x0 = x1 - VISOR_T
  plate = _box(x0, x1, -hy, hy, ZC - hz, ZC + hz)
  rim = _box(x0 - GAP, x0 + 0.01, -hy, hy, ZC - hz, ZC + hz).cut(
    _box(x0 - GAP - 1, x0 + 1, -WINDOW[0] / 2, WINDOW[0] / 2, ZC - WINDOW[1] / 2, ZC + WINDOW[1] / 2))
  return plate.fuse(rim).clean()


@lru_cache(maxsize=None)
def retainer() -> cq.Shape:
  """N3: a frame round the panel's back; pads reach over its 4 corners (clear of its connectors, mid-edge)."""
  pw, ph, _ = panel_size()
  xb = x_panel_back()
  hy, hz = pw / 2 + CLR, ph / 2 + CLR
  ring = (cq.Workplane("YZ", origin=(xb - RET_T, 0, 0)).center(0, ZC).rect(2 * (hy + RET_RIM), 2 * (hz + RET_RIM))
          .extrude(RET_T).edges("|X").fillet(RET_R).val())
  inner = [(-hy + PAD, -hz), (hy - PAD, -hz), (hy, -hz + PAD), (hy, hz - PAD), (hy - PAD, hz), (-hy + PAD, hz),
           (-hy, hz - PAD), (-hy, -hz + PAD)]
  ring = ring.cut(prism_yz([(y, ZC + z) for y, z in inner], xb - RET_T - 1, xb + 1))
  for y, z in bosses():
    ring = ring.fuse(cyl(8.0, (xb - RET_T, y, z), (xb, y, z)))
  for y, z in bosses():
    ring = ring.cut(cyl(CLEAR["M3"], (xb - RET_T - 1, y, z), (xb + 1, y, z)))
  return ring.clean()


@lru_cache(maxsize=None)
def back() -> cq.Shape:
  """N4."""
  s = shell().intersect(_box(X_BACK - 1, X_SPLIT, -W_HEAD, W_HEAD, -1, H_HEAD + 1))
  step = WALL - LIP_T - LIP_CLR  # the rim's outer skin, round N1's lip
  s = s.cut(_inside(X_SPLIT - LIP_H - LIP_CLR, X_SPLIT + 1, step).cut(_inside(X_SPLIT - LIP_H - 1, X_SPLIT + 2,
                                                                             WALL + 0.01)))
  for (sy, sz), (y, z) in zip(TAB_AT, tab_axes()):  # from the thinned rim in; 45 deg under (it prints back down)
    s = s.fuse(_tab(sy, sz, [(X_SPLIT, step - WALL), (X_SPLIT, TAB_IN), (X_SPLIT - TAB_T4, TAB_IN),
                             (X_SPLIT - TAB_T4 - TAB_IN - 0.5, -0.5), (X_SPLIT - LIP_H - LIP_CLR, -0.5),
                             (X_SPLIT - LIP_H - LIP_CLR, step - WALL)]))
  for y, z in tab_axes():
    s = s.cut(cyl(CLEAR["M3"], (X_SPLIT - TAB_T4 - TAB_IN - 2, y, z), (X_SPLIT + 1, y, z)))
    s = s.cut(cyl(CB_D, (X_BACK + WALL, y, z), (X_SPLIT - TAB_T4, y, z)))  # the head's seat, flat, 5 mm from the split
    s = s.cut(cyl(ACCESS_D, (X_BACK - 1, y, z), (X_BACK + WALL + 0.5, y, z)))  # reach it from behind
  length, w, zs = VENTS
  for z in zs:
    s = s.cut(_box(X_BACK - 1, X_BACK + WALL + 1, -length / 2, length / 2, z - w / 2, z + w / 2))
  x0, yc, lx, wy = CABLE  # a 45 deg roof toward the split: it prints back-down
  s = s.cut(_prism_xy([(x0, yc - wy / 2), (x0 + lx, yc - wy / 2), (x0 + lx + wy / 2, yc), (x0 + lx, yc + wy / 2),
                       (x0, yc + wy / 2)], -1, WALL + 1))
  return s.clean()


# --- what isn't printed (for the checks and the pictures) --------------------------------------------------------
def panel() -> cq.Shape:
  pw, ph, pt = panel_size()
  xb = x_panel_back()
  return _box(xb, xb + pt, -pw / 2, pw / 2, ZC - ph / 2, ZC + ph / 2)


def portal(y: float = 30.0) -> cq.Shape:
  """The MatrixPortal S3 on the panel's input connector (wherever along the panel that is), mid-height."""
  xb = x_panel_back()
  return _box(xb - value("matrixportal.standoff"), xb, y - PORTAL[0] / 2, y + PORTAL[0] / 2, ZC - PORTAL[1] / 2,
              ZC + PORTAL[1] / 2)


def nut() -> cq.Shape:
  d = value("quarter20_nut.af") / math.cos(math.radians(30))
  return cq.Workplane("XY", origin=(MOUNT_X, 0, NUT_FLOOR)).polygon(6, d).extrude(value("quarter20_nut.thickness")).val()


def assembly() -> dict[str, cq.Shape]:
  return {"N1": front(), "N2": visor(), "N3": retainer(), "N4": back(), "panel": panel(), "MatrixPortal": portal(),
          "nut": nut()}


def _eyes():
  """face/eyes.py (the firmware's drawing code)."""
  if "face_eyes" not in sys.modules:
    spec = importlib.util.spec_from_file_location("face_eyes", REPO / "face" / "eyes.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    sys.modules["face_eyes"] = mod
  return sys.modules["face_eyes"]


def window_pixels() -> tuple[int, int, int, int]:
  """The pixels whose whole 2.5 mm square the window shows: x0, y0, x1, y1 (eyes.py's frame: x left to right as you
  face it = the robot's -y to +y, y top down)."""
  pw, ph, _ = panel_size()
  cols = [i for i in range(64) if abs(-pw / 2 + (i + 0.5) * PITCH) + PITCH / 2 <= WINDOW[0] / 2 + 1e-6]
  rows = [j for j in range(32) if abs(ph / 2 - (j + 0.5) * PITCH) + PITCH / 2 <= WINDOW[1] / 2 + 1e-6]
  return cols[0], rows[0], cols[-1], rows[-1]


def lit_pixels(face=None) -> list[cq.Shape]:
  """The eyes as boxes through the visor's plate (for the pictures): one box per run of pixels, edge to edge (4 mm
  behind the visor the LEDs' dots blur into one shape)."""
  e = _eyes()
  f = face or e.Face()
  pw, ph, _ = panel_size()
  x = X_FRONT - FRONT_T
  return [_box(x - VISOR_T - 0.05, x + 0.05, -pw / 2 + a * PITCH, -pw / 2 + (b + 1) * PITCH, ZC + ph / 2 - (y + 1) * PITCH,
               ZC + ph / 2 - y * PITCH) for y, a, b in f.runs()]


# --- the checks ----------------------------------------------------------------------------------------------------
def mass() -> tuple[float, np.ndarray]:
  """g, and the centre of mass (H)."""
  items = [(s.Volume() / 1000 * PETG_DENSITY * FILL, np.array(s.Center().toTuple())) for s in (front(), visor(),
                                                                                                retainer(), back())]
  items += [(PANEL_G, np.array(panel().Center().toTuple())), (PORTAL_G, np.array(portal(0.0).Center().toTuple())),
            (4.0, np.array(nut().Center().toTuple()))]
  m = sum(g for g, _ in items)
  return m, sum(g * c for g, c in items) / m


def report() -> tuple[list[str], list[str]]:
  probs, lines = [], ["## The face"]
  pw, ph, pt = panel_size()
  xb = x_panel_back()
  e = _eyes()
  wp = window_pixels()
  lines.append(f"- the window ({WINDOW[0]:.0f} x {WINDOW[1]:.0f}) shows pixels x {wp[0]}..{wp[2]}, y {wp[1]}..{wp[3]}; "
               f"the firmware draws in {e.VISIBLE}")
  if tuple(e.VISIBLE) != wp:
    probs.append(f"the firmware's VISIBLE {e.VISIBLE} isn't the window's pixels {wp}")
  rim_back = X_FRONT - FRONT_T - VISOR_T - GAP
  lines.append(f"- the stack in the pocket: visor {VISOR_T} + gap {GAP} + panel {pt} = {VISOR_T + GAP + pt:.1f} mm; "
               f"the panel's back at x {xb:.1f}, the pocket {CLR} mm round it")
  if abs(panel().BoundingBox().xmax - rim_back) > 0.01:
    probs.append("the panel doesn't sit on the visor's rim")
  parts = assembly()
  worst = 0.0
  for (ka, a), (kb, b) in itertools.combinations(parts.items(), 2):
    v = a.intersect(b).Volume()
    worst = max(worst, v)
    if v > 0.05:
      probs.append(f"{ka} and {kb} overlap ({v:.2f} mm3)")
  lines.append(f"- N1-N4, the panel, the MatrixPortal and the nut: no two overlap (worst {worst:.3f} mm3)")
  span = pw / 2 - PORTAL[0] / 2 - 2.5  # its board's ends at least 2.5 mm in from the panel's
  gaps = {k: min(portal(y).distance(parts[k]) for y in np.linspace(-span, span, 9)) for k in ("N1", "N3", "N4")}
  lines.append(f"- the MatrixPortal, its middle anywhere within {span:.0f} mm of the panel's (where the panel's input "
               "is): " + ", ".join(f"{g:.1f} mm from {k}" for k, g in gaps.items()) + " (wants 2 for its cables)")
  for k, g in gaps.items():
    if g < 2.0:
      probs.append(f"the MatrixPortal {g:.1f} mm from {k}")
  room = xb - (X_BACK + WALL)
  lines.append(f"- behind the panel: {room:.0f} mm to the back cap (the MatrixPortal stands "
               f"{value('matrixportal.standoff'):.0f} off it)")
  g = retainer().distance(shell())
  lines.append(f"- the retainer clears the shell's walls by {g:.1f} mm")
  if g < 1.0:
    probs.append(f"the retainer {g:.1f} mm from the shell")
  press = retainer().translate(cq.Vector(0.5, 0, 0)).intersect(panel()).Volume() / 0.5 / 4
  lines.append(f"- each corner pad presses {press:.0f} mm2 of the panel's back")
  if press < 30:
    probs.append(f"the retainer's pads press only {press:.0f} mm2 each")
  grip_tab = 10.0 - TAB_T4
  grip_ret = 8.0 - RET_T
  lines.append(f"- screws: N4's 4 x M3 x 10 go {grip_tab:.0f} mm into N1's inserts, N3's 4 x M3 x 8 {grip_ret:.0f} mm "
               f"into the bosses' (holes {INSERT_LEN['M3'] + 0.9:.1f} deep)")
  for gname, grip in (("N4's screws", grip_tab), ("N3's screws", grip_ret)):
    if not 4.0 <= grip <= INSERT_LEN["M3"] + 0.9:
      probs.append(f"{gname} go {grip:.1f} mm into their inserts")
  thread = TRIPOD_SCREW - NUT_FLOOR
  lines.append(f"- a tripod's 1/4-20 screw (~{TRIPOD_SCREW} mm) gets {thread:.1f} mm of the nut "
               f"({thread / 1.27:.1f} threads)")
  if thread < 4.0:
    probs.append(f"a tripod's screw gets only {thread:.1f} mm of thread")
  m, c = mass()
  lines.append(f"- about {m:.0f} g, its centre of mass at x {c[0]:.0f}, z {c[2]:.0f} (the mount at x {MOUNT_X:.0f}: "
               f"{m / 1000 * 9.81 * abs(c[0] - MOUNT_X) / 1000:.2f} N m on a neck)")
  return probs, lines


# --- the parts to print --------------------------------------------------------------------------------------------
def _placed(s: cq.Shape, angle: float, keepout: cq.Shape | None = None):
  """s turned `angle` about y (90: the face down; -90: the back down), onto the bed; the keepout with it."""
  s = s.rotate(ORIGIN, Y, angle)
  dz = -s.BoundingBox().zmin
  k = keepout.rotate(ORIGIN, Y, angle).translate(cq.Vector(0, 0, dz)) if keepout is not None else None
  return to_print(s, flip=False, material=MAT), k


def build() -> list[Part]:
  common = " PETG, 4 walls, 15% gyroid."
  n1, k1 = _placed(front(), 90.0, skin())
  n2, k2 = _placed(visor(), 90.0, _box(X_FRONT - 10, X_FRONT + 1, -W_HEAD, W_HEAD, -1, H_HEAD + 1))
  n4, k4 = _placed(back(), -90.0, skin())
  return [
    Part("N1_head_front", "Head: front shell (the window, the panel's pocket, the tripod nut)", MAT, 1, n1,
         notes=("Heat-set inserts: 4 x M3 in the bosses round the pocket, 4 x M3 in the tabs at the split, 4 x M3 "
                "underneath (the neck, later). Drop a 1/4-20 hex nut into the pocket inside the bottom (a tripod "
                "screws into it from below). Prints face down." + common), extra={"label_keepout": k1}),
    Part("N2_head_visor", "Head: visor (the plate the eyes shine through)", MAT, 1, n2,
         notes=("Translucent PETG (smoke or translucent black for a dark visor; natural also works), 100% infill, "
                "the plate on a smooth bed (that face shows). Goes in from behind: plate first, into the pocket."),
         extra={"label_keepout": k2}),
    Part("N3_head_panel_retainer", "Head: panel retainer (presses the panel's corners)", MAT, 1,
         _placed(retainer(), 90.0)[0], notes="4 x M3 x 8 socket head into N1's bosses. Prints flat." + common),
    Part("N4_head_back", "Head: back cap (vents, the USB-C cable's slot)", MAT, 1, n4,
         notes=("4 x M3 x 10 socket head through its tabs into N1's inserts, put in through the 4 holes in its back "
                "(a 2.5 mm hex key, 60 mm reach). Prints back down." + common), extra={"label_keepout": k4}),
  ]


# --- the pictures ----------------------------------------------------------------------------------------------------
COLOURS = {"N1": "#e4e4e4", "N4": "#d6d6d6", "N2": "#24282f", "N3": "#5a6270", "panel": "#1b1b1b",
           "MatrixPortal": "#1f5f9f", "nut": "#9a9a9a", "eye": EYE_RGB}


def render(out_png) -> None:
  """N_face_views.png: the head with its eyes lit, from the front; taken apart, from behind."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad.leg import overview as ov

  lit = lit_pixels()
  lit = lit[0].fuse(*lit[1:]).clean()
  whole = {"N1": front(), "N4": back(), "N2": visor().cut(lit), "eye": visor().intersect(lit)}  # the lit part of
  # the visor's own face (a box just in front of it sorts badly in the picture)
  apart = {"N4": back().translate(cq.Vector(-70, 0, 0)), "MatrixPortal": portal().translate(cq.Vector(-30, 0, 0)),
           "N3": retainer().translate(cq.Vector(-15, 0, 0)), "panel": panel(),
           "N2": visor().translate(cq.Vector(40, 0, 0)), "N1": front().translate(cq.Vector(90, 0, 0)),
           "nut": nut().translate(cq.Vector(90, 0, -35))}
  views = [(whole, ov.view_dir(12, 30), 0.35, "The head, its eyes lit (the eyes' firmware draws them: face/eyes.py)"),
           (apart, ov.view_dir(22, 140), 0.55, "Taken apart, from behind: back cap N4, MatrixPortal S3, retainer N3, "
            "LED panel, visor N2, front N1")]
  labels = {"N1": ("N1 front", (0, 60)), "N2": ("N2 visor", (0, -70)), "N3": ("N3 retainer", (-20, 70)),
            "N4": ("N4 back cap", (0, 80)), "panel": ("LED panel 64 x 32", (30, -80)),
            "MatrixPortal": ("MatrixPortal S3", (-40, -70)), "nut": ("1/4-20 nut", (40, -30))}
  fig, axes = plt.subplots(1, 2, figsize=(26, 10), gridspec_kw=dict(wspace=0.04))
  fig.suptitle("The face: a 64 x 32 LED panel behind a printed visor; a MatrixPortal S3 draws the eyes. On a camera "
               "tripod for now (a 1/4-20 nut underneath); 4 M3 inserts for a neck later.", fontsize=15)
  for n, (ax, (parts, dv, px, title)) in enumerate(zip(axes.flat, views)):
    cols = {k: COLOURS[k] for k in parts}
    rgb, idn, keys, ext, _ = ov.raster(parts, cols, dv, px, shaded=True, tol=0.2, max_edge=4.0)  # (split: the
    # front wall's long triangles otherwise sort behind the bosses 2 mm inside it)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)
    if n == 1:
      right, up, _ = ov._basis(np.asarray(dv, float))
      for k, (lab, off) in labels.items():
        if k in parts:
          c = np.array(parts[k].Center().toTuple())
          ax.annotate(lab, (float(c @ right), float(c @ up)), xytext=off, textcoords="offset points", fontsize=12,
                      ha="center", va="center", arrowprops=dict(arrowstyle="-", color="#333333", lw=1.0),
                      bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#333333", alpha=0.9))
  fig.savefig(out_png, dpi=70, bbox_inches="tight")
  plt.close(fig)


def _preview():
  spec = importlib.util.spec_from_file_location("face_preview", REPO / "face" / "preview.py")
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def render_moods(out_png) -> None:
  """N_face_moods.png: every mood the firmware draws (face/preview.py)."""
  _preview().moods_sheet(out_png)


def render_gif(out_gif) -> None:
  """N_face_eyes.gif: 12 s of the eyes left alone (face/preview.py)."""
  _preview().idle_gif(out_gif)


if __name__ == "__main__":
  problems, lines = report()
  print("\n".join(lines))
  print("face:", "OK" if not problems else "FAIL: " + "; ".join(problems))
