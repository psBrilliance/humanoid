"""Bench case for the Jetson Orin Nano (Super) developer kit: a third-party design, re-exported for printing.

Design: github.com/crussella0129/Jetson-Orin-Nano-Super-Case, v3.1a (GPL-3.0; LICENSE, README and DISCLAIMER sit
next to the STEP in cad/vendor/jetson_case/). The builder downloaded the repo zip 2026-12-03; the STEP is pinned
by SHA-256 so a changed upstream file is caught. NVIDIA: the Super kit is the same hardware as the original Orin Nano
dev kit, so this fits either.

Bench only. On the robot the torso is the Jetson's mount and cooling shroud (designed here, with wire channels).

Measured from the STEP (2026-12-03):
- two solids, split at z = -2.4: top 119 x 113.5 x 40.3, bottom 119 x 113.5 x 33.0;
- screws, as it comes: four corner posts; the head seats 16 mm below the split (5.85 counterbore from below), then a 3.3 hole to
  the split; the top half has 4.0 x 6.8 deep insert holes (Ruthex-type M3 heat-set inserts). So M3 x 20 (4 mm into
  the insert); M3 x 22 is the longest that fits. The README's "~15 mm" doesn't reach in v3.1a;
- three 12.2 holes in the top for optional power / reset / recovery push buttons (button header).

Changes: the screws are redesigned (2026-12-15, see CLOSE_XY below): M3 x 16 only, more wall outside the holes, and
inserts in the underside to mount the case. The button panel thins from 7.8 to 4.0 mm. Orientation: top half roof-down, bottom half base-down (overhang area < 1% of the surface either way).
"""

from __future__ import annotations

import functools
import hashlib
import urllib.request
from pathlib import Path

import cadquery as cq

from humanoid_cad.part import Part

CAD_DIR = Path(__file__).resolve().parents[3]  # cad
VENDOR = CAD_DIR / "vendor" / "jetson_case"
STEP_PATH = VENDOR / "Jetson Case v3.1a.step"
URL = ("https://raw.githubusercontent.com/crussella0129/Jetson-Orin-Nano-Super-Case/main/"
       "Jetson%20Case%20v3.1a.step")
EXPECTED_SHA256 = "bf90af4cfd9f909f01463c977c89c61a8450358282bdd1c764749ebdd1c6e353"  # the builder's zip, 2026-12-03

SPLIT_Z = -2.4  # the two halves meet here (model frame)
BASE_Z, ROOF_Z = -35.4, 37.9
# Screws, redesigned 2026-12-15 (the builder: M3 x 16 everywhere, no M3 x 40 to buy, and the old holes were too close to
# the edge for the slicer's walls: 1.0 mm outside the heads, ~0 at the bed where the 2 mm base chamfer cuts in). As the
# design comes, 4 long screws on SCREW_XY close the case from below (M3 x 20) and went on through the rover's V2 (x 40).
# Now each corner has two screws:
#   CLOSE_XY  closes the case: M3 x 16 from below, the head 12 mm under the split, 4 mm into an insert in the top half;
#   SCREW_XY  (unmoved: the printed V2 has its holes there) an insert in the bottom half's underside, for a screw up
#             through whatever carries the case. The old long holes are filled.
# A pad 2.5 mm proud of the side walls covers each pair, so every hole has 2.9+ mm of plastic outside it.
SCREW_XY = ((55.6, -36.0), (55.6, 59.0), (-55.6, -36.0), (-55.6, 59.0))
CLOSE_XY = ((56.2, -28.5), (56.2, 47.0), (-56.2, -28.5), (-56.2, 47.0))
SCREW_HOLE = 3.5  # clearance (was 3.3)
HEAD_BORE = 5.85
HEAD_SEAT_Z = SPLIT_Z - 12.0
INSERT_D, INSERT_DEPTH = 4.0, 6.8  # M3 heat-set inserts, 6 long
MOUNT_DEPTH = 18.0  # the mounting holes' full depth from the underside: room for M3 x 8 .. x 20 through a 3 mm seat
PAD_X, PAD_R, PAD_Y = 55.6, 6.4, ((-36.0, -28.5), (47.0, 59.0))  # the pads: half-round ends about x 55.6, out to x 62.0
PAD_IN = 52.0  # the pads reach in to here (the board's cavity ends at 51.8); it closes the corner of the first side vent
PAD_CHAMFER = {"base": 0.6, "roof": 2.0}
# Button panel: the roof is 7.8 mm thick at the three 12.2 holes (z 29.87..37.67), more than many 12 mm buttons
# threads take with their nut. A 24 mm counterbore from inside (within the design's own 25 mm button pocket) leaves
# 4.0 mm, which any 12 mm panel button fits.
BUTTON_XY = ((-38.6, 50.0), (0.0, 50.0), (38.6, 50.0))
ROOF_TOP_Z = 37.67
BUTTON_PANEL = 4.0


def ensure_step() -> Path:
  if not STEP_PATH.exists():
    VENDOR.mkdir(parents=True, exist_ok=True)
    tmp = STEP_PATH.with_suffix(".part")
    req = urllib.request.Request(URL, headers={"User-Agent": "humanoid-cad/0.1"})
    with urllib.request.urlopen(req, timeout=60) as r, open(tmp, "wb") as out:
      out.write(r.read())
    tmp.rename(STEP_PATH)
  digest = hashlib.sha256(STEP_PATH.read_bytes()).hexdigest()
  if digest != EXPECTED_SHA256:
    raise RuntimeError(f"{STEP_PATH} sha256 {digest} != pinned {EXPECTED_SHA256}")
  return STEP_PATH


@functools.cache
def halves() -> tuple[cq.Solid, cq.Solid]:
  """(top, bottom) in the design's own frame."""
  solids = cq.importers.importStep(str(ensure_step())).solids().vals()
  if len(solids) != 2:
    raise RuntimeError(f"expected 2 solids in the case STEP, got {len(solids)}")
  top, bottom = sorted(solids, key=lambda s: -s.BoundingBox().zmin)
  return top, bottom


def _cyl(d: float, xy: tuple[float, float], z0: float, z1: float) -> cq.Solid:
  return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(*xy, z0))


def pads(top: bool) -> list[cq.Shape]:
  """The four outside pads of one half (model frame), full height, their free ends chamfered."""
  z0, z1 = (SPLIT_Z, ROOF_Z) if top else (BASE_Z, SPLIT_Z)
  out = []
  for sx in (1, -1):
    for y0, y1 in PAD_Y:
      wp = (cq.Workplane("XY", origin=(sx * PAD_X, (y0 + y1) / 2, z0))
            .slot2D(y1 - y0 + 2 * PAD_R, 2 * PAD_R, 90).extrude(z1 - z0))
      wp = wp.faces(">Z" if top else "<Z").edges().chamfer(PAD_CHAMFER["roof" if top else "base"])
      x0 = PAD_IN if sx > 0 else -PAD_IN - 20.0
      out.append(wp.val().intersect(cq.Solid.makeBox(20.0, 60.0, z1 - z0 + 2.0, cq.Vector(x0, (y0 + y1) / 2 - 30.0, z0 - 1.0))))
  return out


def holes(top: bool) -> list[cq.Shape]:
  if top:
    return [_cyl(INSERT_D, xy, SPLIT_Z, SPLIT_Z + INSERT_DEPTH) for xy in CLOSE_XY]
  out = []
  for xy in CLOSE_XY:
    out += [_cyl(HEAD_BORE, xy, BASE_Z, HEAD_SEAT_Z), _cyl(SCREW_HOLE, xy, HEAD_SEAT_Z, SPLIT_Z)]
  for xy in SCREW_XY:
    out += [_cyl(INSERT_D, xy, BASE_Z, BASE_Z + INSERT_DEPTH), _cyl(SCREW_HOLE, xy, BASE_Z + INSERT_DEPTH, BASE_Z + MOUNT_DEPTH)]
  return out


def reworked(top: bool) -> cq.Shape:
  """One half (model frame) with the old screw holes filled, the pads on and the new holes cut. Joined one piece at a
  time, each with its holes already cut: all at once onto the raw bottom half lost the whole body (2026-12-15), hence
  the check after every step."""
  body = halves()[0 if top else 1]
  cuts = holes(top)
  z0, z1, d = (SPLIT_Z, SPLIT_Z + INSERT_DEPTH + 0.5, 4.8) if top else (BASE_Z, SPLIT_Z, 6.4)
  for add in [_cyl(d, xy, z0, z1) for xy in SCREW_XY] + pads(top):
    grown = body.fuse(add)
    if len(grown.Solids()) != 1 or grown.Volume() < body.Volume():
      raise RuntimeError("the Jetson case: adding to a half lost part of it")
    body = grown
  for tool in cuts:
    less = body.cut(tool)
    if len(less.Solids()) != 1 or not 0 < body.Volume() - less.Volume() < tool.Volume() + 1.0:
      raise RuntimeError("the Jetson case: cutting a hole lost part of it")
    body = less
  return body


def _on_bed(s: cq.Shape, flip: bool) -> cq.Shape:
  if flip:
    s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
  bb = s.BoundingBox()
  return s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin))


def case_top() -> Part:
  top = reworked(top=True)
  for x, y in BUTTON_XY:
    z0 = 20.0  # inside the existing 25 mm pocket, which runs up to z 28.87
    top = top.cut(cq.Solid.makeCylinder(12.0, ROOF_TOP_Z - BUTTON_PANEL - z0, cq.Vector(x, y, z0)))
  return Part(
    name="X1_jetson_case_top", title="Jetson case, top half (board sits in it)", material="PETG", qty=1,
    print_solid=_on_bed(top, flip=True), extra={"repair_stl": True},
    notes=("Third-party design (github.com/crussella0129/Jetson-Orin-Nano-Super-Case v3.1a, GPL-3.0). Change: the "
           "button panel thinned from 7.8 to 4.0 mm (24 mm counterbore from inside) so any 12 mm button fits. "
           "Since 2026-12-15 the closing screws sit next to the old corner holes (filled), under pads 2.5 mm proud of the "
           "sides (124 mm wide over them): it only fits an X2 of the same date or later. "
           "Print roof-down as the file comes; no supports needed. PETG, 3-4 walls, 15% gyroid. Then melt 4 M3 "
           "heat-set inserts flush into the corner posts from the open side (4.0 holes, 6.8 deep). The 3 x 12.2 holes "
           "take 12 mm momentary buttons (panel 4.0 mm). Plan (the builder, 2026-12-03): STOP red, "
           "SNAP/MARK blue, SHUTDOWN white, each on a 40-pin GPIO + GND, LEDs on 5 V; no 5-6 jumper (keep auto "
           "power-on); recovery = jumper on button-header pins 9-10 when reflashing. Put the microSD card in before "
           "closing if the slot ends up covered."))


def case_bottom() -> Part:
  bottom = reworked(top=False)
  return Part(
    name="X2_jetson_case_bottom", title="Jetson case, bottom half", material="PETG", qty=1,
    print_solid=_on_bed(bottom, flip=False), extra={"repair_stl": True},
    notes=("Same design, base-down as the file comes; screws redesigned 2026-12-15, fits only an X1 of the same date or "
           "later. Each corner has two holes in the underside. The small one, nearest the corner: an M3 heat-set insert "
           "(4.0 hole, 6 long), flush with the underside, to mount the case (on the rover 4 x M3 x 16 up through V2). "
           "The big one beside it: M3 x 16 socket head from below, closes the case (the head sits 12 mm under the split; "
           "M3 x 18 is the longest that fits). Close the case first, then mount it. Fit the NVMe SSD first; the recess "
           "goes under the aux NVMe port."))


def build() -> list[Part]:
  return [case_top(), case_bottom()]
