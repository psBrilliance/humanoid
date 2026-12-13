"""Bench case for the Jetson Orin Nano (Super) developer kit: a third-party design, re-exported for printing.

Design: github.com/crussella0129/Jetson-Orin-Nano-Super-Case, v3.1a (GPL-3.0; LICENSE, README and DISCLAIMER sit
next to the STEP in cad/vendor/jetson_case/). The builder downloaded the repo zip 2026-12-03; the STEP is pinned
by SHA-256 so a changed upstream file is caught. NVIDIA: the Super kit is the same hardware as the original Orin Nano
dev kit, so this fits either.

Bench only. On the robot the torso is the Jetson's mount and cooling shroud (designed here, with wire channels).

Measured from the STEP (2026-12-03):
- two solids, split at z = -2.4: top 119 x 113.5 x 40.3, bottom 119 x 113.5 x 33.0;
- screws: four corner posts; the head seats 16 mm below the split (5.85 counterbore from below), then a 3.3 hole to
  the split; the top half has 4.0 x 6.8 deep insert holes (Ruthex-type M3 heat-set inserts). So M3 x 20 (4 mm into
  the insert); M3 x 22 is the longest that fits. The README's "~15 mm" doesn't reach in v3.1a;
- three 12.2 holes in the top for optional power / reset / recovery push buttons (button header).

Changes: the four 3.3 screw holes open to 3.5 (this printer prints M3 holes small: 3.4 is the PLA minimum,
FITLOG), and the button panel thins from 7.8 to 4.0 mm. Orientation: top half roof-down, bottom half base-down (overhang area < 1% of the surface either way).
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
SCREW_XY = ((55.6, -36.0), (55.6, 59.0), (-55.6, -36.0), (-55.6, 59.0))
HEAD_SEAT_Z = -18.4  # floor of the head counterbore (bottom half)
SCREW_HOLE = 3.5  # was 3.3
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


def _on_bed(s: cq.Shape, flip: bool) -> cq.Shape:
  if flip:
    s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
  bb = s.BoundingBox()
  return s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin))


def case_top() -> Part:
  top, _ = halves()
  for x, y in BUTTON_XY:
    z0 = 20.0  # inside the existing 25 mm pocket, which runs up to z 28.87
    top = top.cut(cq.Solid.makeCylinder(12.0, ROOF_TOP_Z - BUTTON_PANEL - z0, cq.Vector(x, y, z0)))
  return Part(
    name="X1_jetson_case_top", title="Jetson case, top half (board sits in it)", material="PETG", qty=1,
    print_solid=_on_bed(top, flip=True), extra={"repair_stl": True},
    notes=("Third-party design (github.com/crussella0129/Jetson-Orin-Nano-Super-Case v3.1a, GPL-3.0). Change: the "
           "button panel thinned from 7.8 to 4.0 mm (24 mm counterbore from inside) so any 12 mm button fits. "
           "Print roof-down as the file comes; no supports needed. PETG, 3-4 walls, 15% gyroid. Then melt 4 M3 "
           "heat-set inserts flush into the corner posts from the open side (4.0 holes, 6.8 deep). The 3 x 12.2 holes "
           "take 12 mm momentary buttons (panel 4.0 mm). Plan (the builder, 2026-12-03): STOP red, "
           "SNAP/MARK blue, SHUTDOWN white, each on a 40-pin GPIO + GND, LEDs on 5 V; no 5-6 jumper (keep auto "
           "power-on); recovery = jumper on button-header pins 9-10 when reflashing. Put the microSD card in before "
           "closing if the slot ends up covered."))


def case_bottom() -> Part:
  _, bottom = halves()
  for x, y in SCREW_XY:
    bottom = bottom.cut(cq.Solid.makeCylinder(SCREW_HOLE / 2, SPLIT_Z - HEAD_SEAT_Z, cq.Vector(x, y, HEAD_SEAT_Z)))
  return Part(
    name="X2_jetson_case_bottom", title="Jetson case, bottom half", material="PETG", qty=1,
    print_solid=_on_bed(bottom, flip=False), extra={"repair_stl": True},
    notes=("Same design, base-down as the file comes; only change: the 4 screw holes opened 3.3 -> 3.5 mm. Closes "
           "with 4 x M3 x 20 socket heads from below (the head sits 16 mm up inside each post; 15 mm screws don't "
           "reach, 22 is the longest that fits). Fit the NVMe SSD first; the recess goes under the aux NVMe port."))


def build() -> list[Part]:
  return [case_top(), case_bottom()]
