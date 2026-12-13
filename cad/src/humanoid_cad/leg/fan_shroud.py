"""F1 fan shroud: a 40 mm fan on the RS01's back cap, the first prototype of "armor as
the shroud" (the builder, 2026-11-29).

The fan sits on the back of a plate behind the rear cap and blows forward onto the
cap (where the driver electronics are). The air spreads out across the cap, turns
at the skirt and runs forward along the housing in a 3 mm gap, leaving at the
skirt's front edge, just behind the knee's thigh-outer cup (z -14). The XT30 plug
and its cable leave through a slot in the skirt, open at the front so the shroud
slides on and off over a plugged-in cable.

Motor frame (rs01.py): z = 0 at the front face, the rear face at -28, the cap's
back at -36.5. Mounts with 3 x M3 x 12 into the rear holes at 80 / 200 / 320 deg
(the 280 deg hole sits beside the connector), heads at the bottom of counterbored
posts, reached with a hex key through the plate.

Fan: any standard 40 mm square fan, 10 or 20 mm thick (both test fans), flat on the
back face, held by two zip ties over diagonal corners; the corner holes (32 mm
square) also take M3 screws + nuts if you have long enough ones. (Rev 2, 2026-11-29:
no recess for the fan. The back face prints on the bed, so a recess's ceiling printed
over air: Creality Print flagged a "floating cantilever".)
Arrow on the fan's side pointing at the motor (it blows onto the cap).
"""

from __future__ import annotations

import math

import cadquery as cq

from humanoid_cad import rs01
from humanoid_cad.features import disc, ring, to_print
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, COUNTERBORE

MATERIAL = "ABS"  # it sits on the motor's back: the warmest place

# --- fan (standard 40 mm square fan) --------------------------------------------------
FAN, FAN_HOLE_SQ, FAN_OPEN_D = 40.0, 32.0, 38.0
POCKET = 40.6  # the fan's footprint + 0.3 mm each side (sets the zip-tie slots); no recess: see above
TIE_W, TIE_T = 4.4, 2.0  # zip-tie slot (ties up to ~3.6 x 1.2)

# --- shroud -------------------------------------------------------------------------------
PLENUM = 7.0  # air space between the cap's back and the plate
PLATE_T = 4.0
PLATE_Z = (rs01.Z_BACK - PLENUM - PLATE_T, rs01.Z_BACK - PLENUM)  # -47.5 .. -43.5
AIR_GAP, SKIRT_T = 3.5, 2.0  # air channel round the housing (about the fan's own area), skirt wall
SKIRT_IR = rs01.HOUSING_D / 2 + AIR_GAP  # 42.25
SKIRT_OR = SKIRT_IR + SKIRT_T  # 44.25
SKIRT_FRONT = -18.0  # 4 mm behind the knee's thigh-outer cup (z -14): the air's exit
CAP_CLEAR = rs01.CAP_D_STEP / 2 + 0.5  # nothing inside this radius beside the cap
CUP_BACK = -14.0  # the knee's thigh-outer cup ends here (knee_test.CUP_Z[0])

# --- mounting posts -------------------------------------------------------------------------
POST_ANGLES = (80.0, 200.0, 320.0)  # rear M3 holes, 120 deg apart, clear of the XT30 at 298
POST_D = 9.0
FLOOR_T = 4.0  # plastic under each M3 head: M3 x 12 -> 8 mm into the motor (rear holes take >= 9)
M3_SCREW = 12.0


def _slot(x: float, y: float, angle: float, z0: float, z1: float) -> cq.Solid:
  box = cq.Solid.makeBox(TIE_T, TIE_W, z1 - z0, cq.Vector(-TIE_T / 2, -TIE_W / 2, z0))
  return box.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), angle).translate(cq.Vector(x, y, 0))


def shroud_body() -> cq.Shape:
  """The shroud in the motor frame."""
  z_back, z_front = PLATE_Z
  r_bolt = rs01.BOLT_CIRCLE_D / 2
  body = disc(2 * SKIRT_OR, z_back, z_front)
  body = body.fuse(ring(2 * SKIRT_OR, 2 * SKIRT_IR, z_front - 0.01, SKIRT_FRONT))
  for a in POST_ANGLES:
    x, y = rs01.polar(r_bolt, a)
    body = body.fuse(disc(POST_D, z_front - 0.01, rs01.Z_REAR, x, y))
  # beside the cap: keep clear of its 64 mm step and 63 mm body
  body = body.cut(disc(2 * CAP_CLEAR, rs01.Z_BACK - 1.0, rs01.Z_REAR + 0.01))
  # fan (flat on the back face, which is the bed side): opening, corner holes, zip-tie slots over two diagonal corners
  body = body.cut(disc(FAN_OPEN_D, z_back - 1, z_front + 1))
  for sx in (-1, 1):
    for sy in (-1, 1):
      body = body.cut(disc(CLEAR["M3"], z_back - 1, z_front + 1, sx * FAN_HOLE_SQ / 2, sy * FAN_HOLE_SQ / 2))
  off_a, off_b = POCKET / 2 + 2.9, 13.5  # slot centres just outside the fan, either side of a corner
  for s in (1, -1):
    for x, y in ((s * off_a, s * off_b), (s * off_b, s * off_a)):
      body = body.cut(_slot(x, y, -45.0, z_back - 1, z_front + 1))  # long side across the tie's run
  # M3 posts: clearance through the floor, head counterbore from the back through the plate
  for a in POST_ANGLES:
    x, y = rs01.polar(r_bolt, a)
    body = body.cut(disc(CLEAR["M3"], rs01.Z_REAR - FLOOR_T - 1, rs01.Z_REAR + 1, x, y))
    body = body.cut(disc(COUNTERBORE["M3"], z_back - 1, rs01.Z_REAR - FLOOR_T, x, y))
  # XT30 plug + cable: slot through the skirt, open at the front
  slot_w = value("rs01.xt30_plug_width") + 2.0  # C2's +1 notch cleared the real plug; the 320 deg post sits just outside
  z0 = rs01.WINDOW_Z[0] - 4.0
  xt = cq.Solid.makeBox(30.0, slot_w, SKIRT_FRONT + 2.0 - z0, cq.Vector(CAP_CLEAR - 2.0, -slot_w / 2, z0))
  body = body.cut(xt.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), rs01.WINDOW_ANGLE))
  return body


def fan_shroud() -> Part:
  body = shroud_body()
  keepout = rs01.xt30_keepout(plug_w=value("rs01.xt30_plug_width"), reach=value("rs01.xt30_plug_reach"))
  m3_in = M3_SCREW - FLOOR_T
  notes = (
    f"Fan shroud for the RS01's back cap (knee test first). 3 x M3 x {M3_SCREW:.0f} into the rear holes at "
    f"{', '.join(f'{a:.0f}' for a in POST_ANGLES)} deg ({m3_in:.0f} mm of thread): drop each screw down its post and "
    "tighten with a 2.5 mm hex key through the plate. Line the skirt's slot up with the XT30 plug; the shroud slides on "
    "and off over a plugged-in cable. Any 40 mm fan (10 or 20 mm thick) sits flat on the back, arrow pointing "
    "at the motor, held by 2 zip ties over opposite corners (or M3 screws + nuts through its corner holes). "
    "Print plate-down (as exported), no supports."
  )
  return Part(
    "F1_fan_shroud", "Fan shroud on the RS01 back cap (40 mm fan)", MATERIAL, 1,
    to_print(body, flip=False, material=MATERIAL),
    assembled=body, lift=(0.0, 0.0, -1.0), min_gap=0.3,
    uses=("rear_m3",), hole_claims={"rear_m3": POST_ANGLES},
    keepouts=(("XT30 plug + cable", keepout),),
    notes=notes,
    extra={"m3_in": m3_in},
  )


def air_path_areas() -> dict[str, float]:
  """Cross-sections the air passes (mm^2), to see that nothing chokes the fan."""
  fan = math.pi * ((FAN_OPEN_D / 2) ** 2 - 9.0**2)  # the fan's annulus (hub ~18 mm)
  plenum = 2 * math.pi * rs01.CAP_D / 2 * PLENUM  # out past the cap's back edge
  gap = math.pi * (SKIRT_IR**2 - (rs01.HOUSING_D / 2) ** 2)  # along the housing
  exit_ = 2 * math.pi * SKIRT_IR * (CUP_BACK - SKIRT_FRONT)  # skirt edge -> knee cup
  return {"fan": round(fan), "plenum": round(plenum), "housing gap": round(gap), "exit": round(exit_)}

