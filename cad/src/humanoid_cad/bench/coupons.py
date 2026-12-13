"""Fit-test coupons: cheap prints that check the RS01 interface and the printer
before anything big is printed. Results go in docs/FITLOG.md.

  C1  tolerance coupon   clearance-hole, insert-bore, bearing-bore and centring-
                         post ladders; its outside edges (120 x 92) check printer scale
  C2  rear-face ring     6 x M3 + 3 screw-head pockets + XT30 notch (rear face)
  C3  front rings x3     spigot bores 43.2 / 43.4 / 43.6 + 9 x M3 (front face)
  C4  output disc        6 x M4 + 3 dowel holes + centring boss (output flange); also in PA6-CF (the cranks' seat)
  C5  PA6-CF20 fit plate  the features the PA6-CF rod parts rely on (2026-12-03): M5 / M4 clearance, M5 nut pockets,
                         M4 insert bores, sideways M5 tap pilots + clearance (as the yoke pivots / post prongs print);
                         its 90 x 70 outline and 14 mm wall check the shrink
"""

from __future__ import annotations

import math

import cadquery as cq

from humanoid_cad import rs01
from humanoid_cad.features import (
  chamfer_cone,
  disc,
  engrave,
  holes_on_circle,
  radial_slot,
  ring,
  to_print,
  v_notch,
)
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.rs01 import polar
from humanoid_cad.tolerances import CENTRE, CLEAR, PIN_LOCATE, SHRINK

RING_OD = 84.0
RING_T = 3.0  # thinner than the 3.5 mm spigot, so front rings never hit the output
REAR_RING_ID = 67.0


def c1_tolerance() -> Part:
  """Printer calibration coupon (no motor needed)."""
  x0, x1, y0, y1, t = -60.0, 60.0, -50.0, 42.0, 3.0
  s = cq.Solid.makeBox(x1 - x0, y1 - y0, t, cq.Vector(x0, y0, 0))
  xs = [-49 + 14 * k for k in range(8)]
  labels: list[tuple[str, float, float]] = []

  # Row A: clearance holes (through).
  for x, d in zip(xs, (3.2, 3.3, 3.4, 3.5, 4.3, 4.4, 4.5, 4.6)):
    s = s.cut(disc(d, -1, t + 1, x, 30))
    labels.append((f"{d:.1f}", x, 22))

  # Row B: heat-set insert bores in bosses (blind, from the top).
  for x, (d, depth) in zip(xs, ((3.5, 5), (3.6, 5), (3.9, 7), (4.0, 7), (4.1, 7), (5.5, 9), (5.6, 9), (5.7, 9))):
    s = s.fuse(disc(10.0, t, 12.0, x, 6))
    s = s.cut(disc(d, 12.0 - depth, 12.5, x, 6))
    labels.append((f"{d:.1f}", x, -3.5))

  # Row C: 608 bearing bores (22 mm OD bearing), through.
  for x, d in zip((-44, -14, 16), (21.9, 22.0, 22.1)):
    s = s.fuse(disc(28.0, t, 10.0, x, -28))
    s = s.cut(disc(d, -1, 11, x, -28))
    labels.append((f"{d:.1f}", x, -46.5))

  # Centring posts for the RS01 output recess (dia 12.5), 3 mm tall, chamfered tips.
  for y, d in zip((-15, -29, -43), (12.2, 12.3, 12.4)):
    post = disc(d, t, t + 2.5, 47, y).fuse(cq.Solid.makeCone(d / 2, d / 2 - 0.5, 0.5, cq.Vector(47, y, t + 2.5)))
    s = s.fuse(post)
    labels.append((f"{d:.1f}", 35.5, y))

  # Size check: the plate's own outside edges (drawn 120.0 x 92.0). The old
  # V-notch scale bar couldn't be measured: caliper jaws can't reach the points.

  for text, x, y in labels:  # all labels sit on the base plate, not the boss tops
    s = _engrave_plate(s, text, x, y, t)
  return Part(
    "C1_tolerance_coupon",
    "Tolerance coupon (holes, inserts, 608 bore, centring posts; 120 x 92 size check)",
    "PLA",
    1,
    to_print(s, flip=False),
    notes="Print with the settings you'll use for real parts. Record the best-fitting size of each ladder in FITLOG.md.",
  )


def _engrave_plate(s: cq.Shape, text: str, x: float, y: float, t: float) -> cq.Shape:
  """Engrave on the base plate (z = t) rather than the top of the tallest boss."""
  cut = (
    cq.Workplane("XY")
    .workplane(offset=t - 0.4)
    .center(x, y)
    .text(text, 3.0, 0.6, kind="bold", halign="center", valign="center")
    .val()
  )
  return s.cut(cut)


def c2_rear_ring(material: str = "PLA") -> Part:
  """Sits on the RS01 rear face around the cap: checks the 6 x M3 pattern, the
  screw-head pockets and the XT30 notch. Print it again in ABS to check the
  ABS shrink compensation (the ABS STL is scaled up as a whole, see to_print)."""
  k = 1.0  # geometry is nominal; shrink compensation happens at export
  z0, z1 = rs01.Z_REAR - RING_T, rs01.Z_REAR
  # Bore 67 (1.5 mm clear of the dia 64 cap step) so the dia 7 head pockets, whose
  # inner edge sits at r 33.0, break cleanly into the bore instead of leaving a
  # zero-thickness (or 0.2 mm, unprintable) sliver.
  body = ring(RING_OD, REAR_RING_ID, z0, z1)
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D * k, rs01.REAR_M3_ANGLES, CLEAR["M3"], z0 - 1, z1 + 1))
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D * k, rs01.REAR_HEAD_ANGLES, 7.0, z0 - 1, z1 + 1))
  notch_w = value("rs01.xt30_plug_width") + 1.0
  _check_notch_wall(notch_w, rs01.BOLT_CIRCLE_D * k / 2, CLEAR["M3"] / 2)
  body = body.cut(radial_slot(rs01.WINDOW_ANGLE, 30.0, RING_OD / 2 + 1, notch_w, z0 - 1, z1 + 1))
  # No index notch: the hole/head pattern repeats every 120 deg and the XT30 notch
  # already fixes the orientation. (An index notch at a head angle plus the head
  # pocket opening into the bore would cut the ring in two.)
  printed = to_print(body, flip=True, material=material)  # rear-face contact side on the bed
  # Flipping about X maps angle a -> -a; label the free arc at motor angle 20 deg.
  lx, ly = polar(40.0 * (1 + SHRINK[material]), -20.0)
  printed = engrave(printed, "REAR", lx, ly, size=2.6, depth=0.4, angle=-20 + 90)
  return Part(
    f"C2_rear_ring_{material}",
    f"Rear-face ring ({material})",
    material,
    1,
    printed,
    assembled=body,
    lift=(0.0, 0.0, -1.0),
    min_gap=0.3,
    uses=("rear_m3", "rear_heads"),
    notes="Lay it on the motor's rear face with the big notch at the XT30 connector: the 3 screw heads "
    "drop into their pockets, the 6 holes line up with the threaded holes, the plug fits the notch.",
  )


MIN_WALL = 0.8


def _check_notch_wall(notch_w: float, ring_r: float, hole_r: float) -> None:
  """The XT30 notch sits between the rear M3 holes at 280 and 320 deg; refuse a
  notch so wide it leaves a sliver (or nothing) beside a screw hole."""
  import math

  for a in rs01.REAR_M3_ANGLES:
    d = abs(((a - rs01.WINDOW_ANGLE) + 180) % 360 - 180)
    if d >= 90:
      continue
    wall = ring_r * math.sin(math.radians(d)) - hole_r - notch_w / 2
    if wall < MIN_WALL:
      raise ValueError(
        f"XT30 notch {notch_w:.1f} mm leaves {wall:.2f} mm beside the M3 hole at {a} deg "
        f"(min {MIN_WALL}); measure the plug (measured.py: rs01.xt30_plug_width)"
      )


def c3_front_ring(bore: float) -> Part:
  """Sits on the RS01 front face around the fixed spigot: finds the best spigot
  bore and checks the 9 x M3 front pattern."""
  z0, z1 = rs01.Z_FRONT, rs01.Z_FRONT + RING_T
  body = ring(RING_OD, bore, z0, z1)
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D, rs01.FRONT_M3_ANGLES, CLEAR["M3"], z0 - 1, z1 + 1))
  body = body.cut(chamfer_cone(bore / 2, 1.2, z0, into=+1))  # clears the R1 fillet at the spigot base
  body = body.cut(v_notch(0.0, RING_OD / 2, 2.0, 3.0, z0 - 1, z1 + 1))
  printed = to_print(body, flip=False)  # front-face contact side already on the bed
  printed = engrave(printed, f"{bore:.1f}", 0.0, -29.0, size=4.0, depth=0.4)
  return Part(
    f"C3_front_ring_{bore:.1f}",
    f"Front-face ring, spigot bore {bore:.1f}",
    "PLA",
    1,
    printed,
    assembled=body,
    lift=(0.0, 0.0, 1.0),
    min_gap=(bore - rs01.SPIGOT_D) / 2 - 0.01,
    uses=("front_m3",),
    notes="Drop over the spigot: the tightest one that seats flat without rocking sets the spigot bore.",
  )


def c4_output_disc(material: str = "PLA") -> Part:
  """Sits on the rotating output flange: checks 6 x M4, the dowel holes and the
  centring boss into the dia 12.5 recess."""
  # Shaped like the cranks' seat (leg/joint.py child_outer): a 1.5 mm contact ring that bears on the dia 30 output face
  # only, then a wider body 2 mm clear of the spigot. The old flat dia 29 disc left 0.25 mm of plastic outside each M4
  # hole: the slicer dropped it and the holes printed as open slots (the builder, 2026-12-05). Now that thin sliver is only
  # the 1.5 mm ring's (0.45 mm, as on the cranks; one line or a harmless slot); the body has 3.75 mm around each hole.
  # 1.5 + 4.5 = 6 mm under the heads: M4 x 12 -> 6 mm into the output, + washer 5.2 (thread measured >= 8 mm).
  contact_d, contact_h, body_d = 29.4, 1.5, 36.0
  z0, zc, z1 = rs01.Z_OUTPUT, rs01.Z_OUTPUT + contact_h, rs01.Z_OUTPUT + 6.0
  boss_d = rs01.RECESS_D - 2 * PIN_LOCATE  # 12.3: snug centring in the 12.5 recess
  body = disc(contact_d, z0, zc).fuse(disc(body_d, zc, z1))
  boss = disc(boss_d, z0 - 2.5, z0).fuse(cq.Solid.makeCone(boss_d / 2 - 0.5, boss_d / 2, 0.5, cq.Vector(0, 0, z0 - 3.0)))
  body = body.fuse(boss)
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_M4_ANGLES, CLEAR["M4"], z0 - 4, z1 + 1))
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_DOWEL_ANGLES, rs01.DOWEL_D + PIN_LOCATE, z0 - 4, z1 + 1))
  # Index notch in the body's rim midway between the M4 holes at 30 and 90 deg (at 0 deg it broke into a dowel hole).
  body = body.cut(v_notch(60.0, body_d / 2, 1.2, 2.0, zc, z1 + 1))
  printed = to_print(body, flip=True, material=material)  # boss up
  return Part(
    "C4_output_disc" if material == "PLA" else f"C4_output_disc_{material.replace('-', '')}",
    "Output-flange disc (6 x M4, dowels, centring boss)" + ("" if material == "PLA" else f", {material}: the cranks' seat"),
    material,
    1,
    printed,
    assembled=body,
    lift=(0.0, 0.0, 1.0),
    min_gap=(rs01.RECESS_D - boss_d) / 2 - 0.01,
    uses=("output_m4", "output_dowels"),
    notes="Boss into the output recess: it should centre without play and all 6 M4 holes line up.",
  )


def c5_pa6cf_fit() -> Part:
  """PA6-CF20 fit plate (2026-12-03, before the cranks, yokes and heel posts go to PA6-CF): every fit those parts
  rely on, printed with their settings, plus a shrink check (90 x 70 outline, 14 mm wall)."""
  from humanoid_cad.leg.ankle import teardrop

  mat = "PA6-CF"
  x0, x1, y0, y1, t = -45.0, 45.0, -35.0, 35.0, 3.0
  s = cq.Solid.makeBox(x1 - x0, y1 - y0, t, cq.Vector(x0, y0, 0))
  labels: list[tuple[str, float, float]] = []
  # Row A: through holes, vertical as the cranks print them: M5 clearance (rod-end pin), M4 clearance (output screws).
  for x, d in zip([-37.5 + 15 * k for k in range(6)], (5.3, 5.5, 5.7, 4.3, 4.5, 4.7)):
    s = s.cut(disc(d, -1, t + 1, x, 26))
    labels.append((f"{d:.1f}", x, 19))
  # Row B: M5 nut hex pockets (AF, 4.5 deep, as the crank / yoke trap their nuts) and M4 insert bores (heel post base).
  for x, af in zip((-36.0, -22.0, -8.0), (8.1, 8.3, 8.5)):
    s = s.fuse(disc(13.0, t, 9.0, x, 6))  # 13 across, 14 apart: touching bosses made a non-manifold seam
    hexd = af / math.cos(math.pi / 6)
    s = s.cut(cq.Workplane("XY").workplane(offset=9.0 - 4.5).center(x, 6).polygon(6, hexd).extrude(5.0).val())
    labels.append((f"{af:.1f}", x, -5))
  for x, d in zip((8.0, 22.0, 36.0), (5.4, 5.6, 5.8)):
    s = s.fuse(disc(10.0, t, 12.0, x, 6))
    s = s.cut(disc(d, 12.0 - 9.0, 12.5, x, 6))
    labels.append((f"{d:.1f}", x, -5))
  # Row C: a 14 mm wall with sideways holes (teardrop roof up), as the yoke's pivot pilots and the post's prongs print:
  # M5 tap pilots 4.0 / 4.2 / 4.4 (run an M5 in) and one M5 clearance 5.5 (an M5 must turn in it freely).
  s = s.fuse(cq.Solid.makeBox(x1 - x0 - 6.0, 8.0, 14.0 - t, cq.Vector(x0 + 3.0, -24.0, t)))
  for x, d in zip((-30.0, -10.0, 10.0, 30.0), (4.0, 4.2, 4.4, 5.5)):
    s = s.cut(teardrop(d, (x, -25.0, 8.5), (x, -15.0, 8.5), (0, 0, 1)))
    labels.append((f"{d:.1f}", x, -30))
  for text, x, y in labels:
    s = _engrave_plate(s, text, x, y, t)
  return Part(
    "C5_pa6cf_fit", "PA6-CF20 fit plate (M5 / M4 holes, M5 nut pockets, M4 insert bores, sideways M5 pilots; shrink check)",
    mat, 1, to_print(s, flip=False, material=mat),
    notes=("Print it with the exact PA6-CF settings the real parts will use (after the slicer's own temperature / flow "
           "calibration), flat as it comes. Then: calipers on the outline (90.0 x 70.0) and the wall's height (14.0); M5 and "
           "M4 screws through row A (the right one slides through with no play to speak of); an M5 nut pressed into each "
           "hex (snug, doesn't fall out); an M4 heat-set insert melted into each bore (goes in straight, holds); an M5 screw "
           "run into each sideways pilot (cuts a firm thread without splitting the wall) and through the 5.5 (turns freely). "
           "Report the winners: they set the PA6-CF holes and shrink before the cranks / yokes / posts are printed."),
  )


def ring_ladder_608(bores=(22.1, 22.2, 22.3), material: str = "ABS") -> Part:
  """608 press-fit ladder in the real parts' material: three through-bores in 9 mm bosses
  (taller than the 7 mm bearing), chamfered both ends, labelled on the base plate."""
  t, h, pitch, boss = 2.0, 9.0, 34.0, 30.0
  w = pitch * (len(bores) - 1) + boss + 6
  s = cq.Solid.makeBox(w, boss + 14, t, cq.Vector(-w / 2, -boss / 2 - 11, 0))
  xs = [(i - (len(bores) - 1) / 2) * pitch for i in range(len(bores))]
  for x in xs:
    s = s.fuse(disc(boss, t, h, x, 0))
  for x, d in zip(xs, bores):
    s = s.cut(disc(d, -1, h + 1, x, 0))
    for z, into in ((0.0, 1), (h, -1)):  # bed side (elephant foot) and top: 0.5 mm lead-in
      s = s.cut(chamfer_cone(d / 2, 0.5, z, into).translate(cq.Vector(x, 0, 0)))
    s = _engrave_plate(s, f"{d:.1f}", x, -boss / 2 - 5, t)
  return Part(
    "L4_608_rings", f"608 bearing ring ladder ({' / '.join(f'{d:.1f}' for d in bores)}, {material})", material, 1,
    to_print(s, flip=False, material=material),
    notes="Print on the same plate as the knee, same settings. Press a 608 into each ring by hand or in the vice: the best "
          "is the tightest one that goes in fully with a firm squeeze, no hammer, and doesn't fall out. Record it in FITLOG.md.",
  )


def build() -> list[Part]:
  return [
    c1_tolerance(),
    c2_rear_ring("PLA"),
    c2_rear_ring("ABS"),
    *(c3_front_ring(b) for b in (43.0 + 2 * CENTRE - 0.2, 43.0 + 2 * CENTRE, 43.0 + 2 * CENTRE + 0.2)),
    c4_output_disc(),
    c4_output_disc("PA6-CF"),
    c5_pa6cf_fit(),
  ]
