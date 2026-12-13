"""A printed stand-in for the knee's shoulder bolt and its nut (the builder, 2026-11-29:
"just curious" while the real ones are in the mail).

Same envelope as the real ISO 7379 8 x 16 M6 (knee_test.SHOULDER_L etc.): an 8 mm
shoulder 16 long through L4b and the 608's inner race, then an M6 x 1 thread and a
10 mm nut that clamps the inner race. The head is a 10 mm hex (wrench) instead of
the real round head with a 4 mm key socket, because a printed socket strips.

The threads are real M6 x 1 (ISO 60 deg profile) with printing clearance: the bolt is
0.15 mm under on the radius, the nuts 0.15 ("snug") and 0.30 ("loose", one corner
cut flat) over. So the printed nut should also fit the real bolt, and the real nut
the printed bolt.

For hand checks and the slow powered knee swing (Robot Lab "Knee swing": the axle sees
~30 N at most). Printed upright, the layers stack along the bolt, so it is weakest across
them (bending at the shoulder / thread joint): no heat soaks or strength tests on it.
Print upright, head down, 0.12 mm layers, 100% infill, with the nuts beside it.
"""

from __future__ import annotations

import math

import cadquery as cq

from humanoid_cad.features import to_print
from humanoid_cad.leg import knee_test as k
from humanoid_cad.part import Part

MATERIAL = "ABS"  # what's loaded for the knee; PLA works too (0.5% shrink is nothing at this size)

PITCH, MAJOR = 1.0, 6.0  # M6 coarse
H = math.sqrt(3) / 2 * PITCH  # the 60 deg thread's fundamental triangle
DEPTH = 5 * H / 8  # ISO basic thread depth (crest flat P/8, root flat P/4)
BOLT_CLEAR = 0.15  # radial: printed bolt thread under nominal
NUT_CLEAR = {"snug": 0.15, "loose": 0.30}  # radial: printed nut thread over nominal

SHOULDER_D = 7.9  # 608 bore and L4b's hole are 8.0 / 8.2; printed outsides come out a touch big
HEAD_AF, HEAD_H = 10.0, k.HEAD_H  # 10 mm wrench
THREAD_L = 11.0  # the real one has 11.25
TIP_CHAMFER = 0.8
NUT_AF, NUT_H = k.NUT_AF, k.NUT_H


def _hex(af: float, z0: float, h: float) -> cq.Shape:
  return cq.Workplane("XY").workplane(offset=z0).polygon(6, af / math.cos(math.pi / 6)).extrude(h).val()


def helix_thread(r_major: float, z0: float, z1: float, inset: float) -> cq.Solid:
  """The thread's ridge (or, for a nut, its groove) swept along a right-hand helix that
  starts at angle 0 at z = z0 - PITCH and runs past z1: an ISO trapezoid from r_major
  (flat P/8) in to r_major - DEPTH (P - P/4 wide), then straight in by `inset` so it
  overlaps the core. Callers set the core's radius 0.02 off the trapezoid's base: OCC's
  booleans quietly fail (empty or untouched result) when the turns nearly touch or
  the base lies exactly on the core's surface."""
  r_min = r_major - DEPTH
  crest, root = PITCH / 8, PITCH / 4
  w = PITCH - root
  c = z0 - PITCH  # profile centred on the helix's start
  pts = [(r_min - inset, c - w / 2), (r_min, c - w / 2), (r_major, c - crest / 2),
         (r_major, c + crest / 2), (r_min, c + w / 2), (r_min - inset, c + w / 2)]
  helix = cq.Wire.makeHelix(PITCH, (z1 - z0) + 2 * PITCH, r_min, center=cq.Vector(0, 0, z0 - PITCH))
  wire = cq.Wire.makePolygon([cq.Vector(r, 0, z) for r, z in pts], close=True)
  return cq.Solid.sweep(wire, [], helix, makeSolid=True, isFrenet=True)


def helix_bolt_groove(r_major: float, z0: float, z1: float, out: float = 0.5, past: float = 0.05) -> cq.Solid:
  """The space between an external thread's turns, swept like helix_thread: the root flat
  (P/4) at r_major - DEPTH, flanks at 60 deg carried `past` beyond the crest radius (so
  they cross the blank's surface instead of ending on it), then straight out by `out`."""
  r_min = r_major - DEPTH
  t = math.tan(math.radians(30))
  half_root, half_out = PITCH / 8, PITCH / 8 + (DEPTH + past) * t
  c = z0 - PITCH
  pts = [(r_min, c - half_root), (r_major + past, c - half_out), (r_major + out, c - half_out),
         (r_major + out, c + half_out), (r_major + past, c + half_out), (r_min, c + half_root)]
  helix = cq.Wire.makeHelix(PITCH, (z1 - z0) + 2 * PITCH, r_min, center=cq.Vector(0, 0, z0 - PITCH))
  wire = cq.Wire.makePolygon([cq.Vector(r, 0, z) for r, z in pts], close=True)
  return cq.Solid.sweep(wire, [], helix, makeSolid=True, isFrenet=True)


def bolt_body(shoulder_l: float = k.SHOULDER_L) -> cq.Shape:
  """Printed bolt, upright: head on the bed (z 0..5.5), shoulder, then the thread to the tip. shoulder_l:
  16 for the knee's ISO 7379 8 x 16; longer for the push-rod ankle's pin (the builder 2026-11-30: a printed backup
  of the long bolt + nut; fit and hand checks only, the ankle pin carries the robot's weight)."""
  z_sh = HEAD_H
  z_th = z_sh + shoulder_l
  z_tip = z_th + THREAD_L
  r_maj = MAJOR / 2 - BOLT_CLEAR
  body = _hex(HEAD_AF, 0.0, HEAD_H)
  body = body.fuse(cq.Solid.makeCylinder(SHOULDER_D / 2, shoulder_l + 0.01, cq.Vector(0, 0, z_sh - 0.01)))
  # a plain rod at the crest radius, its tip chamfered 45 deg to below the root (so it
  # starts in a nut), then the groove cut out of it (OCC fuses a helix sweep unreliably;
  # cutting one out of a simple solid works)
  # The thread is always cut at the 8 x 16's height and slid up: cut higher, the helix's STEP export drifts
  # (an 8 x 30 came back 317 mm^3 off; 2026-11-30).
  z_ref = z_sh + k.SHOULDER_L
  r_tip = r_maj - DEPTH - 0.3
  z_ch = z_ref + THREAD_L - (r_maj - r_tip)
  blank = cq.Solid.makeCylinder(r_maj, z_ch - (z_ref - 0.5), cq.Vector(0, 0, z_ref - 0.5)).fuse(
    cq.Solid.makeCone(r_maj, r_tip, z_ref + THREAD_L - z_ch, cq.Vector(0, 0, z_ch))).clean()
  thread = blank.cut(helix_bolt_groove(r_maj, z_ref, z_ref + THREAD_L))
  if z_th != z_ref:
    thread = thread.moved(cq.Location(cq.Vector(0, 0, z_th - z_ref)))
  del z_tip
  return body.fuse(thread).clean()


def nut_body(clear: float, mark: bool = False) -> cq.Shape:
  """Printed M6 nut, 10 mm across flats, countersunk both faces; `mark` cuts one corner flat."""
  r_maj = MAJOR / 2 + clear
  r_bore = r_maj - DEPTH + 0.02  # just past the groove's base (no coincident faces)
  body = _hex(NUT_AF, 0.0, NUT_H)
  body = body.cut(helix_thread(r_maj, -1.0, NUT_H + 1.0, inset=0.6))  # groove first: bore-then-groove fails
  body = body.cut(cq.Solid.makeCylinder(r_bore, NUT_H + 2, cq.Vector(0, 0, -1)))
  for z, d in ((0.0, 1), (NUT_H, -1)):  # 90 deg countersinks, to the thread's major + 0.4
    r0 = r_maj + 0.4
    cone = cq.Solid.makeCone(r0, 0.0, r0, cq.Vector(0, 0, z - 0.01 * d), cq.Vector(0, 0, d))
    body = body.cut(cone)
  if mark:
    corner = NUT_AF / 2 / math.cos(math.pi / 6)
    body = body.cut(cq.Solid.makeBox(2.0, 4.0, NUT_H + 2, cq.Vector(corner - 0.9, -2.0, -1)))
  return body.clean()


def bolt_in_knee() -> cq.Shape:
  """The printed bolt where it sits in the knee test (frame F): head on L4b's inside face."""
  return bolt_body().rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180).translate(cq.Vector(0, 0, k.TI_Z[1] + HEAD_H))


def parts() -> list[Part]:
  out = [Part(
    "L4e_printed_bolt", "Knee test: printed shoulder bolt (M6 x 1, hand checks + slow swing)", MATERIAL, 1,
    to_print(bolt_body(), flip=False, material=MATERIAL),
    notes=(f"Stand-in for the ISO 7379 8 x 16 M6 until the real one arrives. Same fit: {SHOULDER_D} shoulder through L4b "
           "and the 608, M6 x 1 thread, 10 mm hex head (wrench). Print upright, head down, 0.12 mm layers, 100% infill, "
           "with the nuts beside it. If the shoulder is tight in the bearing, roll it on fine sandpaper. "
           "Fine for hand checks and the slow knee swing; no heat soaks or strength tests on it."),
  )]
  for i, (name, c) in enumerate(NUT_CLEAR.items()):
    body = nut_body(c, mark=(name == "loose")).translate(cq.Vector(14.0 * (i + 1), 0, 0))  # side by side on the bed
    out.append(Part(
      f"L4f_printed_nut_{name}", f"Knee test: printed M6 nut, {name} (+{c:.2f} mm)", MATERIAL, 1,
      to_print(body, flip=False, material=MATERIAL),
      notes=(f"M6 x 1 nut, 10 mm across flats, thread {c:.2f} mm over nominal on the radius"
             + (" (one corner cut flat = the loose one)." if name == "loose" else ".")
             + " Try both on the printed bolt and keep the one that turns by hand without wobbling; "
             "Wednesday, try it on the real bolt too. Print flat, 0.12 mm layers, 100% infill."),
    ))
  return out


def long_bolt_parts(shoulder_l: float, tag: str) -> list[Part]:
  """A printed stand-in for a longer ISO 7379 8 x <shoulder_l> M6 + its nut (the snug fit), for fit checks."""
  name = f"{tag}_printed_bolt_8x{shoulder_l:.0f}"
  bolt = Part(name, f"Printed shoulder bolt 8 x {shoulder_l:.0f} M6 (fit/hand checks only)", MATERIAL, 1,
              to_print(bolt_body(shoulder_l), flip=False, material=MATERIAL),
              notes=(f"Stand-in for an ISO 7379 8 x {shoulder_l:.0f} M6 until the steel one arrives: fit and hand checks only, "
                     "never walking (it carries the robot's weight; printed upright it splits along its layers in bending). "
                     "Print upright, head down, 0.12 mm layers, 100% infill."))
  nut = Part(f"{tag}_printed_nut", "Printed M6 nut, snug (+0.15 mm)", MATERIAL, 1,
             to_print(nut_body(NUT_CLEAR["snug"]).translate(cq.Vector(16.0, 0, 0)), flip=False, material=MATERIAL),
             notes="M6 x 1 nut, 10 mm across flats; print flat, 0.12 mm layers, 100% infill.")
  return [bolt, nut]
