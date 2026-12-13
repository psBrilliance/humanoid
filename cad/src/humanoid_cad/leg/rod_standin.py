"""Printed stand-ins for the ankle's push-rods until the steel parts arrive (the builder 2026-11-30: rods and bolts due
Wednesday; "smaller layer size with 100 infill in the mean time", as the printed shoulder bolt).

Each rod is ONE printed piece: a flat bar with an eye at each end at the CAD's exact centre distance (no jam-nut
adjustment), and a printed ball in each eye. The ball goes in the way real non-swaged rod ends are built: two loading
slots on one face of the eye, as wide as the ball; slide the ball in edge-on (its bore across), push it down to the
middle, turn it 90 deg so the bore is upright. It can only come out the same way, and the pin through it stops that.

Sizes copy the SI5T/K rod end the CAD was checked with: head 18 across (the eye), ball 8 wide with a 5.5 bore, the
eye 6 wide so the head tilts ~12 deg before it meets a washer or cheek. The bar (8 x 6, edges chamfered) stays inside
the rod envelope the clearance checks use (radius 4.5). Fit and slow tests with the foot in the air only: the steel
rods carry the walking loads (~260 N, 360 N under shoves).
"""

from __future__ import annotations

import math

import cadquery as cq

from humanoid_cad.features import to_print
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR

MATERIAL = "ABS"  # the crank end sits ~18 mm off a motor's face; PLA would do for a day of air tests
BALL_D, BALL_W = 12.0, 8.0  # sphere, truncated to 8 wide (the real ball's width: the forks and yokes are made for it)
BORE = CLEAR["M5"]  # 5.5
FIT = 0.15  # radial, ball in the eye's spherical seat
EYE_R, EYE_W = 9.0, 6.0  # the real head: 18 across; 6 wide, centred on the ball
SLOT_W = BALL_W + 0.3  # the two loading slots
BAR_W, BAR_CH = 8.0, 1.5  # the bar: 8 wide x EYE_W thick, long edges chamfered (corners inside r 4.5)


def ball_body() -> cq.Shape:
  """The ball, on its flat face: a 12 mm sphere cut to 8 wide, a 5.5 bore with small chamfers."""
  s = cq.Solid.makeSphere(BALL_D / 2, cq.Vector(0, 0, 0), angleDegrees1=-90, angleDegrees2=90)
  cut = cq.Workplane("XY").box(BALL_D + 2, BALL_D + 2, BALL_W, centered=True).val()
  ball = s.intersect(cut)
  bore = cq.Solid.makeCylinder(BORE / 2, BALL_W + 2, cq.Vector(0, 0, -BALL_W / 2 - 1))
  ch = [cq.Solid.makeCone(BORE / 2 + 0.4, BORE / 2, 0.4, cq.Vector(0, 0, z), cq.Vector(0, 0, d))
        for z, d in ((-BALL_W / 2 - 0.001, 1), (BALL_W / 2 + 0.001, -1))]
  for c in ch:
    bore = bore.fuse(c)
  return ball.cut(bore).translate(cq.Vector(0, 0, BALL_W / 2))


def _eye_cuts(cx: float) -> cq.Shape:
  """The spherical seat (centre at mid-thickness) and the two loading slots on the top face, across the bar."""
  zc = EYE_W / 2
  seat = cq.Solid.makeSphere(BALL_D / 2 + FIT, cq.Vector(cx, 0, zc), angleDegrees1=-90, angleDegrees2=90)
  r_slot = BALL_D / 2 + FIT + 0.2
  slots = cq.Workplane("XY").box(SLOT_W, 2 * r_slot, EYE_W, centered=(True, True, False)).val().translate(cq.Vector(cx, 0, zc))
  return seat.fuse(slots)


def rod_body(length: float) -> cq.Shape:
  """Flat on the bed (z 0..EYE_W): eyes at x = 0 and x = length (pins along z), the bar between."""
  eyes = [cq.Solid.makeCylinder(EYE_R, EYE_W, cq.Vector(x, 0, 0)) for x in (0.0, length)]
  half_w, t, c = BAR_W / 2, EYE_W, BAR_CH
  pts = [(-half_w + c, 0), (half_w - c, 0), (half_w, c), (half_w, t - c), (half_w - c, t), (-half_w + c, t), (-half_w, t - c),
         (-half_w, c)]
  bar = cq.Workplane("YZ").polyline(pts).close().extrude(length).val()
  body = eyes[0].fuse(eyes[1]).fuse(bar)
  for x in (0.0, length):
    body = body.cut(_eye_cuts(x))
  return body.clean()


def lengths() -> dict[str, float]:
  """Centre-to-centre at the ankle's neutral pose, from the CAD (ankle.rod_length)."""
  from humanoid_cad.leg import ankle as A
  from humanoid_cad.leg import calf as C

  c0 = C.crank_angle(0.0, 0.0)
  return {"outboard": round(A.rod_length(0.0, 0.0, c0, -1), 1), "inboard": round(A.rod_length(0.0, 0.0, c0, +1), 1)}


def parts(prefix: str = "D") -> list[Part]:
  L = lengths()
  common = ("Print flat as it comes, no supports, 0.12 mm layers, 100% infill. Balls: slide one in edge-on through the "
            "two slots (its bore across the bar), push it to the middle, turn it 90 deg (bore upright): it should turn "
            "and tilt freely with no rattle. Tight: reprint the balls at 99% or 98% scale; loose: 101%. Stand-in until "
            "the steel rods and rod ends arrive (Wednesday): fit checks and slow moves with the foot in the air only, "
            "never standing or walking.")
  out = []
  for i, (side, motor, other) in enumerate((("outboard", "the calf (upper) ankle motor", "D15"),
                                            ("inboard", "the lower ankle motor", "D16")), start=17):
    out.append(Part(f"{prefix}{i}_printed_rod_{side}_{L[side]:.0f}", f"Printed push-rod, {side} ({L[side]:.1f} mm centres)",
                    MATERIAL, 1, to_print(rod_body(L[side]), flip=False, material=MATERIAL),
                    notes=f"From {motor}'s crank ({other}) to the {side} heel post's yoke. {common}",
                    extra={"length": L[side]}))
  out.append(Part(f"{prefix}19_printed_rod_ball", "Printed rod-end ball (12 mm sphere, 8 wide, 5.5 bore) x 4", MATERIAL, 4,
                  to_print(ball_body(), flip=False, material=MATERIAL),
                  notes="Four for the two rods (print 6: two spares). On its flat face, 0.12 mm layers, 100% infill. "
                        "See the printed rods' notes for fitting and scaling."))
  return out


def check() -> list[str]:
  """Problems: the ball must fit through the slots edge-on and be held once turned; the bar inside r 4.5."""
  out = []
  if SLOT_W < BALL_W + 0.2:
    out.append("loading slots narrower than the ball")
  lip = math.sqrt((BALL_D / 2 + FIT) ** 2 - (EYE_W / 2) ** 2)  # the seat's radius at the eye's faces
  if lip > BALL_D / 2 - 0.3:
    out.append(f"the eye's lip ({lip:.2f}) holds the ball by less than 0.3 mm")
  corner = max(math.hypot(BAR_W / 2, EYE_W / 2 - BAR_CH), math.hypot(BAR_W / 2 - BAR_CH, EYE_W / 2))
  if corner > 4.5:
    out.append(f"the bar reaches {corner:.2f} from the rod's axis (the clearance checks assume 4.5)")
  ball, rod = ball_body(), rod_body(80.0)
  for name, s in (("ball", ball), ("rod", rod)):
    if not s.isValid() or len(s.Solids()) != 1:
      out.append(f"{name}: not one valid solid")
  # the ball sits in the seat with FIT all round: place it and check it doesn't touch the eye
  seated = ball.translate(cq.Vector(0, 0, EYE_W / 2 - BALL_W / 2))
  if rod.intersect(seated).Volume() > 1e-3:
    out.append("the ball overlaps the eye when seated")
  # edge-on, at the top of the slots: inside the slot band, so it can go in
  edge = ball.translate(cq.Vector(0, 0, -BALL_W / 2)).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90)
  bb = edge.BoundingBox()
  if bb.xlen > SLOT_W - 0.05:
    out.append(f"edge-on the ball is {bb.xlen:.2f} wide, the slots {SLOT_W:.2f}")
  return out
