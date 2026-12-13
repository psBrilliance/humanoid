"""The RIGHT leg (2026-12-09, for the Dec 20 two-leg goal): leg D's parts mirrored.

The robot's right leg is the left leg mirrored through its centre plane (leg/layout.py), so every printed piece is
the mirror image of leg D's. The motors can't be mirrored, but they don't need to be: the RS01 is mirror-symmetric
about the plane through its axis and its XT30 window (rs01.py angles: front M3 every 40 deg, rear M3 40/80/160/200/
280/320, rear heads 0/120/240, output M4 30 + 60k, dowels 0/120/240, window ~300: all map to themselves under
theta -> 240 - theta). So a mirrored piece lands on a real motor's holes with the plug where the mirrored piece expects
it. The checks prove it per piece: each mirrored piece is put on the motor reflected through that plane
(MOTOR_MIRROR) and gets the same fit, clearance, keep-out and hole checks as the left one.

Part numbers get an R (H1 -> H1R) and are engraved after mirroring (build.py), so they read the right way round.
Only what one leg needs: no spares, no printed stand-ins for the metal axles and rods, no bench pelvis stub
(the pelvis carries both hips' yaw motors and 6808s).
"""

from __future__ import annotations

import math
from dataclasses import replace

import cadquery as cq

from humanoid_cad import checks
from humanoid_cad.part import Part

# code -> pieces for ONE right leg (leg D's builders carry spares in their counts)
RIGHT = {"T1": 1, "T2": 1, "T3": 1, "T4D": 1,  # thigh
         "D1": 1, "D2": 1, "D3": 1,  # shin
         "D4": 1, "D5": 1, "D6": 1, "D7": 1, "D8": 1, "D9a": 1, "D9b": 1,  # ankle + foot
         "D10": 2, "D11": 2, "D15": 1, "D16": 1,  # PA6-CF rod-path pieces
         "H1": 1, "H2": 1, "H3": 1, "H4": 1, "H5": 1, "H6": 1, "H7": 1, "H11": 1}  # hip (the pelvis replaces H8-H10)

SYM_DEG = 120.0  # the RS01's mirror plane: through its axis at 120 / 300 deg (the XT30 window)
_N = (math.cos(math.radians(SYM_DEG + 90)), math.sin(math.radians(SYM_DEG + 90)), 0.0)  # that plane's normal


def motor_mirror(s: cq.Shape) -> cq.Shape:
  """A shape in the motor frame reflected through the motor's own mirror plane."""
  return s.mirror(cq.Vector(*_N), cq.Vector(0, 0, 0))


def _reflect(v) -> tuple[float, float, float]:
  d = sum(a * b for a, b in zip(v, _N))
  return tuple(a - 2 * d * b for a, b in zip(v, _N))


def mirror_angle(a: float) -> float:
  return (2 * SYM_DEG - a) % 360


def bed_mirror(s: cq.Shape) -> cq.Shape:
  """Mirror image of a piece as it lies on the bed (x -> -x about its own middle): same face down, z unchanged."""
  bb = s.BoundingBox()
  return s.mirror("YZ", cq.Vector((bb.xmin + bb.xmax) / 2, 0, 0))


def self_symmetric(s: cq.Shape, n: int = 500) -> bool:
  """The piece is its own mirror image (x or y flipped about its middle): leg D's spare prints the same."""
  bb = s.BoundingBox()
  flips = (s.mirror("YZ", cq.Vector((bb.xmin + bb.xmax) / 2, 0, 0)), s.mirror("XZ", cq.Vector(0, (bb.ymin + bb.ymax) / 2, 0)))
  return any(checks.sampled_mismatch(f, s, n=n) == 0 for f in flips)


def mirror_part(p: Part, qty: int) -> Part:
  code, rest = p.name.split("_", 1)
  same = self_symmetric(p.print_solid)
  extra = {k: v for k, v in p.extra.items() if k in ("repair_stl", "supports", "no_label")}
  if "label_keepout" in p.extra:
    extra["label_keepout"] = bed_mirror_with(p.extra["label_keepout"], p.print_solid)
  extra["mirror_of"] = code
  extra["self_symmetric"] = same
  return replace(
    p, name=f"{code}R_{rest}", title=f"{p.title} (RIGHT leg)", qty=qty,
    print_solid=bed_mirror(p.print_solid),
    assembled=motor_mirror(p.assembled) if p.assembled is not None else None,
    lift=_reflect(p.lift) if p.lift is not None else None,
    hole_claims=({k: tuple(mirror_angle(a) for a in v) for k, v in p.hole_claims.items()} if p.hole_claims else None),
    keepouts=tuple((name, motor_mirror(z)) for name, z in p.keepouts),
    notes=(f"Mirror of {code} (leg D, the left leg)"
           + (": it is its own mirror image, so a spare left one works as well" if same else "")
           + ". " + p.notes),
    extra=extra)


def bed_mirror_with(shape: cq.Shape, ref: cq.Shape) -> cq.Shape:
  """Mirror a helper shape (a label keep-out) the same way bed_mirror mirrors `ref`."""
  bb = ref.BoundingBox()
  return shape.mirror("YZ", cq.Vector((bb.xmin + bb.xmax) / 2, 0, 0))


def mirror(left: list[Part]) -> list[Part]:
  """The right-hand twins of whichever RIGHT parts are in `left` (built, not yet labelled), in RIGHT's order."""
  by_code = {p.name.split("_", 1)[0]: p for p in left}
  return [mirror_part(by_code[c], q) for c, q in RIGHT.items() if c in by_code]


def build() -> list[Part]:
  """Every right-hand part (the build makes them with their left parts: targets leg and hip)."""
  from humanoid_cad.leg import ankle, hip, thigh

  left = thigh.build() + ankle.build() + hip.build()
  missing = sorted(set(RIGHT) - {p.name.split("_", 1)[0] for p in left})
  if missing:
    raise RuntimeError(f"right leg: no left part for {missing}")
  return mirror(left)
