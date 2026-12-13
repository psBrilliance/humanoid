"""The ROBSTRIDE 01 actuator: drawing constants + RobStride's official STEP model.

Motor frame (used by every part that touches an RS01):
  - axis on +Z, pointing OUT of the output flange; origin on the axis
  - z = 0 at the FRONT housing face (the output side)
      output face  z = +4.0   (rotating flange, Ø30)
      spigot face  z = +3.5   (fixed centring spigot, Ø43)
      rear face    z = -28.0  (flat mounting ring between Ø64 and Ø78.5)
      rear back    z = -36.5  (end of the rear cap)
  - angles are right-handed about +Z (counter-clockwise looking AT the output
    face), 0 deg through one of the three rear screw heads. In this frame the
    XT30 connector window is at ~298-300 deg (the drawing's "60 deg viewed from
    the rear"); all hole sets are symmetric so they read the same both ways.

Facts read from the STEP (2026-11-20): the 6 "rear" M3 holes are the same
through-bores as 6 of the 9 front holes (dia 2.5 tap drill over the whole
28 mm body, 1.5 mm dia 3.2 counterbore at the rear face) -- where the threads
are is not modelled, so test with a real screw. The front holes at the three
head angles are only 20 mm deep (the housing screws come in from the rear).

Constants come from the official drawing. `load()` imports the STEP, moves it
into the motor frame and `features()` re-measures everything from the B-rep so
tests can prove the constants and the model agree (tests/test_rs01.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache

import cadquery as cq

from humanoid_cad.fetch import ensure_step

# --- drawing constants (mm) -------------------------------------------------
HOUSING_D = 78.5
BODY_LEN = 28.0  # front face to rear face
OUTPUT_PROUD = 4.0  # output face above the front face
SPIGOT_D, SPIGOT_H = 43.0, 3.5
OUTPUT_D = 30.0
CAP_D_STEP, CAP_STEP_LEN, CAP_D, CAP_LEN = 64.0, 1.5, 63.0, 8.5  # rear cap behind the rear face
LENGTH = OUTPUT_PROUD + BODY_LEN + CAP_LEN  # 40.5

Z_OUTPUT, Z_SPIGOT, Z_FRONT, Z_REAR, Z_BACK = 4.0, 3.5, 0.0, -28.0, -36.5

BOLT_CIRCLE_D = 73.0  # both housing faces
FRONT_M3_ANGLES = tuple(range(0, 360, 40))  # 9 x M3, 8 mm deep
REAR_M3_ANGLES = (40, 80, 160, 200, 280, 320)  # 6 x M3
REAR_HEAD_ANGLES = (0, 120, 240)  # housing screw heads standing proud of the rear face
HEAD_D, HEAD_PROUD = 5.7, 3.0
M3_TAP_D = 2.5

OUTPUT_BOLT_D = 24.0  # the flange rotates; angles are where the STEP models it
OUTPUT_M4_ANGLES = tuple(range(30, 360, 60))  # 6 x M4 (STEP: 6.5 deep tap) -> use <= 6 mm engagement
OUTPUT_DOWEL_ANGLES = (0, 120, 240)  # 3 x dia 4 (+0.1/0), between M4s
OUTPUT_M4_TAP_DEPTH = 6.5
DOWEL_D = 4.0
RECESS_D, RECESS_DEPTH = 12.5, 5.1  # STEP: recess runs to z = -1.1

# XT30 window: drawing says 60 deg from a head (300 deg here); the STEP's cut-out
# centre measures 297.9 deg, so use the model's value for notches/keep-outs.
WINDOW_ANGLE = 298.0
WINDOW_Z = (-34.7, -29.5)  # 6.7 .. 1.5 mm behind the rear face
WINDOW_W = 15.0

# STEP placement (found from the model, asserted in features())
_STEP_AXIS_XY = (93.916, 79.997)
_STEP_Z_FRONT = -45.5


def polar(r: float, deg: float) -> tuple[float, float]:
  a = math.radians(deg)
  return (r * math.cos(a), r * math.sin(a))


@lru_cache(maxsize=1)
def load() -> cq.Solid:
  """The official RS01 model as one solid in the motor frame."""
  shape = cq.importers.importStep(str(ensure_step())).val()
  # STEP has the axis at (93.916, 79.997) along Z with the output toward -Z and
  # the front housing face at z = -45.5. Centre it, flip it (180 deg about X)
  # so +Z points out of the output, and put the front face at z = 0.
  m = shape.translate(cq.Vector(-_STEP_AXIS_XY[0], -_STEP_AXIS_XY[1], 0))
  m = m.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
  m = m.translate(cq.Vector(0, 0, _STEP_Z_FRONT))
  # Spin about Z so the rear screw head 60 deg from the connector window is at
  # 0 deg (heads are exact cylinders; the window's centre is only approximate).
  w = _window_angle(m)
  heads = _head_angles(m)
  if len(heads) != 3:
    raise RuntimeError(f"expected 3 rear screw heads in the RS01 model, found {len(heads)}")
  ref = min(heads, key=lambda a: abs(((a - (w + 60)) + 180) % 360 - 180))
  return m.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -ref)


def _head_angles(solid: cq.Shape) -> list[float]:
  """Angles of the three housing screw heads proud of the rear face."""
  out: list[float] = []
  for f in solid.Faces():
    if f.geomType() != "CYLINDER":
      continue
    c = f._geomAdaptor().Cylinder()
    p = c.Location()
    if 2.7 < c.Radius() < 3.0 and abs(math.hypot(p.X(), p.Y()) - BOLT_CIRCLE_D / 2) < 0.1:
      a = math.degrees(math.atan2(p.Y(), p.X())) % 360
      if all(abs(((a - b) + 180) % 360 - 180) > 1 for b in out):
        out.append(a)
  return out


def _window_angle(solid: cq.Shape) -> float:
  """Angle of the connector window: probe the rear-cap wall for empty space."""
  z = sum(WINDOW_Z) / 2
  r = (CAP_D / 2) - 0.4  # just inside the cap's outer wall
  empty = [a for a in range(360) if not solid.isInside(cq.Vector(*polar(r, a), z))]
  if not empty:
    raise RuntimeError("connector window not found in the RS01 model")
  # circular mean of the empty angles
  sx = sum(math.cos(math.radians(a)) for a in empty)
  sy = sum(math.sin(math.radians(a)) for a in empty)
  return math.degrees(math.atan2(sy, sx)) % 360


@dataclass
class Holes:
  """Axis-parallel cylinders found in the model, grouped by radius."""

  radius: float
  centres: list[tuple[float, float]] = field(default_factory=list)  # (r, angle deg)
  z_ranges: list[tuple[float, float]] = field(default_factory=list)


def features(solid: cq.Shape | None = None) -> dict:
  """Re-measure the motor from the B-rep (motor frame)."""
  s = solid if solid is not None else load()
  bb = s.BoundingBox()
  found: dict[float, Holes] = {}
  for f in s.Faces():
    if f.geomType() != "CYLINDER":
      continue
    c = f._geomAdaptor().Cylinder()
    d = c.Axis().Direction()
    if abs(abs(d.Z()) - 1) > 1e-6:
      continue
    p = c.Location()
    r = round(c.Radius(), 2)
    rad = math.hypot(p.X(), p.Y())
    ang = math.degrees(math.atan2(p.Y(), p.X())) % 360 if rad > 0.5 else 0.0
    fb = f.BoundingBox()
    h = found.setdefault(r, Holes(r))
    h.centres.append((round(rad, 3), round(ang, 2)))
    h.z_ranges.append((round(fb.zmin, 3), round(fb.zmax, 3)))
  return {
    "bbox": (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax),
    "cylinders": found,
    "window_angle": _window_angle(s),
  }


def holes_at(feat: dict, radius: float, ring_d: float, tol: float = 0.05) -> list[tuple[float, float, float, float]]:
  """Distinct holes of `radius` centred on the ring of diameter `ring_d`:
  [(angle deg, ring radius, zmin, zmax)], merged across a hole's faces."""
  h = feat["cylinders"].get(round(radius, 2))
  if h is None:
    return []
  out: dict[int, list] = {}
  for (rad, ang), (z0, z1) in zip(h.centres, h.z_ranges):
    if abs(rad - ring_d / 2) > tol:
      continue
    key = round(ang) % 360
    cur = out.setdefault(key, [ang, rad, z0, z1])
    cur[2], cur[3] = min(cur[2], z0), max(cur[3], z1)
  return sorted(tuple(v) for v in out.values())


# --- keep-out envelopes for clearance checks ---------------------------------
ROTOR_R = 15.25  # the output flange (r 15) spins inside the fixed spigot


@lru_cache(maxsize=1)
def static_body() -> cq.Shape:
  """The motor minus its rotating output flange: what a spinning part must clear."""
  rotor = cq.Solid.makeCylinder(ROTOR_R, 7.5, cq.Vector(0, 0, -3.0))
  return load().cut(rotor)


def output_disc() -> cq.Solid:
  """The ROTATING part above the fixed spigot face (z 3.5 .. 4.0, dia 30)."""
  return cq.Solid.makeCylinder(OUTPUT_D / 2, Z_OUTPUT - Z_SPIGOT, cq.Vector(0, 0, Z_SPIGOT))


def xt30_keepout(plug_w: float = 18.0, reach: float = 35.0) -> cq.Solid:
  """Space the XT30 plug + cable bend needs outside the window (estimate until
  the plug is measured; see measured.py)."""
  z0, z1 = Z_BACK - 1.0, Z_REAR
  box = cq.Solid.makeBox(reach, plug_w, z1 - z0, cq.Vector(CAP_D / 2 - 0.5, -plug_w / 2, z0))
  return box.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), WINDOW_ANGLE)
