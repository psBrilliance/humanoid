"""Automated checks run on every build (and by the tests).

  solid    valid single solid with volume
  bed      rests on z = 0 and fits a 290 mm cube (300 mm bed minus brim)
  stl      exported mesh is watertight with consistent winding (imported designs: repaired first)
  fit      (motor-mating parts) no overlap with the official RS01 model, and
           once lifted 0.3 mm off its seat the part keeps >= its required gap
           -- this catches any pocket, bore or notch that's too tight
  holes    the RS01 hole sets the part relies on match the STEP model
           (counts + every hole within 0.05 mm of where the drawing puts it)
"""

from __future__ import annotations

import cadquery as cq
import trimesh

from humanoid_cad import rs01
from humanoid_cad.part import Part
from humanoid_cad.rs01 import polar

BED = 290.0
LIFT = 0.3
HOLE_TOL = 0.05

# hole-set key -> (modelled radius in the STEP, bolt-circle dia, drawing angles)
HOLE_SETS = {
  "front_m3": (1.25, rs01.BOLT_CIRCLE_D, rs01.FRONT_M3_ANGLES),
  "rear_m3": (1.6, rs01.BOLT_CIRCLE_D, rs01.REAR_M3_ANGLES),
  "rear_heads": (2.84, rs01.BOLT_CIRCLE_D, rs01.REAR_HEAD_ANGLES),
  "output_m4": (1.65, rs01.OUTPUT_BOLT_D, rs01.OUTPUT_M4_ANGLES),
  "output_dowels": (2.0, rs01.OUTPUT_BOLT_D, rs01.OUTPUT_DOWEL_ANGLES),
}


def solid_problems(shape: cq.Shape) -> list[str]:
  out = []
  if not shape.isValid():
    out.append("not a valid solid")
  n = len(shape.Solids())
  if n != 1:
    out.append(f"{n} solids (expected 1)")
  if shape.Volume() <= 0:
    out.append("no volume")
  return out


def exact_bbox(shape: cq.Shape) -> tuple[float, float, float, float, float, float]:
  """Bounding box from the exact geometry. cq's BoundingBox() switches to the
  (coarser) mesh once a shape has been tessellated, e.g. by an STL export --
  the audit measured zmin 0.000 -> -0.013 on the same solid -- so checks must
  not depend on call order."""
  from OCP.Bnd import Bnd_Box
  from OCP.BRepBndLib import BRepBndLib

  box = Bnd_Box()
  BRepBndLib.AddOptimal_s(shape.wrapped, box, False, False)
  return box.Get()  # xmin, ymin, zmin, xmax, ymax, zmax


def bed_problems(shape: cq.Shape) -> list[str]:
  x0, y0, z0, x1, y1, z1 = exact_bbox(shape)
  out = []
  if abs(z0) > 1e-3:
    out.append(f"not resting on the bed (zmin {z0:.3f})")
  for axis, size in (("x", x1 - x0), ("y", y1 - y0), ("z", z1 - z0)):
    if size > BED:
      out.append(f"{axis} {size:.1f} mm exceeds {BED:.0f}")
  return out


def mesh_bodies(m: trimesh.Trimesh) -> int:
  """Connected components (union-find over shared vertices; trimesh's split()
  needs networkx/scipy, which this env doesn't carry)."""
  import numpy as np

  parent = np.arange(len(m.vertices))

  def find(i: int) -> int:
    while parent[i] != i:
      parent[i] = parent[parent[i]]
      i = parent[i]
    return i

  for a, b, c in m.faces:
    ra = find(a)
    parent[find(b)] = ra
    parent[find(c)] = ra
  return len({find(v) for v in np.unique(m.faces)})


def stl_problems(path, shape: cq.Shape | None = None) -> list[str]:
  """Re-read the STL from disk: watertight, consistent, ONE body, and the same
  size as the exact model (catches unit/scale/axis mix-ups in export)."""
  m = trimesh.load(str(path), force="mesh")
  out = []
  if not m.is_watertight:
    out.append("STL not watertight")
  if not m.is_winding_consistent:
    out.append("STL winding inconsistent")
  n = mesh_bodies(m)
  if n != 1:
    out.append(f"STL has {n} separate bodies")
  if shape is not None:
    x0, y0, z0, x1, y1, z1 = exact_bbox(shape)
    want = (x1 - x0, y1 - y0, z1 - z0)
    if any(abs(a - b) > 0.05 for a, b in zip(m.extents, want)):
      out.append(f"STL size {tuple(round(v, 3) for v in m.extents)} != model {tuple(round(v, 3) for v in want)}")
  return out


def step_problems(path, shape: cq.Shape) -> list[str]:
  """Re-import the STEP from disk and compare it with the in-memory part:
  valid single solid, same volume, and no geometric difference (a mirrored or
  shifted export shows up as a difference volume)."""
  s = cq.importers.importStep(str(path)).val()
  out = []
  if not s.isValid() or len(s.Solids()) != 1:
    out.append(f"STEP re-import: valid={s.isValid()} solids={len(s.Solids())}")
  if abs(s.Volume() - shape.Volume()) > 1e-4 * shape.Volume():
    out.append(f"STEP volume {s.Volume():.2f} != model {shape.Volume():.2f}")
  try:
    diff = s.cut(shape).Volume() + shape.cut(s).Volume()
  except ValueError:  # OCC can fail outright cutting a shape by its own re-import (H8, 2026-12-06): sample instead
    diff = float("inf")
  if diff > 1e-3 * max(shape.Volume(), 1.0) + 0.05:
    # Imported third-party solids (the Jetson case) can defeat the boolean itself: cutting a shape by its own
    # re-import then returns the whole shape (diff = 2 x volume). Fall back to point sampling, which still
    # catches a mirrored or shifted export.
    bad = sampled_mismatch(s, shape)
    if bad:
      out.append(f"STEP differs from the model by {diff:.2f} mm^3 ({bad} sampled points disagree)" if diff != float("inf")
                 else f"STEP differs from the model ({bad} sampled points disagree; the boolean failed)")
  return out


def sampled_mismatch(a: cq.Shape, b: cq.Shape, n: int = 1500, seed: int = 0) -> int:
  """Points in the shared bounding box that one shape contains and the other doesn't."""
  import numpy as np

  x0, y0, z0, x1, y1, z1 = exact_bbox(b)
  pts = np.random.default_rng(seed).uniform((x0, y0, z0), (x1, y1, z1), size=(n, 3))
  return sum(a.isInside(cq.Vector(*p), 1e-4) != b.isInside(cq.Vector(*p), 1e-4) for p in pts)


def repair_stl(path) -> None:
  """Close the hairline gaps an imported STEP leaves in its tessellation (faces that don't share exact vertices):
  merge vertices to 0.01 mm, drop degenerate faces, fill the small holes left, fix winding, rewrite the file.
  Only for parts that ask for it (Part.extra["repair_stl"]); own parts must export watertight as they are."""
  m = trimesh.load(str(path), force="mesh")
  m.merge_vertices(digits_vertex=5)
  m.update_faces(m.nondegenerate_faces())
  m.remove_unreferenced_vertices()
  trimesh.repair.fill_holes(m)
  trimesh.repair.fix_winding(m)
  m.export(str(path))


def fit_problems(part: Part, motor: cq.Shape) -> tuple[list[str], dict]:
  if part.assembled is None:
    return [], {}
  out: list[str] = []
  lx, ly, lz = part.lift
  # Measure overlap 0.01 mm off the seat: exactly coincident contact faces give
  # zero-thickness boolean "overlaps" (numerical noise); real penetration doesn't vanish.
  eps = 0.01
  seated = part.assembled.translate(cq.Vector(lx * eps, ly * eps, lz * eps))
  overlap = seated.intersect(motor).Volume()
  lifted = part.assembled.translate(cq.Vector(lx * LIFT, ly * LIFT, lz * LIFT))
  gap = lifted.distance(motor)
  need = min(part.min_gap, LIFT) - 0.005
  info = {"overlap_mm3": overlap, "lifted_gap_mm": gap}
  if overlap > 1e-3:
    out.append(f"overlaps the motor by {overlap:.3f} mm^3")
  if gap < need:
    out.append(f"too tight: {gap:.3f} mm gap once lifted {LIFT} mm (needs >= {need + 0.005:.2f})")
  for name, zone in part.keepouts:
    v = seated.intersect(zone).Volume()
    if v > 1e-3:
      out.append(f"blocks the {name} ({v:.1f} mm^3 inside its keep-out)")
  if part.rotating_gap is not None:
    g = part.assembled.distance(rs01.static_body())
    info["rotating_gap_mm"] = g
    if g < part.rotating_gap - 0.005:
      out.append(f"spinning part only {g:.2f} mm from the motor's fixed body (needs >= {part.rotating_gap})")
  return out, info


def hole_set_error(feat: dict, key: str) -> tuple[int, int, float]:
  """(expected count, found count, worst position error mm) for one hole set."""
  r, ring_d, angles = HOLE_SETS[key]
  found = rs01.holes_at(feat, r, ring_d)
  pts = [polar(rad, ang) for ang, rad, *_ in found]
  worst = 0.0
  for a in angles:
    ex, ey = polar(ring_d / 2, a)
    d = min(((x - ex) ** 2 + (y - ey) ** 2) ** 0.5 for x, y in pts) if pts else float("inf")
    worst = max(worst, d)
  return len(angles), len(found), worst


def hole_problems(part: Part, feat: dict) -> list[str]:
  """(a) the drawing constants agree with the STEP, and (b) the PART'S OWN
  geometry has a hole/pocket coaxial (<= HOLE_TOL) with every motor hole it
  claims -- measured on the part, not taken from the constants that drew it."""
  out = []
  axes = _part_axes(part.assembled) if part.assembled is not None else []
  for key in part.uses:
    n_exp, n_found, worst = hole_set_error(feat, key)
    if n_found != n_exp:
      out.append(f"{key}: STEP has {n_found} holes, drawing {n_exp}")
    elif worst > HOLE_TOL:
      out.append(f"{key}: drawing vs STEP off by {worst:.3f} mm")
    r, ring_d, angles = HOLE_SETS[key]
    claimed = part.hole_claims.get(key, angles) if part.hole_claims else angles
    motor = {round(a) % 360: polar(rad, a) for a, rad, *_ in rs01.holes_at(feat, r, ring_d)}
    for a in claimed:
      mx, my = motor[round(a) % 360]
      d = min((((x - mx) ** 2 + (y - my) ** 2) ** 0.5 for x, y in axes), default=float("inf"))
      if d > HOLE_TOL:
        out.append(f"{key}: no hole in the part over the motor's hole at {a:.0f} deg (nearest {d:.2f} mm)")
  return out


def _part_axes(shape: cq.Shape) -> list[tuple[float, float]]:
  """Axes (x, y) of the part's Z-parallel cylindrical faces (its holes and pockets)."""
  out = []
  for f in shape.Faces():
    if f.geomType() != "CYLINDER":
      continue
    c = f._geomAdaptor().Cylinder()
    if abs(abs(c.Axis().Direction().Z()) - 1) < 1e-6:
      p = c.Location()
      out.append((p.X(), p.Y()))
  return out


def ceilings(shape: cq.Shape, min_z: float = 0.2) -> list[tuple[float, float]]:
  """Flat downward-facing faces above the bed, (height, area) largest first: areas that
  print over air. Small ones are normal (a hole's ceiling, a bearing lip); a big one
  means a recess opening toward the bed (F1 rev 1's fan pocket)."""
  out = []
  for f in shape.Faces():
    if f.geomType() == "PLANE" and f.normalAt().z < -0.99 and f.Center().z > min_z:
      out.append((round(f.Center().z, 2), round(f.Area(), 1)))
  return sorted(out, key=lambda r: -r[1])


ISLAND_STEP = 0.6  # mm between the layers compared (three 0.2 mm layers)


def islands(shape: cq.Shape, step: float = ISLAND_STEP) -> list[tuple[float, float, float, float, float]]:
  """Regions that start in mid-air when the piece prints as it lies (z up from the bed): a region of a layer that comes
  no closer than one step sideways (45 deg) to anything in the layer below. (z, xmin, xmax, ymin, ymax) each.
  H11 (2026-12-10) passed every other check and still needed supports: its trough walls start 8 mm off the bed."""
  bb = shape.BoundingBox()
  out, prev, z = [], None, bb.zmin + 0.3
  while z < bb.zmax:
    slab = cq.Solid.makeBox(bb.xlen + 20, bb.ylen + 20, 0.05, cq.Vector(bb.xmin - 10, bb.ymin - 10, z))
    cur = shape.intersect(slab).Solids()
    if prev:
      below = cq.Compound.makeCompound(prev)
      for r in cur:
        if r.distance(below) > step * 1.05:
          rb = r.BoundingBox()
          out.append((round(z, 1), rb.xmin, rb.xmax, rb.ymin, rb.ymax))
    prev, z = cur, z + step
  return out


def island_problems(part: Part) -> list[str]:
  """A piece that would start in mid-air fails unless its builder says it prints with supports (extra["supports"],
  told in its notes)."""
  if part.extra.get("supports"):
    return []
  found = islands(part.print_solid)
  if not found:
    return []
  z, x0, x1, y0, y1 = found[0]
  return [f"starts in mid-air at z {z} (x {x0:.0f}..{x1:.0f}, y {y0:.0f}..{y1:.0f}){' + more' if len(found) > 1 else ''}: "
          "needs supports (redesign, or say so: extra['supports'] + notes)"]
