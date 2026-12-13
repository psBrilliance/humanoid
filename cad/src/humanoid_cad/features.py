"""Small reusable CadQuery building blocks (mm)."""

from __future__ import annotations

import math

import cadquery as cq

from humanoid_cad.rs01 import polar

ORIGIN, X, Y, Z = cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), cq.Vector(0, 1, 0), cq.Vector(0, 0, 1)


def ring(od: float, id_: float, z0: float, z1: float) -> cq.Solid:
  """Annulus between heights z0 and z1."""
  outer = cq.Solid.makeCylinder(od / 2, z1 - z0, cq.Vector(0, 0, z0))
  return outer.cut(cq.Solid.makeCylinder(id_ / 2, z1 - z0, cq.Vector(0, 0, z0))) if id_ > 0 else outer


def disc(d: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> cq.Solid:
  return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0))


def holes_on_circle(ring_d: float, angles, d: float, z0: float, z1: float) -> cq.Shape:
  """Union of axis-parallel cylinders (to cut) at `angles` on a bolt circle."""
  cyls = [disc(d, z0, z1, *polar(ring_d / 2, a)) for a in angles]
  return cq.Compound.makeCompound(cyls)


def chamfer_cone(r_small: float, size: float, z_face: float, into: int) -> cq.Solid:
  """A 45-degree cone to cut a bore-edge chamfer at the face z_face.
  `into` = +1 if the material lies above z_face (chamfer goes up), -1 if below."""
  if into > 0:
    return cq.Solid.makeCone(r_small + size, r_small, size, cq.Vector(0, 0, z_face))
  return cq.Solid.makeCone(r_small, r_small + size, size, cq.Vector(0, 0, z_face - size))


def radial_slot(angle: float, r0: float, r1: float, width: float, z0: float, z1: float) -> cq.Solid:
  """Box from radius r0 to r1 at `angle`, `width` wide (tangential), to cut a notch."""
  box = cq.Solid.makeBox(r1 - r0, width, z1 - z0, cq.Vector(r0, -width / 2, z0))
  return box.rotate(ORIGIN, Z, angle)


def v_notch(angle: float, r_edge: float, depth: float, width: float, z0: float, z1: float) -> cq.Solid:
  """Triangular index notch cut into an outer edge at `angle`."""
  pts = [(r_edge + 1.0, -width / 2), (r_edge - depth, 0.0), (r_edge + 1.0, width / 2)]
  prism = cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0).val()
  return prism.rotate(ORIGIN, Z, angle)


def engrave(solid: cq.Shape, text: str, x: float, y: float, size: float, depth: float = 0.5, angle: float = 0.0) -> cq.Shape:
  """Cut `text` into the top face of `solid` (highest z), centred at (x, y)."""
  ztop = solid.BoundingBox().zmax
  t = (
    cq.Workplane("XY")
    .workplane(offset=ztop - depth)
    .center(x, y)
    .transformed(rotate=(0, 0, angle))
    .text(text, size, depth + 0.2, kind="bold", halign="center", valign="center")
    .val()
  )
  return solid.cut(t)


LABEL_FONT = "DejaVu Sans"


def _label_text(text: str, size: float, depth: float, mirror: bool) -> cq.Shape:
  t = cq.Workplane("XY").text(text, size, depth, kind="bold", halign="center", valign="center", font=LABEL_FONT).val()
  return t.mirror("YZ") if mirror else t


def label_part(solid: cq.Shape, text: str, sizes=(7.0, 6.0, 5.0, 4.0), depth: float = 0.6, floor: float = 0.8,
               margin: float = 1.0, keepout: cq.Shape | None = None) -> tuple[cq.Shape, str]:
  """The builder's rule (2026-12-07): every printed part carries its part number where there's room. Engrave `text` (bold,
  `depth` deep) into the part AS PRINTED (z >= 0): an upward flat face first, then an upright flat side wall (letters
  standing up), then the bed face (mirrored, so it reads from below). A spot qualifies when the text's box plus `margin`
  lies wholly on that face (no hole, insert or edge in it) with at least `floor` of material behind the engraving.
  `keepout` (print frame): where the text must not go (a stop face, a clamping face). Biggest size first, faces by
  area, spots nearest the face's centre. Returns (solid, where), where = e.g.
  "the top face (z 12.0), 7 mm text", or "" if there's no room."""
  Z = cq.Vector(0, 0, 1)
  faces = [f for f in solid.Faces() if f.geomType() == "PLANE"]
  groups = (
    ("top", sorted((f for f in faces if f.normalAt().z > 0.999), key=lambda f: -f.Area())),
    ("side", sorted((f for f in faces if abs(f.normalAt().z) < 1e-3), key=lambda f: -f.Area())),
    ("bed", [f for f in faces if f.normalAt().z < -0.999 and abs(f.Center().z) < 1e-6]),
  )
  for size in sizes:
    for kind, fs in groups:
      t0 = _label_text(text, size, 1.0, mirror=kind == "bed")
      tb = t0.BoundingBox()
      ox, oy = (tb.xmin + tb.xmax) / 2, (tb.ymin + tb.ymax) / 2  # text centre in its own plane
      for f in fs:
        n, c = f.normalAt(), f.Center()
        if kind == "side":
          xd = Z.cross(n).normalized()  # reads left to right seen from outside, letters upright
          planes = [(xd, Z, n)]
        else:
          X, Y = cq.Vector(1, 0, 0), cq.Vector(0, 1, 0)
          planes = [(X, Y, n), (Y, X * -1 if kind == "top" else X, n)]  # along x, or turned 90 deg
        for xd, yd, nn in planes:
          w, h = tb.xlen + 2 * margin, tb.ylen + 2 * margin
          if f.Area() < w * h:
            continue
          us = [(v.toTuple()) for v in f.Vertices()]
          pu = [(cq.Vector(*q) - c).dot(xd) for q in us]
          pv = [(cq.Vector(*q) - c).dot(yd) for q in us]
          if not pu or max(pu) - min(pu) < w or max(pv) - min(pv) < h:
            continue
          step = max(0.75, min(2.0, min(max(pu) - min(pu), max(pv) - min(pv)) / 15))
          nu, nv = int((max(pu) - min(pu) - w) // step) + 1, int((max(pv) - min(pv) - h) // step) + 1
          spots = [(min(pu) + w / 2 + i * step, min(pv) + h / 2 + j * step) for i in range(nu) for j in range(nv)]
          spots.sort(key=lambda q: q[0] ** 2 + q[1] ** 2)
          for u, v in spots[:3000]:
            o = c + xd * u + yd * v
            pl = cq.Plane(origin=o, xDir=xd, normal=nn)
            rect = cq.Face.makeFromWires(cq.Workplane(pl).rect(w, h).val())
            if rect.cut(f).Area() > 1e-3:  # leaves the face or overlaps a hole in it
              continue
            if keepout is not None and cq.Workplane(pl).rect(w, h).extrude(0.5, both=True).val().intersect(keepout).Volume() > 1e-6:
              continue
            under = cq.Workplane(pl).rect(w, h).extrude(-(depth + floor)).val()
            if under.cut(solid).Volume() > 1e-3:  # not enough material behind the engraving
              continue
            tp = cq.Plane(origin=o - nn * depth - xd * ox - yd * oy, xDir=xd, normal=nn)
            if kind == "bed":  # mirrored text: build it flat, mirror, then place
              t = _label_text(text, size, depth + 0.2, mirror=True).translate(cq.Vector(-ox, -oy, -0.2))
              t = t.translate(o) if xd.x > 0.5 else t.rotate(cq.Vector(0, 0, 0), Z, 90).translate(o)
            else:
              t = cq.Workplane(tp).text(text, size, depth + 0.2, kind="bold", halign="center", valign="center",
                                        font=LABEL_FONT).val()
            return solid.cut(t), f"the {kind} face ({'z' if kind != 'side' else 'wall at z'} {o.z:.1f}), {size:.0f} mm text"
  return solid, ""


def to_print(solid: cq.Shape, flip: bool, material: str = "PLA") -> cq.Shape:
  """Place a part on the bed: optionally flip it 180 deg about X, then rest it on
  z = 0. XY is kept (the motor axis stays at the origin; the slicer centres it).
  Flipping about X maps a motor-frame angle a to -a. Materials that shrink
  (ABS) are scaled up uniformly so the cooled part comes out nominal -- turn
  OFF any shrink compensation in the slicer for those files."""
  from humanoid_cad.tolerances import SHRINK

  s = solid.rotate(ORIGIN, X, 180) if flip else solid
  k = 1 + SHRINK.get(material, 0.0)
  if k != 1:
    s = s.scale(k)
  return s.translate(cq.Vector(0, 0, -s.BoundingBox().zmin))


def deg_between(a: float, b: float) -> float:
  return abs(((a - b) + 180) % 360 - 180)


def chord(r: float, deg: float) -> float:
  return 2 * r * math.sin(math.radians(deg) / 2)
