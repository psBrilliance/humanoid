"""Part numbers engraved by the build (features.label_part, the builder's rule 2026-12-07)."""
import cadquery as cq

from humanoid_cad.features import label_part


def test_label_goes_on_the_top_face():
  box = cq.Solid.makeBox(40, 30, 10)
  s, where = label_part(box, "H6")
  assert where.startswith("the top face (z 10.0), 7 mm")
  assert s.isValid() and len(s.Solids()) == 1 and 0 < box.Volume() - s.Volume() < 40
  assert abs(s.BoundingBox().zmax - box.BoundingBox().zmax) < 1e-5  # cut in, nothing added


def test_label_avoids_holes_and_falls_back_to_a_wall():
  plate = cq.Solid.makeBox(16, 16, 12)
  for x in (4, 8, 12):
    for y in (4, 8, 12):
      plate = plate.cut(cq.Solid.makeCylinder(1.5, 14, cq.Vector(x, y, -1)))  # top and bed riddled with holes
  _s, where = label_part(plate, "H10")
  assert where.startswith("the side face")


def test_no_room_and_keepout():
  tiny = cq.Solid.makeBox(4, 4, 4)
  s, where = label_part(tiny, "H10")
  assert where == "" and s.Volume() == tiny.Volume()
  box = cq.Solid.makeBox(40, 30, 10)
  _s, where = label_part(box, "H6", keepout=cq.Solid.makeBox(50, 40, 2, cq.Vector(-5, -5, 9)))  # top is off limits
  assert not where.startswith("the top face")
