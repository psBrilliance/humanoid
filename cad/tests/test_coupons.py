"""Every fit-test piece is a valid, printable single solid that fits the RS01."""

import pytest

from humanoid_cad import checks
from humanoid_cad.bench import coupons

PARTS = coupons.build()


@pytest.mark.parametrize("part", PARTS, ids=[p.name for p in PARTS])
def test_coupon(part, motor, feat):
  problems = checks.solid_problems(part.print_solid) + checks.bed_problems(part.print_solid)
  problems += checks.fit_problems(part, motor)[0] + checks.hole_problems(part, feat)
  assert not problems, problems


def test_hole_check_catches_a_misplaced_hole(motor, feat):
  """The audit found the old hole check only compared constants. A part whose
  holes are drawn 0.5 mm off must now fail."""
  import cadquery as cq

  p = coupons.c2_rear_ring("PLA")
  p.assembled = p.assembled.translate(cq.Vector(0.5, 0, 0))
  assert any("no hole in the part" in s for s in checks.hole_problems(p, feat))


def test_bed_check_ignores_meshing(tmp_path):
  """Same verdict before and after the part has been tessellated (STL export)."""
  import cadquery as cq

  s = coupons.c2_rear_ring("PLA").print_solid
  before = checks.bed_problems(s)
  cq.exporters.export(s, str(tmp_path / "x.stl"))
  assert checks.bed_problems(s) == before == []


def test_notch_guard_refuses_a_too_wide_plug():
  with pytest.raises(ValueError):
    coupons._check_notch_wall(22.0, 36.5, 1.7)
