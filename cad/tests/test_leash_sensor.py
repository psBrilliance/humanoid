"""The leash sensor (leg/leash_sensor.py): pieces, printing, and that the sim pulls where the swivel is. The swivel's
stops and its clearance to the hip are leash_sensor.report() (slow: `./cad/run build leash-sensor`, or
`python -m humanoid_cad.leg.leash_sensor`)."""
import re
from pathlib import Path

import pytest

from humanoid_cad import checks
from humanoid_cad.leg import leash_sensor as S

BED = 300.0


@pytest.mark.parametrize("name", ["p4_upper", "p4_lower", "p5_c", "p6_a", "p7", "p8", "p9"])
def test_pieces_single_valid(name):
  s = getattr(S, name)()
  assert s.isValid() and len(s.Solids()) == 1


def test_parts_fit_the_bed_and_print_without_supports():
  for p in S.build():
    bb = p.print_solid.BoundingBox()
    assert bb.xlen < BED and bb.ylen < BED and bb.zlen < BED, p.name
    assert not checks.island_problems(p), (p.name, checks.island_problems(p))
    assert not [c for c in checks.ceilings(p.print_solid) if c[1] > 20.0], (p.name, checks.ceilings(p.print_solid))


def test_brackets_are_one_part_turned_over():
  """The lower bracket is the upper one turned upside down: one STL, printed twice."""
  up, lo = S.p4_upper().BoundingBox(), S.p4_lower().BoundingBox()
  assert (up.xlen, up.ylen, up.zlen) == pytest.approx((lo.xlen, lo.ylen, lo.zlen), abs=0.01)
  assert lo.zmin == pytest.approx(S.Z_LO, abs=0.01) and up.zmax == pytest.approx(S.Z_HI, abs=0.01)
  assert S.p4_upper().intersect(S.p4_lower()).Volume() < 1e-2


def test_the_sim_pulls_at_the_swivel():
  """sim/src/humanoid/tasks/leash.py's LEASH_MOUNT is this pivot (torso frame)."""
  src = (Path(__file__).resolve().parents[2] / "sim/src/humanoid/tasks/leash.py").read_text()
  m = re.search(r"^LEASH_MOUNT = \(([^)]*)\)", src, re.M)
  sim = tuple(float(v) for v in m[1].split(","))
  assert sim == pytest.approx(S.pivot_in_torso(), abs=5e-4)


def test_everything_stays_above_the_hips_plugs():
  """Outboard of the pelvis nothing of the hip rises above z 106.5 (the roll plug); the brackets start above it."""
  assert S.p4_lower().BoundingBox().zmin > 108.5
