"""L4 knee test: every part is printable and fits the RS01; the joint moves freely
between its stops; the axle stack really lets the nut clamp the bearing."""

import pytest

from humanoid_cad import checks
from humanoid_cad.leg import knee_test as k

PARTS = k.build()


@pytest.mark.parametrize("part", PARTS, ids=[p.name for p in PARTS])
def test_part(part, motor, feat):
  problems = checks.solid_problems(part.print_solid) + checks.bed_problems(part.print_solid)
  problems += checks.fit_problems(part, motor)[0] + checks.hole_problems(part, feat)
  assert not problems, problems


def test_axle_stack():
  """Head on the 8 mm plate, then the 1.5 mm boss, then the 7 mm race: the 16 mm
  shoulder must end inside the race (so the nut clamps the race, not the shoulder)
  with at least 6 mm of the race on the shoulder."""
  plate = k.TI_Z[1] - k.TI_Z[0]
  boss = k.BOSS_Z[1] - k.BOSS_Z[0]
  on_shoulder = k.SHOULDER_L - plate - boss
  assert 6.0 <= on_shoulder < k.BEARING_W
  # the boss faces the race exactly where the shin's pocket puts it
  assert k.BOSS_Z[0] == k.SI_Z[1]


def test_rotating_gaps_by_design():
  assert k.SO_Z[0] - k.RING_Z[1] == pytest.approx(k.GAP_MOVING)  # shin hub vs the motor ring
  assert k.TI_Z[0] - k.SI_Z[1] == pytest.approx(k.GAP_MOVING)  # shin inner vs thigh inner


def test_assembly_moves_between_the_stops():
  problems, lines, info = k.assembly_report(step=2.0)
  assert not problems, problems
  assert info["stops"]["straight"][1] == ["shin inner -> stop straight"]
  assert info["stops"]["bent"][1] == ["shin inner -> stop bent"]


def test_xt30_points_up_the_thigh():
  import math

  from humanoid_cad import rs01

  a = (rs01.WINDOW_ANGLE + k.SPIN) % 360
  assert abs(a - 90) < 20, f"XT30 at {a} deg in F (90 = straight up)"
  assert math.isclose(k.SPIN % 40, 0)
