"""F1 fan shroud: printable, seats on the RS01's rear face on its three M3 holes,
clears the XT30 plug, and leaves the knee test (static parts and the shin's whole
swing) alone, with the 4 mm air exit in front of the skirt."""

import pytest

from humanoid_cad import checks
from humanoid_cad.leg import fan_shroud as fs
from humanoid_cad.leg import knee_test as k


@pytest.fixture(scope="module")
def part():
  return fs.fan_shroud()


def test_part(part, motor, feat):
  problems = checks.solid_problems(part.print_solid) + checks.bed_problems(part.print_solid)
  problems += checks.fit_problems(part, motor)[0] + checks.hole_problems(part, feat)
  assert not problems, problems


def test_screws_and_air():
  assert fs.M3_SCREW - fs.FLOOR_T <= 9.0 - 1.0  # rear holes take >= 9 mm by hand (FITLOG)
  a = fs.air_path_areas()
  assert min(a["housing gap"], a["exit"], a["plenum"]) >= 0.9 * a["fan"], a  # nothing chokes the fan


def test_clears_the_knee():
  sh = k._rot(fs.shroud_body(), k.SPIN)
  static, moving = k.scene()
  for name, s in static.items():
    if name != "motor":  # it seats on the motor's rear face
      assert sh.intersect(s).Volume() < 1e-3, name
  assert sh.distance(static["thigh outer"]) >= 3.0  # the air's exit
  for q in (k.Q_STRAIGHT, 50.0, k.Q_BENT):
    for name, s in moving.items():
      assert sh.distance(k.shin_pose(s, q)) >= 5.0, (name, q)
  assert sh.intersect(k.xt30_f()).Volume() < 1e-3


def test_nothing_big_prints_over_air(part):
  """Only small ceilings (the 3 screw counterbores, ~22 mm2 each); rev 1's fan recess
  on the bed side left 483 mm2 hanging 2 mm over air."""
  c = checks.ceilings(part.print_solid)
  assert not c or c[0][1] < 40.0, c[:3]
