"""The rover's chassis (humanoid_cad/rover/chassis.py): wheels and caster on one floor, robot.toml's placeholders
equal to the CAD's numbers, the Jetson case's constants equal to its STEP, and the whole rover with nothing
overlapping (the same check the build runs)."""

import tomllib
from pathlib import Path

import pytest

from humanoid_cad.rover import chassis as c

ROBOT_TOML = Path(__file__).resolve().parents[2] / "rover" / "robot.toml"


def test_wheels_and_caster_share_the_floor():
  L = c.layout()
  assert L.axis_z - L.wheel_d / 2 == pytest.approx(0.0)
  assert c.Z_UNDER - c.CASTER_DROP == pytest.approx(0.0)  # V1's underside is the caster's mounting face
  assert 4.0 <= L.t1 <= 9.0


def test_robot_toml_placeholders_are_the_cads_numbers():
  """Until a value is calibrated (listed in robot.toml's `measured`), it must be what the CAD draws."""
  d = tomllib.loads(ROBOT_TOML.read_text())
  measured = set(d.get("measured", []))
  L = c.layout()
  if "drive.track_width_m" not in measured:
    assert d["drive"]["track_width_m"] == pytest.approx(L.track / 1000, abs=5e-4)
  if "drive.wheel_diameter_m" not in measured:
    assert d["drive"]["wheel_diameter_m"] == pytest.approx(L.wheel_d / 1000, abs=5e-4)
  for name, (xyz, rpy) in c.sensor_poses(L).items():
    if f"sensors.{name}" not in measured:
      assert d["sensors"][name]["xyz"] == pytest.approx(list(xyz), abs=1e-3), name
      assert d["sensors"][name]["rpy"] == pytest.approx(list(rpy), abs=1e-2), name


def test_jetson_case_constants_match_its_step():
  from humanoid_cad.bench import jetson_case

  if not jetson_case.STEP_PATH.exists():
    pytest.skip("the Jetson case STEP isn't downloaded (cad/vendor/jetson_case)")
  top, bottom = jetson_case.halves()
  a, b = top.BoundingBox(), bottom.BoundingBox()
  assert (min(a.xmin, b.xmin), max(a.xmax, b.xmax)) == pytest.approx(c.CASE_X, abs=0.06)
  assert (min(a.ymin, b.ymin), max(a.ymax, b.ymax)) == pytest.approx(c.CASE_Y, abs=0.06)
  assert (min(a.zmin, b.zmin), max(a.zmax, b.zmax)) == pytest.approx(c.CASE_Z, abs=0.06)
  assert set(jetson_case.SCREW_XY) == set(c.CASE_SCREWS)
  assert jetson_case.SPLIT_Z == c.CASE_INSERT_TOP


def test_mega_sits_under_v2_clear_of_the_case_screws():
  L = c.layout()
  for mx, my in c.MEGA_HOLES_MIL:
    x, y = c.mega_xy(mx * 0.0254, my * 0.0254)
    assert -77.34 < x < -24.0 and -50.8 < y < 50.8
  for cx, cy in c.CASE_SCREWS:
    x, y = c.case_to_rover(L, cx, cy)
    assert abs(y) - 6.3 / 2 > 50.8  # the counterbores miss the board's edge


def test_jetson_screws_reach_4mm_into_the_case_inserts():
  L = c.layout()
  head = L.z2_under + L.case_screw_cb
  insert = L.z2_top + (c.CASE_INSERT_TOP - c.CASE_Z[0])
  assert head + 40.0 - insert == pytest.approx(4.0)
  assert c.T2 - L.case_screw_cb >= 2.5  # deck left under the head


def test_the_whole_rover_fits():
  problems, lines = c.report()
  assert problems == [], problems
