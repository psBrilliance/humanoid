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
  assert jetson_case.SPLIT_Z == c.CASE_SPLIT


def test_mega_sits_under_v2_clear_of_the_case_screws():
  L = c.layout()
  for mx, my in c.MEGA_HOLES_MIL:
    x, y = c.mega_xy(mx * 0.0254, my * 0.0254)
    assert -77.34 < x < -24.0 and -50.8 < y < 50.8
  for cx, cy in c.CASE_SCREWS:
    x, y = c.case_to_rover(L, cx, cy)
    assert abs(y) - 6.3 / 2 > 50.8  # the counterbores miss the board's edge


def test_jetson_case_screws_are_all_m3x16():
  from humanoid_cad.bench import jetson_case as j

  L = c.layout()
  deck = c.T2 - L.case_screw_cb  # V2 left under the mounting screws' heads
  assert deck == pytest.approx(3.0)
  assert 6.0 < 16.0 - deck < j.MOUNT_DEPTH - 1.0  # through the whole 6 mm insert, and short of the hole's end
  assert 16.0 - (j.SPLIT_Z - j.HEAD_SEAT_Z) == pytest.approx(4.0)  # closing screws: 4 mm into X1's inserts
  for x, y in j.CLOSE_XY + j.SCREW_XY:
    r = (j.HEAD_BORE if (x, y) in j.CLOSE_XY else j.INSERT_D) / 2
    assert j.PAD_X + j.PAD_R - abs(x) - r >= 2.8  # plastic outside every hole
    assert any(y0 <= y <= y1 for y0, y1 in j.PAD_Y)


def test_the_whole_rover_fits():
  problems, lines = c.report()
  assert problems == [], problems


def test_jetson_case_pads_clear_the_rover():
  """The case's corner pads (2026-12-15) stick 2.5 mm out of its sides: nothing on the rover may touch them."""
  import cadquery as cq

  from humanoid_cad.bench import jetson_case

  L = c.layout()
  mast, deck = c.lidar_mast(L), c.compute_deck(L)
  for pad in jetson_case.pads(True) + jetson_case.pads(False):
    s = pad.rotate(cq.Vector(), cq.Vector(0, 0, 1), -90).translate(cq.Vector(L.case_dx, 0, L.case_dz))
    assert s.distance(mast) > 3.0
    assert s.intersect(deck).Volume() < 1.0
