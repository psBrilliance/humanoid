"""The drawing constants in rs01.py must agree with RobStride's official STEP model."""

import pytest

from humanoid_cad import checks, rs01
from humanoid_cad.features import deg_between


def test_frame_and_size(feat):
  xmin, xmax, ymin, ymax, zmin, zmax = feat["bbox"]
  assert zmin == pytest.approx(rs01.Z_BACK, abs=0.05)
  assert zmax == pytest.approx(rs01.Z_OUTPUT, abs=0.05)
  assert zmax - zmin == pytest.approx(rs01.LENGTH, abs=0.05)  # 40.5, not the spec table's 41.5
  assert xmax - xmin == pytest.approx(rs01.HOUSING_D, abs=0.15)
  assert ymax - ymin == pytest.approx(rs01.HOUSING_D, abs=0.05)


@pytest.mark.parametrize(
  "radius,label",
  [(rs01.HOUSING_D / 2, "housing"), (rs01.SPIGOT_D / 2, "spigot"), (rs01.OUTPUT_D / 2, "output"),
   (rs01.CAP_D / 2, "rear cap"), (rs01.CAP_D_STEP / 2, "cap step"), (rs01.RECESS_D / 2, "centre recess")],
)
def test_round_features_exist(feat, radius, label):
  assert round(radius, 2) in feat["cylinders"], f"no {label} cylinder (r={radius}) in the STEP"


@pytest.mark.parametrize("key", sorted(checks.HOLE_SETS))
def test_hole_sets_match_step(feat, key):
  n_exp, n_found, worst = checks.hole_set_error(feat, key)
  assert n_found == n_exp, f"{key}: STEP has {n_found}, drawing {n_exp}"
  assert worst <= checks.HOLE_TOL, f"{key}: off by {worst:.3f} mm"


def test_connector_window(feat):
  assert deg_between(feat["window_angle"], rs01.WINDOW_ANGLE) < 3.0


def test_spec_is_importable_without_the_sim_stack():
  """CAD imports the robot spec through PYTHONPATH (./cad/run); it must stay stdlib-only."""
  import humanoid.v1.spec as spec

  assert spec.ROBSTRIDE_01.stall_torque == 17.0
