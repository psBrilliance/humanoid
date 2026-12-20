"""Leg D's weight table for the sim (leg/leg_mass.py). The full table (every placed part) is slow: it is
`python -m humanoid_cad.leg.leg_mass`; these check the sums on a few made-up pieces, and the written table."""
import json

import numpy as np
import pytest

from humanoid_cad.leg import leg_mass as LM


def _piece(name, body, vol, at):
  return dict(name=name, body=body, vol=vol, at=np.array(at, float), cov=np.zeros((3, 3)))


def test_motors_stay_out_and_the_rest_adds_up():
  pieces = [_piece("knee motor", "thigh", 1.0, (0, 42, -210)), _piece("thigh outer", "thigh", 68000.0, (0, 15, -65))]
  t = LM.table(pieces, print_scale=1.0)["thigh"]
  printed = 68.0 * 1.04 * 0.75  # cm^3 x ABS x its fill
  extra = sum(g for b, _, g, _ in LM.EXTRA if b == "thigh")
  assert t["grams"]["motor"] == pytest.approx(LM.MOTOR_G)
  assert t["mass"] == pytest.approx((printed + extra) / 1000, abs=1e-4)  # the motor is the sim's own geom
  assert t["grams"]["printed"] == pytest.approx(printed, abs=0.1)


def test_rods_split_but_rod_ends_do_not():
  # a rod is half on the shin, half on the foot (parts() splits its volume); a rod end weighs 14 g wherever it is
  assert LM.grams("rod (outboard)", 1000.0)[0] == pytest.approx(7.85 * 0.85)
  assert LM.grams("rod end at the crank (outboard)", 2080.0)[0] == 14.0
  assert not "rod end at the crank (outboard)".startswith("rod (")


def test_the_written_table_is_whole():
  doc = json.loads(LM.OUT.read_text())
  assert set(doc["bodies"]) == set(LM.BODIES) and doc["print_scale"] == LM.PRINT_SCALE
  for b, v in doc["bodies"].items():
    assert 0.03 < v["mass"] < 0.6 and all(h >= 0.005 for h in v["half"]), b
  motors = sum(v["grams"]["motor"] for v in doc["bodies"].values())
  assert motors == pytest.approx(5 * LM.MOTOR_G)  # roll, pitch, knee and both ankle motors (the yaw's is the pelvis's)
