"""Push-rod ankle model: the load split is right on simple cases, and the chosen geometry reaches the whole
stop range with a healthy lever and takes load off the motors on the recorded walk."""

from pathlib import Path

import numpy as np
import pytest

from humanoid_cad.leg import pushrod as P

DATA = Path(__file__).resolve().parents[2] / "sim" / "data" / "ankle_loads_gait4C_push.npz"


def _one(tp, tr):
  return {k: np.array([[v]], dtype=float) for k, v in dict(pitch=0.0, roll=0.0, pitch_tau=tp, roll_tau=tr, pitch_vel=1.0, roll_vel=0.0).items()}


def test_split_and_leverage():
  r = P.Rods(r_c=30, r_f=30, d=30, mid=(0.0, 0.0), h=400.0)  # long rods: nearly linear
  assert P.motor_loads(r, _one(10, 0))["tau"][0] == pytest.approx([5, 5], abs=0.05)
  assert P.motor_loads(r, _one(0, 10))["tau"][0] == pytest.approx([5, -5], abs=0.05)
  r = P.Rods(r_c=30, r_f=45, d=30, mid=(0.0, 0.0), h=400.0)
  assert P.motor_loads(r, _one(10, 0))["tau"][0] == pytest.approx([10 / 3, 10 / 3], abs=0.05)


def test_chosen_geometry():
  rc = P.range_check(P.Rods())
  assert rc["reachable"] and rc["worst_arm"] > 0.55


@pytest.mark.skipif(not DATA.exists(), reason="run sim/scripts/ankle_loads.py first")
def test_motors_work_less_than_direct_drive():
  d = dict(np.load(DATA))
  s, dr = P.summary(P.Rods(), d), P.direct(d)
  assert s["peak"] < 0.6 * dr["pitch"][0]
  assert max(s["rms"]) < 0.7 * dr["pitch"][2]
  assert s["force_peak"] < 300.0  # sizes the rod ends


def test_rod_end_tilt_needs_a_yoke_at_the_foot():
  P_, R_ = np.meshgrid(np.radians(np.linspace(*P.STOPS[0], 21)), np.radians(np.linspace(*P.STOPS[1], 21)))
  crank, foot = P.rod_end_tilt(P.Rods(roll_drop=22.0), P_, R_)  # leg D as built: roll axis 22 below A, roll +-15
  assert crank.max() < 7.0  # inside the SI5T/K's 13 deg at the motor levers, with ~5 deg more from the forks' offset
  assert foot.max() > 13.0  # beyond the rod end's 13 deg: the foot end needs its swivel yoke
