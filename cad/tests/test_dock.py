"""The dock (leg/dock.py): pieces, printing, folders, the docking geometry and that it uses the sim's stance.
The legs' clearance to the dock at every pose, the loads and the free stand's tipping are dock.report()
(~2 min: `./cad/run build dock`, or `python -m humanoid_cad.leg.dock`)."""
import re
from pathlib import Path

import pytest

from humanoid_cad import checks, measured
from humanoid_cad.leg import dock as D
from humanoid_cad.leg import pelvis

SIM = Path(__file__).resolve().parents[2] / "sim"
SMALL = ("P10", "B2", "B6", "B7")  # mid-air starts checked here; the build checks every part (slow)


def test_pieces_single_valid():
  for s in (D.bracket(), D.sleeve(), D.cradle(), D.keeper(1), D.keeper(-1), D.arm(), D.wall_plate(), D.gusset(),
            D.corner()):
    assert s.isValid() and len(s.Solids()) == 1


@pytest.fixture(scope="module")
def parts():
  return D.build()


def test_parts_fit_the_bed_and_print_without_supports(parts):
  for p in parts:
    bb = p.print_solid.BoundingBox()
    assert max(bb.xlen, bb.ylen, bb.zlen) < checks.BED, p.name
    assert not checks.solid_problems(p.print_solid) and not checks.bed_problems(p.print_solid), p.name
    assert not [c for c in checks.ceilings(p.print_solid) if c[1] > 20.0], (p.name, checks.ceilings(p.print_solid))
    if p.name.startswith(SMALL):
      assert not checks.island_problems(p), (p.name, checks.island_problems(p))


def test_part_names_have_folders(parts):
  from humanoid_cad.folders import folder_for

  want = {"P10": "pelvis", "B5": "dock/free-stand", "B6": "dock/free-stand"}
  for p in parts:
    assert folder_for(p.name) == want.get(re.match(r"[A-Z]\d+", p.name)[0], "dock"), p.name


def test_the_sims_stance():
  """The sim's standing pose (sim/src/humanoid/v1/spec.py stand_pose) is the one the dock's heights start from."""
  src = (SIM / "src/humanoid/v1/spec.py").read_text()
  m = re.search(r'"hip_pitch": (-?[\d.]+),\s*"knee": (-?[\d.]+),', src)
  assert m and (float(m[1]), float(m[2])) == D.STANCE_Q
  assert D.stance_h() < D.ENTRY_H < D.stance_h() + 10  # it backs in a little taller than it stands


def test_docking_geometry():
  d = D.dims()
  w, _ = D.washer()
  assert w == measured.value("m8_fender_washer.outer_d")
  assert d["win_w"] >= w + 2 * D.TOL_Y and d["win_h"] >= w + 2 * D.TOL_Z  # the washer passes, off by the tolerances
  assert D.SLOT_W > D.SLEEVE_OD  # the sleeve drops into its slot
  assert D.knee_for(D.h_seat()) < D.WALK_KNEE_MAX  # seated, the knees bend no more than walking does
  assert D.knee_for(D.ENTRY_H) < D.knee_for(D.h_seat())
  assert D.floor_z("air") == pytest.approx(D.floor_z("dock") - D.AIR_UP)


def test_p10_on_the_pelvis_inserts():
  """P10's four countersunk M4s land on the pelvis's stand inserts in its back wall."""
  assert D.X_BACK == pelvis.X0
  b = D.bracket()
  for y, z in pelvis.STAND:
    for sy in (1, -1):
      hole = D.cyl(3.0, (D.X_BACK - D.BR_T - 1, sy * y, z), (D.X_BACK + 0.5, sy * y, z))
      assert b.intersect(hole).Volume() < 0.5, (sy * y, z)  # a clear hole through P10 there


def test_free_stand_as_built():
  """The drawn 2040s fill their boxes (the checks use the boxes); the 10 corner brackets sit on the bars, not in them."""
  boxes, bars = D.frame_bars_f("dock"), D.frame_bars_f("dock", drawn=True)
  for k, box in boxes.items():
    a, b = box.BoundingBox(), bars[k].BoundingBox()
    assert (a.xmin, a.xmax, a.ymin, a.ymax, a.zmin, a.zmax) == pytest.approx(
      (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax), abs=0.01), k
    assert bars[k].isValid() and 0.5 < bars[k].Volume() / box.Volume() < 0.8, k  # slotted, like a real 2040
  corners = D.corners_f("dock")
  assert len(corners) == 10
  for c in corners:
    assert max(c.intersect(b).Volume() for b in boxes.values()) < 0.01
    assert sum(c.distance(b) < 0.01 for b in boxes.values()) == 2  # touching a crossbar (rear bar) and an upright (rail)


def test_report_clean():
  problems, lines = D.report()
  assert not problems, problems
