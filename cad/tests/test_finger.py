"""The first finger and its bench stand (hand/finger.py): pieces, printing, the spool, and that it is the sim's finger.
The joints' stops, the cord's and elastics' clearance at every pose and the finger on the bar are finger.report()
(~1 min: `./cad/run build finger`, or `python -m humanoid_cad.hand.finger`)."""
import ast
import math
import re
from pathlib import Path

import numpy as np
import pytest

from humanoid_cad import checks
from humanoid_cad.hand import finger as F

BED = 256.0
SIM = Path(__file__).resolve().parents[2] / "sim"
SMALL = ("G1", "G2", "G3", "G4", "G5", "G7")  # mid-air starts checked here; the build checks every part (slow)


@pytest.mark.parametrize("name", ["palm", "proximal", "middle", "distal"])
def test_halves_single_valid(name):
  for top in (True, False):
    h = F.half(name, top)
    assert h.isValid() and len(h.Solids()) == 1, (name, top)


@pytest.mark.parametrize("name", ["proximal", "middle", "distal"])
def test_halves_match(name):
  """The two halves of a phalanx are one outline split down the middle (only the screws' holes differ)."""
  a, b = F.half(name, True).BoundingBox(), F.half(name, False).BoundingBox()
  assert (a.xmin, a.xmax, a.zmin, a.zmax) == pytest.approx((b.xmin, b.xmax, b.zmin, b.zmax), abs=0.01)
  assert a.ymax == pytest.approx(-b.ymin, abs=0.01) and a.ymin == pytest.approx(0, abs=0.01)
  assert F.half(name, True).Volume() == pytest.approx(F.half(name, False).Volume(), rel=0.03)


def test_stand_pieces_single_valid():
  for s in (F.base(), F.spool(), F.thumb_post(), F.thumb_sleeve(), F.bar(), F.palm_pad(), F.dam(), F.pad("proximal"),
            F.pad("middle")):
    assert s.isValid() and len(s.Solids()) == 1


@pytest.fixture(scope="module")
def parts():
  return F.build()


def test_parts_fit_the_bed_and_print_without_supports(parts):
  for p in parts:
    bb = p.print_solid.BoundingBox()
    assert bb.xlen < BED and bb.ylen < BED and bb.zlen < BED, p.name
    assert not checks.solid_problems(p.print_solid) and not checks.bed_problems(p.print_solid), p.name
    assert not [c for c in checks.ceilings(p.print_solid) if c[1] > 20.0], (p.name, checks.ceilings(p.print_solid))
    if p.name.startswith(SMALL):
      assert not checks.island_problems(p), (p.name, checks.island_problems(p))


def test_part_names_have_folders(parts):
  from humanoid_cad.folders import folder_for

  for p in parts:
    want = "hand/index-finger" if int(re.match(r"G(\d+)", p.name)[1]) <= 5 else "test-rigs/finger-stand"
    assert folder_for(p.name) == want, p.name


def test_the_sims_finger():
  """sim/src/humanoid/hand/finger.py's finger, springs and bar; sim/scripts/finger_compare.py's spiral spool (ours)."""
  src = (SIM / "src/humanoid/hand/finger.py").read_text()

  def nums(pattern):
    m = re.search(pattern, src, re.M)
    assert m, pattern
    return tuple(float(v) for v in ast.literal_eval("(" + re.sub(r"\s*\*\s*(MM|DEG)", "", m[1]) + ",)"))

  assert nums(r"^LENGTHS = \((.*)\)") == F.LENGTHS
  assert nums(r"^RANGES = \((.*)\)  #") == F.RANGES
  assert nums(r"arms: tuple\[float, float, float\] = \((.*)\)  #") == F.ARMS
  assert nums(r"springs: tuple\[float, float, float\] = \((.*)\)  #") == tuple(k for k, _ in F.SPRINGS)
  assert nums(r"preload: tuple\[float, float, float\] = \((.*)\)") == tuple(p for _, p in F.SPRINGS)
  assert float(re.search(r"^PALM_Z = (-?[\d.]+) \* MM", src, re.M)[1]) == F.PALM_Z
  assert float(re.search(r"^THUMB_R = ([\d.]+) \* MM", src, re.M)[1]) == F.THUMB_R
  assert float(re.search(r"bar_d: float = ([\d.]+) \* MM", src)[1]) == F.BAR_D
  assert "return 4 * MM - r, PALM_Z - r" in src and F.BAR_XZ == (4.0 - F.BAR_D / 2, F.PALM_Z - F.BAR_D / 2)
  cmp = (SIM / "scripts/finger_compare.py").read_text()
  assert re.search(r'"ours", "flexor", Spool\(([\d.]+) \* MM, ([\d.]+) \* MM\)', cmp).groups() == ("15", "5")
  assert F.SPOOL == (15.0, 5.0)


def test_spool_gives_the_sims_arm():
  """The cord from the palm's exit leaves the spool's groove at the sim's moment arm, 15 -> 5 mm over 180 deg."""
  bot = np.array(F.spool_curve(-0.5))
  g = np.array(F.G_XZ) - np.array(F.O_XZ)
  for deg in (0, 45, 90, 135, 180):
    th = math.radians(deg)
    c, s = math.cos(-th), math.sin(-th)
    gs = np.array([c * g[0] - s * g[1], s * g[0] + c * g[1]])
    arm = max((q - gs)[0] / np.linalg.norm(q - gs) * -gs[1] - (q - gs)[1] / np.linalg.norm(q - gs) * -gs[0] for q in bot)
    assert arm + 0.5 == pytest.approx(F.spool_p(th), abs=0.15), deg


def test_springs_need_these_elastic_rates():
  """The sim's springs as elastic on the arm (k = K / arm^2, preload F = P / arm) stay in what 1 mm round elastic can
  do on the bench (~50-600 N/m stretched 10-40 mm)."""
  for (k, p), arm in zip(F.SPRINGS, F.ARMS):
    rate = k / (arm / 1000) ** 2
    assert 50 < rate < 600, rate
    assert p / (arm / 1000) < 5.0
