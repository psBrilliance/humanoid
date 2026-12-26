"""The face (head/face.py): pieces, printing, folders, and that the head shows what the eyes' firmware draws.
The fits (visor, panel, MatrixPortal, nut, screws) are face.report() (`./cad/run build face`, or
`python -m humanoid_cad.head.face`)."""
import re

import pytest

from humanoid_cad import checks
from humanoid_cad.head import face as F


def test_pieces_single_valid():
  for s in (F.front(), F.visor(), F.retainer(), F.back()):
    assert s.isValid() and len(s.Solids()) == 1


@pytest.fixture(scope="module")
def parts():
  return F.build()


def test_parts_fit_the_bed_and_print_without_supports(parts):
  for p in parts:
    bb = p.print_solid.BoundingBox()
    assert max(bb.xlen, bb.ylen, bb.zlen) < checks.BED, p.name
    assert not checks.solid_problems(p.print_solid) and not checks.bed_problems(p.print_solid), p.name
    assert not [c for c in checks.ceilings(p.print_solid) if c[1] > 20.0], (p.name, checks.ceilings(p.print_solid))
    assert not checks.island_problems(p), (p.name, checks.island_problems(p))


def test_part_names_have_folders(parts):
  from humanoid_cad.folders import folder_for

  for p in parts:
    assert re.match(r"N\d_head_", p.name) and folder_for(p.name) == "head", p.name
  assert folder_for("N_face_views") == folder_for("N_face_eyes") == "head"


def test_the_window_shows_what_the_firmware_draws():
  """face/eyes.py draws only in VISIBLE: the pixels whose whole square the window shows."""
  e = F._eyes()
  assert tuple(e.VISIBLE) == F.window_pixels()
  assert (e.W, e.H) == (64, 32)
  pw, ph, _ = F.panel_size()
  assert (pw, ph) == (e.W * F.PITCH, e.H * F.PITCH)


def test_lit_eyes_sit_in_the_window():
  for b in F.lit_pixels():
    bb = b.BoundingBox()
    assert abs(bb.ymin) <= F.WINDOW[0] / 2 and abs(bb.ymax) <= F.WINDOW[0] / 2
    assert abs(bb.zmin - F.ZC) <= F.WINDOW[1] / 2 and abs(bb.zmax - F.ZC) <= F.WINDOW[1] / 2


def test_report_clean():
  problems, lines = F.report()
  assert not problems, problems
