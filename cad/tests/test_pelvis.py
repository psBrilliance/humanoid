"""The pelvis (leg/pelvis.py): pieces, the seam between the halves, the deck's holes. The sweep against both hips is
pelvis.report() (slow, run by `python -m humanoid_cad.leg.pelvis`)."""
import cadquery as cq
import pytest

from humanoid_cad import checks
from humanoid_cad.leg import pelvis as P

BED = 300.0  # K1 Max


@pytest.mark.parametrize("name", ["p1_l", "p1_r", "p2_l", "p2_r", "p3"])
def test_pieces_single_valid(name):
  s = getattr(P, name)()
  assert s.isValid() and len(s.Solids()) == 1


def test_parts_fit_the_bed_and_print_without_supports():
  for p in P.build():
    bb = p.print_solid.BoundingBox()
    assert bb.xlen < BED and bb.ylen < BED and bb.zlen < BED, p.name
    assert not checks.island_problems(p), (p.name, checks.island_problems(p))


def test_halves_mirror_and_meet_flat_at_the_seam():
  l, r = P.p1_l().BoundingBox(), P.p1_r().BoundingBox()
  assert l.ymin == pytest.approx(-P.RIB_D, abs=0.01) and r.ymax == pytest.approx(0.0, abs=0.01)  # P1's ribs cross y 0
  assert (l.xmin, l.xmax, l.zmin, l.zmax) == pytest.approx((r.xmin, r.xmax, r.zmin, r.zmax), abs=0.01)
  assert P.p1_l().intersect(P.p1_r()).Volume() < 1e-2  # the ribs sit in the grooves without touching


def test_ribs_slide_into_the_grooves_with_play():
  ribs = P._rib()
  gap = ribs.distance(P.p1_r())
  assert 0.2 < gap < 0.4


def test_seam_bolts_line_up():
  """Each seam bolt passes P1's clearance hole and lands in P1R's insert hole (a 4 mm rod along y through both)."""
  for x, z in P.SEAM_BOLTS:
    rod = P.hip.cyl(4.0, (x, P.SEAM_T + 0.5, z), (x, -P.SEAM_T, z))
    assert rod.intersect(P.p1_l()).Volume() < 1e-3
    assert rod.intersect(P.p1_r()).Volume() < 1e-3


def test_deck_holes_over_the_boss_inserts():
  for x, y in P.deck_bolts():
    rod = cq.Solid.makeCylinder(2.0, 20.0, cq.Vector(x, y, P.TOP - 8.0))
    assert rod.intersect(P.p3()).Volume() < 1e-3  # through the deck
    half = P.p1_l() if y > 0 else P.p1_r()
    assert rod.intersect(half).Volume() < 1e-3  # into the insert hole
    ring = cq.Solid.makeCylinder(5.5, 4.0, cq.Vector(x, y, P.TOP - 6.0)).cut(cq.Solid.makeCylinder(3.5, 4.0, cq.Vector(x, y, P.TOP - 6.0)))
    assert ring.intersect(half).Volume() > 0.9 * ring.Volume()  # with a boss round it


def test_battery_fits_the_cage():
  lx, ly, lz = P.BATT
  x0, x1 = P.BATT_X
  z = P.TOP + P.DECK_T
  batt = cq.Solid.makeBox(lx, ly, lz, cq.Vector(x0, -ly / 2, z))
  assert x1 - x0 == pytest.approx(lx)
  assert batt.intersect(P.p3()).Volume() < 1e-3
  assert batt.distance(P.p3()) == pytest.approx(0.0, abs=0.01)  # sits on the deck


def test_p2_swaps_for_h9_and_h10_on_the_bench_rig():
  """Leg D's bench hip (H8 + the H12 vise arm + its yaw motor, spin 320): P2 fits in place of H9 + both H10s."""
  from humanoid_cad.leg import hip
  p2 = P.p2_l_frame()
  bench = {k: s for k, (s, b) in hip.assembly().items() if b == "pelvis" and k not in ("H9", "H10+", "H10-")}
  over = {k: round(p2.intersect(s).Volume(), 3) for k, s in bench.items()}
  assert all(v < 1e-2 for v in over.values()), over
