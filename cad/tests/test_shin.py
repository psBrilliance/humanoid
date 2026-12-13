"""L2 shin: four flat-printing pieces from the standard joint; the knee and the ankle each move
freely between their stops and hit their stop blocks first."""

from humanoid_cad import checks
from humanoid_cad.leg import shin


def test_pieces_print_flat():
  for p in shin.build():
    assert not checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid), p.name
    big = [c for c in checks.ceilings(p.print_solid) if c[1] > 120.0]  # hole and lip ceilings only (L4 parts: <= ~100)
    assert not big, (p.name, big)


def test_knee_and_ankle_sweep():
  problems, lines = shin.report(step=2.0)
  assert not problems, problems
  assert any("straight stop: first contact at -40.0" in l for l in lines)  # the ankle's toe-up stop
