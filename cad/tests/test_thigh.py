"""L2 thigh + the 3-joint rig: the thigh's pieces print flat; the rig's hip (the knee test's L4a/L4b)
swings the whole straight leg between its stops; the shin swings against the thigh's knee end."""

from humanoid_cad import checks
from humanoid_cad.leg import shin, thigh


def test_pieces_print_flat():
  for p in thigh.build():
    assert not checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid), p.name
    assert not [c for c in checks.ceilings(p.print_solid) if c[1] > 120.0], p.name


def test_top_end_is_the_knee_tests_shin_end():
  # T1/T2 ride on the rig's hip exactly as L4c/L4d did: same hub features
  assert thigh.HIP_RIG is shin.KNEE and thigh.LINK.top.child_outer is not None


def test_rig_sweeps():
  problems, lines = thigh.report(step=2.0)
  assert not problems, problems
  text = "\n".join(lines)
  for joint in ("rig hip", "knee (shin vs the L2 thigh", "ankle (foot stub"):
    assert joint in text
