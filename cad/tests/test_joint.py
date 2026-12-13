"""leg/joint.py, the standard joint the L2 leg is built from. The knee test is rebuilt from it
(tests/test_knee.py checks that one end to end); here, what any new link relies on."""

import cadquery as cq
import pytest

from humanoid_cad import checks
from humanoid_cad.leg import joint as J


def test_cuts_come_after_every_add():
  # a beam added after a feature must not fill the feature's hole back in
  plate = J.Feature(add=[cq.Solid.makeBox(20, 20, 5)], cut=[cq.Solid.makeCylinder(3, 7, cq.Vector(10, 10, -1))])
  beam = cq.Solid.makeBox(20, 4, 5, cq.Vector(0, 8, 0))  # runs right over the hole
  body = J.solid(plate, beam)
  assert body.Volume() == pytest.approx(20 * 20 * 5 - 3.14159265 * 9 * 5, rel=1e-3)


@pytest.mark.parametrize("spin,q", [(160.0, (-5.0, 110.0)), (0.0, (-70.0, 30.0)), (280.0, (-20.0, 20.0))])
def test_features_make_printable_solids(spin, q):
  j = J.Joint("test", *q, spin=spin)
  for f in (j.parent_outer(), j.parent_inner(), j.child_outer(), j.child_inner()):
    body = J.solid(f)
    assert not checks.solid_problems(body)
  # the stop blocks sit where they're asked: rotating them back to q = 0 puts both edges on the child plate's sides
  for name, (qs, side) in {"stop straight": (q[0], +1), "stop bent": (q[1], -1)}.items():
    bb = j.child_pose(j.stops()[name], -qs).BoundingBox()
    edge = bb.xmin if side > 0 else bb.xmax
    assert edge == pytest.approx(side * j.child_half_w, abs=1e-6), name


def test_spin_keeps_the_screw_pattern():
  with pytest.raises(AssertionError):
    J.Joint("bad", -5, 110, spin=150.0)  # the 9 front M3 holes repeat every 40 deg
  assert J.Joint("k", -5, 110, spin=160.0).check_stack() == 7.5  # M3 x 12: 4 ring + 0.5 washer -> 7.5 into the motor
