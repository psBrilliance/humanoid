"""Leg D's hip (leg/hip.py): frames, pieces, the roll stop wedges. The full sweeps run in the build (stage hip)."""
import math

import cadquery as cq
import numpy as np
import pytest

from humanoid_cad.leg import hip as H


@pytest.mark.parametrize("fwd,back", [(H.from_pitch, H.to_pitch), (H.from_roll, H.to_roll), (H.from_yaw, H.to_yaw)])
def test_frames_round_trip(fwd, back):
  b = cq.Solid.makeBox(3, 5, 7, cq.Vector(11, -13, 17))
  bb = back(fwd(b)).BoundingBox()
  assert (round(bb.xmin, 6), round(bb.ymin, 6), round(bb.zmin, 6)) == (11, -13, 17)


def test_joint_axes_where_designed():
  # the roll motor's output face at x -45, its axis at z = D; the yaw output face at z 102.5; pitch motor outboard
  roll = H.from_roll(H.ROLL.motor()).BoundingBox()
  assert roll.xmax == pytest.approx(H.ROLL_FACE_X, abs=0.6) and (roll.zmin + roll.zmax) / 2 == pytest.approx(H.D, abs=0.6)
  yaw = H.from_yaw(H.YAW.motor()).BoundingBox()
  assert yaw.zmin == pytest.approx(H.YAW_FACE_Z, abs=0.6)
  assert H.from_pitch(H.PITCH.motor()).BoundingBox().ymin > 20


@pytest.mark.parametrize("name", ["h1_f", "h2_f", "h3_f", "h4_f", "h5_l", "h6_f", "h7_l", "h8_l", "h9_l", "h11_l"])
def test_pieces_single_valid(name):
  s = getattr(H, name)()
  assert s.isValid() and len(s.Solids()) == 1


def test_wedges_are_the_rolled_top():
  # each wedge is the roll link's flat top turned to its stop: slope = tan(stop)
  for side, q in ((1, H.ROLL.q_min), (-1, H.ROLL.q_max)):
    (ya, za), (yb, zb) = H.wedge_line(side)
    assert math.degrees(math.atan2(zb - za, yb - ya)) == pytest.approx(-q if side > 0 else 180 - q, abs=1e-6)


def test_cable_channels_lay_in():
  """The builder's wire rule: open channels the leads press into, never a closed tunnel; sized for the leads they carry."""
  assert H.bundle_d(3) == pytest.approx(10.6, abs=0.1) and H.bundle_d(4) == pytest.approx(12.2, abs=0.1)
  assert 3.0 < H.lead_slot_mouth() < H.LEAD_D  # the pitch lead's 3 mm wires press up into its groove and stay
  assert H.TROUGH_MOUTH < H.TROUGH_W and H.TROUGH_MOUTH > 3.0
  # the trough's slot: a 3 mm rod laid along the trough's middle, just outside its open side, can drop straight in
  _, L, u, n = H._trough_frame()
  e = np.array([H.TROUGH_E[0], H.CAB_Y, H.TROUGH_E[1]])
  a, b = e + 10 * u, e + (L - 10) * u
  for depth in (H.TROUGH_W / 2 + H.TROUGH_LIP + 2.0, 0.0):
    rod = H.cyl(3.0, a + depth * n, b + depth * n)
    assert rod.intersect(H.h11_l()).Volume() < 1e-3


def test_nose_under_the_yaw_stops():
  """H7's nose passes under the H10 blocks (yaw stops) with room, and touches H5 only under its tab."""
  nose = H._nose().BoundingBox()
  assert nose.zmax == pytest.approx(H.Y1_Z[0]) and nose.xmax == pytest.approx(H.NOSE_X[1])
  for blk in H.stop_blocks().values():
    for q in np.arange(H.YAW.q_min, H.YAW.q_max + 0.1, 6.0):
      T = H._rot4(H.AX_YAW[0], q)
      g = H.J._gap(H.J._bvh(H.place(H._nose(), T)), H.J._bvh(blk))
      assert g > H.J.GAP_MOVING
