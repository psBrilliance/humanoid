"""Pieces that start in mid-air as printed (checks.islands): H11, 2026-12-10, passed every other check and needed supports."""
import cadquery as cq

from humanoid_cad import checks
from humanoid_cad.part import Part


def _part(shape, **extra):
  return Part("X1_test", "test", "PETG", 1, shape, notes="", extra=extra)


def test_a_45_degree_slope_and_a_bridge_print_without_supports():
  ramp = cq.Workplane("XZ").polyline([(0, 0), (10, 0), (30, 20), (20, 20)]).close().extrude(-10).val()  # 45 deg lean
  arch = cq.Solid.makeBox(30, 10, 10).cut(cq.Solid.makeBox(10, 12, 6, cq.Vector(10, -1, -1)))  # bridged from both sides
  assert checks.islands(ramp) == []
  assert checks.islands(arch) == []


def test_a_hanging_arm_is_found_unless_the_notes_say_supports():
  post = cq.Solid.makeBox(10, 10, 20)
  arm = post.fuse(cq.Solid.makeBox(10, 10, 4, cq.Vector(10, 0, 16))).fuse(cq.Solid.makeBox(4, 10, 12, cq.Vector(16, 0, 8)))
  found = checks.islands(arm)  # the arm's tip hangs down to z 8 beside the post, joined only at z 16
  assert found and 7.5 < found[0][0] < 9.5 and found[0][1] > 15
  assert checks.island_problems(_part(arm))[0].startswith("starts in mid-air at z")
  assert checks.island_problems(_part(arm, supports="under the tip")) == []
