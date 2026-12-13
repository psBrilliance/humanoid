"""Bench rig: every screw driven from above can actually get there.

The first stop posts (2026-11-23) passed every fit and sweep check but had the
gusset cone printed over both screw holes, so they couldn't be bolted down."""

import cadquery as cq
import pytest

from humanoid_cad.bench import motor_module as mm
from humanoid_cad.tolerances import HEAD


def blocked(body: cq.Shape, x: float, y: float, z_seat: float, head_d: float = HEAD["M4"][0]) -> float:
  """Volume of `body` in the column a screw head travels down to sit at z_seat."""
  top = body.BoundingBox().zmax + 1
  column = cq.Solid.makeCylinder(head_d / 2, top - z_seat - 0.01, cq.Vector(x, y, z_seat + 0.01))
  return column.intersect(body).Volume()


def test_stop_post_screws_reach_from_above():
  body = mm.stop_post().extra["use"]
  for s in (-1, 1):
    assert blocked(body, 0.0, s * 14.0, 6.0) < 1e-3


def test_seat_screws_reach_from_above():
  body = mm.motor_seat().assembled
  h = mm.FLANGE_SQ / 2
  for x, y in ((h, h), (-h, h), (-h, -h), (h, -h)):
    assert blocked(body, x, y, mm.Z_DECK + mm.FLANGE_T) < 1e-3


@pytest.mark.parametrize("dy", (-mm.ANCHOR_SLOT, 0.0, mm.ANCHOR_SLOT))
def test_anchor_screws_reach_from_above(dy):
  body = mm.anchor_bracket().extra["use"]
  for sx in (-18.0, 18.0):
    assert blocked(body, sx, 25.0 + dy, 6.0) < 1e-3
