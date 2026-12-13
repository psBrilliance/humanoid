"""L4e/L4f printed bolt and nuts: the helical booleans really happened (OCC can fail
them silently, returning a valid solid with the thread missing), the nut screws onto
the bolt with play and no overlap, and the bolt stays inside the real shoulder
bolt's envelope in the knee."""

import math

import cadquery as cq
import numpy as np
import pytest

from humanoid_cad import checks
from humanoid_cad.leg import knee_test as k
from humanoid_cad.leg.diagrams import axis_cut
from humanoid_cad.leg import printed_bolt as pb

TRAP = (pb.PITCH - pb.PITCH / 4 + pb.PITCH / 8) / 2 * pb.DEPTH  # thread trapezoid area per turn


@pytest.fixture(scope="module")
def bolt():
  return pb.bolt_body()


@pytest.fixture(scope="module")
def nuts():
  return {n: pb.nut_body(c, mark=n == "loose") for n, c in pb.NUT_CLEAR.items()}


def test_parts_print():
  for p in pb.parts():
    problems = checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid)
    assert not problems, (p.name, problems)


def test_thread_is_there(bolt, nuts):
  r_b = pb.MAJOR / 2 - pb.BOLT_CLEAR
  head = 2 * math.sqrt(3) * (pb.HEAD_AF / 2) ** 2 * pb.HEAD_H
  shoulder = math.pi * (pb.SHOULDER_D / 2) ** 2 * k.SHOULDER_L
  core = math.pi * (r_b - pb.DEPTH) ** 2 * pb.THREAD_L
  ridge = TRAP * 2 * math.pi * (r_b - 0.6 * pb.DEPTH) * pb.THREAD_L / pb.PITCH
  assert bolt.Volume() == pytest.approx(head + shoulder + core + ridge, rel=0.02)  # a lost core or ridge is >= 3%
  for name, c in pb.NUT_CLEAR.items():
    r_n = pb.MAJOR / 2 + c
    groove = TRAP * 2 * math.pi * (r_n - 0.4 * pb.DEPTH) * pb.NUT_H / pb.PITCH
    # the same nut without its groove (plain booleans only), countersinks and corner included
    plain = pb._hex(pb.NUT_AF, 0.0, pb.NUT_H).cut(cq.Solid.makeCylinder(r_n - pb.DEPTH + 0.02, pb.NUT_H + 2, cq.Vector(0, 0, -1)))
    for z, d in ((0.0, 1), (pb.NUT_H, -1)):
      r0 = r_n + 0.4
      plain = plain.cut(cq.Solid.makeCone(r0, 0.0, r0, cq.Vector(0, 0, z - 0.01 * d), cq.Vector(0, 0, d)))
    if name == "loose":
      corner = pb.NUT_AF / 2 / math.cos(math.pi / 6)
      plain = plain.cut(cq.Solid.makeBox(2.0, 4.0, pb.NUT_H + 2, cq.Vector(corner - 0.9, -2.0, -1)))
    removed = plain.Volume() - nuts[name].Volume()  # ~2/3 of `groove`: the countersinks already took the rest
    assert 0.4 * groove < removed < 1.1 * groove, f"{name} nut: groove missing or wrong ({removed:.1f} of ~{groove:.1f} mm3)"


DX = 0.01
XS = np.arange(-6.5, 6.5, DX) + DX / 2


def _cut(shape: cq.Shape, z0: float, z1: float, tmp_path) -> np.ndarray:
  """Occupancy (z, x) of the shape cut through its axis, from the exported mesh (not OCC booleans)."""
  return axis_cut(shape, XS, np.arange(z0, z1, DX) + DX / 2, tmp_path / "m.stl")


def test_nut_screws_on(bolt, nuts, tmp_path):
  z_th = pb.HEAD_H + k.SHOULDER_L
  z0, z1 = z_th + 2.0, z_th + 9.5
  gb = _cut(bolt, z0, z1, tmp_path)
  # the nut's groove lines up with the bolt's ridge half a pitch along from its own groove
  aligned = z_th + 3.5
  for name, nut in nuts.items():
    def overlap(dz):
      return (_cut(nut.translate(cq.Vector(0, 0, aligned + dz)), z0, z1, tmp_path) & gb).sum() * DX * DX
    assert overlap(0.0) == 0.0, name
    assert overlap(-0.1) == 0.0 and overlap(0.1) == 0.0, f"{name}: no axial play"
  # the check bites: the snug nut a quarter pitch off its helix collides
  assert (_cut(nuts["snug"].translate(cq.Vector(0, 0, aligned + 0.25)), z0, z1, tmp_path) & gb).sum() > 0


def test_fits_like_the_real_bolt():
  hw = k.hardware_f()
  real = hw["axle head"].fuse(hw["axle"])
  mine = pb.bolt_in_knee()
  assert mine.cut(real).Volume() < 1.0  # only the hex head's corners may poke past the real round head
  bb = mine.BoundingBox()
  assert bb.zmax == pytest.approx(k.TI_Z[1] + pb.HEAD_H, abs=0.01)
  assert bb.zmin >= real.BoundingBox().zmin - 0.01  # no longer than the real bolt
