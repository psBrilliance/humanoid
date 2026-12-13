"""Leg D below the knee (2026-11-30): the push-rod shin's pieces, the ankle knuckle and the foot print flat,
fit each other, and every part keeps its clearance over the ankle's whole range with the stops touching first."""

import math

import numpy as np

from humanoid_cad import checks
from humanoid_cad.leg import ankle as K
from humanoid_cad.leg import pushrod as P
from humanoid_cad.leg import shin_pr as SP
from humanoid.v1.layout import VARIANTS


def test_parts_print_flat():
  for p in K.build():
    assert not checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid), p.name
    if p.extra.get("supports"):  # cranks, D5 knuckle: no support-free way to lie them down (said in their notes)
      assert "support" in p.notes, p.name
      continue
    big = [c for c in checks.ceilings(p.print_solid) if c[1] > 120.0]  # hole / lip ceilings only
    assert not big, (p.name, big)


def test_layout_and_linkage_agree():
  L = VARIANTS["D"]
  assert L.roll_drop == K.E == 22.0
  assert tuple(map(tuple, L.pushrod_stops)) == tuple(map(tuple, P.STOPS))
  assert (K.PITCH_STOPS, K.ROLL_STOP) == (P.STOPS[0], P.STOPS[1][1])
  r = P.Rods(roll_drop=L.roll_drop)
  assert P.range_check(r)["reachable"]  # the rods reach the whole stop box


def test_poses():
  # toe down (pitch > 0) lowers the toe; roll > 0 lifts the outboard edge (small F z)
  toe = K.apply(K.T_foot(20.0, 0.0), (60.0, K.AY - 60.0, K.AZ))
  assert toe[1] < K.AY - 60.0
  out = K.apply(K.T_foot(0.0, 15.0), (0.0, K.SOLE_BOT, K.AZ - 40.0))
  inn = K.apply(K.T_foot(0.0, 15.0), (0.0, K.SOLE_BOT, K.AZ + 40.0))
  assert out[1] > inn[1]
  # the yoke keeps the rod square to its pin
  hi, lo = K.C.crank_angle(-20.0, 10.0)
  for s, c in ((-1, hi), (1, lo)):
    m = K.C.LO if s > 0 else K.C.HI
    top, _ = K.C.rod_line(m, c)
    Ty = K.T_yoke(s, -20.0, 10.0, c)
    pin = Ty[:3, :3] @ np.array([0.0, 0.0, 1.0])
    u = np.array([top.x, top.y, top.z]) - K.apply(K.T_foot(-20.0, 10.0), (K.RX, K.AY, m["foot_z"]))
    assert abs(math.degrees(math.asin(abs(pin @ u) / np.linalg.norm(u)))) < 1.0


def test_whole_range_sweep():
  problems, lines = K.report(step_p=5.0, step_r=5.0)
  assert not problems, problems
  assert any(l.strip().startswith("stop knuckle / shin inner") for l in lines)


def test_shin_pieces_and_knee():
  problems, lines = SP.report(step=2.0)
  assert not problems, problems
  assert any("bent stop: first contact at +100.0" in l for l in lines)


def test_rod_end_head_fits_its_crank():
  # 2026-12-07: the fork's back wall stopped the real rod end's head ~9 short of the pin (nothing checked it). The head
  # (a ring R 9.1, 6 thick, round the ball) must sit on the pin with >= 1.5 mm to the crank all round.
  import cadquery as cq
  from humanoid_cad.leg import calf as C
  for m in (C.HI, C.LO):
    body = C.crank_body(m["arm"], C.rod_side(m))
    at = cq.Vector(m["arm"] * C.R_C, 0, C.FORK_Z - C.ROD_END_HOUSING / 2)
    ring = cq.Solid.makeCylinder(C.ROD_END_R, C.ROD_END_HOUSING, at).cut(cq.Solid.makeCylinder(5.6, C.ROD_END_HOUSING, at))
    assert ring.intersect(body).Volume() < 1e-6
    assert ring.distance(body) > 1.45
