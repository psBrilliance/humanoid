"""Differential-drive maths: wheel speeds, saturation, odometry integration, counter wrap, signs, ramp."""

import math
import unittest

import _paths  # noqa: F401
from kinematics import Odometry, Ramp, body_to_wheels, integrate, wheels_to_body, wrap_int32

TRACK = 0.18


class Wheels(unittest.TestCase):
  def test_round_trip(self):
    for vx, wz in [(0.3, 0.0), (0.0, 1.5), (-0.2, 0.7), (0.1, -2.0)]:
      left, right = body_to_wheels(vx, wz, TRACK)
      bvx, bwz = wheels_to_body(left, right, TRACK)
      self.assertAlmostEqual(bvx, vx)
      self.assertAlmostEqual(bwz, wz)

  def test_turning_left_speeds_up_the_right_wheel(self):
    left, right = body_to_wheels(0.0, 1.0, TRACK)
    self.assertLess(left, 0)
    self.assertGreater(right, 0)

  def test_saturation_keeps_the_curvature(self):
    vx, wz = 0.5, 3.0
    left, right = body_to_wheels(vx, wz, TRACK, max_wheel=0.45)
    self.assertAlmostEqual(max(abs(left), abs(right)), 0.45)
    svx, swz = wheels_to_body(left, right, TRACK)
    self.assertAlmostEqual(swz / svx, wz / vx)  # the same arc, just slower

  def test_under_the_cap_is_untouched(self):
    self.assertEqual(body_to_wheels(0.2, 0.0, TRACK, max_wheel=0.45), (0.2, 0.2))


class Integrate(unittest.TestCase):
  def test_straight(self):
    x, y, th = integrate(0, 0, 0, 0.5, 0.5, TRACK)
    self.assertAlmostEqual(x, 0.5)
    self.assertAlmostEqual(y, 0.0)
    self.assertAlmostEqual(th, 0.0)

  def test_spin_in_place(self):
    d = math.pi / 2 * TRACK / 2  # each wheel's arc for a quarter turn
    x, y, th = integrate(0, 0, 0, -d, d, TRACK)
    self.assertAlmostEqual(th, math.pi / 2)
    self.assertAlmostEqual(x, 0.0)
    self.assertAlmostEqual(y, 0.0)

  def test_quarter_circle_arc_is_exact_in_one_step(self):
    r = 0.5  # radius of the midpoint's path
    dl, dr = (r - TRACK / 2) * math.pi / 2, (r + TRACK / 2) * math.pi / 2
    x, y, th = integrate(0, 0, 0, dl, dr, TRACK)
    self.assertAlmostEqual(x, r)
    self.assertAlmostEqual(y, r)
    self.assertAlmostEqual(th, math.pi / 2)

  def test_full_circle_in_small_steps_comes_back(self):
    x = y = th = 0.0
    r, n = 0.4, 400
    for _ in range(n):
      x, y, th = integrate(x, y, th, (r - TRACK / 2) * 2 * math.pi / n, (r + TRACK / 2) * 2 * math.pi / n, TRACK)
    self.assertAlmostEqual(x, 0.0, places=9)
    self.assertAlmostEqual(y, 0.0, places=9)


class Counters(unittest.TestCase):
  def test_wrap(self):
    self.assertEqual(wrap_int32(5 - 3), 2)
    self.assertEqual(wrap_int32(-2147483648 - 2147483647), 1)  # +1 tick across the int32 wrap
    self.assertEqual(wrap_int32(2147483647 - (-2147483648)), -1)

  def test_odometry_signs_and_reset(self):
    mpt = 0.001
    o = Odometry(mpt, TRACK, left_sign=1, right_sign=-1)  # right motor mounted mirrored: forward counts down
    o.update(0, 0, 0, 0, 0.0)
    p = o.update(100, -100, 1000, -1000, 0.1)
    self.assertAlmostEqual(p.x, 0.1)
    self.assertAlmostEqual(p.theta, 0.0)
    self.assertAlmostEqual(p.vx, 1.0)
    o.rebase()  # the board reset: its counters start again at 0
    p = o.update(0, 0, 0, 0, 0.2)
    self.assertAlmostEqual(p.x, 0.1)  # no jump
    p = o.update(50, -50, 0, 0, 0.3)
    self.assertAlmostEqual(p.x, 0.15)
    self.assertAlmostEqual(p.distance, 0.15)


class RampTest(unittest.TestCase):
  def test_limits_and_reaches(self):
    r = Ramp(max_accel=0.5, max_turn_accel=4.0)
    vx, wz = r.step(1.0, 2.0, 0.1)
    self.assertAlmostEqual(vx, 0.05)
    self.assertAlmostEqual(wz, 0.4)
    for _ in range(100):
      vx, wz = r.step(0.3, -1.0, 0.1)
    self.assertAlmostEqual(vx, 0.3)
    self.assertAlmostEqual(wz, -1.0)


if __name__ == "__main__":
  unittest.main()
