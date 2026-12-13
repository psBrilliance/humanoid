"""The real firmware logic (rover_core.h, built with g++ into firmware/host/rover_sim) through a pseudo-terminal,
driven by the real bridge: the same path as the Jetson -> USB -> Arduino, with simulated motors and ground truth.
Needs g++; runs in real time (~25 s)."""

import dataclasses
import math
import os
import re
import shutil
import time
import unittest

import _paths  # noqa: F401
from config import ROVER_DIR, load
from drivebase import RoverBase
from link import RoverLink
from simport import SimRover

CORE_H = os.path.join(ROVER_DIR, "firmware", "rover_drive", "rover_core.h")


def every(link, payload_fn, secs, period=0.1):
  end = time.monotonic() + secs
  while time.monotonic() < end:
    payload_fn()
    time.sleep(period)


def tel_window(link, secs):
  out, last, end = [], None, time.monotonic() + secs
  while time.monotonic() < end:
    t = link.telemetry
    if t is not None and t is not last:
      out.append(t)
      last = t
    time.sleep(0.01)
  return out


@unittest.skipUnless(shutil.which("g++"), "needs g++")
class Firmware(unittest.TestCase):
  sim_opts = {}

  def setUp(self):
    self.robot = load()
    self.sim = SimRover(self.robot, **self.sim_opts).start()
    self.link = RoverLink.open(self.sim.port, self.robot.baud)
    self.banner = self.link.wait_ready(timeout=5)

  def tearDown(self):
    self.link.close()
    self.sim.close()

  def truth(self):
    x = self.link.other["X"]
    return int(x[0]) / 1e6, int(x[1]) / 1e6, int(x[2]) / 1e6


class Protocol(Firmware):
  def test_banner_and_ping(self):
    fw = re.search(r'#define ROVER_FW "([^"]+)"', open(CORE_H).read()).group(1)
    self.assertEqual((self.banner.fw, self.banner.board, self.banner.driver, self.banner.reason),
                     (fw, "sim", self.robot.driver, "boot"))
    self.assertEqual(self.link.ping().reason, "ping")

  def test_speed_loop_holds_the_target(self):
    every(self.link, lambda: self.link.set_wheels(1000, 1000), 1.5)
    tel = tel_window(self.link, 0.5)
    self.link.set_wheels(1000, 1000)
    for side in ("tps_l", "tps_r"):  # the simulated right motor is 10% weaker: the loop makes up for it
      mean = sum(getattr(t, side) for t in tel) / len(tel)
      self.assertAlmostEqual(mean, 1000, delta=50, msg=side)
    self.assertGreater(tel[-1].pwm_r, tel[-1].pwm_l)
    self.assertGreater(tel[-1].ticks_l, tel[0].ticks_l)
    rate = (len(tel) - 1) / (tel[-1].rx - tel[0].rx)
    self.assertAlmostEqual(rate, self.robot.telemetry_hz, delta=4)

  def test_silence_trips_the_watchdog_and_the_wheels_stop(self):
    every(self.link, lambda: self.link.set_wheels(800, 800), 0.6)
    last = time.monotonic()
    ev = self.link.wait_for(lambda s: s.events_since(last, "WATCHDOG"), 1.5)[0]
    self.assertGreaterEqual(int(ev.detail), self.robot.watchdog_ms)
    self.assertLess(ev.rx - last, self.robot.watchdog_ms / 1000 + 0.25)
    self.link.wait_for(lambda s: s.telemetry.rx > ev.rx + 1.0 and abs(s.telemetry.tps_l) < 20
                       and s.telemetry.pwm_l == 0 and s.telemetry.pwm_r == 0, 3)

  def test_stop_is_immediate(self):
    every(self.link, lambda: self.link.set_wheels(1000, 1000), 0.8)
    t0 = time.monotonic()
    self.link.stop()
    t = self.link.wait_for(lambda s: s.telemetry if s.telemetry.rx > t0 + 0.06 else None, 1)
    self.assertEqual((t.pwm_l, t.pwm_r), (0, 0))

  def test_clamp(self):
    every(self.link, lambda: self.link.set_wheels(99999, -99999), 1.5)
    self.assertTrue(self.link.events_since(0, "CLAMP"))
    t = self.link.telemetry
    lim = self.robot.firmware_max_tps
    self.assertLess(abs(t.tps_l), lim * 1.1)
    self.assertLess(abs(t.tps_r), lim * 1.1)
    self.link.stop()

  def test_bad_lines_are_refused(self):
    t0 = time.monotonic()
    self.link.t.write(b"V 10 10*00\n")
    self.link.t.write(b"X 1\n")
    self.link.t.write(b"V 1\n")
    self.link.t.write(b"W" * 100 + b"\n")
    self.link.wait_for(lambda s: len(s.events_since(t0)) >= 4, 2)
    got = [(e.code, e.detail) for e in self.link.events_since(t0)]
    self.assertEqual(got[:4], [("BADSUM", ""), ("BADCMD", "X"), ("BADCMD", "args"), ("BADCMD", "long")])
    self.link.t.write(b"P\r\n")  # typed by hand in a serial monitor: no checksum, CR LF
    self.link.wait_for(lambda s: s.banner.rx > t0 and s.banner.reason == "ping", 1)

  def test_gains(self):
    self.link.set_gains(0.2, 0.5, 0.11)
    st = self.link.wait_for(lambda s: s.status, 1)
    self.assertEqual((st["kp"], st["ki"], st["kff"]), (0.2, 0.5, 0.11))


class Odometry(Firmware):
  def test_square_matches_ground_truth(self):
    base = RoverBase(self.robot, self.link, log=lambda m: None)
    try:
      for _ in range(4):
        start = base.odometry().distance
        while base.odometry().distance - start < 0.35:
          base.set_velocity(0.35, 0, 0)
          time.sleep(0.02)
        start = base.odometry().turns
        while base.odometry().turns - start < 0.24:
          base.set_velocity(0, 0, 2.0)
          time.sleep(0.02)
      base.stop()
      time.sleep(0.6)
      p, tr = base.odometry(), self.truth()
      self.assertAlmostEqual(p.x, tr[0], delta=0.01)
      self.assertAlmostEqual(p.y, tr[1], delta=0.01)
      self.assertAlmostEqual(math.degrees(math.remainder(p.theta - tr[2], 2 * math.pi)), 0, delta=1.0)
      self.assertGreater(p.distance, 4 * 0.35)
    finally:
      base.close()


class MirroredRightMotor(Firmware):
  sim_opts = {"mirror_right": True}

  def test_right_sign_makes_it_drive_straight(self):
    self.robot = dataclasses.replace(self.robot, right_sign=-1)
    base = RoverBase(self.robot, self.link, log=lambda m: None)
    try:
      every(self.link, lambda: base.set_velocity(0.25, 0, 0), 1.2, 0.02)
      base.stop()
      time.sleep(0.5)
      p, tr = base.odometry(), self.truth()
      self.assertGreater(tr[0], 0.15)
      self.assertLess(abs(tr[1]), 0.03)
      self.assertAlmostEqual(p.x, tr[0], delta=0.01)
    finally:
      base.close()


class BackwardsEncoder(Firmware):
  sim_opts = {"flip_right_encoder": True}

  def test_runaway_latches_a_fault_until_cleared(self):
    t0 = time.monotonic()
    every(self.link, lambda: self.link.set_wheels(800, 800), 1.5)
    ev = self.link.events_since(t0, "FAULT")
    self.assertTrue(ev, "no fault for a backwards encoder")
    self.assertEqual(ev[0].detail, "reversed_right")
    self.assertLess(ev[0].rx - t0, 1.0)
    t = self.link.telemetry
    self.assertEqual((t.pwm_l, t.pwm_r), (0, 0))
    self.assertGreater(len(ev), 1)  # the commands after it were refused, and said so
    self.assertEqual(self.link.query()["fault"], "reversed_right")
    self.link.clear_fault()
    time.sleep(0.1)
    self.assertEqual(self.link.query()["fault"], "none")


if __name__ == "__main__":
  unittest.main()
