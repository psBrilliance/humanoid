"""The link and RoverBase against an in-process fake board (no simulator, no pty): framing, parsing, waiting,
the bridge's own command timeout, and odometry across a board reset."""

import dataclasses
import queue
import threading
import time
import unittest

import _paths  # noqa: F401
from config import load
from drivebase import RoverBase
from link import RoverLink, frame, parse


class FakePort:
  def __init__(self):
    self.rx = queue.Queue()
    self.tx = []
    self.closed = False

  def feed(self, *payloads, raw=b""):
    self.rx.put(raw + b"".join(frame(p) for p in payloads))

  def read(self, timeout):
    try:
      return self.rx.get(timeout=timeout)
    except queue.Empty:
      return b""

  def write(self, data):
    self.tx.append(data.decode())

  def close(self):
    self.closed = True

  def sent(self, kind):
    return [parse(t) for t in self.tx if parse(t) and parse(t)[0] == kind]


def wait_until(pred, timeout=2.0):
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    if pred():
      return True
    time.sleep(0.01)
  return False


class Framing(unittest.TestCase):
  def test_round_trip(self):
    self.assertEqual(frame("V 10 -20"), b"V 10 -20*78\n")
    self.assertEqual(parse("V 10 -20*78"), ["V", "10", "-20"])
    self.assertEqual(parse(frame("T 1 2 3 4 5 6 7").decode()), ["T"] + list("1234567"))

  def test_rejects(self):
    self.assertIsNone(parse("V 10 -20"))  # no checksum
    self.assertIsNone(parse("V 10 -20*00"))  # wrong
    self.assertIsNone(parse("V 10 -20*ZZ"))
    self.assertIsNone(parse("V 10 -20*7"))


class Link(unittest.TestCase):
  def setUp(self):
    self.port = FakePort()
    self.got = []
    self.link = RoverLink(self.port, on_telemetry=self.got.append)

  def tearDown(self):
    self.link.close()

  def test_telemetry_events_and_bad_lines(self):
    whole = frame("T 100 5 -6 50 -60 30 -31")
    self.port.rx.put(b"garbage\n" + frame("E WATCHDOG 512") + whole[:9])  # a line split across two reads
    self.port.rx.put(whole[9:] + b"T 1 2*00\n")
    self.assertTrue(wait_until(lambda: self.link.telemetry is not None and self.link.bad_lines == 2))
    t = self.link.telemetry
    self.assertEqual((t.ms, t.ticks_l, t.ticks_r, t.tps_l, t.tps_r, t.pwm_l, t.pwm_r), (100, 5, -6, 50, -60, 30, -31))
    self.assertEqual(self.got, [t])
    self.assertEqual([(e.code, e.detail) for e in self.link.events_since(0)], [("WATCHDOG", "512")])

  def test_wait_ready_pings_a_board_that_did_not_reset(self):
    def board():
      wait_until(lambda: self.port.sent("P"), 3)
      self.port.feed("R 0.1.0 mega two_pwm ping")
    threading.Thread(target=board, daemon=True).start()
    b = self.link.wait_ready(timeout=3, ping_after=0.1)
    self.assertEqual((b.fw, b.board, b.driver, b.reason), ("0.1.0", "mega", "two_pwm", "ping"))
    self.assertEqual(self.link.boots, 0)

  def test_wait_ready_times_out(self):
    with self.assertRaises(TimeoutError):
      self.link.wait_ready(timeout=0.3, ping_after=0.1)

  def test_status(self):
    def board():
      wait_until(lambda: self.port.sent("Q"), 2)
      self.port.feed("Q 1777 3232 500 100 600 120 0 3 stall_left")
    threading.Thread(target=board, daemon=True).start()
    st = self.link.query()
    self.assertEqual(st["max_tps"], 1777)
    self.assertAlmostEqual(st["kff"], 0.12)
    self.assertEqual(st["watchdog_trips"], 3)
    self.assertEqual(st["fault"], "stall_left")

  def test_long_garbage_without_newline_is_dropped(self):
    self.port.rx.put(b"x" * 600)
    self.port.feed("E CLAMP 9999 0")
    self.assertTrue(wait_until(lambda: self.link.events_since(0, "CLAMP")))
    self.assertGreaterEqual(self.link.bad_lines, 1)


class Base(unittest.TestCase):
  def setUp(self):
    self.robot = dataclasses.replace(load(), cmd_timeout_s=0.2, max_accel_m_s2=50.0, max_turn_accel_rad_s2=200.0)
    self.port = FakePort()
    self.link = RoverLink(self.port)
    self.logs = []
    self.base = RoverBase(self.robot, self.link, log=self.logs.append)

  def tearDown(self):
    self.base.close()
    self.link.close()

  def test_velocity_becomes_wheel_ticks(self):
    want = round(self.robot.mps_to_tps(0.2))
    end = time.monotonic() + 0.3
    while time.monotonic() < end:
      self.base.set_velocity(0.2, 0.0, 0.0)
      time.sleep(0.02)
    v = self.port.sent("V")[-1]
    self.assertEqual((int(v[1]), int(v[2])), (want * self.robot.left_sign, want * self.robot.right_sign))

  def test_capped_at_max_speed(self):
    end = time.monotonic() + 0.3
    while time.monotonic() < end:
      self.base.set_velocity(5.0, 0.0, 0.0)
      time.sleep(0.02)
    v = self.port.sent("V")[-1]
    self.assertLessEqual(abs(int(v[1])), round(self.robot.mps_to_tps(self.robot.max_speed_m_s)))

  def test_goes_quiet_then_stops_by_itself(self):
    self.base.set_velocity(0.2, 0.0, 0.0)
    self.assertTrue(wait_until(lambda: self.port.sent("V"), 1))
    self.assertTrue(wait_until(lambda: self.port.sent("S"), 1.5))
    self.assertEqual(self.base.timeouts, 1)
    n = len(self.port.sent("V"))
    time.sleep(0.2)
    self.assertEqual(len(self.port.sent("V")), n)  # and stays quiet

  def test_sideways_is_ignored_with_one_warning(self):
    self.base.set_velocity(0.0, 0.3, 0.0)
    self.base.set_velocity(0.0, 0.3, 0.0)
    self.assertEqual(sum("sideways" in m for m in self.logs), 1)

  def test_board_reset_does_not_move_the_pose(self):
    mpt = self.robot.m_per_tick
    self.port.feed("T 10 0 0 0 0 0 0", "T 60 1000 1000 0 0 0 0")
    self.assertTrue(wait_until(lambda: abs(self.base.odometry().x - 1000 * mpt * self.robot.left_sign) < 1e-9))
    self.port.feed("R 0.1.0 mega two_pwm boot", "T 5 0 0 0 0 0 0", "T 55 100 100 0 0 0 0")
    self.assertTrue(wait_until(lambda: self.base.resets_seen == 1))
    self.assertTrue(wait_until(lambda: abs(self.base.odometry().x - 1100 * mpt * self.robot.left_sign) < 1e-9))


if __name__ == "__main__":
  unittest.main()
