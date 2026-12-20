#!/usr/bin/env python3
"""battery.py against a simulated PZEM-017 (stdlib only; no hardware): the Modbus frames byte for byte, the meter on a
real pseudo-terminal through battery.Port, and the watchdog's rules on made-up voltage / current / temperature traces.

  python3 pi/test_battery_sim.py      (or ./check pi)
"""

import json
import os
import pty
import tempfile
import threading
import time
import unittest

import battery as B


class FakeMeter:
  """A PZEM-017 at address 1: answers 0x03 / 0x04 / 0x06 / 0x42 like the real one (frames from its manual)."""

  def __init__(self, volts=24.0, amps=0.0, watts=0.0, wh=0):
    self.inp = {"volts": volts, "amps": amps, "watts": watts, "wh": wh}
    self.hold = [0x0BB8, 0x0898, 0x0001, 0x0000]  # high 30.00 V, low 22.00 V (made-up defaults), address 1, 100 A
    self.addr = 1
    self.silent = False
    self.garble = False

  def input_regs(self) -> list[int]:
    v = round(self.inp["volts"] * 100)
    a = round(self.inp["amps"] * 100)
    w = round(self.inp["watts"] * 10)
    e = int(self.inp["wh"])
    low = 0xFFFF if v < self.hold[1] else 0
    high = 0xFFFF if v > self.hold[0] else 0
    return [v, a, w & 0xFFFF, w >> 16, e & 0xFFFF, e >> 16, high, low]

  def answer(self, req: bytes) -> bytes:
    if self.silent:
      return b""
    if B.crc16(req[:-2]) != req[-2] | req[-1] << 8:
      return b""  # a real meter ignores a bad frame
    addr, func = req[0], req[1]
    if addr not in (self.addr, 0xF8):
      return b""
    if func in (0x03, 0x04):
      start, count = req[2] << 8 | req[3], req[4] << 8 | req[5]
      regs = (self.hold if func == 0x03 else self.input_regs())[start:start + count]
      if len(regs) != count:
        return B.with_crc(bytes([self.addr, func | 0x80, 0x02]))
      body = bytes([self.addr, func, 2 * count]) + b"".join(r.to_bytes(2, "big") for r in regs)
    elif func == 0x06:
      reg, val = req[2] << 8 | req[3], req[4] << 8 | req[5]
      if reg > 3 or (reg == 3 and val > 3):
        return B.with_crc(bytes([self.addr, 0x86, 0x03]))
      self.hold[reg] = val
      body = req[:6]
    elif func == 0x42:
      self.inp["wh"] = 0
      body = req[:2]
    else:
      return B.with_crc(bytes([self.addr, func | 0x80, 0x01]))
    out = B.with_crc(body)
    if self.garble:
      out = out[:-1] + bytes([out[-1] ^ 0xFF])
    return out


class Loopback:
  """The meter wired straight to the reader (no serial line): what Pzem017 writes is answered at once."""

  def __init__(self, meter: FakeMeter):
    self.meter, self.buf = meter, b""

  def reset_input_buffer(self):
    self.buf = b""

  def write(self, data: bytes):
    self.buf += self.meter.answer(data)

  def read(self, n: int, timeout: float) -> bytes:
    out, self.buf = self.buf[:n], self.buf[n:]
    return out


class Clock:
  def __init__(self, t=100.0):
    self.t = t

  def __call__(self):
    return self.t


class TestModbus(unittest.TestCase):
  def test_crc_matches_the_manuals_example(self):
    # the PZEM-017 manual's read request: 01 04 00 00 00 08 F1 CC
    self.assertEqual(B.with_crc(bytes.fromhex("010400000008")), bytes.fromhex("010400000008F1CC"))

  def test_reads_the_numbers(self):
    m = B.Pzem017(Loopback(FakeMeter(volts=25.43, amps=12.07, watts=306.9, wh=70123)))
    r = m.read()
    self.assertEqual((r["volts"], r["amps"], r["watts"], r["wh"]), (25.43, 12.07, 306.9, 70123))
    self.assertFalse(r["low_alarm"])

  def test_setup_writes_the_50a_shunt_and_the_216_alarm(self):
    fake = FakeMeter(volts=21.5)
    m = B.Pzem017(Loopback(fake))
    m.set_shunt(50)
    m.set_low_alarm(21.6)
    s = m.settings()
    self.assertEqual((s["shunt_a"], s["low_alarm_v"]), (50, 21.6))
    self.assertEqual(fake.hold[3], 1)
    self.assertTrue(m.read()["low_alarm"])

  def test_refuses_a_shunt_the_meter_doesnt_know(self):
    with self.assertRaises(ValueError):
      B.Pzem017(Loopback(FakeMeter())).set_shunt(75)

  def test_reset_energy(self):
    fake = FakeMeter(wh=55)
    B.Pzem017(Loopback(fake)).reset_energy()
    self.assertEqual(fake.inp["wh"], 0)

  def test_silent_and_garbled_meters_raise(self):
    fake = FakeMeter()
    m = B.Pzem017(Loopback(fake), timeout=0.05)
    fake.silent = True
    with self.assertRaisesRegex(B.MeterError, "no reply"):
      m.read()
    fake.silent, fake.garble = False, True
    with self.assertRaisesRegex(B.MeterError, "CRC"):
      m.read()

  def test_the_meters_error_reply(self):
    m = B.Pzem017(Loopback(FakeMeter()))
    with self.assertRaisesRegex(B.MeterError, "refused"):
      m.write(0x0009, 1)

  def test_over_a_real_serial_line(self):
    """battery.Port on one end of a pseudo-terminal, the fake meter on the other (8N2 isn't checked by a pty)."""
    master, slave = pty.openpty()
    fake = FakeMeter(volts=24.87, amps=3.1)
    stop = threading.Event()

    def serve():
      buf = b""
      while not stop.is_set():
        try:
          buf += os.read(master, 64)
        except OSError:
          return
        while len(buf) >= 8 or (len(buf) >= 4 and buf[1] == 0x42):
          n = 4 if buf[1] == 0x42 else 8
          os.write(master, fake.answer(buf[:n]))
          buf = buf[n:]

    th = threading.Thread(target=serve, daemon=True)
    th.start()
    port = B.Port(os.ttyname(slave))
    try:
      m = B.Pzem017(port)
      self.assertEqual(m.read()["volts"], 24.87)
      m.set_shunt(50)
      self.assertEqual(m.settings()["shunt_a"], 50)
    finally:
      stop.set()
      port.close()
      os.close(slave)
      os.close(master)


class TestWatchdog(unittest.TestCase):
  def feed(self, wd, t0, t1, volts, amps=2.0, dt=0.1):
    t = t0
    while t <= t1 + 1e-9:
      wd.meter(t, volts, amps)
      wd.tick(t)
      t += dt
    return t

  def test_a_short_dip_is_fine_a_long_one_stops(self):
    wd = B.Watchdog(B.Rules(), t0=0)
    self.feed(wd, 0, 12, 25.5)
    self.feed(wd, 12.1, 12.4, 20.9)  # 0.3 s under 21.6: a hard step
    self.feed(wd, 12.5, 13, 25.5)
    self.assertEqual(wd.state, "ok")
    self.feed(wd, 13.1, 13.7, 21.0)  # 0.6 s under
    self.assertEqual(wd.state, "stop")
    self.assertIn("21.6", wd.reason)

  def test_the_stop_latches(self):
    wd = B.Watchdog(B.Rules(), t0=0)
    self.feed(wd, 0, 1, 21.0)
    self.feed(wd, 1.1, 20, 26.0)
    self.assertEqual(wd.state, "stop")

  def test_empty_and_charge_soon_on_the_average(self):
    wd = B.Watchdog(B.Rules(), t0=0)
    self.feed(wd, 0, 12, 24.2)
    self.assertEqual(wd.state, "warn")
    self.feed(wd, 12.1, 30, 22.9)  # under 23.1 on average, never under 21.6
    self.assertEqual(wd.state, "stop")
    self.assertIn("empty", wd.reason)

  def test_no_average_rules_on_the_bench_supply(self):
    wd = B.Watchdog(B.Rules(supply="psu"), t0=0)
    self.feed(wd, 0, 30, 22.5)  # a 22.5 V supply: the dip rule only
    self.assertEqual(wd.state, "ok")
    self.feed(wd, 30.1, 31, 21.0)
    self.assertEqual(wd.state, "stop")

  def test_current_over_17a_for_a_second(self):
    wd = B.Watchdog(B.Rules(), t0=0)
    self.feed(wd, 0, 0.5, 25.0, amps=19.0)  # half a second: a hard push
    self.feed(wd, 0.6, 2, 25.0, amps=8.0)
    self.assertEqual(wd.state, "ok")
    self.feed(wd, 2.1, 3.2, 25.0, amps=18.0)
    self.assertEqual(wd.state, "stop")
    self.assertIn("17 A", wd.reason)

  def test_temperature(self):
    wd = B.Watchdog(B.Rules(), t0=0)
    wd.temp(0, 46.0)
    self.assertEqual(wd.state, "ok")
    ok, why = wd.can_start()
    self.assertFalse(ok)
    self.assertIn("cool", why)
    wd.temp(1, 50.5)
    self.assertEqual(wd.state, "stop")
    wd2 = B.Watchdog(B.Rules(), t0=0)
    wd2.temp(0, None)  # no probe: no verdict from it
    self.assertEqual(wd2.can_start(), (True, ""))

  def test_a_silent_meter_stops(self):
    wd = B.Watchdog(B.Rules(), t0=0)
    self.feed(wd, 0, 1, 25.0)
    wd.tick(2.5)
    self.assertEqual(wd.state, "ok")
    wd.tick(3.1)
    self.assertEqual(wd.state, "stop")
    self.assertIn("silent", wd.reason)


class TestProbe(unittest.TestCase):
  def test_reads_the_hottest_probe_and_skips_bad_ones(self):
    with tempfile.TemporaryDirectory() as d:
      for name, text in (("28-aaa", "50 01 4b 46 7f ff 0c 10 1c : crc=1c YES\n50 01 4b 46 7f ff 0c 10 1c t=21062\n"),
                         ("28-bbb", "e8 01 4b 46 7f ff 0c 10 52 : crc=52 YES\ne8 01 4b 46 7f ff 0c 10 52 t=30500\n"),
                         ("28-ccc", "00 00 00 00 00 00 00 00 00 : crc=00 NO\n00 00 00 00 00 00 00 00 00 t=99000\n"),
                         ("28-ddd", "50 05 4b 46 7f ff 0c 10 1c : crc=1c YES\n50 05 4b 46 7f ff 0c 10 1c t=85000\n")):
        os.mkdir(os.path.join(d, name))
        with open(os.path.join(d, name, "w1_slave"), "w") as f:
          f.write(text)
      self.assertEqual(B.read_probe(os.path.join(d, "28-aaa")), 21.062)
      self.assertIsNone(B.read_probe(os.path.join(d, "28-ccc")))
      self.assertEqual(B.pack_temp(d), 30.5)  # 85.0 is the probe's power-on value, not a reading
    with tempfile.TemporaryDirectory() as d:
      self.assertIsNone(B.pack_temp(d))


class TestMonitor(unittest.TestCase):
  def test_publishes_and_logs(self):
    with tempfile.TemporaryDirectory() as d:
      out, csv = os.path.join(d, "bat.json"), os.path.join(d, "bat.csv")
      fake = FakeMeter(volts=25.1, amps=4.0, watts=100.4, wh=10)
      res = B.monitor(B.Pzem017(Loopback(fake)), B.Rules(), out, csv, seconds=0.5, hz=50, temp_reader=lambda: 24.5)
      self.assertTrue(res["ok"])
      self.assertGreater(res["samples"], 10)
      st = B.read_state(out)
      self.assertEqual((st["state"], st["volts"], st["can_start"]), ("ok", 25.1, True))
      with open(csv) as f:
        rows = f.read().splitlines()
      self.assertEqual(rows[0].split(",")[:3], ["wall", "t", "volts"])
      self.assertGreater(len(rows), 10)

  def test_a_dip_mid_run_stops_and_says_why(self):
    with tempfile.TemporaryDirectory() as d:
      out = os.path.join(d, "bat.json")
      fake = FakeMeter(volts=25.0)
      threading.Timer(0.3, lambda: fake.inp.update(volts=20.5)).start()
      res = B.monitor(B.Pzem017(Loopback(fake)), B.Rules(), out, None, seconds=1.2, hz=50, temp_reader=None)
      self.assertFalse(res["ok"])
      self.assertEqual(B.read_state(out)["state"], "stop")
      self.assertIn("21.6", res["reason"])

  def test_the_meter_unplugged_mid_run(self):
    with tempfile.TemporaryDirectory() as d:
      out = os.path.join(d, "bat.json")
      fake = FakeMeter(volts=25.0)
      threading.Timer(0.2, lambda: setattr(fake, "silent", True)).start()
      rules = B.Rules(silent_s=0.5)
      m = B.Pzem017(Loopback(fake), timeout=0.02)
      res = B.monitor(m, rules, out, None, seconds=1.2, hz=50, temp_reader=None)
      self.assertFalse(res["ok"])
      self.assertIn("silent", res["reason"])
      self.assertGreater(res["errors"], 0)

  def test_read_state_is_a_stop_when_blind(self):
    with tempfile.TemporaryDirectory() as d:
      out = os.path.join(d, "bat.json")
      self.assertEqual(B.read_state(out)["state"], "stop")  # no monitor
      B.write_json(out, {"mono": 50.0, "state": "ok", "reason": ""})
      self.assertEqual(B.read_state(out, clock=Clock(50.5))["state"], "ok")
      old = B.read_state(out, clock=Clock(52.0))
      self.assertEqual(old["state"], "stop")
      self.assertIn("silent", old["reason"])
      with open(out, "w") as f:
        f.write("{half")
      self.assertEqual(B.read_state(out)["state"], "stop")

  def test_rate(self):
    fake = FakeMeter(volts=25.0)
    m = B.Pzem017(Loopback(fake))
    stop = threading.Event()

    def wiggle():  # the real meter updates its numbers about once a second (to be measured): here every 0.1 s
      while not stop.wait(0.1):
        fake.inp["volts"] = 25.0 if fake.inp["volts"] != 25.0 else 24.9

    th = threading.Thread(target=wiggle, daemon=True)
    th.start()
    try:
      res = B.measure_rate(m, seconds=0.75)
    finally:
      stop.set()
    self.assertTrue(res["ok"])
    self.assertAlmostEqual(res["update_every_s"], 0.1, delta=0.04)
    flat = B.measure_rate(B.Pzem017(Loopback(FakeMeter())), seconds=0.2)
    self.assertFalse(flat["ok"])
    self.assertIn("load", flat["note"])


class TestCommandLine(unittest.TestCase):
  def test_no_meter_plugged_in(self):
    import contextlib, io
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
      rc = B.main(["--port", "/dev/nonexistent-rs485", "status"])
    self.assertEqual(rc, 1)
    res = json.loads(buf.getvalue().split("RESULT ", 1)[1])
    self.assertFalse(res["ok"])


if __name__ == "__main__":
  unittest.main()
