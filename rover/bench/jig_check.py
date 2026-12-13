#!/usr/bin/env python3
"""jig_check.py: is the rover's board counting the Uno encoder jig's pulses right? (bench step 2, no motors)

The jig (firmware/encoder_jig) plays a fixed pattern of wheel speeds. This reads the rover board's telemetry for one
full cycle and checks that every step of the pattern shows up with the right speed and sign on each side.

    python3 bench/jig_check.py [--port /dev/ttyACM0] [--secs 12]
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time

ROVER = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROVER, "bridge"))

from config import load  # noqa: E402
from link import RoverLink  # noqa: E402

JIG = os.path.join(ROVER, "firmware", "encoder_jig", "encoder_jig.ino")


def pattern() -> list[tuple[int, int, int]]:
  """AUTO_PATTERN from the jig's source, so the two can't drift apart."""
  body = re.search(r"AUTO_PATTERN\[\]\[3\] = \{(.*?)\};", open(JIG).read(), re.S).group(1)
  return [tuple(int(v) for v in m) for m in re.findall(r"\{(-?\d+), (-?\d+), (\d+)\}", body)]


def check(samples, steps, tol=0.03):
  """samples: [(board_ms, ticks_l, ticks_r, tps_l, tps_r)]. For each pattern step, the board's tick rate measured over
  the samples whose reported speed matches it. Returns [(want_l, want_r, got_l, got_r, seconds, ok)]."""
  out = []
  for want_l, want_r, _ in steps:
    def near(v, want):
      return abs(v - want) <= max(abs(want) * 0.1, 15)
    dt = dl = dr = 0
    for a, b in zip(samples, samples[1:]):
      if near(a[3], want_l) and near(a[4], want_r) and near(b[3], want_l) and near(b[4], want_r):
        dt += b[0] - a[0]
        dl += b[1] - a[1]
        dr += b[2] - a[2]
    if dt < 1000:  # less than a second of it: not seen
      out.append((want_l, want_r, None, None, dt / 1000, False))
      continue
    got_l, got_r = dl * 1000 / dt, dr * 1000 / dt
    ok = all(abs(g - w) <= max(abs(w) * tol, 3) for g, w in ((got_l, want_l), (got_r, want_r)))
    out.append((want_l, want_r, got_l, got_r, dt / 1000, ok))
  return out


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--port")
  ap.add_argument("--secs", type=float, default=12.0)
  a = ap.parse_args()
  robot = load()
  link = RoverLink.open(a.port or robot.port, robot.baud)
  try:
    b = link.wait_ready()
    print(f"rover board: {b.board}, firmware {b.fw}; listening {a.secs:.0f} s (send it nothing)")
    samples, last = [], None
    end = time.monotonic() + a.secs
    while time.monotonic() < end:
      t = link.telemetry
      if t is not None and t is not last:
        samples.append((t.ms, t.ticks_l, t.ticks_r, t.tps_l, t.tps_r))
        last = t
      time.sleep(0.005)
  finally:
    link.close()
  results = check(samples, pattern())
  for want_l, want_r, got_l, got_r, secs, ok in results:
    got = "not seen" if got_l is None else f"counted {got_l:+7.1f} {got_r:+7.1f} ticks/s over {secs:.1f} s"
    print(f"{'OK  ' if ok else 'FAIL'} jig {want_l:+5d} {want_r:+5d} -> {got}")
  good = all(r[-1] for r in results)
  if not good:
    print("check: the 6 wires (D2-D2, D3-D3, D4-D4, D5-D5, 5V-5V, GND-GND); a wrong sign = B wire on the wrong pin")
  print("jig check passed" if good else "jig check FAILED")
  return 0 if good else 1


if __name__ == "__main__":
  sys.exit(main())
