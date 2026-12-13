#!/usr/bin/env python3
"""rover_cli.py: drive and check the rover from a terminal (on the Jetson, or on the PC with --sim).

  python3 rover_cli.py status                   board, settings, live telemetry, which robot.toml values are guesses
  python3 rover_cli.py monitor                  telemetry + odometry + events, until Ctrl-C (commands nothing)
  python3 rover_cli.py teleop                   keyboard driving: w/s faster/slower, a/d turn, space = stop, q = quit
  python3 rover_cli.py drive 0.2 0 --secs 2     body velocity (m/s forward, rad/s turn) for a while, then stop
  python3 rover_cli.py wheels 300 300           wheel targets in encoder ticks/s, firmware signs (bring-up)
  python3 rover_cli.py pwm 60 0                 open-loop motor power, -255..255, no speed loop (bring-up)
  python3 rover_cli.py stop | clear             stop now | clear a latched fault (after fixing its cause)
  python3 rover_cli.py calibrate motors         wheels OFF the ground: deadband, encoder direction, kff
  python3 rover_cli.py calibrate straight       on the floor: drive 1 m by odometry, tape-measure it -> wheel diameter
  python3 rover_cli.py calibrate spin           on the floor: spin 2 turns by odometry, count them -> track width
  python3 rover_cli.py gen-config [--check]     robot.toml -> firmware config.h

  --sim        use the firmware simulator on a pseudo-terminal instead of the board (no hardware; needs g++).
               With --sim the calibrations read the simulator's ground truth instead of asking for a measurement.
  --port PATH  the board's port (default: robot.toml board.port)

Every motion command stops the rover when it ends, on Ctrl-C, or on any error. The firmware stops it on its own if
this program dies (0.5 s watchdog). Nothing here is a substitute for the motor-power switch.
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import gen_config  # noqa: E402
from config import DEFAULT_PATH, load  # noqa: E402
from drivebase import RoverBase  # noqa: E402
from link import RoverLink  # noqa: E402
from simport import SimRover  # noqa: E402


class Session:
  """Opens the board (or the simulator), waits for its banner, and always stops it on the way out."""

  def __init__(self, args):
    self.robot = load(args.config)
    self.sim = SimRover(self.robot, mirror_right=args.sim_mirror_right).start() if args.sim else None
    port = self.sim.port if self.sim else (args.port or self.robot.port)
    try:
      self.link = RoverLink.open(port, self.robot.baud)
      b = self.link.wait_ready(timeout=5.0)
    except BaseException:
      if self.sim:
        self.sim.close()
      raise
    print(f"rover: firmware {b.fw} on {b.board}, driver {b.driver} ({'simulator' if self.sim else port})")
    self.base = RoverBase(self.robot, self.link)

  def truth(self):
    """The simulator's ground truth (x, y, theta), or None on real hardware."""
    x = self.link.other.get("X") if self.sim else None
    return None if x is None else (int(x[0]) / 1e6, int(x[1]) / 1e6, int(x[2]) / 1e6)

  def close(self):
    try:
      self.base.stop()
      time.sleep(0.1)
      self.base.close()
      self.link.close()
    finally:
      if self.sim:
        self.sim.close()


def hold(seconds: float, every: float, fn):
  end = time.monotonic() + seconds
  while time.monotonic() < end:
    fn()
    time.sleep(every)


def show_tel(s: Session, prefix=""):
  t, p = s.link.telemetry, s.base.odometry()
  if t is None:
    return
  r = s.robot
  print(f"{prefix}ticks {t.ticks_l:>8} {t.ticks_r:>8} | wheel m/s {r.tps_to_mps(t.tps_l):+.3f} {r.tps_to_mps(t.tps_r):+.3f}"
        f" | pwm {t.pwm_l:+4d} {t.pwm_r:+4d} | x {p.x:+.3f} y {p.y:+.3f} th {math.degrees(p.theta):+7.1f} deg")


def cmd_status(s: Session, a):
  st = s.link.query()
  print("firmware settings:", st)
  time.sleep(0.2)
  show_tel(s, "now: ")
  ph = s.robot.placeholders()
  if ph:
    print(f"robot.toml placeholders (not measured yet): {', '.join(ph)}")


def cmd_monitor(s: Session, a):
  seen = time.monotonic()
  end = time.monotonic() + (a.secs or 1e9)
  while time.monotonic() < end:
    time.sleep(0.25)
    for e in s.link.events_since(seen):
      print(f"EVENT {e.code} {e.detail}")
    seen = time.monotonic()
    show_tel(s)


def cmd_drive(s: Session, a):
  hold(a.secs, 0.05, lambda: s.base.set_velocity(a.vx, 0.0, a.wz))
  s.base.stop()
  time.sleep(0.5)
  show_tel(s, "end: ")
  tr = s.truth()
  if tr:
    print(f"sim truth: x {tr[0]:+.3f} y {tr[1]:+.3f} th {math.degrees(tr[2]):+.1f} deg")


def _hold_showing(s: Session, secs: float, send):
  seen = [time.monotonic()]

  def tick():
    send()
    show_tel(s)
    for e in s.link.events_since(seen[0]):
      print(f"EVENT {e.code} {e.detail}")
    seen[0] = time.monotonic()
  hold(secs, 0.1, tick)
  s.link.stop()


def cmd_wheels(s: Session, a):
  _hold_showing(s, a.secs, lambda: s.link.set_wheels(a.left, a.right))


def cmd_pwm(s: Session, a):
  _hold_showing(s, a.secs, lambda: s.link.set_pwm(a.left, a.right))


def cmd_stop(s: Session, a):
  s.link.stop()
  print("stopped")


def cmd_clear(s: Session, a):
  s.link.clear_fault()
  time.sleep(0.2)
  print("firmware settings:", s.link.query())


def cmd_teleop(s: Session, a):
  if not sys.stdin.isatty():
    raise SystemExit("teleop needs a terminal")
  r = s.robot
  vx = wz = 0.0
  fd = sys.stdin.fileno()
  saved = termios.tcgetattr(fd)
  print("teleop: w/s or up/down = faster/slower, a/d or left/right = turn, space = STOP, q = quit")
  tty.setcbreak(fd)
  try:
    last_print = 0.0
    while True:
      if select.select([fd], [], [], 0.05)[0]:
        k = os.read(fd, 8).decode(errors="ignore")
        if k in ("q", "Q"):
          break
        if k == " ":
          vx = wz = 0.0
          s.base.stop()
        elif k in ("w", "\x1b[A"):
          vx = min(vx + 0.05, r.max_speed_m_s)
        elif k in ("s", "\x1b[B"):
          vx = max(vx - 0.05, -r.max_speed_m_s)
        elif k in ("a", "\x1b[D"):
          wz = min(wz + 0.3, r.max_turn_rad_s)
        elif k in ("d", "\x1b[C"):
          wz = max(wz - 0.3, -r.max_turn_rad_s)
      if vx or wz:
        s.base.set_velocity(vx, 0.0, wz)
      if time.monotonic() - last_print > 0.25:
        last_print = time.monotonic()
        p = s.base.odometry()
        sys.stdout.write(f"\rcmd {vx:+.2f} m/s {wz:+.2f} rad/s | meas {p.vx:+.2f} {p.wz:+.2f} | "
                         f"x {p.x:+.2f} y {p.y:+.2f} th {math.degrees(p.theta):+6.1f}   ")
        sys.stdout.flush()
  finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    print()


def _mean_tps(s: Session, side: int, secs: float) -> float:
  vals, end = [], time.monotonic() + secs
  while time.monotonic() < end:
    t = s.link.telemetry
    if t:
      vals.append(t.tps_r if side else t.tps_l)
    time.sleep(0.05)
  return sum(vals) / max(len(vals), 1)


def _confirm(a, text: str) -> bool:
  if a.yes:
    return True
  return input(f"{text} [y/N] ").strip().lower() == "y"


def cal_motors(s: Session, a) -> dict:
  if not _confirm(a, "Wheels OFF the ground and the motor-power switch in reach?"):
    return {}
  r, out = s.robot, {}
  for side, name in ((0, "left"), (1, "right")):
    def run(p):
      pair = (p, 0) if side == 0 else (0, p)
      hold(0.6, 0.1, lambda: s.link.set_pwm(*pair))
      return _mean_tps(s, side, 0.3)
    dead, sign = None, 0
    for p in range(10, 130, 10):
      tps = run(p)
      if abs(tps) > 20:
        dead, sign = p, (1 if tps > 0 else -1)
        break
    s.link.stop()
    time.sleep(0.5)
    if dead is None:
      print(f"{name}: no movement up to PWM 120: check the motor wiring and power, and the encoder wiring")
      continue
    if sign < 0:
      key = f"invert_{name}_encoder"
      print(f"{name}: +PWM counts DOWN: flip driver.{key} in robot.toml (now {getattr(r, key)}), gen-config, reflash,"
            " then run this again")
      out[name] = {"deadband": dead, "reversed": True}
      continue
    pts = [(p, run(p)) for p in (100, 160, 220)]
    s.link.stop()
    time.sleep(0.5)
    kffs = [(p - dead) / t for p, t in pts if t > 0]
    kff = sum(kffs) / len(kffs) if kffs else float("nan")
    full = (r.pwm_max - dead) / kff if kffs else float("nan")
    print(f"{name}: moves from PWM ~{dead}, kff ~{kff:.4f} pwm per tick/s, full power ~{full:.0f} ticks/s "
          f"= {r.tps_to_mps(full):.2f} m/s")
    out[name] = {"deadband": dead, "kff": kff, "full_tps": full, "reversed": False}
  good = [v for v in out.values() if not v.get("reversed") and "kff" in v]
  if len(good) == 2:
    print(f"suggest in robot.toml: driver.deadband_pwm = {min(v['deadband'] for v in good) - 5}, "
          f"control.kff = {sum(v['kff'] for v in good) / 2:.4f}")
    slow = min(r.tps_to_mps(v["full_tps"]) for v in good)
    if slow < r.firmware_max_wheel_m_s:
      print(f"note: the slower motor tops out at {slow:.2f} m/s, under drive.firmware_max_wheel_m_s "
            f"({r.firmware_max_wheel_m_s}): lower it and max_speed_m_s to leave ~20% headroom")
  return out


def _drive_until(s: Session, vx: float, wz: float, done, limit_s: float):
  end = time.monotonic() + limit_s
  while time.monotonic() < end and not done(s.base.odometry()):
    s.base.set_velocity(vx, 0.0, wz)
    time.sleep(0.02)
  s.base.stop()
  time.sleep(1.0)


def cal_straight(s: Session, a) -> dict:
  r = s.robot
  if not _confirm(a, f"On the floor with {a.meters + 0.5:.1f} m clear ahead? Mark the start (front axle)."):
    return {}
  s.base.reset_odometry()
  v = 0.2
  stop_at = a.meters - v * v / (2 * r.max_accel_m_s2)
  _drive_until(s, v, 0.0, lambda p: p.distance >= stop_at, a.meters / v + 5)
  p = s.base.odometry()
  tr = s.truth()
  if tr:
    actual = math.hypot(tr[0], tr[1])
    print(f"sim ground truth: {actual:.4f} m")
  else:
    ans = input(f"odometry says {p.distance:.3f} m. Tape-measured distance in m (Enter to skip): ").strip()
    if not ans:
      return {"odom": p.distance}
    actual = float(ans)
  new = r.wheel_diameter_m * actual / p.distance
  print(f"odometry {p.distance:.4f} m, measured {actual:.4f} m, heading drift {math.degrees(p.theta):+.1f} deg"
        f" -> suggest drive.wheel_diameter_m = {new:.5f} (now {r.wheel_diameter_m})")
  return {"odom": p.distance, "actual": actual, "wheel_diameter_m": new}


def cal_spin(s: Session, a) -> dict:
  r = s.robot
  if not _confirm(a, "On the floor with room to spin? Put a mark on the floor in line with the front."):
    return {}
  s.base.reset_odometry()
  wz = 1.0
  stop_at = a.turns - (wz * wz / (2 * r.max_turn_accel_rad_s2)) / (2 * math.pi)
  _drive_until(s, 0.0, wz, lambda p: p.turns >= stop_at, a.turns * 2 * math.pi / wz + 5)
  p = s.base.odometry()
  tr = s.truth()
  if tr:
    # the simulator reports a wrapped angle: add whole turns from odometry's count
    whole = round(p.turns - tr[2] / (2 * math.pi))
    actual = whole + tr[2] / (2 * math.pi)
    print(f"sim ground truth: {actual:.4f} turns")
  else:
    ans = input(f"odometry says {p.turns:.3f} turns. Turns it actually made, e.g. 1.95 (Enter to skip): ").strip()
    if not ans:
      return {"odom": p.turns}
    actual = float(ans)
  new = r.track_width_m * p.turns / actual
  print(f"odometry {p.turns:.4f} turns, actual {actual:.4f} -> suggest drive.track_width_m = {new:.4f} "
        f"(now {r.track_width_m})")
  return {"odom": p.turns, "actual": actual, "track_width_m": new}


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--config", default=DEFAULT_PATH)
  ap.add_argument("--port")
  ap.add_argument("--sim", action="store_true")
  ap.add_argument("--sim-mirror-right", action="store_true", help=argparse.SUPPRESS)
  sub = ap.add_subparsers(dest="cmd", required=True)
  sub.add_parser("status")
  sub.add_parser("monitor").add_argument("--secs", type=float)
  sub.add_parser("teleop")
  sub.add_parser("stop")
  sub.add_parser("clear")
  d = sub.add_parser("drive")
  d.add_argument("vx", type=float)
  d.add_argument("wz", type=float)
  d.add_argument("--secs", type=float, default=2.0)
  for name in ("wheels", "pwm"):
    w = sub.add_parser(name)
    w.add_argument("left", type=int)
    w.add_argument("right", type=int)
    w.add_argument("--secs", type=float, default=2.0)
  c = sub.add_parser("calibrate")
  c.add_argument("what", choices=["motors", "straight", "spin"])
  c.add_argument("--meters", type=float, default=1.0)
  c.add_argument("--turns", type=float, default=2.0)
  c.add_argument("--yes", action="store_true", help="skip the safety question (tests, --sim)")
  g = sub.add_parser("gen-config")
  g.add_argument("--check", action="store_true")
  a = ap.parse_args(argv)

  if a.cmd == "gen-config":
    return gen_config.main(["--check"] if a.check else [])
  if a.cmd == "calibrate" and a.sim:
    a.yes = True
  s = Session(a)
  try:
    if a.cmd == "calibrate":
      {"motors": cal_motors, "straight": cal_straight, "spin": cal_spin}[a.what](s, a)
    else:
      globals()[f"cmd_{a.cmd}"](s, a)
  except KeyboardInterrupt:
    print("\nstopping")
  finally:
    s.close()
  return 0


if __name__ == "__main__":
  sys.exit(main())
