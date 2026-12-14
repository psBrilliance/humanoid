#!/usr/bin/env python3
"""RobStride 01 first-motion tool (bench only; motor clamped, the builder's go-ahead).

Separate from the read-only robstride_at.py on purpose. It reuses that file's
framing and adds ENABLE, MIT operation control and WRITE_PARAM, with hard caps:

  * canTimeout is written (RAM only, lost at power-off) and read back before
    every enable, so the motor disables itself if the Pi stops talking.
  * gains kp <= 150 N*m/rad, kd <= 3 N*m*s/rad (raised 2026-11-23 with the builder's OK for stiffer tests,
    up to half power); moves <= 1 rad, <= 1 rad/s (knee-swing: the knee test's range between its
    hard stops, found at 8.6 deg/s and 1 N*m first; the builder asked for it 2026-11-29; hip-swing: the same for the
    2-joint rig's hip, carrying the leg's weight, 2026-11-30).
  * abort (then disable) on: feedback torque > 4 N*m, tracking error > 0.4 rad,
    temperature > 60 C, any fault bit, or 0.1 s without feedback.
  * the motor is always disabled on exit (finally, Ctrl-C, SIGTERM, SIGHUP).

MIT frame (comm type 1): extra = torque feed-forward (uint16), data = >HHHH
(position, velocity, kp, kd). RS01 ranges: position +-4pi rad, velocity +-44
rad/s, torque +-17 N*m, kp 0..500, kd 0..5 (dawnmainak/Robstride_Control_Gui
protocol.py, model "rs-01").

Usage (on the Pi):
  python3 robstride_move.py watchdog --id 127 [--ticks 4000]   # zero torque; mode bits stay 'running' (not a valid test)
  python3 robstride_move.py watchdog-spin --id 127 [--ticks 20000|0]  # 0.3 rad/s spin, then silence: does it stop?
  python3 robstride_move.py wiggle --id 127 [--amp 0.5] [--period 4] [--kp 5] [--kd 0.3]
  python3 robstride_move.py friction|breakaway|step|sine --id 127 --ticks 4000 [--save x.csv]  # system ID
  python3 robstride_move.py spin --id 127 [--rpm 30] [--seconds 30] [--save x.csv]  # unloaded only: continuous speed spin
  python3 robstride_move.py scale --id 127 --levels 1,2,3,4,5,6 [--dir auto|+1|-1] [--hold 6] [--arm 0.10]  # hook-scale torque
  python3 robstride_move.py soak --id 127 --torque 3.5 --minutes 30 [--dir auto]  # heat soak: arm pressed on a stop post
  python3 robstride_move.py knee-swing --id 1 --ticks 4000 [--speed 0.5] [--margin 0.14] [--cycles 3] [--kp 20]  # knee test
  python3 robstride_move.py knee-soak --id 1 --ticks 4000 --dir +1 [--torque 3.5] [--minutes 30]  # knee heat soak on a stop
  python3 robstride_move.py hip-swing --id 2 --ticks 4000 [--speed 0.35] [--margin 0.14] [--cycles 3] [--kp 20]  # 2-joint rig hip (carries the leg)
  python3 robstride_move.py leg-walk --id 2 --knee-id 3 --ticks 4000 [--slow 8] [--cycles 2] [--kp 20]  # 2-joint rig: hip + knee walk in the air
  python3 robstride_move.py foot-record --id 4 --lo-id 5 [--seconds 60]   # read only: move the foot by hand, it records
  python3 robstride_move.py ankle-swing --id 4 --lo-id 5 --ticks 4000 [--from-csv runs/run_N.csv] [--span small|full] [--speed 0.15] [--cycles 2] [--kp 15]
                                         # leg D's ankle: the foot circled by hand (motors limp), then both ankle motors sweep the foot
  python3 robstride_move.py leg-walk4 --id 2 --knee-id 3 --hi-id 4 --lo-id 5 --ticks 4000 [--slow 8] [--cycles 2] [--kp 20]
                                         # leg D, all four motors: ankle calibration by hand, then hip + knee + ankle walk in the air
  python3 robstride_move.py bus-test --id 2 --with 3 --ticks 4000 [--rates 100,200,333] [--seconds 3]  # reply times, nothing driven
  python3 robstride_move.py hip-feel --id 6 --joint roll --ticks 4000 [--hold 3] [--margin 0.14]  # the new hip: one joint
                                         # feels for both stops at a crawl, weighs what it carries, checks the CAD range
  python3 robstride_move.py hip-record --id 1 [--joint auto|all --yaw-id 1 --roll-id 6 --pitch-id 2 --knee-id 3]  # the hip by hand, read only
  python3 robstride_move.py set-id --id 127 --new-id 3   # give the motor a new CAN ID (disabled motor; verified by chip id)
Every command ends with one line `RESULT {json}` (summary, abort reason, last feedback).
Any command takes --can can0 (before the command) to talk through a SocketCAN adapter (robstride_can.py) instead.
"""

import argparse
import csv
import functools
import json
import math
import os
import signal
import struct
import sys
import threading
import time
import zlib

import robstride_at as at

ENABLE, MIT, WRITE_PARAM, SET_ID = 3, 1, 18, 7
CAN_TIMEOUT = 0x7028
KP_MAX, KD_MAX = 500.0, 5.0  # RS01 encoding ranges
# Hard safety caps (bench first motion).
CAP_KP, CAP_KD, CAP_AMP, CAP_SPEED = 150.0, 3.0, 1.0, 1.0
ABORT_TORQUE, ABORT_TRACK, ABORT_TEMP, ABORT_SILENCE = 4.0, 0.4, 60.0, 0.1
RATE = 100.0  # Hz
BUS = {"rate": RATE, "group": 0}  # the multi-motor loop (run2): ticks per second, and at most this many commands per
#   serial write (0 = all in one). Runs 157 / 159 (2026-12-07): with four motors sent back to back, whichever was 4th went
#   silent (the adapter drops it), so leg-walk4 sends in pairs, each pair's replies collected before the next goes out
#   (two at once: run 146, no losses); a tick then takes ~10 ms, so it runs at 50 Hz (the walking policy's own rate).


class Abort(Exception):
  pass


# Machine-readable summary: commands add keys, main() prints it last as one line
# `RESULT {json}` (always, also after an abort), for the robot-lab app.
RESULT: dict = {}


def fb_dict(fb) -> dict | None:
  if fb is None:
    return None
  _t, p, v, tq, temp, mode, faults = fb
  return {"pos": round(p, 4), "vel": round(v, 3), "torque": round(tq, 3), "temp": round(temp, 1), "mode": mode, "faults": faults}


# STOP (Robot Lab's button: SIGTERM; SIGHUP if its ssh goes): the builder, 2026-12-12: "The stop button needs to be a
# brake not a power off". The first one aborts the tool, whose abort brakes the leg down (_brake: leg-walk6, hip-feel);
# any after it, or one while a brake is under way, changes nothing (the power switch is the hard stop)
STOP = {"pressed": 0, "braking": False}


def _stop(signum, _frame):
  STOP["pressed"] += 1
  if STOP["braking"] or STOP["pressed"] > 1:
    _say(f"STOP again (signal {signum}): already braking the leg down; the power switch is the hard stop")
    return
  raise Abort(f"signal {signum}")


def _say(msg: str) -> None:
  """print, but a console that's gone (Robot Lab's ssh dropped: a broken pipe) never stops a brake."""
  try:
    print(msg, flush=True)
  except OSError:
    pass


def to_u16(x: float, span: float, signed: bool = True) -> int:
  v = (x + span) / (2 * span) if signed else x / span
  return max(0, min(0xFFFF, round(v * 0xFFFF)))


class Motor:
  def __init__(self, bus: "at.Bus", dev: int):
    self.bus, self.dev = bus, dev
    self.enabled = False
    self.last = None  # (time, pos, vel, torque, temp, mode, faults)

  def tx(self, comm: int, extra: int, data: bytes = b"\x00" * 8) -> None:
    self.t_tx = time.monotonic()
    self.bus.ser.write(at.encode(comm, extra, self.dev, data))
    self.bus.ser.flush()

  def poll(self, seconds: float = 0.0):
    """Collect frames for `seconds` (0 = whatever is waiting); return this motor's newest feedback. With two motors
    on the bus (leg-walk), the other motor's replies read here are kept for it (bus.fb_stash), not thrown away; a kept
    reply counts only if it came after this motor's last command."""
    stash = self.bus.__dict__.setdefault("fb_stash", {})
    got = stash.pop(self.dev, None)
    if got is not None and got[0] < getattr(self, "t_tx", 0.0):
      got = None  # older than our last command: stale
    for comm, extra, _dev, data in self.bus.recv(seconds if seconds > 0 else 0.002):
      if comm == at.OPERATION_STATUS and len(data) == 8:
        fb = _fb_from(extra, data, getattr(self.bus, "rx_t", None))
        if (extra & 0xFF) == self.dev:
          got = fb
        else:
          stash[extra & 0xFF] = fb
    if got is not None:
      self.last = got
    return got

  def read_param(self, idx: int, fmt: str):
    self.bus.send(at.READ_PARAM, self.dev, struct.pack("<HHL", idx, 0, 0))
    for comm, _e, _d, data in self.bus.recv(0.1):
      if comm == at.READ_PARAM and len(data) >= 8 and struct.unpack("<H", data[:2])[0] == idx:
        return struct.unpack("<" + fmt, data[4 : 4 + struct.calcsize("<" + fmt)])[0]
    return None

  def write_u32(self, idx: int, value: int) -> None:
    self.tx(WRITE_PARAM, at.HOST_ID, struct.pack("<HHL", idx, 0, value))
    self.poll(0.05)

  def enable(self):
    self.tx(ENABLE, at.HOST_ID)
    self.enabled = True
    return self.poll(0.05)

  def disable(self):
    for _ in range(3):
      self.tx(at.DISABLE, at.HOST_ID)
      time.sleep(0.01)
    self.enabled = False
    return self.poll(0.05)

  def mit(self, pos: float, vel: float = 0.0, kp: float = 0.0, kd: float = 0.0, tff: float = 0.0) -> None:
    self.t_tx = time.monotonic()
    self.bus.ser.write(mit_frame(self.dev, pos, vel, kp, kd, tff))
    self.bus.ser.flush()


def mit_frame(dev: int, pos: float, vel: float = 0.0, kp: float = 0.0, kd: float = 0.0, tff: float = 0.0) -> bytes:
  """One MIT command (comm type 1), gains capped."""
  kp, kd = min(kp, CAP_KP), min(kd, CAP_KD)
  data = struct.pack(">HHHH", to_u16(pos, at.RS01_POS), to_u16(vel, at.RS01_VEL), to_u16(kp, KP_MAX, False), to_u16(kd, KD_MAX, False))
  return at.encode(MIT, to_u16(tff, at.RS01_TORQUE), dev, data)


def send_all(motors: list, cmds: list) -> None:
  """Every motor's MIT command in one serial write and one flush (the bus test compares this with one write each)."""
  frames = b"".join(mit_frame(m.dev, *c) for m, c in zip(motors, cmds))
  t = time.monotonic()
  for m in motors:
    m.t_tx = t
  motors[0].bus.ser.write(frames)
  motors[0].bus.ser.flush()


def _fb_from(extra: int, data: bytes, t_rx: float | None = None):
  """(time, pos, vel, torque, temp, mode, faults) from a type-2 feedback frame. t_rx: when it arrived (the SocketCAN bus
  knows: robstride_can's rx_t), else now."""
  p, v, t, temp = struct.unpack(">HHHH", data)
  faults = [n for b, n in at.FAULT_BITS.items() if extra & (1 << b)]
  mode = at.MODES.get((extra >> 14) & 0x3, "?")
  return (time.monotonic() if t_rx is None else t_rx, at.u16_to(p, at.RS01_POS), at.u16_to(v, at.RS01_VEL), at.u16_to(t, at.RS01_TORQUE), temp * 0.1, mode, faults)


MIN_RTT = 0.0014  # s: no reply comes back faster (bench: 1.54 ms at least, runs 134-146); one sooner answers an older command
#   (the serial AT adapter, replies stamped when read; a SocketCAN bus stamps arrivals and brings its own: bus.min_rtt)


def poll_all(motors: list, deadline: float) -> list:
  """One reply per motor, newer than its last command, reading the shared bus until each has one or the deadline
  passes; replies for other ids go to bus.fb_stash. (Run 142: polling the motors one by one left the hip's reply,
  read during the knee's poll, sitting in the stash when the tick timed out; the next command made it stale, so the
  hip lost 2 replies in 3 and the walk stopped on "no feedback".) A reply decoded less than MIN_RTT after the motor's
  last command answers an older one: it doesn't count (it made late ticks look like 0.2 ms replies). Over SocketCAN
  (robstride_can) each reply carries its arrival time and the bus's own min_rtt (0.2 ms) applies."""
  bus = motors[0].bus
  min_rtt = getattr(bus, "min_rtt", MIN_RTT)
  stash = bus.__dict__.setdefault("fb_stash", {})
  heard = bus.__dict__.setdefault("heard", {})  # dev -> when any status frame from it last came in (late or not)
  want = {m.dev: m for m in motors}
  got = {}
  for dev, m in want.items():
    fb = stash.pop(dev, None)
    if fb is not None and fb[0] >= getattr(m, "t_tx", 0.0) + min_rtt:
      got[dev] = fb
  while len(got) < len(want) and time.monotonic() < deadline:
    for comm, extra, _dev, data in bus.recv(max(0.0, min(0.001, deadline - time.monotonic()))):
      if comm == at.OPERATION_STATUS and len(data) == 8:
        dev = extra & 0xFF
        heard[dev] = time.monotonic()
        if dev in want:
          fb = _fb_from(extra, data, getattr(bus, "rx_t", None))
          if fb[0] >= getattr(want[dev], "t_tx", 0.0) + min_rtt:
            got[dev] = fb
        else:
          stash[dev] = _fb_from(extra, data, getattr(bus, "rx_t", None))
  out = []
  for m in motors:
    fb = got.get(m.dev)
    if fb is not None:
      m.last = fb
    out.append(fb)
  return out


def exchange(motors: list, cmds: list, t_cmd: float) -> list:
  """One tick's commands out and replies in (run2). BUS["group"] 0 (or as many as the motors): all in one write, replies
  awaited up to 80% of the period (8 ms at 100 Hz; bus test 146: one write each lost 16% of replies at 100 Hz, one write for all 0%). Else in groups of
  that many, in order, each group's replies awaited (up to 8 ms) before the next group goes out, the whole tick within
  85% of the period: never more than `group` commands in the adapter at once (runs 157 / 159)."""
  return _exchange_at(motors, cmds, t_cmd, 1.0 / BUS["rate"])


def _exchange_at(motors: list, cmds: list, t_cmd: float, period: float) -> list:
  """exchange() for a tick of `period` s (think() holds at its own, slower rate)."""
  g = BUS["group"]
  if not g or g >= len(motors):
    send_all(motors, cmds)
    return poll_all(motors, t_cmd + 0.8 * period)  # 8 ms at 100 Hz; four replies take ~9.2 ms: 50 Hz
  end = t_cmd + 0.85 * period
  out: list = []
  for i in range(0, len(motors), g):
    ms = motors[i:i + g]
    send_all(ms, cmds[i:i + g])
    out += poll_all(ms, min(end, time.monotonic() + 0.008))
  return out


def _frames(n: int) -> int:
  """n ticks at 100 Hz, as ticks of the multi-motor loop (the same time at BUS["rate"])."""
  return max(1, round(n * BUS["rate"] / 100.0))


def fmt_fb(fb) -> str:
  if fb is None:
    return "no feedback"
  _t, p, v, tq, temp, mode, faults = fb
  return f"pos {p:+.3f} rad ({math.degrees(p):+.1f} deg)  vel {v:+.2f}  torque {tq:+.2f} N*m  temp {temp:.1f} C  mode {mode}  faults {', '.join(faults) or 'none'}"


def set_timeout(m: Motor, ticks: int) -> None:
  """Write the CAN timeout and read it back. The read is asked up to 3 times, because a reply now and then goes
  missing on the bus (runs 116, 118, 123, 135: no answer, and the next run was fine). Any answer other than the value
  written still refuses to enable."""
  m.write_u32(CAN_TIMEOUT, ticks)
  back, asked = None, 0
  while back is None and asked < 3:
    back = m.read_param(CAN_TIMEOUT, "L")
    asked += 1
  print(f"canTimeout written {ticks}, read back {back}" + (f" (asked {asked} times)" if asked > 1 else ""))
  if back != ticks:
    raise Abort("canTimeout did not stick; refusing to enable")


def cmd_watchdog(m: Motor, args) -> int:
  """Zero torque throughout (kp = kd = torque = 0): the shaft is never driven."""
  set_timeout(m, args.ticks)
  print("Each trial: enable, 0.3 s of zero-torque commands, go silent for the wait, then one zero-torque probe.")
  for wait in (0.05, 0.5, 1.5, 5.0):
    fb = m.enable()
    t_end = time.monotonic() + 0.3
    while time.monotonic() < t_end:
      m.mit(fb[1] if fb else 0.0)
      m.poll(0.01)
    time.sleep(wait)
    m.bus.ser.reset_input_buffer()
    m.bus.rx = b""
    m.mit(0.0)
    probe = m.poll(0.05)
    m.disable()
    print(f"  silent {wait:4.2f} s -> {fmt_fb(probe)}")
    time.sleep(0.2)
  print("If 'running' turns into 'reset' between two waits, the timeout lies between them.")
  return 0


def cmd_watchdog_spin(m: Motor, args) -> int:
  """Velocity-only drive (kp = 0, kd <= 1, 0.3 rad/s, <= 0.3 N*m), then total silence.

  If canTimeout works, the motor drops to reset and coasts to a stop about
  `ticks / 20000` s into the silence; if not, it keeps turning for the whole
  silence. Measured from the position, not from the mode bits."""
  speed, kd, run, silent = 0.3, 1.0, 1.0, 3.0
  set_timeout(m, args.ticks)
  fb = m.enable()
  if fb is None:
    raise Abort("no feedback after enable")
  t_end = time.monotonic() + run
  while time.monotonic() < t_end:
    m.mit(0.0, speed, 0.0, kd)
    got = m.poll(0.01)
    if got and (abs(got[3]) > ABORT_TORQUE or got[6]):
      raise Abort(f"during spin: {fmt_fb(got)}")
  print(f"spinning: {fmt_fb(m.last)}")
  p_before = m.last[1]
  time.sleep(silent)  # nothing at all on the bus
  p_after = m.read_param(0x7019, "f")
  v_after = m.read_param(0x701B, "f")
  moved = (p_after - p_before) if p_after is not None else float("nan")
  RESULT.update(moved_rad=round(moved, 4), speed_after=v_after, ticks=args.ticks)
  print(f"after {silent:.0f} s of silence: moved {moved:+.3f} rad ({math.degrees(moved):+.0f} deg), speed now {v_after}")
  print(f"  timeout working  -> about {speed * args.ticks / 20000:.2f} rad moved, speed ~0")
  print(f"  timeout inactive -> about {speed * silent:.2f} rad moved, speed ~{speed}")
  return 0


# --- system identification (friction, breakaway, latency, inertia) ------------
# Each test streams a trajectory through run(), which applies every safety check
# and logs one row per command:
COLS = "tag,t_cmd,target,vff,kp,kd,tff,t_fb,pos,vel,torque,temp"


def run(m: Motor, traj, dur: float, rows: list, tag: str, t_base: float, stop=None, speed_cap: float = CAP_SPEED,
        torque_cap: float = ABORT_TORQUE, tff_cap: float = ABORT_TORQUE / 2, grav=None, abs_cap: float = ABORT_TORQUE) -> None:
  """Stream traj(t) -> (target, vff, kp, kd, tff) at RATE for `dur` s; wait for each reply.
  grav (a Gravity): torque_cap applies to what the motor gives beyond holding the load's weight, and the
  feedback torque may never pass ABORT_TORQUE at all."""
  t0 = time.monotonic()
  nxt, last_fb = t0, t0
  while (t := time.monotonic() - t0) < dur:
    target, vff, kp, kd, tff = traj(t)
    if abs(vff) > speed_cap + 1e-6 or abs(tff) > tff_cap:
      raise Abort(f"trajectory out of caps: vff {vff:.2f}, tff {tff:.2f}")
    t_cmd = time.monotonic()
    m.mit(target, vff, kp, kd, tff)
    got = None
    while got is None and time.monotonic() - t_cmd < 0.008:
      got = m.poll()
    now = time.monotonic()
    if got:
      last_fb = now
      t_fb, p, v, tq, temp, _mode, faults = got
      row = (tag, t_cmd - t_base, target, vff, kp, kd, tff, t_fb - t_base, p, v, tq, temp)
      rows.append(row)
      _check(got, target, kp, torque_cap, grav, abs_cap=abs_cap)
      if stop and stop(row):
        return
    elif now - last_fb > ABORT_SILENCE:
      raise Abort("no feedback for 0.1 s")
    nxt += 1.0 / RATE
    time.sleep(max(0.0, nxt - time.monotonic()))


def _check(fb, target: float, kp: float, torque_cap: float, grav=None, who: str = "", abs_cap: float = ABORT_TORQUE) -> None:
  """The aborts on one feedback frame (run and run2). who: which motor, in the message (two-motor runs). abs_cap: the
  torque never to pass (ABORT_TORQUE; leg D's hip ABORT_TORQUE_HIP)."""
  _t, p, _v, tq, temp, _mode, faults = fb
  if faults:
    raise Abort(f"{who}fault: {faults}")
  if grav is not None:
    extra = tq - grav(p)
    if abs(extra) > torque_cap:
      raise Abort(f"{who}torque {tq:+.2f} N*m: {extra:+.2f} beyond holding the leg's weight (> {torque_cap})")
    if abs(tq) > abs_cap:
      raise Abort(f"{who}torque {tq:+.2f} N*m > {abs_cap}")
  elif abs(tq) > torque_cap:
    raise Abort(f"{who}torque {tq:+.2f} N*m > {torque_cap}")
  if kp >= 5 and abs(p - target) > ABORT_TRACK:
    raise Abort(f"{who}tracking error {p - target:+.3f} rad")
  if temp > ABORT_TEMP:
    raise Abort(f"{who}temperature {temp:.1f} C")


def trapezoid(t: float, x0: float, x1: float, vmax: float, acc: float):
  """Position and velocity of a trapezoidal move x0 -> x1 at time t; also its duration."""
  d, s = abs(x1 - x0), (1.0 if x1 >= x0 else -1.0)
  if d == 0:
    return x0, 0.0, 0.0
  ta = vmax / acc
  if acc * ta * ta > d:  # never reaches vmax: triangle
    ta = math.sqrt(d / acc)
    vmax = acc * ta
  tc = (d - acc * ta * ta) / vmax
  total = 2 * ta + tc
  if t <= 0:
    return x0, 0.0, total
  if t < ta:
    return x0 + s * 0.5 * acc * t * t, s * acc * t, total
  if t < ta + tc:
    return x0 + s * (0.5 * acc * ta * ta + vmax * (t - ta)), s * vmax, total
  if t < total:
    r = total - t
    return x1 - s * 0.5 * acc * r * r, s * acc * r, total
  return x1, 0.0, total


def start(m: Motor, args, kp: float, kd: float, rows: list, t_base: float) -> float:
  """canTimeout, enable, ramp the gains up over 1 s holding still. Returns the start position."""
  set_timeout(m, args.ticks)
  fb = m.enable()
  if fb is None:
    raise Abort("no feedback after enable")
  p0 = fb[1]
  run(m, lambda t: (p0, 0.0, kp * min(1.0, t), kd * min(1.0, t), 0.0), 1.0, rows, "ramp", t_base)
  return p0


def move(m: Motor, x0: float, x1: float, vmax: float, acc: float, kp: float, kd: float, rows: list, tag: str, t_base: float) -> None:
  dur = trapezoid(0.0, x0, x1, vmax, acc)[2]
  run(m, lambda t: (*trapezoid(t, x0, x1, vmax, acc)[:2], kp, kd, 0.0), dur + 0.3, rows, tag, t_base)


SPIN_SPEED_CAP, SPIN_TIME_CAP, SPIN_TORQUE_ABORT = 3.2, 60.0, 1.5  # 3.2 rad/s ~ 31 rpm


def cmd_spin(m: Motor, args) -> int:
  """Continuous speed-only spin of the UNLOADED motor (kp = 0, kd 1): ramp 2 s, hold, ramp down 2 s.

  Nothing may be bolted to the output. Aborts if torque > 1.5 N*m (unloaded friction is
  ~0.1-0.2) or the speed falls more than 1 rad/s behind: either means something is catching."""
  v = args.rpm * 2 * math.pi / 60
  if abs(v) > SPIN_SPEED_CAP or not 0 < args.seconds <= SPIN_TIME_CAP:
    print(f"refused: {args.rpm} rpm = {v:.2f} rad/s (cap {SPIN_SPEED_CAP}) for {args.seconds} s (cap {SPIN_TIME_CAP})")
    return 2
  kd, ramp, hold = 1.0, 2.0, args.seconds
  set_timeout(m, args.ticks)
  if m.enable() is None:
    raise Abort("no feedback after enable")
  rows, t_base = [], time.monotonic()

  def speed(t):
    if t < ramp:
      return v * t / ramp
    if t < ramp + hold:
      return v
    return v * max(0.0, (2 * ramp + hold - t) / ramp)

  report = [ramp]

  def check(row):
    _tag, t, _tg, vff, _kp, _kd, _tff, _tfb, _p, vel, tq, temp = row
    if abs(tq) > SPIN_TORQUE_ABORT:
      raise Abort(f"torque {tq:+.2f} N*m > {SPIN_TORQUE_ABORT} (something catching?)")
    if ramp + 0.5 < t < ramp + hold and abs(vel - vff) > 1.0:
      raise Abort(f"speed {vel:+.2f} rad/s vs asked {vff:+.2f} (snag?)")
    if t >= report[0]:
      print(f"  t {t:4.1f} s  speed {vel:+.2f} rad/s ({vel * 60 / (2 * math.pi):+.1f} rpm)  torque {tq:+.3f} N*m  temp {temp:.1f} C", flush=True)
      report[0] += 5.0
    return False

  print(f"spin {args.rpm} rpm ({v:.2f} rad/s) for {hold:.0f} s, kd {kd}, 2 s ramps", flush=True)
  run(m, lambda t: (0.0, speed(t), 0.0, kd, 0.0), 2 * ramp + hold + 0.5, rows, "spin", t_base, stop=check, speed_cap=SPIN_SPEED_CAP)
  held = [r for r in rows if ramp + 1.0 < r[1] < ramp + hold]
  if held:
    vel = [r[9] for r in held]
    tq = [r[10] for r in held]
    mean_v, mean_t = sum(vel) / len(vel), sum(tq) / len(tq)
    turns = sum(b[9] * (b[7] - a[7]) for a, b in zip(rows, rows[1:])) / (2 * math.pi)
    RESULT.update(rpm=round(mean_v * 60 / (2 * math.pi), 2), rpm_min=round(min(vel) * 60 / (2 * math.pi), 2),
                  rpm_max=round(max(vel) * 60 / (2 * math.pi), 2), torque_mean=round(mean_t, 3),
                  torque_max=round(max(abs(x) for x in tq), 3), turns=round(turns, 2),
                  temp_start=round(rows[0][11], 1), temp_end=round(rows[-1][11], 1))
    print(f"result: held {mean_v:+.2f} rad/s ({mean_v * 60 / (2 * math.pi):.1f} rpm, range {min(vel):+.2f}..{max(vel):+.2f}); "
          f"torque mean {mean_t:+.3f} N*m, max {max(abs(x) for x in tq):.3f}; ~{turns:.1f} turns; "
          f"temp {rows[0][11]:.1f} -> {rows[-1][11]:.1f} C")
  if args.save:
    save(rows, args.save)
  return 0


SCALE_TORQUE_CAP = 8.5  # N*m: half the RS01's 17 N*m peak (the builder: "1/4 to 1/2 power")
SCALE_KP, SCALE_KD = 50.0, 1.5  # ~critically damped with the arm (J ~0.011): stops in ~50 ms, no overshoot
SEARCH_SPEED, SEARCH_TQ = 0.1, 1.0  # rad/s; N*m that counts as "line taut"
SEARCH_DEG_CAP = 45.0  # most arm travel --search may ask for (default 11.5 deg)
SEARCH_LEAD = 0.15  # rad the aim may run past SEARCH_MAX, so a line that goes taut late still builds kp 10 x 0.15 = 1.5 N*m
SLIP = 0.05  # rad (2.9 deg): arm got this far from the (slowly following) spring centre -> line slipped/broke
TRAVEL = 0.35  # rad (20 deg): backstop on total arm travel within one level, however slow
HOLD_TEMP_END = 57.0  # C: end a hold early but gently (normal unload), before run()'s 60 C hard abort
FOLLOW = 0.02  # rad/s (1.15 deg/s): how fast the spring centre follows a creeping line (knots, hook settling);
               # a break moves the arm ~100x faster, so it still trips SLIP
SOAK_TORQUE_CAP = 6.0  # N*m: the RS01's continuous rating; a soak may hold this for up to SOAK_MINUTES_CAP
SOAK_MINUTES_CAP = 60.0
THIN_AFTER, THIN_EVERY = 10.0, 10  # long holds: after 10 s keep 1 row in 10 (10 Hz; an hour at 100 Hz is 360k rows)


class Rows(list):
  """Run log. Set `every` > 1 to keep only 1 row in `every` (long holds)."""

  every, _k = 1, 0

  def append(self, row):
    self._k += 1
    if self.every == 1 or self._k % self.every == 0:
      super().append(row)


def cmd_soak(m: Motor, args) -> int:
  """Heat soak: press the lever arm against a stop post at one torque for up to 60 min, logging the
  temperature until it levels off. The same hold as `scale` (spring aimed T/kp past the arm), with
  the same safety: gentle end at 57 C, abort at 60 C, abort if the arm jumps or creeps."""
  if not 0 < args.torque <= SOAK_TORQUE_CAP:
    print(f"refused: --torque {args.torque} (0 < T <= {SOAK_TORQUE_CAP} N*m)")
    return 2
  if not 0 < args.minutes <= SOAK_MINUTES_CAP:
    print(f"refused: --minutes {args.minutes} (0 < m <= {SOAK_MINUTES_CAP:g})")
    return 2
  args.hold, args.last_hold, args.arm = 6.0, args.minutes * 60.0, None
  rows = Rows()
  try:
    return _scale_run(m, args, [args.torque], rows, soak=True)
  finally:
    if args.save and rows:
      save(rows, args.save)


def soak_summary(lv: list) -> dict:
  """Warming rate over the last 5 min of the hold (or its last half if shorter) and whether it levelled off."""
  t_end = lv[-1][1]
  span = min(300.0, (t_end - lv[0][1]) / 2)
  tail = [r for r in lv if r[1] >= t_end - span]
  if len(tail) < 10 or span < 30:
    return {}
  n = len(tail)
  mt, my = sum(r[1] for r in tail) / n, sum(r[11] for r in tail) / n
  den = sum((r[1] - mt) ** 2 for r in tail)
  slope = sum((r[1] - mt) * (r[11] - my) for r in tail) / den * 60 if den else 0.0
  return {"rate_end_c_per_min": round(slope, 3), "rate_window_s": round(span), "levelled": abs(slope) < 0.1}


def cmd_scale(m: Motor, args) -> int:
  """Hook-scale torque test: the arm pulls on the scale line in torque steps (--levels, N*m).

  1. Find the line (--dir auto): creep at 0.1 rad/s up to 11.5 deg one way, then the other,
     until the torque passes 1 N*m (line taut). Or give --dir +1 / -1.
  2. Each level: hold with a spring (kp 50, kd 1.5) centred on the arm and aimed T/kp past it,
     i.e. pull T on the line; the centre follows a creeping line at <= 1.15 deg/s. If the line breaks, the arm only travels to that
     aim point (6 N*m -> 0.12 rad, 7 deg) and stops; moving > 2.9 deg aborts (hold, then disable).
  3. Release: unload over 1 s, soften over 1 s, disable.
  Scale reading (kg) should be T / (9.81 * arm): ~1.02 kg per N*m on the 100 mm hole."""
  levels = [float(x) for x in args.levels.split(",") if x.strip()]
  if args.last_hold is not None and not 0 < args.last_hold <= 300:
    print("refused: --last-hold must be 0..300 s")
    return 2
  if not levels or min(levels) <= 0 or max(levels) > SCALE_TORQUE_CAP:
    print(f"refused: levels {levels} (each 0 < T <= {SCALE_TORQUE_CAP} N*m)")
    return 2
  rows = Rows()  # thinned during long holds
  try:
    return _scale_run(m, args, levels, rows)
  finally:
    if args.save and rows:
      save(rows, args.save)  # also after an abort, to see what happened


def _scale_run(m: Motor, args, levels: list, rows: list, soak: bool = False, found: tuple | None = None) -> int:
  """The hook-scale test, or (soak=True) a single long hold against a stop post. `found` = (d, p_taut, p0,
  t_base): the caller already enabled the motor and found what to press on (knee-soak), so skip the search."""
  what = "post" if soak else "line"
  caps = dict(torque_cap=SCALE_TORQUE_CAP + 1.0, tff_cap=SCALE_TORQUE_CAP)
  if found is not None:
    d, p_taut, p0, t_base = found
    RESULT.update(direction=d, taut_deg=round(math.degrees(p_taut - p0), 2), arm_m=args.arm)
  else:
    t_base = time.monotonic()
    d, p_taut, p0 = _find_line(m, args, rows, t_base, what, caps, soak)
  return _hold_levels(m, args, levels, rows, soak, what, caps, d, p0, t_base)


def _find_line(m: Motor, args, rows: list, t_base: float, what: str, caps: dict, soak: bool):
  """Enable, then creep each way (or the given --dir) until the pull says taut. Returns (d, p_taut, p0)."""
  if not 0 < args.search <= SEARCH_DEG_CAP:
    raise Abort(f"--search {args.search} deg out of range (0..{SEARCH_DEG_CAP})")
  SEARCH_MAX = math.radians(args.search)  # arm travel allowed while looking for the line
  p0 = start(m, args, 10.0, 0.5, rows, t_base)

  # 1. find which way tightens the line: creep until the pull says "taut" (line found), or the
  #    arm itself has travelled SEARCH_MAX (no line). The aim may run SEARCH_LEAD ahead of that,
  #    so a line that goes taut late in the travel can still build SEARCH_TQ.
  d, p_taut = None, None
  print(f"start at {math.degrees(p0):+.1f} deg", flush=True)
  for cand in ((+1, -1) if args.dir == "auto" else (int(args.dir),)):
    st = {"hits": 0, "p": None, "tq_max": 0.0, "far": 0.0}

    def stop(row, cand=cand, st=st):
      st["tq_max"] = max(st["tq_max"], cand * row[10])
      st["far"] = max(st["far"], cand * (row[8] - p0))
      st["hits"] = st["hits"] + 1 if cand * row[10] > SEARCH_TQ else 0
      if st["hits"] >= 3:
        st["p"] = row[8]
        return True
      return st["far"] > SEARCH_MAX

    def creep(t, cand=cand):
      x = min(SEARCH_SPEED * t, SEARCH_MAX + SEARCH_LEAD)
      return (p0 + cand * x, cand * SEARCH_SPEED if x < SEARCH_MAX + SEARCH_LEAD else 0.0, 10.0, 0.5, 0.0)

    run(m, creep, (SEARCH_MAX + SEARCH_LEAD) / SEARCH_SPEED + 1.0, rows, f"search{cand:+d}", t_base, stop=stop, **caps)
    if st["p"] is not None:
      d, p_taut = cand, st["p"]
      RESULT.update(direction=d, taut_deg=round(math.degrees(p_taut - p0), 2), arm_m=args.arm)
      print(f"{'arm against the post' if soak else 'line taut'} in direction {d:+d} at {math.degrees(p_taut - p0):+.1f} deg from start",
            flush=True)
      break
    print(f"direction {cand:+d}: no {what} (arm went {math.degrees(st['far']):.1f} deg, most push {st['tq_max']:.2f} N*m); going back",
          flush=True)
    move(m, m.last[1], p0, SEARCH_SPEED * 2, 0.5, 10.0, 0.5, rows, "return", t_base)
  if d is None:
    raise Abort("the arm didn't reach a stop post either way: rest it against a post's pad and start again" if soak
                else "no line found either way: is the scale hooked on and the line just taut?")
  return d, p_taut, p0


def _hold_levels(m: Motor, args, levels: list, rows: list, soak: bool, what: str, caps: dict, d: int, p0: float,
                 t_base: float) -> int:
  # 2. torque levels
  results, tff_prev = [], 0.0
  p_ref = m.last[1]
  try:
    for i_level, T in enumerate(levels):
      hold = args.last_hold if (args.last_hold and i_level == len(levels) - 1) else args.hold
      # The spring centre starts where the (stretched) line holds the arm and then follows the
      # arm at <= FOLLOW, so line creep doesn't eat into the pull (pull = T when centre == arm).
      ref = {"p": m.last[1], "t0": None, "t": None, "hot": False, "next": 0.0}
      T0 = tff_prev
      live = 15.0 if hold <= 300 else 30.0  # long holds: a progress line every 15/30 s (the app shows it live)
      if hold >= 30:
        print(f"  holding {T:g} N*m for {hold / 60:.1f} min (ends early but gently at {HOLD_TEMP_END:.0f} C):", flush=True)

      def level(t, T=T, T0=T0, ref=ref):
        tt = T0 + (T - T0) * min(1.0, t / 0.5)  # 0.5 s ramp, then hold
        return (ref["p"] + d * tt / SCALE_KP, 0.0, SCALE_KP, SCALE_KD, 0.0)

      def slip(row, ref=ref, p_start=ref["p"]):
        if ref["t0"] is None:
          ref["t0"] = ref["t"] = row[1]
        dt, ref["t"] = row[1] - ref["t"], row[1]
        step = FOLLOW * dt
        ref["p"] += max(-step, min(step, row[8] - ref["p"]))
        if abs(row[8] - ref["p"]) > SLIP:
          raise Abort(f"arm jumped {math.degrees(row[8] - ref['p']):+.1f} deg while holding: " + ("the stop gave way (broke, or slipped off it)" if soak else "line slipped or broke"))
        if abs(row[8] - p_start) > TRAVEL:
          raise Abort(f"arm crept {math.degrees(row[8] - p_start):+.1f} deg in one step: {what} giving way?")
        el = row[1] - ref["t0"]
        if hold >= 30 and el >= ref["next"]:
          ref["next"] += live
          print(f"    {el / 60:5.1f} min  {row[11]:5.1f} C  torque {d * row[10]:5.2f} N*m  arm {math.degrees(row[8] - p_start):+.2f} deg",
                flush=True)
        if hold > 120 and el > THIN_AFTER:
          rows.every = THIN_EVERY
        if row[11] >= HOLD_TEMP_END:
          ref["hot"] = True
          return True
        return False

      n0 = len(rows)
      run(m, level, 0.5 + hold, rows, f"T{T:g}", t_base, stop=slip, **caps)
      p_ref = ref["p"]
      lv = rows[n0:]
      held = [r for r in lv if r[1] > lv[-1][1] - 3.0]  # last 3 s (of the actual hold, which may end early)
      dur = lv[-1][1] - lv[0][1] - 0.5
      tq = sum(r[10] for r in held) / len(held)
      pull = sum(SCALE_KP * (r[2] - r[8]) for r in held) / len(held)  # what the spring asks for
      moved = math.degrees(held[-1][8] - rows[n0][8])
      results.append((T, d * tq, d * pull, moved, held[-1][11]))
      RESULT.setdefault("levels", []).append({"asked": T, "motor": round(d * tq, 3), "spring": round(d * pull, 3),
                                              "moved_deg": round(moved, 2), "hold_s": round(dur, 1),
                                              "temp_start": round(rows[n0][11], 1), "temp_end": round(held[-1][11], 1),
                                              "hot_stop": ref["hot"]})
      print(f"  level {T:g} N*m held {dur:.0f} s: motor says {d * tq:.2f}, spring asks {d * pull:.2f}, arm moved {moved:+.2f} deg, "
            f"{rows[n0][11]:.1f} -> {held[-1][11]:.1f} C", flush=True)
      rows.every = 1  # (long holds were printed live, every 15/30 s)
      if soak:
        s = soak_summary(lv)
        RESULT["soak"] = {"torque": T, "minutes_asked": round(hold / 60, 1), **s}
        if s:
          print(f"  warming over the last {s['rate_window_s'] / 60:.0f} min: {s['rate_end_c_per_min']:+.2f} C/min -> "
                f"{'levelled off' if s['levelled'] else 'still warming'}", flush=True)
      tff_prev = T
      if ref["hot"]:
        print(f"  reached {HOLD_TEMP_END:.0f} C after {dur:.0f} s at {T:g} N*m: ending the hold early, releasing gently", flush=True)
        break
  except Abort:
    p_hold = m.last[1] if m.last else p_ref  # stop the arm where it is (zero pull), then main() disables
    try:
      run(m, lambda t: (p_hold, 0.0, SCALE_KP, 2.0, 0.0), 0.3, rows, "brake", t_base, **caps)
    except Abort:
      pass
    raise

  # 3. release: unload, then soften, then disable (finally in main)
  run(m, lambda t: (p_ref + d * tff_prev * max(0.0, 1 - t) / SCALE_KP, 0.0, SCALE_KP, SCALE_KD, 0.0), 1.0, rows, "unload", t_base, **caps)
  run(m, lambda t: (p_ref, 0.0, SCALE_KP * max(0.0, 1 - t), SCALE_KD, 0.0), 1.0, rows, "soften", t_base, **caps)

  if soak:
    return 0
  kg = lambda T: T / (9.81 * args.arm)  # noqa: E731
  print(f"\nresult (arm {args.arm * 1000:.0f} mm; read the scale for each step from the video):")
  print("  step  asked N*m  motor says  scale should read")
  for i, (T, tq, _pull, _mv, _tc) in enumerate(results, 1):
    print(f"  {i:4d}  {T:9.1f}  {tq:10.2f}  {kg(T):8.2f} kg")
  return 0


def ping(m: Motor, dev: int) -> str | None:
  """Chip id (hex) of the motor answering at `dev`, or None."""
  m.bus.send(at.GET_DEVICE_ID, dev)
  for comm, extra, _d, data in m.bus.recv(0.05):
    if comm == at.GET_DEVICE_ID and (extra & 0xFF) == dev:
      return data.hex()
  return None


def cmd_set_id(m: Motor, args) -> int:
  """New CAN ID for one motor (comm type 7; done disabled). Refuses if the new ID already
  answers; verified by the same chip id answering at the new ID."""
  new = args.new_id
  if not 1 <= new <= 126:
    print(f"refused: new id {new} (1..126)")
    return 2
  uid = ping(m, m.dev)
  if uid is None:
    raise Abort(f"no motor answers at id {m.dev}")
  RESULT.update(old_id=m.dev, new_id=new, uid=uid)
  if new == m.dev:
    print(f"motor {uid} already has id {new}")
    return 0
  other = ping(m, new)
  if other is not None:
    raise Abort(f"id {new} is already taken (chip {other})")
  m.disable()
  m.tx(SET_ID, (new << 8) | at.HOST_ID)
  m.poll(0.1)
  time.sleep(0.3)
  got = ping(m, new)
  if got != uid:
    raise Abort(f"motor did not answer at the new id {new} (old id {m.dev} answers: {ping(m, m.dev)})")
  print(f"motor {uid}: id {m.dev} -> {new}, verified")
  m.dev = new  # so the final disable goes to the right id
  return 0


def save(rows: list, path: str) -> None:
  os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
  RESULT["csv"], RESULT["rows"] = path, len(rows)
  with open(path, "w") as f:
    f.write(COLS + "\n")
    for r in rows:
      f.write(r[0] + "," + ",".join(f"{x:.6f}" for x in r[1:]) + "\n")
  print(f"log: {path} ({len(rows)} rows)")


def cmd_friction(m: Motor, args) -> int:
  """Constant-speed sweeps across +-0.45 rad at 0.1..1.0 rad/s, both directions (kp 50, kd 1)."""
  kp, kd, span, acc = 50.0, 1.0, 0.45, 2.0
  rows, tb = [], time.monotonic()
  try:
    p0 = start(m, args, kp, kd, rows, tb)
    lo, hi = p0 - span, p0 + span
    move(m, p0, lo, 0.2, 1.0, kp, kd, rows, "to_start", tb)
    for v in (0.1, 0.2, 0.4, 0.7, 1.0):
      move(m, lo, hi, v, acc, kp, kd, rows, f"sweep+{v}", tb)
      move(m, hi, lo, v, acc, kp, kd, rows, f"sweep-{v}", tb)
      print(f"  {v:.1f} rad/s both ways: {fmt_fb(m.last)}")
      for tag in (f"sweep+{v}", f"sweep-{v}"):  # steady part: commanded speed reached, skip 0.15 s
        sel = [r for r in rows if r[0] == tag and abs(abs(r[3]) - v) < 1e-6]
        sel = sel[15:]
        if len(sel) > 5:
          RESULT.setdefault("sweeps", []).append({"v": v if "+" in tag else -v, "vel": round(sum(r[9] for r in sel) / len(sel), 4),
                                                  "torque": round(sum(r[10] for r in sel) / len(sel), 4)})
    move(m, lo, p0, 0.2, 1.0, kp, kd, rows, "home", tb)
  finally:
    save(rows, args.save or "friction.csv")
  return 0


def cmd_breakaway(m: Motor, args) -> int:
  """Slow torque ramp (kp 0, kd 1 limits speed) until the shaft starts moving; 3 x each way."""
  kd, rate, tmax, moved_stop = 1.0, 0.2, 0.8, 0.03
  rows, tb = [], time.monotonic()
  try:
    p0 = start(m, args, 20.0, 0.5, rows, tb)
    here = p0
    for trial in range(3):
      for sign in (+1, -1):
        run(m, lambda t: (here, 0.0, 20.0 * min(1.0, 2 * t), 0.5, 0.0), 0.5, rows, "settle", tb)
        here = m.last[1]
        tag = f"ramp{'+' if sign > 0 else '-'}{trial}"
        run(m, lambda t: (here, 0.0, 0.0, kd, sign * min(tmax, rate * t)), tmax / rate + 0.5, rows, tag, tb,
            stop=lambda r: abs(r[8] - here) > moved_stop)
        brk = next((r for r in rows if r[0] == tag and abs(r[8] - here) > 0.005), None)
        print(f"  {tag}: " + (f"moved at commanded {brk[6]:+.3f} N*m (measured {brk[10]:+.3f})" if brk else "never moved"))
        RESULT.setdefault("breakaway", []).append(round(abs(brk[6]), 3) if brk else None)
        here = m.last[1]
    run(m, lambda t: (here, 0.0, 20.0, 0.5, 0.0), 0.3, rows, "settle", tb)
  finally:
    save(rows, args.save or "breakaway.csv")
  return 0


def cmd_step(m: Motor, args) -> int:
  """Small position steps (0.04 rad, kp 50 kd 1): reply round-trip time and response delay."""
  kp, kd, step = 50.0, 1.0, 0.04
  rows, tb = [], time.monotonic()
  try:
    p0 = start(m, args, kp, kd, rows, tb)
    for i in range(6):
      tgt = p0 + (step if i % 2 == 0 else 0.0)
      run(m, lambda t: (tgt, 0.0, kp, kd, 0.0), 0.4, rows, f"step{i}", tb)
    run(m, lambda t: (p0, 0.0, kp, kd, 0.0), 0.4, rows, "home", tb)
  finally:
    save(rows, args.save or "step.csv")
  rtt = sorted((r[7] - r[1]) * 1000 for r in rows)
  RESULT.update(rtt_median_ms=round(rtt[len(rtt) // 2], 2), rtt_p95_ms=round(rtt[int(0.95 * len(rtt))], 2), rtt_max_ms=round(rtt[-1], 2))
  print(f"  reply round trip: median {rtt[len(rtt) // 2]:.1f} ms, 95% {rtt[int(0.95 * len(rtt))]:.1f} ms, max {rtt[-1]:.1f} ms")
  return 0


def cmd_sine(m: Motor, args) -> int:
  """Small sine wiggles at 1-4 Hz (speed <= 0.9 rad/s, kp 100 kd 1.5) for the inertia fit."""
  kp, kd = 100.0, 1.5
  rows, tb = [], time.monotonic()
  try:
    p0 = start(m, args, kp, kd, rows, tb)
    for f in (1.0, 2.0, 3.0, 4.0):
      w = 2 * math.pi * f
      amp = min(0.25, 0.9 / w)

      def traj(t, w=w, amp=amp):
        env = min(1.0, t / 0.5, (3.0 - t) / 0.5)  # 0.5 s fade in/out
        env = max(0.0, env)
        return p0 + env * amp * math.sin(w * t), env * amp * w * math.cos(w * t), kp, kd, 0.0

      run(m, traj, 3.0, rows, f"sine{f:.0f}", tb)
      print(f"  {f:.0f} Hz, +-{math.degrees(amp):.1f} deg: {fmt_fb(m.last)}")
  finally:
    save(rows, args.save or "sine.csv")
  return 0


# --- knee test (cad leg/knee_test.py): find both hard stops, then swing between them ---------
KNEE_STOPS_DEG = (-5.0, 110.0)  # knee_test.Q_STRAIGHT, Q_BENT: the stop blocks printed on L4b
KNEE_KP, KNEE_KD = 10.0, 0.5  # search spring: soft, so pressing on a stop builds torque slowly (kp x lag)
KNEE_SEARCH_SPEED = 0.15  # rad/s (8.6 deg/s): ~15 s across the whole range
KNEE_TOUCH_TQ = 1.0  # N*m for 3 frames = "against a stop" (friction ~0.15, spikes ~0.7): ~30 N on the block
KNEE_SEARCH_EXTRA = math.radians(20.0)  # travel allowed past the CAD range before "no stop found"
KNEE_RANGE_TOL = math.radians(15.0)  # the stops must be this close to the CAD range, or nothing swings
KNEE_SWING_TQ = 1.5  # N*m: abort in the swing (it needs friction + kp x lag, ~0.6); search aborts at 2
KNEE_ACC = 1.0  # rad/s^2
KNEE_CYCLES_CAP, KNEE_KP_CAP = 10, 50.0
KNEE_MARGIN_DEG = (3.0, 20.0)  # how far short of each stop the swing turns back

# hip-swing (2026-11-30): the knee swing for the 2-joint rig's hip (M02 in L4a), which carries the whole leg (thigh,
# knee motor, shin stub: ~0.75 kg, ~1.1 N*m held level). Weight changes the creep torque slowly (<= ~0.2 N*m/s);
# a stop raises it fast (kp x speed = 1.5 N*m/s), so a stop is a RISE over the recent trend, not a level.
# Measured on the knee swings (runs 127/128, light shin): creep torque sd 0.12 N*m, single frames up to 0.47 over
# the last second's mean, never 0.06 over it for 10 frames running.
RISE_TQ, RISE_FRAMES = 0.5, 10  # N*m over the baseline, for 0.1 s = "against a stop" (~0.7 N*m on the block)
RISE_BASE = (100, 30)  # baseline = mean torque from 1.0 s to 0.3 s ago (frames at 100 Hz)
GRAV_SEARCH_TQ = 3.0  # N*m: search abort before the weight is known (weight ~1.1 + friction + the touch)
GRAV_AMP_CAP = 2.5  # N*m: a leg needing more than this held level is not what this rig should weigh: no swing
GRAV_FIT_RMS = 0.25  # N*m: the weight model must explain the creep torque this well (noise sd ~0.12)
GRAV_FIT_SKIP = 100  # frames dropped at each end of a search (the spring winding up; the touch)
GRAV_LIGHT = 0.2  # N*m held level: below this the load is light (a shin stub): swing it like the knee test


class Gravity:
  """Torque the motor needs to hold the load still at position p: a sin p + b cos p (a pendulum; direct drive,
  so the motor angle is the joint angle plus a constant). Fitted from the slow searches."""

  def __init__(self, a: float = 0.0, b: float = 0.0):
    self.a, self.b = a, b

  def __call__(self, p: float) -> float:
    return self.a * math.sin(p) + self.b * math.cos(p)

  @property
  def amp(self) -> float:
    """N*m to hold the load level (arm horizontal)."""
    return math.hypot(self.a, self.b)

  def hang(self, near: float) -> float:
    """Where the load hangs by itself (zero torque, and pushing it either way takes torque), nearest `near`.
    a sin p + b cos p = A sin(p + phi): zero with a rising slope at p = -phi + 2 pi k."""
    base = -math.atan2(self.b, self.a)
    return base + 2 * math.pi * round((near - base) / (2 * math.pi))


def _solve(A: list, b: list) -> list:
  """Small dense linear solve (Gaussian elimination, partial pivoting); stdlib only, for the Pi."""
  n = len(b)
  M = [row[:] + [bb] for row, bb in zip(A, b)]
  for c in range(n):
    piv = max(range(c, n), key=lambda r: abs(M[r][c]))
    if abs(M[piv][c]) < 1e-12:
      raise Abort("weight fit: not enough travel to tell the leg's weight from friction")
    M[c], M[piv] = M[piv], M[c]
    for r in range(c + 1, n):
      f = M[r][c] / M[c][c]
      M[r] = [x - f * y for x, y in zip(M[r], M[c])]
  x = [0.0] * n
  for r in range(n - 1, -1, -1):
    x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
  return x


def fit_gravity(rows: list, tags=(("search+1", 1.0), ("search-1", -1.0))) -> tuple[Gravity, float, float, int]:
  """Fit torque = a sin p + b cos p + f * direction over the steady creep (rows tagged search+1 / search-1, or `tags`:
  (tag, direction) pairs, without their first and last GRAV_FIT_SKIP frames). Returns (gravity, rms, friction f, samples)."""
  X, y = [], []
  for tag, d in tags:
    sel = [r for r in rows if r[0] == tag]
    for r in sel[GRAV_FIT_SKIP:len(sel) - GRAV_FIT_SKIP]:
      X.append((math.sin(r[8]), math.cos(r[8]), d))
      y.append(r[10])
  if len(y) < 300:
    raise Abort(f"weight fit: only {len(y)} creep samples (the stops were too close to each other?)")
  A = [[sum(x[i] * x[j] for x in X) for j in range(3)] for i in range(3)]
  a, b, f = _solve(A, [sum(x[i] * yy for x, yy in zip(X, y)) for i in range(3)])
  rms = math.sqrt(sum((yy - (a * x[0] + b * x[1] + f * x[2])) ** 2 for x, yy in zip(X, y)) / len(y))
  return Gravity(a, b), rms, f, len(y)


def _let_down(m: Motor, p_home: float, rows: list, t_base: float, G: "Gravity | None", amp_cap: float = GRAV_AMP_CAP,
              tq_cap: float = ABORT_TORQUE) -> None:
  """After an abort with the leg raised: carry it back to where it hangs, slowly and softly, so the motor is disabled
  with the leg hanging instead of dropping it on a stop. Best effort: any further trouble just disables."""
  if m.last is None:
    return
  p = m.last[1]
  if abs(p - p_home) < math.radians(5.0):
    return
  print(f"  moving the leg {abs(math.degrees(p_home - p)):.0f} deg back to where it rests before switching off", flush=True)
  if G is None:  # weight not fitted yet: a pendulum hanging at p_home holding what the motor held just now
    recent = sorted(r[10] for r in rows[-30:]) or [0.0]
    held, sn = recent[len(recent) // 2], math.sin(p - p_home)
    A = max(-amp_cap, min(amp_cap + 0.5, held / sn)) if abs(sn) > 0.15 else 0.0
    G = Gravity(A * math.cos(p_home), -A * math.sin(p_home))  # A sin(p - p_home)
  ff = G
  try:
    dur = trapezoid(0.0, p, p_home, KNEE_SEARCH_SPEED, 0.5)[2]
    run(m, lambda t: (*trapezoid(t, p, p_home, KNEE_SEARCH_SPEED, 0.5)[:2], KNEE_KP, KNEE_KD, ff(trapezoid(t, p, p_home, KNEE_SEARCH_SPEED, 0.5)[0])),
        dur + 0.5, rows, "let-down", t_base, torque_cap=tq_cap, tff_cap=amp_cap + 0.5, grav=G, abs_cap=tq_cap)
    run(m, lambda t: (p_home, 0.0, KNEE_KP * max(0.0, 1 - t), KNEE_KD, ff(p_home) * max(0.0, 1 - t)), 1.0, rows, "soften", t_base,
        torque_cap=tq_cap, tff_cap=amp_cap + 0.5, grav=G, abs_cap=tq_cap)
  except Abort as e:
    print(f"  (lowering stopped: {e})", flush=True)


def cmd_knee_swing(m: Motor, args, heavy: bool = False) -> int:
  """Knee test: feel for both hard stops at a crawl, check the range against the CAD, then swing
  between them (each end --margin short of its stop) for --cycles round trips.

  1. Search: a soft spring (kp 10) whose centre creeps at 8.6 deg/s, first -1, then +1. Pressing
     1 N*m for 30 ms = stop found (~30 N on the block); it then eases off and backs away by the
     margin. No stop within the CAD range + 20 deg -> abort (shin not on the output?).
  2. The range between the stops must be within 15 deg of the CAD's 115, or nothing swings
     (something touches early, or a stop block is missing).
  3. Swing at --speed (rad/s, <= 1) with kp --kp; abort above 1.5 N*m (it needs about 0.6).
  4. Park in the middle, soften over 1 s, disable. The shin stays put: gravity on it (~0.05 N*m)
     is below the motor's friction.
  heavy=True is `hip-swing`, for the 2-joint rig's hip (M02 in L4a carrying thigh + knee motor + stub, ~1.1 N*m
  held level): see _knee_run."""
  margin_lo, margin_hi = (math.radians(x) for x in KNEE_MARGIN_DEG)
  if not (0 < args.speed <= CAP_SPEED and 1 <= args.cycles <= KNEE_CYCLES_CAP and 5 <= args.kp <= KNEE_KP_CAP
          and margin_lo - 1e-9 <= args.margin <= margin_hi + 1e-9):
    print(f"refused: speed {args.speed} rad/s (cap {CAP_SPEED}), cycles {args.cycles} (1..{KNEE_CYCLES_CAP}), "
          f"kp {args.kp} (5..{KNEE_KP_CAP}), margin {args.margin} rad ({margin_lo:.3f}..{margin_hi:.3f})")
    return 2
  rows = Rows()
  try:
    return _knee_run(m, args, rows, heavy=heavy)
  finally:
    if args.save and rows:
      save(rows, args.save)  # also after an abort, to see what happened


def _knee_start(m: Motor, args, rows: list, t_base: float) -> tuple[float, float]:
  """Enable holding still (soft), check the position count leaves room for a full-range search.
  Returns (p0, search limit)."""
  limit = math.radians(KNEE_STOPS_DEG[1] - KNEE_STOPS_DEG[0]) + KNEE_SEARCH_EXTRA
  p0 = start(m, args, KNEE_KP, KNEE_KD, rows, t_base)
  if abs(p0) + limit + 0.1 > at.RS01_POS:
    raise Abort(f"the motor's position count is {p0:+.2f} rad, too near its +-{at.RS01_POS:.2f} limit for a "
                f"{math.degrees(limit):.0f} deg search: power the motor off and on, then start again")
  return p0, limit


def _knee_find(m: Motor, d: int, p_from: float, p0: float, limit: float, rows: list, t_base: float,
               rise: bool = False) -> tuple[float, float]:
  """Creep from p_from in direction d (soft spring, 8.6 deg/s) until the shin presses KNEE_TOUCH_TQ on a stop for
  3 frames; ease off there (no pressing) and return (the stop's position, the torque it holds there). Aborts past
  `limit` of travel.
  rise=True (a heavy load, weight not known yet): a stop is the torque rising RISE_TQ over its recent baseline for
  RISE_FRAMES frames instead; the ease-off then holds the torque the creep needed just before the touch."""
  st = {"hits": 0, "p": None, "far": 0.0, "hold": 0.0}
  hist: list = []  # d * torque, one per frame of this search
  b0, b1 = RISE_BASE

  def touch(row):
    st["far"] = max(st["far"], d * (row[8] - p_from))
    if rise:
      hist.append(d * row[10])
      n = len(hist)
      if n > b0:
        base = sum(hist[n - b0:n - b1]) / (b0 - b1)
        st["hits"] = st["hits"] + 1 if hist[-1] - base > RISE_TQ else 0
        if st["hits"] == 1:
          st["hold"] = d * base  # torque the creep needed just before the stop: weight + friction
    else:
      st["hits"] = st["hits"] + 1 if d * row[10] > KNEE_TOUCH_TQ else 0
    if st["hits"] >= (RISE_FRAMES if rise else 3):
      st["p"] = row[8]
      return True
    return st["far"] > limit

  def creep(t):
    return (p_from + d * KNEE_SEARCH_SPEED * t, d * KNEE_SEARCH_SPEED, KNEE_KP, KNEE_KD, 0.0)

  cap = GRAV_SEARCH_TQ if rise else 2.0
  run(m, creep, limit / KNEE_SEARCH_SPEED + 3.0, rows, f"search{d:+d}", t_base, stop=touch, torque_cap=cap)
  if st["p"] is None:
    raise Abort(f"no stop turning {d:+d} within {math.degrees(limit):.0f} deg of where it started: is the "
                + ("thigh bolted to the hip motor's output, and are both stop blocks on L4b?" if rise else
                   "shin bolted to the output, and are both stop blocks on L4b?"))
  p = st["p"]
  print(f"  stop {d:+d} at {math.degrees(p - p0):+.1f} deg from the start", flush=True)
  # stop pressing: spring centred on the stop; with a heavy load keep carrying its weight (else it would sag back)
  run(m, lambda t: (p, 0.0, KNEE_KP, KNEE_KD, st["hold"]), 0.3, rows, "ease", t_base, torque_cap=cap, tff_cap=GRAV_AMP_CAP)
  return p, st["hold"]


def cmd_knee_soak(m: Motor, args) -> int:
  """Knee heat soak: find one stop (--dir) the knee-swing way (soft, 8.6 deg/s, 1 N*m touch, full range), then press
  the shin on it at --torque for --minutes with the stop-post soak's hold and safety: spring kp 50 aimed T/kp past
  the shin (if the stop gives way it travels only that far), gentle end at 57 C, abort at 60 C, abort if the shin
  jumps > 2.9 deg or creeps > 20 deg; then unload over 1 s, soften, disable. Logs the temperature as it goes."""
  if not 0 < args.torque <= SOAK_TORQUE_CAP:
    print(f"refused: --torque {args.torque} (0 < T <= {SOAK_TORQUE_CAP} N*m)")
    return 2
  if not 0 < args.minutes <= SOAK_MINUTES_CAP:
    print(f"refused: --minutes {args.minutes} (0 < m <= {SOAK_MINUTES_CAP:g})")
    return 2
  d = int(args.dir)
  rows = Rows()
  try:
    t_base = time.monotonic()
    p0, limit = _knee_start(m, args, rows, t_base)
    print(f"start at {math.degrees(p0):+.1f} deg; feeling for the {d:+d} stop at {math.degrees(KNEE_SEARCH_SPEED):.1f} deg/s", flush=True)
    p, _ = _knee_find(m, d, p0, p0, limit, rows, t_base)
    args.hold, args.last_hold, args.arm = 6.0, args.minutes * 60.0, None
    return _scale_run(m, args, [args.torque], rows, soak=True, found=(d, p, p0, t_base))
  finally:
    if args.save and rows:
      save(rows, args.save)  # also after an abort, to see what happened


def _go(m: Motor, x0: float, x1: float, v: float, kp: float, kd: float, tag: str, tq_cap: float, rows: list, t_base: float,
        ff=None, tff=None, grav=None) -> None:
  """Trapezoidal move x0 -> x1 at v (KNEE_ACC); feed-forward ff(x) (the leg's weight) or a fixed tff."""
  dur = trapezoid(0.0, x0, x1, v, KNEE_ACC)[2]

  def traj(t):
    x, vx, _ = trapezoid(t, x0, x1, v, KNEE_ACC)
    return x, vx, kp, kd, (tff if tff is not None else (ff(x) if ff is not None else 0.0))

  run(m, traj, dur + 0.2, rows, tag, t_base, torque_cap=tq_cap, tff_cap=GRAV_AMP_CAP, grav=grav)


def _find_stops(m: Motor, args, rows: list, t_base: float, st: dict, heavy: bool = False, what: str = "shin",
                key: str = "") -> float:
  """Enable, feel for both stops (heavy: by a torque rise, then fit the leg's weight from the two creeps) and check
  the range against the CAD. Fills st: p0, stops {-1: p, +1: p}, G (a Gravity, or None for a light load). RESULT keys
  get the prefix `key` (two joints in one run). Returns the torque cap the searches used."""
  expect = math.radians(KNEE_STOPS_DEG[1] - KNEE_STOPS_DEG[0])
  deg = math.degrees
  p0, limit = _knee_start(m, args, rows, t_base)  # holds still where the shin (heavy: the hanging leg) is
  st["p0"] = p0
  print(f"start at {deg(p0):+.1f} deg; CAD stops {KNEE_STOPS_DEG[0]:+.0f} / {KNEE_STOPS_DEG[1]:+.0f} deg "
        f"(range {deg(expect):.0f}); feeling for them at {deg(KNEE_SEARCH_SPEED):.1f} deg/s"
        + (" (a stop = the torque rising fast, so the leg's weight doesn't count as one)" if heavy else ""), flush=True)
  stops = st["stops"] = {}
  p_from = p0
  search_cap = GRAV_SEARCH_TQ if heavy else 2.0
  for d in (-1, +1):
    p, hold = _knee_find(m, d, p_from, p0, limit, rows, t_base, rise=heavy)
    stops[d] = p
    p_from = p - d * args.margin
    _go(m, p, p_from, 2 * KNEE_SEARCH_SPEED, KNEE_KP, KNEE_KD, "back", search_cap, rows, t_base, tff=hold if heavy else 0.0)

  p_a, p_b = stops[-1], stops[+1]
  rng = p_b - p_a
  near = -1 if abs(p0 - p_a) <= abs(p_b - p0) else +1
  RESULT.update({f"{key}stop_neg_deg": round(deg(p_a - p0), 2), f"{key}stop_pos_deg": round(deg(p_b - p0), 2),
                 f"{key}range_deg": round(deg(rng), 2), f"{key}cad_range_deg": round(deg(expect), 1), f"{key}nearer_stop": near})
  print(f"range between the stops {deg(rng):.1f} deg (CAD {deg(expect):.0f}); the {near:+d} stop was nearer the start", flush=True)

  if heavy:  # the leg's weight from the two creeps (one each way, so friction separates from weight)
    G, rms, fric, n = fit_gravity(rows)
    hang = G.hang((p_a + p_b) / 2)
    RESULT.update({f"{key}weight_level_nm": round(G.amp, 3), f"{key}weight_fit_rms": round(rms, 3),
                   f"{key}friction_nm": round(fric, 3), f"{key}hang_deg": round(deg(hang - p0), 2), f"{key}fit_samples": n})
    print(f"leg's weight: {G.amp:.2f} N*m to hold it level, hangs at {deg(hang - p0):+.1f} deg from the start; "
          f"friction {fric:.2f} N*m; the model explains the creep to {rms:.2f} N*m RMS ({n} samples)", flush=True)
    if G.amp > GRAV_AMP_CAP:
      raise Abort(f"the leg needs {G.amp:.2f} N*m to hold level (cap {GRAV_AMP_CAP}): heavier than this rig should be; not swinging")
    if rms > GRAV_FIT_RMS:
      raise Abort(f"the weight model misses the creep torque by {rms:.2f} N*m RMS (cap {GRAV_FIT_RMS}): something drags or "
                  "catches part of the way; not swinging")
    if G.amp < GRAV_LIGHT:
      print(f"  (under {GRAV_LIGHT} N*m: light enough to swing like the knee test, no weight carried)", flush=True)
    elif not p_a - math.radians(10) <= hang <= p_b + math.radians(10):
      raise Abort(f"the fitted hanging point ({deg(hang - p0):+.0f} deg) is outside the stops: the weight model is wrong; not swinging")
    else:
      st["G"] = G
  if abs(rng - expect) > KNEE_RANGE_TOL:
    raise Abort(f"range {deg(rng):.0f} deg, CAD {deg(expect):.0f}: " + (
      f"something stops the {what} early (rubbing, a cable, a screw head?)" if rng < expect else "a stop block is missing or loose")
      + "; not swinging")
  return search_cap


def _knee_run(m: Motor, args, rows: list, heavy: bool = False) -> int:
  """The knee swing; heavy=True is the hip swing (the 2-joint rig's hip carries the whole leg): stops found by a
  torque RISE, the leg's weight fitted from the two searches, carried as feed-forward in the swing (its torque abort
  then counts only what goes beyond the weight), parked where the leg hangs before letting go, and lowered there
  after an abort instead of being dropped."""
  t_base = time.monotonic()
  expect = math.radians(KNEE_STOPS_DEG[1] - KNEE_STOPS_DEG[0])
  deg = math.degrees
  st = {"G": None, "p0": None, "stops": {}}

  def ff(x):
    return st["G"](x) if st["G"] is not None else 0.0

  def go(x0, x1, v, kp, kd, tag, tq_cap, tff=None):
    _go(m, x0, x1, v, kp, kd, tag, tq_cap, rows, t_base, ff=ff, tff=tff, grav=st["G"])

  try:
    search_cap = _find_stops(m, args, rows, t_base, st, heavy, "leg" if heavy else "shin")
    p0, p_a, p_b = st["p0"], st["stops"][-1], st["stops"][+1]
    rng = p_b - p_a

    # swing: from the +1 end (where the search left it) to the -1 end and back, `cycles` times
    lo, hi = p_a + args.margin, p_b - args.margin
    run(m, lambda t: (hi, 0.0, KNEE_KP + (args.kp - KNEE_KP) * min(1.0, t / 0.5), KNEE_KD, ff(hi)), 0.6, rows, "stiffen", t_base,
        torque_cap=search_cap if heavy else 2.0, tff_cap=GRAV_AMP_CAP, grav=st["G"])
    print(f"swinging {args.cycles} x between {deg(lo - p0):+.1f} and {deg(hi - p0):+.1f} deg at {deg(args.speed):.0f} deg/s, kp {args.kp:g}"
          + (", carrying the leg's weight" if heavy else ""), flush=True)
    n0 = len(rows)
    for i in range(args.cycles):
      go(hi, lo, args.speed, args.kp, KNEE_KD, "swing-", KNEE_SWING_TQ)
      go(lo, hi, args.speed, args.kp, KNEE_KD, "swing+", KNEE_SWING_TQ)
      print(f"  round trip {i + 1} done: {fmt_fb(m.last)}", flush=True)
    sw = rows[n0:]
    # park: the middle for a light shin; for the leg, where it hangs, so letting go drops nothing. If it hangs past a
    # stop (the clamp tilts the rig: run 138 hung 5 deg past the straight stop), set it down ON that stop, the last
    # stretch inside the turn-back margin at a crawl (run 138 parked 8 deg short and the leg fell onto the stop).
    park = min(max(st["G"].hang((p_a + p_b) / 2), p_a), p_b) if st["G"] is not None else (p_a + p_b) / 2
    edge = min(max(park, lo), hi)
    go(hi, edge, args.speed, args.kp, KNEE_KD, "park", KNEE_SWING_TQ)
    if park != edge:
      go(edge, park, KNEE_SEARCH_SPEED, args.kp, KNEE_KD, "park", KNEE_SWING_TQ)
    run(m, lambda t: (park, 0.0, args.kp * max(0.0, 1 - t), KNEE_KD, ff(park) * max(0.0, 1 - t)), 1.0, rows, "soften", t_base,
        torque_cap=search_cap if heavy else 2.0, tff_cap=GRAV_AMP_CAP, grav=st["G"])
  except Abort as e:
    # a heavy leg is lowered to where it hangs before main() disables, unless STOP was pressed (a signal), the motor
    # faulted, or feedback stopped: then it just switches off
    if heavy and st["p0"] is not None and not str(e).startswith(("signal", "fault", "no feedback")):
      home = st["G"].hang(m.last[1]) if st["G"] is not None else st["p0"]
      if st["G"] is not None:  # never aim into a stop block (the leg may hang a little past the straight stop)
        home = min(max(home, st["stops"][-1] + math.radians(2.0)), st["stops"][+1] - math.radians(2.0))
      _let_down(m, home, rows, t_base, st["G"])
    raise

  def steady(tag):  # cruising part of each pass: commanded speed reached; minus the weight (heavy)
    sel = [r for r in sw if r[0] == tag and abs(abs(r[3]) - args.speed) < 1e-6]
    return round(sum(r[10] - ff(r[8]) for r in sel) / len(sel), 3) if sel else None

  worst_tq = max((abs(r[10] - ff(r[8])) for r in sw), default=0.0)
  worst_err = max((abs(r[8] - r[2]) for r in sw), default=0.0)
  RESULT.update(cycles=args.cycles, speed_deg_s=round(deg(args.speed), 1), kp=args.kp, swing_lo_deg=round(deg(lo - p0), 2),
                swing_hi_deg=round(deg(hi - p0), 2), worst_torque=round(worst_tq, 3), worst_err_deg=round(deg(worst_err), 2),
                torque_neg=steady("swing-"), torque_pos=steady("swing+"),
                temp_start=round(rows[0][11], 1), temp_end=round(rows[-1][11], 1))
  if heavy:
    RESULT.update(worst_torque_total=round(max((abs(r[10]) for r in sw), default=0.0), 3), park_deg=round(deg(park - p0), 2))
  beyond = " beyond the weight" if heavy else ""
  print(f"result: stops {deg(p_a - p0):+.1f} / {deg(p_b - p0):+.1f} deg (range {deg(rng):.1f}, CAD {deg(expect):.0f}); "
        f"{args.cycles} round trips, worst torque{beyond} {worst_tq:.2f} N*m, worst tracking error {deg(worst_err):.1f} deg; "
        f"torque to keep moving{beyond} {RESULT['torque_neg']} (-1) / {RESULT['torque_pos']} (+1) N*m; "
        f"{rows[0][11]:.1f} -> {rows[-1][11]:.1f} C")
  return 0


# --- leg-walk: the rig's hip (M02) and knee (M03) together, following the walk in the air (leg D from 2026-12-06) ---
# One stride of the left hip flexion + knee bend from the leg D sim (sim/scripts/export_stride.py; Pi: no numpy, no sim).
WALK_D = {  # Humanoid-V3-RS01-Gait4-D 2026-11-30_09-38-53_rs01_v3_gaitS2_Dank/model_4498.pt at 0.4 m/s; from left touchdown, 50 samples
  "period": 0.8600,  # s at full speed (525 strides from 64 robots; 90% within 1.8 / 2.0 deg of this median)
  "hip": (0.3517, 0.3331, 0.3189, 0.3058, 0.2919, 0.2771, 0.2620, 0.2461, 0.2288, 0.2118, 0.1933, 0.1740, 0.1532, 0.1316,
          0.1085, 0.0843, 0.0593, 0.0346, 0.0105, -0.0113, -0.0302, -0.0431, -0.0488, -0.0436, -0.0248, 0.0085, 0.0472,
          0.0804, 0.1102, 0.1402, 0.1709, 0.2007, 0.2288, 0.2556, 0.2802, 0.3032, 0.3237, 0.3420, 0.3573, 0.3691, 0.3783,
          0.3852, 0.3900, 0.3936, 0.3956, 0.3952, 0.3927, 0.3877, 0.3803, 0.3685),  # flexion (+ = thigh forward), rad
  "knee": (0.5091, 0.4880, 0.4829, 0.4853, 0.4888, 0.4903, 0.4905, 0.4896, 0.4868, 0.4826, 0.4764, 0.4686, 0.4595, 0.4491,
           0.4369, 0.4230, 0.4076, 0.3912, 0.3751, 0.3637, 0.3575, 0.3594, 0.3716, 0.4045, 0.4660, 0.5468, 0.6273, 0.6850,
           0.7282, 0.7652, 0.7990, 0.8282, 0.8521, 0.8702, 0.8849, 0.8951, 0.9012, 0.9039, 0.9041, 0.9016, 0.8952, 0.8852,
           0.8703, 0.8508, 0.8233, 0.7882, 0.7454, 0.6942, 0.6353, 0.5660),  # bend (+ = bent), rad,
  # 2026-12-07 (leg-walk4): the left ankle from the same checkpoint at 0.4 m/s, re-run (that run's hip / knee match the
  # rows above within 0.2 / 0.5 deg): foot relative to the shin, the CAD's signs; pitch -20.6..-9.5 deg (toe up all
  # stride: the shin leans back, the sole stays near level), roll -1.1..+4.2; peak 1.50 / 1.37 rad/s at full speed
  "ankle_pitch": (-0.1963, -0.1705, -0.1652, -0.1751, -0.1916, -0.2088, -0.2254, -0.2406, -0.2547, -0.2683, -0.2807, -0.2928, -0.3040, -0.3148,
                 -0.3250, -0.3345, -0.3438, -0.3516, -0.3573, -0.3594, -0.3583, -0.3533, -0.3453, -0.3358, -0.3234, -0.3087, -0.3001, -0.2998,
                 -0.3044, -0.3012, -0.2903, -0.2767, -0.2628, -0.2495, -0.2372, -0.2264, -0.2176, -0.2107, -0.2065, -0.2046, -0.2043, -0.2059,
                 -0.2103, -0.2167, -0.2230, -0.2285, -0.2330, -0.2349, -0.2322, -0.2205),  # + = toe down, rad
  "ankle_roll": (0.0053, 0.0194, 0.0378, 0.0520, 0.0607, 0.0647, 0.0665, 0.0674, 0.0676, 0.0676, 0.0676, 0.0675, 0.0680, 0.0685,
                0.0693, 0.0702, 0.0710, 0.0718, 0.0724, 0.0727, 0.0718, 0.0671, 0.0557, 0.0400, 0.0171, -0.0071, -0.0185, -0.0179,
                -0.0093, -0.0017, 0.0023, 0.0044, 0.0062, 0.0081, 0.0091, 0.0097, 0.0100, 0.0106, 0.0111, 0.0119, 0.0130, 0.0143,
                0.0158, 0.0168, 0.0173, 0.0176, 0.0167, 0.0142, 0.0090, 0.0044),  # + = outer edge up, rad
  # 2026-12-12 (leg-walk6, the new hip): the left hip roll and yaw from the same checkpoint at 0.4 m/s, re-run (519
  # strides; that run's hip / knee / ankle match the rows above within 0.5 deg): roll -3.4..-0.8 deg (the leg a little
  # in all stride), yaw +0.6..+5.8 (toe out, most in the swing); peak 0.52 / 0.91 rad/s at full speed; 90% of strides
  # within 0.9 / 1.1 deg of the median. The CAD's signs (hip.py): roll + = leg out, yaw + = toe out
  "hip_roll": (-0.0358, -0.0424, -0.0474, -0.0504, -0.0518, -0.0528, -0.0541, -0.0550, -0.0553, -0.0555, -0.0555, -0.0558,
               -0.0561, -0.0563, -0.0565, -0.0566, -0.0561, -0.0556, -0.0550, -0.0545, -0.0538, -0.0519, -0.0485, -0.0445,
               -0.0389, -0.0316, -0.0278, -0.0317, -0.0363, -0.0413, -0.0455, -0.0499, -0.0541, -0.0570, -0.0583, -0.0585,
               -0.0578, -0.0557, -0.0523, -0.0484, -0.0436, -0.0378, -0.0316, -0.0257, -0.0200, -0.0159, -0.0133, -0.0144,
               -0.0192, -0.0281),  # + = leg out, rad
  "hip_yaw": (0.0321, 0.0255, 0.0190, 0.0144, 0.0122, 0.0109, 0.0109, 0.0111, 0.0115, 0.0121, 0.0126, 0.0134, 0.0143,
              0.0150, 0.0158, 0.0166, 0.0172, 0.0175, 0.0177, 0.0187, 0.0207, 0.0243, 0.0292, 0.0376, 0.0476, 0.0633,
              0.0789, 0.0891, 0.0960, 0.1008, 0.1012, 0.0992, 0.0936, 0.0863, 0.0788, 0.0713, 0.0641, 0.0575, 0.0517,
              0.0464, 0.0412, 0.0366, 0.0319, 0.0274, 0.0241, 0.0212, 0.0197, 0.0211, 0.0256, 0.0307),  # + = toe out, rad
}
# Motor direction toward the straight stop, M02 in L4a and M03 in T3 (same mounting): -1. Run 138 (2026-11-30): with
# L4a's beam pointing up (the builder), the hanging leg rested at the -1 stop; run 139 (knee soak, --dir +1): the builder saw the stub
# fold up. The hip checks it again by where the leg hangs.
STRAIGHT_DIR = -1
WALK_HIP_AT_ZERO = math.radians(35.0)  # the rig hip's angle at walk hip flexion 0; flexion turns it toward straight,
#                                        so thigh and shin fold the human way round (the rig hip can't go behind -5)
WALK_SPEED_CAP = 0.8  # rad/s per joint in the walk (CAP_SPEED 1.0): the walk's 4.7 rad/s knee -> about 1/6 speed
WALK_RAMP = 1.5  # s to come up to speed at the start and back to rest at the end
WALK_SLOW_CAP, WALK_CYCLES_CAP = 30.0, 10
WALK_HANG_TOL = math.radians(25.0)  # the leg must hang within this of the straight stop
WALK_LADDER_SPEED_CAP = 6.0  # rad/s per joint in the speed ladder (the builder 2026-11-30: "faster and faster"); the sim's walk
#                              peaks at 4.7 (knee) at full speed
WALK_R_EFF = 0.20  # m: J_hip ~ (weight torque / g) x this + the rotor; the rig's mass sits mostly at the knee (0.21 m);
#                   run 148: 1.51 N*m -> 0.041 with the rotor, as its 3.5 Hz ringing at kp 20 says
J_ROTOR = 0.010  # kg m^2: the motor's rotor seen at the output, bench step fits 2026-11-23 (pi/README.md; the sim's
#                  ROBSTRIDE_01_MEASURED); run 148's ringing agrees (hip 3.5 Hz, knee 6.5 Hz at kp 20 -> ~0.04 / ~0.012)
J_KNEE = 0.0105  # kg m^2: the rotor plus the stub (~0.1 kg at 45 mm)
KNEE_FRICTION = 0.15  # N*m running friction (bench 0.09-0.17; the knee's keep-moving torque in runs 127/134 ~0.14)
WALK_FRIC_COMP = 0.7  # share of the friction added to the feed-forward in the direction of motion (stick-slip at low speed)
WALK_FRIC_V = 0.05  # rad/s: the friction feed-forward fades in over this speed (tanh), so it doesn't chatter at rest
WALK_LEAD = 0.002  # s: targets are sent this far ahead, plus half a tick (_lead(): 7 ms at 100 Hz), so the motor isn't
#                   always behind
LADDER_ERR = math.radians(8.0)  # stop climbing if a joint strays further than this from its path
LADDER_TQ = 1.2  # N*m: ... or needs more than this beyond the weight and the acceleration in 1% of ticks (run 144 at 1/8:
#                   0.48, the worst 0.65: the torque reading has spikes; run 150 at full speed 0.79); the hard stop is 1.5 on
#                   the 30 ms average
LADDER_LATE = 0.15  # ... or this share of replies come late
LADDER_FASTEST = 1.5  # x slower: the ladder goes no faster than this for now. The sim (two-link leg, 50 Hz loop) at the
#                       sim's own speed: at the top of each swing the knee whips round at ~60 rad/s^2, falls 2.5 deg
#                       behind, and the hip's check trips (-1.7 N*m) though 1.5x passed with room (0.69 of 1.2) and the
#                       ladder's guess let it climb; needs a faster loop or a softer turn at the top first (2026-12-07)
LADDER_FULL_SPEED_HZ = 150.0  # ... unless the loop runs at least this fast: then the ladder may reach the sim's own speed
#                               (1x). The sim (leg D, all four motors, the candleLight adapter's timing from run 202): at
#                               200 Hz it climbs 8 -> 1 and finishes (hip within 1.2 deg, knee 0.8, foot 1.2, ankle motors
#                               0.8 N*m); leg D's sim swing passes at ~150 Hz (2026-12-08). 2026-12-09.


def ladder_fastest() -> float:
  """The fastest rung (times slower) the ladder may reach at this loop rate."""
  return 1.0 if BUS["rate"] >= LADDER_FULL_SPEED_HZ else LADDER_FASTEST


LADDER_PEAK_MARGIN = {"hip": 1.0, "knee": 0.5}  # N*m: ... or the next speed's torque peak would come this close to the
#                                                 joint's abort (LEGD_ABS: hip 8, knee 4; 2026-12-07, leg D with the foot
#                                                 peaks at 5.5 at the hip already, mostly its weight)
LADDER_FOOT_ERR = math.radians(3.5)  # leg-walk4's ladder: ... or the foot strays this far (aborts at ANKLE_POSE_ERR, 5)
LADDER_ANKLE_TQ = 1.1  # N*m: ... or an ankle motor needs this much (aborts at ANKLE_TQ, 1.5; runs 188 / 189: ~0.55)
WALK_HARMONICS = 8  # Fourier terms for the stride (smooth acceleration)
WALK_ZETA = 0.8  # damping ratio the walk's kd aims for with each joint's inertia (run 148: kd 0.5 left the hip at
#                 zeta 0.3, ringing at 4 Hz: jerky)
WALK_EMA_S = 0.03  # s: the walk's torque check compares 30 ms averages (one noisy or lagging reading can't stop it)
WALK_SPANS = {  # joint angles from straight the stride is stretched to fill ("walk" = the sim's own angles)
  "full": {"hip": (math.radians(10.0), math.radians(80.0)), "knee": (math.radians(5.0), math.radians(90.0))},  # leg D: T4D 100
}
WALK_CAL_SPAN = math.radians(60.0)  # the hip lifts the leg this far from straight and back to learn its weight (the vice
#                                     is at ~109 from straight on the builder's bench; the walk needs up to 38)


def _fourier(vals, period: float, harmonics: int = WALK_HARMONICS):
  """Smooth closed curve through `vals` (spread evenly over `period`): their first `harmonics` Fourier terms.
  t -> (x, dx/dt, d2x/dt2). Run 148: the Catmull-Rom curve's acceleration stepped at every sample, ~1 N*m per tick of
  feed-forward at full speed (jerky, and it tripped the torque check); 8 terms keep the stride within 0.2 / 0.5 deg."""
  n = len(vals)
  terms = []
  for k in range(harmonics + 1):
    c = sum(v * math.cos(2 * math.pi * k * i / n) for i, v in enumerate(vals)) / n
    d = sum(v * math.sin(2 * math.pi * k * i / n) for i, v in enumerate(vals)) / n
    terms.append((k, c if k == 0 else 2 * c, 0.0 if k == 0 else 2 * d))
  w0 = 2 * math.pi / period

  def f(t):
    x = dx = ddx = 0.0
    for k, a, b in terms:
      w = k * w0
      ca, sa = math.cos(w * t), math.sin(w * t)
      x += a * ca + b * sa
      dx += w * (-a * sa + b * ca)
      ddx += -w * w * (a * ca + b * sa)
    return x, dx, ddx

  return f


def _lead() -> float:
  return WALK_LEAD + 0.5 / BUS["rate"]


def _warp(t: float, total: float, ramp: float) -> tuple[float, float, float]:
  """Walk time tau(t), dtau/dt and its rate of change: speeds up from rest over `ramp` s, runs, slows to rest exactly
  at tau = total."""
  dur = total + ramp
  if t <= 0:
    return 0.0, 0.0, 0.0
  if t < ramp:
    return t * t / (2 * ramp), t / ramp, 1.0 / ramp
  if t < dur - ramp:
    return t - ramp / 2, 1.0, 0.0
  if t < dur:
    r = dur - t
    return total - r * r / (2 * ramp), r / ramp, -1.0 / ramp
  return total, 0.0, 0.0


def _sampled_fit(smp: list, pts) -> tuple:
  """(the samples, _fit_sin of pts(samples)): a weight fit as one piece of work for think()."""
  return smp, _fit_sin(pts(smp))


def _wobble(sel: list) -> float:
  """How unevenly a joint moved: RMS of its speed (from position over +-2 ticks, ~40 ms: the motor's own speed reading
  has ~0.05 rad/s of noise) minus the commanded speed, over the same window."""
  e = []
  for i in range(2, len(sel) - 2):
    dt = sel[i + 2][7] - sel[i - 2][7]
    if dt > 0:
      e.append((sel[i + 2][8] - sel[i - 2][8]) / dt - sum(sel[j][3] for j in range(i - 2, i + 3)) / 5)
  return round(math.sqrt(sum(x * x for x in e) / len(e)), 3) if e else 0.0


HOLD: dict = {}  # run2's last tick: its motors, their commands and when (think() holds them while the Pi works)
THINK_HOLD_S = 0.15  # think() holds only within this many s of the last command (inside the motors' 200 ms watchdog:
#                      never re-sends an old command to a motor that may have let go); else it just runs the work
THINK_HZ = 50.0  # think()'s hold ticks: 20 ms, 10x inside the watchdog; replies get 16 ms. Run 208 (2026-12-09): holding at
#                  200 Hz (4 ms for replies) while the fit ran in the other thread, M04's replies kept missing (one Python
#                  interpreter: the hold loop waited ~1 ms per reply to run; Pi timing test: up to 4.5 ms for one reply)
#                  and "no feedback for 0.1 s" stopped it before the walk (the motors were held: commands kept going)
THINK_SILENCE = 0.5  # s: a motor silent this long while holding stops it (its commands still go out every tick)


def think(work):
  """Run work() (the analysis between two run2 loops: a weight fit, a speed's statistics, the next stride's fit) while
  the motors keep getting run2's last commands (the speed feed-forward zeroed: hold where they are) every tick, so their
  CAN watchdog never sees silence. Run 206 (2026-12-09, leg D's ladder at 200 Hz on the Pi 3B): with four times the
  samples of a 50 Hz run, the analysis after the first speed took 315 ms with nothing sent; the motors' 200 ms watchdog
  let go, the leg dropped 4 deg, and catching it tripped the hip's torque abort (the knee and hip fits had paused 229
  and 215 ms). The work runs in a thread; only this (main) thread touches the bus, holding at THINK_HZ. A fault or
  THINK_SILENCE of silence from a motor while holding stops it (after the work returns)."""
  if not HOLD.get("motors") or time.monotonic() - HOLD.get("t", -1e9) > THINK_HOLD_S:
    return work()
  out: dict = {}

  def run():
    try:
      out["v"] = work()
    except BaseException as e:  # handed to the main thread
      out["e"] = e

  motors = HOLD["motors"]
  cmds = [(c[0], 0.0, c[2], c[3], c[4]) for c in HOLD["cmds"]]
  heard = [time.monotonic()] * len(motors)
  problem = None
  period = 1.0 / THINK_HZ
  switch = sys.getswitchinterval()
  sys.setswitchinterval(0.001)  # the hold loop gets the interpreter back within ~1 ms of each reply
  th = threading.Thread(target=run, daemon=True)
  try:
    th.start()
    nxt = time.monotonic()
    while th.is_alive():
      got = _exchange_at(motors, cmds, time.monotonic(), period)
      now = time.monotonic()
      for i, (m, g) in enumerate(zip(motors, got)):
        if g is not None:
          heard[i] = now
          if g[6] and problem is None:
            problem = f"id {m.dev}: fault {g[6]} while holding"
        elif now - heard[i] > THINK_SILENCE and problem is None:
          problem = f"id {m.dev}: no feedback for {THINK_SILENCE:g} s while holding"
      nxt += period
      th.join(max(0.0, min(period, nxt - time.monotonic())))
  finally:
    sys.setswitchinterval(switch)
  HOLD["t"] = time.monotonic()
  if "e" in out:
    raise out["e"]
  if problem:
    raise Abort(problem)
  return out.get("v")


def run2(legs: list, dur: float, rows: list, tag: str, t_base: float, stats: dict, check=None) -> None:
  """Stream two (or more) motors on one bus in one loop at BUS["rate"]: each tick sends every motor its command in one write
  (or in BUS["group"]s, each group's replies collected before the next goes out), then collects every reply (exchange). legs: [{"m", "name", "traj": t -> (target, vff, kp, kd, tff), "torque_cap", "grav"}].
  The same aborts as run() for each motor (named in the message), and 0.1 s of silence from any one of them.
  check(t, got): an extra test on each tick's replies (None where a motor's reply missed the tick); it may raise Abort."""
  t0 = time.monotonic()
  nxt, last = t0, [t0] * len(legs)
  while (t := time.monotonic() - t0) < dur:
    cmds = []
    for L in legs:
      c = L["traj"](t)
      if abs(c[1]) > L.get("speed_cap", CAP_SPEED) + 1e-6 or abs(c[4]) > L.get("tff_cap", GRAV_AMP_CAP) + L.get("tff_extra", 0.0):
        raise Abort(f"{L['name']}: trajectory out of caps: vff {c[1]:.2f}, tff {c[4]:.2f}")
      cmds.append(c)
    t_cmd = time.monotonic()
    got = exchange([L["m"] for L in legs], cmds, t_cmd)  # one write for all, or in BUS["group"]s
    now = time.monotonic()
    stats["ticks"] = stats.get("ticks", 0) + 1
    for i, (L, c, g) in enumerate(zip(legs, cmds, got)):
      if g is None:
        stats[f"missed_{L['name']}"] = stats.get(f"missed_{L['name']}", 0) + 1
        late = stats.setdefault("late_at", [])  # when (s into this run2), the first few
        if len(late) < 20 and (not late or late[-1] != round(t, 3)):
          late.append(round(t, 3))
        if now - last[i] > ABORT_SILENCE:
          raise Abort(f"{L['name']}: no feedback for 0.1 s")
        continue
      last[i] = now
      stats["max_reply_ms"] = max(stats.get("max_reply_ms", 0.0), (g[0] - t_cmd) * 1000.0)
      rows.append((f"{tag}:{L['name']}", t_cmd - t_base, c[0], c[1], c[2], c[3], c[4], g[0] - t_base, g[1], g[2], g[3], g[4]))
      if L.get("ema_s"):  # torque beyond what's expected, averaged over ~ema_s (plus the instant absolute limit)
        extra = g[3] - L["grav"](g[1])
        k_ema = min(1.0, (1.0 / BUS["rate"]) / L["ema_s"])
        L["ema"] = L.get("ema", extra) + k_ema * (extra - L.get("ema", extra))
        cap = L["torque_cap"]
        if L.get("allow"):  # leg-walk6's ladder: room for the model's error on the speed terms, averaged the same way
          a_now = L["allow"]()
          L["ema_allow"] = L.get("ema_allow", a_now) + k_ema * (a_now - L.get("ema_allow", a_now))
          cap += L["ema_allow"]
        if "shares" in L:
          L["shares"].append(abs(L["ema"]) / cap)
        if "fit" in L:  # (beyond the model, its speed terms) each tick: what the ladder learns from
          L["fit"].append((extra, *L["parts"]()))
        if abs(L["ema"]) > cap:
          raise Abort(f"{L['name']}: torque {g[3]:+.2f} N*m: {L['ema']:+.2f} beyond the weight and acceleration, averaged "
                      f"over {L['ema_s'] * 1000:.0f} ms (> {f'{cap:.2f}' if L.get('allow') else L['torque_cap']})")
        _check(g, c[0], c[2], L.get("abs_cap", ABORT_TORQUE), None, who=f"{L['name']}: ", abs_cap=L.get("abs_cap", ABORT_TORQUE))
      else:
        _check(g, c[0], c[2], L["torque_cap"], L.get("grav"), who=f"{L['name']}: ", abs_cap=L.get("abs_cap", ABORT_TORQUE))
    if check is not None:
      check(t, got)
    HOLD.update(motors=[L["m"] for L in legs], cmds=cmds, t=time.monotonic())
    nxt += 1.0 / BUS["rate"]
    time.sleep(max(0.0, nxt - time.monotonic()))


def _creep(m: Motor, d: int, p_from: float, dist: float, rows: list, t_base: float, tag: str) -> None:
  """Creep d * dist from p_from at the search speed (soft spring, no feed-forward), then hold 0.5 s. A fast torque rise
  on the way (the RISE test of the searches) means something is in the way: abort."""
  hist: list = []
  b0, b1 = RISE_BASE
  st = {"hits": 0}
  t_move = dist / KNEE_SEARCH_SPEED

  def touch(row):
    hist.append(d * row[10])
    n = len(hist)
    if n > b0:
      base = sum(hist[n - b0:n - b1]) / (b0 - b1)
      st["hits"] = st["hits"] + 1 if hist[-1] - base > RISE_TQ else 0
    if st["hits"] >= RISE_FRAMES:
      raise Abort(f"the leg met something {math.degrees(abs(row[8] - p_from)):.0f} deg into a {math.degrees(dist):.0f} deg creep; "
                  "not walking")
    return False

  def traj(t):
    tt = min(t, t_move)
    return p_from + d * KNEE_SEARCH_SPEED * tt, (d * KNEE_SEARCH_SPEED if t < t_move else 0.0), KNEE_KP, KNEE_KD, 0.0

  run(m, traj, t_move + 0.5, rows, tag, t_base, stop=touch, torque_cap=GRAV_SEARCH_TQ)


# --- leg D on the rig (2026-12-06): the knee carries the real shin + both ankle motors + foot (~1.35 kg; CAD ~1.2 N*m
# held level), the hip the whole leg (~5.1-5.4 N*m level; the stub-era leg was 1.41). With that much weight neither joint
# may be off while the other moves (the shin would flop, or the knee would swing the thigh), so both stay on from the
# start, in one loop. Model (both motors turn the same way, STRAIGHT_DIR for both): knee torque = G2(p_hip + p_knee)
# (the shin's angle in the world), hip torque = G1(p_hip) + G2(p_hip + p_knee). Learned each run: G2 from the knee
# bending the shin out and back while the hip holds; G1 from the hip lifting the leg out and back while the knee holds the
# shin nearly straight (the knee's torque in that lift checks the model and the motors' directions).
ABORT_TORQUE_HIP = 8.0  # N*m, leg D's hip only (the builder 2026-12-06; holding the whole leg level needs ~5.4)
LEGD_KNEE_STOPS_DEG = (-5.0, 100.0)  # T4D (past ~107 deg the calf motor would hit the thigh)
LEGD_HIP_AMP = (2.0, 7.0)  # N*m to hold the whole leg level, shin straight: outside this it isn't leg D on the rig
LEGD_KNEE_AMP = (0.3, 3.0)  # N*m to hold the shin + ankle motors + foot level
LEGD_KP = 30.0  # spring for the creeps (kp 10 would lag ~0.4 rad holding 4 N*m: the tracking abort)
LEGD_HOLD_KP = 40.0  # the joint holding still while the other one creeps
LEGD_KD = {"hip": 2.0, "knee": 0.8}  # damping for both (kd 0.5 would leave the whole leg ringing: zeta ~0.1 on the hip)
LEGD_MOVE_LAG = math.radians(4.0)  # a positioning move stops if a joint falls this far behind (something in the way, or
#                                    it turns the other way: a stop "found" turning the wrong way, then backed off into)
LEGD_CREEP_RAMP = 0.3  # s: a creep comes up to the search speed over this (a jump to it sets the heavy leg swinging)
LEGD_SEARCH_TQ = {"hip": 7.5, "knee": 3.5}  # torque aborts while a joint's weight isn't known yet
LEGD_FIT_RMS = 0.35  # N*m: the weight models must explain the creep torques this well
LEGD_COUPLE_RMS = 0.4  # N*m: the knee's torque during the hip's lift vs what the shin model says
LEGD_SEARCH_LIMIT = math.radians(45.0)  # each straight stop must be this close to where the joint hangs
LEGD_KNEE_CAL = math.radians(60.0)  # the knee bends the shin this far from straight and back to learn its weight
LEGD_KNEE_HOLD = math.radians(5.0)  # the knee's angle from straight while the hip learns the leg (shin nearly straight)
LEGD_KNEE_R_EFF = 0.12  # m: the knee's inertia ~ (its weight torque / g) x this + the rotor (shin + foot ~0.15 m out)
LEGD_TFF_CAP = {"hip": LEGD_HIP_AMP[1] + 1.0, "knee": LEGD_KNEE_AMP[1] + 1.0}
LEGD_ABS = {"hip": ABORT_TORQUE_HIP, "knee": ABORT_TORQUE}
LEGD_STALL = (0.2, 0.5, 3)  # a creep has met something when, over the last 0.2 s, it moved under 50% of what it was
#                            told, 3 checks running (a stop it rests on from the start: the trend test needs 1 s first)
# (run 196: 30% let the knee creep ~35% of its told speed into a stop that gives a little, found only at 2.6 N*m; a free
#  creep moves ~100% and never pushes 1 N*m harder, so 50% can't trip early; replayed on runs 188 / 189 / 196)
LEGD_FIND_HOLD = 0.5  # N*m: what a found stop's creep carries on (ease, the back-off) is at most this beyond what it
#                       needed as it set off (run 196 carried 1.5 N*m of pressing into the back-off and lagged 4 deg)
LEGD_STALL_TQ = 1.0  # N*m: ... and it pushes this much harder than when it set off (not just the weight + stiction it
#                      has to overcome before it starts moving)
# ... beyond the weight it may have gained since it set off, in a weighing creep (find=False) of a joint not yet weighed:
# the heaviest it's expected to be level times |sin| of how far it has come (run 236, 2026-12-12: the whole leg lifted
# from hanging, set off holding friction the other way (+0.25), stuck for ~0.15 s 4.5 deg in, stick-slip, as run 230
# moved there too, at the same ~0.9 N*m: 1.18 N*m "harder", taken for something in the way). The Rise trend test and
# the absolute caps stay as they were
def _stall_allow(who: str) -> float:
  return {"hip": max(LEGD_HIP_AMP[1], HIP6_PITCH_AMP[1]), "knee": LEGD_KNEE_AMP[1],
          "roll": HIP6_ROLL_AMP[1]}.get(who, 0.0)
LEGD_HIP_R_EFF = 0.27  # m: the hip's inertia ~ (the leg's weight torque / g) x this + the rotor (CAD leg D: ~0.14 + 0.01;
#                        run 198's ladder fits ~0.144 kg m^2 with the foot on, where this gives 0.185: kept, the sim's
#                        two-link leg needs more, and the cross-pull (LEGD_THIGH) was most of what was missing)
LEGD_THIGH = 0.210  # m: leg D's hip pitch axis -> knee axis (CAD leg/thigh.py THIGH). The two-link swing's cross-pull:
#                     the hip feels the knee's acceleration (and the knee the hip's) through M12 = I_shin + h0 cos(d), plus
#                     the velocity terms h0 sin(d); h0 = the shin's weight reach (G2 / g) x this; d = the knee from where
#                     the shin's weight hangs in line with the thigh. Run 198 (ladder stopped at 2x): the hip's torque
#                     beyond the model was mostly the knee's acceleration (fit 0.05-0.08 kg m^2, physics 0.06-0.07);
#                     with it the 2x rung's 1.30 N*m p99 replays as 0.79 (the next speed's guess 1.11, under LADDER_TQ)


class _Found(Exception):
  pass


class Rise:
  """A stop (or something in the way): the torque (times the direction d) rising RISE_TQ above where its recent trend
  was heading, for RISE_FRAMES frames running. The trend: a straight line through the torque from 1.0 s to 0.3 s ago
  (a heavy leg's weight changes the creep torque by up to ~0.8 N*m/s, which a flat baseline would take for a stop)."""

  def __init__(self, d: int):
    self.d, self.h, self.hits, self.trend = d, [], 0, None
    self.base, self.need = tuple(_frames(x) for x in RISE_BASE), _frames(RISE_FRAMES)  # the same times at any loop rate

  def __call__(self, tq: float) -> bool:
    self.h.append(self.d * tq)
    b0, b1 = self.base
    n = len(self.h)
    if n <= b0:
      return False
    seg = self.h[n - b0:n - b1]
    m = len(seg)
    xc = (m - 1) / 2
    mean = sum(seg) / m
    k = sum((i - xc) * (y - mean) for i, y in enumerate(seg)) / sum((i - xc) ** 2 for i in range(m))
    self.trend = mean + k * (b0 - 1 - xc)
    self.hits = self.hits + 1 if self.h[-1] - self.trend > RISE_TQ else 0
    return self.hits >= self.need


def _fit_sin(samples: list) -> tuple:
  """Least squares tau = a sin(x) + b cos(x) + f * d over samples (x, d, tau). Returns (Gravity(a, b), rms, f, n)."""
  if len(samples) < 300:
    raise Abort(f"weight fit: only {len(samples)} creep samples")
  X = [(math.sin(x), math.cos(x), d) for x, d, _ in samples]
  y = [t for _, _, t in samples]
  A = [[sum(r[i] * r[j] for r in X) for j in range(3)] for i in range(3)]
  a, b, f = _solve(A, [sum(r[i] * yy for r, yy in zip(X, y)) for i in range(3)])
  rms = math.sqrt(sum((yy - (a * r[0] + b * r[1] + f * r[2])) ** 2 for r, yy in zip(X, y)) / len(y))
  return Gravity(a, b), rms, f, len(y)


def _shift(G: "Gravity", c: float) -> "Gravity":
  """g(p) = G(p + c), as a Gravity in p."""
  return Gravity(G.a * math.cos(c) - G.b * math.sin(c), G.a * math.sin(c) + G.b * math.cos(c))


class LegD:
  """Hip + knee of leg D on one bus, both on, in one loop (run2). The weight models fill in as they're learned: G2 (the
  shin, of p_hip + p_knee), then G1 (the rest, of p_hip). Before a joint's model is known it is fed a fixed torque
  (`hold`, what it held when the move began) and its torque check is the absolute search cap; after, the checks count
  only what goes beyond the model at the measured positions."""

  def __init__(self, hip: "Motor", knee: "Motor", rows: list, t_base: float, stats: dict):
    self.hip, self.knee, self.rows, self.t_base, self.stats = hip, knee, rows, t_base, stats
    self.G1 = self.G2 = None
    self.hold = {"hip": 0.0, "knee": 0.0}
    self.ankle: "LegDAnkle | None" = None  # leg-walk4: both ankle motors in every loop once they're on
    self.hip6: "LegDHip | None" = None  # leg-walk6: the new hip's roll + yaw, after the ankle motors, once on

  def ankle_legs(self, gain=None) -> list:
    """The passengers' run2 legs: the ankle motors (once on), then the new hip's roll + yaw (once on)."""
    out = self.ankle.legs(gain) if self.ankle is not None and self.ankle.on else []
    return out + (self.hip6.legs(gain) if self.hip6 is not None and self.hip6.on else [])

  def index6(self, who: str) -> int:
    """Where the roll's / yaw's reply sits in a loop's replies: after hip, knee and the ankle motors (if on)."""
    return 2 + (2 if self.ankle is not None and self.ankle.on else 0) + LegDHip.NAMES.index(who)

  def with_ankle(self, check):
    """check, plus the foot's own check once the ankle motors are on (their replies follow hip's and knee's), and the
    roll's and yaw's once on (after those)."""
    a_on = self.ankle is not None and self.ankle.on
    h_on = self.hip6 is not None and self.hip6.on
    if not (a_on or h_on):
      return check

    def both(t, got):
      if check is not None:
        check(t, got)
      k = 2
      if a_on:
        self.ankle.check(got[2], got[3])
        k = 4
      if h_on:
        self.hip6.check(got[k], got[k + 1])
    return both

  def ankle_move(self, q1: tuple, tag: str, gains) -> None:
    """The foot from where it's held to q1 (pitch, roll rad) at ANKLE_MOVE_SPEED, hip and knee holding where they are."""
    a = self.ankle
    path, dur = _ankle_path([a.hold, q1], ANKLE_MOVE_SPEED, ANKLE_ACC)
    ph, pk = self.pos()
    a.path = path
    try:
      self.drive(lambda t: (ph, 0.0), lambda t: (pk, 0.0), dur + 0.3, tag, gains)
    finally:
      a.path = None
    a.hold = tuple(q1)

  def ff_knee(self, ph: float, pk: float) -> float:
    return self.G2(ph + pk) if self.G2 is not None else self.hold["knee"]

  def ff_hip(self, ph: float, pk: float) -> float:
    if self.G1 is None:
      return self.hold["hip"]
    return self.G1(ph) + (self.G2(ph + pk) if self.G2 is not None else 0.0)

  def model(self, name: str, ph: float, pk: float) -> float:
    return self.ff_hip(ph, pk) if name == "hip" else self.ff_knee(ph, pk)

  def known(self, name: str) -> bool:
    return (self.G1 if name == "hip" else self.G2) is not None

  def pos(self) -> tuple[float, float]:
    return self.hip.last[1], self.knee.last[1]

  def leg(self, name: str, traj, beyond: float = KNEE_SWING_TQ, add=None, absolute: bool = False, **kw) -> dict:
    """A run2 leg. beyond: the torque cap past the model (once known); add(): more expected torque (the walk's inertia
    and friction feed-forward); absolute: ignore the model, use the search cap (lowering the leg after an abort)."""
    m = self.hip if name == "hip" else self.knee
    L = {"m": m, "name": name, "traj": traj, "abs_cap": LEGD_ABS[name], "tff_cap": LEGD_TFF_CAP[name], **kw}
    if self.known(name) and not absolute:
      other = self.knee if name == "hip" else self.hip
      if name == "hip":
        L["grav"] = lambda p: self.model("hip", p, other.last[1]) + (add() if add else 0.0)
      else:
        L["grav"] = lambda p: self.model("knee", other.last[1], p) + (add() if add else 0.0)
      L["torque_cap"] = beyond
    else:
      L["torque_cap"] = LEGD_SEARCH_TQ[name]
    return L

  def drive(self, path_h, path_k, dur: float, tag: str, gains, check=None, absolute: bool = False, ankle_gain=None) -> None:
    """Both joints along path_x(t) -> (x, v) for dur s; gains (kp_h, kd_h, kp_k, kd_k), each a number or a function of
    t. Feed-forward: the model at the commanded positions. The ankle (once on) follows its own path or holds;
    ankle_gain(t) scales its gains (the ramp at the start)."""
    kp_h, kd_h, kp_k, kd_k = (g if callable(g) else (lambda t, g=g: g) for g in gains)
    cmd = {}

    def tr_h(t):
      xh, vh = path_h(t)
      xk = path_k(t)[0]
      cmd["k"] = xk
      return xh, vh, kp_h(t), kd_h(t), self.ff_hip(xh, xk)

    def tr_k(t):
      xk, vk = path_k(t)
      return xk, vk, kp_k(t), kd_k(t), self.ff_knee(path_h(t)[0], xk)

    run2([self.leg("hip", tr_h, absolute=absolute), self.leg("knee", tr_k, absolute=absolute)] + self.ankle_legs(ankle_gain),
         dur, self.rows, tag, self.t_base, self.stats, check=self.with_ankle(check))

  def move(self, h1: float, k1: float, v: float, tag: str, kp_h: float = LEGD_KP, kp_k: float = LEGD_KP,
           absolute: bool = False, six: dict | None = None) -> None:
    """Both from where they are to (h1, k1), trapezoids at v (KNEE_ACC), starting together. six (leg-walk6): {"roll" /
    "yaw": motor position}: those go there too, from where they're held, in the same loop (each carrying its weight)."""
    h0, k0 = self.pos()
    H = self.hip6
    six = {n: (H.hold[n], x) for n, x in (six or {}).items()} if H is not None and H.on else {}
    dur = max([trapezoid(0.0, h0, h1, v, KNEE_ACC)[2], trapezoid(0.0, k0, k1, v, KNEE_ACC)[2]]
              + [trapezoid(0.0, a, b, v, KNEE_ACC)[2] for a, b in six.values()]) + 0.3
    paths = (lambda t: trapezoid(t, h0, h1, v, KNEE_ACC)[:2]), (lambda t: trapezoid(t, k0, k1, v, KNEE_ACC)[:2])
    for n, (a, b) in six.items():
      H.path[n] = lambda t, n=n, a=a, b=b: (*trapezoid(t, a, b, v, KNEE_ACC)[:2], H.ff_at(n, trapezoid(t, a, b, v, KNEE_ACC)[0]))

    def lag(t, got):  # not after an abort (an unknown joint carried down lags by its changing weight / kp)
      for name, path, g in zip(("hip", "knee"), paths, got):
        if g is not None and abs(g[1] - path(t)[0]) > LEGD_MOVE_LAG:
          raise Abort(f"{name}: {math.degrees(abs(g[1] - path(t)[0])):.0f} deg behind where it should be, pushing "
                      f"{g[3]:+.2f} N*m: something in the way (or this motor turns the other way round)")

    try:  # the roll and yaw (if moving) are checked by LegDHip.check: HIP6_PATH_ERR
      self.drive(*paths, dur, tag, (kp_h, LEGD_KD["hip"], kp_k, LEGD_KD["knee"]), check=None if absolute else lag,
                 absolute=absolute)
    finally:
      for n, (_a, b) in six.items():
        H.path[n], H.hold[n] = None, b

  def creep(self, who: str, d: int, dist: float, tag: str, find: bool) -> tuple[float, float]:
    """`who` creeps d * up to dist from where it is at the search speed (spring LEGD_KP), the other holding still
    (LEGD_HOLD_KP). find: a torque rise is the stop: ease off there (spring centred on it, carrying the torque the creep
    needed just before) and return (stop position, that torque); no rise within dist = abort. Not find: a rise means
    something is in the way: abort; returns (where it ended, 0). who "roll" / "yaw" (leg-walk6): that one creeps (spring
    LEGD_KP, from where it's held), the hip and knee hold still."""
    ph, pk = self.pos()
    H = self.hip6
    six = who in LegDHip.NAMES
    for n in ("hip", "knee"):  # a joint without a model holds what it holds now
      if not self.known(n):
        self.hold[n] = (self.hip if n == "hip" else self.knee).last[3]
    if H is not None and H.on:
      H.carry_now()
    p_from = ph if who == "hip" else pk if who == "knee" else H.hold[who]
    v, ta = KNEE_SEARCH_SPEED, LEGD_CREEP_RAMP
    t_move = dist / v + ta / 2  # the ramp in costs ta / 2 of travel time
    det = Rise(d)
    st = {"p": None, "hold": 0.0, "stalls": 0}
    i = 0 if who == "hip" else 1 if who == "knee" else self.index6(who)
    weighed = H.known(who) if six else self.known(who)
    allow = _stall_allow(who) if not find and not weighed else 0.0
    hist: list = []  # (t, p, d * torque, commanded p) of the mover
    w_s, frac, n_need = LEGD_STALL

    def along(t):  # distance and speed along the creep at t
      if t < ta:
        return v * t * t / (2 * ta), v * t / ta
      return min(dist, v * (t - ta / 2)), (v if t < t_move else 0.0)

    def moving(t):
      x, s = along(t)
      return p_from + d * x, d * s

    def check(t, got):
      g = got[i]
      if g is None:
        return
      hist.append((t, g[1], d * g[3], moving(t)[0]))
      rise = det(g[3])
      stall = False
      if w_s + 0.05 <= t <= t_move:  # moved less than it was told over the last w_s seconds, pushing harder than at first
        old = next((h for h in reversed(hist) if h[0] <= t - w_s), None)
        first = [h[2] for h in hist[:5]]
        if old is not None:
          told = d * (moving(t)[0] - old[3])
          harder = d * g[3] - sum(first) / len(first) - allow * abs(math.sin(g[1] - p_from)) > LEGD_STALL_TQ
          st["stalls"] = st["stalls"] + 1 if d * (g[1] - old[1]) < frac * told and harder else 0
          stall = st["stalls"] >= n_need
      if rise or stall:
        if not find:
          raise Abort(f"{who}: the leg met something {math.degrees(abs(g[1] - p_from)):.0f} deg into a "
                      f"{math.degrees(dist):.0f} deg creep; stopping")
        before = [h[2] for h in hist if t - 2 * w_s <= h[0] <= t - w_s - 0.1] or [hist[0][2]]
        first = [h[2] for h in hist[:5]]
        f0, b0 = sum(first) / len(first), sum(before) / len(before)
        b0 = max(f0 - LEGD_FIND_HOLD, min(f0 + LEGD_FIND_HOLD, b0))  # not the stop's pressing (run 196)
        st["p"], st["hold"] = g[1], d * b0  # what the creep needed before it met the stop
        raise _Found()
      if find and t > t_move + 1.0:
        raise Abort(f"{who}: no stop turning {d:+d} within {math.degrees(dist):.0f} deg of where it "
                    + (f"started: is the hip's {who} stop in place?" if six else "hung: is the "
                       + ("thigh bolted to the hip motor, and the stop blocks on L4b?" if who == "hip" else
                          "shin bolted to the knee motor, and T4D's stop blocks on?")) + " (or this motor turns the other way)")

    hold_h, hold_k = (lambda t: (ph, 0.0)), (lambda t: (pk, 0.0))
    kd_h, kd_k = LEGD_KD["hip"], LEGD_KD["knee"]
    if six:  # hip and knee hold; the passenger follows `moving` with its spring at LEGD_KP (LegDHip.legs)
      paths, gains = (hold_h, hold_k), (LEGD_HOLD_KP, kd_h, LEGD_HOLD_KP, kd_k)
      H.path[who] = lambda t: (*moving(t), H.ff_at(who, moving(t)[0]))
      H.creeping = who
    else:
      paths = (moving, hold_k) if who == "hip" else (hold_h, moving)
      gains = (LEGD_KP, kd_h, LEGD_HOLD_KP, kd_k) if who == "hip" else (LEGD_HOLD_KP, kd_h, LEGD_KP, kd_k)
    try:
      self.drive(*paths, t_move + (2.0 if find else 0.5), tag, gains, check=check)
    except _Found:
      p, hold = st["p"], st["hold"]
      if six:  # spring centred on the stop, carrying what the creep carried (as the hip and knee do below)
        H.path[who], H.hold[who] = None, p
        if not H.known(who):
          H.ff_hold[who] = hold
        self.drive(hold_h, hold_k, 0.3, "ease", gains)
        return p, hold
      if not self.known(who):
        self.hold[who] = hold
      if who == "hip":  # spring centred on the stop, carrying what the creep carried: no pressing, no sagging back
        self.drive(lambda t: (p, 0.0), hold_k, 0.3, "ease", gains)
      else:
        self.drive(hold_h, lambda t: (p, 0.0), 0.3, "ease", gains)
      return p, hold
    finally:
      if six:
        if H.path[who] is not None:  # it ran its whole way (or stopped): held where the creep ended
          H.path[who], H.hold[who] = None, moving(t_move)[0]
        H.creeping = None
    return (H.m[who].last[1] if six else self.pos()[i]), 0.0

  def samples(self, tags) -> list:
    """(p_hip, p_knee, torque_hip, torque_knee, d) for the ticks where both answered, under each (tag, d), without the
    first and last GRAV_FIT_SKIP of each (the spring winding up; the turn)."""
    out = []
    for tag, d in tags:
      h = {r[1]: r for r in self.rows if r[0] == f"{tag}:hip"}
      k = {r[1]: r for r in self.rows if r[0] == f"{tag}:knee"}
      both = sorted(set(h) & set(k))
      skip = _frames(GRAV_FIT_SKIP)
      for t in both[skip:len(both) - skip]:
        out.append((h[t][8], k[t][8], h[t][10], k[t][10], d))
    return out

  def soften(self, tag: str = "soften", dur: float = 1.0) -> None:
    """Both springs and feed-forwards down to nothing over dur s, holding where they are (the leg hanging), then off."""
    ph, pk = self.pos()
    fh, fk = self.ff_hip(ph, pk), self.ff_knee(ph, pk)
    kh = kk = LEGD_KP

    def s(t):
      return max(0.0, 1 - t / dur)

    run2([self.leg("hip", lambda t: (ph, 0.0, kh * s(t), LEGD_KD["hip"] * s(t), fh * s(t)), absolute=True),
          self.leg("knee", lambda t: (pk, 0.0, kk * s(t), LEGD_KD["knee"] * s(t), fk * s(t)), absolute=True)]
         + self.ankle_legs(s), dur, self.rows, tag, self.t_base, self.stats)


def cmd_leg_walk(hip: Motor, knee: Motor, args, ankle: "LegDAnkle | None" = None) -> int:
  """Leg D on the rig walking in the air: the hip (M02, --id) and the knee (M03, --knee-id) follow one stride of the leg
  D sim's walk together, slowed --slow times (at least enough to keep every joint under 0.8 rad/s). The knee carries the
  real shin, both ankle motors (off: the foot hangs on its rods) and the foot; the hip carries all of it. Both motors
  stay on from the start to the end, in one loop.

  1. Both on, holding still where the leg hangs.
  2. Knee (hip holding): its straight stop by a torque rise (within 45 deg of where the shin hangs, or the motor turns
     the other way), then the shin bent 60 deg out and back at a crawl to learn its weight (G2).
  3. Knee to 5 deg from straight. Hip (the knee holding the shin there, carrying its weight): its straight stop, then
     the leg lifted 60 deg (or 10 past the walk) out and back to learn the rest (G1). The knee's torque during that lift
     must match the shin model (checks the model and that both motors turn the same way); the leg must hang near the
     hip's straight stop.
  4. Both to the walk's first pose, then --cycles strides (ramping up to speed and back), each joint fed the weight it
     carries at every point of the stride (the knee's load changes with the hip angle too).
  5. Knee back to 5 deg, the hip sets the leg down where it hangs, the knee lets the shin settle where it hangs (on its
     straight stop if it hangs past it), both soften and switch off.
  After an abort (not STOP, a fault or silence) both stay on and carry the leg back down the same way before switching
  off. Angles: rig hip = 35 deg - walk hip flexion, rig knee = walk knee bend, both from straight (-5 deg stop blocks).

  ankle (leg-walk4, cmd_leg_walk4): first the ankle's hand calibration with every motor off (ankle-swing's), LET GO; then
  the ankle motors switch on with the hip and knee, take the foot to level and hold it there through 2-3 (the shin and
  foot weighed as one); to the stride's first pose, then the foot follows the sim's ankle stride with the hip and knee;
  back to level, and 5 with the foot held level, all four softened and off together. Any abort: the ankle motors off
  first (the foot hangs loose on its rods), then the usual carry-down."""
  margin_lo, margin_hi = (math.radians(x) for x in KNEE_MARGIN_DEG)
  if not (1 <= args.slow <= WALK_SLOW_CAP and 1 <= args.cycles <= WALK_CYCLES_CAP and 5 <= args.kp <= KNEE_KP_CAP
          and margin_lo - 1e-9 <= args.margin <= margin_hi + 1e-9 and args.knee_id != hip.dev):
    print(f"refused: slow {args.slow} (1..{WALK_SLOW_CAP:g}), cycles {args.cycles} (1..{WALK_CYCLES_CAP}), kp {args.kp} "
          f"(5..{KNEE_KP_CAP}), margin {args.margin} rad, knee id {args.knee_id} (not the hip's {hip.dev})")
    return 2
  deg = math.degrees
  q0 = math.radians(KNEE_STOPS_DEG[0])  # the straight stop blocks (hip: L4b; knee: T4D), in joint angle
  q_kbent = math.radians(LEGD_KNEE_STOPS_DEG[1])
  sgn = -STRAIGHT_DIR  # motor direction that bends
  span = getattr(args, "span", "walk") or "walk"
  if span not in ("walk", *WALK_SPANS):
    print(f"refused: span {span} (walk, {', '.join(WALK_SPANS)})")
    return 2
  vals = {"hip": [WALK_HIP_AT_ZERO - x for x in WALK_D["hip"]], "knee": list(WALK_D["knee"])}  # rig angles from straight
  if span != "walk":  # stretch each joint's stride about its middle to fill the band
    for n in vals:
      lo, hi = min(vals[n]), max(vals[n])
      b_lo, b_hi = WALK_SPANS[span][n]
      vals[n] = [(b_lo + b_hi) / 2 + (v - (lo + hi) / 2) * (b_hi - b_lo) / (hi - lo) for v in vals[n]]
  hip_f, knee_f = _fourier(vals["hip"], 1.0), _fourier(vals["knee"], 1.0)  # over one unit of time
  grid = [i / 1000 for i in range(1000)]
  peak = max(max(abs(hip_f(u)[1]), abs(knee_f(u)[1])) for u in grid) / WALK_D["period"]  # rad/s at full speed
  if ankle is not None:
    peak = max(peak, ankle.peak())  # the cranks' fastest turn
  ladder = [float(x) for x in args.ladder.split(",") if x.strip()] if getattr(args, "ladder", "") else []
  if ladder:  # faster and faster: each rung's joints may reach WALK_LADDER_SPEED_CAP
    if not all(1.0 <= x <= WALK_SLOW_CAP for x in ladder) or any(b > a for a, b in zip(ladder, ladder[1:])):
      print(f"refused: ladder {args.ladder} (each 1..{WALK_SLOW_CAP:g}, each no slower than the one before)")
      return 2
    rungs = []
    fastest = ladder_fastest()
    if any(x < fastest for x in ladder):
      print(f"(left out: {', '.join(f'{x:g}' for x in ladder if x < fastest)} x slower; at {BUS['rate']:g} Hz the ladder goes no "
            f"faster than {fastest:g} x slower: at the sim's speed the knee whips round faster than a loop under "
            f"{LADDER_FULL_SPEED_HZ:g} Hz follows)")
    for x in ladder:  # each no faster than the speed cap allows (nor ladder_fastest()); drop repeats
      x = round(max(x, peak / WALK_LADDER_SPEED_CAP, fastest), 2)
      if not rungs or x < rungs[-1] - 1e-9:
        rungs.append(x)
  else:
    rungs = [max(args.slow, peak / WALK_SPEED_CAP)]
  slow = rungs[0]
  T = WALK_D["period"] * slow
  rng = {n: (min(f(u)[0] for u in grid), max(f(u)[0] for u in grid)) for n, f in (("hip", hip_f), ("knee", knee_f))}
  q_top = max(q0 + WALK_CAL_SPAN, rng["hip"][1] + math.radians(10.0))  # the highest the hip goes (learning the weight)
  qk_top = min(max(q0 + LEGD_KNEE_CAL, rng["knee"][1] + math.radians(10.0)), q_kbent - args.margin)
  qk_hold = max(LEGD_KNEE_HOLD, q0 + args.margin)
  for n, (lo, hi) in rng.items():
    if lo < q0 + args.margin or hi > (q_top - math.radians(10) if n == "hip" else q_kbent - args.margin):
      raise Abort(f"the walk's {n} ({deg(lo):.0f}..{deg(hi):.0f} deg) is outside what this test moves")
  print(f"walk: one stride {WALK_D['period']:.2f} s in the sim, here {T:.1f} s ({slow:.1f} x slower: peak joint speed "
        f"{peak / slow:.2f} rad/s); rig hip {deg(rng['hip'][0]):.0f}..{deg(rng['hip'][1]):.0f} deg, knee "
        f"{deg(rng['knee'][0]):.0f}..{deg(rng['knee'][1]):.0f} deg from straight; the hip never goes past {deg(q_top):.0f}, "
        f"the knee past {deg(qk_top):.0f}", flush=True)
  if len(rungs) > 1:
    strides = ", ".join(f"{WALK_D['period'] * x:.2f}" for x in rungs)
    print(f"speed ladder: {', '.join(f'{x:g}' for x in rungs)} x slower ({args.cycles} strides each; strides of "
          f"{strides} s); it stops climbing if a joint strays over {deg(LADDER_ERR):.0f} deg, needs over {LADDER_TQ} N*m "
          f"beyond weight + acceleration, or {LADDER_LATE * 100:.0f}% of replies come late", flush=True)
  RESULT.update(slow=round(slow, 2), stride_s=round(T, 2), knee_id=knee.dev, span=span, leg="D",
                hip_band_deg=[round(deg(x), 1) for x in rng["hip"]], knee_band_deg=[round(deg(x), 1) for x in rng["knee"]])
  if ankle is not None:
    (p0, p1), (r0, r1) = ankle.band()
    print(f"ankle: the foot pitches {deg(p0):+.0f}..{deg(p1):+.0f} deg (- = toe up), rolls {deg(r0):+.0f}..{deg(r1):+.0f} "
          f"(+ = outer edge up) relative to the shin; motors {hip.dev}, {knee.dev} then {ankle.hi.dev}, {ankle.lo.dev}, "
          f"{'in pairs' if BUS['group'] == 2 else 'all in one write'}, at {BUS['rate']:.0f} Hz", flush=True)
    RESULT.update(ankle_ids=[ankle.hi.dev, ankle.lo.dev], foot_pitch_band_deg=[round(deg(p0), 1), round(deg(p1), 1)],
                  foot_roll_band_deg=[round(deg(r0), 1), round(deg(r1), 1)], rate_hz=BUS["rate"], group=BUS["group"])

  t_base = time.monotonic()
  rows, stats = Rows(), {}
  L = LegD(hip, knee, rows, t_base, stats)
  L.ankle = ankle
  st = {"h_str": None, "k_str": None, "q_hang": None, "ph0": None, "pk0": None}

  def to_p(p_str, q):  # joint angle from straight -> motor position
    return p_str + sgn * (q - q0)

  def to_q(p_str, p):
    return q0 + sgn * (p - p_str)

  try:
    from_csv = getattr(args, "from_csv", None)
    if ankle is not None:  # 0. the ankle's calibration (by hand, or from a recording), every motor off
      if from_csv:
        print(f"Every motor LIMP (powered, not holding). Ankle calibration from the recording {from_csv}: no hand calibration.", flush=True)
      else:
        print("Every motor LIMP (powered, not holding). Steady the shin with one hand and move the foot with the other.", flush=True)
      ankle.calibrate(rows, t_base, args.margin, from_csv)
      print(f"{'HANDS OFF' if from_csv else 'LET GO of'} the foot and step back: all four motors switch on in {ANKLE_LET_GO_S:.0f} s; the knee then the hip "
            "feel for their stops and lift the leg (the foot ~45 cm out from the hip), then the walk", flush=True)
      time.sleep(ANKLE_LET_GO_S)
    # 1. both on, holding still where the leg hangs (the knee first: if it doesn't answer, nothing has moved)
    if ankle is None:
      set_timeout(knee, args.ticks)
      fbk = knee.enable()
      if fbk is None:
        raise Abort("knee: no feedback after enable")
      set_timeout(hip, args.ticks)
      fbh = hip.enable()
      if fbh is None:
        raise Abort("hip: no feedback after enable")
    else:  # every timeout first, then all four on back to back, those already on kept fed (each enable waits 50 ms)
      for m_ in (knee, hip, ankle.hi, ankle.lo):
        set_timeout(m_, args.ticks)
      fbk, fbh, fb_hi, fb_lo = (_enable_fed([knee, hip, ankle.hi, ankle.lo]) + [None] * 4)[:4]
      if fbk is None or fbh is None:
        raise Abort(f"{'knee' if fbk is None else 'hip'}: no feedback after enable")
      q_hang = ankle.switched_on(fb_hi, fb_lo)
    ph0, pk0 = fbh[1], fbk[1]
    st.update(ph0=ph0, pk0=pk0)
    L.drive(lambda t: (ph0, 0.0), lambda t: (pk0, 0.0), 1.0, "ramp",
            (lambda t: LEGD_HOLD_KP * min(1.0, t), lambda t: LEGD_KD["hip"] * min(1.0, t),
             lambda t: LEGD_HOLD_KP * min(1.0, t), lambda t: LEGD_KD["knee"] * min(1.0, t)), ankle_gain=lambda t: min(1.0, t))
    print(f"both on, holding the leg where it hangs (hip {deg(ph0):+.1f}, knee {deg(pk0):+.1f} deg)", flush=True)
    if ankle is not None:
      L.ankle_move(ANKLE_LEVEL, "a-level", (LEGD_HOLD_KP, LEGD_KD["hip"], LEGD_HOLD_KP, LEGD_KD["knee"]))
      print(f"ankle on: the foot hung at pitch {deg(q_hang[0]):+.1f}, roll {deg(q_hang[1]):+.1f} deg; now held level "
            "(sole square to the shin)", flush=True)

    # 2. knee: straight stop, then the shin bent out and back to learn its weight
    print(f"knee (hip holding): feeling for the straight stop at {deg(KNEE_SEARCH_SPEED):.1f} deg/s", flush=True)
    pk_str, _ = L.creep("knee", STRAIGHT_DIR, LEGD_SEARCH_LIMIT, "kfind", find=True)
    st["k_str"] = pk_str
    RESULT.update(knee_straight_deg=round(deg(pk_str - pk0), 2))
    L.move(L.pos()[0], to_p(pk_str, q0 + args.margin), 2 * KNEE_SEARCH_SPEED, "kback", kp_h=LEGD_HOLD_KP)
    span_k = qk_top - (q0 + args.margin)
    print(f"bending the shin {deg(span_k):.0f} deg out and back at a crawl to learn its weight", flush=True)
    L.creep("knee", sgn, span_k, f"kcal{sgn:+d}", find=False)
    L.creep("knee", -sgn, span_k, f"kcal{-sgn:+d}", find=False)
    smp, (G2, rms_k, fric_k, n_k) = think(lambda: _sampled_fit(  # held while it fits (run 206)
      L.samples(((f"kcal{sgn:+d}", float(sgn)), (f"kcal{-sgn:+d}", float(-sgn)))),
      lambda smp: [(ph + pk, d, tk) for ph, pk, _th, tk, d in smp]))
    ph_now = L.pos()[0]
    qk_hang = to_q(pk_str, G2.hang(pk_str + ph_now) - ph_now)
    RESULT.update(knee_weight_level_nm=round(G2.amp, 3), knee_fit_rms=round(rms_k, 3), knee_friction_nm=round(fric_k, 3),
                  knee_hang_deg=round(deg(qk_hang - q0), 2), knee_fit_samples=n_k)
    print(f"shin + foot: {G2.amp:.2f} N*m to hold level; it hangs {deg(qk_hang - q0):+.1f} deg from the knee's straight "
          f"stop; friction {fric_k:.2f} N*m; the model explains the creep to {rms_k:.2f} N*m RMS ({n_k} samples)", flush=True)
    if not LEGD_KNEE_AMP[0] <= G2.amp <= LEGD_KNEE_AMP[1]:
      raise Abort(f"the shin needs {G2.amp:.2f} N*m to hold level ({LEGD_KNEE_AMP[0]}..{LEGD_KNEE_AMP[1]} expected for "
                  "leg D's shin + foot); not walking")
    if rms_k > LEGD_FIT_RMS:
      raise Abort(f"the shin model misses the creep torque by {rms_k:.2f} N*m RMS (cap {LEGD_FIT_RMS}): something drags; "
                  "not walking")
    if abs(qk_hang - q0) > WALK_HANG_TOL:
      raise Abort(f"the shin hangs {deg(abs(qk_hang - q0)):.0f} deg from the knee's straight stop (the thigh hanging): "
                  "the knee motor turns the other way round, or the shin is on wrong; not walking")
    L.G2 = G2

    # 3. knee to 5 deg; hip: straight stop, the leg lifted out and back to learn the rest
    L.move(L.pos()[0], to_p(pk_str, qk_hold), 2 * KNEE_SEARCH_SPEED, "khold", kp_h=LEGD_HOLD_KP)
    print(f"hip (knee holding the shin {deg(qk_hold):.0f} deg from straight): feeling for the straight stop", flush=True)
    ph_str, _ = L.creep("hip", STRAIGHT_DIR, LEGD_SEARCH_LIMIT, "hfind", find=True)
    st["h_str"] = ph_str
    RESULT.update(hip_straight_deg=round(deg(ph_str - ph0), 2))
    L.move(to_p(ph_str, q0 + args.margin), L.pos()[1], 2 * KNEE_SEARCH_SPEED, "hback", kp_k=LEGD_HOLD_KP)
    span_h = q_top - (q0 + args.margin)
    print(f"lifting the leg {deg(span_h):.0f} deg out and back at a crawl to learn its weight", flush=True)
    L.creep("hip", sgn, span_h, f"hcal{sgn:+d}", find=False)
    L.creep("hip", -sgn, span_h, f"hcal{-sgn:+d}", find=False)
    smp, (G1, rms_h, fric_h, n_h) = think(lambda: _sampled_fit(  # held while it fits (run 206)
      L.samples(((f"hcal{sgn:+d}", float(sgn)), (f"hcal{-sgn:+d}", float(-sgn)))),
      lambda smp: [(ph, d, th - G2(ph + pk)) for ph, pk, th, _tk, d in smp]))
    couple = think(lambda: math.sqrt(sum((tk - G2(ph + pk)) ** 2 for ph, pk, _th, tk, _d in smp) / len(smp)))
    pk_hold = to_p(pk_str, qk_hold)
    Gt = Gravity(G1.a + _shift(G2, pk_hold).a, G1.b + _shift(G2, pk_hold).b)  # the whole leg, the knee at its hold angle
    q_hang = to_q(ph_str, Gt.hang(ph_str))
    st["q_hang"] = q_hang
    RESULT.update(hip_weight_level_nm=round(Gt.amp, 3), hip_fit_rms=round(rms_h, 3), hip_weight_fit_rms=round(rms_h, 3),
                  hip_friction_nm=round(fric_h, 3), hip_hang_deg=round(deg(q_hang - q0), 2), hip_fit_samples=n_h,
                  knee_follow_rms=round(couple, 3))
    print(f"whole leg: {Gt.amp:.2f} N*m to hold it level (shin straight); it hangs {deg(q_hang - q0):+.1f} deg from the "
          f"hip's straight stop; friction {fric_h:.2f} N*m; the model explains the lift to {rms_h:.2f} N*m RMS; the knee "
          f"felt the shin as the model says to {couple:.2f} N*m RMS", flush=True)
    if not LEGD_HIP_AMP[0] <= Gt.amp <= LEGD_HIP_AMP[1]:
      raise Abort(f"the leg needs {Gt.amp:.2f} N*m to hold level ({LEGD_HIP_AMP[0]}..{LEGD_HIP_AMP[1]} expected for leg D: "
                  "clamped with the beam up, the leg hanging?); not walking")
    if rms_h > LEGD_FIT_RMS:
      raise Abort(f"the leg model misses the lift torque by {rms_h:.2f} N*m RMS (cap {LEGD_FIT_RMS}): something drags; "
                  "not walking")
    if couple > LEGD_COUPLE_RMS:
      raise Abort(f"during the lift the knee felt the shin {couple:.2f} N*m RMS off the model (cap {LEGD_COUPLE_RMS}): "
                  "the hip and knee motors don't turn the same way round, or something on the shin catches; not walking")
    if abs(q_hang - q0) > WALK_HANG_TOL:
      raise Abort(f"the leg hangs {deg(abs(q_hang - q0)):.0f} deg from the hip's straight stop: L4a's beam should point "
                  "straight up with the leg hanging down (or this motor turns the other way round); not walking")
    L.G1 = G1

    # 4. to the walk's first pose, then walk
    hip_walk, knee_walk = think(lambda: (_fourier(vals["hip"], T), _fourier(vals["knee"], T)))
    phw, pkw = to_p(ph_str, hip_walk(0.0)[0]), to_p(pk_str, knee_walk(0.0)[0])
    L.move(phw, pkw, 2 * KNEE_SEARCH_SPEED, "to-start")
    if ankle is not None:
      L.ankle_move(ankle.start(), "a-start", (LEGD_KP, LEGD_KD["hip"], LEGD_KP, LEGD_KD["knee"]))
    J_h = Gt.amp / 9.81 * LEGD_HIP_R_EFF + J_ROTOR
    J_k = G2.amp / 9.81 * LEGD_KNEE_R_EFF + J_ROTOR
    kd_h = min(CAP_KD, max(KNEE_KD, 2 * WALK_ZETA * math.sqrt(args.kp * J_h)))
    kd_k = min(CAP_KD, max(KNEE_KD, 2 * WALK_ZETA * math.sqrt(args.kp * J_k)))
    h0 = G2.amp / 9.81 * LEGD_THIGH  # the cross-pull (LEGD_THIGH)
    I_s = max(0.0, J_k - J_ROTOR)  # the shin + foot about the knee
    RESULT.update(hip_inertia_ff=round(J_h, 4), knee_inertia_ff=round(J_k, 4), hip_kd=round(kd_h, 2), knee_kd=round(kd_k, 2),
                  couple_h0=round(h0, 4), couple_I_shin=round(I_s, 4))
    print(f"walking: {args.cycles} strides{' per speed' if len(rungs) > 1 else ''}, kp {args.kp:g}, the hip carrying the "
          f"leg ({Gt.amp:.2f} N*m level) and the knee the shin ({G2.amp:.2f})", flush=True)
    L.drive(lambda t: (phw, 0.0), lambda t: (pkw, 0.0), 0.6, "stiffen",
            (lambda t: LEGD_KP + (args.kp - LEGD_KP) * min(1.0, t / 0.5),
             lambda t: LEGD_KD["hip"] + (kd_h - LEGD_KD["hip"]) * min(1.0, t / 0.5),
             lambda t: LEGD_KP + (args.kp - LEGD_KP) * min(1.0, t / 0.5),
             lambda t: LEGD_KD["knee"] + (kd_k - LEGD_KD["knee"]) * min(1.0, t / 0.5)))

    acc = {"hip": 0.0, "knee": 0.0}  # the commanded acceleration this tick (the torque checks add J x this)
    fric = {"hip": min(0.3, max(0.1, fric_h)), "knee": min(0.3, max(0.1, fric_k))}
    ffr = {"hip": 0.0, "knee": 0.0}  # the friction feed-forward this tick
    cpl = {"hip": 0.0, "knee": 0.0}  # the other joint's pull this tick (LEGD_THIGH)
    J = {"hip": J_h, "knee": J_k}
    cap_v = WALK_LADDER_SPEED_CAP if len(rungs) > 1 or rungs[0] < peak / WALK_SPEED_CAP - 1e-9 else CAP_SPEED
    cmdq = {}

    def walk_legs(hw, kw, total, ramp_s, aw=None):
      def traj(name, f, p_ref, kd):
        other = kw if name == "hip" else hw

        def tr(t):
          tau, rate, rate_dot = _warp(t + _lead(), total, ramp_s)
          q, dq, ddq = f(tau)
          a = sgn * (ddq * rate * rate + dq * rate_dot)
          v = sgn * dq * rate
          acc[name] = a
          ffr[name] = WALK_FRIC_COMP * fric[name] * math.tanh(v / WALK_FRIC_V)
          oq, odq, oddq = other(tau)  # the other joint at the same instant: the two-link cross-pull (motor terms)
          oa, ov = sgn * (oddq * rate * rate + odq * rate_dot), sgn * odq * rate
          dm = sgn * ((q if name == "knee" else oq) - qk_hang)
          m12, hs = I_s + h0 * math.cos(dm), h0 * math.sin(dm)
          cpl[name] = m12 * oa - hs * (2 * v * ov + ov * ov) if name == "hip" else m12 * oa + hs * ov * ov
          x = to_p(p_ref, q)
          cmdq[name] = x
          if name == "hip":
            xk = to_p(pk_str, kw(tau)[0])
            w = L.ff_hip(x, xk)
          else:
            w = L.ff_knee(cmdq.get("hip", to_p(ph_str, hw(tau)[0])), x)
          return x, v, args.kp, kd, w + J[name] * a + ffr[name] + cpl[name]
        return tr
      out = [L.leg("hip", traj("hip", hw, ph_str, kd_h), add=lambda: J_h * acc["hip"] + ffr["hip"] + cpl["hip"],
                   speed_cap=cap_v, tff_extra=1.5, ema_s=WALK_EMA_S),
             L.leg("knee", traj("knee", kw, pk_str, kd_k), add=lambda: J_k * acc["knee"] + ffr["knee"] + cpl["knee"],
                   speed_cap=cap_v, tff_extra=1.5, ema_s=WALK_EMA_S)]
      if aw is not None:  # the foot along the sim's ankle stride, on the same clock as the hip and knee
        fp, fr = aw
        ankle.path = lambda t: (fp(_warp(t + _lead(), total, ramp_s)[0])[0], fr(_warp(t + _lead(), total, ramp_s)[0])[0])
        out += ankle.legs(speed_cap=cap_v)
        ankle.path = None
      return out

    def rung_stats(rws, s, secs):
      out = {}
      if ankle is not None:
        for name in ("M04", "M05"):
          sel = [r for r in rws if r[0] == f"walk:{name}"]
          if sel:
            out.update({f"{name}_peak_torque": round(max(abs(r[10]) for r in sel), 3),
                        f"{name}_worst_err_deg": round(deg(max(abs(r[8] - r[2]) for r in sel)), 2),
                        f"temp_{name}": round(max(r[11] for r in sel), 1), f"missed_{name}": s.get(f"missed_{name}", 0)})
        out.update(foot_worst_err_deg=round(deg(ankle.err), 2),
                   foot_worst_err_at=[round(deg(x), 1) for x in (ankle.err_at or (0.0, 0.0))])
      for name in ("hip", "knee"):
        sel = [r for r in rws if r[0] == f"walk:{name}"]
        if not sel:
          return None
        errs = [abs(r[8] - r[2]) for r in sel]
        beyond = sorted(abs(r[10] - r[6]) for r in sel)  # the feed-forward sent minus the torque measured
        out.update({f"{name}_worst_err_deg": round(deg(max(errs)), 2),
                    f"{name}_rms_err_deg": round(deg(math.sqrt(sum(e * e for e in errs) / len(errs))), 2),
                    f"{name}_worst_torque": round(beyond[-1], 3), f"{name}_p99_torque": round(beyond[int(0.99 * (len(beyond) - 1))], 3),
                    f"{name}_peak_torque": round(max(abs(r[10]) for r in sel), 3),
                    f"{name}_peak_speed": round(max(abs(r[3]) for r in sel), 2),
                    f"{name}_wobble": _wobble(sel),
                    f"temp_{name}": round(max(r[11] for r in sel), 1)})
      ticks = s.get("ticks", 0)
      names = ("hip", "knee", "M04", "M05") if ankle is not None else ("hip", "knee")
      out.update(ticks=ticks, missed_hip=s.get("missed_hip", 0), missed_knee=s.get("missed_knee", 0),
                 late_pct=round(100.0 * sum(s.get(f"missed_{n}", 0) for n in names) / max(1, len(names) * ticks), 1),
                 loop_hz=round(len([r for r in rws if r[0] == "walk:hip"]) / secs, 1) if secs > 0 else None,
                 max_reply_ms=round(s.get("max_reply_ms", 0.0), 2))
      return out

    results = []
    for i, x in enumerate(rungs):
      Tr = WALK_D["period"] * x
      hw, kw = think(lambda: (_fourier(vals["hip"], Tr), _fourier(vals["knee"], Tr)))  # held while it fits (run 206)
      total = args.cycles * Tr
      if i:  # rest a moment at the start pose between speeds
        acc["hip"] = acc["knee"] = ffr["hip"] = ffr["knee"] = cpl["hip"] = cpl["knee"] = 0.0
        L.drive(lambda t: (phw, 0.0), lambda t: (pkw, 0.0), 1.0, "rest", (args.kp, kd_h, args.kp, kd_k))
      ramp_s = min(WALK_RAMP, max(0.5, Tr))
      s: dict = {}
      n0 = len(rows)
      if len(rungs) > 1:
        print(f"  {x:g} x slower: strides of {Tr:.2f} s, joints up to {peak / x:.2f} rad/s", flush=True)
      if ankle is not None:
        ankle.err, ankle.err_at = 0.0, None  # the foot's worst over this walk
      legs_w = think(lambda: walk_legs(hw, kw, total, ramp_s, ankle.stride(Tr) if ankle is not None else None))
      t_walk = time.monotonic()
      run2(legs_w, total + ramp_s + 0.2, rows, "walk", t_base, s, check=L.with_ankle(None))
      secs = time.monotonic() - t_walk
      for k2, v2 in s.items():
        stats[k2] = max(stats.get(k2, 0), v2) if k2 == "max_reply_ms" else stats.get(k2, 0) + v2
      r = think(lambda: rung_stats(rows[n0:], s, secs))  # held while it adds up (run 206: 315 ms silent at 200 Hz)
      r.update(slow=round(x, 2), stride_s=round(Tr, 2))
      results.append(r)
      if len(rungs) > 1:
        print(f"    hip within {r['hip_worst_err_deg']:.1f} deg, knee within {r['knee_worst_err_deg']:.1f} deg; speed wobble "
              f"{r['hip_wobble']:.3f} / {r['knee_wobble']:.3f} rad/s RMS; beyond weight + acceleration "
              f"{r['hip_p99_torque']:.2f} / {r['knee_p99_torque']:.2f} N*m in 99% of ticks, {r['hip_worst_torque']:.2f} / "
              f"{r['knee_worst_torque']:.2f} at worst (torque peaks {r['hip_peak_torque']:.2f} / "
              f"{r['knee_peak_torque']:.2f}); {r['late_pct']:.1f}% of replies late; {r['loop_hz']} Hz"
              + (f"; foot within {r.get('foot_worst_err_deg', 0):.1f} deg, ankle peaks {r.get('M04_peak_torque', 0):.2f} / "
                 f"{r.get('M05_peak_torque', 0):.2f} N*m" if ankle is not None else ""), flush=True)
        k2 = (x / rungs[i + 1]) ** 2 if i < len(rungs) - 1 else 1.0
        f0 = results[0]
        nxt_tq = max(f0[f"{n}_p99_torque"] + max(0.0, r[f"{n}_p99_torque"] - f0[f"{n}_p99_torque"]) * k2 for n in ("hip", "knee"))
        nxt_err = max(f0[f"{n}_worst_err_deg"] + max(0.0, r[f"{n}_worst_err_deg"] - f0[f"{n}_worst_err_deg"]) * k2 for n in ("hip", "knee"))
        r.update(next_p99_torque=round(nxt_tq, 2), next_worst_err_deg=round(nxt_err, 1))
        worst_err = max(r['hip_worst_err_deg'], r['knee_worst_err_deg'])
        worst_tq = max(r['hip_p99_torque'], r['knee_p99_torque'])
        more = i < len(rungs) - 1
        grow = lambda key: f0.get(key, 0.0) + max(0.0, r.get(key, 0.0) - f0.get(key, 0.0)) * k2  # noqa: E731
        extra = [(f"the next speed would peak about {grow(f'{n}_peak_torque'):.1f} N*m at the {n} (aborts at {LEGD_ABS[n]:g})",
                  more and grow(f"{n}_peak_torque") > LEGD_ABS[n] - LADDER_PEAK_MARGIN[n]) for n in ("hip", "knee")]
        if ankle is not None:  # the foot: stop climbing before its aborts (5 deg off its path, 1.5 N*m at a motor)
          a_tq = max(r.get("M04_peak_torque", 0.0), r.get("M05_peak_torque", 0.0))
          nxt_ferr, nxt_atq = grow("foot_worst_err_deg"), max(grow("M04_peak_torque"), grow("M05_peak_torque"))
          r.update(next_foot_err_deg=round(nxt_ferr, 1), next_ankle_torque=round(nxt_atq, 2))
          extra += [(f"the foot strayed {r.get('foot_worst_err_deg', 0):.1f} deg", r.get("foot_worst_err_deg", 0) > deg(LADDER_FOOT_ERR)),
                    (f"an ankle motor needed {a_tq:.2f} N*m", a_tq > LADDER_ANKLE_TQ),
                    (f"the next speed would put the foot about {nxt_ferr:.1f} deg off", more and nxt_ferr > deg(LADDER_FOOT_ERR)),
                    (f"the next speed would need about {nxt_atq:.2f} N*m at an ankle motor", more and nxt_atq > LADDER_ANKLE_TQ)]
        why = [w for w, bad in extra if bad] + [w for w, bad in (
          (f"a joint strayed {worst_err:.1f} deg", worst_err > deg(LADDER_ERR)),
          (f"{worst_tq:.2f} N*m beyond weight + acceleration (99% of ticks)", worst_tq > LADDER_TQ),
          (f"{r['late_pct']:.0f}% of replies late", r['late_pct'] > 100 * LADDER_LATE),
          (f"the next speed would need about {nxt_tq:.2f} N*m beyond weight + acceleration", nxt_tq > LADDER_TQ and i < len(rungs) - 1),
          (f"the next speed would stray about {nxt_err:.1f} deg", nxt_err > deg(LADDER_ERR) and i < len(rungs) - 1)) if bad]
        if why and i < len(rungs) - 1:
          print(f"  not going faster: {'; '.join(why)}", flush=True)
          RESULT.update(stopped_because="; ".join(why))
          break
    RESULT.update(rungs=results, top_slow=results[-1]["slow"])
    acc["hip"] = acc["knee"] = ffr["hip"] = ffr["knee"] = cpl["hip"] = cpl["knee"] = 0.0
    if ankle is not None:  # the walk ended at its first pose: the foot back to level before the leg is set down
      ankle.hold = ankle.start()
      L.ankle_move(ANKLE_LEVEL, "a-level", (args.kp, kd_h, args.kp, kd_k))
    # 5. knee back to 5 deg, the leg set down where it hangs, the shin settles, both off
    _legd_park(L, st, args, to_p, rows)
    if ankle is not None and getattr(ankle, "stamp", None):  # a clean run: the recording still holds (ankle-swing's rule)
      ankle.off()
      try:
        set_timeout(ankle.hi, ankle.stamp)
        set_timeout(ankle.lo, ankle.stamp)
        print(f"ankle motors marked {ankle.stamp} again: the recording {from_csv} still holds while the power stays on", flush=True)
      except Abort as e:
        print(f"(couldn't mark the ankle motors again: {e})", flush=True)
  except Abort as e:
    if ankle is not None and ankle.on:
      ankle.off()  # first: the foot hangs loose on its rods (harmless), the leg is carried down without it
      print("  ankle motors off (the foot hangs loose)", flush=True)
    _legd_abort(L, st, args, to_p, str(e))
    raise
  finally:
    if args.save:
      save(list(rows), args.save)

  last = RESULT["rungs"][-1]
  RESULT.update({k: v for k, v in last.items() if k not in ("slow", "stride_s")}, cycles=args.cycles, kp=args.kp,
                slow=last["slow"], stride_s=last["stride_s"])
  T = last["stride_s"]
  print(f"result: {args.cycles} strides of {T:.1f} s; hip followed within {last['hip_worst_err_deg']:.1f} deg (RMS "
        f"{last['hip_rms_err_deg']:.1f}), {last['hip_worst_torque']:.2f} N*m beyond the weight (and acceleration) at most; "
        f"knee within {last['knee_worst_err_deg']:.1f} deg (RMS {last['knee_rms_err_deg']:.1f}), "
        f"{last['knee_worst_torque']:.2f} N*m at most; loop {RESULT['loop_hz']} Hz, missed replies hip {RESULT['missed_hip']} "
        f"/ knee {RESULT['missed_knee']} of {RESULT['ticks']}, slowest reply {RESULT['max_reply_ms']:.1f} ms")
  if ankle is not None:
    print(f"        foot within {last['foot_worst_err_deg']:.1f} deg of its path; ankle torque peaks M04 "
          f"{last.get('M04_peak_torque', 0):.2f} / M05 {last.get('M05_peak_torque', 0):.2f} N*m (cap {ANKLE_TQ}); missed "
          f"replies M04 {last.get('missed_M04', 0)} / M05 {last.get('missed_M05', 0)}")
  return 0


def _legd_park(L: LegD, st: dict, args, to_p, rows, absolute: bool = False) -> None:
  """Set the leg down and switch off. A joint whose weight is known: the knee to 5 deg from straight (the shin straight
  under the thigh), the hip sets the leg down where it hangs (on its straight stop if it hangs past it, the last stretch
  at a crawl), then the knee lets the shin settle where it hangs (likewise). A joint whose weight isn't known (an abort
  before it was learned and checked): back to where it hung when the test began, at a crawl. Then both soften and off."""
  q0 = math.radians(KNEE_STOPS_DEG[0])
  qk_hold = max(LEGD_KNEE_HOLD, q0 + args.margin)
  for n, m in (("hip", L.hip), ("knee", L.knee)):  # an unknown joint carries what it carries now
    if not L.known(n) and m.last is not None:
      L.hold[n] = m.last[3]
  ph, pk = L.pos()
  if L.G2 is not None:
    L.move(ph, to_p(st["k_str"], qk_hold), 2 * KNEE_SEARCH_SPEED, "park", absolute=absolute)
  elif st["pk0"] is not None:
    L.move(ph, st["pk0"], KNEE_SEARCH_SPEED, "park", absolute=absolute)
  ph, pk = L.pos()
  if L.G1 is not None:
    q_bent = math.radians(KNEE_STOPS_DEG[1])
    q_park = min(max(st["q_hang"], q0), q_bent - math.radians(2.0))
    edge = max(q_park, q0 + args.margin)
    L.move(to_p(st["h_str"], edge), pk, 2 * KNEE_SEARCH_SPEED, "park", absolute=absolute)
    if q_park < edge:
      L.move(to_p(st["h_str"], q_park), pk, KNEE_SEARCH_SPEED, "park", absolute=absolute)
  elif st["ph0"] is not None:
    L.move(st["ph0"], pk, KNEE_SEARCH_SPEED, "park", absolute=absolute)
  ph, pk = L.pos()
  if L.G2 is not None:
    qk_hang = q0 + (-STRAIGHT_DIR) * (L.G2.hang(st["k_str"] + ph) - ph - st["k_str"])
    qk_park = min(max(qk_hang, q0), math.radians(LEGD_KNEE_STOPS_DEG[1]) - math.radians(2.0))
    edge = max(qk_park, q0 + args.margin)
    if abs(edge - qk_hold) > 1e-6:
      L.move(ph, to_p(st["k_str"], edge), KNEE_SEARCH_SPEED, "park", absolute=absolute)
    if qk_park < edge:
      L.move(ph, to_p(st["k_str"], qk_park), KNEE_SEARCH_SPEED, "park", absolute=absolute)
  L.soften()
  L.knee.disable()
  L.hip.disable()
  if L.ankle is not None:
    L.ankle.off()


def _legd_abort(L: LegD, st: dict, args, to_p, msg: str) -> None:
  """After an abort: STOP, a fault or silence -> both off at once (main() also disables). A knee problem -> the knee
  off, the hip lowers what it carries alone (the shin then hangs free). Else both carry the leg down as in the park,
  checking only the absolute torque caps (the model may be what went wrong). Best effort: more trouble just stops."""
  hard = msg.startswith(("signal", "fault", "no feedback", "hip: fault", "hip: no feedback", "knee: fault",
                         "knee: no feedback"))
  if hard or not (L.hip.enabled and L.knee.enabled) or L.hip.last is None or L.knee.last is None:
    L.knee.disable()
    if not msg.startswith(("signal", "hip:", "fault", "no feedback")) and L.hip.enabled and L.hip.last is not None \
            and st["h_str"] is not None:
      q0 = math.radians(KNEE_STOPS_DEG[0])
      _let_down(L.hip, to_p(st["h_str"], q0 + math.radians(2.0)), L.rows, L.t_base, None, amp_cap=LEGD_HIP_AMP[1],
                tq_cap=LEGD_SEARCH_TQ["hip"])
    return
  print("  carrying the leg back down before switching off", flush=True)
  try:
    _legd_park(L, st, args, to_p, L.rows, absolute=True)
  except Abort as e2:
    print(f"  (lowering stopped: {e2})", flush=True)


# --- ankle-swing: leg D's push-rod ankle, both ankle motors (M04 + M05) moving the foot together -------------------
# The linkage (cad leg/calf.py + ankle.py + pushrod.py, as built 2026-12-06): leg frame at the ankle centre A,
# x forward, y outboard (left leg), z up, mm. Each motor's crank (35 mm) carries a rod end's ball; the rod (centre to
# centre, steel rods set 2026-12-06) runs to a ball on the foot 43.75 behind the ankle, 30 to either side, level with A
# at pitch = roll = 0. The foot pitches about A, then rolls about an axis 22 mm below A (pushrod.Rods: pitch < 0 = toe
# up, roll > 0 = outer edge up). theta = a crank's turn about its own motor's +Z (out of the output face), as
# calf.place() applies it: + lowers the crank's tip, for both motors. The motor reads p = offset + sign * theta, offset
# learned each session from the foot circled by hand (ankle_calibrate; the directions are this build's, checked).
ANKLE_RC, ANKLE_DROP, ANKLE_FOOT_X = 35.0, 22.0, -43.75
ANKLE_GEOM = {  # centre (x, z), crank direction at theta 0 (+1 forward), the crank pin's y, rod length, the foot ball's y
  "hi": dict(cx=-78.75, cz=126.0, arm=+1, y=40.5, rod=132.1, fy=+30.0),  # M04: the calf (upper) motor, outboard, long rod
  "lo": dict(cx=-8.75, cz=74.0, arm=-1, y=-35.0, rod=79.9, fy=-30.0),  # M05: the lower motor, inboard, short rod
}
ANKLE_STOPS_DEG = ((-35.0, 20.0), (-15.0, 15.0))  # pitch, roll: the knuckle's horns and the saddle (CAD; pushrod.STOPS)
# The hand calibration (2026-12-07, the builder's idea after runs 167 / 169 / 172 caught poses too early or mislabelled): with the
# motors limp he circles the foot around its whole range, then ends on one firm pose, the toe-up + outer-edge-up corner.
# The offsets come from where the foot stops (the toe-up stop and both roll stops: D5's toe-down horn may be broken);
# the motor directions are this build's (both runs 167 and 172: toe up turned both motors negative) and the corner checks them.
ANKLE_SIGN = (-1.0, -1.0)  # M04, M05: motor turn per crank turn of ankle_ik
ANKLE_CORNER = (-35.0, 15.0)  # deg: the end pose, toe up and the long rod's side up, both against their stops
ANKLE_CORNER_TOL = 8.0  # deg: the end pose must read this close to the corner
ANKLE_STILL = math.radians(0.5)  # the end pose counts once both motors stay within this for ANKLE_HOLD_S ...
ANKLE_HOLD_S = 2.5
ANKLE_COVER = 0.75  # ... and only after the circling has covered this much of the toe up/down and of the side-to-side range
ANKLE_SWEEP_WAIT = 150.0  # s to circle and end on the corner
ANKLE_ROLL_SPAN = (24.0, 36.0)  # deg: outer-up to inner-up as fitted (CAD 30)
ANKLE_ROLL_WINDOW = (-25.0, 15.0)  # deg of pitch where the roll stops are what limits roll: near toe-up the stops close in
                                   # (CAD), past toe-down the broken horn lets the foot go where nothing was designed
ANKLE_TOE_DOWN_MIN = 12.0  # deg: the circling must take the toe down at least this far
ANKLE_LET_GO_S = 5.0  # s between the end pose and the motors switching on
ANKLE_STOP_TOL = 8.0  # deg: the measured stops must be this close to the CAD's
ANKLE_SPANS = {"small": ((-15.0, 10.0), (-6.0, 6.0))}  # deg: pitch, roll swept ("full" = the measured stops less --margin)
ANKLE_KP_CAP, ANKLE_KD = 30.0, 0.6
ANKLE_SPEED_CAP, ANKLE_ACC = 0.35, 0.5  # rad/s, rad/s^2 of the foot
ANKLE_TQ = 1.5  # N*m per motor (the foot weighs ~0.27 kg: friction + kp x lag ~0.4)
ANKLE_POSE_ERR = math.radians(5.0)  # the foot (from both motors' readings) this far from where it should be: abort
ANKLE_CYCLES_CAP = 5


def ankle_foot_point(fy: float, pitch: float, roll: float) -> tuple:
  """A foot ball's centre in the leg frame (pushrod.Rods.foot_points, one point, pure Python)."""
  y, z = fy, ANKLE_DROP
  cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
  y1, z1 = cr * y - sr * z, sr * y + cr * z - ANKLE_DROP
  return cp * ANKLE_FOOT_X + sp * z1, y1, -sp * ANKLE_FOOT_X + cp * z1


def ankle_ik(pitch: float, roll: float, geom: dict | None = None) -> tuple:
  """(theta_hi, theta_lo) rad for a foot pose (rad). ValueError where a rod can't reach. geom: ANKLE_GEOM by default."""
  out = []
  for name in ("hi", "lo"):
    g = (geom or ANKLE_GEOM)[name]
    px, py, pz = ankle_foot_point(g["fy"], pitch, roll)
    a, b, e = g["cx"] - px, g["cz"] - pz, g["y"] - py
    c = (g["rod"] ** 2 - a * a - b * b - e * e - ANKLE_RC ** 2) / (2 * ANKLE_RC)
    r = math.hypot(a, b)
    if abs(c) > r:
      raise ValueError(f"the {name} rod can't reach pitch {math.degrees(pitch):.1f}, roll {math.degrees(roll):.1f}")
    out.append(math.acos(c / r) - math.atan2(b, g["arm"] * a))  # the branch with the rod hanging below the crank
  return tuple(out)


def ankle_fk(th_hi: float, th_lo: float, guess=(0.0, 0.0), geom: dict | None = None) -> tuple:
  """Foot (pitch, roll) rad from both crank turns: Newton on ankle_ik. ValueError if it doesn't settle."""
  q = list(guess)
  e = 1e-5
  for _ in range(30):
    f = ankle_ik(*q, geom)
    r = (f[0] - th_hi, f[1] - th_lo)
    fp, fm = ankle_ik(q[0] + e, q[1], geom), ankle_ik(q[0] - e, q[1], geom)
    gp, gm = ankle_ik(q[0], q[1] + e, geom), ankle_ik(q[0], q[1] - e, geom)
    j = [[(fp[i] - fm[i]) / (2 * e), (gp[i] - gm[i]) / (2 * e)] for i in range(2)]
    det = j[0][0] * j[1][1] - j[0][1] * j[1][0]
    if abs(det) < 1e-9:
      raise ValueError("the linkage is at a dead point")
    dq0 = (r[0] * j[1][1] - r[1] * j[0][1]) / det
    dq1 = (j[0][0] * r[1] - j[1][0] * r[0]) / det
    step = max(abs(dq0), abs(dq1))
    k = min(1.0, 0.2 / step) if step > 0 else 1.0  # at most ~11 deg per step
    q = [q[0] - k * dq0, q[1] - k * dq1]
    if step < 1e-9:
      return tuple(q)
  if max(abs(x) for x in r) > 1e-6:
    raise ValueError("no foot pose fits those crank angles")
  return tuple(q)


def _read_pos(m: Motor):
  """mechPos (rad) of a switched-off motor, asked up to 3 times (a reply now and then goes missing)."""
  for _ in range(3):
    p = m.read_param(0x7019, "f")
    if p is not None:
      return p
  return None


def _ankle_modes(c):
  """Crank turns -> (toe up/down mode, side-to-side mode): their spans don't depend on the offsets."""
  return (c[0] + c[1]) / 2, c[0] - c[1]


_ANKLE_SPAN = {}


def _ankle_spans() -> tuple:
  """The linkage's span of each mode over the stops (toe up to toe down at roll 0; roll -15..+15 at level)."""
  if not _ANKLE_SPAN:
    D = math.radians
    u = [_ankle_modes(ankle_ik(D(p), 0.0))[0] for p in ANKLE_STOPS_DEG[0]]
    v = [_ankle_modes(ankle_ik(0.0, D(r)))[1] for r in ANKLE_STOPS_DEG[1]]
    _ANKLE_SPAN["u"], _ANKLE_SPAN["v"] = abs(u[1] - u[0]), abs(v[1] - v[0])
  return _ANKLE_SPAN["u"], _ANKLE_SPAN["v"]


def _hull(pts: list) -> list:
  """Convex hull (monotone chain) of 2-D points."""
  pts = sorted(set(pts))
  if len(pts) < 3:
    return pts
  def half(seq):
    h = []
    for p in seq:
      while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
        h.pop()
      h.append(p)
    return h[:-1]
  return half(pts) + half(pts[::-1])


def _ankle_fit(pts: list, extra: list) -> tuple:
  """Crank offsets b (rad; crank = motor / sign - b) that put the circled trace's toe-up end at the toe-up stop and its
  side-to-side ends at the two roll stops (the toe-down end isn't used: D5's horn there may be broken). pts: the trace in
  motor / sign terms. Returns (b, [(pitch, roll) of each fitted point], the fitted points, the residual in deg)."""
  D = math.radians
  th0 = ankle_ik(0.0, 0.0)
  e = 1e-4
  jp, jr = ankle_ik(e, 0.0), ankle_ik(0.0, e)
  J = [[(jp[0] - th0[0]) / e, (jr[0] - th0[0]) / e], [(jp[1] - th0[1]) / e, (jr[1] - th0[1]) / e]]
  det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
  Ji = [[J[1][1] / det, -J[0][1] / det], [-J[1][0] / det, J[0][0] / det]]
  lin = lambda c, b: (Ji[0][0] * (c[0] - b[0] - th0[0]) + Ji[0][1] * (c[1] - b[1] - th0[1]),  # noqa: E731
                      Ji[1][0] * (c[0] - b[0] - th0[0]) + Ji[1][1] * (c[1] - b[1] - th0[1]))
  # the points that can be extreme: the hull, plus the most extreme by the straight-line estimate
  est = [(lin(c, (0.0, 0.0)), c) for c in pts]
  cand = set(_hull(pts))
  for k in (lambda q: q[0][0], lambda q: q[0][1], lambda q: -q[0][1]):
    cand.update(c for _q, c in sorted(est, key=k)[:8])
  bins = {}  # the edges of each 5 deg pitch band (the trace's outline where it isn't convex: the roll stops close in)
  for q, c in est:
    bins.setdefault(math.floor(math.degrees(q[0]) / 5.0), []).append((q[1], c))
  for band in bins.values():
    band.sort()
    cand.update(c for _r, c in band[:3] + band[-3:])
  cand = sorted(cand) + list(extra)
  q_est = [q for q, _c in est]
  d_p = min(q[0] for q in q_est) - D(ANKLE_STOPS_DEG[0][0])
  d_r = (max(q[1] for q in q_est) + min(q[1] for q in q_est)) / 2
  b = [J[0][0] * d_p + J[0][1] * d_r, J[1][0] * d_p + J[1][1] * d_r]

  def poses(b):
    out = []
    for c in cand:
      try:
        out.append(ankle_fk(c[0] - b[0], c[1] - b[1], guess=lin(c, b)))
      except ValueError:
        out.append(None)
    return out

  def resid(b, window):
    q = [x for x in poses(b) if x is not None]
    if not q:
      return [1.0, 1.0, 1.0]
    qw = [x for x in q if window[0] <= x[0] <= window[1]] or q  # the roll stops only where they are the limit (runs 174 / 176)
    return [min(x[0] for x in q) - D(ANKLE_STOPS_DEG[0][0]), max(x[1] for x in qw) - D(ANKLE_STOPS_DEG[1][1]),
            min(x[1] for x in qw) - D(ANKLE_STOPS_DEG[1][0])]

  ss = lambda r: sum(x * x for x in r)  # noqa: E731
  # first over the whole trace (smooth: what points count never changes), then with the roll stops only inside
  # ANKLE_ROLL_WINDOW, from there, each step capped and only taken if it fits better (points move in and out of the window)
  for window in ((-math.inf, math.inf), (D(ANKLE_ROLL_WINDOW[0]), D(ANKLE_ROLL_WINDOW[1]))):
    r0 = resid(b, window)
    for _ in range(12):
      cols = []
      for i in range(2):
        bb = list(b)
        bb[i] += 1e-4
        cols.append([(x - y) / 1e-4 for x, y in zip(resid(bb, window), r0)])
      a11 = sum(x * x for x in cols[0]); a12 = sum(x * y for x, y in zip(*cols)); a22 = sum(y * y for y in cols[1])
      g1 = sum(x * y for x, y in zip(cols[0], r0)); g2 = sum(x * y for x, y in zip(cols[1], r0))
      dt = a11 * a22 - a12 * a12
      if abs(dt) < 1e-12:
        break
      s1, s2 = (a22 * g1 - a12 * g2) / dt, (a11 * g2 - a12 * g1) / dt
      k = min(1.0, D(5.0) / max(abs(s1), abs(s2), 1e-12))
      for _half in range(6):
        bn = [b[0] - k * s1, b[1] - k * s2]
        rn = resid(bn, window)
        if ss(rn) < ss(r0):
          break
        k /= 2
      else:
        break
      step = max(abs(bn[0] - b[0]), abs(bn[1] - b[1]))
      b, r0 = bn, rn
      if step < 1e-6:
        break
  return b, poses(b), cand, math.degrees(math.sqrt(ss(r0) / 3))


def ankle_calibrate(hi: Motor, lo: Motor, rows: list, t_base: float) -> dict:
  """Motors limp: the builder circles the foot around its whole range (the output says how much it has seen), then ends on the
  toe-up + outer-edge-up corner, held still. The offsets come from the trace's stops (_ankle_fit); the corner must read
  as the corner (otherwise: toe up/down mixed, the other edge, or the ids swapped)."""
  deg = math.degrees
  sg = ANKLE_SIGN
  start = (_read_pos(hi), _read_pos(lo))
  if None in start:
    raise Abort(f"{'M04 (--id)' if start[0] is None else 'M05 (--lo-id)'} doesn't answer a position read")
  print("HANDS ON THE FOOT: the motors are powered but LIMP (they only read where the foot is). Take your time.\n"
        "1. CIRCLE the foot slowly around its whole range, a few times: toe UP to its stop (the TOE is the SHORT end, away "
        "from the calf motor M04), the long rod's side UP to its stop, toe DOWN about 20 deg (its stop is broken: don't "
        "push further), the short rod's side UP to its stop.\n"
        "2. When it says the range is covered, END on the corner: toe UP and the long rod's side UP, both pushed to their "
        "stops, and hold it still until it says 'got it'.", flush=True)
  u_span, v_span = _ankle_spans()
  pts, hist = [], []
  umin = vmin = 1e9
  umax = vmax = -1e9
  t0, last_say, covered, tried_at, last_hint, hint_at = time.monotonic(), -10.0, False, -10.0, "", -100.0
  while True:
    now = time.monotonic()
    if now - t0 > ANKLE_SWEEP_WAIT:
      raise Abort(f"no end pose within {ANKLE_SWEEP_WAIT:.0f} s (the motors were limp, nothing moved): "
                  + (last_hint or f"the circling covered toe up/down {(umax - umin) / u_span:.0%} and side to side "
                     f"{(vmax - vmin) / v_span:.0%} of the range (needs {ANKLE_COVER:.0%} of each): not held still at the corner"))
    ph, pl = _read_pos(hi), _read_pos(lo)
    if ph is None or pl is None:
      raise Abort(f"{'M04 (--id)' if ph is None else 'M05 (--lo-id)'} doesn't answer a position read")
    rows.append(("cal-sweep:hi", now - t_base, ph, 0.0, 0.0, 0.0, 0.0, now - t_base, ph, 0.0, 0.0, 0.0))
    rows.append(("cal-sweep:lo", now - t_base, pl, 0.0, 0.0, 0.0, 0.0, now - t_base, pl, 0.0, 0.0, 0.0))
    c = (ph / sg[0], pl / sg[1])
    pts.append((round(c[0], 4), round(c[1], 4)))
    u, v = _ankle_modes(c)
    umin, umax, vmin, vmax = min(umin, u), max(umax, u), min(vmin, v), max(vmax, v)
    cov_u, cov_v = (umax - umin) / u_span, (vmax - vmin) / v_span
    if cov_v > 1.6:  # the side-to-side mode can't span more than ~1.2 of its level range, even through the corners
      raise Abort("the two ankle motors turn against each other when the foot goes toe up / down: not the directions "
                  "this leg had in runs 167 / 172 (a crank or motor turned round?); nothing moved")
    hist.append((now, ph, pl))
    hist = [h for h in hist if h[0] >= now - ANKLE_HOLD_S]
    still = (now - hist[0][0] >= ANKLE_HOLD_S - 0.15
             and all(max(h[i] for h in hist) - min(h[i] for h in hist) <= ANKLE_STILL for i in (1, 2)))
    if not covered and cov_u >= ANKLE_COVER and cov_v >= ANKLE_COVER:
      covered = True
      print("  range covered. Now END on the corner: toe UP and the long rod's side UP, both against their stops, and "
            "hold it still", flush=True)
    if covered and still and now - tried_at >= ANKLE_HOLD_S:
      tried_at = now
      mh, ml = sum(h[1] for h in hist) / len(hist), sum(h[2] for h in hist) / len(hist)
      hold = (mh / sg[0], ml / sg[1])
      n = len(pts)
      mu = (sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n)
      if sum((p[0] - mu[0]) * (p[1] - mu[1]) for p in pts) <= 0:
        raise Abort("the two ankle motors turn against each other when the foot goes toe up / down: not the directions "
                    "this leg had in runs 167 / 172 (a crank or motor turned round? the ids swapped?); nothing moved")
      b, q, cand, rms = _ankle_fit(pts, [hold])
      qh = q[-1]
      if qh is None:
        hint = "the end pose doesn't fit the linkage (a rod off?)"
      else:
        ph_, rh_ = deg(qh[0]), deg(qh[1])
        if abs(ph_ - ANKLE_CORNER[0]) <= ANKLE_CORNER_TOL and abs(rh_ - ANKLE_CORNER[1]) <= ANKLE_CORNER_TOL:
          print(f"  got it: the corner reads pitch {ph_:+.1f}, roll {rh_:+.1f} deg (CAD {ANKLE_CORNER[0]:+.0f}, "
                f"{ANKLE_CORNER[1]:+.0f})", flush=True)
          break
        if ph_ > 5.0:
          hint = (f"that hold reads as TOE DOWN (pitch {ph_:+.0f}): the TOE is the SHORT end of the foot, away from the "
                  "calf motor M04; push it UP")
        elif rh_ < -ANKLE_CORNER_TOL / 2:
          hint = (f"that hold reads as the INNER edge up (roll {rh_:+.0f}): roll the LONG rod's side up instead (if that's "
                  "what you did, the two ankle ids look swapped: --id must be M04, the calf motor with the long rod)")
        else:
          hint = (f"that hold reads pitch {ph_:+.0f}, roll {rh_:+.0f}: not the corner yet, push the toe UP and the long "
                  "rod's side UP, both to their stops")
      if hint != last_hint or now - hint_at >= 10.0:
        print("  " + hint, flush=True)
        last_hint, hint_at = hint, now
    if now - last_say >= 3.0 and not still:
      print(f"  seen: toe up/down {min(cov_u, 1):.0%}, side to side {min(cov_v, 1):.0%} of the range"
            + ("" if covered else " -- keep circling"), flush=True)
      last_say = now
    time.sleep(0.05)
  return _ankle_stops(b, q, cand, rms, qh)


def _ankle_stops(b, q, cand, rms, qh=None) -> dict:
  """From _ankle_fit's result: where each stop is (the roll stops only inside ANKLE_ROLL_WINDOW), RESULT, the sanity
  checks (roll stops ANKLE_ROLL_SPAN apart, toe down at least ANKLE_TOE_DOWN_MIN), and what the moves may use: toe down
  no further than the CAD's stop (D5's horn may be broken), roll symmetric. qh: the corner the hand calibration ended on."""
  deg, D = math.degrees, math.radians
  sg = ANKLE_SIGN
  ok = [(x, c) for x, c in zip(q, cand) if x is not None]
  okw = [t for t in ok if D(ANKLE_ROLL_WINDOW[0]) <= t[0][0] <= D(ANKLE_ROLL_WINDOW[1])] or ok
  P = lambda f, pool=ok: max(pool, key=f)[0]  # noqa: E731
  tu, td = P(lambda t: -t[0][0]), P(lambda t: t[0][0])
  ou, iu = P(lambda t: t[0][1], okw), P(lambda t: -t[0][1], okw)
  stops = {"toe-up": (deg(tu[0]), deg(tu[1])), "toe-down": (deg(td[0]), deg(td[1])),
           "outer-up": (deg(ou[0]), deg(ou[1])), "inner-up": (deg(iu[0]), deg(iu[1]))}
  off = (sg[0] * b[0], sg[1] * b[1])
  level = (sg[0] * ankle_ik(0.0, 0.0)[0] + off[0], sg[1] * ankle_ik(0.0, 0.0)[1] + off[1])
  RESULT.update(ankle_sign=list(sg), ankle_off_deg=[round(deg(x), 2) for x in off], ankle_fit_rms_deg=round(rms, 2),
                ankle_stops_deg={k: [round(v[0], 1), round(v[1], 1)] for k, v in stops.items()},
                **({"ankle_corner_deg": [round(deg(qh[0]), 1), round(deg(qh[1]), 1)]} if qh else {}))
  span = stops["outer-up"][1] - stops["inner-up"][1]
  print(f"stops through the linkage: toe up {stops['toe-up'][0]:+.1f} deg (set to the CAD's -35), toe down reached "
        f"{stops['toe-down'][0]:+.1f} (CAD +20), roll {stops['inner-up'][1]:+.1f} .. {stops['outer-up'][1]:+.1f} (CAD "
        f"-15 .. +15: {span:.1f} apart); level = M04 {deg(level[0]):+.1f}, M05 {deg(level[1]):+.1f} deg; "
        f"fit {rms:.2f} deg", flush=True)
  if not ANKLE_ROLL_SPAN[0] <= span <= ANKLE_ROLL_SPAN[1]:
    raise Abort(f"the two roll stops came out {span:.0f} deg apart (CAD 30): both edges pushed to their stops while "
                "circling? a rod end or crank loose? Nothing moved")
  if stops["toe-down"][0] < ANKLE_TOE_DOWN_MIN:
    raise Abort(f"the toe only went {stops['toe-down'][0]:+.0f} deg down (circle it down to about 20); nothing moved")
  # what the moves may use: the toe-down end no further than the CAD's stop (D5's horn may be broken), roll symmetric
  use = dict(stops)
  use["toe-down"] = (min(stops["toe-down"][0], ANKLE_STOPS_DEG[0][1]), stops["toe-down"][1])
  use["outer-up"] = (stops["outer-up"][0], min(stops["outer-up"][1], -stops["inner-up"][1]))
  return {"sign": tuple(sg), "off": off, "stops": use}


ANKLE_CSV_RMS = 1.5  # deg: worst fit accepted from a recording (run 176: 0.08)


def _cal_stamp(path: str) -> int:
  """The mark foot-record leaves in both ankle motors' canTimeout (21000..21999 ticks, ~1.05 s: a sane timeout too).
  canTimeout is written to RAM only (README: type 18), so a power cut clears it to 0."""
  return 21000 + zlib.crc32(os.path.basename(path).encode()) % 1000


def _inside(hull: list, p: tuple, pad: float) -> bool:
  """p inside the (counter-clockwise, from _hull) outline, or within pad of it."""
  for a, c in zip(hull, hull[1:] + hull[:1]):
    ln = math.hypot(c[0] - a[0], c[1] - a[1])
    if ln > 1e-12 and ((c[0] - a[0]) * (p[1] - a[1]) - (c[1] - a[1]) * (p[0] - a[0])) / ln < -pad:
      return False
  return True


def _trace_from_csv(path: str) -> list:
  """Both ankle motors' readings from a saved log (foot-record's free:M04/M05 rows or a hand calibration's cal-sweep
  rows), in motor / sign terms."""
  try:
    with open(path) as f:
      rows = list(csv.DictReader(f))
  except OSError as e:
    raise Abort(f"can't read the recording {path}: {e}") from None
  tags = {r.get("tag") for r in rows}
  th, tl = ("free:M04", "free:M05") if "free:M04" in tags else ("cal-sweep:hi", "cal-sweep:lo")
  hi = [float(r["pos"]) for r in rows if r["tag"] == th]
  lo = [float(r["pos"]) for r in rows if r["tag"] == tl]
  sg = ANKLE_SIGN
  return [(a / sg[0], b / sg[1]) for a, b in zip(hi, lo)]


ANKLE_SLICE = 2 * math.pi / 7.75  # rad: after power-up the RS01 knows its angle only within this slice (README)
ANKLE_REST = ((-24.0, 5.0), 6.0)  # deg: a foot at rest: hanging (~17 toe up, runs 176 / 186) or left level by a run
#                                   (run 193: -0.6): pitch in this band, roll within this


def ankle_cal_from_csv(hi: Motor, lo: Motor, path: str) -> dict:
  """The ankle's calibration from an earlier read-only recording (foot-record) instead of the hand calibration (the builder,
  2026-12-07: "you've got enough data for your own motion range test"). After power-up the RS01 knows its angle only
  within a 46.45 deg slice (README); the foot's range is ~2 slices of each motor. So:
  - the mark foot-record left in both motors' canTimeout (RAM: a power cut clears it; any other test overwrites it)
    still there: the power has stayed on, the recording's readings still hold; the foot must be where it went;
  - mark gone (the power was cut, or another test ran; the builder 2026-12-07: "I'm done with" hand recordings): the foot's
    readings are tried in every slice of both motors (+-2); the recording is used only if the readings as they are
    (no slip) are the ONE reading that lands inside the recorded range with the foot at rest (ANKLE_REST: hanging or
    level). Run 176's hanging foot slipped one slice in both motors reads +19 toe down: refused, not taken. Assumes
    the foot rests hanging or level when the run starts (not held). Otherwise: let it hang, or record again.
  Then: the trace must cover the range, fit well and pass the hand calibration's checks. Returns ankle_calibrate's dict."""
  deg, D = math.degrees, math.radians
  stamp = _cal_stamp(path)
  marks = {}
  for name, m in (("M04", hi), ("M05", lo)):
    got, asked = None, 0
    while got is None and asked < 3:
      got = m.read_param(CAN_TIMEOUT, "L")
      asked += 1
    if got is None:
      raise Abort(f"{name}: it doesn't answer (power on? CAN wires?). Nothing moved")
    marks[name] = got
  marked = all(v == stamp for v in marks.values())
  trace = _trace_from_csv(path)
  pts = sorted(set((round(a, 4), round(b, 4)) for a, b in trace))
  if len(pts) < 100:
    raise Abort(f"only {len(pts)} readings in {path}: record again. Nothing moved")
  u_span, v_span = _ankle_spans()
  us, vs = zip(*(_ankle_modes(c) for c in pts))
  cov_u, cov_v = (max(us) - min(us)) / u_span, (max(vs) - min(vs)) / v_span
  mu = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
  if sum((p[0] - mu[0]) * (p[1] - mu[1]) for p in pts) <= 0:
    raise Abort("in that recording the two motors mostly turned against each other: not this linkage's directions. Nothing moved")
  if cov_u < ANKLE_COVER or cov_v < ANKLE_COVER:
    raise Abort(f"that recording covers toe up/down {cov_u:.0%}, side to side {cov_v:.0%} of the range (each needs "
                f"{ANKLE_COVER:.0%}): record again, out to every stop. Nothing moved")
  b, q, cand, rms = _ankle_fit(pts, [])
  print(f"calibration from {path}: {len(pts)} readings, covered toe up/down {cov_u:.0%}, side to side {cov_v:.0%}; "
        + (f"motors marked {stamp}: powered since" if marked else
           f"the mark is gone (canTimeout M04 {marks['M04']}, M05 {marks['M05']}: the power was cut or another test ran)"), flush=True)
  cal = _ankle_stops(b, q, cand, rms)
  if rms > ANKLE_CSV_RMS:
    raise Abort(f"the stops don't fit that recording well ({rms:.1f} deg, at most {ANKLE_CSV_RMS}): record again. Nothing moved")
  ph, pl = _read_pos(hi), _read_pos(lo)
  if ph is None or pl is None:
    raise Abort(f"{'M04' if ph is None else 'M05'}: no position reading. Nothing moved")
  sg = ANKLE_SIGN
  hull = _hull(pts)
  if marked:
    if not _inside(hull, (ph / sg[0], pl / sg[1]), D(3.0)):
      raise Abort(f"the foot reads M04 {deg(ph):+.1f}, M05 {deg(pl):+.1f} deg: somewhere the recording never went (a crank "
                  "slipped on its shaft?). Record again. Nothing moved")
  else:
    fits = []
    for k4 in range(-2, 3):
      for k5 in range(-2, 3):
        c = ((ph + k4 * ANKLE_SLICE) / sg[0], (pl + k5 * ANKLE_SLICE) / sg[1])
        if not _inside(hull, c, D(3.0)):
          continue
        try:
          qq = ankle_fk(c[0] - b[0], c[1] - b[1])
        except ValueError:
          continue
        if ANKLE_REST[0][0] <= deg(qq[0]) <= ANKLE_REST[0][1] and abs(deg(qq[1])) <= ANKLE_REST[1]:
          fits.append(((k4, k5), qq))
    if [k for k, _q in fits] != [(0, 0)]:
      seen = "; ".join(f"slipped {k[0]:+d},{k[1]:+d} slices: pitch {deg(qq[0]):+.0f}, roll {deg(qq[1]):+.0f}" for k, qq in fits) or "none"
      raise Abort(f"the foot reads M04 {deg(ph):+.1f}, M05 {deg(pl):+.1f} deg and the mark is gone: it can't tell for sure "
                  f"where the foot is (places that fit a foot resting hanging or level: {seen}). Let the foot hang (or "
                  "record again). Nothing moved")
    q0 = fits[0][1]
    print(f"the foot reads M04 {deg(ph):+.1f}, M05 {deg(pl):+.1f} deg: pitch {deg(q0[0]):+.1f}, roll {deg(q0[1]):+.1f}, the "
          "only place that fits (every slice of both motors tried): the recording still holds", flush=True)
    RESULT.update(ankle_slice_checked=True)
  RESULT.update(ankle_cal_from=path, ankle_cal_cover=[round(cov_u, 2), round(cov_v, 2)])
  return cal


def _ankle_path(points: list, speed: float, acc: float):
  """Joint-space straight lines through `points` [(pitch, roll) rad], each a trapezoid in speed. t -> (pitch, roll);
  also the total time."""
  segs, t = [], 0.0
  for a, b in zip(points, points[1:]):
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    if d < 1e-9:
      continue
    dur = trapezoid(0.0, 0.0, d, speed, acc)[2]
    segs.append((t, dur, a, b, d))
    t += dur

  def at(tt: float) -> tuple:
    for t0, dur, a, b, d in segs:
      if tt < t0 + dur:
        s = trapezoid(max(0.0, tt - t0), 0.0, d, speed, acc)[0] / d
        return a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s
    return tuple(points[-1])

  return at, t


def cmd_ankle_swing(hi: Motor, lo: Motor, args) -> int:
  """Leg D's ankle on the rig, the knee and hip motors off (the leg hanging): both ankle motors move the foot together
  through the rods. 1. Calibration with the motors limp: the builder circles the foot around its range, then holds the toe-up +
  outer-edge-up corner (ankle_calibrate). 2. He lets go; both motors switch on where the foot hangs, stiffen, and take it
  to level. 3. Pitch sweeps (toe up / down), then roll sweeps, --cycles each, at --speed, inside --span. 4. Back to
  level, soften, off. Aborts: either motor's torque over ANKLE_TQ or straying, faults, heat, silence, and the foot
  (worked out from both motors) further than ANKLE_POSE_ERR from where it should be."""
  deg = math.degrees
  if not (5 <= args.kp <= ANKLE_KP_CAP and 0.05 <= args.speed <= ANKLE_SPEED_CAP and 1 <= args.cycles <= ANKLE_CYCLES_CAP
          and math.radians(4.0) - 1e-9 <= args.margin <= math.radians(15.0) + 1e-9 and args.span in ("small", "full")
          and args.lo_id != hi.dev):
    print(f"refused: kp {args.kp} (5..{ANKLE_KP_CAP:g}), speed {args.speed} rad/s (0.05..{ANKLE_SPEED_CAP}), cycles "
          f"{args.cycles} (1..{ANKLE_CYCLES_CAP}), margin {args.margin} rad (4..15 deg), span {args.span}, lower motor id "
          f"{args.lo_id} (not {hi.dev})")
    return 2
  t_base = time.monotonic()
  rows = Rows()
  stamp, switched_on, finished = None, False, False
  try:
    if args.from_csv:
      print(f"Motors LIMP (powered, not holding). Calibration from the recording {args.from_csv}: no hand calibration.", flush=True)
      cal = ankle_cal_from_csv(hi, lo, args.from_csv)
      stamp = _cal_stamp(args.from_csv)
    else:
      print("Motors LIMP (powered, not holding). Steady the shin with one hand and move the foot with the other.", flush=True)
      cal = ankle_calibrate(hi, lo, rows, t_base)
    sign, off, stops = cal["sign"], cal["off"], cal["stops"]
    m = math.degrees(args.margin)
    if args.span == "full":
      (p_lo, p_hi), r_max = (stops["toe-up"][0] + m, stops["toe-down"][0] - m), min(stops["outer-up"][1], 15.0) - m
      r_rng = (-r_max, r_max)
    else:
      (p_lo, p_hi), r_rng = ANKLE_SPANS["small"]
      p_lo, p_hi = max(p_lo, stops["toe-up"][0] + m), min(p_hi, stops["toe-down"][0] - m)
      r_rng = (max(r_rng[0], -(stops["outer-up"][1] - m)), min(r_rng[1], stops["outer-up"][1] - m))
    if not (p_lo < -2.0 and p_hi > 2.0 and r_rng[0] < -1.0 and r_rng[1] > 1.0):
      raise Abort(f"nothing left to sweep inside the stops less the margin (pitch {p_lo:+.0f}..{p_hi:+.0f}, roll "
                  f"{r_rng[0]:+.0f}..{r_rng[1]:+.0f} deg)")
    RESULT.update(ankle_pitch_band_deg=[round(p_lo, 1), round(p_hi, 1)], ankle_roll_band_deg=[round(r_rng[0], 1), round(r_rng[1], 1)])
    print(f"{'HANDS OFF' if args.from_csv else 'LET GO of'} the foot now: the motors switch on in {ANKLE_LET_GO_S:.0f} s. Then: pitch {p_lo:+.0f}..{p_hi:+.0f} deg, "
          f"roll {r_rng[0]:+.0f}..{r_rng[1]:+.0f} deg, {args.cycles} sweeps each at {deg(args.speed):.0f} deg/s", flush=True)
    time.sleep(ANKLE_LET_GO_S)

    def to_p(th):  # crank turns -> motor positions
      return tuple(off[i] + sign[i] * th[i] for i in range(2))

    def to_th(p):
      return tuple((p[i] - off[i]) / sign[i] for i in range(2))

    set_timeout(hi, args.ticks)
    set_timeout(lo, args.ticks)
    ph, pl = _read_pos(hi), _read_pos(lo)
    switched_on = True
    fb_h, fb_l = hi.enable(), lo.enable()
    if fb_h is None or fb_l is None:
      raise Abort(f"{'M04' if fb_h is None else 'M05'}: no feedback after enable")
    for name, fb, p in (("M04", fb_h, ph), ("M05", fb_l, pl)):
      if p is not None and abs(fb[1] - p) > math.radians(2.0):
        raise Abort(f"{name}: switched on at {deg(fb[1]):+.1f} deg but read {deg(p):+.1f} just before: the two readings disagree")
    try:
      q0 = ankle_fk(*to_th((fb_h[1], fb_l[1])))
    except ValueError:
      raise Abort("where the foot hangs doesn't fit the linkage: not moving") from None
    if not (ANKLE_STOPS_DEG[0][0] - 5 <= deg(q0[0]) <= ANKLE_STOPS_DEG[0][1] + 5 and abs(deg(q0[1])) <= ANKLE_STOPS_DEG[1][1] + 5):
      raise Abort(f"the foot reads pitch {deg(q0[0]):+.0f}, roll {deg(q0[1]):+.0f} deg, outside its stops: not moving")
    print(f"motors on; the foot hangs at pitch {deg(q0[0]):+.1f}, roll {deg(q0[1]):+.1f} deg", flush=True)
    st = {"q": q0, "guess": q0, "err": 0.0, "err_at": None}
    stats: dict = {}

    def check(t, got):
      if got[0] is None or got[1] is None:
        return
      try:
        q = ankle_fk(*to_th((got[0][1], got[1][1])), guess=st["guess"])
      except ValueError:
        raise Abort("the motors' positions no longer fit the linkage (a rod off or slipping?)") from None
      st["guess"] = q
      e = max(abs(q[0] - st["q"][0]), abs(q[1] - st["q"][1]))
      if e > st["err"]:
        st["err"], st["err_at"] = e, (deg(st["q"][0]), deg(st["q"][1]))
      if e > ANKLE_POSE_ERR:
        raise Abort(f"the foot is {deg(e):.1f} deg from where it should be (pitch {deg(q[0]):+.1f} / {deg(st['q'][0]):+.1f}, roll "
                    f"{deg(q[1]):+.1f} / {deg(st['q'][1]):+.1f}): something in the way, or the linkage not as modelled")

    def follow(path, kp_of_t=None):
      """Both motors' commands from a foot path t -> (pitch, roll); velocity feed-forward from the path's slope."""
      h = 0.005

      def traj(i):
        def f(t):
          q = path(t)
          st["q"] = q
          th = ankle_ik(*q)
          a, b = ankle_ik(*path(t + h)), ankle_ik(*path(max(0.0, t - h)))
          v = sign[i] * (a[i] - b[i]) / (h + min(t, h))
          kp = args.kp if kp_of_t is None else kp_of_t(t)
          return to_p(th)[i], v, kp, ANKLE_KD, 0.0
        return f
      return [{"m": hi, "name": "M04", "traj": traj(0), "torque_cap": ANKLE_TQ},
              {"m": lo, "name": "M05", "traj": traj(1), "torque_cap": ANKLE_TQ}]

    # stiffen where it hangs, then to level
    run2(follow(lambda t: q0, lambda t: args.kp * min(1.0, t / 0.8)), 1.0, rows, "stiffen", t_base, stats, check)
    rad = math.radians
    level = (0.0, 0.0)
    pts = [q0, level]
    for _ in range(args.cycles):
      pts += [(rad(p_lo), 0.0), (rad(p_hi), 0.0), level]
    for _ in range(args.cycles):
      pts += [(0.0, rad(r_rng[1])), (0.0, rad(r_rng[0])), level]
    path, dur = _ankle_path(pts, args.speed, ANKLE_ACC)
    print(f"sweeping: {dur:.0f} s", flush=True)
    n0 = len(rows)
    t_sw = time.monotonic()
    run2(follow(path), dur + 0.5, rows, "sweep", t_base, stats, check)
    secs = time.monotonic() - t_sw
    sel = {n: [r for r in rows[n0:] if r[0] == f"sweep:{n}"] for n in ("M04", "M05")}
    run2(follow(lambda t: level, lambda t: args.kp * max(0.0, 1 - t / 0.8)), 1.0, rows, "soften", t_base, stats, check)
    hi.disable()
    lo.disable()
    finished = True
  finally:
    if args.save:
      save(list(rows), args.save)
    # the recording still holds after a clean run, or if nothing switched on; after an abort with the motors on (a crank
    # slipping? something in the way?) it must be recorded again
    if stamp and (finished or not switched_on):
      hi.disable()
      lo.disable()
      try:
        set_timeout(hi, stamp)
        set_timeout(lo, stamp)
        print(f"motors marked {stamp} again: the recording {args.from_csv} still holds while the power stays on", flush=True)
      except Abort as e:
        print(f"(couldn't mark the motors again: {e})", flush=True)
  out = {}
  for n, rs in sel.items():
    out.update({f"{n}_peak_torque": round(max(abs(r[10]) for r in rs), 3),
                f"{n}_worst_err_deg": round(deg(max(abs(r[8] - r[2]) for r in rs)), 2),
                f"{n}_peak_speed": round(max(abs(r[9]) for r in rs), 2), f"temp_{n}": round(max(r[11] for r in rs), 1)})
  ticks = stats.get("ticks", 0)
  out.update(foot_worst_err_deg=round(deg(st["err"]), 2), foot_worst_err_at=[round(x, 1) for x in st["err_at"] or (0, 0)],
             ticks=ticks, missed_M04=stats.get("missed_M04", 0), missed_M05=stats.get("missed_M05", 0),
             loop_hz=round(len(sel["M04"]) / secs, 1) if secs > 0 else None, max_reply_ms=round(stats.get("max_reply_ms", 0.0), 2),
             sweep_s=round(dur, 1), cycles=args.cycles, kp=args.kp, span=args.span)
  RESULT.update(out)
  print(f"result: the foot followed within {deg(st['err']):.1f} deg; M04 torque peak {out['M04_peak_torque']:.2f} N*m, "
        f"M05 {out['M05_peak_torque']:.2f}; loop {out['loop_hz']} Hz, missed replies M04 {out['missed_M04']} / M05 "
        f"{out['missed_M05']} of {ticks}")
  return 0


# --- foot-record: read only, the builder moves the foot however he likes and both ankle motors are recorded -------------------
FOOT_RECORD_S = (10.0, 300.0)


def cmd_foot_record(hi: Motor, lo: Motor, args) -> int:
  """Leg D's ankle, read only (2026-12-07, the builder: "a free style test where I move the foot around myself and you capture
  the readings"). Neither motor is ever switched on (the only write: a mark in canTimeout, see ankle_cal_from_csv):
  both positions are read ~20 times a second for --seconds while the builder
  moves the foot by hand, testing its limits. Afterwards: each motor's range, how much of the linkage's toe up/down and
  side-to-side range was covered, and (if enough was) the stops as _ankle_fit sees them, for information only."""
  deg = math.degrees
  if not (FOOT_RECORD_S[0] <= args.seconds <= FOOT_RECORD_S[1] and args.lo_id != hi.dev):
    print(f"refused: seconds {args.seconds} ({FOOT_RECORD_S[0]:g}..{FOOT_RECORD_S[1]:g}), lower motor id {args.lo_id} (not {hi.dev})")
    return 2
  if args.save:  # the mark that tells a later ankle swing the power has stayed on since (ankle_cal_from_csv)
    for m in (hi, lo):
      set_timeout(m, _cal_stamp(args.save))
  t_base = time.monotonic()
  rows = Rows()
  sg = ANKLE_SIGN
  u_span, v_span = _ankle_spans()
  pts = []
  try:
    print(f"READ ONLY: the ankle motors stay off (limp) the whole time. Move the foot however you like for "
          f"{args.seconds:.0f} s: every stop, corners, circles. Starting now.", flush=True)
    last_say, missed = -10.0, 0
    umin = vmin = 1e9
    umax = vmax = -1e9
    while True:
      now = time.monotonic()
      t = now - t_base
      if t >= args.seconds:
        break
      ph, pl = _read_pos(hi), _read_pos(lo)
      if ph is None or pl is None:
        missed += 1
        if missed > 20:
          raise Abort(f"{'M04 (--id)' if ph is None else 'M05 (--lo-id)'} stopped answering position reads")
        continue
      rows.append(("free:M04", t, ph, 0.0, 0.0, 0.0, 0.0, t, ph, 0.0, 0.0, 0.0))
      rows.append(("free:M05", t, pl, 0.0, 0.0, 0.0, 0.0, t, pl, 0.0, 0.0, 0.0))
      c = (ph / sg[0], pl / sg[1])
      pts.append((round(c[0], 4), round(c[1], 4)))
      u, v = _ankle_modes(c)
      umin, umax, vmin, vmax = min(umin, u), max(umax, u), min(vmin, v), max(vmax, v)
      if t - last_say >= 3.0:
        print(f"  {t:3.0f} s: M04 {deg(ph):+6.1f}, M05 {deg(pl):+6.1f} deg; seen toe up/down {(umax - umin) / u_span:.0%}, "
              f"side to side {(vmax - vmin) / v_span:.0%} of the range", flush=True)
        last_say = t
      time.sleep(max(0.0, 0.05 - (time.monotonic() - now)))
  finally:
    if args.save:
      save(list(rows), args.save)
  if not pts:
    raise Abort("no readings")
  m4 = [r[8] for r in rows if r[0] == "free:M04"]
  m5 = [r[8] for r in rows if r[0] == "free:M05"]
  cov_u, cov_v = (umax - umin) / u_span, (vmax - vmin) / v_span
  RESULT.update(seconds=round(args.seconds, 1), samples=len(pts), missed=missed,
                M04_range_deg=[round(deg(min(m4)), 1), round(deg(max(m4)), 1)],
                M05_range_deg=[round(deg(min(m5)), 1), round(deg(max(m5)), 1)],
                cover_pitch=round(cov_u, 2), cover_roll=round(cov_v, 2))
  print(f"recorded {len(pts)} readings in {args.seconds:.0f} s: M04 {deg(min(m4)):+.1f} .. {deg(max(m4)):+.1f} deg "
        f"({deg(max(m4) - min(m4)):.0f} apart), M05 {deg(min(m5)):+.1f} .. {deg(max(m5)):+.1f} ({deg(max(m5) - min(m5)):.0f} apart); "
        f"covered toe up/down {cov_u:.0%}, side to side {cov_v:.0%} of the linkage's range", flush=True)
  n = len(pts)
  mu = (sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n)
  together = sum((p[0] - mu[0]) * (p[1] - mu[1]) for p in pts) > 0
  RESULT["motors_together"] = together
  if cov_u >= 0.5 and cov_v >= 0.5 and together:
    try:
      b, q, cand, rms = _ankle_fit(pts, [])
      ok = [x for x in q if x is not None]
      tu, td = min(x[0] for x in ok), max(x[0] for x in ok)
      okw = [x for x in ok if math.radians(ANKLE_ROLL_WINDOW[0]) <= x[0] <= math.radians(ANKLE_ROLL_WINDOW[1])] or ok
      ru, rd = max(x[1] for x in okw), min(x[1] for x in okw)
      off = (sg[0] * b[0], sg[1] * b[1])
      th0 = ankle_ik(0.0, 0.0)
      level = (sg[0] * th0[0] + off[0], sg[1] * th0[1] + off[1])
      RESULT.update(free_stops_deg={"toe-up": round(deg(tu), 1), "toe-down": round(deg(td), 1), "inner-up": round(deg(rd), 1),
                                    "outer-up": round(deg(ru), 1)}, free_level_deg=[round(deg(level[0]), 1), round(deg(level[1]), 1)],
                    free_fit_rms_deg=round(rms, 2))
      print(f"if the toe-up stop is the CAD's -35 and both side stops were reached: toe down went to {deg(td):+.1f} deg "
            f"(CAD stop +20), roll {deg(rd):+.1f} .. {deg(ru):+.1f} (CAD -15 .. +15: {deg(ru - rd):.1f} apart); level would "
            f"read M04 {deg(level[0]):+.1f}, M05 {deg(level[1]):+.1f} deg; fit {rms:.2f} deg", flush=True)
    except (ValueError, ZeroDivisionError) as e:
      print(f"(no stops fitted: {e})", flush=True)
  elif not together:
    print("the two motors mostly turned against each other: not the directions of runs 167 / 172 (no stops fitted)", flush=True)
  else:
    print("not enough of the range covered to fit the stops (both need 50%)", flush=True)
  return 0


# --- leg-walk4: leg D with all four motors (2026-12-07): hip + knee as leg-walk, the ankle following the sim's stride ---
ANKLE_LEVEL = (0.0, 0.0)  # the foot square to the shin
ANKLE_MOVE_SPEED = 0.15  # rad/s of the foot for leg-walk4's own ankle moves (ankle-swing's default speed)
WALK4_RATES = (50.0, 250.0)  # Hz the four-motor loop may run at. Up to 100 on the serial AT adapter (two pairs of replies
#   take ~10 ms); on the candleLight adapter (--can) all four go at once and the bus test (run 202, 2026-12-09) had no late
#   reply at 200 and a few at 333 (the walk waits 80% of a tick: 4 ms at 200, 3.2 at 250; replies take up to ~3 ms with
#   four motors, ~3.7 with six). 200 is the working rate (2/3 of the proven ~333).
WALK4_PAIRS_MAX = 100.0  # Hz: in pairs the second pair waits for the first's replies (~2 ms each): late above this (run 202)
WALK4_CAN_RATE = 200.0  # Hz: the default on the candleLight adapter (else 50, in pairs)


class LegDAnkle:
  """Leg D's two ankle motors riding in LegD's loop (leg-walk4): M04 ('hi', the calf motor, long rod) and M05 ('lo').
  Calibrated by hand first (ankle_calibrate, every motor off). Once on, each tick both follow `path(t)` (the foot's
  pitch, roll relative to the shin, rad; t from the start of that loop) or hold `hold`; check() works the foot out from
  both motors and stops everything if it is more than ANKLE_POSE_ERR from where it was sent (as ankle-swing does), and
  run2 holds each motor's torque under ANKLE_TQ."""

  def __init__(self, hi: "Motor", lo: "Motor", kp: float):
    self.hi, self.lo, self.kp = hi, lo, kp
    self.sign = self.offset = self.stops = None
    self.on, self.hold, self.path = False, ANKLE_LEVEL, None
    self.q_cmd, self.guess = None, ANKLE_LEVEL
    self.err, self.err_at = 0.0, None

  # the stride (the sim's, relative to the shin)
  def stride(self, period: float):
    return _fourier(WALK_D["ankle_pitch"], period), _fourier(WALK_D["ankle_roll"], period)

  def _curve(self, n: int = 1000) -> list:
    fp, fr = self.stride(1.0)
    return [(fp(i / n)[0], fr(i / n)[0]) for i in range(n + 1)]

  def band(self) -> tuple:
    c = self._curve()
    return (min(q[0] for q in c), max(q[0] for q in c)), (min(q[1] for q in c), max(q[1] for q in c))

  def start(self) -> tuple:
    fp, fr = self.stride(1.0)
    return fp(0.0)[0], fr(0.0)[0]

  def peak(self) -> float:
    """The cranks' fastest turn in the stride at the sim's full speed (rad/s)."""
    c = self._curve()
    th = [ankle_ik(*q) for q in c]
    return max(max(abs(b[k] - a[k]) for k in range(2)) for a, b in zip(th, th[1:])) * (len(c) - 1) / WALK_D["period"]

  # motors
  def to_p(self, th):
    return tuple(self.offset[i] + self.sign[i] * th[i] for i in range(2))

  def to_th(self, p):
    return tuple((p[i] - self.offset[i]) / self.sign[i] for i in range(2))

  def calibrate(self, rows: list, t_base: float, margin: float, from_csv: str | None = None) -> None:
    """ankle-swing's hand calibration (the foot circled, motors limp), or from a foot-record recording (from_csv:
    ankle_cal_from_csv, only while the power has stayed on); then the stride must fit inside the measured stops less
    margin."""
    if from_csv:
      cal = ankle_cal_from_csv(self.hi, self.lo, from_csv)
      self.stamp = _cal_stamp(from_csv)
    else:
      cal = ankle_calibrate(self.hi, self.lo, rows, t_base)
    self.sign, self.offset, self.stops = cal["sign"], cal["off"], cal["stops"]
    m = math.degrees(margin)
    p_lo, p_hi = self.stops["toe-up"][0] + m, self.stops["toe-down"][0] - m
    r_max = min(self.stops["outer-up"][1], 15.0) - m
    (p0, p1), (r0, r1) = ((math.degrees(a), math.degrees(b)) for a, b in self.band())
    if p0 < p_lo or p1 > p_hi or r0 < -r_max or r1 > r_max:
      raise Abort(f"the ankle stride (pitch {p0:+.0f}..{p1:+.0f}, roll {r0:+.0f}..{r1:+.0f} deg) doesn't fit inside the "
                  f"measured stops less {m:.0f} deg (pitch {p_lo:+.0f}..{p_hi:+.0f}, roll +-{r_max:.0f}); nothing moved")

  def switched_on(self, fb_h, fb_l) -> tuple:
    """Both just switched on (_enable_fed; no spring yet: LegD's first loop ramps it in), their first replies. Returns
    where the foot hangs (pitch, roll)."""
    deg = math.degrees
    if fb_h is None or fb_l is None:
      raise Abort(f"{'M04' if fb_h is None else 'M05'}: no feedback after enable")
    try:
      q0 = ankle_fk(*self.to_th((fb_h[1], fb_l[1])))
    except ValueError:
      raise Abort("M04/M05: where the foot hangs doesn't fit the linkage; not moving") from None
    if not (ANKLE_STOPS_DEG[0][0] - 5 <= deg(q0[0]) <= ANKLE_STOPS_DEG[0][1] + 5 and abs(deg(q0[1])) <= ANKLE_STOPS_DEG[1][1] + 5):
      raise Abort(f"M04/M05: the foot reads pitch {deg(q0[0]):+.0f}, roll {deg(q0[1]):+.0f} deg, outside its stops; not moving")
    self.hold, self.guess, self.q_cmd, self.on = tuple(q0), tuple(q0), tuple(q0), True
    RESULT.update(foot_hung_deg=[round(deg(q0[0]), 1), round(deg(q0[1]), 1)])
    return tuple(q0)

  def off(self) -> None:
    self.on = False
    for m in (self.hi, self.lo):
      if m.enabled:
        m.disable()

  def legs(self, gain=None, speed_cap: float = CAP_SPEED) -> list:
    """The two run2 legs: along self.path (or holding self.hold), velocity feed-forward from the path's slope;
    speed_cap: the walk's (the ladder lets the cranks go as fast as the hip and knee may)."""
    path = self.path or (lambda t, q=self.hold: q)
    h = 0.005

    def traj(i):
      def f(t):
        q = path(t)
        if i == 0:
          self.q_cmd = q
        th = ankle_ik(*q)
        a, b = ankle_ik(*path(t + h)), ankle_ik(*path(max(0.0, t - h)))
        v = self.sign[i] * (a[i] - b[i]) / (h + min(t, h))
        k = gain(t) if gain is not None else 1.0
        return self.to_p(th)[i], v, self.kp * k, ANKLE_KD * k, 0.0
      return f
    return [{"m": self.hi, "name": "M04", "traj": traj(0), "torque_cap": ANKLE_TQ, "speed_cap": speed_cap},
            {"m": self.lo, "name": "M05", "traj": traj(1), "torque_cap": ANKLE_TQ, "speed_cap": speed_cap}]

  def check(self, g_hi, g_lo) -> None:
    if g_hi is None or g_lo is None or self.q_cmd is None:
      return
    try:
      q = ankle_fk(*self.to_th((g_hi[1], g_lo[1])), guess=self.guess)
    except ValueError:
      raise Abort("the ankle motors' positions no longer fit the linkage (a rod off or slipping?)") from None
    self.guess = q
    e = max(abs(q[0] - self.q_cmd[0]), abs(q[1] - self.q_cmd[1]))
    if e > self.err:
      self.err, self.err_at = e, tuple(self.q_cmd)
    if e > ANKLE_POSE_ERR:
      deg = math.degrees
      raise Abort(f"the foot is {deg(e):.1f} deg from where it should be (pitch {deg(q[0]):+.1f} / {deg(self.q_cmd[0]):+.1f}, "
                  f"roll {deg(q[1]):+.1f} / {deg(self.q_cmd[1]):+.1f}): something in the way, or the linkage not as modelled")


def _enable_fed(motors: list) -> list:
  """Switch the motors on one after another, the first first. Each enable waits 50 ms for its reply, so four in a row
  would leave the first one silent past its canTimeout (4000 = 0.2 s: it switches itself off again; the sim caught
  this, 2026-12-07): after each, every motor already on is sent a limp command (no spring, no damping, no torque: what
  enable left it at), in BUS["group"]s. Returns each motor's reply to its enable; stops at the first that doesn't answer."""
  out: list = []
  for m in motors:
    fb = m.enable()
    out.append(fb)
    if fb is None:
      break
    exchange(motors[:len(out)], [(f[1], 0.0, 0.0, 0.0, 0.0) for f in out], time.monotonic())
  return out


def cmd_leg_walk4(hip: Motor, knee: Motor, hi: Motor, lo: Motor, args) -> int:
  """Leg D on the rig with all four motors: hip (M02, --id), knee (M03, --knee-id), the calf ankle motor (M04, --hi-id)
  and the lower one (M05, --lo-id). Every motor off: the ankle's calibration, by hand (ankle-swing's: circle, end on
  the corner) or --from-csv a foot-record recording (ankle_cal_from_csv); he lets go;
  then leg-walk's sequence with the foot held level by both ankle motors (knee stop and the shin + foot weighed, hip stop
  and the whole leg weighed), the foot to the stride's first pose and --cycles strides with all four following the leg D
  sim's walk (the ankle relative to the shin), the foot back to level, the leg set down, all four off. On the serial
  adapter sent in pairs (hip + knee, then M04 + M05: --send pairs) at 50 Hz; on the candleLight adapter (--can) all four at
  once (--send together) at 200 Hz (run 202's bus test); --rate sets it."""
  ids = [hip.dev, knee.dev, hi.dev, lo.dev]
  on_can = bool(getattr(args, "can", None)) or hasattr(hip.bus, "health")  # the candleLight adapter (SocketCAN)
  if getattr(args, "send", None) is None:
    args.send = "together" if on_can else "pairs"
  if getattr(args, "rate", None) is None:
    args.rate = WALK4_CAN_RATE if on_can else 50.0
  top = WALK4_PAIRS_MAX if args.send == "pairs" or not on_can else WALK4_RATES[1]
  if not (len(set(ids)) == 4 and WALK4_RATES[0] <= args.rate <= top and args.send in ("pairs", "together")
          and 5 <= args.ankle_kp <= ANKLE_KP_CAP):
    print(f"refused: ids {ids} (four different), rate {args.rate} ({WALK4_RATES[0]:g}..{top:g} Hz "
          f"{'in pairs or on the serial adapter' if top == WALK4_PAIRS_MAX else 'all at once on the candleLight adapter'}), "
          f"send {args.send} (pairs, together), ankle kp {args.ankle_kp} (5..{ANKLE_KP_CAP:g})")
    return 2
  saved = dict(BUS)
  BUS.update(rate=float(args.rate), group=2 if args.send == "pairs" else 0)
  try:
    args.span = "walk"  # the sim's own angles (the ankle stride can't be stretched to "full"); --ladder: faster and
    args.ladder = getattr(args, "ladder", "") or ""  # faster, the foot's stride timed to each speed (2026-12-07)
    return cmd_leg_walk(hip, knee, args, ankle=LegDAnkle(hi, lo, args.ankle_kp))
  finally:
    BUS.clear()
    BUS.update(saved)


# --- leg-walk6: leg D on the new hip, all six motors (2026-12-12) ---------------------------------------------------
# The hip H1-H12 in the vice by H12's arm: yaw M01 on top, roll M06, pitch M02; below it leg-walk4's leg (M03 knee,
# M04 + M05 the ankle). Every joint follows the leg D sim's stride, the hip's roll and yaw included (WALK_D hip_roll /
# hip_yaw). No straight stop near where the leg hangs any more (the pitch stops are 40 deg back and 80 forward), so:
# the pitch's zero is where the thigh hangs (its weight model, G1), the roll's where the leg hangs sideways (weighed
# +-12 deg), the yaw's HIP6_YAW_IN out from its in stop (the CAD; hip-feel run 228 measured the range 71.3 of 72). The
# motor directions are the measured ones (hip-record runs 221 / 222 / 224 by hand, hip-feel 228-230 powered: HIP_FEEL).
WALK6_RATES = (100.0, 200.0)  # Hz, all six in one write. Bus test run 231 (2026-12-12): no late reply at 200 or 250,
#                               10-64% late at 333; in pairs (leg-walk4's serial way) the 2nd and 3rd pair lost nearly
#                               everything past 100. Under 100 the roll's weighing has too few samples (_fit_sin)
WALK6_CAN_RATE = 167.0  # Hz: the default, 2/3 of the fastest clean rate (250)
HIP6_YAW_IN = 30.0  # deg: the yaw's in stop from the toe straight ahead (CAD hip.py; HIP_FEEL["yaw"]["stops"])
HIP6_YAW_REACH = math.radians(72.0 + 15.0)  # the in stop must come within this (the toe may start anywhere, even out)
HIP6_PITCH_CAL = math.radians(50.0)  # the leg lifted this far forward from hanging and back to weigh it
HIP6_ROLL_CAL = math.radians(12.0)  # the leg pushed this far out, in and back to weigh the roll (in stop: 24 from
#                                     hanging, run 229)
HIP6_ROLL_SKIP = (0.4, 0.6)  # s of each roll creep left out of its fit: the start (the spring winding up), the end (the
#                              0.5 s held at the end); GRAV_FIT_SKIP's 1 s would leave almost nothing of a 12 deg creep
HIP6_PITCH_AMP = (4.0, 8.5)  # N*m to hold the leg out level, shin straight (hip-feel run 230: 6.08)
HIP6_ROLL_AMP = (4.0, 10.0)  # N*m to hold the leg out level sideways (run 229: 7.42)
HIP6_HANG_TOL = math.radians(10.0)  # where a weight model says the leg hangs vs where it rested when switched on
HIP6_KP = {"roll": 40.0, "yaw": 30.0}  # holding and walking (creeping: LEGD_KP)
HIP6_KD = {"roll": 2.5, "yaw": 0.8}  # HIP_FEEL's
# walking (2026-12-13): raised from 2.5 for a "~2 Hz sideways sway" in run 245 that turned out to be an analysis mistake
# (strides lined up by clock time across the walk's speed-up and slow-down); lined up by the walk's own clock, the part of
# each joint's error that doesn't repeat stride to stride stays ~0.03-0.07 deg / ~0.13 N*m at every speed (runs 251,
# 253). No measurable effect either way (runs 251, 253); kept.
HIP6_WALK_KD = {"roll": 4.0, "yaw": 0.8}
HIP6_TQ = {"roll": 1.5, "yaw": 2.0}  # N*m beyond the weight (and the walk's acceleration + friction), once known
HIP6_ABS = {"roll": 7.5, "yaw": 2.0}  # N*m never (HIP_FEEL's caps); also the cap before the weight is known
HIP6_J = {"roll": 0.17, "yaw": 0.05}  # kg m^2 with the rotor: the walk's inertia feed-forward (the sim's HipRig)
HIP6_PATH_ERR = math.radians(5.0)  # the roll or yaw this far from where it was sent (not while it creeps): abort
# hanging free when switched on (run 233, 2026-12-12: the leg was held up ~65 deg forward when the motors came on, the
# support went away 1-4 s later and the hip took 3.05 N*m having sagged 4.5 deg; the walk took that pose for where the
# leg hangs, so the knee hung 47 deg bent and its 45 deg search for the straight stop ran out): before anything moves,
# the hip may hold no more than this, nor have sagged this far from where it was switched on
HIP6_HANG_TQ = 1.0
HIP6_HANG_SAG = math.radians(3.0)
# lowering a leg whose weight isn't known (an abort before it's weighed; run 233: a pendulum guessed from where it was
# switched on found nothing to go on, the park then failed and the leg dropped ~60 deg at 5.7 rad/s): the hip and knee
# stop holding a place (kp 0) and hold the torque they held, fading to nothing over LEGD_BRAKE_S with damping, so the leg
# sinks as its weight outgrows what's left and settles where it hangs; the fade waits while the leg moves faster than
# LEGD_BRAKE_SPEED. kd: the hip about critical for the leg on its own weight (6 N*m level, J ~0.2: 2 sqrt(6 x 0.2) = 2.2)
LEGD_BRAKE_S = 8.0
LEGD_BRAKE_KD = {"hip": 3.0, "knee": 0.8, "roll": 3.0}  # roll: ~critical for the leg sideways (7.4 N*m, J 0.17: 2.2)
LEGD_BRAKE_SPEED = 0.5  # rad/s
# leg-walk6's speed ladder (2026-12-12, after run 238 walked at 8x slower within 1.1 deg): each speed's numbers, and
# the next speed's guessed from how they grew, against 2/3 of each abort (the builder's rule: ~2/3 of proven capacity).
# Torque beyond the model: the hip pitch and knee 1.0 (they abort at KNEE_SWING_TQ 1.5), the roll 1.0 (HIP6_TQ 1.5), the
# yaw 1.3 (2.0); off their path: the roll and yaw 3.5 deg (HIP6_PATH_ERR 5), the hip and knee LADDER_ERR; peaks as
# leg-walk4's; the foot as leg-walk4's. Growth past the first speed x the CUBE of the speed-up: run 240 (2026-12-13) went
# 3x -> 2x -> 1.5x with the hip at 0.46 -> 0.84 -> ~1.45 N*m (99% of ticks); the square guessed 1.18 for 1.5x, under the
# old 1.2 limit, and the hip tripped its 1.5 abort there at the stride's turnaround; the cube guesses 1.44
LADDER6_PATH_ERR = math.radians(3.5)
LADDER6_LINK_TQ = 1.0
LADDER6_GROWTH = 3.0
LADDER6_TQ = {"roll": 1.0, "yaw": 1.3}
# The ladder learns and allows (the builder, 2026-12-13, "try both"). Run 240's log against the tool's own terms: the hip
# needed ~0.75 of its inertia push, ~0.9 of the knee's cross-pull, ~1.25 of its friction push (the model ~right, but at
# 1.5x the speed terms reach 3.3 / 2.1 N*m, so 25% is ~1 N*m at the stride's turnaround). A: after each speed whose
# inertia push peaks over LADDER6_FIT_MIN, the hip's and knee's three factors are fitted (all such speeds so far, a little
# ridge toward 1) and used from the next speed on, within LADDER6_SCALE. B: each joint's 1.5 N*m (roll 1.5, yaw 2.0)
# check also allows WALK_DYN_TOL of its speed terms (inertia + cross-pull), averaged over the same 30 ms; the ladder then
# judges each joint by the share of that limit it used (2/3 at most, the next speed's guessed with the speed-up to the
# 2.5: run 240 replayed went 0.40 -> 0.60 from 2x to 1.5x, the square guessing 0.57). Replayed on run 240's log (factors
# fitted on 3x + 2x only): the hip at 1.5x used 62% of its limit at worst, 54% in 99% of ticks (it tripped at 100%).
WALK_DYN_TOL = 0.3
# A off (2026-12-13, run 245): on the bench it pinned the hip's inertia factor at its 0.5 floor from 4x (run 240's log
# says ~0.78) and the hip tracked worse at 2x (1.6 deg vs 0.9); its per-tick records also slowed the Pi 3B's loop (142 Hz
# at 2x vs ~167). Back on once a fit of runs 240 + 245 gives the bench's ~0.75-0.8 offline.
WALK6_LEARN = False
LADDER6_SHARE = 2.0 / 3.0
LADDER6_SHARE_GROWTH = 2.5
LADDER6_FIT_MIN = 0.5  # N*m
LADDER6_SCALE = ((0.5, 1.2), (0.5, 1.2), (0.5, 2.0))  # inertia, cross-pull, friction
LADDER6_RIDGE = 1.0


def _walk6_learn(ne: list, ticks: list, sc: list) -> list:
  """Add one speed's ticks (beyond the model as sent, then its inertia push, cross-pull, friction push as the model has
  them, unscaled) to the normal equations ne ([A 4x4, b 4]) for: beyond the unscaled model = c . (the three, 1); sc: the
  factors that speed ran with. Returns the new factors (1 + c, within LADDER6_SCALE)."""
  A, b = ne
  for e, ja, cp, fr in ticks:
    e0 = e + (sc[0] - 1.0) * ja + (sc[1] - 1.0) * cp + (sc[2] - 1.0) * fr
    x = (ja, cp, fr, 1.0)
    for i in range(4):
      b[i] += x[i] * e0
      for j in range(4):
        A[i][j] += x[i] * x[j]
  M = [[A[i][j] + (LADDER6_RIDGE if i == j and i < 3 else 0.0) for j in range(4)] for i in range(4)]
  c = _solve(M, list(b))
  return [min(hi, max(lo, 1.0 + c[i])) for i, (lo, hi) in enumerate(LADDER6_SCALE)]


# Stride learning (2026-12-13, the builder: "sounds good"). The torque the model misses repeats the same way every stride
# and grows with speed: runs 251 / 253, lined up by the walk's own clock (full-speed strides only), the repeating part's
# RMS went 0.10 -> 0.28 N*m (hip) and 0.09 -> 0.31 (roll) from 8x to 2x slower, while the part that changes stride to
# stride stayed ~0.13 (noise, friction) at every speed. So after each speed of the ladder: per 1/STRIDE_BINS of the stride,
# the torque the model missed there (what the spring + damper added, torque - sent, plus J x the lag's acceleration, over
# the full-speed strides; plus what was already being added) is fitted over all the speeds so far as c + d * u, u = (1 /
# times slower)^2: c the same at every speed (a cable, a weight error), d growing with speed^2 (an inertia error). The
# next speed sends c + d * u on top (u from the walk's own speed each tick, so the speed-up and slow-down get less) and
# its checks expect it. Not A (fitting the model's own terms, run 245: it misfit); nothing assumed about the shape.
STRIDE_LEARN = True
STRIDE_BINS = 50
STRIDE_RIDGE = 0.05  # per bin, on d: speeds too alike to tell c from d (8x + 6x alone) leave d ~0
STRIDE_CAP = {"hip": 1.0, "knee": 0.8, "roll": 1.0, "yaw": 0.6}  # N*m: the most it adds (runs 251 / 253 needed <~0.6)
STRIDE_JOINTS = ("hip", "knee", "roll", "yaw")
LADDER6_NAME = {"hip": "hip pitch", "knee": "knee", "roll": "roll", "yaw": "yaw"}


def _stride_bins(rws: list, name: str, t0: float, total: float, ramp_s: float, Tr: float, bins: int = STRIDE_BINS):
  """One speed's full-speed ticks of one joint (rows tagged walk:<name>, t0: when that run2 started, from t_base), per
  1/bins of the stride: (count, mean torque - sent, mean target - position), the stride clock as the walk's (_warp)."""
  cnt, fb, er = [0] * bins, [0.0] * bins, [0.0] * bins
  tag, lead, dur = f"walk:{name}", _lead(), total + ramp_s
  for r in rws:
    if r[0] != tag:
      continue
    tt = r[1] - t0 + lead
    if not ramp_s <= tt <= dur - ramp_s:
      continue
    b = int(((tt - ramp_s / 2) % Tr) / Tr * bins) % bins
    cnt[b] += 1
    fb[b] += r[10] - r[6]
    er[b] += r[2] - r[8]
  return cnt, [f / c if c else 0.0 for f, c in zip(fb, cnt)], [e / c if c else 0.0 for e, c in zip(er, cnt)]


def _stride_missed(cnt: list, fb: list, er: list, J: float, Tr: float, sent: list) -> list:
  """Per bin, the torque the model missed: torque - sent (the spring + damper's work), plus J x the tracking error's
  acceleration (what the lag itself took; the error smoothed over 3 bins first), plus what the learning already sent."""
  B = len(cnt)
  dt = Tr / B
  sm = [(er[(b - 1) % B] + er[b] + er[(b + 1) % B]) / 3 for b in range(B)]
  return [fb[b] + J * (sm[(b + 1) % B] - 2 * sm[b] + sm[(b - 1) % B]) / (dt * dt) + sent[b] if cnt[b] else None
          for b in range(B)]


class StrideTable:
  """One joint's learned stride: per bin c, d (sent: c + d * u), fitted over every speed so far (normal equations per
  bin, STRIDE_RIDGE on d), smoothed over 3 bins, the next speed's total within STRIDE_CAP."""

  def __init__(self, name: str, bins: int = STRIDE_BINS):
    self.name, self.B = name, bins
    self.A = [[0.0, 0.0, 0.0, 0.0, 0.0] for _ in range(bins)]  # sum w, w u, w u^2, w m, w m u
    self.c, self.d = [0.0] * bins, [0.0] * bins

  def at_bins(self, u: float) -> list:
    return [self.c[b] + self.d[b] * u for b in range(self.B)]

  def add(self, cnt: list, missed: list, u: float) -> None:
    for b in range(self.B):
      if missed[b] is None:
        continue
      w, m = cnt[b], missed[b]
      a = self.A[b]
      a[0] += w
      a[1] += w * u
      a[2] += w * u * u
      a[3] += w * m
      a[4] += w * m * u

  def fit(self, u_next: float) -> None:
    c, d = [0.0] * self.B, [0.0] * self.B
    for b, (s0, s1, s2, sm, smu) in enumerate(self.A):
      det = s0 * (s2 + STRIDE_RIDGE) - s1 * s1
      if s0 > 0 and det > 0:
        c[b] = (sm * (s2 + STRIDE_RIDGE) - s1 * smu) / det
        d[b] = (s0 * smu - s1 * sm) / det
    B, cap = self.B, STRIDE_CAP[self.name]
    self.c = [(c[(b - 1) % B] + c[b] + c[(b + 1) % B]) / 3 for b in range(B)]
    self.d = [(d[(b - 1) % B] + d[b] + d[(b + 1) % B]) / 3 for b in range(B)]
    for b in range(B):  # the next speed's total within the cap (c first, d takes what's left)
      self.c[b] = min(cap, max(-cap, self.c[b]))
      tot = self.c[b] + self.d[b] * u_next
      if abs(tot) > cap and u_next > 0:
        self.d[b] = (math.copysign(cap, tot) - self.c[b]) / u_next

  def value(self, phase: float, u: float) -> float:
    """At this phase of the stride (0..1) and speed u: linear between bin centres, within the cap."""
    f = phase * self.B - 0.5
    i = math.floor(f)
    k = f - i
    i0, i1 = i % self.B, (i + 1) % self.B
    v = (self.c[i0] + self.d[i0] * u) * (1 - k) + (self.c[i1] + self.d[i1] * u) * k
    cap = STRIDE_CAP[self.name]
    return min(cap, max(-cap, v))
LADDER6_PEAK_MARGIN = {"roll": 1.5, "yaw": 0.7}


def _walk6_rungs(ladder: str, peak: float) -> list:
  """The ladder's speeds (times slower), each no faster than WALK_LADDER_SPEED_CAP allows nor ladder_fastest(); repeats
  dropped. Raises ValueError on a bad list."""
  xs = [float(x) for x in ladder.split(",") if x.strip()]
  if not xs or not all(1.0 <= x <= WALK_SLOW_CAP for x in xs) or any(b > a for a, b in zip(xs, xs[1:])):
    raise ValueError(ladder)
  fastest = ladder_fastest()
  if any(x < fastest for x in xs):
    print(f"(left out: {', '.join(f'{x:g}' for x in xs if x < fastest)} x slower; at {BUS['rate']:g} Hz the ladder goes no "
          f"faster than {fastest:g} x slower)", flush=True)
  rungs = []
  for x in xs:
    x = round(max(x, peak / WALK_LADDER_SPEED_CAP, fastest), 2)
    if not rungs or x < rungs[-1] - 1e-9:
      rungs.append(x)
  return rungs


def _walk6_climb(results: list, rungs: list) -> list:
  """Why the ladder shouldn't go faster after the last speed in results: what it measured there, and what the next
  speed would come to (each number's growth past the first speed, x the speed-up to the LADDER6_GROWTH)."""
  i, r, f0 = len(results) - 1, results[-1], results[0]
  more = i < len(rungs) - 1
  k2 = (rungs[i] / rungs[i + 1]) ** LADDER6_GROWTH if more else 1.0
  grow = lambda key: f0.get(key, 0.0) + max(0.0, r.get(key, 0.0) - f0.get(key, 0.0)) * k2  # noqa: E731
  deg = math.degrees
  checks = []  # (why, key, limit[, growth]): its share of the speed-aware torque check when the walk measured one (B)
  for n in ("hip", "knee", "roll", "yaw"):
    if f"{n}_share_p99" in r:
      checks.append((f"the {n} using {{:.0%}} of its torque check (99% of ticks; it aborts at 100%)", f"{n}_share_p99",
                     LADDER6_SHARE, LADDER6_SHARE_GROWTH))
    elif n in ("hip", "knee"):
      checks.append((f"the {n} {{:.2f}} N*m beyond weight + acceleration (99% of ticks; aborts at {KNEE_SWING_TQ:g})",
                     f"{n}_p99_torque", LADDER6_LINK_TQ))
    else:
      checks.append((f"the {n} {{:.2f}} N*m beyond its weight + acceleration (99% of ticks; aborts at {HIP6_TQ[n]:g})",
                     f"{n}_p99_torque", LADDER6_TQ[n]))
  for n in ("hip", "knee"):
    checks += [(f"the {n} {{:.1f}} deg off its path", f"{n}_worst_err_deg", deg(LADDER_ERR)),
               (f"the {n} peaking {{:.1f}} N*m (aborts at {LEGD_ABS[n]:g})", f"{n}_peak_torque",
                LEGD_ABS[n] - LADDER_PEAK_MARGIN[n])]
  for n in ("roll", "yaw"):
    checks += [(f"the {n} {{:.1f}} deg off its path (aborts at {deg(HIP6_PATH_ERR):.0f})", f"{n}_worst_err_deg",
                deg(LADDER6_PATH_ERR)),
               (f"the {n} peaking {{:.1f}} N*m (aborts at {HIP6_ABS[n]:g})", f"{n}_peak_torque",
                HIP6_ABS[n] - LADDER6_PEAK_MARGIN[n])]
  checks += [("the foot {:.1f} deg off its path (aborts at 5)", "foot_worst_err_deg", deg(LADDER_FOOT_ERR))]
  checks += [(f"ankle motor {n} peaking {{:.2f}} N*m (aborts at {ANKLE_TQ:g})", f"{n}_peak_torque", LADDER_ANKLE_TQ)
             for n in ("M04", "M05")]
  why = []
  nxt = {}
  for text, key, limit, *growth in checks:
    if key not in r:
      continue
    if r[key] > limit:
      why.append(text.format(r[key]))
    elif more:
      g = grow(key) if not growth else f0.get(key, 0.0) + max(0.0, r[key] - f0.get(key, 0.0)) * (rungs[i] / rungs[i + 1]) ** growth[0]
      n_ = key.split("_")[0]
      if key.endswith("_peak_torque") and f"{n_}_speed_ff_peak" in r:  # the peak grows at least as the speed push it
        g = max(g, r[key] + r[f"{n_}_speed_ff_peak"] * ((rungs[i] / rungs[i + 1]) ** 2 - 1.0))  # plans (x speed^2)
      nxt[key] = round(g, 2)
      if g > limit:
        why.append("the next speed would have " + text.format(g))
  if r.get("late_pct", 0.0) > 100 * LADDER_LATE:
    why.append(f"{r['late_pct']:.0f}% of replies late")
  r["next"] = nxt
  return why


class LegDHip:
  """The new hip's roll (M06) and yaw (M01) riding in LegD's loop (leg-walk6), after the ankle motors. Once on, each
  holds `hold[n]` (a motor position) or follows `path[n](t) -> (position, speed, torque)` (LegD.creep / move set it,
  the walk its stride). Weight: the roll's model G once weighed (motor coordinates, a Gravity), before that what it
  carried when the last creep began; the yaw carries none (once its stop is found, yaw_known). check() stops everything
  if either strays HIP6_PATH_ERR from where it was sent (not the one creeping: meeting its stop is what the creep is for).
  The roll's weight is taken as fixed: the leg's pose in the walk changes it ~10%, under 0.05 N*m at the stride's roll."""

  NAMES = ("roll", "yaw")

  def __init__(self, roll: "Motor", yaw: "Motor"):
    self.m = {"roll": roll, "yaw": yaw}
    self.on, self.creeping, self.yaw_known, self.G = False, None, False, None
    self.hold = {"roll": 0.0, "yaw": 0.0}
    self.ff_hold = {"roll": 0.0, "yaw": 0.0}
    self.path: dict = {"roll": None, "yaw": None}
    self.walk = None  # the walk's extra run2 keys per joint ("add": its acceleration + friction feed-forward, checked)
    self.cmd: dict = {"roll": None, "yaw": None}
    self.err = {"roll": 0.0, "yaw": 0.0}

  def known(self, n: str) -> bool:
    return self.G is not None if n == "roll" else self.yaw_known

  def ff_at(self, n: str, x: float) -> float:
    if n == "roll":
      return self.G(x) if self.G is not None else self.ff_hold["roll"]
    return 0.0 if self.yaw_known else self.ff_hold["yaw"]

  def switched_on(self, fb_r, fb_y) -> None:
    if fb_r is None or fb_y is None:
      raise Abort(f"{'roll' if fb_r is None else 'yaw'}: no feedback after enable")
    self.hold = {"roll": fb_r[1], "yaw": fb_y[1]}
    self.ff_hold = {"roll": 0.0, "yaw": 0.0}
    self.on = True

  def carry_now(self) -> None:
    """A joint whose weight isn't known holds where it is now, carrying what it carries now (as LegD's hip and knee
    before a creep: the spring unstretched). Not the commanded spot with the measured torque: the spring's stretch
    would count twice (the sim, 2026-12-12: the roll jumped 2 deg at its 3rd push and took that for a stop)."""
    for n in self.NAMES:
      if not self.known(n) and self.m[n].last is not None:
        self.hold[n], self.ff_hold[n] = self.m[n].last[1], self.m[n].last[3]

  def learn(self, n: str, G: "Gravity | None" = None) -> None:
    """n's weight is known now (the roll: G; the yaw: none): it holds where it IS, carrying what the model says there
    (the spring unstretched; held where it was sent, the creep's lag would push as extra torque: the sim, run of
    2026-12-12, the roll 2 deg behind at the end of its weighing tripped its 1.5 N*m check)."""
    if n == "roll":
      self.G = G
    else:
      self.yaw_known = True
    if self.m[n].last is not None:
      self.hold[n] = self.m[n].last[1]

  def off(self) -> None:
    self.on = False
    for m in self.m.values():
      if m.enabled:
        m.disable()

  def legs(self, gain=None) -> list:
    out = []
    for n in self.NAMES:
      path, hold = self.path[n], self.hold[n]
      kp = LEGD_KP if self.creeping == n else HIP6_KP[n]
      kd = HIP6_WALK_KD[n] if self.walk else HIP6_KD[n]

      def traj(t, n=n, path=path, hold=hold, kp=kp, kd=kd):
        x, v, ff = path(t) if path is not None else (hold, 0.0, self.ff_at(n, hold))
        self.cmd[n] = x
        k = gain(t) if gain is not None else 1.0
        return x, v, kp * k, kd * k, ff * k

      extra = dict((self.walk or {}).get(n) or {})
      add = extra.pop("add", None)
      L = {"m": self.m[n], "name": n, "traj": traj, "abs_cap": HIP6_ABS[n], "tff_cap": HIP6_ABS[n], **extra}
      if self.known(n):
        L["grav"] = lambda p, n=n, add=add: (self.G(p) if n == "roll" else 0.0) + (add() if add else 0.0)
        L["torque_cap"] = HIP6_TQ[n]
      else:
        L["torque_cap"] = HIP6_ABS[n]
        L.pop("ema_s", None)
      out.append(L)
    return out

  def check(self, g_r, g_y) -> None:
    for n, g in (("roll", g_r), ("yaw", g_y)):
      x = self.cmd[n]
      if g is None or x is None or self.creeping == n:
        continue
      e = abs(g[1] - x)
      self.err[n] = max(self.err[n], e)
      if e > HIP6_PATH_ERR:
        raise Abort(f"{n}: {math.degrees(e):.1f} deg from where it should be, pushing {g[3]:+.2f} N*m: something in the way "
                    "(or the leg pushed)")


def cmd_leg_walk6(yaw: Motor, roll: Motor, hip: Motor, knee: Motor, hi: Motor, lo: Motor, args) -> int:
  """Leg D on the new hip, all six motors walking in the air: the hip pitch (M02, --id), knee (M03), both ankle motors
  (M04, M05), the hip roll (M06, --roll-id) and yaw (M01, --yaw-id), all in one write per tick on the candleLight adapter
  (--can) at --rate (default WALK6_CAN_RATE).

  0. Every motor limp: the ankle's calibration from --from-csv, a foot-record recording (required: a test is by hand or
     powered, never both; nobody touches the leg in this one).
  1. All six on, holding the leg where it hangs; the foot to level. The leg must be hanging free: the hip holding more
     than HIP6_HANG_TQ, or sagged HIP6_HANG_SAG from where it was switched on, stops it (checked again before the knee).
  2. Yaw (the rest holding): the toe turned IN at a crawl until its stop, then HIP6_YAW_IN back out: straight ahead.
  3. Knee: its straight stop, the shin bent out and back to weigh it (leg-walk's).
  4. Knee to 5 deg; the hip pitch lifts the leg HIP6_PITCH_CAL forward and back to weigh it: the thigh's hang is the
     walk's pitch zero. A wrong pitch direction would lift it backward into the back stop 40 deg away: that stops it.
  5. Roll: the leg pushed HIP6_ROLL_CAL out, in and back to weigh it sideways; where it hangs is the roll's zero.
  6. All six to the stride's first pose, then --cycles strides together (the hip and knee as leg-walk4, the roll and yaw
     each carrying its weight + acceleration + friction), back to the first pose. --ladder: --cycles strides at each
     speed in turn, a moment's rest at the first pose between; after each it stops climbing if any joint came near
     its limits, or would at the next speed (_walk6_climb).
  7. Foot to level; the knee to 5 deg with the roll and yaw back to where they hang / straight ahead; the leg set down
     where it hangs, the shin settles; all six soften and off.
  Any abort: the ankle motors off first (the foot hangs loose), then the roll and yaw (no weight / a few degrees from
  where the leg hangs sideways), then the hip and knee carry the leg down as in 7 (a hard fault: as leg-walk's); before
  the leg is weighed, or if that fails, they brake it down instead (_brake_down)."""
  ids = [yaw.dev, roll.dev, hip.dev, knee.dev, hi.dev, lo.dev]
  on_can = bool(getattr(args, "can", None)) or hasattr(hip.bus, "health")
  if getattr(args, "rate", None) is None:
    args.rate = WALK6_CAN_RATE
  if not getattr(args, "from_csv", None):  # a test is by hand or powered, never both (the builder, 2026-12-12, run 233)
    print("refused: this test is powered only, nobody touches the leg: calibrate the ankle from a foot-record recording "
          "(--from-csv; in Robot Lab 'Move the foot by hand', then its run number here)")
    return 2
  ladder = getattr(args, "ladder", "") or ""
  try:
    xs = [float(x) for x in ladder.split(",") if x.strip()]
  except ValueError:
    xs = None
  if ladder and (not xs or not all(1.0 <= x <= WALK_SLOW_CAP for x in xs) or any(b > a for a, b in zip(xs, xs[1:]))):
    print(f"refused: ladder {ladder!r} (times slower, comma-separated, each 1..{WALK_SLOW_CAP:g} and no slower than the "
          "one before)")
    return 2
  margin_lo, margin_hi = (math.radians(x) for x in KNEE_MARGIN_DEG)
  if not (on_can and len(set(ids)) == 6 and WALK6_RATES[0] <= args.rate <= WALK6_RATES[1] and 1 <= args.slow <= WALK_SLOW_CAP
          and 1 <= args.cycles <= WALK_CYCLES_CAP and 5 <= args.kp <= KNEE_KP_CAP and 5 <= args.ankle_kp <= ANKLE_KP_CAP
          and margin_lo - 1e-9 <= args.margin <= margin_hi + 1e-9):
    print(f"refused: {'the candleLight adapter (--can) only; ' if not on_can else ''}ids {ids} (six different), rate "
          f"{args.rate} ({WALK6_RATES[0]:g}..{WALK6_RATES[1]:g} Hz), slow {args.slow} (1..{WALK_SLOW_CAP:g}), cycles "
          f"{args.cycles} (1..{WALK_CYCLES_CAP}), kp {args.kp} (5..{KNEE_KP_CAP}), ankle kp {args.ankle_kp} "
          f"(5..{ANKLE_KP_CAP:g}), margin {math.degrees(args.margin):.1f} deg ({KNEE_MARGIN_DEG[0]:g}..{KNEE_MARGIN_DEG[1]:g})")
    return 2
  saved = dict(BUS)
  BUS.update(rate=float(args.rate), group=0)
  try:
    return _leg_walk6(yaw, roll, hip, knee, LegDAnkle(hi, lo, args.ankle_kp), args)
  finally:
    BUS.clear()
    BUS.update(saved)


def _passenger_samples(rows: list, name: str, tags) -> list:
  """(position, direction, torque) of `name` under each (tag, d), less HIP6_ROLL_SKIP at each end: for _fit_sin."""
  a, b = (max(1, round(x * BUS["rate"])) for x in HIP6_ROLL_SKIP)
  out = []
  for tag, d in tags:
    sel = [r for r in rows if r[0] == f"{tag}:{name}"]
    out += [(r[8], d, r[10]) for r in sel[a:len(sel) - b]]
  return out


def _leg_walk6(yaw: Motor, roll: Motor, hip: Motor, knee: Motor, ankle: LegDAnkle, args) -> int:
  deg, rad = math.degrees, math.radians
  sg = {"yaw": HIP_FEEL["yaw"]["sign"], "roll": HIP_FEEL["roll"]["sign"], "hip": HIP_FEEL["pitch"]["sign"],
        "knee": -STRAIGHT_DIR}  # motor turn per joint + (yaw: toe out, roll: leg out, hip: forward, knee: bent)
  q0 = rad(KNEE_STOPS_DEG[0])  # the knee's straight stop (T4D), from straight
  q_kbent = rad(LEGD_KNEE_STOPS_DEG[1])
  vals = {"hip": list(WALK_D["hip"]), "knee": list(WALK_D["knee"]), "roll": list(WALK_D["hip_roll"]),
          "yaw": list(WALK_D["hip_yaw"])}
  unit = {n: _fourier(v, 1.0) for n, v in vals.items()}
  grid = [i / 1000 for i in range(1000)]
  peak = max(max(abs(f(u)[1]) for u in grid) for f in unit.values()) / WALK_D["period"]
  peak = max(peak, ankle.peak())
  rungs = _walk6_rungs(args.ladder, peak) if getattr(args, "ladder", "") else [max(args.slow, peak / WALK_SPEED_CAP)]
  slow = rungs[0]
  T = WALK_D["period"] * slow
  rng = {n: (min(f(u)[0] for u in grid), max(f(u)[0] for u in grid)) for n, f in unit.items()}
  tol = rad(HIP_FEEL_TOL)  # the hip's zeros are where it hangs (roll, pitch) or the CAD's from one stop (yaw): give room
  room = {n: (rad(HIP_FEEL[j]["stops"][0]) + tol + args.margin, rad(HIP_FEEL[j]["stops"][1]) - tol - args.margin)
          for n, j in (("hip", "pitch"), ("roll", "roll"), ("yaw", "yaw"))}
  room["knee"] = (q0 + args.margin, q_kbent - args.margin)
  for n, (lo, hi) in rng.items():
    if lo < room[n][0] or hi > room[n][1]:
      raise Abort(f"the walk's {n} ({deg(lo):+.0f}..{deg(hi):+.0f} deg) is outside what this test moves "
                  f"({deg(room[n][0]):+.0f}..{deg(room[n][1]):+.0f})")
  qk_top = min(max(q0 + LEGD_KNEE_CAL, rng["knee"][1] + rad(10.0)), q_kbent - args.margin)
  qk_hold = max(LEGD_KNEE_HOLD, q0 + args.margin)
  f_top = min(max(HIP6_PITCH_CAL, rng["hip"][1] + rad(10.0)), room["hip"][1])
  print(f"walk: one stride {WALK_D['period']:.2f} s in the sim, here {T:.1f} s ({slow:.1f} x slower: peak joint speed "
        f"{peak / slow:.2f} rad/s); hip pitch {deg(rng['hip'][0]):+.0f}..{deg(rng['hip'][1]):+.0f} deg (+ = forward), "
        f"knee {deg(rng['knee'][0]):.0f}..{deg(rng['knee'][1]):.0f} from straight, hip roll {deg(rng['roll'][0]):+.1f}.."
        f"{deg(rng['roll'][1]):+.1f} (+ = leg out), yaw {deg(rng['yaw'][0]):+.1f}..{deg(rng['yaw'][1]):+.1f} (+ = toe "
        f"out); all six in one write at {BUS['rate']:.0f} Hz", flush=True)
  if len(rungs) > 1:
    print(f"speed ladder: {', '.join(f'{x:g}' for x in rungs)} x slower ({args.cycles} strides each; strides of "
          f"{', '.join('%.2f' % (WALK_D['period'] * x) for x in rungs)} s); after each speed it stops climbing if any joint "
          f"comes near its limits, or would at the next speed", flush=True)
  (p0, p1), (r0, r1) = ankle.band()
  print(f"ankle: the foot pitches {deg(p0):+.0f}..{deg(p1):+.0f} deg (- = toe up), rolls {deg(r0):+.0f}..{deg(r1):+.0f} "
        "(+ = outer edge up) relative to the shin", flush=True)
  RESULT.update(slow=round(slow, 2), stride_s=round(T, 2), cycles=args.cycles, kp=args.kp, ankle_kp=args.ankle_kp, leg="D",
                hip="H1-H12", rate_hz=BUS["rate"], group=BUS["group"],
                ids={"yaw": yaw.dev, "roll": roll.dev, "pitch": hip.dev, "knee": knee.dev, "M04": ankle.hi.dev,
                     "M05": ankle.lo.dev},
                **{f"{n}_band_deg": [round(deg(x), 1) for x in rng[n]] for n in rng},
                foot_pitch_band_deg=[round(deg(p0), 1), round(deg(p1), 1)], foot_roll_band_deg=[round(deg(r0), 1), round(deg(r1), 1)])

  t_base = time.monotonic()
  rows, stats = Rows(), {}
  L = LegD(hip, knee, rows, t_base, stats)
  H = LegDHip(roll, yaw)
  L.ankle, L.hip6 = ankle, H
  st = {"k_str": None, "ph0": None, "pk0": None, "ph_zero": None, "ph_hang": None, "home": {}}

  def to_pk(q):  # knee angle from straight -> motor
    return st["k_str"] + sg["knee"] * (q - q0)

  def to_qk(p):
    return q0 + sg["knee"] * (p - st["k_str"])

  def to_ph(f):  # hip pitch (+ = forward, 0 = the thigh hanging) -> motor
    return st["ph_zero"] + sg["hip"] * f

  st["to_pk"] = to_pk
  try:
    from_csv = getattr(args, "from_csv", None)
    # 0. the ankle's calibration from the recording, every motor limp
    print(f"Every motor LIMP (powered, not holding). Ankle calibration from the recording {from_csv}: hands off the leg, "
          "let it hang free.", flush=True)
    ankle.calibrate(rows, t_base, args.margin, from_csv)
    print(f"HANDS OFF the leg and STAND OFF TO THE SIDE: all six motors switch on in "
          f"{ANKLE_LET_GO_S:.0f} s; the toe turns in to find the yaw's stop, the knee and the hip weigh the leg (it lifts "
          f"{deg(f_top):.0f} deg forward), the roll pushes it {deg(HIP6_ROLL_CAL):.0f} deg each way, then the walk", flush=True)
    time.sleep(ANKLE_LET_GO_S)

    # 1. all six on, holding the leg where it hangs (the knee first: if it doesn't answer, nothing has moved)
    order = [knee, hip, roll, yaw, ankle.hi, ankle.lo]
    for m_ in order:
      set_timeout(m_, args.ticks)
    fbs = (_enable_fed(order) + [None] * 6)[:6]
    for name, fb in zip(("knee", "hip", "roll", "yaw", "M04", "M05"), fbs):
      if fb is None:
        raise Abort(f"{name}: no feedback after enable")
    fbk, fbh, fbr, fby, fb_hi, fb_lo = fbs
    H.switched_on(fbr, fby)
    q_foot = ankle.switched_on(fb_hi, fb_lo)
    ph0, pk0 = fbh[1], fbk[1]
    st.update(ph0=ph0, pk0=pk0, home={"roll": fbr[1], "yaw": fby[1]})
    L.drive(lambda t: (ph0, 0.0), lambda t: (pk0, 0.0), 1.0, "ramp",
            (lambda t: LEGD_HOLD_KP * min(1.0, t), lambda t: LEGD_KD["hip"] * min(1.0, t),
             lambda t: LEGD_HOLD_KP * min(1.0, t), lambda t: LEGD_KD["knee"] * min(1.0, t)), ankle_gain=lambda t: min(1.0, t))
    print("all six on, holding the leg where it hangs", flush=True)
    L.ankle_move(ANKLE_LEVEL, "a-level", (LEGD_HOLD_KP, LEGD_KD["hip"], LEGD_HOLD_KP, LEGD_KD["knee"]))
    print(f"ankle on: the foot hung at pitch {deg(q_foot[0]):+.1f}, roll {deg(q_foot[1]):+.1f} deg; now held level", flush=True)
    _hanging_free(L, ph0, "when the motors came on")
    hold4 = dict(kp_h=LEGD_HOLD_KP, kp_k=LEGD_HOLD_KP)

    # 2. yaw: the in stop, then the toe straight ahead
    print(f"yaw (the rest holding): turning the toe IN at a crawl ({deg(KNEE_SEARCH_SPEED):.1f} deg/s) to find its stop", flush=True)
    d_in = -sg["yaw"]
    py_in, _ = L.creep("yaw", d_in, HIP6_YAW_REACH, "yfind", find=True)
    py0 = py_in + sg["yaw"] * rad(HIP6_YAW_IN)  # q = sg (p - py0); the in stop is at q = -HIP6_YAW_IN
    sel = [r for r in rows if r[0] == "yfind:yaw"]
    a_, b_ = _frames(40), _frames(80)  # its friction: the steady creep (not the start, nor the stop at the end)
    mid = [d_in * r[10] for r in sel[a_:len(sel) - b_]]
    fric_y = min(0.3, max(0.1, sum(mid) / len(mid))) if mid else 0.15
    H.learn("yaw")
    st["home"]["yaw"] = py0
    yaw_start = deg(sg["yaw"] * (fby[1] - py0))
    RESULT.update(yaw_start_deg=round(yaw_start, 1), yaw_in_stop_from_start_deg=round(deg(abs(py_in - fby[1])), 1),
                  yaw_friction_nm=round(fric_y, 3))
    L.move(*L.pos(), 2 * KNEE_SEARCH_SPEED, "yzero", six={"yaw": py0}, **hold4)
    print(f"yaw: its in stop {deg(abs(py_in - fby[1])):.0f} deg from where the toe started; toe now straight ahead (it "
          f"started {yaw_start:+.0f} deg, + = out); friction ~{fric_y:.2f} N*m", flush=True)

    # 3. knee: straight stop, then the shin bent out and back to learn its weight
    _hanging_free(L, ph0, "before the knee")
    print(f"knee (the rest holding): feeling for the straight stop at {deg(KNEE_SEARCH_SPEED):.1f} deg/s", flush=True)
    pk_str, _ = L.creep("knee", STRAIGHT_DIR, LEGD_SEARCH_LIMIT, "kfind", find=True)
    st["k_str"] = pk_str
    RESULT.update(knee_straight_deg=round(deg(pk_str - pk0), 2))
    L.move(L.pos()[0], to_pk(q0 + args.margin), 2 * KNEE_SEARCH_SPEED, "kback", kp_h=LEGD_HOLD_KP)
    span_k = qk_top - (q0 + args.margin)
    sk = sg["knee"]
    print(f"bending the shin {deg(span_k):.0f} deg out and back at a crawl to learn its weight", flush=True)
    L.creep("knee", sk, span_k, f"kcal{sk:+d}", find=False)
    L.creep("knee", -sk, span_k, f"kcal{-sk:+d}", find=False)
    smp, (G2, rms_k, fric_k, n_k) = think(lambda: _sampled_fit(
      L.samples(((f"kcal{sk:+d}", float(sk)), (f"kcal{-sk:+d}", float(-sk)))),
      lambda smp: [(ph + pk, d, tk) for ph, pk, _th, tk, d in smp]))
    ph_now = L.pos()[0]
    qk_hang = to_qk(G2.hang(pk_str + ph_now) - ph_now)
    RESULT.update(knee_weight_level_nm=round(G2.amp, 3), knee_fit_rms=round(rms_k, 3), knee_friction_nm=round(fric_k, 3),
                  knee_hang_deg=round(deg(qk_hang - q0), 2), knee_fit_samples=n_k)
    print(f"shin + foot: {G2.amp:.2f} N*m to hold level; it hangs {deg(qk_hang - q0):+.1f} deg from the knee's straight "
          f"stop; friction {fric_k:.2f} N*m; the model explains the creep to {rms_k:.2f} N*m RMS ({n_k} samples)", flush=True)
    if not LEGD_KNEE_AMP[0] <= G2.amp <= LEGD_KNEE_AMP[1]:
      raise Abort(f"the shin needs {G2.amp:.2f} N*m to hold level ({LEGD_KNEE_AMP[0]}..{LEGD_KNEE_AMP[1]} expected for "
                  "leg D's shin + foot); not walking")
    if rms_k > LEGD_FIT_RMS:
      raise Abort(f"the shin model misses the creep torque by {rms_k:.2f} N*m RMS (cap {LEGD_FIT_RMS}): something drags; "
                  "not walking")
    if abs(qk_hang - q0) > WALK_HANG_TOL:
      raise Abort(f"the shin hangs {deg(abs(qk_hang - q0)):.0f} deg from the knee's straight stop with the thigh hanging: "
                  "the knee motor turns the other way round, or the shin is on wrong; not walking")
    L.G2 = G2

    # 4. knee to 5 deg; the hip pitch lifts the leg forward and back to learn the rest
    L.move(L.pos()[0], to_pk(qk_hold), 2 * KNEE_SEARCH_SPEED, "khold", kp_h=LEGD_HOLD_KP)
    d_fwd = sg["hip"]
    print(f"hip pitch (the knee holding the shin {deg(qk_hold):.0f} deg from straight): lifting the leg {deg(f_top):.0f} deg "
          "FORWARD and back at a crawl to learn its weight", flush=True)
    L.creep("hip", d_fwd, f_top, f"hcal{d_fwd:+d}", find=False)
    L.creep("hip", -d_fwd, f_top, f"hcal{-d_fwd:+d}", find=False)
    smp, (G1, rms_h, fric_h, n_h) = think(lambda: _sampled_fit(
      L.samples(((f"hcal{d_fwd:+d}", float(d_fwd)), (f"hcal{-d_fwd:+d}", float(-d_fwd)))),
      lambda smp: [(ph, d, th - G2(ph + pk)) for ph, pk, th, _tk, d in smp]))
    couple = think(lambda: math.sqrt(sum((tk - G2(ph + pk)) ** 2 for ph, pk, _th, tk, _d in smp) / len(smp)))
    pk_hold = to_pk(qk_hold)
    Gt = Gravity(G1.a + _shift(G2, pk_hold).a, G1.b + _shift(G2, pk_hold).b)  # the whole leg, the knee at its hold angle
    ph_now = L.pos()[0]
    st.update(ph_zero=G1.hang(ph_now), ph_hang=Gt.hang(ph_now))
    RESULT.update(hip_weight_level_nm=round(Gt.amp, 3), hip_fit_rms=round(rms_h, 3), hip_friction_nm=round(fric_h, 3),
                  hip_fit_samples=n_h, knee_follow_rms=round(couple, 3),
                  hip_hang_from_start_deg=round(deg(sg["hip"] * (st["ph_hang"] - ph0)), 2),
                  thigh_hang_from_leg_deg=round(deg(sg["hip"] * (st["ph_zero"] - st["ph_hang"])), 2))
    print(f"whole leg: {Gt.amp:.2f} N*m to hold it level (shin straight); the thigh hangs "
          f"{deg(sg['hip'] * (st['ph_zero'] - ph0)):+.1f} deg from where the leg rested at switch-on (+ = forward): the "
          f"walk's zero; friction {fric_h:.2f} N*m; the model explains the lift to {rms_h:.2f} N*m RMS; the knee felt the "
          f"shin as the model says to {couple:.2f} N*m RMS", flush=True)
    if not HIP6_PITCH_AMP[0] <= Gt.amp <= HIP6_PITCH_AMP[1]:
      raise Abort(f"the leg needs {Gt.amp:.2f} N*m to hold level ({HIP6_PITCH_AMP[0]}..{HIP6_PITCH_AMP[1]} expected for "
                  "leg D on the new hip: hip-feel run 230 measured 6.08); not walking")
    if rms_h > LEGD_FIT_RMS:
      raise Abort(f"the leg model misses the lift torque by {rms_h:.2f} N*m RMS (cap {LEGD_FIT_RMS}): something drags; "
                  "not walking")
    if couple > LEGD_COUPLE_RMS:
      raise Abort(f"during the lift the knee felt the shin {couple:.2f} N*m RMS off the model (cap {LEGD_COUPLE_RMS}): "
                  "the hip and knee motors don't turn the same way round, or something on the shin catches; not walking")
    if abs(st["ph_hang"] - ph0) > HIP6_HANG_TOL:
      raise Abort(f"the model says the leg hangs {deg(abs(st['ph_hang'] - ph0)):.0f} deg from where it rested when "
                  "switched on: the weighing went wrong (something pulled on the leg?); not walking")
    L.G1 = G1

    # 5. roll: the leg pushed out, in and back to weigh it sideways
    d_out = sg["roll"]
    c = HIP6_ROLL_CAL
    print(f"hip roll (the rest holding): pushing the leg {deg(c):.0f} deg OUT, {2 * deg(c):.0f} IN and back at a crawl "
          "to learn its weight sideways", flush=True)
    L.creep("roll", d_out, c, "rcal_a", find=False)
    L.creep("roll", -d_out, 2 * c, "rcal_b", find=False)
    L.creep("roll", d_out, c, "rcal_c", find=False)
    G_r, rms_r, fric_r, n_r = think(lambda: _fit_sin(_passenger_samples(
      rows, "roll", (("rcal_a", float(d_out)), ("rcal_b", float(-d_out)), ("rcal_c", float(d_out))))))
    pr0 = G_r.hang(roll.last[1])
    RESULT.update(roll_weight_level_nm=round(G_r.amp, 3), roll_fit_rms=round(rms_r, 3), roll_friction_nm=round(fric_r, 3),
                  roll_fit_samples=n_r, roll_hang_from_start_deg=round(deg(sg["roll"] * (pr0 - fbr[1])), 2))
    print(f"leg sideways: {G_r.amp:.2f} N*m to hold it out level; it hangs {deg(sg['roll'] * (pr0 - fbr[1])):+.1f} deg from "
          f"where it rested at switch-on (+ = out): the walk's roll zero; friction {fric_r:.2f} N*m; the model explains "
          f"the pushes to {rms_r:.2f} N*m RMS ({n_r} samples)", flush=True)
    if not HIP6_ROLL_AMP[0] <= G_r.amp <= HIP6_ROLL_AMP[1]:
      raise Abort(f"the leg needs {G_r.amp:.2f} N*m to hold out level sideways ({HIP6_ROLL_AMP[0]}..{HIP6_ROLL_AMP[1]} "
                  "expected: hip-feel run 229 measured 7.42); not walking")
    if rms_r > LEGD_FIT_RMS:
      raise Abort(f"the roll model misses the push torque by {rms_r:.2f} N*m RMS (cap {LEGD_FIT_RMS}): something drags; "
                  "not walking")
    if abs(pr0 - fbr[1]) > HIP6_HANG_TOL:
      raise Abort(f"the roll model says the leg hangs {deg(abs(pr0 - fbr[1])):.0f} deg from where it rested when switched "
                  "on: the weighing went wrong; not walking")
    H.learn("roll", G_r)
    st["home"]["roll"] = pr0

    # 6. to the walk's first pose, then walk
    fw = think(lambda: {n: _fourier(v, T) for n, v in vals.items()})
    zero = {"roll": pr0, "yaw": py0}
    first = {n: fw[n](0.0)[0] for n in vals}
    L.move(to_ph(first["hip"]), to_pk(first["knee"]), 2 * KNEE_SEARCH_SPEED, "to-start",
           six={n: zero[n] + sg[n] * first[n] for n in LegDHip.NAMES})
    L.ankle_move(ankle.start(), "a-start", (LEGD_KP, LEGD_KD["hip"], LEGD_KP, LEGD_KD["knee"]))
    J_h = Gt.amp / 9.81 * LEGD_HIP_R_EFF + J_ROTOR
    J_k = G2.amp / 9.81 * LEGD_KNEE_R_EFF + J_ROTOR
    kd_h = min(CAP_KD, max(KNEE_KD, 2 * WALK_ZETA * math.sqrt(args.kp * J_h)))
    kd_k = min(CAP_KD, max(KNEE_KD, 2 * WALK_ZETA * math.sqrt(args.kp * J_k)))
    h0 = G2.amp / 9.81 * LEGD_THIGH  # the two-link cross-pull (LEGD_THIGH)
    I_s = max(0.0, J_k - J_ROTOR)
    RESULT.update(hip_inertia_ff=round(J_h, 4), knee_inertia_ff=round(J_k, 4), hip_kd=round(kd_h, 2), knee_kd=round(kd_k, 2))
    print(f"walking: {args.cycles} strides, kp {args.kp:g} (roll {HIP6_KP['roll']:g} damping {HIP6_WALK_KD['roll']:g}, "
          f"yaw {HIP6_KP['yaw']:g}), the hip "
          f"carrying the leg ({Gt.amp:.2f} N*m level), the knee the shin ({G2.amp:.2f}), the roll the leg sideways "
          f"({G_r.amp:.2f})", flush=True)
    L.drive(lambda t, x=to_ph(first["hip"]): (x, 0.0), lambda t, x=to_pk(first["knee"]): (x, 0.0), 0.6, "stiffen",
            (lambda t: LEGD_KP + (args.kp - LEGD_KP) * min(1.0, t / 0.5),
             lambda t: LEGD_KD["hip"] + (kd_h - LEGD_KD["hip"]) * min(1.0, t / 0.5),
             lambda t: LEGD_KP + (args.kp - LEGD_KP) * min(1.0, t / 0.5),
             lambda t: LEGD_KD["knee"] + (kd_k - LEGD_KD["knee"]) * min(1.0, t / 0.5)))

    names = ("hip", "knee", "roll", "yaw")
    acc = {n: 0.0 for n in names}  # this tick's commanded acceleration (motor frame): the checks add J x this
    ffr = {n: 0.0 for n in names}  # the friction feed-forward this tick
    cpl = {"hip": 0.0, "knee": 0.0}  # the other link's pull this tick (LEGD_THIGH)
    J = {"hip": J_h, "knee": J_k, **HIP6_J}
    fric = {"hip": min(0.3, max(0.1, fric_h)), "knee": min(0.3, max(0.1, fric_k)), "roll": min(0.3, max(0.1, fric_r)),
            "yaw": fric_y}
    lad = bool(getattr(args, "ladder", ""))
    cap_v = WALK_LADDER_SPEED_CAP if lad else CAP_SPEED
    sc = {"hip": [1.0, 1.0, 1.0], "knee": [1.0, 1.0, 1.0]}  # A: inertia, cross-pull, friction factors (learned)
    dyn_peak = {"hip": 0.0, "knee": 0.0}  # this speed's biggest inertia + cross-pull push sent (they grow with speed^2)
    learn = lad and STRIDE_LEARN
    tables = {n: StrideTable(n) for n in STRIDE_JOINTS}  # the stride learning (empty: sends nothing at the first speed)
    lrn = {n: 0.0 for n in STRIDE_JOINTS}  # this tick's learned push
    allow_now = {"hip": 0.0, "knee": 0.0, "roll": 0.0, "yaw": 0.0}  # B's room this tick, worked out once per tick
    ne = {n: [[[0.0] * 4 for _ in range(4)], [0.0] * 4] for n in sc}

    def motor_terms(n, tau, rate, rate_dot):  # joint angle, and motor-frame speed + acceleration at walk time tau
      q, dq, ddq = fw[n](tau)
      return q, sg[n] * dq * rate, sg[n] * (ddq * rate * rate + dq * rate_dot)

    def walk_legs(total, ramp_s, Tr):
      def link(n):  # the hip pitch and knee: leg-walk's two-link feed-forward
        other = "knee" if n == "hip" else "hip"

        def tr(t):
          tau, rate, rate_dot = _warp(t + _lead(), total, ramp_s)
          q, v, a = motor_terms(n, tau, rate, rate_dot)
          oq, ov, oa = motor_terms(other, tau, rate, rate_dot)
          acc[n] = a
          lrn[n] = tables[n].value((tau % Tr) / Tr, (rate * WALK_D["period"] / Tr) ** 2) if learn else 0.0
          ffr[n] = WALK_FRIC_COMP * fric[n] * math.tanh(v / WALK_FRIC_V)
          dm = sk * ((q if n == "knee" else oq) - qk_hang)
          m12, hs = I_s + h0 * math.cos(dm), h0 * math.sin(dm)
          cpl[n] = m12 * oa - hs * (2 * v * ov + ov * ov) if n == "hip" else m12 * oa + hs * ov * ov
          xh, xk = to_ph(q if n == "hip" else oq), to_pk(q if n == "knee" else oq)
          w = L.ff_hip(xh, xk) if n == "hip" else L.ff_knee(xh, xk)
          return (xh if n == "hip" else xk), v, args.kp, (kd_h if n == "hip" else kd_k), w + speed(n) + lrn[n]
        return tr

      def speed(n):  # the speed terms as sent (A's factors)
        f = sc[n]
        ia, cp = f[0] * J[n] * acc[n], f[1] * cpl[n]
        d = ia + cp
        if d > dyn_peak[n] or -d > dyn_peak[n]:
          dyn_peak[n] = abs(d)
        allow_now[n] = WALK_DYN_TOL * (abs(ia) + abs(cp))
        return d + f[2] * ffr[n]

      def link_kw(n):  # the ladder: B's allowance, its share of the check (A's record only if learning)
        if not lad:
          return {}
        kw = {"allow": functools.partial(allow_now.get, n), "shares": []}
        if WALK6_LEARN:
          kw.update(fit=[], parts=lambda: (J[n] * acc[n], cpl[n], ffr[n]))
        return kw

      def six(n):  # the roll and yaw: their weight (the roll) + acceleration + friction
        def path(t):
          tau, rate, rate_dot = _warp(t + _lead(), total, ramp_s)
          q, v, a = motor_terms(n, tau, rate, rate_dot)
          acc[n] = a
          ffr[n] = WALK_FRIC_COMP * fric[n] * math.tanh(v / WALK_FRIC_V)
          x = zero[n] + sg[n] * q
          ja = J[n] * a
          allow_now[n] = WALK_DYN_TOL * abs(ja)
          lrn[n] = tables[n].value((tau % Tr) / Tr, (rate * WALK_D["period"] / Tr) ** 2) if learn else 0.0
          return x, v, H.ff_at(n, x) + ja + ffr[n] + lrn[n]
        return path

      out = [L.leg("hip", link("hip"), add=lambda: speed("hip") + lrn["hip"], speed_cap=cap_v, tff_extra=1.5,
                   ema_s=WALK_EMA_S, **link_kw("hip")),
             L.leg("knee", link("knee"), add=lambda: speed("knee") + lrn["knee"], speed_cap=cap_v, tff_extra=1.5,
                   ema_s=WALK_EMA_S, **link_kw("knee"))]
      fp, fr = ankle.stride(Tr)
      ankle.path = lambda t: (fp(_warp(t + _lead(), total, ramp_s)[0])[0], fr(_warp(t + _lead(), total, ramp_s)[0])[0])
      out += ankle.legs(speed_cap=cap_v)
      ankle.path = None
      H.path = {n: six(n) for n in LegDHip.NAMES}
      H.walk = {n: {"add": (lambda n=n: J[n] * acc[n] + ffr[n] + lrn[n]), "speed_cap": cap_v, "tff_extra": 1.5, "ema_s": WALK_EMA_S,
                    **({"allow": functools.partial(allow_now.get, n), "shares": []} if lad else {})}
                for n in LegDHip.NAMES}
      out += H.legs()
      H.path, H.walk = {"roll": None, "yaw": None}, None
      return out

    results = []
    for i, x in enumerate(rungs):  # one speed (no ladder), or faster and faster
      Tr = WALK_D["period"] * x
      if i:  # the next speed's stride; a moment's rest at the first pose
        fw.update(think(lambda: {n: _fourier(v, Tr) for n, v in vals.items()}))
        L.drive(lambda t, x=to_ph(first["hip"]): (x, 0.0), lambda t, x=to_pk(first["knee"]): (x, 0.0), 1.0, "rest",
                (args.kp, kd_h, args.kp, kd_k))
      total = args.cycles * Tr
      ramp_s = min(WALK_RAMP, max(0.5, Tr))
      s: dict = {}
      n0 = len(rows)
      ankle.err, ankle.err_at = 0.0, None
      H.err = {"roll": 0.0, "yaw": 0.0}
      dyn_peak.update(hip=0.0, knee=0.0)
      if len(rungs) > 1:
        print(f"  {x:g} x slower: strides of {Tr:.2f} s, joints up to {peak / x:.2f} rad/s", flush=True)
      legs_w = think(lambda: walk_legs(total, ramp_s, Tr))
      sent_u = (WALK_D["period"] / Tr) ** 2  # this speed's u: what the learning sends at full speed
      sent = {n: tables[n].at_bins(sent_u) for n in STRIDE_JOINTS}
      t_walk = time.monotonic()
      run2(legs_w, total + ramp_s + 0.2, rows, "walk", t_base, s, check=L.with_ankle(None))
      secs = time.monotonic() - t_walk
      for n in names:
        acc[n] = ffr[n] = lrn[n] = 0.0
      cpl["hip"] = cpl["knee"] = 0.0
      for k2, v2 in s.items():
        if k2 != "late_at":
          stats[k2] = max(stats.get(k2, 0), v2) if k2 == "max_reply_ms" else stats.get(k2, 0) + v2
      for n in LegDHip.NAMES:  # the walk ended at its first pose: held there
        H.hold[n] = zero[n] + sg[n] * first[n]
      r = think(lambda: _walk6_stats(rows[n0:], s, secs, ankle, H))
      r.update(slow=round(x, 2), stride_s=round(Tr, 2), hip_speed_ff_peak=round(dyn_peak["hip"], 3),
               knee_speed_ff_peak=round(dyn_peak["knee"], 3))
      for Lg in legs_w:  # B: each joint's share of its speed-aware torque check
        if Lg.get("shares"):
          sh = sorted(Lg["shares"])
          r.update({f"{Lg['name']}_share_p99": round(sh[int(0.99 * (len(sh) - 1))], 3),
                    f"{Lg['name']}_share_worst": round(sh[-1], 3)})
      if lad and WALK6_LEARN and i < len(rungs) - 1:  # A: learn the hip's and knee's speed terms, for the next speed
        learned = []
        for Lg in legs_w:
          n = Lg["name"]
          if n in sc and Lg.get("fit") and max(abs(t_[1]) for t_ in Lg["fit"]) >= LADDER6_FIT_MIN:
            sc[n][:] = think(lambda: _walk6_learn(ne[n], Lg["fit"], sc[n]))
            learned.append(f"{n} inertia x{sc[n][0]:.2f}, cross-pull x{sc[n][1]:.2f}, friction x{sc[n][2]:.2f}")
        if learned:
          r["learned"] = {n: [round(v_, 3) for v_ in f] for n, f in sc.items()}
          print(f"    learned for the next speed: {'; '.join(learned)}", flush=True)
      if learn and i < len(rungs) - 1:  # learn this speed's stride for the next one
        u_next = (1.0 / rungs[i + 1]) ** 2

        def learn_stride(n0=n0, t0=t_walk - t_base, total=total, ramp_s=ramp_s, Tr=Tr, u_next=u_next):
          for n in STRIDE_JOINTS:
            cnt, fb, er = _stride_bins(rows[n0:], n, t0, total, ramp_s, Tr)
            tables[n].add(cnt, _stride_missed(cnt, fb, er, J[n], Tr, sent[n]), sent_u)
            tables[n].fit(u_next)
          return {n: max(abs(v_) for v_ in tables[n].at_bins(u_next)) for n in STRIDE_JOINTS}
        big = think(learn_stride)
        r["stride_learned_nm"] = {n: round(v_, 3) for n, v_ in big.items()}
        print("    learned the stride for the next speed: adds up to "
              + ", ".join(f"{LADDER6_NAME[n]} {v_:.2f}" for n, v_ in big.items()) + " N*m", flush=True)
      results.append(r)
      if len(rungs) > 1:
        print(f"    within: hip pitch {r['hip_worst_err_deg']:.1f} deg, knee {r['knee_worst_err_deg']:.1f}, roll "
              f"{r['roll_worst_err_deg']:.1f}, yaw {r['yaw_worst_err_deg']:.1f}, foot {r['foot_worst_err_deg']:.1f}; beyond "
              f"the model (99% of ticks) hip {r['hip_p99_torque']:.2f} / knee {r['knee_p99_torque']:.2f} / roll "
              f"{r['roll_p99_torque']:.2f} / yaw {r['yaw_p99_torque']:.2f} N*m; peaks hip {r['hip_peak_torque']:.2f}, knee "
              f"{r['knee_peak_torque']:.2f}, roll {r['roll_peak_torque']:.2f}, yaw {r['yaw_peak_torque']:.2f}, ankle "
              f"{r['M04_peak_torque']:.2f} / {r['M05_peak_torque']:.2f}; {r['late_pct']:.1f}% late, {r['loop_hz']} Hz"
              + (f"; share of the torque check (99%) hip {r['hip_share_p99']:.0%}, knee {r['knee_share_p99']:.0%}, roll "
                 f"{r['roll_share_p99']:.0%}, yaw {r['yaw_share_p99']:.0%}" if "hip_share_p99" in r else ""), flush=True)
        why = _walk6_climb(results, rungs)
        if why and i < len(rungs) - 1:
          print(f"  not going faster: {'; '.join(why)}", flush=True)
          RESULT.update(stopped_because="; ".join(why))
          break
    last = results[-1]
    RESULT.update({k: v for k, v in last.items() if k != "next"})
    if len(rungs) > 1:
      RESULT.update(rungs=results, top_slow=last["slow"])

    # 7. foot to level, the leg set down where it hangs, all six off
    ankle.hold = ankle.start()
    L.ankle_move(ANKLE_LEVEL, "a-level", (args.kp, kd_h, args.kp, kd_k))
    _leg6_park(L, st, args)
    if getattr(ankle, "stamp", None):  # a clean run: the recording still holds (ankle-swing's rule)
      try:
        set_timeout(ankle.hi, ankle.stamp)
        set_timeout(ankle.lo, ankle.stamp)
        print(f"ankle motors marked {ankle.stamp} again: the recording {from_csv} still holds while the power stays on", flush=True)
      except Abort as e:
        print(f"(couldn't mark the ankle motors again: {e})", flush=True)
  except Abort as e:
    _leg6_abort(L, st, args, str(e))
    raise
  finally:
    if args.save:
      save(list(rows), args.save)

  R = RESULT
  if "rungs" in R:
    print(f"ladder: {len(R['rungs'])} speeds, the fastest {R['top_slow']:g} x slower"
          + (f" (stopped climbing: {R['stopped_because']})" if R.get("stopped_because") else " (all of them)"))
  print(f"result: {args.cycles} strides of {R['stride_s']:.1f} s; followed within: hip pitch {R['hip_worst_err_deg']:.1f} deg, knee "
        f"{R['knee_worst_err_deg']:.1f}, roll {R['roll_worst_err_deg']:.1f}, yaw {R['yaw_worst_err_deg']:.1f}, the foot "
        f"{R['foot_worst_err_deg']:.1f}; beyond the weight (and acceleration) at most hip {R['hip_worst_torque']:.2f} / knee "
        f"{R['knee_worst_torque']:.2f} / roll {R['roll_worst_torque']:.2f} N*m; torque peaks hip {R['hip_peak_torque']:.2f}, "
        f"knee {R['knee_peak_torque']:.2f}, roll {R['roll_peak_torque']:.2f}, yaw {R['yaw_peak_torque']:.2f}, M04 "
        f"{R['M04_peak_torque']:.2f}, M05 {R['M05_peak_torque']:.2f}; loop {R['loop_hz']} Hz, {R['late_pct']:.1f}% of "
        f"replies late (slowest {R['max_reply_ms']:.1f} ms)")
  return 0


def _walk6_stats(rws: list, s: dict, secs: float, ankle: LegDAnkle, H: LegDHip) -> dict:
  """The walk's numbers per joint (rows tagged walk:<name>): how closely each followed, its torque."""
  deg = math.degrees
  out = {}
  names = ("hip", "knee", "M04", "M05", "roll", "yaw")
  for n in names:
    sel = [r for r in rws if r[0] == f"walk:{n}"]
    if not sel:
      continue
    errs = [abs(r[8] - r[2]) for r in sel]
    beyond = sorted(abs(r[10] - r[6]) for r in sel)  # the feed-forward sent minus the torque measured
    out.update({f"{n}_worst_err_deg": round(deg(max(errs)), 2),
                f"{n}_rms_err_deg": round(deg(math.sqrt(sum(e * e for e in errs) / len(errs))), 2),
                f"{n}_peak_torque": round(max(abs(r[10]) for r in sel), 3),
                f"{n}_worst_torque": round(beyond[-1], 3), f"{n}_p99_torque": round(beyond[int(0.99 * (len(beyond) - 1))], 3),
                f"{n}_peak_speed": round(max(abs(r[3]) for r in sel), 2), f"{n}_wobble": _wobble(sel),
                f"temp_{n}": round(max(r[11] for r in sel), 1), f"missed_{n}": s.get(f"missed_{n}", 0)})
  ticks = s.get("ticks", 0)
  out.update(foot_worst_err_deg=round(deg(ankle.err), 2), foot_worst_err_at=[round(deg(x), 1) for x in (ankle.err_at or (0.0, 0.0))],
             roll_path_err_deg=round(deg(H.err["roll"]), 2), yaw_path_err_deg=round(deg(H.err["yaw"]), 2),
             ticks=ticks, late_pct=round(100.0 * sum(s.get(f"missed_{n}", 0) for n in names) / max(1, len(names) * ticks), 1),
             loop_hz=round(len([r for r in rws if r[0] == "walk:hip"]) / secs, 1) if secs > 0 else None,
             max_reply_ms=round(s.get("max_reply_ms", 0.0), 2), late_at=s.get("late_at", [])[:10])
  return out


def _held_in(rows: list, name: str, m: "Motor", n: int = 30) -> float:
  """The median torque the run2 leg `name` held over its last n ticks at 100 Hz (as many of the loop's)."""
  sel = [r[10] for r in rows[-max(200, 12 * _frames(n)):] if r[0].endswith(f":{name}")][-_frames(n):]
  return sorted(sel)[len(sel) // 2] if sel else (m.last[3] if m.last is not None else 0.0)


def _held(L: LegD, name: str, n: int = 30) -> float:
  """The median torque `name` ("hip" / "knee") held over its last n ticks at 100 Hz (as many of the loop's)."""
  return _held_in(L.rows, name, L.hip if name == "hip" else L.knee, n)


def _hanging_free(L: LegD, ph0: float, when: str) -> None:
  """Before the leg is weighed: it must hang free (run 233). Abort if the hip holds more than HIP6_HANG_TQ or has sagged
  HIP6_HANG_SAG from where it was switched on: something held it up, or it was still swinging."""
  tq, sag = _held(L, "hip"), L.hip.last[1] - ph0
  RESULT.setdefault("hang_check", []).append({"when": when, "hip_nm": round(tq, 2), "sag_deg": round(math.degrees(sag), 1)})
  if abs(tq) > HIP6_HANG_TQ or abs(sag) > HIP6_HANG_SAG:
    raise Abort(f"the leg wasn't hanging free {when}: the hip holds {tq:+.2f} N*m and has sagged "
                f"{math.degrees(abs(sag)):.1f} deg since switching on (> {HIP6_HANG_TQ} / "
                f"{math.degrees(HIP6_HANG_SAG):.0f}): was it held up or resting on something, or still swinging? "
                "Start again with the leg hanging still and nothing touching it")


def _brake(items: list, rows: list, t_base: float, stats: dict) -> None:
  """Lower the leg with no weight model and no idea where it hangs: STOP, an abort before it's weighed, or the
  carry-down failing. items: [(run2 name, motor, kd, torque cap)], the motors carrying the leg (whichever are still on).
  Each stops holding a place (kp 0) and holds the torque it held, fading it to nothing over LEGD_BRAKE_S, damped by its
  kd, so the leg sinks only as its weight outgrows what's left and settles where it hangs (or stays where something
  props it). The fade waits while any of them moves faster than LEGD_BRAKE_SPEED. Then all off. A STOP pressed during
  it changes nothing. Best effort: more trouble (silence, a fault) just stops it, and they switch off."""
  STOP["braking"] = True
  on = [(n, m, kd, cap) for n, m, kd, cap in items if m.enabled and m.last is not None]
  if not on:
    return
  held = {n: _held_in(rows, n, m, 15) for n, m, _kd, _cap in on}
  _say("  lowering the leg on the brake: the motors let go of what they hold ("
       + ", ".join(f"{n} {held[n]:+.2f} N*m" for n, *_ in on) + f") slowly, over {LEGD_BRAKE_S:.0f} s, damped")
  fade = {"s": 0.0, "t": 0.0}

  def traj(n, m, kd):
    def tr(t):
      return m.last[1], 0.0, 0.0, kd, held[n] * max(0.0, 1.0 - fade["s"] / LEGD_BRAKE_S)
    return tr

  def pace(t, got):  # the fade moves on only while the leg sinks slowly
    dt, fade["t"] = t - fade["t"], t
    v = max((abs(g[2]) for g in got if g is not None), default=0.0)
    fade["s"] += dt * max(0.0, 1.0 - v / LEGD_BRAKE_SPEED)
    if fade["s"] >= LEGD_BRAKE_S + 1.5:  # settled for 1.5 s with nothing held
      raise _Settled()

  legs = [{"m": m, "name": n, "traj": traj(n, m, kd), "torque_cap": cap, "abs_cap": cap, "tff_cap": cap,
           "speed_cap": CAP_SPEED} for n, m, kd, cap in on]
  try:
    run2(legs, 3 * LEGD_BRAKE_S, rows, "brake", t_base, stats, check=pace)
  except _Settled:
    pass
  except Abort as e:
    _say(f"  (braking stopped: {e})")
  RESULT["brake_end_deg"] = {n: round(math.degrees(m.last[1]), 1) for n, m, *_ in on if m.last is not None}
  _say("  the leg settled (" + ", ".join(f"{n} {v:+.1f} deg" for n, v in RESULT["brake_end_deg"].items())
       + "); switching off")
  for _n, m, *_ in on:
    try:
      m.disable()
    except Abort:
      pass


def _brake_down(L: LegD, also: tuple = ()) -> None:
  """leg-walk6 / leg-walk4: _brake the hip and knee (whichever are on), and `also` (the roll: (name, motor))."""
  _brake([("hip", L.hip, LEGD_BRAKE_KD["hip"], LEGD_ABS["hip"]), ("knee", L.knee, LEGD_BRAKE_KD["knee"], LEGD_ABS["knee"])]
         + [(n, m, LEGD_BRAKE_KD[n], HIP6_ABS[n]) for n, m in also], L.rows, L.t_base, L.stats)


class _Settled(Exception):
  pass


def _leg6_park(L: LegD, st: dict, args, absolute: bool = False) -> None:
  """Set the leg down and switch off: the knee to 5 deg from straight with the roll and yaw back home (where the leg
  hangs sideways / the toe straight ahead, or where each was when switched on if not yet known), the hip pitch sets the
  leg down where it hangs, the shin settles where it hangs (on its straight stop if it hangs past it), all soften, off.
  A joint whose weight isn't known goes back to where it was when the test began, at a crawl."""
  q0 = math.radians(KNEE_STOPS_DEG[0])
  qk_hold = max(LEGD_KNEE_HOLD, q0 + args.margin)
  H = L.hip6
  for n, m in (("hip", L.hip), ("knee", L.knee)):  # an unknown joint carries what it carries now
    if not L.known(n) and m.last is not None:
      L.hold[n] = m.last[3]
  six = dict(st["home"]) if H is not None and H.on else None
  ph, pk = L.pos()
  if L.G2 is not None:
    L.move(ph, st["to_pk"](qk_hold), 2 * KNEE_SEARCH_SPEED, "park", absolute=absolute, six=six)
  else:
    L.move(ph, st["pk0"] if st["pk0"] is not None else pk, KNEE_SEARCH_SPEED, "park", absolute=absolute, six=six)
  ph, pk = L.pos()
  if L.G1 is not None:
    L.move(st["ph_hang"], pk, 2 * KNEE_SEARCH_SPEED, "park", absolute=absolute)
  elif st["ph0"] is not None:
    L.move(st["ph0"], pk, KNEE_SEARCH_SPEED, "park", absolute=absolute)
  ph, pk = L.pos()
  if L.G2 is not None:
    sk = -STRAIGHT_DIR
    qk_hang = q0 + sk * (L.G2.hang(st["k_str"] + ph) - ph - st["k_str"])
    qk_park = min(max(qk_hang, q0), math.radians(LEGD_KNEE_STOPS_DEG[1]) - math.radians(2.0))
    edge = max(qk_park, q0 + args.margin)
    if abs(edge - qk_hold) > 1e-6:
      L.move(ph, st["to_pk"](edge), KNEE_SEARCH_SPEED, "park", absolute=absolute)
    if qk_park < edge:
      L.move(ph, st["to_pk"](qk_park), KNEE_SEARCH_SPEED, "park", absolute=absolute)
  L.soften()
  L.knee.disable()
  L.hip.disable()
  if H is not None:
    H.off()
  if L.ankle is not None:
    L.ankle.off()


def _hip6_guess(L: LegD, st: dict, shin: "Gravity | None" = None) -> "Gravity | None":
  """The hip pitch's weight when it wasn't learned yet (an abort in the lift, 2026-12-12: the sim, the pitch motor
  turned round, stopped 38 deg back on its stop; carried down holding a fixed torque, the leg ran ahead of the command
  and dropped): a pendulum hanging where the leg rested at switch-on, holding what the hip holds now (the median of
  its own last 0.15 s; less the shin's share if `shin` is known: the knee carries it on)."""
  if st.get("ph0") is None or L.hip.last is None:
    return None
  p, p0 = L.hip.last[1], st["ph0"]
  sel = [r[10] for r in L.rows[-600:] if r[0].endswith(":hip")][-max(3, _frames(15)):]
  if not sel:
    return None
  held = sorted(sel)[len(sel) // 2] - (shin(p + L.knee.last[1]) if shin is not None and L.knee.last is not None else 0.0)
  sn, cap = math.sin(p - p0), HIP6_PITCH_AMP[1] + 0.5
  A = max(-cap, min(cap, held / sn)) if abs(sn) > 0.15 else 0.0
  return Gravity(A * math.cos(p0), -A * math.sin(p0))  # A sin(p - p0)


def _off_fed(off: list, keep: list) -> None:
  """Switch the `off` motors off one by one, the `keep` ones (still on) sent run2's last command for them (speed
  zeroed: holding) after each: a disable takes ~30 ms + up to 50 ms for its reply, and four in a row left the hip and
  knee silent past their canTimeout (0.2 s), so they let the leg drop before the carry-down began (the sim, 2026-12-12)."""
  last = {id(m): c for m, c in zip(HOLD.get("motors") or [], HOLD.get("cmds") or [])}
  keep = [m for m in keep if m.enabled and id(m) in last]
  for m in off:
    if m.enabled:
      m.disable()
    if keep:
      exchange(keep, [(last[id(k)][0], 0.0, *last[id(k)][2:]) for k in keep], time.monotonic())


def _leg6_abort(L: LegD, st: dict, args, msg: str) -> None:
  """After an abort. STOP (a signal), or the leg not weighed yet: the ankle motors and the yaw off (the foot hangs loose;
  the yaw carries nothing), and the hip, knee and roll brake the leg down together (_brake: no model needed). Weighed:
  the ankle motors, roll and yaw off (the leg swings back to where it hangs sideways, a few degrees in the walk), the hip
  and knee carry it down as in the park, checking only the absolute torque caps; braking instead if that fails for any
  reason. A fault or silence in the hip or knee: the knee off, the hip lowers what it carries alone (braking if not
  weighed or STOP). A STOP during any of it changes nothing. Best effort: more trouble just stops."""
  STOP["braking"] = True  # this is the stop: pressing STOP now changes nothing
  H = L.hip6
  h_on = H is not None and H.on
  hard = msg.startswith(("fault", "no feedback", "hip: fault", "hip: no feedback", "knee: fault", "knee: no feedback"))
  soft = not hard and L.hip.enabled and L.knee.enabled and L.hip.last is not None and L.knee.last is not None
  brake = msg.startswith("signal") or L.G1 is None
  roll = H.m["roll"] if h_on else None
  keep_roll = brake and soft and roll is not None and roll.enabled and roll.last is not None \
      and not msg.startswith(("roll: fault", "roll: no feedback"))
  off = ([L.ankle.hi, L.ankle.lo] if L.ankle is not None and L.ankle.on else []) + \
        ([m for n, m in H.m.items() if not (n == "roll" and keep_roll)] if h_on else [])
  _off_fed(off, [L.hip, L.knee] + ([roll] if keep_roll else []))
  for part, what in ((L.ankle, "ankle motors off (the foot hangs loose)"),
                     (H, "hip yaw off (the roll brakes with the leg)" if keep_roll else "hip roll and yaw off")):
    if part is not None and part.on:
      part.on = False
      _say(f"  {what}")
  if not soft:
    L.knee.disable()
    home = st["ph_hang"] if st.get("ph_hang") is not None else st.get("ph0")
    if not msg.startswith(("hip:", "fault", "no feedback")) and L.hip.enabled and L.hip.last is not None:
      if brake:  # the knee is off: the hip alone
        _brake_down(L)
      elif home is not None:
        _let_down(L.hip, home, L.rows, L.t_base, _hip6_guess(L, st), amp_cap=HIP6_PITCH_AMP[1], tq_cap=LEGD_SEARCH_TQ["hip"])
    return
  if brake:  # STOP, or not weighed yet: no model to carry it on, nor a sure idea where it hangs (run 233)
    _brake_down(L, (("roll", roll),) if keep_roll else ())
    return
  _say("  carrying the leg back down before switching off")
  try:
    _leg6_park(L, st, args, absolute=True)
  except Exception as e2:  # an abort, or a bug: never just let go of a raised leg (run 233 dropped it ~60 deg)
    _say(f"  (lowering stopped: {type(e2).__name__ + ': ' if not isinstance(e2, Abort) else ''}{e2}); braking instead")
    _brake_down(L)


BUS_KD = 0.5  # bus test: damping only (no spring, no torque): nothing is driven, a nudge is just slowed
BUS_RATES_CAP = 1000.0
BUS_MOVE_ABORT = math.radians(10.0)


# --- hip-feel: one joint of the new hip (2026-12-10, leg D on the hip H1-H11): feel for both stops at a crawl, weigh what
# it carries, check the range against the CAD. Nothing swings: it touches each stop once, parks where the joint started
# (where it hung, limp) and switches off. The other hip motors stay OFF (limp) unless listed in --hold (held still).
HIP_FEEL = {
  # the CAD stops (leg/hip.py; deg in the joint's own sense, + = out / forward, from hanging (roll, pitch) or toe straight
  # ahead (yaw)); the motor's turn per joint turn from the CAD (unverified until a run shows it); N*m to hold it level
  # (None: no weight, the yaw); the absolute torque cap while it searches; damping for its inertia
  # tell: the stops are uneven enough to tell from them which way the motor turns it. Not the roll: -25 / +30 is 5 deg
  # apart, and the leg hangs a few deg off the CAD's zero (its weight sits outboard; the vice may lean), so a 5 deg lean
  # reads exactly like the motor turning the other way (sim, 2026-12-10). Watch which way it goes first instead.
  # yaw sign measured -1 on leg D (hip-record run 221, 2026-12-12: toe out, toward the M02 side, turns M01 negative;
  # its stops at motor -22.3 (out) / +48.6 (in), 70.9 apart, CAD 72; runs 215 / 218 agree once read the same way)
  # anywhere: the first search covers the whole range + 15 from wherever it starts (no weight to carry): run 226 began
  # 36 deg off straight, near the out stop, and 57 deg didn't reach the in stop. tell False: from a hand-set start the
  # stops can't say which way the motor turns it; hip-record (run 221) did
  "yaw": dict(stops=(-30.0, 42.0), ends=("in", "out"), sign=-1, amp=None, cap=2.0, kd=0.8, tell=False, anywhere=True),
  "roll": dict(stops=(-25.0, 30.0), ends=("in", "out"), sign=-1, amp=(3.0, 9.5), cap=7.5, kd=2.5, tell=False),
  "pitch": dict(stops=(-40.0, 80.0), ends=("back", "forward"), sign=-1, amp=(2.0, 7.0), cap=ABORT_TORQUE_HIP, kd=2.0, tell=True),
}
HIP_FEEL_KP = 30.0  # the searching spring (as leg D's hip: kp 10 would lag ~0.4 rad holding 4 N*m)
HIP_FEEL_HOLD_KP, HIP_FEEL_HOLD_KD = 40.0, 1.5  # a --hold motor holding still where it was
HIP_FEEL_HOLD_CAP = 4.0  # N*m: a held motor pushing harder than this means the leg is being forced: abort
HIP_FEEL_BRAKE_KD = {"pitch": 3.0, "roll": 3.0, "yaw": 0.8}  # STOP: the joint braked down (LEGD_BRAKE_KD), held ones kd 1.5
HIP_FEEL_EXTRA = 15.0  # deg: the first search may go this far past the CAD stop furthest from the start
HIP_FEEL_TOL = 10.0  # deg: the range between the stops must be within this of the CAD's
HIP_FEEL_FIT_RMS = 0.35  # N*m: the weight model must explain the creeps this well (leg D's LEGD_FIT_RMS)
HIP_FEEL_SURE = 6.0  # deg: the CAD's way round must fit the stops this much better than the other way to call it


class _HipFeel:
  """One hip motor creeping (spring HIP_FEEL_KP) with the --hold motors held still, all in one run2 loop."""

  def __init__(self, m: Motor, holders: list, spec: dict, rows: list, t_base: float, stats: dict):
    self.m, self.holders, self.spec, self.rows, self.t_base, self.stats = m, holders, spec, rows, t_base, stats
    self.hold_p = {}  # holder dev -> where it holds
    self.G = None

  def _legs(self, traj, torque_cap: float, grav=None, ramp=None) -> list:
    out = [{"m": self.m, "name": "mover", "traj": traj, "torque_cap": torque_cap, "abs_cap": self.spec["cap"],
            "tff_cap": self.spec["cap"], **({"grav": grav} if grav is not None else {})}]
    for h in self.holders:
      p = self.hold_p[h.dev]
      g = (lambda t, p=p: (p, 0.0, HIP_FEEL_HOLD_KP * ramp(t), HIP_FEEL_HOLD_KD * ramp(t), 0.0)) if ramp else \
          (lambda t, p=p: (p, 0.0, HIP_FEEL_HOLD_KP, HIP_FEEL_HOLD_KD, 0.0))
      out.append({"m": h, "name": f"hold{h.dev}", "traj": g, "torque_cap": HIP_FEEL_HOLD_CAP, "abs_cap": HIP_FEEL_HOLD_CAP})
    return out

  def go(self, traj, dur: float, tag: str, torque_cap: float, check=None, grav=None, ramp=None) -> None:
    run2(self._legs(traj, torque_cap, grav, ramp), dur, self.rows, tag, self.t_base, self.stats, check=check)

  def pos(self) -> float:
    return self.m.last[1]

  def creep(self, d: int, p_from: float, dist: float, tag: str, ff) -> tuple[float, float] | None:
    """Creep d * up to dist from p_from at KNEE_SEARCH_SPEED carrying ff(x) N*m: a torque rise (Rise) or a stall (as
    LegD.creep) is the stop: ease off there carrying what the creep needed just before; return (stop, that torque).
    None if no stop came within dist."""
    v, ta = KNEE_SEARCH_SPEED, LEGD_CREEP_RAMP
    t_move = dist / v + ta / 2
    det, st, hist = Rise(d), {"p": None, "hold": 0.0, "stalls": 0}, []
    w_s, frac, n_need = LEGD_STALL

    def along(t):
      if t < ta:
        return v * t * t / (2 * ta), v * t / ta
      return min(dist, v * (t - ta / 2)), (v if t < t_move else 0.0)

    def traj(t):
      x, s = along(t)
      x = p_from + d * x
      return x, d * s, HIP_FEEL_KP, self.spec["kd"], ff(x)

    def check(t, got):
      g = got[0]
      if g is None:
        return
      cmd_p = traj(t)[0]
      hist.append((t, g[1], d * g[3], cmd_p))
      rise, stall = det(g[3]), False
      if w_s + 0.05 <= t <= t_move:
        old = next((h for h in reversed(hist) if h[0] <= t - w_s), None)
        first = [h[2] for h in hist[:5]]
        if old is not None:
          told = d * (cmd_p - old[3])
          harder = d * g[3] - sum(first) / len(first) > LEGD_STALL_TQ
          st["stalls"] = st["stalls"] + 1 if d * (g[1] - old[1]) < frac * told and harder else 0
          stall = st["stalls"] >= n_need
      if rise or stall:
        before = [h[2] for h in hist if t - 2 * w_s <= h[0] <= t - w_s - 0.1] or [hist[0][2]]
        st["p"], st["hold"] = g[1], d * sum(before) / len(before)
        raise _Found()
      if t > t_move + 1.0:
        raise _Found()

    try:
      self.go(traj, t_move + 2.0, tag, self.spec["cap"], check=check)
    except _Found:
      pass
    if st["p"] is None:
      return None
    p, hold = st["p"], st["hold"]
    self.go(lambda t: (p, 0.0, HIP_FEEL_KP, self.spec["kd"], hold), 0.3, "ease", self.spec["cap"])
    return p, hold

  def move(self, x0: float, x1: float, tag: str, ff, torque_cap: float, grav=None, v: float = 2 * KNEE_SEARCH_SPEED) -> None:
    """Trapezoid x0 -> x1 at v (KNEE_ACC), feed-forward ff(x); stops if the mover falls LEGD_MOVE_LAG behind."""
    dur = trapezoid(0.0, x0, x1, v, KNEE_ACC)[2]

    def traj(t):
      x, vx, _ = trapezoid(t, x0, x1, v, KNEE_ACC)
      return x, vx, HIP_FEEL_KP, self.spec["kd"], ff(x)

    def lag(t, got):
      if got[0] is not None and abs(got[0][1] - traj(t)[0]) > LEGD_MOVE_LAG:
        raise Abort(f"{math.degrees(abs(got[0][1] - traj(t)[0])):.0f} deg behind where it should be, pushing "
                    f"{got[0][3]:+.2f} N*m: something in the way")
    self.go(traj, dur + 0.3, tag, torque_cap, check=lag, grav=grav)

  def soften(self, p: float, ff) -> None:
    def traj(t):
      k = max(0.0, 1.0 - t)
      return p, 0.0, HIP_FEEL_KP * k, self.spec["kd"] * k, ff(p) * k
    self.go(traj, 1.0, "soften", self.spec["cap"], ramp=lambda t: max(0.0, 1.0 - t))


def hip_feel_sides(spec: dict, stops: tuple, ref: float) -> dict:
  """The measured stops (motor positions) in the joint's own sense, from ref (where it hangs; the yaw: where it started),
  read with the CAD's motor direction and the other way round: which fits the CAD stops better, and by how much."""
  lo, hi = spec["stops"]
  out = {}
  for name, s in (("cad", spec["sign"]), ("flipped", -spec["sign"])):
    a, b = sorted(math.degrees(s * (p - ref)) for p in stops)
    out[name] = (a, b, abs(a - lo) + abs(b - hi))
  return out


def cmd_hip_feel(m: Motor, holders: list, args) -> int:
  """One joint of the new hip (--joint yaw | roll | pitch, the motor --id): feel for both stops and weigh it.

  1. The joint's motor (and any --hold motors: held still where they are) on, gains ramped up holding still. The
     joint starts where it hangs (roll, pitch: it was limp) or where it was left (yaw: set the toe straight ahead).
  2. Creep toward the CAD's nearer stop (the way the CAD says the motor turns it) at 8.6 deg/s until a stop (a torque
     rise over the trend, or the joint stalling): up to the CAD stop furthest from the start + 15 deg. Ease off, back
     away --margin.
  3. Creep the other way across the whole range to the other stop: up to the CAD range + 10 deg past the first stop.
     Ease off, back away --margin.
  4. Roll / pitch: the weight from the two creeps (one each way, so friction separates from weight) must be in the
     expected band and explain the creep torque; the range must be within 10 deg of the CAD's; which stop is which
     (the CAD's motor direction, or the other way round) from where they lie around the hanging point (the yaw: the start).
  5. Back to where it hangs (roll / pitch: carrying its weight; the yaw: the start), soften over 1 s, all off.
  After an abort (not a fault or silence) a heavy joint is carried back to where it hung before switching off; STOP
  brakes it down instead (and the held motors with it), as does a carry-down that fails."""
  spec = HIP_FEEL.get(args.joint)
  margin_lo, margin_hi = (math.radians(x) for x in KNEE_MARGIN_DEG)
  if spec is None or not (margin_lo - 1e-9 <= args.margin <= margin_hi + 1e-9) or any(h.dev == m.dev for h in holders) \
     or len({h.dev for h in holders}) != len(holders) or len(holders) > 3:
    print(f"refused: joint {args.joint} ({', '.join(HIP_FEEL)}), margin {args.margin} rad ({margin_lo:.3f}..{margin_hi:.3f}), "
          f"hold {[h.dev for h in holders]} (at most 3, not the joint's own motor {m.dev}, no repeats)")
    return 2
  deg, rad = math.degrees, math.radians
  lo, hi = spec["stops"]
  heavy = spec["amp"] is not None
  rows, stats = Rows(), {}
  t_base = time.monotonic()
  F = _HipFeel(m, holders, spec, rows, t_base, stats)
  st = {"p0": None, "G": None}
  RESULT.update(joint=args.joint, hold=[h.dev for h in holders], cad_stops_deg=[lo, hi], cad_sign=spec["sign"])
  try:
    for mm in [m] + holders:
      set_timeout(mm, args.ticks)
    # one after another, every motor already on fed a limp command meanwhile: enabled back to back, the first would sit
    # silent past its canTimeout while three held motors came on, and switch itself off (the sim, 2026-12-12: the pitch
    # holding 3, 6 and 1)
    fbs = _enable_fed([m] + holders)
    if not fbs or fbs[0] is None:
      raise Abort("no feedback after enable")
    for h, fbh in zip(holders, fbs[1:] + [None] * len(holders)):
      if fbh is None:
        raise Abort(f"motor {h.dev} (held): no feedback after enable")
      F.hold_p[h.dev] = fbh[1]
    fb = fbs[0]
    p0 = st["p0"] = fb[1]
    reach = rad(((hi - lo) if spec.get("anywhere") else max(abs(lo), abs(hi))) + HIP_FEEL_EXTRA)  # first search, from the start
    span = rad(hi - lo + HIP_FEEL_TOL)  # second search, from the first stop
    if abs(p0) + reach + 0.1 > at.RS01_POS:
      raise Abort(f"the motor's position count is {p0:+.2f} rad, too near its +-{at.RS01_POS:.2f} limit for a "
                  f"{deg(reach):.0f} deg search: power the motor off and on, then start again")
    F.go(lambda t: (p0, 0.0, HIP_FEEL_KP * min(1.0, t), spec["kd"] * min(1.0, t), 0.0), 1.0, "ramp", spec["cap"],
         ramp=lambda t: min(1.0, t))
    d1 = -spec["sign"] if abs(lo) <= abs(hi) else spec["sign"]  # toward the CAD's nearer stop first (less weight to carry)
    near = spec["ends"][0] if abs(lo) <= abs(hi) else spec["ends"][1]
    RESULT.update(first_dir=d1, first_toward=near)
    print(f"{args.joint}: start at {deg(p0):+.1f} deg (motor count); CAD stops {lo:+.0f} {spec['ends'][0]} / {hi:+.0f} "
          f"{spec['ends'][1]} (range {hi - lo:.0f}); feeling for them at {deg(KNEE_SEARCH_SPEED):.1f} deg/s"
          + (f"; holding motor(s) {', '.join(str(h.dev) for h in holders)} still" if holders else "")
          + f". First motor {d1:+d}: if the motor turns it the CAD's way the leg goes {near.upper()} first", flush=True)
    stops, holds = {}, {}
    p_from, ff0 = p0, (lambda x: 0.0)
    for d, dist in ((d1, reach), (-d1, span - args.margin)):  # the second: the CAD range + 10 deg past the first stop
      found = F.creep(d, p_from, dist, f"search{d:+d}", ff0)
      if found is None:
        raise Abort(f"no stop turning {d:+d} within {deg(dist):.0f} deg: is everything bolted up, the stop blocks on? "
                    f"(or the {args.joint} is free to turn further than the CAD says)")
      stops[d], holds[d] = found
      print(f"  stop {d:+d} at {deg(found[0] - p0):+.1f} deg from the start, holding {found[1]:+.2f} N*m there", flush=True)
      p_from = found[0] - d * args.margin
      F.move(found[0], p_from, "back", lambda x, h=found[1]: h, spec["cap"])
      sn = math.sin(found[0] - p0)
      if heavy and abs(sn) > 0.15:  # the second creep carries a pendulum hanging at the start, as heavy as the first stop says
        A = max(-spec["cap"], min(spec["cap"], found[1] / sn))
        ff0 = Gravity(A * math.cos(p0), -A * math.sin(p0))
      else:
        ff0 = lambda x, h=found[1]: h
    p_a, p_b = stops[-1], stops[+1]
    rng = deg(p_b - p_a)
    RESULT.update(stop_neg_deg=round(deg(p_a - p0), 2), stop_pos_deg=round(deg(p_b - p0), 2), range_deg=round(rng, 2),
                  cad_range_deg=hi - lo, hold_neg_nm=round(holds[-1], 3), hold_pos_nm=round(holds[+1], 3))
    print(f"range between the stops {rng:.1f} deg (CAD {hi - lo:.0f})", flush=True)
    problems = []
    ref, ff, park = p0, (lambda x: 0.0), p0
    if heavy:
      sm = [(r[8], d, r[10]) for tag, d in (("search+1:mover", 1.0), ("search-1:mover", -1.0))
            for sel in [[r for r in rows if r[0] == tag]] for r in sel[GRAV_FIT_SKIP:len(sel) - GRAV_FIT_SKIP]]
      try:
        G, rms, fric, n = _fit_sin(sm)
      except Abort as e:  # too little travel to tell weight from friction (stops found early): park where it started
        G, rms, fric, n = Gravity(), float("inf"), 0.0, len(sm)
        problems.append(f"couldn't weigh it ({e})")
      hang = G.hang((p_a + p_b) / 2) if n and rms < float("inf") else p0
      RESULT.update(weight_level_nm=round(G.amp, 3), weight_fit_rms=round(rms, 3) if rms < float("inf") else None,
                    friction_nm=round(fric, 3), hang_deg=round(deg(hang - p0), 2), fit_samples=n)
      if rms < float("inf"):
        print(f"weight: {G.amp:.2f} N*m to hold it level (expected {spec['amp'][0]:g}..{spec['amp'][1]:g}); it hangs at "
              f"{deg(hang - p0):+.1f} deg from the start; friction {fric:.2f} N*m; the model explains the creeps to {rms:.2f} N*m "
              f"RMS ({n} samples)", flush=True)
      good = rms <= HIP_FEEL_FIT_RMS and p_a - rad(5) <= hang <= p_b + rad(5)
      if rms < float("inf") and not spec["amp"][0] <= G.amp <= spec["amp"][1]:
        problems.append(f"weight {G.amp:.2f} N*m held level, expected {spec['amp'][0]:g}..{spec['amp'][1]:g}")
      if HIP_FEEL_FIT_RMS < rms < float("inf"):
        problems.append(f"the weight model misses the creeps by {rms:.2f} N*m RMS (> {HIP_FEEL_FIT_RMS}): something drags or catches")
      if not p_a - rad(5) <= hang <= p_b + rad(5):
        problems.append(f"the fitted hanging point ({deg(hang - p0):+.0f} deg) is outside the stops")
      if good:
        st["G"], ref, ff = G, hang, G
        park = min(max(hang, p_a + args.margin), p_b - args.margin)
      else:  # don't trust the model to park: back where it hung, carrying what the creeps carried there
        k = [r[10] for r in rows if r[0].startswith("search") and r[0].endswith(":mover") and abs(r[8] - p0) < rad(3)]
        h0 = sum(k) / len(k) if k else 0.0
        ff = lambda x, h0=h0: h0
    sides = hip_feel_sides(spec, (p_a, p_b), ref)
    (ca, cb, ce), (fa, fb_, fe) = sides["cad"], sides["flipped"]
    way = ("cad" if ce + HIP_FEEL_SURE <= fe else "flipped" if fe + HIP_FEEL_SURE <= ce else "unsure") if spec["tell"] else "watch"
    RESULT.update(stops_cad_way_deg=[round(ca, 1), round(cb, 1)], stops_flipped_deg=[round(fa, 1), round(fb_, 1)],
                  cad_way_err_deg=round(ce, 1), flipped_err_deg=round(fe, 1), turns=way)
    a_end, b_end = spec["ends"]
    if way == "watch" and not heavy:  # the yaw: its direction is hip-record's (run 221); the start is wherever it was left
      print(f"which way: motor {spec['sign']:+d} = {b_end} (measured by hand, hip-record); it went "
            f"{spec['ends'][0] if d1 == -spec['sign'] else spec['ends'][1]} first", flush=True)
    else:
      print(f"from {'where it hangs' if heavy else 'the start'}: read the CAD's way (motor {spec['sign']:+d} = {b_end}) the stops are "
            f"{ca:+.0f} {a_end} / {cb:+.0f} {b_end} (CAD {lo:+.0f} / {hi:+.0f}, off by {ce:.0f} deg in all); the other way round "
            f"{fa:+.0f} / {fb_:+.0f} (off by {fe:.0f}): "
            + {"cad": f"motor {spec['sign']:+d} turns it {b_end}, as the CAD says",
               "flipped": f"the motor turns the OTHER way: motor {-spec['sign']:+d} turns it {b_end} (tell Claude before any walk)",
               "unsure": "too close to tell which way the motor turns it" + ("" if heavy else " (was the toe straight ahead at the start?)"),
               "watch": f"these stops are too even to tell which way the motor turns it: which way did the leg go FIRST? "
                        f"({spec['ends'][0] if d1 == -spec['sign'] else spec['ends'][1]} = the CAD's way)"}[way],
            flush=True)
    if way == "flipped":
      problems.append(f"the motor turns the {args.joint} the other way from the CAD (motor {-spec['sign']:+d} = {b_end}): "
                      "fine for this test, but tell Claude before any walk")
    if abs(rng - (hi - lo)) > HIP_FEEL_TOL:
      problems.append(f"range {rng:.0f} deg, CAD {hi - lo:.0f}: " + ("something stops it early (rubbing, a cable, a screw head?)"
                                                                     if rng < hi - lo else "a stop is missing or loose"))
    # 5. park (carrying its weight) where it hangs, soften, off
    edge = min(max(park, p_a + args.margin), p_b - args.margin)
    F.move(F.pos(), edge, "park", ff, spec["cap"], grav=st["G"])
    if abs(park - edge) > 1e-6:
      F.move(edge, park, "park", ff, spec["cap"], grav=st["G"], v=KNEE_SEARCH_SPEED)
    F.soften(park, ff)
    RESULT.update(park_deg=round(deg(park - p0), 2), problems=problems, missed=dict((k, v) for k, v in stats.items() if k.startswith("missed")))
    for p in problems:
      print(f"CHECK: {p}", flush=True)
    print(f"result: {args.joint} stops {deg(p_a - p0):+.1f} / {deg(p_b - p0):+.1f} deg from the start (range {rng:.1f}, "
          f"CAD {hi - lo:.0f}); " + ("all checks passed" if not problems else f"{len(problems)} check(s) failed"), flush=True)
    return 0 if not problems else 1
  except Abort as e:
    STOP["braking"] = True  # this is the stop: pressing STOP now changes nothing
    brake_items = [("mover", m, HIP_FEEL_BRAKE_KD[args.joint], spec["cap"])] + \
                  [(f"hold{h.dev}", h, HIP_FEEL_HOLD_KD, HIP_FEEL_HOLD_CAP) for h in holders]
    if str(e).startswith("signal"):  # STOP: a brake, not a power off (the builder, 2026-12-12)
      _brake(brake_items, rows, t_base, stats)
    elif heavy and st["p0"] is not None and m.last is not None \
       and "fault" not in str(e) and "no feedback" not in str(e):
      home = st["G"].hang(m.last[1]) if st["G"] is not None else st["p0"]
      p = m.last[1]
      if abs(p - home) > rad(5):
        print(f"  carrying the leg {abs(deg(home - p)):.0f} deg back to where it hung before switching off", flush=True)
        G = st["G"]
        if G is None:  # a pendulum hanging at home, holding what the motor held just now
          recent = sorted(r[10] for r in rows[-30:] if r[0].endswith(":mover")) or [0.0]
          held, sn = recent[len(recent) // 2], math.sin(p - home)
          A = max(-spec["cap"], min(spec["cap"], held / sn)) if abs(sn) > 0.15 else 0.0
          G = Gravity(A * math.cos(home), -A * math.sin(home))
        try:
          F.move(p, home, "let-down", G, spec["cap"], v=KNEE_SEARCH_SPEED)
          F.soften(home, G)
        except Exception as e2:  # never just let go of a raised leg
          _say(f"  (lowering stopped: {e2}); braking instead")
          _brake(brake_items, rows, t_base, stats)
    raise
  finally:
    for h in holders:
      fbh = h.disable()
      print(f"held motor {h.dev} disabled. last: {fmt_fb(fbh or h.last)}")
    if args.save and rows:
      save(rows, args.save)


# --- hip-record: the new hip moved by hand, read only (2026-12-12, the builder: "like we did before with the free motion
# hand held"). No motor is ever switched on. It tells the builder one move at a time (toe in, toe out, foot out, foot in,
# leg forward, leg back, each to its stop and held there) and reads every hip motor ~20 times a second: which way each
# motor turns its joint (the roll's can't be told from hip-feel's stops), where the stops really are, and whether each
# joint's motor turns with it at all (H3 not screwed to H1 / H2 left M06 turning nothing: leg D, 2026-12-12).
HIP_RECORD_STILL = (1.0, math.radians(0.6))  # held this still (rad, max - min) this long (s) = held there
HIP_RECORD_HANG = (1.5, math.radians(0.6))  # the same, every motor, for "let it hang"
HIP_RECORD_REACH = 0.5  # a held stop counts once the joint is this share of the CAD's way to it (and >= MIN_MOVE)
HIP_RECORD_MIN_MOVE = math.radians(8.0)
HIP_RECORD_STEP_S = (10.0, 120.0)  # s allowed for each move (--step-seconds)
HIP_RECORD_HANG_S = 30.0  # s allowed for the leg to settle
HIP_RECORD_SAY = 2.0  # s between progress lines
HIP_RECORD_STRAY = math.radians(10.0)  # another hip motor turning this much during a move is worth a mention
HIP_RECORD_STEPS = (  # (joint or None = let it settle, the CAD's end it goes to (+1 / -1), what the builder does)
  # Directions by the leg itself, not the room (2026-12-12: the builder faces the leg, not its side as the first
  # wording assumed): OUT = the side M02 (the pitch motor) is on, IN = the other side; FORWARD = the way the toe points.
  (None, 0, "let the leg HANG still, the toe roughly straight ahead (anywhere between its stops is fine), hands off"),
  ("yaw", -1, "YAW: turn the toe IN (away from the M02 side) until it stops, and HOLD it there"),
  ("yaw", +1, "YAW: now turn the toe OUT (toward the M02 side) until it stops, and HOLD it there"),
  (None, 0, "set the toe STRAIGHT ahead again and let go"),
  ("roll", +1, "ROLL: push the foot OUT, sideways toward the M02 side, until it stops, and HOLD it there"),
  ("roll", -1, "ROLL: now push the foot IN, sideways away from the M02 side, until it stops, and HOLD it there"),
  (None, 0, "let the leg HANG (let go)"),
  ("pitch", +1, "PITCH: lift the leg FORWARD (the way the toe points) until it stops, and HOLD it there"),
  ("pitch", -1, "PITCH: now swing it BACK (the heel's way) until it stops, and HOLD it there"),
  (None, 0, "let the leg HANG (let go): the last step"),
)
HIP_RECORD_ONE = {  # --joint yaw / roll / pitch (or auto: the joint --id turns): one joint per run, from its motor's page.
  # It ends after the second move: the yaw has nothing turning it back to straight (run 215: the toe stayed at its out
  # stop and the old full run waited, saying nothing, for it to come back)
  "yaw": HIP_RECORD_STEPS[0:3],
  "roll": ((None, 0, "let the leg HANG still, hands off"),) + HIP_RECORD_STEPS[4:6],
  "pitch": ((None, 0, "let the leg HANG still, hands off"),) + HIP_RECORD_STEPS[7:9],
}
HIP_RECORD_END = {"yaw": "done: let go of the toe (it can stay where it is)", "roll": "done: let the leg back down gently",
                  "pitch": "done: let the leg back down gently (don't let it drop from the front stop)"}


def cmd_hip_record(joints: dict, knee: "Motor | None", args) -> int:
  """The hip moved by hand, read only: joints = {"yaw": M01, "roll": M06, "pitch": M02}; knee (M03) read along, if given.
  args.joint: one joint (yaw / roll / pitch; auto = the one args.id turns: run from its motor's page) or all three.
  One instruction at a time (HIP_RECORD_ONE / HIP_RECORD_STEPS); a move counts once the joint is held still at least halfway to the CAD's
  stop (or, when --step-seconds runs out, the furthest it got). Each joint's reference is where it settled just before
  its moves (the yaw: the toe straight; roll and pitch: hanging). Afterwards, per joint: which way its motor turns it
  (the CAD's way or the other way round), the two stops from the reference against the CAD's, and the range."""
  deg = math.degrees
  motors = [joints["yaw"], joints["roll"], joints["pitch"]] + ([knee] if knee is not None else [])
  devs = [m.dev for m in motors]
  if not (HIP_RECORD_STEP_S[0] <= args.step_seconds <= HIP_RECORD_STEP_S[1]) or len(set(devs)) != len(devs):
    print(f"refused: step seconds {args.step_seconds} ({HIP_RECORD_STEP_S[0]:g}..{HIP_RECORD_STEP_S[1]:g}), motors {devs} "
          f"(yaw, roll, pitch{', knee' if knee is not None else ''}: all different)")
    return 2
  which = getattr(args, "joint", "all")
  if which == "auto":
    which = next((j for j in joints if joints[j].dev == getattr(args, "id", None)), None)
    if which is None:
      print(f"refused: motor {getattr(args, 'id', None)} is none of the hip motors (yaw {joints['yaw'].dev}, roll "
            f"{joints['roll'].dev}, pitch {joints['pitch'].dev}): run it from one of their pages, or pick the joint")
      return 2
  steps = HIP_RECORD_STEPS if which == "all" else HIP_RECORD_ONE[which]
  recorded = ("yaw", "roll", "pitch") if which == "all" else (which,)
  name = {joints[j].dev: j for j in joints}
  if knee is not None:
    name[knee.dev] = "knee"
  rows, t_base = Rows(), time.monotonic()
  st = {"missed": 0, "step": "start"}

  def sample() -> tuple[float, dict]:
    """Every motor's position (rad), read once each; a motor silent 20 times in a row stops the recording."""
    while True:
      t0 = time.monotonic()
      got = {m.dev: _read_pos(m) for m in motors}
      silent = [d for d, p in got.items() if p is None]
      if not silent:
        st["missed"] = 0
        t = time.monotonic() - t_base
        for d, p in got.items():
          rows.append((f"{st['step']}:M{d:02d}", t, p, 0.0, 0.0, 0.0, 0.0, t, p, 0.0, 0.0, 0.0))
        time.sleep(max(0.0, 0.05 - (time.monotonic() - t0)))
        return t, got
      st["missed"] += 1
      if st["missed"] > 20:
        raise Abort(f"motor {silent[0]} ({name[silent[0]]}) stopped answering position reads: plugged in and powered?")

  for m in motors:  # every motor answers before anything starts
    if _read_pos(m) is None:
      raise Abort(f"motor {m.dev} ({name[m.dev]}) doesn't answer: plugged in, powered, the right CAN id?")

  def settle(text: str, back: tuple | None = None) -> dict:
    """Wait (up to HIP_RECORD_HANG_S) for every motor to hold still HIP_RECORD_HANG[0] s; their mean positions there.
    back = (motor id, where it started): that joint must also be back within HIP_RECORD_STRAY of it (let go, not still
    held at its last stop)."""
    print(f">>> {text}", flush=True)
    win, t0, last_say = [], None, None
    while True:
      t, got = sample()
      t0 = t if t0 is None else t0
      last_say = t if last_say is None else last_say
      win = [w for w in win if w[0] >= t - HIP_RECORD_HANG[0]] + [(t, got)]
      moving = [d for d in devs if max(w[1][d] for w in win) - min(w[1][d] for w in win) > HIP_RECORD_HANG[1]]
      off = None if back is None else got[back[0]] - back[1]
      if win[-1][0] - win[0][0] >= 0.95 * HIP_RECORD_HANG[0] and not moving and (off is None or abs(off) <= HIP_RECORD_STRAY):
        print("    still: going on", flush=True)
        return {d: sum(w[1][d] for w in win) / len(win) for d in devs}
      if t - last_say >= HIP_RECORD_SAY:  # say what it's waiting for (run 215 waited 28 s without a word)
        last_say = t
        if off is not None and abs(off) > HIP_RECORD_STRAY:
          what = "the toe" if name[back[0]] == "yaw" else f"the {name[back[0]]}"
          print(f"    waiting: {what} is {math.degrees(off):+.0f} deg from where it started: bring it back within "
                f"{math.degrees(HIP_RECORD_STRAY):.0f} and let go ({HIP_RECORD_HANG_S - (t - t0):.0f} s left)", flush=True)
        elif moving:
          print(f"    waiting: still moving ({', '.join(f'{name[d]} {d}' for d in moving)}): hands off "
                f"({HIP_RECORD_HANG_S - (t - t0):.0f} s left)", flush=True)
      if t - t0 > HIP_RECORD_HANG_S:
        print("    (it never settled" + ("" if back is None else f" back near where the {name[back[0]]} started") +
              ": going on from here)", flush=True)
        return dict(got)

  def held(j: str, way: int, ref: dict, text: str, prev: float | None) -> dict:
    """One move: wait until the joint's motor is held still far enough (or time runs out). The first move counts held
    at least halfway to the CAD's stop from ref (where it settled). The second (prev: where the first was held) counts
    held at least half the CAD's range from the first stop, back the other way: the start can be anywhere, even at a
    stop (run 218: the toe started 2 deg from its out stop and the old rule, the other side of the start, never came)."""
    m = joints[j]
    lo, hi = HIP_FEEL[j]["stops"]
    if prev is None:
      base, dirn = ref[m.dev], None
      need = max(HIP_RECORD_MIN_MOVE, HIP_RECORD_REACH * math.radians(abs(hi if way > 0 else lo)))
    else:
      base = prev
      dirn = None if abs(prev - ref[m.dev]) < HIP_RECORD_MIN_MOVE else (-1 if prev > ref[m.dev] else 1)
      need = max(HIP_RECORD_MIN_MOVE, HIP_RECORD_REACH * math.radians(hi - lo))
    print(f">>> {text}", flush=True)
    win, t0, far, last_say, stray = [], None, 0.0, -1e9, {d: 0.0 for d in devs}
    while True:
      t, got = sample()
      t0 = t if t0 is None else t0
      p = got[m.dev]
      win = [w for w in win if w[0] >= t - HIP_RECORD_STILL[0]] + [(t, p)]
      ok_side = dirn is None or (p - base) * dirn > 0
      if abs(p - base) > abs(far) and ok_side:
        far = p - base
      for d in devs:
        stray[d] = max(stray[d], abs(got[d] - ref[d]))
      if t - last_say >= HIP_RECORD_SAY:
        print(f"    {j} motor ({m.dev}) {deg(p - ref[m.dev]):+6.1f} deg from where it started", flush=True)
        last_say = t
      still = win[-1][0] - win[0][0] >= 0.95 * HIP_RECORD_STILL[0] and max(w[1] for w in win) - min(w[1] for w in win) <= HIP_RECORD_STILL[1]
      if still and abs(p - base) >= need and ok_side:
        at_ = sum(w[1] for w in win) / len(win)
        print(f"    got it: motor {m.dev} turned {deg(at_ - ref[m.dev]):+.1f} deg" +
              ("" if prev is None else f" ({deg(abs(at_ - prev)):.1f} from the first stop)"), flush=True)
        return {"p": at_, "held": True, "stray": stray}
      if t - t0 > args.step_seconds:
        print(f"    time's up: the furthest it went was {deg(base + far - ref[m.dev]):+.1f} deg", flush=True)
        return {"p": base + far, "held": False, "stray": stray}

  problems, res = [], {}
  try:
    print(f"READ ONLY: no motor is switched on (all limp). Hip motors: yaw {joints['yaw'].dev}, roll {joints['roll'].dev}, "
          f"pitch {joints['pitch'].dev}" + (f", knee {knee.dev} (read along)" if knee is not None else "") +
          (". All three joints" if which == "all" else f". Recording the {which} (motor {joints[which].dev})") +
          f"; one move at a time, {args.step_seconds:.0f} s for each.", flush=True)
    ref, got_, last = None, {}, None
    for i, (j, way, text) in enumerate(steps):
      st["step"] = f"{i}-{j or 'settle'}{'' if not way else ('+' if way > 0 else '-')}"
      if j is None:
        ref = settle(text, None if last is None else (joints[last].dev, got_[last]["ref"][joints[last].dev]))
        continue
      last = j
      if j not in got_:  # the joint's reference: where everything settled just before its first move
        got_[j] = {"ref": ref}
      got_[j][way] = held(j, way, got_[j]["ref"], text, got_[j][-way]["p"] if -way in got_[j] else None)
    if which != "all":
      print(f">>> {HIP_RECORD_END[which]}", flush=True)
    for j in recorded:
      g, m, spec = got_[j], joints[j], HIP_FEEL[j]
      r0 = g["ref"][m.dev]
      d_neg, d_pos = g[-1]["p"] - r0, g[+1]["p"] - r0
      lo, hi = spec["stops"]
      a_end, b_end = spec["ends"]
      moved = max(abs(d_neg), abs(d_pos), abs(d_pos - d_neg))
      out = {"ref_motor_deg": round(deg(r0), 2), "held": [g[-1]["held"], g[+1]["held"]],
             "motor_moves_deg": [round(deg(d_neg), 1), round(deg(d_pos), 1)]}
      if moved < HIP_RECORD_MIN_MOVE:
        other = max((d for d in devs if d != m.dev), key=lambda d: max(g[w]["stray"][d] for w in (-1, 1)))
        o_deg = deg(max(g[w]["stray"][other] for w in (-1, 1)))
        hint = " (is H3 screwed to H1 and H2? HIP_ASSEMBLY.md step 6 / 8)" if j == "roll" else ""
        problems.append(f"the {j} motor ({m.dev}) hardly turned ({deg(moved):.0f} deg) while the {j} was moved"
                        + (f"; motor {other} ({name[other]}) turned {o_deg:.0f}: ids mixed up?" if o_deg >= deg(HIP_RECORD_STRAY) else
                           f": is it connected to the leg{hint}, or was the {j} not moved?"))
        out["turns"] = "not moved"
      elif abs(d_pos - d_neg) < HIP_RECORD_MIN_MOVE:
        problems.append(f"{j}: the two moves ended {deg(abs(d_pos - d_neg)):.0f} deg apart on motor {m.dev}: "
                        f"was it moved {a_end} and then {b_end}?")
        out["turns"] = "unclear"
      else:
        sign = 1 if d_pos > d_neg else -1  # the motor's turn per joint turn (+ = the CAD's + end)
        a, b = deg(sign * d_neg), deg(sign * d_pos)
        rng = b - a
        # where the CAD's zero (straight / hanging) is by the two stops, and how far from it the start was
        z = 0.5 * ((g[-1]["p"] - sign * math.radians(lo)) + (g[+1]["p"] - sign * math.radians(hi)))
        start = deg(sign * (r0 - z))
        out.update(turns="cad" if sign == spec["sign"] else "flipped", motor_sign=sign, stops_deg=[round(a, 1), round(b, 1)],
                   range_deg=round(rng, 1), cad_stops_deg=[lo, hi], cad_range_deg=hi - lo,
                   stop_motor_deg=[round(deg(g[-1]["p"]), 1), round(deg(g[+1]["p"]), 1)],
                   cad_zero_motor_deg=round(deg(z), 1), start_from_cad_zero_deg=round(start, 1))
        print(f"{j}: motor {m.dev} turns {sign:+d} for {b_end} ({'as the CAD says' if sign == spec['sign'] else 'the OTHER way from the CAD'}); "
              f"stops {a:+.1f} {a_end} / {b:+.1f} {b_end} from where it started (CAD {lo:+.0f} / {hi:+.0f} from "
              f"{'straight' if j == 'yaw' else 'hanging'}); range {rng:.1f} deg (CAD {hi - lo:.0f}); by the stops, the start was "
              f"{start:+.0f} deg from {'straight' if j == 'yaw' else 'the CADs hanging'}" +
              ("" if all(out["held"]) else " (a move wasn't held at its stop)"), flush=True)
        if sign != spec["sign"]:
          problems.append(f"the {j} motor ({m.dev}) turns it the other way from the CAD (motor {sign:+d} = {b_end}): "
                          "fine by hand, but tell Claude before hip-feel or any walk")
        if abs(rng - (hi - lo)) > HIP_FEEL_TOL:
          problems.append(f"{j} range {rng:.0f} deg, CAD {hi - lo:.0f}: " + (
            "something stops it early (rubbing, a cable, a screw head?) or it wasn't pushed all the way" if rng < hi - lo
            else "a stop is missing or loose"))
      for w in (-1, 1):
        for d in devs:
          if d != m.dev and name[d] != "knee" and g[w]["stray"][d] >= HIP_RECORD_STRAY:
            print(f"    (note: the {name[d]} motor ({d}) turned {deg(g[w]['stray'][d]):.0f} deg during the {j} move)", flush=True)
      res[j] = out
    RESULT.update(joint=which, joints=res, problems=problems, missed=st["missed"], samples=len(rows) // max(1, len(motors)))
  finally:
    if args.save and rows:
      save(list(rows), args.save)
  for p in problems:
    print(f"CHECK: {p}", flush=True)
  print("result: " + (("every hip joint turns its motor" if which == "all" else f"the {which} turns its motor") +
                      ", the stops where the CAD has them" if not problems
                      else f"{len(problems)} check(s) to look at"), flush=True)
  return 0 if not problems else 1


def cmd_bus_test(motors: list, args) -> int:
  """How fast the bus answers with several motors: every motor switched on with no spring and no torque (kp 0, kd 0.5,
  so nothing moves: the leg rests on its stop), then MIT commands exchanged at each --rates for --seconds, first one
  serial write per motor (what the walk did in run 144), then all motors in one write. With more than two motors (leg D,
  2026-12-07): in pairs first (each pair's replies before the next pair goes: leg-walk4's way), then all in one write,
  then one by one; a motor that goes silent (runs 157 / 159: the 4th of a burst) is recorded for that way of sending,
  everything is switched on again (still kp 0) and the next way is tried. Per motor: the share of ticks
  without its reply in time (90% of the period, at most 8 ms) and the reply times (from the tick's start). Run 144: the
  hip answered in 2.2 ms, the knee (sent second) in 4.3, and in 12% of ticks both came late."""
  rates = [float(x) for x in args.rates.split(",")]
  if not (rates and all(10 <= r <= BUS_RATES_CAP for r in rates) and 0.5 <= args.seconds <= 10 and len(motors) >= 1):
    print(f"refused: rates {args.rates} (10..{BUS_RATES_CAP:g} Hz), seconds {args.seconds} (0.5..10), motors {len(motors)}")
    return 2
  try:
    return _bus_test(motors, rates, args)
  finally:
    for m in motors[1:]:  # main() switches off the first
      m.disable()


def _bus_test(motors: list, rates: list, args) -> int:
  p0 = {}
  for m in motors:
    set_timeout(m, args.ticks)
  for m in motors:
    fb = m.enable()
    if fb is None:
      raise Abort(f"id {m.dev}: no feedback after enable")
    p0[m.dev] = fb[1]
  print(f"motors {', '.join(str(m.dev) for m in motors)} on with kp 0, kd {BUS_KD} (nothing driven); "
        f"{args.seconds:g} s per rate and way of sending", flush=True)
  table = []
  ways = ("pairs", "together", "one by one") if len(motors) > 2 else ("one by one", "together")
  for rate in rates:
    for way in ways:
      together = way == "together"
      period = 1.0 / rate
      wait = min(0.008, 0.9 * period)
      lat = {m.dev: [] for m in motors}
      miss = {m.dev: 0 for m in motors}
      last = {m.dev: time.monotonic() for m in motors}
      ticks, t0 = 0, time.monotonic()
      cpu0 = time.process_time() if hasattr(time, "process_time") else None  # the Pi's share of one core this rate took
      bus = motors[0].bus
      err0 = (dict(bus.errors), bus.tx_lost) if hasattr(bus, "health") else None  # SocketCAN: error frames, no room
      nxt = t0
      lost = None
      while time.monotonic() - t0 < args.seconds and lost is None:
        cmds = [(p0[m.dev], 0.0, 0.0, BUS_KD, 0.0) for m in motors]
        t_cmd = time.monotonic()
        if together:
          send_all(motors, cmds)
          got = poll_all(motors, t_cmd + wait)
        elif way == "pairs":
          got = []
          for i in range(0, len(motors), 2):
            send_all(motors[i:i + 2], cmds[i:i + 2])
            got += poll_all(motors[i:i + 2], min(t_cmd + 0.9 * period, time.monotonic() + 0.008))
        else:
          for m, c in zip(motors, cmds):
            m.mit(*c)
          got = poll_all(motors, t_cmd + wait)
        ticks += 1
        now = time.monotonic()
        for m, g in zip(motors, got):
          if g is None:
            miss[m.dev] += 1
            if now - max(last[m.dev], m.bus.__dict__.get("heard", {}).get(m.dev, 0.0)) > 0.5:
              if len(motors) <= 2:
                raise Abort(f"id {m.dev}: nothing heard for 0.5 s")
              lost = m.dev
              break
            continue
          last[m.dev] = now
          lat[m.dev].append((g[0] - t_cmd) * 1000.0)
          if g[6]:
            raise Abort(f"id {m.dev}: fault {g[6]}")
          if abs(g[1] - p0[m.dev]) > BUS_MOVE_ABORT:
            raise Abort(f"id {m.dev} moved {math.degrees(g[1] - p0[m.dev]):+.0f} deg: something is pushing it; stopping")
        nxt += period
        time.sleep(max(0.0, nxt - time.monotonic()))
      span = time.monotonic() - t0
      row = {"rate": rate, "together": together, "send": way, "achieved_hz": round(ticks / span, 1), "ticks": ticks,
             "motors": [], "cpu_pct": round(100.0 * (time.process_time() - cpu0) / span, 1) if cpu0 is not None else None}
      if err0 is not None:
        row["can_errors"] = {k: v - err0[0].get(k, 0) for k, v in bus.errors.items() if v > err0[0].get(k, 0)}
        row["can_tx_lost"] = bus.tx_lost - err0[1]
      if lost is not None:
        row["lost"] = lost
      parts = []
      for m in motors:
        xs = sorted(lat[m.dev])
        q = (lambda f: round(xs[min(len(xs) - 1, int(f * (len(xs) - 1)))], 2)) if xs else (lambda f: None)
        row["motors"].append({"id": m.dev, "missed_pct": round(100.0 * miss[m.dev] / ticks, 1), "p50_ms": q(0.5),
                              "p90_ms": q(0.9), "max_ms": q(1.0)})
        parts.append(f"id {m.dev}: {100.0 * miss[m.dev] / ticks:4.1f}% late, reply {q(0.5)} / {q(0.9)} / {q(1.0)} ms")
      table.append(row)
      RESULT.update(bus=table, ids=[m.dev for m in motors])  # kept as it goes (an abort later still shows these)
      print(f"  {rate:5.0f} Hz asked, {way:10s}: ran at {ticks / span:6.1f} Hz"
            + (f", Pi CPU {row['cpu_pct']:.0f}% of a core" if row["cpu_pct"] is not None else "")
            + (f", CAN errors {row['can_errors']} / {row['can_tx_lost']} unsent" if row.get("can_errors") or row.get("can_tx_lost") else "")
            + "; "
            + "; ".join(parts) + "  (reply times: median / 90% / max)", flush=True)
      if lost is not None:
        print(f"    id {lost} went SILENT sending {way} (nothing heard for 0.5 s): switching every motor on again "
              "(still kp 0) and trying the next way", flush=True)
        for m in motors:
          fb = m.enable()
          if fb is None:
            raise Abort(f"id {m.dev}: no feedback after switching it on again")
          p0[m.dev] = fb[1]
  RESULT.update(bus=table, ids=[m.dev for m in motors])
  return 0


def cmd_wiggle(m: Motor, args) -> int:
  amp, period, kp, kd = args.amp, args.period, args.kp, args.kd
  peak = amp * math.pi / period
  if amp > CAP_AMP or peak > CAP_SPEED or kp > CAP_KP or kd > CAP_KD:
    print(f"refused: amp {amp} (cap {CAP_AMP}), peak speed {peak:.2f} (cap {CAP_SPEED}), kp {kp} (cap {CAP_KP}), kd {kd} (cap {CAP_KD})")
    return 2
  set_timeout(m, args.ticks)
  fb = m.enable()
  if fb is None:
    raise Abort("no feedback after enable")
  p0 = fb[1]
  print(f"enabled at {fmt_fb(fb)}")
  print(f"plan: ramp up 1 s, +{math.degrees(amp):.0f} deg and back ({period} s), -{math.degrees(amp):.0f} deg and back ({period} s), ramp down 1 s; kp {kp}, kd {kd}, peak {peak:.2f} rad/s")

  # target(t): (gain scale, position offset, velocity feed-forward)
  def bump(t, sign):
    w = 2 * math.pi / period
    return sign * amp * (1 - math.cos(w * t)) / 2, sign * amp * w * math.sin(w * t) / 2

  phases = [("ramp up", 1.0), ("up", period), ("down", period), ("ramp down", 1.0)]
  log, worst_err, worst_tq, last_fb = [], 0.0, 0.0, time.monotonic()
  dt = 1.0 / RATE
  for name, dur in phases:
    t0 = time.monotonic()
    nxt = t0
    while (t := time.monotonic() - t0) < dur:
      scale, off, vff = 1.0, 0.0, 0.0
      if name == "ramp up":
        scale = t / dur
      elif name == "ramp down":
        scale = 1 - t / dur
      elif name == "up":
        off, vff = bump(t, +1)
      else:
        off, vff = bump(t, -1)
      target = p0 + off
      m.mit(target, vff, kp * scale, kd * scale)
      got = m.poll()
      now = time.monotonic()
      if got:
        last_fb = now
        _t, p, v, tq, temp, mode, faults = got
        err = p - target
        worst_err, worst_tq = max(worst_err, abs(err)), max(worst_tq, abs(tq))
        log.append((now, target, p, v, tq, temp))
        if faults:
          raise Abort(f"fault: {faults}")
        if abs(tq) > ABORT_TORQUE:
          raise Abort(f"torque {tq:+.2f} N*m > {ABORT_TORQUE}")
        if abs(err) > ABORT_TRACK:
          raise Abort(f"tracking error {err:+.3f} rad > {ABORT_TRACK}")
        if temp > ABORT_TEMP:
          raise Abort(f"temperature {temp:.1f} C")
      elif now - last_fb > ABORT_SILENCE:
        raise Abort("no feedback for 0.1 s")
      nxt += dt
      time.sleep(max(0.0, nxt - time.monotonic()))
    print(f"  {name:9s} done: {fmt_fb(m.last)}")
  m.disable()
  reached_up = max((p - p0 for _n, _tg, p, *_ in log), default=0.0)
  reached_dn = min((p - p0 for _n, _tg, p, *_ in log), default=0.0)
  RESULT.update(asked_deg=round(math.degrees(amp), 2), reached_up_deg=round(math.degrees(reached_up), 2),
                reached_dn_deg=round(math.degrees(reached_dn), 2), worst_err_deg=round(math.degrees(worst_err), 2),
                worst_torque=round(worst_tq, 3), frames=len(log), kp=kp, kd=kd)
  print(f"result: reached {math.degrees(reached_up):+.1f} / {math.degrees(reached_dn):+.1f} deg (asked +-{math.degrees(amp):.1f}); "
        f"worst tracking error {math.degrees(worst_err):.1f} deg; worst torque {worst_tq:.2f} N*m; {len(log)} feedback frames in {sum(d for _n, d in phases):.0f} s")
  if args.save:
    os.makedirs(os.path.dirname(os.path.abspath(args.save)), exist_ok=True)
    RESULT["csv"], RESULT["rows"] = args.save, len(log)
    with open(args.save, "w") as f:
      f.write("t,target,pos,vel,torque,temp\n")
      for row in log:
        f.write(",".join(f"{x:.5f}" for x in row) + "\n")
    print(f"log: {args.save}")
  return 0


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--port", default=None)
  ap.add_argument("--can", default=None, metavar="IFACE", help="a SocketCAN interface (can0: candleLight / gs_usb "
                  "adapter, robstride_can.py) instead of the serial AT adapter")
  sub = ap.add_subparsers(dest="cmd", required=True)
  for name in ("watchdog", "watchdog-spin", "friction", "breakaway", "step", "sine", "spin", "scale", "soak", "knee-swing", "knee-soak",
               "hip-swing", "leg-walk", "leg-walk4", "leg-walk6", "ankle-swing", "foot-record", "bus-test", "set-id", "hip-feel",
               "hip-record", "wiggle"):  # wiggle last: the lines after the loop are its
    s = sub.add_parser(name)
    s.add_argument("--id", type=int, default=127)
    s.add_argument("--ticks", type=int, default=20000, help="canTimeout value to write (manual: 20000 = 1 s)")
    if name in ("friction", "breakaway", "step", "sine", "spin", "scale", "soak", "knee-swing", "knee-soak", "hip-swing", "leg-walk",
                "leg-walk4", "leg-walk6", "ankle-swing", "foot-record", "hip-feel", "hip-record"):
      s.add_argument("--save", default=None, help="CSV log path")
    if name == "scale":
      s.add_argument("--levels", default="1", help="torque steps, N*m, comma-separated (each <= 8.5)")
      s.add_argument("--hold", type=float, default=6.0, help="s per step")
      s.add_argument("--last-hold", type=float, default=None, help="s for the last step (thermal hold; cap 300)")
      s.add_argument("--dir", default="auto", choices=("auto", "+1", "-1"), help="which way tightens the line (+1 = clockwise, seen by the builder)")
      s.add_argument("--search", type=float, default=11.5, help="deg the arm may travel looking for the line (cap 45)")
      s.add_argument("--arm", type=float, default=0.10, help="lever length, m (pin hole: 0.05/0.10/0.15)")
    if name == "soak":
      s.add_argument("--torque", type=float, default=3.5, help=f"N*m pressed on the post (cap {SOAK_TORQUE_CAP})")
      s.add_argument("--minutes", type=float, default=30.0, help=f"hold time (cap {SOAK_MINUTES_CAP:g}); ends early but gently at 57 C")
      s.add_argument("--dir", default="auto", choices=("auto", "+1", "-1"), help="which way presses the arm on the post")
      s.add_argument("--search", type=float, default=11.5, help="deg the arm may travel to reach the post (cap 45)")
    if name == "knee-soak":
      s.add_argument("--torque", type=float, default=3.5, help=f"N*m pressing the shin on the stop (cap {SOAK_TORQUE_CAP})")
      s.add_argument("--minutes", type=float, default=30.0, help=f"hold time (cap {SOAK_MINUTES_CAP:g}); ends early but gently at 57 C")
      s.add_argument("--dir", required=True, choices=("+1", "-1"), help="which stop: -1 = straight, +1 = bent (M02 in L4a, M03 in T3: runs 138, 139)")
    if name in ("knee-swing", "hip-swing"):
      s.add_argument("--speed", type=float, default=0.5, help=f"rad/s in the swing (cap {CAP_SPEED})")
      s.add_argument("--margin", type=float, default=math.radians(8.0), help="rad short of each stop where the swing turns back")
      s.add_argument("--cycles", type=int, default=3, help=f"round trips (cap {KNEE_CYCLES_CAP})")
      s.add_argument("--kp", type=float, default=20.0, help=f"swing stiffness (5..{KNEE_KP_CAP})")
    if name == "hip-feel":
      s.add_argument("--joint", required=True, choices=tuple(HIP_FEEL), help="which hip joint --id turns")
      s.add_argument("--hold", default="", help="other motors' CAN ids held still meanwhile, comma-separated (the rest stay off)")
      s.add_argument("--margin", type=float, default=math.radians(8.0), help="rad to back away from each stop once found")
    if name == "hip-record":
      s.add_argument("--joint", default="auto", choices=("auto", "yaw", "roll", "pitch", "all"),
                     help="which joint to record (auto: the one --id turns; all: the three in one go)")
      s.add_argument("--yaw-id", type=int, default=1, help="the yaw motor's CAN id, M01")
      s.add_argument("--roll-id", type=int, default=6, help="the roll motor's CAN id, M06")
      s.add_argument("--pitch-id", type=int, default=2, help="the pitch motor's CAN id, M02")
      s.add_argument("--knee-id", type=int, default=3, help="the knee motor's CAN id, read along (0 = none)")
      s.add_argument("--step-seconds", type=float, default=45.0,
                     help=f"s for each move ({HIP_RECORD_STEP_S[0]:g}..{HIP_RECORD_STEP_S[1]:g})")
    if name == "bus-test":
      s.add_argument("--with", dest="others", default="3", help="the other motors' CAN ids, comma-separated (--id is the first)")
      s.add_argument("--rates", default="100,200,333", help=f"Hz, comma-separated (10..{BUS_RATES_CAP:g})")
      s.add_argument("--seconds", type=float, default=3.0, help="per rate and way of sending (0.5..10)")
    if name == "leg-walk":
      s.add_argument("--knee-id", type=int, default=3, help="the knee motor's CAN id (--id is the hip's)")
      s.add_argument("--slow", type=float, default=8.0, help=f"times slower than the sim's walk (1..{WALK_SLOW_CAP:g}; raised to keep joints <= {WALK_SPEED_CAP} rad/s)")
      s.add_argument("--cycles", type=int, default=2, help=f"strides (1..{WALK_CYCLES_CAP})")
      s.add_argument("--kp", type=float, default=20.0, help=f"stiffness in the walk (5..{KNEE_KP_CAP})")
      s.add_argument("--margin", type=float, default=math.radians(8.0), help="rad short of each stop where the searches back off")
      s.add_argument("--span", default="walk", choices=("walk", "full"), help="walk = the sim's own joint angles; full = the "
                     "stride stretched to hip 10..80 and knee 5..100 deg from straight")
      s.add_argument("--ladder", default="", help="speed ladder: times slower, comma-separated, each no slower than the last "
                     "(e.g. 8,6,4,3,2,1.5,1); --cycles strides at each; it stops climbing when tracking or torque says so")
    if name == "leg-walk4":
      s.add_argument("--knee-id", type=int, default=3, help="the knee motor's CAN id (--id is the hip's, M02)")
      s.add_argument("--hi-id", type=int, default=4, help="the calf (upper) ankle motor's CAN id, M04 (long rod)")
      s.add_argument("--lo-id", type=int, default=5, help="the lower ankle motor's CAN id, M05")
      s.add_argument("--slow", type=float, default=8.0, help=f"times slower than the sim's walk (1..{WALK_SLOW_CAP:g}; raised to keep every motor <= {WALK_SPEED_CAP} rad/s)")
      s.add_argument("--cycles", type=int, default=2, help=f"strides (1..{WALK_CYCLES_CAP})")
      s.add_argument("--kp", type=float, default=20.0, help=f"hip and knee stiffness in the walk (5..{KNEE_KP_CAP})")
      s.add_argument("--ankle-kp", type=float, default=15.0, help=f"ankle motors' stiffness (5..{ANKLE_KP_CAP:g})")
      s.add_argument("--margin", type=float, default=math.radians(8.0), help="rad short of each stop (searches; the ankle stride must fit inside the measured stops less this)")
      s.add_argument("--rate", type=float, default=None, help=f"loop Hz ({WALK4_RATES[0]:g}..{WALK4_PAIRS_MAX:g} in pairs or "
                     f"on the serial adapter, ..{WALK4_RATES[1]:g} all at once on --can; default {WALK4_CAN_RATE:g} on --can, else 50)")
      s.add_argument("--ladder", default="", help="speed ladder: times slower, comma-separated, each no slower than the last "
                     "(e.g. 8,6,4,3,2); it stops climbing before the hip, knee or foot would be too much")
      s.add_argument("--from-csv", default=None, help="the ankle's calibration from this foot-record log instead of by hand "
                     "(only while the motors have stayed powered since; checked)")
      s.add_argument("--send", default=None, choices=("pairs", "together"), help="pairs: hip + knee, then the ankle motors, "
                     "each pair's replies first (the serial adapter: runs 157/159, a 4th command back to back is lost); together: "
                     "all four at once (default on --can: run 202 lost none)")
    if name == "leg-walk6":
      s.add_argument("--knee-id", type=int, default=3, help="the knee motor's CAN id, M03 (--id is the hip pitch's, M02)")
      s.add_argument("--hi-id", type=int, default=4, help="the calf (upper) ankle motor's CAN id, M04 (long rod)")
      s.add_argument("--lo-id", type=int, default=5, help="the lower ankle motor's CAN id, M05")
      s.add_argument("--roll-id", type=int, default=6, help="the hip roll motor's CAN id, M06")
      s.add_argument("--yaw-id", type=int, default=1, help="the hip yaw motor's CAN id, M01")
      s.add_argument("--slow", type=float, default=8.0, help=f"times slower than the sim's walk (1..{WALK_SLOW_CAP:g}; raised to keep every motor <= {WALK_SPEED_CAP} rad/s)")
      s.add_argument("--cycles", type=int, default=2, help=f"strides (1..{WALK_CYCLES_CAP})")
      s.add_argument("--kp", type=float, default=20.0, help=f"hip pitch and knee stiffness in the walk (5..{KNEE_KP_CAP}; roll "
                     f"{HIP6_KP['roll']:g}, yaw {HIP6_KP['yaw']:g})")
      s.add_argument("--ankle-kp", type=float, default=15.0, help=f"ankle motors' stiffness (5..{ANKLE_KP_CAP:g})")
      s.add_argument("--margin", type=float, default=math.radians(8.0), help="rad short of each stop (searches; the ankle stride must fit inside the measured stops less this)")
      s.add_argument("--rate", type=float, default=None, help=f"loop Hz, all six in one write ({WALK6_RATES[0]:g}..{WALK6_RATES[1]:g}; "
                     f"default {WALK6_CAN_RATE:g}: bus test run 231)")
      s.add_argument("--from-csv", default=None, help="the ankle's calibration from this foot-record log instead of by hand "
                     "(only while the motors have stayed powered since; checked)")
      s.add_argument("--ladder", default="", help="speed ladder: times slower, comma-separated, each no slower than the last "
                     "(e.g. 8,6,4,3,2,1.5,1); --cycles strides at each; it stops climbing before any joint comes near its limits")
    if name == "ankle-swing":
      s.add_argument("--lo-id", type=int, default=5, help="the lower ankle motor's CAN id (M05; --id is the calf motor M04)")
      s.add_argument("--span", default="small", choices=("small", "full"), help="small = pitch -15..+10, roll +-6 deg; "
                     "full = the measured stops less --margin")
      s.add_argument("--speed", type=float, default=0.15, help=f"rad/s of the foot (0.05..{ANKLE_SPEED_CAP})")
      s.add_argument("--cycles", type=int, default=2, help=f"sweeps each way (1..{ANKLE_CYCLES_CAP})")
      s.add_argument("--kp", type=float, default=15.0, help=f"stiffness (5..{ANKLE_KP_CAP:g})")
      s.add_argument("--margin", type=float, default=math.radians(8.0), help="rad short of each measured stop (4..15 deg)")
      s.add_argument("--from-csv", default=None, help="calibrate from this foot-record log instead of by hand (only while "
                     "the motors have stayed powered since; checked)")
    if name == "foot-record":
      s.add_argument("--lo-id", type=int, default=5, help="the lower ankle motor's CAN id (M05; --id is the calf motor M04)")
      s.add_argument("--seconds", type=float, default=60.0, help=f"how long to record ({FOOT_RECORD_S[0]:g}..{FOOT_RECORD_S[1]:g})")
    if name == "set-id":
      s.add_argument("--new-id", type=int, required=True, help="1..126")
    if name == "spin":
      s.add_argument("--rpm", type=float, default=30.0, help="output speed (cap ~31 rpm); negative = reverse")
      s.add_argument("--seconds", type=float, default=30.0, help="hold time (cap 60)")
  s.add_argument("--amp", type=float, default=0.5, help="rad each way (cap 1.0)")
  s.add_argument("--period", type=float, default=4.0, help="s per out-and-back")
  s.add_argument("--kp", type=float, default=5.0)
  s.add_argument("--kd", type=float, default=0.3)
  s.add_argument("--save", default=None, help="CSV log path")
  args = ap.parse_args()

  import glob
  port = args.port or (at.PORT if glob.glob(at.PORT) else (sorted(glob.glob("/dev/ttyUSB*")) or [None])[0])
  if port is None and not args.can:
    print("No USB-CAN adapter found.")
    return 2
  for sig in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, _stop)
  if args.can:
    import robstride_can
    try:
      bus = robstride_can.Bus(args.can)
    except OSError as e:
      print(f"CAN interface: {e.strerror or e}")
      print("RESULT " + json.dumps({"cmd": args.cmd, "ok": False, "exit": 2, "abort": f"CAN interface: {e.strerror or e}"}), flush=True)
      return 2
  else:
    bus = at.Bus(port)
  m = Motor(bus, args.id)
  knee = (Motor(m.bus, args.knee_id) if args.cmd in ("leg-walk", "leg-walk4", "leg-walk6") else  # a second motor on the same bus
          Motor(m.bus, args.lo_id) if args.cmd in ("ankle-swing", "foot-record") else None)
  ankle = [Motor(m.bus, args.hi_id), Motor(m.bus, args.lo_id)] if args.cmd in ("leg-walk4", "leg-walk6") else []
  hip6 = [Motor(m.bus, args.roll_id), Motor(m.bus, args.yaw_id)] if args.cmd == "leg-walk6" else []  # roll, yaw
  try:
    cmds = {"watchdog": cmd_watchdog, "watchdog-spin": cmd_watchdog_spin, "friction": cmd_friction,
            "breakaway": cmd_breakaway, "step": cmd_step, "sine": cmd_sine, "spin": cmd_spin, "scale": cmd_scale, "soak": cmd_soak,
            "knee-swing": cmd_knee_swing, "knee-soak": cmd_knee_soak, "set-id": cmd_set_id, "wiggle": cmd_wiggle,
            "hip-swing": lambda m, a: cmd_knee_swing(m, a, heavy=True), "leg-walk": lambda m, a: cmd_leg_walk(m, knee, a),
            "leg-walk4": lambda m, a: cmd_leg_walk4(m, knee, *ankle, a),
            "leg-walk6": lambda m, a: cmd_leg_walk6(hip6[1], hip6[0], m, knee, *ankle, a),
            "ankle-swing": lambda m, a: cmd_ankle_swing(m, knee, a),
            "foot-record": lambda m, a: cmd_foot_record(m, knee, a),
            "hip-feel": lambda m, a: cmd_hip_feel(m, [Motor(m.bus, int(i)) for i in a.hold.split(",") if i.strip()], a),
            "hip-record": lambda m, a: cmd_hip_record({j: m if i == m.dev else Motor(m.bus, i) for j, i in
                                                      (("yaw", a.yaw_id), ("roll", a.roll_id), ("pitch", a.pitch_id))},
                                                     Motor(m.bus, a.knee_id) if a.knee_id else None, a),
            "bus-test": lambda m, a: cmd_bus_test([m] + [Motor(m.bus, int(i)) for i in a.others.split(",") if i.strip()], a)}
    rc = cmds[args.cmd](m, args)
    RESULT.update(ok=rc == 0, exit=rc)
    return rc
  except (Abort, KeyboardInterrupt) as e:
    print(f"ABORT: {e}")
    RESULT.update(ok=False, exit=3, abort=str(e) or type(e).__name__)
    return 3
  finally:
    for name, a in zip(("hi", "lo"), ankle):  # the ankle motors first (the foot hangs loose; the leg's motors last)
      fba = a.disable()
      print(f"ankle motor {a.dev} disabled. last: {fmt_fb(fba or a.last)}")
      RESULT.update({f"{name}_last": fb_dict(fba or a.last)})
    for name, a in zip(("roll", "yaw"), hip6):  # then the hip's roll and yaw (the leg hangs from the pitch)
      fba = a.disable()
      print(f"hip {name} motor {a.dev} disabled. last: {fmt_fb(fba or a.last)}")
      RESULT.update({f"{name}_last": fb_dict(fba or a.last)})
    if knee is not None:
      fbk = knee.disable()
      what = "knee" if args.cmd in ("leg-walk", "leg-walk4", "leg-walk6") else f"motor {knee.dev}"
      print(f"{what} disabled. last: {fmt_fb(fbk or knee.last)}")
      RESULT.update({"knee_last" if args.cmd in ("leg-walk", "leg-walk4", "leg-walk6") else "second_last": fb_dict(fbk or knee.last)})
    fb = m.disable()
    print(f"disabled. last: {fmt_fb(fb or m.last)}")
    RESULT.update(cmd=args.cmd, id=m.dev, last=fb_dict(fb or m.last))
    if hasattr(m.bus, "health"):  # SocketCAN: the interface, error frames, frames with no room
      RESULT.update(m.bus.health())
      if m.bus.errors or m.bus.tx_lost:
        print(f"CAN trouble: {m.bus.errors or ''} {m.bus.tx_lost or 0} frame(s) with no room to go out")
    print("RESULT " + json.dumps(RESULT), flush=True)


if __name__ == "__main__":
  sys.exit(main())
