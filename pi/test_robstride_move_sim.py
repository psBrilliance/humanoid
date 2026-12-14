"""Offline check of robstride_move.py's knee-swing / hip-swing against a simulated motor (no bench, no CAN).

The simulated joint: a pendulum load hanging between two stop blocks (the 2-joint rig's hip: thigh + knee motor + stub,
or the knee test's light shin), RS01-like friction, a stiff stop, and a torque reading as noisy as runs 127/128
(sd ~0.1 N*m, occasional spikes). A fake clock steps the physics, so a 2-minute run takes a few seconds.

  python3 pi/test_robstride_move_sim.py        (stdlib only; pyserial is stubbed)
"""

import bisect
import math
import random
import socket
import struct
import sys
import types
import contextlib
import io
import tempfile
import unittest
from unittest import mock
from argparse import Namespace
from pathlib import Path

sys.modules.setdefault("serial", types.ModuleType("serial"))  # robstride_at imports pyserial; nothing here opens a port
sys.path.insert(0, str(Path(__file__).resolve().parent))
import robstride_move as rm  # noqa: E402
import robstride_can as rcan  # noqa: E402

DEG = math.pi / 180


class Clock:
  def __init__(self, sim):
    self.t, self.sim = 0.0, sim
    self.events = []  # (time, fn): things that happen to the rig at a given time (a cable snagging mid-walk)

  def monotonic(self):
    return self.t

  def sleep(self, dt):
    self.advance(max(0.0, dt))

  def advance(self, dt):
    n = max(1, int(round(dt / 0.0005)))
    for _ in range(n):
      self.sim.step(dt / n)
    self.t += dt
    while self.events and self.events[0][0] <= self.t:
      self.events.pop(0)[1]()


class Joint:
  """q = joint angle from straight (+ = bent), measured like the CAD; the motor reads p = P_OFF + sign q. sign +1: the
  motor's +1 bends the joint, as M02 in L4a does (run 138: the hanging leg rested at its -1 stop). Stops at q = -5 and
  +110 deg (L4b / T4). Gravity: grav(q), the torque pulling q back toward hanging (default a pendulum hanging at tilt)."""
  P_OFF = 0.7

  def __init__(self, weight_nm, J=0.04, fric=0.15, visc=0.05, catch_at=None, seed=1, tilt=0.0, sign=+1, grav=None, fric_s=None,
               stops_deg=(-5.0, 110.0)):
    self.A, self.J, self.fric, self.visc = weight_nm, J, fric, visc
    self.fric_s = fric if fric_s is None else fric_s  # static friction (to get going); bench: 0.195 static, 0.09-0.17 running
    self.sign = sign
    self.grav = grav or (lambda q: self.A * math.sin(q - self.tilt))
    self.ext = lambda: 0.0  # other torque on q (the knee motor's reaction on the thigh)
    self.tilt = tilt  # where the leg would hang (rad): a clamp that isn't square puts it past the straight stop (run 138)
    self.q, self.w = max(tilt, -5 * DEG), 0.0  # hanging (or resting on the straight stop), still
    self.cmd = None  # (pos, vel, kp, kd, tff) in motor coordinates
    self.on = False
    self.tau_m = 0.0
    self.catch_at = catch_at  # q (rad) where something catches the leg (a snagged cable): a soft wall
    self.catch_k = 30.0  # N*m/rad: how hard it pushes back (a hand or a prop holding the leg up: stiffer)
    self.w_peak = 0.0  # the fastest it has turned (rad/s)
    # a sticky spot (run 236: the hip stopped dead 4.5 deg into the lift, then would have broken free): the first time
    # through, sticky_extra more friction (moving and static) within 0.25 deg of sticky_q: it stops there until the
    # drive breaks it free
    self.sticky_q, self.sticky_extra, self.sticky_state = None, 0.0, "armed"
    self.rng = random.Random(seed)
    self.max_hit_speed = 0.0  # fastest the leg met a stop block (rad/s)
    self.q_max = -1.0  # the furthest it bent
    self.q_hist = []
    self.stops = tuple(x * DEG for x in stops_deg)
    self.stop_k = 400.0  # N*m/rad: how hard a stop block pushes back (run 196's knee stop acted more like ~70)
    self.tau_int = 0.0  # torque between this link and the one it hangs from (motor, friction, stops): its parent feels -this

  def p(self):
    return self.P_OFF + self.sign * self.q

  def step(self, dt):
    tau_m = 0.0
    if self.on and self.cmd:
      pos, vel, kp, kd, tff = self.cmd
      tau_m = kp * (pos - self.p()) + kd * (vel - self.sign * self.w) + tff  # in motor coordinates
      tau_m = max(-17.0, min(17.0, tau_m))
    self.tau_m = tau_m
    g = self.grav(self.q)
    tau = self.sign * tau_m - g - self.visc * self.w + self.ext()  # on q
    lo, hi = self.stops
    for edge, s in ((lo, 1), (hi, -1)):
      pen = (edge - self.q) * s
      if pen > 0:
        if self.w * s < 0:
          self.max_hit_speed = max(self.max_hit_speed, abs(self.w))
        tau += s * (self.stop_k * pen) - 2.0 * self.w
    if self.catch_at is not None and self.q > self.catch_at:
      tau -= self.catch_k * (self.q - self.catch_at)
    fric_s, fric = self.fric_s, self.fric
    if self.sticky_q is not None and self.sticky_state != "done":  # a narrow patch of extra friction, the first pass
      if abs(self.q - self.sticky_q) < 0.25 * DEG:
        self.sticky_state = "held"
        fric_s, fric = fric_s + self.sticky_extra, fric + self.sticky_extra
      elif self.sticky_state == "held":
        self.sticky_state = "done"
    if abs(self.w) < 1e-3 and abs(tau) <= fric_s:  # stuck (static friction)
      self.w = 0.0
      self.tau_int = g - self.ext()  # friction holds it: all of what acts on it goes through the joint
      return
    tau -= fric * (1 if self.w > 0 else -1 if self.w < 0 else (1 if tau > 0 else -1))
    self.tau_int = tau + g - self.ext()
    self.w += tau / self.J * dt
    self.q += self.w * dt
    self.q_max = max(self.q_max, self.q)
    self.w_peak = max(self.w_peak, abs(self.w))


class FakeMotor(rm.Motor):
  def __init__(self, joint, clock, lost_reads=0, dev=2, silent=False, on_enable=None):
    self.j, self.clock, self.dev, self.enabled, self.last, self.ticks = joint, clock, dev, False, None, None
    self.on_enable, self.enables = on_enable, 0  # on_enable(n): called at the n-th enable
    self.lost_reads = lost_reads  # parameter reads that get no answer (runs 116, 118, 123, 135)
    self.silent = silent  # never answers once enabled (unplugged CAN, unpowered)

  def _fb(self):
    noise = self.j.rng.gauss(0, 0.1) + (self.j.rng.choice((-1, 1)) * 0.4 if self.j.rng.random() < 0.01 else 0.0)
    fb = (self.clock.t, self.j.p(), self.j.sign * self.j.w + self.j.rng.gauss(0, 0.05), self.j.tau_m + noise, 25.0, "run", [])
    self.last = fb
    return fb

  def poll(self, seconds=0.0):
    self.clock.advance(0.0005 if seconds <= 0 else seconds)
    return self._fb() if self.enabled and not self.silent else None

  def write_u32(self, idx, value):
    self.ticks = value

  def read_param(self, idx, fmt):
    if self.lost_reads:
      self.lost_reads -= 1
      return None
    return self.ticks

  def enable(self):
    self.enables += 1
    if self.on_enable:
      self.on_enable(self.enables)
    self.enabled = self.j.on = True
    self.j.cmd = (self.j.p(), 0.0, 0.0, 0.0, 0.0)
    return self.poll(0.001)

  def disable(self):
    self.enabled = self.j.on = False
    return self._fb()

  def mit(self, pos, vel=0.0, kp=0.0, kd=0.0, tff=0.0):
    self.j.cmd = (pos, vel, min(kp, rm.CAP_KP), min(kd, rm.CAP_KD), tff)


def swing(weight, heavy, catch_deg=None, seed=1, tilt_deg=0.0, lost_reads=0):
  j = Joint(weight, catch_at=None if catch_deg is None else catch_deg * DEG, seed=seed, tilt=tilt_deg * DEG)
  clock = Clock(j)
  rm.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  m = FakeMotor(j, clock, lost_reads)
  args = Namespace(speed=0.35, margin=8 * DEG, cycles=2, kp=20.0, ticks=4000, save=None)
  rc, err = None, None
  try:
    rc = rm.cmd_knee_swing(m, args, heavy=heavy)
  except rm.Abort as e:
    err = str(e)
  finally:
    m.disable()
  q_off = j.q
  hit_before = j.max_hit_speed
  clock.advance(3.0)  # motor off: where does the leg end up, and how hard does it land?
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), q_at_off=q_off / DEG, q_end=j.q / DEG,
                   hit_after_off=j.max_hit_speed if j.max_hit_speed > hit_before else 0.0)


class Rig2:
  """The 2-joint rig hanging in the vice: hip (thigh + knee motor + stub) and knee (stub). Angles from straight, + = bent,
  both turning the same way (the stub's angle from hanging = hip + knee). Hip: 1.39 N*m level for everything below it
  at the knee point plus 0.031 for the stub's own reach past the knee (1.41 in all, run 138); knee: the stub's 0.031."""
  A_T, B_S = 1.39, 0.031

  def __init__(self, tilt=0.0, sign=+1, seed=1, J_hip=0.042, fric_s=0.2):
    # inertias with the rotor's 0.010 (bench step fits; run 148's ringing); friction 0.15 running, fric_s to get going
    self.hip = Joint(0.0, J=J_hip, seed=seed, tilt=tilt, sign=sign, fric_s=fric_s,
                     grav=lambda q: self.A_T * math.sin(q - tilt) + self.B_S * math.sin(q - tilt + self.knee.q))
    self.knee = Joint(0.0, J=0.0105, seed=seed + 1, sign=sign, fric_s=fric_s,
                      grav=lambda q: self.B_S * math.sin(self.hip.q - tilt + q))
    self.knee.q = 0.3  # the stub sits wherever it was left (friction > its weight)
    self.hip.ext = lambda: -self.knee.sign * self.knee.tau_m  # the knee motor pushes the thigh back as hard as the stub

  watchdog = None  # the adapter's canTimeout check (SimSerial)

  def step(self, dt):
    if self.watchdog:
      self.watchdog()
    self.hip.step(dt)
    self.knee.step(dt)


class RigD:
  """Leg D on the rig (2026-12-06): the hip (M02 in L4a, the vice) carries the thigh, the knee motor and, through the
  knee, the shin + both ankle motors (off) + foot; the knee (M03) carries the shin + ankle motors + foot. Built as two
  bodies: the thigh, and the shin hanging from it. The thigh feels the shin through the knee (its weight at the knee
  point is in A_T; whatever the knee motor, its friction and its stops do to the shin, the thigh feels the other way);
  the shin keeps its swing in the world when the thigh turns under it. A_T: thigh + knee motor + the shin's weight at the
  knee point, level (run 138's 1.39, minus the stub's ~0.2, plus 1.345 kg at the 0.21 m rig thigh); B_S: the shin's own
  reach past the knee, level (CAD ~1.15), hanging shin_phase from straight (M04 sits 79 mm behind the shin: it hangs
  ~15 deg past straight, so it rests on the -5 deg stop). Knee stops -5 / 100 (T4D)."""
  A_T, B_S = 3.96, 1.15

  THIGH = 0.21  # m: hip axis -> knee axis (the cross-pull below)

  def __init__(self, tilt=0.0, sign=+1, seed=1, J_hip=0.12, J_knee=0.028, shin_phase_deg=-15.0, fric_s=0.2, knee_sign=None,
               couple=True):
    """couple: the two-link cross-pull (run 198): the shin's weight sits c past the knee, so the thigh's swing pushes
    the shin (h0 cos d x the thigh's acceleration, h0 sin d x its speed^2) and the shin's swing pulls the thigh back
    through the knee pin; h0 = m_shin c THIGH = B_S / g x THIGH, d = the shin's weight line from the thigh's line."""
    self.h0 = self.B_S / 9.81 * self.THIGH if couple else 0.0
    self.a_shin = 0.0  # the shin's acceleration in the world, the last step
    self.phase = shin_phase_deg * DEG
    self.hip = Joint(0.0, J=J_hip, seed=seed, tilt=tilt, sign=sign, fric_s=fric_s,
                     grav=lambda q: self.A_T * math.sin(q - tilt))
    self.knee = Joint(0.0, J=J_knee, seed=seed + 1, sign=sign if knee_sign is None else knee_sign, fric_s=fric_s,
                      stops_deg=(-5.0, 100.0), grav=lambda q: self.B_S * math.sin(self.hip.q - tilt + q - self.phase))
    self.knee.q = min(max(self.phase - (self.hip.q - tilt), self.knee.stops[0]), self.knee.stops[1])  # hanging
    self.hip.ext = lambda: -self.knee.tau_int + self._pin()
    self.a_hip = 0.0
    self.knee.ext = lambda: -self.h0 * (math.cos(self.knee.q - self.phase) * self.a_hip
                                        + math.sin(self.knee.q - self.phase) * self.hip.w ** 2)

  def _pin(self):  # the shin's swing pulling on the thigh through the knee pin (its weight's offset past the knee)
    d, w2 = self.knee.q - self.phase, self.hip.w + self.knee.w
    return -self.h0 * (math.cos(d) * self.a_shin - math.sin(d) * w2 * w2)

  watchdog = None

  def step(self, dt):
    if self.watchdog:
      self.watchdog()
    if dt <= 0.0:
      return
    w0, ws0 = self.hip.w, self.hip.w + self.knee.w
    self.hip.step(dt)
    self.a_hip = (self.hip.w - w0) / dt
    self.knee.w -= self.hip.w - w0  # the thigh turning under the shin doesn't swing the shin by itself
    self.knee.step(dt)
    self.a_shin = (self.hip.w + self.knee.w - ws0) / dt


class SimSerial:
  """The USB-CAN adapter and the motors behind it, as the tool's serial port sees them: AT frames in, AT frames out with
  run 142's timing. The adapter answers one command at a time, each reply ~2.3 ms after it is free (run 142: the hip's
  2.2 ms and the knee's 4.8 ms after a tick), bytes arriving one per 10.9 us (921600 baud); read() waits up to the
  port's 5 ms timeout and returns what has arrived, so a frame can be split across reads. A motor not commanded within
  its canTimeout switches itself off. drop: the share of replies lost. queue: at most this many commands waiting in the
  adapter (not yet answered); one more is lost and never reaches its motor (runs 157 / 159: the 4th of four sent back to
  back went silent, whichever motor it was; 0 = no limit)."""
  BYTE = 10 / 921600

  def __init__(self, clock, joints, reply_s=0.0023, drop=0.0, seed=1, queue=0):
    self.clock, self.joints, self.reply_s, self.drop = clock, joints, reply_s, drop
    self.queue, self.pending, self.lost = queue, [], 0
    self.rng = random.Random(seed)
    self.stream, self.pos, self.free, self.host = [], 0, 0.0, b""
    self.timeout = {d: 20000 for d in joints}
    self.last_cmd = {d: 0.0 for d in joints}
    self.enables = {d: 0 for d in joints}
    self.on_enable = {}  # dev -> fn(n): called at that motor's n-th enable

  # --- the port ---
  @property
  def in_waiting(self):
    n, now = 0, self.clock.t
    for t, _b in self.stream[self.pos:]:
      if t > now:
        break
      n += 1
    return n

  def read(self, n):
    avail = self.in_waiting
    if avail == 0:
      nxt = self.stream[self.pos][0] if self.pos < len(self.stream) else None
      if nxt is None or nxt - self.clock.t > 0.005:
        self.clock.advance(0.005)
        return b""
      self.clock.advance(max(nxt - self.clock.t, 1e-6))
      avail = max(1, self.in_waiting)
    k = min(n, avail)
    out = bytes(b for _t, b in self.stream[self.pos:self.pos + k])
    self.pos += k
    self.clock.advance(2e-5)
    return out

  def write(self, data):
    self.host += data
    frames, self.host = rm.at.decode(self.host)
    for comm, extra, dev, payload in frames:
      self._command(comm, extra, dev, payload)

  def flush(self):
    pass

  # --- the motors ---
  def watchdog(self):
    for d, j in self.joints.items():
      if j.on and self.timeout[d] and self.clock.t - self.last_cmd[d] > self.timeout[d] / 20000:
        j.on = False
        self.__dict__.setdefault("trips", []).append((d, self.clock.t))  # the CAN watchdog let a motor go (run 206)

  def _reply(self, comm, extra, data):
    t = max(self.clock.t, self.free) + self.reply_s
    self.free = t
    self.pending.append(t)
    if self.rng.random() < self.drop:
      return
    for i, b in enumerate(rm.at.encode(comm, extra, rm.at.HOST_ID, data)):
      self.stream.append((t + i * self.BYTE, b))

  def _feedback(self, d):
    j = self.joints[d]
    noise = j.rng.gauss(0, 0.1) + (j.rng.choice((-1, 1)) * 0.4 if j.rng.random() < 0.01 else 0.0)
    data = struct.pack(">HHHH", rm.to_u16(j.p(), rm.at.RS01_POS), rm.to_u16(j.sign * j.w, rm.at.RS01_VEL),
                       rm.to_u16((j.tau_m if j.on else 0.0) + noise, rm.at.RS01_TORQUE), 250)
    self._reply(rm.at.OPERATION_STATUS, d | ((2 if j.on else 0) << 14), data)

  def _command(self, comm, extra, d, data):
    if d not in self.joints:
      return  # nobody at that id
    j, now = self.joints[d], self.clock.t
    if self.queue:
      self.pending = [t for t in self.pending if t > now]
      if len(self.pending) >= self.queue:
        self.lost += 1
        return  # the adapter is full: this command never goes out
    u = lambda v, span, signed=True: (v / 65535.0 * 2 * span - span) if signed else v / 65535.0 * span  # noqa: E731
    if comm == rm.MIT:
      pos, vel, kp, kd = struct.unpack(">HHHH", data)
      if j.on:
        j.cmd = (u(pos, rm.at.RS01_POS), u(vel, rm.at.RS01_VEL), u(kp, rm.KP_MAX, False), u(kd, rm.KD_MAX, False),
                 u(extra, rm.at.RS01_TORQUE))
      self.last_cmd[d] = now
      self._feedback(d)
    elif comm == rm.ENABLE:
      self.enables[d] += 1
      if d in self.on_enable:
        self.on_enable[d](self.enables[d])
      j.on, j.cmd = True, (j.p(), 0.0, 0.0, 0.0, 0.0)
      self.last_cmd[d] = now
      self._feedback(d)
    elif comm == rm.at.DISABLE:
      j.on = False
      self._feedback(d)
    elif comm == rm.WRITE_PARAM:
      idx, _z, value = struct.unpack("<HHL", data)
      if idx == rm.CAN_TIMEOUT:
        self.timeout[d] = value
      self._feedback(d)
    elif comm == rm.at.READ_PARAM:
      idx = struct.unpack("<H", data[:2])[0]
      if idx == 0x7019:  # mechPos
        self._reply(rm.at.READ_PARAM, d, struct.pack("<HHf", idx, 0, j.p()))
      else:
        self._reply(rm.at.READ_PARAM, d, struct.pack("<HHL", idx, 0, self.timeout[d] if idx == rm.CAN_TIMEOUT else 0))


class SimCan(SimSerial):
  """The new adapter (candleLight / gs_usb: robstride_can.Bus) and the motors behind it, as the raw CAN socket sees them
  (2026-12-08, before it arrived): frames in and out one at a time, no AT wrapper and no 3-deep queue. Timing (a model
  until the bench measures it): each frame takes WIRE on the 1 Mbps wire, which carries one frame at a time (commands
  and replies share it); a motor answers motor_s after its command is off the wire; the reply reaches the socket usb_s
  (+ up to usb_jitter) after it leaves the wire; every send and read costs cpu_s of the Pi. Arrival times come back as
  SO_TIMESTAMP data, as the kernel's would. Calibrated to the bench's first bus test on it (run 202, 2026-12-09, leg D's
  four motors): replies come back 1.6-2.2 ms after the command (median), spread over ~1 ms (USB's 1 ms frames), so
  usb_s 0.7 + up to 1.1 (was 0.4 + 0.6, ~0.5 ms optimistic). Against run 202: 200 Hz clean, pairs late on the ankle
  motors at 200 (sim 28 / 37%, bench 12 / 35%), 333 Hz all at once 16 / 28% late on the last two (bench 22 / 12%), 500 Hz
  23-45% (bench 46-78%)."""
  WIRE = 0.000135

  def __init__(self, clock, joints, motor_s=0.0002, usb_s=0.0007, usb_jitter=0.0011, cpu_s=0.00005, drop=0.0, seed=1):
    super().__init__(clock, joints, drop=drop, seed=seed, queue=0)
    self.motor_s, self.usb_s, self.usb_jitter, self.cpu_s = motor_s, usb_s, usb_jitter, cpu_s
    self.busy, self.inbox, self.seq, self.sent, self._cmd_at = [], [], 0, 0, 0.0

  def _slot(self, ready):
    """When a frame ready at `ready` is off the wire: the first gap that fits it (booked)."""
    self.busy = sorted(b for b in self.busy if b[1] > self.clock.t - 0.01)
    t = ready
    for a, b in self.busy:
      if t + self.WIRE <= a:
        break
      t = max(t, b)
    self.busy.append((t, t + self.WIRE))
    return t + self.WIRE

  # --- the socket (non-blocking; robstride_can waits in wait_readable) ---
  def setblocking(self, flag):
    assert not flag

  def wait_readable(self, timeout):
    nxt = self.inbox[0][0] if self.inbox else None
    if nxt is None or nxt - self.clock.t > timeout:
      self.clock.advance(timeout)
      return False
    self.clock.advance(max(nxt - self.clock.t, 1e-7))
    return True

  def send(self, raw):
    self.clock.advance(self.cpu_s)
    can_id, dlc, data = rcan.FRAME.unpack(raw)
    assert can_id & rcan.EFF_FLAG, "RobStride frames have 29-bit ids"
    ext = can_id & rcan.EFF_MASK
    self._cmd_at = self._slot(self.clock.t)
    self.sent += 1
    self._command((ext >> 24) & 0x1F, (ext >> 8) & 0xFFFF, ext & 0xFF, data[:dlc])
    return len(raw)

  def recvmsg(self, n, ancsize):
    self.clock.advance(self.cpu_s)
    if not self.inbox or self.inbox[0][0] > self.clock.t:
      raise BlockingIOError
    t, _n, raw = self.inbox.pop(0)
    sec = int(t)
    return raw, [(socket.SOL_SOCKET, rcan.SO_TIMESTAMP, rcan.TIMEVAL.pack(sec, int((t - sec) * 1e6)))], 0, None

  def arrive(self, t, raw):
    self.seq += 1
    bisect.insort(self.inbox, (t, self.seq, raw))

  # --- the motors ---
  def _reply(self, comm, extra, data):
    if self.rng.random() < self.drop:
      return
    off_wire = self._slot(self._cmd_at + self.motor_s)
    can_id = rcan.EFF_FLAG | ((comm & 0x1F) << 24) | ((extra & 0xFFFF) << 8) | rm.at.HOST_ID
    self.arrive(off_wire + self.usb_s + self.rng.random() * self.usb_jitter,
                rcan.FRAME.pack(can_id, len(data), bytes(data).ljust(8, b"\x00")))


def can_bus(clock, ser):
  """robstride_can.Bus on the simulated adapter, on the simulated clock."""
  rcan.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep, time=clock.monotonic)
  return rcan.Bus(sock=ser)


def leg_walk(tilt_deg=-10.0, sign=+1, slow=8.0, cycles=2, snag_deg=None, knee_missing=False, drop=0.0, seed=1, ladder="",
             J_hip=0.12, span="walk", shin_phase_deg=-15.0, knee_sign=None, J_knee=0.028):
  """Leg D (RigD) through the real Motor class on a simulated adapter (SimSerial). snag_deg: once the walk starts,
  something catches the shin past that knee angle."""
  rig = RigD(tilt=tilt_deg * DEG, sign=sign, seed=seed, J_hip=J_hip, J_knee=J_knee, shin_phase_deg=shin_phase_deg,
             knee_sign=knee_sign)
  clock = Clock(rig)
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  ser = SimSerial(clock, {2: rig.hip} if knee_missing else {2: rig.hip, 3: rig.knee}, drop=drop, seed=seed)
  rig.watchdog = ser.watchdog
  seen = []
  if snag_deg:  # from the walk on (both motors stay on now: watch for the walk's first rows)
    def arm():
      if seen and seen[-1][1] == "walk":
        rig.knee.catch_at = snag_deg * DEG
      else:
        clock.events.append((clock.t + 0.05, arm))
    clock.events.append((0.05, arm))
  bus = rm.at.Bus.__new__(rm.at.Bus)
  bus.ser, bus.rx = ser, b""
  hip, knee = rm.Motor(bus, 2), rm.Motor(bus, 3)
  args = Namespace(slow=slow, cycles=cycles, kp=20.0, margin=8 * DEG, ticks=4000, save=None, knee_id=3, ladder=ladder, span=span)
  rc, err = None, None
  real_run2 = rm.run2

  def run2(legs, dur, rows, tag, *a, **k):  # which part of the test is running (for the snag)
    seen.append((rows, tag))
    return real_run2(legs, dur, rows, tag, *a, **k)

  rm.run2 = run2
  try:
    rc = rm.cmd_leg_walk(hip, knee, args)
  except rm.Abort as e:
    err = str(e)
  finally:
    rm.run2 = real_run2
    knee.disable()
    hip.disable()
  q_off, qk_off = rig.hip.q, rig.knee.q
  hit_before, khit_before = rig.hip.max_hit_speed, rig.knee.max_hit_speed
  clock.advance(3.0)
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), q_at_off=q_off / DEG, q_end=rig.hip.q / DEG,
                   hit_after_off=rig.hip.max_hit_speed if rig.hip.max_hit_speed > hit_before else 0.0, t=clock.t,
                   max_hip_deg=rig.hip.q_max / DEG, max_knee_deg=rig.knee.q_max / DEG, qk_at_off=qk_off / DEG,
                   qk_end=rig.knee.q / DEG, tags=[t for _r, t in seen],
                   knee_hit_after_off=rig.knee.max_hit_speed if rig.knee.max_hit_speed > khit_before else 0.0)


class LegWalkTest(unittest.TestCase):
  """Leg D: the hip carrying the whole leg (~5 N*m level), the knee the shin + ankle motors + foot (~1.15)."""

  def test_walks_in_the_air(self):
    r = leg_walk()
    self.assertEqual(r.rc, 0, r.err)
    res = r.result
    self.assertAlmostEqual(res["knee_weight_level_nm"], 1.15, delta=0.15)
    self.assertAlmostEqual(res["hip_weight_level_nm"], 5.06, delta=0.3)
    self.assertLess(res["knee_follow_rms"], rm.LEGD_COUPLE_RMS)
    self.assertLess(res["hip_worst_err_deg"], 4.0)
    self.assertLess(res["knee_worst_err_deg"], 4.0)
    self.assertLess(res["hip_worst_torque"], rm.KNEE_SWING_TQ)
    self.assertLess(res["knee_worst_torque"], rm.KNEE_SWING_TQ)
    self.assertLess(res["missed_hip"] + res["missed_knee"], res["ticks"] * 0.02)
    self.assertGreater(res["loop_hz"], 90.0)
    self.assertGreater(res["stride_s"], 5.0)
    self.assertLess(r.max_hip_deg, 70.0)  # never near the vice (~109 deg from straight on the bench)
    self.assertLess(r.max_knee_deg, 70.0)
    self.assertLess(r.hit_after_off, 0.05)  # set down on its straight stop, not dropped
    self.assertLess(r.knee_hit_after_off, 0.05)
    self.assertLess(abs(r.qk_end - r.qk_at_off), 1.0)  # the shin was left where it rests

  def test_shin_hanging_bent_works_too(self):
    r = leg_walk(shin_phase_deg=+15.0)  # if the CAD is wrong about which way the shin hangs
    self.assertEqual(r.rc, 0, r.err)
    self.assertLess(r.knee_hit_after_off, 0.05)
    self.assertLess(abs(r.qk_end - r.qk_at_off), 1.0)

  def test_speed_ladder(self):
    r = leg_walk(ladder="8,4,2,1", cycles=2)
    self.assertEqual(r.rc, 0, r.err)  # climbs as far as it safely can, never aborts
    res = r.result
    self.assertGreaterEqual(len(res["rungs"]), 2)
    for x in res["rungs"]:
      self.assertLess(x["hip_worst_torque"], rm.KNEE_SWING_TQ)
      self.assertLess(x["knee_worst_torque"], rm.KNEE_SWING_TQ)
      self.assertLess(x["hip_peak_torque"], rm.ABORT_TORQUE_HIP)
      self.assertLess(x["knee_peak_torque"], rm.ABORT_TORQUE)
    self.assertLess(r.max_hip_deg, 70.0)
    self.assertLess(r.hit_after_off, 0.05)
    self.assertLess(r.knee_hit_after_off, 0.05)

  def test_speed_ladder_stops_climbing_when_the_leg_is_heavier_to_swing(self):
    r = leg_walk(ladder="8,4,2,1", cycles=2, J_hip=0.45)  # 3x the inertia the feed-forward assumes
    self.assertEqual(r.rc, 0, r.err)  # not an abort: it just doesn't go faster
    res = r.result
    self.assertIn("stopped_because", res)
    self.assertLess(len(res["rungs"]), 4)

  def test_full_range(self):
    r = leg_walk(span="full")
    self.assertEqual(r.rc, 0, r.err)
    res = r.result
    for got, want in zip(res["hip_band_deg"] + res["knee_band_deg"], (10, 80, 5, 90)):
      self.assertAlmostEqual(got, want, delta=1.0)  # the smooth fit rounds the corners a little
    self.assertLess(r.max_hip_deg, 93.0)  # the weight lift tops out 10 deg above the walk; the vice is ~100 on the bench
    self.assertGreater(r.max_hip_deg, 78.0)
    self.assertLess(r.max_knee_deg, 95.0)  # T4D's stop at 100
    self.assertLess(r.hit_after_off, 0.05)
    self.assertLess(r.knee_hit_after_off, 0.05)

  def test_cross_pull_fed_forward(self):  # run 198: the shin's swing pulls on the hip; fed forward, 2x stays well in
    r = leg_walk(ladder="8,2", cycles=2)
    self.assertEqual(r.rc, 0, r.err)
    two = r.result["rungs"][-1]
    self.assertEqual(two["slow"], 2.0)
    self.assertLess(two["hip_p99_torque"], 0.6)  # without the cross-pull the two-link sim leg needs 0.76 (stops at 2x)
    self.assertLess(two["knee_p99_torque"], 0.6)

  def test_ladder_goes_no_faster_than_1_5(self):  # the sim's own speed trips the hip's check (LADDER_FASTEST)
    r = leg_walk(ladder="8,1", cycles=1)
    self.assertEqual(r.rc, 0, r.err)
    self.assertEqual([g["slow"] for g in r.result["rungs"]], [8.0, rm.LADDER_FASTEST])

  def test_ladder_must_go_faster(self):
    r = leg_walk(ladder="4,8")
    self.assertEqual(r.rc, 2)

  def test_some_lost_replies_dont_stop_it(self):
    r = leg_walk(drop=0.03, seed=4)
    self.assertEqual(r.rc, 0, r.err)
    self.assertGreater(r.result["missed_hip"] + r.result["missed_knee"], 0)

  def test_leg_not_hanging_straight_refuses(self):
    r = leg_walk(tilt_deg=100.0)  # L4a's beam clamped sideways: the leg hangs out near level
    self.assertNotEqual(r.rc, 0)
    self.assertLess(r.hit_after_off, 0.3)
    self.assertLess(r.knee_hit_after_off, 0.3)

  def test_motors_turning_the_other_way_refuse(self):
    r = leg_walk(sign=-1)  # if STRAIGHT_DIR were wrong, the "straight" search would bend the knee: caught
    self.assertNotEqual(r.rc, 0)
    self.assertNotIn("hip_straight_deg", r.result)  # the hip never moved
    self.assertLess(r.hit_after_off, 0.3)
    self.assertLess(r.knee_hit_after_off, 0.3)

  def test_hip_turning_the_other_way_refuses(self):
    r = leg_walk(sign=-1, knee_sign=+1)  # the knee right, the hip not: its "straight" search lifts the leg
    self.assertNotEqual(r.rc, 0)
    self.assertIn("other way", r.err)
    self.assertNotIn("rungs", r.result)
    self.assertLess(r.hit_after_off, 0.3)
    self.assertLess(r.knee_hit_after_off, 0.3)

  def test_snag_mid_walk_stops_both_and_lowers_the_leg(self):
    r = leg_walk(snag_deg=40.0)  # once walking, something catches the shin at 40 deg bent (the walk goes to 52)
    self.assertNotEqual(r.rc, 0, "should have aborted")
    self.assertIn("torque", r.err)  # the knee pushing on the snag, or the hip feeling the knee push back on the thigh
    self.assertLess(r.hit_after_off, 0.3)
    self.assertLess(r.knee_hit_after_off, 0.3)
    self.assertLess(r.q_at_off, 0.0)  # carried down to its stop before switching off, not dropped from the walk

  def test_knee_not_answering_never_moves_the_hip(self):
    r = leg_walk(knee_missing=True)
    self.assertNotEqual(r.rc, 0)
    self.assertNotIn("knee_straight_deg", r.result)
    self.assertNotIn("hip_straight_deg", r.result)

  def test_old_stub_refuses(self):
    """The leg D tool on the old light knee stub: refused (its numbers are for the real shin)."""
    orig = RigD.A_T, RigD.B_S
    RigD.A_T, RigD.B_S = 1.39, 0.031
    try:
      r = leg_walk()
    finally:
      RigD.A_T, RigD.B_S = orig
    self.assertNotEqual(r.rc, 0)
    self.assertIn("shin", r.err)


class RealMotorTest(unittest.TestCase):
  def test_hip_swing_over_the_simulated_adapter(self):
    """The single-motor tools through the real Motor class and bus timing (the knee motor on the bus, switched off)."""
    rig = Rig2(tilt=-10 * DEG)
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    rm.RESULT.clear()
    ser = SimSerial(clock, {2: rig.hip, 3: rig.knee})
    rig.watchdog = ser.watchdog
    bus = rm.at.Bus.__new__(rm.at.Bus)
    bus.ser, bus.rx = ser, b""
    hip = rm.Motor(bus, 2)
    args = Namespace(speed=0.35, margin=8 * DEG, cycles=2, kp=20.0, ticks=4000, save=None)
    try:
      rc = rm.cmd_knee_swing(hip, args, heavy=True)
    finally:
      hip.disable()
    self.assertEqual(rc, 0)
    self.assertAlmostEqual(rm.RESULT["range_deg"], 115.0, delta=4.0)
    self.assertAlmostEqual(rm.RESULT["weight_level_nm"], 1.41, delta=0.2)


class BusTestTest(unittest.TestCase):
  def test_bus_test_over_the_simulated_adapter(self):
    rig = Rig2(tilt=-10 * DEG)
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    rm.RESULT.clear()
    ser = SimSerial(clock, {2: rig.hip, 3: rig.knee})
    rig.watchdog = ser.watchdog
    bus = rm.at.Bus.__new__(rm.at.Bus)
    bus.ser, bus.rx = ser, b""
    motors = [rm.Motor(bus, 2), rm.Motor(bus, 3)]
    args = Namespace(rates="100,333", seconds=1.0, ticks=4000)
    try:
      rc = rm.cmd_bus_test(motors, args)
    finally:
      motors[0].disable()
    self.assertEqual(rc, 0)
    rows = {(r["rate"], r["together"]): r for r in rm.RESULT["bus"]}
    self.assertEqual(len(rows), 4)
    for together in (False, True):
      r = rows[(100.0, together)]
      self.assertGreater(r["achieved_hz"], 95)
      self.assertTrue(all(m["missed_pct"] < 2 for m in r["motors"]), r)
    # 333 Hz: a 3 ms tick can't wait for a second reply 4.6 ms out (the simulated adapter answers one at a time); the
    # late reply, arriving just after the next command, must not count as a 0.2 ms answer to it
    knee = rows[(333.0, False)]["motors"][1]
    self.assertTrue(knee["missed_pct"] > 50 or (knee["p50_ms"] or 9) > 1.0, knee)
    self.assertLess(abs(math.degrees(rig.hip.q) - (-5)), 3)  # nothing moved: the leg still on its stop


class BusStashTest(unittest.TestCase):
  def test_two_motors_share_one_bus(self):
    """Replies from the other motor read during one motor's poll are kept for it (leg-walk), not dropped."""
    import struct

    frames = []
    for dev in (3, 2):
      extra = dev | (2 << 14)  # running
      frames.append((rm.at.OPERATION_STATUS, extra, 0xFD, struct.pack(">HHHH", 0x8000, 0x8000, 0x8000, 250)))

    class Bus:
      def recv(self, seconds):
        while frames:
          yield frames.pop(0)

    bus = Bus()
    hip, knee = rm.Motor(bus, 2), rm.Motor(bus, 3)
    hip.t_tx = knee.t_tx = rm.time.monotonic() - 1.0
    self.assertIsNotNone(hip.poll())  # reads both frames, keeps the knee's
    self.assertIsNotNone(knee.poll())  # gets it without a new frame on the bus
    self.assertIsNone(knee.poll())


class SimTest(unittest.TestCase):
  def test_hip_swing_carries_the_leg(self):
    r = swing(1.15, heavy=True)
    self.assertEqual(r.rc, 0, r.err)
    self.assertAlmostEqual(r.result["range_deg"], 115.0, delta=4.0)
    self.assertAlmostEqual(r.result["weight_level_nm"], 1.15, delta=0.2)
    self.assertLess(r.result["worst_torque"], rm.KNEE_SWING_TQ)
    self.assertLess(abs(r.q_at_off), 10.0)  # let go near hanging
    self.assertLess(r.hit_after_off, 0.3)  # nothing dropped on a stop

  def test_old_knee_swing_cannot_carry_the_leg(self):
    r = swing(1.15, heavy=False)  # the reason for hip-swing: the weight reads as a stop (or the swing aborts)
    self.assertNotEqual(r.rc, 0)

  def test_knee_swing_unchanged_on_a_light_shin(self):
    r = swing(0.05, heavy=False)
    self.assertEqual(r.rc, 0, r.err)
    self.assertAlmostEqual(r.result["range_deg"], 115.0, delta=4.0)

  def test_hip_swing_on_a_light_load(self):
    r = swing(0.05, heavy=True)
    self.assertEqual(r.rc, 0, r.err)

  def test_snag_mid_swing_lowers_the_leg(self):
    r = swing(1.15, heavy=True, catch_deg=70.0)  # something catches the leg at 70 deg: range short -> not swinging
    self.assertNotEqual(r.rc, 0)
    self.assertIn("range", r.err)
    self.assertLess(abs(r.q_at_off), 12.0)  # lowered before switching off
    self.assertLess(r.hit_after_off, 0.3)

  def test_leg_hanging_past_the_straight_stop_is_set_down_on_it(self):
    r = swing(1.41, heavy=True, tilt_deg=-10.0)  # run 138: the vice tilts the rig, the leg hangs past the straight stop
    self.assertEqual(r.rc, 0, r.err)
    self.assertLess(r.hit_after_off, 0.05)  # already resting on the stop when switched off: no fall onto it
    self.assertLess(abs(r.q_end - r.q_at_off), 1.0)

  def test_a_lost_timeout_read_is_asked_again(self):
    r = swing(0.05, heavy=False, lost_reads=2)  # run 135: no answer to the read-back; asked again, it answers
    self.assertEqual(r.rc, 0, r.err)
    r = swing(0.05, heavy=False, lost_reads=3)  # never answers: still refuses to enable
    self.assertIn("did not stick", r.err)

  def test_heavier_than_expected_refuses(self):
    r = swing(2.9, heavy=True)
    self.assertNotEqual(r.rc, 0)
    self.assertLess(abs(r.q_at_off), 12.0)


class AnkleRig:
  """Leg D's foot on its two ankle motors (M04 'hi' at CAN 4, M05 'lo' at CAN 5), the leg hanging still. State: the foot's
  pitch / roll and their rates; the motors' crank turns follow through the linkage (the rotors' 0.010 kg m^2 each, mapped
  through it, are most of the inertia). The 'true' linkage can differ from the tool's (rods set 0.3 mm off), and so can
  the stops. A hand holds the foot at scripted poses (moving there at 60 deg/s) while the motors are off."""

  def __init__(self, signs=(-1, -1), offs=(0.4, -1.1), stops=((-34.0, 21.0), (-14.0, 14.0)), rod_err=(0.3, -0.3),
               hand=(), obstacle=None, seed=1):
    self.geom = {k: dict(v, rod=v["rod"] + e) for (k, v), e in zip(rm.ANKLE_GEOM.items(), rod_err)}
    self.q, self.qd = [-0.25, 0.0], [0.0, 0.0]  # hangs a little toe-up (heel-heavy)
    self.stops = [tuple(x * DEG for x in s) for s in stops]
    self.hand = list(hand)  # [(t, (pitch, roll) deg or None)]
    self.hand_q = None
    self.obstacle = obstacle  # (t_from, pitch deg): from that time, something stops the toe going further down
    self.t = 0.0
    self.motors = [AnkleMotor(self, i, signs[i], offs[i], seed + i) for i in range(2)]
    self.watchdog = None
    self._jac_at, self._J = None, None
    self.th = list(rm.ankle_ik(*self.q, self.geom))
    self.q_hist = []

  def jac(self):
    if self._jac_at is None or max(abs(a - b) for a, b in zip(self._jac_at, self.q)) > 0.005:
      e = 1e-5
      fp, fm = rm.ankle_ik(self.q[0] + e, self.q[1], self.geom), rm.ankle_ik(self.q[0] - e, self.q[1], self.geom)
      gp, gm = rm.ankle_ik(self.q[0], self.q[1] + e, self.geom), rm.ankle_ik(self.q[0], self.q[1] - e, self.geom)
      self._J = [[(fp[i] - fm[i]) / (2 * e), (gp[i] - gm[i]) / (2 * e)] for i in range(2)]  # d theta_i / d q_j
      self._jac_at = list(self.q)
    return self._J

  def step(self, dt):
    if self.watchdog:
      self.watchdog()
    self.t += dt
    while self.hand and self.hand[0][0] <= self.t:
      tgt = self.hand.pop(0)[1]
      self.hand_target = None if tgt is None else [tgt[0] * DEG, tgt[1] * DEG]
      if tgt is None:
        self.hand_q = None
      elif self.hand_q is None:
        self.hand_q = list(self.q)
    J = self.jac()
    w_th = [J[i][0] * self.qd[0] + J[i][1] * self.qd[1] for i in range(2)]
    self.th = list(rm.ankle_ik(*self.q, self.geom))
    tq_th = []
    for i, m in enumerate(self.motors):
      t_m = 0.0
      if m.on and m.cmd:
        pos, vel, kp, kd, tff = m.cmd
        t_m = kp * (pos - m.p()) + kd * (vel - m.sign * w_th[i]) + tff
        t_m = max(-17.0, min(17.0, t_m))
      m.tau_m, m.w = t_m, w_th[i]
      tq_th.append(m.sign * t_m - 0.15 * math.tanh(w_th[i] / 0.01))  # the motor's torque and its friction, on theta
    tq = [J[0][j] * tq_th[0] + J[1][j] * tq_th[1] for j in range(2)]  # on the foot: J^T tau
    tq[0] += 0.265 * 9.81 * (-0.010 * math.cos(self.q[0]) - 0.030 * math.sin(self.q[0]))  # weight: heel-heavy, below A
    for j, (lo, hi) in enumerate(self.stops):
      for edge, s in ((lo, 1), (hi, -1)):
        pen = (edge - self.q[j]) * s
        if pen > 0:
          tq[j] += s * 300.0 * pen - 2.0 * self.qd[j]
    if self.obstacle and self.t >= self.obstacle[0] and self.q[0] > self.obstacle[1] * DEG:
      tq[0] -= 300.0 * (self.q[0] - self.obstacle[1] * DEG) + 2.0 * self.qd[0]
    if self.hand_q is not None:  # the hand: a firm spring to a target that moves at 60 deg/s toward the pose
      for j in range(2):
        d = self.hand_target[j] - self.hand_q[j]
        self.hand_q[j] += max(-60 * DEG * dt, min(60 * DEG * dt, d))
        tq[j] += 40.0 * (self.hand_q[j] - self.q[j]) - 1.0 * self.qd[j]
    jr = rm.J_ROTOR
    M = [[jr * (J[0][a] * J[0][b] + J[1][a] * J[1][b]) + (0.0008 if a == b else 0.0) for b in range(2)] for a in range(2)]
    det = M[0][0] * M[1][1] - M[0][1] * M[1][0]
    acc = [(tq[0] * M[1][1] - tq[1] * M[0][1]) / det, (M[0][0] * tq[1] - M[1][0] * tq[0]) / det]
    for j in range(2):
      self.qd[j] += acc[j] * dt
      self.q[j] += self.qd[j] * dt


class AnkleMotor:
  """One ankle motor as SimSerial sees it (the Joint interface)."""

  def __init__(self, rig, i, sign, off, seed):
    self.rig, self.i, self.sign, self.off = rig, i, sign, off
    self.on, self.cmd, self.tau_m, self.w = False, None, 0.0, 0.0
    self.rng = random.Random(seed)

  def p(self):
    return self.off + self.sign * self.rig.th[self.i]


def circle(t0=2.0, roll=22.0, down=26.0, laps=1, end=(-45.0, 22.0), hold=6.0, pause=None):
  """The builder's hand circling the foot past every stop (the rig stops it), then holding `end` (the toe-up + outer-up corner)
  and letting go. pause: a pose held 4 s after the circling, before the end pose."""
  way = [(-45.0, 0.0), (-45.0, roll), (0.0, roll), (down, roll), (down, 0.0), (down, -roll), (0.0, -roll), (-45.0, -roll),
         (-45.0, 0.0)]
  out, t = [], t0
  for _ in range(laps):
    for w in way:
      out.append((t, w))
      t += 2.0
  if pause:
    out.append((t, pause))
    t += 4.0
  out.append((t, end))
  out.append((t + hold, None))
  return tuple(out)


CAL_HAND = circle()


def ankle_swing(hand=CAL_HAND, swap=False, span="small", obstacle=None, kp=15.0, **kw):
  """The real Motor class over SimSerial on the ankle rig. The builder's hand: level (1.5 deg off), toe up past the stop,
  toe down past it, outer edge up past it, let go."""
  rig = AnkleRig(hand=hand, obstacle=obstacle, **kw)
  clock = Clock(rig)
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  devs = {5: rig.motors[0], 4: rig.motors[1]} if swap else {4: rig.motors[0], 5: rig.motors[1]}
  ser = SimSerial(clock, devs)
  rig.watchdog = ser.watchdog
  bus = rm.at.Bus.__new__(rm.at.Bus)
  bus.ser, bus.rx = ser, b""
  hi, lo = rm.Motor(bus, 4), rm.Motor(bus, 5)
  args = Namespace(kp=kp, speed=0.15, cycles=2, margin=8 * DEG, span=span, lo_id=5, ticks=4000, save=None, from_csv=None)
  rc, err = None, None
  buf = io.StringIO()
  try:
    with contextlib.redirect_stdout(buf):
      rc = rm.cmd_ankle_swing(hi, lo, args)
  except rm.Abort as e:
    err = str(e)
  finally:
    hi.disable()
    lo.disable()
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), rig=rig, t=clock.t, out=buf.getvalue())



def foot_record(hand=CAL_HAND, seconds=40.0, swap=False, **kw):
  """robstride_move foot-record (read only) over SimSerial on the ankle rig, the builder's hand moving the foot."""
  rig = AnkleRig(hand=hand, **kw)
  clock = Clock(rig)
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  devs = {5: rig.motors[0], 4: rig.motors[1]} if swap else {4: rig.motors[0], 5: rig.motors[1]}
  ser = SimSerial(clock, devs)
  rig.watchdog = ser.watchdog
  bus = rm.at.Bus.__new__(rm.at.Bus)
  bus.ser, bus.rx = ser, b""
  hi, lo = rm.Motor(bus, 4), rm.Motor(bus, 5)
  args = Namespace(seconds=seconds, lo_id=5, save=None)
  rc, err, buf = None, None, io.StringIO()
  try:
    with contextlib.redirect_stdout(buf):
      rc = rm.cmd_foot_record(hi, lo, args)
  except rm.Abort as e:
    err = str(e)
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), rig=rig, out=buf.getvalue())


class FootRecordTest(unittest.TestCase):
  """2026-12-07: read only, the builder moves the foot himself; nothing is ever switched on."""

  def test_records_and_fits_the_stops(self):
    r = foot_record(hand=circle(laps=2), seconds=45.0)
    self.assertEqual(r.rc, 0, r.err)
    res = r.result
    self.assertGreater(res["samples"], 500)
    self.assertGreaterEqual(res["cover_pitch"], 0.9)
    self.assertGreaterEqual(res["cover_roll"], 0.9)
    st = res["free_stops_deg"]  # the sim's stops pushed ~1 deg: toe-up taken as -35, toe down ~+22, roll ~+-15
    self.assertAlmostEqual(st["toe-down"], 22.0, delta=1.5)
    self.assertAlmostEqual(st["outer-up"] - st["inner-up"], 30.0, delta=2.0)
    self.assertFalse(any(m.cmd and m.cmd[2] > 0 for m in r.rig.motors))  # never stiffened
    self.assertFalse(any(m.cmd for m in r.rig.motors))  # never even sent a motion command

  def test_nobody_touching_it_just_records(self):
    r = foot_record(hand=(), seconds=12.0)
    self.assertEqual(r.rc, 0, r.err)
    self.assertNotIn("free_stops_deg", r.result)
    self.assertIn("not enough", r.out)

  def test_refuses_bad_settings(self):
    self.assertEqual(foot_record(seconds=5.0).rc, 2)


def record_then_swing(cut=None, slip_deg=0.0, span="small", swings=1, obstacle=None, rest=False):
  """foot-record (read only, saved), then ankle-swing --from-csv on the same rig and bus, the foot left hanging.
  cut: "power" (canTimeout cleared, both readings one 46.45 deg slice off: what a power cycle does to the hanging foot),
  or "other" (another test wrote canTimeout). slip_deg: M04's crank slips on its shaft by that much."""
  # rest: the hand ends by leaving the foot near where it hangs (17 toe up), not on the toe-up corner
  rig = AnkleRig(hand=circle(laps=2, end=(-17.0, 0.0)) if rest else circle(laps=2), obstacle=obstacle)
  clock = Clock(rig)
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  ser = SimSerial(clock, {4: rig.motors[0], 5: rig.motors[1]})
  rig.watchdog = ser.watchdog
  bus = rm.at.Bus.__new__(rm.at.Bus)
  bus.ser, bus.rx = ser, b""
  hi, lo = rm.Motor(bus, 4), rm.Motor(bus, 5)
  path = str(Path(tempfile.mkdtemp()) / "run_901.csv")
  buf = io.StringIO()
  with contextlib.redirect_stdout(buf):
    rc_rec = rm.cmd_foot_record(hi, lo, Namespace(seconds=45.0, lo_id=5, save=path))
  rec = dict(rm.RESULT)
  if cut in ("power", "power-still"):  # "power": both readings one slice off; "power-still": the foot read as before
    ser.timeout[4] = ser.timeout[5] = 0
    if cut == "power":
      for m in rig.motors:
        m.off += 2 * math.pi / 7.75
  elif cut == "other":
    ser.timeout[4] = 4000
  rig.motors[0].off += slip_deg * DEG
  out = []
  for _ in range(swings):
    rm.RESULT.clear()
    args = Namespace(kp=15.0, speed=0.15, cycles=2, margin=8 * DEG, span=span, lo_id=5, ticks=4000, save=None, from_csv=path)
    rc, err = None, None
    try:
      with contextlib.redirect_stdout(buf):
        rc = rm.cmd_ankle_swing(hi, lo, args)
    except rm.Abort as e:
      err = str(e)
    finally:
      hi.disable()
      lo.disable()
    out.append(Namespace(rc=rc, err=err, result=dict(rm.RESULT), timeouts=dict(ser.timeout)))
  return Namespace(rc_rec=rc_rec, rec=rec, swings=out, ser=ser, rig=rig, stamp=rm._cal_stamp(path), out=buf.getvalue())


class AnkleFromRecordingTest(unittest.TestCase):
  """2026-12-07: the ankle swing calibrated from a read-only recording (run 176's way) instead of by hand; only while the
  power has stayed on (the RS01 loses its place by 46.45 deg slices at power-up)."""

  def test_swings_from_the_recording_twice(self):
    r = record_then_swing(swings=2)
    self.assertEqual(r.rc_rec, 0)
    for sw in r.swings:
      self.assertEqual(sw.rc, 0, sw.err)
      self.assertTrue(sw.result["ankle_cal_from"].endswith("run_901.csv"))
      self.assertEqual(sw.result["ankle_pitch_band_deg"], [-15.0, 10.0])
      self.assertLess(sw.result["foot_worst_err_deg"], 3.0)
      st = sw.result["ankle_stops_deg"]
      self.assertAlmostEqual(st["toe-up"][0], -35.0, delta=1.0)
      self.assertAlmostEqual(st["outer-up"][1] - st["inner-up"][1], 29.0, delta=2.5)
      self.assertEqual(sw.timeouts[4], r.stamp)  # marked again for the next one
      self.assertEqual(sw.timeouts[5], r.stamp)

  def test_full_span_from_the_recording(self):
    r = record_then_swing(span="full")
    sw = r.swings[0]
    self.assertEqual(sw.rc, 0, sw.err)
    lo, hi = sw.result["ankle_pitch_band_deg"]
    self.assertAlmostEqual(lo, -27.0, delta=1.5)
    self.assertAlmostEqual(hi, 12.0, delta=0.5)  # toe down capped at the CAD's +20 less the margin (D5's horn)

  def test_power_cut_with_a_slip_refuses(self):
    r = record_then_swing(cut="power", rest=True)
    sw = r.swings[0]
    self.assertIsNone(sw.rc)
    self.assertIn("can't tell for sure", sw.err)
    self.assertEqual(r.ser.enables[4] + r.ser.enables[5], 0)

  def test_power_cut_foot_where_it_was_runs(self):  # 2026-12-07 run 193: after the power cut, the same readings
    r = record_then_swing(cut="power-still", rest=True)
    sw = r.swings[0]
    self.assertEqual(sw.rc, 0, sw.err)
    self.assertTrue(sw.result["ankle_slice_checked"])
    self.assertEqual(sw.timeouts[4], r.stamp)  # marked again after the clean run

  def test_another_test_in_between_still_runs(self):
    r = record_then_swing(cut="other", rest=True)
    self.assertEqual(r.swings[0].rc, 0, r.swings[0].err)

  def test_power_cut_foot_left_on_a_corner_refuses(self):  # its readings fit more than one place
    r = record_then_swing(cut="power-still")
    self.assertIn("can't tell for sure", r.swings[0].err)
    self.assertEqual(r.ser.enables[4] + r.ser.enables[5], 0)

  def test_crank_slipped_refuses(self):
    r = record_then_swing(slip_deg=40.0)
    self.assertIn("never went", r.swings[0].err)
    self.assertEqual(r.ser.enables[4] + r.ser.enables[5], 0)

  def test_abort_with_motors_on_is_not_marked_again(self):
    r = record_then_swing(obstacle=(46.0, 4.0))  # after the recording, something stops the toe at 4 deg down
    first = r.swings[0]
    self.assertIsNotNone(first.err)  # stopped by the torque limit or the foot straying, with the motors on
    self.assertGreater(r.ser.enables[4], 0)
    self.assertNotEqual(first.timeouts[4], r.stamp)  # not marked again: the next run checks every slice instead

class AnkleKinematicsTest(unittest.TestCase):
  def test_forward_undoes_inverse(self):
    for p, r in ((0, 0), (-35, 0), (20, 0), (0, 15), (0, -15), (-35, 15), (20, -15), (-20, 8)):
      th = rm.ankle_ik(p * DEG, r * DEG)
      q = rm.ankle_fk(*th)
      self.assertAlmostEqual(q[0] / DEG, p, places=4)
      self.assertAlmostEqual(q[1] / DEG, r, places=4)

  def test_cranks_level_where_the_rods_hang_straight(self):
    th = rm.ankle_ik(-7.5 * DEG, 0.0)  # pushrod.Rods.mid: the rods were sized hanging vertical there
    self.assertLess(max(abs(x) for x in th), 0.2 * DEG)

  def test_matches_the_cad_numbers(self):
    # calf.crank_angle (approximate symmetric model, 2026-12-06): toe up 35 -> both ~+33.6, roll 15 -> hi ~-21, lo ~+5
    up, roll = rm.ankle_ik(-35 * DEG, 0.0), rm.ankle_ik(0.0, 15 * DEG)
    self.assertAlmostEqual(up[0] / DEG, 35.2, delta=0.5)
    self.assertAlmostEqual(up[1] / DEG, 33.6, delta=0.5)
    self.assertAlmostEqual(roll[0] / DEG, -20.0, delta=0.5)
    self.assertAlmostEqual(roll[1] / DEG, 4.3, delta=0.5)


class AnkleSwingTest(unittest.TestCase):
  def test_calibrates_and_sweeps(self):
    r = ankle_swing()
    self.assertEqual(r.rc, 0, r.err)
    res = r.result
    self.assertEqual(res["ankle_sign"], [-1.0, -1.0])
    # true stops -34 / +21 / +-14, pushed ~1 deg into by the hand (the sim's stops give a little); the toe-up end is taken
    # as the CAD's -35, so the others read as pushed: ~+22, +-15
    stops = res["ankle_stops_deg"]
    self.assertAlmostEqual(stops["toe-up"][0], -35.0, delta=1.0)
    self.assertAlmostEqual(stops["toe-down"][0], 22.0, delta=1.5)
    self.assertAlmostEqual(stops["inner-up"][1], -14.0, delta=1.5)
    self.assertAlmostEqual(stops["outer-up"][1], 14.0, delta=1.5)
    self.assertLess(res["foot_worst_err_deg"], 2.5)
    self.assertLess(max(res["M04_peak_torque"], res["M05_peak_torque"]), rm.ANKLE_TQ)
    self.assertGreater(res["loop_hz"], 90.0)
    self.assertEqual(res["ankle_pitch_band_deg"], [-15.0, 10.0])
    self.assertEqual(res["ankle_roll_band_deg"], [-6.0, 6.0])

  def test_full_span_stays_inside_the_stops(self):
    r = ankle_swing(span="full")
    self.assertEqual(r.rc, 0, r.err)
    lo, hi = r.result["ankle_pitch_band_deg"]
    self.assertAlmostEqual(lo, -35.0 + 8, delta=1.5)
    self.assertAlmostEqual(hi, 20.0 - 8, delta=1.5)

  def test_other_offsets(self):
    r = ankle_swing(offs=(2.0, 0.3))
    self.assertEqual(r.rc, 0, r.err)

  def test_motors_turning_against_each_other_refuse(self):
    r = ankle_swing(signs=(-1, 1))
    self.assertNotEqual(r.rc, 0)
    self.assertIn("against each other", r.err)
    self.assertFalse(any(m.cmd and m.cmd[2] > 0 for m in r.rig.motors))

  def test_both_directions_reversed_reads_the_corner_as_toe_down(self):
    r = ankle_swing(signs=(1, 1))
    self.assertNotEqual(r.rc, 0)
    self.assertIn("TOE DOWN", r.err)
    self.assertFalse(any(m.cmd and m.cmd[2] > 0 for m in r.rig.motors))

  def test_ending_on_the_toe_down_corner_refuses(self):
    r = ankle_swing(hand=circle(end=(26.0, 22.0)))
    self.assertNotEqual(r.rc, 0)
    self.assertIn("SHORT end", r.err)

  def test_a_pause_after_circling_is_not_the_end(self):
    """Runs 172: a pause on the way was taken as the pose. Now a still hold must read as the corner."""
    r = ankle_swing(hand=circle(pause=(0.0, 0.0)))
    self.assertEqual(r.rc, 0, r.err)
    self.assertIn("not the corner yet", r.out)
    self.assertAlmostEqual(r.result["ankle_corner_deg"][0], -35.0, delta=2.0)

  def test_swapped_ids_refuse_before_moving(self):
    r = ankle_swing(swap=True)
    self.assertNotEqual(r.rc, 0)
    self.assertIn("swapped", r.err)
    self.assertFalse(any(m.cmd and m.cmd[2] > 0 for m in r.rig.motors))  # never stiffened

  def test_no_poses_given_times_out_without_moving(self):
    r = ankle_swing(hand=())
    self.assertNotEqual(r.rc, 0)
    self.assertIn("not held", r.err)
    self.assertFalse(any(m.cmd and m.cmd[2] > 0 for m in r.rig.motors))

  def test_hand_arriving_late_still_gets_level(self):
    """Runs 167 / 172: the builder clicks start, then walks to the foot: it hangs still until his hand gets there (here at
    25 s). Nothing counts before the circling has covered the range."""
    r = ankle_swing(hand=circle(t0=25.0))
    self.assertEqual(r.rc, 0, r.err)
    st = rm.RESULT["ankle_stops_deg"]
    self.assertAlmostEqual(st["toe-up"][0], -34.0, delta=2.0)  # the rig's true stops (-34 read as the CAD's -35)
    self.assertAlmostEqual(st["toe-down"][0], 21.0, delta=2.0)

  def test_circling_short_of_the_side_stops_refuses(self):
    r = ankle_swing(hand=circle(roll=8.0, end=(-45.0, 8.0)))
    self.assertNotEqual(r.rc, 0)
    self.assertIn("side to side", r.err)

  def test_something_in_the_way_stops_it(self):
    r = ankle_swing(obstacle=(33.0, 4.0))  # once sweeping, the toe meets something at 4 deg down (the sweep goes to 10)
    self.assertNotEqual(r.rc, 0, "should have aborted")
    self.assertTrue("foot is" in r.err or "torque" in r.err, r.err)

  def test_refuses_bad_settings(self):
    r = ankle_swing(kp=100.0)
    self.assertEqual(r.rc, 2)


class Leg4Rig:
  """Leg D with all four motors: RigD's hip + knee (the shin's weight includes the foot) and AnkleRig's foot on its two
  ankle motors (the hand script from t = 0: the calibration comes first). The foot doesn't feel the shin swinging (its
  rotor-dominated inertia makes that small at these speeds)."""

  def __init__(self, hand=CAL_HAND, obstacle=None, **kw):
    self.leg = RigD(tilt=-10 * DEG, **kw)
    self.ankle = AnkleRig(hand=hand, obstacle=obstacle)
    self.watchdog = None

  def step(self, dt):
    if self.watchdog:
      self.watchdog()
    self.leg.step(dt)
    self.ankle.step(dt)


def leg_walk4(hand=CAL_HAND, obstacle=None, queue=3, send="pairs", rate=50.0, swap=False, ids=(2, 3, 4, 5), drop=0.0,
              cycles=2, seed=1, foot_snag_deg=None, record_first=False, cut=None, ladder="", knee_stop_k=None, can=None, **kw):
  """leg-walk4 through the real Motor class on SimSerial, the adapter holding at most `queue` commands (3: runs 157 /
  159). foot_snag_deg: once the walk starts, something stops the toe coming down past that pitch. Returns the outcome
  plus what the rig did."""
  rig = Leg4Rig(hand=hand, obstacle=obstacle, seed=seed, **kw)
  if knee_stop_k is not None:
    rig.leg.knee.stop_k = knee_stop_k
  clock = Clock(rig)
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  a = rig.ankle.motors
  joints = {2: rig.leg.hip, 3: rig.leg.knee, 4: a[1] if swap else a[0], 5: a[0] if swap else a[1]}
  if can is not None:  # the SocketCAN adapter (can: SimCan's timing, e.g. {} for the defaults)
    ser = SimCan(clock, joints, drop=drop, seed=seed, **can)
    bus = can_bus(clock, ser)
  else:
    ser = SimSerial(clock, joints, drop=drop, seed=seed, queue=queue)
    bus = rm.at.Bus.__new__(rm.at.Bus)
    bus.ser, bus.rx = ser, b""
  rig.watchdog = ser.watchdog
  hip, knee, hi, lo = (rm.Motor(bus, i) for i in ids)
  from_csv = None
  if record_first:  # foot-record first (read only, the hand circling), then the walk calibrated from it, hands off
    from_csv = str(Path(tempfile.mkdtemp()) / "run_902.csv")
    with contextlib.redirect_stdout(io.StringIO()):
      assert rm.cmd_foot_record(hi, lo, Namespace(seconds=45.0, lo_id=ids[3], save=from_csv)) == 0
    rm.RESULT.clear()
    if cut == "power":  # the mark cleared and both ankle readings one slice off
      ser.timeout[ids[2]] = ser.timeout[ids[3]] = 0
      for m in rig.ankle.motors:
        m.off += 2 * math.pi / 7.75
  args = Namespace(slow=8.0, cycles=cycles, kp=20.0, ankle_kp=15.0, margin=8 * DEG, ticks=4000, save=None, knee_id=ids[1],
                   hi_id=ids[2], lo_id=ids[3], rate=rate, send=send, from_csv=from_csv, ladder=ladder)
  rc, err = None, None
  real_run2 = rm.run2

  def run2(legs, dur, rows, tag, *a, **k):  # the snag on the foot arms once the walk begins
    if foot_snag_deg is not None and tag == "walk" and rig.ankle.obstacle is None:
      rig.ankle.obstacle = (clock.t, foot_snag_deg)
    return real_run2(legs, dur, rows, tag, *a, **k)

  rm.run2 = run2
  try:
    rc = rm.cmd_leg_walk4(hip, knee, hi, lo, args)
  except rm.Abort as e:
    err = str(e)
  finally:
    rm.run2 = real_run2
    for m in (hi, lo, knee, hip):
      m.disable()
  q_off, qk_off = rig.leg.hip.q, rig.leg.knee.q
  hit_before, khit_before = rig.leg.hip.max_hit_speed, rig.leg.knee.max_hit_speed
  clock.advance(3.0)
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), rig=rig, ser=ser, t=clock.t, q_at_off=q_off / DEG, from_csv=from_csv,
                   qk_at_off=qk_off / DEG, hit_after_off=rig.leg.hip.max_hit_speed if rig.leg.hip.max_hit_speed > hit_before else 0.0,
                   knee_hit_after_off=rig.leg.knee.max_hit_speed if rig.leg.knee.max_hit_speed > khit_before else 0.0,
                   max_hip_deg=rig.leg.hip.q_max / DEG, max_knee_deg=rig.leg.knee.q_max / DEG, bus=rm.BUS.copy(),
                   can=bus.health() if can is not None else None)


class LegWalk4Test(unittest.TestCase):
  """Leg D, all four motors (2026-12-07): the ankle calibrated by hand, then hip + knee + ankle walking in the air."""

  def test_from_a_recording(self):  # 2026-12-07: the ankle calibrated from foot-record, as runs 183-186 did
    r = leg_walk4(hand=circle(laps=2), record_first=True)
    self.assertEqual(r.rc, 0, r.err)
    self.assertTrue(r.result["ankle_cal_from"].endswith("run_902.csv"))
    self.assertLess(r.result["foot_worst_err_deg"], 3.0)
    stamp = rm._cal_stamp(r.from_csv)
    self.assertEqual((r.ser.timeout[4], r.ser.timeout[5]), (stamp, stamp))  # marked again for the next run

  def test_ladder_from_a_recording_stops_itself(self):  # 2026-12-07 "then the ladder all together"
    r = leg_walk4(hand=circle(laps=2), record_first=True, ladder="8,6,4,3,2,1.5,1", cycles=2)
    self.assertEqual(r.rc, 0, r.err)
    rungs = r.result["rungs"]
    self.assertGreaterEqual(len(rungs), 4)  # the sim's lighter leg climbs to 2x slower at least
    self.assertLess(len(rungs), 7)  # never to the sim's own speed (LADDER_FASTEST)
    self.assertGreaterEqual(rungs[-1]["slow"], rm.LADDER_FASTEST)
    if "stopped_because" in r.result:
      self.assertIn("next speed", r.result["stopped_because"])
    for g in rungs:
      self.assertLess(g["foot_worst_err_deg"], 3.5)
      self.assertLess(max(g["M04_peak_torque"], g["M05_peak_torque"]), 1.1)

  def test_soft_knee_stop(self):  # run 196: the knee's straight stop gives a little; found late, the back-off lagged 4 deg
    r = leg_walk4(knee_stop_k=50.0)
    self.assertEqual(r.rc, 0, r.err)

  def test_from_a_recording_after_a_power_cut_refuses(self):
    r = leg_walk4(hand=circle(laps=2), record_first=True, cut="power")
    self.assertIn("can't tell for sure", r.err)
    self.assertEqual(sum(r.ser.enables.values()), 0)  # nothing switched on

  def test_walks_with_the_ankle(self):
    r = leg_walk4()
    self.assertEqual(r.rc, 0, r.err)
    res = r.result
    self.assertEqual(r.ser.lost, 0)  # in pairs, the 3-deep adapter never overflows
    self.assertEqual(res["ankle_sign"], [-1.0, -1.0])
    self.assertAlmostEqual(res["knee_weight_level_nm"], 1.15, delta=0.15)
    self.assertAlmostEqual(res["hip_weight_level_nm"], 5.06, delta=0.3)
    self.assertLess(res["hip_worst_err_deg"], 4.0)
    self.assertLess(res["knee_worst_err_deg"], 4.0)
    self.assertLess(res["foot_worst_err_deg"], 2.5)
    self.assertLess(max(res["M04_peak_torque"], res["M05_peak_torque"]), rm.ANKLE_TQ)
    self.assertGreater(res["loop_hz"], 45.0)
    self.assertLess(res["late_pct"], 2.0)
    self.assertEqual(res["rate_hz"], 50.0)
    self.assertEqual(res["group"], 2)
    self.assertLess(r.max_hip_deg, 70.0)
    self.assertLess(r.hit_after_off, 0.05)
    self.assertLess(r.knee_hit_after_off, 0.05)
    self.assertEqual(r.bus, {"rate": rm.RATE, "group": 0})  # the bus settings put back for the other tools
    pitch = [q for q in r.result["foot_pitch_band_deg"]]
    self.assertLess(pitch[0], -18.0)  # the sim's stride: toe up ~10-21 deg the whole way
    self.assertGreater(pitch[1], -12.0)

  def test_the_foot_follows_the_stride(self):
    seen = []
    real = rm.LegDAnkle.check

    def spy(self, g_hi, g_lo):
      real(self, g_hi, g_lo)
      if self.q_cmd is not None:
        seen.append((self.q_cmd, self.guess))
    rm.LegDAnkle.check = spy
    try:
      r = leg_walk4(cycles=1)
    finally:
      rm.LegDAnkle.check = real
    self.assertEqual(r.rc, 0, r.err)
    sent = [q for q, _ in seen]
    self.assertLess(min(q[0] for q in sent) / DEG, -19.0)  # the stride's toe-up end was asked for
    self.assertGreater(max(q[1] for q in sent) / DEG, 3.5)  # and its roll
    self.assertLess(max(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b in seen) / DEG, 5.0)

  def test_all_four_in_one_write_on_a_3_deep_adapter_stops_safely(self):
    r = leg_walk4(send="together")
    self.assertNotEqual(r.rc, 0)
    self.assertIn("no feedback", r.err)
    self.assertGreater(r.ser.lost, 0)
    self.assertNotIn("knee_straight_deg", r.result)  # stopped while holding still, before any search
    self.assertLess(r.hit_after_off, 0.3)

  def test_all_four_in_one_write_works_if_the_adapter_takes_them(self):
    r = leg_walk4(send="together", queue=0)  # four replies in ~9.2 ms: fits a 50 Hz tick (not a 100 Hz one)
    self.assertEqual(r.rc, 0, r.err)

  def test_swapped_ankle_ids_refuse_before_any_motor_is_on(self):
    r = leg_walk4(swap=True)
    self.assertNotEqual(r.rc, 0)
    self.assertIn("swapped", r.err)
    self.assertEqual(max(r.rig.leg.hip.cmd[2] if r.rig.leg.hip.cmd else 0, 0), 0)
    self.assertFalse(r.rig.leg.hip.on or r.rig.leg.knee.on)
    self.assertNotIn("knee_straight_deg", r.result)

  def test_no_hand_poses_times_out_with_nothing_switched_on(self):
    r = leg_walk4(hand=())
    self.assertNotEqual(r.rc, 0)
    self.assertIn("not held", r.err)
    self.assertNotIn("knee_straight_deg", r.result)

  def test_something_stopping_the_foot_mid_walk_stops_and_lowers_the_leg(self):
    r = leg_walk4(foot_snag_deg=-16.0)  # once walking, the toe can't come down past 16 deg up (the stride goes to 10)
    self.assertNotEqual(r.rc, 0, "should have aborted")
    self.assertTrue("foot is" in r.err or "torque" in r.err, r.err)
    self.assertFalse(r.rig.ankle.motors[0].on or r.rig.ankle.motors[1].on)
    self.assertLess(r.hit_after_off, 0.3)
    self.assertLess(r.knee_hit_after_off, 0.3)
    self.assertLess(r.q_at_off, 0.0)  # carried down to its stop before switching off

  def test_refuses_bad_settings(self):
    self.assertEqual(leg_walk4(rate=200.0).rc, 2)
    self.assertEqual(leg_walk4(ids=(2, 3, 4, 4)).rc, 2)

  def test_bus_test_with_four_motors(self):
    """The bus test on leg D's four motors and a 3-deep adapter: pairs come through clean; all in one write and one by
    one each lose the 4th motor, which is recorded (not an abort), and the test goes on."""
    rig = Leg4Rig(hand=())  # nobody touching the foot: nothing may move
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    rm.RESULT.clear()
    a = rig.ankle.motors
    ser = SimSerial(clock, {2: rig.leg.hip, 3: rig.leg.knee, 4: a[0], 5: a[1]}, queue=3)
    rig.watchdog = ser.watchdog
    bus = rm.at.Bus.__new__(rm.at.Bus)
    bus.ser, bus.rx = ser, b""
    motors = [rm.Motor(bus, i) for i in (2, 3, 4, 5)]
    try:
      rc = rm.cmd_bus_test(motors, Namespace(rates="50,100", seconds=1.0, ticks=4000))
    finally:
      motors[0].disable()
    self.assertEqual(rc, 0)
    rows = {(r["rate"], r["send"]): r for r in rm.RESULT["bus"]}
    self.assertEqual(len(rows), 6)
    pairs = rows[(50.0, "pairs")]  # leg-walk4's way: clean at 50 Hz
    self.assertNotIn("lost", pairs)
    self.assertTrue(all(m["missed_pct"] < 2 for m in pairs["motors"]), pairs)
    self.assertEqual(rows[(50.0, "together")].get("lost"), 5)  # the 4th of a burst, as runs 157 / 159
    self.assertEqual(rows[(50.0, "one by one")].get("lost"), 5)
    # 100 Hz: two pairs need ~9.2 ms of a 10 ms tick, so the adapter falls behind; recorded, not an abort
    self.assertTrue(any("lost" in rows[(100.0, w)] or max(m["missed_pct"] for m in rows[(100.0, w)]["motors"]) > 5
                        for w in ("pairs", "together", "one by one")))


class SocketCanTest(unittest.TestCase):
  """The candleLight / gs_usb adapter (robstride_can, 2026-12-08): the same frames without the AT wrapper, replies
  stamped with their arrival time, no 3-deep queue."""

  def test_frames_match_the_at_adapter(self):
    """What goes on the wire is the AT adapter's frame: the same 29-bit id and data."""
    clock = Clock(types.SimpleNamespace(step=lambda dt: None))
    ser = SimCan(clock, {})
    sent = []
    ser.send = lambda raw: sent.append(raw) or len(raw)
    bus = can_bus(clock, ser)
    bus.ser.write(rm.mit_frame(3, 0.5, 0.1, 20.0, 0.4, 1.0) + rm.at.encode(rm.ENABLE, rm.at.HOST_ID, 4))
    self.assertEqual(len(sent), 2)
    for raw, at_bytes in zip(sent, (rm.mit_frame(3, 0.5, 0.1, 20.0, 0.4, 1.0), rm.at.encode(rm.ENABLE, rm.at.HOST_ID, 4))):
      can_id, dlc, data = rcan.FRAME.unpack(raw)
      (comm, extra, dev, payload), = rm.at.decode(at_bytes)[0]
      self.assertEqual(can_id, rcan.EFF_FLAG | (comm << 24) | (extra << 8) | dev)
      self.assertEqual(data[:dlc], payload)
    with self.assertRaises(PermissionError):
      bus.send(rm.ENABLE, 3)  # the read-only path stays read-only

  def test_reply_from_before_the_command_is_stale(self):
    """A reply that arrived before the command went out answers an older one, however late it is read; error
    frames are counted, not handed to the tool."""
    rig = Leg4Rig(hand=())
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    ser = SimCan(clock, {2: rig.leg.hip})
    bus = can_bus(clock, ser)
    m = rm.Motor(bus, 2)
    clock.advance(0.01)
    old = rcan.FRAME.pack(rcan.EFF_FLAG | (rm.at.OPERATION_STATUS << 24) | ((2 | 2 << 14) << 8) | rm.at.HOST_ID, 8,
                          struct.pack(">HHHH", 40000, 32768, 32768, 250))
    ser.arrive(clock.t - 0.001, old)  # sitting in the socket since 1 ms ago
    ser.arrive(clock.t - 0.0005, rcan.FRAME.pack(rcan.ERR_FLAG | 0x20, 8, bytes(8)))  # no ack
    m.mit(rig.leg.hip.p(), 0.0, 0.0, 0.5, 0.0)
    got = rm.poll_all([m], clock.t + 0.005)[0]
    self.assertIsNotNone(got)
    self.assertNotAlmostEqual(got[1], rm.at.u16_to(40000, rm.at.RS01_POS), places=2)  # the fresh one, not the stale
    self.assertGreater(got[0] - m.t_tx, 0.0002)
    self.assertEqual(bus.errors, {"no ack (nobody listening)": 1})

  def test_walks_with_all_four_in_one_write(self):
    """leg-walk4 sending all four commands at once (the AT adapter loses the 4th, runs 157 / 159) at 100 Hz: every
    reply in time, none lost."""
    r = leg_walk4(hand=circle(laps=2), record_first=True, send="together", rate=100.0, cycles=1, can={})
    self.assertEqual(r.rc, 0, r.err)
    self.assertEqual(r.bus, rm.BUS)  # put back
    res = r.result
    self.assertGreaterEqual(res["loop_hz"], 95)
    self.assertEqual(sum(res.get(k, 0) for k in ("missed_hip", "missed_knee")), 0)
    self.assertLess(res["max_reply_ms"], 5.0)
    self.assertEqual(r.can, {"transport": "socketcan can0", "can_errors": {}, "can_tx_lost": 0})

  def test_bus_test_fast(self):
    """The bus test on the new adapter (nothing driven), as the bench found it (run 202, 2026-12-09): four motors at
    200 Hz all at once or one by one, nothing lost or late (the AT adapter managed 50 Hz in pairs); in pairs the second
    pair waits for the first's replies (~2 ms each), so the ankle motors' replies already miss some 5 ms ticks at 200
    and nearly all 3 ms ticks at 333: recorded, not an abort. 333 Hz all at once: the hip and knee on time, the last
    reply sometimes past the tick (bench: up to 22%), a send-then-wait loop's ceiling."""
    rig = Leg4Rig(hand=())
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    rm.RESULT.clear()
    a = rig.ankle.motors
    ser = SimCan(clock, {2: rig.leg.hip, 3: rig.leg.knee, 4: a[0], 5: a[1]})
    rig.watchdog = ser.watchdog
    motors = [rm.Motor(can_bus(clock, ser), i) for i in (2, 3, 4, 5)]
    try:
      rc = rm.cmd_bus_test(motors, Namespace(rates="200,333", seconds=1.0, ticks=4000))
    finally:
      motors[0].disable()
    self.assertEqual(rc, 0)
    rows = {(r["rate"], r["send"]): r for r in rm.RESULT["bus"]}
    self.assertEqual(len(rows), 6)
    for rate in (200.0, 333.0):  # in pairs: the ankle motors' replies come late
      slow = rows.pop((rate, "pairs"))
      self.assertTrue("lost" in slow or max(m["missed_pct"] for m in slow["motors"][2:]) > 5, slow)
    for key, row in rows.items():
      self.assertNotIn("lost", row, key)
      self.assertGreater(row["achieved_hz"], 0.95 * key[0], key)
      self.assertEqual((row["can_errors"], row["can_tx_lost"]), ({}, 0))
      late = [m["missed_pct"] for m in row["motors"]]
      if key[0] == 200.0:
        self.assertTrue(all(x < 1 for x in late), row)
      else:  # 333: the first two on time, the last two some late, not most
        self.assertTrue(all(x < 1 for x in late[:2]) and max(late) < 50, row)

  def test_bus_test_six_motors(self):
    """A whole leg's worth on one bus: leg D's four plus two spare motors loose on the bench, at 200 Hz all sent at once
    (the target, 2026-12-08): every reply in time, the last one back inside the 4 ms the walk waits (80% of the 5 ms tick;
    ~3.7 ms with run 202's timing, so six motors leave little room above 200 Hz in a send-then-wait loop)."""
    rig = Leg4Rig(hand=())
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    rm.RESULT.clear()
    a = rig.ankle.motors
    spare = {6: Joint(0.0, seed=6), 7: Joint(0.0, seed=7)}  # loose on the table: nothing to move
    ser = SimCan(clock, {2: rig.leg.hip, 3: rig.leg.knee, 4: a[0], 5: a[1], **spare})
    rig.watchdog = ser.watchdog
    motors = [rm.Motor(can_bus(clock, ser), i) for i in (2, 3, 4, 5, 6, 7)]
    try:
      rc = rm.cmd_bus_test(motors, Namespace(rates="200", seconds=1.0, ticks=4000))
    finally:
      motors[0].disable()
    self.assertEqual(rc, 0)
    row = next(r for r in rm.RESULT["bus"] if r["send"] == "together")
    self.assertNotIn("lost", row)
    self.assertTrue(all(m["missed_pct"] == 0 for m in row["motors"]), row)
    self.assertLess(max(m["max_ms"] for m in row["motors"]), 4.0)


  def test_walk4_ladder_at_200_hz_reaches_full_speed(self):
    """2026-12-09, after run 202: on the candleLight adapter the whole leg runs all four at once at 200 Hz (the default
    there), and at that rate the ladder may climb to the sim's own speed: it does, every reply in time."""
    with contextlib.redirect_stdout(io.StringIO()):
      r = leg_walk4(hand=circle(laps=2), record_first=True, ladder="8,6,4,3,2,1.5,1", cycles=2, send=None, rate=None, can={})
    self.assertEqual(r.rc, 0, r.err)
    self.assertEqual((r.result["rate_hz"], r.result["group"]), (200.0, 0))
    rungs = r.result["rungs"]
    self.assertEqual(rungs[-1]["slow"], 1.0)
    self.assertTrue(all(g["late_pct"] == 0 for g in rungs), rungs)
    self.assertLess(r.result["foot_worst_err_deg"], 3.0)
    self.assertEqual((r.can["can_errors"], r.can["can_tx_lost"]), ({}, 0))

  def test_walk4_rate_limits(self):
    """Pairs stay at 100 Hz or less (the second pair waits for the first's replies: late at 200 in run 202), the serial
    adapter too; all at once on the candleLight adapter up to 250 Hz. A refusal moves nothing."""
    for kw in (dict(send="pairs", rate=200.0, can={}), dict(send="together", rate=300.0, can={}),
               dict(send="together", rate=200.0)):
      with contextlib.redirect_stdout(io.StringIO()):
        r = leg_walk4(**kw)
      self.assertEqual(r.rc, 2, kw)
      self.assertNotIn("rungs", r.result)

  def _slow_pi(self, cost_fit=0.25, cost_stats=0.2):
    """The Pi 3B's thinking time as sim time (run 206, 200 Hz: the weight fits paused ~0.22 s, a speed's statistics
    0.3 s). Called on the main thread it passes with nothing sent (what run 206 did); in think()'s worker it waits while
    the hold loop's ticks move the clock."""
    import threading
    import time as real
    saved = (rm._fit_sin, rm._wobble)

    def slow(f, cost):
      def g(*a, **k):
        clock = rm.time.monotonic.__self__
        if threading.current_thread() is threading.main_thread():
          clock.advance(cost)
        else:
          end = clock.t + cost
          while clock.t < end:
            real.sleep(0.0002)
        return f(*a, **k)
      return g

    def restore():
      rm._fit_sin, rm._wobble = saved
    rm._fit_sin, rm._wobble = slow(rm._fit_sin, cost_fit), slow(rm._wobble, cost_stats)
    self.addCleanup(restore)

  def test_walk4_pauses_without_holding_trip_the_watchdog(self):
    """Run 206 in the sim: the Pi working between loops with nothing sent; the motors' 200 ms watchdog lets go."""
    self._slow_pi()
    real_think = rm.think
    rm.think = lambda work: work()
    self.addCleanup(setattr, rm, "think", real_think)
    with contextlib.redirect_stdout(io.StringIO()):
      r = leg_walk4(hand=circle(laps=2), record_first=True, ladder="8,4", cycles=1, can={})
    self.assertTrue(self._mid_run_trips(r), getattr(r.ser, "trips", []))

  @staticmethod
  def _mid_run_trips(r):
    """Watchdog trips before the switch-off at the end (in every clean run M05 goes limp ~0.2 s before it is switched
    off, while the hip and knee are: harmless, the foot hangs on its rods either way; pre-existing)."""
    end = r.t - 3.0  # leg_walk4 runs the clock 3 s on after the tool returns
    return [(d, round(t, 2)) for d, t in getattr(r.ser, "trips", []) if t < end - 1.0]

  def test_walk4_holds_the_leg_while_the_pi_thinks(self):
    """The fix (2026-12-09): think() keeps sending the last commands (hold) while the fits and a speed's statistics
    are worked out, so the watchdog never trips and the ladder goes on."""
    self._slow_pi()
    with contextlib.redirect_stdout(io.StringIO()):
      r = leg_walk4(hand=circle(laps=2), record_first=True, ladder="8,4", cycles=1, can={})
    self.assertEqual(r.rc, 0, r.err)
    self.assertEqual(self._mid_run_trips(r), [])
    self.assertEqual([g["slow"] for g in r.result["rungs"]], [8.0, 4.0])


class HipRig:
  """The new hip (2026-12-10) in the vice, each joint by itself: yaw (M01), roll (M06), and the pitch (M02) + knee (M03)
  as leg D's two links (RigD). Angles in each joint's own sense (+ = out / forward; the pitch: hip flexion), the motors
  turning them the CAD's way (yaw +1, roll -1, pitch -1) unless told otherwise. Roll: the whole leg + pitch motor + roll
  link hanging 40 mm further down (CAD: ~6.6 N*m held level, J ~0.17 with the rotor); yaw: no weight, J ~0.03."""

  def __init__(self, yaw_sign=-1, roll_sign=-1, pitch_sign=-1, A_roll=6.6, yaw_start_deg=0.0, seed=1, stops=None):
    # yaw_sign -1: leg D's M01 measured by hand (hip-record run 221, 2026-12-12)
    s = stops or {}
    self.yaw = Joint(0.0, J=0.03, seed=seed, sign=yaw_sign, stops_deg=s.get("yaw", (-30.0, 42.0)))
    self.yaw.q = yaw_start_deg * DEG
    self.roll = Joint(A_roll, J=0.17, seed=seed + 1, sign=roll_sign, stops_deg=s.get("roll", (-25.0, 30.0)))
    self.leg = RigD(sign=pitch_sign, seed=seed + 2)
    self.leg.hip.stops = tuple(x * DEG for x in s.get("pitch", (-40.0, 80.0)))
    self.leg.hip.q = 0.0  # the new hip: the leg hangs between the pitch stops
    self.leg.knee.q = self.leg.knee.stops[0]  # the shin resting on its straight stop
    self.joints = {1: self.yaw, 6: self.roll, 2: self.leg.hip, 3: self.leg.knee}

  watchdog = None

  def step(self, dt):
    if self.watchdog:
      self.watchdog()
    self.yaw.step(dt)
    self.roll.step(dt)
    self.leg.step(dt)


def hip_feel(joint, mover, hold=(), rig=None, catch_deg=None, can=True, stop_at=None):
  rig = rig or HipRig()
  clock = Clock(rig)
  rm.STOP.update(pressed=0, braking=False)
  seen = {}
  real_run2 = rm.run2

  def run2(legs, dur, rows, tag, *a_, **k):
    if tag == "brake":
      for j_ in rig.joints.values():
        j_.w_peak = 0.0
    _press_stop(stop_at, None, tag, seen, clock, rig.joints[mover])
    return real_run2(legs, dur, rows, tag, *a_, **k)
  rm.run2 = run2
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  if catch_deg is not None:
    rig.joints[mover].catch_at = catch_deg * DEG
  ser = (SimCan if can else SimSerial)(clock, rig.joints)
  rig.watchdog = ser.watchdog
  bus = can_bus(clock, ser) if can else rm.at.Bus.__new__(rm.at.Bus)
  if not can:
    bus.ser, bus.rx = ser, b""
  m = rm.Motor(bus, mover)
  holders = [rm.Motor(bus, i) for i in hold]
  args = Namespace(joint=joint, margin=8 * DEG, ticks=4000, save=None)
  rc, err, out = None, None, io.StringIO()
  try:
    with contextlib.redirect_stdout(out):
      rc = rm.cmd_hip_feel(m, holders, args)
  except rm.Abort as e:
    err = str(e)
  finally:
    rm.run2 = real_run2
    m.disable()
  j = rig.joints[mover]
  q_off = j.q
  clock.advance(3.0)
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), q_at_off=q_off / DEG, q_end=j.q / DEG, rig=rig, out=out.getvalue(),
                   max_deg=j.q_max / DEG, stop_q=seen.get("q"))


class HipFeelTest(unittest.TestCase):
  """hip-feel (2026-12-10): one joint of the new hip feels for both stops and is weighed; nothing swings."""

  def test_roll_finds_its_stops_and_weight(self):
    r = hip_feel("roll", 6)
    self.assertEqual(r.rc, 0, r.err or r.out)
    res = r.result
    self.assertAlmostEqual(res["range_deg"], 55.0, delta=3.0)
    self.assertAlmostEqual(res["weight_level_nm"], 6.6, delta=0.5)
    self.assertEqual(res["turns"], "watch")  # -25 / +30: too even to tell from the stops
    self.assertEqual((res["first_dir"], res["first_toward"]), (+1, "in"))
    lo, hi = res["stops_cad_way_deg"]
    self.assertAlmostEqual(lo, -25.0, delta=3.0)
    self.assertAlmostEqual(hi, 30.0, delta=3.0)
    self.assertLess(abs(r.q_at_off), 3.0)  # parked where it hangs: switching off drops nothing
    self.assertLess(abs(r.q_end), 3.0)

  def test_pitch_with_the_knee_held(self):
    r = hip_feel("pitch", 2, hold=(3,))
    self.assertEqual(r.rc, 0, r.err or r.out)
    res = r.result
    self.assertAlmostEqual(res["range_deg"], 120.0, delta=4.0)
    self.assertEqual(res["turns"], "cad")
    self.assertAlmostEqual(res["weight_level_nm"], RigD.A_T + RigD.B_S, delta=0.6)
    self.assertLess(abs(r.rig.leg.knee.q - r.rig.leg.knee.stops[0]) / DEG, 6.0)  # the shin held straight throughout
    self.assertLess(abs(r.q_end), 4.0)

  def test_pitch_holding_knee_roll_and_yaw(self):  # Robot Lab's auto hold for the pitch (2026-12-12): 3, 6, 1
    r = hip_feel("pitch", 2, hold=(3, 6, 1))
    self.assertEqual(r.rc, 0, r.err or r.out)
    self.assertAlmostEqual(r.result["range_deg"], 120.0, delta=4.0)
    self.assertEqual(r.result["hold"], [3, 6, 1])
    self.assertLess(abs(r.rig.roll.q) / DEG, 2.0)  # the roll and yaw held where they hung
    self.assertLess(abs(r.rig.yaw.q) / DEG, 2.0)
    self.assertLess(abs(r.q_end), 4.0)

  def test_stop_mid_sweep_brakes_the_leg_down(self):  # the builder, 2026-12-12: "a brake not a power off"
    r = hip_feel("pitch", 2, hold=(3,), stop_at=("search", 8.0, 2))
    self.assertTrue(r.err.startswith("signal"), r.err)
    self.assertGreater(abs(r.stop_q), 20.0)  # the leg well away from hanging when pressed
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertLess(r.rig.leg.hip.w_peak, 0.3)
    self.assertLess(abs(r.q_at_off), 6.0)  # settled near where it hangs before switching off
    self.assertLess(abs(r.q_end), 6.0)

  def test_yaw_from_toe_straight(self):
    r = hip_feel("yaw", 1)
    self.assertEqual(r.rc, 0, r.err or r.out)
    self.assertAlmostEqual(r.result["range_deg"], 72.0, delta=3.0)
    self.assertEqual(r.result["turns"], "watch")  # the direction is hip-record's to tell (run 221)
    self.assertNotIn("weight_level_nm", r.result)
    self.assertLess(abs(r.q_end), 2.0)  # back where it started

  def test_yaw_from_near_its_out_stop(self):  # run 226: the toe began 36 deg off straight, near the out stop
    r = hip_feel("yaw", 1, rig=HipRig(yaw_start_deg=36.0))
    self.assertEqual(r.rc, 0, r.err or r.out)
    self.assertAlmostEqual(r.result["range_deg"], 72.0, delta=3.0)
    self.assertEqual(r.result["first_toward"], "in")
    self.assertAlmostEqual(r.result["stop_pos_deg"] - r.result["stop_neg_deg"], 72.0, delta=3.0)
    self.assertLess(abs(r.q_end - 36.0), 2.0)  # back where it started
    self.assertEqual(r.result["problems"], [])

  def test_yaw_from_its_in_stop(self):  # the other extreme: the first creep meets the stop at once
    r = hip_feel("yaw", 1, rig=HipRig(yaw_start_deg=-29.0))
    self.assertEqual(r.rc, 0, r.err or r.out)
    self.assertAlmostEqual(r.result["range_deg"], 72.0, delta=3.0)

  def test_pitch_motor_the_other_way_round_is_reported(self):
    r = hip_feel("pitch", 2, hold=(3,), rig=HipRig(pitch_sign=+1))
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertEqual(r.result["turns"], "flipped")
    self.assertTrue(any("other way" in p for p in r.result["problems"]), r.result["problems"])
    self.assertLess(abs(r.q_end), 4.0)

  def test_roll_leaning_doesnt_read_as_flipped(self):  # the leg hanging 5 deg in reads like the motor the other way
    rig = HipRig()
    rig.roll.tilt = rig.roll.q = 5 * DEG
    r = hip_feel("roll", 6, rig=rig)
    self.assertEqual(r.rc, 0, r.err or r.out)
    self.assertEqual(r.result["turns"], "watch")

  def test_something_catching_the_leg_shows_as_a_short_range(self):
    r = hip_feel("roll", 6, catch_deg=12.0)  # a cable pulled tight 12 deg out
    self.assertIsNone(r.err, r.err)
    self.assertEqual(r.rc, 1)
    self.assertTrue(any("early" in p for p in r.result["problems"]), r.result["problems"])
    self.assertLess(abs(r.q_end), 4.0)

  def test_missing_stop_aborts_and_carries_the_leg_back(self):
    r = hip_feel("roll", 6, rig=HipRig(stops={"roll": (-25.0, 80.0)}))  # the out stop not there (H7 off?)
    self.assertIsNotNone(r.err)
    self.assertTrue("no stop" in r.err or "torque" in r.err, r.err)
    self.assertLess(r.max_deg, 47.0)  # never further than the CAD stop + 15
    self.assertLess(abs(r.q_at_off), 6.0)  # carried back down before switching off
    self.assertLess(abs(r.q_end), 6.0)

  def test_heavier_than_the_cad_is_flagged(self):
    r = hip_feel("roll", 6, rig=HipRig(A_roll=10.5))
    self.assertIsNone(r.err, r.err)
    self.assertEqual(r.rc, 1)
    self.assertTrue(any("weight" in p for p in r.result["problems"]), r.result["problems"])

  def test_over_the_serial_adapter_too(self):
    r = hip_feel("roll", 6, can=False)
    self.assertEqual(r.rc, 0, r.err or r.out)

  def test_refuses_bad_settings(self):
    rig = HipRig()
    clock = Clock(rig)
    rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
    ser = SimCan(clock, rig.joints)
    bus = can_bus(clock, ser)
    m = rm.Motor(bus, 6)
    with contextlib.redirect_stdout(io.StringIO()):
      self.assertEqual(rm.cmd_hip_feel(m, [rm.Motor(bus, 6)], Namespace(joint="roll", margin=8 * DEG, ticks=4000, save=None)), 2)
      self.assertEqual(rm.cmd_hip_feel(m, [], Namespace(joint="knee", margin=8 * DEG, ticks=4000, save=None)), 2)


class HandHipRig(HipRig):
  """HipRig with the builder's hand on the leg (2026-12-12): script = [(t, motor id of the joint, target deg in the
  joint's own sense, or None = let go)]. A firm spring to a target that moves at 60 deg/s, as AnkleRig's hand, pushing
  at most 10 N*m."""

  def __init__(self, script=(), **kw):
    super().__init__(**kw)
    self.t, self.script, self.hand = 0.0, sorted(script, key=lambda e: e[0]), {}
    for dev in (1, 6, 2):
      j, old = self.joints[dev], self.joints[dev].ext
      j.ext = lambda old=old, dev=dev, j=j: old() + self._push(dev, j)

  def _push(self, dev, j):
    h = self.hand.get(dev)
    return 0.0 if h is None else max(-10.0, min(10.0, 60.0 * (h["q"] - j.q) - 1.0 * j.w))  # a hand pushes ~10 N*m at most

  def step(self, dt):
    self.t += dt
    while self.script and self.script[0][0] <= self.t:
      _, dev, tgt = self.script.pop(0)
      if tgt is None:
        self.hand.pop(dev, None)
      else:
        self.hand.setdefault(dev, {"q": self.joints[dev].q})["tgt"] = tgt * DEG
    for h in self.hand.values():
      d = h["tgt"] - h["q"]
      h["q"] += max(-60 * DEG * dt, min(60 * DEG * dt, d))
    super().step(dt)


# The builder following hip-record's steps: each move pushed a little past the CAD stop (the stop stops it) and held.
HIP_HAND = [(3.0, 1, -38.0), (7.0, 1, 50.0), (10.5, 1, 0.0), (12.0, 1, None),
            (15.0, 6, 38.0), (19.0, 6, -33.0), (23.0, 6, None),
            (28.0, 2, 95.0), (33.0, 2, -50.0), (39.0, 2, None)]


def hip_record(script=HIP_HAND, ids=(1, 6, 2, 3), step_seconds=45.0, rig=None, joint="all", dev=None, **kw):
  """robstride_move hip-record (read only) over SimCan on the hip, the builder's hand moving the leg."""
  rig = rig or HandHipRig(script, **kw)
  clock = Clock(rig)
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  ser = SimCan(clock, rig.joints)
  rig.watchdog = ser.watchdog
  bus = can_bus(clock, ser)
  joints = {"yaw": rm.Motor(bus, ids[0]), "roll": rm.Motor(bus, ids[1]), "pitch": rm.Motor(bus, ids[2])}
  knee = rm.Motor(bus, ids[3]) if ids[3] else None
  args = Namespace(step_seconds=step_seconds, save=None, joint=joint, id=dev)
  rc, err, out = None, None, io.StringIO()
  try:
    with contextlib.redirect_stdout(out):
      rc = rm.cmd_hip_record(joints, knee, args)
  except rm.Abort as e:
    err = str(e)
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), rig=rig, out=out.getvalue(), t=clock.t)


class HipRecordTest(unittest.TestCase):
  """hip-record (2026-12-12): the builder moves the hip by hand, one instruction at a time; nothing is switched on."""

  def test_every_joint_the_cad_way(self):
    r = hip_record()
    self.assertEqual(r.rc, 0, r.err or r.out)
    J = r.result["joints"]
    for j, (lo, hi) in (("yaw", (-30.0, 42.0)), ("roll", (-25.0, 30.0)), ("pitch", (-40.0, 80.0))):
      self.assertEqual(J[j]["turns"], "cad", (j, J[j]))
      self.assertAlmostEqual(J[j]["stops_deg"][0], lo, delta=4.0, msg=j)
      self.assertAlmostEqual(J[j]["stops_deg"][1], hi, delta=4.0, msg=j)
      self.assertEqual(J[j]["held"], [True, True], j)
    self.assertEqual(J["roll"]["motor_sign"], -1)
    for j in r.rig.joints.values():  # never switched on, never sent a motion command
      self.assertFalse(j.on)
      self.assertIsNone(j.cmd)

  def test_roll_motor_turning_nothing(self):  # leg D 2026-12-12: H1 / H2 not screwed into H3, the leg pivots on H4 alone
    # each roll move waits out its 10 s (M06 never turns), so the hand gets to the pitch later
    hand = [e for e in HIP_HAND if e[1] != 2] + [(40.0, 2, 95.0), (45.0, 2, -50.0), (51.0, 2, None)]
    rig = HandHipRig(hand)
    rig.roll.p = lambda: Joint.P_OFF  # M06's output stays put while the leg rolls
    r = hip_record(rig=rig, step_seconds=10.0)
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertEqual(r.result["joints"]["roll"]["turns"], "not moved")
    self.assertTrue(any("roll motor (6) hardly turned" in p and "H3" in p for p in r.result["problems"]),
                    r.result["problems"])
    self.assertEqual(r.result["joints"]["yaw"]["turns"], "cad")  # the others still read fine

  def test_roll_motor_the_other_way_round(self):
    r = hip_record(roll_sign=+1)
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertEqual(r.result["joints"]["roll"]["turns"], "flipped")
    self.assertTrue(any("other way" in p for p in r.result["problems"]), r.result["problems"])

  def test_something_stopping_the_pitch_early(self):
    r = hip_record(stops={"pitch": (-40.0, 50.0)})
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertAlmostEqual(r.result["joints"]["pitch"]["range_deg"], 90.0, delta=4.0)
    self.assertTrue(any("pitch range" in p and "early" in p for p in r.result["problems"]), r.result["problems"])

  def test_yaw_and_roll_ids_swapped(self):
    r = hip_record(ids=(6, 1, 2, 3))
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertTrue(any("ids mixed up" in p for p in r.result["problems"]), r.result["problems"])

  def test_nobody_touching_it(self):
    r = hip_record(script=(), step_seconds=10.0)
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertTrue(all(v["turns"] == "not moved" for v in r.result["joints"].values()), r.result["joints"])
    self.assertIn("time's up", r.out)

  def test_a_motor_missing(self):
    r = hip_record(ids=(1, 6, 9, 3))  # nothing answers on 9
    self.assertIsNotNone(r.err)
    self.assertIn("motor 9", r.err)

  def test_refuses_bad_settings(self):
    self.assertEqual(hip_record(step_seconds=5.0).rc, 2)
    self.assertEqual(hip_record(ids=(1, 1, 2, 3)).rc, 2)
    self.assertEqual(hip_record(joint="auto", dev=3).rc, 2)  # the knee's page: none of the hip joints

  # One joint per run, from its motor's page (the builder, 2026-12-12: "Start M01 test"; run 215 stalled when the toe
  # stayed at its out stop after the yaw's two moves and the full run waited, silently, for it to come back).
  def test_one_joint_from_its_own_page(self):
    hands = {1: [(3.0, 1, -38.0), (7.0, 1, 50.0)],  # the yaw: the toe left at its out stop, the hand still on it
             6: [(3.0, 6, 38.0), (7.0, 6, -33.0), (11.0, 6, None)],
             2: [(3.0, 2, 95.0), (8.0, 2, -50.0), (14.0, 2, None)]}
    cad = {"yaw": (-30.0, 42.0), "roll": (-25.0, 30.0), "pitch": (-40.0, 80.0)}
    for dev, j in ((1, "yaw"), (6, "roll"), (2, "pitch")):
      with self.subTest(j):
        r = hip_record(script=hands[dev], joint="auto", dev=dev)
        self.assertEqual(r.rc, 0, r.err or r.out)
        self.assertEqual(r.result["joint"], j)
        self.assertEqual(list(r.result["joints"]), [j])
        J = r.result["joints"][j]
        self.assertEqual(J["turns"], "cad", J)
        self.assertAlmostEqual(J["stops_deg"][0], cad[j][0], delta=4.0)
        self.assertAlmostEqual(J["stops_deg"][1], cad[j][1], delta=4.0)
        self.assertIn(f"Recording the {j} (motor {dev})", r.out)
        self.assertIn(">>> done", r.out)
        self.assertLess(r.t, 20.0, r.out)  # over once the second stop is held: no waiting for the toe to come back
        for jt in r.rig.joints.values():
          self.assertFalse(jt.on)
          self.assertIsNone(jt.cmd)

  def test_yaw_starting_at_its_out_stop(self):  # run 218: the toe began 2 deg from its out stop
    hand = [(0.0, 1, 50.0), (1.2, 1, None), (6.0, 1, -38.0), (11.0, 1, 50.0)]
    r = hip_record(script=hand, joint="auto", dev=1)
    self.assertEqual(r.rc, 0, r.err or r.out)
    J = r.result["joints"]["yaw"]
    self.assertEqual(J["turns"], "cad", J)
    self.assertEqual(J["held"], [True, True])
    self.assertAlmostEqual(J["range_deg"], 72.0, delta=4.0)
    # it started at the out stop (the sim's stop is springy: let go, the toe comes ~6 deg back off it)
    self.assertAlmostEqual(J["start_from_cad_zero_deg"], 42.0, delta=8.0)
    self.assertLess(abs(J["stops_deg"][1]), 9.0)
    self.assertLess(r.t, 20.0, r.out)

  def test_roll_starting_off_centre(self):  # the leg let go part way out: still reads right
    rig = HandHipRig([(0.0, 6, 15.0), (1.0, 6, None), (5.0, 6, 38.0), (9.0, 6, -33.0), (13.0, 6, None)])
    r = hip_record(rig=rig, joint="auto", dev=6)
    self.assertEqual(r.rc, 0, r.err or r.out)
    J = r.result["joints"]["roll"]
    self.assertEqual(J["turns"], "cad", J)
    self.assertAlmostEqual(J["range_deg"], 55.0, delta=4.0)

  def test_one_joint_roll_not_connected(self):
    rig = HandHipRig([(3.0, 6, 38.0), (7.0, 6, -33.0), (11.0, 6, None)])
    rig.roll.p = lambda: Joint.P_OFF
    r = hip_record(rig=rig, joint="auto", dev=6, step_seconds=10.0)
    self.assertEqual(r.rc, 1, r.err or r.out)
    self.assertTrue(any("roll motor (6) hardly turned" in p and "H3" in p for p in r.result["problems"]), r.result["problems"])

  def test_the_full_run_says_what_it_waits_for(self):
    hand = [(3.0, 1, -38.0), (7.0, 1, 50.0)]  # run 215: the toe never set back straight
    r = hip_record(script=hand, step_seconds=10.0)
    self.assertRegex(r.out, r"waiting: the toe is [+-]4\d deg")  # the out stop, ~42 deg from straight (either motor sign)
    self.assertIn("bring it back within 10", r.out)
    self.assertIn("it never settled back near where the yaw started: going on", r.out)
    self.assertIn("ROLL: push the foot OUT", r.out)  # and it went on to the roll


class Leg6Rig:
  """Leg D on the new hip with all six motors (leg-walk6, 2026-12-12): the yaw (M01) and roll (M06) as Joints, the
  pitch (M02) + knee (M03) as RigD's two links and AnkleRig's foot (the hand script from t = 0). The pitch link's q is
  -flexion from the CAD zero (stops 80 forward / 40 back) so that both motors turn + backward, as on the bench: the
  pitch motor -1 per flexion (hip-feel run 230), the knee +1 per bend. A_T: the thigh's share of run 230's 6.08 N*m.
  The roll carries the whole leg and its weight follows the leg's pose: what hangs below the roll axis = the hip's own
  parts 40 mm down (1.34 N*m level, the rest of run 229's 7.42) + the thigh and shin as the pitch sees them, each
  times the cos of its angle from hanging. The yaw carries no weight. No swing coupling to the roll or yaw."""

  def __init__(self, hand=CAL_HAND, obstacle=None, seed=1, yaw_start_deg=0.0, roll_tilt_deg=1.6, pitch_tilt_deg=2.5,
               A_T=3.81, B_S=2.19, yaw_sign=-1, roll_sign=-1, pitch_sign=+1, yaw_stops=(-30.0, 42.0), roll_catch_deg=None,
               prop_deg=None, hip_sticky=None, front_block_deg=None, **kw):
    """prop_deg: the thigh held up this far forward of hanging (a hand under it, run 233: ~65), the shin hanging from it,
    until release_prop(). A_T, B_S: run 238's weights (2026-12-12: the shin + foot 2.19 N*m level about the knee, the
    whole leg 6.00; the CAD's 1.15 shin, RigD's, made the bench's torques at 8x slower 15-35% higher than the sim's);
    J_hip, J_knee with them (the shin's weight sits low: the ankle motors and the foot)."""
    kw.setdefault("J_hip", 0.15)
    kw.setdefault("J_knee", 0.044)
    B_S = RigD.B_S if B_S is None else B_S
    # the leg rests at pitch_tilt_deg with the shin on its straight stop; the shin leaning on that stop tips the thigh
    # (with the bench's heavier shin more than its friction holds: the leg swung before anything was switched on), so the
    # thigh's own hang sits x_eq from there, where the two balance
    phase, k_lo = kw.get("shin_phase_deg", -15.0) * DEG, -5.0 * DEG
    rest = pitch_tilt_deg * DEG

    def lean(x):  # the leg's weight about the hip, the thigh x from its own hang (the shin hanging, or on its stop)
      return A_T * math.sin(x) + B_S * math.sin(x + max(phase - x, k_lo) - phase)
    a, b = -20.0 * DEG, 5.0 * DEG
    for _ in range(60):
      m = (a + b) / 2
      a, b = (m, b) if (lean(a) > 0) == (lean(m) > 0) else (a, m)
    self.leg = RigD(tilt=rest - (a + b) / 2, sign=pitch_sign, knee_sign=+1, seed=seed, **kw)
    self.leg.A_T, self.leg.B_S = A_T, B_S
    self.rest = rest
    self.leg.h0 = B_S / 9.81 * RigD.THIGH if self.leg.h0 else 0.0
    hip, knee = self.leg.hip, self.leg.knee
    hip.stops = (-80.0 * DEG, 40.0 * DEG)
    hip.q = rest
    if prop_deg is not None:  # q is -flexion: forward is down; the prop stops it swinging back (up in q)
      hip.q = rest - prop_deg * DEG
      hip.catch_at, hip.catch_k = hip.q, 400.0
    if hip_sticky is not None:  # (deg forward of hanging, extra static friction N*m): run 236
      hip.sticky_q, hip.sticky_extra = rest - hip_sticky[0] * DEG, hip_sticky[1]
    if front_block_deg is not None:  # something in front of the leg this far forward of hanging
      hip.stops = (rest - front_block_deg * DEG, hip.stops[1])
    knee.q = min(max(self.leg.phase - (hip.q - hip.tilt), knee.stops[0]), knee.stops[1])  # hanging
    tilt_p = hip.tilt

    def depth():  # the leg's level-weight torque about the roll axis, as posed now
      return 1.34 + self.leg.A_T * math.cos(hip.q - tilt_p) + self.leg.B_S * math.cos(hip.q - tilt_p + knee.q - self.leg.phase)

    rt = roll_tilt_deg * DEG
    self.roll = Joint(0.0, J=0.17, seed=seed + 5, sign=roll_sign, stops_deg=(-25.0, 30.0), tilt=rt,
                      grav=lambda q: depth() * math.sin(q - rt))
    self.roll.q = rt
    if roll_catch_deg is not None:
      self.roll.catch_at = roll_catch_deg * DEG
    self.yaw = Joint(0.0, J=0.05, seed=seed + 6, sign=yaw_sign, stops_deg=yaw_stops)
    self.yaw.q = yaw_start_deg * DEG
    self.ankle = AnkleRig(hand=hand, obstacle=obstacle)
    self.watchdog = None

  def release_prop(self):
    self.leg.hip.catch_at = None

  def step(self, dt):
    if self.watchdog:
      self.watchdog()
    self.yaw.step(dt)
    self.roll.step(dt)
    self.leg.step(dt)
    self.ankle.step(dt)


def _press_stop(stop_at, again_s, tag, seen, clock, joint):
  """STOP (rm._stop, as SIGTERM) `stop_at[1]` s into the `stop_at[2]`-th (default 1st) step whose name starts with
  stop_at[0]; again `again_s` later. seen["q"]: the joint's angle (deg) when it was pressed."""
  if stop_at is None:
    return
  pre, after, nth = (*stop_at, 1)[:3]
  if not tag.startswith(pre):
    return
  seen[pre] = seen.get(pre, 0) + 1
  if seen[pre] != nth:
    return

  def press():
    seen.setdefault("q", joint.q / DEG)
    rm._stop(15, None)
  clock.events.append((clock.t + after, press))
  if again_s is not None:
    clock.events.append((clock.t + after + again_s, press))
  clock.events.sort(key=lambda e: e[0])


def leg_walk6(hand=None, record_first=True, rate=None, cycles=1, seed=1, drop=0.0, ids=(1, 6, 2, 3, 4, 5), can=None,
              roll_push_nm=None, prop_release_s=None, stop_at=None, stop_again_s=None, ladder="", hip_wall_at=None, **kw):
  """leg-walk6 through the real Motor class on the simulated candleLight adapter (SimCan). record_first: the ankle
  calibrated from a foot-record recording first (read only, the hand circling), as the bench does it, then hands off.
  roll_push_nm: once the walk starts, someone pushes the leg out sideways this hard (N*m about the roll axis).
  prop_release_s (with prop_deg): the prop under the thigh goes away this long after the foot starts to level (run 233:
  the motors had just come on); None: it stays.
  stop_at (step name prefix, seconds[, which time it starts]): STOP pressed (SIGTERM, as Robot Lab's button) that long
  into that step; stop_again_s: pressed again that much later. hip_wall_at (n, deg): as the n-th speed of the walk
  starts, a wall appears that far forward of where the leg rests (in the stride's way)."""
  rig = Leg6Rig(hand=circle(laps=2) if hand is None else hand, seed=seed, **kw)
  clock = Clock(rig)
  rm.STOP.update(pressed=0, braking=False)
  seen = {}
  rm.time = rm.at.time = types.SimpleNamespace(monotonic=clock.monotonic, sleep=clock.sleep)
  rm.RESULT.clear()
  a = rig.ankle.motors
  joints = {ids[0]: rig.yaw, ids[1]: rig.roll, ids[2]: rig.leg.hip, ids[3]: rig.leg.knee, ids[4]: a[0], ids[5]: a[1]}
  ser = SimCan(clock, joints, drop=drop, seed=seed, **(can or {}))
  bus = can_bus(clock, ser)
  rig.watchdog = ser.watchdog
  yaw, roll, hip, knee, hi, lo = (rm.Motor(bus, i) for i in ids)
  from_csv = None
  if record_first:
    from_csv = str(Path(tempfile.mkdtemp()) / "run_903.csv")
    with contextlib.redirect_stdout(io.StringIO()):
      assert rm.cmd_foot_record(hi, lo, Namespace(seconds=45.0, lo_id=ids[5], save=from_csv)) == 0
    rm.RESULT.clear()
  args = Namespace(slow=8.0, cycles=cycles, kp=20.0, ankle_kp=15.0, margin=8 * DEG, ticks=4000, save=None, rate=rate,
                   from_csv=from_csv, ladder=ladder)
  real_run2 = rm.run2

  def run2(legs, dur, rows, tag, *a_, **k):  # the push on the leg begins with the walk
    if roll_push_nm is not None and tag == "walk":
      rig.roll.ext = lambda: roll_push_nm
    if tag == "walk":
      seen["walks"] = seen.get("walks", 0) + 1
      if hip_wall_at is not None and seen["walks"] == hip_wall_at[0]:
        rig.leg.hip.stops = (rig.rest - hip_wall_at[1] * DEG, rig.leg.hip.stops[1])
    if prop_release_s is not None and tag == "a-level":
      clock.events.append((clock.t + prop_release_s, rig.release_prop))
    if tag == "brake":  # w_peak from here: how fast the brake lets the leg go (not the prop vanishing at once, before)
      rig.leg.hip.w_peak = rig.leg.knee.w_peak = rig.roll.w_peak = 0.0
    _press_stop(stop_at, stop_again_s, tag, seen, clock, rig.leg.hip)
    return real_run2(legs, dur, rows, tag, *a_, **k)

  rm.run2 = run2
  rc, err, out = None, None, io.StringIO()
  try:
    with contextlib.redirect_stdout(out):
      rc = rm.cmd_leg_walk6(yaw, roll, hip, knee, hi, lo, args)
  except rm.Abort as e:
    err = str(e)
  finally:
    rm.run2 = real_run2
    for m in (hi, lo, roll, yaw, knee, hip):
      m.disable()
  q_off = {n: j.q / DEG for n, j in (("yaw", rig.yaw), ("roll", rig.roll), ("hip", rig.leg.hip), ("knee", rig.leg.knee))}
  hits = {n: j.max_hit_speed for n, j in (("yaw", rig.yaw), ("roll", rig.roll), ("hip", rig.leg.hip), ("knee", rig.leg.knee))}
  clock.advance(3.0)
  return Namespace(rc=rc, err=err, result=dict(rm.RESULT), rig=rig, ser=ser, t=clock.t, out=out.getvalue(), q_off=q_off,
                   hits_before_off=hits, bus=rm.BUS.copy(), can=bus.health(), from_csv=from_csv, stop_q=seen.get("q"),
                   on_after=[j.on for j in (rig.yaw, rig.roll, rig.leg.hip, rig.leg.knee, *a)])


class LegWalk6Test(unittest.TestCase):
  """Leg D on the new hip, all six motors walking in the air (2026-12-12): the hip's roll and yaw follow the sim's
  stride with the pitch, knee and ankle."""

  def test_walks_all_six(self):
    r = leg_walk6(yaw_start_deg=8.0)
    self.assertEqual(r.rc, 0, r.err + "\n" + r.out[-3000:] if r.err else r.out[-3000:])
    res = r.result
    self.assertEqual(res["rate_hz"], rm.WALK6_CAN_RATE)
    self.assertEqual(res["group"], 0)  # all six in one write (bus test run 231)
    self.assertEqual(r.bus, {"rate": rm.RATE, "group": 0})  # put back for the other tools
    self.assertAlmostEqual(res["yaw_start_deg"], 8.0, delta=2.0)  # the yaw's zero from its in stop
    self.assertAlmostEqual(res["hip_weight_level_nm"], 4.93 + 1.15, delta=0.4)
    self.assertAlmostEqual(res["roll_weight_level_nm"], 7.4, delta=0.8)
    self.assertLess(res["late_pct"], 2.0)
    self.assertGreater(res["loop_hz"], 0.9 * rm.WALK6_CAN_RATE)
    for n in ("hip", "knee"):
      self.assertLess(res[f"{n}_worst_err_deg"], 4.0)
    for n in ("roll", "yaw"):
      self.assertLess(res[f"{n}_worst_err_deg"], 2.0)
    self.assertLess(res["foot_worst_err_deg"], 3.0)
    self.assertLess(res["roll_peak_torque"], 1.5)
    self.assertLess(res["yaw_peak_torque"], 1.0)
    self.assertFalse(any(r.on_after))  # all six off
    self.assertLess(abs(r.q_off["roll"] - 1.6), 2.0)  # parked where it hangs, the toe straight ahead
    self.assertLess(abs(r.q_off["yaw"]), 2.0)
    self.assertLess(abs(r.q_off["hip"] - 2.5), 4.0)
    self.assertLess(max(r.hits_before_off["hip"], r.hits_before_off["roll"]), 0.05)  # never met a pitch or roll stop
    self.assertEqual(r.can.get("can_tx_lost", 0), 0)

  def test_the_hip_follows_the_stride(self):  # the roll and yaw really move (the sim's: roll -3.4..-0.8, yaw +0.6..+5.8)
    seen = {"roll": [], "yaw": []}
    real = rm.LegDHip.check

    def spy(self, g_r, g_y):
      real(self, g_r, g_y)
      for n, g in (("roll", g_r), ("yaw", g_y)):
        if g is not None and self.cmd[n] is not None:
          seen[n].append(g[1])
    rm.LegDHip.check = spy
    try:
      r = leg_walk6()
    finally:
      rm.LegDHip.check = real
    self.assertEqual(r.rc, 0, r.err)
    self.assertAlmostEqual(r.result["roll_band_deg"][0], -3.4, delta=0.2)
    self.assertAlmostEqual(r.result["yaw_band_deg"][1], 5.8, delta=0.2)
    self.assertGreater(r.result["roll_peak_speed"], 0.03)  # it moved in the walk (8x slower: ~0.07 rad/s at most)
    self.assertGreater(r.result["yaw_peak_speed"], 0.05)

  def test_yaw_starting_near_either_stop(self):
    for start in (-26.0, 38.0):
      with self.subTest(start=start):
        r = leg_walk6(yaw_start_deg=start)
        self.assertEqual(r.rc, 0, r.err)
        self.assertAlmostEqual(r.result["yaw_start_deg"], start, delta=2.0)

  def test_no_yaw_stop_stops_before_the_leg_moves(self):
    r = leg_walk6(yaw_stops=(-120.0, 42.0))
    self.assertNotEqual(r.rc, 0)
    self.assertIn("yaw: no stop", r.err)
    self.assertNotIn("knee_straight_deg", r.result)  # nothing else moved
    self.assertFalse(any(r.on_after))

  def test_pitch_motor_the_other_way_stops_at_the_back_stop(self):
    r = leg_walk6(pitch_sign=-1)  # "forward" lifts it backward: the back stop 40 deg away
    self.assertNotEqual(r.rc, 0)
    # with run 238's shin (2.19) the knee feels it first, the shin pulled the wrong way (the CAD's 1.15: the hip, 38 deg in)
    self.assertRegex(r.err, "met something|knee: .* beyond holding the leg's weight")
    self.assertLess(r.hits_before_off["hip"], 0.05)  # stopped before the back stop
    self.assertNotIn("hip_weight_level_nm", r.result)
    self.assertFalse(any(r.on_after))
    self.assertLess(abs(r.q_off["hip"] - 2.5), 8.0)  # carried back down to where it hung

  def test_refuses_without_a_recording(self):  # by hand or powered, never both (the builder, 2026-12-12)
    r = leg_walk6(record_first=False)
    self.assertEqual(r.rc, 2)
    self.assertIn("powered only", r.out)
    self.assertNotIn("all six on", r.out)
    self.assertFalse(any(r.on_after))
    self.assertLess(r.rig.leg.hip.w_peak, 0.01)  # nothing moved

  def test_leg_held_up_when_the_motors_came_on(self):
    """Run 233 (2026-12-12): the leg held up ~65 deg forward when the motors came on, let go during the foot's levelling:
    it stops before anything moves and brakes the leg down to where it hangs (the bench dropped it ~60 deg at 5.7 rad/s)."""
    r = leg_walk6(prop_deg=65.0, prop_release_s=1.0)
    self.assertNotEqual(r.rc, 0)
    self.assertIn("wasn't hanging free when the motors came on", r.err)
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertNotIn("yaw_start_deg", r.result)  # nothing else moved
    self.assertFalse(any(r.on_after))
    hip = r.rig.leg.hip
    self.assertLess(hip.w_peak, 0.3)  # from the brake on, and after switching off: sank, never dropped (sim: 0.11)
    self.assertLess(r.rig.leg.knee.w_peak, 0.3)
    self.assertLess(abs(r.q_off["hip"] - 2.5), 5.0)  # where it hangs when switched off
    self.assertLess(abs(hip.q / DEG - 2.5), 5.0)  # and still there 3 s later
    self.assertLess(hip.max_hit_speed, 0.05)  # never met the back stop

  def test_leg_propped_up_all_along(self):
    """Run 233's other half: the leg resting up on something that stays: the hip holds nothing, so it passes as hanging;
    the knee hangs 52 deg bent and its 45 deg search for the straight stop runs out. The stop must brake the leg down
    (it crashed on the unweighed shin and dropped it), here leaving it on its prop."""
    r = leg_walk6(prop_deg=65.0)
    self.assertNotEqual(r.rc, 0)
    self.assertIn("knee: no stop", r.err)
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertNotIn("Error", r.out)  # no crash in the lowering
    self.assertFalse(any(r.on_after))
    self.assertLess(r.rig.leg.hip.w_peak, 0.3)
    self.assertLess(r.rig.leg.knee.w_peak, 0.3)
    self.assertLess(abs(r.rig.leg.hip.q / DEG - (2.5 - 65.0)), 3.0)  # still on its prop

  def test_stop_mid_walk_brakes_the_leg_down(self):  # the builder, 2026-12-12: "a brake not a power off"
    r = leg_walk6(stop_at=("walk", 3.0), stop_again_s=2.0)
    self.assertTrue(r.err.startswith("signal"), r.err)
    self.assertIn("the roll brakes with the leg", r.out)
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertIn("STOP again", r.out)  # pressed twice: the second changes nothing
    self.assertFalse(any(r.on_after))
    for j in (r.rig.leg.hip, r.rig.leg.knee, r.rig.roll):
      self.assertLess(j.w_peak, 0.3)
    self.assertLess(abs(r.rig.leg.hip.q / DEG - 2.5), 6.0)  # settled near where it hangs, and stays there
    self.assertLess(abs(r.rig.roll.q / DEG - 1.6), 4.0)

  def test_ladder_climbs_then_stops_itself_short_of_the_limits(self):  # 2026-12-12, after run 238
    r = leg_walk6(cycles=3, ladder="8,6,4,3,2,1.5,1")
    self.assertEqual(r.rc, 0, r.err or r.out[-2000:])
    top = r.result["top_slow"]
    # the speed-aware check (B, 2026-12-13; learning off since run 245): the sim's leg climbs to 1.5x; 1x would put the
    # knee near its 4 N*m (3.87 when it went there, before the peaks were guessed from the planned speed push)
    self.assertEqual(top, 1.5)
    self.assertIn("the next speed would have the knee peaking", r.result["stopped_because"])
    self.assertNotIn("learned for the next speed", r.out)
    for g in r.result["rungs"]:
      for n in ("hip", "knee", "roll", "yaw"):
        self.assertLess(g[f"{n}_share_p99"], rm.LADDER6_SHARE, (g["slow"], n))
    for g in r.result["rungs"]:  # every speed well inside the aborts
      self.assertLess(g["hip_peak_torque"], rm.LEGD_ABS["hip"] - rm.LADDER_PEAK_MARGIN["hip"])
      self.assertLess(g["knee_peak_torque"], rm.LEGD_ABS["knee"] - rm.LADDER_PEAK_MARGIN["knee"])
      self.assertLess(g["knee_p99_torque"], rm.LADDER6_LINK_TQ)
      self.assertLess(max(g["roll_worst_err_deg"], g["yaw_worst_err_deg"], g["foot_worst_err_deg"]), 3.5)
      self.assertEqual(g["late_pct"], 0.0)
    self.assertFalse(any(r.on_after))
    self.assertLess(abs(r.q_off["hip"] - 2.5), 4.0)  # set down where it hangs

  def test_ladder_stops_where_run_240_should_have(self):  # 2026-12-13: run 240's numbers, speed by speed
    def rung(slow, hip, knee, roll, yaw):
      return {"slow": slow, "hip_p99_torque": hip, "knee_p99_torque": knee, "roll_p99_torque": roll, "yaw_p99_torque": yaw,
              "hip_worst_err_deg": 0.7, "knee_worst_err_deg": 0.8, "roll_worst_err_deg": 0.4, "yaw_worst_err_deg": 0.5,
              "foot_worst_err_deg": 1.1, "hip_peak_torque": 2.0, "knee_peak_torque": 2.2, "roll_peak_torque": 1.0,
              "yaw_peak_torque": 0.6, "M04_peak_torque": 0.65, "M05_peak_torque": 0.62, "late_pct": 0.0}
    bench = [rung(8.0, 0.40, 0.35, 0.40, 0.34), rung(6.0, 0.44, 0.38, 0.41, 0.36), rung(4.0, 0.42, 0.38, 0.42, 0.31),
             rung(3.0, 0.46, 0.38, 0.45, 0.35), rung(2.0, 0.84, 0.43, 0.74, 0.36)]
    rungs = [8.0, 6.0, 4.0, 3.0, 2.0, 1.5, 1.0]
    for i in range(4):  # 8 .. 3x: climb on
      self.assertEqual(rm._walk6_climb(bench[:i + 1], rungs), [], bench[i]["slow"])
    why = rm._walk6_climb(bench, rungs)  # after 2x: stop (1.5x tripped the hip's 1.5 N*m abort)
    self.assertTrue(any(w.startswith("the next speed would have the hip") for w in why), why)
    self.assertAlmostEqual(bench[-1]["next"]["hip_p99_torque"], 1.44, delta=0.02)  # 1.5x measured ~1.45

  def test_with_the_speed_aware_check_run_240_climbs_to_1_5x(self):  # run 240's log replayed with B's shares
    rungs = [8.0, 6.0, 4.0, 3.0, 2.0, 1.5, 1.0]
    shares = [0.183, 0.178, 0.162, 0.193, 0.402, 0.599]  # the hip's, 99% of ticks
    bench = []
    for x, sh in zip(rungs, shares):
      g = {"slow": x, "late_pct": 0.0, "foot_worst_err_deg": 1.1, "hip_worst_err_deg": 0.9, "knee_worst_err_deg": 1.0,
           "roll_worst_err_deg": 0.5, "yaw_worst_err_deg": 0.5, "hip_peak_torque": 2.0, "knee_peak_torque": 2.2,
           "roll_peak_torque": 1.2, "yaw_peak_torque": 0.6, "M04_peak_torque": 0.65, "M05_peak_torque": 0.62}
      g.update({f"{n}_share_p99": 0.2 for n in ("knee", "roll", "yaw")}, hip_share_p99=sh)
      bench.append(g)
    for i in range(5):  # 8 .. 2x: climb on (after 2x the guess for 1.5x is ~0.63, under 2/3; it measured 0.60)
      self.assertEqual(rm._walk6_climb(bench[:i + 1], rungs), [], bench[i]["slow"])
    self.assertAlmostEqual(bench[4]["next"]["hip_share_p99"], 0.63, delta=0.01)
    why = rm._walk6_climb(bench, rungs)  # after 1.5x: not 1x
    self.assertTrue(any(w.startswith("the next speed would have the hip using") for w in why), why)

  def test_a_wall_in_the_stride_still_stops_it_at_speed(self):  # B allows for the speed terms, not for a wall
    r = leg_walk6(cycles=3, ladder="3,2", hip_wall_at=(2, 15.0))
    self.assertIn("  2 x slower", r.out)
    self.assertTrue(r.err and r.err.startswith("hip: ") and "beyond" in r.err, r.err)
    self.assertNotIn("hip_weight_level_nm", r.err)
    self.assertFalse(any(r.on_after))
    self.assertLess(abs(r.q_off["hip"] - 2.5), 8.0)  # set down near where it hangs

  def test_learning_the_speed_terms_when_switched_on(self):  # A, off on the bench since run 245
    with mock.patch.object(rm, "WALK6_LEARN", True):
      r = leg_walk6(cycles=3, ladder="8,6,4,3,2")
    self.assertEqual(r.rc, 0, r.err)
    self.assertIn("learned for the next speed: hip inertia", r.out)
    hip = r.result["rungs"][-2]["learned"]["hip"]
    self.assertGreater(hip[0], 1.0)  # the sim's leg is heavier to swing than the tool's 0.175 (run 245's bench: x0.5)
    for lo_hi, f in zip(rm.LADDER6_SCALE, hip):
      self.assertTrue(lo_hi[0] <= f <= lo_hi[1])

  def test_stride_learning_finds_a_pattern_that_repeats_every_stride(self):  # the learner alone, made-up rows
    B, total_strides = rm.STRIDE_BINS, 3
    c_true = [0.3 * math.sin(2 * math.pi * b / B) for b in range(B)]  # the same at every speed
    d_true = [2.0 * math.cos(4 * math.pi * b / B) for b in range(B)]  # grows with speed^2
    tab = rm.StrideTable("hip")
    rng = random.Random(3)
    for x in (8.0, 6.0, 4.0, 3.0, 2.0):
      Tr = rm.WALK_D["period"] * x
      ramp = min(rm.WALK_RAMP, max(0.5, Tr))
      total, u = total_strides * Tr, 1.0 / x ** 2
      sent = tab.at_bins(u)
      rows, t, dt = [], 0.0, 1.0 / 167
      while t < total + ramp:
        tt = t + rm._lead()
        tau = rm._warp(tt, total, ramp)[0]
        b = int((tau % Tr) / Tr * B) % B
        missed = c_true[b] + d_true[b] * u - sent[b]  # what the spring + damper still had to add
        rows.append(("walk:hip", t, 0.0, 0.0, 20.0, 1.0, 1.0, t, 0.0, 0.0, 1.0 + missed + rng.gauss(0, 0.13), 30.0))
        t += dt
      cnt, fb, er = rm._stride_bins(rows, "hip", 0.0, total, ramp, Tr)
      self.assertEqual(sum(cnt), sum(1 for r in rows if ramp <= r[1] + rm._lead() <= total))  # full speed only
      tab.add(cnt, rm._stride_missed(cnt, fb, er, 0.17, Tr, sent), u)
      tab.fit(1.0 / 1.5 ** 2)
    want = [c + d / 1.5 ** 2 for c, d in zip(c_true, d_true)]
    got = tab.at_bins(1.0 / 1.5 ** 2)
    err = math.sqrt(sum((g - w) ** 2 for g, w in zip(got, want)) / B)
    self.assertLess(err, 0.12, err)  # of a pattern up to ~1.2 N*m (smoothing + noise)
    self.assertLessEqual(max(abs(v) for v in got), rm.STRIDE_CAP["hip"] + 1e-9)  # never past the cap
    self.assertLessEqual(max(abs(tab.value(k / 997, 1.0)) for k in range(997)), rm.STRIDE_CAP["hip"] + 1e-9)

  def test_stride_learning_halves_what_the_hip_uses_at_speed(self):  # sim: the same ladder, learning off and on
    got = {}
    for on in (False, True):
      with mock.patch.object(rm, "STRIDE_LEARN", on):
        r = leg_walk6(cycles=3, ladder="8,6,4,3,2")
      self.assertEqual(r.rc, 0, r.err)
      got[on] = r.result["rungs"][-1]
      self.assertEqual(got[on]["slow"], 2.0)
    self.assertLess(got[True]["hip_share_p99"], 0.6 * got[False]["hip_share_p99"], (got[True]["hip_share_p99"], got[False]["hip_share_p99"]))
    self.assertLess(got[True]["hip_worst_err_deg"], got[False]["hip_worst_err_deg"])
    self.assertIn("stride_learned_nm", r.result["rungs"][0])

  def test_ladder_refuses_a_bad_list(self):
    for bad in ("4,8", "8,0.5", "8,fast"):
      r = leg_walk6(ladder=bad)
      self.assertEqual(r.rc, 2, bad)
      self.assertIn("refused: ladder", r.out)
      self.assertFalse(any(r.on_after))

  def test_stop_in_a_fast_speed_brakes_the_leg_down(self):  # the leg swinging at up to 3 rad/s when pressed
    r = leg_walk6(cycles=3, ladder="8,6,4,3,2,1.5,1", stop_at=("walk", 1.9, 6))
    self.assertTrue(r.err.startswith("signal"), r.err)
    self.assertIn("  1.5 x slower", r.out)
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertFalse(any(r.on_after))
    for j in (r.rig.leg.hip, r.rig.leg.knee, r.rig.roll):
      self.assertLess(j.w_peak, 0.3)
    self.assertLess(abs(r.rig.leg.hip.q / DEG - 2.5), 6.0)
    self.assertLess(r.hits_before_off["hip"], 0.05)

  def test_stop_while_lifting_the_leg(self):
    r = leg_walk6(stop_at=("hcal", 4.0))
    self.assertTrue(r.err.startswith("signal"), r.err)
    self.assertLess(r.stop_q - 2.5, -20.0)  # raised 20+ deg forward when pressed
    self.assertNotIn("hip_weight_level_nm", r.result)
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertFalse(any(r.on_after))
    self.assertLess(r.rig.leg.hip.w_peak, 0.3)
    self.assertLess(abs(r.rig.leg.hip.q / DEG - 2.5), 6.0)

  def test_a_sticky_spot_in_the_lift_is_not_something_in_the_way(self):
    """Run 236 (2026-12-12): 4.5 deg into the lift the hip stuck for ~0.15 s (stick-slip: run 230 moved the same way
    there, pushing the same ~0.9 N*m); it had set off holding friction the other way, so the stall test (1 N*m harder
    than at the start) took the weight it was lifting for something in the way. The unweighed lift now allows for the
    weight it gains as it rises."""
    # 0.5: with the rig at run 238's weights, the old stall test (no allowance) stops here as run 236 did, and 0.4
    # passes it (checked 2026-12-12); the allowance passes up to ~0.55 (the rig with the CAD's 1.15 shin: 0.8)
    r = leg_walk6(hip_sticky=(4.5, 0.5))
    self.assertEqual(r.rig.leg.hip.sticky_state, "done")  # it did stick there, and broke free
    self.assertEqual(r.rc, 0, (r.err or "") + "\n" + r.out[-2500:])
    self.assertAlmostEqual(r.result["hip_weight_level_nm"], 3.81 + 2.19, delta=0.5)

  def test_something_in_front_of_the_leg_stops_the_lift(self):
    r = leg_walk6(front_block_deg=20.0)
    self.assertNotEqual(r.rc, 0)
    self.assertIn("hip: the leg met something", r.err)
    self.assertIn("lowering the leg on the brake", r.out)
    self.assertFalse(any(r.on_after))
    self.assertLess(r.rig.leg.hip.w_peak, 0.3)
    self.assertLess(abs(r.rig.leg.hip.q / DEG - 2.5), 6.0)

  def test_leg_pushed_sideways_mid_walk_stops_and_lowers_the_leg(self):
    r = leg_walk6(roll_push_nm=3.0)
    self.assertNotEqual(r.rc, 0)
    self.assertTrue(r.err.startswith("roll:"), r.err)
    self.assertIn("carrying the leg back down", r.out)
    self.assertFalse(any(r.on_after))
    self.assertLess(abs(r.q_off["hip"] - 2.5), 4.0)  # set down where it hangs
    self.assertLess(r.hits_before_off["hip"], 0.05)

  def test_refuses_bad_settings_with_nothing_on(self):
    for kw in ({"rate": 333.0}, {"rate": 50.0}, {"ids": (1, 6, 2, 3, 4, 4)}):
      with self.subTest(kw=kw):
        r = leg_walk6(record_first=False, **kw)
        self.assertEqual(r.rc, 2, r.err)
        self.assertEqual(sum(r.ser.enables.values()), 0)

  def test_missed_replies(self):
    r = leg_walk6(drop=0.01)
    self.assertEqual(r.rc, 0, r.err)


if __name__ == "__main__":
  unittest.main(verbosity=2)
