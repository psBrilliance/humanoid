"""Both legs at once, one program per leg (robstride_legs.py), in real time (2026-12-08). Each leg's worker is its
own process pinned to its own core and talks robstride_can's SocketCAN code over a local socket to a stand-in for
its bus: a process running the simulator's joint physics (test_robstride_move_sim.Joint) in real time, six motors,
answering each command ~0.6-1.0 ms later as a USB adapter would, and switching a motor off when its canTimeout runs
out. Real processes and real clocks: what the Pi would run, minus the wire.

  cd hardware && python3 -m unittest test_robstride_legs_sim
"""

import heapq
import io
import math
import os
import select
import signal
import socket
import sys
import time
import types
import unittest
from pathlib import Path

sys.modules.setdefault("serial", types.ModuleType("serial"))  # robstride_at imports pyserial; nothing here opens a port
sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_robstride_move_sim as T  # noqa: E402
import robstride_move as rm  # noqa: E402
import robstride_can as rcan  # noqa: E402
import robstride_legs as legs  # noqa: E402

DEG = math.pi / 180
# One leg's six motors: hip yaw, hip roll, hip pitch, knee, the two ankle motors. (N*m to hold level, hanging angle deg)
WEIGHTS = [(0.0, 0.0), (2.0, 20.0), (5.0, 20.0), (1.2, 20.0), (0.3, 20.0), (0.3, 20.0)]
KP, KD = [30.0, 40.0, 50.0, 30.0, 15.0, 15.0], [0.5, 0.8, 1.0, 0.6, 0.3, 0.3]
CAPS = [4.0, 6.0, 8.0, 4.0, 2.0, 2.0]
AMPS = [0.05, 0.08, 0.35, 0.5, 0.15, 0.15]  # rad, out and back once a second
IDS = ([1, 2, 3, 4, 5, 6], [7, 8, 9, 10, 11, 12])  # M01-M06 on the left bus, M07-M12 on the right
STAND_IN_CORES = (None, None)  # unpinned on the PC: pinned to WSL's virtual cores 4 / 5 they stalled far more often
LATE_TICKS_OK = 3  # of ~500: WSL (Linux in a Windows VM) freezes a process for 5-25 ms now and then (2026-12-08: one
#   late tick in ~1 run of 4); the Pi runs Linux on the metal (measured there separately)


class RealClock:
  @property
  def t(self):
    return time.monotonic()

  def advance(self, dt):
    pass


class RtMotors(T.SimSerial):
  """One bus's motors in real time behind a socket (SimSerial's motor side; frames as robstride_can sends them)."""
  SUBSTEP = 0.0005  # s of physics per step (the Pi 3B runs it at 0.002: its stand-ins share one core)

  def __init__(self, sock, joints, delay=0.0006, jitter=0.0004, seed=1):
    super().__init__(RealClock(), joints, seed=seed)
    self.sock, self.delay, self.jitter = sock, delay, jitter
    self.outq, self.n, self.off_at = [], 0, {}

  def _reply(self, comm, extra, data):
    self.n += 1
    can_id = rcan.EFF_FLAG | ((comm & 0x1F) << 24) | ((extra & 0xFFFF) << 8) | rm.at.HOST_ID
    heapq.heappush(self.outq, (time.monotonic() + self.delay + self.rng.random() * self.jitter, self.n,
                               rcan.FRAME.pack(can_id, len(data), bytes(data).ljust(8, b"\x00"))))

  def _command(self, comm, extra, d, data):
    super()._command(comm, extra, d, data)
    if d in self.joints:
      if comm == rm.ENABLE:
        self.off_at.pop(d, None)
      elif comm == rm.at.DISABLE:
        self.off_at.setdefault(d, (time.monotonic(), "switched off"))

  def watchdog(self):
    now = time.monotonic()
    for d, j in self.joints.items():
      if j.on and self.timeout[d] and now - self.last_cmd[d] > self.timeout[d] / 20000:
        j.on = False
        self.off_at.setdefault(d, (now, "canTimeout"))

  def serve(self, quit, report, tag, core=None):
    if core is not None and core in os.sched_getaffinity(0):
      os.sched_setaffinity(0, {core})  # never on a leg's core (an unpinned busy stand-in parked on one stalled it)
    self.sock.setblocking(False)
    last = check = time.monotonic()
    while True:
      now = time.monotonic()
      if now - check > 0.02:  # the quit Event has a lock inside: asked thousands of times a second by both stand-ins,
        if quit.is_set():  # one stalled the other for 4-16 ms now and then (1 run in 4 lost a tick); 50 times a second
          break
        check = now
      if now - last >= self.SUBSTEP:
        dt, last = min(now - last, 0.05), now
        n = max(1, math.ceil(dt / self.SUBSTEP - 1e-9))
        for j in self.joints.values():
          for _ in range(n):
            j.step(dt / n)
      self.watchdog()
      while self.outq and self.outq[0][0] <= now:
        self.sock.send(heapq.heappop(self.outq)[2])
      wait = min(0.0005, max(0.0, self.outq[0][0] - now)) if self.outq else 0.0005
      if select.select([self.sock], [], [], wait)[0]:
        while True:
          try:
            raw = self.sock.recv(16)
          except BlockingIOError:
            break
          can_id, dlc, data = rcan.FRAME.unpack(raw)
          ext = can_id & rcan.EFF_MASK
          self._command((ext >> 24) & 0x1F, (ext >> 8) & 0xFFFF, ext & 0xFF, data[:dlc])
    report.put((tag, {d: {"on": j.on, "off_at": self.off_at.get(d), "q_max_deg": round(j.q_max / DEG, 1),
                          "hit": j.max_hit_speed} for d, j in self.joints.items()}))


def leg_joints(seed, snag_deg=None):
  return [T.Joint(A, seed=seed + k, tilt=tilt * DEG, catch_at=(snag_deg * DEG if snag_deg and k == 3 else None))
          for k, (A, tilt) in enumerate(WEIGHTS)]


def run(seconds=2.5, hook=None, snag_leg=None, snag_deg=30.0, rate=200.0):
  """Both legs through robstride_legs.run_legs: two motor stand-ins, two leg workers (cores 2 and 3, the coordinator
  on 1). Returns (the coordinator's report, {leg: each motor's end state})."""
  import multiprocessing as mp
  rm.time = rm.at.time = rcan.time = time  # real clocks (the one-process sim tests swap in their own)
  ctx = mp.get_context("fork")
  quit, reports = ctx.Event(), ctx.Queue()
  makers, servers = [], []
  for i, ids in enumerate(IDS):
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    joints = dict(zip(ids, leg_joints(10 * i, snag_deg if snag_leg == i else None)))
    srv = ctx.Process(target=lambda b=b, joints=joints, i=i: RtMotors(b, joints, seed=i).serve(quit, reports, i, core=STAND_IN_CORES[i]),
                      daemon=True)
    srv.start()
    servers.append(srv)

    def make_bus(a=a):
      sys.stdout = io.StringIO()  # the worker's own prints (canTimeout read back x6) stay out of the test output
      return rcan.Bus(sock=a)
    makers.append(make_bus)
  cfg = legs.Cfg(legs=[legs.Leg(n, list(ids), KP, KD, CAPS, core=c) for n, ids, c in (("left", IDS[0], 2), ("right", IDS[1], 3))],
                 traj=legs.sway([AMPS, AMPS]), seconds=seconds, rate=rate, coord_core=1)
  try:
    rep = legs.run_legs(cfg, makers, hook=hook)
  finally:
    time.sleep(0.3)  # let a killed leg's motors time out
    quit.set()
    motors = {}
    for _ in servers:
      try:
        tag, st = reports.get(timeout=3.0)
        motors[tag] = st
      except Exception:
        pass
    for srv in servers:
      srv.join(timeout=2.0)
  return rep, motors


class TwoLegsTest(unittest.TestCase):

  def test_both_legs_walk_each_on_its_own_core(self):
    rep, motors = run()
    self.assertTrue(rep["ok"], rep)
    self.assertEqual(rep["stop"], "done")
    for leg, core in zip(rep["legs"], (2, 3)):
      self.assertEqual(leg["core"], core)
      self.assertGreater(leg["loop_hz"], 185, leg)
      self.assertLessEqual(len(leg["late_at"]), LATE_TICKS_OK, leg)
      print(f"\n  {leg['name']}: core {leg['core']}, {leg['loop_hz']} Hz, {leg['cpu_pct']}% of its core, "
            f"slowest reply {leg['max_reply_ms']} ms, missed {leg['missed']}", end="")
    for tag in (0, 1):
      for d, st in motors[tag].items():
        self.assertFalse(st["on"], (tag, d))
        self.assertEqual(st["off_at"][1], "switched off", (tag, d))  # by its leg, not by the timeout
        self.assertLess(st["hit"], 0.3, (tag, d))  # nothing banged into a stop

  def test_killing_one_legs_program_stops_the_other(self):
    killed = {}

    def hook(t, procs, sh):
      if t >= 1.0 and not killed:
        killed["t"] = time.monotonic()
        os.kill(procs[0].pid, signal.SIGKILL)  # the left leg's program crashes mid-walk

    rep, motors = run(hook=hook)
    self.assertFalse(rep["ok"])
    self.assertIn(rep["stop_code"], (legs.LEG_DIED + 0, legs.LEG_SILENT + 0), rep["stop"])
    self.assertIsNone(rep["legs"][0])  # killed: it never reported
    right = rep["legs"][1]
    self.assertFalse(right["ok"])
    self.assertLess(rep["saw"][1] - killed["t"], 0.04, rep)  # the right leg noticed within 40 ms
    for d, st in motors[1].items():
      self.assertEqual(st["off_at"][1], "switched off", d)  # the right leg stopped itself, gently
    for d, st in motors[0].items():  # nobody left to talk to the left leg's motors: their canTimeout (0.2 s)
      self.assertEqual(st["off_at"][1], "canTimeout", d)
      self.assertLess(st["off_at"][0] - killed["t"], 0.2 + 0.05, d)

  def test_the_policy_stalling_stops_both_legs(self):
    stalled = {}

    def hook(t, procs, sh):
      if t >= 1.0 and not stalled:
        stalled["t"] = time.monotonic()
        time.sleep(0.25)  # the policy hangs: no new targets for 250 ms

    rep, motors = run(hook=hook)
    self.assertEqual(rep["stop_code"], legs.POLICY_STALE, rep["stop"])
    for i in (0, 1):
      self.assertFalse(rep["legs"][i]["ok"])
      self.assertLess(rep["saw"][i] - stalled["t"], legs.STALE_S + 0.04, rep)
      for d, st in motors[i].items():
        self.assertEqual(st["off_at"][1], "switched off", (i, d))

  def test_one_leg_aborting_stops_the_other(self):
    rep, motors = run(snag_leg=1)  # something catches the right knee past 30 deg
    self.assertEqual(rep["stop_code"], legs.LEG_ABORT + 1, rep["stop"])
    self.assertIn("right:10", rep["legs"][1]["reason"])  # the knee (M10) said why
    self.assertEqual(rep["legs"][0]["reason"], "leg 1 aborted")
    self.assertLess(rep["saw"][0] - rep["stop_t"], 0.03, rep)  # the left leg stopped within a few ticks
    for i in (0, 1):
      for d, st in motors[i].items():
        self.assertEqual(st["off_at"][1], "switched off", (i, d))


if __name__ == "__main__":
  unittest.main(verbosity=2)
