#!/usr/bin/env python3
"""Both legs at once: one program per leg, each on its own core and its own CAN bus (2026-12-08; simulator only so
far: test_robstride_legs_sim.py). Python runs one program on one core, so a leg per program is what lets the Pi use
more than one core (the builder, 2026-12-08: "using more than one core per control is a real unlock").

  coordinator (the caller's process: "the policy", targets POLICY_HZ times a second)
     |  shared memory: the targets, one stop flag, every leg's heartbeat
     +-- leg worker 0 (own process, pinned to its core, owns its bus): streams its motors at `rate` (200 Hz)
     +-- leg worker 1 (the same)

Between policy steps each leg moves its targets along the commanded velocity (at most one policy step ahead): the
fast stream between slow decisions, as the G1 does.

Safety between the legs (nothing upstairs can leave one leg walking alone):
  * one stop flag: whoever stops (a leg's abort, the coordinator, Ctrl-C) sets it; every leg checks it every tick;
  * heartbeats: each leg stamps every tick; every leg and the coordinator watch the others, and a leg silent for
    HEARTBEAT_S stops everyone; the coordinator also sees a worker process die;
  * the policy watchdog: a leg stops if the targets are older than STALE_S (3 policy steps) or the coordinator's
    process is gone;
  * a stop: each leg freezes where its motors are, fades the spring to nothing over `fade_s` (no drop, no jump),
    then switches its motors off; if a whole leg process dies, its motors' canTimeout switches them off.
Each leg keeps the single-leg tool's aborts (robstride_move.run2: torque, tracking, temperature, faults, 0.1 s of
silence from any motor).
"""

import math
import os
import time
from dataclasses import dataclass, field

import robstride_move as rm

HEARTBEAT_S = 0.050  # s: a leg silent this long (10 ticks at 200 Hz) stops everyone; a crashed leg is caught sooner
#   (the coordinator sees its process end, <= 20 ms). 25 ms stopped healthy runs: plain Linux (not real-time) can freeze
#   a process that long now and then (seen on the PC's WSL, 2026-12-08)
STALE_S = 0.060  # s: targets older than this (3 policy steps at 50 Hz) stop the legs
START_WAIT_S = 3.0  # s: a leg holding its start pose this long without targets gives up
POLICY_HZ = 50.0
SOFT_KD = 0.5  # N*m*s/rad: the least damping while the spring fades
MAX_LEGS, MAX_MOTORS = 4, 8

# Stop codes (shared STOP): who stopped it.
DONE, COORD_STOP, POLICY_STALE, COORD_GONE = 1, 2, 3, 4
LEG_ABORT, LEG_DIED, LEG_SILENT = 10, 20, 30  # + the leg's index

# Shared memory layout (doubles).
STOP, STOP_T, SEQ, T_TGT = 0, 1, 2, 3
_LEG0 = 4  # per leg: heartbeat time, ticks, state, time it saw the stop
HB, TICKS, STATE, SAW = 0, 1, 2, 3
_LEG_N = 4
_TGT0 = _LEG0 + MAX_LEGS * _LEG_N  # per leg, per motor: offset from its start pose, velocity, feed-forward torque
SIZE = _TGT0 + MAX_LEGS * MAX_MOTORS * 3
INIT, READY, STOPPING, FINISHED = 0.0, 1.0, 2.0, 3.0

STOP_WHY = {DONE: "done", COORD_STOP: "the coordinator stopped it", POLICY_STALE: "the policy's targets stopped coming",
            COORD_GONE: "the coordinator's program is gone"}


def why(code: float) -> str:
  c = int(code)
  if c in STOP_WHY:
    return STOP_WHY[c]
  kind, leg = (c // 10) * 10, c % 10
  return {LEG_ABORT: f"leg {leg} aborted", LEG_DIED: f"leg {leg}'s program died",
          LEG_SILENT: f"leg {leg} went silent"}.get(kind, f"code {c}")


@dataclass
class Leg:
  name: str
  ids: list  # CAN ids on this leg's bus
  kp: list  # per motor
  kd: list
  torque_cap: list  # N*m per motor (abort above)
  speed_cap: float = 4.5  # rad/s (the sim's walk peaks at 4.5)
  core: int | None = None  # pin the worker here


@dataclass
class Cfg:
  legs: list
  traj: object  # traj(t) -> per leg, per motor (offset from the start pose, velocity, feed-forward torque)
  seconds: float = 3.0
  rate: float = 200.0
  policy_hz: float = POLICY_HZ
  ticks: int = 4000  # canTimeout (20000 = 1 s): 0.2 s
  fade_s: float = 0.5
  coord_core: int | None = None
  extra: dict = field(default_factory=dict)


class _Stopped(Exception):
  """Someone else stopped (or the coordinator finished): this leg stops calmly."""


class _Blame(rm.Abort):
  """An abort that names who failed (another leg, the policy), so the stop flag says so."""

  def __init__(self, code: int, msg: str):
    super().__init__(msg)
    self.code = code


def _leg(i: int, k: int) -> int:
  return _LEG0 + i * _LEG_N + k


def _tgt(i: int, j: int) -> int:
  return _TGT0 + (i * MAX_MOTORS + j) * 3


def _pin(core) -> int | None:
  if core is None or not hasattr(os, "sched_setaffinity") or core not in os.sched_getaffinity(0):
    return None
  os.sched_setaffinity(0, {core})
  return core


def set_stop(sh, code: int) -> None:
  if not sh[STOP]:  # the first reason stays
    sh[STOP_T] = time.monotonic()
    sh[STOP] = code


def write_targets(sh, t_tgt: float, per_leg: list) -> None:
  """The coordinator's side (seqlock: odd while writing)."""
  sh[SEQ] += 1
  for i, motors in enumerate(per_leg):
    for j, (off, vel, tff) in enumerate(motors):
      b = _tgt(i, j)
      sh[b], sh[b + 1], sh[b + 2] = off, vel, tff
  sh[T_TGT] = t_tgt
  sh[SEQ] += 1


def read_targets(sh, i: int, n: int, prev):
  """A leg's side: (seq, time, [(off, vel, tff)]) or prev if the coordinator is mid-write."""
  s1 = sh[SEQ]
  if int(s1) % 2:
    return prev
  t = sh[T_TGT]
  vals = [(sh[_tgt(i, j)], sh[_tgt(i, j) + 1], sh[_tgt(i, j) + 2]) for j in range(n)]
  return (s1, t, vals) if sh[SEQ] == s1 else prev


def leg_main(i: int, cfg: Cfg, sh, make_bus, out, parent: int) -> None:
  """One leg's program: enable, follow the shared targets at cfg.rate, stop with the others."""
  leg = cfg.legs[i]
  core = _pin(leg.core)
  rm.BUS.update(rate=float(cfg.rate), group=0)  # all of this leg's commands in one write
  res = {"leg": i, "name": leg.name, "core": core, "ok": False, "reason": ""}
  motors, start, rows, stats = [], [], [], {}
  tg = [None]
  try:
    bus = make_bus()
    motors = [rm.Motor(bus, d) for d in leg.ids]
    for m in motors:
      rm.set_timeout(m, cfg.ticks)
    fbs = rm._enable_fed(motors)
    if len(fbs) < len(motors) or any(f is None for f in fbs):
      raise rm.Abort(f"{leg.name}: motor {motors[len(fbs) - 1].dev} didn't answer its enable")
    start = [f[1] for f in fbs]
    t_ready = time.monotonic()
    sh[_leg(i, HB)], sh[_leg(i, STATE)] = t_ready, READY
    period_cap = 1.0 / cfg.policy_hz

    def traj_for(j):
      def traj(_t):
        if j == 0:  # once per tick: the newest complete targets
          tg[0] = read_targets(sh, i, len(motors), tg[0])
        cur = tg[0]
        if cur is None or cur[0] == 0:  # no targets yet: hold the start pose
          return start[j], 0.0, leg.kp[j], leg.kd[j], 0.0
        off, vel, tff = cur[2][j]
        ahead = min(max(0.0, time.monotonic() - cur[1]), period_cap)
        return start[j] + off + vel * ahead, vel, leg.kp[j], leg.kd[j], tff
      return traj

    def check(_t, _got):
      now = time.monotonic()
      sh[_leg(i, HB)] = now
      sh[_leg(i, TICKS)] += 1
      if sh[STOP]:
        sh[_leg(i, SAW)] = now
        raise _Stopped(why(sh[STOP]))
      for k in range(len(cfg.legs)):
        if k != i and sh[_leg(k, STATE)] == READY and now - sh[_leg(k, HB)] > HEARTBEAT_S:
          raise _Blame(LEG_SILENT + k, f"{leg.name}: leg {k} silent for {1000 * (now - sh[_leg(k, HB)]):.0f} ms")
      cur = tg[0]
      if cur is None or cur[0] == 0:
        if now - t_ready > START_WAIT_S:
          raise rm.Abort(f"{leg.name}: no targets {START_WAIT_S:g} s after switching on")
      elif now - cur[1] > STALE_S:
        raise _Blame(POLICY_STALE, f"{leg.name}: the targets are {1000 * (now - cur[1]):.0f} ms old (the policy stopped)")
      if os.getppid() != parent:
        raise _Blame(COORD_GONE, f"{leg.name}: the coordinator's program is gone")

    spec = [{"m": m, "name": f"{leg.name}:{m.dev}", "traj": traj_for(j), "torque_cap": leg.torque_cap[j],
             "abs_cap": leg.torque_cap[j], "speed_cap": leg.speed_cap, "tff_cap": 4.0} for j, m in enumerate(motors)]
    cpu0, t0 = time.process_time(), time.monotonic()
    try:
      rm.run2(spec, cfg.seconds + START_WAIT_S + 10.0, rows, "legs", t0, stats, check=check)
    finally:
      span = time.monotonic() - t0
      res.update(loop_hz=round(stats.get("ticks", 0) / span, 1) if span > 0 else None,
                 cpu_pct=round(100 * (time.process_time() - cpu0) / span, 1) if span > 0 else None,
                 missed=sum(v for k, v in stats.items() if k.startswith("missed_")),
                 max_reply_ms=round(stats.get("max_reply_ms", 0.0), 2), ticks=stats.get("ticks", 0),
                 late_at=stats.get("late_at", []), started=round(t0, 3))
    res.update(ok=True, reason="run ended")
  except _Stopped as e:
    res.update(ok=sh[STOP] == DONE, reason=str(e))
  except (rm.Abort, KeyboardInterrupt, OSError) as e:
    set_stop(sh, getattr(e, "code", LEG_ABORT + i))
    sh[_leg(i, SAW)] = time.monotonic()
    res.update(ok=False, reason=str(e) or type(e).__name__)
  finally:
    sh[_leg(i, STATE)] = STOPPING
    try:
      _soft_stop(motors, leg, cfg, sh, i)
    finally:
      _disable_all(motors)
      sh[_leg(i, STATE)] = FINISHED
      res["off_at"] = time.monotonic()
      out.put(res)


def _disable_all(motors: list) -> None:
  """Every motor off at once, three times over (one at a time, as the one-leg tool does, takes ~80 ms each: the
  last of six would reach its canTimeout first)."""
  for _ in range(3):
    for m in motors:
      try:
        m.tx(rm.at.DISABLE, rm.at.HOST_ID)
      except OSError:
        pass
    time.sleep(0.005)
  for m in motors:
    m.enabled = False


def _soft_stop(motors: list, leg: Leg, cfg: Cfg, sh, i: int) -> None:
  """Freeze each motor where it is and fade its spring to nothing over cfg.fade_s (damping stays), still stamping the
  heartbeat; a motor that stops answering ends the fade early (it is switched off next anyway)."""
  if not motors:
    return
  hold = [(m.last[1] if m.last else None) for m in motors]
  live = [(m, p, j) for j, (m, p) in enumerate(zip(motors, hold)) if p is not None]
  n = max(1, int(cfg.fade_s * cfg.rate))
  nxt = time.monotonic()
  for k in range(n):
    f = 1.0 - (k + 1) / n
    cmds = [(p, 0.0, leg.kp[j] * f, max(leg.kd[j], SOFT_KD), 0.0) for m, p, j in live]
    try:
      got = rm.exchange([m for m, _p, _j in live], cmds, time.monotonic())
    except OSError:
      return
    sh[_leg(i, HB)] = time.monotonic()
    if all(g is None for g in got):
      return
    nxt += 1.0 / cfg.rate
    time.sleep(max(0.0, nxt - time.monotonic()))


def run_legs(cfg: Cfg, make_buses: list, hook=None) -> dict:
  """The coordinator: start one worker per leg, wait until every leg holds its start pose, then write targets at
  cfg.policy_hz for cfg.seconds while watching the legs; then stop everyone (DONE) and collect each leg's result.
  hook(t, procs, sh): called every policy step (tests: kill a leg, stall the policy)."""
  import multiprocessing as mp
  ctx = mp.get_context("fork")
  sh = ctx.RawArray("d", SIZE)
  out = ctx.Queue()
  me = os.getpid()
  procs = [ctx.Process(target=leg_main, args=(i, cfg, sh, make_buses[i], out, me), name=f"leg{i}")
           for i in range(len(cfg.legs))]
  for p in procs:
    p.start()
  affinity = os.sched_getaffinity(0) if hasattr(os, "sched_getaffinity") else None
  core = _pin(cfg.coord_core)
  t_start = time.monotonic()
  n_legs = len(cfg.legs)
  report = {"coord_core": core, "events": []}

  def watch(now) -> None:
    for i, p in enumerate(procs):
      if not p.is_alive() and sh[_leg(i, STATE)] != FINISHED:
        set_stop(sh, LEG_DIED + i)
        report["events"].append((round(now - t_start, 3), f"leg {i}'s program died (exit {p.exitcode})"))
      elif sh[_leg(i, STATE)] == READY and now - sh[_leg(i, HB)] > HEARTBEAT_S:
        set_stop(sh, LEG_SILENT + i)
        report["events"].append((round(now - t_start, 3), f"leg {i} silent {1000 * (now - sh[_leg(i, HB)]):.0f} ms"))

  try:
    while not sh[STOP] and not all(sh[_leg(i, STATE)] == READY for i in range(n_legs)):  # every leg switched on
      if time.monotonic() - t_start > START_WAIT_S + 2.0:
        set_stop(sh, COORD_STOP)
        report["events"].append((round(time.monotonic() - t_start, 3), "the legs never all switched on"))
      watch(time.monotonic())
      time.sleep(0.005)
    t0 = time.monotonic()
    nxt = t0
    while not sh[STOP] and (t := time.monotonic() - t0) < cfg.seconds:
      write_targets(sh, time.monotonic(), cfg.traj(t))
      if hook is not None:
        hook(t, procs, sh)
      watch(time.monotonic())
      nxt += 1.0 / cfg.policy_hz
      time.sleep(max(0.0, nxt - time.monotonic()))
    set_stop(sh, DONE)
  except KeyboardInterrupt:
    set_stop(sh, COORD_STOP)
  finally:
    deadline = time.monotonic() + cfg.fade_s + 2.0
    legs: dict = {}
    while len(legs) < n_legs and time.monotonic() < deadline:
      try:
        r = out.get(timeout=0.05)
        legs[r["leg"]] = r
      except Exception:
        watch(time.monotonic())
        if all(not p.is_alive() for p in procs) and out.empty():
          break
    for p in procs:
      p.join(timeout=0.5)
      if p.is_alive():  # never seen in the sim; its motors' canTimeout is the backstop
        p.kill()
        p.join(timeout=0.5)
    if core is not None and affinity:
      os.sched_setaffinity(0, affinity)  # the caller gets its cores back
  report.update(stop=why(sh[STOP]), stop_code=int(sh[STOP]), stop_t=sh[STOP_T], t_start=t_start,
                legs=[legs.get(i) for i in range(n_legs)], saw=[sh[_leg(i, SAW)] for i in range(n_legs)],
                ok=int(sh[STOP]) == DONE and all((legs.get(i) or {}).get("ok") for i in range(n_legs)))
  return report


def sway(amps: list, period: float = 1.0, ramp: float = 0.5):
  """A test motion for the coordinator: every motor bends out and back (1 - cos), the legs half a stride apart,
  eased in over `ramp` s. amps[i][j]: leg i, motor j (rad)."""
  w = 2 * math.pi / period

  def traj(t):
    e = min(1.0, t / ramp) if ramp > 0 else 1.0
    de = (1.0 / ramp) if 0 < t < ramp else 0.0
    rows = []
    for i, leg_amps in enumerate(amps):
      ph = w * t + math.pi * i
      rows.append([(a * e * (1 - math.cos(ph)) / 2, a * (e * w * math.sin(ph) / 2 + de * (1 - math.cos(ph)) / 2), 0.0)
                   for a in leg_amps])
    return rows
  return traj
