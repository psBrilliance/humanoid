"""The serial link to the rover's Arduino: frames, checksums, telemetry, events (protocol: rover/PROTOCOL.md).

Standard library only: the port is opened with termios (Linux), so the same code talks to a real board
(/dev/ttyACM0) and to the simulated firmware on a pseudo-terminal in the tests. Nothing here keeps the wheels turning
on its own: whatever commands motion must keep commanding it (silence = stop, at every layer).
"""

from __future__ import annotations

import os
import select
import termios
import threading
import time
import tty
from collections import deque
from dataclasses import dataclass


def checksum(payload: str) -> int:
  c = 0
  for ch in payload.encode("ascii"):
    c ^= ch
  return c


def frame(payload: str) -> bytes:
  return f"{payload}*{checksum(payload):02X}\n".encode("ascii")


def parse(line: str) -> list[str] | None:
  """A received line -> its fields, or None if the checksum is missing or wrong."""
  line = line.strip()
  star = line.rfind("*")
  if star < 0 or len(line) - star != 3:
    return None
  payload, cs = line[:star], line[star + 1:]
  try:
    if int(cs, 16) != checksum(payload):
      return None
  except ValueError:
    return None
  return payload.split()


class PosixSerial:
  """A raw serial port (or pseudo-terminal) opened with termios. Opening a real Uno/Mega resets it (DTR)."""

  def __init__(self, path: str, baud: int = 115200):
    self.path = path
    self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
      tty.setraw(self.fd)
      attrs = termios.tcgetattr(self.fd)
      speed = getattr(termios, f"B{baud}")
      attrs[2] |= termios.CLOCAL | termios.CREAD
      attrs[4] = attrs[5] = speed
      attrs[6][termios.VMIN] = 0
      attrs[6][termios.VTIME] = 0
      termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
    except Exception:
      os.close(self.fd)
      raise

  def read(self, timeout: float) -> bytes:
    r, _, _ = select.select([self.fd], [], [], timeout)
    if not r:
      return b""
    try:
      return os.read(self.fd, 4096)
    except BlockingIOError:
      return b""

  def write(self, data: bytes):
    view = memoryview(data)
    while view:
      try:
        n = os.write(self.fd, view)
        view = view[n:]
      except BlockingIOError:
        select.select([], [self.fd], [], 0.05)

  def close(self):
    if self.fd >= 0:
      os.close(self.fd)
      self.fd = -1


@dataclass(frozen=True)
class Telemetry:
  ms: int  # the board's clock
  ticks_l: int
  ticks_r: int
  tps_l: int
  tps_r: int
  pwm_l: int
  pwm_r: int
  rx: float  # when it arrived (time.monotonic())


@dataclass(frozen=True)
class Banner:
  fw: str
  board: str
  driver: str
  reason: str  # boot | ping
  rx: float


@dataclass(frozen=True)
class Event:
  code: str  # WATCHDOG, CLAMP, FAULT, ESTOP, BADCMD, BADSUM (rover/PROTOCOL.md)
  detail: str
  rx: float


class RoverLink:
  def __init__(self, transport, on_telemetry=None, on_boot=None, on_event=None):
    self.t = transport
    self.on_telemetry, self.on_boot, self.on_event = on_telemetry, on_boot, on_event
    self.telemetry: Telemetry | None = None
    self.banner: Banner | None = None
    self.boots = 0  # how many boot banners were seen (each one = the board reset; its counters restarted)
    self.events: deque[Event] = deque(maxlen=500)
    self.status: dict | None = None
    self.other: dict[str, list[str]] = {}  # last line of any other kind, by its first field (the simulator's X)
    self.bad_lines = 0
    self.lines_in = 0
    self.last_tx = 0.0
    self._cv = threading.Condition()
    self._stop = threading.Event()
    self._wlock = threading.Lock()
    self._buf = b""
    self._reader = threading.Thread(target=self._read_loop, name="rover-link", daemon=True)
    self._reader.start()

  @classmethod
  def open(cls, path: str, baud: int = 115200, **kw) -> "RoverLink":
    return cls(PosixSerial(path, baud), **kw)

  # ---- sending
  def send(self, payload: str):
    with self._wlock:
      self.t.write(frame(payload))
      self.last_tx = time.monotonic()

  def set_wheels(self, left_tps: float, right_tps: float):
    self.send(f"V {int(round(left_tps))} {int(round(right_tps))}")

  def set_pwm(self, left: int, right: int):
    self.send(f"M {int(left)} {int(right)}")

  def stop(self):
    self.send("S")

  def clear_fault(self):
    self.send("C")

  def set_gains(self, kp: float, ki: float, kff: float):
    self.send(f"K {kp:.4f} {ki:.4f} {kff:.4f}")

  # ---- waiting
  def wait_ready(self, timeout: float = 5.0, ping_after: float = 2.0) -> Banner:
    """Wait for the board's banner. A real Uno/Mega resets when the port opens and prints R ... boot after its
    bootloader (~1.5 s); a board that didn't reset is pinged."""
    t0 = time.monotonic()
    pinged = 0.0
    with self._cv:
      while True:
        if self.banner is not None:
          return self.banner
        now = time.monotonic()
        if now - t0 > timeout:
          raise TimeoutError("no banner from the rover's board (wrong port? firmware not loaded? baud?)")
        if now - t0 >= ping_after and now - pinged > 0.5:
          pinged = now
          self._cv.release()
          try:
            self.send("P")
          finally:
            self._cv.acquire()
        self._cv.wait(0.05)

  def wait_for(self, predicate, timeout: float):
    """Wait until predicate(self) is true; returns its value (or raises TimeoutError)."""
    end = time.monotonic() + timeout
    with self._cv:
      while True:
        v = predicate(self)
        if v:
          return v
        left = end - time.monotonic()
        if left <= 0:
          raise TimeoutError("rover link: timed out waiting")
        self._cv.wait(min(left, 0.05))

  def query(self, timeout: float = 1.0) -> dict:
    with self._cv:
      self.status = None
    self.send("Q")
    return self.wait_for(lambda s: s.status, timeout)

  def ping(self, timeout: float = 1.0) -> Banner:
    t0 = time.monotonic()
    self.send("P")
    return self.wait_for(lambda s: s.banner if s.banner and s.banner.rx >= t0 else None, timeout)

  def events_since(self, t: float, code: str | None = None) -> list[Event]:
    return [e for e in list(self.events) if e.rx >= t and (code is None or e.code == code)]

  def close(self):
    try:
      self.stop()
    except OSError:
      pass
    self._stop.set()
    self._reader.join(timeout=1.0)
    self.t.close()

  # ---- receiving
  def _read_loop(self):
    while not self._stop.is_set():
      try:
        data = self.t.read(0.05)
      except OSError:
        if self._stop.is_set():
          return
        time.sleep(0.05)
        continue
      if not data:
        continue
      self._buf += data
      while b"\n" in self._buf:
        raw, self._buf = self._buf.split(b"\n", 1)
        self._handle(raw.decode("ascii", "replace"))
      if len(self._buf) > 512:  # garbage with no newline (a bootloader, the wrong baud): drop it
        self._buf = b""
        self.bad_lines += 1

  def _handle(self, line: str):
    if not line.strip():
      return
    fields = parse(line)
    now = time.monotonic()
    cb = None
    with self._cv:
      self.lines_in += 1
      if fields is None or not fields:
        self.bad_lines += 1
      else:
        kind, args = fields[0], fields[1:]
        try:
          if kind == "T" and len(args) == 7:
            self.telemetry = Telemetry(*(int(a) for a in args), rx=now)
            cb = (self.on_telemetry, self.telemetry)
          elif kind == "R" and len(args) >= 4:
            self.banner = Banner(args[0], args[1], args[2], args[3], now)
            if args[3] == "boot":
              self.boots += 1
              cb = (self.on_boot, self.banner)
          elif kind == "E" and args:
            ev = Event(args[0], " ".join(args[1:]), now)
            self.events.append(ev)
            cb = (self.on_event, ev)
          elif kind == "Q" and len(args) >= 9:
            v = [int(a) for a in args[:8]]
            self.status = {"max_tps": v[0], "max_accel_tps_s": v[1], "watchdog_ms": v[2], "kp": v[3] / 1000,
                           "ki": v[4] / 1000, "kff": v[5] / 1000, "stop_pressed": bool(v[6]), "watchdog_trips": v[7],
                           "fault": args[8]}
          else:
            self.other[kind] = args
        except ValueError:
          self.bad_lines += 1
      self._cv.notify_all()
    if cb and cb[0]:
      cb[0](cb[1])
