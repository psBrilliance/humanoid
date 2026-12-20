#!/usr/bin/env python3
"""The battery's watchdog: a PZEM-017 DC meter on the battery lead (volts, amps, watts, watt-hours over Modbus RTU through
its USB-RS485 adapter) and a DS18B20 probe taped to the pack (the Pi's 1-wire bus), checked against the builder's rules
(2026-12-14):

  * the voltage must not sit more than 10 % under 24 V: under 21.6 V for longer than 0.5 s -> STOP (the short dips of a
    step are fine);
  * pack empty: the voltage averaged over 10 s under 23.1 V (3.3 V per cell, 7S) -> STOP; under 24.5 V -> "charge soon";
  * current: over 17 A for longer than 1 s -> STOP, before the pack's own 20 A BMS cuts the power mid-step;
  * pack temperature: no start above 45 C, STOP above 50 C;
  * the meter silent for 2 s -> STOP (the watchdog would be blind).
A STOP latches until the monitor restarts. What a STOP does is the motor tool's job: STOP is a brake (fade the held
torque, damped), then the motor power is cut.

On the bench power supply (--supply psu) only the dip, current, temperature and silence rules apply: a 24.0 V supply is
not a battery running down.

The monitor runs as its own process, so it takes no time from the motor loop's interpreter (run 208's lesson). It writes
the latest reading and the verdict to a small JSON file (default /dev/shm/robot_battery.json, replaced whole about 10
times a second) and every reading to a CSV. The motor tools read the file (read_state).

Meter (Peacefair PZEM-017): 9600 baud, 8 data bits, no parity, 2 stop bits, Modbus RTU, address 1 (0xF8 reaches the only
meter on the line whatever its address). Input registers from 0x0000 (function 0x04): volts x0.01, amps x0.01, watts
x0.1 (32 bit, low word first), watt-hours (32 bit, low word first), high-voltage alarm, low-voltage alarm (0xFFFF =
alarm). Holding registers (0x03, written one at a time with 0x06): 0x0000 high-voltage alarm x0.01 V, 0x0001
low-voltage alarm x0.01 V, 0x0002 address, 0x0003 shunt (0 = 100 A, 1 = 50 A, 2 = 200 A, 3 = 300 A). Function 0x42
zeroes the energy count. Above 7 V the meter runs off the lead it measures: wire only A and B (and GND) from the
USB-RS485 adapter, never its 5 V.

Usage (on the Pi):
  python3 battery.py status  [--port /dev/ttyUSB0]                       one reading + the meter's settings
  python3 battery.py setup   [--port ...] [--shunt 50] [--low-alarm 21.6]  write the settings, read them back
  python3 battery.py rate    [--port ...] [--seconds 10]                 how often the meter's numbers really change
  python3 battery.py monitor [--port ...] [--supply psu|battery] [--out FILE] [--csv FILE] [--seconds N]
  python3 battery.py temp                                               the 1-wire probe(s)
Every command ends with one line `RESULT {json}` for the robot-lab app.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import select
import signal
import sys
import termios
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass

PORT = "/dev/ttyUSB0"
OUT = "/dev/shm/robot_battery.json"
ADDR = 0x01
SHUNTS = {100: 0, 50: 1, 200: 2, 300: 3}  # amps -> the meter's register value
W1 = "/sys/bus/w1/devices"


def emit(obj: dict) -> None:
  print("RESULT " + json.dumps(obj), flush=True)


# --- the serial line (stdlib termios: no pyserial needed, and a pseudo-terminal stands in for it in the tests) -------
class Port:
  """A raw serial port: 9600 baud, 8 data bits, no parity, 2 stop bits."""

  def __init__(self, path: str, baud: int = 9600):
    self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(self.fd)
    speed = getattr(termios, f"B{baud}")
    attrs[0] = 0  # iflag: no translation, no flow control
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CSTOPB | termios.CREAD | termios.CLOCAL  # 8N2
    attrs[3] = 0  # lflag: raw
    attrs[4] = attrs[5] = speed
    attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
    termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
    termios.tcflush(self.fd, termios.TCIOFLUSH)

  def write(self, data: bytes) -> None:
    os.write(self.fd, data)

  def read(self, n: int, timeout: float) -> bytes:
    """Up to n bytes, waiting at most `timeout` s for the first of them."""
    r, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
    if not r:
      return b""
    try:
      return os.read(self.fd, n)
    except BlockingIOError:
      return b""

  def reset_input_buffer(self) -> None:
    termios.tcflush(self.fd, termios.TCIFLUSH)

  def close(self) -> None:
    os.close(self.fd)


# --- Modbus RTU ---------------------------------------------------------------------------------------------------
def crc16(data: bytes) -> int:
  """Modbus CRC-16 (polynomial 0xA001, start 0xFFFF); sent low byte first."""
  crc = 0xFFFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
  return crc


def with_crc(body: bytes) -> bytes:
  c = crc16(body)
  return body + bytes([c & 0xFF, c >> 8])


class MeterError(Exception):
  pass


class Pzem017:
  """The meter on a Port (or anything with write / read(n, timeout) / reset_input_buffer)."""

  def __init__(self, port, addr: int = ADDR, timeout: float = 0.25):
    self.port, self.addr, self.timeout = port, addr, timeout

  def _xfer(self, body: bytes) -> bytes:
    """Send one request, return the reply without its CRC (address and function code included)."""
    self.port.reset_input_buffer()
    self.port.write(with_crc(body))
    buf, need, deadline = b"", 3, time.monotonic() + self.timeout
    while len(buf) < need:
      left = deadline - time.monotonic()
      if left <= 0:
        raise MeterError(f"no reply ({len(buf)} of {need} bytes)" if buf else "no reply")
      buf += self.port.read(need - len(buf), left)
      if len(buf) >= 2:
        func = buf[1]
        if func & 0x80:
          need = 5  # error reply: address, function | 0x80, code, CRC
        elif func in (0x03, 0x04) and len(buf) >= 3:
          need = 3 + buf[2] + 2
        elif func == 0x06:
          need = 8
        elif func == 0x42:
          need = 4
    reply = buf[:need]
    if crc16(reply[:-2]) != reply[-2] | reply[-1] << 8:
      raise MeterError("bad CRC")
    if self.addr != 0xF8 and reply[0] != self.addr:
      raise MeterError(f"reply from address {reply[0]}, asked {self.addr}")
    if reply[1] & 0x80:
      raise MeterError(f"the meter refused function 0x{body[1]:02X} (error code {reply[2]})")
    if reply[1] != body[1]:
      raise MeterError(f"reply to function 0x{reply[1]:02X}, asked 0x{body[1]:02X}")
    return reply[:-2]

  def _regs(self, func: int, start: int, count: int) -> list[int]:
    r = self._xfer(bytes([self.addr, func, start >> 8, start & 0xFF, count >> 8, count & 0xFF]))
    if r[2] != 2 * count:
      raise MeterError(f"{r[2]} data bytes, expected {2 * count}")
    return [r[3 + 2 * i] << 8 | r[4 + 2 * i] for i in range(count)]

  def read(self) -> dict:
    """volts, amps, watts, wh, and the two alarm flags."""
    v = self._regs(0x04, 0x0000, 8)
    return {"volts": v[0] / 100, "amps": v[1] / 100, "watts": (v[2] | v[3] << 16) / 10, "wh": v[4] | v[5] << 16,
            "high_alarm": v[6] == 0xFFFF, "low_alarm": v[7] == 0xFFFF}

  def settings(self) -> dict:
    v = self._regs(0x03, 0x0000, 4)
    shunt = {code: amps for amps, code in SHUNTS.items()}.get(v[3])
    return {"high_alarm_v": v[0] / 100, "low_alarm_v": v[1] / 100, "address": v[2], "shunt_a": shunt}

  def write(self, reg: int, value: int) -> None:
    body = bytes([self.addr, 0x06, reg >> 8, reg & 0xFF, value >> 8, value & 0xFF])
    if self._xfer(body) != body:
      raise MeterError(f"register 0x{reg:04X}: the echo doesn't match")

  def set_shunt(self, amps: int) -> None:
    if amps not in SHUNTS:
      raise ValueError(f"shunt {amps} A: the meter knows {sorted(SHUNTS)}")
    self.write(0x0003, SHUNTS[amps])

  def set_low_alarm(self, volts: float) -> None:
    self.write(0x0001, round(volts * 100))

  def reset_energy(self) -> None:
    self._xfer(bytes([self.addr, 0x42]))


# --- the 1-wire temperature probe ---------------------------------------------------------------------------------
def probes(root: str = W1) -> list[str]:
  """Every DS18B20 the Pi sees (family 28)."""
  return sorted(glob.glob(os.path.join(root, "28-*")))


def read_probe(path: str) -> float | None:
  """Degrees C, or None if the probe didn't answer (or failed its CRC)."""
  try:
    t = os.path.join(path, "temperature")
    if os.path.exists(t):
      with open(t) as f:
        return int(f.read().strip()) / 1000
    with open(os.path.join(path, "w1_slave")) as f:
      lines = f.read().splitlines()
    if len(lines) < 2 or not lines[0].strip().endswith("YES") or "t=" not in lines[1]:
      return None
    return int(lines[1].split("t=")[1]) / 1000
  except (OSError, ValueError):
    return None


def pack_temp(root: str = W1) -> float | None:
  """The hottest probe (the pack's hot spot), or None if none answered."""
  temps = [c for c in (read_probe(p) for p in probes(root)) if c is not None and c != 85.0]  # 85.0 = power-on value
  return max(temps) if temps else None


# --- the rules ----------------------------------------------------------------------------------------------------
@dataclass
class Rules:
  supply: str = "battery"  # "battery" or "psu" (the bench power supply: no running-down rules)
  dip_v: float = 21.6  # 24 V - 10 % (the builder, 2026-12-14)
  dip_s: float = 0.5
  empty_v: float = 23.1  # 7 x 3.3 V, averaged
  warn_v: float = 24.5  # 7 x 3.5 V, averaged: "charge soon"
  avg_s: float = 10.0
  max_a: float = 17.0  # under the pack's 20 A BMS
  max_a_s: float = 1.0
  start_max_c: float = 45.0
  stop_c: float = 50.0
  silent_s: float = 2.0


class Watchdog:
  """Feed it readings (meter, temp) and the time (tick); read .state ("ok" / "warn" / "stop") and .reason."""

  def __init__(self, rules: Rules | None = None, t0: float = 0.0):
    self.rules = rules or Rules()
    self.state, self.reason = "ok", ""
    self.t0, self.last_meter = t0, None
    self.low_since = self.high_since = None
    self.hist: deque = deque()
    self.temp_c = None

  def _set(self, state: str, reason: str) -> None:
    rank = {"ok": 0, "warn": 1, "stop": 2}
    if rank[state] > rank[self.state]:
      self.state, self.reason = state, reason

  def meter(self, t: float, volts: float, amps: float) -> None:
    r = self.rules
    self.last_meter = t
    if volts < r.dip_v:
      self.low_since = t if self.low_since is None else self.low_since
      if t - self.low_since >= r.dip_s:
        self._set("stop", f"voltage under {r.dip_v:.1f} V for {t - self.low_since:.1f} s ({volts:.2f} V)")
    else:
      self.low_since = None
    if amps > r.max_a:
      self.high_since = t if self.high_since is None else self.high_since
      if t - self.high_since >= r.max_a_s:
        self._set("stop", f"current over {r.max_a:.0f} A for {t - self.high_since:.1f} s ({amps:.1f} A)")
    else:
      self.high_since = None
    self.hist.append((t, volts))
    while self.hist and t - self.hist[0][0] > r.avg_s:
      self.hist.popleft()
    if r.supply == "battery" and t - self.hist[0][0] >= 0.8 * r.avg_s:
      avg = self.average()
      if avg < r.empty_v:
        self._set("stop", f"battery empty ({avg:.2f} V averaged over {r.avg_s:.0f} s, under {r.empty_v:.1f})")
      elif avg < r.warn_v:
        self._set("warn", f"charge soon ({avg:.2f} V averaged)")

  def average(self) -> float | None:
    return sum(v for _, v in self.hist) / len(self.hist) if self.hist else None

  def temp(self, t: float, c: float | None) -> None:
    self.temp_c = c
    if c is not None and c > self.rules.stop_c:
      self._set("stop", f"pack at {c:.1f} C (over {self.rules.stop_c:.0f})")

  def tick(self, t: float) -> None:
    since = self.last_meter if self.last_meter is not None else self.t0
    if t - since > self.rules.silent_s:
      self._set("stop", f"battery meter silent for {t - since:.1f} s")

  def can_start(self) -> tuple[bool, str]:
    if self.state == "stop":
      return False, self.reason
    if self.temp_c is not None and self.temp_c > self.rules.start_max_c:
      return False, f"pack at {self.temp_c:.1f} C: let it cool under {self.rules.start_max_c:.0f} C"
    return True, ""


# --- the monitor --------------------------------------------------------------------------------------------------
def write_json(path: str, obj: dict) -> None:
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    json.dump(obj, f)
  os.replace(tmp, path)


def read_state(path: str = OUT, max_age: float = 1.0, clock=time.monotonic) -> dict:
  """For the motor tools: the monitor's latest verdict. A missing, unreadable or old file is a STOP (blind)."""
  try:
    with open(path) as f:
      d = json.load(f)
  except (OSError, ValueError):
    return {"state": "stop", "reason": "battery monitor not running"}
  age = clock() - d.get("mono", -1e9)
  if age > max_age:
    return dict(d, state="stop", reason=f"battery monitor silent for {age:.1f} s")
  return d


class _Temps(threading.Thread):
  """Reads the probe every few seconds in the background: one read takes ~0.75 s (the probe's conversion)."""

  def __init__(self, reader, every: float = 2.0):
    super().__init__(daemon=True)
    self.reader, self.every, self.c, self.stop = reader, every, None, threading.Event()

  def run(self) -> None:
    while not self.stop.is_set():
      self.c = self.reader()
      self.stop.wait(self.every)


def monitor(meter: Pzem017, rules: Rules, out: str = OUT, csv_path: str | None = None, seconds: float | None = None,
            hz: float = 10.0, temp_reader=pack_temp, clock=time.monotonic, stop_event: threading.Event | None = None) -> dict:
  """Poll the meter, apply the rules, publish the verdict; returns the summary."""
  stop_event = stop_event or threading.Event()
  t0 = clock()
  wd = Watchdog(rules, t0=t0)
  temps = _Temps(temp_reader) if temp_reader else None
  if temps:
    temps.start()
  csv = open(csv_path, "w") if csv_path else None
  if csv:
    csv.write("wall,t,volts,amps,watts,wh,temp_c,state,reason\n")
  n = errors = changes = 0
  first = last = prev = None
  v_min = v_max = a_max = None
  r = {}
  try:
    while not stop_event.is_set() and (seconds is None or clock() - t0 < seconds):
      tick = clock()
      try:
        r = meter.read()
        t = clock()
        wd.meter(t, r["volts"], r["amps"])
        n += 1
        first = first or r
        last = r
        key = (r["volts"], r["amps"], r["watts"])
        changes += prev is not None and key != prev
        prev = key
        v_min = r["volts"] if v_min is None else min(v_min, r["volts"])
        v_max = r["volts"] if v_max is None else max(v_max, r["volts"])
        a_max = r["amps"] if a_max is None else max(a_max, r["amps"])
      except (MeterError, OSError) as e:
        errors += 1
        r = {"error": str(e)}
      t = clock()
      if temps:
        wd.temp(t, temps.c)
      wd.tick(t)
      ok, why = wd.can_start()
      state = {"mono": t, "wall": time.time(), "state": wd.state, "reason": wd.reason, "can_start": ok,
               "start_reason": why, "supply": rules.supply, "temp_c": wd.temp_c, "avg_v": wd.average(),
               "samples": n, "errors": errors, **{k: r.get(k) for k in ("volts", "amps", "watts", "wh", "error")}}
      write_json(out, state)
      if csv:
        csv.write(f"{state['wall']:.3f},{t - t0:.3f},{r.get('volts', '')},{r.get('amps', '')},{r.get('watts', '')},"
                  f"{r.get('wh', '')},{'' if wd.temp_c is None else wd.temp_c},{wd.state},\"{wd.reason}\"\n")
      stop_event.wait(max(0.0, 1.0 / hz - (clock() - tick)))
  finally:
    if temps:
      temps.stop.set()
    if csv:
      csv.close()
  dur = clock() - t0
  return {"cmd": "monitor", "ok": wd.state != "stop", "state": wd.state, "reason": wd.reason, "supply": rules.supply,
          "seconds": round(dur, 1), "samples": n, "errors": errors, "v_min": v_min, "v_max": v_max, "a_max": a_max,
          "wh_used": (last["wh"] - first["wh"]) if first and last else None, "temp_c": wd.temp_c,
          "changes_per_s": round(changes / dur, 2) if dur > 0 else None}


def measure_rate(meter: Pzem017, seconds: float = 10.0, clock=time.monotonic) -> dict:
  """Poll as fast as the line allows and time how often the numbers change: the meter's own update rate."""
  t0, polls, prev, stamps, errors = clock(), 0, None, [], 0
  while clock() - t0 < seconds:
    try:
      r = meter.read()
    except (MeterError, OSError):
      errors += 1
      continue
    polls += 1
    key = (r["volts"], r["amps"], r["watts"])
    if prev is not None and key != prev:
      stamps.append(clock())
    prev = key
  dur = clock() - t0
  gaps = sorted(b - a for a, b in zip(stamps, stamps[1:]))
  return {"cmd": "rate", "ok": bool(stamps), "polls": polls, "polls_per_s": round(polls / dur, 1) if dur else None,
          "changes": len(stamps), "errors": errors,
          "update_every_s": round(gaps[len(gaps) // 2], 3) if gaps else None,
          "note": "" if stamps else "the numbers never changed: put a load on (run the leg), else the rate can't be told"}


# --- command line -------------------------------------------------------------------------------------------------
def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--port", default=PORT, help=f"the USB-RS485 adapter (default {PORT})")
  ap.add_argument("--addr", type=lambda s: int(s, 0), default=ADDR, help="the meter's Modbus address (0xF8: any)")
  sub = ap.add_subparsers(dest="cmd", required=True)
  sub.add_parser("status")
  s = sub.add_parser("setup")
  s.add_argument("--shunt", type=int, default=50, help="the shunt's rating in A (50, 100, 200, 300)")
  s.add_argument("--low-alarm", type=float, default=21.6, help="the meter's own low-voltage alarm, V")
  s.add_argument("--reset-energy", action="store_true", help="also zero the watt-hour count")
  s = sub.add_parser("rate")
  s.add_argument("--seconds", type=float, default=10.0)
  s = sub.add_parser("monitor")
  s.add_argument("--supply", choices=("battery", "psu"), default="battery")
  s.add_argument("--out", default=OUT)
  s.add_argument("--csv", default=None)
  s.add_argument("--seconds", type=float, default=None, help="stop after this long (default: until killed)")
  s.add_argument("--hz", type=float, default=10.0)
  s.add_argument("--no-temp", action="store_true", help="no 1-wire probe")
  sub.add_parser("temp")
  args = ap.parse_args(argv)

  if args.cmd == "temp":
    found = {os.path.basename(p): read_probe(p) for p in probes()}
    for k, c in found.items():
      print(f"  {k}: {c} C")
    if not found:
      print(f"  no DS18B20 under {W1} (is the 1-wire overlay on? dtoverlay=w1-gpio in the boot config)")
    emit({"cmd": "temp", "ok": any(c is not None for c in found.values()), "probes": found})
    return 0 if found else 1

  try:
    port = Port(args.port)
  except OSError as e:
    emit({"cmd": args.cmd, "ok": False, "error": f"{args.port}: {e.strerror or e}"})
    return 1
  meter = Pzem017(port, args.addr)
  try:
    if args.cmd == "status":
      r, s = meter.read(), meter.settings()
      print(f"  {r['volts']:.2f} V  {r['amps']:.2f} A  {r['watts']:.1f} W  {r['wh']} Wh   shunt {s['shunt_a']} A, "
            f"low alarm {s['low_alarm_v']:.2f} V{' (ALARM)' if r['low_alarm'] else ''}, address {s['address']}")
      emit({"cmd": "status", "ok": True, **r, **s})
    elif args.cmd == "setup":
      meter.set_shunt(args.shunt)
      meter.set_low_alarm(args.low_alarm)
      if args.reset_energy:
        meter.reset_energy()
      s = meter.settings()
      ok = s["shunt_a"] == args.shunt and abs(s["low_alarm_v"] - args.low_alarm) < 0.01
      print(f"  shunt {s['shunt_a']} A, low alarm {s['low_alarm_v']:.2f} V, high alarm {s['high_alarm_v']:.2f} V")
      emit({"cmd": "setup", "ok": ok, **s})
      return 0 if ok else 1
    elif args.cmd == "rate":
      res = measure_rate(meter, args.seconds)
      print(f"  {res['polls']} polls ({res['polls_per_s']}/s), the numbers changed {res['changes']} times: "
            f"every {res['update_every_s']} s {res['note']}")
      emit(res)
    elif args.cmd == "monitor":
      stop = threading.Event()
      signal.signal(signal.SIGTERM, lambda *_: stop.set())
      signal.signal(signal.SIGINT, lambda *_: stop.set())
      res = monitor(meter, Rules(supply=args.supply), args.out, args.csv, args.seconds, args.hz,
                    None if args.no_temp else pack_temp, stop_event=stop)
      print(f"  {res['samples']} readings, {res['errors']} errors, {res['v_min']}..{res['v_max']} V, up to "
            f"{res['a_max']} A, {res['wh_used']} Wh; {res['state']} {res['reason']}")
      emit(res)
      return 0 if res["ok"] else 1
  except MeterError as e:
    emit({"cmd": args.cmd, "ok": False, "error": str(e)})
    return 1
  finally:
    port.close()
  return 0


if __name__ == "__main__":
  sys.exit(main())
