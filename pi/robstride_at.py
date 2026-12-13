#!/usr/bin/env python3
"""RobStride actuator bench tool over the RobStride USB-CAN adapter (serial "AT" framing).

READ-ONLY BY DESIGN (first light): scan for motors, read status parameters,
sniff the bus, and DISABLE (the safe stop). `Bus.send` refuses every other
command type, so nothing here can enable the motor or command motion.

Adapter: CH340 USB-serial + GD32 MCU, 921600 baud. No handshake -- do NOT
send "AT+AT"; the official adapter is used as-is. The motor's CAN transceiver
runs off its 24-48 V rail: no motor power, no replies.

  AT frame : b"AT" + uint32_be((ext_id << 3) | 0x04) + dlc + data + b"\\r\\n"
  ext_id   : (comm_type << 24) | (extra << 8) | device_id   (29-bit extended id)

Protocol sources (2026-11-20): dawnmainak/Robstride_Control_Gui (protocol.py,
transport.py; frames checked against the vendor's motor_zero.py) and
ryo-0723/ros2_robstride_usb_can_bridge (9 + DLC byte packets, 921600 baud).

Usage (on the Pi):
  python3 robstride_at.py scan [--ids 1-127]
  python3 robstride_at.py status --id 1
  python3 robstride_at.py sniff --seconds 3
  python3 robstride_at.py disable --id 1 [--clear-faults]     (or --ids 1-12,127 for an all-stop)
Every command ends with one line `RESULT {json}` for the robot-lab app.
--can can0 (before the command): the same over a SocketCAN adapter (robstride_can.py) instead of the AT one.
"""

import argparse
import glob
import json
import math
import struct
import sys
import time

import serial

PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
BAUD = 921600
HOST_ID = 0xFD  # our address on the bus (vendor convention)
AT_HEAD, AT_TAIL, AT_FLAG = b"AT", b"\r\n", 0x04

# Communication types (bits 28-24 of the extended id).
GET_DEVICE_ID = 0
OPERATION_CONTROL = 1  # motion -- NOT allowed in this tool
OPERATION_STATUS = 2  # motor -> host feedback
ENABLE = 3  # NOT allowed in this tool
DISABLE = 4
SET_ZERO = 6  # NOT allowed in this tool
READ_PARAM = 17
WRITE_PARAM = 18  # NOT allowed in this tool
ALLOWED_TX = {GET_DEVICE_ID, DISABLE, READ_PARAM}

# Read-only status parameters: index -> (struct fmt, name, unit).
PARAMS = {
  0x701C: ("f", "VBUS", "V"),
  0x7005: ("b", "run_mode", "(0 MIT/op, 1 position, 2 speed, 3 current)"),
  0x7019: ("f", "mechPos", "rad"),
  0x701B: ("f", "mechVel", "rad/s"),
  0x701A: ("f", "iqf", "A"),
  0x700B: ("f", "limit_torque", "N*m"),
  0x7017: ("f", "limit_spd", "rad/s"),
  0x7018: ("f", "limit_cur", "A"),
  0x7028: ("L", "canTimeout", "(0 = off)"),
  0x7029: ("B", "zero_sta", ""),
}

# RobStride 01 feedback scaling (uint16 big-endian mapped onto signed ranges).
RS01_POS, RS01_VEL, RS01_TORQUE = 4 * math.pi, 44.0, 17.0
FAULT_BITS = {  # bits of the extra field in a type-2 frame (ext_id bits 16-21)
  8: "undervoltage",
  9: "overcurrent",
  10: "over-temperature",
  11: "magnetic-encoder fault",
  12: "hall-encoder fault",
  13: "not calibrated",
}
MODES = {0: "reset", 1: "calibration", 2: "running"}


def encode(comm: int, extra: int, dev: int, data: bytes = b"\x00" * 8) -> bytes:
  ext = ((comm & 0x1F) << 24) | ((extra & 0xFFFF) << 8) | (dev & 0xFF)
  return AT_HEAD + struct.pack(">I", (ext << 3) | AT_FLAG) + bytes([len(data)]) + data + AT_TAIL


def decode(buf: bytes) -> tuple[list[tuple[int, int, int, bytes]], bytes]:
  """Pull complete frames out of buf. Returns (frames, leftover bytes)."""
  frames = []
  while True:
    i = buf.find(AT_HEAD)
    if i < 0:
      return frames, buf[-1:] if buf.endswith(b"A") else b""
    if len(buf) < i + 7:
      return frames, buf[i:]
    dlc = buf[i + 6]
    end = i + 7 + dlc + 2
    if dlc > 8:  # not a real header ("AT" inside data or line noise)
      buf = buf[i + 2 :]
      continue
    if len(buf) < end:
      return frames, buf[i:]
    if buf[end - 2 : end] != AT_TAIL:
      buf = buf[i + 2 :]
      continue
    ext = struct.unpack(">I", buf[i + 2 : i + 6])[0] >> 3
    frames.append(((ext >> 24) & 0x1F, (ext >> 8) & 0xFFFF, ext & 0xFF, bytes(buf[i + 7 : i + 7 + dlc])))
    buf = buf[end:]


def u16_to(x: int, span: float) -> float:
  return x / 65535.0 * 2 * span - span


def emit(obj: dict) -> None:
  print("RESULT " + json.dumps(obj), flush=True)


def feedback(frame) -> dict | None:
  """Decode a type-2 feedback frame (sent in reply to e.g. DISABLE)."""
  comm, extra, _dev, data = frame
  if comm != OPERATION_STATUS or len(data) != 8:
    return None
  p, v, t, temp = struct.unpack(">HHHH", data)
  return {"id": extra & 0xFF, "pos": round(u16_to(p, RS01_POS), 4), "vel": round(u16_to(v, RS01_VEL), 3),
          "torque": round(u16_to(t, RS01_TORQUE), 3), "temp": round(temp * 0.1, 1),
          "mode": MODES.get((extra >> 14) & 0x3, "?"), "faults": [n for b, n in FAULT_BITS.items() if extra & (1 << b)]}


def describe(frame: tuple[int, int, int, bytes]) -> str:
  comm, extra, dev, data = frame
  head = f"type {comm:2d}  extra 0x{extra:04X}  dev 0x{dev:02X}  data {data.hex(' ')}"
  if comm == OPERATION_STATUS and len(data) == 8:
    p, v, t, temp = struct.unpack(">HHHH", data)
    faults = [n for b, n in FAULT_BITS.items() if extra & (1 << b)]
    mode = MODES.get((extra >> 14) & 0x3, "?")
    return (
      f"{head}\n    motor {extra & 0xFF}: pos {u16_to(p, RS01_POS):+.3f} rad  vel {u16_to(v, RS01_VEL):+.2f} rad/s"
      f"  torque {u16_to(t, RS01_TORQUE):+.2f} N*m  temp {temp * 0.1:.1f} C  mode {mode}"
      f"  faults {', '.join(faults) or 'none'}"
    )
  return head


class Bus:
  def __init__(self, port: str, baud: int = BAUD):
    self.ser = serial.Serial(port, baud, timeout=0.005)
    time.sleep(0.2)
    self.ser.reset_input_buffer()
    self.rx = b""

  def send(self, comm: int, dev: int, data: bytes = b"\x00" * 8) -> None:
    if comm not in ALLOWED_TX:
      raise PermissionError(f"command type {comm} is not allowed by this read-only tool")
    self.ser.write(encode(comm, HOST_ID, dev, data))
    self.ser.flush()

  def recv(self, seconds: float):
    """Yield frames received during the next `seconds`."""
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
      chunk = self.ser.read(self.ser.in_waiting or 1)
      if chunk:
        self.rx += chunk
        frames, self.rx = decode(self.rx)
        yield from frames


def parse_ids(spec: str) -> list[int]:
  out = []
  for part in spec.split(","):
    a, _, b = part.partition("-")
    out += list(range(int(a), int(b or a) + 1))
  return out


def cmd_scan(bus: Bus, args) -> int:
  found = {}
  for dev in parse_ids(args.ids):
    bus.send(GET_DEVICE_ID, dev)
    for f in bus.recv(0.03):
      found.setdefault(dev, []).append(f)
  if not found:
    print("No replies. Check: motor powered (24 V), CAN_H/CAN_L not swapped, termination on, adapter in AT mode.")
    emit({"cmd": "scan", "ok": False, "motors": []})
    return 1
  motors = []
  for dev, frames in found.items():
    for f in frames:
      comm, extra, fdev, data = f
      uid = data.hex() if comm == GET_DEVICE_ID else ""
      print(f"ping id {dev:3d} -> reply {describe(f)}" + (f"\n    MCU unique id {uid}" if uid else ""))
      if uid and (extra & 0xFF) == dev:
        motors.append({"id": dev, "uid": uid})
  emit({"cmd": "scan", "ok": True, "motors": motors})
  return 0


def cmd_status(bus: Bus, args) -> int:
  print(f"motor {args.id} status (read-only parameter reads)")
  missing, values = 0, {}
  for idx, (fmt, name, unit) in PARAMS.items():
    bus.send(READ_PARAM, args.id, struct.pack("<HHL", idx, 0, 0))
    val = None
    for comm, _extra, _dev, data in bus.recv(0.08):
      if comm == READ_PARAM and len(data) >= 4 + struct.calcsize("<" + fmt) and struct.unpack("<H", data[:2])[0] == idx:
        val = struct.unpack("<" + fmt, data[4 : 4 + struct.calcsize("<" + fmt)])[0]
        break
    if val is None:
      missing += 1
      print(f"  {name:13s} 0x{idx:04X}  (no reply)")
    else:
      shown = f"{val:.4f}" if isinstance(val, float) else str(val)
      print(f"  {name:13s} 0x{idx:04X}  {shown} {unit}")
      values[name] = round(val, 5) if isinstance(val, float) else val
  fb = None
  if args.feedback:  # one DISABLE (the safe stop) makes the motor answer with temp/mode/faults
    bus.send(DISABLE, args.id)
    for f in bus.recv(0.08):
      fb = feedback(f) or fb
    print(f"  feedback      {fb}")
  ok = missing < len(PARAMS)
  emit({"cmd": "status", "ok": ok, "id": args.id, "params": values, "feedback": fb})
  return 0 if ok else 1


def cmd_sniff(bus: Bus, args) -> int:
  n = 0
  for f in bus.recv(args.seconds):
    n += 1
    print(describe(f))
  print(f"{n} frame(s) in {args.seconds} s")
  return 0


def cmd_disable(bus: Bus, args) -> int:
  data = bytes([1 if args.clear_faults else 0]) + b"\x00" * 7
  ids = parse_ids(args.ids) if args.ids else [args.id]
  answered = []
  for dev in ids:
    bus.send(DISABLE, dev, data)
    for f in bus.recv(0.02 if len(ids) > 1 else 0.1):
      print(describe(f))
      fb = feedback(f)
      if fb:
        answered.append(fb)
  print(f"disable sent to {len(ids)} id(s)" + (" (clear faults)" if args.clear_faults else "") + f"; {len(answered)} motor(s) answered")
  emit({"cmd": "disable", "ok": True, "ids": ids, "answered": answered})
  return 0


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--port", default=None, help=f"serial port (default {PORT}, else /dev/ttyUSB*)")
  ap.add_argument("--can", default=None, metavar="IFACE", help="a SocketCAN interface (can0: candleLight / gs_usb "
                  "adapter, robstride_can.py) instead of the serial AT adapter")
  sub = ap.add_subparsers(dest="cmd", required=True)
  s = sub.add_parser("scan")
  s.add_argument("--ids", default="1-127")
  s = sub.add_parser("status")
  s.add_argument("--id", type=int, default=1)
  s.add_argument("--feedback", action="store_true", help="also send one DISABLE to read temp/mode/faults")
  s = sub.add_parser("sniff")
  s.add_argument("--seconds", type=float, default=3.0)
  s = sub.add_parser("disable")
  s.add_argument("--id", type=int, default=1)
  s.add_argument("--ids", default=None, help="several ids, e.g. 1-12,127 (overrides --id)")
  s.add_argument("--clear-faults", action="store_true")
  args = ap.parse_args()

  if args.can:
    import robstride_can
    try:
      bus = robstride_can.Bus(args.can)
    except OSError as e:
      print(f"CAN interface: {e.strerror or e}")
      emit({"cmd": args.cmd, "ok": False, "error": f"CAN interface: {e.strerror or e}"})
      return 2
  else:
    port = args.port or (PORT if glob.glob(PORT) else (sorted(glob.glob("/dev/ttyUSB*")) or [None])[0])
    if port is None:
      print("No USB-CAN adapter found (no /dev/ttyUSB*).")
      return 2
    bus = Bus(port)
  return {"scan": cmd_scan, "status": cmd_status, "sniff": cmd_sniff, "disable": cmd_disable}[args.cmd](bus, args)


if __name__ == "__main__":
  sys.exit(main())
