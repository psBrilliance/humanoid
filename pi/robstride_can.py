#!/usr/bin/env python3
"""RobStride motors over SocketCAN: a candleLight / gs_usb USB-CAN adapter (a CANable such as the Jhoinrch RH02),
which Linux shows as a network interface (can0). The same RS01 frames as robstride_at.py, without the serial AT
wrapper and without that adapter's one-command-at-a-time limit (~2.3 ms per reply, at most 3 waiting): frames go
straight onto the 1 Mbps bus and replies come back stamped with the kernel's arrival time.

A drop-in for robstride_at.Bus (2026-12-08):
  * `.ser.write()` takes the AT-encoded bytes the tools already build and unwraps them into CAN frames (`.ser.flush()`
    does nothing, `.ser.reset_input_buffer()` empties the socket);
  * `.recv(seconds)` yields (comm, extra, dev, data) like robstride_at.Bus.recv, and sets `.rx_t` to the arrival time
    of the frame it just gave (time.monotonic()'s clock);
  * `.send()` keeps the read-only tool's ALLOWED_TX;
  * `.min_rtt`: a command and its reply are each ~0.13 ms on the wire, so nothing can answer sooner than ~0.25 ms;
    with true arrival times the tool's stale-reply filter needs no more than that (the AT adapter needed 1.4 ms);
  * `.errors`: error frames counted by kind (no ack, bus off, ...), `.tx_lost`: frames the kernel had no room for.

The Pi brings every CAN adapter up by itself at boot and on replug (udev rule /etc/udev/rules.d/80-can.rules,
2026-12-09; tested by detaching and reattaching the driver). By hand, if ever needed (sudo; RobStride talks at 1 Mbps):
  sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
  sudo ip link set can0 txqueuelen 100
Termination: 120 ohm at both ends of each bus (the adapter's R120 switch is one end, the last motor's end the other).

Usage: robstride_at.py and robstride_move.py take `--can can0` to use it instead of the serial adapter.
"""

import errno
import select
import socket
import struct
import time

import robstride_at as at

IFACE = "can0"
FRAME = struct.Struct("=IB3x8s")  # struct can_frame: id (with flags), length, 3 pad, 8 data
EFF_FLAG, RTR_FLAG, ERR_FLAG, EFF_MASK = 0x80000000, 0x40000000, 0x20000000, 0x1FFFFFFF
SO_TIMESTAMP = 29  # Linux SO_TIMESTAMP(_OLD): each frame's arrival as a struct timeval in the ancillary data
TIMEVAL = struct.Struct("@ll")
MIN_RTT = 0.0002  # s (see above)
TX_WAIT = 0.005  # s: how long a frame waits for room in the kernel's queue before it counts as lost
ERRORS = {0x001: "tx timeout", 0x004: "controller (warning / passive / overflow)", 0x008: "protocol violation",
          0x010: "transceiver", 0x020: "no ack (nobody listening)", 0x040: "bus off", 0x080: "bus error",
          0x100: "restarted after bus off"}  # linux/can/error.h classes (lost arbitration is normal: not watched)
ERR_WATCH = sum(ERRORS)


class _Port:
  """What the tools write to, in robstride_at.Bus.ser's place: AT-encoded bytes in, CAN frames out."""

  def __init__(self, bus: "Bus"):
    self.bus, self.host = bus, b""

  def write(self, data: bytes) -> int:
    self.host += data
    frames, self.host = at.decode(self.host)
    for comm, extra, dev, payload in frames:
      self.bus.tx(comm, extra, dev, payload)
    return len(data)

  def flush(self) -> None:
    pass

  def reset_input_buffer(self) -> None:
    self.bus.drain()


class Bus:
  min_rtt = MIN_RTT

  def __init__(self, iface: str = IFACE, sock=None):
    """sock: a stand-in socket (the simulator's, which brings its own wait_readable(timeout)); else a raw CAN socket
    bound to iface. Either way it never blocks: reads wait in select, a full queue answers at once (ENOBUFS / EAGAIN)."""
    if sock is None:
      sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
      sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMP, 1)
      sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, ERR_WATCH)
      try:
        sock.bind((iface,))
      except OSError as e:
        sock.close()
        raise OSError(e.errno, f"{iface}: {e.strerror} (adapter plugged in? interface up? "
                               f"sudo ip link set {iface} up type can bitrate 1000000 restart-ms 100)") from e
    sock.setblocking(False)
    self.sock, self.iface = sock, iface
    self._wait = getattr(sock, "wait_readable", None) or (lambda t: bool(select.select([sock], [], [], t)[0]))
    self.ser = _Port(self)
    self.rx_t = None
    self.errors: dict = {}
    self.tx_lost = 0
    self.drain()

  # --- out ---
  def tx(self, comm: int, extra: int, dev: int, data: bytes = b"\x00" * 8) -> None:
    """One extended-id frame: id = (comm << 24) | (extra << 8) | dev. If the kernel's queue stays full for TX_WAIT
    (no motor acking, bus off) the frame is counted in tx_lost and dropped: the tool's own silence checks stop it."""
    raw = FRAME.pack(EFF_FLAG | ((comm & 0x1F) << 24) | ((extra & 0xFFFF) << 8) | (dev & 0xFF), len(data),
                     bytes(data).ljust(8, b"\x00"))
    give_up = None
    while True:
      try:
        self.sock.send(raw)
        return
      except OSError as e:
        if e.errno not in (errno.ENOBUFS, errno.EAGAIN):
          raise
        now = time.monotonic()
        give_up = give_up or now + TX_WAIT
        if now >= give_up:
          self.tx_lost += 1
          return
        time.sleep(0.0002)

  def send(self, comm: int, dev: int, data: bytes = b"\x00" * 8) -> None:
    """The read-only tool's send (robstride_at.Bus.send): only ALLOWED_TX."""
    if comm not in at.ALLOWED_TX:
      raise PermissionError(f"command type {comm} is not allowed by this read-only tool")
    self.tx(comm, at.HOST_ID, dev, data)

  # --- in ---
  def _read(self, timeout: float):
    """(can_id, data, arrival) of the next frame within timeout s, else None."""
    try:
      raw, anc, _flags, _addr = self.sock.recvmsg(FRAME.size, socket.CMSG_SPACE(TIMEVAL.size))
    except (BlockingIOError, InterruptedError):
      if timeout <= 0 or not self._wait(timeout):
        return None
      try:
        raw, anc, _flags, _addr = self.sock.recvmsg(FRAME.size, socket.CMSG_SPACE(TIMEVAL.size))
      except (BlockingIOError, InterruptedError):
        return None
    now = time.monotonic()
    t = now
    for level, kind, val in anc:
      if level == socket.SOL_SOCKET and kind == SO_TIMESTAMP and len(val) >= TIMEVAL.size:
        sec, usec = TIMEVAL.unpack(val[:TIMEVAL.size])
        t = min(now, sec + usec * 1e-6 - (time.time() - now))  # wall clock -> monotonic
    can_id, dlc, data = FRAME.unpack(raw[:FRAME.size])
    return can_id, data[:min(dlc, 8)], t

  def _error(self, can_id: int) -> None:
    for bit, name in ERRORS.items():
      if can_id & bit:
        self.errors[name] = self.errors.get(name, 0) + 1

  def recv(self, seconds: float):
    """Yield the RobStride frames that arrive in the next `seconds` (11-bit and remote frames skipped, error frames
    counted in .errors)."""
    deadline = time.monotonic() + seconds
    while (left := deadline - time.monotonic()) > 0:
      got = self._read(left)
      if got is None:
        continue
      can_id, data, t = got
      if can_id & ERR_FLAG:
        self._error(can_id)
        continue
      if not can_id & EFF_FLAG or can_id & RTR_FLAG:
        continue
      ext = can_id & EFF_MASK
      self.rx_t = t
      yield (ext >> 24) & 0x1F, (ext >> 8) & 0xFFFF, ext & 0xFF, data

  def drain(self) -> int:
    """Throw away whatever is waiting (error frames still counted). Returns how many frames."""
    n = 0
    while (got := self._read(0.0)) is not None:
      n += 1
      if got[0] & ERR_FLAG:
        self._error(got[0])
    return n

  def health(self) -> dict:
    """For RESULT: the interface and anything that went wrong on it."""
    return {"transport": f"socketcan {self.iface}", "can_errors": dict(self.errors), "can_tx_lost": self.tx_lost}
