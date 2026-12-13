"""Load and check rover/robot.toml: the one file that describes the rover (see that file's header).

Standard library only (Python 3.11+ for tomllib: the Jetson has 3.12; on the PC the tests run under uv's 3.12).
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field

if sys.version_info < (3, 11):
  raise SystemExit("rover bridge needs Python 3.11+ (tomllib). On the PC: uv run --no-project --python 3.12 ...")
import tomllib

ROVER_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_PATH = os.path.join(ROVER_DIR, "robot.toml")
DRIVERS = ("pwm_dir", "in1_in2_en", "two_pwm")
BOARDS = ("mega", "uno")


@dataclass(frozen=True)
class Pose3:
  frame: str
  xyz: tuple[float, float, float]
  rpy: tuple[float, float, float]


@dataclass(frozen=True)
class Robot:
  # board
  board: str
  port: str
  baud: int
  # drive
  wheel_diameter_m: float
  track_width_m: float
  counts_per_rev: int
  left_sign: int
  right_sign: int
  max_speed_m_s: float
  max_turn_rad_s: float
  max_accel_m_s2: float
  max_turn_accel_rad_s2: float
  cmd_timeout_s: float
  firmware_max_wheel_m_s: float
  firmware_max_accel_m_s2: float
  # driver
  driver: str
  pwm_max: int
  deadband_pwm: int
  invert_left_encoder: bool
  invert_right_encoder: bool
  # control
  kp: float
  ki: float
  kff: float
  control_hz: int
  telemetry_hz: int
  watchdog_ms: int
  sensors: dict[str, Pose3] = field(default_factory=dict)
  measured: tuple[str, ...] = ()
  path: str = ""

  @property
  def m_per_tick(self) -> float:
    return math.pi * self.wheel_diameter_m / self.counts_per_rev

  def mps_to_tps(self, v: float) -> float:
    return v / self.m_per_tick

  def tps_to_mps(self, tps: float) -> float:
    return tps * self.m_per_tick

  @property
  def firmware_max_tps(self) -> int:
    return int(self.mps_to_tps(self.firmware_max_wheel_m_s))

  @property
  def firmware_max_accel_tps_s(self) -> int:
    return int(self.mps_to_tps(self.firmware_max_accel_m_s2))

  def placeholders(self) -> list[str]:
    """section.key names that are still placeholders (not in `measured`)."""
    keys = ["drive.wheel_diameter_m", "drive.track_width_m", "drive.counts_per_rev", "drive.left_sign",
            "drive.right_sign", "driver.deadband_pwm", "driver.invert_left_encoder", "driver.invert_right_encoder",
            "control.kp", "control.ki", "control.kff"] + [f"sensors.{n}" for n in self.sensors]
    return [k for k in keys if k not in self.measured]


def _num(sec: dict, key: str, kind=float, lo=None, hi=None):
  if key not in sec:
    raise ValueError(f"robot.toml: missing {key}")
  v = sec[key]
  if kind is bool:
    if not isinstance(v, bool):
      raise ValueError(f"robot.toml: {key} must be true/false")
    return v
  if isinstance(v, bool) or not isinstance(v, (int, float)):
    raise ValueError(f"robot.toml: {key} must be a number")
  if kind is int and v != int(v):
    raise ValueError(f"robot.toml: {key} must be a whole number")
  v = kind(v)
  if (lo is not None and v < lo) or (hi is not None and v > hi):
    raise ValueError(f"robot.toml: {key} = {v} is outside {lo}..{hi}")
  return v


def load(path: str = DEFAULT_PATH) -> Robot:
  with open(path, "rb") as f:
    d = tomllib.load(f)
  b, dr, drv, c = d.get("board", {}), d.get("drive", {}), d.get("driver", {}), d.get("control", {})
  if b.get("type") not in BOARDS:
    raise ValueError(f"robot.toml: board.type must be one of {BOARDS}")
  if drv.get("type") not in DRIVERS:
    raise ValueError(f"robot.toml: driver.type must be one of {DRIVERS}")
  for side in ("left_sign", "right_sign"):
    if dr.get(side) not in (1, -1):
      raise ValueError(f"robot.toml: drive.{side} must be 1 or -1")
  sensors = {}
  for name, s in d.get("sensors", {}).items():
    xyz, rpy = s.get("xyz"), s.get("rpy")
    if not (isinstance(xyz, list) and len(xyz) == 3 and isinstance(rpy, list) and len(rpy) == 3):
      raise ValueError(f"robot.toml: sensors.{name} needs xyz and rpy, 3 numbers each")
    sensors[name] = Pose3(str(s.get("frame", name)), tuple(float(x) for x in xyz), tuple(float(x) for x in rpy))
  r = Robot(
    board=b["type"], port=str(b.get("port", "/dev/ttyACM0")), baud=_num(b, "baud", int, 9600, 1_000_000),
    wheel_diameter_m=_num(dr, "wheel_diameter_m", float, 0.02, 0.5),
    track_width_m=_num(dr, "track_width_m", float, 0.05, 1.0),
    counts_per_rev=_num(dr, "counts_per_rev", int, 4, 100_000),
    left_sign=dr["left_sign"], right_sign=dr["right_sign"],
    max_speed_m_s=_num(dr, "max_speed_m_s", float, 0.01, 2.0),
    max_turn_rad_s=_num(dr, "max_turn_rad_s", float, 0.05, 10.0),
    max_accel_m_s2=_num(dr, "max_accel_m_s2", float, 0.01, 10.0),
    max_turn_accel_rad_s2=_num(dr, "max_turn_accel_rad_s2", float, 0.05, 50.0),
    cmd_timeout_s=_num(dr, "cmd_timeout_s", float, 0.05, 5.0),
    firmware_max_wheel_m_s=_num(dr, "firmware_max_wheel_m_s", float, 0.01, 3.0),
    firmware_max_accel_m_s2=_num(dr, "firmware_max_accel_m_s2", float, 0.01, 20.0),
    driver=drv["type"], pwm_max=_num(drv, "pwm_max", int, 1, 255), deadband_pwm=_num(drv, "deadband_pwm", int, 0, 200),
    invert_left_encoder=_num(drv, "invert_left_encoder", bool), invert_right_encoder=_num(drv, "invert_right_encoder", bool),
    kp=_num(c, "kp", float, 0, 100), ki=_num(c, "ki", float, 0, 100), kff=_num(c, "kff", float, 0, 10),
    control_hz=_num(c, "control_hz", int, 10, 500), telemetry_hz=_num(c, "telemetry_hz", int, 1, 100),
    watchdog_ms=_num(c, "watchdog_ms", int, 100, 5000),
    sensors=sensors, measured=tuple(d.get("measured", [])), path=os.path.abspath(path),
  )
  if r.firmware_max_wheel_m_s < r.max_speed_m_s:
    raise ValueError("robot.toml: drive.firmware_max_wheel_m_s must be >= max_speed_m_s (it is the backstop above it)")
  if r.telemetry_hz > r.control_hz:
    raise ValueError("robot.toml: control.telemetry_hz must not exceed control_hz")
  if r.firmware_max_tps > 30000:
    raise ValueError("robot.toml: firmware_max_wheel_m_s is more ticks/s than the firmware handles (30000)")
  return r
