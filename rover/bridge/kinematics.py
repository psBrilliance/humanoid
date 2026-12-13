"""Differential-drive maths: body velocity <-> wheel speeds, and wheel ticks -> pose (odometry).

Pure functions plus two small stateful helpers (Ramp, Odometry); no I/O. The Jetson owns all of the geometry: the
firmware only sees wheel ticks per second, so recalibrating the wheel size or track never needs a reflash.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def clamp(x: float, lo: float, hi: float) -> float:
  return lo if x < lo else hi if x > hi else x


def body_to_wheels(vx: float, wz: float, track: float, max_wheel: float | None = None) -> tuple[float, float]:
  """(vx m/s, wz rad/s) -> (left, right) wheel surface speeds in m/s.

  If either wheel would exceed max_wheel, both are scaled by the same factor: the path's curvature is kept and only the
  speed drops (a turn stays the same turn, just slower)."""
  left = vx - wz * track / 2.0
  right = vx + wz * track / 2.0
  if max_wheel is not None:
    peak = max(abs(left), abs(right))
    if peak > max_wheel > 0:
      k = max_wheel / peak
      left, right = left * k, right * k
  return left, right


def wheels_to_body(left: float, right: float, track: float) -> tuple[float, float]:
  """(left, right) wheel speeds in m/s -> (vx m/s, wz rad/s)."""
  return (left + right) / 2.0, (right - left) / track


def limit_body(vx: float, wz: float, max_v: float, max_w: float) -> tuple[float, float]:
  return clamp(vx, -max_v, max_v), clamp(wz, -max_w, max_w)


class Ramp:
  """Slew-limits (vx, wz) toward a target: at most max_accel (m/s^2) and max_turn_accel (rad/s^2)."""

  def __init__(self, max_accel: float, max_turn_accel: float):
    self.max_accel, self.max_turn_accel = max_accel, max_turn_accel
    self.vx = self.wz = 0.0

  def step(self, target_vx: float, target_wz: float, dt: float) -> tuple[float, float]:
    dv, dw = self.max_accel * dt, self.max_turn_accel * dt
    self.vx += clamp(target_vx - self.vx, -dv, dv)
    self.wz += clamp(target_wz - self.wz, -dw, dw)
    return self.vx, self.wz

  def reset(self):
    self.vx = self.wz = 0.0


def wrap_int32(delta: int) -> int:
  """Difference of two int32 tick counters, correct across a wrap-around."""
  delta &= 0xFFFFFFFF
  return delta - (1 << 32) if delta >= (1 << 31) else delta


def integrate(x: float, y: float, th: float, d_left: float, d_right: float, track: float):
  """New pose after the wheels rolled d_left / d_right metres (exact arc, not the small-step approximation)."""
  ds = (d_left + d_right) / 2.0
  dth = (d_right - d_left) / track
  if abs(dth) < 1e-9:
    x += ds * math.cos(th)
    y += ds * math.sin(th)
  else:
    r = ds / dth
    x += r * (math.sin(th + dth) - math.sin(th))
    y -= r * (math.cos(th + dth) - math.cos(th))
  th = math.atan2(math.sin(th + dth), math.cos(th + dth))
  return x, y, th


@dataclass
class Pose:
  x: float = 0.0
  y: float = 0.0
  theta: float = 0.0  # radians, -pi..pi
  vx: float = 0.0  # measured, m/s
  wz: float = 0.0  # measured, rad/s
  stamp: float = 0.0  # time of the telemetry it came from (bridge clock, seconds)
  turns: float = 0.0  # total rotation, unwrapped (for calibrate spin)
  distance: float = 0.0  # total forward travel of the midpoint, signed (for calibrate straight)


class Odometry:
  """Integrates the firmware's cumulative tick counters into a pose.

  left_sign / right_sign turn the firmware's ticks into "forward is positive". After the board resets (its counters
  restart at 0), call rebase(): the next reading becomes the new zero without moving the pose."""

  def __init__(self, m_per_tick: float, track: float, left_sign: int = 1, right_sign: int = 1):
    self.m_per_tick, self.track = m_per_tick, track
    self.left_sign, self.right_sign = left_sign, right_sign
    self.pose = Pose()
    self._last: tuple[int, int] | None = None

  def rebase(self):
    self._last = None

  def update(self, ticks_left: int, ticks_right: int, tps_left: float, tps_right: float, stamp: float) -> Pose:
    if self._last is not None:
      dl = wrap_int32(ticks_left - self._last[0]) * self.left_sign * self.m_per_tick
      dr = wrap_int32(ticks_right - self._last[1]) * self.right_sign * self.m_per_tick
      p = self.pose
      p.x, p.y, p.theta = integrate(p.x, p.y, p.theta, dl, dr, self.track)
      p.turns += (dr - dl) / self.track / (2 * math.pi)
      p.distance += (dl + dr) / 2.0
    self._last = (ticks_left, ticks_right)
    vl = tps_left * self.left_sign * self.m_per_tick
    vr = tps_right * self.right_sign * self.m_per_tick
    self.pose.vx, self.pose.wz = wheels_to_body(vl, vr, self.track)
    self.pose.stamp = stamp
    return self.pose

  def reset_pose(self):
    self.pose = Pose()
