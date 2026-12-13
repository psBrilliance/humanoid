"""DriveBase: the one interface everything above the wheels (ROS node, teleop, voice commands) talks to.

    set_velocity(vx, vy, wz)   body velocity: m/s forward, m/s left, rad/s counter-clockwise
    stop()                     stop now
    odometry() -> Pose         where it thinks it is (x, y, theta from where it started) and how fast it moves
    status() -> dict

This is the part that ports to the humanoid: its walking policy takes the same (vx, vy, wz) command, so a biped
implementation of DriveBase replaces RoverBase and nothing above it changes. The rover can't move sideways: vy is
accepted and ignored (with one warning).

RoverBase runs a 20 Hz loop: ramp toward the latest command, turn it into wheel ticks/s, send it. If set_velocity()
isn't called for robot.cmd_timeout_s it ramps to a stop by itself (the firmware's watchdog is the backstop if this
program dies).
"""

from __future__ import annotations

import math
import threading
import time
from abc import ABC, abstractmethod
from dataclasses import replace

from config import Robot
from kinematics import Odometry, Pose, Ramp, body_to_wheels, limit_body
from link import Banner, RoverLink, Telemetry


class DriveBase(ABC):
  @abstractmethod
  def set_velocity(self, vx: float, vy: float = 0.0, wz: float = 0.0): ...

  @abstractmethod
  def stop(self): ...

  @abstractmethod
  def odometry(self) -> Pose: ...

  @abstractmethod
  def status(self) -> dict: ...

  @abstractmethod
  def close(self): ...


class RoverBase(DriveBase):
  def __init__(self, robot: Robot, link: RoverLink, rate_hz: float = 20.0, log=print):
    self.robot, self.link, self.log = robot, link, log
    self.period = 1.0 / rate_hz
    self.odom = Odometry(robot.m_per_tick, robot.track_width_m, robot.left_sign, robot.right_sign)
    self.ramp = Ramp(robot.max_accel_m_s2, robot.max_turn_accel_rad_s2)
    self._lock = threading.Lock()
    self._target = (0.0, 0.0)
    self._last_cmd = -math.inf
    self._moving = False
    self._warned_vy = False
    self.timeouts = 0  # times the bridge stopped because set_velocity() went quiet
    self.resets_seen = 0  # board resets seen while this was running
    link.on_telemetry = self._on_telemetry
    link.on_boot = self._on_boot
    self._quit = threading.Event()
    self._thread = threading.Thread(target=self._loop, name="rover-base", daemon=True)
    self._thread.start()

  # ---- DriveBase
  def set_velocity(self, vx: float, vy: float = 0.0, wz: float = 0.0):
    if abs(vy) > 1e-3 and not self._warned_vy:
      self._warned_vy = True
      self.log("rover: vy (sideways) is ignored, a differential drive can't move sideways")
    vx, wz = limit_body(vx, wz, self.robot.max_speed_m_s, self.robot.max_turn_rad_s)
    with self._lock:
      self._target = (vx, wz)
      self._last_cmd = time.monotonic()

  def stop(self):
    with self._lock:
      self._target = (0.0, 0.0)
      self._last_cmd = -math.inf
      self.ramp.reset()
      self._moving = False
    self.link.stop()

  def odometry(self) -> Pose:
    with self._lock:
      return replace(self.odom.pose)

  def status(self) -> dict:
    tel = self.link.telemetry
    return {
      "banner": self.link.banner, "boots": self.link.boots, "resets_seen": self.resets_seen,
      "telemetry_age_s": None if tel is None else round(time.monotonic() - tel.rx, 3),
      "moving": self._moving, "target": self._target, "ramped": (self.ramp.vx, self.ramp.wz),
      "cmd_timeouts": self.timeouts, "bad_lines": self.link.bad_lines,
      "recent_events": [(e.code, e.detail) for e in list(self.link.events)[-5:]],
      "placeholders": self.robot.placeholders(),
    }

  def reset_odometry(self):
    with self._lock:
      self.odom.reset_pose()

  def close(self):
    self._quit.set()
    self._thread.join(timeout=1.0)
    try:
      self.link.stop()
    except OSError:
      pass

  # ---- internals
  def wheel_tps(self, vx: float, wz: float) -> tuple[float, float]:
    """Body velocity -> the firmware's wheel targets (ticks/s, in the firmware's own sign)."""
    left, right = body_to_wheels(vx, wz, self.robot.track_width_m, self.robot.max_speed_m_s)
    return (self.robot.mps_to_tps(left) * self.robot.left_sign, self.robot.mps_to_tps(right) * self.robot.right_sign)

  def _loop(self):
    last = time.monotonic()
    while not self._quit.wait(self.period):
      now = time.monotonic()
      dt, last = now - last, now
      with self._lock:
        target = self._target
        if now - self._last_cmd > self.robot.cmd_timeout_s and target != (0.0, 0.0):
          self._target = target = (0.0, 0.0)
          self.timeouts += 1
          self.log("rover: no velocity command for %.1f s, stopping" % self.robot.cmd_timeout_s)
        vx, wz = self.ramp.step(*target, dt)
        idle = target == (0.0, 0.0) and abs(vx) < 1e-6 and abs(wz) < 1e-6
        if idle:
          self.ramp.reset()
        was_moving = self._moving
        self._moving = not idle
      try:
        if idle:
          if was_moving:
            self.link.stop()
        else:
          self.link.set_wheels(*self.wheel_tps(vx, wz))
      except OSError as e:
        self.log(f"rover: link error {e}")

  def _on_telemetry(self, t: Telemetry):
    with self._lock:
      self.odom.update(t.ticks_l, t.ticks_r, t.tps_l, t.tps_r, t.rx)

  def _on_boot(self, b: Banner):
    with self._lock:
      self.odom.rebase()  # its counters restarted at 0: the next reading is the new zero, the pose stays
      self.resets_seen += 1
      moving = self._moving
    if moving:
      self.log("rover: the board reset while moving (power dip?)")
