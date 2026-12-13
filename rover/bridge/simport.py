"""Run the rover firmware on the PC (firmware/host/rover_sim) behind a pseudo-terminal that looks like the real port.

    with SimRover(robot) as sim:
        link = RoverLink.open(sim.port)        # the same code that opens /dev/ttyACM0 on the Jetson

Used by the tests and by `rover_cli.py --sim ...` (try the tools with no hardware). Needs g++ (built on first use,
rebuilt when the firmware sources change).
"""

from __future__ import annotations

import os
import pty
import subprocess
import tty

from config import ROVER_DIR, Robot

HOST_DIR = os.path.join(ROVER_DIR, "firmware", "host")
SOURCES = [os.path.join(HOST_DIR, "rover_sim.cpp"),
           os.path.join(ROVER_DIR, "firmware", "rover_drive", "rover_core.h"),
           os.path.join(ROVER_DIR, "firmware", "rover_drive", "config.h")]
BINARY = os.path.join(HOST_DIR, "build", "rover_sim")


def build(force: bool = False) -> str:
  newest = max(os.path.getmtime(s) for s in SOURCES)
  if force or not os.path.exists(BINARY) or os.path.getmtime(BINARY) < newest:
    os.makedirs(os.path.dirname(BINARY), exist_ok=True)
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-I", os.path.dirname(SOURCES[1]), "-o", BINARY, SOURCES[0]], check=True)
  return BINARY


class SimRover:
  def __init__(self, robot: Robot, mirror_right: bool = False, flip_right_encoder: bool = False, extra=()):
    self.args = [build(), "--m-per-tick", repr(robot.m_per_tick), "--track", repr(robot.track_width_m), *extra]
    if mirror_right:
      self.args.append("--mirror-right")
    if flip_right_encoder:
      self.args.append("--flip-right-encoder")
    self.proc = None
    self.port = ""
    self._master = self._slave = -1

  def start(self) -> "SimRover":
    self._master, self._slave = pty.openpty()
    tty.setraw(self._slave)  # raw before the firmware says anything: a cooked terminal would echo it back
    self.port = os.ttyname(self._slave)
    self.proc = subprocess.Popen(self.args, stdin=self._master, stdout=self._master, close_fds=True)
    os.close(self._master)
    self._master = -1
    return self

  def close(self):
    if self.proc and self.proc.poll() is None:
      self.proc.terminate()
      try:
        self.proc.wait(timeout=2)
      except subprocess.TimeoutExpired:
        self.proc.kill()
        self.proc.wait()
    if self._slave >= 0:
      os.close(self._slave)
      self._slave = -1

  def __enter__(self):
    return self.start()

  def __exit__(self, *exc):
    self.close()
