"""robot.toml -> firmware/rover_drive/config.h (the firmware's constants). ./check rover fails if the two differ.

    python3 bridge/gen_config.py            write it
    python3 bridge/gen_config.py --check    exit 1 if it is out of date
"""

from __future__ import annotations

import os
import sys

from config import DRIVERS, ROVER_DIR, Robot, load

CONFIG_H = os.path.join(ROVER_DIR, "firmware", "rover_drive", "config.h")


def _f(x: float) -> str:
  return f"{x:.4f}f"


def render(r: Robot) -> str:
  drivers = "\n".join(f"#define DRIVER_{d.upper()} {i + 1}" for i, d in enumerate(DRIVERS))
  return f"""\
// Generated from rover/robot.toml by rover/bridge/gen_config.py: edit robot.toml and re-run it, not this file.
// (Committed so the Arduino IDE finds it; ./check rover fails if it is out of date.)
#pragma once

{drivers}
#define DRIVER_TYPE DRIVER_{r.driver.upper()}
#define DRIVER_NAME "{r.driver}"

#define BAUD {r.baud}
#define PWM_MAX {r.pwm_max}
#define DEADBAND_PWM {r.deadband_pwm}
#define INVERT_LEFT_ENCODER {int(r.invert_left_encoder)}
#define INVERT_RIGHT_ENCODER {int(r.invert_right_encoder)}

// Speed backstop and ramp, in encoder ticks/s ({r.firmware_max_wheel_m_s} m/s and {r.firmware_max_accel_m_s2} m/s^2 at {r.m_per_tick * 1000:.4f} mm/tick)
#define MAX_TPS {r.firmware_max_tps}L
#define MAX_ACCEL_TPS_S {r.firmware_max_accel_tps_s}L

// Wheel speed loop: pwm = KFF * target + KP * error + KI * integral (ticks/s)
#define KP {_f(r.kp)}
#define KI {_f(r.ki)}
#define KFF {_f(r.kff)}
#define CONTROL_HZ {r.control_hz}
#define TELEMETRY_HZ {r.telemetry_hz}
#define WATCHDOG_MS {r.watchdog_ms}UL
"""


def main(argv=None) -> int:
  argv = sys.argv[1:] if argv is None else argv
  text = render(load())
  current = open(CONFIG_H).read() if os.path.exists(CONFIG_H) else ""
  if "--check" in argv:
    if current != text:
      print(f"{os.path.relpath(CONFIG_H)} is out of date: run python3 rover/bridge/gen_config.py")
      return 1
    print("config.h matches robot.toml")
    return 0
  if current == text:
    print("config.h already matches robot.toml")
  else:
    with open(CONFIG_H, "w") as f:
      f.write(text)
    print(f"wrote {os.path.relpath(CONFIG_H)} (reflash the Arduino for it to take effect)")
  return 0


if __name__ == "__main__":
  sys.exit(main())
