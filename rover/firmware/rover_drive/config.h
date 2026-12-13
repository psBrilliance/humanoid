// Generated from rover/robot.toml by rover/bridge/gen_config.py: edit robot.toml and re-run it, not this file.
// (Committed so the Arduino IDE finds it; ./check rover fails if it is out of date.)
#pragma once

#define DRIVER_PWM_DIR 1
#define DRIVER_IN1_IN2_EN 2
#define DRIVER_TWO_PWM 3
#define DRIVER_TYPE DRIVER_TWO_PWM
#define DRIVER_NAME "two_pwm"

#define BAUD 115200
#define PWM_MAX 255
#define DEADBAND_PWM 0
#define INVERT_LEFT_ENCODER 0
#define INVERT_RIGHT_ENCODER 0

// Speed backstop and ramp, in encoder ticks/s (0.55 m/s and 1.0 m/s^2 at 0.3094 mm/tick)
#define MAX_TPS 1777L
#define MAX_ACCEL_TPS_S 3232L

// Wheel speed loop: pwm = KFF * target + KP * error + KI * integral (ticks/s)
#define KP 0.1000f
#define KI 0.6000f
#define KFF 0.1200f
#define CONTROL_HZ 50
#define TELEMETRY_HZ 20
#define WATCHDOG_MS 500UL
