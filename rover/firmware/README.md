# rover/firmware

This folder holds the Arduino code for the rover's drive board, plus a stand-in encoder for the bench.

| Sketch | Board | What it does |
|---|---|---|
| `rover_drive/` | Mega 2560 (the rover), or the Uno (same pins) | Reads the wheel encoders, runs a speed loop per wheel, drives the motor driver, and talks to the Jetson (`../PROTOCOL.md`) |
| `encoder_jig/` | Uno | Pretends to be the two wheel encoders, so `rover_drive` can be tested on the bench with no motors. It plays a fixed pattern on its own, so one USB cable is enough (`../bench/README.md`). |
| `host/rover_sim.cpp` | the PC | Runs `rover_drive`'s logic with two simulated motors, for the tests and `rover_cli.py --sim` |

All of the logic is in `rover_drive/rover_core.h`. That file is plain C++ with no Arduino headers, so the same code
runs on the board and in the PC simulator, and `./check rover` tests it. `rover_drive.ino` is only the hardware glue:
pins, interrupts and Serial.

`rover_drive/config.h` is **generated** from `../robot.toml`. To change a setting, edit `robot.toml`, then run
`python3 ../bridge/gen_config.py` and reflash. `./check rover` fails if the two disagree.

## Pins (Uno and Mega alike)

| Pin | Use |
|---|---|
| D2, D4 | Left encoder: A (interrupt), B (direction) |
| D3, D5 | Right encoder: A (interrupt), B (direction) |
| A0 | Stop button to GND (optional; an unwired pin reads "not pressed") |
| D13 | LED: on while the motors are driven, fast blink on a fault or the stop button |
| D0, D1 | USB serial to the Jetson; don't use them |

The Mega keeps D18-D21 free (Serial1, I2C) for an IMU or a second serial device later.

The motor pins depend on `driver.type` in `robot.toml`. Pick the type that matches your driver board.

| `driver.type` | Driver boards like | Left | Right |
|---|---|---|---|
| `pwm_dir` | Cytron MDD10A / MD13S | PWM D9, DIR D7 | PWM D10, DIR D8 |
| `in1_in2_en` | TB6612FNG, L298N | EN (PWM) D9, IN1 D7, IN2 D8 | EN (PWM) D10, IN1 D11, IN2 D12 |
| `two_pwm` (default) | BTS7960 (IBT-2), DRV8871 | forward PWM D9, reverse PWM D10 | forward PWM D6, reverse PWM D11 |

Driver notes:

- **BTS7960:** tie both of its `R_EN` and `L_EN` to 5 V.
- **TB6612:** tie `STBY` to 5 V.
- **L298N:** it loses about 2 V and runs hot. It works for a first try, but it isn't the keeper.

The Arduino's GND, the driver's logic GND and the encoders' GND must all be connected. The motor supply never
connects to the Arduino's 5 V.

## Build and upload

The recommended way is `arduino-cli` (1.6.0, installed at user level on the PC). On the Jetson it is installed the same
way, or use the Arduino IDE.

```bash
arduino-cli core install arduino:avr                                  # once
arduino-cli compile --fqbn arduino:avr:mega rover/firmware/rover_drive
arduino-cli upload  --fqbn arduino:avr:mega -p /dev/ttyACM0 rover/firmware/rover_drive
arduino-cli compile --fqbn arduino:avr:uno rover/firmware/encoder_jig  # the jig, onto the Uno
```

Uploading is a hardware step, so do it on the builder's go. With the motor power off, a fresh board can't move
anything.

Sizes as built with arduino:avr 1.8.8 on 2026-12-13:

| Sketch | Board | Flash | RAM |
|---|---|---|---|
| `rover_drive` | Mega 2560 | 13,196 bytes (5%) | 645 bytes (7%) |
| `rover_drive` | Uno | 11,560 bytes (35%) | 633 bytes (30%) |
| `encoder_jig` | Uno | 4,470 bytes (13%) | 298 bytes (14%) |

## Tests (`./check rover`)

- **`tests/test_firmware_host.py`** builds `host/rover_sim` with g++. It then drives it through a pseudo-terminal using
  the real bridge, and checks:
  - the banner and ping;
  - that the speed loop holds its target, with the right motor simulated 10% weaker;
  - the 0.5 s watchdog;
  - that stop takes effect at once;
  - clamping;
  - rejection of bad checksums, bad commands and over-long lines;
  - gains;
  - a driven square whose odometry matches the simulated ground truth to within 1 cm and 1°;
  - a mirrored right motor;
  - a backwards encoder latching `FAULT reversed_right` until `C`.
- **`tests/test_firmware_build.py`** compiles `rover_drive` for the Mega with every driver type and for the Uno, and
  compiles `encoder_jig` for the Uno. It fails on any warning in this code. It is skipped if `arduino-cli` isn't
  installed.
