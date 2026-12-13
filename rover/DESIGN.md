# Rover design

## What it is for

The rover is a small, simple wheeled base that carries the Jetson, the lidar and the stereo camera. With it, mapping,
navigation, seeing and talking (Layer 3, `../docs/LAYER3_PLAN.md`) can be built and tested now, while the legs are
still on the bench. The builder put it this way: *"We don't need to go super fancy here, the idea is get it be able to
move around let the camera\lidar do it's job so we can figure out distance\navigation and then port over the skills to
the humanoid."*

Some of it moves to the humanoid and some of it doesn't.

**Ports to the humanoid:**

- **The command contract.** `DriveBase.set_velocity(vx, vy, wz)` in, odometry out (`bridge/drivebase.py`). The biped's
  walking policy takes the same `(vx, vy, wz)`, so the humanoid gets its own `DriveBase` and nothing above it changes.
- **The sensor layout.** Lidar on top with a clear 360° view, stereo camera pitched down and forward, IMU near the
  middle. The poses live in `robot.toml` `[sensors.*]` and later in the URDF.
- **Everything on the Jetson above the wheels:** ROS 2, mapping, Nav2, depth, detection, voice.
- **The safety rules:** silence means stop, the speed cap, and stop is never decided by a language model.

**Stays on the rover:**

- the Arduino firmware;
- the wheels and motor driver;
- the chassis.

The humanoid's motors are driven from the Pi over CAN (`../docs/ARCHITECTURE.md`). The Jetson stays AI-only and never
talks CAN.

## Decisions

| Decision | Why |
|---|---|
| **Two driven wheels + a caster (differential drive)** | It is the simplest robot base, wheel odometry on it is reliable, it is the default model for Nav2 and `slam_toolbox`, and it is what all four reference projects use. It can't move sideways; the biped's `vy` is accepted and ignored (`drivebase.py` warns once). |
| **The builder's Arduino Mega 2560 drives the wheels; the Uno is the bench jig and spare** | The Jetson stays out of real-time work and motor wiring. The Mega has spare pins, a second serial port and I2C. The firmware also fits the Uno (35% of flash), so either board can do the job. |
| **USB serial with a small text protocol (`PROTOCOL.md`), no micro-ROS** | micro-ROS doesn't run on AVR boards, and `rosserial` is ROS 1 only. A text protocol can be typed in a serial monitor and tested on the PC. A ROS 2 node on the Jetson (R6) wraps it. |
| **The Jetson owns all geometry; the board speaks ticks per second** | Recalibrating the wheel size or track width never needs a reflash. The firmware keeps only a speed backstop (`MAX_TPS`) and the ramp. |
| **One `robot.toml`** | Every number about this robot sits in one place, with a `measured = [...]` list so the guesses are visible (`rover_cli.py status` lists them). The firmware's `config.h` is generated from it and checked by the tests. |
| **The firmware logic is plain C++ (`rover_core.h`), tested on the PC** | The same code runs on the board and in `firmware/host/rover_sim`. `./check rover` drives it through a pseudo-terminal with the real bridge. No hardware is needed to test the protocol, watchdog, faults, speed loop or odometry. |
| **Same pins on Uno and Mega** | Encoder A channels are on D2/D3, the interrupt pins on both boards. B channels are on D4/D5. |
| **x2 encoder decoding** | Every edge of channel A counts. That is enough resolution for this rover, and it needs one interrupt per wheel. |
| **The motor driver is a setting** (`pwm_dir`, `in1_in2_en`, `two_pwm`) | The motors aren't bought yet. Whatever driver suits them is one line in `robot.toml`. |
| **Safety in the firmware, not only on the Jetson** | Motors are off at reset. A 0.5 s watchdog runs. A wheel pushed the wrong way (encoder backwards) or stalled latches a fault until cleared. Speed is clamped and ramped. There is an optional stop button. **The motor-power switch is the real stop.** |
| **Max 0.45 m/s** | The same cap as the biped's gamepad (`../docs/ARCHITECTURE.md`). The firmware's backstop is 0.55 m/s. |

## Ideas taken from four open-source projects

Only ideas and concepts were taken; no code or files were copied. Licenses were checked on 2026-12-13 for the record.

| Project | License | Ideas taken |
|---|---|---|
| [linorobot2](https://github.com/linorobot/linorobot2) | Apache-2.0 | One configuration for the robot, shared by the real robot and the simulator. Calibrate motors and encoders before trusting odometry. Ready-made `slam_toolbox` and Nav2 setups to start from (R6). |
| [3D-Printed-ROS-SLAM-Robot](https://github.com/pliam1105/3D-Printed-ROS-SLAM-Robot) | MIT | The same split as ours: a Jetson running ROS 2, and an Arduino Mega 2560 over USB serial doing the motor PID and encoders. A handshake when the port opens. A printed chassis with ball casters. Tune the speed PID per wheel, then calibrate ticks per metre by driving a set distance. |
| [lidarbot](https://github.com/TheNoobInventor/lidarbot) | BSD-3-Clause | Fuse wheel odometry with an IMU in an EKF (`robot_localization`) for better odometry. One robot description used in the simulator and on the robot. Gamepad teleop. |
| [andino](https://github.com/Ekumen-OS/andino) | BSD 3-Clause (per its packages) | A small computer plus an Arduino over USB serial, wrapped in a `ros2_control` hardware interface with `diff_drive_controller` (an option for R6). Lidar and camera on a small printed base. Sim twin in Gazebo. |

## Parts (on paper; nothing bought yet)

| Part | Choice | Notes |
|---|---|---|
| Drive board | Arduino Mega 2560 R3 (on hand) | USB to the Jetson; it is powered from that USB |
| Bench jig | Arduino Uno R3 (on hand) | `firmware/encoder_jig` |
| Motors | **Ordered 2026-12-13:** 2× "Encoder Gear Motor 12V 130 RPM Full Metal with Wheel Kit" (25 mm gearmotor, hall encoder, 6 wires, 65 mm wheel, bracket, brass coupling). About 0.44 m/s with no load, so `max_speed_m_s` drops to about 0.3 once measured. | Before buying, check: rated and stall current, encoder pulses per motor turn, the gear ratio, and how the shaft and mount fit the wheel. Measure the real counts with `calibrate motors`. |
| Motor driver | **Ordered 2026-12-13:** 2× BTS7960 (one per motor; `driver.type = "two_pwm"`, the default) | Pick once the motors' stall current is known. A BTS7960 pair (`two_pwm`) or a Cytron MDD10A (`pwm_dir`) are safe choices; a TB6612 (1.2 A) only suits small motors. |
| Wheels | 65-100 mm, matched to the motor shaft | Bigger wheels climb door sills; softer tyres grip better. |
| Caster | 1 ball caster (or 2, front and back) | |
| Battery | 3S Li-ion/LiPo (11.1 V nominal) or a 12 V pack, sized after measuring | One pack, with a main switch and a fuse. |
| Jetson power | A DC-DC converter from the battery to the Jetson's DC input | **Check the input range on the Jetson's own carrier board first.** Measure its draw under load (`tegrastats` while the models run) before sizing the battery and converter. |
| Motor-power switch | A switch that cuts the driver's supply only | This is the real stop; the Arduino and Jetson stay on. |
| Stop button (optional) | Any push button, A0 to GND | The software stop. |
| Sensors | RPLIDAR C1, the 60 mm stereo camera, an IMU later | Already on hand (`../jetson/README.md`, `../vision/README.md`) |

## Chassis (R4, after the motors are chosen and measured)

- Drawn in the CAD like everything else:
  - code goes in `cad/src/humanoid_cad/rover/`;
  - parts are coded `V1`, `V2`, … and engraved with that code;
  - the build target is `rover`;
  - files go to `prints/rover/`.
- Motor mounts are drawn **only after the real motors are measured**.
- It is a stack of decks:
  - the bottom deck holds the motors, battery, motor driver and Mega;
  - the middle deck holds the Jetson (its existing case bolts on);
  - the top holds the lidar, above everything else, with a clear 360° view.

  The stereo camera sits on a rigid bracket at the front, pitched down about 15°.
- The parts have built-in wire channels and service loops, the same rule as the humanoid parts.
- The material is PETG. The project's ABS rule is about heat next to the RS01 motors, and these small gearmotors
  don't need it. Use ABS only if a motor mount gets warm in use.

## Phases

| Phase | What | Needs |
|---|---|---|
| R0 | These docs, the protocol and `robot.toml` | done 2026-12-13 |
| R1 | The bridge on the Jetson side (`bridge/`) plus tests against the simulated firmware | done 2026-12-13 |
| R2 | The firmware (`firmware/`) builds for the Mega and the Uno, and its logic passes on the PC | done 2026-12-13 |
| R3 | Bench bring-up with no motors: flash the Mega, check `status`, try the Uno jig and the watchdog (`bench/README.md`) | the builder's go |
| R4 | Buy the motors and driver, measure them, draw the chassis | the builder picks the parts |
| R5 | Assemble; `calibrate motors`, then `straight` and `spin`; first drive with the stop proven | the builder's go, each step |
| R6 | ROS 2 node (`cmd_vel` in, `odom` and TF out), gamepad teleop, URDF with the sensor poses | `../docs/LAYER3_PLAN.md` P0/P1 first |
| R7 | Mapping and navigation, then the camera work (LAYER3_PLAN P3-P6) | R6 |
