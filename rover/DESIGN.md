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

## Parts

| Part | Choice | Notes |
|---|---|---|
| Drive board | Arduino Mega 2560 R3 (on hand) | USB to the Jetson; it is powered from that USB |
| Bench jig | Arduino Uno R3 (on hand) | `firmware/encoder_jig` |
| Motors | **Ordered 2026-12-13:** 2× "Encoder Gear Motor 12V 130 RPM Full Metal with Wheel Kit" (25 mm gearmotor, hall encoder, 6 wires, 65 mm wheel, bracket, brass coupling). The first one measured 2026-12-17: label JGA25-371 DC12V130RPM, 58.6 mm long without its plug, wheel 68 x 26.5 mm. About 0.44 m/s with no load, so `max_speed_m_s` drops to about 0.3 once measured. | Before buying, check: rated and stall current, encoder pulses per motor turn, the gear ratio, and how the shaft and mount fit the wheel. Measure the real counts with `calibrate motors`. |
| Motor driver | **Ordered 2026-12-13:** 2× BTS7960 (one per motor; `driver.type = "two_pwm"`, the default) | Pick once the motors' stall current is known. A BTS7960 pair (`two_pwm`) or a Cytron MDD10A (`pwm_dir`) are safe choices; a TB6612 (1.2 A) only suits small motors. |
| Wheels | The motor kit's 65 mm wheels. A 4-pack of 65 mm RC wheels (12 mm hex) is ordered as spares. | Bigger wheels climb door sills; softer tyres grip better. |
| Caster | **Chosen 2026-12-13:** XiKe 1" ball transfer unit, flange mount (4-pack; one used, at the back). From the maker's drawing: 1" ball, 29 mm overall; flange 72 mm × 3 mm with 2 × 5.5 mm holes at 56 mm; cup 38 mm across × 15 mm deep; ball 11 mm past the flange. | Mounted ball-down under V1, the cup up through the deck into a ring, with 2 × M5 × 10 into heat-set inserts. The floor contact is 14 mm below the mounting face, and V1's underside is drawn at exactly 14 mm, so it needs no riser. On hard floors it's fine; wipe out hair and dust now and then. |
| Battery | **Ordered 2026-12-15:** TalentCell YB1208300-USB (the current version: 11.1 V 9000 mAh, 99.9 Wh; 12 V output 12.6-9 V, 6 A max; charger and switch included; listed 138 x 80 x 39 mm) | Flat behind the motors, lying on the caster's ring, under the Mega (8 mm of air). Checked in the CAD: no clashes, but the listed length is exactly the 138 mm between the rear pillars, so the second V1 slims them and moves the straps (V2 unchanged). Measure the real pack first. Its ports are all on one short end (12 V, 9 V, USB, switch): find the 12 V jack with a multimeter before plugging anything in. Not the 11000 mAh model (2 A on its 12 V output) or the 6000 (3 A). Still needs a fuse and a switch on the motor branch. |
| Jetson power | Straight from the pack's 12 V output into the 5.5 x 2.5 mm jack (9-20 V per NVIDIA's forum; the pack gives 12.6-9 V). A 12-to-19 V converter only if motor starts reset it. | Measured 2026-12-15 (`tegrastats` VDD_IN, MAXN_SUPER, the module only): idle 3.1 W; Gemma 4 E2B answering 17 W; the same with all 6 CPU cores busy 21.5 W (21.8 peak, 63 C). Add the carrier board and the USB devices (not measured, guess 5 W). Stop at about 10 V. |
| First round (the builder, 2026-12-16) | On wall power, not mobile: the Jetson on its own adapter, the motors on the 12 V 3 A adapter. The battery comes later. | Grounds joined; the motor adapter on a switched outlet is the motor-power switch until the real one is mounted. |
| Motor-power switch | A switch that cuts the driver's supply only | This is the real stop; the Arduino and Jetson stay on. |
| Stop button (optional) | A 16 mm panel push button, A0 to GND | The software stop. Its hole is in V2, at the rear right. |
| Sensors | RPLIDAR C1, the 60 mm stereo camera (MMlove), a Yahboom 10-axis IMU (**ordered 2026-12-13, due about Jan 4**: about 32 × 25, USB-C) | The lidar and camera are on hand (`../jetson/README.md`, `../vision/README.md`). The IMU plugs into the Jetson by USB (no soldering, no Mega wiring) and works out its own angles (Kalman filter: Euler angles, quaternion, rates; 921600 baud). Yahboom has a ROS 2 example (`YahboomTechnology/10-axis_IMU_Module`). A GY-BNO085 was tried first and returned: loose pins and 3.3 V only. |
| USB hub | **To get:** a small USB hub | The Jetson's 4 USB-A ports go to the lidar, the camera, the Mega and the mic array, so the IMU needs a hub (the Mega and the IMU send very little; they can share it). |
| Mic array | Seeed reSpeaker XVF3800 USB 4-mic array, cased version (102 × 10) | USB to the Jetson. It is the rover's sound card too: mics in, the robot's voice out. |
| Speaker | **Chosen 2026-12-13:** Anker Soundcore 2 (165 × 45 × 54, about 400 g, AUX in) | A 3.5 mm cable from the mic array's headphone jack; its Bluetooth isn't used. It charges over USB from the rover while it plays. Wired, not Bluetooth, so the mic array's echo canceller hears what the robot says. If it hums, a ground-loop isolator on the 3.5 mm cable. |

## Chassis (R4: drawn 2026-12-13, on nominal sizes)

`./cad/run build rover` makes four PETG parts into `prints/rover/`, each with its code engraved, plus a picture,
`V_rover_assembly.png`. The folder's README lists the inserts and screws for each part. The code is in
`cad/src/humanoid_cad/rover/chassis.py`.

- **Round, 260 mm across and about 239 mm tall, with the wheels on a diameter (track 198.5 mm).** It turns in place
  inside its own outline, the simplest footprint for Nav2. Nothing sticks out past the decks' edge.
- **V1, the drive deck, sits 14 mm off the floor.**
  - The motors lie on it. A face plate (2 × M3 into the gearbox face) and a cradle are built in, so the kit's metal
    brackets aren't used.
  - The wheels turn in wells inside the outline.
  - The two BTS7960s sit on a built-in shelf over the motors: 4 posts per board (M3 inserts on top), joined by rails,
    the boards 2 mm over the motors' tops. That frees the front for the speaker.
  - The battery bay, with two strap slots, is behind the motors.
  - The speaker (the Soundcore 2 bar) stands across the front, grille forward, its corners 14 mm inside the round
    edge. A lip in front and 2 posts behind keep it in place, and 2 hook-and-loop straps (20 mm) go over it through
    slots in V1. The front pillars stand out to the sides, clear of its ends.
  - The ball caster is at the back. The deck's underside is exactly the caster's mounting height (its ball reaches
    14 mm below its flange), so there is no riser.
  - Four pillars carry V2.
  - A trough between the motors' back ends takes their cables.
- **V2, the compute deck, sits 96 mm up, 6 mm over the drivers' heatsinks on their shelf.** (That assumes the
  drivers are 43 mm tall, the heatsink version. If they're lower, V2 and everything above it drop to match.)
  - The Jetson sits on top in its existing case, ports to the rear. It is held by 4 × M3 × 16 screws up into
    inserts in the case's underside (X1 + X2 redesigned 2026-12-15: no M3 × 40 needed, V2 unchanged).
  - The Mega hangs underneath, component side down, over the battery. Its wires to the drivers and encoders are short,
    and its USB cable goes up through a slot to the Jetson.
  - The IMU hangs under its middle on 4 standoffs (M2.5 inserts), right over the axle midpoint, the point the
    rover turns about, between the two drivers. Its parts face V2, its USB-C points forward (clear of the drivers),
    and the cable loops back between the drivers to the slot at the rear right. The standoffs are 8 mm, so the plug
    fits between the board and V2.
  - There is a slot for the Jetson's power lead and a 16 mm hole for the STOP button.
- **V3, the lidar mast.**
  - The RPLIDAR C1 sits on top, 35 mm forward of the middle, its laser at 227 mm. Nothing else comes within 10 mm of
    the laser's plane.
  - The reSpeaker XVF3800 mic array (the 102 × 10 cased puck) sits behind it in a shallow cup, its top about 20 mm
    under the laser. The cup is open at the back for its USB-C and 3.5 mm plugs, and a few dots of double-sided tape
    hold it.
  - It stands on four legs around the Jetson case, with 18 mm of air over the case's fan opening.
  - A tab under its front bar is angled 15° and has 2 × M3 inserts for V4.
- **V4, the camera bracket.** It holds the stereo camera pitched 15° down, in front of the Jetson:
  - the board sits on 4 standoffs; M2 self-tapping screws go through its top 2 holes from the front, and its bottom
    2 holes (the lenses cover them) slip over pins;
  - 2 × M3 × 8 into V3's tab;
  - the camera's USB-C is on its front, between the lenses, so use a right-angle plug: a straight one can show at the
    edge of the pictures.
- **Sound.** The mic array is also the rover's sound card. The robot's voice plays through its 3.5 mm jack into a
  small powered speaker, so its echo canceller knows what the robot is saying and can take it back out of what the
  mics hear. (Its speaker socket isn't used: Seeed doesn't say whether the case leaves it reachable or which plug
  fits.)
- If the rover nods forward on a hard stop, the front rim (14 mm up) acts as the skid. The caster 4-pack's second
  ball can go there later.
- What the build checks:
  - each part prints with no supports and fits the bed;
  - the whole rover has nothing overlapping. The check uses the decks plus a block for every bought part, and the real
    Jetson case STEP;
  - the wheels and the ball touch the same floor;
  - nothing comes within 10 mm of the lidar's laser plane.
- **Built on unmeasured numbers.** The build lists them:
  - the motor: diameter, length, face holes, boss;
  - the wheel: diameter, width, offset from the gearbox face;
  - the BTS7960: board, hole spacing, height;
  - the camera: the corner holes' size (their spacing, 74.5 × 11.5, and the board's 80 × 16.3 × 28 are measured);
  - the mic array: 102 × 10 (Seeed's page);
  - the IMU: its board and corner holes (Yahboom publishes no drawing; read off the listing's photo).

  They are nominal values from the sellers' listings, so **don't print a part until its numbers are measured** (V1:
  the motor, wheel and BTS7960; V2: only the IMU's holes; V3: the mic array; V4: the camera's hole size). Fill in
  `rover.*` in `cad/src/humanoid_cad/measured.py` and rebuild, and the decks follow. `robot.toml`'s track and sensor
  poses are the CAD's numbers until calibrated; `cad/tests/test_rover.py` keeps them equal.
- Directions still to check once it runs: the lidar's 0° (a box straight ahead must show up at 0°), the mic
  array's (a clap straight ahead) and the IMU's axes (it reads 0° heading when facing forward, after its own
  orientation setting).
- The material is PETG. The project's ABS rule is about heat next to the RS01 motors, and these small gearmotors
  don't need it. Use ABS only if a motor mount gets warm in use.

## Phases

| Phase | What | Needs |
|---|---|---|
| R0 | These docs, the protocol and `robot.toml` | done 2026-12-13 |
| R1 | The bridge on the Jetson side (`bridge/`) plus tests against the simulated firmware | done 2026-12-13 |
| R2 | The firmware (`firmware/`) builds for the Mega and the Uno, and its logic passes on the PC | done 2026-12-13 |
| R3 | Bench bring-up with no motors: flash the Mega, check `status`, try the Uno jig and the watchdog (`bench/README.md`) | the builder's go |
| R4 | Buy the motors and driver, measure them, draw the chassis | parts ordered and chassis drawn 2026-12-13; measure, rebuild, print |
| R5 | Assemble; `calibrate motors`, then `straight` and `spin`; first drive with the stop proven | the builder's go, each step |
| R6 | ROS 2 node (`cmd_vel` in, `odom` and TF out), gamepad teleop, URDF with the sensor poses | `../docs/LAYER3_PLAN.md` P0/P1 first |
| R7 | Mapping and navigation, then the camera work (LAYER3_PLAN P3-P6) | R6 |
