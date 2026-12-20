# rover/: a small wheeled base for the Jetson

The rover is a printed two-wheel robot. It carries the Jetson, the lidar and the stereo camera, so mapping, navigation,
seeing and talking (Layer 3) can be built now and later moved to the humanoid. The plan and the reasons are in
`DESIGN.md`; the bigger picture is in `../docs/LAYER3_PLAN.md` (this is its P2).

```
  Jetson ── USB serial (PROTOCOL.md) ──▶ Arduino Mega 2560 ──▶ motor driver ──▶ 2 gearmotors with encoders
  bridge/ (Python): DriveBase                firmware/rover_drive: speed loop per wheel,
   set_velocity(vx, vy, wz), odometry()      watchdog, faults, telemetry at 20 Hz
```

**What moves to the humanoid** is the `DriveBase` contract (`(vx, vy, wz)` in, odometry out), the sensor layout, and
everything on the Jetson above it. The firmware and wheels stay here.

**Status (2026-12-13):**

- R0-R2 are done, with no hardware involved: the docs, the protocol, the bridge, and the firmware. The firmware builds
  for the Mega and the Uno, and its logic is tested on the PC.
- R3 has started. On 2026-12-13 the firmware was flashed onto the Mega from the Jetson. `status` answered: no fault,
  telemetry at 20 per second, no bad lines after the banner. The only bad lines were noise from the board resetting
  when the port opened, and the checksums dropped them.
- Bench steps 1 and 2 passed on 2026-12-13: the watchdog (512 ms), the stall fault, and the Mega counting the Uno
  jig's fake encoder pulses on both sides, both directions, within 0.2%.
- Ordered on 2026-12-13: 2 × 12 V 130 RPM encoder gearmotor kits (wheel sold as 65 mm, 68 measured; bracket, coupling), 2 × BTS7960
  drivers, a 12 V 3 A adapter and a 4-pack of 65 mm wheels (spares). The caster is chosen: a 1" ball transfer.
- R4 started 2026-12-13: the chassis is drawn (`./cad/run build rover` → `prints/rover/`, parts `V1`-`V4`, picture
  `V_rover_assembly.png`; `DESIGN.md`, "Chassis"). It carries the lidar, the stereo camera (on V4), the reSpeaker
  XVF3800 mic array, the IMU (a Yahboom USB board) and room for a speaker. It is built on nominal motor, wheel and driver sizes, so it
  gets printed once those are measured. Next is bench step 3, the motors with the wheels off the ground, when the motors
  arrive. Each hardware step waits for the builder's go.

## Folders and files

| Path | What it is |
|---|---|
| `DESIGN.md` | Decisions, the four projects the ideas came from, parts on paper, chassis notes, phases R0-R7 |
| `PROTOCOL.md` | The serial protocol between the Jetson and the Arduino |
| `robot.toml` | **Every number about this rover**: wheels, limits, driver, gains, sensor poses. Values not in its `measured` list are guesses until calibrated. |
| `bridge/` | The Jetson side (Python, standard library only): config, kinematics, link, `DriveBase`, the `rover_cli.py` tool |
| `firmware/` | The Arduino sketches (`rover_drive`, the `encoder_jig`) and the PC simulator of the firmware |
| `bench/` | Bring-up steps, wiring, the first-power checklist, `jig_check.py` (the Mega counting the Uno jig's pulses) |
| `tests/` | `./check rover` |

Still to come:

- `ros/` (R6): the ROS 2 node, URDF and launch files.
- V1's final numbers once the motors, wheels and drivers are measured (the chassis is
  `cad/src/humanoid_cad/rover/`).

## Commands

On the Jetson, from `~/humanoid/rover`:

```bash
python3 bridge/rover_cli.py status         # board, settings, telemetry, which robot.toml values are guesses
python3 bridge/rover_cli.py teleop         # keyboard: w/s faster/slower, a/d turn, space = STOP, q = quit
python3 bridge/rover_cli.py --help         # everything else: monitor, drive, wheels, pwm, stop, clear, calibrate
```

On the PC, the same tool runs against the simulated firmware with no hardware. The PC's system Python is 3.10, so run
it through uv:

```bash
uv run --no-project --python 3.12 python bridge/rover_cli.py --sim teleop
```

Deploy to the Jetson, which has no git checkout of this folder:

```bash
rsync -a --exclude build/ --exclude __pycache__/ ~/humanoid/rover/ jetson:~/humanoid/rover/
```

## Tests

`./check rover` runs `tests/` under uv's Python 3.12, in about 25 s with no hardware.

| Test | What it checks |
|---|---|
| `test_kinematics.py` | wheel speeds ↔ body velocity, saturation keeps the curve, arcs and spins, counter wrap, signs, the ramp |
| `test_config.py` | `robot.toml` loads and bad values are refused; `firmware/rover_drive/config.h` matches it |
| `test_link.py` | framing and checksums, split and garbage lines, the banner/ping wait, status; `RoverBase` against a fake board: velocity → ticks, the speed cap, its own timeout, vy ignored, a board reset doesn't move the pose |
| `test_firmware_host.py` | **the real firmware logic** (built with g++) through a pseudo-terminal with the real bridge: the speed loop, watchdog, immediate stop, clamp, bad lines, gains, a driven square matching the simulator's ground truth, a mirrored motor, a backwards encoder latching a fault |
| `test_jig_check.py` | the jig check's arithmetic, including catching a backwards side |
| `test_firmware_build.py` | the sketches compile for the Mega (every driver type) and the Uno; skipped without `arduino-cli` |

Connects to:

- `../jetson/`: the Jetson it runs on. The lidar there is `/dev/ttyUSB0`.
- `../vision/`: the stereo camera.
- `../docs/LAYER3_PLAN.md`: the phases it serves.
- `../docs/ARCHITECTURE.md`: the safety rules and the `(vx, vy, wz)` command it shares with the biped.
