# rover/bridge: the Jetson side of the rover

This is plain Python 3.11+ using only the standard library: no pyserial, no ROS yet. It runs on the Jetson with its
system Python 3.12. On the PC it runs through uv, because the PC's system Python is 3.10 and has no `tomllib`; see
`../README.md`.

| File | What it does |
|---|---|
| `config.py` | Loads and checks `../robot.toml`. Gives metres ↔ ticks, the firmware limits, and which values are still placeholders. |
| `kinematics.py` | Differential-drive maths: body velocity ↔ wheel speeds (saturation keeps the turn's curvature), ticks → pose (exact arcs, counters wrap-safe), the ramp. |
| `link.py` | The serial link (`../PROTOCOL.md`): opens the port with termios, adds and checks checksums, reads in a thread, and keeps the latest telemetry, banner, status and events. |
| `drivebase.py` | **`DriveBase`**, the interface everything above the wheels uses: `set_velocity(vx, vy, wz)`, `stop()`, `odometry()`, `status()`. `RoverBase` implements it on the link at 20 Hz, with a ramp, a speed cap, its own command timeout, and odometry that survives a board reset. |
| `simport.py` | Runs the firmware simulator (`../firmware/host/rover_sim`) behind a pseudo-terminal, so everything can be tried on the PC. |
| `gen_config.py` | `robot.toml` → `../firmware/rover_drive/config.h` (`--check` to compare). |
| `rover_cli.py` | The terminal tool: `status`, `monitor`, `teleop`, `drive`, `wheels`, `pwm`, `stop`, `clear`, `calibrate motors\|straight\|spin`, `gen-config`. Add `--sim` to use the simulator. |

Next (R6): a ROS 2 node takes `cmd_vel` → `DriveBase.set_velocity`, publishes `odom` and the `odom → base_link` TF from
`odometry()`, and gets gamepad teleop through `teleop_twist_joy`.

Tests: `../tests/` (`./check rover`).
