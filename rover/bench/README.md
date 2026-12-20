# rover/bench: bringing up the drive board

Each step is a hardware step, so each one waits for the builder's go. Do them in order, and stop at the first
surprise.

Run the commands on the Jetson, from `~/humanoid/rover` (see the deploy notes in `../README.md`). The same commands
work on the PC with `--sim` and no hardware.

## Step 1: the Mega on its own (no motors, no motor power)

1. Plug the Mega into the Jetson by USB. Check `ls /dev/ttyACM*`; a clone board with a CH340 chip shows up as
   `/dev/ttyUSB*` instead. **The lidar is already `/dev/ttyUSB0`.** Set `board.port` in `robot.toml` to match.
2. Flash it:
   `~/.local/bin/arduino-cli compile --fqbn arduino:avr:mega --upload -p /dev/ttyACM0 firmware/rover_drive`.
   arduino-cli 1.6.0 and the `arduino:avr` core are installed in the Jetson user's home folder. Over plain `ssh` that
   folder isn't on PATH, hence the full path. The first flash was done on 2026-12-13. See
   `../firmware/README.md` for the build commands.
3. Run `python3 bridge/rover_cli.py status`. The banner should say `mega`, and `fault` should be `none`.
4. Run `python3 bridge/rover_cli.py monitor --secs 5`. Telemetry should arrive about 20 times a second, with the ticks
   standing still.
5. Test the watchdog by hand. Run `arduino-cli monitor -p /dev/ttyACM0 --config 115200` and type `V 300 300`, then
   Enter. Within half a second `E WATCHDOG 5xx` should appear: one command, then silence, means stop. Type `Q`; the
   8th number is the watchdog trip count. Press Ctrl-C to leave.
6. Test the stall check. Run `python3 bridge/rover_cli.py wheels 300 300 --secs 3`. Nothing is connected, so the pwm
   column climbs to full power. About a second later the board latches `EVENT FAULT stall_left`, because full power
   with no movement is a stall. That is the check working. Run `python3 bridge/rover_cli.py clear` afterwards. Any later command that opens the port
   also restarts the board, which clears the fault too. Both checks passed on 2026-12-13: the watchdog fired after
   512 ms, and `FAULT stall_left` came about 1 s after reaching full power, then refused commands.

## Step 2: the Uno as a fake encoder (still no motors)

The Uno pretends to be the two wheel encoders. This checks the counting, the direction and the speed reading before
any motor exists. **One USB cable is enough**, because the Uno plays a fixed pattern on its own and takes its power
from the Mega.

1. With the cable in the **Uno** (and no jumper wires yet), flash the jig:

   ```bash
   ~/.local/bin/arduino-cli compile --fqbn arduino:avr:uno --upload -p /dev/ttyACM0 firmware/encoder_jig
   ```

   This was done on 2026-12-13.
2. Unplug the cable from the Uno. Run 6 jumper wires, each pin to the same pin, then plug the cable into the **Mega**.
   The picture is `pictures/jig_wiring.png`, drawn as the boards lie on the bench:

   ```
     Uno (jig)        Mega (rover)
      5V  ──────────── 5V     the Mega powers the Uno
      GND ──────────── GND
      D2  ──────────── D2     left A
      D4  ──────────── D4     left B
      D3  ──────────── D3     right A
      D5  ──────────── D5     right B
   ```

   Never connect the Uno's 5V jumper while the Uno also has its own USB cable or barrel jack in.
3. Run `python3 bench/jig_check.py`. It listens to the Mega for one full cycle of the jig's pattern:
   - +500 / -250 ticks/s for 4 s;
   - -300 / +700 for 4 s;
   - a 2 s pause.

   It then says OK or FAIL for each step.

Passed on 2026-12-13, on the first try. The Mega counted +500.8 / -250.5, then -300.5 / +701.6, then 0 / 0 ticks/s,
against the jig's +500 / -250, -300 / +700 and 0 / 0. The ~0.2% difference is the two boards' clocks disagreeing;
the Uno runs from a ceramic resonator.

With two USB cables you can drive the jig by hand instead. Leave out the 5V jumper, type `J 500 -250` into the jig's
serial port at 115200 baud, and watch `python3 bridge/rover_cli.py monitor`.

If a side reads the wrong sign, the B wire is on the wrong pin. With real motors, the sign is settled by
`calibrate motors`.

## Step 3: the motor driver, wheels OFF the ground

- **Wiring:** the picture for one motor is `pictures/motor_wiring.png` (the steps: `../../assembly/ROVER_ASSEMBLY.md`, part C); the pin table for your `driver.type` is in `../firmware/README.md`. Join the grounds: Arduino, driver
  logic and encoders. Keep the motor supply on its own switch, and make sure it never reaches the Arduino's 5 V.
- **Before power:**
  - the rover is up on a block, with the wheels free;
  - the motor-power switch is within reach and OFF;
  - `status` shows `fault none`.
- **First power:**
  1. Switch on the motor power. Nothing should move.
  2. Run `python3 bridge/rover_cli.py pwm 60 0 --secs 1`. Only the left wheel should turn, slowly.
  3. Run `python3 bridge/rover_cli.py pwm 0 60 --secs 1`. Only the right wheel should turn.
  4. Prove the stop: start `wheels 300 300 --secs 10`, then switch the motor power off. Switch it back on and press
     Ctrl-C. The stop button on A0, if fitted, gets the same check.
- **Calibrate:** run `python3 bridge/rover_cli.py calibrate motors`. It finds the deadband, the encoder direction and
  `kff`. Put its suggestions in `robot.toml`, then run `python3 bridge/gen_config.py` and reflash. A backwards encoder
  trips `FAULT reversed_…` by design; flip `driver.invert_…_encoder`.

## Step 4: on the floor

1. Run `python3 bridge/rover_cli.py calibrate straight`, then tape-measure the distance driven. This sets
   `drive.wheel_diameter_m`.
2. Run `python3 bridge/rover_cli.py calibrate spin`, then count the turns. This sets `drive.track_width_m`.
3. If forward driving turns the rover the wrong way, or one side runs backwards, fix it with `drive.left_sign` and
   `drive.right_sign`. A motor mounted mirrored needs `-1`.
4. Add each measured value to the `measured = [...]` list in `robot.toml`.
5. Run `python3 bridge/rover_cli.py teleop`: drive slowly, with the motor-power switch in reach.
