# Rover: assembly, first round (on wall power)

The Layer 3 rover (`../rover/`): Jetson on top, Arduino Mega under it, two wheel motors on BTS7960 drivers. The design
and the reasons are in `../rover/DESIGN.md`; the parts, their inserts and screws in `../prints/rover/README.md`;
the bring-up commands in `../rover/bench/README.md`.

**First round = wall power** (the builder, 2026-12-16): the Jetson on its own adapter, the motors on the 12 V 3 A
adapter plugged into a switched power strip (that switch is the motor stop). The battery comes later.

## What talks to what

```
  wall --> Jetson adapter --> JETSON --USB--> lidar, stereo camera, mic array
                                  |
                                  +--USB--> ARDUINO MEGA --jumpers--> BTS7960 driver --> wheel motor
                                                 ^                          ^            (2 thick wires)
                                                 +---- encoder wires -------+-- 4 thin wires from the motor
  wall --> switched strip --> 12 V 3 A adapter ---------------------------> B+ / B- on the driver
```

- **The motors are wired to the Mega, never the Jetson.** The Jetson only sends speed commands over the Mega's USB
  cable, and the Mega takes its power from that cable.
- **The motor's 12 V never touches the Mega, the Jetson or their 5 V.** Only the driver's B+/B- and M+/M- carry it.
- The Jetson case's three buttons wire to the Jetson's 40-pin header: that is `JETSON_CASE_ASSEMBLY.md`.

## Order

| Part | What | Powered? |
|---|---|---|
| A | The Jetson case: inserts, buttons, close it | the button checks use a phone charger |
| B | The top half: Jetson case and Mega on V2, lidar and mic array on V3, camera on V4 | no |
| C | One wheel motor on the bench: meter checks, wiring, reflash, first spin | C3, C4: each on the builder's go |
| D | V1, the drive deck: fit check now, the second V1 later | no |

## A. The Jetson case

Follow `JETSON_CASE_ASSEMBLY.md`: 8 inserts, the board in X1, close X2 with 4 x M3x16. **Soldering:** the buttons'
wires are joined to jumpers, the 10k resistors and the splices with solder and heat-shrink (that guide's
"Connections"); nothing is ever soldered to the Jetson. If the buttons aren't ready, close the case without them and
open it again later.

## B. The top half (V2, V3, V4)

Inserts first (M3, 6 mm, the same tip as always):

- V2: 4 in the corner standoffs for the Mega (on the underside). The IMU's 4 M2.5 wait for the IMU.
- V3: 4 in the leg ends, 2 in the camera tab's angled face.

Then, with V2 off the rover (every screw below goes in from V2's underside):

1. **Jetson case on V2:** ports to the rear (the 16 mm STOP hole is at the rear right). 4 x M3x16 up through V2 into
   the inserts in the small holes of X2's underside.
2. **Mega under V2:** component side down, its USB end to the right. 4 x M3x6 into the standoffs.
3. **V3:** the lidar on top with 4 x M2.5x6 up into it (no longer: its threads are 4 mm deep), its cable to the rear.
   The mic array sits in the cup behind it, plugs to the rear, held by a few dots of double-sided tape. Stand V3's
   legs over the Jetson case on V2 and fix them with 4 x M3x10 up from under V2.
4. **V4:** the camera's top 2 holes take M2x8 self-tapping screws from the front; its bottom 2 holes slip over the
   pins. V4 onto V3's tab with 2 x M3x8. A right-angle USB-C plug keeps the cable out of the pictures.
5. **USB:** lidar, camera, mic array and Mega into the Jetson's 4 USB-A ports. The IMU and the hub come later.

V2 goes onto V1's pillars (4 x M3x10 down through V2) only once V1 is the one that stays: see D.

## C. One wheel motor on the bench

One motor is enough to prove the wiring, the driver and the encoder. It lies on the table in its kit bracket, out of
the rover, with the wheel off the table edge (or the wheel taken off). The pins are the left side's; the second motor
later takes the right side's (`../rover/firmware/README.md`).

### C1. Meter checks (nothing powered, nothing connected)

The cable, in plug order: **white, blue, green, yellow, black, red.** The board's two outer pins go to the motor's
tabs, so **white + red are the motor**. Red and black are not the motor pair: 12 V across them would destroy the
encoder. The other four are expected to be blue = encoder 5 V, black = encoder ground, yellow and green = the two
signals (one seller's manual). The meter proves it:

Strip about 5 mm off each thin wire, twist the strands, keep the ends apart, and plug the cable into the motor.

| Probes | Good reading |
|---|---|
| white - red | a few ohms up to about 20, jumping a little as the wheel turns (the motor winding) |
| white - black | much higher, or OL |
| blue - yellow | about 10k (the encoder's pull-up) |
| blue - green | about 10k |
| the hollow-looking joint on the board (second from one end) - blue, then black | close to 0 on one of them; steady while the plug is wiggled |

Anything else: stop and send a photo.

### C2. Wire it

The picture: [`../rover/bench/pictures/motor_wiring.png`](../rover/bench/pictures/motor_wiring.png). Where the Mega's
pins sit: [`../rover/bench/pictures/jig_wiring.png`](../rover/bench/pictures/jig_wiring.png).

![motor wiring](../rover/bench/pictures/motor_wiring.png)

**No soldering on this side.** You need:

- one BTS7960;
- jumper wires: female on the driver's pins, male into the Mega (a female-female and a male-male pushed together
  make one);
- 4 WAGO 221 lever nuts: one shared by all the 5 V wires, one each for the encoder's green, yellow and black;
- the 12 V 3 A adapter and a barrel-to-screw-terminal adapter;
- a small flat screwdriver for the driver's screw terminals.

The motor's thin wires are thinner than the lever nuts are made for. Strip 10 mm, fold the bare end back on itself,
push it fully in, close the lever and tug it. Do the same with the jumpers cut in half.

Wire in this order, with the adapter **unplugged** and the strip off:

1. **Mega to driver:** D9 to RPWM, D10 to LPWM, a Mega GND to the driver's GND.
2. **5 V lever nut:** the Mega's 5V, the driver's VCC, R_EN and L_EN, and the encoder's blue. The driver's R_IS and
   L_IS stay empty.
3. **Encoder:** green to D4, yellow to D2, black to a Mega GND, each through its own lever nut and half a jumper.
4. **Motor:** red into M+, white into M-. Which way round only sets the turning direction, and the software fixes
   that.
5. **Motor power:** check the barrel adapter's + with the meter first (adapter plugged in, DC volts, red probe on +:
   about +12). Unplug it, then + into B+ and - into B-.
6. Take a photo of the whole thing before any power.

### C3. Reflash the Mega (on the builder's go)

The measured 68 mm wheel changed the Mega's settings (`rover_drive/config.h`, 2026-12-17), so it gets the new
firmware once. Motor power stays off. From the PC, copy the rover folder to the Jetson, then flash from it:

```bash
rsync -a --exclude build/ --exclude __pycache__/ ~/humanoid/rover/ jetson:~/humanoid/rover/
ssh jetson 'cd ~/humanoid/rover && ~/.local/bin/arduino-cli compile --fqbn arduino:avr:mega --upload -p /dev/ttyACM0 firmware/rover_drive'
ssh jetson 'cd ~/humanoid/rover && python3 bridge/rover_cli.py status'    # banner "mega", fault none
```

### C4. First spin (bench step 3, on the builder's go)

1. The wheel is free, hands are clear, the strip is in reach. `status` shows fault none.
2. Switch the strip on. Nothing should move.
3. `python3 bridge/rover_cli.py pwm 60 0 --secs 1`: the motor turns slowly for a second.
4. `python3 bridge/rover_cli.py monitor --secs 5` while turning the wheel by hand (strip off): the left ticks count.
5. Prove the stop: start `python3 bridge/rover_cli.py wheels 300 0 --secs 10`, switch the strip off: the wheel
   stops, and about a second later the board latches `FAULT stall_left` (full power, no movement: the check
   working). Ctrl-C, then `python3 bridge/rover_cli.py clear`.

Commands for both wheels (`wheels 300 300`, `calibrate motors`) wait for the second motor: with one side empty, the
board sees full power and no movement there, and latches a stall fault by design.

## D. V1, the drive deck

The printed V1 is the fit check. It was printed before the measurements, so:

- **the driver posts are 43 mm apart, the boards' holes 40:** the drivers won't screw down. Leave the 8 post
  inserts out; for now the drivers sit loose or on double-sided tape;
- the battery bay was drawn for the listing's size: the pack is measured when it arrives.

**Fit check, with the wheel, coupling and the kit's bracket off:**

1. Lay the motor in a cradle with the shaft through the round hole.
2. Do the two screw holes line up with the gearbox's (drawn 17 mm apart)? Does the raised ring around the shaft go into
   its hole? Does the gearbox sit down without forcing?
3. Does the plug, which comes out sideways, clear the driver posts nearest the middle?
4. Put the coupling and wheel back on and turn it by hand: the coupling sat tight against the kit's bracket, and V1's
   wall is thicker (4 mm). If it rubs, slide the coupling out about 2 mm on the shaft, as long as its set screw still
   grips.

Send a photo and the answers: the second V1 takes them, the BTS7960's 40 mm holes, the battery's real size and the
mounts for the motor fuse and switch.
