# The leash sensor

**Shelved 2026-12-25.** In the sim it added nothing to the walk (Results, below). The builder: "No leash sensor if it
doesn't add anything." The parts stay designed and checked in the CAD, but they aren't to be printed, and
`./cad/run build all` leaves them out.

2026-12-25. The builder: "give the leash a sensor ... sim and CAD any new parts". The walk trained to brace against a
leash (`PLAN.md` 2026-12-24) had to *feel* the pull through its body, the way it feels a shove. A sensor lets it
know how hard the dog pulls, and which way, the moment it happens.

## What it is

Until the robot has arms, the leash clips to the side of the pelvis, as high as the hip-yaw motors (~0.60 m up when
standing, 30 mm out from the pelvis's outboard wall, 50 mm forward of the hips). That's the nearest the robot has
to a hand at its side.

- **The pull's size:** an S-type load cell (50 kg, M6 threads) is the arm of a small swivel. The swivel turns round
  (yaw, two 608 bearings on an M8 axle) and up and down (pitch, on an M5 pin), so the cell always lines up with the
  leash and reads the tension along it. An HX711 board reads the cell (80 samples a second).
- **The pull's direction:** a magnet in the yaw axle's bolt head turns under an AS5600 magnetic angle sensor, which
  gives which way the arm points. The pitch isn't measured (the leash's angle above horizontal changes the pull's
  horizontal size by a few percent).
- **The stops:** the swivel turns 85 deg either way from straight out (the pitch pin's steel head meets an ear on
  each bracket), and the arm tips from 8 deg down to 35 deg up (a lobe on the arm root meets the carrier). A slack
  leash lets the arm rest on its down stop instead of swinging into the leg.

CAD: `cad/src/humanoid_cad/leg/leash_sensor.py`, `./cad/run build leash-sensor` -> `prints/pelvis/leash-sensor/`
(STL, STEP, previews, `P4_leash_sensor_views.png`). The build checks that it fits on the pelvis, turns between its
stops with the stops hit first, and stays clear of the hip as the hip turns (the closest part of the hip comes
36 mm from the load cell). Every part is symmetric, so the same set fits the right side.

| Part | What | Print |
|---|---|---|
| P4 x2 | bracket: a flange on the wall + a tongue with a 608 pocket; one on top, the same part upside down below | on the tongue's outer face |
| P5 | yaw carrier: turns between the brackets, holds the pitch pin | bottom down |
| P6 | arm root: on the pitch pin; the load cell screws onto it | on its side |
| P7 | nut plate, inside the pelvis wall (4 captured M4 nuts) | pockets up |
| P8 | encoder cap: holds the AS5600 2 mm over the magnet | roof down |
| P9 x3 | axle spacer (on the 608s' inner races only) | flat |

All PETG, no supports. Fitting it: lift the deck, hold P7 inside the outboard wall, clamp the two brackets on outside
(flanges meeting), drill the wall 4.5 mm through the brackets' four holes, and bolt through (4 x M4 x 16). Nothing
else on the pelvis changes.

### To buy (about $30-40)

| Part | For | ~Cost |
|---|---|---|
| S-type load cell, 50 kg, M6 threads | the pull's size | $15-25 |
| HX711 load cell amplifier board | reads it (two Pi GPIO pins) | $3 |
| AS5600 magnetic encoder board + 6 x 2.5 mm diametric magnet | the direction | $3-5 |
| 2 x 608-2RS | the yaw axle (the same bearing as the knee) | $2 |
| M8 x 50 socket head, stainless (A2: barely magnetic, kinder to the encoder) + M8 nylock | the yaw axle | $2 |
| M5 x 30 + nylock, M6 x 16 set screw, M6 eye bolt + nut | pitch pin, cell mount, leash eye | $3 |
| 4 x M4 x 16 + 4 nuts, 2 x M3 x 8 + 2 M3 inserts | mounting, the cap | (on hand) |

The CAD uses a typical 2-inch S-type's size (51 x 51 x 13 mm, `cad/src/humanoid_cad/measured.py`): measure the
cell you buy and put the numbers there. A smaller one only leaves more room.

**Wiring:** the Pi sits on the deck's left side, next to the left sensor. HX711: VCC, GND, DT and SCK to two GPIO pins.
AS5600: 3.3 V, GND, SDA, SCL (I2C). A loose loop of the cell's leads lets the swivel turn its full range.

## How the sim models it

`sim/src/humanoid/tasks/leash.py` (`LEASH_MOUNT`, `SENSOR`, `leash_sensor_obs`): the leash pulls at the swivel's
centre (the CAD's pivot, checked by a CAD test). The walk reads the sensor as the hardware would give it:
- **Stops:** past a yaw or pitch stop the arm can't line up, so the cell reads only the pull's share along the arm.
  A pull from the far side, across the robot, reads nothing.
- **Errors:** each robot gets its own gain error (±5%) and zero offset (±0.5 N), plus reading noise (0.3 N, 2 deg).
- **Dead band:** readings under 1.5 N count as zero, because the arm's direction means nothing on a slack leash.
- **Delay:** each reading is 0-20 ms old (the HX711's sample rate).

Two versions, to decide whether the direction sensor earns its place:
- **"force" (load cell + encoder):** the walk gets the pull's horizontal size and direction in the torso frame.
- **"tension" (load cell only):** the walk gets the pull's size alone.

Each training run starts from round 2's walk (`scripts/widen_actor.py`): the sensor's inputs start with zero weight,
so the walk starts out doing exactly what it did before. Its action noise is reset to 0.05, because round 2 ended
almost deterministic (0.005), and that leaves training too little room to find a use for a new input. A third run,
with the same start and the same pulls at the mount but no sensor, is the control: it shows how much the walk gains
from training at the new pull point alone. Each run is 1200 iterations at the mount (`Leash3F/T/N-Dw`): the pull
ramps from 25 to 55 N over the first 800.

## Results (2026-12-25)

**In the sim, the sensor adds nothing to bracing.** Training at the new pull point with harder pulls makes the walk
~20% stronger, and the run without a sensor gets all of that gain.

The full tables are in `sim/data/leash/leash_mount.md`, the gaits in `sim/data/leash/gait_leash3{f,n,t}.txt`. Each
cell is 12 robots (8 for lunges) from one training run, so differences of 1-2 N are noise.

| At the mount (median of the 7 directions; worst robot in brackets) | Round 2 | Round 3, size + direction | Round 3, size only | Round 3, no sensor (control) |
|---|---|---|---|---|
| Steady pull, standing | 28-30 N (11) | 30-37 N (12) | 36-38 N (9) | 36-37 N (12) |
| Steady pull, walking 0.4 m/s | 30-32 N (25) | 33-37 N (23) | 36-38 N (33) | 36 N (35) |
| Lunge still up, standing: 15 / 20 / 30 N | 62 / 50 / 12% | 100 / 25 / 0% | 75 / 38 / 12% | 100 / 62 / 0% |
| Lunge still up, walking: 15 / 20 / 30 N | 100 / 75 / 0% | 100 / 62 / 0% | 88 / 88 / 25% | 88 / 88 / 12% |
| Walks at (asked for 0.4 m/s), stride | 0.40 m/s, 35 cm | 0.41 m/s, 35 cm | 0.42 m/s, 36 cm | 0.39 m/s, 34 cm |

- **All three round 3 walks are about the same.** Each takes ~36-37 N of steady pull at the mount in most
  directions, standing or walking, against round 2's ~30 N there. The size + direction walk is a little weaker
  standing in two directions (30-33 N). Standing, a few robots of every walk fall early (9-14 N) when pulled sideways
  or from behind: at 135-180 deg for two of them, at -90 deg for the size-only walk.
- **The direction reading didn't help either.** "Size + direction" was no better than "size only", and both were no
  better than no sensor.
- **No walk gets reliably through a 30 N lunge.** Most get through 15-20 N, as round 2 did.
- **They still walk as before:** 0.39-0.42 m/s when asked for 0.4, stride 34-36 cm, ~2.2 steps/s, the feet lifting
  33-35 mm.

**Why the sensor didn't help** (guesses, not tested):
- The walk already feels the pull through its body fast enough for a pull that builds over seconds.
- 1200 iterations may be too few to learn to use a new input.
- Nothing in the reward pays for acting before the pull is felt (a lunge's first 0.1 s is where a warning would
  count).

**Decided (the builder, the same day): no sensor.** It could come back for things the walk can't feel (logging how
hard the dog pulls, telling a hand when to let go, or a walk trained on sudden lunges with a reward for reacting
early). Without it, the walk for a leash clipped at the pelvis's side is the no-sensor run (`leash3n`), which reads
nothing extra. The builder hasn't reviewed it on video yet.

**Runs** (each resumed from round 2's walk, widened by `scripts/widen_actor.py`):
- Size + direction: `logs/rsl_rl/v3_rs01_leash/2026-12-25_17-40-47_leash3f/model_3498.pt`.
- No sensor (control): `2026-12-25_18-15-00_leash3n/model_3498.pt`.
- Size only: `2026-12-25_19-07-46_leash3t/model_3498.pt`. The session died at iteration ~2880, so it was resumed
  from `2026-12-25_18-49-13_leash3t/model_2800.pt`.
