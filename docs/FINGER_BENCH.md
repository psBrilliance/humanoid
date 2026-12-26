# The first finger, on the bench

2026-12-25. The builder picked "First finger + test stand" to design while the leash walks trained. It is
`docs/HAND_OPTIONS.md`'s next step 3: the sims' winner as parts to print, then bench it (step 4). The sim's finger
becomes a real one, so the numbers the sim guessed (cord friction, springs, grip) can be measured.

## What it is

- **The finger:** human index finger size, the sim's finger (`sim/src/humanoid/hand/finger.py`; a test checks the
  numbers match).
  - Phalanges 45 / 26 / 22 mm, 17 mm wide, ~20 mm thick at the knuckle.
  - It bends 90 / 100 / 80 deg at the knuckle (MCP), middle (PIP) and end (DIP) joints.
- **One cord closes it:** 1 mm Dyneema, pulled with moment arms 8 / 6.5 / 4.5 mm at the three joints. It comes off our
  spiral spool on an MG996R: the spool's radius goes from 15 mm (finger open, fast) to 5 mm (gripping, strong) over
  the servo's 180 deg.
- **Elastics open it**, over the back of each joint. Their preload makes the knuckle swing first and the outer joints
  wrap after it. That closing order is worth 30 N vs 18 N in the sim.
- **The fingertip** has a closed pocket for a small 3-axis magnetic (Hall) sensor board. A silicone pad cast over it
  carries a 2 x 1 mm magnet, so the board reads the pad being pressed and pushed sideways (a slip starting). Its
  wires leave by the side.
- **The stand** holds the finger the way the hand will:
  - a palm block, with the knuckle and the cord's 90 deg bend (where the wrist will be);
  - the MG996R, under the spool;
  - the sim's 30 mm bar (a leash handle) and its fixed thumb.
- **Finger axes vertical:** the stand puts the joints' axes upright, so the finger curls flat over the bench. Gravity
  doesn't bend it, as in the sim (which has none).

CAD: `cad/src/humanoid_cad/hand/finger.py`. Build with `./cad/run build finger`. It writes:

- `prints/hand/index-finger/`: G1-G5, the finger, and the picture `G_finger_views.png`.
- `prints/test-rigs/finger-stand/`: G6-G10, the stand.

## The build checks it

The build sweeps each joint from straight to its stop:

- It meets its stops at 0 and at the sim's 90 / 100 / 80 deg, and the stops are the first thing that touches.
- In between, the links keep 0.30 mm apart.
- The cord and the three elastics run clear of the plastic at 27 poses. Modelled as 0.7 mm lines, they come no closer
  than the bottom of their grooves.
- The open finger clears the stand by 4.7 mm.
- The spool's cord arm is within 0.08 mm of the sim's at every servo angle. Where the cord leaves the palm it swings
  only -6 to +5 deg from straight up.

Closing on the bar knuckle first (the sim's order):

- The knuckle stops on the bar at 56 deg.
- The middle joint goes to its stop (100 deg).
- The tip meets the bar at 22 deg, 14 mm short of the thumb.

## How the joints work

Each joint is a 3 x 16 mm steel dowel:

- It turns in a **tongue**: the middle 10.6 mm of one link.
- It is pressed into **two cheeks** on the other link.
- Which link has the tongue alternates (the proximal phalanx has both of its own joints' tongues; the distal has the
  DIP's). So every phalanx prints as **two halves split down the middle**, without supports:
  - tongue-ends print mid-face down;
  - cheek-ends print outer face down.

The two links meet face to face at both stops:

- on the back when straight;
- along a V through the pin on the palm side at full bend.

The cord rides a groove round each tongue at the sim's moment arm, so the arm stays the same at any angle. The
elastic rides the same groove on the back.

**Where the cord rubs.** Friction is the cord pressing where it bends. A straight channel costs almost nothing. This
cord bends in two kinds of place:

- **The palm's 90 deg bend** (the wrist's stand-in): lined with **PTFE tube** (2 x 3 mm), the decided lining
  (`HAND_OPTIONS.md`, 2026-12-24).
- **The joints**, where the cord wraps each tongue's groove. A tube can't bend round a 4.5-8 mm groove. Line the groove
  with **PTFE tape** (0.1 mm skived, adhesive-backed), or leave it bare. Comparing the two is one of the bench
  measurements.

## Parts

| Part | What | Material | Print |
|---|---|---|---|
| G1a / G1b | proximal phalanx, top / bottom half (the MCP's and PIP's tongues) | PETG | mid-face down |
| G2a / G2b | middle phalanx (the PIP's and DIP's cheeks; the two elastic pinch screws) | PETG | outer face down |
| G3a / G3b | distal phalanx: the sensor's pocket, the cord's knot, the silicone's recess | PETG | mid-face down |
| G4a / G4b | pads for the proximal and middle phalanges' palm faces (glued) | TPU 95A | flat |
| G5 | casting dam for the fingertip's silicone | PETG | flat |
| G6a / G6b | palm block, top / bottom (the knuckle's cheeks, the PTFE bend, the MCP elastic's pinch); G6b is the pedestal | PETG | top down / foot down |
| G6c | palm pad | TPU 95A | flat |
| G7 | spiral spool on the MG996R's round horn | PETG | bottom down |
| G8 | base plate, 198 x 135 mm, with the servo's two pillars | PETG | flat |
| G9a / G9b | thumb post (removable) / its TPU sleeve | PETG / TPU | standing (G9a on its top) |
| G10 | the 30 mm bar to grip, free on the base | PETG | standing |

The finger is ~23 cm^3 of PETG (under 30 g solid, less with infill).

## What to buy

| Item | For | Qty |
|---|---|---|
| Steel dowel pins, 3 x 16 mm | the three joints | 3 (a pack) |
| Dyneema (UHMWPE) braid, 1.0 mm | the cord | 1 m |
| Round elastic cord, 1 mm | the three return springs | 1 m |
| PTFE tube, 2 mm ID x 3 mm OD | the palm's bend | 60 mm |
| PTFE tape, 0.1 mm skived, adhesive-backed (optional) | lining the joints' grooves | a short roll |
| M2 x 10 pan-head self-tapping screws | halves (4) + elastic pinches (3) | 7 |
| M3 heat-set inserts (the leg's size) + M3 x 25 socket, M3 x 12 countersunk | palm block halves; palm block to base | 4 + 2 + 2 |
| M4 heat-set inserts + M4 x 10 socket, M4 x 12 countersunk | the servo's tabs; the thumb post | 5 + 4 + 1 |
| TMAG5273 3D Hall sensor module, I2C (Amazon; 20 x 15 x 3 mm) | testing the magnet-in-silicone pad on the bench (too big for the fingertip) | 1 |
| Neodymium magnet, ~2 x 1 mm disc | in the fingertip's silicone | 1 (a pack) |
| Silicone, Shore ~20A, pourable | the fingertip pad | small kit |
| A luggage scale (hook, 0.1 N steps if possible) | grip and cord tension | 1 |
| Servo tester (knob, 3-pin servo plug) | driving the MG996R by hand: the simplest start | 1 |
| PCA9685 16-channel servo board (I2C) | driving it from the Pi: repeatable sweeps and logging (optional at first) | 1 |
| DC power supply, 5-6 V, 3 A or more (an adjustable bench supply, or a 6 V 3-5 A adapter) | the servo's power: it can draw 2+ A stalled on a grip, more than USB or the Pi's 5 V pin gives | 1 |
| Inline DC current meter (or the bench supply's own readout) | the current while holding (bench plan 6) | 1 |
| Servo extension lead, 3-pin | reaching the servo on the stand | 1 |

**The fingertip's own sensor board is still to be decided** (the builder, 2026-12-25). Every ready-made module is
too big for a human-size fingertip; the recommendation is a TMAG5273 chip on a ~10 x 7.6 mm adapter board
(`docs/HAND_OPTIONS.md`). The finger can be benched without it, its pocket empty: only the distal halves (G3a/G3b)
need reprinting once the board is chosen.

The pocket is drawn for a 10 x 8 x 2.6 mm board. Measure the one you choose first. Set
`fingertip_board.*` in `cad/src/humanoid_cad/measured.py` and rebuild, and the pocket follows. The tip has room for
about 11 x 9 mm. The MG996R's sizes in `measured.py` are nominal, from its datasheet drawing (the build lists them as
unmeasured): measure the one you'll use, especially the horn's height.

## Putting it together

1. **Inserts:**
   - Two M3 inserts in G6b's top face and two in its foot.
   - Four M4 inserts in G8's pillars.
   - One M4 insert in G9a's foot.
2. **Palm block:**
   - Lay the PTFE tube in G6b's half-channel round the bend.
   - Close G6a over it with 2 x M3 x 25.
   - Bolt the block to G8 from below with 2 x M3 x 12 countersunk.
3. **Servo:** onto the pillars with 4 x M4 x 10.
   - Set it to the end of its travel that has the finger open.
   - Fit the round horn, then G7 on the horn: the horn's centre screw, then drill 1.5 mm through two of the horn's
     holes into the spool and add two small self-tappers.
4. **Finger:**
   - For each joint, press a dowel into one cheek half, put the tongue on it, and close the other half.
   - Lay the cord in the channels from the tip back. Its knot goes in the distal's pocket; tie it before closing G3.
   - Lay the board in its pocket (chip down, toward the palm), wires out of G3b's side hole.
   - Close each phalanx's halves with M2 x 10.
5. **Elastics:**
   - Knot one end on the back (MCP: in G1 at its first hole; PIP: G1's second; DIP: G3).
   - Thread each through its channel and over the joint.
   - Pinch the other end with the M2 screw (MCP: G6; PIP and DIP: G2), after pulling it through to the preload below.
6. **Cord to the spool:** through the palm's bend and out of the top, onto the spool's groove. Its knot goes in the
   spool's well; tension it with the finger straight.
7. **Fingertip pad:**
   - Tape G5 round the recess on the tip's palm face.
   - Pour the silicone halfway, lay the magnet in the middle, and top up.
   - Peel G5 off when cured.
8. **Pads:** glue the TPU pads on (CA), and put G9 and G10 in place.

**The elastics' preload** (the sim's springs; set them by pulling each elastic through before pinching it):

| Joint | Rate at the elastic | Preload (straight) | Free length knot to pinch | So the elastic should pull, at twice its length |
|---|---|---|---|---|
| MCP | 0.16 N/mm | none | 33 mm | ~5 N |
| PIP | 0.36 N/mm | 3.1 N | 20 mm | ~7 N |
| DIP | 0.49 N/mm | 2.7 N | 16 mm | ~8 N |

1 mm round elastic varies a lot. Hang a known weight on a measured length and check yours before you trust these. If
it's weaker, the finger still works; it opens more slowly, and the closing order is what to watch.

## The bench plan (step 4)

Measure these, and put each number into the sim (`sim/src/humanoid/hand/finger.py`, `hand.py`) in place of its guess:

1. **Range and return:** each joint to its stops by hand; the elastics bring it back straight.
2. **Closing order:** sweep the servo slowly with nothing to grip and film it. The knuckle should go first, then the
   middle and the end joints.
3. **Cord travel:** mark the cord and measure how far it moves for each 30 deg of servo, against the spiral's
   15 -> 5 mm.
4. **Grip on the bar:** close on G10 with the thumb in. Tie a cord bridle through the bar's two holes to the luggage
   scale and pull until the bar slips. Pull along the finger, across it, and away from the palm.
   - The sim (one finger, the same MG996R, no friction) holds 40 N.
   - With PTFE in the bend and bare joints, expect less.
5. **Friction:** with the finger locked straight, measure the cord tension at the tip (the scale on the cord, before
   the knot) against what the servo pulls (its current, or a second scale in place of the spool). Do it once with the
   joints' grooves bare and once with PTFE tape. That gives the real mu where the sim guessed 0.1 (PTFE) and 0.25
   (bare).
6. **Current while holding:** a USB/bench meter on the servo's supply while it holds a 20 N pull (the sim's walking
   dog).
7. **A yank:** a sharp tug on the scale. Does the grip hold, does the cord stretch, does anything give?
8. **The fingertip sensor:** its reading against the scale, pressing straight in and pushing sideways, and whether it
   sees the bar start to slip before it goes.
