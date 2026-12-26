# The face

2026-12-26. The builder asked for face options (a TV or monitor, a plain robot head, silicone skin on servos, a
Tesla-style helmet). They picked a visor with LED eyes: "let's start with something small. I think option 2 is a quick
and easy win for now." It is cheap, it has no moving parts to break in a fall, and it can show what the robot is
doing (looking, happy, asleep) from across a room.

## What it is

A printed head, 190 wide, 140 tall and 110 deep (mm). Behind a printed visor sits a **64 x 32 RGB LED panel** with
2.5 mm pixels. An **Adafruit MatrixPortal S3** plugs onto the panel's back and draws two eyes. They blink, glance
around and change mood (neutral, happy, sad, angry, sleepy, surprised) and colour. For now the head stands on a
camera tripod (a 1/4-20 nut underneath). Four M3 inserts beside the nut are for a neck, later.

| Part | What | Print | g |
|---|---|---|---|
| N1 head front | the window; the pocket the visor and panel sit in; 4 bosses for the retainer; the tripod nut and the neck's 4 inserts underneath; 4 tabs and a lip where the back cap meets it | face down | 174 |
| N2 visor | a 1.2 mm plate the eyes shine through, and a 4 mm rim behind it that holds the LEDs off it, so the dots blur into shapes | plate down, translucent PETG, 100% infill | 29 |
| N3 panel retainer | a frame that presses the panel's 4 corners into the pocket (its connectors, mid-edge, stay clear) | flat | 9 |
| N4 back cap | vents, a slot for the USB-C cable; screws to N1 through 4 holes in its back | back down | 136 |

All PETG, 4 walls, 15% gyroid (the visor: 100%). The head weighs about 500 g with the panel and the board.

**The visor's colour:** translucent smoke or translucent black looks like a dark visor, with the eyes glowing
through. Natural (clear) PETG works too; the panel's black face then shows behind it.

CAD: `cad/src/humanoid_cad/head/face.py`. Build with `./cad/run build face`. It writes to `prints/head/`:

- N1-N4 (STL and STEP).
- `N_face_views.png`: the head with its eyes lit, and taken apart from behind.
- `N_face_moods.png`: every mood the firmware draws, on the panel's real pixels.
- `N_face_eyes.gif`: 12 s of the eyes left alone (blinks, glances, a mood change).

The firmware is in `face/`: `code.py` (the MatrixPortal's main program), `eyes.py` (what to draw, frame by frame),
`preview.py` (the pictures above, on a PC) and `test_eyes.py` (`./check face`).

## What to buy

| Item | Qty | About | Notes |
|---|---|---|---|
| Adafruit 64x32 RGB LED Matrix, 2.5 mm pitch (product 5036) | 1 | $45 | 160 x 80 x 14.7 mm, 176 g; comes with its ribbon cable and power cable |
| Adafruit MatrixPortal S3 (product 5778) | 1 | $20 | plugs straight onto the panel; comes with no panel and no power supply |
| USB-C power supply, 5 V 3 A, and a USB-C data cable | 1 | $10-15 | a phone charger that gives 5 V 3 A is fine (the eyes draw well under 1 A; see below) |
| 1/4-20 hex nut | 1 | <$1 | any hardware store (7/16 in across flats) |
| M3 heat-set inserts | 12 | | 4 in the bosses, 4 in the tabs, 4 underneath for the neck |
| M3 x 8 socket head | 4 | | the retainer |
| M3 x 10 socket head | 4 | | the back cap |
| a small camera tripod | 1 | $10-15 | anything with a 1/4-20 screw; for the desk until the head has a neck |
| translucent PETG (smoke or black) | ~30 g | | optional: natural works too |

About $75-90 in all, less whatever is already on hand.

**Power:** the whole panel lit white draws about 4 A. The eyes light about a third of it, in one or two colours, at
60% brightness (`BRIGHTNESS` in `code.py`): about 0.5 A in cyan, 0.65 A in white. The MatrixPortal passes its
USB-C power on to the panel through its screw terminals, so one USB-C supply runs both.

## Putting it together

1. **Inserts in N1:** 4 in the bosses round the pocket (from inside, behind the pocket), 4 in the tabs at the split,
   4 underneath.
2. **The nut:** drop the 1/4-20 nut into the hex pocket inside the bottom.
3. **The visor:** in from behind, plate first, into the pocket. Its rim faces back.
4. **The panel:** in after it, LEDs facing the visor. Arrows on the panel's back show which way the data runs; the
   input is where they start. Plug the MatrixPortal onto the input connector. Screw the panel's power cable to the
   MatrixPortal's terminals: red to +5V, black to GND.
5. **The retainer N3** over the panel's back: 4 x M3 x 8 into the bosses. Snug, not hard: it only holds the panel
   still.
6. **The cable:** USB-C in through the slot in N4's bottom, into the MatrixPortal.
7. **The back cap N4:** its rim's step goes over N1's lip. 4 x M3 x 10 go in through the 4 holes in its back, with a
   2.5 mm hex key (60 mm reach).
8. Screw the head onto the tripod.

## The firmware

1. Put CircuitPython 9 (or later) on the MatrixPortal S3, following Adafruit's guide for it (double-press its reset
   button, then copy the `.uf2` from circuitpython.org onto the drive that shows up).
2. Copy `face/code.py` and `face/eyes.py` onto the `CIRCUITPY` drive. The eyes start on their own; they need no
   extra libraries.
3. **Colours:** Adafruit's panel has green and blue swapped, so `SWAP_GB = True` in `code.py`. Type `colour green`
   (below): if it shows blue, set it to `False`. Cyan, the default, looks the same either way.
4. **Upside down?** If the eyes show upside down (the panel went in the other way up), set `ROTATION = 180`.

**Commands**, on the board's USB serial console (Mu Editor's Serial button, or PuTTY on its COM port):

| Command | Does |
|---|---|
| `look X Y` | look that way, X and Y from -1 to 1 (`look 1 0`: to the robot's left); holds 5 s, then wanders again |
| `look` | back to wandering |
| `mood neutral` / `happy` / `sad` / `angry` / `sleepy` / `surprised` | changes mood, mid-blink |
| `colour cyan` / `white` / `amber` / `green` / `red` / `pink`, or `colour R,G,B` | the eyes' colour |
| `blink` | blink now |
| `auto off` / `auto on` | stop or start the blinking and glancing |
| `sleep` / `wake` | eyes down to a thin line, or open again |
| `help` | lists these |

Left alone, the eyes blink every 2-6 s (sometimes twice) and glance somewhere new every 1-4 s. Later the Jetson
can send the same commands over USB to show what the robot is doing, for example `mood happy` when it sees the dog.

**On the PC:** `./cad/run python face/preview.py` redraws `N_face_moods.png` and `N_face_eyes.gif` (or give it a
folder). `./check face` runs the eyes' tests: every mood and glance stays inside the window, the eyes mirror each
other, blinks close and reopen, the idle wander, the commands, and that `code.py` and `eyes.py` import only what
CircuitPython has.

## What the build checks

`./cad/run build face` (all OK on 2026-12-26):

- **The window shows what the firmware draws.** The window is 152 x 72 mm and shows pixels x 2-61, y 2-29 whole.
  `eyes.py` keeps every eye inside those (`VISIBLE`); the build fails if the two ever disagree.
- **The stack fits.** The visor (1.2 mm), the gap (4 mm) and the panel (14.7 mm) are 19.9 mm deep in the pocket,
  with 0.3 mm round the panel.
- **Nothing overlaps.** N1-N4, the panel, the MatrixPortal and the nut.
- **The MatrixPortal has room.** Wherever along the panel its input connector is (its middle within 46 mm of the
  panel's), the board stays 2.8 mm from N1 and N3, and 19 mm from the back cap.
- **The retainer** clears the shell by 4.8 mm. Each of its corner pads presses 44 mm² of the panel.
- **Screws:** the back cap's go 5 mm into N1's inserts, and so do the retainer's.
- **The tripod's screw** (about 5.5 mm long) gets 4.3 mm of the nut (3.4 threads).
- **Weight:** about 500 g, its centre of mass 6 mm behind the mount and 72 mm up.
- **Printing:** every part fits the bed and prints without supports (the mount's pad has a 45 deg face toward the
  front for that). N1 and N4 carry their part numbers inside, on the wall's inner face. The visor and the retainer
  are too thin for text: mark them by hand if you want to.

The panel's and the MatrixPortal's sizes are from their listings. The build flags them as unmeasured until they're
measured (`cad/src/humanoid_cad/measured.py`).

## Not yet

- **A neck.** The 4 M3 inserts under the head (24 mm square) are for it. Nothing is designed yet.
- **On the robot.** The legs have no torso yet: the head waits on its tripod.
- **A camera and the lidar.** ARCHITECTURE.md puts the lidar on top and the stereo camera angled down. The head has
  44 mm of chin below the window and 24 mm of forehead above it, room to add them later.
- **The Jetson sending moods.** The serial commands are ready for it; nothing sends them yet.
