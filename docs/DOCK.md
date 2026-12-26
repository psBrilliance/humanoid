# The dock

2026-12-26. The builder asked for a stand for the two legs: "It needs to be held somewhere when it's powered off.
Ideally it would be nice if it could do this on its own." Of the options, they picked a dock the robot backs into,
printed where it can be ("3D printing is preferred"; aluminium only if it comes pre-cut). They asked for both
versions: one on a wall and one that stands on its own.

**Decided (the builder, 2026-12-26):** the wall version stays all printed, and the free stand stays aluminium (a printed
one would be a braced frame of ~4-5 kg of PETG: "a fair trade"). The builder will probably build the wall version.
The pins stay M8: M6 would carry today's robot (about 4x margin at the peak, by hand calculation), but the robot will
keep getting heavier.

## What it is

- **On the robot: P10**, a printed bracket on the pelvis's back wall. It carries two M8 pins, 100 mm apart. Each pin
  is an M8 x 45 bolt with a printed sleeve (B7) and a 24 mm fender washer under its head.
- **The cradle B1** has two windows the washers pass through. Below each window, a V leads down into a slot that
  fits the sleeve.
- **The arm B3** holds the cradle 288 mm out from what it's bolted to.
- **Wall version:** the arm bolts to a wall plate (B4), screwed to a stud.
- **Free-standing version:** the arm bolts to two crossbars of a frame made of pre-cut 2040 aluminium extrusion.
  The extrusion's joints are printed: gussets B5 and corner brackets B6.
- **Keeper pins B2** lock the pins in their slots, for walking in the air.

The robot's feet stay on the floor when it's docked. The pins carry its weight, so it can't sit down or tip over
when it's powered off.

CAD: `cad/src/humanoid_cad/leg/dock.py`. Build with `./cad/run build dock`. It writes:

- `prints/pelvis/`: P10.
- `prints/dock/`: B1, B2, B3, B4, B7 and the picture `B_dock_views.png`.
- `prints/dock/free-stand/`: B5 and B6, and the picture `B_dock_free_stand.png`: the free stand as built (the
  2040s with their slots, every gusset and corner bracket), from the front, from behind and with the robot docked.

## How it docks

1. The robot backs up to the dock standing a little taller than usual: hips 475 mm off the floor (it stands at 470),
   knees bent 22.5 deg.
2. The washers pass through the cradle's windows (42 x 36 mm). It may be 8 mm off sideways and 5 mm off in height,
   plus a 4 mm chamfer round each window. It may stop up to 13 mm short of touching the cradle.
3. It bends its knees: the hips drop 36.5 mm, to 438.5 mm off the floor. That's a 53.6 deg knee bend; walking bends
   them to 59 deg.
   - The sleeves slide down the V into the slots.
   - A 21 deg ramp behind each window pushes the washer back, which draws the robot onto the cradle. Seated, the
     washers sit 1 mm off the cradle's back.
4. Power off. The pins hold the pelvis and the feet rest on the floor.
5. To leave: stand up 36.5 mm (the sleeves rise out of the slots) and step forward.

**Not done yet: the robot can't do this on its own.** It needs:

- the walk trained in the sim to back in to within 8 mm;
- a way to find the dock, for example an AprilTag marker on the cradle for the camera.

Until it can, dock it by hand: stand it with its pins in the windows, then let it down. Charging contacts on the
cradle could come later.

## Walking in the air

- Bolt the arm 125 mm higher:
  - On the wall plate, use its upper four inserts.
  - On the free stand, slide both crossbars up 125 mm.
- The feet then hang 80 mm off the floor with the legs straight.
- Lift the robot on by hand: pins through the windows, then down into the slots. Push a keeper pin in from each side
  edge of the cradle, over the sleeves. Pull them before lifting it off.

## Which version

| | Wall | Free-standing |
|---|---|---|
| Needs | a stud (or a plywood panel screwed to two) | floor space about 800 x 540 mm |
| Printed | P10, B1, B2, B3, B4, B7 | P10, B1, B2, B3, B5, B6, B7 |
| Bought | screws, 9 M5 inserts | screws, 3 M5 inserts, 7 pieces of 2040, 76 T-nuts, ~5 kg of sandbags |
| Weight | the wall takes it | 5.1 kg (4.0 kg of it aluminium) |
| Sags at the robot (15 kg) | 1 mm (the arm) | 6.3 mm (the arm 1, the frame 5.3) |
| Also | nothing on the floor | can be moved |

**Why the free stand's frame is aluminium:** it has to carry the robot 288 mm out from the uprights without much sway.
Printed PETG beams as stiff as the 2040s would be 100 mm square boxes with 5.5 mm walls, about 12.4 kg of filament.
The 2040s come pre-cut, so it's still "out of the box".

## Parts

| Part | What | Qty | Prints |
|---|---|---|---|
| P10 | dock bracket, on the pelvis's back | 1 | back face down |
| B7 | pin sleeve, 16 OD x 23 | 2 | standing, 100% infill |
| B1 | cradle | 1 | front face down |
| B2 | keeper pin | 2 | flat side down, 100% infill |
| B3 | arm, 288 long x 224 tall | 1 | on its side |
| B4 | wall plate, 349 tall (wall version) | 1 | back face down, corner to corner on the bed |
| B5 | gusset, an upright onto its rail (free stand) | 4 | flat |
| B6 | corner bracket (free stand) | 10 | with the L on the bed |

All PETG, 4 walls, 30% gyroid unless the table says otherwise. Every part fits the 300 mm bed and prints without
supports. B4 is 349 mm tall, so it goes corner to corner.

## What to buy

Both versions:

| Item | For | Qty |
|---|---|---|
| M8 x 45 socket head (ISO 4762) | the two pins | 2 |
| M8 nyloc nut (DIN 985) | the pins, in P10's front pocket | 2 |
| M8 fender washer, 24 x 2 (DIN 9021) | under each pin's head | 2 |
| M4 x 20 countersunk (ISO 10642) | P10 onto the pelvis's 4 back inserts | 4 |
| M5 heat-set inserts (10 mm long) | the arm's post (3); the wall plate (6) | 3 or 9 |
| M5 x 30 countersunk | the cradle onto the arm | 3 |

Wall version:

| Item | For | Qty |
|---|---|---|
| M5 x 20 socket head | the arm onto the wall plate | 4 |
| 5 mm (#10) x 75 mm countersunk wood screws | the wall plate into a stud | 4 |

Free-standing version:

| Item | For | Qty |
|---|---|---|
| 2040 aluminium extrusion (20-series, 6 mm slot), pre-cut, square ends: 800 mm | uprights (2), floor rails (2) | 4 |
| the same, 500 mm | crossbars (2), rear bar (1) | 3 |
| M5 drop-in T-nuts for 20-series slot 6 (hammer-head or roll-in) | everything bolted to the frame | 76 (a pack of 100) |
| M5 x 12 button head | the gussets | 32 |
| M5 x 10 button head | the corner brackets | 40 |
| M5 x 16 socket head | the arm onto the crossbars | 4 |

These are on Robot Lab's BOM (`/plan/bom/`, under "Body & first steps"; the free stand's as "maybe").
Measure the fender washers when they come. The windows are sized for 24 mm across (`measured.py`,
`m8_fender_washer.outer_d`); a bigger washer needs that number changed and a rebuild.

## Putting it together

**P10 on the robot:**

1. Screw P10 onto the pelvis's back wall: 4 x M4 x 20 countersunk into the inserts already there (the ones marked
   for a stand). It spans both halves of the pelvis and ties them together too.
2. Each pin goes in from behind: bolt head, fender washer, sleeve B7, P10, then the nyloc in the pocket on P10's
   front. Tighten until the sleeve is clamped. The bolt's end comes 4 mm out of the nut, over the deck.

**The wall version:**

1. Find a stud where the robot will park. The robot docks with its hips 442 mm out from the wall.
2. Put the 6 M5 inserts in the plate and the 3 in the arm's post.
3. Screw the plate to the stud upright, its back on the wall, with its bottom 486.5 mm off the floor. Measure from the
   floor the robot will stand on, and use a level.
4. Bolt the cradle to the arm (3 x M5 x 30 countersunk, heads flush: P10 slides on this face).
5. Bolt the arm to the plate's lower four inserts (4 x M5 x 20) for docking. The upper four are for walking in the
   air.

**The free-standing version:**

1. Lay the two 800 mm rails on the floor on edge (40 tall), 500 mm apart inside.
2. Stand an upright on each rail, 248 mm from its back end. The rails run 512 mm forward of the uprights, and the
   robot stands between them.
3. Bolt a gusset on each side of each upright's foot: 4 bolts into the upright's two slots, 4 into the rail's upper
   side slot.
4. Fit the two 500 mm crossbars between the uprights, flat (20 tall), their fronts flush with the uprights'. Their
   bottoms go 488.5 and 688.5 mm off the floor. Use 2 corner brackets at each end, one on top and one underneath.
5. Fit the 500 mm rear bar flat between the rails' back ends, with a corner bracket on top at each end.
6. Bolt the cradle to the arm, and the arm to the crossbars' front slots: 4 x M5 x 16, the arm's top and bottom
   pairs of holes.
7. Lay about 5 kg of sandbags on the floor rails, split between the two sides, right next to the uprights' feet (the
   builder, 2026-12-26). It roughly doubles the push it takes to tip the stand: backing in, 26 -> 47 N; with the robot
   hanging, forward, 41 -> 76 N. Not on the rear bar: over the back edge it does almost nothing against tipping
   backward.

## What the build checks

`./cad/run build dock` runs `dock.report()`. All of it passes:

- **Docking:**
  - the heights and knee bends above;
  - the windows' room for the washer;
  - the ramp;
  - the keeper pin's hole: 0.8 mm over the seated sleeve.
- **The legs clear the dock:**
  - hanging, each joint alone to its stops;
  - hanging, any mix of angles within the ranges the leg's CAD is checked over. The closest is 22 mm from the wall
    and 28 mm from the arm;
  - docked: 42 mm from the cradle;
  - backing in on the free stand with the walk's usual joint angles: 24 mm from the cradle, 74 mm from a rail.
  - With every joint at a stop at once (hip back 40 deg, knee bent 110 deg, ankle at its limit), a foot can reach the
    arm. The walk never does that. The report shows this but doesn't fail on it.
- **Loads:** for a 15 kg robot (with arms and a torso to come), peaks twice the static load. The PETG stays under
  5 MPa held and 12 MPa at peaks. The worst are P10 bending (5.0 MPa) and the top wall screw (about 400 N pull-out
  at the peak; such a screw holds 600 N or more in a stud).
- **The free stand:**
  - It takes a 26 N push at the pins' height to tip it backward. Backing in needs it to take 15 N.
  - The robot's centre of mass can be up to 256 mm forward of the hips before the stand tips forward.
  - The uprights' stress is 16 MPa; the limit used for aluminium is 60.
  - The frame sags 5.3 mm at the robot; the limit is 6. The arm adds 1 mm.

## Later

- Train backing in, in the sim, from a spot in front of the dock.
- A marker on the cradle so the robot can find it.
- Charging contacts on the cradle and P10.
