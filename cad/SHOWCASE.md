# Text → part: how the humanoid's parts get made

Every printed part of this robot started as a few sentences: what the part must hold, where its screws go, what it
must not hit. Claude turned the sentences into a short Python function (CadQuery), using a small library of facts about
the real hardware. The build then checks the part against the motor's own 3D model and writes the files a printer needs.

```
 "A 6 mm spacer ring that sits on the RS01's front face,     ┌─────────────────────────────┐
  nine M3 holes on its 73 mm bolt circle, a snug bore    ──▶ │ Claude writes a function    │
  over the 43 mm spigot, PETG, engrave its part number."     │ from the library:           │
                                                             │  rs01.py      motor sizes   │
                                                             │  tolerances.py measured fits│
                                                             │  features.py  holes, labels │
                                                             └──────────────┬──────────────┘
                                                                            ▼
                                     the checks: one solid, fits the bed, no part of it starting in mid-air,
                                     no overlap with the motor's real 3D model, every hole within 0.05 mm of
                                     the motor's own hole, the STL and STEP read back and match
                                                                            ▼
                                              prints/…/<part>.stl  .step  .png  (slice it, print it)
```

## Try the three examples (seconds each)

```bash
./cad/run python -m humanoid_cad.showcase            # the examples and the words each one was built from
./cad/run python -m humanoid_cad.showcase hub        # build one -> prints/showcase/ (STL, STEP, picture)
./cad/run python -m humanoid_cad.showcase --all
```

| Example | The request (abridged) | Built from |
|---|---|---|
| `spacer` | a 6 mm ring on the motor's front face, 9 × M3 on the 73 mm circle, snug over the 43 mm spigot | the motor's front-face bolt circle and spigot; the spigot fit the test rings picked |
| `hub` | bolts to the spinning output with 6 × M4 and 3 dowels, a 40 mm plate with 4 × M3 inserts on top | the output flange's holes and recess; insert hole sizes measured on a test coupon |
| `clip` | holds two 5 mm leads side by side, snap-in, one M3 into the panel | the screw head and clearance sizes |

The code for all three is in `src/humanoid_cad/showcase.py`: each description sits right above the function that
answers it, so you can read them side by side. Each picture shows the part on the bed, from above, seated on the motor
(the motor as a grey ghost), and a cut through both, to show the gap between the part and the motor.

## How a real part's description reads

The real parts use the same words, just more of them, and they change after each test print. For example, the
hip's roll hub (H3, `src/humanoid_cad/leg/hip.py`):

> Bolts to the roll motor's output with 6 × M4 × 16, **without** washers (there are 5.5 mm of thread, and washers would
> push the counterbores into the side inserts). 4 M4 heat-set inserts in the two side faces, 2 each, below the axis.
> Print the screw face down, the bosses up. Part number printed into a side face.

Then a test print, a fit check, and a correction, each one written down. For example, the test piece for the hip's
bearing journal (C6b) printed loose at 39.9 mm, so the journal went to 40.1 mm, passed, and only then was the hip's yaw
link (H5) printed (`docs/FITLOG.md` keeps every fit like this).

## Make a new one live (Claude Code)

Open Claude Code in the repo (`cd ~/humanoid && claude`) and describe a part. For example:

- *"Add a showcase example to `cad/src/humanoid_cad/showcase.py`: a phone stand that bolts to the RS01's output
  hub, so the phone turns with the motor. Build it and show me the picture."*
- *"Add a showcase example: a wall bracket that holds one RS01 by its front-face M3 holes, with two screw holes for
  the wall. PETG, no supports. Build it."*
- *"Make the spacer 10 mm thick and add a notch that shows where the motor's power plug is. Rebuild it."*

Claude reads the library, writes the function, runs the build, and fixes whatever the checks catch, all in front of you.
The new part comes out in `prints/showcase/`, ready to slice.
