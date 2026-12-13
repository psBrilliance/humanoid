# Fit log

Record what actually fits. Every number here feeds back into `src/humanoid_cad/tolerances.py` or `measured.py`, and the parts are rebuilt from it.

## Printer / settings
- Printer: Creality K1 Max. Nozzle: ___ (hardened? ___). Slicer: ___
- Layer height ___, walls ___, infill ___, PLA temp ___ / bed ___

## C1 tolerance coupon (PLA)
| Ladder | Sizes printed | Best fit | Notes |
|---|---|---|---|
| M3 clearance (screw slides through) | 3.2 / 3.3 / 3.4 / 3.5 | **3.4** | 2026-11-22, PLA. 3.3 catches the threads. Matches CLEAR["M3"] = 3.4 |
| M4 clearance | 4.3 / 4.4 / 4.5 / 4.6 | **4.4** | 2026-11-22, PLA. 4.3 threads in. CLEAR["M4"] = 4.5 kept (one step of slack); 4.4 where location matters. Holes print ~0.25 mm under nominal |
| M2.5 insert (melts in straight, holds) | 3.5 / 3.6 | | |
| M3 insert | 3.9 / 4.0 / 4.1 | | |
| M4 insert | 5.5 / 5.6 / 5.7 | **5.6** (5.5 also good) | 2026-11-24, PLA, the kit that arrived 11-24. 5.5 and 5.6 hold; 5.7 too big. INSERT_HOLE["M4"] = 5.6 kept, so T1 (printed at 5.6) needs no change |
| 608 bearing (press fit, no wobble) | 21.9 / 22.0 / 22.1 | none by hand | 2026-11-29, PLA: **22.1 very tight, has to be tapped in**; 21.9 / 22.0 tighter still. **ABS is different:** the knee's L4d pocket printed at **22.0 in ABS** (file pre-scaled +0.5%) takes the 608 with a firm two-thumb press and holds it. BEARING_BORE["608"] = **22.0 for ABS**; a PLA pocket would need ~22.2+ (untested) |
| 608 bearing in PETG (D20 strip) | 22.15 / 22.25 / 22.35 | **22.15** | 2026-12-03, PETG (no shrink scaling): **22.15 snaps in snug**; 22.25 holds (does not fall out) but not snug; 22.35 falls out. BEARING_BORE_PETG["608"] = **22.15**. D4/D6/D7 were printed at 22.25 before the result |
| 6808 bearing in PETG (C6a, H9's pocket + 1.2 lip) | 52.2 | **52.2** | 2026-12-08, PETG: "fits perfectly, snaps in tight" (the builder); sits flush on the lip, printed pocket-down with no supports. POCKET_6808 = 52.2 kept: H9 prints as is |
| 6808 inner race on an ABS journal (C6b, H5's) | 39.9 (file 40.10) / 40.1 (file 40.30) | **40.1** | 2026-12-09, ABS: printed 39.6 / 39.7 / 39.8 (the builder, calipers at 3 points), the bearing rocks / clicks on it. Round outsides in ABS print ~0.2 under even after the +0.5% scale. JOURNAL_D = **40.1** (file 40.30), C6b + H5 rebuilt. **Reprint at 40.1 (2026-12-09, ABS, 40% infill): "a perfect fit" (the builder).** JOURNAL_D = 40.1 confirmed; H5 prints as is |
| PA6-CF20: M5 clearance (C5 row A) | 5.3 / 5.5 / 5.7 | **5.5** | 2026-12-05: 5.3 only screws in; 5.5 goes straight through. CLEAR["M5"] = 5.5 kept (crank pin hole, post prongs) |
| PA6-CF20: M4 clearance (C5 row A) | 4.3 / 4.5 / 4.7 | **4.5** | 2026-12-05: 4.3 only screws in by hand; 4.5 slides through. CLEAR["M4"] = 4.5 kept (the cranks' 6 screws) |
| PA6-CF20: M5 nut pocket AF (C5 row B) | 8.1 / 8.3 / 8.5 | **8.3** | 2026-12-05: 8.1 firm press; 8.3 light press, stays in; 8.5 falls out when flipped. Crank slot and yoke trap stay 8.3 (nut 8.0 + 0.3) |
| PA6-CF20: M5 nut pockets in the printed D11 yokes | 8.3 | loose | 2026-12-07: the builder's nuts sit loose in the yokes' 8.3 pockets (the C5 coupon's 8.3 held). No change: the hex only has to stop the nut turning; hold it while the screw starts. Use 8.2 if a later part needs the nut to stay by itself |
| Steel rod end (uxcell PHSA5) head, across the eye | CAD 18.0 (SI5T/K) | **18.2** | 2026-12-07: measured. ROD_END_R = 9.1. The D15/D16 forks printed before 12-07 stop the head ~9 mm short of the pin (design error, not a fit): reprint |
| PA6-CF20: M4 insert bore (C5 row B) | 5.4 / 5.6 / 5.8 | **5.6** | 2026-12-05: 5.4 went in but took forever; 5.6 good; 5.8 dropped in loose. INSERT_HOLE["M4"] = 5.6 kept (heel post base), same as PLA |
| PA6-CF20: sideways M5 tap pilot (C5 wall) | 4.0 / 4.2 / 4.4 (+ 5.5 clearance) | 5.5: **turns freely** (ok) | 2026-12-05: the pilots were tried with an M4 (threads 4.0, slips through 4.2), which doesn't tell the M5 tap fit: **redo with an M5**. Redo 2026-12-05 with an M5 by hand: 4.0 takes only 1-2 threads (too tight); 4.2 / 4.4 the screw wouldn't start straight (no guide). Inconclusive: next, cut the 4.2 with an M5 x 0.8 hand tap (4.2 is the standard M5 tap-drill size) and check an M5 runs in straight and holds. **Superseded 2026-12-05:** the yoke pivots now use a trapped M5 nut (8.3 AF pocket on each bar's inside face; the builder's choice). 10 mm M5 inserts didn't fit: 10 mm bars pushed the post prongs into the shin in the range sweep (0.5 mm at +1 mm). No tap needed |
| PA6-CF20: shrink (C5 outline 90 x 70, wall 14) | SHRINK 0.003 (estimate) | **0.0** | 2026-12-05: file 90.27 x 70.21 printed **90.2 x 70.3**, wall **14.1**: no measurable shrink. SHRINK["PA6-CF"] = 0.0 |
| PA6-CF20: crank seat (C4 PA6-CF disc on a motor) | boss 12.3, 6 x 4.5 on 24 | screws start (a little tight) | 2026-12-05: the six M4s start, a little tight. The builder's screw heads overlap when two sit in neighbouring holes: the holes are 12 mm apart (motor pattern), so those heads are > 12 mm across; socket heads (7) + standard washers (9) fit, and the crank's pockets are 9.5. Which screws? Boss: **very minimal wobble** (better than the PLA disc), screws come back out fine: boss 12.3 kept |
| Centring post into motor output recess (dia 12.5) | 12.2 / 12.3 / 12.4 | | |
| Board outside size | 120.0 × 92.0 | 119.6 / 119.5 × 91.8 / 91.7 | 2026-11-20. About 0.3% small (normal PLA shrink); no scale correction. The V-notches can't be measured (jaws can't reach the points); later boards don't have them. |

## C2 rear-face ring
| Check | PLA | ABS |
|---|---|---|
| Lies flat, the 3 screw heads sit in their pockets | ABS (2026-11-22): yes from photos; heads pocketed, plug in the gap, threaded holes visible through the ring. Bent near one hole when pulled warm (stress whitening). OD read 83.2 / 81.5 / 81.9 (file 84.4): **not a usable shrink measurement** (82 unforced on a re-measure; a real 2.8% shrink would have put the holes and head pockets ~1 mm off, and they fit), the open C-ring flexes under the calipers and was bent oval. Seat printed with the 0.5% ABS correction as is; **measure its solid 110 mm flange (file 110.55) for the real ABS shrink** (its M3 holes tolerate 0–1% shrink). Get the real ABS shrink from a solid ABS bar before ABS leg parts. PLA: yes ("98% there", 2026-11-21). Bore-to-cap gap looks uneven: expected, the ring floats on the heads within its 1.5 mm cap clearance; the seat's screws will centre it. | |
| 6 holes line up with the threaded holes (screws start by hand) | Yes by eye, threaded holes visible through all 6 ("close enough", 2026-11-20); screw test pending | |
| Connector notch clears the XT30 plug | **Yes**: plugged-in XT30 sits in the gap with a small clearance each side (photo 2026-11-21). Confirms the connector angle and the 16 mm nominal plug width. | |
| How far an M3 screw turns in by hand (mm) | M3 × 8 through the 3 mm ring seats snugly ("tighter, good fit", 2026-11-22): **≥ 5 mm of thread** in the rear holes. M3 × 12 through the ring also seats (2026-11-22): **≥ 9 mm of thread**. The motor stand needs 7: confirmed | — |

## C3 front rings (spigot dia 43.0)
| Bore | Drops on? | Rocks / plays? | 9 holes line up? |
|---|---|---|---|
| 43.2 | | | |
| 43.4 | | | |
| 43.6 | | | |
Chosen spigot bore: **43.2** ("perfect" fit on the real spigot, 2026-11-20)

## C4 output disc
- 2026-12-05: **reshaped** to the cranks' seat: dia 29.4 x 1.5 contact ring on the output face + dia 36 body (6 mm under the heads; M4 x 12 -> 6 mm engaged). The old flat dia 29 disc left 0.25 mm outside each M4 hole, which the slicer dropped (open slots at the rim). The results below are from the old PLA disc and still stand.
- Centring bump into the output recess: **slight wobble, accepted as is** (2026-11-20). Bump drawn 12.3, measured **11.8** (may be partly the 0.5 mm tip chamfer). Small posts print ~0.5 small: fine for the bench (screws clamp it); revisit for leg brackets.
- 6 × M4 holes line up, screws start by hand: yes (2026-11-22)
- M4 hand-thread depth in the output (mm): M4 × 12 through the 4 mm disc seats snugly ("tight, good fit", 2026-11-22): **≥ 8 mm of thread**, deeper than the drawing's 6 mm. The lever arm only needs 5.5.

## S1 motor seat (ABS)
- Square flange: drawn 110.0, file 110.55 (+0.5% ABS correction), printed **110.0** (2026-11-22). **ABS shrink on this printer = 0.5%; the correction is right**, no change.
- Flat and solid, no warped corners or layer cracks: **yes** (2026-11-22)
- Motor sits in it, all 5 M3 × 12 turn in by hand: **yes, "everything fits perfectly"** (2026-11-22)
- **Verdict: ABS confirmed** for every part that touches a motor.
- Front-face M3 hand-thread depth (2026-11-28): an M3 × 12 turns in by hand to a **3 mm gap under the head = 9 mm of thread** (drawing: 8). The knee ring (4 mm) therefore uses **M3 × 12** (8 mm engaged). The 3 plain Ø3 × 5 holes between M3 pairs are alignment-pin holes, not threaded.

## Hip bearings in PETG (H4, H9; printed 2026-12-10)
- H9's 6808 pocket (52.2, as C6a): the 6808 presses in **snug and tight: good** (the builder, 2026-12-10).
- H4's 608 pocket (22.15, the D20 PETG fit): the 608 presses in **snug and tight: good** (the builder, 2026-12-10).
