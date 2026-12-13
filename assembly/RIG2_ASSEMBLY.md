# 2-joint bench rig: assembly (thigh T1-T4 + the knee test's L4 pieces)

Picture: `prints/test-rigs/leg-rig/L2_rig_2_joints_assembly.png` (cut through the middle, every screw with its direction,
plus the pieces pulled apart). Made by `./cad/run build leg` (`thigh.render_rig2_assembly`).

**What it becomes:** L4a + M02 stay in the vice as the rig's "hip". The new thigh (T1-T4) hangs from M02 exactly
where the knee test's shin (L4c/L4d) was. The knee motor M03 (CAN 3) sits in the bottom of the thigh, and L4c/L4d
move down onto M03 as a short shin stub. Every joint is the same standard joint as the knee test: motor on the
outer side, a 608 + shoulder bolt on the inner side, an open middle where the axle's nut goes.

## Hardware

New: 14 x M4x16, 6 x M4 washer (T1 on M02), 5 x M3x12 + 5 x M3 washer (M03 into T3), 8 x M4 heat-set insert,
1 x 608-2RS (T2), 1 x 8x16 shoulder bolt + M6 nylock (knee axle).
Reused: L4c (6 x M4x16 + washers), L4d (its 608, 2 x M4x16), L4b (shoulder bolt, nut, 2 x M4x16).

## Before you start

- Power off and unplug M02's XT30.
- 8 x M4 inserts: T1 lap face x3, T2 lap face x3, T4 column foot x2 (the plain holes, not the counterbored ones).
- Press a 608 into T2 from the chamfered side onto the lip, pushing on the outer race only (as L4d).

## Part 1: take the knee test apart (L4a + M02 stay in the vice)

1. Remove the 2 x M4 from L4a's outside face (they hold L4b's column).
2. Nut off the axle (in the open middle), pull the shoulder bolt, lift L4b off.
3. Remove the 2 bridge screws (L4d -> L4c); L4d comes off with its 608.
4. Remove L4c's 6 screws + washers from M02's output; L4c comes off.

## Part 2: build the knee end on the bench

5. M03 into T3: motor front face against T3's ring, XT30 socket pointing up the thigh (along T3's long beam).
   5 x M3x12 + washers through the ring's 5 holes (the motor's other 4 front holes stay empty). Snug, star pattern.
6. L4c onto M03's output: centring boss into the output recess, turn the output by hand to line up the holes,
   6 x M4x16 + washers. L4c's bar points away from T3's beam.
7. L4d onto L4c: 2 x M4x16 through the bridge into L4c's inserts.
8. T4: shoulder bolt from T4's outside face through T4 and L4d's 608; M6 nylock on from the open middle (between
   L4c and L4d) until it seats on the bearing's inner race. Snug: the stub must still swing freely. T4's column
   lands on T3's inner face just above the motor. L4d's bar must sit **between T4's two stop blocks**
   (the same rule as the hip in step 14).
9. 2 x M4x16 from T3's outer (motor-side) face into T4's column. Before plugging the XT30 in: the plug blocks
   the hex key.
10. Check by hand: the stub swings between T4's stop blocks (straight and ~110 deg) without rubbing.

## Part 3: hang the thigh on the hip

11. T1 onto M02's output (where L4c was): 6 x M4x16 + washers. Its bar must point **away from L4a's beam and column**
    (the way L4c hung on the knee test), never up alongside them: the 5 M3 heads and the column are all on that side.
12. Slide the knee end onto T1 from the front (or up from below): T1's lap goes into the slot between T3 and T4,
    T3 on the motor side. 3 x M4x16 from T3's outer face into T1. Leave them slightly loose.
13. T2: slide it in from the front between T1 and T4, lap against T4's lap, 608 on the hip axis.
    3 x M4x16 from T4's inner face into T2. Slightly loose.
14. L4b back on, with **T2's bar between L4b's two stop blocks** (if the thigh is on the other side, the stops never
    catch it and T1 rides over the M3 heads: picture `assembly/pictures/rig_hip_wrong_side.png`). Shoulder bolt from
    L4b's outside face through L4b and T2's 608; nylock on from the open middle (between T1 and T2), snug. Then
    2 x M4x16 from L4a's outside face into L4b's column.
15. Now tighten the 6 lap screws: the thigh settles onto both axles first, so it doesn't twist.
16. XT30s in: M02 as before; M03's cable up the outside of the thigh, taped or tied to T3, with a slack loop at
    the hip so the thigh can swing to 110 deg without pulling it.

## Checks (hand only)

- Clamp L4a's top 20 mm with the leg hanging over the bench edge: ~30 cm clear below and room to swing forward.
- The thigh swings between L4b's stops (-5 / +110), the stub between T4's (-5 / +110). Nothing rubs or catches.
- **Powered swings (only with the builder's go-ahead, one motor at a time, the other off):** the rig's knee (M03, CAN 3)
  runs the normal Knee swing (the stub is light). The rig's hip (M02, CAN 2) runs **Hip swing (2-joint rig)**: it
  finds the stops by a sudden torque rise (the leg's weight doesn't read as a stop), learns the weight on the way,
  carries it while swinging, parks where the leg hangs before letting go, and lowers the leg after an abort (STOP
  switches off at once and drops it). Click Update first so the Pi has the new tool. Heat soaks: the knee (M03) only;
  the hip soak has no weight handling.
- T4 here keeps the knee test's +110 stop (fine with the L4c/L4d stub); leg D's final T4 gets the 100 deg stop.
