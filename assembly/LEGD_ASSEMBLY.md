# Leg D below the knee on the rig: assembly (shin D1-D4, ankle D5, foot D6-D11, cranks D15/D16, printed rods D17-D19)

Pictures (made by `./cad/run build leg`, `leg/assembly_d.py`):
- `prints/leg/L2_leg_D_on_rig.png`: the whole rig, with the parts already built and tested in pale blue and the
  new ones in colour; on the right, the new parts pulled apart.
- `prints/leg/L2_leg_D_assembly_sides.png`: where every piece goes, seen from the motor side and from the bearing side.
- `prints/leg/L2_leg_D_assembly.png`: two cuts seen from the front, every screw and the way it goes in.
- `prints/leg/L2_leg_D_assembly_details.png`: close-ups of the foot's middle (knuckle + roll axle), a crank's fork and
  a heel-post yoke.
- `prints/leg/L2_leg_D_step12_roll_joint.png`: step 12 in 3D, pulled apart and put together.

**What it becomes:** the thigh (T1-T3) stays on the rig's hip (L4a + M02 in the vice). The knee test's stub (L4c/L4d)
comes off the knee motor M03, and leg D's shin goes on in its place, with T4D swapped in for T4 (its knee stop is 100°,
not 110°: past ~107° the calf motor would hit the thigh). The shin carries the two ankle motors:
- **M04** (CAN 4), the calf (upper) motor, in D2. Its crank D15 is on the motor side and drives the long rod D17.
- **M05** (CAN 5), the lower motor, in D3. Its crank D16 is on the bearing side and drives the short rod D18.

The rods push and pull the foot from two heel posts behind the ankle.

**Sides:** "motor side" = the outside of the leg, where M02 and M03 sit. "Bearing side" = the inside, where L4b and T4 sit.

**Until Wednesday:** printed axles (D12, D13, two D14 nuts) and printed rods (D17, D18 with D19 balls) stand in for
the steel ones. They are for fit checks and slow moves with the foot in the air only.

## Hardware

- **M4x16 + washer x 18:** 6 for D1 on M03 (L4c's six, reused) and 6 for each crank.
- **M4x16 x 6 more:** 2 for D2 to D1, 2 for D1 to D3, 2 for D4 to D3's crown.
- **Reused from T4:** 5 x M4x16 (2 column, 3 lap), plus the knee's 8x16 shoulder bolt and M6 nylock.
- **M3x12 + washer x 10:** 5 per ankle motor.
- **M4x10 x 8:** the sole, from below.
- **M3x10 x 8:** the TPU pads, from the sole's top (later, before floor tests).
- **M4 heat-set inserts x 16:**
  - D1: 2 in the lap (the flat step at its lower end);
  - D3: 2 in the column, 2 in the crown (the block above the ankle);
  - D6 and D7: 2 each, in their undersides;
  - each D10: 2 in its base;
  - T4D: 2 in its column foot (as T4).
- **608-2RS x 5:** D3's knee hub, D3's ankle cheek, D4, D6, D7.
- **M5:**
  - 4 x M5x25: 2 crank pins, 2 yoke pins;
  - 4 x M5x16: the yoke pivots;
  - 8 nuts: 2 crank pins, 2 yoke pins, and 4 trapped in the yokes for the pivots (since 2026-12-05);
  - about 12 washers;
  - blue threadlocker, for the pivots.
- **Printed:** D12 (8x30) and D13 (8x40) axles, **two** D14 nuts, D19 balls x 4 (+2 spare).

## Before you start

- **Power off.** Unplug M02's and M03's XT30s.
- **Inserts:** all 16, as listed above.
- **Bearings:** press each 608 in from the chamfered side, pushing on the outer race only (as L4d):
  - D3: one in the knee hub and one in the ankle cheek;
  - D4: one, from its inner side;
  - D6 and D7: one each, from the side that faces the knuckle.
- **PETG bearing pockets:** D20 (2026-12-03) settled it: **22.15 mm** snaps in snug, 22.35 falls out. The files for D4, D6 and D7 are now 22.15. Parts printed before that are 22.25: if a 608 drops out of them or wobbles, reprint them; if it takes a firm press and stays, use them.
- **Fit checks:**
  - Put one D19 ball into a rod eye. Turn it edge-on (hole across the bar), slide it down through the two slots, push it
    to the middle, then turn it 90° so the hole stands upright. It should swivel freely without rattling. Tight:
    reprint the balls at 98-99%. Loose: 101%.
  - D5 (printed flat since 2026-12-03): pull off the support skirt under it. Push the axles (or an 8 mm drill) through
    both 8.2 holes; ream with the drill by hand if tight. The roll hole printed sideways, so it's the likelier one.
  - D11: press an M5 nut into the hex pocket on the inside face of each side bar (2 per yoke). Since 2026-12-05 the
    pivot screws thread into these, not into the plastic. A yoke printed before then has no pockets: reprint it.
- **Labels:** mark M04 "calf" and M05 "lower".
- **Cranks:** D15 and D16 are the same shape, so either fits either motor.

## Part 1: take the stub off (the thigh stays on the hip)

1. Take T4 off:
   - remove its 2 column screws (from T3's motor-side face);
   - remove its 3 lap screws (from T4's bearing-side face into T2);
   - remove the knee axle's nylock (in the open middle) and pull the shoulder bolt.

   Keep the screws, bolt and nut. T2 stays hanging on the hip axle.
2. Remove L4d's 2 bridge screws; L4d comes off with its 608. Then remove L4c's 6 screws and washers from M03's
   output; L4c comes off. Both go back in the knee-test box.

## Part 2: motors and cranks, on the bench

3. **M04 into D2:**
   - Slide M04 into D2's cup from D2's inner side, front face against the ring, output poking out through the ring.
   - **Turn it so its XT30 socket points straight back**, away from the toe (sides picture, left; the 9 front holes
     allow 9 positions, and only this one is right).
   - Put 5 x M3x12 + washers through the ring from D2's flat outer face. Snug them in a star pattern.
4. **M05 into D3:**
   - Slide M05 into D3's cup from D3's motor side, front face against the ring, output poking out on the bearing side.
   - **Turn it so its XT30 points forward, toward the toe, a little up** (sides picture, right).
   - Put 5 x M3x12 + washers through the ring from D3's bearing-side face.
5. **Cranks:** D15 onto M04's output, D16 onto M05's output.
   - 6 x M4x16 + washers each. The pockets are 12 mm deep past the fork, so use a long hex key.
   - Turn the output by hand to line up the holes. Any of the six positions works: you'll turn the output again when
     the rod goes on.

## Part 3: the shin onto the knee

6. **D1 onto M03's output**, where L4c was:
   - its centring boss goes into the output's recess;
   - 6 x M4x16 + washers, heads on D1's bearing-side face;
   - turn M03's output by hand to line up the holes, so that D1's bar hangs straight down the leg.

   **Do this before D3 goes on:** D3's knee hub covers these screws.
7. **D2 (with M04 + D15) onto D1:**
   - D2's flat web goes on the motor side of D1's lap step, and M04 sits behind the leg;
   - 2 x M4x16 from D2's motor-side face into D1's lap inserts.
8. **D3 (with M05 + D16) from the bearing side:**
   - its column goes against D1's bearing-side face below the knee, and its 608 hub lines up on the knee axis;
   - 2 x M4x16 from D1's motor-side face into D3's column inserts.
9. **T4D where T4 was:**
   - its lap goes against T2's lap, and its column against T3's inner face above the motor;
   - **D3's bar must sit between T4D's two stop blocks** (sides picture, right);
   - knee shoulder bolt from T4D's outside face through T4D and D3's 608;
   - M6 nylock on from the open middle (between D1 and D3) until it seats on the bearing's inner race. Snug: the shin
     must still swing freely.
10. **T4D's screws:**
    - 2 x M4x16 from T3's motor-side face into T4D's column;
    - 3 x M4x16 from T4D's bearing-side face into T2's lap.

    Tighten the 3 lap screws last, so the thigh settles onto both axles first.
11. **Hand check:** swing the shin from straight to the bent stop (100°, the stop block on T4D). Near 100°, watch M04
    and its plug: they must not touch the thigh.

## Part 4: the foot, on the bench

12. **Roll joint** (picture: `L2_leg_D_step12_roll_joint.png`). The stack, from the toe: D13's head, D6 + its 608,
    D5's lower end, D7 + its 608, the D14 nut.
    - **Which printed axle:** D13 is the LONGER one (40 mm shaft). D12, the shorter, is the pitch axle for step 18.
      D14 is the printed nut (two are needed; the third is a spare).
    - **D5 the right way up:** the round end with the side-to-side hole goes UP (that hole is for D12, later). The
      chunky wedge horn points to the TOE and the tall thin fin to the HEEL. D13 goes through its lower block.
    - **D6 at the toe end, D7 at the heel end:** each one's 608 faces D5, and their low feet point at each other under
      D5. Together the feet make the sloped saddle that D5 rocks on.
    - Push D13 in from the toe end: through D6's 608, D5's lower block and D7's 608. Spin D14 onto the heel end.
    - **Finger-snug only:** D5 must still rock side to side, about 15° each way, until its flat bottom lands on the
      saddle.
    - **Check both ways.** A D5 printed before 2026-12-07 stops only on the inboard side; rolled outboard it keeps
      going until it hits the outboard heel post's pivot screw (about 30°). Reprint D5: the new one has a 1.5 mm strip
      along the bottom of its outboard face (the face that lies on the bed when it prints), and its bottom
      lands on the saddle at 15° both ways. The old D5 is fine for hand checks; don't run the ankle powered with it.
13. **Sole D8 under the cheeks:** 4 x M4x10 from below (counterbored side down) into the cheeks' inserts.

    D6 and D7 are mirror images, not the same part, so mark them as they come off the printer. If they're swapped,
    the sole screws sit about 1 mm off and won't start.
14. **Heel posts D10 on the sole:** 2 x M4x10 each from below.

    - **Each post stands upright:** the face with its two inserts is the bottom (flat on the sole), the U of the two
      prongs points up. It runs heel-to-toe along one edge of the sole, its outer face in line with the sole's edge.
    - **Its two holes are on the same side of the foot, 49 mm apart along it:** one about 22 mm from the heel end, the
      other beside the cheeks. Not the two heel holes: those are 57 mm apart across the foot, one per post.
    - **The prong with the cut-off top corner faces the toe.** The holes fit either way round, so check it.
15. **Yokes D11 into the posts.** Each yoke is a frame with 3 nut pockets:
    - **the pin nut** (1): in the outside face of the THICK side wall (8 mm). That wall goes toward the middle of the
      foot (the knuckle), so the two yokes' thick walls face each other. The rod end's M5x25 pin goes in later (step 21)
      from the foot's outer edge, through the thin wall (5 mm), and ends in this nut.
    - **the pivot nuts** (2): in the INSIDE faces of the two end bars (the ones that sit against the post's prongs),
      facing each other inside the frame. They take the pivot screws: **M5x16 + a washer**, one from outside each prong
      (toe side and heel side).
    - the yoke's flat bottom goes down;
    - **the nuts don't need to be tight in their pockets** (the builder's printed yokes: a loose fit, 2026-12-07). The hex only
      stops them turning; once a screw is in, it holds its nut. To fit one: push the M5x16 + washer through the prong
      and the bar until its tip shows in the pocket, hold the nut in the pocket with a fingertip from inside the frame
      (it's empty until the rod end goes in), then turn the screw: the screw pulls the nut in.
    - **blue threadlocker on the screw's threads, not around the nut.** It locks screw and nut together so the yoke
      swings on the screw in the prong's hole. It doesn't glue a nut into plastic (it only cures metal to metal);
      wipe off any on the outside.
    - **don't clamp it:** turn each screw in until it just seats, then back it off about a quarter turn. The yoke must
      swing freely: it follows the rod's lean (details picture, right).
16. **Leave the pads off for now.** The air tests don't need them. Later (before the foot touches the floor), screw the two TPU pads under the sole, no glue (they're wear parts): D9a at the heel (the heel posts' rear screw heads sit in its two big holes) and D9b from the ball of the foot to the toe, leaving the arch between them bare. 4 x M3 x 10 each, from the sole's top through D8's small holes, threading into the pads' pilot holes: snug, don't crank. (They replace the old full-length D9. A D8 printed before 2026-12-03 has no pad holes: reprint it or drill the 8 x 3.4 holes.)

    **Drilling the 8 holes** (3.4 mm bit; 9/64" or 3.5 mm also works, 1/8" is too tight):
    - **Easiest: use the printed pads as the template.** Hold D9a under the heel with the heel posts' two rear screw
      heads in its big holes, and D9b flush with the toe and both sides. Mark through each pad's 4 small holes, then
      drill straight through the sole.
    - **Or measure** (sole 160 x 80, centreline along its length):
      - heel: 2 holes **8 mm** from the heel end, **24 mm** either side of the centreline; 2 holes **30 mm** from the
        heel end, **8 mm** either side;
      - toe: 2 holes **10 mm** from the toe end and 2 holes **36 mm** from the toe end, all **20 mm** either side of
        the centreline.

## Part 5: the foot onto the shin

17. **Knuckle into place,** with D4 still off:
    - hold the foot level and slide the knuckle's top in from the motor side, under D3's crown, until its boss sits on
      D3's ankle 608;
    - then D4 goes over the knuckle's other boss, its neck flat against the crown's motor-side face;
    - 2 x M4x16 from D4's outside into the crown's inserts.
18. **Pitch axle D12** from D4's outside through D4's 608, the knuckle and D3's 608; nut D14 on D3's bearing side.
    Snug: the foot must tip freely.
19. **Hand check, no rods yet:**
    - tip the toe up: it should stop at about 35° on the knuckle's horns;
    - tip the toe down: it should stop at about 20°;
    - roll the foot each way: it should stop at about 15°;
    - nothing else should touch.

## Part 6: the rods (printed stand-ins)

**Steel rods already in hand (2026-12-06)?** Cut and set them first (see "the steel parts" at the end), then fit them
here in place of D17 / D18. The order, the pins and the hand checks are the same; skip step 20. The long steel rod
goes where D17 goes, the short one where D18 goes.

20. **Balls into both rods:** a D19 ball into each eye, as in the fit check.
21. **Lower ends first:**
    - D17 (the long one, 132 mm) goes to the **motor-side** heel post's yoke;
    - D18 (80 mm) goes to the **bearing-side** yoke;
    - each pin: an M5x25 from the foot's outer edge, through the yoke's thin cheek, a washer, the ball, a washer and
      the thick cheek, into the nut in the hex pocket;
    - snug.
22. **Upper ends,** with the foot held level:
    - **Cranks printed before 2026-12-07 don't take the rod end:** the fork's back wall stops the head about 9 mm short
      of the pin. Reprint D15 and D16, in ABS now (the second D15, the break-test spare, waits for a PA6-CF run). In the new fork the eye slides straight in from the open side until the
      ball's hole lines up with the pin hole, with about 1.5 mm round the head.
    - turn M04's output by hand until D15's fork comes up to D17's top. **D15 then points forward, about 10° above
      level.**
    - slide an M5 nut, lying flat, into the slot in D15's arm: a rectangular hole about 8 x 4 mm low on the crank's
      BACK face (the side away from the rod, under the C's back wall), pushed in until it shows centred down the
      screw hole (picture: cad/studies/D15_crank_nut.png);
    - set the ball on the cone;
    - an M5x25 with **two washers** under its head goes down through the top cheek and the ball into the nut. Snug.
    - D18 onto D16 the same way: **D16 points back.**

    No threadlocker on the stand-ins: they come apart on Wednesday.
23. **Hand check, with the rods:**
    - tip and roll the foot slowly through its whole range: both motor outputs turn, and the yokes swing as the rods lean;
    - nothing rubs: rods past the crank cheeks, the D2/D3 rims, the heel posts past D4;
    - then bend the knee to 100° with the foot level, and check the calf motor and both plugs.

    Tell me anything that rubs or binds.

## Part 7: wiring

24. **Route the cables:** M04's cable leaves backward, M05's forward. Run both up the shin to the knee, leave a slack
    loop there (the knee bends to 100°), then run them up the thigh with M03's. Tape or zip-tie them for now; the next
    shin revision gets wire channels.

    **With the lead-channel pieces** (the right leg's T1R–T4DR and D1R–D3R, 2026-12-12; any leg D reprint of T1–T3,
    T4D, D1 and D3 gets them too). Route picture: `assembly/pictures/thigh_shin_lead_route.png`. The spade joints stay
    outside the channels; only the leads run inside, up the middle of the leg between its plates.
    1. **Shin, before D1 goes on D3:** D3's column under the knee is now two posts with a slot between them. Lay both
       ankle extension leads into the slot from the outboard side (D1 closes it when it's bolted on: nothing to thread).
       Under the column is the **bay**, behind the wall along D3's front edge: both ankle spade joints sit there.
       The motors' own tails are 80-90 mm, plug to spade end (the builder 2026-12-12), so:
       - M05's tail comes up from below its plug; its spade joint sits at the bay's lower front entrance or just inside.
       - M04's tail leaves its plug pointing back and can't reach the bay: turn it forward, and its spade joint rests on
         the calf motor's inner face. The extension runs on forward over that face and down into the back of the bay.
    2. **Knee loop:** between the top of D3's slot and the bottom of T4D's slot leave **about 10 cm** of lead (a hand
       width). Straight, the gap between the slots is ~9.3 cm; bent to 100° it closes to ~6 cm and the extra bows round
       the middle of the knee. Thread both leads up through **T4D's column slot** (14 x 14 mm). Bend the knee by hand
       from straight to 100° and watch the loop: it must never pull tight or catch.
    3. **M03:** thread its own tail through the **loop on T3's outboard face** (spade end first, one spade at a time).
       Its spade joint lies on the face above the loop. Push the extension in through the **10 mm slot** through T3 and
       T1 (they line up).
    4. **Up the thigh:** lay all three leads along T1's inside face, between the plates, **before T2 goes on** (hip guide
       step 8). T2's four posts then keep them in.
    5. **Top:** the leads leave the thigh about 3 cm below the hip axis and go into H11's trough (hip guide).
25. **Bus wiring (WAGO 221-415, 5 holes each):** PSU switched off **and unplugged from the wall**.
    - **Four lever nuts, labelled with tape first:** V+, V−, CAN H, CAN L. Each takes the 4 motors' wires (M02, M03,
      M04, M05) plus one lead out.
    - **Motor leads:** cut the spade terminals off, strip **11 mm** (the strip gauge on the nut's side), twist the
      strands tight. One motor at a time: its V+ into the V+ nut, V− into V−, CAN_H into CAN H, CAN_L into CAN L. Push in
      fully, lever down.
    - **Leads out:**
      - V+ nut → the inline fuse → PSU V+. V− nut → PSU V−. Use wire at least as thick as a motor lead's thick wires,
        and keep it short: it carries all four motors.
      - CAN H and CAN L nuts → the adapter's CAN_H / CAN_L screws, as a twisted pair.
      - The adapter's GND wire stays where it is, on the PSU's V− screw (the V− nut has no free hole).
        No ground lever nut is needed: the motors have no ground wire (their V− is their ground), and this one
        thin wire only gives the adapter the same reference; it carries almost no current. If a ground nut is used
        anyway, feed it from **one** V− point only (not the PSU screw and the V− nut both: that makes a second path
        for the motors' return current through thin wire), and never from V+.
    - **Tug-test every wire** in every nut. A loose crimp once silenced the whole bus.
    - Keep each motor's CAN_H / CAN_L twisted together right up to the nuts. Tape the four nuts together and tie the
      bundle down to the rig, so moving the leg never pulls on them.
    - DIP 2 stays on (the 120 Ω terminator at the adapter). If a scan later misses motors or Robot Lab shows lost
      replies, add a 120 Ω resistor between the CAN H and CAN L nuts (it then reads ~60 Ω).
    - **Send Claude a photo of the nuts before the first power-up.**
26. **Power-off checks:** CAN_H to CAN_L reads ~120 or ~60 Ω, and V+ to V− is not a dead short.

    Then power up. A Robot Lab scan should show 2, 3, 4, 5 (3, 4, 5 with M02 unplugged).

## Before any powered test

- **Don't run a single-motor test (Swing, Spin, Knee swing, Hip swing) on M02, M03, M04 or M05 with this leg on:**
  - with the rods on, either ankle motor moving alone fights the other one through the rods;
  - the single-motor knee and hip tools assume a light leg. The new shin is about 1.3 kg, and either motor alone would
    let it drop or swing the thigh. Only "Walk in the air" (both on throughout) is built for leg D.

  Claude sends a picture of the setup before the first run.
- The leg now reaches about half a metre below the hip. Move the vice until the foot can swing clear of the bench.
- **The powered tests, in order** (each only with the builder's go-ahead):
  1. **Bus speed test** (Robot Lab, from M02's page, others `3,4,5`, rates `50,67,100`): all four motors switched on
     with damping only, nothing driven. It shows whether four replies fit in each tick. Since 2026-12-07 it tries
     pairs first, then all in one write, then one by one, and a motor that goes silent is recorded in the table (runs
     157 / 159 stopped on it).
  2. **Ankle swing** (from M04's page, 2026-12-06). The knee and hip stay off and the leg hangs.
     - Motors powered but **limp** (not holding; it only reads where they are). Take your time getting to the foot.
     - **Circle the foot** slowly around its whole range a few times: toe up to its stop (the **toe is the short end**,
       away from M04), the long rod's side up to its stop, toe down about 20° (D5's toe-down horn broke on 2026-12-07:
       don't push further), the short rod's side up to its stop. The output shows how much of the range it has seen.
     - When it says the range is covered, **end on the corner**: toe up and the long rod's side up, both against their
       stops, held still until it says "got it". It learns where level is from the stops (since run 172: the four
       held poses got caught early and mixed up) and checks the corner reads as the corner.
     - Then **let go**. Five seconds later both motors switch on and sweep the foot: small range first.
     - **Easier (2026-12-07, runs 183-185, both passed):** "Move the foot by hand (read only)" on M04, 60 s, out to every
       stop; then Ankle swing with "Calibrate from the recording, run #" = that run: no circling, no corner, hands off.
       Only while the power stays on and nothing else runs on M04/M05 in between: the RS01 loses its place in 46° slices
       at power-up, so the recording leaves a mark in both motors' CAN timeout (RAM: a power cut clears it) and the swing
       refuses without it. A clean swing puts the mark back, so the same recording serves the next swing.
       Run 184 small (toe up 15 / down 10, side 6) and 185 full (toe up 27 / down 12, side 6): the foot within 1.3°,
       torque 0.6-0.74 N·m, no missed replies, 27 °C.
  3. **Walk in the air** (from M02's page; updated for leg D on 2026-12-06 and tested in the simulator only). The ankle
     motors stay off, so the foot hangs loose on its rods. The hip and knee stay on from start to end:
     - both hold the leg where it hangs;
     - the knee finds its straight stop, then bends the shin 60° out and back slowly to weigh it (about 1.2 N·m level);
     - the knee holds the shin nearly straight while the hip finds its straight stop and lifts the whole leg about 52°
       out and back to weigh it (about 5 N·m level). The knee's torque during that lift checks that both motors turn
       the same way;
     - two strides at 1/8 speed, then the leg is set down where it hangs and both switch off.

     Anything wrong (a weight that isn't leg D's, a joint not following, pushing too hard) stops it, and both motors
     carry the leg back down. Hip torque limit 8 N·m (the builder, 2026-12-06), knee 4 N·m.
     **Before it:** the leg lifts out about 45 cm from the hip, and the shin folds the same way; nothing may be on that
     side. Send Claude a photo of the set-up.
     **Done with the foot on: run 182** (2026-12-07, full, slow 8): knee bent 89°, hip lifted 87° (on "full" it goes
     this far, not 52°), within 0.9°, 0 missed. Shin 2.11 N·m level, whole leg 6.45 N·m; hip peak 7.2 of the 8 N·m
     limit, so little room for added weight before it refuses (the leg-D check tops out at 7 N·m).
     **It can run before the foot and rods are on** (2026-12-06: wiring first, foot the next day). The ankle motors
     are off either way; it weighs a lighter shin (still well inside its checks). The free cranks on M04/M05 must not
     be able to flop into a wire. Run it again once the foot is on, because the weights change.
     **Hand check first (motors off):** swing the hip through its range and fold the knee at a few hip angles. Check:
     - the leg lifts away from the bench;
     - going the other way, it reaches its −5° stop without touching the bench edge. Otherwise the tool takes the
       bench for the stop;
     - no lead pulls tight or gets pinched in the knee;
     - the WAGO nuts and the adapter are taped down, so a tug lands on the motor leads, not on the thin CAN wires.
  4. **Faster and faster** (the walk ladder) only after step 3 looks right. In the simulator the heavy leg climbs to
     2× slower than the real walk, then stops itself: it predicts full speed would need too much torque.
  5. **Whole leg walking in the air** (from M02's page, "Whole leg walking in the air", built 2026-12-07 and tested in
     the simulator only). All four motors, the foot included:
     - every motor powered but limp: circle the foot and end on the toe-up + long-rod-side-up corner (as in ankle
       swing). It checks the stops and that the ankle's stride fits inside them;
     - or (since 2026-12-07) "Calibrate the ankle from the recording, run #" = a "Move the foot by hand" run: no circling,
       hands off, same power-on check as the ankle swing; a clean run puts the mark back;
     - **Run 188 (2026-12-07): passed**, ankle from recording 183: hip within 0.8°, knee 0.7°, foot 1.3°, hip peak
       5.5 N·m, ankle 0.5 N·m, 1 missed reply of 736;
     - it says LET GO: step back. 5 seconds later all four switch on, the foot goes level and is held there;
     - the knee and hip find their stops and weigh the leg, as in Walk in the air (now with the foot held, not loose);
     - two strides at 1/8 speed with the foot doing what the simulator's foot does: 10–21° toe up and a few degrees of
       roll, relative to the shin;
     - the foot back to level, the leg set down, all four off.

     The four commands go out **in pairs** (hip + knee, then the two ankle motors) at 50 Hz: the adapter loses the
     4th of four sent back to back (bus tests 157 / 159). Anything wrong stops it; the ankle motors switch off first
     (the foot hangs loose) and the hip and knee carry the leg down.
     **Before it:** the new D5 (outboard roll stop) and the new cranks on; the bus test with all four (it now tries pairs
     first and records a lost motor instead of stopping); ankle swing working; a photo of the set-up to Claude.

## Wednesday: the steel parts

- **Axles:** the ISO 7379 8x30 M6 (pitch) and 8x40 M6 (roll) shoulder bolts, with M6 nylocks, replace D12, D13 and D14.
- **Rods:** rod ends on M5 threaded rod with jam nuts, set to the same centre distances as the printed rods: **132.1**
  (motor side) and **79.9 mm** (bearing side). No printed gauge is needed: calipers do it (below).
  1. **Check one rod end** (the CAD assumes the standard SI5T/K):
     - overall length, from the end of its threaded neck to the far edge of the head, should be about **36 mm**. So
       the ball's centre sits **27 mm** from the neck's end (36 minus half the 18 mm head);
     - thread depth: screw the rod in by hand until it stops, mark the rod at the neck, unscrew it and measure from
       the tip to the mark. **Measured 2026-12-06: 36 mm overall and 12 mm of thread** (the builder's uxcell PHSA5).
  2. **Cut lengths** (with 27 and 12; each end then screws in about 10 mm, leaving 2 mm to adjust either way):
     - **long rod (motor side): 98 mm**;
     - **short rod (bearing side): 46 mm**.

     Both fit out of one 250 mm rod. If your measurements differ, the formula is: centre distance − 2 × (centre to
     neck end) + 2 × (thread depth − 2).
  3. **Cutting:** mark the length and run a nut on past the mark. Clamp the rod in the vice (padded) and cut with a
     hacksaw or a Dremel cut-off wheel (glasses on). File the end flat with a small chamfer, then unscrew the nut over
     the cut to clean the threads.
  4. **Setting the length:**
     - a jam nut onto each end of the rod, then a rod end onto each end, screwed in the same amount;
     - lay it flat: both heads flat on the table, so the two ball holes are parallel (like the printed rods);
     - push an M5 screw or a 5 mm drill shank through each ball and measure across the **outside** of the two shanks:
       **137.1 mm** (long) and **84.9 mm** (short), the centre distance plus 5. Or overall, from the end of one head
       to the end of the other: **150.1 mm** and **97.9 mm** (centre distance plus 18);
     - turn one rod end in or out (half turns) to get there, keeping at least 6 mm of thread in each end;
     - tighten each jam nut against its rod end's neck with two spanners (hold the rod end, turn the nut). Re-measure.
     - Lay each one next to its printed rod as a last check: the holes should line up.
- **Threadlocker:** blue on the crank pins and yoke pins this time.
- **Then:** redo the Part 5 and Part 6 hand checks.
