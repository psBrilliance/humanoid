# Leg D hip on the bench stub: assembly (H1-H12, yaw M01, roll M06, pitch M02)

Pictures:
- `assembly/pictures/H_hip_steps.png`: **the 8 steps below**, each step's parts in colour on top of what's already on
  (made by `assembly/pictures/H_hip_steps.py`).
- `prints/hip/H_hip_exploded.png`: every piece pulled apart along the way it goes on.
- `prints/hip/H_hip_outline.png`: the hip as labelled outlines from outboard, front and inboard.
- `prints/hip/H_hip_assembly.png`: put together, from the front-outboard and from behind-inboard.
- `prints/leg/L_leg_D_with_hip.png`: the whole leg hanging from the hip (how it attaches to the leg).
- `prints/hip/H_hip_cables.png`: where the four leads run.
- `prints/hip/H_hip_stops.png`: each joint at its stops.
- `assembly/pictures/hip_vise_arm.png`: **how it sits in the vise** with H12: the vise grips H12's arm on the inboard
  side, so the vise and bench are beside the leg and the pitch swings along the bench edge.

**Big picture.** The hip replaces the rig's L4a/L4b. The **yaw motor (M01)** sits on top with its output facing down,
in the bench pelvis stub (H8). H12, a cap on H8's post with an arm out the inboard side, is what the vise grips. Under it hangs the yaw link (H5 + H6 + H7), which
carries the **roll motor (M06)** behind the hip, output facing forward. The roll motor turns the roll link (H1-H4 +
H11), which carries the **pitch motor (M02)** outboard. The thigh hangs from M02 exactly as it hung on the rig: T1
on M02's output, T2's 608 on a shoulder bolt, now through H2 instead of L4b. Leg D below the hip doesn't change.

**Order matters.** I checked every screw in the CAD for room to get a key in. Several get covered by later parts:
- H5's yaw-output screws and H9's front column screw get covered by H7.
- The H10 screws get covered by the roll link.
- H7's two screws and the roll shoulder bolt get covered by H11.
- T1's output screws get covered by T2.

Follow the steps in order and every screw is reachable.

## Hardware

- **M3x12 + M3 washer x 16:** 6 yaw motor (H8), 6 roll motor (H6), 4 pitch motor (H1). The rig's L4a M3s can be reused.
- **M4x16:**
  - With washers, 6: H5 onto the yaw output.
  - Without washers, 31:
    - 6 for H3 onto the roll output;
    - 4 for H5 into H6;
    - 2 for H7 into H5;
    - 3 for H9's columns;
    - 4 for the two H10 blocks;
    - 5 from H1's outer face;
    - 5 from H2's outer face;
    - 2 as H12's set screws.
- **Reused from the rig:** T1's 6 x M4x16 + washers (onto M02's output), T2's 3 lap screws, L4b's shoulder bolt +
  nylock (H2's pitch axle).
- **New:** 1 shoulder bolt ISO 7379 8x16 + M6 nylock (the roll axle in H7).
- **Bearings:** 1 x 6808-2RS (H9), 1 x 608-2RS (H4).
- **M4 heat-set inserts x 25:**

  | Part | Inserts | Where |
  |---|---|---|
  | H8 | 3 | the column pads, underneath |
  | H9 | 4 | underneath, for the yaw stops |
  | H5 | 2 | underneath, at the front, for H7 |
  | H6 | 4 | the lug tops; the holes are 13 deep because H5's screws pass through |
  | H3 | 4 | 2 in each side face |
  | H4 | 2 | one per side lug |
  | H11 | 4 | 2 in each end face |
  | H12 | 2 | from below, into its two rails |

- **Tools:** a 3 mm hex key; a long 3 mm key or ball driver for step 2 (the screws sit 26 mm deep in H5's journal); a
  2.5 mm key for the M3s; a 4 mm key for the shoulder bolts; a 10 mm wrench for the nylocks.

## Before you start

- **Inserts:** all 25, as above.
- **Bearings:**
  - Press the 6808 into H9 from below, onto the lip, pushing on the outer race only. C6a: "snaps in tight".
  - Press the 608 into H4 from the chamfered side, onto the lip. Its pocket is the PETG 22.15 that snaps in snug.
- **Fit check:** slide H9 (6808 in) onto H5's journal by hand.
  - It should slide on with no rocking; C6b at 40.1 was "a perfect fit".
  - If it rocks or clicks, stop and tell me: the journal is the yaw joint's only bearing surface.
- **H6:** this morning's print has one lug corner lifted a little.
  - Check that the roll motor seats flat in its ring.
  - Check that H5 sits flat on both lugs in step 4.
  - If either rocks, use a shim or reprint it; don't force it.

## Part 1: leg D off the rig (power off, all four XT30s unplugged)

1. Remove L4b:
   - Take out the 2 x M4 from L4a's outside face.
   - Take the nylock off the pitch axle, from the open middle between T1 and T2.
   - Pull the shoulder bolt and lift L4b off.
   - **Keep the bolt and nylock:** H2 uses them.
2. Hold the leg up (a box under the foot is enough). Take out T2's 3 lap screws, from T4D's inner face, and slide T2
   out the front.
3. T1's 6 output screws + washers out (now reachable from the inside). The leg (T1 + knee + shin + foot) comes off M02:
   lay it down.
4. M02 out of L4a (its M3s + washers). L4a comes out of the vise; the rig is done.

## Part 2: the stack (steps 1-6 in `H_hip_steps.png`)

**Step 1. Yaw motor (M01) into H8, H12 onto the post.**
- On the bench: motor output down into H8's ring, XT30 pointing **outboard**, to the side away from H12's arm: about
  90° round from the post (102° in the CAD), not straight back. The holes repeat every 40°, so a wrong turn still
  bolts in: check before the screws.
- 6 x M3x12 + washers from below through the ring into the motor's front face. Snug, star pattern.
- Slide H12 onto H8's post from the front, open end first, its arm on the **inboard** side. It goes on until the post
  touches H12's front wall.
  - The post's bottom edges sit on H12's two rails. H9's front column will pass up between them.
  - 2 x M4x16 up through the rails as **push screws**: the post has no holes; the screw tips press on its flat
    underside and squeeze it up against H12's roof (`assembly/pictures/h12_set_screws.png`). They are what holds the
    hip still: tighten both **firmly and evenly**, until the hip can't rock in the cap by hand (firm, not so hard the
    inserts pull out of the rails). Left loose, the post can rattle in the cap.

**Step 2. H5 onto the yaw output, with H9 riding on its journal.**
- H5 plate-down on the bench, journal up. Lower H9 (6808 in, flat side down) over the journal until the 6808 sits on
  H5's shoulder.
- Clamp H12's arm (`assembly/pictures/hip_vise_arm.png`). The arm points straight **into** the bench, the hip hangs
  off the front edge, its front points **along** the edge, and the bench is on its inboard side. Two ways to hold it:
  - **Vise:** the jaws go on the arm's front and back faces, over its last 60 mm (the far end), so the jaws must run
    front-to-back. The builder's vise is mounted the usual way, jaws along the bench edge (photo 2026-12-10,
    `assembly/photos/2026-12-10_legD_leads_4.jpg`). It swivels (the builder): turn it 90° for the hip tests.
    - Put **4 to 8 cm of the arm's end** in the jaws, the arm's top level with the jaw tops.
    - The hip's centre (the yaw axis) must hang **at least 9 cm out from the bench edge**. The arm reaches 17 cm from
      it, so the front of the jaws can sit **up to ~4 cm behind the bench edge**. The vise sits a little back
      (the builder): if it's further back than that, use the clamps below instead.
    - The vise's body must stay 9 cm or more from the hip's centre too (the hip reaches 7-8 cm inboard below the arm).
    - Put a 48 mm thick scrap in the other end of the jaws if the arm only fills one end, so the jaw doesn't rack.
  - **Clamps (no swivel):** lay the arm flat on the bench top pointing straight in and clamp its end down with one or
    two C- or F-clamps. The bench edge (and any apron under it) must be **at least 9 cm in from the hip's centre**
    (the yaw axis): the roll motor reaches 8.1 cm inboard at full yaw. That leaves ~8 cm of arm on the bench for the
    clamps. (Checked in the CAD with one joint moving at a time, as hip-feel does; roll fully in *and* pitch fully
    forward together would bring the knee 15 cm in at apron height.)
  - This turns the leg a quarter turn from leg D's rig: L4a hung with its pitch axis along the edge, so its swing
    went toward the room and the bench; now the swing runs along the edge.
  - The whole leg hangs ~63 cm from the cap's top to the sole.
  - Keep clear about 50 cm ahead of the leg and 32 cm behind it (pitch). Facing the bench, this left leg's toe
    points to **your left**: 50 cm clear to your left of the hip, 32 cm to your right, from the bench top down.
  - Keep clear about 22 cm in under the bench: when it's rolled fully inward, the foot goes there.
  - Why the arm: clamped by the post itself, the leg faced the vise, and the pitch test's 80° forward swing ran into
    the vise and bench edge (`hip_in_vise.png`).
- Lift H5 + H9 up under the yaw motor:
  - H5's centring boss goes into the output recess; turn the output by hand to line up the 6 holes.
  - 6 x M4x16 **+ washers**, up through H5's journal holes from below (the long key).
- Do this before H7 (step 5): H7 covers these screws.

**Step 3. H9's columns, then the yaw stops.**
- Turn H9 so its 3 columns sit under H8's 3 pads: 3 x M4x16 up through the columns from below.
- The two H10 blocks under H9, where the inserts are: 2 x M4x16 each, from below.
- Check: H5's front tab swings between the two blocks, about 30° one way and 42° the other.

**Step 4. Roll motor (M06) into H6, H3 on it, then up under H5.**
- On the bench: roll motor front face into H6's ring, XT30 pointing **up**. 6 x M3x12 + washers.
- H3 on the roll output: centring boss into the recess, 6 x M4x16 **WITHOUT washers**. With washers, the heads would
  sit into the side inserts.
- H6 up under H5's back: H6's flat top against H5's underside, the motor's top up through H5's notch.
- 4 x M4x16 **down** through H5's back lugs into H6's lug inserts (from above: there's room beside the yaw motor).

**Step 5. H7 and H4 (the roll axle).**
- H7 up under H5's front, its nose pointing forward under H5's tab: 2 x M4x16 from below into H5's inserts.
  Do these before H11 (step 6): H11 covers them.
- H4 (608 in) behind H7's plate, flat bottom down, lugs to the sides.
- The **new** shoulder bolt from the front through H7's plate into H4's 608.
- M6 nylock on behind the bearing, between H4's lugs: hold it with the 10 mm wrench from below. Snug: H4 must still
  turn freely.
- This is the last moment the bolt can go in: H11 sits right in front of it.

**Step 6. M02 into H1, H1 onto the roll link, H11.**
- On the bench: M02 front face into H1's ring, XT30 pointing **forward**: right beside H1's small front ear (the
  tab with two holes that bolts to H11), away from H1's big square corner (picture `assembly/pictures/H1_M02_plug.png`).
  4 x M3x12 + washers.
- Turn H3 (on the roll output) until its lugs hang straight down, and H4 (on the roll axle) until its lugs stand
  straight up and down.
- H1 is a side plate: hold it (with M02 in it) flat against the **outboard side faces** of H3 and H4, the faces with
  the brass inserts. H1's big square corner covers H3, its flat top runs along the top of H3 and H4, and M02 hangs
  below. 3 x M4x16 from H1's outer face, just above M02: 2 into H3's side inserts (one above the other), 1 into H4's
  (picture `assembly/pictures/H1_onto_H3_H4.png`). H2 goes on the inboard faces the same way in step 8.
  **The two into H3 are what make the roll motor turn the leg** (H3 sits on M06's output; picture
  `assembly/pictures/H3_roll_drive.png`). Without them the leg only pivots on H4's bearing and M06 turns H3 by
  itself (leg D, 2026-12-12: "H3 doesn't seem to connect to anything").
- Hold H11 against H1's front ear, its trough hanging down and back: 2 x M4x16 from H1's outer face into H11.
  - The lower one goes in before M02's plug: the plug covers it.

## Part 3: the leg on (steps 7-8)

**Step 7. T1 onto M02's output.**
- Lift the leg (still without T2) up under the hip and hold it there: a box under the foot, or a second pair of hands.
- T1's hub onto M02's output (centring boss into the recess), its bar hanging **straight down**.
- 6 x M4x16 + washers from the inside (the side where T2 goes).

**Step 8. T2 back in, H2 on.**
- T2 slides in from the front between T1 and T4D: lap against T4D's lap, 608 on the hip axis. 3 lap screws from
  T4D's inner face, **loose**.
- H2 against the inboard side, with **T2's bar between H2's two stop blocks**. This is the same rule as L4b. If the
  thigh is on the wrong side, the stops never catch it.
- L4b's shoulder bolt from H2's outer face through H2 into T2's 608.
- 5 x M4x16 from H2's outer face: 2 into H3, 1 into H4, 2 into H11.
- Nylock on the shoulder bolt from the open middle between T1 and T2, snug.
- Now tighten the 3 lap screws: the thigh settles onto both axles first, so it doesn't twist.

## Part 4: leads (`H_hip_cables.png`)

Leg D's thigh has no channel yet (the right leg's will). For now, the knee and two ankle leads:
1. Come up the thigh as they do now. Just below the hip, bring them in between the thigh plates, **in front of** the
   pitch axle, and leave a loose loop there: the thigh swings 80° forward and 40° back.
2. Go up into H11's trough from its open back.
3. M02's lead runs from its forward-pointing plug up into the groove under H11's bar (press it in from below, front to
   back), and joins them in the trough.
4. All four leave the trough's top together and cross the roll axis in front of the roll axle. Leave a free loop
   there.
5. They come up into H7's nose from underneath, behind the narrow part, then press up through its 4 mm slot and run
   forward out of the nose. Leave a loop for the yaw.

The roll motor's lead goes straight up at the back; the yaw motor's leaves outboard. Messy is fine on this prototype,
as long as no lead is tight anywhere in the next check.

## Checks (hand only, power off)

- **Pitch:**
  - The thigh swings from about 80° forward to 40° back and lands on H2's blocks.
  - It doesn't rub H11, H4 or the M3 heads.
- **Roll:**
  - Push the leg sideways. About 30° outward and 25° inward, the tops of H1 and H2 land flat on H7's two slopes.
  - H4's 608 turns smoothly, and nothing touches the thigh's top.
  - **M06 is connected:** as the leg rolls, H3 turns with it (and you feel the roll motor's slight cogging). If the
    leg rolls and H3 stays put, H1 and H2 aren't screwed into H3's sides (step 6 / step 8).
- **Yaw:** H5's tab lands on each H10 block, about 30° toe-in and 42° toe-out. It turns smoothly with no rocking.
- **Leads:** at every stop of every joint, each lead still has slack. Check pitch fully forward and roll fully
  outward especially.
- Then: XT30s in (M01, M06, M02 and M03; **M04 and M05 stay unplugged** for the hip test), and send me a photo of the
  setup in the vise before anything powers on.

## Then (only on the builder's "go" for each run)

- Robot Lab Scan should show 1, 2, 3 and 6.
- **Hip by hand first** (Robot Lab, read only, nothing switched on): "Hip: move it by hand" from M01's page (the
  yaw), then M06's (the roll), then M02's (the pitch). Follow its moves one at a time. OUT = the side M02 is on,
  FORWARD = the way the toe points. It shows which way each motor turns its joint and where the stops are, and
  catches a joint whose motor doesn't turn with it.
  2026-12-12: the builder set the leg up facing them (the toe toward the builder), not side-on as the keep-clear line above
  assumes: fine by hand; recheck the clearances that way round before any powered run.
- Hip-feel order (powered), from each motor's page (the joint and the held motors follow the page):
  1. Yaw: M01, the toe anywhere between its stops (it searches the whole range). Nothing held.
  2. Roll: M06. Nothing held.
  3. Pitch: M02, holding M03 (the shin straight), M06 and M01 (as the thigh comes up level nothing keeps the leg
     centred sideways: a limp roll would let it flop to a roll stop).
- Watch the first move of each. On the roll, say which way the leg went first.
- Stand off to the side, not in front of the leg: facing it (the toe toward you), the pitch lifts the foot ~48 cm
  straight toward the front and ~32 cm back under the bench; the roll swings it ~26 cm to the M02 side and ~22 cm to
  the other (`pictures/hip_powered_keep_clear.png`).
