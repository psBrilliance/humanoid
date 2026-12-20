# Leg design (round 1: "make it line up")

Status 2026-11-29: **L4 knee test printed, assembled and powered** (two Robot Lab knee swings on M02: stops 117 deg apart, repeatable to 0.5 deg, no catch points at 57 deg/s). **L2 full leg started:** the knee's joint is now the reusable standard joint (`leg/joint.py`); the shin and thigh are designed (a 3-joint bench rig with the knee test's parts as its hip and foot stub); the ankle and hip need a decision on crossing axes. Earlier: **L4 knee fit test designed** (below; print after the 608s arrive). 2026-11-22: **layout study done; leg-length study done: C (long legs) chosen by the builder** ("the clear winner by a long shot"); Gait2-C fine-tune done (new best walk). ABS confirmed for motor-touching parts. No printable leg parts yet.

## Decisions
- **Priorities (the builder, 2026-11-29): motor health first** (least stress and heat on every motor), then a human look, then compactness. A bigger, taller or heavier robot is fine, and so are redesigns and retraining.
- **Ankle: push-rods (recommended 2026-11-29 from those priorities; the crossing-axes question below).** Both ankle motors move up the shin and drive the foot through two rods around a small cross joint: they share the toe-up/down load (the walk's most loaded joint), the rod levers can add leverage over the small ankle range, and the lighter foot eases the hip and knee. The hip keeps direct drive (offset axes if needed). So the shin is redesigned; S1-S4 are on hold, and the first rig is the thigh only.
- **12 joints, 6 per leg** (the builder, 2026-11-22). He bought 12 ROBSTRIDE 01s; the 10-vs-12 comparison is skipped. Ankle roll helps against sideways leash tugs and on uneven ground.
- **Direct drive everywhere for round 1.** Each motor's output turns its own joint, with no rods or belts. It maps 1:1 onto the simulator and is the simplest thing to build and debug. A rod-driven ankle is the round-2 upgrade (see open issues).
- **Same joint order as the trained walk:** hip yaw → hip roll → hip pitch → knee → ankle pitch → ankle roll. The roll and pitch axes cross at the hip and at the ankle.
- **Motor placement** (left leg; the right is mirrored). Shared numbers live in `sim/src/humanoid/v1/layout.py`.

| Joint | Motor sits on | Where |
|---|---|---|
| Hip yaw | Pelvis | Axis vertical, output down |
| Hip roll | Yaw bracket | Axis fore-aft, **behind** the hip |
| Hip pitch | Roll bracket | Axis sideways, **outboard** of the hip |
| Knee | Thigh | Outboard, at the knee |
| Ankle pitch | Shin | Outboard, at the ankle |
| Ankle roll | Ankle bracket | Axis fore-aft, **over the heel** |

- **Materials** (confirmed 2026-11-22 on the ABS motor stand: prints true to size with the 0.5% correction, motor and screws fit first time): **ABS** for every part that touches a motor (heat), PETG for parts away from the motors, TPU for foot pads. PA6-CF is a later upgrade.
- **Thigh and shin are pairs of plates** (a clevis). Each joint has the motor output on one side and an idler bearing on the other (AGILOped rule), so the plastic never hangs off the motor alone.

## L2 full leg (started 2026-11-29)
**Approach:** every pitch and roll joint is the **standard joint** in `leg/joint.py`: the knee test's joint, made reusable. The knee test is rebuilt from it with identical parts (every volume equal to 4 decimals, all checks pass). A joint gives four features in its own frame: parent outer (ring + cup on the motor), parent inner (axle plate, inner-race boss, stop blocks), child outer (hub on the output) and child inner (608 hub). Each feature is solid to add plus holes to cut, so a link fuses its features with its own plates and beams first and cuts every hole last. `joint.sweep` checks a child through its range and that the stop blocks are what it hits.

**Links (left leg; the right is mirrored):**
- **Shin:** knee child at the top (hub on M4's output + 608 hub), ankle-pitch parent at the bottom (ring + cup on M5, axle plate + stops). Outer and inner plates bridged in the open middle. The outer plate has to step out from the hub level (y 8.5..20.5) to the ring level (y 22..26) between the joints, outside the thigh's ring/cup sweep (R 46 + 1.5).
- **Thigh:** hip-pitch child at the top, knee parent at the bottom. Same pattern as the shin.
- **Ankle link + foot:** the ankle-pitch child carries the ankle-roll motor (M6, over the heel); the foot is the ankle-roll child plus a sole with TPU pads.
- **Hip:** the yaw cartridge (M1 in the pelvis, output down, a 6808-2RS as its second bearing), the roll link (M2 behind the hip) and the pitch bracket (M3 outboard). **Designed 2026-12-06** (section "Hip" below): roll axis 40 mm above the pitch axis.

**Rules carried over from the knee test:**
- **Hard stops on every joint** at the ends of the ranges below: the power-up reference. The knee's stops repeat to 0.5 deg, so at power-up the robot can feel each joint onto a stop and zero it there (the "Knee swing" search, 1 N*m), with no calibration stand.
- **XT30 direction per motor** (`Joint.spin`, steps of 40 deg) picked for the cable run.
- **Motor housings open to air;** room for a fan + shroud (the armor plate) at the knee and ankle-pitch motors, the hottest. F1 adds ~30 mm outboard.
- **ABS** for every part touching a motor.

**Order:** shin, then thigh (both use parts on hand: 608s, shoulder bolts), then ankle + foot, then the hip (needs the 6808s). First print and test: thigh + shin with the knee and ankle-pitch motors, on a stand.

**Shin: designed 2026-11-29** (`leg/shin.py`, `./cad/run build leg` -> `prints/leg/`). Four flat-printing ABS pieces, each a knee-test twin, because a one-piece shin would be stepped (inside the thigh's plates at the knee, outside the ankle link's at the ankle) and couldn't print without supports:
- S1 knee end outer (= L4c: hub on the knee motor's output) and S2 knee end inner (= L4d: 608), with bars down to the laps;
- S3 ankle end outer (= L4a: ring + cup on the ankle motor, beam up) and S4 ankle end inner (= L4b: ankle axle plate, stops, column to S3);
- they overlap at y -60..-95 (outer lap S1/S3, inner lap S2/S4) with 3 x M4 x 16 into inserts each; 2 x M4 x 16 hold S3 to S4's column.
Ankle pitch: stops at -40 / +25 deg (CAD range -35..+20), ankle motor turned like the knee's (XT30 up the shin), its front M3s at 0/40/80/120/160 deg (the rest lie in the ankle link's sweep). Checks pass: the knee swept against the knee test's thigh with the ankle motor riding on the shin, and a stand-in ankle link swept against the shin's ankle end; >= 1.5 mm everywhere and the stop blocks touch first, both joints. Solid mass 254 g (100% infill upper bound; S4's column and plate are the place to lighten later). It could be tested on the knee test's thigh (S1/S2 replace L4c/L4d) with a second motor at the ankle.

**Thigh: designed 2026-11-29** (`leg/thigh.py`, same `build leg`). The same Link recipe (`leg/link.py`, which the shin now uses too; the shin's pieces came out identical): T1/T2 at the hip end ride on the hip motor's output and a 608 exactly as L4c/L4d did, T3/T4 hold the knee motor and the knee axle + stops (-5 / +110) exactly as L4a/L4b did. Solid mass 264 g.

**3-joint bench rig (until the hip is designed):** the knee test's L4a/L4b with M02 stay in the vice as the rig's "hip" (stops -5 / +110); T1-T4 thigh + knee motor (M03); S1-S4 shin + ankle motor (M04); L4c/L4d move down as a foot stub. Checked: the rig hip swings the whole straight leg between L4b's stops, the shin swings against the thigh's knee end, the ankle swings the stub; >= 1.5 mm everywhere, stops first (`tests/test_thigh.py`). Picture `prints/test-rigs/leg-rig/L2_rig_3_joints.png`. All 8 new pieces are one ABS plate if the slicer can nest them (bounding boxes 289 x 294 mm with 5 mm gaps; otherwise thigh and shin on two plates). **Before powering the rig:** the swing/soak tools assume gravity is negligible (true for the knee test's light shin). The rig's leg weighs ~1.5 kg below the hip and ~0.7 kg below the knee, so the 1 N*m touch would take its weight for a stop. They need gravity handling first (feed-forward from the pose, or a touch that looks for a sudden rise instead of a level). **Done for the 2-joint rig (2026-11-30):** `robstride_move.py hip-swing` (Robot Lab "Hip swing (2-joint rig)"): stops found by a torque rise over the last second's baseline (0.5 N*m for 0.1 s; runs 127/128 show creep noise never 0.06 over it for 0.1 s), the leg's weight fitted from the two creeps (torque = a sin p + b cos p + friction x direction), carried as feed-forward in the swing (the 1.5 N*m abort counts what goes beyond it), parked where the leg hangs, lowered there after an abort (not after STOP). Offline check against a simulated pendulum leg: `python3 pi/test_robstride_move_sim.py`. The knee (M03 + L4c/L4d stub) uses the normal knee swing/soak; no hip soak yet. **On the bench (2026-11-30):** knee swing M03 #134 range 117.7 deg; hip swing M02 #138 with the leg hanging: the leg takes **1.41 N*m to hold level** (fit RMS 0.14, friction 0.17), swung 3 x carrying it, worst 0.66 N*m beyond the weight. Its bent side met something at 104 deg, 11 deg before L4b's stop (most likely the bench: the vice sits too close to the table edge). The leg hung ~5 deg past the straight stop (the clamp tilts it), so parking 8 deg short let it fall onto the stop at switch-off (~0.4 rad/s); fixed the same day: the tool now sets it down on the stop (sim test `test_leg_hanging_past_the_straight_stop_is_set_down_on_it`), and asks the CAN-timeout read-back up to 3 times. **Walk in the air (2026-11-30):** `robstride_move.py leg-walk --id 2 --knee-id 3` (Robot Lab "Walk in the air", from
M02's page): both motors in one 100 Hz loop on one bus (the tool now keeps the other motor's replies instead of dropping
them), following one stride of the leg D sim's left hip flexion + knee bend (`sim/scripts/export_stride.py`: 0.86 s, hip
-3..23 deg, knee 20..52 deg, peak 2.1 / 4.7 rad/s), slowed 8x (6x at most: joints <= 0.8 rad/s). Only the straight stops are searched (the vice is ~109 deg out on the
bench): the knee's first (hip off), then the hip's, a 52 deg lift out and back at a crawl to learn the weight (both ways),
a check that the leg hangs at the straight stop (the direction check), then the walk with the hip carrying the weight; rig hip = 35 deg - walk flexion so thigh and stub fold the human way round. Checked offline
against a simulated 2-joint rig (`test_robstride_move_sim.py` LegWalkTest: tracking < 1 deg, a snag mid-walk, a sideways
clamp, reversed motors, a silent knee). **First try, run 142:** stopped 1.2 s into the walk on "hip: no feedback":
with two motors the tool polled them one by one, so the hip's reply, read during the knee's poll, sat in a stash until
the tick timed out and the next command made it stale (the hip lost 2 replies in 3; the loop ran at ~50 Hz). Fixed by
reading the bus once per tick for both (`poll_all`); the tests now run the real Motor class over a simulated adapter
(`SimSerial`: one command at a time, ~2.3 ms per reply, frames split across reads, the motors' canTimeout): 100 Hz,
no lost replies, 3% random losses ride through. The same tests found that a refused walk let the leg go part-way up;
it is now carried to where it hangs first. **Run 144 (2026-11-30): the first two-joint walk on the bench, done.** 2 strides of 6.9 s;
hip within 1.5 deg of its path (RMS 0.5), 0.68 N*m beyond the weight at most; knee within 1.0 deg (RMS 0.5), 0.55 N*m at
most; weight 1.59 N*m level (from the 52 deg lift). The bus: replies 2.2 ms (hip, sent first) / 4.3 ms (knee) median, 4.9
max, but in 11.6% of ticks both replies came after the 8 ms window (always single-tick gaps), so the loop ran at 88 Hz
effective. Harmless at 1/8 speed; watch it before adding motors: if each motor costs ~2.2 ms on the USB adapter, 12 would
need ~26 ms per tick (~38 Hz). **Bus test, run 146** (`robstride_move.py bus-test`, both motors on, nothing driven): at 100 Hz,
one write per motor lost 16% of replies (the run-144 problem), **one write for both lost none** (hip 2.2 ms, knee 4.1 ms
median, 4.9 max). The adapter still answers one motor at a time, ~2 ms each: 2 motors top out near 120-250 Hz, and 12
on one adapter would take ~24 ms a round (~40 Hz). The walking policy runs at 50 Hz (timestep 5 ms x decimation 4) and
the motors close their own PD loop between commands, so **one adapter per leg** (6 motors, ~12 ms) fits; one for all 12
doesn't quite. The walk now sends both commands in one write. **Speed ladder** (`leg-walk --ladder 8,6,4,3,2,1.5,1`,
Robot Lab "Walk in the air, faster and faster"): the real stride at rising speeds, with the torque to accelerate the leg
fed forward (J_hip from the measured weight x 0.19 m + 0.003 rotor; J_knee 0.003); after each speed it predicts the
next (what grows with speed ~ speed^2 above the slowest rung's floor) and stops climbing if a joint would stray > 8 deg
or need > 1 N*m beyond weight + acceleration (99% of ticks). Simulated rig: climbs to full speed (hip within 1 deg, knee
2.4) and stops at 2x for a leg 4x harder to swing. **Run 148 (first ladder on the bench):** climbed 8x -> 1.5x cleanly (hip within 1.3-1.7 deg,
knee 1.0-3.0, beyond weight + acceleration <= 0.61 N*m in 99% of ticks, 0% late at ~97 Hz); at 1x (the sim's own speed)
it stopped after 1.2 s: the hip's feed-forward jumped ~1 N*m per tick (the Catmull-Rom curve's acceleration steps at
every sample; at full speed they're 64x the 8x ones) while the torque reading trails, so one tick read -1.59 N*m
"beyond". The builder: "a little jerky" and "stayed in the middle range". Causes and fixes: the hip was under-damped (kd 0.5
with kp 20 and J ~0.032: zeta ~0.3, its speed ringing at ~4 Hz at every rung) -> the walk's kd now aims at zeta 0.8 per
joint (hip ~1.3); the stride is 8 Fourier terms (smooth to the acceleration; within 0.2 / 0.5 deg of the sim's samples);
the walk's torque check compares 30 ms averages (plus the instant 4 N*m limit); the speed-up at each rung takes about one
stride, not 1.5 s (so the top rung really runs at speed); and `--span full` stretches the stride to hip 10-80 and knee
5-100 deg (the weight lift then goes to 90; the vice is ~100), its ladder capped by the 6 rad/s joint limit at ~2.3x. **Runs 150 / 151:** both ladders done (walk angles to full speed: hip within 1.3 deg, knee 4.2;
full range to the 6 rad/s cap at 2.28x: hip 1.8, knee 4.2). The builder: it "pulses" at slow speeds, smoother when fast but
not super smooth. Speed wobble (position-derived, RMS vs plan) at 8x: hip 0.075 -> 0.039 rad/s from the damping fix,
knee unchanged ~0.06 (its kd stayed 0.5). Web search (no RS01-specific reports; general servo practice): low-speed
roughness = stick-slip friction (bench: 0.195 static vs 0.09-0.17 running), too little damping for the stiffness, and
stepwise setpoints; fixes = friction feed-forward, damping matched to inertia, smooth/leading setpoints. Found my walk
inertia guess (0.003) was wrong: the bench's step fits (0.010, the sim's ROBSTRIDE_01_MEASURED) and run 148's ringing
(hip 3.5 Hz -> 0.041, knee 6.5 Hz -> 0.012 at kp 20) agree on ~0.010 for the rotor. Now: J_ROTOR 0.010, J_KNEE 0.0105
(knee kd 0.5 -> 0.73, hip 1.32 -> 1.42), 70% of the friction fed forward (tanh over 0.05 rad/s), targets 7 ms ahead,
wobble reported per rung, LADDER_TQ 1.2. Simulated rig with static friction: knee wobble at 1.5x 0.112 -> 0.079. **Run 153** (with those): full speed again; knee wobble 8x 0.061 -> 0.044, 1.5x 0.238 -> 0.118,
full speed 0.496 -> 0.222 rad/s; full-speed tracking hip 1.3 -> 0.8, knee 4.2 -> 2.2 deg. The builder: the pulsing is pretty much
gone when fast, still there when slow (~0.04 rad/s at 2-7 Hz): **parked** (Robot Lab, Robot program phase: "Smooth joint
motion at slow speeds", with the next ideas: stiffer kp 30-40, 200 Hz pipelined commands, a Stribeck friction model, a
cogging map, the RS01's own loop/filter parameters). Run #137 (rig upside down, leg pointing up) showed the safety check: the fitted hanging point fell outside the stops, so it refused to swing and put the leg back where it started.

**Push-rod ankle sizing (2026-11-29, `leg/pushrod.py`, data from `sim/scripts/ankle_loads.py` on the Gait4-C walk, no retrain).** Recorded both ankles' angle, speed and torque every step over the gamepad mix (128 robots, 53 s), without and with random shoves. Today's direct drive: ankle pitch peaks 14.3 N*m (17.0 with shoves: the motor's limit), RMS 2.17 / 2.31; roll peaks 6.7 / 7.8, RMS 1.4. Two motors on the shin, cranks r_c, rods to the foot r_f behind the ankle and +-d apart, mapped through J (tau_joints = J^T tau_motors). Chosen: **crank 35 mm, foot lever 44 mm (leverage 1.25), rods 60 mm apart, rods ~110 mm, stops at the CAD range (pitch -35..+20, roll +-20)**: busiest motor peak **8.5 N*m** (was 17), RMS **1.42** (was 2.31, so ~60% less heat), motor speed 99.9% ~5.4 rad/s (16% of no-load), rod force **<= ~250 N** (99.9%: 195 N), the rods keep >= 0.61 of the crank as lever arm over the whole stop box (crank swing -53..+58 deg). More leverage (1.4-1.5) trims heat further but the levers get close to folding flat at the range ends; a wider stop range (-40..+25, +-25) caps leverage at ~1.0-1.25. **Rod ends:** M5 female rod ends (SI5T/K = PHS5 size, Amazon 4-pack $5.99, 2 packs) on M5 threaded rod with jam nuts; M5 bolts through the balls. M5 rod buckles near ~2 kN at 110 mm (pinned), ~8x the worst shove. **Rod-end tilt (`pushrod.rod_end_tilt`):** the motor-lever ends tilt < 1 deg, but the foot ends tilt ~9 deg walking, 19 with shoves, 21 at the stop corners, beyond standard rod ends (12-18 deg; the Amazon PHITUODA 4-pack says 13, and its listing contradicts itself on the thread) and DIN 71802 angle joints (15). So each foot end gets a printed yoke pivoting about the foot's x axis through the ball's centre; the rod end then only swivels a little. Rod ends: uxcell 4pcs SI5TK PHSA5 M5 female, right hand, with jam nuts (2 packs).

**Where the two ankle motors go (2026-11-30, `leg/calf_layout.py`, side-view study with real RS01 sizes).** A second bearing per crank makes each motor's stack ~100 mm along y, so two of them in the calf would reach the other leg; with each crank straight on its motor's output (fork centre 16.5 mm past the front face, rods at y +-30) a motor body spans -23..+13.5 (mirrored for the other) and the leg is ~82 mm wide (today's ~92). Stacked in the shin line they need a ~250 mm shin. Best found: **lower motor in the shin line 74 mm above the ankle (crank back), upper motor behind it as the calf, 126 mm up (crank forward), shin ~205 mm** (from 155): knee bends to ~98 deg before the thigh meets the calf motor, the foot clears the motors over -35..+20 (2.5 mm at the heel, toe down), ground clearance ~85 mm, calf ~160 mm deep. The upper (calf) motor drives the outboard rod, the lower the inboard one; each rod passes the other motor's body by y. Picture `prints/leg/L2_calf_layout.png`. Open for the builder: thigh length to match (human proportions), a second bearing on each crank (wider hips) or not, and the retrain.

**The builder's choices (2026-11-30):** taller is fine (thigh to ~210 for human proportions with the 205 shin; the robot becomes ~0.80 m); cranks straight on the motor outputs, no second bearing for now (test first, add one if needed); retraining is fine. **Sim variant D** (`sim/src/humanoid/v1/layout.py`): thigh 210, shin 205, both ankle motors on the shin at the calf positions (collision cylinders) with the rods as collision capsules, each ankle joint an equivalent actuator (`spec.pushrod_servo`: torque x2.5 / x1.71, inertia x3.1 / x1.47, friction x2.5 / x1.71 of one motor; a box of 25 N*m pitch / 12 roll keeps each motor <= 17), per-motor randomisation scaled the same way; 6.9 kg, 0.80 m; symmetric; stands. Training: `sim/logs/console/run_v3_D.sh` (Gait-D from scratch, Gait2-D fine-tune, then the comparison with Gait4-C in `sim/logs/console/compare_gait2_D.txt`, ankle motor loads through `pushrod.py`).

**Leg D result (2026-11-30, `sim/logs/console/compare_gait2_D.txt`, Gait2-D vs today's Gait4-C at 0.4 m/s):** walk as good or better (0.374 vs 0.379 m/s, stride 25.2 vs 25.5 cm, lift evenness 97% vs 90%, bounces 1% vs 2%, torso sway +-0.6 vs +-0.7 deg). Ankle motors through the rods (`pushrod.py` on `sim/data/ankle_loads_gait2D*.npz`, same gamepad mix): busiest motor peak 6.0 N*m vs 14.3 direct (10.3 vs 17.0 with shoves), RMS 1.47 vs 2.17 (~54% less heat); rod force peak 171 N walking, 449 N once under shoves (99.9%: 151 N): design the rod parts for ~500 N. Hips/knees: hottest RMS 61% of continuous vs 58% (right knee), but the right hip pitch / knee peaked at 91% / 85% while the left matched C: the walk is lopsided. Also the sim let the ankle reach +-57 / +-29 deg (the old defaults); the walk stayed inside the rods' reach except after falls. Next: Gait3-D (mirror-loss fine-tune, ankle limited to -35..+20 / +-20), `sim/logs/console/run_v3_D3.sh`.

**Gait3-D (2026-11-30, `sim/logs/console/compare_gait3_D.txt`):** the best walk yet on gait measures (0.384 m/s, stride 25.8 cm, lift evenness 99%, bounces 1%), but the loads stayed lopsided (right knee / hip pitch peaks 88% / 86% and RMS ~60%; left 56% / 37% and 54% / 41%; the right hip yaw twisting ~2.3 N*m steadily). The model mirrors exactly (every geom, joint, actuator compared), so it's a habit of that walk, formed in the from-scratch run; averaged over both legs, hips/knees load like leg C's (knees ~57%, hips ~51% of continuous) and the ankles stay much lower: **the leg design passes.** The builder: even load matters for the motors, so the longer-stride run on top of it (Gait4-D from Gait3-D) was stopped and the walk is retrained clean: **GaitS-D** from scratch with symmetry from the first step (mirrored mini-batches + mirror loss, `symmetry.SymmetricAugmentRunner`) and the longer human stride (~2.3 steps/s, 4.5 cm lift), then the refining pass (Gait4-D task), `sim/logs/console/run_v3_DS.sh` -> `compare_gaitS_D.txt`.

**Correction (2026-11-30, after GaitS-D): leg D's walks were never lopsided; the measuring scripts were.** With per-joint actuator groups (leg D: the ankle joints use the push-rod servo model) mjlab orders the actuators by group (L hips + knee, R hips + knee, then L/R ankle pitch, L/R ankle roll), and `robot.data.actuator_force` comes in that order, while `sim/scripts/torque_check.py` and `sim/scripts/ankle_loads.py` labelled it in joint order. So for every leg D run the load tables were scrambled ("right hip yaw" was the right hip pitch, "right hip pitch" the left ankle pitch, ...), and `sim/data/ankle_loads_gait2D*/gait3D*` hold the right hip yaw / roll and the left ankle roll in place of the ankles: the Gait2-D / Gait3-D load notes above (lopsided, 91% / 85% peaks, ankle motors "peak 6.0, 54% less heat") are wrong. Leg C (one actuator group, actuator order = joint order) was always right, and so was training: actions and the mirroring use joint order (`find_joints_by_actuator_names`). Both scripts now read each joint's own actuator by name. **GaitS-D re-measured** (`sim/logs/console/compare_gaitS_D_fixed.txt`, 0.4 m/s): walk 0.386 m/s, stride 32.8 cm (C 25.5), 2.24 steps/s, lift 37 mm, swing 400 ms, left/right evenness 100% / 100% / 95%; knees peak 9.3 / 9.3 N*m (55%; C 10.9 / 9.7), RMS 3.0 / 2.9 (51% / 49% of continuous; C 58% / 49%); hip pitch 5.3 / 6.2 (C 7.9 / 6.6), hip roll 6.1 / 6.6, hip yaw 2.7 / 3.0: even left to right. Ankle motors through the rods (`pushrod.motor_loads`, rods as built, nothing out of reach): busiest motor peak 9.5 N*m (C direct 14.3), 99.9% 7.2 (11.5), RMS 1.65 / 1.20 (C 2.17: ~42% / ~69% less heat); with shoves peak 15.0 (C 17.0, at the cap); rod force peak 272 N walking, 462 N under shoves (99.9% 239 N): the ~500 N rod design holds. The ankle rows in the torque table are joint torques (caps 25 pitch / 12 roll for the pair), not one motor's.

**Push-rod calf in 3D (2026-11-30, `leg/calf.py`, picture `prints/leg/L2_calf_3d.png`).** Real RS01 models at the calf_layout positions (LO in the shin line, output inboard, front face at F z 37.5; HI behind as the calf, output outboard, front face at F z 14.5), real cranks, rod-end + rod envelopes. Crank = the standard child hub on the output + an arm to r 35 ending in a fork: cheek 1 (8 mm, the arm; an M5 nut trapped in a hex pocket on its inner face, because a nut under it would hit the motor's mounting ring 1.5 mm below), 10 mm gap (washer + 8 mm ball + washer), cheek 2 (6 mm); **M5 x 20** from cheek 2 into the trapped nut, threadlocker. Fork centre 18.5 past the front face, so the rods sit at leg y +-32 at the top, +-30 at the foot (~1 deg lean). Checks: at the 9 corners of the ankle range (-35/0/+20 pitch x -20/0/+20 roll; cranks swing up to ~53 deg) the motors, cranks, rods and the knee hubs never overlap. **Knee: the HI (calf) motor meets the thigh's knee end at 107 deg**, before the knee's +110 stop: leg D's knee bent stop moves to **100 deg** (T4's stop block; the 2-joint rig with the L4c/L4d stub keeps 110). Next: the shin's structure round the two motors (mount rings + plates + ties, flat-printing pieces), the ankle cross, the foot and its swivel yokes.

**Push-rod shin structure, plan (2026-11-30, the builder: "go ahead with the rest of the design").** Frame F (knee frame).
- **Motors moved so each shin side is ONE flat-printing piece:** HI (calf) front face at F z 4 (its ring z 0..4 = the outer piece's outboard face... the ring's flat face z 0, cup z 4..18), LO front face at F z 42.5 (ring z 42.5..46.5, flush with the knee 608 hub's face z 46.5, cup z 28.5..42.5). The forks then sit at F z -14.5 (HI) / 61 (LO) against foot points at z -4 / 56: rods lean ~5 deg sideways, inside the rod ends' 13 deg. Spins: LO 160 (XT30 at 98 deg, up the shin), HI 320 (flipped: XT30 ~102 deg, up). Front M3s outside each crank's sweep (crank +-55 deg + margin): HI (joint frame) 80/120/160/200/240, LO 0/40/80/280/320.
- **SO (outer piece, z 0..18, printed z 18 face down):** knee child hub (as S1, inboard face extended to z 18) + bar + web up over to the HI ring + cup. It does NOT go to the ankle.
- **SI (inner piece, z ~18..46.5, printed z 46.5 face down):** knee 608 hub (as S2) + bar + LO ring + cup + down to the ankle: inner ankle cheek (608 pocket) + a bridge in FRONT of the ankle (x ~35-45) out to z 18, plus a tie column under the knee to SO.
- **SA (outer ankle cheek, separate, flat):** bolts to the bridge's outboard face (z 18); holds the outboard pitch bearing.
- **Keep-out "foot territory":** ~30 mm round each foot point (x -44, ankle height) at all z (yokes, rod-end heads, heel move there): no shin part goes there; that is why SO can't wrap behind the lower motor to the ankle.
- **Ankle cross:** between the cheeks (z ~18..36), pitch through-shaft, roll shoulder bolts from the foot's front/back cheeks; foot clevis cheeks stay inside R ~32 of the ankle so they clear SI's front bridge.

**Push-rod shin pieces, designed (2026-11-30, `leg/shin_pr.py`):** SK (knee outer hub + bar, z 5.5..18, lap z 8..18 at y -65..-80), SH (calf-motor mount: HI ring + cup + web forward to the lap under SK, printed ring-face down; one outer piece would print the ring over the cup's hollow), SI (knee 608 hub + bar + LO ring + cup + inner ankle cheek with a 608 pocket + bridge in front of the ankle out to z 18 + tie column under the knee). Bolts: SH -> SK 2 x M4 x 16 (inserts in SK), SK -> SI's column 2 x M4 x 16 (inserts in the column). Motor spins: LO 80 (XT30 forward, clear of the knee lap), HI 240 (XT30 backward: pointing up, the thigh hit it at 89 deg of knee). All three print flat (no ceiling > 120 mm^2), clear the motors, cranks, rods and both plugs at the 9 ankle corners, and the knee sweep passes with **leg D's knee bent stop at 100 deg** (`shin_pr.KNEE_D`; thigh T4's stop block moves, a reprint for the final leg). Still to design: SA (outer ankle cheek on the bridge), the ankle cross, the foot + swivel yokes.

**Ankle + foot, designed (2026-11-30, `leg/ankle.py`; shin pieces updated in `leg/shin_pr.py`; picture `prints/leg/L2_ankle_foot.png`, whole leg `L2_leg_D_whole.png`).**
- **Two hinges, the roll axis 22 mm below the pitch axis** (`layout.roll_drop`, like the human subtalar joint below the ankle joint). A cross with both axes through A doesn't fit: the shin's cheeks are 18 mm apart (z 18..36) and the LO motor sits 35 mm above A, so a cross's roll bearings hit the cheeks. Cost (`pushrod.py`, GaitS-D data): the busier ankle motor's walking RMS +2-3% (~+4% heat). Lowering the rods' foot points to the roll axis would ease the clearances but costs up to +14% heat, so they stay at A's height.
- **Pitch:** a 608 in each shin cheek (SI inboard, new **SA** outboard, z 4..18, bolted to a **crown** on SI above the ankle with 2 x M4 x 16). The **knuckle** (D5) sits between them, clamped to both inner races by an **ISO 7379 8 x 30 M6** (head on SA's race, M6 nut on SI's). SI's bridge in front of the ankle is gone (the foot's bearing cheeks swing through there); SI narrows to a 20 mm neck below A+36 and its LO ring rim is chamfered where the inboard rod passes at the corner of the range.
- **Roll:** the knuckle's lower end between the foot's two **bearing cheeks** (front/back, a 608 each), clamped by an **ISO 7379 8 x 40 M6** (head front, nut back).
- **Hard stops:** pitch **-35 / +20** = two horns on the knuckle landing flat on the crown's front/back faces; roll **+-15** (was +-20: at 20 the heel posts swung into the shin; the walks use -6..+8 with shoves) = a roof-shaped saddle on the foot cheeks under the knuckle's flat bottom. **2026-12-07:** the outboard stop was missing (the builder: the knuckle rolled out until it hit the outboard post's pivot screw, ~30 deg): the 22.6 bearing channel cut through the saddle on 12-03 swallowed the knuckle's outboard bottom corner (it sat 6.5 from the centre, the inboard one 8.5). D5 now has a 1.5 mm strip that carries its bottom out to 8 (flush with the pitch boss, still prints on the bed); both stops land at 15 again, the post 3 mm and its screw head 10 mm away. The build's stop check now tests each end on its own and that the stop really blocks 1 deg past it (the old min over both ends, and the knuckle's 0.2 mm side gap to the cheeks, hid it). `pushrod.STOPS` and `layout.pushrod_stops` follow (the sim's ankle ranges). **2026-12-07 night: the toe-down horn is now an 8 mm wedge** (`BACK_HORN_T`; the builder broke the old 1.6 mm finger by hand: "way too thin"). It was kept thin for the inboard heel post, but mapping where that post actually swings (roll 15: its top comes to z 34.9 at 10 above A, behind x -15.7) showed it only needs a 1.3 mm step on the knuckle's inboard face in that band (`KN_POST_TRIM`): 1.7 mm clear everywhere, and even 10 mm passes. The root notch between the horn and the round top is filled too. Print it 6 walls, 100% infill (~20 g).
- **Foot:** 160 x 80 sole (6 mm, 15% gyroid) + 2 mm TPU pad + the two bearing cheeks + two **heel posts** at the rods' foot points (43.75 behind A, +-30, at A's height) each holding a **swivel yoke**: the rod end on an M5 x 25 through the yoke, the yoke turning on 2 x M5 x 16 (threaded into the yoke, turning in the post) along the foot's x through the ball centre. The rods lean 18 back .. 36 forward relative to the foot (the yoke's front bar stays low) and up to ~18 deg sideways (the yoke swivels; the rod end allows 13).
- **Checks (`ankle.report`, in the l2 build and `tests/test_ankle.py`):** every part (shin pieces, both calf motors + plugs, cranks, rods, rod ends, knuckle, axles, bearings, foot, posts, yokes) over pitch -35..+20 x roll -15..+15 in 2.5 deg steps: >= 1.5 mm between moving parts (closest 1.4 at the very corner, within the 0.1 mesh tolerance), the stops are what touch at the ends. Rod length stays within 2 mm (the forks sit ~5 mm off the rods' plane).
- **Weight:** foot ~265 g, shin structure + cranks + rods ~290 g: the sim's leg D spec now uses these (was 140 / 200). The sim's foot hangs from a roll joint 22 mm below the pitch joint (mjcf), roll +-15.
- **Retrain needed** (new ankle geometry, ranges, masses) before these numbers are final: GaitS-D's recipe on the new model.
- **Retrained (2026-11-30, `sim/logs/console/run_v3_Dank.sh` -> `compare_gaitS_Dank.txt`, video `sim/videos/v3_gaitS_Dank_side.mp4`):** same walk as GaitS-D: 0.377 m/s (0.386), stride 31.9 cm (32.8), 2.24 steps/s, lift 40 mm (37), evenness 100% / 95% / 95%, bounces 3% (1%), torso sway +-0.6 deg. Knees peak 8.6 / 8.5 N*m (51%; was 9.3), RMS 53% / 52% of continuous (was 51% / 49%: the heavier shin and foot); hip pitch peak 5.1 / 4.8 (6.2 / 5.3), RMS 34-35%; hip roll peak 6.7 / 6.4, RMS 53% / 52%. Ankle motors through the rods (`Rods(roll_drop=22)`, `sim/logs/console/pushrod_motors.py`): walking peak 9.0 N*m, 99.9% 6.6, RMS 1.65 / 1.22, rod force peak 258 N; with shoves peak 12.6 (the old walk through the same geometry: 16.7), rod force peak **361 N** (old walk: 511 N): inside the ~500 N rod design. Shoves push the sim roll 1 deg past the +-15 stop (soft sim limit); the real stop takes it.
- **Hardware per ankle:** 4 x 608-2RS, 1 x ISO 7379 8 x 30 M6 + 1 x 8 x 40 M6 + 2 M6 nuts (nylon insert), 2 x M5 x 25 + 4 washers + 2 nuts (yoke pins), 4 x M5 x 16 + washers (yoke pivots), 2 x M4 x 16 (SA), 8 x M4 x 10 (sole), 14 M4 inserts in the leg D pieces (2 SK lap, 2 SI column, 2 SI crown, 4 cheeks, 4 posts). Printed stand-ins for both axles: D12 / D13 (+ D14 nut), fit checks only.

- **Cranks revised (2026-11-30, while making the printed stand-ins):** checked for the first time against the real rod end's
  neck (9 mm round to ~27 mm from the ball, then the 5 mm rod), the first fork failed: the rods lean 3-8 deg toward their
  motor and the neck had 0.5 mm over the lower cheek (contact at every pose), toe-down + roll swung the rod into the
  cheeks' bridge (21 of 84 poses) and at the extreme corner into the hub. `ankle.report` had skipped rod vs its own crank
  ("touch by design"); it now requires 0.8 mm. New crank (`calf.crank_body`, D15 calf / D16 lower): a **C-fork** with the
  arm, the cheeks' back wall and the second cheek all on the side the rod never visits (it always leaves 37..143 deg from
  the arm on one side), small discs round the pin on the rod's side, the lower cheek 6 mm (was 8) with a cone spacer under
  the ball (no washer; 2.5 mm for the neck), a 1 mm boss under the top cheek, the hub's rim trimmed to r 18.5 on the rod's
  side from z 8 up. The ball centre stays 18.5 past the motor's face, so the rods and the foot didn't move. **2026-12-07 (the builder, assembling):** the rod end's head (a ring 18.2 across round the ball) couldn't reach the pin: the C's back stood 5 from the pin and a block filled the gap just past it, so the head stopped ~9 short. The fork assumed the head only occupies the rod's side; the sweep never modelled the crank-end heads. Now a free circle R 10.6 (head + 1.5) round the pin between the cheeks, the back wall from 10.6 to 20.6 (still 10 deep), the block gone; the crank-end housings (tilting with the rod's lean) are in the ankle sweep at >= 1 mm, and `test_rod_end_head_fits_its_crank` checks the fit. D15 + D16 reprinted in **ABS** (the builder: no more PA6-CF prints for now; they bolt to a motor, so not PLA+/PETG): about half PA6-CF's strength across layers, ~2x the motor's peak (17 N*m = ~490 N on the rod) but not the 1000 N sizing; back to PA6-CF before hard walking / the break test. Closest rod to
  its own crank over the range: 0.88 mm (calf, one corner) / 1.15 (lower). Pin: M5 x 25 with two washers under the head,
  down into an M5 nut slid into a slot in the arm (tip flush with the arm's underside, 1.5 above the motor's ring). Prints
  top-cheek face down with tree supports under the hub and the arm's span; 100% infill, ABS.
- **Printed stand-ins until the steel parts arrive (Wednesday 2026-12-02; `leg/rod_standin.py`):** D17/D18 one-piece
  printed push-rods at the CAD's neutral centre distances (outboard 132.1, inboard 79.9 mm; the real rods adjust with
  jam nuts), each eye holding a printed 12 mm ball (D19, 8 wide, 5.5 bore) put in through two loading slots and turned
  90 deg, as non-swaged rod ends are made; head 18 across, eye 6 wide (~12 deg of tilt), bar inside r 4.5. D12/D13/D14
  are the printed ankle axles and nut. Fit checks and slow air moves only. **T4D** = T4 with the knee's bent stop at
  100 deg (leg D's calf motor meets the thigh at ~107): swap it in with the D shin.
- **Assembly guide (2026-11-30):** `assembly/LEGD_ASSEMBLY.md` with three pictures from `leg/assembly_d.py` (`L2_leg_D_assembly.png` front cuts with every screw, `_sides.png` both sides labelled, `_details.png` foot middle, crank fork, yoke). Found while writing it: D15 and D16 are the same shape (crank_body(+1, +1) is crank_body(-1, -1) turned 180 deg), so either fits either motor; D6/D7 are true mirror images (inserts at AZ-3 / AZ+4); the printed D14 nut is needed twice (both ankle axles).
- **PETG bearing pockets (2026-12-01):** D4/D6/D7 stay PETG (the builder: the ABS is nearly used up). Their 608 pockets were 22.0, the ABS size (pre-scaled +0.5%); PETG gets no shrink scaling and its holes come out small like PLA's (22.1 had to be tapped in), so they are now `tolerances.BEARING_BORE_PETG` = 22.25 (an estimate). D20 is a PETG strip with 22.15 / 22.25 / 22.35 pockets (dimples 1/2/3), printed first; the winner goes into BEARING_BORE_PETG and D4/D6/D7 are rebuilt if it isn't 22.25.
- **Part numbers on every part (the builder, 2026-12-07):** each printed piece carries its code (H6, C6a, D10: the CAD name before the first `_`) engraved 0.6 mm deep where there's room. The build does it for every stage rebuilt from now on (`features.label_part`, called in `build.py`): an upward face of the print first, then an upright side wall, then the bed face (mirrored), 7 mm bold text down to 4 mm, never across a hole or edge and with 0.8 mm of material behind it. A builder can keep it off a face (`extra["label_keepout"]`: stop faces, faces clamped against a motor). The report's notes say where each number went, or "no room: mark it by hand".
- **Wire channels (the builder, 2026-11-30):** from now on every printed part carries the motor wires inside it (a channel or tunnel the leads lay into, a service loop at each joint, checked over the joint's range). Leg D's first prints don't have them: add them in the shin/thigh's next revision and design them into the hip from the start.
- **Rod parts for 1000 N in PA6-CF (the builder, 2026-12-03):** with steel rods and rod ends the printed cranks D15/D16, yokes D11 and heel posts D10 are the weak link (the motors can put ~490-800 N into a rod; worst sim shove 459 N, padded foot). Hand estimates (assumed printed PA6-CF ~70-80 MPa in-plane, ~25-35 across layers): the crank's C-back was the weak point, bent across its layers (5 mm deep: ~75 MPa at 1000 N if the top cheek takes half the pin load; the old ABS crank maybe only ~300-600 N). Now 10 deep on the side the rod never visits (calf.FAR = 15), ~4x: est. ~1300-1800 N. Yokes ~2000 N, posts ~2500 N+ in PA6-CF (geometry unchanged; the M5 inserts don't fit the 6 mm yoke bars). All four parts PA6-CF; the full sweep and 64 tests pass. Proof: the hook-scale pull test at 2:1 (Robot Lab, leg phase). Current ABS/PETG ones: air tests only.
- **Foot shape (the builder, 2026-12-03): option 2 chosen** (arch + TPU heel and ball pads; CAD done the same day: D9a heel pad x -90..-50, D9b ball pad x 20..70, 5 mm TPU screwed (not glued: wear parts) to D8 with 4 x M3 x 10 each from the sole's top into pilots in the TPU, so the foot stands 3 mm taller: ankle_h 65 -> 68. Sim done 2026-12-03 (the builder's OK): layout `Dp` (ankle_h 68), task `Humanoid-V3-RS01-Gait4-Dp`, fine-tuned 1500 iterations from gaitS2_Dank -> `sim/logs/rsl_rl/v3_rs01_gait_D/2026-12-03_21-44-53_rs01_v3_gait4_Dp/model_5997.pt`, results `sim/logs/console/compare_gait4_Dp.txt`, video `sim/videos/v3_gait4_Dp_side.mp4`. Walking as good or better than the flat foot (0.386 vs 0.377 m/s, stride 32.7 vs 31.9 cm, evenness 100/99/100% vs 100/95/95%, bounces 3%, sway +-0.6); loads about the same (knees RMS 56/54% vs 53/52%, ankle pitch peaks 14.2/13.1 vs 15.3/13.9, rod-motor RMS 1.60/1.18 vs 1.65/1.22, rod peak 263 vs 258 N). Shoves: 99.9% the same or lower (motor 7.8 vs 8.1, rods 223 vs 231 N); the worst single shove inside the stops 15.9 N*m / 459 N (flat 12.6 / 361), still inside 17 N*m / ~500 N; 33 of 339200 robot-steps went past the real stops (sim soft limits; the hard stops take those; flat walk 16), which is where the raw 21 N*m / 663 N figures come from. Contact softness of the TPU was not modelled (the four corner contacts as before). Earlier notes: the builder wants a more human foot than the flat 160 x 80 plate. Options sketched in `assembly/pictures/foot_options.png`: (1) printed armour boot shell over the same flat sole (look only, no retraining); (2) arch + TPU heel and ball pads (two contact pads, softer impacts on the knee/ankle motors, short fine-tune); (3) rocker sole; (4) passive TPU toe hinge (sim comparison first, needs the builder's OK to train); (5) motorised toes (no). Suggested order: flat for the first real tests, then 1, then 2; 4 as a sim experiment. Human proportion for 0.71 m is ~110 x 40: keep the big foot until it walks.
- **For the motion tools later:** a fixed-length rod keeps its length exactly, while the planning model (`pushrod.Rods`,
  planar) lets it vary up to ~2 mm over the range in 3D (`ankle.rod_length`): map ankle angles to crank angles with the 3D
  geometry and the real rod lengths, not the planar model.

**Crossing axes (resolved 2026-11-30 for the ankle: offset roll axis, above; the hip 2026-12-06: offset too, the roll axis 40 mm ABOVE the pitch axis, section "Hip").** At the ankle (pitch + roll) and the hip (roll + pitch) two axes cross at one point. The standard joint's stack runs ~60 mm along its axis from the motor's output face to the axle head, with 22 mm hubs centred on the axis; two of them crossing at one point collide (the roll joint's 608 hub lands inside the pitch joint's hubs). Options: (a) a cross block (U-joint style) with both axles in one printed or machined block; (b) offset the axes (the roll axis below/behind the pitch axis; the sim follows via layout.py, retrain); (c) the round-2 rod-driven ankle (both motors up the shin). Decide before the ankle link, foot and hip.

**Hardware per leg:** 5 x 608-2RS (20 on hand), 5 shoulder bolts 8 x 16 M6 + M6 nylocks (10 ordered: both legs, reusing the knee test's), 1 x 6808-2RS (hip yaw, not bought; not needed until the hip), M3 x 12 + washers into the front faces, M4 x 16 + washers into the outputs, M4 inserts.

## Hip (designed 2026-12-06; `leg/hip.py`, `./cad/run build hip` -> `prints/hip/`)
**Big picture.** Three motors, the same order the sim trains (yaw -> roll -> pitch). The yaw motor sits on top with its
output facing down; a 6808 bearing 24 mm under it takes the leg's push into the pelvis so ground hits don't go through
the motor. The roll motor sits behind the hip with its output facing forward. The pitch motor sits outboard, where M02
sits on the rig today, and the thigh (T1/T2, already printed) hangs from it unchanged. The roll axis is **40 mm above the
pitch axis** (the builder OK'd 2026-12-06): with both axes through one point, the roll joint's bearing hub lands inside the
thigh's hubs. Every joint has hard stops; every piece prints flat with no supports. **Materials (fixed 2026-12-07, the builder: anything near a motor is ABS, the rule above):** ABS for the pieces that touch a motor (H1, H3, H5, H6, H8, and C6b, which checks H5's journal), the same joint features and ABS fits as the knee test and the thigh; PETG for the rest (H2, H4 with its PETG 608 pocket, H7, H9 with the 6808 pocket, H10, C6a). The first build had them all PETG by mistake: the 2026-12-01 switch to PETG was for the ankle and foot, which don't touch a motor.

**Frames.** Leg frame: x forward, y outboard (left leg), z up, origin on the pitch axis in the leg's centre plane.
Pitch, roll and yaw are each the standard joint (`leg/joint.py`) in its own frame: pitch F -> (Fx, 26 - Fz, Fy), roll
F -> (Fz - 49, Fx, Fy + 40) (output face x -45), yaw F -> (Fx, -Fy, 106.5 - Fz) (output face z 102.5).

| Piece | What | Hardware | Solid g |
|---|---|---|---|
| H1 roll link outer | pitch motor ring + cup (cut off at x -40) + side plate up to the flat top (40 + 10) + front ear to H11 | 4 x M3x12 + washers (pitch motor); 5 x M4x16 into H3 (2) / H4 (1) / H11 (2) | 47 |
| H2 roll link inner | pitch axle plate + pitch stops -80 (forward) / +40 (back), one 8 mm slab + front ear to H11 | pitch shoulder bolt 8x16 + M6 nylock; 5 x M4x16 | 77 |
| H3 roll hub | on the roll output; lugs below the axis | 6 x M4x16 **without washers** (a washer's counterbore would cut into the side inserts); 4 inserts | 30 |
| H4 roll 608 hub | 608 on the roll axle; side lugs; flat bottom 16 below the roll axis (clears the thigh hubs by 2) | 608-2RS; 2 inserts | 13 |
| H5 yaw link top | yaw output hub + 6808 journal (40.1; was 39.9, printed loose) + the plate over the hip + the yaw stop tab | 6 x M4x16 + washers up into the yaw output (first); 4 x M4x16 down into H6; 2 inserts for H7 | 102 |
| H6 roll motor ring | ring + cup on the roll motor, cut flat under H5; lugs bolted up to H5 | 6 x M3x12 + washers; 4 inserts (13 deep: the screws pass through) | 42 |
| H7 roll axle plate | roll axle + the two roll stop slopes (30 out / 25 in) under a top block + the nose (the leads' channel under H5's tab) | roll shoulder bolt 8x16 + M6 nylock; 2 x M4x16 up into H5 | 24 |
| H8 pelvis stub top (bench) | yaw motor ring + cup + column pads + the vise post (40 wide) | 6 x M3x12 + washers; 3 inserts | 157 |
| H9 6808 plate (bench) | 6808 pocket 52.2 + lip, 3 columns up to H8 | 6808-2RS; 3 x M4x16; 4 inserts | 77 |
| H10 yaw stop x 2 (bench) | blocks under H9: the tab lands at 30 toe-in / 42 toe-out | 2 x M4x16 each | 1 |
| H11 cable bridge | bar across the front of the roll link (H1 <-> H2) + the leads' trough + the pitch lead's groove (PETG) | 4 inserts (H1/H2's ear bolts) | 18 |
| H12 vise arm (bench, 2026-12-10) | cap over H8's post (2 rails under its bottom edges) + an arm out the inboard side the vise grips at its far end: clamped by the post itself the leg faced the vise and the pitch's 80 deg forward swing hit it | 2 inserts + 2 x M4x16 set screws | 374 |
| C6a / C6b | 6808 pocket and journal coupons: print first | | 14 / 9 |

**Cables (2026-12-07, the builder's wire rule + "each motor keeps its own lead, shared channels").** Each lead = 2 x 14 AWG
(3 mm) + 2 x 22 AWG (1.5 mm), about 6 mm round; 3 leads ~10.6 mm, 4 ~12.2 mm. The route (picture `H_hip_cables.png`):
- **Up the thigh:** the knee and both ankle leads run up between the thigh plates (the thigh gets its channel when it's
  next reprinted; it should let go of them about 30 mm below the pitch axis, in the middle between the plates).
- **Pitch loop (free):** from there into the bottom of H11's trough, which hangs down between the thigh plates in front of
  the pitch axle to 13 mm below the pitch axis, in the middle of the thigh's swing, so the loop only changes 14..31 mm
  over -80..+40 (it can't cross the axis itself: the pitch bolt's end and the thigh plates leave 11 mm, the 3 leads are
  ~11). At the far forward poses the leads bend round the trough's round lower end.
- **H11's trough:** 11 x 11 channel up in front of the pitch axle, open on its back-up side through a 3.5 mm slot (45 deg
  lips): press the wires in one at a time; they can't pull out toward the pitch bolt with the thigh back.
- **The pitch motor's lead:** its plug now faces forward (spin 80, was 280); the lead runs inboard in front of the motor
  (about 5 cm, all on the roll link) and presses up into the groove under H11's bar (4.2 mm mouth), which brings it
  into the trough. From there all four run together.
- **Roll loop (free):** straight up out of the trough's top (x 32, in front of the roll axle and H7) across the roll axis
  into H7's nose. 19..20 mm long over the whole roll range: it only bends.
- **H7's nose:** carries the four forward under H5's tab (9 mm wide, 12 tall, 45 deg lips to a 4 mm slot at the front
  half; open underneath where they come up). Its top touches H5 only under the tab, so the yaw stops (H10) pass over it
  with 2.5 mm to spare.
- **Yaw loop:** out of the nose's front into the pelvis. The yaw bearing and H9 fill the middle above the hip, so it
  can't be near the yaw axis; on the bench it hangs free; the real pelvis gives it a channel.
- **The roll motor's lead:** its plug points straight up at the back, so it goes straight up into the pelvis (its own
  yaw loop, at the back). The yaw motor's plug is on the pelvis.
- **Checks:** each free loop's straight line (a round bundle) clears every part by >= 1 mm over its joint's range (the
  roll loop also with the thigh at -80 / 0 / +40); the lips and the nose under the yaw stops are unit-tested. Fitting:
  lay the thigh's leads into the trough with H11 off the hip, then slide H11 in from the front between H1's and H2's
  ears (the trough goes between the thigh plates) and bolt it; then the pitch lead into its groove, then the four up
  into the nose.

**Stops.** Pitch: the standard blocks on H2, met by T2 at -80 / +40. Roll: the roll link's flat top (H1 and H2's side
plates at 10 above the roll axis) lands flat on one of H7's two slopes, each the top turned to its stop (30 outward, 25
inward). Yaw: H5's front tab lands on an H10 block (30 toe-in, 42 toe-out). Sim convention: roll +30 out / -25 in,
yaw -30 in / +42 out; the walk's ranges (+-25, +-20) fit inside.

**Checks (all pass, `prints/checks/hip.md`):** no piece overlaps another; the XT30 plugs are free (pitch: forward
since 2026-12-07; roll: up; yaw: outboard); motor fits and hole positions against the RS01 model; the thigh + knee motor swept in
pitch, the roll link with the thigh at pitch -80 / 0 / +40 swept in roll, everything below the yaw swept in yaw: >= 1.5
mm everywhere and each joint's first contact is its stop at exactly the stop angle. Pictures `H_hip_assembly.png`,
`H_hip_exploded.png`, `H_hip_stops.png`, `H_hip_roll_stops_cut.png`. **Assembly guide (2026-12-10): `assembly/HIP_ASSEMBLY.md`** with `assembly/pictures/H_hip_steps.png`; the step order comes from a key-access check of every screw in the CAD. **Overall pictures (2026-12-09, `leg/overview.py`, built with the hip stage):** `H_hip_outline.png` (the hip as labelled outlines from outboard, front and inboard), `L_leg_D_with_hip.png` (the whole leg with the hip, coloured by section, three views) and `L_leg_D_with_hip_outline.png` (the whole leg as outlines, every part number).

**Sim.** Layout `Dh` (= Dp + `hip_roll_rise` 40 + `yaw_out_z` 102.5 + the hip links' masses 125 / 130 g, was 45 / 45):
the leg hangs 46.5 mm lower under the torso (standing torso 0.593 m, was 0.546), robot 7.68 kg (was 7.35). Symmetry
and stand checks pass. Check-retrain `Humanoid-V3-RS01-Gait4-Dh` (fine-tune of Gait4-Dp, 1500 iterations,
`sim/logs/console/run_v3_Dh.sh`, 36 min, `sim/logs/rsl_rl/v3_rs01_gait_D/2026-12-06_22-07-15_rs01_v3_gait4_Dh/model_7496.pt`): **walks as well as on the old hip.** At 0.4 m/s (Dh vs Dp): speed 0.393 / 0.386, stride 33.3 / 32.7 cm, lift 38 / 39 mm, evenness 100/98/100 vs 100/99/100 %, bounces 2 / 3 %; worst peak 85 / 84 % of 17 N*m (ankle pitch), hottest RMS 61 / 59 %; hip roll RMS 55 / 52 % (the longer lever and heavier hip); push test about the same (100 N punch: 2 / 8 % fell, 150 N: 45 / 52 %, 25 N shove: 19 / 22 %). `sim/logs/console/compare_gait4_Dh.txt`, `hits_gait4_Dh.txt`, video `sim/videos/v3_gait4_Dh_side.mp4`. Joint use with shoves (`sim/logs/console/envelope_gait4_Dh.txt`): yaw -24..+24, roll -18 (in)..+26 (out), pitch -33..+39.5: inside every hip stop; the worst shove brings the thigh back to 39.5, at the +40 stop (99% of the time under +3). The sim's own limits are wider than the stops (roll 40 out, pitch -92/+57): set them to the stops at the next retrain.

**Sim masses weighed (2026-12-15).** The per-part estimates above left the sim's leg light against the bench: the knee's
load (shin + foot, level) 1.87 N*m vs 2.16, the whole leg on the hip pitch 5.62 vs 6.04, sideways on the roll 6.54 vs
7.40, the leg + yaw motor 3.31 kg (the builder's scale: 4.39 with the bench stand and the leads' free ends).
`cad leg/leg_mass.py` now adds leg D up from the CAD (every placed part with its material and fill, the steel hardware,
the XT30s, and what isn't drawn: screws, inserts, the leads at ~62 g/m), the motors at 380 g (datasheet), and writes
`sim/data/leg_D_masses.json`; `v3_spec(weighed=True)` puts each body's non-motor mass in one box with the same centre and
spread. One number is fitted, the prints at ~68% of solid on average: knee 2.14 (-1%), roll 7.58 (+2%), hip pitch 6.51
(+8%), leg + yaw motor 3.80 kg, robot 8.64 kg (was 7.68). The hip pitch is the one that disagrees: its weighing and the
ladder's swing fits (~0.13 kg m^2 vs the model's 0.19 with the knee bent) both read light, both through M02's torque
reading; the knee and roll agree with the CAD within 2%. Until a hook-scale check of M02 (or the right leg's parts on a
kitchen scale) settles it, the training task `Humanoid-V3-RS01-Gait4-Dw` randomises every leg body's mass and inertia
+-10% per robot (`mass_dr`). Check: `./sim/run python scripts/leg_weight_check.py` (in `./check sim`).

**Before printing:** print C6a/C6b (the 6808s are in hand: HARFINGTON 4-pack); confirm the vise post fits the bench vise;
M4 x 16: 35 per hip, M4 inserts: 23, M3 x 12: 16. **Before powering on the rig:** the hip tools' constants (rig hip
stops -5 / +110, the L4a/L4b "hip") change: the new pitch stops are -80 / +40 and gravity now acts on roll and yaw too.

## L4 knee fit test (CAD done 2026-11-28; `leg/knee_test.py`, `build knee-test`)
This is one real knee for leg C, printed before the 12-joint brackets. Four ABS parts, all printed flat-face down with no supports.

**The parts:**
- **L4a thigh outer:** a ring on the motor's front face (spigot bore 43.2, 5 × M3 × 12 with washers; the front holes take 9 mm by hand), a cup round the housing, and a beam up to a vice block.
- **L4b thigh inner:** an 8 mm plate holding the idler axle, a 1.5 mm boss on the bearing's inner race, the two stop blocks, and a column that bolts to L4a above the motor screws.
- **L4c shin outer:** sits on the output (6 × M4 × 16 and a centring boss, as on A1).
- **L4d shin inner:** a 608-2RS pressed into a pocket with a lip, and a bridge bolted to L4c.

**Stack along the axis (leg y):**
- motor at 62.5..26
- ring at 26..22
- 1.5 mm gap
- shin outer at 20.5..8.5
- open middle (the axle nut sits here)
- shin inner at -12.3..-20.5
- boss
- thigh inner at -22..-30
- axle head

**The axle:** an ISO 7379 shoulder bolt, 8 × 16 with M6 thread. The stack is 8 + 1.5 + 7 = 16.5 mm, so the shoulder ends 0.5 mm inside the race and the nut, fitted from the middle of the knee, clamps the race.

**Decisions:**
- **The motor is turned 160° about its axis,** so the XT30 points straight up the thigh, where the cable will run.
- **Only 5 of the 9 front M3 holes are used.** The other 4 lie where the shin swings, and an M3 head stands 3 mm proud of the ring, in the shin's 1.5 mm gap.
- **Hard stops at −5° (straight) and +110° (bent)** sit between the shin inner plate and blocks on L4b. They are the power-up reference the RS01 needs (see Open issues).
- **Checked automatically on every build:**
  - the shin keeps at least 1.5 mm from everything over −5..+110°;
  - each stop block is the first thing the shin touches;
  - the XT30 has room;
  - the axle stack works out (`tests/test_knee.py`).

**Assembly order (the order matters for tool access):**
1. Motor into L4a with 5 × M3 × 12 and washers.
2. L4c onto the output: turn the output by hand to line up its holes.
3. Press the 608 into L4d, then bolt L4d to L4c.
4. Fit L4b, then 2 × M4 × 16 from the outside into its column. Plug the XT30 in after this.
5. Shoulder bolt from the inside face of the leg, then the M6 nut from the front of the knee while holding the bolt with a 4 mm key.

**Inserts:** 4 × M4 (8 mm): 2 in the top of L4b's column, 2 at L4c's narrow end on its flat side. L4a and L4d take none. Picture: `prints/test-rigs/knee-test/L4_insert_map.png` (made by every leg build).

**Before the real bolt arrives:** `L4e_printed_bolt` + `L4f_printed_nut_{snug,loose}` (`leg/printed_bolt.py`) copy the shoulder bolt's fit (7.9 shoulder, M6 × 1, 10 mm hex head) for hand checks; an 8 mm drill bit's shank also works as a temporary axle. The printed bolt is fine for the slow powered knee swing (Robot Lab "Knee swing"; the axle sees ~30 N at most), not for heat soaks or strength tests; the drill bit (nothing holds it in) is for hand checks only. Lesson from making it: OCC's booleans on helical sweeps fail silently (a valid solid with the thread missing), so build threads by cutting a sweep out of a plain solid and check the volume (`tests/test_printed_bolt.py`).

**Mounting:** clamp the beam's top in the vice by its front and back faces, which keeps the jaws away from the cable.

**What to learn from it:**
- does the shin turn freely by hand, with the motor off and the bearing clamped?
- do the stops land flat?
- is there cable room?
- how stiff are the plates?

## Heat (soak 2026-11-29)
An RS01 holding 3.6 N·m (about the walk's hottest motor) levels off near **70 °C reported** after about an hour (case ~6 °C hotter). So brackets must **leave the motor housings open to air** (cage or ribs, not closed shells), only ABS touches a motor, and nothing PLA sits near one. See `pi/README.md` (Heat soak).
- **Hot summers** (the builder's climate, 2026-11-29): 95–110 °F air puts the hottest walking motor near 70–80 °C reported without help, and the ABS touching its case near its softening range. Plan for **airflow**: room for small fans and air paths past the knee and ankle-pitch motors (the hottest). Measure a fan's effect on the bench first (soak with a fan). If ABS is still too close, motor-touching parts move to a hotter-rated material (PA6-CF is on hand).
- **Limits:** RS01 windings 130 °C continuous / 180 °C peak (manual). Robot warning at **60 °C (140 °F) reported**, not a stop.
- **Knee soak inside the printed thigh (2026-11-30, run 139):** M03 in T3's cup (ABS, cup round 14 mm of the housing),
  3.5 N*m on T4's bent stop, no fan, 30 min: 25.3 -> 51.3 C, still +0.55 C/min at the end. The open-bench soak (run 122,
  same torque) went 26.6 -> 55.9 C in the same time: the printed cup doesn't trap heat (it ran ~3 C cooler). The stop
  and the printed axle held: the shin moved 2.24 deg under load and stayed there.
- **Fan soak result (2026-11-29):** a 6-inch clip fan on low cut the plateau at 3.6 N·m from ~70 °C to ~41 °C in a 76–78 °F garage (rise above air ~45 → ~16 °C). So fans + shrouds are the plan; liquid cooling and heat sinks are not needed for now.
- **F1 fan shroud (2026-11-29, `leg/fan_shroud.py`):** first armor-as-shroud prototype on the knee test's motor. A plate 7 mm behind the back cap carries a 40 mm fan blowing onto the cap; a skirt with a 3.5 mm air gap sends the air forward along the housing to leave 4 mm in front of the thigh cup. 3 × M3 × 12 into the rear holes at 80/200/320°; XT30 slot open at the front. Rev 2 (same day): the fan sits flat on the back face instead of in a 2 mm recess, because the back face prints on the bed and the recess's ceiling hung over air (slicer: "floating cantilever"); `checks.ceilings` now flags that. Adds ~30 mm outboard with a 20 mm fan (motor back 62.5 → fan face ~93 mm from the knee's middle), the width the armor must cover.
- **Fans stay hidden** (the builder): it must look like a humanoid, not a walking computer. Each fan sits under a future armor plate on the outer side of the leg, and the plate is the shroud (intake and exhaust vents). Brackets leave room for that plate and its air path.

## What the walk actually uses
Measured by `sim/scripts/joint_envelope.py`: the Gait3 walk driven like a gamepad (stand, forward up to 0.45 m/s, backward, sidestep, turns), with random shoves. Degrees, left-leg convention.

| Joint | Range used (min .. max) | 1–99% | Peak speed (99%) | Range checked in CAD |
|---|---|---|---|---|
| Hip yaw | −18 .. +22 | −9 .. +13 | 86°/s | ±25 |
| Hip roll (− = inward) | −17 .. +14 | −10 .. +3 | 79°/s | ±20 |
| Hip pitch (− = forward) | −32 .. +16 | −22 .. +11 | 124°/s | −70 .. +30 (stairs margin) |
| Knee | 6 .. 59 | 10 .. 53 | 262°/s | 0 .. 100 (stairs margin) |
| Ankle pitch (− = toe up) | −29 .. +4 | −25 .. −3 | 150°/s | −35 .. +20 |
| Ankle roll | −10 .. +14 | −1 .. +10 | 90°/s | ±20 |

Peak speeds are under 10% of the RS01's 33 rad/s (1890°/s) no-load speed. Hip roll inward touches its −17° limit under shoves.

## Layout study (`./cad/run python -m humanoid_cad.leg.layout`)
The motors are real-size RS01 envelopes and the links are slabs. The study checks every part against every other:
- over the walk's poses (both legs at once, ±5° jitter);
- over the full range box above, as random poses plus every corner;
- with the foot flat on the ground.

Pictures are in `prints/test-rigs/knee-test/`.

- **First try (A0, today's sim proportions: hips 110 apart, ankle 50 mm):**
  - the outboard ankle-pitch motor hits the ground and the sole when the foot tilts;
  - the two hip-roll motors bump when both legs turn;
  - the hip-pitch motor hits the yaw motor at full outward roll.
- **Fixed in A/B/C:**
  - hips 130 apart;
  - yaw motors 8 mm higher;
  - **ankle 65 mm tall** (it was 45 in the sim), with the lowest motor 9.6 mm above the ground at full ankle tilt;
  - a 160 × 80 foot with the roll motor over the heel.

  Within a leg, there are no collisions anywhere in the walk.
- **Left vs right still touch in today's walk.** The policy learned to walk with its feet almost touching, because its sim legs were thin sticks. The V3 sim models every motor as a collision shape and penalises self-collision, so the retrained walk has to keep its legs apart.
- **Full-range-only clash:** the heel's roll motor hits the hip-roll motor only when the heel is kicked to the bum (hip +30, knee +100, ankle +20 at once). The walk never does that; a software limit covers it.

## Leg-length study (done 2026-11-22)
Tasks `Humanoid-V3-RS01-Gait-{A,B,C}`. Each is a real-size leg, trained from scratch with the gait clock, about 1 h each, run one after another by `sim/logs/console/run_v3_legs.sh`.

| Candidate | Thigh / shin | Standing height | Hip-to-sole |
|---|---|---|---|
| A | 120 / 120 | 0.63 m | 305 mm |
| B | 140 / 140 | 0.67 m | 345 mm |
| C | 160 / 155 | 0.71 m | 380 mm |

Results at 0.4 m/s (first-stage gait runs, before any fine-tune; `sim/scripts/compare_legs.sh`, raw output in `sim/logs/console/compare_legs_*.txt`, videos `build/v3_legs_*_side.mp4`):

| | A short | B medium | **C long** | old V2 body, same stage |
|---|---|---|---|---|
| Left/right stride evenness | 20% (limp) | 86% | **100%** | 57% |
| Swing-time evenness | 44% | 64% | **100%** | 38% |
| Steps/s (clock asks 3.3) | 5.9 | 4.6 | **3.6** | 4.9 |
| Stride (foot travel), 10–90% | 1.6–22.6 cm | 2.0–23.4 cm | **21.2–23.6 cm** | 1.4–23.6 cm |
| Little bounce steps | 10% | **3%** | 6% | 22% |
| Hottest motor, RMS vs 6 N·m rating | 63% | 57% | **55%** | 66% |
| Peak torque vs 17 N·m | 93% | **87%** | 89% | 81% |

C walks with a clean, even, metronome-steady step and the lowest continuous motor load; longer legs give the motors better leverage. Its taller body (0.71 m) also leaves more room for covers later. Peak ankle torque is higher than the old body's in all three (taller ankle, bigger foot).

Method: compare with `sim/scripts/gait_metrics.py`, `sim/scripts/torque_check.py … 17.0 6.0`, the joint envelope and renders. Then fine-tune the winner (Gait2 → Gait3 tasks are registered for each candidate).

## Survey (what the layout borrows)
- **LeRobot Humanoid** (RobStride, PLA+, Apache-2.0): knee motor moved up into the thigh, parallel (rod) ankle.
- **Berkeley Humanoid Lite** (CC BY-SA): the simplest all-printed serial leg.
- **AGILOped** (MIT): an idler bearing opposite every actuator.
- **BRUCE**, scaled to 0.62 m: thigh about 160, shin 155, hips about 135 apart.
- **Pitch-only ankles** (MIT, MEVITA, K-Bot, Open Duck, BD-X): common, but rejected here for the dog/leash goal.

## Open issues
- **Power-up pose:** the RS01 knows its angle only within a 46° slice of output rotation after power-up (bench test 2026-11-23). Every joint must be within about ±23° of a known pose when the robot is switched on. Plan a calibration stand (legs hanging straight) or index marks/hard stops; the robot program must check the pose before enabling.
- **Rod-driven ankle (round 2):** both ankle motors move up the shin and push the foot through two rods (Unitree G1 / Booster style). That gives a lighter foot, a 35–40 mm ankle and a normal-size foot. It costs two ball-joint rods, a small universal joint and a few lines of maths in the controller.
- **Not yet in the layout:** the XT30 plug and cable of each motor (orientation is free about each motor's axis), idler bearings, and cable routing past the joints.
- **Leg structure masses are estimates** (`v3_spec`) until the brackets are designed. Then `massprops` replaces them.
- **Dowel holes on the front face (from the STEP, 2026-11-28):**
  - besides the 9 M3 holes, the RS01's fixed front face has 3 plain Ø3.0 × 5 mm holes on the same Ø73 circle, at 100 / 220 / 340° in the motor frame;
  - each sits halfway between two M3 holes;
  - Ø3 dowel pins there could locate and key the leg brackets, so the screws aren't carrying the torque.
- **Hip-roll inward limit:** the walk hits −17° under shoves. Revisit once the V3 walk shows its real step width.
