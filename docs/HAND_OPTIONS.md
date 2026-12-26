# Hands: the options

Written 2026-12-21 from the builder's ask: **five fingers**, designed **together with the arms**, compared before going
down any one path; if nothing out there suits the robot, we design our own. Until there are hands, the leash goes on a
hook on the legs. Claims from the web are marked with where they came from; vendor numbers are vendor numbers.

## Decided (the builder, 2026-12-21)

- **Size: whatever the hand needs, human size included.** The 0.7 m robot was a small proof of concept, not a rule
  for the hands.
- **Servos, in the forearm, pulling tendons.** There is plenty of room in the forearm.
- **No self-locking drive for now.** It saves power on a long hold (the leash), but long holds are the exception:
  most of the time the hand opens and closes. A lock (a ratchet, a brake, a worm stage) can be added later for the
  leash if heat shows up.
- **Start with one finger** and expect several tries; **the sim should tell us a lot** before and between prints.
- On hand: 4 x MG996R (PWM, no position feedback, from the V1 servo plan, `PLAN.md` "Parts already on hand").
- **2026-12-24: the sims' winner goes forward** ("glad we have a clear winner"): our spiral-spool cord fingers on bus
  servos (the STS3215 class); the linkage hand stays the fallback. Next: friction in the cord channels (in the sim),
  the thumb, then one finger in CAD and on the bench.
- **2026-12-24: pressure sensors in the fingertips** (maybe more of the finger and the palm later). Room and wiring
  for them goes into the first finger's CAD. Preferred: a magnet in silicone over a 3-axis magnetic sensor (it feels
  sideways force too, so it can tell the handle starting to slip), if it really helps the robot control its grip and
  stays cheap (roughly $50-100 a hand).
- **2026-12-24: the leash limit is the robot, not the hand.** The leading hand holds ~4x what today's 8.6 kg robot
  can resist before its feet slide (~70 N on grippy soles), and a steady pull at hand height tips it far sooner: the
  sim has today's walk falling at 12-20 N (`sim/data/leash/leash_test.md`); trained to brace (same day, `PLAN.md`)
  it takes ~42 N while still walking normally. Agreed: **rubber or soft TPU soles**, a
  **bungee leash** for jolts, and **training the walk to brace** against a steady pull (lean back, step a foot
  forward, give way on a lunge); more will come with an upper body and weight. The goal dog (`PLAN.md`) pulls a few
  hundred N at its peaks. Until the robot can take that, a person keeps a second leash on the dog: a hand set to let
  go before the robot is dragged down lets the dog loose.
- **2026-12-25: a leash sensor** (the builder: "give the leash a sensor"): until there are arms, a load-cell swivel on
  the pelvis's side tells the walk how hard the dog pulls and which way (`docs/LEASH_SENSOR.md`). Once the hand holds
  the leash, its fingertip sensors could take over that job. **Shelved the same day:** in the sim it added nothing to
  the walk. The builder: "No leash sensor if it doesn't add anything."
- **2026-12-25: a sensor in every fingertip** (the builder: "each finger tip needs a sensor. It's important for
  gripping"): the magnet in silicone over a 3-axis Hall chip stays. Parts from Amazon where possible; soldering is
  fine. The ready-made modules (TMAG5273 20 x 15 mm, TLV493D 25 x 18 mm, MLX90393 26 x 26 mm) are all too big for a
  human-size fingertip, so the recommendation is the TMAG5273 chip on a ~10 x 7.6 mm adapter in each tip, plus a
  TCA9548A multiplexer so they share one I2C bus (`docs/FINGER_BENCH.md`). Not chosen yet.
- **2026-12-24: cord channels lined with PTFE tube** (the sim: bare printed channels cost ~60% of the squeeze, PTFE
  ~35%).

## What this robot asks of a hand

- **It is small.** ~0.7 m tall, ~8.6 kg (the sim's weighed estimate, `PLAN.md` 2026-12-15). A human scaled to 0.7 m
  (x0.4) has a hand about 7-8 cm long; an adult's is ~18 cm. Every hand below is built at about human size. Picking
  the **hand's scale** is the first decision: the smaller it is, the less room there is for motors in the palm.
- **Mass at the end of the arm** costs twice: the arm's motors carry it, and the balance policy (L2) has to swing it.
  A human-size printed hand weighs ~0.4 kg (Aero Hand Open, below): two of them is ~9% of the whole robot.
- **Holding a leash is a holding job, not a strength job.** The robot can't resist much pull anyway: at 8.6 kg (~85 N
  of weight) its feet slide at roughly 50-70 N of sideways pull (friction 0.6-0.8, a rough estimate; it has to step
  long before that). So the fingers don't need a human's grip (hundreds of N); they need to **not open below what the
  robot can resist, for a whole walk, without overheating**. `ARCHITECTURE.md` already says the pull goes into the
  forearm frame through a breakaway link, with a load cell at 200-500 Hz.
- **Holding is where servos struggle.** A back-drivable servo has to push current the whole time it holds, and that
  current turns into heat. A **self-locking** drive (a worm gear or a fine lead screw) holds with the power off. For
  "hold the leash for 30 minutes" that matters more than peak strength.
- **Later: learning from demonstrations** (GR00T, `CAPABILITY_LAYERS.md` L4b) wants joint positions it can read
  back, so every actuator needs position feedback.
- **The hand boards** (`ARCHITECTURE.md`): a microcontroller in or near each hand runs the grip and slip detection at
  ~1 kHz, so the drive has to be something a small board can run.

## How others do it: three ways to drive five fingers

| | Tendons from the forearm | Linkages + micro linear actuators in the palm | Small geared motors in the palm (worm drive) |
|---|---|---|---|
| Who | Tesla Optimus V3 (patents), Shadow, 1X NEO; open source: Aero Hand Open, ORCA | Inspire RH56, AgiBot OmniHand Pro | EyeSight Hand (research); many hobby hands |
| How | motors in the forearm pull cords through the wrist into the fingers; springs or a second cord open them | a pen-sized screw actuator in the palm pushes a rod; a four-bar curls the whole finger | an N20-size gearmotor with a worm stage turns a finger joint or winds a cord |
| Joints / motors | Optimus ~22 DoF, 4 per finger (patent reading); Shadow 24 joints, 20 motors; Aero 16 joints, 7 motors | RH56: 12 joints, 6 motors (one per finger, two for the thumb) | one motor per joint or per finger |
| Holding | back-drivable: holding costs current | self-locking: holds with power off (Inspire lists ~0.1 A quiescent at 24 V) | self-locking (the worm) |
| Hand mass | light hand, heavy forearm (Aero: 389 g incl. motors) | RH56: 540 g | depends on count; motors in the hand |
| Good | light fingers, motors sized for force not for space, most human-like motion | stiff, precise, nothing crosses the wrist, cheap at volume | cheap parts, self-locking, compact |
| Bad | cords stretch (creep) and wear at bends; re-tensioning; **wrist motion changes cord length** (Tesla patents a wrist router for this) | fixed curl path per finger; shocks go straight into the screws; actuators need palm room | gear backlash; heat in a small closed space; one motor per joint adds up |
| At 0.4 scale | fits best: the palm stays empty, the motors live in the forearm | probably doesn't fit: pen-sized actuators need a human-size palm | tight: an N20 is ~12 mm across; 5-6 in a 3-4 cm palm is hard |

Sources: tendon hands and the Optimus V3 patents ([humanoid.guide](https://humanoid.guide/tendon-driven-humanoid-hands/),
[Droids substack](https://droids.substack.com/p/the-forearm-is-the-new-hand-inside),
[Teslarati](https://www.teslarati.com/tesla-optimus-v3-hand-arm-details-revealed-new-patents/); the DoF and actuator
counts differ between write-ups, so they are approximate); linkage hands
([humanoid.guide](https://humanoid.guide/humanoid-hand-micro-linear-actuators/), vendor figures);
tendon vs in-hand ([FIRGELLI](https://www.firgelliauto.com/blogs/robotics/tendon-driven-vs-in-finger-humanoid-robot-hand-actuators));
worm-drive fingers ([EyeSight Hand, arXiv 2408.06265](https://arxiv.org/pdf/2408.06265): N20 + 20:1 worm, ~19 N
fingertip continuous, unverified here); a Bowden-cable hand with its motors in the **torso** for payload-limited
humanoids, 236 g at the hand, >18 N fingertip ([arXiv 2512.24657](https://arxiv.org/abs/2512.24657), abstract only).

## Hands we could build from

| Hand | Fingers | Drive | Mass | Cost | Notes |
|---|---|---|---|---|---|
| **Aero Hand Open** (TetherIA) | 5, 16 joints, 7 DoF | tendons, 7 servos | 389 g | $314 kit | ESP32 + ROS 2; firmware Apache-2.0, **design files CC BY-NC-SA 4.0** (the same terms as this repo's designs). Human size. [README](https://github.com/TetherIA/aero-hand-open), [site](https://tetheria.github.io/aero-hand-open) |
| **ORCA** | 5, ~17 DoF | tendons, Dynamixel | n/a | ~$2.4k (v1, one listing) | "poppable" joints that dislocate instead of breaking; matched LEAP's accuracy in its paper. [paper](https://www.alphaxiv.org/abs/2504.04259) |
| **LEAP Hand** | 4 | a servo at each joint | n/a | ~$2k (v1) | the common lab starter; no fifth finger; big |
| **Amazing Hand** (Pollen) | 4, 8 DoF | servos in the hand | n/a | ~EUR 290 | small and cheap; four fingers |

Prices and counts from [motari.io](https://motari.io/robots/grippers-and-hands) and the projects' pages; check the
current BOMs before buying. None of these is built for a 0.7 m robot.

## Where that leaves us

Nothing off the shelf fits as it is: the five-finger designs are human size and back-drivable. The pieces that do
fit this robot point at a design of our own:

- **Tendons, motors in the forearm** (or the upper arm or torso, like the Bowden-cable hand), so a small palm stays
  empty and the hand stays light.
- **Self-locking drives** (a worm or lead screw winding each cord) so the hand holds the leash with the power off.
- **Fewer motors than joints:** curl each finger with one cord through all its joints (the Aero Hand drives 16 joints
  with 7 motors), plus the thumb's swing. About 6-7 motors per hand.
- **Position feedback on every drive** and the leash load cell in the forearm, run by the hand board.

That was the research's leading candidate. The builder kept the tendons, the forearm motors and the fewer-motors
idea, and chose plain servos over self-locking drives (above). The Aero Hand Open is the closest existing design to
learn from (and its files are licensed for this kind of use).

## What the sims say (2026-12-24)

Plain MuJoCo on the CPU (`sim/src/humanoid/hand/`); the generated reports and pictures are in `sim/data/hand/`,
the videos in `sim/videos/` (not in git), and `sim/README.md` has the commands. The one-finger runs have cords
sliding in their channels without friction; the whole hand was run without friction and with it (below).

### One finger, five drives (`finger_compare.md`)

The same human-size index finger and the same MG996R, against a palm and a fixed thumb, on a 30 mm handle:

- **Linkage** (the joints tied on one curl path, pulled at the knuckle): holds the most (50 N) and is the only one that
  presses with its fingertip (17 N); but it can't change shape to fit what it holds.
- **Spiral spool, 15 -> 5 mm (ours):** 40 N; the fastest to close (0.41 s), the least servo effort for a given pull,
  the best on bare plastic. The big radius winds cord fast while the finger swings shut, the small one pulls hard once
  it grips.
- **One cord on a 10 mm round spool (the usual):** 30 N. Adding an **opening cord** changes nothing about the grip (it
  goes slack while gripping); it only opens the finger by force.
- **A 7 mm round spool** is stronger but runs out of cord before the finger wraps a 30 mm handle: a spool small enough
  to be strong is too small to close the finger. The spiral is the way out of that.
- **The closing order matters:** with spring preload on the outer joints the knuckle swings first and the finger then
  wraps (30 N); with weak springs all joints curl at once and the same finger holds 18 N.
- **Cord fingers don't press with the tip:** pushed on a flat surface they fold and press with the middle. A fingertip
  pinch needs a linkage or a stop; for a leash it doesn't matter.

### The whole hand on a leash handle (`hand_compare*.md`, `hand_friction.md`, `hand_*.png`; videos `sim/videos/hand_spiral*.mp4`)

Four fingers and a thumb that swings round to face them, a palm with a heel pad, a servo per finger and two for the
thumb in the forearm (230 mm of forearm holds six servo cases in two rows), and a 30 mm handle (also 20 and 40) that is
free to move once the hand has it. Every number is the **worst of three runs** with the handle starting in slightly
different places: where the handle settles decides a lot (one pull held 122 N from one start and 292 N from another).
**Cord friction** is capstan friction round every bend (90 deg of routing from the forearm, then each joint): mu 0.1
for Dyneema in PTFE tube, 0.25 in bare printed channels (both guesses until the bench measures them). The table is the
PTFE build (the decided one); holds without friction and with bare channels for comparison.

| | Holds (weakest way): no friction / **PTFE** / bare | Grip setting to hold 70 N | Current then | Holding a walking dog (20 N) | Survives a 0.1 s yank |
|---|---|---|---|---|---|
| One cord per finger, 10 mm spools, 6 x MG996R | 139 / **143** / 77 N | 90% | 11.2 A | 5.9 A | 112 N |
| Linkage fingers, 6 x MG996R | 219 / **203** / 183 N | 40% | 5.0 A | 4.4 A | 197 N |
| Ours, spiral spools, 6 x MG996R | 190 / **185** / 164 N | 80% | 10.0 A | 5.3 A | 131 N |
| **Ours, spiral spools, 6 x STS3215 bus servos** | 333 / **354** / 311 N | **42%** | **5.7 A** | **4.1 A** | **291 N** |
| Ours, one STS3215 for all four fingers (whiffletree), 3 servos | 95 / **105** / 79 N | 90% | 4.9 A | 3.8 A | 84 N |

**Grip setting** is the bus servos' torque limit (share of stall torque, so of stall current) the grip needs to hold
the pull from every direction; **current** is that share of every curling servo's stall current, what the hand draws
and heats holding the leash. (Corrected 2026-12-24: the first version searched by halving and only pulled the way that
was weakest at full strength. At a light grip the weak way is along the handle, where only friction holds it, so it
reported a walk at ~1.5 A.)

Seated in the palm first (below), the leading hand holds a 20 N walk at 1.7 A instead of 4.1 A.

Today's robot falls at 12-20 N of steady leash pull and a 20 N lunge knocks it over; trained to brace, ~42 N
(`sim/data/leash/`): for now the robot is the limit, not the hand. The hand is ~250 g printed plus ~330 g of servos.

- **The servo matters more than the finger design.** On MG996Rs the cord hands need 80-90% of stall to hold 70 N
  (10-11 A, 70-80 W into the forearm): fine for a jolt, too hot for a walk (the linkage, 40%). The same spiral hand on
  STS3215 bus servos holds ~350 N, and 70 N at 42% of stall.
- **Friction doesn't change the ranking.** PTFE-lined channels cost the leading hand 35% of its squeeze, bare printed
  ones 62%, but what it holds hardly drops (friction also resists the handle prying the fingers open); the yank it
  survives drops 18% (PTFE) and 31% (bare). The linkage loses least (fewer bends); one servo for four fingers can't
  hold 70 N at all with bare channels.
- **Where the handle sits when the fingers close decides the holding current.** From the usual start (near the
  knuckles) the handle slides ~14 mm back onto the heel pad once the clamp lets it go, away from where the fingers
  closed, and most of the squeeze goes (at a 10% grip from 66 N to 5 N): a 20 N walk then costs ~4 A (~30 W at
  7.4 V) on the leading hand with PTFE channels, about as much as 70 N. **Seated against the heel pad before the
  fingers close** (`hand_compare_mu010_seat12.md`, `hand_spiral_bus_mu010_seat12.mp4`) it stays put: a 20 N walk
  costs **1.7 A (12% grip, ~13 W, ~2.5 W a servo)**, 70 N 4.1 A, and even closing snug and then only holding position
  holds 20 N (1.5 A). Every cord design gains about as much (round spools 5.9 -> 2.8 A, the spiral on MG996Rs
  5.3 -> 2.5 A); the linkage, whose fixed curl suits a handle near the knuckles, holds less seated (127 N, from 203).
  So the grab presses the handle into the palm first (or the palm guides it there), then closes. The return springs
  cost some squeeze too (without them 131 N instead of 81 N at a 30% grip, unseated). At ~13 W a latch for long holds
  stays optional.
- **Hold by squeezing with a grip setting matched to the pull,** raised when the dog pulls (a leash load cell, or the
  fingertips feeling a slip), lowered when the leash is slack. Closing snug and then only holding position let go in
  most runs unless the handle was seated first. A torque limit needs bus servos; a PWM servo has none (blocked by
  the handle it pushes at full stall current).
- **One servo for four fingers** is too weak with this servo (~100 N, no margin as a hook); the saving (three servos
  fewer, 165 g) isn't worth it yet.
- **The thumb does little so far** (~10-50 N of the squeeze): its geometry is a first guess. It is the hardest part of
  the hand, and the next thing to work on in the sim, with the grab itself (the hand moving onto the handle and
  pressing it into the palm, instead of a clamp holding the handle while the hand closes).
- **Not modelled,** so the real hand will differ: cord stretch, gear backlash, soft pads, the arm swinging, and the
  friction's real size (0.1 and 0.25 are guesses). The bench measures these.

## Next steps

1. ~~Sim one finger~~, the whole hand, ~~channel friction~~, ~~why holding costs so much~~ (the handle seat): done
   (above). Next in the sim: the grab itself (the hand moving onto the handle and pressing it into the palm) and a
   better thumb (where its base sits, how far it swings, its spring balance); then the arm holding the hand instead of
   a fixed mount.
2. **Pick the servo:** the sim points at a bus servo with a torque limit and feedback (the STS3215 class, ~55 g, 45 x 25
   x 35 mm): strength margin, settable grip, and the position and load read-back that learning from demonstrations
   needs anyway. The four MG996Rs on hand are fine for the first finger on the bench.
3. ~~**CAD the finger and its test stand**~~: done 2026-12-25 (`docs/FINGER_BENCH.md`, `./cad/run build finger`): the
   sim's index finger in printed halves on steel pins, a fingertip pocket for a magnetic sensor under silicone, elastic
   springs with settable preload, the spiral spool (15 -> 5 mm) on an MG996R, and a stand with the 30 mm bar and the
   thumb. The PTFE goes where the cord bends: tube round the palm's 90 deg bend, tape (or bare, to compare) in the
   joints' grooves; the straight channels don't need it.
4. **Bench it:** grip force on a 30 mm bar, cord tension, current while holding, how it takes a yank, and how much the
   channels lose to friction; feed the measured numbers back into the sim (`finger.py`, `hand.py`).
5. Then the thumb, then the whole hand, then the arm it bolts to.
