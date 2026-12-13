# Robot architecture: what runs where

Condensed from the builder's research "Humanoid Robot Architecture: What Runs Where" (a separate Claude conversation,
2026-12-06), plus where this build stands and the senses plan (2026-12-07). Numbers the research marked as estimates
are still estimates. The builder's standing rules override it (a go before every run; no safety-harness recommendations).

> **Naming (2026-12-12):** this file's "layers" are **compute tiers**: which computer runs what. What the robot can
> *do* (walking reflexes, whole-body control, navigation + perception, voice and manipulation) is a separate stack,
> the **capability layers** L1-L4, in `CAPABILITY_LAYERS.md`; the navigation build plan is `LAYER3_PLAN.md`.

## Five layers (bottom: simple, fast, keeps it upright; top: smart, slow, allowed to crash)

| Layer | Hardware (suggested) | Rate | Runs | If it fails |
|---|---|---|---|---|
| Offboard | home PC / cloud GPU | ~1 s | big language model, voice mimicry, training, log storage | keeps walking, says the network is gone |
| Jetson | Orin Nano 8 GB (Orin NX later) | 10-30 Hz | vision, lidar, sound bearing, speech to text, web page, event clips | the balance computer stops the walk command: it stands |
| Balance computer | its own board (the builder: not the AI Jetson; a second Jetson is fine) | policy 50 Hz, estimator 1 kHz | state estimator, walking policy, CAN buses, black-box log | the reflex layer runs the stored crouch |
| Microcontrollers | CAN reflex board (bare metal / RTOS), hand boards, face-servo board | ~1 kHz | watchdogs, faults, e-stop, grip + slip, face | drivers hold with damping; a hardware watchdog opens the contactor after the fallback |
| Drivers + sensors | RS01 drivers, IMU, encoders | 1-40 kHz | position + current loops, temperatures | that joint counts as failed |

Rules: nothing upstairs can stop it standing; each loop runs at the rate its job needs; every failure response is
chosen in advance and tested. The reflex microcontroller is its own board from day one. (The research lets the policy start on isolated cores
of the Jetson; the builder decided against that on 2026-12-07: the AI Jetson stays for AI only.)

## Numbers worth keeping
- **CAN:** MIT-mode frames (position, velocity, kp, kd, feed-forward torque), the fast loop inside the driver. 30 joints
  at 50 Hz is ~36% of one 1 Mbps bus; 200 Hz needs ~3 buses. One bus per limb, 120 ohm at both ends; read temperature
  and current from every driver; read all buses from one machine (one clock).
- **Rates:** policy 50 Hz is the norm (Berkeley Humanoid, Digit, G1); a G1 deployment streamed commands at 500 Hz
  between 50 Hz policy steps. Match the sim's rate and delay on hardware; keep the observation recipe identical.
- **Watchdogs:** drivers watch the reflex board (50-100 ms: hold with damping); the reflex board watches the policy (3
  missed cycles: stand, then crouch); the policy watches the Jetson (0.5 s: stop walking); a hardware watchdog chip
  watches the reflex board (opens the motor contactor once the fallback has finished).
- **Failure ladder:** log + warn, derate, stop the task (stand / crouch), controlled lowering, hardware e-stop last
  (cutting power drops a humanoid). Stall = high current, no movement; heat = staged current cuts.
- **Stops:** soft (button, or the word "stop" going straight to the reflex layer, never through the LLM) runs the
  fallback crouch; hard (wired mushroom) opens the contactor. A tilt / free-fall check in the reflex layer goes limp
  and tucks when it's past saving.
- **Power:** compute on its own regulated rail; BMS, fuse, contactor with pre-charge on the motor rail; warn at 30%,
  sit down by 15% (suggestion).
- **Logs:** MCAP via ROS 2; a 50 Hz black box on the policy computer; rosbag2 snapshot mode for clips around events;
  chrony with the policy computer as the time source; stamp samples where they're born.
- **Jetson budget (8 GB shared):** OS + ROS + web 1.5-2.5 GB, vision 1-2, speech to text ~1, text to speech 0.5-1.5,
  keep 1+ free. The Orin Nano has no hardware video encoder: record the camera's own MJPEG/H.264, or clips only.
- **Learning:** VideoMimic (phone video -> 3D scene + motion -> RL in sim -> one policy on a height map), LadderMan
  (G1 climbs ladders, depth policy, zero-shot), ASAP (fix the sim from real logs). Weights frozen while it walks;
  every policy versioned, the previous one a button away.
- **Leash:** taut/slack switching; an inline load cell sampled 200-500 Hz (common 10/80 Hz amplifier boards are too
  slow); the handle loads the forearm frame, not the fingers; a breakaway link; train with random pulls at the hand.

## Build order (from the research)
1. Measure: 50 Hz log, temperatures + currents, clock sync, command-to-motion delay. 2. Safety backbone: reflex
board, hardware watchdog, wired e-stop, contactor; try every failure. 3. Separate the balance computer. 4. Walk
free-standing indoors. 5. Hand + leash hardware. 6. Perception. 7. The dog. 8. Close the learning loop (real logs ->
fixed sim -> retrain; then skills from video: stairs, a ladder). 9. Face, voice, LLM at any point.

## Where this build stands (2026-12-07)
- Bench: Pi 3B + the serial USB-CAN adapter; leg D's walk loop runs ~48 Hz in MIT mode, 4 motors on one bus. The
  ladder's limit at full speed (the knee whips round faster than a 50 Hz loop follows) is the case for streaming
  commands faster between policy steps (as the G1 does), which needs a faster CAN path than the serial adapter.
- Jetson (Ubuntu 24.04, 6 cores, 7.3 GB): RPLIDAR C1 on /dev/ttyUSB0 (tested, `jetson/README.md`) and the MMlove
  stereo camera (USB "3D USB Camera" 32e4:0035: both eyes side by side in one frame, so always in sync; up to
  3840x1080 at 60 fps). No ROS yet (Ubuntu 24.04 pairs with ROS 2 Jazzy).
- Real-to-sim: a handheld 3D scanner for exact meshes of real objects (a ladder, stairs) to train on (the builder,
  2026-12-07); scans give shape only: mass, friction and flex still have to be measured or randomised.

## Senses: lidar + stereo + mics working together
- What each is good at: the **lidar** gives exact distance all round, but only in one flat slice, with no idea what
  anything is. The **stereo camera** sees what things are and gives 3D depth ahead, good up close and rough past a
  few metres, blind in the dark and on blank walls. A **mic array** gives the direction of a sound (not its
  distance), all round and in the dark.
- Put them in one frame and on one clock: one rigid bracket for the lidar and the camera, calibrated once (where each
  sits relative to the other), every sample time-stamped on the Jetson.
- The combos: the camera finds a thing (person, dog, ladder) -> its direction -> the lidar points in that direction
  give the exact distance, and a track over time. The lidar's ring of points drawn into the camera image anchors and
  corrects the stereo depth. A sound's direction picks which person is talking (or turns the head toward it before
  the camera can see it). The lidar builds the room map and keeps track of where the robot is in it (SLAM); stereo
  depth adds what's above and below the lidar's slice (table edges, steps, the dog) to the same map.
- Mounting: the lidar needs a clear 360 view (top of the head, or a gap in the torso); the stereo camera angled down
  ahead covers the ground the feet will step on.

## CAN layer options (2026-12-07)
- Today's limit is the serial AT adapter (one command at a time, ~2.3 ms each, at most 3 queued), not CAN or the Pi:
  4 motors x (command + reply) at ~48 Hz uses ~6% of the 1 Mbps bus. An RS01 frame (29-bit id, 8 bytes) is ~0.15 ms
  on the wire, so a motor costs ~0.3 ms per cycle: 4 motors ~500 Hz at 60% bus load, 6 per bus (a leg) ~330 Hz.
- Options: (1) a SocketCAN USB adapter (candleLight / gs_usb type; Linux sees can0) on the Pi or the Jetson, same RS01
  frames without the AT wrapper; (2) the Jetson's own CAN controller (can0, mttcan, present but down): ruled out, see below; (3) a microcontroller CAN board with 2-3 buses (the reflex layer above): the
  50 Hz policy sends targets, the board streams 500 Hz-1 kHz and runs the watchdogs. A Pi 5 doesn't help by itself;
  CAN FD needs drivers that speak it (the RS01 is classic CAN); EtherCAT needs other motors.
- **Decision (the builder, 2026-12-07): no CAN on the AI Jetson; it stays for AI only.** The motors, the walking policy and
  the safety checks go on separate hardware; the builder is open to a second Jetson for that job.
- **Sim check (2026-12-07), leg D's ladder to full speed with a native-CAN adapter model** (replies ~0.4 ms, no stale-reply
  filter): at 50 Hz it still trips at full speed (hip +1.6 N*m); at 100 Hz full speed passes (strayed 1.5 deg, extra
  push p99 1.17 / worst 1.37 against the 1.2 / 1.5 lines: marginal); at ~150 Hz it passes with room (1.4 deg, 0.97 /
  1.16). The loop rate is what matters; the adapter is what lets it go up. The sim's leg is lighter than the real one
  (run 198 needed more than the sim), so the bench decides. The tool's MIN_RTT (1.4 ms, an AT-adapter quirk) must go
  with the new transport.
- **Target (2026-12-08): 200 Hz per motor, one bus per leg (6 motors), built so it could do ~350.** The builder's buffer rule
  (able to do 6, run 4: about 2/3 of what's reliable). At 200 Hz with 6 motors: the wire ~1/3 busy (2400 frames/s x
  ~0.135 ms); the last reply back ~2-3 ms into the 5 ms tick (sim model of the USB adapter: unmeasured); the
  Pi 3B measured ~2 ms of Python CPU per tick for 6 motors (stand-in motor over a local socket, 2026-12-08: 200 Hz = 39%
  of one core, tops out ~400 Hz; 4 motors ~1.3 ms per tick). One leg on the Pi 3B fits; both legs in one Python loop
  (~80% of a core) doesn't leave the buffer, so the 200-500 Hz stream for both legs goes to its own hardware (the
  reflex / CAN microcontroller layer, C code, microseconds per tick) or a faster computer, with the 50 Hz policy above.
- **Tool side done 2026-12-08:** `pi/robstride_can.py` (SocketCAN; `--can can0` on both tools; Robot Lab
  `ROBOTLAB_PI_CAN`, the Stop button included); simulator `SimCan`. Waiting on the adapters.
- **Both legs, one program per leg (2026-12-08, simulator; `pi/robstride_legs.py`).** Python runs a program on
  one core, so the legs get one program (process) each, pinned to its own core, each owning its leg's bus; a
  coordinator (the policy's seat) writes targets 50 times a second into shared memory (lock-free), and each leg moves
  between them along the commanded velocity at 200 Hz. Safety between them: one stop flag checked every tick; heartbeats
  (a leg silent 50 ms stops everyone; the coordinator sees a crashed leg's process end within 20 ms); targets older
  than 60 ms (3 policy steps) or the coordinator gone stop the legs; a stop freezes each motor where it is and fades
  the spring over 0.5 s, then switches all six off together; a crashed leg's motors go off by their canTimeout.
  `test_robstride_legs_sim.py` (real processes, real time, stand-in motor processes running the sim's joint
  physics): both walk; killing one leg's program (the other noticed in ~25 ms; the dead leg's motors off by
  canTimeout at ~0.2 s); the policy stalling (both noticed at ~62 ms); one leg's abort (the other in ~4 ms).
  **On the Pi 3B itself** (temp folder, no bus): all 4 pass; both legs at 200 Hz at once, each ~33-37% of its own core
  (the stand-in motors on core 0, the coordinator on 1, legs on 2 and 3); 1 late tick in 3 walks. Not a bench tool yet
  (no command line / Robot Lab page): that comes with the second leg and adapter.
- Timing lessons: 25 ms heartbeats stopped healthy runs (plain Linux can freeze a process that long now and then);
  the PC's WSL is a VM and not a fair timing test (pinning to its virtual cores made stalls worse); the Pi is the
  judge. Real-time priority / an isolated core on the Pi (sudo) are the next step if the bench shows late ticks.
