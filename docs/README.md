# docs/ — design write-ups

The reasoning behind the robot: what was decided, why, and what was measured. `PLAN.md` (at the root) holds the
status and the day-by-day history; these hold the longer explanations.

| File | What |
|---|---|
| `ARCHITECTURE.md` | the robot's five **compute tiers** (offboard PC, Jetson, balance, motor controllers, drivers: which computer runs what), its senses, the real-to-sim loop |
| `CAPABILITY_LAYERS.md` | the robot's **capability layers** L1-L4 (walking reflexes, whole-body control, navigation + perception, voice + manipulation brain): what each does, how they connect, what is ready-made, what GR00T / SONIC / BeyondMimic / ZEST are and aren't |
| `LAYER3_PLAN.md` | the Layer 3 game plan: navigation + perception built first on a wheeled rover (ROS 2, lidar, stereo, local voice commands), then ported to the biped |
| `LEG_DESIGN.md` | the leg and hip: layout, joint ranges, the push-rod ankle, the hip, the cable routes, the sim results behind each choice |
| `HAND_OPTIONS.md` | five-finger hands: tendons vs palm linkages vs worm drives, the open hands (Aero, ORCA, LEAP), what the robot needs; decided 2026-12-21: servos in the forearm pulling tendons, human size if needed, one finger first (sim, CAD, bench) |
| `FINGER_BENCH.md` | the first finger (2026-12-25): the sim's index finger as parts to print, on a bench stand with an MG996R and a 30 mm bar; parts, what to buy, putting it together, what to measure |
| `DOCK.md` | the dock (2026-12-26): where the robot parks powered off, backing in onto two pins on its pelvis; on a wall or free-standing (pre-cut 2040 aluminium); walking in the air on it; parts, what to buy, putting it together, what the build checks |
| `FACE.md` | the face (2026-12-26): a 64 x 32 LED panel's eyes behind a printed visor, drawn by a MatrixPortal S3 (firmware in `face/`); on a tripod for now; parts, what to buy, putting it together, the firmware and its commands, what the build checks |
| `LEASH_SENSOR.md` | the leash sensor (2026-12-25): a load-cell swivel on the pelvis's side tells the walk how hard the dog pulls and which way; its parts, what to buy, how the sim models it, what it's worth to the walk |
| `FITLOG.md` | test-piece results: printer accuracy, hole / insert / bearing fits, shrink per material |
| `CAD_START_2026-11.md` | the first CAD notes (test pieces, buy list, the motor module), kept as history |

Research report from the start: `~/reports/Humanoid robot build decisions.md`.
