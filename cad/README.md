# cad/ — the part designs, as code

Every printed part is a Python function (CadQuery, on the OpenCASCADE geometry engine) instead of a drawing. A part
is built from the motor's real dimensions (RobStride's official RS01 3D model, plus caliper measurements), so when a
number changes, every part that uses it follows.

**How it works:** `./cad/run build <target>` makes each part's solid, stamps its part number into it, runs the
checks, and writes an STL (to slice) + STEP (to open in a CAD program) + a preview picture into `prints/`. It puts
each part in its body-part folder (`prints/hip/left`, `prints/leg/right`, ...: the rules are in
`src/humanoid_cad/folders.py`) and gives every folder a README: what to print there, the material, the weight and how
to print each part. Right-hand parts are mirror images of the left ones (`leg/right.py`); their names end in R (H1R).

Every part must pass every check, every build:
- one valid solid that fits the 300 mm bed, no piece starting in mid-air, no flat ceilings that need supports
  (unless its notes say where the supports go);
- clear of the motor (its real 3D model), keeping its designed clearance;
- holes that line up with the motor's own to within 0.05 mm;
- the STL and STEP read back from disk and match the solid;
- the whole assembly (hip, leg, knee test, motor module, rover) swept through every joint's range with nothing hitting
  before the stops do, and the cables' free loops long enough at both ends of each range.

```bash
./cad/run build all                # everything (~40 min) -> prints/
./cad/run build hip leg            # just those targets
./cad/run build --list             # targets and where their parts go
./cad/run test                     # the tests; ./cad/run test tests/test_hip.py for one file
./cad/run python -m humanoid_cad.fetch     # download + verify RobStride's RS01 model into vendor/ (once)
./cad/run python -m humanoid_cad.showcase  # text -> part: three small examples built from their descriptions (SHOWCASE.md)
```

| Target | Makes |
|---|---|
| `hip` | hip H1-H7 + H11, left + right → `prints/hip/`; bench stand H8-H10 + H12 → `prints/test-rigs/hip-stand`; 6808 coupons C6 |
| `leg` | thigh T1-T4D, shin D1-D3, ankle + foot D4-D19, left + right → `prints/leg/`; printed stand-ins → `test-pieces` |
| `knee-test` | the first knee (L4a-L4f) → `prints/test-rigs/knee-test` |
| `motor-module` | one motor on the bench (S1 seat, A1 arm, anchor, stops, tile) → `prints/test-rigs/motor-module` |
| `electronics` | Jetson case X1/X2, fan shroud F1 → `prints/electronics` |
| `pelvis` | the pelvis: halves P1 / P1R, 6808 blocks P2 / P2R, deck P3 → `prints/pelvis` |
| `dock` | the dock (parks the robot powered off; hangs it to walk in the air): its pins' bracket P10 → `prints/pelvis`; cradle B1, keeper pins B2, arm B3, wall plate B4, pin sleeves B7 → `prints/dock`; the free stand's gussets B5 and corner brackets B6 → `prints/dock/free-stand` (`../docs/DOCK.md`) |
| `face` | the face: front shell N1, visor N2, panel retainer N3, back cap N4 → `prints/head`, with its pictures (the head with its eyes lit, every mood, an idle GIF); the eyes' firmware is `../face/` (`../docs/FACE.md`) |
| `finger` | the first finger: phalanges G1-G3 (halves), pads G4, tip dam G5 → `prints/hand/index-finger`; its bench stand: palm block G6, spool G7, base G8, thumb G9, bar G10 → `prints/test-rigs/finger-stand` (`../docs/FINGER_BENCH.md`) |
| `leash-sensor` | **shelved 2026-12-25, not to print; `all` leaves it out**: the leash sensor on the pelvis's side: brackets P4, yaw carrier P5, arm root P6, nut plate P7, encoder cap P8, spacers P9 → `prints/pelvis/leash-sensor` (`../docs/LEASH_SENSOR.md`) |
| `rover` | the wheeled rover's chassis: V1 drive deck, V2 compute deck, V3 lidar mast, V4 camera bracket → `prints/rover` (`../rover/DESIGN.md`) |
| `test-pieces` | fit coupons C1-C5 → `prints/test-pieces` |

| Folder | What |
|---|---|
| `src/humanoid_cad/leg/` | the leg and hip: `hip.py`, `thigh.py` + `link.py` (the thigh's plates), `shin_pr.py` (leg D's shin), `ankle.py` + `calf.py` + `pushrod.py` (push-rod ankle), `right.py` (mirroring), `assembly_d.py` / `overview.py` (pictures) |
| `src/humanoid_cad/bench/` | bench parts: motor module, tile, coupons, Jetson case |
| `src/humanoid_cad/head/` | the head: `face.py` (the visor with LED eyes: shell, visor, retainer, back cap, the checks, the pictures) |
| `src/humanoid_cad/rover/` | the rover's chassis (`chassis.py`): decks, stand-ins for its bought parts, the assembly check and picture |
| `src/humanoid_cad/` | the shared pieces: `rs01.py` (motor model), `checks.py`, `features.py` (holes, inserts, labels), `tolerances.py` (fits, shrink per material), `measured.py` (caliper numbers), `build.py`, `folders.py` |
| `tests/` | the tests (pytest) |
| `studies/` | one-off design studies and their pictures (cable routes, crank options, ankle poses) |
| `data/` | the trained walk's poses, for the leg-layout study |
| `vendor/` | downloaded 3D models (RS01, Jetson case), not in git |

**Fits:** ABS parts are written 0.5% oversize to cancel ABS shrink (keep the slicer's shrinkage at 100%); hole, insert
and bearing fits are in `tolerances.py`, measured on the test pieces (`docs/FITLOG.md`).

**Connects to:** reads the robot's sizes from the simulator (`sim/src/humanoid/v1/layout.py`, `spec.py`: stdlib only,
never the torch side) and its recorded ankle loads (`sim/data/`); writes `prints/`, which Robot Lab's "Sync from the CAD
build" reads (`prints/checks/<target>.json`).

**Rules:** anything touching a motor is ABS, PETG elsewhere; every part carries its part number and built-in wire
channels. Never `uv add` in the simulator's environment from here: this folder has its own (`cad/.venv`).
