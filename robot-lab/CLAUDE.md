# Robot Lab: motor inventory + bench tests (humanoid project)

Single-user Django 5.2 + SQLite, no auth, LAN only. Apps: `roadmap/` (game plan + BOM; the home page), `motors/` (motors + bench tests), `prints/` (3D prints + hardware). Port **8023**.
Open: http://localhost:8023/, or the PC's LAN address (WSL mirrored networking; `private/NETWORK.md`).
Run: `cd ~/humanoid/robot-lab && .venv/bin/python manage.py runserver 0.0.0.0:8023`
(unit file: `django-robotlab.service` here; install with sudo, see below).
Tests: `.venv/bin/python manage.py test` (SSH is faked; no test touches the bench).
Own venv (`robot-lab/.venv`, packages in `requirements.txt`): never install into the simulator's (`sim/.venv`).

## How it works
- The web app runs on the PC. The bench tools (`pi/robstride_at.py` read-only, `pi/robstride_move.py` motion)
  run on the Pi (`ssh kali`, files in `~/robstride`). The app copies them there ("Update" in the status bar = deploy)
  and shows whether the Pi's copies match the repo.
- `motors/runner.py`: every test is a `Kind` (tool, subcommand, settings with the same caps the tools enforce,
  `moves`, a `confirm` checkbox for what must be true on the bench). `start()` validates, creates a `Run`, and launches a
  detached worker `manage.py execute_run <id>` that runs the command over SSH, streams output into the row, parses the
  tool's last line `RESULT {json}`, and copies the CSV log to `media/runs/run_<id>.csv`.
- One run at a time (one serial port). A run whose worker died is marked failed automatically.
- STOP (every page): `pkill -TERM` the tools on the Pi (their SIGTERM handler aborts and disables the motor), then
  `robstride_at.py disable --ids <every known id>,127`. The motors' CAN timeout (set every run) is the backstop,
  and the power switch is the real e-stop.
- `motors/analysis.py`: chart series from the CSVs; per-motor key numbers (breakaway, friction fit, round trip, spin
  drag, torque vs typed-in hook-scale readings, heating rate) next to what the simulator assumes; the new-motor checklist.
- Motors are keyed by chip id (`uid`), so a motor stays itself when its CAN id changes. The CAN id only changes through
  the "Set CAN id" test (comm type 7, verified by the chip id answering at the new id).
- `import_bench_history`: seeds M01 with the 2026-11-23 bench logs (idempotent).

## New motor (all RS01s ship as CAN id 127: one new motor on the bus at a time)
Add motor -> Scan -> Register (label + next free CAN id; the set-id run follows) -> on its page run the checklist:
Status, Swing, Spin (nothing on the output) -> set status "Tested OK".

## Prints (`/prints/`)
- `Part` = one printable design (code = CAD name, `stage` = its folder under `prints/` (hip/left, leg/right, test-pieces...), material, needed/printed counts, status design/todo/printing/
  printed/fitted/not_needed, priority, blocked_by). `PrintJob` = one attempt: qty, OK/failed, **material actually used,
  brand/colour, quality 1-5, slicer settings, weighed grams**, notes. Printed (+n) counts up; a failure logs quality 1.
- `Hardware` (screws, inserts, bolts, bearings; stock have/ordered/to buy) and `PartHardware` (per piece + what for).
  `/prints/hardware/` totals every item over all parts and "still to fit" (parts not yet fitted).
- "Sync from the CAD build" reads `prints/checks/<target>.json` (name, folder, material, qty, size, mass, print notes),
  written by `./cad/run build`; it never touches status or counts. Previews/STL/STEP are served read-only from `prints/` (`/prints/file/...`).
- `seed_prints`: sync + the print history to 2026-11-23 + hardware links (idempotent). Quality was only filled in
  where the builder described the result; A3 pads / the TPU foot are marked "CONFIRM" (printed 11-23?).

## Game plan + BOM (`/` and `/plan/bom/`)
- `Phase` (13: research, sim, coupons, bench, intake, leg, electronics, control, walking, dogwalk, vision, stairs, look)
  with `Step`s (done/doing/next/blocked/later, done_on, detail, link to an app page or repo file). Marking a step
  doing/done starts its phase. `BomItem` = bought/to-buy things (not printed parts), each tied to a phase: qty, unit
  cost (+ estimate flag), have/ordered/to buy/maybe, role, vendor. BOM page totals spent vs to buy and, if `private/robotlab.json`
  sets a monthly budget, how many months the rest takes. The Jetson Orin Nano Super ($399, robot computer replacing the Pi on the robot) is under electronics.
- `seed_roadmap` (idempotent, never overwrites edits made in the app).
- **Keep it current:** when work finishes or is bought, update the step/phase/BOM in the app (or via `manage.py shell`),
  not only PLAN.md. PLAN.md keeps the detail and decisions; the app is the overview the builder uses.

## Data
`db.sqlite3` and `media/` (logs) are the data: not in git; back them up. `ROBOTLAB_DB=/path` points at another DB for
experiments; never experiment on the real one.

## Install the service (needs sudo)
`sudo robot-lab/install_service.sh` (fills the template `django-robotlab.service` with this folder and the user)

## Later
Robot joint map + calibration offsets; power/battery logging; multi-motor bus tests; export per-motor measured values to
the simulator spec.
