# robot-lab/ — the Robot Lab website

The project's dashboard: http://localhost:8023/ on the PC, or the PC's address from another device on the LAN.

**Home LAN only.** It has no login and it can start motor tests on the bench: never expose it to the internet.

| Page | What's there |
|---|---|
| Plan (home) | the phases and their steps, the day-by-day schedule (who does what, done dates) |
| BOM | everything bought or to buy: cost, status, what it's for, months of budget |
| Prints | every printed part: folder, material, preview, how to print it, printed / fitted counts, the print log (material, quality, grams), and the screws/inserts each part needs |
| Motors | each motor (by chip id) with its bench tests, results and charts, and the tests you can start |

**How it works:** a small Django app with a SQLite database (`db.sqlite3`), running as the `django-robotlab` service.
Bench tests run on the Raspberry Pi: the app copies the tools in `pi/` to the Pi ("Update" in the status bar), starts a
test over SSH, streams its output into the page and saves the log. One test at a time; STOP on every page halts the Pi
tools and switches the motors off. It never starts a test by itself: every run is a button press.

"Sync from the CAD build" (Prints page) reads what the last `./cad/run build` made (`prints/checks/*.json`): names,
folders, materials, sizes, masses and print notes. It never changes a part's status or counts.

```bash
.venv/bin/python manage.py test              # the tests (the Pi is faked; nothing touches the bench)  = ./check lab
.venv/bin/python manage.py runserver 0.0.0.0:8023   # by hand (normally the service runs it)
sudo ./install_service.sh                    # install / refresh the service (template: django-robotlab.service)
sudo systemctl restart django-robotlab       # restart it
```

| Folder | What |
|---|---|
| `roadmap/` | plan, schedule, BOM |
| `prints/` | parts, print jobs, hardware (screws, inserts, bearings) |
| `motors/` | motors, bench test definitions (`runner.py`), log analysis (`analysis.py`) |
| `robotlab/` | settings (where the Pi, the tools, the logs and `prints/` are) |
| `media/` | bench test logs (CSV), not in git |
| `db.sqlite3` | the data, not in git: `tools/backup.sh` snapshots it to the E: drive |

Its own Python environment (`.venv`, packages in `requirements.txt`): never install into the simulator's.
To rebuild it: `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt`.
Code notes for Claude: `CLAUDE.md`.

**Connects to:** `pi/` (the tools it deploys and runs), `pi/logs/` (the first bench logs), `prints/` (parts and
pictures), the Pi over SSH (`kali`).
