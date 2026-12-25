"""Compare finger designs in simulation (docs/HAND_OPTIONS.md): the proven ways of driving a finger from a servo in the
forearm, and ours, each through the same tests. Plain MuJoCo on the CPU; about a minute.

  ./sim/run python scripts/finger_compare.py            -> data/hand/finger_compare.{md,json,png}

Tests (humanoid/hand/finger.py has the details):
  close   the empty finger, servo told to go all the way: how long it takes, whether it gets all the way
  grip    a bar across the palm against a thumb (30 mm, about a leash handle; also 20 and 45; the bar is free, the
          finger pushes it into the palm-and-thumb pocket): the pull it holds before the bar comes out, three ways, with the servo at full strength; and the least servo effort (share of stall
          torque = of stall current, which is what heats it) that still holds 15 N, one finger's share of the
          50-70 N the whole robot can resist at all
  yank    the biggest 50 ms jolt (away from the palm) the grip survives, and the cord tension it takes: what the cord,
          its anchors and the servo's gears must be built for
  pinch   pressing the fingertip on a flat plate: force at the tip vs on the rest of the finger
"""

from __future__ import annotations

import json
import sys
import time
from dataclasses import asdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle  # noqa: E402

from humanoid.hand.finger import (  # noqa: E402
  MG996R, MM, PALM_Z, PULLS, Design, Spool, grasp, hold_effort, test_free, test_pinch, test_pull, yank_limit)

OUT = Path(__file__).resolve().parents[1] / "data" / "hand"
BARS = (20 * MM, 30 * MM, 45 * MM)
MAIN_BAR = 30 * MM
EFFORT_LOAD = 15.0  # N

DESIGNS = [
  Design("cord_r10", "One cord, springs open it (10 mm spool)",
         "proven: Aero Hand Open, InMoov, most prosthetic hands", "flexor", Spool(10 * MM),
         notes="The usual underactuated finger: one cord curls all three joints; spring preload on the outer joints "
               "makes the knuckle swing first, so it wraps round what it meets."),
  Design("cord_weak", "One cord, weak springs (all joints close together)",
         "proven finger, a spring choice to avoid", "flexor", Spool(10 * MM),
         springs=(0.003, 0.003, 0.003), preload=(0.0, 0.0, 0.0),
         notes="The same finger with light springs and no preload on the outer joints: they curl as soon as the "
               "knuckle does instead of after it, so the fingertip meets the bar early and the finger takes a worse "
               "grip. Here to show that the closing order matters."),
  Design("cord_r7", "One cord, springs open it (7 mm spool)",
         "proven (the same finger, a smaller spool)", "flexor", Spool(7 * MM),
         notes="A smaller spool: 43% more cord force from the same servo, but 22 mm of cord in 180 deg, short of the "
               "30 mm a full curl takes: it can't close all the way on nothing (it can on a bar)."),
  Design("pair_r10", "Curling + opening cord on one spool",
         "proven: Shadow Hand, Tesla Optimus (cords both ways)", "pair", Spool(10 * MM),
         notes="The single-cord finger (same springs) plus an opening cord wound the other way on the same spool: it "
               "pays out as the curling cord winds in and goes slack while the finger grips, so the grip is the "
               "single cord's; what it adds is opening by force (the springs alone open it gently)."),
  Design("linkage_r5", "Linkage: one fixed curl path, pulled at the knuckle",
         "proven: Inspire RH56 (with a screw actuator there)", "coupled", Spool(5 * MM),
         arms=(10 * MM, 0.0, 0.0), springs=(0.02, 0.0, 0.0), preload=(0.0, 0.0, 0.0),
         notes="Links tie the joints together (PIP = 1.1 x MCP, DIP = 0.8 x PIP): precise and stiff, but the finger "
               "can't change its shape to fit what it holds."),
  Design("spiral", "Ours: one cord on a spiral spool (15 -> 5 mm)",
         "ours", "flexor", Spool(15 * MM, 5 * MM),
         notes="The cord comes off a big radius first (fast while the finger swings shut) and a small one last "
               "(strong once it grips): the speed-vs-force trade of a hobby servo, moved to where it matters."),
]


def draw(ax, pic: dict, scene: str, title: str) -> None:
  ax.add_patch(Rectangle((-0.075, PALM_Z), 0.070, -2 * PALM_Z, color="#d8d6cc", zorder=1))
  if scene == "plate":
    ax.add_patch(Rectangle((-0.015, -0.050), 0.130, 0.010, color="#9a9a9a", zorder=1))
  if "bar" in pic:
    (bx, bz), r = pic["bar"]
    ax.add_patch(Circle((bx, bz), r, color="#b08a4e", zorder=2))
    (tx, tz), tr = pic["thumb"]
    ax.add_patch(Circle((tx, tz), tr, color="#e2c9bd", ec="#777", lw=0.6, zorder=2))
  for a, b, r in pic["caps"]:
    a, b = np.array(a), np.array(b)
    t = b - a
    n = np.array([-t[1], t[0]]) / (np.linalg.norm(t) + 1e-12) * r
    ax.add_patch(Polygon([a + n, b + n, b - n, a - n], color="#efeee8", ec="#555", lw=0.6, zorder=3))
    for c in (a, b):
      ax.add_patch(Circle(c, r, color="#efeee8", ec="#555", lw=0.6, zorder=3))
  for i, pts in enumerate(pic["cords"]):
    p = np.array(pts)
    ax.plot(p[:, 0], p[:, 1], color="#c0392b" if i == 0 else "#2e6fb5", lw=1.2, zorder=4)
  if pic["contacts"]:
    c = np.array(pic["contacts"])
    ax.plot(c[:, 0], c[:, 1], "o", ms=2.5, color="#222", zorder=5)
  ax.set_xlim(-0.07, 0.11)
  ax.set_ylim(-0.085, 0.03)
  ax.set_aspect("equal")
  ax.set_xticks([])
  ax.set_yticks([])
  ax.set_title(title, fontsize=7)


def main() -> int:
  OUT.mkdir(parents=True, exist_ok=True)
  t0 = time.time()
  results, pictures = [], []
  for d in DESIGNS:
    print(f"== {d.key}: {d.title}", flush=True)
    free, pic_free = test_free(d)
    pinch, pic_pinch = test_pinch(d)
    pulls = {}
    for bar in BARS:
      pulls[f"{bar / MM:.0f}"] = {k: test_pull(d, bar, k) for k in PULLS}
    effort = {k: hold_effort(d, MAIN_BAR, k, EFFORT_LOAD) for k in PULLS}
    bare = {k: test_pull(d, MAIN_BAR, k, friction=0.4) for k in PULLS}  # no rubbery pads: bare PLA / PETG
    yank = yank_limit(d, MAIN_BAR)
    pic_grip = grasp(d, MAIN_BAR).picture()
    r = {"design": asdict(d), "spool": d.spool.label(), "close": free, "pinch": pinch, "pulls": pulls,
         "effort_15N": effort, "bare_pulls_30": bare, "yank": yank}
    results.append(r)
    pictures.append((d, pic_free, pic_grip, pic_pinch))
    worst = min(v["holds_N"] for v in pulls["30"].values())
    print(f"   closes in {free['close_s']} s (all the way: {free['closes_fully']}); 30 mm bar holds {worst:.0f} N "
          f"(worst pull); effort for 15 N: {effort}; pinch tip {pinch['tip_N']} N; yank {yank}", flush=True)

  (OUT / "finger_compare.json").write_text(json.dumps(
    {"servo": asdict(MG996R), "effort_load_N": EFFORT_LOAD, "results": results}, indent=1, default=str))
  write_report(results)

  fig, axes = plt.subplots(len(pictures), 3, figsize=(8.4, 2.25 * len(pictures)))
  for row, (d, pf, pg, pp) in zip(axes, pictures):
    draw(row[0], pf, "free", f"{d.title}\nempty, servo all the way")
    draw(row[1], pg, "bar", "gripping a 30 mm bar (thumb behind it)")
    draw(row[2], pp, "plate", "pressing on a plate")
  fig.tight_layout()
  fig.savefig(OUT / "finger_compare.png", dpi=150)
  print(f"\nwrote {OUT}/finger_compare.md, .json, .png in {time.time() - t0:.0f} s")
  return 0


def _n(v: float, capped: bool = False) -> str:
  return f">{v:.0f}" if capped else f"{v:.0f}"


def write_report(results: list[dict]) -> None:
  dirs = list(PULLS)
  lines = [
    "# Finger designs compared in simulation",
    "",
    "Generated by `./sim/run python scripts/finger_compare.py` (never edit by hand). Plain MuJoCo, one human-size "
    "index finger (phalanges 45 / 26 / 22 mm) and a palm, driven by an MG996R-like servo (1.08 N m stall, 7 rad/s, "
    "180 deg; its inertia is an estimate) through a cord in channels, friction 0.7 (rubbery pads). Why and what for: "
    "`docs/HAND_OPTIONS.md`; the model: `src/humanoid/hand/finger.py`.",
    "",
    "**One finger, a palm and a fixed thumb, not a hand**: a whole hand shares the load across four fingers, so it "
    "holds several times these numbers. What these are good for is comparing the designs with each other.",
    "",
    "**Holds** means the bar moved less than a quarter of its diameter (7.5 mm for the 30 mm bar), in a steady pull "
    "or during a yank. **Effort** is the servo's drive as a share of stall: its current, so its heat.",
    "",
    "| Design | Closes in | All the way? | 30 mm bar: holds (worst pull) | Servo effort to hold 15 N (worst pull) | "
    "Bar 20 / 30 / 45 mm (worst pull) | 30 mm, bare plastic (friction 0.4) | Fingertip pinch | "
    "Survives a 50 ms yank of | Cord tension then |",
    "|---|---|---|---|---|---|---|---|---|---|",
  ]
  for r in results:
    d = r["design"]
    worst = lambda size: min(v["holds_N"] for v in r["pulls"][size].values())  # noqa: E731
    capped = lambda size: all(v["held_to_cap"] for v in r["pulls"][size].values())  # noqa: E731
    eff = list(r["effort_15N"].values())
    eff_s = "can't" if any(e is None for e in eff) else f"{100 * max(eff):.0f}% of stall"
    y = r["yank"]
    lines.append(
      f"| **{d['title']}** ({r['spool']}) | {r['close']['close_s']:.2f} s | "
      f"{'yes' if r['close']['closes_fully'] else 'no'} | {_n(worst('30'), capped('30'))} N | {eff_s} | "
      f"{' / '.join(_n(worst(s), capped(s)) for s in ('20', '30', '45'))} N | "
      f"{min(v['holds_N'] for v in r['bare_pulls_30'].values()):.0f} N | {r['pinch']['tip_N']:.0f} N at the tip, "
      f"{r['pinch']['middle_N']:.0f} N elsewhere | {_n(y['survives_N'], y['capped'])} N | {y['peak_cord_N']} N |")
  lines += ["", "## The 30 mm bar, pull by pull", "",
            "| Design | " + " | ".join(f"{k}: holds" for k in dirs) + " | " +
            " | ".join(f"{k}: effort for 15 N" for k in dirs) + " | touching |",
            "|---|" + "---|" * (2 * len(dirs) + 1)]
  for r in results:
    p = r["pulls"]["30"]
    eff = r["effort_15N"]
    lines.append(f"| {r['design']['title']} | " +
                 " | ".join(f"{_n(p[k]['holds_N'], p[k]['held_to_cap'])} N" for k in dirs) + " | " +
                 " | ".join("can't" if eff[k] is None else f"{100 * eff[k]:.0f}%" for k in dirs) + " | " +
                 ", ".join(p[dirs[0]]["touching"]) + " |")
  lines += ["", "## The designs", ""]
  for r in results:
    d = r["design"]
    lines.append(f"- **{d['title']}** ({d['origin']}): {d['notes']}")
  lines += ["", "Picture: `finger_compare.png` (side view: cord red, opening cord blue, contacts black).", ""]
  (OUT / "finger_compare.md").write_text("\n".join(lines))


if __name__ == "__main__":
  sys.exit(main())
