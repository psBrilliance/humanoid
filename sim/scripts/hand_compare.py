"""Compare whole-hand designs in simulation: four fingers and a thumb on servos in the forearm, holding a leash handle
(docs/HAND_OPTIONS.md; the model: humanoid/hand/hand.py). Plain MuJoCo on the CPU, every test in parallel; a few
minutes on 16 cores.

  ./sim/run python scripts/hand_compare.py [--only KEY ...] [--no-video]
      -> data/hand/hand_compare.{md,json}, hand_<key>.png (the grips); videos/hand_spiral[_bus].mp4 (grab and
         pull, slow motion)
  ./sim/run python scripts/hand_compare.py --mu 0.25   # the same with friction in the cord channels
      -> data/hand/hand_compare_mu025.{md,json}, videos/hand_spiral_bus_mu025.mp4; and hand_friction.md, every friction
         run side by side

Tests, per design:
  close   the empty hand closing (thumb round, fingers all the way): time, all the way?
  pull    the handle (20 / 30 / 40 mm) gripped at full strength and pulled four ways until it gives way (moves a quarter
          of its diameter); power grip (fingers and thumb) and hook grip (fingers only, as the robot could use first);
          and with bare plastic fingers (friction 0.4 instead of rubbery pads, 0.7)
  effort  the least torque limit (share of stall, so of stall current: the heat) at which the grip still holds a
          steady pull in its weakest direction for 0.5 s: 20 N (a dog walking along) and 70 N (about where the
          robot's own feet start to slide, so a hand that holds more only drags the robot)
  hold    the other way to hold: squeeze, then just hold position (the servos draw nothing until pushed back): does it
          still hold 20 / 70 N, and what current then
  yank    the biggest 0.1 s jolt (weakest direction) the grip survives, and the cord tension it puts on the cords
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from multiprocessing import get_context
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from finger_compare import DESIGNS as FINGER_DESIGNS  # noqa: E402
from humanoid.hand.finger import MG996R, MM  # noqa: E402
from humanoid.hand.hand import (  # noqa: E402
  FINGERS, GRIPS, PULLS, STS3215, Handle, HandDesign, hand_mass, hold_effort, hold_position_current, test_close,
  test_pull, yank_limit)

OUT = Path(__file__).resolve().parents[1] / "data" / "hand"
VIDEOS = Path(__file__).resolve().parents[1] / "videos"  # not in git, like every rendered video
SIZES = (20 * MM, 30 * MM, 40 * MM)
MAIN = 30 * MM
# Every test starts from each of these handle placements and the worst result counts: where a handle settles in the
# grip decides a lot, and a hand that only holds when the handle lands just so isn't one to build.
# --seat MM: every start that much further toward the wrist, the handle seated against the heel pad before the hand
# closes (an environment variable, so the spawned workers see it too).
SEAT = float(os.environ.get("HAND_SEAT_MM", "0")) * MM
PLACES = tuple((x - SEAT, y, z) for x, y, z in ((0.0, 0.0, 0.0), (3 * MM, 0.0, 0.0), (-3 * MM, -8 * MM, 0.0)))
LOADS = (20.0, 70.0)  # N: a dog walking along; about where the robot's own feet slide
LOAD = LOADS[-1]
PULL_CAP = 600.0  # N: pulls stop here (the strongest grips held past the old 400)
F = {d.key: d for d in FINGER_DESIGNS}

DESIGNS = [
  HandDesign("cord", "One cord per finger, round 10 mm spools", "proven: Aero Hand Open, InMoov, prosthetic hands",
             F["cord_r10"], notes="The usual tendon hand: a servo per finger winding one cord; springs open it."),
  HandDesign("linkage", "Linkage fingers", "proven: Inspire RH56 (a screw actuator per finger there)",
             F["linkage_r5"], notes="Each finger curls on one fixed path, pulled at the knuckle: stiff and precise, "
                                    "but it can't change shape to fit what it holds."),
  HandDesign("spiral", "Ours: spiral spools (15 -> 5 mm)", "ours", F["spiral"],
             notes="One cord per finger off a spiral spool: big radius while the finger swings shut (fast), small once "
                   "it grips (strong)."),
  HandDesign("spiral_bus", "Ours on STS3215 bus servos", "ours, with the servo the SO-100 arm uses", F["spiral"],
             finger_servo=STS3215, thumb_servo=STS3215,
             notes="The same hand on bus servos: 77% more torque than an MG996R, and a torque limit, so the grip "
                   "strength can be set (and read back) instead of every servo stalling at full current."),
  HandDesign("one_servo", "Ours, one bus servo for all four fingers (whiffletree)",
             "proven idea: Yale OpenHand Model T, many prosthetic hands", F["spiral"], finger_servo=STS3215,
             whiffletree=True, thumb_servo=STS3215,
             notes="One servo pulls all four fingers through floating pulleys: each gets a quarter of the cord "
                   "tension, and a finger that meets the handle early stops while the rest keep closing. Three "
                   "servos in the forearm instead of six."),
]


# --- the work, one task per test (module level so the worker processes can run them) ------------------------------

def _close(hd):
  return {**test_close(hd), **hand_mass(hd)}


def _pull(hd, d, direction, grip, friction, place):
  return test_pull(hd, Handle(d=d, friction=friction, offset=PLACES[place]), direction, grip, upto=PULL_CAP)


def _effort(hd, direction, grip, load, place):
  return hold_effort(hd, Handle(d=MAIN, offset=PLACES[place]), direction, load, grip)


def _hold(hd, direction, load, place):
  return hold_position_current(hd, Handle(d=MAIN, offset=PLACES[place]), direction, load)


def _yank(hd, direction, place):
  return yank_limit(hd, Handle(d=MAIN, offset=PLACES[place]), direction)


def _worst_pull(rs: list[dict]) -> dict:
  """The worst of one pull test over the placements (the usual placement's contact forces)."""
  w = min(rs, key=lambda r: r["holds_N"])
  return {**w, "touching": rs[0]["touching"], "held_to_cap": all(r["held_to_cap"] for r in rs),
          "by_place": [r["holds_N"] for r in rs]}


def _worst_effort(rs: dict) -> dict:
  """The worst effort over every pull direction and placement ({(direction, place): effort}): the torque limit the
  grip needs for the leash pulling any way, from wherever the handle settled, and which way set it."""
  if any(v is None for v in rs.values()):
    return {"effort": None, "direction": next(k[0] for k, v in rs.items() if v is None)}
  k = max(rs, key=rs.get)
  return {"effort": rs[k], "direction": k[0]}


def _worst_hold(rs: list[dict]) -> dict:
  if not all(r["holds"] for r in rs):
    return {"holds": False, "amps": None, "moved_mm": None}
  return {"holds": True, "amps": max(r["amps"] for r in rs), "moved_mm": max(r["moved_mm"] for r in rs)}


def _worst_yank(rs: list[dict]) -> dict:
  return {**min(rs, key=lambda r: r["survives_N"]), "by_place": [r["survives_N"] for r in rs]}


def _run(pool, jobs: dict) -> dict:
  futs = {k: pool.submit(fn, *args) for k, (fn, args) in jobs.items()}
  return {k: f.result() for k, f in futs.items()}


def _worst(pulls: dict) -> tuple[str, float]:
  k = min(pulls, key=lambda d: pulls[d]["holds_N"])
  return k, pulls[k]["holds_N"]


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("--only", nargs="*", help="design keys to run")
  ap.add_argument("--no-video", action="store_true")
  ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count())
  ap.add_argument("--mu", type=float, default=0.0, help="friction in the cord channels (0.1: PTFE tube, 0.25: bare "
                                                         "printed channels)")
  ap.add_argument("--seat", type=float, default=0.0, help="mm: start the handle this much further toward the wrist "
                                                           "(12: seated against the heel pad before the hand closes)")
  args = ap.parse_args()
  if args.seat != float(os.environ.get("HAND_SEAT_MM", "0")):  # re-run with it set, so the module and workers agree
    os.environ["HAND_SEAT_MM"] = f"{args.seat:g}"
    os.execv(sys.executable, [sys.executable] + sys.argv)
  designs = [replace(d, channel_mu=args.mu) for d in DESIGNS if not args.only or d.key in args.only]
  stem = "hand_compare" if args.mu == 0 else f"hand_compare_mu{round(args.mu * 100):03d}"
  suffix = "" if args.mu == 0 else f"_mu{round(args.mu * 100):03d}"
  if args.seat:
    stem += f"_seat{args.seat:g}"
    suffix += f"_seat{args.seat:g}"
  OUT.mkdir(parents=True, exist_ok=True)
  t0 = time.time()

  with ProcessPoolExecutor(args.jobs, mp_context=get_context("spawn")) as pool:
    jobs = {}
    for hd in designs:
      jobs[(hd.key, "close")] = (_close, (hd,))
      for pl in range(len(PLACES)):
        for d in SIZES:
          for k in PULLS:
            jobs[(hd.key, "pull", "power", round(d / MM), k, pl)] = (_pull, (hd, d, k, "power", 0.7, pl))
        for k in PULLS:
          jobs[(hd.key, "pull", "hook", 30, k, pl)] = (_pull, (hd, MAIN, k, "hook", 0.7, pl))
          jobs[(hd.key, "pull", "bare", 30, k, pl)] = (_pull, (hd, MAIN, k, "power", 0.4, pl))
    print(f"stage 1: {len(jobs)} tests on {args.jobs} cores", flush=True)
    r1 = _run(pool, jobs)
    print(f"  done in {time.time() - t0:.0f} s", flush=True)

    res = {hd.key: {"close": r1[(hd.key, "close")], "pulls": {}} for hd in designs}
    for key in r1:
      if key[1] == "pull" and key[5] == 0:
        name, _, grip, size, direction, _ = key
        res[name]["pulls"].setdefault(f"{grip}_{size}", {})[direction] = _worst_pull(
          [r1[(name, "pull", grip, size, direction, pl)] for pl in range(len(PLACES))])

    jobs = {}
    for hd in designs:
      p = res[hd.key]["pulls"]
      wp, _ = _worst(p["power_30"])
      wh, _ = _worst(p["hook_30"])
      for pl in range(len(PLACES)):
        for load in LOADS:
          for g in GRIPS:  # every way: at a low torque limit the weakest way isn't the one at full strength
            for k in PULLS:
              jobs[(hd.key, "effort", g, load, k, pl)] = (_effort, (hd, k, g, load, pl))
          jobs[(hd.key, "hold", load, pl)] = (_hold, (hd, wp, load, pl))
        jobs[(hd.key, "yank", pl)] = (_yank, (hd, wp, pl))
      res[hd.key]["weakest"] = {"power": wp, "hook": wh}
    print(f"stage 2: {len(jobs)} searches (effort and holding current, yank limit)", flush=True)
    r2 = _run(pool, jobs)
    print(f"  done in {time.time() - t0:.0f} s", flush=True)
    for hd in designs:
      P = range(len(PLACES))
      eff = {(g, load): _worst_effort({(k, pl): r2[(hd.key, "effort", g, load, k, pl)] for k in PULLS for pl in P})
             for g in GRIPS for load in LOADS}
      res[hd.key]["effort"] = {g: eff[(g, LOAD)]["effort"] for g in GRIPS}
      res[hd.key]["effort_by_load"] = {f"{g}_{load:.0f}": eff[(g, load)]["effort"] for g in GRIPS for load in LOADS}
      res[hd.key]["effort_set_by"] = {f"{g}_{load:.0f}": eff[(g, load)]["direction"] for g in GRIPS for load in LOADS}
      res[hd.key]["hold_position"] = {f"{load:.0f}": _worst_hold([r2[(hd.key, "hold", load, pl)] for pl in P])
                                      for load in LOADS}
      res[hd.key]["yank"] = _worst_yank([r2[(hd.key, "yank", pl)] for pl in P])

  if args.mu == 0 and not args.seat:  # the grips look the same with friction
    for hd in designs:
      pictures(hd)
  if not args.no_video:
    for hd in designs:
      if hd.key in (("spiral", "spiral_bus") if args.mu == 0 and not args.seat else ("spiral_bus",)):
        video(hd, suffix=suffix)

  old = {}
  jpath = OUT / f"{stem}.json"
  if args.only and jpath.exists():  # keep the designs this run skipped
    old = {r["key"]: r for r in json.loads(jpath.read_text())["results"]}
  for hd in designs:
    old[hd.key] = {"key": hd.key, "design": _design_dict(hd), **res[hd.key]}
  ordered = [old[d.key] for d in DESIGNS if d.key in old]
  jpath.write_text(json.dumps({"loads_N": LOADS, "channel_mu": args.mu, "seat_mm": args.seat, "results": ordered},
                              indent=1, default=str))
  write_report(ordered, stem, args.mu, args.seat)
  write_friction_summary()
  print(f"wrote {OUT}/{stem}.md, .json in {time.time() - t0:.0f} s")
  return 0


def _design_dict(hd: HandDesign) -> dict:
  d = asdict(hd)
  d["servo_list"] = [n for n, _ in hd.servos]
  return d


# --- pictures -------------------------------------------------------------------------------------------------------

VIEWS = (("from the thumb side", -90, -5), ("from the little-finger side", 90, -5), ("from below", 160, 55),
         ("from the front", 180, -12))


def _renderer(m, w=640, h=480):
  os.environ.setdefault("MUJOCO_GL", "glfw")
  import mujoco
  return mujoco, mujoco.Renderer(m, h, w)


def _shot(mujoco, r, d, az, el, dist=0.26, look=(-0.02, 0.01, -0.035)):
  cam = mujoco.MjvCamera()
  cam.lookat[:] = look
  cam.distance, cam.azimuth, cam.elevation = dist, az, el
  r.update_scene(d, cam)
  return r.render()


def pictures(hd: HandDesign) -> None:
  """hand_<key>.png: the power grip on the 30 mm handle from four sides, and the hook grip."""
  import imageio.v3 as iio
  import numpy as np

  from humanoid.hand.hand import grasp
  rows = []
  for grip in GRIPS:
    sim = grasp(hd, Handle(d=MAIN), grip)
    mujoco, r = _renderer(sim.m)
    views = VIEWS if grip == "power" else VIEWS[:2]
    ims = [_label(_shot(mujoco, r, sim.d, az, el), f"{grip} grip, {name}") for name, az, el in views]
    r.close()
    rows.extend(ims)
  grid = [np.concatenate(rows[i:i + 3], 1) for i in range(0, 6, 3)]
  iio.imwrite(OUT / f"hand_{hd.key}.png", np.concatenate(grid, 0)[::2, ::2])


def _label(img, text):
  from PIL import Image, ImageDraw, ImageFont
  im = Image.fromarray(img)
  ImageDraw.Draw(im).text((12, 10), text, fill=(255, 255, 255), font=ImageFont.load_default(size=26))
  import numpy as np
  return np.asarray(im)


def video(hd: HandDesign, slow: float = 4.0, fps: int = 30, suffix: str = "") -> None:
  """hand_<key>.mp4: the hand takes the handle and the leash pulls (away from the palm, rising) until it gives way;
  slowed `slow` times."""
  import imageio.v3 as iio
  import numpy as np

  from humanoid.hand.hand import HandSim, close
  sim = HandSim(hd, Handle(d=MAIN, offset=PLACES[0]))
  mujoco, r = _renderer(sim.m)
  frames = []
  every = max(1, int(round(1 / (fps * slow) / sim.m.opt.timestep)))
  k = [0]

  def grab(s, caption):
    k[0] += 1
    if k[0] % every == 0:
      a = _shot(mujoco, r, s.d, -90, -5)
      b = _shot(mujoco, r, s.d, 160, 55)
      frames.append(_label(np.concatenate([a, b], 1), f"t {s.t:.2f} s   {caption}")[::2, ::2])

  step = sim.step

  def stepping(caption):
    def f():
      step()
      grab(sim, caption)
    return f

  sim.hold = True
  sim.step = stepping("closing (handle held by a fixture)")
  close(sim, "power")
  sim.hold = False
  sim.step = stepping("fixture gone: the hand holds it")
  sim.run(0.3)
  sim.h_ref = sim.handle_pos()
  u = np.array(PULLS["away from the palm"])
  dt = sim.m.opt.timestep
  for i in range(int(round(PULL_CAP / 200.0 / dt))):
    f = 200.0 * i * dt
    sim.force = f * u
    sim.step = stepping(f"leash pulling away from the palm: {f:.0f} N")
    sim.step()
    if sim.handle_offset() > 0.03:
      break
  sim.force = np.zeros(3)
  r.close()
  VIDEOS.mkdir(exist_ok=True)
  iio.imwrite(VIDEOS / f"hand_{hd.key}{suffix}.mp4", np.stack(frames), fps=fps, codec="libx264", quality=7)


# --- the report -----------------------------------------------------------------------------------------------------

def _n(v: dict) -> str:
  return f">{v['holds_N']:.0f}" if v["held_to_cap"] else f"{v['holds_N']:.0f}"


def _spread(results: list[dict]) -> tuple[float, float]:
  """The pull test whose result changed most with where the handle started: (lowest, highest) N."""
  runs = [v["by_place"] for r in results for g in r["pulls"].values() for v in g.values()]
  b = min(runs, key=lambda b: min(b) / max(b))
  return min(b), max(b)


def _pct(e: float | None) -> str:
  return "can't" if e is None else f"{100 * e:.0f}%"


def write_report(results: list[dict], stem: str = "hand_compare", mu: float = 0.0, seat: float = 0.0) -> None:
  dirs = list(PULLS)
  lo, hi = _spread(results)
  cmd = "hand_compare.py" + ("" if mu == 0 else f" --mu {mu:g}") + ("" if not seat else f" --seat {seat:g}")
  fric = ("Cords run in their channels **without friction**: an upper bound on the squeeze (`hand_friction.md` has the "
          "runs with friction)." if mu == 0 else
          f"**Friction in the cord channels: mu = {mu:g}** (capstan friction round the routing from the forearm, 90 "
          "deg, and round every joint: less squeeze, more resistance to being pried open). `hand_friction.md` has "
          "every friction setting side by side.")
  if seat:
    fric += (f" **The handle starts {seat:g} mm further toward the wrist**, seated against the heel pad before the "
             "hand closes (from the usual start it slides back there once the hand lets go of the fixture, away from "
             "where the fingers closed, and most of the squeeze is lost).")
  L = [
    "# Whole-hand designs compared in simulation" + ("" if mu == 0 else f", cord friction {mu:g}")
    + ("" if not seat else ", handle seated in the palm"),
    "",
    f"Generated by `./sim/run python scripts/{cmd}` (never edit by hand). Plain MuJoCo: a human-size right "
    "hand (four fingers, an opposable thumb, a palm with a heel pad), every digit pulled by a cord from a servo in the "
    "forearm, holding a leash handle that is free to move once the hand has it. The hand itself is held still (the "
    "arm's job). Why and what for: `docs/HAND_OPTIONS.md`; the model: `src/humanoid/hand/hand.py`; one finger on its "
    "own: `finger_compare.md`.",
    "",
    fric,
    "",
    "**Every number is the worst of three runs**, the handle starting in its usual place, 3 mm nearer the fingertips, "
    f"and 3 mm nearer the wrist and 8 mm toward the little finger: where a handle settles decides a lot (one pull "
    f"held {lo:.0f} N from one start and {hi:.0f} N from another), and a hand that only holds when the handle lands "
    f"just so isn't one to build. `{stem}.json` has each run (`by_place`). Pulls stop at {PULL_CAP:.0f} N (shown as >).",
    "",
    f"**Holds**: the pull at which the handle gives way (moves a quarter of its diameter: 7.5 mm for the 30 mm handle), "
    f"the hand squeezing at full strength. **Effort**: the least torque limit (share of stall torque, so of stall "
    f"current) at which it still holds **{LOAD:.0f} N** pulled any of the four ways (a 0.5 s steady pull; found by "
    "stepping down from full strength, 2.5% steps below half, to the first setting that lets go), about where the "
    "robot's own feet start to slide, so more grip than that only drags the robot. **Current** is that share of every squeezing servo's stall current: what the "
    "hand draws (and heats) holding the leash that hard. A PWM servo (MG996R) has no torque limit: blocked by the "
    "handle it pushes at full stall current until it's told to stop.",
    "",
    "| Design | Servos | Hand + servos | Closes in | Holds, 30 mm handle (weakest way) | Hook grip, no thumb | "
    f"Effort to hold {LOAD:.0f} N | Current then | Survives a 0.1 s yank of | Cord tension then | "
    "Handle 20 / 30 / 40 mm | Bare plastic |",
    "|---|---|---|---|---|---|---|---|---|---|---|---|",
  ]
  for r in results:
    d, c, p = r["design"], r["close"], r["pulls"]
    servo = d["finger_servo"]["name"].split(" at ")[0]
    n_servos = len(d["servo_list"])
    wp, wh = r["weakest"]["power"], r["weakest"]["hook"]
    ep = r["effort"]["power"]
    squeezing = n_servos - 1  # all but the thumb's swing
    cur = (f"{ep * squeezing * d['finger_servo']['stall_current']:.1f} A" if ep is not None else "-")
    eff = "can't" if ep is None else f"{100 * ep:.0f}%"
    eh = r["effort"]["hook"]
    y = r["yank"]
    sizes = " / ".join(_n(p[f"power_{s}"][_worst(p[f"power_{s}"])[0]]) for s in (20, 30, 40))
    L.append(
      f"| **{d['title']}** | {n_servos} x {servo} | {c['hand_kg'] * 1000:.0f} + {c['servos_kg'] * 1000:.0f} g | "
      f"{c['close_s']:.2f} s{'' if c['closes_fully'] else ' (not all the way)'} | {_n(p['power_30'][wp])} N "
      f"({wp}) | {_n(p['hook_30'][wh])} N ({wh}; effort {'-' if eh is None else f'{100 * eh:.0f}%'}) | {eff} | "
      f"{cur} | {'>' if y['capped'] else ''}{y['survives_N']} N | {y['peak_cord_N']} N | {sizes} N | "
      f"{_n(p['bare_30'][_worst(p['bare_30'])[0]])} N |")
  L += ["", "## Holding a leash for a whole walk: what it costs", "",
        "Two ways to hold. **Squeeze**: every servo keeps closing under a torque limit set just high enough (needs a "
        "torque limit: bus servos). **Snug, then hold position**: close with a light torque limit (15% of stall), then "
        "tell every servo to stay where it is; it draws only what the leash pushes back on it. Currents for the servos that curl "
        "(the thumb's swing servo left out), 30 mm handle, the grip's weakest direction.", "",
        "| Design | " + " | ".join(f"Squeeze to hold {x:.0f} N" for x in LOADS) + " | " +
        " | ".join(f"Snug + hold position, {x:.0f} N pull" for x in LOADS) + " |",
        "|---|" + "---|" * (2 * len(LOADS))]
  for r in results:
    d = r["design"]
    n_sq = len(d["servo_list"]) - 1
    amps = d["finger_servo"]["stall_current"]
    cells = []
    for x in LOADS:
      e = r["effort_by_load"][f"power_{x:.0f}"]
      cells.append("can't" if e is None else f"{100 * e:.0f}%: {e * n_sq * amps:.1f} A")
    for x in LOADS:
      h = r["hold_position"][f"{x:.0f}"]
      cells.append("lets go" if not h["holds"] else f"{h['amps']:.1f} A (gives {h['moved_mm']} mm)")
    L.append(f"| {d['title']} | " + " | ".join(cells) + " |")
  L += ["", "## The 30 mm handle, pull by pull (full strength)", "",
        "| Design | Grip | " + " | ".join(dirs) + " |", "|---|---|" + "---|" * len(dirs)]
  for r in results:
    for g in ("power_30", "hook_30", "bare_30"):
      name = {"power_30": "fingers + thumb", "hook_30": "hook (no thumb)", "bare_30": "fingers + thumb, bare plastic"}[g]
      L.append(f"| {r['design']['title']} | {name} | " + " | ".join(f"{_n(r['pulls'][g][k])} N" for k in dirs) + " |")
  L += ["", "## Where the squeeze goes (30 mm handle, fingers + thumb, gripping, before any pull)", "",
        "| Design | " + " | ".join([*FINGERS, "thumb", "palm"]) + " |", "|---|" + "---|" * (len(FINGERS) + 2)]
  for r in results:
    t = r["pulls"]["power_30"][dirs[0]]["touching"]
    L.append(f"| {r['design']['title']} | " + " | ".join(f"{t.get(k, 0):.0f} N" for k in [*FINGERS, "thumb", "palm"])
             + " |")
  L += ["", "## The designs", ""]
  for r in results:
    d = r["design"]
    L.append(f"- **{d['title']}** ({d['origin']}): {d['notes']} Pictures: `hand_{r['key']}.png`.")
  L += ["", "## What the model leaves out", "",
        "- Friction in the cord channels (a real tendon hand loses a good share of the servo's pull to it, more with "
        "every bend: these grips are upper bounds, alike for every cord design).",
        "- Cord stretch (Dyneema barely stretches; nylon does), servo gear backlash, and the servo's inertia (estimated).",
        "- A soft handle or a strap (the handle is rigid), soft finger pads (contacts are hard, with friction).",
        "- The arm: the hand is held still. On the robot, a yank also swings the arm and pulls the robot.",
        ""]
  (OUT / f"{stem}.md").write_text("\n".join(L))


def write_friction_summary() -> None:
  """hand_friction.md: the main numbers of every run, frictionless and with each channel friction, side by side."""
  runs = []
  for path in sorted(OUT.glob("hand_compare*.json")):
    data = json.loads(path.read_text())
    runs.append(((data.get("seat_mm", 0.0), data.get("channel_mu", 0.0)), {r["key"]: r for r in data["results"]}))
  runs.sort(key=lambda x: x[0])
  if len(runs) < 2:
    return
  L = ["# Friction in the cord channels: how much grip survives", "",
       "Generated by `./sim/run python scripts/hand_compare.py [--mu X]` (never edit by hand): the same tests as "
       "`hand_compare.md`, with friction between each cord and its channels (mu 0.1: Dyneema in PTFE tube; 0.25: "
       "Dyneema in bare printed channels). Friction takes some of the servo's pull before it reaches the finger (less "
       "squeeze) but also resists the finger being pried open. Worst of three handle placements, 30 mm handle. Rows "
       "marked *handle seated* start the handle against the heel pad (`--seat`): where it settles anyway once the "
       "hand lets go of the fixture, so the fingers close round it there.", "",
       "| Design | Cord friction | Squeeze (sum of contact forces) | Holds, weakest way | Along the handle | "
       f"Torque limit to hold 20 N | to hold {LOAD:.0f} N | Survives a 0.1 s yank of |",
       "|---|---|---|---|---|---|---|---|"]
  keys = [d.key for d in DESIGNS]
  for key in keys:
    for (seat, mu), res in runs:
      r = res.get(key)
      if r is None:
        continue
      p = r["pulls"]["power_30"]
      w = _worst(p)[0]
      squeeze = sum(p[list(PULLS)[0]]["touching"].values())
      e20, e70 = r["effort_by_load"]["power_20"], r["effort_by_load"][f"power_{LOAD:.0f}"]
      y = r["yank"]
      by = r.get("effort_set_by", {}).get(f"power_{LOAD:.0f}")
      L.append(f"| {r['design']['title']} | {mu:g}{f', handle seated ({seat:g} mm back)' if seat else ''} | {squeeze:.0f} N | {_n(p[w])} N ({w}) | "
               f"{_n(p['along the handle'])} N | {_pct(e20)} | {_pct(e70)}{f' ({by})' if by else ''} | "
               f"{'>' if y['capped'] else ''}{y['survives_N']} N |")
  (OUT / "hand_friction.md").write_text("\n".join(L) + "\n")


if __name__ == "__main__":
  sys.exit(main())
