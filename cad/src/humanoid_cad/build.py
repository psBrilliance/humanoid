"""Build printable parts: geometry -> checks -> STL/STEP -> preview PNG -> parts lists.

Usage (from the repo root):
  ./cad/run build all            everything, in order (about 40 min)
  ./cad/run build hip leg        one or more targets
  (-j N: N parts at a time, default every core; -j 1 = one at a time)
  ./cad/run build --list         what each target makes
  (--no-preview skips the PNGs and keeps the old ones)

Files land in <repo>/prints/ (gitignored) by body part: prints/hip/left, prints/hip/right, prints/leg/left, ...
(folders.py decides where each file goes). Every part gets an STL + STEP (as it sits on the bed) and a preview PNG,
and every folder a README.md: what to print there, material, mass, how to print each part.
prints/checks/<target>.md is a target's check report; <target>.json the same for Robot Lab and for clearing out
files a target no longer makes. Exits non-zero if any check fails.
"""

from __future__ import annotations

import argparse
import functools
import json
import os
import shutil
import sys
import time
from pathlib import Path

import cadquery as cq

from humanoid_cad import checks, features, folders, measured, preview, rs01
from humanoid_cad.bench import coupons, jetson_case, motor_module
from humanoid_cad.hand import finger
from humanoid_cad.head import face
from humanoid_cad.leg import ankle, assembly_d, concept, diagrams, dock, fan_shroud, hip, knee_test, leash_sensor, pelvis, printed_bolt, right, shin_pr, thigh
from humanoid_cad.paths import CAD, PRINTS
from humanoid_cad.rover import chassis
from humanoid_cad.tolerances import DENSITY

CHECKS = PRINTS / "checks"


def _leg():  # leg D (thigh + push-rod shin, ankle, foot) and its right-hand twin
  left = thigh.build() + ankle.build()
  return left + right.mirror(left)


def _hip():  # leg D's hip (yaw + offset roll + pitch), its right-hand twin, the bench stand + 6808 coupons
  left = hip.build()
  return left + right.mirror(left)


# target -> (parts, what it makes). Order = the order of `all`.
TARGETS = {
  "test-pieces": (coupons.build, "fit coupons C1-C5 -> test-pieces/"),
  "motor-module": (motor_module.build, "one motor on the bench: seat, arm, anchor, stops, tile, strips -> test-rigs/motor-module/"),
  "electronics": (lambda: jetson_case.build() + [fan_shroud.fan_shroud()], "Jetson case X1/X2, fan shroud F1 -> electronics/"),
  "knee-test": (lambda: knee_test.build() + printed_bolt.parts(), "the first knee L4a-L4f -> test-rigs/knee-test/"),
  "leg": (_leg, "thigh T1-T4D, shin D1-D3, ankle + foot D4-D19, left and right -> leg/left, leg/right "
                "(+ T4 -> test-rigs/leg-rig, D12-D14 / D17-D20 -> test-pieces)"),
  "hip": (_hip, "hip H1-H7 + H11, left and right -> hip/left, hip/right (+ H8-H10, H12 -> test-rigs/hip-stand, "
                "C6a/C6b -> test-pieces)"),
  "pelvis": (pelvis.build, "the pelvis: halves P1 / P1R, 6808 blocks with the yaw stops P2 / P2R, deck P3 -> pelvis/"),
  "leash-sensor": (leash_sensor.build, "SHELVED (not to print): the leash sensor on the pelvis's side: brackets P4, yaw "
                                       "carrier P5, arm root P6, nut plate P7, encoder cap P8, spacers P9 -> pelvis/leash-sensor/"),
  "dock": (dock.build, "the dock (parks the robot powered off; hangs it to walk in the air): its pins' bracket P10 -> "
                       "pelvis/; cradle B1, keeper pins B2, arm B3, wall plate B4, pin sleeves B7 -> dock/; the free "
                       "stand's gussets B5 and corner brackets B6 -> dock/free-stand/"),
  "face": (face.build, "the face, a visor with LED eyes: front N1, visor N2, panel retainer N3, back cap N4 -> "
                       "head/; the eyes' firmware is face/ (code.py, eyes.py)"),
  "finger": (finger.build, "the first finger: phalanges G1-G3 (halves), pads G4, tip dam G5 -> hand/index-finger/; its "
                           "bench stand: palm block G6, spool G7, base G8, thumb G9, bar G10 -> test-rigs/finger-stand/"),
  "rover": (chassis.build, "the wheeled rover's chassis: V1 drive deck, V2 compute deck, V3 lidar mast, V4 camera bracket -> rover/"),
}


# Designed and checked, but not to print: `all` leaves them out (name one to build it anyway).
SHELVED = ("leash-sensor",)  # the builder 2026-12-25: "No leash sensor if it doesn't add anything" (it added nothing in the sim)


def fingerprint() -> str:
  """Hash of every CAD source file + the measurement values: stamped into each
  report so a file on disk can be traced to the code that made it."""
  import hashlib

  h = hashlib.sha256()
  src = Path(__file__).resolve().parent
  for p in sorted(src.rglob("*.py")):
    h.update(p.relative_to(src).as_posix().encode())
    h.update(p.read_bytes())
  h.update(repr(sorted((k, v.nominal, v.measured) for k, v in measured.VALUES.items())).encode())
  return h.hexdigest()[:12]


P = functools.partial  # tasks are module-level functions (+ arguments), so a fresh worker process can be sent them


def _motor_module_report():
  problems, swing = motor_module.assembly_problems()
  return problems, [f"arm swing {d}: first contact at {v[0]} deg with {v[1]}" if v else f"arm swing {d}: no contact"
                    for d, v in swing.items()]


def _knee_report():
  return knee_test.assembly_report()[:2]


def _shin_report():
  p, l = shin_pr.report()
  return [f"shin D: {x}" for x in p], ["leg D shin (pieces vs the calf at the ankle's corners; knee swept to its stops):"] + l


def _ankle_report():
  p, l = ankle.report()
  return [f"ankle: {x}" for x in p], ["leg D ankle + foot:"] + l


def _hip_overview(staging: Path):
  from humanoid_cad.leg import overview  # outlines of the hip + the whole leg with the hip (2026-12-09)

  overview.render_all(staging)


def _assembly(target: str, staging: Path, pictures: bool) -> tuple[str, list, list]:
  """A target's whole-assembly checks and its pictures (into staging), as independent tasks so the build can run them
  side by side. Returns (heading, reports, renders): each report returns (problems, lines), already labelled, and
  build_target joins them in order; each render writes its picture(s)."""
  if target == "motor-module":
    return "Motor-module assembly (parts placed on the tile, arm swept through its range)", [_motor_module_report], []
  if target == "knee-test":
    renders = [P(knee_test.render_assembly, staging / "L4_knee_assembly.png"), P(diagrams.render_all, staging)]
    return ("Knee assembly (static fit, knee swept between the stops, stops hit first)",
            [_knee_report], renders if pictures else [])
  if target == "leg":
    renders = [P(thigh.render, staging / "L2_rig_3_joints.png"),
               P(thigh.render_rig2_assembly, staging / "L2_rig_2_joints_assembly.png"),
               P(ankle.render, staging / "L2_ankle_foot.png"),
               P(concept.render, staging / "L2_leg_D_whole.png"),
               P(assembly_d.render_all, staging)]
    return ("Thigh + leg D assembly (pieces fit; rig hip and knee swept between their stops; leg D's knee "
            "to its stops; the ankle over pitch -35..+20 x roll -15..+15 with every part, the stops hit first)",
            [thigh.report, _shin_report, _ankle_report], renders if pictures else [])
  if target == "hip":
    return ("Hip assembly (no overlaps at neutral, XT30s free; thigh swept in pitch, the roll link (+ thigh "
            "at pitch -80 / 0 / +40) in roll, everything below the yaw in yaw, each between its stops with "
            "the stops hit first)", [hip.report], [P(hip.render, staging), P(_hip_overview, staging)] if pictures else [])
  if target == "pelvis":
    return ("Pelvis assembly (both hips turning -30..+42 under it: every piece clear, the yaw stops met "
            "by H5's tab only; the pieces, the seam and the deck clear of each other and the yaw motor)", [pelvis.report], [])
  if target == "leash-sensor":
    return ("Leash sensor assembly (on the pelvis: the pieces fit; the swivel turns between its stops, the stops hit "
            "first; clear of the hip turning in yaw and roll)", [leash_sensor.report],
            [P(leash_sensor.render, staging / "P4_leash_sensor_views.png")] if pictures else [])
  if target == "dock":
    return ("Dock assembly (docking: the windows, the drop, the knees; the legs clear of the wall, the free stand, the arm "
            "and the cradle hanging and docked; the loads, the free stand's tipping and sag)", [dock.report],
            [P(dock.render, staging / "B_dock_views.png"), P(dock.render_free_stand, staging / "B_dock_free_stand.png")]
            if pictures else [])
  if target == "face":
    return ("Face assembly (the window shows the pixels the firmware draws in; the visor, panel, MatrixPortal and nut "
            "fit with no overlaps; the screws' and the tripod's thread)", [face.report],
            [P(face.render, staging / "N_face_views.png"), P(face.render_moods, staging / "N_face_moods.png"),
             P(face.render_gif, staging / "N_face_eyes.gif")] if pictures else [])
  if target == "finger":
    return ("Finger assembly (each joint from straight to the sim's bend with the stops hit first; the cord and the "
            "elastics clear at every pose; the open finger clear of the stand; the spool's arm the sim's)",
            [finger.report], [P(finger.render, staging / "G_finger_views.png")] if pictures else [])
  if target == "rover":
    return ("Rover assembly (decks + bought parts: nothing overlaps, wheels and caster on the floor, "
            "nothing above the lidar)", [chassis.report],
            [P(chassis.render, staging / "V_rover_assembly.png")] if pictures else [])
  return "", [], []


# --- running a target's tasks side by side ---------------------------------------------------------------------
# The CAD engine runs threads of its own, and a process forked while they run can hang on one of their locks, so the
# workers are fresh processes (spawn). Each gets the motor model once, pickled (much faster than loading it again),
# then one task at a time: a part (pickled; CadQuery shapes pickle) or a module-level function. Only small results come
# back (rows, file names, problems, lines), with the unmeasured values each task used (measured.py records them per
# process).
_CTX: dict = {}  # motor, feat, motor_mesh, pictures: set in the parent for -j 1, in each worker by _init


def _init(ctx: dict) -> None:
  _CTX.update(ctx)


def _brep_load(data: bytes) -> cq.Shape:
  import io

  return cq.Shape.importBrep(io.BytesIO(data))


def _brep_reduce(s: cq.Shape):
  """Shapes go to the workers as text BRep: CadQuery's own pickling (binary BRep) fails to read back about one part
  in four (leg parts T1, T3, D3, D7, D10, D11, D15 and the motor model, 2026-12-20), text BRep reads back exact."""
  import io

  b = io.BytesIO()
  s.exportBrep(b)
  return _brep_load, (b.getvalue(),)


def _shapes_as_brep() -> None:
  import copyreg

  from cadquery.occ_impl import shapes as sh

  for c in (sh.Shape, sh.Vertex, sh.Edge, sh.Wire, sh.Face, sh.Shell, sh.Solid, sh.CompSolid, sh.Compound):
    copyreg.pickle(c, _brep_reduce)


def _run_task(task):
  measured.reset_usage()
  out = task()
  return out, set(measured._used)


def _run_all(tasks: list, jobs: int) -> list:
  """Run zero-argument tasks, `jobs` at a time (1 = in this process, in order); results in the tasks' order."""
  if jobs <= 1 or len(tasks) <= 1:
    return [t() for t in tasks]
  import multiprocessing as mp
  from concurrent.futures import ProcessPoolExecutor

  _shapes_as_brep()
  # concurrent.futures, not multiprocessing.Pool: a worker that dies raises BrokenProcessPool here instead of
  # leaving the build waiting forever.
  with ProcessPoolExecutor(min(jobs, len(tasks)), mp_context=mp.get_context("spawn"), initializer=_init,
                           initargs=(_CTX,)) as pool:
    results = list(pool.map(_run_task, tasks))
  for _, used in results:
    measured._used.update(used)
  return [r for r, _ in results]


def _part(p) -> tuple[dict, list[str]]:
  """One part: its part number printed in, checks, STL + STEP, preview. Returns (its row, its files)."""
  motor, feat, motor_mesh, pictures = (_CTX[k] for k in ("motor", "feat", "motor_mesh", "pictures"))
  # The builder's rule (2026-12-07): every part carries its part number (the code before the first "_") where there's room.
  if not p.extra.get("no_label"):
    code = p.name.split("_")[0]
    p.print_solid, where = features.label_part(p.print_solid, code, keepout=p.extra.get("label_keepout"))
    p.notes = (p.notes + " " if p.notes else "") + (f"Part number {code} printed into {where}." if where else
                                                     f"No room for the part number {code}: mark it by hand.")
  folder = folders.folder_for(p.name)
  out = PRINTS / folder
  out.mkdir(parents=True, exist_ok=True)
  problems = checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid) + checks.island_problems(p)
  stl, step = out / f"{p.name}.stl", out / f"{p.name}.step"
  if p.extra.get("stl_tolerance"):  # big round parts (the rover's 260 mm decks): an absolute chord error; CadQuery's
    # default is relative to each edge's size, so a 260 mm circle came out 0.08 mm small and failed the size check
    p.print_solid.exportStl(str(stl), tolerance=p.extra["stl_tolerance"], angularTolerance=0.1, relative=False)
  else:
    cq.exporters.export(p.print_solid, str(stl))
  if p.extra.get("repair_stl"):
    checks.repair_stl(stl)
  cq.exporters.export(p.print_solid, str(step))
  problems += checks.stl_problems(stl, p.print_solid) + checks.step_problems(step, p.print_solid)
  fit, info = checks.fit_problems(p, motor)
  problems += fit + checks.hole_problems(p, feat)
  files = [f"{folder}/{p.name}.stl", f"{folder}/{p.name}.step"]
  if pictures:
    preview.render(p, motor_mesh, out / f"{p.name}.png")
    files.append(f"{folder}/{p.name}.png")
  bb = p.print_solid.BoundingBox()
  grams = p.print_solid.Volume() / 1000 * DENSITY[p.material]
  gap = f"{info['lifted_gap_mm']:.2f}" if info else "-"
  status = "OK" if not problems else "FAIL: " + "; ".join(problems)
  line = f"{p.name:28s} {p.material:5s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f} mm  {grams:6.1f} g  gap {gap:>5}  {status}"
  return {"code": p.name, "title": p.title, "folder": folder, "material": p.material, "qty": p.qty,
          "size_mm": f"{bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.1f}", "mass_g": round(grams, 1), "gap": gap,
          "checks": status, "notes": p.notes, "line": line}, files


def build_target(target: str, motor, feat, motor_mesh, stamp: str, pictures: bool, jobs: int = 1) -> int:
  """Build one target into prints/; returns how many parts (or the assembly) failed."""
  t0 = time.time()
  print(f"\n=== {target}: {TARGETS[target][1]}")
  staging = PRINTS / ".staging" / target
  shutil.rmtree(staging, ignore_errors=True)
  staging.mkdir(parents=True)
  CHECKS.mkdir(parents=True, exist_ok=True)
  manifest = CHECKS / f"{target}.json"
  before = json.loads(manifest.read_text()) if manifest.exists() else {"files": []}
  measured.reset_usage()
  parts = TARGETS[target][0]()

  heading, reports, renders = _assembly(target, staging, pictures)
  _CTX.update(motor=motor, feat=feat, motor_mesh=motor_mesh, pictures=pictures)
  tasks = [P(_part, p) for p in parts]
  results = _run_all(tasks + reports + renders, jobs)  # parts first: their lines print in order below
  rows, files, failures = [], [], 0
  for row, part_files in results[:len(parts)]:
    rows.append(row)
    files += part_files
    failures += row["checks"] != "OK"
    print(row["line"])
  assembly, lines = [], []
  for p, l in results[len(parts):len(parts) + len(reports)]:
    assembly += p
    lines += l
  failures += bool(assembly)
  if lines:
    print("\n".join(lines))
  if heading:
    print(f"{target} assembly:", "OK" if not assembly else "FAIL: " + "; ".join(assembly))
  files += folders.place(staging)
  shutil.rmtree(staging, ignore_errors=True)
  if not pictures:  # keep the previous pictures
    files += [f for f in before["files"] if f.endswith(".png") and f not in files and (PRINTS / f).exists()]

  unmeasured = measured.unmeasured_used()
  built = time.strftime("%Y-%m-%d %H:%M:%S")
  manifest.write_text(json.dumps({"target": target, "built": built, "stamp": stamp, "failures": failures,
                                  "assembly_heading": heading, "assembly": assembly, "assembly_lines": lines,
                                  "unmeasured": unmeasured, "parts": [{k: v for k, v in r.items() if k != "line"} for r in rows], "files": sorted(files)}, indent=1))
  with open(CHECKS / f"{target}.md", "w") as f:
    f.write(f"# Build checks: {target}\n\n{TARGETS[target][1]}\n\n")
    f.write(f"Built {built} from source + measurements fingerprint `{stamp}`. "
            "If the source changes, rebuild; files from an older fingerprint may not match the code.\n\n")
    f.write("| Part | Folder | Material | Qty | Size on bed (mm) | Solid mass (g) | Lifted gap (mm) | Checks |\n"
            "|---|---|---|---|---|---|---|---|\n")
    for r in rows:
      f.write(f"| {r['title']} (`{r['code']}`) | {r['folder']} | {r['material']} | {r['qty']} | {r['size_mm']} | "
              f"{r['mass_g']:.1f} | {r['gap']} | {r['checks']} |\n")
    f.write("\nSolid mass is an upper bound (100% infill).\n")
    if heading:
      f.write(f"\n**{heading}:** " + ("OK" if not assembly else "; ".join(assembly)) + "\n\n" + "\n".join(lines) + "\n")
    if unmeasured:
      f.write("\n**Built on unmeasured (nominal) values:** " + ", ".join(f"`{k}`" for k in unmeasured) + "\n")

  stale = [f for f in before["files"] if f not in files and (PRINTS / f).exists()]
  for f in stale:
    (PRINTS / f).unlink()
  if stale:
    print("removed (this target no longer makes them):", ", ".join(stale))
  print(f"{target}: {len(parts)} parts, {failures} failing, {time.time() - t0:.0f} s")
  if unmeasured:
    print("built on unmeasured values:", ", ".join(unmeasured))
  return failures


def _code_order(name: str):
  """H1 < H2 < H11 < H1R: letters, then the number, then the rest (right-hand twins after their left part)."""
  import re

  m = re.match(r"([A-Za-z]+)(\d*)(.*)", name.split("_")[0])
  return (m[1], int(m[2] or 0), m[3], name)


def write_readmes() -> list[Path]:
  """A README.md in every prints/ folder, from every target's manifest: its parts (material, qty, size, mass,
  checks, how to print), its pictures and its sub-folders."""
  manifests = [json.loads(m.read_text()) for m in sorted(CHECKS.glob("*.json"))]
  by_folder: dict[str, list[tuple[dict, dict]]] = {}
  for m in manifests:
    for r in m["parts"]:
      by_folder.setdefault(r["folder"], []).append((r, m))
  for d in sorted((p for p in PRINTS.rglob("*") if p.is_dir()), key=lambda p: -len(p.parts)):  # drop empty folders
    if not any(d.iterdir()) or [x.name for x in d.iterdir()] == ["README.md"]:
      shutil.rmtree(d)
  written = []
  dirs = sorted({PRINTS} | {p for p in PRINTS.rglob("*") if p.is_dir() and not p.name.startswith(".")})
  for d in dirs:
    rel = d.relative_to(PRINTS).as_posix() if d != PRINTS else ""
    if rel == "checks":
      continue
    title = folders.TITLES.get(rel, rel)
    out = [f"# {title}\n"]
    if rel == "":
      out.append("Generated by `./cad/run build` (never edit by hand: the next build rewrites it). Parts are sorted by "
                 "body part, then left / right. Each folder lists what to print in it, the material and how to print "
                 "each part; slicer settings per material are in `slicer/README.md`, the check reports in `checks/`.\n")
    else:
      out.append("Generated by `./cad/run build`: rewritten every build. Slicer settings per material: `slicer/README.md`.\n")
    subs = sorted(x for x in d.iterdir() if x.is_dir() and not x.name.startswith(".") and x.name != "checks")
    if subs:
      out.append("**Folders:** " + " · ".join(f"[{x.name}/]({x.name}/README.md) {folders.TITLES.get(x.relative_to(PRINTS).as_posix(), '')}"
                                               .rstrip() for x in subs) + "\n")
    rows = sorted(by_folder.get(rel, []), key=lambda rm: _code_order(rm[0]["code"]))
    if rows:
      total = sum(r["mass_g"] * r["qty"] for r, _ in rows)
      out.append(f"{len(rows)} parts, {total:.0f} g solid in all (an upper bound: 100% infill).\n")
      out.append("| Part | File | Material | Qty | Size on bed (mm) | Mass each (g) | Checks | Built by |\n|---|---|---|---|---|---|---|---|")
      for r, m in rows:
        code = r["code"].split("_")[0]
        out.append(f"| **{code}** {r['title']} | `{r['code']}.stl` | {r['material']} | {r['qty']} | {r['size_mm']} | "
                   f"{r['mass_g']:.1f} | {r['checks'] if r['checks'] == 'OK' else 'FAIL'} | `build {m['target']}` {m['built'][:10]} |")
      out.append("\n## How to print each part\n")
      out += [f"- **{r['code'].split('_')[0]}** ({r['title']}): {r['notes']}" for r, _ in rows if r["notes"]]
      out.append("")
    pics = sorted(x.name for x in d.glob("*.png") if not any(x.stem == r["code"] for r, _ in rows))
    if pics:
      out.append("## Pictures\n\n" + "\n".join(f"- [{p}]({p})" for p in pics) + "\n")
    (d / "README.md").write_text("\n".join(out))
    written.append(d / "README.md")
  return written


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("targets", nargs="*", metavar="target", help="all, or one or more of: " + ", ".join(TARGETS))
  ap.add_argument("--list", action="store_true", help="what each target makes")
  ap.add_argument("--no-preview", action="store_true", help="skip the PNGs (keeps the previous ones)")
  ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 1,
                  help="parts and assembly checks built side by side (default: every core; 1 = one at a time)")
  args = ap.parse_args()
  if args.list or not args.targets:
    print("\n".join(f"{t:13s} {what}" for t, (_, what) in TARGETS.items()))
    print("all           every target but the shelved ones, in this order")
    return 0 if args.list else 2
  targets = [t for t in TARGETS if t not in SHELVED] if args.targets == ["all"] else args.targets
  bad = [t for t in targets if t not in TARGETS]
  if bad:
    print("unknown target(s):", ", ".join(bad), "| known:", ", ".join(TARGETS), "or all")
    return 2

  t0 = time.time()
  motor = rs01.load()
  feat = rs01.features(motor)
  # The motor model must still agree with the drawing constants before anything is built.
  import pytest

  if pytest.main(["-q", "-p", "no:cacheprovider", str(CAD / "tests" / "test_rs01.py")]) != 0:
    print("motor-model tests failed: not building")
    return 2
  pictures = not args.no_preview
  motor_mesh = preview.mesh(motor, 0.3) if pictures else None
  stamp = fingerprint()
  failed = {t: n for t in targets if (n := build_target(t, motor, feat, motor_mesh, stamp, pictures, args.jobs))}
  write_readmes()
  print(f"\nbuilt {', '.join(targets)} in {time.time() - t0:.0f} s -> {PRINTS}"
        + (f"; FAILING: {', '.join(f'{t} ({n})' for t, n in failed.items())}" if failed else "; all checks OK"))
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
