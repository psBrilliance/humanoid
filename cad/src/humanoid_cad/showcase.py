"""Text -> part: the showcase (2026-12-20).

How every part in this repo gets made: someone writes, in plain words, what the part has to do. Claude turns that into
a CadQuery function built from this library: the motor's real dimensions (rs01.py, checked against RobStride's own 3D
model), the fits measured on printed test pieces (tolerances.py) and the helpers for holes, inserts and part numbers
(features.py). Then the build runs the same checks every real part has to pass and writes an STL to slice, a STEP to
open in any CAD program, and a picture.

The three examples here are small on purpose, so each one builds in seconds. Each has the request as it was typed
(DESCRIPTION) right next to the code that answers it. The real parts (prints/) were made the same way, just with longer
descriptions and a few rounds of "print it, measure it, fix it" (docs/FITLOG.md).

  ./cad/run python -m humanoid_cad.showcase              list the examples and their descriptions
  ./cad/run python -m humanoid_cad.showcase spacer       build one -> prints/showcase/ (STL, STEP, PNG)
  ./cad/run python -m humanoid_cad.showcase --all        build all three

To make a new one live: open Claude Code in the repo and describe the part (cad/SHOWCASE.md has prompts to try).
"""

from __future__ import annotations

import argparse
import sys
import textwrap
import time

import cadquery as cq

from humanoid_cad import checks, preview, rs01
from humanoid_cad.features import chamfer_cone, disc, holes_on_circle, label_part, ring, to_print
from humanoid_cad.part import Part
from humanoid_cad.paths import PRINTS
from humanoid_cad.tolerances import CENTRE, CLEAR, COUNTERBORE, DENSITY, INSERT_HOLE, INSERT_LEN, PIN_LOCATE

OUT = PRINTS / "showcase"


def _box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Shape:
  return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0)).val()


# --- 1. spacer -----------------------------------------------------------------------------------------------------

SPACER = """\
A 6 mm spacer ring that sits flat on the RS01 motor's front face. Nine M3 clearance holes line up with the
motor's own nine threads on its 73 mm bolt circle. The centre bore slips over the motor's 43 mm spigot with a
snug centring fit. The outside matches the 78.5 mm housing. PETG. Engrave its part number."""


def spacer() -> Part:
  t = 6.0
  z0, z1 = rs01.Z_FRONT, rs01.Z_FRONT + t  # motor frame: the front face is z = 0, the output points up (+z)
  bore = rs01.SPIGOT_D + CENTRE  # 43.2: the fit the C3 test rings picked
  body = ring(rs01.HOUSING_D, bore, z0, z1)
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D, rs01.FRONT_M3_ANGLES, CLEAR["M3"], z0 - 1, z1 + 1))
  body = body.cut(chamfer_cone(bore / 2, 1.2, z0, into=+1))  # clears the small fillet at the spigot's base
  printed = to_print(body, flip=False, material="PETG")  # the face that sits on the motor goes on the bed
  return Part("SX1_motor_spacer", "Showcase: RS01 front-face spacer (9 x M3)", "PETG", 1, printed,
              assembled=body, lift=(0.0, 0.0, 1.0), min_gap=CENTRE / 2 - 0.01, uses=("front_m3",),
              notes="9 x M3 screws, 6 mm longer than without it. Print the motor side down.")


# --- 2. hub --------------------------------------------------------------------------------------------------------

HUB = """\
An output hub: it bolts to the RS01's spinning output with six M4 screws through counterbores on the 24 mm
circle, has holes for the three 4 mm dowel pins between them, and a boss that centres it in the output's
12.5 mm recess. On top, a 40 x 40 mm square plate with four M3 heat-set insert holes 30 mm apart, to mount
anything that should turn with the motor. ABS, because it touches the motor."""


def hub() -> Part:
  contact_d, contact_h, plate_t = 29.4, 1.5, 8.0  # bear on the dia 30 output face only, then widen
  z0 = rs01.Z_OUTPUT
  zc, z1 = z0 + contact_h, z0 + contact_h + plate_t
  boss_d = rs01.RECESS_D - 2 * PIN_LOCATE  # 12.3 in the 12.5 recess
  body = disc(contact_d, z0, zc).fuse(_box(-20, 20, -20, 20, zc, z1))
  boss = disc(boss_d, z0 - 2.5, z0).fuse(cq.Solid.makeCone(boss_d / 2 - 0.5, boss_d / 2, 0.5, cq.Vector(0, 0, z0 - 3.0)))
  body = body.fuse(boss)
  floor = 4.0  # plastic under each screw head: an M4 x 10 then reaches 6 mm into the output (its threads are 6.5 deep)
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_M4_ANGLES, CLEAR["M4"], z0 - 4, z1 + 1))
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_M4_ANGLES, COUNTERBORE["M4"], z0 + floor, z1 + 1))
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_DOWEL_ANGLES, rs01.DOWEL_D + PIN_LOCATE, z0 - 4,
                                  z0 + floor))
  depth = INSERT_LEN["M3"] + 0.6  # room for the melted plastic the insert pushes ahead of it
  for x in (-15.0, 15.0):
    for y in (-15.0, 15.0):
      body = body.cut(disc(INSERT_HOLE["M3"], z1 - depth, z1 + 1, x, y))
  printed = to_print(body, flip=True, material="ABS")  # the flat top on the bed, the boss up: no supports
  return Part("SX2_output_hub", "Showcase: RS01 output hub (6 x M4, 4 x M3 inserts)", "ABS", 1, printed,
              assembled=body, lift=(0.0, 0.0, 1.0), min_gap=(rs01.RECESS_D - boss_d) / 2 - 0.01,
              uses=("output_m4", "output_dowels"),
              notes="6 x M4 x 10 into the output; 3 dowel pins; 4 x M3 heat-set inserts in the top. Print the top down.")


# --- 3. clip -------------------------------------------------------------------------------------------------------

CLIP = """\
A cable clip that holds two of the robot's 5 mm motor leads side by side against a flat panel. The leads snap
in from the top past a narrower opening. One M3 screw goes down through the middle into a heat-set insert in
the panel. 12 mm wide, PETG, no supports."""


def clip() -> Part:
  lead, gap, wall = 5.0, 4.2, 2.0  # the opening is narrower than the lead, so it snaps in and stays
  w, depth = 12.0, lead + 2 * wall  # depth: 9 mm tall
  pitch = 2 * (wall + lead / 2 + 0.15 + COUNTERBORE["M3"] / 2)  # the channels either side of the screw head, 2 mm wall
  x_out = pitch / 2 + lead / 2 + wall
  body = _box(-x_out, x_out, -w / 2, w / 2, 0, depth)
  for x in (-pitch / 2, pitch / 2):
    chan = cq.Solid.makeCylinder(lead / 2 + 0.15, w + 2, cq.Vector(x, -w / 2 - 1, wall + lead / 2), cq.Vector(0, 1, 0))
    body = body.cut(chan).cut(_box(x - gap / 2, x + gap / 2, -w / 2 - 1, w / 2 + 1, wall + lead / 2, depth + 1))
  body = body.cut(disc(CLEAR["M3"], -1, depth + 1))
  body = body.cut(disc(COUNTERBORE["M3"], wall + 1.0, depth + 1))  # the screw head sits below the top
  return Part("SX3_cable_clip", "Showcase: two-lead cable clip (M3)", "PETG", 1, to_print(body, flip=False),
              notes="One M3 x 8 into an insert in the panel. Leads snap in from the top.")


EXAMPLES = {"spacer": (spacer, SPACER), "hub": (hub, HUB), "clip": (clip, CLIP)}


def build(name: str, motor, feat, motor_mesh, out=OUT, pictures: bool = True) -> bool:
  """Build one example, run every check a real part gets, write its STL + STEP (+ picture) into `out`."""
  make, description = EXAMPLES[name]
  print(f"\n=== {name} ===\nThe request:\n{textwrap.indent(description, '  ')}\n")
  t0 = time.time()
  p = make()
  code = p.name.split("_")[0]
  p.print_solid, where = label_part(p.print_solid, code)
  out.mkdir(parents=True, exist_ok=True)
  stl, step, png = (out / f"{p.name}.{ext}" for ext in ("stl", "step", "png"))
  cq.exporters.export(p.print_solid, str(stl))
  cq.exporters.export(p.print_solid, str(step))
  problems = checks.solid_problems(p.print_solid) + checks.bed_problems(p.print_solid) + checks.island_problems(p)
  problems += checks.stl_problems(stl, p.print_solid) + checks.step_problems(step, p.print_solid)
  fit, info = checks.fit_problems(p, motor)
  problems += fit + checks.hole_problems(p, feat)
  if pictures:
    preview.render(p, motor_mesh, png)
  bb = p.print_solid.BoundingBox()
  grams = p.print_solid.Volume() / 1000 * DENSITY[p.material]
  print(f"{p.title}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {grams:.1f} g of {p.material}, "
        f"part number {code} {'in ' + where if where else 'not engraved (no room)'}")
  if info:
    print(f"on the motor: no overlap, {info['lifted_gap_mm']:.2f} mm free once lifted 0.3 mm")
  print("checks: " + ("all passed" if not problems else "FAILED: " + "; ".join(problems)))
  print(f"files: {stl}\n       {step}" + (f"\n       {png}" if pictures else "") + f"   ({time.time() - t0:.0f} s)")
  return not problems


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description="Text -> part: build a showcase part from its description.")
  ap.add_argument("name", nargs="?", choices=sorted(EXAMPLES))
  ap.add_argument("--all", action="store_true", help="build every example")
  args = ap.parse_args(argv)
  if not args.name and not args.all:
    for name, (_, description) in EXAMPLES.items():
      print(f"{name}:\n{textwrap.indent(description, '  ')}\n")
    print("Build one:  ./cad/run python -m humanoid_cad.showcase <name>    (or --all)")
    return 0
  motor = rs01.load()  # RobStride's official model (./cad/run python -m humanoid_cad.fetch downloads it once)
  feat = rs01.features(motor)
  motor_mesh = preview.mesh(motor, 0.3)
  names = sorted(EXAMPLES) if args.all else [args.name]
  ok = [build(n, motor, feat, motor_mesh) for n in names]
  return 0 if all(ok) else 1


if __name__ == "__main__":
  sys.exit(main())
