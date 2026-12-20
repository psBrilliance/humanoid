"""Leg D's weight, body by body, for the simulator (2026-12-15).

The training sim's leg was lighter than the real one (the builder weighed hip + leg D at 4.39 kg on 2026-12-12; the
bench weighed each joint's load in runs 229, 230, 236, 238). This adds the leg up from the CAD instead of guessing:
every placed part (hip.assembly() + assembly_d.scene()) with its material, how full it prints, the steel hardware, the
XT30s, and what the CAD doesn't draw (screws, inserts, the leads at ~62 g/m: 2 x 14 AWG + 2 x 22 AWG). The motors are
380 g each (datasheet, +-3 g) and stay as the sim's own motor geoms; everything else on a body becomes one box with the
same mass, centre and spread (sim leg_masses).

PRINT_SCALE is the one number fitted to the bench: the prints at ~68% of solid on average match the knee (shin + foot,
2.16 N*m level) to -1% and the roll (leg sideways, 7.40) to +2%. The hip pitch (whole leg, 6.04) then reads 8% under
the model; its swing fits also came out light, both from the same motor (M02): see sim/scripts/leg_weight_check.py.

  ./cad/run python -m humanoid_cad.leg.leg_mass     writes sim/data/leg_D_masses.json (~3 min: builds the parts)

Frames: the sim's LEFT leg bodies, metres (x forward, y outboard, z up): yaw link (origin 92.75 above H), roll link
(the roll axis, 40 above H), thigh (H), shin (the knee), ankle (the ankle pitch axis), foot (the roll axis, 22 below).
"""

from __future__ import annotations

import json
import math
from datetime import date
from pathlib import Path

import numpy as np

from humanoid_cad.tolerances import DENSITY

PRINT_SCALE = 0.90  # fitted to the bench (2026-12-15), applied to every FILL below
MOTOR_G = 380.0
STEEL = 7.85  # g/cm^3
LEAD_G_PER_M = 62.0
# Printed pieces: (material, share of solid as printed: walls + infill, before PRINT_SCALE). From the folder READMEs'
# walls / infill where given (100% infill ~0.97, 5-6 walls 40-60% ~0.8-0.85, the 3-wall 15% sole 0.6), else 0.75.
FILL = {
  "H1": ("ABS", .75), "H2": ("PETG", .75), "H3": ("ABS", .8), "H4": ("PETG", .8), "H5": ("ABS", .75), "H6": ("ABS", .8),
  "H7": ("PETG", .8), "H11": ("PETG", .75),
  "thigh outer": ("ABS", .75), "thigh inner": ("ABS", .75), "thigh knee outer": ("ABS", .75), "thigh knee inner": ("ABS", .75),
  "shin outer": ("ABS", .75), "shin mount": ("ABS", .75), "shin inner": ("ABS", .75), "shin ankle cheek": ("PETG", .8),
  "knuckle": ("PETG", .97), "foot cheek (front)": ("PETG", .8), "foot cheek (back)": ("PETG", .8), "sole": ("PETG", .6),
  "pad": ("TPU", .6), "heel post (outboard)": ("PA6-CF", .85), "heel post (inboard)": ("PA6-CF", .85),
  "yoke (outboard)": ("PA6-CF", .97), "yoke (inboard)": ("PA6-CF", .97), "crank HI": ("ABS", .97), "crank LO": ("ABS", .97),
}
# Not in the CAD: (body, what, grams, centre in the body frame, mm)
EXTRA = [
  ("yaw", "screws + inserts", 25, (-20, 0, -40)),
  ("yaw", "the roll lead + the bundle over the roll axis", (0.25 + 4 * 0.06) * LEAD_G_PER_M, (0, 0, -40)),
  ("roll", "6 x M4 on the roll output + screws / inserts", 14 + 25, (-30, 0, 0)),
  ("roll", "4 leads up H11", 4 * 0.06 * LEAD_G_PER_M, (35, 0, -20)),
  ("thigh", "6 x M4 on the pitch output + screws / inserts", 14 + 35, (0, 10, -110)),
  ("thigh", "3 leads up the thigh", 3 * 0.23 * LEAD_G_PER_M, (0, 0, -110)),
  ("shin", "6 x M4 on the knee output + screws / inserts", 14 + 40, (-20, 0, -100)),
  ("shin", "the HI + LO leads to the knee", 0.25 * LEAD_G_PER_M, (-30, 0, -70)),
  ("foot", "screws / inserts", 25, (-15, 0, -35)),
]
BODIES = ("yaw", "roll", "thigh", "shin", "ankle", "foot")
ORIGIN_L = {"yaw": (0, 0, 92.75), "roll": (0, 0, 40.0), "thigh": (0, 0, 0)}  # body origins in the hip's frame L (mm)
F_TO_SHIN = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)  # assembly_d's knee frame F -> the sim's shin frame
FOOT_PARTS = ("foot cheek", "sole", "pad", "heel post", "yoke", "roll 608", "rod end at the foot", "hw pivot", "hw yoke pin")
OUT = Path(__file__).resolve().parents[4] / "sim" / "data" / "leg_D_masses.json"


def grams(name: str, vol_mm3: float, print_scale: float = PRINT_SCALE) -> tuple[float, str]:
  if name in FILL:
    mat, f = FILL[name]
    return vol_mm3 / 1000 * DENSITY[mat] * f * print_scale, "printed"
  if "motor" in name or name == "M03":
    return MOTOR_G, "motor"
  if "xt30" in name:
    return 4.0, "hardware"
  if "608" in name:
    return 12.0, "hardware"  # a 608-2RS (the CAD's ring is solid steel)
  if "rod end" in name:
    return 14.0, "hardware"
  if name.startswith("rod "):
    return vol_mm3 / 1000 * STEEL * 0.85, "hardware"  # M5 threaded rod
  return vol_mm3 / 1000 * STEEL, "hardware"


def _props(shape) -> tuple[float, np.ndarray, np.ndarray]:
  """Volume (mm^3), centre (mm), and the spread about the centre per unit volume (mm^2: integral of r r^T dV / V)."""
  from OCP.BRepGProp import BRepGProp
  from OCP.GProp import GProp_GProps

  p = GProp_GProps()
  BRepGProp.VolumeProperties_s(shape.wrapped, p)
  c, inertia, v = p.CentreOfMass(), p.MatrixOfInertia(), p.Mass()
  im = np.array([[inertia.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
  return v, np.array([c.X(), c.Y(), c.Z()]), (np.trace(im) / 2 * np.eye(3) - im) / v


def parts() -> list[dict]:
  """Every placed piece of the hip (below the pelvis) and leg D: body, kind, volume, centre and spread in its body's frame."""
  from humanoid_cad.leg import assembly_d as AD
  from humanoid_cad.leg import hip as HP

  out = []
  for name, (shape, body) in HP.assembly().items():
    if body == "pelvis":
      continue  # the bench stand (H8, H9, H10, H12), the yaw motor and the 6808: not the leg
    v, c, cov = _props(shape)
    out.append(dict(name=name, body=body, vol=v, at=c - np.array(ORIGIN_L[body]), cov=cov))
  for name, shape in AD.scene().items():
    if name in ("T3", "T4D", "M03"):
      continue  # the thigh's knee end is in the hip assembly already
    v, c, cov = _props(shape)
    at, cov = F_TO_SHIN @ c + np.array([0.0, 26.0, 0.0]), F_TO_SHIN @ cov @ F_TO_SHIN.T
    if name.startswith("knee ") and "608" not in name:
      out.append(dict(name=name, body="thigh", vol=v, at=at - np.array([0, 0, 210.0]), cov=cov))  # H is 210 above the knee
    elif name in ("knuckle", "pitch axle", "roll axle"):
      out.append(dict(name=name, body="ankle", vol=v, at=at - np.array([0, 0, -205.0]), cov=cov))
    elif any(s in name for s in FOOT_PARTS):
      out.append(dict(name=name, body="foot", vol=v, at=at - np.array([0, 0, -227.0]), cov=cov))
    elif name.startswith("rod ("):  # a rod: a two-force link, half its weight at each end
      out.append(dict(name=name + " (half)", body="shin", vol=v / 2, at=at, cov=cov))
      out.append(dict(name=name + " (half)", body="foot", vol=v / 2, at=at - np.array([0, 0, -227.0]), cov=cov))
    else:
      out.append(dict(name=name, body="shin", vol=v, at=at, cov=cov))
  return out


def table(pieces: list[dict], print_scale: float = PRINT_SCALE) -> dict:
  """Per body: the motors' grams, and everything else as (mass kg, centre m, box half-size m) for the sim."""
  rows = []
  for p in pieces:
    g, kind = grams(p["name"].removesuffix(" (half)"), p["vol"], print_scale)  # a rod's half: half its volume
    rows.append((p["body"], kind, g, p["at"], p["cov"]))
  rows += [(b, "extra", g, np.array(at, float), np.zeros((3, 3))) for b, _, g, at in EXTRA]
  out = {}
  for b in BODIES:
    mine = [r for r in rows if r[0] == b and r[1] != "motor"]
    m = sum(r[2] for r in mine)
    if not m:
      continue
    c = sum(r[2] * r[3] for r in mine) / m
    cov = sum(r[2] * (np.outer(r[3] - c, r[3] - c) + r[4]) for r in mine) / m
    half = [max(math.sqrt(3 * cov[i, i]), 5.0) / 1000 for i in range(3)]  # a uniform box with the same spread
    out[b] = {"mass": round(m / 1000, 4), "centre": [round(float(x) / 1000, 4) for x in c], "half": [round(x, 4) for x in half],
              "grams": {k: round(sum(r[2] for r in rows if r[0] == b and r[1] == k), 1)
                        for k in ("motor", "printed", "hardware", "extra")}}
  return out


def main() -> None:
  t = table(parts())
  doc = {"made": str(date.today()), "by": "./cad/run python -m humanoid_cad.leg.leg_mass", "print_scale": PRINT_SCALE,
         "note": "leg D (left), the sim's body frames, metres; mass/centre/half = everything but the motors (380 g each)",
         "bodies": t}
  OUT.parent.mkdir(parents=True, exist_ok=True)
  OUT.write_text(json.dumps(doc, indent=1) + "\n")
  total = sum(v["mass"] for v in t.values()) + sum(v["grams"]["motor"] for v in t.values()) / 1000
  for b, v in t.items():
    print(f"{b:6s} {v['mass'] * 1000:6.0f} g + motors {v['grams']['motor']:4.0f} g  (printed {v['grams']['printed']:.0f}, "
          f"hardware {v['grams']['hardware']:.0f}, not drawn {v['grams']['extra']:.0f})  centre {v['centre']}")
  print(f"leg below the yaw motor {total:.3f} kg (+ the yaw motor {total + MOTOR_G / 1000:.3f}); wrote {OUT}")


if __name__ == "__main__":
  main()
