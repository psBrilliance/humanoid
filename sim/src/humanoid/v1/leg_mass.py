"""Leg D as weighed (2026-12-15): the per-body masses the CAD adds up (cad leg/leg_mass.py), checked against the bench.

data/leg_D_masses.json is written by `./cad/run python -m humanoid_cad.leg.leg_mass`; scripts/leg_weight_check.py
compares the sim's leg with the bench's weighings (runs 229, 230, 236, 238) and the scale (4.39 kg).
"""

import json
from pathlib import Path

DATA = Path(__file__).resolve().parents[3] / "data" / "leg_D_masses.json"


def weighed_leg_d() -> dict:
  """{body: (mass kg, centre (x, y, z) m, half-size (x, y, z) m)} for V1Spec.leg_masses (left leg, motors excluded)."""
  doc = json.loads(DATA.read_text())
  return {b: (v["mass"], tuple(v["centre"]), tuple(v["half"])) for b, v in doc["bodies"].items()}
