"""The Part record every builder returns."""

from __future__ import annotations

from dataclasses import dataclass, field

import cadquery as cq


@dataclass
class Part:
  name: str  # file stem, e.g. "C2_rear_ring_PLA"
  title: str
  material: str
  qty: int
  print_solid: cq.Shape  # as it sits on the bed (z >= 0)
  # Fit-check data (parts that mate with an RS01; motor frame, see rs01.py):
  assembled: cq.Shape | None = None  # the part where it sits on the motor
  lift: tuple[float, float, float] | None = None  # unit direction away from its seat
  min_gap: float = 0.3  # required clearance to the motor once lifted 0.3 mm off its seat
  uses: tuple[str, ...] = ()  # RS01 hole sets the part relies on (checked vs the STEP)
  hole_claims: dict[str, tuple[float, ...]] | None = None  # subset of a set's angles the part uses (default: all)
  keepouts: tuple[tuple[str, cq.Shape], ...] = ()  # (name, solid) the seated part must not enter
  rotating_gap: float | None = None  # spins with the output: min gap to the motor's FIXED body
  notes: str = ""
  extra: dict = field(default_factory=dict)
