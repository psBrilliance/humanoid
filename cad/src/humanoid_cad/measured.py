"""Caliper measurements: one source of truth.

Each entry has the nominal (published / estimated) value and a `measured` slot.
Fill in `measured` from the calipers (see cad/README.md for the
checklist); parts read values through `value()`, which records every key used
so the build report can list parts still built on unmeasured numbers.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class M:
  nominal: float | None
  measured: float | None = None
  note: str = ""


VALUES: dict[str, M] = {
  # --- ROBSTRIDE 01 (drawing / STEP nominal) ---
  "rs01.length": M(40.5, note="overall; RobStride's spec table says 41.5, drawing+STEP 40.5"),
  "rs01.rear_m3_thread_depth": M(None, note="how far an M3 screw turns in by hand from the rear face"),
  "rs01.front_m3_thread_depth": M(8.0, measured=9.0, note="drawing: 8; the builder 2026-11-28: an M3 x 12 turns in by hand to a 3 mm gap = 9 mm"),
  "rs01.output_m4_thread_depth": M(6.5, note="STEP 6.5 vs drawing 9; keep engagement <= 6"),
  "rs01.head_proud": M(3.0, note="rear screw heads above the rear face (STEP ~2.8)"),
  "rs01.xt30_plug_width": M(16.0, note="XT30(2+2)-F plug body width (the cap window is 15 mm); measure the plug"),
  "rs01.xt30_plug_reach": M(35.0, note="plug + cable bend, radially out from the cap"),
  # --- VAYALT 24V 600W PSU (seller data; holes unpublished) ---
  "psu.length": M(215.0),
  "psu.width": M(115.0),
  "psu.height": M(50.0),
  "psu.fan_face": M(None, note="which face has the fan; keep 30 mm clear"),
  "psu.terminal_block_offset": M(None, note="terminal block position along the long side"),
  # --- RobStride USB-CAN adapter (unpublished) ---
  "adapter.length": M(None),
  "adapter.width": M(None),
  "adapter.height": M(None, note="incl. terminal block"),
  # --- hook scale / misc ---
  "scale.hook_to_hook": M(None, note="hook-to-hook (or hook-to-loop) under light tension; <= ~215 mm fits the tile"),
  "mains_cord.diameter": M(None),
}

_used: set[str] = set()


def value(key: str) -> float:
  """Measured value if present, else nominal. Raises if neither is known."""
  m = VALUES[key]
  _used.add(key)
  v = m.measured if m.measured is not None else m.nominal
  if v is None:
    raise ValueError(f"measurement '{key}' is needed but not known yet: {m.note}")
  return v


def unmeasured_used() -> list[str]:
  return sorted(k for k in _used if VALUES[k].measured is None)


def reset_usage() -> None:
  _used.clear()
