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
  # --- the rover (cad rover target, rover/DESIGN.md): the kit gear motors (JGA25-370 type, 12 V 130 rpm, hall
  # encoder) and their wheels arrive 2026-12-15..21, the BTS7960 drivers 2026-12-14. Nominals from seller listings.
  "rover.wheel_d": M(65.0, note="the kit's wheel, outside of the tyre"),
  "rover.wheel_w": M(27.0, note="the kit's wheel, tyre width"),
  "rover.wheel_offset": M(22.0, note="gearbox front face to the middle of the wheel, with the kit's coupling on"),
  "rover.motor_d": M(25.0, note="gearbox diameter (JGA25)"),
  "rover.motor_len": M(66.0, note="gearbox front face to the back of the encoder board (its plug not counted)"),
  "rover.motor_face_holes": M(17.0, note="the 2 x M3 holes in the gearbox face, centre to centre (listing: 17, 4.5 deep)"),
  "rover.motor_boss_d": M(7.0, note="the round boss around the shaft on the gearbox face (listing: 7, 2.5 tall)"),
  "rover.bts7960_board": M(50.0, note="BTS7960 board, side of the square"),
  "rover.bts7960_holes": M(43.0, note="BTS7960 corner holes, centre to centre (assumed a square pattern)"),
  "rover.bts7960_height": M(43.0, note="BTS7960 board underside to the top of its heatsink"),
  # MMlove 3D USB stereo camera: the builder's calipers 2026-12-13: 80 x 16.3 x 28 (board length x board height x lens
  # front to the back of the board; the listing says 80 x 17). The 4 corner holes: spacing measured 2026-12-14
  # (twice; the listing's photo said 77 x 12.8), their size not yet.
  "rover.camera_w": M(80.0, measured=80.0, note="stereo camera board, length"),
  "rover.camera_h": M(17.0, measured=16.3, note="stereo camera board, height"),
  "rover.camera_depth": M(28.0, measured=28.0, note="stereo camera, lens front to the back of the board"),
  "rover.camera_holes_x": M(77.0, measured=74.5, note="the camera board's corner holes, centre to centre along the board"),
  "rover.camera_holes_y": M(12.8, measured=11.5, note="the camera board's corner holes, centre to centre across the board"),
  "rover.camera_hole_d": M(2.0, note="the camera board's corner holes, diameter"),
  # Seeed reSpeaker XVF3800 USB 4-mic array, case version (Seeed's page: 102 x 102 x 10); USB-C + 3.5 mm out on its side.
  "rover.mic_d": M(102.0, note="reSpeaker XVF3800 case, diameter"),
  "rover.mic_h": M(10.0, note="reSpeaker XVF3800 case, height"),
  # Anker Soundcore 2 (the speaker, fed by a 3.5 mm cable from the mic array): the listing's 6.5 x 1.77 x 2.13 in.
  "rover.speaker_l": M(165.1, note="Soundcore 2, length (its ends)"),
  "rover.speaker_d": M(45.0, note="Soundcore 2, depth (grille to back)"),
  "rover.speaker_h": M(54.1, note="Soundcore 2, height"),
  # Yahboom 10-axis USB IMU (bare board, USB-C at one short end, 4 corner holes). Yahboom publishes no drawing: read off
  # the listing photo, scaled by its 2.54 mm header holes. Ordered 2026-12-13, here about 2027-01-04.
  "rover.imu_l": M(32.0, note="Yahboom IMU board, along its USB-C axis"),
  "rover.imu_w": M(25.0, note="Yahboom IMU board, across"),
  "rover.imu_holes_l": M(26.4, note="Yahboom IMU corner holes, centre to centre along the board"),
  "rover.imu_holes_w": M(19.2, note="Yahboom IMU corner holes, centre to centre across the board"),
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
