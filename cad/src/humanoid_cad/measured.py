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
  # Motor and wheel: the first (used) kit, label "JGA25-371 DC12V130RPM", the builder's calipers 2026-12-17.
  "rover.wheel_d": M(65.0, measured=68.0, note="the kit's wheel, outside of the tyre (no load on it)"),
  "rover.wheel_w": M(27.0, measured=26.5, note="the kit's wheel, tyre width"),
  "rover.wheel_offset": M(22.0, measured=21.25, note="gearbox front face to the middle of the wheel, with the kit's coupling on: 34.5 to the tyre's outer side less half the 26.5 tyre (coupling tight against the kit's bracket; it can slide out on the shaft)"),
  "rover.motor_d": M(25.0, note="gearbox diameter (JGA25); the motor can behind it is 24.2 (2026-12-17), the gearbox itself not measured yet"),
  "rover.motor_len": M(66.0, measured=58.6, note="gearbox front face to the back of the encoder board (its plug not counted; with the plug about 62: 64.1 measured from the front of the kit's bracket; gearbox 20 + motor can 30 = 50, so V1's 48 mm cradle ends short of the encoder)"),
  "rover.motor_face_holes": M(17.0, note="the 2 x M3 holes in the gearbox face, centre to centre (listing: 17, 4.5 deep)"),
  "rover.motor_boss_d": M(7.0, note="the round boss around the shaft on the gearbox face (listing: 7, 2.5 tall)"),
  "rover.bts7960_board": M(50.0, measured=50.0, note="BTS7960 board, side of the square (the builder 2026-12-15: 50 x 50)"),
  "rover.bts7960_holes": M(43.0, measured=40.0, note="BTS7960 corner holes, centre to centre: the builder 2026-12-15, left edge to left edge of the holes, one direction; the other direction assumed the same (a square)"),
  "rover.bts7960_height": M(43.0, measured=40.0, note="BTS7960 board underside to the top of its heatsink (the builder 2026-12-15: about 40)"),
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
  # The leash sensor's load cell (leg/leash_sensor.py, 2026-12-25): an S-type 50 kg cell with M6 threads, not bought
  # yet; a typical 2-inch S-type's envelope (sellers' drawings differ: micro S-types are smaller, which only adds room).
  "leash_cell.length": M(51.0, note="S-type load cell, along the pull (thread end to thread end)"),
  "leash_cell.width": M(51.0, note="S-type load cell, across the S"),
  "leash_cell.thickness": M(13.0, note="S-type load cell, thickness"),
  # the first finger's bench stand (hand/finger.py): the MG996R on hand, and the fingertip sensor's board
  "mg996r.case_length": M(40.7, note="MG996R case length, without the mounting tabs"),
  "mg996r.case_width": M(19.7, note="MG996R case width"),
  "mg996r.tab_holes_long": M(49.5, note="MG996R tab holes, centre to centre along the length"),
  "mg996r.tab_holes_across": M(10.0, note="MG996R tab holes, centre to centre across"),
  "mg996r.shaft_from_end": M(10.2, note="MG996R output shaft's axis from the nearer end of the case"),
  "mg996r.tab_under": M(26.6, note="MG996R case bottom to the underside of the tabs"),
  "mg996r.horn_top": M(46.0, note="MG996R case bottom to the top face of the round horn pushed onto the spline"),
  "fingertip_board.length": M(10.0, note="fingertip sensor board (3-axis magnetic sensor), along the finger"),
  "fingertip_board.width": M(8.0, note="fingertip sensor board, across the finger"),
  "fingertip_board.thickness": M(2.6, note="fingertip sensor board + chip"),
  "m8_fender_washer.outer_d": M(24.0, note="M8 fender washer (DIN 9021) under each dock pin's head (P10): outside "
                                "diameter; the cradle's windows (B1) pass it"),
  "m8_fender_washer.thickness": M(2.0, note="M8 fender washer (DIN 9021), thickness"),
  # --- the face (head/face.py): the eyes' LED panel, its driver board, the tripod nut ---
  "led_panel.width": M(160.0, note="64 x 32 RGB LED panel, 2.5 mm pixels (HUB75: Adafruit 5036, Waveshare P2.5 "
                                   "64x32): width (its listings: 160 x 80 x 14.7)"),
  "led_panel.height": M(80.0, note="the eyes' LED panel: height"),
  "led_panel.thickness": M(14.7, note="the eyes' LED panel: from its LEDs to the back of its frame"),
  "matrixportal.standoff": M(20.0, note="Adafruit MatrixPortal S3 plugged onto the panel's input: how far it stands "
                                        "off the panel's back (its listing: 63.6 x 44.3 x 20.0)"),
  "quarter20_nut.af": M(11.11, note="1/4-20 hex nut (the tripod thread) under the head: across flats (7/16 in)"),
  "quarter20_nut.thickness": M(5.56, note="1/4-20 hex nut: thickness (7/32 in)"),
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
