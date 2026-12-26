"""Which folder under prints/ each built file goes to (the builder 2026-12-12: by body part, then left / right).

A file's name starts with its part number (H1_hip_roll_link_outer.stl) or, for a picture of several parts, a
group prefix (H_hip_assembly.png, L2_leg_D_assembly.png). The first rule that matches the name wins; a name no
rule matches stops the build, so a new part always gets a home on purpose.
"""

from __future__ import annotations

import re

# (pattern matched at the start of the file name, folder). Right-hand parts (code ending in R: H1R, T4DR, D9aR)
# go to the right-hand twin of their left part's folder.
RULES: list[tuple[str, str]] = [
  # bench rig for one motor: seat, lever arm, scale anchor, stops, tile, strips, feet, clips (+ old rows)
  (r"(S1_motor_seat|T1_motor_tile|A\d+_|K\d+_|E\d+_)", "test-rigs/motor-module"),
  (r"(X\d+_|F1_)", "electronics"),  # Jetson case, fan shroud
  (r"H(8|9|10|12)_", "test-rigs/hip-stand"),  # the bench pelvis stub + vise arm that hold one hip
  (r"H\d+_", "hip/left"),
  (r"H_", "hip"),  # pictures of the whole hip
  (r"(C\d+[a-z]?_|D(12|13|14|17|18|19|20)_)", "test-pieces"),  # coupons, printed bolts/nuts/rods (stand-ins)
  (r"(T4_|L2_rig_)", "test-rigs/leg-rig"),  # the first thigh's knee piece (stop at 110) and the rig pictures
  (r"(T\d+D?_|D\d+[ab]?_|S\d_shin|L2_leg_brackets)", "leg/left"),
  (r"(L2_|L_)", "leg"),  # pictures of the whole leg
  (r"L4", "test-rigs/knee-test"),  # knee test pieces + pictures
  (r"V\d*_", "rover"),  # the wheeled rover's chassis (rover/, Layer 3) and its pictures
  (r"P[4-9]_leash", "pelvis/leash-sensor"),  # the leash sensor on the pelvis's side (leg/leash_sensor.py)
  (r"P\d*R?_", "pelvis"),  # the pelvis: both sides in one folder (P1 / P1R are its two halves)
  (r"B[56]_dock|B_dock_free_stand", "dock/free-stand"),  # the free stand's printed joints (leg/dock.py), its picture
  (r"B\d_dock|B_dock", "dock"),  # the dock: cradle, keepers, arm, wall plate, pin sleeves, and its pictures
  (r"N\d+_head|N_face", "head"),  # the face (head/face.py): shell, visor, panel retainer, back cap; its pictures
  (r"G[1-5][a-z]?_finger|G_finger", "hand/index-finger"),  # the first finger (hand/finger.py) and its pictures
  (r"G([6-9]|10)[a-z]?_finger", "test-rigs/finger-stand"),  # its bench stand: palm block, spool, base, thumb, bar
]
RIGHT = re.compile(r"([A-Z]\d+[A-Za-z]*?)R_")  # H1R_..., T4DR_..., D9aR_...
BOTH_SIDES = re.compile(r"P\d+R?_")  # parts whose left and right twins share one folder (the pelvis)

TITLES = {  # folder -> heading of its README
  "": "Everything to print",
  "hip": "Hip", "hip/left": "Left hip", "hip/right": "Right hip",
  "leg": "Leg (thigh, shin, ankle, foot)", "leg/left": "Left leg (leg D)", "leg/right": "Right leg",
  "pelvis": "Pelvis",
  "pelvis/leash-sensor": "Leash sensor: SHELVED 2026-12-25, don't print (a load-cell swivel on the pelvis's side; in the sim it "
                         "added nothing to the walk, docs/LEASH_SENSOR.md)",
  "hand": "Hand",
  "dock": "Dock (where the robot parks, powered off, and hangs to walk in the air; its pins' bracket P10 is in pelvis/)",
  "dock/free-stand": "Dock, free stand (the printed joints of its pre-cut 2040 aluminium frame)",
  "head": "Head (the face: an LED panel's eyes behind a printed visor; the eyes' firmware is in face/)",
  "hand/index-finger": "Index finger (the first finger: G1-G5; its bench stand is test-rigs/finger-stand)",
  "test-rigs/finger-stand": "Finger stand (the first finger on an MG996R, gripping a 30 mm bar like a leash handle)",
  "test-pieces": "Test pieces (fit coupons, printed bolts and stand-ins)",
  "test-rigs": "Test rigs (bench fixtures, not part of the robot)",
  "test-rigs/motor-module": "Motor module (one motor on the bench with a lever arm and scale)",
  "test-rigs/knee-test": "Knee test (the first two-piece knee)",
  "test-rigs/hip-stand": "Hip stand (holds one hip in the vise)",
  "test-rigs/leg-rig": "Leg rig (the first thigh on the vise rig)",
  "electronics": "Electronics (Jetson case, fan shroud)",
  "rover": "Rover (the wheeled base for the Layer 3 work: rover/)",
  "checks": "Build check reports",
}


def folder_for(name: str) -> str:
  """prints/ sub-folder for a file (its name without the extension)."""
  m = None if BOTH_SIDES.match(name) else RIGHT.match(name)
  if m:
    left = folder_for(m[1] + "_" + name[m.end():])
    if not left.endswith("/left"):
      raise ValueError(f"{name}: a right-hand part whose left part ({left}) has no left/right folder")
    return left[: -len("left")] + "right"
  for pattern, folder in RULES:
    if re.match(pattern, name):
      return folder
  raise ValueError(f"{name}: no prints/ folder for it: add a rule to humanoid_cad/folders.py")


def place(src_dir, prints=None) -> list[str]:
  """Move every file in src_dir to its prints/ folder (overwriting); returns their paths relative to prints/."""
  import shutil
  from pathlib import Path

  from humanoid_cad.paths import PRINTS

  prints = Path(prints or PRINTS)
  out = []
  for f in sorted(Path(src_dir).iterdir()):
    if f.is_file():
      rel = Path(folder_for(f.stem)) / f.name
      (prints / rel.parent).mkdir(parents=True, exist_ok=True)
      shutil.move(str(f), prints / rel)
      out.append(rel.as_posix())
  return out
