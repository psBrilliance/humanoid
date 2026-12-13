"""2026-12-12 reorganisation: a part's "stage" becomes its folder under prints/ (hip/left, leg/right, test-pieces, ...).
The mapping is a frozen copy of cad/src/humanoid_cad/folders.py's rules on that day."""

import re

from django.db import migrations, models

RULES = [
  (r"(S1_motor_seat|T1_motor_tile|A\d+_|K\d+_|P\d+_)", "test-rigs/motor-module"),
  (r"(X\d+_|F1_)", "electronics"),
  (r"H(8|9|10|12)_", "test-rigs/hip-stand"),
  (r"H\d+_", "hip/left"),
  (r"(C\d+[a-z]?_|D(12|13|14|17|18|19|20)_)", "test-pieces"),
  (r"T4_", "test-rigs/leg-rig"),
  (r"(T\d+D?_|D\d+[ab]?_|S\d_shin|L2_leg_brackets)", "leg/left"),
  (r"L4", "test-rigs/knee-test"),
]
RIGHT = re.compile(r"([A-Z]\d+[A-Za-z]*?)R_")
OLD = {"coupons": "test-pieces", "bench": "test-rigs/motor-module", "leg": "test-rigs/knee-test", "l2": "leg/left",
       "hip": "hip/left", "right": "leg/right", "robot": "robot"}
BACK = {"test-pieces": "coupons", "test-rigs/motor-module": "bench", "electronics": "bench", "test-rigs/knee-test": "leg",
        "leg/left": "l2", "test-rigs/leg-rig": "l2", "hip/left": "hip", "test-rigs/hip-stand": "hip", "hip/right": "right",
        "leg/right": "right", "robot": "robot", "pelvis": "robot"}


def folder(code: str, old: str) -> str:
  m = RIGHT.match(code)
  if m:
    left = folder(m[1] + "_" + code[m.end():], "")
    return left[: -len("left")] + "right" if left.endswith("/left") else OLD.get(old, "robot")
  for pattern, f in RULES:
    if re.match(pattern, code):
      return f
  return OLD.get(old, "robot")


def forwards(apps, schema_editor):
  Part = apps.get_model("prints", "Part")
  for p in Part.objects.all():
    p.stage = folder(p.code, p.stage)
    p.save(update_fields=["stage"])


def backwards(apps, schema_editor):
  Part = apps.get_model("prints", "Part")
  for p in Part.objects.all():
    p.stage = BACK.get(p.stage, "robot")
    p.save(update_fields=["stage"])


class Migration(migrations.Migration):
  dependencies = [("prints", "0005_right_leg_stage")]

  operations = [
    migrations.AlterField(
      model_name="part", name="stage",
      field=models.CharField("folder", max_length=40, default="test-pieces", help_text="its folder under prints/",
                             choices=[
                               ("hip/left", "Hip · left"), ("hip/right", "Hip · right"),
                               ("leg/left", "Leg · left (leg D)"), ("leg/right", "Leg · right"),
                               ("pelvis", "Pelvis"), ("robot", "Rest of the robot"),
                               ("test-pieces", "Test pieces"),
                               ("test-rigs/motor-module", "Test rig · motor module"),
                               ("test-rigs/knee-test", "Test rig · knee test"),
                               ("test-rigs/hip-stand", "Test rig · hip stand"),
                               ("test-rigs/leg-rig", "Test rig · leg rig"),
                               ("electronics", "Electronics"),
                             ])),
    migrations.RunPython(forwards, backwards),
  ]
