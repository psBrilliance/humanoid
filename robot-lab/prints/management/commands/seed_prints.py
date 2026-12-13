"""Sync parts from the CAD build, then record what was printed up to 2026-11-23
(docs/FITLOG.md and the bench sessions) and the parts still to design. Idempotent:
a part that already has print history is left alone."""

import datetime as dt

from django.core.management.base import BaseCommand
from django.utils import timezone

from prints import cad
from prints.models import Hardware, Part, PartHardware, PrintJob


def day(s: str) -> dt.datetime:
  return timezone.make_aware(dt.datetime.fromisoformat(s + " 12:00"))


# code -> (status, qty_done, [(date, qty, result, filament, notes)], priority, blocked_by, notes)
DONE = {
  "C1_tolerance_coupon": ("printed", 1, [("2026-11-20", 1, "ok", "PLA", "Board 119.6 x 91.8 (0.3% small, no correction).")], 90,
                          "", "Hole ladders done: M3 3.4, M4 4.4. Insert ladders (M2.5/M3/M4) still to test when the inserts arrive; 608 and centring-post ladders untested."),
  "C2_rear_ring_PLA": ("printed", 1, [("2026-11-20", 1, "ok", "PLA", "Holes line up; XT30 notch clears.")], 90, "", ""),
  "C2_rear_ring_ABS": ("printed", 1, [("2026-11-22", 1, "ok", "ABS", "Fits; bent when pulled warm, not a shrink measurement.")], 90, "", ""),
  "C3_front_ring_43.2": ("printed", 1, [("2026-11-20", 1, "ok", "PLA", "'Perfect' on the spigot: chosen bore.")], 90, "", ""),
  "C3_front_ring_43.4": ("printed", 1, [("2026-11-20", 1, "ok", "PLA", "")], 90, "", ""),
  "C3_front_ring_43.6": ("printed", 1, [("2026-11-20", 1, "ok", "PLA", "")], 90, "", ""),
  "C4_output_disc": ("printed", 1, [("2026-11-20", 1, "ok", "PLA", "Slight wobble on the centring bump (11.8 of 12.3); M4s start by hand.")], 90, "", ""),
  "S1_motor_seat": ("fitted", 1, [("2026-11-22", 1, "ok", "ABS", "Flange 110.0 of 110.0: 0.5% ABS correction confirmed. Motor + 5 M3x12 fit first time.")], 90, "",
                    "Holds M01 in the vice (flange clamped)."),
  "A1_lever_arm": ("fitted", 1, [("2026-11-23", 1, "ok", "PETG", "On M01 with 6 x M4. Used for the hook-scale and 8 N*m heat tests.")], 90, "",
                   "Sits on the motor's output, which reached ~63 C on the 8 N*m test: fine for PETG (softens ~80 C), but no long hot holds."),
  "T1_motor_tile": ("printing", 0, [], 10, "",
                    "The builder 2026-11-23: finishing 'the base' overnight (confirm it's this one). Its M4 insert holes are 5.6 mm: check them with the C1 insert ladder before melting inserts in."),
  "A2_scale_anchor": ("todo", 0, [], 20, "",
                      "Replaces the wire tie-off, which stretched ~2 cm at 6-8 N*m. Bolts to T1 (2 inserts)."),
  "A3_stop_post": ("todo", 0, [], 30, "", "Safety stops for the arm; bolt to T1."),
  "A3_stop_pad": ("todo", 0, [], 30, "",
                  "TPU. CONFIRM: the TPU plate on 11-23 looked like 2 of these + 1 foot. If they came out OK, log them as printed."),
  "K3_tpu_foot": ("todo", 0, [], 40, "",
                  "TPU 95A (SUNLU), 4 per tile. CONFIRM: 1 test foot printed 11-23 ('soft as butter') - log it if it's good."),
  "K3_cable_clip": ("todo", 0, [], 60, "", ""),
  "K3_joining_strip": ("todo", 0, [], 70, "Power and control tiles (not designed yet)", "Only needed once there's a second tile."),
}

# Planned parts with no CAD yet.
PLANNED = [
  ("L4_knee_test", "Single knee joint fit test (thigh stub + shin clevis + 608 idler)", "test-rigs/knee-test", "ABS", 1, 15,
   "608-2RS bearings and M6 shoulder bolts", "First real leg print: checks clevis clearance, idler alignment and XT30 cable room over the knee range."),
  ("L2_leg_brackets", "Leg brackets, size C (12 joints, both legs)", "leg/left", "ABS", 1, 25, "Knee test (L4)",
   "Detailed brackets for the chosen long-leg layout; one row per part once the CAD exists."),
  ("P1_power_tile", "Power tile + PSU corner clamps", "test-rigs/motor-module", "PLA", 1, 80, "", "Bench rig, power module (CAD not built yet)."),
  ("P2_mains_guard", "Mains terminal guard (clear)", "test-rigs/motor-module", "PETG", 1, 80, "", "Finger guard over L/N/earth."),
  ("P3_strain_reliefs", "Mains cord + DC lead strain reliefs", "test-rigs/motor-module", "PETG", 2, 80, "", ""),
  ("K1_control_tile", "Control tile (Pi standoffs)", "test-rigs/motor-module", "PLA", 1, 80, "", ""),
  ("K2_adapter_cradle", "USB-CAN adapter cradle", "test-rigs/motor-module", "PLA", 1, 80, "", "DIP window, terminals facing the motor tile."),
]


# Hardware catalogue: name -> (kind, stock, notes)
HARDWARE = {
  "M3x12 socket head": ("screw", "have", "used on S1"),
  "M4x16 socket head": ("screw", "have", "used on A1"),
  "M4 washer": ("washer", "unknown", ""),
  "M4x12 socket head": ("screw", "unknown", "check the M2-M5 assortment"),
  "M4x10 socket head": ("screw", "unknown", ""),
  "M4x8 socket head": ("screw", "unknown", ""),
  "M4 heat-set insert": ("insert", "ordered", "arriving 2026-11-24; test sizes on the C1 board first"),
  "M6x40 bolt + nut": ("bolt", "unknown", "scale-hook pins"),
  "608-2RS bearing": ("bearing", "to_buy", "10-pack, ~$8"),
  "M6 shoulder bolt, 8 mm shoulder (ISO 7379)": ("pin", "to_buy", "idler axles"),
}
# part code -> [(item, per piece, purpose)]
USES = {
  "S1_motor_seat": [("M3x12 socket head", 5, "motor onto the seat, from below (5 of the 6 rear holes)"),
                    ("M4x12 socket head", 4, "seat onto the tile, into T1's inserts")],
  "A1_lever_arm": [("M4x16 socket head", 6, "arm onto the motor output (5.5 mm of thread)"),
                   ("M4 washer", 6, "under the arm screws"),
                   ("M6x40 bolt + nut", 1, "pin for the scale hook")],
  "A2_scale_anchor": [("M4x12 socket head", 2, "anchor onto the tile, through the slots"),
                      ("M6x40 bolt + nut", 1, "hook pin at arm height")],
  "A3_stop_post": [("M4x12 socket head", 2, "stop post onto the tile")],
  "T1_motor_tile": [("M4 heat-set insert", 10, "4 for the seat, 2 per stop post, 2 for the anchor position used")],
  "K3_joining_strip": [("M4x10 socket head", 2, "into the tiles' inserts")],
  "K3_cable_clip": [("M4x8 socket head", 1, "into any spare insert")],
  "L4_knee_test": [("608-2RS bearing", 1, "idler bearing opposite the motor"),
                   ("M6 shoulder bolt, 8 mm shoulder (ISO 7379)", 1, "idler axle")],
}
# Quality only where the builder said so: part code -> (quality 1-5, why)
QUALITY = {"S1_motor_seat": 5, "C3_front_ring_43.2": 5, "C2_rear_ring_PLA": 4, "C4_output_disc": 3}


class Command(BaseCommand):
  help = "Sync parts from prints/ and record the print history up to 2026-11-23 (idempotent)."

  def handle(self, *args, **opts):
    counts = cad.sync()
    self.stdout.write(f"CAD sync: {counts}")
    for code, (status, done, jobs, prio, blocked, notes) in DONE.items():
      part = Part.objects.filter(code=code).first()
      if part is None:
        self.stdout.write(f"  {code}: not in the CAD build, skipped")
        continue
      if part.jobs.exists():
        continue
      for when, q, result, filament, jnotes in jobs:
        PrintJob.objects.create(part=part, at=day(when), qty=q, result=result, filament=filament, notes=jnotes)
      part.status, part.qty_done, part.priority, part.blocked_by = status, done, prio, blocked
      if notes and not part.notes:
        part.notes = notes
      part.save()
    for code, name, stage, mat, qty, prio, blocked, notes in PLANNED:
      Part.objects.get_or_create(code=code, defaults=dict(name=name, stage=stage, material=mat, qty=qty, status="design",
                                                          priority=prio, blocked_by=blocked, notes=notes))
    for name, (kind, stock, notes) in HARDWARE.items():
      Hardware.objects.get_or_create(name=name, defaults=dict(kind=kind, stock=stock, notes=notes))
    for code, lines in USES.items():
      part = Part.objects.filter(code=code).first()
      if part is None:
        continue
      for name, qty, purpose in lines:
        PartHardware.objects.get_or_create(part=part, item=Hardware.objects.get(name=name), purpose=purpose,
                                           defaults=dict(qty=qty))
    for job in PrintJob.objects.select_related("part").filter(material=""):
      job.material = job.part.material
      job.filament = job.filament if job.filament not in ("PLA", "PETG", "ABS", "TPU") else ""
      job.quality = job.quality or QUALITY.get(job.part.code)
      job.save()
    self.stdout.write(f"parts: {Part.objects.count()}, print jobs: {PrintJob.objects.count()}, "
                      f"hardware: {Hardware.objects.count()} items, {PartHardware.objects.count()} part links")
