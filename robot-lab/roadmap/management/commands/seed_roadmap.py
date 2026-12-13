"""The game-plan skeleton (phases + steps) and the BOM, as of 2026-11-24. Idempotent:
existing phases/steps/items (matched by key/title/name) are left as they are, so edits made
in the app survive a re-run."""

import datetime as dt
from decimal import Decimal

from django.core.management.base import BaseCommand

from roadmap.models import BomItem, Phase, Step


def d(s):
  return dt.date.fromisoformat(s) if s else None


# key, title, status, started, finished, goal, [(title, status, done_on, detail, link)]
PLAN = [
  ("research", "Research & direction", "done", "2026-11-16", "2026-11-23",
   "Decide what to build and how, cheaply, before buying.", [
     ("Research report on the build decisions", "done", "2026-11-16", "", ""),
     ("Plan: small prototype first", "done", "2026-11-16", "", "PLAN.md"),
     ("Actuator: DIY 5010 + printed cycloidal too weak in sim, switched to ROBSTRIDE 01", "done", "2026-11-20", "", "PLAN.md"),
     ("12 joints, 6 per leg (ankle roll kept for leash tugs)", "done", "2026-11-22", "", "docs/LEG_DESIGN.md"),
     ("Control: gamepad first; vision later on a Jetson Orin Nano Super", "done", "2026-11-23", "", "PLAN.md"),
   ]),
  ("sim", "Simulation & walking brain", "doing", "2026-11-16", None,
   "A walking policy in simulation that matches the real robot and survives shoves.", [
     ("mjlab + PPO training on the RTX 4060 Ti", "done", "2026-11-17", "", ""),
     ("Gait clock: real steps instead of a shuffle", "done", "2026-11-19", "", ""),
     ("Fine-tunes: smoothness and left/right symmetry", "done", "2026-11-20", "", ""),
     ("Torque budget against the ROBSTRIDE 01 limits", "done", "2026-11-20", "", ""),
     ("Real-size legs + leg-length study: long legs (C) chosen", "done", "2026-11-22", "", "docs/LEG_DESIGN.md"),
     ("Gait2-C: current best walk", "done", "2026-11-22", "", ""),
     ("Fine-tune with the measured motor (Gait4-C)", "doing", None, "armature 0.010, per-motor friction 0.10-0.20",
      "sim/logs/console/compare_gait4_C.txt"),
     ("Real part masses from the leg CAD, retrain", "later", None, "", ""),
     ("Battery and electronics mass in the torso", "later", None, "", ""),
     ("Shove / leash-tug robustness check", "later", None, "", ""),
     ("Export the policy and run it on the robot computer", "later", None, "", ""),
   ]),
  ("coupons", "Fit-test prints", "doing", "2026-11-20", None,
   "Know how this printer's holes, fits and ABS shrink come out before printing real parts.", [
     ("Coupons C1-C4 printed and measured", "done", "2026-11-20", "", "/prints/"),
     ("Motor screw depths and spigot fit confirmed", "done", "2026-11-22", "", "docs/FITLOG.md"),
     ("ABS confirmed for motor parts (0.5% shrink correction)", "done", "2026-11-22", "", "docs/FITLOG.md"),
     ("TPU: first plate failed after layer 1; find the cause and reprint", "doing", None, "", "/prints/"),
     ("Heat-set insert sizes on the C1 board", "next", None, "inserts arrive 2026-11-24", "/prints/"),
   ]),
  ("bench", "Motor bench test", "doing", "2026-11-20", None,
   "Prove one real RS01 matches the simulator: talks, moves, is strong enough, heat is OK.", [
     ("Wiring, power-up, first light on CAN", "done", "2026-11-23", "", "pi/README.md"),
     ("First motion + CAN safety timeout proven", "done", "2026-11-23", "", "/motors/"),
     ("Sim-level stiffness + system ID (friction, inertia, latency)", "done", "2026-11-23", "", "/motors/"),
     ("Strength against the hook scale: within ~1%", "done", "2026-11-23", "", "/motors/"),
     ("Heat: 6 N*m for 2 min, 8 N*m for 4 min", "done", "2026-11-23", "", "/motors/"),
     ("Robot Lab app: motors, tests, prints, plan, BOM", "done", "2026-11-23", "", "/motors/"),
     ("Bench rig prints: seat, arm, scale anchor, stop posts", "done", "2026-11-23", "", "/prints/"),
     ("Motor tile + inserts, rig assembled on the tile", "doing", None, "", "/prints/"),
     ("Long heat run to a steady temperature", "later", None, "", ""),
   ]),
  ("intake", "All 12 motors checked in", "next", None, None,
   "Every motor labelled M01-M12, on its own CAN id, and passing the checks.", [
     ("11 motors arrive", "next", None, "2026-11-24", ""),
     ("First set-id on M01 (127 -> 1), power-cycle to confirm it sticks", "next", None, "", "/motors/"),
     ("Register and check M02-M12 (status, swing, spin)", "next", None, "one new motor on the bus at a time", "/intake/"),
     ("Label each motor", "next", None, "", ""),
     ("Compare the 12 motors' friction and torque", "later", None, "", "/motors/"),
   ]),
  ("leg", "One real leg", "later", None, None,
   "One printed leg with 6 motors moving on a stand, matching the simulator's leg.", [
     ("Single knee joint fit test (bearings + shoulder bolts to buy)", "next", None, "", "/prints/"),
     ("Detailed leg brackets, size C", "later", None, "", "docs/LEG_DESIGN.md"),
     ("Power-up calibration: stand or hard stops for the +-23 deg encoder window", "later", None, "", "docs/LEG_DESIGN.md"),
     ("Real masses from the CAD into the sim, retrain", "later", None, "", ""),
     ("Leg on a stand: all 6 joints moving, limits checked", "later", None, "", ""),
     ("Second leg", "later", None, "", ""),
   ]),
  ("electronics", "Robot electronics & power", "later", None, None,
   "Everything the robot carries: computer, power, wiring, safety.", [
     ("Measure bench power draw, choose the battery", "later", None, "", "/plan/bom/"),
     ("Jetson Orin Nano Super as the robot computer (replaces the Pi on the robot)", "later", None,
      "Pi 3B stays as the bench computer", "/plan/bom/"),
     ("DC-DC for the Jetson, main fuse, power switch, e-stop", "later", None, "", "/plan/bom/"),
     ("CAN wiring for 12 motors (one bus, or one per leg)", "later", None, "", ""),
     ("IMU (balance sensor)", "later", None, "", "/plan/bom/"),
   ]),
  ("control", "Robot program & gamepad", "later", None, None,
   "The robot software: limp / stand / walk / e-stop, driven by a gamepad.", [
     ("Drive the simulated robot with the real gamepad", "later", None, "", ""),
     ("Robot program: modes, e-stop, motor watchdog", "later", None, "", ""),
     ("IMU + walking policy at 50 Hz on the robot computer", "later", None, "", ""),
     ("Check the power-up pose before enabling motors", "later", None, "", ""),
   ]),
  ("walking", "Body & first steps", "later", None, None,
   "Two legs and a torso standing and stepping on the gamepad, in a harness first.", [
     ("Pelvis, torso and battery mount", "later", None, "", ""),
     ("Harness or gantry for safe falls", "later", None, "", ""),
     ("Stand and balance", "later", None, "", ""),
     ("First steps on the gamepad", "later", None, "", ""),
     ("Walk around the house", "later", None, "", ""),
   ]),
  ("dogwalk", "Dog-walking robot", "later", None, None,
   "Walks the dog outdoors and stays upright when the leash pulls.", [
     ("Leash attachment point and tug tests", "later", None, "", ""),
     ("Outdoors on flat ground", "later", None, "", ""),
     ("Battery runtime for a real walk", "later", None, "", ""),
     ("Walk the dog", "later", None, "", ""),
   ]),
  ("vision", "Vision & autonomy", "later", None, None,
   "See and avoid obstacles; later follow a person or a route.", [
     ("Depth camera on the Jetson", "later", None, "", "/plan/bom/"),
     ("Obstacle awareness while walking", "later", None, "", ""),
     ("Follow a person / navigate a route", "later", None, "", ""),
   ]),
  ("stairs", "Stairs & rough ground", "later", None, None,
   "Uneven ground and stairs: trained in sim, then for real.", [
     ("Terrain training in sim", "later", None, "", ""),
     ("Stairs in sim", "later", None, "", ""),
     ("Real stairs", "later", None, "", ""),
   ]),
  ("look", "Look & personality", "later", None, None,
   "Covers, head and face; speech later.", [
     ("Body covers / shell styling", "later", None, "", ""),
     ("Head and face", "later", None, "", ""),
     ("Speech", "later", None, "", ""),
   ]),
]

# phase key, name, category, qty, unit cost, estimate?, status, role, vendor, ordered_on, notes
BOM = [
  ("bench", "ROBSTRIDE 01 actuator (M01, the bench motor)", "actuator", 1, "135", True, "have",
   "bench tests; becomes a leg joint", "Amazon", "2026-11-20", "~$135 each (PLAN.md)."),
  ("bench", "RobStride USB-CAN adapter + 24 V 600 W PSU + 50 kg hook scale", "electronics", 1, "80", True, "have",
   "bench: Pi <-> motor, power, torque check", "", "2026-11-20", "Bench set was about $215 including the motor."),
  ("bench", "Spade connector kit + ratcheting crimper", "tools", 1, "35", True, "have", "bench wiring", "", None, ""),
  ("bench", "Raspberry Pi 3B (bench computer)", "compute", 1, None, False, "have",
   "runs the bench tools; stays on the bench when the Jetson goes on the robot", "", None, "Already owned."),
  ("bench", "M2-M5 screw assortment", "mechanical", 1, None, False, "have", "", "", None, "Already owned. Per-part needs: Prints > Hardware."),
  ("coupons", "M4 heat-set inserts (kit)", "mechanical", 1, None, False, "ordered", "tile and bracket threads", "",
   None, "Arriving 2026-11-24. Test sizes on the C1 board first."),
  ("coupons", "Filament: PLA, PETG, ABS (HatchBox), TPU (SUNLU 95A)", "material", 1, None, False, "have", "", "", None,
   "Already owned. TPU needs drying before use."),
  ("intake", "ROBSTRIDE 01 actuators (M02-M12)", "actuator", 11, "135", True, "ordered", "the other 11 leg joints",
   "Amazon", "2026-11-20", "Arriving 2026-11-24. PLAN.md estimate ~$1,485 for 11."),
  ("leg", "608-2RS bearings (10-pack)", "mechanical", 1, "8", True, "to_buy", "idler bearing opposite each motor", "", None,
   "First one for the knee test."),
  ("leg", "M6 shoulder bolts, 8 mm shoulder (ISO 7379)", "mechanical", 2, "2.50", True, "to_buy", "idler axles", "", None,
   "More once the full leg is designed."),
  ("leg", "6808-2RS bearings", "mechanical", 2, None, False, "maybe", "hip yaw bearing", "", None, "Hip design not final."),
  ("electronics", "NVIDIA Jetson Orin Nano Super Developer Kit (8 GB)", "compute", 1, "399", False, "to_buy",
   "robot computer: replaces the Pi on the robot; walking now, vision later", "", None,
   "Decision 2026-11-23. Upgrade path: Orin NX 16 GB module on the same carrier. Needs <= 25 W, NVMe, USB 3, a DC-DC."),
  ("electronics", "NVMe SSD 256-512 GB (for the Jetson)", "compute", 1, "35", True, "to_buy", "Jetson storage", "", None, ""),
  ("electronics", "DC-DC converter: battery to the Jetson", "power", 1, "20", True, "to_buy", "Jetson power from the battery", "", None, ""),
  ("electronics", "Battery pack (24 V class)", "power", 1, None, False, "to_buy", "robot power", "", None,
   "Choose after measuring the bench power draw."),
  ("electronics", "Main fuse, power switch, e-stop", "power", 1, "30", True, "to_buy", "safety", "", None, ""),
  ("electronics", "XT30 (2+2) leads / extensions", "electronics", 12, "3.30", True, "to_buy", "motor power + CAN", "", None, ""),
  ("electronics", "Second USB-CAN adapter (one bus per leg)", "electronics", 1, None, False, "maybe", "", "", None,
   "One bus is probably enough at 50 Hz; decide with the robot program."),
  ("control", "IMU breakout (BNO085-class)", "sensor", 1, "25", True, "to_buy", "balance: gravity direction + gyro", "", None,
   "Check the Elegoo kit for a GY-521 (MPU-6050) to start with."),
  ("control", "Gamepad (Xbox / PlayStation)", "sensor", 1, None, False, "maybe", "driving the robot", "", None, "Only if not owned."),
  ("vision", "Depth camera (OAK-D Lite or RealSense)", "sensor", 1, "150", True, "maybe", "obstacles, later navigation", "", None, ""),
  ("vision", "Jetson Orin NX 16 GB module (upgrade)", "compute", 1, "999", False, "maybe", "more memory for vision models",
   "", None, "Only if vision needs it; same carrier board."),
]


class Command(BaseCommand):
  help = "Create the game-plan skeleton and BOM (idempotent; never overwrites edits)."

  def handle(self, *args, **opts):
    for i, (key, title, status, started, finished, goal, steps) in enumerate(PLAN, 1):
      phase, created = Phase.objects.get_or_create(key=key, defaults=dict(
        order=i, title=title, status=status, started=d(started), finished=d(finished), goal=goal))
      for j, (stitle, sstatus, done_on, detail, link) in enumerate(steps, 1):
        Step.objects.get_or_create(phase=phase, title=stitle, defaults=dict(
          order=j, status=sstatus, done_on=d(done_on), detail=detail, link=link))
    phases = {p.key: p for p in Phase.objects.all()}
    for key, name, cat, qty, cost, est, status, role, vendor, ordered, notes in BOM:
      BomItem.objects.get_or_create(name=name, defaults=dict(
        phase=phases.get(key), category=cat, qty=qty, unit_cost=Decimal(cost) if cost else None, estimate=est,
        status=status, role=role, vendor=vendor, ordered_on=d(ordered), notes=notes))
    self.stdout.write(f"phases {Phase.objects.count()}, steps {Step.objects.count()}, BOM items {BomItem.objects.count()}")
