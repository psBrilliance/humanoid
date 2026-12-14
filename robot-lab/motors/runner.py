"""Running bench commands on the Pi.

Every test is a `Kind`: which tool and subcommand, its settings (with the same
limits the tool enforces, so bad values are caught before anything moves), and
whether it moves the motor. A `Run` row is created, then a detached worker
(`manage.py execute_run <id>`) runs it over SSH, streams the output into the row,
reads the tool's final `RESULT {json}` line and copies the CSV log back.

One run at a time: one USB-CAN adapter (the serial AT one, or settings.PI_CAN's SocketCAN interface) for the bench.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import shlex
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Any

from django.conf import settings
from django.utils import timezone

from .models import Motor, Run

AT, MOVE = "robstride_at.py", "robstride_move.py"
SCALE_TORQUE_CAP = 8.5  # robstride_move.py SCALE_TORQUE_CAP
SOAK_TORQUE_CAP, SOAK_MINUTES_CAP = 6.0, 60.0  # robstride_move.py: the continuous rating, at most an hour


@dataclass
class P:
  """One setting of a test, shown as a form field."""

  name: str
  label: str
  kind: str  # "float" | "int" | "str" | "choice" | "bool"
  default: Any
  lo: float | None = None
  hi: float | None = None
  choices: tuple = ()
  help: str = ""
  flag: str | None = None  # CLI flag; None = --name with dashes; "" = not passed (info only)
  scale: float = 1.0  # multiply before passing (degrees -> radians)


@dataclass
class Kind:
  key: str
  label: str
  tool: str
  sub: str
  help: str
  params: list[P] = field(default_factory=list)
  needs_motor: bool = True
  moves: bool = False
  confirm: str = ""  # a checkbox the user must tick (what must be true on the bench)
  csv: bool = False
  ticks: int | None = None  # canTimeout written by the move tool (20000 = 1 s)
  short: str = ""  # one line for the motor page's test list (TEST_INFO)
  version: int = 1  # bumped whenever what the test does changes; each run records it (TEST_INFO)


ARM_INFO = P("arm_attached", "Lever arm is on the output", "bool", False, flag="",
             help="Recorded with the run (it changes friction/inertia results); not sent to the tool.")

KINDS: dict[str, Kind] = {k.key: k for k in [
  Kind("status", "Status", AT, "status",
       "Read-only: supply voltage, position, limits, temperature and fault flags.", params=[]),
  Kind("wiggle", "Swing", MOVE, "wiggle",
       "Slow swing out and back each way. The first motion check for a new motor.",
       params=[
         P("amp_deg", "Swing (deg each way)", "float", 10.0, 1, 57, help="cap 57 deg (1 rad)", flag="--amp",
           scale=math.pi / 180),
         P("period", "Seconds per out-and-back", "float", 4.0, 2, 20),
         P("kp", "Stiffness kp", "float", 20.0, 0, 150, help="N*m/rad; sim is ~140"),
         P("kd", "Damping kd", "float", 0.5, 0, 3),
         ARM_INFO,
       ], moves=True, csv=True, ticks=4000),
  Kind("spin", "Spin", MOVE, "spin",
       "Continuous spin at a set speed. Unloaded motors only.",
       params=[
         P("rpm", "Speed (rpm)", "float", 30.0, -31, 31, help="negative = reverse; cap ~31 rpm"),
         P("seconds", "Hold time (s)", "float", 30.0, 1, 60),
       ], moves=True, confirm="Nothing is attached to the output (no lever arm), and nothing can catch on it.",
       csv=True, ticks=4000),
  Kind("scale", "Strength (hook scale)", MOVE, "scale",
       "Pulls the lever arm against the hook scale in torque steps; optional long hold on the last step (heat test).",
       params=[
         P("levels", "Torque steps (N*m)", "str", "1,2,3,4,5,6", help=f"comma-separated, each <= {SCALE_TORQUE_CAP}"),
         P("hold", "Seconds per step", "float", 6.0, 1, 30),
         P("last_hold", "Last step hold (s, 0 = same)", "float", 0.0, 0, 300, flag="--last-hold",
           help="heat test: e.g. 120; ends early but gently at 57 C"),
         P("dir", "Pull direction", "choice", "+1", choices=(("+1", "+1 clockwise (the builder's view)"), ("-1", "-1 counter-clockwise"),
                                                              ("auto", "auto (feel for the line both ways)"))),
         P("search", "Search for the line (deg)", "float", 11.5, 1, 45, help="how far the arm may turn to take up slack"),
         P("arm", "Scale hole", "choice", "0.10", choices=(("0.05", "50 mm (inner)"), ("0.10", "100 mm (middle)"),
                                                            ("0.15", "150 mm (outer)"))),
       ], moves=True, confirm="Lever arm on, scale hooked on the chosen hole, line straight and not pulling, room for the arm to swing.",
       csv=True, ticks=4000),
  Kind("soak", "Heat soak (stop post)", MOVE, "soak",
       "Presses the lever arm on a stop post at one torque for up to an hour and logs the temperature until it "
       "levels off. Ends early but gently at 57 C.",
       params=[
         P("torque", "Torque (N*m)", "float", 3.5, 0.5, SOAK_TORQUE_CAP,
           help="3.5 is about the hardest-working walking motor; 6 is the continuous rating"),
         P("minutes", "Minutes", "float", 30.0, 1, SOAK_MINUTES_CAP, help="the temperature levels off in roughly 30-45 min"),
         P("dir", "Press direction", "choice", "auto", choices=(("auto", "auto (feel for the post both ways)"),
                                                                ("+1", "+1 clockwise (the builder's view)"), ("-1", "-1 counter-clockwise"))),
         P("search", "Search for the post (deg)", "float", 11.5, 1, 45, help="how far the arm may turn to reach the post"),
       ], moves=True,
       confirm="Lever arm on and resting against a stop post's pad, nothing else in its path, and you'll stay nearby while it runs.",
       csv=True, ticks=4000),
  Kind("knee-swing", "Knee swing (knee test / rig knee)", MOVE, "knee-swing",
       "For a knee with the light L4c/L4d shin: the printed knee test (L4), or the 2-joint rig's knee (M03 in T3/T4, "
       "the hip motor off so the thigh just hangs). Not for the rig's hip (use the hip swing). Feels for both hard stops at a crawl (8.6 deg/s, pressing "
       "1 N*m at most, ~30 N on a stop block), checks the range against the CAD's 115 deg, then swings slowly between "
       "them, turning back short of each stop. Nothing swings if the range is off: that means something rubs or a stop "
       "is missing.",
       params=[
         P("speed_deg", "Swing speed (deg/s)", "float", 30.0, 5, 57, flag="--speed", scale=math.pi / 180,
           help="cap 57 deg/s (1 rad/s); 30 takes ~3.5 s from end to end"),
         P("margin_deg", "Turn back before each stop (deg)", "float", 8.0, 3, 20, flag="--margin", scale=math.pi / 180),
         P("cycles", "Round trips", "int", 3, 1, 10),
         P("kp", "Stiffness kp", "float", 20.0, 5, 50, help="N*m/rad; it aborts above 1.5 N*m in the swing (needs ~0.5)"),
         P("bolt", "Axle bolt", "choice", "printed", flag="", choices=(("printed", "printed (L4e) + printed nut"),
                                                                        ("real", "real shoulder bolt + nylock"))),
       ], moves=True,
       confirm="Knee clamped in the vice by the beam's top 20 mm, axle bolt and nut in, the shin swings freely by hand "
               "between the stops, the motor lead is clear of the shin, nothing else within its swing, and your hand "
               "is near the power switch.",
       csv=True, ticks=4000),
  Kind("hip-swing", "Hip swing (2-joint rig)", MOVE, "hip-swing",
       "For the hip motor of the 2-joint rig (M02 in L4a, carrying the thigh T1-T4, the knee motor and the L4c/L4d "
       "stub). Like the knee swing, but the leg is heavy (~1.1 N*m to hold it level): it finds the stops by a sudden "
       "rise in torque (not a level, so the weight doesn't read as a stop), learns the leg's weight on the way, carries "
       "it while swinging (the 1.5 N*m abort counts only what goes beyond the weight), parks where the leg hangs "
       "(or sets it down on a stop if it hangs past one) before letting go, and lowers the leg there after an abort instead of dropping it (not after STOP: that "
       "switches off at once). Nothing swings if the range is off, the weight is over 2.5 N*m, or the weight model "
       "doesn't fit (something drags part of the way). The knee motor stays off: the stub just hangs.",
       params=[
         P("speed_deg", "Swing speed (deg/s)", "float", 20.0, 5, 57, flag="--speed", scale=math.pi / 180,
           help="cap 57 deg/s (1 rad/s); 20 takes ~5 s from end to end"),
         P("margin_deg", "Turn back before each stop (deg)", "float", 8.0, 3, 20, flag="--margin", scale=math.pi / 180),
         P("cycles", "Round trips", "int", 3, 1, 10),
         P("kp", "Stiffness kp", "float", 20.0, 5, 50, help="N*m/rad; aborts above 1.5 N*m beyond the weight (needs ~0.8)"),
       ], moves=True,
       confirm="L4a clamped in the vice by its top 20 mm with the leg hanging over the bench edge (~30 cm clear below, room "
               "to swing forward past level), real shoulder bolts + nuts in both joints, the thigh swings freely by hand "
               "between L4b's stops, the knee motor (M03) unpowered or disabled, its cable looped loosely at the hip, "
               "nothing else within the swing, and your hand is near the power switch.",
       csv=True, ticks=4000),
  Kind("leg-walk", "Walk in the air (leg D on the rig: hip + knee)", MOVE, "leg-walk",
       "Run from the HIP motor's page (M02); the knee motor (M03) is the other one on the bus. Leg D's real shin, foot "
       "and both ankle motors hang from the knee; the ankle motors stay OFF (the foot hangs loose on its rods). The hip "
       "and knee follow one stride of the sim's walk together, slowed down (about 1/8 speed: a stride takes ~7 s). The "
       "leg is too heavy for either motor to let go while the other moves, so BOTH stay on from start to end: 1. both "
       "hold the leg where it hangs. 2. The knee (the hip holding) feels for its straight stop, then bends the shin 60 "
       "deg out and back at a crawl to learn its weight (~1.2 N*m level). 3. The knee holds the shin nearly straight "
       "while the hip feels for its straight stop and lifts the whole leg ~52 deg out and back to learn its weight "
       "(~5 N*m level); the knee's torque during that lift must match the shin's weight (checks both motors turn the "
       "same way). 4. Both walk (hip 12..38, knee 20..52 deg from straight), each fed the weight it carries at every "
       "point. 5. Both set the leg down where it hangs and switch off. Anything wrong (straying, pushing too hard, a "
       "joint not following, a weight that isn't leg D's) stops it, and both motors carry the leg back down before "
       "switching off (STOP, a fault or silence: off at once). Hip torque limit 8 N*m (the builder 2026-12-06), knee 4.",
       params=[
         P("knee_id", "Knee motor CAN id", "int", 3, 1, 126, help="the hip is this page's motor"),
         P("span", "How far the joints move", "choice", "walk", choices=(
           ("walk", "the walk's own angles (hip 12-38, knee 20-52 deg from straight)"),
           ("full", "the stride stretched to most of the range (hip 10-80, knee 5-90 deg)")),
           help="full: the weight lift goes to 90 deg (the leg level; the vice is ~100) and the foot swings up to about "
                "hip height, ~50 cm out; the joints move ~3x as far, so the top speed is lower"),
         P("slow", "Times slower than the sim's walk", "float", 8.0, 6, 30,
           help="6 is the fastest the bench limit allows (the knee's 4.7 rad/s kept under 0.8); 8 takes ~7 s per stride"),
         P("cycles", "Strides", "int", 2, 1, 10),
         P("kp", "Stiffness kp", "float", 20.0, 5, 50, help="N*m/rad for both motors in the walk"),
       ], moves=True,
       confirm="Leg D on the rig, the bus test passed (Scan shows CAN 2, 3, 4, 5; M04/M05 stay off). L4a clamped by its "
               "top 20 mm with the beam pointing UP, the whole leg hanging straight down over the bench edge with the foot "
               "clear of the floor; it lifts ~60 deg out (the foot ~45 cm out from the hip) and the shin folds the same way "
               "(nothing on that side: bench, vice handle, wall, cables); shoulder bolts + nuts in both joints; the ankle "
               "rods on; every cable looped at the knee and hip with slack and tied so it can't catch the foot; you've sent "
               "Claude a photo of this set-up; your hand near the power switch.",
       csv=True, ticks=4000),
  Kind("walk-ladder", "Walk in the air, faster and faster (leg D on the rig: hip + knee)", MOVE, "leg-walk",
       "Run from the HIP motor's page (M02). The same start as 'Walk in the air' (both on throughout; the knee then the "
       "hip find their straight stops and learn the weights they carry), then the stride at faster and faster speeds: a few "
       "strides at each, from 8x slower up to the sim's own speed (a stride in 0.86 s, the knee at 4.7 rad/s). The motors "
       "also get the torque to speed the leg up and slow it down. After each speed it checks how far the joints strayed "
       "and the torque beyond weight + acceleration, predicts the next speed, and stops climbing (gently, not an abort) "
       "if it would be too much. The usual aborts stay on for every stride.",
       params=[
         P("knee_id", "Knee motor CAN id", "int", 3, 1, 126, help="the hip is this page's motor"),
         P("span", "How far the joints move", "choice", "walk", choices=(
           ("walk", "the walk's own angles (hip 12-38, knee 20-52 deg from straight)"),
           ("full", "the stride stretched to most of the range (hip 10-80, knee 5-90 deg)")),
           help="full: the weight lift goes to 90 deg (the leg level; the vice is ~100) and the foot swings up to about "
                "hip height, ~50 cm out; the joints move ~3x as far, so the top speed is lower"),
         P("ladder", "Speeds (times slower than the sim's walk)", "str", "8,6,4,3,2,1.5,1",
           help="each no slower than the one before; 1 = the sim's real speed (for now the tool stops at 1.5: faster, "
                "the knee whips round quicker than the 50 Hz loop follows)"),
         P("cycles", "Strides at each speed", "int", 3, 1, 10),
         P("kp", "Stiffness kp", "float", 20.0, 5, 50, help="N*m/rad for both motors in the walk"),
       ], moves=True,
       confirm="Leg D on the rig and 'Walk in the air' done at 8x slower (Scan shows CAN 2, 3, 4, 5; M04/M05 stay off: "
               "the foot hangs loose on its rods and will swing). L4a clamped by its top 20 mm with the beam pointing UP, the "
               "leg hanging straight down over the bench edge, free to lift out (60 deg; 90 for full range, the foot then "
               "reaching about hip height ~50 cm out) with the shin folding the same way; shoulder bolts + nuts in both "
               "joints; every cable looped with slack and tied so it can't flail. A heavy leg swinging fast: keep clear of "
               "its whole sweep (and everyone else), your hand near the power switch.",
       csv=True, ticks=4000),
  Kind("leg-walk4", "Whole leg walking in the air (leg D: hip + knee + both ankle motors)", MOVE, "leg-walk4",
       "Run from the HIP motor's page (M02); the knee (M03) and both ankle motors (M04, M05) are the others. All four "
       "motors follow one stride of the sim's walk together, the foot included, slowed down (8x: a stride takes ~7 s). "
       "Powered only, hands off throughout (a test is by hand or powered, never both): 1. Every motor powered but LIMP: "
       "the ankle calibrated from a 'Move the foot by hand' recording (run that first; it learns where level is from the "
       "stops and checks the ankle's stride fits inside them; only while the power has stayed on and nothing else ran on "
       "M04/M05 since: checked, it refuses otherwise and nothing moves). "
       "2. It says HANDS OFF: step back; 5 s later all four switch on, hold the leg where it hangs, and the foot is taken to "
       "level (sole square to the shin) and held there. 3. As Walk in the air: the knee finds its straight stop and weighs "
       "the shin + foot, the hip finds its stop and lifts the whole leg ~52 deg out and back to weigh it. 4. All four "
       "walk: hip 12-38, knee 20-52 deg from straight, the foot pitching 10-21 deg toe-up and rolling -1..+4 deg relative "
       "to the shin, as the sim's leg does. 5. Foot back to level, the leg set down, all four soften and switch off. "
       "Sent in pairs (hip + knee, then the ankle motors) at 50 Hz: four messages back to back lose the 4th (runs 157 / "
       "159). Anything wrong stops it: the foot more than 5 deg off its path or an ankle motor over 1.5 N*m, the hip or "
       "knee straying or pushing too hard; the ankle motors switch off first (the foot hangs loose) and the hip and knee "
       "carry the leg back down. Hip torque limit 8 N*m, knee 4.",
       params=[
         P("knee_id", "Knee motor CAN id (M03)", "int", 3, 1, 126, help="the hip is this page's motor (M02)"),
         P("hi_id", "Calf ankle motor CAN id (M04, long rod)", "int", 4, 1, 126),
         P("lo_id", "Lower ankle motor CAN id (M05)", "int", 5, 1, 126),
         P("from_run", "Calibrate the ankle from the 'Move the foot by hand' recording, run #", "int", 0, 0, 10**7, flag="",
           help="required: a test is by hand or powered, never both (2026-12-12). Run 'Move the foot by hand' first "
                "(by hand, nothing powered), then its run # here. If the power was cut since (or another test ran), "
                "it checks the foot's readings fit only one place with the foot hanging or level, and refuses "
                "otherwise (nothing moves): then let the foot hang, or record again"),
         P("slow", "Times slower than the sim's walk", "float", 8.0, 6, 30,
           help="6 is the fastest the bench limit allows (the knee's 4.7 rad/s kept under 0.8); 8 takes ~7 s per stride"),
         P("cycles", "Strides", "int", 2, 1, 10),
         P("kp", "Hip + knee stiffness kp", "float", 20.0, 5, 50, help="N*m/rad in the walk"),
         P("ankle_kp", "Ankle stiffness kp", "float", 15.0, 5, 30, help="N*m/rad on each ankle motor"),
         P("rate", "Loop rate (Hz)", "choice", "200", choices=(
           ("200", "200 Hz (the new adapter, all four at once: run 202's bus test had no late reply)"),
           ("250", "250 Hz (all four at once; a few late replies possible: the walk waits 3.2 ms, replies take up to ~3)"),
           ("100", "100 Hz"), ("50", "50 Hz (the walking policy's own rate; the old serial adapter in pairs)"))),
         P("send", "How the four commands go out", "choice", "together", choices=(
           ("together", "all four at once (the new adapter: run 202 lost none)"),
           ("pairs", "in pairs: hip + knee, then the ankle motors (the old serial adapter; 100 Hz at most)"))),
       ], moves=True,
       confirm="The bus test with all four done (Scan shows CAN 2, 3, 4, 5) and Ankle swing has worked; the NEW D5 knuckle "
               "(outboard roll stop) and the new D15/D16 cranks on, both rods on and their screws snug; L4a clamped by its "
               "top 20 mm with the beam pointing UP, the leg hanging straight down over the bench edge with the foot clear "
               "of the floor; it lifts ~60 deg out (the foot ~45 cm out from the hip) and the shin folds the same way "
               "(nothing on that side); every cable looped at the knee and hip with slack and tied so it can't catch the "
               "foot or a crank; you've sent Claude a photo of this set-up; you'll keep your hands off the leg throughout "
               "and step back when it says HANDS OFF, hand near the power switch.",
       csv=True, ticks=4000),
  Kind("leg-walk6", "Whole leg on the new hip walking in the air (all six motors)", MOVE, "leg-walk6",
       "Run from the hip PITCH motor's page (M02). All six motors follow one stride of the sim's walk together, slowed "
       "8x (a stride takes ~7 s): the hip pitch, knee and both ankle motors as 'Whole leg walking in the air', and now the "
       "hip's roll (M06) and yaw (M01) too: the leg a little in (roll -3.4 to -0.8 deg) and the toe a little out (yaw "
       "+0.6 to +5.8), as the sim's leg does. All six commands go out in one write per tick (bus test run 231: none late "
       "at 200 or 250 Hz; in pairs they were). "
       "Powered only, hands off throughout (a test is by hand or powered, never both): 0. Every motor limp: the ankle "
       "calibrated from a 'Move the foot by hand' recording (run that first). It says HANDS OFF: stand off to the side. "
       "1. All six switch on and hold the leg where it hangs; it must be hanging free and still (the hip holding under "
       "1 N*m, and not sagging 3 deg), or it stops before anything moves (run 233: held up when the motors came on). "
       "2. The toe turns IN slowly until the yaw's stop, then 30 deg back out: straight ahead. 3. The knee finds its "
       "straight stop and weighs the shin + foot. 4. The hip pitch lifts the whole leg 50 deg FORWARD and back slowly to "
       "weigh it: where the thigh hangs is the walk's zero. 5. The roll pushes the leg 12 deg out, 24 in and back to "
       "weigh it sideways: where it hangs sideways is the roll's zero. 6. The walk. 7. The foot to level, the toe "
       "straight, the leg set down where it hangs, all six soften and switch off. Anything wrong stops it: the ankle "
       "motors and the roll + yaw switch off first, then the hip and knee carry the leg down (before it's weighed: on the "
       "brake, letting go of its weight over ~8 s, damped, so it sinks to where it hangs). STOP brakes it down the same "
       "way (the roll too), then everything off: a brake, not a power off. Limits: hip pitch 8 N*m, "
       "knee 4, roll 7.5 (1.5 beyond its weight), yaw 2, ankle 1.5; the roll or yaw more than 5 deg off its path.",
       params=[
         P("knee_id", "Knee motor CAN id (M03)", "int", 3, 1, 126, help="the hip pitch is this page's motor (M02)"),
         P("hi_id", "Calf ankle motor CAN id (M04, long rod)", "int", 4, 1, 126),
         P("lo_id", "Lower ankle motor CAN id (M05)", "int", 5, 1, 126),
         P("roll_id", "Hip roll motor CAN id (M06)", "int", 6, 1, 126),
         P("yaw_id", "Hip yaw motor CAN id (M01)", "int", 1, 1, 126),
         P("from_run", "Calibrate the ankle from the 'Move the foot by hand' recording, run #", "int", 0, 0, 10**7, flag="",
           help="required: a test is by hand or powered, never both (2026-12-12). Run 'Move the foot by hand' first "
                "(by hand, nothing powered), then its run # here (only while the power has stayed on; checked, it "
                "refuses otherwise and nothing moves)"),
         P("slow", "Times slower than the sim's walk", "float", 8.0, 6, 30,
           help="6 is the fastest the bench limit allows (the knee's 4.7 rad/s kept under 0.8); 8 takes ~7 s per stride"),
         P("cycles", "Strides", "int", 2, 1, 10),
         P("kp", "Hip pitch + knee stiffness kp", "float", 20.0, 5, 50, help="N*m/rad in the walk (roll 40 with damping 4, yaw 30)"),
         P("ankle_kp", "Ankle stiffness kp", "float", 15.0, 5, 30, help="N*m/rad on each ankle motor"),
         P("rate", "Loop rate (Hz)", "choice", "167", choices=(
           ("167", "167 Hz (2/3 of 250, the fastest the bus test ran clean with all six)"),
           ("100", "100 Hz"), ("200", "200 Hz (clean in bus test run 231 too)"))),
       ], moves=True,
       confirm="The 6-motor bus test done (run 231) and Scan shows CAN 1-6; the hip (H1-H12) in the vise by H12's arm, "
               "the leg hanging straight down with the foot clear of the floor and the bench; it lifts the leg 50 deg "
               "FORWARD (the foot ~40 cm toward the front, ~20 cm up), pushes it 12 deg out and in sideways, and turns the "
               "toe up to 72 deg (nothing in reach of the foot all round); every cable looped at the hip, knee and ankle "
               "with slack for the yaw's whole turn and tied so it can't catch (as for hip-feel, runs 228-230); you'll "
               "keep your hands off the leg throughout (it hangs free, nothing touching it, when the motors come on) and "
               "STAND OFF TO THE SIDE when it says HANDS OFF, hand near the power switch.",
       csv=True, ticks=4000),
  Kind("walk6-ladder", "Whole leg on the new hip faster and faster (all six motors)", MOVE, "leg-walk6",
       "Run from the hip PITCH motor's page (M02). 'Whole leg on the new hip walking in the air' (run 238: all six "
       "within 1.1 deg at 8x slower), then the stride at faster and faster speeds: a few strides at each, from 8x slower "
       "toward the sim's own speed (a stride of 0.86 s), a moment's rest at the first pose between. After each speed "
       "it checks every joint and predicts the next speed, and stops climbing (gently, then the usual finish: foot "
       "level, toe straight, leg set down) if any would come past 2/3 of its abort: each joint's share of its torque "
       "check, the hip within 1 N*m of its 8 or the knee within 0.5 of its 4, the roll or yaw 3.5 deg off its path "
       "(aborts at 5), the foot 3.5 deg off, an ankle motor over 1.1 N*m. Since run 240 (2026-12-12: clean to 2x, then "
       "the hip tripped its 1.5 N*m check at the stride's turnaround at 1.5x) each torque check also allows 30% of the "
       "speed pushes (at 8x that's almost nothing, at 1.5x up to ~1.2 N*m more), so a model error at speed isn't taken "
       "for something in the way (a wall in the stride is still caught: sim). Runs 245-253 (2026-12-13): clean to 2x, then "
       "it stopped itself: the hip's and roll's extra torque that repeats every stride grows with speed, and 1.5x would "
       "have put the roll at ~70-90% of its check. Version 2 (2026-12-13) learns the stride: after each speed it "
       "averages, at each point of the stride, the torque the model missed (what the motors' springs had to add), fits "
       "it over all the speeds so far as a part that stays the same plus a part that grows with speed squared, and the "
       "next speed pushes for it in advance (capped: hip and roll 1 N*m, knee 0.8, yaw 0.6; the checks expect it). Sim: "
       "the hip uses 14% of its check at 2x instead of 34%, and strays 0.7 deg instead of 1.8 at 1.5x. Run 255 "
       "(2026-12-13): it halved the hip's and roll's use of their checks up to 3x; clean to 2x slower, where the "
       "builder called the leg in the air good. The usual aborts stay on for every stride; STOP brakes the "
       "leg down. Powered only, hands off throughout, the same steps 0-5 as the 6-motor walk.",
       params=[
         P("knee_id", "Knee motor CAN id (M03)", "int", 3, 1, 126, help="the hip pitch is this page's motor (M02)"),
         P("hi_id", "Calf ankle motor CAN id (M04, long rod)", "int", 4, 1, 126),
         P("lo_id", "Lower ankle motor CAN id (M05)", "int", 5, 1, 126),
         P("roll_id", "Hip roll motor CAN id (M06)", "int", 6, 1, 126),
         P("yaw_id", "Hip yaw motor CAN id (M01)", "int", 1, 1, 126),
         P("from_run", "Calibrate the ankle from the 'Move the foot by hand' recording, run #", "int", 0, 0, 10**7, flag="",
           help="required: a test is by hand or powered, never both (2026-12-12). Run 'Move the foot by hand' first "
                "(by hand, nothing powered), then its run # here. If the power was cut since (or another test ran), "
                "it checks the foot's readings fit only one place, and refuses otherwise (nothing moves)"),
         P("ladder", "Speeds (times slower than the sim's walk)", "str", "8,6,4,3,2,1.5,1",
           help="each no slower than the one before; 1 = the sim's real speed (a stride of 0.86 s)"),
         P("cycles", "Strides at each speed", "int", 3, 1, 10),
         P("kp", "Hip pitch + knee stiffness kp", "float", 20.0, 5, 50, help="N*m/rad in the walk (roll 40 with damping 4, yaw 30)"),
         P("ankle_kp", "Ankle stiffness kp", "float", 15.0, 5, 30, help="N*m/rad on each ankle motor"),
         P("rate", "Loop rate (Hz)", "choice", "167", choices=(
           ("167", "167 Hz (2/3 of 250, the fastest the bus test ran clean with all six; run 238)"),
           ("200", "200 Hz (clean in bus test run 231 too)"))),
       ], moves=True,
       confirm="'Whole leg on the new hip walking in the air' has passed (run 238); the same set-up: the hip (H1-H12) in "
               "the vise by H12's arm, the leg hanging straight down with the foot clear of the floor and the bench, "
               "nothing in reach of the foot all round (it lifts 50 deg forward to weigh the leg, and the stride swings "
               "faster each round: at 1.5x slower a stride takes 1.3 s), every cable looped with slack and tied; you'll "
               "keep your hands off the leg throughout and STAND OFF TO THE SIDE when it says HANDS OFF, hand near the "
               "power switch.",
       csv=True, ticks=4000),
  Kind("walk4-ladder", "Whole leg faster and faster (leg D: hip + knee + both ankle motors)", MOVE, "leg-walk4",
       "Run from the HIP motor's page (M02). 'Whole leg walking in the air' (all four motors, the foot following the sim's "
       "ankle), then the stride at faster and faster speeds: a few strides at each, from 8x slower toward the sim's own "
       "speed. After each speed it checks how far the hip, knee and foot strayed, the torque beyond weight + acceleration, "
       "each joint's torque peak and the ankle motors' torque, predicts the next speed, and stops climbing (gently, then "
       "the usual finish: foot level, leg set down) if it would come close to any abort: the hip within 1 N*m of its 8, "
       "the knee within 0.5 of its 4, the foot over 3.5 deg off (aborts at 5), an ankle motor over 1.1 N*m (aborts at "
       "1.5). The usual aborts stay on for every stride. Simulator: at 200 Hz (the new adapter) it climbs to the sim's own speed (1x) and finishes; at 50 Hz it stops itself by 1.5x slower.",
       params=[
         P("knee_id", "Knee motor CAN id (M03)", "int", 3, 1, 126, help="the hip is this page's motor (M02)"),
         P("hi_id", "Calf ankle motor CAN id (M04, long rod)", "int", 4, 1, 126),
         P("lo_id", "Lower ankle motor CAN id (M05)", "int", 5, 1, 126),
         P("from_run", "Calibrate the ankle from the 'Move the foot by hand' recording, run #", "int", 0, 0, 10**7, flag="",
           help="required: a test is by hand or powered, never both (2026-12-12). Run 'Move the foot by hand' first "
                "(by hand, nothing powered), then its run # here. If the power was cut since (or another test ran), "
                "it checks the foot's readings fit only one place with the foot hanging or level, and refuses "
                "otherwise (nothing moves): then let the foot hang, or record again"),
         P("ladder", "Speeds (times slower than the sim's walk)", "str", "8,6,4,3,2,1.5,1",
           help="each no slower than the one before; 1 = the sim's real speed (reached only at 150 Hz and up: slower, "
                "the knee whips round quicker than the loop follows, so the tool stops at 1.5)"),
         P("cycles", "Strides at each speed", "int", 3, 1, 10),
         P("kp", "Hip + knee stiffness kp", "float", 20.0, 5, 50, help="N*m/rad in the walk"),
         P("ankle_kp", "Ankle stiffness kp", "float", 15.0, 5, 30, help="N*m/rad on each ankle motor"),
         P("rate", "Loop rate (Hz)", "choice", "200", choices=(
           ("200", "200 Hz (the new adapter, all four at once: run 202's bus test had no late reply)"),
           ("250", "250 Hz (all four at once; a few late replies possible: the walk waits 3.2 ms, replies take up to ~3)"),
           ("100", "100 Hz"), ("50", "50 Hz (the walking policy's own rate; the old serial adapter in pairs)"))),
         P("send", "How the four commands go out", "choice", "together", choices=(
           ("together", "all four at once (the new adapter: run 202 lost none)"),
           ("pairs", "in pairs: hip + knee, then the ankle motors (the old serial adapter; 100 Hz at most)"))),
       ], moves=True,
       confirm="'Whole leg walking in the air' has passed (runs 188 / 189); the same set-up: L4a clamped by its top 20 mm, "
               "the leg hanging straight down over the bench edge, free to lift ~60 deg out with the shin folding the same "
               "way (nothing on that side), the foot clear of the floor, every cable looped and tied; the leg swings "
               "faster each round (at 2x slower a stride takes 1.7 s); hands off the foot (or ready to circle it, without a "
               "recording), step back when it says, hand near the power switch.",
       csv=True, ticks=4000),
  Kind("foot-record", "Move the foot by hand (read only: leg D's ankle, M04 + M05)", MOVE, "foot-record",
       "Run from the CALF motor's page (M04); M05 is the other one. READ ONLY: neither ankle motor is ever switched on, "
       "they stay limp. For the time you set (60 s default) move the foot however you like: every stop, the corners, "
       "circles. Both motors' positions are recorded ~20 times a second, with a progress line every 3 s. Afterwards it "
       "shows each motor's range and how much of the toe up/down and side-to-side range you covered, and (if you covered "
       "enough) where the stops come out, taking the toe-up stop as the CAD's -35. Nothing to hold, nothing to let go. "
       "The powered ankle and walk tests calibrate from this run (none of them asks for hands), as long as the power stays on and no other "
       "test runs on M04/M05 in between (it leaves a mark in both motors' CAN timeout setting that a power cut clears).",
       params=[
         P("lo_id", "Lower ankle motor CAN id (M05)", "int", 5, 1, 126, help="this page's motor must be M04, the calf motor"),
         P("seconds", "How long to record (s)", "float", 60.0, 10, 300),
       ], csv=True),
  Kind("ankle-swing", "Ankle swing (leg D: both ankle motors through the rods)", MOVE, "ankle-swing",
       "Run from the CALF motor's page (M04, the upper ankle motor with the long rod); the lower ankle motor (M05) is the "
       "other one. The knee and hip motors stay off: the leg just hangs. Powered only, hands off throughout (a test is by "
       "hand or powered, never both): 1. Both motors LIMP, the ankle calibrated from a 'Move the foot by hand' recording "
       "(run that first; it checks the readings still fit, else refuses and nothing moves). 2. It says HANDS OFF; 5 s later both motors switch on where the foot hangs "
       "and take it to level. 3. Toe up/down sweeps, then side-to-side sweeps, slowly. Either motor pushing over 1.5 N*m "
       "or straying, or the foot (worked out from both motors) more than 5 deg from where it should be, stops both. "
       "Ends at level, then both let go (the foot flops: that's fine).",
       params=[
         P("lo_id", "Lower ankle motor CAN id (M05)", "int", 5, 1, 126, help="this page's motor must be M04, the calf motor"),
         P("from_run", "Calibrate from the 'Move the foot by hand' recording, run #", "int", 0, 0, 10**7, flag="",
           help="required: a test is by hand or powered, never both (2026-12-12). Run 'Move the foot by hand' first "
                "(by hand, nothing powered), then its run # here. If the power was cut since (or another test ran), "
                "it checks the foot's readings fit only one place with the foot hanging or level, and refuses "
                "otherwise (nothing moves): then let the foot hang, or record again"),
         P("span", "How far the foot moves", "choice", "small", choices=(
           ("small", "a small range: toe up 15, toe down 10, roll 6 deg each way"),
           ("full", "out to the measured stops less the margin")),
           help="start with small"),
         P("speed_deg", "Foot speed (deg/s)", "float", 8.6, 3, 20, flag="--speed", scale=math.pi / 180),
         P("cycles", "Sweeps each way", "int", 2, 1, 5),
         P("kp", "Stiffness kp", "float", 15.0, 5, 30, help="N*m/rad on each ankle motor"),
         P("margin_deg", "Stay short of each stop by (deg)", "float", 8.0, 4, 15, flag="--margin", scale=math.pi / 180),
       ], moves=True,
       confirm="Both ankle motors wired and powered (Scan shows 4 and 5), the rods on both cranks, the knee and hip motors "
               "OFF (the leg hanging straight), the foot clear of the vice and the bench, a 'Move the foot by hand' "
               "recording since the power last came on, and your hands off the foot throughout. Hand near the power switch.",
       csv=True, ticks=4000),
  Kind("hip-feel", "Hip: feel one joint's stops (powered, this motor's joint)", MOVE, "hip-feel",
       "Run from the page of the hip motor that turns the joint: YAW = M01, ROLL = M06, PITCH = M02 (the joint follows the "
       "page). That one motor creeps at a crawl (8.6 deg/s) toward the stop the CAD says is nearer, until it feels the stop "
       "(the torque rising, or the joint stalling), eases off and backs away 8 deg; then creeps the other way across the "
       "whole range to the other stop. Roll and pitch also weigh what they carry (from the two creeps), and it checks the "
       "range against the CAD (yaw -30 in / +42 out, roll -25 in / +30 out, pitch 40 back / 80 forward) and which way the "
       "motor turns the joint (checked by hand 2026-12-12, runs 221 / 222 / 224: the yaw's motor turns the other way from "
       "the CAD's first guess, now set). Then it carries the leg back to where it hung, softens and switches off. Nothing "
       "swings. 'Hold still' (auto): the PITCH holds the knee (3: the shin straight), the roll (6: as the thigh comes up "
       "level nothing keeps the leg centred sideways, it would flop to a roll stop) and the yaw (1); the yaw and roll runs "
       "hold nothing (the rest limp). Yaw: it can start anywhere between its stops (it searches the whole range; run 226 "
       "started near the out stop and the old 57 deg search fell short). STOP brakes the leg down to where it hangs "
       "(the held motors too), then switches off: a brake, not a power off.",
       params=[
         P("joint", "Which joint", "choice", "auto", choices=(
           ("auto", "this page's motor's joint (M01 yaw, M06 roll, M02 pitch)"),
           ("yaw", "yaw: M01, the leg turning about the vertical (toe in / out)"),
           ("roll", "roll: M06, the leg swinging sideways (in / out)"),
           ("pitch", "pitch: M02, the thigh forward / back"))),
         P("hold", "Hold still meanwhile (CAN ids)", "str", "auto",
           help="auto: the pitch holds 3, 6, 1 (knee, roll, yaw), the yaw and roll nothing; or comma-separated ids; empty = none"),
         P("margin_deg", "Back away from each stop by (deg)", "float", 8.0, 3, 20, flag="--margin", scale=math.pi / 180),
       ], moves=True,
       confirm="Leg D on the new hip (H1-H11), clamped in the vice by H12's arm, the leg hanging straight down past the "
               "bench edge with the foot clear of the floor; Scan shows 1-6 (4 and 5 stay off: the foot hangs on its rods). "
               "YOU STAND OFF TO THE SIDE, not in front: facing the leg (the toe toward you), the pitch lifts the foot ~48 cm "
               "straight toward the front and 40 deg back (~32 cm) under the bench; the roll swings the foot ~26 cm to the M02 "
               "side and ~22 cm to the other; the yaw twists the leg ~35 deg each way. Clear all round. Shoulder bolts + nuts "
               "in, every cable looped with slack at the hip and knee. Your hand near the power switch, and watch which way "
               "the leg goes first.",
       csv=True, ticks=4000),
  Kind("hip-record", "Hip: move it by hand (read only, this motor's joint)", MOVE, "hip-record",
       "READ ONLY: no motor is ever switched on, they all stay limp. Run it from the joint's own motor page: M01 = the yaw, "
       "M06 = the roll, M02 = the pitch (or pick 'all three' for one long run). It tells you one move at a time; the "
       "directions go by the leg itself, wherever you stand: OUT = the side M02 (the pitch motor) is on, IN = the other "
       "side; FORWARD = the way the toe points. Yaw: toe straight, then the toe IN to its stop and hold, then OUT and hold. "
       "Roll: let it hang, the foot OUT (sideways, the M02 side) and hold, then IN and hold. Pitch: let it hang, the leg "
       "FORWARD and hold, then BACK and hold. Each move counts once it's held still past halfway to the CAD's stop ('got "
       "it'); while it waits it says what for. Afterwards: which way the motor turns the joint (the CAD's way or the other "
       "way round), the stops against the CAD (yaw -30 in / +42 out, roll -25 in / +30 out, pitch 40 back / 80 forward), "
       "and whether the motor turned at all (H3 not screwed to H1 / H2 leaves M06 turning nothing).",
       params=[
         P("joint", "Which joint", "choice", "auto", choices=(
           ("auto", "this page's motor's joint (M01 yaw, M06 roll, M02 pitch)"),
           ("all", "all three in one run (yaw, roll, pitch)"))),
         P("yaw_id", "Yaw motor CAN id (M01)", "int", 1, 1, 126),
         P("roll_id", "Roll motor CAN id (M06)", "int", 6, 1, 126),
         P("pitch_id", "Pitch motor CAN id (M02)", "int", 2, 1, 126),
         P("knee_id", "Knee motor CAN id (M03), read along", "int", 3, 0, 126, help="0 = don't read it"),
         P("step_seconds", "Seconds for each move", "float", 45.0, 10, 120),
       ], csv=True),
  Kind("bus-test", "Bus speed test (several motors, nothing moves)", MOVE, "bus-test",
       "How fast the bus answers with more than one motor on it. Run from one motor's page; list the others. Every "
       "motor is switched on with no spring and no torque (only a little damping), so nothing is driven: the leg hangs "
       "where it is (the old rig: on its stop). Leg D on the new hip, all six: run from M02's page with 1,6,3,4,5. Then commands go back and forth at each rate for a few seconds, first one write per motor (what the "
       "walk does), then all motors in one write. Shows, per motor, how often its reply missed the tick and how long "
       "replies take. Run 144's walk lost ~12% of ticks; this finds out why before more motors go on the bus. With more "
       "than two motors it also sends in pairs (each pair's replies first: the whole-leg walk's way) and tries that "
       "first; a motor that goes silent (runs 157 / 159: the 4th of four back to back) is recorded in the table, "
       "everything is switched on again (still no spring) and the next way is tried.",
       params=[
         P("others", "Other motors' CAN ids", "str", "3", flag="--with", help="comma-separated; this page's motor is the first"),
         P("rates", "Rates (Hz)", "str", "100,200,333", help="comma-separated, 10..1000"),
         P("seconds", "Seconds per rate and way of sending", "float", 3.0, 0.5, 10),
       ], moves=True,
       confirm="Every listed motor wired and powered (Scan shows them); the rig as it is (nothing will be driven: "
               "the leg hangs where it is, only lightly damped); your hand near the power switch.",
       csv=False, ticks=4000),
  Kind("knee-soak", "Knee heat soak", MOVE, "knee-soak",
       "For a knee with the light L4c/L4d shin: the knee test (L4) or the 2-joint rig's knee (M03). Not for the rig's "
       "hip: the leg's weight would read as a stop. Feels for one stop the knee-swing way (crawl, 1 N*m touch), then "
       "presses the shin on it at one torque for up to an hour and logs the temperature until it levels off: how hot a "
       "knee motor runs inside the printed parts, with and without a fan. Ends early but gently at 57 C.",
       params=[
         P("torque", "Torque (N*m)", "float", 3.5, 0.5, SOAK_TORQUE_CAP,
           help="3.5 is about the hardest-working walking motor; ~100 N on the stop block"),
         P("minutes", "Minutes", "float", 30.0, 1, SOAK_MINUTES_CAP, help="the temperature levels off in roughly 30-45 min"),
         P("dir", "Which stop", "choice", "+1", choices=(("+1", "+1: bent (shin folded up)"), ("-1", "-1: straight (shin in line)")),
           help="M02 in L4a and M03 in T3: +1 folds (run 139, the builder saw it fold) and -1 straightens (run 138, hanging leg); "
                "keep +1 to compare with run 139"),
         P("cooling", "Cooling", "choice", "none", flag="", choices=(
           ("none", "no shroud, no fan"), ("shroud", "shroud, no fan"), ("gdstime", "shroud + GDSTIME 4020 fan"),
           ("noctua", "shroud + Noctua 4010 fan"), ("other", "other (say in the note)"))),
       ], moves=True,
       confirm="Knee clamped in the vice, the real shoulder bolt + nylock in (no heat soaks on the printed bolt), the "
               "shin's path to that stop is clear, fan (if any) running, and you'll stay nearby while it runs.",
       csv=True, ticks=4000),
  Kind("friction", "Friction sweep", MOVE, "friction",
       "Constant-speed sweeps +-26 deg at 0.1-1.0 rad/s: running friction.", params=[ARM_INFO],
       moves=True, csv=True, ticks=4000),
  Kind("breakaway", "Breakaway", MOVE, "breakaway",
       "Slow torque ramps until the shaft starts to turn: static friction.", params=[ARM_INFO],
       moves=True, csv=True, ticks=4000),
  Kind("step", "Step response", MOVE, "step",
       "Tiny 2.3 deg steps: reply round trip and response delay.", params=[ARM_INFO],
       moves=True, csv=True, ticks=4000),
  Kind("sine", "Sine wiggles", MOVE, "sine",
       "Small 1-4 Hz wiggles (for inertia fits).", params=[ARM_INFO], moves=True, csv=True, ticks=4000),
  Kind("watchdog-spin", "Safety-timeout check", MOVE, "watchdog-spin",
       "Gentle spin, then the Pi goes silent: the motor must stop by itself after the CAN timeout.",
       params=[], moves=True, confirm="Nothing is attached to the output.", ticks=20000),
  Kind("set-id", "Set CAN id", MOVE, "set-id",
       "Give the motor a new CAN id (saved in the motor). Verified by its chip id answering at the new id.",
       params=[P("new_id", "New CAN id", "int", 1, 1, 126)]),
  Kind("scan", "Scan the bus", AT, "scan", "Read-only: which motors answer, and their chip ids.",
       params=[P("ids", "CAN ids to try", "str", "1-127")], needs_motor=False),
  Kind("disable", "Disable", AT, "disable", "Switch motors off (the safe stop).",
       params=[P("ids", "CAN ids", "str", "1-127")], needs_motor=False),
  Kind("deploy", "Update tools on the Pi", "", "", "Copy the bench tools from the repo to the Pi and check them.",
       needs_motor=False),
]}

# The motor page's test list (the builder 2026-12-13: an id, a version, a short description; the full description stays
# on each test's own page). Versions started at 1 on 2026-12-13: bump one whenever what that test does on the bench
# changes (new steps, limits, checks, settings), not for wording. Each run records the version it ran.
TEST_INFO = {
  "status": (1, "Read-only: voltage, position, temperature and faults"),
  "wiggle": (1, "Slow swing each way: the first motion check for a new motor"),
  "spin": (1, "Continuous spin at a set speed (nothing on the output)"),
  "scale": (1, "Pulls the lever arm against the hook scale in torque steps"),
  "soak": (1, "Holds one torque on the stop post until the temperature levels off"),
  "knee-swing": (1, "Knee test / rig knee: finds both stops, swings between them"),
  "hip-swing": (1, "Old 2-joint rig's hip: finds the stops, weighs the leg, swings"),
  "leg-walk": (1, "Leg D on the old rig, hip + knee: one stride 8x slower"),
  "walk-ladder": (1, "Leg D on the old rig, hip + knee: faster and faster"),
  "leg-walk4": (1, "Leg D, 4 motors (hip, knee, ankle): walks 8x slower"),
  "walk4-ladder": (1, "Leg D, 4 motors (hip, knee, ankle): faster and faster"),
  "leg-walk6": (1, "Leg on the new hip, all 6 motors: walks 8x slower"),
  "walk6-ladder": (2, "Leg on the new hip, 6 motors: faster and faster, learning each stride"),  # v2: stride learning
  "foot-record": (1, "Read-only: move the foot by hand (the ankle's calibration)"),
  "ankle-swing": (1, "Both ankle motors sweep the foot: toe up/down, side to side"),
  "bus-test": (1, "How fast the bus answers with several motors (nothing moves)"),
  "hip-record": (1, "Read-only: move one hip joint by hand to its stops"),
  "hip-feel": (1, "One hip joint creeps to both its stops (powered)"),
  "knee-soak": (1, "Presses the knee on a stop until the temperature levels off"),
  "friction": (1, "Constant-speed sweeps: running friction"),
  "breakaway": (1, "Slow torque ramps: the torque to start turning"),
  "step": (1, "Tiny steps: reply time and response delay"),
  "sine": (1, "Small 1-4 Hz wiggles (for inertia fits)"),
  "watchdog-spin": (1, "The Pi goes silent: the motor must stop by itself"),
  "set-id": (1, "Gives the motor a new CAN id"),
}
for _k, (_v, _s) in TEST_INFO.items():
  KINDS[_k].version, KINDS[_k].short = _v, _s

MOTOR_TESTS = ["status", "wiggle", "spin", "scale", "soak", "knee-swing", "hip-swing", "leg-walk", "walk-ladder", "leg-walk4", "walk4-ladder", "leg-walk6", "walk6-ladder", "foot-record", "ankle-swing", "bus-test", "hip-record", "hip-feel", "knee-soak", "friction", "breakaway", "step", "sine", "watchdog-spin"]


def cooling_label(run: Run) -> str:
  """The knee heat soak's 'Cooling' choice as text ('' for other runs)."""
  p = next((p for p in KINDS["knee-soak"].params if p.name == "cooling"), None)
  return dict(p.choices).get((run.params or {}).get("cooling"), "") if p else ""


class ParamError(ValueError):
  pass


def clean_params(kind: Kind, raw: dict) -> dict:
  """Typed, range-checked settings for `kind` from form data. Raises ParamError."""
  out, errors = {}, []
  for p in kind.params:
    v = raw.get(p.name)
    try:
      if p.kind == "bool":
        val = v in (True, "on", "true", "1", 1)
      elif v in (None, ""):
        val = p.default
      elif p.kind == "float":
        val = float(v)
      elif p.kind == "int":
        val = int(v)
      elif p.kind == "choice":
        val = str(v)
        if val not in [c[0] for c in p.choices]:
          raise ValueError(f"pick one of {[c[0] for c in p.choices]}")
      else:
        val = str(v).strip()
      if p.kind in ("float", "int") and ((p.lo is not None and val < p.lo) or (p.hi is not None and val > p.hi)):
        raise ValueError(f"must be between {p.lo} and {p.hi}")
      if isinstance(val, float) and not math.isfinite(val):
        raise ValueError("not a number")
      out[p.name] = val
    except (TypeError, ValueError) as e:
      errors.append(f"{p.label}: {e}")
  # cross-checks the tools also make
  if kind.key == "wiggle" and not errors:
    peak = out["amp_deg"] * math.pi / 180 * math.pi / out["period"]
    if peak > 1.0:
      errors.append(f"peak speed {peak:.2f} rad/s is over the 1 rad/s cap: lower the swing or lengthen the period")
  if kind.key == "scale" and not errors:
    try:
      levels = [float(x) for x in out["levels"].split(",") if x.strip()]
    except ValueError:
      levels = []
    if not levels or min(levels) <= 0 or max(levels) > SCALE_TORQUE_CAP:
      errors.append(f"Torque steps: comma-separated numbers, each above 0 and at most {SCALE_TORQUE_CAP}")
  if kind.key in ("ankle-swing", "leg-walk4", "walk4-ladder", "leg-walk6", "walk6-ladder") and not errors and not out.get("from_run"):
    errors.append("this test is powered only: run 'Move the foot by hand' first (by hand, nothing powered), then give its "
                  "run # here (a test is by hand or powered, never both)")
  if kind.key in ("ankle-swing", "leg-walk4", "walk4-ladder", "leg-walk6", "walk6-ladder") and not errors and out.get("from_run"):
    rec = Run.objects.filter(pk=out["from_run"]).first()
    if rec is None or rec.kind != "foot-record" or rec.status != "done":
      errors.append(f"run {out['from_run']} isn't a finished 'Move the foot by hand' recording")
  if kind.key in ("scan", "disable") and not errors:
    import re
    if not re.fullmatch(r"\d{1,3}(-\d{1,3})?(,\d{1,3}(-\d{1,3})?)*", out["ids"]):
      errors.append("CAN ids: like 1-12,127")
  if errors:
    raise ParamError("; ".join(errors))
  return out


HIP_JOINT_BY_ID = {1: "yaw", 6: "roll", 2: "pitch"}  # leg D's hip motors
HIP_FEEL_HOLD = {"pitch": "3,6,1"}  # held still during that joint's run (the rest limp)


def build_command(kind: Kind, motor: Motor | None, params: dict, run_id: int) -> str:
  """The shell command run on the Pi (inside ~/<PI_DIR>)."""
  argv = ["python3", "-u", kind.tool] + (["--can", settings.PI_CAN] if settings.PI_CAN else []) + [kind.sub]
  if kind.needs_motor:
    if motor is None or motor.can_id is None:
      raise ParamError("this test needs a motor with a CAN id")
    argv += ["--id", str(motor.can_id)]
  if kind.ticks:
    argv += ["--ticks", str(kind.ticks)]
  if kind.key == "status":
    argv.append("--feedback")
  if kind.key == "hip-feel":  # the joint follows the page's motor; the pitch holds the knee, roll and yaw (2026-12-12)
    params = dict(params)
    joint = params.get("joint", "auto")
    if joint == "auto":
      joint = HIP_JOINT_BY_ID.get(motor.can_id)
      if joint is None:
        raise ParamError(f"motor {motor.can_id} isn't a hip motor (M01 yaw, M06 roll, M02 pitch): pick the joint")
      params["joint"] = joint
    if params.get("hold", "auto") == "auto":
      params["hold"] = HIP_FEEL_HOLD.get(joint, "")
  for p in kind.params:
    if p.flag == "":
      continue
    v = params.get(p.name, p.default)
    if p.name in ("last_hold", "hold") and not v:
      continue
    flag = p.flag or "--" + p.name.replace("_", "-")
    if p.kind == "float":
      v = round(v * p.scale, 6)
    argv += [flag, str(v)]
  if kind.key in ("ankle-swing", "leg-walk4", "walk4-ladder", "leg-walk6", "walk6-ladder") and params.get("from_run"):
    argv += ["--from-csv", f"runs/run_{int(params['from_run'])}.csv"]
  if kind.csv:
    argv += ["--save", f"runs/run_{run_id}.csv"]
  return f"cd ~/{settings.PI_DIR} && " + " ".join(shlex.quote(a) for a in argv)


# --- starting and finishing runs ----------------------------------------------------

def busy() -> Run | None:
  """The run that holds the bench, if any (a crashed worker's run is marked failed)."""
  for run in Run.objects.filter(status__in=Run.ACTIVE):
    if run.status == "running" and run.pid and not _alive(run.pid):
      Run.objects.filter(pk=run.pk).update(status="failed", finished=timezone.now(),
                                           note=(run.note + "\nworker process died").strip())
      continue
    if run.status == "queued" and (timezone.now() - run.created).total_seconds() > 60:
      Run.objects.filter(pk=run.pk).update(status="failed", finished=timezone.now(),
                                           note=(run.note + "\nnever started").strip())
      continue
    return run
  return None


def _alive(pid: int) -> bool:
  try:
    os.kill(pid, 0)
  except ProcessLookupError:
    return False
  except PermissionError:
    return True
  return True


def start(kind_key: str, motor: Motor | None, raw_params: dict, note: str = "") -> Run:
  """Validate, create the Run and launch the worker. Raises ParamError or RuntimeError (bench busy)."""
  kind = KINDS[kind_key]
  params = clean_params(kind, raw_params)
  if kind.confirm and raw_params.get("confirm") not in ("on", "true", "1", True):
    raise ParamError(f"tick the box: {kind.confirm}")
  holder = busy()
  if holder:
    raise RuntimeError(f"the bench is busy with run #{holder.pk} ({holder.kind})")
  run = Run.objects.create(motor=motor, kind=kind.key, version=kind.version, params=params, note=note)
  if kind.key != "deploy":
    run.command = build_command(kind, motor, params, run.pk)
    run.save(update_fields=["command"])
  launch(run)
  return run


def launch(run: Run) -> None:
  if os.environ.get("ROBOTLAB_INLINE") == "1":  # tests: run in-process
    execute(run)
    return
  log = open(settings.MEDIA_ROOT / "worker.log", "a")
  subprocess.Popen(
    [sys.executable, str(settings.BASE_DIR / "manage.py"), "execute_run", str(run.pk)],
    cwd=settings.BASE_DIR, start_new_session=True, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
  )


def ssh_argv(remote: str) -> list[str]:
  # ConnectionAttempts: the Pi is on Wi-Fi and can miss the first try after a quiet spell.
  return ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "ConnectionAttempts=3", settings.PI_HOST, remote]


def parse_result(output: str) -> dict | None:
  for line in reversed(output.splitlines()):
    if line.startswith("RESULT "):
      try:
        return json.loads(line[7:])
      except json.JSONDecodeError:
        return None
  return None


def fetch_file(remote_rel: str, local_rel: str) -> bool:
  """Copy ~/<PI_DIR>/<remote_rel> from the Pi to MEDIA_ROOT/<local_rel>."""
  dest = settings.MEDIA_ROOT / local_rel
  dest.parent.mkdir(parents=True, exist_ok=True)
  r = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", f"{settings.PI_HOST}:{settings.PI_DIR}/{remote_rel}", str(dest)],
                     capture_output=True, timeout=60)
  return r.returncode == 0 and dest.exists()


def execute(run: Run) -> Run:
  """Worker body: run the command, stream output, store the result."""
  run.status, run.started, run.pid = "running", timezone.now(), os.getpid()
  run.save(update_fields=["status", "started", "pid"])
  if run.kind == "deploy":
    return _deploy(run)
  proc = subprocess.Popen(ssh_argv(run.command), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
  chunks, last = [], time.monotonic()
  assert proc.stdout is not None
  for line in proc.stdout:
    chunks.append(line)
    if time.monotonic() - last > 0.5:
      Run.objects.filter(pk=run.pk).update(output="".join(chunks))
      last = time.monotonic()
  proc.wait()
  run.refresh_from_db(fields=["note"])
  run.output, run.exit_code = "".join(chunks), proc.returncode
  run.result = parse_result(run.output)
  res = run.result or {}
  if res.get("exit") == 2 or "refused:" in run.output:
    run.status = "refused"
  elif run.result is None:
    run.status = "failed"
  elif res.get("abort") or (res.get("ok") is False and run.kind not in ("scan", "status")
                            and not (run.kind == "hip-record" and "problems" in res)):  # finished, its checks on the page
    run.status = "aborted"
  else:
    run.status = "done"
  csv_remote = res.get("csv")
  if csv_remote:
    local = f"runs/run_{run.pk}.csv"
    if fetch_file(csv_remote, local):
      run.csv = local
  run.finished = timezone.now()
  run.save()
  _after(run)
  return run


def _after(run: Run) -> None:
  """Bookkeeping on the motor after a run."""
  res = run.result or {}
  m = run.motor
  if run.kind == "set-id" and m and run.status == "done" and res.get("new_id"):
    old = m.can_id
    Motor.objects.filter(can_id=res["new_id"]).exclude(pk=m.pk).update(can_id=None)
    m.can_id = res["new_id"]
    m.save(update_fields=["can_id", "updated"])
    m.log("id_changed", f"CAN id {old} -> {m.can_id} (run #{run.pk})", old=old, new=m.can_id)
  if m and run.kind in MOTOR_TESTS and m.status == "new" and run.status in ("done", "aborted"):
    m.status = "testing"
    m.save(update_fields=["status", "updated"])


# --- stop and tool deployment -------------------------------------------------------

STOP_BRAKE_WAIT_S = 40.0  # the tool brakes the leg down (~10 s, at most ~25) before it exits; then the disable sweep


def stop_all() -> Run:
  """Big red button: a brake, not a power off (the builder, 2026-12-12). SIGTERM tells the tool on the Pi to stop: the
  powered leg tests (leg-walk6, hip-feel) brake the leg down to where it hangs (the motors letting go of its weight over
  ~8 s, damped) and switch off; others switch their motors off. Only once the tool has finished (or after
  STOP_BRAKE_WAIT_S) is disable sent to every motor, as a final sweep: sent sooner, it would drop the leg mid-brake."""
  ids = sorted({m.can_id for m in Motor.objects.exclude(can_id=None)} | {127})
  out = []
  # SIGTERM -> the motion tool aborts: brakes the leg down and disables its motors itself (its signal handler).
  r = subprocess.run(ssh_argv("pkill -TERM -f 'robstride_(move|at)[.]py'; echo pkill $?"), capture_output=True,
                     text=True, timeout=15)
  out.append(r.stdout + r.stderr)
  deadline = time.monotonic() + STOP_BRAKE_WAIT_S
  while Run.objects.filter(status__in=Run.ACTIVE).exists() and time.monotonic() < deadline:
    time.sleep(0.25)
  for run in Run.objects.filter(status__in=Run.ACTIVE):
    run.status, run.finished = "aborted", timezone.now()
    run.note = (run.note + "\nstopped with the Stop button").strip()
    run.save(update_fields=["status", "finished", "note"])
  spec = ",".join(str(i) for i in ids)
  stop = Run.objects.create(kind="disable", params={"ids": spec}, status="running", started=timezone.now(),
                            command=f"cd ~/{settings.PI_DIR} && python3 -u {AT}"
                                    + (f" --can {shlex.quote(settings.PI_CAN)}" if settings.PI_CAN else "")  # same adapter as the runs
                                    + f" disable --ids {spec}",
                            note="Stop button")
  r = subprocess.run(ssh_argv(stop.command), capture_output=True, text=True, timeout=30)
  stop.output = "".join(out) + r.stdout + r.stderr
  stop.exit_code, stop.result = r.returncode, parse_result(r.stdout)
  stop.status = "done" if stop.result else "failed"
  stop.finished = timezone.now()
  stop.save()
  return stop


def _md5(path) -> str:
  return hashlib.md5(open(path, "rb").read()).hexdigest()


_PI_CACHE: dict = {}
_PI_LOCK = threading.Lock()


def pi_status_cached() -> dict:
  """Last known Pi status without waiting on SSH; refreshes in the background every 30 s."""
  now = time.monotonic()
  # An Update runs in its own worker process, so this process's cache can't see it: if a deploy finished after the
  # last check, check again now (one SSH call) instead of showing "out of date" for up to two more page loads.
  last_deploy = Run.objects.filter(kind="deploy", finished__isnull=False).order_by("-finished").values_list(
    "finished", flat=True).first()
  if _PI_CACHE and last_deploy and last_deploy > _PI_CACHE["wall"]:
    return pi_status(force=True)
  if (not _PI_CACHE or now - _PI_CACHE["t"] > 30) and _PI_LOCK.acquire(blocking=False):
    def refresh():
      try:
        pi_status(force=True)
      finally:
        _PI_LOCK.release()
    threading.Thread(target=refresh, daemon=True).start()
  return _PI_CACHE.get("v") or {"reachable": None, "in_sync": None, "local": {}, "remote": {}}


def pi_status(force: bool = False) -> dict:
  """Is the Pi reachable, and are its tools the same as the repo's? Cached 30 s."""
  now = time.monotonic()
  if not force and _PI_CACHE and now - _PI_CACHE["t"] < 30:
    return _PI_CACHE["v"]
  wall = timezone.now()  # when this check started (a deploy finishing after it makes the next page re-check)
  local = {f: _md5(settings.TOOLS_DIR / f) for f in settings.TOOL_FILES}
  v = {"reachable": False, "in_sync": False, "local": local, "remote": {}}
  try:
    r = subprocess.run(ssh_argv(f"cd ~/{settings.PI_DIR} && md5sum " + " ".join(settings.TOOL_FILES)),
                       capture_output=True, text=True, timeout=10)
    if r.returncode in (0, 1):
      v["reachable"] = True
      for line in r.stdout.splitlines():
        h, _, name = line.partition("  ")
        v["remote"][name.strip()] = h
      v["in_sync"] = all(v["remote"].get(f) == h for f, h in local.items())
  except (subprocess.TimeoutExpired, OSError):
    pass
  _PI_CACHE.update(t=now, v=v, wall=wall)
  return v


def _deploy(run: Run) -> Run:
  files = [str(settings.TOOLS_DIR / f) for f in settings.TOOL_FILES]
  r1 = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", *files, f"{settings.PI_HOST}:{settings.PI_DIR}/"],
                      capture_output=True, text=True, timeout=60)
  st = pi_status(force=True)
  lines = [f"scp exit {r1.returncode} {r1.stderr.strip()}"]
  for f, h in st["local"].items():
    lines.append(f"{f}: repo {h}  pi {st['remote'].get(f, '?')}  {'OK' if st['remote'].get(f) == h else 'DIFFERENT'}")
  run.output = "\n".join(lines) + "\n"
  run.result = {"ok": st["in_sync"], "files": st["remote"]}
  run.status = "done" if st["in_sync"] else "failed"
  run.exit_code, run.finished = r1.returncode, timezone.now()
  run.save()
  return run
