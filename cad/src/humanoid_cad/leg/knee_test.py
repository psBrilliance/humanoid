"""L4 knee fit test: one real knee joint for leg C, printed before the full leg.

It answers the open questions in docs/LEG_DESIGN.md before 12 joints get designed:
  - the shin clears the thigh, the motor and every screw head over the knee range;
  - an idler bearing opposite the motor lines up with the motor's own axis (the shin
    turns freely by hand with the motor off);
  - the XT30 plug and cable have room (the plug points up the thigh);
  - hard stops at -5 deg (straight) and +110 deg (bent) give a known pose at power-up.

Frame F (mm): the knee motor's own frame (rs01.py: +Z out of the output, z = 0 at the
front housing face), turned about its axis so that X = forward and Y = up (thigh above,
shin below). The leg's outboard axis is y = 26 - Z: the motor sits outboard of the joint
and its output faces inboard, as in leg/layout.py (plate_y 22, links 32 wide). Left leg.
Knee angle q (simulator convention, + = bend, shin swings back): the shin turns about
-Z by q.

Stack along the axis, outboard -> inboard (F z | leg y):
  Z -36.5..0     motor: housing + rear cap, XT30 window pointing up     | y 62.5..26
  Z -14..4       L4a thigh outer: cup round the housing, beam above      | y 40..22
  Z 0..4         L4a ring on the front face: spigot bore, 5 x M3         | y 26..22
  Z 4..5.5       shin contact boss on the output (1.5 gap to the ring)   | y 22..20.5
  Z 5.5..17.5    L4c shin outer plate, 6 x M4 into the output            | y 20.5..8.5
  Z 17.5..38.3   open middle: the axle nut; the shin bridge low down (L4d)
  Z 38.3..46.5   L4d shin inner plate, 608-2RS pressed in                | y -12.3..-20.5
  Z 46.5..48     boss on L4b, touching only the bearing's inner race     | y -20.5..-22
  Z 48..56       L4b thigh inner plate; its column bolts to L4a          | y -22..-30
  Z 56..61.5     head of the shoulder bolt (ISO 7379, 8 x 16, M6); the nut sits inside,
                 on the inner race: 8 + 1.5 + 7 = 16.5 > 16, so the nut clamps the race.

  ./cad/run build knee-test
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

from humanoid_cad import rs01
from humanoid_cad.features import ORIGIN, disc, to_print
from humanoid_cad.leg import joint as J
from humanoid_cad.leg.joint import (  # noqa: F401  (re-exported: tests, diagrams, the printed bolt and the shroud read these)
  AXLE_D, BEARING_LIP_D, BEARING_OD, BEARING_W, BOSS_D, BOSS_Z, BORE, CONTACT_D, CONTACT_H, CUP_IR, CUP_Z, GAP_MOVING,
  HEAD_D, HEAD_H, HUB_R, LIP_T, M3_HEAD_D, M3_HEAD_H, M3_SCREW, M3_WASHER_D, M3_WASHER_T, MESH_TOL, NUT_AF, NUT_H,
  OUT_SCREW, POCKET_D, RING_R, RING_Z, SHOULDER_L, SI_Z, SO_Z, THREAD_L, TI_R, TI_Z, WASHER_OD, WASHER_T, _box, _rot)
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, COUNTERBORE, INSERT_HOLE, PIN_LOCATE

MATERIAL = "ABS"  # everything at the knee motor runs warm; one material, one print session

# The joint itself is the standard one (leg/joint.py); this file adds the test rig around it.
KNEE = J.Joint("knee", q_min=-5.0, q_max=110.0, spin=160.0, m3_theta=(320.0, 0.0, 40.0, 80.0, 120.0))
SPIN = KNEE.spin  # motor turned about its axis: XT30 window 298 -> 98 deg (straight up the thigh)
Q_STRAIGHT, Q_BENT = KNEE.q_min, KNEE.q_max  # hard stops (the walk uses 6..59, the CAD range is 0..100)
M3_THETA = KNEE.m3_theta  # F angles; the other 4 front holes are in the shin's sweep
STOP_T, STOP_R = KNEE.stop_t, KNEE.stop_r

# --- the rig: a beam to the vice on L4a, a column joining L4b to it, the shin bar and its bridge ---
BEAM_HALF_W, BEAM_TOP = 18.0, 84.0  # the top 20 mm is for the vice
COL_HALF_W, COL_Y = 16.0, (44.0, 74.0)  # above the M3 heads (highest reaches y 38.7)
COL_Z = (RING_Z[1], TI_Z[0])
JOINT = ((-8.0, 59.0), (8.0, 59.0))  # 2 x M4 x 16, L4a -> inserts in the column
JOINT_CLAMP = 8.0  # plastic under each M4 head -> 8 mm into the insert
SHIN_HALF_W, SHIN_LEN = KNEE.child_half_w, 90.0
BRIDGE_Y = (-SHIN_LEN, -SHIN_LEN + 20.0)
BRIDGE_HOLES = ((-8.0, -80.0), (8.0, -80.0))  # 2 x M4 x 16, L4d -> inserts in L4c


def _to_motor(shape_f: cq.Shape) -> cq.Shape:
  return KNEE.to_motor(shape_f)


def _motor_angles(thetas) -> tuple[float, ...]:
  return KNEE.motor_angles(thetas)


def shin_pose(shape_f: cq.Shape, q: float) -> cq.Shape:
  return KNEE.child_pose(shape_f, q)


def stop_block(q_stop: float, side: int) -> cq.Shape:
  return KNEE.stop_block(q_stop, side)


# --- parts ------------------------------------------------------------------------------
def thigh_outer_f() -> cq.Shape:
  beam = _box(-BEAM_HALF_W, BEAM_HALF_W, 0.0, BEAM_TOP, CUP_Z[0], RING_Z[1])
  joint_holes = J.Feature(cut=[h for x, y in JOINT for h in (  # M4 from the outboard face, counterbored to JOINT_CLAMP
    disc(CLEAR["M4"], CUP_Z[0] - 1, RING_Z[1] + 1, x, y), disc(COUNTERBORE["M4"], CUP_Z[0] - 1, RING_Z[1] - JOINT_CLAMP, x, y))])
  return J.solid(KNEE.parent_outer(), beam, joint_holes)


def thigh_inner_f(stops: bool = True) -> cq.Shape:
  plate_ext = _box(-COL_HALF_W, COL_HALF_W, 0.0, COL_Y[1], *TI_Z)
  col = _box(-COL_HALF_W, COL_HALF_W, *COL_Y, *COL_Z)
  inserts = J.Feature(cut=[disc(INSERT_HOLE["M4"], COL_Z[0] - 1, COL_Z[0] + 9.0, x, y) for x, y in JOINT])
  return J.solid(KNEE.parent_inner(stops), plate_ext, col, inserts)


def shin_outer_f() -> cq.Shape:
  bar = _box(-SHIN_HALF_W, SHIN_HALF_W, -SHIN_LEN, 0.0, *SO_Z)
  inserts = J.Feature(cut=[disc(INSERT_HOLE["M4"], SO_Z[1] - 9.0, SO_Z[1] + 1, x, y) for x, y in BRIDGE_HOLES])
  return J.solid(KNEE.child_outer(), bar, inserts)


def shin_inner_f() -> cq.Shape:
  bar = _box(-SHIN_HALF_W, SHIN_HALF_W, -SHIN_LEN, 0.0, *SI_Z)
  bridge = _box(-SHIN_HALF_W, SHIN_HALF_W, *BRIDGE_Y, SO_Z[1], SI_Z[0])  # bridge column
  holes = J.Feature(cut=[h for x, y in BRIDGE_HOLES for h in (
    disc(CLEAR["M4"], SO_Z[1] - 1, SI_Z[1] + 1, x, y), disc(COUNTERBORE["M4"], SO_Z[1] + JOINT_CLAMP, SI_Z[1] + 1, x, y))])
  return J.solid(KNEE.child_inner(), bar, bridge, holes)


# --- hardware and the motor as solids in F ---------------------------------------------------
def hardware_f() -> dict[str, cq.Shape]:
  """Static hardware (it turns with the thigh, not the shin)."""
  return KNEE.hardware()


def motor_f() -> cq.Shape:
  return KNEE.motor()


def xt30_f() -> cq.Shape:
  return KNEE.xt30()


def _part(name, title, body_f, notes, *, motor_fit=None, extra=None) -> Part:
  p = Part(name, title, MATERIAL, 1, to_print(body_f, flip=True, material=MATERIAL), notes=notes, extra={"f": body_f, **(extra or {})})
  if motor_fit:
    p.assembled = _to_motor(body_f)
    for k, v in motor_fit.items():
      setattr(p, k, v)
  return p


def build() -> list[Part]:
  m3_in = KNEE.check_stack()
  depth = value("rs01.front_m3_thread_depth")
  return [
    _part(
      "L4a_thigh_outer", "Knee test: thigh outer (motor ring + beam)", thigh_outer_f(),
      f"Motor front face: 5 x M3 x {M3_SCREW:.0f} + washers ({m3_in:.0f} mm of thread; the front holes take {depth:.0f}) "
      f"at the F angles {', '.join(f'{t:.0f}' for t in M3_THETA)}; the other 4 front holes lie in the shin's sweep. Turn the "
      "motor so its XT30 points up the beam. 2 x M4 x 16 from the outside into L4b's column. Print the motor side (the flat "
      "face) down; clamp the top 20 mm in the vice.",
      motor_fit=dict(lift=(0.0, 0.0, 1.0), min_gap=(BORE - rs01.SPIGOT_D) / 2 - 0.01, uses=("front_m3",),
                     hole_claims={"front_m3": _motor_angles(M3_THETA)}, keepouts=(("XT30 plug + cable", _to_motor(xt30_f())),)),
    ),
    _part(
      "L4b_thigh_inner", "Knee test: thigh inner (idler axle, stops)", thigh_inner_f(),
      f"Shoulder bolt ISO 7379 8 x {SHOULDER_L:.0f} (M6) from outside through the {AXLE_D} hole (ream to 8 if tight), the "
      f"bearing's inner race, then an M6 nut on the race from the middle of the knee. Two blocks stop the shin at "
      f"{Q_STRAIGHT:+.0f} and {Q_BENT:+.0f} deg. 2 x M4 inserts in the column top. Print the outer face down.",
    ),
    _part(
      "L4c_shin_outer", "Knee test: shin outer (on the motor output)", shin_outer_f(),
      "6 x M4 x 16 + washers into the output (5.5 mm of thread), centring boss in the output recess. Turn the output so "
      "its holes line up. 2 x M4 inserts at the bottom for L4d. Print the screw side down, bosses up.",
      motor_fit=dict(lift=(0.0, 0.0, 1.0), min_gap=PIN_LOCATE - 0.01, uses=("output_m4",), rotating_gap=GAP_MOVING),
    ),
    _part(
      "L4d_shin_inner", "Knee test: shin inner (608 bearing, bridge)", shin_inner_f(),
      f"Press a 608-2RS into the {POCKET_D} pocket from the chamfered side until it sits on the lip: push on the outer "
      "race only (two thumbs, or a socket that matches it in the vice). The bridge bolts to L4c with 2 x M4 x 16 from this side. Print the outer face (pocket entry) down.",
    ),
  ]


# --- assembly: static parts, knee sweep, stops ---------------------------------------------
def scene() -> tuple[dict[str, cq.Shape], dict[str, cq.Shape]]:
  # The stop blocks are their own entries: the shin is meant to close in on them.
  static = {"thigh outer": thigh_outer_f(), "thigh inner": thigh_inner_f(stops=False),
            "stop straight": stop_block(Q_STRAIGHT, +1), "stop bent": stop_block(Q_BENT, -1), "motor": motor_f(), **hardware_f()}
  moving = {"shin outer": shin_outer_f(), "shin inner": shin_inner_f()}
  return static, moving


def assembly_report(step: float = 1.0) -> tuple[list[str], list[str], dict]:
  """(problems, lines to print, data): the static parts fit together, the shin moves
  freely between the stops with >= GAP_MOVING everywhere, and the stops are what it hits."""
  out, lines = [], []
  static, moving = scene()
  # 1. static parts: nothing overlaps (L4a and L4b meet on a face; the motor is checked by fit)
  names = list(static)
  for i, a in enumerate(names):
    for b in names[i + 1:]:
      if "motor" in (a, b) and ("thigh outer" in (a, b) or a.startswith("M3") or b.startswith("M3")):
        continue  # fit check / the screws go into it
      if a.startswith(("axle", "stop")) and b.startswith(("axle", "stop", "thigh inner")) or {a, b} == {"thigh inner", "stop straight"} or {a, b} == {"thigh inner", "stop bent"}:
        continue  # the nut is on the axle; the stop blocks are part of the thigh inner
      v = static[a].intersect(static[b]).Volume()
      if v > 1e-2:
        out.append(f"{a} overlaps {b} ({v:.2f} mm^3)")
  xt = xt30_f()
  for a in ("thigh inner",):
    v = static[a].intersect(xt).Volume()
    if v > 1e-3:
      out.append(f"{a} blocks the XT30 plug ({v:.1f} mm^3)")

  # 2.-3. the sweep and the stops (leg/joint.py); the motor's front is checked by the shin's rotating-gap fit check
  problems, sweep_lines, data = J.sweep(KNEE, static, moving, step, child="shin")
  return out + problems, lines + sweep_lines, data


# --- assembly picture -------------------------------------------------------------------------
def to_world(shape_f: cq.Shape) -> cq.Shape:
  """F -> the leg's frame: x forward, y outboard (left leg), z up, origin on the knee axis."""
  return shape_f.rotate(ORIGIN, cq.Vector(1, 0, 0), 90).translate(cq.Vector(0, 26.0, 0))


COLOURS = {"thigh": "tab:blue", "stop": "tab:purple", "shin": "tab:orange", "motor": "tab:red", "XT30": "grey"}


def _colour(name: str) -> str:
  for k, c in COLOURS.items():
    if name.startswith(k):
      return c
  return "tab:green"  # hardware


def render_assembly(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  import trimesh

  from humanoid_cad import preview

  static, moving = scene()
  motor_full = _rot(rs01.load(), SPIN)
  fig = plt.figure(figsize=(16, 11))
  fig.suptitle("L4 knee test (left knee, seen from the front and the inside of the leg): thigh blue, stops purple, shin orange, "
               "RS01 grey, hardware green", fontsize=11)
  w_motor = preview.mesh(to_world(motor_full), 0.3)
  w_static = {k: preview.mesh(to_world(v), 0.15) for k, v in static.items() if k != "motor"}
  rgb = {k: np.array(matplotlib.colors.to_rgb(_colour(k))) for k in list(static) + list(moving)}
  for i, q in enumerate((0.0, 55.0, Q_BENT)):
    ax = fig.add_subplot(2, 3, i + 1, projection="3d")
    preview._draw(ax, w_motor, preview.GREY, alpha=0.18)
    for k, m in w_static.items():
      preview._draw(ax, m, rgb[k], elev=12, azim=-35)
    for k, v in moving.items():
      preview._draw(ax, preview.mesh(to_world(shin_pose(v, q)), 0.15), rgb[k], elev=12, azim=-35)
    preview._equal(ax, np.array([-95.0, -40.0, -95.0]), np.array([95.0, 70.0, 90.0]))
    ax.view_init(elev=12, azim=-35)
    ax.set_xlabel("x forward")
    ax.set_ylabel("y outboard")
    ax.set_zlabel("z up")
    ax.set_title(f"knee {q:+.0f} deg" + ("  (bent stop)" if q == Q_BENT else ""))

  # side view along the axis: outlines cut at each part's mid-plane
  ax = fig.add_subplot(2, 3, 4)

  def outline(shape_f, z, colour, lw=0.9, alpha=1.0, label=None):
    m = preview.mesh(shape_f, 0.2)
    for s in trimesh.intersections.mesh_plane(m, plane_normal=[0, 0, 1], plane_origin=[0, 0, z]):
      ax.plot(s[:, 0], s[:, 1], color=colour, lw=lw, alpha=alpha)
    if label:
      ax.plot([], [], color=colour, label=label)

  outline(static["thigh outer"], 2.0, "tab:blue", label="thigh outer (ring + beam)")
  outline(static["thigh inner"], 26.0, "tab:blue", lw=0.6, label="thigh inner column")
  outline(static["stop straight"], 43.0, "tab:purple", label="stop blocks")
  outline(static["stop bent"], 43.0, "tab:purple")
  outline(xt30_f(), -32.0, "grey", label="XT30 plug + cable bend")
  for t in M3_THETA:
    outline(static[f"M3 head {t:.0f}"], 5.5, "tab:green")
  for q, a in ((Q_STRAIGHT, 1.0), (30.0, 0.35), (60.0, 0.35), (90.0, 0.35), (Q_BENT, 1.0)):
    outline(shin_pose(moving["shin inner"], q), 42.0, "tab:orange", alpha=a, label="shin at -5 / 30 / 60 / 90 / +110" if q == Q_STRAIGHT else None)
  ax.set_aspect("equal")
  ax.grid(alpha=0.3)
  ax.set_title("side view along the knee axis (from inside the leg)")
  ax.set_xlabel("x forward (mm)")
  ax.set_ylabel("z up (mm)")
  ax.legend(loc="lower left", fontsize=7)

  # section through the axis (x = 0): the stack from outboard to inboard
  ax = fig.add_subplot(2, 3, (5, 6))
  for k, v in {**static, **moving, "motor": motor_full}.items():
    m = preview.mesh(v, 0.1)
    for s in trimesh.intersections.mesh_plane(m, plane_normal=[1, 0, 0], plane_origin=[0, 0, 0]):
      ax.plot(26.0 - s[:, 2], s[:, 1], color=_colour(k), lw=0.8)
  ax.invert_xaxis()
  ax.set_aspect("equal")
  ax.grid(alpha=0.3)
  ax.set_xlim(66, -40)
  ax.set_ylim(-95, 90)
  ax.set_xlabel("y (mm): outboard (motor)  <-   ->  inboard (middle of the robot)")
  ax.set_ylabel("z up (mm)")
  ax.set_title("section through the knee axis: motor | ring | shin outer | open middle + nut | shin inner + 608 | thigh inner + axle")
  fig.tight_layout()
  fig.savefig(out_png, dpi=100)
  plt.close(fig)
