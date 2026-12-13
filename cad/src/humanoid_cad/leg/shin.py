"""L2 shin (leg C, left leg): a Link (leg/link.py) from the knee (its child) to the ankle pitch
(its parent), in four flat-printing pieces:

  S1 shin_knee_outer   hub on the knee motor's output (= L4c) + bar down to the outer lap
  S2 shin_knee_inner   608 hub (= L4d) + bar down to the inner lap
  S3 shin_ankle_outer  ring + cup on the ankle motor's front face (= L4a) + beam up to the outer lap
  S4 shin_ankle_inner  ankle axle plate + stop blocks (= L4b) + column to S3 + plate up to the inner lap

Frame: the knee's frame F (knee_test.py); the ankle axis is at y = -SHIN.
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

from humanoid_cad.leg import joint as J
from humanoid_cad.leg import knee_test as kt
from humanoid_cad.leg.joint import SI_Z, SO_Z, _box
from humanoid_cad.leg.link import CLAMP, HALF_W, Link  # noqa: F401
from humanoid_cad.part import Part

from humanoid.v1.layout import VARIANTS

SHIN = VARIANTS["C"].shin  # 155: knee axis -> ankle axis
KNEE = kt.KNEE  # the knee test's joint, unchanged: stops -5 / +110, XT30 up the thigh
# Ankle pitch: the CAD range is -35..+20 (- = toe up; the walk uses -29..+4); stops 5 deg past it.
# Front M3s: the ankle link hangs down and swings -40..+25, so it sweeps 220..335 deg in F: use
# the five holes clear of that.
ANKLE = J.Joint("ankle_pitch", q_min=-40.0, q_max=25.0, spin=160.0, m3_theta=(0.0, 40.0, 80.0, 120.0, 160.0))
LINK = Link("shin", "S", SHIN, KNEE, ANKLE, top_label="knee", bottom_label="ankle")
LAP, LAP_BOLTS, COL, COL_BOLTS = LINK.lap, LINK.lap_bolts, LINK.col, LINK.col_bolts
A = LINK.B  # ankle axis


def at_ankle(shape: cq.Shape) -> cq.Shape:
  return LINK.at_bottom(shape)


def from_ankle(shape: cq.Shape) -> cq.Shape:
  return LINK.from_bottom(shape)


def s1_knee_outer() -> cq.Shape:
  return LINK.piece1()


def s2_knee_inner() -> cq.Shape:
  return LINK.piece2()


def s3_ankle_outer() -> cq.Shape:
  return LINK.piece3()


def s4_ankle_inner(stops: bool = True) -> cq.Shape:
  return LINK.piece4(stops)


def ankle_stops() -> dict[str, cq.Shape]:
  return LINK.bottom_stops()


def ankle_motor() -> cq.Shape:
  return LINK.bottom_motor()


def ankle_hardware() -> dict[str, cq.Shape]:
  return LINK.bottom_hardware()


def stand_in_ankle_link() -> dict[str, cq.Shape]:
  """The ankle link isn't designed yet: its two hubs and 60 mm of plate (ankle frame), for the sweep."""
  return {"ankle link outer": J.solid(ANKLE.child_outer(), _box(-HALF_W, HALF_W, -60.0, 0.0, *SO_Z)),
          "ankle link inner": J.solid(ANKLE.child_inner(), _box(-HALF_W, HALF_W, -60.0, 0.0, *SI_Z))}


def foot_stub() -> dict[str, cq.Shape]:
  """The knee test's own shin pieces (L4c/L4d), freed when S1/S2 take their place, as the ankle's link on the rig."""
  return {"ankle link outer": kt.shin_outer_f(), "ankle link inner": kt.shin_inner_f()}


PIECES = {"S1": s1_knee_outer, "S2": s2_knee_inner, "S3": s3_ankle_outer, "S4": s4_ankle_inner}


# --- checks -----------------------------------------------------------------------------------------
def report(step: float = 1.0, parent: dict | None = None, label: str = "the knee test's thigh") -> tuple[list[str], list[str]]:
  """(problems, lines): the pieces fit together; the knee moves freely between its stops against `parent`
  (the thigh's knee end, knee frame; default the knee test's L4a/L4b) with the ankle motor riding on the shin;
  the ankle does the same with the stand-in ankle link and with the rig's foot stub (L4c/L4d)."""
  out = LINK.check_pieces()
  lines = []
  if parent is None:
    parent = {"thigh outer": kt.thigh_outer_f(), "thigh inner": kt.thigh_inner_f(stops=False), **KNEE.stops(), **kt.hardware_f()}
  moving = {**LINK.moving(), "ankle motor": ankle_motor()}
  p, l, _ = J.sweep(KNEE, parent, moving, step, child="shin")
  out += [f"knee: {x}" for x in p]
  lines += [f"knee (shin vs {label}):"] + l
  for name, child in (("stand-in ankle link", stand_in_ankle_link()), ("foot stub L4c/L4d", foot_stub())):
    p, l, _ = LINK.sweep_bottom(child, "ankle link", step)
    out += [f"ankle ({name}): {x}" for x in p]
    lines += [f"ankle ({name} vs the shin):"] + l
  return out, lines


# --- parts --------------------------------------------------------------------------------------------
def build() -> list[Part]:
  m3_in = ANKLE.check_stack()
  ins = "M4 inserts"
  titles = {1: "Shin: knee end, outer (on the knee motor's output)", 2: "Shin: knee end, inner (608 bearing)",
            3: "Shin: ankle end, outer (ankle motor ring + cup)", 4: "Shin: ankle end, inner (ankle axle, stops)"}
  notes = {
    1: f"6 x M4 x 16 + washers into the knee motor's output (as L4c). {ins}: 3 in the lap face (the flat face at the bottom). "
       "Print the screw side down, bosses up.",
    2: f"Press a 608-2RS in from the chamfered side onto the lip (as L4d). {ins}: 3 in the lap face. Print the pocket entry down.",
    3: f"Ankle motor front face: 5 x M3 x 12 + washers ({m3_in:.1f} mm of thread) at the F angles "
       f"{', '.join(f'{t:.0f}' for t in ANKLE.m3_theta)}, XT30 up the shin. 5 x M4 x 16 from this part's outboard face: "
       "3 into S1 (lap), 2 into S4's column. Print the ring's flat face down.",
    4: f"Ankle shoulder bolt from outside through the {J.AXLE_D} hole. Stops at {ANKLE.q_min:+.0f} / {ANKLE.q_max:+.0f} deg. "
       f"3 x M4 x 16 from this part's inboard face into S2 (lap). {ins}: 2 in the column foot. Print the inboard face down.",
  }
  return LINK.build(titles, notes)


# --- picture -------------------------------------------------------------------------------------------
def render(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad import preview

  colour = {"thigh": "tab:blue", "S1": "tab:orange", "S2": "tab:orange", "S3": "darkorange", "S4": "darkorange",
            "stop": "tab:purple", "link": "tab:green"}
  thigh = {"thigh outer": kt.thigh_outer_f(), "thigh inner": kt.thigh_inner_f()}
  shin = {k: f() for k, f in PIECES.items()}
  link = {k: at_ankle(v) for k, v in stand_in_ankle_link().items()}
  knee_m = kt.to_world(kt.motor_f())
  w = lambda s: kt.to_world(s)  # noqa: E731
  fig = plt.figure(figsize=(16, 7))
  fig.suptitle("L2 shin (left leg) on the knee test's thigh: S1/S2 knee end (orange), S3/S4 ankle end (dark orange), "
               "stand-in ankle link green, motors grey", fontsize=11)
  for i, (q, qa) in enumerate(((0.0, 0.0), (55.0, -35.0), (110.0, 20.0))):
    ax = fig.add_subplot(1, 3, i + 1, projection="3d")
    for m in (knee_m, w(KNEE.child_pose(ankle_motor(), q))):
      preview._draw(ax, preview.mesh(m, 0.4), preview.GREY, alpha=0.2)
    for k, v in thigh.items():
      preview._draw(ax, preview.mesh(w(v), 0.3), np.array(matplotlib.colors.to_rgb(colour["thigh"])), elev=12, azim=-35)
    for k, v in shin.items():
      preview._draw(ax, preview.mesh(w(KNEE.child_pose(v, q)), 0.3), np.array(matplotlib.colors.to_rgb(colour[k])), elev=12, azim=-35)
    for k, v in link.items():
      lv = KNEE.child_pose(at_ankle(ANKLE.child_pose(from_ankle(v), qa)), q)
      preview._draw(ax, preview.mesh(w(lv), 0.3), np.array(matplotlib.colors.to_rgb(colour["link"])), elev=12, azim=-35)
    preview._equal(ax, np.array([-150.0, -60.0, -230.0]), np.array([150.0, 90.0, 90.0]))
    ax.view_init(elev=12, azim=-35)
    ax.set_title(f"knee {q:+.0f} deg, ankle {qa:+.0f} deg")
    ax.set_xlabel("x forward"); ax.set_ylabel("y outboard"); ax.set_zlabel("z up")
  fig.tight_layout()
  fig.savefig(out_png, dpi=95)
  plt.close(fig)


if __name__ == "__main__":
  probs, lines = report()
  print("\n".join(lines))
  print("\n".join(probs) or "no problems")
