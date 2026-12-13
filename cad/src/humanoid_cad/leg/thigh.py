"""L2 thigh (leg C, left leg): a Link (leg/link.py) from the hip pitch (its child) to the knee (its
parent), in four flat-printing pieces:

  T1 thigh_hip_outer    hub on the hip-pitch motor's output (= L4c) + bar down to the outer lap
  T2 thigh_hip_inner    608 hub (= L4d) + bar down to the inner lap
  T3 thigh_knee_outer   ring + cup on the knee motor's front face (= L4a) + beam up to the outer lap
  T4 thigh_knee_inner   knee axle plate + knee stops at -5 / +110 (= L4b) + column to T3 + plate up to the lap

The 3-joint bench rig (until the hip is designed): the knee test's thigh pieces L4a/L4b, clamped in
the vice with their motor (M02), become the rig's "hip"; T1/T2 ride on that motor and its idler
exactly as L4c/L4d did, so the rig hip turns -5..+110 between L4b's stop blocks. Then the thigh,
the knee motor, the shin (S1-S4), the ankle motor and the old L4c/L4d as a foot stub. The real
hip's parent side (roll link) comes later; T1/T2 only need its motor output and a 608 axle,
so they stay valid as long as the hip pitch is a standard joint.

Frame: the hip's frame F (knee_test.py frame of L4a): X forward, Y up, Z along the hip axis; the
knee axis is at y = -THIGH.
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

from humanoid_cad import rs01
from humanoid_cad.features import ORIGIN, Z
from humanoid_cad.leg import joint as J
from humanoid_cad.leg import knee_test as kt
from humanoid_cad.leg import shin
from humanoid_cad.leg.link import Link
from humanoid_cad.part import Part

from humanoid.v1.layout import VARIANTS

THIGH = VARIANTS["D"].thigh  # 210 (leg D, 2026-11-30: taller for the push-rod ankle's longer shin): hip pitch axis -> knee axis
HIP_RIG = kt.KNEE  # the rig's hip is the knee test's joint: L4a/L4b + M02, stops -5 / +110
KNEE = shin.KNEE  # the same knee joint as the knee test (stops on T4, XT30 up the thigh, M3s at 320..120)
LINK = Link("thigh", "T", THIGH, HIP_RIG, KNEE, top_label="hip", bottom_label="knee", leads=True)  # lead channel: link.LEAD_SLOT


def knee_end() -> dict[str, cq.Shape]:
  """Everything on the thigh around the knee, in the knee's frame: the shin's parent for its sweep."""
  parent = {k: LINK.from_bottom(v) for k, v in LINK.moving(stops=False).items()}
  parent.update(KNEE.stops())
  parent.update({k.replace("knee ", ""): LINK.from_bottom(v) for k, v in LINK.bottom_hardware().items()})
  return parent


def leg_below_hip() -> dict[str, cq.Shape]:
  """Everything that swings with the rig's hip, straight (hip frame): thigh, knee motor, shin, ankle motor, foot stub."""
  out = dict(LINK.moving())
  out["knee motor"] = LINK.bottom_motor()
  for k, v in {**shin.LINK.moving(), "ankle motor": shin.ankle_motor(), **{f"stub {k}": shin.at_ankle(v) for k, v in shin.foot_stub().items()}}.items():
    out[k] = LINK.at_bottom(v)
  return out


def rig2_below_hip() -> dict[str, cq.Shape]:
  """The 2-joint rig (2026-11-30, while the push-rod shin is designed): thigh + knee motor + the knee
  test's own shin pieces (L4c/L4d) hanging from the thigh's knee as the stub (hip frame, straight)."""
  out = dict(LINK.moving())
  out["knee motor"] = LINK.bottom_motor()
  out["stub outer"] = LINK.at_bottom(kt.shin_outer_f())
  out["stub inner"] = LINK.at_bottom(kt.shin_inner_f())
  return out


def report(step: float = 1.0) -> tuple[list[str], list[str]]:
  """(problems, lines): the thigh's pieces fit; the rig's hip swings the whole straight leg between L4b's
  stops; the shin swings against the THIGH's knee end (not the knee test's); the ankle as in shin.report."""
  out = LINK.check_pieces()
  lines = []
  rig = {"rig thigh outer (L4a)": kt.thigh_outer_f(), "rig thigh inner (L4b)": kt.thigh_inner_f(stops=False), **HIP_RIG.stops(),
         **kt.hardware_f()}
  p, l, _ = J.sweep(HIP_RIG, rig, leg_below_hip(), step, child="thigh")
  out += [f"rig hip: {x}" for x in p]
  lines += ["rig hip (the whole straight leg vs L4a/L4b):"] + l
  p, l, _ = J.sweep(HIP_RIG, rig, rig2_below_hip(), step, child="thigh")
  out += [f"2-joint rig hip: {x}" for x in p]
  lines += ["2-joint rig hip (thigh + knee motor + L4c/L4d stub vs L4a/L4b):"] + l
  p, l, _ = J.sweep(KNEE, knee_end(), {"shin outer": kt.shin_outer_f(), "shin inner": kt.shin_inner_f()}, step, child="shin")
  out += [f"2-joint rig knee: {x}" for x in p]
  lines += ["2-joint rig knee (L4c/L4d stub vs the thigh's knee end):"] + l
  p, l = shin.report(step, parent=knee_end(), label="the L2 thigh's knee end")
  return out + p, lines + l


def build() -> list[Part]:
  m3_in = KNEE.check_stack()
  ins = "M4 inserts"
  titles = {1: "Thigh: hip end, outer (on the hip motor's output)", 2: "Thigh: hip end, inner (608 bearing)",
            3: "Thigh: knee end, outer (knee motor ring + cup)", 4: "Thigh: knee end, inner (knee axle, stops)"}
  notes = {
    1: f"6 x M4 x 16 + washers into the hip motor's output (on the rig: M02 in L4a, as L4c was). {ins}: 3 in the lap face. "
       "Lead channel (2026-12-12): a 10 mm slot through the lap lines up with T3's: the knee motor's lead comes in through it. "
       "Print the screw side down, bosses up.",
    2: f"Press a 608-2RS in from the chamfered side onto the lip (as L4d); on the rig the knee test's axle (L4b) goes through it. "
       f"{ins}: 3 in the lap face. Lead channel (2026-12-12): two posts at each edge of the lap keep the leads between the plates: "
       "lay the leads along T1 before T2 goes on. Print the pocket entry down.",
    3: f"Knee motor front face: 5 x M3 x 12 + washers ({m3_in:.1f} mm of thread) at the F angles "
       f"{', '.join(f'{t:.0f}' for t in KNEE.m3_theta)} (as L4a), XT30 up the thigh. 5 x M4 x 16 from this part's outboard face: "
       "3 into T1 (lap), 2 into T4's column. Lead channel (2026-12-12): the printed loop on the outboard face holds M03's own "
       "tail (thread it spade end first); its spade joint lies on the face above the loop, and the extension goes in through the 10 mm "
       "slot (it lines up with T1's). Print the ring's flat face down (the loop prints on top).",
    4: f"Knee shoulder bolt from outside through the {J.AXLE_D} hole (as L4b). Stops at {KNEE.q_min:+.0f} / {KNEE.q_max:+.0f} deg. "
       f"3 x M4 x 16 from this part's inboard face into T2 (lap). {ins}: 2 in the column foot. Print the inboard face down.",
  }
  return LINK.build(titles, notes)


# --- picture: the 3-joint rig -----------------------------------------------------------------------------
def _pose(shape: cq.Shape, chain) -> cq.Shape:
  """chain: [(q, y_offset_to_next), ...] from the hip down; the shape sits in the last frame."""
  for q, dy in reversed(chain):
    shape = shape.translate(cq.Vector(0, dy, 0)).rotate(ORIGIN, Z, -q) if dy else shape.rotate(ORIGIN, Z, -q)
  return shape


def render(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad import preview

  rgb = lambda c: np.array(matplotlib.colors.to_rgb(c))  # noqa: E731
  rig = {"L4a": kt.thigh_outer_f(), "L4b": kt.thigh_inner_f()}
  thigh = {k: f() for k, f in (("T1", LINK.piece1), ("T2", LINK.piece2), ("T3", LINK.piece3), ("T4", LINK.piece4))}
  shin_p = {k: f() for k, f in shin.PIECES.items()}
  stub = shin.foot_stub()
  poses = (((0.0, 0.0, 0.0), "straight"), ((30.0, 60.0, -30.0), "hip +30, knee +60, ankle -30"),
           ((-5.0, 100.0, 20.0), "hip -5, knee +100, ankle +20"))
  fig = plt.figure(figsize=(17, 8))
  fig.suptitle("3-joint bench rig: knee test thigh L4a/L4b in the vice (blue, motor M02 = rig hip) -> L2 thigh T1-T4 (green) -> knee motor -> "
               "L2 shin S1-S4 (orange) -> ankle motor -> L4c/L4d as foot stub (purple). Motors grey.", fontsize=10)
  for i, ((qh, qk, qa), title) in enumerate(poses):
    ax = fig.add_subplot(1, 3, i + 1, projection="3d")
    W = lambda s: kt.to_world(s)  # noqa: E731
    for m, ch in ((kt.motor_f(), []), (KNEE.motor(), [(qh, -THIGH)]), (shin.ANKLE.motor(), [(qh, -THIGH), (qk, -shin.SHIN)])):
      preview._draw(ax, preview.mesh(W(_pose(m, ch)), 0.5), preview.GREY, alpha=0.25)
    for group, colour, ch in ((rig, "tab:blue", []), (thigh, "tab:green", [(qh, 0.0)]),
                              (shin_p, "tab:orange", [(qh, -THIGH), (qk, 0.0)]),
                              (stub, "tab:purple", [(qh, -THIGH), (qk, -shin.SHIN), (qa, 0.0)])):
      for s in group.values():
        preview._draw(ax, preview.mesh(W(_pose(s, ch)), 0.4), rgb(colour), elev=10, azim=-60)
    preview._equal(ax, np.array([-260.0, -60.0, -420.0]), np.array([260.0, 100.0, 110.0]))
    ax.view_init(elev=10, azim=-60)
    ax.set_title(title)
    ax.set_xlabel("x forward"); ax.set_ylabel("y outboard"); ax.set_zlabel("z up")
  fig.tight_layout()
  fig.savefig(out_png, dpi=90)
  plt.close(fig)


# --- picture: how the 2-joint rig goes together (the builder 2026-11-30: step-by-step assembly) ----------------------
def render_rig2_assembly(out_png) -> None:
  """Section through both axes (which piece sits where, which way every screw goes) + an exploded 3D view."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  import trimesh

  from humanoid_cad import preview

  K = -THIGH  # knee axis (y)
  parts = {  # name -> (shape in the hip frame, colour, label (z, y), explode along the axis)
    "M02 hip motor": (kt.motor_f(), "#8a8a8a", (-24, 0), -75),
    "L4a (stays in vice)": (kt.thigh_outer_f(), "tab:blue", (-5, 70), -75),
    "L4b": (kt.thigh_inner_f(), "tab:blue", (52, 62), 75),
    "T1": (LINK.piece1(), "darkorange", (11.5, -25), -25),
    "T2": (LINK.piece2(), "tab:red", (42.4, -25), 25),
    "T3": (LINK.piece3(), "tab:purple", (-5, -110), -75),
    "T4": (LINK.piece4(), "saddlebrown", (52, -110), 75),
    "M03 knee motor": (LINK.bottom_motor(), "#8a8a8a", (-24, K), -75),
    "L4c": (LINK.at_bottom(kt.shin_outer_f()), "teal", (11.5, K - 50), -25),
    "L4d": (LINK.at_bottom(kt.shin_inner_f()), "tab:cyan", (42.4, K - 50), 25),
  }
  hw = {**{f"hip {k}": v for k, v in kt.hardware_f().items()}, **LINK.bottom_hardware()}
  fig = plt.figure(figsize=(19, 13))
  fig.suptitle("2-joint bench rig (left leg): L4a + M02 stay in the vice as the 'hip'; T1-T4 = the thigh; M03 = knee motor; "
               "L4c/L4d move down to the knee as the shin stub", fontsize=12)

  ax = fig.add_subplot(1, 2, 1)
  for n, (s, c, (lz, ly), _) in parts.items():
    m = preview.mesh(s, 0.15)
    for seg in trimesh.intersections.mesh_plane(m, plane_normal=[1, 0, 0], plane_origin=[0, 0, 0]):
      ax.plot(seg[:, 2], seg[:, 1], color=c, lw=1.0)
    ax.text(lz, ly, n.split(" (")[0] if "motor" not in n else n.replace(" ", "\n", 1), color=c, fontsize=10, fontweight="bold",
            ha="center", va="center", bbox=dict(fc="white", ec=c, lw=0.8, alpha=0.9))
  for n, s in hw.items():
    for seg in trimesh.intersections.mesh_plane(preview.mesh(s, 0.1), plane_normal=[1, 0, 0], plane_origin=[0, 0, 0]):
      ax.plot(seg[:, 2], seg[:, 1], color="black", lw=0.9)

  def screw(y, z0, z1, text, side, dy=0.0):
    ax.annotate("", xy=(z1, y), xytext=(z0, y), arrowprops=dict(arrowstyle="-|>", lw=2.2, color="green"))
    zt = -38 if side < 0 else 80  # x axis inverted below: outboard on the right (seen from the front)
    ax.text(zt, y + dy, text, fontsize=8.5, color="green", ha="left" if side < 0 else "right", va="center")

  lap_y = sorted({y for _, y in LINK.lap_bolts})
  col_y = LINK.col_bolts[0][1]
  screw(kt.JOINT[0][1], -34, 6, "2x M4x16: L4a -> L4b column\n(as on the knee test)", -1)
  screw(-12, 30, 2, "6x M4x16 + washers: T1 onto\nM02's output (heads in the middle)", 1, dy=-8)
  screw(0, 76, 58, "hip axle: 8x16 shoulder bolt from this side\nthrough L4b + T2's 608; M6 nylock in the middle", 1, dy=10)
  for y in lap_y:
    screw(y, -34, 10, "3x M4x16: T3 -> T1 (lap)" if y == lap_y[-1] else "", -1)
    screw(y, 76, 36, "3x M4x16: T4 -> T2 (lap)" if y == lap_y[-1] else "", 1)
  screw(col_y, -34, 10, "2x M4x16: T3 -> T4 column", -1)
  screw(K + rs01.BOLT_CIRCLE_D / 2, 14, -4, "5x M3x12 + washers: M03 into T3\n(heads inside: before L4c goes on)", 1, dy=-2)
  screw(K - 12, 30, 2, "6x M4x16 + washers: L4c onto M03's output", 1, dy=-6)
  screw(K, 76, 58, "knee axle: 8x16 shoulder bolt through\nT4 + L4d's 608; M6 nylock in the middle", 1, dy=10)
  screw(K + kt.BRIDGE_HOLES[0][1], 56, 12, "2x M4x16: L4d -> L4c (bridge)", 1)
  ax.set_aspect("equal")
  ax.set_xlim(205, -160)
  ax.set_ylim(K - 100, 95)
  ax.grid(alpha=0.25)
  ax.set_xlabel("along the axes (mm):  <- inboard (middle of the robot)          outboard (motor side) ->")
  ax.set_ylabel("up the leg (mm): hip axis at 0, knee axis at -210")
  ax.set_title("cut through the middle of the leg, seen from the front (green arrows: every screw and the way it goes in)", fontsize=10)

  ax = fig.add_subplot(1, 2, 2, projection="3d")
  EL, AZ = 12, -40
  for n, (s, c, _, dz) in parts.items():
    s2 = s.translate(cq.Vector(0, 0, dz))
    preview._draw(ax, preview.mesh(kt.to_world(s2), 0.4), np.array(matplotlib.colors.to_rgb(c)), alpha=0.35 if "motor" in n else 0.95,
                  elev=EL, azim=AZ)
    bb = kt.to_world(s2).BoundingBox()
    hip_end = bb.center.z > K / 2
    ax.text(bb.center.x, bb.center.y, bb.zmax + 8 if hip_end else bb.zmin - 16, n.split(" (")[0], color=c, fontsize=10,
            fontweight="bold", ha="center", zorder=100, bbox=dict(fc="white", ec=c, lw=0.6, alpha=0.85))
  preview._equal(ax, np.array([-100.0, -110.0, K - 120]), np.array([100.0, 160.0, 110.0]))
  ax.view_init(elev=EL, azim=AZ)
  ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
  ax.set_title("the same pieces pulled apart along the axes (seen from the front and the inside of the leg)", fontsize=10)
  fig.tight_layout()
  fig.savefig(out_png, dpi=90)
  plt.close(fig)
